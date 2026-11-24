// SPDX-License-Identifier: GPL-2.0-only

//! The firmware through a system sleep, in macOS 27.2's order
//! (`asahi.g15_sleep_mode`, 0 by default: the firmware runs through it).
//!
//! macOS (`AGXFirmwareKextG15CRTBuddy`, `RTBuddy`, `AppleA7IOP` of 27.2's
//! kernelcache): the GPU's RTBuddy nub is power-managed; at a sleep its
//! endpoint hook (`AGXFirmwareKextRTBuddy::powerStateChange`
//! `0xfffffe0008b34e60`) closes submission (`powerTransitionStart` takes the
//! submission lock for writing), RTBuddy sends SetIOPPower 0x201 and waits
//! for the ack, the IOP's RTKit saves its context in DRAM and acks, and
//! `AppleA7IOP::stopCPU` turns the mailbox off, waits for the core's idle,
//! clears RUN and drops the gfx-asc's power gate. The wake powers it on and
//! sets RUN: the firmware's entry finds its resume flag (0xCAFE4B0B) and
//! resumes, and RTBuddy waits for its ack to on (`_iopValidate`), answering
//! a hello if one comes. No init message, no initdata rewritten, no AP power
//! state sent (the firmware keeps its own and aborts on a repeat).
//!
//! The firmware's sleep (`armfw_g15c_272` `sub_FFFFFC000004EAE8`) acks, then
//! parks in `__rtk_arch_dead_loop` (`0xfffffc000000298c`: `wfi`, branch back):
//! its in-place retention `wfi` is taken only for state 8 with
//! `__rtk_power+0x64` = 2, and the transition callback `sub_37D10` sets it to
//! 1 on 0x21 → 8. So only a reset restarts the core, and clearing and setting
//! RUN is not one (build 1, #740: CPU_STATUS 0x2d before and after RUN,
//! nothing from the firmware in 1 s): the restart is the domain's power cycle.
//!
//! The firmware's own GPU callback for 0x21 → 8 (`sub_FFFFFC0000037DC8`)
//! sets event bit 0x4000000 and wakes its waiters, aborts with "GPU is
//! Powered On while we are about to Power down Fender" if a GPU-on word is
//! still set, sets 0x8000000, then polls the MCW's idle
//! (`AGFHALMCWWaitForIdle`) before it acks: the GPU's own quiescing is the
//! firmware's (that the events take the GPU down is inferred).
//!
//! Here `g15_sleep_enter` closes the run gate, waits for the GPU's idle,
//! closes the control ring and waits again, sends 0x201, stops the mailbox
//! and the CPU, and closes the registers (`Resources::g15_regs_off`); with
//! mode 1 the device is off the wakeup path (debugfs
//! `asahi/g15_sleep_mode`), so genpd then takes the GPU's PMP request and
//! GFX off at `suspend_noirq` and back on at `resume_noirq`. The host keeps
//! working meanwhile: its workers drop dead processes' address spaces, whose
//! TTBA invalidation is a register write (build 3, #744: an SError with a
//! vktri loop into the sleep, I). `g15_sleep_wake` opens the registers, the
//! invalidations that waited written, and starts the CPU again.
//!
//! The command rings in the Fender scratch SRAM (`asahi.g15_scratch_rows`)
//! go through the sleep as macOS's: its power hook copies the scratch to
//! DRAM and points its own ring pointers there before the IOP's sleep
//! (`backupFenderScratchRAM`), and copies region 1 back before the IOP's
//! power-on (`restoreFenderScratchRAM`); the firmware saves and restores
//! region 2, its read and CFI words, itself. So the sleep, once idle and
//! before 0x201, copies the rings' words to DRAM and points the host's ring
//! paths at the copy (the poller reads every ring's indices at each tick,
//! and the SRAM goes off with the domain); the wake writes them back before
//! RUN (`G15Scratch::save`, `back`). Zeroing the rings at the wake instead
//! would not do: the firmware's resume writes its read words back, so a
//! ring's write word must come back with them.

use super::*;
use core::sync::atomic::{fence, AtomicU32, Ordering};
use kernel::time::{delay::fsleep, Delta};

/// `asahi.g15_sleep_mode` at runtime (debugfs `asahi/g15_sleep_mode`): 0 the
/// firmware runs through a system sleep, 1 it sleeps and the GPU's power
/// domain goes off.
pub(crate) static G15_SLEEP_MODE: AtomicU32 = AtomicU32::new(0);

/// A run counted in by `g15_run_gate`, counted out when dropped.
pub(crate) struct G15RunGate<'a>(&'a AtomicU32);

impl Drop for G15RunGate<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::Release);
    }
}

/// How long the GPU gets to finish its work before a sleep is refused.
const IDLE_WAIT_MS: i64 = 3000;
/// How long the firmware gets to acknowledge SetIOPPower 0x201 (RTBuddy's
/// default `timeout` is 20 s; RTKit's own waits are 1 s).
const ACK_WAIT_MS: i64 = 1000;
/// How long the restarted firmware gets to ack on (RTBuddy's `_iopValidate`
/// waits the nub's `timeout`, 20 s by default).
const WAKE_WAIT_MS: i64 = 2000;

#[versions(AGX)]
impl GpuManager::ver {
    /// Counts a job's run in, after any system sleep: a run that meets a
    /// sleep waits for the wake. The count and the sleep flag are each
    /// written before the other is read, with a full fence between, so either
    /// the sleep sees the run or the run sees the sleep. Counted out when the
    /// guard drops.
    pub(crate) fn g15_run_gate(&self) -> G15RunGate<'_> {
        loop {
            if !self.g15.asleep.load(Ordering::Acquire) {
                self.g15.running.fetch_add(1, Ordering::Relaxed);
                fence(Ordering::SeqCst);
                if !self.g15.asleep.load(Ordering::Relaxed) {
                    return G15RunGate(&self.g15.running);
                }
                self.g15.running.fetch_sub(1, Ordering::Release);
            }
            crate::regs::tr::inc(&crate::regs::tr::GATE);
            let mut g = self.g15.sleep_lock.lock();
            while self.g15.asleep.load(Ordering::Acquire) {
                // Called from the scheduler's workers, which take no signals.
                let _ = self
                    .g15
                    .sleep_cv
                    .wait_interruptible_timeout(&mut g, kernel::time::msecs_to_jiffies(1000));
            }
        }
    }

    /// Opens submission and the control ring again after a sleep or a
    /// refused one.
    fn g15_sleep_open(&self) {
        self.g15.ctl_quiet.store(false, Ordering::Release);
        self.g15.asleep.store(false, Ordering::Release);
        let _g = self.g15.sleep_lock.lock();
        self.g15.sleep_cv.notify_all();
    }

    /// The scratch's rings saved to DRAM and the host pointed at the copy
    /// (`G15Scratch::save`). The poller reads every ring's indices under
    /// `ring_stall`, so none is reading the SRAM when the base moves; the
    /// other ring paths are closed by then: the submits by the run gate and
    /// the idle, the recovery's dump by the idle (no host stop), debugfs's
    /// readers by the freezer. Returns the words copied.
    fn g15_scratch_save(&self) -> usize {
        let _scan = self.g15.ring_stall.lock();
        self.g15.scratch.save()
    }

    /// The host pointed at the scratch again, its rings' words written back
    /// first with `write` (`G15Scratch::back`), under `ring_stall` as
    /// `g15_scratch_save`. Returns the words written.
    fn g15_scratch_back(&self, write: bool) -> usize {
        let _scan = self.g15.ring_stall.lock();
        self.g15.scratch.back(write)
    }

    /// [tr] Each command ring's home (the scratch or the RAM ring area, or
    /// the scratch's DRAM copy during a sleep) and its write, read and CFI
    /// words: debugfs `asahi/tr_rings`, one line a ring.
    pub(crate) fn g15_tr_rings_show(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        for k in 0..fw::g15::RINGS {
            let home = match self.g15.scratch.ring(k) {
                None => "ram",
                Some(p) if self.g15.scratch.sram_and_copy().is_some_and(|(s, _)| s == p) => "scratch",
                Some(_) => "copy",
            };
            let base = self.g15_ring_base(k);
            let wp = base.wrapping_add(k * fw::g15::RING_STRIDE);
            let rp = base.wrapping_add(fw::g15::RING_REGION2_OFF + 16 * k);
            self.g15_ring_clean(k, wp.cast_const(), 4);
            self.g15_ring_clean(k, rp.cast_const(), 16);
            // SAFETY: in-bounds u32 reads of the 128 KiB ring region.
            let (w, r, c) = unsafe {
                (
                    (wp as *const u32).read_volatile(),
                    (rp as *const u32).read_volatile(),
                    (rp.wrapping_add(8) as *const u32).read_volatile(),
                )
            };
            writeln!(
                f,
                "ring {k} row {} class {} {home} write {w} read {r} cfi {c}",
                k % fw::g15::ROWS,
                ["ta", "3d", "cl"][k / fw::g15::ROWS]
            )?;
        }
        Ok(())
    }

    // Nothing left for the firmware: no run in progress, no job pending or
    // staged, nothing held back, no host stop, every command ring and the
    // device-control ring consumed. Jobs still waiting for their fences in
    // the scheduler are not the firmware's: their runs wait at the gate.
    #[ver(V >= V27_2)]
    fn g15_sleep_idle(&self) -> bool {
        let ctl_next = *self.g15.ctl_next.lock();
        self.g15.running.load(Ordering::Acquire) == 0
            && self.g15.transit.load(Ordering::Acquire) == 0
            && self.g15.pending.lock().is_empty()
            && self.g15.deferred.lock().is_empty()
            && self.g15.pb_grow_reqs.lock().is_empty()
            && self.g15.chan_errs.lock().is_empty()
            && !self.g15_fw_stopped()
            && (0..fw::g15::RINGS).all(|k| self.g15_ring_unconsumed(k).is_none())
            && self.g15_ctl_consumed(Some(ctl_next))
    }

    /// Puts the firmware to sleep for a system sleep, with `stop_cpu`
    /// stopping the coprocessor's CPU: an error refuses the sleep, the
    /// firmware left running. 27.2 only, the one traced; nothing on 14.7.
    pub(crate) fn g15_sleep_enter(&self, stop_cpu: &dyn Fn() -> Result<(u32, bool)>) -> Result {
        #[ver(V >= V27_2)]
        if true {
            return self.g15_sleep_enter_272(stop_cpu);
        }
        let _ = stop_cpu;
        Ok(())
    }

    // `g15_sleep_enter` on 27.2.
    #[ver(V >= V27_2)]
    fn g15_sleep_enter_272(&self, stop_cpu: &dyn Fn() -> Result<(u32, bool)>) -> Result {
        let dev = self.dev.as_ref();
        if self.is_crashed() {
            // Nothing to put to sleep, but the domain goes off all the same.
            self.g15_scratch_save();
            if let Some(guard) = self.dev.registration_guard() {
                guard.registration_data_with(|d| d.resources.g15_regs_off());
            }
            return Ok(());
        }
        crate::regs::tr::take();
        self.g15.asleep.store(true, Ordering::Relaxed);
        fence(Ordering::SeqCst);

        // Idle, then the control ring closed, then idle again: the gate
        // holds runs only, and the host's own commands (a dead channel's
        // release, a cache flush) would otherwise reach the ring past the
        // first idle, or past the sleep with their doorbell refused.
        let start = Instant::<Monotonic>::now();
        let mut quiet = false;
        let mut quiet_ms = 0;
        loop {
            if self.g15_sleep_idle() {
                if quiet {
                    break;
                }
                // A release pass or a send in progress ends first.
                let _rel = self.g15.releasing.lock();
                let _next = self.g15.ctl_next.lock();
                self.g15.ctl_quiet.store(true, Ordering::Relaxed);
                quiet = true;
                quiet_ms = start.elapsed().as_millis();
                continue;
            }
            if self.is_crashed() || start.elapsed().as_millis() >= IDLE_WAIT_MS {
                dev_err!(
                    dev,
                    "G15: sleep refused: the GPU did not go idle in {IDLE_WAIT_MS} ms\n"
                );
                self.g15_sleep_open();
                return Err(EBUSY);
            }
            self.g15_kick(true);
            fsleep(Delta::from_millis(5));
        }

        let idle_ms = start.elapsed().as_millis();
        // The host's teardown still to come: pools of gone queues (each
        // holds its address space until its reap), dead channels, releases.
        let (_, _, gone, _) = self.g15_uma_held();
        let dead = self.g15.dead_chans.lock().len();
        let releasing = self.g15.releasing.lock().len();

        // The scratch's rings to DRAM before the firmware's sleep, as macOS's
        // power hook copies them before the IOP's: nothing writes them from
        // here on (the run gate holds the submits, the rings are consumed),
        // and the host reads the copy until the wake.
        let t_save = Instant::<Monotonic>::now();
        let saved = self.g15_scratch_save();
        dev_info!(
            dev,
            "[tr] G15 sleep: {saved} scratch ring words copied to DRAM in {} us\n",
            t_save.elapsed().as_micros_ceil()
        );

        // Sent under the lock, its ack looked for without it: RTKit handles
        // the ack in order with the endpoints' messages, whose handler may
        // wait for that lock.
        let sent = {
            let mut guard = self.rtkit.lock();
            match guard.as_mut().as_pin_mut() {
                Some(rtk) => rtk.send_iop_sleep(),
                None => Err(EIO),
            }
        };
        if let Err(e) = sent {
            dev_err!(dev, "G15: sleep refused: SetIOPPower 0x201 not sent: {e:?}\n");
            // The domain stays on: the SRAM holds the rings.
            self.g15_scratch_back(false);
            self.g15_sleep_open();
            return Err(EBUSY);
        }
        let start = Instant::<Monotonic>::now();
        loop {
            let acked = {
                let mut guard = self.rtkit.lock();
                match guard.as_mut().as_pin_mut() {
                    Some(rtk) => rtk.iop_sleep_acked(),
                    None => Err(EIO),
                }
            };
            match acked {
                Ok(true) => break,
                Ok(false) if start.elapsed().as_millis() < ACK_WAIT_MS => {
                    fsleep(Delta::from_millis(1));
                }
                r => {
                    // What the firmware did is not known: left as it is.
                    dev_err!(
                        dev,
                        "G15: sleep refused: SetIOPPower 0x201 not acked ({r:?}); the firmware is left as it is\n"
                    );
                    self.g15_scratch_back(false);
                    self.g15_sleep_open();
                    return Err(EBUSY);
                }
            }
        }

        dev_info!(
            dev,
            "[tr] G15 sleep: idle after {quiet_ms} ms, quiet and idle after {idle_ms} ms, 0x201 acked after {} ms; to come: gone pools {gone}, dead channels {dead}, releases {releasing}\n",
            start.elapsed().as_millis()
        );
        let t_rx = Instant::<Monotonic>::now();
        // The mailbox off and the messages already received handled, as
        // `stopCPU` turns the outbox and the mailbox interrupts off first.
        // Not under the RTKit lock: the handlers run on the queue this waits
        // for, and the ring drain there takes `g15_drain_lock`, `g15_pending`
        // and a channel lock, which a run holds while it rings under that
        // lock (`g15_bell`).
        let rx = self.rtkit.lock().as_ref().map(|rtk| rtk.rx_side());
        if let Some(rx) = rx {
            // SAFETY: the manager's RTKit is set once at its init and dropped
            // only with the manager, which `self` borrows; no lock is held.
            unsafe { rx.stop() };
        }
        dev_info!(
            dev,
            "[tr] G15 sleep: rx stopped without the RTKit lock in {} ms\n",
            t_rx.elapsed().as_millis()
        );
        let (status, idle) = match stop_cpu() {
            Ok(r) => r,
            Err(e) => {
                // Asleep with RUN set: no doorbell wakes it, and it cannot be
                // restarted.
                dev_err!(
                    dev,
                    "G15: the coprocessor's CPU control is not mapped ({e:?}); GPU marked crashed\n"
                );
                self.crashed.store(true, Ordering::Relaxed);
                self.event_manager.fail_all(workqueue::WorkError::NoDevice);
                self.g15_scratch_back(false);
                self.g15_sleep_open();
                return Err(EBUSY);
            }
        };
        if !idle {
            dev_warn!(
                dev,
                "G15: the coprocessor did not idle after its sleep ack (CPU_STATUS {status:#x}); stopped\n"
            );
        }
        {
            let mut guard = self.rtkit.lock();
            if let Some(rtk) = guard.as_mut().as_pin_mut() {
                rtk.iop_slept();
            }
        }
        self.g15.fw_asleep.store(true, Ordering::Release);
        // Last: genpd may power the domain off from `suspend_noirq` on.
        if let Some(guard) = self.dev.registration_guard() {
            guard.registration_data_with(|d| d.resources.g15_regs_off());
        }
        dev_info!(
            dev,
            "G15: firmware asleep (mode {}, CPU_STATUS {status:#x}; {} scratch ring words in DRAM)\n",
            G15_SLEEP_MODE.load(Ordering::Relaxed),
            saved
        );
        Ok(())
    }

    /// Starts the firmware again after `g15_sleep_enter`, with `start_cpu`
    /// setting the coprocessor's RUN; nothing when it was not put to sleep.
    /// A firmware that does not come back is marked crashed, so submissions
    /// fail instead of waiting.
    pub(crate) fn g15_sleep_wake(&self, start_cpu: &dyn Fn() -> Result) -> Result {
        if !self.g15.fw_asleep.load(Ordering::Acquire) {
            // A crashed firmware's sleep closed the registers and saved the
            // scratch alone (both no-ops when they were not).
            if let Some(guard) = self.dev.registration_guard() {
                guard.registration_data_with(|d| d.resources.g15_regs_on());
            }
            self.g15_scratch_back(true);
            return Ok(());
        }
        let dev = self.dev.as_ref();

        // The MMU configuration block, before the core runs: macOS does not
        // program it again on a wake (its `setupMMUConfig` runs from
        // `AGXSecureMonitor::init`), so it is checked, and programmed only if
        // its gate reads 0, as at probe.
        // Then the registers open, the TTBA invalidations that waited
        // written, before the core runs.
        if let Some(guard) = self.dev.registration_guard() {
            guard.registration_data_with(|d| {
                Self::g15_setup_mmu(&self.dev, &d.resources, &self.uat);
                let ttba = d.resources.g15_regs_on();
                let [n, fault, tlbi, ctl, rel, gate] = crate::regs::tr::take();
                dev_info!(
                    dev,
                    "[tr] G15 wake: TTBA invalidations deferred {n} (contexts {ttba:#x}, replayed), fault reads refused {fault}, UAT TLBIs while closed {tlbi}; held: device-control sends {ctl}, release passes {rel}, runs at the gate {gate}\n"
                );
            });
        }
        // The scratch's rings back before the core runs: its resume reads
        // them and writes its own read and CFI words back from DRAM.
        if let Some((n, d, nz, z, first)) = self.g15.scratch.tr_cmp(false) {
            dev_info!(
                dev,
                "[tr] G15 wake: the scratch after the power cycle: {d} of {n} ring words differ from the sleep's copy ({nz} non-zero in the copy, {z} zero now; first {first:x?})\n"
            );
        }
        let t_back = Instant::<Monotonic>::now();
        let restored = self.g15_scratch_back(true);
        dev_info!(
            dev,
            "[tr] G15 wake: {restored} scratch ring words written back in {} us\n",
            t_back.elapsed().as_micros_ceil()
        );

        let t0 = Instant::<Monotonic>::now();
        let r = (|| -> Result<bool> {
            {
                let mut guard = self.rtkit.lock();
                let rtk = guard.as_mut().as_pin_mut().ok_or(EIO)?;
                rtk.iop_resuming()?;
            }
            start_cpu()?;
            // RTBuddy's `_iopValidate`: the ack to on, a hello answered on
            // the way. Polled with the lock dropped between tries.
            let hello = loop {
                let back = {
                    let mut guard = self.rtkit.lock();
                    guard.as_mut().as_pin_mut().ok_or(EIO)?.iop_resumed()?
                };
                match back {
                    Some(hello) => break hello,
                    None if t0.elapsed().as_millis() < WAKE_WAIT_MS => {
                        fsleep(Delta::from_millis(1));
                    }
                    None => return Err(ETIME),
                }
            };
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().ok_or(EIO)?;
            if hello {
                // A restart that said hello mapped its endpoints again:
                // they start again, as RTBuddy's `_buildRollCall` replays
                // them (a no-op for an endpoint whose kept state is
                // started). Not the AP's power state: the firmware kept it,
                // and a SetAPPower that repeats it aborts the firmware
                // ("Invalid AP power", `sub_FFFFFC000004BCB4`), build 2's
                // ETIME. Nor the init message: macOS sends it once, from
                // `AGXFirmwareKextRTBuddy::enableEndpoints` at the
                // endpoint's first match.
                rtk.as_mut().start_endpoint(EP_FIRMWARE)?;
                rtk.as_mut().start_endpoint(EP_DOORBELL)?;
            }
            // The keep-awake count is the firmware's own, in DRAM: its one
            // writer, the CAS in `sub_FFFFFC000004EBA4`, is not on the resume
            // path. One more reference costs nothing; one missing would let
            // the IOP hibernate at its first idle, past any doorbell.
            rtk.as_mut().hold_awake()?;
            Ok(hello)
        })();

        self.g15.fw_asleep.store(false, Ordering::Release);
        let ms = t0.elapsed().as_millis();
        if r.is_ok() {
            if let Some((n, d, _, _, first)) = self.g15.scratch.tr_cmp(true) {
                dev_info!(
                    dev,
                    "[tr] G15 awake: the rings' read and CFI words: {d} of {n} differ from the sleep's copy (first {first:x?})\n"
                );
            }
        }
        match &r {
            Ok(hello) => dev_info!(
                dev,
                "G15: firmware awake ({}, {ms} ms; {restored} scratch ring words restored)\n",
                if *hello { "through a hello" } else { "in place" }
            ),
            Err(e) => {
                dev_err!(
                    dev,
                    "G15: the firmware did not come back from the sleep: {e:?} after {ms} ms; GPU marked crashed\n"
                );
                self.crashed.store(true, Ordering::Relaxed);
                self.event_manager.fail_all(workqueue::WorkError::NoDevice);
            }
        }
        self.g15_sleep_open();
        self.g15_kick(true);
        r.map(|_| ())
    }
}
