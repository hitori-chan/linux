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
//! Only the domain's power-off resets the parked core, and genpd gives it
//! only at the `suspend_noirq` of the domain's last device (the GPU's
//! mailbox), so a sleep aborted after `g15_sleep_enter` wakes a firmware
//! that cannot answer. Such a firmware stays asleep, submission closed,
//! until the next sleep's power cycle (`g15_sleep_wake`).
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
/// How long the firmware gets to acknowledge SetIOPPower 0x201: RTBuddy's
/// watchdog period, its node's `timeout` or 20 s (`_initConfigEDT`), which
/// `_waitForRemoteStateBlocking` waits a period at a time while the IOP's
/// messages keep coming (`IOSlaveEndpoint::checkForWork` handled one); one
/// period here, the host's work all done before the send. The
/// firmware acks once its MCW is idle and parks right after, so a host that
/// gave up sooner could leave it parked while it believes it runs, which
/// only a power cycle restarts; past the wait the GPU is taken for crashed.
const ACK_WAIT_MS: i64 = 20000;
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

    // Nothing left for the firmware: no run in progress, no job pending or
    // staged, nothing held back, no host stop, every command ring and the
    // device-control ring consumed. Jobs still waiting for their fences in
    // the scheduler are not the firmware's: their runs wait at the gate.
    fn g15_sleep_idle(&self) -> bool {
        let ctl_next = *self.g15.ctl_next.lock();
        self.g15.running.load(Ordering::Acquire) == 0
            && self.g15.transit.load(Ordering::Acquire) == 0
            && self.g15.pending.lock().is_empty()
            && {
                // A tracked job sits here until a walk merges it (`g15_track`).
                let incoming = self.g15.incoming.lock();
                incoming.is_empty()
            }
            && {
                // An advance the poller has taken out empties the list while
                // it stages: its count, set and cleared under this lock, keeps
                // it seen until it is done.
                let deferred = self.g15.deferred.lock();
                deferred.is_empty() && self.g15.deferred_out.load(Ordering::Relaxed) == 0
            }
            && self.g15.pb_grow_reqs.lock().is_empty()
            && self.g15.chan_errs.lock().is_empty()
            && self.g15.ctl_unsent.lock().is_empty()
            && !self.g15_fw_stopped()
            && (0..fw::g15::RINGS).all(|k| self.g15_ring_unconsumed(k).is_none())
            && self.g15_ctl_consumed(Some(ctl_next))
    }

    /// Puts the firmware to sleep for a system sleep, with `stop_cpu`
    /// stopping the coprocessor's CPU: an error refuses the sleep, the
    /// firmware left running, or marked crashed once it has the 0x201 and
    /// does not ack it or cannot be stopped.
    pub(crate) fn g15_sleep_enter(&self, stop_cpu: &dyn Fn() -> Result<(u32, bool)>) -> Result {
        let dev = self.dev.as_ref();
        if self.is_crashed() {
            // Nothing to put to sleep, but the domain goes off all the same.
            self.g15_scratch_save();
            if let Some(guard) = self.dev.registration_guard() {
                guard.registration_data_with(|d| d.resources.g15_regs_off());
            }
            return Ok(());
        }
        if self.g15.fw_asleep.load(Ordering::Acquire) {
            // Still asleep from a wake whose domain did not go off (a sleep
            // aborted after this callback, `g15_sleep_wake`): submission is
            // closed, the mailbox and the CPU stopped. This sleep's power
            // cycle is the one that restarts it.
            let saved = self.g15_scratch_save();
            if let Some(guard) = self.dev.registration_guard() {
                guard.registration_data_with(|d| d.resources.g15_regs_off());
            }
            dev_info!(
                dev,
                "G15: firmware still asleep from the last sleep ({saved} scratch ring words in DRAM)\n"
            );
            return Ok(());
        }
        self.g15.asleep.store(true, Ordering::Relaxed);
        fence(Ordering::SeqCst);

        // Idle, then the control ring closed, then idle again: the gate
        // holds runs only, and the host's own commands (a dead channel's
        // release, a cache flush) would otherwise reach the ring past the
        // first idle, or past the sleep with their doorbell refused.
        let start = Instant::<Monotonic>::now();
        let mut quiet = false;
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

        // The scratch's rings to DRAM before the firmware's sleep, as macOS's
        // power hook copies them before the IOP's: nothing writes them from
        // here on (the run gate holds the submits, the rings are consumed),
        // and the host reads the copy until the wake.
        let saved = self.g15_scratch_save();

        // Sent under the lock, its ack looked for without it: RTKit handles
        // the ack in order with the endpoints' messages, whose handler may
        // wait for that lock. An idle release that dropped the keep-awake
        // reference has it taken back first, as `g15_send` does before any
        // message: the management message wakes a hibernated coprocessor and
        // the 0x201 queues behind it, so the firmware sleeps from the state
        // the sleep was traced in (#774). macOS holds no reference, and
        // whether its RTBuddy sends 0x201 to a hibernated IOP is not traced.
        // The count is the firmware's, kept in DRAM through the sleep
        // (`apple_rtkit_management_rx_epmap` takes none at a warm restart),
        // so the reference stays held after the wake until the next release.
        let sent = {
            let mut guard = self.rtkit.lock();
            match guard.as_mut().as_pin_mut() {
                Some(mut rtk) => {
                    let mut r = Ok(());
                    if self.g15.awake_released.load(Ordering::Relaxed) {
                        r = rtk.as_mut().hold_awake();
                        if r.is_ok() {
                            self.g15.awake_released.store(false, Ordering::Relaxed);
                        }
                    }
                    r.and_then(|()| rtk.send_iop_sleep())
                }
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
                    // macOS takes a missing ack for a crashed coprocessor:
                    // "No response to AP power notification" is an NMI to the
                    // IOP and its status set to 0x8001 (`_signalApPowerGated`
                    // 0xfffffe000b79fb08, `RTBuddy::_signalNmi`
                    // 0xfffffe000b78e6e0, rda `RTBuddy_272`). A firmware
                    // that acks later parks with RUN set, where no doorbell
                    // reaches it: taken for crashed here too, so no job waits
                    // on it.
                    dev_err!(
                        dev,
                        "G15: sleep refused: SetIOPPower 0x201 not acked in {ACK_WAIT_MS} ms ({r:?}); GPU marked crashed\n"
                    );
                    self.crashed.store(true, Ordering::Relaxed);
                    self.event_manager.fail_all(workqueue::WorkError::NoDevice);
                    self.g15_scratch_back(false);
                    self.g15_sleep_open();
                    return Err(EBUSY);
                }
            }
        }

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

    /// Whether the GPU's domain is on, as genpd last set it: a power-on that
    /// failed, at the sleep's resume or a power cycle's, leaves it off (m3's
    /// `genpd_sync_power_on`), and a read or write of the off region SErrors.
    fn g15_powered(&self) -> bool {
        let pdev: &kernel::platform::Device = self.dev.as_ref();
        let dev: &kernel::device::Device = pdev.as_ref();
        // SAFETY: The device is bound for as long as the GPU manager lives.
        unsafe { kernel::bindings::apple_pd_cycle_powered(dev.as_raw()) }
    }

    /// Closes the registers: the domain is off, or goes off in the power
    /// cycle next, with their gate open (a wake before opened it); a TTBA
    /// invalidation waits for the wake.
    fn g15_sleep_unpowered(&self) {
        if let Some(guard) = self.dev.registration_guard() {
            guard.registration_data_with(|d| d.resources.g15_regs_off());
        }
    }

    /// The power cycle's outcome (`PdCycle`'s callback, with the device's
    /// lock): a domain that did not power on again closes the registers.
    pub(crate) fn g15_sleep_power(&self, on: bool) {
        if !on {
            self.g15_sleep_unpowered();
        }
    }

    /// Whether the GPU needs a power cycle: its firmware still asleep (put to
    /// sleep, and not back), or its domain off.
    pub(crate) fn g15_sleep_held(&self) -> bool {
        self.g15.fw_asleep.load(Ordering::Acquire) || !self.g15_powered()
    }

    /// Starts the firmware again after `g15_sleep_enter`, with `start_cpu`
    /// setting the coprocessor's RUN; nothing when it was not put to sleep.
    /// A firmware that crashed is marked crashed, so submissions fail instead
    /// of waiting. One that does not answer at all is taken to have missed
    /// its power cycle: only the domain's power-off resets the parked core
    /// (#740, #743), and genpd powers GFX off only at the last `suspend_noirq`
    /// of its devices, so a sleep aborted after `g15_sleep_enter` (a wakeup
    /// event, a device's failed suspend) wakes it without one. Then it stays
    /// asleep, `stop_cpu` clearing RUN again and submission closed, until the
    /// next sleep's power cycle, as G16 and G17 are said to keep a firmware that
    /// a refused sleep stopped.
    pub(crate) fn g15_sleep_wake(
        &self,
        start_cpu: &dyn Fn() -> Result,
        stop_cpu: &dyn Fn() -> Result<(u32, bool)>,
    ) -> Result {
        if !self.g15_powered() {
            dev_err!(
                self.dev.as_ref(),
                "G15: the GPU's domain did not power on after the sleep: its registers stay closed until a power cycle powers it on\n"
            );
            self.g15_sleep_unpowered();
            return Ok(());
        }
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
                d.resources.g15_regs_on();
            });
        }
        // The scratch's rings back before the core runs: its resume reads
        // them and writes its own read and CFI words back from DRAM.
        let restored = self.g15_scratch_back(true);

        let t0 = Instant::<Monotonic>::now();
        let r = (|| -> Result<bool> {
            {
                let mut guard = self.rtkit.lock();
                let rtk = guard.as_mut().as_pin_mut().ok_or(EIO)?;
                rtk.prepare_resume()?;
            }
            start_cpu()?;
            // RTBuddy's `_iopValidate`: the ack to on, a hello answered on
            // the way. Polled with the lock dropped between tries. A restart
            // that said hello mapped its endpoints again, and RTKit starts
            // the started ones again, as RTBuddy's `_buildRollCall` replays
            // them (a no-op for an endpoint whose kept state is started).
            // Not the AP's power state: the firmware kept it, and a
            // SetAPPower that repeats it aborts the firmware ("Invalid AP
            // power", `sub_FFFFFC000004BCB4`). Nor the init message: macOS
            // sends it once, from `AGXFirmwareKextRTBuddy::enableEndpoints` at
            // the endpoint's first match. Nor a keep-awake reference: the
            // count is the firmware's own, in DRAM (its one writer, the CAS in
            // `sub_FFFFFC000004EBA4`, is not on the resume path).
            loop {
                let back = {
                    let mut guard = self.rtkit.lock();
                    guard.as_mut().as_pin_mut().ok_or(EIO)?.iop_resumed()?
                };
                match back {
                    Some(hello) => break Ok(hello),
                    None if t0.elapsed().as_millis() < WAKE_WAIT_MS => {
                        fsleep(Delta::from_millis(1));
                    }
                    None => break Err(ETIME),
                }
            }
        })();

        let ms = t0.elapsed().as_millis();
        if matches!(r, Err(e) if e == ETIME) {
            // No answer at all: the mailbox stopped again (no lock held
            // here) and RUN cleared, the domain left on, the host back on
            // the copy, which the power cycle does not lose; the RTKit
            // state stays the sleep's, so the next wake takes the same path.
            let rx = self.rtkit.lock().as_ref().map(|rtk| rtk.rx_side());
            if let Some(rx) = rx {
                // SAFETY: as in `g15_sleep_enter`: the manager's RTKit lives
                // as long as `self`; no lock is held.
                unsafe { rx.stop() };
            }
            let status = stop_cpu().map(|(status, _)| status);
            {
                let _scan = self.g15.ring_stall.lock();
                self.g15.scratch.to_copy();
            }
            // The cycle that restarts it powers the domain off: no register
            // access from here to the wake after it.
            self.g15_sleep_unpowered();
            dev_err!(
                dev,
                "G15: the firmware did not answer in {ms} ms after RUN (CPU_STATUS {status:x?}): its domain did not power-cycle; held asleep until a power cycle\n"
            );
            return Ok(());
        }
        self.g15.fw_asleep.store(false, Ordering::Release);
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
