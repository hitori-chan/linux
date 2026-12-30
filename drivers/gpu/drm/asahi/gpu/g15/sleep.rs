// SPDX-License-Identifier: GPL-2.0-only

//! The firmware through a suspend to RAM, in macOS 27.3's order.
//!
//! macOS (`AGXG15C_273`, `RTBuddy_273`, `KC_AppleA7IOP_273`): submission
//! closed (`powerTransitionStart`), the Fender scratch copied to DRAM and the
//! host's ring pointers with it (`backupFenderScratchRAM`
//! 0xfffffe0008ba3590), SetIOPPower 0x201 and its ack, the mailbox off, the
//! core's idle waited for, RUN off (`AppleA7IOP::stopCPU`
//! 0xfffffe0008c26110). The wake: the scratch's region 1 back
//! (`restoreFenderScratchRAM` 0xfffffe0008ba2e6c), the mailbox on, RUN, the
//! firmware's own ack to on, a hello answered on the way; no init message and
//! no AP power state, on whose repeat the firmware aborts.
//!
//! After the ack the firmware parks in a `wfi` loop that only its domain's
//! power cycle leaves (#740, #743), so the wake needs one: the sleep itself,
//! or, for an entry that returned with the power on, a cycle of the domain
//! (`apple_pd_cycle()`). Both are done at the end of the system's sleep
//! (`g15_s2r_back`), the submissions waiting at the run gate till then.
//!
//! The firmware's wake writes the PMP's table before it acks (`armfw_g15c_273`
//! `sub_FFFFFC0000037E20` at 0xfffffc000003832c: +0x568, +0x258 of the PTD's
//! configuration window), which is in the PMP's power domain: with the PMP
//! lost the core is not started.

use super::*;
use core::sync::atomic::Ordering;
use kernel::time::{delay::fsleep, Delta};

/// A run counted in by `g15_run_gate`, counted out when dropped.
pub(crate) struct G15RunGate<'a>(&'a AtomicU32);

impl Drop for G15RunGate<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::Release);
    }
}

/// How long the GPU gets to finish its work before a sleep is refused.
const IDLE_WAIT_MS: i64 = 3000;
/// How long the firmware gets to ack 0x201: RTBuddy's watchdog period
/// (`_initConfigEDT`). One that acks later parks with RUN set.
const ACK_WAIT_MS: i64 = 20000;
/// How long the restarted firmware gets to ack on.
const WAKE_WAIT_MS: i64 = 2000;

#[versions(AGX)]
impl GpuManager::ver {
    /// Counts a job's run in, after any suspend to RAM: a run that meets one
    /// waits for its end. The count and the sleep's flag are each written
    /// before the other is read, all four sequentially consistent: either the
    /// sleep sees the run or the run sees the sleep.
    pub(crate) fn g15_run_gate(&self) -> G15RunGate<'_> {
        loop {
            self.g15.running.fetch_add(1, Ordering::SeqCst);
            let gate = G15RunGate(&self.g15.running);
            if !self.g15.asleep.load(Ordering::SeqCst) {
                return gate;
            }
            drop(gate);
            let mut g = self.g15.sleep_lock.lock();
            while self.g15.asleep.load(Ordering::Acquire) {
                // The scheduler's workers take no signals.
                let _ = self
                    .g15
                    .sleep_cv
                    .wait_interruptible_timeout(&mut g, kernel::time::msecs_to_jiffies(1000));
            }
        }
    }

    /// Opens submission and the control ring again.
    fn g15_sleep_open(&self) {
        self.g15.ctl_quiet.store(false, Ordering::Release);
        self.g15.asleep.store(false, Ordering::Release);
        let _g = self.g15.sleep_lock.lock();
        self.g15.sleep_cv.notify_all();
    }

    /// The GPU is lost: every job fails, those at the gate included.
    fn g15_sleep_lost(&self) {
        self.g15_lost();
        self.g15.fw_asleep.store(false, Ordering::Release);
        self.g15_sleep_open();
        self.g15_kick(true);
    }

    /// Runs `f` on the GPU's registers.
    fn g15_sleep_regs(&self, f: impl FnOnce(&regs::Resources<'_>)) {
        if let Some(guard) = self.dev.registration_guard() {
            guard.registration_data_with(|d| f(&d.resources));
        }
    }

    /// The scratch's rings saved to DRAM, the host pointed at the copy
    /// (`G15Scratch::save`). The poller reads every
    /// ring's indices under `ring_stall`, so none is reading the SRAM when the
    /// base moves; the submits are held by the gate, debugfs by the freezer.
    fn g15_scratch_save(&self) {
        let _scan = self.g15.ring_stall.lock();
        self.g15.scratch.save();
    }

    /// The host pointed at the scratch again, the words written back first
    /// with `write` (`G15Scratch::back`); returns the words written.
    fn g15_scratch_back(&self, write: bool) -> usize {
        let _scan = self.g15.ring_stall.lock();
        self.g15.scratch.back(write)
    }

    /// Nothing left for the firmware: no run in progress, no job in transit,
    /// pending or held back, no answer owed, no host stop, every ring
    /// consumed. Jobs still waiting for their fences in the scheduler are not
    /// the firmware's: their runs wait at the gate. The control ring last: an
    /// answer the poller was sending is in it by then.
    fn g15_sleep_idle(&self) -> bool {
        let idle = self.g15.running.load(Ordering::SeqCst) == 0
            && self.g15.transit.load(Ordering::Acquire) == 0
            && self.g15_pending().is_empty()
            && {
                // The poller's count of the advances it has taken out, set
                // and cleared under this lock.
                let deferred = self.g15.deferred.lock();
                deferred.is_empty() && self.g15.deferred_out.load(Ordering::Relaxed) == 0
            }
            // A killed job's error, in the ring by the time its stamps let the
            // walk retire it, wants an answer. A drain moves the read index
            // once it has filled the lists below.
            && !self.g15_events_unread()
            && self.g15.pb_grow_reqs.lock().is_empty()
            && self.g15.chan_errs.lock().is_empty()
            && !self.g15_fw_stopped()
            // Not idle but lost, and no read of the SRAM (`g15_crash_dump`).
            && !self.is_crashed()
            && (0..fw::g15::RINGS).all(|k| self.g15_ring_unconsumed(k).is_none())
            // After its list, which is emptied with this raised.
            && self.g15.answering.load(Ordering::Acquire) == 0;
        if !idle {
            return false;
        }
        let ctl_next = *self.g15.ctl_next.lock();
        self.g15_ctl_consumed(Some(ctl_next))
    }

    /// Waits for the GPU's idle, closes the control ring to the host's own
    /// commands (a channel's release, a flush), and waits again: one of them
    /// past the first idle would power the GPU up under the 0x201, on which
    /// the firmware aborts.
    fn g15_sleep_quiesce(&self) -> Result {
        let start = Instant::<Monotonic>::now();
        let mut quiet = false;
        loop {
            // A record that came without a notification would hold the sleep up.
            if self.g15_events_unread() {
                self.g15_drain_fw_rings();
            }
            if self.g15_sleep_idle() {
                if quiet {
                    return Ok(());
                }
                // A release pass or a send in progress ends first.
                let _rel = self.g15.releasing.lock();
                let _next = self.g15.ctl_next.lock();
                self.g15.ctl_quiet.store(true, Ordering::Relaxed);
                quiet = true;
                continue;
            }
            if self.is_crashed() || start.elapsed().as_millis() >= IDLE_WAIT_MS {
                return Err(EBUSY);
            }
            fsleep(Delta::from_millis(5));
        }
    }

    /// SetIOPPower 0x201 and its ack. Sent under the RTKit lock, the ack
    /// looked for with it dropped between tries: RTKit handles it in order
    /// with the endpoints' messages, whose handler may wait for that lock. A
    /// keep-awake reference the idle release dropped is taken back first, as
    /// `g15_send` does: it wakes a hibernated coprocessor, and its count, the
    /// firmware's, goes through the sleep in DRAM. An error before the send
    /// is EBUSY.
    fn g15_sleep_fw(&self) -> Result {
        {
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().ok_or(EBUSY)?;
            if self.g15.awake_released.load(Ordering::Relaxed) {
                rtk.as_mut().hold_awake().map_err(|_| EBUSY)?;
                self.g15.awake_released.store(false, Ordering::Relaxed);
            }
            rtk.send_iop_sleep().map_err(|_| EBUSY)?;
        }
        let start = Instant::<Monotonic>::now();
        loop {
            let acked = {
                let mut guard = self.rtkit.lock();
                guard.as_mut().as_pin_mut().ok_or(EIO)?.iop_sleep_acked()
            };
            if acked.map_err(|_| EIO)? {
                return Ok(());
            }
            if start.elapsed().as_millis() >= ACK_WAIT_MS {
                return Err(ETIME);
            }
            fsleep(Delta::from_millis(1));
        }
    }

    /// The late suspend of a suspend to RAM: the firmware put to sleep, its
    /// mailbox off, its CPU stopped with `stop_cpu` and the registers closed.
    /// Returns whether the CPU is stopped: for a GPU that had crashed, only if
    /// an earlier sleep left it so. An error refuses the sleep: the GPU runs
    /// on, or is lost if the firmware has the 0x201 and does not ack it, or
    /// starts again in `g15_s2r_back` if its CPU did not stop.
    pub(crate) fn g15_s2r_stop(&self, stop_cpu: &dyn Fn() -> Result<(u32, bool)>) -> Result<bool> {
        let dev = self.dev.as_ref();
        if self.is_crashed() {
            self.g15_sleep_regs(|r| {
                if r.g15_regs_off() {
                    self.g15.crash_closed.store(true, Ordering::Relaxed);
                }
            });
            let off = self.g15.cpu_off.load(Ordering::Relaxed);
            dev_info!(
                dev,
                "GPU crashed before the sleep: left as it is, its CPU stopped: {off}\n"
            );
            return Ok(off);
        }
        self.g15.asleep.store(true, Ordering::SeqCst);
        if self.g15_sleep_quiesce().is_err() {
            dev_err!(
                dev,
                "GPU sleep refused: not idle in {IDLE_WAIT_MS} ms\n"
            );
            self.g15_sleep_open();
            self.g15_kick(true);
            return Err(EBUSY);
        }

        self.g15_scratch_save();
        if let Err(e) = self.g15_sleep_fw() {
            dev_err!(dev, "GPU sleep refused: the firmware's 0x201: {e:?}\n");
            self.g15_scratch_back(false);
            if e == EBUSY {
                self.g15_sleep_open();
                self.g15_kick(true);
            } else {
                self.g15_sleep_lost();
            }
            return Err(EBUSY);
        }

        // The mailbox off as `stopCPU` has it: its receive enable, then its
        // interrupt, the messages already received handled. The last not
        // under the RTKit lock, which their handlers' paths take.
        let rx = {
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().ok_or(EIO)?;
            rtk.as_mut().mbox_recv(false);
            rtk.rx_side()
        };
        // SAFETY: the manager's RTKit is set once at its init and dropped only
        // with the manager, which `self` borrows; no lock is held.
        unsafe { rx.stop() };
        let cpu = stop_cpu();
        self.g15.cpu_off.store(cpu.is_ok(), Ordering::Relaxed);
        self.g15.fw_asleep.store(true, Ordering::Release);
        self.g15_sleep_regs(|r| {
            r.g15_regs_off();
        });
        if let Err(e) = cpu {
            // The last step takes no power of a GPU whose CPU may run, and
            // nothing but a loss of it leaves the firmware's park. So no
            // sleep: its end, already due, cycles the domain and starts the
            // firmware, or fails the jobs.
            dev_err!(dev, "GPU sleep refused: its CPU not stopped: {e:?}\n");
            return Err(EBUSY);
        }
        Ok(true)
    }

    /// The end of that sleep with the device not to be had: the GPU is lost,
    /// and the jobs at the gate go on to fail. The registers stay closed.
    pub(crate) fn g15_s2r_lost(&self) {
        if self.g15.fw_asleep.load(Ordering::Acquire) {
            self.g15_sleep_lost();
        }
    }

    /// The end of a system sleep in which `g15_s2r_stop` ran: the firmware
    /// started again. `slept`: the sleep took the power; `reset` checks that
    /// it is on again, or cycles it when it never went. An error of `reset`
    /// leaves the GPU untouched, and lost.
    pub(crate) fn g15_s2r_back(
        &self,
        slept: bool,
        reset: &dyn Fn() -> Result,
        start_cpu: &dyn Fn() -> Result,
        stop_cpu: &dyn Fn() -> Result<(u32, bool)>,
    ) {
        let dev = self.dev.as_ref();
        if slept {
            // Its power went: whatever ran does not, until it is started.
            self.g15.cpu_off.store(true, Ordering::Relaxed);
        }
        if !self.g15.fw_asleep.load(Ordering::Acquire) {
            // One that had crashed stays so. Its registers open again where
            // its power never went, for the invalidations.
            if self.g15.crash_closed.swap(false, Ordering::Relaxed) && !slept {
                self.g15_sleep_regs(|r| {
                    r.g15_regs_on();
                });
            }
            return;
        }
        let how = if slept { "the sleep" } else { "a cycle" };
        if let Err(e) = reset() {
            dev_err!(dev, "GPU lost: not started after {how}: {e:?}\n");
            self.g15_sleep_lost();
            return;
        }
        // Before the core runs: the MMU's block checked (completed if its
        // gate reads 0, as at probe), the TTBA invalidations that waited, and
        // the scratch.
        self.g15_sleep_regs(|r| {
            Self::g15_setup_mmu(&self.dev, r, &self.uat);
            r.g15_regs_on();
        });
        let restored = self.g15_scratch_back(true);

        let t0 = Instant::<Monotonic>::now();
        let r = self.g15_sleep_wake(t0, start_cpu);
        let ms = t0.elapsed().as_millis();
        match r {
            Ok(hello) => {
                dev_info!(
                    dev,
                    "GPU awake {} in {ms} ms after {how}, {restored} scratch words back\n",
                    if hello { "through a hello" } else { "in place" }
                );
                self.g15.fw_asleep.store(false, Ordering::Release);
                self.g15_sleep_open();
                // An answer sent while the mailbox was off waits in the ring.
                self.g15_ctl_ring();
                self.g15_kick(true);
            }
            Err(e) => {
                let rx = self.rtkit.lock().as_ref().map(|rtk| rtk.rx_side());
                if let Some(rx) = rx {
                    // SAFETY: as in `g15_s2r_stop`.
                    unsafe { rx.stop() };
                }
                let cpu = stop_cpu();
                self.g15.cpu_off.store(cpu.is_ok(), Ordering::Relaxed);
                dev_err!(
                    dev,
                    "GPU lost: no wake in {ms} ms after {how}: {e:?}, CPU status and idle {cpu:x?}\n"
                );
                self.g15_sleep_lost();
            }
        }
    }

    /// The mailbox on, RUN, and the firmware's ack to on (RTBuddy's
    /// `_iopValidate`), its started endpoints started again if it said hello.
    /// Returns whether it did.
    fn g15_sleep_wake(
        &self,
        t0: Instant<Monotonic>,
        start_cpu: &dyn Fn() -> Result,
    ) -> Result<bool> {
        {
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().ok_or(EIO)?;
            rtk.as_mut().prepare_resume()?;
            rtk.mbox_recv(true);
        }
        self.g15.cpu_off.store(false, Ordering::Relaxed);
        start_cpu()?;
        loop {
            let back = {
                let mut guard = self.rtkit.lock();
                guard.as_mut().as_pin_mut().ok_or(EIO)?.iop_resumed()?
            };
            if let Some(hello) = back {
                return Ok(hello);
            }
            if t0.elapsed().as_millis() >= WAKE_WAIT_MS {
                return Err(ETIME);
            }
            fsleep(Delta::from_millis(1));
        }
    }
}
