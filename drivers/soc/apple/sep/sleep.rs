// SPDX-License-Identifier: GPL-2.0-only
//
// The SEP over a suspend to RAM, in the order of macOS's AppleSEPManager (rda AppleSEPManager_272, not re-read in
// 27.3, where no other database is named). The node is `iop-sep,ascwrap-v6` with `self-power-gate` and
// `cpu-ctrl-filtered`: the SEP gates its own power once it has slept, and there is no CPU register to stop or run it.
//
// The sleep (`_sleepSEPAsync` 0xfffffe0009dacd9c): the clients quiet, the SEP's DART let go, SLEEP and its answer, the
// mailbox off, the wait for the SEP's power gate. The wake (`_setPowerState` 0xfffffe0009db0a84): the DART back, the
// mailbox, then the SEP's own word that its OS is active, which it sends a few ms after the first access: it resumes by
// itself from what it kept in RAM.
//
// The SEP's DART is in its power domain and `dart-sep` has no clock or power gate of its own, so the SEP carries it:
// the IOMMU's device link (DL_FLAG_PM_RUNTIME) follows the SEP's runtime status. Dropped in the suspend, before the
// DART's own, it has the DART saved and left suspended through the system's resume; taken again just before the
// mailbox, it has the DART restored. macOS sets the SEP's mappers inactive and active at the same two places.
//
// Its clients are quiet through every system sleep, s2idle too, from the driver's suspend to its resume (quiesce,
// reopen): they use the sensor, whose SPI controller loses its power in either.
//
// A SEP that cannot sleep ends the suspend. One that slept in an entry that was then given up stays asleep: it has gated
// its block, only a power loss resumes it, and an access to the block does not end. The next real sleep's wake has it
// back. So SLEEP is the last that any driver does for the entry (apple_s2ram_sep_last), after the noirq phase. It is
// answered there only with the pins' power domain on, which macOS never takes: with it off, no answer in 15 s.

use crate::{bio, mesa, proto, State, SepData, CR, POLL_MS, SLEEP_REPLY_MS};
use kernel::{
    bindings,
    error::to_result,
    prelude::*,
    soc::apple::mailbox::Mailbox,
    sync::{atomic::Relaxed, Arc, CondVarTimeoutResult, Mutex, MutexGuard},
    time,
};

/// How long the operations in flight may take to end before a sleep, and again before SLEEP, as `AppleSEPGenericTransfer::disable` waits for
/// the transport's lock (rda AppleSEPGenericTransfer_272 0xfffffe0009d59064, 10 s).
const QUIESCE_MS: u32 = 10_000;
/// The wait for the SEP's power gate (`function-wait_for_power_gate`, 5 s).
const GATE_MS: u32 = 5000;
const GATE_POLL_MS: u32 = 5;
/// The wait for the SEP's OS after a sleep, which takes a few ms.
const OS_ACTIVE_MS: u32 = 5000;

/// ps_sep's power-state word (t6031-pmgr.dtsi's 0xc00), in the PMGR and so readable whatever the SEP's power: bits 3:0
/// the target, 7:4 the actual state, DEV_DISABLE and the bit that reads set while it holds, AUTO_ENABLE: an access
/// powers the block.
const PS_SEP: u64 = 0x2_9228_0c00;
const PS_DEV_DISABLE: u32 = 1 << 10;
const PS_DISABLED: u32 = 1 << 11;
const PS_AUTO_ENABLE: u32 = 1 << 28;

/// The SEP's power, `SepData::sep_power`, and what may be sent in each (may_send).
pub(crate) const PWR_AWAKE: u32 = 0;
/// A system sleep under way: new operations refused (bio::open), those in flight ended; messages still go out.
pub(crate) const PWR_QUIESCING: u32 = 1;
/// SLEEP sent.
pub(crate) const PWR_SLEEPING: u32 = 2;
/// SLEEP answered.
pub(crate) const PWR_ASLEEP: u32 = 3;
/// Its block is up again; its OS-active op opens the endpoints (`SepData::on_message`).
pub(crate) const PWR_RESUMING: u32 = 4;
/// SLEEP or the wake failed: nothing more goes to the SEP this boot (macOS panics).
pub(crate) const PWR_LOST: u32 = 5;

/// Whether a message to `ep` may go out (`SepData::post`). While SLEEP is under way the xART service still answers the
/// SEP's own requests; asleep, waking or lost, nothing goes out but this file's own (`SepData::send_power`).
pub(crate) fn may_send(power: u32, ep: u8) -> bool {
    match power {
        PWR_AWAKE | PWR_QUIESCING => true,
        PWR_SLEEPING => ep == proto::EP_XARM,
        _ => false,
    }
}

/// The SEP's power-state word mapped, read only; unmapped on drop.
struct PsSep(*mut core::ffi::c_void);

impl PsSep {
    fn map() -> Result<PsSep> {
        // SAFETY: a 4-byte mapping of a PMGR register, which the PMGR serves whatever the SEP's power.
        let p = unsafe { bindings::ioremap_np(PS_SEP, 4) };
        if p.is_null() {
            return Err(ENOMEM);
        }
        Ok(PsSep(p))
    }

    fn read(&self) -> u32 {
        // SAFETY: the mapping is live until drop, 4 bytes, aligned.
        unsafe { bindings::readl(self.0.cast_const()) }
    }
}

impl Drop for PsSep {
    fn drop(&mut self) {
        // SAFETY: mapped by ioremap_np in map(), unmapped once.
        unsafe { bindings::iounmap(self.0) };
    }
}

const fn ps_actual(v: u32) -> u32 {
    (v >> 4) & 0xf
}

/// Whether the SEP's block may be accessed after a sleep: not disabled, its target on, and on or gated by its auto-PM,
/// as an idle SEP's word reads on any day (`0x1000030f`). Not enough for a SEP that slept with the SoC awake: the same
/// word, and an access to it did not end (#780).
const fn ps_reachable(v: u32) -> bool {
    v & (PS_DEV_DISABLE | PS_DISABLED) == 0
        && v & 0xf == 0xf
        && (ps_actual(v) == 0xf || v & PS_AUTO_ENABLE != 0)
}

/// pm_runtime.h, which the bindings do not include: the runtime status that a device link's suppliers follow.
mod rpm_ffi {
    extern "C" {
        pub(super) fn __pm_runtime_set_status(
            dev: *mut kernel::bindings::device,
            status: core::ffi::c_uint,
        ) -> core::ffi::c_int;
    }
    /// `enum rpm_status` (pm.h).
    pub(super) const RPM_ACTIVE: core::ffi::c_uint = 0;
    pub(super) const RPM_SUSPENDED: core::ffi::c_uint = 2;
}

/// `SepData::sep_sleep` for `apple_s2ram_sep_last`.
///
/// # Safety
///
/// `data` is the `SepData` of a driver that stays bound through the call.
pub(crate) unsafe extern "C" fn sleep_last(data: *mut core::ffi::c_void) -> core::ffi::c_int {
    // SAFETY: by this function's own requirement.
    let this = unsafe { &*data.cast_const().cast::<SepData>() };
    match this.sep_sleep() {
        Ok(()) => 0,
        Err(e) => e.to_errno(),
    }
}

impl SepData {
    /// Operations may run: the SEP is awake (bio::open).
    pub(crate) fn sep_up(&self) -> bool {
        self.sep_power.load(CR) == PWR_AWAKE
    }

    /// Whether there are clients to quiet: the bring-up done, the SEP awake.
    fn may_quiesce(&self) -> bool {
        self.sep_up()
            && self.bio_ready.load(Relaxed)
            && !self.bio_stopped.load(Relaxed)
            && !self.closing.load(Relaxed)
    }

    /// The SEP's runtime status, which its DART follows through the IOMMU's device link: suspended drops the link's
    /// hold on the DART, active takes it again and so resumes the DART first. The SEP's own runtime PM stays disabled;
    /// only the links' counts move.
    fn dart_status(&self, status: core::ffi::c_uint) -> Result {
        // SAFETY: the device is bound (the PM callbacks' own) and its runtime PM is disabled, as
        // __pm_runtime_set_status requires.
        to_result(unsafe { rpm_ffi::__pm_runtime_set_status(self.dev.as_raw(), status) })
    }

    /// In the suspend, before the DART's own: the SEP lets its DART go if it is to sleep.
    pub(crate) fn dart_release(&self) {
        if self.sep_power.load(CR) != PWR_QUIESCING || self.dart_released.load(Relaxed) {
            return;
        }
        match self.dart_status(rpm_ffi::RPM_SUSPENDED) {
            Ok(()) => self.dart_released.store(true, Relaxed),
            Err(e) => dev_err!(self.dev, "[sep2] sleep: the DART not let go: {:?}\n", e),
        }
    }

    /// The DART taken back, which resumes and restores it.
    fn dart_take(&self) -> Result {
        if self.dart_released.load(Relaxed) {
            self.dart_status(rpm_ffi::RPM_ACTIVE)?;
            self.dart_released.store(false, Relaxed);
        }
        Ok(())
    }

    /// Waits up to `ms` for `f` to answer, asked under `state`'s lock, again at each message (on_message notifies
    /// `wq`) and at least every POLL_MS. A signal pending on the caller (the suspending task's) shortens no wait.
    fn wait_for<R>(&self, ms: u32, mut f: impl FnMut(&mut State) -> Option<R>) -> Option<R> {
        let start = time::Instant::<time::Monotonic>::now();
        let mut st = self.state.lock();
        loop {
            if let Some(r) = f(&mut *st) {
                return Some(r);
            }
            let gone = start.elapsed().as_millis();
            if gone >= i64::from(ms) {
                return None;
            }
            let slice = (i64::from(ms) - gone).clamp(1, i64::from(POLL_MS)) as u32;
            let woke = self
                .wq
                .wait_interruptible_timeout(&mut st, time::msecs_to_jiffies(slice));
            if let CondVarTimeoutResult::Signal { .. } = woke {
                drop(st);
                time::delay::fsleep(time::Delta::from_millis(i64::from(slice)));
                st = self.state.lock();
            }
        }
    }

    /// `m` locked before `start` + QUIESCE_MS, or None.
    fn lock_by<T>(
        m: &Mutex<T>,
        start: time::Instant<time::Monotonic>,
    ) -> Option<MutexGuard<'_, T>> {
        loop {
            if let Some(g) = m.try_lock() {
                return Some(g);
            }
            if start.elapsed().as_millis() >= i64::from(QUIESCE_MS) {
                return None;
            }
            time::delay::fsleep(time::Delta::from_millis(i64::from(POLL_MS)));
        }
    }

    /// The endpoints open again: at the wake, or when the SEP does not sleep after all. A CANCEL that no CAPTURE had
    /// seen when user space froze is lost with it: one restarted at the thaw waits on, for a finger or its window's end.
    fn cancels_off(&self) {
        self.bio_cancel.store(false, Relaxed);
        self.fido_cancel.store(false, CR);
    }

    /// Operations may run again: quiesce undone.
    fn reopen(&self) {
        self.cancels_off();
        self.sep_power.store(PWR_AWAKE, CR);
    }

    /// The suspend given up by quiesce itself, after which the PM core calls no resume of this driver's.
    fn quiesce_abort(&self, why: &str) -> Error {
        self.reopen();
        dev_err!(self.dev, "[sep2] sleep: {}: no sleep\n", why);
        EBUSY
    }

    /// The suspend given up with the SEP awake. Its clients stay quiet until the resume: the sensor's SPI controller is
    /// without power by now.
    fn sleep_abort(&self, why: &str) -> Error {
        self.sep_power.store(PWR_QUIESCING, CR);
        dev_err!(self.dev, "[sep2] sleep: {}: the SEP stays awake\n", why);
        EBUSY
    }

    /// In the suspend of every system sleep, with the sensor's SPI and the SEP's DART still up: the clients' operations
    /// end, and none begins until the resume (sep_wake).
    ///
    /// A request of the authenticator's runs in a worker, which no suspend freezes: it waits up to 30 s for a touch and
    /// reads the sensor's status over SPI at least every 100 ms. The noirq phase takes the SPI controller's power, for
    /// s2idle as for a suspend to RAM, and an access to a block without power may hang the CPU.
    ///
    /// macOS's clients each wait for their request in flight, then disable their endpoint; `sbio` cancels a match or an
    /// enrolment and powers the sensor off first (rda AppleMesaSEPDriver_272 `powerOffCompletionHandler`
    /// 0xfffffe0009aae474). Here: new operations refused, the touch waits cancelled, the authenticator's worker and then
    /// `bio_op`'s holder awaited. A suspend to RAM stops an enrolment or a match that userspace left open too
    /// (bio::sleep_stop); s2idle leaves it, the sensor keeping its supply, and its next CAPTURE goes on.
    pub(crate) fn quiesce(&self) -> Result {
        let start = time::Instant::<time::Monotonic>::now();
        // the bring-up uses the sensor too; each of its steps has a limit, so a later sleep finds it done or stopped
        if self.sep_up() && !self.closing.load(Relaxed) {
            let settled = self.wait_for(QUIESCE_MS, |_| {
                (self.bio_ready.load(Relaxed) || self.bio_stopped.load(Relaxed)).then_some(())
            });
            if settled.is_none() {
                return Err(self.quiesce_abort("the SEP's bring-up did not end"));
            }
        }
        if !self.may_quiesce() {
            return Ok(());
        }
        self.sep_power.store(PWR_QUIESCING, CR);
        self.bio_cancel.store(true, Relaxed);
        self.fido_cancel.store(true, CR);
        mesa::irq_kick();
        self.wq.notify_all();
        let left = (i64::from(QUIESCE_MS) - start.elapsed().as_millis()).max(0) as u32;
        let idle = self.wait_for(left, |_| (self.fido_busy.load(CR) == 0).then_some(()));
        if idle.is_none() {
            return Err(self.quiesce_abort("a FIDO2 request did not end"));
        }
        let Some(mut ops) = Self::lock_by(&self.bio_op, start) else {
            return Err(self.quiesce_abort("a Touch ID operation did not end"));
        };
        // SAFETY: a read of the PM core's state.
        if unsafe { bindings::apple_s2ram_entering() } {
            bio::sleep_stop(self, &mut *ops);
        }
        Ok(())
    }

    /// The SEP put to sleep, after every device's suspend, its clients quiet since its own (quiesce). Nothing here uses
    /// the sensor, whose SPI controller has no power by now:
    /// 1. `bio_op` and `sks_serial` taken (held until SLEEP's answer), and no app, key store or control request left in
    ///    flight;
    /// 2. SLEEP type 2 and its answer;
    /// 3. the IOP's `stopCPU`, at once: the outbox's enable off, then the mailbox's interrupts (stop_mailbox);
    /// 4. the wait for the SEP's own power gate.
    pub(crate) fn sep_sleep(&self) -> Result {
        // an entry given up after SLEEP left it so
        if self.sep_power.load(CR) == PWR_ASLEEP {
            return Ok(());
        }
        if self.sep_power.load(CR) != PWR_QUIESCING || !self.dart_released.load(Relaxed) {
            dev_warn!(
                self.dev,
                "[sep2] sleep: the SEP cannot sleep (its bring-up not done or stopped, or lost at an earlier wake)\n"
            );
            // SAFETY: no arguments; it writes one word.
            unsafe { bindings::apple_s2ram_fall_back() };
            return Err(EBUSY);
        }
        let ps = PsSep::map()?;
        let start = time::Instant::<time::Monotonic>::now();

        // 1. what is left in flight
        let Some(ops) = Self::lock_by(&self.bio_op, start) else {
            return Err(self.sleep_abort("a Touch ID operation did not end"));
        };
        let Some(keys) = Self::lock_by(&self.sks_serial, start) else {
            return Err(self.sleep_abort("a key store request did not end"));
        };
        // No reply awaited on an app's or the key store's endpoint, SLEEP in the control slot, and the gate closed under
        // the mailbox's lock (state's, then the mailbox's: no path takes them the other way), so nothing but the xART
        // service's replies goes out after it.
        let req = proto::sleep_request(proto::SLEEP_SYSTEM);
        let left = (i64::from(QUIESCE_MS) - start.elapsed().as_millis()).max(0) as u32;
        let quiet = self.wait_for(left, |st| {
            if st.app_wait.is_some() || st.sks_wait.is_some() || !st.ctl.arm(req) {
                return None;
            }
            let _tx = self.mbox.lock();
            self.sep_power.store(PWR_SLEEPING, CR);
            Some(())
        });
        if quiet.is_none() {
            return Err(self.sleep_abort("a request to the SEP was still in flight"));
        }

        // 2. SLEEP
        let sent = self.send_power(req.msg(), "SLEEP").is_ok();
        let reply = if sent {
            self.wait_for(SLEEP_REPLY_MS, |st| st.ctl.take())
        } else {
            None
        };
        self.state.lock().ctl.disarm();
        drop(keys);
        drop(ops);
        match reply {
            Some(r) if r.param == proto::SLEEP_DONE => {}
            // it answered, or was not asked: its OS runs, and the endpoints open again in the resume
            Some(r) => {
                dev_err!(self.dev, "[sep2] sleep: SLEEP answered status {}\n", r.param);
                return Err(self.sleep_abort("SLEEP was refused"));
            }
            None if !sent => return Err(self.sleep_abort("SLEEP was not sent")),
            None => {
                self.lost("no answer to SLEEP");
                return Err(ETIMEDOUT);
            }
        }
        self.sep_power.store(PWR_ASLEEP, CR);

        // 3. with no wait after SLEEP's answer
        self.stop_mailbox();

        // 4. SLEEP was answered: the SEP has saved itself, gated or not
        let start = time::Instant::<time::Monotonic>::now();
        while ps_actual(ps.read()) != 0 {
            if start.elapsed().as_millis() >= i64::from(GATE_MS) {
                dev_err!(
                    self.dev,
                    "[sep2] sleep: the SEP did not gate itself: ps_sep {:#010x}\n",
                    ps.read()
                );
                break;
            }
            time::delay::fsleep(time::Delta::from_millis(i64::from(GATE_POLL_MS)));
        }
        Ok(())
    }

    /// The IOP's `stopCPU()` on this node (rda AppleA7IOP_272 0xfffffe0008c11e50): the outbox's enable off, then the
    /// mailbox's interrupts masked, the Mailbox dropped. `cpu-ctrl-filtered` skips the rest. The wake's new Mailbox turns
    /// the enable on again, as `startCPUWithOptions` does.
    fn stop_mailbox(&self) {
        let mb = {
            let mut mb = self.mbox.lock();
            if let Some(m) = mb.as_ref() {
                m.recv_disable();
            }
            mb.take()
        };
        drop(mb);
    }

    fn lost(&self, why: &str) {
        self.sep_power.store(PWR_LOST, CR);
        // SAFETY: no arguments; it writes one word.
        unsafe { bindings::apple_s2ram_fall_back() };
        dev_err!(
            self.dev,
            "[sep2] sleep: {}: Touch ID and the SEP's keys are off until a reboot\n",
            why
        );
        self.check_panic("the sleep");
    }

    /// In the resume: the SEP back after sep_sleep, or, if it did not sleep, its DART back if it was let go and its
    /// clients at work again.
    pub(crate) fn sep_wake(this: &Arc<SepData>) {
        match this.sep_power.load(CR) {
            PWR_ASLEEP => {}
            // its DART left as it is, too
            PWR_LOST => return,
            _ => {
                if let Err(e) = this.dart_take() {
                    dev_err!(this.dev, "[sep2] sleep: the DART did not come back: {:?}\n", e);
                }
                if this.sep_power.load(CR) == PWR_QUIESCING {
                    this.reopen();
                }
                return;
            }
        }
        // SAFETY: a read of the PM core's state.
        if !unsafe { bindings::apple_s2ram_slept() } {
            dev_warn!(this.dev, "[sep2] sleep: given up after the SEP's SLEEP: Touch ID is back after the next sleep or a reboot\n");
            return;
        }

        // The wake's programs have cut and raised the SEP's partition. An access to a block still disabled does not end.
        let v = PsSep::map().map(|ps| ps.read());
        if !matches!(v, Ok(v) if ps_reachable(v)) {
            dev_err!(this.dev, "[sep2] sleep: ps_sep {:#010x}\n", v.unwrap_or(0));
            return this.lost("the SEP's block is not on");
        }

        // The mappers first, so that the sepOS finds its DART as it left it.
        if this.dart_take().is_err() {
            return this.lost("its DART did not come back");
        }
        this.capture_armed.store(false, Relaxed);
        this.cancels_off();
        this.sep_power.store(PWR_RESUMING, CR);
        match Mailbox::new_byname(&*this.dev, c"mbox", this.clone()) {
            Ok(m) => *this.mbox.lock() = Some(m),
            Err(_) => return this.lost("the mailbox did not start again"),
        }

        // macOS's first message to the boot ROM (`AppleSEPBooter::bootSEP` 0xfffffe0009db82d0). The ROM has never answered
        // it here: the sepOS is back by itself, and its OS-active op ends macOS's wait too.
        let _ = this.send_power(proto::rom_status(), "the ROM's status");
        if this
            .wait_for(OS_ACTIVE_MS, |_| this.sep_up().then_some(()))
            .is_none()
        {
            this.lost("the SEP's OS did not come back");
        }
    }
}
