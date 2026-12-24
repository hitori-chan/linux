// SPDX-License-Identifier: GPL-2.0-only
//
// The SEP over a suspend to RAM, in the order of macOS's AppleSEPManager (rda AppleSEPManager_272, not re-read in
// 27.3, where no other database is named). The node is `iop-sep,ascwrap-v6` with `self-power-gate` and
// `cpu-ctrl-filtered`: the SEP gates its own power once it has slept, and there is no CPU register to stop or run it.
//
// The sleep (`_sleepSEPAsync` 0xfffffe0009dacd9c): the SEP's DART let go, the clients quiet, SLEEP and its answer, the
// mailbox off, the wait for the SEP's power gate. SLEEP goes out in the last step only (sleep_last), called by the core
// driver of the suspend to RAM with interrupts off and nothing left that could give the entry up: a SEP that slept has
// gated its block, only a power loss resumes it, and an access to the block does not end. macOS has no way back from it
// either (AppleSEPManager_273 `_setPowerState` 0xfffffe0009ddc728). The wake (`_setPowerState` 0xfffffe0009db0a84): the DART back, the
// mailbox, then the SEP's own word that its OS is active, which it sends a few ms after the first access: it resumes by
// itself from what it kept in RAM.
//
// The SEP's DART is in its power domain and `dart-sep` has no clock or power gate of its own, so the SEP carries it:
// the IOMMU's device link (DL_FLAG_PM_RUNTIME) follows the SEP's runtime status. Dropped in the suspend, before the
// DART's own, it has the DART saved and left suspended through the system's resume; taken again just before the
// mailbox, it has the DART restored. macOS sets the SEP's mappers inactive and active at the same two places. Let go is
// not off: the DART's suspend only reads, its domain is always on, and the SEP uses it until its SLEEP. In an entry that
// is given up nothing resets it (apple-dart.c, apple_dart_kept).
//
// A SEP that cannot sleep ends the suspend, awake as it was; one that did not answer SLEEP is lost until a reboot.
//
// An xART request is never answered but by the xART service with what the store holds. One that comes before SLEEP ends
// the entry, and the service answers it. One between SLEEP and its answer stays in the inbox, then with the requests
// held (`SepData::on_message`), until the SEP is awake again. None came there in 75 sleeps.

use crate::{bio, proto, SepData, State, CR, POLL_MS};
use kernel::{
    bindings,
    error::to_result,
    prelude::*,
    soc::apple::mailbox::{Mailbox, Message},
    sync::{atomic::Relaxed, barrier, Arc, CondVarTimeoutResult, Mutex, MutexGuard},
    time,
};

/// How long the operations in flight may take to end before SLEEP, as `AppleSEPGenericTransfer::disable` waits for
/// the transport's lock (rda AppleSEPGenericTransfer_272 0xfffffe0009d59064, 10 s).
const QUIESCE_MS: u32 = 10_000;
/// The wait for SLEEP's answer, macOS's (`_sleepSEPAsync`, rda AppleSEPManager_273 0xfffffe0009dd8b94), and how often
/// the mailbox is read for it. It takes 10 to 19 ms in the late suspend, but 0.95 to 1.15 s with no OS up (from m1n1).
const SLEEP_ANSWER_US: u32 = 15_000_000;
const SLEEP_POLL_US: u32 = 100;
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
/// New operations refused (bio::open), those in flight ending; messages still go out.
pub(crate) const PWR_QUIESCING: u32 = 1;
/// The clients quiet and SLEEP in the control slot, for the last step to send.
pub(crate) const PWR_QUIET: u32 = 2;
/// SLEEP answered.
pub(crate) const PWR_ASLEEP: u32 = 3;
/// Its block is up again; its OS-active op opens the endpoints (`SepData::on_message`).
pub(crate) const PWR_RESUMING: u32 = 4;
/// SLEEP or the wake failed: nothing more goes to the SEP this boot (macOS panics).
pub(crate) const PWR_LOST: u32 = 5;

/// How the last step ended with the SEP not asleep (`SepData::sleep_end`), for sep_wake to say: no line of the last
/// step's own would be out before the power goes. END_STATUS is or'ed with SLEEP's status.
const END_NONE: u32 = 0;
const END_BUSY: u32 = 1;
const END_XART: u32 = 2;
const END_NOT_SENT: u32 = 3;
const END_NO_ANSWER: u32 = 4;
const END_STATUS: u32 = 0x100;

/// Whether a message to `ep` may go out (`SepData::post`). With the clients quiet the xART service still answers the
/// SEP's own requests; asleep, waking or lost, nothing goes out but this file's own (`SepData::send_power`).
pub(crate) fn may_send(power: u32, ep: u8) -> bool {
    match power {
        PWR_AWAKE | PWR_QUIESCING => true,
        PWR_QUIET => ep == proto::EP_XARM,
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

/// sleep_last for the core driver of the suspend to RAM (`apple_s2ram_sep_handover`).
///
/// # Safety
///
/// `data` is the `SepData` that sep_quiet handed over in this entry. Its driver stays bound through it: every task that
/// could unbind it is frozen.
unsafe extern "C" fn sleep_last(data: *mut core::ffi::c_void) -> core::ffi::c_int {
    // SAFETY: by this function's own requirement.
    let this = unsafe { &*data.cast_const().cast::<SepData>() };
    match this.sleep_last() {
        Ok(()) => 0,
        Err(end) => {
            this.sleep_end.store(end, Relaxed);
            EBUSY.to_errno()
        }
    }
}

impl SepData {
    /// Operations may run: the SEP is awake (bio::open).
    pub(crate) fn sep_up(&self) -> bool {
        self.sep_power.load(CR) == PWR_AWAKE
    }

    /// Whether sep_quiet would hand the SEP over to be slept now.
    fn may_sleep(&self) -> bool {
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
        if !self.may_sleep() || self.dart_released.load(Relaxed) {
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

    /// The endpoints open again: at the wake, or when the SEP does not sleep after all.
    fn cancels_off(&self) {
        self.bio_cancel.store(false, Relaxed);
        self.fido_cancel.store(false, CR);
    }

    /// The sleep given up with the SEP awake.
    fn sleep_abort(&self, why: &str) -> Error {
        self.cancels_off();
        self.sep_power.store(PWR_AWAKE, CR);
        dev_err!(self.dev, "[sep2] sleep: {}: the SEP stays awake\n", why);
        EBUSY
    }

    /// The SEP made ready for the last step, in the late suspend. The clients' operations end and their endpoints go
    /// quiet: macOS's clients each wait for their request in flight, then disable their endpoint; `sbio` cancels a match
    /// or an enrolment and powers the sensor off first (rda AppleMesaSEPDriver_272 `powerOffCompletionHandler`
    /// 0xfffffe0009aae474). Here: new operations refused, the touch waits cancelled, then `bio_op` and `sks_serial`
    /// taken, an open enrolment or match stopped (bio::sleep_stop), and no app, key store or control request left in
    /// flight. The SEP stays awake, its xART service served, until sleep_last.
    pub(crate) fn sep_quiet(&self) -> Result {
        if !self.may_sleep() || !self.dart_released.load(Relaxed) {
            dev_warn!(
                self.dev,
                "[sep2] sleep: the SEP cannot sleep (its bring-up not done or stopped, or lost at an earlier sleep)\n"
            );
            return Err(EBUSY);
        }
        let start = time::Instant::<time::Monotonic>::now();

        self.sep_power.store(PWR_QUIESCING, CR);
        self.bio_cancel.store(true, Relaxed);
        self.fido_cancel.store(true, CR);
        self.wq.notify_all();
        let Some(mut ops) = Self::lock_by(&self.bio_op, start) else {
            return Err(self.sleep_abort("a Touch ID operation did not end"));
        };
        bio::sleep_stop(self, &mut *ops);
        let Some(keys) = Self::lock_by(&self.sks_serial, start) else {
            return Err(self.sleep_abort("a key store request did not end"));
        };
        // No reply awaited on an app's or the key store's endpoint, SLEEP in the control slot until sep_wake, and the
        // gate closed under the mailbox's lock (state's, then the mailbox's: no path takes them the other way), so
        // nothing but the xART service's replies goes out after it.
        let req = proto::sleep_request(proto::SLEEP_SYSTEM);
        let left = (i64::from(QUIESCE_MS) - start.elapsed().as_millis()).max(0) as u32;
        let quiet = self.wait_for(left, |st| {
            if st.app_wait.is_some() || st.sks_wait.is_some() || !st.ctl.arm(req) {
                return None;
            }
            let _tx = self.mbox.lock();
            self.sep_power.store(PWR_QUIET, CR);
            Some(())
        });
        drop(keys);
        drop(ops);
        if quiet.is_none() {
            return Err(self.sleep_abort("a request to the SEP was still in flight"));
        }
        self.sleep_end.store(END_NONE, Relaxed);
        self.sleep_xart.store(false, Relaxed);
        // SAFETY: sleep_last's requirement: `self` is the driver's data, alive while it is bound. It is called in this
        // entry only: the core driver forgets it as the next one begins.
        unsafe {
            bindings::apple_s2ram_sep_handover(
                Some(sleep_last),
                core::ptr::from_ref(self).cast_mut().cast(),
            )
        };
        Ok(())
    }

    /// The SEP put to sleep, in the last step: on the only CPU up, with interrupts off and timekeeping suspended, so
    /// nothing here sleeps, reads the clock or prints:
    /// 1. SLEEP type 2, unless a message is still in work or the SEP waits for an xART answer;
    /// 2. its answer, for which the mailbox is read here. What else comes stays in the inbox for the work;
    /// 3. the IOP's `stopCPU()` on this node, at once (rda AppleA7IOP_272 0xfffffe0008c11e50): the outbox's enable off,
    ///    then the mailbox's interrupts. `cpu-ctrl-filtered` skips the rest. sep_wake's new Mailbox turns the enable on
    ///    again, as `startCPUWithOptions` does.
    ///
    /// The core driver then waits for the SEP's own power gate.
    ///
    /// An error is one of END_*: the SEP is awake, or with END_NO_ANSWER lost, and nothing in its block is read again.
    fn sleep_last(&self) -> core::result::Result<(), u32> {
        if self.sep_power.load(CR) != PWR_QUIET {
            return Err(END_BUSY);
        }
        // The locks of a task that was stopped on its way: a message half handled, or a reply not sent yet.
        let _rx = self.rx_serial.try_lock().ok_or(END_BUSY)?;
        let mbox = self.mbox.try_lock().ok_or(END_BUSY)?;
        let mb = mbox.as_ref().ok_or(END_NOT_SENT)?;
        let answers = |m: &Message| {
            let f = proto::Word::of(m);
            f.ep == proto::EP_CONTROL && f.tag == proto::TAG_SLEEP
        };
        let xart = |m: &Message| proto::Word::of(m).ep == proto::EP_XARM;

        mb.poll();
        if self.rx.find(xart).is_some() {
            return Err(END_XART);
        }
        // an earlier SLEEP's answer, not to be taken for this one's
        if self.rx.find(answers).is_some() {
            return Err(END_BUSY);
        }

        let req = proto::sleep_request(proto::SLEEP_SYSTEM).msg();
        if !proto::power_allowed(&req) {
            return Err(END_NOT_SENT);
        }
        self.tx_count
            .store(self.tx_count.load(Relaxed) + 1, Relaxed);
        barrier::dma_mb(barrier::Write);
        mb.send(req, true).map_err(|_| END_NOT_SENT)?;

        let mut answer = None;
        for _ in 0..SLEEP_ANSWER_US / SLEEP_POLL_US {
            mb.poll();
            answer = self.rx.find(answers);
            if answer.is_some() {
                break;
            }
            time::delay::udelay(time::Delta::from_micros(i64::from(SLEEP_POLL_US)));
        }
        if self.rx.find(xart).is_some() {
            self.sleep_xart.store(true, Relaxed);
        }
        match answer.map(|m| proto::Word::of(&m).param) {
            Some(proto::SLEEP_DONE) => {
                mb.recv_disable();
                mb.irq_off();
                self.sep_power.store(PWR_ASLEEP, CR);
                Ok(())
            }
            // it answered: its OS runs
            Some(status) => Err(END_STATUS | u32::from(status)),
            None => {
                // it may still sleep, and gate its block: no interrupt of the mailbox's reads it then
                mb.irq_off();
                self.sep_power.store(PWR_LOST, CR);
                Err(END_NO_ANSWER)
            }
        }
    }

    fn lost(&self, why: &str) {
        self.sep_power.store(PWR_LOST, CR);
        dev_err!(
            self.dev,
            "[sep2] sleep: {}: Touch ID and the SEP's keys are off until a reboot\n",
            why
        );
        self.check_panic("the sleep");
    }

    /// The entry given up with the SEP quiet: it ran on all the time, and its endpoints open again.
    fn sep_unquiet(&self, end: u32) {
        self.state.lock().ctl.disarm();
        self.cancels_off();
        self.sep_power.store(PWR_AWAKE, CR);
        self.wq.notify_all();
        let why = match end {
            END_NONE => return,
            END_BUSY => "a message to or from the SEP was still under way",
            END_XART => "the SEP asked its xART service for a record",
            END_NOT_SENT => "SLEEP was not sent",
            _ => {
                dev_err!(
                    self.dev,
                    "[sep2] sleep: SLEEP answered status {}: the SEP stays awake\n",
                    end & 0xff
                );
                return;
            }
        };
        dev_warn!(self.dev, "[sep2] sleep: {}: the SEP stays awake\n", why);
    }

    /// In the resume: the SEP back after sleep_last, or its DART and its endpoints if the entry was given up.
    pub(crate) fn sep_wake(this: &Arc<SepData>) {
        let power = this.sep_power.load(CR);
        let end = this.sleep_end.load(Relaxed);
        this.sleep_end.store(END_NONE, Relaxed);
        if this.sleep_xart.load(Relaxed) {
            this.sleep_xart.store(false, Relaxed);
            let then = if power == PWR_LOST {
                "never answered, as the SEP is lost"
            } else {
                "kept, for the xART service to answer"
            };
            dev_warn!(
                this.dev,
                "[sep2] sleep: an xART request came between SLEEP and its answer: {}\n",
                then
            );
        }
        match power {
            PWR_ASLEEP => {}
            // nothing in its block is read, and its DART is left as it is
            PWR_LOST => {
                if end == END_NO_ANSWER {
                    this.lost("no answer to SLEEP");
                }
                return;
            }
            _ => {
                if let Err(e) = this.dart_take() {
                    dev_err!(
                        this.dev,
                        "[sep2] sleep: the DART did not come back: {:?}\n",
                        e
                    );
                }
                if power == PWR_QUIET {
                    this.sep_unquiet(end);
                }
                return;
            }
        }
        // the rest of the mailbox's stop, which touches nothing of it
        let old = this.mbox.lock().take();
        drop(old);
        this.state.lock().ctl.disarm();
        // SAFETY: a read of the PM core's state.
        if !unsafe { bindings::apple_s2ram_slept() } {
            return this.lost("the SoC kept its power after the SEP's SLEEP");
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
