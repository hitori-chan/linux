// SPDX-License-Identifier: GPL-2.0-only
//
// The SEP's system sleep as macOS 27.2's AppleSEPManager runs it on this Mac (rda AppleSEPManager_272 where no other
// database is named; work/scratch/agents/sep-remaining.md §1): SLEEP before the AP sleeps, the boot ROM's resume at the
// wake. The node is `iop-sep,ascwrap-v6` with `self-power-gate` and `cpu-ctrl-filtered`, so there is no AP_SLEEP_READY
// (0x2A, ascwrap-v8 and later), no NAP and no CPU register: the SEP gates its own power once it has slept.
//
// Experimental, behind `apple_s2ram` flag 8192 (SepDriver's suspend, late suspend and resume). dart_release,
// sep_sleep and sep_wake take no PM context, so an s2idle path can call them too. Nothing here fails a suspend: an
// outcome is logged and kept in `SepData::sep_power`, and every wait has its timeout. The MMIO: reads of ps_sep's
// power-state word, stopCPU's one write, the mailbox's I2A enable off (stop_cpu), and the wake's one, ps_sep's
// DEV_DISABLE cleared as macOS's platform wake clears it (ps_restore); with flag 536870912, ps_sep's auto-PM off and
// back on around the wake, as macOS's `_setPSLevel` powers a device on (ps_force_on).
//
// macOS never wakes a SEP whose SoC stayed awake: each core's sleep ends in a WFI loop it cannot return from (rda
// PMGR_272 `arm64_prepare_for_sleep` 0xfffffe000bccd170, from `ml_arm_sleep` 0xfffffe000bea8134), and the platform's
// Active actions, restoreHW among them, run only on the boot core back at its reset vector (`PE_cpu_machine_init`
// 0xfffffe000c6108d4). Linux's pm_test=platform, s2idle and an entry whose WFIs return are that case.
//
// The SEP's power at the wake, as macOS brings it back (rda PMGR_272 and AppleA7IOP_272): the SEP sets its own power
// state word's DEV_DISABLE as it gates itself after SLEEP (#775: 0x1f0003ff at stopCPU, 0x1000070f at once after, no
// AP write between), which keeps an access from powering it. macOS's platform wake clears that bit before any driver
// wakes (`AppleT6031PMGR::restoreHW` 0xfffffe0009f874a8, gIOPlatformActiveActionKey); the SEP manager's startCPU then
// votes the SEP's clock and power on, which leaves the word alone (the PMGR holds the SEP, flagged 8, at 0xF:
// `ApplePMGR::_updateDeviceStatus` 0xfffffe0009bb4a50), sets the mapper active (the DART restored), starts the
// mailbox, and starts no CPU (`cpu-ctrl-filtered`); then the ROM's resume. Nothing in the wake reloads the sepOS: the
// ROM resumes it from RAM.
//
// The SEP's DART follows the SEP, as macOS orders it. AppleSEPManager sets the SEP's mappers inactive before SLEEP
// (`_sleepSEPAsync` 0xfffffe0009dacd9c, `_setMapperState` 0xfffffe0009db2220, the mapper's "setActive"): with no
// stream enabled the DART powers itself down (rda AppleT8110DART_272 `setMapperEnabled` slot 0x8c0 0xfffffe000a0042b0,
// `_updateAvailability` 0xfffffe000a004688, `_powerDown` 0xfffffe000a005020, `_prepareForPowerDown`
// 0xfffffe000a00396c: idle transactions waited for, the SPTM's save). The platform's wake restores only a DART still
// powered (`IODART::callPlatformFunction` 0xfffffe000ac454a4 on gIOPlatformActiveActionKey, `reloadConfiguration`
// 0xfffffe000a00630c), so not the SEP's: the SEP manager's wake from SEP_ASLEEP sets the mapper active in startCPU,
// before the mailbox (rda AppleA7IOP_272 `startCPUWithOptions` 0xfffffe0008c11aec), and again before `bootSEP`, and
// that restores it (`_powerUp` 0xfffffe000a004d9c, `_recoverFromPowerDown` 0xfffffe000a00641c). `dart-sep` has no
// clock-gates or power-gates, so its power votes do nothing (AppleARMPlatform_272
// `AppleARMIODevice::enableDeviceClock` 0xfffffe0008cb8628 refuses an index past its count): the DART is in the SEP's
// power domain and the SEP manager sequences it. Here the IOMMU's device link to the DART (apple-dart.c,
// DL_FLAG_PM_RUNTIME | DL_FLAG_RPM_ACTIVE) carries it: the SEP drops its runtime hold before the DART's suspend, which
// then saves it and leaves it suspended through the system's resume (pm_runtime_force_suspend and _resume), and takes
// it back, which resumes and restores it, just before the ROM's resume. A SEP that cannot be woken leaves its DART
// untouched.

use crate::{bio, proto, State, SepData, CR, POLL_MS};
use kernel::{
    bindings,
    prelude::*,
    soc::apple::mailbox::{Mailbox, Message},
    sync::{atomic::Relaxed, Arc, CondVarTimeoutResult, Mutex, MutexGuard},
    time,
};

/// `apple_s2ram`'s flag for the SEP (arch/arm64/kernel/smp_spin_table.c): the DART let go in the suspend, SLEEP in the
/// late suspend, the DART taken back and the ROM's resume in the resume.
pub(crate) const S2RAM_SEP: u32 = 8192;
/// [tr] build 39's control, with 8192: the order before it, the DART kept through the sleep (the system's resume
/// restores it, in the normal phase) and the ROM's resume in the early resume.
pub(crate) const S2RAM_SEP_TR_OLD: u32 = 268_435_456;

/// How long the operations in flight may take to end before SLEEP, as `AppleSEPGenericTransfer::disable` waits for
/// the transport's lock (rda AppleSEPGenericTransfer_272 0xfffffe0009d59064, 10 s).
const QUIESCE_MS: u32 = 10_000;
/// SLEEP's answer: 15 s times the timeout multiplier, 1 here (`_sleepSEPAsync` 0xfffffe0009dacd9c).
const SLEEP_REPLY_MS: u32 = 15_000;
/// The quiesce's wait for the SEP's power gate (`function-wait_for_power_gate`, 5 s), polled as the PMGR busy-polls.
const GATE_MS: u32 = 5000;
const GATE_POLL_MS: u32 = 5;
/// The ROM's answers. macOS waits 50 s for each status and the boot timeout, 60 s here, for the Tz0 and resume acks
/// (`_waitForReply` 0xfffffe0009db7d68): watchdogs, not timings. The early resume holds up the system's, so these are
/// shorter.
const ROM_STATUS_MS: u32 = 5000;
const ROM_TZ0_MS: u32 = 5000;
const ROM_RESUME_MS: u32 = 15_000;
/// The wait here for the SEP's OS-active op after the resume; one that comes later still opens the endpoints
/// (`SepData::on_message`).
const OS_ACTIVE_MS: u32 = 2000;

/// ps_sep's power-state word, the CPU address of the PMGR's 0xc00 (t6031-pmgr.dtsi), the ADT's `power-gates` 0x161:
/// bits 3:0 the target, 7:4 the actual state. In the PMGR, so readable whatever the SEP's power.
const PS_SEP: u64 = 0x2_9228_0c00;
/// ps_sep's DEV_DISABLE, which the SEP sets as it gates itself after SLEEP and macOS's platform wake clears
/// (ps_restore), and bit 11, set while the disable holds: iBoot's halt waits for it set, macOS's restoreHW for it
/// clear (smp_spin_table.c's flag 1048576). AUTO_ENABLE: an access powers the block (apple-pmgr-pwrstate's).
const PS_DEV_DISABLE: u32 = 1 << 10;
const PS_DISABLED: u32 = 1 << 11;
const PS_AUTO_ENABLE: u32 = 1 << 28;
/// What `ApplePMGR::_setPSLevel` keeps of the word as it writes it (rda PMGR_272 0xfffffe0009bb1f60: `& 0xEFFFFCFF`):
/// all but AUTO_ENABLE and the two write-1-to-clear flags (bits 8, 9), which it writes 0.
const PS_KEEP: u32 = 0xefff_fcff;
/// macOS's wait for bit 11 after the clear, and `_setPSLevel`'s for the actual state: 0x2EE00 ticks of its timebase,
/// then a panic (`ApplePMGR::waitPMGRSOCEastReg` 0xfffffe0009bc27cc, `waitReg32` 0xfffffe0009bc220c); a bound here,
/// as apple_s2ram's own clear has it, polled every 10 us.
const ENABLE_US: i64 = 10_000;
const ENABLE_POLL_US: i64 = 10;
/// `apple_s2ram`'s flags for the wake, with 8192: 32768 touches the SEP's block whatever ps_sep reads (build 40's
/// path); 536870912 powers an auto-gated SEP on before any access (ps_force_on).
const S2RAM_SEP_TOUCH: u32 = 32768;
const S2RAM_SEP_FORCE_ON: u32 = 536_870_912;

/// The SEP's power, `SepData::sep_power`, and what may be sent in each (may_send).
pub(crate) const PWR_AWAKE: u32 = 0;
/// New operations refused (bio::ops_open), those in flight ending; messages still go out.
pub(crate) const PWR_QUIESCING: u32 = 1;
/// SLEEP sent (macOS's state 0xA, SEP_OS_SLEEPING).
pub(crate) const PWR_SLEEPING: u32 = 2;
/// SLEEP answered done (macOS's 1, SEP_ASLEEP): the wake runs the ROM's resume.
pub(crate) const PWR_ASLEEP: u32 = 3;
/// The ROM's resume under way (macOS's 6).
pub(crate) const PWR_RESUMING: u32 = 4;
/// The ROM resumed the sepOS (op 0x6C); its OS-active op opens the endpoints (macOS's 6 to 8).
pub(crate) const PWR_WAIT_ACTIVE: u32 = 5;
/// SLEEP or the resume failed: nothing more goes to the SEP this boot (macOS panics).
pub(crate) const PWR_LOST: u32 = 6;

/// Whether a message to `ep` may go out (`SepData::post`). macOS's `_sendMessageGated` (0xfffffe0009daf440) lets any
/// endpoint below 0x20 through in SEP_OS_SLEEPING, but by then its clients have disabled theirs: of ours only the
/// xART service's replies, to the SEP's own requests, are left. Asleep, waking or lost, none but sleep.rs's own
/// (`SepData::send_power`).
pub(crate) fn may_send(power: u32, ep: u8) -> bool {
    match power {
        PWR_AWAKE | PWR_QUIESCING => true,
        PWR_SLEEPING => ep == proto::EP_XARM,
        _ => false,
    }
}

fn power_name(p: u32) -> &'static str {
    match p {
        PWR_AWAKE => "awake",
        PWR_QUIESCING => "quiescing",
        PWR_SLEEPING => "sleeping",
        PWR_ASLEEP => "asleep",
        PWR_RESUMING => "resuming",
        PWR_WAIT_ACTIVE => "resumed, not active yet",
        PWR_LOST => "lost",
        _ => "?",
    }
}

fn sleep_status(s: u8) -> &'static str {
    match s {
        0 => "done",
        1 => "a bad argument",
        2 => "aborted",
        _ => "a device error",
    }
}

/// The SEP's power-state word mapped, 4 bytes, non-posted; unmapped on drop.
struct PsSep(*mut core::ffi::c_void);

impl PsSep {
    fn map() -> Option<PsSep> {
        // SAFETY: a 4-byte mapping of a PMGR register, which the PMGR serves whatever the SEP's power.
        let p = unsafe { bindings::ioremap_np(PS_SEP, 4) };
        (!p.is_null()).then_some(PsSep(p))
    }

    fn read(&self) -> u32 {
        // SAFETY: the mapping is live until drop, 4 bytes, aligned.
        unsafe { bindings::readl(self.0.cast_const()) }
    }

    /// Only ps_restore's write, the value macOS's restoreHW writes.
    fn write(&self, v: u32) {
        // SAFETY: the mapping is live until drop, 4 bytes, aligned.
        unsafe { bindings::writel(v, self.0) }
    }
}

impl Drop for PsSep {
    fn drop(&mut self) {
        // SAFETY: mapped by ioremap_np in map(), unmapped once.
        unsafe { bindings::iounmap(self.0) };
    }
}

const fn ps_target(v: u32) -> u32 {
    v & 0xf
}

const fn ps_actual(v: u32) -> u32 {
    (v >> 4) & 0xf
}

/// Bits 27:24, the state the block's auto-PM asks for (0xf: busy). Not written by macOS's PMGR (its
/// `_setPSAutoMinLevel` writes 19:16), so a status: inferred.
const fn ps_auto(v: u32) -> u32 {
    (v >> 24) & 0xf
}

/// Whether the SEP's block (its mailbox and DART) may be accessed after its sleep: not disabled, its target on, and on.
/// An auto-gated SEP is not: the idle SEP's `0x1000030f` answers an access (its DART's suspend read its registers there,
/// #775), but the same word after its SLEEP did not (#780, build 40: the wake reset by the deadline, I), where the
/// sepOS gated itself for good.
const fn ps_reachable(v: u32) -> bool {
    v & (PS_DEV_DISABLE | PS_DISABLED) == 0 && ps_target(v) == 0xf && ps_actual(v) == 0xf
}

/// The word `_setPSLevel` takes as on with auto-PM, which it leaves alone: not disabled (and bit 30 clear, which it
/// also tests: `& 0x40000400`), its target on, AUTO_ENABLE set; whatever the actual state.
const fn ps_enabled(v: u32) -> bool {
    v & (PS_DEV_DISABLE | PS_DISABLED | 1 << 30) == 0 && ps_target(v) == 0xf && v & PS_AUTO_ENABLE != 0
}

/// ps_sep's auto-PM held off from ps_force_on to the wake's end, then put back as `_setPSLevel` ends its power-on: the
/// word as read with AUTO_ENABLE set, the flag bits written 0.
struct AutoOff<'a> {
    ps: &'a PsSep,
    dev: &'a kernel::device::Device,
}

impl Drop for AutoOff<'_> {
    fn drop(&mut self) {
        let v = self.ps.read();
        self.ps.write((v & PS_KEEP) | PS_AUTO_ENABLE);
        dev_info!(self.dev, "[sep2] s2r: wake: ps_sep's auto-PM back on: {:#010x} -> {:#010x}\n", v, self.ps.read());
    }
}

/// pm_runtime.h, which the bindings do not include: the runtime status that a device link's suppliers follow.
mod rpm_ffi {
    extern "C" {
        pub(super) fn __pm_runtime_set_status(dev: *mut kernel::bindings::device, status: core::ffi::c_uint) -> core::ffi::c_int;
    }
    /// `enum rpm_status` (pm.h).
    pub(super) const RPM_ACTIVE: core::ffi::c_uint = 0;
    pub(super) const RPM_SUSPENDED: core::ffi::c_uint = 2;
}

/// What waits for a ROM reply returns: the reply, or the ROM's panic.
enum Rom {
    Reply(proto::Word),
    Active,
    Panic,
}

impl SepData {
    /// Operations may run: the SEP is awake (bio::ops_open).
    pub(crate) fn sep_up(&self) -> bool {
        self.sep_power.load(CR) == PWR_AWAKE
    }

    /// Whether sep_sleep would sleep the SEP now (its first step's test).
    fn may_sleep(&self) -> bool {
        self.sep_power.load(CR) == PWR_AWAKE
            && self.bio_ready.load(Relaxed)
            && !self.bio_stopped.load(Relaxed)
            && !self.closing.load(Relaxed)
    }

    /// The SEP's runtime status set, which its DART follows through the IOMMU's device link: suspended drops the
    /// link's hold on the DART, active takes it again and so resumes the DART first. The SEP's own runtime PM stays
    /// disabled; only the links' counts move. An errno on failure.
    fn dart_status(&self, status: core::ffi::c_uint) -> core::ffi::c_int {
        // SAFETY: the device is bound (the PM callbacks' and probe's own) and its runtime PM is disabled, as
        // __pm_runtime_set_status requires.
        unsafe { rpm_ffi::__pm_runtime_set_status(self.dev.as_raw(), status) }
    }

    /// In the suspend, before the DART's own: the SEP lets its DART go if it is to sleep, as macOS sets the SEP's
    /// mappers inactive just before SLEEP (`_sleepSEPAsync` 0xfffffe0009dacd9c). The DART's suspend then saves it and
    /// keeps it suspended through the system's resume, until dart_take. A SEP that will not sleep keeps it, and the
    /// system's resume restores it as before.
    pub(crate) fn dart_release(&self) {
        if !self.may_sleep() || self.dart_released.load(Relaxed) {
            return;
        }
        let r = self.dart_status(rpm_ffi::RPM_SUSPENDED);
        if r != 0 {
            dev_err!(self.dev, "[sep2] s2r: the DART not let go ({}): the SEP is not slept\n", r);
            return;
        }
        self.dart_released.store(true, Relaxed);
        // SAFETY: [tr] a breadcrumb (0x50 the DART let go, 0x5e and 0x5f its take-back, 0x57 left, 0x2x ps_sep at the wake).
        unsafe { bindings::apple_s2ram_mark(0x50) };
        dev_info!(self.dev, "[sep2] s2r: the DART let go before SLEEP: its suspend saves it and the system's resume leaves it\n");
    }

    /// The DART taken back, which resumes it (apple_dart_resume: reset, then the saved translation tables and
    /// controls), as macOS's wake sets the SEP's mappers active before `bootSEP` (`_setPowerState`
    /// 0xfffffe0009db0a84). Whether the SEP has its DART.
    fn dart_take(&self) -> bool {
        if !self.dart_released.load(Relaxed) {
            return true;
        }
        // SAFETY: [tr] a breadcrumb: the DART's resume next (it marks nothing itself: interrupts off there).
        unsafe { bindings::apple_s2ram_mark(0x5e) };
        let r = self.dart_status(rpm_ffi::RPM_ACTIVE);
        if r != 0 {
            dev_err!(self.dev, "[sep2] s2r: the DART did not come back ({})\n", r);
            return false;
        }
        // SAFETY: [tr] a breadcrumb.
        unsafe { bindings::apple_s2ram_mark(0x5f) };
        self.dart_released.store(false, Relaxed);
        dev_info!(self.dev, "[sep2] s2r: the DART taken back: restored\n");
        true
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
            let woke = self.wq.wait_interruptible_timeout(&mut st, time::msecs_to_jiffies(slice));
            if let CondVarTimeoutResult::Signal { .. } = woke {
                drop(st);
                time::delay::fsleep(time::Delta::from_millis(i64::from(slice)));
                st = self.state.lock();
            }
        }
    }

    /// `m` locked before `start` + QUIESCE_MS, or None.
    fn lock_by<T>(m: &Mutex<T>, start: time::Instant<time::Monotonic>) -> Option<MutexGuard<'_, T>> {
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

    fn cancels_off(&self) {
        self.bio_cancel.store(false, Relaxed);
        self.fido_cancel.store(false, CR);
    }

    /// The sleep given up before SLEEP went out: the endpoints open again.
    fn sleep_abort(&self, why: &str) {
        self.sep_power.store(PWR_AWAKE, CR);
        self.cancels_off();
        dev_err!(self.dev, "[sep2] s2r: {} within {} ms: the SEP is not slept\n", why, QUIESCE_MS);
    }

    /// The SEP put to sleep for a system sleep, as macOS's `_setPowerState` (0xfffffe0009db0a84) to state 0 runs it:
    /// 1. the clients' operations end and their endpoints go quiet. macOS's clients each wait for their request in
    ///    flight, then disable their endpoint host-side; `sbio` cancels a match or an enrolment and powers the sensor
    ///    off first (rda AppleMesaSEPDriver_272 `powerOffCompletionHandler` 0xfffffe0009aae474). Here: new operations
    ///    refused, the touch waits cancelled, then `bio_op` and `sks_serial` taken (held until SLEEP's answer), an open
    ///    enrolment or match stopped (bio::sleep_stop), and no app, key store or control request left in flight;
    /// 2. `_sleepSEPAsync` (0xfffffe0009dacd9c): SLEEP type 2, its answer within 15 s. No `function-sep_sleep_prep`
    ///    (not in this ADT) and no 0x2A (`_hasMessageBox` 0xfffffe0009db2a5c: ascwrap-v8 and later). macOS sets the
    ///    SEP's DART mappers inactive first (`_setMapperState` 0xfffffe0009db2220): here dart_release, in the suspend,
    ///    before the DART's own; a SEP that still holds its DART is not slept, as the system's resume would restore the
    ///    DART while the SEP sleeps;
    /// 3. the IOP's `stopCPU`, at once: the outbox's enable off, then the mailbox's interrupts (stop_cpu);
    /// 4. the quiesce's wait for the SEP's own power gate (gate_wait), then the panic channel read, as macOS reads it
    ///    after that wait (`callPlatformFunction` 0xfffffe0009db2c34).
    pub(crate) fn sep_sleep(&self) {
        let power = self.sep_power.load(CR);
        if power != PWR_AWAKE {
            dev_err!(self.dev, "[sep2] s2r: the SEP is {}: not slept\n", power_name(power));
            return;
        }
        if !self.bio_ready.load(Relaxed) || self.bio_stopped.load(Relaxed) || self.closing.load(Relaxed) {
            dev_info!(self.dev, "[sep2] s2r: Touch ID's service is not up (the bring-up running or stopped, or a lab stage): the SEP is not slept\n");
            return;
        }
        if !self.dart_released.load(Relaxed) && !self.tr_old_order.load(Relaxed) {
            dev_err!(self.dev, "[sep2] s2r: the SEP still holds its DART (not let go in the suspend): not slept\n");
            return;
        }
        let start = time::Instant::<time::Monotonic>::now();

        // 1. the clients
        self.sep_power.store(PWR_QUIESCING, CR);
        self.bio_cancel.store(true, Relaxed);
        self.fido_cancel.store(true, CR);
        self.wq.notify_all();
        let Some(mut ops) = Self::lock_by(&self.bio_op, start) else {
            return self.sleep_abort("a Touch ID operation did not end");
        };
        if bio::sleep_stop(self, &mut *ops) {
            dev_info!(self.dev, "[sep2] s2r: an enrolment or a match was open: stopped as END stops it, the sensor off\n");
        }
        let Some(keys) = Self::lock_by(&self.sks_serial, start) else {
            return self.sleep_abort("a key store request did not end");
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
            drop(keys);
            drop(ops);
            return self.sleep_abort("a request to the SEP was still in flight");
        }

        // 2. SLEEP
        dev_info!(self.dev, "[sep2] s2r: the clients quiet after {} ms; SLEEP type {}\n", start.elapsed().as_millis(), proto::SLEEP_SYSTEM);
        if self.send_power(req.msg(), "SLEEP").is_err() {
            self.state.lock().ctl.disarm();
            drop(keys);
            drop(ops);
            self.sep_power.store(PWR_AWAKE, CR);
            self.cancels_off();
            dev_err!(self.dev, "[sep2] s2r: SLEEP was not sent: the SEP is not slept\n");
            return;
        }
        let sent = time::Instant::<time::Monotonic>::now();
        let reply = self.wait_for(SLEEP_REPLY_MS, |st| st.ctl.take());
        self.state.lock().ctl.disarm();
        drop(keys);
        drop(ops);
        let Some(r) = reply else {
            self.sep_power.store(PWR_LOST, CR);
            dev_err!(
                self.dev,
                "[sep2] s2r: no answer to SLEEP within {} ms (macOS panics: SEP SLEEP control reply timeout): the SEP is lost until a reboot\n",
                SLEEP_REPLY_MS
            );
            self.check_panic("SLEEP");
            return;
        };
        let ms = sent.elapsed().as_millis();
        if r.param != proto::SLEEP_DONE {
            // it answered, so its OS runs: it stays awake, and the endpoints open again
            self.sep_power.store(PWR_AWAKE, CR);
            self.cancels_off();
            dev_err!(
                self.dev,
                "[sep2] s2r: SLEEP answered status {} ({}) after {} ms, op {:#04x} data {:#010x} (macOS panics): the SEP stays awake\n",
                r.param,
                sleep_status(r.param),
                ms,
                r.op,
                r.data
            );
            return;
        }
        self.sep_power.store(PWR_ASLEEP, CR);
        // SAFETY: [tr] a breadcrumb in the PMU's boot stage (0x54-0x56 the sleep, 0x5b-0x5d the wake).
        unsafe { bindings::apple_s2ram_mark(0x54) };
        let rx_at_reply = self.rx_total();
        dev_info!(self.dev, "[sep2] s2r: SLEEP done after {} ms (op {:#04x}, data {:#010x})\n", ms, r.op, r.data);

        // 3. stopCPU, with no wait after SLEEP's answer, as `_sleepSEPAsync` calls it
        let ps = PsSep::map();
        let before = ps.as_ref().map_or(u32::MAX, PsSep::read);
        match self.stop_cpu() {
            Some(c) => dev_info!(
                self.dev,
                "[sep2] s2r: stopCPU: the outbox's enable off; I2A control was {:#010x} (enable {}, empty {}, {} queued); ps_sep {:#010x} (actual {}, auto {})\n",
                c,
                c & 1,
                (c >> 17) & 1,
                (c >> 20) & 0xf,
                before,
                ps_actual(before),
                ps_auto(before)
            ),
            None => dev_err!(self.dev, "[sep2] s2r: stopCPU: no mailbox: the outbox's enable left as it was\n"),
        }

        // SAFETY: [tr] a breadcrumb.
        unsafe { bindings::apple_s2ram_mark(0x55) };

        // 4. the quiesce
        self.gate_wait(ps.as_ref());
        // SAFETY: [tr] a breadcrumb.
        unsafe { bindings::apple_s2ram_mark(0x56) };
        dev_info!(self.dev, "[sep2] s2r: {} messages from the SEP after SLEEP's answer\n", self.rx_total() - rx_at_reply);
        self.check_panic("the sleep");
    }

    /// The IOP's `stopCPU()` as 27.2 runs it on this node (rda AppleA7IOP_272 `stopCPU(bool, bool)`
    /// 0xfffffe0008c11e50, called as (false, false) through slot 0x890 by `_sleepSEPAsync` right after SLEEP's
    /// answer):
    /// 1. the outbox's enable off: `AppleASCWrapV6::_enableOutbox(0)` (rda AppleA7IOP-ASCWrap-v6_272
    ///    0xfffffe0008c0e80c): the wrapper's reg[0] + 0x8114, the mailbox's I2A control, read, bit 0 cleared, written
    ///    back;
    /// 2. the mailbox's interrupts masked (`enableMailboxInterrupts(false)`, host side): the Mailbox dropped;
    /// 3. nothing else reaches the hardware: `cpu-ctrl-filtered` skips the idle poll and `_runCPU`'s write, the SEP's
    ///    `_unmapFirmware` is empty, the mapper went inactive before SLEEP, and `_turnOffDomain`'s release of the
    ///    clock gate leaves ps_sep as it is (the PMGR holds a device flagged 0x08, as the SEP's 0x29 is, at 0xF: rda
    ///    ApplePMGR_272 `_updateDeviceStatus` 0xfffffe0009bb4a50).
    ///
    /// The wake's new Mailbox turns the enable on again (apple_mbox_start), as `startCPUWithOptions` does. Returns the
    /// I2A control word read before the write; None with no mailbox.
    fn stop_cpu(&self) -> Option<u32> {
        let mut mb = self.mbox.lock();
        let ctl = mb.as_ref().map(|m| m.recv_disable());
        let m = mb.take();
        drop(mb);
        drop(m);
        ctl
    }

    /// The quiesce's wait: macOS's `function-wait_for_power_gate` on `/arm-io/sep/iop-sep-nub` ({the PMGR, 'Wait',
    /// device 0x161}, 5 s) busy-polls the device's actual power state until it reads 0 (rda KC_PMGR `waitForActualPS`
    /// 0xfffffe0009bceb48), and panics on a timeout ("waiting for SEP to power-gate"). Read only, logged; the resume runs
    /// either way, as SLEEP was answered done. Whether it gated.
    fn gate_wait(&self, ps: Option<&PsSep>) -> bool {
        let Some(ps) = ps else {
            dev_err!(self.dev, "[sep2] s2r: ps_sep not mapped: the SEP's power gate not checked\n");
            return false;
        };
        let start = time::Instant::<time::Monotonic>::now();
        let first = ps.read();
        let (mut last, mut changes) = (first, 0u32);
        loop {
            let ms = start.elapsed().as_millis();
            if ps_actual(last) == 0 {
                dev_info!(
                    self.dev,
                    "[sep2] s2r: the SEP gated itself after {} ms: ps_sep {:#010x} (target {}, actual 0, auto {}; first {:#010x}, {} changes)\n",
                    ms,
                    last,
                    ps_target(last),
                    ps_auto(last),
                    first,
                    changes
                );
                return true;
            }
            if ms >= i64::from(GATE_MS) {
                dev_err!(
                    self.dev,
                    "[sep2] s2r: the SEP did not gate itself within {} ms: ps_sep {:#010x} (target {}, actual {}, auto {}; first {:#010x}, {} changes)\n",
                    GATE_MS,
                    last,
                    ps_target(last),
                    ps_actual(last),
                    ps_auto(last),
                    first,
                    changes
                );
                return false;
            }
            time::delay::fsleep(time::Delta::from_millis(i64::from(GATE_POLL_MS)));
            let v = ps.read();
            if v != last {
                changes += 1;
                last = v;
            }
        }
    }

    /// macOS's platform wake for the SEP's power state, which runs before any driver wakes (rda PMGR_272
    /// `AppleT6031PMGR::restoreHW` 0xfffffe0009f874a8, gIOPlatformActiveActionKey in `ApplePMGR::callPlatformFunction`
    /// 0xfffffe0009ba1860; also from `ApplePMGR::start`): SOC East +0xC00, die 0, read, written back with DEV_DISABLE
    /// (bit 10) clear, then bit 11 waited clear (`waitPMGRSOCEastReg(0xC00, 0x800, 0, 0x2EE00)`). macOS writes the word
    /// at every wake; here only a word with DEV_DISABLE set is written, and the wait runs when either bit is set. The
    /// word after, or None when bit 11 did not clear (macOS panics there).
    fn ps_restore(&self, ps: &PsSep, v: u32) -> Option<u32> {
        if v & (PS_DEV_DISABLE | PS_DISABLED) == 0 {
            return Some(v);
        }
        if v & PS_DEV_DISABLE != 0 {
            ps.write(v & !PS_DEV_DISABLE);
            // SAFETY: [tr] a breadcrumb: DEV_DISABLE written clear, bit 11's wait next (0x51: it timed out).
            unsafe { bindings::apple_s2ram_mark(0x58) };
        }
        let start = time::Instant::<time::Monotonic>::now();
        let mut now = ps.read();
        while now & PS_DISABLED != 0 {
            if start.elapsed().as_micros_ceil() >= ENABLE_US {
                // SAFETY: [tr] a breadcrumb.
                unsafe { bindings::apple_s2ram_mark(0x51) };
                dev_err!(
                    self.dev,
                    "[sep2] s2r: wake: ps_sep {:#010x}: bit 11 still set {} us after DEV_DISABLE's clear (now {:#010x}; macOS panics)\n",
                    v,
                    ENABLE_US,
                    now
                );
                return None;
            }
            time::delay::fsleep(time::Delta::from_micros(ENABLE_POLL_US));
            now = ps.read();
        }
        dev_info!(
            self.dev,
            "[sep2] s2r: wake: DEV_DISABLE cleared as macOS's platform wake clears it: ps_sep {:#010x} -> {:#010x} after {} us (target {}, actual {}, auto {})\n",
            v,
            now,
            start.elapsed().as_micros_ceil(),
            ps_target(now),
            ps_actual(now),
            ps_auto(now)
        );
        Some(now)
    }

    /// Flag 536870912: an enabled SEP left gated by its own auto-PM after its sleep (ps_enabled, actual not 0xF),
    /// powered on as macOS's `_setPSLevel` (rda PMGR_272 0xfffffe0009bb1f60) powers an auto-PM device on: the word
    /// written with AUTO_ENABLE clear (and the flag bits 0), then the actual state waited at 0xF. At every wake
    /// macOS's PMGR runs it for each device on (`ApplePMGR::restoreHW` 0xfffffe0009bbd264 → `_syncDevicePsStatusV2`
    /// 0xfffffe0009bd66f8), the SEP among them (ADT pmgr device 352, flags 0x29, auto min level 0), but leaves a word
    /// that is already enabled, on target and auto alone: macOS never writes this to the word found here, as its SEP
    /// never sleeps with the SoC awake (its boot core cannot return from the sleep's WFI, rda PMGR_272
    /// `arm64_prepare_for_sleep` 0xfffffe000bccd170) and the wake's power cycle restarts it at its ROM (I). Auto-PM
    /// goes back on when the wake ends (AutoOff), where `_setPSLevel` sets it at once, so that the SEP restarted by
    /// this power-on is not gated again before its ROM answers. The word once on, or None: auto-PM put back, the
    /// block left alone.
    fn ps_force_on(&self, ps: &PsSep, v: u32) -> Option<u32> {
        ps.write(v & PS_KEEP);
        // SAFETY: [tr] a breadcrumb: auto-PM off, the wait for actual 0xF next (0x7a on, 0x7b not).
        unsafe { bindings::apple_s2ram_mark(0x79) };
        let start = time::Instant::<time::Monotonic>::now();
        let mut now = ps.read();
        while ps_actual(now) != 0xf {
            if start.elapsed().as_micros_ceil() >= ENABLE_US {
                ps.write((now & PS_KEEP) | PS_AUTO_ENABLE);
                // SAFETY: [tr] a breadcrumb.
                unsafe { bindings::apple_s2ram_mark(0x7b) };
                dev_err!(
                    self.dev,
                    "[sep2] s2r: wake: ps_sep {:#010x} not on {} us after auto-PM's release (now {:#010x}): auto-PM put back ({:#010x}), the block left alone\n",
                    v,
                    ENABLE_US,
                    now,
                    ps.read()
                );
                return None;
            }
            time::delay::fsleep(time::Delta::from_micros(ENABLE_POLL_US));
            now = ps.read();
        }
        // SAFETY: [tr] a breadcrumb.
        unsafe { bindings::apple_s2ram_mark(0x7a) };
        dev_info!(
            self.dev,
            "[sep2] s2r: wake: the SEP's block powered on as macOS's _setPSLevel powers one: ps_sep {:#010x} -> {:#010x} after {} us, auto-PM off until the wake ends\n",
            v,
            now,
            start.elapsed().as_micros_ceil()
        );
        Some(now)
    }

    /// The SEP woken after sep_sleep, in the resume, after the DART's, as macOS brings it back from SEP_ASLEEP:
    /// 1. ps_sep's DEV_DISABLE cleared (ps_restore), as macOS's platform wake does before any driver: the SEP sets it
    ///    as it gates itself after SLEEP;
    /// 2. the block accessed only once the PMGR reads it on (ps_reachable). macOS's wake writes nothing more to an
    ///    enabled word on target with auto-PM (`_setPSLevel` leaves it), and its SEP is on by then, restarted at its
    ///    ROM by the wake's power cycle (I). A SEP that slept with the SoC awake (pm_test=platform, s2idle, an entry
    ///    whose WFIs returned: a case macOS never runs) stays gated after the clear, and an access to it never ends
    ///    (I, #780). It is left lost, unless flag 536870912 powers it on first (ps_force_on); flag 32768 touches it
    ///    regardless;
    /// 3. `_setPowerState` (0xfffffe0009db0a84) to state 2: the IOP's `startCPU` (rda AppleA7IOP_272
    ///    `startCPUWithOptions` 0xfffffe0008c11aec): the clock and power votes (`_enablePower` 0xfffffe0008c11930,
    ///    which leave ps_sep at 0xF), the mapper active first (`_setMapperActive` 0xfffffe0008c127c8: dart_take), then
    ///    the mailbox (its interrupts and the outbox), and no CPU start (`cpu-ctrl-filtered` clears the run bit's write
    ///    in `AppleA7IOP::start`; `AppleASCWrapV6::_runCPU` 0xfffffe0008c0e364); the boot watchdog; the ROM's resume
    ///    (rom_resume); then the SEP's OS-active op opens the endpoints (`_notifyOSActiveGated` 0xfffffe0009dafd6c).
    ///    Between them macOS clears bit 0 of GALF's `SEPD` flag, a woken-to-low-power mark, absent from our GALF
    ///    (14.8.3's layout) and 0 at a full wake. The endpoints need nothing sent:
    /// `AppleSEPEndpoint::enable` (0xfffffe0009dc4e5c) registers the buffers again only when the manager's generation
    /// changed, which a wake from hibernation alone does; `sbio`, `sks ` and `scrd` enable theirs host-side. Here the
    /// sensor's state is the driver's own. Not slept: its DART taken back if it was let go. A failure leaves the SEP
    /// down until a reboot, and its DART untouched, logged.
    pub(crate) fn sep_wake(this: &Arc<SepData>) {
        match this.sep_power.load(CR) {
            PWR_ASLEEP => {}
            PWR_LOST => {
                dev_err!(this.dev, "[sep2] s2r: the SEP was lost at the sleep: not resumed, its DART left untouched; Touch ID is unavailable until a reboot\n");
                return;
            }
            _ => {
                // let go but not slept (the sleep given up, or SLEEP refused): the SEP runs, so its DART is reachable
                this.dart_take();
                return;
            }
        }
        // SAFETY: a plain read of the kernel's state.
        if unsafe { bindings::apple_s2ram_sep_left() } {
            this.sep_power.store(PWR_LOST, CR);
            dev_warn!(this.dev, "[sep2] s2r: a real sleep: the SEP not resumed (apple_s2ram_b46 4194304), its block and its DART left alone; Touch ID is unavailable until a reboot\n");
            return;
        }
        // A sleep given up after SLEEP: the SEP has gated its block and only a power loss resumes it; an access does
        // not end (#780). It stays asleep, its DART let go, and the next real sleep's wake resumes it. macOS has no
        // such case. [tr] flags 32768 and 536870912 try the block all the same.
        // SAFETY: plain reads of the kernel's state and flags.
        let (slept, flags) = unsafe { (bindings::apple_s2ram_power_lost(), bindings::apple_s2ram_mem_flags()) };
        if !slept && flags & (S2RAM_SEP_TOUCH | S2RAM_SEP_FORCE_ON) == 0 {
            dev_warn!(this.dev, "[sep2] s2r: given up after the SEP's SLEEP: it stays asleep, its block and its DART left alone; Touch ID is back after the next real sleep or a reboot\n");
            return;
        }
        this.sep_power.store(PWR_RESUMING, CR);
        // SAFETY: [tr] a breadcrumb.
        unsafe { bindings::apple_s2ram_mark(0x5b) };
        let ps = PsSep::map();
        let v = ps.as_ref().map(PsSep::read);
        if let Some(v) = v {
            // [tr] 0x20 | DEV_DISABLE (bit 10) << 3 | BUSY (bit 11) << 2 | (actual != 0) << 1 | AUTO_ENABLE (bit 28)
            let m = 0x20 | ((v >> 10) & 1) << 3 | ((v >> 11) & 1) << 2 | u32::from(ps_actual(v) != 0) << 1 | ((v >> 28) & 1);
            // SAFETY: [tr] a breadcrumb.
            unsafe { bindings::apple_s2ram_mark(m as u8) };
            dev_info!(
                this.dev,
                "[sep2] s2r: wake: ps_sep {:#010x} (target {}, actual {}, auto {})\n",
                v,
                ps_target(v),
                ps_actual(v),
                ps_auto(v)
            );
        }
        // 1. DEV_DISABLE cleared. A SEP block still disabled hangs an access: build 16's 8225 reset about 10 s into
        // such a wake, as a panic does (an SError, inferred), and build 20's 40993 stopped at its mailbox.
        let v = match (ps.as_ref(), v) {
            (Some(ps), Some(v)) => this.ps_restore(ps, v),
            _ => None,
        };
        if let Some(v) = v {
            // [tr] the word after the clear: 0x70 | (actual != 0) << 2 | bit 11 << 1 | DEV_DISABLE
            let m = 0x70 | u32::from(ps_actual(v) != 0) << 2 | ((v >> 11) & 1) << 1 | ((v >> 10) & 1);
            // SAFETY: [tr] a breadcrumb.
            unsafe { bindings::apple_s2ram_mark(m as u8) };
        }
        // 2. The block on before any access: flag 536870912 powers an auto-gated one on, auto-PM held off until the
        // wake ends (_auto_off, dropped before ps).
        let (v, _auto_off) = match (ps.as_ref(), v) {
            (Some(ps), Some(v)) if !ps_reachable(v) && ps_enabled(v) && flags & S2RAM_SEP_FORCE_ON != 0 => {
                match this.ps_force_on(ps, v) {
                    Some(on) => (Some(on), Some(AutoOff { ps, dev: &this.dev })),
                    None => (Some(ps.read()), None),
                }
            }
            _ => (v, None),
        };
        // After a real sleep the engines have cut and raised the SEP's partition, and an auto-gated word is what an idle
        // SEP reads on any day: an access powers it (#1045). macOS looks at no word there. [tr] flag 32768: the same
        // after an entry that came back.
        let touch = flags & S2RAM_SEP_TOUCH != 0 || (slept && v.is_some_and(ps_enabled));
        if !v.is_some_and(ps_reachable) && !touch {
            // SAFETY: [tr] a breadcrumb.
            unsafe { bindings::apple_s2ram_mark(0x57) };
            this.sep_power.store(PWR_LOST, CR);
            match v {
                Some(v) => dev_err!(
                    this.dev,
                    "[sep2] s2r: wake: the SEP's block is not on, ps_sep {:#010x} (target {}, actual {}, auto-enable {}, DEV_DISABLE {}): its mailbox and its DART left alone (flag 536870912 powers it on, 32768 touches it); Touch ID is unavailable until a reboot\n",
                    v,
                    ps_target(v),
                    ps_actual(v),
                    (v >> 28) & 1,
                    (v >> 10) & 1
                ),
                None => dev_err!(this.dev, "[sep2] s2r: wake: ps_sep unread or still disabled: the SEP's mailbox and its DART left alone; Touch ID is unavailable until a reboot\n"),
            }
            return;
        }
        // 3. startCPU's order: the mapper active first, so that the sepOS the ROM resumes finds its DART as it left it,
        // then the mailbox
        if !this.dart_take() {
            this.sep_power.store(PWR_LOST, CR);
            dev_err!(this.dev, "[sep2] s2r: the resume not tried without the DART: the SEP stays down, Touch ID is unavailable until a reboot\n");
            return;
        }
        {
            let mut mb = this.mbox.lock();
            if mb.is_none() {
                match Mailbox::<SepData>::new_byname(&*this.dev, c"mbox", this.clone()) {
                    Ok(m) => *mb = Some(m),
                    Err(e) => {
                        drop(mb);
                        this.sep_power.store(PWR_LOST, CR);
                        dev_err!(this.dev, "[sep2] s2r: the mailbox did not start again ({:?}): the SEP stays down, Touch ID is unavailable until a reboot\n", e);
                        return;
                    }
                }
            }
        }
        // SAFETY: [tr] a breadcrumb.
        unsafe { bindings::apple_s2ram_mark(0x5c) };
        let start = time::Instant::<time::Monotonic>::now();
        if let Err(why) = this.rom_resume() {
            this.sep_power.store(PWR_LOST, CR);
            dev_err!(this.dev, "[sep2] s2r: the resume FAILED: {}; the SEP stays down, Touch ID is unavailable until a reboot\n", why);
            this.check_panic("the resume");
            return;
        }
        this.sep_power.store(PWR_WAIT_ACTIVE, CR);
        // SAFETY: [tr] a breadcrumb.
        unsafe { bindings::apple_s2ram_mark(0x5d) };
        this.capture_armed.store(false, Relaxed);
        this.cancels_off();
        dev_info!(this.dev, "[sep2] s2r: the SEP resumed in {} ms\n", start.elapsed().as_millis());
        if this.wait_for(OS_ACTIVE_MS, |st| st.os_active.then_some(())).is_some() {
            if this.sep_power.compare_exchange(PWR_WAIT_ACTIVE, PWR_AWAKE, CR, CR).is_ok() {
                dev_info!(this.dev, "[sep2] s2r: the SEP is active again after {} ms: the endpoints open\n", start.elapsed().as_millis());
            }
        } else {
            dev_info!(
                this.dev,
                "[sep2] s2r: no OS-active op (0x0d, 0x15) within {} ms of the resume: the endpoints open when it comes\n",
                OS_ACTIVE_MS
            );
        }
        this.check_panic("the resume");
    }

    /// The ROM's resume, endpoint 0xFF, each message tag 1, as `AppleSEPBooter::bootSEP` with no firmware
    /// (0xfffffe0009db82d0; the replies in `_bootAction` 0xfffffe0009db76a4, `_waitForReply` 0xfffffe0009db7d68):
    /// 1. the status, op 2: the reply op 0x66, its u16 status (bytes 4-5) must be 1;
    /// 2. BootTz0, op 5, the firmware type 0 (none): the reply op 0x69, "accepted Tz0";
    /// 3. the status again: 2;
    /// 4. resume, op 8, param and data 0 (a cold boot sends op 6 with the firmware's address here);
    /// 5. the timebase word, raw (`_timebaseUpdate` 0xfffffe0009db7ccc);
    /// 6. op 0x6C, "SEP resumed from RAM" (no ack panics macOS: "ROM failed to ack Resume").
    /// After a "deep idle" sleep (IOPMSystemSleepType 7, `_getSleepMode` 0xfffffe0009db2290) macOS sends the timebase
    /// alone instead (`wakeSEPFast` 0xfffffe0009db7d20); which of the two an s2idle wants is not known.
    ///
    /// #1045: after a real sleep the sepOS is back by itself, its op 0x0d 6 ms after the first access, and the ROM answers
    /// nothing: that op ends the resume. Its timebase is as it was, as Linux reads the counter with no offset.
    fn rom_resume(&self) -> core::result::Result<(), &'static str> {
        {
            let mut st = self.state.lock();
            st.rom_wait = None;
            st.rom_reply = None;
            st.rom_panic = false;
            st.os_active = false;
        }
        let s = self.rom_call(proto::ROM_STATUS, proto::ROM_STATUS_REPLY, ROM_STATUS_MS, "the ROM's status", false)?;
        if self.state.lock().os_active {
            return Ok(());
        }
        if s.data as u16 != proto::ROM_READY_TZ0 {
            return Err("the ROM's status before BootTz0 is not 1");
        }
        self.rom_call(proto::ROM_BOOT_TZ0, proto::ROM_TZ0_ACCEPTED, ROM_TZ0_MS, "BootTz0", false)?;
        let s = self.rom_call(proto::ROM_STATUS, proto::ROM_STATUS_REPLY, ROM_STATUS_MS, "the ROM's status", false)?;
        if s.data as u16 != proto::ROM_READY_RESUME {
            return Err("the ROM's status after BootTz0 is not 2");
        }
        self.rom_call(proto::ROM_RESUME, proto::ROM_RESUMED, ROM_RESUME_MS, "resume and the timebase", true)?;
        Ok(())
    }

    /// One ROM request and the reply op it waits for, armed before the send; with `timebase` the timebase word goes
    /// right after the request. Each answer is logged; any other ROM message is logged by on_message.
    fn rom_call(&self, op: u8, expect: u8, ms: u32, what: &'static str, timebase: bool) -> core::result::Result<proto::Word, &'static str> {
        {
            let mut st = self.state.lock();
            st.rom_wait = Some(expect);
            st.rom_reply = None;
        }
        let start = time::Instant::<time::Monotonic>::now();
        let sent = self.send_power(proto::rom_request(op), what).is_ok()
            && (!timebase || self.send_power(Message { msg0: proto::TIMEBASE_WORD, msg1: 0 }, "the timebase").is_ok());
        let got = if sent {
            self.wait_for(ms, |st| {
                if st.rom_panic {
                    Some(Rom::Panic)
                } else if st.os_active && op == proto::ROM_STATUS {
                    Some(Rom::Active)
                } else {
                    st.rom_reply.take().map(Rom::Reply)
                }
            })
        } else {
            None
        };
        self.state.lock().rom_wait = None;
        let gone = start.elapsed().as_millis();
        match got {
            Some(Rom::Reply(w)) => {
                dev_info!(
                    self.dev,
                    "[sep2] s2r: {} (op {:#04x}): answered op {:#04x} tag {:#04x} param {:#04x} data {:#010x} after {} ms\n",
                    what,
                    op,
                    w.op,
                    w.tag,
                    w.param,
                    w.data,
                    gone
                );
                Ok(w)
            }
            Some(Rom::Active) => {
                dev_info!(self.dev, "[sep2] s2r: {} (op {:#04x}): the SEP's OS is active already, after {} ms\n", what, op, gone);
                Ok(proto::Word::new(proto::EP_BOOT, 0, proto::ROM_STATUS_REPLY, 0, 0))
            }
            Some(Rom::Panic) => {
                dev_err!(self.dev, "[sep2] s2r: {} (op {:#04x}): the ROM panicked after {} ms\n", what, op, gone);
                Err("the ROM panicked")
            }
            None if !sent => {
                dev_err!(self.dev, "[sep2] s2r: {} (op {:#04x}) was not sent\n", what, op);
                Err("a message to the ROM was not sent")
            }
            None => {
                dev_err!(self.dev, "[sep2] s2r: {} (op {:#04x}): no op {:#04x} from the ROM within {} ms\n", what, op, expect, ms);
                Err("the ROM did not answer")
            }
        }
    }
}
