// SPDX-License-Identifier: GPL-2.0-only
//
// The SEP's system sleep as macOS 27.2's AppleSEPManager runs it on this Mac (rda AppleSEPManager_272 where no other
// database is named; work/scratch/agents/sep-remaining.md §1): SLEEP before the AP sleeps, the boot ROM's resume at the
// wake. The node is `iop-sep,ascwrap-v6` with `self-power-gate` and `cpu-ctrl-filtered`, so there is no AP_SLEEP_READY
// (0x2A, ascwrap-v8 and later), no NAP and no CPU register: the SEP gates its own power once it has slept.
//
// Experimental, behind `apple_s2ram` flag 8192 (SepDriver's late suspend and early resume). sep_sleep and sep_wake take
// no PM context, so an s2idle path can call them too. Nothing here fails a suspend: an outcome is logged and kept in
// `SepData::sep_power`, and every wait has its timeout. The MMIO: reads of ps_sep's power-state word, and stopCPU's
// one write, the mailbox's I2A enable off (stop_cpu).

use crate::{bio, proto, State, SepData, CR, POLL_MS};
use kernel::{
    bindings,
    prelude::*,
    soc::apple::mailbox::{Mailbox, Message},
    sync::{atomic::Relaxed, Arc, CondVarTimeoutResult, Mutex, MutexGuard},
    time,
};

/// `apple_s2ram`'s flag for the SEP (arch/arm64/kernel/smp_spin_table.c): SLEEP in the late suspend, the ROM's resume
/// in the early resume.
pub(crate) const S2RAM_SEP: u32 = 8192;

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

/// What waits for a ROM reply returns: the reply, or the ROM's panic.
enum Rom {
    Reply(proto::Word),
    Panic,
}

impl SepData {
    /// Operations may run: the SEP is awake (bio::ops_open).
    pub(crate) fn sep_up(&self) -> bool {
        self.sep_power.load(CR) == PWR_AWAKE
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
    ///    (not in this ADT) and no 0x2A (`_hasMessageBox` 0xfffffe0009db2a5c: ascwrap-v8 and later). macOS also sets the
    ///    SEP's DART mappers inactive first (`_setMapperState` 0xfffffe0009db2220); here the DART is the IOMMU
    ///    driver's;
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

    /// The SEP woken after sep_sleep, as macOS's `_setPowerState` to state 2 from SEP_ASLEEP: the IOP's `startCPU`
    /// (with `cpu-ctrl-filtered` the mailbox's interrupts and the outbox only, no CPU start: rda AppleA7IOP
    /// `startCPUWithOptions` 0xfffffe0008eea0d4) as the mailbox started again; the ROM's resume (rom_resume); then the
    /// SEP's OS-active op opens the endpoints (`_notifyOSActiveGated` 0xfffffe0009dafd6c). The endpoints need nothing
    /// sent: `AppleSEPEndpoint::enable` (0xfffffe0009dc4e5c) registers the buffers again only when the manager's
    /// generation changed, which a wake from hibernation alone does; `sbio`, `sks ` and `scrd` enable theirs
    /// host-side. Here the sensor's state is the driver's own. Not slept: nothing. A failure leaves the SEP down until
    /// a reboot, logged.
    pub(crate) fn sep_wake(this: &Arc<SepData>) {
        match this.sep_power.load(CR) {
            PWR_ASLEEP => {}
            PWR_LOST => {
                dev_err!(this.dev, "[sep2] s2r: the SEP was lost at the sleep: not resumed; Touch ID is unavailable until a reboot\n");
                return;
            }
            _ => return,
        }
        this.sep_power.store(PWR_RESUMING, CR);
        // SAFETY: [tr] a breadcrumb.
        unsafe { bindings::apple_s2ram_mark(0x5b) };
        let v = PsSep::map().map(|ps| ps.read());
        if let Some(v) = v {
            dev_info!(
                this.dev,
                "[sep2] s2r: wake: ps_sep {:#010x} (target {}, actual {}, auto {})\n",
                v,
                ps_target(v),
                ps_actual(v),
                ps_auto(v)
            );
        }
        // [tr] A SEP that gated itself after SLEEP and was not power-cycled (no S2R: the boot core stayed up) may
        // leave its block's registers unpowered: build 16's 8225 reset about 10 s into such a wake, as a panic does
        // (an SError, inferred). Unless apple_s2ram flag 32768, the mailbox is left alone and the SEP reported lost.
        // SAFETY: a plain read of the kernel's flags.
        let touch = unsafe { bindings::apple_s2ram_mem_flags() } & 32768 != 0;
        if v.is_some_and(|v| ps_actual(v) == 0) && !touch {
            this.sep_power.store(PWR_LOST, CR);
            dev_err!(this.dev, "[sep2] s2r: wake: the SEP is power-gated: its mailbox left alone (flag 32768 touches it); Touch ID is unavailable until a reboot\n");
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
        dev_info!(this.dev, "[sep2] s2r: the ROM resumed the SEP from RAM in {} ms\n", start.elapsed().as_millis());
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
    fn rom_resume(&self) -> core::result::Result<(), &'static str> {
        {
            let mut st = self.state.lock();
            st.rom_wait = None;
            st.rom_reply = None;
            st.rom_panic = false;
            st.os_active = false;
        }
        let s = self.rom_call(proto::ROM_STATUS, proto::ROM_STATUS_REPLY, ROM_STATUS_MS, "the ROM's status", false)?;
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
            self.wait_for(ms, |st| if st.rom_panic { Some(Rom::Panic) } else { st.rom_reply.take().map(Rom::Reply) })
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
