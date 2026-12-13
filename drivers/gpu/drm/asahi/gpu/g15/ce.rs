// SPDX-License-Identifier: GPL-2.0-only

//! G15 (M3) CLPC's GPU effort: the floor the firmware holds the GPU's clock
//! at, CE / 65536 of the top state (PB +0xE8, arbitration reason 9).
//!
//! On macOS only CLPC sets it (AppleT6031CLPC 27.2): `sampleThreadGroups`
//! (0xfffffe0009f572ec) sends the largest of its thread groups' GPU efforts,
//! and only when it changed (`AGXSetCLPCDeadlineControlEffort`,
//! 0xfffffe0009f58ff0). A group's GPU effort, in [0, 1] and sent as
//! effort × 65536 (`gpu::PerfMap::transferOutputForEffort`
//! 0xfffffe0009f0efb8), is the larger of two (`runController`
//! 0xfffffe0009f62178):
//!
//! - The serial effort, at each 16 ms sample: an integral of the group's
//!   utilization (the share of the sample any of its CPU and GPU work ran)
//!   against 0.99, 7.8125 a 10 ms rising and 0.0701 falling, the
//!   utilization counted only while at least 0.9 of the time has one of the
//!   CPU and the GPU active alone (filtered 0.25 up, 0.15 down); scaled by a
//!   ramp from 0 to 1 as the share the GPU runs alone (filtered 0.5) goes
//!   from 0.1 to 0.25.
//! - The deadline effort (`Deadline::multiAgentErrorDistribute`
//!   0xfffffe0009f6b64c), at each frame's end: an integral, no time in it,
//!   that adds 0.32 of the frame's lateness, (end - start) / (deadline -
//!   start) - 0.9, or takes 0.16 of its slack. macOS runs it for CoreMedia's
//!   work intervals only.
//!
//! Here a queue is a group. A job's fence given a deadline already due
//! (a thread blocked on it: Vulkan's waits with the `gpudl` change) runs the
//! GPU alone from then to its signal; the gap from that signal to the
//! queue's next job, up to `TURN_MAX_NS`, is the CPU's turn. The process's
//! CPU time beyond those turns is taken as run beside the GPU. A deadline
//! still ahead (the display's next vblank) makes the job a frame, from its
//! submission to its signal.
//!
//! spec: perf-policy.md ("CLPC's deadline floor").

use super::*;
use core::sync::atomic::AtomicI64;
use kernel::{bindings, fmt, new_spinlock, sync::aref::ARef, sync::SpinLock, task::Task};

/// 1.0 in the efforts' and shares' 16.16 fixed point.
const ONE: i64 = 1 << 16;
/// The controllers' sample (`slow-control-sample-interval-ms`, 16).
const SAMPLE_NS: i64 = 16_000_000;
/// GPU work counts from this long before it begins
/// (`system-utilization-gpu-preld-us`, 75), never before its submission.
const PRELOAD_NS: i64 = 75_000;
/// The longest gap from a waited job's signal to the queue's next job taken
/// as the CPU's turn; a longer one is idle (ours: the kernel sees no CPU
/// time per gap).
const TURN_MAX_NS: i64 = 1_000_000;
/// The serial effort's set point (`system-utilization-target`, 0xfd71).
const UTIL_TARGET: i64 = 0xfd71;
/// The serial share it needs (`system-utilization-ser-thresh`, 0.9).
const SER_THRESH: i64 = 58982;
/// The ramp's ends (`system-util-gpu-busy-thr-low`, `-gpu-busy-thr`).
const BUSY_LOW: i64 = 6554;
const BUSY_HIGH: i64 = 16384;
/// The frames' target share of their interval (`coremedia-target`, 0.9).
const FRAME_TARGET: i64 = 58982;
/// The shortest deadline after a submission taken as a frame: 1 ms, a
/// 1 kHz panel's.
const FRAME_MIN_NS: i64 = 1_000_000;
/// The deadline effort is dropped this long after a group's last frame
/// (ours: macOS holds it while the work interval lives).
const FRAME_HOLD_NS: i64 = 100_000_000;

/// Mode bit 0: the serial effort.
pub(crate) const G15_CE_SERIAL: u32 = 1;
/// Mode bit 1: the frames' deadline effort.
pub(crate) const G15_CE_DEADLINE: u32 = 2;

// Not in the bindings (`linux/sched/cputime.h`); the task as a plain pointer,
// as `task_struct` holds zero-sized members.
unsafe extern "C" {
    fn thread_group_cputime(tsk: *mut kernel::ffi::c_void, times: *mut bindings::task_cputime);
}

/// CLOCK_MONOTONIC in ns: the clock of fence deadlines.
fn now_ns() -> i64 {
    // SAFETY: callable in any context.
    unsafe { bindings::ktime_get() }
}

/// A job's times for its queue's group, in CLOCK_MONOTONIC ns.
pub(crate) struct G15CeFence {
    /// Its submission.
    submit: i64,
    /// When its GPU work counts from (`g15_ce_begin`), or 0.
    begin: AtomicI64,
    /// The earliest deadline set while still ahead, or `i64::MAX`.
    deadline: AtomicI64,
    /// When a deadline already due was first set (a waiter blocked), or 0.
    wait: AtomicI64,
}

impl Default for G15CeFence {
    fn default() -> Self {
        Self {
            submit: now_ns(),
            begin: AtomicI64::new(0),
            deadline: AtomicI64::new(i64::MAX),
            wait: AtomicI64::new(0),
        }
    }
}

/// A group's state, under its lock.
struct G15CeState {
    /// Its jobs begun and not signaled, and since when the GPU has been
    /// busy with them.
    inflight: u32,
    busy_from: i64,
    /// The end of the last busy span.
    busy_end: i64,
    /// From a waited job's signal while none of its jobs runs: the CPU's
    /// turn (0: none).
    turn_from: i64,
    /// The end of the last waited span counted.
    wait_until: i64,
    /// This sample's GPU busy, CPU turn and waited GPU time, in ns.
    busy: i64,
    turn: i64,
    waited: i64,
    /// The last sample, and the process's CPU time then (None: not read).
    sampled: i64,
    cpu: Option<u64>,
    /// The filtered serial and GPU-alone shares, the serial integral and
    /// the deadline integral (16.16).
    ser: i64,
    alone: i64,
    util_i: i64,
    frame_i: i64,
    /// The last frame's end.
    frame_at: i64,
    /// Frames, late frames and waited jobs so far.
    frames: u64,
    late: u64,
    waits: u64,
    /// [tr] Each sample's raw terms summed (ns) and how the turns went.
    tr: [i64; 12],
}

/// [tr] `G15CeState::tr`'s slots: the windows, busy, turn, waited, beside and
/// alone summed; begins with a job in flight, ends with no wait, turns closed,
/// turns clamped, begins whose start was the submission, and the previous end.
const TR_W: usize = 0;
const TR_BUSY: usize = 1;
const TR_TURN: usize = 2;
const TR_WAITED: usize = 3;
const TR_BESIDE: usize = 4;
const TR_ALONE: usize = 5;
const TR_OVERLAP: usize = 6;
const TR_NOWAIT: usize = 7;
const TR_TURNS: usize = 8;
const TR_CLAMPED: usize = 9;
const TR_SUBMIT: usize = 10;
const TR_BUSYEND: usize = 11;

/// A queue's effort: a CLPC thread group's stand-in.
#[pin_data]
pub(crate) struct G15CeGroup {
    /// The submitting process's leader: its CPU time.
    task: ARef<Task>,
    #[pin]
    state: SpinLock<G15CeState>,
    /// The group's effort as last computed (16.16), and its parts.
    effort: AtomicU32,
    serial: AtomicU32,
    frame: AtomicU32,
    /// Since when a waiter has been blocked on its jobs (a deadline already
    /// due), or 0.
    blocked: AtomicI64,
}

/// The device's side: the groups and the effort sent.
pub(crate) struct G15Ce {
    groups: KVec<Arc<G15CeGroup>>,
    /// The CE last written, and how many writes so far.
    sent: u32,
    writes: u64,
    /// The last sample, and whether it found an effort held or work.
    sampled: i64,
    live: bool,
    /// Since when `sent` holds, and its time held above 0 and its integral
    /// (CE × us: 2^48 us, 8.9 years, at the largest CE) before that.
    sent_at: i64,
    on_ns: u64,
    ce_us: u64,
}

impl G15Ce {
    pub(super) fn new() -> Self {
        Self {
            groups: KVec::new(),
            sent: 0,
            writes: 0,
            sampled: 0,
            live: false,
            sent_at: 0,
            on_ns: 0,
            ce_us: 0,
        }
    }
}

/// `asahi.g15_ce`, debugfs `asahi/g15_ce`: the efforts on (`G15_CE_*`).
pub(crate) static G15_CE_MODE: AtomicU32 = AtomicU32::new(0);
/// The CE last written (`G15Ce::sent`), read without the lock.
static G15_CE_SENT: AtomicU32 = AtomicU32::new(0);
/// Every queue's frames, late frames and waited jobs so far.
static G15_CE_FRAMES: AtomicU64 = AtomicU64::new(0);
static G15_CE_LATE: AtomicU64 = AtomicU64::new(0);
static G15_CE_WAITS: AtomicU64 = AtomicU64::new(0);

/// `x` × `n` / `d`. The kernel has no 128-bit division (`__divti3`), and no
/// product here needs it: the largest, an effort error by 701 times a
/// second of ns, is under 2^56. One past i64 divides first.
fn muldiv(x: i64, n: i64, d: i64) -> i64 {
    if d == 0 {
        return 0;
    }
    match x.checked_mul(n) {
        Some(p) => p / d,
        None => (x / d)
            .saturating_mul(n)
            .saturating_add((x % d).saturating_mul(n) / d),
    }
}

/// `a` + (`x` - `a`) × `alpha` (16.16).
fn ewma(a: i64, x: i64, alpha: i64) -> i64 {
    a + muldiv(x - a, alpha, ONE)
}

impl G15CeGroup {
    /// `dma_fence_set_deadline`'s hint on `f`, one of the group's jobs:
    /// atomics only, as it may come in any context.
    pub(crate) fn set_deadline(&self, f: &G15CeFence, deadline: i64) {
        let now = now_ns();
        if deadline <= now {
            // Deadline 0 is a blocking wait's (`DRM_SYNCOBJ_WAIT_FLAGS_WAIT_DEADLINE`
            // with libdrm's `deadline_nsec` 0), which drm_sched holds until
            // `run_job` returns: the waiter blocked after the submission, how
            // long before this is not known. So it counts from the submission
            // (`g15_ce_end` from the job's begin at the earliest); the
            // process's CPU time in between is `beside`, not the GPU's alone.
            let from = if deadline == 0 { f.submit } else { now };
            let _ = f
                .wait
                .compare_exchange(0, from, Ordering::Relaxed, Ordering::Relaxed);
            let _ = self
                .blocked
                .compare_exchange(0, from, Ordering::Relaxed, Ordering::Relaxed);
        } else {
            f.deadline.fetch_min(deadline, Ordering::Relaxed);
        }
    }

    /// The process's CPU time in ns.
    fn cpu_ns(&self) -> u64 {
        let mut t = bindings::task_cputime::default();
        // SAFETY: `task` holds a reference to the task, so its signal struct
        // lives; `thread_group_cputime` takes the locks it needs.
        unsafe { thread_group_cputime(self.task.as_ptr().cast(), &mut t) };
        t.sum_exec_runtime
    }

    /// Recomputes the published effort from the integrals.
    fn publish(&self, s: &G15CeState, now: i64) {
        // The ramp over the GPU-alone share.
        let ramp = muldiv(s.alone - BUSY_LOW, ONE, BUSY_HIGH - BUSY_LOW).clamp(0, ONE);
        let serial = muldiv(s.util_i, ramp, ONE).clamp(0, ONE);
        let frame = if s.frame_at != 0 && now - s.frame_at < FRAME_HOLD_NS {
            s.frame_i
        } else {
            0
        };
        self.serial.store(serial as u32, Ordering::Relaxed);
        self.frame.store(frame as u32, Ordering::Relaxed);
        let mode = G15_CE_MODE.load(Ordering::Relaxed);
        let s_on = if mode & G15_CE_SERIAL != 0 { serial } else { 0 };
        let f_on = if mode & G15_CE_DEADLINE != 0 {
            frame
        } else {
            0
        };
        self.effort.store(s_on.max(f_on) as u32, Ordering::Relaxed);
    }

    /// The 16 ms sample: the serial effort (`runController`). Returns
    /// whether the group still holds any effort or work.
    fn sample(&self, now: i64) -> bool {
        // The process's CPU time only for a group at work: the walk of its
        // threads costs, and an idle group has nothing to judge.
        let busy = {
            let s = self.state.lock();
            s.inflight > 0 || s.busy > 0 || s.turn > 0 || s.waited > 0
        };
        let cpu = busy.then(|| self.cpu_ns());
        let mut s = self.state.lock();
        if s.sampled == 0 {
            s.sampled = now;
            s.cpu = cpu;
            return true;
        }
        let w = (now - s.sampled).max(1);
        if s.inflight > 0 {
            s.busy += now - s.busy_from;
            s.busy_from = now;
            // A wait still blocked: its share so far.
            let b = self.blocked.load(Ordering::Relaxed);
            if b != 0 {
                let from = b.max(s.wait_until).max(s.sampled);
                s.waited += (now - from).max(0);
                s.wait_until = now;
            }
        }
        // The CPU time past the turns ran beside the GPU, so not while the
        // waiter was blocked on it alone; with no measure, none of the wait
        // counts as the GPU's alone.
        let beside = match (cpu, s.cpu) {
            (Some(c), Some(c0)) => (c.saturating_sub(c0) as i64 - s.turn).max(0),
            _ => s.waited,
        };
        let alone_ns = (s.waited - beside).min(s.busy).max(0);
        let active = muldiv((s.busy + s.turn).min(w), ONE, w);
        let serial = muldiv((s.turn + alone_ns).min(w), ONE, w);
        let alone = muldiv(alone_ns.min(w), ONE, w);
        for (k, v) in [
            (TR_W, w),
            (TR_BUSY, s.busy),
            (TR_TURN, s.turn),
            (TR_WAITED, s.waited),
            (TR_BESIDE, beside),
            (TR_ALONE, alone_ns),
        ] {
            s.tr[k] = s.tr[k].saturating_add(v);
        }
        // `system-utilization-ser-alpha-up` 0.25, `-dn` 0.15;
        // `system-utilization-busy-alpha` 0.5.
        s.ser = ewma(s.ser, serial, if serial > s.ser { 16384 } else { 9830 });
        s.alone = ewma(s.alone, alone, 32768);
        let util = if s.ser >= SER_THRESH { active } else { 0 };
        // ki 7.8125 (125/16) up, 0.0701 down a 10 ms of the time since the
        // last sample; no proportional term.
        let e = util - UTIL_TARGET;
        let dt = w.min(1_000_000_000);
        let di = if e > 0 {
            muldiv(e, 125 * dt, 16 * 10_000_000)
        } else {
            muldiv(e, 701 * dt, 10_000 * 10_000_000)
        };
        s.util_i = (s.util_i + di).clamp(0, ONE);
        // The frames' effort ends with its hold: the next frames start
        // from none.
        if s.frame_at != 0 && now - s.frame_at >= FRAME_HOLD_NS {
            s.frame_at = 0;
            s.frame_i = 0;
        }
        s.sampled = now;
        s.cpu = cpu;
        s.busy = 0;
        s.turn = 0;
        s.waited = 0;
        self.publish(&s, now);
        s.util_i > 0 || s.alone > 0 || s.inflight > 0 || s.frame_i > 0
    }
}

#[versions(AGX)]
impl GpuManager::ver {
    /// A new group for a queue, for the calling process.
    pub(crate) fn g15_ce_group(&self) -> Result<Arc<G15CeGroup>> {
        let task: ARef<Task> = kernel::current!().group_leader().into();
        let g = Arc::pin_init(
            pin_init!(G15CeGroup {
                task,
                state <- new_spinlock!(
                    G15CeState {
                        inflight: 0,
                        busy_from: 0,
                        busy_end: 0,
                        turn_from: 0,
                        wait_until: 0,
                        busy: 0,
                        turn: 0,
                        waited: 0,
                        sampled: 0,
                        cpu: None,
                        ser: 0,
                        alone: 0,
                        util_i: 0,
                        frame_i: 0,
                        frame_at: 0,
                        frames: 0,
                        late: 0,
                        waits: 0,
                        tr: [0; 12],
                    },
                    "g15_ce_group"
                ),
                effort: AtomicU32::new(0),
                serial: AtomicU32::new(0),
                frame: AtomicU32::new(0),
                blocked: AtomicI64::new(0),
            }),
            GFP_KERNEL,
        )?;
        self.g15.ce.lock().groups.push(g.clone(), GFP_KERNEL)?;
        Ok(g)
    }

    /// `g`'s queue is gone: its effort no longer counts.
    pub(crate) fn g15_ce_put(&self, g: &Arc<G15CeGroup>) {
        let mut ce = self.g15.ce.lock();
        ce.groups.retain(|x| !Arc::ptr_eq(x, g));
        self.g15_ce_send_locked(&mut ce);
    }

    /// A job of `g` begins on the GPU (`gpuWorkBegin`).
    pub(crate) fn g15_ce_begin(&self, g: &G15CeGroup, f: &G15CeFence) {
        let now = now_ns();
        let mut s = g.state.lock();
        let from = (now - PRELOAD_NS).max(f.submit).max(s.sampled);
        if f.submit > now - PRELOAD_NS {
            s.tr[TR_SUBMIT] += 1;
        }
        if s.inflight == 0 {
            if s.busy_end > from {
                s.tr[TR_BUSYEND] += 1;
            }
            let from = from.max(s.busy_end);
            if s.turn_from != 0 {
                s.tr[TR_TURNS] += 1;
                if from - s.turn_from > TURN_MAX_NS {
                    s.tr[TR_CLAMPED] += 1;
                }
                s.turn += (from - s.turn_from).clamp(0, TURN_MAX_NS);
                s.turn_from = 0;
            }
            s.busy_from = from;
            f.begin.store(from, Ordering::Relaxed);
        } else {
            s.tr[TR_OVERLAP] += 1;
            f.begin.store(now, Ordering::Relaxed);
        }
        s.inflight += 1;
    }

    /// A job of `g` has signaled (`gpuWorkEnd`, and a frame's end).
    pub(crate) fn g15_ce_end(&self, g: &G15CeGroup, f: &G15CeFence) {
        let now = now_ns();
        let begin = f.begin.load(Ordering::Relaxed);
        if begin == 0 {
            // Never begun: its run failed before it rang anything.
            return;
        }
        let frame = {
            let mut s = g.state.lock();
            s.inflight = s.inflight.saturating_sub(1);
            let wait = f.wait.load(Ordering::Relaxed);
            if wait != 0 {
                let from = wait.max(begin).max(s.wait_until).max(s.sampled);
                s.waited += (now - from).max(0);
                s.wait_until = now;
                s.waits += 1;
                G15_CE_WAITS.fetch_add(1, Ordering::Relaxed);
            }
            if s.inflight == 0 {
                s.busy += now - s.busy_from;
                s.busy_end = now;
                g.blocked.store(0, Ordering::Relaxed);
                // A waiter woken: the CPU's turn until the next job.
                s.turn_from = if wait != 0 { now } else { 0 };
                if wait == 0 {
                    s.tr[TR_NOWAIT] += 1;
                }
            }
            let deadline = f.deadline.load(Ordering::Relaxed);
            let interval = deadline - f.submit;
            // A deadline under `FRAME_MIN_NS` after the submission is no
            // frame (no panel runs that fast): a hint any fence holder can
            // set (`SYNC_IOC_SET_DEADLINE`), not counted.
            if deadline != i64::MAX && interval >= FRAME_MIN_NS {
                // `multiAgentErrorDistribute`: a job alone is a GPU-only
                // instance, which takes the whole error; 0.32 of it rising,
                // 0.16 falling.
                let err = muldiv(now - f.submit, ONE, interval) - FRAME_TARGET;
                let di = if err > 0 {
                    muldiv(err, 8, 25)
                } else {
                    muldiv(err, 4, 25)
                };
                s.frame_i = (s.frame_i + di).clamp(0, ONE);
                s.frame_at = now;
                s.frames += 1;
                G15_CE_FRAMES.fetch_add(1, Ordering::Relaxed);
                if now > deadline {
                    s.late += 1;
                    G15_CE_LATE.fetch_add(1, Ordering::Relaxed);
                }
                g.publish(&s, now);
                true
            } else {
                false
            }
        };
        // A raise goes out at once; a fall waits for the next sample, so
        // the completion path takes the device's lock only to raise.
        if frame && g.effort.load(Ordering::Relaxed) > G15_CE_SENT.load(Ordering::Relaxed) {
            self.g15_ce_send();
        }
    }

    /// Sends the largest group's effort if it changed. Returns it.
    fn g15_ce_send_locked(&self, ce: &mut G15Ce) -> u32 {
        let v = ce
            .groups
            .iter()
            .map(|g| g.effort.load(Ordering::Relaxed))
            .max()
            .unwrap_or(0)
            .min(1 << 16);
        if v != ce.sent {
            let now = now_ns();
            if ce.sent != 0 {
                let held = (now - ce.sent_at).max(0) as u64;
                ce.on_ns += held;
                ce.ce_us = ce.ce_us.saturating_add((held / 1000).saturating_mul(u64::from(ce.sent)));
            }
            ce.sent_at = now;
            self.g15_clpc_ce(Some(v));
            ce.sent = v;
            ce.writes += 1;
            G15_CE_SENT.store(v, Ordering::Relaxed);
        }
        v
    }

    /// PB +0xE8, CLPC's deadline control effort (`setCLPCDeadlineControlEffort`
    /// 0xfffffe0008b906a4, a plain store): with `ce`, writes it and cleans
    /// the line to memory. Returns the value.
    fn g15_clpc_ce(&self, ce: Option<u32>) -> u32 {
        self.initdata.pb_table.with(|raw, _| {
            let w = &raw.deadline_ce;
            if let Some(v) = ce {
                w.store(v, Ordering::Release);
                crate::mem::dc_civac(core::ptr::from_ref(w).cast(), 4);
            }
            w.load(Ordering::Relaxed)
        })
    }

    fn g15_ce_send(&self) {
        let mut ce = self.g15.ce.lock();
        self.g15_ce_send_locked(&mut ce);
    }

    /// The poller's share: every 16 ms, each group's sample and the effort
    /// sent. Returns when it wants the next pass while any group holds an
    /// effort.
    pub(crate) fn g15_ce_poll(&self) -> Option<kernel::time::Jiffies> {
        if G15_CE_MODE.load(Ordering::Relaxed) == 0 {
            return None;
        }
        let now = now_ns();
        let mut ce = self.g15.ce.lock();
        if ce.groups.is_empty() {
            return None;
        }
        let due = ce.sampled + SAMPLE_NS;
        if now < due {
            // An idle poller wakes for a sample only while an effort is held.
            return ce
                .live
                .then(|| kernel::time::msecs_to_jiffies(((due - now) / 1_000_000).max(1) as u32));
        }
        ce.sampled = now;
        let mut live = false;
        for g in ce.groups.iter() {
            live |= g.sample(now);
        }
        let v = self.g15_ce_send_locked(&mut ce);
        ce.live = live || v != 0;
        ce.live
            .then(|| kernel::time::msecs_to_jiffies((SAMPLE_NS / 1_000_000) as u32))
    }

    /// Sets the mode (`G15_CE_*`) and sends the effort it leaves.
    pub(crate) fn g15_ce_set(&self, mode: u32) -> Result {
        if mode > (G15_CE_SERIAL | G15_CE_DEADLINE) {
            return Err(EINVAL);
        }
        G15_CE_MODE.store(mode, Ordering::Relaxed);
        let now = now_ns();
        let mut ce = self.g15.ce.lock();
        for g in ce.groups.iter() {
            g.publish(&g.state.lock(), now);
        }
        self.g15_ce_send_locked(&mut ce);
        drop(ce);
        // The samples that decay an effort run in the poller's passes, parked
        // on an idle GPU: one now, so a value sent here does not stay.
        self.g15_kick(true);
        Ok(())
    }

    /// debugfs `asahi/g15_ce`: the mode, the CE sent, its writes, every
    /// queue's frames, late frames and waited jobs so far, the ms CE was
    /// above 0 and its integral in effort × ms; then a line a
    /// group: pid, effort, serial and deadline efforts, the filtered serial
    /// and GPU-alone shares (all /65536), waited jobs, frames, late frames.
    pub(crate) fn g15_ce_show(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ce = self.g15.ce.lock();
        // The time CE has been above 0 and its integral, in ms and effort ×
        // ms, the current value's share so far included.
        let (mut on, mut int) = (ce.on_ns, ce.ce_us);
        if ce.sent != 0 {
            let held = (now_ns() - ce.sent_at).max(0) as u64;
            on += held;
            int = int.saturating_add((held / 1000).saturating_mul(u64::from(ce.sent)));
        }
        writeln!(
            f,
            "{} {} {} {} {} {} {} {}",
            G15_CE_MODE.load(Ordering::Relaxed),
            ce.sent,
            ce.writes,
            G15_CE_FRAMES.load(Ordering::Relaxed),
            G15_CE_LATE.load(Ordering::Relaxed),
            G15_CE_WAITS.load(Ordering::Relaxed),
            on / 1_000_000,
            int / (1000 << 16)
        )?;
        for g in ce.groups.iter() {
            let (ser, alone, waits, frames, late, tr) = {
                let s = g.state.lock();
                (s.ser, s.alone, s.waits, s.frames, s.late, s.tr)
            };
            writeln!(
                f,
                "{} {} {} {} {} {} {} {} {}",
                g.task.pid(),
                g.effort.load(Ordering::Relaxed),
                g.serial.load(Ordering::Relaxed),
                g.frame.load(Ordering::Relaxed),
                ser,
                alone,
                waits,
                frames,
                late
            )?;
            // [tr] us: window busy turn waited beside alone; then counts:
            // overlapping begins, ends with no wait, turns, clamped turns,
            // begins from the submission, from the previous end
            writeln!(
                f,
                "  tr {} {} {} {} {} {} {} {} {} {} {} {}",
                tr[TR_W] / 1000,
                tr[TR_BUSY] / 1000,
                tr[TR_TURN] / 1000,
                tr[TR_WAITED] / 1000,
                tr[TR_BESIDE] / 1000,
                tr[TR_ALONE] / 1000,
                tr[TR_OVERLAP],
                tr[TR_NOWAIT],
                tr[TR_TURNS],
                tr[TR_CLAMPED],
                tr[TR_SUBMIT],
                tr[TR_BUSYEND]
            )?;
        }
        Ok(())
    }
}
