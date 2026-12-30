// SPDX-License-Identifier: GPL-2.0-only

//! A ceiling on the fastest CPU clusters' clocks while the GPU never waits for work.
//!
//! A game the GPU holds back still runs its CPU work in bursts at the clocks schedutil gives a busy
//! core. Cyberpunk 2077 fans each frame's jobs out to nine threads on the ten P cores at once: the
//! P clusters spend the burst near their top (4,056 MHz) and the rest of the frame near their
//! bottom, and the frame then waits for the GPU anyway. A P core's energy a cycle at 4,056 MHz is
//! about twice its energy at 2,616 (the energy model's 31,203 against 16,004); capped there for a
//! whole run, the benchmark kept its frames (28.52 against 28.53 fps) for 2.75 W less, the GPU
//! never waiting for a submission in either arm.
//!
//! The firmware's utilization samples (every 8 ms) count the GPU busy while a data master has
//! work, a job waiting on another's results included: Cyberpunk's benchmark reads 100 % against
//! its jobs' own union's 98.1 %. The share falls only when nothing is submitted, when the CPU, or
//! the game, is the limit. Once the share has stayed at 99.5 % or more through `ENTER` windows in
//! a row, each cpufreq policy at the system's top clock gets a maximum request at the ceiling.
//! The first window the GPU waits in, or stops, the requests go: a game the CPU holds back leaves
//! the GPU waiting, so it never meets the ceiling, and one that becomes CPU-bound under it gets
//! its clocks back within a window. A release in which the GPU waited (not one in which it
//! stopped) doubles the run the next ceiling needs, up to `ENTER_MAX`, so a game at the edge does
//! not flap; `SETTLED` windows the GPU runs through with no such release, or a new ceiling, bring
//! it back to `ENTER`, so one game's or phase's releases do not keep the ceiling from the next.
//!
//! A request is linked into its policy's constraints, which live as long as the policy: CPUs
//! going offline and back keep it, and a policy is freed only with its CPU's device
//! (`cpufreq_remove_dev`), which this hardware never removes (as `macsmc-profile`'s requests).
//!
//! The GPU kept busy by work the CPU does not feed (a loading screen, a game beside a build)
//! would cap a CPU-bound thread for nothing, so the ceiling is taken only while none of the CPUs
//! it caps was busy for `CPU_ENTER` of a window: a CPU-bound thread fills its CPU at any clock,
//! while schedutil keeps a thread with room near 80 % busy at the clock it picks. Under the
//! ceiling only a waiting GPU releases it, as a thread the ceiling slows fills its CPU whether or
//! not the GPU needs it sooner.
//!
//! A program with a pace of its own may have a ceiling on the GPU's state (gpu/g15/pace.rs), which
//! brings the busy share near 100 % though the GPU does not set the frame: no window under that one
//! is judged, and this ceiling goes. The one in force already is worth more (`IN_FORCE`): the
//! other one is not taken beside it.
//!
//! Such a program may have a higher ceiling here as well (`PACED`, `PACED_KHZ`): pace.rs times its
//! pictures and says when, this file puts it in place at the next kick and takes it off when the
//! GPU stops. A thread that fills its CPU (`FILLED`) keeps it off: one that sets the pace itself,
//! or one of another program, which would only run slower. This file's own ceiling goes before it.
//! Under either ceiling of pace.rs, the CPU's or the GPU's, the CPU's memory stalls hold the DRAM
//! and the fabric at their middle clocks at most (`apple_pmp_report_paced`). It is not judged by
//! the pictures: a loss would be laid to a ceiling. So it needs CPUs with room (`LOW_ENTER`,
//! `LOW_LEAVE`), whose threads may take a tenth longer.
//!
//! The ceiling is debugfs `asahi/g15_cpu_ceiling_khz` (`CEILING_KHZ`), 0 for none.
//! A system whose P-cores' top clock is at or under it gets none.

use crate::gpu;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use kernel::{
    bindings,
    prelude::*,
    sync::{Arc, Mutex},
    time::{msecs_to_jiffies, Instant, Monotonic},
    workqueue::{self, DelayedWork, Work},
};

/// The ceiling in kHz while the GPU never waits for work; 0: none. By default 2,424 MHz on
/// t6034, the lowest P-core clock under which Cyberpunk 2077's pacing stayed level (2,172 MHz
/// slowed its slowest frames); the probe sets none on the other chips.
pub(crate) static CEILING_KHZ: AtomicU32 = AtomicU32::new(2_424_000);
/// Writes to `CEILING_KHZ`, each published after its value.
pub(crate) static SWITCHES: AtomicU32 = AtomicU32::new(0);
/// The ceiling in force, in kHz (0: none).
pub(crate) static IN_FORCE: AtomicU32 = AtomicU32::new(0);
/// The times the ceiling was taken, the switch's proof.
pub(crate) static ENGAGED: AtomicU64 = AtomicU64::new(0);
/// The last judged window's busy share, in thousandths.
pub(crate) static LAST_PERMILLE: AtomicU32 = AtomicU32::new(0);
/// Windows the GPU ran through, and of them those it never waited in.
pub(crate) static JUDGED: AtomicU64 = AtomicU64::new(0);
pub(crate) static FED: AtomicU64 = AtomicU64::new(0);
/// Windows that ended with the ceiling in force.
pub(crate) static HELD: AtomicU64 = AtomicU64::new(0);
/// The last window's busiest capped CPU's busy share, in thousandths.
pub(crate) static LAST_CPU_PERMILLE: AtomicU32 = AtomicU32::new(0);
/// Windows the GPU never waited in that a busy CPU kept from the ceiling.
pub(crate) static CPU_BUSY: AtomicU64 = AtomicU64::new(0);
/// The windows the GPU never waited in by their busiest capped CPU's busy share, in tenths (the
/// last, a full window), without the ceiling and under it.
pub(crate) static CPU_SHARES: [[AtomicU64; 11]; 2] =
    [const { [const { AtomicU64::new(0) }; 11] }; 2];

/// The program that submits keeps its pace under a ceiling on the CPU (gpu/g15/pace.rs), and
/// whether that one is in place.
pub(crate) static PACED: AtomicBool = AtomicBool::new(false);
pub(crate) static PACED_IN_FORCE: AtomicBool = AtomicBool::new(false);
/// A thread fills its CPU: no ceiling for the paced program.
pub(crate) static FILLED: AtomicBool = AtomicBool::new(false);
/// The memory stalls' limit is in place.
pub(crate) static STALLS_LOW: AtomicBool = AtomicBool::new(false);
/// Whether pace.rs has a ceiling on the CPU and on the GPU, as it was last acted on.
static SEEN: AtomicU32 = AtomicU32::new(0);
/// The GPU was kicked, by a submission or a completion, since the last window's end.
static KICKED: AtomicBool = AtomicBool::new(false);
/// The ceiling for it, in kHz: Elden Ring at its 60 fps showed the same pictures at the same
/// evenness as without one, for 3.3 W less of 76; at 2,616 MHz it lost some for one watt more.
const PACED_KHZ: u32 = 2_988_000;
/// A capped CPU this busy (thousandths) for `FULL_RUN` windows in a row has a thread that fills
/// it (`FILLED`), until none was `CPU_ENTER` busy for `ENTER` windows.
const FULL: u64 = 990;
const FULL_RUN: u32 = 8;
/// The busiest capped CPU's share of a window (thousandths) under which the memory stalls' limit
/// comes, and from which it goes.
const LOW_ENTER: u32 = 850;
const LOW_LEAVE: u32 = 950;

/// A window, in ms.
const PERIOD_MS: u32 = 250;
/// The firmware's ticks a ms.
const TICKS_MS: u64 = 24_000;
/// Busy share, in thousandths, a window needs: the GPU did not wait.
const BUSY_PERMILLE: u64 = 995;
/// Windows in a row the GPU did not wait before the ceiling is taken.
const ENTER: u32 = 4;
/// The most windows in a row the ceiling can need (32 s).
const ENTER_MAX: u32 = 128;
/// Windows the GPU runs through with no release before the run the ceiling needs is `ENTER`
/// again (30 s).
const SETTLED: u32 = 120;
/// The share of a window the samples cover, in percent, below which the GPU counts as stopped.
const COVER_PCT: u64 = 80;
/// The busiest capped CPU's share of a window, in thousandths, under which the ceiling is taken:
/// no CPU-bound thread.
const CPU_ENTER: u64 = 950;

/// A policy's maximum request, which the policy's constraint list links while it is active.
struct QosReq(bindings::freq_qos_request);

// SAFETY: the request is a plain C struct its policy's constraint list links; it is reached only
// under `State`'s lock and that list's lock, from any thread.
unsafe impl Send for QosReq {}

/// `ceilings()`: one on the CPU (`PACED`), one on the GPU (`G15_PACE_CAP`).
const ON_CPU: u32 = 1;
const ON_GPU: u32 = 2;

/// The ceilings pace.rs asks for.
fn ceilings() -> u32 {
    let cpu = PACED.load(Ordering::Relaxed);
    let gpu = gpu::G15_PACE_CAP.load(Ordering::Relaxed) != 0;
    u32::from(cpu) * ON_CPU + u32::from(gpu) * ON_GPU
}

struct State {
    /// The busy and sampled ticks at the last window's end.
    last: (u64, u64),
    /// The last window's end.
    at: Instant<Monotonic>,
    /// Windows in a row the GPU did not wait.
    run: u32,
    /// The run the ceiling needs (`ENTER` to `ENTER_MAX`).
    need: u32,
    /// Windows the GPU ran through since the ceiling last went with the GPU waiting, or since a
    /// write to the switch.
    quiet: u32,
    /// The write to the switch (`SWITCHES`) the run it needs was learnt under.
    armed: u32,
    /// The ceiling in force (kHz), 0 for none.
    khz: u32,
    /// What the requests ask for (kHz), 0 without any: `khz`, or the paced program's.
    placed: u32,
    /// The windows in a row that say otherwise than `FILLED`.
    full_run: u32,
    /// Each CPU's idle and wall time (us) at the last window's end.
    idle: KVec<(u64, u64)>,
    /// One request a policy at the top clock while the ceiling is in force, at its owner CPU's
    /// index; boxed, as the policy's constraint list links it.
    reqs: KVec<Option<KBox<QosReq>>>,
}

/// The ceiling's window, a delayed work the GPU's kick queues.
#[pin_data]
pub(crate) struct CpuCeiling {
    gpu: Arc<dyn gpu::GpuManager>,
    #[pin]
    state: Mutex<State>,
    #[pin]
    work: DelayedWork<CpuCeiling>,
    /// Puts the paced program's ceiling in place or takes it off between two windows.
    #[pin]
    place: Work<CpuCeiling, 1>,
}

kernel::impl_has_delayed_work! {
    impl HasDelayedWork<Self> for CpuCeiling { self.work }
}

kernel::impl_has_work! {
    impl HasWork<Self, 1> for CpuCeiling { self.place }
}

/// The highest top clock of any policy, in kHz.
fn top_khz() -> u32 {
    // SAFETY: `nr_cpu_ids` is set at boot and read only after.
    let n = unsafe { bindings::nr_cpu_ids };
    let mut top = 0;
    for cpu in 0..n {
        // SAFETY: a CPU index below `nr_cpu_ids`; the reference is put back below.
        let p = unsafe { bindings::cpufreq_cpu_get(cpu) };
        if p.is_null() {
            continue;
        }
        // SAFETY: `p` is a policy `cpufreq_cpu_get` holds for us.
        top = top.max(unsafe { (*p).cpuinfo.max_freq });
        // SAFETY: the reference taken above.
        unsafe { bindings::cpufreq_cpu_put(p) };
    }
    top
}

impl State {
    /// The busy share, in thousandths, of the busiest CPU of the policies at the top clock (those
    /// the ceiling takes) since the last window.
    fn cpu_busy_max(&mut self) -> u64 {
        let top = top_khz();
        let mut max = 0;
        for (cpu, last) in self.idle.iter_mut().enumerate() {
            // SAFETY: an index below `nr_cpu_ids` (the vector's length); put back below.
            let p = unsafe { bindings::cpufreq_cpu_get(cpu as u32) };
            if p.is_null() {
                // Offline (a system sleep parks the secondaries): its idle time stood still while
                // its wall time ran, so its first window back is not measured.
                *last = (0, 0);
                continue;
            }
            // SAFETY: `p` is a policy we hold.
            let capped = unsafe { (*p).cpuinfo.max_freq } == top;
            // SAFETY: the reference taken above.
            unsafe { bindings::cpufreq_cpu_put(p) };
            if !capped {
                continue;
            }
            let mut wall = 0;
            // SAFETY: an online CPU's index (it has a policy) and a place for its wall time; I/O
            // waits count as idle.
            let idle = unsafe { bindings::get_cpu_idle_time(cpu as u32, &mut wall, 0) };
            let (li, lw) = core::mem::replace(last, (idle, wall));
            let dw = wall.wrapping_sub(lw);
            if lw == 0 || dw == 0 || dw > 1 << 40 {
                continue;
            }
            let di = idle.wrapping_sub(li).min(dw);
            max = max.max(1000 - di * 1000 / dw);
        }
        max
    }

    /// Puts the ceiling that counts now on the clusters: this file's own, or the one for a program
    /// that keeps its pace under it while the GPU has work (`ran`); and the limit on what such a
    /// program's memory stalls ask for.
    fn place(&mut self, ran: bool) {
        let ceilings = ceilings();
        SEEN.store(ceilings, Ordering::Relaxed);
        let paced = ceilings & ON_CPU != 0 && ran && self.khz == 0;
        self.set(if paced { PACED_KHZ } else { self.khz });
        PACED_IN_FORCE.store(paced, Ordering::Relaxed);
        let room = if STALLS_LOW.load(Ordering::Relaxed) {
            LOW_LEAVE
        } else {
            LOW_ENTER
        };
        let low = ceilings != 0 && ran && LAST_CPU_PERMILLE.load(Ordering::Relaxed) < room;
        // SAFETY: a store in the PMP's driver, built in, from any context.
        unsafe { bindings::apple_pmp_report_paced(low) };
        STALLS_LOW.store(low, Ordering::Relaxed);
    }

    /// Whether anything is in place that a window has to take off once the GPU stops.
    fn held(&self) -> bool {
        self.placed != 0 || STALLS_LOW.load(Ordering::Relaxed)
    }

    /// Whether a thread fills its CPU, by a window's busiest capped CPU (thousandths).
    fn fills(&mut self, cpu: u64) {
        let filled = FILLED.load(Ordering::Relaxed);
        let (other, run) = if filled {
            (cpu < CPU_ENTER, ENTER)
        } else {
            (cpu >= FULL, FULL_RUN)
        };
        self.full_run = if other { self.full_run + 1 } else { 0 };
        if self.full_run >= run {
            FILLED.store(!filled, Ordering::Relaxed);
            self.full_run = 0;
        }
    }

    /// Puts the requests at `khz` (0: none) on each policy at the top clock.
    fn set(&mut self, khz: u32) {
        if khz == self.placed {
            return;
        }
        if khz == 0 {
            for r in self.reqs.iter_mut() {
                if let Some(mut q) = r.take() {
                    // SAFETY: an active request `freq_qos_add_request` added; removed once.
                    unsafe { bindings::freq_qos_remove_request(&mut q.0) };
                }
            }
            self.placed = 0;
            return;
        }
        if self.placed != 0 {
            for q in self.reqs.iter_mut().flatten() {
                // SAFETY: an active request.
                unsafe { bindings::freq_qos_update_request(&mut q.0, khz as i32) };
            }
            self.placed = khz;
            return;
        }
        let top = top_khz();
        for (cpu, r) in self.reqs.iter_mut().enumerate() {
            // SAFETY: an index below `nr_cpu_ids` (the vector's length); put back below.
            let p = unsafe { bindings::cpufreq_cpu_get(cpu as u32) };
            if p.is_null() {
                continue;
            }
            // SAFETY: `p` is a policy we hold. Its owner CPU's request alone, for the policies at
            // the top clock: the slower clusters keep theirs.
            let (owner, max) = unsafe { ((*p).cpu as usize == cpu, (*p).cpuinfo.max_freq) };
            if owner && max == top && max > khz {
                if let Ok(mut q) = KBox::new(
                    // SAFETY: all zero is an inactive request.
                    QosReq(unsafe { core::mem::zeroed() }),
                    GFP_KERNEL,
                ) {
                    // SAFETY: `p`'s constraints, and a request that stays boxed, so at one
                    // address, until `freq_qos_remove_request`.
                    let ret = unsafe {
                        bindings::freq_qos_add_request(
                            &mut (*p).constraints,
                            &mut q.0,
                            bindings::freq_qos_req_type_FREQ_QOS_MAX,
                            khz as i32,
                        )
                    };
                    if ret >= 0 {
                        *r = Some(q);
                    }
                }
            }
            // SAFETY: the reference taken above.
            unsafe { bindings::cpufreq_cpu_put(p) };
        }
        self.placed = khz;
    }
}

impl CpuCeiling {
    pub(crate) fn new(gpu: Arc<dyn gpu::GpuManager>) -> Result<Arc<Self>> {
        // SAFETY: as in `top_khz`.
        let n = unsafe { bindings::nr_cpu_ids } as usize;
        let mut reqs = KVec::with_capacity(n, GFP_KERNEL)?;
        let mut idle = KVec::with_capacity(n, GFP_KERNEL)?;
        for _ in 0..n {
            reqs.push(None, GFP_KERNEL)?;
            idle.push((0, 0), GFP_KERNEL)?;
        }
        let last = gpu.g15_busy_any();
        Arc::pin_init(
            pin_init!(CpuCeiling {
                gpu,
                state <- kernel::new_mutex!(State {
                    last: (last.0, last.1),
                    at: Instant::<Monotonic>::now(),
                    run: 0,
                    need: ENTER,
                    quiet: 0,
                    armed: 0,
                    khz: 0,
                    placed: 0,
                    full_run: 0,
                    idle,
                    reqs,
                }),
                work <- kernel::new_delayed_work!("CpuCeiling::work"),
                place <- kernel::new_work!("CpuCeiling::place"),
            }),
            GFP_KERNEL,
        )
    }

    /// Queues the next window unless one is queued: the GPU's kick, at a submission or a
    /// completion. Nothing while no ceiling can come. One of pace.rs's, when it has come or gone,
    /// does not wait for the window.
    pub(crate) fn kick(this: &Arc<Self>) {
        KICKED.store(true, Ordering::Relaxed);
        if ceilings() != SEEN.load(Ordering::Relaxed) {
            let _ = workqueue::system_dfl().enqueue::<Arc<Self>, 1>(this.clone());
        }
        if Self::wanted() {
            let _ = workqueue::system_dfl()
                .enqueue_delayed::<Arc<Self>, 0>(this.clone(), msecs_to_jiffies(PERIOD_MS));
        }
    }

    /// Whether the windows have something to judge: this file's ceiling, one of pace.rs's, or a
    /// thread that filled its CPU, until it no longer does.
    fn wanted() -> bool {
        CEILING_KHZ.load(Ordering::Relaxed) != 0
            || ceilings() != 0
            || FILLED.load(Ordering::Relaxed)
    }

    /// Drops the ceiling: at the driver's unbind, once no window runs.
    fn release(&self) {
        PACED.store(false, Ordering::Relaxed);
        gpu::G15_PACE_CAP.store(0, Ordering::Relaxed);
        let mut st = self.state.lock();
        st.khz = 0;
        st.place(false);
        IN_FORCE.store(0, Ordering::Relaxed);
    }
}

impl workqueue::WorkItem<1> for CpuCeiling {
    type Pointer = Arc<CpuCeiling>;

    fn run(this: Arc<CpuCeiling>) {
        // The kick came with the GPU's work. A window that saw the GPU stop since then may be the
        // last: another one has to see it again.
        let mut st = this.state.lock();
        st.place(true);
        let again = st.held();
        drop(st);
        if again {
            let _ = workqueue::system_dfl()
                .enqueue_delayed::<Arc<Self>, 0>(this, msecs_to_jiffies(PERIOD_MS));
        }
    }
}

impl workqueue::WorkItem for CpuCeiling {
    type Pointer = Arc<CpuCeiling>;

    fn run(this: Arc<CpuCeiling>) {
        // A write seen here comes with its value.
        let switches = SWITCHES.load(Ordering::Acquire);
        let ceiling = CEILING_KHZ.load(Ordering::Relaxed);
        let (busy, sampled, on) = this.gpu.g15_busy_any();
        let mut st = this.state.lock();
        let (db, ds) = (
            busy.wrapping_sub(st.last.0),
            sampled.wrapping_sub(st.last.1),
        );
        let ms = st.at.elapsed().as_millis().max(1) as u64;
        st.last = (busy, sampled);
        // Not by the samples: a short frame falls between two of them, and a GPU that is kept on
        // samples on without work.
        let ran = KICKED.swap(false, Ordering::Relaxed);
        st.at = Instant::<Monotonic>::now();
        let paced = gpu::G15_PACE_CAP.load(Ordering::Relaxed) != 0;
        let covered = !paced && ds * 100 >= ms * TICKS_MS * COVER_PCT;
        let fed = on && covered && db * 1000 >= ds * BUSY_PERMILLE;
        if on && covered {
            LAST_PERMILLE.store((db * 1000 / ds) as u32, Ordering::Relaxed);
            JUDGED.fetch_add(1, Ordering::Relaxed);
            if fed {
                FED.fetch_add(1, Ordering::Relaxed);
            }
        }
        let cpu = st.cpu_busy_max();
        LAST_CPU_PERMILLE.store(cpu as u32, Ordering::Relaxed);
        st.fills(cpu);
        let room = st.khz != 0 || cpu < CPU_ENTER;
        if fed {
            CPU_SHARES[usize::from(st.khz != 0)][(cpu / 100).min(10) as usize]
                .fetch_add(1, Ordering::Relaxed);
            if !room {
                CPU_BUSY.fetch_add(1, Ordering::Relaxed);
            }
        }
        let ok = fed && room;
        st.run = if ok { st.run.saturating_add(1) } else { 0 };
        if switches != st.armed {
            st.armed = switches;
            st.need = ENTER;
            st.quiet = 0;
        }
        if on && covered {
            if st.khz != 0 && !ok {
                // The GPU waited under the ceiling: the CPU may be the limit now.
                st.need = (st.need * 2).min(ENTER_MAX);
                st.quiet = 0;
            } else {
                st.quiet = st.quiet.saturating_add(1);
                if st.quiet >= SETTLED {
                    st.need = ENTER;
                }
            }
        }
        let want = if ceiling == 0 || !ok {
            0
        } else if st.khz != 0 || st.run >= st.need {
            ceiling
        } else {
            0
        };
        if want != 0 && st.khz == 0 {
            ENGAGED.fetch_add(1, Ordering::Relaxed);
        }
        st.khz = want;
        st.place(ran);
        IN_FORCE.store(st.khz, Ordering::Relaxed);
        if st.khz != 0 {
            HELD.fetch_add(1, Ordering::Relaxed);
        }
        // Windows go on while the GPU runs or something is in place; the next kick starts them again.
        let again = Self::wanted() && on || st.held();
        drop(st);
        if again {
            let _ = workqueue::system_dfl()
                .enqueue_delayed::<Arc<Self>, 0>(this, msecs_to_jiffies(PERIOD_MS));
        }
    }
}

/// Stops the ceiling's windows and drops its requests when dropped, after the GPU's kick is gone.
pub(crate) struct CpuCeilingStop(pub(crate) Arc<CpuCeiling>);

impl Drop for CpuCeilingStop {
    fn drop(&mut self) {
        use kernel::workqueue::HasWork;
        let ptr = Arc::as_ptr(&self.0);
        // First the work that only the kick queues, as it may queue a window.
        // SAFETY: `ptr` is alive through `self.0`, `place` a work of its own.
        let pending = unsafe {
            bindings::cancel_work_sync(Work::raw_get(
                <CpuCeiling as HasWork<CpuCeiling, 1>>::raw_get_work(ptr.cast_mut()),
            ))
        };
        if pending {
            // SAFETY: as a window's below.
            drop(unsafe { Arc::from_raw(ptr) });
        }
        // SAFETY: as `G15PollerStop`'s: `ptr` is alive through `self.0`, its `work` the delayed
        // work the windows queue; a window that queues the next during the cancel is refused.
        let pending = unsafe {
            let work = Work::raw_get(<CpuCeiling as HasWork<CpuCeiling, 0>>::raw_get_work(
                ptr.cast_mut(),
            ));
            bindings::cancel_delayed_work_sync(kernel::container_of!(
                work,
                bindings::delayed_work,
                work
            ))
        };
        if pending {
            // SAFETY: a queued window holds the `Arc` its enqueue gave the queue, taken off unrun.
            drop(unsafe { Arc::from_raw(ptr) });
        }
        self.0.release();
    }
}
