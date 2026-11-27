// SPDX-License-Identifier: GPL-2.0-only

//! G15 performance counters: where the GPU's time and the submit path's go.
//!
//! - **GPU time per job.** A job's second timestamp record has the firmware
//!   read its data master's start and end counters
//!   (`_AGFHALCommandBufferTimestampEnd`) and keep the earliest start and
//!   the latest end in the two slots whose addresses the job state holds at
//!   the record's +0x0C. macOS points them at the command buffer's GPU start
//!   and end times; the fork points them past the end of the job state and
//!   reads them when the job retires.
//! - **Performance-state residency.** At each change of the GPU's
//!   performance state (`AGFA_PerfTargetSet`, `AGFA_PowerUp`,
//!   `AGFA_PowerDown`) the firmware posts a type 0xF record to the
//!   statistics ring: +0x04 its timestamp, +0x0C the new state (HwDataA
//!   +0x38, 0 when off). A change from 0 counts a power-up.
//! - **Utilization.** Every power sample period (8 ms here) it posts a type
//!   4 record (`AGFA_BackgroundTick`): +0x04 its timestamp, and at +0x0C to
//!   +0x18 the percentage of the period during which the TA, the 3D and the
//!   CL data master, and any of them, were busy. A data master counts as
//!   busy from its first job to the GPU's next idle.
//! - **Submission.** The time the kernel spends in a G15 submission.
//! - **The firmware's clock.** Each command ring entry carries its submit
//!   time at +0x00 (macOS's `mach_absolute_time()`), from which the
//!   firmware's idle-off predictor learns when work arrives in its power
//!   sample period. It must be in the firmware's timebase: the AP's counter
//!   in 24 MHz ticks, less the least skew a statistics record has shown
//!   between the two clocks.
//! - **Per process.** The GPU time and jobs of each process's retired work,
//!   by its channels' owner, for the `CLIENTS` processes that retired work
//!   most recently.
//!
//! The data masters' counters and the statistics ring's timestamps tick at
//! 24 MHz (the firmware turns ticks into nanoseconds as `125 * ticks / 3`);
//! the AP's counter runs at 1 GHz on the M3. debugfs `asahi/perf` prints
//! the totals since probe.
//!
//! Spec: stream.md, channel-table.md, power.md.

use super::*;
use core::sync::atomic::AtomicI64;
use kernel::fmt;

/// A job's times: the GPU start and end, which the firmware writes, then the
/// host's submit time, for the timeline. In a non-cacheable block of their
/// own: the firmware writes a job state back only up to the state's end, so
/// its cached line of anything further may never reach memory.
pub(super) const TIMES_SIZE: usize = 24;

/// The data masters, as the counters index them.
const DM_TA: usize = 0;
const DM_3D: usize = 1;
const DM_CL: usize = 2;

/// The processes the counters keep apart; past them the one that retired
/// work least recently joins PID 0's entry.
const CLIENTS: usize = 32;

/// A process's retired work: GPU ticks and jobs per data master, and when it
/// last retired some (`CLIENT_SEQ`).
#[derive(Default, Clone, Copy)]
struct G15Client {
    pid: u32,
    ticks: [u64; 3],
    jobs: [u64; 3],
    last: u64,
}

/// The retired jobs the timeline (`asahi/jobs`) keeps.
const TIMELINE: usize = 512;

/// One retired job's times in the firmware's 24 MHz ticks, each its GPU
/// start, its GPU end and the host's submit time; a pass's TA and 3D jobs
/// in one entry.
#[derive(Default, Clone, Copy)]
struct G15Times {
    pid: u32,
    cl: bool,
    t: [[u64; 3]; 2],
}

/// Orders the clients' retirements (one GPU, so one sequence).
static CLIENT_SEQ: AtomicU64 = AtomicU64::new(0);

impl G15Client {
    fn add(&mut self, o: &G15Client) {
        for dm in 0..3 {
            // Wrapping, as the device's own counts (`gpu`) do.
            self.ticks[dm] = self.ticks[dm].wrapping_add(o.ticks[dm]);
            self.jobs[dm] += o.jobs[dm];
        }
        self.last = self.last.max(o.last);
    }
}

/// Data master ticks (24 MHz) to nanoseconds, exact and saturating at
/// `u64::MAX`: the ticks come from firmware words, and a garbage end time
/// passes `job_retired`'s `end >= start`.
fn ns(ticks: u64) -> u64 {
    (ticks / 3)
        .saturating_mul(125)
        .saturating_add(ticks % 3 * 125 / 3)
}

/// The AP's counter in 24 MHz ticks.
fn ap_ticks() -> u64 {
    let (cnt, frq): (u64, u64);
    // SAFETY: only reads the counter and its frequency.
    unsafe {
        core::arch::asm!("mrs {}, cntpct_el0", out(reg) cnt);
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) frq);
    }
    let frq = frq.max(1);
    cnt / frq * 24_000_000 + cnt % frq * 24_000_000 / frq
}

/// What the statistics ring reports, in its ticks.
#[derive(Default)]
struct G15FwStats {
    /// The performance state and the timestamp of its record.
    state: Option<(u32, u64)>,
    /// Ticks in each performance state, up to its last change.
    residency: [u64; 16],
    /// The last utilization sample's timestamp.
    sample: Option<u64>,
    /// Busy ticks of the TA, 3D and CL data masters, and of any of them.
    busy: [u64; 4],
    /// Ticks the utilization samples cover.
    sampled: u64,
    /// The latest firmware timestamp seen.
    now: u64,
    /// Power-ups: changes from state 0 (off) to a running state.
    ups: u64,
}

/// The G15 performance counters, totals since probe.
#[pin_data]
pub(crate) struct G15Perf {
    /// GPU ticks of the retired jobs of each data master, and their number.
    gpu: [AtomicU64; 3],
    jobs: [AtomicU64; 3],
    /// Retired jobs with no GPU time: their timestamp record did not run.
    untimed: AtomicU64,
    /// Nanoseconds spent in G15 submissions (the ioctl, which builds the
    /// jobs), and their number.
    submit_ns: AtomicU64,
    submits: AtomicU64,
    /// Nanoseconds the scheduler spent running G15 submissions (ringing
    /// them), and their number.
    run_ns: AtomicU64,
    runs: AtomicU64,
    /// The least and the latest difference between the AP's counter and a
    /// statistics record's timestamp as the record is read, in 24 MHz ticks
    /// (`i64::MAX` before the first).
    skew: AtomicI64,
    skew_last: AtomicI64,
    /// Job completion records seen on the event ring (types 1 and 0xA).
    pub(super) completions: AtomicU64,
    /// Firmware notifications received.
    pub(crate) notifies: AtomicU64,
    /// Ring stalls (a read index still for `RING_STALL_US` with entries
    /// unconsumed) by how long the index stood still: under 2 ms, 10 ms,
    /// 100 ms and longer, and the longest, in microseconds.
    pub(super) ring_stalls: [AtomicU64; 4],
    pub(super) ring_stall_max_us: AtomicU64,
    /// Poller passes and their CPU time.
    pub(super) polls: AtomicU64,
    pub(super) poll_ns: AtomicU64,
    /// Dead queues whose channels were released to the firmware, and those
    /// freed once it consumed the release (`asahi.g15_chan_release=1`).
    pub(super) chans_released: AtomicU64,
    pub(super) chans_freed: AtomicU64,
    /// Firmware data-cache flushes done (`asahi.g15_fw_flush`).
    pub(super) fw_flushes: AtomicU64,
    /// Kill commands sent for a dead queue's jobs (`asahi.g15_kill`), and
    /// those the firmware has done (event 0xD).
    pub(super) kills_sent: AtomicU64,
    pub(super) kills_done: AtomicU64,
    /// Submissions that found a stamp table at `G15_STAMP_JOBS_WAIT` and
    /// waited, and the microseconds they waited.
    pub(super) stamp_waits: AtomicU64,
    pub(super) stamp_wait_us: AtomicU64,
    /// Jobs whose host stamp word was still behind `G15_HOST_STAMP_LATE_MS`
    /// after the firmware stamp word.
    pub(super) host_stamp_late: AtomicU64,
    /// How long after the firmware stamp word a late host stamp word came:
    /// under 10 ms, 100 ms, 1 s and later, and the longest, in microseconds.
    pub(super) host_stamp_after: [AtomicU64; 4],
    pub(super) host_stamp_after_max_us: AtomicU64,
    /// The jobs each `G15Retirer` completed.
    pub(super) completed_by: [AtomicU64; 3],
    /// The jobs the poller completed in the pass that first saw their
    /// firmware stamp: no interrupt's retire had seen them finish.
    pub(super) poll_first: AtomicU64,
    /// Submissions held back on the host, by what their first held command
    /// waits for (`G15Hold`).
    pub(super) held: [AtomicU64; 2],
    /// Render passes whose target memory was a block of its own, the
    /// queue's ring having no free instance.
    pub(super) rt_own: AtomicU64,
    /// GPU interrupts taken.
    pub(crate) irqs: AtomicU64,
    #[pin]
    fw: Mutex<G15FwStats>,
    #[pin]
    clients: Mutex<KVec<G15Client>>,
    /// The last `TIMELINE` retired jobs' times and the count ever added.
    #[pin]
    timeline: Mutex<(usize, KVec<G15Times>)>,
}

impl G15Perf {
    pub(super) fn new() -> impl PinInit<Self> {
        pin_init!(Self {
            gpu: Default::default(),
            jobs: Default::default(),
            untimed: AtomicU64::new(0),
            submit_ns: AtomicU64::new(0),
            submits: AtomicU64::new(0),
            run_ns: AtomicU64::new(0),
            runs: AtomicU64::new(0),
            skew: AtomicI64::new(i64::MAX),
            skew_last: AtomicI64::new(i64::MAX),
            completions: AtomicU64::new(0),
            notifies: AtomicU64::new(0),
            ring_stalls: [const { AtomicU64::new(0) }; 4],
            ring_stall_max_us: AtomicU64::new(0),
            polls: AtomicU64::new(0),
            poll_ns: AtomicU64::new(0),
            chans_released: AtomicU64::new(0),
            chans_freed: AtomicU64::new(0),
            fw_flushes: AtomicU64::new(0),
            kills_sent: AtomicU64::new(0),
            kills_done: AtomicU64::new(0),
            stamp_waits: AtomicU64::new(0),
            stamp_wait_us: AtomicU64::new(0),
            host_stamp_late: AtomicU64::new(0),
            host_stamp_after: [const { AtomicU64::new(0) }; 4],
            host_stamp_after_max_us: AtomicU64::new(0),
            completed_by: [const { AtomicU64::new(0) }; 3],
            poll_first: AtomicU64::new(0),
            held: [const { AtomicU64::new(0) }; 2],
            rt_own: AtomicU64::new(0),
            irqs: AtomicU64::new(0),
            fw <- new_mutex!(G15FwStats::default(), "g15_perf_fw"),
            clients <- new_mutex!(KVec::new(), "g15_perf_clients"),
            timeline <- new_mutex!((0, KVec::new()), "g15_perf_timeline"),
        })
    }

    /// A retired job's GPU start and end and its submit time.
    fn job_times(times: &fw::types::GpuArray<u8>) -> [u64; 3] {
        let p = times.raw_ptr();
        crate::mem::dc_civac(p.cast_const(), TIMES_SIZE);
        // SAFETY: three in-bounds u64 reads of the job's own times, which the
        // firmware no longer writes once the job has retired.
        unsafe {
            let q = p.cast::<u64>();
            [
                q.read_volatile(),
                q.add(1).read_volatile(),
                q.add(2).read_volatile(),
            ]
        }
    }

    /// Counts a retired job's GPU time from its times and returns it in
    /// ticks.
    fn job_retired(&self, dm: usize, t: &[u64; 3]) -> Option<u64> {
        let (start, end) = (t[0], t[1]);
        if start != 0 && end >= start {
            self.gpu[dm].fetch_add(end - start, Ordering::Relaxed);
            self.jobs[dm].fetch_add(1, Ordering::Relaxed);
            Some(end - start)
        } else {
            self.untimed.fetch_add(1, Ordering::Relaxed);
            None
        }
    }

    /// Counts the GPU time of retired work, owned by process `pid`, and adds
    /// its times to the timeline; returns its ticks per data master (TA, 3D,
    /// CL).
    pub(super) fn retired(&self, work: &G15Work, pid: u32) -> [u64; 3] {
        let mut w = G15Client {
            pid,
            last: CLIENT_SEQ.fetch_add(1, Ordering::Relaxed),
            ..Default::default()
        };
        let mut e = G15Times {
            pid,
            ..Default::default()
        };
        let mut count = |dm: usize, t: Option<u64>| {
            if let Some(t) = t {
                w.ticks[dm] += t;
                w.jobs[dm] += 1;
            }
        };
        match work {
            G15Work::Cl(j) => {
                e.cl = true;
                e.t[0] = Self::job_times(&j.times);
                count(DM_CL, self.job_retired(DM_CL, &e.t[0]));
            }
            G15Work::Rd(p) => {
                e.t = [Self::job_times(&p.ta.times), Self::job_times(&p.d3.times)];
                count(DM_TA, self.job_retired(DM_TA, &e.t[0]));
                count(DM_3D, self.job_retired(DM_3D, &e.t[1]));
            }
        }
        self.client_add(&w);
        let mut tl = self.timeline.lock();
        let (n, v) = &mut *tl;
        if v.len() < TIMELINE {
            let _ = v.push(e, GFP_KERNEL);
        } else {
            v[*n % TIMELINE] = e;
        }
        *n += 1;
        w.ticks
    }

    /// Prints the timeline (debugfs `asahi/jobs`): the last retired jobs,
    /// oldest first, one a line: the process, `rd` (a pass: its TA job, then
    /// its 3D job) or `cl`, then each job's submit, GPU start and GPU end in
    /// nanoseconds from the earliest time listed (`-` when not written).
    pub(super) fn jobs_show(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let tl = self.timeline.lock();
        let (n, v) = &*tl;
        let len = v.len();
        let first = if len < TIMELINE { 0 } else { n % TIMELINE };
        let jobs = |e: &G15Times| if e.cl { 1 } else { 2 };
        let base = v
            .iter()
            .flat_map(|e| e.t[..jobs(e)].iter().flat_map(|t| [t[2], t[0], t[1]]))
            .filter(|&t| t != 0)
            .min()
            .unwrap_or(0);
        writeln!(f, "# pid kind (submit start end) per job, ns")?;
        for i in 0..len {
            let e = &v[(first + i) % len];
            write!(f, "{} {}", e.pid, if e.cl { "cl" } else { "rd" })?;
            for t in &e.t[..jobs(e)] {
                for k in [2, 0, 1] {
                    if t[k] == 0 || t[k] < base {
                        write!(f, " -")?;
                    } else {
                        write!(f, " {}", ns(t[k] - base))?;
                    }
                }
            }
            writeln!(f)?;
        }
        Ok(())
    }

    /// Adds retired work to its process's entry. A process past `CLIENTS`
    /// takes the place of the one that retired work least recently, which
    /// joins PID 0: a new process is the smallest, so the least GPU time would
    /// push out each new one in turn.
    fn client_add(&self, w: &G15Client) {
        let mut c = self.clients.lock();
        if let Some(e) = c.iter_mut().find(|e| e.pid == w.pid) {
            e.add(w);
            return;
        }
        if c.len() >= CLIENTS {
            let least = (0..c.len())
                .filter(|&k| c[k].pid != 0)
                .min_by_key(|&k| c[k].last);
            if let Some(k) = least {
                let old = c.swap_remove(k);
                match c.iter_mut().find(|e| e.pid == 0) {
                    Some(z) => z.add(&old),
                    None => {
                        let _ = c.push(G15Client { pid: 0, ..old }, GFP_KERNEL);
                    }
                }
            }
        }
        let _ = c.push(*w, GFP_KERNEL);
    }

    /// Counts the time of one G15 submission.
    pub(super) fn submitted(&self, d: Delta) {
        self.submit_ns
            .fetch_add(d.as_nanos().max(0) as u64, Ordering::Relaxed);
        self.submits.fetch_add(1, Ordering::Relaxed);
    }

    /// Counts the time of one G15 submission's run.
    pub(super) fn ran(&self, d: Delta) {
        self.run_ns
            .fetch_add(d.as_nanos().max(0) as u64, Ordering::Relaxed);
        self.runs.fetch_add(1, Ordering::Relaxed);
    }

    /// The firmware's time now: the AP's counter less the least skew seen.
    pub(super) fn fw_now(&self) -> u64 {
        let s = self.skew.load(Ordering::Relaxed);
        ap_ticks().wrapping_sub(if s == i64::MAX { 0 } else { s as u64 })
    }

    /// Takes a statistics ring record's first eight words.
    pub(super) fn stats_record(&self, rec: &[u32; 8]) {
        let ts = u64::from(rec[1]) | (u64::from(rec[2]) << 32);
        if (rec[0] == 4 || rec[0] == 0xF) && ts != 0 {
            let d = ap_ticks().wrapping_sub(ts) as i64;
            self.skew.fetch_min(d, Ordering::Relaxed);
            self.skew_last.store(d, Ordering::Relaxed);
        }
        let mut s = self.fw.lock();
        match rec[0] {
            4 => {
                if let Some(prev) = s.sample {
                    let w = ts.saturating_sub(prev);
                    for i in 0..4 {
                        s.busy[i] += w * u64::from(rec[3 + i].min(100)) / 100;
                    }
                    s.sampled += w;
                }
                s.sample = Some(ts);
            }
            0xF => {
                if let Some((state, since)) = s.state {
                    s.residency[(state as usize).min(15)] += ts.saturating_sub(since);
                    if state == 0 && rec[3] != 0 {
                        s.ups += 1;
                    }
                }
                s.state = Some((rec[3], ts));
            }
            _ => return,
        }
        s.now = s.now.max(ts);
    }

    /// Prints the counters, one `name value` per line, with the residency
    /// of `states` performance states.
    pub(super) fn show(&self, f: &mut fmt::Formatter<'_>, states: usize) -> fmt::Result {
        for (i, dm) in ["ta", "3d", "cl"].iter().enumerate() {
            writeln!(f, "gpu_ns_{dm} {}", ns(self.gpu[i].load(Ordering::Relaxed)))?;
            writeln!(f, "jobs_{dm} {}", self.jobs[i].load(Ordering::Relaxed))?;
        }
        writeln!(f, "jobs_untimed {}", self.untimed.load(Ordering::Relaxed))?;
        writeln!(f, "submit_ns {}", self.submit_ns.load(Ordering::Relaxed))?;
        writeln!(f, "submits {}", self.submits.load(Ordering::Relaxed))?;
        writeln!(f, "run_ns {}", self.run_ns.load(Ordering::Relaxed))?;
        writeln!(f, "runs {}", self.runs.load(Ordering::Relaxed))?;
        let s = self.fw.lock();
        for (i, dm) in ["ta", "3d", "cl", "any"].iter().enumerate() {
            writeln!(f, "busy_ticks_{dm} {}", s.busy[i])?;
        }
        writeln!(f, "sampled_ticks {}", s.sampled)?;
        // The current state's time runs to now: the firmware posts no record
        // while the GPU is off, so the latest one can be long past.
        let mut res = s.residency;
        let now = if self.skew.load(Ordering::Relaxed) == i64::MAX {
            s.now
        } else {
            self.fw_now().max(s.now)
        };
        if let Some((state, since)) = s.state {
            res[(state as usize).min(15)] += now.saturating_sub(since);
            writeln!(f, "pstate {state}")?;
        }
        for (i, r) in res.iter().enumerate().take(states) {
            writeln!(f, "pstate_ticks_{i} {r}")?;
        }
        writeln!(f, "power_ups {}", s.ups)?;
        drop(s);
        // The skews in microseconds; the latest exceeds the least by how
        // late the record was read, or by a drift.
        let skew = self.skew.load(Ordering::Relaxed);
        if skew != i64::MAX {
            let last = self.skew_last.load(Ordering::Relaxed);
            writeln!(f, "fw_clock_skew_us {} {}", skew / 24, last / 24)?;
        }
        for e in self.clients.lock().iter() {
            writeln!(
                f,
                "client {} gpu_ns_ta {} gpu_ns_3d {} gpu_ns_cl {} jobs_ta {} jobs_3d {} jobs_cl {}",
                e.pid,
                ns(e.ticks[DM_TA]),
                ns(e.ticks[DM_3D]),
                ns(e.ticks[DM_CL]),
                e.jobs[DM_TA],
                e.jobs[DM_3D],
                e.jobs[DM_CL]
            )?;
        }
        Ok(())
    }
}

/// What a submission held back on the host waits for: its render queue's
/// channels and parameter buffer, or an earlier held-back submission of its
/// queue.
#[derive(Clone, Copy)]
pub(crate) enum G15Hold {
    Res,
    Behind,
}

#[versions(AGX)]
impl GpuManager::ver {
    /// Counts one submission held back on the host.
    pub(crate) fn g15_held(&self, h: G15Hold) {
        self.g15.perf.held[h as usize].fetch_add(1, Ordering::Relaxed);
    }

    /// Counts one poller pass and its time.
    pub(crate) fn g15_polled(&self, d: Delta) {
        self.g15.perf.polls.fetch_add(1, Ordering::Relaxed);
        self.g15
            .perf
            .poll_ns
            .fetch_add(d.as_nanos() as u64, Ordering::Relaxed);
    }

    /// Counts the time of one G15 submission.
    pub(crate) fn g15_submitted(&self, d: Delta) {
        self.g15.perf.submitted(d);
    }

    /// Counts the time of one G15 submission's run.
    pub(crate) fn g15_ran(&self, d: Delta) {
        self.g15.perf.ran(d);
    }

    /// Prints the G15 timeline (debugfs `asahi/jobs`).
    pub(crate) fn g15_jobs_show(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.g15.perf.jobs_show(f)
    }

    /// As `AGXArmFirmware::setPPMControllerTarget`: the PPM target in mW, then its doorbell,
    /// which the firmware clears at its next power sample (`PWR_CTL`).
    pub(crate) fn g15_ppm_target(&self, mw: u32) {
        let p = self.initdata.pwr_ctl.raw_ptr();
        // SAFETY: The power-control block (0x238 bytes, 27.2: 0x6a0), mapped for the device's life.
        unsafe {
            p.add(PWR_CTL::ver.ppm_target / 4).write_volatile(mw);
            core::sync::atomic::fence(Ordering::SeqCst);
            p.add(PWR_CTL::ver.ppm_bell / 4).write_volatile(1);
        }
    }

    /// macOS's three consistent-performance levels as p-states × 100
    /// (`AGXArmFirmware::consistentPerfStateLevelToGPUPerfState`
    /// 0xfffffe0008b988f8): the base state, the state halfway to the top
    /// (rounded down), the top. t6034: 100, 400, 800.
    pub(crate) fn g15_pstate_levels(&self) -> [u32; 3] {
        let pw = &self.dyncfg.pwr;
        let base = 100 * pw.perf_base_pstate;
        let top = 100 * (pw.perf_states.len() as u32).saturating_sub(1);
        [base, 100 * ((base + top) / 200), top]
    }

    /// As `AGXArmFirmware::enableConsistentGPUPerfState` (0xfffffe0008b98540)
    /// through `overrideControllerValue("perf", "transfer")`: the p-state ×
    /// 100 in the PB table's transfer word (+0xb0), then the u8 doorbell
    /// power-control +0x5c8; when forcing, the low-water mark +0x5c9 seeded
    /// with the state, which the firmware lowers to each state it sets. 0
    /// stops. The firmware takes the word as its utilization controller's
    /// demand at its next sample; every cap still applies after it
    /// (`armfw_g15c_272` `sub_FFFFFC0000013070`). Only 0 and macOS's levels'
    /// states are taken.
    pub(crate) fn g15_force_pstate(&self, x100: u32) -> Result {
        if x100 != 0 && !self.g15_pstate_levels().contains(&x100) {
            return Err(EINVAL);
        }
        self.initdata.pb_table.with(|raw, _| {
            raw.perf_transfer.store(x100, Ordering::Release);
            // The firmware maps the PB table non-cacheable: the line goes to
            // memory before the doorbell.
            crate::mem::dc_civac(core::ptr::from_ref(&raw.perf_transfer).cast(), 4);
        });
        let p = self.initdata.pwr_ctl.raw_ptr().cast::<u8>();
        // SAFETY: The power-control block (27.2: 0x6a0 bytes), mapped for the
        // device's life; the doorbell and the four bytes after it are inside it.
        unsafe {
            core::sync::atomic::fence(Ordering::SeqCst);
            p.add(PWR_CTL::ver.pstate_bell).write_volatile(1);
            if x100 != 0 {
                for (i, b) in (x100 / 100).to_le_bytes().iter().enumerate() {
                    p.add(PWR_CTL::ver.pstate_low + i).write_volatile(*b);
                }
            }
        }
        Ok(())
    }

    /// The forced p-state as the PB table and the power-control block hold
    /// it: the transfer word, the doorbell (the firmware clears it at its
    /// next sample) and the low-water mark, then macOS's levels' states
    /// (debugfs `asahi/g15_pstate`).
    pub(crate) fn g15_pstate_show(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let transfer = self
            .initdata
            .pb_table
            .with(|raw, _| raw.perf_transfer.load(Ordering::Relaxed));
        let p = self.initdata.pwr_ctl.raw_ptr().cast::<u8>();
        // SAFETY: The power-control block as in `g15_force_pstate`.
        let (bell, low) = unsafe {
            let mut b = [0u8; 4];
            for (i, v) in b.iter_mut().enumerate() {
                *v = p.add(PWR_CTL::ver.pstate_low + i).read_volatile();
            }
            (
                p.add(PWR_CTL::ver.pstate_bell).read_volatile(),
                u32::from_le_bytes(b),
            )
        };
        let l = self.g15_pstate_levels();
        writeln!(
            f,
            "transfer {transfer} bell {bell} low {low} levels {} {} {}",
            l[0], l[1], l[2]
        )?;
        self.g15_dvfs_show(f)
    }

    /// [tr] The firmware's last DVFS sample as it left HwDataA, which it
    /// cleans to memory each sample (`armfw_g15c_272` 0xfffffc000003e6b8):
    /// the arbitration's demand, winning cap and final target as (reason,
    /// state × 100) (`sub_FFFFFC0000015C6C`), the state, the GPU's power in
    /// mW (`sub_FFFFFC000000FDE4`); the PPM loop's target, filtered power,
    /// integral, output (f32 bits) and cap (`sub_FFFFFC0000025CF4`); the
    /// average-power loop's target and cap (`sub_FFFFFC00000261CC`); the
    /// utilization controller's demand and forced value; the PB's power
    /// interface targets (+0x88…+0x90); the energy counter (nJ).
    fn g15_dvfs_show(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let a = self
            .initdata
            .hwdata_a
            .with(|raw, _| core::ptr::from_ref(raw).cast::<u8>());
        // SAFETY: HwDataA (0x9c68 bytes), mapped for the device's life; each
        // offset is inside it and 4-aligned.
        let u = |off: usize| unsafe { a.add(off).cast::<u32>().read_volatile() };
        writeln!(
            f,
            "demand {} {} cap {} {} final {} {} state {} power_mw {}",
            u(0x3c),
            u(0x40),
            u(0x44),
            u(0x48),
            u(0x4c),
            u(0x50),
            u(0x38),
            u(0x218)
        )?;
        writeln!(
            f,
            "ppm target_mw {} filtered {:#x} integral {:#x} out {:#x} cap {}",
            u(0xacc),
            u(0xac8),
            u(0xaf4),
            u(0xaf8),
            u(0xb00)
        )?;
        let pt = self.initdata.pb_table.with(|raw, _| raw.pwr_target);
        writeln!(
            f,
            "avgpwr target_mw {} cap {} util demand {} forced {} pb_pwr_target {} {} {} energy_nj {}",
            u(0x2e38),
            u(0x2e6c),
            u(0xbd0),
            u(0xbd4),
            pt[0],
            pt[1],
            pt[2],
            self.g15_energy_nj()
        )
    }

    /// The firmware's energy counter, power-control block +0x1d8 (27.2:
    /// +0x5d0), in nJ.
    pub(crate) fn g15_energy_nj(&self) -> u64 {
        let p = self.initdata.pwr_ctl.raw_ptr();
        // SAFETY: The block as above, 8-byte aligned; the firmware stores the word whole.
        unsafe { (p.add(PWR_CTL::ver.energy / 4) as *const u64).read_volatile() }
    }

    /// Prints the G15 performance counters, then those of the submit path's
    /// workarounds: late host stamps and how late they came, stamp-table
    /// waits, which path completed the jobs, the held submissions, ring
    /// stalls and the poller's passes; the kernel heaps' sizes; the queues' UMA pools; the
    /// pooled and released channels.
    pub(crate) fn g15_perf_show(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Nothing interrupts the AP while the GPU is off, so the record of
        // its power-down can still wait in the statistics ring.
        self.g15_drain_fw_rings();
        self.g15.perf.show(f, self.dyncfg.pwr.perf_states.len())?;
        let g = &self.g15;
        writeln!(
            f,
            "host_stamps_late {}",
            g.perf.host_stamp_late.load(Ordering::Relaxed)
        )?;
        let a = |i: usize| g.perf.host_stamp_after[i].load(Ordering::Relaxed);
        let missing = g.pending.lock().iter().filter(|p| p.late).count();
        writeln!(
            f,
            "host_stamps_late_after <10ms {} <100ms {} <1s {} >=1s {} max_us {} missing {}",
            a(0),
            a(1),
            a(2),
            a(3),
            g.perf.host_stamp_after_max_us.load(Ordering::Relaxed),
            missing
        )?;
        writeln!(
            f,
            "stamp_waits {} us {}",
            g.perf.stamp_waits.load(Ordering::Relaxed),
            g.perf.stamp_wait_us.load(Ordering::Relaxed)
        )?;
        let by = |i: usize| g.perf.completed_by[i].load(Ordering::Relaxed);
        writeln!(
            f,
            "completed_by irq {} poll {} submit {} poll_first {}",
            by(0),
            by(1),
            by(2),
            g.perf.poll_first.load(Ordering::Relaxed)
        )?;
        let h = |i: usize| g.perf.held[i].load(Ordering::Relaxed);
        writeln!(f, "held res {} behind {}", h(0), h(1))?;
        writeln!(f, "rt_own {}", g.perf.rt_own.load(Ordering::Relaxed))?;
        let s = |i: usize| g.perf.ring_stalls[i].load(Ordering::Relaxed);
        writeln!(
            f,
            "ring_stalls <2ms {} <10ms {} <100ms {} >=100ms {} max_us {}",
            s(0),
            s(1),
            s(2),
            s(3),
            g.perf.ring_stall_max_us.load(Ordering::Relaxed)
        )?;
        writeln!(
            f,
            "polls {} ns {}",
            g.perf.polls.load(Ordering::Relaxed),
            g.perf.poll_ns.load(Ordering::Relaxed)
        )?;
        // The kernel heaps: their backing grows, and shrinks only with
        // `asahi.g15_heap_shrink`; the objects' bytes include the freed ones
        // held in quarantine (garbage).
        {
            let a = self.alloc.lock();
            for (name, h) in [
                ("private", &a.private),
                ("shared", &a.shared),
                ("gpu", &a.gpu),
                ("rt", &a.rt),
                ("gpu_ro", &a.gpu_ro),
                ("stamp", &a.stamp),
                ("fw_nc", &a.fw_nc),
                ("gpu_fw_nc", &a.gpu_fw_nc),
                ("job", &a.job),
                ("job_fw", &a.job_fw),
            ] {
                let (backed, objects) = h.usage();
                let (count, garbage) = h.garbage();
                let (va, dormant) = h.va();
                writeln!(
                    f,
                    "heap {name} backed {backed} objects {objects} garbage {garbage} ({count}) va {va} dormant {dormant}"
                )?;
            }
        }
        let (rd, cl, gone, pages) = self.g15_uma_held();
        writeln!(
            f,
            "uma_pools render {rd} compute {cl} gone {gone} pages {pages}"
        )?;
        writeln!(
            f,
            "channels pooled_cl {} pooled_rd {} releasing {} released {} freed {} fw_flushes {} kills {} done {}",
            g.free_chans.lock().len(),
            g.free_rd_chans.lock().len(),
            g.releasing.lock().len(),
            g.perf.chans_released.load(Ordering::Relaxed),
            g.perf.chans_freed.load(Ordering::Relaxed),
            g.perf.fw_flushes.load(Ordering::Relaxed),
            g.perf.kills_sent.load(Ordering::Relaxed),
            g.perf.kills_done.load(Ordering::Relaxed)
        )?;
        writeln!(
            f,
            "fw_words cached {} of {} uncached {}",
            g.fw_words_next.load(Ordering::Relaxed),
            G15_FW_WORDS,
            g.fw_words_attr2.load(Ordering::Relaxed)
        )
    }
}
