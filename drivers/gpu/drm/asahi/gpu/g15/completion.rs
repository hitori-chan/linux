// SPDX-License-Identifier: GPL-2.0-only

//! G15 job completion.
//!
//! A job is complete when its channel's host stamp word reaches its stamp:
//! the firmware's notifier walk writes it at the end of the job's
//! post-processing. The firmware stamp word, which the firmware's in-order
//! retire writes, says when the job's buffers may go. Both are polled: the
//! interrupt that announces a completion can come before the stamps, or not
//! at all.
//!
//! Spec: channel-table.md, cl-container.md, ring-races.md, submit-races.md.

use super::*;
use core::sync::atomic::fence;
use kernel::alloc::kvec::PushError;
use kernel::sync::MutexGuard;

/// The poller's slow tick in ms, 0 for none (`asahi.g15_poll_slow_ms`, at
/// probe; debugfs `asahi/g15_poll_slow_ms` at runtime). With one, the
/// poller ticks every jiffy only while its work is urgent
/// (`g15_poll_work`: a finished job waiting for its host word, an answer
/// owed to the firmware, a held-back submission, a reap, a restart), and
/// at this period otherwise (in place of `asahi.g15_poll_ms`), and a drain
/// brings its pass forward only for a finished job or an answer: the
/// 1 kHz tick through every GPU-busy period keeps a core out of deep idle,
/// while the interrupt completes most jobs.
pub(crate) static G15_POLL_SLOW_MS: AtomicU32 = AtomicU32::new(0);

/// A completion's doorbells for polled waiters (1, the default; debugfs
/// `asahi/g15_bell_waiters` at runtime): a walk that completes a job rings,
/// once each, the doorbell of every row and class with an unsignaled job
/// that waits on a host stamp word (`G15After::host`). The firmware tests
/// such a barrier only in its scheduler's pass, which a doorbell or a retire
/// of the waiter's class wakes, and the awaited job's host word comes in its
/// post-process: a pass that tested the barrier before it leaves the waiter
/// to the next wake (spec/agx-g15c/job-graph.md, type-4 stamp barriers). In
/// Cyberpunk 2077 the GPU sat idle 1.47 ms (p50) with a graphics-queue job
/// rung behind the compute queue's, 69 times in 4 s, 2.5 % of the time.
/// Read, the switch and the doorbells rung so far.
pub(crate) static G15_BELL_WAITERS: AtomicU32 = AtomicU32::new(1);
pub(crate) static G15_BELL_WAITERS_RUNG: AtomicU32 = AtomicU32::new(0);

/// The idle release's spell in ms, 0 for none (`asahi.g15_idle_release_ms`,
/// at probe; debugfs `asahi/g15_idle_release_ms` at runtime). With one, the
/// poller's last pass of a busy period waits out this long with nothing
/// pending and then drops the keep-awake reference `g15_start` takes, so
/// the firmware's coprocessor hibernates at the GPU's next idle, as
/// macOS's does (its RTBuddy sends no keep-awake, rda `RTBuddy_272`
/// `readyPowerNap` `0xfffffe000b79fdb8`, called only from
/// `_handleEPRollCall`). The next message takes it again first
/// (`g15_send`). The spell keeps the reference through a light load's
/// gaps between frames, where a hibernate and wake each frame costs more
/// than it saves (spec/agx-g15c/power.md, "the IOP's idle hibernate").
pub(crate) static G15_IDLE_RELEASE_MS: AtomicU32 = AtomicU32::new(0);

/// The idle releases since boot, for debugfs `asahi/g15_idle_release_ms`.
pub(crate) static G15_IDLE_RELEASES: AtomicU64 = AtomicU64::new(0);

/// How long after a pass's firmware stamp its TA's host stamp word may stay
/// behind before the pass's buffers go anyway.
const G15_TA_HOST_MS: i64 = 1000;

/// What ran a retire: the drain of a firmware event ring (the interrupt
/// thread), the poller, or a submission.
#[derive(Clone, Copy)]
pub(super) enum G15Retirer {
    Irq,
    Poll,
    Submit,
}

/// The buffers of submitted work, kept until it retires.
pub(super) enum G15Work {
    Cl(KBox<G15ClJob>),
    Rd(KBox<G15RdPass>),
}

impl G15Work {
    pub(super) fn notifier(&self) -> &Arc<G15Notifier> {
        match self {
            G15Work::Cl(j) => &j.notifier,
            G15Work::Rd(p) => &p.notifier,
        }
    }
}

/// A channel error (event 8, faults.md): the firmware killed a job (kind 1,
/// the CL kill of a channel above stage 0), a 3D job hit a memory failure
/// (kind 0) or another error (2 to 4) stalled the channel.
pub(crate) struct G15ChanErr {
    pub(crate) kind: u32,
    /// The data master: 0 TA, 1 3D, 2 CL.
    pub(crate) dm: u32,
    /// The stamp index and value of the job.
    pub(crate) index: u32,
    pub(crate) stamp: u32,
}

/// What a walk of the pending jobs left (`g15_cl_retire`).
#[derive(Clone, Copy)]
pub(super) struct G15Walked {
    /// A job is still unsignaled.
    pub(super) unfinished: bool,
    /// An unsignaled job the firmware has finished: its host word is late.
    pub(super) late: bool,
}

/// The pending list's guard (`g15_pending`), with the incoming list's when
/// its jobs could not be moved in.
pub(super) struct G15Pending<'a> {
    list: MutexGuard<'a, KVec<G15ClPending>>,
    left: Option<MutexGuard<'a, KVec<G15ClPending>>>,
}

impl G15Pending<'_> {
    pub(super) fn iter(&self) -> impl Iterator<Item = &G15ClPending> {
        Iterator::chain(self.list.iter(), self.left.iter().flat_map(|l| l.iter()))
    }

    pub(super) fn iter_mut(&mut self) -> impl Iterator<Item = &mut G15ClPending> {
        Iterator::chain(
            self.list.iter_mut(),
            self.left.iter_mut().flat_map(|l| l.iter_mut()),
        )
    }

    pub(super) fn len(&self) -> usize {
        self.list.len() + self.left.as_ref().map_or(0, |l| l.len())
    }

    pub(super) fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Takes every job: the pending list's, and the incoming ones it had
    /// no room for.
    pub(super) fn take(&mut self) -> (KVec<G15ClPending>, KVec<G15ClPending>) {
        (
            core::mem::take(&mut *self.list),
            self.left
                .as_mut()
                .map(|l| core::mem::take(&mut **l))
                .unwrap_or_default(),
        )
    }
}

/// The stamp words of the channels one retire walk has read (`g15_cl_retire`),
/// by channel, the first 16: each read is a clean and a `dsb sy`, and read for
/// each job (two channels for a pass) they would cost O(pending jobs)
/// barriers per walk, at every completion interrupt, poll and submission.
/// The words only move forward, so a read earlier in the walk says no more
/// than a later one would have, and what it misses the next walk takes: each
/// job's buffers can only go later, never sooner.
struct G15WalkWords {
    seen: [(*const G15ChanShared, u32, u32); 16],
    n: usize,
}

impl G15WalkWords {
    fn new() -> Self {
        Self {
            seen: [(core::ptr::null(), 0, 0); 16],
            n: 0,
        }
    }

    /// `c`'s host and firmware stamp words, read at its first job in the
    /// walk. The walk keeps every channel it meets alive (its jobs are in
    /// the list or in the retired ones), so the pointers name one each.
    fn words(&mut self, c: &Arc<G15Chan>) -> (u32, u32) {
        let p = Arc::as_ptr(&c.shared);
        if let Some(&(_, h, f)) = self.seen[..self.n].iter().find(|e| e.0 == p) {
            return (h, f);
        }
        // Without the channel's lock, which a submission holds through its
        // staging, and this walk holds the pending list's.
        let (h, f) = c.shared.words();
        if self.n < self.seen.len() {
            self.seen[self.n] = (p, h, f);
            self.n += 1;
        }
        (h, f)
    }
}

/// A submission staged in the command rings whose job is not tracked yet,
/// counted in `G15State::transit` from its staging, under the rings lock,
/// until `g15_track` has put its job in the pending list or failed it.
pub(super) struct G15Transit<'a>(&'a AtomicU32);

impl Drop for G15Transit<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::Release);
    }
}

/// Submitted work waiting for its stamp: a compute job, or a render pass on
/// its 3D job's channel and stamp. `done` runs once the job is complete;
/// the buffers go once the firmware has also retired it.
pub(crate) struct G15ClPending {
    pub(super) chan: Arc<G15Chan>,
    pub(super) stamp: u32,
    /// The job's number on its channel and its context, for diagnostics.
    pub(super) n: u32,
    pub(super) ctx: u32,
    /// The process that owns the job's channel, for the per-process counters.
    pub(super) pid: u32,
    /// For a render pass, its TA job's channel and stamp: a recovery can
    /// catch either job.
    pub(super) ta: Option<(Arc<G15Chan>, u32)>,
    pub(super) work: G15Work,
    /// The job's VM, bound to its context slot until the job's buffers go.
    /// Otherwise a queue torn down with the job still in the firmware would
    /// free the slot, another process's VM could take it, and the job would
    /// run in that VM.
    pub(super) _vm: mmu::VmBind,
    pub(super) done: KBox<dyn FnMut(Option<Error>) + Send>,
    pub(super) signaled: bool,
    /// The job's failure, set by a recovery that caught it.
    pub(super) error: Option<Error>,
    /// When the job was submitted.
    pub(super) since: Instant<Monotonic>,
    /// When the firmware stamp word was first seen at the job's stamp.
    pub(super) fw_at: Option<Instant<Monotonic>>,
    /// When the job's host word came.
    pub(super) host_at: Option<Instant<Monotonic>>,
    /// Whether the host stamp word was still behind `G15_HOST_STAMP_LATE_MS`
    /// after the firmware stamp word, and has not come yet.
    pub(super) late: bool,
    /// The notifier's kicks with this job's: a job with later kicks under its
    /// notifier waits for them for its host word.
    pub(super) kicks: u32,
    /// The ring row and class of its doorbell when the job waits on a host
    /// stamp word (`G15_BELL_WAITERS`).
    pub(super) bell: Option<(usize, u64)>,
}

#[versions(AGX)]
impl GpuManager::ver {
    /// Counts a submission in transit (`G15Transit`) once nothing can stop
    /// its staging. Under the rings lock, after the stop checks of
    /// `g15_ring_room`: a recovery that has seen the firmware stopped and
    /// then held that lock counts every submission staged before the stop,
    /// and no later one is staged until the resume.
    pub(super) fn g15_transit(&self) -> G15Transit<'_> {
        self.g15.transit.fetch_add(1, Ordering::Relaxed);
        G15Transit(&self.g15.transit)
    }

    /// Waits, for 100 ms at most, until every submission staged before the
    /// firmware's stop has its job in the pending list (`G15Transit`), so
    /// that the recovery's walks see it: the caught jobs fail, the aborted
    /// scenes and the TA-only buffers to zero are found. The firmware must
    /// be stopped. The submissions finish with no lock the recovery holds.
    pub(super) fn g15_transit_wait(&self) {
        // Once this has held the rings lock, no staging is half done.
        drop(self.g15.rings.lock());
        let start = Instant::<Monotonic>::now();
        while self.g15.transit.load(Ordering::Acquire) != 0 {
            if start.elapsed() >= Delta::from_millis(100) {
                dev_err!(
                    self.dev.as_ref(),
                    "G15:   {} submission(s) still not tracked after 100 ms\n",
                    self.g15.transit.load(Ordering::Relaxed)
                );
                return;
            }
            kernel::time::delay::fsleep(Delta::from_micros(10));
        }
    }

    /// Tracks a rung job until it completes; `transit` is its submission's.
    /// `epoch` is the host stop its channel was set up after
    /// (`G15State::reset_gen`), read under the channel lock: a later one did
    /// not see the job, may have set the channel's stamp words past it and
    /// skipped its ring entry, so the job fails as that stop's own jobs did,
    /// and its buffers stay with theirs until the firmware's restart is
    /// done (`G15State::orphans`). With no memory for the list, the job
    /// fails and its buffers, which the firmware may already read, are
    /// leaked rather than freed under it.
    pub(super) fn g15_track(&self, mut p: G15ClPending, epoch: u32, transit: G15Transit<'_>) {
        // The epoch is checked under the incoming list's lock, which the
        // recovery's take of the pending list takes after it moves the epoch
        // (`g15_host_reinit`): the job is either cancelled here or taken
        // there.
        let mut list = self.g15.incoming.lock();
        let e = if self.g15.reset_gen.load(Ordering::Relaxed) != epoch {
            ECANCELED
        } else if list.reserve(1, GFP_KERNEL).is_ok() {
            // Room reserved under the lock: the push cannot fail.
            let _ = list.push_within_capacity(p);
            drop(transit);
            drop(list);
            // The job may already be complete; otherwise the poller watches
            // it. With the slow tick, a job the walk found finished on the
            // GPU with its host word late gets the next jiffy, as after a
            // drain. A walk in progress elsewhere walks again for this one,
            // and kicks as it needs.
            let soon = self
                .g15_cl_retire(G15Retirer::Submit)
                .is_some_and(|w| G15_POLL_SLOW_MS.load(Ordering::Relaxed) != 0 && w.late);
            self.g15_ring_owed();
            self.g15_kick(soon);
            return;
        } else {
            ENOMEM
        };
        drop(list);
        dev_err!(
            self.dev.as_ref(),
            "G15: job {} (stamp index {}) not tracked: {e:?}\n",
            p.n,
            p.chan.lock().stamp_index
        );
        p.signaled = true;
        (p.done)(Some(e));
        if e == ENOMEM {
            core::mem::forget(p);
        } else {
            self.g15_orphan(p);
        }
        drop(transit);
    }

    /// Keeps a job a host stop failed until the firmware's restart is done,
    /// as that stop's own jobs (`G15State::orphans`): the hung job may write
    /// to its buffers until then. Once the restart is done, it goes at once.
    fn g15_orphan(&self, p: G15ClPending) {
        let mut orphans = self.g15.orphans.lock();
        // `g15_check_restart` ends the restart under this lock.
        if !self.g15.restarting.load(Ordering::Acquire) {
            drop(orphans);
            drop(p);
        } else if orphans.reserve(1, GFP_KERNEL).is_ok() {
            let _ = orphans.push_within_capacity(p);
        } else {
            core::mem::forget(p);
        }
    }

    /// Starts the poller if it is idle; `soon` also brings a queued pass
    /// forward to the next jiffy, for work that should not wait for the
    /// slow tick (`asahi.g15_poll_ms`). A poller parked for the idle
    /// release's spell (up to `G15_IDLE_RELEASE_MS` away) is always brought
    /// forward: otherwise the work that came waited out the spell unpolled,
    /// and with no compute job's kick to bring it forward (render passes
    /// alone, each completion by its interrupt) the held-back buffers went
    /// uncollected (27 passes in 7 s of `BENCH_CLOCK=wall fill hold` R = 32:
    /// the rt heap grew from 7 to 422 MB, 4311 freed buffers held, each
    /// submission 640 us against 118 with the passes).
    pub(super) fn g15_kick(&self, soon: bool) {
        let soon = soon || self.g15.poll_parked.swap(false, Ordering::Relaxed);
        if let Some(kick) = self.g15.kick.lock().as_ref() {
            kick(soon);
        }
    }

    /// Holds back the rest of a submission: the poller calls `f`, which
    /// submits what it can, until it returns true.
    pub(crate) fn g15_defer(&self, f: KBox<dyn FnMut() -> bool + Send>) -> Result {
        {
            let mut list = self.g15.deferred.lock();
            // With room for the ones the poller has out: they come back
            // without an allocation, whose failure would lose one and leave
            // its queue stuck, every later fence of it with it.
            let out = self.g15.deferred_out.load(Ordering::Relaxed);
            list.reserve(out + 1, GFP_KERNEL)?;
            list.push_within_capacity(f).map_err(|_| ENOMEM)?;
        }
        self.g15_kick(true);
        Ok(())
    }

    /// Advances the held-back submissions, outside the list's lock: they
    /// submit, and a submission may hold back more.
    pub(super) fn g15_run_deferred(&self) {
        let mut todo = {
            let mut list = self.g15.deferred.lock();
            self.g15.deferred_out.store(list.len(), Ordering::Relaxed);
            core::mem::take(&mut *list)
        };
        let mut i = 0;
        while i < todo.len() {
            if (todo[i])() {
                drop(todo.swap_remove(i));
            } else {
                i += 1;
            }
        }
        // Back in the room `g15_defer` left for them, or the list itself.
        let mut list = self.g15.deferred.lock();
        self.g15.deferred_out.store(0, Ordering::Relaxed);
        if list.is_empty() {
            core::mem::swap(&mut *list, &mut todo);
        } else {
            for f in todo.drain_all() {
                if let Err(PushError(f)) = list.push_within_capacity(f) {
                    if list.push(f, GFP_KERNEL).is_err() {
                        dev_err!(self.dev.as_ref(), "G15: a held-back submission was lost\n");
                    }
                }
            }
        }
    }

    /// Whether either stamp word has reached `stamp`.
    pub(super) fn g15_cl_done(&self, ch: &G15ClChannel, stamp: u32) -> bool {
        let (host, fwst) = ch.words();
        reached(host, stamp) || reached(fwst, stamp)
    }

    /// Whether the host stamp word has reached `stamp`.
    pub(super) fn g15_cl_host_done(&self, ch: &G15ClChannel, stamp: u32) -> bool {
        reached(ch.words().0, stamp)
    }

    /// Releases the oldest held-back job buffers once enough newer ones
    /// wait.
    pub(super) fn g15_collect_garbage(&self) {
        self.g15_collect_flushed();
        let mut guard = self.alloc.lock();
        let guard = &mut *guard;
        let all = (G15_QUARANTINE_BYTES_HIGH, G15_QUARANTINE_BYTES_KEEP);
        for (a, (high, keep)) in [
            (&mut guard.shared, all),
            (&mut guard.gpu, all),
            (&mut guard.rt, all),
            (&mut guard.fw_nc, G15_QUARANTINE_FW_NC_BYTES),
            (&mut guard.gpu_fw_nc, G15_QUARANTINE_GPU_FW_NC_BYTES),
        ] {
            let (n, bytes) = a.garbage();
            let mut count = if n > G15_QUARANTINE_HIGH {
                n - G15_QUARANTINE_KEEP
            } else {
                0
            };
            if bytes > high {
                count = count.max(a.garbage_over(keep));
            }
            if count > 0 {
                a.collect_garbage(count);
            }
        }
    }

    /// With `asahi.g15_fw_flush` = N, once a firmware-cached heap (`shared`,
    /// `gpu`, `rt`) holds 2N freed buffers, flushes the firmware's data
    /// cache and releases each heap's buffers freed before the flush but
    /// the N newest: the firmware then holds no line of them to write back
    /// or read stale. Only this poller collects these heaps, so the buffers
    /// counted before the flush are still the oldest after it. With
    /// `asahi.g15_heap_shrink` = M, each heap then gives back its blocks
    /// emptied before the flush once they total M MiB.
    fn g15_collect_flushed(&self) {
        let keep = crate::module_parameters::g15_fw_flush.value() as usize;
        if keep == 0 {
            return;
        }
        let shrink = crate::module_parameters::g15_heap_shrink.value() as usize * 1024 * 1024;
        let (counts, epochs) = {
            let mut a = self.alloc.lock();
            let counts = [a.shared.garbage().0, a.gpu.garbage().0, a.rt.garbage().0];
            if counts.iter().all(|&n| n < 2 * keep) {
                return;
            }
            let a = &mut *a;
            let epochs = if shrink > 0 {
                [a.shared.mark_flush(), a.gpu.mark_flush(), a.rt.mark_flush()]
            } else {
                [0; 3]
            };
            (counts, epochs)
        };
        // A full control ring or a stopped firmware (EBUSY) is tried again
        // at the next pass.
        match self.g15_fw_flush() {
            Ok(()) => {}
            Err(EBUSY) => return,
            Err(e) => {
                dev_warn!(
                    self.dev.as_ref(),
                    "G15: a firmware cache flush failed ({e:?})\n"
                );
                return;
            }
        }
        let mut guard = self.alloc.lock();
        let guard = &mut *guard;
        for ((a, n), e) in [&mut guard.shared, &mut guard.gpu, &mut guard.rt]
            .into_iter()
            .zip(counts)
            .zip(epochs)
        {
            if n > keep {
                a.collect_garbage(n - keep);
            }
            if shrink > 0 {
                a.shrink(e, shrink);
            }
        }
    }

    /// Counts how long after its firmware stamp a late host stamp word came.
    fn g15_host_after(&self, p: &mut G15ClPending) {
        if !p.late {
            return;
        }
        p.late = false;
        let us = p.fw_at.map_or(0, |t| t.elapsed().as_micros_ceil()) as u64;
        let b = [10_000, 100_000, 1_000_000]
            .iter()
            .take_while(|&&l| us >= l)
            .count();
        self.g15.perf.host_stamp_after[b].fetch_add(1, Ordering::Relaxed);
        self.g15
            .perf
            .host_stamp_after_max_us
            .fetch_max(us, Ordering::Relaxed);
    }

    /// Completes `p`, whose host stamp word has reached its stamp: its
    /// channel's completed stamp, then its `done` (the job's fence).
    /// `fresh`: this walk is the first to see the job retired.
    fn g15_signal(&self, p: &mut G15ClPending, by: G15Retirer, fresh: bool) {
        mod_dev_dbg!(
            self.dev,
            "G15: job {} (stamp {:#x}) complete\n",
            p.n,
            p.stamp
        );
        p.signaled = true;
        self.g15.perf.completed_by[by as usize].fetch_add(1, Ordering::Relaxed);
        if fresh && matches!(by, G15Retirer::Poll) {
            self.g15.perf.poll_first.fetch_add(1, Ordering::Relaxed);
        }
        p.chan.shared.complete(p.stamp);
        (p.done)(p.error.take());
    }

    /// Locks the pending list, with the jobs tracked since it was last taken
    /// moved in (`G15State::incoming`). If the list cannot grow, the guard
    /// holds the incoming list too, so no reader misses a job.
    pub(super) fn g15_pending(&self) -> G15Pending<'_> {
        let mut list = self.g15.pending.lock();
        let mut incoming = self.g15.incoming.lock();
        let left = (!Self::g15_merge(&mut list, &mut incoming)).then_some(incoming);
        G15Pending { list, left }
    }

    /// Moves the incoming jobs onto the pending list; false when the list
    /// cannot grow, the jobs left where they are.
    fn g15_merge(pending: &mut KVec<G15ClPending>, incoming: &mut KVec<G15ClPending>) -> bool {
        if pending.is_empty() {
            core::mem::swap(pending, incoming);
        } else if !incoming.is_empty() {
            if pending.reserve(incoming.len(), GFP_KERNEL).is_err() {
                return false;
            }
            for p in incoming.drain_all() {
                let _ = pending.push_within_capacity(p);
            }
        }
        true
    }

    /// Rings the doorbells the walks owe polled waiters (`G15_BELL_WAITERS`),
    /// each once: from the GPU's interrupt thread, the poller and a
    /// submission, with no lock held that a doorbell's send takes. A stopped
    /// firmware takes none: they stay owed, and its restart rings every row
    /// and class.
    pub(super) fn g15_ring_owed(&self) {
        if self.g15_fw_stopped() {
            return;
        }
        let mut owed = self.g15.bells_owed.swap(0, Ordering::Relaxed);
        while owed != 0 {
            let bit = owed.trailing_zeros() as usize;
            owed &= owed - 1;
            self.g15_bell(bit / 4, (bit % 4) as u64);
            G15_BELL_WAITERS_RUNG.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// The RTKit worker's `g15_ring_owed`, after its drain: it cannot wait
    /// for the RTKit lock, whose holder can wait for a reply this worker
    /// brings (`hold_awake`), nor take the keep-awake reference again. So
    /// it rings only with the lock free and the coprocessor held awake; a
    /// doorbell it cannot ring stays owed, to the interrupt thread, the
    /// poller or the next submission. Most completions reach the host
    /// through this worker first, and the poller's next pass is a jiffy
    /// away, as long as the idles the doorbells end.
    pub(crate) fn g15_ring_owed_nowait(&self) {
        if self.g15_fw_stopped() {
            return;
        }
        let mut owed = self.g15.bells_owed.swap(0, Ordering::Relaxed);
        let mut left = 0u64;
        while owed != 0 {
            let bit = owed.trailing_zeros() as usize;
            owed &= owed - 1;
            if self.g15_bell_nowait(bit / 4, (bit % 4) as u64) {
                G15_BELL_WAITERS_RUNG.fetch_add(1, Ordering::Relaxed);
            } else {
                left |= 1 << bit;
            }
        }
        if left != 0 {
            self.g15.bells_owed.fetch_or(left, Ordering::Relaxed);
        }
    }

    /// Walks the pending jobs (`g15_cl_walk`), or, with a walk in progress,
    /// has that walker walk again once it is done: no caller waits for
    /// another's walk, and the requests during one make one more. Returns
    /// the last walk's summary, None when the walk went to the other walker.
    pub(super) fn g15_cl_retire(&self, by: G15Retirer) -> Option<G15Walked> {
        // The request, then the try; the walker's unlock, then its check:
        // with a full barrier between each pair, this try sees the unlock or
        // that check sees this request (store buffering), so none is lost.
        self.g15.retire_wanted.store(true, Ordering::SeqCst);
        fence(Ordering::SeqCst);
        let mut last = None;
        while let Some(pending) = self.g15.pending.try_lock() {
            // Read and cleared before the walk: a request from here on makes
            // another, and the jobs pushed before one already read are seen
            // (the swap acquires its store).
            self.g15.retire_wanted.swap(false, Ordering::SeqCst);
            last = Some(self.g15_cl_walk(by, pending));
            fence(Ordering::SeqCst);
            if !self.g15.retire_wanted.load(Ordering::SeqCst) {
                break;
            }
        }
        last
    }

    /// Runs `done` for every submitted job that completed, and frees the
    /// buffers of those the firmware has retired and unlinked. `pending` is
    /// the list's lock, which goes before the buffers do.
    fn g15_cl_walk(
        &self,
        by: G15Retirer,
        mut pending: MutexGuard<'_, KVec<G15ClPending>>,
    ) -> G15Walked {
        let mut retired = KVec::new();
        let mut words = G15WalkWords::new();
        let mut signaled = false;
        // A job left in the incoming list waits for the next walk, which
        // its submitter asked for (`g15_track`).
        Self::g15_merge(&mut pending, &mut self.g15.incoming.lock());
        // Every completed job's fence first, then the bookkeeping: a retired
        // job's accounting and its place in the retired list cost about 2 µs
        // each, and the fence of a command buffer of eight passes came 16 µs
        // after the drain began, behind eight of them (pass272's ftrace,
        // 27.2). The host word says the job is complete, and also retired
        // (`gone` below).
        for p in pending.iter_mut() {
            if p.signaled || !reached(words.words(&p.chan).0, p.stamp) {
                continue;
            }
            let fresh = p.fw_at.is_none();
            if fresh {
                p.fw_at = Some(Instant::<Monotonic>::now());
            }
            self.g15_host_after(p);
            self.g15_signal(p, by, fresh);
            signaled = true;
        }
        let mut i = 0;
        while i < pending.len() {
            // `gone`: the firmware has retired the job, and only then may its
            // buffers go. The retire can come after the completion event. The
            // firmware word says so first, when it reaches memory; the host
            // word, which the post-process writes after the retire, says so
            // too, and for a firmware-cached firmware word it is what comes
            // (`G15ClChannel::fw_word`).
            let (host, gone) = {
                let p = &pending[i];
                let (h, f) = words.words(&p.chan);
                let host = reached(h, p.stamp);
                (host, host || reached(f, p.stamp))
            };
            // The walk takes a node's entries by context slot, lowest first,
            // and reads each one just before it stores its host word. A
            // pass's TA and 3D entries are stored one after the other, so
            // the TA's host word can come after the 3D's, and the TA job's
            // state must outlive it. A walk takes microseconds: a host word
            // still missing G15_TA_HOST_MS after the 3D's is not coming, and
            // the pass goes.
            let ta_done = pending[i]
                .ta
                .as_ref()
                .is_none_or(|(tc, st)| reached(words.words(tc).0, *st));
            let p = &mut pending[i];
            // A job completes on the host stamp word, as on macOS
            // (`IOGPUEventMachine::testEvent`). The firmware stamp can come
            // first, before the job's stores have all landed (a vertex
            // stage's transform feedback writes arrived up to 2 ms after it
            // under load). The walk writes the host word in key order, so the
            // notifier keys grow (`ntf_keys`); a host word still behind
            // G15_HOST_STAMP_LATE_MS later is counted (submit-races.md).
            let fresh = gone && p.fw_at.is_none();
            if fresh {
                p.fw_at = Some(Instant::<Monotonic>::now());
            }
            if !host
                && !p.late
                && p.work.notifier().kicks() == p.kicks
                && p.fw_at
                    .is_some_and(|t| t.elapsed() >= Delta::from_millis(G15_HOST_STAMP_LATE_MS))
            {
                self.g15
                    .perf
                    .host_stamp_late
                    .fetch_add(1, Ordering::Relaxed);
                p.late = true;
            }
            if host {
                self.g15_host_after(p);
            }
            if host && !p.signaled {
                self.g15_signal(p, by, fresh);
                signaled = true;
            }
            if p.signaled && p.host_at.is_none() {
                p.host_at = Some(Instant::<Monotonic>::now());
            }
            let ta_host = ta_done
                || p.host_at
                    .is_some_and(|t| t.elapsed() >= Delta::from_millis(G15_TA_HOST_MS));
            // The walk follows a listed notifier to the job's stamp entries.
            // It unlinks the node before it stores the node's host words, and
            // the node is firmware-cached, so its +0x94 says nothing here: the
            // last of a job's host words is the sign it is unlinked.
            if p.signaled && gone && ta_host {
                if !ta_done {
                    dev_warn!(
                        self.dev.as_ref(),
                        "G15: job {} retired without its TA's host stamp\n",
                        p.n
                    );
                }
                self.g15_host_after(p);
                let ticks = self.g15.perf.retired(&p.work, p.pid);
                if let Some(t) = p._vm.gpu_time() {
                    t.add(&ticks);
                }
                // A mutex: the reserve may sleep, and the job is freed
                // outside the lock.
                if retired.reserve(1, GFP_KERNEL).is_err() {
                    break;
                }
                let _ = retired.push_within_capacity(pending.swap_remove(i));
            } else {
                i += 1;
            }
        }
        let walked = G15Walked {
            unfinished: pending.iter().any(|p| !p.signaled),
            late: pending.iter().any(|p| !p.signaled && p.fw_at.is_some()),
        };
        // A completed job's host word may be what a waiter's barrier tests:
        // its doorbell, once the drain lock is dropped (`g15_ring_owed`).
        if signaled && G15_BELL_WAITERS.load(Ordering::Relaxed) != 0 {
            let owed = pending
                .iter()
                .filter(|p| !p.signaled)
                .filter_map(|p| p.bell)
                .fold(0u64, |m, (row, class)| m | 1 << (row * 4 + class as usize));
            if owed != 0 {
                self.g15.bells_owed.fetch_or(owed, Ordering::Relaxed);
            }
        }
        core::mem::drop(pending);
        // The retired jobs' buffers are freed here, outside the lock.
        core::mem::drop(retired);
        walked
    }

    /// Answers the channel errors (event 8) as the kext's
    /// `drainFirmwareEventRing` does: fails the job the error names and sends
    /// device control 8 (`{8, data master, the channel state's firmware VA,
    /// stamp}` at +0x00, +0x04, +0x08 and +0x10), which lowers the stall
    /// count the error raised and wakes the data master's scheduler. Runs in
    /// the poller.
    pub(super) fn g15_chan_errs_pending(&self) {
        let errs = core::mem::take(&mut *self.g15.chan_errs.lock());
        for e in errs.iter() {
            let err = match e.kind {
                0 => ENOMEM,
                1 => ETIMEDOUT,
                _ => EIO,
            };
            let mut state_va = None;
            for p in self.g15_pending().iter_mut() {
                // One channel lock at a time: a submission takes the TA's
                // before the 3D's.
                let d3 = {
                    let ch = p.chan.lock();
                    (ch.stamp_index == e.index && p.stamp == e.stamp)
                        .then(|| ch.state.gpu_va().get())
                };
                let va = d3.or_else(|| {
                    p.ta.as_ref().and_then(|(tc, st)| {
                        let tc = tc.lock();
                        (tc.stamp_index == e.index && *st == e.stamp)
                            .then(|| tc.state.gpu_va().get())
                    })
                });
                if va.is_some() {
                    p.error.get_or_insert(err);
                    state_va = va;
                    break;
                }
            }
            let Some(va) = state_va else {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: channel error at stamp index {} stamp {:#x}: no such job\n",
                    e.index,
                    e.stamp
                );
                continue;
            };
            let mut msg = [0u32; CTL::ver.words];
            msg[0] = CTL::ver.chan_err_answer;
            msg[1] = e.dm;
            msg[2] = va as u32;
            msg[3] = (va >> 32) as u32;
            msg[4] = e.stamp;
            if let Err(err) = self.g15_ctl_send(&msg) {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: channel error answer not sent ({err:?})\n"
                );
            }
        }
    }

    /// One pass of the completion poller: retire what completed, advance the
    /// held-back submissions, and ring again what the firmware has not
    /// picked up. Returns the jiffies to the next pass while work is
    /// pending: one while a finished job waits for its host word or the host
    /// owes the firmware an answer, else `asahi.g15_poll_ms`, or the slow
    /// tick (`G15_POLL_SLOW_MS`) when set.
    pub(crate) fn g15_poll_work(&self) -> Option<kernel::time::Jiffies> {
        if self.is_crashed() {
            // A crashed firmware runs nothing more: fail every pending job
            // once (its buffers stay, since what the GPU last read is
            // unknown), let the held-back submissions fail, and ring
            // nothing. Otherwise the fences never signal and every queue
            // teardown waits out its timeout.
            for p in self.g15_pending().iter_mut() {
                if !p.signaled {
                    p.signaled = true;
                    (p.done)(Some(ENODEV));
                }
            }
            self.g15_run_deferred();
            return None;
        }
        self.g15_cl_retire(G15Retirer::Poll);
        self.g15_ring_owed();
        // Only this check ends a host stop's restart, and a held-back
        // submission that meets a stopped firmware waits in this worker for
        // the resume: check first, and hold the submissions back while the
        // firmware is stopped.
        self.g15_check_restart();
        if !self.g15_fw_stopped() {
            // First: a held-back submission can wait for ring room behind a
            // TA that waits for pages or a stalled channel.
            self.g15_chan_errs_pending();
            self.g15_pb_grow_pending();
            self.g15_run_deferred();
        }
        self.g15_collect_garbage();
        self.g15_reclaim_dead();
        let reaping = self.g15_uma_reap();
        // Before `stopped`: the check can stop the firmware.
        self.g15_check_progress();
        // A stopped firmware takes no doorbell, and a mailbox full of them
        // crashes it (`MBI queue overflow: gfx_ints`): ring nothing until the
        // resume.
        let stopped = self.g15_fw_stopped();
        // A ring with entries whose read index has not moved for
        // RING_STALL_US is a stall, counted when it ends by how long the index
        // stood still. The firmware clears its event word before each
        // consumer pass (agx_background), so a doorbell during a pass brings
        // another: no ring needs a second doorbell (ring-races.md).
        const RING_STALL_US: i64 = 1000;
        {
            let mut stall = self.g15.ring_stall.lock();
            for (k, (since, read, stuck)) in stall.iter_mut().enumerate() {
                let r = match self.g15_ring_unconsumed(k) {
                    Some(r) if !stopped => Some(r),
                    Some(_) => None,
                    None => {
                        // Consumed: a stall ends.
                        if let Some(t) = stuck.take() {
                            self.g15_ring_stalled(t);
                        }
                        None
                    }
                };
                let Some(r) = r else {
                    *since = None;
                    *stuck = None;
                    continue;
                };
                if r != *read {
                    if let Some(t) = stuck.take() {
                        self.g15_ring_stalled(t);
                    }
                    *read = r;
                    *since = None;
                }
                let t = *since.get_or_insert_with(Instant::<Monotonic>::now);
                if t.elapsed() >= Delta::from_micros(RING_STALL_US) {
                    stuck.get_or_insert(t);
                }
            }
        }
        // A job the firmware has finished whose host word has not come.
        let (pending, trailing) = {
            let pending = self.g15_pending();
            let trailing = pending.iter().any(|p| !p.signaled && p.fw_at.is_some());
            (!pending.is_empty(), trailing)
        };
        // What the firmware or the host still owes: a held-back submission,
        // an answer, a restart.
        let owed = trailing
            || !self.g15.deferred.lock().is_empty()
            || !self.g15.pb_grow_reqs.lock().is_empty()
            || !self.g15.chan_errs.lock().is_empty()
            || self.g15.restarting.load(Ordering::Relaxed);
        let urgent = owed || reaping;
        let busy = owed || pending;
        if busy {
            // Work again: an idle release's spell starts over.
            self.g15.poll.lock().idle_since = None;
        }
        self.g15.poll_parked.store(false, Ordering::Relaxed);
        if urgent {
            // A gone queue's pool alone (`reaping`, G15_DEAD_MS after its
            // queue went) is no work for the firmware: the post-process of
            // the pool's last job retired the pool before the job's host
            // word, so before the job left `pending`. The spell runs on
            // through it; otherwise the release came only G15_DEAD_MS after
            // a process's exit, and never between processes run closer.
            if !busy {
                let _ = self.g15_idle_release();
            }
            Some(1)
        } else if pending {
            let ms = match G15_POLL_SLOW_MS.load(Ordering::Relaxed) {
                0 => crate::module_parameters::g15_poll_ms.value().max(1),
                slow => slow,
            };
            Some(kernel::time::msecs_to_jiffies(ms))
        } else {
            let next = self.g15_idle_release();
            self.g15
                .poll_parked
                .store(next.is_some(), Ordering::Relaxed);
            next
        }
    }

    /// Counts a ring stall that ended, by how long since `t` its read index
    /// stood still.
    fn g15_ring_stalled(&self, t: Instant<Monotonic>) {
        let us = t.elapsed().as_micros_ceil() as u64;
        let b = [2_000, 10_000, 100_000]
            .iter()
            .take_while(|&&l| us >= l)
            .count();
        self.g15.perf.ring_stalls[b].fetch_add(1, Ordering::Relaxed);
        self.g15
            .perf
            .ring_stall_max_us
            .fetch_max(us, Ordering::Relaxed);
    }

    /// Asks the poller for a host stop, for a job the DRM scheduler timed
    /// out: it fails every job in flight, the hung one included.
    pub(crate) fn g15_ask_stop(&self) {
        self.g15.stop_asked.store(true, Ordering::Relaxed);
        self.g15_kick(true);
    }

    /// The host's progress check (the kext's progress timer): a job left
    /// unfinished while the firmware's progress word (event page `+0x45C0`,
    /// `AGXArmFirmware::checkGPUProgress`) stays put for `G15_PROGRESS_MS` is
    /// a hang the firmware did not catch, and so is a destroyed queue's job
    /// left unfinished for `G15_DEAD_MS` (the firmware raises the word for
    /// every CL slot whose counters move, so a shader that spins forever
    /// moves it) and a job the DRM scheduler timed out. The host then stops
    /// the firmware (`stopFirmwareForRecoveryInspection`: message 0x85 with
    /// the stop count), at most once per `G15_PROGRESS_MS`, and waits for
    /// the stop, which posts no record: the stop count passes the one sent
    /// and the stopped flag is set. `g15_recovery` then sets things up again
    /// before it resumes.
    fn g15_check_progress(&self) {
        // The oldest unfinished job's age: the GPU has had work that long.
        let oldest = self
            .g15
            .pending
            .lock()
            .iter()
            .filter(|p| !p.signaled)
            .map(|p| p.since.elapsed())
            .max();
        let unfinished = oldest.is_some();
        let e = self.initdata.event_page.raw_ptr().cast::<u8>();
        let ev = &EVP::ver;
        crate::mem::dc_civac(e.wrapping_add(ev.stops).cast_const(), ev.poll_len);
        // SAFETY: in-bounds u64 and u32 reads of the event page.
        let (count, progress) = unsafe {
            (
                (e.add(ev.stops) as *const u64).read_volatile(),
                (e.add(ev.progress) as *const u32).read_volatile(),
            )
        };
        // A stop with no record that the host did not ask for (with the
        // recovery block's host-requested word left set, every stuck-job
        // event stops the firmware so) waits for a resume no record will
        // bring: take it as a host stop.
        const G15_SILENT_STOP_MS: i64 = 500;
        let mut poll = self.g15.poll.lock();
        if self.g15_fw_stop_flag() && !self.g15.restarting.load(Ordering::Acquire) {
            let silent = poll
                .stop_seen
                .get_or_insert_with(Instant::<Monotonic>::now)
                .elapsed()
                >= Delta::from_millis(G15_SILENT_STOP_MS);
            if silent {
                poll.stop_seen = None;
                drop(poll);
                // As a stop the drain finds, and only if no recovery took it
                // meanwhile.
                let _guard = self.g15.drain_lock.lock();
                crate::mem::dc_civac(e.wrapping_add(ev.stops).cast_const(), 0x14);
                // SAFETY: an in-bounds u64 read of the event page.
                let now = unsafe { (e.add(ev.stops) as *const u64).read_volatile() };
                if now == count && self.g15_fw_stop_flag() {
                    dev_err!(
                        self.dev.as_ref(),
                        "G15: the firmware stopped with no record (stop count {count}): taken as a host stop\n"
                    );
                    self.g15_recovery(count.wrapping_sub(1), 0);
                }
            }
            return;
        }
        poll.stop_seen = None;
        // The word stays put while the GPU is idle, and the poller, which
        // stops then, last saw it before: the stall counts from the later of
        // its last move and the oldest unfinished job's submission.
        if poll.progress.0 != progress || !unfinished {
            poll.progress = (progress, Instant::<Monotonic>::now());
        }
        let stalled = oldest.is_some_and(|a| {
            a.min(poll.progress.1.elapsed()) >= Delta::from_millis(G15_PROGRESS_MS)
        });
        let dead = self
            .g15
            .dead_chans
            .lock()
            .iter()
            .any(|(_, t)| t.elapsed() >= Delta::from_millis(G15_DEAD_MS));
        // A request a recovery or another host stop overtakes is dropped:
        // either failed the job too.
        let asked = self.g15.stop_asked.swap(false, Ordering::Relaxed) && unfinished;
        if !(stalled || dead || asked) || self.g15_fw_stopped() {
            return;
        }
        if poll
            .host_stop
            .is_some_and(|t| t.elapsed() < Delta::from_millis(G15_PROGRESS_MS))
        {
            return;
        }
        poll.host_stop = Some(Instant::<Monotonic>::now());
        drop(poll);
        if stalled {
            dev_err!(
                self.dev.as_ref(),
                "G15: no GPU progress for {G15_PROGRESS_MS} ms with a job unfinished: host stop (stop count {count})\n"
            );
        } else if dead {
            dev_err!(
                self.dev.as_ref(),
                "G15: a destroyed queue's job unfinished for {G15_DEAD_MS} ms: host stop (stop count {count})\n"
            );
        } else {
            dev_err!(
                self.dev.as_ref(),
                "G15: a job timed out on the DRM scheduler: host stop (stop count {count})\n"
            );
        }
        // A stop of the firmware's own (a fault's, or its own timeout's) can
        // come after the message went and before the firmware acts on it:
        // the count sent is then stale and the firmware ignores the message
        // (recovery.md). Whichever recovery takes that stop first resumes it,
        // this one or the interrupt thread's on its record; the other must
        // find it resumed and leave the running firmware alone.
        let resumes = *self.g15.resumes.lock();
        if self
            .g15_send(EP_DOORBELL, HOST_STOP::ver | (count & ((1 << 44) - 1)))
            .is_err()
        {
            return;
        }
        // The offsets by `EVP::ver`, not `ev`: the closure then captures
        // what it did before the tables.
        let stop = || {
            crate::mem::dc_civac(e.wrapping_add(EVP::ver.stops).cast_const(), 0x14);
            // SAFETY: in-bounds u64 and u32 reads of the event page.
            let (n, stopped) = unsafe {
                (
                    (e.add(EVP::ver.stops) as *const u64).read_volatile(),
                    (e.add(EVP::ver.stopped) as *const u32).read_volatile(),
                )
            };
            n > count && stopped != 0
        };
        for _ in 0..1000 {
            if stop() {
                // As a stop the drain finds: one recovery at a time, and only
                // if no other recovery ran since the message, as the silent
                // stop's check above.
                let _guard = self.g15.drain_lock.lock();
                if *self.g15.resumes.lock() == resumes && stop() {
                    self.g15_recovery(count, 0);
                }
                return;
            }
            if *self.g15.resumes.lock() != resumes {
                // Another recovery took a stop meanwhile.
                return;
            }
            kernel::time::delay::fsleep(Delta::from_millis(1));
        }
        dev_err!(
            self.dev.as_ref(),
            "G15: the firmware did not stop for the host\n"
        );
    }
}
