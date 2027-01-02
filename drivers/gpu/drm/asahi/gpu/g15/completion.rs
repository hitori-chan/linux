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
//! Spec: channel-table.md, channel.md, completion.md.

use super::*;
use core::sync::atomic::fence;
use kernel::alloc::kvec::PushError;
use kernel::sync::MutexGuard;

/// The poller's slow tick in ms, 0 for none (`asahi.g15_poll_slow_ms`, at
/// probe; debugfs `asahi/g15_poll_slow_ms` at runtime). With one, the
/// poller ticks every jiffy only while its work is urgent
/// (`g15_poll_work`: a finished job waiting for its host word, an answer
/// owed to the firmware, a held-back submission, a restart), and
/// at this period otherwise (in place of `asahi.g15_poll_ms`), and a drain
/// brings its pass forward only for a finished job or an answer: the
/// 1 kHz tick through every GPU-busy period keeps a core out of deep idle,
/// while the interrupt completes most jobs.
pub(crate) static G15_POLL_SLOW_MS: AtomicU32 = AtomicU32::new(0);

/// The idle release's spell in ms, 0 for none (`asahi.g15_idle_release_ms`,
/// at probe; debugfs `asahi/g15_idle_release_ms` at runtime). With one, the
/// poller's last pass of a busy period waits out this long with nothing
/// pending and then drops the keep-awake reference `g15_start` takes, so
/// the firmware's coprocessor hibernates at the GPU's next idle, as
/// macOS's does (its RTBuddy sends no keep-awake, rda `RTBuddy_273`
/// `readyPowerNap` `0xfffffe000b7e43a8`, called only from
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

    /// Whether the firmware is known to kill an honest job of this kind: a ray
    /// query beside another compute job, whose context store has not landed
    /// after 40 of its ticks (cl-kill.md, the trigger; Cyberpunk 2077).
    /// `G15_CL_ORDER` keeps the two apart in one VM only.
    pub(super) fn excused(&self) -> bool {
        matches!(self, G15Work::Cl(j) if j.rq)
    }

    /// Cleans the jobs' times out of this CPU's cache with no barrier: once a
    /// `sync()` has completed it, `G15Perf::retired` reads what the firmware
    /// wrote.
    fn times_clean(&self) {
        let clean = |t: &fw::types::GpuArray<u8>| {
            crate::mem::dc_civac_nb(t.raw_ptr().cast_const(), TIMES_SIZE);
        };
        match self {
            G15Work::Cl(j) => clean(&j.times),
            G15Work::Rd(p) => {
                clean(&p.ta.times);
                clean(&p.d3.times);
            }
        }
    }
}

/// A channel error (event 7, faults.md): the firmware killed a job (kind 1,
/// the CL kill of a channel above stage 0), a 3D job hit a memory failure
/// (kind 0) or another error (2 to 4) stalled the channel.
#[derive(Clone, Copy)]
pub(crate) struct G15ChanErr {
    pub(crate) kind: u32,
    /// The data master: 0 TA, 1 3D, 2 CL.
    pub(crate) dm: u32,
    /// The stamp index and value of the job.
    pub(crate) index: u32,
    pub(crate) stamp: u32,
}

impl G15ChanErr {
    /// The error of an event ring's record.
    ///
    /// # Safety
    ///
    /// `rec` is a channel error's record in the driver's event ring.
    pub(super) unsafe fn read(rec: *const u32) -> G15ChanErr {
        // SAFETY: the caller's: five words of the record.
        unsafe {
            G15ChanErr {
                kind: rec.add(1).read_volatile(),
                dm: rec.add(2).read_volatile(),
                index: rec.add(3).read_volatile(),
                stamp: rec.add(4).read_volatile(),
            }
        }
    }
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

/// The channels whose stamp words a walk is about to read, all behind one
/// barrier.
struct G15WordReads<'a> {
    chans: [Option<&'a G15ChanShared>; 16],
    n: usize,
}

impl<'a> G15WordReads<'a> {
    fn new() -> Self {
        Self {
            chans: [None; 16],
            n: 0,
        }
    }

    /// Cleans `c`'s words, unless they are already. A channel past the room
    /// is read by itself, at its first job (`G15WalkWords::words`).
    fn add(&mut self, c: &'a Arc<G15Chan>) {
        let c: &G15ChanShared = &c.shared;
        let known = self.chans[..self.n]
            .iter()
            .flatten()
            .any(|e| core::ptr::eq(*e, c));
        if !known && self.n < self.chans.len() {
            c.words_clean();
            self.chans[self.n] = Some(c);
            self.n += 1;
        }
    }

    fn read(self) -> G15WalkWords {
        let mut words = G15WalkWords::new();
        if self.n != 0 {
            crate::mem::sync();
        }
        for c in self.chans.into_iter().flatten() {
            let (h, f) = c.words_read();
            words.seen[words.n] = (core::ptr::from_ref(c), h, f);
            words.n += 1;
        }
        words
    }
}

/// A submission staged in the command rings whose job is not tracked yet,
/// counted in `G15State::transit` from its staging, under the rings lock,
/// until `g15_track` has put its job in the pending list or failed it. With
/// the walks begun by then (`G15State::walks`).
pub(super) struct G15Transit<'a>(&'a AtomicU32, u32);

impl Drop for G15Transit<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::Release);
    }
}

/// Why a job ended without its work.
#[derive(Copy, Clone)]
pub(crate) struct G15Loss {
    pub(crate) err: Error,
    /// It was its own doing, said only where that is certain (`own`): its
    /// client may give up its device for it.
    pub(crate) own: bool,
}

impl G15Loss {
    pub(super) fn own(err: Error) -> G15Loss {
        G15Loss { err, own: true }
    }
}

impl From<Error> for G15Loss {
    fn from(err: Error) -> G15Loss {
        G15Loss { err, own: false }
    }
}

/// A job's completion: run once, with what ended it before its end, if anything.
pub(crate) type G15Done = KBox<dyn FnMut(Option<G15Loss>) + Send>;

/// What came of a submission: its entries staged, with the row and class of
/// the doorbell rung or owed; or nothing staged, as the firmware is stopped,
/// and the caller's parts back.
pub(crate) enum G15Rung<T> {
    Rung(usize, u64),
    Stopped(T),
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
    pub(super) done: G15Done,
    pub(super) signaled: bool,
    /// The job's failure, set by a recovery that caught it.
    pub(super) error: Option<G15Loss>,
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
    /// What the looks for a hang saw of it (`g15_look`).
    pub(super) looks: G15Looks,
    /// The host stop on its way is for it, and it alone can be the cause
    /// (`g15_look`, `g15_stood`).
    pub(super) hung: bool,
    /// A render pass's share of its queue's place at the firmware, until it is
    /// complete.
    pub(super) busy: Option<G15Busy>,
}

/// What the looks saw of a job (`g15_look`), in ms. Each time counts from the
/// look that first saw the job so: before that is not known.
pub(super) struct G15Looks {
    /// How long it was its context's oldest job in a hardware slot, and its
    /// part of that time.
    held: Option<u32>,
    charged: u32,
    /// The looks that found it in a hardware slot.
    seen: u32,
    /// Whether, while it was that oldest job, one of another context was in a
    /// slot at more than one look.
    beside: bool,
    /// At the last look it had a slot past its time, and no other had.
    pub(super) alone: bool,
    /// Whether it is kicked or started, and whether in a slot, at the last
    /// look.
    kicked: bool,
    in_slot: bool,
    /// How long it has been its context's oldest job and waited for nothing.
    stuck: Option<u32>,
    /// When it was last seen in a hardware slot, or else submitted.
    slot_at: Instant<Monotonic>,
}

impl G15Looks {
    pub(super) fn new() -> G15Looks {
        G15Looks {
            held: None,
            charged: 0,
            seen: 0,
            beside: false,
            alone: false,
            kicked: false,
            in_slot: false,
            stuck: None,
            slot_at: Instant::<Monotonic>::now(),
        }
    }
}

impl G15ClPending {
    /// Runs its completion, with what ended it before its end, if anything.
    pub(super) fn end(&mut self, loss: Option<G15Loss>) {
        self.signaled = true;
        self.busy = None;
        (self.done)(loss);
    }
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
        // Before the staging's `sync()` and its index, so before any walk
        // that the job's own completion brings.
        G15Transit(&self.g15.transit, self.g15.walks.load(Ordering::Relaxed))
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
        if self.g15.early_n.load(Ordering::Relaxed) != 0 {
            self.g15_early_err(&mut p);
        }
        // Acquired: a new generation brings its restart's flag with it.
        let e = if self.g15.reset_gen.load(Ordering::Acquire) != epoch {
            ECANCELED
        } else if list.reserve(1, GFP_KERNEL).is_ok() {
            // Room reserved under the lock: the push cannot fail.
            let _ = list.push_within_capacity(p);
            // A walk begun since the staging may have been the one for this
            // job's completion, and have missed it here: walk again. With
            // none, the completion's drain is still to come, and its walk
            // takes this lock after the push. Counted under this lock, so a
            // walk that took it before the push is seen.
            let missed = self.g15.walks.load(Ordering::Relaxed) != transit.1;
            drop(transit);
            drop(list);
            // The poller watches the job. With the slow tick, a job the walk
            // found finished on the GPU with its host word late gets the next
            // jiffy, as after a drain. A walk in progress elsewhere walks
            // again for this one, and kicks as it needs.
            let soon = missed
                && self
                    .g15_cl_retire(G15Retirer::Submit)
                    .is_some_and(|w| G15_POLL_SLOW_MS.load(Ordering::Relaxed) != 0 && w.late);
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
        // The host stop has set up the channels of the jobs it found
        // (`g15_host_reinit`); this one's here, for their stamps: another
        // queue's job may wait for this one, and a destroyed queue's channel
        // would count as unfinished and stop the firmware again.
        if e == ECANCELED {
            self.g15_chan_fresh(&mut p.chan.lock());
            if let Some((tc, _)) = p.ta.as_ref() {
                self.g15_chan_fresh(&mut tc.lock());
            }
        }
        p.end(Some(e.into()));
        if e == ENOMEM {
            core::mem::forget(p);
        } else {
            self.g15_orphan(p);
        }
        drop(transit);
    }

    /// Keeps a job a host stop failed until the firmware's restart is done,
    /// as that stop's own jobs (`G15State::orphans`): the hung job may write
    /// to its buffers until then. Once the restart is done, it goes at once;
    /// so does one still in transit when a restart ran past its time
    /// (`g15_check_restart`), as a firmware that never restarted runs nothing.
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
    /// channel's completed stamp, a render pass's TA channel's with it, then
    /// its `done` (the job's fence).
    /// `fresh`: this walk is the first to see the job retired.
    fn g15_signal(&self, p: &mut G15ClPending, by: G15Retirer, fresh: bool) {
        mod_dev_dbg!(
            self.dev,
            "G15: job {} (stamp {:#x}) complete\n",
            p.n,
            p.stamp
        );
        self.g15.perf.completed_by[by as usize].fetch_add(1, Ordering::Relaxed);
        if fresh && matches!(by, G15Retirer::Poll) {
            self.g15.perf.poll_first.fetch_add(1, Ordering::Relaxed);
        }
        p.chan.shared.complete(p.stamp);
        if let Some((ta, stamp)) = &p.ta {
            ta.shared.complete(*stamp);
        }
        let loss = p.error.take();
        p.end(loss);
    }

    /// Locks the pending list, with the jobs tracked since it was last taken
    /// moved in (`G15State::incoming`). If the list cannot grow, the guard
    /// holds the incoming list too, so no reader misses a job.
    pub(super) fn g15_pending(&self) -> G15Pending<'_> {
        let mut pending = G15Pending {
            list: self.g15.pending.lock(),
            left: None,
        };
        self.g15_pending_more(&mut pending);
        pending
    }

    /// Moves the jobs tracked since `pending` was locked in, as `g15_pending`.
    pub(super) fn g15_pending_more<'a>(&'a self, pending: &mut G15Pending<'a>) {
        if pending.left.is_none() {
            let mut incoming = self.g15.incoming.lock();
            if !Self::g15_merge(&mut pending.list, &mut incoming) {
                pending.left = Some(incoming);
            }
        }
    }

    /// Completes the jobs of `pending` whose host stamp word has reached
    /// their stamp, each with its own error, as the retire walk does.
    pub(super) fn g15_signal_reached(&self, pending: &mut G15Pending<'_>) {
        self.g15_chan_errs_unread(|e| {
            self.g15_chan_err_in(e, pending.iter_mut());
        });
        let mut words = G15WalkWords::new();
        for p in pending.iter_mut() {
            if !p.signaled && reached(words.words(&p.chan).0, p.stamp) {
                self.g15_host_after(p);
                self.g15_signal(p, G15Retirer::Poll, false);
            }
        }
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
        // A job left in the incoming list waits for the next walk: the
        // poller's at the latest, which goes on while either list has one.
        {
            let mut incoming = self.g15.incoming.lock();
            self.g15.walks.fetch_add(1, Ordering::Relaxed);
            Self::g15_merge(&mut pending, &mut incoming);
        }
        // The jobs' own channels first: a pass whose TA's word is read before
        // its 3D's can look half done, and waits for the next walk.
        let mut words = {
            let mut reads = G15WordReads::new();
            for p in pending.iter() {
                reads.add(&p.chan);
            }
            for p in pending.iter() {
                if let Some((ta, _)) = &p.ta {
                    reads.add(ta);
                }
            }
            reads.read()
        };
        // Every completed job's fence first, then the bookkeeping: a retired
        // job's accounting and its place in the retired list cost about 2 µs
        // each, and the fence of a command buffer of eight passes came 16 µs
        // after the drain began, behind eight of them (pass272's ftrace,
        // 27.2). The host word says the job is complete, and also retired
        // (`gone` below).
        // Which they are is settled before the unread channel errors are
        // looked at: a job seen complete after them could have been killed.
        let mut done = false;
        for p in pending.iter_mut() {
            if !p.signaled && p.host_at.is_none() && reached(words.words(&p.chan).0, p.stamp) {
                p.host_at = Some(Instant::<Monotonic>::now());
                done = true;
            }
        }
        if done {
            self.g15_chan_errs_unread(|e| {
                self.g15_chan_err_in(e, pending.iter_mut());
            });
        }
        for p in pending.iter_mut() {
            if p.signaled || p.host_at.is_none() {
                continue;
            }
            let fresh = p.fw_at.is_none();
            if fresh {
                p.fw_at = Some(Instant::<Monotonic>::now());
            }
            self.g15_host_after(p);
            self.g15_signal(p, by, fresh);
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
            // G15_HOST_STAMP_LATE_MS later is counted (completion.md).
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
            // One whose host word came since the look above is the next
            // walk's to signal.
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
        core::mem::drop(pending);
        // Outside the lock: the retired jobs' GPU time is counted, their
        // times read behind one barrier, and their buffers are freed.
        for p in &retired {
            p.work.times_clean();
        }
        if !retired.is_empty() {
            crate::mem::sync();
        }
        for p in &retired {
            let ticks = self.g15.perf.retired(&p.work, p.pid);
            if let Some(c) = p._vm.client() {
                c.time.add(&ticks);
            }
        }
        core::mem::drop(retired);
        walked
    }

    /// Whether this is the third time in `ms` that a job of VM `vm` ends in a
    /// way that an honest one can meet: by the firmware's own hang stop or a
    /// kill (`G15Work::excused`; `G15_EXCUSED_MS`), or by the driver's stop with
    /// others' jobs beside it (`G15_BESIDE_MS`). Once costs a program a frame
    /// and must not cost it its device; one that goes on so does hang. All
    /// within a second of one that counted are that one: a heavy frame can have
    /// several.
    pub(super) fn g15_often(&self, vm: u64, ms: i64) -> bool {
        let now = Instant::<Monotonic>::now();
        let mut last = self.g15.excused.lock();
        last.retain(|(_, ms, t)| now - *t < Delta::from_millis(*ms));
        let mine = |(v, m, _): &&(u64, i64, _)| (*v, *m) == (vm, ms);
        if !last
            .iter()
            .filter(mine)
            .any(|(.., t)| now - *t < Delta::from_millis(1000))
        {
            // No waiting for memory: fences wait for this. One that is not
            // noted is excused.
            let _ = last.push((vm, ms, now), GFP_NOWAIT | __GFP_NOWARN);
        }
        last.iter().filter(mine).count() >= 3
    }

    /// Fails the job a channel error names (event 7), as the kext's
    /// `drainFirmwareEventRing` does. At the record's drain: a killed job's
    /// stamps come right after it, and a walk that saw them first would end the
    /// job well.
    pub(super) fn g15_chan_err(&self, e: &G15ChanErr) {
        // Its job can be rung and not tracked yet, with its submitter held up
        // since. Kept before the list is searched: `g15_track` finds it under
        // the list's lock, or this finds the job.
        let early = self.g15.transit.load(Ordering::Acquire) != 0;
        if early {
            let mut errs = self.g15.early_errs.lock();
            let _ = errs.push(*e, GFP_NOWAIT | __GFP_NOWARN);
            self.g15.early_n.store(errs.len(), Ordering::Relaxed);
        }
        let found = self.g15_chan_err_in(e, self.g15_pending().iter_mut());
        // Read after the search had the incoming list's lock, under which a
        // submitter tracks its job and then counts out: with none left in
        // transit, no job is to come that an error kept so far names.
        let coming = early && self.g15.transit.load(Ordering::Acquire) != 0;
        if early && (found || !coming) {
            let mut errs = self.g15.early_errs.lock();
            errs.retain(|o| coming && (o.index, o.stamp) != (e.index, e.stamp));
            self.g15.early_n.store(errs.len(), Ordering::Relaxed);
        }
        if !found && !coming {
            dev_err!(self.dev.as_ref(), "G15:   it names no job in flight\n");
        }
    }

    /// Marks `p`, about to be tracked and counted in transit, with the error
    /// drained since it was rung. Under the incoming list's lock.
    fn g15_early_err(&self, p: &mut G15ClPending) {
        let mut errs = self.g15.early_errs.lock();
        errs.retain(|e| !self.g15_chan_err_in(e, core::iter::once(&mut *p)));
        // With no other in transit the rest name none that is still to come,
        // and a channel set up again takes their stamps anew.
        if self.g15.transit.load(Ordering::Acquire) == 1 {
            errs.clear();
        }
        self.g15.early_n.store(errs.len(), Ordering::Relaxed);
    }

    /// Marks the job of `jobs`, the pending list's, that `e` names; false
    /// without one.
    fn g15_chan_err_in<'a>(
        &self,
        e: &G15ChanErr,
        mut jobs: impl Iterator<Item = &'a mut G15ClPending>,
    ) -> bool {
        // One channel lock at a time: a submission takes the TA's before the
        // 3D's.
        let is = |c: &Arc<G15Chan>, stamp: u32| stamp == e.stamp && c.lock().stamp_index == e.index;
        let Some(p) =
            jobs.find(|p| is(&p.chan, p.stamp) || p.ta.as_ref().is_some_and(|(c, st)| is(c, *st)))
        else {
            return false;
        };
        let loss = match e.kind {
            // The memory it asked for is the host's to give.
            0 => ENOMEM.into(),
            1 if p.work.excused() && !self.g15_often(p._vm.id(), G15_EXCUSED_MS) => {
                ETIMEDOUT.into()
            }
            1 => G15Loss::own(ETIMEDOUT),
            _ => G15Loss::own(EIO),
        };
        p.error.get_or_insert(loss);
        true
    }

    /// Answers the channel errors (event 7) as the kext's
    /// `drainFirmwareEventRing` does: sends device control 9 (`{9, data master,
    /// the channel state's firmware VA, stamp}` at +0x00, +0x04, +0x08 and
    /// +0x10), which lowers the stall count the error raised and wakes the data
    /// master's scheduler. The channel is the one of the record's stamp index: a
    /// killed job whose stamp a walk saw first is no longer in the list, and its
    /// channel would stay stalled. Runs in the poller.
    pub(super) fn g15_chan_errs_pending(&self) {
        // Held to the last answer: a host stop forgets the list first, and its
        // restart skips what the control ring has by then, so that no answer
        // comes to a channel set up again.
        let mut errs = self.g15.chan_errs.lock();
        errs.retain(|e| {
            let ids = self.g15.stamp_ids.lock();
            let va = ids.states.get(e.index as usize).copied().unwrap_or(0);
            drop(ids);
            if va == 0 {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: channel error at stamp index {} stamp {:#x}: no such channel\n",
                    e.index,
                    e.stamp
                );
                return false;
            }
            let mut msg = [0u32; CTL::ver.words];
            msg[0] = CTL::ver.chan_err_answer;
            msg[1] = e.dm;
            msg[2] = va as u32;
            msg[3] = (va >> 32) as u32;
            msg[4] = e.stamp;
            match self.g15_ctl_answer(&msg) {
                Ok(_) => false,
                // The ring is full: at the poller's next pass.
                Err(EBUSY) => true,
                // The firmware crashed.
                Err(_) => false,
            }
        });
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
                    p.end(Some(ENODEV.into()));
                }
            }
            self.g15_run_deferred();
            return None;
        }
        self.g15_cl_retire(G15Retirer::Poll);
        // Only this check ends a host stop's restart: check first, and hold
        // the submissions back while the firmware is stopped, which would
        // build their jobs for nothing. One that meets a stop past this check
        // is held back again (`G15Rung::Stopped`).
        self.g15_check_restart();
        if !self.g15_fw_stopped() {
            // First: a held-back submission can wait for ring room behind a
            // TA that waits for pages or a stalled channel.
            self.g15_chan_errs_pending();
            self.g15_pb_grow_pending();
            if self.g15.ctl_unrung.swap(false, Ordering::Relaxed) {
                self.g15_ctl_ring();
            }
            self.g15_run_deferred();
        }
        self.g15_pace_idle();
        self.g15_collect_garbage();
        self.g15_reclaim_dead();
        let reap = self.g15_uma_reap();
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
        // another: no ring needs a second doorbell (channel.md).
        const RING_STALL_US: i64 = 1000;
        {
            let mut stall = self.g15.ring_stall.lock();
            for (k, (since, read, stuck)) in stall.iter_mut().enumerate() {
                // A crash since this pass began, in the recovery that the
                // check above ran: no read of the SRAM (`g15_crash_dump`).
                if self.is_crashed() {
                    break;
                }
                // A ring seen empty stays so until its next publish, which
                // sets the bit after its index: two reads of the SRAM a
                // ring, which take longer than the rest of an idle pass.
                // Cleared before the reads, so a publish beside them is the
                // next pass's.
                let bit = 1 << k;
                if self.g15.rings_rung.load(Ordering::Relaxed) & bit == 0 {
                    continue;
                }
                self.g15.rings_rung.fetch_and(!bit, Ordering::Acquire);
                let r = self.g15_ring_unconsumed(k);
                if r.is_some() {
                    self.g15.rings_rung.fetch_or(bit, Ordering::Relaxed);
                }
                let r = match r {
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
        // Whether there is a job, and one the firmware has finished whose host
        // word has not come.
        let look = || {
            let pending = self.g15_pending();
            let trailing = pending.iter().any(|p| !p.signaled && p.fw_at.is_some());
            (!pending.is_empty(), trailing)
        };
        let (mut pending, mut trailing) = look();
        // A drain's walk that met this look's lock left its request to a walker
        // that is none (`g15_cl_retire`, the same barrier between the unlock
        // and the check): its job would wait for the next pass.
        fence(Ordering::SeqCst);
        if self.g15.retire_wanted.load(Ordering::SeqCst) {
            self.g15_cl_retire(G15Retirer::Poll);
            (pending, trailing) = look();
        }
        // What the firmware or the host still owes: a held-back submission,
        // an answer, a restart, a resume (a stop that left no record is this
        // poller's to find).
        let owed = trailing
            || !self.g15.deferred.lock().is_empty()
            || !self.g15.pb_grow_reqs.lock().is_empty()
            || !self.g15.chan_errs.lock().is_empty()
            || self.g15.ctl_unrung.load(Ordering::Relaxed)
            || self.g15_fw_stopped();
        if owed || pending {
            // Work again: an idle release's spell starts over.
            self.g15.poll.lock().idle_since = None;
        }
        self.g15.poll_parked.store(false, Ordering::Relaxed);
        if owed {
            Some(1)
        } else if pending {
            let ms = match G15_POLL_SLOW_MS.load(Ordering::Relaxed) {
                0 => crate::module_parameters::g15_poll_ms.value().max(1),
                slow => slow,
            };
            Some(kernel::time::msecs_to_jiffies(ms))
        } else {
            // A gone queue's pool (`reap`) is no work for the firmware: the
            // post-process of the pool's last job retired the pool before
            // the job's host word, so before the job left `pending`. Its
            // pass comes when its hold ends, with the idle release's spell
            // running through it.
            let next = match (self.g15_idle_release(), reap) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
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

    /// Looks which jobs hold a hardware slot, every `G15_LOOK_MS` while the
    /// oldest unfinished one, `oldest` old, is past `G15_LOOK_AFTER_MS`, and
    /// returns what a hung one has done:
    /// - had the GPU for `G15_TIMEOUT_MS`, or a slot for `G15_HELD_MAX_MS`;
    /// - waited for nothing for `G15_TIMEOUT_MS`;
    /// - either still at a second look, `G15_DEAD_MS` after its queue's end.
    ///
    /// The firmware runs several jobs of an engine at once and stores one
    /// that runs past its share to run others (`sub_FFFFFC000003A098`), so
    /// the others' completions say nothing about it, nor does its own age: a
    /// job may have waited for a slot all along. Its stamp entry says which:
    /// the state (+0x00: 0 registered, 1 kicked, 2 started, 3 retired) and the
    /// slot (+0x44, 0xFF for none; a store takes it, `sub_FFFFFC0000016EA8`).
    /// The firmware keeps the entry in its cache, which a command has it clean
    /// first (`g15_look_clean`).
    ///
    /// A job in a slot can wait for another, whose slot is then in its kick's
    /// mask (`sub_FFFFFC0000017BA0`): one rung before it, of its own context.
    /// So only a context's oldest job in a slot is charged with the time, and
    /// each with its part: how the GPU shares itself among them is not known,
    /// and even parts are taken.
    ///
    /// A job without a slot waits for one if it is kicked or started. In the
    /// other states it waits for one of its context rung before it, or for a
    /// later kick under its notifier, on its own channel: a job that waits for
    /// more than that, a fence, a place or a channel, is held back on the host,
    /// not rung. So a context's oldest job waits for nothing if neither it, nor
    /// one tracked within a look after the last under its notifier (two queues'
    /// may be rung the other way round), nor one of its channel is kicked or
    /// started. Not seen: a shader that never ends and that the firmware
    /// stored, before it has a slot again, and a kicked job that it never
    /// picks.
    fn g15_look(&self, oldest: Delta) -> Option<&'static str> {
        match self.g15_look_clean(oldest) {
            Some(true) => {}
            Some(false) => {
                self.g15_pending()
                    .iter_mut()
                    .for_each(|p| (p.hung, p.looks.alone) = (false, false));
                return Some("the firmware takes no commands");
            }
            None => return None,
        }
        let now = Instant::<Monotonic>::now();
        let mut pending = self.g15_pending();
        // By context slot: its oldest unfinished job, and its oldest in a
        // hardware slot.
        const NONE: u32 = u32::MAX;
        let (mut first, mut slot) = ([NONE; 64], [NONE; 64]);
        // In a bit each, those with a job found in one before.
        let mut long = 0u64;
        for i in 0..pending.list.len() {
            let p = &mut pending.list[i];
            (p.hung, p.looks.alone) = (false, false);
            let ctx = p.ctx as usize;
            if p.signaled || ctx >= first.len() {
                continue;
            }
            let (mut kicked, mut in_slot) = Self::g15_job_at(&p.chan.shared, p.stamp);
            if let Some((c, st)) = &p.ta {
                let (k, s) = Self::g15_job_at(&c.shared, *st);
                kicked |= k;
                in_slot |= s;
            }
            p.looks.kicked = kicked;
            p.looks.in_slot = in_slot;
            if in_slot {
                p.looks.slot_at = now;
                p.looks.seen += 1;
            }
            if p.looks.seen > 1 {
                long |= 1 << ctx;
            }
            let age = now - p.since;
            for (e, is) in [(&mut first[ctx], true), (&mut slot[ctx], in_slot)] {
                if is && (*e == NONE || age > now - pending.list[*e as usize].since) {
                    *e = i as u32;
                }
            }
        }
        // The last tracked under the notifier of each oldest one.
        let mut last = first;
        for (i, p) in pending.list.iter().enumerate().filter(|(_, p)| !p.signaled) {
            let Some(l) = last.get_mut(p.ctx as usize) else {
                continue;
            };
            let o = &pending.list[*l as usize];
            if Arc::ptr_eq(p.work.notifier(), o.work.notifier()) && now - p.since < now - o.since {
                *l = i as u32;
            }
        }
        // In a bit whether the oldest may wait for one that is kicked or started.
        let mut waits = 0u64;
        for p in pending
            .list
            .iter()
            .filter(|p| !p.signaled && p.looks.kicked)
        {
            let Some(l) = last
                .get(p.ctx as usize)
                .and_then(|&i| pending.list.get(i as usize))
            else {
                continue;
            };
            if Arc::ptr_eq(&p.chan, &l.chan)
                || p.since - l.since < Delta::from_millis(i64::from(G15_LOOK_MS))
            {
                waits |= 1 << p.ctx;
            }
        }
        let sharing = slot.iter().filter(|&&i| i != NONE).count() as u32;
        let again = |t: &mut Option<u32>| {
            let ms = t.map_or(0, |t| t + G15_LOOK_MS);
            *t = Some(ms);
            ms
        };
        let mut hung = None;
        // How many had a slot past their time or their queue's end, and the
        // last one with a queue.
        let (mut late, mut lately) = (0, NONE);
        for (ctx, (first, slot)) in first.into_iter().zip(slot).enumerate() {
            if first == NONE {
                continue;
            }
            let stuck = waits & (1 << ctx) == 0;
            if !stuck {
                let p = &mut pending.list[first as usize];
                p.looks.stuck = None;
                static WARNED: AtomicBool = AtomicBool::new(false);
                if now - p.looks.slot_at >= Delta::from_millis(G15_NO_SLOT_MS)
                    && !WARNED.swap(true, Ordering::Relaxed)
                {
                    dev_warn!(
                        self.dev.as_ref(),
                        "G15: a job of pid {} (ctx {ctx}, stamp {:#x}) has had no hardware slot for {G15_NO_SLOT_MS} ms\n",
                        p.pid,
                        p.stamp
                    );
                }
            }
            for (i, stuck) in [(if stuck { first } else { NONE }, true), (slot, false)] {
                if i == NONE {
                    continue;
                }
                let p = &mut pending.list[i as usize];
                let l = &mut p.looks;
                let (ms, over) = if stuck {
                    let ms = again(&mut l.stuck);
                    (ms, ms >= G15_TIMEOUT_MS)
                } else {
                    let ms = again(&mut l.held);
                    if ms != 0 {
                        l.charged += G15_LOOK_MS / sharing;
                    }
                    l.beside |= long & !(1 << ctx) != 0;
                    (ms, l.charged >= G15_TIMEOUT_MS || ms >= G15_HELD_MAX_MS)
                };
                let why = match (over, stuck) {
                    (true, false) => "a job had the GPU past its time",
                    (true, true) => "a job waits for nothing and does not end",
                    _ if ms != 0 && self.g15_chan_dead(&p.chan) => {
                        "a destroyed queue's job does not end"
                    }
                    _ => continue,
                };
                dev_err!(
                self.dev.as_ref(),
                "G15: {why}: pid {} ctx {} stamp {:#x}, {} ms in a slot, {} ms of the GPU, {} ms stuck, rung {} ms ago\n",
                p.pid,
                p.ctx,
                p.stamp,
                p.looks.held.unwrap_or(0),
                p.looks.charged,
                p.looks.stuck.unwrap_or(0),
                (now - p.since).as_millis()
            );
                // Nothing a client does makes a job that waits for nothing, a
                // destroyed queue's is not over its time yet, and one that had
                // a slot too long may have had little of the GPU meanwhile.
                p.hung = !stuck && p.looks.charged >= G15_TIMEOUT_MS && !p.looks.beside;
                if !stuck {
                    late += 1;
                    if !self.g15_chan_dead(&p.chan) {
                        lately = i;
                    }
                }
                hung = Some(why);
            }
        }
        // A job that waits in its slot for the hung one is past its time with
        // it.
        if late == 1 && lately != NONE {
            pending.list[lately as usize].looks.alone = true;
        }
        hung
    }

    /// Lays the host stop for a GPU at a stand, `looks` looks after its last
    /// progress, to the oldest job in a slot at the last one, if the slots hold
    /// one context's alone. The first of those looks can be from before the last
    /// job that got one, so it takes two. A job beside it is as likely the
    /// cause, and how long each had its slot says nothing: the honest one may
    /// have had it before. Nor is it laid to a job if the firmware ended one
    /// before in a way that is nobody's fault, as the stand can come of that.
    fn g15_stood(&self, looks: u32) {
        let mut pending = self.g15_pending();
        let (mut at, mut one) = (None::<(u32, Instant<Monotonic>, usize)>, looks > 1);
        for (i, p) in pending.list.iter_mut().enumerate() {
            (p.hung, p.looks.alone) = (false, false);
            if p.signaled || !p.looks.in_slot {
                continue;
            }
            one &= p.error.is_none_or(|l| l.own);
            match at {
                Some((ctx, _, _)) if ctx != p.ctx => one = false,
                Some((_, since, _)) if p.since - since >= Delta::from_millis(0) => {}
                _ => at = Some((p.ctx, p.since, i)),
            }
        }
        if let Some((_, _, i)) = at.filter(|_| one) {
            pending.list[i].hung = true;
        }
    }

    /// Whether a look is due and the firmware's cache clean for it: the
    /// command for that (`g15_fw_flush_send`) goes at one pass of the poller
    /// and the look is at a later one, which finds it taken, so that the
    /// poller never waits. False once the firmware has not taken it for
    /// `G15_TIMEOUT_MS`. A GPU whose jobs all end in time gets none.
    fn g15_look_clean(&self, oldest: Delta) -> Option<bool> {
        let epoch = self.g15.reset_gen.load(Ordering::Relaxed);
        let now = Instant::<Monotonic>::now();
        let mut poll = self.g15.poll.lock();
        if oldest < Delta::from_millis(i64::from(G15_LOOK_AFTER_MS)) {
            poll.clean = None;
            return None;
        }
        // A host stop's restart skips the ring's entries.
        let (mut end, since) = match poll.clean {
            Some((end, since, e)) if e == epoch => (end, since),
            _ if poll
                .looked
                .is_some_and(|t| now - t < Delta::from_millis(i64::from(G15_LOOK_MS))) =>
            {
                return None;
            }
            _ => (None, now),
        };
        if end.is_none() {
            // A full ring is as one whose entry is not taken.
            end = self.g15_fw_flush_send().ok();
        }
        if let Some((e, late)) = end
            && self.g15_ctl_consumed(Some(e))
        {
            if !late {
                self.g15.perf.fw_flushes.fetch_add(1, Ordering::Relaxed);
                poll.clean = None;
                poll.looked = Some(now);
                poll.still += 1;
                return Some(true);
            }
            // Another at the next pass.
            end = None;
        }
        poll.clean = Some((end, since, epoch));
        (now - since >= Delta::from_millis(i64::from(G15_TIMEOUT_MS))).then_some(false)
    }

    /// The job at `stamp` of a channel, by its stamp entry (`g15_look`):
    /// whether it is kicked or started, and whether it has a hardware slot too.
    /// An entry the firmware has not registered the job in yet is the last
    /// one's, retired, or zero.
    fn g15_job_at(c: &G15ChanShared, stamp: u32) -> (bool, bool) {
        let e = c.entry(stamp);
        // SAFETY: in-bounds reads of the stamp entry's 0x48 bytes: the state's
        // u32 and the slot's byte.
        let (state, slot) =
            unsafe { (e.cast::<u32>().read_volatile(), e.add(0x44).read_volatile()) };
        let kicked = matches!(state, 1 | 2);
        (kicked, kicked && slot != 0xFF)
    }

    /// Whether `ch` is of a queue destroyed `G15_DEAD_MS` ago or before.
    fn g15_chan_dead(&self, ch: &Arc<G15Chan>) -> bool {
        self.g15.dead_chans.lock().iter().any(|(d, t)| {
            t.elapsed() >= Delta::from_millis(G15_DEAD_MS) && d.chans().any(|c| Arc::ptr_eq(c, ch))
        })
    }

    /// The host's progress check (the kext's progress timer): a job left
    /// unfinished while the firmware's progress word (event page `+0x45C0`,
    /// `AGXArmFirmware::checkGPUProgress`) stays put for `G15_PROGRESS_MS` is
    /// a hang the firmware did not catch, and so is a job that keeps its
    /// hardware slot or waits for nothing (`g15_look`): the firmware raises the word for every CL
    /// slot whose counters move, so a shader that spins forever moves it, as
    /// does any other client's work. The host then stops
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
        let resumes = *self.g15.resumes.lock();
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
        // its last move and the oldest unfinished job's submission. Nor does a
        // stopped firmware move it.
        if poll.progress.0 != progress || !unfinished || poll.resumes != resumes {
            poll.progress = (progress, Instant::<Monotonic>::now());
            poll.still = 0;
            poll.resumes = resumes;
        }
        if !unfinished {
            poll.clean = None;
        }
        let stalled = oldest.is_some_and(|a| {
            a.min(poll.progress.1.elapsed()) >= Delta::from_millis(G15_PROGRESS_MS)
        });
        drop(poll);
        let hung = if stalled {
            None
        } else {
            oldest.and_then(|a| self.g15_look(a))
        };
        if !(stalled || hung.is_some()) || self.g15_fw_stopped() {
            return;
        }
        let mut poll = self.g15.poll.lock();
        if poll
            .host_stop
            .is_some_and(|t| t.elapsed() < Delta::from_millis(G15_PROGRESS_MS))
        {
            return;
        }
        poll.host_stop = Some(Instant::<Monotonic>::now());
        let looks = poll.still;
        drop(poll);
        if stalled {
            self.g15_stood(looks);
        }
        // The pending jobs at the first hang only: the dump takes every
        // channel's lock.
        static DUMPED: AtomicBool = AtomicBool::new(false);
        if hung.is_some() && !DUMPED.swap(true, Ordering::Relaxed) {
            self.g15_cl_dump_pending();
        }
        self.g15_host_stop(
            count,
            hung.unwrap_or("no GPU progress with a job unfinished"),
        );
    }

    /// Stops the firmware, whose stop count is `count`, for `why`, and has the
    /// recovery set things up again (`g15_check_progress`).
    pub(super) fn g15_host_stop(&self, count: u64, why: &str) {
        let e = self.initdata.event_page.raw_ptr().cast::<u8>();
        dev_err!(
            self.dev.as_ref(),
            "G15: {why}: host stop (stop count {count})\n"
        );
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
        for _ in 0..G15_STOP_MS {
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
            if self.is_crashed() {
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
