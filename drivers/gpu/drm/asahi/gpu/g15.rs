// SPDX-License-Identifier: GPL-2.0-only

//! G15 (M3) job submission.
//!
//! The G15 firmware does not use the work queues of earlier generations.
//! Each queue owns firmware channels (one for compute, a TA and a 3D one for
//! rendering). A job is a set of buffers (job state, stream, notifier) that
//! the host announces through an entry in one of the shared command rings
//! and a doorbell. The firmware reports completion by writing the channel's
//! stamp words and posting records to the firmware-to-host event ring, and
//! it stops for recovery on a fault or a hang until the host resumes it.
//!
//! - [`channel`]: channels and the command rings.
//! - [`compute`]: compute (CL) jobs.
//! - [`render`]: render passes (a TA and a 3D job), queues and submission,
//!   built by [`ta`] and [`fragment`] on a parameter buffer ([`pb`]) and
//!   render-target memory ([`rt`]).
//! - [`completion`]: the stamp words, retiring jobs and the poller.
//! - [`fw_rings`] and [`recovery`]: the firmware-to-host rings, the
//!   firmware's stops and the resume.
//! - [`uma`]: the UMA page pools, one per data master.
//! - [`perf`]: the GPU time of jobs, the performance state's residency and
//!   the submit path's time.
//! - [`abi`]: the job, channel and control layouts by firmware version.
//! - [`perfctr`]: the hardware performance counters' test path
//!   (`asahi.perfctr`).
//!
//! Each G15 module names the pages of the reverse-engineered firmware ABI
//! (`spec/agx-g15c/` in the G15 notes) that hold the evidence for its layouts
//! and constants. This one's: boot.md, channel.md, faults.md, mmio.md, uat.md,
//! uma.md.

mod abi;
mod channel;
mod completion;
mod compute;
mod debug;
mod fragment;
mod fw_rings;
mod line;
mod pace;
mod pb;
mod perf;
mod perfctr;
mod recovery;
mod render;
mod rt;
mod selftest;
mod sleep;
mod spare;
mod ta;
mod uma;

use abi::*;
use channel::{
    reached, G15ChanShared, G15Notifier, G15Recs, G15StampIds, G15_CL_ORDER_MAX,
    G15_CL_PREEMPT_SLOTS,
};
use completion::*;
use line::*;
use pb::*;
use perf::*;
use perfctr::*;
use render::*;
use rt::*;
use spare::*;
use uma::*;

pub(crate) use self::{
    channel::{
        G15After, G15Chan, G15ClChannel, G15Dead, G15Prio, G15_CL_CHANS_MAX, G15_CL_ORDER,
        G15_CL_ORDER_WAITS, G15_XQ_MAX,
    },
    completion::{
        G15Done, G15Loss, G15Rung, G15_IDLE_RELEASES, G15_IDLE_RELEASE_MS, G15_POLL_SLOW_MS,
    },
    compute::{
        g15_ray_query, g15_rq_pool_blocks, G15ClJob, G15ClRq, G15RqStage, G15_RQ_MAX_THREAD_STACK,
    },
    line::G15Busy,
    pb::{G15_PB_AHEAD, G15_PB_AHEAD_SET, G15_PB_FULL},
    perf::G15Hold,
    render::{g15_jiffies, G15RdCmd, G15RdGeom, G15RdQueue, G15RdZls, G15SlcRange, G15_SLC_RANGES},
    rt::{G15Rt, G15RtShared},
    spare::{
        G15Mains, G15_PACE_CAP, G15_PACE_LOST, G15_PACE_STEPS, G15_SPARE, G15_SPARE_LATE,
        G15_SPARE_LIFTED, G15_SPARE_MAINS, G15_SPARE_RAISED, G15_SPARE_TRIED,
    },
    uma::{G15Uma, G15UmaMem, G15_UMA_DEVICE_BLOCKS, G15_UMA_POOLS, G15_UMA_V27_2},
};

use super::*;

/// A ring class's stall: since when its ring holds entries the firmware has
/// not consumed, the read index, and since when that index has stood still
/// past `RING_STALL_US`.
type RingStall = (Option<Instant<Monotonic>>, u32, Option<Instant<Monotonic>>);

/// A destroyed queue's channels with a job unfinished, and since when.
type DeadChan = (G15Dead, Instant<Monotonic>);

/// A flush of the firmware's cache as sent (`g15_fw_flush_send`): its control
/// entry, and whether a late restart may skip it (`g15_restart_late`).
type FlushSent = (u32, bool);

/// The progress check's state (`g15_check_progress`, the poller's only).
struct G15Poll {
    /// Since when the firmware has been seen stopped with no recovery run
    /// for it.
    stop_seen: Option<Instant<Monotonic>>,
    /// The event page's progress word as last seen, and since when.
    progress: (u32, Instant<Monotonic>),
    /// When the last host stop was asked for.
    host_stop: Option<Instant<Monotonic>>,
    /// When the poller last looked which jobs hold a hardware slot
    /// (`g15_look`).
    looked: Option<Instant<Monotonic>>,
    /// The looks since the progress word last moved.
    still: u32,
    /// The firmware's resumes (`G15State::resumes`) when it was last read.
    resumes: u64,
    /// The next look's clean of the firmware's cache (`g15_look_clean`): its
    /// control entry once sent, since when it is due, and `reset_gen` then.
    clean: Option<(Option<FlushSent>, Instant<Monotonic>, u32)>,
    /// Since when nothing has been pending, while the idle release waits
    /// out its spell (`G15_IDLE_RELEASE_MS`).
    idle_since: Option<Instant<Monotonic>>,
}

/// The G15 part of the GPU manager: channels, jobs in flight and the
/// poller's state.
#[pin_data]
pub(crate) struct G15State {
    /// The last 256 records of the firmware's trace ring and the next slot
    /// (with `DebugFlags::Debug4`).
    #[pin]
    trace: Mutex<(KVec<[u64; 7]>, usize)>,
    /// Each command ring's next entry index, held from an entry's
    /// reservation to the store of the ring's write index. All queues share
    /// the rings, and a write index published out of order would show the
    /// firmware an entry that is still being written.
    #[pin]
    rings: Mutex<[u32; fw::g15::RINGS]>,
    /// Each ring's read index as last read (`g15_ring_room`), plus one: 0
    /// until it is read. Only the firmware moves the index, forward, and
    /// each entry is added after a room check, so it is a lower bound that
    /// shows room only while there is. Written under the rings lock.
    ring_read: [AtomicU32; fw::g15::RINGS],
    /// The compute self-test's channel and jobs, kept for the device's
    /// lifetime: the firmware's job graph and notifier list still
    /// reference them.
    #[pin]
    selftest: Mutex<Option<(KBox<G15ClChannel>, KVec<G15ClJob>)>>,
    /// Submitted jobs of every queue, in submission order. Taken through
    /// `g15_pending`, which moves `incoming` in first.
    #[pin]
    pending: Mutex<KVec<G15ClPending>>,
    /// Jobs tracked since `pending` was last taken (`g15_track`): a
    /// submission pushes here, under a lock held for the push alone, never
    /// behind a walk of `pending`.
    #[pin]
    incoming: Mutex<KVec<G15ClPending>>,
    /// A walk of `pending` asked for (`g15_cl_retire`): the walker in
    /// progress walks again.
    retire_wanted: AtomicBool,
    /// The walks of `pending` begun, counted under the incoming list's lock:
    /// a submission whose staging saw the same count needs none of its own
    /// (`g15_track`).
    walks: AtomicU32,
    /// Submissions staged in the command rings whose jobs are not in
    /// `pending` yet (`G15Transit`): a recovery waits for them before it
    /// walks the list.
    transit: AtomicU32,
    /// Serializes the drains of the firmware-to-host rings.
    #[pin]
    drain_lock: Mutex<()>,
    /// The drains so far that took records, of any kind.
    drained: AtomicU64,
    /// GPU interrupt lines 0 and 4 (`g15_irq_drain`).
    irq_lines: [fw_rings::G15IrqLine; 2],
    /// Resumes from a firmware stop so far, each counted before the firmware
    /// goes on; `resume_cv` is signalled after each.
    #[pin]
    resumes: Mutex<u64>,
    #[pin]
    resume_cv: CondVar,
    /// The last times a job was ended for standing still in a way that honest
    /// ones meet too (`g15_often`): its VM, how long that counts, in ms, and
    /// when.
    #[pin]
    excused: Mutex<KVec<(u64, i64, Instant<Monotonic>)>>,
    /// A suspend to RAM closed submission (`g15_run_gate`): from
    /// `g15_s2r_stop` to its end.
    asleep: AtomicBool,
    /// Runs past `g15_run_gate` and not yet back.
    running: AtomicU32,
    /// The firmware is asleep and its CPU stopped, for `g15_s2r_back`.
    fw_asleep: AtomicBool,
    /// `g15_s2r_stop` closed the registers of a GPU that had crashed.
    crash_closed: AtomicBool,
    /// The firmware's CPU is stopped (`g15_s2r_stop`), or has not run since a
    /// sleep took its power: the entry may take AFR down.
    cpu_off: AtomicBool,
    /// The host's own device-control commands stay out of the ring, from a
    /// suspend to RAM's idle to its end (`g15_ctl_send`, the release pass of
    /// `g15_reclaim_dead`). Set under `releasing` and `ctl_next`, so a pass
    /// or a send in progress ends before it.
    ctl_quiet: AtomicBool,
    /// The mailbox did not take the control ring's last doorbell.
    ctl_unrung: AtomicBool,
    /// Taken around `sleep_cv`'s waits and its signal.
    #[pin]
    sleep_lock: Mutex<()>,
    #[pin]
    sleep_cv: CondVar,
    /// The channel stamp indices in use.
    stamp_ids: Arc<Mutex<G15StampIds>>,
    /// The firmware stamp words, mapped firmware-cached as macOS's firmware
    /// stamp page (`fStampResource[kAGXFWMemoryTimestamp]`): one
    /// `G15_FW_WORD_STRIDE` line a channel, handed out once
    /// (`G15ClChannel::fw_word`), zeroed and cleaned at probe.
    fw_words: Arc<fw::types::GpuArray<u8>>,
    /// The lines of `fw_words` handed out so far.
    fw_words_next: AtomicU32,
    /// Channels made with their firmware word in `words` (Attr2), as
    /// `fw_words` was used up.
    fw_words_attr2: AtomicU32,
    /// Parameter buffer IDs in use (bit i: ID i). ID 0 is never handed out.
    pb_ids: Arc<Mutex<u64>>,
    /// Each parameter buffer ID's firmware-visible state, kept for the
    /// device's lifetime: the firmware's post-recovery walk reads it.
    #[pin]
    pb_states: Mutex<[Option<Arc<G15PbState>>; 64]>,
    /// Each parameter buffer ID's buffer and the allocator it grows from,
    /// while its queue lives: a TA out of pages names only the ID.
    #[pin]
    pb_grow: Mutex<[Option<G15PbGrow>; 64]>,
    /// The blocks a parameter buffer grows to ([`pb_cap`]).
    pb_cap: usize,
    /// The TAs' requests for pages (event 6) the poller has not answered.
    #[pin]
    pb_grow_reqs: Mutex<KVec<G15GrowReq>>,
    /// The channel errors (event 7) the poller has not answered.
    #[pin]
    chan_errs: Mutex<KVec<G15ChanErr>>,
    /// The channel errors that named no job while one was in transit, for
    /// `g15_track`, and their number, stored under the lock.
    #[pin]
    early_errs: Mutex<KVec<G15ChanErr>>,
    early_n: AtomicUsize,
    /// The event ring's records at the last host stop that no drain has taken:
    /// a channel error among them is not answered (`g15_chan_errs_drop`).
    events_old: AtomicU32,
    /// The answers owed to requests taken off `pb_grow_reqs`. Raised under
    /// the list's lock.
    answering: AtomicUsize,
    /// The control ring's next entry: entry 0 is the self-test's.
    #[pin]
    ctl_next: Mutex<u32>,
    /// Render job IDs, two per pass.
    rd_ids: AtomicU32,
    /// The notifiers' keys, one sequence for the device as the kext's
    /// (`nextCommandBufferState`). A notifier list is sorted by key and its
    /// walk writes each flushed job's stamp to the host word in list order,
    /// so a later job with a smaller key, flushed in the same walk, put the
    /// host word back one job (completion.md).
    ntf_keys: AtomicU32,
    /// TA and 3D channel pairs of destroyed queues, for reuse.
    #[pin]
    free_rd_chans: Mutex<KVec<G15RdChans>>,
    /// The live queues' render states: an idle one gives its channel pair
    /// and parameter buffer to a queue short of them (`g15_rd_steal`).
    #[pin]
    rd_live: Mutex<KVec<Arc<Mutex<G15RdQueue>>>>,
    /// Those short of a render pair, once all are busy.
    line: Arc<G15Line>,
    /// The places at the firmware for the queues with render passes there.
    places: Arc<G15Places>,
    /// Starts the driver's completion poller (set at probe), and with true
    /// brings a queued pass forward to the next jiffy (`g15_kick`). A job's
    /// stamps and event record can trail the interrupt that announces them,
    /// or come without one, so the stamps are polled while jobs are pending.
    #[pin]
    pub(super) kick: Mutex<Option<G15Kick>>,
    /// Remainders of submissions held back until another kind of job
    /// completes; each returns true once all of it is submitted. The poller
    /// advances them.
    #[pin]
    deferred: Mutex<KVec<KBox<dyn FnMut() -> bool + Send>>>,
    /// How many of `deferred` the poller has taken out to run, set under its
    /// lock: `g15_defer` leaves room for them, so they come back without an
    /// allocation.
    deferred_out: AtomicUsize,
    /// Since when each ring class (TA, 3D, CL) holds entries the firmware
    /// has not consumed, how often it was rung again since without the
    /// firmware's read index moving, and that index.
    #[pin]
    ring_stall: Mutex<[RingStall; fw::g15::RINGS]>,
    /// The rings, a bit each, published to since the poller last saw them
    /// empty: the ones its stall check reads.
    rings_rung: AtomicU32,
    /// Compute channels of destroyed queues, for reuse: the firmware's job
    /// table keeps a channel's job-slot object, so a channel is freed only
    /// after a release (`asahi.g15_chan_release`, `g15_chans_retire`).
    #[pin]
    free_chans: Mutex<KVec<Arc<G15Chan>>>,
    /// The compute channels the live queues hold, with their VM (its user
    /// allocator's address), for `G15_CL_ORDER`.
    #[pin]
    cl_vm: Mutex<KVec<(usize, Arc<G15Chan>)>>,
    /// Held under `G15_CL_ORDER` from reading a VM's other compute channels'
    /// last jobs until the compute job that waits for them is rung.
    #[pin]
    cl_order: Mutex<()>,
    /// Channels returned with a job still unfinished, and since when: not
    /// reused, since later jobs would queue behind it, until idle.
    #[pin]
    dead_chans: Mutex<KVec<DeadChan>>,
    /// Channels to release to the firmware (device control 0x13): None until
    /// their last job is post-processed, then the control ring's write index
    /// past their release (None when they needed none).
    #[pin]
    releasing: Mutex<KVec<(G15Dead, Option<Option<u32>>)>>,
    /// The kill commands the firmware may still act on, in the order sent:
    /// each one's cookie and channel (`g15_kill_queue`, `g15_killed`).
    #[pin]
    kills: Mutex<KVec<(u64, Arc<G15Chan>)>>,
    /// The device's UMA page pools, one per data master (`G15UmaDm`); a
    /// queue's TA and 3D jobs use its own render pool instead when it has
    /// one.
    uma: KVec<Arc<G15Uma>>,
    /// The queues' render pools (`asahi.g15_uma_pools`).
    #[pin]
    uma_pools: Mutex<KVec<G15UmaEntry>>,
    /// Where the next queue pool's descriptor-table slot is looked for, from
    /// `G15_UMA_POOLS` (`g15_uma_queue`).
    uma_slot_next: AtomicU32,
    /// Host stops so far. A channel or a render queue set up before the
    /// last one is set up again at its next submission, as the firmware's
    /// rebuild forgot it.
    reset_gen: AtomicU32,
    /// Recoveries so far, firmware and host stops alike: a render queue's
    /// TA-only buffers start zeroed after each (`G15RtShared::clear_ta_state`).
    rt_gen: AtomicU32,
    /// Set from a host stop until the firmware's restart after the resume
    /// is done: until then it drops new ring entries, so nothing is
    /// submitted or rung.
    restarting: AtomicBool,
    /// Whether the last host stop's restart was gone on without
    /// (`G15_RESTART_MS`): it may still come (`g15_restart_late`).
    restart_late: AtomicBool,
    /// When the resume of the last host stop was sent, while its restart is
    /// awaited.
    #[pin]
    restart_since: Mutex<Option<Instant<Monotonic>>>,
    /// The last host stop's failed jobs, freed once its restart is done: the
    /// hung job may write to their buffers until then.
    #[pin]
    orphans: Mutex<KVec<G15ClPending>>,
    /// The progress check's state.
    #[pin]
    poll: Mutex<G15Poll>,
    /// Set while the poller waits out the idle release's spell, its last
    /// pass having found nothing pending: the next kick brings its pass
    /// forward (`g15_kick`).
    poll_parked: AtomicBool,
    /// Set while the idle release has dropped the keep-awake reference
    /// `g15_start` takes: `g15_send` takes it again before its message.
    /// Changed only under the RTKit lock.
    awake_released: AtomicBool,
    /// The performance counters.
    #[pin]
    pub(super) perf: G15Perf,
    /// The busy target by the display's word on its frames.
    #[pin]
    spare: G15Spare,
    /// `asahi.perfctr`, read at probe: the job streams carry the perf
    /// markers and the job states the counters' range words.
    perfctr: bool,
    /// The hardware counters' session memory, allocated at probe when
    /// `perfctr` is set (`g15_perfctr_init`).
    perfctr_mem: kernel::sync::SetOnce<KBox<G15PerfCtr>>,
    /// The Fender scratch SRAM's CPU mapping, its DRAM copy and the rows
    /// whose TA, 3D and CL rings live in it (`asahi.g15_scratch_rows`), set
    /// at probe before the firmware boots.
    pub(super) scratch: G15Scratch,
}

/// The Fender scratch region (sgx `reg[0]` + 0xD60000, 0x20000 bytes: window
/// 37, `FenderScratchRam`), where macOS keeps every command ring
/// (`AGXArmFirmware::allocAccelRingInScratchRAM`, the ring objects'
/// storage and index words; `AGXFenderScratchRAM::initWithRegion`
/// 0xfffffe0008b8e34c maps it for the firmware with options 0x10800000004
/// and 0x800000004: Device, range 8). The consumer (`sub_FFFFFC0000039330`)
/// reads each entry field by field and the read index three times an entry
/// with no cache maintenance: about 15 uncached loads an entry, from the
/// GPU's own SRAM on macOS, from DRAM in the fork's ring area. The rows in
/// `rows` take the kext's offsets in it, the same as the ring area's.
///
/// Both sides save it around a suspend to RAM: region 1 (the first 0x14000
/// bytes: the doorbell words and storages) is the host's, region 2 (the read
/// and CFI words) the firmware's (`save`, `back`).
pub(crate) struct G15Scratch {
    /// Where the host's ring paths find the region: the SRAM's mapping, or
    /// `copy` from a suspend to RAM's `save` to its `back`; null with no ring
    /// in the scratch.
    host: core::sync::atomic::AtomicPtr<u8>,
    /// Bit r: row r's TA, 3D and CL rings live here.
    rows: AtomicU32,
    /// The SRAM's CPU mapping (`ioremap_np`), or null.
    sram: core::sync::atomic::AtomicPtr<u8>,
    /// The DRAM copy of the region (`ScratchCopy`, the region's layout), made
    /// with the mapping.
    copy: core::sync::atomic::AtomicPtr<u64>,
}

/// The region's DRAM copy, as macOS's `AGXFenderScratchRAM::initWithRegion`
/// allocates its backup buffer with the region (+0x80, its CPU address
/// +0xA8).
type ScratchCopy = [u64; fw::g15::RING_REGION_SIZE / 8];

impl G15Scratch {
    const fn new() -> Self {
        Self {
            host: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
            rows: AtomicU32::new(0),
            sram: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
            copy: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
        }
    }

    /// Where ring `k`'s words are if it lives in the region: the SRAM's
    /// mapping, or its DRAM copy through a suspend to RAM.
    pub(super) fn ring(&self, k: usize) -> Option<*mut u8> {
        let host = self.host.load(Ordering::Relaxed);
        let rows = self.rows.load(Ordering::Relaxed);
        (!host.is_null() && k < fw::g15::RINGS && rows & (1 << (k % fw::g15::ROWS)) != 0)
            .then_some(host)
    }

    /// The region's bytes the rings in `rows` use, as (offset, length), both
    /// multiples of 8: each ring's slot in region 1 (its doorbell word, then
    /// its storage), and its read and CFI words in region 2.
    fn spans(rows: u32) -> impl Iterator<Item = (usize, usize)> {
        (0..fw::g15::RINGS)
            .filter(move |k| rows & (1 << (k % fw::g15::ROWS)) != 0)
            .flat_map(|k| {
                [
                    (k * fw::g15::RING_STRIDE, fw::g15::RING_STRIDE),
                    (fw::g15::RING_REGION2_OFF + 16 * k, 16),
                ]
            })
    }

    /// The SRAM's mapping and the copy, if the region holds rings.
    fn sram_and_copy(&self) -> Option<(*mut u8, *mut u64)> {
        let sram = self.sram.load(Ordering::Relaxed);
        let copy = self.copy.load(Ordering::Relaxed);
        (!sram.is_null() && !copy.is_null()).then_some((sram, copy))
    }

    /// Before the firmware's sleep: the rings' words copied to DRAM and the
    /// host's ring paths pointed there, as macOS's `backupFenderScratchRAM`
    /// (AGXG15C_273 0xfffffe0008ba3590: both regions, 8 bytes at a time). The
    /// caller excludes the ring paths. Nothing with no ring here, or already
    /// saved.
    fn save(&self) {
        let Some((sram, copy)) = self.sram_and_copy() else {
            return;
        };
        if self.host.load(Ordering::Relaxed) != sram {
            return;
        }
        for (off, len) in Self::spans(self.rows.load(Ordering::Relaxed)) {
            for i in (off..off + len).step_by(8) {
                // SAFETY: aligned u64 accesses inside the region's mapping
                // and its copy, both `RING_REGION_SIZE` bytes.
                unsafe {
                    let v = sram.add(i).cast::<u64>().read_volatile();
                    copy.add(i / 8).write_volatile(v);
                }
            }
        }
        self.host.store(copy.cast(), Ordering::Release);
    }

    /// The host's ring paths pointed at the SRAM again, with `write` the
    /// copy's words written back first, before the firmware's CPU runs
    /// (macOS's `restoreFenderScratchRAM`, 0xfffffe0008ba2e6c). macOS writes
    /// region 1 alone, as the firmware saves and restores region 2 itself
    /// (`armfw_g15c_273` `sub_FFFFFC0000037E20`); here the rings' words of
    /// region 2 too, the values the firmware saved, for the host's own reads
    /// before it has. The caller excludes the ring paths. Returns the words
    /// written.
    fn back(&self, write: bool) -> usize {
        let Some((sram, copy)) = self.sram_and_copy() else {
            return 0;
        };
        if self.host.load(Ordering::Relaxed) != copy.cast() {
            return 0;
        }
        let mut n = 0;
        if write {
            for (off, len) in Self::spans(self.rows.load(Ordering::Relaxed)) {
                for i in (off..off + len).step_by(8) {
                    // SAFETY: as in `save`.
                    unsafe {
                        let v = copy.add(i / 8).read_volatile();
                        sram.add(i).cast::<u64>().write_volatile(v);
                    }
                    n += 1;
                }
            }
            // The writes complete before the pointer moves and the core runs.
            crate::mem::sync();
        }
        self.host.store(sram, Ordering::Release);
        n
    }
}

impl Drop for G15Scratch {
    fn drop(&mut self) {
        let p = *self.sram.get_mut();
        if !p.is_null() {
            // SAFETY: `p` is the region's `ioremap_np` mapping, unused once
            // the device's state goes.
            unsafe { kernel::bindings::iounmap(p.cast()) };
        }
        let c = *self.copy.get_mut();
        if !c.is_null() {
            // SAFETY: `c` is `g15_scratch_rings`'s `VBox::into_raw`, unused
            // once the device's state goes.
            drop(unsafe { VBox::<ScratchCopy>::from_raw(c.cast()) });
        }
    }
}

impl G15State {
    /// `perfctr`: the counters' test path (`asahi.perfctr`).
    pub(crate) fn new(
        uma: KVec<Arc<G15Uma>>,
        fw_words: Arc<fw::types::GpuArray<u8>>,
        perfctr: bool,
    ) -> impl PinInit<Self, Error> {
        G15_POLL_SLOW_MS.store(
            crate::module_parameters::g15_poll_slow_ms.value(),
            Ordering::Relaxed,
        );
        G15_IDLE_RELEASE_MS.store(
            crate::module_parameters::g15_idle_release_ms.value(),
            Ordering::Relaxed,
        );
        try_pin_init!(Self {
            trace <- new_mutex!((KVec::<[u64; 7]>::new(), 0usize), "g15_trace"),
            rings <- new_mutex!([0; fw::g15::RINGS], "g15_rings"),
            ring_read: [const { AtomicU32::new(0) }; fw::g15::RINGS],
            selftest <- new_mutex!(None, "g15_selftest"),
            pending <- new_mutex!(KVec::new(), "g15_pending"),
            incoming <- new_mutex!(KVec::new(), "g15_incoming"),
            retire_wanted: AtomicBool::new(false),
            walks: AtomicU32::new(0),
            transit: AtomicU32::new(0),
            drain_lock <- new_mutex!((), "g15_drain_lock"),
            drained: AtomicU64::new(0),
            irq_lines: [const { fw_rings::G15IrqLine::new() }; 2],
            resumes <- new_mutex!(0, "g15_resumes"),
            resume_cv <- kernel::new_condvar!("g15_resume_cv"),
            excused <- new_mutex!(KVec::new(), "g15_excused"),
            asleep: AtomicBool::new(false),
            running: AtomicU32::new(0),
            fw_asleep: AtomicBool::new(false),
            crash_closed: AtomicBool::new(false),
            cpu_off: AtomicBool::new(false),
            ctl_quiet: AtomicBool::new(false),
            ctl_unrung: AtomicBool::new(false),
            sleep_lock <- new_mutex!((), "g15_sleep_lock"),
            sleep_cv <- kernel::new_condvar!("g15_sleep_cv"),
            stamp_ids: Arc::pin_init(
                new_mutex!(G15StampIds::new(), "g15_stamp_ids"),
                GFP_KERNEL,
            )?,
            fw_words,
            fw_words_next: AtomicU32::new(0),
            fw_words_attr2: AtomicU32::new(0),
            pb_ids: Arc::pin_init(new_mutex!(1u64, "g15_pb_ids"), GFP_KERNEL)?,
            pb_states <- new_mutex!([const { None }; 64], "g15_pb_states"),
            pb_grow <- new_mutex!([const { None }; 64], "g15_pb_grow"),
            pb_cap: pb_cap(),
            pb_grow_reqs <- new_mutex!(KVec::new(), "g15_pb_grow_reqs"),
            // One with no memory for it would be lost: room for one a channel.
            chan_errs <- new_mutex!(KVec::with_capacity(128, GFP_KERNEL)?, "g15_chan_errs"),
            early_errs <- new_mutex!(KVec::with_capacity(128, GFP_KERNEL)?, "g15_early_errs"),
            early_n: AtomicUsize::new(0),
            events_old: AtomicU32::new(0),
            answering: AtomicUsize::new(0),
            ctl_next <- new_mutex!(1, "g15_ctl_next"),
            rd_ids: AtomicU32::new(0x10_0000),
            ntf_keys: AtomicU32::new(0x23),
            free_rd_chans <- new_mutex!(KVec::new(), "g15_free_rd_chans"),
            rd_live <- new_mutex!(KVec::new(), "g15_rd_live"),
            line: G15Line::new()?,
            places: G15Places::new()?,
            kick <- new_mutex!(None, "g15_kick"),
            deferred <- new_mutex!(KVec::new(), "g15_deferred"),
            deferred_out: AtomicUsize::new(0),
            ring_stall <- new_mutex!([(None, 0, None); fw::g15::RINGS], "g15_ring_stall"),
            rings_rung: AtomicU32::new(0),
            free_chans <- new_mutex!(KVec::new(), "g15_free_chans"),
            cl_vm <- new_mutex!(KVec::new(), "g15_cl_vm"),
            cl_order <- new_mutex!((), "g15_cl_order"),
            dead_chans <- new_mutex!(KVec::new(), "g15_dead_chans"),
            releasing <- new_mutex!(KVec::new(), "g15_releasing"),
            kills <- new_mutex!(KVec::new(), "g15_kills"),
            uma,
            uma_pools <- new_mutex!(KVec::new(), "g15_uma_pools"),
            uma_slot_next: AtomicU32::new(0),
            reset_gen: AtomicU32::new(0),
            rt_gen: AtomicU32::new(0),
            restarting: AtomicBool::new(false),
            restart_late: AtomicBool::new(false),
            restart_since <- new_mutex!(None, "g15_restart_since"),
            orphans <- new_mutex!(KVec::new(), "g15_orphans"),
            poll <- new_mutex!(
                G15Poll {
                    stop_seen: None,
                    progress: (0, Instant::<Monotonic>::now()),
                    host_stop: None,
                    looked: None,
                    still: 0,
                    resumes: 0,
                    clean: None,
                    idle_since: None,
                },
                "g15_poll"
            ),
            poll_parked: AtomicBool::new(false),
            awake_released: AtomicBool::new(false),
            perf <- G15Perf::new(),
            spare <- G15Spare::new(),
            perfctr,
            perfctr_mem: kernel::sync::SetOnce::new(),
            scratch: G15Scratch::new(),
        }? Error)
    }
}

/// How long a submission waits for room in a ring or in a channel's record
/// slots before it fails.
const G15_RING_WAIT_MS: i64 = 2000;

/// How many jobs one stamp index may have in its stamp table (submitted and
/// not post-processed, `G15ClChannel::in_table`). The table has 128 entries,
/// and the firmware's registration resets the entry of the job 128 behind
/// without asking whether that one ran or was post-processed: a job
/// registered over a waiting one reaches the executor with a NULL stream
/// and the firmware crashes (completion.md, "a stamp table wrapped by
/// unretired jobs"); one registered over a retired job not yet
/// post-processed never runs (completion.md). A submission that would pass
/// this fails.
const G15_STAMP_JOBS_MAX: u32 = 127;

/// The firmware stamp words a boot hands out (`G15State::fw_words`), a
/// line each: the stamp indices (127) many times over, as only a released
/// channel (a killed one under 27.2) is made again.
pub(super) const G15_FW_WORDS: usize = 1024;
/// A firmware stamp word's line: the firmware writes it back whole, so no
/// other channel's word shares it.
pub(super) const G15_FW_WORD_STRIDE: usize = 64;

/// How many jobs in a stamp table make a submission wait for the firmware
/// to post-process some (`G15Run::advance`), holding no channel's lock: a
/// stalled queue's retire needs those. macOS's work queue holds
/// 80 commands not complete on the host word (`IOGPUWorkQueue`'s ring,
/// sized by `AGXAcceleratorG15X::configureDevice`; completion.md, "a
/// stamp table wrapped by unretired jobs").
const G15_STAMP_JOBS_WAIT: u32 = 80;

/// How long a submission that meets a firmware stop waits for the resume
/// before it fails.
const G15_RESUME_WAIT_MS: i64 = 5000;

/// How long a queue's first compute submission waits for a channel when
/// every stamp index is taken and every render pair is in use: a render
/// queue gives its pair up `G15_RD_STEAL_MS` after its last pass, or in its
/// turn (`G15Line`).
const G15_CL_WAIT_MS: i64 = 1000;

/// How long after the firmware stamp word a host stamp word still behind
/// counts as late (`asahi/perf`).
const G15_HOST_STAMP_LATE_MS: i64 = 5;

/// How long a job may have the GPU before it counts as hung (`g15_look`). The
/// time it waits for a hardware slot does not count: the firmware gives the
/// slots by turns that leave some clients out while more are busy than it has
/// slots, and a job may wait behind any number of others. In its slot it
/// shares the GPU with the other contexts that have one, so it is charged its
/// part of the time, but no job may hold a slot for longer than
/// `G15_HELD_MAX_MS`: a hang beside any number of busy clients is found then.
/// Each counts from the look that first saw the job in its slot.
pub(crate) const G15_TIMEOUT_MS: u32 = 10_000;
pub(crate) const G15_HELD_MAX_MS: u32 = 2 * G15_TIMEOUT_MS;

/// Within which three jobs ended by the firmware for standing still are their
/// program's own doing (`g15_often`), and three that the driver stopped the
/// GPU for, each at most `G15_HELD_MAX_MS` and a restart after the last.
pub(super) const G15_EXCUSED_MS: i64 = 30_000;
pub(super) const G15_BESIDE_MS: i64 = 120_000;

/// How often the poller looks which jobs hold a slot, from the time the oldest
/// is `G15_LOOK_AFTER_MS` old.
const G15_LOOK_MS: u32 = 1000;
const G15_LOOK_AFTER_MS: u32 = 2000;

/// How long a job may be without a slot before a line in the log says so,
/// once: it is no hang for the looks, but nothing known makes one wait so long,
/// save an endless one that was stored.
const G15_NO_SLOT_MS: i64 = 30_000;

/// How long the host waits for the firmware to stop, in steps of 1 ms, and
/// then for its restart after the resume.
const G15_STOP_MS: u32 = 1000;
const G15_RESTART_MS: u32 = 2000;

/// How long a submission waits for a context slot while the jobs of 63 other
/// VMs hold them all: longer than a hang lasts, which gives back its VM's. A
/// hung job is found once it has held a hardware slot for `G15_HELD_MAX_MS` at
/// most from the look that first saw it, `G15_LOOK_AFTER_MS` and a look's time
/// after it began, then come the stop and the restart, and the same again for
/// its wait for the slot and the steps' own slack. A VM whose jobs wait for
/// fences or for channels holds its slot as long as they do: past this,
/// `EBUSY`.
pub(super) const G15_SLOT_WAIT_MS: u32 =
    G15_HELD_MAX_MS + G15_LOOK_AFTER_MS + G15_LOOK_MS + 2 * (G15_STOP_MS + G15_RESTART_MS);

/// How long a job may stay unfinished with the firmware's progress word
/// unmoved before the host stops the firmware: the kext's progress timer,
/// IOGPU's `waitForGPUTimeoutSeconds`, which `populateAccelConfig` sets to 5.
/// 27.3's firmware takes it too, as its forced-idle timeout at a sleep
/// request (HwDataB +0x2720).
pub(crate) const G15_PROGRESS_MS: i64 = 5000;

/// How long after its queue's end a job may hold a hardware slot, or wait for
/// nothing (`g15_look`), before the host stops the firmware. Nothing waits for
/// the job, and the firmware's CL kill scan counts only a slot with a context
/// store pending, which nothing asks for a dead queue's job but
/// `g15_kill_queue`'s command; a job past its notifiers or a 3D job whose store
/// does not land is not killed either. A compute job that never ends moves the
/// progress word, so without this it would run on and keep its process's memory
/// for good.
const G15_DEAD_MS: i64 = 2000;

/// The `isHWSoftFaultEnabled` word of the job streams: 1 when userspace is
/// told that soft faults are on, so that it may load from unmapped pages on
/// purpose.
fn g15_soft_faults() -> u32 {
    u32::from(crate::module_parameters::fault_control.value() == 0xb)
}

/// Freed `shared` and `gpu` job buffers held back from reuse. The firmware
/// keeps lines of a job's state, stream and notifier in its cache and
/// writes some of them back later, so a buffer reused at once could have
/// its new contents overwritten or read stale. No cache flush is known for
/// G15: the buffers wait until the firmware has gone through enough newer
/// memory. Past `HIGH` objects the oldest are released down to `KEEP`, and
/// past `BYTES_HIGH` bytes down to `BYTES_KEEP` (a pass's tilemap grows
/// with its target: 1.25 MiB a layer at 16384x16384).
const G15_QUARANTINE_HIGH: usize = 8192;
const G15_QUARANTINE_KEEP: usize = 4096;
const G15_QUARANTINE_BYTES_HIGH: usize = 256 << 20;
const G15_QUARANTINE_BYTES_KEEP: usize = 128 << 20;
/// How many freed job records wait in each of the `job` and `job_fw` heaps.
/// A pass frees 2 job states, and 2 streams and up to 3 smaller records, so
/// even the fewest kept are 200 passes: macOS's pools come back to an element
/// after 240 jobs of its type. Each heap collects at its allocations
/// (`hold_garbage`): the frees come at the completion interrupt's rate, 15,000
/// passes a second under vkmark's clear scene, and a periodic collection that
/// lags lets them fill the heap's 512 MiB.
pub(super) const G15_JOB_HOLD_HIGH: usize = 2048;
pub(super) const G15_JOB_HOLD_KEEP: usize = 1024;
/// How many freed job records of a size the `job` and `job_fw` heaps hold
/// before reusing the oldest (`Allocator::recycle`), and how many at most.
/// A pass frees one job state of each kind, two streams and up to four
/// 0x40-byte records, so a record comes back after 256 passes or more, as
/// macOS's pools after 240 jobs, with no `drm_mm` insert or removal. Only the
/// sizes past the rings' room go through the garbage above.
pub(super) const G15_JOB_RECYCLE_KEEP: usize = 1024;
pub(super) const G15_JOB_RECYCLE_CAP: usize = 2048;
/// The same for `fw_nc`'s small records (a job's times, a notifier's kick
/// count), which it would otherwise give back at once.
pub(super) const G15_FW_NC_RECYCLE_KEEP: usize = 64;
pub(super) const G15_FW_NC_RECYCLE_CAP: usize = 512;

/// The byte bounds of the firmware-uncached heaps (`fw_nc`, 128 MiB, and
/// `gpu_fw_nc`, 64 MiB).
const G15_QUARANTINE_FW_NC_BYTES: (usize, usize) = (32 << 20, 16 << 20);
const G15_QUARANTINE_GPU_FW_NC_BYTES: (usize, usize) = (16 << 20, 8 << 20);

/// Little-endian stores into a firmware object (`W::of`) or a part of one
/// (`W::at`), each checked against its length: a store past the end is not
/// made, and the first is reported. So the records are written with no
/// `unsafe` at their sites.
///
/// The stores are volatile, as `GpuArray::raw_ptr` asks of the words the
/// firmware shares (a channel's state and record slots among them), and one
/// store at an aligned address: the kernel's Rust target is strict-align, so
/// an unaligned store compiles to single bytes, a store-buffer entry each
/// (and on device memory an access each). Only a misaligned one goes by
/// bytes.
///
/// A record checked once (`sized`) carries its length and alignment as
/// constants into the inlined stores, which then compile to a store each:
/// their checks fold at constant offsets.
///
/// # Invariants
///
/// `[p, p + len)` is mapped and writable for `'a`, and `p` is `align`-aligned
/// (a power of two; 1 when not known).
#[derive(Clone, Copy)]
struct W<'a> {
    p: *mut u8,
    len: usize,
    align: usize,
    _a: core::marker::PhantomData<&'a ()>,
}

impl<'a> W<'a> {
    /// The whole of `a`.
    fn of(a: &'a fw::types::GpuArray<u8>) -> Self {
        // INVARIANT: a GPU array's CPU view is `len` bytes, mapped while the
        // array lives, and `'a` borrows it; every pointer is 1-aligned.
        Self {
            p: a.raw_ptr(),
            len: a.len(),
            align: 1,
            _a: core::marker::PhantomData,
        }
    }

    /// The first `n` bytes, checked once to be there and 8-aligned (the job
    /// heaps align to 0x80), so the checks of the stores after it fold at
    /// constant offsets. EINVAL for a shorter or misaligned object.
    #[inline(always)]
    fn sized(self, n: usize) -> Result<Self> {
        if self.len < n || !self.p.cast::<u64>().is_aligned() {
            Self::misfit(self.len, n);
            return Err(EINVAL);
        }
        // INVARIANT: a part of `self`'s bytes, at its 8-aligned start.
        Ok(Self {
            len: n,
            align: 8,
            ..self
        })
    }

    /// Whether the byte at `off` is `s`-aligned (`s` a power of two): from
    /// the offset alone when the start is at least that aligned, so the test
    /// folds at a constant offset.
    #[inline(always)]
    fn aligned(self, off: usize, s: usize) -> bool {
        if self.align >= s {
            off % s == 0
        } else {
            self.p.wrapping_add(off).addr() % s == 0
        }
    }

    /// The `len` bytes at `p`.
    ///
    /// # Safety
    ///
    /// They are mapped and writable for `'a`.
    unsafe fn raw(p: *mut u8, len: usize) -> Self {
        // INVARIANT: per the caller; every pointer is 1-aligned.
        Self {
            p,
            len,
            align: 1,
            _a: core::marker::PhantomData,
        }
    }

    /// The bytes from `off` on (none past the end).
    #[inline(always)]
    fn at(self, off: usize) -> Self {
        let off = off.min(self.len);
        // INVARIANT: a part of `self`'s bytes, its start aligned to the
        // lowest set bit of `off` or `self`'s alignment, the lower.
        Self {
            p: self.p.wrapping_add(off),
            len: self.len - off,
            align: if off == 0 {
                self.align
            } else {
                self.align.min(off & off.wrapping_neg())
            },
            _a: core::marker::PhantomData,
        }
    }

    /// The `n` bytes from `off` on (none past the end).
    #[inline(always)]
    fn part(self, off: usize, n: usize) -> Self {
        let w = self.at(off);
        // INVARIANT: a part of `self`'s bytes.
        Self {
            len: w.len.min(n),
            ..w
        }
    }

    /// Where `[off, off + n)` is, if it is within the bytes. Inlined, the
    /// check folds into the caller's offsets; the report is out of line.
    #[inline(always)]
    fn span(self, off: usize, n: usize) -> Option<*mut u8> {
        match off.checked_add(n) {
            Some(end) if end <= self.len => Some(self.p.wrapping_add(off)),
            _ => {
                Self::overflow(off, n, self.len);
                None
            }
        }
    }

    #[cold]
    #[inline(never)]
    fn misfit(len: usize, n: usize) {
        pr_err!(
            "G15: a {len:#x}-byte record is not the {n:#x}-byte, 8-aligned one its writer takes\n"
        );
    }

    #[cold]
    #[inline(never)]
    fn overflow(off: usize, n: usize, len: usize) {
        static REPORTED: core::sync::atomic::AtomicBool =
            core::sync::atomic::AtomicBool::new(false);
        if !REPORTED.swap(true, Ordering::Relaxed) {
            pr_err!("G15: a {n}-byte record store at {off:#x} past its object's {len:#x} bytes\n");
        }
    }

    /// Stores `v`'s low `N` bytes little-endian at `off`: one store when it
    /// is aligned, u32 halves when only 4-aligned (a register list's
    /// values), else bytes.
    #[inline(always)]
    fn put<const N: usize>(self, off: usize, v: u64) {
        let Some(p) = self.span(off, N) else {
            return;
        };
        let a = |s| self.aligned(off, s);
        // SAFETY: `[p, p + N)` is within the bytes (`span`), which are mapped
        // and writable (the type's invariant), and each store is aligned to
        // its size (`aligned`: `p` is the byte at `off`).
        unsafe {
            match N {
                2 if a(2) => p.cast::<u16>().write_volatile(v as u16),
                4 if a(4) => p.cast::<u32>().write_volatile(v as u32),
                8 if a(8) => p.cast::<u64>().write_volatile(v),
                8 if a(4) => {
                    let w = p.cast::<u32>();
                    w.write_volatile(v as u32);
                    w.add(1).write_volatile((v >> 32) as u32);
                }
                _ => {
                    for i in 0..N {
                        p.add(i).write_volatile((v >> (8 * i)) as u8);
                    }
                }
            }
        }
    }

    #[inline(always)]
    fn u8(self, off: usize, v: u8) {
        self.put::<1>(off, v.into());
    }

    #[inline(always)]
    fn u16(self, off: usize, v: u16) {
        self.put::<2>(off, v.into());
    }

    #[inline(always)]
    fn u32(self, off: usize, v: u32) {
        self.put::<4>(off, v.into());
    }

    #[inline(always)]
    fn u64(self, off: usize, v: u64) {
        self.put::<8>(off, v);
    }

    /// Zeroes `[off, off + n)`.
    #[inline(always)]
    fn zero(self, off: usize, n: usize) {
        if let Some(p) = self.span(off, n) {
            // SAFETY: within the bytes (`span`), mapped and writable (the
            // type's invariant).
            unsafe { core::ptr::write_bytes(p, 0, n) };
        }
    }

    /// Cleans and invalidates `[off, off + n)` to memory (`mem::dc_civac`).
    #[inline(always)]
    fn clean(self, off: usize, n: usize) {
        if let Some(p) = self.span(off, n) {
            crate::mem::dc_civac(p.cast_const(), n);
        }
    }

    /// Writes a register list at `off` and returns its entry count. An
    /// entry is 12 bytes: the u32 header `(register & 0x3FFF8) |
    /// write-enable`, then the u64 value.
    ///
    /// The list is bounds-checked once, its entries stored as u32 words.
    fn reglist(self, off: usize, entries: &[(u32, u64)]) -> u32 {
        let n = entries.len();
        if let Some(p) = self.span(off, n * 12)
            && self.aligned(off, 4)
        {
            let p = p.cast::<u32>();
            for (i, &(h, v)) in entries.iter().enumerate() {
                // SAFETY: entry `i`'s three words are within the list's span
                // (`span`), mapped and writable (the type's invariant), and
                // 4-aligned.
                unsafe {
                    p.add(3 * i).write_volatile(h);
                    p.add(3 * i + 1).write_volatile(v as u32);
                    p.add(3 * i + 2).write_volatile((v >> 32) as u32);
                }
            }
        } else {
            for (i, &(h, v)) in entries.iter().enumerate() {
                self.u32(off + i * 12, h);
                self.u64(off + i * 12 + 4, v);
            }
        }
        n as u32
    }
}

/// The list headers G15G's register lists leave out (`AGXG15G`, variants.md):
/// every list's UMA stack reserve, the TA list's multi-cluster tiling and
/// VDM segment registers, and two of the 3D list's.
const G15G_DROPPED: [u32; 20] = [
    0xA599, 0xD411, 0xA5A1, 0xD419, 0xA5A9, 0xD429, 0x1C041, 0x1C089, 0x16C41, 0x1C888, 0x1C890,
    0x1C918, 0x1C920, 0x1C948, 0x1C9A8, 0x1C9D0, 0x1C9E0, 0x1CA40, 0x160A8, 0x160B8,
];

/// Makes `entries` the GPU variant's list, in place: on G15G it moves the
/// entries not in [`G15G_DROPPED`] to the front, in order. Returns how many
/// are kept.
fn variant_list(entries: &mut [(u32, u64)], variant: hw::GpuVariant) -> usize {
    if variant != hw::GpuVariant::G {
        return entries.len();
    }
    let mut n = 0;
    for i in 0..entries.len() {
        if !G15G_DROPPED.contains(&entries[i].0) {
            entries.swap(n, i);
            n += 1;
        }
    }
    n
}

/// A buffer's VA.
fn va(a: &fw::types::GpuArray<u8>) -> u64 {
    a.gpu_va().get()
}

/// A VA in the 40-bit form of the TA's pointer registers and the parameter
/// buffer descriptor: bit 39 selects the kernel half, and the GPU reads a
/// user value as VA = value + 64 GiB, unwrapped. Only user VAs in
/// [64 GiB, 576 GiB) have one.
fn va40(a: u64) -> u64 {
    (a >> 3 & 1 << 39)
        | (a.wrapping_add(if a & 1 << 42 != 0 { 0 } else { 0x70_0000_0000 }) & 0x7F_FFFF_FFFF)
}

/// A buffer's VA in the 40-bit form, as the TA's pointer registers take it.
fn h(a: &fw::types::GpuArray<u8>) -> u64 {
    va40(va(a))
}

/// A buffer's VA as the 3D (ISP) pointer registers take it: the GPU's
/// 43-bit view (bit 42 selects the kernel half), as the CDM's. The PM
/// registers of both jobs (`0x16C38`, `0x1CA28`, `0x1CA30`) take the 40-bit
/// form.
fn gva(a: &fw::types::GpuArray<u8>) -> u64 {
    a.gpu_va().get() & G15_GPU_VA_MASK
}

#[versions(AGX)]
impl GpuManager::ver {
    /// Maps the chip's register windows into the MMIO range and fills
    /// HwDataB's window records (`g15_272_map_windows`).
    pub(crate) fn g15_map_windows(
        this: &mut Pin<UniqueArc<GpuManager::ver>>,
        cfg: &'static hw::HwConfig,
    ) -> Result {
        Self::g15_272_map_windows(this, cfg)
    }

    // 27.2: maps the chip's 60 register windows into the MMIO range and
    // fills HwDataB's records, as the Arm `allocFirmwareData` and the base
    // and Arm `initFirmwareData` do (spec/agx-g15c/mmio.md#the-window-table-t6034). A window with a
    // base and a size is mapped unless its flag's bit 0 keeps it the
    // kext's, and record 41's never: a kind-1 window page-aligned, its
    // address adding the sub-page offset; a kind-n one (MCache) as one
    // range holding its n windows back to back (`createFWPIOMapping`).
    // The others publish 0. Flag bit 1 makes the mapping writable.
    fn g15_272_map_windows(
        this: &mut Pin<UniqueArc<GpuManager::ver>>,
        cfg: &'static hw::HwConfig,
    ) -> Result {
        // The kext never maps record 41 for the firmware ("Fender Power
        // Transition Regs (G16G only)").
        const UNMAPPED: usize = 41;
        let windows: &[hw::G15Window272; fw::g15_272::WINDOWS] =
            hw::g15_windows_272(cfg.chip_id).ok_or(EINVAL)?;
        let mut fwva = [0u64; fw::g15_272::WINDOWS];

        for (j, w) in windows.iter().enumerate() {
            let Some(&first) = w.bases.first() else {
                continue;
            };
            if w.size == 0 || w.flag & 1 != 0 || j == UNMAPPED {
                continue;
            }
            let prot = if w.flag & 2 != 0 {
                mmu::PROT_FW_MMIO_RW
            } else {
                mmu::PROT_FW_MMIO_RO
            };
            let pgmsk = mmu::UAT_PGMSK as u64;
            let (off, len) = if w.bases.len() == 1 {
                // The pages the window touches.
                let off = first & pgmsk;
                (off, (off + u64::from(w.size) + pgmsk) & !pgmsk)
            } else {
                // Each window whole pages, as `createFWPIOMapping` requires.
                if u64::from(w.size) & pgmsk != 0 || w.bases.iter().any(|b| b & pgmsk != 0) {
                    return Err(EINVAL);
                }
                (0, u64::from(w.size))
            };

            let iova = this
                .as_mut()
                .alloc_mmio_iova((len * w.bases.len() as u64) as usize);
            for (i, b) in w.bases.iter().enumerate() {
                let mapping = this.uat.kernel_vm().map_io(
                    this.dev.as_ref().as_ref(),
                    iova + i as u64 * len,
                    (b - off) as usize,
                    len as usize,
                    prot,
                )?;
                this.as_mut().io_mappings_mut().push(mapping, GFP_KERNEL)?;
            }
            fwva[j] = iova + off;
        }

        // The firmware copies the records whose base is not 0 and reaches
        // each window through the record's address (+0x08).
        this.as_mut().initdata_mut().hwdata_b.with_mut(|raw, _| {
            for (j, w) in windows.iter().enumerate() {
                let r = &mut raw.windows[j];
                r.base = U64(w.bases.first().copied().unwrap_or(0));
                r.fwva = U64(fwva[j]);
                r.kind_size = w.kind() * w.size;
                r.size = w.size;
                r.src_0x210 = U64(w.rel);
                r.flag = w.flag & 2;
            }
        });

        Self::g15_scratch_rings(this, windows, &fwva)
    }

    /// Moves the TA, 3D and CL rings of the rows in `asahi.g15_scratch_rows` into
    /// the Fender scratch SRAM, as macOS keeps all of its rings
    /// (`G15Scratch`): their index words and storages zeroed at the kext's
    /// offsets, which the ring area copies, as `initializeScratchRAMContents`
    /// (0xfffffe0008ba2c0c) zeroes each ring's indices before the boot, and
    /// the ring table's words for them pointed at the firmware's mapping of
    /// the region (window 37, Device as `initWithRegion`'s). The CPU maps
    /// it with `ioremap_np`, as the kext's `kIOMapInhibitCache`. Before the
    /// firmware boots.
    fn g15_scratch_rings(
        this: &mut Pin<UniqueArc<GpuManager::ver>>,
        windows: &[hw::G15Window272; fw::g15_272::WINDOWS],
        fwva: &[u64; fw::g15_272::WINDOWS],
    ) -> Result {
        /// The `FenderScratchRam` window.
        const SCRATCH: usize = 37;
        let rows = crate::module_parameters::g15_scratch_rows.value() & 0xF;
        if rows == 0 {
            return Ok(());
        }
        let w = &windows[SCRATCH];
        let (Some(&pa), true) = (w.bases.first(), fwva[SCRATCH] != 0) else {
            dev_err!(
                this.dev.as_ref(),
                "G15: no Fender scratch window: the rings stay in the ring area\n"
            );
            return Ok(());
        };
        if (w.size as usize) < fw::g15::RING_REGION_SIZE {
            return Err(EINVAL);
        }
        // For `G15Scratch::save`; freed with the device's state.
        let copy = VBox::into_raw(VBox::<ScratchCopy>::zeroed(GFP_KERNEL)?);
        this.g15.scratch.copy.store(copy.cast(), Ordering::Relaxed);
        // SAFETY: the window's physical range, the GPU's own SRAM.
        let host =
            unsafe { kernel::bindings::ioremap_np(pa, fw::g15::RING_REGION_SIZE) }.cast::<u8>();
        if host.is_null() {
            return Err(ENOMEM);
        }
        // Unmapped with the device's state from here on.
        this.g15.scratch.sram.store(host, Ordering::Relaxed);
        let base = fwva[SCRATCH];
        let zero = |off: usize, len: usize| {
            for i in (0..len).step_by(4) {
                // SAFETY: an aligned u32 store inside the 0x20000-byte
                // mapping (the offsets are the ring area's).
                unsafe { host.add(off + i).cast::<u32>().write_volatile(0) };
            }
        };
        for row in 0..fw::g15::ROWS {
            if rows & (1 << row) == 0 {
                continue;
            }
            for class in 0..3 {
                let k = fw::g15::ring(row, class);
                zero(k * fw::g15::RING_STRIDE, fw::g15::RING_STRIDE);
                zero(fw::g15::RING_REGION2_OFF + 16 * k, 16);
            }
        }
        crate::mem::sync();
        this.as_mut()
            .initdata_mut()
            .channel_table
            .with_mut(|raw, _| {
                for (row, e) in raw.ring.iter_mut().enumerate() {
                    if rows & (1 << row) == 0 {
                        continue;
                    }
                    let at = |k: usize| {
                        let read = base + (fw::g15::RING_REGION2_OFF + 16 * k) as u64;
                        let bell = base + (k * fw::g15::RING_STRIDE) as u64;
                        (U64(read), U64(read + 8), U64(bell), U64(bell + 8))
                    };
                    (e.ta_read, e.ta_cfi, e.ta_write, e.ta_storage) = at(fw::g15::ring(row, 0));
                    (e.d3_read, e.d3_cfi, e.d3_write, e.d3_storage) = at(fw::g15::ring(row, 1));
                    (e.cl_read, e.cl_cfi, e.cl_write, e.cl_storage) = at(fw::g15::ring(row, 2));
                }
            });
        this.g15.scratch.host.store(host, Ordering::Relaxed);
        this.g15.scratch.rows.store(rows, Ordering::Relaxed);
        dev_info!(
            this.dev.as_ref(),
            "G15: the TA, 3D and CL rings of rows {rows:#x} in the Fender scratch\n"
        );
        Ok(())
    }

    /// Points the G15 MMU configuration block at the TTBAT (macOS's
    /// `AGXSecureMonitorG15::setupMMUConfig`): sets what is missing if its gate
    /// reads 0, and checks that it points at our TTBAT. This runs after make_uat
    /// filled the TTBAT and before any job, through `res`: the device's
    /// resources are not pinned yet.
    pub(super) fn g15_setup_mmu(dev: &AsahiDrmDevice, res: &regs::Resources<'_>, uat: &mmu::Uat) {
        let want = ((uat.ttb_base() >> 14) & 0xfff_ffff) as u32;
        match res.setup_g15_mmu(uat.ttb_base()) {
            Some((msg, enable, base)) => {
                if enable == 1 && base == want {
                    dev_info!(
                        dev.as_ref(),
                        "MMU: G15 eGART {} (enable=0x{:x}, gptbat base=0x{:x})\n",
                        msg,
                        enable,
                        base
                    );
                } else {
                    dev_err!(
                        dev.as_ref(),
                        "MMU: G15 eGART {}: enable=0x{:x}, gptbat base=0x{:x} (want 0x{:x})\n",
                        msg,
                        enable,
                        base,
                        want
                    );
                }
            }
            None => dev_warn!(dev.as_ref(), "MMU: G15 eGART: window inaccessible\n"),
        }
    }

    /// Starts the firmware: boots the coprocessor, starts the endpoints and
    /// holds it awake, since otherwise it hibernates at the GPU's first idle
    /// and no doorbell wakes it. Then sends MSG_INIT with the FMC header's
    /// address, which the firmware's init waits for, rings the
    /// device-control doorbell and runs the self-tests. Notifications
    /// arrive by interrupt.
    ///
    /// A freshly started coprocessor boots by itself: the hello, the endpoint
    /// map and an IOP power-state ACK to on, which `boot()` waits for. Only
    /// one left asleep sends no ACK and needs `wake()`'s request; a booted one
    /// never acknowledges that request, so `wake()` first would time out
    /// whenever the ACK came before it.
    pub(super) fn g15_start(&self) -> Result {
        let fmc = self.initdata.fmc.gpu_va().get();
        {
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().ok_or(EIO)?;
            if rtk.as_mut().boot().is_err() {
                rtk.as_mut().wake()?;
            }
            rtk.as_mut().start_endpoint(EP_FIRMWARE)?;
            rtk.as_mut().start_endpoint(EP_DOORBELL)?;
            rtk.as_mut().hold_awake()?;
            rtk.as_mut()
                .send_message(EP_FIRMWARE, MSG_INIT | (fmc & INIT_DATA_MASK))?;
            rtk.as_mut().send_message(EP_DOORBELL, CTL::ver.bell)?;
        }
        dev_info!(
            self.dev.as_ref(),
            "G15: RTKit up; init message sent (FMC header {:#x})\n",
            fmc
        );
        self.g15_control_selftest();
        self.g15_compute_selftest();
        Ok(())
    }

    /// The UMA pool for a new job of data master `dm`. A pool the firmware
    /// marked for a reset at a recovery keeps the mark, as on macOS: the
    /// pool's next kick rebuilds it from its backup list.
    pub(super) fn g15_uma_get(&self, dm: G15UmaDm) -> Result<Arc<G15Uma>> {
        self.g15.uma.get(dm as usize).cloned().ok_or(EINVAL)
    }

    /// Sends a mailbox message to the firmware.
    pub(super) fn g15_send(&self, ep: u8, msg: u64) -> Result {
        // Every clean and store before the message (ring entries, job
        // buffers) completes first: `fence(Release)` is a `dmb ish`, which
        // does not order them for the firmware's core.
        crate::mem::sync();
        self.g15_send_ordered(ep, msg)
    }

    /// Sends a mailbox message whose caller has completed its cleans with a
    /// `dsb` (a publish's `sync()`): its stores since, the scratch's write
    /// indices among them, reach the firmware ahead of the mailbox write by
    /// `apple_rtkit_send_message`'s `dma_wmb()` (`dmb oshst`; device memory
    /// is outer shareable). The kext has no barrier at all from
    /// `setWriteIndex` to the mailbox store (27.2: `RTBuddy::_postMailbox`,
    /// `AppleA7IOP::postMailbox` `0xfffffe0008c2720c`, its `STP` in
    /// `AppleASCWrapV6::_inbox` `0xfffffe0008c229d8`).
    pub(super) fn g15_send_ordered(&self, ep: u8, msg: u64) -> Result {
        if self.is_crashed() {
            return Err(ENODEV);
        }
        let mut guard = self.rtkit.lock();
        let mut rtk = guard.as_mut().as_pin_mut().ok_or(EIO)?;
        // The idle release dropped the reference: take it again first. A
        // management message reaches a hibernated coprocessor, where a
        // doorbell alone does not; the doorbell queues behind it in the
        // inbox (I: #668 ran a vktri after each retake).
        let retook = self.g15.awake_released.load(Ordering::Relaxed);
        if retook {
            rtk.as_mut().hold_awake()?;
            self.g15.awake_released.store(false, Ordering::Relaxed);
        }
        let r = rtk.send_message(ep, msg);
        drop(guard);
        if retook {
            // A message that tracks no job (a cache flush, a channel's
            // release, a counter command) kicks no poller: without this the
            // reference stayed held until the next job. The pass starts the
            // spell, and the release follows it.
            self.g15_kick(false);
        }
        r
    }

    /// Sets the idle release's spell. A spell starts the poller, whose pass
    /// finds nothing pending at an idle GPU and so starts counting; 0 takes
    /// a dropped reference again at once, the coprocessor then awake as
    /// from boot.
    pub(super) fn g15_idle_release_set(&self, ms: u32) -> Result {
        G15_IDLE_RELEASE_MS.store(ms, Ordering::Relaxed);
        if ms != 0 {
            self.g15_kick(false);
            return Ok(());
        }
        self.g15.poll.lock().idle_since = None;
        let mut guard = self.rtkit.lock();
        let rtk = guard.as_mut().as_pin_mut().ok_or(EIO)?;
        if self.g15.awake_released.load(Ordering::Relaxed) {
            rtk.hold_awake()?;
            self.g15.awake_released.store(false, Ordering::Relaxed);
        }
        Ok(())
    }

    /// The idle release, at a poller pass that found nothing pending: once
    /// nothing has been pending for `G15_IDLE_RELEASE_MS`, drops the
    /// keep-awake reference. Returns the jiffies to the pass that ends the
    /// spell, or `None` when the poller may stop.
    pub(super) fn g15_idle_release(&self) -> Option<kernel::time::Jiffies> {
        let ms = G15_IDLE_RELEASE_MS.load(Ordering::Relaxed);
        if ms == 0
            || self.g15.awake_released.load(Ordering::Relaxed)
            || self.g15.asleep.load(Ordering::Relaxed)
            || self.is_crashed()
            || self.g15_fw_stopped()
        {
            self.g15.poll.lock().idle_since = None;
            return None;
        }
        let since = *self
            .g15
            .poll
            .lock()
            .idle_since
            .get_or_insert_with(Instant::<Monotonic>::now);
        let left = i64::from(ms) - since.elapsed().as_millis();
        if left > 0 {
            return Some(kernel::time::msecs_to_jiffies(left as u32).max(1));
        }
        self.g15.poll.lock().idle_since = None;
        // A submission that came since this pass's check rang under the
        // lock taken here, before the release or after it (then taking the
        // reference again first). One whose job is still running gets the
        // release too: the firmware's own reference holds the coprocessor
        // until the GPU's idle power-down.
        let mut guard = self.rtkit.lock();
        let rtk = guard.as_mut().as_pin_mut()?;
        // A suspend to RAM that began since the check above sends its 0x201
        // under this lock, the reference held for it (`g15_sleep_fw`).
        if self.g15.awake_released.load(Ordering::Relaxed)
            || self.g15.asleep.load(Ordering::Relaxed)
        {
            return None;
        }
        match rtk.release_awake() {
            Ok(()) => {
                self.g15.awake_released.store(true, Ordering::Relaxed);
                G15_IDLE_RELEASES.fetch_add(1, Ordering::Relaxed);
            }
            Err(e) => dev_warn!(self.dev.as_ref(), "G15: keep-awake not dropped: {e:?}\n"),
        }
        None
    }

    /// Rings class `class`'s doorbell on row `row` for entries already
    /// published, whose cleans the publish's `sync()` completed
    /// (`g15_send_ordered`). Their jobs count as submitted either way, as
    /// the firmware may already read their buffers: a lost ring leaves the
    /// entries to the class's next doorbell or the stall check's host stop.
    pub(crate) fn g15_bell(&self, row: usize, class: u64) {
        // A host stop's firmware takes no doorbell (a mailbox full of them
        // crashes it) and its restart rings every row and class once done
        // (`g15_check_restart`); a submission publishes nothing meanwhile.
        if self.g15.restarting.load(Ordering::Acquire) {
            return;
        }
        let msg = MSG_TX_DOORBELL | fw::g15::bell(row, class);
        if let Err(e) = self.g15_send_ordered(EP_DOORBELL, msg) {
            dev_err!(
                self.dev.as_ref(),
                "G15: doorbell {row}.{class} failed: {e:?}\n"
            );
        }
    }

    /// Counts a submission in or out of the PB table's submit-in-progress
    /// word (`updateSubmitInProgress`), which the firmware's idle loop reads
    /// uncached: the line goes back to memory at once. Under 27.2 a start
    /// also counts in the monotonic submit counter after it (+0x84,
    /// spec/agx-g15c/submission.md#kick-type-7-0x87), in the same line. Returns the old count.
    pub(crate) fn g15_submit_in_progress(&self, start: bool) -> u32 {
        self.initdata.pb_table.with(|raw, _| {
            let w = &raw.submit_in_progress;
            let v = if start {
                w.fetch_add(1, Ordering::Acquire)
            } else {
                w.fetch_sub(1, Ordering::Release)
            };
            if start {
                raw.submit_count.fetch_add(1, Ordering::Relaxed);
            }
            crate::mem::dc_civac(core::ptr::from_ref(w).cast(), 4);
            v
        })
    }
}
