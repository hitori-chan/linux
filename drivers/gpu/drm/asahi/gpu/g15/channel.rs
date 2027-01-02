// SPDX-License-Identifier: GPL-2.0-only

//! G15 channels and the command rings.
//!
//! A channel is the firmware's per-queue state (macOS's `AGXChannel`): a
//! state object, the record slots that hold its jobs, the stamp table and
//! words, and the notifier list. Compute queues own one channel, render
//! queues a TA and a 3D channel. Jobs reach the firmware through entries in
//! the command rings, which all queues share.
//!
//! Spec: channel.md, cl-job.md, submission.md, device-control.md, completion.md.

use super::*;
use crate::client::{Client, Held, Pool};

/// A channel's last job, as a stamp barrier waits for it: its channel's
/// firmware stamp word, stamp index and stamp. A barrier between compute and
/// render work tests the channel's host stamp word instead (`host_word`): the
/// kext does the same for an index that last ran another context, as a compute
/// job's is. The firmware polls such a barrier and takes it as met once the
/// host word has the stamp, or once the firmware word has it and it has
/// flushed the GPU context of that job (`sub_FFFFFC000001F010`, 27.3): the
/// job's stores are visible either way, at the cost of a flush.
#[derive(Clone, Copy)]
pub(crate) struct G15After {
    pub(super) word: u64,
    pub(super) host_word: u64,
    pub(super) index: u32,
    pub(super) stamp: u32,
    pub(super) host: bool,
}

impl G15After {
    /// The barrier met at the job's retire, on its firmware stamp word, when
    /// `retire`; else once its stores are flushed, on its host stamp word.
    pub(crate) fn at_retire(self, retire: bool) -> Self {
        Self {
            host: !retire,
            ..self
        }
    }

    /// As three words for a job fence to keep (`queue::G15XqMarks`): the
    /// firmware word's VA, the host word's, the index above the stamp. A
    /// stamp index is never 0.
    pub(crate) fn to_words(self) -> [u64; 3] {
        [
            self.word,
            self.host_word,
            (u64::from(self.index) << 32) | u64::from(self.stamp),
        ]
    }

    /// Back from `to_words`, on the host word: a barrier across queues, whose
    /// channels may sit on other ring rows, where the firmware-word variant
    /// could link the waiter to a stale node; the host word's is also met only
    /// once the stores are flushed. None for an index of 0.
    pub(crate) fn from_words(w: [u64; 3]) -> Option<Self> {
        let index = (w[2] >> 32) as u32;
        (index != 0).then_some(Self {
            word: w[0],
            host_word: w[1],
            index,
            stamp: w[2] as u32,
            host: true,
        })
    }
}

/// A firmware channel: the state object and the buffers every job of the
/// channel shares.
/// A queue's priority (`drm_asahi_priority`), which picks its channels'
/// form as `AGXArmFirmware::setChannelPriority` (27.3 0xfffffe0008bacb8c,
/// 14.8.3 0xfffffe0008e7b8a0) sets it for the matching Metal priority, and
/// the ring row its jobs go to. Metal's default queue is Normal (1) at QoS
/// level 2: `-[IOGPUMetalCommandQueue initWithDevice:descriptor:args:argsSize:]`
/// sets priority 1 and passes `MTLCommandQueueDescriptor`'s `qosLevel`,
/// 2 unless set (`-[MTLCommandQueueDescriptorInternal init]`), which
/// `IOGPUCommandQueue::init` keeps for `updateChannelPriority`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum G15Prio {
    /// `DRM_ASAHI_PRIORITY_LOW`: Metal's Low (2), a background app's.
    Low,
    /// `DRM_ASAHI_PRIORITY_MEDIUM`: Metal's Normal (1) at QoS 2, a default
    /// queue's.
    Medium,
    /// `DRM_ASAHI_PRIORITY_HIGH`: `MTLGPUPriorityHigh` (0).
    High,
    /// `DRM_ASAHI_PRIORITY_REALTIME`: `MTLGPUPriorityRealTime` (5), which
    /// IOGPU gives only an entitled process (`set_priority_and_background`).
    Realtime,
}

impl G15Prio {
    /// The priority of a `drm_asahi_priority` value, checked by the ioctl.
    pub(crate) fn from_uapi(p: u32) -> G15Prio {
        match p {
            0 => G15Prio::Low,
            2 => G15Prio::High,
            3 => G15Prio::Realtime,
            _ => G15Prio::Medium,
        }
    }

    /// `setChannelPriority`'s form: the stage (+0x30, and +0x34 under 27.2),
    /// the mask (+0x38), the flag (+0x40) and the sub-level (27.2 +0x44,
    /// 14.8.3 +0x48). Stage 0's registration threshold is 1, the others'
    /// 8 (`byte_FFFFFC0000058A00`): the executor wakes at each of a stage-0
    /// channel's registrations. The executor runs the sub-level-0 channels
    /// first (`sub_5894` case 3).
    pub(crate) const fn form(self) -> (u32, u64, u32, u32) {
        match self {
            G15Prio::Realtime => (0, 0xFFFF_FFFF_FFFF_0000, 1, 0),
            G15Prio::High => (0, 0xFFFF_FFFF_FFFF_0000, 1, 1),
            G15Prio::Medium => (2, 0xFFFF_0000_0000_0000, 0, 2),
            G15Prio::Low => (3, 0, 0, 0),
        }
    }

    /// The priority class that keys a VM's shared UMA pools: 0 REALTIME, 1
    /// HIGH, 2 the rest, as `AGXAccelerator::createUMAPool`
    /// (27.3 `0xfffffe0008b67618`) keys a client's (uma.md).
    pub(crate) const fn uma_class(self) -> u8 {
        match self {
            G15Prio::Realtime => 0,
            G15Prio::High => 1,
            G15Prio::Medium | G15Prio::Low => 2,
        }
    }

    /// Whether a channel made for `self` may serve a queue of `want` once
    /// the stamp indices are all taken (channels are never freed): any but a
    /// stage-0 channel for a LOW or MEDIUM queue, whose compute kicks would
    /// run to their end. The queue then runs at the channel's priority.
    pub(crate) fn serves(self, want: G15Prio) -> bool {
        self == want || self.row() != 0 || want.row() == 0
    }

    /// The ring row of the channel's jobs: its stage, as on macOS, so the
    /// firmware's per-row checks (a row walk's end, a doorbell on a lower
    /// row mid-walk: `sub_39330`) read the counts of the stage they serve.
    pub(crate) const fn row(self) -> usize {
        self.form().0 as usize
    }
}

/// The order of a VM's compute channels' jobs against each other, on stamp
/// barriers (debugfs `asahi/g15_cl_order`, read at each compute job's ring):
/// - 0: none.
/// - 1: each compute job waits for the last job of each of its VM's other
///   compute channels, so a process's compute kicks run one at a time.
/// - 2 (the default): only a ray query runs alone. A job with a ray query
///   waits for the other channels' last jobs, and any other job for their
///   last job with a ray query.
///
/// Two compute kicks of one process at once, one of them a ray query, stop
/// the GPU: the firmware kills the ray query's slot when its context store
/// does not land, and the GCPMS poll follows (cl-kill.md). With ray queries
/// on the graphics queue's compute channel and a compute queue beside it,
/// every RT run without an order stopped and every run with 1 ran clean.
/// But 1 also waits each of the graphics queue's compute jobs for the
/// compute queue's last one, which runs beside the graphics queue's renders,
/// and that cost the compute queue more than it gained: in raster, which
/// has no ray query, 2 orders nothing. macOS keeps its long ray-query jobs
/// apart from other compute too (0.004 ms a frame beside another, in RT
/// Ultra), and runs its compute queue's jobs beside the graphics queue's
/// compute at times (0.13-0.56 ms a frame in raster).
pub(crate) static G15_CL_ORDER: AtomicU32 = AtomicU32::new(2);
/// The barriers the switch added so far (read with the switch: the proof
/// that a run's compute jobs waited for another channel's).
pub(crate) static G15_CL_ORDER_WAITS: AtomicU32 = AtomicU32::new(0);
/// The most of its VM's other compute channels a compute job waits for: a
/// queue's own, the graphics queue's and up to four of the compute family's.
pub(crate) const G15_CL_ORDER_MAX: usize = 5;
/// The most stamp barriers on other queues' jobs a command takes
/// (`queue::G15_XQ`): two channels each for two awaited jobs.
pub(crate) const G15_XQ_MAX: usize = 4;

pub(crate) struct G15ClChannel {
    /// The 0x24C0-byte state object (`_AGFIChannelState`, set up as
    /// `AGXChannel::resetChannelState` does), which a ring entry points to.
    /// The firmware keeps its cursors, the priority stage, the record
    /// slots, the stamp table and the job-slot object here.
    pub(crate) state: fw::types::GpuArray<u8>,
    /// Uncached channel memory: the last command ID (written by the
    /// firmware) and the slot capacity, mapped firmware non-cacheable as
    /// macOS maps its `UncachedFWChannelMemory` (range 7).
    pub(crate) chan_uncached: fw::types::GpuArray<u8>,
    /// The 256 record slots of 8 bytes, each the GPU VA of a job state.
    pub(crate) chan_cached: fw::types::GpuArray<u8>,
    /// The 0x38-byte job-slot object, created empty (the firmware allocates
    /// a slot on use).
    pub(crate) job_slot: fw::types::GpuArray<u8>,
    /// A compute channel's context store, which its jobs' context records
    /// point into, sized as `AGXCLChannel::init` does
    /// (`g15_ctx_store_layout`; t6034: S = 0x3C400, T = 0x2000, 0x7AC00
    /// bytes), and 0x400 more for its 1 KiB alignment. The GPU writes it: macOS maps it
    /// GPU-writable and firmware Attr2 (`newKernelResource(.., 3, 5)`), and
    /// in the firmware-only `shared` heap a write to it faulted (`UL1C`,
    /// NoAccess). The render channels have none.
    pub(crate) ctx_store: Option<fw::types::GpuArray<u8>>,
    /// The notifier list's header {0, P + 0x10, 1, P + 0x20, 0}: a BSD tail
    /// queue of the channel's jobs in flight, which the firmware walks after
    /// each job.
    pub(crate) chan_list: fw::types::GpuArray<u8>,
    /// The notifier list the firmware walks for the channel's jobs (state
    /// `+0x10`): its own `chan_list`, or the TA channel's for a render
    /// pair's 3D channel. A reset keeps it.
    pub(super) list_va: u64,
    /// The CDM preemption buffer, zeroed: the save area (register 0x1A510,
    /// Metal's `0x700 * MGPUs + 0xD80` = 0x2980 bytes) and, from
    /// `G15_CL_PREEMPT_SLOTS`, the four 8-byte slots of registers
    /// 0x1A4D0-0x1A4E8 (Metal's `beginComputePass` takes one each from its
    /// data buffers).
    pub(crate) preempt: fw::types::GpuArray<u8>,
    /// The stamp words and the completed stamp, which the completion side
    /// reads without this channel's lock (`G15Chan`).
    pub(crate) shared: Arc<G15ChanShared>,
    /// Jobs submitted so far. A job's stamp, IDs and record slot are
    /// assigned at submission, so a job built but never run leaves no gap
    /// in the stamp sequence.
    pub(crate) submitted: u32,
    /// The number of the channel's last job with a ray query, 0 for none
    /// (`G15_CL_ORDER` 2).
    pub(crate) rq_last: u32,
    /// A TA channel's: the count of its pair's 3D jobs its last job waited
    /// for (`g15_rd_pass_run`). A later TA waits for no fewer. 0 in a new
    /// pair: it counts the jobs of that 3D channel alone.
    pub(crate) ta_floor: u32,
    /// Records published so far. A render job can carry a pre-record, so
    /// this runs ahead of the job count.
    pub(crate) submitted_records: u32,
    /// The firmware's record cursor (the state's `+0x20`) as last read
    /// (`g15_ring_room`): a lower bound, as the firmware moves it forward
    /// and a reset zeroes it with `submitted_records`. Written under the
    /// rings lock.
    pub(super) passed: AtomicU32,
    /// The channel's stamp index (its slot in the firmware's job graph),
    /// one of 1..127 as `requestStampIndexForChannel` assigns them.
    pub(crate) stamp_index: u32,
    /// The allocator the stamp index returns to when the channel goes.
    pub(super) stamp_ids: Option<Arc<Mutex<G15StampIds>>>,
    /// The host stop the channel was last set up after (`G15State::reset_gen`).
    pub(super) epoch: u32,
    /// A kill command was sent on the channel: the firmware marks its
    /// job-slot object dead for good, so the channel is never reused
    /// (`g15_kill_queue`).
    pub(super) kill_unsure: bool,
    /// The queue priority the channel serves, fixed for its life: the
    /// firmware binds a channel's stage at its first registration
    /// (`sub_1E4EC`), so a pool hands a channel only to queues of its
    /// priority.
    pub(crate) prio: G15Prio,
    /// A compute queue's: its client's share has it until its jobs are done.
    held: Option<Held>,
    /// Its release's control entry, once sent (`g15_chans_release`).
    released: Option<u32>,
}

impl G15ClChannel {
    /// The jobs submitted on the channel that hold a stamp-table entry: those
    /// the firmware has not post-processed (its host stamp word). The
    /// in-order retire (the firmware word) frees no entry, and post-processing
    /// can trail it by more than the table: a job registered over a retired
    /// entry that still waits for its post-process never runs
    /// (completion.md).
    pub(super) fn in_table(&self) -> u32 {
        self.after(self.words().0)
    }

    /// Whether fewer than `n` jobs hold a stamp-table entry (`in_table`).
    /// The highest host word read so far (`G15ChanShared::seen`) answers yes
    /// with no read of the word. It is fresh on every channel: each check
    /// it cannot answer reads the word, so it never trails the jobs
    /// submitted by more than `n` and a submission (a stamp compares only
    /// within 2^23 jobs).
    pub(super) fn table_under(&self, n: u32) -> bool {
        self.after(self.shared.seen()) < n || self.in_table() < n
    }

    /// The jobs submitted after the one with stamp `done`.
    fn after(&self, done: u32) -> u32 {
        (((self.submitted << 8).wrapping_sub(done) as i32) >> 8).max(0) as u32
    }

    /// The host stamp word and the firmware's (`G15ChanShared::words`).
    pub(super) fn words(&self) -> (u32, u32) {
        self.shared.words()
    }

    /// The firmware stamp word's VA (`G15ChanShared::fw_word_va`).
    pub(crate) fn fw_word_va(&self) -> u64 {
        self.shared.fw_word_va()
    }

    /// The firmware stamp word's CPU address.
    pub(super) fn fw_word_ptr(&self) -> *mut u32 {
        self.shared.fw_word_ptr()
    }
}

/// What a channel's completion side reads and writes without the channel's
/// lock, which a submission holds through its staging: the stamp words,
/// whose memory is the channel's for its life, and the stamp of its last job
/// whose fence completed. A walk that reads an older value only says less
/// than a later one would (`G15WalkWords`).
pub(crate) struct G15ChanShared {
    /// The channel's host stamp word at +0x00, which the notifier walk
    /// writes at the end of a job's post-processing, in the firmware's
    /// non-cacheable `stamp` heap, as macOS's host stamp array: the host
    /// polls it. +0x04 is the firmware stamp word of a channel without a
    /// `fw_word`.
    pub(crate) words: fw::types::GpuArray<u8>,
    /// The firmware stamp word, which the firmware's in-order retire writes
    /// and its barrier tests read: a line of `G15State::fw_words`, mapped
    /// firmware-cached as macOS's firmware stamp page, which nothing on its
    /// host polls (`AGXAccelerator::start`, `makeFWMapping` caching 1). The
    /// retire's plain store stays in the firmware's cache, so the host's
    /// reads of this word lag without bound; the host decides on the host
    /// word, which the post-process writes after the retire. None: `words`
    /// +0x04, once `fw_words` is used up.
    pub(crate) fw_word: Option<(Arc<fw::types::GpuArray<u8>>, usize)>,
    /// The table of 128 stamp entries of 0x48 bytes, zeroed once; each job's
    /// registration rewrites its entry.
    pub(super) stamp_table: fw::types::GpuArray<u8>,
    /// The stamp of the last job whose fence completed (`g15_cl_retire`), a
    /// TA channel's with its pass's, which moves only forward but at a reset
    /// (`g15_chan_reset`). Every channel's moves, a TA channel's too, though
    /// none is read while it is one: a stamp compares only within 2^23 jobs,
    /// and a render pair can become compute channels at any time
    /// (`g15_cl_from_pair`).
    completed: AtomicU32,
    /// The highest host stamp word read (`words`, and the stamp a reset
    /// forces): a lower bound of the word, which moves only forward.
    seen: AtomicU32,
}

/// Moves `a` up to `stamp`, never back (stamps compare wrapping).
fn forward(a: &AtomicU32, stamp: u32, order: Ordering) {
    a.update(order, Ordering::Relaxed, |c| {
        if stamp.wrapping_sub(c) as i32 > 0 {
            stamp
        } else {
            c
        }
    });
}

impl G15ChanShared {
    pub(super) fn new(
        words: fw::types::GpuArray<u8>,
        fw_word: Option<(Arc<fw::types::GpuArray<u8>>, usize)>,
        stamp_table: fw::types::GpuArray<u8>,
    ) -> Result<Arc<Self>> {
        Ok(Arc::new(
            Self {
                words,
                fw_word,
                stamp_table,
                completed: AtomicU32::new(0),
                seen: AtomicU32::new(0),
            },
            GFP_KERNEL,
        )?)
    }

    /// The stamp entry of the job at `stamp`, as memory has it: the firmware
    /// keeps it in its cache (`g15_fw_flush`).
    pub(super) fn entry(&self, stamp: u32) -> *const u8 {
        let e = self
            .stamp_table
            .raw_ptr()
            .wrapping_add(0x48 * ((stamp >> 8) & 0x7F) as usize)
            .cast_const();
        crate::mem::dc_civac(e, 0x48);
        e
    }

    /// Whether the firmware, now stopped, had started the job at `stamp` (its
    /// entry's state). The entry is another job's or empty only once this one
    /// has long retired.
    pub(super) fn started(&self, stamp: u32) -> bool {
        // SAFETY: an in-bounds u32 read of the stamp entry.
        unsafe { self.entry(stamp).cast::<u32>().read_volatile() == 2 }
    }

    /// The host stamp word and the firmware's, as the firmware wrote them
    /// to memory. A firmware word in `fw_words` reads behind the firmware's
    /// (`fw_word`), never ahead of it.
    pub(super) fn words(&self) -> (u32, u32) {
        self.words_clean();
        crate::mem::sync();
        self.words_read()
    }

    /// Cleans both stamp words out of this CPU's cache, with no barrier:
    /// `words_read` after a `sync()` reads them as `words` does.
    pub(super) fn words_clean(&self) {
        crate::mem::dc_civac_nb(self.words.raw_ptr().cast_const(), 8);
        crate::mem::dc_civac_nb(self.fw_word_ptr().cast::<u8>().cast_const(), 4);
    }

    /// Both stamp words, after `words_clean` and its `sync()`.
    pub(super) fn words_read(&self) -> (u32, u32) {
        // SAFETY: in-bounds u32 reads of the channel's own stamp words.
        let (host, fw) = unsafe {
            let w = self.words.raw_ptr() as *const u32;
            (w.read_volatile(), self.fw_word_ptr().read_volatile())
        };
        forward(&self.seen, host, Ordering::Relaxed);
        (host, fw)
    }

    /// The highest host stamp word read (`words`): at most the word.
    pub(super) fn seen(&self) -> u32 {
        self.seen.load(Ordering::Relaxed)
    }

    /// The firmware stamp word's VA, which the job states, the finish
    /// records and the barriers on the channel's jobs point to.
    pub(crate) fn fw_word_va(&self) -> u64 {
        match &self.fw_word {
            Some((a, off)) => a.gpu_va().get() + *off as u64,
            None => self.words.gpu_va().get() + 4,
        }
    }

    /// The firmware stamp word's CPU address.
    pub(super) fn fw_word_ptr(&self) -> *mut u32 {
        match &self.fw_word {
            Some((a, off)) => a.raw_ptr().wrapping_add(*off).cast::<u32>(),
            None => self.words.raw_ptr().wrapping_add(4).cast::<u32>(),
        }
    }

    /// The stamp of the last job whose fence completed.
    pub(super) fn completed(&self) -> u32 {
        self.completed.load(Ordering::Acquire)
    }

    /// Moves the completed stamp up to `stamp`, never back.
    pub(super) fn complete(&self, stamp: u32) {
        forward(&self.completed, stamp, Ordering::Release);
    }

    /// Starts a new channel at `stamp` (`g15_chan_start`), its last job done:
    /// both words, written back to memory, and the host word read. The
    /// completed stamp is as old as a comparison allows for the channel's
    /// first jobs, so that one that never moves is wrong soon after.
    fn start(&self, stamp: u32) {
        // SAFETY: in-bounds u32 stores into the new channel's two stamp words.
        unsafe {
            self.words.raw_ptr().cast::<u32>().write_volatile(stamp);
            self.fw_word_ptr().write_volatile(stamp);
        }
        crate::mem::dc_civac(self.words.raw_ptr().cast_const(), 8);
        crate::mem::dc_civac(self.fw_word_ptr().cast::<u8>().cast_const(), 4);
        self.seen.store(stamp, Ordering::Relaxed);
        let age = (1u32 << 31) - (G15_CHAN_START_SHORT << 8);
        self.completed
            .store(stamp.wrapping_sub(age), Ordering::Release);
    }

    /// Sets the completed stamp after a reset of the channel, and raises the
    /// host word read to the stamp the reset wrote to it.
    fn reset(&self, stamp: u32) {
        self.completed.store(stamp, Ordering::Release);
        forward(&self.seen, stamp, Ordering::Relaxed);
    }
}

/// A channel: its state, under its lock, and what its completion side takes
/// without it (`G15ChanShared`). It derefs to the locked state.
#[pin_data]
pub(crate) struct G15Chan {
    pub(crate) shared: Arc<G15ChanShared>,
    /// Only a render pass holds two of these, its TA channel's first
    /// (`g15_rd_pass_run`).
    #[pin]
    pub(super) chan: Mutex<G15ClChannel>,
}

impl G15Chan {
    /// Whether a run may ring a job more on it: fewer than
    /// `G15_STAMP_JOBS_WAIT` are in its stamp table. Only its queue's runs
    /// ring on it, one at a time, so the room stays until the job is.
    pub(crate) fn stamp_room(&self) -> bool {
        self.lock().table_under(G15_STAMP_JOBS_WAIT)
    }
}

impl core::ops::Deref for G15Chan {
    type Target = Mutex<G15ClChannel>;

    fn deref(&self) -> &Mutex<G15ClChannel> {
        &self.chan
    }
}

/// Whether a stamp word has reached `stamp` (a signed comparison, as
/// `IOGPUEventMachine::testEvent`).
pub(super) fn reached(word: u32, stamp: u32) -> bool {
    word.wrapping_sub(stamp) as i32 >= 0
}

impl Drop for G15ClChannel {
    fn drop(&mut self) {
        if let Some(ids) = self.stamp_ids.take() {
            ids.lock().give(self.stamp_index);
        }
    }
}

/// The render pairs whose stamp indices no compute channel takes. A compute
/// queue holds its channel while it lives, idle or not, where a render queue
/// lends its pair out: with every index a compute channel's, no render pass of
/// any client would run again. Passes of more queues than there are pairs take
/// turns.
const G15_RD_PAIRS_MIN: u32 = 8;

/// The most compute channels: what [`G15_RD_PAIRS_MIN`] leaves of the 127.
pub(crate) const G15_CL_CHANS_MAX: u32 = 127 - 2 * G15_RD_PAIRS_MIN;

/// The channel stamp indices (1..127).
pub(super) struct G15StampIds {
    /// In use (bit i: index i). Index 0 is never handed out.
    used: u128,
    /// Those of compute channels.
    cl: u128,
    /// The firmware VA of the state object of each index's channel, or 0.
    pub(super) states: [u64; 128],
}

impl G15StampIds {
    pub(super) const fn new() -> Self {
        G15StampIds {
            used: 1,
            cl: 0,
            states: [0; 128],
        }
    }

    /// Whether `n` more channels may be compute channels.
    pub(super) fn cl_room(&self, n: u32) -> bool {
        self.cl.count_ones() + n <= G15_CL_CHANS_MAX
    }

    /// Whether an index is free.
    fn any_free(&self) -> bool {
        self.used != u128::MAX
    }

    /// Takes a free index for a compute channel, or `EBUSY`.
    fn take(&mut self) -> Result<u32> {
        let i = (!self.used).trailing_zeros();
        if i == u128::BITS || !self.cl_room(1) {
            return Err(EBUSY);
        }
        self.used |= 1 << i;
        self.cl |= 1 << i;
        Ok(i)
    }

    /// Takes a render pair's two free indices, or `EBUSY` and neither: with one
    /// left, each try would make the TA channel, and use up a firmware stamp
    /// line for it (`g15_fw_word_take`), before it found none for the 3D's.
    pub(super) fn take_pair(&mut self) -> Result<[u32; 2]> {
        let free = !self.used;
        let i = free.trailing_zeros();
        let rest = free & free.wrapping_sub(1);
        if rest == 0 {
            return Err(EBUSY);
        }
        let pair = [i, rest.trailing_zeros()];
        self.used |= pair.iter().fold(0u128, |m, i| m | 1 << i);
        Ok(pair)
    }

    /// Gives index `i` back.
    pub(super) fn give(&mut self, i: u32) {
        self.used &= !(1 << i);
        self.cl &= !(1 << i);
        self.states[i as usize] = 0;
    }

    /// Makes a pair's indices compute channels', or `EBUSY`.
    fn pair_to_cl(&mut self, pair: [u32; 2]) -> Result {
        if !self.cl_room(2) {
            return Err(EBUSY);
        }
        self.cl |= pair.iter().fold(0u128, |m, i| m | 1 << i);
        Ok(())
    }

    /// Makes two compute channels' indices a pair's.
    fn cl_to_pair(&mut self, pair: [u32; 2]) {
        self.cl &= !pair.iter().fold(0u128, |m, i| m | 1 << i);
    }
}

/// What a destroyed queue left with a job unfinished: a compute channel or
/// a render pair.
pub(crate) enum G15Dead {
    Cl(Arc<G15Chan>),
    Rd(G15RdChans),
}

impl G15Dead {
    /// Its channels.
    pub(super) fn chans(&self) -> impl Iterator<Item = &Arc<G15Chan>> {
        let (a, b) = match self {
            G15Dead::Cl(c) => (c, None),
            G15Dead::Rd((ta, d3)) => (ta, Some(d3)),
        };
        Iterator::chain(core::iter::once(a), b)
    }
}

/// The jobs a new channel counts as run: 0, as macOS starts one. On a debug
/// kernel, by turns 256 short of 2^23, from where its stamps are past half
/// their range, and of 2^24, where they pass zero: a channel meets either only
/// after hours of a game, and a comparison that is wrong there then shows in
/// the first minutes, as jiffies' does (`INITIAL_JIFFIES`). Multiples of the
/// 128 the firmware's sequence check counts to. Every other pair turns the
/// other way: a render queue makes its two channels one after the other.
fn g15_chan_start() -> u32 {
    static TURN: AtomicU32 = AtomicU32::new(0);
    if !cfg!(CONFIG_PROVE_LOCKING) {
        return 0;
    }
    let turn = TURN.fetch_add(1, Ordering::Relaxed);
    match (turn ^ turn >> 1) % 2 {
        0 => (1 << 23) - G15_CHAN_START_SHORT,
        _ => (1 << 24) - G15_CHAN_START_SHORT,
    }
}

/// How far short of an edge `g15_chan_start` starts: more jobs than a channel
/// has in flight.
const G15_CHAN_START_SHORT: u32 = 256;

/// The capacity of a channel's record slots.
const G15_CHAN_SLOTS: u32 = 256;

/// The offset of the four CDM preemption slots in a channel's preemption
/// buffer, past the 0x2980-byte save area.
pub(super) const G15_CL_PREEMPT_SLOTS: u64 = 0x3000;

/// A job's firmware-only records in one `job_fw` block: its stream
/// (`STREAM` bytes), then the records published ahead of its job state
/// (stamp barriers, a PM record) in slot order, each in a line of its own as
/// the heap gave each before (`LINE`, its alignment). A job takes one
/// allocation and one allocator lock for them, not one a record.
#[derive(Debug)]
pub(crate) struct G15Recs {
    block: fw::types::GpuArray<u8>,
    /// The records written ahead.
    n: u8,
}

impl G15Recs {
    /// The stream's bytes.
    const STREAM: usize = 0x400;
    /// A record's room.
    const LINE: usize = 0x80;
    /// A record's bytes.
    const REC: usize = 0x40;

    /// A block for the stream and up to `max` records, from `job_fw`; `tag`
    /// names the stream's kind for the heap's debug output.
    pub(super) fn new(
        job_fw: &mut alloc::DefaultAllocator,
        max: usize,
        tag: &[u8; 4],
    ) -> Result<Self> {
        Ok(Self {
            block: job_fw.array_empty_tagged::<u8>(Self::STREAM + max * Self::LINE, tag)?,
            n: 0,
        })
    }

    /// The stream.
    pub(super) fn stream(&self) -> W<'_> {
        W::of(&self.block).part(0, Self::STREAM)
    }

    /// The stream's VA.
    pub(super) fn stream_va(&self) -> u64 {
        va(&self.block)
    }

    /// The next record ahead, to write. EINVAL past the block's room, which
    /// its builder sized for every record the job may take.
    pub(super) fn push(&mut self) -> Result<W<'_>> {
        let off = Self::STREAM + usize::from(self.n) * Self::LINE;
        if off + Self::LINE > self.block.len() {
            return Err(EINVAL);
        }
        self.n += 1;
        W::of(&self.block).at(off).sized(Self::REC)
    }

    /// Forgets the records ahead, for a job staged again.
    pub(super) fn clear(&mut self) {
        self.n = 0;
    }

    /// The records ahead's VAs, in slot order.
    pub(super) fn ahead(&self) -> impl Iterator<Item = u64> + use<> {
        let base = va(&self.block) + Self::STREAM as u64;
        (0..u64::from(self.n)).map(move |i| base + i * Self::LINE as u64)
    }

    /// The records ahead.
    pub(super) fn len(&self) -> u32 {
        u32::from(self.n)
    }
}

/// A notifier, as a macOS command buffer holds them (`AGXCommandBuffer::init`):
/// the 0xC0-byte node the firmware lists, firmware-cached (it invalidates the
/// node at the kick and writes it back when it unlinks it), and the count of
/// kicks under it, uncached. Node: +0x00 points to the count, +0x08 the sort
/// key, +0x0C the firmware's completed count, +0x10 the flush threshold (80, as
/// macOS), +0x94 listed, +0xA8 the stale cutoff.
#[derive(Debug)]
pub(crate) struct G15Notifier {
    pub(super) node: fw::types::GpuArray<u8>,
    pub(super) count: fw::types::GpuArray<u8>,
    /// The sort key; a compute job's is taken under the ring lock when the
    /// first job under the notifier goes.
    pub(super) key: core::sync::atomic::AtomicU32,
    /// The host stop a compute notifier's first job was staged after
    /// (`G15State::reset_gen`).
    pub(super) epoch: core::sync::atomic::AtomicU32,
}

impl G15Notifier {
    /// The node and the count as before any kick, but for `kicks` to come:
    /// a pointer to the count, the key, the flush threshold, no stale cutoff.
    pub(super) fn start(&self, key: u32, kicks: u32) {
        // SAFETY: the node's own bytes, which neither the firmware nor
        // another thread uses before the first kick.
        unsafe { core::ptr::write_bytes(self.node.raw_ptr(), 0, self.node.len()) };
        let f = W::of(&self.node);
        W::of(&self.count).u32(0, kicks);
        f.u64(0, va(&self.count));
        f.u32(0x08, key);
        f.u32(0x10, 80);
        // The node is `job_fw`, write-back for the firmware, whose fills snoop:
        // no clean (`g15_rd_stage`). The kick count is `fw_nc` (Attr2, read
        // without a snoop): cleaned, with its own barrier, not the publish's:
        // a compute job's notifier is made in the submit ioctl, on another
        // CPU than its publish may run on.
        crate::mem::dc_civac(self.count.raw_ptr().cast_const(), 4);
    }

    /// Adds `n` kicks, wrapping, under the rings lock once the job will be
    /// rung. The firmware sees the node done, flushes the GPU's stores and
    /// writes the host words when its completed count meets this, so a pass
    /// joins before it is rung. It may find the node done and unlinked: its
    /// kick lists it again.
    pub(super) fn add_kicks(&self, n: u32) -> u32 {
        let c = self.count.raw_ptr().cast::<u32>();
        // SAFETY: the count's own u32, which only its queue's submit path
        // writes, one pass at a time.
        let v = unsafe {
            let v = c.read_volatile().wrapping_add(n);
            c.write_volatile(v);
            v
        };
        // Before the kick: the publish's `sync()` (render and compute alike,
        // under the rings lock) completes this.
        crate::mem::dc_civac_nb(c.cast_const().cast::<u8>(), 4);
        v
    }

    /// The kicks under the notifier so far.
    pub(super) fn kicks(&self) -> u32 {
        // SAFETY: the count's own u32.
        unsafe { self.count.raw_ptr().cast::<u32>().read_volatile() }
    }
}

#[versions(AGX)]
impl GpuManager::ver {
    /// Creates a compute channel, or fails with `EBUSY` for want of an index.
    pub(super) fn g15_cl_channel_new(&self, prio: G15Prio) -> Result<G15ClChannel> {
        let index = self.g15.stamp_ids.lock().take()?;
        self.g15_channel_new(index, true, prio)
    }

    /// Creates a channel (`AGXChannel::resetChannelState`) of index
    /// `stamp_index`, just taken, with a context store for compute.
    pub(super) fn g15_channel_new(
        &self,
        stamp_index: u32,
        compute: bool,
        prio: G15Prio,
    ) -> Result<G15ClChannel> {
        // Until the channel holds it (its `Drop` gives it back), the index
        // goes back if an allocation below fails: one lost per `ENOMEM`
        // would be lost until the reboot.
        let index = kernel::types::ScopeGuard::new(|| {
            self.g15.stamp_ids.lock().give(stamp_index);
        });
        let mut guard = self.alloc.lock();
        let preempt = guard.gpu.array_empty_tagged::<u8>(0x4000, b"PRMT")?;
        let words = guard.stamp.array_empty_tagged::<u8>(0x40, b"STWD")?;
        let fw_word = self.g15_fw_word_take();
        let chan_list = guard.fw_nc.array_empty_tagged::<u8>(0x40, b"NLST")?;
        let list_va = chan_list.gpu_va().get();
        let ctx_store = if compute {
            Some(
                guard
                    .gpu_fw_nc
                    .array_empty_tagged::<u8>(self.g15_ctx_store_size(), b"CTXS")?,
            )
        } else {
            None
        };
        let chan_uncached = guard.fw_nc.array_empty_tagged::<u8>(0x100, b"UCMN")?;
        let shared = &mut guard.shared;
        let stamp_table = shared.array_empty_tagged::<u8>(128 * 0x48, b"STMP")?;
        let ch = G15ClChannel {
            state: shared.array_empty_tagged::<u8>(0x24C0, b"STTE")?,
            chan_uncached,
            chan_cached: shared.array_empty_tagged::<u8>(G15_CHAN_SLOTS as usize * 8, b"CCMN")?,
            job_slot: shared.array_empty_tagged::<u8>(0x40, b"JSLO")?,
            ctx_store,
            chan_list,
            list_va,
            shared: G15ChanShared::new(words, fw_word, stamp_table)?,
            preempt,
            submitted: g15_chan_start(),
            ta_floor: 0,
            rq_last: 0,
            submitted_records: 0,
            passed: AtomicU32::new(0),
            stamp_index,
            stamp_ids: Some(self.g15.stamp_ids.clone()),
            epoch: self.g15.reset_gen.load(Ordering::Relaxed),
            kill_unsure: false,
            prio,
            held: None,
            released: None,
        };
        index.dismiss();
        core::mem::drop(guard);
        self.g15.stamp_ids.lock().states[stamp_index as usize] = ch.state.gpu_va().get();
        Self::g15_chan_init(&ch);
        if ch.submitted != 0 {
            ch.shared.start(ch.submitted << 8);
        }
        Self::g15_chan_own(&ch);
        Ok(ch)
    }

    /// The CDM context store's layout, as `AGXCLChannel::init` sizes it
    /// from the core slots (chip `+0x47C`, 40 on t6034) and the clusters
    /// (`+0x4A0`, 4): (S, T). A is the store's start, B = A + S, C = A + 2S,
    /// D = C + T. The firmware points the GPU at A, B and their ends A +
    /// 0x1800 * core slots (registers 0xA5C8 and 0x10090,
    /// `AGFA_Executor+0x620`); S leaves 0x40 per cluster past that end, in
    /// whole KiB. t6034: S = 0x3C400, T = 0x2000.
    pub(super) fn g15_ctx_store_layout(&self) -> (u64, u64) {
        let id = &self.dyncfg.id;
        let cores = u64::from(id.num_cores * id.num_clusters);
        let clusters = u64::from(id.num_clusters);
        (
            (0x1800 * cores + (clusters << 6) + 0x3FF) & !0x3FF,
            clusters << 11,
        )
    }

    /// The context store's bytes: `(2S + T) | 0x400`, as `AGXCLChannel::init`
    /// allocates it (D's 0x400 bytes at its end), and 0x400 more for the
    /// 1 KiB alignment of A.
    fn g15_ctx_store_size(&self) -> usize {
        let (s, t) = self.g15_ctx_store_layout();
        ((2 * s + t) | 0x400) as usize + 0x400
    }

    /// Fills a channel's buffers, new or zeroed by `g15_chan_reset`, as
    /// `AGXChannel::resetChannelState` does.
    fn g15_chan_init(ch: &G15ClChannel) {
        Self::g15_chan_stage(ch);
        let unc_va = ch.chan_uncached.gpu_va().get();
        let cached_va = ch.chan_cached.gpu_va().get();
        let stamp_va = ch.shared.stamp_table.gpu_va().get();
        let job_slot_va = ch.job_slot.gpu_va().get();
        let chan_list_va = ch.chan_list.gpu_va().get();
        let c = W::of(&ch.state);
        c.u64(0x00, unc_va); // -> uncached chan mem (capacity at +0x50)
        c.u64(0x08, cached_va); // -> record slots
        c.u64(0x10, ch.list_va); // -> notifier-list header
        c.u64(0x18, stamp_va); // -> stamp table
        c.u32(0x2C, 0xFFFFFFFF); // fresh sentinel

        c.u32(CHAN::ver.sub_level, ch.prio.form().3); // pending row 0xD + this
        c.u32(CHAN::ver.neg1, 0xFFFFFFFF);
        c.u64(CHAN::ver.job_slot, job_slot_va); // -> job-slot object
        W::of(&ch.chan_uncached).u32(0x50, G15_CHAN_SLOTS);

        // The job-slot object, empty: the firmware allocates on use. Set
        // as the kext's `AGXCommandQueue::init` (0xfffffe0008e5154c; 27.3:
        // `AGXCommandQueueReclaimableState::init` 0xfffffe0008b84bec, the
        // same values at `CHAN`'s places) and the firmware's own reset
        // (`sub_263C0`) leave it. +0x22 0xFF is
        // "no TGMEM slot": `AGFA_TGMEMAllocSlot` takes a slot only for
        // 0xFF and counts any other value as one already held, so at 0 a
        // new channel's first job joined slot 0 without its mask bit and
        // overwrote the slot's job index; the tick then reclaimed that
        // index under the held slot and faulted on its NULL job-table
        // entry (`AGFA_BackgroundTick+0x6c8`, EGL at 8 jobs, 2026-11-10).
        // The role weight is `AGXShared::init`'s byte at +0x100 (27.3:
        // +0x120, 0xfffffe0008bfa624), 2 in both.
        let p = W::of(&ch.job_slot);
        p.u8(0, 0xFF); // +0x00 no job-table slot
        p.u8(1, 0xFF); // +0x01 no job index
        p.u8(5, 1); // +0x05
        p.u8(CHAN::ver.tgmem, 0xFF); // +0x22 (27.2: +0x33) no TGMEM slot
        p.u32(CHAN::ver.slot_zero, 0); // +0x23 (27.2: +0x22)
        p.u8(CHAN::ver.slot_byte, 2); // +0x27 (27.2: +0x26) the role weight

        // The notifier list's header, empty. The insert reads
        // *(*(P[1] + 8)), so P[1] = Q with *(Q + 8) = R and *R = 0.
        let n = W::of(&ch.chan_list);
        n.u64(0, 0); // +0x00 P[0] head = fresh
        n.u64(8, chan_list_va + 0x10); // +0x08 P[1] = Q

        // +0x10: non-zero makes every walk take every listed notifier: a
        // flush, the host words and an event for each job as it ends
        // (`sub_2749C`). macOS sets it on OpenGL queues alone
        // (`AGXTimeStampQueue::setUpdateMode`); a Metal queue's walk stops
        // at the first notifier neither done nor due. +0x14 non-zero
        // would skip the walk.
        n.u64(16, 0);
        n.u64(24, chan_list_va + 0x20); // +0x18 P[3] = R
        n.u64(32, 0); // +0x20 *R = 0 (the walk stops)

        // The firmware reads the header and the uncached channel memory
        // (`fw_nc`, its capacity at +0x50, where it later writes its last
        // command ID) from memory, not this CPU's cache; the stamp words'
        // zero fill goes back before the first job can complete over it.
        crate::mem::dc_civac(ch.chan_list.raw_ptr().cast_const(), 0x40);
        crate::mem::dc_civac(ch.chan_uncached.raw_ptr().cast_const(), 0x100);
        crate::mem::dc_civac(ch.shared.words.raw_ptr().cast_const(), 8);
        crate::mem::dc_civac(ch.fw_word_ptr().cast::<u8>().cast_const(), 4);
        crate::mem::dc_civac(ch.job_slot.raw_ptr().cast_const(), 0x38);
    }

    /// Sets a channel up again after a host stop, whose rebuild made the
    /// firmware forget every channel (`AGXChannel::resetChannelState`): the
    /// state object, the record slots, the stamp table, the job-slot object
    /// and the notifier list as at creation, the cursors at 0. Its jobs are
    /// complete: both stamp words go to the last job's stamp, as IOGPU's
    /// `forceCompleteAllStamps` does. The owner stays.
    pub(super) fn g15_chan_reset(&self, ch: &mut G15ClChannel) {
        let pid_at = ch.state.raw_ptr().wrapping_add(CHAN::ver.pid).cast::<u32>();
        // SAFETY: an in-bounds u32 read of the channel's state block.
        let pid = unsafe { pid_at.read_volatile() };
        let bufs = [
            &ch.state,
            &ch.chan_uncached,
            &ch.chan_cached,
            &ch.shared.stamp_table,
            &ch.job_slot,
            &ch.chan_list,
        ];
        for a in bufs {
            // SAFETY: each buffer is the channel's own, `len()` bytes long.
            unsafe { core::ptr::write_bytes(a.raw_ptr(), 0, a.len()) };
        }
        Self::g15_chan_init(ch);
        let stamp = ch.submitted << 8;
        // The firmware cleans and invalidates its whole data cache before it
        // stops (`sub_FFFFFC0000007754` 0x86b4 or 0x8978, the two ways to
        // the stop's flag) and again at the host's resume (0x8a60, 0x8bfc),
        // so it reads a firmware-cached word as written here; a channel set
        // up again lazily was idle at the stop, its word already at the
        // stamp in memory. A stamp barrier on a stamp up to the one forced
        // here then passes at once; the host makes none, as the completed
        // stamp, set to it below, already reaches it.
        // SAFETY: in-bounds u32 stores into the channel's state block and
        // its two stamp words.
        unsafe {
            pid_at.write_volatile(pid);
            ch.shared
                .words
                .raw_ptr()
                .cast::<u32>()
                .write_volatile(stamp);
            ch.fw_word_ptr().write_volatile(stamp);
        }
        for a in bufs {
            crate::mem::dc_civac(a.raw_ptr().cast_const(), a.len());
        }
        crate::mem::dc_civac(ch.shared.words.raw_ptr().cast_const(), 8);
        crate::mem::dc_civac(ch.fw_word_ptr().cast::<u8>().cast_const(), 4);
        ch.shared.reset(stamp);
        ch.submitted_records = 0;
        ch.passed.store(0, Ordering::Relaxed);
        ch.epoch = self.g15.reset_gen.load(Ordering::Relaxed);
    }

    /// Takes a firmware stamp word line no channel had (`G15State::fw_words`),
    /// or None once they are used up. A line is never handed out again: a
    /// freed channel's line can stay in the firmware's cache with its last
    /// stamp, which a new channel's first barriers would take as met.
    fn g15_fw_word_take(&self) -> Option<(Arc<fw::types::GpuArray<u8>>, usize)> {
        let i = self.g15.fw_words_next.fetch_add(1, Ordering::Relaxed) as usize;
        let off = i * G15_FW_WORD_STRIDE;
        if off + 4 <= self.g15.fw_words.len() {
            return Some((self.g15.fw_words.clone(), off));
        }
        // Back to where it stood, so the count cannot wrap.
        self.g15.fw_words_next.fetch_sub(1, Ordering::Relaxed);
        if self.g15.fw_words_attr2.fetch_add(1, Ordering::Relaxed) == 0 {
            dev_warn!(
                self.dev.as_ref(),
                "G15: the {} firmware stamp words are used up: new channels' words are uncached\n",
                G15_FW_WORDS
            );
        }
        None
    }

    /// Sets `ch` up again if a host stop came since it last was.
    pub(super) fn g15_chan_fresh(&self, ch: &mut G15ClChannel) {
        // Acquired, as in `g15_track`: a new generation brings its restart's
        // flag, which the staging checks next.
        if ch.epoch != self.g15.reset_gen.load(Ordering::Acquire) {
            self.g15_chan_reset(ch);
        }
    }

    /// The most recent kept compute channel whose priority `ok` takes. A
    /// pooled channel is idle, so its lock is free but for a moment:
    /// `try_lock` under the pool's lock.
    fn g15_cl_pooled(&self, ok: impl Fn(G15Prio) -> bool) -> Option<Arc<G15Chan>> {
        let mut pool = self.g15.free_chans.lock();
        let i = (0..pool.len())
            .rev()
            .find(|&i| pool[i].try_lock().is_some_and(|c| ok(c.prio)))?;
        pool.remove(i).ok()
    }

    /// A channel of priority `prio` for a queue of `client`'s, within its
    /// share: over that, as with none to be had, it waits up to
    /// `G15_CL_WAIT_MS` for one of the client's queues to go.
    pub(crate) fn g15_cl_channel_get(
        &self,
        prio: G15Prio,
        client: Option<&Arc<Client>>,
    ) -> Result<Arc<G15Chan>> {
        let start = Instant::<Monotonic>::now();
        let held = loop {
            match Held::new(client, Pool::Channels, 1) {
                Err(e) if e == EBUSY && start.elapsed() < Delta::from_millis(G15_CL_WAIT_MS) => {
                    kernel::time::delay::fsleep(Delta::from_millis(2));
                }
                r => break r?,
            }
        };
        let ch = self.g15_cl_channel_find(prio, start)?;
        ch.lock().held = Some(held);
        Ok(ch)
    }

    /// A channel of priority `prio` for a queue: a destroyed queue's (the
    /// most recent of that priority), else a new one, else one of an idle
    /// render pair of that priority (`g15_cl_from_pair`), else, with every
    /// stamp index taken, a kept channel or idle pair of another priority
    /// that may serve it (`G15Prio::serves`). With none of them, the
    /// submission waits up to `G15_CL_WAIT_MS` from `start`, in line for a pair
    /// (`G15Line`) while the compute channels have less than their share.
    fn g15_cl_channel_find(
        &self,
        prio: G15Prio,
        start: Instant<Monotonic>,
    ) -> Result<Arc<G15Chan>> {
        let mut place = None;
        loop {
            if let Some(ch) = self.g15_cl_pooled(|p| p == prio) {
                Self::g15_chan_own(&ch.lock());
                return Ok(ch);
            }
            match self.g15_cl_channel_new(prio) {
                Ok(ch) => {
                    let shared = ch.shared.clone();
                    return Arc::pin_init(
                        pin_init!(G15Chan {
                            shared,
                            chan <- new_mutex!(ch, "g15_chan"),
                        }),
                        GFP_KERNEL,
                    );
                }
                Err(e) if e == EBUSY => {}
                Err(e) => return Err(e),
            }
            // A pair only in its turn.
            let first = self.g15.line.first(place.as_ref(), prio);
            let pair = |any: bool| {
                if !first {
                    return Err(EBUSY);
                }
                self.g15_cl_from_pair(|p| p == prio || (any && p.serves(prio)))
            };
            let r = match pair(false) {
                Err(e) if e == EBUSY => match self.g15_cl_pooled(|p| p.serves(prio)) {
                    Some(ch) => {
                        Self::g15_chan_own(&ch.lock());
                        Ok(ch)
                    }
                    None => pair(true),
                },
                r => r,
            };
            match r {
                Err(e) if e == EBUSY && start.elapsed() < Delta::from_millis(G15_CL_WAIT_MS) => {
                    // Out of the line once others took the last of the
                    // share: it could take no pair, and holds up those behind.
                    if !self.g15.stamp_ids.lock().cl_room(2) {
                        place = None;
                    } else if place.is_none() {
                        place = self.g15.line.join(prio, None).ok();
                    }
                    self.g15_release_unfit(prio, true);
                    kernel::time::delay::fsleep(Delta::from_millis(2));
                }
                r => return r,
            }
        }
    }

    /// Points the 3D channel `d3` at `list_va`, its notifier list's header:
    /// its TA channel's in a render pair (`g15_rd_chans_new`), else its own.
    /// Only while the firmware has no job on it.
    pub(super) fn g15_chan_list(d3: &Arc<G15Chan>, ta: Option<&Arc<G15Chan>>) {
        let shared = ta.map(|ta| ta.lock().chan_list.gpu_va().get());
        let mut ch = d3.lock();
        ch.list_va = shared.unwrap_or_else(|| ch.chan_list.gpu_va().get());
        let at = ch.state.raw_ptr().wrapping_add(0x10);
        // SAFETY: +0x10, the notifier-list header's VA, is an in-bounds
        // u64 of the channel's own state block.
        unsafe { at.cast::<u64>().write_volatile(ch.list_va) };
        crate::mem::dc_civac(at.cast_const(), 8);
    }

    /// The stamp indices of a pair.
    fn g15_pair_ids(ta: &Arc<G15Chan>, d3: &Arc<G15Chan>) -> [u32; 2] {
        [ta, d3].map(|c| c.lock().stamp_index)
    }

    /// With no stamp index left for a new render pair, two kept compute
    /// channels (destroyed queues') of one priority become one, the reverse of
    /// `g15_cl_from_pair`: the 3D channel takes the TA channel's notifier
    /// list, as a new pair's. Their context stores stay with them, unused.
    /// Without this, the channels a burst of compute queues left were never
    /// a render pass's again.
    pub(super) fn g15_rd_from_cl(&self, ok: impl Fn(G15Prio) -> bool) -> Option<G15RdChans> {
        let (ta, d3) = {
            let mut pool = self.g15.free_chans.lock();
            // As `g15_cl_pooled`; a list changes hands only once the last
            // job is post-processed.
            let prio = |c: &Arc<G15Chan>| {
                c.try_lock()
                    .filter(|c| self.g15_chan_drained(c))
                    .map(|c| c.prio)
            };
            let (i, j) = (0..pool.len()).find_map(|i| {
                let p = prio(&pool[i]).filter(|&p| ok(p))?;
                let j = (i + 1..pool.len()).find(|&j| prio(&pool[j]) == Some(p))?;
                Some((i, j))
            })?;
            // The later one first: `i` stays its index.
            let d3 = pool.swap_remove(j);
            (pool.swap_remove(i), d3)
        };
        Self::g15_chan_list(&d3, Some(&ta));
        // A job number of the 3D channel it was paired with before, if any.
        ta.lock().ta_floor = 0;
        self.g15
            .stamp_ids
            .lock()
            .cl_to_pair(Self::g15_pair_ids(&ta, &d3));
        Some((ta, d3))
    }

    /// With no stamp index left for a new compute channel, an idle render
    /// pair (a destroyed queue's or an idle queue's, `g15_rd_steal`) becomes
    /// two compute channels: the TA channel for the caller, the 3D
    /// one for the pool. A compute channel differs only by its context
    /// store, which the host alone uses, and its notifier list: the 3D
    /// channel goes back to its own (`g15_chan_init` set it up), as a host
    /// stop's reset of either channel (`g15_chan_reset`, lazily, at its
    /// queue's next job) would wipe a shared list under the other's job.
    /// The pair is idle, so neither list holds a notifier. Without this, the
    /// render pairs a burst of render queues left took every index, and
    /// compute queues failed with `EBUSY`.
    fn g15_cl_from_pair(&self, ok: impl Fn(G15Prio) -> bool + Copy) -> Result<Arc<G15Chan>> {
        if !self.g15.stamp_ids.lock().cl_room(2) {
            return Err(EBUSY);
        }
        // A pair is pooled once its firmware stamps are done; its 3D channel
        // leaves the shared list only once the last pass is post-processed.
        let pooled = {
            let mut pool = self.g15.free_rd_chans.lock();
            pool.iter()
                .position(|(ta, d3)| {
                    ta.try_lock().is_some_and(|c| ok(c.prio)) && self.g15_chans_drained([ta, d3])
                })
                .map(|i| pool.swap_remove(i))
        };
        let (ta, d3) = pooled.or_else(|| self.g15_rd_steal(ok)).ok_or(EBUSY)?;
        let stores = || -> Result {
            for c in [&ta, &d3] {
                let mut ch = c.lock();
                if ch.ctx_store.is_none() {
                    ch.ctx_store = Some(
                        self.alloc
                            .lock()
                            .gpu_fw_nc
                            .array_empty_tagged::<u8>(self.g15_ctx_store_size(), b"CTXS")?,
                    );
                }
            }
            Ok(())
        };
        // On an error the pair goes back whole: a channel is never freed.
        let ids = Self::g15_pair_ids(&ta, &d3);
        if let Err(e) = stores().and_then(|()| self.g15.stamp_ids.lock().pair_to_cl(ids)) {
            self.g15_rd_chans_keep((ta, d3));
            return Err(e);
        }
        Self::g15_chan_list(&d3, None);
        {
            let mut pool = self.g15.free_chans.lock();
            if pool.reserve(1, GFP_KERNEL).is_err() {
                core::mem::drop(pool);
                Self::g15_chan_list(&d3, Some(&ta));
                self.g15.stamp_ids.lock().cl_to_pair(ids);
                self.g15_rd_chans_keep((ta, d3));
                return Err(ENOMEM);
            }
            let _ = pool.push(d3, GFP_KERNEL);
        }
        Self::g15_chan_own(&ta.lock());
        Ok(ta)
    }

    /// Sets the channel's priority form (`AGXArmFirmware::setChannelPriority`)
    /// for its queue's priority (`G15Prio::form`); the sub-level is set with
    /// the rest of the state (`g15_chan_init`). `resetChannelState` leaves
    /// +0x30 = 4, which no executor stage runs. The firmware's 1 ms tick
    /// stores the CL slots of the queues over their share and kicks them
    /// again, except at stage 0 (`HIGH`, `REALTIME`), where a compute kick
    /// runs to its end and every other client's work waits behind it: the ioctl
    /// gives stage 0 only to a privileged process. The stores stop the GPU
    /// unless each client's compute pool is marked shared (`G15Uma::new`).
    /// 27.2's tick bills only with PB +0x62 (QoS billing) set, as the driver
    /// and macOS set it.
    fn g15_chan_stage(ch: &G15ClChannel) {
        let (stage, mask, flag, _) = ch.prio.form();
        // 27.2 copies the stage to +0x34 and widens the flag (+0x40) to a
        // u64, whose high half is the sub-level, written after.
        let c = W::of(&ch.state);
        c.u32(0x30, stage);
        c.u32(0x34, stage);
        c.u64(0x38, mask);
        c.u64(0x40, u64::from(flag));
    }

    /// Makes the current process the channel's owner.
    pub(super) fn g15_chan_own(ch: &G15ClChannel) {
        Self::g15_chan_owner(ch, kernel::current!().group_leader().pid() as u32);
    }

    /// Makes `pid` the channel's owner (state +0x50, 27.2: +0x4C): the
    /// firmware copies it into its job table and reports it with a
    /// recovery's guilty job.
    pub(super) fn g15_chan_owner(ch: &G15ClChannel, pid: u32) {
        // SAFETY: an in-bounds u32 store into the channel's state block.
        unsafe {
            ch.state
                .raw_ptr()
                .add(CHAN::ver.pid)
                .cast::<u32>()
                .write_volatile(pid);
        }
    }

    /// The channel's owner, as `g15_chan_owner` set it.
    pub(super) fn g15_chan_pid(ch: &G15ClChannel) -> u32 {
        // SAFETY: an in-bounds u32 read of the channel's state block.
        unsafe {
            ch.state
                .raw_ptr()
                .add(CHAN::ver.pid)
                .cast::<u32>()
                .read_volatile()
        }
    }

    /// Whether the firmware has retired every job submitted on `c`: either
    /// stamp word has reached the last job's stamp. The firmware stamps a
    /// job at its in-order retire, before it post-processes the job and
    /// writes the host stamp; a firmware-cached firmware word reaches memory
    /// late, so the host word decides. The analog of macOS's
    /// `AGXChannel::complete`, which waits for the post-process's completed
    /// command ID; that the host word comes with it for TA and 3D jobs is
    /// inferred. Only an idle channel may serve another queue.
    pub(super) fn g15_chan_idle(c: &G15ClChannel) -> bool {
        let (h, f) = c.words();
        let last = c.submitted << 8;
        reached(h, last) || reached(f, last)
    }

    /// Retires the set-aside channels whose last job has finished since
    /// (`g15_chans_retire`).
    pub(super) fn g15_reclaim_dead(&self) {
        let mut idle = KVec::new();
        {
            let mut dead = self.g15.dead_chans.lock();
            let mut i = 0;
            while i < dead.len() {
                if !dead[i].0.chans().all(|c| Self::g15_chan_idle(&c.lock())) {
                    i += 1;
                } else if idle.reserve(1, GFP_KERNEL).is_err() {
                    break;
                } else {
                    let _ = idle.push(dead.swap_remove(i).0, GFP_KERNEL);
                }
            }
        }
        for d in idle {
            self.g15_chans_retire(d);
        }
        // A channel is released once its last job is post-processed, and
        // goes once the firmware has consumed the release. None is sent from
        // a suspend to RAM's idle to its end.
        let mut rel = self.g15.releasing.lock();
        let quiet = self.g15.ctl_quiet.load(Ordering::Relaxed);
        let mut i = 0;
        while i < rel.len() {
            let (d, end) = &mut rel[i];
            match end {
                None if !quiet && d.chans().all(|c| self.g15_chan_drained(&c.lock())) => {
                    // 27.2: a killed channel waits until every kill sent has
                    // posted its event, as the firmware's worker writes the
                    // job-slot object until then (`g15_kill_queue`). The
                    // worker takes its batch in order and a host stop leaves
                    // it pending (only the worker and the firmware's init
                    // clear it: `sub_FFFFFC000003D504` 0x3d6f8,
                    // `AGFA_InitDataGrab` 0x3356c).
                    let kills = self.g15.kills.lock();
                    if d.chans()
                        .any(|c| kills.iter().any(|(_, k)| Arc::ptr_eq(k, c)))
                    {
                        i += 1;
                        continue;
                    }
                    drop(kills);
                    // A stopped or restarting firmware drops new entries
                    // (`g15_fw_flush`): the release waits until it runs
                    // again, or until the host stop that makes it needless.
                    // A killed job's error is in the event ring before the
                    // stamps that drained its channel: its answer, which names
                    // the channel's state, goes in ahead of the release.
                    if self.g15_fw_stopped() || self.g15_chan_errs_owed() {
                        i += 1;
                        continue;
                    }
                    match self.g15_chans_release(d) {
                        Ok(e) => {
                            *end = Some(e);
                            self.g15.perf.chans_released.fetch_add(1, Ordering::Relaxed);
                        }
                        // The control ring is full: at a later pass.
                        Err(e) if e == EBUSY => {}
                        Err(e) => {
                            dev_err!(self.dev.as_ref(), "G15: a channel release failed ({e:?})\n");
                            // The firmware may still map the channel: never
                            // free it.
                            core::mem::forget(rel.swap_remove(i).0);
                            continue;
                        }
                    }
                    i += 1;
                }
                Some(e) if self.g15_ctl_consumed(*e) => {
                    drop(rel.swap_remove(i));
                    self.g15.perf.chans_freed.fetch_add(1, Ordering::Relaxed);
                }
                _ => i += 1,
            }
        }
    }

    /// Ends a destroyed queue's idle channels. With `asahi.g15_chan_release=1`
    /// each is released to the firmware once its last job is post-processed,
    /// as the kext's `AGXCommandQueue::free` does, and freed once the
    /// firmware has consumed the release (the kext waits for it); otherwise
    /// they go back to their pools for reuse.
    pub(super) fn g15_chans_retire(&self, d: G15Dead) {
        for c in d.chans() {
            c.lock().held = None;
        }
        // 27.2: a killed channel's job-slot object stays dead
        // (`g15_kill_queue`): it is released, never kept.
        let keep = crate::module_parameters::g15_chan_release.value() == 0
            && !d.chans().any(|c| c.lock().kill_unsure);
        if keep {
            match d {
                G15Dead::Cl(ch) => self.g15_cl_chan_keep(ch),
                G15Dead::Rd(pair) => self.g15_rd_chans_keep(pair),
            }
            return;
        }
        self.g15_release_soon(d);
    }

    /// Has the poller release `d` once it is drained, and free it
    /// (`g15_reclaim_dead`).
    fn g15_release_soon(&self, d: G15Dead) {
        let mut rel = self.g15.releasing.lock();
        if rel.reserve(1, GFP_KERNEL).is_err() {
            dev_err!(self.dev.as_ref(), "G15: cannot keep a released channel\n");
            core::mem::forget(d);
            return;
        }
        let _ = rel.push((d, None), GFP_KERNEL);
    }

    /// For a queue of priority `want` that found no channel and no stamp
    /// index: a destroyed queue's kept channel that cannot serve it
    /// (`G15Prio::serves`: a stage-0 one) is released, and its index makes one
    /// that can. A pair is taken first, but for a `compute` channel only within
    /// the share, as its indices are of no use to it otherwise; and a render
    /// queue has a compute channel released only if that makes two free
    /// indices. A live queue keeps its own, but for a pair it lost already for
    /// its parameter buffer's ID (`g15_rd_res_take`). One at a time: none while
    /// one is on its way, but for a killed one, which can wait long for its
    /// kill's event.
    ///
    /// Another queue's barrier may still name the channel's last stamps. They
    /// are met by its firmware word, whose line no other channel gets
    /// (`g15_fw_word_take`); one without a line is freed with the word, and
    /// stays.
    pub(super) fn g15_release_unfit(&self, want: G15Prio, compute: bool) {
        let killed = |d: &G15Dead| d.chans().any(|c| c.lock().kill_unsure);
        if self.g15.releasing.lock().iter().all(|(d, _)| killed(d)) {
            let (pairs, alone) = {
                let ids = self.g15.stamp_ids.lock();
                (!compute || ids.cl_room(1), compute || ids.any_free())
            };
            let unfit = |c: &Arc<G15Chan>| {
                c.try_lock().is_some_and(|c| {
                    !c.prio.serves(want) && c.shared.fw_word.is_some() && self.g15_chan_drained(&c)
                })
            };
            let pair = || {
                let mut pool = self.g15.free_rd_chans.lock();
                let i = pool.iter().position(|(ta, d3)| unfit(ta) && unfit(d3))?;
                Some(G15Dead::Rd(pool.swap_remove(i)))
            };
            let chan = || {
                let mut pool = self.g15.free_chans.lock();
                let i = pool.iter().position(unfit)?;
                (alone || pool[i + 1..].iter().any(unfit)).then(|| G15Dead::Cl(pool.swap_remove(i)))
            };
            let Some(d) = pairs.then(pair).flatten().or_else(chan) else {
                return;
            };
            self.g15_release_soon(d);
        }
        self.g15_kick(true);
    }

    /// Whether the firmware has post-processed every job submitted on `c`
    /// (its host word at the last job's stamp): until then its notifier walk
    /// reads the channel's tables. A channel set up before the last host
    /// stop counts as drained, as the restart forgot its jobs.
    fn g15_chan_drained(&self, c: &G15ClChannel) -> bool {
        c.epoch != self.g15.reset_gen.load(Ordering::Relaxed)
            || self.g15_cl_host_done(c, c.submitted << 8)
    }

    /// Whether every one of `chans` is drained (`g15_chan_drained`).
    pub(super) fn g15_chans_drained(&self, chans: [&Arc<G15Chan>; 2]) -> bool {
        chans.iter().all(|c| self.g15_chan_drained(&c.lock()))
    }

    /// Releases each of `d`'s channels; returns the control ring's write
    /// index past the last release, for `g15_ctl_consumed`. After `EBUSY` it
    /// goes on where it was: a second release of one could free an index that
    /// another channel has by then.
    fn g15_chans_release(&self, d: &G15Dead) -> Result<Option<u32>> {
        let mut end = None;
        for c in d.chans() {
            let mut c = c.lock();
            if c.released.is_none() {
                c.released = self.g15_chan_release(&c)?;
            }
            end = c.released.or(end);
        }
        Ok(end)
    }

    /// Releases the firmware's hold on `ch` (device control 0x13, 14.8.3:
    /// 0x11; the kext's `submitReleaseResource`): it frees the job index and the job-table
    /// slot its job-slot object names, as the firmware still maps them to
    /// it. Returns the control ring's write index past the command, or None
    /// for a channel set up before the last host stop, which needs none:
    /// the firmware's restart forgot its tables.
    fn g15_chan_release(&self, ch: &G15ClChannel) -> Result<Option<u32>> {
        if ch.epoch != self.g15.reset_gen.load(Ordering::Relaxed) {
            return Ok(None);
        }
        let p = ch.job_slot.raw_ptr();
        crate::mem::dc_civac(p.cast_const(), 0x38);
        // SAFETY: in-bounds byte reads of the 0x38-byte job-slot object.
        let b = |off: usize| u32::from(unsafe { p.add(off).read_volatile() });
        let va = ch.job_slot.gpu_va().get();
        let mut w = [0u32; CTL::ver.words];
        w[0] = CTL::ver.release;
        // +0x08 its slot byte (+0x27, 27.2: +0x26), +0x09 the job-table
        // slot, +0x0A the job index, +0x0B its +0x04; +0x0C its VA.
        w[2] = b(CHAN::ver.slot_byte) | b(0x00) << 8 | b(0x01) << 16 | b(0x04) << 24;
        w[3] = va as u32;
        w[4] = (va >> 32) as u32;
        Ok(Some(self.g15_ctl_send(&w)?))
    }

    /// Cleans and invalidates the firmware's whole data cache, and waits
    /// until the firmware has done it (`G15_RING_WAIT_MS` at most): device
    /// control 0x13 (14.8.3: 0x11) naming no job-table slot nor job index (0xff) releases
    /// nothing, and the firmware ends every 0x13 with
    /// `arm_do_whole_dcache(1, 1)` (`AGFA_ChannelConsumer+0x1198`), as M1's
    /// `DestroyContext` with no context.
    pub(crate) fn g15_fw_flush(&self) -> Result {
        let epoch = self.g15.reset_gen.load(Ordering::Acquire);
        let (end, late) = self.g15_fw_flush_send()?;
        let start = Instant::<Monotonic>::now();
        loop {
            let consumed = self.g15_ctl_consumed(Some(end));
            // The restart after a host stop skips the ring's entries, from the
            // new generation on: read after the ring's index, it tells.
            core::sync::atomic::fence(Ordering::Acquire);
            let skipped = self.g15.reset_gen.load(Ordering::Relaxed) != epoch;
            if consumed && !skipped {
                if late {
                    return Err(EBUSY);
                }
                break;
            }
            // As `g15_ctl_send` with the firmware stopped: tried again after it.
            if skipped || self.g15_fw_stopped() {
                return Err(EBUSY);
            }
            if start.elapsed() >= Delta::from_millis(G15_RING_WAIT_MS) {
                return Err(ETIMEDOUT);
            }
            // The poller, which rings again, may be the one that waits here.
            if self.g15.ctl_unrung.swap(false, Ordering::Relaxed) {
                self.g15_ctl_ring();
            }
            kernel::time::delay::fsleep(Delta::from_micros(50));
        }
        self.g15.perf.fw_flushes.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    /// Sends the command of `g15_fw_flush` and returns its entry, for
    /// `g15_ctl_consumed`, and whether a late restart may skip it
    /// (`g15_restart_late`): consumed, it is then no proof of a flush, and
    /// another is to be sent.
    pub(super) fn g15_fw_flush_send(&self) -> Result<FlushSent> {
        // A stopped or restarting firmware drops new entries.
        if self.g15_fw_stopped() {
            return Err(EBUSY);
        }
        let mut w = [0u32; CTL::ver.words];
        w[0] = CTL::ver.release;
        w[2] = 0xff << 8 | 0xff << 16;
        // Before the send: the restart's end may come right after it.
        let late = self.g15_restart_late();
        Ok((self.g15_ctl_send(&w)?, late))
    }

    /// Ends the jobs still running on a destroyed queue's channels, its
    /// compute channel `cl` and its render queue `rd`'s TA and 3D channels,
    /// as macOS 27.2 ends a dead process's 250 ms after it died (device
    /// control 0x29). Returns the commands sent; with `asahi.g15_kill=0`,
    /// none.
    ///
    /// The firmware reads its job table at the index with no check, so a
    /// command goes only for a channel set up since the last host stop,
    /// before its release (the queue still holds it) and once the firmware
    /// has set its index. This waits until it has consumed the commands
    /// (`G15_RING_WAIT_MS` at most; past that the firmware's consumer is
    /// stuck), and a killed channel is never reused (`kill_unsure`).
    ///
    /// The command (0x29, `processExitTimeoutHandler` 0xfffffe0008b7a9f0)
    /// is {+0x04 the job-slot object's FW VA, +0x0C a cookie, which event 0xC
    /// returns at +0x04}. The firmware's worker sets the object's +0x34
    /// (`sub_FFFFFC000003D504`, 0x3d620), asks for a context store (reason
    /// 0xC) of the channel's jobs on the GPU and posts the event; the context record of every later job on
    /// a stamp index bound to the object reads +0x34 through the job table
    /// and ends the job as stale (`sub_FFFFFC0000018070` 0x191d4 TA, 0x19460
    /// 3D, 0x1a490 CL), and the scheduler's gate holds no stale job
    /// (`sub_FFFFFC0000017BA0`). Only the firmware's own reclaim of the job
    /// index clears +0x34 (`sub_FFFFFC0000015318`), so a killed channel
    /// keeps `kill_unsure` and is released and freed, never reused
    /// (`g15_chans_retire`), once every kill sent has posted its event: the
    /// worker waits while the firmware is busy (its state bits 0x78), and
    /// would otherwise write a freed object (`g15_reclaim_dead`).
    pub(crate) fn g15_kill_queue(
        &self,
        cl: Option<&Arc<G15Chan>>,
        rd: Option<&Arc<Mutex<G15RdQueue>>>,
    ) -> u32 {
        if crate::module_parameters::g15_kill.value() == 0 || self.g15_fw_stopped() {
            return 0;
        }
        let mut chans: KVec<Arc<G15Chan>> = KVec::new();
        if chans.reserve(3, GFP_KERNEL).is_err() {
            return 0;
        }
        if let Some(c) = cl {
            let _ = chans.push(c.clone(), GFP_KERNEL);
        }
        if let Some(rd) = rd {
            // Off the live queues first, and dead, as `g15_rd_queue_put`
            // leaves it: another queue short of a pair would otherwise steal
            // this one's idle pair (`g15_rd_steal`) with the command in
            // flight, whose firmware then marks the pair's job-slot objects
            // dead under the thief's jobs, which end as stale without
            // running.
            self.g15_rd_dead(rd);
            if let Some(r) = rd.lock().res.as_ref() {
                let _ = chans.push(r.ta.clone(), GFP_KERNEL);
                let _ = chans.push(r.d3.clone(), GFP_KERNEL);
            }
        }
        // The channels with a job unfinished, which alone get the command:
        // an idle one has nothing to end.
        let mut busy = [false; 3];
        {
            let pending = self.g15_pending();
            for (c, b) in chans.iter().zip(busy.iter_mut()) {
                *b = pending.iter().any(|p| {
                    !p.signaled
                        && (Arc::ptr_eq(&p.chan, c)
                            || p.ta.as_ref().is_some_and(|(t, _)| Arc::ptr_eq(t, c)))
                });
            }
        }
        if !busy.contains(&true) {
            return 0;
        }
        let mut sent = 0;
        let mut end = None;
        for (c, _) in chans.iter().zip(busy).filter(|&(_, b)| b) {
            let mut ch = c.lock();
            // The kill's event may come as soon as it is sent, and finds it
            // in the list, whose order is the ring's: held over the send.
            let mut kills = self.g15.kills.lock();
            if kills.reserve(1, GFP_KERNEL).is_err() {
                break;
            }
            // A host stop moves the generation under this lock
            // (`g15_host_reinit`): past it the object names no job index, or
            // one of before the stop, and the restart fails the job itself.
            let _rings = self.g15.rings.lock();
            if ch.epoch != self.g15.reset_gen.load(Ordering::Relaxed) {
                continue;
            }
            let p = ch.job_slot.raw_ptr();
            crate::mem::dc_civac(p.cast_const(), 0x38);
            // SAFETY: an in-bounds byte read of the 0x38-byte job-slot object.
            let index = unsafe { p.add(0x01).read_volatile() };
            if index == 0xff {
                continue;
            }
            ch.kill_unsure = true;
            let cookie = self.g15.perf.kills_sent.load(Ordering::Relaxed);
            let mut b = [0u8; CTL::ver.entry];
            {
                b[0..4].copy_from_slice(&0x29u32.to_le_bytes());
                b[4..12].copy_from_slice(&ch.job_slot.gpu_va().get().to_le_bytes());
                b[12..20].copy_from_slice(&cookie.to_le_bytes());
            }
            let mut w = [0u32; CTL::ver.words];
            for (w, b) in w.iter_mut().zip(b.chunks_exact(4)) {
                *w = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
            }
            match self.g15_ctl_send(&w) {
                Ok(e) => {
                    self.g15.perf.kills_sent.fetch_add(1, Ordering::Relaxed);
                    let _ = kills.push_within_capacity((cookie, c.clone()));
                    end = Some(e);
                    sent += 1;
                }
                Err(e) => {
                    ch.kill_unsure = false;
                    dev_err!(
                        self.dev.as_ref(),
                        "G15: a kill command was not sent ({e:?})\n"
                    );
                    break;
                }
            }
        }
        let start = Instant::<Monotonic>::now();
        while !self.g15_ctl_consumed(end) {
            if start.elapsed() >= Delta::from_millis(G15_RING_WAIT_MS) {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: {sent} kill command(s) not consumed after {G15_RING_WAIT_MS} ms: their channels are never reused\n"
                );
                return sent;
            }
            kernel::time::delay::fsleep(Delta::from_micros(50));
        }
        // 27.2: a killed channel stays dead (above).
        sent
    }

    /// Takes the event of the kill `cookie` (device control 0x29): the
    /// firmware is through with it, and its channel may go.
    ///
    /// A kill whose job-slot object named no job index any more, the job done
    /// and the index taken back since the host read it, has its event at once,
    /// ahead of earlier ones in the worker's batch (27.3:
    /// `sub_FFFFFC00000035E4`, its case 0x29, 0xFF at the object's +0x01). The
    /// worker's own events come in order, after it has set the object's +0x34
    /// (`sub_FFFFFC000003D504`), which is 0 in an object with no index
    /// (`sub_FFFFFC0000015318` clears it): with it set, no earlier kill is
    /// still to come. One of those a host stop's restart skipped in the
    /// control ring (`sub_FFFFFC0000003350`) has no event of its own. A 0 of a
    /// killed object, its index taken back since or its channel set up again,
    /// leaves the earlier ones to the next kill.
    pub(super) fn g15_killed(&self, cookie: u64) {
        let ch = {
            let kills = self.g15.kills.lock();
            let Some((_, ch)) = kills.iter().find(|(c, _)| *c == cookie) else {
                return;
            };
            ch.clone()
        };
        let by_worker = {
            let ch = ch.lock();
            let p = ch.job_slot.raw_ptr().cast_const();
            crate::mem::dc_civac(p, 0x38);
            // SAFETY: an in-bounds u32 read of the 0x38-byte job-slot object.
            unsafe { p.add(0x34).cast::<u32>().read_volatile() != 0 }
        };
        self.g15
            .kills
            .lock()
            .retain(|(c, _)| *c != cookie && !(by_worker && *c < cookie));
    }

    /// Keeps an idle compute channel for reuse; it is never freed.
    fn g15_cl_chan_keep(&self, ch: Arc<G15Chan>) {
        {
            let c = ch.lock();
            if c.kill_unsure {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: a CL channel whose kill was not seen consumed is never reused\n"
                );
                core::mem::drop(c);
                core::mem::forget(ch);
                return;
            }
        }
        let mut pool = self.g15.free_chans.lock();
        if pool.reserve(1, GFP_KERNEL).is_err() {
            dev_err!(self.dev.as_ref(), "G15: cannot keep a CL channel\n");
            core::mem::forget(ch);
            return;
        }
        let _ = pool.push(ch, GFP_KERNEL);
    }

    /// Takes back a destroyed queue's channel for reuse, unless a job on it
    /// never finished: such a channel is set aside until it has, or until
    /// the host stop `G15_DEAD_MS` later fails the job.
    pub(crate) fn g15_cl_channel_put(&self, ch: Arc<G15Chan>) {
        self.g15_cl_vm_del(&ch);
        if Self::g15_chan_idle(&ch.lock()) {
            self.g15_chans_retire(G15Dead::Cl(ch));
            return;
        }
        dev_warn!(
            self.dev.as_ref(),
            "G15: a CL channel with an unfinished job is retired\n"
        );
        self.g15_dead_keep(G15Dead::Cl(ch));
    }

    /// Sets a destroyed queue's channels aside until their jobs finish.
    pub(super) fn g15_dead_keep(&self, d: G15Dead) {
        let mut dead = self.g15.dead_chans.lock();
        if dead.reserve(1, GFP_KERNEL).is_err() {
            dev_err!(self.dev.as_ref(), "G15: cannot keep a retired channel\n");
            core::mem::forget(d);
            return;
        }
        let _ = dead.push((d, Instant::<Monotonic>::now()), GFP_KERNEL);
    }

    /// A step of 100 us of a run's wait for room in a stamp table
    /// (`G15Chan::stamp_room`), its first at `since`. False, at once, when the
    /// run is to be held back instead: after `G15_RING_WAIT_MS`, and for a
    /// firmware that is stopped or crashed.
    pub(crate) fn g15_stamp_wait(&self, since: &mut Option<Instant<Monotonic>>) -> bool {
        // The clock is read only once there is a wait: a pass's checks
        // read it about five times, each a counter read behind an ISB.
        let now = Instant::<Monotonic>::now();
        let start = *since.get_or_insert_with(|| {
            self.g15.perf.stamp_waits.fetch_add(1, Ordering::Relaxed);
            now
        });
        if now - start >= Delta::from_millis(G15_RING_WAIT_MS)
            || self.g15_fw_stopped()
            || self.is_crashed()
        {
            return false;
        }
        kernel::time::delay::fsleep(Delta::from_micros(100));
        let us = now.elapsed().as_micros_ceil() as u64;
        self.g15.perf.stamp_wait_us.fetch_add(us, Ordering::Relaxed);
        true
    }

    /// Waits until ring `k` has room for the entry at `next` (its cursor,
    /// under the rings lock) and `ch`'s record slots, `queued` used so far,
    /// have room for `records` more. It fails at once, before anything is
    /// staged, if the job would be the `G15_STAMP_JOBS_MAX`th in its stamp
    /// table.
    ///
    /// All queues share a ring's 256 entries, and a channel has 256 record
    /// slots. The firmware frees an entry when its consumer takes it (the
    /// ring's read index) and a slot when its record dispatcher passes it
    /// (the channel's slot cursor). An entry or a slot written before that
    /// is lost, or shows the dispatcher a command ID behind its cursor, and
    /// the firmware then crashes on an empty slot.
    ///
    /// `EAGAIN`, with nothing staged, for a stopped firmware, and for a
    /// channel a host stop has come and gone on since the caller set it up
    /// (`g15_chan_fresh`): its job would run while `g15_track` fails it for
    /// that stop and frees its buffers.
    pub(super) fn g15_ring_room(
        &self,
        k: usize,
        next: u32,
        ch: &G15ClChannel,
        queued: u32,
        records: u32,
    ) -> Result {
        let base = self.g15_ring_base(k);
        let rp = base
            .wrapping_add(fw::g15::RING_REGION2_OFF + 16 * k)
            .cast_const();
        let cur = ch.state.raw_ptr().wrapping_add(0x20).cast_const();
        // Room in the ring (an entry free) and in the channel's 256 record
        // slots.
        let room = |read: u32, passed: u32| {
            let free = (read % 256 + 255 - next) % 256;
            let used = queued.wrapping_sub(passed) % 256;
            free > 0 && used + records < 256
        };
        // The read index and the cursor as last read answer with no read
        // (a clean, a barrier and two reads) while they show room: each
        // lags the firmware's, so it shows less, and each entry and record
        // is added after this check, so the room it shows shrinks to none
        // and a read follows before it could wrap.
        let seen = &self.g15.ring_read[k];
        // Read once there is a wait (`g15_stamp_wait`).
        let mut start: Option<Instant<Monotonic>> = None;
        loop {
            // A stopped firmware takes nothing until it is resumed, and the
            // recovery needs the channel locks this submission holds: the
            // caller drops them, waits for the resume and submits again.
            if self.crashed.load(Ordering::Relaxed) {
                return Err(ECANCELED);
            }
            // The generation moves under the rings lock, with the restart's
            // flag up (`g15_host_reinit`): none comes before this staging.
            if self.g15_fw_stopped() || ch.epoch != self.g15.reset_gen.load(Ordering::Relaxed) {
                return Err(EAGAIN);
            }
            if !ch.table_under(G15_STAMP_JOBS_MAX) {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: stamp index {} has {} jobs in its stamp table\n",
                    ch.stamp_index,
                    ch.in_table()
                );
                return Err(EBUSY);
            }
            let r = seen.load(Ordering::Relaxed);
            if r != 0 && room(r - 1, ch.passed.load(Ordering::Relaxed)) {
                return Ok(());
            }
            // The read index, the firmware's: in the scratch, device memory,
            // read as it is; in RAM, invalidated with the state's word
            // under one barrier.
            if self.g15.scratch.ring(k).is_none() {
                crate::mem::dc_civac_nb(rp, 4);
            }
            crate::mem::dc_civac(cur, 4);
            // SAFETY: in-bounds u32 reads of the ring region and the channel state.
            let (read, passed) = unsafe {
                (
                    rp.cast::<u32>().read_volatile(),
                    cur.cast::<u32>().read_volatile(),
                )
            };
            seen.store(read % 256 + 1, Ordering::Relaxed);
            ch.passed.store(passed, Ordering::Relaxed);
            if room(read, passed) {
                return Ok(());
            }
            if start
                .get_or_insert_with(Instant::<Monotonic>::now)
                .elapsed()
                >= Delta::from_millis(G15_RING_WAIT_MS)
            {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: ring {k} full (read {read:#x}, next {next:#x}) or stamp index {} slots full ({} in use)\n",
                    ch.stamp_index,
                    queued.wrapping_sub(passed) % 256
                );
                // The firmware's state at the first stall.
                static DUMPED: core::sync::atomic::AtomicBool =
                    core::sync::atomic::AtomicBool::new(false);
                if !DUMPED.swap(true, Ordering::Relaxed) {
                    self.g15_trace_dump(160);
                    self.g15_dump_ring_stall(k);
                    Self::g15_dump_chan_state(self.dev.as_ref(), "submitting", ch);
                }
                return Err(EBUSY);
            }
            kernel::time::delay::fsleep(Delta::from_micros(50));
        }
    }

    /// Whether every job submitted on `ch` has completed as its fence did,
    /// on the host stamp word (`g15_cl_retire`).
    pub(crate) fn g15_chan_done(&self, ch: &G15ClChannel) -> bool {
        let last = ch.submitted << 8;
        // The completed stamp first: an atomic, where the word is a read
        // behind a clean and a barrier.
        ch.submitted == 0 || reached(ch.shared.completed(), last) || self.g15_cl_host_done(ch, last)
    }

    /// The last job submitted on `ch`, for a stamp barrier on another
    /// channel, or None once it has completed.
    pub(crate) fn g15_chan_after(&self, ch: &G15ClChannel) -> Option<G15After> {
        (!self.g15_chan_done(ch)).then(|| G15After {
            word: ch.fw_word_va(),
            host_word: va(&ch.shared.words),
            index: ch.stamp_index,
            stamp: ch.submitted << 8,
            host: true,
        })
    }

    /// Lists `ch` as a compute channel of the VM `vm` (its user allocator's
    /// address) until `g15_cl_channel_put`, for `G15_CL_ORDER`.
    pub(crate) fn g15_cl_vm_add(&self, vm: usize, ch: &Arc<G15Chan>) -> Result {
        let mut list = self.g15.cl_vm.lock();
        if !list.iter().any(|e| Arc::ptr_eq(&e.1, ch)) {
            list.push((vm, ch.clone()), GFP_KERNEL)?;
        }
        Ok(())
    }

    /// Takes `ch` off its VM's list.
    fn g15_cl_vm_del(&self, ch: &Arc<G15Chan>) {
        let mut list = self.g15.cl_vm.lock();
        if let Some(i) = list.iter().position(|e| Arc::ptr_eq(&e.1, ch)) {
            drop(list.swap_remove(i));
        }
    }

    /// The last job with a ray query submitted on `ch`, for a stamp barrier
    /// on another channel, or None with none or once it has completed. One
    /// 128 jobs or more back has: a job registers only once the one 128
    /// before it was post-processed (`g15_ring_room`), and the stamps
    /// compare wrapping, so an old one must not be compared.
    pub(crate) fn g15_chan_after_rq(&self, ch: &G15ClChannel) -> Option<G15After> {
        let last = ch.rq_last << 8;
        let done = ch.rq_last == 0
            || ch.submitted.wrapping_sub(ch.rq_last) >= 128
            || reached(ch.shared.completed(), last)
            || self.g15_cl_host_done(ch, last);
        (!done).then(|| G15After {
            word: ch.fw_word_va(),
            host_word: va(&ch.shared.words),
            index: ch.stamp_index,
            stamp: last,
            host: true,
        })
    }

    /// The last jobs not yet complete of the other compute channels of
    /// `ch`'s VM, for stamp barriers (`G15_CL_ORDER`): with `rq_only`, their
    /// last jobs with a ray query. The caller holds `cl_order` from here
    /// until its job is rung, so no two of the VM's compute jobs both wait
    /// only for each other's predecessors. Each channel's lock is taken
    /// alone.
    pub(super) fn g15_cl_vm_after(
        &self,
        ch: &Arc<G15Chan>,
        rq_only: bool,
    ) -> [Option<G15After>; G15_CL_ORDER_MAX] {
        let mut others: [Option<Arc<G15Chan>>; G15_CL_ORDER_MAX] =
            [const { None }; G15_CL_ORDER_MAX];
        {
            let list = self.g15.cl_vm.lock();
            if let Some(vm) = list.iter().find(|e| Arc::ptr_eq(&e.1, ch)).map(|e| e.0) {
                let same = list.iter().filter(|e| e.0 == vm && !Arc::ptr_eq(&e.1, ch));
                for (o, e) in others.iter_mut().zip(same) {
                    *o = Some(e.1.clone());
                }
            }
        }
        let mut after = [None; G15_CL_ORDER_MAX];
        for (a, c) in after.iter_mut().zip(others.iter().flatten()) {
            let c = c.lock();
            *a = if rq_only {
                self.g15_chan_after_rq(&c)
            } else {
                self.g15_chan_after(&c)
            };
        }
        after
    }

    /// Sends a device-control command: its 0x38 bytes (27.2: 0x40) into the
    /// control ring's next entry, the ring's write index and the
    /// device-control doorbell, as the kext's `submitDeviceControl`. Under
    /// 27.2 a command that asserts power first bumps the power-assertion
    /// counter (channel table +0x18), as
    /// `incrementSchedulerGPUCorePwrAssertCounter`. The firmware consumes it
    /// at its own pace; returns the write index past it, for
    /// `g15_ctl_consumed`. EBUSY for a full ring, or from a suspend to RAM's
    /// idle to its end.
    pub(super) fn g15_ctl_send(&self, words: &[u32; CTL::ver.words]) -> Result<u32> {
        self.g15_ctl_put(words, false)
    }

    /// Sends an answer the firmware waits for (`g15_ctl_send`): into the ring
    /// in a suspend to RAM too, for the doorbell at its end (`g15_ctl_ring`).
    pub(super) fn g15_ctl_answer(&self, words: &[u32; CTL::ver.words]) -> Result<u32> {
        self.g15_ctl_put(words, true)
    }

    fn g15_ctl_put(&self, words: &[u32; CTL::ver.words], answer: bool) -> Result<u32> {
        let storage = self.initdata.special_ring.raw_ptr();
        let ring = self.initdata.ring_area.raw_ptr();
        let rp = ring
            .wrapping_add(fw::g15::RING_REGION2_OFF + 0xC0)
            .cast_const();
        let mut next = self.g15.ctl_next.lock();
        if !answer && self.g15.ctl_quiet.load(Ordering::Relaxed) {
            return Err(EBUSY);
        }
        if self.is_crashed() {
            return Err(ENODEV);
        }
        crate::mem::dc_civac(rp, 4);
        // SAFETY: an in-bounds u32 read of the ring region.
        let read = unsafe { rp.cast::<u32>().read_volatile() };
        if (read % 256 + 255 - *next) % 256 == 0 {
            return Err(EBUSY);
        }
        if ctl_asserts_272(words[0]) {
            let c = ring
                .wrapping_add(fw::g15_272::PWR_ASSERT_CTR_OFF)
                .cast::<u32>();
            // SAFETY: the counter is an in-bounds u32 of the ring area, which
            // only this path writes, under `ctl_next`.
            unsafe { c.write_volatile(c.read_volatile().wrapping_add(1)) };
            crate::mem::dc_civac(c.cast::<u8>().cast_const(), 4);
        }
        let e = storage.wrapping_add(CTL::ver.entry * *next as usize);
        // SAFETY: entry `next` (< 256) is in bounds of the storage (0x3800
        // bytes, 27.2: 0x4000), and the firmware reads it only once the
        // write index passes it.
        unsafe {
            for (i, w) in words.iter().enumerate() {
                e.add(4 * i).cast::<u32>().write_volatile(*w);
            }
        }
        crate::mem::dc_civac(e.cast_const(), CTL::ver.entry);
        core::sync::atomic::fence(Ordering::Release);
        *next = (*next + 1) % 256;
        let end = *next;
        let w = ring.wrapping_add(fw::g15::RING_SPECIAL_DOORBELL_OFF);
        // SAFETY: the write index is in bounds of the 128 KiB ring area.
        unsafe { w.cast::<u32>().write_volatile(end) };
        crate::mem::dc_civac(w.cast_const(), 4);
        drop(next);
        // It is sent: the firmware reads it at this doorbell or a later one. A
        // caller told otherwise would use a channel again whose kill is still
        // to be read.
        if let Err(e) = self.g15_ctl_bell() {
            dev_err!(
                self.dev.as_ref(),
                "G15: the control ring's doorbell not sent ({e:?}): the poller rings again\n"
            );
            self.g15_kick(true);
        }
        Ok(end)
    }

    /// The control ring's doorbell; one the mailbox did not take is the
    /// poller's to send again.
    fn g15_ctl_bell(&self) -> Result {
        let r = self.g15_send(EP_DOORBELL, CTL::ver.bell);
        if r.is_err() {
            self.g15.ctl_unrung.store(true, Ordering::Relaxed);
        }
        r
    }

    /// Sets the host's count of the power-assertion commands
    /// (`ctl_asserts_272`) to the firmware's, for the entries a host stop's
    /// restart skipped (27.3: `sub_FFFFFC0000003350`), which the firmware
    /// never counts: with the two apart it powers the GPU on ahead of every
    /// later command that finds it off. Only with the ring consumed: the
    /// firmware counts an entry before it moves the read index past it.
    pub(super) fn g15_ctl_even(&self) {
        let ring = self.initdata.ring_area.raw_ptr();
        let rp = ring.wrapping_add(fw::g15::RING_REGION2_OFF + 0xC0);
        let n = self.initdata.event_page.raw_ptr().cast::<u8>();
        let n = n.wrapping_add(fw::g15_272::EVENT_PAGE_ASSERTS);
        let c = ring.wrapping_add(fw::g15_272::PWR_ASSERT_CTR_OFF);
        let next = self.g15.ctl_next.lock();
        crate::mem::dc_civac(rp.cast_const(), 4);
        // SAFETY: in-bounds u32s of the ring area and the event page; only
        // the control ring's senders write the counter, under `ctl_next`.
        unsafe {
            if rp.cast::<u32>().read_volatile() % 256 != *next {
                return;
            }
            crate::mem::dc_civac(n.cast_const(), 4);
            c.cast::<u32>()
                .write_volatile(n.cast::<u32>().read_volatile());
        }
        crate::mem::dc_civac(c.cast_const(), 4);
    }

    /// Rings the device-control doorbell if the ring holds entries.
    pub(super) fn g15_ctl_ring(&self) {
        let next = *self.g15.ctl_next.lock();
        if !self.g15_ctl_consumed(Some(next)) {
            let _ = self.g15_ctl_bell();
        }
    }

    /// Whether the firmware has consumed the device-control entry before
    /// write index `end`: the ring's read index has left the entries still
    /// pending. None is no entry.
    pub(super) fn g15_ctl_consumed(&self, end: Option<u32>) -> bool {
        let Some(end) = end else {
            return true;
        };
        let rp = self
            .initdata
            .ring_area
            .raw_ptr()
            .wrapping_add(fw::g15::RING_REGION2_OFF + 0xC0)
            .cast_const();
        crate::mem::dc_civac(rp, 4);
        // SAFETY: an in-bounds u32 read of the ring region.
        let read = unsafe { rp.cast::<u32>().read_volatile() } % 256;
        let write = *self.g15.ctl_next.lock();
        let e = (end + 255) % 256;
        (e + 256 - read) % 256 >= (write + 256 - read) % 256
    }

    /// Where ring `k`'s index words and storage are, at the ring area's
    /// offsets: the Fender scratch for a row in `asahi.g15_scratch_rows`
    /// (`G15Scratch`, device memory: the cleans there do nothing), else the
    /// ring area.
    pub(super) fn g15_ring_base(&self, k: usize) -> *mut u8 {
        self.g15
            .scratch
            .ring(k)
            .unwrap_or_else(|| self.initdata.ring_area.raw_ptr())
    }

    /// Ring `k`'s bytes at `p`, around a host store or before a host read:
    /// the RAM lines cleaned and invalidated; for the Fender scratch, device
    /// memory with nothing cached, a barrier alone.
    pub(super) fn g15_ring_clean(&self, k: usize, p: *const u8, len: usize) {
        if self.g15.scratch.ring(k).is_some() {
            crate::mem::sync();
        } else {
            crate::mem::dc_civac(p, len);
        }
    }

    /// The ring region ring `k` is in (`g15_ring_base`): the scratch's
    /// mapping or its DRAM copy, or the ring area.
    pub(super) fn g15_ring_region(&self, k: usize) -> W<'_> {
        // SAFETY: each is `RING_REGION_SIZE` bytes, mapped while the manager
        // lives: the scratch's `ioremap_np` mapping and its copy
        // (`G15Scratch`), and the ring area (`initdata.ring_area`).
        unsafe { W::raw(self.g15_ring_base(k), fw::g15::RING_REGION_SIZE) }
    }

    /// Stores ring `k`'s write index (the doorbell word).
    pub(super) fn g15_ring_index(&self, k: usize, v: u32) {
        self.g15_ring_region(k).u32(k * fw::g15::RING_STRIDE, v);
        self.g15.rings_rung.fetch_or(1 << k, Ordering::Release);
    }

    /// Writes ring `k`'s entry `idx % 256` and cleans it with no barrier, for
    /// the publish's `sync()` to complete: the submit time, the channel
    /// state's FWVA, the class, the command ID, the stamp index and the flag
    /// the firmware takes it at (non-zero), as three u64 stores. The entries
    /// are 8-aligned (an 8-byte index, then 24-byte entries, in a stride of
    /// 0x1808); in the scratch, device memory, each store is an access of
    /// its own (the kext's six, `encodeAcceleratorRingCommand`
    /// `0xfffffe0008bb7040`, store `+0` and `+8` as u64s). The firmware reads
    /// an entry only once the write index covers it, which the publish
    /// stores after its `sync()`: the order within an entry is free.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn g15_ring_entry(
        &self,
        k: usize,
        idx: u32,
        at: u64,
        state: u64,
        class: u32,
        cmd: u16,
        stamp: u8,
    ) {
        let off = k * fw::g15::RING_STRIDE + 8 + (idx % 256) as usize * 24;
        let e = self.g15_ring_region(k).at(off);
        let word = u32::from(cmd) | u32::from(stamp) << 16 | 1 << 24;
        e.u64(0, at);
        e.u64(8, state);
        e.u64(0x10, u64::from(class) | u64::from(word) << 32);
        if self.g15.scratch.ring(k).is_none() {
            crate::mem::dc_civac_nb(self.g15_ring_base(k).wrapping_add(off).cast_const(), 24);
        }
    }

    /// The read index of ring `k` if it holds entries the firmware has not
    /// consumed: its write index (the doorbell word) differs from it.
    pub(super) fn g15_ring_unconsumed(&self, k: usize) -> Option<u32> {
        let base = self.g15_ring_base(k);
        let wp = base.wrapping_add(k * fw::g15::RING_STRIDE);
        let rp = base.wrapping_add(fw::g15::RING_REGION2_OFF + 16 * k);
        self.g15_ring_clean(k, wp.cast_const(), 4);
        self.g15_ring_clean(k, rp.cast_const(), 4);
        // SAFETY: in-bounds u32 reads of the 128 KiB ring region.
        let (w, r) = unsafe {
            (
                (wp as *const u32).read_volatile(),
                (rp as *const u32).read_volatile(),
            )
        };
        (w != r).then_some(r)
    }
}
