// SPDX-License-Identifier: GPL-2.0-only

//! G15 channels and the command rings.
//!
//! A channel is the firmware's per-queue state (macOS's `AGXChannel`): a
//! state object, the record slots that hold its jobs, the stamp table and
//! words, and the notifier list. Compute queues own one channel, render
//! queues a TA and a 3D channel. Jobs reach the firmware through entries in
//! the command rings, which all queues share.
//!
//! Spec: channel.md, cl-container.md, submission.md, ring-races.md, submit-races.md.

use super::*;

/// A channel's last job, as a stamp barrier waits for it: its channel's
/// firmware stamp word, stamp index and stamp. A barrier between compute and
/// render work tests the channel's host stamp word instead (`host_word`),
/// which the firmware writes once the job's stores have landed: the kext
/// does the same for an index that last ran another context, as a compute
/// job's is.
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
    /// `retire`; else at its post-process, on its host stamp word.
    pub(crate) fn at_retire(self, retire: bool) -> Self {
        Self {
            host: !retire,
            ..self
        }
    }
}

/// A firmware channel: the state object and the buffers every job of the
/// channel shares.
/// A queue's priority (`drm_asahi_priority`), which picks its channels'
/// form as `AGXArmFirmware::setChannelPriority` (27.2 0xfffffe0008b98974,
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
    /// [tr] MEDIUM as before: stage 2 at QoS 0 (mask 0xFFFFFFFF00000000,
    /// sub-level 0) on row 1, which a MEDIUM queue takes while
    /// `asahi/tr_prio`'s knob is 1 (`G15_TR_MEDIUM_OLD`, the default).
    MediumOld,
}

/// [tr] New MEDIUM queues take the form and row they had before
/// (`G15Prio::MediumOld`): 1, the default, or Metal's Normal at QoS 2 on
/// row 2: 0. Written through `asahi/tr_prio`; a queue keeps what it took.
pub(crate) static G15_TR_MEDIUM_OLD: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(true);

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
    /// first (`sub_586C` case 3).
    pub(crate) const fn form(self) -> (u32, u64, u32, u32) {
        match self {
            G15Prio::Realtime => (0, 0xFFFF_FFFF_FFFF_0000, 1, 0),
            G15Prio::High => (0, 0xFFFF_FFFF_FFFF_0000, 1, 1),
            G15Prio::Medium => (2, 0xFFFF_0000_0000_0000, 0, 2),
            G15Prio::Low => (3, 0, 0, 0),
            G15Prio::MediumOld => (2, 0xFFFF_FFFF_0000_0000, 0, 0),
        }
    }

    /// [tr] The priority a new queue takes: MEDIUM's old form while the
    /// knob is set.
    pub(crate) fn tr_latch(self) -> G15Prio {
        if self == G15Prio::Medium && G15_TR_MEDIUM_OLD.load(Ordering::Relaxed) {
            G15Prio::MediumOld
        } else {
            self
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
    /// row mid-walk: `sub_391C8`) read the counts of the stage they serve.
    pub(crate) const fn row(self) -> usize {
        match self {
            // [tr] the row every job took before
            G15Prio::MediumOld => 1,
            _ => self.form().0 as usize,
        }
    }
}

/// [tr] Per queue priority (`G15Prio as usize`): the jobs submitted, the
/// live stamp-table entries sampled at every eighth completion by kind (0-7
/// the entry's stage bits, `+0x10 >> 2 & 7`: 4 x stage, plus 4 when the
/// sub-level is 0; 8 unwritten, 9 retired, the poison 0xABCDABC0), the last
/// written entry's low word, and the form read back from the state every
/// 64th job (+0x30, +0x34, +0x38, +0x40, +0x44).
static TR_JOBS: [AtomicU64; 5] = [const { AtomicU64::new(0) }; 5];
static TR_ENT: [AtomicU64; 50] = [const { AtomicU64::new(0) }; 50];
static TR_ENT_LAST: [AtomicU32; 5] = [const { AtomicU32::new(0) }; 5];
static TR_FORM: [[AtomicU64; 5]; 5] = [const { [const { AtomicU64::new(0) }; 5] }; 5];
/// [tr] Per priority, the jobs submitted on each ring row.
static TR_ROWS: [[AtomicU64; 4]; 5] = [const { [const { AtomicU64::new(0) }; 4] }; 5];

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
    /// The table of 128 stamp entries of 0x48 bytes, zeroed once; each job's
    /// registration rewrites its entry.
    pub(crate) stamp_table: fw::types::GpuArray<u8>,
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
    /// Jobs submitted so far. A job's stamp, IDs and record slot are
    /// assigned at submission, so a job built but never run leaves no gap
    /// in the stamp sequence.
    pub(crate) submitted: u32,
    /// The stamp of the last job whose fence completed (`g15_cl_retire`).
    pub(crate) completed: u32,
    /// A TA channel's: the count of its pair's 3D jobs its last job waited
    /// for (`g15_rd_pass_run`). A later TA waits for no fewer.
    pub(crate) ta_floor: u32,
    /// Records published so far. A render job can carry a pre-record, so
    /// this runs ahead of the job count.
    pub(crate) submitted_records: u32,
    /// The channel's stamp index (its slot in the firmware's job graph),
    /// one of 1..127 as `requestStampIndexForChannel` assigns them.
    pub(crate) stamp_index: u32,
    /// The allocator the stamp index returns to when the channel goes.
    pub(super) stamp_ids: Option<Arc<Mutex<u128>>>,
    /// The host stop the channel was last set up after (`G15State::reset_gen`).
    pub(super) gen: u32,
    /// A channel's kill word, made with `asahi.g15_kill`: a u64 in
    /// firmware-uncached memory that its jobs' context records read as
    /// their stale cutoff (CL +0x1B0, TA +0x1B8, 3D +0x1D0) in place of the
    /// notifier's +0xA8, all ones while the channel serves a queue. Device
    /// control 0x21 zeroes it (`g15_kill_queue`), and the scheduler's gate,
    /// which reads the notifier's, still resumes a stored job, which then
    /// ends as stale.
    pub(crate) kill: Option<fw::types::GpuArray<u8>>,
    /// A kill command on the channel was not seen consumed: the firmware
    /// may still zero the kill word, so the channel is never reused. Under
    /// 27.2 it stays set once a kill was sent, as the firmware marks the
    /// job-slot object dead for good (`g15_kill_queue`).
    pub(super) kill_unsure: bool,
    /// The queue priority the channel serves, fixed for its life: the
    /// firmware binds a channel's stage at its first registration
    /// (`sub_1E49C`), so a pool hands a channel only to queues of its
    /// priority.
    pub(crate) prio: G15Prio,
}

impl G15ClChannel {
    /// The jobs submitted on the channel that hold a stamp-table entry: those
    /// the firmware has not post-processed (its host stamp word). The
    /// in-order retire (the firmware word) frees no entry, and post-processing
    /// can trail it by more than the table: a job registered over a retired
    /// entry that still waits for its post-process never runs
    /// (barrier-race.md).
    pub(super) fn in_table(&self) -> u32 {
        let (done, _) = self.words();
        (((self.submitted << 8).wrapping_sub(done) as i32) >> 8).max(0) as u32
    }

    /// The host stamp word and the firmware's, as the firmware wrote them
    /// to memory. A firmware word in `fw_words` reads behind the firmware's
    /// (`fw_word`), never ahead of it.
    pub(super) fn words(&self) -> (u32, u32) {
        let f = self.fw_word_ptr();
        crate::mem::dc_civac(self.words.raw_ptr().cast_const(), 8);
        crate::mem::dc_civac(f.cast::<u8>().cast_const(), 4);
        // SAFETY: in-bounds u32 reads of the channel's own stamp words.
        unsafe {
            let w = self.words.raw_ptr() as *const u32;
            (w.read_volatile(), f.read_volatile())
        }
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
}

/// Whether a stamp word has reached `stamp` (a signed comparison, as
/// `IOGPUEventMachine::testEvent`).
pub(super) fn reached(word: u32, stamp: u32) -> bool {
    word.wrapping_sub(stamp) as i32 >= 0
}

impl Drop for G15ClChannel {
    fn drop(&mut self) {
        if let Some(ids) = self.stamp_ids.take() {
            *ids.lock() &= !(1u128 << self.stamp_index);
        }
    }
}

/// What a destroyed queue left with a job unfinished: a compute channel or
/// a render pair.
pub(crate) enum G15Dead {
    Cl(Arc<Mutex<G15ClChannel>>),
    Rd(G15RdChans),
}

impl G15Dead {
    /// Its channels.
    pub(super) fn chans(&self) -> impl Iterator<Item = &Arc<Mutex<G15ClChannel>>> {
        let (a, b) = match self {
            G15Dead::Cl(c) => (c, None),
            G15Dead::Rd((ta, d3)) => (ta, Some(d3)),
        };
        Iterator::chain(core::iter::once(a), b)
    }
}

/// The capacity of a channel's record slots.
const G15_CHAN_SLOTS: u32 = 256;

/// The offset of the four CDM preemption slots in a channel's preemption
/// buffer, past the 0x2980-byte save area.
pub(super) const G15_CL_PREEMPT_SLOTS: u64 = 0x3000;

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
}

impl G15Notifier {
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
        crate::mem::dc_civac(c.cast_const().cast::<u8>(), 4);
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
    /// Creates a channel (`AGXChannel::resetChannelState`), with a context
    /// store for compute.
    pub(super) fn g15_cl_channel_new(&self, compute: bool, prio: G15Prio) -> Result<G15ClChannel> {
        let stamp_index = self.g15_stamp_index_take()?;
        // Until the channel holds it (its `Drop` gives it back), the index
        // goes back if an allocation below fails: one lost per `ENOMEM`
        // would be lost until the reboot.
        let index = kernel::types::ScopeGuard::new(|| {
            *self.g15.stamp_ids.lock() &= !(1u128 << stamp_index);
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
        // Uncached for the firmware: its 0x21 zeroes the word with a plain
        // store and no clean, which a cached word would keep in its cache.
        // None under 27.2 (`KILL_WORD`).
        let kill = if KILL_WORD::ver && crate::module_parameters::g15_kill.value() != 0 {
            Some(guard.fw_nc.array_empty_tagged::<u8>(0x40, b"KILL")?)
        } else {
            None
        };
        let shared = &mut guard.shared;
        let ch = G15ClChannel {
            state: shared.array_empty_tagged::<u8>(0x24C0, b"STTE")?,
            chan_uncached,
            chan_cached: shared.array_empty_tagged::<u8>(G15_CHAN_SLOTS as usize * 8, b"CCMN")?,
            stamp_table: shared.array_empty_tagged::<u8>(128 * 0x48, b"STMP")?,
            job_slot: shared.array_empty_tagged::<u8>(0x40, b"JSLO")?,
            ctx_store,
            chan_list,
            list_va,
            words,
            fw_word,
            preempt,
            submitted: 0,
            ta_floor: 0,
            completed: 0,
            submitted_records: 0,
            stamp_index,
            stamp_ids: Some(self.g15.stamp_ids.clone()),
            gen: self.g15.reset_gen.load(Ordering::Relaxed),
            kill,
            kill_unsure: false,
            prio,
        };
        index.dismiss();
        core::mem::drop(guard);
        Self::g15_kill_word_arm(&ch);
        Self::g15_chan_init(&ch);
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
        let stamp_va = ch.stamp_table.gpu_va().get();
        let job_slot_va = ch.job_slot.gpu_va().get();
        let chan_list_va = ch.chan_list.gpu_va().get();
        // SAFETY: each write is one in-bounds field of the channel's own
        // zeroed buffers.
        unsafe {
            let c = W(ch.state.raw_ptr());
            c.u64(0x00, unc_va); // -> uncached chan mem (capacity at +0x50)
            c.u64(0x08, cached_va); // -> record slots
            c.u64(0x10, ch.list_va); // -> notifier-list header
            c.u64(0x18, stamp_va); // -> stamp table
            c.u32(0x2C, 0xFFFFFFFF); // fresh sentinel

            // 14.8.3's extra argument, gone in 27.2.
            #[ver(V < V27_2)]
            c.u32(0x44, 0); // sub-queue
            c.u32(CHAN::ver.sub_level, ch.prio.form().3); // pending row 0xD + this
            c.u32(CHAN::ver.neg1, 0xFFFFFFFF);
            c.u64(CHAN::ver.job_slot, job_slot_va); // -> job-slot object
            W(ch.chan_uncached.raw_ptr()).u32(0x50, G15_CHAN_SLOTS);

            // The job-slot object, empty: the firmware allocates on use. Set
            // as the kext's `AGXCommandQueue::init` (0xfffffe0008e5154c; 27.2:
            // `AGXCommandQueueReclaimableState::init` 0xfffffe0008b709e8, the
            // same values at `CHAN`'s places) and the firmware's own reset
            // (`sub_263C0`) leave it. +0x22 0xFF is
            // "no TGMEM slot": `AGFA_TGMEMAllocSlot` takes a slot only for
            // 0xFF and counts any other value as one already held, so at 0 a
            // new channel's first job joined slot 0 without its mask bit and
            // overwrote the slot's job index; the tick then reclaimed that
            // index under the held slot and faulted on its NULL job-table
            // entry (`AGFA_BackgroundTick+0x6c8`, EGL at 8 jobs, 2026-11-10).
            // The role weight is `AGXShared::init`'s byte at +0x100 (27.2:
            // +0x120, 0xfffffe0008be6394), 2 in both.
            let p = W(ch.job_slot.raw_ptr());
            p.u8(0, 0xFF); // +0x00 no job-table slot
            p.u8(1, 0xFF); // +0x01 no job index
            p.u8(5, 1); // +0x05
            p.u8(CHAN::ver.tgmem, 0xFF); // +0x22 (27.2: +0x33) no TGMEM slot
            p.u32(CHAN::ver.slot_zero, 0); // +0x23 (27.2: +0x22)
            p.u8(CHAN::ver.slot_byte, 2); // +0x27 (27.2: +0x26) the role weight

            // The notifier list's header, empty. The insert reads
            // *(*(P[1] + 8)), so P[1] = Q with *(Q + 8) = R and *R = 0.
            let n = W(ch.chan_list.raw_ptr());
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
        }
        // The firmware reads the header and the uncached channel memory
        // (`fw_nc`, its capacity at +0x50, where it later writes its last
        // command ID) from memory, not this CPU's cache; the stamp words'
        // zero fill goes back before the first job can complete over it.
        crate::mem::dc_civac(ch.chan_list.raw_ptr().cast_const(), 0x40);
        crate::mem::dc_civac(ch.chan_uncached.raw_ptr().cast_const(), 0x100);
        crate::mem::dc_civac(ch.words.raw_ptr().cast_const(), 8);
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
            &ch.stamp_table,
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
        // stops (`sub_FFFFFC000000772C` 0x868c or 0x8950, the two ways to
        // the stop's flag) and again at the host's resume (0x8a38, 0x8bd4),
        // so it reads a firmware-cached word as written here; a channel set
        // up again lazily was idle at the stop, its word already at the
        // stamp in memory. A barrier can wait for the stamp forced here: a
        // TA's run-ahead target on its 3D channel, from the second pass on
        // until the next 3D job retires (`g15_chan_done` tests the last job,
        // not the target).
        // SAFETY: in-bounds u32 stores into the channel's state block and
        // its two stamp words.
        unsafe {
            pid_at.write_volatile(pid);
            ch.words.raw_ptr().cast::<u32>().write_volatile(stamp);
            ch.fw_word_ptr().write_volatile(stamp);
        }
        for a in bufs {
            crate::mem::dc_civac(a.raw_ptr().cast_const(), a.len());
        }
        crate::mem::dc_civac(ch.words.raw_ptr().cast_const(), 8);
        crate::mem::dc_civac(ch.fw_word_ptr().cast::<u8>().cast_const(), 4);
        ch.completed = stamp;
        ch.submitted_records = 0;
        ch.gen = self.g15.reset_gen.load(Ordering::Relaxed);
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

    /// Takes a free stamp index (1..127). A channel keeps its index for
    /// good, as it is never freed.
    fn g15_stamp_index_take(&self) -> Result<u32> {
        let mut ids = self.g15.stamp_ids.lock();
        let free = !*ids & !1u128;
        if free == 0 {
            return Err(EBUSY);
        }
        let i = free.trailing_zeros();
        *ids |= 1u128 << i;
        Ok(i)
    }

    /// Sets `ch` up again if a host stop came since it last was.
    pub(super) fn g15_chan_fresh(&self, ch: &mut G15ClChannel) {
        if ch.gen != self.g15.reset_gen.load(Ordering::Relaxed) {
            self.g15_chan_reset(ch);
        }
    }

    /// The most recent kept compute channel whose priority `ok` takes. A
    /// pooled channel is idle, so its lock is free but for a moment:
    /// `try_lock` under the pool's lock.
    fn g15_cl_pooled(&self, ok: impl Fn(G15Prio) -> bool) -> Option<Arc<Mutex<G15ClChannel>>> {
        let mut pool = self.g15.free_chans.lock();
        let i = (0..pool.len())
            .rev()
            .find(|&i| pool[i].try_lock().is_some_and(|c| ok(c.prio)))?;
        pool.remove(i).ok()
    }

    /// A channel of priority `prio` for a queue: a destroyed queue's (the
    /// most recent of that priority), else a new one, else one of an idle
    /// render pair of that priority (`g15_cl_from_pair`), else, with every
    /// stamp index taken, a kept channel or idle pair of another priority
    /// that may serve it (`G15Prio::serves`). With none of them, the
    /// submission waits up to `G15_CL_WAIT_MS` for a pair to go idle.
    pub(crate) fn g15_cl_channel_get(&self, prio: G15Prio) -> Result<Arc<Mutex<G15ClChannel>>> {
        let start = Instant::<Monotonic>::now();
        loop {
            if let Some(ch) = self.g15_cl_pooled(|p| p == prio) {
                Self::g15_chan_own(&ch.lock());
                return Ok(ch);
            }
            match self.g15_cl_channel_new(true, prio) {
                Ok(ch) => return Arc::pin_init(new_mutex!(ch, "g15_chan"), GFP_KERNEL),
                Err(e) if e == EBUSY => {}
                Err(e) => return Err(e),
            }
            let r = match self.g15_cl_from_pair(|p| p == prio) {
                Err(e) if e == EBUSY => match self.g15_cl_pooled(|p| p.serves(prio)) {
                    Some(ch) => {
                        Self::g15_chan_own(&ch.lock());
                        Ok(ch)
                    }
                    None => self.g15_cl_from_pair(|p| p.serves(prio)),
                },
                r => r,
            };
            match r {
                Err(e) if e == EBUSY && start.elapsed() < Delta::from_millis(G15_CL_WAIT_MS) => {
                    kernel::time::delay::fsleep(Delta::from_millis(10));
                }
                r => return r,
            }
        }
    }

    /// With no stamp index left for a new compute channel, an idle render
    /// pair (a destroyed queue's or an idle queue's, `g15_rd_steal`) becomes
    /// two compute channels for good: the TA channel for the caller, the 3D
    /// one for the pool. A compute channel differs only by its context
    /// store, which the host alone uses, and its notifier list: the 3D
    /// channel goes back to its own (`g15_chan_init` set it up), as a host
    /// stop's reset of either channel (`g15_chan_reset`, lazily, at its
    /// queue's next job) would wipe a shared list under the other's job.
    /// The pair is idle, so neither list holds a notifier. Without this, the
    /// render pairs a burst of render queues left took every index, and
    /// compute queues failed with `EBUSY`.
    fn g15_cl_from_pair(
        &self,
        ok: impl Fn(G15Prio) -> bool + Copy,
    ) -> Result<Arc<Mutex<G15ClChannel>>> {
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
        if let Err(e) = stores() {
            self.g15_rd_chans_keep((ta, d3));
            return Err(e);
        }
        {
            let mut ch = d3.lock();
            ch.list_va = ch.chan_list.gpu_va().get();
            let at = ch.state.raw_ptr().wrapping_add(0x10);
            // SAFETY: +0x10, the notifier-list header's VA, is an in-bounds
            // u64 of the channel's own state block.
            unsafe { at.cast::<u64>().write_volatile(ch.list_va) };
            crate::mem::dc_civac(at.cast_const(), 8);
        }
        {
            let mut pool = self.g15.free_chans.lock();
            if pool.reserve(1, GFP_KERNEL).is_err() {
                core::mem::drop(pool);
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
    /// runs to its end and every other client's work waits behind it, past
    /// the scheduler's timeout under load: the ioctl gives stage 0 only to a
    /// privileged process. The stores stop the GPU unless each client's
    /// compute pool is marked shared (`G15Uma::new`). 27.2's tick bills only
    /// with PB +0x62 (QoS billing) set, as the driver and macOS set it.
    fn g15_chan_stage(ch: &G15ClChannel) {
        let (stage, mask, flag, _) = ch.prio.form();
        // 27.2 copies the stage to +0x34 and widens the flag (+0x40) to a
        // u64, whose high half is the sub-level, written after.
        // SAFETY: in-bounds stores into the channel's state block.
        unsafe {
            let c = W(ch.state.raw_ptr());
            c.u32(0x30, stage);
            #[ver(V < V27_2)]
            c.u32(0x34, 0);
            #[ver(V >= V27_2)]
            c.u32(0x34, stage);
            c.u64(0x38, mask);
            #[ver(V < V27_2)]
            c.u32(0x40, flag);
            #[ver(V >= V27_2)]
            c.u64(0x40, u64::from(flag));
        }
    }

    /// [tr] Counts a job (a compute job or a render pass) by its channel's
    /// priority; every 64th, reads the form back from the state.
    pub(super) fn g15_tr_prio_job(ch: &G15ClChannel) {
        let p = ch.prio as usize;
        TR_ROWS[p][ch.prio.row()].fetch_add(1, Ordering::Relaxed);
        if TR_JOBS[p].fetch_add(1, Ordering::Relaxed) % 64 != 0 {
            return;
        }
        let at = ch.state.raw_ptr().wrapping_add(0x30);
        crate::mem::dc_civac(at.cast_const(), 0x18);
        for (k, off) in [0usize, 4, 8, 0x10, 0x14].iter().enumerate() {
            // SAFETY: in-bounds reads of the channel's state block.
            let v = unsafe {
                if *off == 8 {
                    at.wrapping_add(8).cast::<u64>().read_volatile()
                } else {
                    u64::from(at.wrapping_add(*off).cast::<u32>().read_volatile())
                }
            };
            TR_FORM[p][k].store(v, Ordering::Relaxed);
        }
    }

    /// [tr] At every eighth completion of a channel with jobs still
    /// pending, reads up to 8 of their stamp-table entries' low words
    /// (+0x10, written at registration by `sub_1E5EC`).
    pub(super) fn g15_tr_prio_live(ch: &G15ClChannel, done: u32) {
        let first = (done >> 8).wrapping_add(1);
        if first % 8 != 1 {
            return;
        }
        let pending = ch.submitted.wrapping_sub(first).wrapping_add(1);
        if pending as i32 <= 0 {
            return;
        }
        let p = ch.prio as usize;
        for j in (0..pending.min(8)).map(|k| first.wrapping_add(k)) {
            let e = ch
                .stamp_table
                .raw_ptr()
                .wrapping_add(0x48 * (j & 0x7F) as usize + 0x10);
            crate::mem::dc_civac(e.cast_const(), 4);
            // SAFETY: an in-bounds u32 read of the 128 x 0x48-byte stamp table.
            let lo = unsafe { e.cast::<u32>().read_volatile() };
            let kind = match lo {
                0 => 8,
                0xABCD_ABC0 => 9,
                v => ((v >> 2) & 7) as usize,
            };
            TR_ENT[10 * p + kind].fetch_add(1, Ordering::Relaxed);
            if kind < 8 {
                TR_ENT_LAST[p].store(lo, Ordering::Relaxed);
            }
        }
    }

    /// [tr] Prints, a line per priority (debugfs `asahi/tr_prio`): the jobs,
    /// the live entries by kind, the last entry and the form read back.
    pub(crate) fn g15_tr_prio_show(
        &self,
        f: &mut kernel::fmt::Formatter<'_>,
    ) -> kernel::fmt::Result {
        writeln!(
            f,
            "medium_old {}",
            u32::from(G15_TR_MEDIUM_OLD.load(Ordering::Relaxed))
        )?;
        for (p, name) in ["low", "medium", "high", "realtime", "medium0"]
            .iter()
            .enumerate()
        {
            write!(f, "{name} jobs {} ent", TR_JOBS[p].load(Ordering::Relaxed))?;
            for k in 0..10 {
                write!(f, " {}", TR_ENT[10 * p + k].load(Ordering::Relaxed))?;
            }
            write!(
                f,
                " last {:#x} form",
                TR_ENT_LAST[p].load(Ordering::Relaxed)
            )?;
            for w in TR_FORM[p].iter() {
                write!(f, " {:#x}", w.load(Ordering::Relaxed))?;
            }
            write!(f, " rows")?;
            for r in TR_ROWS[p].iter() {
                write!(f, " {}", r.load(Ordering::Relaxed))?;
            }
            writeln!(f)?;
        }
        Ok(())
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
        // goes once the firmware has consumed the release.
        let mut rel = self.g15.releasing.lock();
        let mut i = 0;
        while i < rel.len() {
            let (d, end) = &mut rel[i];
            match end {
                None if d.chans().all(|c| self.g15_chan_drained(&c.lock())) => {
                    // 27.2: a killed channel waits until every kill sent has
                    // posted its event, as the firmware's worker writes the
                    // job-slot object until then (`g15_kill_queue`). The
                    // worker takes its batch in order and a host stop leaves
                    // it pending (only the worker and the firmware's init
                    // clear it: `sub_FFFFFC000003D380` 0x3d574,
                    // `AGFA_InitDataGrab` 0x33514), so a late event holds
                    // every later killed channel until it comes.
                    #[ver(V >= V27_2)]
                    if d.chans().any(|c| c.lock().kill_unsure)
                        && self.g15.perf.kills_done.load(Ordering::Relaxed)
                            < self.g15.perf.kills_sent.load(Ordering::Relaxed)
                    {
                        i += 1;
                        continue;
                    }
                    match self.g15_chans_release(d) {
                        Ok(e) => {
                            *end = Some(e);
                            self.g15.perf.chans_released.fetch_add(1, Ordering::Relaxed);
                        }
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
        // 27.2: a killed channel's job-slot object stays dead
        // (`g15_kill_queue`): it is released, never kept.
        #[ver(V < V27_2)]
        let keep = crate::module_parameters::g15_chan_release.value() == 0;
        #[ver(V >= V27_2)]
        let keep = crate::module_parameters::g15_chan_release.value() == 0
            && !d.chans().any(|c| c.lock().kill_unsure);
        if keep {
            match d {
                G15Dead::Cl(ch) => self.g15_cl_chan_keep(ch),
                G15Dead::Rd(pair) => self.g15_rd_chans_keep(pair),
            }
            return;
        }
        let mut rel = self.g15.releasing.lock();
        if rel.reserve(1, GFP_KERNEL).is_err() {
            dev_err!(self.dev.as_ref(), "G15: cannot keep a released channel\n");
            core::mem::forget(d);
            return;
        }
        let _ = rel.push((d, None), GFP_KERNEL);
    }

    /// Whether the firmware has post-processed every job submitted on `c`
    /// (its host word at the last job's stamp): until then its notifier walk
    /// reads the channel's tables. A channel set up before the last host
    /// stop counts as drained, as the restart forgot its jobs.
    fn g15_chan_drained(&self, c: &G15ClChannel) -> bool {
        c.gen != self.g15.reset_gen.load(Ordering::Relaxed)
            || self.g15_cl_host_done(c, c.submitted << 8)
    }

    /// Whether every one of `chans` is drained (`g15_chan_drained`).
    pub(super) fn g15_chans_drained(&self, chans: [&Arc<Mutex<G15ClChannel>>; 2]) -> bool {
        chans.iter().all(|c| self.g15_chan_drained(&c.lock()))
    }

    /// Releases each of `d`'s channels; returns the control ring's write
    /// index past the last release, for `g15_ctl_consumed`.
    fn g15_chans_release(&self, d: &G15Dead) -> Result<Option<u32>> {
        let mut end = None;
        for c in d.chans() {
            end = self.g15_chan_release(&c.lock())?.or(end);
        }
        Ok(end)
    }

    /// Releases the firmware's hold on `ch` (device control 0x11, 27.2:
    /// 0x13; the kext's `submitReleaseResource`): it frees the job index and the job-table
    /// slot its job-slot object names, as the firmware still maps them to
    /// it. Returns the control ring's write index past the command, or None
    /// for a channel set up before the last host stop, which needs none:
    /// the firmware's restart forgot its tables.
    fn g15_chan_release(&self, ch: &G15ClChannel) -> Result<Option<u32>> {
        if ch.gen != self.g15.reset_gen.load(Ordering::Relaxed) {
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
    /// control 0x11 (27.2: 0x13) naming no job-table slot nor job index (0xff) releases
    /// nothing, and the firmware ends every 0x11 with
    /// `arm_do_whole_dcache(1, 1)` (`AGFA_ChannelConsumer+0x1198`), as M1's
    /// `DestroyContext` with no context.
    pub(crate) fn g15_fw_flush(&self) -> Result {
        // A stopped or restarting firmware drops new entries.
        if self.g15_fw_stopped() {
            return Err(EBUSY);
        }
        let mut w = [0u32; CTL::ver.words];
        w[0] = CTL::ver.release;
        w[2] = 0xff << 8 | 0xff << 16;
        let end = self.g15_ctl_send(&w)?;
        let start = Instant::<Monotonic>::now();
        while !self.g15_ctl_consumed(Some(end)) {
            if self.g15_fw_stopped() || start.elapsed() >= Delta::from_millis(G15_RING_WAIT_MS) {
                return Err(ETIMEDOUT);
            }
            kernel::time::delay::fsleep(Delta::from_micros(50));
        }
        self.g15.perf.fw_flushes.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    /// Ends the jobs still running on a destroyed queue's channels, its
    /// compute channel `cl` and its render queue `rd`'s TA and 3D channels,
    /// as macOS 27.2 ends a dead process's 250 ms after it died (device
    /// control 0x29). Returns the commands sent; with `asahi.g15_kill=0`,
    /// none.
    ///
    /// 14.8.3's kext has the command but never arms its timer
    /// (`AGXCommandQueue::processExitTimeoutHandler`, `AGXG15C_1483`
    /// 0xfffffe0008e51724): device control 0x21 {+0x04 the job index (the
    /// job-slot object's +0x01), +0x05 a count of nodes 0xC0 bytes apart,
    /// +0x06 a cookie the firmware returns in event 0xD, +0x0E the first
    /// node}. The firmware zeroes each node's +0xA8 and asks for a context
    /// store (reason 0xC) of the channel's jobs on the GPU
    /// (`AGFA_ChannelConsumer` case 0x21, `armfw_g15c_1483`
    /// 0xfffffc0000007f9c).
    ///
    /// macOS names its notifiers, whose +0xA8 is the jobs' stale cutoff.
    /// Here that left a stored job held: the scheduler's gate
    /// (`sub_FFFFFC00000198D8`, 0x199cc) reads the cutoff through the job
    /// state's notifier and holds a stale stored job until every started
    /// job of its stamp index has retired, itself included
    /// (spec/agx-g15c/submission.md). So each channel's jobs read their
    /// cutoff from the channel's own kill word (CL +0x1B0, TA +0x1B8, 3D
    /// +0x1D0), and the command names that word less 0xA8 as its one node:
    /// the gate sees the job live and resumes it, and its context record,
    /// which reads the word, ends it as stale (`AGFA_Executor` 0x1a53c,
    /// 0x1a7c0). A stale 3D whose scene is live is still kicked, as a
    /// store-only pass. A TA stored mid-draw comes back stale with its scene
    /// live and ends at once (inferred: its finish reads a slot it never
    /// kicked, which the last occupant left idle). No host stop in 157
    /// kills: compute, fragment and vertex draws of 0.35 s and 1.5 s, and
    /// beside a live client; with `asahi.g15_kill=0` the 1.5 s draws gave 7
    /// host stops in 40 kills (#654-#656, 2026-11-19).
    ///
    /// The firmware reads its job table at the index with no check, so a
    /// command goes only for a channel set up since the last host stop,
    /// before its release (the queue still holds it) and once the firmware
    /// has set its index. This waits until it has consumed the commands
    /// (`G15_RING_WAIT_MS` at most; past that the firmware's consumer is
    /// stuck): until then it may still zero a word, so a channel whose
    /// command was not seen consumed is never reused (`kill_unsure`).
    ///
    /// 27.2's command (0x29, `processExitTimeoutHandler` 0xfffffe0008b667ec)
    /// is {+0x04 the job-slot object's FW VA, +0x0C a cookie, which event 0xC
    /// returns at +0x04}, and its context records have no cutoff pointer
    /// (`KILL_WORD`). The firmware's worker sets the object's +0x34
    /// (`sub_FFFFFC000003D380`, 0x3d49c), asks for the same reason-0xC
    /// stores and posts the event; the context record of every later job on
    /// a stamp index bound to the object reads +0x34 through the job table
    /// and ends the job as stale (`sub_FFFFFC0000018020` 0x19184 TA, 0x19410
    /// 3D, 0x1a440 CL), and the scheduler's gate holds no stale job
    /// (`sub_FFFFFC0000017B50`). Only the firmware's own reclaim of the job
    /// index clears +0x34 (`sub_FFFFFC00000152CC`), so a killed channel
    /// keeps `kill_unsure` and is released and freed, never reused
    /// (`g15_chans_retire`), once every kill sent has posted its event: the
    /// worker waits while the firmware is busy (its state bits 0x78), and
    /// would otherwise write a freed object (`g15_reclaim_dead`).
    pub(crate) fn g15_kill_queue(
        &self,
        cl: Option<&Arc<Mutex<G15ClChannel>>>,
        rd: Option<&Arc<Mutex<G15RdQueue>>>,
    ) -> u32 {
        if crate::module_parameters::g15_kill.value() == 0 || self.g15_fw_stopped() {
            return 0;
        }
        let mut chans: KVec<Arc<Mutex<G15ClChannel>>> = KVec::new();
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
            // flight, whose firmware then zeroes the kill word under the
            // thief's jobs, or after it, with the word left zeroed, as only
            // `g15_rd_chans_keep` arms it again. Either way the thief's jobs
            // end as stale without running.
            self.g15_rd_dead(rd);
            if let Some(r) = rd.lock().res.as_ref() {
                let _ = chans.push(r.ta.clone(), GFP_KERNEL);
                let _ = chans.push(r.d3.clone(), GFP_KERNEL);
            }
        }
        // The channels with a job unfinished, which alone get the command:
        // an idle one has nothing to end, and its kill word stays armed.
        let mut busy = [false; 3];
        {
            let pending = self.g15.pending.lock();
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
        let gen = self.g15.reset_gen.load(Ordering::Relaxed);
        let mut sent = 0;
        let mut end = None;
        for (c, _) in chans.iter().zip(busy).filter(|&(_, b)| b) {
            let mut ch = c.lock();
            #[ver(V < V27_2)]
            let Some(word) = ch.kill.as_ref().map(|k| k.gpu_va().get()) else {
                continue;
            };
            if ch.gen != gen {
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
            let cookie = self.g15.perf.kills_sent.fetch_add(1, Ordering::Relaxed);
            let mut b = [0u8; CTL::ver.entry];
            #[ver(V < V27_2)]
            {
                b[0..4].copy_from_slice(&0x21u32.to_le_bytes());
                b[4] = index;
                b[5] = 1;
                b[6..14].copy_from_slice(&cookie.to_le_bytes());
                b[14..22].copy_from_slice(&(word - 0xA8).to_le_bytes());
            }
            #[ver(V >= V27_2)]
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
                    end = Some(e);
                    sent += 1;
                }
                Err(e) => {
                    ch.kill_unsure = false;
                    self.g15.perf.kills_sent.fetch_sub(1, Ordering::Relaxed);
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
        #[ver(V < V27_2)]
        for c in chans.iter() {
            c.lock().kill_unsure = false;
        }
        sent
    }

    /// Sets a channel's kill word to all ones: no job is stale. Only while
    /// none of its jobs is in the firmware, and with no kill command
    /// pending, which could zero it again.
    pub(super) fn g15_kill_word_arm(ch: &G15ClChannel) {
        if let Some(k) = ch.kill.as_ref() {
            let p = k.raw_ptr().cast::<u64>();
            // SAFETY: the kill word's own aligned u64.
            unsafe { p.write_volatile(u64::MAX) };
            crate::mem::dc_civac(p.cast_const().cast::<u8>(), 8);
        }
    }

    /// Keeps an idle compute channel for reuse; it is never freed.
    fn g15_cl_chan_keep(&self, ch: Arc<Mutex<G15ClChannel>>) {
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
            Self::g15_kill_word_arm(&c);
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
    pub(crate) fn g15_cl_channel_put(&self, ch: Arc<Mutex<G15ClChannel>>) {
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

    /// Waits, holding no lock, until none of `chans` has `G15_STAMP_JOBS_WAIT`
    /// jobs in its stamp table, for `G15_RING_WAIT_MS` at most or until a
    /// firmware stop, which the caller waits out. The retire of a stalled
    /// queue needs the channel and ring locks a waiting submission would hold.
    pub(super) fn g15_wait_stamp_room(&self, chans: &[&Arc<Mutex<G15ClChannel>>]) -> Result {
        let start = Instant::<Monotonic>::now();
        let mut waited = false;
        loop {
            if self.crashed.load(Ordering::Relaxed) {
                return Err(ECANCELED);
            }
            if chans
                .iter()
                .all(|c| c.lock().in_table() < G15_STAMP_JOBS_WAIT)
                || self.g15_fw_stopped()
                || start.elapsed() >= Delta::from_millis(G15_RING_WAIT_MS)
            {
                if waited {
                    let us = start.elapsed().as_micros_ceil() as u64;
                    self.g15.perf.stamp_wait_us.fetch_add(us, Ordering::Relaxed);
                }
                return Ok(());
            }
            if !waited {
                waited = true;
                self.g15.perf.stamp_waits.fetch_add(1, Ordering::Relaxed);
            }
            kernel::time::delay::fsleep(Delta::from_micros(100));
        }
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
    pub(super) fn g15_ring_room(
        &self,
        k: usize,
        next: u32,
        ch: &G15ClChannel,
        queued: u32,
        records: u32,
    ) -> Result {
        let base = self.initdata.ring_area.raw_ptr();
        let rp = base
            .wrapping_add(fw::g15::RING_REGION2_OFF + 16 * k)
            .cast_const();
        let cur = ch.state.raw_ptr().wrapping_add(0x20).cast_const();
        let start = Instant::<Monotonic>::now();
        loop {
            // A stopped firmware takes nothing until it is resumed, and the
            // recovery needs the channel locks this submission holds: the
            // caller drops them, waits for the resume and submits again.
            if self.crashed.load(Ordering::Relaxed) {
                return Err(ECANCELED);
            }
            if self.g15_fw_stopped() {
                return Err(EAGAIN);
            }
            if ch.in_table() >= G15_STAMP_JOBS_MAX {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: stamp index {} has {} jobs in its stamp table\n",
                    ch.stamp_index,
                    ch.in_table()
                );
                return Err(EBUSY);
            }
            crate::mem::dc_civac(rp, 4);
            crate::mem::dc_civac(cur, 4);
            // SAFETY: in-bounds u32 reads of the ring region and the channel state.
            let (read, passed) = unsafe {
                (
                    rp.cast::<u32>().read_volatile(),
                    cur.cast::<u32>().read_volatile(),
                )
            };
            let free = (read % 256 + 255 - next) % 256;
            let used = queued.wrapping_sub(passed) % 256;
            if free > 0 && used + records < 256 {
                return Ok(());
            }
            if start.elapsed() >= Delta::from_millis(G15_RING_WAIT_MS) {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: ring {k} full (read {read:#x}, next {next:#x}) or stamp index {} slots full ({used} in use)\n",
                    ch.stamp_index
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
        ch.submitted == 0 || self.g15_cl_host_done(ch, last) || reached(ch.completed, last)
    }

    /// The last job submitted on `ch`, for a stamp barrier on another
    /// channel, or None once it has completed.
    pub(crate) fn g15_chan_after(&self, ch: &G15ClChannel) -> Option<G15After> {
        (!self.g15_chan_done(ch)).then(|| G15After {
            word: ch.fw_word_va(),
            host_word: va(&ch.words),
            index: ch.stamp_index,
            stamp: ch.submitted << 8,
            host: true,
        })
    }

    /// Sends a device-control command: its 0x38 bytes (27.2: 0x40) into the
    /// control ring's next entry, the ring's write index and the
    /// device-control doorbell, as the kext's `submitDeviceControl`. Under
    /// 27.2 a command that asserts power first bumps the power-assertion
    /// counter (channel table +0x18), as
    /// `incrementSchedulerGPUCorePwrAssertCounter`. The firmware consumes it
    /// at its own pace; returns the write index past it, for
    /// `g15_ctl_consumed`.
    pub(super) fn g15_ctl_send(&self, words: &[u32; CTL::ver.words]) -> Result<u32> {
        let storage = self.initdata.special_ring.raw_ptr();
        let ring = self.initdata.ring_area.raw_ptr();
        let rp = ring
            .wrapping_add(fw::g15::RING_REGION2_OFF + 0xC0)
            .cast_const();
        let mut next = self.g15.ctl_next.lock();
        crate::mem::dc_civac(rp, 4);
        // SAFETY: an in-bounds u32 read of the ring region.
        let read = unsafe { rp.cast::<u32>().read_volatile() };
        if (read % 256 + 255 - *next) % 256 == 0 {
            return Err(EBUSY);
        }
        #[ver(V >= V27_2)]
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
        self.g15_send(EP_DOORBELL, CTL::ver.bell)?;
        Ok(end)
    }

    /// Whether the firmware has consumed the device-control entry before
    /// write index `end`: the ring's read index has left the entries still
    /// pending. None is no entry.
    fn g15_ctl_consumed(&self, end: Option<u32>) -> bool {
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

    /// The read index of ring `k` if it holds entries the firmware has not
    /// consumed: its write index (the doorbell word) differs from it.
    pub(super) fn g15_ring_unconsumed(&self, k: usize) -> Option<u32> {
        let base = self.initdata.ring_area.raw_ptr();
        let wp = base.wrapping_add(k * fw::g15::RING_STRIDE);
        let rp = base.wrapping_add(fw::g15::RING_REGION2_OFF + 16 * k);
        crate::mem::dc_civac(wp.cast_const(), 4);
        crate::mem::dc_civac(rp.cast_const(), 4);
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
