// SPDX-License-Identifier: GPL-2.0-only

//! G15 render passes.
//!
//! A render pass is a TA job on its queue's TA channel and a 3D job on its
//! 3D channel. Both are staged at once: the 3D job first, behind a stamp
//! barrier on the TA job, then the TA job, whose doorbell starts the pair.
//! The two jobs share one notifier, and the pass is complete when its 3D
//! job is.
//!
//! Spec: render-firmware.md, render-job.md.

use super::*;
use kernel::workqueue::system_dfl;

/// How many passes ahead of the 3D jobs a TA that depends on none of them
/// may run. A kicked TA holds one of the TA class's slots, which every
/// queue's TAs share (19 at stage 2: past them the GPU stops), and a scene
/// one of the parameter buffer's 36 per-slot elements, until its 3D job
/// ends. Grim Dawn's 3D engine is as busy at 4 as at 8.
const G15_TA_AHEAD: u32 = 4;

/// A render queue's TA and 3D channels.
pub(crate) type G15RdChans = (Arc<G15Chan>, Arc<G15Chan>);

/// A render target's geometry (`AGXRenderTargetMemoryG15::halComputeGeometry`,
/// the G13 path's `TileInfo`): 32x32 pixel tiles of 32x32, 32x16 or 16x16
/// pixel utiles. A macrotile is `align(ceil(tiles / 4), 4)` tiles per axis.
#[derive(Clone, Copy)]
pub(crate) struct G15RdGeom {
    pub(super) w: u32,
    pub(super) h: u32,
    pub(super) layers: u32,
    pub(super) tiles_x: u32,
    pub(super) tiles_y: u32,
    /// Tiles per macrotile along x and y.
    pub(super) tpm_x: u32,
    pub(super) tpm_y: u32,
    /// Utiles per macrotile along x and y, and their product.
    pub(super) upm_x: u32,
    pub(super) upm_y: u32,
    pub(super) n: u32,
    /// The utile config (`0x10008`, `0x10148`): utile width / 16 in bits
    /// 12 up, height / 16 in bits 14 up, log2 of the sample count.
    pub(super) utile_config: u64,
    /// The utile's memory (`0x10050`, [`utile_memory`]).
    pub(super) utile_memory: u32,
}

/// The utile's tilebuffer memory as Metal gives it
/// (`RenderUSCStateLoader::emitDriverProgramArguments`,
/// AGXMetalG15X_M1_273 0x24de04e7c): its 2 KiB blocks in bits 5:0 and, with
/// 2 or 4 samples, a second count in bits 20:16, from its shape and the 32 B
/// units of a sample. What the second counts is not known.
fn utile_memory(w: u32, h: u32, samples: u32, sample_size: u32) -> u32 {
    let blocks = (w * h * samples * sample_size).div_ceil(2048);
    let units = (h / 4) * (w / 8) * (sample_size & !3).div_ceil(32);
    let second = match samples {
        4 => units >> 2,
        2 if (w, h) == (16, 16) => units.max(8) >> 3,
        2 => units.max(8) >> 4,
        _ => 0,
    };
    blocks & 0x3F | (second & 0x1F) << 16
}

impl G15RdGeom {
    pub(crate) fn new(
        w: u32,
        h: u32,
        layers: u32,
        samples: u32,
        utile_w: u32,
        utile_h: u32,
        sample_size: u32,
    ) -> Result<G15RdGeom> {
        if w == 0 || h == 0 || w > 16384 || h > 16384 || layers == 0 || layers > 2048 {
            return Err(EINVAL);
        }
        match (utile_w, utile_h) {
            (32, 32) | (32, 16) | (16, 16) => (),
            _ => return Err(EINVAL),
        }
        let samples_log2 = match samples {
            1 => 0,
            2 => 1,
            4 => 2,
            _ => return Err(EINVAL),
        };
        let (tiles_x, tiles_y) = (w.div_ceil(32), h.div_ceil(32));
        let tpm_x = tiles_x.div_ceil(4).next_multiple_of(4);
        let tpm_y = tiles_y.div_ceil(4).next_multiple_of(4);
        let (upm_x, upm_y) = (tpm_x * (32 / utile_w), tpm_y * (32 / utile_h));
        let geom = G15RdGeom {
            w,
            h,
            layers,
            tiles_x,
            tiles_y,
            tpm_x,
            tpm_y,
            upm_x,
            upm_y,
            n: upm_x * upm_y,
            utile_config: u64::from((utile_w / 16) << 12 | (utile_h / 16) << 14 | samples_log2),
            utile_memory: utile_memory(utile_w, utile_h, samples, sample_size),
        };
        // Each size in its range, and their product too.
        if !rt_fits(&geom) {
            return Err(EINVAL);
        }
        Ok(geom)
    }

    /// The region size: 5 bytes per utile of a macrotile, in words.
    pub(super) fn rgn_size(&self) -> u32 {
        (5 * self.n) >> 2
    }

    /// In `usize`, as `tpc_size`: a large layered target overflows `u32`
    /// (10 GiB at 16384x16384 with 2048 layers), and an overflow panics.
    pub(super) fn tilemap_size(&self) -> usize {
        0x50 * self.n as usize * self.layers as usize
    }

    /// The tail-pointer cache: 128 bytes per utile of each layer and
    /// cluster, the size macOS allocates (`halComputeGeometry`).
    pub(super) fn tpc_size(&self) -> usize {
        RT_CLUSTERS as usize * self.layers as usize * self.n as usize * 128
    }

    /// TE_SCREEN: the last tile on each axis.
    pub(super) fn te_screen(&self) -> u64 {
        u64::from((self.tiles_y - 1) << 12 | (self.tiles_x - 1))
    }

    /// ISP_MTILE_SIZE: utiles per macrotile, x and y.
    pub(super) fn mtile_size(&self) -> u64 {
        u64::from((self.upm_x & 0x3FF) << 16 | self.upm_y)
    }
}

/// A depth or stencil buffer (the ISP's load/store bases and strides).
#[derive(Clone, Copy, Default)]
pub(crate) struct G15RdZls {
    pub(crate) base: u64,
    pub(crate) comp_base: u64,
    pub(crate) stride: u64,
    pub(crate) comp_stride: u64,
}

/// One SLC range of a render pass's 3D job, the 3D start record's item at
/// `+0x98` + 16 i (count at `+0x198`) as the kext fills it
/// (`AGXCommandQueue::populateCommandHWDSIDData`): the firmware compiles each
/// into the job's range list (`sub_FFFFFC0000033F74`), the lines from `va` on
/// under `dsid`, `1 << shift` (shift at most 4) in bits 42 up of its second word.
#[derive(Clone, Copy, Default)]
pub(crate) struct G15SlcRange {
    pub(crate) va: u64,
    /// The size in 128-byte lines.
    pub(crate) lines: u32,
    pub(crate) dsid: u8,
    pub(crate) shift: u16,
}

/// The firmware's room for a 3D job's SLC ranges, and Metal's for a command
/// buffer's written ranges.
pub(crate) const G15_SLC_RANGES: usize = 16;

/// A render pass's inputs. Addresses are user VAs of the job's VM; None or 0
/// means none.
#[derive(Clone, Copy)]
pub(crate) struct G15RdCmd {
    pub(crate) geom: G15RdGeom,
    /// The VDM control stream (`0x1C880`), or None for a terminate-only one.
    pub(crate) vdm: Option<u64>,
    /// The background and end-of-tile programs (`0x15368`, `0x15370`,
    /// `0x15378`, `0x15380`): the binding, then the entry program's VA.
    pub(crate) bg: (u64, u64),
    pub(crate) eot: (u64, u64),
    /// The partial render's background (it reloads the tiles a partial
    /// render stored) and end-of-tile programs, in the same form. The
    /// firmware puts them in place of `bg` and `eot` only for partial
    /// renders.
    pub(crate) partial_bg: (u64, u64),
    pub(crate) partial_eot: (u64, u64),
    /// Process empty tiles (tile config bit 16).
    pub(crate) process_empty: bool,
    /// The TA waits for the previous 3D job's host word
    /// (`DRM_ASAHI_RENDER_WAIT_STORES`).
    pub(crate) wait_stores: bool,
    /// The TA depends on no earlier 3D job (`DRM_ASAHI_RENDER_OVERLAP_VERTEX`):
    /// it waits on the 3D job `G15_TA_AHEAD` passes back.
    pub(crate) overlap_vertex: bool,
    /// The barrier on the queue's compute work holds the 3D job alone
    /// (`DRM_ASAHI_RENDER_COMPUTE_FRAGMENT`).
    pub(crate) compute_fragment: bool,
    /// A barrier on the queue's compute work is met at that work's retire
    /// (`DRM_ASAHI_RENDER_BARRIER_RETIRE`).
    pub(crate) barrier_retire: bool,
    /// The vertex stage passes object (task) payloads to mesh programs: the
    /// TA job names the queue's payload buffer
    /// (`DRM_ASAHI_RENDER_MESH_PAYLOAD`).
    pub(crate) mesh_payload: bool,
    pub(crate) multisamplectl: u64,
    pub(crate) zls_pixels: u64,
    pub(crate) zls_ctrl: u64,
    pub(crate) bgobjdepth: u32,
    pub(crate) bgobjvals: u32,
    pub(crate) depth: G15RdZls,
    pub(crate) stencil: G15RdZls,
    pub(crate) scissor: u64,
    pub(crate) dbias: u64,
    pub(crate) oclqry: u64,
    /// The ISP control word (`0x15020`): `0xC000`, with bit 18 for integer
    /// depth bias.
    pub(crate) isp_ctl: u64,
    pub(crate) merge_x: u32,
    pub(crate) merge_y: u32,
    /// The user timestamps of the TA and 3D halves (start, end): kernel VAs
    /// of slots in the client's timestamp buffers, 0 for none.
    pub(crate) ts_ta: (u64, u64),
    pub(crate) ts_3d: (u64, u64),
    /// The 3D job's SLC ranges, the first `slc_count`.
    pub(crate) slc: [G15SlcRange; G15_SLC_RANGES],
    pub(crate) slc_count: u32,
    /// The fragment attachment list's length, 0 with none: what a counter
    /// session's pass selector reads (`pickatt=`).
    pub(crate) atts: u32,
    /// The vertex and fragment stages' ray-unit state
    /// (`DRM_ASAHI_RENDER_RAY_QUERY_VERTEX`, `_FRAGMENT`), checked by the
    /// submit path, which sized the queue's render pool for both.
    pub(crate) rq_ta: Option<G15ClRq>,
    pub(crate) rq_3d: Option<G15ClRq>,
}

/// One job of a render pass, TA or 3D: its job state, its own notifier
/// when it has no pass notifier, and its stream and the records published
/// ahead of it (`recs`): a stamp barrier (a 3D job's on its TA job, a TA
/// job's on the queue's previous 3D job), a TA job's on the queue's last
/// compute job and on other queues' jobs (`queue::G15_XQ`), then a TA job's
/// parameter-manager record (PMRebuild or PMGrow).
pub(crate) struct G15RdJob {
    pub(crate) job_state: fw::types::GpuArray<u8>,
    /// The job's times (`perf::TIMES_SIZE`).
    pub(crate) times: fw::types::GpuArray<u8>,
    pub(super) recs: G15Recs,
    /// Boxed: a pass's jobs share its notifier.
    pub(super) _notifier: Option<KBox<G15Notifier>>,
    pub(crate) stamp: u32,
    /// The UMA pool the job registers.
    pub(super) uma: G15UmaRef,
}

impl G15RdJob {
    /// The record slots the job takes: its job state, and the records ahead.
    pub(super) fn records(&self) -> u32 {
        1 + self.recs.len()
    }
}

/// The link of a pass's TA and 3D jobs: the notifier they share, the other
/// job's stamp, and what the job's stamp barrier waits for.
#[derive(Clone, Copy)]
pub(super) struct G15RdLink {
    /// The pass notifier's VA, or None for a notifier per job.
    pub(super) ntf: Option<u64>,
    /// The other job's stamp index and stamp.
    pub(super) other_index: u32,
    pub(super) other_stamp: u32,
    /// The firmware stamp word, stamp index and stamp a stamp barrier ahead
    /// of the job waits for, or a word of 0 for no barrier: for a 3D job its
    /// TA job, for a TA job the queue's previous 3D job. `wait_host_word` is
    /// the same channel's host stamp word.
    pub(super) wait_word: u64,
    pub(super) wait_host_word: u64,
    pub(super) wait_index: u32,
    pub(super) wait_stamp: u32,
    /// The barrier tests the awaited index's host stamp word, which the
    /// firmware polls, as the kext's does for an index that last ran another
    /// context, not the firmware word its DAG links a waiter to.
    pub(super) wait_host: bool,
}

/// What a render queue runs its passes on: a TA and 3D channel pair and a
/// parameter buffer in the queue's VM. Stamp indices and buffer IDs are few
/// (127 and 63), so an idle queue gives them up (`g15_rd_steal`) and takes a
/// set again at its next pass, as macOS moves an idle stamp index to another
/// channel and binds a buffer ID per TA job.
pub(crate) struct G15RdRes {
    pub(super) ta: Arc<G15Chan>,
    pub(super) d3: Arc<G15Chan>,
    pub(super) pb: Arc<G15Pb>,
}

/// A queue's render state: its channels and parameter buffer while it has
/// them, and the number of passes run on that buffer.
pub(crate) struct G15RdQueue {
    /// The queue's render pool, which its TA and 3D jobs register; None
    /// for the device's TA and 3D pools.
    pub(super) uma: Option<Arc<G15Uma>>,
    pub(super) res: Option<G15RdRes>,
    /// The passes since the queue took its parameter buffer, which the scene
    /// index follows (`PB_SCENES`).
    pub(super) passes: u64,
    /// The VM's allocator, which parameter buffers come from.
    pub(super) valloc: Arc<Mutex<alloc::DefaultAllocator>>,
    /// The allocator the parameter buffer grows from; None once growing
    /// failed.
    pub(super) ualloc: Option<Arc<Mutex<alloc::DefaultAllocator>>>,
    /// When the queue last took its resources or ran a pass, in jiffies
    /// (`g15_jiffies`): a queue used within `G15_RD_STEAL_MS` keeps them.
    pub(super) used: u64,
    /// When the buffer's statistics were last read (`g15_pb_grow`).
    pub(super) checked: Option<Instant<Monotonic>>,
    /// The buffer grew since the last TA job: the next carries PMGrow.
    pub(super) grown: bool,
    /// The blocks of the next buffer, for a pass the poller runs.
    blocks: Arc<Mutex<G15PbBlocks>>,
    /// The last pass's notifier, with its TA channel's stamp index: the next
    /// pass of the submission joins it if it runs on the same list.
    pub(super) ntf: Option<(Arc<G15Notifier>, u32)>,
    /// The host stop the queue's parameter buffer was last started after
    /// (`G15State::reset_gen`).
    pub(super) epoch: u32,
    /// The process that made the queue: its channels' owner. A queue takes
    /// them from a worker, whose pid is not the submitter's.
    owner: u32,
    /// The queue is destroyed (`g15_rd_queue_put`), or its jobs are being
    /// killed (`g15_kill_queue`): a pass that runs after that takes no
    /// channels, which nothing would give back or steal.
    dead: bool,
    /// The queue's priority: its channels' form and ring row.
    prio: G15Prio,
    /// When it last took its resources, in jiffies.
    since: u64,
    /// Its place in line while its pass waits for a pair (`G15Line`), and
    /// whether it still has one, which it gives up.
    place: Option<G15Place>,
    gives: bool,
    /// Its passes at the firmware, which give it its place there (`G15Busy`),
    /// when it last took one, in jiffies, and its place in that line, with
    /// whether it still has the one and gives it up.
    passes_at: Arc<G15Passes>,
    placed: u64,
    turn: Option<G15Place>,
    yields: bool,
}

/// How long a render queue keeps its pair, or its place at the firmware
/// (`G15Places`), before it gives it up to one in line (`G15Line`), busy or
/// not. The taker starts a parameter buffer anew, so turns are not to follow
/// each other pass by pass.
const G15_RD_TURN_MS: u32 = 20;

/// How long a render queue keeps its resources after it last used them, its
/// passes done or not: no queue loses them between taking them and running
/// its next pass.
const G15_RD_STEAL_MS: u32 = 100;

/// The jiffies now: a load of the tick count, where a clock read is a
/// counter read behind an ISB, for what is timed in milliseconds.
pub(crate) fn g15_jiffies() -> u64 {
    // SAFETY: the kernel's tick count, a naturally aligned word that only
    // the tick writes.
    unsafe { core::ptr::read_volatile(&raw const kernel::bindings::jiffies) as u64 }
}

impl G15RdQueue {
    /// The 3D channel, if the queue has one: a pass is complete when its 3D
    /// job is.
    pub(crate) fn d3(&self) -> Option<&Arc<G15Chan>> {
        self.res.as_ref().map(|r| &r.d3)
    }

    /// Whether its channels have room for a pass, as one without them has
    /// (`G15Chan::stamp_room`).
    pub(crate) fn stamp_room(&self) -> bool {
        self.res
            .as_ref()
            .is_none_or(|r| r.ta.stamp_room() && r.d3.stamp_room())
    }

    /// Whether the blocks of the queue's next buffer are made: asks for them
    /// if not, and `EAGAIN` until they are.
    fn blocks_ready(&self) -> Result {
        let mut b = self.blocks.lock();
        match &*b {
            G15PbBlocks::None => {}
            G15PbBlocks::Asked(_) => return Err(EAGAIN),
            G15PbBlocks::Made(Ok(_)) => return Ok(()),
            G15PbBlocks::Made(Err(e)) => {
                let e = *e;
                *b = G15PbBlocks::None;
                return Err(e);
            }
        }
        let (blocks, ualloc) = (self.blocks.clone(), self.valloc.clone());
        system_dfl().try_spawn(GFP_KERNEL, move || {
            let made = G15PbBlocks::Made(pb_first_blocks(&ualloc));
            let mut b = blocks.lock();
            // Not over those `blocks_make` made meanwhile: these can have failed.
            let old = match &*b {
                G15PbBlocks::Made(Ok(_)) => made,
                _ => core::mem::replace(&mut *b, made),
            };
            drop(b);
            drop(old);
        })?;
        *b = G15PbBlocks::Asked(g15_jiffies());
        Err(EAGAIN)
    }

    /// Whether the queue waits for blocks that have not come in
    /// [`PB_BLOCKS_MS`].
    pub(crate) fn blocks_late(&self) -> bool {
        let late = |t: u64| {
            g15_jiffies().wrapping_sub(t) >= kernel::time::msecs_to_jiffies(PB_BLOCKS_MS) as u64
        };
        !self.dead
            && self.res.is_none()
            && matches!(*self.blocks.lock(), G15PbBlocks::Asked(t) if late(t))
    }

    /// Makes the blocks of the queue's next buffer, without those made or
    /// asked for.
    fn blocks_make(&self) -> Result {
        if let G15PbBlocks::Made(Ok(_)) = &*self.blocks.lock() {
            return Ok(());
        }
        let made = G15PbBlocks::Made(Ok(pb_first_blocks(&self.valloc)?));
        let old = core::mem::replace(&mut *self.blocks.lock(), made);
        drop(old);
        Ok(())
    }

    /// The blocks of the queue's next buffer: those made for it, else new
    /// ones.
    fn blocks_take(&self) -> Result<fw::types::GpuArray<u8>> {
        {
            let mut b = self.blocks.lock();
            match core::mem::replace(&mut *b, G15PbBlocks::None) {
                G15PbBlocks::Made(made) => return made,
                other => *b = other,
            }
        }
        pb_first_blocks(&self.valloc)
    }

    /// Moves the queue's passes not yet rung to the render pool `uma`,
    /// returning the one it had: a larger pool for a ray query's SCS. Rung
    /// passes keep the pool their jobs registered (`G15RdJob::uma`).
    pub(crate) fn set_uma(&mut self, uma: Arc<G15Uma>) -> Option<Arc<G15Uma>> {
        self.uma.replace(uma)
    }
}

/// A submitted render pass's buffers, kept until its 3D job retires.
pub(crate) struct G15RdPass {
    pub(super) ta: G15RdJob,
    pub(super) d3: G15RdJob,
    /// The pass's notifier, shared by its TA and 3D jobs.
    pub(super) notifier: Arc<G15Notifier>,
    pub(super) rt: G15Rt,
    pub(super) pb: Arc<G15Pb>,
    /// The pass's scene record index in its parameter buffer.
    pub(super) scene: usize,
    /// The target's geometry, for the recovery dump.
    pub(super) geom: G15RdGeom,
}

impl G15RdPass {
    /// Marks the pass's scene aborted, as the firmware's post-recovery walk
    /// (`AGFA_IRQPostRecovery`) does for each TA job left in its channel
    /// table and in an active slot, which it marks done without running it;
    /// a host stop skips the walk. The 3D job then skips the scene and still
    /// counts as run; a TA job that kicks again clears the mark and runs as
    /// usual. Otherwise the 3D job of a TA job that never ran reads a
    /// tilemap nothing wrote and faults.
    pub(super) fn abort_scene(&self) {
        let p = self
            .pb
            .scenes
            .raw_ptr()
            .wrapping_add(self.scene % PB_SCENES * 0x80 + 0x38);
        // SAFETY: an in-bounds u32 of the buffer's own scene record.
        unsafe { p.cast::<u32>().write_volatile(1) };
        crate::mem::dc_civac(p.cast_const(), 4);
    }

    /// The GPU VA range of the pass's parameter buffer's first blocks (the
    /// grown ones are not included: their list is behind a sleeping lock).
    pub(super) fn pb_blocks(&self) -> (u64, u64) {
        let b = self.pb.blocks.gpu_va().get();
        (b, b + self.pb.blocks.len() as u64)
    }

    /// The pass's parameter buffer's lists (`G15PbState::lists`).
    pub(super) fn pb_lists(&self, ring: [u32; 2]) -> [u32; 6] {
        self.pb.lists(ring)
    }

    /// The pass's parameter buffer's partial renders (requested, done) and
    /// statistics (`G15PbState::partials`, `G15PbState::stats`).
    pub(super) fn pb_use(&self) -> ((u32, u32), [u32; 5]) {
        (self.pb.partials(), self.pb.stats())
    }

    /// The pass's parameter-buffer counters, for diagnostics: the buffer's
    /// ID, then the firmware's 3D completions, TA completions, TA jobs in
    /// flight and post-recovery gate, and the 3D jobs the host submitted.
    pub(super) fn pb_counts(&self) -> (u32, [u32; 5]) {
        let pb = &self.pb;
        crate::mem::dc_civac(pb.info.raw_ptr().cast_const(), 0x20);
        crate::mem::dc_civac(pb.counter.raw_ptr().cast_const(), 4);
        // SAFETY: in-bounds u32 reads of the buffer's own info and counter.
        let c = unsafe {
            let i = pb.info.raw_ptr() as *const u32;
            [
                i.read_volatile(),
                i.add(4).read_volatile(),
                i.add(5).read_volatile(),
                i.add(6).read_volatile(),
                pb.submitted_3d((pb.counter.raw_ptr() as *const u32).read_volatile()),
            ]
        };
        (pb.id, c)
    }
}

#[versions(AGX)]
impl GpuManager::ver {
    /// Adds to `recs` the stamp barrier for the job with stamp `stamp` and
    /// ID `id` that `link` asks for, met when the firmware stamp word
    /// `link.wait_word` reaches `link.wait_stamp`; the job's channel parks
    /// until then. Nothing when the link waits for nothing.
    pub(super) fn g15_stamp_barrier(
        &self,
        recs: &mut G15Recs,
        link: &G15RdLink,
        stamp: u32,
        id: u32,
    ) -> Result {
        if link.wait_word == 0 {
            return Ok(());
        }
        let a = G15After {
            word: link.wait_word,
            host_word: link.wait_host_word,
            index: link.wait_index,
            stamp: link.wait_stamp,
            host: link.wait_host,
        };
        self.g15_barrier_put(recs, a, a.host, stamp, id)
    }

    /// Adds to `recs` a type-4 stamp barrier record (`setupBarrierCommand`,
    /// 0x40 bytes) for the job with stamp `stamp` and ID `id` on `a`, tested
    /// on its channel's host stamp word when `host`, else on its firmware
    /// stamp word.
    pub(super) fn g15_barrier_put(
        &self,
        recs: &mut G15Recs,
        a: G15After,
        host: bool,
        stamp: u32,
        id: u32,
    ) -> Result {
        let r = recs.push()?;
        let o = &BARRIER::ver;
        r.u32(0x00, 4);
        r.u64(0x04, if host { a.host_word } else { a.word });
        r.u64(0x0C, a.word);
        r.u32(0x14, a.stamp);
        r.u32(o.index, a.index);
        r.u32(o.own_stamp, stamp);
        // The job ID, a u64.
        r.u64(o.job_id, u64::from(id));
        r.u32(o.host, u32::from(host));
        if let Some(z) = o.zero {
            r.u32(z, 0);
        }
        r.u32(o.last, 0);
        // `job_fw`, write-back for the firmware: no clean (`g15_rd_stage`).
        Ok(())
    }

    /// Allocates a notifier for `kicks` kicks under `key`.
    pub(crate) fn g15_notifier_new(&self, key: u32, kicks: u32) -> Result<G15Notifier> {
        let (node, count) = {
            let mut guard = self.alloc.lock();
            let node = guard
                .job_fw
                .array_empty_tagged::<u8>(NTF::ver.size, b"NTFY")?;
            (node, guard.fw_nc.array_empty_tagged::<u8>(4, b"NTFC")?)
        };
        let n = G15Notifier {
            node,
            count,
            key: core::sync::atomic::AtomicU32::new(key),
            epoch: core::sync::atomic::AtomicU32::new(0),
        };
        n.start(key, kicks);
        Ok(n)
    }

    /// Stages `job` on `ch`: its records into the channel's record slots,
    /// the parameter-manager record first, and one entry at the ring's
    /// cursor in `rings` (the locked write indices), whose command ID is the
    /// slot cursor after them. Returns the ring's next write index, which
    /// `g15_rd_publish` shows to the firmware under the same lock.
    ///
    /// The caller has found room for the job with `g15_ring_room`. A pass
    /// checks both rings before it writes either, so that it never leaves
    /// half a pass behind.
    pub(super) fn g15_rd_stage(
        &self,
        rings: &mut [u32; fw::g15::RINGS],
        ch: &mut G15ClChannel,
        job: &G15RdJob,
        ring: usize,
        class: u32,
    ) -> u32 {
        let mut slot = ch.submitted_records;
        // `Iterator::chain`: `pin_init::Init` has a `chain` for every type.
        let records = Iterator::chain(job.recs.ahead(), [va(&job.job_state)]);
        for r in records {
            W::of(&ch.chan_cached).u64((slot % 256) as usize * 8, r);
            slot = slot.wrapping_add(1);
        }
        // Both wrap (`g15_cl_submit`).
        ch.submitted_records = slot;
        ch.submitted = ch.submitted.wrapping_add(1);
        let now = self.g15.perf.fw_now();
        W::of(&job.times).u64(16, now);
        // The job state, stream and records need no clean: the firmware maps
        // them write-back (Attr0), cleans and invalidates each before it
        // reads it, and its line fills snoop this CPU's caches, as the
        // kext's plain stores and `dmb` rely on (and the record slots above,
        // never cleaned). The publish's `sync()` orders them before the
        // index. `times` is `fw_nc`, Attr2 for the firmware: its
        // non-cacheable reads do not snoop, so it is cleaned.
        crate::mem::dc_civac_nb(job.times.raw_ptr().cast_const(), TIMES_SIZE);
        core::sync::atomic::fence(Ordering::Release);
        job.uma.count_submit();
        let idx = rings[ring];
        rings[ring] = (idx + 1) % 256;
        self.g15_ring_entry(
            ring,
            idx,
            now,
            va(&ch.state),
            class,
            (slot % 256) as u16,
            ch.stamp_index as u8,
        );
        (idx + 1) % 256
    }

    /// Shows the staged entries to the firmware by storing the rings' write
    /// indices together and cleaning them together.
    ///
    /// The entries are cleaned first and the indices follow, as the kext
    /// stores an index after a `dmb`. A pass's 3D entry, which waits for its
    /// TA job's stamp, goes before the TA entry: a consumer that takes the
    /// 3D entry with the TA entry still unseen stops there for good, so the
    /// two indices change within a few tens of nanoseconds.
    pub(super) fn g15_rd_publish(&self, rings: &[(usize, u32)]) {
        // Every clean and scratch store of the pass's records and entries,
        // issued with no barrier, completes before an index shows them.
        crate::mem::sync();
        let mut words = [core::ptr::null::<u8>(); 2];
        for (i, &(ring, next)) in rings.iter().enumerate() {
            self.g15_ring_index(ring, next);
            words[i] = self
                .g15_ring_base(ring)
                .wrapping_add(ring * fw::g15::RING_STRIDE)
                .cast_const();
        }
        // Both rings of one row: in RAM or both in the scratch. RAM's indices
        // are cleaned, complete before the doorbell. The scratch is device
        // memory: the bell's `dmb oshst` orders the stores before its mailbox
        // write (`g15_send_ordered`), and the rings lock's release before a
        // later publish's on another CPU.
        if rings
            .iter()
            .all(|(k, _)| self.g15.scratch.ring(*k).is_none())
        {
            crate::mem::dc_civac_each(&words[..rings.len()]);
        }
    }

    /// Submits a render pass on `pb`: stages the 3D job's entry and the TA
    /// job's, counts the 3D job in the buffer, publishes both indices
    /// together and, when `bell`, rings the TA class (else the caller rings
    /// it later: `G15Run::advance`). `rt_gen` is the recovery its
    /// TA-only buffers were zeroed for (`G15RtShared::clear_ta_state`).
    /// The pass's two kicks go to `ntf` only once nothing can fail it, as a
    /// compute job's (`g15_cl_submit`): raised across the wait for ring
    /// room, which can fail, they would keep the notifier's previous pass
    /// from being done, its host word unwritten, until the walk after some
    /// later job.
    /// Returns the notifier's kicks with the pass's and the submission in
    /// transit, for `g15_track`.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn g15_rd_submit_pass(
        &self,
        pb: &G15PbState,
        d3: &mut G15ClChannel,
        dj: &G15RdJob,
        ta: &mut G15ClChannel,
        tj: &G15RdJob,
        ntf: &G15Notifier,
        rt_gen: u32,
        bell: bool,
    ) -> Result<(u32, G15Transit<'_>)> {
        // The command rings of the pair's row: the TA's (class 0) and the
        // 3D's (class 1). Both channels were made for one priority.
        let row = ta.prio.row();
        let (ta_ring, d3_ring) = (fw::g15::ring(row, 0), fw::g15::ring(row, 1));
        let mut rings = self.g15.rings.lock();
        // Room for both first: a 3D entry staged without its TA entry would
        // go out with the next pass and wait for good.
        self.g15_ring_room(
            d3_ring,
            rings[d3_ring],
            d3,
            d3.submitted_records,
            dj.records(),
        )?;
        self.g15_ring_room(
            ta_ring,
            rings[ta_ring],
            ta,
            ta.submitted_records,
            tj.records(),
        )?;
        // A whole recovery since then zeroed only the sets of the passes in
        // flight: this one's would be zeroed at its queue's next pass, under
        // this TA. It is built again, as after a stop.
        if self.g15.rt_gen.load(Ordering::Relaxed) != rt_gen {
            return Err(EAGAIN);
        }
        let transit = self.g15_transit();
        let kicks = ntf.add_kicks(2);
        let n3 = self.g15_rd_stage(&mut rings, d3, dj, d3_ring, 1);
        let nt = self.g15_rd_stage(&mut rings, ta, tj, ta_ring, 0);
        pb.count_3d();
        self.g15_rd_publish(&[(d3_ring, n3), (ta_ring, nt)]);
        drop(rings);
        if bell {
            self.g15_bell(row, 0);
        }
        Ok((kicks, transit))
    }

    /// Allocates a render queue's TA and 3D channels, or fails with `EBUSY` for
    /// want of two indices.
    ///
    /// They share one notifier list, as on macOS
    /// (`AGXCommandQueue::allocate3DWorkQueue`), so that the 3D job's
    /// post-processing walks the pass notifier the TA job's kick inserted.
    /// With a list each, a TA job post-processed before its 3D job leaves
    /// the notifier unflushed: the firmware stamp moves, the host stamp
    /// never does and no completion event comes.
    pub(super) fn g15_rd_chans_new(&self, prio: G15Prio) -> Result<(G15ClChannel, G15ClChannel)> {
        let ids = &self.g15.stamp_ids;
        let [ta, d3] = ids.lock().take_pair()?;
        let ta = self
            .g15_channel_new(ta, false, prio)
            .inspect_err(|_| ids.lock().give(d3))?;
        let mut d3 = self.g15_channel_new(d3, false, prio)?;
        d3.list_va = ta.chan_list.gpu_va().get();
        // SAFETY: +0x10, the notifier-list header's VA, is an in-bounds u64
        // of the 3D channel's own state block.
        unsafe {
            d3.state
                .raw_ptr()
                .add(0x10)
                .cast::<u64>()
                .write_volatile(d3.list_va);
        }
        Ok((ta, d3))
    }

    /// Sets up a queue's render state, with no channels or parameter buffer
    /// yet: its first pass takes them (`g15_rd_res_get`). `ualloc` is the
    /// queue's VM allocator (its kernel range must reach into
    /// [64 GiB, 576 GiB)), `uma` the queue's render pool if it has one,
    /// `prio` its priority.
    pub(crate) fn g15_rd_queue_new(
        &self,
        ualloc: &Arc<Mutex<alloc::DefaultAllocator>>,
        uma: Option<Arc<G15Uma>>,
        prio: G15Prio,
    ) -> Result<G15RdQueue> {
        Ok(G15RdQueue {
            uma,
            res: None,
            passes: 0,
            valloc: ualloc.clone(),
            ualloc: Some(ualloc.clone()),
            used: g15_jiffies(),
            checked: None,
            grown: false,
            blocks: Arc::pin_init(new_mutex!(G15PbBlocks::None, "g15_pb_blocks"), GFP_KERNEL)?,
            ntf: None,
            epoch: self.g15.reset_gen.load(Ordering::Relaxed),
            owner: kernel::current!().group_leader().pid() as u32,
            dead: false,
            prio,
            since: 0,
            place: None,
            gives: false,
            passes_at: G15Passes::new(self.g15.places.clone())?,
            placed: 0,
            turn: None,
            yields: false,
        })
    }

    /// Adds a new queue's render state to the live ones.
    pub(crate) fn g15_rd_queue_add(&self, rd: &Arc<Mutex<G15RdQueue>>) -> Result {
        self.g15.rd_live.lock().push(rd.clone(), GFP_KERNEL)?;
        Ok(())
    }

    /// Keeps an idle channel pair for reuse. A pair is never freed: the
    /// firmware's job table holds each channel's job-slot object.
    pub(super) fn g15_rd_chans_keep(&self, pair: G15RdChans) {
        // A pair whose kill was not seen consumed is never reused, as a
        // compute channel (`g15_cl_chan_keep`).
        // One channel locked at a time.
        if pair.0.lock().kill_unsure || pair.1.lock().kill_unsure {
            dev_err!(
                self.dev.as_ref(),
                "G15: a render channel pair whose kill was not seen consumed is never reused\n"
            );
            core::mem::forget(pair);
            return;
        }
        let mut pool = self.g15.free_rd_chans.lock();
        if pool.reserve(1, GFP_KERNEL).is_err() {
            dev_err!(
                self.dev.as_ref(),
                "G15: cannot keep a render channel pair\n"
            );
            core::mem::forget(pair);
            return;
        }
        let _ = pool.push(pair, GFP_KERNEL);
    }

    /// Takes the channel pair of a live queue that has not used it for
    /// `G15_RD_STEAL_MS`, waits for a place at the firmware or gives the pair
    /// up to those in line (`g15_rd_gives`), and whose jobs have all retired
    /// and completed (as their fences saw it: the queue's next compute command
    /// after a render one waits for nothing once the pair has gone); that
    /// queue takes a set again at its next pass. Its parameter buffer goes,
    /// and the buffer's ID with the last pass that holds it. The caller's own
    /// queue, which it has locked, is passed over, and so is a pair whose kill
    /// was not seen consumed (`G15ClChannel::kill_unsure`), as
    /// `g15_rd_chans_keep` never reuses one.
    pub(super) fn g15_rd_steal(&self, ok: impl Fn(G15Prio) -> bool) -> Option<G15RdChans> {
        let res = {
            let live = self.g15.rd_live.lock();
            let mut res = None;
            for rd in live.iter() {
                let Some(mut q) = rd.try_lock() else {
                    continue;
                };
                let Some(r) = q.res.as_ref() else {
                    continue;
                };
                // One that waits for a place at the firmware runs nothing.
                if !q.gives
                    && q.turn.as_ref().is_none_or(|_| q.passes_at.any())
                    && g15_jiffies().wrapping_sub(q.used)
                        < kernel::time::msecs_to_jiffies(G15_RD_STEAL_MS) as u64
                    || !{
                        let ta = r.ta.lock();
                        Self::g15_chan_idle(&ta) && !ta.kill_unsure && ok(ta.prio)
                    }
                    || !{
                        let d3 = r.d3.lock();
                        Self::g15_chan_idle(&d3) && self.g15_chan_done(&d3) && !d3.kill_unsure
                    }
                    || !self.g15_chans_drained([&r.ta, &r.d3])
                {
                    continue;
                }
                self.g15_pb_unregister(&q);
                res = q.res.take();
                if core::mem::take(&mut q.gives) {
                    if let Some(p) = q.place.as_ref() {
                        p.gave();
                    }
                    self.g15.perf.line_given.fetch_add(1, Ordering::Relaxed);
                }
                break;
            }
            res
        };
        // The buffer is dropped with no lock held.
        res.map(|r| (r.ta, r.d3))
    }

    /// A parameter buffer ID (1..63), or `EBUSY`.
    fn g15_pb_id_take(&self) -> Result<u32> {
        let mut ids = self.g15.pb_ids.lock();
        let free = !*ids;
        if free == 0 {
            return Err(EBUSY);
        }
        let i = free.trailing_zeros();
        *ids |= 1u64 << i;
        Ok(i)
    }

    /// Whether queue `q`, about to run a submission's first pass, is to hold
    /// it back and give its pair up to one in line: it had it for
    /// `G15_RD_TURN_MS` and one more is owed (`G15Line::owed`). It gets in line
    /// behind them; `g15_rd_steal` takes the pair once its passes are done.
    /// Served by another pair meanwhile, they leave it its own.
    pub(crate) fn g15_rd_gives(&self, q: &mut G15RdQueue) -> bool {
        // None in line, itself included: the rule.
        if self.g15.line.is_empty() {
            return false;
        }
        let Some(pair) = q.res.as_ref().map(|r| r.ta.lock().prio) else {
            return false;
        };
        if !q.gives
            && g15_jiffies().wrapping_sub(q.since)
                < kernel::time::msecs_to_jiffies(G15_RD_TURN_MS) as u64
        {
            return false;
        }
        let gives = self.g15.line.owed(q.place.as_ref(), pair);
        if gives && !q.gives {
            // With no memory for a place it runs on.
            let Ok(p) = self.g15.line.join(q.prio, Some(pair)) else {
                return false;
            };
            q.place = Some(p);
        } else if !gives {
            q.place = None;
        }
        q.gives = gives;
        gives
    }

    /// Takes queue `q` out of the line: its held-back submission failed.
    pub(crate) fn g15_rd_leave(&self, q: &mut G15RdQueue) {
        q.gives = false;
        q.place = None;
        q.yields = false;
        q.turn = None;
    }

    /// A place at the firmware (`G15Places`) for a run of queue `q`, before its
    /// first pass, or None while it waits for one, in line. It comes before
    /// the queue's pair, which is lent meanwhile.
    ///
    /// The rule is a queue with passes there, or a free place, and none in
    /// line. A queue that had its place for `G15_RD_TURN_MS` without a pause
    /// gives it up if one more is owed, as a pair (`g15_rd_gives`): the run is
    /// held back until its passes are done and those before it had theirs.
    /// One of a stage-0 priority counts and never waits.
    pub(crate) fn g15_rd_place(&self, q: &mut G15RdQueue) -> Option<G15Busy> {
        let stage0 = q.prio.row() == 0;
        let line = &self.g15.places.line;
        if !stage0 && !line.is_empty() {
            if q.passes_at.any() {
                let over = q.yields
                    || g15_jiffies().wrapping_sub(q.placed)
                        >= kernel::time::msecs_to_jiffies(G15_RD_TURN_MS) as u64;
                if over && line.owed(q.turn.as_ref(), q.prio) {
                    if !q.yields {
                        q.turn = line.join(q.prio, Some(q.prio)).ok();
                        q.yields = q.turn.is_some();
                    }
                    if q.yields {
                        return None;
                    }
                    // With no memory for a place in line it runs on.
                } else {
                    // Those before it were served by others.
                    q.turn = None;
                    q.yields = false;
                }
            } else {
                if core::mem::take(&mut q.yields) {
                    if let Some(p) = q.turn.as_ref() {
                        p.gave();
                    }
                }
                if !line.first(q.turn.as_ref(), q.prio) {
                    if q.turn.is_none() {
                        q.turn = line.join(q.prio, None).ok();
                    }
                    return None;
                }
            }
        }
        let Some((busy, first)) = G15Busy::new(&q.passes_at, stage0) else {
            // With no memory for a place in line, at a later try.
            if q.turn.is_none() {
                q.turn = line.join(q.prio, None).ok();
            }
            return None;
        };
        if first {
            q.placed = g15_jiffies();
        }
        q.yields = false;
        if let Some(p) = q.turn.take() {
            self.g15
                .perf
                .place_max_us
                .fetch_max(p.waited().as_micros_ceil() as u64, Ordering::Relaxed);
        }
        Some(busy)
    }

    /// Gives queue `q` a channel pair and a parameter buffer if it has none
    /// (`g15_rd_res_take`). `EAGAIN` while the buffer's blocks are made, for
    /// the poller (not `wait`). `EBUSY` while every set is in use, or for those in
    /// line before it (`G15Line`), where it gets its place: the pass waits for
    /// one (`G15Run::acquire`). `ECANCELED` once the queue is destroyed.
    pub(crate) fn g15_rd_res_get(&self, q: &mut G15RdQueue, wait: bool) -> Result {
        q.used = g15_jiffies();
        if q.res.is_some() {
            return Ok(());
        }
        if q.dead {
            return Err(ECANCELED);
        }
        let r = if self.g15.line.first(q.place.as_ref(), q.prio) {
            self.g15_rd_res_take(q, wait)
        } else {
            Err(EBUSY)
        };
        match r {
            Err(e) if e == EBUSY => {
                // With no memory for a place, at a later try.
                if q.place.is_none() {
                    q.place = self.g15.line.join(q.prio, None).ok();
                }
            }
            Err(e) if e == EAGAIN => {
                if q.blocks_late() {
                    q.place = None;
                }
            }
            _ => {
                q.since = g15_jiffies();
                if let Some(p) = q.place.take() {
                    self.g15
                        .perf
                        .line_max_us
                        .fetch_max(p.waited().as_micros_ceil() as u64, Ordering::Relaxed);
                }
            }
        }
        r
    }

    /// Takes a channel pair for queue `q`, which has none: a destroyed
    /// queue's or a new one, else one of kept compute channels
    /// (`g15_rd_from_cl`) or an idle queue's (`g15_rd_steal`), and a
    /// parameter buffer with a free ID, its blocks from the queue's VM.
    fn g15_rd_res_take(&self, q: &mut G15RdQueue, wait: bool) -> Result {
        // First: a pass whose blocks cannot be had takes nothing of others'.
        if wait {
            q.blocks_make()?;
        } else {
            q.blocks_ready()?;
        }
        // A kept pair of the queue's priority, the most recent first, taken
        // with the pool's lock dropped at once: channel creation takes it
        // when the stamp indices run out. A pooled pair is idle, so its lock
        // is free but for a moment: `try_lock` under the pool's lock.
        let pooled = |ok: &dyn Fn(G15Prio) -> bool| {
            let mut pool = self.g15.free_rd_chans.lock();
            let i = (0..pool.len())
                .rev()
                .find(|&i| pool[i].0.try_lock().is_some_and(|c| ok(c.prio)))?;
            pool.remove(i).ok()
        };
        let want = q.prio;
        let pair = match pooled(&|p| p == want) {
            Some(p) => Some(p),
            None => match self.g15_rd_chans_new(q.prio) {
                Ok((ta, d3)) => Some((
                    Arc::pin_init(
                        pin_init!(G15Chan {
                            shared: ta.shared.clone(),
                            chan <- new_mutex!(ta, "g15_ta_chan"),
                        }),
                        GFP_KERNEL,
                    )?,
                    Arc::pin_init(
                        pin_init!(G15Chan {
                            shared: d3.shared.clone(),
                            chan <- new_mutex!(d3, "g15_3d_chan"),
                        }),
                        GFP_KERNEL,
                    )?,
                )),
                Err(e) if e == EBUSY => None,
                Err(e) => return Err(e),
            },
        };
        let (ta, d3) = match pair {
            Some(p) => p,
            // With every stamp index taken: a pair of two kept compute
            // channels or an idle pair of the queue's priority, else a kept
            // or idle one of another that may serve it (`G15Prio::serves`),
            // whose priority the queue then runs at.
            None => self
                .g15_rd_from_cl(|p| p == want)
                .or_else(|| self.g15_rd_steal(|p| p == want))
                .or_else(|| pooled(&|p| p.serves(want)))
                .or_else(|| self.g15_rd_from_cl(|p| p.serves(want)))
                .or_else(|| self.g15_rd_steal(|p| p.serves(want)))
                .ok_or_else(|| {
                    self.g15_release_unfit(want, false);
                    self.g15_rd_busy("127 stamp indices");
                    EBUSY
                })?,
        };
        // With every ID taken, an idle queue's buffer goes; its ID is free
        // once the last pass holding it has retired.
        let id = match self.g15_pb_id_take() {
            Ok(id) => Ok(id),
            Err(_) => {
                // Any priority: the pair goes back to the pool.
                if let Some(p) = self.g15_rd_steal(|_| true) {
                    self.g15_rd_chans_keep(p);
                }
                self.g15_pb_id_take()
            }
        };
        // g15_pb_new leaves the ID taken on an error; its EBUSY is a stopped
        // firmware's.
        let ids_out = id.is_err();
        let pb = id.and_then(|id| {
            q.blocks_take()
                .and_then(|b| self.g15_pb_new(b, id, Some(self.g15.pb_ids.clone())))
                .inspect_err(|_| *self.g15.pb_ids.lock() &= !(1u64 << id))
        });
        let pb = match pb.and_then(|pb| Ok(Arc::new(pb, GFP_KERNEL)?)) {
            Ok(pb) => pb,
            Err(e) => {
                if e == EBUSY && ids_out {
                    self.g15_rd_busy("63 parameter buffer IDs");
                }
                self.g15_rd_chans_keep((ta, d3));
                return Err(e);
            }
        };
        Self::g15_chan_owner(&ta.lock(), q.owner);
        Self::g15_chan_owner(&d3.lock(), q.owner);
        q.res = Some(G15RdRes { ta, d3, pb });
        q.passes = 0;
        q.ualloc = Some(q.valloc.clone());
        q.checked = None;
        q.grown = false;
        Ok(())
    }

    /// Notes, once, that render passes wait for `what`, all in use.
    fn g15_rd_busy(&self, what: &str) {
        static WARNED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
        if !WARNED.swap(true, Ordering::Relaxed) {
            dev_warn!(
                self.dev.as_ref(),
                "G15: render passes wait for one of the {what}, all in use\n"
            );
        }
    }

    /// Takes a queue's render state off the live ones, so that no other
    /// queue steals its pair any more (`g15_rd_steal`), and marks it dead,
    /// so that it takes no new one.
    pub(super) fn g15_rd_dead(&self, rd: &Arc<Mutex<G15RdQueue>>) {
        {
            let mut live = self.g15.rd_live.lock();
            if let Some(i) = live.iter().position(|q| Arc::ptr_eq(q, rd)) {
                live.swap_remove(i);
            }
        }
        let mut q = rd.lock();
        q.dead = true;
        self.g15_rd_leave(&mut q);
    }

    /// Takes a destroyed queue's render state off the live ones and returns
    /// its channels for reuse, unless a job on either never finished, as
    /// `g15_cl_channel_put` does. The parameter buffer goes with the queue's
    /// last pass.
    pub(crate) fn g15_rd_queue_put(&self, rd: &Arc<Mutex<G15RdQueue>>) {
        self.g15_rd_dead(rd);
        let mut q = rd.lock();
        self.g15_pb_unregister(&q);
        let Some(G15RdRes { ta, d3, .. }) = q.res.take() else {
            return;
        };
        let idle = |c: &Arc<G15Chan>| Self::g15_chan_idle(&c.lock());
        if idle(&ta) && idle(&d3) {
            drop(q);
            self.g15_chans_retire(G15Dead::Rd((ta, d3)));
        } else {
            dev_warn!(
                self.dev.as_ref(),
                "G15: render channels with an unfinished job are retired\n"
            );
            self.g15_dead_keep(G15Dead::Rd((ta, d3)));
        }
    }

    /// Runs one render pass of queue `q` in `vm`'s context. `done` runs
    /// once its 3D job is complete. The first TA job on the queue's
    /// parameter buffer carries the PMRebuild record, and so does the first
    /// after a host stop; the first after the buffer grew carries PMGrow.
    ///
    /// The TA job waits for the queue's previous 3D job, as the kext's does
    /// (`AGXTACommandDescriptor::prepare`), so that a parameter buffer has
    /// one TA job in flight at most. With none, Firefox's passes put 19 to 21
    /// TA jobs in flight on one buffer, and they stopped finishing. It also
    /// waits for `after`, the queue's last compute job, on a second barrier,
    /// and for `xq`, other queues' jobs (`queue::G15_XQ`), on more. With
    /// `cmd.compute_fragment` the 3D job takes `after` instead, beside its
    /// barrier on the TA job, unless the pass may render in parts
    /// (`g15_pass_whole`), as the kext gives each stage the events of its
    /// own fences (`processRenderSetup`, 27.3 0xfffffe0008b81650, and
    /// `AGX3DChannelSKU::submitBuffer`, 0xfffffe0008b4b94c). The TA job still
    /// starts after the channel's earlier TA jobs, whatever those wait for:
    /// the firmware picks a stamp index's jobs in order
    /// (`sub_FFFFFC000002090C`). No cycle by the barriers: a compute job
    /// waits for 3D jobs rung before it, never for this pass's. A partial
    /// render of the pass waits for `after` too: the firmware's request for one
    /// drops the TA job's hold on the 3D job alone (`sub_FFFFFC0000005894`).
    ///
    /// Rings the TA class's doorbell when `bell`; returns that doorbell, which
    /// the caller owes otherwise. A firmware stop is waited out when `wait`,
    /// else `rt` and `done` come back.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn g15_rd_pass_run(
        &self,
        q: &mut G15RdQueue,
        vm: mmu::VmBind,
        cmd: &G15RdCmd,
        rt: G15Rt,
        after: Option<G15After>,
        xq: &[G15After],
        join: bool,
        done: G15Done,
        bell: bool,
        wait: bool,
        busy: &G15Busy,
    ) -> Result<G15Rung<(G15Rt, G15Done)>> {
        let ctx = vm.slot();
        self.g15_rd_res_get(q, wait)?;
        // The pending entry's age, read before the pass can wait.
        let now = Instant::<Monotonic>::now();
        let (tac, d3c, pb) = match q.res.as_ref() {
            Some(r) => (r.ta.clone(), r.d3.clone(), r.pb.clone()),
            None => return Err(EIO),
        };
        let id = self.g15.rd_ids.fetch_add(2, Ordering::Relaxed);
        // The counters' words, once a pass: a rebuilt pass keeps them.
        let [ta_words, d3_words] = self.g15_perf_pass(id, cmd);
        if q.passes == 0 {
            self.g15_pb_register(q);
        }
        // Before the channels are locked: the blocks come from the VM's
        // allocator. A buffer that cannot grow keeps the blocks it has. The
        // poller, which waits for no client's memory, leaves it to the TA to
        // ask (`g15_pb_grow_pending`).
        let grown = if wait {
            self.g15_pb_grow(q)
        } else {
            Ok(())
        };
        if let Err(e) = grown {
            dev_warn!(
                self.dev.as_ref(),
                "G15: parameter buffer {} cannot grow: {e:?}\n",
                pb.id
            );
            q.ualloc = None;
            self.g15_pb_register(q);
        }
        // Before the pass is rung, which nothing may fail after.
        let work = KBox::<G15RdPass>::new_uninit(GFP_KERNEL)?;
        // A pass that meets a firmware stop is built again after the resume,
        // which is waited for without the channel locks: `g15_ring_room`
        // returns `EAGAIN` before anything is staged.
        let (pending, epoch, old_ntf, transit, row) = loop {
            // The firmware's rebuild at a host stop forgot the parameter
            // buffer: it starts again from a PMRebuild record. Acquired, as
            // in `g15_track`: the restart's flag comes with the generation.
            let epoch = self.g15.reset_gen.load(Ordering::Acquire);
            if q.epoch != epoch {
                q.passes = 0;
                q.epoch = epoch;
                q.ntf = None;
            }
            // A set with no pass in flight at the last recovery, which
            // cleared the others.
            let rt_gen = self.g15.rt_gen.load(Ordering::Relaxed);
            rt.clear_ta_state(rt_gen);
            let scene = (q.passes % PB_SCENES as u64) as usize;
            let pm = if q.passes == 0 {
                if pb.full.load(Ordering::Relaxed) {
                    G15Pm::Full
                } else {
                    G15Pm::Rebuild
                }
            } else if q.grown {
                G15Pm::Grow
            } else {
                G15Pm::None
            };
            // A command buffer's jobs share a notifier on macOS, and the
            // firmware flushes the GPU's stores and writes the host words
            // when a notifier is done, or at 80 jobs of a kind. A pass joins
            // the last one's unless it waits for that pass's host word.
            let wait_host = cmd.wait_stores || debug_enabled(DebugFlags::Debug6);
            let join = join && !wait_host;
            let list = tac.lock().stamp_index;
            let ntf = match q.ntf.as_ref().filter(|n| join && n.1 == list) {
                Some(n) => n.0.clone(),
                None => {
                    let key = self.g15.ntf_keys.fetch_add(1, Ordering::Relaxed);
                    Arc::new(self.g15_notifier_new(key, 0)?, GFP_KERNEL)?
                }
            };
            let key = ntf.key.load(Ordering::Relaxed);
            let mut ta = tac.lock();
            // Both may be of one lock class, or each of what was the other's
            // (`g15_rd_from_cl`), so the order is by their part in the pair:
            // the TA channel's first. Only a pass holds two, its queue's. A
            // channel is in one pair at a time, which a queue takes, uses and
            // gives up under its own lock (`g15_rd_steal`).
            let mut d3 = d3c.lock_nested(kernel::bindings::SINGLE_DEPTH_NESTING);
            self.g15_chan_fresh(&mut ta);
            self.g15_chan_fresh(&mut d3);
            // A host stop since the queue's own check above: its parameter
            // buffer and notifier start over too. One from here on is
            // `g15_ring_room`'s to find.
            if ta.epoch != epoch || d3.epoch != epoch {
                continue;
            }
            let (ta_stamp, d3_stamp) = (
                ta.submitted.wrapping_add(1) << 8,
                d3.submitted.wrapping_add(1) << 8,
            );
            // A TA that depends on no earlier 3D job runs up to
            // `G15_TA_AHEAD` passes ahead of the 3D jobs, as Metal's vertex
            // stages run ahead (macOS 27.2's processRenderSetup merges no
            // previous 3D job's stamp into a TA's wait). The firmware starts
            // a channel's TAs in order (`sub_FFFFFC000002090C`), so the
            // floor, the 3D job the pair's last TA waited for, is met by the
            // time a later TA is looked at: it neither holds nor frees one.
            // Without it Grim Dawn's start stopped the host 598 times at
            // K = 8, with 19 TAs in flight; the cause is not known.
            let k = if cmd.overlap_vertex && !wait_host {
                G15_TA_AHEAD
            } else {
                1
            };
            let target = d3
                .submitted
                .wrapping_add(1)
                .saturating_sub(k)
                .max(ta.ta_floor.min(d3.submitted));
            ta.ta_floor = target;
            // No barrier on a 3D job the host has seen complete: its stamp
            // is in both words, so the firmware would take the record as met
            // at registration, and every earlier TA's target, no later than
            // this one, is met too, so this TA passes none in the kick order.
            // The target is no later than the channel's last job, so these
            // also hold once that job is done; the completed stamp first, the
            // word (a read behind a barrier) once.
            let prev_3d = if target == 0
                || reached(d3.shared.completed(), target << 8)
                || self.g15_cl_host_done(&d3, target << 8)
            {
                0
            } else {
                d3.fw_word_va()
            };
            let tl = G15RdLink {
                ntf: Some(va(&ntf.node)),
                other_index: d3.stamp_index,
                other_stamp: d3_stamp,
                // The firmware word, which comes before the 3D job's stores
                // are visible: a pass that reads them (a resolve pass, whose
                // fragments sampled old lines about once a pass of dEQP-VK)
                // asks for the host word, whose barrier the firmware meets
                // only once it has flushed them (`G15After`). Every TA on it
                // costs a GPU-bound client 14 % (completion.md); debug flag
                // 54 puts them all on it.
                wait_word: prev_3d,
                wait_host_word: va(&d3.shared.words),
                wait_index: d3.stamp_index,
                wait_stamp: target << 8,
                wait_host,
            };
            let dl = G15RdLink {
                ntf: Some(va(&ntf.node)),
                other_index: ta.stamp_index,
                other_stamp: ta_stamp,
                wait_word: ta.fw_word_va(),
                wait_host_word: va(&ta.shared.words),
                wait_index: ta.stamp_index,
                wait_stamp: ta_stamp,
                wait_host: false,
            };
            let (tu, du) = match &q.uma {
                Some(u) => (u.clone(), u.clone()),
                None => (
                    self.g15_uma_get(G15UmaDm::Ta)?,
                    self.g15_uma_get(G15UmaDm::D3)?,
                ),
            };
            // A part of a pass waits with its 3D job, while the pass out of
            // pages may keep the vertex stage's hardware from the render that
            // the compute work waits for.
            let whole = self.g15_pass_whole(&pb, cmd);
            let (ta_after, d3_after) = if cmd.compute_fragment && whole {
                (None, after)
            } else {
                (after, None)
            };
            let dj = self.g15_3d_job_new(
                &d3, &pb, &rt, ctx, id, key, scene, dl, d3_after, cmd, &du, d3_words,
            )?;
            let tj = self.g15_ta_job_new(
                &ta,
                &pb,
                &rt,
                ctx,
                id + 1,
                key,
                scene,
                tl,
                (ta_after, xq),
                pm,
                cmd,
                whole,
                &tu,
                ta_words,
            )?;
            // The run holds the submit-in-progress word up while it is rung
            // (`run_g15`).
            let r = self.g15_rd_submit_pass(&pb, &mut d3, &dj, &mut ta, &tj, &ntf, rt_gen, bell);
            let (kicks, transit) = match r {
                Err(e) if e == EAGAIN => {
                    drop((ta, d3, dj, tj, ntf));
                    if !wait {
                        return Ok(G15Rung::Stopped((rt, done)));
                    }
                    self.g15_wait_resume()?;
                    continue;
                }
                r => r?,
            };
            q.passes += 1;
            q.grown = false;
            if pm == G15Pm::Full {
                pb.full.store(false, Ordering::Relaxed);
                G15_PB_FULL.fetch_add(1, Ordering::Relaxed);
            }
            // Freed past the channel locks, if it was the last user.
            let old_ntf = q.ntf.replace((ntf.clone(), list));
            mod_dev_dbg!(
                self.dev,
                "G15: render pass {} rung (ctx {ctx}, TA stamp {:#x}, 3D stamp {:#x})\n",
                q.passes,
                tj.stamp,
                dj.stamp
            );
            let ta_stamp = tj.stamp;
            let row = ta.prio.row();
            break (
                G15ClPending {
                    chan: d3c.clone(),
                    stamp: dj.stamp,
                    n: d3.submitted,
                    ctx,
                    pid: Self::g15_chan_pid(&d3),
                    ta: Some((tac.clone(), ta_stamp)),
                    work: G15Work::Rd(KBox::write(
                        work,
                        G15RdPass {
                            ta: tj,
                            d3: dj,
                            notifier: ntf,
                            rt,
                            pb: pb.clone(),
                            scene,
                            geom: cmd.geom,
                        },
                    )),
                    _vm: vm,
                    done,
                    signaled: false,
                    error: None,
                    since: now,
                    fw_at: None,
                    host_at: None,
                    late: false,
                    kicks,
                    looks: G15Looks::new(),
                    hung: false,
                    busy: Some(busy.again()),
                },
                d3.epoch,
                old_ntf,
                transit,
                row,
            );
        };
        self.g15_track(pending, epoch, transit);
        drop(old_ntf);
        Ok(G15Rung::Rung(row, 0))
    }
}
