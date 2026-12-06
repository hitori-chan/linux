// SPDX-License-Identifier: GPL-2.0-only

//! G15 compute (CL) jobs.
//!
//! Spec: cl-container.md, cl-job.md, metal-compute.md, register-lists.md,
//! stream.md.

use super::*;

/// Metal's least compute pool on this chip, in pages of 4 KiB, before a
/// ray query's SCS and driver stacks (uma.md, Sizes).
const G15_UMA_CL_MIN_PAGES: usize = 14952;

/// The largest thread-private stack a program declares, in bytes a thread: a
/// specTPR's 12-bit word count less its 4 (Mesa's `AGX_ESL_MAX_STACK_B`).
pub(crate) const G15_RQ_MAX_THREAD_STACK: u32 = ((1 << 12) - 1 - 4) * 4;

/// The simdgroups a core Metal sizes a pass's pool for (`0x60`,
/// `SpillInfoGen3::checkSpillParamsForCompute`, `AGXMetalG15X_M1_272`
/// `0x24c077094`: 96 over a threadgroup's simdgroups, its threadgroups).
const G15_RQ_SIMDGROUPS_A_CORE: usize = 96;

/// 1: each compute job gets a CDM save area and four cells of its own, as
/// Metal gives each compute pass (`ContextSwitcherGen3::setupComputeCommand`,
/// `AGXMetalG15X_M1_272` `0x24bee9ecc`: `0x700 * MGPUs + 0xD80` bytes,
/// 128-byte aligned, the cells right after it, `beginComputePass`
/// `0x24be95f98`), in place of the channel's one (`G15ClChannel::preempt`).
/// The firmware kicks a chain of one channel's jobs into several GPU slots
/// and stores a queue's slots together (QoS billing, store reason 1): with
/// one area a channel, two stored jobs save into the same bytes. Debugfs
/// `asahi/g15_cl_save`, read as each compute job is built: whether the ray
/// job's store that never lands (cq-save.md) is such an overlap. Off (0)
/// by default.
pub(crate) static G15_CL_SAVE: AtomicU32 = AtomicU32::new(0);
/// The jobs given their own save area so far (read with the switch: the
/// proof that a run's jobs took it).
pub(crate) static G15_CL_SAVE_JOBS: AtomicU32 = AtomicU32::new(0);

/// The data master a ray-unit state is for. Each has its own copy of the
/// unit's registers, which the 27.2 kext's list builders write from its
/// descriptors: `AGXCLChannelG15::generateRegisterList` (`AGXG15C_272`
/// `0xfffffe0008bb6938`), `AGXTAChannelG15::generateRegisterList`
/// (`0xfffffe0008bb9cec`, from the TA descriptor's `+0x13B8`...`+0x140C`) and
/// `AGX3DChannelG15::generateRegisterListFor3D` (`0xfffffe0008bb105c`, from
/// the 3D descriptor's `+0xA20`...`+0xA74`) (ray-tracing.md, The job).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum G15RqStage {
    /// A compute job.
    Cl,
    /// A render pass's vertex stage, its TA job.
    Ta,
    /// A render pass's fragment stage, its 3D job.
    D3,
}

impl G15RqStage {
    /// The stage's list headers, in the order of [`G15ClRq::apply`]'s
    /// values: the driver table, its size, the window, its last page, the
    /// default entry's two words, P | K << 16, E, the depth and the cliques.
    const fn regs(self) -> [u32; 10] {
        match self {
            G15RqStage::Cl => [
                0x1A089, 0x1A091, 0x1A059, 0x1A061, 0x1A0B9, 0x1A0C1, 0x101D1, 0xD479, 0x1A0E9,
                0x107A1,
            ],
            G15RqStage::Ta => [
                0x1A099, 0x1A0A1, 0x1A069, 0x1A071, 0x1A0C9, 0x1A0D1, 0x101C9, 0xD471, 0x1A0F1,
                0x10799,
            ],
            G15RqStage::D3 => [
                0x1A0A9, 0x1A0B1, 0x1A079, 0x1A081, 0x1A0D9, 0x1A0E1, 0x101C1, 0xD469, 0x1A0F9,
                0x10791,
            ],
        }
    }
}

/// A job's ray-unit state (`DRM_ASAHI_COMPUTE_RAY_QUERY`, or a render
/// stage's `DRM_ASAHI_RENDER_RAY_QUERY_VERTEX` or `_FRAGMENT`), checked by
/// the submit path: the values the 27.2 kext's list builders
/// ([`G15RqStage`]) write from their descriptors, which
/// `AGXCommandQueue::processComputeSetup` (`0xfffffe0008b69734`) and
/// `processRenderSetup` (`0xfffffe0008b6d44c`, with
/// `AGXHardwareKernelCommandUtil::copy3DCommonPassthroughData`
/// `0xfffffe0008bc17d8`) fill from the command (ray-tracing.md, The job;
/// register-lists.md).
#[derive(Clone, Copy, Debug)]
pub(crate) struct G15ClRq {
    /// The driver table, its size, the window and its last page, the
    /// default entry's two words: compute's `0x1A088`, `0x1A090`, `0x1A058`,
    /// `0x1A060`, `0x1A0B8`, `0x1A0C0`.
    pub(crate) regs: [u64; 6],
    /// The SCS's pages per core (`0x101D0` bits 15:0).
    pub(crate) scs_pages: u32,
    /// The SCS's list pages per core (`0x101D0` bits 20:16).
    pub(crate) scs_list_pages: u32,
    /// The driver programs' stack and spill pages per core (`0xD478`).
    pub(crate) stack_pages: u32,
    /// The cliques of 32 rays (`0x107A0` bits 23:16).
    pub(crate) cliques: u32,
    /// The traversal depth (`0x1A0E8`).
    pub(crate) depth: u32,
    /// The largest thread-private stack of the programs that issue the
    /// walk, in bytes a thread (0: not counted).
    pub(crate) thread_stack: u32,
}

/// The pool's blocks for `pages` pages of ray-unit state and `stacks` pages
/// of the programs' own stacks: Metal's least compute pool plus both
/// (`SpillInfoGen3::allocateUSCSpillBuffer`, `AGXMetalG15X_M1_272`
/// `0x24c077a10`, which adds a stage's `(P + K + E)` times its cores to the
/// pass's request, whose ideal `checkSpillParamsForCompute` `0x24c077094`
/// sized for the stacks). None when the state alone is past
/// `G15_UMA_RQ_MAX_PAGES`; the stacks are clamped to it.
pub(crate) fn g15_rq_pool_blocks(pages: usize, stacks: usize) -> Option<usize> {
    let max = G15_UMA_RQ_MAX_PAGES / G15_UMA_BLOCK_PAGES;
    let blocks = (G15_UMA_CL_MIN_PAGES + pages)
        .div_ceil(G15_UMA_BLOCK_PAGES)
        .max(G15_UMA_QUEUE_BLOCKS);
    (blocks <= max).then(|| {
        (G15_UMA_CL_MIN_PAGES + pages + stacks)
            .div_ceil(G15_UMA_BLOCK_PAGES)
            .clamp(blocks, max)
    })
}

impl G15ClRq {
    /// The pages this state takes on `cores` cores: every core's SCS, list
    /// and stack pages.
    pub(crate) fn pages(&self, cores: u32) -> usize {
        let per_core =
            self.scs_pages as usize + self.scs_list_pages as usize + self.stack_pages as usize;
        per_core * cores as usize
    }

    /// The pages the programs' own stacks take on `cores` cores, as Metal
    /// sizes a pass's ideal pool: a simdgroup's `(32 · stack + 0x17FF) >>
    /// 12` pages (`checkSpillParamsForCompute`'s `v19`, its stack term) for
    /// each of a core's 96 simdgroups. None for a 0 stack.
    pub(crate) fn stack_pages(&self, cores: u32) -> usize {
        if self.thread_stack == 0 {
            return 0;
        }
        let per_simdgroup = (32 * self.thread_stack as usize + 0x17FF) >> 12;
        per_simdgroup * G15_RQ_SIMDGROUPS_A_CORE * cores as usize
    }

    /// The compute pool's blocks a job with this state needs on `cores`
    /// cores (`g15_rq_pool_blocks`).
    pub(crate) fn pool_blocks(&self, cores: u32) -> Option<usize> {
        g15_rq_pool_blocks(self.pages(cores), self.stack_pages(cores))
    }

    /// Puts the state in `stage`'s register list (the plain job's 0 and
    /// default values replaced), as the kext's list builders do: the
    /// cliques' word takes bit 24 with an SCS and keeps its plain bits 2 and
    /// 9 (the fragment stage's `0xFF0200`: `(v | 1 << 24) & 0x1000204 |
    /// cliques << 16`, `generateRegisterListFor3D`).
    pub(crate) fn apply(&self, stage: G15RqStage, entries: &mut [(u32, u64)]) {
        let r = stage.regs();
        let values = [
            self.regs[0],
            self.regs[1],
            self.regs[2],
            self.regs[3],
            self.regs[4],
            self.regs[5],
            u64::from(self.scs_pages) | u64::from(self.scs_list_pages) << 16,
            u64::from(self.stack_pages),
            u64::from(self.depth),
        ];
        for e in entries.iter_mut() {
            if let Some(i) = r.iter().position(|h| *h == e.0) {
                e.1 = match values.get(i) {
                    Some(v) => *v,
                    None => e.1 & 0x204 | u64::from(self.cliques) << 16 | 1 << 24,
                };
            }
        }
    }
}

/// Whether the GPU takes `DRM_ASAHI_COMPUTE_RAY_QUERY`: G15 under macOS
/// 27's firmware, which sets the ray unit's leaf stride (`0x1A040`) to 0
/// at its init, eight table entries a variant (ray-tracing.md). 14.8.3's
/// sets 4, a table layout the uAPI does not describe.
pub(crate) fn g15_ray_query(cfg: &hw::DynConfig) -> bool {
    cfg.id.gpu_gen == hw::GpuGen::G15 && cfg.firmware_version.first().is_some_and(|v| *v >= 27)
}

/// A compute job's own buffers, a fresh set per job in flight.
#[derive(Debug)]
pub(crate) struct G15ClJob {
    /// The job state (tag 3, `CL_JS`), with the register list at +0x20.
    /// GPU-readable: the CDM fetches the register list itself.
    pub(crate) job_state: fw::types::GpuArray<u8>,
    /// The job's times (`perf::TIMES_SIZE`).
    pub(crate) times: fw::types::GpuArray<u8>,
    /// The job's firmware stream (`CL_STRM`): 0x2B8 bytes in a 0x2C0-byte
    /// slot (27.2: 0x2D8 in 0x300), allocated as 0x400 so that every record
    /// stays in bounds.
    pub(crate) stream: fw::types::GpuArray<u8>,
    /// The job's notifier, shared with the compute jobs next to it in its
    /// submission.
    pub(crate) notifier: Arc<G15Notifier>,
    /// The notifier's kicks with this job's.
    pub(crate) kicks: u32,
    /// The CDM control stream when the kernel provides one (a single Stream
    /// Terminate block, for a job without a launch). Only held: the job's
    /// register list points the CDM at it.
    pub(super) _cdm_stream: Option<fw::types::GpuArray<u8>>,
    /// The stamp barrier records published ahead of the job: on its queue's
    /// last render pass, on its channel's last job, then on its VM's other
    /// compute channels' last jobs (`G15_CL_ORDER`).
    pub(super) wait: [Option<fw::types::GpuArray<u8>>; 2 + G15_CL_ORDER_MAX],
    /// The job's number on its channel (from 1; 0 until submitted).
    pub(crate) n: u32,
    /// The job's stamp: n * 0x100.
    pub(crate) stamp: u32,
    /// The job's context ID.
    pub(crate) ctx: u32,
    /// The UMA pool the job registers.
    pub(crate) uma: G15UmaRef,
    /// The job's own CDM save area and its four cells (`G15_CL_SAVE`), or
    /// None for the channel's. Held until the job is complete: a stored
    /// job's state stays in it until its resume.
    pub(super) _save: Option<fw::types::GpuArray<u8>>,
    /// [tr] What the job carries, for the stop dump: the kernel's flags in
    /// the low byte (bit 0 a ray query, 1 waits for stores, 2 waits for
    /// the render before it, 3 at its retire), Mesa's kinds in the high one
    /// (`helper.cfg` >> 24: bit 0 a user dispatch, 1 a meta one, 2 an
    /// acceleration structure's build, 3 its copy, 4 trace rays, 5 the ray
    /// unit, 6 after the graphics, 7 tagged).
    pub(crate) tr_kinds: u16,
    /// [tr] The CDM control stream's GPU VA.
    pub(crate) tr_cdm: u64,
    /// [tr] The barriers the job waits on (stamp index, stamp, on the host
    /// word), in `wait`'s order.
    pub(crate) tr_waits: [Option<(u32, u32, bool)>; 2 + G15_CL_ORDER_MAX],
    /// [tr] Its save area's GPU VA (register 0x1A510), and whether it is
    /// the job's own (`G15_CL_SAVE`).
    pub(crate) tr_save: (u64, bool),
}

#[versions(AGX)]
impl GpuManager::ver {
    /// Builds a compute job for `ch`: its job state, stream and notifier,
    /// all but the per-job numbers that `g15_cl_submit` writes. `cdm` is the
    /// CDM control stream's GPU VA and its end's (`None`: a kernel stream
    /// holding one terminate block), `ctx` the context ID, `extra` more register list
    /// entries, `ts` the user timestamps (start, end): kernel VAs of slots in
    /// the client's timestamp buffers, 0 for none, `join` the previous
    /// job's notifier if the job shares it, `uma` its VM's compute pool
    /// (None: the device's), and `rq` its ray-unit state, which the submit
    /// path checked and sized `uma` for.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn g15_cl_job_new(
        &self,
        ch: &G15ClChannel,
        cdm: Option<(u64, u64)>,
        ctx: u32,
        extra: &[(u32, u64)],
        ts: (u64, u64),
        join: Option<Arc<G15Notifier>>,
        uma: Option<Arc<G15Uma>>,
        rq: Option<&G15ClRq>,
    ) -> Result<G15ClJob> {
        let uma = match uma {
            Some(u) => u,
            None => self.g15_uma_get(G15UmaDm::Cl)?,
        };
        let notifier = match join {
            Some(n) => n,
            None => Arc::new(self.g15_notifier_new(0, 0)?, GFP_KERNEL)?,
        };
        // Metal's save area on this chip, `0x700 * MGPUs + 0xD80` (4
        // clusters: 0x2980), the four 8-byte cells after it.
        let save_size = 0x700 * self.dyncfg.id.num_clusters as usize + 0xD80;
        let own_save = G15_CL_SAVE.load(Ordering::Relaxed) != 0;
        let (job_state, times, cdm_stream, stream, save) = {
            let mut guard = self.alloc.lock();
            let job_state = guard
                .job
                .array_empty_tagged::<u8>(CL_JS::ver.c.size, b"JS01")?;
            let times = guard.fw_nc.array_empty_tagged::<u8>(TIMES_SIZE, b"TIMS")?;
            let cdm_stream = match cdm {
                Some(_) => None,
                None => Some(guard.gpu.array_empty_tagged::<u8>(0x80, b"CDMS")?),
            };
            let stream = guard.job_fw.array_empty_tagged::<u8>(0x400, b"STRM")?;
            // The `gpu` heap aligns to 128 bytes, as Metal's area.
            let save = match own_save {
                true => Some(
                    guard
                        .gpu
                        .array_empty_tagged::<u8>(save_size + 0x20, b"CSAV")?,
                ),
                false => None,
            };
            (job_state, times, cdm_stream, stream, save)
        };
        let (cdm_gva, cdm_end) = match (&cdm_stream, cdm) {
            (Some(c), _) => {
                // SAFETY: two in-bounds u32 stores into the job's own
                // 0x80-byte buffer: a CDM Stream Terminate block (type 2 in
                // bits 31:29).
                unsafe {
                    let p = W(c.raw_ptr());
                    p.u32(0, 0x4000_0000);
                    p.u32(4, 0);
                }
                let va = c.gpu_va().get() & G15_GPU_VA_MASK;
                (va, va + 8)
            }
            (None, Some((va, end))) => (va & G15_GPU_VA_MASK, end & G15_GPU_VA_MASK),
            (None, None) => return Err(EINVAL),
        };
        if 0x20 + (23 + extra.len()) * 12 > 0x720 {
            return Err(EINVAL);
        }
        let js = job_state.gpu_va().get();
        let strm = stream.gpu_va().get();
        let notifier_va = notifier.node.gpu_va().get();
        let state_va = ch.state.gpu_va().get();
        let ctx_store_va = ch.ctx_store.as_ref().ok_or(EINVAL)?.gpu_va().get();
        let (cs_s, cs_t) = self.g15_ctx_store_layout();
        let uma_state_va = uma.state.gpu_va().get();
        let metrics_va = uma.metrics_slot();
        let words_va = ch.words.gpu_va().get();
        let fw_word_va = ch.fw_word_va();
        let (preempt_gva, cells_gva) = match &save {
            Some(b) => {
                let va = b.gpu_va().get() & G15_GPU_VA_MASK;
                (va, va + save_size as u64)
            }
            None => {
                let va = ch.preempt.gpu_va().get() & G15_GPU_VA_MASK;
                (va, va + G15_CL_PREEMPT_SLOTS)
            }
        };
        if save.is_some() {
            G15_CL_SAVE_JOBS.fetch_add(1, Ordering::Relaxed);
        }
        let stats_va = self.initdata.buf_0x228.gpu_va().get();
        let o = &CL_JS::ver;
        let c = &o.c;
        let st = &CL_STRM::ver;
        let user_ts = if ts != (0, 0) {
            js + c.user_ts as u64
        } else {
            0
        };
        // The perf markers (`asahi.perfctr`): the records up to the WFI
        // move past the first marker, the rest past both.
        let m = if self.g15.perfctr { PERF_MARKER } else { 0 };

        // The register list: 22 entries of 12 bytes at +0x20, each a header
        // `(register & 0x3FFF8) | write-enable` and a u64 value. The UMA page
        // reservations are macOS's defaults: CDM minimum 0x20, reload 0x40,
        // maximum 0x60; DUPM 0x20 * 8 and 0x60 * 8.
        let mut entries: [(u32, u64); 22] = [
            (0x1A510, preempt_gva),
            (0x1A420, cdm_gva),
            (0x1A4D0, cells_gva),
            (0x1A4D8, cells_gva + 8),
            (0x1A4E0, cells_gva + 0x10),
            (0x1A4E8, cells_gva + 0x18),
            (0x1A440, 0x154024201),
            (0x1A458, 0x10C08860),
            // Metal's 0x1C (beginComputePass).
            (0x12091, 0x1C),
            (0x101D9, 0x1C),
            (0x1A089, 0),
            (0x1A091, 0),
            (0x1A059, 0),
            (0x1A061, 0),
            (0x1A0B9, 0),
            (0x1A0C1, 0),
            (0x101D1, 0),
            (0xD479, 0),
            (0x1A0E9, 8), // Metal's 8 without SCS
            (0x107A1, 0x00FF0000),
            (0xA599, 0x0000_0060_0040_0020),
            (0xD411, ((0x60 * 8) << 32) | (0x20 * 8)),
        ];
        if let Some(rq) = rq {
            rq.apply(G15RqStage::Cl, &mut entries);
        }
        let n_entries = variant_list(&mut entries, self.cfg.gpu_variant);
        // SAFETY: every write is one in-bounds field of the job's own
        // freshly allocated buffers or of the channel's.
        unsafe {
            let j = W(job_state.raw_ptr());
            j.u32(0, 3); // +0x00 tag = CL
            j.u32(o.ctx, ctx); // the context ID
            j.u64(c.ntf, notifier_va); // the notifier

            // With a ray query, `0x17E0` = 1 first, as the kext's list
            // has it with an SCS.
            let n0 = match rq {
                Some(_) => j.reglist(0x20, &[(0x17E1, 1)]),
                None => 0,
            };
            let n = n0 + j.reglist(0x20 + n0 as usize * 12, &entries[..n_entries]);
            let count = n + j.reglist(0x20 + n as usize * 12, extra);
            j.u64(0x720, js + 0x20); // self-address

            // The list's size in bytes << 16 | its entry count (27.2: the
            // u16 count alone).
            if o.list_size {
                j.u32(0x728, (count * 12) << 16 | count);
            } else {
                j.u16(0x728, count as u16);
            }
            j.u64(0x760, strm); // stream FWVA (slot start)
            j.u32(0x768, perf_slot(st.term + 4, m)); // slot size
            j.u64(o.preempt, preempt_gva); // Metal's raw+0x58: the save area (0x1A510's)
            j.u64(o.preempt + 8, cdm_end); // raw+0x60: the CDM stream's end, as the kext copies them
            j.u64(o.chip_cfg, 0x154024201); // chip config word (qword)
            j.u64(c.host_word, words_va); // host stamp word (stamp index 0)
            j.u64(c.fw_word, fw_word_va); // firmware stamp word
            j.u8(c.stamp_index, ch.stamp_index as u8); // stamp index
            j.u32(c.chan_index, 0); // channel index
            j.u32(c.io_fences, 0); // no IO fences
            j.u64(c.gpu_start, times.gpu_va().get()); // the GPU start
            j.u64(c.gpu_start + 8, times.gpu_va().get() + 8); // and end
            j.u64(c.user_ts, ts.0); // the user timestamps
            j.u64(c.user_ts + 8, ts.1);
            if m != 0 {
                // The first and last batch the counters count: Metal's 0 and
                // ~0 but in a session with a range (`g15_perf_cl`).
                let (lo, hi) = self.g15_perf_cl();
                j.u32(c.perf_range, lo);
                j.u32(c.perf_range + 4, hi);
            }

            // The UMA pool: its state, the clean-and-invalidate flag and the
            // job's metrics slot.
            j.u64(c.uma, uma_state_va);
            j.u8(c.uma_flag, 1);
            j.u64(c.metrics, metrics_va);

            // The stream, 0x2B8 bytes: the context record (0x1BC), a
            // timestamp (0x3C), a wait for idle (4), a timestamp (0x3C), the
            // start record (0x7C) and the terminator (4); 27.2's timestamps
            // are 0x4C.
            // With the perf markers, the first before the context record
            // and the second after the WFI (their job IDs: `g15_cl_submit`).
            if m != 0 {
                perf_markers(W(stream.raw_ptr()), st.ts2 + m, 2, 0, js);
            }
            let s = W(stream.raw_ptr().wrapping_add(m));
            let s2 = W(stream.raw_ptr().wrapping_add(2 * m));
            // Type 0xB, the context record (payload offsets + 4).
            s.u8(0, 0x0B);
            s.u64(0x14, js + 0x20); // +0x10 the command list
            s.u64(0x1C, stats_va); // +0x18 conv(*(fw+0x268))
            s.u64(0x24, state_va); // +0x20 the state
            s.u32(0x2C, ctx); // +0x28 context ID
            s.u32(0x30, g15_soft_faults()); // +0x2C HW soft faults
            s.u32(0x38, 0); // +0x34 desc+0x48C
            s.u32(0x3C, 0); // +0x38 channel index
            s.u32(0x40, u32::from(rq.is_some())); // +0x3C desc+0x460 != 0: an SCS
            s.u64(0x44, js + 0x76C); // +0x40 jobState+0x76C

            // +0x158 the UMA group: the pool state, no grow (+0x160,
            // +0x168), the metrics slot (never 0), +0x178 0.
            s.u64(st.ctx_uma, uma_state_va);
            s.u64(st.ctx_metrics, metrics_va);
            // +0x180…+0x198 the CDM context store A, B, C, D
            // (`encodeCLCommandSKUStream`): A, A + S, A + 2S, A + 2S + T.
            let cs = (ctx_store_va + 0x3FF) & !0x3FF;
            s.u64(st.ctx_store, cs); // +0x180
            s.u64(st.ctx_store + 8, cs + cs_s); // +0x188
            s.u64(st.ctx_store + 0x10, cs + 2 * cs_s); // +0x190
            s.u64(st.ctx_store + 0x18, cs + 2 * cs_s + cs_t); // +0x198
            s.u64(st.ctx_stale, js + o.stale as u64); // +0x1A0 the stale flag
            if let Some(a) = st.ctx_stamp_index {
                s.u32(a, ch.stamp_index); // 27.2's job state stamp index
            }

            // Type 3, the first timestamp (bit 31 set, the start pointer
            // twice; `TS_REC`).
            s.u32(st.ts1, 0x80000003);
            s.u64(st.ts1 + 0x04, js + c.ts_slot as u64);
            s.u64(st.ts1 + 0x0C, js + c.gpu_start as u64);
            s.u64(st.ts1 + 0x14, js + c.gpu_start as u64);
            s.u64(st.ts1 + 0x1C, state_va);
            s.u64(st.ts1 + 0x24, user_ts); // the user timestamps, if any
            s.u64(st.ts1 + 0x2C, js + c.end_slot as u64);
            if let Some(b) = TS_REC::ver.block {
                s.u64(st.ts1 + b, js + c.ts_block as u64); // the tick block
            }
            // The wait for idle: the single word 1.
            s.u32(st.wfi, 1);
            // Type 3, the second timestamp (the start, then the end).
            let s = s2;
            s.u32(st.ts2, 3);
            s.u64(st.ts2 + 0x04, js + c.ts_slot as u64);
            s.u64(st.ts2 + 0x0C, js + c.gpu_start as u64);
            s.u64(st.ts2 + 0x14, js + (c.gpu_start + 8) as u64);
            s.u64(st.ts2 + 0x1C, state_va);
            s.u64(st.ts2 + 0x24, user_ts); // the user timestamps, if any
            s.u64(st.ts2 + 0x2C, js + c.end_slot as u64);
            if let Some(b) = TS_REC::ver.block {
                s.u64(st.ts2 + b, js + c.ts_block as u64); // the tick block
            }
            // Type 0xC, the start record, 0x7C bytes. A stopped job rewinds
            // to the stream's start: the context record, or the first perf
            // marker before it, as macOS's.
            let f = st.fin;
            s.u32(f, 0x0C);
            s.u64(f + 0x04, stats_va);
            s.u64(f + 0x0C, state_va);
            s.u32(f + 0x14, ctx); // the job state's context ID
            s.u64(f + 0x18, js + 0x76C);
            s.u64(f + st.fin_fw_word, fw_word_va); // the firmware stamp word
            s.u32(f + st.fin_dep, 0); // dependency flag
            s.u64(f + st.fin_payload, strm + (m + st.ctx_uma) as u64); // the context's UMA group
            s.u32(f + st.fin_rewind, 0u32.wrapping_sub((f + 2 * m) as u32)); // the rewind
            s.u8(f + st.fin_flags, 0); // flags (no deps)
            s.u64(f + st.fin_stale, js + o.stale as u64);
            s.u64(f + st.fin_word, js + o.fin_word as u64);

            // Type 2, the terminator.
            s.u32(st.term, 0x40000002);
        }
        Ok(G15ClJob {
            job_state,
            times,
            stream,
            notifier,
            _cdm_stream: cdm_stream,
            wait: [const { None }; 2 + G15_CL_ORDER_MAX],
            n: 0,
            stamp: 0,
            kicks: 0,
            ctx,
            uma: G15UmaRef::new(uma),
            _save: save,
            tr_kinds: 0,
            tr_cdm: cdm.map_or(0, |c| c.0),
            tr_waits: [None; 2 + G15_CL_ORDER_MAX],
            tr_save: (preempt_gva, own_save),
        })
    }

    /// Submits `job` on `ch` as its next job n: the per-job numbers (stamp
    /// n * 0x100, job ID and counters n), the device's next notifier key,
    /// the records at the channel's slot cursor (stamp barriers on `after`,
    /// when `prev` on the channel's last job, and on `others` first), one more
    /// submission on the UMA pool, the compute ring's entry and write index,
    /// then the doorbell. Returns the submission in transit, for
    /// `g15_track`.
    pub(super) fn g15_cl_submit(
        &self,
        ch: &mut G15ClChannel,
        job: &mut G15ClJob,
        after: Option<G15After>,
        prev: bool,
        others: &[Option<G15After>],
    ) -> Result<G15Transit<'_>> {
        let row = ch.prio.row();
        let cl_ring = fw::g15::ring(row, 2);
        self.g15_chan_fresh(ch);
        // The job and record counters wrap, as the channel serves queues
        // for the device's lifetime: 2^32 jobs at 15,000 a second are 3.3
        // days. The stamps compare wrapping.
        let n = ch.submitted.wrapping_add(1);
        let stamp = n << 8; // the previous job's value + 0x100, low byte 0

        // A channel's next job starts at its last one's retire, and that
        // job's end timestamps land later, in its post-process: a job that
        // reads them waits for the host word.
        let prev = if prev { self.g15_chan_after(ch) } else { None };
        let others = others.iter().copied().flatten().map(Some);
        // `Iterator::chain`: `pin_init::Init` has a `chain` for every type.
        let waits = Iterator::chain([after, prev].into_iter(), others);
        for ((w, t), a) in job
            .wait
            .iter_mut()
            .zip(job.tr_waits.iter_mut())
            .zip(waits)
        {
            *t = a.map(|a| (a.index, a.stamp, a.host));
            *w = a
                .map(|a| self.g15_barrier_rec(a, a.host, stamp, n))
                .transpose()?;
        }
        let records = 1 + job.wait.iter().flatten().count() as u32;
        let mut rings = self.g15.rings.lock();
        self.g15_ring_room(cl_ring, rings[cl_ring], ch, ch.submitted_records, records)?;
        let transit = self.g15_transit();
        // The notifier's first job takes its key, in ring order.
        let mut key = job.notifier.key.load(Ordering::Relaxed);
        let first = key == 0;
        if first {
            key = self.g15.ntf_keys.fetch_add(1, Ordering::Relaxed);
            job.notifier.key.store(key, Ordering::Relaxed);
        }
        job.kicks = job.notifier.add_kicks(1);
        let slot = ch.submitted_records;
        job.n = n;
        job.stamp = stamp;
        let js = job.job_state.gpu_va().get();
        // SAFETY: in-bounds fields of the job's own buffers and the
        // channel's record slots.
        unsafe {
            let o = &CL_JS::ver;
            let st = &CL_STRM::ver;
            let j = W(job.job_state.raw_ptr());
            j.u64(4, u64::from(n)); // +0x04 the queue's job counter
            j.u32(o.c.stamp, stamp); // stamp value
            j.id(o.c.job_id, n); // job ID (unique)
            j.u32(o.counter, n.wrapping_sub(1)); // the queue's CL counter
            if first {
                W(job.notifier.node.raw_ptr()).u32(8, key); // the notifier key
            }
            // The records past the perf markers, when there are
            // (`g15_cl_job_new`), and the markers' job IDs.
            let m = if self.g15.perfctr { PERF_MARKER } else { 0 };
            let s = W(job.stream.raw_ptr().wrapping_add(m));
            let s2 = W(job.stream.raw_ptr().wrapping_add(2 * m));
            if m != 0 {
                let s0 = W(job.stream.raw_ptr());
                s0.u32(8, n);
                s0.u32(st.ts2 + m + 8, n);
            }
            s.u32(0x34, key); // context +0x30 the notifier key
            s.id(st.ctx_job_id, n); // context +0x4C job ID
            s.u64(st.ctx_counter, u64::from(n)); // context +0x1A8 jobState+0x04
            s.id(st.ts1 + TS_REC::ver.job_id, n); // first timestamp: job ID
            s2.id(st.ts2 + TS_REC::ver.job_id, n); // second timestamp: job ID
            s2.id(st.fin + st.fin_job_id, n); // start +0x24 job ID
            s2.u32(st.fin + st.fin_stamp, stamp); // start +0x30 the stamp value
            let w = W(ch.chan_cached.raw_ptr());
            for (i, b) in job.wait.iter().flatten().enumerate() {
                w.u64((slot.wrapping_add(i as u32) % 256) as usize * 8, va(b)); // a barrier's record slot
            }
            w.u64((slot.wrapping_add(records - 1) % 256) as usize * 8, js); // the job's
        }
        // SAFETY: an in-bounds u64 store after the job's times (the timeline's
        // submit time).
        unsafe { W(job.times.raw_ptr()).u64(16, self.g15.perf.fw_now()) };
        crate::mem::dc_civac(job.times.raw_ptr().cast_const(), TIMES_SIZE);
        // The firmware invalidates the job state, stream, barrier and
        // notifier before it reads them: clean them to memory.
        crate::mem::dc_civac(job.job_state.raw_ptr().cast_const(), job.job_state.len());
        if first {
            crate::mem::dc_civac(job.notifier.node.raw_ptr().cast_const(), 0x40);
        }
        crate::mem::dc_civac(job.stream.raw_ptr().cast_const(), job.stream.len());
        for b in job.wait.iter().flatten() {
            crate::mem::dc_civac(b.raw_ptr().cast_const(), b.len());
        }
        core::sync::atomic::fence(Ordering::Release);
        job.uma.count_submit();
        let state_va = ch.state.gpu_va().get();
        let idx = rings[cl_ring];
        rings[cl_ring] = (idx + 1) % 256;
        let ring = self.g15_ring_base(cl_ring);
        // SAFETY: the ring entry (slot idx % 256 of the ring's storage) and
        // the write index are within the 128 KiB ring region.
        unsafe {
            let e = W(ring.add(cl_ring * fw::g15::RING_STRIDE + 8 + (idx % 256) as usize * 24));
            e.u64(0x00, self.g15.perf.fw_now()); // submit time
            e.u64(0x08, state_va); // state FWVA
            e.u32(0x10, 2); // class = CL
            e.u16(0x14, (slot.wrapping_add(records) % 256) as u16); // command ID
            e.u8(0x16, ch.stamp_index as u8); // stamp index
            e.u8(0x17, 1); // flag (processed when != 0)
            self.g15_ring_clean(cl_ring, e.0, 24); // the entry first, then the index
            ring.add(cl_ring * fw::g15::RING_STRIDE)
                .cast::<u32>()
                .write_volatile((idx + 1) % 256);
            self.g15_ring_clean(cl_ring, ring.add(cl_ring * fw::g15::RING_STRIDE), 4);
        }
        drop(rings);
        ch.submitted = job.n;
        ch.submitted_records = slot.wrapping_add(records);
        self.g15_bell(row, 2);
        Ok(transit)
    }

    /// Submits `job` on `chan` and tracks it: `done` runs once the job is
    /// complete. The job first waits for `after`, its queue's last render
    /// pass, when `prev` for its channel's last job's post-process, under
    /// `G15_CL_ORDER` for the post-process of the last job of each of its
    /// VM's other compute channels, and for `also`, its queue's previous
    /// compute channel's last job (`G15_CL_RQ_STAGE0`), on stamp barriers.
    /// `also` takes the first barrier the order left free; with all of them
    /// taken the order already waits for that channel.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn g15_cl_run(
        &self,
        chan: &Arc<Mutex<G15ClChannel>>,
        mut job: G15ClJob,
        vm: mmu::VmBind,
        after: Option<G15After>,
        prev: bool,
        also: Option<G15After>,
        done: KBox<dyn FnMut(Option<Error>) + Send>,
    ) -> Result {
        // A submission that meets a firmware stop waits for the resume
        // without the channel lock, then submits again (`g15_ring_room`
        // takes no ring entry and writes nothing before it returns
        // `EAGAIN`).
        // Under `G15_CL_ORDER`, the order lock is held from reading the
        // other channels' last jobs until this one is rung: two of the VM's
        // jobs rung at once would each wait only for the other's
        // predecessor and run together. It is dropped before any wait for
        // a resume; the ring's own wait (`g15_ring_room`) is bounded and
        // takes no lock a submission waits on.
        let order = G15_CL_ORDER.load(Ordering::Relaxed) != 0;
        let (gen, pid, transit) = loop {
            self.g15_wait_stamp_room(&[chan])?;
            let held = order.then(|| self.g15.cl_order.lock());
            let mut others = if order {
                self.g15_cl_vm_after(chan)
            } else {
                [None; G15_CL_ORDER_MAX]
            };
            let waits = others.iter().flatten().count() as u32;
            if let Some(o) = others.iter_mut().find(|o| o.is_none()) {
                *o = also;
            }
            let mut ch = chan.lock();
            match self.g15_cl_submit(&mut ch, &mut job, after, prev, &others) {
                Err(e) if e == EAGAIN => {
                    drop(ch);
                    drop(held);
                    self.g15_wait_resume()?;
                }
                r => {
                    let transit = r?;
                    if waits != 0 {
                        G15_CL_ORDER_WAITS.fetch_add(waits, Ordering::Relaxed);
                    }
                    break (ch.gen, Self::g15_chan_pid(&ch), transit);
                }
            }
        };
        mod_dev_dbg!(
            self.dev,
            "G15: CL job {} rung (ctx {}, stamp {:#x})\n",
            job.n,
            job.ctx,
            job.stamp
        );
        let job_kicks = job.kicks;
        self.g15_track(
            G15ClPending {
                chan: chan.clone(),
                stamp: job.stamp,
                n: job.n,
                ctx: job.ctx,
                pid,
                ta: None,
                work: G15Work::Cl(job),
                _vm: vm,
                done,
                signaled: false,
                error: None,
                since: Instant::<Monotonic>::now(),
                fw_at: None,
                host_at: None,
                late: false,
                kicks: job_kicks,
            },
            gen,
            transit,
        );
        Ok(())
    }
}
