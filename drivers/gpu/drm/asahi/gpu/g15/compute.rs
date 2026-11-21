// SPDX-License-Identifier: GPL-2.0-only

//! G15 compute (CL) jobs.
//!
//! Spec: cl-container.md, cl-job.md, metal-compute.md, register-lists.md,
//! stream.md.

use super::*;

/// [tr] The ray-query values a compute job takes in place of the plain
/// ones (ray-tracing.md § The job), set at runtime through debugfs
/// `asahi/g15_tr_scs`: `REG=VAL` pairs in hex for the registers below,
/// `17e0=V` (an entry put first in the list), `1a040=V` (the ray unit's
/// leaf stride, an entry put after it: 0, 27.x's firmware's init value, or
/// 4, 14.8.3's), `ctx3c=V` (the context record's `+0x3C`) and `clblocks=N`
/// (a new VM's compute pool, in blocks of 8192 pages, up to 8); `off`
/// clears them all.
const TR_SCS_REGS: [u32; 10] = [
    0x1A088, 0x1A090, 0x1A058, 0x1A060, 0x1A0B8, 0x1A0C0, 0x101D0, 0xD478, 0x1A0E8, 0x107A0,
];
static TR_SCS_SET: AtomicU32 = AtomicU32::new(0);
static TR_SCS_VALS: [AtomicU64; 10] = [const { AtomicU64::new(0) }; 10];
static TR_SCS_17E0: AtomicU64 = AtomicU64::new(0);
static TR_SCS_1A040: AtomicU64 = AtomicU64::new(u64::MAX); // MAX: not set
static TR_SCS_CTX3C: AtomicU32 = AtomicU32::new(0);
static TR_SCS_CLBLOCKS: AtomicU32 = AtomicU32::new(0);

/// [tr] Parses a write to `asahi/g15_tr_scs`.
pub(crate) fn g15_tr_scs_write(s: &str) -> Result {
    let hex = |v: &str| u64::from_str_radix(v.trim_start_matches("0x"), 16).map_err(|_| EINVAL);
    let (mut set, mut vals) = (0u32, [0u64; 10]);
    let (mut r17e0, mut ctx3c, mut clblocks) = (0u64, 0u64, 0u64);
    let mut r1a040 = u64::MAX;
    for tok in s.split_ascii_whitespace() {
        if tok == "off" {
            continue;
        }
        let (k, v) = tok.split_once('=').ok_or(EINVAL)?;
        let v = hex(v)?;
        match k {
            "17e0" => r17e0 = v,
            // 27.x's firmware writes 0 at init, 14.8.3's 4: only those
            "1a040" if v == 0 || v == 4 => r1a040 = v,
            "1a040" => return Err(EINVAL),
            "ctx3c" => ctx3c = v,
            "clblocks" if v <= 8 => clblocks = v,
            "clblocks" => return Err(EINVAL),
            _ => {
                let r = hex(k)? as u32;
                let i = TR_SCS_REGS.iter().position(|&x| x == r).ok_or(EINVAL)?;
                vals[i] = v;
                set |= 1 << i;
            }
        }
    }
    TR_SCS_SET.store(0, Ordering::Relaxed);
    for (a, v) in TR_SCS_VALS.iter().zip(vals) {
        a.store(v, Ordering::Relaxed);
    }
    TR_SCS_17E0.store(r17e0, Ordering::Relaxed);
    TR_SCS_1A040.store(r1a040, Ordering::Relaxed);
    TR_SCS_CTX3C.store(ctx3c as u32, Ordering::Relaxed);
    TR_SCS_CLBLOCKS.store(clblocks as u32, Ordering::Relaxed);
    TR_SCS_SET.store(set, Ordering::Release);
    Ok(())
}

/// [tr] Prints `asahi/g15_tr_scs`: the values in force, in the write's form.
pub(crate) fn g15_tr_scs_show(f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
    let set = TR_SCS_SET.load(Ordering::Acquire);
    for (i, r) in TR_SCS_REGS.iter().enumerate() {
        if set & (1 << i) != 0 {
            write!(f, "{r:x}={:x} ", TR_SCS_VALS[i].load(Ordering::Relaxed))?;
        }
    }
    let v = TR_SCS_1A040.load(Ordering::Relaxed);
    if v != u64::MAX {
        write!(f, "1a040={v:x} ")?;
    }
    writeln!(
        f,
        "17e0={:x} ctx3c={:x} clblocks={:x}",
        TR_SCS_17E0.load(Ordering::Relaxed),
        TR_SCS_CTX3C.load(Ordering::Relaxed),
        TR_SCS_CLBLOCKS.load(Ordering::Relaxed)
    )
}

/// [tr] The compute pool's blocks for a new VM (0: the default).
pub(crate) fn g15_tr_scs_clblocks() -> usize {
    TR_SCS_CLBLOCKS.load(Ordering::Relaxed) as usize
}

/// A compute job's own buffers, a fresh set per job in flight.
#[derive(Debug)]
pub(crate) struct G15ClJob {
    /// The 0x880-byte job state (tag 3), with the register list at +0x20,
    /// and the job's GPU start and end after it.
    /// GPU-readable: the CDM fetches the register list itself.
    pub(crate) job_state: fw::types::GpuArray<u8>,
    /// The job's times (`perf::TIMES_SIZE`).
    pub(crate) times: fw::types::GpuArray<u8>,
    /// The job's firmware stream: 0x2B8 bytes in a 0x2C0-byte slot,
    /// allocated as 0x400 so that every record stays in bounds.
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
    /// last render pass, then on its channel's last job.
    pub(super) wait: [Option<fw::types::GpuArray<u8>>; 2],
    /// The job's number on its channel (from 1; 0 until submitted).
    pub(crate) n: u32,
    /// The job's stamp: n * 0x100.
    pub(crate) stamp: u32,
    /// The job's context ID.
    pub(crate) ctx: u32,
    /// The UMA pool the job registers.
    pub(crate) uma: Arc<G15Uma>,
}

#[versions(AGX)]
impl GpuManager::ver {
    /// Builds a compute job for `ch`: its job state, stream and notifier,
    /// all but the per-job numbers that `g15_cl_submit` writes. `cdm` is the
    /// CDM control stream's GPU VA and its end's (`None`: a kernel stream
    /// holding one terminate block), `ctx` the context ID, `extra` more register list
    /// entries, `ts` the user timestamps (start, end): kernel VAs of slots in
    /// the client's timestamp buffers, 0 for none, `join` the previous
    /// job's notifier if the job shares it, and `uma` its VM's compute pool
    /// (None: the device's).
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
    ) -> Result<G15ClJob> {
        let uma = match uma {
            Some(u) => u,
            None => self.g15_uma_get(G15UmaDm::Cl)?,
        };
        let notifier = match join {
            Some(n) => n,
            None => Arc::new(self.g15_notifier_new(0, 0)?, GFP_KERNEL)?,
        };
        let (job_state, times, cdm_stream, stream) = {
            let mut guard = self.alloc.lock();
            let job_state = guard.job.array_empty_tagged::<u8>(CL_STATE, b"JS01")?;
            let times = guard.fw_nc.array_empty_tagged::<u8>(TIMES_SIZE, b"TIMS")?;
            let cdm_stream = match cdm {
                Some(_) => None,
                None => Some(guard.gpu.array_empty_tagged::<u8>(0x80, b"CDMS")?),
            };
            let stream = guard.job_fw.array_empty_tagged::<u8>(0x400, b"STRM")?;
            (job_state, times, cdm_stream, stream)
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
        if 0x20 + (24 + extra.len()) * 12 > 0x720 {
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
        let preempt_gva = ch.preempt.gpu_va().get() & G15_GPU_VA_MASK;
        let stats_va = self.initdata.buf_0x228.gpu_va().get();
        let user_ts = if ts != (0, 0) { js + 0x828 } else { 0 };

        // The register list: 22 entries of 12 bytes at +0x20, each a header
        // `(register & 0x3FFF8) | write-enable` and a u64 value. The UMA page
        // reservations are macOS's defaults: CDM minimum 0x20, reload 0x40,
        // maximum 0x60; DUPM 0x20 * 8 and 0x60 * 8.
        let mut entries: [(u32, u64); 22] = [
            (0x1A510, preempt_gva),
            (0x1A420, cdm_gva),
            (0x1A4D0, preempt_gva + G15_CL_PREEMPT_SLOTS),
            (0x1A4D8, preempt_gva + G15_CL_PREEMPT_SLOTS + 8),
            (0x1A4E0, preempt_gva + G15_CL_PREEMPT_SLOTS + 0x10),
            (0x1A4E8, preempt_gva + G15_CL_PREEMPT_SLOTS + 0x18),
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
        // [tr] The ray-query values, when set.
        let tr_set = TR_SCS_SET.load(Ordering::Acquire);
        for e in entries.iter_mut() {
            for (i, r) in TR_SCS_REGS.iter().enumerate() {
                if tr_set & (1 << i) != 0 && e.0 == r | 1 {
                    e.1 = TR_SCS_VALS[i].load(Ordering::Relaxed);
                }
            }
        }
        let tr_17e0 = TR_SCS_17E0.load(Ordering::Relaxed);
        let tr_1a040 = TR_SCS_1A040.load(Ordering::Relaxed);
        let tr_ctx3c = TR_SCS_CTX3C.load(Ordering::Relaxed);
        let n_entries = variant_list(&mut entries, self.cfg.gpu_variant);
        // SAFETY: every write is one in-bounds field of the job's own
        // freshly allocated buffers or of the channel's.
        unsafe {
            let j = W(job_state.raw_ptr());
            j.u32(0, 3); // +0x00 tag = CL
            j.u32(0x10, ctx); // +0x10 context ID
            j.u64(0x14, notifier_va); // +0x14 the notifier
            let mut n0 = 0;
            if tr_17e0 != 0 {
                n0 += j.reglist(0x20, &[(0x17E1, tr_17e0)]);
            }
            if tr_1a040 != u64::MAX {
                n0 += j.reglist(0x20 + n0 as usize * 12, &[(0x1A041, tr_1a040)]);
            }
            let n = n0 + j.reglist(0x20 + n0 as usize * 12, &entries[..n_entries]);
            let count = n + j.reglist(0x20 + n as usize * 12, extra);
            j.u64(0x720, js + 0x20); // self-address

            // The list's size in bytes << 16 | its entry count.
            j.u32(0x728, (count * 12) << 16 | count);
            j.u64(0x760, strm); // stream FWVA (slot start)
            j.u32(0x768, 0x2C0); // slot size
            j.u64(0x794, preempt_gva); // Metal's raw+0x58: the save area (0x1A510's)
            j.u64(0x79C, cdm_end); // raw+0x60: the CDM stream's end, as the kext copies them
            j.u64(0x7C4, 0x154024201); // chip config word (qword)
            j.u64(0x7E8, words_va); // host stamp word (stamp index 0)
            j.u64(0x7F0, words_va + 4); // firmware stamp word
            j.u8(0x7FC, ch.stamp_index as u8); // stamp index
            j.u32(0x800, 0); // channel index
            j.u32(0x804, 0); // no IO fences
            j.u64(0x818, times.gpu_va().get()); // the GPU start
            j.u64(0x820, times.gpu_va().get() + 8); // and end
            j.u64(0x828, ts.0); // the user timestamps
            j.u64(0x830, ts.1);

            // The UMA pool: its state, the clean-and-invalidate flag and the
            // job's metrics slot.
            j.u64(0x83E, uma_state_va);
            j.u8(0x846, 1);
            j.u64(0x857, metrics_va);

            // The stream, 0x2B8 bytes: the context record (0x1BC), a
            // timestamp (0x3C), a wait for idle (4), a timestamp (0x3C), the
            // start record (0x7C) and the terminator (4).
            let s = W(stream.raw_ptr());
            // Type 0xB, the context record (payload offsets + 4).
            s.u8(0, 0x0B);
            s.u64(0x14, js + 0x20); // +0x10 the command list
            s.u64(0x1C, stats_va); // +0x18 conv(*(fw+0x268))
            s.u64(0x24, state_va); // +0x20 the state
            s.u32(0x2C, ctx); // +0x28 context ID
            s.u32(0x30, g15_soft_faults()); // +0x2C HW soft faults
            s.u32(0x38, 0); // +0x34 desc+0x48C
            s.u32(0x3C, 0); // +0x38 channel index
            s.u32(0x40, tr_ctx3c); // +0x3C desc+0x460 != 0 ([tr] 0 unless set)
            s.u64(0x44, js + 0x76C); // +0x40 jobState+0x76C

            // +0x158 the UMA group: the pool state, no grow (+0x160,
            // +0x168), the metrics slot (never 0), +0x178 0.
            s.u64(0x15C, uma_state_va);
            s.u64(0x174, metrics_va);
            // +0x180…+0x198 the CDM context store A, B, C, D
            // (`encodeCLCommandSKUStream`): A, A + S, A + 2S, A + 2S + T.
            let cs = (ctx_store_va + 0x3FF) & !0x3FF;
            s.u64(0x184, cs); // +0x180
            s.u64(0x18C, cs + cs_s); // +0x188
            s.u64(0x194, cs + 2 * cs_s); // +0x190
            s.u64(0x19C, cs + 2 * cs_s + cs_t); // +0x198
            s.u64(0x1A4, js + 0x878); // +0x1A0 the stale flag
                                      // +0x1B0 the stale cutoff: the channel's kill word, or the
                                      // notifier's +0xA8, which the scheduler's gate also reads
            s.u64(
                0x1B4,
                ch.kill
                    .as_ref()
                    .map_or(notifier_va + 0xA8, |k| k.gpu_va().get()),
            );

            // Type 3, the first timestamp (bit 31 set), 0x3C bytes at +0x1BC.
            s.u32(0x1BC, 0x80000003);
            s.u64(0x1C0, js + 0x810);
            s.u64(0x1C8, js + 0x818);
            s.u64(0x1D0, js + 0x818);
            s.u64(0x1D8, state_va);
            s.u64(0x1E0, user_ts); // the user timestamps, if any
            s.u64(0x1E8, js + 0x868);
            // The wait for idle: the single word 1 at +0x1F8.
            s.u32(0x1F8, 1);
            // Type 3, the second timestamp, 0x3C bytes at +0x1FC.
            s.u32(0x1FC, 3);
            s.u64(0x200, js + 0x810);
            s.u64(0x208, js + 0x818);
            s.u64(0x210, js + 0x820);
            s.u64(0x218, state_va);
            s.u64(0x220, user_ts);
            s.u64(0x228, js + 0x868);
            // Type 0xC, the start record, 0x7C bytes at +0x238.
            s.u32(0x238, 0x0C);
            s.u64(0x23C, stats_va);
            s.u64(0x244, state_va);
            s.u32(0x24C, ctx); // +0x14 jobState+0x10
            s.u64(0x250, js + 0x76C);
            s.u64(0x260, words_va + 4); // +0x28 the firmware stamp word
            s.u32(0x28C, 0); // +0x54 dependency flag
            s.u64(0x290, strm + 0x15C); // +0x58 the context payload+0x158
            s.u32(0x298, 0u32.wrapping_sub(0x238)); // +0x60 the rewind to the context record
            s.u8(0x29C, 0); // +0x64 flags (no deps)
            s.u64(0x29D, js + 0x878); // +0x65
            s.u64(0x2A5, js + 0x860); // +0x6D

            // Type 2, the terminator at +0x2B4.
            s.u32(0x2B4, 0x40000002);
        }
        Ok(G15ClJob {
            job_state,
            times,
            stream,
            notifier,
            _cdm_stream: cdm_stream,
            wait: [None, None],
            n: 0,
            stamp: 0,
            kicks: 0,
            ctx,
            uma,
        })
    }

    /// Submits `job` on `ch` as its next job n: the per-job numbers (stamp
    /// n * 0x100, job ID and counters n), the device's next notifier key,
    /// the records at the channel's slot cursor (stamp barriers on `after`
    /// and, when `prev`, on the channel's last job first), one more
    /// submission on the UMA pool, the compute ring's entry and write index,
    /// then the doorbell. Returns the submission in transit, for
    /// `g15_track`.
    pub(super) fn g15_cl_submit(
        &self,
        ch: &mut G15ClChannel,
        job: &mut G15ClJob,
        after: Option<G15After>,
        prev: bool,
    ) -> Result<G15Transit<'_>> {
        const CL_RING: usize = fw::g15::ring(2);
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
        for (w, a) in job.wait.iter_mut().zip([after, prev]) {
            *w = a
                .map(|a| self.g15_barrier_rec(a, a.host, stamp, n))
                .transpose()?;
        }
        let records = 1 + job.wait.iter().flatten().count() as u32;
        let mut rings = self.g15.rings.lock();
        self.g15_ring_room(CL_RING, rings[CL_RING], ch, ch.submitted_records, records)?;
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
            let j = W(job.job_state.raw_ptr());
            j.u64(4, u64::from(n)); // +0x04 the queue's job counter
            j.u32(0x7F8, stamp); // stamp value
            j.u32(0x808, n); // job ID (unique u32)
            j.u32(0x80C, n.wrapping_sub(1)); // the queue's CL counter
            if first {
                W(job.notifier.node.raw_ptr()).u32(8, key); // the notifier key
            }
            let s = W(job.stream.raw_ptr());
            s.u32(0x34, key); // context +0x30 the notifier key
            s.u32(0x50, n); // context +0x4C job ID
            s.u64(0x1AC, u64::from(n)); // context +0x1A8 jobState+0x04
            s.u32(0x1F0, n); // first timestamp: job ID
            s.u32(0x230, n); // second timestamp: job ID
            s.u32(0x25C, n); // start +0x24 job ID
            s.u32(0x268, stamp); // start +0x30 the stamp value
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
        let idx = rings[CL_RING];
        rings[CL_RING] = (idx + 1) % 256;
        let ring = self.initdata.ring_area.raw_ptr();
        // SAFETY: the ring entry (slot idx % 256 of the ring's storage) and
        // the write index are within the 128 KiB ring region.
        unsafe {
            let e = W(ring.add(CL_RING * fw::g15::RING_STRIDE + 8 + (idx % 256) as usize * 24));
            e.u64(0x00, self.g15.perf.fw_now()); // submit time
            e.u64(0x08, state_va); // state FWVA
            e.u32(0x10, 2); // class = CL
            e.u16(0x14, (slot.wrapping_add(records) % 256) as u16); // command ID
            e.u8(0x16, ch.stamp_index as u8); // stamp index
            e.u8(0x17, 1); // flag (processed when != 0)
            crate::mem::dc_civac(e.0, 24); // the entry first, then the index
            ring.add(CL_RING * fw::g15::RING_STRIDE)
                .cast::<u32>()
                .write_volatile((idx + 1) % 256);
            crate::mem::dc_civac(ring.add(CL_RING * fw::g15::RING_STRIDE), 4);
        }
        drop(rings);
        ch.submitted = job.n;
        ch.submitted_records = slot.wrapping_add(records);
        self.g15_bell(2);
        Ok(transit)
    }

    /// Submits `job` on `chan` and tracks it: `done` runs once the job is
    /// complete. The job first waits for `after`, its queue's last render
    /// pass, and when `prev` for its channel's last job's post-process, on
    /// stamp barriers.
    pub(crate) fn g15_cl_run(
        &self,
        chan: &Arc<Mutex<G15ClChannel>>,
        mut job: G15ClJob,
        vm: mmu::VmBind,
        after: Option<G15After>,
        prev: bool,
        done: KBox<dyn FnMut(Option<Error>) + Send>,
    ) -> Result {
        // A submission that meets a firmware stop waits for the resume
        // without the channel lock, then submits again (`g15_ring_room`
        // takes no ring entry and writes nothing before it returns
        // `EAGAIN`).
        let (gen, pid, transit) = loop {
            self.g15_wait_stamp_room(&[chan])?;
            let mut ch = chan.lock();
            match self.g15_cl_submit(&mut ch, &mut job, after, prev) {
                Err(e) if e == EAGAIN => {
                    drop(ch);
                    self.g15_wait_resume()?;
                }
                r => {
                    let transit = r?;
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
