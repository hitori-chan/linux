// SPDX-License-Identifier: GPL-2.0-only

//! G15 UMA page pools.
//!
//! Spec: uma.md.

use super::*;

/// The page reserves of a job's register list as Metal asks for them, for a
/// simdgroup of this many pages (debugfs `asahi/g15_uma_reserve`, read at
/// each job's build), or the kext's defaults (0).
pub(crate) static G15_UMA_RESERVE: AtomicU32 = AtomicU32::new(0);
/// The jobs built with Metal's reserves so far (read with the switch).
pub(crate) static G15_UMA_RESERVED: AtomicU32 = AtomicU32::new(0);

/// The pages of Metal's largest threadgroup (1024 threads, no stack), which
/// every compute pass of it asks for.
pub(super) const G15_UMA_CL_PAGES: u64 = 190;

/// A job's two reserve words: a USC's (`0xA598` CL, `0xA5A0` TA, `0xA5A8`
/// 3D: the minimum in bits 15:0, the reload in 31:16, the maximum in 47:32)
/// and an MGPU's (`0xD410`, `0xD418`, `0xD428`: the minimum in 15:0, the
/// maximum in 53:32). The kext writes 0x20, 0x40, 0x60 and 0x100, 0x300 for
/// a command without a request, and Metal's request always has one, sized
/// from the pages `pages` of its largest simdgroup or threadgroup
/// (`SpillInfoGen3::checkSpillParamsForCompute`, `AGXMetalG15X_M1_273`
/// 0x24de13238; `getSpillParamsForVertex` 0x24de13cb4;
/// `checkSpillParamsForFragment` 0x24de130c4).
pub(super) fn g15_uma_reserve(pages: Option<u64>) -> (u64, u64) {
    let Some(p) = pages else {
        return (0x60_0040_0020, ((0x60 * 8) << 32) | (0x20 * 8));
    };
    let max = (p - 1).min(0x60);
    let reload = max.min(0x41) - 1;
    let min = if max >= 0x22 { 0x20 } else { reload - 1 };
    (
        max << 32 | reload << 16 | min,
        (reload + p) << 32 | (reload + p - 1).min(0x20 * 8),
    )
}

/// The pages a render stage's or a compute job's reserves are sized from
/// under `G15_UMA_RESERVE`: none for a job with ray-unit state.
pub(super) fn g15_uma_reserve_pages(compute: bool, ray_query: bool) -> Option<u64> {
    let p = G15_UMA_RESERVE.load(Ordering::Relaxed);
    if p == 0 || ray_query {
        return None;
    }
    G15_UMA_RESERVED.fetch_add(1, Ordering::Relaxed);
    Some(if compute { G15_UMA_CL_PAGES } else { p.into() })
}

/// A UMA page pool. The GPU's page manager (gUPM) backs a launch's dynamic
/// on-chip storage with its pages. Every job registers its pool at the
/// pool's descriptor-table slot: its data master's, or its queue's render
/// pool; the firmware keys a pool by its state and slot, not by channel.
pub(crate) struct G15Uma {
    /// The descriptor-table slot (0..255); the pool ID is slot + 1.
    pub(crate) slot: u32,
    /// The pool memory, page list and backup list.
    pub(super) mem: G15UmaMem,
    /// The pool state ("UMA Page Pool State"), in `lay`'s layout.
    pub(crate) state: fw::types::GpuArray<u8>,
    /// The state's layout, the firmware version's.
    lay: &'static G15UmaLayout,
    /// The u64 submit count: one more per job before its doorbell. The
    /// firmware flushes the slot when its completion count catches up.
    pub(super) submits: fw::types::GpuArray<u8>,
    /// The host's copy of the submit count, which it stores there: counted
    /// under the rings lock, so a store never reads the firmware's line back.
    submitted: AtomicU64,
    /// The metrics buffer: one 0x40-byte slot per job, where the GPU writes
    /// the kick's peak page use (register 0x14070), mapped firmware
    /// non-cacheable as `AGXUMAHWMetrics::init` maps it.
    pub(super) metrics: fw::types::GpuArray<u8>,
    /// The next metrics slot (a byte offset, modulo 0x4000).
    pub(super) metrics_next: AtomicU32,
    /// The jobs built on the pool (`G15UmaRef`) that the host has not freed,
    /// rung or not. The host frees a rung job after its host stamp word,
    /// which the firmware writes after the job's post-process, and each data
    /// master's post-process retires the pool first (`AGFA_UMAPoolRetire`;
    /// 27.3 `sub_FFFFFC000002BED4`, from `sub_FFFFFC0000022000` TA,
    /// `sub_FFFFFC0000022DE4` 3D and `sub_FFFFFC0000023DC4` CL): with none
    /// held and the completion count at the submit count, the firmware is
    /// done with the pool (`G15Uma::done`). A compute job is built at the
    /// submit ioctl, its pool's state and slot in its stream, and rung when
    /// the scheduler runs it: a pool its queue replaced meanwhile (a ray
    /// query's larger one) must not count as done, or its slot would go to
    /// another client's pool before the job registers it there.
    held: AtomicU32,
}

/// The data masters with a pool of their own; the index is the pool's
/// descriptor-table slot. macOS gives the TA and 3D channels pools apart
/// from the compute one. A 3D job on the pool every job shared listed pages
/// twice, which put two compute threads' stacks on one page (uma.md, pages
/// listed twice).
#[derive(Clone, Copy)]
pub(crate) enum G15UmaDm {
    /// Compute.
    Cl = 0,
    /// The TA (vertex) stage.
    Ta = 1,
    /// The 3D (fragment) stage.
    D3 = 2,
}

/// The pools: one per `G15UmaDm`.
pub(crate) const G15_UMA_POOLS: u32 = 3;

/// The GPU-read part of a pool: its blocks, the page list and the backup
/// list, in the address space of the jobs that use it (the kernel half for
/// the device's pool, the queue's VM for a queue's, as macOS maps a client's
/// pool in the client's).
pub(crate) struct G15UmaMem {
    /// The blocks of 8192 pages of 4 KiB, GPU read-write.
    blocks: KVec<fw::types::GpuArray<u8>>,
    /// The page list: a ring of `cap` u64 page addresses.
    pages: fw::types::GpuArray<u8>,
    /// The page list's capacity: `G15_UMA_CAPACITY`, or for a pool with
    /// more pages (a ray query's) their count rounded up to a power of two.
    cap: usize,
    /// The backup range list (eight 8-byte entries per block), for a pool
    /// reset.
    backup: fw::types::GpuArray<u8>,
}

impl G15UmaMem {
    /// Allocates `blocks` blocks and the two lists from `a`.
    pub(crate) fn new(a: &mut alloc::DefaultAllocator, blocks: usize) -> Result<G15UmaMem> {
        let mut mem = KVec::new();
        for _ in 0..blocks {
            mem.push(
                a.array_empty_tagged::<u8>(G15_UMA_BLOCK_PAGES * 0x1000, b"UMAM")?,
                GFP_KERNEL,
            )?;
        }
        let cap = (blocks * G15_UMA_BLOCK_PAGES)
            .next_power_of_two()
            .max(G15_UMA_CAPACITY);
        Ok(G15UmaMem {
            blocks: mem,
            pages: a.array_empty_tagged::<u8>(cap * 8, b"UMAL")?,
            cap,
            backup: a.array_empty_tagged::<u8>(blocks * 0x40, b"UMAB")?,
        })
    }

    /// The pool's pages.
    fn n_pages(&self) -> usize {
        self.blocks.len() * G15_UMA_BLOCK_PAGES
    }

    /// Writes page i at entry i of the page list
    /// (AGXUMAFList::populatePagePool), the rest of the ring 0, and cleans
    /// it from the CPU's cache.
    fn fill(&self) {
        let l = self.pages.raw_ptr().cast::<u64>();
        for (k, blk) in self.blocks.iter().enumerate() {
            let base = blk.gpu_va().get() & G15_GPU_VA_MASK;
            for j in 0..G15_UMA_BLOCK_PAGES {
                // SAFETY: entry k * 8192 + j < the pool's pages <=
                // the list's capacity, within the page list.
                unsafe {
                    l.add(k * G15_UMA_BLOCK_PAGES + j)
                        .write_volatile(base + (j as u64) * 0x1000)
                };
            }
        }
        crate::mem::dc_civac(self.pages.raw_ptr().cast_const(), self.n_pages() * 8);
    }
}

/// A device pool's blocks of 8192 pages (32 MiB). Metal's minimum for a
/// compute pass on this chip is 14952 pages, and macOS's private pool for
/// it is 64 MiB.
pub(crate) const G15_UMA_DEVICE_BLOCKS: usize = 5;
/// A queue's render pool (`asahi.g15_uma_pools`) and a VM's compute pool:
/// 128 MiB, the low end of the shared pools macOS gives each client (its
/// compute pool for a stack-free kernel 128 to 160 MiB, uma.md, Sizes).
pub(super) const G15_UMA_QUEUE_BLOCKS: usize = 4;
/// The render and compute pools held at once, those of gone queues included (4 GiB),
/// before a new VM waits for a gone queue's pool to go: a pool per queue
/// under dEQP-EGL at 8 jobs pinned 35 GB and ran the Mac out of memory
/// (r146).
pub(super) const G15_UMA_MAX_POOLS: usize = 32;
pub(super) const G15_UMA_BLOCK_PAGES: usize = 8192;
/// The page list's capacity, above any pool's pages but a ray query's
/// (`G15UmaMem::cap`).
pub(super) const G15_UMA_CAPACITY: usize = 0x10000;
/// A ray query's pool at most: a render pass's two stages' SCS and stacks on
/// every core, beside Metal's least pool (16 blocks, 512 MiB). macOS's page
/// list holds 0x200000 entries (uma.md, the page list).
pub(super) const G15_UMA_RQ_MAX_PAGES: usize = 0x20000;
/// The GPU's view of a VA: its low 43 bits (bit 42 selects the kernel half).
pub(super) const G15_GPU_VA_MASK: u64 = 0x7FF_FFFF_FFFF;

/// Where the pool state keeps the fields the driver writes past +0x2F (the
/// ID, slot, page list, capacity, head, tail, flag and free pages before it
/// keep their places).
///
/// 27.3 (`AGXUSCPrivMemFList::populateInitialFirmwareState` 0xfffffe0008c0da54;
/// the firmware's kick gate `sub_FFFFFC000002BC40`, register
/// `sub_FFFFFC000002B900` and retire `sub_FFFFFC000002BED4` against 14.8.3's
/// `AGFA_UMAPoolCanKick`, `AGFA_UMAPoolRegister` and `AGFA_UMAPoolRetire`;
/// the store counts in `sub_FFFFFC0000016B80` and `sub_FFFFFC0000016EA8`, T)
/// puts the backup list at +0x30 and the reset state at +0x44, and the backup
/// entries, the submit count's address, the completion count, the shared flag
/// and the four store and stored-kick bytes four bytes on. The state grows to
/// 0x98 (the register's clean), with the new +0x40 (`chip+0x69c`, no firmware
/// reader found: 0, not verified) and the kick limit at +0x94.
pub(crate) struct G15UmaLayout {
    /// The state's size, which the firmware cleans and invalidates.
    size: usize,
    /// The backup list (u64), the reset state (0: none), the backup entries,
    /// the submit count's address (u64) and the completion count (u64).
    backup: usize,
    reset: usize,
    backup_n: usize,
    submits: usize,
    completions: usize,
    /// The shared flag, then the stores in flight and the stored kicks, four
    /// bytes.
    shared: usize,
    stores: usize,
    /// The kick limit.
    kicks: usize,
}

/// 27.2's pool state.
pub(crate) const G15_UMA_V27_2: G15UmaLayout = G15UmaLayout {
    size: 0x98,
    backup: 0x30,
    reset: 0x44,
    backup_n: 0x48,
    submits: 0x4C,
    completions: 0x54,
    shared: 0x5C,
    stores: 0x60,
    kicks: 0x94,
};

impl core::fmt::Debug for G15Uma {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("G15Uma").field("slot", &self.slot).finish()
    }
}

/// Writes the u64 at `p` the firmware reads: one access where it is 8-byte
/// aligned (14.8.3's offsets), else its halves, low first (27.2's +0x4C and
/// +0x54). The kernel's Rust target is strict-align, so an unaligned u64
/// access becomes byte accesses, and an unaligned volatile one is undefined.
///
/// # Safety
///
/// `p` is 4-byte aligned and valid for an 8-byte write.
unsafe fn w64(p: *mut u8, v: u64) {
    if (p as usize) % 8 == 0 {
        // SAFETY: an aligned u64, valid per the caller.
        unsafe { p.cast::<u64>().write_volatile(v) };
    } else {
        // SAFETY: two aligned u32s, valid per the caller.
        unsafe {
            p.cast::<u32>().write_volatile(v as u32);
            p.add(4).cast::<u32>().write_volatile((v >> 32) as u32);
        }
    }
}

/// Reads the u64 at `p` the firmware writes, as `w64` splits it: an unaligned
/// one by halves, the high half again until it agrees, which a count that
/// only grows cannot fool.
///
/// # Safety
///
/// `p` is 4-byte aligned and valid for an 8-byte read.
unsafe fn r64(p: *const u8) -> u64 {
    if (p as usize) % 8 == 0 {
        // SAFETY: an aligned u64, valid per the caller.
        return unsafe { p.cast::<u64>().read_volatile() };
    }
    loop {
        // SAFETY: two aligned u32s, valid per the caller.
        let (hi, lo, again) = unsafe {
            (
                p.add(4).cast::<u32>().read_volatile(),
                p.cast::<u32>().read_volatile(),
                p.add(4).cast::<u32>().read_volatile(),
            )
        };
        if hi == again {
            return (u64::from(hi) << 32) | u64::from(lo);
        }
    }
}

impl G15Uma {
    /// The pool's blocks of `G15_UMA_BLOCK_PAGES` pages.
    pub(crate) fn blocks(&self) -> usize {
        self.mem.blocks.len()
    }

    /// Sets up a pool at descriptor-table `slot` over `mem`, its state,
    /// submit count and metrics in the kernel's allocators. `shared`: a
    /// client's compute pool, which its compute channels share.
    pub(crate) fn new(
        alloc: &mut KernelAllocators,
        mem: G15UmaMem,
        slot: u32,
        shared: bool,
        lay: &'static G15UmaLayout,
    ) -> Result<G15Uma> {
        let metrics = alloc.gpu_fw_nc.array_empty_tagged::<u8>(0x4000, b"UMAX")?;
        let state = alloc.shared.array_empty_tagged::<u8>(lay.size, b"UMAS")?;
        let submits = alloc.stamp.array_empty_tagged::<u8>(8, b"UMAC")?;
        let pages_gva = mem.pages.gpu_va().get() & G15_GPU_VA_MASK;
        let backup_gva = mem.backup.gpu_va().get() & G15_GPU_VA_MASK;
        let n = mem.n_pages();
        mem.fill();
        // SAFETY: in-bounds stores into the pool's own freshly allocated
        // (zeroed) buffers.
        unsafe {
            // The backup ranges: bits 47:12 the page address, 63:52 the page
            // count. A block takes three, then five zero entries.
            let b = mem.backup.raw_ptr().cast::<u64>();
            for (k, blk) in mem.blocks.iter().enumerate() {
                let base = blk.gpu_va().get() & G15_GPU_VA_MASK;
                b.add(k * 8).write_volatile(base | 0xFFF << 52);
                b.add(k * 8 + 1)
                    .write_volatile((base + 0xFFF000) | 0xFFF << 52);
                b.add(k * 8 + 2)
                    .write_volatile((base + 0x1FFE000) | 2 << 52);
            }
            // The pool state (AGXUMAFList::populateFirmwareState).
            let s = state.raw_ptr();
            s.cast::<u64>().write_volatile(u64::from(slot) + 1); // +0x00 pool ID
            s.add(0x08).cast::<u32>().write_volatile(slot); // +0x08 table slot
            s.add(0x14).cast::<u64>().write_unaligned(pages_gva); // page list
            s.add(0x1C).cast::<u32>().write_volatile(mem.cap as u32);
            s.add(0x20).cast::<u32>().write_volatile(0); // head
            s.add(0x24)
                .cast::<u32>()
                .write_volatile((n % mem.cap) as u32); // tail
            s.add(0x2C).cast::<u32>().write_volatile(n as u32); // free pages
            s.add(lay.backup).cast::<u64>().write_unaligned(backup_gva); // backup list
            s.add(lay.backup_n)
                .cast::<u32>()
                .write_volatile(8 * mem.blocks.len() as u32); // backup entries
            w64(s.add(lay.submits), submits.gpu_va().get()); // -> submit count
            w64(s.add(lay.completions), 0); // completion count

            // +0x58 (27.2 +0x5C) "shared and compute", as macOS marks each
            // client's compute pool (AGXUMAFList::populateFirmwareState).
            // The firmware then counts the pool's context stores in flight
            // (+0x5C, 27.2 +0x60, AGFA_CtxStoreRequest), the stored kicks
            // that hold pages (the next three bytes, AGFA_UMAPoolKickStats),
            // and holds a fresh kick on the pool until those are picked again
            // (AGFA_UMAPoolCanKick). On an unmarked pool a stage-2 store
            // stopped the GPU within 2 s of a second client's work.
            s.add(lay.shared)
                .cast::<u32>()
                .write_volatile(u32::from(shared));
            // 27.2's kick limit: 1, the kext's value for an unshared pool. A
            // shared one's is `getUMAMaxActiveCDMKicksPerMGPU`'s (1 to 3, by
            // a field not decoded); no firmware reader was found, so 1 (not
            // verified).
            s.add(lay.kicks).cast::<u32>().write_volatile(1);
        }
        crate::mem::dc_civac(mem.backup.raw_ptr().cast_const(), mem.blocks.len() * 0x40);
        crate::mem::dc_civac(state.raw_ptr().cast_const(), lay.size);
        crate::mem::dc_civac(submits.raw_ptr().cast_const(), 8);
        Ok(G15Uma {
            slot,
            mem,
            state,
            lay,
            submits,
            submitted: AtomicU64::new(0),
            metrics,
            metrics_next: AtomicU32::new(0),
            held: AtomicU32::new(0),
        })
    }

    /// Fills the pool again after a host stop, as the kext's
    /// `AGXUMAFList::resetPagePoolState` and the next `populatePagePool` and
    /// `populateFirmwareState` do: every page back in the list, the head,
    /// tail and free count as at creation, no reset pending, and the submit
    /// and completion counts at 0. The firmware's restart forgets every
    /// pool's slot registration, so the next kick on the pool loads its
    /// table entry from this state.
    pub(super) fn reset(&self) {
        let n = self.mem.n_pages();
        self.mem.fill();
        // SAFETY: in-bounds stores into the pool's own state and submit
        // count, with the firmware stopped.
        unsafe {
            let s = self.state.raw_ptr();
            let lay = self.lay;
            s.add(0x20).cast::<u32>().write_volatile(0); // head
            s.add(0x24)
                .cast::<u32>()
                .write_volatile((n % self.mem.cap) as u32); // tail
            s.add(0x28).cast::<u32>().write_volatile(0); // flag
            s.add(0x2C).cast::<u32>().write_volatile(n as u32); // free pages
            s.add(lay.reset).cast::<u32>().write_volatile(0); // no reset pending
            w64(s.add(lay.completions), 0); // completion count

            // A shared pool's store and stored-kick counts: the restart
            // forgot those kicks.
            s.add(lay.stores).cast::<u32>().write_volatile(0);
            self.submits.raw_ptr().cast::<u64>().write_volatile(0);
        }
        self.submitted.store(0, Ordering::Release);
        crate::mem::dc_civac(self.state.raw_ptr().cast_const(), self.lay.size);
        crate::mem::dc_civac(self.submits.raw_ptr().cast_const(), 8);
    }

    /// Whether the firmware has completed every job submitted on the pool:
    /// its completion count (state +0x50, 27.2 +0x54) has reached the submit
    /// count.
    pub(super) fn idle(&self) -> bool {
        let s = self.state.raw_ptr();
        crate::mem::dc_civac(s.cast_const(), self.lay.size);
        // SAFETY: an in-bounds u64 read of the state.
        unsafe { r64(s.add(self.lay.completions)) == self.submitted.load(Ordering::Acquire) }
    }

    /// Zeroes the next job's metrics slot and returns its GPU VA. The
    /// zeroing completes at this CPU's next `sync()`: the publish's for a
    /// job made where it is submitted (`run_job`); a job made in the submit
    /// ioctl takes `metrics_slot_synced`.
    pub(super) fn metrics_slot(&self) -> u64 {
        let off = (self.metrics_next.fetch_add(0x40, Ordering::Relaxed) % 0x4000) as usize;
        let w = W::of(&self.metrics);
        w.zero(off, 0x40);
        // `gpu_fw_nc`: the firmware and the GPU read memory, not this CPU's
        // cache (`AGFA_UMAPoolKickStats` reads +0x08).
        crate::mem::dc_civac_nb(self.metrics.raw_ptr().wrapping_add(off).cast_const(), 0x40);
        self.metrics.gpu_va().get() + off as u64
    }

    /// `metrics_slot`, its zeroing completed.
    pub(super) fn metrics_slot_synced(&self) -> u64 {
        let va = self.metrics_slot();
        crate::mem::sync();
        va
    }

    /// Logs the pool state the firmware and the GPU keep (head, tail, flag,
    /// free pages, reset state, completions), the host's submit count and
    /// the pool's descriptor-table entry.
    pub(super) fn log(
        &self,
        dev: &kernel::device::Device,
        table: &fw::types::GpuArray<u8>,
        tag: &str,
    ) {
        let s = self.state.raw_ptr();
        let t = table.raw_ptr().wrapping_add(self.slot as usize * 0x20);
        crate::mem::dc_civac(s.cast_const(), self.lay.size);
        crate::mem::dc_civac(t.cast_const(), 0x20);
        crate::mem::dc_civac(self.submits.raw_ptr().cast_const(), 8);
        // SAFETY: in-bounds reads of the `lay.size`-byte state, the 8-byte
        // submit count and the slot's 0x20-byte table entry.
        unsafe {
            let r32 = |off: usize| (s.add(off) as *const u32).read_volatile();
            let e = |i: usize| (t.add(i * 8) as *const u64).read_volatile();
            dev_err!(
                dev,
                "G15: UMA pool {} (slot {}) {}: head {:#x} tail {:#x} flag {:#x} free {:#x} reset {} completions {} submits {}; table {:#x} {:#x} {:#x}\n",
                self.slot + 1,
                self.slot,
                tag,
                r32(0x20),
                r32(0x24),
                r32(0x28),
                r32(0x2C),
                r32(self.lay.reset),
                r64(s.add(self.lay.completions)),
                (self.submits.raw_ptr() as *const u64).read_volatile(),
                e(0),
                e(1),
                e(2)
            );
        }
    }

    /// Counts one more job in the firmware's submit count
    /// (AGXUMAFList::updateSubmitInfo), under the rings lock: the count is
    /// stored from the host's copy, and its clean completes at the
    /// publish's `sync()`, before the index that shows the job.
    fn count_fw_submit(&self) {
        let n = self.submitted.fetch_add(1, Ordering::Release) + 1;
        W::of(&self.submits).u64(0, n);
        crate::mem::dc_civac_nb(self.submits.raw_ptr().cast_const(), 8);
    }

    /// Whether the firmware is done with the pool: the host has freed every
    /// job built on it, and its completion count has reached its submit
    /// count.
    pub(super) fn done(&self) -> bool {
        self.held.load(Ordering::Acquire) == 0 && self.idle()
    }
}

/// A job's UMA pool. The pool counts the job (`G15Uma::held`) from its build
/// until the host frees it, so that the host knows when the firmware has
/// retired the pool.
pub(crate) struct G15UmaRef {
    uma: Arc<G15Uma>,
}

impl G15UmaRef {
    pub(crate) fn new(uma: Arc<G15Uma>) -> Self {
        uma.held.fetch_add(1, Ordering::AcqRel);
        Self { uma }
    }

    /// Counts one more job in the pool's submit count, before its doorbell.
    pub(super) fn count_submit(&self) {
        self.uma.count_fw_submit();
    }
}

impl core::fmt::Debug for G15UmaRef {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        self.uma.fmt(f)
    }
}

impl Drop for G15UmaRef {
    fn drop(&mut self) {
        self.uma.held.fetch_sub(1, Ordering::AcqRel);
    }
}

/// A render pool, the VM it is in, its queues, and since when it has had
/// none.
pub(super) struct G15UmaEntry {
    uma: Arc<G15Uma>,
    vm: Arc<Mutex<alloc::DefaultAllocator>>,
    users: u32,
    gone: Option<Instant<Monotonic>>,
    /// The VM's compute pool, apart from its render pool.
    cl: bool,
    /// The queues' priority class (`G15Prio::uma_class`).
    class: u8,
}

#[versions(AGX)]
impl GpuManager::ver {
    /// A queue's render pool, which its TA and 3D jobs share, in its VM
    /// (`vm`, the VM's allocator), or with `cl` its compute pool, of
    /// `blocks` blocks at least (0: `G15_UMA_QUEUE_BLOCKS`; a ray query's
    /// SCS needs more, `G15ClRq::pool_blocks`). With
    /// `asahi.g15_uma_pools=1` the queue gets its own render pool; with 2
    /// the queues of a VM share one, as macOS gives each client a render
    /// pool apart from its compute one. A VM's compute queues share its
    /// compute pool, marked shared (`G15Uma::new`), as macOS's
    /// (`AGXUMASharedPoolContainer`). Either is shared only among queues of
    /// one priority class (`class`, `G15Prio::uma_class`), as macOS keys
    /// its shared pools by class: the firmware holds a fresh kick on a shared
    /// compute pool until the kicks it stored are picked again, and a
    /// REALTIME job, which stores every other running slot at its
    /// registration and marks them, would wait on a pool whose stored kick
    /// is never picked while it waits (hangs.md). With 0, or no memory or
    /// slot left, None: its jobs take the device's pools.
    ///
    /// No other client's jobs may share the pool: the device's 3D pool lists
    /// pages twice under load, and two jobs handed one page share their
    /// imageblock and stack storage, so one process's tile words and stack
    /// land in another's (uma.md). With `G15_UMA_MAX_POOLS` held, the queue
    /// frees a gone queue's pool the firmware is done with, else waits for
    /// one, and goes past the bound when no queue has gone or after
    /// `2 * G15_DEAD_MS` (a gone queue's job still running).
    pub(crate) fn g15_uma_queue(
        &self,
        vm: &Arc<Mutex<alloc::DefaultAllocator>>,
        cl: bool,
        class: u8,
        blocks: usize,
    ) -> Option<Arc<G15Uma>> {
        let blocks = blocks.max(G15_UMA_QUEUE_BLOCKS);
        let mode = match crate::module_parameters::g15_uma_pools.value() {
            m if cl && m != 0 => 2,
            m => m,
        };
        if mode == 0 {
            return None;
        }
        let mut pools = self.g15.uma_pools.lock();
        Self::g15_uma_sweep(&mut pools);
        if mode == 2 {
            if let Some(e) = pools.iter_mut().find(|e| {
                Arc::ptr_eq(&e.vm, vm) && e.cl == cl && e.class == class && e.uma.blocks() >= blocks
            }) {
                e.users += 1;
                e.gone = None;
                return Some(e.uma.clone());
            }
        }
        // A gone queue's pool kept for its VM's next queue makes room at
        // once when the firmware is done with it: the bound is the pools'
        // memory, and waiting out their hold (r238) cost each new VM up to
        // 4 s once 32 were held.
        let mut waited = 0;
        while pools.len() >= G15_UMA_MAX_POOLS
            && pools.iter().any(|e| e.gone.is_some())
            && waited < 2 * G15_DEAD_MS
        {
            if let Some(i) = pools.iter().position(|e| e.gone.is_some() && e.uma.done()) {
                // Dropped under the lock, as the sweep drops them.
                let _ = pools.remove(i);
                continue;
            }
            drop(pools);
            kernel::time::delay::fsleep(Delta::from_millis(1));
            waited += 1;
            pools = self.g15.uma_pools.lock();
            Self::g15_uma_sweep(&mut pools);
        }
        // The next free slot after the last one taken, round the table, so a
        // freed pool's slot comes back last: a retire the firmware deferred
        // behind a pool-table flush in flight runs when the flush ends
        // (`sub_FFFFFC000003CF20`) and must not find the slot another pool's.
        let n = 256 - G15_UMA_POOLS;
        let from = self.g15.uma_slot_next.load(Ordering::Relaxed);
        let Some(slot) = (0..n)
            .map(|k| G15_UMA_POOLS + (from + k) % n)
            .find(|s| !pools.iter().any(|e| e.uma.slot == *s))
        else {
            dev_warn!(
                self.dev.as_ref(),
                "G15: no UMA pool for a queue (all {n} table slots held): it uses the device's\n"
            );
            return None;
        };
        self.g15
            .uma_slot_next
            .store((slot - G15_UMA_POOLS + 1) % n, Ordering::Relaxed);
        pools.reserve(1, GFP_KERNEL).ok()?;
        // One allocator lock at a time.
        let mem = G15UmaMem::new(&mut vm.lock(), blocks);
        let uma_lay = &G15_UMA_V27_2;
        let made = mem
            .and_then(|mem| G15Uma::new(&mut self.alloc.lock(), mem, slot, cl, uma_lay))
            .and_then(|u| Ok(Arc::new(u, GFP_KERNEL)?));
        match made {
            Ok(u) => {
                let e = G15UmaEntry {
                    uma: u.clone(),
                    vm: vm.clone(),
                    users: 1,
                    gone: None,
                    cl,
                    class,
                };
                pools.push(e, GFP_KERNEL).ok()?;
                Some(u)
            }
            Err(e) => {
                dev_warn!(
                    self.dev.as_ref(),
                    "G15: no UMA pool for a queue ({e:?}): it uses the device's\n"
                );
                None
            }
        }
    }

    /// Lets a queue's pool go with its queue. A pool with no queue left stays
    /// `G15_DEAD_MS` for its VM's next queue, then is freed, here, by the
    /// next queue's setup or by the poller, once the firmware is done with
    /// it (`G15Uma::done`): the pool's retire (`AGFA_UMAPoolRetire`, which
    /// flushes its slot and writes the state) runs in each job's
    /// post-processing, before the job's host stamp word. A new VM short of
    /// room under the bound frees one sooner (`g15_uma_queue`).
    /// The device's pool stays.
    pub(crate) fn g15_uma_put(&self, uma: &Arc<G15Uma>) {
        let mut pools = self.g15.uma_pools.lock();
        if let Some(e) = pools.iter_mut().find(|e| Arc::ptr_eq(&e.uma, uma)) {
            e.users -= 1;
            if e.users == 0 {
                e.gone = Some(Instant::<Monotonic>::now());
            }
        }
        Self::g15_uma_sweep(&mut pools);
        drop(pools);
        // The poller frees the pool once it may go (`g15_uma_reap`).
        self.g15_kick(false);
    }

    /// Frees the pools whose queues have gone (`g15_uma_put`), from the
    /// poller, as a gone queue may be the last; returns the jiffies to the
    /// pass that may free the next, `None` with none left. A pool past its
    /// hold waits for its jobs' frees, which no kick follows: it is looked
    /// at again each `G15_DEAD_MS`, so a job never freed (a restart's
    /// orphans, leaked) costs the poller no more than that.
    pub(super) fn g15_uma_reap(&self) -> Option<kernel::time::Jiffies> {
        let mut pools = self.g15.uma_pools.lock();
        Self::g15_uma_sweep(&mut pools);
        let left = pools
            .iter()
            .filter_map(|e| e.gone)
            .map(|t| match G15_DEAD_MS - t.elapsed().as_millis() {
                ms if ms > 0 => ms,
                _ => G15_DEAD_MS,
            })
            .min()?;
        Some(kernel::time::msecs_to_jiffies(left as u32).max(1))
    }

    fn g15_uma_sweep(pools: &mut KVec<G15UmaEntry>) {
        pools.retain(|e| {
            !(e.gone
                .is_some_and(|t| t.elapsed() >= Delta::from_millis(G15_DEAD_MS))
                && e.uma.done())
        });
    }

    /// The queues' pools held: render, compute, those of gone queues among
    /// them, and their pages of 4 KiB.
    pub(super) fn g15_uma_held(&self) -> (usize, usize, usize, usize) {
        let pools = self.g15.uma_pools.lock();
        let cl = pools.iter().filter(|e| e.cl).count();
        let gone = pools.iter().filter(|e| e.gone.is_some()).count();
        let pages = pools.iter().map(|e| e.uma.mem.n_pages()).sum();
        (pools.len() - cl, cl, gone, pages)
    }

    /// Runs `f` on the device's pools and every queue's.
    pub(super) fn g15_uma_each(&self, mut f: impl FnMut(&G15Uma)) {
        for uma in self.g15.uma.iter() {
            f(uma);
        }
        for e in self.g15.uma_pools.lock().iter() {
            f(&e.uma);
        }
    }
}
