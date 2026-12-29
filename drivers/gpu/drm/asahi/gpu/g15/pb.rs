// SPDX-License-Identifier: GPL-2.0-only

//! G15 parameter buffers.
//!
//! The TA job bins a pass's geometry into a parameter buffer, which the 3D
//! job then reads. A buffer has a hardware ID (1..63) and two parts: its
//! blocks, in the jobs' VM, and the firmware's and GPU's bookkeeping
//! ([`G15PbState`]), which outlives the buffer because the firmware keeps
//! referring to it by ID.
//!
//! Spec: parameter-buffer.md.

use super::*;
use kernel::pr_err_once;
use kernel::workqueue::system_dfl;

/// The parameter buffer's blocks: 128 KiB each, 64 of them (8 MiB) to start
/// with, so that a first pass seldom fills the buffer and renders in parts.
/// macOS starts at a third of its maximum and never below 23 blocks
/// (`halGetDefaultParameterBufferSizeMin` = 0x2E0000). The buffer then grows
/// from the firmware's statistics (`g15_pb_grow`) and a waiting TA's
/// requests up to [`pb_cap`] blocks.
pub(super) const PB_BLOCKS: usize = 64;
pub(super) const PB_BLOCK_SIZE: usize = 0x20000;

/// The blocks a parameter buffer grows to, macOS's maximum
/// (`halGetDefaultParameterBufferSizeMax`): the larger of 192 MiB and 5 % of
/// the RAM, rounded up to 0x1020000 (129 blocks), so that a pass renders in
/// parts only where it would on macOS. Its block ring holds one more: it is
/// full when `(head + 1) % max == start`.
pub(super) fn pb_cap() -> usize {
    let mut si = kernel::bindings::sysinfo::default();
    // SAFETY: `si_meminfo` only fills the struct it is given.
    unsafe { kernel::bindings::si_meminfo(&mut si) };
    let ram = si.totalram * si.mem_unit as usize;
    ((ram / 20).div_ceil(0x102_0000) * 129).max(1536)
}

/// 1: a buffer's host 3D count runs one past the 3D jobs submitted on it, so
/// the firmware's 3D post-process never finds them all done and skips its
/// cleanup (`AGFParameterBufferCleanup`, `armfw_g15c_273`
/// 0xfffffc000000f7b8, called at 0xfffffc0000023428 when `**(info+0x60) ==
/// info+0x00`). The cleanup selects, saves and deselects the buffer on the
/// GPU once per entry of the TA and 3D slot maps, 128 times, each with two
/// polls, before the post-process that sends the command buffer's
/// completion: a 176 us gap at every command buffer's end in a firmware
/// trace. What it does once is not needed at an idle buffer's end: the
/// firmware saves every buffer's descriptor (`0x1C870` = 3) and resets the
/// slot maps before the GPU powers down (`sub_F2C8`, from the idle loop
/// `sub_38AB0`); the registry keeps the info, which the driver keeps for the
/// ID's lifetime ([`G15PbState`]); the info's clean and invalidate is done
/// before the ID's next buffer (`g15_pb_new`); and after a firmware stop the
/// walk (`sub_3C8F4`) gates the buffer, whose next TA rebuilds it once its
/// 3D completions equal its TA's. The kext keeps the count exact and sets
/// `info+0x08` to -1 once the buffer's last bound TA has completed
/// (`AGXTACommandDescriptor::complete`), which skips the flushes only where
/// the firmware reads it before the last 3D's post-process (not verified).
///
/// What the cleanup does that an ID's next buffer needs is its
/// select-save-deselect of the ID on the GPU (`0x1C860`, `0x1C870`): the
/// GPU keeps the ID's parameter-manager state, the descriptor's free-page
/// ring and the free pages it took from the page list, until it is saved
/// (inferred: with the count ahead and the GPU never idle, a new buffer's
/// first TA wrote Unmapped at a page of the ID's last buffer's blocks, in
/// another VM, or its 3D hung; 10 stops in four dEQP-VK tenths at eight
/// jobs, none without). The first TA job on such an ID's next buffer
/// carries a PMRebuild record with a head of 0 ([`G15Pm::Full`]), so the
/// firmware runs its full rebuild there (`sub_2FC14`, from the TA can-kick
/// `sub_21C30`): the same select-save-deselect once, then the page list and
/// the descriptor written again from the info, as after a firmware stop.
/// With it, the same dEQP-VK runs at eight jobs stopped the GPU no time in
/// four, and 17 times without it (#841).
///
/// Read at each render pass (debugfs `asahi/g15_pb_ahead`): 1 ahead (the
/// default), 0 the count exact.
pub(crate) static G15_PB_AHEAD: AtomicU32 = AtomicU32::new(1);
/// The counts raised past their jobs so far (read with the switch: the proof
/// that a run's buffers were ahead).
pub(crate) static G15_PB_AHEAD_SET: AtomicU32 = AtomicU32::new(0);
/// The full rebuilds asked for so far ([`G15Pm::Full`]): a reused ID's first
/// TA job after a buffer whose end skipped the cleanup.
pub(crate) static G15_PB_FULL: AtomicU32 = AtomicU32::new(0);

/// How often a queue's parameter buffer may grow, as the kext's
/// `checkUsage` reads the statistics at most every 4 ms.
pub(super) const PB_CHECK_MS: i64 = 4;

/// The blocks a TA out of pages gets: half the buffer, at least the 10
/// blocks the kext's `growImmediately` adds and at most 16 MiB, which the
/// poller allocates while the TA waits.
pub(super) const PB_GROW_MIN: usize = 10;
pub(super) const PB_GROW_MAX: usize = 128;

/// A parameter buffer and the allocator it grows from, by ID, while its
/// queue lives.
pub(crate) type G15PbGrow = (Arc<G15Pb>, Arc<Mutex<alloc::DefaultAllocator>>);

/// A new parameter buffer's blocks, from `ualloc` (the jobs' VM, in
/// [64 GiB, 576 GiB)). A client puts its VM's kernel range where it likes:
/// the passes of one that no block list can hold fail here, before they take
/// what others may use.
pub(super) fn pb_first_blocks(
    ualloc: &Mutex<alloc::DefaultAllocator>,
) -> Result<fw::types::GpuArray<u8>> {
    let len = PB_BLOCKS * PB_BLOCK_SIZE;
    let blocks: fw::types::GpuArray<u8> =
        fw::types::GpuArray::empty(alloc::alloc_ahead(ualloc, len, Some(b"PBBK"))?, len)?;
    if !pb_blocks_fit(blocks.gpu_va().get(), PB_BLOCKS) {
        pr_err_once!("G15: a VM's kernel range outside [64 GiB, 576 GiB): its passes fail\n");
        return Err(EINVAL);
    }
    Ok(blocks)
}

/// The blocks for the parameter buffer of a pass the poller runs, which does
/// not wait for a client's memory: a work of their own makes them
/// (`G15RdQueue::blocks_ready`).
pub(super) enum G15PbBlocks {
    None,
    /// Asked for at that time, in jiffies.
    Asked(u64),
    Made(Result<fw::types::GpuArray<u8>>),
}

/// How long a queue in line for a render pair waits for its blocks before it
/// passes its turn: a client whose memory does not come holds up no other.
pub(super) const PB_BLOCKS_MS: u32 = 10;

/// A TA's request for more pages (event 6), which the grow ack (device
/// control 8) answers with the same fields.
#[derive(Clone, Copy)]
pub(crate) struct G15GrowReq {
    pub(crate) pbid: u32,
    /// The context the firmware's append maps the lists in.
    pub(crate) ctx: u32,
    pub(crate) counter: u32,
    /// The TA's hardware slot.
    pub(crate) slot: u32,
    /// The event page's stop count at the request: the firmware drops an
    /// ack with another.
    pub(crate) stops: u64,
}

/// The scene records, one for each pass that may be in flight
/// (`G15_STAMP_JOBS_MAX`): a pass takes the next and the host lets go of it at
/// its stamp. The kext has as many as its work queue holds commands, 80, from
/// one field (chip `+0x6D8`: `AGXParameterManagement::init` 0xfffffe0008be10e8,
/// `processRenderSetup` 0xfffffe0008b817ac). The firmware is told no count: a
/// job names its scene, the trailer behind them and the scene's metrics word
/// by address.
pub(super) const PB_SCENES: usize = 128;
const _: () = assert!(PB_SCENES > G15_STAMP_JOBS_MAX as usize);
/// The per-slot array's slots (36, with a 0x100-byte stride: enough for any
/// cluster configuration).
pub(super) const PB_SLOTS: usize = 36;
pub(super) const PB_SLOT_STRIDE: usize = 0x100;

/// A parameter buffer. The blocks are in the jobs' VM, in
/// [64 GiB, 576 GiB), since a block-list entry holds bits 39:15 of the
/// 40-bit form of the VA.
pub(crate) struct G15Pb {
    /// The hardware buffer ID (PBID), and the allocator it returns to.
    pub(crate) id: u32,
    pub(super) ids: Option<Arc<Mutex<u64>>>,
    pub(super) st: Arc<G15PbState>,
    /// The first [`PB_BLOCKS`] blocks, in the VM's low half.
    pub(crate) blocks: fw::types::GpuArray<u8>,
    /// The blocks the buffer grew by, kept as long as it: a buffer never
    /// shrinks on G15 (`checkForShrink` only checks for idle).
    pub(super) more: Arc<Mutex<KVec<fw::types::GpuOnlyArray<u8>>>>,
    /// The ID's last buffer ended without the firmware's cleanup
    /// ([`G15_PB_AHEAD`]): the first TA job carries [`G15Pm::Full`] until
    /// one is submitted.
    pub(super) full: AtomicBool,
}

/// The parameter-manager record a TA job carries ahead of its job state.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum G15Pm {
    None,
    /// PMRebuild (type 6): the first TA job on a buffer, and the first after
    /// a host stop. Its head is the published count, which the firmware's
    /// append (`sub_3028C`) finds already appended and returns at once.
    Rebuild,
    /// PMRebuild with a head of 0: the firmware's full rebuild (`sub_2FC14`)
    /// instead, which selects, saves and deselects the ID on the GPU before
    /// it writes the page list and the descriptor from the info: the first
    /// TA job on a buffer whose ID's last buffer skipped the cleanup.
    Full,
    /// PMGrow (type 5): the first after the buffer grew.
    Grow,
}

impl core::ops::Deref for G15Pb {
    type Target = G15PbState;
    fn deref(&self) -> &G15PbState {
        &self.st
    }
}

/// The firmware's and the GPU's part of the parameter buffer with a given
/// ID, kept for the device's lifetime and cleared when the ID is used
/// again: the firmware's buffer registry keeps the info's address after the
/// last pass, and its post-recovery walk reads the info and the counter of
/// every registered buffer.
pub(crate) struct G15PbState {
    /// The buffer info, which the TA and 3D job states point to: 0x80 bytes
    /// on 14.8.3's firmware, 0x90 on 27.2's (`shift`).
    pub(crate) info: fw::types::GpuArray<u8>,
    /// How far the info's fields from `+0x24` sit past 14.8.3's: 0, or 8 on
    /// 27.2's firmware, which puts the page list's GPU address at `+0x24`
    /// and keeps its firmware address at `+0x1C` (the kext's
    /// `resetHWParamBufferState`, rda `AGXG15C_273` 0xfffffe0008be008c, and
    /// the firmware's `AGFA_PBAppend`, `armfw_g15c_273` 0xfffffc000003028c).
    pub(crate) shift: usize,
    /// The 0x80-byte block control, with the statistics at +0x40, mapped
    /// firmware non-cacheable as macOS maps it: the firmware's append reads
    /// the published count with no cache maintenance, so through a cached
    /// mapping it could take the count of the buffer that last had this ID
    /// and append blocks whose entries are zero.
    pub(crate) block_ctl: fw::types::GpuArray<u8>,
    /// The count of 3D jobs submitted on the buffer, in the firmware-uncached
    /// stamp heap as macOS maps it: through a cached mapping the firmware
    /// could read an old count and unregister the buffer under a running 3D
    /// job.
    pub(crate) counter: fw::types::GpuArray<u8>,
    /// The block list: 8 bytes per block.
    pub(crate) block_list: fw::types::GpuArray<u8>,
    /// The page list: 4 bytes per 32 KiB page, 4 pages per block.
    pub(crate) page_list: fw::types::GpuArray<u8>,
    /// The scene records (`PB_SCENES`) of 0x80 bytes, then a 0x40-byte trailer.
    pub(crate) scenes: fw::types::GpuArray<u8>,
    /// The page-metrics words, one u32 per scene, which the TA writes and
    /// the firmware reads and zeroes at the TA's end with no cache
    /// maintenance: mapped firmware non-cacheable, as macOS maps its
    /// `PMPageMetricsBuffer` (range 7).
    pub(crate) metrics: fw::types::GpuArray<u8>,
    /// The per-slot array the scenes point into.
    pub(crate) slots: fw::types::GpuArray<u8>,
    /// The blocks the host has published: block control `[0]` and `[1]`.
    pub(crate) published: AtomicU32,
    /// The host's 3D count holds one more than its jobs ([`G15_PB_AHEAD`]).
    pub(super) ahead: AtomicBool,
}

impl Drop for G15Pb {
    fn drop(&mut self) {
        // A pass renders in parts when its TA runs out of pages at the cap or
        // cannot wait for more: rare, and where the fork's partial renders
        // can lose pixels, so it is logged once per buffer.
        let (asked, done) = self.st.partials();
        if asked != 0 {
            pr_info!(
                "G15: parameter buffer {} rendered in parts {asked} times ({done} done) at {} blocks\n",
                self.id,
                self.st.published.load(Ordering::Relaxed)
            );
        }
        // With no pass rung on it the ID still wants the full rebuild that the
        // buffer before it left owed: the next one with the ID finds it, as
        // this one did (`g15_pb_new`).
        if self.full.load(Ordering::Relaxed) {
            self.st.ahead.store(true, Ordering::Relaxed);
        }
        if let Some(ids) = self.ids.take() {
            *ids.lock() &= !(1u64 << self.id);
        }
    }
}

impl G15PbState {
    /// The info's offset of 14.8.3's field `off`.
    pub(super) fn io(&self, off: usize) -> usize {
        if off >= 0x24 {
            off + self.shift
        } else {
            off
        }
    }

    /// The info's size.
    pub(super) fn info_len(&self) -> usize {
        0x80 + 2 * self.shift
    }

    /// The partial renders the firmware requested and finished on this
    /// buffer (`info+0x64`, `+0x68`).
    pub(super) fn partials(&self) -> (u32, u32) {
        crate::mem::dc_civac(self.info.raw_ptr().cast_const(), self.info_len());
        // SAFETY: in-bounds u32 reads of the state's own info.
        unsafe {
            let i = self.info.raw_ptr();
            (
                (i.add(self.io(0x64)) as *const u32).read_volatile(),
                (i.add(self.io(0x68)) as *const u32).read_volatile(),
            )
        }
    }

    /// The firmware's statistics at block control `+0x40` for a recovery's
    /// log: the most pages a pass used, the most in use at once, the
    /// out-of-pages TAs resumed after a partial render and without one
    /// (spec: pb-growth.md), and the reset word `[8]`.
    pub(super) fn stats(&self) -> [u32; 5] {
        let s = self.block_ctl.raw_ptr().wrapping_add(0x40);
        crate::mem::dc_civac(s.cast_const(), 0x40);
        // SAFETY: in-bounds u32 reads of the buffer's own 0x80-byte block
        // control.
        unsafe {
            let p = s.cast::<u32>().cast_const();
            [0, 1, 2, 3, 8].map(|k| p.add(k).read_volatile())
        }
    }

    /// Zeroes every buffer, for a new parameter buffer with this ID, but for
    /// the counter's address in the info, the ID's for good: after a buffer
    /// that skipped the cleanup ([`G15_PB_AHEAD`]) the firmware's registry
    /// still has the info, and the walk after a GPU fault (`sub_3C8F4`)
    /// follows it.
    pub(crate) fn clear(&self) {
        let (info, at) = (self.info.raw_ptr().cast::<u8>(), self.io(0x58));
        // SAFETY: the bytes before and after an in-bounds u64 of the info,
        // which this state owns.
        unsafe {
            core::ptr::write_bytes(info, 0, at);
            core::ptr::write_bytes(info.add(at + 8), 0, self.info.len() - at - 8);
        }
        for a in [
            &self.block_ctl,
            &self.counter,
            &self.block_list,
            &self.page_list,
            &self.scenes,
            &self.metrics,
            &self.slots,
        ] {
            // SAFETY: the whole of a buffer this state owns.
            unsafe { core::ptr::write_bytes(a.raw_ptr(), 0, a.len()) };
        }
        self.ahead.store(false, Ordering::Relaxed);
    }

    /// The lists' state for a recovery's log: the info's page count, start
    /// and appended head (`+0x28`, `+0x34`, `+0x30`), the published head
    /// (block control `[1]`), and the zero entries in the page list's free
    /// span and among the published block-list entries. `ring` is the
    /// descriptor's free-page ring, words 2 and 3: the GPU takes pages at
    /// `A` and gives them back at `B`, `C` (word 3 bit 31) set when it has
    /// taken them all, so the free span is `[A, B)` round the list's end and
    /// only it must hold no zero entry; the taken span keeps whatever it held
    /// (`sub_31F3C` appends at `B`, over taken entries, and leaves the list's
    /// new tail unwritten).
    pub(super) fn lists(&self, ring: [u32; 2]) -> [u32; 6] {
        crate::mem::dc_civac(self.info.raw_ptr().cast_const(), self.info_len());
        crate::mem::dc_civac(self.block_ctl.raw_ptr().cast_const(), 0x10);
        // SAFETY: in-bounds u32 reads of the state's own info and block control.
        let (pages, start, head, publ) = unsafe {
            let i = self.info.raw_ptr();
            let c = self.block_ctl.raw_ptr() as *const u32;
            (
                (i.add(self.io(0x28)) as *const u32).read_volatile(),
                (i.add(self.io(0x34)) as *const u32).read_volatile(),
                (i.add(self.io(0x30)) as *const u32).read_volatile(),
                c.add(1).read_volatile(),
            )
        };
        let np = (pages as usize).min(self.page_list.len() / 4);
        let nb = (publ as usize).min(self.block_list.len() / 8);
        crate::mem::dc_civac(self.page_list.raw_ptr().cast_const(), np * 4);
        crate::mem::dc_civac(self.block_list.raw_ptr().cast_const(), nb * 8);
        // SAFETY: the reads stay within the first np u32 and nb u64 of the lists.
        let (zp, zb) = unsafe {
            let pl = self.page_list.raw_ptr() as *const u32;
            let bl = self.block_list.raw_ptr() as *const u64;
            let (a, b, c) = (ring[0] & 0x3F_FFFF, ring[1] & 0x3F_FFFF, ring[1] >> 31 != 0);
            let free = |k: usize| {
                let k = k as u32;
                !c && if a < b {
                    (a..b).contains(&k)
                } else {
                    k >= a || k < b
                }
            };
            (
                (0..np)
                    .filter(|&k| free(k) && pl.add(k).read_volatile() == 0)
                    .count() as u32,
                (0..nb).filter(|&k| bl.add(k).read_volatile() == 0).count() as u32,
            )
        };
        [pages, start, head, publ, zp, zb]
    }

    /// Counts one 3D job submitted on the buffer, before its ring entry is
    /// published (`incrementPMSubmittedOperations`). The firmware
    /// unregisters the buffer when its 3D completions reach the count, and
    /// its post-recovery walk rebuilds a buffer whose counts differ at the
    /// next TA job. Under [`G15_PB_AHEAD`] the count stays one past the
    /// jobs, taken back at the first job after the switch goes off.
    pub(super) fn count_3d(&self) {
        let on = G15_PB_AHEAD.load(Ordering::Relaxed) != 0;
        let n = match (on, self.ahead.swap(on, Ordering::Relaxed)) {
            (true, false) => {
                G15_PB_AHEAD_SET.fetch_add(1, Ordering::Relaxed);
                2
            }
            (false, true) => 0,
            _ => 1,
        };
        let c = self.counter.raw_ptr().cast::<u32>();
        // SAFETY: the buffer's own u32 counter, which only the host writes,
        // from the submitting queue.
        unsafe { c.write_volatile(c.read_volatile().wrapping_add(n)) };
        // Read after the pass's publish, whose `sync()` completes this.
        crate::mem::dc_civac_nb(c as *const u8, 4);
    }

    /// The host's 3D count less the extra one of [`G15_PB_AHEAD`]: the jobs
    /// submitted.
    pub(super) fn submitted_3d(&self, count: u32) -> u32 {
        count.wrapping_sub(u32::from(self.ahead.load(Ordering::Relaxed)))
    }

    /// Starts the buffer again after a host stop, as the kext's
    /// `resetParameterState` does (`resetHWParamBufferState`, then
    /// `buildPageList`): the 3D and TA completions, the TAs in flight, the
    /// partial renders and the host's 3D count at 0; the page list written
    /// again from every published block, all its pages free, the appended
    /// head at the published count and the start at 0; the statistics
    /// zeroed with their reset pending; and the descriptor-table entry
    /// `desc` (the buffer's 16-byte entry of the descriptor table) loaded
    /// from that state, its free-page ring at 0. The gate (`+0x18`) stays as
    /// the firmware left it, as the kext leaves it.
    pub(super) fn reset_counts(&self, desc: W<'_>) {
        let n = (self.published.load(Ordering::Relaxed) as usize)
            .min(self.block_list.len() / 8)
            .min(self.page_list.len() / 16);
        let pages = 4 * n as u32;
        // SAFETY: in-bounds stores into the buffer's own info, block control,
        // counter and lists (n bounded by both lists above), and into `desc`
        // per the caller.
        unsafe {
            let bl = self.block_list.raw_ptr() as *const u32;
            let pg = W::of(&self.page_list);
            for i in 0..n {
                let e = bl.add(2 * i).read_volatile();
                for k in 0..4 {
                    pg.u32(i * 16 + k * 4, e + k as u32);
                }
            }
            let f = W::of(&self.info);
            for off in [0x00, 0x10, 0x14, 0x34, 0x50, 0x60, 0x64, 0x68, 0x6C] {
                f.u32(self.io(off), 0);
            }
            f.u32(self.io(0x28), pages);
            f.u32(self.io(0x30), n as u32);
            f.u32(self.io(0x48), pages.wrapping_sub(1));
            let bc = W::of(&self.block_ctl);
            bc.u32(0x00, n as u32);
            bc.u32(0x04, n as u32);
            bc.u32(0x08, 0);
            core::ptr::write_bytes(self.block_ctl.raw_ptr().add(0x40), 0, 0x40);
            bc.u32(0x60, 1);
            self.counter.raw_ptr().cast::<u32>().write_volatile(0);
            self.ahead.store(false, Ordering::Relaxed);
            let w = pb_desc_words(va(&self.page_list), pages);
            let d = desc;
            d.u32(0, w[0]);
            d.u32(4, w[1]);
            d.u32(8, 0);
            d.u32(12, 0);
        }
        for a in [&self.info, &self.block_ctl, &self.counter] {
            crate::mem::dc_civac(a.raw_ptr().cast_const(), a.len());
        }
        crate::mem::dc_civac(self.page_list.raw_ptr().cast_const(), n * 16);
        desc.clean(0, 16);
    }
}

impl G15Pb {
    /// The GPU VA of scene record `i`.
    pub(super) fn scene(&self, i: usize) -> u64 {
        va(&self.scenes) + (i % PB_SCENES * 0x80) as u64
    }

    /// The GPU VA of the scene trailer.
    pub(super) fn trailer(&self) -> u64 {
        va(&self.scenes) + (PB_SCENES * 0x80) as u64
    }
}

/// Whether `n` blocks at `base` can go into a block list. The pages are
/// 32 KiB and a block-list entry is the 40-bit form of the VA >> 15, so only
/// user VAs in [64 GiB, 576 GiB) can hold them.
fn pb_blocks_fit(base: u64, n: usize) -> bool {
    base & 0x7FFF == 0
        && base >= 0x10_0000_0000
        && base + (n * PB_BLOCK_SIZE) as u64 <= 0x90_0000_0000
}

/// A descriptor-table entry's first two words (`halLoadPBDesc`): the page
/// list's VA bits 38:7 and 42, and the page count.
fn pb_desc_words(pl: u64, pages: u32) -> [u32; 2] {
    let hi = ((pl.wrapping_add(if pl & 1 << 42 != 0 { 0 } else { 0x70_0000_0000 })
        & 0x70_0000_0000)
        | (pl >> 3 & 0x80_0000_0000))
        >> 36;
    [
        (pl >> 4) as u32 & 0xFFFF_FFF8,
        (hi as u32) << 28 | (pages & 0x3F_FFFF),
    ]
}

#[versions(AGX)]
impl GpuManager::ver {
    /// The descriptor-table entry of parameter buffer `id`, for diagnostics:
    /// the page list's VA and page count, then the free-page ring's state,
    /// as the firmware last loaded it.
    pub(super) fn g15_pb_desc(&self, id: u32) -> [u32; 4] {
        let p = self
            .initdata
            .pb_desc_table
            .raw_ptr()
            .wrapping_add(16 * id as usize);
        crate::mem::dc_civac(p.cast_const(), 16);
        // SAFETY: an in-bounds entry of the 64-entry table.
        unsafe {
            let w = p as *const u32;
            [
                w.read_volatile(),
                w.add(1).read_volatile(),
                w.add(2).read_volatile(),
                w.add(3).read_volatile(),
            ]
        }
    }

    /// Creates a parameter buffer with hardware ID `id` on `blocks`
    /// ([`pb_first_blocks`]); `ids` takes the ID back when it goes. On an
    /// error the ID stays taken, and the caller gives it back. The device
    /// allocator is locked without the buffer states held.
    pub(super) fn g15_pb_new(
        &self,
        blocks: fw::types::GpuArray<u8>,
        id: u32,
        ids: Option<Arc<Mutex<u64>>>,
    ) -> Result<G15Pb> {
        let base = blocks.gpu_va().get();
        let more = Arc::pin_init(new_mutex!(KVec::new(), "g15_pb_more"), GFP_KERNEL)?;
        let max = self.g15.pb_cap + 1;
        // The info's fields from +0x24 sit 8 bytes on, past the page list's
        // GPU address (`G15PbState::shift`).
        let pb_shift = 8;
        let old = self
            .g15
            .pb_states
            .lock()
            .get(id as usize)
            .ok_or(EINVAL)?
            .clone();
        // The last buffer with this ID ended without the firmware's cleanup
        // ([`G15_PB_AHEAD`]).
        let skipped = old
            .as_ref()
            .is_some_and(|st| st.ahead.load(Ordering::Relaxed));
        if let Some(st) = &old {
            // The cleanup's clean and invalidate of the info (`sub_22DE4`),
            // which the writes below rely on: the firmware's cache may still
            // hold dirty lines of it, which the next TA kick's clean
            // (`sub_217E0`) would write back over them. With the firmware
            // stopped (EBUSY) the pass waits for its resources.
            if skipped {
                self.g15_fw_flush()?;
            }
            st.clear();
        }
        // The info, the scene records, the block control and the block list are
        // the firmware's alone, as on macOS (`0x20900000084`, `0x800000084`, no
        // GPU map): no register gets their address, and the firmware follows
        // what they hold. The control and the list sit with the counter, not in
        // `fw_nc`, which would make them of a finished job's records. The GPU
        // has the page list, the metrics and the slots. The ID is the caller's
        // alone, so no other state for it can appear meanwhile.
        let st = match old {
            Some(st) => st,
            None => {
                let st = {
                    let mut guard = self.alloc.lock();
                    let a = &mut *guard;
                    let g = &mut a.gpu;
                    let s = &mut a.shared;
                    Arc::new(
                        G15PbState {
                            info: s.array_empty_tagged::<u8>(0x80 + 2 * pb_shift, b"PBIN")?,
                            shift: pb_shift,
                            block_ctl: a.stamp.array_empty_tagged::<u8>(0x80, b"PBBC")?,
                            counter: a.stamp.array_empty_tagged::<u8>(0x40, b"PBCN")?,
                            // Firmware-uncached, unlike the kext's: the
                            // firmware's full rebuild (`sub_319A8`) cleans
                            // only the list's first `info+0x2C` bytes before
                            // reading it, so past 192 blocks it could read
                            // stale lines of its own cache.
                            block_list: a.stamp.array_empty_tagged::<u8>(max * 8, b"PBBL")?,
                            page_list: g.array_empty_tagged::<u8>(max * 16, b"PBPL")?,
                            scenes: s.array_empty_tagged::<u8>(PB_SCENES * 0x80 + 0x40, b"PBSC")?,
                            metrics: a
                                .gpu_fw_nc
                                .array_empty_tagged::<u8>(PB_SCENES * 4, b"PBMT")?,
                            slots: g
                                .array_empty_tagged::<u8>(PB_SLOTS * PB_SLOT_STRIDE, b"PBSL")?,
                            published: AtomicU32::new(0),
                            ahead: AtomicBool::new(false),
                        },
                        GFP_KERNEL,
                    )?
                };
                self.g15.pb_states.lock()[id as usize] = Some(st.clone());
                st
            }
        };
        let pb = G15Pb {
            id,
            ids,
            st,
            blocks,
            more,
            // And the cleanup's save of the ID on the GPU, which the
            // firmware's full rebuild does at the first TA job.
            full: AtomicBool::new(skipped),
        };
        let n = PB_BLOCKS as u32;
        pb.published.store(n, Ordering::Relaxed);
        let pl = va(&pb.page_list);
        // The block list (8 bytes per block: the u32 va40(VA) >> 15) and
        // the page list (four u32 per block, its four 32 KiB pages).
        let bl = W::of(&pb.block_list);
        let pg = W::of(&pb.page_list);
        for i in 0..PB_BLOCKS {
            let e = (va40(base + (i * PB_BLOCK_SIZE) as u64) >> 15) as u32 & 0x1FF_FFFF;
            bl.u32(i * 8, e);
            for k in 0..4 {
                pg.u32(i * 16 + k * 4, e + k as u32);
            }
        }
        // The block control: head = published = N, start 0, the
        // statistics at +0x40 zeroed.
        let bc = W::of(&pb.block_ctl);
        bc.u32(0x00, n);
        bc.u32(0x04, n);
        bc.u32(0x08, 0);
        // The buffer info (as resetHWParamBufferState and buildPageList).
        let f = W::of(&pb.info);
        let o = |off| pb.io(off);
        f.u32(0x08, id);
        // The page list's address as the firmware sees it, and on 27.2
        // also as the GPU does (`+0x24`): one address in this driver's
        // shared VM, as 14.8.3's firmware took `+0x1C` for both.
        f.u64(0x1C, pl);
        if pb.shift != 0 {
            f.u64(0x24, pl);
        }
        f.u32(o(0x24), (max * 16) as u32);
        f.u32(o(0x28), 4 * n); // page count
        f.u32(o(0x2C), max as u32);
        f.u32(o(0x30), n); // end
        f.u32(o(0x34), 0); // start
        f.u64(o(0x38), va(&pb.block_list));
        f.u64(o(0x40), va(&pb.block_ctl));
        f.u32(o(0x48), 4 * n - 1); // last page
        f.u32(o(0x4C), PB_BLOCK_SIZE as u32);
        f.u64(o(0x58), va(&pb.counter));
        // The max pages, which only set the descriptor's can-grow bit
        // (`+0x28 < +0x74`): at the first page count, the bit stays
        // clear as the buffer grows. A TA asks for pages (event 6) by
        // its job's flag (`g15_ta_job_new`), not by this bit.
        f.u32(o(0x70), 4 * n);
        f.u32(o(0x74), 4 * n);
        // The scene records: +0x00 and +0x08 the scene's page-metrics
        // word, +0x28 its per-slot array element, +0x40 the statistics.
        let sc = W::of(&pb.scenes);
        for i in 0..PB_SCENES {
            let m = va(&pb.metrics) + 4 * i as u64;
            sc.u64(i * 0x80, m);
            sc.u64(i * 0x80 + 0x08, m);
            sc.u64(
                i * 0x80 + 0x28,
                va(&pb.slots) + ((i % PB_SLOTS) * PB_SLOT_STRIDE) as u64,
            );
            sc.u64(i * 0x80 + 0x40, va(&pb.block_ctl) + 0x40);
        }
        // The descriptor-table entry, its free-page ring at 0.
        let w = pb_desc_words(pl, 4 * n);
        let d = W::of(&self.initdata.pb_desc_table).at(16 * id as usize);
        d.u32(0, w[0]);
        d.u32(4, w[1]);
        d.u32(8, 0);
        d.u32(12, 0);
        // The table is firmware-uncached, four entries to a line: the
        // entry goes back at once, before a neighbour's firmware write.
        d.clean(0, 16);
        // Cleaned as `reset_counts` cleans: the firmware's TA kick re-reads
        // the info and the GPU reads the lists.
        for a in [
            &pb.info,
            &pb.block_ctl,
            &pb.counter,
            &pb.block_list,
            &pb.page_list,
            &pb.scenes,
            &pb.metrics,
            &pb.slots,
        ] {
            crate::mem::dc_civac(a.raw_ptr().cast_const(), a.len());
        }
        Ok(pb)
    }

    /// Grows queue `q`'s parameter buffer before a pass, as the kext's
    /// `checkUsage` does: at most every [`PB_CHECK_MS`] and once the firmware
    /// has taken the last check's reset, to three times the most pages a pass
    /// used or four pages past the most in use at once, whichever is more.
    /// The new blocks' entries go into the block list and the block control's
    /// head and published count move past them; the firmware appends their
    /// pages to the page list (`sub_31F3C`) when a TA job hands it a PMGrow
    /// record, which the next pass carries (`q.grown`), or a PMRebuild one.
    pub(super) fn g15_pb_grow(&self, q: &mut G15RdQueue) -> Result {
        let Some(ualloc) = q.ualloc.as_ref() else {
            return Ok(());
        };
        if q.checked
            .is_some_and(|t| t.elapsed() < Delta::from_millis(PB_CHECK_MS))
        {
            return Ok(());
        }
        let Some(pb) = q.res.as_ref().map(|r| &r.pb) else {
            return Ok(());
        };
        // The statistics at block control +0x40, which the firmware updates
        // at each 3D job's end (`sub_247EC`): [0] the most pages a pass used,
        // all its partial renders' together, [1] the most in the buffer in
        // use at once, [8] the reset, which the next end takes by zeroing
        // them. Racing that end loses at most one pass's numbers.
        let s = pb.block_ctl.raw_ptr().wrapping_add(0x40);
        crate::mem::dc_civac(s.cast_const(), 0x40);
        // SAFETY: in-bounds u32 accesses to the buffer's own 0x80-byte block
        // control.
        let (most, in_use) = unsafe {
            let p = s.cast::<u32>();
            if p.add(8).read_volatile() == 1 {
                return Ok(());
            }
            let r = (p.read_volatile(), p.add(1).read_volatile());
            p.add(8).write_volatile(1);
            r
        };
        crate::mem::dc_civac(s.cast_const(), 0x40);
        q.checked = Some(Instant::<Monotonic>::now());
        let want = (3 * most as usize).max(in_use as usize + 4).div_ceil(4);
        // A jump to a quarter of the cap or more, at least doubling the
        // buffer, or any growth that reaches the cap, logs the statistics
        // behind it: a pass's real need, or a word the firmware had not yet
        // written (a stop at the cap followed a buffer grown there,
        // 2026-11-08/09).
        let n = pb.published.load(Ordering::Relaxed) as usize;
        let cap = self.g15.pb_cap;
        if (want > 2 * n && 4 * want >= cap) || (want >= cap && n < cap) {
            dev_info!(
                self.dev.as_ref(),
                "G15: parameter buffer {} asks {want} blocks of {n}: most pages a pass {most}, in use {in_use}\n",
                pb.id
            );
        }
        if self.g15_pb_add(pb, ualloc, |_| want)? {
            q.grown = true;
        }
        Ok(())
    }

    /// Grows `pb` from `ualloc` to `want(n)` blocks (at most the cap,
    /// [`pb_cap`]), `n` being the blocks it has: writes the new
    /// blocks' block-list entries and moves the block control's head and
    /// published count past them. Returns whether it grew. The firmware
    /// appends the blocks' pages at the next TA job's PMGrow or PMRebuild
    /// record, or at a grow ack. The buffer's `more` lock orders the growers, and is taken once
    /// the memory is there: a TA may wait for the other one.
    fn g15_pb_add(
        &self,
        pb: &G15Pb,
        ualloc: &Mutex<alloc::DefaultAllocator>,
        want: impl Fn(usize) -> usize,
    ) -> Result<bool> {
        let (n, want, chunk, mut more) = loop {
            let n = pb.published.load(Ordering::Relaxed) as usize;
            let want = want(n).min(self.g15.pb_cap);
            if want <= n {
                return Ok(false);
            }
            let len = (want - n) * PB_BLOCK_SIZE;
            let chunk = alloc::alloc_ahead(ualloc, len, None)?;
            let chunk = fw::types::GpuOnlyArray::new(chunk, len)?;
            let more = pb.more.lock();
            if pb.published.load(Ordering::Relaxed) as usize == n {
                break (n, want, chunk, more);
            }
            // It grew meanwhile: what it still needs is another number.
        };
        let add = want - n;
        let base = chunk.gpu_va().get();
        if !pb_blocks_fit(base, add) {
            return Err(EINVAL);
        }
        // Kept before the firmware can see them.
        more.push(chunk, GFP_KERNEL)?;
        // The entries reach memory before the published count: a TA out of
        // pages makes the firmware append the published blocks at any time
        // (`AGFA_IRQStageMachine`), as `growImmediately` publishes each
        // block after a barrier.
        let bl = W::of(&pb.block_list);
        for i in 0..add {
            let e = (va40(base + (i * PB_BLOCK_SIZE) as u64) >> 15) as u32 & 0x1FF_FFFF;
            bl.u32((n + i) * 8, e);
        }
        crate::mem::dc_civac(
            pb.block_list.raw_ptr().wrapping_add(n * 8).cast_const(),
            add * 8,
        );
        let bc = W::of(&pb.block_ctl);
        bc.u32(0x00, want as u32);
        bc.u32(0x04, want as u32);
        crate::mem::dc_civac(pb.block_ctl.raw_ptr().cast_const(), 0x40);
        pb.published.store(want as u32, Ordering::Relaxed);
        // The cap holds for the buffer's life: once per buffer, so that a
        // stop at the cap can be traced to what grew it (the submitter's
        // pid, or the poller's for a TA's request).
        if want == self.g15.pb_cap {
            dev_info!(
                self.dev.as_ref(),
                "G15: parameter buffer {} at its cap, {want} blocks (from {n}), pid {}\n",
                pb.id,
                kernel::current!().group_leader().pid()
            );
        }
        mod_dev_dbg!(
            self.dev,
            "G15: parameter buffer {} grows from {n} to {want} blocks\n",
            pb.id
        );
        Ok(true)
    }

    /// Lets queue `q`'s parameter buffer grow while a TA waits for pages,
    /// from `q.ualloc`; without one, a TA out of pages renders in parts.
    pub(super) fn g15_pb_register(&self, q: &G15RdQueue) {
        let Some(r) = q.res.as_ref() else {
            return;
        };
        let new = q.ualloc.clone().map(|a| (r.pb.clone(), a));
        let old = core::mem::replace(&mut self.g15.pb_grow.lock()[r.pb.id as usize], new);
        drop(old);
    }

    /// Ends queue `q`'s growth: its buffer goes with its last pass.
    pub(super) fn g15_pb_unregister(&self, q: &G15RdQueue) {
        let Some(r) = q.res.as_ref() else {
            return;
        };
        let old = self.g15.pb_grow.lock()[r.pb.id as usize].take();
        drop(old);
    }

    /// Answers the TAs waiting for pages (event 6), as the kext's
    /// `allocateMemoryEvent` does: grows each buffer by half, within
    /// [`PB_GROW_MIN`] and [`PB_GROW_MAX`] blocks, and sends the ack
    /// (`g15_pb_grow_ack`).
    ///
    /// The poller runs this for every client, and a buffer's blocks come from
    /// its client's VM, whose lock a bind may hold while its cgroup makes it
    /// wait: each growth is a work of its own. A buffer has one TA in flight
    /// at most, so one request, and the firmware takes each ack by itself
    /// (`sub_FFFFFC00000035E4`, case 8): they may go in any order.
    pub(super) fn g15_pb_grow_pending(&self) {
        let reqs = {
            let mut reqs = self.g15.pb_grow_reqs.lock();
            self.g15.answering.fetch_add(reqs.len(), Ordering::Relaxed);
            core::mem::take(&mut *reqs)
        };
        for r in reqs {
            let reg = {
                let grow = self.g15.pb_grow.lock();
                grow.get(r.pbid as usize).cloned().flatten()
            };
            let Some((pb, ualloc)) = reg else {
                self.g15_pb_grow_ack(&r, false);
                continue;
            };
            let dev = self.dev.clone();
            let grow = move || {
                // With the device gone no one waits for the answer.
                let gpu = dev
                    .registration_guard()
                    .map(|g| g.registration_data_with(|d| d.gpu.clone()));
                let Some(Ok(gpu)) = gpu.map(|g| g.arc_as_any().downcast::<GpuManager::ver>())
                else {
                    return;
                };
                let grew = gpu
                    .g15_pb_add(&pb, &ualloc, |n| {
                        n + (n / 2).clamp(PB_GROW_MIN, PB_GROW_MAX)
                    })
                    .unwrap_or_else(|e| {
                        dev_warn!(
                            gpu.dev.as_ref(),
                            "G15: parameter buffer {} cannot grow: {e:?}\n",
                            r.pbid
                        );
                        false
                    });
                gpu.g15_pb_grow_ack(&r, grew);
            };
            if system_dfl().try_spawn(GFP_KERNEL, grow).is_err() {
                self.g15_pb_grow_ack(&r, false);
            }
        }
    }

    /// Sends the grow ack to request `r` (device control 8: `{8, result, PBID,
    /// context, counter, TA slot, stop count}`). With a result of 1 the
    /// firmware appends the published blocks and resumes the TA; with 0 the TA
    /// renders in parts. A stop meanwhile ended the wait, and the firmware
    /// drops an ack from before it: none is sent to a stopped one, which takes
    /// no doorbell.
    fn g15_pb_grow_ack(&self, r: &G15GrowReq, grew: bool) {
        let mut ack = [0u32; CTL::ver.words];
        ack[0] = CTL::ver.pb_grow_ack;
        ack[1] = u32::from(grew);
        ack[2] = r.pbid;
        ack[3] = r.ctx;
        ack[4] = r.counter;
        ack[5] = r.slot;
        ack[6] = r.stops as u32;
        ack[7] = (r.stops >> 32) as u32;
        if !self.is_crashed() && !self.g15_fw_stopped() {
            if let Err(e) = self.g15_ctl_answer(&ack) {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: parameter buffer {}: grow ack not sent ({e:?})\n",
                    r.pbid
                );
            }
        }
        self.g15.answering.fetch_sub(1, Ordering::Release);
    }
}
