// SPDX-License-Identifier: GPL-2.0-only

//! G15 render-target memory: the per-pass tilemaps and metadata, and the
//! buffers only TA jobs use, which a queue's passes share.
//!
//! Spec: parameter-buffer.md.

use super::*;
use crate::client::{Client, Held, Pool};
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicUsize};
use kernel::{new_mutex, sync::SetOnce};

/// The GPU's clusters and the tiling segments
/// (`halGetGtpScalingSegmentIdRangeMaxSegments` for this chip).
pub(super) const RT_CLUSTERS: u32 = 4;
pub(super) const RT_SEGMENTS: usize = 64;

/// The layer and heap metadata sizes. macOS sizes the layer metadata 0x100
/// with two layers or more and 0 with one (`halComputeGeometry`); the fork
/// gives it 0x100 always.
const RT_LAYERMETA: usize = 0x100;
const RT_HEAPMETA: usize = 0x200;

/// Instances in a chunk of a queue's ring of target memory (macOS's resource
/// A is a ring of at least 16 instances, `AGXRenderTargetMemoryG15`).
const RT_RING: usize = 16;

/// The most chunks a ring has. A ring grows to the passes its queue has ahead
/// of the GPU, some two frames' of a game.
const RT_CHUNKS: usize = 16;

/// The alignment of the target memory and the TA-only buffers: 16 KiB, the
/// GPU's page. With the ring 0x80 past a 16 KiB boundary, the 3D job of a
/// two-layer pass read its tile stream out of step and faulted (IPF) or hung
/// in every round of the `use_after_copy` reproducer, and never with the
/// ring aligned (280 rings each). macOS's instances are 0x100-aligned in a
/// 16 KiB-aligned resource (`updateRenderTarget`), and Asahi's G13 and G14
/// path allocates these buffers 32 KiB-aligned (`buffer::PAGE_SIZE`).
const RT_ALIGN: usize = crate::mmu::UAT_PGSZ;

/// The mesh payload buffer's slice a cluster, in KiB: macOS's on this chip
/// (the channel's `+0x1D8`, from the ID registers).
pub(super) const MESHPAY_SLICE_KIB: usize = 512;

/// Memory of `len` bytes from the render scratch heap, [`RT_ALIGN`]-aligned.
fn rt_alloc(
    g: &mut crate::alloc::DefaultAllocator,
    len: usize,
    tag: &[u8; 4],
) -> Result<crate::alloc::GenericAlloc<u8, crate::alloc::DefaultAllocation>> {
    g.alloc_generic::<u8>(len, RT_ALIGN, Some(u32::from_le_bytes(*tag)))
}

/// `a` as an array of `len` bytes, zeroed. It needs no lock, and with the
/// allocators' held every other queue's submission would wait for it.
fn rt_zeroed(
    a: crate::alloc::GenericAlloc<u8, crate::alloc::DefaultAllocation>,
    len: usize,
) -> Result<fw::types::GpuArray<u8>> {
    let a = fw::types::GpuArray::empty(a, len)?;
    // The zeroing cleaned out of this CPU's caches: the GPU writes these
    // buffers and reads them back, a ring's instances pass after pass, and a
    // line left here could later be written back over what it wrote, or
    // answer its fill with zeros (the heaps' firmware view is not coherent
    // with the CPU's both ways: `g15_fw_nc`). With none, the CPU never holds
    // a line of them.
    crate::mem::dc_civac(a.raw_ptr().cast_const(), len);
    Ok(a)
}

/// A ring instance's size for tilemaps of `tilemap_size` bytes.
fn rt_stride(tilemap_size: usize) -> usize {
    (tilemap_size.next_multiple_of(0x1000) + RT_LAYERMETA + RT_HEAPMETA).next_multiple_of(0x1000)
}

/// The sizes of the arrays of a queue's set that grow with its target: the
/// ring's first chunk, the tail-pointer cache, the cluster tilemaps.
fn rt_set_lens(tilemap_size: usize, tpc_size: usize) -> [usize; 3] {
    [
        RtChunk::len(rt_stride(tilemap_size)),
        tpc_size,
        tilemap_size * RT_SEGMENTS,
    ]
}

/// The most the arrays of a set that do not grow with the target take: 0.4 MiB.
const RT_SMALL: usize = 512 * 1024;

/// The bytes of a queue's set: what it counts for in its client's share.
fn rt_set_size(tilemap_size: usize, tpc_size: usize) -> usize {
    rt_set_lens(tilemap_size, tpc_size).iter().sum::<usize>() + RT_SMALL
}

/// Whether a queue's set for `geo` can be had by a client with nothing else,
/// and no other beside it: 9 layers of 16384x16384 with 16x16 pixel utiles, 37
/// with 32x32. One over the client's share as it is now is `ENOMEM`.
pub(super) fn rt_fits(geo: &G15RdGeom) -> bool {
    rt_set_size(geo.tilemap_size(), geo.tpc_size()) <= Pool::Targets.most()
}

/// An array of `len` bytes from the render scratch heap, zeroed: a small one,
/// as the allocators' lock is held.
fn rt_array(
    g: &mut crate::alloc::DefaultAllocator,
    len: usize,
    tag: &[u8; 4],
) -> Result<fw::types::GpuArray<u8>> {
    rt_zeroed(rt_alloc(g, len, tag)?, len)
}

/// A render pass's target memory: its tilemap, layer metadata and heap
/// metadata in one instance of the queue's ring (macOS's resource A), and
/// the queue's TA-only buffers ([`G15RtShared`], through `Deref`).
///
/// An instance is followed by the next one, or by an instance's size of
/// slack at its chunk's end, 16 KiB at least: the 3D job reads past these
/// buffers (dIPP faults 0x1C0 and 0x1480 bytes into the guard page after
/// one), and on macOS such a read lands in the ring. The firmware or the GPU
/// writes to an instance after its pass retired, so one is reused only after
/// the ring has gone round: a heap that gave it to the next pass at once
/// corrupted that pass's tilemap (dIPP faults, hangs in the VK CTS).
pub(crate) struct G15Rt {
    mem: RtMem,
    /// The tilemap's size rounded up to 4 KiB: the layer metadata's offset.
    pub(super) tilemap_4k: usize,
    pub(super) shared: Arc<G15RtShared>,
}

enum RtMem {
    /// Instance `i` of the shared ring.
    Ring(usize),
    /// A block of its own, when all of a full-grown ring is in use.
    Own(fw::types::GpuArray<u8>, #[allow(dead_code)] Held),
}

impl G15Rt {
    /// The instance's VA.
    pub(super) fn base(&self) -> u64 {
        match &self.mem {
            RtMem::Ring(i) => {
                let sh = &self.shared;
                va(&sh.chunk(*i).mem) + (i % RT_RING * sh.stride) as u64
            }
            RtMem::Own(a, _) => va(a),
        }
    }

    /// The instance's address and size, for the recovery dump.
    pub(super) fn span(&self) -> (u64, usize) {
        match &self.mem {
            RtMem::Ring(_) => (self.base(), self.shared.stride),
            RtMem::Own(a, _) => (va(a), a.len()),
        }
    }

    /// The ring instance the pass has, or None for a block of its own.
    pub(super) fn ring_index(&self) -> Option<usize> {
        match self.mem {
            RtMem::Ring(i) => Some(i),
            RtMem::Own(..) => None,
        }
    }

    /// The pass's chunk of the queue's ring and the buffers the queue's passes
    /// share, as (name, VA, size), for the recovery dump.
    pub(super) fn shared_spans(&self) -> [(&'static str, u64, usize); 16] {
        let sh = &self.shared;
        let s = |n, a: &fw::types::GpuArray<u8>| (n, va(a), a.len());
        [
            s("ring", &sh.chunk(self.ring_index().unwrap_or(0)).mem),
            s("TPC", &sh.tpc),
            s("cluster tilemaps", &sh.cl_tilemaps),
            s("cluster layermeta", &sh.cl_layermeta),
            s("meta1", &sh.meta1),
            s("meta2", &sh.meta2),
            s("meta3", &sh.meta3),
            s("meta4", &sh.meta4),
            s("preempt1", &sh.preempt1),
            s("preempt2", &sh.preempt2),
            s("preempt3", &sh.preempt3),
            s("aux_fb", &sh.auxfb),
            s("VDM", &sh.vdm),
            s("scissor", &sh.scissor),
            s("depth bias", &sh.dbias),
            ("instance", self.base(), self.span().1),
        ]
    }

    /// The tilemap's VA.
    pub(super) fn tilemap(&self) -> u64 {
        self.base()
    }

    /// The layer metadata's VA.
    pub(super) fn layermeta(&self) -> u64 {
        self.base() + self.tilemap_4k as u64
    }

    /// The heap metadata's VA.
    pub(super) fn heapmeta(&self) -> u64 {
        self.base() + (self.tilemap_4k + RT_LAYERMETA) as u64
    }
}

impl Drop for G15Rt {
    fn drop(&mut self) {
        if let RtMem::Ring(i) = self.mem {
            self.shared.chunk(i).taken[i % RT_RING].store(false, Ordering::Release);
        }
    }
}

impl core::ops::Deref for G15Rt {
    type Target = G15RtShared;
    fn deref(&self) -> &G15RtShared {
        &self.shared
    }
}

/// A chunk of a queue's ring: [`RT_RING`] instances (tilemap, layer metadata,
/// heap metadata), which of them a pass has, and the instance that each one's
/// use is followed by.
struct RtChunk {
    mem: fw::types::GpuArray<u8>,
    taken: [AtomicBool; RT_RING],
    next: [AtomicU16; RT_RING],
}

impl RtChunk {
    /// The bytes of a chunk of instances of `stride` bytes, with the slack
    /// after the last.
    fn len(stride: usize) -> usize {
        stride * RT_RING + stride.max(0x4000)
    }

    /// Chunk `k` of a ring in `mem`, its last instance followed by `then`.
    fn new(k: usize, mem: fw::types::GpuArray<u8>, then: usize) -> RtChunk {
        let after = |j| if j < RT_RING { k * RT_RING + j } else { then };
        RtChunk {
            mem,
            taken: [const { AtomicBool::new(false) }; RT_RING],
            next: core::array::from_fn(|j| AtomicU16::new(after(j + 1) as u16)),
        }
    }
}

/// The buffers only TA jobs use (macOS's resource B,
/// `AGXRenderTargetMemory::updateGtpOnlyBuffers`), shared by the passes of a
/// queue, whose TA jobs run one at a time on its TA channel. As on macOS,
/// they are not cleared between passes and are replaced by larger ones when
/// a pass needs more; a pass in flight keeps the set it was built with.
pub(crate) struct G15RtShared {
    /// The per-pass tilemap size the cluster tilemaps hold.
    pub(super) tilemap_size: usize,
    /// The ring of instances, each `stride` bytes: its first chunk and those
    /// it grew by, how many it has, and the instance used last.
    first: RtChunk,
    more: [SetOnce<KBox<RtChunk>>; RT_CHUNKS - 1],
    chunks: AtomicUsize,
    last: AtomicUsize,
    stride: usize,
    pub(super) tpc: fw::types::GpuArray<u8>,
    pub(super) cl_tilemaps: fw::types::GpuArray<u8>,
    /// The cluster layer metadata: 0x100 bytes per segment, as macOS sizes
    /// it (the layer metadata times the segments). The GPU writes past a
    /// single segment's 0x100 bytes into the next allocation.
    pub(super) cl_layermeta: fw::types::GpuArray<u8>,
    pub(super) meta1: fw::types::GpuArray<u8>,
    pub(super) meta2: fw::types::GpuArray<u8>,
    pub(super) meta3: fw::types::GpuArray<u8>,
    pub(super) meta4: fw::types::GpuArray<u8>,
    pub(super) preempt1: fw::types::GpuArray<u8>,
    pub(super) preempt2: fw::types::GpuArray<u8>,
    pub(super) preempt3: fw::types::GpuArray<u8>,
    /// The 3D job's context-store area (`aux_fb`, registers 0x16460 and
    /// 0x16090), which a store of a busy 3D job at a non-zero stage writes:
    /// 0x80 bytes, then 0x280 a core (Metal's `ContextSwitcherGen3` size,
    /// `-[AGXG15XFamilyRenderContext initWith…]`). The queue's 3D jobs run
    /// one at a time on its 3D channel.
    pub(super) auxfb: fw::types::GpuArray<u8>,
    /// The VDM control stream: a Stream Terminate only.
    pub(super) vdm: fw::types::GpuArray<u8>,
    /// The scissor and depth-bias arrays (zeroed).
    pub(super) scissor: fw::types::GpuArray<u8>,
    pub(super) dbias: fw::types::GpuArray<u8>,
    /// The mesh payload buffer: the object stage's payloads, a slice of
    /// [`MESHPAY_SLICE_KIB`] per cluster, register 0x1CA48. macOS allocates
    /// one per TA channel and names it in a pass with a payload
    /// (`AGXTAChannel::bindAndRetainMeshRenderingBuffers`); here the queue's
    /// set gets it at its first pass that asks (`g15_rt_new`). A queue's TA
    /// jobs run one at a time, so its passes share it.
    pub(super) meshpay: SetOnce<fw::types::GpuArray<u8>>,
    /// The recovery generation (`G15State::rt_gen`) the TA-only buffers were
    /// last zeroed for. Held while they are.
    epoch: Pin<KBox<Mutex<u32>>>,
    /// All of it in its client's share.
    held: Held,
}

impl G15RtShared {
    /// The chunk of instance `i` of the ring.
    fn chunk(&self, i: usize) -> &RtChunk {
        (i / RT_RING)
            .checked_sub(1)
            .and_then(|k| self.more.get(k)?.as_ref())
            .map_or(&self.first, |c| c)
    }

    /// Zeroes the TA-only buffers once for recovery generation `epoch`: the
    /// tail-pointer cache, the cluster tilemaps and layer metadata, and
    /// meta1 to meta4, as macOS's `AGXCommandQueue::affectedByHardwareReset`
    /// zeroes a queue's resource B at its first submission after any
    /// restart. Only while no TA job of the set runs: at a recovery, the
    /// firmware stopped, or before the first pass staged after it.
    ///
    /// A pass may come with the generation of before a recovery that has
    /// cleared the set since and let its next TA job run: it clears nothing
    /// (and is built again, `g15_rd_submit_pass`). A recovery that finds a
    /// pass clearing the set waits for its end, ahead of the resume.
    pub(super) fn clear_ta_state(&self, epoch: u32) -> bool {
        let mut last = self.epoch.lock();
        if epoch.wrapping_sub(*last).cast_signed() <= 0 {
            return false;
        }
        *last = epoch;
        for a in [
            &self.tpc,
            &self.cl_tilemaps,
            &self.cl_layermeta,
            &self.meta1,
            &self.meta2,
            &self.meta3,
            &self.meta4,
        ] {
            // SAFETY: the whole of a buffer the set owns, which no TA job
            // uses meanwhile (above).
            unsafe { core::ptr::write_bytes(a.raw_ptr(), 0, a.len()) };
            crate::mem::dc_civac(a.raw_ptr().cast_const(), a.len());
        }
        true
    }
}

#[versions(AGX)]
impl GpuManager::ver {
    /// [`rt_alloc`] for an array that grows with the target. A new block it
    /// needs of the heap is made with the allocators' lock dropped, its pages
    /// got and cleared: they can be hundreds of MiB, and every other queue's
    /// submission would wait for them.
    fn g15_rt_alloc(
        &self,
        len: usize,
        tag: &[u8; 4],
    ) -> Result<crate::alloc::GenericAlloc<u8, crate::alloc::DefaultAllocation>> {
        let mut block: Option<crate::gem::ObjectRef> = None;
        // Another queue can take the place meanwhile, and another size be
        // needed then. After a few of those the heap makes its block itself.
        let mut tries = 3;
        loop {
            let mut guard = self.alloc.lock();
            let g = &mut guard.rt;
            let need = g
                .needs_block(len, RT_ALIGN)
                .filter(|&n| tries > 0 && block.as_ref().is_none_or(|b| b.size() != n));
            let Some(size) = need else {
                g.lend(block);
                let a = rt_alloc(g, len, tag);
                // One not taken is freed with the lock dropped.
                let left = g.lend(None);
                drop(guard);
                drop(left);
                return a;
            };
            drop(guard);
            tries -= 1;
            // The one of another size goes first.
            drop(block.take());
            block = Some(crate::gem::new_ready_object_in(
                &self.dev,
                size,
                self.uat.kernel_vm(),
            )?);
        }
    }

    /// Allocates a render pass's target memory for geometry `geo`. `cache`
    /// is the queue's TA-only set: used when it is large enough, otherwise
    /// replaced by one large enough for this pass and the earlier ones. A
    /// pass with `mesh_payload` gets the set's mesh payload buffer, made at
    /// the first such pass. All of it counts in `client`'s share, which a set
    /// that would go over it fails with `ENOMEM`.
    pub(crate) fn g15_rt_new(
        &self,
        geo: &G15RdGeom,
        mesh_payload: bool,
        cache: &mut Option<Arc<G15RtShared>>,
        client: Option<&Arc<Client>>,
    ) -> Result<G15Rt> {
        let tilemap_size = geo.tilemap_size();
        // macOS's size. Allocated eight times over after an overrun (#150),
        // a canary past the first eighth held over 4,096 buffers (#363).
        let tpc_size = geo.tpc_size();
        let shared = match cache {
            Some(sh) if sh.tilemap_size >= tilemap_size && sh.tpc.len() >= tpc_size => sh.clone(),
            _ => {
                let (tm, tpc) = cache.as_ref().map_or((tilemap_size, tpc_size), |sh| {
                    (
                        sh.tilemap_size.max(tilemap_size),
                        sh.tpc.len().max(tpc_size),
                    )
                });
                let sh = Arc::new(self.g15_rt_shared_new(tm, tpc, client)?, GFP_KERNEL)?;
                *cache = Some(sh.clone());
                sh
            }
        };
        if mesh_payload && shared.meshpay.as_ref().is_none() {
            // The queue's lock is held: no other pass of it populates it.
            let len = MESHPAY_SLICE_KIB * 1024 * RT_CLUSTERS as usize;
            let a = rt_zeroed(self.g15_rt_alloc(len, b"MPAY")?, len)?;
            shared.held.grow(len)?;
            shared.meshpay.populate(a);
        }
        let tilemap_4k = tilemap_size.next_multiple_of(0x1000);
        let instance = tilemap_4k + RT_LAYERMETA + RT_HEAPMETA;
        // The next instance of the ring, that of the longest ago, unless a
        // pass still uses it. A ring that has gone round with a pass in
        // flight is a queue far ahead of its GPU: it gets a chunk more there,
        // and past the most of them, or with no memory for one, the pass gets
        // a block of its own. The queue's lock is held: no other pass of it
        // takes one meanwhile.
        //
        // The instance is as the last pass in it left it, as on macOS: its
        // ring (resource A) is zero only when allocated, and no CPU or
        // firmware store reaches it after (27.3: `updateRenderTarget`
        // 0xfffffe0008bf0c04 computes offsets only), while instances of
        // different sizes overlap the earlier ones' metadata in its byte
        // ring. The CPU holds no line of it (`rt_zeroed`).
        let last = shared.last.load(Ordering::Relaxed);
        let after = &shared.chunk(last).next[last % RT_RING];
        let mut i = usize::from(after.load(Ordering::Relaxed));
        let mut free = !shared.chunk(i).taken[i % RT_RING].swap(true, Ordering::Acquire);
        let k = shared.chunks.load(Ordering::Relaxed);
        let more = (!free).then(|| shared.more.get(k - 1)).flatten();
        if let Some((slot, Ok(chunk))) = more.map(|s| (s, self.g15_rt_chunk(&shared, k, i))) {
            // The new chunk is used now, and `i` after it.
            chunk.taken[0].store(true, Ordering::Relaxed);
            slot.populate(chunk);
            i = k * RT_RING;
            after.store(i as u16, Ordering::Relaxed);
            shared.chunks.store(k + 1, Ordering::Relaxed);
            self.g15.perf.rt_grown.fetch_add(1, Ordering::Relaxed);
            free = true;
        }
        let mem = if free {
            shared.last.store(i, Ordering::Relaxed);
            RtMem::Ring(i)
        } else {
            self.g15.perf.rt_own.fetch_add(1, Ordering::Relaxed);
            let len = instance + instance.max(0x4000);
            let held = Held::new(client, Pool::Targets, len)?;
            let a = self.g15_rt_alloc(len, b"RTMA")?;
            RtMem::Own(rt_zeroed(a, len)?, held)
        };
        Ok(G15Rt {
            mem,
            tilemap_4k,
            shared,
        })
    }

    /// Chunk `k` of `shared`'s ring, its last instance followed by `then`.
    fn g15_rt_chunk(&self, shared: &G15RtShared, k: usize, then: usize) -> Result<KBox<RtChunk>> {
        let len = RtChunk::len(shared.stride);
        let a = self.g15_rt_alloc(len, b"RTMA")?;
        let chunk = KBox::new(RtChunk::new(k, rt_zeroed(a, len)?, then), GFP_KERNEL)?;
        // Last: a chunk that was not to be had counts for nothing.
        shared.held.grow(len)?;
        Ok(chunk)
    }

    /// Allocates a queue's TA-only buffers for per-pass tilemaps of
    /// `tilemap_size` bytes and a tail-pointer cache of `tpc_size`.
    pub(super) fn g15_rt_shared_new(
        &self,
        tilemap_size: usize,
        tpc_size: usize,
        client: Option<&Arc<Client>>,
    ) -> Result<G15RtShared> {
        let set = rt_set_size(tilemap_size, tpc_size);
        let held = Held::new(client, Pool::Targets, set)?;
        let stride = rt_stride(tilemap_size);
        // The arrays that grow with the target: got and zeroed with the lock
        // dropped.
        let [ring_len, tpc_len, tm_len] = rt_set_lens(tilemap_size, tpc_size);
        let ring = self.g15_rt_alloc(ring_len, b"RTMA")?;
        let first = RtChunk::new(0, rt_zeroed(ring, ring_len)?, 0);
        let tpc = rt_zeroed(self.g15_rt_alloc(tpc_len, b"TPC ")?, tpc_len)?;
        let cl_tilemaps = rt_zeroed(self.g15_rt_alloc(tm_len, b"CTMP")?, tm_len)?;
        let mut guard = self.alloc.lock();
        let g = &mut guard.rt;
        let sh = G15RtShared {
            tilemap_size,
            first,
            more: [const { SetOnce::new() }; RT_CHUNKS - 1],
            chunks: AtomicUsize::new(1),
            // The first pass gets instance 0.
            last: AtomicUsize::new(RT_RING - 1),
            stride,
            tpc,
            cl_tilemaps,
            cl_layermeta: rt_array(g, 0x100 * RT_SEGMENTS, b"CLMT")?,
            meta1: rt_array(g, 0x80, b"MTA1")?,
            meta2: rt_array(g, (0x2C0 * RT_CLUSTERS + 0x680) as usize, b"MTA2")?,
            meta3: rt_array(g, (0x500 * RT_CLUSTERS) as usize, b"MTA3")?,
            meta4: rt_array(g, 0x4000, b"MTA4")?,
            preempt1: g.array_empty_tagged::<u8>(0x10000, b"PRM1")?,
            preempt2: g.array_empty_tagged::<u8>(0x10000, b"PRM2")?,
            preempt3: g.array_empty_tagged::<u8>(0x10000, b"PRM3")?,
            auxfb: g.array_empty_tagged::<u8>(0x10000, b"AUXF")?,
            // The VDM reads ahead of the stream (0x480 bytes past a
            // terminate, into the next page), so the stream gets two pages.
            vdm: g.array_empty_tagged::<u8>(0x8000, b"VDMS")?,
            scissor: g.array_empty_tagged::<u8>(0x100, b"SCIS")?,
            dbias: g.array_empty_tagged::<u8>(0x100, b"DBIA")?,
            meshpay: SetOnce::new(),
            epoch: KBox::pin_init(
                new_mutex!(self.g15.rt_gen.load(Ordering::Relaxed), "g15_rt_set"),
                GFP_KERNEL,
            )?,
            held,
        };
        W::of(&sh.vdm).u32(0, 0xC000_0000);
        // As `rt_array`'s, the rest cleaned once zeroed and written: the CPU
        // holds no line of what the GPU writes (the context stores) or reads.
        for a in [
            &sh.preempt1,
            &sh.preempt2,
            &sh.preempt3,
            &sh.auxfb,
            &sh.vdm,
            &sh.scissor,
            &sh.dbias,
        ] {
            crate::mem::dc_civac_nb(a.raw_ptr().cast_const(), a.len());
        }
        crate::mem::sync();
        Ok(sh)
    }
}
