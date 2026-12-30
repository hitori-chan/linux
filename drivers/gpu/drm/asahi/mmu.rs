// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! GPU UAT (MMU) management
//!
//! AGX GPUs use an MMU called the UAT, which is largely compatible with the ARM64 page table
//! format. This module manages the global MMU structures, including a shared handoff structure
//! that is used to coordinate VM management operations with the firmware, the TTBAT which points
//! to currently active GPU VM contexts, as well as the individual `Vm` operations to map and
//! unmap buffer objects into a single user or kernel address space.
//!
//! The actual page table management is in the `pt` module.

use core::fmt::Debug;
use core::mem::size_of;
use core::num::NonZeroUsize;
use core::ops::Range;
use core::sync::atomic::{
    fence,
    AtomicU32,
    AtomicU64,
    AtomicU8,
    Ordering, //
};

use kernel::{
    addr::{
        DmaAddr,
        PhysicalAddr, //
    },
    alloc::Flags,
    c_str,
    device::{
        self, //
        Bound,
    },
    dma::DmaAddress,
    drm::{
        gpuvm::{
            self,
            GpuVaAlloc,
            GpuVaFlag,
            GpuVaFlags,
            OpMap,
            OpMapRequest,
            OpMapped,
            OpRemap,
            OpRemapped,
            OpUnmap,
            OpUnmapped, //
        },
        mm,
        Registered, //
    },
    error::Result,
    io::{
        self,
        ResourceSize, //
    },
    mm::Mm,
    new_mutex,
    prelude::*,
    static_lock_class,
    sync::{
        aref::ARef,
        lock::{
            mutex::MutexBackend,
            Guard, //
        },
        Arc,
        Mutex, //
    },
    time::{
        delay::fsleep,
        Delta,
        Instant,
        Monotonic, //
    },
    workqueue::{
        self,
        impl_has_work,
        new_work,
        Work,
        WorkItem, //
    }, //
};

use crate::client::Client;
use crate::debug::*;
use crate::module_parameters;
use crate::no_debug;
use crate::{
    driver::{
        self,
        AsahiDrmDevice,
        AsahiDrmDriver, //
    },
    fw,
    gem,
    hw,
    mem,
    pgtable,
    slotalloc,
    util::RangeExt, //
};

// KernelMapping protection types
pub(crate) use crate::pgtable::Prot;
pub(crate) use pgtable::prot::*;
pub(crate) use pgtable::{
    UatPageTable,
    UAT_PGBIT,
    UAT_PGMSK,
    UAT_PGSZ, //
};

use pgtable::UAT_IAS;

const DEBUG_CLASS: DebugFlags = DebugFlags::Mmu;

/// PPL magic number for the handoff region: the firmware writes it as
/// `magic_fw` at its start, and its GXF checks `magic_ap` against it before
/// each UAT operation. The M1/M2 firmware's; 27.2's is `PPL_MAGIC_272`.
#[allow(dead_code)] // M1/M2 only (make_uat)
pub(crate) const PPL_MAGIC: u64 = 0x4b1d000000000002;
/// macOS 27.3's handoff magic (`__rtk_arm_start_bootstrap_area`
/// 0xfffffc0000040e84, armfw_g15c_273; the check, `magic_ap == magic_fw`:
/// `sub_FFFFFC0000054724`). Its firmware takes no handoff lock: it never
/// writes `lock_fw` or `turn`, so `Handoff::lock` passes at once.
pub(crate) const PPL_MAGIC_272: u64 = 0x4b1d000000000003;

/// Number of supported context entries in the TTBAT
const UAT_NUM_CTX: usize = 64;
/// First context available for users
const UAT_USER_CTX_START: usize = 1;
/// Number of available user contexts
const UAT_USER_CTX: usize = UAT_NUM_CTX - UAT_USER_CTX_START;

/// Lower/user base VA
pub(crate) const IOVA_USER_BASE: u64 = UAT_PGSZ as u64;
/// Lower/user top VA
pub(crate) const IOVA_USER_TOP: u64 = 1 << (UAT_IAS as u64);
/// Lower/user VA range
pub(crate) const IOVA_USER_RANGE: Range<u64> = IOVA_USER_BASE..IOVA_USER_TOP;

/// Driver-managed kernel base VA (region 1, G15 GART VA bit 42, 128 GiB
/// above the region base; sign-extended, the form the firmware dereferences
/// — see gpu.rs). The user mappings live in region 0 (uat.md).
const IOVA_KERN_BASE: u64 = 0xffff_fc20_0000_0000;
/// Driver-managed kernel top VA
const IOVA_KERN_TOP: u64 = 0xffff_fc30_0000_0000;
/// Driver-managed kernel VA range
const IOVA_KERN_RANGE: Range<u64> = IOVA_KERN_BASE..IOVA_KERN_TOP;

/// G15 GPTBAT word: base \[41:14\] | ASID \[55:48\] | VALID (bit 0), as
/// macOS's `setClientContextID` builds it. The ASID is 8 bits, and the base
/// must be below 4 TiB, as every page-table page is.
const TTBR_VALID: u64 = 0x1; // BIT(0)
const TTBR_ASID_SHIFT: usize = 48;

/// Address of a special dummy page?
//const IOVA_UNK_PAGE: u64 = 0x6f_ffff8000;
pub(crate) const IOVA_UNK_PAGE: u64 = IOVA_USER_TOP - 2 * UAT_PGSZ as u64;
/// User VA range excluding the unk page
pub(crate) const IOVA_USER_USABLE_RANGE: Range<u64> = IOVA_USER_BASE..IOVA_UNK_PAGE;

/// A pre-allocated memory region for UAT management
struct UatRegion {
    base: PhysicalAddr,
    map: io::mem::Mem,
}

/// SAFETY: It's safe to share UAT region records across threads.
unsafe impl Send for UatRegion {}
/// SAFETY: It's safe to share UAT region records across threads.
unsafe impl Sync for UatRegion {}

/// Handoff region flush info structure
#[repr(C)]
struct FlushInfo {
    state: AtomicU64,
    addr: AtomicU64,
    size: AtomicU64,
}

/// UAT Handoff region layout
#[repr(C)]
struct Handoff {
    magic_ap: AtomicU64,
    magic_fw: AtomicU64,

    lock_ap: AtomicU8,
    lock_fw: AtomicU8,
    // Implicit padding: 2 bytes
    turn: AtomicU32,
    cur_slot: AtomicU32,
    // Implicit padding: 4 bytes
    flush: [FlushInfo; UAT_NUM_CTX + 1],

    unk2: AtomicU8,
    // Implicit padding: 7 bytes
    unk3: AtomicU64,
}

const HANDOFF_SIZE: usize = size_of::<Handoff>();

/// One VM slot in the TTBAT
#[repr(C)]
struct SlotTTBS {
    ttb0: AtomicU64,
    ttb1: AtomicU64,
}

const SLOTS_SIZE: usize = UAT_NUM_CTX * size_of::<SlotTTBS>();

// We need at least page 0 (ttb0)
const PAGETABLES_SIZE: usize = UAT_PGSZ;

/// Inner data for a Vm instance.
struct VmInner {
    dev: driver::AsahiDevRef,
    is_kernel: bool,
    page_table: UatPageTable,
    mm: mm::Allocator<(), KernelMappingInner>,
    uat_inner: Arc<UatInner>,
    binding: Arc<Mutex<VmBinding>>,
    id: u64,
}

/// Slot binding-related inner data for a Vm instance.
struct VmBinding {
    active_users: usize,
    binding: Option<slotalloc::Guard<SlotInner>>,
    bind_token: Option<slotalloc::SlotToken>,
    ttb: u64,
    /// The unmaps held back while jobs run in this Vm (`Vm::drop_mappings_when_idle`,
    /// `Vm::unmap_range_when_idle`), oldest first, each with the bind generation it
    /// was held back in: it runs once no binding of that generation or an older one
    /// is left, so after the jobs that could use the closed object, not when the Vm
    /// goes idle, which a client that keeps jobs queued never lets it do.
    deferred: KVec<(u64, KVec<DeferredUnmap>)>,
    /// The live job bindings by generation, oldest first: (generation, count).
    gens: KVec<(u64, usize)>,
    /// The newest bind generation, and whether an unmap was held back in it, so
    /// that the next binding opens a new one.
    epoch: u64,
    gen_closed: bool,
    /// The work that runs the held-back unmaps, allocated with the Vm: here
    /// while it is not queued, so the binding's drop, which runs where fences
    /// are signalled, queues it without allocating. The work puts itself back
    /// when it finds the list empty or waiting.
    unmap_work: Option<Pin<KBox<DeferredUnmapWork>>>,
    /// Counts the maps of objects in this Vm (`VmBoData::last_bind`).
    bind_seq: u64,
    /// Its client's address space has gone (`Vm::close`): an object's bind
    /// fails, so none outlives the close's unmaps.
    closed: bool,
}

impl VmBinding {
    /// Count a new job binding in the newest generation, opening one if an unmap
    /// was held back since; returns the generation.
    fn join_gen(&mut self) -> Result<u64> {
        if self.gen_closed {
            self.epoch += 1;
            self.gen_closed = false;
        }
        let epoch = self.epoch;
        match self.gens.last_mut() {
            Some(last) if last.0 == epoch => last.1 += 1,
            _ => self.gens.push((epoch, 1), GFP_KERNEL)?,
        }
        Ok(epoch)
    }

    /// Count a job binding of generation `epoch` gone, and drop the generations
    /// left with none from the front.
    fn leave_gen(&mut self, epoch: u64) {
        if let Some(g) = self.gens.iter_mut().find(|g| g.0 == epoch) {
            g.1 -= 1;
        }
        while self.gens.first().is_some_and(|g| g.1 == 0) {
            let _ = self.gens.remove(0);
        }
    }

    /// Whether the oldest held-back unmaps may run: no binding of their
    /// generation or an older one is left.
    fn deferred_ready(&self) -> bool {
        match (self.deferred.first(), self.gens.first()) {
            (None, _) => false,
            (Some(_), None) => true,
            (Some((closed, _)), Some((oldest, _))) => closed < oldest,
        }
    }
}

/// A user unmap held back until no job runs in the `Vm`.
///
/// DRM releases a closing file's GEM handles before the driver's `postclose`,
/// so an unmap at each handle's close would empty the VM while the file's jobs
/// are still queued in the firmware, which then faults on every one. As macOS
/// keeps a resource mapped while a command buffer that uses it is in flight,
/// the unmap waits for the Vm's jobs, without blocking the close.
///
/// A closed object can be mapped again before the unmap runs: userspace frees
/// the address with the handle, and a new import of a DMA-BUF this device
/// exported is the same object. Its new mappings are not the closed handle's,
/// so the unmap is skipped for an object mapped again after the close (its
/// earlier mappings stay until a later close, or a map over their range,
/// removes them). A foreign DMA-BUF's new import is a new object on the same
/// reservation, mapped beside the closed one until the unmap runs: the Vm's
/// exec lock takes a shared reservation once (`GpuVm::exec_lock`).
enum DeferredUnmap {
    /// Every mapping of a GEM object whose handle was closed, and the Vm's
    /// `bind_seq` at the close.
    Bo(ARef<gem::Object>, u64),
    /// An address range of a destroyed user Vm.
    Range(u64, u64),
}

/// Data associated with a VM <=> BO pairing
#[pin_data]
struct VmBoData {
    #[pin]
    segments: Mutex<Option<KVVec<(DmaAddress, ResourceSize)>>>,
    /// The Vm's `bind_seq` at the object's last map in it.
    last_bind: AtomicU64,
}

/// Preallocated resources needed to execute a VM operation.
///
/// VM operations may require allocating new GPUVA objects to track mappings.
/// To avoid allocation failures during the operation, preallocate the
/// maximum number of GPUVAs that might be needed.
struct VmOpResources {
    /// Preallocated GPUVA objects for remap operations.
    ///
    /// Partial unmap requests or map requests overlapping existing mappings
    /// will trigger a remap call, which needs to register up to three VA
    /// objects (one for the new mapping, and two for the previous and next
    /// mappings).
    preallocated_gpuvas: [Option<GpuVaAlloc<VmInner>>; 3],
}

struct StepContext<'ctx> {
    dev: Option<&'ctx device::Device<Bound>>,
    prot: Prot,

    /// Preallocated resources that can be used when executing the request.
    resources: &'ctx mut VmOpResources,

    /// The operation's TLB invalidation, gathered over its steps.
    tlb: TlbGather,
}

/// Above this many pages a gathered invalidation takes the whole ASID. One
/// range TLBI covers at most `mem::MAX_RANGE_PAGES` (32 GiB of 16 KiB
/// pages), and arm64's `__flush_tlb_range` flushes the whole mm past the
/// same limit on CPUs with range TLBIs (`__flush_tlb_range_limit_excess`);
/// its other limit, `MAX_DVM_OPS` pages, is for CPUs without them, which
/// need a TLBI per page.
const TLB_GATHER_MAX_PAGES: u64 = mem::MAX_RANGE_PAGES;

/// The TLB invalidation of one GPUVM operation: its unmap and remap steps
/// add their ranges, and `flush` issues one fence,
/// one TLBI for the union and one DSB, as an IOMMU gather does for hardware
/// that invalidates by range (`iommu_iotlb_gather_add_range`). The union of
/// an `sm_unmap` lies within the range it was given, so it invalidates no
/// other mapping; a `bo_unmap`'s may span other objects' mappings, which
/// the GPU then walks again.
///
/// The flush runs before a map step writes over the ranges (break before
/// make) and before the operation drops the exec lock, so before a VA is
/// reused. The pages stay until then too: the steps' VM-BO references are
/// put deferred (`drm_gpuva_unlink_defer`), and dropped after the lock.
#[derive(Default)]
struct TlbGather {
    /// The ASID and the union `start..end` of the ranges so far.
    span: Option<(u32, u64, u64)>,
}

impl TlbGather {
    /// Adds the range `start..end`, unmapped on `asid`.
    fn add(&mut self, asid: u32, start: u64, end: u64) {
        if let Some((a, s, e)) = &mut self.span {
            if *a == asid {
                *s = (*s).min(start);
                *e = (*e).max(end);
                return;
            }
        }
        // A rebind moved the Vm to another slot between steps: the ranges so
        // far go on the old ASID, as each step's own invalidation did.
        self.flush();
        self.span = Some((asid, start, end));
    }

    /// Issues the invalidation gathered so far.
    fn flush(&mut self) {
        let Some((asid, start, end)) = self.span.take() else {
            return;
        };
        let len = end - start;
        if len.div_ceil(UAT_PGSZ as u64) > TLB_GATHER_MAX_PAGES {
            mem::tlbi_asid(asid as u8);
        } else {
            mem::tlbi_range(asid as u8, start as usize, len as usize);
        }
        mod_pr_debug!(
            "MMU: flush gathered: asid={:#x} start={:#x} len={:#x}\n",
            asid,
            start,
            len
        );
        mem::sync();
    }
}

impl Drop for TlbGather {
    fn drop(&mut self) {
        // Each operation flushes before it drops the exec lock, so this finds
        // nothing; it keeps a path that misses the flush from losing it.
        self.flush();
    }
}

impl<'ctx> StepContext<'ctx> {
    fn new(
        dev: Option<&'ctx device::Device<Bound>>,
        prot: Prot,
        resources: &'ctx mut VmOpResources,
    ) -> Result<StepContext<'ctx>> {
        Ok(Self {
            dev,
            prot,
            resources,
            tlb: TlbGather::default(),
        })
    }

    /// Issues the TLB invalidation gathered so far, if any.
    fn flush_tlb(&mut self) {
        self.tlb.flush();
    }

    /// Finds one of our pre-allocated VAs.
    fn preallocated_gpuva(&mut self) -> Result<GpuVaAlloc<VmInner>> {
        self.resources
            .preallocated_gpuvas
            .iter_mut()
            .find_map(|f| f.take())
            .ok_or(EINVAL)
    }

    /// Returns an unused GPUVA object to the preallocated pool.
    /// If the pool is already full, the unused allocation is simply dropped.
    fn return_preallocated_gpuva(&mut self, gpuva: GpuVaAlloc<VmInner>) {
        if let Some(slot) = self
            .resources
            .preallocated_gpuvas
            .iter_mut()
            .find(|slot| slot.is_none())
        {
            *slot = Some(gpuva);
        }
    }
}

impl gpuvm::DriverGpuVm for VmInner {
    type Driver = AsahiDrmDriver;
    type Object = gem::Object;
    type VaData = ();
    type VmBoData = VmBoData;
    type SmContext<'ctx>
        = StepContext<'ctx>
    where
        Self: 'ctx;

    /// Create a new mapping.
    fn sm_step_map<'op, 'ctx>(
        &mut self,
        op: OpMap<'op, Self>,
        ctx: &mut Self::SmContext<'ctx>,
    ) -> Result<OpMapped<'op, Self>, Error> {
        let mut iova = op.addr();
        let mut left = op.length() as usize;
        let mut offset = op.gem_offset() as usize;

        let one_page = op.flags().contains(gpuvm::GpuVaFlag::REPEAT);

        // Break before make: the ranges this operation unmapped, which the
        // map covers, leave the TLB before their new entries are written.
        ctx.flush_tlb();

        let Some(dev) = ctx.dev else {
            dev_err!(self.dev.as_ref(), "StepContext missed Bound device!");
            return Err(ENODEV);
        };

        let sgt = op.obj().sg_table(dev).inspect_err(|e| {
            dev_err!(
                self.dev.as_ref(),
                "sm_step_map() Failed to get SG table: {:?}",
                e
            );
        })?;
        for sgt_entry in sgt.iter() {
            // TODO: proper DMA address/length handling
            let mut addr = sgt_entry.dma_address() as usize;
            let mut len: usize = sgt_entry.dma_len() as usize;

            if left == 0 {
                break;
            }

            if offset > 0 {
                let skip = len.min(offset);
                addr += skip;
                len -= skip;
                offset -= skip;
            }
            if len == 0 {
                continue;
            }

            assert!(offset == 0);

            if one_page {
                len = left;
            } else {
                len = len.min(left);
            }

            mod_dev_dbg!(
                self.dev,
                "MMU: map: {:#x}:{:#x} -> {:#x} [OP={}]\n",
                addr,
                len,
                iova,
                one_page
            );

            self.page_table.map_pages(
                iova..(iova + len as u64),
                addr as PhysicalAddr,
                ctx.prot,
                one_page,
            )?;

            left -= len;
            iova += len as u64;
        }

        // Under the exec lock, as an unmap's TLB flush takes the binding lock
        let seq = {
            let mut binding = self.binding.lock();
            binding.bind_seq += 1;
            binding.bind_seq
        };
        op.vm_bo().data().last_bind.store(seq, Ordering::Relaxed);

        let gpuva = ctx.preallocated_gpuva()?;
        let op = op.insert(gpuva, pin_init::init_zeroed());

        Ok(op)
    }

    /// Unmap existing mapping.
    fn sm_step_unmap<'op, 'ctx>(
        &mut self,
        op: OpUnmap<'op, Self>,
        ctx: &mut Self::SmContext<'ctx>,
    ) -> Result<OpUnmapped<'op, Self>, Error> {
        let iova = op.va().addr();
        let length = op.va().length();

        mod_dev_dbg!(self.dev, "MMU: unmap: {:#x}:{:#x}\n", iova, length);

        self.page_table.unmap_pages(iova..(iova + length))?;

        if let Some(asid) = self.slot() {
            ctx.tlb.add(asid, iova, iova + length);
        }

        let (op_unmapped, _va_removed) = op.remove();

        Ok(op_unmapped)
    }

    /// Truncate or split exisiting mapping.
    fn sm_step_remap<'op, 'ctx>(
        &mut self,
        op: OpRemap<'op, Self>,
        ctx: &mut Self::SmContext<'ctx>,
    ) -> Result<OpRemapped<'op, Self>, Error> {
        // Only unmap the hole between prev/next, if they exist
        let unmap_start = if let Some(op) = op.prev() {
            op.addr() + op.length()
        } else {
            op.va_to_unmap().addr()
        };

        let unmap_end = if let Some(op) = op.next() {
            op.addr()
        } else {
            op.va_to_unmap().addr() + op.va_to_unmap().length()
        };

        mod_dev_dbg!(
            self.dev,
            "MMU: unmap for remap: {:#x}..{:#x} (from {:#x}:{:#x})\n",
            unmap_start,
            unmap_end,
            op.va_to_unmap().addr(),
            op.va_to_unmap().addr() + op.va_to_unmap().length()
        );

        self.page_table.unmap_pages(unmap_start..unmap_end)?;

        if let Some(asid) = self.slot() {
            ctx.tlb.add(asid, unmap_start, unmap_end);
        }

        let prev_gpuva = ctx.preallocated_gpuva()?;
        let next_gpuva = ctx.preallocated_gpuva()?;

        let (op_remapped, remap_ret) = op.remap(
            [prev_gpuva, next_gpuva],
            pin_init::init_zeroed(),
            pin_init::init_zeroed(),
        );

        if let Some(unused_va) = remap_ret.unused_va {
            ctx.return_preallocated_gpuva(unused_va);
        }

        Ok(op_remapped)
    }
}

impl VmInner {
    /// Returns the slot index, if this VM is bound.
    fn slot(&self) -> Option<u32> {
        if self.is_kernel {
            // The GFX ASC does not care about the ASID. Pick an arbitrary one.
            // TODO: This needs to be a persistently reserved ASID once we integrate
            // with the ARM64 kernel ASID machinery to avoid overlap.
            Some(0)
        } else {
            // We don't check whether we lost the slot, which could cause unnecessary
            // invalidations against another Vm. However, this situation should be very
            // rare (e.g. a Vm lost its slot, which means 63 other Vms bound in the
            // interim, and then it gets killed / drops its mappings without doing any
            // final rendering). Anything doing active maps/unmaps is probably also
            // rendering and therefore likely bound.
            self.binding
                .lock()
                .bind_token
                .as_ref()
                .map(|token| token.last_slot() + UAT_USER_CTX_START as u32)
        }
    }

    /// Returns the translation table base for this Vm
    fn ttb(&self) -> u64 {
        self.page_table.ttb()
    }

    /// Map an `mm::Node` representing an mapping in VA space.
    fn map_node(&mut self, node: &mm::Node<(), KernelMappingInner>, prot: Prot) -> Result {
        let mut iova = node.start();
        let segments = node.bo.as_ref().ok_or(EINVAL)?.data().segments.lock();
        let mut offset = node.offset;
        let mut left = node.mapped_size;

        if let Some(segments) = &*segments {
            for (dma_address, dma_len) in segments.iter() {
                if left == 0 {
                    break;
                }

                // TODO: proper DMA address/length handling
                let mut addr = *dma_address as usize;
                let mut len: usize = *dma_len as usize;

                if (offset | addr | len | iova as usize) & UAT_PGMSK != 0 {
                    dev_err!(
                        self.dev.as_ref(),
                        "MMU: KernelMapping {:#x}:{:#x} -> {:#x} is not page-aligned\n",
                        addr,
                        len,
                        iova
                    );
                    return Err(EINVAL);
                }

                if offset > 0 {
                    let skip = len.min(offset);
                    addr += skip;
                    len -= skip;
                    offset -= skip;
                }

                len = len.min(left);

                if len == 0 {
                    continue;
                }

                mod_dev_dbg!(
                    self.dev,
                    "MMU: map: {:#x}:{:#x} -> {:#x}\n",
                    addr,
                    len,
                    iova
                );

                self.page_table.map_pages(
                    iova..(iova + len as u64),
                    addr as PhysicalAddr,
                    prot,
                    false,
                )?;

                iova += len as u64;
                left -= len;
            }
        }
        Ok(())
    }
}

/// Shared reference to a virtual memory address space ([`Vm`]).
#[derive(Clone)]
pub(crate) struct Vm {
    dev: ARef<device::Device>,
    id: u64,
    is_kernel: bool,
    gpuvm: ARef<gpuvm::GpuVm<VmInner>>,
    dummy_obj: ARef<gem::Object>,
    binding: Arc<Mutex<VmBinding>>,
    /// The owning file's; None for the kernel's own VMs.
    client: Option<Arc<Client>>,
    /// The range the kernel allocates from in a user VM (VM_CREATE's
    /// kernel range), or the kernel VM's.
    kernel_range: Range<u64>,
}
no_debug!(Vm);

/// Slot data for a [`Vm`] slot (nothing, we only care about the indices).
pub(crate) struct SlotInner();

impl slotalloc::SlotItem for SlotInner {
    type Data = ();
}

/// Represents a single user of a binding of a [`Vm`] to a slot.
///
/// The number of users is counted, and the slot will be freed when it drops to 0.
#[derive(Debug)]
pub(crate) struct VmBind(Vm, u32, u64);

impl VmBind {
    /// Returns the slot that this `Vm` is bound to.
    pub(crate) fn slot(&self) -> u32 {
        self.1
    }

    /// The bound VM's number, which no other VM ever has.
    pub(crate) fn id(&self) -> u64 {
        self.0.id
    }

    /// The bound VM's range of the kernel's (`Vm::kernel_range`).
    pub(crate) fn kernel_range(&self) -> Range<u64> {
        self.0.kernel_range()
    }

    /// The bound VM's owning file's, if a file owns it.
    pub(crate) fn client(&self) -> Option<&Arc<Client>> {
        self.0.client.as_ref()
    }
}

impl Drop for VmBind {
    fn drop(&mut self) {
        let queue = {
            let mut binding = self.0.binding.lock();

            assert_ne!(binding.active_users, 0);
            binding.active_users -= 1;
            mod_pr_debug!(
                "MMU: slot {} active users {}\n",
                self.1,
                binding.active_users
            );
            binding.leave_gen(self.2);
            if binding.active_users == 0 {
                binding.binding = None;
            }
            if binding.deferred_ready() {
                binding.unmap_work.take()
            } else {
                None
            }
        };
        let Some(mut work) = queue else {
            return;
        };
        // From a work item: the binding drops in the retire path, which
        // signals fences and must not take the reservation locks an unmap
        // takes (nor the binding lock, which an unmap takes for its TLB
        // flush).
        *work.as_mut().project().vm = Some(self.0.clone());
        workqueue::system_dfl().enqueue(work);
    }
}

/// Runs the unmaps a `Vm` held back whose jobs have all retired.
#[pin_data]
struct DeferredUnmapWork {
    #[pin]
    work: Work<Self>,
    /// Set while queued; None while it waits in its `VmBinding`, which the Vm
    /// owns.
    vm: Option<Vm>,
}

impl_has_work! {
    impl HasWork<Self> for DeferredUnmapWork { self.work }
}

impl WorkItem for DeferredUnmapWork {
    type Pointer = Pin<KBox<DeferredUnmapWork>>;

    fn run(mut this: Pin<KBox<DeferredUnmapWork>>) {
        if let Some(vm) = this.as_mut().project().vm.take() {
            vm.run_deferred(this);
        }
    }
}

impl Clone for VmBind {
    fn clone(&self) -> VmBind {
        let mut binding = self.0.binding.lock();

        binding.active_users += 1;
        // The clone serves the same job: its generation, which is still live
        if let Some(g) = binding.gens.iter_mut().find(|g| g.0 == self.2) {
            g.1 += 1;
        }
        mod_pr_debug!(
            "MMU: slot {} active users {}\n",
            self.1,
            binding.active_users
        );
        VmBind(self.0.clone(), self.1, self.2)
    }
}

/// Inner data required for an object mapping into a [`Vm`].
///
/// A node that cannot be inserted drops it under the exec lock, so its drop takes no reservation:
/// the GpuVmBo only goes on the VM's list of those to free, for a [`MappingOwner`].
pub(crate) struct KernelMappingInner {
    bo: Option<ARef<gpuvm::GpuVmBo<VmInner>>>,
    _gem: Option<ARef<gem::Object>>,
    uat_inner: Arc<UatInner>,
    prot: Prot,
    offset: usize,
    mapped_size: usize,
}

/// The GpuVm of a mapping, whose drop frees the GpuVmBos on the VM's list, this mapping's and any
/// other thread's. That takes the VM's reservation: never drop it under the exec lock.
struct MappingOwner(ARef<gpuvm::GpuVm<VmInner>>);

impl Drop for MappingOwner {
    fn drop(&mut self) {
        self.0.deferred_cleanup();
    }
}

/// An object mapping into a [`Vm`], which reserves the address range from use by other mappings.
///
/// The node drops first, so that its GpuVmBo is on the list the owner's drop frees.
pub(crate) struct KernelMapping(mm::Node<(), KernelMappingInner>, MappingOwner);

impl KernelMapping {
    /// Returns the IOVA base of this mapping
    pub(crate) fn iova(&self) -> u64 {
        self.0.start()
    }

    /// Returns the size of this mapping in bytes
    pub(crate) fn size(&self) -> usize {
        self.0.mapped_size
    }

    /// Returns the IOVA base of this mapping
    pub(crate) fn iova_range(&self) -> Range<u64> {
        self.0.start()..(self.0.start() + self.0.mapped_size as u64)
    }

    /// Remap a cached mapping as uncached, then synchronously flush that range of VAs from the
    /// coprocessor cache. This is required to safely unmap cached/private mappings.
    fn remap_uncached_and_flush(&mut self, owner: &mut VmInner) {
        mod_dev_dbg!(
            owner.dev,
            "MMU: remap as uncached {:#x}:{:#x}\n",
            self.iova(),
            self.size()
        );

        // Remap in-place as uncached.
        // Do not try to unmap the guard page (-1)
        let prot = self.0.prot.as_uncached();
        if owner
            .page_table
            .reprot_pages(self.iova_range(), prot)
            .is_err()
        {
            dev_err!(
                owner.dev.as_ref(),
                "MMU: remap {:#x}:{:#x} failed\n",
                self.iova(),
                self.size()
            );
        }
        fence(Ordering::SeqCst);

        // If we don't have (and have never had) a VM slot, just return
        let slot = match owner.slot() {
            None => return,
            Some(slot) => slot,
        };

        let flush_slot = if owner.is_kernel {
            // If this is a kernel mapping, always flush on index 64
            UAT_NUM_CTX as u32
        } else {
            // Otherwise, check if this slot is the active one, otherwise return
            // Also check that we actually own this slot
            let ttb = owner.ttb() | TTBR_VALID | u64::from(slot) << TTBR_ASID_SHIFT;

            let uat_inner = self.0.uat_inner.lock();
            uat_inner.handoff().lock();
            let cur_slot = uat_inner.handoff().current_slot();
            let ttb_cur = uat_inner.ttbs()[slot as usize].ttb0.load(Ordering::Relaxed);
            uat_inner.handoff().unlock();
            if cur_slot == Some(slot) && ttb_cur == ttb {
                slot
            } else {
                return;
            }
        };

        // FIXME: There is a race here, though it'll probably never happen in practice.
        // In theory, it's possible for the ASC to finish using our slot, whatever command
        // it was processing to complete, the slot to be lost to another context, and the ASC
        // to begin using it again with a different page table, thus faulting when it gets a
        // flush request here. In practice, the chance of this happening is probably vanishingly
        // small, as all 62 other slots would have to be recycled or in use before that slot can
        // be reused, and the ASC using user contexts at all is very rare.

        // Still, the locking around UAT/Handoff/TTBs should probably be redesigned to better
        // model the interactions with the firmware and avoid these races.
        // Possibly TTB changes should be tied to slot locks:

        // Flush:
        //  - Can early check handoff here (no need to lock).
        //      If user slot and it doesn't match the active ASC slot,
        //      we can elide the flush as the ASC guarantees it flushes
        //      TLBs/caches when it switches context. We just need a
        //      barrier to ensure ordering.
        //  - Lock TTB slot
        //      - If user ctx:
        //          - Lock handoff AP-side
        //              - Lock handoff dekker
        //                  - Check TTB & handoff cur ctx
        //      - Perform flush if necessary
        //          - This implies taking the fwring lock
        //
        // TTB change:
        //  - lock TTB slot
        //      - lock handoff AP-side
        //          - lock handoff dekker
        //              change TTB

        // Not registered, before or after its time: no one to ask.
        let dev = owner.dev.clone();
        let Some(guard) = dev.registration_guard() else {
            return;
        };

        // Lock this flush slot, and write the range to it
        let flush = self.0.uat_inner.lock_flush(flush_slot);
        let pages = self.size() >> UAT_PGBIT;
        flush.begin_flush(self.iova(), self.size() as u64);
        if pages >= 0x10000 {
            dev_err!(
                owner.dev.as_ref(),
                "MMU: Flush too big ({:#x} pages))\n",
                pages
            );
        }

        let cmd = fw::channels::FwCtlMsg {
            addr: fw::types::U64(self.iova()),
            unk_8: 0,
            slot: flush_slot,
            page_count: pages as u16,
            unk_12: 2, // ?
        };

        // Tell the firmware to do a cache flush
        guard.registration_data_with(|reg_data| {
            if let Err(e) = reg_data.gpu.fwctl(cmd) {
                dev_err!(
                    owner.dev.as_ref(),
                    "MMU: ASC cache flush {:#x}:{:#x} failed (err: {:?})\n",
                    self.iova(),
                    self.size(),
                    e
                );
            }
        });

        // Finish the flush
        flush.end_flush();

        // Slot is unlocked here
    }
}
no_debug!(KernelMapping);

impl Drop for KernelMapping {
    fn drop(&mut self) {
        // This is the main unmap function for UAT mappings.
        // The sequence of operations here is finicky, due to the interaction
        // between cached GFX ASC mappings and the page tables. These mappings
        // always have to be flushed from the cache before being unmapped.

        // For uncached mappings, just unmapping and flushing the TLB is sufficient.

        // For cached mappings, this is the required sequence:
        // 1. Remap it as uncached
        // 2. Flush the TLB range
        // 3. If kernel VA mapping OR user VA mapping and handoff.current_slot() == slot:
        //    a. Take a lock for this slot
        //    b. Write the flush range to the right context slot in handoff area
        //    c. Issue a cache invalidation request via FwCtl queue
        //    d. Poll for completion via queue
        //    e. Check for completion flag in the handoff area
        //    f. Drop the lock
        // 4. Unmap
        // 5. Flush the TLB range again

        // SAFETY: the owner is a Vm's GPUVM, and Vm::new() drops the UniqueRefGpuVm
        // GpuVm::new() returns, so none exists.
        let mut vm = unsafe { self.1 .0.resv_lock() };
        let owner = vm.unique_gpuvm.data();

        // G15's firmware has no firmware-control ring to ask (`g15_fw_flush`
        // cleans its cache before a heap gives a block back).
        if self.0.prot.is_cached_noncoherent() && !self.0.uat_inner.lock().g15 {
            mod_pr_debug!(
                "MMU: remap as uncached {:#x}:{:#x}\n",
                self.iova(),
                self.size()
            );
            self.remap_uncached_and_flush(owner);
        }

        mod_dev_dbg!(
            owner.dev,
            "MMU: unmap {:#x}:{:#x}\n",
            self.iova(),
            self.size()
        );

        if owner.page_table.unmap_pages(self.iova_range()).is_err() {
            dev_err!(
                owner.dev.as_ref(),
                "MMU: unmap {:#x}:{:#x} failed\n",
                self.iova(),
                self.size()
            );
        }

        if let Some(asid) = owner.slot() {
            mem::tlbi_range(asid as u8, self.iova() as usize, self.size());
            mod_dev_dbg!(
                owner.dev,
                "MMU: flush range: asid={:#x} start={:#x} len={:#x}\n",
                asid,
                self.iova(),
                self.size()
            );
            mem::sync();
        }
    }
}

/// Shared UAT global data structures
struct UatShared {
    kernel_ttb1: u64,
    map_kernel_to_user: bool,
    /// G15: the GPU caches each slot's TTBA pair (`Self::ttba_clear`), and the
    /// firmware has no firmware-control ring.
    g15: bool,
    handoff_rgn: UatRegion,
    ttbs_rgn: UatRegion,
}

impl UatShared {
    /// Returns the handoff region area
    fn handoff(&self) -> &Handoff {
        let p = self.handoff_rgn.map.ptr().cast::<Handoff>();
        // SAFETY: pointer is non-null per the type invariant
        unsafe { p.as_ref_unchecked() }
    }

    /// Returns the TTBAT area
    fn ttbs(&self) -> &[SlotTTBS; UAT_NUM_CTX] {
        // SAFETY: pointer is non-null per the type invariant
        unsafe {
            self.ttbs_rgn
                .map
                .ptr()
                .cast::<[SlotTTBS; UAT_NUM_CTX]>()
                .as_ref()
        }
        .unwrap()
    }

    /// G15: clears slot `idx`'s TTBA pair and drops the GPU's cached copy,
    /// before the slot gets a new address space or none, as macOS's
    /// `registerContextID` does. A TLBI does not reach that cache. Before
    /// the device registers no user slot has run a job, and there is no
    /// register access yet.
    fn ttba_clear(&self, dev: &driver::AsahiDevRef, idx: usize) {
        let ttbs = self.ttbs();
        ttbs[idx].ttb0.store(0, Ordering::SeqCst);
        ttbs[idx].ttb1.store(0, Ordering::SeqCst);
        if !self.g15 {
            return;
        }
        if let Some(guard) = dev.registration_guard() {
            guard.registration_data_with(|d| d.resources.g15_ttba_inval(idx as u32));
        }
    }
}

// SAFETY: Nothing here is unsafe to send across threads.
unsafe impl Send for UatShared {}

/// Inner data for the top-level UAT instance.
#[pin_data]
struct UatInner {
    #[pin]
    shared: Mutex<UatShared>,
    #[pin]
    handoff_flush: [Mutex<HandoffFlush>; UAT_NUM_CTX + 1],
}

impl UatInner {
    /// Take the lock on the shared data and return the guard.
    fn lock(&self) -> Guard<'_, UatShared, MutexBackend> {
        self.shared.lock()
    }

    /// Take a lock on a handoff flush slot and return the guard.
    fn lock_flush(&self, slot: u32) -> Guard<'_, HandoffFlush, MutexBackend> {
        self.handoff_flush[slot as usize].lock()
    }
}

/// Top-level UAT manager object
pub(crate) struct Uat {
    dev: driver::AsahiDevRef,
    cfg: &'static hw::HwConfig,

    inner: Arc<UatInner>,
    slots: slotalloc::SlotAllocator<SlotInner>,

    kernel_vm: Vm,
    kernel_lower_vm: Vm,
    /// The firmware's page tables and shared L2 regions, which no VM frees.
    fw_tables: [Range<PhysicalAddr>; 2],
}

impl Handoff {
    /// Lock the handoff region from firmware access
    fn lock(&self) {
        self.lock_ap.store(1, Ordering::Relaxed);
        fence(Ordering::SeqCst);

        while self.lock_fw.load(Ordering::Relaxed) != 0 {
            if self.turn.load(Ordering::Relaxed) != 0 {
                self.lock_ap.store(0, Ordering::Relaxed);
                while self.turn.load(Ordering::Relaxed) != 0 {
                    core::hint::spin_loop();
                }
                self.lock_ap.store(1, Ordering::Relaxed);
                fence(Ordering::SeqCst);
            }
        }
        fence(Ordering::Acquire);
    }

    /// Unlock the handoff region, allowing firmware access
    fn unlock(&self) {
        self.turn.store(1, Ordering::Relaxed);
        self.lock_ap.store(0, Ordering::Release);
    }

    /// Returns the current Vm slot mapped by the firmware for lower/unprivileged access, if any.
    fn current_slot(&self) -> Option<u32> {
        let slot = self.cur_slot.load(Ordering::Relaxed);
        if slot == 0 || slot == u32::MAX {
            None
        } else {
            Some(slot)
        }
    }

    /// Initialize the handoff region, with the firmware's magic `magic`
    /// (`PPL_MAGIC`, `PPL_MAGIC_272`).
    fn init(&self, magic: u64) -> Result {
        self.magic_ap.store(magic, Ordering::Relaxed);
        self.cur_slot.store(0, Ordering::Relaxed);
        self.unk3.store(0, Ordering::Relaxed);
        fence(Ordering::SeqCst);

        let start = Instant::<Monotonic>::now();
        const TIMEOUT: Delta = Delta::from_millis(1000);

        self.lock();
        while start.elapsed() < TIMEOUT {
            if self.magic_fw.load(Ordering::Relaxed) == magic {
                break;
            } else {
                self.unlock();
                fsleep(Delta::from_millis(10));
                self.lock();
            }
        }

        if self.magic_fw.load(Ordering::Relaxed) != magic {
            self.unlock();
            pr_err!("Handoff: Failed to initialize (firmware not running?)\n");
            return Err(EIO);
        }

        self.unlock();

        for f in &self.flush {
            f.state.store(0, Ordering::Relaxed);
            f.addr.store(0, Ordering::Relaxed);
            f.size.store(0, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        Ok(())
    }
}

/// Represents a single flush info slot in the handoff region.
///
/// # Invariants
/// The pointer is valid and there is no aliasing HandoffFlush instance.
struct HandoffFlush(*const FlushInfo);

// SAFETY: These pointers are safe to send across threads.
unsafe impl Send for HandoffFlush {}

impl HandoffFlush {
    /// Set up a flush operation for the coprocessor
    fn begin_flush(&self, start: u64, size: u64) {
        // SAFETY: Per the type invariant, this is safe
        let flush = unsafe { self.0.as_ref_unchecked() };

        let state = flush.state.load(Ordering::Relaxed);
        if state != 0 {
            pr_err!("Handoff: expected flush state 0, got {}\n", state);
        }
        flush.addr.store(start, Ordering::Relaxed);
        flush.size.store(size, Ordering::Relaxed);
        flush.state.store(1, Ordering::Relaxed);
    }

    /// Complete a flush operation for the coprocessor
    fn end_flush(&self) {
        // SAFETY: Per the type invariant, this is safe
        let flush = unsafe { self.0.as_ref_unchecked() };
        let state = flush.state.load(Ordering::Relaxed);
        if state != 2 {
            pr_err!("Handoff: expected flush state 2, got {}\n", state);
        }
        flush.state.store(0, Ordering::Relaxed);
    }
}

fn prefetch_sgt_segments(
    dev: &device::Device<Bound>,
    gem: &gem::Object,
) -> Result<KVVec<(DmaAddr, ResourceSize)>> {
    let sgt = gem.sg_table(dev)?;

    // self.segments.
    let mut segments = KVVec::with_capacity(sgt.iter().size_hint().0, GFP_KERNEL)?;
    for sgt_entry in sgt.iter() {
        segments.push((sgt_entry.dma_address(), sgt_entry.dma_len()), GFP_KERNEL)?;
    }

    Ok(segments)
}

impl Vm {
    /// This VM, what its jobs take counted in `c` (its file's).
    pub(crate) fn with_client(mut self, c: Arc<Client>) -> Self {
        self.client = Some(c);
        self
    }

    /// Whether this VM is the kernel's own, and not a client's.
    pub(crate) fn is_kernel(&self) -> bool {
        self.is_kernel
    }

    /// Create a new virtual memory address space, whose page tables count as `owner`'s
    #[allow(clippy::too_many_arguments)]
    fn new(
        dev: driver::AsahiDevice,
        uat_inner: Arc<UatInner>,
        kernel_range: Range<u64>,
        cfg: &'static hw::HwConfig,
        fw_tables: [Range<PhysicalAddr>; 2],
        is_kernel: bool,
        id: u64,
        owner: Option<ARef<Mm>>,
    ) -> Result<Vm> {
        let dummy_obj = gem::new_kernel_object(&dev, UAT_PGSZ)?;
        let page_table = if is_kernel {
            UatPageTable::new_with_ttb(fw_tables, IOVA_KERN_RANGE, cfg.uat_oas)?
        } else {
            UatPageTable::new(cfg.uat_oas, fw_tables, owner)?
        };

        let (va_range, gpuvm_range) = if is_kernel {
            (IOVA_KERN_RANGE, kernel_range.clone())
        } else {
            (IOVA_USER_RANGE, IOVA_USER_USABLE_RANGE)
        };

        let mm = mm::Allocator::new(va_range.start, va_range.range(), ())?;

        let unmap_work = KBox::pin_init(
            pin_init!(DeferredUnmapWork {
                work <- new_work!("Vm::deferred_unmap"),
                vm: None,
            }),
            GFP_KERNEL,
        )?;

        let binding = Arc::pin_init(
            new_mutex!(
                VmBinding {
                    binding: None,
                    bind_token: None,
                    active_users: 0,
                    ttb: page_table.ttb(),
                    deferred: KVec::new(),
                    gens: KVec::new(),
                    epoch: 0,
                    gen_closed: false,
                    unmap_work: Some(unmap_work),
                    bind_seq: 0,
                    closed: false,
                },
                "VmBinding",
            ),
            GFP_KERNEL,
        )?;

        let unique_gpuvm = gpuvm::GpuVm::new::<Error, _>(
            c"Asahi::GpuVm",
            &dev,
            &*dummy_obj.gem,
            gpuvm_range,
            kernel_range.clone(),
            VmInner {
                dev: dev.clone(),
                is_kernel,
                page_table,
                mm,
                uat_inner,
                binding: binding.clone(),
                id,
            },
        )?;
        let gpuvm = ARef::from(&*unique_gpuvm);

        Ok(Vm {
            dev: dev.as_ref().as_ref().into(),
            id,
            is_kernel,
            gpuvm,
            dummy_obj: dummy_obj.gem.clone(),
            binding,
            client: None,
            kernel_range,
        })
    }

    /// The range the kernel allocates from in this VM: a user VM's kernel
    /// range, which user VAs passed to the hardware must stay out of.
    pub(crate) fn kernel_range(&self) -> Range<u64> {
        self.kernel_range.clone()
    }

    /// Get the translation table base for this Vm
    fn ttb(&self) -> u64 {
        self.binding.lock().ttb
    }

    /// Map a GEM object (using its `SGTable`) into this Vm at a free address in a given range.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn map_in_range(
        &self,
        gem: &gem::Object,
        object_range: Range<usize>,
        alignment: u64,
        range: Range<u64>,
        prot: Prot,
        guard: bool,
    ) -> Result<KernelMapping> {
        let size = object_range.range();
        // A client picks the size (a timestamp buffer's): one that never fits
        // is refused before its pages are taken and the VM is locked.
        let need = (size + if guard { UAT_PGSZ } else { 0 }) as u64;
        if need > range.range() {
            return Err(ENOSPC);
        }

        // TODO: hack, populate the GEM object sg table first
        {
            // SAFETY: `dev` does not outlive this block. The Vm is mapped from the
            // probe, and from ioctls and jobs under the DRM device's registration
            // guard, while the GPU is bound. FIXME: not proven for every growth of
            // a kernel heap.
            let dev = unsafe { self.dev.as_bound() };
            let _sgt = gem.sg_table(dev)?;
        }
        // Before `vm_bo`, so dropped after it on every way out: a `vm_bo` whose map fails goes on
        // the VM's cleanup list, where it holds the VM.
        let owner = MappingOwner(self.gpuvm.clone());
        let vm_bo = self.gpuvm.obtain(
            gem,
            pin_init!(VmBoData { segments <- new_mutex!(None), last_bind: AtomicU64::new(0) }),
        )?;

        self.keep_segments(gem, &vm_bo)?;

        // SAFETY: no UniqueRefGpuVm exists: Vm::new() drops the one GpuVm::new()
        // returns.
        let mut vm = unsafe { self.gpuvm.resv_lock() };
        let inner = vm.unique_gpuvm.data();

        let uat_inner = inner.uat_inner.clone();
        let ret = inner.mm.insert_node_in_range(
            KernelMappingInner {
                bo: Some(vm_bo),
                _gem: Some(gem.into()),
                uat_inner,
                prot,
                offset: object_range.start,
                mapped_size: size,
            },
            need,
            alignment,
            0,
            range.start,
            range.end,
            mm::InsertMode::Best,
        );
        core::mem::drop(vm);
        self.map_node(owner, ret?)
    }

    /// Gets a GEM object's pages and maps them for the device, as mapping it
    /// into this Vm would first.
    pub(crate) fn populate(&self, gem: &gem::Object) -> Result {
        // SAFETY: as in map_in_range().
        let dev = unsafe { self.dev.as_bound() };
        gem.sg_table(dev).map(|_| ())
    }

    /// Map a GEM object into this Vm at a specific address.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn map_at(
        &self,
        addr: u64,
        size: usize,
        gem: &gem::Object,
        prot: Prot,
        guard: bool,
    ) -> Result<KernelMapping> {
        // TODO: hack, populate the GEM object sg table first
        {
            // SAFETY: as in map_in_range().
            let dev = unsafe { self.dev.as_bound() };
            let _sgt = gem.sg_table(dev)?;
        }
        // Before `vm_bo`, so dropped after it on every way out: a `vm_bo` whose map fails goes on
        // the VM's cleanup list, where it holds the VM.
        let owner = MappingOwner(self.gpuvm.clone());
        let vm_bo = self.gpuvm.obtain(
            gem,
            pin_init!(VmBoData { segments <- new_mutex!(None), last_bind: AtomicU64::new(0) }),
        )?;

        self.keep_segments(gem, &vm_bo)?;

        // SAFETY: as in map_in_range().
        let mut vm = unsafe { self.gpuvm.resv_lock() };
        let inner = vm.unique_gpuvm.data();

        let uat_inner = inner.uat_inner.clone();
        let ret = inner.mm.reserve_node(
            KernelMappingInner {
                bo: Some(vm_bo),
                _gem: Some(gem.into()),
                uat_inner,
                prot,
                offset: 0,
                mapped_size: size,
            },
            addr,
            (size + if guard { UAT_PGSZ } else { 0 }) as u64, // Add guard page
            0,
        );
        core::mem::drop(vm);
        self.map_node(owner, ret?)
    }

    /// Keeps the segments of a GEM object's pages with its `vm_bo`, for `VmInner::map_node()`.
    fn keep_segments(&self, gem: &gem::Object, vm_bo: &gpuvm::GpuVmBo<VmInner>) -> Result {
        if vm_bo.data().segments.lock().is_none() {
            // SAFETY: as in map_in_range().
            let dev = unsafe { self.dev.as_bound() };
            let segments = prefetch_sgt_segments(dev, gem)?;
            vm_bo.data().segments.lock().get_or_insert(segments);
        }
        Ok(())
    }

    /// Maps the address range that `node` holds; if it fails, `node` goes before `owner`.
    fn map_node(
        &self,
        owner: MappingOwner,
        node: mm::Node<(), KernelMappingInner>,
    ) -> Result<KernelMapping> {
        self.make_tables(node.start()..node.start() + node.mapped_size as u64)?;
        // SAFETY: as in map_in_range().
        let mut vm = unsafe { self.gpuvm.resv_lock() };
        let ret = vm.unique_gpuvm.data().map_node(&node, node.prot);
        core::mem::drop(vm);
        ret?;
        Ok(KernelMapping(node, owner))
    }

    /// Makes the page tables that a map of `range` needs, before it takes the lock it writes its
    /// entries under. A client's are charged to its cgroup: over that one's `memory.high` each 128
    /// tables sleep for up to 2 s, and whoever wants the lock would wait for it.
    ///
    /// A table goes only with the Vm, so the map finds them all, and leaves them to the next one
    /// if it fails.
    pub(crate) fn make_tables(&self, range: Range<u64>) -> Result {
        // SAFETY: as in map_in_range().
        let lock = || unsafe { self.gpuvm.resv_lock() };
        let missing = lock()
            .unique_gpuvm
            .data()
            .page_table
            .missing_tables(range.clone());
        let (count, mut new) = missing?;
        if count == 0 {
            return Ok(());
        }
        new.fill(count)?;
        // Another map may have linked some meanwhile. Ours then go once the lock is let go.
        let ret = lock()
            .unique_gpuvm
            .data()
            .page_table
            .alloc_pages(range, &mut new);
        ret
    }

    /// Map a range of a GEM object into this Vm using GPUVM.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn bind_object<'drm>(
        &self,
        device: &'drm AsahiDrmDevice<Registered>,
        gem: &gem::Object,
        addr: u64,
        size: u64,
        offset: u64,
        prot: Prot,
        single_page: bool,
    ) -> Result {
        // TODO: hack, populate the GEM object sg table first
        {
            // SAFETY: `device` is this ioctl's registered DRM device, so its parent,
            // the GPU, is bound for this call; `dev` does not outlive this block.
            let dev = unsafe { self.dev.as_bound() };
            let _sgt = gem.sg_table(dev)?;
        }
        let vm_bo = self.gpuvm.obtain(
            gem,
            pin_init!(VmBoData { segments <- new_mutex!(None), last_bind: AtomicU64::new(0) }),
        )?;

        let mut resources = VmOpResources {
            preallocated_gpuvas: [
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
                Some(GpuVaAlloc::<VmInner>::new(GFP_KERNEL_ACCOUNT)?),
            ],
        };

        // Mapping needs a complete context
        let mut ctx = StepContext::new(Some(device.as_ref().as_ref()), prot, &mut resources)?;

        self.make_tables(addr..(addr + size))?;

        // SAFETY: no UniqueRefGpuVm exists: Vm::new() drops the one GpuVm::new()
        // returns.
        let mut vm_exec = unsafe {
            self.gpuvm.exec_lock(/*Some(&gem)*/ None, false)?
        };
        // Under the exec lock: a close before it fails the bind, one after
        // it unmaps the range only once the bind has mapped (the immediate
        // unmap takes this lock; a held-back one runs later).
        if self.binding.lock().closed {
            return Err(ENOENT);
        }
        let inner = vm_exec.unique_gpuvm.data();

        if (addr | size | offset) & (UAT_PGMSK as u64) != 0 {
            dev_err!(
                inner.dev.as_ref(),
                "MMU: Map step {:#x} [{:#x}] -> {:#x} is not page-aligned\n",
                offset,
                size,
                addr
            );
            return Err(EINVAL);
        }

        let (flags, gem_range) = if single_page {
            ((GpuVaFlag::REPEAT).into(), UAT_PGSZ as u32)
        } else {
            (GpuVaFlags::empty(), 0u32)
        };
        let _gem_range = 0u32;

        mod_dev_dbg!(
            inner.dev,
            "MMU: sm_map: {:#x} [{:#x}] -> {:#x}\n",
            offset,
            size,
            addr
        );

        let req = OpMapRequest {
            addr,
            range: size,
            gem_offset: offset,
            gem_range,
            vm_bo: &vm_bo,
            context: &mut ctx,
            flags,
        };
        let ret = vm_exec.unique_gpuvm.sm_map(req);
        // Under the exec lock: a failed map can leave unmapped ranges gathered.
        ctx.flush_tlb();
        ret
    }

    /// Add a direct MMIO mapping to this Vm at a free address.
    pub(crate) fn map_io(
        &self,
        dev: &device::Device,
        iova: u64,
        phys: usize,
        size: usize,
        prot: Prot,
    ) -> Result<KernelMapping> {
        if (iova as usize | phys | size) & UAT_PGMSK != 0 {
            dev_err!(
                dev,
                "MMU: KernelMapping {:#x}:{:#x} -> {:#x} is not page-aligned\n",
                phys,
                size,
                iova
            );
            return Err(EINVAL);
        }

        dev_info!(dev, "MMU: IO map: {:#x}:{:#x} -> {:#x}\n", phys, size, iova);

        let range = iova..(iova + size as u64);
        self.make_tables(range.clone())?;

        // SAFETY: no UniqueRefGpuVm exists: Vm::new() drops the one GpuVm::new()
        // returns.
        let mut vm = unsafe { self.gpuvm.resv_lock() };
        let inner = vm.unique_gpuvm.data();
        let uat_inner = inner.uat_inner.clone();
        let ret = inner.mm.reserve_node(
            KernelMappingInner {
                bo: None,
                _gem: None,
                uat_inner,
                prot,
                offset: 0,
                mapped_size: size,
            },
            iova,
            size as u64,
            0,
        );
        let ret = ret.and_then(|node| {
            inner
                .page_table
                .map_pages(range, phys as PhysicalAddr, prot, false)
                .map(|()| node)
        });
        core::mem::drop(vm);
        Ok(KernelMapping(ret?, MappingOwner(self.gpuvm.clone())))
    }

    /// Unmap everything in an address range. `flags` are for the GPUVAs a
    /// split keeps: a client's request is charged for them; a teardown, which
    /// splits nothing and must not fail at a cgroup's limit, is not.
    pub(crate) fn unmap_range<'drm>(
        &self,
        dev: Option<&'drm device::Device<Bound>>,
        iova: u64,
        size: u64,
        flags: Flags,
    ) -> Result {
        // Unmapping a range can only do a single split, so just preallocate
        // two GPUVAs.
        let mut resources = VmOpResources {
            preallocated_gpuvas: [
                Some(GpuVaAlloc::<VmInner>::new(flags)?),
                Some(GpuVaAlloc::<VmInner>::new(flags)?),
                None,
            ],
        };
        let mut ctx = StepContext::new(dev, Prot::default(), &mut resources)?;

        // SAFETY: no UniqueRefGpuVm exists: Vm::new() drops the one GpuVm::new()
        // returns.
        let mut vm_exec = unsafe { self.gpuvm.exec_lock(None, false)? };

        mod_dev_dbg!(self.dev, "MMU: sm_unmap: {:#x}:{:#x}\n", iova, size);
        let ret = vm_exec.unique_gpuvm.sm_unmap(iova, size, &mut ctx);
        // Under the exec lock, so before the range can be mapped again.
        ctx.flush_tlb();
        ret
    }

    /// Drop a bo's mappings, unless it was mapped again after `closed`, the Vm's
    /// `bind_seq` at its handle's close.
    fn drop_mappings_since(&self, gem: &gem::Object, closed: u64) -> Result {
        // Removing whole mappings only does unmaps, so no preallocated VAs
        let mut resources = VmOpResources {
            preallocated_gpuvas: [None, None, None],
        };
        let mut ctx = StepContext::new(None, Prot::default(), &mut resources)?;

        // SAFETY: no UniqueRefGpuVm exists: Vm::new() drops the one GpuVm::new()
        // returns.
        let mut vm_exec = unsafe { self.gpuvm.exec_lock(None, false)? };

        if let Some(bo) = vm_exec.unique_gpuvm.find_bo(gem) {
            if bo.data().last_bind.load(Ordering::Relaxed) > closed {
                mod_dev_dbg!(self.dev, "MMU: a closed bo mapped again, kept\n");
                core::mem::drop(vm_exec);
                core::mem::drop(bo);
                return Ok(());
            }
            mod_dev_dbg!(self.dev, "MMU: bo_unmap\n");
            let ret = vm_exec.unique_gpuvm.bo_unmap(&mut ctx, &bo);
            // Under the exec lock, so before the ranges can be mapped again.
            ctx.flush_tlb();
            ret?;
            mod_dev_dbg!(self.dev, "MMU: bo_unmap done\n");
            // We need to drop the exec_lock first, then the GpuVmBo since that will take the lock itself.
            core::mem::drop(vm_exec);
            core::mem::drop(bo);
        }
        Ok(())
    }

    /// Drop the mappings of a GEM object whose handle was closed: now if no
    /// job runs in this Vm, else when the last one's binding drops.
    pub(crate) fn drop_mappings_when_idle(&self, gem: &gem::Object) -> Result {
        // A bo with no mapping in this Vm has nothing to hold back: a client
        // whose VA ran out creates and closes unmapped objects in a loop, and
        // each held back filled one generation's list until its krealloc
        // failed (GravityMark, #713, 2026-11-24: 1.3M closes, no job bound
        // in between)
        // The close's count first: a map between it and the unmap (the
        // object imported again) is newer, so kept, now or when deferred
        let closed = self.binding.lock().bind_seq;
        if !self.maps(gem)? {
            return Ok(());
        }
        if self.defer(|| DeferredUnmap::Bo(ARef::from(gem), closed))? {
            return Ok(());
        }
        let ret = self.drop_mappings_since(gem, closed);
        // The mappings' `GpuVmBo` holds the object, and its pages, until this
        self.bo_deferred_cleanup();
        ret
    }

    /// Whether `gem` has a mapping in this Vm, under the exec lock an unmap
    /// takes.
    fn maps(&self, gem: &gem::Object) -> Result<bool> {
        // SAFETY: no UniqueRefGpuVm exists: Vm::new() drops the one GpuVm::new()
        // returns.
        let mut vm_exec = unsafe { self.gpuvm.exec_lock(None, false)? };
        let bo = vm_exec.unique_gpuvm.find_bo(gem);
        // The exec lock first: the GpuVmBo's drop takes it itself
        core::mem::drop(vm_exec);
        Ok(bo.is_some())
    }

    /// Closes the Vm to binds, before its client's unmaps: a bind that cloned
    /// it from the file's list before its removal would otherwise map after
    /// them, a mapping no one unmaps, holding its object.
    pub(crate) fn close(&self) {
        self.binding.lock().closed = true;
    }

    /// Unmap an address range of a destroyed user Vm: now if no job runs in
    /// it, else when the last one's binding drops.
    pub(crate) fn unmap_range_when_idle(&self, iova: u64, size: u64) -> Result {
        if self.defer(|| DeferredUnmap::Range(iova, size))? {
            return Ok(());
        }
        self.unmap_range(None, iova, size, GFP_KERNEL)
    }

    /// Queue an unmap if a job runs in this Vm; true if queued. It waits for the
    /// jobs bound so far (the newest generation and older), not for later ones.
    fn defer(&self, op: impl FnOnce() -> DeferredUnmap) -> Result<bool> {
        let mut binding = self.binding.lock();
        if binding.active_users == 0 {
            return Ok(false);
        }
        let epoch = binding.epoch;
        // One list a generation: a ready generation leaves the front whole, so
        // draining costs nothing per unmap however many a burst of closes
        // holds back (one flat list drained from its front shifted the rest
        // at each unmap: GravityMark's closes outran it until its 64 MiB
        // krealloc failed, #711, 2026-11-24)
        match binding.deferred.last_mut() {
            Some((g, ops)) if *g == epoch => ops.push(op(), GFP_KERNEL)?,
            _ => {
                let mut ops = KVec::new();
                ops.push(op(), GFP_KERNEL)?;
                binding.deferred.push((epoch, ops), GFP_KERNEL)?;
            }
        }
        binding.gen_closed = true;
        Ok(true)
    }

    /// Do the held-back unmaps whose jobs have retired, oldest generation
    /// first, each generation's taken from the list under the binding lock and
    /// run without it.
    fn run_deferred(&self, work: Pin<KBox<DeferredUnmapWork>>) {
        let mut work = Some(work);
        loop {
            let ops = {
                let mut binding = self.binding.lock();
                let ops = if binding.deferred_ready() {
                    binding.deferred.remove(0).ok().map(|(_, ops)| ops)
                } else {
                    None
                };
                match ops {
                    Some(ops) => ops,
                    None => {
                        // Back in place under the lock that found nothing to
                        // run, so a drop that finds an unmap ready takes it
                        binding.unmap_work = work.take();
                        break;
                    }
                }
            };
            for op in ops.iter() {
                let ret = match op {
                    DeferredUnmap::Bo(gem, closed) => self.drop_mappings_since(gem, *closed),
                    DeferredUnmap::Range(iova, size) => {
                        self.unmap_range(None, *iova, *size, GFP_KERNEL)
                    }
                };
                if ret.is_err() {
                    pr_err!("Vm: a deferred unmap failed\n");
                }
            }
        }
        self.bo_deferred_cleanup();
    }

    /// Returns the dummy GEM object used to hold the shared DMA reservation locks
    pub(crate) fn get_resv_obj(&self) -> ARef<gem::Object> {
        self.dummy_obj.clone()
    }

    /// Check whether an object is external to this GpuVm
    pub(crate) fn is_extobj(&self, gem: &gem::Object) -> bool {
        self.gpuvm.is_extobj(gem)
    }

    /// Perform deferred cleanup for this GpuVm
    pub(crate) fn bo_deferred_cleanup(&self) {
        self.gpuvm.deferred_cleanup()
    }
}

impl Drop for VmInner {
    fn drop(&mut self) {
        let mut binding = self.binding.lock();
        assert_eq!(binding.active_users, 0);

        mod_pr_debug!(
            "VmInner::Drop [{}]: bind_token={:?}\n",
            self.id,
            binding.bind_token
        );

        // Make sure this VM is not mapped to a TTB if it was
        if let Some(token) = binding.bind_token.take() {
            let idx = (token.last_slot() as usize) + UAT_USER_CTX_START;
            let ttb = self.ttb() | TTBR_VALID | (idx as u64) << TTBR_ASID_SHIFT;

            let uat_inner = self.uat_inner.lock();
            uat_inner.handoff().lock();
            let handoff_cur = uat_inner.handoff().current_slot();
            let ttb_cur = uat_inner.ttbs()[idx].ttb0.load(Ordering::SeqCst);
            let inval = ttb_cur == ttb;
            if inval {
                if handoff_cur == Some(idx as u32) {
                    pr_err!(
                        "VmInner::drop owning slot {}, but it is currently in use by the ASC?\n",
                        idx
                    );
                }
                uat_inner.ttba_clear(&self.dev, idx);
            }
            uat_inner.handoff().unlock();
            core::mem::drop(uat_inner);

            // In principle we dropped all the KernelMappings already, but we might as
            // well play it safe and invalidate the whole ASID.
            if inval {
                mod_pr_debug!(
                    "VmInner::Drop [{}]: need inval for ASID {:#x}\n",
                    self.id,
                    idx
                );
                mem::tlbi_asid(idx as u8);
                mem::sync();
            }
        }
    }
}

impl Uat {
    /// Map a bootloader-preallocated memory region
    fn map_region(
        dev: &device::Device,
        name: &CStr,
        size: usize,
        cached: bool,
    ) -> Result<UatRegion> {
        let of_node = dev.of_node().ok_or(EINVAL)?;
        let res = of_node.reserved_mem_region_to_resource_byname(name)?;
        let base = res.start();
        let res_size = res.size().try_into()?;

        if size > res_size {
            dev_err!(
                dev,
                "Region {} is too small (expected {}, got {})\n",
                name,
                size,
                res_size
            );
            return Err(ENOMEM);
        }

        let flags = if cached {
            io::mem::MemFlag::WB
        } else {
            io::mem::MemFlag::WC
        };

        // SAFETY: The safety of this operation hinges on the correctness of
        // much of this file and also the `pgtable` module, so it is difficult
        // to prove in a single safety comment. Such is life with raw GPU
        // page table management...
        let map = unsafe { io::mem::Mem::try_new(res, flags.into()) }.inspect_err(|_| {
            dev_err!(dev, "Failed to remap {} mem resource\n", name);
        })?;

        Ok(UatRegion { base, map })
    }

    /// G15: prepares the UAT regions before the firmware starts. The
    /// page-table root and the shared L2 get a clean slate (they outlive a
    /// boot in RAM; the firmware links the L2 into its root as it finds it,
    /// 27.3 `__rtk_mmu_set_shared_region` `0xfffffc0000054630`), and no CPU
    /// cache line of any region survives: the firmware writes its boot
    /// tables there with its MMU off, and a stale or dirty CPU line would
    /// hide or overwrite them.
    pub(crate) fn prepare_regions(dev: &device::Device) -> Result {
        let of_node = dev.of_node().ok_or(EINVAL)?;
        for name in [c"handoff", c"shared-l2", c"pagetables", c"ttbs"] {
            let res = of_node.reserved_mem_region_to_resource_byname(name)?;
            let size: usize = res.size().try_into()?;
            let rgn = Self::map_region(dev, name, size, true)?;
            let clear = match name {
                n if n == c"pagetables" => UAT_PGSZ.min(size),
                n if n == c"shared-l2" => size,
                _ => 0,
            };
            // SAFETY: `clear` is at most the region's size, all of it mapped.
            unsafe { core::ptr::write_bytes(rgn.map.ptr(), 0, clear) };
            mem::dc_civac(rgn.map.ptr().cast_const(), size);
        }
        Ok(())
    }

    /// Returns a reference to the global kernel (upper half) `Vm`
    pub(crate) fn kernel_vm(&self) -> &Vm {
        &self.kernel_vm
    }

    /// Returns a reference to the local kernel (lower half) `Vm`
    pub(crate) fn kernel_lower_vm(&self) -> &Vm {
        &self.kernel_lower_vm
    }

    /// Returns the base physical address of the TTBAT region.
    pub(crate) fn ttb_base(&self) -> u64 {
        let inner = self.inner.lock();

        inner.ttbs_rgn.base
    }

    /// Binds a `Vm` to a slot, preferring the last used one. With every slot held by a VM with
    /// jobs, it waits for one, `wait_ms` at most if given, then fails with `EBUSY`.
    pub(crate) fn bind(&self, vm: &Vm, wait_ms: Option<u32>) -> Result<VmBind> {
        // Once a try found no slot: those returned before the next one, and the jiffies left.
        let mut wait = None;
        let (mut binding, epoch) = loop {
            let mut binding = vm.binding.lock();
            let epoch = binding.join_gen()?;
            let Err(e) = self.bind_slot(vm, &mut binding) else {
                break (binding, epoch);
            };
            binding.leave_gen(epoch);
            // The wait is interruptible, but one for the VM's lock is not: it is dropped first.
            core::mem::drop(binding);
            if e != EBUSY {
                return Err(e);
            }
            wait = Some(match wait {
                None => {
                    let left = match wait_ms {
                        Some(ms) => kernel::time::msecs_to_jiffies(ms),
                        None => kernel::time::Jiffies::MAX,
                    };
                    (self.slots.freed(), left)
                }
                Some((seen, left)) => self.slots.wait_free(seen, left)?,
            });
        };

        binding.active_users += 1;

        let slot = binding.binding.as_ref().unwrap().slot() + UAT_USER_CTX_START as u32;
        mod_pr_debug!("MMU: slot {} active users {}\n", slot, binding.active_users);
        Ok(VmBind(vm.clone(), slot, epoch))
    }

    /// Give `vm` a slot unless it has one: `EBUSY` if none is free.
    fn bind_slot(&self, vm: &Vm, binding: &mut VmBinding) -> Result {
        if binding.binding.is_none() {
            assert_eq!(binding.active_users, 0);

            let isolation = module_parameters::robust_isolation.value() != 0;

            self.slots.set_limit(if isolation {
                NonZeroUsize::new(1)
            } else {
                None
            });

            let slot = self.slots.try_get(binding.bind_token)?;
            if slot.changed() {
                mod_pr_debug!("Vm Bind [{}]: bind_token={:?}\n", vm.id, slot.token(),);
                let idx = (slot.slot() as usize) + UAT_USER_CTX_START;
                let ttb = binding.ttb | TTBR_VALID | (idx as u64) << TTBR_ASID_SHIFT;

                let uat_inner = self.inner.lock();

                let ttb1 = if uat_inner.map_kernel_to_user {
                    uat_inner.kernel_ttb1 | TTBR_VALID | (idx as u64) << TTBR_ASID_SHIFT
                } else {
                    0
                };

                let ttbs = uat_inner.ttbs();
                uat_inner.handoff().lock();
                if uat_inner.handoff().current_slot() == Some(idx as u32) {
                    pr_err!(
                        "Vm::bind to slot {}, but it is currently in use by the ASC?\n",
                        idx
                    );
                }
                uat_inner.ttba_clear(&self.dev, idx);
                ttbs[idx].ttb0.store(ttb, Ordering::Release);
                ttbs[idx].ttb1.store(ttb1, Ordering::Release);
                uat_inner.handoff().unlock();

                // Make sure all TLB entries from the previous owner of this ASID are gone,
                // before its drop can take the lock: that one frees its page tables with no
                // flush of its own once it finds another's TTB here.
                mem::tlbi_asid(idx as u8);
                mem::sync();
                core::mem::drop(uat_inner);
            }

            binding.bind_token = Some(slot.token());
            binding.binding = Some(slot);
        }
        Ok(())
    }

    /// Creates a new `Vm` linked to this UAT, for the process `owner` or the kernel's own use.
    pub(crate) fn new_vm(
        &self,
        id: u64,
        kernel_range: Range<u64>,
        owner: Option<ARef<Mm>>,
    ) -> Result<Vm> {
        Vm::new(
            self.dev.clone(),
            self.inner.clone(),
            kernel_range,
            self.cfg,
            self.fw_tables.clone(),
            false,
            id,
            owner,
        )
    }

    /// Creates the reference-counted inner data for a new `Uat` instance.
    #[inline(never)]
    fn make_inner(dev: driver::AsahiDevice) -> Result<Arc<UatInner>> {
        let handoff_rgn = Self::map_region(dev.as_ref().as_ref(), c"handoff", HANDOFF_SIZE, true)?;
        let ttbs_rgn = Self::map_region(dev.as_ref().as_ref(), c"ttbs", SLOTS_SIZE, true)?;

        // SAFETY: The Handoff struct layout matches the firmware's view of memory at this address,
        // and the region is at least large enough per the size specified above.
        let handoff = unsafe { handoff_rgn.map.ptr().cast::<Handoff>().as_ref_unchecked() };

        dev_info!(dev.as_ref(), "MMU: Initializing kernel page table\n");

        Arc::pin_init(
            try_pin_init!(UatInner {
                handoff_flush <- pin_init::pin_init_array_from_fn(|i| {
                    new_mutex!(HandoffFlush(&handoff.flush[i]), "handoff_flush")
                }),
                shared <- new_mutex!(
                    UatShared {
                        kernel_ttb1: 0,
                        map_kernel_to_user: false,
                        g15: false,
                        handoff_rgn,
                        ttbs_rgn,
                    },
                    "uat_shared"
                ),
            }),
            GFP_KERNEL,
        )
    }

    /// Creates a new `Uat` instance given the relevant hardware config, and
    /// the firmware's handoff magic `ppl_magic` (`PPL_MAGIC`, 27.2:
    /// `PPL_MAGIC_272`).
    ///
    /// Not versioned: with two firmware versions the versions macro would
    /// emit it twice under one name, and its only version gate was M1/M2's
    /// (`G != G15`), which no instantiated version takes.
    #[inline(never)]
    pub(crate) fn new(
        dev: driver::AsahiDevice,
        cfg: &'static hw::HwConfig,
        map_kernel_to_user: bool,
        ppl_magic: u64,
    ) -> Result<Self> {
        dev_info!(dev.as_ref(), "MMU: Initializing...\n");

        let inner = Self::make_inner(dev.clone())?;

        let of_node = dev.as_ref().as_ref().of_node().ok_or(EINVAL)?;
        let res = of_node.reserved_mem_region_to_resource_byname(c_str!("pagetables"))?;
        let ttb1 = res.start();
        let ttb1size: usize = res.size().try_into()?;
        let l2 = of_node.reserved_mem_region_to_resource_byname(c_str!("shared-l2"))?;

        if ttb1size < PAGETABLES_SIZE {
            dev_err!(dev.as_ref(), "MMU: Pagetables region is too small\n");
            return Err(ENOMEM);
        }

        dev_info!(dev.as_ref(), "MMU: Creating kernel page tables\n");
        let fw_tables = [ttb1..ttb1 + res.size(), l2.start()..l2.start() + l2.size()];
        let kernel_lower_vm = Vm::new(
            dev.clone(),
            inner.clone(),
            IOVA_USER_RANGE,
            cfg,
            fw_tables.clone(),
            false,
            1,
            None,
        )?;
        let kernel_vm = Vm::new(
            dev.clone(),
            inner.clone(),
            IOVA_KERN_RANGE,
            cfg,
            fw_tables.clone(),
            true,
            0,
            None,
        )?;

        dev_info!(dev.as_ref(), "MMU: Kernel page tables created\n");

        let ttb0 = kernel_lower_vm.ttb();

        let uat = Self {
            dev: dev.clone(),
            cfg,
            kernel_vm,
            kernel_lower_vm,
            fw_tables,
            inner,
            slots: slotalloc::SlotAllocator::new(
                UAT_USER_CTX as u32,
                (),
                |_inner, _slot| Some(SlotInner()),
                c_str!("Uat::SlotAllocator"),
                static_lock_class!(),
                static_lock_class!(),
            )?,
        };

        let mut inner = uat.inner.lock();

        inner.map_kernel_to_user = map_kernel_to_user;
        inner.kernel_ttb1 = ttb1;
        inner.g15 = cfg.gpu_gen == hw::GpuGen::G15;

        inner.handoff().init(ppl_magic)?;

        dev_info!(dev.as_ref(), "MMU: Initializing TTBs\n");

        inner.handoff().lock();

        let ttbs = inner.ttbs();

        // G15: the GPU indexes the GPTBAT per context (GPTBAT[ctx] = the
        // {ttb0, ttb1} TTBA pair), and a job's fetch runs in the job's own
        // context. Map every slot to the kernel GART so that a fetch of a
        // kernel buffer resolves in any context; Uat::bind overwrites a slot
        // when a user context is bound. With `asahi.g15_own_tables` the lower
        // half holds what only context 0 is to reach, macOS's kernel task: it
        // is in slot 0 alone, and a unit that asks in another context faults
        // at once, not when that slot gets its first VM.
        let own_tables = module_parameters::g15_own_tables.value() != 0;
        for (idx, ctx) in ttbs.iter().enumerate() {
            let ttba = TTBR_VALID | (idx as u64) << TTBR_ASID_SHIFT;
            let lower = if idx == 0 || !own_tables {
                ttb0 | ttba
            } else {
                0
            };
            ctx.ttb0.store(lower, Ordering::SeqCst);
            ctx.ttb1.store(ttb1 | ttba, Ordering::SeqCst);
        }

        inner.handoff().unlock();

        core::mem::drop(inner);

        dev_info!(dev.as_ref(), "MMU: initialized\n");

        Ok(uat)
    }
}

impl Drop for Uat {
    fn drop(&mut self) {
        // `Uat::new` put the lower kernel VM's root in the slots, and it is
        // freed after this: no slot leads to it, nor to a client's, any more.
        // ttb1 is the firmware's own root, which stays. No handoff lock: the
        // firmware may be dead with its half held.
        let inner = self.inner.lock();
        for ctx in inner.ttbs() {
            ctx.ttb0.store(0, Ordering::SeqCst);
        }
        // Make sure we flush the TLBs, before the lock goes: a VM that closes
        // then finds its slot empty, and frees its root with no flush.
        mem::tlbi_all();
        mem::sync();
    }
}
