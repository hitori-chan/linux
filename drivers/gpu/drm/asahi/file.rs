// SPDX-License-Identifier: GPL-2.0-only OR MIT
#![allow(clippy::unusual_byte_groupings)]

//! File implementation, which represents a single DRM client.
//!
//! This is in charge of managing the resources associated with one GPU client, including an
//! arbitrary number of submission queues and Vm objects, and reporting hardware/driver
//! information to userspace and accepting submissions.

use crate::client::Client;
use crate::debug::*;
use crate::{
    alloc,
    buffer,
    driver::{
        self,
        AsahiDrmDevice, //
    },
    gem,
    hw,
    mmu,
    module_parameters,
    queue,
    util::{
        align,
        align_down,
        gcd,
        AnyBitPattern,
        RangeExt,
        Reader, //
    }, //
};
use core::mem::MaybeUninit;
use core::ops::Deref;
use core::ops::Range;
use core::ptr::addr_of_mut;
use kernel::bindings;
use kernel::dma_fence::RawDmaFence;
use kernel::drm::gem::BaseObject;
use kernel::drm::Registered;
use kernel::error::code::*;
use kernel::new_mutex;
use kernel::prelude::*;
use kernel::sync::{
    Arc,
    Mutex, //
};
use kernel::time::NSEC_PER_SEC;
use kernel::uaccess::{
    UserPtr,
    UserSlice, //
};
use kernel::{
    dma_fence,
    drm,
    io::Io,
    uapi,
    xarray, //
};

const DEBUG_CLASS: DebugFlags = DebugFlags::File;

pub(crate) const MAX_COMMANDS_PER_SUBMISSION: u32 = 64;

/// The most sync objects and command-buffer bytes a submission takes, far past
/// any real one's. Each count sizes a `kmalloc`, which warns past
/// `KMALLOC_MAX_SIZE` instead of only failing.
const MAX_SYNCS_PER_SUBMISSION: u32 = 4096;
const MAX_CMDBUF_SIZE: u32 = 1 << 20;

/// A client instance of an `mmu::Vm` address space.
struct Vm {
    ualloc: Arc<Mutex<alloc::DefaultAllocator>>,
    ualloc_priv: Arc<Mutex<alloc::DefaultAllocator>>,
    vm: mmu::Vm,
    kernel_range: Range<u64>,
    _dummy_mapping: mmu::KernelMapping,
}

impl Drop for Vm {
    fn drop(&mut self) {
        // When the user Vm is dropped, unmap everything in the user range
        let left_range = VM_USER_RANGE.start..self.kernel_range.start;
        let right_range = self.kernel_range.end..VM_USER_RANGE.end;
        self.vm.close();

        // Jobs may still run in it (a queue torn down after its timeout): the
        // unmaps then wait for them (`mmu::Vm::unmap_range_when_idle`).
        if !left_range.is_empty()
            && self
                .vm
                .unmap_range_when_idle(left_range.start, left_range.range())
                .is_err()
        {
            pr_err!("Vm::Drop: vm.unmap_range() failed\n");
        }
        if !right_range.is_empty()
            && self
                .vm
                .unmap_range_when_idle(right_range.start, right_range.range())
                .is_err()
        {
            pr_err!("Vm::Drop: vm.unmap_range() failed\n");
        }

        self.vm.bo_deferred_cleanup();
    }
}

/// Sync object from userspace.
pub(crate) struct SyncItem {
    pub(crate) syncobj: drm::syncobj::SyncObj,
    pub(crate) fence: Option<dma_fence::Fence>,
    pub(crate) chain_fence: Option<dma_fence::FenceChain>,
    pub(crate) timeline_value: u64,
}

impl SyncItem {
    fn parse_one(file: &DrmFile, data: uapi::drm_asahi_sync, out: bool) -> Result<SyncItem> {
        match data.sync_type {
            uapi::drm_asahi_sync_type_DRM_ASAHI_SYNC_SYNCOBJ => {
                if data.timeline_value != 0 {
                    cls_pr_debug!(Errors, "Non-timeline sync object with a nonzero value\n");
                    return Err(EINVAL);
                }
                let syncobj = drm::syncobj::SyncObj::lookup_handle(file, data.handle)?;

                Ok(SyncItem {
                    fence: if out {
                        None
                    } else {
                        Some(syncobj.fence_get().ok_or_else(|| {
                            cls_pr_debug!(Errors, "Failed to get fence from sync object\n");
                            EINVAL
                        })?)
                    },
                    syncobj,
                    chain_fence: None,
                    timeline_value: data.timeline_value,
                })
            }
            uapi::drm_asahi_sync_type_DRM_ASAHI_SYNC_TIMELINE_SYNCOBJ => {
                let syncobj = drm::syncobj::SyncObj::lookup_handle(file, data.handle)?;
                let fence = if out {
                    None
                } else {
                    syncobj
                        .fence_get()
                        .ok_or_else(|| {
                            cls_pr_debug!(
                                Errors,
                                "Failed to get fence from timeline sync object\n"
                            );
                            EINVAL
                        })?
                        .chain_find_seqno(data.timeline_value)?
                };

                Ok(SyncItem {
                    fence,
                    syncobj,
                    chain_fence: if out {
                        Some(dma_fence::FenceChain::new()?)
                    } else {
                        None
                    },
                    timeline_value: data.timeline_value,
                })
            }
            _ => {
                cls_pr_debug!(Errors, "Invalid sync type {}\n", data.sync_type);
                Err(EINVAL)
            }
        }
    }

    fn parse_array(
        file: &DrmFile,
        ptr: u64,
        in_count: u32,
        out_count: u32,
    ) -> Result<KVec<SyncItem>> {
        // Both counts come from the submit ioctl: a sum past u32 would panic
        // (CONFIG_RUST_OVERFLOW_CHECKS) instead of failing.
        let count = in_count
            .checked_add(out_count)
            .filter(|c| *c <= MAX_SYNCS_PER_SUBMISSION)
            .ok_or(EINVAL)?;
        let mut vec = KVec::with_capacity(count as usize, GFP_KERNEL_ACCOUNT)?;

        const STRIDE: usize = core::mem::size_of::<uapi::drm_asahi_sync>();
        let size = STRIDE * count as usize;

        // We only read this once, so there are no TOCTOU issues.
        let mut reader = UserSlice::new(UserPtr::from_addr(ptr as usize), size).reader();

        for i in 0..count {
            let mut sync: MaybeUninit<uapi::drm_asahi_sync> = MaybeUninit::uninit();

            // SAFETY: The size of `sync` is STRIDE
            reader.read_raw(unsafe {
                core::slice::from_raw_parts_mut(sync.as_mut_ptr().cast::<MaybeUninit<u8>>(), STRIDE)
            })?;

            // SAFETY: All bit patterns in the struct are valid
            let sync = unsafe { sync.assume_init() };

            vec.push(
                SyncItem::parse_one(file, sync, i >= in_count)?,
                GFP_KERNEL_ACCOUNT,
            )?;
        }

        Ok(vec)
    }
}

#[derive(Clone)]
pub(crate) enum Object {
    TimestampBuffer(Arc<mmu::KernelMapping>),
}

/// A queue, and beside its lock, which a submission can hold for long, what it
/// has lost.
#[pin_data]
struct FileQueue {
    lost: Arc<queue::QueueLost>,
    #[pin]
    queue: Mutex<KBox<dyn queue::Queue>>,
}

/// State associated with a client.
// #[pin_data]
pub(crate) struct File {
    id: u64,
    /// The GPU time of the jobs run in this file's VMs (fdinfo), which G15's
    /// retire path counts, and its share of what all clients use: the other
    /// generations have none.
    client: Option<Arc<Client>>,
    // #[pin]
    vms: xarray::XArray<KBox<Vm>>,
    // #[pin]
    queues: xarray::XArray<Arc<FileQueue>>,
    // #[pin]
    objects: xarray::XArray<KBox<Object>>,
}

/// Convenience type alias for our DRM `File` type.
pub(crate) type DrmFile = drm::File<File>;

/// Available VM range for the user
const VM_USER_RANGE: Range<u64> = mmu::IOVA_USER_USABLE_RANGE;

/// Minimum reserved AS for kernel mappings
const VM_KERNEL_MIN_SIZE: u64 = 0x20000000;

impl drm::file::DriverFile for File {
    type Driver = driver::AsahiDrmDriver;

    /// Create a new `File` instance for a fresh client.
    fn open(device: &drm::Device<Self::Driver, Registered>) -> Result<Pin<KBox<Self>>> {
        debug::update_debug_flags();

        device.registration_data_with(|reg_data| {
            let gpu = &reg_data.gpu;
            let id = gpu.ids().file.next();
            let times = gpu.get_dyncfg().id.gpu_gen == hw::GpuGen::G15;

            mod_dev_dbg!(device, "[File {}]: DRM device opened\n", id);
            KBox::pin_init(File::new(id, times), GFP_KERNEL)
        })
    }

    fn as_raw(&self) -> *mut bindings::drm_file {
        todo!()
    }
}

// SAFETY: All bit patterns are valid by construction.
unsafe impl AnyBitPattern for uapi::drm_asahi_gem_bind_op {}

impl File {
    /// fdinfo (`Documentation/gpu/drm-usage-stats.rst`): the GPU time of the
    /// file's retired jobs per engine (the vertex, fragment and compute data
    /// masters, from the firmware's job timestamps; G15 only) and its GEM
    /// memory.
    ///
    /// # Safety
    ///
    /// `p` and `f` are the live printer and file `drm_show_fdinfo` passes.
    pub(crate) unsafe extern "C" fn show_fdinfo(
        p: *mut bindings::drm_printer,
        f: *mut bindings::drm_file,
    ) {
        // SAFETY: `f` is a live file of this driver (the safety contract).
        let file = unsafe { DrmFile::from_raw(f) };
        let ns = file.inner().client.as_ref().map(|c| c.time.ns());
        for (name, t) in ["vertex", "fragment", "compute"]
            .iter()
            .zip(ns.into_iter().flatten())
        {
            let line = fmt!("drm-engine-{name}:\t{t} ns\n");
            // SAFETY: `%pA` prints the `fmt::Arguments` it points to, which
            // outlive the call.
            unsafe {
                bindings::drm_printf(
                    p,
                    c"%pA".as_char_ptr(),
                    core::ptr::from_ref(&line).cast::<core::ffi::c_void>(),
                )
            };
        }
        // SAFETY: as above.
        unsafe { bindings::drm_show_memory_stats(p, f) };
    }

    fn new(id: u64, times: bool) -> impl PinInit<Self, Error> {
        // SAFETY: the closure initializes every field of `slot` in place and
        // returns Ok(()): the client's allocation comes first and the XArray
        // initializers cannot fail, so no path returns an error with `slot`
        // partly initialized.
        unsafe {
            pin_init::pin_init_from_closure(move |slot: *mut Self| {
                // First, so that its failure leaves nothing initialized.
                let client = match times {
                    true => Some(Client::new()?),
                    false => None,
                };
                addr_of_mut!((*slot).client).write(client);

                let raw_vms = addr_of_mut!((*slot).vms);
                xarray::XArray::<KBox<Vm>>::new(xarray::AllocKind::Alloc1).__init(raw_vms)?;

                let raw_queues = addr_of_mut!((*slot).queues);
                xarray::XArray::<Arc<FileQueue>>::new(xarray::AllocKind::Alloc1)
                    .__init(raw_queues)?;

                let raw_objects = addr_of_mut!((*slot).objects);
                xarray::XArray::<KBox<Object>>::new(xarray::AllocKind::Alloc1)
                    .__init(raw_objects)?;

                (*slot).id = id;
                Ok(())
            })
        }
    }

    fn vms(self: Pin<&Self>) -> Pin<&xarray::XArray<KBox<Vm>>> {
        // SAFETY: Structural pinned projection for vms.
        // We never move out of this field.
        unsafe { self.map_unchecked(|s| &s.vms) }
    }

    #[allow(clippy::type_complexity)]
    fn queues(self: Pin<&Self>) -> Pin<&xarray::XArray<Arc<FileQueue>>> {
        // SAFETY: Structural pinned projection for queues.
        // We never move out of this field.
        unsafe { self.map_unchecked(|s| &s.queues) }
    }

    fn objects(self: Pin<&Self>) -> Pin<&xarray::XArray<KBox<Object>>> {
        // SAFETY: Structural pinned projection for objects.
        // We never move out of this field.
        unsafe { self.map_unchecked(|s| &s.objects) }
    }

    /// IOCTL: get_param: Get a driver parameter value.
    pub(crate) fn get_params(
        device: &AsahiDrmDevice,
        reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_get_params,
        file: &DrmFile,
    ) -> Result<u32> {
        mod_dev_dbg!(device, "[File {}]: IOCTL: get_params\n", file.inner().id);

        let gpu = &reg_data.gpu;

        if data.param_group == uapi::DRM_ASAHI_PARAM_GROUP_QUEUE_STATE && data.pad == 0 {
            return Self::queue_state(data, file);
        }
        if data.param_group != 0 || data.pad != 0 {
            cls_pr_debug!(Errors, "get_params: Invalid arguments\n");
            return Err(EINVAL);
        }

        if gpu.is_crashed() {
            return Err(ENODEV);
        }

        let mut params = uapi::drm_asahi_params_global {
            features: 0,

            gpu_generation: gpu.get_dyncfg().id.gpu_gen as u32,
            gpu_variant: gpu.get_dyncfg().id.gpu_variant as u32,
            gpu_revision: gpu.get_dyncfg().id.gpu_rev as u32,
            chip_id: gpu.get_cfg().chip_id,

            num_dies: gpu.get_cfg().num_dies,
            num_clusters_total: gpu.get_dyncfg().id.num_clusters,
            num_cores_per_cluster: gpu.get_dyncfg().id.num_cores,
            core_masks: [0; uapi::DRM_ASAHI_MAX_CLUSTERS as usize],

            vm_start: VM_USER_RANGE.start,
            vm_end: VM_USER_RANGE.end,
            vm_kernel_min_size: VM_KERNEL_MIN_SIZE,

            max_commands_per_submission: MAX_COMMANDS_PER_SUBMISSION,
            max_attachments: crate::microseq::MAX_ATTACHMENTS as u32,
            max_frequency_khz: gpu.get_dyncfg().pwr.max_frequency_khz(),

            command_timestamp_frequency_hz: 1_000_000_000, // User timestamps always in nanoseconds
        };

        for (i, mask) in gpu.get_dyncfg().id.core_masks.iter().enumerate() {
            *(params.core_masks.get_mut(i).ok_or(EIO)?) = (*mask).into();
        }

        if module_parameters::fault_control.value() == 0xb {
            params.features |= u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_SOFT_FAULTS);
        }
        if gpu.get_dyncfg().id.gpu_gen == hw::GpuGen::G15 {
            params.features |= u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_MESH_PAYLOAD);
            params.features |= u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_QUEUE_STATE);
        }
        if crate::gpu::g15_ray_query(gpu.get_dyncfg()) {
            params.features |= u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RAY_QUERY);
            params.features |=
                u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RENDER_RAY_QUERY);
            params.features |= u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_RAY_QUERY_STACK);
        }

        let size = core::mem::size_of::<uapi::drm_asahi_params_global>().min(data.size.try_into()?);

        // We only write to this userptr once, so there are no TOCTOU issues.
        let mut params_writer =
            UserSlice::new(UserPtr::from_addr(data.pointer as usize), size).writer();

        // SAFETY: `size` is at most the sizeof of `params`
        params_writer.write_slice(unsafe {
            core::slice::from_raw_parts((&raw const params).cast::<u8>(), size)
        })?;

        Ok(0)
    }

    /// `DRM_ASAHI_PARAM_GROUP_QUEUE_STATE`: what a queue has lost. A lost GPU's
    /// queues tell it too. It takes no lock that a submission or a recovery holds.
    fn queue_state(data: &uapi::drm_asahi_get_params, file: &DrmFile) -> Result<u32> {
        const SIZE: usize = core::mem::size_of::<uapi::drm_asahi_queue_state>();
        if data.size != SIZE as u64 {
            return Err(EINVAL);
        }
        let ptr = UserPtr::from_addr(data.pointer as usize);
        let (mut reader, mut writer) = UserSlice::new(ptr, SIZE).reader_writer();
        let (queue_id, state) = (reader.read::<u32>()?, reader.read::<u32>()?);
        if state != 0 {
            return Err(EINVAL);
        }
        let lost = file
            .inner()
            .queues()
            .lock()
            .get(queue_id.try_into()?)
            .ok_or(ENOENT)?
            .lost
            .clone();
        writer.write(&queue_id)?;
        writer.write(&lost.get())?;
        Ok(0)
    }

    /// IOCTL: vm_create: Create a new `Vm`.
    pub(crate) fn vm_create(
        device: &AsahiDrmDevice<drm::Registered>,
        reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_vm_create,
        file: &DrmFile,
    ) -> Result<u32> {
        if data.pad != 0 {
            cls_pr_debug!(Errors, "vm_create: Unexpected pad\n");
            return Err(EINVAL);
        }

        let kernel_range = data.kernel_start..data.kernel_end;

        // Validate requested kernel range
        if !VM_USER_RANGE.is_superset(kernel_range.clone())
            || kernel_range.range() < VM_KERNEL_MIN_SIZE
            || kernel_range.start & (mmu::UAT_PGMSK as u64) != 0
            || kernel_range.end & (mmu::UAT_PGMSK as u64) != 0
        {
            cls_pr_debug!(Errors, "vm_create: Invalid kernel range\n");
            return Err(EINVAL);
        }

        // Align to buffer::PAGE_SIZE so the allocators are happy
        let kernel_range = align(kernel_range.start, buffer::PAGE_SIZE as u64)
            ..align_down(kernel_range.end, buffer::PAGE_SIZE as u64);

        let kernel_half_size = align_down(kernel_range.range() >> 1, buffer::PAGE_SIZE as u64);
        let kernel_gpu_range = kernel_range.start..(kernel_range.start + kernel_half_size);
        let kernel_gpufw_range = kernel_gpu_range.end..kernel_range.end;

        let gpu = &reg_data.gpu;
        let file_id = file.inner().id;
        let mut vm = gpu.new_vm(kernel_range.clone())?;
        if let Some(c) = &file.inner().client {
            vm = vm.with_client(c.clone());
        }

        let vm_xa = file.inner().vms();
        let resv = vm_xa.lock().reserve_limit(1..=u32::MAX, GFP_KERNEL)?;
        let id: u32 = resv.index().try_into()?;

        mod_dev_dbg!(device, "[File {} VM {}]: VM Create\n", file_id, id);
        mod_dev_dbg!(
            device,
            "[File {} VM {}]: Creating allocators\n",
            file_id,
            id
        );
        let ualloc = Arc::pin_init(
            new_mutex!(alloc::DefaultAllocator::new(
                device,
                &vm,
                kernel_gpu_range,
                buffer::PAGE_SIZE,
                mmu::PROT_GPU_SHARED_RW,
                512 * 1024,
                true,
                fmt!("File {} VM {} GPU Shared", file_id, id),
                false,
            )?),
            GFP_KERNEL,
        )?;
        let ualloc_priv = Arc::pin_init(
            new_mutex!(alloc::DefaultAllocator::new(
                device,
                &vm,
                kernel_gpufw_range,
                buffer::PAGE_SIZE,
                mmu::PROT_GPU_FW_PRIV_RW,
                64 * 1024,
                true,
                fmt!("File {} VM {} GPU FW Private", file_id, id),
                false,
            )?),
            GFP_KERNEL,
        )?;

        mod_dev_dbg!(
            device,
            "[File {} VM {}]: Creating dummy object\n",
            file_id,
            id
        );
        let mut dummy_obj = gem::new_kernel_object(device, 0x4000)?;
        // TODO: aren't new GEM shmem object zero initialized?
        let obj_size = dummy_obj.size();
        let vmap = dummy_obj.vmap()?;
        for off in 0..obj_size {
            vmap.try_write8(0x0, off)?;
        }
        let dummy_mapping =
            dummy_obj.map_at(&vm, mmu::IOVA_UNK_PAGE, mmu::PROT_GPU_SHARED_RW, true)?;

        mod_dev_dbg!(device, "[File {} VM {}]: VM created\n", file_id, id);
        resv.fill(KBox::new(
            Vm {
                ualloc,
                ualloc_priv,
                vm,
                kernel_range,
                _dummy_mapping: dummy_mapping,
            },
            GFP_KERNEL,
        )?)?;

        data.vm_id = id;

        Ok(0)
    }

    /// IOCTL: vm_destroy: Destroy a `Vm`.
    pub(crate) fn vm_destroy(
        _device: &AsahiDrmDevice<drm::Registered>,
        _reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_vm_destroy,
        file: &DrmFile,
    ) -> Result<u32> {
        if data.pad != 0 {
            cls_pr_debug!(Errors, "vm_destroy: Unexpected pad\n");
            return Err(EINVAL);
        }

        let vm = file.inner().vms().remove(data.vm_id as usize);
        if let Some(vm) = vm {
            vm.vm.bo_deferred_cleanup();
            Ok(0)
        } else {
            Err(ENOENT)
        }
    }

    /// IOCTL: gem_create: Create a new GEM object.
    pub(crate) fn gem_create(
        device: &AsahiDrmDevice,
        _reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_gem_create,
        file: &DrmFile,
    ) -> Result<u32> {
        mod_dev_dbg!(
            device,
            "[File {}]: IOCTL: gem_create size={:#x?}\n",
            file.inner().id,
            data.size
        );

        if data.pad != 0
            || (data.flags
                & !(uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_WRITEBACK
                    | uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_VM_PRIVATE))
                != 0
            || (data.flags & uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_VM_PRIVATE == 0
                && data.vm_id != 0)
        {
            cls_pr_debug!(Errors, "gem_create: Invalid arguments\n");
            return Err(EINVAL);
        }

        let resv_gem;
        let resv_obj = if data.flags & uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_VM_PRIVATE != 0 {
            resv_gem = file
                .inner()
                .vms()
                .lock()
                .get(data.vm_id.try_into()?)
                .ok_or(ENOENT)?
                .vm
                .get_resv_obj();
            Some(resv_gem.deref())
        } else {
            None
        };

        let gem = gem::new_object(device, data.size.try_into()?, data.flags, resv_obj)?;

        let handle = gem.create_handle(file)?;
        data.handle = handle;

        mod_dev_dbg!(
            device,
            "[File {}]: IOCTL: gem_create size={:#x} handle={:#x?}\n",
            file.inner().id,
            data.size,
            data.handle
        );

        Ok(0)
    }

    /// IOCTL: gem_mmap_offset: Assign an mmap offset to a GEM object.
    pub(crate) fn gem_mmap_offset(
        device: &AsahiDrmDevice,
        _reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_gem_mmap_offset,
        file: &DrmFile,
    ) -> Result<u32> {
        mod_dev_dbg!(
            device,
            "[File {}]: IOCTL: gem_mmap_offset handle={:#x?}\n",
            file.inner().id,
            data.handle
        );

        if data.flags != 0 {
            cls_pr_debug!(Errors, "gem_mmap_offset: Unexpected flags\n");
            return Err(EINVAL);
        }

        let gem = gem::Object::lookup_handle(file, data.handle)?;
        data.offset = gem.create_mmap_offset()?;
        Ok(0)
    }

    /// IOCTL: vm_bind: Map or unmap memory into a Vm.
    pub(crate) fn vm_bind(
        device: &AsahiDrmDevice<drm::Registered>,
        _reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_vm_bind,
        file: &DrmFile,
    ) -> Result<u32> {
        mod_dev_dbg!(
            device,
            "[File {} VM {}]: IOCTL: vm_bind\n",
            file.inner().id,
            data.vm_id,
        );

        if data.stride == 0 || data.pad != 0 {
            cls_pr_debug!(Errors, "vm_bind: Unexpected headers\n");
            return Err(EINVAL);
        }

        let vm_id = data.vm_id.try_into()?;

        // Each op is copied when its turn comes, from its own multiple of the
        // stride: a longer op of a newer userspace has its tail ignored, a
        // shorter one's is 0.
        const OP: usize = core::mem::size_of::<uapi::drm_asahi_gem_bind_op>();
        let stride = data.stride as usize;
        for i in 0..data.num_binds as usize {
            let addr = i
                .checked_mul(stride)
                .and_then(|off| off.checked_add(data.userptr as usize))
                .ok_or(EINVAL)?;
            let mut op = [0u8; OP];
            let n = OP.min(stride);
            UserSlice::new(UserPtr::from_addr(addr), n)
                .reader()
                .read_slice(&mut op[..n])?;
            let bind: uapi::drm_asahi_gem_bind_op = Reader::new(&op).read()?;
            Self::do_gem_bind_unbind(device, vm_id, &bind, file)?;
        }

        Ok(0)
    }

    pub(crate) fn do_gem_bind_unbind(
        device: &AsahiDrmDevice<drm::Registered>,
        vm_id: usize,
        data: &uapi::drm_asahi_gem_bind_op,
        file: &DrmFile,
    ) -> Result<u32> {
        if (data.flags & uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_UNBIND) != 0 {
            Self::do_gem_unbind(device, vm_id, data, file)
        } else {
            Self::do_gem_bind(device, vm_id, data, file)
        }
    }

    pub(crate) fn do_gem_bind(
        device: &AsahiDrmDevice<drm::Registered>,
        vm_id: usize,
        data: &uapi::drm_asahi_gem_bind_op,
        file: &DrmFile,
    ) -> Result<u32> {
        if (data.addr | data.range | data.offset) as usize & mmu::UAT_PGMSK != 0 {
            cls_pr_debug!(
                Errors,
                "gem_bind: Addr/range/offset not page aligned: {:#x} {:#x}\n",
                data.addr,
                data.range
            );
            return Err(EINVAL); // Must be page aligned
        }

        if data.range == 0 {
            cls_pr_debug!(Errors, "gem_bind: Empty range\n");
            return Err(EINVAL);
        }

        if (data.flags
            & !(uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_READ
                | uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_WRITE
                | uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_SINGLE_PAGE))
            != 0
        {
            cls_pr_debug!(Errors, "gem_bind: Invalid flags {:#x}\n", data.flags);
            return Err(EINVAL);
        }

        let single_page = data.flags & uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_SINGLE_PAGE != 0;

        let bo = gem::Object::lookup_handle(file, data.handle)?;

        let start = data.addr;
        let end = data.addr.checked_add(data.range).ok_or(EINVAL)?;
        let range = start..end;

        let bo_accessed_size = if single_page {
            mmu::UAT_PGMSK as u64
        } else {
            data.range
        };
        let end_off = data.offset.checked_add(bo_accessed_size).ok_or(EINVAL)?;
        if end_off as usize > bo.size() {
            return Err(EINVAL);
        }

        if !VM_USER_RANGE.is_superset(range.clone()) {
            cls_pr_debug!(
                Errors,
                "gem_bind: Invalid map range {:#x}..{:#x} (not contained in user range)\n",
                start,
                end
            );
            return Err(EINVAL); // Invalid map range
        }

        let prot = if data.flags & uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_READ != 0 {
            if data.flags & uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_WRITE != 0 {
                mmu::PROT_GPU_SHARED_RW
            } else {
                mmu::PROT_GPU_SHARED_RO
            }
        } else if data.flags & uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_WRITE != 0 {
            mmu::PROT_GPU_SHARED_WO
        } else {
            cls_pr_debug!(
                Errors,
                "gem_bind: Must specify read or write (flags: {:#x})\n",
                data.flags
            );
            return Err(EINVAL); // Must specify one of DRM_ASAHI_BIND_{READ,WRITE}
        };

        let vms_xa = file.inner().vms();
        let guard = vms_xa.lock();
        let guarded_vm = guard.get(vm_id).ok_or(ENOENT)?;

        // Clone it immediately so we aren't holding the XArray lock
        let vm = guarded_vm.vm.clone();
        let kernel_range = guarded_vm.kernel_range.clone();
        let _ = guarded_vm;
        core::mem::drop(guard);

        if kernel_range.overlaps(range) {
            cls_pr_debug!(
                Errors,
                "gem_bind: Invalid map range {:#x}..{:#x} (intrudes in kernel range)\n",
                start,
                end
            );
            return Err(EINVAL);
        }

        let ret = vm.bind_object(
            device,
            &bo,
            data.addr,
            data.range,
            data.offset,
            prot,
            single_page,
        );

        // A refused bind leaves a `GpuVmBo` too, which holds the object
        vm.bo_deferred_cleanup();

        ret.map(|()| 0)
    }

    pub(crate) fn do_gem_unbind(
        device: &AsahiDrmDevice<drm::Registered>,
        vm_id: usize,
        data: &uapi::drm_asahi_gem_bind_op,
        file: &DrmFile,
    ) -> Result<u32> {
        if data.offset != 0
            || data.flags != uapi::drm_asahi_bind_flags_DRM_ASAHI_BIND_UNBIND
            || data.handle != 0
        {
            cls_pr_debug!(Errors, "gem_unbind: offset/flags/handle not zero\n");
            return Err(EINVAL);
        }

        if (data.addr | data.range) as usize & mmu::UAT_PGMSK != 0 {
            cls_pr_debug!(
                Errors,
                "gem_bind: Addr/range/offset not page aligned: {:#x} {:#x}\n",
                data.addr,
                data.range
            );
            return Err(EINVAL); // Must be page aligned
        }

        if data.range == 0 {
            cls_pr_debug!(Errors, "gem_unbind: Empty range\n");
            return Err(EINVAL);
        }

        let start = data.addr;
        let end = data.addr.checked_add(data.range).ok_or(EINVAL)?;
        let range = start..end;

        if !VM_USER_RANGE.is_superset(range.clone()) {
            cls_pr_debug!(
                Errors,
                "gem_bind: Invalid unmap range {:#x}..{:#x} (not contained in user range)\n",
                start,
                end
            );
            return Err(EINVAL); // Invalid map range
        }

        let vms_xa = file.inner().vms();
        let guard = vms_xa.lock();
        let guarded_vm = guard.get(vm_id).ok_or(ENOENT)?;

        // Clone it immediately so we aren't holding the XArray lock
        let vm = guarded_vm.vm.clone();
        let kernel_range = guarded_vm.kernel_range.clone();
        let _ = guarded_vm;
        core::mem::drop(guard);

        if kernel_range.overlaps(range.clone()) {
            cls_pr_debug!(
                Errors,
                "gem_bind: Invalid unmap range {:#x}..{:#x} (intrudes in kernel range)\n",
                start,
                end
            );
            return Err(EINVAL);
        }

        let ret = vm.unmap_range(
            Some(device.as_ref().as_ref()),
            range.start,
            range.range(),
            GFP_KERNEL_ACCOUNT,
        );

        vm.bo_deferred_cleanup();

        ret.map(|()| 0)
    }

    pub(crate) fn unbind_gem_object(file: &DrmFile, bo: &gem::Object) -> Result {
        // TODO: use iter()
        let mut index = 0;
        loop {
            let vms = file.inner().vms();
            let item = vms.find(index, usize::MAX);
            match item {
                Some((idx, file_vm)) => {
                    // Clone since we can't hold the xarray spinlock while
                    // calling drop_mappings_when_idle()
                    let vm = file_vm.borrow().vm.clone();
                    core::mem::drop(file_vm);
                    vm.drop_mappings_when_idle(bo)?;
                    if idx == usize::MAX {
                        break;
                    }
                    index = idx + 1;
                }
                None => break,
            }
        }
        Ok(())
    }

    /// IOCTL: gem_bind_object: Map or unmap a GEM object as a special object.
    pub(crate) fn gem_bind_object(
        device: &AsahiDrmDevice<drm::Registered>,
        reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_gem_bind_object,
        file: &DrmFile,
    ) -> Result<u32> {
        mod_dev_dbg!(
            device,
            "[File {} VM {}]: IOCTL: gem_bind_object op={:?} handle={:#x?} flags={:#x?} {:#x?}:{:#x?} object_handle={:#x?}\n",
            file.inner().id,
            data.vm_id,
            data.op,
            data.handle,
            data.flags,
            data.offset,
            data.range,
            data.object_handle
        );

        if data.pad != 0 {
            cls_pr_debug!(Errors, "gem_bind_object: Unexpected pad\n");
            return Err(EINVAL);
        }

        if data.vm_id != 0 {
            cls_pr_debug!(Errors, "gem_bind_object: Unexpected vm_id\n");
            return Err(EINVAL);
        }

        match data.op {
            uapi::drm_asahi_bind_object_op_DRM_ASAHI_BIND_OBJECT_OP_BIND => {
                Self::do_gem_bind_object(reg_data, data, file)
            }
            uapi::drm_asahi_bind_object_op_DRM_ASAHI_BIND_OBJECT_OP_UNBIND => {
                Self::do_gem_unbind_object(device, data, file)
            }
            _ => {
                cls_pr_debug!(Errors, "gem_bind_object: Invalid op {}\n", data.op);
                Err(EINVAL)
            }
        }
    }

    pub(crate) fn do_gem_bind_object(
        reg_data: &driver::AsahiDrmRegistrationData<'_>,
        // device: &AsahiDrmDevice,
        data: &mut uapi::drm_asahi_gem_bind_object,
        file: &DrmFile,
    ) -> Result<u32> {
        if (data.range | data.offset) as usize & mmu::UAT_PGMSK != 0 {
            cls_pr_debug!(
                Errors,
                "gem_bind_object: Range/offset not page aligned: {:#x} {:#x}\n",
                data.range,
                data.offset
            );
            return Err(EINVAL); // Must be page aligned
        }

        if data.range == 0 {
            cls_pr_debug!(Errors, "gem_bind_object: Empty range\n");
            return Err(EINVAL);
        }

        if data.flags != uapi::drm_asahi_bind_object_flags_DRM_ASAHI_BIND_OBJECT_USAGE_TIMESTAMPS {
            cls_pr_debug!(Errors, "gem_bind_object: Invalid flags {:#x}\n", data.flags);
            return Err(EINVAL);
        }

        let offset = data.offset.try_into()?;
        let end_offset = data
            .offset
            .checked_add(data.range)
            .ok_or(EINVAL)?
            .try_into()?;
        let bo = gem::ObjectRef::new(gem::Object::lookup_handle(file, data.handle)?);

        // The handle first: an insert that fails would drop the mapping, which
        // takes the VM's lock and sleeps, under the xarray's spinlock.
        let objects = file.inner().objects();
        let resv = objects
            .lock()
            .reserve_limit(1..=u32::MAX, GFP_KERNEL_ACCOUNT)?;
        let mapping = Arc::new(
            reg_data.gpu.map_timestamp_buffer(bo, offset..end_offset)?,
            GFP_KERNEL_ACCOUNT,
        )?;
        data.object_handle = resv.index().try_into()?;
        resv.fill(KBox::new(
            Object::TimestampBuffer(mapping),
            GFP_KERNEL_ACCOUNT,
        )?)?;

        Ok(0)
    }

    pub(crate) fn do_gem_unbind_object(
        _device: &AsahiDrmDevice,
        data: &mut uapi::drm_asahi_gem_bind_object,
        file: &DrmFile,
    ) -> Result<u32> {
        if data.range != 0 || data.offset != 0 {
            cls_pr_debug!(
                Errors,
                "gem_unbind_object: Range/offset not zero: {:#x} {:#x}\n",
                data.range,
                data.offset
            );
            return Err(EINVAL);
        }

        if data.flags != 0 {
            cls_pr_debug!(
                Errors,
                "gem_unbind_object: Invalid flags {:#x}\n",
                data.flags
            );
            return Err(EINVAL);
        }

        if data.handle != 0 {
            cls_pr_debug!(
                Errors,
                "gem_unbind_object: Invalid handle {}\n",
                data.handle
            );
            return Err(EINVAL);
        }

        let object = file.inner().objects().remove(data.object_handle as usize);
        if object.is_none() {
            Err(ENOENT)
        } else {
            Ok(0)
        }
    }

    /// IOCTL: queue_create: Create a new command submission queue of a given type.
    pub(crate) fn queue_create(
        device: &AsahiDrmDevice<drm::Registered>,
        reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_queue_create,
        file: &DrmFile,
    ) -> Result<u32> {
        let file_id = file.inner().id;

        mod_dev_dbg!(
            device,
            "[File {} VM {}]: Creating queue prio={:?} flags={:#x?}\n",
            file_id,
            data.vm_id,
            data.priority,
            data.flags,
        );

        if data.flags != 0 || data.priority > uapi::drm_asahi_priority_DRM_ASAHI_PRIORITY_REALTIME {
            cls_pr_debug!(Errors, "queue_create: Invalid arguments\n");
            return Err(EINVAL);
        }

        // HIGH and REALTIME run at stage 0, where a compute kick runs to its
        // end and every other client's work waits behind it
        // (`g15_chan_stage`): only for a process with CAP_SYS_NICE or the
        // DRM master, as `amdgpu_ctx_priority_permit`. macOS gives Metal's
        // High to any process and RealTime to an entitled one
        // (`IOGPUCommandQueue::set_priority_and_background`).
        if data.priority >= uapi::drm_asahi_priority_DRM_ASAHI_PRIORITY_HIGH
            // SAFETY: `capable` reads the current task's credentials.
            && !unsafe { kernel::bindings::capable(kernel::bindings::CAP_SYS_NICE as i32) }
            && !file.is_current_master()
        {
            cls_pr_debug!(
                Errors,
                "queue_create: priority {} needs CAP_SYS_NICE or DRM master\n",
                data.priority
            );
            return Err(EACCES);
        }

        let queues_xa = file.inner().queues();
        let resv = queues_xa.lock().reserve_limit(1..=u32::MAX, GFP_KERNEL)?;
        let vms_xa = file.inner().vms();
        let guard = vms_xa.lock();
        let file_vm = guard.get(data.vm_id.try_into()?).ok_or(ENOENT)?;
        let vm = file_vm.vm.clone();
        let ualloc = file_vm.ualloc.clone();
        let ualloc_priv = file_vm.ualloc_priv.clone();
        // Drop the vms lock eagerly
        let _ = file_vm;
        core::mem::drop(guard);

        let queue = reg_data.gpu.new_queue(
            reg_data,
            vm,
            ualloc,
            ualloc_priv,
            // TODO: Plumb deeper the enum
            uapi::drm_asahi_priority_DRM_ASAHI_PRIORITY_REALTIME - data.priority,
            data.usc_exec_base,
        )?;

        data.queue_id = resv.index().try_into()?;
        resv.fill(Arc::pin_init(
            pin_init!(FileQueue {
                lost: queue.lost(),
                queue <- new_mutex!(queue),
            }),
            GFP_KERNEL,
        )?)?;

        Ok(0)
    }

    /// IOCTL: queue_destroy: Destroy a command submission queue.
    pub(crate) fn queue_destroy(
        _device: &AsahiDrmDevice,
        _reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_queue_destroy,
        file: &DrmFile,
    ) -> Result<u32> {
        if data.pad != 0 {
            cls_pr_debug!(Errors, "queue_destroy: Unexpected pad\n");
            return Err(EINVAL);
        }

        // grab the queue so the xarray spinlock is dropped first
        let queue = file.inner().queues().remove(data.queue_id as usize);
        if queue.is_none() {
            Err(ENOENT)
        } else {
            Ok(0)
        }
    }

    /// IOCTL: submit: Submit GPU work to a command submission queue.
    pub(crate) fn submit(
        device: &AsahiDrmDevice,
        reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_submit,
        file: &DrmFile,
    ) -> Result<u32> {
        debug::update_debug_flags();

        if data.flags != 0 || data.pad != 0 || data.cmdbuf_size > MAX_CMDBUF_SIZE {
            cls_pr_debug!(Errors, "submit: Invalid arguments\n");
            return Err(EINVAL);
        }

        let gpu = &reg_data.gpu;
        gpu.update_globals();

        // Upgrade to Arc<T> to drop the XArray lock early
        let queue: Arc<FileQueue> = file
            .inner()
            .queues()
            .lock()
            .get(data.queue_id.try_into()?)
            .ok_or(ENOENT)?
            .into();

        let id = gpu.ids().submission.next();
        mod_dev_dbg!(
            device,
            "[File {} Queue {}]: IOCTL: submit (submission ID: {})\n",
            file.inner().id,
            data.queue_id,
            id
        );

        mod_dev_dbg!(
            device,
            "[File {} Queue {}]: IOCTL: submit({}): Parsing syncs\n",
            file.inner().id,
            data.queue_id,
            id
        );
        let syncs =
            SyncItem::parse_array(file, data.syncs, data.in_sync_count, data.out_sync_count)?;

        mod_dev_dbg!(
            device,
            "[File {} Queue {}]: IOCTL: submit({}): Parsing commands\n",
            file.inner().id,
            data.queue_id,
            id
        );

        let mut vec = KVec::new();

        // Copy the command buffer into the kernel. Because we need to iterate
        // the command buffer twice, we do this in one big copy_from_user to
        // avoid TOCTOU issues.
        let reader = UserSlice::new(
            UserPtr::from_addr(data.cmdbuf as usize),
            data.cmdbuf_size as usize,
        )
        .reader();
        reader.read_all(&mut vec, GFP_KERNEL_ACCOUNT)?;

        // With its share of commands in flight the client takes no more yet,
        // whatever queue they are on. How many these are is known once they are
        // read: room for the most of them, the rest given back there.
        let room = match &file.inner().client {
            Some(c) => Some(c.commands(MAX_COMMANDS_PER_SUBMISSION as usize)?),
            None => None,
        };

        // With its share of commands in flight the queue takes no more yet. The
        // wait is interruptible, and so is that of any other thread that submits
        // to the queue meanwhile: none holds its lock.
        let mut queue_locked = queue.queue.lock();
        while let Some(fence) = queue_locked.full() {
            core::mem::drop(queue_locked);
            fence.wait_timeout(true, kernel::time::Jiffies::MAX)?;
            queue_locked = queue.queue.lock();
        }

        let objects = file.inner().objects();
        let ret = queue_locked.submit(
            reg_data,
            id,
            syncs,
            data.in_sync_count as usize,
            &vec,
            objects,
            room,
        );
        core::mem::drop(queue_locked);

        match ret {
            Err(ERESTARTSYS) => Err(ERESTARTSYS),
            // After a firmware crash every submit fails: the crash is logged once, and a line per submit buried it.
            Err(ENODEV) if gpu.is_crashed() => Err(ENODEV),
            Err(e) => {
                dev_info!(
                    device.as_ref(),
                    "[File {} Queue {}]: IOCTL: submit failed! (submission ID: {} err: {:?})\n",
                    file.inner().id,
                    data.queue_id,
                    id,
                    e
                );
                Err(e)
            }
            Ok(()) => Ok(0),
        }
    }

    /// IOCTL: get_time: Get the current GPU timer value.
    pub(crate) fn get_time(
        _device: &AsahiDrmDevice,
        _reg_data: &driver::AsahiDrmRegistrationData<'_>,
        data: &mut uapi::drm_asahi_get_time,
        _file: &DrmFile,
    ) -> Result<u32> {
        if data.flags != 0 {
            cls_pr_debug!(Errors, "get_time: Unexpected flags\n");
            return Err(EINVAL);
        }

        // The CPU counter at its own frequency: 24 MHz on the M1 and M2, but
        // 1 GHz on the M3, whose firmware writes user timestamps in
        // nanoseconds of the same timebase.
        let raw: u64;
        let frequency_hz: u64;

        // SAFETY: Assembly only loads the timer and its frequency
        unsafe {
            core::arch::asm!(
                "mrs {x}, CNTPCT_EL0",
                "mrs {f}, CNTFRQ_EL0",
                x = out(reg) raw,
                f = out(reg) frequency_hz,
            );
        }

        let ts_gcd = gcd(frequency_hz, NSEC_PER_SEC as u64);
        let num = (NSEC_PER_SEC as u64) / ts_gcd;
        let den = frequency_hz / ts_gcd;

        data.gpu_timestamp = (raw * num) / den;

        Ok(0)
    }
}

impl Drop for File {
    fn drop(&mut self) {
        mod_pr_debug!("[File {}]: Closing...\n", self.id);
        // The fields drop in order, the Vms (and every user mapping) before
        // the queues: drop the queues first, which wait for their jobs.
        while let Some((index, guard)) = self.queues.find(0, usize::MAX) {
            drop(guard);
            drop(self.queues.remove(index));
        }
    }
}
