// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Asahi driver GEM object implementation
//!
//! Basic wrappers and adaptations between generic GEM shmem objects and this driver's
//! view of what a GPU buffer object is. It is in charge of keeping track of all mappings for
//! each GEM object so we can remove them when a client (File) or a Vm are destroyed, as well as
//! implementing RTKit buffers on top of GEM objects for firmware use.

use kernel::{
    drm::{
        self,
        gem::{
            shmem::{
                self,
                VMapOwned, //
            },
            BaseObject,
            DriverObject, //
        }, //
    },
    error::Result,
    page::PAGE_SHIFT,
    prelude::*,
    sync::{
        aref::ARef,
        atomic::{
            Atomic,
            Relaxed, //
        }, //
    },
    uapi, //
};

use core::ops::Range;
use core::sync::atomic::{
    AtomicU64,
    Ordering, //
};

use crate::{
    debug::*,
    driver::{
        AsahiDrmDevice,
        AsahiDrmDriver, //
    },
    file,
    mmu,
    util::*, //
};

const DEBUG_CLASS: DebugFlags = DebugFlags::Gem;

/// Represents the inner data of a GEM object for this driver.
#[pin_data]
pub(crate) struct AsahiObject {
    /// ID for debug
    id: u64,
    /// Object creation flags.
    flags: u32,
    /// Whether this object can be exported.
    exportable: bool,
    /// Whether this is a kernel-created object.
    kernel: bool,
}

/// Type alias for the shmem GEM object type for this driver.
pub(crate) type Object = shmem::Object<AsahiObject>;

// SAFETY: integers and bools only.
unsafe impl Send for AsahiObject {}
// SAFETY: integers and bools only.
unsafe impl Sync for AsahiObject {}

/// A shared reference to a GEM object for this driver.
pub(crate) struct ObjectRef {
    /// The underlying GEM object reference
    pub(crate) gem: ARef<Object>,
    /// The kernel-side VMap of this object, if needed
    // vmap: Option<VMapOwned::<u8, AsahiObject>>,
    vmap: Option<VMapOwned<AsahiObject, 0>>,
}

crate::no_debug!(ObjectRef);

static GEM_ID: AtomicU64 = AtomicU64::new(0);

impl ObjectRef {
    /// Create a new wrapper for a raw GEM object reference.
    pub(crate) fn new(gem: ARef<Object>) -> ObjectRef {
        ObjectRef { gem, vmap: None }
    }

    /// Return the `VMap` for this object, creating it if necessary.
    pub(crate) fn vmap(&mut self) -> Result<&shmem::VMapOwned<AsahiObject, 0>> {
        if self.vmap.is_none() {
            self.vmap = Some(self.gem.owned_vmap::<0>()?);
        }
        self.vmap.as_ref().ok_or(EINVAL)
    }

    /// Returns the size of an object in bytes
    pub(crate) fn size(&self) -> usize {
        self.gem.size()
    }

    /// Maps an object into a given `Vm` at any free address within a given range.
    pub(crate) fn map_into_range(
        &mut self,
        vm: &crate::mmu::Vm,
        range: Range<u64>,
        alignment: u64,
        prot: mmu::Prot,
        guard: bool,
    ) -> Result<crate::mmu::KernelMapping> {
        // Only used for kernel objects now
        if !self.gem.kernel {
            return Err(EINVAL);
        }
        vm.map_in_range(&self.gem, 0..self.gem.size(), alignment, range, prot, guard)
    }

    /// Maps a range within an object into a given `Vm` at any free address within a given range.
    pub(crate) fn map_range_into_range(
        &mut self,
        vm: &crate::mmu::Vm,
        obj_range: Range<usize>,
        range: Range<u64>,
        alignment: u64,
        prot: mmu::Prot,
        guard: bool,
    ) -> Result<crate::mmu::KernelMapping> {
        if obj_range.end > self.gem.size() {
            return Err(EINVAL);
        }
        if self.gem.flags & uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_VM_PRIVATE != 0
            && vm.is_extobj(&self.gem)
        {
            return Err(EINVAL);
        }
        vm.map_in_range(&self.gem, obj_range, alignment, range, prot, guard)
    }

    /// Maps an object into a given `Vm` at a specific address.
    ///
    /// Returns Err(ENOSPC) if the requested address is already busy.
    pub(crate) fn map_at(
        &mut self,
        vm: &crate::mmu::Vm,
        addr: u64,
        prot: mmu::Prot,
        guard: bool,
    ) -> Result<crate::mmu::KernelMapping> {
        if self.gem.flags & uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_VM_PRIVATE != 0
            && vm.is_extobj(&self.gem)
        {
            return Err(EINVAL);
        }
        vm.map_at(addr, self.gem.size(), &self.gem, prot, guard)
    }
}

pub(crate) struct AsahiObjConfig {
    flags: u32,
    exportable: bool,
    kernel: bool,
}

/// Create a new kernel-owned GEM object.
pub(crate) fn new_kernel_object(dev: &AsahiDrmDevice, size: usize) -> Result<ObjectRef> {
    let gem = shmem::Object::<AsahiObject>::new(
        dev,
        align(size, mmu::UAT_PGSZ),
        shmem::ObjectConfig::<AsahiObject> {
            map_wc: false,
            parent_resv_obj: None,
        },
        AsahiObjConfig {
            flags: 0,
            exportable: false,
            kernel: true,
        },
    )?;

    mod_pr_debug!("AsahiObject new kernel object id={}\n", gem.id);
    Ok(ObjectRef::new(gem))
}

/// Create a new kernel-owned GEM object that maps only into `vm`.
///
/// It shares the VM's reservation, as a VM-private user object does, so a
/// lock of the VM takes one reservation for every such object instead of one
/// each: the kernel heaps' blocks number in the thousands.
pub(crate) fn new_kernel_object_in(
    dev: &AsahiDrmDevice,
    size: usize,
    vm: &crate::mmu::Vm,
) -> Result<ObjectRef> {
    let resv = vm.get_resv_obj();
    let gem = shmem::Object::<AsahiObject>::new(
        dev,
        align(size, mmu::UAT_PGSZ),
        shmem::ObjectConfig::<AsahiObject> {
            map_wc: false,
            parent_resv_obj: Some(&*resv),
        },
        AsahiObjConfig {
            flags: uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_VM_PRIVATE,
            exportable: false,
            kernel: true,
        },
    )?;

    mod_pr_debug!("AsahiObject new kernel object id={} (VM-private)\n", gem.id);
    Ok(ObjectRef::new(gem))
}

/// As [`new_kernel_object_in`], with the object's pages, cleared, and its
/// mappings for the device and the CPU made here.
///
/// They are made under a reservation of the object's own, before it shares the
/// VM's: every map and unmap in the VM takes that one, and would wait for the
/// clearing of a large object.
pub(crate) fn new_ready_object_in(
    dev: &AsahiDrmDevice,
    size: usize,
    vm: &crate::mmu::Vm,
) -> Result<ObjectRef> {
    let resv = vm.get_resv_obj();
    let mut vmap = None;
    // SAFETY: The closure uses the object in this thread alone, and each call
    // in it lets go of the reservation it takes.
    let gem = unsafe {
        shmem::Object::<AsahiObject>::new_with(
            dev,
            align(size, mmu::UAT_PGSZ),
            shmem::ObjectConfig::<AsahiObject> {
                map_wc: false,
                parent_resv_obj: Some(&*resv),
            },
            AsahiObjConfig {
                flags: uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_VM_PRIVATE,
                exportable: false,
                kernel: true,
            },
            |gem| {
                vm.populate(gem)?;
                vmap = Some(gem.owned_vmap::<0>()?);
                Ok(())
            },
        )
    }?;

    mod_pr_debug!("AsahiObject new kernel object id={} (ready)\n", gem.id);
    Ok(ObjectRef { gem, vmap })
}

/// Create a new user-owned GEM object with the given flags.
pub(crate) fn new_object(
    dev: &AsahiDrmDevice,
    size: usize,
    flags: u32,
    parent_object: Option<&shmem::Object<AsahiObject>>,
) -> Result<ARef<Object>> {
    if (flags & uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_VM_PRIVATE != 0) != parent_object.is_some()
    {
        return Err(EINVAL);
    }

    // The size is the client's: its page rounding must not overflow (a
    // panic under CONFIG_RUST_OVERFLOW_CHECKS).
    let size = size
        .checked_add(mmu::UAT_PGSZ - 1)
        .ok_or(EINVAL)?
        & !(mmu::UAT_PGSZ - 1);
    // An object's pages are pinned once it is bound, so one larger than the
    // RAM is of no use. It would still take its size of the device's mmap
    // offsets, 1 TiB for all clients and the kernel's own objects.
    // SAFETY: `_totalram_pages` is always valid and only accessed atomically.
    let ram = unsafe { Atomic::from_ptr(&raw mut kernel::bindings::_totalram_pages.counter) };
    if size >> PAGE_SHIFT > ram.load(Relaxed) as usize {
        return Err(ENOMEM);
    }
    let gem = shmem::Object::<AsahiObject>::new(
        dev,
        size,
        shmem::ObjectConfig::<AsahiObject> {
            map_wc: flags & uapi::drm_asahi_gem_flags_DRM_ASAHI_GEM_WRITEBACK == 0,
            parent_resv_obj: parent_object,
        },
        AsahiObjConfig {
            flags,
            exportable: parent_object.is_none(),
            kernel: false,
        },
    )?;

    mod_pr_debug!("AsahiObject new user object: id={}\n", gem.id);
    Ok(gem)
}

#[vtable]
impl DriverObject for AsahiObject {
    type Driver = AsahiDrmDriver;
    type Args = AsahiObjConfig;

    const HAS_EXPORT: bool = true;

    /// Callback to create the inner data of a GEM object
    fn new(_dev: &AsahiDrmDevice, _size: usize, args: Self::Args) -> impl PinInit<Self, Error> {
        let id = GEM_ID.fetch_add(1, Ordering::Relaxed);
        mod_pr_debug!("AsahiObject::new id={}\n", id);
        try_pin_init!(AsahiObject {
            id,
            flags: args.flags,
            exportable: args.exportable,
            kernel: args.kernel,
        })
    }

    fn create_imported(_dev: &AsahiDrmDevice, _size: usize) -> impl PinInit<Self, Error> {
        let id = GEM_ID.fetch_add(1, Ordering::Relaxed);
        mod_pr_debug!("AsahiObject::create_imported id={}\n", id);
        try_pin_init!(Self {
            id,
            flags: 0,
            exportable: false,
            kernel: false,
        })
    }

    /// Callback for a new handle: the pages count in the RSS of the client that opens the first
    /// one, so that the OOM killer sees who filled the RAM with buffers.
    fn open(
        obj: &<Self::Driver as drm::Driver>::Object,
        file: &drm::gem::DriverFile<Self>,
    ) -> Result {
        obj.rss_open(file)
    }

    /// Callback to drop all mappings for a GEM object owned by a given `File`
    fn close(obj: &<Self::Driver as drm::Driver>::Object, file: &drm::gem::DriverFile<Self>) {
        // fn close(obj: &Object, file: &DrmFile) {
        mod_pr_debug!("AsahiObject::close id={}\n", obj.id);
        if file::File::unbind_gem_object(file, obj).is_err() {
            // The first few, then one in 65536 with the count: a client closing
            // objects in a loop under memory pressure must not flood the log
            // (853,445 lines in one GravityMark run, 2026-11-24)
            static FAILED: AtomicU64 = AtomicU64::new(0);
            let n = FAILED.fetch_add(1, Ordering::Relaxed) + 1;
            if n <= 8 || n % 65536 == 0 {
                pr_err!(
                    "AsahiObject::close: Failed to unbind GEM object ({} so far)\n",
                    n
                );
            }
        }
        obj.rss_close(file);
    }

    /// Optional handle for exporting a gem object.
    fn export(
        obj: &<Self::Driver as drm::Driver>::Object,
        flags: u32,
    ) -> Result<drm::gem::DmaBuf<Object>> {
        if !obj.exportable {
            return Err(EINVAL);
        }

        obj.prime_export(flags)
    }
}
