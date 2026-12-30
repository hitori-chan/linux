// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Top-level GPU driver implementation.

use kernel::{
    bindings,
    debugfs,
    device::{
        Core,
        DeviceContext, //
    },
    dma::{
        Device,
        DmaMask, //
    },
    drm,
    drm::ioctl,
    of,
    platform,
    prelude::*,
    sync::{
        aref::ARef,
        Arc, //
    }, //
};

use crate::{
    debug,
    file,
    gem::AsahiObject,
    gpu,
    hw,
    regs, //
};

use kernel::macros::vtable;

pub(crate) struct AsahiDrmDriver;

/// Convenience type alias for the DRM device type for this driver.
pub(crate) type AsahiDrmDevice<Ctx = drm::Normal> = drm::Device<AsahiDrmDriver, Ctx>;

pub(crate) struct AsahiPlatformDriver;

/// A debugfs file over the GPU manager.
type GpuFile = Pin<KBox<debugfs::File<Arc<dyn gpu::GpuManager>>>>;

/// The longest command debugfs `asahi/perfctr` takes: a start with 0x200
/// counters.
const PERFCTR_CMD_MAX: usize = 0x4000;

/// debugfs `asahi/perfctr_rings`: the hardware counters' rings, raw.
struct PerfRings(Arc<dyn gpu::GpuManager>);

impl debugfs::BinaryWriter for PerfRings {
    fn write_to_slice(
        &self,
        w: &mut kernel::uaccess::UserSliceWriter,
        off: &mut kernel::fs::file::Offset,
    ) -> Result<usize> {
        self.0.perfctr_rings(w, off)
    }
}

// #[pin_data(PinnedDrop)]
pub(crate) struct AsahiPlatformDriverData<'bound> {
    /// debugfs `asahi/perf`: the performance counters.
    _perf: Pin<KBox<debugfs::File<Arc<dyn gpu::GpuManager>>>>,
    /// debugfs `asahi/jobs`: the last retired jobs' times.
    _jobs: Pin<KBox<debugfs::File<Arc<dyn gpu::GpuManager>>>>,
    /// debugfs `asahi/perfctr`: the hardware counters' session, with
    /// `asahi.perfctr` only.
    _perfctr: Option<GpuFile>,
    /// debugfs `asahi/perfctr_rings`: its rings, with `asahi.perfctr` only.
    _perfctr_rings: Option<Pin<KBox<debugfs::File<PerfRings>>>>,
    /// debugfs `asahi/g15_poll_slow_ms`: the poller's slow tick
    /// (`gpu::G15_POLL_SLOW_MS`), read and set at runtime.
    _poll_slow: Pin<KBox<debugfs::File<()>>>,
    /// debugfs `asahi/g15_cl_order`: each compute job also waits for its
    /// VM's other compute channels' last jobs (1), a ray query alone does
    /// and the others wait for their last ray queries (2, the default), or
    /// none (0) (`gpu::G15_CL_ORDER`), set at runtime; read, it gives the
    /// switch and the barriers it added so far.
    _cl_order: Pin<KBox<debugfs::File<()>>>,
    /// debugfs `asahi/g15_pb_ahead`: each parameter buffer's host 3D count
    /// runs one past its jobs, so the firmware skips its cleanup at a command
    /// buffer's end (1, the default, `gpu::G15_PB_AHEAD`) or not (0), set at
    /// runtime; read, it gives the switch, the counts it raised and the full
    /// rebuilds it asked for so far.
    _pb_ahead: Pin<KBox<debugfs::File<()>>>,
    /// debugfs `asahi/g15_in_unwrap`: a submission's in-syncs to the
    /// scheduler fence by fence (1, the default, `queue::G15_IN_UNWRAP`) or
    /// whole (0), set at runtime; read, it gives the switch and the in-syncs
    /// it unwrapped so far.
    _in_unwrap: Pin<KBox<debugfs::File<()>>>,
    /// debugfs `asahi/g15_in_own`: a submission waiting for its queue's own
    /// jobs has its first command of each kind wait for the other kind (1,
    /// the default, `queue::G15_IN_OWN`) or only as its barriers say (0), set
    /// at runtime; read, it gives the switch and the submissions it ordered.
    _in_own: Pin<KBox<debugfs::File<()>>>,
    /// debugfs `asahi/g15_fence_order`: a queue's job fences signal in their
    /// jobs' order (1, the default, `queue::G15_FENCE_ORDER`) or each once
    /// complete (0), set at runtime; read, it gives the switch and the fences
    /// held back for an earlier one so far.
    _fence_order: Pin<KBox<debugfs::File<()>>>,
    /// debugfs `asahi/g15_xq`: an in-sync that is another queue's job of the
    /// VM waited for in the firmware (1, the default, `queue::G15_XQ`) or in the
    /// scheduler (0), set at runtime; read, the switch, then the in-syncs taken
    /// as such, waited for whole and met with stamp barriers so far (last, as
    /// `ab.sh`'s proof reads a counter).
    _xq: Pin<KBox<debugfs::File<()>>>,
    /// debugfs `asahi/g15_spare`: bit 0, the busy target follows the display's
    /// frames; bit 1, the SE governor is lifted where it costs pictures;
    /// bit 2, a ceiling on the GPU's state for a program with a pace of its
    /// own; bit 3, one on the fast CPU clusters' clocks too for such a program
    /// (`gpu::G15_SPARE`; all by default on the T6034); read, with how often
    /// the target was raised and a late frame took it back, the governor was
    /// tried and lifted, whether the charger feeds the machine, without which
    /// it is not tried, then the pace's ceiling (states x 100), how often it
    /// went down and how often it was found to cost pictures, whether the
    /// CPU's is wanted (1) and in place (2), and whether the DRAM's and the
    /// fabric's floor is held at its middle step under them (1,
    /// `pmp_report.floor_paced`).
    _spare: Pin<KBox<debugfs::File<()>>>,
    /// debugfs `asahi/g15_util_target`: the busy share the firmware's clock
    /// controller holds the GPU at, in %, set at runtime (0: the device tree's
    /// apple,perf-tgt-utilization); read, with the firmware's own word and its
    /// last sample's busy share.
    _util_target: Pin<KBox<debugfs::File<Arc<dyn gpu::GpuManager>>>>,
    /// debugfs `asahi/g15_se_governor`: 0 takes the SE governor's ceiling off the
    /// GPU's clock, 1 (the driver's, macOS's on this chip) puts it back; read,
    /// with the governor's state.
    _se_governor: Pin<KBox<debugfs::File<Arc<dyn gpu::GpuManager>>>>,
    /// debugfs `asahi/g15_idle_release_ms`: the idle release's spell
    /// (`gpu::G15_IDLE_RELEASE_MS`), set at runtime; read, it gives the
    /// spell and the releases so far.
    _idle_release: Pin<KBox<debugfs::File<Arc<dyn gpu::GpuManager>>>>,
    /// debugfs `asahi/g15_cpu_ceiling_khz`: the CPU's ceiling while the GPU
    /// never waits for work (`cpuceil::CEILING_KHZ`, 0 for none), set at
    /// runtime; read, the ceiling, the last window's GPU and busiest capped
    /// CPU busy shares in thousandths, the windows the GPU never waited in,
    /// those it ran through, those a busy CPU kept from the ceiling and those
    /// the ceiling held, the windows the GPU never waited in by their busiest
    /// capped CPU's share in tenths without the ceiling and under it, then the
    /// times it was taken.
    _cpu_ceiling: Pin<KBox<debugfs::File<()>>>,
    _debugfs: debugfs::Dir,
    /// The GPU as a thermal cooling device, when it could register.
    _cooling: Option<crate::cooling::Cooling>,
    /// The GPU's energy as a hwmon sensor, when it could register.
    _hwmon: Option<crate::hwmon::Hwmon>,
    _device: ARef<AsahiDrmDevice>,
    _reg: drm::Registration<'bound, AsahiDrmDriver>,
    /// Stops the G15 completion poller, after the DRM device goes and
    /// before the interrupts.
    _poller: G15PollerStop,
    /// Stops the CPU ceiling's windows and drops its requests, after the
    /// poller's stop takes the kick that queues them.
    _ceiling: crate::cpuceil::CpuCeilingStop,
    /// The power supplies' word on the charger, for the governor's trial.
    _mains: Pin<KBox<gpu::G15Mains>>,
    /// G15's interrupts 0 and 4, freed after the DRM device goes.
    _irqs: Pin<KBox<G15Irqs<'bound>>>,
    /// The GPU's way through a suspend to RAM.
    s2r: S2r,
}

/// The GPU's start at the end of a suspend to RAM that stopped it
/// (drivers/soc/apple/pd-cycle.c).
struct S2r {
    handle: *mut bindings::apple_sleep_end,
    ctx: KBox<S2rCtx>,
}

struct S2rCtx {
    pdev: *mut bindings::platform_device,
    gpu: Arc<dyn gpu::GpuManager>,
}

// SAFETY: the context is only read after the registration, and the C functions
// may be called from any thread.
unsafe impl Send for S2r {}
// SAFETY: as for `Send`.
unsafe impl Sync for S2r {}

impl S2r {
    fn new(pdev: &platform::Device<Core<'_>>, gpu: Arc<dyn gpu::GpuManager>) -> Result<Self> {
        let dev = pdev.as_ref().as_raw();
        // SAFETY: a platform device's `struct device` is embedded in its
        // `struct platform_device`.
        let raw = unsafe { kernel::container_of!(dev, bindings::platform_device, dev) };
        let ctx = KBox::new(S2rCtx { pdev: raw, gpu }, GFP_KERNEL)?;
        let data = core::ptr::from_ref::<S2rCtx>(&ctx).cast_mut().cast();
        // SAFETY: `dev` is bound until this is dropped, and `data` lives in
        // `ctx`, which outlives the registration.
        let handle = kernel::error::from_err_ptr(unsafe {
            bindings::apple_sleep_end_register(dev, Some(Self::back), Some(Self::lost), data)
        })?;
        Ok(Self { handle, ctx })
    }

    /// # Safety
    ///
    /// `data` is the registered [`S2rCtx`], and the caller holds the device's
    /// lock.
    unsafe extern "C" fn back(data: *mut core::ffi::c_void) {
        // SAFETY: the context lives until the unregistration.
        let ctx = unsafe { &*data.cast::<S2rCtx>() };
        // SAFETY: the device is bound while this is registered, and its lock
        // is held.
        let dev = unsafe { &*ctx.pdev.cast::<platform::Device<Core<'_>>>() };
        // SAFETY: a plain read of the kernel's state.
        let slept = unsafe { bindings::apple_s2ram_slept() };
        ctx.gpu.s2r_back(
            slept,
            &|| Self::reset(dev, slept),
            &|| regs::Resources::start_cpu(dev),
            &|| regs::Resources::stop_cpu(dev),
        );
        if slept && !ctx.gpu.is_crashed() {
            // SAFETY: GFX's own word in the PMGR, which nothing else writes
            // while the device's lock is held.
            unsafe { bindings::apple_s2ram_gfx_auto() };
        }
    }

    /// # Safety
    ///
    /// `data` is the registered [`S2rCtx`].
    unsafe extern "C" fn lost(data: *mut core::ffi::c_void) {
        // SAFETY: the context lives until the unregistration, which waits for
        // this.
        let ctx = unsafe { &*data.cast::<S2rCtx>() };
        ctx.gpu.s2r_lost();
    }

    /// The parked firmware's core reset by its power, and the power on.
    fn reset(dev: &platform::Device<Core<'_>>, slept: bool) -> Result {
        // The firmware's wake writes the PMP's table, and the domain's
        // power-on asks the PMP.
        // SAFETY: a plain read of the kernel's state.
        if unsafe { bindings::apple_s2ram_pmp_lost() } {
            dev_err!(dev.as_ref(), "The PMP is lost, no GPU without it\n");
            return Err(ENODEV);
        }
        if !slept {
            // SAFETY: the device is bound and has no runtime PM of its own.
            return kernel::error::to_result(unsafe {
                bindings::apple_pd_cycle(dev.as_ref().as_raw(), Some(bindings::apple_s2ram_gfx_off))
            });
        }
        // SAFETY: reads of the PMGR's words.
        if !unsafe { bindings::apple_s2ram_gfx_on() } {
            dev_err!(dev.as_ref(), "AFR or GFX is off after the sleep\n");
            return Err(EIO);
        }
        // SAFETY: the PMP runs, so its table can be read.
        if !unsafe { bindings::apple_pmp_report_gfx() } {
            dev_err!(dev.as_ref(), "The PMP did not answer GFX's request\n");
            return Err(EIO);
        }
        Ok(())
    }
}

impl Drop for S2r {
    fn drop(&mut self) {
        // SAFETY: registered in `new`, unregistered once.
        unsafe { bindings::apple_sleep_end_unregister(self.handle) }
    }
}

/// Holds a reference to the top-level `GpuManager` object.
#[pin_data]
pub(crate) struct AsahiDrmRegistrationData<'drm> {
    #[pin]
    pub(crate) gpu: Arc<dyn gpu::GpuManager>,
    pub(crate) resources: regs::Resources<'drm>,
}

/// Convenience type alias for the DRM device type for this driver.
pub(crate) type AsahiDevice = ARef<AsahiDrmDevice>;
pub(crate) type AsahiDevRef = ARef<AsahiDrmDevice>;
pub(crate) type AsahiRegData<'drm> = AsahiDrmRegistrationData<'drm>;

/// DRM Driver metadata
const INFO: drm::driver::DriverInfo = drm::driver::DriverInfo {
    major: 0,
    minor: 0,
    patchlevel: 0,
    name: c"asahi",
    desc: c"Apple AGX Graphics",
};

/// A G15 GPU interrupt, by index, whose thread drains the firmware rings
/// (`GpuManager::g15_irq`, which also masks a line that stays asserted).
struct G15Irq {
    gpu: Arc<dyn gpu::GpuManager>,
    index: u32,
    irq: u32,
}

/// The registrations of G15 interrupts 0 and 4, in one allocation.
#[pin_data]
struct G15Irqs<'a> {
    #[pin]
    irq0: kernel::irq::ThreadedRegistration<'a, G15Irq>,
    #[pin]
    irq4: kernel::irq::ThreadedRegistration<'a, G15Irq>,
}

impl kernel::irq::ThreadedHandler for G15Irq {
    fn handle_threaded(&self) -> kernel::irq::IrqReturn {
        self.gpu.g15_irq(self.index, self.irq);
        kernel::irq::IrqReturn::Handled
    }
}

/// The G15 completion poller: while work is pending, it retires the
/// completed jobs, as the firmware's completion events can come before the
/// stamps or not at all: every jiffy once a job has finished on the GPU,
/// every `asahi.g15_poll_ms` while all still run.
#[pin_data]
struct G15Poller {
    gpu: Arc<dyn gpu::GpuManager>,
    /// Whether the queued pass waits more than a jiffy, which `soon` brings
    /// forward.
    late: core::sync::atomic::AtomicBool,
    #[pin]
    work: kernel::workqueue::DelayedWork<G15Poller>,
}

kernel::impl_has_delayed_work! {
    impl HasDelayedWork<Self> for G15Poller { self.work }
}

impl G15Poller {
    /// Queues the next pass a jiffy from now, bringing a later one forward.
    /// A pass already due within a jiffy stays queued: `mod_delayed_work_on`
    /// takes the work off the worklist and arms its timer again, and the
    /// completion interrupt, which kicks at each completion, then held the
    /// pass back while completions came (twice in 9 s at 15,000 a second).
    fn soon(this: Arc<G15Poller>) {
        use core::sync::atomic::Ordering;
        use kernel::workqueue::RawWorkItem;
        if !this.late.swap(false, Ordering::Relaxed) {
            let _ = kernel::workqueue::system_dfl().enqueue_delayed(this, 1);
            return;
        }
        // SAFETY: as in `Queue::enqueue_delayed`. `mod_delayed_work_on`
        // returns false when it queued the idle work (the `Arc` goes to the
        // queue) and true when it moved a queued one's timer (the `Arc` comes
        // back and is dropped).
        let _ = unsafe {
            this.__enqueue(|work_ptr| {
                !kernel::bindings::mod_delayed_work_on(
                    kernel::bindings::wq_misc_consts_WORK_CPU_UNBOUND as kernel::ffi::c_int,
                    kernel::bindings::system_dfl_wq,
                    kernel::container_of!(work_ptr, kernel::bindings::delayed_work, work),
                    1,
                )
            })
        };
    }
}

impl kernel::workqueue::WorkItem for G15Poller {
    type Pointer = Arc<G15Poller>;

    fn run(this: Arc<G15Poller>) {
        use core::sync::atomic::Ordering;
        if let Some(next) = this.gpu.g15_poll() {
            this.late.store(next > 1, Ordering::Relaxed);
            if let Err(this) = kernel::workqueue::system_dfl().enqueue_delayed(this, next) {
                // A kick during the pass queued the next one, a jiffy away.
                this.late.store(false, Ordering::Relaxed);
            }
        }
    }
}

/// Stops the G15 completion poller when dropped, at unbind or a failed
/// probe. The manager's kick owns the poller and the poller owns the
/// manager, so without this neither is ever freed, and a queued pass could
/// still run once the device's resources are gone.
struct G15PollerStop {
    gpu: Arc<dyn gpu::GpuManager>,
    poller: Arc<G15Poller>,
}

impl Drop for G15PollerStop {
    fn drop(&mut self) {
        use kernel::workqueue::{HasWork, Work};
        // No kick queues the poller from here on, which the cancel below
        // needs: a kick during it could queue the work again.
        self.gpu.g15_clear_kick();
        let ptr = Arc::as_ptr(&self.poller);
        // SAFETY: `ptr` is the poller's, alive through `self.poller`; its
        // `work` is the `delayed_work` `enqueue_delayed` and `soon` queue.
        // The cancel waits for a pass that runs, and a pass that queues its
        // successor during it is refused (its `Arc` comes back and drops).
        let pending = unsafe {
            let work = Work::raw_get(<G15Poller as HasWork<G15Poller>>::raw_get_work(
                ptr.cast_mut(),
            ));
            kernel::bindings::cancel_delayed_work_sync(kernel::container_of!(
                work,
                kernel::bindings::delayed_work,
                work
            ))
        };
        if pending {
            // SAFETY: a queued pass holds the `Arc` its enqueue gave the
            // queue (`Arc::into_raw`), and the cancel took it off unrun.
            drop(unsafe { Arc::from_raw(ptr) });
        }
    }
}

/// DRM Driver implementation for `AsahiDriver`.
#[vtable]
impl drm::driver::Driver for AsahiDrmDriver {
    type Data = ();
    type RegistrationData<'drm> = AsahiDrmRegistrationData<'drm>;
    /// Our `File` type.
    type File = file::File;
    /// Our `Object` type.
    type Object = drm::gem::shmem::Object<AsahiObject>;
    type ParentDevice<Ctx: DeviceContext> = platform::Device<Ctx>;

    const INFO: drm::driver::DriverInfo = INFO;
    const FEAT_RENDER: bool = true;
    const FEAT_SYNCOBJ: bool = true;
    const FEAT_SYNCOBJ_TIMELINE: bool = true;
    const SHOW_FDINFO: Option<
        unsafe extern "C" fn(p: *mut bindings::drm_printer, f: *mut bindings::drm_file),
    > = Some(file::File::show_fdinfo);

    kernel::declare_drm_ioctls! {
        (ASAHI_GET_PARAMS,      drm_asahi_get_params,
                          ioctl::RENDER_ALLOW, crate::file::File::get_params),
        (ASAHI_GET_TIME,        drm_asahi_get_time,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::get_time),
        (ASAHI_VM_CREATE,       drm_asahi_vm_create,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::vm_create),
        (ASAHI_VM_DESTROY,      drm_asahi_vm_destroy,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::vm_destroy),
        (ASAHI_VM_BIND,         drm_asahi_vm_bind,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::vm_bind),
        (ASAHI_GEM_CREATE,      drm_asahi_gem_create,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::gem_create),
        (ASAHI_GEM_MMAP_OFFSET, drm_asahi_gem_mmap_offset,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::gem_mmap_offset),
        (ASAHI_GEM_BIND_OBJECT, drm_asahi_gem_bind_object,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::gem_bind_object),
        (ASAHI_QUEUE_CREATE,    drm_asahi_queue_create,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::queue_create),
        (ASAHI_QUEUE_DESTROY,   drm_asahi_queue_destroy,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::queue_destroy),
        (ASAHI_SUBMIT,          drm_asahi_submit,
            ioctl::AUTH | ioctl::RENDER_ALLOW, crate::file::File::submit),
    }
}

// OF Device ID table.s
kernel::of_device_table!(
    OF_TABLE,
    <AsahiPlatformDriver as platform::Driver>::IdInfo,
    [
        // Apple's static ADT names the node compatible "gpu,t6034"
        // (j514map, the 14-core M3 Max); "apple,agx-t6034" is the dts
        // convention for nodes we write ourselves.
        (of::DeviceId::new(c"gpu,t6034"), &hw::t6034::HWCONFIG),
        (of::DeviceId::new(c"apple,agx-t6034"), &hw::t6034::HWCONFIG),
        // j514c and j516c, the 16-core M3 Max: not run
        (of::DeviceId::new(c"gpu,t6031"), &hw::t6031::HWCONFIG),
        (of::DeviceId::new(c"apple,agx-t6031"), &hw::t6031::HWCONFIG),
        // j514s and j516s, the M3 Pro: not run
        (of::DeviceId::new(c"gpu,t6030"), &hw::t6030::HWCONFIG),
        (of::DeviceId::new(c"apple,agx-t6030"), &hw::t6030::HWCONFIG),
        // j433, j434, j504, j613 and j615, the M3: not run
        (of::DeviceId::new(c"gpu,t8122"), &hw::t8122::HWCONFIG),
        (of::DeviceId::new(c"apple,agx-t8122"), &hw::t8122::HWCONFIG),
    ]
);

/// Platform Driver implementation for `AsahiDriver`.
impl platform::Driver for AsahiPlatformDriver {
    type IdInfo = &'static hw::HwConfig;
    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);
    type Data<'bound> = AsahiPlatformDriverData<'bound>;

    const HAS_SLEEP_LATE: bool = true;

    /// A suspend to RAM's stop of the GPU, as macOS stops it before the SoC's
    /// last step, which takes AFR down with it: no such sleep is entered with
    /// a GPU that is not stopped. `S2r::back` starts it again. In any other
    /// sleep the firmware runs on.
    fn suspend_late<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        // SAFETY: a plain read of the kernel's state.
        if !unsafe { bindings::apple_s2ram_entering() } {
            return Ok(());
        }
        // SAFETY: registered until `S2r` is dropped.
        unsafe { bindings::apple_sleep_end_due(this.s2r.handle) };
        if this
            .s2r
            .ctx
            .gpu
            .s2r_stop(&|| regs::Resources::stop_cpu(pdev))?
        {
            // SAFETY: only says so to the core driver.
            unsafe { bindings::apple_s2ram_stopped(bindings::apple_s2ram_block_APPLE_S2RAM_GPU) };
        }
        Ok(())
    }

    /// Device probe function.
    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        debug::update_debug_flags();

        dev_info!(pdev.as_ref(), "Probing...\n");

        let cfg = info.ok_or(ENODEV)?;

        // The device has no runtime PM, so genpd does not tell it that the PMP
        // left its domain's request without an answer; the firmware's power
        // path needs the PMP.
        // SAFETY: the device is in its domain since before the probe.
        kernel::error::to_result(unsafe {
            bindings::apple_pmp_report_answered(pdev.as_ref().as_raw())
        })?;

        // SAFETY: the probe has not allocated or mapped any DMA memory yet,
        // so nothing runs concurrently with the mask update.
        unsafe { pdev.dma_set_mask_and_coherent(DmaMask::try_new(cfg.uat_oas)?)? };

        let resources = regs::Resources::new(pdev)?;

        // Initialize misc MMIO
        resources.init_mmio()?;

        // The UAT regions get a clean slate before the firmware builds its boot
        // tables in them.
        crate::mmu::Uat::prepare_regions(pdev.as_ref())?;

        // Start the coprocessor CPU, so UAT can initialize the handoff
        regs::Resources::start_cpu(pdev)?;

        let fwnode = pdev.as_ref().fwnode().ok_or(EIO)?;
        let compat: KVec<u32> = fwnode
            .property_read_array_vec(c"apple,firmware-compat", 3)?
            .required_by(pdev.as_ref())?;

        // genpd powers off the domains of every device left suspended at system
        // sleep, but those on the wakeup path; the firmware runs on through it
        // and does not survive losing power (an abort at PC 0). It idles the
        // GPU's power itself.
        // SAFETY: `pdev` is a valid, bound device for the whole call.
        unsafe {
            kernel::bindings::device_set_wakeup_capable(pdev.as_ref().as_raw(), true);
            kernel::error::to_result(kernel::bindings::device_wakeup_enable(
                pdev.as_ref().as_raw(),
            ))?;
        }

        dev_info!(pdev.as_ref(), "Firmware compat {:?}\n", &compat[..]);

        let drm = drm::UnregisteredDevice::<AsahiDrmDriver>::new(pdev, Ok(()))?;

        let gpu = match (cfg.gpu_gen, cfg.gpu_variant, compat.as_slice()) {
            // macOS 27.3's firmware: 27.2's ABI with a new FMC magic, the PB
            // table's five words at +0x66 and HwDataB's forced-idle timeout
            // at +0x2720 (`fw/g15_272.rs`); G15C only, as the G15S and G15G
            // magics and layouts are not known
            // (spec/agx-g15c/boot.md#the-boot-handshake). m1n1
            // reports the stub's version.
            (hw::GpuGen::G15, hw::GpuVariant::C, &[27, 3, 0]) => {
                gpu::GpuManagerG15V27_3::new(&drm, &resources, cfg)? as Arc<dyn gpu::GpuManager>
            }
            _ => {
                dev_info!(
                    pdev.as_ref(),
                    "Unsupported GPU/firmware combination ({:?}, {:?}, {:?})\n",
                    cfg.gpu_gen,
                    cfg.gpu_variant,
                    compat
                );
                return Err(ENODEV);
            }
        };

        // G15: the completion poller, which submissions kick.
        let pg = gpu.clone();
        let poller = Arc::pin_init(
            pin_init!(G15Poller {
                gpu: pg,
                late: core::sync::atomic::AtomicBool::new(false),
                work <- kernel::new_delayed_work!("G15Poller::work"),
            }),
            GFP_KERNEL,
        )?;
        // The defaults of the CPU's ceiling and of the clock's rules were measured on this chip
        // alone: the others start with none.
        if cfg.chip_id != 0x6034 {
            crate::cpuceil::CEILING_KHZ.store(0, core::sync::atomic::Ordering::Relaxed);
            gpu::G15_SPARE.store(0, core::sync::atomic::Ordering::Relaxed);
        }
        // The CPU's ceiling, which the kick also queues: its stop is made
        // before the poller's, so a return drops the kick first.
        let ceiling = crate::cpuceil::CpuCeiling::new(gpu.clone())?;
        let ceiling_stop = crate::cpuceil::CpuCeilingStop(ceiling.clone());
        // Before the kick: from here on any return stops the poller.
        let stop = G15PollerStop {
            gpu: gpu.clone(),
            poller: poller.clone(),
        };
        gpu.g15_set_kick(KBox::new(
            move |soon: bool| {
                if soon {
                    G15Poller::soon(poller.clone());
                } else {
                    let _ = kernel::workqueue::system_dfl().enqueue_delayed(poller.clone(), 1);
                }
                crate::cpuceil::CpuCeiling::kick(&ceiling);
            },
            GFP_KERNEL,
        )?);

        // G15: the GPU's interrupts 0 and 4 drain the firmware rings: the
        // firmware does not send a mailbox message for every event. Each
        // handler is a plain value and both registrations share one box:
        // boxing a registration whose handler has its own initializer gave a
        // symbol too long for kallsyms.
        let irq = |index: u32| -> Result<_> {
            let handler = G15Irq {
                gpu: gpu.clone(),
                index,
                irq: pdev.irq_by_index(index)?.irq(),
            };
            // SAFETY: the registrations are kept in `AsahiPlatformDriverData`
            // and dropped when the driver is unbound; never forgotten.
            Ok(unsafe {
                pdev.request_threaded_irq_by_index(
                    kernel::irq::Flags::ONESHOT,
                    index,
                    c"asahi-g15",
                    Ok::<_, Error>(handler),
                )
            })
        };
        let irqs = try_pin_init!(G15Irqs {
            irq0 <- irq(0)?,
            irq4 <- irq(4)?,
        });
        let irqs = KBox::pin_init(irqs, GFP_KERNEL)?;

        gpu.init()?;

        let debugfs = debugfs::Dir::new(c"asahi");
        let perf = KBox::pin_init(
            debugfs.read_callback_file(
                c"perf",
                Ok::<_, Error>(gpu.clone()),
                &|gpu: &Arc<dyn gpu::GpuManager>, f| gpu.perf_show(f),
            ),
            GFP_KERNEL,
        )?;
        let jobs = KBox::pin_init(
            debugfs.read_callback_file(
                c"jobs",
                Ok::<_, Error>(gpu.clone()),
                &|gpu: &Arc<dyn gpu::GpuManager>, f| gpu.jobs_show(f),
            ),
            GFP_KERNEL,
        )?;

        let perfctr = if crate::module_parameters::perfctr.value() {
            Some(KBox::pin_init(
                debugfs.read_write_callback_file(
                    c"perfctr",
                    Ok::<_, Error>(gpu.clone()),
                    &|gpu: &Arc<dyn gpu::GpuManager>, f| gpu.perfctr_show(f),
                    &|gpu: &Arc<dyn gpu::GpuManager>, r| {
                        let n = r.len();
                        if n > PERFCTR_CMD_MAX {
                            return Err(EINVAL);
                        }
                        let mut buf = KVec::from_elem(0u8, n, GFP_KERNEL)?;
                        r.read_slice(&mut buf)?;
                        let cmd = core::str::from_utf8(&buf).map_err(|_| EINVAL)?;
                        gpu.perfctr_cmd(cmd.trim())
                    },
                ),
                GFP_KERNEL,
            )?)
        } else {
            None
        };
        let perfctr_rings = if crate::module_parameters::perfctr.value() {
            Some(KBox::pin_init(
                debugfs.read_binary_file(c"perfctr_rings", Ok::<_, Error>(PerfRings(gpu.clone()))),
                GFP_KERNEL,
            )?)
        } else {
            None
        };

        let poll_slow = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_poll_slow_ms",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    let ms = gpu::G15_POLL_SLOW_MS.load(core::sync::atomic::Ordering::Relaxed);
                    writeln!(f, "{ms}")
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let ms = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    gpu::G15_POLL_SLOW_MS.store(ms, core::sync::atomic::Ordering::Relaxed);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let cl_order = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_cl_order",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    let v = gpu::G15_CL_ORDER.load(core::sync::atomic::Ordering::Relaxed);
                    let waits = gpu::G15_CL_ORDER_WAITS.load(core::sync::atomic::Ordering::Relaxed);
                    writeln!(f, "{v} {waits}")
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let v = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    if v > 2 {
                        return Err(EINVAL);
                    }
                    gpu::G15_CL_ORDER.store(v, core::sync::atomic::Ordering::Relaxed);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let in_unwrap = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_in_unwrap",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    use core::sync::atomic::Ordering;
                    let v = crate::queue::G15_IN_UNWRAP.load(Ordering::Relaxed);
                    let n = crate::queue::G15_IN_UNWRAPPED.load(Ordering::Relaxed);
                    writeln!(f, "{v} {n}")
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let v = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    if v > 1 {
                        return Err(EINVAL);
                    }
                    crate::queue::G15_IN_UNWRAP.store(v, core::sync::atomic::Ordering::Relaxed);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let xq = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_xq",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    use core::sync::atomic::Ordering;
                    let v = crate::queue::G15_XQ.load(Ordering::Relaxed);
                    let n = crate::queue::G15_XQ_SEEN.load(Ordering::Relaxed);
                    let fw = crate::queue::G15_XQ_FW.load(Ordering::Relaxed);
                    let w = crate::queue::G15_XQ_WAITED.load(Ordering::Relaxed);
                    writeln!(f, "{v} {n} {w} {fw}")
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let v = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    if v > 1 {
                        return Err(EINVAL);
                    }
                    crate::queue::G15_XQ.store(v, core::sync::atomic::Ordering::Relaxed);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let spare = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_spare",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    use core::sync::atomic::Ordering;
                    let v = gpu::G15_SPARE.load(Ordering::Relaxed);
                    let n = gpu::G15_SPARE_RAISED.load(Ordering::Relaxed);
                    let late = gpu::G15_SPARE_LATE.load(Ordering::Relaxed);
                    let tried = gpu::G15_SPARE_TRIED.load(Ordering::Relaxed);
                    let lifted = gpu::G15_SPARE_LIFTED.load(Ordering::Relaxed);
                    let mains = u32::from(gpu::G15_SPARE_MAINS.load(Ordering::Relaxed));
                    let cap = gpu::G15_PACE_CAP.load(Ordering::Relaxed);
                    let steps = gpu::G15_PACE_STEPS.load(Ordering::Relaxed);
                    let lost = gpu::G15_PACE_LOST.load(Ordering::Relaxed);
                    let cpu = u32::from(crate::cpuceil::PACED.load(Ordering::Relaxed))
                        + u32::from(crate::cpuceil::PACED_IN_FORCE.load(Ordering::Relaxed));
                    let low = u32::from(crate::cpuceil::STALLS_LOW.load(Ordering::Relaxed));
                    writeln!(
                        f,
                        "{v} {n} {late} {tried} {lifted} {mains} {cap} {steps} {lost} {cpu} {low}"
                    )
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let v = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    if v > 15 {
                        return Err(EINVAL);
                    }
                    gpu::G15_SPARE.store(v, core::sync::atomic::Ordering::Relaxed);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let fence_order = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_fence_order",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    use core::sync::atomic::Ordering;
                    let v = crate::queue::G15_FENCE_ORDER.load(Ordering::Relaxed);
                    let n = crate::queue::G15_FENCE_HELD.load(Ordering::Relaxed);
                    writeln!(f, "{v} {n}")
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let v = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    if v > 1 {
                        return Err(EINVAL);
                    }
                    crate::queue::G15_FENCE_ORDER.store(v, core::sync::atomic::Ordering::Relaxed);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let in_own = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_in_own",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    use core::sync::atomic::Ordering;
                    let v = crate::queue::G15_IN_OWN.load(Ordering::Relaxed);
                    let n = crate::queue::G15_IN_OWNED.load(Ordering::Relaxed);
                    writeln!(f, "{v} {n}")
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let v = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    if v > 1 {
                        return Err(EINVAL);
                    }
                    crate::queue::G15_IN_OWN.store(v, core::sync::atomic::Ordering::Relaxed);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let pb_ahead = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_pb_ahead",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    use core::sync::atomic::Ordering;
                    let v = gpu::G15_PB_AHEAD.load(Ordering::Relaxed);
                    let n = gpu::G15_PB_AHEAD_SET.load(Ordering::Relaxed);
                    let r = gpu::G15_PB_FULL.load(Ordering::Relaxed);
                    writeln!(f, "{v} {n} {r}")
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let v = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    if v > 1 {
                        return Err(EINVAL);
                    }
                    gpu::G15_PB_AHEAD.store(v, core::sync::atomic::Ordering::Relaxed);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let util_target = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_util_target",
                Ok::<_, Error>(gpu.clone()),
                &|g: &Arc<dyn gpu::GpuManager>, f| {
                    let [set, fw, busy] = g.g15_util_target(None);
                    writeln!(f, "{set} fw {fw} busy {busy}")
                },
                &|g: &Arc<dyn gpu::GpuManager>, r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let v = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    if v != 0 && !(50..=95).contains(&v) {
                        return Err(EINVAL);
                    }
                    g.g15_util_target(Some(v));
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let se_governor = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_se_governor",
                Ok::<_, Error>(gpu.clone()),
                &|g: &Arc<dyn gpu::GpuManager>, f| {
                    let [on, engaged, gap, ceiling, demand, reason] = g.g15_se_governor(None);
                    writeln!(
                        f,
                        "{on} engaged {engaged} gap {gap} ceiling {ceiling} demand {demand} reason {reason}"
                    )
                },
                &|g: &Arc<dyn gpu::GpuManager>, r| {
                    let mut buf = [0u8; 4];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let on = match buf[..n].trim_ascii() {
                        b"0" => false,
                        b"1" => true,
                        _ => return Err(EINVAL),
                    };
                    g.g15_se_governor(Some(on));
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let idle_release = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_idle_release_ms",
                Ok::<_, Error>(gpu.clone()),
                &|_: &Arc<dyn gpu::GpuManager>, f| {
                    use core::sync::atomic::Ordering;
                    let ms = gpu::G15_IDLE_RELEASE_MS.load(Ordering::Relaxed);
                    let n = gpu::G15_IDLE_RELEASES.load(Ordering::Relaxed);
                    writeln!(f, "{ms} {n}")
                },
                &|g: &Arc<dyn gpu::GpuManager>, r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let ms = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    g.g15_idle_release_set(ms)
                },
            ),
            GFP_KERNEL,
        )?;

        let cpu_ceiling = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_cpu_ceiling_khz",
                Ok::<_, Error>(()),
                &|(): &(), f| {
                    use crate::cpuceil::{
                        CEILING_KHZ, CPU_BUSY, CPU_SHARES, ENGAGED, FED, HELD, JUDGED,
                        LAST_CPU_PERMILLE, LAST_PERMILLE,
                    };
                    use core::sync::atomic::Ordering;
                    let khz = CEILING_KHZ.load(Ordering::Relaxed);
                    let last = LAST_PERMILLE.load(Ordering::Relaxed);
                    let fed = FED.load(Ordering::Relaxed);
                    let judged = JUDGED.load(Ordering::Relaxed);
                    let held = HELD.load(Ordering::Relaxed);
                    let cpu = LAST_CPU_PERMILLE.load(Ordering::Relaxed);
                    let busy = CPU_BUSY.load(Ordering::Relaxed);
                    let n = ENGAGED.load(Ordering::Relaxed);
                    write!(f, "{khz} {last} {cpu} {fed} {judged} {busy} {held}")?;
                    for (tag, row) in ["off", "on"].iter().zip(CPU_SHARES.iter()) {
                        write!(f, " {tag}")?;
                        for (i, c) in row.iter().enumerate() {
                            let sep = if i == 0 { ':' } else { ',' };
                            write!(f, "{sep}{}", c.load(Ordering::Relaxed))?;
                        }
                    }
                    writeln!(f, " {n}")
                },
                &|(): &(), r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let khz = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    // A kHz clock no CPU here goes past; 0 for none.
                    if khz > 10_000_000 {
                        return Err(EINVAL);
                    }
                    use core::sync::atomic::Ordering;
                    crate::cpuceil::CEILING_KHZ.store(khz, Ordering::Relaxed);
                    // A new switch starts the ceiling's back-off again.
                    crate::cpuceil::SWITCHES.fetch_add(1, Ordering::Release);
                    Ok(())
                },
            ),
            GFP_KERNEL,
        )?;

        let cooling = match crate::cooling::Cooling::new(pdev.as_ref().as_raw(), gpu.clone()) {
            Ok(c) => Some(c),
            Err(e) => {
                dev_warn!(pdev.as_ref(), "No cooling device: {:?}\n", e);
                None
            }
        };
        let hwmon = match crate::hwmon::Hwmon::new(pdev.as_ref().as_raw(), gpu.clone()) {
            Ok(h) => Some(h),
            Err(e) => {
                dev_warn!(pdev.as_ref(), "No hwmon device: {:?}\n", e);
                None
            }
        };

        let s2r = S2r::new(pdev, gpu.clone())?;
        let data = try_pin_init!(AsahiDrmRegistrationData { gpu, resources });

        // SAFETY: `reg` is stored in `AsahiPlatformDriverData` and dropped when the driver is
        // unbound; it is never forgotten.
        let reg = unsafe { drm::Registration::new(pdev.as_ref(), drm, data, 0)? };

        let driver = AsahiPlatformDriverData {
            _perf: perf,
            _jobs: jobs,
            _perfctr: perfctr,
            _perfctr_rings: perfctr_rings,
            _poll_slow: poll_slow,
            _cl_order: cl_order,
            _pb_ahead: pb_ahead,
            _in_unwrap: in_unwrap,
            _fence_order: fence_order,
            _xq: xq,
            _spare: spare,
            _in_own: in_own,
            _util_target: util_target,
            _se_governor: se_governor,
            _idle_release: idle_release,
            _cpu_ceiling: cpu_ceiling,
            _cooling: cooling,
            _hwmon: hwmon,
            _debugfs: debugfs,
            _device: reg.device().into(),
            _reg: reg,
            _poller: stop,
            _ceiling: ceiling_stop,
            _mains: gpu::G15Mains::new()?,
            _irqs: irqs,
            s2r,
        };

        Ok(driver)
    }
}
