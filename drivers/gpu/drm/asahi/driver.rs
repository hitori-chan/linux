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
    /// debugfs `asahi/g15_idle_release_ms`: the idle release's spell
    /// (`gpu::G15_IDLE_RELEASE_MS`), set at runtime; read, it gives the
    /// spell and the releases so far.
    _idle_release: Pin<KBox<debugfs::File<Arc<dyn gpu::GpuManager>>>>,
    /// debugfs `asahi/g15_sleep_mode`: `gpu::G15_SLEEP_MODE`, read and set
    /// at runtime.
    _sleep_mode: Pin<KBox<debugfs::File<SleepKnob>>>,
    /// The GPU, for the system sleep callbacks.
    gpu: Arc<dyn gpu::GpuManager>,
    /// The GPU's power cycle after a sleep that left the firmware held asleep.
    pd_cycle: PdCycle,
    _debugfs: debugfs::Dir,
    /// The GPU as a thermal cooling device, when it could register.
    _cooling: Option<crate::cooling::Cooling>,
    _device: ARef<AsahiDrmDevice>,
    _reg: drm::Registration<'bound, AsahiDrmDriver>,
    /// Stops the G15 completion poller, after the DRM device goes and
    /// before the interrupts.
    _poller: G15PollerStop,
    /// G15's interrupts 0 and 4, freed after the DRM device goes.
    _irqs: Pin<KBox<G15Irqs<'bound>>>,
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

/// A power cycle of the GPU's domains after a system sleep that left the
/// firmware held asleep, one aborted before genpd's power-off
/// (`drivers/soc/apple/pd-cycle.c`); then the wake runs again.
struct PdCycle {
    handle: *mut bindings::apple_pd_cycle,
    _ctx: KBox<PdCycleCtx>,
}

struct PdCycleCtx {
    pdev: *mut bindings::platform_device,
    gpu: Arc<dyn gpu::GpuManager>,
}

// SAFETY: The context is written before the registration and only read after
// it; the helper's functions may be called from any thread.
unsafe impl Send for PdCycle {}
// SAFETY: As for `Send`.
unsafe impl Sync for PdCycle {}

impl PdCycle {
    fn new(pdev: &platform::Device<Core<'_>>, gpu: Arc<dyn gpu::GpuManager>) -> Result<Self> {
        let dev = pdev.as_ref().as_raw();
        // SAFETY: A platform device's `struct device` is embedded in its
        // `struct platform_device`.
        let raw = unsafe { kernel::container_of!(dev, bindings::platform_device, dev) };
        let ctx = KBox::new(
            PdCycleCtx {
                pdev: raw,
                gpu,
            },
            GFP_KERNEL,
        )?;
        let data = core::ptr::from_ref::<PdCycleCtx>(&ctx).cast_mut().cast();
        // SAFETY: `dev` is bound for the call; `data` lives in `_ctx`, which
        // outlives the registration.
        let handle = kernel::error::from_err_ptr(unsafe {
            bindings::apple_pd_cycle_register(dev, Some(Self::after), data)
        })?;
        Ok(Self { handle, _ctx: ctx })
    }

    /// A cycle at the end of the system sleep this is called in.
    fn request(&self) {
        // SAFETY: The handle is registered until `drop`.
        unsafe { bindings::apple_pd_cycle_request(self.handle) }
    }

    /// # Safety
    ///
    /// `data` is the [`PdCycleCtx`] given to the registration, and the caller
    /// holds the device's lock.
    unsafe extern "C" fn after(data: *mut core::ffi::c_void, on: bool) {
        // SAFETY: `data` is the context, alive until the unregistration.
        let ctx = unsafe { &*data.cast::<PdCycleCtx>() };
        // Off: the domain is off with the registers' gate perhaps open (the
        // wake before the cycle opened it), so the gate closes; every wake
        // checks the domain first, and each sleep that leaves it off or the
        // firmware held asleep asks for another cycle.
        ctx.gpu.sleep_power(on);
        if !on {
            return;
        }
        // SAFETY: The device is bound while this is registered, and the helper
        // holds its lock.
        let dev = unsafe { &*ctx.pdev.cast::<platform::Device<Core<'_>>>() };
        // The failures are logged where they happen.
        let _ = ctx.gpu.sleep_wake(
            &|| regs::Resources::start_cpu(dev),
            &|| regs::Resources::stop_cpu(dev, 50),
        );
    }
}

impl Drop for PdCycle {
    fn drop(&mut self) {
        // SAFETY: Registered in `new`, unregistered once.
        unsafe { bindings::apple_pd_cycle_unregister(self.handle) }
    }
}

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

/// debugfs `asahi/g15_sleep_mode`'s data: mode 1 takes the device off the
/// wakeup path, so genpd powers its domains off at system sleep, the power
/// cycle that restarts the firmware's CPU; mode 0 puts it back on.
struct SleepKnob {
    dev: ARef<kernel::device::Device>,
    off_wakeup_path: core::sync::atomic::AtomicBool,
}

impl SleepKnob {
    fn set(&self, mode: u32) -> Result {
        use core::sync::atomic::Ordering::Relaxed;
        if mode > 1 {
            return Err(EINVAL);
        }
        let off = mode == 1;
        if self.off_wakeup_path.swap(off, Relaxed) != off {
            // SAFETY: `dev` is a valid device for the knob's lifetime.
            unsafe {
                if off {
                    kernel::bindings::device_wakeup_disable(self.dev.as_raw());
                } else {
                    kernel::error::to_result(kernel::bindings::device_wakeup_enable(
                        self.dev.as_raw(),
                    ))?;
                }
            }
        }
        gpu::G15_SLEEP_MODE.store(mode, Relaxed);
        Ok(())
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

    /// Device probe function.
    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        debug::update_debug_flags();

        dev_info!(pdev.as_ref(), "Probing...\n");

        let cfg = info.ok_or(ENODEV)?;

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
        // GPU's power itself. Only `asahi.g15_sleep_mode` 1, which puts the
        // firmware to sleep first, takes the device off that path.
        let sleep_mode = crate::module_parameters::g15_sleep_mode.value().min(1);
        gpu::G15_SLEEP_MODE.store(sleep_mode, core::sync::atomic::Ordering::Relaxed);
        // SAFETY: `pdev` is a valid, bound device for the whole call.
        unsafe {
            kernel::bindings::device_set_wakeup_capable(pdev.as_ref().as_raw(), true);
            if sleep_mode != 1 {
                kernel::error::to_result(kernel::bindings::device_wakeup_enable(
                    pdev.as_ref().as_raw(),
                ))?;
            }
        }

        dev_info!(pdev.as_ref(), "Firmware compat {:?}\n", &compat[..]);

        let drm = drm::UnregisteredDevice::<AsahiDrmDriver>::new(pdev, Ok(()))?;

        let gpu = match (cfg.gpu_gen, cfg.gpu_variant, compat.as_slice()) {
            // macOS 27.2's firmware: G15C only, as 27.2's G15S and G15G
            // magics and layouts are not known (spec/agx-g15c/boot.md#the-boot-handshake-on-272).
            (hw::GpuGen::G15, hw::GpuVariant::C, &[27, 2, 0]) => {
                gpu::GpuManagerG15V27_2::new(&drm, &resources, cfg)? as Arc<dyn gpu::GpuManager>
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

        let sleep_knob = SleepKnob {
            dev: pdev.as_ref().into(),
            off_wakeup_path: core::sync::atomic::AtomicBool::new(sleep_mode == 1),
        };
        let sleep_mode_file = KBox::pin_init(
            debugfs.read_write_callback_file(
                c"g15_sleep_mode",
                Ok::<_, Error>(sleep_knob),
                &|_: &SleepKnob, f| {
                    let m = gpu::G15_SLEEP_MODE.load(core::sync::atomic::Ordering::Relaxed);
                    writeln!(f, "{m}")
                },
                &|k: &SleepKnob, r| {
                    let mut buf = [0u8; 12];
                    let n = r.len();
                    if n > buf.len() {
                        return Err(EINVAL);
                    }
                    r.read_slice(&mut buf[..n])?;
                    let m = core::str::from_utf8(&buf[..n])
                        .map_err(|_| EINVAL)?
                        .trim()
                        .parse::<u32>()
                        .map_err(|_| EINVAL)?;
                    k.set(m)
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

        let sleep_gpu = gpu.clone();
        let pd_cycle = PdCycle::new(pdev, gpu.clone())?;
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
            _in_own: in_own,
            _idle_release: idle_release,
            _sleep_mode: sleep_mode_file,
            gpu: sleep_gpu,
            pd_cycle,
            _cooling: cooling,
            _debugfs: debugfs,
            _device: reg.device().into(),
            _reg: reg,
            _poller: stop,
            _irqs: irqs,
        };

        Ok(driver)
    }

    const HAS_SUSPEND: bool = true;
    const HAS_RESUME: bool = true;

    /// With `asahi.g15_sleep_mode` 1, the firmware sleeps and its CPU stops
    /// (`GpuManager::sleep_enter`), and genpd's power-off at `suspend_noirq`
    /// is what restarts it at the wake; with 0, nothing, as before. Only for
    /// a suspend: hibernation's freeze runs this too, and its thaw has no
    /// power cycle.
    fn suspend<'bound>(
        dev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        if gpu::G15_SLEEP_MODE.load(core::sync::atomic::Ordering::Relaxed) == 0 {
            return Ok(());
        }
        // Clearing RUN does not reset the coprocessor's CPU, which parks in
        // a `wfi` loop after its sleep's ack: only its domain's power cycle
        // restarts it, and genpd keeps the domain on for a device on the
        // wakeup path (its sysfs `power/wakeup` set again since the knob).
        // SAFETY: `dev` is a valid, bound device for the whole call.
        if unsafe { kernel::bindings::device_may_wakeup(dev.as_ref().as_raw()) } {
            dev_warn!(
                dev.as_ref(),
                "G15: the firmware runs through this sleep: the GPU is on the wakeup path, its domain stays on\n"
            );
            return Ok(());
        }
        // AppleA7IOP::stopCPU polls 10 ms for the idle.
        this.gpu
            .sleep_enter(&|| regs::Resources::stop_cpu(dev, 50))
    }

    /// Starts the firmware again if `suspend` put it to sleep.
    fn resume<'bound>(
        dev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        let woke = this.gpu.sleep_wake(
            &|| regs::Resources::start_cpu(dev),
            &|| regs::Resources::stop_cpu(dev, 50),
        );
        // A sleep aborted before the domain went off, or one whose resume did
        // not power it on: cycle it once the system is awake, and wake again.
        if this.gpu.sleep_held() {
            this.pd_cycle.request();
        }
        woke
    }
}
