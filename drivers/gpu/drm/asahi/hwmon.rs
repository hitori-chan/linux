// SPDX-License-Identifier: GPL-2.0-only

//! The GPU's energy as a hwmon sensor: `energy1_input` in µJ, labelled `GPU`, under the GPU's
//! device, where xe puts its own.
//!
//! It is the firmware's energy counter, the one the cooling device reads and macOS reports as
//! IOReport's `GPU Energy` and powermetrics' GPU power, so it covers the GPU's own rails: not the
//! memory, the fabric or the regulators' loss.

use crate::gpu;
use kernel::{
    bindings,
    error::from_err_ptr,
    ffi::{c_char, c_int, c_long, c_void},
    prelude::*,
    sync::Arc,
};

struct Inner {
    gpu: Arc<dyn gpu::GpuManager>,
}

const ENERGY: bindings::hwmon_sensor_types = bindings::hwmon_sensor_types_hwmon_energy;
const INPUT: u32 = bindings::hwmon_energy_attributes_hwmon_energy_input;
const LABEL: u32 = bindings::hwmon_energy_attributes_hwmon_energy_label;

/// # Safety
///
/// Called by the hwmon core with the device [`Hwmon::new`] registered and valid pointers.
unsafe extern "C" fn read(
    dev: *mut bindings::device,
    ty: bindings::hwmon_sensor_types,
    attr: u32,
    _channel: c_int,
    val: *mut c_long,
) -> c_int {
    if ty != ENERGY || attr != INPUT {
        return EOPNOTSUPP.to_errno();
    }
    // SAFETY: The hwmon core passes its device, whose data is the `Inner` that outlives the
    // registration: `Hwmon::drop` unregisters, which waits for the readers, before it is freed.
    let i = unsafe { &*bindings::dev_get_drvdata(dev).cast::<Inner>() };
    // SAFETY: The hwmon core passes a valid pointer.
    unsafe { *val = (i.gpu.energy_nj() / 1000) as c_long };
    0
}

/// # Safety
///
/// Called by the hwmon core with the device [`Hwmon::new`] registered and valid pointers.
unsafe extern "C" fn read_string(
    _dev: *mut bindings::device,
    ty: bindings::hwmon_sensor_types,
    attr: u32,
    _channel: c_int,
    s: *mut *const c_char,
) -> c_int {
    if ty != ENERGY || attr != LABEL {
        return EOPNOTSUPP.to_errno();
    }
    // SAFETY: The hwmon core passes a valid pointer; the string is static.
    unsafe { *s = c"GPU".as_char_ptr() };
    0
}

static OPS: bindings::hwmon_ops = bindings::hwmon_ops {
    visible: 0o444,
    is_visible: None,
    read: Some(read),
    read_string: Some(read_string),
    write: None,
};

/// The chip's description, read-only and holding only pointers to statics.
#[repr(transparent)]
struct Static<T>(T);
// SAFETY: Every `Static` is immutable and points only at other immutable statics.
unsafe impl<T> Sync for Static<T> {}

static CONFIG: [u32; 2] = [(1 << INPUT) | (1 << LABEL), 0];
static INFO: Static<bindings::hwmon_channel_info> = Static(bindings::hwmon_channel_info {
    type_: ENERGY,
    config: (&raw const CONFIG).cast::<u32>(),
});
static LIST: Static<[*const bindings::hwmon_channel_info; 2]> =
    Static([&raw const INFO.0, core::ptr::null()]);
static CHIP: Static<bindings::hwmon_chip_info> = Static(bindings::hwmon_chip_info {
    ops: &raw const OPS,
    info: (&raw const LIST.0).cast::<*const bindings::hwmon_channel_info>(),
});

/// The registered hwmon device, for the driver's life.
pub(crate) struct Hwmon {
    hdev: *mut bindings::device,
    _inner: KBox<Inner>,
}

// SAFETY: The hwmon core's handle may be unregistered from any thread.
unsafe impl Send for Hwmon {}
// SAFETY: `Hwmon` exposes nothing but its drop.
unsafe impl Sync for Hwmon {}

impl Hwmon {
    /// Registers the GPU of `dev`'s energy as a hwmon device under it.
    pub(crate) fn new(dev: *mut bindings::device, gpu: Arc<dyn gpu::GpuManager>) -> Result<Self> {
        let inner = KBox::new(Inner { gpu }, GFP_KERNEL)?;
        // SAFETY: `dev` is the bound device, the name and `CHIP` are static, and `inner` outlives
        // the registration: `Hwmon::drop` unregisters before it is freed.
        let hdev = from_err_ptr(unsafe {
            bindings::hwmon_device_register_with_info(
                dev,
                c"asahi".as_char_ptr(),
                core::ptr::from_ref::<Inner>(&inner).cast_mut().cast::<c_void>(),
                &CHIP.0,
                core::ptr::null_mut(),
            )
        })?;
        Ok(Self {
            hdev,
            _inner: inner,
        })
    }
}

impl Drop for Hwmon {
    fn drop(&mut self) {
        // SAFETY: `hdev` was registered in `new` and is unregistered once.
        unsafe { bindings::hwmon_device_unregister(self.hdev) };
    }
}
