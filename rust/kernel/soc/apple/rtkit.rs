// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Support for Apple RTKit coprocessors.
//!
//! C header: [`include/linux/soc/apple/rtkit.h`](../../../../include/linux/gpio/driver.h)

use crate::{
    bindings,
    device,
    error::{
        from_err_ptr,
        from_result,
        to_result, //
    },
    io::{
        register,
        Io,
        IoSysMap,
        Region, //
    },
    prelude::*,
    str::CStrExt,
    types::{
        ForeignOwnable,
        ScopeGuard, //
    }, //
};

use core::marker::PhantomData;
use core::ptr;
use macros::vtable;

register! {
    /// ASC CPU control register
    pub ASC_CPU_CONTROL(u32) @ 0x44 {
        /// CPU run bit.
        4:4 cpu_run;
    }
}

/// Trait to represent allocatable buffers for the RTKit core.
///
/// Users must implement this trait for their own representation of those allocations.
pub trait Buffer {
    /// Returns the IOVA (virtual address) of the buffer from RTKit's point of view, or an error if
    /// unavailable.
    fn iova(&self) -> Result<usize>;

    /// Returns a mutable byte slice of the buffer contents, or an
    /// error if unavailable.
    fn buf(&mut self) -> Result<IoSysMap<'_, Region>>;
}

/// Callback operations for an RTKit client.
#[vtable]
pub trait Operations {
    /// Arbitrary user context type.
    type Data: ForeignOwnable + Send + Sync;

    /// Type representing an allocated buffer for RTKit.
    type Buffer: Buffer;

    /// Called when RTKit crashes.
    fn crashed(_data: <Self::Data as ForeignOwnable>::Borrowed<'_>, _crashlog: Option<&[u8]>) {}

    /// Called when a message was received on a non-system endpoint. Called in non-IRQ context.
    fn recv_message(
        _data: <Self::Data as ForeignOwnable>::Borrowed<'_>,
        _endpoint: u8,
        _message: u64,
    ) {
    }

    /// Called in IRQ context when a message was received on a non-system endpoint.
    ///
    /// Must return `true` if the message is handled, or `false` to process it in
    /// the handling thread.
    fn recv_message_early(
        _data: <Self::Data as ForeignOwnable>::Borrowed<'_>,
        _endpoint: u8,
        _message: u64,
    ) -> bool {
        false
    }

    /// Allocate a buffer for use by RTKit.
    fn shmem_alloc(
        _data: <Self::Data as ForeignOwnable>::Borrowed<'_>,
        _size: usize,
    ) -> Result<Self::Buffer> {
        Err(EINVAL)
    }

    /// Map an existing buffer used by RTKit at a device-specified virtual address.
    fn shmem_map(
        _data: <Self::Data as ForeignOwnable>::Borrowed<'_>,
        _iova: usize,
        _size: usize,
    ) -> Result<Self::Buffer> {
        Err(EINVAL)
    }
}

/// Represents `struct apple_rtkit *`.
///
/// # Invariants
///
/// The rtk pointer is valid.
/// The data pointer is a valid pointer from T::Data::into_foreign().
pub struct RtKit<T: Operations> {
    rtk: *mut bindings::apple_rtkit,
    data: *mut core::ffi::c_void,
    _p: PhantomData<T>,
}

unsafe extern "C" fn crashed_callback<T: Operations>(
    cookie: *mut core::ffi::c_void,
    crashlog: *const core::ffi::c_void,
    crashlog_size: usize,
) {
    let crashlog = if !crashlog.is_null() && crashlog_size > 0 {
        // SAFETY: The crashlog is either missing or a byte buffer of the specified size
        Some(unsafe { core::slice::from_raw_parts(crashlog as *const u8, crashlog_size) })
    } else {
        None
    };
    // SAFETY: cookie is always a T::Data in this API
    T::crashed(unsafe { T::Data::borrow(cookie.cast()) }, crashlog);
}

unsafe extern "C" fn recv_message_callback<T: Operations>(
    cookie: *mut core::ffi::c_void,
    endpoint: u8,
    message: u64,
) {
    // SAFETY: cookie is always a T::Data in this API
    T::recv_message(unsafe { T::Data::borrow(cookie.cast()) }, endpoint, message);
}

unsafe extern "C" fn recv_message_early_callback<T: Operations>(
    cookie: *mut core::ffi::c_void,
    endpoint: u8,
    message: u64,
) -> bool {
    // SAFETY: cookie is always a T::Data in this API
    T::recv_message_early(unsafe { T::Data::borrow(cookie.cast()) }, endpoint, message)
}

unsafe extern "C" fn shmem_setup_callback<T: Operations>(
    cookie: *mut core::ffi::c_void,
    bfr: *mut bindings::apple_rtkit_shmem,
) -> core::ffi::c_int {
    // SAFETY: `bfr` is a valid buffer
    let bfr_mut = unsafe { &mut *bfr };

    from_result(|| {
        let mut buf = if bfr_mut.iova != 0 {
            bfr_mut.is_mapped = true;
            T::shmem_map(
                // SAFETY: `cookie` came from a previous call to `into_foreign`.
                unsafe { T::Data::borrow(cookie.cast()) },
                bfr_mut.iova as usize,
                bfr_mut.size,
            )?
        } else {
            bfr_mut.is_mapped = false;
            // SAFETY: `cookie` came from a previous call to `into_foreign`.
            T::shmem_alloc(unsafe { T::Data::borrow(cookie.cast()) }, bfr_mut.size)?
        };

        let iova = buf.iova()?;
        let IoSysMap::Sys(sysmem) = buf.buf()? else {
            return Err(EINVAL);
        };

        if sysmem.size() < bfr_mut.size {
            return Err(ENOMEM);
        }

        bfr_mut.iova = iova as u64;
        bfr_mut.buffer = sysmem.as_ptr() as *mut _;

        // Now box the returned buffer type and stash it in the private pointer of the
        // `apple_rtkit_shmem` struct for safekeeping.
        let boxed = KBox::new(buf, GFP_KERNEL)?;
        bfr_mut.private = KBox::into_raw(boxed) as *mut _;
        Ok(0)
    })
}

unsafe extern "C" fn shmem_destroy_callback<T: Operations>(
    _cookie: *mut core::ffi::c_void,
    bfr: *mut bindings::apple_rtkit_shmem,
) {
    // SAFETY: `bfr` is a valid buffer
    let bfr_mut = unsafe { &mut *bfr };
    if !bfr_mut.private.is_null() {
        // SAFETY: Per shmem_setup_callback, this has to be a pointer to a Buffer if it is set.
        unsafe {
            core::mem::drop(KBox::from_raw(bfr_mut.private as *mut T::Buffer));
        }
        bfr_mut.private = core::ptr::null_mut();
    }
}

impl<T: Operations> RtKit<T> {
    const VTABLE: bindings::apple_rtkit_ops = bindings::apple_rtkit_ops {
        crashed: Some(crashed_callback::<T>),
        recv_message: Some(recv_message_callback::<T>),
        recv_message_early: Some(recv_message_early_callback::<T>),
        shmem_setup: if T::HAS_SHMEM_ALLOC || T::HAS_SHMEM_MAP {
            Some(shmem_setup_callback::<T>)
        } else {
            None
        },
        shmem_destroy: if T::HAS_SHMEM_ALLOC || T::HAS_SHMEM_MAP {
            Some(shmem_destroy_callback::<T>)
        } else {
            None
        },
    };

    /// Creates a new RTKit client for a given device and optional mailbox name or index.
    pub fn new(
        dev: &device::Device,
        mbox_name: Option<&'static CStr>,
        mbox_idx: usize,
        data: T::Data,
    ) -> Result<Self> {
        let ptr: *mut crate::ffi::c_void = data.into_foreign().cast();
        let guard = ScopeGuard::new(|| {
            // SAFETY: `ptr` came from a previous call to `into_foreign`.
            unsafe { T::Data::from_foreign(ptr.cast()) };
        });
        // SAFETY: `dev` is valid by its type invarants and otherwise his just
        //          calls the C init function.
        let rtk = unsafe {
            from_err_ptr(bindings::apple_rtkit_init(
                dev.as_raw(),
                ptr,
                match mbox_name {
                    Some(s) => s.as_char_ptr(),
                    None => ptr::null(),
                },
                mbox_idx.try_into()?,
                &Self::VTABLE,
            ))
        }?;

        guard.dismiss();
        // INVARIANT: `rtk` and `data` are valid here.
        Ok(Self {
            rtk,
            data: ptr,
            _p: PhantomData,
        })
    }

    /// Boots (wakes up) the RTKit coprocessor.
    pub fn wake(self: Pin<&mut Self>) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_wake(self.rtk) })
    }

    /// Sleeps the coprocessor as macOS's RTBuddy does before it stops its CPU: SetIOPPower(0x201)
    /// alone, waiting for the ack.
    pub fn iop_sleep(self: Pin<&mut Self>) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_iop_sleep(self.rtk) })
    }

    /// Leaves the PMP's sleep to the boot CPU's last step of a suspend to RAM: true when it takes it.
    pub fn s2r_later(self: Pin<&mut Self>) -> bool {
        // SAFETY: `rtk` is valid per the type invariant and outlives the suspend: its driver is
        // bound and suspended until the resume. A PMP that comes back is told the AP's state too.
        unsafe {
            if bindings::apple_s2ram_pmp_way() != 0 {
                bindings::apple_s2ram_pmp_later(self.rtk, Some(bindings::apple_rtkit_sleep_atomic))
            } else {
                bindings::apple_s2ram_pmp_later(
                    self.rtk,
                    Some(bindings::apple_rtkit_iop_sleep_atomic),
                )
            }
        }
    }

    /// Wakes a coprocessor slept by [`Self::iop_sleep`] with its CPU left running: SetIOPPower
    /// 0x220, acked with ON, as macOS's `wakeQuiesced` does.
    pub fn iop_wake(self: Pin<&mut Self>) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_iop_wake(self.rtk) })
    }

    /// The mailbox's receive enable off after [`Self::iop_sleep`] and on before [`Self::iop_wake`],
    /// as RTBuddy's stopCPU and startCPUWithOptions do. Returns the I2A control word before.
    pub fn mbox_recv(self: Pin<&mut Self>, on: bool) -> u32 {
        // SAFETY: `rtk` is valid per the type invariant.
        unsafe { bindings::apple_rtkit_mbox_recv(self.rtk, on) }
    }

    /// Takes one RTKit keep-awake reference on the co-processor.
    pub fn hold_awake(self: Pin<&mut Self>) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_hold_awake(self.rtk) })
    }

    /// Drops one RTKit keep-awake reference ([`RtKit::hold_awake`]'s), so the co-processor's power
    /// thread may hibernate it at idle once none is left.
    pub fn release_awake(self: Pin<&mut Self>) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_release_awake(self.rtk) })
    }

    /// Tells the co-processor the AP sleeps (AP power state 0x201, its state kept) or is awake
    /// again (0x20), and waits for the echo: management type 0xB only, the co-processor's own
    /// (IOP) power state untouched. While the AP state is not 0x20 no message reaches a non-system
    /// endpoint.
    pub fn set_ap_asleep(self: Pin<&mut Self>, asleep: bool) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_set_ap_asleep(self.rtk, asleep) })
    }

    /// [`RtKit::set_ap_asleep`]'s request alone, its echo not waited for:
    /// [`RtKit::ap_asleep_acked`] looks for it. For a client whose
    /// [`Operations::recv_message`] takes a lock the client holds while it sends: RTKit handles
    /// the echo in order with the endpoints' messages on one work queue, so a handler queued ahead
    /// of it, waiting for that lock, holds it back until the lock is dropped.
    pub fn send_ap_asleep(self: Pin<&mut Self>, asleep: bool) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_send_ap_asleep(self.rtk, asleep) })
    }

    /// Whether the echo of the last [`RtKit::send_ap_asleep`] came, the mailbox polled first;
    /// `EINVAL` when it came with another state than the one asked.
    pub fn ap_asleep_acked(self: Pin<&mut Self>, asleep: bool) -> Result<bool> {
        // SAFETY: `rtk` is valid per the type invariant.
        let ret = unsafe { bindings::apple_rtkit_ap_asleep_acked(self.rtk, asleep) };
        to_result(ret)?;
        Ok(ret > 0)
    }

    /// [tr] Whether the co-processor crashed.
    pub fn is_crashed(&self) -> bool {
        // SAFETY: `rtk` is valid per the type invariant.
        unsafe { bindings::apple_rtkit_is_crashed(self.rtk) }
    }

    /// The AP's 0x20 to a co-processor that [`RtKit::s2r_later`]'s sleep told 0x201, once it is on
    /// again; false when none is due. [`RtKit::ap_asleep_acked`] looks for the echo.
    pub fn send_ap_awake(self: Pin<&mut Self>) -> Result<bool> {
        // SAFETY: `rtk` is valid per the type invariant.
        let ret = unsafe { bindings::apple_rtkit_send_ap_awake(self.rtk) };
        to_result(ret)?;
        Ok(ret > 0)
    }

    /// Sends the co-processor's sleep with its state kept (IOP power state 0x201, as macOS's
    /// RTBuddy for a co-processor it power-manages), its ack not waited for:
    /// [`RtKit::iop_sleep_acked`] looks for it, as [`RtKit::send_ap_asleep`]'s.
    pub fn send_iop_sleep(self: Pin<&mut Self>) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_send_iop_sleep(self.rtk) })
    }

    /// Whether the ack of [`RtKit::send_iop_sleep`] came with a sleeping state, the mailbox
    /// polled first; `EINVAL` when it came with another.
    pub fn iop_sleep_acked(self: Pin<&mut Self>) -> Result<bool> {
        // SAFETY: `rtk` is valid per the type invariant.
        let ret = unsafe { bindings::apple_rtkit_iop_sleep_acked(self.rtk) };
        to_result(ret)?;
        Ok(ret > 0)
    }

    /// The receive side, to stop with [`RxSide::stop`] without the lock that guards this
    /// [`RtKit`]: the stop waits for the endpoint handlers, which may take that lock.
    pub fn rx_side(&self) -> RxSide {
        RxSide(self.rtk)
    }

    /// Before the co-processor's CPU starts again after its sleep: the mailbox back up and the
    /// restart's handshake expected, its buffers kept.
    pub fn prepare_resume(self: Pin<&mut Self>) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_prepare_resume(self.rtk) })
    }

    /// Whether the restarted co-processor acked on, the mailbox polled first: `None` while
    /// not yet, `Some(false)` back in place, `Some(true)` back through a hello, whose
    /// started endpoints were started again. The AP's power state is the co-processor's own,
    /// kept, and is not sent again.
    pub fn iop_resumed(self: Pin<&mut Self>) -> Result<Option<bool>> {
        // SAFETY: `rtk` is valid per the type invariant.
        let ret = unsafe { bindings::apple_rtkit_iop_resumed(self.rtk) };
        to_result(ret)?;
        Ok(match ret {
            0 => None,
            1 => Some(false),
            _ => Some(true),
        })
    }

    /// Waits for the RTKit coprocessor to finish booting.
    pub fn boot(self: Pin<&mut Self>) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_boot(self.rtk) })
    }

    /// Starts a non-system endpoint.
    pub fn start_endpoint(self: Pin<&mut Self>, endpoint: u8) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe { bindings::apple_rtkit_start_ep(self.rtk, endpoint) })
    }

    /// Sends a message to a given endpoint.
    pub fn send_message(self: Pin<&mut Self>, endpoint: u8, message: u64) -> Result {
        // SAFETY: `rtk` is valid per the type invariant.
        to_result(unsafe {
            bindings::apple_rtkit_send_message(self.rtk, endpoint, message, ptr::null_mut(), false)
        })
    }

    /// Checks if an endpoint is present
    pub fn has_endpoint(self: Pin<&mut Self>, endpoint: u8) -> bool {
        unsafe { bindings::apple_rtkit_has_endpoint(self.rtk, endpoint) }
    }
}

/// An [`RtKit`]'s receive side ([`RtKit::rx_side`]), used without the lock that guards it.
#[derive(Clone, Copy)]
pub struct RxSide(*mut bindings::apple_rtkit);

impl RxSide {
    /// Stops the mailbox, refuses later sends and waits until every message already received
    /// has been handled.
    ///
    /// # Safety
    ///
    /// The [`RtKit`] this came from is not dropped before this returns. The caller holds no
    /// lock its endpoint handlers take.
    pub unsafe fn stop(self) {
        // SAFETY: the pointer is valid while its `RtKit` lives, per the safety requirements;
        // `apple_rtkit_rx_stop` takes the mailbox's own locks only.
        unsafe { bindings::apple_rtkit_rx_stop(self.0) }
    }
}

// SAFETY: `RxSide::stop` may run on any thread: the C function serialises on its own.
unsafe impl Send for RxSide {}

// SAFETY: `RtKit` operations require a mutable reference
unsafe impl<T: Operations> Sync for RtKit<T> {}

// SAFETY: `RtKit` operations require a mutable reference
unsafe impl<T: Operations> Send for RtKit<T> {}

impl<T: Operations> Drop for RtKit<T> {
    fn drop(&mut self) {
        // SAFETY: The pointer is valid by the type invariant.
        unsafe { bindings::apple_rtkit_free(self.rtk) };

        // Free context data.
        //
        // SAFETY: This matches the call to `into_foreign` from `new` in the success case.
        unsafe { T::Data::from_foreign(self.data.cast()) };
    }
}
