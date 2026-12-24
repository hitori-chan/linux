// SPDX-License-Identifier: GPL-2.0-only OR MIT
#![recursion_limit = "2048"]

//! Apple PMP driver
//!
//! Copyright (C) The Asahi Linux Contributors

use kernel::{
    bindings,
    device::{
        self,
        Core, //
    },
    dma::{
        Coherent,
        CoherentBox, //
    },
    error::to_result,
    io::{
        io_project,
        Io,
        IoBase,
        IoSysMap,
        Mmio,
        Region, //
    },
    kvec,
    module_platform_driver,
    new_mutex,
    of,
    platform,
    prelude::*,
    soc::apple::rtkit::{
        self,
        ASC_CPU_CONTROL, //
    },
    str::CString,
    sync::{
        aref::ARef,
        Arc,
        Mutex, //
    },
    time::{
        delay::fsleep,
        Delta, //
    },
    transmute::{
        AsBytes,
        FromBytes, //
    },
    types::ForeignOwnable, //
};

const PMP_MMIO_SIZE: usize = 0x80000;
/// The whole firmware region iBoot loads the image into (the nub's `region-size`). The image's
/// header at `BOOTARGS_OFFSET` places its boot args: 14.8.3's at 0x71800, inside the first
/// `PMP_MMIO_SIZE` bytes, 27.2's at 0x835c0, past them.
const PMP_REGION_SIZE: usize = 0x100000;
const ASC_MMIO_SIZE: usize = 0x4000;
const BOOTARGS_OFFSET: usize = 0x22c;
const BOOTARGS_SIZE: usize = 0x230;
const PMP_ENDPOINT: u8 = 0x20;
const OPC_GET_IOVA_TABLE: u64 = 0x10;
const OPC_MALLOC: u64 = 0x12;
const OPC_FREE: u64 = 0x14;
const OPC_SET_BUF: u64 = 0x30;
const OPC_REGISTER_IOREG: u64 = 0x32;
const OPC_SET_IOREG: u64 = 0x34;
const OPC_SET_ENTRY: u64 = 0x36;
const OPC_ACK_MASK: u64 = 0x1;
const OPC_SHIFT: u32 = 48;
const MALLOC_SIZE_MASK: u64 = 0xFFFFFF;
const MSG_IOVA_MASK: u64 = 0xFFFFFFFFFFFF;
const SET_IOREG_INDEX_MASK: u64 = 0xFFFF;
const PIO_VM_BASE: u64 = 0xc0000000;
const PIO_GRANULARITY: u64 = 0x1000000;

const fn from_fourcc(b: &[u8; 4]) -> u32 {
    b[3] as u32 | (b[2] as u32) << 8 | (b[1] as u32) << 16 | (b[0] as u32) << 24
}

/// The bytes `range` of the firmware region, through a view of its first `N` bytes: `EINVAL`
/// when fewer are mapped, `ERANGE` when the range runs past them.
fn region_bytes<'a, const N: usize>(
    pmp_mmio: Mmio<'a, Region<PMP_MMIO_SIZE>>,
    range: core::ops::Range<usize>,
) -> Result<Mmio<'a, [u8]>> {
    let array: Mmio<'a, [u8; N]> = pmp_mmio.try_cast()?;
    Ok(io_project!(array, [try: range]))
}

struct PmpAllocation {
    addr: u64,
    alloc: Coherent<[u8]>,
}

struct IovaTableEntry {
    _host_addr: u64,
    _pio_base: u64,
    _size: u64,
}

// SAFETY: TODO:
unsafe impl AsBytes for IovaTableEntry {}
// SAFETY: TODO:
unsafe impl FromBytes for IovaTableEntry {}

struct PmpState {
    iova_table: Option<Coherent<[IovaTableEntry]>>,
    allocs: KVec<PmpAllocation>,
    value_buf: Option<u64>,
    ioreg_entries: KVec<u32>,
}

impl PmpState {
    fn new() -> Result<PmpState> {
        Ok(PmpState {
            iova_table: None,
            allocs: KVec::with_capacity(10, GFP_KERNEL)?,
            value_buf: None,
            ioreg_entries: KVec::with_capacity(340, GFP_KERNEL)?,
        })
    }
    fn find_alloc(&self, addr: u64) -> Option<usize> {
        // Due to how pmp manages memory, iterating in reverse will
        // usually result in us getting the right one on the first try
        for (i, e) in self.allocs.iter().enumerate().rev() {
            if e.addr == addr {
                return Some(i);
            }
        }
        None
    }
    fn get_buf(&mut self, addr: u64) -> Option<&mut Coherent<[u8]>> {
        let idx = self.find_alloc(addr)?;
        Some(&mut self.allocs[idx].alloc)
    }
}

#[pin_data]
struct PmpData {
    dev: ARef<device::Device>,
    #[pin]
    rtkit: Mutex<Option<rtkit::RtKit<PmpData>>>,
    #[pin]
    state: Mutex<PmpState>,
}

impl PmpData {
    fn new(dev: &platform::Device<Core<'_>>) -> Result<Arc<PmpData>> {
        Arc::pin_init(
            try_pin_init!(
                PmpData {
                    dev: dev.as_ref().into(),
                    rtkit <- new_mutex!(None),
                    state <- new_mutex!(PmpState::new()?)
                }
            ),
            GFP_KERNEL,
        )
    }
    fn start(&self) -> Result<()> {
        let mut guard = self.rtkit.lock();
        let mut rtk = guard.as_mut().as_pin_mut().unwrap();
        rtk.as_mut().wake()?;
        rtk.start_endpoint(PMP_ENDPOINT)
    }
    fn patch_bootargs(
        &self,
        pmp_mmio: &Mmio<'_, Region<PMP_MMIO_SIZE>>,
        patches: &[(u32, u32)],
    ) -> Result<()> {
        let io = pmp_mmio.as_view().relaxed();
        let offset = io.read32(BOOTARGS_OFFSET) as usize;
        let size = io.read32(BOOTARGS_SIZE) as usize;
        // Where the firmware's header puts them: a table past the first PMP_MMIO_SIZE bytes
        // needs the whole region mapped (a DT that gives less fails here).
        let range = offset..offset + size;
        let bootargs = if range.end <= PMP_MMIO_SIZE {
            region_bytes::<PMP_MMIO_SIZE>(pmp_mmio.as_view(), range)
        } else {
            region_bytes::<PMP_REGION_SIZE>(pmp_mmio.as_view(), range)
        }
        .inspect_err(|_| {
            dev_err!(
                self.dev,
                "boot args at {:#x}, {:#x} bytes: past the {:#x} bytes mapped",
                offset,
                size,
                pmp_mmio.size()
            )
        })?;
        let mut arg_bytes = kvec![0u8; size]?;
        bootargs.copy_to_slice(&mut arg_bytes);
        // Records of a u32 key, a u32 length and that many value bytes, as the firmware's
        // table gives them: a record past the table's end or a value longer than the u64 we
        // patch in is an error, not a panic.
        let mut idx = 0;
        while let Some(&[k0, k1, k2, k3, l0, l1, l2, l3]) =
            arg_bytes.get(idx..).and_then(|r| r.first_chunk::<8>())
        {
            let key = u32::from_le_bytes([k0, k1, k2, k3]);
            let len = u32::from_le_bytes([l0, l1, l2, l3]) as usize;
            idx += 8;
            let val = arg_bytes
                .get_mut(idx..)
                .and_then(|r| r.get_mut(..len))
                .ok_or(EINVAL)?;
            if let Some((_, v)) = patches.iter().find(|(k, _)| *k == key) {
                val.copy_from_slice((*v as u64).to_le_bytes().get(..len).ok_or(EINVAL)?);
            }
            idx += len;
        }
        bootargs.copy_from_slice(&arg_bytes);
        Ok(())
    }
    fn get_iova_table(&self) -> Result<u64> {
        let mut state = self.state.lock();
        if state.iova_table.is_some() {
            dev_err!(self.dev, "Asked for iova table with existing buffer");
            return Err(EIO);
        }
        let node = self.dev.fwnode().ok_or(EIO)?;
        let mut pio_base = PIO_VM_BASE;
        let prop_name = c"apple,pio-ranges";
        if !node.property_present(prop_name) {
            return Ok((OPC_GET_IOVA_TABLE | OPC_ACK_MASK) << OPC_SHIFT);
        }
        let n_entries = node.property_count_elem::<u64>(prop_name)? / 2;
        let ranges = node
            .property_read_array_vec::<u64>(prop_name, n_entries * 2)?
            .required_by(&self.dev)?;
        // SAFETY: TODO: ensure self.dev is bound
        let bound_dev = unsafe { self.dev.as_bound() };
        let mut table = CoherentBox::<[IovaTableEntry]>::zeroed_slice(bound_dev, 170, GFP_KERNEL)?;

        let domain = unsafe { bindings::iommu_get_domain_for_dev(self.dev.as_raw()) };
        for i in 0..n_entries {
            let host_addr = ranges[i * 2];
            let size = ranges[i * 2 + 1];
            unsafe {
                let err = bindings::iommu_map(
                    domain,
                    pio_base as usize,
                    host_addr,
                    size as usize,
                    (bindings::IOMMU_READ | bindings::IOMMU_WRITE | bindings::IOMMU_MMIO) as i32,
                    bindings::GFP_KERNEL,
                );
                if err != 0 {
                    return Err(Error::from_errno(err));
                }
            }
            table[i] = IovaTableEntry {
                _host_addr: host_addr,
                _pio_base: pio_base,
                _size: size,
            };
            pio_base += PIO_GRANULARITY;
        }
        let table: Coherent<[IovaTableEntry]> = table.into();
        let msg = (OPC_GET_IOVA_TABLE | OPC_ACK_MASK) << OPC_SHIFT | table.dma_address();
        state.iova_table = Some(table);
        Ok(msg)
    }
    fn malloc(&self, size: u64) -> Result<u64> {
        // SAFETY: TODO: ensure self.dev is bound
        let bound_dev = unsafe { self.dev.as_bound() };
        let iomem = Coherent::<u8>::zeroed_slice(bound_dev, size as usize, GFP_KERNEL)?;
        let mut state = self.state.lock();
        let addr = iomem.dma_address();
        let msg = (OPC_MALLOC | OPC_ACK_MASK) << OPC_SHIFT | addr;
        state.allocs.push(
            PmpAllocation {
                addr: addr,
                alloc: iomem,
            },
            GFP_KERNEL,
        )?;
        Ok(msg)
    }
    fn free(&self, addr: u64) -> Result<u64> {
        let mut state = self.state.lock();
        if let Some(idx) = state.find_alloc(addr) {
            state.allocs.swap_remove(idx);
        } else {
            dev_err!(
                self.dev,
                "Attempted to free memory that was not allocated {}",
                addr
            );
            return Err(EIO);
        }
        let msg = (OPC_FREE | OPC_ACK_MASK) << OPC_SHIFT;
        Ok(msg)
    }
    fn set_buf(&self, addr: u64) -> Result<u64> {
        let mut state = self.state.lock();
        if state.value_buf.is_some() {
            dev_err!(self.dev, "Setting a buffer when one exists");
            return Err(EIO);
        }
        let ptr_buf = if let Some(s) = state.get_buf(addr) {
            s
        } else {
            dev_err!(self.dev, "Unable to find buffer");
            return Err(EIO);
        };
        // SAFETY: the PMP filled the buffer before this message and does not write it while the
        // driver reads it.
        let bytes = unsafe { ptr_buf.as_ref() };
        let Some(&ptr) = bytes.first_chunk() else {
            dev_err!(self.dev, "Buffer too small");
            return Err(EIO);
        };
        state.value_buf = Some(u64::from_le_bytes(ptr));
        let msg = (OPC_SET_BUF | OPC_ACK_MASK) << OPC_SHIFT;
        Ok(msg)
    }
    fn register_ioreg(&self, addr: u64) -> Result<u64> {
        let mut state = self.state.lock();
        let msg_buf = if let Some(s) = state.get_buf(addr) {
            s
        } else {
            dev_err!(self.dev, "Unable to find buffer");
            return Err(EIO);
        };
        // SAFETY: as in set_buf: the PMP's message, written before it was sent.
        let msg = unsafe { msg_buf.as_ref() };
        // The record: a 0x30-byte name, then its value's size at 0x40
        let (Some(name), Some(&size_bytes)) = (
            msg.get(..0x30),
            msg.get(0x40..).and_then(|r| r.first_chunk()),
        ) else {
            dev_err!(self.dev, "Buffer too small");
            return Err(EIO);
        };
        let mut size = u32::from_le_bytes(size_bytes);
        if size == 0 {
            let mut name_vec = KVec::with_capacity(0x31, GFP_KERNEL)?;
            name_vec.extend_from_slice(name, GFP_KERNEL)?;
            name_vec.push(0, GFP_KERNEL)?;
            // The pushed NUL ends it if the name fills its 0x30 bytes
            let name_str = CStr::from_bytes_until_nul(&name_vec).map_err(|_| EINVAL)?;
            let name_str = CString::try_from_fmt(fmt!("apple,tunable-{name_str}"))?;
            let node = self.dev.fwnode().ok_or(EIO)?;
            if state.value_buf.is_none() {
                dev_err!(self.dev, "Value buf not set");
                return Err(EIO);
            }
            let val_buf_addr = state.value_buf.unwrap();
            let val_buf = if let Some(s) = state.get_buf(val_buf_addr) {
                s
            } else {
                dev_err!(self.dev, "Unable to find value buffer");
                return Err(EIO);
            };
            if node.property_present(&name_str) {
                let len = node.property_count_elem::<u8>(&name_str)?;
                let data = node
                    .property_read_array_vec::<u8>(&name_str, len)?
                    .required_by(&self.dev)?;
                // SAFETY: the PMP reads the value buffer only after this message's reply.
                let val = unsafe { val_buf.as_mut() };
                // A tunable longer than the value buffer is an error, not a panic
                let Some(dst) = val.get_mut(..len) else {
                    dev_err!(
                        self.dev,
                        "{:?}: {} bytes, the buffer {}",
                        name_str,
                        len,
                        val.len()
                    );
                    return Err(EINVAL);
                };
                dst.copy_from_slice(&data);
                size = len as u32;
            } else {
                dev_info!(self.dev, "unknown property {:?}", name_str);
            }
        }
        state.ioreg_entries.push(size, GFP_KERNEL)?;
        let index = state.ioreg_entries.len() as u64;
        let msg = (OPC_REGISTER_IOREG | OPC_ACK_MASK) << OPC_SHIFT | (index << 32) | size as u64;
        Ok(msg)
    }
    fn set_ioreg(&self, index: u64) -> Result<u64> {
        let len = *self
            .state
            .lock()
            .ioreg_entries
            .get(index as usize)
            .ok_or(EIO)? as u64;
        let msg = (OPC_SET_IOREG | OPC_ACK_MASK) << OPC_SHIFT | len;
        Ok(msg)
    }
    /// 0x36: an entry's value changed on the PMP's side (27.2's firmware sends it at
    /// start for `pmptool-config`). macOS answers 0x37 with the entry's length
    /// (`ApplePMPv2::handleRegistrySetEntryReq`); the firmware waits for the reply and
    /// ignores its value.
    fn set_entry(&self, index: u64) -> Result<u64> {
        let len = match self.state.lock().ioreg_entries.get(index as usize) {
            Some(len) => *len as u64,
            None => {
                dev_warn!(self.dev, "set entry {index}: no such entry");
                0
            }
        };
        Ok((OPC_SET_ENTRY | OPC_ACK_MASK) << OPC_SHIFT | len)
    }
    fn recv_message(&self, msg: u64) -> Result<()> {
        let opc = (msg >> OPC_SHIFT) & 0xFF;
        let reply = match opc {
            OPC_GET_IOVA_TABLE => self.get_iova_table()?,
            OPC_MALLOC => self.malloc(msg & MALLOC_SIZE_MASK)?,
            OPC_FREE => self.free(msg & MSG_IOVA_MASK)?,
            OPC_SET_BUF => self.set_buf(msg & MSG_IOVA_MASK)?,
            OPC_REGISTER_IOREG => self.register_ioreg(msg & MSG_IOVA_MASK)?,
            OPC_SET_IOREG => self.set_ioreg(msg & SET_IOREG_INDEX_MASK)?,
            OPC_SET_ENTRY => self.set_entry(msg & SET_IOREG_INDEX_MASK)?,
            _ => {
                dev_err!(self.dev, "Got unknown message {}", msg);
                return Err(EIO);
            }
        };
        let mut rtk_guard = self.rtkit.lock();
        let rtk = rtk_guard.as_mut().as_pin_mut().unwrap();
        rtk.send_message(PMP_ENDPOINT, reply)?;
        Ok(())
    }
}

/// How long each answer of a restarted firmware may take, in ms. macOS allows its first up to 20 s
/// (`_iopValidateBlocking`, RTBuddy_273 0xfffffe000b7d2300).
const RESTART_MS: u32 = 1000;

/// The step of [`PmpData::restart`] that failed, for the log, and its error.
type Failed = (&'static str, Error);

/// The way back from a suspend to RAM.
impl PmpData {
    /// Starts the PMP on the context its firmware saved as it went to sleep, as macOS does: its
    /// SRAM written back (`restoreSRAM`, RTBuddy_273 0xfffffe000b7d66c8), then its DART, the
    /// mailbox's receive side and RUN (`startCPUWithOptions`, AppleA7IOP 0xfffffe0008c25dac). The
    /// requests go before RUN: see `apple_pmp_report_ask()`. On an error its CPU is stopped again
    /// and its mailbox quiet.
    fn restart(&self, pdev: &platform::Device<Core<'_>>) -> Result<(), Failed> {
        // SAFETY: only this driver starts the PMP's CPU, which stands still since the sleep.
        to_result(unsafe { bindings::apple_s2ram_pmp_restore() }).map_err(|e| ("its SRAM", e))?;
        // SAFETY: the device is bound, and its DART's own resume, the only other user of the DART,
        // comes later.
        to_result(unsafe { bindings::apple_dart_sleep_back(pdev.as_ref().as_raw()) })
            .map_err(|e| ("its DART", e))?;
        // SAFETY: the table of the requests is in the PMP's power domain, on by now.
        unsafe { bindings::apple_pmp_report_ask() };

        let asc_req = pdev
            .io_request_by_name(c"asc")
            .ok_or(("its registers", EINVAL))?;
        let asc_mmio = asc_req
            .iomap_sized::<ASC_MMIO_SIZE>()
            .map_err(|e| ("its registers", e))?;
        let asc_mmio = asc_mmio.as_view().relaxed();
        let rx = {
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().ok_or(("its RTKit", EINVAL))?;
            rtk.as_mut()
                .prepare_resume()
                .map_err(|e| ("its RTKit", e))?;
            rtk.as_mut().mbox_recv(true);
            rtk.rx_side()
        };

        asc_mmio.update(ASC_CPU_CONTROL, |r| r.with_const_cpu_run::<1>());
        let ret = self.answers();
        if ret.is_err() {
            asc_mmio.update(ASC_CPU_CONTROL, |r| r.with_const_cpu_run::<0>());
            if let Some(rtk) = self.rtkit.lock().as_mut().as_pin_mut() {
                rtk.mbox_recv(false);
            }
            // SAFETY: the RTKit lives as long as `self`, and its lock is not held.
            unsafe { rx.stop() };
        }
        ret
    }

    /// The firmware's own 0x20, the echo of the AP's, and the answer to the requests. It brings its
    /// reports up on the AP's 0x20 alone and echoes that once PMP-STATUS is set (t6031pmp_273
    /// 0x103dcac, 0x1031368, 0x1008ce8): its own says only that its RTKit runs.
    fn answers(&self) -> Result<(), Failed> {
        self.poll_rtkit(|rtk| Ok(rtk.iop_resumed()?.is_some()))
            .map_err(|e| ("its firmware's start", e))?;
        let sent = {
            let mut guard = self.rtkit.lock();
            let rtk = guard.as_mut().as_pin_mut().ok_or(("its RTKit", EINVAL))?;
            rtk.send_ap_awake().map_err(|e| ("the AP's state", e))?
        };
        if sent {
            self.poll_rtkit(|rtk| rtk.ap_asleep_acked(false))
                .map_err(|e| ("the AP's state", e))?;
        }
        // SAFETY: the table of the requests is in the PMP's power domain, which is on.
        to_result(unsafe { bindings::apple_pmp_report_online() }).map_err(|e| ("the requests", e))
    }

    /// Until `done`, looked for with the RTKit's lock dropped in between: a message of the PMP's
    /// endpoint that comes first is answered under it.
    fn poll_rtkit(&self, done: impl Fn(Pin<&mut rtkit::RtKit<PmpData>>) -> Result<bool>) -> Result {
        for _ in 0..RESTART_MS {
            if done(self.rtkit.lock().as_mut().as_pin_mut().ok_or(EINVAL)?)? {
                return Ok(());
            }
            fsleep(Delta::from_millis(1));
        }
        Err(ETIMEDOUT)
    }
}

unsafe impl Send for PmpData {}
unsafe impl Sync for PmpData {}

struct NoBuffer;
impl rtkit::Buffer for NoBuffer {
    fn iova(&self) -> Result<usize> {
        unreachable!()
    }
    fn buf(&mut self) -> Result<IoSysMap<'_, Region>> {
        unreachable!()
    }
}

#[vtable]
impl rtkit::Operations for PmpData {
    type Data = Arc<PmpData>;
    type Buffer = NoBuffer;

    fn recv_message(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, _ep: u8, msg: u64) {
        let ret = data.recv_message(msg);
        if let Err(e) = ret {
            dev_err!(data.dev, "Failed to handle rtkit message, error: {:?}", e);
        }
    }

    fn crashed(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, _crashlog: Option<&[u8]>) {
        dev_err!(data.dev, "PMP firmware crashed");
    }
}

#[allow(dead_code)]
struct PmpDriver(Arc<PmpData>);

kernel::of_device_table!(
    OF_TABLE,
    (),
    [(of::DeviceId::new(c"apple,t6000-pmp-v2"), ())]
);

impl platform::Driver for PmpDriver {
    type IdInfo = ();
    type Data<'bound> = PmpDriver;

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);

    const HAS_SLEEP_LATE: bool = true;

    /// A suspend to RAM takes the PMP's power, but the domains' requests end after this, and only a
    /// running PMP answers that: the boot CPU's last step puts it to sleep.
    fn suspend_late<'bound>(
        _pdev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        // SAFETY: plain reads of the kernel's state.
        if unsafe { !bindings::apple_s2ram_entering() || bindings::apple_s2ram_pmp_lost() } {
            return Ok(());
        }
        let guard = this.0.rtkit.lock();
        let rtk = guard.as_ref().ok_or(EINVAL)?;
        // SAFETY: the RTKit lives as long as the driver is bound, and nothing here uses it from the
        // last step, where no other CPU runs, to the early resume.
        unsafe { bindings::apple_s2ram_pmp_handover(rtk.as_raw()) };
        Ok(())
    }

    /// Early, for the drivers whose power domains ask the PMP in their own resume. A PMP that does
    /// not come back stays lost, not touched any more: its power domains fail, the rest works.
    fn resume_early<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        // SAFETY: a plain read of the kernel's state.
        if unsafe { !bindings::apple_s2ram_slept() } {
            return Ok(());
        }
        match this.0.restart(pdev) {
            // SAFETY: its firmware runs and answers.
            Ok(()) => unsafe { bindings::apple_s2ram_pmp_back() },
            Err((what, e)) => dev_err!(
                pdev.as_ref(),
                "Lost in the sleep, off until a reboot: {}: {:?}\n",
                what,
                e
            ),
        }
        Ok(())
    }

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let dev: ARef<device::Device> = pdev.as_ref().into();
        let pmp_req = pdev.io_request_by_name(c"pmp").ok_or(EINVAL)?;
        let pmp_mmio = pmp_req.iomap_sized::<PMP_MMIO_SIZE>()?;
        let pmp_mmio = pmp_mmio.as_view();
        let asc_req = pdev.io_request_by_name(c"asc").ok_or(EINVAL)?;
        let asc_mmio = asc_req.iomap_sized::<ASC_MMIO_SIZE>()?;
        let asc_mmio = asc_mmio.as_view().relaxed();
        let data = PmpData::new(pdev)?;
        let node = dev.fwnode().ok_or(EIO)?;
        let dvid = node
            .property_read(c"apple,dram-vendor-id")
            .required_by(&dev)?;
        let bdid = node.property_read(c"apple,board-id").required_by(&dev)?;
        match node.property_read(c"apple,dram-capacity").optional() {
            Some(dcap) => data.patch_bootargs(
                &pmp_mmio,
                &[
                    (from_fourcc(b"BDID"), bdid),
                    (from_fourcc(b"DCAP"), dcap),
                    (from_fourcc(b"DVID"), dvid),
                ],
            )?,
            None => data.patch_bootargs(
                &pmp_mmio,
                &[(from_fourcc(b"BDID"), bdid), (from_fourcc(b"DVID"), dvid)],
            )?,
        };
        let rtkit = rtkit::RtKit::<PmpData>::new(&dev, None, 0, data.clone())?;
        data.rtkit.lock().as_mut().set(Some(rtkit));
        asc_mmio.update(ASC_CPU_CONTROL, |r| r.with_const_cpu_run::<1>());
        data.start()?;
        Ok(PmpDriver(data))
    }
}

module_platform_driver! {
    type: PmpDriver,
    name: "apple_pmp",
    description: "Apple Power Management Processor",
    license: "Dual MIT/GPL",
}
