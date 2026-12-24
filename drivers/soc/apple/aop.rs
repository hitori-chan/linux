// SPDX-License-Identifier: GPL-2.0-only OR MIT
#![recursion_limit = "2048"]

//! Apple AOP driver
//!
//! Copyright (C) The Asahi Linux Contributors

use core::{
    arch::asm,
    cmp,
    marker::Unpin,
    mem,
    ptr,
    sync::atomic::{
        AtomicBool,
        Ordering, //
    }, //
};

use kernel::{
    bindings,
    c_str,
    device,
    device::Core,
    dma::{
        Coherent,
        Device,
        DmaMask, //
    },
    error::from_err_ptr,
    io::{
        io_project,
        Io,
        IoBase,
        IoSysMap,
        Mmio,
        Region, //
    },
    module_platform_driver,
    new_condvar,
    new_mutex,
    of,
    platform,
    prelude::*,
    soc::apple::aop::{
        from_fourcc,
        EPICService,
        FakehidListener,
        AOP, //
    },
    soc::apple::rtkit::{
        self,
        ASC_CPU_CONTROL, //
    },
    sync::{
        aref::ARef,
        Arc,
        ArcBorrow,
        CondVar,
        CondVarTimeoutResult,
        Mutex, //
    },
    time::{
        delay::fsleep,
        msecs_to_jiffies,
        Delta,
        Instant,
        Monotonic, //
    },
    types::ForeignOwnable,
    workqueue::{
        self,
        impl_has_work,
        new_work,
        Work,
        WorkItem, //
    }, //
};
use zerocopy_derive::Immutable;

const AOP_MAX_CALLS: usize = 8;
const AOP_MMIO_SIZE: usize = 0x1e0000;
const ASC_MMIO_SIZE: usize = 0x4000;
const BOOTARGS_OFFSET: usize = 0x22c;
const BOOTARGS_SIZE: usize = 0x230;
const AFK_ENDPOINT_START: u8 = 0x20;
const AFK_ENDPOINT_COUNT: u8 = 0xf;
const AFK_OPC_GET_BUF: u64 = 0x89;
const AFK_OPC_INIT: u64 = 0x80;
const AFK_OPC_INIT_RX: u64 = 0x8b;
const AFK_OPC_INIT_TX: u64 = 0x8a;
const AFK_OPC_INIT_UNK: u64 = 0x8c;
const AFK_OPC_SEND: u64 = 0xa2;
const AFK_OPC_START_ACK: u64 = 0x86;
const AFK_OPC_STOP_ACK: u64 = 0x87;
const AFK_OPC_SHUTDOWN_ACK: u64 = 0xc1;
const AFK_OPC_RECV: u64 = 0x85;
const AFK_MSG_GET_BUF_ACK: u64 = 0xa1 << 48;
const AFK_MSG_INIT: u64 = AFK_OPC_INIT << 48;
const AFK_MSG_INIT_ACK: u64 = 0xa0 << 48;
const AFK_MSG_START: u64 = 0xa3 << 48;
const AFK_MSG_STOP: u64 = 0xa4 << 48;
// How long a queue's stop or start at a system sleep waits for its acknowledgement: RTKit's own
// wait for a power state's echo
const AFK_QUEUE_TIMEOUT: Delta = Delta::from_secs(1);
// How long a system sleep waits for the echo of the AP's power state, and how often it looks:
// RTKit's own wait (apple_rtkit_wait_for_completion: 1 s, the mailbox polled every 10 ms)
const AP_POWER_TIMEOUT: Delta = Delta::from_secs(1);
const AP_POWER_POLL: Delta = Delta::from_millis(10);
const AFK_MSG_SHUTDOWN: u64 = 0xc0 << 48;
const AFK_RB_BLOCK_STEP: usize = 0x40;
const EPIC_TYPE_NOTIFY: u32 = 0;
const EPIC_CATEGORY_REPORT: u8 = 0x00;
const EPIC_CATEGORY_NOTIFY: u8 = 0x10;
const EPIC_CATEGORY_REPLY: u8 = 0x20;
const EPIC_SUBTYPE_STD_SERVICE: u16 = 0xc0;
const EPIC_SUBTYPE_MESSAGE: u16 = 0xd0;
const EPIC_SUBHEADER_SIZE: usize = 0x18;
const EPIC_SUBTYPE_RETCODE: u16 = 0x84;
const EPIC_SUBTYPE_RETCODE_PAYLOAD: u16 = 0xa0;
const EPIC_SUBTYPE_STRING: u16 = 0x8a;
const QE_MAGIC1: u32 = from_fourcc(b" POI");
const QE_MAGIC2: u32 = from_fourcc(b" POA");

fn align_up(v: usize, a: usize) -> usize {
    (v + a - 1) & !(a - 1)
}

#[inline(always)]
fn mem_sync() {
    unsafe {
        asm!("dsb sy");
    }
}

// The ring's headers are read from and written to memory the AOP shares, by copy.
#[repr(C, packed)]
#[derive(Clone, Copy, Default, FromBytes, IntoBytes, Immutable)]
struct QEHeader {
    magic: u32,
    size: u32,
    channel: u32,
    ty: u32,
}

#[repr(C, packed)]
#[derive(Clone, Copy, Default, FromBytes, IntoBytes, Immutable)]
struct EPICHeader {
    version: u8,
    seq: u16,
    _pad0: u8,
    _unk0: u32,
    timestamp: u64,
    // Subheader
    length: u32,
    sub_version: u8,
    category: u8,
    subtype: u16,
    tag: u16,
    _unk1: u16,
    _pad1: u64,
    inline_len: u32,
}

#[repr(C, packed)]
#[derive(FromBytes)]
struct EPICServiceAnnounce {
    name: [u8; 20],
    _unk0: u32,
    retcode: u32,
    _unk1: u32,
    channel: u32,
    _unk2: u32,
    _unk3: u32,
}

/// Waits on `cv` until `done` holds for `lock`'s value or `timeout` passes; whether it held. A
/// signal pending on the caller ends an interruptible sleep at once, so with one the wait polls in
/// short uninterruptible sleeps instead.
fn wait_until<T: Unpin>(
    lock: &Mutex<T>,
    cv: &CondVar,
    timeout: Delta,
    mut done: impl FnMut(&mut T) -> bool,
) -> bool {
    let start = Instant::<Monotonic>::now();
    let mut guard = lock.lock();
    loop {
        if done(&mut *guard) {
            return true;
        }
        let left = timeout - start.elapsed();
        if left <= Delta::ZERO {
            return false;
        }
        let jiffies = msecs_to_jiffies(left.as_millis_ceil().try_into().unwrap_or(u32::MAX));
        if let CondVarTimeoutResult::Signal { .. } =
            cv.wait_interruptible_timeout(&mut guard, jiffies)
        {
            drop(guard);
            fsleep(Delta::from_millis(1));
            guard = lock.lock();
        }
    }
}

#[pin_data]
struct FutureValue<T> {
    #[pin]
    val: Mutex<Option<T>>,
    #[pin]
    completion: CondVar,
}

impl<T: Unpin> FutureValue<T> {
    fn pin_init() -> impl PinInit<FutureValue<T>> {
        pin_init!(
            FutureValue {
                val <- new_mutex!(None),
                completion <- new_condvar!()
            }
        )
    }
    fn complete(&self, val: T) {
        *self.val.lock() = Some(val);
        self.completion.notify_all();
    }
    fn wait(&self) -> T {
        let mut ret_guard = self.val.lock();
        while ret_guard.is_none() {
            self.completion.wait(&mut ret_guard);
        }
        ret_guard.take().unwrap()
    }
    // `None` once `timeout` passed without the value
    fn wait_timeout(&self, timeout: Delta) -> Option<T> {
        let mut val = None;
        wait_until(&self.val, &self.completion, timeout, |v| {
            val = v.take();
            val.is_some()
        });
        val
    }
    fn reset(&self) {
        *self.val.lock() = None;
    }
    // The value, if it came, without waiting
    fn take(&self) -> Option<T> {
        self.val.lock().take()
    }
}

struct AFKRingBuffer {
    offset: usize,
    block_size: usize,
    buf_size: usize,
}

// A call's answer, or the error that ended it unanswered (a system sleep: cancel_calls)
struct CallResult {
    retcode: Result<u32>,
    extra_data: Option<KVec<u8>>,
}

// A call sent and not yet answered: its tag, its result's waiter and the buffer of its reply's
// payload
struct PendingCall {
    tag: u16,
    future: Arc<FutureValue<CallResult>>,
    ret: Option<KVec<u8>>,
}

struct AFKEndpoint {
    index: u8,
    iomem: Option<Coherent<[u8]>>,
    txbuf: Option<AFKRingBuffer>,
    rxbuf: Option<AFKRingBuffer>,
    seq: u16,
    calls: [Option<PendingCall>; AOP_MAX_CALLS],
    // The last call's tag: each call takes the next
    last_tag: u16,
    // The last queue start or stop acknowledgement (0x86, 0x87), which a system sleep waits for
    queue_ack: Option<u64>,
    // Whether a system sleep stopped the queue (0xA4 sent): EPIC calls fail until resume
    // restarts it
    queue_stopped: bool,
}

unsafe impl Send for AFKEndpoint {}

impl AFKEndpoint {
    fn new(index: u8) -> AFKEndpoint {
        AFKEndpoint {
            index,
            iomem: None,
            txbuf: None,
            rxbuf: None,
            seq: 0,
            calls: [const { None }; AOP_MAX_CALLS],
            last_tag: 0,
            queue_ack: None,
            queue_stopped: false,
        }
    }

    fn start(&self, rtkit: Pin<&mut rtkit::RtKit<AopData>>) -> Result<()> {
        rtkit.send_message(self.index, AFK_MSG_INIT)
    }

    fn stop(&self, rtkit: Pin<&mut rtkit::RtKit<AopData>>) -> Result<()> {
        rtkit.send_message(self.index, AFK_MSG_SHUTDOWN)
    }

    fn recv_message(
        &mut self,
        client: ArcBorrow<'_, AopData>,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        msg: u64,
    ) -> Result<()> {
        let opc = msg >> 48;
        match opc {
            AFK_OPC_INIT => {
                rtkit.send_message(self.index, AFK_MSG_INIT_ACK)?;
            }
            AFK_OPC_GET_BUF => {
                self.recv_get_buf(client.dev.clone(), rtkit, msg)?;
            }
            AFK_OPC_INIT_UNK => {} // no-op
            AFK_OPC_START_ACK | AFK_OPC_STOP_ACK => {
                self.queue_ack = Some(opc);
                client.queue_acked.notify_all();
            }
            AFK_OPC_INIT_RX => {
                if self.rxbuf.is_some() {
                    dev_err!(
                        client.dev,
                        "Got InitRX message with existing rxbuf at endpoint {}",
                        self.index
                    );
                    return Err(EIO);
                }
                self.rxbuf = Some(self.parse_ring_buf(msg)?);
                if self.txbuf.is_some() {
                    rtkit.send_message(self.index, AFK_MSG_START)?;
                }
            }
            AFK_OPC_INIT_TX => {
                if self.txbuf.is_some() {
                    dev_err!(
                        client.dev,
                        "Got InitTX message with existing txbuf at endpoint {}",
                        self.index
                    );
                    return Err(EIO);
                }
                self.txbuf = Some(self.parse_ring_buf(msg)?);
                if self.rxbuf.is_some() {
                    rtkit.send_message(self.index, AFK_MSG_START)?;
                }
            }
            AFK_OPC_RECV => {
                self.recv_rb(client)?;
            }
            AFK_OPC_SHUTDOWN_ACK => {
                client.shutdown_complete();
            }
            _ => dev_err!(
                client.dev,
                "AFK endpoint {} got unknown message {}",
                self.index,
                msg
            ),
        }
        Ok(())
    }

    fn parse_ring_buf(&self, msg: u64) -> Result<AFKRingBuffer> {
        let msg = msg as usize;
        let size = ((msg >> 16) & 0xFFFF) * AFK_RB_BLOCK_STEP;
        let offset = ((msg >> 32) & 0xFFFF) * AFK_RB_BLOCK_STEP;
        let buf_size = self.iomem_read32(offset)? as usize;
        let block_size = (size - buf_size) / 3;
        Ok(AFKRingBuffer {
            offset,
            block_size,
            buf_size,
        })
    }
    fn iomem_write32(&mut self, off: usize, data: u32) -> Result<()> {
        self.memcpy_to_iomem(off, &data.to_le_bytes())
    }

    fn iomem_read32(&self, off: usize) -> Result<u32> {
        let iomem = &self.iomem.as_ref().ok_or(ENXIO)?;
        let buf = unsafe { iomem.as_ref() };
        // An offset from the ring's header: past the window is an error, not a panic.
        Ok(u32::from_le_bytes(
            *buf.get(off..).and_then(|r| r.first_chunk()).ok_or(EIO)?,
        ))
    }

    // The offsets come from the rings' pointers, which the AOP writes: past the buffer is an
    // error, not a panic.
    fn memcpy_from_iomem(&self, off: usize, target: &mut [u8]) -> Result<()> {
        let iomem = self.iomem.as_ref().ok_or(ENXIO)?;
        // SAFETY: a copy out of the coherent buffer shared with the AOP, as every reader here.
        let buf = unsafe { iomem.as_ref() };
        let src = buf
            .get(off..)
            .and_then(|r| r.get(..target.len()))
            .ok_or(EIO)?;
        target.copy_from_slice(src);
        Ok(())
    }

    fn memcpy_to_iomem(&mut self, off: usize, src: &[u8]) -> Result<()> {
        let iomem = self.iomem.as_mut().ok_or(ENXIO)?;
        // SAFETY: a copy into the coherent buffer shared with the AOP, as every writer here.
        let buf = unsafe { iomem.as_mut() };
        let target = buf
            .get_mut(off..)
            .and_then(|r| r.get_mut(..src.len()))
            .ok_or(EIO)?;
        target.copy_from_slice(src);
        Ok(())
    }

    fn recv_get_buf(
        &mut self,
        dev: ARef<device::Device>,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        msg: u64,
    ) -> Result<()> {
        let size = ((msg & 0xFFFF0000) >> 16) as usize * AFK_RB_BLOCK_STEP;
        if self.iomem.is_some() {
            dev_err!(
                dev,
                "Got GetBuf message with existing buffer on endpoint {}",
                self.index
            );
            return Err(EIO);
        }
        // SAFETY: TODO
        let bound_dev = unsafe { dev.as_bound() };
        let iomem = Coherent::<u8>::zeroed_slice(bound_dev, size, GFP_KERNEL)?;
        rtkit.send_message(self.index, AFK_MSG_GET_BUF_ACK | iomem.dma_address())?;
        self.iomem = Some(iomem);
        Ok(())
    }

    fn recv_rb(&mut self, client: ArcBorrow<'_, AopData>) -> Result<()> {
        let (buf_offset, block_size, buf_size) = match self.rxbuf.as_ref() {
            Some(b) => (b.offset, b.block_size, b.buf_size),
            None => {
                dev_err!(
                    client.dev,
                    "Got Recv message with no rxbuf at endpoint {}",
                    self.index
                );
                return Err(EIO);
            }
        };
        let mut rptr = self.iomem_read32(buf_offset + block_size)? as usize;
        let mut wptr = self.iomem_read32(buf_offset + block_size * 2)?;
        mem_sync();
        let base = buf_offset + block_size * 3;
        let mut msg_buf = KVec::new();
        const QEH_SIZE: usize = mem::size_of::<QEHeader>();
        while wptr as usize != rptr {
            let mut qeh = QEHeader::default();
            self.memcpy_from_iomem(base + rptr, qeh.as_mut_bytes())?;
            if qeh.magic != QE_MAGIC1 && qeh.magic != QE_MAGIC2 {
                let magic = qeh.magic;
                dev_err!(
                    client.dev,
                    "Invalid magic on ep {}, got {:x}",
                    self.index,
                    magic
                );
                return Err(EIO);
            }
            // A message that does not fit before the end was written at the start; a read
            // pointer past the end is the firmware's error.
            let room = buf_size.checked_sub(rptr + QEH_SIZE).ok_or(EIO)?;
            if qeh.size as usize > room {
                rptr = 0;
                self.memcpy_from_iomem(base + rptr, qeh.as_mut_bytes())?;

                if qeh.magic != QE_MAGIC1 && qeh.magic != QE_MAGIC2 {
                    let magic = qeh.magic;
                    dev_err!(
                        client.dev,
                        "Invalid magic on ep {}, got {:x}",
                        self.index,
                        magic
                    );
                    return Err(EIO);
                }
            }
            msg_buf.resize(qeh.size as usize, 0, GFP_KERNEL)?;
            self.memcpy_from_iomem(base + rptr + QEH_SIZE, &mut msg_buf)?;
            match EPICHeader::read_from_prefix(&msg_buf) {
                Ok((header, msg)) => self.handle_ipc(client, &qeh, &header, msg)?,
                Err(_) => {
                    let size = qeh.size;
                    dev_err!(
                        client.dev,
                        "Short message ({} bytes) on endpoint {}",
                        size,
                        self.index
                    );
                }
            }
            rptr = align_up(rptr + QEH_SIZE + qeh.size as usize, block_size) % buf_size;
            mem_sync();
            self.iomem_write32(buf_offset + block_size, rptr as u32)?;
            wptr = self.iomem_read32(buf_offset + block_size * 2)?;
            mem_sync();
        }
        Ok(())
    }
    fn handle_ipc(
        &mut self,
        client: ArcBorrow<'_, AopData>,
        qhdr: &QEHeader,
        ehdr: &EPICHeader,
        data: &[u8],
    ) -> Result<()> {
        let subtype = ehdr.subtype;
        if ehdr.category == EPIC_CATEGORY_REPORT {
            if subtype == EPIC_SUBTYPE_STD_SERVICE {
                let Ok((announce, _)) = EPICServiceAnnounce::read_from_prefix(data) else {
                    // Skipped, so the endpoint goes on
                    dev_err!(
                        client.dev,
                        "Short service announcement on endpoint {}",
                        self.index
                    );
                    return Ok(());
                };
                let chan = announce.channel;
                let name_len = announce
                    .name
                    .iter()
                    .position(|x| *x == 0)
                    .unwrap_or(announce.name.len());
                return Into::<Arc<_>>::into(client).register_service(
                    self,
                    chan,
                    &announce.name[..name_len],
                );
            }
            // A packet carries one or more reports, each a sub-header and its payload
            // (AppleSPUInterface::_handlePacket). An error here would leave the ring's read
            // pointer behind and stop the endpoint, so a report never fails the packet.
            let mut subtype = subtype;
            let mut len = ehdr.length as usize;
            let mut rest = data;
            loop {
                let payload = &rest[..cmp::min(len, rest.len())];
                self.handle_report(client, qhdr.channel, subtype, payload);
                rest = &rest[payload.len()..];
                if rest.len() < EPIC_SUBHEADER_SIZE {
                    return Ok(());
                }
                len = u32::from_le_bytes(rest[0..4].try_into().unwrap()) as usize;
                subtype = u16::from_le_bytes(rest[6..8].try_into().unwrap());
                rest = &rest[EPIC_SUBHEADER_SIZE..];
            }
        } else if ehdr.category == EPIC_CATEGORY_REPLY {
            if subtype == EPIC_SUBTYPE_RETCODE_PAYLOAD
                || subtype == EPIC_SUBTYPE_RETCODE
                || subtype == EPIC_SUBTYPE_STRING
            {
                if data.len() < mem::size_of::<u32>() {
                    dev_err!(
                        client.dev,
                        "Retcode data too short on endpoint {}",
                        self.index
                    );
                    return Err(EIO);
                }
                let retcode = u32::from_ne_bytes(data[..4].try_into().unwrap());
                let tag = ehdr.tag;
                // The call of this tag, as AppleSPUInterface::_handleResponsePacket looks its
                // command up (27.3, 0xfffffe0009e8ec34); an answer that matches none (a call
                // given up on) is dropped, as there, where an error would stop the ring's reading
                let Some(call) = self
                    .calls
                    .iter_mut()
                    .find(|c| c.as_ref().is_some_and(|c| c.tag == tag))
                    .and_then(Option::take)
                else {
                    dev_warn!(
                        client.dev,
                        "A retcode for no call (tag {}) on endpoint {}: dropped\n",
                        tag,
                        self.index
                    );
                    return Ok(());
                };
                let extra_data = call.ret.map(|mut ret| {
                    let len = cmp::min(data.len() - 4, ret.len());
                    ret[..len].copy_from_slice(&data[4..(len + 4)]);
                    ret.truncate(len);
                    ret
                });
                call.future.complete(CallResult {
                    retcode: Ok(retcode),
                    extra_data,
                });

                return Ok(());
            } else {
                dev_err!(
                    client.dev,
                    "Unexpected EPIC reply subtype {:x} on endpoint {}",
                    subtype,
                    self.index
                );
                return Err(EIO);
            }
        }
        dev_err!(
            client.dev,
            "Unexpected EPIC category {:x} on endpoint {}",
            ehdr.category,
            self.index
        );
        Err(EIO)
    }

    fn handle_report(
        &self,
        client: ArcBorrow<'_, AopData>,
        channel: u32,
        subtype: u16,
        data: &[u8],
    ) {
        match subtype {
            // AppleSPUHIDDevice::_handleReportPacket: the HID reports. The IMU sends its
            // samples as 0xc2 and 0xc1, 22 bytes each; the ALS and the lid angle 0xc4.
            0xc1..=0xc4 | 0xe9..=0xed | 0xef if !data.is_empty() => {
                if let Err(e) = client.process_fakehid_report(self, channel, data) {
                    dev_dbg!(
                        client.dev,
                        "Report {:x} on endpoint {}: {:?}\n",
                        subtype,
                        self.index,
                        e
                    );
                }
            }
            // AppleSPUInterface::_handleMessageReport: a log line, after a byte
            EPIC_SUBTYPE_MESSAGE if data.len() > 1 => {
                let text = &data[1..];
                let text = &text[..text.iter().position(|c| *c == 0).unwrap_or(text.len())];
                dev_info!(
                    client.dev,
                    "endpoint {}: {}\n",
                    self.index,
                    core::str::from_utf8(text).unwrap_or("?")
                );
            }
            _ => {
                dev_dbg!(
                    client.dev,
                    "EPIC report subtype {:x} ({} B) on endpoint {} ignored\n",
                    subtype,
                    data.len(),
                    self.index
                );
            }
        }
    }
    fn send_rb(
        &mut self,
        client: &AopData,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        channel: u32,
        ty: u32,
        header: &[u8],
        data: &[u8],
    ) -> Result<()> {
        let (buf_offset, block_size, buf_size) = match self.txbuf.as_ref() {
            Some(b) => (b.offset, b.block_size, b.buf_size),
            None => {
                dev_err!(
                    client.dev,
                    "Attempting to send message with no txbuf at endpoint {}",
                    self.index
                );
                return Err(EIO);
            }
        };
        let base = buf_offset + block_size * 3;
        mem_sync();
        let rptr = self.iomem_read32(buf_offset + block_size)? as usize;
        let mut wptr = self.iomem_read32(buf_offset + block_size * 2)? as usize;
        const QEH_SIZE: usize = mem::size_of::<QEHeader>();
        if wptr < rptr && wptr + QEH_SIZE >= rptr {
            dev_err!(client.dev, "Tx buffer full at endpoint {}", self.index);
            return Err(EIO);
        }
        let payload_len = header.len() + data.len();
        let qeh = QEHeader {
            magic: QE_MAGIC1,
            size: payload_len as u32,
            channel,
            ty,
        };
        let qeh_bytes = qeh.as_bytes();
        self.memcpy_to_iomem(base + wptr, qeh_bytes)?;
        if payload_len > buf_size.checked_sub(wptr + QEH_SIZE).ok_or(EIO)? {
            wptr = 0;
            self.memcpy_to_iomem(base + wptr, qeh_bytes)?;
        }
        self.memcpy_to_iomem(base + wptr + QEH_SIZE, header)?;
        self.memcpy_to_iomem(base + wptr + QEH_SIZE + header.len(), data)?;
        wptr = align_up(wptr + QEH_SIZE + payload_len, block_size) % buf_size;
        self.iomem_write32(buf_offset + block_size * 2, wptr as u32)?;
        let msg = wptr as u64 | (AFK_OPC_SEND << 48);
        rtkit.send_message(self.index, msg)
    }
    fn epic_notify(
        &mut self,
        client: &AopData,
        rtkit: Pin<&mut rtkit::RtKit<AopData>>,
        channel: u32,
        subtype: u16,
        data: &[u8],
        ret: Option<KVec<u8>>,
    ) -> Result<Arc<FutureValue<CallResult>>> {
        // A stopped queue answers no call until it restarts
        if self.queue_stopped {
            return Err(EBUSY);
        }
        let Some(slot) = self.calls.iter().position(Option::is_none) else {
            dev_err!(
                client.dev,
                "Too many inflight calls on endpoint {}",
                self.index
            );
            return Err(EIO);
        };
        // Each call a new tag, as AppleSPUInterface numbers its commands from a counter (27.3,
        // _spuPerformCommandInternalGated 0xfffffe0009e741b8), never 0 nor one still pending: a
        // late answer to a call given up on then matches no call
        let tag = loop {
            self.last_tag = self.last_tag.wrapping_add(1);
            let t = self.last_tag;
            if t != 0 && !self.calls.iter().flatten().any(|c| c.tag == t) {
                break t;
            }
        };
        let call = Arc::pin_init(FutureValue::pin_init(), GFP_KERNEL)?;
        let hdr = EPICHeader {
            version: 2,
            seq: self.seq,
            length: data.len() as u32,
            sub_version: 2,
            category: EPIC_CATEGORY_NOTIFY,
            subtype,
            tag,
            ..EPICHeader::default()
        };
        self.send_rb(
            client,
            rtkit,
            channel,
            EPIC_TYPE_NOTIFY,
            hdr.as_bytes(),
            data,
        )?;
        self.seq = self.seq.wrapping_add(1);
        self.calls[slot] = Some(PendingCall {
            tag,
            future: call.clone(),
            ret,
        });
        Ok(call)
    }

    // The calls in flight when a system sleep stopped the queue: each fails EBUSY, as a call made
    // after the stop, and its tag answers nothing any more (an answer after the restart is
    // dropped). The AOP may never answer a call across the stop, and an EPIC call waits for its
    // answer with no deadline.
    fn cancel_calls(&mut self) {
        for call in self.calls.iter_mut().filter_map(Option::take) {
            call.future.complete(CallResult {
                retcode: Err(EBUSY),
                extra_data: None,
            });
        }
    }

    // A call given up on: its slot freed, its tag answering nothing any more
    fn forget_call(&mut self, call: &Arc<FutureValue<CallResult>>) {
        for c in self.calls.iter_mut() {
            if c.as_ref().is_some_and(|c| Arc::ptr_eq(&c.future, call)) {
                *c = None;
            }
        }
    }
}

struct ListenerEntry {
    svc: EPICService,
    listener: Arc<dyn FakehidListener>,
}

unsafe impl Send for ListenerEntry {}

#[pin_data]
struct AopData {
    dev: ARef<device::Device>,
    #[pin]
    rtkit: Mutex<Option<rtkit::RtKit<AopData>>>,
    #[pin]
    endpoints: [Mutex<AFKEndpoint>; AFK_ENDPOINT_COUNT as usize],
    #[pin]
    ep_shutdown: FutureValue<()>,
    // Notified on each queue start or stop acknowledgement
    #[pin]
    queue_acked: CondVar,
    // Whether a system sleep told the AOP the AP sleeps (AP power state 0x201)
    ap_asleep: AtomicBool,
    // True from a system sleep's suspend to the end of its resume, held across each: a call
    // restarts a queue resume left stopped (send_call) only outside them
    #[pin]
    sleep: Mutex<bool>,
    #[pin]
    hid_listeners: Mutex<KVec<ListenerEntry>>,
    #[pin]
    subdevices: Mutex<KVec<*mut bindings::platform_device>>,
}

unsafe impl Send for AopData {}
unsafe impl Sync for AopData {}

#[pin_data]
struct AopServiceRegisterWork {
    name: &'static CStr,
    data: Arc<AopData>,
    service: EPICService,
    #[pin]
    work: Work<AopServiceRegisterWork>,
}

impl_has_work! {
    impl HasWork<Self, 0> for AopServiceRegisterWork { self.work }
}

impl AopServiceRegisterWork {
    fn new(
        name: &'static CStr,
        data: Arc<AopData>,
        service: EPICService,
    ) -> Result<Pin<KBox<Self>>> {
        KBox::pin_init(
            pin_init!(AopServiceRegisterWork {
                name, data, service,
                work <- new_work!("AopServiceRegisterWork::work"),
            }),
            GFP_KERNEL,
        )
    }
}

impl WorkItem for AopServiceRegisterWork {
    type Pointer = Pin<KBox<AopServiceRegisterWork>>;

    fn run(this: Pin<KBox<AopServiceRegisterWork>>) {
        let fwnode = this
            .data
            .dev
            .fwnode()
            .and_then(|x| x.get_child_by_name(this.name));
        let info = bindings::platform_device_info {
            parent: this.data.dev.as_raw(),
            name: this.name.as_ptr() as *const _,
            id: bindings::PLATFORM_DEVID_AUTO,
            res: ptr::null_mut(),
            num_res: 0,
            data: &this.service as *const EPICService as *const _,
            size_data: mem::size_of::<EPICService>(),
            dma_mask: 0,
            fwnode: fwnode.map(|x| x.as_raw()).unwrap_or(ptr::null_mut()),
            swnode: ptr::null_mut(),
            properties: ptr::null_mut(),
            of_node_reused: false,
        };
        let pdev = unsafe { from_err_ptr(bindings::platform_device_register_full(&info)) };
        match pdev {
            Err(e) => {
                dev_err!(
                    this.data.dev,
                    "Failed to create device for service {:?}: {:?}",
                    this.name,
                    e
                );
            }
            Ok(pdev) => {
                let res = this.data.subdevices.lock().push(pdev, GFP_KERNEL);
                if res.is_err() {
                    dev_err!(this.data.dev, "Failed to store subdevice");
                }
            }
        }
    }
}

impl AopData {
    fn new(dev: &platform::Device<Core<'_>>) -> Result<Arc<AopData>> {
        Arc::pin_init(
            pin_init!(
                AopData {
                    dev: dev.as_ref().into(),
                    rtkit <- new_mutex!(None),
                    endpoints <- pin_init::pin_init_array_from_fn(|i| {
                        new_mutex!(AFKEndpoint::new(AFK_ENDPOINT_START + i as u8))
                    }),
                    ep_shutdown <- FutureValue::pin_init(),
                    queue_acked <- new_condvar!(),
                    ap_asleep: AtomicBool::new(false),
                    sleep <- new_mutex!(false),
                    hid_listeners <- new_mutex!(KVec::new()),
                    subdevices <- new_mutex!(KVec::new()),
                }
            ),
            GFP_KERNEL,
        )
    }
    fn start(&self) -> Result<()> {
        {
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().unwrap();
            // a cold start sends no SetIOPPower, as macOS (wake()'s 0x220 went before Hello)
            rtk.as_mut().boot()?;
        }
        for ep in 0..AFK_ENDPOINT_COUNT {
            let rtk_ep_num = AFK_ENDPOINT_START + ep;
            let mut guard = self.rtkit.lock();
            let mut rtk = guard.as_mut().as_pin_mut().unwrap();
            if !rtk.as_mut().has_endpoint(rtk_ep_num) {
                continue;
            }
            rtk.as_mut().start_endpoint(rtk_ep_num)?;
            let ep_guard = self.endpoints[ep as usize].lock();
            ep_guard.start(rtk.as_mut())?;
        }
        Ok(())
    }
    fn register_service(
        self: Arc<Self>,
        ep: &mut AFKEndpoint,
        channel: u32,
        name: &[u8],
    ) -> Result<()> {
        let svc = EPICService {
            channel,
            endpoint: ep.index,
        };
        let dev_name = match name {
            b"aop-audio" => c_str!("audio"),
            b"las" => c_str!("las"),
            b"als" => c_str!("als"),
            b"accel" => c_str!("accel"),
            b"gyro" => c_str!("gyro"),
            _ => {
                return Ok(());
            }
        };
        // probe can call back into us, run it with locks dropped.
        let work = AopServiceRegisterWork::new(dev_name, self, svc)?;
        workqueue::system_dfl().enqueue(work);
        Ok(())
    }

    fn process_fakehid_report(&self, ep: &AFKEndpoint, ch: u32, data: &[u8]) -> Result<()> {
        let guard = self.hid_listeners.lock();
        for entry in &*guard {
            if entry.svc.endpoint == ep.index && entry.svc.channel == ch {
                return entry.listener.process_fakehid_report(data);
            }
        }
        Ok(())
    }

    fn shutdown_complete(&self) {
        self.ep_shutdown.complete(());
    }

    fn stop(&self) -> Result<()> {
        for ep in 0..AFK_ENDPOINT_COUNT {
            {
                let rtk_ep_num = AFK_ENDPOINT_START + ep;
                let mut guard = self.rtkit.lock();
                let mut rtk = guard.as_mut().as_pin_mut().unwrap();
                if !rtk.as_mut().has_endpoint(rtk_ep_num) {
                    continue;
                }
                let ep_guard = self.endpoints[ep as usize].lock();
                ep_guard.stop(rtk.as_mut())?;
            }
            self.ep_shutdown.wait();
            self.ep_shutdown.reset();
        }
        Ok(())
    }

    /// Stops (`stop`) or restarts endpoint `idx`'s queue, as AppleSPU::_stopQueue and
    /// _startQueue: 0xA4, answered by 0x87, or 0xA3, answered by 0x86. Only a queue whose rings
    /// are set up is stopped, and only one stopped here restarted. Its state follows the message
    /// sent, not the answer, so a resume restarts a queue whose stop was not acknowledged.
    fn set_queue(&self, idx: usize, stop: bool) -> Result {
        let (msg, ack) = if stop {
            (AFK_MSG_STOP, AFK_OPC_STOP_ACK)
        } else {
            (AFK_MSG_START, AFK_OPC_START_ACK)
        };
        let ep = &self.endpoints[idx];
        {
            let mut guard = self.rtkit.lock();
            let rtk = guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
            let mut ep_guard = ep.lock();
            if ep_guard.queue_stopped == stop
                || ep_guard.txbuf.is_none()
                || ep_guard.rxbuf.is_none()
            {
                return Ok(());
            }
            ep_guard.queue_ack = None;
            rtk.send_message(ep_guard.index, msg)?;
            ep_guard.queue_stopped = stop;
        }
        // Both locks dropped: the acknowledgement's handler takes them
        if wait_until(ep, &self.queue_acked, AFK_QUEUE_TIMEOUT, |e| {
            e.queue_ack == Some(ack)
        }) {
            Ok(())
        } else {
            Err(ETIMEDOUT)
        }
    }

    /// The echo of the AP power state `suspend` or `resume` sent (send_ap_asleep, under `rtkit`),
    /// waited for as set_queue waits for its acknowledgement: `rtkit` taken for each look and
    /// dropped between them. RTKit handles the echo on its ordered work queue behind any endpoint
    /// message queued before it, whose handler (recv_message) takes `rtkit`, so a wait under the
    /// lock would keep the echo back for the whole timeout.
    fn ap_asleep_wait(&self, asleep: bool) -> Result {
        let start = Instant::<Monotonic>::now();
        loop {
            let acked = self
                .rtkit
                .lock()
                .as_mut()
                .as_pin_mut()
                .ok_or(ENODEV)?
                .ap_asleep_acked(asleep)?;
            if acked {
                return Ok(());
            }
            if start.elapsed() >= AP_POWER_TIMEOUT {
                return Err(ETIMEDOUT);
            }
            fsleep(AP_POWER_POLL);
        }
    }

    fn send_call(
        &self,
        svc: &EPICService,
        subtype: u16,
        msg_bytes: &[u8],
        ret: Option<KVec<u8>>,
    ) -> Result<Arc<FutureValue<CallResult>>> {
        let ep_idx = svc.endpoint - AFK_ENDPOINT_START;
        // A queue resume left stopped restarts at its next call: RTKit refuses 0xA3 until the
        // AP's wake echo (0x20), which can come after resume's wait. One still stopped fails the
        // call below (EBUSY).
        if self.endpoints[usize::from(ep_idx)].lock().queue_stopped {
            let sleep = self.sleep.lock();
            if !*sleep {
                if let Err(e) = self.set_queue(usize::from(ep_idx), false) {
                    dev_warn!(
                        self.dev,
                        "Failed to restart endpoint {:#x}'s queue: {:?}\n",
                        svc.endpoint,
                        e
                    );
                }
            }
        }
        let mut rtk_guard = self.rtkit.lock();
        let mut rtk = rtk_guard.as_mut().as_pin_mut().ok_or(ENODEV)?;
        let mut ep_guard = self.endpoints[ep_idx as usize].lock();
        ep_guard.epic_notify(self, rtk.as_mut(), svc.channel, subtype, msg_bytes, ret)
    }

    fn patch_bootargs(
        &self,
        aop_mmio: &Mmio<'_, Region<AOP_MMIO_SIZE>>,
        patches: &[(u32, u64)],
    ) -> Result<()> {
        let offset = aop_mmio.read32(BOOTARGS_OFFSET) as usize;
        let size = aop_mmio.read32(BOOTARGS_SIZE) as usize;
        let mut arg_bytes = KVec::<u8>::from_elem(0, size, GFP_KERNEL)?;
        let aop_io_array: Mmio<'_, [u8; AOP_MMIO_SIZE]> = aop_mmio.try_cast()?;
        let bootargs = io_project!(aop_io_array, [try: offset .. offset+size]);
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
}

/// Every command's deadline in AppleSPUInterface::_sendCommandGated: 10 s from its send (27.3,
/// clock_interval_to_deadline(10, NSEC_PER_SEC) at 0xfffffe0009e745a8)
const EPIC_CALL_DEADLINE: Delta = Delta::from_secs(10);

impl AopData {
    /// A call given up on: its slot freed, so a late answer matches no call (handle_ipc); one
    /// that came before the lock is the result
    fn give_up_call(
        &self,
        svc: &EPICService,
        call: &Arc<FutureValue<CallResult>>,
    ) -> Option<CallResult> {
        self.endpoints[usize::from(svc.endpoint - AFK_ENDPOINT_START)]
            .lock()
            .forget_call(call);
        call.take()
    }
}

impl AOP for AopData {
    fn epic_call(&self, svc: &EPICService, subtype: u16, msg_bytes: &[u8]) -> Result<u32> {
        self.epic_call_timeout(svc, subtype, msg_bytes, EPIC_CALL_DEADLINE)
    }
    fn epic_call_timeout(
        &self,
        svc: &EPICService,
        subtype: u16,
        msg_bytes: &[u8],
        timeout: Delta,
    ) -> Result<u32> {
        let call = self.send_call(svc, subtype, msg_bytes, None)?;
        if let Some(res) = call.wait_timeout(timeout) {
            return res.retcode;
        }
        // Given up on, as AppleSPUInterface::_sendCommandGated takes its command off the pending
        // set once its deadline passed (27.3, 0xfffffe0009e743a8), so calls that go unanswered no
        // longer use the slots up
        self.give_up_call(svc, &call)
            .map_or(Err(ETIMEDOUT), |res| res.retcode)
    }
    fn epic_call_ret(
        &self,
        svc: &EPICService,
        subtype: u16,
        msg_bytes: &[u8],
        ret_len: usize,
    ) -> Result<(u32, KVec<u8>)> {
        let mut ret_buf = KVec::new();
        ret_buf.resize(ret_len, 0, GFP_KERNEL)?;
        let call = self.send_call(svc, subtype, msg_bytes, Some(ret_buf))?;
        let res = match call.wait_timeout(EPIC_CALL_DEADLINE) {
            Some(res) => res,
            None => self.give_up_call(svc, &call).ok_or(ETIMEDOUT)?,
        };
        Ok((res.retcode?, res.extra_data.ok_or(EIO)?))
    }
    fn add_fakehid_listener(
        &self,
        svc: EPICService,
        listener: Arc<dyn FakehidListener>,
    ) -> Result<()> {
        let mut guard = self.hid_listeners.lock();
        Ok(guard.push(ListenerEntry { svc, listener }, GFP_KERNEL)?)
    }
    fn remove_fakehid_listener(&self, svc: &EPICService) -> bool {
        let mut guard = self.hid_listeners.lock();
        for i in 0..guard.len() {
            if guard[i].svc == *svc {
                guard.swap_remove(i);
                return true;
            }
        }
        false
    }
    fn remove(&self) {
        // The sensors and the audio first: their removal stops their reports through the running
        // AOP (the IMU's set_interval(0) while it streams)
        {
            let guard = self.subdevices.lock();
            for pdev in &*guard {
                unsafe {
                    bindings::platform_device_unregister(*pdev);
                }
            }
        }
        if let Err(e) = self.stop() {
            dev_err!(self.dev, "Failed to stop AOP {:?}", e);
        }
        self.rtkit.lock().as_mut().set(None);
    }
    fn suspend(&self) {
        let mut sleep = self.sleep.lock();
        *sleep = true;
        for idx in 0..self.endpoints.len() {
            if let Err(e) = self.set_queue(idx, true) {
                dev_err!(
                    self.dev,
                    "Failed to stop endpoint {:#x}'s queue: {:?}\n",
                    usize::from(AFK_ENDPOINT_START) + idx,
                    e
                );
            }
            self.endpoints[idx].lock().cancel_calls();
        }
        // As macOS's RTBuddy for the AOP, which it does not power-manage: the AP's state only
        // (0x201), the AOP's own untouched. Recorded before the echo: one that comes late still
        // moves RTKit's AP state, which then refuses every endpoint message until resume's 0x20.
        // Sent under `rtkit`, its echo waited for without it (ap_asleep_wait). Once a sleep, suspend
        // to RAM's too: the firmware panics on the state it already holds ("Invalid AP power", #801).
        let sent = {
            let mut guard = self.rtkit.lock();
            let Some(rtk) = guard.as_mut().as_pin_mut() else {
                return;
            };
            self.ap_asleep.store(true, Ordering::Relaxed);
            rtk.send_ap_asleep(true)
        };
        if let Err(e) = sent.and_then(|()| self.ap_asleep_wait(true)) {
            dev_err!(self.dev, "Failed to report the AP's sleep: {:?}\n", e);
        }
    }
    fn resume(&self) {
        let mut sleep = self.sleep.lock();
        // RTKit sends to an endpoint only once the AP state is 0x20 again
        if self.ap_asleep.swap(false, Ordering::Relaxed) {
            let sent = self
                .rtkit
                .lock()
                .as_mut()
                .as_pin_mut()
                .map(|rtk| rtk.send_ap_asleep(false));
            if let Some(Err(e)) = sent.map(|r| r.and_then(|()| self.ap_asleep_wait(false))) {
                dev_err!(self.dev, "Failed to report the AP awake: {:?}\n", e);
            }
        }
        for idx in 0..self.endpoints.len() {
            if let Err(e) = self.set_queue(idx, false) {
                dev_err!(
                    self.dev,
                    "Failed to restart endpoint {:#x}'s queue: {:?}\n",
                    usize::from(AFK_ENDPOINT_START) + idx,
                    e
                );
            }
        }
        *sleep = false;
    }
}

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
impl rtkit::Operations for AopData {
    type Data = Arc<AopData>;
    type Buffer = NoBuffer;

    fn recv_message(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, ep: u8, msg: u64) {
        let mut guard = data.rtkit.lock();
        let mut rtk = guard.as_mut().as_pin_mut().unwrap();
        let mut ep_guard = data.endpoints[(ep - AFK_ENDPOINT_START) as usize].lock();
        let ret = ep_guard.recv_message(data, rtk.as_mut(), msg);
        if let Err(e) = ret {
            dev_err!(data.dev, "Failed to handle rtkit message, error: {:?}", e);
        }
    }

    fn crashed(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, _crashlog: Option<&[u8]>) {
        dev_err!(data.dev, "AOP firmware crashed");
    }
}

#[repr(transparent)]
struct AopDriver(Arc<dyn AOP>);

struct AopHwConfig {
    ec0p: u64,
    alig: u64,
    aopt: u64,
}

const HW_CFG_T8103: AopHwConfig = AopHwConfig {
    ec0p: 0x020000,
    aopt: 1,
    alig: 128,
};
const HW_CFG_T8112: AopHwConfig = AopHwConfig {
    ec0p: 0x020000,
    aopt: 0,
    alig: 128,
};
const HW_CFG_T6000: AopHwConfig = AopHwConfig {
    ec0p: 0x020000,
    aopt: 0,
    alig: 64,
};
const HW_CFG_T6020: AopHwConfig = AopHwConfig {
    ec0p: 0x0100_00000000,
    aopt: 0,
    alig: 64,
};

kernel::of_device_table!(
    OF_TABLE,
    <AopDriver as platform::Driver>::IdInfo,
    [
        (of::DeviceId::new(c_str!("apple,t8103-aop")), &HW_CFG_T8103),
        (of::DeviceId::new(c_str!("apple,t8112-aop")), &HW_CFG_T8112),
        (of::DeviceId::new(c_str!("apple,t6000-aop")), &HW_CFG_T6000),
        (of::DeviceId::new(c_str!("apple,t6020-aop")), &HW_CFG_T6020),
    ]
);

impl platform::Driver for AopDriver {
    type IdInfo = &'static AopHwConfig;
    type Data<'bound> = AopDriver;

    const OF_ID_TABLE: Option<of::IdTable<Self::IdInfo>> = Some(&OF_TABLE);
    const HAS_SUSPEND: bool = true;
    const HAS_RESUME: bool = true;

    fn probe<'bound>(
        pdev: &'bound platform::Device<Core<'_>>,
        info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let cfg = info.ok_or(ENODEV)?;
        unsafe { pdev.dma_set_mask_and_coherent(DmaMask::new::<42>())? };
        let aop_req = pdev.io_request_by_index(0).ok_or(EINVAL)?;
        let aop_mmio = aop_req.iomap_sized::<AOP_MMIO_SIZE>()?;
        let asc_req = pdev.io_request_by_index(1).ok_or(EINVAL)?;
        let asc_mmio = asc_req.iomap_sized::<ASC_MMIO_SIZE>()?;
        let asc_mmio = asc_mmio.as_view().relaxed();
        let data = AopData::new(pdev)?;
        let aop_mmio = aop_mmio.as_view();
        // EC0p and ED0p: where __ETEXT and __EDATA sit in the AOP's DART, segment-ranges' remap as macOS writes them
        // (AppleSPUFirmwareService::configExternalSegmentsForPreloadedFirmware), passed by m1n1; the constant only
        // for a DT without them
        let node = pdev.as_ref().fwnode().ok_or(EIO)?;
        let ec0p = node.property_read::<u64>(c"apple,ec0p").optional();
        let ed0p = node.property_read::<u64>(c"apple,ed0p").optional();
        dev_info!(pdev.as_ref(), "EC0p {:#x}{}, ED0p {:?}\n", ec0p.unwrap_or(cfg.ec0p),
                  if ec0p.is_some() { " (m1n1's)" } else { "" }, ed0p);
        let mut args = KVec::new();
        args.push((from_fourcc(b"EC0p"), ec0p.unwrap_or(cfg.ec0p)), GFP_KERNEL)?;
        if let Some(v) = ed0p {
            args.push((from_fourcc(b"ED0p"), v), GFP_KERNEL)?;
        }
        args.push((from_fourcc(b"nCal"), 0x0), GFP_KERNEL)?;
        args.push((from_fourcc(b"alig"), cfg.alig), GFP_KERNEL)?;
        args.push((from_fourcc(b"AOPt"), cfg.aopt), GFP_KERNEL)?;
        data.patch_bootargs(&aop_mmio, &args)?;
        let rtkit = rtkit::RtKit::<AopData>::new(pdev.as_ref(), None, 0, data.clone())?;
        data.rtkit.lock().as_mut().set(Some(rtkit));
        asc_mmio.update(ASC_CPU_CONTROL, |r| r.with_const_cpu_run::<1>());
        data.start()?;
        let data = data as Arc<dyn AOP>;
        Ok(Self(data))
    }

    // The sensors, the AOP's children, have stopped their reports by now (the PM core suspends a
    // device's children first). Errors are logged, not returned: the PM core would not resume a
    // device whose suspend failed, though it resumes its children, whose calls would then meet
    // stopped queues.
    fn suspend<'bound>(
        _pdev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        this.0.suspend();
        Ok(())
    }

    fn resume<'bound>(
        _pdev: &'bound platform::Device<Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        this.0.resume();
        Ok(())
    }
}

impl Drop for AopDriver {
    fn drop(&mut self) {
        self.0.remove();
    }
}

unsafe impl Send for AopDriver {}

module_platform_driver! {
    type: AopDriver,
    name: "apple_aop",
    description: "AOP driver",
    license: "Dual MIT/GPL",
}
