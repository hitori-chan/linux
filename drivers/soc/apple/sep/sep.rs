// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) The Asahi Linux Contributors
#![recursion_limit = "2048"]

//! Apple SEP: Touch ID on the M3 Max (t6034), with a FIDO2 authenticator, a hwrng and sealing on the SEP's keys.
//!
//! Asahi's sep.rs (the platform driver, the mailbox, the DMA buffers) with macOS's warm path in place of its cold
//! boot: iBoot boots the sepOS before m1n1 (`/chosen/sepfw-load-at-boot`), and macOS's AppleSEPManager then only
//! registers its shared memory and enables the apps, which the bring-up follows in macOS's order
//! (docs/hardware/TOUCHID.md, SEP-PROTOCOLS.md). The DT has the SEP's DART, mailbox and this node (`apple,t6031-sep`),
//! which m1n1 fills through the `sep` alias (the boot manifests, the sepfw region, the OS UUID, protected-data-access,
//! cpx-encryption-mode).
//!
//! The probe has everything it needs before it sends anything, or it does not attach: the xART store, the `.gl` of the
//! internal disk's iBoot System Container, found and read whole (disk.rs, apfs.rs, xart.rs), then held against the
//! disk once more as the partition is opened for writing; the sensor's factory calibration beside it; the node's
//! properties. There is no other source of the store, no parameter and no file that names one: an old copy shown to the
//! SEP makes it build its records anew, and macOS's key store does not take those (TOUCHID.md). Then, one request at a
//! time, the first answer that is not macOS's ending it:
//! - the shared memory's registration (endpoint 0xFE), once a boot, and the discovery;
//! - `hdcp`'s and `xarm`'s enables and the security mode, `hdcp`'s interfaces launched, `stac`'s enable and power-on;
//! - the xART service (xarm.rs), held as macOS holds it until its gigalocker is open: the root records and the lockers
//!   from the store in memory, each write and delete carried to the disk as macOS carries it, synced and read back,
//!   before its answer (write_through). A record that is bad, a root record that is missing, or a write the disk did
//!   not take stops the service: that request and every one after it are held, never answered;
//! - the key store (sks.rs): its start-up, and with the authenticator on, the kept bag (`apple-sep-identity.kb`);
//! - `scrd` and `sbio`: SBIO's queries that need no sensor, `scrd`'s INITIALIZE;
//! - the sensor's bring-up through SBIO, relayed over sensor.c, its calibration, the bring-up again, the sensor off;
//! - `/dev/apple-sep-bio` ready (bio.rs, include/uapi/linux/apple-sep-bio.h): a user's session unlocked with their
//!   identity, then enrolments and matches.
//!
//! What may be sent is fixed by proto::allowed, checked in `SepData::send`, the only way to the mailbox. The SEP's own
//! messages are logged, never answered, but for the xART service's requests. The block-device access is disk.c's, the
//! sensor access sensor.c's; no boot or reset message is sent, and SLEEP only at shutdown.

/// The detailed logging (`apple_sep.verbose=1`): every message, SBIO transaction, key store reply and the sensor's
/// status. Without it the driver logs that /dev/apple-sep-bio is ready, one line per operation and the errors. No
/// identity bytes (its UUID, its secret, the key store's images) at either level.
static VERBOSE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

pub(crate) fn verbose() -> bool {
    VERBOSE.load(core::sync::atomic::Ordering::Relaxed)
}

/// dev_info! under `verbose`.
macro_rules! vinfo {
    ($($t:tt)*) => {
        if $crate::verbose() {
            kernel::dev_info!($($t)*)
        }
    };
}

mod apfs;
mod bio;
mod ctl;
mod disk;
mod fido;
mod inbox;
mod mesa;
mod proto;
mod rk;
mod shmem;
mod sks;
mod sleep;
mod xarm;
mod xart;

use core::fmt::Write as _;
use kernel::{
    bindings,
    device,
    dma,
    dma::Device as _,
    firmware::Firmware,
    module_platform_driver,
    new_condvar,
    new_mutex,
    of,
    platform,
    prelude::*,
    soc::apple::mailbox::{
        MailCallback,
        Mailbox,
        Message, //
    },
    sync::{
        aref::ARef,
        atomic::{
            Atomic,
            Relaxed, //
        },
        barrier,
        Arc,
        CondVar,
        CondVarTimeoutResult,
        Mutex, //
    },
    time,
    types::ForeignOwnable,
    workqueue::{
        self,
        impl_has_work,
        new_work,
        Work,
        WorkItem, //
    }, //
};

use proto::{App, Data, Step};
use shmem::ShMem;

/// How long the bring-up waits for the sensor's driver to bind (the SPI controller's and the
/// sensor's modules load from udev beside this one).
const SENSOR_WAIT_MS: u32 = 30_000;

/// The user's wrapped identity bag, which holds no secret, by the firmware loader (the initramfs's copy): the
/// authenticator starts on it before the root is open (keys_early).
const IDENTITY_BAG_FW: &CStr = c"apple-sep-identity.kb";
/// The node's properties, m1n1's: the OS UUID's 16 bytes (absent: none) and protected-data-access.
const OS_UUID_PROP: &CStr = c"apple,os-uuid";
const PDA_PROP: &CStr = c"apple,protected-data-access";
/// m1n1's copy of the ADT's /defaults/cpx-encryption-mode (0 when the ADT lacks it, as set_env reads it), which set_env
/// sends.
const CPX_PROP: &CStr = c"apple,cpx-encryption-mode";
/// Without the property: the value in 27.3's ADT for this Mac
/// (its IPSW's DeviceTree.j514map).
const CPX_DEFAULT: u32 = 2;
/// How long after the xART service opens the discovery may take to name `sks ` (after the xART reads).
const SKS_ANNOUNCE_MS: u32 = 15_000;
/// hdcp's and stac's replies, as the control endpoint's.
const APP_TIMEOUT_MS: u32 = 2000;
/// An SBIO transaction's wait (AppleSEPGenericTransfer::transact, 10 s) and scrd's (sendSEPCommand, 5 s).
const SBIO_TIMEOUT_MS: u32 = 10_000;
const SCRD_TIMEOUT_MS: u32 = 5000;
/// The longest window a capture may wait for a finger, and how often it reads the status without the sensor's
/// interrupt.
const CAPTURE_MS: u32 = 120_000;
const CAPTURE_POLL_MS: u32 = 10;
/// With the sensor's interrupt, the longest wait between status reads: AppleMesa's capture watchdog
/// (`captureWatchdogAction` 0xfffffe000920d8c8, 500 ms; work/scratch/agents/sep-users-lock-irq.md sec. 1).
const CAPTURE_WATCHDOG_MS: u32 = 500;
/// At shutdown: how long the clients' requests in flight may take to end before SLEEP, and SLEEP's own answer
/// (macOS's `systemWillShutdown` waits 15 s for it).
const SHUTDOWN_QUIET_MS: u32 = 5000;
const SLEEP_REPLY_MS: u32 = 15000;
/// 0x08's done flag without an error: the enrolment is complete.
const ENROL_COMPLETE: &str = "the enrolment complete (0x08's done flag)";
/// capture_image's answer to a cancel (bio.rs).
const CAPTURE_CANCELLED: &str = "the capture cancelled";
/// capture_image's answer when no finger came.
const CAPTURE_NO_IMAGE: &str = "no image within the window";
/// capture_image's and wait_lift's answer to a signal in the caller's system call, the freezer's at a suspend among
/// them: the sensor stays as it was, and the call restarts (bio.rs: -ERESTARTSYS).
const CAPTURE_INTERRUPTED: &str = "a signal pending in the capture's system call";
/// xART requests held before the service opens (macOS: one, op 0x0e) or after it stops.
const HELD_MAX: usize = 16;
/// The users whose lock state is kept (the sessions', the master's and the owner's, 501).
const LOCKS_MAX: usize = 8;

/// The SEP DART's window (the ADT's vm-base and vm-size, the node's `iommus`): every buffer handed to the SEP
/// must lie in it, and its address >> 12 must fit the message's 32-bit data.
const WINDOW_BASE: u64 = 0x100_0000_4000;
const WINDOW_END: u64 = WINDOW_BASE + 0x3ff0_0000;

/// Step 1 saw the first answer within 0.3 s.
const FIRST_RESPONSE_MS: u32 = 5000;
/// The discovery is over once nothing came for this long (macOS sent its first enable right after the
/// burst; sep-1.log 1527-1531).
const QUIET_MS: u32 = 300;
const SETTLE_MAX_MS: u32 = 10_000;
const POLL_MS: u32 = 50;
/// How long the driver watches after its last message before the summary.
const WATCH_MS: u32 = 15_000;

/// Every received message is logged up to this many, then every 256th.
const RX_LOG_MAX: u64 = 4096;

const MAX_APPS: usize = 32;

/// One registration per boot, as AppleSEPBooter sends one per reset. The driver is built in
/// (CONFIG_APPLE_SEP=y), so this outlives a node removed and added again.
static REGISTERED: Atomic<bool> = Atomic::new(false);

/// A 4CC carried big-endian in a message's data.
struct FourCc(u32);

impl kernel::fmt::Display for FourCc {
    fn fmt(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        for b in self.0.to_be_bytes() {
            let c = if b.is_ascii_graphic() || b == b' ' {
                b as char
            } else {
                '.'
            };
            f.write_char(c)?;
        }
        Ok(())
    }
}

/// Bytes in hex, space-separated, for the log.
struct Hex<'a>(&'a [u8]);

impl kernel::fmt::Display for Hex<'_> {
    fn fmt(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        let mut gap = "";
        for b in self.0 {
            write!(f, "{}{:02x}", gap, b)?;
            gap = " ";
        }
        Ok(())
    }
}

#[derive(Clone, Copy)]
struct DiscApp {
    ep: u8,
    name: Option<u32>,
    sizes: Option<u32>,
}

impl DiscApp {
    const EMPTY: DiscApp = DiscApp {
        ep: 0,
        name: None,
        sizes: None,
    };
}

struct State {
    ctl: ctl::Slot,
    rx_total: u64,
    apps: [DiscApp; MAX_APPS],
    n_apps: usize,
    /// The endpoint (hdcp's, stac's) whose next message the bring-up waits for, and that message.
    app_wait: Option<u8>,
    app_reply: Option<Message>,
    /// The xART service answers requests (`SepData::serve_xarm`) from when the bring-up opens it until
    /// it stops; before and after, they are held here.
    serving: bool,
    stopped: Option<&'static str>,
    held: [Option<Message>; HELD_MAX],
    n_held: usize,
    held_lost: u32,
    /// The key store's request in flight (its command and sequence number), its reply, and the counts.
    sks_wait: Option<(u8, u8)>,
    sks_reply: Option<Message>,
    sks: SksCounts,
    /// SBIO's and scrd's traffic.
    sbio: SbioCounts,
    /// Each user's last lock state from the SEP's request 1 (proto::SEP_REQ_LOCK_STATE), {uid, state}.
    locks: [(u32, u16); LOCKS_MAX],
    n_locks: usize,
}

/// SBIO's and scrd's traffic, for the summary.
#[derive(Clone, Copy, Default)]
struct SbioCounts {
    sent: u32,
    replies: u32,
    /// Error packets (marker 0xFF) and replies with a nonzero status.
    refused: u32,
    /// The SEP's own messages on sbio (marker below 0xFC) and scrd's for no request, never answered.
    sep_msgs: u32,
    outcome: Option<&'static str>,
    scrd: Option<&'static str>,
    /// How the sensor's part ended.
    mesa: Option<&'static str>,
    /// The last scrd request ID (INITIALIZE's is 1).
    scrd_id: u32,
}

/// The key store's traffic, for the summary.
#[derive(Clone, Copy)]
struct SksCounts {
    sent: u32,
    replies: u32,
    /// Replies for no request in flight (late, or not ours).
    stray: u32,
    /// The SEP's own messages (byte 1 below 0x80), never answered.
    sep_msgs: u32,
    /// Reply images whose digest __payload_hash accepts or refuses (a refusal is logged only).
    digest_good: u32,
    digest_bad: u32,
    /// How the start-up ended; None before it began.
    outcome: Option<&'static str>,
    /// The negotiated header version, once the start-up has it.
    version: u32,
    /// How the first identity's sequence ended; None before it began.
    identity: Option<&'static str>,
    /// The sequence number the key store's next request takes.
    next_seq: u8,
}

impl State {
    fn hold(&mut self, msg: Message) {
        if self.n_held < HELD_MAX {
            self.held[self.n_held] = Some(msg);
            self.n_held += 1;
        } else {
            self.held_lost += 1;
        }
    }
}

impl State {
    fn app(&mut self, ep: u8) -> Option<&mut DiscApp> {
        if let Some(i) = self.apps[..self.n_apps].iter().position(|a| a.ep == ep) {
            return Some(&mut self.apps[i]);
        }
        if self.n_apps == MAX_APPS {
            return None;
        }
        self.apps[self.n_apps] = DiscApp {
            ep,
            ..DiscApp::EMPTY
        };
        self.n_apps += 1;
        Some(&mut self.apps[self.n_apps - 1])
    }

    fn find(&self, ep: u8) -> Option<DiscApp> {
        self.apps[..self.n_apps]
            .iter()
            .find(|a| a.ep == ep)
            .copied()
    }
}

/// What came of one relayed image: go on (the image used for the enrolment or not), or stop, and why.
enum Relay {
    /// The image used for the enrolment, the progress (0-255), the assessment's feedback.
    Next(bool, u8, u32),
    Done(&'static str),
}

/// An SBIO transaction's answer: its status (an error packet's, or u32::MAX for one with status 0) and its data.
struct SbioReply {
    status: u32,
    /// kvmalloc'ed: a saved record runs to 0x500000 bytes.
    data: KVVec<u8>,
}

/// An app's out-of-line pair: `inbound` the SEP reads (ops 0x04, 0x02), `outbound` it writes (0x05, 0x03).
struct OolPair {
    inbound: ShMem,
    outbound: ShMem,
}

struct Bufs {
    shmem: Option<ShMem>,
    ool: [Option<OolPair>; 6],
}

fn app_index(app: App) -> Option<usize> {
    match app {
        App::Hdcp => Some(0),
        App::Xarm => Some(1),
        App::Stac => Some(2),
        App::Sks => Some(3),
        App::Scrd => Some(4),
        App::Sbio => Some(5),
        App::None => None,
    }
}

/// The apps the discovery must show before the first enable.
const ALL_APPS: [App; 3] = [App::Hdcp, App::Xarm, App::Stac];
/// Every app with buffers: those, sks, which the discovery names only after the xART reads, and scrd and sbio.
const BUF_APPS: [App; 6] = [
    App::Hdcp,
    App::Xarm,
    App::Stac,
    App::Sks,
    App::Scrd,
    App::Sbio,
];

fn op_name(op: u8) -> &'static str {
    match op {
        proto::OP_OOL_IN_ADDR => "in address",
        proto::OP_OOL_OUT_ADDR => "out address",
        proto::OP_OOL_IN_SIZE => "in size",
        proto::OP_OOL_OUT_SIZE => "out size",
        proto::OP_SECMODE => "security mode request",
        _ => "?",
    }
}

fn iova_ok(iova: u64, len: usize) -> bool {
    iova % shmem::SEP_PAGE as u64 == 0
        && iova >= WINDOW_BASE
        && iova
            .checked_add(len as u64)
            .is_some_and(|end| end <= WINDOW_END)
        && (iova >> proto::UNIT_SHIFT) <= u64::from(u32::MAX)
}

/// Nonzero bytes in a buffer and the first one's offset.
fn nonzero(buf: &ShMem, off: usize, len: usize) -> (usize, Option<usize>) {
    // SAFETY: a read of coherent memory the SEP may be writing, for the log only: a torn read only skews it.
    let s = unsafe { &buf.as_ref()[off..off + len] };
    let n = s.iter().filter(|&&b| b != 0).count();
    (n, s.iter().position(|&b| b != 0))
}

fn machine_is_t6034() -> bool {
    let compats: [*const kernel::ffi::c_char; 2] =
        [c"apple,t6034".as_char_ptr(), core::ptr::null()];
    // SAFETY: a NULL-terminated array of NUL-terminated strings, valid for the call.
    unsafe { bindings::of_machine_compatible_match(compats.as_ptr()) }
}

/// The store opened on the disk for the SEP's writes: the partition read and write (disk.c checks again that it is the
/// internal disk's iBoot System Container) and the whole `.gl` on it read once more, from the disk, and compared with
/// what xart_inputs read, so that the store the SEP is served is the one its writes go to and no read of it went wrong;
/// then what gl_fixup_rev_init deletes at every open, when it is what a crash inside one of our own writes leaves
/// (Store::fixes_ours), deleted through, as macOS's gl_open would before it serves the SEP. Anything else and the
/// driver does not attach: nothing is sent.
fn xart_live(
    dev: &device::Device<device::Core<'_>>,
    store: &mut xart::Store,
    ext: disk::Extents,
) -> Result<disk::Live> {
    let on = ext.dev();
    let live = disk::Live::open(ext).inspect_err(|e| {
        dev_err!(
            dev,
            "[sep2] xART: the partition {:?} did not open read and write ({:?}): not attaching\n",
            on,
            e
        );
    })?;
    match live.holds(0, store.bytes(0, store.size())) {
        Ok(true) => {}
        Ok(false) => {
            dev_err!(
                dev,
                "[sep2] xART: the .gl on the disk is not the one read before: not attaching\n"
            );
            return Err(EINVAL);
        }
        Err(why) => {
            dev_err!(
                dev,
                "[sep2] xART: the .gl's second read: {}: not attaching\n",
                why
            );
            return Err(EIO);
        }
    }
    if let Err(why) = store.fixes_ours() {
        dev_err!(dev, "[sep2] xART: the .gl holds what gl_fixup_rev_init deletes, but {}: not attaching (macOS's next boot repairs it)\n", why);
        return Err(EINVAL);
    }
    let mut fixed = 0;
    while fixed < store.fixes().len() {
        let (slot, why, kept) = {
            let f = &store.fixes()[fixed];
            (f.slot, f.why, f.kept)
        };
        let rev = store.rev_of(slot);
        let (ty, len) = store.kind_of(slot);
        if let Err(e) = store.delete_checked(&store.fixes()[fixed]) {
            dev_err!(dev, "[sep2] xART: slot {} (type {}, {:#x} bytes, revision {:#x}): {}: nothing deleted, not attaching\n", slot, ty, len, rev, e);
            return Err(EINVAL);
        }
        dev_warn!(dev, "[sep2] xART: deleting slot {} (type {}, {:#x} bytes, revision {:#x}; the store's {:#x}): {}\n", slot, ty, len, rev, store.rev(), why);
        if let Err(e) = delete_through(store, &live, slot) {
            dev_err!(
                dev,
                "[sep2] xART: slot {}'s delete, as gl_fixup_rev_init's: {}: not attaching\n",
                slot,
                e
            );
            return Err(EIO);
        }
        match kept {
            Some(k) => dev_warn!(
                dev,
                "[sep2] xART: slot {} deleted, synced and read back: {} (revision {:#x}; slot {}'s {:#x} kept), as gl_fixup_rev_init does\n",
                slot, why, rev, k, store.rev_of(k)
            ),
            None => dev_warn!(dev, "[sep2] xART: slot {} deleted, synced and read back: {}, as gl_fixup_rev_init does\n", slot, why),
        }
        fixed += 1;
    }
    store.fixed();
    vinfo!(
        dev,
        "[sep2] xART: the .gl's {} extents on {:?} hold what was read; the SEP's writes go to the disk\n",
        live.ext.count(),
        on
    );
    Ok(live)
}

/// biometrickitd's save list (BiometricSupport `-[BiometricKitXPCServer getCatacombSaveListForComponents:list:]`
/// 0x238a2ac0c, with no list given): the components 0x6b shows save-pending (bit 2, active or not) but the master,
/// in 0x6b's order, then the master (−1) when any one is, the master included.
fn save_order(comps: &[(i32, u32)]) -> Result<KVec<i32>> {
    let pending = |st: u32| st & proto::COMPONENT_SAVE_PENDING != 0;
    let mut v = KVec::new();
    for &(w, _) in comps
        .iter()
        .filter(|c| c.0 != proto::USER_SYSTEM && pending(c.1))
    {
        v.push(w, GFP_KERNEL)?;
    }
    if comps.iter().any(|c| pending(c.1)) {
        v.push(proto::USER_SYSTEM, GFP_KERNEL)?;
    }
    Ok(v)
}

/// The sensor's factory calibration, the Hardware volume's FDR record `FSCl-<serial>` as macOS's FactoryData cache
/// holds it, beside the `.gl` in the iBoot System Container (docs/hardware/TOUCHID.md): a DER sequence {"comb",
/// {"fdrd", the IMG4: FSCl's IM4P and its manifest}, {"secb", ...}}, 0xfff8 bytes here. Only its shape is checked: the
/// SEP checks its signature and the sensor's serial number in it (setCalibrationData's 0x12e and 0x12f). It is
/// per-device factory data, never logged, nor its file's name (the serial).
fn calibration_input(
    dev: &device::Device<device::Core<'_>>,
    found: core::result::Result<KVVec<u8>, &'static str>,
) -> Result<KVVec<u8>> {
    let v = found.map_err(|why| {
        dev_err!(
            dev,
            "[sep2] mesa: the calibration beside the .gl: {}: not attaching\n",
            why
        );
        EINVAL
    })?;
    let d = &v[..];
    // 30 82 hi lo: a sequence whose two-byte length covers the file, then 16 04 "comb"
    if d.len() < 10
        || d.len() > proto::CALIBRATION_MAX
        || d[..2] != [0x30, 0x82]
        || usize::from(u16::from_be_bytes([d[2], d[3]])) + 4 != d.len()
        || &d[4..10] != b"\x16\x04comb"
    {
        dev_err!(dev, "[sep2] mesa: the calibration ({:#x} bytes) is not one FDR \"comb\" record: not attaching\n", d.len());
        return Err(EINVAL);
    }
    vinfo!(
        dev,
        "[sep2] mesa: the sensor's calibration, an FDR record of {:#x} bytes (not logged)\n",
        v.len()
    );
    Ok(v)
}

/// gl_rec_write carried to the disk: the plan; the disk checked to hold the store's bytes where the write goes (the new
/// slot whole, the old slot's first 0x1000 bytes); the store in memory written; then in this order, each on the flash
/// (Live::write) and read back before the next, the new slot but its first block, that block with the header, and the
/// old slot's cleared start. macOS writes the new slot in one step; with its header last, a power cut at any point
/// leaves the key as it was before (its old record, or none) or the new record whole:
/// - before the header is on the flash: the old record, or none. The SEP had no answer, so none is true;
/// - after it: the new record, the old one's slot deleted at the next open if its clear was cut (Store::fixes_ours);
/// - after the answer: the new record, as all three steps are on the flash then.
///
/// A refusal of gl_rec_write's changes nothing and is returned for its status. Err: the disk did not hold the store, or
/// a write, its flush or its read-back failed; the store in memory may then be ahead of the disk, and the caller stops
/// the service.
fn write_through(
    store: &mut xart::Store,
    live: &disk::Live,
    k: &xart::Key,
    data: &[u8],
) -> core::result::Result<xart::Write, &'static str> {
    let (slot, old) = match store.plan(k, data) {
        Ok(p) => p,
        Err((status, why)) => return Ok(xart::Write::Refused { status, why }),
    };
    let at = slot * xart::SLOT;
    if !live.holds(at, store.bytes(at, xart::SLOT))? {
        return Err("the disk's new slot is not as the store has it: nothing written");
    }
    if let Some(o) = old {
        if !live.holds(o * xart::SLOT, store.bytes(o * xart::SLOT, xart::DELETE))? {
            return Err("the disk's old slot is not as the store has it: nothing written");
        }
    }
    let w = store.write(k, data);
    match w {
        xart::Write::Done {
            slot: s, old: o, ..
        } if s == slot && o == old => {}
        _ => {
            return Err(
                "the write in memory went elsewhere than its plan: nothing written to the disk",
            )
        }
    }
    live.write(
        at + xart::HEAD,
        store.bytes(at + xart::HEAD, xart::SLOT - xart::HEAD),
    )?;
    live.write(at, store.bytes(at, xart::HEAD))?;
    if let Some(o) = old {
        live.write(o * xart::SLOT, store.bytes(o * xart::SLOT, xart::DELETE))?;
    }
    Ok(w)
}

/// gl_rec_delete carried to the disk: the slot's first 0x1000 bytes checked, cleared in memory, written to the flash
/// and read back. One block, so a power cut leaves the record whole or gone.
fn delete_through(
    store: &mut xart::Store,
    live: &disk::Live,
    slot: usize,
) -> core::result::Result<(), &'static str> {
    let at = slot * xart::SLOT;
    if !live.holds(at, store.bytes(at, xart::DELETE))? {
        return Err("the disk's slot is not as the store has it: nothing deleted");
    }
    store.delete(slot);
    live.write(at, store.bytes(at, xart::DELETE))
}

/// The store's and the calibration's reads: the internal disk's iBoot System Container (disk.c), its `.gl` and the
/// calibration found in it and read whole, the partition read-only meanwhile (disk::scan); both root records checked as
/// gl_rec_read checks them. No container, more than one, a read that failed or came short, a `.gl` that does not parse,
/// a root record missing or bad: the driver does not attach, and nothing is sent.
fn xart_inputs(
    dev: &device::Device<device::Core<'_>>,
) -> Result<(xart::Store, disk::Extents, KVVec<u8>)> {
    let (major, minor) = disk::find().inspect_err(|e| {
        dev_err!(dev, "[sep2] xART: no one iBoot System Container on the internal disk ({:?}): not attaching\n", e);
    })?;
    let found = disk::scan(major, minor).map_err(|why| {
        dev_err!(
            dev,
            "[sep2] xART: the iBoot System Container on ({}, {}): {}: not attaching\n",
            major,
            minor,
            why
        );
        EINVAL
    })?;
    let store = xart::Store::new(&found.gl).map_err(|why| {
        dev_err!(dev, "[sep2] xART: the .gl: {}: not attaching\n", why);
        EINVAL
    })?;
    vinfo!(
        dev,
        "[sep2] xART: the .gl on ({}, {}), {} extents, {:#x} bytes, {} slots, {} used, revision {:#x}, {} for gl_fixup_rev_init to delete\n",
        major,
        minor,
        found.ext.count(),
        store.size(),
        store.slots(),
        store.used(),
        store.rev(),
        store.fixes().len()
    );
    for f in store.fixes() {
        match f.kept {
            Some(k) => dev_warn!(
                dev,
                "[sep2] xART: slot {}: {} (slot {} kept)\n",
                f.slot,
                f.why,
                k
            ),
            None => dev_warn!(dev, "[sep2] xART: slot {}: {}\n", f.slot, f.why),
        }
    }
    for (ty, name) in [(xart::TYPE_ROOT_SEP, "SEP"), (xart::TYPE_ROOT_USER, "user")] {
        match store.find(&xart::root_key(ty), xart::ROOT_MAX) {
            xart::Lookup::Found(r) => vinfo!(
                dev,
                "[sep2] xART: the {} root record in slot {}, {:#x} bytes, its CRC-32 good, CRC-16 {:#06x}\n",
                name,
                r.slot,
                r.data.len(),
                xart::crc16(r.data)
            ),
            xart::Lookup::Absent => {
                dev_err!(
                    dev,
                    "[sep2] xART: the .gl holds no {} root record: not attaching\n",
                    name
                );
                return Err(ENOENT);
            }
            xart::Lookup::Bad { slot, why } => {
                dev_err!(
                    dev,
                    "[sep2] xART: the {} root record in slot {}: {}: not attaching\n",
                    name,
                    slot,
                    why
                );
                return Err(EINVAL);
            }
        }
    }
    let calibration = calibration_input(dev, found.calibration)?;
    Ok((store, found.ext, calibration))
}

/// The node's inputs for the xART service: the OS UUID (absent: none) and protected-data-access.
fn node_inputs(dev: &device::Device<device::Core<'_>>) -> Result<(Option<[u8; 16]>, u8)> {
    let node = dev.fwnode().ok_or(ENODEV)?;
    let os_uuid = match node.property_count_elem::<u8>(OS_UUID_PROP) {
        Ok(16) => {
            let v = node
                .property_read_array_vec::<u8>(OS_UUID_PROP, 16)?
                .required_by(dev)?;
            let mut u = [0u8; 16];
            u.copy_from_slice(&v);
            Some(u)
        }
        Ok(n) => {
            dev_err!(
                dev,
                "[sep2] xART: apple,os-uuid is {} bytes, not 16: not attaching\n",
                n
            );
            return Err(EINVAL);
        }
        Err(_) => None,
    };
    let pda = u8::from(node.property_read::<u32>(PDA_PROP).optional().unwrap_or(1) != 0);
    vinfo!(
        dev,
        "[sep2] xART: {}, protected-data-access {}\n",
        if os_uuid.is_some() {
            "an OS UUID (not logged)"
        } else {
            "no OS UUID (op 0x13 gets status 2)"
        },
        pda
    );
    Ok((os_uuid, pda))
}

/// The key store's inputs: the SHA bindings checked, set_env's cpx-encryption-mode. A failed check and the driver does
/// not attach: nothing is sent.
fn sks_inputs(dev: &device::Device<device::Core<'_>>) -> Result<u32> {
    if !sks::self_test() {
        dev_err!(dev, "[sep2] keystore: lib/crypto's SHA-256 or SHA-1 fails FIPS 180's \"abc\" vector: not attaching\n");
        return Err(EINVAL);
    }
    let node = dev.fwnode().ok_or(ENODEV)?;
    let mode = match node.property_read::<u32>(CPX_PROP).optional() {
        Some(m) => {
            vinfo!(
                dev,
                "[sep2] keystore: cpx-encryption-mode {} (the node's, from the ADT's /defaults)\n",
                m
            );
            m
        }
        None => {
            vinfo!(
                dev,
                "[sep2] keystore: no apple,cpx-encryption-mode: the 27.0.1 ADT's {}\n",
                CPX_DEFAULT
            );
            CPX_DEFAULT
        }
    };
    Ok(mode)
}

/// What a session's sequence gave (SepData::run_session): the wrapped bag the SEP made when the identity came without
/// one, and the bag's UUID as the SEP has it (None if copy_keybag_uuid was not answered).
struct SessionRun {
    made: Option<KVec<u8>>,
    uuid: Option<[u8; 16]>,
}

/// An identity (UNLOCK's): the key bag's UUID, its secret, and the uid whose session handle (-uid) it is designated
/// for (evaluate_session_keybag_handle: a uid of 10 or more).
struct Identity {
    uuid: [u8; 16],
    secret: [u8; 32],
    uid: u32,
    /// The wrapped bag userspace kept, if any.
    bag: Option<KVec<u8>>,
}

impl Drop for Identity {
    fn drop(&mut self) {
        self.secret.fill(0);
    }
}

/// A user's session in the SEP, unlocked this boot (UNLOCK).
struct Session {
    uid: u32,
    /// The secret the SEP's session holds: the identity's, or a CHANGE_SECRET's new one.
    secret: [u8; 32],
    /// The wrapped bag: the identity's, the one the SEP made for it, or CHANGE_SECRET's rewrapped one (cred_open's).
    bag: KVec<u8>,
    /// The boot clock (ns) at the user's last password (REARM) or a match naming them, 0 before either this boot: the
    /// unlock token's age for bio::token_gone.
    auth_ns: u64,
}

impl Drop for Session {
    fn drop(&mut self) {
        self.secret.fill(0);
    }
}

/// The most users' sessions a boot (macOS's kernel keeps 20 users' contexts, IOBiometricService's CachedUserContext).
pub(crate) const SESSIONS_MAX: usize = 8;

// devcoredump.h, which the bindings do not include (CONFIG_DEV_COREDUMP=y).
mod coredump_ffi {
    extern "C" {
        pub(super) fn dev_coredumpv(
            dev: *mut core::ffi::c_void,
            data: *mut core::ffi::c_void,
            datalen: usize,
            gfp: kernel::bindings::gfp_t,
        );
    }
}

/// Why a CHANGE_SECRET failed (SepData::change_secret).
pub(crate) enum SecretError {
    /// No session was unlocked this boot.
    NoSession,
    /// The old secret is not the session's: nothing was sent.
    Wrong,
    /// The SEP refused the change: the old secret stays.
    Refused,
    /// The SEP took the new secret, but its rewrapped bag did not come back.
    Partial,
}

/// fido_work's requests, decided under SepData's `fido_req` with the channel in flight (`fido_busy`).
#[derive(Default)]
struct FidoReq {
    /// The request fido_work runs next.
    run: Option<(u32, KVec<u8>)>,
    /// The request in flight lost its client: hidraw's last reader closed while it ran, and it was cancelled.
    orphan: bool,
    /// The next client's request, while the orphan winds down: run once it ends, in place of a busy answer.
    parked: Option<(u32, KVec<u8>)>,
}

#[pin_data]
struct SepData {
    dev: ARef<device::Device>,
    shmem_iova: u64,
    ool_iova: [(u64, u64); 6],
    /// set_env's cpx-encryption-mode.
    cpx_mode: u32,
    /// The users' sessions unlocked this boot, in their order (UNLOCK, bio.rs).
    #[pin]
    sessions: Mutex<KVec<Session>>,
    /// The authenticator's user, 0 before it is known: the uid whose identity's bag is the kept bag its keys are on
    /// (`fido_uuid`), else the first session's. Only their finger passes its user verification.
    fido_uid: core::sync::atomic::AtomicU32,
    /// The kept bag's UUID, read at the bring-up when the authenticator starts on it.
    #[pin]
    fido_uuid: Mutex<Option<[u8; 16]>>,
    /// The sensor's factory calibration.
    calibration: KVVec<u8>,

    #[pin]
    mbox: Mutex<Option<Mailbox<SepData>>>,
    #[pin]
    bufs: Mutex<Bufs>,
    #[pin]
    state: Mutex<State>,
    #[pin]
    wq: CondVar,

    /// The xART service's OS UUID and protected-data-access.
    os_uuid: Option<[u8; 16]>,
    pda: u8,
    /// The xART store in memory, as read from the disk at probe and written with it since. Its lock makes one xART
    /// reply at a time, in the order the requests came, and is taken before `state` and `bufs`.
    #[pin]
    xart: Mutex<xart::Store>,
    /// The `.gl` on the disk, its partition open read and write, where the SEP's writes go (write_through).
    disk: disk::Live,

    rx: inbox::Inbox,
    rx_dropped_logged: Atomic<u32>,
    tx_count: Atomic<u32>,
    xarm_held: Atomic<u32>,
    /// The xART writes and deletes carried to the disk.
    xarm_written: Atomic<u32>,
    xarm_served: Atomic<u32>,
    shm_given: Atomic<bool>,
    closing: Atomic<bool>,

    /// Operations may run (bio.rs): set once the bring-up is done.
    bio_ready: Atomic<bool>,
    /// The bring-up stopped short of the service; no operation runs this boot.
    bio_stopped: Atomic<bool>,
    /// One operation at a time, and what it left open (an enrolment or a match, a save).
    #[pin]
    bio_op: Mutex<bio::OpState>,
    /// One key store request at a time (sks_call), whoever sends it: the bring-up, bio.rs, the authenticator.
    #[pin]
    sks_serial: Mutex<()>,
    /// The SEP's panic report went to a devcoredump this boot (check_panic).
    panic_dumped: Atomic<bool>,
    /// `apple_sep.fido`: the authenticator's CTAP2 state (fido.rs), held by the request in flight; its CTAPHID state,
    /// held by the host's writer for one packet; its HID device (fido.c), sent to under `fido_tx`; and the handle its
    /// keys use: the kept bag's from the bring-up, else the user's session's from the identity's unlock.
    #[pin]
    fido: Mutex<Option<fido::Auth>>,
    #[pin]
    fido_hid: Mutex<Option<fido::Hid>>,
    #[pin]
    fido_tx: Mutex<()>,
    fido_dev: core::sync::atomic::AtomicPtr<core::ffi::c_void>,
    /// rng.c's hwrng, from the bring-up's end to remove().
    rng_dev: core::sync::atomic::AtomicPtr<core::ffi::c_void>,
    fido_handle: core::sync::atomic::AtomicI32,
    /// The requests fido_work runs (FidoReq), the channel of the one in flight (0: none; written under `fido_req`)
    /// and whether the host cancelled it.
    #[pin]
    fido_req: Mutex<FidoReq>,
    fido_busy: core::sync::atomic::AtomicU32,
    fido_cancel: core::sync::atomic::AtomicBool,
    /// A cancel asked for the operation in flight (bio.rs), checked by the capture's wait.
    bio_cancel: Atomic<bool>,
    /// A match the driver ran itself (bio::verify) left the SEP a newer lockout record than userspace keeps: SAVE_NEXT
    /// opens its save. Read and written under `bio_op`.
    lockout_dirty: Atomic<bool>,
    /// The fingers the SEP did not name since it last named one or the session was unlocked again: what the driver
    /// knows of the SEP's own count to its lockout (bio::uv_retries).
    uv_misses: Atomic<u32>,
    /// The SEP's request 3 came: its background operation's result waits for 0x21 (bio::bgops_check).
    pub(crate) bgops_ready: Atomic<bool>,
    /// A template changed in the SEP (a match's update, the background operation's): the user's catacombs are saved
    /// at the operation's end, as the kext's dirty flag has biometrickitd save them. Read and written under `bio_op`.
    pub(crate) catacomb_dirty: Atomic<bool>,
    /// The last capture window ended with no finger and the sensor still armed: the next capture goes on from it.
    capture_armed: Atomic<bool>,
    /// `/dev/apple-sep-bio`, from probe until remove().
    #[pin]
    service: Mutex<Option<Pin<KBox<bio::Service>>>>,
    /// The SEP's power over a system sleep (sleep.rs: PWR_AWAKE and on), read by `post` under the mailbox's lock; and
    /// whether it let its DART go for one.
    sep_power: core::sync::atomic::AtomicU32,
    dart_released: Atomic<bool>,

    #[pin]
    rx_work: Work<SepData, 0>,
    #[pin]
    bringup_work: Work<SepData, 1>,
    #[pin]
    fido_work: Work<SepData, 2>,
}

impl_has_work! {
    impl HasWork<Self, 0> for SepData { self.rx_work }
    impl HasWork<Self, 1> for SepData { self.bringup_work }
    impl HasWork<Self, 2> for SepData { self.fido_work }
}

// SAFETY: every field is synchronised (the mutexes, the atomics, the inbox's atomic slots) or
// immutable after construction; the DMA buffers are written only in probe, before the SEP knows them.
unsafe impl Send for SepData {}
// SAFETY: see above.
unsafe impl Sync for SepData {}

impl SepData {
    fn new(pdev: &platform::Device<device::Core<'_>>) -> Result<Arc<SepData>> {
        let dev: &device::Device<device::Core<'_>> = pdev.as_ref();

        let (mut store, ext, calibration) = xart_inputs(dev)?;
        let (os_uuid, pda) = node_inputs(dev)?;
        let cpx_mode = sks_inputs(dev)?;
        // the last input: from here the partition is open for the SEP's writes, until the SepData goes
        let disk = xart_live(dev, &mut store, ext)?;

        let built = shmem::build(pdev)?;
        let shmem_iova = built.buf.dma_address();
        if !iova_ok(shmem_iova, shmem::SHMEM_SIZE) {
            dev_err!(dev, "[sep2] refusing to attach: the shared memory's address {:#x} is outside the SEP DART's window\n", shmem_iova);
            return Err(EINVAL);
        }
        vinfo!(
            dev,
            "[sep2] shared memory at {:#x}, {:#x} bytes: CINP, GALF, OPLA ({:#x} bytes), IPIS ({:#x}), TOCS, as macOS's\n",
            shmem_iova,
            shmem::SHMEM_SIZE,
            built.opla_len,
            built.ipis_len
        );

        let mut ool: [Option<OolPair>; 6] = [None, None, None, None, None, None];
        let mut ool_iova = [(0u64, 0u64); 6];
        for app in BUF_APPS {
            let i = app_index(app).ok_or(EINVAL)?;
            let size = app.ool_size();
            let inbound = dma::Coherent::<u8>::zeroed_slice(dev, size, GFP_KERNEL)?;
            let outbound = dma::Coherent::<u8>::zeroed_slice(dev, size, GFP_KERNEL)?;
            let (a, b) = (inbound.dma_address(), outbound.dma_address());
            if !iova_ok(a, size) || !iova_ok(b, size) {
                dev_err!(dev, "[sep2] refusing to attach: {}'s buffers at {:#x}, {:#x} are outside the SEP DART's window\n", app.name(), a, b);
                return Err(EINVAL);
            }
            vinfo!(
                dev,
                "[sep2] {} buffers: in {:#x}, out {:#x}, {:#x} bytes each\n",
                app.name(),
                a,
                b,
                size
            );
            ool_iova[i] = (a, b);
            ool[i] = Some(OolPair { inbound, outbound });
        }

        Arc::pin_init(
            try_pin_init!(SepData {
                dev: ARef::<device::Device>::from(pdev.as_ref()),
                shmem_iova,
                ool_iova,
                cpx_mode,
                disk,
                calibration,
                os_uuid,
                pda,
                xart <- new_mutex!(store),
                mbox <- new_mutex!(None),
                bufs <- new_mutex!(Bufs { shmem: Some(built.buf), ool }),
                state <- new_mutex!(State {
                    ctl: ctl::Slot::new(),
                    rx_total: 0,
                    apps: [DiscApp::EMPTY; MAX_APPS],
                    n_apps: 0,
                    app_wait: None,
                    app_reply: None,
                    serving: false,
                    stopped: None,
                    held: [None; HELD_MAX],
                    n_held: 0,
                    held_lost: 0,
                    sks_wait: None,
                    sks_reply: None,
                    sks: SksCounts {
                        sent: 0,
                        replies: 0,
                        stray: 0,
                        sep_msgs: 0,
                        digest_good: 0,
                        digest_bad: 0,
                        outcome: None,
                        version: 0,
                        identity: None,
                        next_seq: 0,
                    },
                    sbio: SbioCounts::default(),
                    locks: [(0, 0); LOCKS_MAX],
                    n_locks: 0,
                }),
                wq <- new_condvar!("SepData::wq"),
                rx: inbox::Inbox::new(),
                rx_dropped_logged: Atomic::new(0),
                tx_count: Atomic::new(0),
                xarm_held: Atomic::new(0),
                xarm_written: Atomic::new(0),
                xarm_served: Atomic::new(0),
                shm_given: Atomic::new(false),
                closing: Atomic::new(false),
                bio_ready: Atomic::new(false),
                bio_stopped: Atomic::new(false),
                bio_op <- new_mutex!(bio::OpState::default()),
                sks_serial <- new_mutex!(()),
                sessions <- new_mutex!(KVec::new()),
                fido_uid: core::sync::atomic::AtomicU32::new(0),
                fido_uuid <- new_mutex!(None),
                panic_dumped: Atomic::new(false),
                fido <- new_mutex!(None),
                fido_hid <- new_mutex!(None),
                fido_tx <- new_mutex!(()),
                fido_dev: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
                rng_dev: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
                fido_handle: core::sync::atomic::AtomicI32::new(0),
                fido_req <- new_mutex!(FidoReq::default()),
                fido_busy: core::sync::atomic::AtomicU32::new(0),
                fido_cancel: core::sync::atomic::AtomicBool::new(false),
                bio_cancel: Atomic::new(false),
                lockout_dirty: Atomic::new(false),
                uv_misses: Atomic::new(0),
                bgops_ready: Atomic::new(false),
                catacomb_dirty: Atomic::new(false),
                capture_armed: Atomic::new(false),
                service <- new_mutex!(None),
                sep_power: core::sync::atomic::AtomicU32::new(sleep::PWR_AWAKE),
                dart_released: Atomic::new(false),
                rx_work <- new_work!("SepData::rx_work"),
                bringup_work <- new_work!("SepData::bringup_work"),
                fido_work <- new_work!("SepData::fido_work"),
            }),
            GFP_KERNEL,
        )
    }

    /// The way to the mailbox: refuses anything outside proto::allowed's list, and what the SEP's sleep does not let
    /// through (sleep::may_send).
    fn send(&self, msg: Message, what: &str) -> Result {
        if !proto::allowed(&msg) {
            dev_err!(
                self.dev,
                "[sep2] tx REFUSED, not in the allowlist ({}): msg0 {:#018x} msg1 {:#x}\n",
                what,
                msg.msg0,
                msg.msg1
            );
            return Err(EPERM);
        }
        self.post(msg, what, false)
    }

    /// A system sleep's own messages (sleep.rs), which go out whatever the SEP's power.
    fn send_power(&self, msg: Message, what: &str) -> Result {
        if !proto::power_allowed(&msg) {
            return Err(EPERM);
        }
        self.post(msg, what, true)
    }

    /// One message to the mailbox. The SEP's power is read under the mailbox's lock, which sep_sleep takes to close the
    /// gate, so nothing but `power`'s goes out once it closed.
    fn post(&self, msg: Message, what: &str, power: bool) -> Result {
        if self.closing.load(Relaxed) {
            return Err(ENODEV);
        }
        let f = proto::Word::of(&msg);
        let mbox = self.mbox.lock();
        if !power && !sleep::may_send(self.sep_power.load(CR), f.ep) {
            drop(mbox);
            vinfo!(
                self.dev,
                "[sep2] tx refused while the SEP sleeps ({}): ep {:#04x} op {:#04x}\n",
                what,
                f.ep,
                f.op
            );
            return Err(EBUSY);
        }
        let n = self.tx_count.load(Relaxed) + 1;
        self.tx_count.store(n, Relaxed);
        vinfo!(
            self.dev,
            "[sep2] tx #{} ep {:#04x} tag {:#04x} op {:#04x} param {:#04x} data {:#010x} (msg0 {:#018x}): {}\n",
            n,
            f.ep,
            f.tag,
            f.op,
            f.param,
            f.data,
            msg.msg0,
            what
        );
        // The buffers a message points at are written before it: the mailbox leaves the barrier to its callers
        // (rtkit.c has its own).
        barrier::dma_mb(barrier::Write);
        let r = mbox.as_ref().ok_or(ENODEV)?.send(msg, false);
        drop(mbox);
        if let Err(e) = r {
            dev_err!(self.dev, "[sep2] tx #{} failed: {:?}\n", n, e);
        }
        r
    }

    fn register(&self) -> Result {
        let msg = proto::shm_register(self.shmem_iova, shmem::SHMEM_SIZE).ok_or(EINVAL)?;
        if REGISTERED.xchg(true, Relaxed) {
            dev_err!(self.dev, "[sep2] the registration was already sent this boot: not again (it is one-shot per reset)\n");
            return Err(EBUSY);
        }
        // Set before the send: the SEP may have the address even if the send reports an error, so the buffers
        // are never freed from here on (remove()).
        self.shm_given.store(true, Relaxed);
        self.send(msg, "shared-memory registration (warm attach)")
    }

    fn rx_total(&self) -> u64 {
        self.state.lock().rx_total
    }

    // --- receive ---

    fn drain(&self) {
        while let Some(msg) = self.rx.get() {
            self.on_message(msg);
        }
        let dropped = self.rx.lost();
        if dropped != self.rx_dropped_logged.load(Relaxed) {
            self.rx_dropped_logged.store(dropped, Relaxed);
            dev_err!(
                self.dev,
                "[sep2] receive ring full: {} messages dropped so far\n",
                dropped
            );
        }
    }

    fn on_message(&self, msg: Message) {
        let f = proto::Word::of(&msg);
        let mut to_serve = None;
        let mut st = self.state.lock();
        st.rx_total += 1;
        let n = st.rx_total;
        let log = n <= RX_LOG_MAX || n % 256 == 0;

        let dev = &self.dev;
        // The annotation is formatted by its own fmt! (a literal first: its arguments go through the kernel's
        // Display), then printed as one argument of the line.
        macro_rules! rx {
            ($($arg:tt)*) => {
                if log {
                    vinfo!(
                        dev,
                        "[sep2] rx #{} ep {:#04x} tag {:#04x} op {:#04x} param {:#04x} data {:#010x} msg1 {:#x}: {}\n",
                        n, f.ep, f.tag, f.op, f.param, f.data, msg.msg1, fmt!($($arg)*)
                    );
                }
            };
        }

        match f.ep {
            proto::EP_DISCOVER => match f.op {
                proto::DISCOVER_NAME => {
                    if let Some(a) = st.app(f.param) {
                        a.name = Some(f.data);
                    }
                    rx!(
                        "discovery: app '{}' at endpoint {:#04x}",
                        FourCc(f.data),
                        f.param
                    );
                }
                proto::DISCOVER_SIZES => {
                    if let Some(a) = st.app(f.param) {
                        a.sizes = Some(f.data);
                    }
                    rx!(
                        "discovery: endpoint {:#04x}'s sizes {:#010x}",
                        f.param,
                        f.data
                    );
                }
                _ => rx!("discovery: unknown op"),
            },
            proto::EP_CONTROL if f.tag != 0 => {
                if st.ctl.offer(f) {
                    rx!("control: the answer to the request in flight");
                } else {
                    rx!("control: a tagged message answering nothing in flight (dropped)");
                }
            }
            proto::EP_CONTROL => match f.op {
                proto::OP_OS_ACTIVE | proto::OP_OS_ACTIVE_2 => {
                    rx!("control: the OS is active (after the boot or a sleep)");
                    // Here, before the SEP's next message: its first xART request after a sleep may follow at once, and
                    // an answer refused would end that service.
                    let _ = self.sep_power.compare_exchange(
                        sleep::PWR_RESUMING,
                        sleep::PWR_AWAKE,
                        CR,
                        CR,
                    );
                }
                0x10 => rx!("control: op 0x10, wrapping active (not answered)"),
                0x11 => {
                    rx!("control: op 0x11; macOS answers it with op 0x12 (nap ok): NOT answered")
                }
                0x29 => rx!("control: op 0x29, SEP info"),
                _ => rx!("control: unsolicited op (not answered)"),
            },
            proto::EP_XARM => {
                let r = xarm::Req::of(&msg);
                let serve = st.serving && st.stopped.is_none();
                if !serve {
                    st.hold(msg);
                    self.xarm_held
                        .store(self.xarm_held.load(Relaxed) + 1, Relaxed);
                }
                let how = if serve {
                    "answered next"
                } else {
                    "held, not answered"
                };
                if xarm::is_naming(r.op()) {
                    rx!(
                        "xarm: op {:#04x}, {} '{}': {}",
                        r.op(),
                        xarm::op_name(r.op()),
                        FourCc(r.name()),
                        how
                    );
                } else {
                    rx!("xarm: request tag {:#04x} op {:#04x} ({}), length {:#x}, args {:02x} {:02x} {:02x}: {}",
                        r.tag(), r.op(), xarm::op_name(r.op()), r.len(), r.tail()[0], r.tail()[1], r.tail()[2], how);
                }
                if serve {
                    to_serve = Some(msg);
                }
            }
            proto::EP_SKS => {
                let w = sks::decode_word(msg.msg0);
                let cmd = w.cmd & !sks::REPLY_BIT;
                if w.cmd & sks::REPLY_BIT != 0 {
                    if st.sks_wait == Some((cmd, w.seq)) && st.sks_reply.is_none() {
                        st.sks_reply = Some(msg);
                        st.sks.replies += 1;
                        rx!("keystore: the reply to {} (seq {}): status {}, flags {:#06x}, length {:#x}",
                            sks::cmd_name(cmd), w.seq, w.status, w.flags, w.len);
                    } else {
                        st.sks.stray += 1;
                        rx!("keystore: a reply to command {:#04x} seq {} for no request in flight (dropped): status {}, flags {:#06x}, length {:#x}",
                            cmd, w.seq, w.status, w.flags, w.len);
                    }
                } else {
                    // The SEP's own messages (sep_action 0xfffffe0009ce65c4); macOS answers none of them.
                    st.sks.sep_msgs += 1;
                    match w.cmd {
                        3 => rx!("keystore: the SEP's keys-available notice, value {} (not answered)", w.seq),
                        7 => rx!("keystore: the SEP's SE-recovery notice, value {} (not answered)", w.seq),
                        state => rx!("keystore: the SEP's device-state change: handle {}, state {}, value {}, flags {:#04x} (not answered)",
                            (msg.msg0 >> 32) as u32 as i32, state, w.seq, w.status as u8),
                    }
                }
            }
            proto::EP_SBIO if f.tag < proto::GT_FIRST => {
                // AppleMesaSEPDriver::handleSEPMessage's requests (byte 1; bytes 2-3 a length or state, 4-7 the info)
                st.sbio.sep_msgs += 1;
                let word = u16::from(f.op) | (u16::from(f.param) << 8);
                if f.tag == proto::SEP_REQ_BGOPS_READY {
                    self.bgops_ready.store(true, Relaxed);
                }
                if f.tag == proto::SEP_REQ_LOCK_STATE {
                    let n = st.n_locks;
                    match st.locks[..n].iter().position(|l| l.0 == f.data) {
                        Some(i) => st.locks[i].1 = word,
                        None if n < LOCKS_MAX => {
                            st.locks[n] = (f.data, word);
                            st.n_locks += 1;
                        }
                        None => {}
                    }
                }
                rx!("sbio: the SEP's own message, request {}, length or state {:#x}, info {:#x} (not answered)",
                    f.tag, word, f.data);
            }
            proto::EP_HDCP | proto::EP_STAC | proto::EP_SBIO | proto::EP_SCRD
                if st.app_wait == Some(f.ep) && st.app_reply.is_none() =>
            {
                st.app_reply = Some(msg);
                rx!("the reply the bring-up waits for");
            }
            proto::EP_SBIO => {
                st.sbio.sep_msgs += 1;
                rx!("sbio: a packet for no transaction in flight (not answered)");
            }
            proto::EP_SCRD => {
                st.sbio.sep_msgs += 1;
                rx!("scrd: a message for no request in flight (not answered)");
            }
            proto::EP_BOOT => rx!("the boot ROM endpoint (not answered)"),
            proto::EP_SHMEM => rx!("the shared-memory endpoint"),
            proto::EP_HDCP => rx!("hdcp's endpoint (not answered)"),
            proto::EP_STAC => rx!("stac's endpoint (not answered)"),
            _ => rx!("an app's endpoint (not answered)"),
        }
        drop(st);
        self.wq.notify_all();
        if let Some(m) = to_serve {
            self.serve_xarm(m);
        }
    }

    // --- hdcp, stac, the xART service ---

    /// Sends `msg` to an app's endpoint and waits for that endpoint's next message.
    fn app_request(&self, msg: Message, what: &str) -> Option<Message> {
        self.app_request_ms(msg, what, APP_TIMEOUT_MS)
    }

    /// As app_request, waiting up to `ms`.
    fn app_request_ms(&self, msg: Message, what: &str, ms: u32) -> Option<Message> {
        let ep = msg.msg0 as u8;
        {
            let mut st = self.state.lock();
            st.app_wait = Some(ep);
            st.app_reply = None;
        }
        if self.send(msg, what).is_err() {
            self.state.lock().app_wait = None;
            return None;
        }
        let mut remaining = time::msecs_to_jiffies(ms);
        let mut st = self.state.lock();
        let reply = loop {
            if let Some(m) = st.app_reply.take() {
                break Some(m);
            }
            if remaining == 0 || self.closing.load(Relaxed) {
                break None;
            }
            remaining = match self.wq.wait_interruptible_timeout(&mut st, remaining) {
                CondVarTimeoutResult::Woken { jiffies } => jiffies,
                CondVarTimeoutResult::Signal { jiffies } => jiffies,
                CondVarTimeoutResult::Timeout => 0,
            };
        };
        st.app_wait = None;
        drop(st);
        if reply.is_none() {
            dev_err!(self.dev, "[sep2] {}: no reply on endpoint {:#04x} within {} ms; stopped, nothing more is sent\n", what, ep, ms);
            self.check_panic(what);
        }
        reply
    }

    /// hdcp's interface count, then each interface's launch (sep-1.log 1613-1745), before stac's enable.
    fn run_hdcp(&self) -> bool {
        let Some(r) = self.app_request(
            proto::encode_hdcp(proto::HDCP_OP_COUNT, 0),
            "hdcp: the interface count",
        ) else {
            return false;
        };
        let f = proto::Word::of(&r);
        if f.tag != 0
            || f.op != 0
            || f.param != 0
            || f.data == 0
            || f.data > proto::HDCP_MAX_INTERFACES
        {
            dev_err!(self.dev, "[sep2] hdcp: the count's reply {:#018x} is not 14.8.3's form (result 0, a count of 1-{}); stopped\n", r.msg0, proto::HDCP_MAX_INTERFACES);
            return false;
        }
        vinfo!(
            self.dev,
            "[sep2] hdcp: {} interfaces (14.8.3: 14)\n",
            f.data
        );
        for i in 0..f.data {
            let Some(r) = self.app_request(
                proto::encode_hdcp(proto::HDCP_OP_LAUNCH, i as u8),
                "hdcp: launch an interface",
            ) else {
                return false;
            };
            let g = proto::Word::of(&r);
            if g.tag != 0 || g.op != 8 || g.param != 0 || g.data != 0 {
                dev_err!(self.dev, "[sep2] hdcp: interface {}'s reply {:#018x} is not 14.8.3's (result 0, size 8); stopped\n", i, r.msg0);
                return false;
            }
        }
        vinfo!(
            self.dev,
            "[sep2] hdcp: all {} interfaces launched, each result 0, size 8\n",
            f.data
        );
        true
    }

    /// stac's power-on transaction (sep-1.log 1790): its packet in stac's in buffer, then the word, which the SEP
    /// echoes.
    fn run_stac_power(&self) -> bool {
        {
            let b = self.bufs.lock();
            let Some(p) = &b.ool[2] else {
                return false;
            };
            // SAFETY: the SEP reads stac's in buffer only for a message that names it, sent after this write.
            let buf = unsafe { p.inbound.as_mut() };
            if proto::gt_packet(proto::GT_POWER, 0, &1u32.to_le_bytes(), buf).is_none() {
                return false;
            }
        }
        let msg = proto::encode_gt(proto::GT_POWER);
        let Some(r) = self.app_request(msg, "stac: the power-on transaction") else {
            return false;
        };
        if r.msg0 != msg.msg0 || r.msg1 != 0 {
            dev_err!(
                self.dev,
                "[sep2] stac: the reply {:#018x} is not the echo 14.8.3 got; stopped\n",
                r.msg0
            );
            return false;
        }
        barrier::dma_mb(barrier::Read);
        let b = self.bufs.lock();
        if let Some(p) = &b.ool[2] {
            // SAFETY: a read of coherent memory the SEP wrote before its reply, for the log only.
            let o = unsafe { &p.outbound.as_ref()[..proto::GT_HEADER + 4] };
            let w =
                |i: usize| u32::from_le_bytes([o[4 * i], o[4 * i + 1], o[4 * i + 2], o[4 * i + 3]]);
            vinfo!(
                self.dev,
                "[sep2] stac: powered on; the out buffer's packet header {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x}, then {:#x}\n",
                w(0), w(1), w(2), w(3), w(4), w(5), w(6), w(7)
            );
        }
        true
    }

    /// Writes `d` at `off` in xarm's in buffer, which the SEP reads for the reply that follows.
    fn xarm_in_write(
        &self,
        off: usize,
        d: &[u8],
        zero: usize,
    ) -> core::result::Result<(), &'static str> {
        let b = self.bufs.lock();
        let p = b.ool[1].as_ref().ok_or("no xarm buffers")?;
        // SAFETY: the SEP waits for the reply to its request before it reads xarm's in buffer, and one reply is
        // made at a time (the xart lock).
        let buf = unsafe { p.inbound.as_mut() };
        let end = off.checked_add(d.len()).ok_or("too long")?;
        if end > buf.len() || zero > off {
            return Err("larger than xarm's in buffer");
        }
        buf[..zero].fill(0);
        buf[off..end].copy_from_slice(d);
        Ok(())
    }

    /// A root read (op 0): byte 0 and the zero UUID, then the record, as _handle_sep_driven_msg lays them out. The
    /// store holds both root records from the probe on (xart_inputs), and a write replaces one, so there is always one
    /// to answer with; without it, or with a bad one, the service stops. macOS answers a missing one status 0 with
    /// nothing, on which the SEP makes its records anew: never here.
    fn root_read(
        &self,
        store: &xart::Store,
        msg: &Message,
        r: &xarm::Req,
    ) -> core::result::Result<Message, &'static str> {
        let sep = r.owner() & 1 != 0;
        let ty = if sep {
            xart::TYPE_ROOT_SEP
        } else {
            xart::TYPE_ROOT_USER
        };
        let rec = match store.find(&xart::root_key(ty), xart::ROOT_MAX) {
            xart::Lookup::Found(rec) => rec,
            xart::Lookup::Absent => return Err("a root read the store holds no record for"),
            xart::Lookup::Bad { why, .. } => return Err(why),
        };
        let len = u16::try_from(xart::ROOT_PREFIX + rec.data.len()).map_err(|_| "too long")?;
        self.xarm_in_write(xart::ROOT_PREFIX, rec.data, xart::ROOT_PREFIX)?;
        vinfo!(
            self.dev,
            "[sep2] xART: the {} root record, slot {}, {:#x} bytes, CRC-16 {:#06x} (macOS logs 'Fetched {}-xART with CRC')\n",
            if sep { "SEP" } else { "user" },
            rec.slot,
            rec.data.len(),
            xart::crc16(rec.data),
            if sep { "SEP" } else { "USER" }
        );
        Ok(xarm::Req::of(msg).answer(xarm::STATUS_OK, len, None))
    }

    /// The first `len` bytes of xarm's out buffer, which the SEP wrote before its request, handed to `f`.
    fn with_xarm_out<R>(
        &self,
        len: usize,
        f: impl FnOnce(&[u8]) -> R,
    ) -> core::result::Result<R, &'static str> {
        barrier::dma_mb(barrier::Read);
        let b = self.bufs.lock();
        let p = b.ool[1].as_ref().ok_or("no xarm buffers")?;
        // SAFETY: the SEP wrote the request's bytes before it and waits for the reply; one reply is made at a time.
        let o = unsafe { p.outbound.as_ref() };
        Ok(f(o.get(..len).ok_or("longer than xarm's out buffer")?))
    }

    /// The 16 bytes at 0 of xarm's out buffer: a session request's UUID.
    fn xarm_out_uuid(&self) -> core::result::Result<[u8; 16], &'static str> {
        self.with_xarm_out(16, |o| {
            let mut u = [0u8; 16];
            u.copy_from_slice(o);
            u
        })
    }

    /// A session read (op 5, a locker): the key's UUID from xarm's out buffer, the record at 0 of its in
    /// buffer, its length in the reply; no record is status 0 with nothing (_handle_sep_driven_msg's case 5).
    /// The UUID is not logged.
    fn session_read(
        &self,
        store: &xart::Store,
        msg: &Message,
        r: &xarm::Req,
    ) -> core::result::Result<Message, &'static str> {
        let sep = r.owner() & 1 != 0;
        let ty = if sep {
            xart::TYPE_SESSION_SEP
        } else {
            xart::TYPE_SESSION_USER
        };
        let uuid = self.xarm_out_uuid()?;
        let who = if sep { "SEP" } else { "USER" };
        match store.find(&xart::session_key(ty, &uuid), xart::SESSION_MAX) {
            xart::Lookup::Found(rec) => {
                let len = u16::try_from(rec.data.len()).map_err(|_| "too long")?;
                self.xarm_in_write(0, rec.data, 0)?;
                vinfo!(
                    self.dev,
                    "[sep2] xART: a {} locker, slot {}, {:#x} bytes, CRC-16 {:#06x} (macOS logs 'Fetched {}-xART Locker with CRC')\n",
                    who,
                    rec.slot,
                    rec.data.len(),
                    xart::crc16_from(xart::crc16(&uuid), rec.data),
                    who
                );
                Ok(xarm::Req::of(msg).answer(xarm::STATUS_OK, len, None))
            }
            xart::Lookup::Absent => {
                vinfo!(
                    self.dev,
                    "[sep2] xART: no {} locker for the key: status 0, nothing\n",
                    who
                );
                Ok(xarm::Req::of(msg).answer(xarm::STATUS_OK, 0, None))
            }
            xart::Lookup::Bad { why, .. } => Err(why),
        }
    }

    // --- the SEP's writes ---

    /// A write's byte 5: bit 0 the owner, the SEP's records or the user's. macOS reads only that bit
    /// (_handle_sep_driven_msg, AppleSEPManager_273 0xfffffe0009de0a5c: the key type `(byte5 & 1) + 1` or `+ 3`), so
    /// another bit is logged and the write served as macOS serves it: a stopped service leaves the SEP waiting at
    /// its next lock state change. The traces have no other bit set.
    fn write_owner(&self, r: &xarm::Req) -> bool {
        if r.owner() & !1 != 0 {
            dev_warn!(
                self.dev,
                "[sep2] xart: op {} with byte 5 {:#04x}: only its owner bit read, as macOS does\n",
                r.op(),
                r.owner()
            );
        }
        r.owner() & 1 != 0
    }

    /// A root write (op 1) or a locker write (op 6) served as macOS 27.2 serves it (_handle_sep_driven_msg's
    /// cases 1 and 6, then gl_rec_write): the length checked as macOS checks it (a root record under 0x7ff0 bytes, a
    /// locker's UUID and 0-0x7ff0 bytes), the CRC-16 of the bytes against the request's (macOS panics on a mismatch:
    /// here the service stops), then write_through(), and status 0, or gl_rec_write's refusal's status with nothing
    /// written. The bytes and the UUID are never logged.
    fn write_served(
        &self,
        store: &mut xart::Store,
        msg: &Message,
        r: &xarm::Req,
    ) -> core::result::Result<Message, &'static str> {
        let sep = self.write_owner(r);
        let root = r.op() == xarm::OP_ROOT_WRITE;
        let len = usize::from(r.len());
        if (root && len > xart::ROOT_MAX) || (!root && (len < 16 || len - 16 > xart::SESSION_MAX)) {
            return Err("a write whose length macOS refuses");
        }
        let (crc_ok, uuid, data) = self
            .with_xarm_out(len, |o| {
                let mut u = [0u8; 16];
                let start = if root { 0 } else { 16 };
                if !root {
                    u.copy_from_slice(&o[..16]);
                }
                let mut d = KVec::new();
                d.extend_from_slice(&o[start..], GFP_KERNEL)
                    .map(|()| (xart::crc16(o) == r.crc16(), u, d))
            })?
            .map_err(|_| "no memory")?;
        if !crc_ok {
            return Err("a write whose CRC-16 fails (macOS panics)");
        }
        let key = match (root, sep) {
            (true, false) => xart::root_key(xart::TYPE_ROOT_USER),
            (true, true) => xart::root_key(xart::TYPE_ROOT_SEP),
            (false, false) => xart::session_key(xart::TYPE_SESSION_USER, &uuid),
            (false, true) => xart::session_key(xart::TYPE_SESSION_SEP, &uuid),
        };
        let what = if root { "a root record" } else { "a locker" };
        let who = if sep { "SEP" } else { "user" };
        match write_through(store, &self.disk, &key, &data)? {
            xart::Write::Done {
                slot,
                old,
                rev,
                crc32,
            } => {
                vinfo!(
                    self.dev,
                    "[sep2] xART: op {:#04x}, {} of the {}'s, {:#x} bytes, CRC-32 {:#010x}: slot {} (from {:?}), revision {:#x}, on the disk, synced and read back: status 0\n",
                    r.op(), what, who, data.len(), crc32, slot, old, rev
                );
                self.xarm_written
                    .store(self.xarm_written.load(Relaxed) + 1, Relaxed);
                Ok(xarm::Req::of(msg).answer(xarm::STATUS_OK, 0, None))
            }
            xart::Write::Refused { status, why } => {
                dev_warn!(self.dev, "[sep2] xART: op {:#04x}, {} of the {}'s, {:#x} bytes: refused as gl_rec_write refuses it ({}): status {}\n", r.op(), what, who, data.len(), why, status);
                Ok(xarm::Req::of(msg).answer(status, 0, None))
            }
        }
    }

    /// A session delete (op 7): the UUID at 0 of xarm's out buffer, the key type 4 or 3; no record is status 0 with
    /// nothing deleted, as macOS 14.8.3 answered at sep-1.log 2081 (_handle_sep_driven_msg's case 7, which checks
    /// no CRC-16 and takes 0x10-0x8000 bytes; the traces have 0x10).
    fn session_delete(
        &self,
        store: &mut xart::Store,
        msg: &Message,
        r: &xarm::Req,
    ) -> core::result::Result<Message, &'static str> {
        let sep = self.write_owner(r);
        if r.len() != 0x10 {
            return Err("a session delete whose length is not 0x10");
        }
        let ty = if sep {
            xart::TYPE_SESSION_SEP
        } else {
            xart::TYPE_SESSION_USER
        };
        let who = if sep { "SEP" } else { "USER" };
        let uuid = self.xarm_out_uuid()?;
        match store.slot_of(&xart::session_key(ty, &uuid)) {
            None => vinfo!(
                self.dev,
                "[sep2] xART: op 0x07, no {} locker for the key: nothing deleted, status 0 (macOS logs '{}_XART_LOCKER ... not found')\n",
                who,
                who
            ),
            Some(slot) => {
                delete_through(store, &self.disk, slot)?;
                vinfo!(self.dev, "[sep2] xART: op 0x07, the {} locker in slot {} deleted, on the disk, synced and read back: status 0\n", who, slot);
                self.xarm_written.store(self.xarm_written.load(Relaxed) + 1, Relaxed);
            }
        }
        Ok(xarm::Req::of(msg).answer(xarm::STATUS_OK, 0, None))
    }

    /// One request's reply, as macOS 14.8.3 makes it, or the reason the service stops.
    fn xarm_reply(
        &self,
        store: &mut xart::Store,
        msg: &Message,
    ) -> core::result::Result<Message, &'static str> {
        let r = xarm::Req::of(msg);
        match r.op() {
            xarm::OP_ROOT_WRITE | xarm::OP_SESSION_WRITE => self.write_served(store, msg, &r),
            xarm::OP_SESSION_DELETE => self.session_delete(store, msg, &r),
            xarm::OP_QUERY_PROTECTED if r.len() == 0 => {
                Ok(xarm::Req::of(msg).answer(xarm::STATUS_OK, 0, Some(self.pda)))
            }
            xarm::OP_GET_OS_UUID if r.len() == 0 => match &self.os_uuid {
                Some(u) => {
                    self.xarm_in_write(0, u, 0)?;
                    Ok(xarm::Req::of(msg).answer(xarm::STATUS_OK, 0, None))
                }
                None => Ok(xarm::Req::of(msg).answer(xarm::STATUS_NO_UUID, 0, None)),
            },
            xarm::OP_ROOT_READ if r.len() == 0 => self.root_read(store, msg, &r),
            xarm::OP_SESSION_READ if r.len() == 0x10 => self.session_read(store, msg, &r),
            xarm::OP_SESSION_READ => Err("a session read whose length is not 0x10"),
            _ => Err("a request the driver serves neither as a read nor as a write"),
        }
    }

    /// The ops macOS 27.3's xART service has and 14.8.3's lacks (rda AppleSEPManager_273,
    /// AppleSEPXART::_handle_sep_driven_msg 0xfffffe0009de0a5c), as 27.3 handles them. 0x1d (register_disable, a 4CC
    /// in bytes 3-6), 0x1e (log_disable_begin) and 0x1f (log_disable_acknowledge) go to its XARTDisableLog and are
    /// never answered; 0x21 (the SEP's secure storage analytics: a version byte and a u32 at 0 of xarm's out buffer,
    /// 5 bytes) is answered status 0, length 0. True if `msg` was one of them.
    fn serve_27(&self, msg: &Message) -> bool {
        let r = xarm::Req::of(msg);
        match r.op() {
            0x1d..=0x1f => {
                let b = msg.msg0.to_le_bytes();
                let cc = [b[3], b[4], b[5], b[6]];
                let shown = if cc.iter().all(|c| c.is_ascii_graphic()) {
                    core::str::from_utf8(&cc).unwrap_or("?")
                } else {
                    "?"
                };
                vinfo!(
                    self.dev,
                    "[sep2] xART: op {:#04x} ({}), '{}': logged, not answered, as macOS 27.2\n",
                    r.op(),
                    match r.op() {
                        0x1d => "register_disable",
                        0x1e => "log_disable_begin",
                        _ => "log_disable_acknowledge",
                    },
                    shown
                );
                self.xarm_served
                    .store(self.xarm_served.load(Relaxed) + 1, Relaxed);
                true
            }
            0x21 if r.len() != 0 => {
                let seen =
                    self.with_xarm_out(5, |o| (o[0], u32::from_le_bytes([o[1], o[2], o[3], o[4]])));
                match seen {
                    Ok((v, x)) => vinfo!(self.dev, "[sep2] xART: op 0x21, the secure storage analytics: {:#x} bytes, version {}, value {:#x}: status 0\n", r.len(), v, x),
                    Err(why) => vinfo!(self.dev, "[sep2] xART: op 0x21, the secure storage analytics ({}): status 0\n", why),
                }
                if self
                    .send(
                        xarm::Req::of(msg).answer(xarm::STATUS_OK, 0, None),
                        "analytics",
                    )
                    .is_ok()
                {
                    self.xarm_served
                        .store(self.xarm_served.load(Relaxed) + 1, Relaxed);
                } else {
                    self.xart_stop("a reply's send failed");
                }
                true
            }
            _ => false,
        }
    }

    /// The xART service ended for this boot, at its first failure: the request it could not carry out and every one
    /// after it are held, as an answer that is not true may cost the SEP its records. The key store, SBIO and the
    /// credential manager are asked nothing more then (`stopped`). Logged once, whatever `verbose` says.
    fn xart_stop(&self, why: &'static str) {
        {
            let mut st = self.state.lock();
            if st.stopped.is_some() {
                return;
            }
            st.stopped = Some(why);
        }
        dev_err!(self.dev, "[sep2] xART: {}: the SEP's records are no longer served: Touch ID and the SEP's keys are off until a reboot\n", why);
    }

    fn serve_one(&self, store: &mut xart::Store, msg: Message) {
        {
            let mut st = self.state.lock();
            if st.stopped.is_some() {
                st.hold(msg);
                drop(st);
                self.xarm_held
                    .store(self.xarm_held.load(Relaxed) + 1, Relaxed);
                return;
            }
        }
        if self.serve_27(&msg) {
            return;
        }
        match self.xarm_reply(store, &msg) {
            Ok(reply) => {
                let r = xarm::Req::of(&msg);
                if self.send(reply, xarm::op_name(r.op())).is_ok() {
                    self.xarm_served
                        .store(self.xarm_served.load(Relaxed) + 1, Relaxed);
                } else {
                    self.xart_stop("a reply's send failed");
                }
            }
            Err(why) => {
                self.xart_stop(why);
                self.state.lock().hold(msg);
                self.xarm_held
                    .store(self.xarm_held.load(Relaxed) + 1, Relaxed);
            }
        }
    }

    fn serve_xarm(&self, msg: Message) {
        let mut store = self.xart.lock();
        self.serve_one(&mut store, msg);
    }

    /// Opens the xART service: what was held is answered in order, then each request as it comes.
    fn open_xart(&self) {
        let mut store = self.xart.lock();
        let mut held = [None; HELD_MAX];
        let n = {
            let mut st = self.state.lock();
            st.serving = true;
            let n = st.n_held;
            held[..n].copy_from_slice(&st.held[..n]);
            st.n_held = 0;
            n
        };
        vinfo!(
            self.dev,
            "[sep2] xART: the service opens, {} requests held before\n",
            n
        );
        for m in held[..n].iter().flatten() {
            self.serve_one(&mut store, *m);
        }
    }

    // --- the key store ---

    /// Waits for the discovery to name endpoint 0x12 (its 4CC and its sizes); false if it does not within
    /// SKS_ANNOUNCE_MS, if the xART service stops first, or if the driver is going away.
    fn wait_sks_announced(&self) -> bool {
        let mut waited = 0;
        loop {
            {
                let st = self.state.lock();
                if let Some(why) = st.stopped {
                    dev_err!(self.dev, "[sep2] keystore: the xART service stopped at {} before the discovery named endpoint {:#04x}: not enabled\n", why, proto::EP_SKS);
                    return false;
                }
                if st
                    .find(proto::EP_SKS)
                    .is_some_and(|a| a.name.is_some() && a.sizes.is_some())
                {
                    break;
                }
            }
            if waited >= SKS_ANNOUNCE_MS {
                dev_err!(self.dev, "[sep2] keystore: the discovery did not name endpoint {:#04x} within {} ms of the xART service's opening: not enabled\n", proto::EP_SKS, SKS_ANNOUNCE_MS);
                return false;
            }
            if !self.nap(POLL_MS) {
                return false;
            }
            waited += POLL_MS;
        }
        vinfo!(self.dev, "[sep2] keystore: the discovery named endpoint {:#04x} {} ms after the xART service opened\n", proto::EP_SKS, waited);
        true
    }

    /// Parses a reply image as the coders do and logs it: the header, the digest's check (a mismatch is logged and
    /// counted only; macOS logs "ipc digest failed" and refuses the reply), the body's first bytes.
    fn log_reply<'a>(&self, name: &str, img: &'a [u8]) -> Option<sks::ReplyImage<'a>> {
        let r = match sks::parse_reply(img) {
            Ok(r) => r,
            Err(why) => {
                dev_err!(
                    self.dev,
                    "[sep2] keystore: {}'s reply image does not parse as the coders parse it: {}\n",
                    name,
                    why
                );
                return None;
            }
        };
        {
            let mut st = self.state.lock();
            match r.digest_ok {
                Some(true) => st.sks.digest_good += 1,
                Some(false) => st.sks.digest_bad += 1,
                None => {}
            }
        }
        // a copied bag's or UUID's bytes are not logged: the version word and the blob's length only
        let shown = r.body.len().min(
            if name.starts_with("copy_keybag")
                || name.starts_with("kc_")
                || name.starts_with("perform")
            {
                8
            } else {
                32
            },
        );
        vinfo!(
            self.dev,
            "[sep2] keystore: {}'s reply: header {:#x} bytes, v{}, flags {:#x}, time {} us, {}; body {:#x} bytes: {}{}\n",
            name,
            r.header_len,
            r.version,
            r.flags,
            r.usec,
            match r.digest_ok {
                Some(true) => "digest good",
                Some(false) => "digest MISMATCH (logged only)",
                None => "digest not checked (a header version __payload_hash refuses)",
            },
            r.body.len(),
            Hex(&r.body[..shown]),
            if r.body.len() > shown { " ..." } else { "" }
        );
        if let Some(n) = r.ext_len {
            vinfo!(self.dev, "[sep2] keystore: {}'s reply carries an extended header of {:#x} bytes (device state; not decoded)\n", name, n);
        }
        if r.flags & 1 != 0 {
            dev_warn!(self.dev, "[sep2] keystore: {}'s reply header says encrypted (flags bit 0), which macOS refuses\n", name);
        }
        Some(r)
    }

    /// One key store request (sep_deliver_msg_gated): its image at 0 of sks's in buffer, the word, then the wait
    /// for the reply that names its command and sequence number. The reply's word and image, or None (logged), which
    /// ends the start-up.
    fn sks_call(
        &self,
        src: &str,
        cmd: u8,
        seq: u8,
        version: u32,
        body: &sks::Body,
    ) -> Option<(sks::Word, KVec<u8>)> {
        let _one = self.sks_serial.lock();
        let name = sks::cmd_name(cmd);
        if let Some(why) = self.state.lock().stopped {
            dev_err!(
                self.dev,
                "[sep2] keystore: the xART service stopped at {}: {} is not sent\n",
                why,
                name
            );
            return None;
        }
        // SAFETY: reads of the kernel's clocks, callable from any context but NMI.
        let (boot_ns, real_s) = unsafe {
            (
                bindings::ktime_get_boottime(),
                bindings::ktime_get_real_seconds(),
            )
        };
        // get_usec_time: the continuous time (sleep included) in us; get_clock_time: calendar seconds (v2 only)
        let usec = u64::try_from(boot_ns / 1000).unwrap_or(0);
        let img = match sks::build_request(version, usec, u64::try_from(real_s).unwrap_or(0), body)
        {
            Ok(img) => img,
            Err(e) => {
                dev_err!(
                    self.dev,
                    "[sep2] keystore: {}'s image not built ({:?})\n",
                    name,
                    e
                );
                return None;
            }
        };
        let len = u16::try_from(img.len()).ok()?;
        {
            let b = self.bufs.lock();
            let Some(p) = &b.ool[3] else {
                dev_err!(self.dev, "[sep2] keystore: no sks buffers\n");
                return None;
            };
            // SAFETY: the SEP reads sks's in buffer only for a request that names it and writes its out buffer only
            // for a reply; none is in flight: one request at a time, the last one answered or the start-up ended.
            unsafe {
                let i = p.inbound.as_mut();
                i.fill(0);
                i[..img.len()].copy_from_slice(&img);
                p.outbound.as_mut().fill(0);
            }
        }
        vinfo!(
            self.dev,
            "[sep2] keystore: request ({}): {}, seq {}, header v{}, image {:#x} bytes, digest {}\n",
            src,
            name,
            seq,
            version,
            img.len(),
            Hex(&img[4..4 + sks::DIGEST_LEN])
        );
        {
            let mut st = self.state.lock();
            st.sks_wait = Some((cmd, seq));
            st.sks_reply = None;
        }
        let msg = Message {
            msg0: sks::request_word(cmd, seq, len),
            msg1: 0,
        };
        if self.send(msg, name).is_err() {
            self.state.lock().sks_wait = None;
            dev_err!(self.dev, "[sep2] keystore: {}'s send failed\n", name);
            return None;
        }

        let mut remaining = time::msecs_to_jiffies(sks::TIMEOUT_MS);
        let mut st = self.state.lock();
        st.sks.sent += 1;
        let reply = loop {
            if let Some(m) = st.sks_reply.take() {
                break Some(m);
            }
            if remaining == 0 || self.closing.load(Relaxed) {
                break None;
            }
            remaining = match self.wq.wait_interruptible_timeout(&mut st, remaining) {
                CondVarTimeoutResult::Woken { jiffies } => jiffies,
                CondVarTimeoutResult::Signal { jiffies } => jiffies,
                CondVarTimeoutResult::Timeout => 0,
            };
        };
        st.sks_wait = None;
        drop(st);
        let Some(r) = reply else {
            dev_err!(
                self.dev,
                "[sep2] keystore: no reply to {} (seq {}) within {} ms (macOS: 'sks timeout strike'); the start-up ends, nothing more goes to endpoint {:#04x}\n",
                name,
                seq,
                sks::TIMEOUT_MS,
                proto::EP_SKS
            );
            self.check_panic(name);
            return None;
        };
        let w = sks::decode_word(r.msg0);
        let rlen = usize::from(w.len);
        if rlen > sks::BUF_LEN {
            dev_err!(self.dev, "[sep2] keystore: {}'s reply image is {:#x} bytes, more than the buffer (macOS refuses it)\n", name, rlen);
            return None;
        }
        barrier::dma_mb(barrier::Read);
        let mut out = KVec::new();
        {
            let b = self.bufs.lock();
            let p = b.ool[3].as_ref()?;
            // SAFETY: the SEP wrote the reply image before the reply's word and writes nothing more before the next
            // request.
            let o = unsafe { p.outbound.as_ref() };
            if out.extend_from_slice(&o[..rlen], GFP_KERNEL).is_err() {
                dev_err!(
                    self.dev,
                    "[sep2] keystore: no memory for {}'s reply image\n",
                    name
                );
                return None;
            }
        }
        if rlen > 0 {
            vinfo!(
                self.dev,
                "[sep2] keystore: {}'s reply image, {:#x} bytes (not logged)\n",
                name,
                rlen
            );
        }
        Some((w, out))
    }

    /// Records how the start-up ended; false, for the caller to return.
    fn sks_end(&self, why: &'static str) -> bool {
        self.state.lock().sks.outcome = Some(why);
        false
    }

    /// The key store's start-up as init_sep_endpoint and effaceable_init send it (sep-1.log 2184-2225), without
    /// 0x22, which only seeds macOS's PRNG: true if each answer is 14.8.3's.
    fn sks_startup(&self) -> bool {
        // get_capabilities: struct version 0, u64 1, an empty blob, header v1 (init_sep_endpoint's xmmword's version)
        let Ok(body) = sks::body_start().and_then(|b| b.blob(&[])) else {
            return self.sks_end("no memory");
        };
        let Some((w, img)) = self.sks_call(
            "1/3, sep-1.log:2184",
            sks::CMD_GET_CAPABILITIES,
            1,
            1,
            &body,
        ) else {
            return self.sks_end("get_capabilities had no usable reply");
        };
        let parsed = if w.len > 0 {
            self.log_reply("get_capabilities", &img)
        } else {
            None
        };
        let caps = parsed.and_then(|r| sks::parse_capabilities(r.body));
        let Some((theirs, blob)) = caps.filter(|_| w.status == 0 && w.len == 0x5c) else {
            dev_err!(
                self.dev,
                "[sep2] keystore: get_capabilities' answer is not 14.8.3's (status 0, 0x5c bytes: version 0, the SEP's header version, an empty blob): status {}, {:#x} bytes; the start-up ends\n",
                w.status,
                w.len
            );
            return self.sks_end("get_capabilities' answer is not 14.8.3's");
        };
        let negotiated = u32::try_from(theirs.min(u64::from(sks::OUR_VERSION))).unwrap_or(0);
        vinfo!(
            self.dev,
            "[sep2] keystore: negotiated to ipc header theirs:v{}, ours:v{} -> negotiated:v{} (14.8.3: theirs v2); call flags {:#x}, blob {} bytes\n",
            theirs,
            sks::OUR_VERSION,
            negotiated,
            w.flags,
            blob
        );
        if negotiated == 0 {
            dev_err!(self.dev, "[sep2] keystore: header version 0, which __payload_hash refuses; the start-up ends\n");
            return self.sks_end("the SEP's header version is 0");
        }
        self.state.lock().sks.version = negotiated;

        // set_env(false): struct version 0, u64 1, the 0x40c-byte environment
        let Ok(body) = sks::body_start().and_then(|b| b.blob(&sks::set_env_blob(self.cpx_mode)))
        else {
            return self.sks_end("no memory");
        };
        let Some((w, img)) = self.sks_call(
            "2/3, sep-1.log:2193",
            sks::CMD_SET_ENV,
            2,
            negotiated,
            &body,
        ) else {
            return self.sks_end("set_env had no usable reply");
        };
        let parsed = if w.len > 0 {
            self.log_reply("set_env", &img)
        } else {
            None
        };
        let ok = parsed.is_some_and(|r| sks::parse_version_only(r.body));
        if !ok || w.status != 0 || w.len != 0x58 {
            dev_err!(
                self.dev,
                "[sep2] keystore: set_env's answer is not 14.8.3's (status 0, 0x58 bytes: version 0 alone): status {}, {:#x} bytes; the start-up ends\n",
                w.status,
                w.len
            );
            return self.sks_end("set_env's answer is not 14.8.3's");
        }
        vinfo!(
            self.dev,
            "[sep2] keystore: set_env took cpx-encryption-mode {}: status 0, as on 14.8.3\n",
            self.cpx_mode
        );

        // null_d_key: struct version 0, u64 1 (effaceable_init, with /defaults/no-effaceable-storage)
        let Ok(body) = sks::body_start() else {
            return self.sks_end("no memory");
        };
        let Some((w, img)) = self.sks_call(
            "3/3, sep-1.log:2221",
            sks::CMD_NULL_D_KEY,
            3,
            negotiated,
            &body,
        ) else {
            return self.sks_end("null_d_key had no usable reply");
        };
        if w.len > 0 {
            self.log_reply("null_d_key", &img);
        }
        if w.status != -1 {
            dev_err!(
                self.dev,
                "[sep2] keystore: null_d_key answered status {} ({:#x} bytes), not 14.8.3's -1: a surprise; the start-up ends\n",
                w.status,
                w.len
            );
            return self.sks_end("null_d_key's answer is not 14.8.3's -1");
        }
        vinfo!(self.dev, "[sep2] keystore: null_d_key answered -1 ({:#x} bytes), as 14.8.3's, which logs it and goes on\n", w.len);
        self.state.lock().sks.outcome = Some("done as on macOS 14.8.3 (0, 0, -1)");
        true
    }

    /// sks's enable once the discovery names it, then the key store's start-up.
    fn run_sks(&self) -> bool {
        if !self.wait_sks_announced() {
            return self.sks_end("sks was never named, so never enabled");
        }
        if !self.check_apps(&[App::Sks]) {
            return self.sks_end("sks is not as on 14.8.3, so not enabled");
        }
        if !self.run_steps("sks", &proto::STEPS_SKS) {
            return self.sks_end("sks's enable stopped");
        }
        self.sks_startup()
    }

    /// UNLOCK (bio.rs): `id`'s session unlocked (run_session) and kept, at most SESSIONS_MAX a boot; the
    /// authenticator's user named and the authenticator started on their session when no kept bag started it. Ok with
    /// the new wrapped bag when the identity came without one (the SEP made it), else None; Err with why.
    pub(crate) fn unlock(
        &self,
        id: Identity,
    ) -> core::result::Result<Option<KVec<u8>>, &'static str> {
        let first = {
            let s = self.sessions.lock();
            if s.iter().any(|s| s.uid == id.uid) {
                return Err("this user's session was unlocked this boot already");
            }
            if s.len() >= SESSIONS_MAX {
                return Err("SESSIONS_MAX sessions are unlocked this boot");
            }
            s.is_empty()
        };
        let run = self
            .run_session(&id, first)
            .ok_or("the session's sequence stopped")?;
        self.session_add(&id, run.made.as_deref())?;
        if self.fido_uid.load(CR) == 0 && self.fido_uuid.lock().is_none_or(|u| run.uuid == Some(u))
        {
            self.fido_uid.store(id.uid, CR);
            self.fido_start(-(id.uid as i32));
        }
        Ok(run.made)
    }

    /// `id`'s session kept, with its wrapped bag: `made`, the one the SEP made, else the identity's.
    fn session_add(
        &self,
        id: &Identity,
        made: Option<&[u8]>,
    ) -> core::result::Result<(), &'static str> {
        let mut bag = KVec::new();
        bag.extend_from_slice(made.or(id.bag.as_deref()).unwrap_or(&[]), GFP_KERNEL)
            .map_err(|_| "no memory for the session")?;
        let s = Session {
            uid: id.uid,
            secret: id.secret,
            bag,
            auth_ns: 0,
        };
        self.sessions
            .lock()
            .push(s, GFP_KERNEL)
            .map_err(|_| "no memory for the session")
    }

    /// Whether `uid`'s session was unlocked this boot.
    pub(crate) fn has_session(&self, uid: u32) -> bool {
        self.sessions.lock().iter().any(|s| s.uid == uid)
    }

    /// The uids whose sessions were unlocked this boot, in their order, and how many.
    pub(crate) fn session_uids(&self) -> ([u32; SESSIONS_MAX], usize) {
        let s = self.sessions.lock();
        let mut u = [0u32; SESSIONS_MAX];
        for (d, x) in u.iter_mut().zip(s.iter()) {
            *d = x.uid;
        }
        (u, s.len().min(SESSIONS_MAX))
    }

    /// The authenticator's user (fido_uid) while their session is unlocked: FIDO2's user verification and its bound
    /// keys are theirs only.
    pub(crate) fn auth_uid(&self) -> Option<u32> {
        let uid = self.fido_uid.load(CR);
        (uid != 0 && self.has_session(uid)).then_some(uid)
    }

    /// The secret `uid`'s session holds, a copy for the caller to clear.
    fn session_secret(&self, uid: u32) -> Option<[u8; 32]> {
        self.sessions
            .lock()
            .iter()
            .find(|s| s.uid == uid)
            .map(|s| s.secret)
    }

    /// `uid`'s session's wrapped bag, a copy.
    fn session_bag(&self, uid: u32) -> Option<KVec<u8>> {
        let s = self.sessions.lock();
        let x = s.iter().find(|s| s.uid == uid)?;
        let mut v = KVec::new();
        v.extend_from_slice(&x.bag, GFP_KERNEL).ok()?;
        (!v.is_empty()).then_some(v)
    }

    /// `uid`'s session after a CHANGE_SECRET: the SEP's new secret, then its rewrapped bag.
    fn session_update(&self, uid: u32, secret: Option<&[u8; 32]>, bag: Option<&[u8]>) {
        let bag = match bag {
            Some(b) => {
                let mut v = KVec::new();
                v.extend_from_slice(b, GFP_KERNEL).ok().map(|()| v)
            }
            None => None,
        };
        let mut s = self.sessions.lock();
        let Some(x) = s.iter_mut().find(|s| s.uid == uid) else {
            return;
        };
        if let Some(n) = secret {
            x.secret = *n;
        }
        if let Some(b) = bag {
            x.bag = b;
        }
    }

    /// A new ACM context for the session's user, externalized, for a match that puts its credential into it
    /// (bio::verify with `bound`): the enrolment's credential (cred_open) without its secret and policy.
    pub(crate) fn uv_context(
        &self,
    ) -> core::result::Result<[u8; proto::ACM_HANDLE_LEN], &'static str> {
        let uid = self.auth_uid().ok_or("no authenticator's user this boot")?;
        let Some((status, out)) = self.scrd_command(
            "uv: ContextCreateWithTracking",
            proto::SCRD_CMD_CONTEXT_CREATE_TRACKED,
            &uid.to_le_bytes(),
            false,
        ) else {
            return Err("the context create was not answered");
        };
        if status != 0 || out.len() < proto::ACM_HANDLE_LEN {
            return Err("the context create was not answered status 0 with a handle");
        }
        let mut acm = [0u8; proto::ACM_HANDLE_LEN];
        acm.copy_from_slice(&out[..proto::ACM_HANDLE_LEN]);
        match self.scrd_command(
            "uv: ExternalizeContext",
            proto::SCRD_CMD_EXTERNALIZE,
            &acm,
            false,
        ) {
            Some((0, _)) => Ok(acm),
            _ => {
                self.uv_end(&acm);
                Err("the externalize was not answered status 0")
            }
        }
    }

    /// uv_context's context deleted.
    pub(crate) fn uv_end(&self, acm: &[u8; proto::ACM_HANDLE_LEN]) {
        if !matches!(
            self.scrd_command(
                "uv: ContextDelete",
                proto::SCRD_CMD_CONTEXT_DELETE,
                acm,
                false
            ),
            Some((0, _))
        ) {
            dev_info!(
                self.dev,
                "[sep2] bio: the user verification's ACM context was not deleted\n"
            );
        }
    }

    /// REARM (bio.rs): the session's unlock sent again with the identity's secret, step 7.8's device_state_transition,
    /// as macOS's lock screen sends it once the user's password is typed. It clears the SEP's lockout of the user's
    /// matches: the user's lock state (the SEP's request 1) goes from 0x44 to 0x228 (PasscodeValidated), then 0x208
    /// (a lockout forced by SBIO 0x3d, 2026-11-10). The lockout record is saved by the save bio.rs opens after it.
    pub(crate) fn rearm(&self, uid: u32) -> core::result::Result<(), &'static str> {
        let session = -(uid as i32);
        let before = self.lock_state(uid);
        let mut secret = self
            .session_secret(uid)
            .ok_or("no session for this user this boot")?;
        let sent = self.identity_call(
            "rearm: unlock",
            sks::CMD_DEVICE_STATE_TRANSITION,
            self.sks_seq(),
            sks::device_state_unlock(session, &secret),
        );
        secret.fill(0);
        let Some((_, img)) = sent else {
            return Err("device_state_transition was not answered status 0");
        };
        let parsed =
            sks::parse_device_state(self.reply_body(sks::CMD_DEVICE_STATE_TRANSITION, &img));
        vinfo!(self.dev, "[sep2] bio: uid {}'s session unlocked again: mask and time {:x?}; the user's lock state {:x?} before\n", uid, parsed, before);
        if self.auth_uid() == Some(uid) {
            self.uv_misses.store(0, Relaxed);
        }
        self.bio_authenticated(uid);
        Ok(())
    }

    /// Where a request went unanswered: the SEP's panic channel read. CINP's byte 0 is its boot stage, a panic above
    /// 0x1f with the panic's text after it (macOS's isPanicked 0xfffffe0009dd70a4, getBootStage 0xfffffe0009dd70e8;
    /// no message announces one). A panic's text goes to a devcoredump (`/sys/class/devcoredump`), once a boot, with
    /// where it was found. macOS panics the whole machine then; here the SEP is gone until a reboot.
    fn check_panic(&self, at: &str) {
        let mut v = VVec::<u8>::new();
        {
            let b = self.bufs.lock();
            let Some(s) = &b.shmem else {
                return;
            };
            // SAFETY: as in nonzero().
            let cinp =
                unsafe { &s.as_ref()[shmem::CINP_OFFSET..shmem::CINP_OFFSET + shmem::CINP_LEN] };
            let stage = cinp[0];
            if stage <= 0x1f {
                dev_info!(
                    self.dev,
                    "[sep2] {}: the SEP's panic channel holds boot stage {}, no panic\n",
                    at,
                    stage
                );
                return;
            }
            dev_err!(
                self.dev,
                "[sep2] {}: the SEP panicked (its panic channel's byte 0 {:#04x})\n",
                at,
                stage
            );
            if self.panic_dumped.xchg(true, Relaxed) {
                return;
            }
            let x = b"0123456789abcdef";
            let head: [&[u8]; 5] = [
                b"apple_sep: the SEP's panic report (CINP), byte 0 0x",
                &[x[usize::from(stage >> 4)], x[usize::from(stage & 15)]],
                b", found at ",
                at.as_bytes(),
                b"\n\n",
            ];
            for part in head {
                if v.extend_from_slice(part, GFP_KERNEL).is_err() {
                    return;
                }
            }
            let text = &cinp[1..];
            let n = text.iter().position(|&c| c == 0).unwrap_or(text.len());
            for &c in &text[..n] {
                let c = if c.is_ascii_graphic() || c == b' ' || c == b'\n' || c == b'\t' {
                    c
                } else {
                    b'.'
                };
                if v.push(c, GFP_KERNEL).is_err() {
                    return;
                }
            }
            if v.push(b'\n', GFP_KERNEL).is_err() {
                return;
            }
        }
        let (p, len, _) = v.into_raw_parts();
        // SAFETY: the device is bound; dev_coredumpv takes the vmalloc'd buffer and vfrees it.
        unsafe {
            coredump_ffi::dev_coredumpv(
                self.dev.as_raw().cast(),
                p.cast(),
                len,
                bindings::GFP_KERNEL,
            )
        };
        dev_err!(
            self.dev,
            "[sep2] the SEP's panic report, {} bytes, is in /sys/class/devcoredump\n",
            len
        );
    }

    /// SLEEP_TEST: the shutdown's SLEEP run now, so that its answer shows in the log; the SEP is gone until a reboot.
    pub(crate) fn sleep_test(&self) -> Result {
        if !lab_tests() {
            return Err(EPERM);
        }
        self.shutdown_sleep();
        Ok(())
    }

    /// At power-off, restart and kexec (SepDriver's shutdown): SLEEP type 4, as macOS's `systemWillShutdown`
    /// (rda AppleSEPManager_273 0xfffffe0009de0018) sends it for both once the SEP has booted, the key store's endpoint
    /// disabled before it, and waits up to 15 s for its answer, status 0 or 1 (macOS panics on any other; here it is
    /// logged). The driver's users stop first: the operation in flight cancelled, sealing and the hwrng unregistered,
    /// no app's or key store's answer awaited; then only SLEEP and the xART service's replies go out, and after its
    /// answer nothing (work/scratch/agents/sep-users-lock-irq.md sec. 4). The SEP shuts down before the internal disk,
    /// which it waited for at probe, so an xART write meanwhile still reaches it.
    fn shutdown_sleep(&self) {
        if !self.bio_ready.load(Relaxed) || self.closing.load(Relaxed) || !self.sep_up() {
            dev_info!(
                self.dev,
                "[sep2] shutdown: Touch ID's service is not up: no SLEEP\n"
            );
            return;
        }
        let start = time::Instant::<time::Monotonic>::now();
        let ms = |t: &time::Instant<time::Monotonic>| {
            u32::try_from(t.elapsed().as_millis()).unwrap_or(u32::MAX)
        };
        self.bio_cancel.store(true, Relaxed);
        self.fido_cancel.store(true, CR);
        mesa::irq_kick();
        self.wq.notify_all();
        // SAFETY: no argument; after it no caller reaches seal_call.
        unsafe { seal_ffi::apple_sep_seal_unregister() };
        let r = self.rng_dev.swap(core::ptr::null_mut(), CR);
        if !r.is_null() {
            // SAFETY: `r` is the hwrng apple_sep_rng_create made, destroyed once; its reads end with it.
            unsafe { rng_ffi::apple_sep_rng_destroy(r) };
        }
        // the operation in flight ends (it sees bio_cancel), then the key store's request
        let ops = self.bio_op.lock();
        let keys = self.sks_serial.lock();
        let req = proto::sleep_request(proto::SLEEP_SHUTDOWN);
        let mut armed = false;
        {
            let mut st = self.state.lock();
            while ms(&start) < SHUTDOWN_QUIET_MS {
                if st.app_wait.is_none() && st.sks_wait.is_none() && st.ctl.arm(req) {
                    proto::SHUTDOWN_ARMED.store(true, core::sync::atomic::Ordering::Relaxed);
                    armed = true;
                    break;
                }
                let left =
                    time::msecs_to_jiffies(SHUTDOWN_QUIET_MS.saturating_sub(ms(&start)).max(1));
                let _ = self.wq.wait_interruptible_timeout(&mut st, left);
            }
        }
        if !armed {
            dev_err!(
                self.dev,
                "[sep2] shutdown: a request to the SEP still in flight after {} ms: no SLEEP\n",
                ms(&start)
            );
            self.closing.store(true, Relaxed);
            return;
        }
        let quiet = ms(&start);
        let sent = time::Instant::<time::Monotonic>::now();
        let reply = if self.send(req.msg(), "SLEEP").is_ok() {
            let mut st = self.state.lock();
            loop {
                if let Some(w) = st.ctl.take() {
                    break Some(w);
                }
                if ms(&sent) >= SLEEP_REPLY_MS {
                    break None;
                }
                let left = time::msecs_to_jiffies((SLEEP_REPLY_MS - ms(&sent)).max(1));
                let _ = self.wq.wait_interruptible_timeout(&mut st, left);
            }
        } else {
            None
        };
        self.state.lock().ctl.disarm();
        self.closing.store(true, Relaxed);
        mesa::irq_kick();
        self.wq.notify_all();
        drop(keys);
        drop(ops);
        match reply {
            Some(w) if w.param == proto::SLEEP_DONE || w.param == proto::SLEEP_BAD_ARG => dev_info!(
                self.dev,
                "[sep2] shutdown: SLEEP type {} answered status {} after {} ms (the clients quiet in {} ms)\n",
                proto::SLEEP_SHUTDOWN,
                w.param,
                ms(&sent),
                quiet
            ),
            Some(w) => dev_err!(self.dev, "[sep2] shutdown: SLEEP type {} answered status {} (macOS panics on it)\n", proto::SLEEP_SHUTDOWN, w.param),
            None => {
                dev_err!(self.dev, "[sep2] shutdown: no answer to SLEEP type {} in {} ms\n", proto::SLEEP_SHUTDOWN, SLEEP_REPLY_MS);
                self.check_panic("SLEEP at shutdown");
            }
        }
    }

    /// CINP's byte 0: the SEP's boot stage, or above 0x1f a panic (check_panic); None before the shared memory.
    fn cinp_stage(&self) -> Option<u8> {
        let b = self.bufs.lock();
        let s = b.shmem.as_ref()?;
        // SAFETY: as in nonzero().
        Some(unsafe { s.as_ref()[shmem::CINP_OFFSET] })
    }

    /// The SEP asked to panic so that its report reaches a devcoredump, as macOS's `_requestPanicGated`
    /// (rda AppleSEPManager_273 0xfffffe0009ddb7d4): unless it has panicked already, control op 0x27 twice, raw, then
    /// CINP's byte 0 polled every 10 ms for 500 ms, then check_panic. The SEP is gone until a reboot after it: only
    /// root, through `/dev/apple-sep-bio`'s PANIC_TEST, and only with the `lab_tests` parameter set at boot.
    pub(crate) fn request_panic(&self, why: &str) -> Result {
        if !lab_tests() {
            return Err(EPERM);
        }
        match self.cinp_stage() {
            None => return Err(ENODEV),
            Some(st) if st > 0x1f => {
                self.check_panic(why);
                return Ok(());
            }
            Some(_) => {}
        }
        dev_warn!(self.dev, "[sep2] {}: asking the SEP to panic (control op 0x27); Touch ID and its keys are gone until a reboot\n", why);
        proto::PANIC_ARMED.store(true, core::sync::atomic::Ordering::Relaxed);
        let req = proto::Word::new(proto::EP_CONTROL, 0, proto::OP_SEPOS_PANIC, 0, 0);
        for _ in 0..2 {
            self.send(req.msg(), "SEPOS_PANIC")?;
        }
        for _ in 0..50 {
            if self.cinp_stage().is_some_and(|st| st > 0x1f) {
                break;
            }
            time::delay::fsleep(time::Delta::from_millis(10));
        }
        self.check_panic(why);
        Ok(())
    }

    /// [tr] PANIC_TEST with `lab_tests` 2, `arg` its argument. The low byte, if any: a new media key of that class asked
    /// of the key store as APFS asks for one (fs_new_media_key_wrapped_to_class, rda AppleSEPKeyStore_273
    /// 0xfffffe0009dc07bc: struct version 1, u64 1, the handle -1, the class 14: KC_APFS_273 `_wrapping_key_set`
    /// 0xfffffe000b992530), its answer's status and length logged, never its bytes. 0x100: the class D key made anew
    /// before it, as macOS's selector 0x12 does (com.apple.keystore.obliterate-d-key: effaceable_init(true)
    /// 0xfffffe0009d95eec): set_env with 6 for 4, then null_d_key.
    pub(crate) fn dkey_test(&self, arg: usize) -> Result {
        let (make, class) = (arg & 0x100 != 0, (arg & 0xff) as u32);
        let v = self.state.lock().sks.version;
        if v == 0 || !self.sep_up() {
            return Err(ENODEV);
        }
        let ask = |cmd: u8, body: &sks::Body| -> Result {
            let Some((w, _)) = self.sks_call("tr", cmd, self.sks_seq(), v, body) else {
                dev_err!(self.dev, "[tr] key store command {:#04x}: no answer\n", cmd);
                return Err(EIO);
            };
            dev_info!(self.dev, "[tr] key store command {:#04x}: status {}, {:#x} bytes\n", cmd, w.status, w.len);
            Ok(())
        };
        if make {
            let mut e = sks::set_env_blob(self.cpx_mode);
            e[8] = 6;
            ask(sks::CMD_SET_ENV, &sks::body_start()?.blob(&e)?)?;
            ask(sks::CMD_NULL_D_KEY, &sks::body_start()?)?;
        }
        if class == 0 {
            return Ok(());
        }
        ask(sks::CMD_NEW_MEDIA_KEY, &sks::Body::new().word(1)?.lword(1)?.word(u32::MAX)?.word(class)?)
    }

    /// CHANGE_SECRET (bio.rs): the session's secret replaced, as macOS's AKSIdentityChangePasscode reaches
    /// identity_change_secret (rda AppleSEPKeyStore_273 0xfffffe0009dc6680): change_secret v3 on the session's
    /// designated bag, then copy_keybag of the session for the rewrapped bag, which replaces the kept one. `old` is
    /// checked against the secret this session holds before anything is sent, so the SEP never counts a wrong one
    /// (its bag locks after `mua` of them, perhaps for good). Then the new secret is the session's: REARM and the
    /// enrolment's check send it. Not run on a SEP yet: whether copy_keybag takes the session's handle (-uid) is not
    /// known, and with no bag back the SEP holds the new secret while the kept bag holds the old one (Partial).
    pub(crate) fn change_secret(
        &self,
        uid: u32,
        old: &[u8; 32],
        new: &[u8; 32],
    ) -> core::result::Result<KVec<u8>, SecretError> {
        let session = -(uid as i32);
        let mut cur = self.session_secret(uid).ok_or(SecretError::NoSession)?;
        // in constant time: the comparison's time tells nothing of the secret
        let differs = cur
            .iter()
            .zip(old.iter())
            .fold(0u8, |a, (x, y)| a | (x ^ y));
        cur.fill(0);
        if differs != 0 {
            dev_info!(
                self.dev,
                "[sep2] passcode: uid {}'s old secret is not the session's: nothing sent\n",
                uid
            );
            return Err(SecretError::Wrong);
        }
        let before = self.state_probe(
            "passcode: the session's state before",
            session,
            self.sks_seq(),
        );
        let Some((_, img)) = self.identity_call(
            "passcode: change_secret",
            sks::CMD_CHANGE_SECRET,
            self.sks_seq(),
            sks::change_secret(session, old, new),
        ) else {
            return Err(SecretError::Refused);
        };
        let reply = sks::parse_change_secret(self.reply_body(sks::CMD_CHANGE_SECRET, &img));
        // from here the SEP's session holds the new secret, whatever follows
        self.session_update(uid, Some(new), None);
        let after = self.state_probe(
            "passcode: the session's state after",
            session,
            self.sks_seq(),
        );
        vinfo!(self.dev, "[sep2] passcode: uid {}'s secret changed: generation and fv_data {:?}; lock state {:?} before, {:?} after\n", uid, reply, before, after);
        let Some((_, img)) = self.identity_call(
            "passcode: copy_keybag",
            sks::CMD_COPY_KEYBAG,
            self.sks_seq(),
            sks::copy_keybag(session),
        ) else {
            dev_err!(self.dev, "[sep2] passcode: uid {}'s rewrapped bag not copied out: the kept bag still holds the old secret\n", uid);
            return Err(SecretError::Partial);
        };
        let Some(w) =
            sks::parse_blob(self.reply_body(sks::CMD_COPY_KEYBAG, &img)).filter(|w| !w.is_empty())
        else {
            dev_err!(self.dev, "[sep2] passcode: copy_keybag's reply is not {{0, a bag}}: the kept bag still holds the old secret\n");
            return Err(SecretError::Partial);
        };
        let mut bag = KVec::new();
        bag.extend_from_slice(w, GFP_KERNEL)
            .map_err(|_| SecretError::Partial)?;
        vinfo!(
            self.dev,
            "[sep2] passcode: the rewrapped bag, {:#x} bytes, sha256 {}\n",
            bag.len(),
            Hex(&sks::sha256(&bag)[..8])
        );
        self.session_update(uid, None, Some(&bag));
        Ok(bag)
    }

    /// `uid` authenticated (a password, a match naming them): their unlock token's age starts again.
    pub(crate) fn bio_authenticated(&self, uid: u32) {
        let now = self.boot_ns().max(1);
        if let Some(s) = self.sessions.lock().iter_mut().find(|s| s.uid == uid) {
            s.auth_ns = now;
        }
    }

    /// The boot clock in ns: it goes on through a suspend.
    pub(crate) fn boot_ns(&self) -> u64 {
        // SAFETY: no argument.
        u64::try_from(unsafe { bindings::ktime_get_boottime() }).unwrap_or(0)
    }

    /// The time since `uid`'s last authentication (their session's auth_ns), None before one this boot.
    pub(crate) fn bio_auth_age_ns(&self, uid: u32) -> Option<u64> {
        let t = self
            .sessions
            .lock()
            .iter()
            .find(|s| s.uid == uid)
            .map_or(0, |s| s.auth_ns);
        (t != 0).then(|| self.boot_ns().saturating_sub(t))
    }

    /// Sends 0x26 or 0x72 for `uid` (no reply; the next request 1 shows the lock state).
    pub(crate) fn sbio_drop(&self, op: u8, uid: u32) {
        let name = if op == proto::SBIO_DROP_UNLOCK_TOKEN {
            "DropUnlockToken"
        } else {
            "DropBiometricTokens"
        };
        if let Err(e) = self.send(proto::encode_sbio_drop(op, uid), name) {
            dev_err!(
                self.dev,
                "[sep2] bio: {} for uid {} not sent: {:?}\n",
                name,
                uid,
                e
            );
        }
    }

    /// Records how the identity's sequence ended; false, for the caller to return.
    fn identity_end(&self, why: &'static str) -> bool {
        dev_err!(
            self.dev,
            "[sep2] identity: {}; the sequence ends, nothing more goes to endpoint {:#04x}\n",
            why,
            proto::EP_SKS
        );
        self.state.lock().sks.identity = Some(why);
        false
    }

    /// One identity request: its reply's word and parsed image, or None (logged), and a status other than 0 is
    /// logged as the SEP's refusal.
    fn identity_call(
        &self,
        step: &str,
        cmd: u8,
        seq: u8,
        body: Result<sks::Body>,
    ) -> Option<(sks::Word, KVec<u8>)> {
        let version = self.state.lock().sks.version;
        let Ok(body) = body else {
            dev_err!(
                self.dev,
                "[sep2] identity: no memory for {}'s body\n",
                sks::cmd_name(cmd)
            );
            return None;
        };
        let (w, img) = self.sks_call(step, cmd, seq, version, &body)?;
        if w.status != 0 {
            dev_err!(
                self.dev,
                "[sep2] identity: {} answered status {} ({:#x} bytes)\n",
                sks::cmd_name(cmd),
                w.status,
                w.len
            );
            if w.len > 0 {
                self.log_reply(sks::cmd_name(cmd), &img);
            }
            return None;
        }
        Some((w, img))
    }

    /// The body of a reply image as the coders parse it, or an empty slice.
    fn reply_body<'a>(&self, cmd: u8, img: &'a [u8]) -> &'a [u8] {
        self.log_reply(sks::cmd_name(cmd), img)
            .map(|r| r.body)
            .unwrap_or(&[])
    }

    /// A read of a handle's state (get_device_state), logged whole up to 0x100 bytes: its lock state (`sls`), if
    /// any. Never ends the sequence.
    fn state_probe(&self, step: &str, handle: i32, seq: u8) -> Option<u8> {
        let version = self.state.lock().sks.version;
        let body = sks::get_device_state(handle).ok()?;
        let (w, img) = self.sks_call(step, sks::CMD_GET_DEVICE_STATE, seq, version, &body)?;
        if w.status != 0 {
            // a probe's answer, not a failure: a session not designated yet answers -3
            vinfo!(
                self.dev,
                "[sep2] identity: {}: get_device_state answered status {}\n",
                step,
                w.status
            );
            return None;
        }
        let Some(b) = sks::parse_blob(self.reply_body(sks::CMD_GET_DEVICE_STATE, &img)) else {
            dev_err!(
                self.dev,
                "[sep2] identity: get_device_state's reply is not {{0, blob}}\n"
            );
            return None;
        };
        vinfo!(
            self.dev,
            "[sep2] identity: handle {}'s state, {:#x} bytes (not logged)\n",
            handle,
            b.len()
        );
        sks::lock_state(b)
    }

    /// A key store request of the authenticator's: its reply image on status 0, else None with the status logged.
    fn key_call(&self, what: &str, cmd: u8, body: Result<sks::Body>) -> Option<KVec<u8>> {
        let version = self.state.lock().sks.version;
        let body = body.ok()?;
        let (w, img) = self.sks_call(what, cmd, self.sks_seq(), version, &body)?;
        if w.status != 0 {
            dev_info!(
                self.dev,
                "[sep2] keys: {}: {} answered status {} ({:#x} bytes)\n",
                what,
                sks::cmd_name(cmd),
                w.status,
                w.len
            );
            return None;
        }
        Some(img)
    }

    /// A perform_operation on the authenticator's handle: the reply's DER result on status 0, else None (logged).
    fn key_op(&self, what: &str, der: Result<KVec<u8>>) -> Option<KVec<u8>> {
        self.key_op_on(self.fido_handle.load(CR), what, der)
    }

    /// Where the authenticator's bound keys live (`fido_bind`): class dku on the authenticator's handle (the bag
    /// loaded at the bring-up, or the session), or class aku on the user's session.
    fn uv_key_place(&self) -> (i32, u8) {
        match (module_parameters::fido_bind.value() & 3, self.auth_uid()) {
            (2, Some(uid)) => (-(uid as i32), 9),
            _ => (self.fido_handle.load(CR), 0xb),
        }
    }

    /// As key_op, on `h`.
    fn key_op_on(&self, h: i32, what: &str, der: Result<KVec<u8>>) -> Option<KVec<u8>> {
        let der = der.ok()?;
        let img = self.key_call(
            what,
            sks::CMD_PERFORM_OPERATION,
            sks::perform_operation(h, 2, &der),
        )?;
        let Some(b) = sks::parse_blob(self.reply_body(sks::CMD_PERFORM_OPERATION, &img)) else {
            dev_err!(
                self.dev,
                "[sep2] keys: {}: the reply is not {{0, blob}}\n",
                what
            );
            return None;
        };
        let mut v = KVec::new();
        v.extend_from_slice(b, GFP_KERNEL).ok()?;
        Some(v)
    }

    /// The next key store sequence number, for requests after the identity's.
    fn sks_seq(&self) -> u8 {
        let mut st = self.state.lock();
        let s = st.sks.next_seq;
        st.sks.next_seq = s.wrapping_add(1);
        s
    }

    /// With the authenticator on: the kept bag (`apple-sep-identity.kb`, the identity's, which holds no
    /// secret) loaded with no secret at the bring-up's key store start-up, as the initramfs loads it before the root
    /// is open, and the authenticator started on it: its keys are in class dku, which the loaded bag opens, and they
    /// open on the user's session too. The handle stays loaded through the identity's unlock after (build 66).
    fn keys_early(&self) {
        if module_parameters::fido.value() == 0 {
            return;
        }
        let Ok(fw) = Firmware::request_nowarn(IDENTITY_BAG_FW, &self.dev) else {
            vinfo!(self.dev, "[sep2] keys: no apple-sep-identity.kb: the authenticator waits for the identity's unlock\n");
            return;
        };
        {
            // clear of the identity's own numbers (4 on)
            let mut st = self.state.lock();
            st.sks.next_seq = st.sks.next_seq.max(0x80);
        }
        let img = self.key_call(
            "the kept bag",
            sks::CMD_LOAD_KEYBAG,
            sks::load_keybag(fw.data()),
        );
        let Some(h) = img
            .as_ref()
            .and_then(|i| sks::parse_handle(self.reply_body(sks::CMD_LOAD_KEYBAG, i)))
        else {
            dev_info!(self.dev, "[sep2] keys: the kept bag did not load\n");
            return;
        };
        vinfo!(
            self.dev,
            "[sep2] keys: the kept bag loaded with no secret, handle {}\n",
            h
        );
        // its UUID names the authenticator's user at their UNLOCK
        let uuid = self
            .key_call(
                "the kept bag's UUID",
                sks::CMD_COPY_KEYBAG_UUID,
                sks::copy_keybag_uuid(h),
            )
            .and_then(|i| {
                let u = sks::parse_blob(self.reply_body(sks::CMD_COPY_KEYBAG_UUID, &i))?;
                <[u8; 16]>::try_from(u).ok()
            });
        if uuid.is_none() {
            dev_info!(self.dev, "[sep2] keys: the kept bag's UUID not read: the first session unlocked is the authenticator's user\n");
        }
        *self.fido_uuid.lock() = uuid;
        self.fido_start(h);
    }

    /// The authenticator's HID device, its keys on `handle` (fido.rs), made once: the first handle stays.
    fn fido_start(&self, handle: i32) {
        if module_parameters::fido.value() == 0 || !self.fido_dev.load(CR).is_null() {
            return;
        }
        self.fido_handle.store(handle, CR);
        *self.fido.lock() = Some(fido::Auth::new(fido::Keys::now_s(self)));
        *self.fido_hid.lock() = Some(fido::Hid::new());
        let ctx = core::ptr::from_ref(self)
            .cast_mut()
            .cast::<core::ffi::c_void>();
        // SAFETY: the device lives until remove(), which destroys the HID device, and with it its callbacks, before
        // the SepData goes.
        let f = unsafe {
            fido::ffi::apple_sep_fido_create(self.dev.as_raw().cast(), ctx, fido_rx, fido_closed)
        };
        if f.is_null() || (f as isize) < 0 && (f as isize) >= -4095 {
            dev_err!(
                self.dev,
                "[sep2] fido: the HID device was not made ({})\n",
                f as isize
            );
            return;
        }
        self.fido_dev.store(f, CR);
        dev_info!(self.dev, "[sep2] fido: the FIDO2 authenticator is up\n");
    }

    /// A CTAPHID message to the host, framed into input reports; none once remove() has the device.
    fn fido_send(&self, cid: u32, cmd: u8, data: &[u8]) {
        let _tx = self.fido_tx.lock();
        let f = self.fido_dev.load(CR);
        if f.is_null() {
            return;
        }
        fido::Hid::frame(cid, cmd, data, |p: &[u8; 64]| {
            // SAFETY: `f` is live: remove() takes it under `fido_tx` before destroying it; `p` is 64 bytes.
            unsafe { fido::ffi::apple_sep_fido_send(f, p.as_ptr()) };
        });
    }

    /// One CTAPHID packet from the host's write: CTAPHID's replies at once; a whole CTAP2 request to fido_work, so
    /// the write never waits for the user and a CANCEL reaches the request waiting for the touch.
    fn fido_packet(this: &Arc<SepData>, pkt: &[u8; 64]) {
        let msg = {
            let mut guard = this.fido_hid.lock();
            let Some(hid) = Option::as_mut(&mut *guard) else {
                return;
            };
            hid.packet(pkt)
        };
        match msg {
            fido::Msg::None => {}
            fido::Msg::Reply(cid, cmd, data) => this.fido_send(cid, cmd, &data),
            fido::Msg::Cancel(cid) => {
                if cid == 0 {
                    return;
                }
                let parked = {
                    let mut r = this.fido_req.lock();
                    if r.parked.as_ref().is_some_and(|p| p.0 == cid) {
                        r.parked.take()
                    } else {
                        None
                    }
                };
                if parked.is_some() {
                    // never begun: answered as a request cancelled in its wait is
                    this.fido_send(cid, fido::REPLY_CBOR, &[fido::ERR_KEEPALIVE_CANCEL]);
                } else if this.fido_busy.load(CR) == cid {
                    this.fido_cancel.store(true, CR);
                    mesa::irq_kick();
                }
            }
            fido::Msg::Cbor(cid, req) => {
                let mut r = this.fido_req.lock();
                if this.fido_busy.load(CR) == 0 {
                    this.fido_busy.store(cid, CR);
                    this.fido_cancel.store(false, CR);
                    r.run = Some((cid, req));
                    drop(r);
                    // one request at a time (fido_busy), so the work is never pending here
                    let _ = workqueue::system_long().enqueue::<Arc<SepData>, 2>(this.clone());
                    return;
                }
                // The request in flight lost its client to a close and ends at its wait's next slice (fido_closed):
                // the next client's request (libfido2's getInfo at its open) runs after it, where a busy answer had
                // libfido2 take the authenticator for a U2F key (#659). Two clients open at once still get busy.
                if r.orphan && r.parked.is_none() {
                    r.parked = Some((cid, req));
                    return;
                }
                drop(r);
                this.fido_send(cid, fido::CMD_ERROR, &[fido::ERR_CHANNEL_BUSY]);
            }
        }
    }

    /// fido_work: the request in flight, its reply sent; the channel free before the reply goes, so the host's next
    /// request, which follows the reply, never finds it busy. A request parked behind an orphan takes the channel
    /// then, uncancelled: true when there is one to run.
    fn fido_run(&self) -> bool {
        let Some((cid, req)) = self.fido_req.lock().run.take() else {
            return false;
        };
        let cmd = req.first().copied().unwrap_or(0);
        let reply = {
            let mut guard = self.fido.lock();
            match Option::as_mut(&mut *guard) {
                Some(auth) => auth.request(self, cid, &req),
                None => KVec::new(),
            }
        };
        vinfo!(
            self.dev,
            "[sep2] fido: CTAP2 {:#04x}: status {:#04x}, {:#x} bytes\n",
            cmd,
            reply.first().copied().unwrap_or(0xff),
            reply.len()
        );
        let next = {
            let mut r = self.fido_req.lock();
            r.orphan = false;
            match r.parked.take() {
                Some(p) => {
                    self.fido_busy.store(p.0, CR);
                    self.fido_cancel.store(false, CR);
                    r.run = Some(p);
                    true
                }
                None => {
                    self.fido_busy.store(0, CR);
                    false
                }
            }
        };
        if reply.is_empty() {
            self.fido_send(cid, fido::CMD_ERROR, &[fido::ERR_OTHER]);
        } else {
            self.fido_send(cid, fido::REPLY_CBOR, &reply);
        }
        next
    }

    /// presence()'s tick, every 100 ms of the wait for the touch: KEEPALIVE (the user's touch needed) on the
    /// request's channel; false once the host cancelled it or the driver goes away.
    fn fido_keepalive(&self) -> bool {
        if self.fido_cancel.load(CR) || self.closing.load(Relaxed) {
            return false;
        }
        let cid = self.fido_busy.load(CR);
        if cid != 0 {
            self.fido_send(cid, fido::CMD_KEEPALIVE, &[fido::KEEPALIVE_UPNEEDED]);
        }
        true
    }

    /// A user's identity key bag, kept by the host: with no kept bag, created (v5) and copied out wrapped
    /// (copy_keybag_uuid, copy_keybag, unload), then loaded from the wrapped bag, designated for the session
    /// (make_system_keybag v1, unload; identity_load's tail) and unlocked (device_state_transition, as
    /// AKSIdentityUnlockSession unlocks it). One request at a time; any other answer ends it. What it gave, or None
    /// when it stopped (logged). `first`, the boot's first session: numbered from 4, after the key store's start-up,
    /// and the ending recorded; else numbered after the requests before it.
    fn run_session(&self, id: &Identity, first: bool) -> Option<SessionRun> {
        let end = |why: &'static str| -> Option<SessionRun> {
            if first {
                self.identity_end(why);
            } else {
                dev_err!(
                    self.dev,
                    "[sep2] identity: uid {}'s session: {}\n",
                    id.uid,
                    why
                );
            }
            None
        };
        let session = -(id.uid as i32);
        let mut seq = 4u8;
        let mut next = || {
            if !first {
                return self.sks_seq();
            }
            seq += 1;
            seq - 1
        };

        let kept;
        let mut made: Option<KVec<u8>> = None;
        let bag: &[u8] = match id.bag.as_deref() {
            Some(b) => {
                kept = true;
                b
            }
            None => {
                kept = false;
                // identity_create: create v5 with options 0 (no SEP-resident identity: load_keybag by the UUID
                // answers -3 on 27.2's sepOS, 2026-11-07)
                let Some((_, img)) = self.identity_call(
                    "7.1 create",
                    sks::CMD_CREATE_KEYBAG,
                    next(),
                    sks::create_identity(&id.secret, &id.uuid),
                ) else {
                    return end("create_keybag v5 was not answered status 0");
                };
                let Some((h, fv)) =
                    sks::parse_create_v5(self.reply_body(sks::CMD_CREATE_KEYBAG, &img))
                else {
                    return end("create_keybag's reply is not v5's {5, handle, fv_data}");
                };
                vinfo!(
                    self.dev,
                    "[sep2] identity: created, handle {}, fv_data {:#x} bytes\n",
                    h,
                    fv
                );
                let Some((_, img)) = self.identity_call(
                    "7.2 copy_keybag_uuid",
                    sks::CMD_COPY_KEYBAG_UUID,
                    next(),
                    sks::copy_keybag_uuid(h),
                ) else {
                    return end("copy_keybag_uuid was not answered status 0");
                };
                let Some(u) = sks::parse_blob(self.reply_body(sks::CMD_COPY_KEYBAG_UUID, &img))
                else {
                    return end("copy_keybag_uuid's reply is not {0, blob}");
                };
                let same = if u == id.uuid.as_slice() {
                    "equal to"
                } else {
                    "not"
                };
                vinfo!(
                    self.dev,
                    "[sep2] identity: the bag's UUID, {} bytes, {} the identity file's\n",
                    u.len(),
                    same
                );
                let Some((_, img)) = self.identity_call(
                    "7.3 copy_keybag",
                    sks::CMD_COPY_KEYBAG,
                    next(),
                    sks::copy_keybag(h),
                ) else {
                    return end("copy_keybag was not answered status 0");
                };
                let Some(w) = sks::parse_blob(self.reply_body(sks::CMD_COPY_KEYBAG, &img)) else {
                    return end("copy_keybag's reply is not {0, blob}");
                };
                if w.is_empty() {
                    return end("copy_keybag returned an empty bag");
                }
                let mut v = KVec::new();
                if v.extend_from_slice(w, GFP_KERNEL).is_err() {
                    return end("no memory for the wrapped bag");
                }
                vinfo!(
                    self.dev,
                    "[sep2] identity: the wrapped bag, {:#x} bytes, sha256 {}\n",
                    v.len(),
                    Hex(&sks::sha256(&v)[..8])
                );
                let Some((_, img)) = self.identity_call(
                    "7.4 unload",
                    sks::CMD_UNLOAD_KEYBAG,
                    next(),
                    sks::unload_keybag(h),
                ) else {
                    return end("unload_keybag after the copy was not answered status 0");
                };
                let b = self.reply_body(sks::CMD_UNLOAD_KEYBAG, &img);
                if !b.is_empty() && !sks::parse_version(b, 0) {
                    return end("unload_keybag's reply is not version 0 alone");
                }
                &*made.insert(v)
            }
        };

        // identity_load's tail on the wrapped bag: load, make_system_keybag v1 for the session, unload
        let Some((_, img)) = self.identity_call(
            "7.5 load",
            sks::CMD_LOAD_KEYBAG,
            next(),
            sks::load_keybag(bag),
        ) else {
            return end(if kept {
                "load_keybag of the kept bag was not answered status 0"
            } else {
                "load_keybag of the wrapped bag was not answered status 0"
            });
        };
        let Some(h2) = sks::parse_handle(self.reply_body(sks::CMD_LOAD_KEYBAG, &img)) else {
            return end("load_keybag's reply is not {0, handle}");
        };
        let which = if kept { "kept" } else { "new" };
        vinfo!(
            self.dev,
            "[sep2] identity: loaded the {} bag, handle {}\n",
            which,
            h2
        );
        // the bag's own UUID names the authenticator's user (the kept bag's, read at the bring-up); a bag the SEP made
        // has a UUID of its own, not the identity file's
        let uuid = self
            .identity_call(
                "7.5c copy_keybag_uuid",
                sks::CMD_COPY_KEYBAG_UUID,
                next(),
                sks::copy_keybag_uuid(h2),
            )
            .and_then(|(_, img)| {
                <[u8; 16]>::try_from(sks::parse_blob(
                    self.reply_body(sks::CMD_COPY_KEYBAG_UUID, &img),
                )?)
                .ok()
            });
        self.state_probe("7.5a the session's state", session, next());
        self.state_probe("7.5b the bag's state", h2, next());
        let Some((_, img)) = self.identity_call(
            "7.6 make_system_keybag",
            sks::CMD_MAKE_SYSTEM_KEYBAG,
            next(),
            sks::make_system_keybag(h2, session),
        ) else {
            return end("make_system_keybag v1 was not answered status 0");
        };
        let b = self.reply_body(sks::CMD_MAKE_SYSTEM_KEYBAG, &img);
        if !b.is_empty() && !sks::parse_version(b, 1) {
            return end("make_system_keybag's reply is not version 1 alone");
        }
        vinfo!(
            self.dev,
            "[sep2] identity: designated for session {}\n",
            session
        );
        self.state_probe("7.6a the session's state", session, next());
        let Some(_) = self.identity_call(
            "7.7 unload",
            sks::CMD_UNLOAD_KEYBAG,
            next(),
            sks::unload_keybag(h2),
        ) else {
            return end("unload_keybag after the designation was not answered status 0");
        };

        // the session unlock as macOS's AKSIdentityUnlockSession makes it: device_state_transition, state 0, with the
        // secret. Its mask's bit 0x20 (the SEP's -30, the kext's 0xe007c01e) is the framework's success too; the
        // session's lock state after it decides.
        let Some((_, img)) = self.identity_call(
            "7.8 unlock",
            sks::CMD_DEVICE_STATE_TRANSITION,
            next(),
            sks::device_state_unlock(session, &id.secret),
        ) else {
            return end("device_state_transition to unlocked was not answered status 0");
        };
        let parsed =
            sks::parse_device_state(self.reply_body(sks::CMD_DEVICE_STATE_TRANSITION, &img));
        let sls = self.state_probe("7.8a the session's state", session, next());
        let Some((mask, time)) = parsed else {
            return end("device_state_transition's reply is not {0, lword, lword}");
        };
        let e = sks::state_error(mask).unwrap_or(0);
        vinfo!(self.dev, "[sep2] identity: session {}'s unlock: mask {:#x} (the kext's {:#x}), time {:#x}, lock state {:?}\n", session, mask, e, time, sls);
        if sls != Some(0) {
            return end("the session is not unlocked after device_state_transition");
        }
        if !first {
            return Some(SessionRun { made, uuid });
        }
        let mut st = self.state.lock();
        st.sks.next_seq = next();
        st.sks.identity = Some(if kept {
            "the kept bag loaded, designated and unlocked"
        } else {
            "created, copied out, loaded, designated and unlocked"
        });
        Some(SessionRun { made, uuid })
    }

    // --- scrd and sbio ---

    /// Records how SBIO's part ended; false, for the caller to return.
    fn sbio_end(&self, why: &'static str) -> bool {
        dev_err!(
            self.dev,
            "[sep2] sbio: {}; the step ends, nothing more goes to endpoints {:#04x} and {:#04x}\n",
            why,
            proto::EP_SBIO,
            proto::EP_SCRD
        );
        self.state.lock().sbio.outcome = Some(why);
        false
    }

    /// One SBIO transaction, a single packet each way: the request in sbio's in buffer and the first packet's word,
    /// then the SEP's one packet from its out buffer (_gt_read_first_packet's checks). None (logged) for no reply, a
    /// reply in more than one packet (its 0xFE is not sent) or one that breaks the checks; an error packet (0xFF)
    /// gives its status (_gt_read_error: header word 4) and no data. Logs the status and length, and the bytes when
    /// `show`.
    /// The request's packet at `off` into sbio's in buffer (proto::gt_packet_at): as much as the buffer takes after
    /// the header (0x3FE4 bytes). The bytes written, or None for no buffer.
    fn sbio_write(&self, op: u8, data: &[u8], off: usize) -> Option<usize> {
        let b = self.bufs.lock();
        let p = b.ool[5].as_ref()?;
        // SAFETY: the SEP reads sbio's in buffer only for a transaction's packet that names it, sent after this write;
        // none is in flight (one at a time: the first packet, or a next one after the SEP's 0xFE for it).
        let buf = unsafe { p.inbound.as_mut() };
        let n = (data.len() - off).min(buf.len() - proto::GT_HEADER);
        proto::gt_packet_at(op, 0, data.len(), off, &data[off..off + n], buf)?;
        Some(n)
    }

    fn sbio_query(&self, op: u8, data: &[u8], show: bool) -> Option<SbioReply> {
        self.sbio_transact(op, data, show, 0)
    }

    /// As sbio_query, and a reply of up to `max_total` bytes may come in more than one packet (0: one only): the
    /// first packet's chunk below its total, then for packet k (from 0) the host's 0xFE with sequence k and nothing
    /// in its buffer, and the SEP's 0xFD with the next chunk at the bytes received so far, until they make the
    /// total; nothing is sent after the last (_gt_read_first_packet 0xfffffe0009d83ad4, _gt_read_next_packet
    /// 0xfffffe0009d83e5c, _gt_transfer_reading_complete 0xfffffe0009d86a20). Each chunk is copied out before the
    /// next request, as the SEP reuses its buffer.
    fn sbio_transact(
        &self,
        op: u8,
        data: &[u8],
        show: bool,
        max_total: usize,
    ) -> Option<SbioReply> {
        let name = proto::sbio_name(op);
        if let Some(why) = self.state.lock().stopped {
            dev_err!(
                self.dev,
                "[sep2] sbio: the xART service stopped at {}: {} is not sent\n",
                why,
                name
            );
            return None;
        }
        let mut off = self.sbio_write(op, data, 0)?;
        let msg = proto::encode_gt_ep(proto::EP_SBIO, op);
        self.state.lock().sbio.sent += 1;
        let mut r = self.app_request_ms(msg, name, SBIO_TIMEOUT_MS)?;
        // a request longer than one packet: the SEP asks for each next one (0xFE), the host writes it at its offset
        // and sends 0xFD with its own sequence, from 1 (gt_handle_generic_transaction 0xfffffe0009d841b8)
        let mut wseq = 1u16;
        while proto::Word::of(&r).tag == proto::GT_MORE {
            let f = proto::Word::of(&r);
            if off >= data.len() || f.op != op || r.msg1 != 0 {
                dev_err!(self.dev, "[sep2] sbio: {}: the SEP asks for a packet the request does not hold (msg0 {:#018x}, {:#x} of {:#x} bytes written); nothing more is sent\n", name, r.msg0, off, data.len());
                return None;
            }
            off += self.sbio_write(op, data, off)?;
            let next = proto::encode_gt_next(proto::EP_SBIO, op, wseq);
            wseq += 1;
            self.state.lock().sbio.sent += 1;
            r = self.app_request_ms(next, "sbio: the request's next packet", SBIO_TIMEOUT_MS)?;
        }
        if off < data.len() && proto::Word::of(&r).tag != proto::GT_ERROR {
            dev_err!(self.dev, "[sep2] sbio: {}: the SEP answered after {:#x} of the request's {:#x} bytes (msg0 {:#018x})\n", name, off, data.len(), r.msg0);
            return None;
        }
        if wseq > 1 {
            vinfo!(self.dev, "[sep2] sbio: {}: the request's {:#x} bytes in {} packets; the reply's sequence {}\n", name, data.len(), wseq, r.msg0 >> 48);
        }
        let f = proto::Word::of(&r);
        barrier::dma_mb(barrier::Read);
        // the header and the data, copied out under the buffers' lock alone
        let mut v = KVVec::new();
        let (h, why) = {
            let b = self.bufs.lock();
            let p = b.ool[5].as_ref()?;
            // SAFETY: a read of coherent memory the SEP wrote before its reply; it writes no more until the next
            // request.
            let o = unsafe { p.outbound.as_ref() };
            let w =
                |i: usize| u32::from_le_bytes([o[4 * i], o[4 * i + 1], o[4 * i + 2], o[4 * i + 3]]);
            // version, total, offset, flags, status, opcode, chunk
            let h = [w(0), w(1), w(2), w(3), w(4), w(5), w(6)];
            let room = o.len() - proto::GT_HEADER;
            let why = if f.tag == proto::GT_ERROR {
                None
            } else if f.tag != proto::GT_FIRST || r.msg1 != 0 || ((r.msg0 >> 48) != 0 && wseq == 1)
            {
                Some("the reply is not a first packet, sequence 0")
            } else if f.op != op || h[5] != u32::from(op) {
                Some("the reply answers another opcode")
            } else if h[0] != 1 || h[2] != 0 || h[6] > h[1] || h[6] as usize > room {
                Some("the reply's header breaks _gt_read_first_packet's checks")
            } else if h[3] & proto::GT_FLAGS_REFUSED != 0 {
                Some("the reply asks for a static, command-specific or no-antireplay buffer, which macOS refuses")
            } else if h[6] != h[1] && h[1] as usize > max_total {
                Some("the reply comes in more than one packet")
            } else {
                v.reserve(h[1] as usize, GFP_KERNEL).ok()?;
                v.extend_from_slice(
                    &o[proto::GT_HEADER..proto::GT_HEADER + h[6] as usize],
                    GFP_KERNEL,
                )
                .ok()?;
                None
            };
            (h, why)
        };
        let (flags, status) = (h[3], h[4]);
        if f.tag == proto::GT_ERROR {
            let mut st = self.state.lock();
            st.sbio.replies += 1;
            st.sbio.refused += 1;
            drop(st);
            vinfo!(
                self.dev,
                "[sep2] sbio: {}: an error packet (msg0 {:#018x}), status {:#x}\n",
                name,
                r.msg0,
                status
            );
            let status = if status == 0 { u32::MAX } else { status };
            return Some(SbioReply {
                status,
                data: KVVec::new(),
            });
        }
        if let Some(why) = why {
            dev_err!(
                self.dev,
                "[sep2] sbio: {}: {} (msg0 {:#018x}; header {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x})\n",
                name, why, r.msg0, h[0], h[1], h[2], h[3], h[4], h[5], h[6]
            );
            return None;
        }
        // the rest of a reply in more than one packet
        let (total, mut seq) = (h[1] as usize, 0u16);
        while v.len() < total {
            let more = proto::encode_gt_more(proto::EP_SBIO, op, seq);
            seq += 1;
            let r = self.app_request_ms(more, "sbio: the next packet", SBIO_TIMEOUT_MS)?;
            let f = proto::Word::of(&r);
            barrier::dma_mb(barrier::Read);
            let b = self.bufs.lock();
            let p = b.ool[5].as_ref()?;
            // SAFETY: a read of coherent memory the SEP wrote before this packet; it writes no more until the next
            // request.
            let o = unsafe { p.outbound.as_ref() };
            let w =
                |i: usize| u32::from_le_bytes([o[4 * i], o[4 * i + 1], o[4 * i + 2], o[4 * i + 3]]);
            let n = [w(0), w(1), w(2), w(3), w(4), w(5), w(6)];
            let room = o.len() - proto::GT_HEADER;
            let why = if f.tag == proto::GT_ERROR {
                Some("an error packet in the middle of the reply")
            } else if f.tag != proto::GT_NEXT || r.msg1 != 0 {
                Some("the packet is not a next packet (0xFD)")
            } else if n[0] != 1 || n[5] != u32::from(op) || n[1] as usize != total {
                Some("the packet's version, op or total differ from the first's")
            } else if n[2] as usize != v.len()
                || n[6] as usize > room
                || v.len() + n[6] as usize > total
                || n[6] == 0
            {
                Some("the packet's offset or chunk break _gt_read_next_packet's checks")
            } else {
                None
            };
            if let Some(why) = why {
                drop(b);
                dev_err!(
                    self.dev,
                    "[sep2] sbio: {}: packet {}: {} (msg0 {:#018x}; header {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x}); nothing more is sent\n",
                    name, seq, why, r.msg0, n[0], n[1], n[2], n[3], n[4], n[5], n[6]
                );
                return None;
            }
            v.extend_from_slice(
                &o[proto::GT_HEADER..proto::GT_HEADER + n[6] as usize],
                GFP_KERNEL,
            )
            .ok()?;
        }
        if seq > 0 {
            vinfo!(
                self.dev,
                "[sep2] sbio: {}: {:#x} bytes in {} packets\n",
                name,
                total,
                seq + 1
            );
        }
        {
            let mut st = self.state.lock();
            st.sbio.replies += 1;
            if status != 0 {
                st.sbio.refused += 1;
            }
        }
        if show {
            vinfo!(
                self.dev,
                "[sep2] sbio: {}: status {:#x}, flags {:#x}, {:#x} bytes: {}\n",
                name,
                status,
                flags,
                v.len(),
                Hex(&v[..v.len().min(0x100)])
            );
        } else {
            vinfo!(
                self.dev,
                "[sep2] sbio: {}: status {:#x}, flags {:#x}, {:#x} bytes\n",
                name,
                status,
                flags,
                v.len()
            );
        }
        Some(SbioReply { status, data: v })
    }

    /// scrd's INITIALIZE in 27.2's framing (proto::scrd_init_v1): the reply's request, length and status, logged
    /// with what it wrote; true for status 0.
    fn scrd_initialize(&self) -> bool {
        let init = proto::scrd_init_v1();
        {
            let b = self.bufs.lock();
            let Some(p) = &b.ool[4] else {
                return false;
            };
            // SAFETY: the SEP reads scrd's in buffer only for a request that names it, sent after this write.
            let buf = unsafe { p.inbound.as_mut() };
            buf[..init.len()].copy_from_slice(&init);
        }
        let msg = proto::encode_scrd(proto::SCRD_REQ_V1, proto::SCRD_INIT_LEN);
        let Some(r) = self.app_request_ms(
            msg,
            "scrd: INITIALIZE, 27.2's framing (request 4)",
            SCRD_TIMEOUT_MS,
        ) else {
            self.state.lock().sbio.scrd = Some("INITIALIZE: no reply");
            return false;
        };
        let m = r.msg0.to_le_bytes();
        let (request, len, status) = (
            m[1],
            u16::from_le_bytes([m[2], m[3]]),
            i32::from_le_bytes([m[4], m[5], m[6], m[7]]),
        );
        barrier::dma_mb(barrier::Read);
        {
            let b = self.bufs.lock();
            if let Some(p) = &b.ool[4] {
                // SAFETY: a read of coherent memory the SEP wrote before its reply, for the log only.
                let o = unsafe { p.outbound.as_ref() };
                let n = usize::from(len).min(0x100);
                vinfo!(self.dev, "[sep2] scrd: INITIALIZE's reply: request {}, {:#x} bytes, status {} (msg1 {:#x}): {}\n", request, len, status, r.msg1, Hex(&o[..n]));
            }
        }
        let ok = status == 0 && request == proto::SCRD_REQ_V1;
        let how = if ok {
            "INITIALIZE answered status 0"
        } else {
            "INITIALIZE not answered request 4, status 0"
        };
        self.state.lock().sbio.scrd = Some(how);
        ok
    }

    /// scrd's and sbio's enables, SBIO's queries that need no sensor, scrd's INITIALIZE. A query's refusal is logged
    /// and the next one goes; no reply, or 0x73 refused, ends it.
    fn run_sbio(&self) -> bool {
        if !self.check_apps(&[App::Scrd, App::Sbio]) {
            return self.sbio_end("scrd or sbio is not as on 14.8.3, so not enabled");
        }
        if !self.run_steps("scrd, sbio", &proto::STEPS_SCRD_SBIO) {
            return self.sbio_end("the enables stopped");
        }
        let Some(r) = self.sbio_query(0x73, &proto::SBIO_GENERATION.to_le_bytes(), true) else {
            return self.sbio_end("0x73 was not answered in one packet");
        };
        if r.status != 0 {
            return self.sbio_end("0x73 {8}, 27.2's communication init, was refused");
        }
        for op in [0x7c, 0x40, 0x6b, 0x79] {
            if self.sbio_query(op, &[], true).is_none() {
                return self.sbio_end("a query was not answered in one packet");
            }
        }
        // 0x7a: 40-byte records {i32 uid, the UUID (16), ...}: the count, and each record without its UUID
        let Some(r) = self.sbio_query(0x7a, &[], false) else {
            return self.sbio_end("0x7a was not answered in one packet");
        };
        if r.status == 0 {
            vinfo!(
                self.dev,
                "[sep2] sbio: {} identity records, {:#x} bytes over\n",
                r.data.len() / 40,
                r.data.len() % 40
            );
            for rec in r.data.chunks_exact(40) {
                let u = i32::from_le_bytes([rec[0], rec[1], rec[2], rec[3]]);
                vinfo!(
                    self.dev,
                    "[sep2] sbio:   uid {}, then {}\n",
                    u,
                    Hex(&rec[20..])
                );
            }
        }
        if self.sbio_query(0x39, &[], true).is_none() {
            return self.sbio_end("0x39 was not answered in one packet");
        }
        // 0x33: each catacomb's ID, compared with the store's lockers, never logged
        for who in [-1i32, 501] {
            let Some(r) = self.sbio_query(0x33, &who.to_le_bytes(), false) else {
                return self.sbio_end("0x33 was not answered in one packet");
            };
            let Ok(id) = <[u8; 16]>::try_from(r.data.get(..16).unwrap_or(&[])) else {
                continue;
            };
            let store = self.xart.lock();
            let found = [xart::TYPE_SESSION_USER, xart::TYPE_SESSION_SEP]
                .into_iter()
                .find(|&ty| store.slot_of(&xart::session_key(ty, &id)).is_some());
            drop(store);
            let zero = id.iter().all(|&c| c == 0);
            match found {
                Some(ty) => vinfo!(
                    self.dev,
                    "[sep2] sbio: uid {}'s catacomb ID is a locker's in the store (type {})\n",
                    who,
                    ty
                ),
                None => vinfo!(
                    self.dev,
                    "[sep2] sbio: uid {}'s catacomb ID matches no locker (all zero: {})\n",
                    who,
                    zero
                ),
            }
        }
        for op in [0x63, 0x1f] {
            if self.sbio_query(op, &[], true).is_none() {
                return self
                    .sbio_end("a calibration or policy query was not answered in one packet");
            }
        }
        let scrd = self.scrd_initialize();
        let taken = if scrd { "taken" } else { "not taken" };
        vinfo!(self.dev, "[sep2] sbio: done; scrd INITIALIZE {}\n", taken);
        self.state.lock().sbio.outcome = Some("the queries answered");
        true
    }

    // --- the enrolment's credential ---

    /// One ACM command on scrd in 27.2's framing (proto::scrd_cred_request), waiting up to 5 s as sendSEPCommand: the
    /// reply's status and the command's output after the response head, or None (logged) for no reply, or one that
    /// breaks sendSEPCommand's checks (another request, a head shorter than 0xc bytes, version 0, another request ID,
    /// a head longer than the reply). The output is shown when `show`.
    fn scrd_command(
        &self,
        what: &str,
        cmd: u8,
        data: &[u8],
        show: bool,
    ) -> Option<(i32, KVec<u8>)> {
        if let Some(why) = self.state.lock().stopped {
            dev_err!(
                self.dev,
                "[sep2] credential: the xART service stopped at {}: {} is not sent\n",
                why,
                what
            );
            return None;
        }
        let id = {
            let mut st = self.state.lock();
            st.sbio.scrd_id = st.sbio.scrd_id.wrapping_add(1).max(2);
            st.sbio.scrd_id
        };
        let len = {
            let b = self.bufs.lock();
            let p = b.ool[4].as_ref()?;
            // SAFETY: the SEP reads scrd's in buffer only for a request that names it, sent after this write, and
            // writes its out buffer only for a reply; none is in flight (one at a time, the last one answered).
            let n = unsafe {
                p.outbound.as_mut().fill(0);
                proto::scrd_cred_request(id, cmd, data, p.inbound.as_mut())
            };
            let Some(n) = n else {
                dev_err!(
                    self.dev,
                    "[sep2] credential: {}: not one of the credential's requests\n",
                    what
                );
                return None;
            };
            n
        };
        let r = self.app_request_ms(
            proto::encode_scrd(proto::SCRD_REQ_V1, len as u16),
            what,
            SCRD_TIMEOUT_MS,
        )?;
        let m = r.msg0.to_le_bytes();
        let (request, rlen) = (m[1], usize::from(u16::from_le_bytes([m[2], m[3]])));
        let status = i32::from_le_bytes([m[4], m[5], m[6], m[7]]);
        barrier::dma_mb(barrier::Read);
        let b = self.bufs.lock();
        let p = b.ool[4].as_ref()?;
        // SAFETY: a read of coherent memory the SEP wrote before its reply; it writes no more until the next request.
        let o = unsafe { p.outbound.as_ref() };
        let head = if rlen >= proto::SCRD_REPLY_HEAD_MIN && rlen <= o.len() {
            usize::from(u16::from_le_bytes([o[2], o[3]]))
        } else {
            0
        };
        let why = if request != proto::SCRD_REQ_V1 || r.msg1 != 0 {
            Some("the reply is not request 4's")
        } else if rlen > o.len() {
            Some("the reply is longer than scrd's buffer")
        } else if rlen < proto::SCRD_REPLY_HEAD_MIN {
            Some("the reply has no response head")
        } else if o[0] == 0 {
            Some("the response head's version is 0")
        } else if u32::from_le_bytes([o[4], o[5], o[6], o[7]]) != id {
            Some("the response head names another request")
        } else if head < proto::SCRD_REPLY_HEAD_MIN || head > rlen {
            Some("the response head's length is outside the reply")
        } else {
            None
        };
        if let Some(why) = why {
            let n = rlen.min(o.len()).min(0x40);
            dev_err!(
                self.dev,
                "[sep2] credential: {}: {} (msg0 {:#018x}, status {}): {}\n",
                what,
                why,
                r.msg0,
                status,
                Hex(&o[..n])
            );
            return None;
        }
        let out = &o[head..rlen];
        if show {
            vinfo!(self.dev, "[sep2] credential: {}: request {}, status {}, head v{} {:#x} bytes, output {:#x} bytes: {}\n", what, id, status, o[0], head, out.len(), Hex(&out[..out.len().min(0x80)]));
        } else {
            vinfo!(self.dev, "[sep2] credential: {}: request {}, status {}, head v{} {:#x} bytes, output {:#x} bytes\n", what, id, status, o[0], head, out.len());
        }
        let mut v = KVec::new();
        v.extend_from_slice(out, GFP_KERNEL).ok()?;
        Some((status, v))
    }

    /// The kept bag's secret verified into the context `acm` by the key store's verify_secret v1 (0x21). The forms in
    /// turn, until one is answered status 0 (a refused one changes nothing the driver can see): the session's
    /// designated bag (-uid, as run_session designates it) with flags 0, then 0x100; then 27.2's identity_verify form,
    /// the wrapped bag loaded again, its handle, flags 0x100, then 0, unloaded after. The action mask, or why not.
    fn cred_verify(
        &self,
        bag: &[u8],
        secret: &[u8],
        acm: &[u8; proto::ACM_HANDLE_LEN],
        uid: u32,
        seq: &mut u8,
    ) -> core::result::Result<u64, &'static str> {
        let mut next = || {
            *seq = seq.wrapping_add(1);
            *seq
        };
        let session = -(uid as i32);
        for flags in [0, sks::VERIFY_FLAGS] {
            vinfo!(
                self.dev,
                "[sep2] credential: verify_secret on the session's bag {}, flags {:#x}\n",
                session,
                flags
            );
            if let Some((_, img)) = self.identity_call(
                "10.4 verify_secret",
                sks::CMD_VERIFY_SECRET,
                next(),
                sks::verify_secret(session, secret, acm, flags),
            ) {
                return sks::parse_verify(self.reply_body(sks::CMD_VERIFY_SECRET, &img))
                    .ok_or("verify_secret's reply is not {1, mask}");
            }
        }
        let Some((_, img)) = self.identity_call(
            "10.3 load",
            sks::CMD_LOAD_KEYBAG,
            next(),
            sks::load_keybag(bag),
        ) else {
            return Err("load_keybag of the kept bag was not answered status 0");
        };
        let Some(h) = sks::parse_handle(self.reply_body(sks::CMD_LOAD_KEYBAG, &img)) else {
            return Err("load_keybag's reply is not {0, handle}");
        };
        vinfo!(
            self.dev,
            "[sep2] credential: the kept bag loaded, handle {}\n",
            h
        );
        let mut verified = None;
        for flags in [sks::VERIFY_FLAGS, 0] {
            vinfo!(
                self.dev,
                "[sep2] credential: verify_secret on the loaded bag {}, flags {:#x}\n",
                h,
                flags
            );
            if let Some((_, img)) = self.identity_call(
                "10.4 verify_secret",
                sks::CMD_VERIFY_SECRET,
                next(),
                sks::verify_secret(h, secret, acm, flags),
            ) {
                verified = Some(sks::parse_verify(
                    self.reply_body(sks::CMD_VERIFY_SECRET, &img),
                ));
                break;
            }
        }
        let unloaded = self
            .identity_call(
                "10.5 unload",
                sks::CMD_UNLOAD_KEYBAG,
                next(),
                sks::unload_keybag(h),
            )
            .is_some();
        let mask = match verified {
            None => return Err("verify_secret was not answered status 0 in any form"),
            Some(None) => return Err("verify_secret's reply is not {1, mask}"),
            Some(Some(m)) => m,
        };
        if !unloaded {
            return Err("unload_keybag after the verify was not answered status 0");
        }
        Ok(mask)
    }

    /// The credential BEGIN_ENROL carries (step 10b), left open: an ACM context for `uid`, externalized; their
    /// session's secret verified into it with their wrapped bag; the policy "TouchIdEnrollment" checked in it
    /// (satisfied: the output's first u32, bit 0). The context's handle, or why not, with the context deleted.
    fn cred_open(
        &self,
        uid: u32,
    ) -> core::result::Result<[u8; proto::ACM_HANDLE_LEN], &'static str> {
        let Some(bag) = self.session_bag(uid) else {
            return Err("no session with a wrapped bag for this user this boot");
        };
        let Some((status, out)) = self.scrd_command(
            "10.1 ContextCreateWithTracking",
            proto::SCRD_CMD_CONTEXT_CREATE_TRACKED,
            &uid.to_le_bytes(),
            false,
        ) else {
            return Err("the context create was not answered");
        };
        if status != 0 || out.len() < proto::ACM_HANDLE_LEN {
            return Err("the context create was not answered status 0 with a handle");
        }
        let mut acm = [0u8; proto::ACM_HANDLE_LEN];
        acm.copy_from_slice(&out[..proto::ACM_HANDLE_LEN]);
        if out.len() >= 0x15 {
            let tracking = u32::from_le_bytes([out[0x11], out[0x12], out[0x13], out[0x14]]);
            vinfo!(self.dev, "[sep2] credential: a context for uid {}, tracking number {}, the SEP's log level {:#x}\n", uid, tracking, out[0x10]);
        }
        let mut seq = self.state.lock().sks.next_seq;
        let outcome: core::result::Result<(), &'static str> = 'chain: {
            match self.scrd_command(
                "10.2 ExternalizeContext",
                proto::SCRD_CMD_EXTERNALIZE,
                &acm,
                true,
            ) {
                Some((0, _)) => {}
                Some(_) => break 'chain Err("the externalize was not answered status 0"),
                None => break 'chain Err("the externalize was not answered"),
            }
            let Some(mut secret) = self.session_secret(uid) else {
                break 'chain Err("no session for this user this boot");
            };
            let verified = self.cred_verify(&bag, &secret, &acm, uid, &mut seq);
            secret.fill(0);
            match verified {
                Ok(mask) => {
                    let e = sks::state_error(mask).unwrap_or(0);
                    vinfo!(
                        self.dev,
                        "[sep2] credential: verify_secret's action mask {:#x} (the kext's {:#x})\n",
                        mask,
                        e
                    );
                }
                Err(why) => break 'chain Err(why),
            }
            let data = proto::scrd_policy_data(&acm);
            let Some((status, out)) = self.scrd_command(
                "10.6 VerifyPolicy TouchIdEnrollment",
                proto::SCRD_CMD_VERIFY_POLICY,
                &data,
                true,
            ) else {
                break 'chain Err("the policy check was not answered");
            };
            if status != 0 || out.len() < 4 {
                break 'chain Err("the policy check was not answered status 0 with a result");
            }
            let satisfied = u32::from_le_bytes([out[0], out[1], out[2], out[3]]) & 1 != 0;
            vinfo!(
                self.dev,
                "[sep2] credential: TouchIdEnrollment {}, a requirement of {:#x} bytes\n",
                if satisfied {
                    "satisfied"
                } else {
                    "NOT satisfied"
                },
                out.len() - 4
            );
            if satisfied {
                Ok(())
            } else {
                Err("TouchIdEnrollment not satisfied")
            }
        };
        self.state.lock().sks.next_seq = seq.wrapping_add(1);
        match outcome {
            Ok(()) => Ok(acm),
            Err(why) => {
                self.cred_close(&acm, uid);
                Err(why)
            }
        }
    }

    /// The context deleted, then the session's state; true if the delete was answered status 0.
    fn cred_close(&self, acm: &[u8; proto::ACM_HANDLE_LEN], uid: u32) -> bool {
        let deleted = matches!(
            self.scrd_command(
                "10.7 ContextDelete",
                proto::SCRD_CMD_CONTEXT_DELETE,
                acm,
                false
            ),
            Some((0, _))
        );
        let seq = self.state.lock().sks.next_seq;
        let sls = self.state_probe("10.8 the session's state", -(uid as i32), seq);
        self.state.lock().sks.next_seq = seq.wrapping_add(1);
        vinfo!(
            self.dev,
            "[sep2] credential: the context {}; the session's lock state {:?}\n",
            if deleted { "deleted" } else { "NOT deleted" },
            sls
        );
        deleted
    }

    // --- the capture ---

    /// StartCapture (80 40, from idle, as `_handleCMD` case 6), then the status every 10 ms for up to `window` ms
    /// while a finger is placed: each change of state or of bytes 8, 10 and 11 logged with the time since the window
    /// began; in state 7 with 0x7200 bytes ready (else 0x4800, as handleStateMachine) the image read once. The image,
    /// the bytes ready and the time, or why not. Stops at an SPI error, a reset or recovery event, state 9, a cancel,
    /// a signal in the caller's system call (as the window's end) or the window's end. A window that ends with no
    /// finger leaves the sensor armed, and the next goes on from it without a StartCapture: macOS keeps the capture
    /// armed until the operation ends (AppleMesaSEPDriver sensorStateHandler: Idle only when the command mode leaves
    /// enrol and match), and an Idle there never took effect (builds 50 to 53: the status stays armed,
    /// `11 02 21 80 04 80 80 80 80`). A cancel leaves it to the end's Idle.
    fn capture_image(
        &self,
        window: u32,
    ) -> core::result::Result<(KVec<u8>, u32, u32), &'static str> {
        let mut s = mesa::status().map_err(|_| "GetStatus failed before StartCapture")?;
        let armed = self.capture_armed.xchg(false, Relaxed);
        if armed && s.sane() && s.state() == mesa::STATE_ARMED {
            vinfo!(
                self.dev,
                "[sep2] capture: still armed from the last window ({}); a finger within {} s\n",
                Hex(&s.0),
                window / 1000
            );
        } else {
            self.mesa_log(
                if armed {
                    "armed before, now"
                } else {
                    "before StartCapture"
                },
                &s,
            );
            if s.sane() && s.state() != mesa::STATE_IDLE {
                s = self
                    .sensor_idle("before StartCapture")
                    .ok_or("GetStatus failed while idling")?;
            }
            if !s.sane() || s.state() != mesa::STATE_IDLE {
                return Err("the sensor is not sane and idle before StartCapture");
            }
            mesa::command(mesa::T_START_CAPTURE).map_err(|_| "StartCapture was not sent")?;
            vinfo!(
                self.dev,
                "[sep2] capture: StartCapture sent; a finger on the sensor within {} s\n",
                window / 1000
            );
        }
        let mut last: Option<(u8, u8, u8, u8)> = None;
        let mut waited = 0u32;
        loop {
            let since = mesa::irq_count();
            let s = mesa::status().map_err(|_| "a status read failed during the capture")?;
            if last != Some((s.state(), s.0[8], s.0[10], s.0[11])) {
                last = Some((s.state(), s.0[8], s.0[10], s.0[11]));
                vinfo!(
                    self.dev,
                    "[sep2] capture: at {} ms: {} (state {} {}, [11] {:#04x}, ready {:#x})\n",
                    waited,
                    Hex(&s.0),
                    s.state(),
                    mesa::state_name(s.state()),
                    s.0[11],
                    s.count()
                );
            }
            if s.spi_error() {
                return Err("an SPI error ([11] bit 0) during the capture");
            }
            if s.event() && matches!(s.code(), 0x10 | 0x20 | 0x30 | 0x40) {
                return Err("a reset or recovery event during the capture");
            }
            match s.state() {
                mesa::STATE_NEEDS_PATCH => return Err("state 9: the sensor wants its patch again"),
                mesa::STATE_DATA_READY if s.count() as usize >= mesa::IMAGE_LEN_SHORT => {
                    let n = if s.count() as usize >= mesa::IMAGE_LEN {
                        mesa::IMAGE_LEN
                    } else {
                        mesa::IMAGE_LEN_SHORT
                    };
                    let img = mesa::read_image(n).map_err(|_| "the image read failed")?;
                    return Ok((img, s.count(), waited));
                }
                mesa::STATE_DATA_READY => return Err("data ready with less than 0x4800 bytes"),
                _ => {}
            }
            if waited >= window {
                self.capture_armed
                    .store(s.state() == mesa::STATE_ARMED, Relaxed);
                return Err(CAPTURE_NO_IMAGE);
            }
            if self.bio_cancel.load(Relaxed) {
                return Err(CAPTURE_CANCELLED);
            }
            // a system call's window (bio.rs) ends at a signal as at its end, the sensor left armed for the next
            if kernel::current!().signal_pending() {
                self.capture_armed
                    .store(s.state() == mesa::STATE_ARMED, Relaxed);
                return Err(CAPTURE_INTERRUPTED);
            }
            match self.sensor_wait(since, CAPTURE_WATCHDOG_MS.min(window - waited), true) {
                Some(ms) => waited += ms,
                None => return Err("the driver is going away"),
            }
        }
    }

    /// Between two status reads of a capture's wait: with the sensor's interrupt, until it asserts after `since`
    /// (mesa::irq_count() before the last read), a cancel or the driver going away, at most `ms`; without it,
    /// CAPTURE_POLL_MS. `intr`: a signal ends it too, for a caller that looks for one before its next wait. The
    /// milliseconds it took (at least 1), or None when the driver is going away.
    fn sensor_wait(&self, since: Option<i32>, ms: u32, intr: bool) -> Option<u32> {
        let Some(n) = since else {
            return self.nap(CAPTURE_POLL_MS).then_some(CAPTURE_POLL_MS);
        };
        if self.closing.load(Relaxed) {
            return None;
        }
        let t = time::Instant::<time::Monotonic>::now();
        mesa::irq_wait(n, ms.max(1), intr);
        let took = u32::try_from(t.elapsed().as_millis())
            .unwrap_or(u32::MAX)
            .max(1);
        (!self.closing.load(Relaxed)).then_some(took)
    }

    /// The image's checks as macOS (12 slices, each its length and CRC-16) and with one CRC-16 over the whole read,
    /// logged; the slices' headers logged when `headers`, nothing else.
    fn image_check_log(&self, img: &[u8], ready: u32, at: u32, headers: bool) -> mesa::ImageCheck {
        let n = img.len();
        let c = mesa::check_image(img);
        let per = n / mesa::IMAGE_SLICES;
        for i in (0..mesa::IMAGE_SLICES).filter(|_| headers) {
            vinfo!(
                self.dev,
                "[sep2] capture: slice {} header {}\n",
                i,
                Hex(&img[i * per..i * per + 7])
            );
        }
        vinfo!(
            self.dev,
            "[sep2] capture: an image of {:#x} bytes ({:#x} ready) at {} ms: {} of 12 slices' lengths and {} CRCs good (first bad {:?}); one CRC over the whole read {}\n",
            n, ready, at, c.lengths_ok, c.crcs_ok, c.first_bad, if c.whole_crc_ok { "good" } else { "bad" }
        );
        c
    }

    // --- the enrolment's and the match's SBIO side ---

    /// One SBIO op whose reply must be status 0; its data, or None (logged).
    fn enrol_sbio(&self, op: u8, data: &[u8], show: bool) -> Option<KVVec<u8>> {
        let r = self.sbio_query(op, data, show)?;
        if r.status != 0 {
            dev_err!(
                self.dev,
                "[sep2] enrol: {}: status {:#x}, not 0\n",
                proto::sbio_name(op),
                r.status
            );
            return None;
        }
        Some(r.data)
    }

    /// 0x6b's components and their states, each logged with `when`.
    fn components(&self, when: &str) -> Option<KVec<(i32, u32)>> {
        let states = self.enrol_sbio(0x6b, &[], true)?;
        let mut v = KVec::new();
        for c in states.chunks_exact(8) {
            let who = i32::from_le_bytes([c[0], c[1], c[2], c[3]]);
            let st = u32::from_le_bytes([c[4], c[5], c[6], c[7]]);
            vinfo!(
                self.dev,
                "[sep2] components: {}: {}: state {:#x}\n",
                when,
                who,
                st
            );
            v.push((who, st), GFP_KERNEL).ok()?;
        }
        Some(v)
    }

    /// 0x7a's identity records, logged with `when`: each one's count and uids (the UUIDs never logged).
    fn identities(&self, when: &str) {
        match self.sbio_query(0x7a, &[], false) {
            Some(r) if r.status == 0 => {
                vinfo!(
                    self.dev,
                    "[sep2] match: {}: {} identity records\n",
                    when,
                    r.data.len() / 40
                );
                for rec in r.data.chunks_exact(40) {
                    let u = i32::from_le_bytes([rec[0], rec[1], rec[2], rec[3]]);
                    vinfo!(
                        self.dev,
                        "[sep2] match: {}: an identity of uid {}\n",
                        when,
                        u
                    );
                }
            }
            Some(r) => vinfo!(
                self.dev,
                "[sep2] match: {}: 0x7a status {:#x}\n",
                when,
                r.status
            ),
            None => vinfo!(self.dev, "[sep2] match: {}: 0x7a not answered\n", when),
        }
    }

    /// The contexts an enrolment needs before BEGIN_ENROL (bio.rs), as biometrickitd's startEnrollOperation:
    /// and loadCatacombForComponent: decide them (rda BiometricSupport 27.2 0x238a2229c, 0x238a2c490; touchid-lift.md
    /// §3): 0x2d (NoCatacomb), the kext's own 0x2b after it, only for a component with nothing loaded. The master (−1):
    /// 0x2d unless 0x6b shows it active, and it must be active after. The user: active (their kept catacomb loaded)
    /// takes BEGIN_ENROL as it is, so the enrolment adds a finger; known to the SEP but not loaded is refused (LOAD
    /// it first: a fresh context would start it anew); unknown gets 0x2d and 0x2b, as the first enrolments here did
    /// (macOS sends nothing there: BEGIN_ENROL creates it).
    fn enrol_contexts(&self, uid: u32) -> core::result::Result<(), &'static str> {
        let user = uid as i32;
        let Some(mut states) = self.components("before the enrolment") else {
            return Err("0x6b before the enrolment was not answered status 0");
        };
        let state = |v: &KVec<(i32, u32)>, w: i32| v.iter().find(|c| c.0 == w).map(|c| c.1);
        if !state(&states, proto::USER_SYSTEM).is_some_and(|st| st & proto::COMPONENT_ACTIVE != 0) {
            if self
                .enrol_sbio(
                    proto::SBIO_SELECT_CONTEXT,
                    &proto::USER_SYSTEM.to_le_bytes(),
                    true,
                )
                .is_none()
            {
                return Err("0x2d for the system context was not answered status 0");
            }
            states = self
                .components("after the system context")
                .ok_or("0x6b after the system context was not answered status 0")?;
            if !state(&states, proto::USER_SYSTEM)
                .is_some_and(|st| st & proto::COMPONENT_ACTIVE != 0)
            {
                return Err("the master component is not active after the system context");
            }
        }
        match state(&states, user) {
            Some(st) if st & proto::COMPONENT_ACTIVE != 0 => {
                vinfo!(self.dev, "[sep2] enrol: uid {}'s component is active (state {:#x}): the enrolment adds to it\n", uid, st);
            }
            Some(st) if st & proto::COMPONENT_KNOWN != 0 => {
                return Err("the user's component is known to the SEP but not loaded: its catacomb goes back first");
            }
            _ => {
                if self
                    .enrol_sbio(proto::SBIO_SELECT_CONTEXT, &user.to_le_bytes(), true)
                    .is_none()
                {
                    return Err("0x2d for the user was not answered status 0");
                }
                if self
                    .enrol_sbio(proto::SBIO_PROTECTED_CONFIG, &user.to_le_bytes(), true)
                    .is_none()
                {
                    return Err("0x2b for the user was not answered status 0");
                }
            }
        }
        Ok(())
    }

    /// The SEP's last lock state for `uid` (its request 1), if it sent one.
    pub(crate) fn lock_state(&self, uid: u32) -> Option<u16> {
        let st = self.state.lock();
        st.locks[..st.n_locks]
            .iter()
            .find(|l| l.0 == uid)
            .map(|l| l.1)
    }

    /// The sensor idled, as AppleMesa at an operation's end: Idle (`_handleCMD` case 1), then the status every
    /// CAPTURE_POLL_MS for up to STEP_MS until it reads idle (handleStateMachine waits as long for the Idle's interrupt,
    /// event 0x50); failing that, its force-idle as after a lift (10 ms, Sleep, 20 ms). Logs which took effect. The
    /// last status read, or None when none was.
    pub(crate) fn sensor_idle(&self, why: &str) -> Option<mesa::Status> {
        self.capture_armed.store(false, Relaxed);
        let first = mesa::status().ok()?;
        if first.sane() && first.state() == mesa::STATE_IDLE {
            return Some(first);
        }
        if mesa::command(mesa::T_IDLE).is_err() {
            dev_err!(
                self.dev,
                "[sep2] idle ({}): Idle was not sent ({})\n",
                why,
                Hex(&first.0)
            );
            return Some(first);
        }
        let mut waited = 0u32;
        let mut s = first;
        let mut since = mesa::irq_count();
        while waited < mesa::STEP_MS {
            match self.sensor_wait(since, mesa::STEP_MS - waited, false) {
                Some(ms) => waited += ms,
                None => break,
            }
            since = mesa::irq_count();
            s = mesa::status().ok()?;
            if s.sane() && s.state() == mesa::STATE_IDLE {
                vinfo!(
                    self.dev,
                    "[sep2] idle ({}): Idle took effect in {} ms ({} before, {} after)\n",
                    why,
                    waited,
                    Hex(&first.0),
                    Hex(&s.0)
                );
                return Some(s);
            }
        }
        vinfo!(
            self.dev,
            "[sep2] idle ({}): Idle did not take effect in {} ms ({} before, {} after): Sleep\n",
            why,
            waited,
            Hex(&first.0),
            Hex(&s.0)
        );
        if !self.nap(10) || mesa::command(mesa::T_SLEEP).is_err() || !self.nap(20) {
            return Some(s);
        }
        s = mesa::status().ok()?;
        vinfo!(
            self.dev,
            "[sep2] idle ({}): after Sleep: {} (state {})\n",
            why,
            Hex(&s.0),
            s.state()
        );
        Some(s)
    }

    /// Between touches, as AppleMesa does it (BS272, touchid-lift.md §1): with the finger still on after an image
    /// ([11] bit 1), PauseCapture, then the status read every CAPTURE_POLL_MS until the bit clears; then, the sensor
    /// not idle, 10 ms, Sleep and 20 ms, so the next StartCapture finds it idle. No Idle between touches. `tick` runs
    /// every 100 ms of the wait (the authenticator's keepalive) and stops it by returning false. Err CAPTURE_CANCELLED on
    /// a cancel, the driver going away or `tick`, CAPTURE_NO_IMAGE when the finger stays the whole window,
    /// CAPTURE_INTERRUPTED at a signal in the caller's system call.
    pub(crate) fn wait_lift(
        &self,
        window: u32,
        tick: &mut dyn FnMut() -> bool,
    ) -> core::result::Result<(), &'static str> {
        let mut s = mesa::status().map_err(|_| "the status was not read before the lift")?;
        if s.finger() {
            let mut since = mesa::irq_count();
            mesa::command(mesa::T_PAUSE_CAPTURE).map_err(|_| "PauseCapture was not sent")?;
            vinfo!(
                self.dev,
                "[sep2] lift: the finger still on ({}): PauseCapture\n",
                Hex(&s.0)
            );
            let mut waited = 0u32;
            let mut next_tick = 100u32;
            let mut last = None;
            let mut dropped = 0u32;
            loop {
                if self.bio_cancel.load(Relaxed) {
                    return Err(CAPTURE_CANCELLED);
                }
                if kernel::current!().signal_pending() {
                    return Err(CAPTURE_INTERRUPTED);
                }
                // `tick` keeps its 100 ms whether the interrupt or the timeout ends the wait
                match self.sensor_wait(since, next_tick.saturating_sub(waited), true) {
                    Some(ms) => waited += ms,
                    None => return Err(CAPTURE_CANCELLED),
                }
                if waited >= next_tick {
                    next_tick = waited - waited % 100 + 100;
                    if !tick() {
                        return Err(CAPTURE_CANCELLED);
                    }
                }
                since = mesa::irq_count();
                s = mesa::status().map_err(|_| "the status was not read during the lift")?;
                if last != Some((s.state(), s.0[11])) {
                    last = Some((s.state(), s.0[11]));
                    vinfo!(
                        self.dev,
                        "[sep2] lift: at {} ms: {} (state {}, [11] {:#04x})\n",
                        waited,
                        Hex(&s.0),
                        s.state(),
                        s.0[11]
                    );
                }
                // An image the sensor took meanwhile is read and dropped ("Paused state, dropping image"): left
                // unread it holds the status at data ready with the finger bit set, and the lift never shows
                // (build 54: 6.6 s of one status after the finger was gone).
                if s.state() == mesa::STATE_DATA_READY
                    && s.count() as usize >= mesa::IMAGE_LEN_SHORT
                {
                    let n = if s.count() as usize >= mesa::IMAGE_LEN {
                        mesa::IMAGE_LEN
                    } else {
                        mesa::IMAGE_LEN_SHORT
                    };
                    let mut img =
                        mesa::read_image(n).map_err(|_| "an image read while paused failed")?;
                    img.fill(0);
                    dropped += 1;
                    continue;
                }
                if !s.finger() {
                    vinfo!(
                        self.dev,
                        "[sep2] lift: the finger off at {} ms, {} images dropped while paused\n",
                        waited,
                        dropped
                    );
                    break;
                }
                if waited >= window {
                    return Err(CAPTURE_NO_IMAGE);
                }
            }
        }
        if s.state() != mesa::STATE_IDLE {
            if !self.nap(10) {
                return Err(CAPTURE_CANCELLED);
            }
            mesa::command(mesa::T_SLEEP).map_err(|_| "Sleep was not sent")?;
            if !self.nap(20) {
                return Err(CAPTURE_CANCELLED);
            }
        }
        Ok(())
    }

    /// The part of an image's relay a match and an enrolment share (asyncCaptureHandler): 0x23, 0x06 with `init`,
    /// 0x65 (the image, in two packets), 0x07; the assessment.
    fn relay_head(
        &self,
        img: &[u8],
        init: &[u8],
    ) -> core::result::Result<proto::Assessment, &'static str> {
        if img.len() != mesa::IMAGE_LEN {
            return Err(
                "an image of 0x4800 bytes: the SEP's capture buffer for this sensor is 0x7200",
            );
        }
        if self
            .enrol_sbio(proto::SBIO_IMAGE_PREPARE, &[], false)
            .is_none()
        {
            return Err("0x23 was not answered status 0");
        }
        if self
            .enrol_sbio(proto::SBIO_IMAGE_INIT, init, false)
            .is_none()
        {
            return Err("0x06 was not answered status 0");
        }
        if self.enrol_sbio(proto::SBIO_CAPTURE, img, false).is_none() {
            return Err("0x65 (the image) was not answered status 0");
        }
        let Some(a) = self.enrol_sbio(proto::SBIO_IMAGE_ASSESS, &[], false) else {
            return Err("0x07 was not answered status 0");
        };
        proto::parse_assessment(&a)
            .ok_or("0x07's reply is shorter than 0x89 bytes and its extension")
    }

    /// One image relayed as asyncCaptureHandler relays it; what came of it.
    fn enrol_relay(&self, i: u32, img: &[u8], ticks: u64) -> Relay {
        let a = match self.relay_head(img, &proto::image_init(0, ticks)) {
            Ok(a) => a,
            Err(why) => return Relay::Done(why),
        };
        vinfo!(
            self.dev,
            "[sep2] enrol: image {}: error {}, for the enrolment {}, for a match {}, assessment {}, feedback {}, purpose {}, outliers {}, dirt {}\n",
            i, a.err, a.for_enrol, a.for_match, a.assessment, a.feedback, a.purpose, a.outliers, a.dirt
        );
        let mut end = None;
        let mut progress = 0;
        if a.for_enrol != 0 {
            match self
                .enrol_sbio(proto::SBIO_ENROL_RESULT, &[], false)
                .map(|v| proto::parse_enrol_result(&v))
            {
                None => end = Some("0x08 was not answered status 0"),
                Some(None) => end = Some("0x08's reply is not 0xc98 bytes"),
                Some(Some(r)) => {
                    let (placed, identity, user) =
                        (r.placement != 0, r.identity != 0, r.user as i32);
                    vinfo!(
                        self.dev,
                        "[sep2] enrol: image {}: done {}, error {:#x}, progress {}, placement {}, identity {} (user {})\n",
                        i, r.done, r.err, r.progress, placed, identity, user
                    );
                    progress = r.progress;
                    if r.done != 0 || r.err == proto::ENROL_ERR_END {
                        end = Some(if r.err == 0 {
                            ENROL_COMPLETE
                        } else {
                            "the enrolment ended with an error"
                        });
                    } else if r.err != 0 && r.placement == 0 {
                        end = Some(
                            "an enrolment error without a placement (the kext stops the enrolment)",
                        );
                    }
                }
            }
        }
        if self.enrol_sbio(proto::SBIO_BG_OPS, &[], false).is_none() {
            return Relay::Done(end.unwrap_or("0x22 was not answered status 0"));
        }
        match end {
            Some(how) => Relay::Done(how),
            None => Relay::Next(a.for_enrol != 0, progress, a.feedback),
        }
    }

    // --- the sensor ---

    /// Records how the sensor's bring-up ended, with the sensor's power off; false, for the caller to return.
    fn mesa_end(&self, why: &'static str) -> bool {
        let off = mesa::power(false).is_ok();
        dev_err!(
            self.dev,
            "[sep2] mesa: {}; the step ends, the power {}\n",
            why,
            if off { "off" } else { "not switched" }
        );
        self.state.lock().sbio.mesa = Some(why);
        false
    }

    /// Logs one status read.
    fn mesa_log(&self, what: &str, s: &mesa::Status) {
        vinfo!(
            self.dev,
            "[sep2] mesa: {}: {} (sane {}, state {}, result {:#04x}, provision {:#04x}, [12..15] {:#x})\n",
            what, Hex(&s.0), s.sane(), s.state(), s.result(), s.provision(), s.count()
        );
    }

    /// The sensor's event after a frame, polled as macOS's 500 ms timer and interrupt would see it, and logged; None
    /// (logged) for a fault, no event, or a failed read.
    fn mesa_event(
        &self,
        what: &str,
        first_ms: u32,
        every_ms: u32,
        ms: u32,
        reset_ok: bool,
    ) -> Option<mesa::Status> {
        match mesa::wait_event(first_ms, every_ms, ms, reset_ok) {
            Ok(mesa::Event::Seen(s)) => {
                self.mesa_log(what, &s);
                Some(s)
            }
            Ok(mesa::Event::Fault(s, why)) => {
                self.mesa_log(what, &s);
                dev_err!(self.dev, "[sep2] mesa: {}: {}\n", what, why);
                None
            }
            Ok(mesa::Event::Timeout(s)) => {
                self.mesa_log(what, &s);
                dev_err!(
                    self.dev,
                    "[sep2] mesa: {}: no event within {} ms\n",
                    what,
                    ms
                );
                None
            }
            Err(e) => {
                dev_err!(
                    self.dev,
                    "[sep2] mesa: {}: the status read failed: {:?}\n",
                    what,
                    e
                );
                None
            }
        }
    }

    /// READ(n), n one of `ok`: an event in state 7 with n ready, the read, the status again. The sensor's error reply
    /// (0x0B bytes) is read and logged, and gives None, as does anything else. The bytes are not logged: they hold
    /// serial numbers and session material.
    fn mesa_read(&self, what: &'static str, ok: &[u32]) -> Option<KVec<u8>> {
        let s = self.mesa_event(what, 0, 5, mesa::STEP_MS, false)?;
        let n = s.count();
        if s.state() != mesa::STATE_DATA_READY || !(ok.contains(&n) || n == mesa::ERROR_REPLY) {
            dev_err!(
                self.dev,
                "[sep2] mesa: {}: state {}, {:#x} bytes ready, not state 7 with {:x?}\n",
                what,
                s.state(),
                n,
                ok
            );
            return None;
        }
        let v = match mesa::read(n as usize) {
            Ok(v) => v,
            Err(e) => {
                dev_err!(
                    self.dev,
                    "[sep2] mesa: {}: the read failed: {:?}\n",
                    what,
                    e
                );
                return None;
            }
        };
        if let Ok(s) = mesa::status() {
            self.mesa_log("the status after the read", &s);
        }
        if n == mesa::ERROR_REPLY {
            dev_err!(
                self.dev,
                "[sep2] mesa: {}: the sensor's error reply: {}\n",
                what,
                Hex(&v)
            );
            return None;
        }
        vinfo!(self.dev, "[sep2] mesa: {}: {:#x} bytes read\n", what, n);
        Some(v)
    }

    /// One SBIO op of the bring-up whose reply must be status 0 and, when `len` is Some, exactly that long; None
    /// (logged) otherwise. Its bytes are logged only when `show`.
    fn mesa_sbio(&self, op: u8, data: &[u8], len: Option<usize>, show: bool) -> Option<SbioReply> {
        let r = self.sbio_query(op, data, show)?;
        if r.status != 0 || len.is_some_and(|n| r.data.len() != n) {
            dev_err!(
                self.dev,
                "[sep2] mesa: {}: status {:#x}, {:#x} bytes, not status 0 with {:?}\n",
                proto::sbio_name(op),
                r.status,
                r.data.len(),
                len
            );
            return None;
        }
        Some(r)
    }

    /// One encrypted parameter blob (0x5D's, 0x5C's) as SetEncryptedParameters: the 0x40-byte frame with 0x50 at 0x27
    /// (AppleSandDollar::tryFillSetParamBuffer 0xfffffe00092219f8), one 0x40-byte transfer, then the event, [8] 0x29
    /// or 0. Or 0x6A's: the 0x4D-byte frame in a 0x12B-byte transfer (_sendEncryptedCommand 0xfffffe0009217288).
    fn mesa_param(&self, op: u8, blob: &[u8]) -> bool {
        let (len, xfer, fill, max): (usize, usize, &[(usize, u8)], usize) = if op == 0x6a {
            (0x4d, mesa::ENC_XFER, &[], 0x44)
        } else {
            (0x40, 0x40, &[(0x27, 0x50)], 0x37)
        };
        if blob.is_empty() || blob.len() > max {
            dev_err!(
                self.dev,
                "[sep2] mesa: {}'s blob is {:#x} bytes, not 1-{:#x}\n",
                proto::sbio_name(op),
                blob.len(),
                max
            );
            return false;
        }
        if let Err(e) = mesa::send_encrypted(blob, len, xfer, fill) {
            dev_err!(
                self.dev,
                "[sep2] mesa: {}'s frame was not sent: {:?}\n",
                proto::sbio_name(op),
                e
            );
            return false;
        }
        let Some(s) = self.mesa_event("the parameters' status", 0, 5, mesa::STEP_MS, false) else {
            return false;
        };
        if !matches!(s.result(), mesa::RESULT_DONE | 0) {
            dev_err!(
                self.dev,
                "[sep2] mesa: {}: result {:#04x}, not 0x29 or 0\n",
                proto::sbio_name(op),
                s.result()
            );
            return false;
        }
        true
    }

    /// The sensor's bring-up as 27.2's AppleMesaSEPDriver runs it (resetSensorAndLoadPatch
    /// 0xfffffe0009aee164; work/scratch/agents/sep-step9-relay.md sec. 1), each SBIO op's answer relayed to the sensor
    /// in that op's frame and the sensor's answer back, stopping at the first surprise with the power off:
    /// 1. the power cycle and its reset event; the sensor's ID 0x3352, provisioned (0x20); SBIO 0x80 {the ID};
    /// 2. GetSerialNumber, READ(0x1B), SBIO 0x17 {the serial at 9};
    /// 3. SBIO 0x15 {1} (0x28 bytes) as the 0x72 frame, READ(0x33), SBIO 0x16 {40 at 9};
    /// 4. SBIO 0x42 (0x40 bytes) as the 0x73 frame, READ(0x4B), SBIO 0x18 {64 at 9};
    /// 5. SBIO 0x5F {2} (the patch, in packets), SetupPatchEnable and its event in state 0, the patch raw, its event
    ///    with [8] 0x29;
    /// 6. SBIO 0x5D {0} and 0x5C {8 zeros}, each blob a set-parameter frame; SBIO 0x6A, its blob if any;
    /// 7. a status read; SBIO 0x31 (0x40 bytes) as the module serial number's frame, READ(0x4B or 0x4F), its CRC
    ///    checked, SBIO 0x32 {the payload} (18 bytes);
    /// 8. SBIO 0x01 and 0x1F.
    ///
    /// Then the calibration (mesa_calibrate) and the same steps again, as macOS runs them after it.
    fn run_mesa(&self) -> bool {
        if !mesa::present() {
            vinfo!(
                self.dev,
                "[sep2] mesa: no sensor bound yet: waiting up to {} ms for its driver\n",
                SENSOR_WAIT_MS
            );
            if !mesa::wait_present(SENSOR_WAIT_MS) {
                return self.mesa_end(
                    "no sensor bound: its DT node (spi2's sensor@0) or its driver is missing",
                );
            }
            vinfo!(self.dev, "[sep2] mesa: the sensor bound\n");
        }
        if !self.mesa_pass(false) || !self.mesa_calibrate() || !self.mesa_pass(true) {
            return false;
        }
        vinfo!(self.dev, "[sep2] mesa: the bring-up run again on the calibration, as resetSensorAndLoadPatch(4) runs it\n");
        let off = mesa::power(false).is_ok();
        vinfo!(
            self.dev,
            "[sep2] mesa: the bring-up done as on macOS; the power {}\n",
            if off { "off" } else { "not switched" }
        );
        self.state.lock().sbio.mesa =
            Some("the bring-up done: the session, the patch, the parameters, the module serial");
        true
    }

    /// After the first bring-up, the factory calibration as biometrickitd starts it (performSpecificCommandGated
    /// case 0x20 → setCalibrationData 0xfffffe0009aea85c, the source FDR): SBIO 0x5B {u32 3, the record}, in packets,
    /// then 0x63's 0x1c-byte info. The SEP refuses every image from an uncalibrated sensor: 0x65 answered status 1
    /// (2026-11-08, build 26). macOS then resets the sensor and loads the patch again (resetSensorAndLoadPatch(4, 0)
    /// 0xfffffe0009aee164: run_mesa's steps again, patch type 4 asked as 2, the module serial number since the source
    /// is not 4 or 5), and sends the Mac's serial number as 0x48 only when it has 12 characters
    /// (sendDeviceSerialNumberToSbio 0xfffffe0009aee8cc): this Mac's has 10, so it is skipped as macOS skips it.
    fn mesa_calibrate(&self) -> bool {
        let mut req = KVVec::new();
        if req
            .extend_from_slice(&proto::CALIBRATION_FDR.to_le_bytes(), GFP_KERNEL)
            .is_err()
            || req
                .extend_from_slice(&self.calibration, GFP_KERNEL)
                .is_err()
        {
            return self.mesa_end("no memory for the calibration's request");
        }
        let Some(r) = self.sbio_transact(proto::SBIO_LOAD_CALIBRATION, &req, false, 0) else {
            return self.mesa_end("SBIO 0x5B was not answered");
        };
        match r.status {
            0 => {}
            proto::CALIBRATION_BAD_SIGNATURE => {
                return self.mesa_end("SBIO 0x5B: the calibration's signature is not valid (0x12e)")
            }
            proto::CALIBRATION_BAD_SERIAL => {
                return self.mesa_end(
                    "SBIO 0x5B: the calibration's serial number is not the sensor's (0x12f)",
                )
            }
            s => {
                dev_err!(self.dev, "[sep2] mesa: SBIO 0x5B: status {:#x}\n", s);
                return self.mesa_end("SBIO 0x5B was refused");
            }
        }
        let Some(r) = self.mesa_sbio(
            proto::SBIO_CALIBRATION_INFO,
            &[],
            Some(proto::CALIBRATION_INFO_LEN),
            false,
        ) else {
            return self.mesa_end("SBIO 0x63 did not give the calibration's 0x1c-byte info");
        };
        let v = u32::from_le_bytes([r.data[0x10], r.data[0x11], r.data[0x12], r.data[0x13]]);
        vinfo!(
            self.dev,
            "[sep2] mesa: the calibration loaded ({:#x} bytes, FDR), its version {}\n",
            req.len(),
            v
        );
        true
    }

    /// run_mesa's steps 1-8, once; false after mesa_end. `again`: a reset after the bring-up, which sends 0x19 where
    /// the first sends 0x80 (resetSensor 0xfffffe0009af1cc0: the ID once per boot, 0x19 once the sensor's state is not
    /// 0; without it the SEP refuses the next key exchange 0x15, status 1, 2026-11-08 build 27).
    fn mesa_pass(&self, again: bool) -> bool {
        // 1. resetSensor's Reset(2) (ResetGated 0xfffffe000921a5fc → powerOnReset): off 10 ms, on 7 ms, the reset's event
        if mesa::power(false).is_err() || mesa::power(true).is_err() {
            return self.mesa_end("the power cycle failed");
        }
        let Some(s) = self.mesa_event("the reset's status", 0, 5, mesa::STEP_MS, true) else {
            return self.mesa_end("no reset event after the power cycle");
        };
        if !s.sane() || s.state() != mesa::STATE_IDLE || s.id() != mesa::SENSOR_ID {
            return self
                .mesa_end("the status after the reset is not a sane state 0 with the ID 0x3352");
        }
        if matches!(s.result(), 0x00 | 0x29 | 0x3d) || s.provision() != mesa::PROVISIONED {
            return self
                .mesa_end("the sensor is not provisioned as resetSensor wants it (a hard stop)");
        }
        if again {
            if self
                .mesa_sbio(proto::SBIO_SENSOR_RESET, &[], None, true)
                .is_none()
            {
                return self.mesa_end("SBIO 0x19 was not answered status 0");
            }
        } else if self
            .mesa_sbio(0x80, &mesa::SENSOR_ID.to_le_bytes(), None, true)
            .is_none()
        {
            return self.mesa_end("SBIO 0x80 was not answered status 0");
        }

        // 2. syncSensorIdentifiersWithSep (0xfffffe0009aefbb8): the serial number, unchecked as macOS leaves it
        if mesa::command(mesa::T_SERIAL).is_err() {
            return self.mesa_end("GetSerialNumber was not sent");
        }
        let Some(v) = self.mesa_read("GetSerialNumber's reply", &[mesa::SERIAL_REPLY]) else {
            return self.mesa_end("no serial number");
        };
        if self.mesa_sbio(0x17, &v[9..25], None, false).is_none() {
            return self.mesa_end("SBIO 0x17 was not answered status 0");
        }

        // 3. prepareSession → performKeyExchange(1) (0xfffffe0009af027c): the UID session's share both ways
        let Some(r) = self.mesa_sbio(0x15, &1u32.to_le_bytes(), Some(40), false) else {
            return self.mesa_end("SBIO 0x15 did not give a 40-byte share");
        };
        if mesa::send_plain(mesa::T_SHARE, &r.data).is_err() {
            return self.mesa_end("the share's frame was not sent");
        }
        let Some(v) = self.mesa_read("the key exchange's reply", &[mesa::SHARE_REPLY]) else {
            return self.mesa_end("no key exchange reply");
        };
        if self.mesa_sbio(0x16, &v[9..49], None, false).is_none() {
            return self.mesa_end("SBIO 0x16 was not answered status 0");
        }

        // 4. initializeSequenceCounter (0xfffffe0009af30ec)
        let Some(r) = self.mesa_sbio(0x42, &[], Some(64), false) else {
            return self.mesa_end("SBIO 0x42 did not give a 64-byte challenge");
        };
        if mesa::send_plain(mesa::T_SEQUENCE, &r.data).is_err() {
            return self.mesa_end("the challenge's frame was not sent");
        }
        let Some(v) = self.mesa_read("the sequence counter's reply", &[mesa::SEQUENCE_REPLY])
        else {
            return self.mesa_end("no sequence counter reply");
        };
        if self.mesa_sbio(0x18, &v[9..73], None, false).is_none() {
            return self.mesa_end("SBIO 0x18 was not answered status 0");
        }

        // 5. loadPatch (0xfffffe0009af26dc): the patch from the SEP, then to the sensor raw after SetupPatchEnable
        let Some(r) = self.sbio_transact(0x5f, &2u16.to_le_bytes(), false, 0x50_0000) else {
            return self.mesa_end("SBIO 0x5F's patch did not come");
        };
        if r.status != 0 || r.data.is_empty() {
            dev_err!(
                self.dev,
                "[sep2] mesa: SBIO 0x5F: status {:#x}, {:#x} bytes\n",
                r.status,
                r.data.len()
            );
            return self.mesa_end("SBIO 0x5F did not give a patch");
        }
        let h = sks::sha256(&r.data);
        vinfo!(
            self.dev,
            "[sep2] mesa: the patch: {:#x} bytes, sha256 {}\n",
            r.data.len(),
            Hex(&h[..8])
        );
        if mesa::command(mesa::T_SETUP_PATCH).is_err() {
            return self.mesa_end("SetupPatchEnable was not sent");
        }
        let Some(s) = self.mesa_event("SetupPatchEnable's status", 1, 5, mesa::STEP_MS, false)
        else {
            return self.mesa_end("no event after SetupPatchEnable");
        };
        if s.state() != mesa::STATE_IDLE {
            return self.mesa_end("SetupPatchEnable's event is not in state 0");
        }
        if let Err(e) = mesa::patch(&r.data) {
            dev_err!(self.dev, "[sep2] mesa: the patch's transfer: {:?}\n", e);
            return self.mesa_end("the patch was not sent");
        }
        // after the patch macOS reads nothing until the interrupt: the polls begin 20 ms on, every 20 ms
        let Some(s) = self.mesa_event("the patch's status", 20, 20, 2000, false) else {
            return self.mesa_end("no event after the patch");
        };
        if s.result() != mesa::RESULT_DONE {
            return self.mesa_end("the patch's event is not 0x29, patch load done");
        }
        vinfo!(
            self.dev,
            "[sep2] mesa: the patch is loaded, version {:#x}\n",
            s.patch_version()
        );

        // 6. applySensorParams(0) (0xfffffe0009aed900)
        for (op, data) in [(0x5d, &[0u8; 4][..]), (0x5c, &[0u8; 8][..])] {
            let Some(r) = self.sbio_query(op, data, false) else {
                return self.mesa_end("a parameter op was not answered");
            };
            if r.status != 0 {
                dev_err!(
                    self.dev,
                    "[sep2] mesa: {}: status {:#x} (0x12d: a restart)\n",
                    proto::sbio_name(op),
                    r.status
                );
                return self.mesa_end("a parameter op was refused");
            }
            if !self.mesa_param(op, &r.data) {
                return self.mesa_end("the sensor did not take a parameter frame");
            }
        }
        let Some(r) = self.sbio_query(0x6a, &[], false) else {
            return self.mesa_end("SBIO 0x6A was not answered");
        };
        if r.status != 0 {
            dev_err!(
                self.dev,
                "[sep2] mesa: SBIO 0x6A: status {:#x} (0x12d: a restart)\n",
                r.status
            );
            return self.mesa_end("SBIO 0x6A was refused");
        }
        if r.data.is_empty() {
            vinfo!(
                self.dev,
                "[sep2] mesa: SBIO 0x6A gave nothing: skipped, as macOS skips it\n"
            );
        } else if !self.mesa_param(0x6a, &r.data) {
            return self.mesa_end("the sensor did not take 0x6A's frame");
        }

        // 7. GetStatus, then getSensorModuleSerialNumberRaw (0xfffffe0009af1424)
        match mesa::status() {
            Ok(s) => self.mesa_log("GetStatus", &s),
            Err(_) => return self.mesa_end("GetStatus failed"),
        }
        let Some(r) = self.mesa_sbio(0x31, &[], Some(64), false) else {
            return self.mesa_end("SBIO 0x31 did not give a 64-byte challenge");
        };
        if mesa::send_encrypted(&r.data, 0x49, mesa::ENC_XFER, &[]).is_err() {
            return self.mesa_end("the module serial number's frame was not sent");
        }
        let Some(v) = self.mesa_read("the module serial number's reply", &[0x4b, 0x4f]) else {
            return self.mesa_end("no module serial number reply");
        };
        let n = v.len();
        if mesa::crc16(&v[..n - 2]) != u16::from_le_bytes([v[n - 2], v[n - 1]]) {
            return self
                .mesa_end("the module serial number's reply fails its CRC (macOS checks it)");
        }
        let Some(r) = self.mesa_sbio(0x32, &v[9..n - 2], Some(18), false) else {
            return self.mesa_end("SBIO 0x32 did not give 18 bytes");
        };
        drop(r);

        // 8. COMPLETE_INIT and the match policy
        if self.mesa_sbio(0x01, &[], None, true).is_none()
            || self.mesa_sbio(0x1f, &[], None, true).is_none()
        {
            return self.mesa_end("SBIO 0x01 or 0x1F was not answered status 0");
        }
        true
    }

    // --- the bring-up ---

    /// Sleeps up to `ms`, in slices, unless the driver is going away; false if it is.
    fn nap(&self, ms: u32) -> bool {
        let mut left = ms;
        while left > 0 {
            if self.closing.load(Relaxed) {
                return false;
            }
            let d = left.min(POLL_MS);
            time::delay::fsleep(time::Delta::from_millis(i64::from(d)));
            left -= d;
        }
        !self.closing.load(Relaxed)
    }

    /// Waits for the first discovery message, then for a quiet spell. Not for any message: what iBoot left in
    /// the SEP-to-AP FIFO arrives as the mailbox starts, before the registration is even sent.
    fn wait_discovery(&self) -> bool {
        let mut waited = 0;
        while self.state.lock().n_apps == 0 {
            if waited >= FIRST_RESPONSE_MS || !self.nap(POLL_MS) {
                return false;
            }
            waited += POLL_MS;
        }
        let mut last = self.rx_total();
        let mut quiet = 0;
        while quiet < QUIET_MS && waited < SETTLE_MAX_MS {
            if !self.nap(POLL_MS) {
                return false;
            }
            waited += POLL_MS;
            let now = self.rx_total();
            if now == last {
                quiet += POLL_MS;
            } else {
                last = now;
                quiet = 0;
            }
        }
        true
    }

    fn log_discovery(&self) {
        let st = self.state.lock();
        vinfo!(
            self.dev,
            "[sep2] discovery: {} endpoints in {} messages\n",
            st.n_apps,
            st.rx_total
        );
        for a in &st.apps[..st.n_apps] {
            vinfo!(
                self.dev,
                "[sep2]   endpoint {:#04x} '{}' sizes {:#010x}\n",
                a.ep,
                FourCc(a.name.unwrap_or(0)),
                a.sizes.unwrap_or(0)
            );
        }
    }

    /// The apps to enable must be where 14.8.3 had them, with its sizes; otherwise nothing is sent.
    fn check_apps(&self, apps: &[App]) -> bool {
        let st = self.state.lock();
        let mut ok = true;
        for &app in apps {
            match st.find(app.ep()) {
                Some(a) if a.name == Some(app.fourcc()) && a.sizes == Some(app.sizes_word()) => {}
                found => {
                    ok = false;
                    dev_err!(
                        self.dev,
                        "[sep2] {} is not as on macOS 14.8.3 (endpoint {:#04x}, sizes {:#010x}): found {}\n",
                        app.name(),
                        app.ep(),
                        app.sizes_word(),
                        match found {
                            Some(_) => "a different name or sizes there",
                            None => "nothing at that endpoint",
                        }
                    );
                }
            }
        }
        ok
    }

    /// A step's data: its constant, or its app's buffer address >> 12 (none without a buffer).
    fn step_data(&self, s: &Step) -> Option<u32> {
        let iova = match s.data {
            Data::Const(v) => return Some(v),
            Data::InAddr => self.ool_iova[app_index(s.app)?].0,
            Data::OutAddr => self.ool_iova[app_index(s.app)?].1,
        };
        if iova == 0 {
            return None;
        }
        u32::try_from(iova >> proto::UNIT_SHIFT).ok()
    }

    /// Sends one step and waits for its ack; false ends the sequence.
    fn run_step(&self, i: usize, total: usize, s: &Step) -> bool {
        let Some(data) = self.step_data(s) else {
            dev_err!(
                self.dev,
                "[sep2] step {}/{}: no buffer for {}\n",
                i,
                total,
                s.app.name()
            );
            return false;
        };
        let param = s.app.ep();
        let req = proto::Word::new(proto::EP_CONTROL, s.tag, s.op, param, data);
        let msg = req.msg();
        if !self.state.lock().ctl.arm(req) {
            return false;
        }
        vinfo!(
            self.dev,
            "[sep2] step {}/{} (sep-1.log:{}): {} {}\n",
            i,
            total,
            s.line,
            s.app.name(),
            op_name(s.op)
        );
        if self.send(msg, op_name(s.op)).is_err() {
            self.state.lock().ctl.disarm();
            dev_err!(
                self.dev,
                "[sep2] step {}/{}: the send failed; sequence stopped\n",
                i,
                total
            );
            return false;
        }

        let mut remaining = time::msecs_to_jiffies(proto::CONTROL_TIMEOUT_MS);
        let mut st = self.state.lock();
        let reply = loop {
            if let Some(r) = st.ctl.take() {
                break Some(r);
            }
            if remaining == 0 || self.closing.load(Relaxed) {
                break None;
            }
            remaining = match self.wq.wait_interruptible_timeout(&mut st, remaining) {
                CondVarTimeoutResult::Woken { jiffies } => jiffies,
                CondVarTimeoutResult::Signal { jiffies } => jiffies,
                CondVarTimeoutResult::Timeout => 0,
            };
        };
        st.ctl.disarm();
        drop(st);

        let Some(r) = reply else {
            dev_err!(
                self.dev,
                "[sep2] step {}/{}: no ack to tag {:#04x} op {:#04x} param {:#04x} within {} ms; sequence stopped, nothing more is sent\n",
                i,
                total,
                req.tag,
                req.op,
                req.param,
                proto::CONTROL_TIMEOUT_MS
            );
            self.check_panic("a control step");
            return false;
        };
        if r.op != proto::CONTROL_ACK || r.param != 0 {
            dev_err!(self.dev, "[sep2] step {}/{}: the reply is op {:#04x} param {:#04x}, not an ack; sequence stopped\n", i, total, r.op, r.param);
            return false;
        }
        if req.op == proto::OP_SECMODE {
            vinfo!(
                self.dev,
                "[sep2] step {}/{}: security mode {} (macOS 14.8.3 got 3)\n",
                i,
                total,
                r.data
            );
            return true;
        }
        if r.data != req.data {
            dev_err!(
                self.dev,
                "[sep2] step {}/{}: the ack echoes {:#010x}, not {:#010x}; sequence stopped\n",
                i,
                total,
                r.data,
                req.data
            );
            return false;
        }
        true
    }

    /// 32 random bits from the SEP (proto::OP_ENTROPY), one control request and its answer; None while another control
    /// request is in flight, on no answer, or when the SEP refuses (the status logged once by the caller).
    fn entropy(&self) -> core::result::Result<u32, u8> {
        let req = proto::Word::new(proto::EP_CONTROL, proto::TAG_OWN, proto::OP_ENTROPY, 0, 0);
        if self.closing.load(Relaxed) || !self.state.lock().ctl.arm(req) {
            return Err(0xff);
        }
        if self.send(req.msg(), "entropy").is_err() {
            self.state.lock().ctl.disarm();
            return Err(0xff);
        }
        let mut remaining = time::msecs_to_jiffies(proto::CONTROL_TIMEOUT_MS);
        let mut st = self.state.lock();
        let reply = loop {
            if let Some(r) = st.ctl.take() {
                break Some(r);
            }
            if remaining == 0 || self.closing.load(Relaxed) {
                break None;
            }
            remaining = match self.wq.wait_interruptible_timeout(&mut st, remaining) {
                CondVarTimeoutResult::Woken { jiffies } => jiffies,
                CondVarTimeoutResult::Signal { jiffies } => jiffies,
                CondVarTimeoutResult::Timeout => 0,
            };
        };
        st.ctl.disarm();
        drop(st);
        match reply {
            Some(r) if r.param == 0 => Ok(r.data),
            Some(r) => Err(r.param),
            None => {
                self.check_panic("a control request");
                Err(0xff)
            }
        }
    }

    /// Sealing for other kernel code (seal.c, trusted keys), once the bring-up is done: the authenticator's wrap, in
    /// class dku on the kept bag or the user's session.
    fn seal_start(&self) {
        let ctx = core::ptr::from_ref(self)
            .cast_mut()
            .cast::<core::ffi::c_void>();
        // SAFETY: the SepData lives until remove(), which unregisters first.
        unsafe { seal_ffi::apple_sep_seal_register(ctx, seal_call) };
    }

    /// The hwrng, once the bring-up is done: registered only when the SEP answers the request with words that are
    /// not all zero and not all the same (an older sepOS may answer zeros).
    fn rng_start(&self) {
        let mut w = [0u32; 4];
        for x in w.iter_mut() {
            match self.entropy() {
                Ok(v) => *x = v,
                Err(e) => {
                    dev_info!(
                        self.dev,
                        "[sep2] rng: the SEP gave no entropy (status {:#x}): no hwrng\n",
                        e
                    );
                    return;
                }
            }
        }
        if w.iter().all(|&x| x == w[0]) {
            dev_info!(
                self.dev,
                "[sep2] rng: the SEP's entropy words are all the same: no hwrng\n"
            );
            return;
        }
        let ctx = core::ptr::from_ref(self)
            .cast_mut()
            .cast::<core::ffi::c_void>();
        // SAFETY: the device lives until remove(), which unregisters the hwrng, and with it its reads, before the
        // SepData goes.
        let r = unsafe { rng_ffi::apple_sep_rng_create(self.dev.as_raw().cast(), ctx, rng_read) };
        if r.is_null() || (r as isize) < 0 && (r as isize) >= -4095 {
            dev_err!(
                self.dev,
                "[sep2] rng: the hwrng was not registered ({})\n",
                r as isize
            );
            return;
        }
        self.rng_dev.store(r, CR);
        dev_info!(
            self.dev,
            "[sep2] rng: the SEP's entropy is a hwrng (apple-sep)\n"
        );
    }

    fn run_steps(&self, name: &str, steps: &[Step]) -> bool {
        for (i, s) in steps.iter().enumerate() {
            if !self.run_step(i + 1, steps.len(), s) {
                dev_err!(self.dev, "[sep2] {}: stopped at step {}\n", name, i + 1);
                return false;
            }
        }
        vinfo!(
            self.dev,
            "[sep2] {}: all {} steps acked\n",
            name,
            steps.len()
        );
        true
    }

    /// The bring-up in macOS's order; false where it stopped (logged).
    fn bring_apps_up(&self) -> bool {
        if !self.check_apps(&ALL_APPS) {
            dev_err!(
                self.dev,
                "[sep2] the discovery differs from macOS's: nothing more is sent\n"
            );
            return false;
        }
        if !self.run_steps("hdcp, xarm, security mode", &proto::STEPS_HDCP_XARM)
            || !self.run_hdcp()
            || !self.run_steps("stac", &proto::STEPS_STAC)
            || !self.run_stac_power()
        {
            return false;
        }
        self.open_xart();
        if !self.run_sks() {
            return false;
        }
        self.keys_early();
        self.run_sbio() && self.run_mesa()
    }

    fn bringup(&self) {
        vinfo!(self.dev, "[sep2] the bring-up: waiting for the discovery\n");
        if !self.wait_discovery() {
            dev_err!(
                self.dev,
                "[sep2] no answer to the registration within {} ms (m1n1 older than r73, or an earlier registration this boot): nothing more is sent\n",
                FIRST_RESPONSE_MS
            );
            self.bio_settle(false);
            // SAFETY: no argument; sealing's callers stop waiting.
            unsafe { seal_ffi::apple_sep_seal_unregister() };
            self.summary();
            return;
        }
        self.log_discovery();

        let ok = self.bring_apps_up();
        self.bio_settle(ok);
        if ok {
            dev_info!(self.dev, "[sep2] bio: /dev/apple-sep-bio is ready\n");
            self.rng_start();
            self.seal_start();
        } else {
            // SAFETY: no argument; sealing's callers stop waiting for a bring-up that stopped.
            unsafe { seal_ffi::apple_sep_seal_unregister() };
            dev_err!(
                self.dev,
                "[sep2] the bring-up STOPPED; Touch ID is not available this boot\n"
            );
        }
        vinfo!(
            self.dev,
            "[sep2] the bring-up {}; watching for {} ms\n",
            if ok { "done" } else { "STOPPED" },
            WATCH_MS
        );
        if self.nap(WATCH_MS) {
            self.summary();
        }
    }

    /// The bring-up's end for bio.rs's WAIT, ready or stopped. Set under `state`'s lock, which WAIT holds from its
    /// check until it sleeps, so its wake is not lost.
    fn bio_settle(&self, ready: bool) {
        let st = self.state.lock();
        if ready {
            self.bio_ready.store(true, Relaxed);
        } else {
            self.bio_stopped.store(true, Relaxed);
        }
        drop(st);
        self.wq.notify_all();
    }

    fn summary(&self) {
        let rx = self.rx_total();
        vinfo!(
            self.dev,
            "[sep2] summary: {} sent, {} received ({} dropped), {} xART requests held, {} written to the disk\n",
            self.tx_count.load(Relaxed),
            rx,
            self.rx.lost(),
            self.xarm_held.load(Relaxed),
            self.xarm_written.load(Relaxed)
        );
        {
            let x = self.xart.lock();
            vinfo!(
                self.dev,
                "[sep2] xART: the store holds {} records, revision {:#x}\n",
                x.used(),
                x.rev()
            );
        }
        let (k, b) = {
            let st = self.state.lock();
            vinfo!(
                self.dev,
                "[sep2] xART: {} replies sent; the service {}; {} requests held now ({} past the list)\n",
                self.xarm_served.load(Relaxed),
                match (st.serving, st.stopped) {
                    (false, _) => "never opened",
                    (true, None) => "open",
                    (true, Some(_)) => "opened, then stopped",
                },
                st.n_held,
                st.held_lost
            );
            if let Some(why) = st.stopped {
                vinfo!(self.dev, "[sep2] xART: it stopped at {}\n", why);
            }
            (st.sks, st.sbio)
        };
        vinfo!(
            self.dev,
            "[sep2] keystore: {} requests sent, {} replies (digests: {} good, {} bad), {} stray replies, {} of the SEP's own messages (not answered); the start-up: {}\n",
            k.sent,
            k.replies,
            k.digest_good,
            k.digest_bad,
            k.stray,
            k.sep_msgs,
            k.outcome.unwrap_or("never began")
        );
        vinfo!(
            self.dev,
            "[sep2] identity: {}\n",
            k.identity.unwrap_or("none unlocked yet")
        );
        vinfo!(
            self.dev,
            "[sep2] sbio: {} transactions, {} replies ({} refused), {} of the SEP's own messages (not answered); {}; scrd: {}\n",
            b.sent,
            b.replies,
            b.refused,
            b.sep_msgs,
            b.outcome.unwrap_or("never began"),
            b.scrd.unwrap_or("never sent")
        );
        vinfo!(
            self.dev,
            "[sep2] mesa: {}\n",
            b.mesa.unwrap_or("never began")
        );
        let b = self.bufs.lock();
        for app in BUF_APPS {
            let Some(i) = app_index(app) else { continue };
            if let Some(p) = &b.ool[i] {
                let (ni, fi) = nonzero(&p.inbound, 0, app.ool_size());
                let (no, fo) = nonzero(&p.outbound, 0, app.ool_size());
                vinfo!(
                    self.dev,
                    "[sep2] {} buffers: in {} nonzero bytes (first at {:#x}), out {} (first at {:#x})\n",
                    app.name(),
                    ni,
                    fi.unwrap_or(0),
                    no,
                    fo.unwrap_or(0)
                );
            }
        }
        if let Some(s) = &b.shmem {
            // Byte 0 is the SEP's boot stage, a panic above 0x1f (macOS's isPanicked, getBootStage), with its text
            // after it; a stage alone is not one.
            let (n, first) = nonzero(s, shmem::CINP_OFFSET, shmem::CINP_LEN);
            let (rest, _) = nonzero(s, shmem::CINP_OFFSET + 1, shmem::CINP_LEN - 1);
            // SAFETY: as in nonzero().
            let stage = unsafe { s.as_ref()[shmem::CINP_OFFSET] };
            if stage <= 0x1f && rest == 0 {
                vinfo!(
                    self.dev,
                    "[sep2] CINP, the SEP's panic channel: boot stage {}, no panic\n",
                    stage
                );
            } else if let Some(first) = first {
                dev_warn!(
                    self.dev,
                    "[sep2] CINP, the SEP's panic channel: {} (byte 0 {:#x}), {} nonzero bytes from {:#x}:\n",
                    if stage > 0x1f { "a panic" } else { "text after a boot stage" },
                    stage,
                    n,
                    first
                );
                // SAFETY: as in nonzero().
                let s = unsafe {
                    &s.as_ref()[shmem::CINP_OFFSET..shmem::CINP_OFFSET + shmem::CINP_LEN]
                };
                let start = first & !0x7f;
                // The first 32 bytes from the first nonzero one in hex: a length word or a state
                // byte would not show as text.
                let mut h = [0u8; 96];
                for (i, &c) in s[first..].iter().take(32).enumerate() {
                    let x = b"0123456789abcdef";
                    h[3 * i] = x[(c >> 4) as usize];
                    h[3 * i + 1] = x[(c & 15) as usize];
                    h[3 * i + 2] = b' ';
                }
                let n_hex = 3 * core::cmp::min(32, s.len() - first);
                dev_warn!(
                    self.dev,
                    "[sep2] CINP +{:#x}: {}\n",
                    first,
                    core::str::from_utf8(&h[..n_hex]).unwrap_or("?")
                );
                for line in s[start..].chunks(128).take(8) {
                    let mut t = [b'.'; 128];
                    for (d, &c) in t.iter_mut().zip(line) {
                        if c.is_ascii_graphic() || c == b' ' {
                            *d = c;
                        }
                    }
                    let t = core::str::from_utf8(&t[..line.len()]).unwrap_or("?");
                    dev_warn!(self.dev, "[sep2] CINP | {}\n", t);
                }
            } else {
                vinfo!(
                    self.dev,
                    "[sep2] CINP, the SEP's panic channel, is still zero\n"
                );
            }
        }
    }

    fn remove(&self) {
        // while the SEP still answers: the authenticator's ACM contexts deleted
        if let Some(auth) = Option::as_mut(&mut *self.fido.lock()) {
            auth.forget(self);
        }
        self.closing.store(true, Relaxed);
        mesa::irq_kick();
        self.wq.notify_all();
        // under `fido_tx`, so no send is under way when the device goes
        let f = {
            let _tx = self.fido_tx.lock();
            self.fido_dev.swap(core::ptr::null_mut(), CR)
        };
        // SAFETY: no argument; after it no caller reaches seal_call.
        unsafe { seal_ffi::apple_sep_seal_unregister() };
        let r = self.rng_dev.swap(core::ptr::null_mut(), CR);
        if !r.is_null() {
            // SAFETY: `r` is the hwrng apple_sep_rng_create made, destroyed once; its reads end with it.
            unsafe { rng_ffi::apple_sep_rng_destroy(r) };
        }
        if !f.is_null() {
            // SAFETY: `f` is the device apple_sep_fido_create made, destroyed once; its callbacks end with it.
            unsafe { fido::ffi::apple_sep_fido_destroy(f) };
        }
        // no new open, then the operation in flight ends (its waits see `closing`); the Service's Arc goes with it
        let service = self.service.lock().take();
        drop(service);
        drop(self.bio_op.lock());
        *self.mbox.lock() = None;
        let mut b = self.bufs.lock();
        if self.shm_given.load(Relaxed) {
            // The SEP holds these addresses until the next reset: never free them.
            if let Some(s) = b.shmem.take() {
                core::mem::forget(s);
            }
            for slot in b.ool.iter_mut() {
                if let Some(p) = slot.take() {
                    core::mem::forget(p);
                }
            }
            dev_warn!(self.dev, "[sep2] unbound after the registration: its buffers stay allocated; do not remove the SEP DART before a reboot\n");
        }
    }
}

impl MailCallback for SepData {
    type Data = Arc<SepData>;

    // Called in the mailbox's hard IRQ: the message goes into the ring and the work logs it.
    fn recv_message(data: <Self::Data as ForeignOwnable>::Borrowed<'_>, msg: Message) {
        if data.closing.load(Relaxed) {
            return;
        }
        let _ = data.rx.put(msg);
        let this: Arc<SepData> = data.into();
        let _ = workqueue::system_percpu().enqueue::<Arc<SepData>, 0>(this);
    }
}

impl WorkItem<0> for SepData {
    type Pointer = Arc<SepData>;

    fn run(this: Arc<SepData>) {
        if this.closing.load(Relaxed) {
            return;
        }
        this.drain();
    }
}

impl WorkItem<1> for SepData {
    type Pointer = Arc<SepData>;

    fn run(this: Arc<SepData>) {
        if this.closing.load(Relaxed) {
            return;
        }
        this.bringup();
    }
}

impl WorkItem<2> for SepData {
    type Pointer = Arc<SepData>;

    fn run(this: Arc<SepData>) {
        // a request parked behind the one run is run next
        while !this.closing.load(Relaxed) && this.fido_run() {}
    }
}

struct SepDriver(Arc<SepData>);

kernel::of_device_table!(OF_TABLE, (), [(of::DeviceId::new(c"apple,t6031-sep"), ())]);

impl platform::Driver for SepDriver {
    type IdInfo = ();
    type Data<'bound> = SepDriver;

    const OF_ID_TABLE: Option<of::IdTable<()>> = Some(&OF_TABLE);
    const HAS_SHUTDOWN: bool = true;

    fn shutdown<'bound>(
        _dev: &'bound platform::Device<device::Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) {
        this.0.shutdown_sleep();
    }

    // A suspend to RAM (sleep.rs): the DART let go before its own suspend, the SEP asleep in the late suspend, both back
    // in the resume, after the DART's own.
    const HAS_SUSPEND: bool = true;
    const HAS_RESUME: bool = true;
    const HAS_SLEEP_LATE: bool = true;

    fn suspend<'bound>(
        _pdev: &'bound platform::Device<device::Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        // SAFETY: a read of the PM core's state.
        if unsafe { bindings::apple_s2ram_entering() } {
            this.0.dart_release();
        }
        Ok(())
    }

    fn suspend_late<'bound>(
        _pdev: &'bound platform::Device<device::Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        // SAFETY: a read of the PM core's state.
        if !unsafe { bindings::apple_s2ram_entering() } {
            return Ok(());
        }
        this.0.sep_sleep()?;
        // SAFETY: takes no pointer; the SEP is asleep, as it says.
        unsafe { bindings::apple_s2ram_stopped(bindings::apple_s2ram_block_APPLE_S2RAM_SEP) };
        Ok(())
    }

    fn resume_early<'bound>(
        _pdev: &'bound platform::Device<device::Core<'_>>,
        _this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        Ok(())
    }

    fn resume<'bound>(
        _pdev: &'bound platform::Device<device::Core<'_>>,
        this: Pin<&Self::Data<'bound>>,
    ) -> Result {
        SepData::sep_wake(&this.0);
        Ok(())
    }

    fn probe<'bound>(
        pdev: &'bound platform::Device<device::Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        let dev: &device::Device<device::Core<'_>> = pdev.as_ref();
        VERBOSE.store(
            module_parameters::verbose.value() != 0,
            core::sync::atomic::Ordering::Relaxed,
        );
        if !machine_is_t6034() {
            dev_err!(
                dev,
                "[sep2] not a t6034: this driver is for the M3 Max's warm SEP only\n"
            );
            return Err(ENODEV);
        }
        if REGISTERED.load(Relaxed) {
            dev_err!(dev, "[sep2] the registration was already sent this boot (one-shot per reset): reboot to attach again; not probing\n");
            return Err(EBUSY);
        }
        // the store is on the internal disk, which may come up after this probe
        disk::wait(dev).inspect_err(|e| {
            if *e == EPROBE_DEFER {
                vinfo!(
                    dev,
                    "[sep2] the iBoot System Container is not up yet: attaching when it comes\n"
                );
            }
        })?;

        // The SEP DART's window starts above 4 GiB (0x100_0000_4000).
        // SAFETY: probe has not allocated DMA memory for this device yet.
        unsafe { pdev.dma_set_mask_and_coherent(dma::DmaMask::new::<42>())? };

        let data = SepData::new(pdev)?;
        if module_parameters::fido.value() != 0 {
            sks::KEYS_ARMED.store(true, core::sync::atomic::Ordering::Relaxed);
        }
        *data.mbox.lock() = Some(Mailbox::new_byname(dev, c"mbox", data.clone())?);
        // the node from probe, so a client started before the bring-up ends finds it and WAITs (bio.rs)
        match bio::Service::new(data.clone()) {
            Ok(svc) => *data.service.lock() = Some(svc),
            Err(e) => {
                *data.mbox.lock() = None;
                dev_err!(
                    dev,
                    "[sep2] bio: /dev/apple-sep-bio not registered ({:?}); not probing\n",
                    e
                );
                return Err(e);
            }
        }

        // The last fallible step: from here, teardown goes through remove(), which keeps the buffers.
        match data.register() {
            Ok(()) => {
                let _ = workqueue::system_long().enqueue::<Arc<SepData>, 1>(data.clone());
            }
            Err(e) => dev_err!(
                dev,
                "[sep2] registration not sent ({:?}); nothing more is sent\n",
                e
            ),
        }
        Ok(SepDriver(data))
    }
}

impl Drop for SepDriver {
    fn drop(&mut self) {
        self.0.remove();
    }
}

module_platform_driver! {
    type: SepDriver,
    name: "apple_sep",
    description: "Apple SEP: Touch ID (/dev/apple-sep-bio), the FIDO2 authenticator, the hwrng and sealing",
    license: "GPL",
    params: {
        verbose: u32 {
            default: 0,
            description: "Detailed logging: every message, SBIO transaction and the sensor's status (1)",
        },
        fido_bind: u32 {
            default: 1,
            description: "The authenticator's hmac-secret after a user verification from a key the SEP uses only with the match's credential: 1 a dku key on the bag (default), 2 an aku key on the session, 0 off; a credential keeps what it was made with",
        },
        token_lifetime: u32 {
            default: 172800,
            description: "Touch ID's matches (fprintd's, the authenticator's user verification) need the user's password accepted since the boot, and again after this many seconds with neither a password nor a match, as macOS's 48 h (0: no such rule)",
        },
        lab_tests: u32 {
            default: 0,
            description: "Lets root run /dev/apple-sep-bio's tests (1): PANIC_TEST, the SEP asked to panic for its report in /sys/class/devcoredump, and SLEEP_TEST, the shutdown's SLEEP at runtime, each ending the SEP until a reboot (0, the default: refused)",
        },
        fido: u32 {
            default: 1,
            description: "The FIDO2 authenticator, its keys in the SEP and user presence by a Touch ID touch (1, the default; 0 off)",
        },
    },
}

/// [tr] The `lab_tests` parameter itself.
pub(crate) fn lab_value() -> u32 {
    module_parameters::lab_tests.value()
}

/// Whether `/dev/apple-sep-bio`'s tests may run (the `lab_tests` parameter, set at boot).
fn lab_tests() -> bool {
    module_parameters::lab_tests.value() == 1
}

/// The authenticator's plain atomics (its HID device, its handle).
const CR: core::sync::atomic::Ordering = core::sync::atomic::Ordering::Relaxed;

/// Where the authenticator's resident credentials are kept (rk.rs): a directory the package makes (root, 0700), and
/// the two files in it.
const STORE_DIR: &core::ffi::CStr = c"/var/lib/apple-sep";
const STORE_FILES: [&core::ffi::CStr; 2] = [
    c"/var/lib/apple-sep/fido-store.0",
    c"/var/lib/apple-sep/fido-store.1",
];

mod store_ffi {
    use kernel::ffi::c_char;
    extern "C" {
        pub(crate) fn apple_sep_store_dir(dir: *const c_char) -> i32;
        pub(crate) fn apple_sep_store_size(path: *const c_char) -> i64;
        pub(crate) fn apple_sep_store_read(path: *const c_char, buf: *mut u8, max: usize) -> isize;
        pub(crate) fn apple_sep_store_write(
            dir: *const c_char,
            path: *const c_char,
            buf: *const u8,
            len: usize,
        ) -> i32;
    }
}

mod seal_ffi {
    use core::ffi::c_void;
    pub(crate) type Call = unsafe extern "C" fn(
        ctx: *mut c_void,
        wrap: bool,
        input: *const u8,
        len: usize,
        out: *mut u8,
        room: usize,
    ) -> i32;
    extern "C" {
        pub(crate) fn apple_sep_seal_register(ctx: *mut c_void, call: Call);
        pub(crate) fn apple_sep_seal_unregister();
    }
}

/// seal.c's call: `len` bytes wrapped by the key store (kc_wrap, class dku) or unwrapped, into `out`; the length, or
/// -ENODEV with no key bag loaded yet (the authenticator's handle), -EIO when the SEP refuses, -ENOSPC.
///
/// # Safety
///
/// `ctx` is the pointer seal_start registered; `input` is valid for `len` bytes and `out` for `room`.
unsafe extern "C" fn seal_call(
    ctx: *mut core::ffi::c_void,
    wrap: bool,
    input: *const u8,
    len: usize,
    out: *mut u8,
    room: usize,
) -> i32 {
    use fido::Keys;
    // SAFETY: `ctx` is the SepData seal_start gave, the Arc's `as_ptr`, registered until remove(); `input` holds `len`
    // bytes and `out` `room`.
    let (d, i, o) = unsafe {
        (
            kernel::sync::ArcBorrow::<SepData>::from_raw(ctx.cast::<SepData>()),
            core::slice::from_raw_parts(input, len),
            core::slice::from_raw_parts_mut(out, room),
        )
    };
    if d.closing.load(Relaxed) || d.fido_handle.load(CR) == 0 {
        return ENODEV.to_errno();
    }
    let Some(mut v) = (if wrap { d.seal(i) } else { d.unseal(i) }) else {
        return EIO.to_errno();
    };
    let n = v.len();
    let r = if n > room {
        ENOSPC.to_errno()
    } else {
        o[..n].copy_from_slice(&v);
        n as i32
    };
    v.iter_mut().for_each(|b| *b = 0);
    r
}

mod rng_ffi {
    use core::ffi::c_void;
    pub(crate) type Read = unsafe extern "C" fn(ctx: *mut c_void, buf: *mut u8, max: usize) -> i32;
    extern "C" {
        pub(crate) fn apple_sep_rng_create(
            parent: *mut c_void,
            ctx: *mut c_void,
            read: Read,
        ) -> *mut c_void;
        pub(crate) fn apple_sep_rng_destroy(r: *mut c_void);
    }
}

/// rng.c's read: up to `max` bytes of the SEP's entropy, 4 a request and at most 32 a call; the count, or 0 when the
/// SEP gave none now (a control request in flight, or the driver going away).
///
/// # Safety
///
/// `ctx` is the pointer rng_start registered; `buf` is valid for `max` bytes.
unsafe extern "C" fn rng_read(ctx: *mut core::ffi::c_void, buf: *mut u8, max: usize) -> i32 {
    // SAFETY: `ctx` is the SepData rng_start gave, the Arc's `as_ptr`, which outlives the hwrng (remove() unregisters
    // it first); `buf` holds `max` bytes.
    let (d, out) = unsafe {
        (
            kernel::sync::ArcBorrow::<SepData>::from_raw(ctx.cast::<SepData>()),
            core::slice::from_raw_parts_mut(buf, max.min(32)),
        )
    };
    let mut n = 0;
    for chunk in out.chunks_exact_mut(4) {
        let Ok(v) = d.entropy() else { break };
        chunk.copy_from_slice(&v.to_ne_bytes());
        n += 4;
    }
    n
}

/// fido.c's callback: one packet from hidraw's writer.
///
/// # Safety
///
/// `ctx` is the pointer fido_start registered; `pkt` is valid for 64 bytes.
unsafe extern "C" fn fido_rx(ctx: *mut core::ffi::c_void, pkt: *const u8) {
    // SAFETY: `ctx` is the SepData fido_start gave, which lives only in an Arc (SepData::new), so it is that Arc's
    // `as_ptr`; the Arc outlives the HID device, which remove() destroys before the driver's reference goes. `pkt`
    // is 64 bytes.
    let (d, p) = unsafe {
        (
            kernel::sync::ArcBorrow::<SepData>::from_raw(ctx.cast::<SepData>()),
            &*pkt.cast::<[u8; 64]>(),
        )
    };
    if !d.closing.load(Relaxed) {
        SepData::fido_packet(&d.into(), p);
    }
}

/// fido.c's callback: hidraw's last reader closed the device. A request that client left waiting for the touch or
/// the finger has no one to answer, and would keep every other client's channel busy until its timeout (libfido2
/// then opens the device as U2F only): it is cancelled, as a CTAPHID CANCEL on its channel would, and marked an
/// orphan. It ends at the presence wait's next slice and then turns the sensor off; a request of the next client
/// meanwhile is parked and run after it (fido_packet, fido_run). Nothing here waits: hidraw calls this under its
/// global `minors_rwsem`, which every hidraw device's open, write and ioctl take.
///
/// # Safety
///
/// `ctx` is the pointer fido_start registered.
unsafe extern "C" fn fido_closed(ctx: *mut core::ffi::c_void) {
    // SAFETY: as fido_rx's: `ctx` is the SepData's Arc pointer, which outlives the HID device.
    let d = unsafe { kernel::sync::ArcBorrow::<SepData>::from_raw(ctx.cast::<SepData>()) };
    if let Some(hid) = Option::as_mut(&mut *d.fido_hid.lock()) {
        hid.closed();
    }
    let mut r = d.fido_req.lock();
    // a parked request's client was a reader too: no one to answer it either
    r.parked = None;
    if d.fido_busy.load(CR) != 0 {
        r.orphan = true;
        d.fido_cancel.store(true, CR);
        drop(r);
        mesa::irq_kick();
    }
}

/// A ref key's type for `alg` (CTK's `-[TKLocalSEPRefKey _initWithKeyType:…]`, rda CTK 0x19fd00e74): 4 P-256, 3
/// Ed25519.
fn ref_key_type(alg: fido::Alg) -> u8 {
    match alg {
        fido::Alg::Es256 => 4,
        fido::Alg::EdDsa => 3,
    }
}

impl fido::Keys for SepData {
    fn key_create(&self, alg: fido::Alg) -> Option<(KVec<u8>, fido::Public)> {
        use sks::DerVal::{Int, Utf8};
        let blob = self.key_op(
            "fido create",
            sks::der_dict(&[
                (b"bc", Int(0xb)),
                (b"kt", Int(ref_key_type(alg))),
                (b"o", Utf8(b"oc")),
            ]),
        )?;
        let public = fido::Keys::key_public(self, &blob).filter(|p| p.alg() == alg);
        if public.is_none() {
            dev_err!(
                self.dev,
                "[sep2] fido: a new ref key's public half is not its type's\n"
            );
        }
        Some((blob, public?))
    }

    fn key_sign(&self, blob: &[u8], data: &[u8]) -> Option<KVec<u8>> {
        use sks::DerVal::{Octets, Raw, Utf8};
        let out = self.key_op(
            "fido sign",
            sks::der_dict(&[
                (b"d", Octets(data)),
                (b"o", Utf8(b"osgn")),
                (b"rk", Raw(blob)),
            ]),
        )?;
        let sig = match sks::der_next(&out) {
            Some((0x04, v, _)) => v,
            _ => &out[..],
        };
        let mut v = KVec::new();
        v.extend_from_slice(sig, GFP_KERNEL).ok()?;
        Some(v)
    }

    fn key_ecdh(&self, blob: &[u8], peer: &[u8; 65]) -> Option<[u8; 32]> {
        use sks::DerVal::{Octets, Raw, Utf8};
        let mut out = self.key_op(
            "fido ecdh",
            sks::der_dict(&[
                (b"o", Utf8(b"ock")),
                (b"pub", Octets(peer)),
                (b"rk", Raw(blob)),
            ]),
        )?;
        let r = match sks::der_next(&out) {
            Some((0x04, v, _)) if v.len() == 32 => {
                let mut x = [0u8; 32];
                x.copy_from_slice(v);
                Some(x)
            }
            _ => None,
        };
        out.iter_mut().for_each(|b| *b = 0);
        r
    }

    fn seal(&self, data: &[u8]) -> Option<KVec<u8>> {
        let h = self.fido_handle.load(CR);
        let img = self.key_call("fido seal", sks::CMD_KC_WRAP, sks::kc_wrap(h, 0xb, data))?;
        let (w, _) = sks::parse_kc_wrap(self.reply_body(sks::CMD_KC_WRAP, &img))?;
        let mut v = KVec::new();
        v.extend_from_slice(w, GFP_KERNEL).ok()?;
        Some(v)
    }

    fn unseal(&self, blob: &[u8]) -> Option<KVec<u8>> {
        let h = self.fido_handle.load(CR);
        let mut img = self.key_call(
            "fido unseal",
            sks::CMD_KC_UNWRAP,
            sks::kc_unwrap(h, 0xb, blob),
        )?;
        let r = sks::parse_kc_unwrap(self.reply_body(sks::CMD_KC_UNWRAP, &img)).and_then(
            |(d, _, _)| {
                let mut v = KVec::new();
                v.extend_from_slice(d, GFP_KERNEL).ok()?;
                Some(v)
            },
        );
        img.iter_mut().for_each(|b| *b = 0);
        r
    }

    /// A touch on the Touch ID sensor within 30 s (bio::presence), CTAPHID's keepalive sent while it waits.
    fn presence(&self) -> core::result::Result<(), u8> {
        match bio::presence(self, 30_000, &mut || self.fido_keepalive()) {
            bio::Presence::Touch => Ok(()),
            bio::Presence::Timeout => Err(fido::ERR_USER_ACTION_TIMEOUT),
            bio::Presence::Cancelled | bio::Presence::Interrupted => {
                Err(fido::ERR_KEEPALIVE_CANCEL)
            }
            bio::Presence::Failed => Err(fido::ERR_OPERATION_DENIED),
        }
    }

    fn key_create_uv(&self, sign: Option<fido::Alg>) -> Option<(KVec<u8>, fido::Public)> {
        use sks::DerVal::{Bool, Int, Raw, Utf8};
        // ed, a raw SET as libaks sends it: {acl: {ock: {cbio: TRUE}, odel: TRUE}}, or osgn for a signing key; the SEP
        // answers -8 to the operation with no biometric credential in the request's ACM context, and -19 once ed is
        // changed in the blob
        let cbio = sks::der_dict(&[(b"cbio", Bool(true))]).ok()?;
        let acl = if sign.is_some() {
            sks::der_dict(&[(b"odel", Bool(true)), (b"osgn", Raw(&cbio))]).ok()?
        } else {
            sks::der_dict(&[(b"ock", Raw(&cbio)), (b"odel", Bool(true))]).ok()?
        };
        let ed = sks::der_dict(&[(b"acl", Raw(&acl))]).ok()?;
        let (h, class) = self.uv_key_place();
        let alg = sign.unwrap_or(fido::Alg::Es256);
        let blob = self.key_op_on(
            h,
            "fido create, bound",
            sks::der_dict(&[
                (b"bc", Int(class)),
                (b"ed", Raw(&ed)),
                (b"kt", Int(ref_key_type(alg))),
                (b"o", Utf8(b"oc")),
            ]),
        )?;
        let public = fido::Keys::key_public(self, &blob).filter(|p| p.alg() == alg)?;
        Some((blob, public))
    }

    fn key_sign_uv(&self, blob: &[u8], data: &[u8], acm: &[u8; 16]) -> Option<KVec<u8>> {
        use sks::DerVal::{Octets, Raw, Utf8};
        let (h, _) = self.uv_key_place();
        let out = self.key_op_on(
            h,
            "fido sign, bound",
            sks::der_dict(&[
                (b"acmh", Octets(acm)),
                (b"d", Octets(data)),
                (b"o", Utf8(b"osgn")),
                (b"rk", Raw(blob)),
            ]),
        )?;
        let sig = match sks::der_next(&out) {
            Some((0x04, v, _)) => v,
            _ => &out[..],
        };
        let mut v = KVec::new();
        v.extend_from_slice(sig, GFP_KERNEL).ok()?;
        Some(v)
    }

    fn key_ecdh_uv(&self, blob: &[u8], peer: &[u8; 65], acm: &[u8; 16]) -> Option<[u8; 32]> {
        use sks::DerVal::{Octets, Raw, Utf8};
        let (h, _) = self.uv_key_place();
        let mut out = self.key_op_on(
            h,
            "fido ecdh, bound",
            sks::der_dict(&[
                (b"acmh", Octets(acm)),
                (b"o", Utf8(b"ock")),
                (b"pub", Octets(peer)),
                (b"rk", Raw(blob)),
            ]),
        )?;
        let r = match sks::der_next(&out) {
            Some((0x04, v, _)) if v.len() == 32 => {
                let mut x = [0u8; 32];
                x.copy_from_slice(v);
                Some(x)
            }
            _ => None,
        };
        out.iter_mut().for_each(|b| *b = 0);
        r
    }

    fn uv_bind(&self) -> bool {
        module_parameters::fido_bind.value() & 3 != 0
    }

    fn uv_end(&self, acm: &[u8; 16]) {
        SepData::uv_end(self, acm);
    }

    fn verify(&self, bound: bool) -> core::result::Result<Option<[u8; 16]>, u8> {
        match bio::verify(self, 30_000, &mut || self.fido_keepalive(), bound) {
            bio::Verify::Matched(acm) => Ok(acm),
            bio::Verify::NoMatch => Err(fido::ERR_UV_INVALID),
            bio::Verify::LockedOut => Err(fido::ERR_UV_BLOCKED),
            bio::Verify::Unavailable => Err(fido::ERR_UNSUPPORTED_OPTION),
            bio::Verify::Timeout => Err(fido::ERR_USER_ACTION_TIMEOUT),
            bio::Verify::Cancelled => Err(fido::ERR_KEEPALIVE_CANCEL),
            bio::Verify::Failed => Err(fido::ERR_OPERATION_DENIED),
        }
    }

    fn uv_ready(&self) -> bool {
        bio::verify_ready(self)
    }

    fn uv_retries(&self) -> u32 {
        bio::uv_retries(self)
    }

    fn random(&self, buf: &mut [u8]) {
        // SAFETY: get_random_bytes writes `len` bytes at `buf`.
        unsafe { bindings::get_random_bytes(buf.as_mut_ptr().cast(), buf.len()) };
    }

    /// By the blob's key type: 3 an Ed25519 key's 32 bytes, as they are (libaks's `aks_ref_key_get_public_key`,
    /// rda AppleKeyStore 0xfffffe0009d8ec14); 4, or none given, a P-256 point (X9.63).
    fn key_public(&self, blob: &[u8]) -> Option<fido::Public> {
        let (_, _, rk) = sks::der_get(blob, b"rk")?;
        let (t, public, _) = sks::der_get(rk, b"pub")?;
        let kt = sks::der_get(rk, b"kt").map(|(_, v, _)| v);
        if t != 0x04 {
            return None;
        }
        match kt {
            Some([3]) => Some(fido::Public::Ed25519(public.try_into().ok()?)),
            None | Some([4]) if public.len() == 65 && public[0] == 4 => {
                Some(fido::Public::P256(public.try_into().ok()?))
            }
            _ => None,
        }
    }

    fn store_ok(&self) -> bool {
        // SAFETY: a NUL-terminated path.
        unsafe { store_ffi::apple_sep_store_dir(STORE_DIR.as_char_ptr()) == 0 }
    }

    fn store_read(&self, slot: u8) -> core::result::Result<Option<KVec<u8>>, ()> {
        let path = STORE_FILES[usize::from(slot & 1)].as_char_ptr();
        // SAFETY: a NUL-terminated path.
        let size = unsafe { store_ffi::apple_sep_store_size(path) };
        if size == i64::from(ENOENT.to_errno()) {
            return Ok(None);
        }
        if size < 0 || size > rk::FILE_MAX as i64 {
            dev_info!(self.dev, "[sep2] fido: the resident credentials' file {} is not ours to read (size or error {})\n", slot, size);
            return Err(());
        }
        // one byte more than the size found: a file that grew meanwhile reads as too long
        let room = size as usize + 1;
        let mut buf = KVec::from_elem(0u8, room, GFP_KERNEL).map_err(|_| ())?;
        // SAFETY: a NUL-terminated path, and `buf` holds `room` bytes.
        let n = unsafe { store_ffi::apple_sep_store_read(path, buf.as_mut_ptr(), room) };
        if n < 0 || n as usize >= room {
            dev_info!(
                self.dev,
                "[sep2] fido: the resident credentials' file {} was not read ({})\n",
                slot,
                n
            );
            return Err(());
        }
        let mut v = KVec::new();
        v.extend_from_slice(&buf[..n as usize], GFP_KERNEL)
            .map_err(|_| ())?;
        Ok(Some(v))
    }

    fn store_write(&self, slot: u8, data: &[u8]) -> bool {
        // SAFETY: NUL-terminated paths, and `data` valid for its length.
        let r = unsafe {
            store_ffi::apple_sep_store_write(
                STORE_DIR.as_char_ptr(),
                STORE_FILES[usize::from(slot & 1)].as_char_ptr(),
                data.as_ptr(),
                data.len(),
            )
        };
        if r != 0 {
            dev_err!(
                self.dev,
                "[sep2] fido: the resident credentials' file {} was not written ({})\n",
                slot,
                r
            );
        }
        r == 0
    }

    fn now_s(&self) -> u64 {
        // SAFETY: no argument. The boot clock goes on through a suspend, so a token's time does not stretch over one.
        (unsafe { bindings::ktime_get_boottime() } / 1_000_000_000) as u64
    }
}
