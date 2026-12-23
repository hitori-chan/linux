// SPDX-License-Identifier: GPL-2.0-only
//
// The xART store on the disk: the `.gl` in the internal disk's iBoot System Container, found by the driver itself
// (disk.c among the block devices, apfs.rs in the container), read whole at probe, compared with the disk once more
// when the partition is opened for writing (sep.rs's xart_live), and written as macOS writes it (AppleSEPManager_273
// gl_rec_write 0xfffffe0009dd3ee4 and gl_write: the new slot, then the old slot's first 0x1000 bytes cleared, each
// through the file's raw device with IO_SYNC and the disk's cache written out after), the new slot in two steps
// (sep.rs's write_through). The `.gl` is preallocated, so a slot's bytes are written in place in the file's extents and
// APFS's metadata is never touched. Each range is checked against the disk before it is written (the disk must hold
// what the SEP was served) and read back after.

use kernel::error::to_result;
use kernel::prelude::*;

use crate::{apfs, proto};

mod ffi {
    extern "C" {
        pub(super) fn apple_sep_disk_open(major: u32, minor: u32, write: bool) -> i32;
        pub(super) fn apple_sep_disk_read(off: u64, buf: *mut u8, len: usize) -> i32;
        pub(super) fn apple_sep_disk_write(off: u64, buf: *const u8, len: usize) -> i32;
        pub(super) fn apple_sep_disk_sync() -> i32;
        pub(super) fn apple_sep_disk_close();
        pub(super) fn apple_sep_disk_find(major: *mut u32, minor: *mut u32) -> i32;
        pub(super) fn apple_sep_disk_wait(dev: *mut core::ffi::c_void) -> i32;
    }
}

/// The iBoot System Container's size: no extent reaches past it.
const PART_SIZE: u64 = 524_288_000;
/// The most extents the `.gl` may have (one here).
const EXTENTS_MAX: usize = 64;

type Result<T = (), E = &'static str> = core::result::Result<T, E>;

/// The `.gl`'s extents on the partition.
pub(crate) struct Extents {
    major: u32,
    minor: u32,
    /// (file offset, length, partition offset)
    runs: KVec<(u64, u64, u64)>,
}

impl Extents {
    /// The extents apfs.rs found on the partition (major, minor): in file order from 0, no gap, no overlap, each inside
    /// the partition, together exactly `size` bytes.
    fn new(major: u32, minor: u32, found: &[(u64, u64, u64)], size: u64) -> Result<Extents> {
        let mut next = 0u64;
        for &(fo, len, po) in found {
            if fo != next
                || len == 0
                || po % 0x1000 != 0
                || po.checked_add(len).is_none_or(|end| end > PART_SIZE)
            {
                return Err("an extent out of order, empty, unaligned or past the partition");
            }
            next = fo + len;
        }
        if found.is_empty() || next != size {
            return Err("the extents do not cover exactly the .gl");
        }
        for (i, a) in found.iter().enumerate() {
            if found[..i]
                .iter()
                .any(|b| a.2 < b.2 + b.1 && b.2 < a.2 + a.1)
            {
                return Err("two extents overlap on the partition");
            }
        }
        let mut runs = KVec::with_capacity(found.len(), GFP_KERNEL).map_err(|_| "no memory")?;
        runs.extend_from_slice(found, GFP_KERNEL)
            .map_err(|_| "no memory")?;
        Ok(Extents { major, minor, runs })
    }

    /// The file's size: the extents' sum.
    fn size(&self) -> usize {
        self.runs.last().map_or(0, |r| (r.0 + r.1) as usize)
    }

    pub(crate) fn dev(&self) -> (u32, u32) {
        (self.major, self.minor)
    }

    pub(crate) fn count(&self) -> usize {
        self.runs.len()
    }

    /// The pieces of the file's range [off, off + len): (file offset, length, partition offset) each.
    fn pieces(&self, off: usize, len: usize) -> impl Iterator<Item = (usize, usize, u64)> + '_ {
        let (lo, hi) = (off as u64, (off + len) as u64);
        self.runs.iter().filter_map(move |&(fo, l, po)| {
            let (a, b) = (lo.max(fo), hi.min(fo + l));
            (a < b).then(|| (a as usize, (b - a) as usize, po + (a - fo)))
        })
    }
}

/// The iBoot System Container on the internal disk, found by disk.c among the block devices: its device number; ENOENT
/// while no disk has it, EEXIST with more than one.
pub(crate) fn find() -> Result<(u32, u32), Error> {
    let (mut major, mut minor) = (0u32, 0u32);
    // SAFETY: valid pointers for the call.
    to_result(unsafe { ffi::apple_sep_disk_find(&mut major, &mut minor) })?;
    Ok((major, minor))
}

/// For the probe: EPROBE_DEFER while no disk holds the iBoot System Container, `dev` then attached again when it comes
/// (this driver is built in and may probe before the disk is up); Ok when it is found, or cannot be (the probe reports
/// that).
pub(crate) fn wait(dev: &kernel::device::Device<kernel::device::Core<'_>>) -> Result<(), Error> {
    // SAFETY: the device is valid for the call; disk.c takes its own reference while it waits.
    to_result(unsafe { ffi::apple_sep_disk_wait(dev.as_raw().cast()) })
}

/// The partition open (disk.c: one at a time), closed when this goes.
struct Part;

impl Part {
    /// The partition (major, minor) read-only, or read and write: disk.c checks that it is the internal disk's iBoot
    /// System Container, and drops the pages an earlier reader left, so that what is read comes from the disk.
    fn open(major: u32, minor: u32, write: bool) -> Result<Part, Error> {
        // SAFETY: plain arguments; the helper takes its lock.
        to_result(unsafe { ffi::apple_sep_disk_open(major, minor, write) })?;
        Ok(Part)
    }

    /// `buf.len()` bytes at the partition's byte offset `off`: all of them, or an error (disk.c's disk_rw).
    fn read(&self, off: u64, buf: &mut [u8]) -> Result {
        if off
            .checked_add(buf.len() as u64)
            .is_none_or(|end| end > PART_SIZE)
        {
            return Err("a read past the partition");
        }
        // SAFETY: `buf` is valid for its length.
        to_result(unsafe { ffi::apple_sep_disk_read(off, buf.as_mut_ptr(), buf.len()) })
            .map_err(|_| "a read of the partition failed")
    }

    /// The file's bytes at `off`, into `buf`: all of them, or an error.
    fn read_file(&self, e: &Extents, off: usize, buf: &mut [u8]) -> Result {
        let mut got = 0;
        for (fo, len, po) in e.pieces(off, buf.len()) {
            self.read(po, &mut buf[fo - off..fo - off + len])?;
            got += len;
        }
        if got != buf.len() {
            return Err("the range is not wholly in the extents");
        }
        Ok(())
    }
}

impl Drop for Part {
    fn drop(&mut self) {
        // SAFETY: no arguments; the helper takes its lock.
        unsafe { ffi::apple_sep_disk_close() }
    }
}

impl apfs::Disk for Part {
    fn read(&mut self, off: u64, buf: &mut [u8]) -> Result {
        Part::read(self, off, buf)
    }
}

/// What the driver takes from the iBoot System Container: the `.gl`'s extents and bytes, and the sensor's calibration.
pub(crate) struct Found {
    pub(crate) ext: Extents,
    pub(crate) gl: KVVec<u8>,
    /// Err: why the calibration was not read.
    pub(crate) calibration: Result<KVVec<u8>>,
}

/// The `.gl` and the calibration on the partition (major, minor), found in its APFS container (apfs.rs) and read whole,
/// the partition open read-only meanwhile. Err: the partition did not open, no `.gl` was found in it, or a read failed.
pub(crate) fn scan(major: u32, minor: u32) -> Result<Found> {
    let mut part = Part::open(major, minor, false).map_err(|_| "the partition did not open")?;
    let mut scratch = KVVec::from_elem(0u8, apfs::SCRATCH, GFP_KERNEL).map_err(|_| "no memory")?;
    let mut runs =
        KVVec::from_elem((0u64, 0u64, 0u64), EXTENTS_MAX, GFP_KERNEL).map_err(|_| "no memory")?;
    let (size, n) = apfs::find_gl(&mut part, &mut scratch, &mut runs)?;
    let ext = Extents::new(major, minor, &runs[..n], size)?;
    let mut gl = KVVec::from_elem(0u8, ext.size(), GFP_KERNEL).map_err(|_| "no memory")?;
    part.read_file(&ext, 0, &mut gl)?;
    let calibration = (|| {
        let mut cal =
            KVVec::from_elem(0u8, proto::CALIBRATION_MAX, GFP_KERNEL).map_err(|_| "no memory")?;
        let len = apfs::read_calibration(&mut part, &mut scratch, &mut cal)?;
        cal.truncate(len);
        Ok(cal)
    })();
    Ok(Found {
        ext,
        gl,
        calibration,
    })
}

/// The `.gl` on the disk, its partition open read and write until this goes.
pub(crate) struct Live {
    part: Part,
    pub(crate) ext: Extents,
}

impl Live {
    pub(crate) fn open(ext: Extents) -> Result<Live, Error> {
        Ok(Live {
            part: Part::open(ext.major, ext.minor, true)?,
            ext,
        })
    }

    /// Whether the disk holds `want` at the file's offset `off`.
    pub(crate) fn holds(&self, off: usize, want: &[u8]) -> Result<bool> {
        let mut buf = KVVec::from_elem(0u8, want.len(), GFP_KERNEL).map_err(|_| "no memory")?;
        self.part.read_file(&self.ext, off, &mut buf)?;
        Ok(buf[..] == want[..])
    }

    /// `data` written at the file's offset `off`, then the partition synced (its pages written, the disk's cache
    /// written out to the flash), then read back and compared. Ok: a power cut from here on does not take it back.
    pub(crate) fn write(&self, off: usize, data: &[u8]) -> Result {
        let mut put = 0;
        for (fo, len, po) in self.ext.pieces(off, data.len()) {
            let b = &data[fo - off..fo - off + len];
            // SAFETY: `b` is valid for `len` bytes; the helper copies it.
            to_result(unsafe { ffi::apple_sep_disk_write(po, b.as_ptr(), len) })
                .map_err(|_| "a write to the partition failed")?;
            put += len;
        }
        if put != data.len() {
            return Err("the range is not wholly in the extents");
        }
        // SAFETY: no arguments; the helper takes its lock.
        to_result(unsafe { ffi::apple_sep_disk_sync() })
            .map_err(|_| "the partition's sync failed")?;
        if !self.holds(off, data)? {
            return Err("the partition does not read back what was written");
        }
        Ok(())
    }
}
