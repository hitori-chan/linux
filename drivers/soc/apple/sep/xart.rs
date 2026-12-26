// SPDX-License-Identifier: GPL-2.0-only
//
// The xART store: the internal disk's `.gl` (disk.rs reads and writes it) as held in memory. Records are found, read,
// written and deleted as macOS 14.8.3's gigalocker does (rda AppleSEPManager; 27.0.1's is the same,
// work/scratch/agents/sep-step5.md):
// - gl_rec_find 0xfffffe0009d12c40: the file is 0x9000-byte slots, as many as fit; a slot's first 0x22 bytes are
//   its header, and the first slot whose bytes 1-0x11 equal the 17-byte key (a type, 1-4, then a 16-byte UUID,
//   zero for the root records) holds the record; byte 0 is not compared;
// - gl_rec_read 0xfffffe0009d12fe8: no slot is status 0 with nothing found; the data's u32 length at 0x12 (0, or
//   more than the caller's buffer, is status 0x16), its CRC-32 at 0x16 (XNU's crc32, zlib's; macOS panics on a
//   mismatch), the data at 0x22;
// - gl_rec_write 0xfffffe0009d13504: 1-0x8000 bytes, and a root key's UUID zero (else status 0x16); the key's old
//   slot (gl_rec_find) and a free one, whose byte 1 is zero (gl_rec_find_free 0xfffffe0009d12e3c): a new key
//   skips the first free slot, which a replacement takes, so one is always left for a replacement; none is
//   status 5. The new slot is written whole from 0x9000 zeroed bytes: the key at 1, the length at 0x12, the
//   CRC-32 at 0x16, the revision at 0x1a (one more than the highest so far, which gl_fixup_rev_init
//   0xfffffe0009d123ec takes from the records at open), the data at 0x22. Then the old slot is deleted;
// - gl_rec_delete 0xfffffe0009d131dc: the slot's first 0x1000 bytes zeroed (the rest stays).
// macOS writes each through the file's raw device with IO_SYNC and then has the disk's cache written out to the flash
// (27.3's _block_dev_read_write 0xfffffe0009df8580: VNOP_WRITE, then DKIOCSYNCHRONIZECACHE): the new slot before the
// old one's delete, which gl_fixup_rev_init resolves after a crash between them by the higher revision.
//
// Ours writes the new slot in two such steps, the first block (HEAD, with the header) last. The drive writes a block
// whole or not at all, so a write cut short leaves a free slot (its header still zero) or a whole record, and never a
// bad one: a record whose CRC-32 fails is damage, not a write the SEP had no answer to.

use kernel::prelude::*;

pub(crate) const SLOT: usize = 0x9000;
const HDR: usize = 0x22;
const KEY: usize = 17;
const LEN: usize = 0x12;
const CRC: usize = 0x16;
const REV: usize = 0x1a;
/// gl_rec_delete zeroes this much of a slot.
pub(crate) const DELETE: usize = 0x1000;
/// A slot's first block, the header in it: written after the rest of a new record is on the flash. The disk's logical
/// block (disk.c's ISC_BLOCK), which it writes whole or not at all.
pub(crate) const HEAD: usize = 0x1000;
static_assert!(HDR <= HEAD && HEAD <= DELETE);
/// gl_rec_write's and gl_fixup_rev_init's largest record.
pub(crate) const DATA_MAX: usize = 0x8000;

/// gl_rec_write's statuses, which _handle_sep_driven_msg puts in the reply.
pub(crate) const EIO: u8 = 5;
pub(crate) const EINVAL: u8 = 0x16;

/// The key's type byte: _handle_sep_driven_msg 0xfffffe0009d203d0 takes the SEP's when the request's byte 5 has
/// bit 0 set, the user's otherwise.
pub(crate) const TYPE_ROOT_USER: u8 = 1;
pub(crate) const TYPE_ROOT_SEP: u8 = 2;
/// A session record's (a locker's) key type, by the same bit: cases 5-7 of _handle_sep_driven_msg.
pub(crate) const TYPE_SESSION_USER: u8 = 3;
pub(crate) const TYPE_SESSION_SEP: u8 = 4;
/// The longest record a session read may return: case 5 passes gl_rec_read 0x7ff0 and puts the record at 0.
pub(crate) const SESSION_MAX: usize = 0x7ff0;

/// The longest record a root read may return: op 0 puts a 17-byte prefix before it in the 0x8000-byte buffer, so
/// its gl_rec_read is passed 0x7fef. A root write (op 1) is held to the same (macOS panics from 0x7ff0).
pub(crate) const ROOT_MAX: usize = 0x7fef;
/// The prefix: byte 0 and the zero UUID.
pub(crate) const ROOT_PREFIX: usize = 0x11;

pub(crate) type Key = [u8; KEY];

/// A session record's key: the type, then the UUID the SEP names.
pub(crate) fn session_key(ty: u8, uuid: &[u8; 16]) -> Key {
    let mut k = [0u8; KEY];
    k[0] = ty;
    k[1..].copy_from_slice(uuid);
    k
}

pub(crate) const fn root_key(ty: u8) -> Key {
    let mut k = [0u8; KEY];
    k[0] = ty;
    k
}

pub(crate) struct Record<'a> {
    pub(crate) slot: usize,
    pub(crate) data: &'a [u8],
}

pub(crate) enum Lookup<'a> {
    Found(Record<'a>),
    /// No slot holds the key: macOS answers status 0 with nothing found.
    Absent,
    /// The slot gl_rec_find picks fails gl_rec_read's checks.
    Bad {
        slot: usize,
        why: &'static str,
    },
}

/// What gl_rec_write did.
pub(crate) enum Write {
    Done {
        slot: usize,
        old: Option<usize>,
        rev: u64,
        crc32: u32,
    },
    /// gl_rec_write's refusal: the status macOS replies with, nothing changed.
    Refused { status: u8, why: &'static str },
}

pub(crate) struct Store {
    gl: VVec<u8>,
    /// The highest revision: gl_ctx +0x420.
    rev: u64,
    /// What gl_fixup_rev_init deletes at open, in its order: none on a store only the SEP's whole writes changed.
    fixes: KVec<Fix>,
}

/// A slot gl_fixup_rev_init (rda AppleSEPManager_273 0xfffffe0009dd35a4) deletes at every open: a used slot that
/// fails its checks, or the lower revision of two valid slots with one key (fixup_duplicate_records: the later
/// slot kept on a tie), which a crash between gl_rec_write's new slot and the old one's delete leaves.
pub(crate) struct Fix {
    pub(crate) slot: usize,
    pub(crate) why: &'static str,
    /// The duplicate's kept slot.
    pub(crate) kept: Option<usize>,
}

fn le32(d: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([d[off], d[off + 1], d[off + 2], d[off + 3]])
}

impl Store {
    /// The `.gl`'s bytes copied into memory, and what gl_fixup_rev_init deletes at open listed (a used slot of a
    /// type above 4, of 0 or more than 0x8000 bytes or failing its CRC-32; a free slot with a UUID; the lower
    /// revision of one key's two slots), as fixes(): a lookup is right only once they are carried out. The revision is
    /// the highest of the slots that pass the checks, duplicates included, as macOS takes it.
    pub(crate) fn new(d: &[u8]) -> core::result::Result<Store, &'static str> {
        let n = d.len();
        if n < SLOT {
            return Err("smaller than one 0x9000-byte slot");
        }
        if n % 0x1000 != 0 {
            return Err("not a multiple of 0x1000 bytes, which gl_open refuses");
        }
        let mut gl =
            VVec::with_capacity(n, GFP_KERNEL).map_err(|_| "too large to copy into memory")?;
        gl.extend_from_slice(d, GFP_KERNEL)
            .map_err(|_| "too large to copy into memory")?;
        let mut s = Store {
            gl,
            rev: 0,
            fixes: KVec::new(),
        };
        // fixup_duplicate_records' cache: the valid slot kept so far for each key
        let mut kept: KVec<usize> = KVec::new();
        for slot in 0..s.slots() {
            let h = s.hdr(slot);
            let why = if h[1] == 0 {
                if h[2..1 + KEY].iter().all(|&b| b == 0) {
                    continue;
                }
                Some("a free slot with a UUID")
            } else if h[1] > TYPE_SESSION_SEP {
                Some("a type above 4")
            } else {
                let len = le32(h, LEN) as usize;
                let start = slot * SLOT + HDR;
                if len == 0 || len > DATA_MAX {
                    Some("a record of 0 or more than 0x8000 bytes")
                } else if crc32(&s.gl[start..start + len]) != le32(h, CRC) {
                    Some("a record whose CRC-32 fails")
                } else {
                    None
                }
            };
            if let Some(why) = why {
                s.fixes
                    .push(
                        Fix {
                            slot,
                            why,
                            kept: None,
                        },
                        GFP_KERNEL,
                    )
                    .map_err(|_| "no memory")?;
                continue;
            }
            let rev = s.rev_of(slot);
            s.rev = s.rev.max(rev);
            match kept
                .iter()
                .position(|&o| s.hdr(o)[1..1 + KEY] == s.hdr(slot)[1..1 + KEY])
            {
                None => kept.push(slot, GFP_KERNEL).map_err(|_| "no memory")?,
                Some(i) => {
                    let o = kept[i];
                    let why = "a key's second slot, its revision no higher";
                    let f = if s.rev_of(o) > rev {
                        Fix {
                            slot,
                            why,
                            kept: Some(o),
                        }
                    } else {
                        kept[i] = slot;
                        Fix {
                            slot: o,
                            why,
                            kept: Some(slot),
                        }
                    };
                    s.fixes.push(f, GFP_KERNEL).map_err(|_| "no memory")?;
                }
            }
        }
        Ok(s)
    }

    fn hdr(&self, slot: usize) -> &[u8] {
        &self.gl[slot * SLOT..slot * SLOT + HDR]
    }

    /// A slot's key: bytes 1-0x11.
    fn key_of(&self, slot: usize) -> Key {
        let mut k = [0u8; KEY];
        k.copy_from_slice(&self.hdr(slot)[1..1 + KEY]);
        k
    }

    /// A slot's revision: the u64 at 0x1a.
    pub(crate) fn rev_of(&self, slot: usize) -> u64 {
        let mut r = [0u8; 8];
        r.copy_from_slice(&self.hdr(slot)[REV..REV + 8]);
        u64::from_le_bytes(r)
    }

    /// What gl_fixup_rev_init would still delete.
    pub(crate) fn fixes(&self) -> &[Fix] {
        &self.fixes
    }

    /// Whether the deletes are what a crash inside one of our own writes leaves, the only repair the driver makes: one
    /// slot, a key's other one below the one holding the store's highest revision (a crash after the new record was
    /// written, before the old one's delete). The SEP had no answer to that write yet, and takes the record it wrote.
    /// A bad record is never ours (HEAD goes last): it may be one the SEP counts on, and deleted, a read of it would be
    /// answered with nothing or with an older one. That and anything else is left to macOS's gl_open, which deletes it
    /// at its next boot.
    pub(crate) fn fixes_ours(&self) -> core::result::Result<(), &'static str> {
        let f = match &self.fixes[..] {
            [] => return Ok(()),
            [f] => f,
            _ => return Err("more than one slot to delete"),
        };
        match f.kept {
            Some(k) if self.rev_of(k) == self.rev && self.rev_of(f.slot) < self.rev => Ok(()),
            Some(_) => Err("a key's two slots, the kept one not the store's newest write"),
            None => Err("a slot our own writes never leave"),
        }
    }

    /// The store after `f`'s delete, made in a copy before the disk is touched: gl_open would find nothing more to
    /// delete, the highest revision is unchanged, and a duplicate's key is still found, in its kept slot.
    pub(crate) fn delete_checked(&self, f: &Fix) -> core::result::Result<(), &'static str> {
        let mut gl = VVec::with_capacity(self.gl.len(), GFP_KERNEL).map_err(|_| "no memory")?;
        gl.extend_from_slice(&self.gl, GFP_KERNEL)
            .map_err(|_| "no memory")?;
        gl[f.slot * SLOT..f.slot * SLOT + DELETE].fill(0);
        let after = Store::new(&gl)?;
        if !after.fixes.is_empty() {
            return Err("the store after the delete still holds what gl_open deletes");
        }
        if after.rev != self.rev {
            return Err("the delete would change the store's highest revision");
        }
        if let Some(k) = f.kept {
            if after.slot_of(&self.key_of(f.slot)) != Some(k) {
                return Err("the key would not be found in its kept slot after the delete");
            }
        }
        Ok(())
    }

    /// A slot's type and length, for the log.
    pub(crate) fn kind_of(&self, slot: usize) -> (u8, u32) {
        (self.hdr(slot)[1], le32(self.hdr(slot), LEN))
    }

    /// The fixes carried out (each slot's delete_through done): lookups are right from here.
    pub(crate) fn fixed(&mut self) {
        self.fixes.clear();
    }

    pub(crate) fn size(&self) -> usize {
        self.gl.len()
    }

    pub(crate) fn slots(&self) -> usize {
        self.gl.len() / SLOT
    }

    pub(crate) fn rev(&self) -> u64 {
        self.rev
    }

    /// Slots whose key has a type, for the log.
    pub(crate) fn used(&self) -> usize {
        (0..self.slots())
            .filter(|&i| self.gl[i * SLOT + 1] != 0)
            .count()
    }

    /// gl_rec_find: the first slot whose key is `k`, its header unchecked, after gl_fixup_rev_init's deletes.
    pub(crate) fn slot_of(&self, k: &Key) -> Option<usize> {
        (0..self.slots()).find(|&slot| {
            self.hdr(slot)[1..1 + KEY] == k[..] && !self.fixes.iter().any(|f| f.slot == slot)
        })
    }

    /// gl_rec_find_free: the free slot after `skip` others.
    fn free_slot(&self, skip: usize) -> Option<usize> {
        (0..self.slots())
            .filter(|&slot| self.gl[slot * SLOT + 1] == 0)
            .nth(skip)
    }

    pub(crate) fn find(&self, k: &Key, max: usize) -> Lookup<'_> {
        let Some(slot) = self.slot_of(k) else {
            return Lookup::Absent;
        };
        let h = self.hdr(slot);
        let len = le32(h, LEN) as usize;
        if len == 0 {
            return Lookup::Bad {
                slot,
                why: "length 0",
            };
        }
        if len > max || HDR + len > SLOT {
            return Lookup::Bad {
                slot,
                why: "longer than the reply's buffer",
            };
        }
        let start = slot * SLOT + HDR;
        let data = &self.gl[start..start + len];
        if crc32(data) != le32(h, CRC) {
            return Lookup::Bad {
                slot,
                why: "CRC-32 mismatch",
            };
        }
        Lookup::Found(Record { slot, data })
    }

    /// Where gl_rec_write would put `data` under `k`: the new slot, and the key's old slot it then clears, or the
    /// status macOS replies with for a refusal (nothing changed).
    pub(crate) fn plan(
        &self,
        k: &Key,
        data: &[u8],
    ) -> core::result::Result<(usize, Option<usize>), (u8, &'static str)> {
        if data.is_empty() || data.len() > DATA_MAX {
            return Err((EINVAL, "a record of 0 or more than 0x8000 bytes"));
        }
        if k[0] != TYPE_SESSION_USER && k[0] != TYPE_SESSION_SEP && k[1..].iter().any(|&b| b != 0) {
            return Err((EINVAL, "a root record's key with a UUID"));
        }
        // No CRC covers the revision: this one is damage, and no higher one can be written. `proto::allowed` does not
        // pass EIO: how the SEP reads it is not known, so the refusal stops the xART service until a reboot.
        if self.rev == u64::MAX {
            return Err((EIO, "the store's revision is at its end"));
        }
        let old = self.slot_of(k);
        let slot = self
            .free_slot(usize::from(old.is_none()))
            .ok_or((EIO, "no free slot"))?;
        Ok((slot, old))
    }

    /// gl_rec_write, into memory: the new slot written whole from zeros (the key, the length, the CRC-32, the next
    /// revision, the data), then the old one's delete.
    pub(crate) fn write(&mut self, k: &Key, data: &[u8]) -> Write {
        let (slot, old) = match self.plan(k, data) {
            Ok(p) => p,
            Err((status, why)) => return Write::Refused { status, why },
        };
        self.rev += 1;
        let crc = crc32(data);
        let s = &mut self.gl[slot * SLOT..(slot + 1) * SLOT];
        s.fill(0);
        s[1..1 + KEY].copy_from_slice(k);
        s[LEN..LEN + 4].copy_from_slice(&(data.len() as u32).to_le_bytes());
        s[CRC..CRC + 4].copy_from_slice(&crc.to_le_bytes());
        s[REV..REV + 8].copy_from_slice(&self.rev.to_le_bytes());
        s[HDR..HDR + data.len()].copy_from_slice(data);
        if let Some(o) = old {
            self.delete(o);
        }
        Write::Done {
            slot,
            old,
            rev: self.rev,
            crc32: crc,
        }
    }

    /// The store's bytes [off, off + len).
    pub(crate) fn bytes(&self, off: usize, len: usize) -> &[u8] {
        &self.gl[off..off + len]
    }

    /// gl_rec_delete, into memory.
    pub(crate) fn delete(&mut self, slot: usize) {
        self.gl[slot * SLOT..slot * SLOT + DELETE].fill(0);
    }
}

/// zlib's CRC-32, which gl_rec_read checks (XNU's crc32(0, data, len)).
pub(crate) const fn crc32(d: &[u8]) -> u32 {
    let mut c = !0u32;
    let mut i = 0;
    while i < d.len() {
        c ^= d[i] as u32;
        let mut b = 0;
        while b < 8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xedb8_8320
            } else {
                c >> 1
            };
            b += 1;
        }
        i += 1;
    }
    !c
}

/// CRC-16/CCITT-FALSE, which _handle_sep_driven_msg logs for each record it serves ("Fetched %s-xART with CRC";
/// crc_table 0xfffffe000751bc70: polynomial 0x1021, 0xffff first) and checks against a write's bytes 6-7.
pub(crate) const fn crc16(d: &[u8]) -> u16 {
    crc16_from(0xffff, d)
}

/// The CRC-16 continued over `d`: macOS logs a locker's over its UUID, then its data.
pub(crate) const fn crc16_from(start: u16, d: &[u8]) -> u16 {
    let mut c = start;
    let mut i = 0;
    while i < d.len() {
        c ^= (d[i] as u16) << 8;
        let mut b = 0;
        while b < 8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
            b += 1;
        }
        i += 1;
    }
    c
}

// The catalogue's check values
static_assert!(crc32(b"123456789") == 0xcbf4_3926);
static_assert!(crc16(b"123456789") == 0x29b1);
