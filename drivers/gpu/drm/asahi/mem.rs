// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! ARM64 low level memory operations.
//!
//! This GPU uses CPU-side `tlbi` outer-shareable instructions to manage its TLBs.
//! Yes, really. Even though the VA address spaces are unrelated.
//!
//! Right now we pick our own ASIDs and don't coordinate with the CPU. This might result
//! in needless TLB shootdowns on the CPU side... TODO: fix this.

use core::arch::asm;
use core::cmp::min;

use crate::debug::*;
use crate::mmu;

type Asid = u8;

/// Invalidate the entire GPU TLB.
#[inline(always)]
pub(crate) fn tlbi_all() {
    tlbi_pre();
    // SAFETY: tlbi is always safe by definition
    unsafe {
        asm!(".arch armv8.4-a", "tlbi vmalle1os",);
    }
}

/// Complete the page tables' stores before a TLB invalidation, so the GPU's walker
/// sees them by the time the TLBI takes effect: a `dmb` orders memory accesses
/// only, and a TLBI is not one. arm64 Linux's TLB flushes start with
/// `dsb ishst` for the CPUs' inner-shareable TLBIs (`__flush_tlb_range`); the
/// GPU is an outer-shareable observer, as the `os` TLBIs here say, so `oshst`.
#[inline(always)]
fn tlbi_pre() {
    // SAFETY: a barrier.
    unsafe { asm!("dsb oshst", options(nostack, preserves_flags)) };
}

/// Invalidate all TLB entries for a given ASID.
#[inline(always)]
pub(crate) fn tlbi_asid(asid: Asid) {
    tlbi_pre();
    if debug_enabled(DebugFlags::ConservativeTlbi) {
        tlbi_all();
        sync();
        return;
    }

    // SAFETY: tlbi is always safe by definition
    unsafe {
        asm!(
            ".arch armv8.4-a",
            "tlbi aside1os, {x}",
            x = in(reg) (u64::from(asid) << 48)
        );
    }
}

/// Invalidate a single page for a given ASID.
#[inline(always)]
pub(crate) fn tlbi_page(asid: Asid, va: usize) {
    if debug_enabled(DebugFlags::ConservativeTlbi) {
        tlbi_all();
        sync();
        return;
    }

    let val: u64 = (u64::from(asid) << 48) | ((va as u64 >> 12) & 0xffffffffffc);
    // SAFETY: tlbi is always safe by definition
    unsafe {
        asm!(
            ".arch armv8.4-a",
            "tlbi vae1os, {x}",
            x = in(reg) val
        );
    }
}

/// Invalidate a range of pages for a given ASID.
#[inline(always)]
pub(crate) fn tlbi_range(asid: Asid, va: usize, len: usize) {
    tlbi_pre();
    if debug_enabled(DebugFlags::ConservativeTlbi) {
        tlbi_all();
        sync();
        return;
    }

    if len == 0 {
        return;
    }

    let start_pg = va >> mmu::UAT_PGBIT;
    let end_pg = (va + len + mmu::UAT_PGMSK) >> mmu::UAT_PGBIT;

    let mut val: u64 = (u64::from(asid) << 48) | (2 << 46) | (start_pg as u64 & 0x1fffffffff);
    let pages = end_pg - start_pg;

    // Guess? It's possible that the page count is in terms of 4K pages
    // when the CPU is in 4K mode...
    #[cfg(CONFIG_ARM64_4K_PAGES)]
    let pages = 4 * pages;

    if pages == 1 {
        tlbi_page(asid, va);
        return;
    }

    // Page count is always in units of 2
    let num = ((pages + 1) >> 1) as u64;
    // base: 5 bits
    // exp: 2 bits
    // pages = (base + 1) << (5 * exp + 1)
    // 0:00000 ->                     2 pages = 2 << 0
    // 0:11111 ->                32 * 2 pages = 2 << 5
    // 1:00000 ->            1 * 32 * 2 pages = 2 << 5
    // 1:11111 ->           32 * 32 * 2 pages = 2 << 10
    // 2:00000 ->       1 * 32 * 32 * 2 pages = 2 << 10
    // 2:11111 ->      32 * 32 * 32 * 2 pages = 2 << 15
    // 3:00000 ->  1 * 32 * 32 * 32 * 2 pages = 2 << 15
    // 3:11111 -> 32 * 32 * 32 * 32 * 2 pages = 2 << 20
    let exp = min(3, (64 - num.leading_zeros()) / 5);
    let bits = 5 * exp;
    let mut base = (num + (1 << bits) - 1) >> bits;

    val |= u64::from(exp) << 44;

    while base > 32 {
        // SAFETY: tlbi is always safe by definition
        unsafe {
            asm!(
                ".arch armv8.4-a",
                "tlbi rvae1os, {x}",
                x = in(reg) val | (31 << 39)
            );
        }
        base -= 32;
    }

    // SAFETY: tlbi is always safe by definition
    unsafe {
        asm!(
            ".arch armv8.4-a",
            "tlbi rvae1os, {x}",
            x = in(reg) val | ((base - 1) << 39)
        );
    }
}

/// The most pages one range TLBI covers: num 31 at scale 3,
/// `(31 + 1) << (5 * 3 + 1)` (arm64's `MAX_TLBI_RANGE_PAGES`).
pub(crate) const MAX_RANGE_PAGES: u64 = 32 << 16;

/// Issue a memory barrier (`dsb sy`).
#[inline(always)]
pub(crate) fn sync() {
    // SAFETY: Barriers are always safe
    unsafe {
        asm!("dsb sy");
    }
}

/// Clean and invalidate the data cache lines of `[ptr, ptr + len)` to the
/// point of coherency (`DC CIVAC`), then `DSB SY`: the next read of the
/// range comes from memory.
pub(crate) fn dc_civac(ptr: *const u8, len: usize) {
    dc_civac_nb(ptr, len);
    // SAFETY: a barrier.
    unsafe { core::arch::asm!("dsb sy", options(nostack)) };
}

/// `dc_civac` with no barrier, for what the firmware reads only once a
/// later `sync()` has completed every clean issued before it (a ring's
/// publish). Each barrier waits out a trip to memory; a submission's
/// records share one.
pub(crate) fn dc_civac_nb(ptr: *const u8, len: usize) {
    const LINE: usize = 64;
    let mut p = (ptr as usize) & !(LINE - 1);
    let end = ptr as usize + len;
    while p < end {
        // SAFETY: cache maintenance by VA on the caller's mapped range.
        unsafe { core::arch::asm!("dc civac, {0}", in(reg) p, options(nostack)) };
        p += LINE;
    }
}

/// Clean and invalidate the data cache line of each pointer (`DC CIVAC`), then one
/// `DSB SY`: the lines reach memory together.
pub(crate) fn dc_civac_each(ptrs: &[*const u8]) {
    const LINE: usize = 64;
    for p in ptrs {
        let p = (*p as usize) & !(LINE - 1);
        // SAFETY: cache maintenance by VA on the caller's mapped range.
        unsafe { core::arch::asm!("dc civac, {0}", in(reg) p, options(nostack)) };
    }
    // SAFETY: a barrier.
    unsafe { core::arch::asm!("dsb sy", options(nostack)) };
}
