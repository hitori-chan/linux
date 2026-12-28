// SPDX-License-Identifier: GPL-2.0-only

//! The busy target by the display's word on its frames (`drivers/gpu/drm/apple/spare.c`).
//!
//! The firmware's utilization controller holds the GPU at 80 % busy, macOS's target. A program
//! that has its next frame ready before the flip keeps its cadence at 90 % and pays less for each
//! frame. One that starts its frame at the flip does not: a late frame waits a refresh, the
//! controller takes the wait for idle time, and the clock goes down for good. So the target is
//! raised only while the internal panel's frames have time to spare and one program alone submits,
//! whose frames they then are. After a late one the target is back at once, and the SE governor's
//! ceiling, which reads the wait as slack too, is off for some seconds: also where another
//! program's submission had taken the target back just before.

use super::*;
use kernel::bindings;

/// Whether the target follows the frames (debugfs `asahi/g15_spare`, 1), or stays (0).
pub(crate) static G15_SPARE: AtomicU32 = AtomicU32::new(0);
/// How often the target was raised, and how often a late frame took it back.
pub(crate) static G15_SPARE_RAISED: AtomicU32 = AtomicU32::new(0);
pub(crate) static G15_SPARE_LATE: AtomicU32 = AtomicU32::new(0);

/// The busy target with time to spare, in %.
const G15_SPARE_TARGET: u32 = 90;
/// A second, in 24 MHz ticks (`ap_ticks`).
const SECOND: u64 = 24_000_000;
/// No other program has submitted for this long: at first, and at most, once each time another
/// took a raised target back has doubled it. A target held for `G15_SPARE_GOOD` starts afresh.
const G15_SPARE_ALONE: u64 = SECOND;
const G15_SPARE_ALONE_MAX: u64 = 64 * SECOND;
const G15_SPARE_GOOD: u64 = 60 * SECOND;
/// A frame late within this time of a raised target may still be that target's.
const G15_SPARE_AFTER: u64 = 4 * SECOND;
/// The firmware has taken a change by then: it looks at each power sample, 8 ms apart.
const G15_SPARE_TAKEN: u64 = SECOND / 40;

/// What the firmware's controllers were last told.
#[derive(Copy, Clone, PartialEq, Eq)]
#[repr(u32)]
enum Told {
    /// The device tree's target, the governor on: as at boot.
    Normal,
    /// `G15_SPARE_TARGET`.
    Spare,
    /// The device tree's target, the governor's ceiling off.
    Late,
}

/// Whose submissions they are, and what the firmware was told.
#[pin_data]
pub(crate) struct G15Spare {
    /// The program that submitted last, and when that last changed (`ap_ticks`).
    program: AtomicU32,
    changed: AtomicU64,
    /// How long it has to have been alone.
    alone: AtomicU64,
    /// `Told`, changed under `lock`, as is all below.
    told: AtomicU32,
    /// When the target was last raised, and last taken back.
    raised: AtomicU64,
    lowered: AtomicU64,
    /// When to see whether the firmware took it back (0: it did).
    check: AtomicU64,
    #[pin]
    lock: Mutex<()>,
}

impl G15Spare {
    pub(super) fn new() -> impl PinInit<Self> {
        pin_init!(Self {
            program: AtomicU32::new(0),
            changed: AtomicU64::new(0),
            alone: AtomicU64::new(G15_SPARE_ALONE),
            told: AtomicU32::new(Told::Normal as u32),
            raised: AtomicU64::new(0),
            lowered: AtomicU64::new(0),
            check: AtomicU64::new(0),
            lock <- new_mutex!((), "g15_spare"),
        })
    }
}

/// The display's word; without its driver there is none.
fn display() -> Told {
    // SAFETY: Has no preconditions.
    match unsafe { bindings::apple_frame_spare() } {
        bindings::apple_frame_spare_APPLE_FRAME_SPARE_SOME => Told::Spare,
        bindings::apple_frame_spare_APPLE_FRAME_SPARE_LATE => Told::Late,
        _ => Told::Normal,
    }
}

#[versions(AGX)]
impl super::GpuManager::ver {
    /// Tells the firmware's controllers what the display says of the frames, at a submission of
    /// `program` (its thread group's ID).
    pub(crate) fn g15_spare(&self, program: u32) {
        let s = &self.g15.spare;
        let now = ap_ticks();
        if s.program.load(Ordering::Relaxed) != program {
            s.program.store(program, Ordering::Relaxed);
            s.changed.store(now, Ordering::Relaxed);
        }
        let since = |at: &AtomicU64| now.saturating_sub(at.load(Ordering::Relaxed));
        let mut want = Told::Normal;
        let mut alone = true;
        if G15_SPARE.load(Ordering::Relaxed) != 0 {
            want = display();
            alone = since(&s.changed) >= s.alone.load(Ordering::Relaxed);
            // A late frame matters only to a target that was raised for it.
            let raised = s.told.load(Ordering::Relaxed) != Told::Normal as u32
                || since(&s.lowered) < G15_SPARE_AFTER;
            if match want {
                Told::Spare => !alone,
                Told::Late => !raised,
                Told::Normal => false,
            } {
                want = Told::Normal;
            }
        }
        let check = s.check.load(Ordering::Relaxed);
        if s.told.load(Ordering::Relaxed) == want as u32 && (check == 0 || now < check) {
            return;
        }
        // Another submission that tells it now has read the same word.
        let Some(_guard) = s.lock.try_lock() else {
            return;
        };
        let told = s.told.load(Ordering::Relaxed);
        if told == want as u32 {
            // The firmware reads the target first and clears the doorbell last, so it can miss a
            // change that meets it in between: a raised target would stay.
            if s.check.load(Ordering::Relaxed) == check {
                let [set, fw, _] = self.g15_util_target(None);
                // A target set by hand since then is not one it missed.
                let missed = set == 0 && fw == G15_SPARE_TARGET;
                if missed {
                    self.g15_util_target(Some(0));
                }
                let again = if missed { now + G15_SPARE_TAKEN } else { 0 };
                s.check.store(again, Ordering::Relaxed);
            }
            return;
        }
        let target = if want == Told::Spare {
            s.raised.store(now, Ordering::Relaxed);
            s.check.store(0, Ordering::Relaxed);
            G15_SPARE_TARGET
        } else {
            s.check.store(now + G15_SPARE_TAKEN, Ordering::Relaxed);
            0
        };
        if told == Told::Spare as u32 {
            s.lowered.store(now, Ordering::Relaxed);
            if want == Told::Normal && !alone {
                let next = if since(&s.raised) < G15_SPARE_GOOD {
                    (2 * s.alone.load(Ordering::Relaxed)).min(G15_SPARE_ALONE_MAX)
                } else {
                    G15_SPARE_ALONE
                };
                s.alone.store(next, Ordering::Relaxed);
            }
        }
        self.g15_se_governor(Some(want != Told::Late));
        self.g15_util_target(Some(target));
        s.told.store(want as u32, Ordering::Relaxed);
        match want {
            Told::Spare => G15_SPARE_RAISED.fetch_add(1, Ordering::Relaxed),
            Told::Late => G15_SPARE_LATE.fetch_add(1, Ordering::Relaxed),
            Told::Normal => 0,
        };
    }
}
