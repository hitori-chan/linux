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
//!
//! The governor itself costs frames too. It slows a load that leaves gaps until the longest is
//! 1.4 ms, and a program that waits for its refresh leaves a gap of a whole refresh for each one
//! it misses: more slack to the governor, which holds the clock that made it miss. A menu is enough
//! to engage it, and nothing in the game behind the menu lets it go. Whether a program is slow by
//! its own cap or by the governor shows only without the governor. So while its ceiling is under
//! what the utilization controller asks for, it is lifted for a moment, and the pictures shown in a
//! second are counted before and after. If they are more, it stays lifted for as long as the load
//! asks for more than that ceiling; if not, it is back, and the next trial waits longer. A program
//! whose pace still comes up by itself is not tried, nor one that shows the panel's every refresh:
//! the governor's clock is then the cheaper of two that do the same.
//!
//! The pictures so won cost more than their share: Grim Dawn shows 8 % more of them for 30 % more
//! energy each. So the governor is lifted only while the charger feeds the machine.
//!
//! A program with a pace of its own gets a ceiling on the GPU's state besides (`pace.rs`): also one
//! program alone.

use super::{
    pace::{Pace, Seen},
    *, //
};
use kernel::{
    bindings,
    error::to_result,
    types::Opaque, //
};

/// Debugfs `asahi/g15_spare`: `G15_SPARE_ROOM`, the target follows the frames; `G15_SPARE_TRY`,
/// the governor is tried; `G15_SPARE_PACE`, a ceiling for a program with a pace of its own;
/// `G15_SPARE_PACE_CPU`, one on the CPU too for such a program. All by default, but on the T6034
/// alone (the probe clears it elsewhere).
pub(crate) static G15_SPARE: AtomicU32 =
    AtomicU32::new(G15_SPARE_ROOM | G15_SPARE_TRY | G15_SPARE_PACE | G15_SPARE_PACE_CPU);
const G15_SPARE_ROOM: u32 = 1;
const G15_SPARE_TRY: u32 = 2;
const G15_SPARE_PACE: u32 = 4;
const G15_SPARE_PACE_CPU: u32 = 8;
/// How often the target was raised, and how often a late frame took it back.
pub(crate) static G15_SPARE_RAISED: AtomicU32 = AtomicU32::new(0);
pub(crate) static G15_SPARE_LATE: AtomicU32 = AtomicU32::new(0);
/// How often the governor was tried, and how often it was found to cost pictures.
pub(crate) static G15_SPARE_TRIED: AtomicU32 = AtomicU32::new(0);
pub(crate) static G15_SPARE_LIFTED: AtomicU32 = AtomicU32::new(0);
/// The ceiling for a program's own pace, in states x 100 (0: none now), how often it went
/// down, and how often it was found to cost pictures.
pub(crate) static G15_PACE_CAP: AtomicU32 = AtomicU32::new(0);
pub(crate) static G15_PACE_STEPS: AtomicU32 = AtomicU32::new(0);
pub(crate) static G15_PACE_LOST: AtomicU32 = AtomicU32::new(0);
/// Whether the charger feeds the machine (`G15Mains`).
pub(crate) static G15_SPARE_MAINS: AtomicBool = AtomicBool::new(false);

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

/// The governor's trial. Looks are a second apart; two much further apart are no pair.
const G15_TRY_LOOK: u64 = SECOND;
const G15_TRY_PAUSE: u64 = 2 * SECOND;
/// The load: the GPU busy at least this much (%), this many pictures in ten seconds. A desktop
/// is not that busy at the lowest clock.
const G15_TRY_BUSY: u32 = 85;
const G15_TRY_RATE: u32 = 200;
/// The pictures that make a difference: a part of the rate, and three in a second.
const G15_TRY_PART: u32 = 25;
const G15_TRY_LEAST: u32 = 30;
/// The internal panel's highest rate, in ten seconds.
const G15_TRY_FULL: u32 = 1200;
/// After a trial that changed nothing the next one waits, each time twice as long.
const G15_TRY_WAIT: u64 = 16 * SECOND;
const G15_TRY_WAIT_MAX: u64 = 256 * SECOND;
/// The load asks for no more than the ceiling had been for this many looks: the governor is back.
/// Twice as many, at most `G15_TRY_LESS_MAX`, each time it costs pictures again so soon after.
const G15_TRY_LESS: u32 = 3;
const G15_TRY_LESS_MAX: u32 = 192;
const G15_TRY_SOON: u64 = 60 * SECOND;

/// How far apart the looks at the pace are: one a refresh.
const G15_PACE_LOOK: u64 = SECOND / 120;
/// No submission for this long under a ceiling: the poller takes it off.
const G15_PACE_IDLE: u64 = SECOND / 4;

/// How the governor's trial stands.
#[derive(Copy, Clone, PartialEq, Eq)]
enum Step {
    /// The governor is on.
    Watch,
    /// Its ceiling was lifted: the clock and the program's pace come up.
    Rise,
    /// The pictures are counted.
    Count,
    /// They were more: the ceiling stays lifted.
    Lifted,
}

/// What the last look saw.
struct Trial {
    step: Step,
    /// When it was (`ap_ticks`, 0: none), and the pictures shown until then.
    at: u64,
    shown: u32,
    /// The pictures in ten seconds that it saw (0: none).
    last: u32,
    /// Before the trial: the pictures in ten seconds, and the governor's ceiling.
    rate: u32,
    ceiling: u32,
    /// Looks in a row at which the load asked for no more than that ceiling, how many bring the
    /// governor back, and when they last did.
    less: u32,
    enough: u32,
    back: u64,
    /// Not before, and how long the next wait is.
    again: u64,
    wait: u64,
    /// The program's own pace, while the rule is on, and the program.
    pace: Option<(u32, Pace)>,
}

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
    /// When the governor's next look is due, and the pace's.
    look: AtomicU64,
    paced: AtomicU64,
    #[pin]
    lock: Mutex<Trial>,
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
            look: AtomicU64::new(0),
            paced: AtomicU64::new(0),
            lock <- new_mutex!(
                Trial {
                    step: Step::Watch,
                    at: 0,
                    shown: 0,
                    last: 0,
                    rate: 0,
                    ceiling: 0,
                    less: 0,
                    enough: G15_TRY_LESS,
                    back: 0,
                    again: 0,
                    wait: G15_TRY_WAIT,
                    pace: None,
                },
                "g15_spare"
            ),
        })
    }
}

/// Keeps `G15_SPARE_MAINS`: called at each change of a power supply, by the work that tells it, not
/// at a submission, which the SMC's answer would hold up.
#[pin_data(PinnedDrop)]
pub(crate) struct G15Mains {
    #[pin]
    nb: Opaque<bindings::notifier_block>,
}

// SAFETY: the notifier chain's own lock guards the block, which nothing else touches between its
// registration and its removal.
unsafe impl Send for G15Mains {}
// SAFETY: as above; a shared reference gives no access.
unsafe impl Sync for G15Mains {}

/// Asks the power supplies whether one that is no battery is online.
fn mains_look() {
    // SAFETY: Has no preconditions but a context that may sleep, which both callers are.
    let fed = unsafe { bindings::power_supply_is_system_supplied() } > 0;
    G15_SPARE_MAINS.store(fed, Ordering::Relaxed);
}

unsafe extern "C" fn mains_changed(
    _nb: *mut bindings::notifier_block,
    _event: c_ulong,
    _supply: *mut c_void,
) -> c_int {
    mains_look();
    bindings::NOTIFY_OK as c_int
}

impl G15Mains {
    pub(crate) fn new() -> Result<Pin<KBox<Self>>> {
        let new = KBox::pin_init(
            pin_init!(Self {
                nb <- Opaque::ffi_init(|nb: *mut bindings::notifier_block| {
                    // SAFETY: `nb` is valid for a write, and not registered yet.
                    unsafe {
                        nb.write(bindings::notifier_block {
                            notifier_call: Some(mains_changed),
                            next: core::ptr::null_mut(),
                            priority: 0,
                        })
                    }
                }),
            }),
            GFP_KERNEL,
        )?;
        // SAFETY: the block is initialized and pinned, and `drop` takes it off the chain.
        to_result(unsafe { bindings::power_supply_reg_notifier(new.nb.get()) })?;
        mains_look();
        Ok(new)
    }
}

#[pinned_drop]
impl PinnedDrop for G15Mains {
    fn drop(self: Pin<&mut Self>) {
        // SAFETY: a block that is not on the chain is refused; after it no call is under way.
        unsafe { bindings::power_supply_unreg_notifier(self.nb.get()) };
    }
}

/// The least pictures in ten seconds that are more than `rate`.
fn more_than(rate: u32) -> u32 {
    rate + (rate / G15_TRY_PART).max(G15_TRY_LEAST)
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
        if now >= s.look.load(Ordering::Relaxed) {
            if let Some(mut trial) = s.lock.try_lock() {
                // Another submission may have looked since.
                if now >= s.look.load(Ordering::Relaxed) {
                    s.look.store(now + G15_TRY_LOOK, Ordering::Relaxed);
                    self.g15_governor_look(now, &mut trial);
                }
            }
        }
        let since = |at: &AtomicU64| now.saturating_sub(at.load(Ordering::Relaxed));
        if now >= s.paced.load(Ordering::Relaxed) {
            if let Some(mut trial) = s.lock.try_lock() {
                if now >= s.paced.load(Ordering::Relaxed) {
                    s.paced.store(now + G15_PACE_LOOK, Ordering::Relaxed);
                    let alone = since(&s.changed) >= G15_SPARE_ALONE;
                    self.g15_pace_look(program, alone, &mut trial);
                }
            }
        }
        let mut want = Told::Normal;
        let mut alone = true;
        if G15_SPARE.load(Ordering::Relaxed) & G15_SPARE_ROOM != 0 {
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
        let Some(trial) = s.lock.try_lock() else {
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
        self.g15_se_governor(Some(want != Told::Late && trial.step == Step::Watch));
        self.g15_util_target(Some(target));
        s.told.store(want as u32, Ordering::Relaxed);
        match want {
            Told::Spare => G15_SPARE_RAISED.fetch_add(1, Ordering::Relaxed),
            Told::Late => G15_SPARE_LATE.fetch_add(1, Ordering::Relaxed),
            Told::Normal => 0,
        };
    }

    /// One look at the pace of the program that submits, a refresh or more after the last one.
    fn g15_pace_look(&self, program: u32, alone: bool, t: &mut Trial) {
        let top = 100 * (self.dyncfg.pwr.perf_states.len() as u32).saturating_sub(1);
        let old = t.pace.as_ref().map_or(top, |(_, p)| p.cap());
        let (cap, cpu) = if G15_SPARE.load(Ordering::Relaxed) & G15_SPARE_PACE == 0 {
            if t.pace.take().is_none() {
                return;
            }
            (top, false)
        } else {
            if t.pace.as_ref().is_none_or(|&(p, _)| alone && p != program) {
                t.pace = Some((program, Pace::new(top)));
            }
            let Some((_, pace)) = &mut t.pace else {
                return;
            };
            let (mut at, mut others) = (0, 0);
            // SAFETY: Both are valid for the write.
            let count = unsafe { bindings::apple_frames_panel(&mut at, &mut others) };
            // SAFETY: May be called anywhere but in NMI context.
            let now = unsafe { bindings::ktime_get() } as u64;
            // What the utilization controller asks for, and the last power sample's busy share.
            let [demand, busy] = self.g15_fw_words([0xbd0, 0x9ae0]);
            let (steps, lost) = (pace.steps, pace.lost);
            pace.look(&Seen {
                count,
                at: at / 1000,
                now: now / 1000,
                others,
                // The governor's trial counts pictures too, and needs the GPU's top. Under the
                // CPU's ceiling the GPU never waits: the pace is the GPU's own.
                alone: alone
                    && matches!(t.step, Step::Watch | Step::Lifted)
                    && crate::cpuceil::IN_FORCE.load(Ordering::Relaxed) == 0,
                busy,
                demand,
                cpu: G15_SPARE.load(Ordering::Relaxed) & G15_SPARE_PACE_CPU != 0,
                filled: crate::cpuceil::FILLED.load(Ordering::Relaxed),
            });
            G15_PACE_STEPS.fetch_add(pace.steps.wrapping_sub(steps), Ordering::Relaxed);
            G15_PACE_LOST.fetch_add(pace.lost.wrapping_sub(lost), Ordering::Relaxed);
            (pace.cap(), pace.cpu())
        };
        if cap != old {
            self.g15_state_cap(cap);
        }
        let cap = if cap == top { 0 } else { cap };
        let turned = (G15_PACE_CAP.swap(cap, Ordering::Relaxed) == 0) != (cap == 0);
        if crate::cpuceil::PACED.swap(cpu, Ordering::Relaxed) != cpu || turned {
            // cpuceil.rs acts on it now: this submission's own kick came before the look.
            self.g15_kick(false);
        }
    }

    /// The ceiling goes when no submission has come for a while and the GPU still works: a long
    /// job of a program that shows nothing meanwhile. For the poller's pass.
    pub(super) fn g15_pace_idle(&self) {
        let s = &self.g15.spare;
        let none = G15_PACE_CAP.load(Ordering::Relaxed) == 0
            && !crate::cpuceil::PACED.load(Ordering::Relaxed);
        if none || ap_ticks().saturating_sub(s.paced.load(Ordering::Relaxed)) < G15_PACE_IDLE {
            return;
        }
        if let Some(mut trial) = s.lock.try_lock() {
            self.g15_pace_look(s.program.load(Ordering::Relaxed), false, &mut trial);
        }
    }

    /// One look at the governor, about a second after the last one.
    fn g15_governor_look(&self, now: u64, t: &mut Trial) {
        // SAFETY: Has no preconditions.
        let shown = unsafe { bindings::apple_frames_shown() };
        let ticks = now.saturating_sub(t.at);
        let pictures = u64::from(shown.wrapping_sub(t.shown));
        let rate = (pictures * 10 * SECOND / ticks.max(1)) as u32;
        let paused = t.at == 0 || ticks > G15_TRY_PAUSE;
        // The better of two looks: a pace that dips and comes back has gained nothing.
        let pace = rate.max(t.last);
        let steady = !paused && t.last != 0 && rate < more_than(t.last);
        t.at = now;
        t.shown = shown;
        t.last = if paused { 0 } else { rate };

        let [set, engaged, _, ceiling, demand, _] = self.g15_se_governor(None);
        let late = self.g15.spare.told.load(Ordering::Relaxed) == Told::Late as u32;
        let off = G15_SPARE.load(Ordering::Relaxed) & G15_SPARE_TRY == 0
            || !G15_SPARE_MAINS.load(Ordering::Relaxed);
        if off || paused {
            let watched = t.step == Step::Watch;
            t.step = Step::Watch;
            t.again = 0;
            t.wait = G15_TRY_WAIT;
            t.enough = G15_TRY_LESS;
            t.back = 0;
            if off && watched {
                // The governor's switch is then the debugfs file's alone.
                return;
            }
        } else {
            t.step = match t.step {
                Step::Watch => {
                    let [_, _, busy] = self.g15_util_target(None);
                    if engaged != 0
                        && ceiling < demand
                        && busy >= G15_TRY_BUSY
                        && rate >= G15_TRY_RATE
                        && steady
                        && more_than(pace) <= G15_TRY_FULL
                        && now >= t.again
                        && !late
                    {
                        t.rate = pace;
                        t.ceiling = ceiling;
                        G15_SPARE_TRIED.fetch_add(1, Ordering::Relaxed);
                        Step::Rise
                    } else {
                        Step::Watch
                    }
                }
                Step::Rise => Step::Count,
                Step::Count => {
                    if rate >= more_than(t.rate) {
                        t.enough = if t.back != 0 && now.saturating_sub(t.back) < G15_TRY_SOON {
                            (2 * t.enough).min(G15_TRY_LESS_MAX)
                        } else {
                            G15_TRY_LESS
                        };
                        t.less = 0;
                        t.wait = G15_TRY_WAIT;
                        G15_SPARE_LIFTED.fetch_add(1, Ordering::Relaxed);
                        Step::Lifted
                    } else {
                        t.again = now + t.wait;
                        t.wait = (2 * t.wait).min(G15_TRY_WAIT_MAX);
                        Step::Watch
                    }
                }
                Step::Lifted => {
                    t.less = if demand <= t.ceiling { t.less + 1 } else { 0 };
                    if t.less < t.enough {
                        Step::Lifted
                    } else {
                        t.back = now;
                        Step::Watch
                    }
                }
            };
        }
        let on = t.step == Step::Watch && !late;
        if (set != 0) != on {
            self.g15_se_governor(Some(on));
        }
    }
}
