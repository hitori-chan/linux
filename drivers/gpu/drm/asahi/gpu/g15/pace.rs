// SPDX-License-Identifier: GPL-2.0-only

//! A ceiling on the GPU's state for a program that keeps a pace of its own.
//!
//! A game that shows 60 pictures a second by its own cap shows no more of them at the top clock,
//! and pays for it: the energy of a cycle falls with every state. Nothing in the GPU's load says
//! that it is capped. Elden Ring keeps the GPU 96 % busy at its cap, 98 % at the lowest clock that
//! still holds it, as much as a game that the GPU does hold back. So the firmware's utilization
//! controller, which asks for 80 %, stays at the top.
//!
//! The pictures say it. A pace that is a whole number of refreshes to one part in a hundred is a
//! cap's; any other that stays the same from one look at it to the next may be. (One that the GPU
//! sets is found out by the first step down, and the tries grow rare.) Then the ceiling goes down
//! by a quarter of a state at a time, and the pictures are timed against the pace they had without
//! it. Three refreshes behind, and it is off at once; the next time it stops half a state higher,
//! or more if that is not enough either, and tries lower only after a wait that doubles with each
//! try that failed.
//!
//! The fast CPU clusters get a ceiling of their own first (`cpuceil::PACED_KHZ`): such a game runs
//! its CPU work in bursts at a clock its frame does not need either. The pictures judge it as they
//! judge the GPU's: alone for `PROVE` at first, and off for a wait that doubles when it costs
//! pictures, as it does in a game whose frame the CPU sets. Under both, a loss is laid to it unless
//! the GPU's own new step stands beside it, and it goes alone: a moment of more CPU work must not
//! cost the GPU's ceiling, which is worth several times as much. A loss that goes on without it is
//! the GPU's, and the CPU's comes back as it was.
//!
//! Nothing here touches the hardware: `look()` gets what was seen and answers with the ceilings.

/// A refresh of the internal panel at its highest rate; all times are in us.
const REFRESH: u64 = 1_000_000 / 120;
/// The slowest pace that counts, in refreshes a picture.
const SLOWEST: u64 = 4;
/// The pace is known after this long, and looked at again each time.
const WINDOW: u64 = 4_000_000;
/// No picture for this long is a pause: the pace starts anew.
const PAUSE: u64 = 250_000;
/// This far behind the pace the ceiling costs pictures. One picture counts for two refreshes at
/// most: a longer one is a hitch (a shader compiled, a level loaded), which no clock mends.
const BEHIND: u64 = 3 * REFRESH;
const HITCH: u64 = 2 * REFRESH;
/// The steps down, in states x 100, and how far apart they are.
const DOWN: u32 = 25;
const STEP: u64 = 2_000_000;
/// A loss this soon after a step is the step's, and the wait doubles; one later is a heavier
/// load's.
const TRIED: u64 = 16_000_000;
/// After a loss: this much higher, twice as much each time the ceiling then costs pictures again
/// at once, and lower only after a wait, half as long again once a load holds where it had failed.
const BACK: u32 = 50;
const BACK_MAX: u32 = 400;
const WAIT: u64 = 4_000_000;
const WAIT_MAX: u64 = 256_000_000;
/// The CPU's ceiling is judged alone for this long before the GPU's comes beside it, until it has
/// passed once. Having held for this many times its last wait it starts from the shortest again.
const PROVE: u64 = 8_000_000;
const HELD: u64 = 16;
/// A loss this soon after the CPU's ceiling went for one is the same, so it was not the CPU's.
const SAME: u64 = 2_000_000;
/// Under this busy share (%) there is room for a step without the wait, or `LIGHTER` under the
/// one of the last loss: a program whose CPU and GPU work in turn is late at any share.
const ROOM: u32 = 90;
/// No lower than the second state. Of all ceilings it did the same frames for the least energy of
/// the whole machine, though the GPU itself then takes no less; the first is not measured.
const FLOOR: u32 = 200;
/// A program that waits for its flip with nothing queued falls to every second refresh when it
/// misses one, and shows a cap's pace too. So the ceiling is off for a moment now and then: such a
/// program then comes faster. Soon after the load became lighter, then each time twice as long
/// after.
const PEEK: u64 = 4_000_000;
const PEEK_MAX: u64 = 16_000_000;
const PEEK_FOR: u64 = 250_000;
/// One that had fallen a little behind its own clock comes faster too until it has caught up: only
/// one that still does after this long has no cap.
const PEEK_SURE: u64 = 750_000;
/// The load is lighter when the busy share is this much (%) under what it was at the last look.
const LIGHTER: u32 = 10;

/// What a look sees.
pub(super) struct Seen {
    /// The internal panel's pictures so far (it wraps), and when the last one was swapped.
    pub(super) count: u32,
    pub(super) at: u64,
    pub(super) now: u64,
    /// Pictures of other displays, and those that no GPU drew (a decoded video).
    pub(super) others: u32,
    /// One program alone submits, whose pictures they then are.
    pub(super) alone: bool,
    /// The last power sample's busy share (%), and the state x 100 the controller asks for.
    pub(super) busy: u32,
    pub(super) demand: u32,
    /// The CPU's ceiling may be used, and whether a thread fills its CPU.
    pub(super) cpu: bool,
    pub(super) filled: bool,
}

pub(super) struct Pace {
    /// The highest state x 100: no ceiling.
    top: u32,
    cap: u32,
    /// Where the ceiling goes once the pace is known, and how low without a trial.
    next: u32,
    low: u32,
    /// The last picture seen, and the one the window began with.
    count: u32,
    at: u64,
    others: u32,
    from_count: u32,
    from: u64,
    /// The time from picture to picture without a ceiling, 0 while not known, and the last
    /// window's that was no pace.
    pace: u64,
    mean: u64,
    behind: u64,
    /// The busy share x 16, a mean of the last looks under the ceiling, and under which there is
    /// room for a step.
    busy: u32,
    room: u32,
    /// When the last step was, when the next trial may be, and how long the wait after it is.
    stepped: u64,
    again: u64,
    wait: u64,
    /// How much higher the ceiling comes back, whether the last step was its return, and the
    /// ceiling of the last loss.
    back: u32,
    returned: bool,
    failed: u32,
    /// The CPU's ceiling: on, the last step, one that has passed; when its next trial may be, how
    /// long the wait after it is, the first trial since the last loss, and when that was, with
    /// whether the ceiling had passed before it.
    cpu: bool,
    cpu_step: bool,
    cpu_passed: bool,
    cpu_again: u64,
    cpu_wait: u64,
    cpu_since: u64,
    cpu_lost: u64,
    cpu_had: bool,
    /// The ceiling is off for a look at the pace since then, or was last.
    peeked: u64,
    peeking: bool,
    /// How long after the last look the next one is, and the busy share x 16 then.
    peek_wait: u64,
    peek_busy: u32,
    /// How often it went down, and how often it was found to cost pictures.
    pub(super) steps: u32,
    pub(super) lost: u32,
}

impl Pace {
    pub(super) const fn new(top: u32) -> Self {
        Self {
            top,
            cap: top,
            next: top,
            low: FLOOR,
            count: 0,
            at: 0,
            others: 0,
            from_count: 0,
            from: 0,
            pace: 0,
            mean: 0,
            behind: 0,
            busy: 0,
            room: 16 * ROOM,
            stepped: 0,
            again: 0,
            wait: WAIT,
            back: BACK,
            returned: false,
            failed: 0,
            cpu: false,
            cpu_step: false,
            cpu_passed: false,
            cpu_again: 0,
            cpu_wait: WAIT,
            cpu_since: 0,
            cpu_lost: 0,
            cpu_had: false,
            peeked: 0,
            peeking: false,
            peek_wait: PEEK,
            peek_busy: 0,
            steps: 0,
            lost: 0,
        }
    }

    /// The ceiling to run with, in states x 100.
    pub(super) fn cap(&self) -> u32 {
        if self.peeking {
            self.top
        } else {
            self.cap
        }
    }

    /// Whether to run with the CPU's ceiling.
    pub(super) fn cpu(&self) -> bool {
        self.cpu && !self.peeking
    }

    fn under(&self) -> bool {
        self.cap < self.top || self.cpu
    }

    /// Off, until the pace is known again; then the ceiling is `next`, after the CPU's.
    fn lift(&mut self, seen: &Seen, next: u32) {
        self.next = next;
        self.cap = self.top;
        self.cpu = false;
        self.cpu_step = false;
        self.mean = 0;
        self.pace = 0;
        self.behind = 0;
        self.peeking = false;
        self.window(seen);
        self.count = seen.count;
        self.at = seen.at;
        self.others = seen.others;
    }

    fn window(&mut self, seen: &Seen) {
        self.from_count = seen.count;
        self.from = seen.at;
    }

    fn step(&mut self, at: u64, cap: u32) {
        self.returned = self.cap == self.top && self.next < self.top;
        self.cap = cap;
        self.cpu_step = false;
        self.stepped = at;
        self.steps = self.steps.wrapping_add(1);
    }

    /// One look, at a submission.
    pub(super) fn look(&mut self, seen: &Seen) {
        let time = seen.at.saturating_sub(self.at);
        let kept = if self.cap < self.top {
            self.cap
        } else {
            self.next
        };
        if !seen.alone
            || seen.others != self.others
            || time > PAUSE
            || seen.now.saturating_sub(seen.at) > PAUSE
        {
            self.lift(seen, kept);
            return;
        }
        if !seen.cpu {
            self.no_cpu();
        } else if self.cpu && seen.filled {
            self.cpu_failed(seen.at);
        }
        if !self.peeking {
            self.busy = self.busy - self.busy / 16 + seen.busy.min(100);
            if self.busy + 16 * LIGHTER < self.peek_busy {
                self.peek_busy = self.busy;
                self.peek_wait = PEEK;
            }
        }
        let shown = u64::from(seen.count.wrapping_sub(self.count));
        if shown == 0 {
            return;
        }
        self.count = seen.count;
        self.at = seen.at;

        if self.pace != 0 {
            let due = shown * self.pace;
            let due = due + due / 256;
            self.behind = if time > due {
                self.behind + (time - due).min(HITCH)
            } else {
                self.behind.saturating_sub(due - time)
            };
            if self.behind > BEHIND {
                if self.peeking || !self.under() {
                    self.lift(seen, kept);
                } else {
                    self.lose(seen);
                }
                return;
            }
        }
        if self.peeking {
            self.peek(seen);
            return;
        }
        let span = seen.at.saturating_sub(self.from);
        if span >= WINDOW {
            let mean = span / u64::from(seen.count.wrapping_sub(self.from_count)).max(1);
            let every = (mean + REFRESH / 2) / REFRESH;
            let due = every * REFRESH;
            let slow = mean > SLOWEST * REFRESH + REFRESH / 4;
            let capped = if self.pace != 0 {
                mean.abs_diff(self.pace) <= self.pace / 100
            } else {
                mean.abs_diff(due) <= due / 100 || mean.abs_diff(self.mean) <= mean / 200
            };
            if slow || !capped {
                self.lift(seen, kept);
                self.mean = mean;
                return;
            }
            if self.pace == 0 {
                self.pace = mean;
                self.peeked = seen.at;
            }
            self.window(seen);
        }
        if self.pace != 0 && seen.at.saturating_sub(self.stepped) >= STEP {
            self.lower(seen);
        }
        if self.under()
            && self.pace > REFRESH + REFRESH / 32
            && seen.at.saturating_sub(self.peeked) >= self.peek_wait
        {
            self.peek_wait = (2 * self.peek_wait).min(PEEK_MAX);
            self.peek_busy = self.busy;
            self.peeking = true;
            self.peeked = seen.at;
            self.window(seen);
        }
    }

    /// The pictures fell behind under the ceiling.
    fn lose(&mut self, seen: &Seen) {
        let soon = seen.at.saturating_sub(self.stepped) < TRIED;
        self.lost = self.lost.wrapping_add(1);
        let gpu = soon && !self.returned && !self.cpu_step && self.cpu_wait == WAIT;
        if self.cpu && !gpu {
            // The CPU's alone: the pace stands, and so does the GPU's.
            self.cpu_failed(seen.at);
            self.behind = 0;
            self.window(seen);
            return;
        }
        if self.cpu_lost != 0 && seen.at.saturating_sub(self.cpu_lost) < SAME {
            self.cpu_passed = self.cpu_had;
            self.cpu_again = 0;
            self.cpu_wait = (self.cpu_wait / 2).max(WAIT);
        }
        self.back = if soon && self.returned {
            (2 * self.back).min(BACK_MAX)
        } else {
            BACK
        };
        if soon && !self.returned {
            self.wait = (2 * self.wait).min(WAIT_MAX);
        }
        self.failed = self.cap;
        self.room = self.busy.saturating_sub(16 * LIGHTER).min(16 * ROOM);
        self.low = (self.cap + self.back).min(self.top);
        self.again = seen.at + self.wait;
        self.lift(seen, self.low);
    }

    /// No ceiling on the CPU, and nothing learnt of one.
    fn no_cpu(&mut self) {
        self.cpu = false;
        self.cpu_step = false;
        self.cpu_passed = false;
        self.cpu_again = 0;
        self.cpu_wait = WAIT;
    }

    /// The CPU's ceiling goes, is not tried for a while, and has to pass again.
    fn cpu_failed(&mut self, at: u64) {
        self.cpu = false;
        self.cpu_step = false;
        self.cpu_had = self.cpu_passed;
        self.cpu_lost = at;
        self.cpu_passed = false;
        if at.saturating_sub(self.cpu_since) >= HELD * self.cpu_wait {
            self.cpu_wait = WAIT;
        }
        self.cpu_again = at + self.cpu_wait;
        self.cpu_wait = (2 * self.cpu_wait).min(WAIT_MAX);
    }

    /// The pace held for a step's time.
    fn lower(&mut self, seen: &Seen) {
        if !self.cpu && seen.cpu && !seen.filled && seen.at >= self.cpu_again {
            self.cpu = true;
            self.cpu_step = true;
            if !self.cpu_passed {
                self.cpu_since = seen.at;
            }
            self.stepped = seen.at;
            self.steps = self.steps.wrapping_add(1);
            return;
        }
        if self.cpu && !self.cpu_passed {
            if seen.at.saturating_sub(self.stepped) < PROVE {
                return;
            }
            self.cpu_passed = true;
        }
        if self.cap == self.top {
            let from = if self.next < self.top {
                self.next + DOWN
            } else {
                seen.demand.min(self.top)
            };
            let cap = from.saturating_sub(DOWN).max(self.low);
            if cap < self.top {
                self.step(seen.at, cap);
            } else if seen.at >= self.again {
                self.lower_low(seen);
            }
        } else if self.cap > self.low {
            self.step(seen.at, self.cap.saturating_sub(DOWN).max(self.low));
        } else if self.cap > FLOOR
            && (seen.at >= self.again
                // A look without the ceiling leaves the mean low for a moment.
                || self.busy < self.room && seen.at.saturating_sub(self.peeked) >= STEP)
        {
            self.lower_low(seen);
        }
    }

    fn lower_low(&mut self, seen: &Seen) {
        if self.cap <= self.failed {
            self.wait = (self.wait / 2).max(WAIT);
            self.room = 16 * ROOM;
            self.failed = 0;
        }
        self.low = self.low.saturating_sub(DOWN).max(FLOOR);
        self.again = seen.at + self.wait;
        self.step(seen.at, self.low);
    }

    /// The end of a look without the ceiling: a program that comes faster has no cap.
    fn peek(&mut self, seen: &Seen) {
        let span = seen.at.saturating_sub(self.from);
        if span < PEEK_FOR {
            return;
        }
        let shown = u64::from(seen.count.wrapping_sub(self.from_count)).max(1);
        let faster = span / shown < self.pace - self.pace / 16;
        if faster && seen.at.saturating_sub(self.peeked) < PEEK_SURE {
            self.window(seen);
            return;
        }
        self.peeking = false;
        if faster {
            // Another load than the one of the losses so far.
            self.wait = WAIT;
            self.room = 16 * ROOM;
            self.failed = 0;
            self.back = BACK;
            self.low = FLOOR;
            self.no_cpu();
            self.lift(seen, self.top);
        } else {
            self.window(seen);
        }
    }
}
