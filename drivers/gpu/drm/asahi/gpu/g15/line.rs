// SPDX-License-Identifier: GPL-2.0-only

//! The lines for a render channel pair and for a place at the firmware.
//!
//! Render pairs are few (63 parameter buffer IDs, 127 stamp indices), and a
//! queue keeps its own while it submits (`g15_rd_steal`). Once all are busy,
//! whoever is short of one gets in line: a queue whose pass is held back, or
//! a compute queue's first submission. A pair that comes free is the first
//! one's in line. A busy queue that had its pair for `G15_RD_TURN_MS` gives
//! it up at its next submission, one queue for each that waits: the
//! submission is held back behind those in line, and the pair goes once the
//! passes rung on it are done. So every pass gets its turn, whatever the
//! other clients keep busy.
//!
//! The firmware runs no more than 19 3D jobs of clients at once, and with many
//! more render queues busy than that some get next to nothing. So `G15Places`
//! lets only so many have passes there, in a line of the same rules.

use super::*;

/// How long a queue in line waits for each pair more that is asked back for
/// it: the first queue asked may have a long backlog of passes rung.
const G15_LINE_ASK_MS: i64 = 100;

/// One in line.
struct G15Waiter {
    id: u64,
    want: G15Prio,
    since: Instant<Monotonic>,
    /// The priority of the pair it still has and gives up; None once that is
    /// gone, or for one that never had it.
    gives: Option<G15Prio>,
}

/// Those in line, the first to come first.
#[derive(Default)]
struct G15Waiters {
    next: u64,
    list: KVec<G15Waiter>,
}

#[pin_data]
pub(super) struct G15Line {
    /// How many are in line. With none, the rule, a submission reads no more.
    len: AtomicU32,
    #[pin]
    waiters: Mutex<G15Waiters>,
}

/// A place in line, given up when dropped.
pub(super) struct G15Place {
    line: Arc<G15Line>,
    id: u64,
}

impl Drop for G15Place {
    fn drop(&mut self) {
        let mut w = self.line.waiters.lock();
        if let Some(i) = w.list.iter().position(|e| e.id == self.id) {
            let _ = w.list.remove(i);
        }
        self.line.len.store(w.list.len() as u32, Ordering::Relaxed);
    }
}

impl G15Line {
    pub(super) fn new() -> Result<Arc<G15Line>> {
        Arc::pin_init(
            pin_init!(G15Line {
                len: AtomicU32::new(0),
                waiters <- new_mutex!(G15Waiters::default(), "g15_line"),
            }),
            GFP_KERNEL,
        )
    }

    pub(super) fn is_empty(&self) -> bool {
        self.len.load(Ordering::Relaxed) == 0
    }

    /// Gets in line for a pair that serves `want`, giving up one of priority
    /// `gives` if it has one.
    pub(super) fn join(
        self: &Arc<Self>,
        want: G15Prio,
        gives: Option<G15Prio>,
    ) -> Result<G15Place> {
        let mut w = self.waiters.lock();
        let id = w.next;
        w.list.push(
            G15Waiter {
                id,
                want,
                since: Instant::<Monotonic>::now(),
                gives,
            },
            GFP_KERNEL,
        )?;
        w.next += 1;
        self.len.store(w.list.len() as u32, Ordering::Relaxed);
        Ok(G15Place {
            line: self.clone(),
            id,
        })
    }

    /// Whether the one at `place`, or a newcomer, may take a pair for `want`:
    /// no one before it waits for it. One of a privileged priority passes the
    /// others, as a pair they wait for may not serve them (`G15Prio::serves`)
    /// where it serves it.
    pub(super) fn first(&self, place: Option<&G15Place>, want: G15Prio) -> bool {
        self.is_empty()
            || !self
                .waiters
                .lock()
                .before(place)
                .any(|e| e.gives.is_none() && (want.row() != 0 || e.want.row() == 0))
    }

    /// Whether the queue at `place`, or one not in line, is to give up its
    /// pair of priority `pair`: more pairs are owed to those before it that
    /// the pair serves than queues before it give up.
    pub(super) fn owed(&self, place: Option<&G15Place>, pair: G15Prio) -> bool {
        let w = self.waiters.lock();
        let (mut owed, mut given) = (0, 0);
        for e in w.before(place) {
            match e.gives {
                Some(_) => given += 1,
                None if pair.serves(e.want) => {
                    owed += 1 + e.since.elapsed().as_millis() / G15_LINE_ASK_MS;
                }
                None => {}
            }
        }
        owed > given
    }
}

impl G15Waiters {
    /// Those before `place` in line, all of them for one not in it.
    fn before(&self, place: Option<&G15Place>) -> impl Iterator<Item = &G15Waiter> {
        let id = place.map(|p| p.id);
        self.list.iter().take_while(move |e| Some(e.id) != id)
    }
}

impl G15Place {
    /// The pair the queue gave up is gone: it waits for one now.
    pub(super) fn gave(&self) {
        let mut w = self.line.waiters.lock();
        if let Some(e) = w.list.iter_mut().find(|e| e.id == self.id) {
            e.gives = None;
        }
    }

    /// How long it has been in line.
    pub(super) fn waited(&self) -> Delta {
        let w = self.line.waiters.lock();
        w.list
            .iter()
            .find(|e| e.id == self.id)
            .map_or(Delta::ZERO, |e| e.since.elapsed())
    }
}

/// How many render queues may have passes at the firmware at once.
///
/// It gives a 3D job one of 21 slots, two of them kept from a job above stage
/// 0 (27.3: `sub_FFFFFC0000016810`): with no more busy queues than the 19 that
/// are left each finds one. Past them it stores jobs to run others and tries
/// the queues with none started first (`sub_FFFFFC0000021600`). Measured, 26
/// busy queues still got equal shares, while 4 of 28, 8 of 32 and 26 of 63 got
/// next to nothing; which rule leaves those out is not known. Compute queues
/// all had theirs, up to 63, so they have no limit.
const G15_RD_PLACES: u32 = 18;

/// The places at the firmware for render queues.
pub(super) struct G15Places {
    /// How many queues have one.
    taken: AtomicU32,
    /// The queues that wait for one or are to give theirs up.
    pub(super) line: Arc<G15Line>,
}

impl G15Places {
    pub(super) fn new() -> Result<Arc<G15Places>> {
        Ok(Arc::new(
            G15Places {
                taken: AtomicU32::new(0),
                line: G15Line::new()?,
            },
            GFP_KERNEL,
        )?)
    }

    pub(super) fn taken(&self) -> u32 {
        self.taken.load(Ordering::Relaxed)
    }
}

/// A queue's passes at the firmware, and the runs that ring them: with any,
/// the queue has a place.
pub(super) struct G15Passes {
    n: AtomicU32,
    places: Arc<G15Places>,
}

impl G15Passes {
    pub(super) fn new(places: Arc<G15Places>) -> Result<Arc<G15Passes>> {
        Ok(Arc::new(
            G15Passes {
                n: AtomicU32::new(0),
                places,
            },
            GFP_KERNEL,
        )?)
    }

    pub(super) fn any(&self) -> bool {
        self.n.load(Ordering::Relaxed) != 0
    }
}

/// One of a queue's passes at the firmware, or a run that rings them. The
/// queue's place goes with the last. No lock: a pass that ends and one that
/// begins meet in the two counts alone, where the place of the first may still
/// count as the second takes one, which then waits for the poller's next pass.
pub(crate) struct G15Busy(Arc<G15Passes>);

impl G15Busy {
    /// One more of a queue whose work is `w`, whose lock the caller holds, and
    /// whether the queue took a place for it. None when it needs one and none
    /// is free, unless it is of a stage-0 priority: its jobs may take any slot
    /// and are never stored, so it only counts.
    pub(super) fn new(w: &Arc<G15Passes>, stage0: bool) -> Option<(G15Busy, bool)> {
        let first = w.n.fetch_add(1, Ordering::Relaxed) == 0;
        if first {
            let room = |n: u32| (stage0 || n < G15_RD_PLACES).then_some(n + 1);
            let r = w
                .places
                .taken
                .fetch_update(Ordering::Relaxed, Ordering::Relaxed, room);
            if r.is_err() {
                w.n.fetch_sub(1, Ordering::Relaxed);
                return None;
            }
        }
        Some((G15Busy(w.clone()), first))
    }

    /// One more, of the same queue.
    pub(super) fn again(&self) -> G15Busy {
        self.0.n.fetch_add(1, Ordering::Relaxed);
        G15Busy(self.0.clone())
    }
}

impl Drop for G15Busy {
    fn drop(&mut self) {
        if self.0.n.fetch_sub(1, Ordering::Relaxed) == 1 {
            self.0.places.taken.fetch_sub(1, Ordering::Relaxed);
        }
    }
}
