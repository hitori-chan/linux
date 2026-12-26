// SPDX-License-Identifier: GPL-2.0-only

//! The line for a render channel pair.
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
