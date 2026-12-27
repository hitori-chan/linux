// SPDX-License-Identifier: GPL-2.0-only

//! What the driver keeps for one client, a DRM file: its GPU time, and its
//! share of what all clients' work comes from.
//!
//! The job records' heaps and the target memory's are the kernel's, of a
//! fixed size, and the compute channels are few: once one is used up every
//! client's submissions fail. So a client takes more of one only while it then
//! holds no more than is left for others: half of it alone, a third beside
//! another that does the same. Whoever comes next finds as much as the largest
//! holder has. Of the channels, which a program with many contexts needs, it
//! may hold 15 times what is left.

use core::sync::atomic::{
    AtomicU64,
    AtomicUsize,
    Ordering, //
};
use kernel::{
    mm::Mm,
    new_condvar, new_mutex,
    page::PAGE_SIZE,
    prelude::*,
    sync::{
        aref::ARef,
        Arc,
        CondVar,
        Mutex, //
    },
};

/// What clients share.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Pool {
    /// Commands submitted and not complete: their records in the `job` and
    /// `job_fw` heaps.
    Commands,
    /// Bytes of render passes' target memory, in the `rt` heap.
    Targets,
    /// Compute channels: one a queue that has run a dispatch, until it is
    /// destroyed. Render queues lend theirs and take turns (`G15Line`).
    Channels,
}

const POOLS: usize = 3;

impl Pool {
    /// All there is of it. A command's records are at most 8 KiB of each
    /// 512 MiB heap (a pass's job states are 5.6).
    const fn all(self) -> usize {
        match self {
            Pool::Commands => 64 * 1024,
            Pool::Targets => {
                (crate::gpu::IOVA_KERN_RT_RANGE.end - crate::gpu::IOVA_KERN_RT_RANGE.start) as usize
            }
            Pool::Channels => crate::gpu::G15_CL_CHANS_MAX as usize,
        }
    }

    /// How many times what is left for others a client may hold.
    const fn times(self) -> usize {
        match self {
            Pool::Channels => 15,
            _ => 1,
        }
    }

    /// What all clients hold of it.
    pub(crate) fn used(self) -> usize {
        USED[self as usize].load(Ordering::Relaxed)
    }

    /// The most a client can hold, with no other.
    pub(crate) const fn most(self) -> usize {
        self.all() * self.times() / (self.times() + 1)
    }
}

/// What all clients hold of each pool.
static USED: [AtomicUsize; POOLS] = [const { AtomicUsize::new(0) }; POOLS];

/// The GPU time of the jobs run in a client's VMs, per data master (TA, 3D,
/// CL) in the firmware's 24 MHz ticks, for its DRM file's fdinfo.
#[derive(Default)]
pub(crate) struct GpuTime {
    ticks: [AtomicU64; 3],
}

impl GpuTime {
    /// Adds a retired job's ticks per data master.
    pub(crate) fn add(&self, ticks: &[u64; 3]) {
        for (t, d) in self.ticks.iter().zip(ticks) {
            t.fetch_add(*d, Ordering::Relaxed);
        }
    }

    /// The time so far per data master, in nanoseconds, exact and
    /// saturating at `u64::MAX`: a garbage time from the firmware can carry
    /// the sum that far, and any process reads its own (fdinfo).
    pub(crate) fn ns(&self) -> [u64; 3] {
        self.ticks.each_ref().map(|t| {
            let t = t.load(Ordering::Relaxed);
            (t / 3).saturating_mul(125).saturating_add(t % 3 * 125 / 3)
        })
    }
}

/// A client: G15 only, the other generations keep none.
#[pin_data]
pub(crate) struct Client {
    pub(crate) time: GpuTime,
    /// What it holds of each pool. No lock is taken under this one.
    #[pin]
    held: Mutex<[usize; POOLS]>,
    /// Rung as it holds fewer commands.
    #[pin]
    fewer: CondVar,
}

impl Client {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                time: GpuTime::default(),
                held <- new_mutex!([0; POOLS], "Client::held"),
                fewer <- new_condvar!("Client::fewer"),
            }),
            GFP_KERNEL,
        )
    }

    /// Takes `n` of `pool` for the client that has `mine` of it, if it then
    /// has no more than its share of what is left. The first commands and the
    /// first channel, little of either, it always gets; a first set of target
    /// memory could be all there is.
    fn take(mine: &mut usize, pool: Pool, n: usize) -> bool {
        let new = mine.saturating_add(n);
        let first = *mine == 0 && pool != Pool::Targets;
        let took = USED[pool as usize].fetch_update(Ordering::Relaxed, Ordering::Relaxed, |all| {
            let all = all.saturating_add(n);
            let left = pool.all().saturating_sub(all);
            (first || new <= pool.times() * left).then_some(all)
        });
        if took.is_ok() {
            *mine = new;
        }
        took.is_ok()
    }

    /// Room for `n` commands, once the client's own work has made it. That
    /// work is all submitted, so it ends with no help of the caller's, which
    /// holds no lock. With none of its commands in flight a client always
    /// gets it.
    pub(crate) fn commands(self: &Arc<Self>, n: usize) -> Result<Held> {
        let mut held = self.held.lock();
        while !Self::take(&mut held[Pool::Commands as usize], Pool::Commands, n) {
            if self.fewer.wait_interruptible(&mut held) {
                return Err(ERESTARTSYS);
            }
        }
        drop(held);
        Ok(Held {
            client: Some(self.clone()),
            pool: Pool::Commands,
            n: AtomicUsize::new(n),
            mm: None,
        })
    }
}

/// What a client holds of a pool, until dropped. Without a client (the
/// kernel's own passes) it counts nothing.
pub(crate) struct Held {
    client: Option<Arc<Client>>,
    pool: Pool,
    n: AtomicUsize,
    /// Of target memory: whose RSS has it, that of the task that took the
    /// first of it, as a buffer's is that of the task that opened its handle
    /// (`drm_gem_shmem_object_rss_open()`). No handle's count has it: it lies
    /// in blocks of the driver's own, which all clients share. The struct is
    /// held, not the address space, which may go before a queue does.
    mm: Option<ARef<Mm>>,
}

impl Held {
    /// `n` of `pool`, or over the client's share `ENOMEM` for target memory,
    /// which a queue keeps, and `EBUSY` for what the caller waits for.
    pub(crate) fn new(client: Option<&Arc<Client>>, pool: Pool, n: usize) -> Result<Held> {
        let held = Held {
            client: client.cloned(),
            pool,
            n: AtomicUsize::new(0),
            mm: match pool {
                Pool::Targets if client.is_some() => current!().mm().map(|mm| ARef::from(&**mm)),
                _ => None,
            },
        };
        held.grow(n)?;
        Ok(held)
    }

    /// Takes `n` more.
    pub(crate) fn grow(&self, n: usize) -> Result {
        let Some(c) = &self.client else {
            return Ok(());
        };
        if !Client::take(&mut c.held.lock()[self.pool as usize], self.pool, n) {
            return Err(match self.pool {
                Pool::Targets => ENOMEM,
                _ => EBUSY,
            });
        }
        let old = self.n.fetch_add(n, Ordering::Relaxed);
        self.rss(old, old + n);
        Ok(())
    }

    /// `mm` has `new` bytes of it, `old` until now.
    fn rss(&self, old: usize, new: usize) {
        if let Some(mm) = &self.mm {
            let pages = |n: usize| n.div_ceil(PAGE_SIZE) as isize;
            mm.add_shmem_pages(pages(new) - pages(old));
        }
    }

    /// Gives back all but `n`.
    pub(crate) fn keep(&self, n: usize) {
        let Some(c) = &self.client else {
            return;
        };
        let mut held = c.held.lock();
        let old = self.n.load(Ordering::Relaxed);
        let less = old.saturating_sub(n);
        self.n.store(old - less, Ordering::Relaxed);
        held[self.pool as usize] -= less;
        USED[self.pool as usize].fetch_sub(less, Ordering::Relaxed);
        drop(held);
        self.rss(old, old - less);
        if self.pool == Pool::Commands && less > 0 {
            c.fewer.notify_all();
        }
    }
}

impl Drop for Held {
    fn drop(&mut self) {
        self.keep(0);
    }
}
