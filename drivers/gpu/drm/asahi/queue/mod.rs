// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Submission queue management
//!
//! This module implements the userspace view of submission queues and the logic to map userspace
//! submissions to firmware queues.

use kernel::dma_fence::*;
use kernel::prelude::*;
use kernel::{
    c_str,
    dma_fence,
    drm::sched,
    macros::versions,
    new_mutex,
    sync::{
        Arc,
        LockClassKey,
        Mutex, //
    },
    time::{
        msecs_to_jiffies,
        Instant,
        Monotonic, //
    },
    uapi,
    xarray, //
};

use crate::alloc::Allocator;
use crate::client::Held;
use crate::debug::*;
use crate::driver::{AsahiDevRef, AsahiDevice};
use crate::file::MAX_COMMANDS_PER_SUBMISSION;
use crate::fw::types::*;
use crate::gpu::GpuManager;
use crate::inner_weak_ptr;
use crate::microseq;
use crate::module_parameters;
use crate::util::{
    AnyBitPattern,
    Reader, //
};
use crate::{
    alloc,
    buffer,
    channel,
    driver::AsahiRegData,
    event,
    file,
    fw,
    gpu,
    mmu,
    workqueue, //
};

use core::sync::atomic::{
    AtomicU32,
    AtomicU64,
    Ordering, //
};

const DEBUG_CLASS: DebugFlags = DebugFlags::Queue;

const WQ_SIZE: u32 = 0x500;

/// debugfs `asahi/g15_in_unwrap`: a G15 submission's in-syncs go to the
/// scheduler fence by fence, a chain's or an array's unwrapped (1, the
/// default), or each whole (0). The scheduler skips a fence of the queue's
/// own jobs only bare, so with 0 a timeline wait on them holds the job until
/// they complete, a round trip through the CPU. Set at runtime; read, it
/// gives the switch and the in-syncs it unwrapped so far.
pub(crate) static G15_IN_UNWRAP: AtomicU32 = AtomicU32::new(1);
/// The in-syncs unwrapped so far (read with the switch: the proof that a
/// run's waits took that path).
pub(crate) static G15_IN_UNWRAPPED: AtomicU32 = AtomicU32::new(0);
/// G15: a submission that waits for a fence of its queue's own jobs, which
/// the scheduler skips, has its first command of each kind wait for the
/// queue's work of the other kind (1, the default), or only as its barriers
/// say (0). Set at runtime; read, it gives the switch and the submissions it
/// ordered so far.
pub(crate) static G15_IN_OWN: AtomicU32 = AtomicU32::new(1);
/// The submissions ordered so far.
pub(crate) static G15_IN_OWNED: AtomicU32 = AtomicU32::new(0);
/// G15: a queue's job fences signal in the order their jobs ran (1, the
/// default), or each once its commands are complete (0), which a job of one
/// kind can be before an earlier one of the other kind. Set at runtime; read,
/// it gives the switch and the fences held back for an earlier one so far.
pub(crate) static G15_FENCE_ORDER: AtomicU32 = AtomicU32::new(1);
/// The fences held back for an earlier one so far.
pub(crate) static G15_FENCE_HELD: AtomicU32 = AtomicU32::new(0);
/// G15: an in-sync that is another queue's job of the same VM is waited for in
/// the firmware (1, the default) instead of in the scheduler (0): the job waits
/// only until that job's commands are rung, then its first command of each
/// kind takes stamp barriers on the host words of that job's channels, where
/// a Metal queue waits on another's event word. Through the scheduler, a job that
/// waits for another queue is rung only once that one has completed, and a
/// command rung just in time waits its 0.2-1 ms of the firmware's ring and
/// kick with the GPU idle (Cyberpunk 2077 RT with the compute queue: 2.5 % of
/// the time, none without it). A job not all rung yet is waited for whole.
/// Set at runtime (debugfs `asahi/g15_xq`); read, the switch and the counts.
pub(crate) static G15_XQ: AtomicU32 = AtomicU32::new(1);
/// The in-syncs taken as other queues' jobs, those met with stamp barriers,
/// and those waited for whole after all.
pub(crate) static G15_XQ_SEEN: AtomicU32 = AtomicU32::new(0);
pub(crate) static G15_XQ_FW: AtomicU32 = AtomicU32::new(0);
pub(crate) static G15_XQ_WAITED: AtomicU32 = AtomicU32::new(0);

/// G15: the stamps a job's commands left on its queue's channels once all
/// were rung (`G15_XQ`): its compute channel's last job then and its 3D
/// channel's, each as `G15After::to_words` (index 0: none, or complete).
/// Written once by the job's run, then `set`; read by other queues' jobs.
#[derive(Default)]
pub(crate) struct G15XqMarks {
    set: AtomicU32,
    w: [AtomicU64; 6],
}

mod common;
mod compute;
mod g15;
mod render;

/// The device's GPU manager, while the DRM device is registered.
fn reg_gpu(dev: &AsahiDevRef) -> Option<Arc<dyn gpu::GpuManager>> {
    let guard = dev.registration_guard()?;
    Some(guard.registration_data_with(|d| d.gpu.clone()))
}

/// The commands a queue may have submitted and not complete: past them a
/// submission waits. A job's records and stream are allocated at the ioctl,
/// from heaps every client shares (512 MiB hold some 220,000 compute
/// commands), long before it runs if it waits for other work. Elden Ring
/// submits some 230 commands a frame.
const INFLIGHT_MAX: usize = 4096;

/// Trait implemented by all versioned queues.
pub(crate) trait Queue: Send + Sync {
    /// With [`INFLIGHT_MAX`] commands in flight, the oldest submission's fence:
    /// the caller waits for it before it submits, with the queue unlocked. It is
    /// submitted already, so it signals with no help of the caller's.
    fn full(&mut self) -> Option<Fence>;

    fn submit(
        &mut self,
        reg_data: &AsahiRegData<'_>,
        id: u64,
        syncs: KVec<file::SyncItem>,
        in_sync_count: usize,
        cmdbuf_raw: &[u8],
        objects: Pin<&xarray::XArray<KBox<file::Object>>>,
        room: Option<Held>,
    ) -> Result;
}

#[versions(AGX)]
struct SubQueue {
    wq: Arc<workqueue::WorkQueue::ver>,
}

#[versions(AGX)]
impl SubQueue::ver {
    fn new_job(&mut self, fence: dma_fence::Fence) -> SubQueueJob::ver {
        SubQueueJob::ver {
            wq: self.wq.clone(),
            fence: Some(fence),
            job: None,
        }
    }
}

#[versions(AGX)]
struct SubQueueJob {
    wq: Arc<workqueue::WorkQueue::ver>,
    job: Option<workqueue::Job::ver>,
    fence: Option<dma_fence::Fence>,
}

#[versions(AGX)]
impl SubQueueJob::ver {
    fn get(&mut self) -> Result<&mut workqueue::Job::ver> {
        if self.job.is_none() {
            mod_pr_debug!("SubQueueJob: Creating {:?} job\n", self.wq.pipe_type());
            self.job
                .replace(self.wq.new_job(self.fence.take().unwrap())?);
        }
        Ok(self.job.as_mut().expect("expected a Job"))
    }

    fn commit(&mut self) -> Result {
        match self.job.as_mut() {
            Some(job) => job.commit(),
            None => Ok(()),
        }
    }

    fn can_submit(&self) -> Option<Fence> {
        self.job.as_ref().and_then(|job| job.can_submit())
    }
}

#[versions(AGX)]
pub(crate) struct Queue {
    dev: AsahiDevRef,
    _sched: sched::Scheduler<QueueJob::ver>,
    entity: sched::Entity<QueueJob::ver>,
    vm: mmu::Vm,
    q_vtx: Option<SubQueue::ver>,
    q_frag: Option<SubQueue::ver>,
    q_comp: Option<SubQueue::ver>,
    fence_ctx: FenceContexts,
    inner: QueueInner::ver,
    /// The G15 compute channel, created at the queue's first compute
    /// command.
    g15_chan: Option<Arc<gpu::G15Chan>>,
    /// The G15 render state, created at the queue's first render command.
    g15_rd: Option<Arc<Mutex<gpu::G15RdQueue>>>,
    /// The TA-only render-target buffers of its passes (`g15_rt_new`). Not in
    /// the render state: they take long to make, and the poller locks that.
    g15_rt: Option<Arc<gpu::G15RtShared>>,
    /// The G15 render pool the queue's TA and 3D jobs register
    /// (`asahi.g15_uma_pools`), taken with its render state.
    g15_uma: Option<Arc<gpu::G15Uma>>,
    /// The G15 compute pool of the queue's VM, taken with its channel.
    g15_cl_uma: Option<Arc<gpu::G15Uma>>,
    /// The G15 submissions held back, oldest first.
    g15_held: Arc<Mutex<g15::G15Held::ver>>,
    /// The G15 job fences not signalled yet, in their jobs' order.
    g15_order: Arc<Mutex<g15::G15Order::ver>>,
    /// The queue's priority: its G15 channels' form and ring row.
    g15_prio: gpu::G15Prio,
    /// The finished fences of the submissions that may still be running, each
    /// with its commands: the queue's teardown waits for them, and so does a
    /// submission past [`INFLIGHT_MAX`].
    inflight: KVec<(Fence, usize)>,
}

/// How long a queue's teardown waits for its submissions to finish.
const TEARDOWN_WAIT_MS: u32 = 5000;

/// How long a destroyed queue's jobs run on before `asahi.g15_kill` ends
/// them: macOS 27.2's grace for a dead process's work
/// (`halGetProcessExitDefaultTimeoutMS`).
const G15_KILL_GRACE_MS: u32 = 250;

#[versions(AGX)]
pub(crate) struct QueueInner {
    dev: AsahiDevRef,
    ualloc: Arc<Mutex<alloc::DefaultAllocator>>,
    buffer: buffer::Buffer::ver,
    gpu_context: Arc<workqueue::GpuContext>,
    notifier_list: Arc<GpuObject<fw::event::NotifierList>>,
    notifier: Arc<GpuObject<fw::event::Notifier::ver>>,
    usc_exec_base: u64,
    id: u64,
    #[ver(V >= V13_0B4)]
    counter: AtomicU64,
}

#[versions(AGX)]
#[derive(Default)]
pub(crate) struct JobFence {
    id: u64,
    pending: AtomicU64,
    /// G15: the queue's fences in their jobs' order, which this one signals
    /// through (`G15_FENCE_ORDER`).
    order: Option<Arc<Mutex<g15::G15Order::ver>>>,
    /// G15: the queue's VM (its user allocator's address), and the stamps the
    /// job left on its channels, for other queues' jobs (`G15_XQ`).
    g15_vm: usize,
    g15_marks: G15XqMarks,
    /// G15: the job's commands not rung yet, and the jiffies when the last was
    /// rung (`g15_not_hung`).
    g15_left: AtomicU64,
    g15_rung: AtomicU64,
}

#[versions(AGX)]
impl JobFence::ver {
    /// Publishes the stamps its commands left on its channels (`G15_XQ`).
    fn g15_mark(&self, a: [Option<gpu::G15After>; 2]) {
        for (i, a) in a.iter().enumerate() {
            let w = a.map(|a| a.to_words()).unwrap_or([0; 3]);
            for (k, v) in w.iter().enumerate() {
                self.g15_marks.w[i * 3 + k].store(*v, Ordering::Relaxed);
            }
        }
        self.g15_marks.set.store(1, Ordering::Release);
    }

    /// The stamp barriers a job of the VM `vm` waits for this one on, once all
    /// its commands are rung; None before, or for another VM's job.
    fn g15_marks(&self, vm: usize) -> Option<[Option<gpu::G15After>; 2]> {
        if self.g15_vm != vm || self.g15_marks.set.load(Ordering::Acquire) == 0 {
            return None;
        }
        let w = |i: usize| {
            core::array::from_fn(|k| self.g15_marks.w[i * 3 + k].load(Ordering::Relaxed))
        };
        Some([
            gpu::G15After::from_words(w(0)),
            gpu::G15After::from_words(w(1)),
        ])
    }

    fn add_command(self: &FenceObject<Self>) {
        self.pending.fetch_add(1, Ordering::Relaxed);
    }

    fn command_complete(self: &FenceObject<Self>) {
        let remain = self.pending.fetch_sub(1, Ordering::Relaxed) - 1;
        mod_pr_debug!(
            "JobFence[{}]: Command complete (remain: {})\n",
            self.id,
            remain
        );
        if remain == 0 {
            mod_pr_debug!("JobFence[{}]: Signaling\n", self.id);
            match &self.order {
                Some(order) => order.lock().complete(self),
                None => self.signal(),
            }
        }
    }
}

#[versions(AGX)]
#[vtable]
impl dma_fence::FenceOps for JobFence::ver {
    fn get_driver_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c_str!("asahi")
    }
    fn get_timeline_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c_str!("queue")
    }
}

#[versions(AGX)]
pub(crate) struct QueueJob {
    dev: AsahiDevRef,
    vm_bind: mmu::VmBind,
    op_guard: Option<gpu::OpGuard>,
    sj_vtx: Option<SubQueueJob::ver>,
    sj_frag: Option<SubQueueJob::ver>,
    sj_comp: Option<SubQueueJob::ver>,
    fence: UserFence<JobFence::ver>,
    notifier: Arc<GpuObject<fw::event::Notifier::ver>>,
    notification_count: u32,
    did_run: bool,
    id: u64,
    /// The queue's G15 compute channel, render state and held-back
    /// submissions.
    g15_chan: Option<Arc<gpu::G15Chan>>,
    g15_rd: Option<Arc<Mutex<gpu::G15RdQueue>>>,
    g15_held: Option<Arc<Mutex<g15::G15Held::ver>>>,
    /// The G15 commands, in order: built at the ioctl, rung when the job
    /// runs.
    g15_steps: KVec<Option<g15::G15Step>>,
    /// G15: its VM, the finished fences of other queues' jobs it waits for
    /// in the firmware, and the stamp barriers `prepare` found for them
    /// (`G15_XQ`).
    g15_vm: usize,
    g15_xq: KVec<Fence>,
    g15_xq_after: KVec<gpu::G15After>,
    /// Its commands in its client's share, until the job is freed.
    _room: Option<Held>,
}

#[versions(AGX)]
impl QueueJob::ver {
    fn get_vtx(&mut self) -> Result<&mut workqueue::Job::ver> {
        self.sj_vtx
            .as_mut()
            .ok_or_else(|| {
                cls_pr_debug!(Errors, "No vertex queue\n");
                EINVAL
            })?
            .get()
    }
    fn get_frag(&mut self) -> Result<&mut workqueue::Job::ver> {
        self.sj_frag
            .as_mut()
            .ok_or_else(|| {
                cls_pr_debug!(Errors, "No fragment queue\n");
                EINVAL
            })?
            .get()
    }
    fn get_comp(&mut self) -> Result<&mut workqueue::Job::ver> {
        self.sj_comp
            .as_mut()
            .ok_or_else(|| {
                cls_pr_debug!(Errors, "No compute queue\n");
                EINVAL
            })?
            .get()
    }

    fn commit(&mut self) -> Result {
        mod_dev_dbg!(self.dev, "QueueJob {}: Committing\n", self.id);

        self.sj_vtx.as_mut().map(|a| a.commit()).unwrap_or(Ok(()))?;
        self.sj_frag
            .as_mut()
            .map(|a| a.commit())
            .unwrap_or(Ok(()))?;
        self.sj_comp.as_mut().map(|a| a.commit()).unwrap_or(Ok(()))
    }
}

#[versions(AGX)]
impl sched::JobImpl for QueueJob::ver {
    fn prepare(job: &mut sched::Job<Self>) -> Option<Fence> {
        mod_dev_dbg!(job.dev, "QueueJob {}: Checking runnability\n", job.id);

        if let Some(f) = Self::g15_xq_prepare(job) {
            return Some(f);
        }

        if let Some(sj) = job.sj_vtx.as_ref() {
            if let Some(fence) = sj.can_submit() {
                mod_dev_dbg!(
                    job.dev,
                    "QueueJob {}: Blocking due to vertex queue full\n",
                    job.id
                );
                return Some(fence);
            }
        }
        if let Some(sj) = job.sj_frag.as_ref() {
            if let Some(fence) = sj.can_submit() {
                mod_dev_dbg!(
                    job.dev,
                    "QueueJob {}: Blocking due to fragment queue full\n",
                    job.id
                );
                return Some(fence);
            }
        }
        if let Some(sj) = job.sj_comp.as_ref() {
            if let Some(fence) = sj.can_submit() {
                mod_dev_dbg!(
                    job.dev,
                    "QueueJob {}: Blocking due to compute queue full\n",
                    job.id
                );
                return Some(fence);
            }
        }
        None
    }

    #[allow(unused_assignments)]
    fn run(job: &mut sched::Job<Self>) -> Result<Option<dma_fence::Fence>> {
        mod_dev_dbg!(job.dev, "QueueJob {}: Running Job\n", job.id);

        if job.g15_chan.is_some() || job.g15_rd.is_some() {
            return Self::run_g15(job);
        }

        // We can only increase the notifier threshold here, now that we are
        // actually running the job. We cannot increase it while queueing the
        // job without introducing subtle race conditions. Suppose we did, as
        // early versions of drm/asahi did:
        //
        // 1. When processing the ioctl submit, a job is queued to drm_sched.
        //    Incorrectly, the notifier threshold is increased, gating firmware
        //    events.
        // 2. When DRM schedules an event, the hardware is kicked.
        // 3. When the number of processed jobs equals the threshold, the
        //    firmware signals the complete event to the kernel
        // 4. When the kernel gets a complete event, we signal the out-syncs.
        //
        // Does that work? There are a few scenarios.
        //
        // 1. There is nothing else ioctl submitted before the job completes.
        //    The job is scheduled, completes, and signals immediately.
        //    Everything works.
        // 2. There is nontrivial sync across different queues. Since each queue
        //    has a separate own notifier threshold, submitting one does not
        //    block scheduling of the other. Everything works the way you'd
        //    expect. drm/sched handles the wait/signal ordering.
        // 3. Two ioctls are submitted back-to-back. The first signals a fence
        //    that the second waits on. Due to the notifier threshold increment,
        //    the first job's completion event is deferred. But in good
        //    conditions, drm/sched will schedule the second submit anyway
        //    because it kills the pointless intra-queue sync. Then both
        //    commands execute and are signalled together.
        // 4. Two ioctls are submitted back-to-back as above, but conditions are
        //    bad. Reporting completion of the first job is still masked by the
        //    notifier threshold, but the intra-queue fences are not optimized
        //    out in drm/sched... drm/sched doesn't schedule the second job
        //    until the first is signalled, but the first isn't signalled until
        //    the second is completed, but the second can't complete until it's
        //    scheduled. We hang!
        //
        // In good conditions, everything works properly and/or we win the race
        // to mask the issue. So the issue here is challenging to hit.
        // Nevertheless, we do need to get it right.
        //
        // The intention with drm/sched is that jobs that are not yet scheduled
        // are "invisible" to the firmware. Incrementing the notifier threshold
        // earlier than this violates that which leads to circles like the
        // above. Deferring the increment to submit solves the race.
        job.notifier.threshold.with(|raw, _inner| {
            raw.increase(job.notification_count);
        });

        let dev = job.dev.clone();
        let Some(guard) = dev.registration_guard() else {
            return Err(ENODEV);
        };

        guard.registration_data_with(|reg_data| {
            let gpu = match reg_data
                .gpu
                .clone()
                .arc_as_any()
                .downcast::<gpu::GpuManager::ver>()
            {
                Ok(gpu) => gpu,
                Err(_) => {
                    dev_crit!(job.dev.as_ref(), "GpuManager mismatched with QueueJob!\n");
                    return Err(EIO);
                }
            };

            if job.op_guard.is_none() {
                job.op_guard = Some(gpu.start_op()?);
            }

            // First submit all the commands for each queue. This can fail.

            let mut frag_job = None;
            let mut frag_sub = None;
            if let Some(sj) = job.sj_frag.as_mut() {
                frag_job = sj.job.take();
                if let Some(wqjob) = frag_job.as_mut() {
                    mod_dev_dbg!(job.dev, "QueueJob {}: Submit fragment\n", job.id);
                    frag_sub = Some(wqjob.submit()?);
                }
            }

            let mut vtx_job = None;
            let mut vtx_sub = None;
            if let Some(sj) = job.sj_vtx.as_mut() {
                vtx_job = sj.job.take();
                if let Some(wqjob) = vtx_job.as_mut() {
                    mod_dev_dbg!(job.dev, "QueueJob {}: Submit vertex\n", job.id);
                    vtx_sub = Some(wqjob.submit()?);
                }
            }

            let mut comp_job = None;
            let mut comp_sub = None;
            if let Some(sj) = job.sj_comp.as_mut() {
                comp_job = sj.job.take();
                if let Some(wqjob) = comp_job.as_mut() {
                    mod_dev_dbg!(job.dev, "QueueJob {}: Submit compute\n", job.id);
                    comp_sub = Some(wqjob.submit()?);
                }
            }

            // Now we fully commit to running the job
            mod_dev_dbg!(job.dev, "QueueJob {}: Run fragment\n", job.id);
            frag_sub.map(|a| gpu.run_job(a)).transpose()?;

            mod_dev_dbg!(job.dev, "QueueJob {}: Run vertex\n", job.id);
            vtx_sub.map(|a| gpu.run_job(a)).transpose()?;

            mod_dev_dbg!(job.dev, "QueueJob {}: Run compute\n", job.id);
            comp_sub.map(|a| gpu.run_job(a)).transpose()?;

            mod_dev_dbg!(job.dev, "QueueJob {}: Drop compute job\n", job.id);
            core::mem::drop(comp_job);
            mod_dev_dbg!(job.dev, "QueueJob {}: Drop vertex job\n", job.id);
            core::mem::drop(vtx_job);
            mod_dev_dbg!(job.dev, "QueueJob {}: Drop fragment job\n", job.id);
            core::mem::drop(frag_job);

            job.did_run = true;

            Ok(Some(Fence::from_fence(&job.fence)))
        })
    }

    fn timed_out(job: &mut sched::Job<Self>) -> sched::Status {
        // A job that waits on the host for its queue's channels is no hang
        // (`g15_not_hung`): it gets its time again.
        //
        // Log the pending G15 jobs at the first timeout only (the dump takes
        // every channel's lock), and stop the firmware: the hung job fails
        // with every other in flight. The job goes back on the scheduler's
        // pending list (`NoHang`), which frees it once its fence signals;
        // the scheduler took it off, and with `NoDevice` it would leak, its
        // buffers with it.
        static DUMPED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
        if job.g15_chan.is_some() || job.g15_rd.is_some() {
            if let Some(Ok(gpu)) =
                reg_gpu(&job.dev).map(|g| g.arc_as_any().downcast::<gpu::GpuManager::ver>())
            {
                // Its run waits for the end of a suspend to RAM, while the
                // other devices resume: it gets its time again.
                if gpu.g15_sleeping() || job.g15_not_hung() {
                    return sched::Status::NoHang;
                }
                dev_err!(
                    job.dev.as_ref(),
                    "QueueJob {}: Job timed out on the DRM scheduler (ran: {})\n",
                    job.id,
                    job.did_run
                );
                if !DUMPED.swap(true, Ordering::Relaxed) {
                    gpu.g15_cl_dump_pending();
                }
                gpu.g15_ask_stop();
            }
            // Without a registration too: the scheduler's teardown cancels
            // and frees what is on its list.
            return sched::Status::NoHang;
        }
        // FIXME: Handle timeouts properly
        dev_err!(
            job.dev.as_ref(),
            "QueueJob {}: Job timed out on the DRM scheduler, things will probably break (ran: {})\n",
            job.id, job.did_run
        );
        sched::Status::NoDevice
    }

    fn cancel(job: &mut sched::Job<Self>) {
        dev_info!(
            job.dev.as_ref(),
            "QueueJob {}: Job canceled on DRM scheduler teardown\n",
            job.id
        );
    }
}

#[versions(AGX)]
impl Drop for QueueJob::ver {
    fn drop(&mut self) {
        mod_dev_dbg!(self.dev, "QueueJob {}: Dropping\n", self.id);
    }
}

static QUEUE_NAME: &CStr = c_str!("asahi_fence");
static QUEUE_CLASS_KEY: Pin<&LockClassKey> = kernel::static_lock_class!();

#[versions(AGX)]
impl Queue::ver {
    /// Create a new user queue.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new<'drm>(
        dev: AsahiDevice,
        reg_data: &AsahiRegData<'drm>,
        vm: mmu::Vm,
        alloc: &mut gpu::KernelAllocators,
        ualloc: Arc<Mutex<alloc::DefaultAllocator>>,
        ualloc_priv: Arc<Mutex<alloc::DefaultAllocator>>,
        event_manager: Arc<event::EventManager>,
        mgr: &buffer::BufferManager::ver,
        id: u64,
        priority: u32,
        usc_exec_base: u64,
    ) -> Result<Queue::ver> {
        mod_dev_dbg!(dev, "[Queue {}] Creating queue\n", id);

        // Must be shared, no cache management on this one!
        let mut notifier_list = alloc.shared.new_default::<fw::event::NotifierList>()?;

        let self_ptr = notifier_list.weak_pointer();
        notifier_list.with_mut(|raw, _inner| {
            raw.list_head.next = Some(inner_weak_ptr!(self_ptr, list_head));
        });

        let threshold = alloc.shared.new_default::<fw::event::Threshold>()?;

        let notifier: Arc<GpuObject<fw::event::Notifier::ver>> = Arc::new(
            alloc.private.new_init(
                /*try_*/ init!(fw::event::Notifier::ver { threshold }),
                |inner, _p| {
                    try_init!(fw::event::raw::Notifier::ver {
                        threshold: inner.threshold.gpu_pointer(),
                        generation: AtomicU32::new(id as u32),
                        cur_count: AtomicU32::new(0),
                        unk_10: AtomicU32::new(0x50),
                        state: Default::default()
                    })
                },
            )?,
            GFP_KERNEL,
        )?;

        // A G15 shader that spins keeps the firmware's progress word moving, so
        // neither the firmware nor the host stop's 10 s window catches it, and
        // every other queue's work waits behind it: the scheduler's timeout is
        // the only bound, and the same 10 s.
        #[ver(G == G15)]
        let timeout_ms = gpu::G15_TIMEOUT_MS;
        #[ver(G != G15)]
        let timeout_ms = 100_000;

        // Priorities are handled by the AGX scheduler, there is no meaning within a
        // per-queue scheduler. Use a single run queue wth Kernel priority.
        let sched = sched::Scheduler::new(
            dev.as_ref().as_ref(),
            1,
            WQ_SIZE,
            0,
            timeout_ms,
            c_str!("asahi_sched"),
        )?;
        let entity = sched::Entity::new(&sched, sched::Priority::Kernel)?;

        let buffer =
            buffer::Buffer::ver::new(&*reg_data.gpu, alloc, ualloc.clone(), ualloc_priv, mgr)?;

        let mut ret = Queue::ver {
            dev: dev.clone(),
            _sched: sched,
            entity,
            vm,
            q_vtx: None,
            q_frag: None,
            q_comp: None,
            fence_ctx: FenceContexts::new(1, QUEUE_NAME, QUEUE_CLASS_KEY)?,
            g15_chan: None,
            // `priority` counts down from REALTIME (`queue_create`).
            g15_prio: gpu::G15Prio::from_uapi(
                uapi::drm_asahi_priority_DRM_ASAHI_PRIORITY_REALTIME.saturating_sub(priority),
            ),
            g15_rd: None,
            g15_rt: None,
            g15_uma: None,
            g15_cl_uma: None,
            g15_held: Arc::pin_init(
                new_mutex!(
                    g15::G15Held::ver {
                        runs: KVec::new(),
                        dead: false,
                    },
                    "g15_held"
                ),
                GFP_KERNEL,
            )?,
            g15_order: Arc::pin_init(
                new_mutex!(g15::G15Order::ver::default(), "g15_order"),
                GFP_KERNEL,
            )?,
            inflight: KVec::new(),
            inner: QueueInner::ver {
                dev: dev.clone(),
                ualloc,
                gpu_context: Arc::new(
                    workqueue::GpuContext::new(dev.clone(), alloc, buffer.any_ref())?,
                    GFP_KERNEL,
                )?,

                buffer,
                notifier_list: Arc::new(notifier_list, GFP_KERNEL)?,
                notifier,
                usc_exec_base,
                id,
                #[ver(V >= V13_0B4)]
                counter: AtomicU64::new(0),
            },
        };

        // G15 submits through its own channels (`submit_g15`): the M1/M2 work
        // queues and the first TVB blocks would go unused.
        #[ver(G == G15)]
        if true {
            mod_dev_dbg!(dev, "[Queue {}] Queue created\n", id);
            return Ok(ret);
        }

        // Rendering structures
        let tvb_blocks = module_parameters::initial_tvb_size.value();

        ret.inner.buffer.ensure_blocks(tvb_blocks)?;

        ret.q_vtx = Some(SubQueue::ver {
            wq: workqueue::WorkQueue::ver::new(
                dev.clone(),
                alloc,
                event_manager.clone(),
                ret.inner.gpu_context.clone(),
                ret.inner.notifier_list.clone(),
                channel::PipeType::Vertex,
                id,
                priority,
                WQ_SIZE,
            )?,
        });

        ret.q_frag = Some(SubQueue::ver {
            wq: workqueue::WorkQueue::ver::new(
                dev.clone(),
                alloc,
                event_manager.clone(),
                ret.inner.gpu_context.clone(),
                ret.inner.notifier_list.clone(),
                channel::PipeType::Fragment,
                id,
                priority,
                WQ_SIZE,
            )?,
        });

        // Compute structures
        ret.q_comp = Some(SubQueue::ver {
            wq: workqueue::WorkQueue::ver::new(
                dev.clone(),
                alloc,
                event_manager,
                ret.inner.gpu_context.clone(),
                ret.inner.notifier_list.clone(),
                channel::PipeType::Compute,
                id,
                priority,
                WQ_SIZE,
            )?,
        });

        mod_dev_dbg!(dev, "[Queue {}] Queue created\n", id);
        Ok(ret)
    }
}

const SQ_RENDER: usize = 0;
const SQ_COMPUTE: usize = 1;
const SQ_COUNT: usize = 2;

// SAFETY: All bit patterns are valid by construction.
unsafe impl AnyBitPattern for uapi::drm_asahi_cmd_header {}
// SAFETY: integer fields only (nested structs included).
unsafe impl AnyBitPattern for uapi::drm_asahi_cmd_render {}
// SAFETY: integer fields only (nested structs included).
unsafe impl AnyBitPattern for uapi::drm_asahi_cmd_render_g15 {}
// SAFETY: integer fields only (nested structs included).
unsafe impl AnyBitPattern for uapi::drm_asahi_cmd_compute {}
// SAFETY: integer fields only.
unsafe impl AnyBitPattern for uapi::drm_asahi_cmd_compute_ray_query {}
// SAFETY: integer fields only (nested structs included).
unsafe impl AnyBitPattern for uapi::drm_asahi_attachment {}

fn build_attachments(reader: &mut Reader<'_>, size: usize) -> Result<microseq::Attachments> {
    const STRIDE: usize = core::mem::size_of::<uapi::drm_asahi_attachment>();
    let count = size / STRIDE;

    if count > microseq::MAX_ATTACHMENTS {
        return Err(EINVAL);
    }

    let mut attachments = microseq::Attachments {
        count: count as u32,
        ..Default::default()
    };

    for i in 0..count {
        let att: uapi::drm_asahi_attachment = reader.read()?;

        if att.flags != 0 || att.pad != 0 {
            return Err(EINVAL);
        }

        // Some kind of power-of-2 exponent related to attachment size, in
        // bounds [1, 6]? We don't know what this is exactly yet.
        let unk_e = 1;

        let cache_lines = (att.size + 127) >> 7;
        attachments.list[i] = microseq::Attachment {
            address: U64(att.pointer),
            size: cache_lines.try_into()?,
            unk_c: 0x17,
            unk_e: unk_e as u16,
        };
    }

    Ok(attachments)
}

#[versions(AGX)]
impl Queue for Queue::ver {
    fn full(&mut self) -> Option<Fence> {
        self.inflight
            .retain(|(f, _)| !matches!(f.wait_timeout(false, 0), Ok(1..)));
        let n: usize = self.inflight.iter().map(|(_, n)| n).sum();
        let oldest = self.inflight.first().filter(|_| n >= INFLIGHT_MAX);
        oldest.map(|(f, _)| f.clone())
    }

    fn submit<'drm>(
        &mut self,
        reg_data: &AsahiRegData<'drm>,
        id: u64,
        mut syncs: KVec<file::SyncItem>,
        in_sync_count: usize,
        cmdbuf_raw: &[u8],
        objects: Pin<&xarray::XArray<KBox<file::Object>>>,
        room: Option<Held>,
    ) -> Result {
        let gpu = match reg_data
            .gpu
            .clone()
            .arc_as_any()
            .downcast::<gpu::GpuManager::ver>()
        {
            Ok(gpu) => gpu,
            Err(_) => {
                dev_crit!(self.dev.as_ref(), "GpuManager mismatched with JobImpl!\n");
                return Err(EIO);
            }
        };

        mod_dev_dbg!(self.dev, "[Submission {}] Submit job\n", id);

        #[ver(G == G15)]
        if true {
            let t = Instant::<Monotonic>::now();
            let ret = self.submit_g15(&gpu, id, syncs, in_sync_count, cmdbuf_raw, objects, room);
            gpu.g15_submitted(t.elapsed());
            return ret;
        }

        if gpu.is_crashed() {
            dev_err!(
                self.dev.as_ref(),
                "[Submission {}] GPU is crashed, cannot submit\n",
                id
            );
            return Err(ENODEV);
        }

        let op_guard = if in_sync_count > 0 {
            Some(gpu.start_op()?)
        } else {
            None
        };

        let mut events: [KVec<Option<workqueue::QueueEventInfo::ver>>; SQ_COUNT] =
            Default::default();

        events[SQ_RENDER].push(
            self.q_frag.as_ref().and_then(|a| a.wq.event_info()),
            GFP_KERNEL,
        )?;
        events[SQ_COMPUTE].push(
            self.q_comp.as_ref().and_then(|a| a.wq.event_info()),
            GFP_KERNEL,
        )?;

        let vm_bind = gpu.bind_vm(&self.vm)?;
        let vm_slot = vm_bind.slot();

        mod_dev_dbg!(self.dev, "[Submission {}] Creating job\n", id);

        // FIXME: I think this can violate the fence seqno ordering contract.
        // If we have e.g. a render submission with no barriers and then a compute submission
        // with no barriers, it's possible for the compute submission to complete first, and
        // therefore its fence. Maybe we should have separate fence contexts for render
        // and compute, and then do a ? (Vert+frag should be fine since there is no vert
        // without frag, and frag always serializes.)
        let fence: UserFence<JobFence::ver> = self
            .fence_ctx
            .new_fence::<JobFence::ver>(
                0,
                JobFence::ver {
                    id,
                    pending: Default::default(),
                    order: None,
                    g15_vm: 0,
                    g15_marks: Default::default(),
                    g15_left: Default::default(),
                    g15_rung: Default::default(),
                },
            )?
            .into();

        let mut cmdbuf = Reader::new(cmdbuf_raw);

        // First, parse the headers to determine the number of compute/render
        // commands. This will be used to determine when to flush stamps.
        //
        // We also use it to determine how many notifications the job will
        // generate. We could calculate that in the second pass since we don't
        // need until much later, but it's convenient to gather everything at
        // the same time.
        let mut nr_commands = 0;
        let mut last_compute = 0;
        let mut last_render = 0;
        let mut nr_render = 0;
        let mut nr_compute = 0;

        while !cmdbuf.is_empty() {
            let header: uapi::drm_asahi_cmd_header = cmdbuf.read()?;
            cmdbuf.skip(header.size as usize);
            nr_commands += 1;

            match u32::from(header.cmd_type) {
                uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_RENDER => {
                    last_render = nr_commands;
                    nr_render += 1;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_COMPUTE => {
                    last_compute = nr_commands;
                    nr_compute += 1;
                }
                _ => {}
            }
        }

        let mut job = self.entity.new_job(
            1,
            QueueJob::ver {
                dev: self.dev.clone(),
                vm_bind,
                op_guard,
                sj_vtx: self
                    .q_vtx
                    .as_mut()
                    .map(|a| a.new_job(Fence::from_fence(&fence))),
                sj_frag: self
                    .q_frag
                    .as_mut()
                    .map(|a| a.new_job(Fence::from_fence(&fence))),
                sj_comp: self
                    .q_comp
                    .as_mut()
                    .map(|a| a.new_job(Fence::from_fence(&fence))),
                fence,
                notifier: self.inner.notifier.clone(),

                // Each render command generates 2 notifications: 1 for the
                // vertex part, 1 for the fragment part. Each compute command
                // generates 1 notification. Sum up to calculate the total
                // notification count for the job.
                notification_count: (2 * nr_render) + nr_compute,

                did_run: false,
                id,
                g15_chan: None,
                g15_rd: None,
                g15_held: None,
                g15_steps: KVec::new(),
                g15_vm: 0,
                g15_xq: KVec::new(),
                g15_xq_after: KVec::new(),
                _room: room,
            },
        )?;

        mod_dev_dbg!(
            self.dev,
            "[Submission {}] Adding {} in_syncs\n",
            id,
            in_sync_count
        );
        for sync in syncs.drain(0..in_sync_count) {
            if let Some(fence) = sync.fence {
                job.add_dependency(fence)?;
            }
        }

        // Validate the number of hardware commands, ignoring software commands
        let nr_hw_commands = nr_render + nr_compute;
        if nr_hw_commands == 0 || nr_hw_commands > MAX_COMMANDS_PER_SUBMISSION {
            cls_pr_debug!(
                Errors,
                "submit: Command count {} out of valid range [1, {}]\n",
                nr_hw_commands,
                MAX_COMMANDS_PER_SUBMISSION - 1
            );
            return Err(EINVAL);
        }

        cmdbuf.rewind();

        let mut command_index = 0;
        let mut vertex_attachments: microseq::Attachments = Default::default();
        let mut fragment_attachments: microseq::Attachments = Default::default();
        let mut compute_attachments: microseq::Attachments = Default::default();

        // Parse the full command buffer submitting as we go
        while !cmdbuf.is_empty() {
            let header: uapi::drm_asahi_cmd_header = cmdbuf.read()?;
            let header_size = header.size as usize;

            // Pre-increment command index to match last_compute/last_render
            command_index += 1;

            for (queue_idx, index) in [header.vdm_barrier, header.cdm_barrier].iter().enumerate() {
                if *index == uapi::DRM_ASAHI_BARRIER_NONE as u16 {
                    continue;
                }
                if let Some(event) = events[queue_idx].get(*index as usize).ok_or_else(|| {
                    cls_pr_debug!(Errors, "Invalid barrier #{}: {}\n", queue_idx, index);
                    EINVAL
                })? {
                    let mut alloc = gpu.alloc();
                    let queue_job = match u32::from(header.cmd_type) {
                        uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_RENDER => job.get_vtx()?,
                        uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_COMPUTE => job.get_comp()?,
                        _ => return Err(EINVAL),
                    };
                    mod_dev_dbg!(self.dev, "[Submission {}] Create Explicit Barrier\n", id);
                    let barrier = alloc.private.new_init(
                        pin_init::zeroed::<fw::workqueue::Barrier>(),
                        |_inner, _p| {
                            let queue_job = &queue_job;
                            try_init!(fw::workqueue::raw::Barrier {
                                tag: fw::workqueue::CommandType::Barrier,
                                wait_stamp: event.fw_stamp_pointer,
                                wait_value: event.value,
                                wait_slot: event.slot,
                                stamp_self: queue_job.event_info().value.next(),
                                uuid: 0xffffbbbb,
                                external_barrier: 0,
                                internal_barrier_type: 1,
                                padding: Default::default(),
                            })
                        },
                    )?;
                    mod_dev_dbg!(self.dev, "[Submission {}] Add Explicit Barrier\n", id);
                    queue_job.add(barrier, vm_slot)?;
                } else {
                    assert!(*index == 0);
                }
            }

            match u32::from(header.cmd_type) {
                uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_RENDER => {
                    let render: uapi::drm_asahi_cmd_render = cmdbuf.read_up_to(header_size)?;

                    self.inner.submit_render(
                        &gpu,
                        &mut job,
                        &render,
                        &vertex_attachments,
                        &fragment_attachments,
                        objects,
                        id,
                        command_index == last_render,
                    )?;
                    events[SQ_RENDER].push(
                        Some(
                            job.sj_frag
                                .as_ref()
                                .expect("No frag queue?")
                                .job
                                .as_ref()
                                .expect("No frag job?")
                                .event_info(),
                        ),
                        GFP_KERNEL,
                    )?;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_COMPUTE => {
                    let compute: uapi::drm_asahi_cmd_compute = cmdbuf.read_up_to(header_size)?;

                    self.inner.submit_compute(
                        &gpu,
                        &mut job,
                        &compute,
                        &compute_attachments,
                        objects,
                        id,
                        command_index == last_compute,
                    )?;
                    events[SQ_COMPUTE].push(
                        Some(
                            job.sj_comp
                                .as_ref()
                                .expect("No comp queue?")
                                .job
                                .as_ref()
                                .expect("No comp job?")
                                .event_info(),
                        ),
                        GFP_KERNEL,
                    )?;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_VERTEX_ATTACHMENTS => {
                    vertex_attachments = build_attachments(&mut cmdbuf, header_size)?;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_FRAGMENT_ATTACHMENTS => {
                    fragment_attachments = build_attachments(&mut cmdbuf, header_size)?;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_COMPUTE_ATTACHMENTS => {
                    compute_attachments = build_attachments(&mut cmdbuf, header_size)?;
                }
                _ => {
                    cls_pr_debug!(Errors, "Unknown command type {}\n", header.cmd_type);
                    return Err(EINVAL);
                }
            }
        }

        mod_dev_dbg!(
            self.dev,
            "Queue {}: Committing job {}\n",
            self.inner.id,
            job.id
        );
        job.commit()?;

        mod_dev_dbg!(self.dev, "Queue {}: Arming job {}\n", self.inner.id, job.id);
        let mut job = job.arm();
        let out_fence = job.fences().finished();
        mod_dev_dbg!(
            self.dev,
            "Queue {}: Pushing job {}\n",
            self.inner.id,
            job.id
        );
        job.push();

        mod_dev_dbg!(
            self.dev,
            "Queue {}: Adding {} out_syncs\n",
            self.inner.id,
            syncs.len()
        );
        for mut sync in syncs {
            if let Some(chain) = sync.chain_fence.take() {
                sync.syncobj
                    .add_point(chain, &out_fence, sync.timeline_value);
            } else {
                sync.syncobj.replace_fence(Some(&out_fence));
            }
        }

        Ok(())
    }
}

#[versions(AGX)]
impl Drop for Queue::ver {
    fn drop(&mut self) {
        mod_dev_dbg!(self.dev, "[Queue {}] Dropping queue\n", self.inner.id);
        // A process that dies with jobs in flight takes its mappings with it,
        // and the scheduler's teardown frees the jobs the GPU still runs: wait
        // for them first (uninterruptibly, the dying process has a SIGKILL
        // pending), so they finish in a live VM rather than fault the GPU.
        // A crashed firmware runs nothing more: there is nothing to wait for,
        // and every queue's teardown would wait out the timeout.
        let crashed = reg_gpu(&self.dev).is_some_and(|g| g.is_crashed());
        let gpu =
            reg_gpu(&self.dev).and_then(|g| g.arc_as_any().downcast::<gpu::GpuManager::ver>().ok());
        // The G15 submissions still held back never run, nor does a job
        // whose dependency signals during the wait below or while the
        // scheduler entity is flushed: run after the kill, such a job would
        // not be ended, and if it ran long its channel would bring a host
        // stop that fails every other client's jobs. Before the wait, under
        // the lock the scheduler's run takes: the jobs already rung are
        // still waited for and killed.
        {
            let mut held = self.g15_held.lock();
            held.dead = true;
            for mut run in held.runs.drain_all() {
                run.cancel(ECANCELED);
            }
        }
        let mut left = msecs_to_jiffies(TEARDOWN_WAIT_MS);
        // As macOS 27.2, the jobs get `G15_KILL_GRACE_MS`, then the firmware
        // ends what still runs (`g15_kill_queue`, `asahi.g15_kill`); the
        // wait goes on for the rest of its time.
        let mut grace = Some(msecs_to_jiffies(G15_KILL_GRACE_MS));
        let mut killed = 0;
        let start = Instant::<Monotonic>::now();
        'wait: for (f, _) in self.inflight.drain_all() {
            if crashed {
                break;
            }
            loop {
                let step = grace.map_or(left, |g| g.min(left));
                match f.wait_timeout(false, step) {
                    Ok(0) => left -= step,
                    Ok(l) => {
                        let used = step.saturating_sub(l);
                        left -= used;
                        grace = grace.map(|g| g.saturating_sub(used));
                        break;
                    }
                    Err(_) => left = 0,
                }
                if let (Some(_), Some(gpu), true) = (grace.take(), gpu.as_ref(), left > 0) {
                    killed = gpu.g15_kill_queue(self.g15_chan.as_ref(), self.g15_rd.as_ref());
                    continue;
                }
                dev_warn!(
                    self.dev.as_ref(),
                    "[Queue {}] Torn down with jobs still running\n",
                    self.inner.id
                );
                break 'wait;
            }
        }
        if killed > 0 {
            dev_info!(
                self.dev.as_ref(),
                "[Queue {}] Its jobs killed ({} command(s)): the teardown took {} ms\n",
                self.inner.id,
                killed,
                start.elapsed().as_millis()
            );
        }
        if let Some(gpu) = gpu {
            if let Some(ch) = self.g15_chan.take() {
                gpu.g15_cl_channel_put(ch);
            }
            if let Some(rd) = self.g15_rd.take() {
                gpu.g15_rd_queue_put(&rd);
            }
            if let Some(uma) = self.g15_uma.take() {
                gpu.g15_uma_put(&uma);
            }
            if let Some(uma) = self.g15_cl_uma.take() {
                gpu.g15_uma_put(&uma);
            }
        }
    }
}
