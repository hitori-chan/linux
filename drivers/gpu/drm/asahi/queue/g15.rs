// SPDX-License-Identifier: GPL-2.0-only

//! G15 submission.
//!
//! A G15 submission does not go through the firmware's work queues: its
//! compute commands become CL jobs on the queue's compute channel and its
//! render commands render passes on the queue's TA and 3D channels (see
//! `gpu::g15`). The commands are rung when the scheduler runs the job, in
//! order, and the job's fence signals once all of them are complete.
//!
//! Spec: channel.md, stream.md.

use super::*;

/// The jobs a run stages before it rings (a render pass is two, TA and 3D),
/// the count at which the firmware's scheduler wakes its executor at stages 1-3
/// (27.2: `byte_FFFFFC0000058A00`), so the scan the ring wakes takes them
/// for one wake. Rung at the first of 8 render passes, that scan, about 40 us on, took 5-7
/// of an 8-pass run and its last ran a wake later: 1211-1216 against
/// 1278-1296 such runs a second from one client, 2139-2371 against
/// 3043-3053 from two (test kernel #913, one boot, two mirrored cycles).
const BELL_JOBS: usize = 8;

/// One command of a submission. `after` makes it wait for the queue's work
/// of the other kind before it: its header's `cdm_barrier` (for a render
/// command) or `vdm_barrier` (for a compute command) is set. Commands of one
/// kind run in order on their channel. `done` is its share of the job's fence
/// (`G15Run::done`). It, the job and the command are boxed at the ioctl, so a
/// step moves as a few words through `run_job`.
pub(super) enum G15Step {
    Cl {
        job: KBox<gpu::G15ClJob>,
        after: bool,
        retire: bool,
        /// It reads the stores and end timestamps of its channel's last job.
        wait_stores: bool,
        done: gpu::G15Done,
    },
    Rd {
        cmd: KBox<gpu::G15RdCmd>,
        rt: gpu::G15Rt,
        after: bool,
        /// It follows a render pass of its submission: it shares its notifier.
        join: bool,
        done: gpu::G15Done,
    },
}

/// A submission's commands not submitted yet.
///
/// A command that waits for the other kind's work goes at once, behind a
/// stamp barrier on that kind's last job (spec: render-firmware.md): once its
/// stores are flushed, or at its retire when the command's flags ask for it,
/// which is macOS's way within a process. A render pass waits on the host for its
/// queue's channels and parameter buffer, which can all be in use for a while,
/// and any command for room in its channel's stamp table.
/// A held-back submission holds back the queue's later ones, since a channel
/// runs its jobs in the order they are rung. The completion poller resumes
/// them (`GpuManager::g15_defer`).
/// A queue's held-back submissions. `dead` once the queue is destroyed: a job
/// that runs after that has no channels left and fails.
#[versions(AGX)]
pub(super) struct G15Held {
    pub(super) runs: KVec<G15Run::ver>,
    pub(super) dead: bool,
}

/// A queue's job fences in the order their jobs ran (`G15_FENCE_ORDER`):
/// each signals once it and every one before it are complete. A job of one
/// kind can complete before an earlier one of the other kind, but the fences
/// of one context must signal in their order: the scheduler keeps only the
/// latest of a context's fences a job waits for (a timeline's points, unwrapped,
/// give it several), a reservation object only the latest of a context's.
#[versions(AGX)]
#[derive(Default)]
pub(super) struct G15Order {
    fences: KVec<(UserFence<JobFence::ver>, bool)>,
}

#[versions(AGX)]
impl G15Order::ver {
    /// Takes the fence of a job about to be rung.
    pub(super) fn push(&mut self, fence: UserFence<JobFence::ver>) -> Result {
        self.fences.push((fence, false), GFP_KERNEL)?;
        Ok(())
    }

    /// `fence`'s commands are complete: it signals once every fence before
    /// it has, and with it the ones after it that waited only for it.
    pub(super) fn complete(&mut self, fence: &FenceObject<JobFence::ver>) {
        let Some(i) = self.fences.iter().position(|(f, _)| f.raw() == fence.raw()) else {
            // Not taken (no memory at its run): it signals alone.
            fence.signal();
            return;
        };
        self.fences[i].1 = true;
        if i > 0 {
            G15_FENCE_HELD.fetch_add(1, Ordering::Relaxed);
        }
        let n = self.fences.iter().take_while(|(_, done)| *done).count();
        for (f, _) in self.fences.drain(..n) {
            f.signal();
        }
    }
}

#[versions(AGX)]
pub(super) struct G15Run {
    gpu: Arc<gpu::GpuManager::ver>,
    chan: Option<Arc<gpu::G15Chan>>,
    rd: Option<Arc<Mutex<gpu::G15RdQueue>>>,
    vm: mmu::VmBind,
    fence: UserFence<JobFence::ver>,
    steps: KVec<Option<G15Step>>,
    next: usize,
    /// Under 27.2, the run counts in the PB table's submit-in-progress word
    /// until it is dropped: once its last command is rung (`run_g15`).
    sip: bool,
    /// The stamp barriers on other queues' jobs (`G15_XQ`), which its first
    /// command of each kind takes, and whether each kind has.
    xq: KVec<gpu::G15After>,
    xq_cl: bool,
    xq_rd: bool,
    /// Its queue's place at the firmware (`G15Places`), from its first render
    /// pass to its end: what it still rings then waits for none.
    busy: Option<gpu::G15Busy>,
    /// Cancelled: its fence never gets the stamps (`JobFence::g15_mark`).
    cancelled: bool,
}

#[versions(AGX)]
impl Drop for G15Run::ver {
    fn drop(&mut self) {
        if self.sip {
            self.gpu.g15_submit_in_progress(false);
        }
    }
}

#[versions(AGX)]
impl G15Run::ver {
    /// Takes what the next step needs, for a render pass (`pass`) a place at
    /// the firmware (`g15_rd_place`) and then its queue's channels and
    /// parameter buffer (`g15_rd_res_get`); returns what it still waits for,
    /// those or room in its channels' stamp tables. The queue gives them up
    /// only before the run's first pass (`g15_rd_gives`). An error is the run's.
    fn acquire(&mut self, pass: bool, wait: bool) -> Result<Option<gpu::G15Hold>> {
        let room = match (pass, &self.chan, &self.rd) {
            (false, Some(chan), _) => chan.stamp_room(),
            (true, _, Some(rd)) => {
                let mut rd = rd.lock();
                if self.busy.is_none() {
                    // In line for a place it could not use yet, it would have
                    // a busy queue give one up for nothing.
                    if rd.blocks_late() {
                        return Ok(Some(gpu::G15Hold::Res));
                    }
                    self.busy = self.gpu.g15_rd_place(&mut rd);
                    if self.busy.is_none() {
                        return Ok(Some(gpu::G15Hold::Place));
                    }
                }
                if !self.xq_rd && self.gpu.g15_rd_gives(&mut rd) {
                    return Ok(Some(gpu::G15Hold::Res));
                }
                match self.gpu.g15_rd_res_get(&mut rd, wait) {
                    Err(e) if e == EAGAIN => {
                        if rd.blocks_late() {
                            // Its place at the firmware is another's too.
                            self.busy = None;
                        }
                        return Ok(Some(gpu::G15Hold::Res));
                    }
                    Err(e) if e == EBUSY => return Ok(Some(gpu::G15Hold::Res)),
                    r => r?,
                }
                rd.stamp_room()
            }
            _ => true,
        };
        Ok((!room).then_some(gpu::G15Hold::Table))
    }

    /// The completion of one command: its share of the job's `fence`. It
    /// holds the timestamp buffers `ts` the command's jobs write to.
    fn done(
        fence: UserFence<JobFence::ver>,
        ts: KVec<fw::job::UserTimestamp>,
    ) -> Result<gpu::G15Done> {
        Ok(KBox::new(
            move |loss: Option<gpu::G15Loss>| {
                let _ts = &ts;
                if let Some(loss) = loss {
                    fence.fail(loss);
                }
                fence.command_complete()
            },
            GFP_KERNEL,
        )?)
    }

    /// Submits `step`. A command that waits for the other kind's work waits
    /// on a stamp barrier on that kind's last job. It rings its doorbell when
    /// `bell`; returns that doorbell, owed when not `bell`. On a stopped
    /// firmware it waits for the resume when `wait`, else the step comes back.
    fn submit(&mut self, step: G15Step, bell: bool, wait: bool) -> Result<gpu::G15Rung<G15Step>> {
        // The first command rung of each kind takes the barriers on other
        // queues' jobs.
        match step {
            G15Step::Cl {
                job,
                after,
                retire,
                wait_stores,
                done,
            } => {
                let rd = self.rd.as_ref().filter(|_| after).and_then(|rd| {
                    rd.lock()
                        .d3()
                        .and_then(|d3| self.gpu.g15_chan_after(&d3.lock()))
                        .map(|a| a.at_retire(retire))
                });
                let xq: &[gpu::G15After] = if self.xq_cl { &[] } else { &self.xq };
                let rung = self.gpu.g15_cl_run(
                    self.chan.as_ref().ok_or(EIO)?,
                    job,
                    self.vm.clone(),
                    rd,
                    wait_stores,
                    xq,
                    done,
                    bell,
                    wait,
                )?;
                Ok(match rung {
                    gpu::G15Rung::Rung(row, class) => {
                        self.xq_cl = true;
                        gpu::G15Rung::Rung(row, class)
                    }
                    gpu::G15Rung::Stopped((job, done)) => gpu::G15Rung::Stopped(G15Step::Cl {
                        job,
                        after,
                        retire,
                        wait_stores,
                        done,
                    }),
                })
            }
            G15Step::Rd {
                cmd,
                rt,
                after,
                join,
                done,
            } => {
                let cl = self
                    .chan
                    .as_ref()
                    .filter(|_| after)
                    .and_then(|ch| self.gpu.g15_chan_after(&ch.lock()))
                    .map(|a| a.at_retire(cmd.barrier_retire));
                let xq: &[gpu::G15After] = if self.xq_rd { &[] } else { &self.xq };
                let rd = self.rd.as_ref().ok_or(EIO)?;
                let rung = self.gpu.g15_rd_pass_run(
                    &mut rd.lock(),
                    self.vm.clone(),
                    &cmd,
                    rt,
                    cl,
                    xq,
                    join,
                    done,
                    bell,
                    wait,
                    self.busy.as_ref().ok_or(EIO)?,
                )?;
                Ok(match rung {
                    gpu::G15Rung::Rung(row, class) => {
                        self.xq_rd = true;
                        gpu::G15Rung::Rung(row, class)
                    }
                    gpu::G15Rung::Stopped((rt, done)) => gpu::G15Rung::Stopped(G15Step::Rd {
                        cmd,
                        rt,
                        after,
                        join,
                        done,
                    }),
                })
            }
        }
    }

    /// Fails the commands not submitted yet.
    pub(super) fn cancel(&mut self, err: Error) {
        self.cancelled = true;
        if let Some(rd) = self.rd.as_ref() {
            self.gpu.g15_rd_leave(&mut rd.lock());
        }
        self.busy = None;
        for _ in self.next..self.steps.len() {
            // The host's error, whichever it is, and none of the client's doing.
            self.fence.fail(err.into());
            self.fence.command_complete();
        }
        self.next = self.steps.len();
    }

    /// Submits the commands whose wait is met, in order. Returns what the
    /// next command waits for, or None once all are submitted. A command
    /// that fails to submit fails itself and every one after it.
    ///
    /// A doorbell rings once [`BELL_JOBS`] jobs are staged and at the run's
    /// last command; one ring as this returns early covers the rest. The
    /// firmware's doorbell handler only sets its class's event bit, the scan
    /// it wakes takes every entry up to the write indices it reads as it
    /// starts, on every row and class, and a ring during a scan brings another
    /// (27.3: `sub_FFFFFC0000038974`, `sub_FFFFFC0000039330`), as does the
    /// scan a job's finish starts: so every entry is taken at that last ring
    /// at the latest, and a pass taken earlier runs no later.
    ///
    /// Room in a stamp table is waited for here when `wait`, for
    /// `G15_RING_WAIT_MS` in all, as it mostly comes sooner than the poller's
    /// next pass. The poller, which other queues' runs and a host stop wait
    /// for, does not wait for it: it looks again at its next pass, for as long
    /// as the jobs ahead take. Nor does it wait for a stopped firmware's
    /// resume: only the rest of its pass ends a stop that left no record. The
    /// command that met the stop is held, nothing of it staged.
    fn advance(&mut self, wait: bool) -> Option<gpu::G15Hold> {
        // A crashed firmware completes nothing: a wait would never be met.
        if self.gpu.is_crashed() {
            self.cancel(ENODEV);
            return None;
        }
        let mut jobs = 0usize;
        let mut owed = None;
        let mut since = None;
        let hold = loop {
            if self.next >= self.steps.len() {
                break None;
            }
            let pass = self.steps[self.next]
                .as_ref()
                .map(|s| matches!(s, G15Step::Rd { .. }));
            match pass.map_or(Ok(None), |pass| self.acquire(pass, wait)) {
                Ok(None) => {}
                Ok(Some(gpu::G15Hold::Table)) if wait && self.gpu.g15_stamp_wait(&mut since) => {
                    continue;
                }
                Ok(hold) => break hold,
                Err(e) => {
                    self.cancel(e);
                    break None;
                }
            }
            if let Some(step) = self.steps[self.next].take() {
                jobs += match step {
                    G15Step::Cl { .. } => 1,
                    G15Step::Rd { .. } => 2,
                };
                let left = self.steps.len() - self.next - 1;
                let bell = jobs >= BELL_JOBS || left == 0;
                match self.submit(step, bell, wait) {
                    // A ring covers every entry published before it.
                    Ok(gpu::G15Rung::Rung(..)) if bell => {
                        jobs = 0;
                        owed = None;
                    }
                    Ok(gpu::G15Rung::Rung(row, class)) => owed = Some((row, class)),
                    // Not rung after all. The reason goes nowhere: only a
                    // run's first hold is counted, never the poller's.
                    Ok(gpu::G15Rung::Stopped(step)) => {
                        self.steps[self.next] = Some(step);
                        break Some(gpu::G15Hold::Table);
                    }
                    Err(e) => {
                        self.cancel(e);
                        break None;
                    }
                }
            }
            self.next += 1;
        };
        // Before the hold is returned or the run is done: the entries
        // published since the last ring.
        if let Some((row, class)) = owed {
            self.gpu.g15_bell(row, class);
        }
        if hold.is_some() {
            return hold;
        }
        if !self.cancelled {
            self.mark();
        }
        None
    }

    /// All its commands rung: the stamps they left on the queue's channels
    /// (each channel's last job, unless complete) go to its fence, for other
    /// queues' jobs that wait for it (`G15_XQ`). The queue's later runs ring
    /// under the same held-back list's lock, so the stamps are this job's.
    fn mark(&self) {
        let cl = self
            .chan
            .as_ref()
            .and_then(|c| self.gpu.g15_chan_after(&c.lock()));
        let d3 = self.rd.as_ref().and_then(|rd| {
            rd.lock()
                .d3()
                .and_then(|d3| self.gpu.g15_chan_after(&d3.lock()))
        });
        self.fence.g15_mark([cl, d3]);
    }

    /// Advances a queue's held-back submissions in order. Returns true once
    /// none is left.
    ///
    /// A run that failed is the pass's last: it may have waited its time for
    /// ring room (`g15_ring_room`), and the next would again. On a crashed
    /// firmware all fail at once, as the poller makes no other pass.
    fn advance_all(held: &mut KVec<Self>) -> bool {
        while let Some(run) = held.first_mut() {
            if run.advance(false).is_some() {
                return false;
            }
            let failed = run.cancelled && !run.gpu.is_crashed();
            let _ = held.remove(0);
            if failed {
                break;
            }
        }
        held.is_empty()
    }
}

#[versions(AGX)]
impl QueueJob::ver {
    /// The scheduler's last look before `run` (`G15_XQ`): each other queue's
    /// job this one waits for, its commands now rung (the scheduler waited for
    /// its scheduled fence), gives the stamp barriers its fence holds; one
    /// still held back, of another VM or not this driver's, or past the
    /// command's records, is returned to be waited for whole.
    pub(super) fn g15_xq_prepare(job: &mut sched::Job<Self>) -> Option<Fence> {
        while let Some(f) = job.g15_xq.pop() {
            if f.is_signaled() {
                continue;
            }
            let marks = sched::finished_parent(&f)
                .and_then(|p| UserFence::<JobFence::ver>::try_from_fence(&p))
                .and_then(|jf| jf.g15_marks(job.g15_vm));
            match marks {
                Some(m)
                    if job.g15_xq_after.len() + m.iter().flatten().count() <= gpu::G15_XQ_MAX =>
                {
                    for a in m.into_iter().flatten() {
                        if job.g15_xq_after.push(a, GFP_KERNEL).is_err() {
                            G15_XQ_WAITED.fetch_add(1, Ordering::Relaxed);
                            return Some(f);
                        }
                    }
                    G15_XQ_FW.fetch_add(1, Ordering::Relaxed);
                }
                _ => {
                    G15_XQ_WAITED.fetch_add(1, Ordering::Relaxed);
                    return Some(f);
                }
            }
        }
        None
    }

    /// Runs a G15 job: rings its commands in order, holding back from the
    /// first that waits for the other kind's work. Each command signals its
    /// share of the job's fence once complete.
    pub(super) fn run_g15(job: &mut sched::Job<Self>) -> Result<Option<dma_fence::Fence>> {
        let gpu = match reg_gpu(&job.dev).map(|g| g.arc_as_any().downcast::<gpu::GpuManager::ver>())
        {
            Some(Ok(gpu)) => gpu,
            _ => return Err(EIO),
        };
        // A run that meets a suspend to RAM waits for its end.
        let _sleep_gate = gpu.g15_run_gate();
        // The submission counts in the PB table's submit-in-progress word
        // only until its last command is rung, a held-back run's included, as
        // on macOS, whose `AGXWorkQueue::didSubmitCommands` counts it out once
        // IOGPU has submitted the commands. 27.2's firmware holds the GPU on
        // for the early-wake timeout (PB +0x9c4, 5 ms) at every idle that
        // finds the word raised (spec: spec/agx-g15c/README.md), so a count held
        // to the job's free kept the GPU on 5 ms after every job.
        // A lost GPU's job is no exception to what follows: `advance` fails it,
        // and its fence signals behind those of the jobs before it, which the
        // poller fails. An error returned here would have the scheduler finish
        // the job at once, ahead of them.
        let sip = !gpu.is_crashed();
        if sip {
            gpu.g15_submit_in_progress(true);
        }
        let t = Instant::<Monotonic>::now();
        let mut run = G15Run::ver {
            gpu: gpu.clone(),
            chan: job.g15_chan.clone(),
            rd: job.g15_rd.clone(),
            vm: job.vm_bind.clone(),
            fence: job.fence.clone(),
            steps: core::mem::take(&mut job.g15_steps),
            next: 0,
            sip,
            xq: core::mem::take(&mut job.g15_xq_after),
            xq_cl: false,
            xq_rd: false,
            busy: None,
            cancelled: false,
        };
        let held = job.g15_held.clone().ok_or(EIO)?;
        let mut list = held.lock();
        // Before its first command is rung: its commands may complete at once.
        if let Some(order) = &job.fence.order {
            if order.lock().push(job.fence.clone()).is_err() {
                pr_warn!("G15: no memory to order a job's fence\n");
            }
        }
        let hold = if list.dead {
            run.cancel(ECANCELED);
            None
        } else if list.runs.is_empty() {
            run.advance(true)
        } else {
            Some(gpu::G15Hold::Behind)
        };
        if let Some(h) = hold {
            gpu.g15_held(h);
            // A run that cannot be held back fails its commands not rung:
            // dropped, they would never complete, and the job never end; left
            // in the list with no deferral, it would hold back the queue for
            // good.
            if list.runs.reserve(1, GFP_KERNEL).is_err() {
                run.cancel(ENOMEM);
            } else {
                let _ = list.runs.push_within_capacity(run);
                if list.runs.len() == 1 {
                    let held = held.clone();
                    let deferred = KBox::new(
                        move || G15Run::ver::advance_all(&mut held.lock().runs),
                        GFP_KERNEL,
                    )
                    .map_err(Error::from)
                    .and_then(|f| gpu.g15_defer(f));
                    if deferred.is_err() {
                        if let Some(mut run) = list.runs.pop() {
                            run.cancel(ENOMEM);
                        }
                    }
                }
            }
        }
        job.did_run = true;
        gpu.g15_ran(t.elapsed());
        Ok(Some(Fence::from_fence(&job.fence)))
    }
}

/// Whether `[va, va + len)` (at least its first byte) lies in the user half
/// (region 0), clear of the VM's kernel range, or `va` is 0 (none). Every
/// user context maps the kernel half (`map_kernel_to_user`), whose
/// GPU-shared heaps hold every client's job states and render scratch: a
/// fixed-function unit pointed there would read or write another client's.
/// The VM's kernel range holds the queue's own pools and parameter buffer,
/// which the firmware trusts.
fn g15_user_va(kernel: &core::ops::Range<u64>, va: u64, len: u64) -> bool {
    let Some(end) = va.checked_add(len.max(1)) else {
        return false;
    };
    va == 0 || (end <= mmu::IOVA_USER_TOP && (end <= kernel.start || va >= kernel.end))
}

/// The most a depth or stencil layer takes: 16384 x 16384 of 4 samples of 4
/// bytes. The layer's own size would need its format and layout; Mesa keeps
/// its buffers far more than this below the kernel range.
const G15_LAYER_MAX: u64 = 1 << 32;

/// The most a draw's index names in the arrays the fixed function reads:
/// 65,536 scissors of 16 bytes (depth biases are 12, the occlusion counters 8
/// by a 15-bit index).
const G15_INDEXED_MAX: u64 = 1 << 20;

/// A layered depth or stencil buffer's span to check: from its base to its
/// last layer's last byte (layer `i` at `base + i * stride`). The ZLS takes
/// the strides as packed words, as Mesa writes them: the main buffer's
/// `(pages - 1) << 14 | 1` in 16 KiB pages, the metadata's `(lines - 1) << 14`
/// in 128-byte cache lines.
fn g15_layers_span(stride: u32, unit: u64, layers: u16) -> u64 {
    ((u64::from(stride) >> 14) + 1) * unit * u64::from(layers.saturating_sub(1)) + G15_LAYER_MAX
}

#[versions(AGX)]
impl Queue::ver {
    /// Converts a render command into a pass's inputs. The VDM stream must
    /// be in [64 GiB, 576 GiB), which the TA job takes in a 40-bit form.
    fn g15_render_cmd(
        r: &uapi::drm_asahi_cmd_render,
        g: &uapi::drm_asahi_cmd_render_g15,
        kernel: &core::ops::Range<u64>,
    ) -> Result<gpu::G15RdCmd> {
        let geom = gpu::G15RdGeom::new(
            u32::from(r.width_px),
            u32::from(r.height_px),
            u32::from(r.layers),
            u32::from(r.samples),
            u32::from(r.utile_width_px),
            u32::from(r.utile_height_px),
            u32::from(r.sample_size_B),
        )
        .inspect_err(|_| {
            cls_pr_debug!(
                Errors,
                "G15 render: invalid geometry {}x{}x{}, {} samples, utile {}x{}\n",
                r.width_px,
                r.height_px,
                r.layers,
                r.samples,
                r.utile_width_px,
                r.utile_height_px
            );
        })?;
        if !(0x10_0000_0000..0x90_0000_0000).contains(&r.vdm_ctrl_stream_base)
            || !g15_user_va(kernel, r.vdm_ctrl_stream_base, 1)
        {
            cls_pr_debug!(
                Errors,
                "G15 render: VDM stream at {:#x}\n",
                r.vdm_ctrl_stream_base
            );
            return Err(EINVAL);
        }
        let (pages, lines) = (
            |s| g15_layers_span(s, 0x4000, r.layers),
            |s| g15_layers_span(s, 0x80, r.layers),
        );
        let vas = [
            ("depth", r.depth.base, pages(r.depth.stride)),
            (
                "depth metadata",
                r.depth.comp_base,
                lines(r.depth.comp_stride),
            ),
            ("stencil", r.stencil.base, pages(r.stencil.stride)),
            (
                "stencil metadata",
                r.stencil.comp_base,
                lines(r.stencil.comp_stride),
            ),
            ("scissor", r.isp_scissor_base, G15_INDEXED_MAX),
            ("depth bias", r.isp_dbias_base, G15_INDEXED_MAX),
            ("occlusion query", r.isp_oclqry_base, G15_INDEXED_MAX),
            ("background program", g.bg[1], 1),
            ("end-of-tile program", g.eot[1], 1),
            ("partial background program", g.partial_bg[1], 1),
            ("partial end-of-tile program", g.partial_eot[1], 1),
        ];
        if let Some((what, va, _)) = vas
            .iter()
            .find(|(_, va, len)| !g15_user_va(kernel, *va, *len))
        {
            cls_pr_debug!(Errors, "G15 render: the {} at {:#x}\n", what, va);
            return Err(EINVAL);
        }
        let zls = |b: &uapi::drm_asahi_zls_buffer| gpu::G15RdZls {
            base: b.base,
            comp_base: b.comp_base,
            stride: u64::from(b.stride),
            comp_stride: u64::from(b.comp_stride),
        };
        let flags = r.flags;
        Ok(gpu::G15RdCmd {
            geom,
            vdm: Some(r.vdm_ctrl_stream_base),
            bg: (g.bg[0], g.bg[1]),
            eot: (g.eot[0], g.eot[1]),
            partial_bg: (g.partial_bg[0], g.partial_bg[1]),
            partial_eot: (g.partial_eot[0], g.partial_eot[1]),
            process_empty: flags
                & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_PROCESS_EMPTY_TILES
                != 0,
            wait_stores: flags & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_WAIT_STORES != 0,
            overlap_vertex: flags & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_OVERLAP_VERTEX
                != 0,
            compute_fragment: flags
                & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_COMPUTE_FRAGMENT
                != 0,
            barrier_retire: flags & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_BARRIER_RETIRE
                != 0,
            mesh_payload: flags & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_MESH_PAYLOAD != 0,
            multisamplectl: r.ppp_multisamplectl,
            zls_pixels: u64::from(r.isp_zls_pixels),
            zls_ctrl: r.zls_ctrl,
            bgobjdepth: r.isp_bgobjdepth,
            bgobjvals: r.isp_bgobjvals,
            depth: zls(&r.depth),
            stencil: zls(&r.stencil),
            scissor: r.isp_scissor_base,
            dbias: r.isp_dbias_base,
            oclqry: r.isp_oclqry_base,
            // The flag is the hardware bit (as on G13).
            isp_ctl: 0xC000
                | u64::from(flags & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_DBIAS_IS_INT),
            merge_x: r.isp_merge_upper_x,
            merge_y: r.isp_merge_upper_y,
            ts_ta: (0, 0),
            ts_3d: (0, 0),
            slc: [gpu::G15SlcRange::default(); gpu::G15_SLC_RANGES],
            slc_count: 0,
            atts: 0,
            rq_ta: None,
            rq_3d: None,
        })
    }

    /// A render pass's SLC ranges from its fragment attachments, as macOS's
    /// kext lists Metal's written render targets for the 3D job
    /// (`AGXCommandQueue::populateCommandHWDSIDData`, rda AGXG15C_1483
    /// `0xfffffe0008e57498`, the passive group `0x100`). Each target gets the
    /// share of the budget that is its share of the targets' size (Metal's
    /// `getUsedResourceGroupsAndWriteRanges`, `0x2127b87e8`, in percent); the
    /// budget is half the GPU's stream size (`chip+0x2a14` / `chip+0x205c`:
    /// macOS takes the larger of its two GPU streams' assigned sizes, 18 MiB
    /// as the boot leaves the quotas). A target within its share is left out,
    /// cached whole under the client's DSID, and passes the rest of it on; a
    /// larger one is listed under the default DSID (`chip+0x2050`) with the
    /// halvings that bring it within its share. At most 16, as Metal sends.
    fn g15_slc_ranges(
        cmdbuf: &mut Reader<'_>,
        size: usize,
        kernel: &core::ops::Range<u64>,
    ) -> Result<([gpu::G15SlcRange; gpu::G15_SLC_RANGES], u32)> {
        const STRIDE: usize = core::mem::size_of::<uapi::drm_asahi_attachment>();
        const BUDGET: u64 = 0x120_0000 / 2;
        const DSID: u8 = 0x18;
        let count = size / STRIDE;
        if count > gpu::G15_SLC_RANGES || count * STRIDE != size {
            return Err(EINVAL);
        }
        let mut atts = [(0u64, 0u64); gpu::G15_SLC_RANGES];
        let mut total = 0u64;
        for a in atts.iter_mut().take(count) {
            let att: uapi::drm_asahi_attachment = cmdbuf.read()?;
            // The item holds the size in lines as a u32.
            // The range goes into the 3D job's list, which the firmware
            // compiles: an attachment in the user half, as every VA a
            // command names.
            if att.flags != 0
                || att.pad != 0
                || att.size > u64::from(u32::MAX) << 7
                || att.pointer == 0
                || !g15_user_va(kernel, att.pointer, att.size)
            {
                cls_pr_debug!(
                    Errors,
                    "G15 submit: an attachment at {:#x}, {:#x} B\n",
                    att.pointer,
                    att.size
                );
                return Err(EINVAL);
            }
            *a = (att.pointer, att.size.div_ceil(128));
            total += a.1;
        }
        let mut ranges = [gpu::G15SlcRange::default(); gpu::G15_SLC_RANGES];
        let mut n = 0usize;
        let mut rest = 0u64;
        for &(va, lines) in atts.iter().take(count) {
            if total == 0 {
                break;
            }
            let percent = (lines * 100 + total / 2) / total;
            if percent == 0 {
                continue;
            }
            let share = rest + percent * BUDGET / 100;
            let (mut bytes, mut shift) = (lines << 7, 0u16);
            // The range list takes `1 << shift` with shift at most 4
            // (`G15SlcRange`): a larger target keeps a sixteenth, over its
            // share.
            while bytes > share && shift < 4 {
                bytes >>= 1;
                shift += 1;
            }
            if bytes == 0 {
                continue;
            }
            rest = share.saturating_sub(bytes);
            if shift == 0 {
                continue;
            }
            ranges[n] = gpu::G15SlcRange {
                va,
                lines: lines as u32,
                dsid: DSID,
                shift,
            };
            n += 1;
        }
        Ok((ranges, n as u32))
    }

    /// Resolves a command's user timestamps (start, end) to the kernel VAs
    /// its jobs write them to, keeping their buffers in `keep`.
    fn g15_timestamps(
        objects: Pin<&xarray::XArray<KBox<file::Object>>>,
        ts: &uapi::drm_asahi_timestamps,
        keep: &mut KVec<fw::job::UserTimestamp>,
    ) -> Result<(u64, u64)> {
        let mut va = [0u64; 2];
        for (va, t) in va.iter_mut().zip([ts.start, ts.end]) {
            if let Some(t) = common::get_timestamp_object(objects, t)? {
                *va = t.mapping.iova() + t.offset as u64;
                keep.push(t, GFP_KERNEL)?;
            }
        }
        Ok((va[0], va[1]))
    }

    /// Checks a command's ray-unit state (`DRM_ASAHI_COMPUTE_RAY_QUERY`, or
    /// a render stage's) against what is traced and what the queue's VM can
    /// back. macOS's kext checks none of it
    /// (`AGXComputeHardwareKernelCommand::parseAndValidate`, `AGXG15C_273`
    /// `0xfffffe0008b86974`, bounds the command only), as its client sizes
    /// the pool, which here is the kernel's. Each address the unit reads from
    /// lies in the VM's user range, clear of its kernel range; the SCS holds
    /// the traversal stacks of its cliques; the compute pool, `cores` cores'
    /// SCS and stacks (`G15ClRq::pool_blocks`).
    fn g15_ray_query(
        &self,
        q: &uapi::drm_asahi_cmd_compute_ray_query,
        cores: u32,
    ) -> Result<(gpu::G15ClRq, usize)> {
        const PAGE: u64 = 0x4000;
        let kernel = self.vm.kernel_range();
        let user = |start: u64, len: u64| -> bool {
            let Some(end) = start.checked_add(len) else {
                return false;
            };
            len != 0
                && start >= mmu::IOVA_USER_USABLE_RANGE.start
                && end <= mmu::IOVA_USER_USABLE_RANGE.end
                && (end <= kernel.start || start >= kernel.end)
        };
        // The default entry's program VA, below its high 16 bits (0: none).
        let entry = q.default_entry[0] & 0xFFFF_FFFF_FFFF;
        // In order: each test runs only once the ones before it passed, so
        // no sum or product below takes an unchecked user value.
        let ok = q.thread_stack <= gpu::G15_RQ_MAX_THREAD_STACK
            && q.table % PAGE == 0
            && q.table_size % 16 == 0
            && q.table_size <= 0x3800
            && user(q.table, q.table_size)
            && q.window % PAGE == 0
            && q.window_last_page <= 0x3FFFF
            && user(q.window, (q.window_last_page + 1) * PAGE)
            && (entry == 0 || user(entry, 8))
            && (1..=7936).contains(&q.scs_pages)
            && q.scs_list_pages == q.scs_pages.div_ceil(256)
            && q.stack_pages <= 0xFFFF
            && (1..=0x60).contains(&q.cliques)
            && q.depth >= 8
            && q.depth % 8 == 0
            // the traversal stacks, 8 bytes a level a ray, in the SCS
            && u64::from(q.depth) * u64::from(q.cliques) * 32 * 8 <= u64::from(q.scs_pages) * 0x1000;
        let rq = gpu::G15ClRq {
            regs: [
                q.table,
                q.table_size,
                q.window,
                q.window_last_page,
                q.default_entry[0],
                q.default_entry[1],
            ],
            scs_pages: q.scs_pages,
            scs_list_pages: q.scs_list_pages,
            stack_pages: q.stack_pages,
            cliques: q.cliques,
            depth: q.depth,
            thread_stack: q.thread_stack,
        };
        match if ok { rq.pool_blocks(cores) } else { None } {
            Some(blocks) => Ok((rq, blocks)),
            None => {
                cls_pr_debug!(
                    Errors,
                    "G15 submit: a ray query's state refused: {:x?}\n",
                    rq
                );
                Err(EINVAL)
            }
        }
    }

    /// Submits compute and render commands, in their order. A compute
    /// command becomes a CL job on the queue's compute channel and a render
    /// command a TA and a 3D job on its render channels, in the VM's
    /// context. The job's fence signals once every command is complete.
    pub(super) fn submit_g15(
        &mut self,
        gpu: &Arc<gpu::GpuManager::ver>,
        id: u64,
        mut syncs: KVec<file::SyncItem>,
        in_sync_count: usize,
        cmdbuf_raw: &[u8],
        objects: Pin<&xarray::XArray<KBox<file::Object>>>,
        room: Option<Held>,
    ) -> Result {
        if gpu.is_crashed() {
            return Err(ENODEV);
        }
        // Parse and validate everything first.
        enum Cmd {
            Cl(
                uapi::drm_asahi_cmd_compute,
                (u64, u64),
                bool,
                Option<gpu::G15ClRq>,
            ),
            Rd(KBox<gpu::G15RdCmd>, bool),
        }
        let mut ts: KVec<KVec<fw::job::UserTimestamp>> = KVec::new();
        let mut cmds: KVec<Cmd> = KVec::new();
        let (mut n_cl, mut n_rd) = (0usize, 0usize);
        // The compute and render pools' blocks the submission's ray queries
        // need (0: none).
        let mut rq_blocks = 0usize;
        let mut rd_rq_blocks = 0usize;
        let cores = gpu.get_dyncfg().id.total_active_cores;
        // The fragment attachments for the next render command.
        let mut slc: Option<([gpu::G15SlcRange; gpu::G15_SLC_RANGES], u32)> = None;
        let kernel = self.vm.kernel_range();
        let mut cmdbuf = Reader::new(cmdbuf_raw);

        // And their count, which `asahi.perfctr`'s pass selector reads.
        let mut atts = 0u32;
        while !cmdbuf.is_empty() {
            let header: uapi::drm_asahi_cmd_header = cmdbuf.read()?;
            let size = header.size as usize;
            // A barrier waits on the previous submissions (0) or on one of
            // this submission's earlier commands of its kind (1..=N).
            let none = uapi::DRM_ASAHI_BARRIER_NONE as u16;
            let (on_rd, on_cl) = (header.vdm_barrier != none, header.cdm_barrier != none);
            if (on_rd && header.vdm_barrier as usize > n_rd)
                || (on_cl && header.cdm_barrier as usize > n_cl)
            {
                cls_pr_debug!(
                    Errors,
                    "G15 submit: invalid barriers {} {}\n",
                    header.vdm_barrier,
                    header.cdm_barrier
                );
                return Err(EINVAL);
            }
            match u32::from(header.cmd_type) {
                uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_COMPUTE => {
                    let csize = core::mem::size_of::<uapi::drm_asahi_cmd_compute>();
                    let c: uapi::drm_asahi_cmd_compute = cmdbuf.read_up_to(size)?;
                    // A stream, not none: VA 0 would only fault the job. Its end
                    // lands in the job state, which nothing reads (Honeykrisp
                    // gives a linked stream base + 64 KiB, its buffer's size
                    // or not), so only the base is checked.
                    let base = c.cdm_ctrl_stream_base;
                    if base == 0 || !g15_user_va(&kernel, base, 1) {
                        cls_pr_debug!(Errors, "G15 compute: the CDM stream at {:#x}\n", base);
                        return Err(EINVAL);
                    }
                    let rq_flag = uapi::drm_asahi_compute_flags_DRM_ASAHI_COMPUTE_RAY_QUERY;
                    let rq = if c.flags & rq_flag != 0 {
                        let qsize = core::mem::size_of::<uapi::drm_asahi_cmd_compute_ray_query>();
                        if !gpu::g15_ray_query(gpu.get_dyncfg()) || size < csize + qsize {
                            cls_pr_debug!(
                                Errors,
                                "G15 submit: a ray query without the feature or its state ({} B)\n",
                                size
                            );
                            return Err(EINVAL);
                        }
                        let q: uapi::drm_asahi_cmd_compute_ray_query = cmdbuf.read()?;
                        cmdbuf.skip(size - csize - qsize);
                        let (rq, blocks) = self.g15_ray_query(&q, cores)?;
                        rq_blocks = rq_blocks.max(blocks);
                        Some(rq)
                    } else {
                        // A longer command's tail is not the next header.
                        cmdbuf.skip(size.saturating_sub(csize));
                        None
                    };
                    let mut keep = KVec::new();
                    let t = Self::g15_timestamps(objects, &c.ts, &mut keep)?;
                    cmds.push(Cmd::Cl(c, t, on_rd, rq), GFP_KERNEL)?;
                    ts.push(keep, GFP_KERNEL)?;
                    n_cl += 1;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_CMD_RENDER => {
                    let rsize = core::mem::size_of::<uapi::drm_asahi_cmd_render>();
                    let gsize = core::mem::size_of::<uapi::drm_asahi_cmd_render_g15>();
                    if size < rsize + gsize {
                        cls_pr_debug!(
                            Errors,
                            "G15 submit: a render command without its G15 part ({} B)\n",
                            size
                        );
                        return Err(EINVAL);
                    }
                    let r: uapi::drm_asahi_cmd_render = cmdbuf.read()?;
                    let g: uapi::drm_asahi_cmd_render_g15 = cmdbuf.read()?;
                    // The stages' ray-unit state, the vertex stage's first.
                    let qsize = core::mem::size_of::<uapi::drm_asahi_cmd_compute_ray_query>();
                    let vtx = r.flags
                        & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_RAY_QUERY_VERTEX
                        != 0;
                    let frag = r.flags
                        & uapi::drm_asahi_render_flags_DRM_ASAHI_RENDER_RAY_QUERY_FRAGMENT
                        != 0;
                    let nq = usize::from(vtx) + usize::from(frag);
                    if nq > 0
                        && (!gpu::g15_ray_query(gpu.get_dyncfg())
                            || size < rsize + gsize + nq * qsize)
                    {
                        cls_pr_debug!(
                            Errors,
                            "G15 submit: a render's ray query without the feature or its state ({} B)\n",
                            size
                        );
                        return Err(EINVAL);
                    }
                    let mut stage = |on: bool| -> Result<Option<gpu::G15ClRq>> {
                        if !on {
                            return Ok(None);
                        }
                        let q: uapi::drm_asahi_cmd_compute_ray_query = cmdbuf.read()?;
                        Ok(Some(self.g15_ray_query(&q, cores)?.0))
                    };
                    let rq_ta = stage(vtx)?;
                    let rq_3d = stage(frag)?;
                    cmdbuf.skip(size - rsize - gsize - nq * qsize);
                    if nq > 0 {
                        // Both stages may hold their SCS and stacks on every
                        // core at once: the render pool backs their sum.
                        let pages = rq_ta.map_or(0, |q| q.pages(cores))
                            + rq_3d.map_or(0, |q| q.pages(cores));
                        let stacks = rq_ta.map_or(0, |q| q.stack_pages(cores))
                            + rq_3d.map_or(0, |q| q.stack_pages(cores));
                        let Some(blocks) = gpu::g15_rq_pool_blocks(pages, stacks) else {
                            cls_pr_debug!(
                                Errors,
                                "G15 submit: a render's ray queries need {} pages per pool\n",
                                pages
                            );
                            return Err(EINVAL);
                        };
                        rd_rq_blocks = rd_rq_blocks.max(blocks);
                    }
                    let mut cmd = Self::g15_render_cmd(&r, &g, &kernel)?;
                    cmd.rq_ta = rq_ta;
                    cmd.rq_3d = rq_3d;
                    if let Some((ranges, count)) = slc.take() {
                        cmd.slc = ranges;
                        cmd.slc_count = count;
                    }
                    cmd.atts = core::mem::take(&mut atts);
                    let mut keep = KVec::new();
                    cmd.ts_ta = Self::g15_timestamps(objects, &r.ts_vtx, &mut keep)?;
                    cmd.ts_3d = Self::g15_timestamps(objects, &r.ts_frag, &mut keep)?;
                    cmds.push(Cmd::Rd(KBox::new(cmd, GFP_KERNEL)?, on_cl), GFP_KERNEL)?;
                    ts.push(keep, GFP_KERNEL)?;
                    n_rd += 1;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_FRAGMENT_ATTACHMENTS => {
                    slc = Some(Self::g15_slc_ranges(&mut cmdbuf, size, &kernel)?);
                    // Checked there: at most `G15_SLC_RANGES`.
                    atts = (size / core::mem::size_of::<uapi::drm_asahi_attachment>()) as u32;
                }
                uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_COMPUTE_ATTACHMENTS
                | uapi::drm_asahi_cmd_type_DRM_ASAHI_SET_VERTEX_ATTACHMENTS => cmdbuf.skip(size),
                t => {
                    cls_pr_debug!(Errors, "G15 submit: command type {} not supported\n", t);
                    return Err(EINVAL);
                }
            }
            // Refused below at the first command past the cap, before the
            // rest of the buffer takes an allocation and its timestamp
            // objects' references for each.
            if cmds.len() > MAX_COMMANDS_PER_SUBMISSION as usize {
                break;
            }
        }
        if cmds.is_empty() || cmds.len() > MAX_COMMANDS_PER_SUBMISSION as usize {
            cls_pr_debug!(
                Errors,
                "G15 submit: {} compute and {} render commands\n",
                n_cl,
                n_rd
            );
            return Err(EINVAL);
        }

        if let Some(room) = &room {
            room.keep(cmds.len());
        }

        // Room in the list for this submission: a failure once the job is armed
        // would drop it.
        self.inflight.reserve(1, GFP_KERNEL)?;

        // 27.2: no count while the job waits for its in-fences either: the
        // firmware would hold the GPU on through each such wait (`run_g15`),
        // where 14.8.3's held it only above the base performance state.
        let op_guard = None;
        let vm_bind = gpu.bind_vm(&self.vm)?;
        let ctx = vm_bind.slot();
        if n_cl > 0 && self.g15_chan.is_none() {
            // The pool first: refused one, the queue has no channel to run a
            // later submission's jobs on the device's pool, which every
            // client shares. One an earlier submission took before it got no
            // channel is this one's, as the render pool below.
            if self.g15_cl_uma.is_none() {
                self.g15_cl_uma = gpu.g15_uma_queue(
                    &self.inner.ualloc,
                    true,
                    self.g15_prio.uma_class(),
                    rq_blocks,
                )?;
            }
            let ch = gpu.g15_cl_channel_get(self.g15_prio, vm_bind.client())?;
            // Its VM's other compute channels, for `gpu::G15_CL_ORDER`; a
            // channel not listed waits for none.
            let _ = gpu.g15_cl_vm_add(Arc::as_ptr(&self.inner.ualloc) as usize, &ch);
            self.g15_chan = Some(ch);
        }
        // A ray query's SCS and driver stacks come from the VM's compute
        // pool: a larger pool when the queue's cannot hold them (its jobs in
        // flight keep the old one), never the device's, which every client
        // shares.
        if rq_blocks > 0
            && self
                .g15_cl_uma
                .as_ref()
                .is_none_or(|u| u.blocks() < rq_blocks)
        {
            let Some(u) = gpu.g15_uma_queue(
                &self.inner.ualloc,
                true,
                self.g15_prio.uma_class(),
                rq_blocks,
            )?
            else {
                cls_pr_debug!(
                    Errors,
                    "G15 submit: no compute pool of {} blocks for a ray query\n",
                    rq_blocks
                );
                return Err(ENOMEM);
            };
            if let Some(old) = self.g15_cl_uma.replace(u) {
                gpu.g15_uma_put(&old);
            }
        }
        if n_rd > 0 && self.g15_rd.is_none() {
            // A pool an earlier submission took before its queue's creation
            // failed is this one's: taken again, it would never be put.
            if self.g15_uma.is_none() {
                self.g15_uma = gpu.g15_uma_queue(
                    &self.inner.ualloc,
                    false,
                    self.g15_prio.uma_class(),
                    rd_rq_blocks,
                )?;
            }
            let q =
                gpu.g15_rd_queue_new(&self.inner.ualloc, self.g15_uma.clone(), self.g15_prio)?;
            let rd = Arc::pin_init(new_mutex!(q, "g15_rd_queue"), GFP_KERNEL)?;
            gpu.g15_rd_queue_add(&rd)?;
            self.g15_rd = Some(rd);
        }
        // A render stage's SCS and driver stacks come from the queue's render
        // pool, as the compute stage's from its compute pool: a larger pool
        // when the queue's cannot hold them, for its passes not yet rung (the
        // rung ones keep theirs), never the device's.
        if rd_rq_blocks > 0
            && self
                .g15_uma
                .as_ref()
                .is_none_or(|u| u.blocks() < rd_rq_blocks)
        {
            let Some(u) = gpu.g15_uma_queue(
                &self.inner.ualloc,
                false,
                self.g15_prio.uma_class(),
                rd_rq_blocks,
            )?
            else {
                cls_pr_debug!(
                    Errors,
                    "G15 submit: no render pool of {} blocks for a ray query\n",
                    rd_rq_blocks
                );
                return Err(ENOMEM);
            };
            if let Some(rd) = self.g15_rd.as_ref() {
                rd.lock().set_uma(u.clone());
            }
            if let Some(old) = self.g15_uma.replace(u) {
                gpu.g15_uma_put(&old);
            }
        }

        // The VM's identity, as `gpu::G15_CL_ORDER`'s list keys it.
        let vm_id = Arc::as_ptr(&self.inner.ualloc) as usize;
        let fence: UserFence<JobFence::ver> = self
            .fence_ctx
            .new_fence::<JobFence::ver>(
                0,
                JobFence::ver {
                    id,
                    pending: Default::default(),
                    order: (G15_FENCE_ORDER.load(Ordering::Relaxed) != 0)
                        .then(|| self.g15_order.clone()),
                    g15_vm: vm_id,
                    g15_marks: Default::default(),
                    lost: Some(self.lost.clone()),
                },
            )?
            .into();
        // The in-syncs' fences, a chain's or an array's one by one
        // (G15_IN_UNWRAP): the scheduler waits for a chain whole, and skips a
        // fence of this queue's own jobs only bare. A skipped fence holds the
        // job back only as the queue's order does: each kind runs in order on
        // its channel, so the first command of each kind waits for the
        // queue's work of the other kind (`own`), whatever its barriers say.
        let unwrap = G15_IN_UNWRAP.load(Ordering::Relaxed) != 0;
        let own_ctx = self.entity.fence_context();
        let mut leaves_all = KVec::new();
        for sync in syncs.drain(0..in_sync_count) {
            let Some(fence) = sync.fence else { continue };
            match unwrap.then(|| fence.leaves().ok()).flatten() {
                Some(leaves) if leaves.len() != 1 || leaves[0].raw() != fence.raw() => {
                    G15_IN_UNWRAPPED.fetch_add(1, Ordering::Relaxed);
                    for leaf in leaves {
                        leaves_all.push(leaf, GFP_KERNEL)?;
                    }
                }
                _ => leaves_all.push(fence, GFP_KERNEL)?,
            }
        }
        // Another queue's job (G15_XQ): the scheduler waits for its scheduled
        // fence only, `g15_xq_prepare` then for its commands' stamps.
        let xq_on = G15_XQ.load(Ordering::Relaxed) != 0;
        let mut deps = KVec::new();
        let mut xqs = KVec::new();
        let mut own = false;
        for leaf in leaves_all {
            let is_own = leaf.context().wrapping_sub(own_ctx) < 2;
            own |= is_own;
            if xq_on && !is_own && !leaf.is_signaled() {
                if let Some(s) = sched::finished_scheduled(&leaf) {
                    G15_XQ_SEEN.fetch_add(1, Ordering::Relaxed);
                    deps.push(s, GFP_KERNEL)?;
                    xqs.push(leaf, GFP_KERNEL)?;
                    continue;
                }
            }
            deps.push(leaf, GFP_KERNEL)?;
        }
        let own = own && G15_IN_OWN.load(Ordering::Relaxed) != 0;
        if own {
            G15_IN_OWNED.fetch_add(1, Ordering::Relaxed);
        }
        let (mut cl_first, mut rd_first) = (own, own);

        // Each step is a few hundred bytes: one allocation, not a copy at each growth.
        let mut steps = KVec::with_capacity(cmds.len(), GFP_KERNEL)?;
        for (c, ts) in cmds.into_iter().zip(ts) {
            let done = G15Run::ver::done(fence.clone(), ts)?;
            let step = match c {
                Cmd::Cl(c, t, after, rq) => {
                    let after = after || core::mem::take(&mut cl_first);
                    let chan = self.g15_chan.as_ref().ok_or(EIO)?;
                    let cdm = Some((c.cdm_ctrl_stream_base, c.cdm_ctrl_stream_end));
                    // A compute job next to the last shares its notifier,
                    // unless it waits for the other kind's work or for the
                    // last job's stores, which the firmware flushes once the
                    // notifier is done.
                    let wait_stores =
                        c.flags & uapi::drm_asahi_compute_flags_DRM_ASAHI_COMPUTE_WAIT_STORES != 0;
                    let join = match steps.last() {
                        Some(Some(G15Step::Cl { job, .. })) if !after && !wait_stores => {
                            Some(job.notifier.clone())
                        }
                        _ => None,
                    };
                    let uma = self.g15_cl_uma.clone();
                    let job = KBox::new(
                        gpu.g15_cl_job_new(&chan.lock(), cdm, ctx, &[], t, join, uma, rq.as_ref())?,
                        GFP_KERNEL,
                    )?;
                    G15Step::Cl {
                        job,
                        after,
                        retire: c.flags
                            & uapi::drm_asahi_compute_flags_DRM_ASAHI_COMPUTE_BARRIER_RETIRE
                            != 0,
                        wait_stores,
                        done,
                    }
                }
                Cmd::Rd(mut cmd, after) => {
                    // An in-sync of the queue's own holds both stages.
                    let own = core::mem::take(&mut rd_first);
                    cmd.compute_fragment &= !own;
                    G15Step::Rd {
                        after: after || own,
                        rt: gpu.g15_rt_new(
                            &cmd.geom,
                            cmd.mesh_payload,
                            &mut self.g15_rt,
                            vm_bind.client(),
                        )?,
                        cmd,
                        join: matches!(steps.last(), Some(Some(G15Step::Rd { .. }))),
                        done,
                    }
                }
            };
            steps.push(Some(step), GFP_KERNEL)?;
            fence.add_command();
        }
        // The compute jobs' metrics slots, zeroed and cleaned above with no
        // barrier: `run_job` publishes the jobs from any CPU.
        if n_cl != 0 {
            crate::mem::sync();
        }

        let mut job = self.entity.new_job(
            1,
            QueueJob::ver {
                dev: self.dev.clone(),
                vm_bind,
                op_guard,
                sj_vtx: None,
                sj_frag: None,
                sj_comp: None,
                fence,
                notifier: self.inner.notifier.clone(),
                notification_count: 0,
                did_run: false,
                id,
                g15_chan: self.g15_chan.clone(),
                g15_rd: self.g15_rd.clone(),
                g15_held: Some(self.g15_held.clone()),
                g15_steps: steps,
                g15_vm: vm_id,
                g15_xq: xqs,
                g15_xq_after: KVec::new(),
                _room: room,
            },
        )?;
        for fence in deps {
            job.add_dependency(fence)?;
        }
        let mut job = job.arm();
        let out_fence = job.fences().finished();
        // In the room reserved above.
        let _ = self
            .inflight
            .push_within_capacity((out_fence.clone(), n_cl + n_rd));
        job.push();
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
