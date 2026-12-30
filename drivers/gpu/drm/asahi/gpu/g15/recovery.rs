// SPDX-License-Identifier: GPL-2.0-only

//! G15 recovery.
//!
//! On a GPU fault or a hang the firmware stops itself, posts a recovery
//! record to the event ring with the table of the jobs it caught, and waits
//! for the host. The host fails the guilty job and resumes the firmware,
//! which then power-cycles the GPU and retires the caught jobs.
//!
//! A hang the firmware does not catch stops the progress word; the host
//! then stops the firmware itself (a host stop), and before the resume sets
//! up again what the firmware's rebuild of its job state forgets: the jobs
//! in flight fail, and the channels, the parameter buffers, the UMA pools and
//! the recovery and per-slot records start over. New work waits for the
//! firmware's restart after the resume.
//!
//! Spec: faults.md, recovery.md.

use super::*;

/// The restart record's kill (event page +0x50AC) by the name macOS gives
/// it: `drainFirmwareEventRing` maps kill 2…6 to sub-reasons 4…8 and
/// `restartWorkQueue` names those (`AGXG15C_273` 0xfffffe0008b8f17c,
/// 0xfffffe0008b52da8, T). 6 is 27.3's: the GPU did not reach forced idle
/// within HwDataB +0x2720's ms of a sleep request. The kext takes any
/// other value for a firmware-detected lockup but 1, which keeps the
/// sub-reason already set.
fn g15_kill_name(kill: u32) -> &'static str {
    match kill {
        2 => "CDM kill timeout",
        3 => "MMU interrupt",
        4 => "FRG kill timeout",
        5 => "DSF pause timeout",
        6 => "sleep forced idle timeout",
        _ => "-",
    }
}

#[versions(AGX)]
impl GpuManager::ver {
    /// Handles a recovery stop: waits for the stop past stop count `count`,
    /// logs what the firmware caught, marks the caught jobs failed, resets
    /// the unfinished TA jobs and resumes the firmware. Does nothing if the
    /// firmware is not stopped, or the GPU is lost. The drain's lock is held.
    pub(super) fn g15_recovery(&self, count: u64, guilty: u32) {
        // Lost while the caller waited for the drain's lock: the recovery that
        // held it got no answer (below).
        if self.is_crashed() {
            return;
        }
        let dev = self.dev.as_ref();
        let e = self.initdata.event_page.raw_ptr().cast::<u8>();
        let ev = &EVP::ver;
        let rr = ev.restart;
        // The firmware posts the record before it sets the stopped flag and
        // the stop count (`EVP`) and starts waiting for the resume. A resume before that would
        // leave the stopped flag set for good, and every later submission
        // would fail, so wait for the count. A wait that ends with the flag
        // clear finds nothing stopped: another recovery resumed this stop
        // already (a host stop's, which took a fault's stop before its record
        // was drained, or the reverse), or the firmware never stopped.
        // Nothing below may then run: it would fail jobs, abort scenes and
        // zero TA-only buffers from the last stop's tables under a running
        // firmware, and leave it a resume with no stop pending.
        // 100 ms of real time, as the IRQ drain waits behind it: each 10 us
        // sleep is a `usleep_range(10, 20)` and a wakeup, so a count of them
        // would wait several times longer.
        let start = Instant::<Monotonic>::now();
        loop {
            crate::mem::dc_civac(e.wrapping_add(ev.stops).cast_const(), 0x14);
            // SAFETY: in-bounds u64/u32 reads of the event page.
            let (n, stopped) = unsafe {
                (
                    (e.add(ev.stops) as *const u64).read_volatile(),
                    (e.add(ev.stopped) as *const u32).read_volatile(),
                )
            };
            if n > count && stopped != 0 {
                break;
            }
            if start.elapsed() >= kernel::time::Delta::from_millis(100) {
                if stopped == 0 {
                    dev_err!(
                        dev,
                        "G15: the firmware is not stopped (count {n:#x}, waited for one past {count:#x}): nothing to recover\n"
                    );
                    return;
                }
                dev_err!(
                    dev,
                    "G15:   the firmware did not stop (count {n:#x}, stopped {stopped}); resuming anyway\n"
                );
                break;
            }
            kernel::time::delay::fsleep(kernel::time::Delta::from_micros(10));
        }
        // A job rung just before the stop may not be in the list yet: its
        // TA would otherwise run after the resume on a set left out of the
        // zeroing below, and its queue's next pass would zero it under that
        // TA; a host stop's re-init would fail it without keeping its
        // buffers.
        self.g15_transit_wait();
        // The firmware's last trace records before the stop.
        self.g15_trace_dump(160);
        crate::mem::dc_civac(e.wrapping_add(ev.jobs).cast_const(), ev.dump_len);
        // The job table's entry `i`: flags, with the stamp index in bits
        // 4-10, and stamp. Read in place, which no lack of memory fails: the
        // firmware is stopped until `g15_resume_272`.
        let entry = |i: usize| {
            let p = e.wrapping_add(ev.jobs + i * 8) as *const u32;
            // SAFETY: in-bounds u32 reads of the event page, `i` below
            // `ev.jobs_n`.
            unsafe { (p.read_volatile(), p.add(1).read_volatile()) }
        };
        let index = |w: u32| (w >> 4) & 0x7F;
        // SAFETY: in-bounds u32 reads of the event page.
        let (kill, host) = unsafe {
            let r32 = |off: usize| (e.add(off) as *const u32).read_volatile();
            (r32(rr + 0x10), r32(ev.host_req) != 0)
        };
        // The caught jobs lead the table (flags bit 0): so many.
        let lead = (0..ev.jobs_n).take_while(|&i| entry(i).0 & 1 != 0).count();
        // The job table's non-empty entries (slot, flags and stamp), the
        // first few.
        let (mut n, mut first) = (0, [(0u32, 0u32, 0u32); 6]);
        // SAFETY: in-bounds u32 and u64 reads of the event page (0xEDE0
        // bytes).
        unsafe {
            let r32 = |off: usize| (e.add(off) as *const u32).read_volatile();
            dev_err!(
                dev,
                "G15: GPU stopped for recovery {}: {} caught job(s), guilty stamp {:#x}, pid {}, kill {} ({}), fault bank {:#x}, busy {:#x}, stopped {}, host-requested {}\n",
                count,
                r32(rr + 4),
                guilty,
                r32(rr + 0xC),
                kill,
                g15_kill_name(kill),
                (e.add(rr + 0x14) as *const u64).read_unaligned(),
                (e.add(rr + 0xC0) as *const u64).read_unaligned(),
                r32(ev.stopped),
                u32::from(host)
            );
        }
        for i in 0..ev.jobs_n {
            let (w, v) = entry(i);
            if i < lead {
                dev_err!(
                    dev,
                    "G15:   caught: stamp index {}, stamp {:#x}, flags {:#x}\n",
                    index(w),
                    v,
                    w & 0xE
                );
            }
            if w != 0 {
                if n < first.len() {
                    first[n] = (i as u32, w, v);
                }
                n += 1;
            }
        }
        dev_err!(
            dev,
            "G15:   job table: {n} non-empty entries, first (slot, flags, stamp) {:x?}\n",
            &first[..n.min(6)]
        );
        let mut cleared = 0;
        let mut pbs = 0u64;
        // Each logged buffer's first blocks, to place an MMU fault.
        let mut spans: KVec<(u32, u64, u64)> = KVec::new();
        // Each pending pass's render-target memory: (n, name, start, size).
        let mut rts: KVec<(u32, &'static str, u64, usize)> = KVec::new();
        // The processes with jobs pending: a host stop has no guilty pid, so
        // the channels' owners (state +0x50) say whose jobs it fails.
        let mut owners: KVec<(u32, u32, u32)> = KVec::new();
        let mut shown = 0;
        // The oldest unfinished job by age (n counts per channel, so the
        // lowest n is not the oldest): (n, stamp, age in ms, its 3D or CL
        // channel, its TA channel and TA stamp).
        type Oldest = (u32, u32, i64, Arc<G15Chan>, Option<(Arc<G15Chan>, u32)>);
        let mut head: Option<Oldest> = None;
        // The MMU fault at the stop, read as macOS's restartWorkQueue does:
        // the firmware selected the bank of the latched fault and left it in
        // effect. A hang has none.
        let fault = self.get_fault_info();
        // The contexts of the caught jobs, in a bit each, the entries whose job
        // was found, and the VM of one.
        let (mut caught, mut found, mut vm) = (0u64, 0u128, None);
        let mut pending = self.g15_pending();
        for p in pending.iter_mut() {
            {
                let ch = p.chan.lock();
                // SAFETY: an in-bounds u32 read of the channel's state block.
                let pid = unsafe {
                    ch.state
                        .raw_ptr()
                        .add(CHAN::ver.pid)
                        .cast::<u32>()
                        .read_volatile()
                };
                match owners
                    .iter_mut()
                    .find(|o| o.0 == pid && o.1 == ch.stamp_index)
                {
                    Some(o) => o.2 += 1,
                    None => {
                        let _ = owners.push((pid, ch.stamp_index, 1), GFP_ATOMIC);
                    }
                }
            }
            // The firmware's counts of each parameter buffer with a pass in
            // flight, logged once: its post-recovery walk holds back a buffer
            // whose 3D completions differ from the host's count.
            if let G15Work::Rd(pass) = &p.work {
                let (id, c) = pass.pb_counts();
                if id < 64 && pbs & 1 << id == 0 {
                    pbs |= 1 << id;
                    let (b0, b1) = pass.pb_blocks();
                    let _ = spans.push((id, b0, b1), GFP_ATOMIC);
                    dev_info!(
                        dev,
                        "G15:   PB {id}: 3D done {}, TA done {}, TAs in flight {}, gate {}, 3D submitted {}, blocks {b0:#x}..{b1:#x}\n",
                        c[0],
                        c[1],
                        c[2],
                        c[3],
                        c[4]
                    );
                    let d = self.g15_pb_desc(id);
                    let l = pass.pb_lists([d[2], d[3]]);
                    dev_info!(
                        dev,
                        "G15:   PB {id} lists: pages {}, start {}, head {}, published {}, zero free page entries {}, zero block entries {}\n",
                        l[0],
                        l[1],
                        l[2],
                        l[3],
                        l[4],
                        l[5]
                    );
                    let ((asked, done), s) = pass.pb_use();
                    dev_info!(
                        dev,
                        "G15:   PB {id} use: ring {:#x} {:#x}, partial renders {asked} asked {done} done, most pages a pass {}, in use {}, out-of-pages TAs resumed {} after a partial render {} without, reset {}\n",
                        d[2],
                        d[3],
                        s[0],
                        s[1],
                        s[2],
                        s[3],
                        s[4]
                    );
                }
            }
            let age = p.since.elapsed().as_millis();
            if !p.signaled && !head.as_ref().is_some_and(|h| age <= h.2) {
                head = Some((
                    p.n,
                    p.stamp,
                    age,
                    p.chan.clone(),
                    p.ta.as_ref().map(|(c, st)| (c.clone(), *st)),
                ));
            }
            if let G15Work::Rd(pass) = &p.work {
                for (name, b, l) in pass.rt.shared_spans() {
                    if !rts.iter().any(|r| r.2 == b && r.1 == name) {
                        let _ = rts.push((p.n, name, b, l), GFP_ATOMIC);
                    }
                }
            }
            let idx = p.chan.lock().stamp_index;
            let ta = p.ta.as_ref().map(|(c, st)| (c.lock().stamp_index, *st));
            let mut hit = None;
            for i in 0..lead {
                let (w, v) = entry(i);
                if (index(w) == idx && v == p.stamp) || ta == Some((index(w), v)) {
                    hit = Some(hit.unwrap_or(0) | w);
                    vm = Some(p._vm.id());
                    caught |= 1u64.checked_shl(p.ctx).unwrap_or(0);
                    found |= 1u128.checked_shl(i as u32).unwrap_or(0);
                }
            }
            // The first four, and every caught one.
            if (shown < 4 || hit.is_some()) && !p.signaled {
                shown += 1;
                let slots = |c: &G15ClChannel| {
                    let b = c.state.raw_ptr().wrapping_add(0x20);
                    crate::mem::dc_civac(b.cast_const(), 16);
                    // SAFETY: in-bounds u32 reads of the channel's state block.
                    unsafe {
                        let w = b as *const u32;
                        (
                            w.read_volatile(),
                            w.add(1).read_volatile(),
                            w.add(2).read_volatile(),
                        )
                    }
                };
                let (h, f) = p.chan.shared.words();
                let d3 = slots(&p.chan.lock());
                let ta = p.ta.as_ref().map(|(c, st)| {
                    let c = c.lock();
                    let (h, f) = c.words();
                    (*st, h, f, slots(&c))
                });
                let rt = match &p.work {
                    G15Work::Rd(pass) => Some(pass.rt.span()),
                    G15Work::Cl(_) => None,
                };
                dev_err!(
                    dev,
                    "G15:   pending job {}: n {} ctx {} stamp {:#x}, words host {:#x} fw {:#x}, slots (read, seen, write) {:x?}, age {} ms, fw seen {}; TA (stamp, host, fw, slots) {:x?}; rt (va, size) {:x?}\n",
                    shown,
                    p.n,
                    p.ctx,
                    p.stamp,
                    h,
                    f,
                    d3,
                    p.since.elapsed().as_millis(),
                    p.fw_at.is_some(),
                    ta,
                    rt
                );
                if let G15Work::Rd(pass) = &p.work {
                    let g = &pass.geom;
                    dev_err!(
                        dev,
                        "G15:     {}target {}x{}x{}, utile config {:#x}, n {}; ring instance {:?}; ring {:x?}, aux_fb {:x?}\n",
                        if hit.is_some() { "caught; " } else { "" },
                        g.w,
                        g.h,
                        g.layers,
                        g.utile_config,
                        g.n,
                        pass.rt.ring_index(),
                        pass.rt.shared_spans()[0],
                        pass.rt.shared_spans()[11]
                    );
                }
            }
            // A killed job's own error stays. The host's own stop lists the jobs
            // in the slots too, none of them guilty: `g15_host_reinit` tells
            // those, by what each was told before and whether it hung.
            if let Some(w) =
                hit.filter(|w| !(host && w & 2 == 0) && !p.error.is_some_and(|l| l.own))
            {
                p.error = Some(G15Loss::from(if w & 2 != 0 { EIO } else { ECANCELED }));
            }
            // An unfinished listed TA job's scene is aborted: the walk marks
            // a TA job in an active slot done without running it, and its 3D
            // job would draw a tilemap that was never written. A TA job that
            // kicks again clears the mark. Its tail-pointer cache is zeroed
            // with the rest of its queue's TA-only buffers before the resume.
            // The table lists every registered TA job (flags & 9 = 9),
            // anywhere in its 128 entries (27.2: 448), as macOS's
            // processFirmwareTACommandsRecovery walks them.
            if let (Some((tc, st)), G15Work::Rd(pass)) = (p.ta.as_ref(), &p.work) {
                let tc = tc.lock();
                if (0..ev.jobs_n)
                    .map(entry)
                    .any(|(w, v)| w & 9 == 9 && index(w) == tc.stamp_index && v == *st)
                    && !self.g15_cl_done(&tc, *st)
                {
                    pass.abort_scene();
                    cleared += 1;
                }
            }
        }
        // The guilty job of a record is surely so if a fault is its context's: the
        // firmware takes it from the slots of the VM that faulted (27.3:
        // `sub_FFFFFC000001381C`). For a hang it takes the first busy slot,
        // TA, 3D, then CL (`sub_FFFFFC0000007754`), a compositor's as well as
        // the culprit's: only where all the caught jobs are of one context. And
        // it stops honest ones, of every kind (hangs.md): not before the third
        // time.
        let alone = caught.count_ones() == 1 && found.count_ones() as usize == lead;
        let own = match kill {
            _ if host => None,
            3 => fault.map(|f| f.vm_slot),
            0 => alone
                .then(|| caught.trailing_zeros())
                .filter(|_| vm.is_some_and(|vm| self.g15_often(vm, G15_EXCUSED_MS))),
            _ => None,
        };
        // Nor is a fault surely its context's doing in the memory that the driver
        // has mapped there: the kernel half, and the VM's range of the kernel's.
        // An address of 0 is a null pointer's, or one of the kernel half that the
        // register does not tell (faults.md): only with no other context's job
        // caught.
        let ours = |p: &G15ClPending| {
            fault.is_some_and(|f| {
                f.address & 1 << 42 != 0
                    || p._vm.kernel_range().contains(&f.address)
                    || f.address == 0 && !alone
            })
        };
        for p in pending
            .iter_mut()
            .filter(|p| own == Some(p.ctx) && !ours(p))
        {
            if let Some(l) = p.error.as_mut().filter(|l| l.err == EIO) {
                l.own = true;
            }
        }
        drop(pending);
        if cleared != 0 {
            dev_info!(
                dev,
                "G15:   {cleared} unfinished TA job(s): scenes aborted\n"
            );
        }
        for (pid, idx, n) in owners.iter() {
            dev_err!(
                dev,
                "G15:   {n} pending job(s) of pid {pid} on stamp index {idx}\n"
            );
        }
        if let Some((n, stamp, age, d3, ta)) = head {
            let name = if ta.is_some() { "3D" } else { "CL" };
            dev_err!(
                dev,
                "G15:   the oldest unfinished job: n {n} stamp {stamp:#x}, {age} ms\n"
            );
            Self::g15_dump_chan_raw(dev, name, &d3.lock());
            Self::g15_dump_stamp_entry(dev, name, &d3.lock(), stamp.wrapping_sub(0x100));
            Self::g15_dump_stamp_entry(dev, name, &d3.lock(), stamp);
            if let Some((ta, ts)) = ta {
                Self::g15_dump_chan_raw(dev, "TA", &ta.lock());
                Self::g15_dump_stamp_entry(dev, "TA", &ta.lock(), ts.wrapping_sub(0x100));
                Self::g15_dump_stamp_entry(dev, "TA", &ta.lock(), ts);
            }
        }
        if let Some(fi) = fault {
            dev_err!(dev, "G15:   fault: {fi:x?}\n");
            // A kernel VA comes masked to 43 bits.
            let kva = if fi.address & 1 << 42 != 0 {
                fi.address | !G15_GPU_VA_MASK
            } else {
                fi.address
            };
            if let Some(a) = self.alloc.try_lock() {
                for (name, h) in [
                    ("rt", &a.rt),
                    ("gpu", &a.gpu),
                    ("shared", &a.shared),
                    ("job", &a.job),
                    ("job_fw", &a.job_fw),
                    ("stamp", &a.stamp),
                    ("fw_nc", &a.fw_nc),
                    ("gpu_tables", &a.gpu_tables),
                    ("gpu_fw_nc", &a.gpu_fw_nc),
                ] {
                    match h.locate(kva) {
                        Some((b, l, None)) => dev_err!(
                            dev,
                            "G15:   the fault is in the {name} heap's block {b:#x}+{l:#x}\n"
                        ),
                        Some((b, l, Some(o))) => dev_err!(
                            dev,
                            "G15:   the fault is {o:#x} into the guard page after the {name} heap's block {b:#x}+{l:#x}\n"
                        ),
                        None => (),
                    }
                }
            }
            // A buffer that holds the fault, or ends less than 32 KiB below it.
            for &(n, name, b, l) in rts.iter() {
                if (b..b + l as u64 + 0x8000).contains(&kva) {
                    dev_err!(
                        dev,
                        "G15:   the fault is at {:#x} of job n {n}'s {name} {b:#x}+{l:#x}\n",
                        kva - b
                    );
                }
            }
            for &(id, b0, b1) in spans.iter() {
                if (b0..b1).contains(&fi.address) {
                    dev_err!(
                        dev,
                        "G15:   the fault is in PB {id}'s block {}\n",
                        (fi.address - b0) / super::pb::PB_BLOCK_SIZE as u64
                    );
                }
            }
        } else {
            dev_err!(dev, "G15:   no MMU fault latched (a hang)\n");
        }
        // The rings at the stop: each one's write, read and CFI words, the
        // entries about the TA ring's read index and the 3D ring's last
        // three. An entry the firmware never took has its read behind its
        // write; a lost kick shows read at write with jobs unretired.
        // Each row a render job was ever written to (its write words not
        // both 0).
        let written = |k: usize| {
            let p = self.g15_ring_base(k).wrapping_add(k * fw::g15::RING_STRIDE);
            self.g15_ring_clean(k, p.cast_const(), 4);
            // SAFETY: an in-bounds u32 read of the 128 KiB ring region.
            unsafe { (p as *const u32).read_volatile() != 0 }
        };
        for row in 0..fw::g15::ROWS {
            // A crash since the check above: no read of the SRAM
            // (`g15_crash_dump`).
            if self.is_crashed() {
                break;
            }
            let (ta, d3) = (fw::g15::ring(row, 0), fw::g15::ring(row, 1));
            if !written(ta) && !written(d3) {
                continue;
            }
            self.g15_dump_ring_stall(ta);
            self.g15_dump_ring_entries(d3);
            for (_, idx, _) in owners.iter() {
                self.g15_dump_ring_stamp(ta, *idx);
                self.g15_dump_ring_stamp(d3, *idx);
            }
        }
        // The pools with jobs in flight (and the device's), as the stop left
        // them.
        self.g15_uma_each(|uma| {
            if uma.slot < G15_UMA_POOLS || !uma.idle() {
                uma.log(dev.as_ref(), &self.initdata.umap_table, "at the stop");
            }
        });
        // Every render queue's TA-only buffers start zeroed, as macOS's
        // `affectedByHardwareReset` does after any restart: now, with the
        // firmware stopped, for the sets of the passes in flight; the others
        // before their next pass is staged. The generation moves under the
        // rings lock, which a pass checks it under (`g15_rd_submit_pass`).
        let rt_gen = {
            let _rings = self.g15.rings.lock();
            self.g15
                .rt_gen
                .fetch_add(1, Ordering::Relaxed)
                .wrapping_add(1)
        };
        let mut sets = 0;
        for p in self.g15_pending().iter() {
            if let G15Work::Rd(pass) = &p.work {
                sets += u32::from(pass.rt.clear_ta_state(rt_gen));
            }
        }
        dev_info!(
            dev,
            "G15:   the TA-only buffers of {sets} render queue(s) zeroed\n"
        );
        // A counters' session ends with the recovery (`asahi.perfctr`).
        self.g15_perfctr_recovery();
        // A host stop: the re-init before the resume.
        let mut orphans = if host {
            self.g15_host_reinit()
        } else {
            KVec::new()
        };
        // The resume, in two steps through the stopped flag (the kext's
        // `restartWorkQueue`): from 1 (stopped for the pre-recovery) the host
        // writes 2 (`resumeFirmwarePreRecovery`), waits for the firmware's 3
        // (`isFirmwareStoppedForPostRecovery`), then writes 0
        // (`resumeFirmwarePostRecovery`). The host's work between the two
        // in the kext (a walk over its work queues' stamps, not decoded) is
        // not done.
        // Counted before the flag clears: a host stop the poller sends once
        // the firmware runs again would else take this recovery for one that
        // came after its message, and leave its own stop to nobody
        // (`g15_check_progress`).
        *self.g15.resumes.lock() += 1;
        if !self.g15_resume_272(e, ev.stopped) {
            // It is stopped for good, and would be found so at every pass of
            // the poller: the device is lost, as after a failed wake.
            self.g15_lost();
            self.g15_kick(true);
        }
        if host {
            // The submissions keep waiting, for the firmware's restart
            // (`g15_check_restart`), and the failed jobs' buffers stay until
            // the firmware runs on its rebuilt state.
            *self.g15.restart_since.lock() = Some(Instant::<Monotonic>::now());
            // With the jobs `g15_track` failed since the re-init
            // (`g15_orphan`): all go at this restart's end.
            let mut kept = self.g15.orphans.lock();
            if kept.reserve(orphans.len(), GFP_KERNEL).is_ok() {
                for p in orphans.drain_all() {
                    let _ = kept.push_within_capacity(p);
                }
            } else {
                core::mem::forget(orphans);
            }
        }
        // After the flag is clear.
        self.g15_wake_waiting();
        self.g15_irq_unmask();
    }

    /// Wakes the submissions that met a stop (`g15_wait_resume`), after what
    /// they check has changed and once none is between its check and its wait,
    /// which the lock covers. Nothing else is taken under that lock, so the
    /// crash's callback may take it.
    pub(crate) fn g15_wake_waiting(&self) {
        drop(self.g15.resumes.lock());
        self.g15.resume_cv.notify_all();
    }

    /// Sets up again, with the firmware stopped by the host, what its
    /// rebuild of the job state forgets (the kext's `restartWorkQueue`,
    /// spec: recovery.md, "The host's side", step 6). Every job in flight
    /// fails, as IOGPU's `forceCompleteAllStamps` and the error on every
    /// unretired command do, and is returned to be freed once the restart
    /// is done (`g15_check_restart`).
    /// Their channels start over now; every other channel and render queue
    /// at its next submission (`G15State::reset_gen`). Every parameter
    /// buffer's counts and the UMA pools start over, and the event page's
    /// `+0x51B4` asks the resume for the rebuild. Not done: the VM slots stay
    /// bound (the kext unbinds them), and HwDataA and the power block keep
    /// their values (the kext writes its boot values again).
    fn g15_host_reinit(&self) -> KVec<G15ClPending> {
        self.g15_chan_errs_drop();
        // The list is held from here until it is taken below: a submission
        // sets its channel up again from the new generation on, which moves
        // the stamp words to the channel's last stamp, and a walk would then
        // signal jobs that never ran as complete.
        let mut pending = self.g15_pending();
        // The stopped firmware writes no word: a job complete by now, its
        // event not seen yet or lost, is no job in flight. Read before the
        // new generation and before any channel below is set up again.
        self.g15_signal_reached(&mut pending);
        // Under the rings lock: a submission publishes either before the new
        // generation, which its `g15_track` then finds (unless the job is
        // already in the list taken below), or after it, where
        // `g15_ring_room` sees the restart.
        {
            let _rings = self.g15.rings.lock();
            self.g15.restarting.store(true, Ordering::Release);
            // Released after the restart's flag: a `g15_track` that finds the
            // new generation finds the restart too (`g15_orphan`).
            self.g15.reset_gen.fetch_add(1, Ordering::Release);
        }
        // With those tracked meanwhile.
        self.g15_pending_more(&mut pending);
        let (mut orphans, mut left) = pending.take();
        drop(pending);
        // What others lose by it: jobs, those of them begun, the processes. A
        // channel set up again below forgets which of its jobs had begun.
        let (mut lost, mut begun) = (0, 0);
        let mut pids: KVec<u32> = KVec::new();
        for p in Iterator::chain(orphans.iter_mut(), left.iter_mut()).filter(|p| !p.signaled) {
            let loss = p.error.take().unwrap_or_else(|| {
                // One stop beside others' jobs does not say whose doing it is:
                // the only job past its time at three of them hangs.
                let often = |vm: u64| self.g15_often(vm, G15_BESIDE_MS);
                match p.hung || p.looks.alone && often(p._vm.id()) {
                    true => G15Loss::own(ETIMEDOUT),
                    false => ECANCELED.into(),
                }
            });
            if !loss.own {
                lost += 1;
                begun += u32::from(
                    p.chan.shared.started(p.stamp)
                        || p.ta.as_ref().is_some_and(|(c, st)| c.shared.started(*st)),
                );
                if !pids.contains(&p.pid) {
                    let _ = pids.push(p.pid, GFP_ATOMIC);
                }
            }
            p.end(Some(loss));
        }
        for p in Iterator::chain(orphans.iter_mut(), left.iter_mut()) {
            self.g15_chan_fresh(&mut p.chan.lock());
            if let Some((tc, _)) = p.ta.as_ref() {
                self.g15_chan_fresh(&mut tc.lock());
            }
        }
        if lost != 0 {
            dev_err!(
                self.dev.as_ref(),
                "G15:   the stop lost {lost} job(s) of {} process(es) that no fault is laid to, {begun} of them begun\n",
                pids.len()
            );
        }
        // The incoming jobs the list had no room for go with the rest; with
        // no room for them either, they are never freed, as the stopped work
        // may still write their buffers (`g15_recover`'s orphans).
        if orphans.is_empty() {
            orphans = left;
        } else if !left.is_empty() {
            if orphans.reserve(left.len(), GFP_KERNEL).is_ok() {
                for p in left.drain_all() {
                    let _ = orphans.push_within_capacity(p);
                }
            } else {
                core::mem::forget(left);
            }
        }
        // The destroyed queues' channels too, which their jobs alone keep
        // from `g15_reclaim_dead`: a dead channel left behind would stop the
        // firmware again at every check.
        for (d, _) in self.g15.dead_chans.lock().iter() {
            for c in d.chans() {
                self.g15_chan_fresh(&mut c.lock());
            }
        }
        let ini = &self.initdata;
        let mut pbs = 0;
        for (id, st) in self.g15.pb_states.lock().iter().enumerate() {
            let Some(st) = st else { continue };
            // Entry `id` of the 64-entry table, the state's own.
            st.reset_counts(W::of(&ini.pb_desc_table).at(16 * id));
            pbs += 1;
        }
        self.g15_uma_each(|uma| uma.reset());
        // The recovery block (channel table +0x26C) but its state word
        // (+0x00), which the restart clears when done (`g15_check_restart`):
        // with the host-requested word (+0x04) left set, every later
        // stuck-job event stops the firmware again as a host stop, with no
        // record. 27.3's handler clears it, +0x0C and +0x20..+0x47 itself,
        // but only after the resume. Then the per-slot records (channel table
        // +0x254, +0x25C, +0x264) as at boot: the firmware's post-recovery
        // walk, which clears them after its own stops, skips a host stop.
        let rb = ini.buf_0x238.raw_ptr();
        // SAFETY: in-bounds stores into the four buffers, which the stopped
        // firmware does not touch, sized as `g15_channel_table` allocates.
        let state = unsafe {
            core::ptr::write_bytes(rb.add(4), 0, 0x5C);
            core::ptr::write_bytes(ini.buf_0x218.raw_ptr(), 0, TA_RECORDS::ver);
            let b = ini.buf_0x220.raw_ptr();
            core::ptr::write_bytes(b, 0, 0x1248 / 4);
            b.add(0xC18 / 4).write_volatile(u32::MAX);
            b.add(0xC30 / 4).write_volatile(u32::MAX);
            core::ptr::write_bytes(ini.buf_0x228.raw_ptr(), 0, 0xE10);
            rb.cast::<u32>().read_volatile()
        };
        crate::mem::dc_civac(rb.cast_const(), 0x60);
        crate::mem::dc_civac(ini.buf_0x218.raw_ptr().cast_const(), TA_RECORDS::ver);
        crate::mem::dc_civac(ini.buf_0x220.raw_ptr().cast::<u8>().cast_const(), 0x1248);
        crate::mem::dc_civac(ini.buf_0x228.raw_ptr().cast_const(), 0xE10);
        // The resume rebuilds the job state (+0x51B4), and the two words the
        // firmware's next configuration snapshot reads start as at boot.
        let e = ini.event_page.raw_ptr().cast::<u8>();
        let ev = &EVP::ver;
        // SAFETY: in-bounds u32 stores into the event page.
        unsafe {
            e.add(ev.one).cast::<u32>().write_volatile(1);
            e.add(0x08).cast::<u32>().write_volatile(0);
            e.add(ev.snap).cast::<u32>().write_volatile(0);
        }
        crate::mem::dc_civac(e.wrapping_add(ev.one).cast_const(), 4);
        crate::mem::dc_civac(e.wrapping_add(0x08).cast_const(), 4);
        crate::mem::dc_civac(e.wrapping_add(ev.snap).cast_const(), 4);
        dev_err!(
            self.dev.as_ref(),
            "G15:   host stop: {} job(s) failed; their channels, {pbs} parameter buffer(s), the UMA pools, the recovery block (state {state}) and the per-slot records set up again\n",
            orphans.len()
        );
        orphans
    }

    /// Ends the wait for the firmware's restart after a host stop's resume.
    /// The restart skips every ring entry still pending (each ring's read
    /// index set to its write index), which an entry written before it would
    /// be lost to, and then clears the recovery block's state word. Once the
    /// word is 0, or after `G15_RESTART_MS`, the held-back submissions go on
    /// and every class is rung for them: the firmware's own wake after a host
    /// stop scans only the TA rings.
    pub(super) fn g15_check_restart(&self) {
        if !self.g15.restarting.load(Ordering::Acquire) {
            return;
        }
        let Some(since) = *self.g15.restart_since.lock() else {
            // Not resumed yet.
            return;
        };
        let state = self.g15_restart_state();
        let ms = since.elapsed().as_millis();
        if state != 0 && ms < i64::from(G15_RESTART_MS) {
            return;
        }
        if state == 0 {
            dev_info!(
                self.dev.as_ref(),
                "G15:   the firmware's restart done after {ms} ms\n"
            );
            self.g15_ctl_even();
        } else {
            dev_err!(
                self.dev.as_ref(),
                "G15:   the firmware's restart not done after {ms} ms (state {state}); going on\n"
            );
        }
        *self.g15.restart_since.lock() = None;
        // Before the flag below: who finds that down finds this.
        self.g15.restart_late.store(state != 0, Ordering::Relaxed);
        // The restart ends under the orphans' lock: a job `g15_track` fails
        // before goes with them, one after at once (`g15_orphan`).
        let orphans = {
            let mut orphans = self.g15.orphans.lock();
            self.g15.restarting.store(false, Ordering::Release);
            core::mem::take(&mut *orphans)
        };
        *self.g15.resumes.lock() += 1;
        self.g15.resume_cv.notify_all();
        self.g15_irq_unmask();
        for row in 0..fw::g15::ROWS {
            for class in 0..3 {
                let _ = self.g15_send(EP_DOORBELL, MSG_TX_DOORBELL | fw::g15::bell(row, class));
            }
        }
        // A restart not done may still end and run the hung job on: its
        // buffers are leaked rather than freed under it, with all each job
        // holds (its stamp indices, its VM's generation, so that VM's deferred
        // unmaps wait), until a reboot. A firmware past its restart's time is
        // taken as dead.
        if state != 0 {
            core::mem::forget(orphans);
        }
    }

    /// The recovery block's state word: not 0 from a host stop until the end
    /// of the firmware's restart.
    fn g15_restart_state(&self) -> u32 {
        let rb = self.initdata.buf_0x238.raw_ptr().cast::<u32>();
        crate::mem::dc_civac(rb.cast::<u8>().cast_const(), 4);
        // SAFETY: an in-bounds u32 read of the recovery block.
        unsafe { rb.read_volatile() }
    }

    /// Whether a restart that `g15_check_restart` went on without is still to
    /// end: until then it may skip an entry put in a ring now, which then
    /// looks consumed, with no new generation to tell.
    pub(super) fn g15_restart_late(&self) -> bool {
        let late = self.g15.restart_late.load(Ordering::Relaxed) && self.g15_restart_state() != 0;
        // The word before what the caller then writes: 0, and that is not skipped.
        core::sync::atomic::fence(Ordering::Acquire);
        late
    }

    /// Whether the firmware is stopped for a recovery: the event page's
    /// stopped flag, set by the firmware and cleared by the host's resume,
    /// or, after a host stop, until the firmware's restart is done.
    pub(super) fn g15_fw_stopped(&self) -> bool {
        self.g15.restarting.load(Ordering::Acquire) || self.g15_fw_stop_flag()
    }

    // 27.2's resume (`g15_recovery`): the stopped flag at `stopped` of the
    // event page `e` to 2, then, once the firmware has set it to 3, to 0.
    // A firmware that does not reach 3 within `G15_RESUME_WAIT_MS` is left
    // at 2 and logged: false. So is one that crashes meanwhile, at once, but
    // for a recovery on RTKit's own worker, or with that worker waiting for
    // the drain's lock: the crash's message is behind it in the same queue.
    fn g15_resume_272(&self, e: *mut u8, stopped: usize) -> bool {
        let w = e.wrapping_add(stopped).cast::<u32>();
        // SAFETY: an in-bounds u32 store into the event page.
        unsafe { w.write_volatile(2) };
        core::sync::atomic::fence(Ordering::SeqCst);
        crate::mem::dc_civac(w.cast::<u8>().cast_const(), 4);
        let start = Instant::<Monotonic>::now();
        loop {
            crate::mem::dc_civac(w.cast::<u8>().cast_const(), 4);
            // SAFETY: an in-bounds u32 read of the event page.
            if unsafe { w.read_volatile() } == 3 {
                break;
            }
            if self.is_crashed() {
                return false;
            }
            if start.elapsed() >= Delta::from_millis(G15_RESUME_WAIT_MS) {
                dev_err!(
                    self.dev.as_ref(),
                    "G15:   the firmware did not stop for the post-recovery: the GPU is lost\n"
                );
                return false;
            }
            kernel::time::delay::fsleep(Delta::from_micros(10));
        }
        // SAFETY: as above.
        unsafe { w.write_volatile(0) };
        core::sync::atomic::fence(Ordering::SeqCst);
        crate::mem::dc_civac(w.cast::<u8>().cast_const(), 4);
        true
    }

    /// The GPU is lost until a reboot: every job fails from now on. The
    /// caller kicks the poller, which fails those in flight.
    pub(super) fn g15_lost(&self) {
        self.crashed.store(true, Ordering::Relaxed);
        self.event_manager.fail_all(workqueue::WorkError::NoDevice);
    }

    /// The event page's stopped flag alone.
    pub(super) fn g15_fw_stop_flag(&self) -> bool {
        let stopped = self
            .initdata
            .event_page
            .raw_ptr()
            .cast::<u8>()
            .wrapping_add(EVP::ver.stopped)
            .cast_const();
        crate::mem::dc_civac(stopped, 4);
        // SAFETY: an in-bounds u32 read of the event page.
        unsafe { stopped.cast::<u32>().read_volatile() != 0 }
    }

    /// Waits, holding no channel or ring lock, for the firmware to resume
    /// from a stop. A stopped firmware takes no ring entry, and the recovery
    /// needs the channel locks a waiting submission would hold; failing the
    /// submission instead would fail innocent processes' jobs at every stop.
    /// Fails after `G15_RESUME_WAIT_MS` or once the firmware has crashed.
    pub(super) fn g15_wait_resume(&self) -> Result {
        // The poller, which may be parked, ends a stop that left no record.
        self.g15_kick(true);
        let start = Instant::<Monotonic>::now();
        let mut resumes = self.g15.resumes.lock();
        loop {
            if self.crashed.load(Ordering::Relaxed) {
                return Err(ECANCELED);
            }
            // The resume clears the flag before it takes the lock to signal,
            // so a wakeup cannot fall between this check and the wait.
            if !self.g15_fw_stopped() {
                return Ok(());
            }
            let left = G15_RESUME_WAIT_MS - start.elapsed().as_millis();
            if left <= 0 {
                dev_err!(
                    self.dev.as_ref(),
                    "G15: the firmware did not resume in {G15_RESUME_WAIT_MS} ms; failing the submit\n"
                );
                return Err(ETIMEDOUT);
            }
            // Called from the scheduler's workers, which take no signals. The
            // poller's never comes here: it is what ends some stops.
            let _ = self.g15.resume_cv.wait_interruptible_timeout(
                &mut resumes,
                kernel::time::msecs_to_jiffies(left as u32),
            );
        }
    }
}
