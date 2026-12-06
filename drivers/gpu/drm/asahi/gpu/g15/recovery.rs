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

#[versions(AGX)]
impl GpuManager::ver {
    /// Handles a recovery stop: waits for the stop past stop count `count`,
    /// logs what the firmware caught, marks the caught jobs failed, resets
    /// the unfinished TA jobs and resumes the firmware. Does nothing if the
    /// firmware is not stopped.
    pub(super) fn g15_recovery(&self, count: u64, guilty: u32) {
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
        let mut caught: KVec<(u32, u32, u32)> = KVec::new();
        // The TA jobs the table lists: every registered one (flags & 9 = 9),
        // anywhere in its 128 entries (27.2: 448), as macOS's
        // processFirmwareTACommandsRecovery walks them.
        let mut tas: KVec<(u32, u32)> = KVec::new();
        // The job table's non-empty entries (slot, flags and stamp), the
        // first few.
        let (mut n, mut first) = (0, [(0u32, 0u32, 0u32); 6]);
        // SAFETY: in-bounds u32 and u64 reads of the event page (0xC3D0
        // bytes, 27.2: 0xEDE0).
        unsafe {
            let r32 = |off: usize| (e.add(off) as *const u32).read_volatile();
            dev_err!(
                dev,
                "G15: GPU stopped for recovery {}: {} caught job(s), guilty stamp {:#x}, pid {}, kill {}, fault bank {:#x}, busy {:#x}, stopped {}, host-requested {}\n",
                count,
                r32(rr + 4),
                guilty,
                r32(rr + 0xC),
                r32(rr + 0x10),
                (e.add(rr + 0x14) as *const u64).read_unaligned(),
                (e.add(rr + 0xC0) as *const u64).read_unaligned(),
                r32(ev.stopped),
                r32(ev.host_req)
            );
            // The caught jobs lead the table (flags bit 0).
            let mut leading = true;
            for i in 0..ev.jobs_n {
                let (w, v) = (r32(ev.jobs + i * 8), r32(ev.jobs + 4 + i * 8));
                leading &= w & 1 != 0;
                if leading {
                    dev_err!(
                        dev,
                        "G15:   caught: stamp index {}, stamp {:#x}, flags {:#x}\n",
                        (w >> 4) & 0x7F,
                        v,
                        w & 0xE
                    );
                    let _ = caught.push(((w >> 4) & 0x7F, v, w), GFP_ATOMIC);
                }
                if w & 9 == 9 {
                    let _ = tas.push(((w >> 4) & 0x7F, v), GFP_ATOMIC);
                }
                if w != 0 {
                    if n < first.len() {
                        first[n] = (i as u32, w, v);
                    }
                    n += 1;
                }
            }
        }
        dev_err!(
            dev,
            "G15:   job table: {n} non-empty entries, first (slot, flags, stamp) {:x?}\n",
            &first[..n.min(6)]
        );
        // [tr]
        let tr_slots = self.g15_tr_fw_state(e, rr);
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
        type Oldest = (
            u32,
            u32,
            i64,
            Arc<Mutex<G15ClChannel>>,
            Option<(Arc<Mutex<G15ClChannel>>, u32)>,
        );
        let mut head: Option<Oldest> = None;
        for p in self.g15.pending.lock().iter_mut() {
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
            let hit = caught
                .iter()
                .find(|c| (c.0 == idx && c.1 == p.stamp) || ta == Some((c.0, c.1)))
                .map(|c| c.2);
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
                let (h, f) = p.chan.lock().words();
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
            if let Some(w) = hit {
                p.error = Some(if w & 2 != 0 { EIO } else { ECANCELED });
            }
            // An unfinished listed TA job's scene is aborted: the walk marks
            // a TA job in an active slot done without running it, and its 3D
            // job would draw a tilemap that was never written. A TA job that
            // kicks again clears the mark. Its tail-pointer cache is zeroed
            // with the rest of its queue's TA-only buffers before the resume.
            if let (Some((tc, st)), G15Work::Rd(pass)) = (p.ta.as_ref(), &p.work) {
                let tc = tc.lock();
                if tas.iter().any(|&(i, v)| i == tc.stamp_index && v == *st)
                    && !self.g15_cl_done(&tc, *st)
                {
                    pass.abort_scene();
                    cleared += 1;
                }
            }
        }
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
        // [tr]
        self.g15_tr_kinds(&tr_slots);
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
        // The MMU fault at the stop, read as macOS's restartWorkQueue does:
        // the firmware selected the bank of the latched fault and left it in
        // effect. A hang has none.
        if let Some(fi) = self.get_fault_info() {
            dev_err!(dev, "G15:   fault: {fi:x?}\n");
            // A kernel VA comes masked to 43 bits.
            let kva = if fi.address & 1 << 42 != 0 {
                fi.address | !G15_GPU_VA_MASK
            } else {
                fi.address
            };
            if let Some(a) = self.alloc.try_lock() {
                for (name, h) in [("rt", &a.rt), ("gpu", &a.gpu), ("shared", &a.shared)] {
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
        for p in self.g15.pending.lock().iter() {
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
        // SAFETY: an in-bounds u32 read of the event page.
        let host = unsafe { (e.add(ev.host_req) as *const u32).read_volatile() } != 0;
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
        self.g15_resume_272(e, ev.stopped);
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
        // Wake the submissions that met the stop, after the flag is clear and
        // under the lock they check it with.
        *self.g15.resumes.lock() += 1;
        self.g15.resume_cv.notify_all();
        self.g15_irq_unmask();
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
    /// `+0x45C4` asks the resume for the rebuild. Not done: the VM slots stay
    /// bound (the kext unbinds them), and HwDataA and the power block keep
    /// their values (the kext writes its boot values again).
    fn g15_host_reinit(&self) -> KVec<G15ClPending> {
        // Under the rings lock: a submission publishes either before the new
        // generation, which its `g15_track` then finds (unless the job is
        // already in the list taken below), or after it, where
        // `g15_ring_room` sees the restart.
        {
            let _rings = self.g15.rings.lock();
            self.g15.restarting.store(true, Ordering::Release);
            self.g15.reset_gen.fetch_add(1, Ordering::Relaxed);
        }
        let mut orphans = core::mem::take(&mut *self.g15.pending.lock());
        for p in orphans.iter_mut() {
            if !p.signaled {
                p.signaled = true;
                (p.done)(Some(ECANCELED));
            }
            self.g15_chan_fresh(&mut p.chan.lock());
            if let Some((tc, _)) = p.ta.as_ref() {
                self.g15_chan_fresh(&mut tc.lock());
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
            let desc = ini.pb_desc_table.raw_ptr().wrapping_add(16 * id);
            // SAFETY: entry `id` of the 64-entry table, the state's own.
            unsafe { st.reset_counts(desc) };
            pbs += 1;
        }
        self.g15_uma_each(|uma| uma.reset());
        // The recovery block (channel table +0x24C) but its state word
        // (+0x00), which the restart clears when done (`g15_check_restart`):
        // the firmware never clears the host-requested word (+0x04), and with
        // it set every later stuck-job event stops the firmware again as a
        // host stop, with no record. Then the per-slot records (channel table
        // +0x234, +0x23C, +0x244) as at boot: the firmware's post-recovery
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
        // The resume rebuilds the job state (+0x45C4), and the two words the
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
        const G15_RESTART_MS: i64 = 2000;
        if !self.g15.restarting.load(Ordering::Acquire) {
            return;
        }
        let Some(since) = *self.g15.restart_since.lock() else {
            // Not resumed yet.
            return;
        };
        let rb = self.initdata.buf_0x238.raw_ptr().cast::<u32>();
        crate::mem::dc_civac(rb.cast::<u8>().cast_const(), 4);
        // SAFETY: an in-bounds u32 read of the recovery block.
        let state = unsafe { rb.read_volatile() };
        let ms = since.elapsed().as_millis();
        if state != 0 && ms < G15_RESTART_MS {
            return;
        }
        if state == 0 {
            dev_info!(
                self.dev.as_ref(),
                "G15:   the firmware's restart done after {ms} ms\n"
            );
        } else {
            dev_err!(
                self.dev.as_ref(),
                "G15:   the firmware's restart not done after {ms} ms (state {state}); going on\n"
            );
        }
        *self.g15.restart_since.lock() = None;
        // The restart ends under the orphans' lock: a job `g15_track` fails
        // before goes with them, one after at once (`g15_orphan`).
        let _orphans = {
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
    // at 2 and logged.
    fn g15_resume_272(&self, e: *mut u8, stopped: usize) {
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
            if start.elapsed() >= Delta::from_millis(G15_RESUME_WAIT_MS) {
                dev_err!(
                    self.dev.as_ref(),
                    "G15:   the firmware did not stop for the post-recovery\n"
                );
                return;
            }
            kernel::time::delay::fsleep(Delta::from_micros(10));
        }
        // SAFETY: as above.
        unsafe { w.write_volatile(0) };
        core::sync::atomic::fence(Ordering::SeqCst);
        crate::mem::dc_civac(w.cast::<u8>().cast_const(), 4);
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
            // Called from the scheduler's and the poller's workers, which
            // take no signals.
            let _ = self.g15.resume_cv.wait_interruptible_timeout(
                &mut resumes,
                kernel::time::msecs_to_jiffies(left as u32),
            );
        }
    }
}

/// [tr] A stamp index's oldest compute job: (index, n, stamp, kinds, CDM
/// stream, (save area, its own, the channel's stage), age in ms).
type TrHead = (u32, u32, u32, u16, u64, (u64, bool, usize), i64);

/// [tr] The firmware's BSS page that holds its halt state (27.2).
const G15_TR_FW_BSS: u64 = 0xFFFF_FC00_000C_4000;

#[versions(AGX)]
impl GpuManager::ver {
    /// [tr] The firmware's state at its stop. First its own snapshot in the
    /// restart record (`sub_FFFFFC000000772C`, 27.2, at the firmware's own
    /// stops): +0x1C bit 0 its halt sequence running and bits 3:1 the
    /// engine (`qword_C40A8`); +0x20 the engines' records, bits 0, 1, 2 TA's
    /// +0x00, +0x04 and +0x28 != 0, bits 8, 9, 10 3D's, bits 16, 17, 18 CL's;
    /// +0x28 on firmware words. Then its BSS page, which it cleaned from its
    /// caches at the stop: `qword_C40A8` (bit 0 the halt sequence of the
    /// stage machine's case 3, bits 32+ its engine), `qword_C40C0`,
    /// `dword_C4308` (the recovery's escape from the spins) and the engine
    /// records at `C4310 + 0x168 k` (k 0 3D, 1 TA, 2 CL): +0x00 and +0x04
    /// flags, +0x08 halted (1 after the halt's ack), +0x0C the halt's kind,
    /// +0x10 its holders (0x10 the stage machine's), +0x18 and +0x28 slot
    /// masks, +0x20 the ray mask. Returns `qword_C4748[64]`, each hardware
    /// slot's stamp entry (zero when free or unread).
    pub(super) fn g15_tr_fw_state(&self, e: *mut u8, rr: usize) -> [u64; 64] {
        let dev = self.dev.as_ref();
        let mut slots = [0u64; 64];
        // SAFETY: in-bounds u32 reads of the event page, which the dump
        // cleaned (`EVP::dump_len`).
        unsafe {
            let r32 = |off: usize| (e.add(off) as *const u32).read_volatile();
            let w: [u32; 38] = core::array::from_fn(|i| r32(rr + 0x28 + 4 * i));
            let (h, g) = (r32(rr + 0x1C), r32(rr + 0x20));
            dev_err!(
                dev,
                "G15:   [tr] fw snapshot: halt {:#x} (running {}, engine {}), records {:#x} (3D {:#x} TA {:#x} CL {:#x}); +0x28 {:x?}\n",
                h,
                h & 1,
                (h >> 1) & 7,
                g,
                (g >> 8) & 7,
                g & 7,
                (g >> 16) & 7,
                w
            );
        }
        let Some(pa) = self.uat.fw_translate(G15_TR_FW_BSS) else {
            dev_err!(dev, "G15:   [tr] fw BSS {G15_TR_FW_BSS:#x}: not mapped\n");
            return slots;
        };
        // SAFETY: memremap() of the firmware's BSS page, RAM in its data
        // segment as the crash log's (`shmem_map`), write-back as the
        // firmware's own view; read, then memunmap().
        let p = unsafe {
            kernel::bindings::memremap(pa, mmu::UAT_PGSZ, kernel::bindings::MEMREMAP_WB as usize)
        }
        .cast::<u8>();
        if p.is_null() {
            dev_err!(dev, "G15:   [tr] fw BSS at {pa:#x}: no mapping\n");
            return slots;
        }
        crate::mem::dc_civac(p.cast_const(), mmu::UAT_PGSZ);
        // SAFETY: aligned in-bounds reads of the mapped page.
        unsafe {
            let r32 = |o: usize| (p.add(o) as *const u32).read_volatile();
            let r64 = |o: usize| (p.add(o) as *const u64).read_volatile();
            dev_err!(
                dev,
                "G15:   [tr] fw BSS at {pa:#x}: C40A8 {:#x}, C40C0 {:#x}, C4308 {:#x}\n",
                r64(0xA8),
                r64(0xC0),
                r32(0x308)
            );
            for (k, name) in ["3D", "TA", "CL"].iter().enumerate() {
                let b = 0x310 + 0x168 * k;
                dev_err!(
                    dev,
                    "G15:   [tr] fw engine {k} {name}: flags {:#x} {:#x}, halted {:#x}, kind {:#x}, holders {:#x}, slots {:#x}, ray mask {:#x}, slots {:#x}, +0x30 {:#x} {:#x} {:#x} {:#x}\n",
                    r32(b),
                    r32(b + 4),
                    r32(b + 8),
                    r32(b + 0xC),
                    r32(b + 0x10) & 0xFFFF,
                    r64(b + 0x18),
                    r64(b + 0x20),
                    r64(b + 0x28),
                    r32(b + 0x30),
                    r32(b + 0x34),
                    r32(b + 0x38),
                    r32(b + 0x3C)
                );
            }
            for (i, s) in slots.iter_mut().enumerate() {
                *s = r64(0x748 + 8 * i);
            }
            kernel::bindings::memunmap(p.cast());
        }
        slots
    }

    /// [tr] What the unfinished jobs carry, by stamp index: the compute
    /// jobs' count, their kinds together (`G15ClJob::tr_kinds`) and their
    /// ray queries, the render passes' count, and the first three compute
    /// jobs of each index in full, then each index's oldest compute job.
    /// Then the hardware slots: the CL slot control record (`buf_0x228`,
    /// channel table +0x264, 0x20 a slot: +0x00 the store's reason, +0x04
    /// the kill scan's ticks, +0x08 killed, +0x0C the sub-state, +0x18 the
    /// ticks since the kill), the slot's stuck record (+0x808, 0x18 a
    /// slot), its stamp entry (`slots`, `qword_C4748`) and the pending job
    /// whose entry it is.
    pub(super) fn g15_tr_kinds(&self, slots: &[u64; 64]) {
        let dev = self.dev.as_ref();
        // (index, compute jobs, kinds, ray queries, render passes)
        let mut sums: KVec<(u32, u32, u16, u32, u32)> = KVec::new();
        // Each index's oldest compute job: (index, n, stamp, kinds, cdm, age).
        let mut heads: KVec<TrHead> = KVec::new();
        // Each slot's job: (n, stamp, index, kinds or u32::MAX for a pass).
        let mut on: [Option<(u32, u32, u32, u32)>; 64] = [None; 64];
        for p in self.g15.pending.lock().iter() {
            if p.signaled {
                continue;
            }
            let (idx, stamp_va, stage) = {
                let c = p.chan.lock();
                (c.stamp_index, c.stamp_table.gpu_va().get(), c.prio.row())
            };
            let entry = stamp_va + 0x48 * u64::from((p.stamp >> 8) & 0x7F);
            let kinds = match &p.work {
                G15Work::Rd(_) => u32::MAX,
                G15Work::Cl(j) => u32::from(j.tr_kinds),
            };
            for (s, o) in slots.iter().zip(on.iter_mut()) {
                if *s == entry {
                    *o = Some((p.n, p.stamp, idx, kinds));
                }
            }
            if let G15Work::Cl(j) = &p.work {
                let age = p.since.elapsed().as_millis();
                let save = (j.tr_save.0, j.tr_save.1, stage);
                let head = (idx, p.n, p.stamp, j.tr_kinds, j.tr_cdm, save, age);
                match heads.iter().position(|h| h.0 == idx) {
                    Some(i) if heads[i].1 <= p.n => {}
                    Some(i) => heads[i] = head,
                    None => {
                        let _ = heads.push(head, GFP_ATOMIC);
                    }
                }
            }
            let i = match sums.iter().position(|s| s.0 == idx) {
                Some(i) => i,
                None => {
                    if sums.push((idx, 0, 0, 0, 0), GFP_ATOMIC).is_err() {
                        continue;
                    }
                    sums.len() - 1
                }
            };
            let s = &mut sums[i];
            match &p.work {
                G15Work::Rd(_) => s.4 += 1,
                G15Work::Cl(j) => {
                    s.1 += 1;
                    s.2 |= j.tr_kinds;
                    s.3 += u32::from(j.tr_kinds & 1);
                    if s.1 <= 3 {
                        dev_err!(
                            dev,
                            "G15:   [tr] CL n {} stamp {:#x} on index {idx}: kinds {:#x}, cdm {:#x}, waits (index, stamp, host) {:x?}, age {} ms, fw seen {}\n",
                            p.n,
                            p.stamp,
                            j.tr_kinds,
                            j.tr_cdm,
                            j.tr_waits,
                            p.since.elapsed().as_millis(),
                            p.fw_at.is_some()
                        );
                    }
                }
            }
        }
        for (idx, n, kinds, rq, rd) in sums.iter() {
            dev_err!(
                dev,
                "G15:   [tr] stamp index {idx}: {n} compute job(s), kinds {kinds:#x}, {rq} ray queries; {rd} render pass(es)\n"
            );
        }
        for (idx, n, stamp, kinds, cdm, (save, own, stage), age) in heads.iter() {
            let whose = if *own { "its own" } else { "the channel's" };
            dev_err!(
                dev,
                "G15:   [tr] stamp index {idx}: oldest CL n {n} stamp {stamp:#x}, kinds {kinds:#x}, cdm {cdm:#x}, save area {save:#x} ({whose}), stage {stage}, age {age} ms\n"
            );
        }
        let b = self.initdata.buf_0x228.raw_ptr();
        crate::mem::dc_civac(b.cast_const(), 0xE10);
        // SAFETY: in-bounds u32 reads of the 0xE10-byte record buffer.
        let r32 = |o: usize| unsafe { (b.add(o) as *const u32).read_volatile() };
        dev_err!(dev, "G15:   [tr] CL records +0xE08 {:#x}\n", r32(0xE08));
        for (s, entry) in slots.iter().enumerate() {
            let c: [u32; 8] = core::array::from_fn(|i| r32(0x20 * s + 4 * i));
            let st: [u32; 6] = core::array::from_fn(|i| r32(0x808 + 0x18 * s + 4 * i));
            if *entry == 0 && c.iter().all(|w| *w == 0) && st.iter().all(|w| *w == 0) {
                continue;
            }
            dev_err!(
                dev,
                "G15:   [tr] slot {s}: CL record (reason, kill ticks, killed, state, +0x10, +0x14, since kill, +0x1C) {:x?}, stuck {:x?}, entry {entry:#x}, job (n, stamp, index, kinds) {:x?}\n",
                c,
                st,
                on[s]
            );
        }
    }
}
