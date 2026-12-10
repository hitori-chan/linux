// SPDX-License-Identifier: GPL-2.0-only

//! G15 TA (tiling) jobs: the job state, its register list and the stream
//! the firmware runs for a render pass's vertex half.
//!
//! Spec: register-lists.md, render-firmware.md, render-job.md, stream.md.

use super::*;

#[versions(AGX)]
impl GpuManager::ver {
    /// Builds a render pass's TA job on the TA channel `ch`, as the next job
    /// on it. `waits` are the stamp barriers it takes besides `link`'s: on
    /// the queue's last compute job, then on other queues' jobs (tested on
    /// their host words). `pm` is the parameter-manager record it carries: PMRebuild
    /// for the first TA job of a parameter buffer (with a head of 0 for the
    /// firmware's full rebuild), PMGrow for the first after the buffer grew.
    /// `uma` is the queue's UMA pool, `pw` the counters' words
    /// (`g15_perf_pass`): the range words, PPP_CTRL's batch bit and the kick
    /// IDs.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn g15_ta_job_new(
        &self,
        ch: &G15ClChannel,
        pb: &G15Pb,
        rt: &G15Rt,
        ctx: u32,
        id: u32,
        key: u32,
        scene_i: usize,
        link: G15RdLink,
        waits: (Option<G15After>, &[G15After]),
        pm: G15Pm,
        cmd: &G15RdCmd,
        uma: &Arc<G15Uma>,
        pw: JobWords,
    ) -> Result<G15RdJob> {
        let g = &cmd.geom;
        let stamp = ch.submitted.wrapping_add(1) << 8;
        let (job_state, times, mut recs) = {
            let mut guard = self.alloc.lock();
            (
                guard
                    .job
                    .array_empty_tagged::<u8>(TA_JS::ver.c.size, b"JSTA")?,
                guard.fw_nc.array_empty_tagged::<u8>(TIMES_SIZE, b"TIMS")?,
                // `link`'s barrier, `waits`', the PM record.
                G15Recs::new(&mut guard.job_fw, 3 + G15_XQ_MAX, b"STTA")?,
            )
        };
        // The records ahead in slot order: the stamp barrier on the queue's
        // previous 3D job if unfinished, `waits`', then the PM record.
        self.g15_stamp_barrier(&mut recs, &link, stamp, id)?;
        if let Some(a) = waits.0 {
            self.g15_barrier_put(&mut recs, a, a.host, stamp, id)?;
        }
        for a in waits.1 {
            self.g15_barrier_put(&mut recs, *a, true, stamp, id)?;
        }
        let own = match link.ntf {
            Some(_) => None,
            None => Some(KBox::new(self.g15_notifier_new(key, 1)?, GFP_KERNEL)?),
        };
        let ntf = link
            .ntf
            .or(own.as_ref().map(|n| va(&n.node)))
            .ok_or(EINVAL)?;
        let metrics_va = uma.metrics_slot();
        let uma_state = va(&uma.state);
        let js = va(&job_state);
        let strm = recs.stream_va();
        let state_va = va(&ch.state);
        let words_va = va(&ch.shared.words);
        let fw_word_va = ch.fw_word_va();
        let info = va(&pb.info);
        let scene = pb.scene(scene_i);
        let b218 = self.initdata.buf_0x218.gpu_va().get();
        let user_ts = cmd.ts_ta != (0, 0);
        let o = &TA_JS::ver;
        let c = &o.c;
        let st = &TA_STRM::ver;
        // The perf markers (`asahi.perfctr`): the records up to the WFI
        // move past the first marker, the rest past both.
        let m = if self.g15.perfctr { PERF_MARKER } else { 0 };

        // The scene's page-metrics address, as register 0x1C910 takes it.
        let a = va(&pb.metrics) + 4 * (scene_i % PB_SCENES) as u64;
        let r1c910 = (va40(a) & !1) | 1;
        let slot_elem = (h(&pb.slots) + (scene_i % PB_SLOTS * PB_SLOT_STRIDE) as u64) & !0xF;
        let heapmeta = (va40(rt.heapmeta()) & !0x3F) | 1 << 63;
        // PPP_CTRL: 2 | chip+0x650 bit 17, and 0x800 with range words other
        // than Metal's default, as the kext's (or on a kept pass that asks
        // it: `JobWords::batch`).
        let ppp = ppp_ctrl(0x202, pw.batch);
        let te_mtile1 = (3 * g.tpm_x) | ((2 * g.tpm_x) << 9) | g.tpm_x << 18;
        let te_mtile2 = (3 * g.tpm_y) | ((2 * g.tpm_y) << 9) | g.tpm_y << 18;
        // TA_RENDER_TARGET_MAX: (layers - 1) | 0x8000, and for two layers or
        // more also 0x4000 | 0x2000, as on G13. macOS takes 0x1000 for the
        // last when a descriptor byte is clear (not decoded).
        let rt_max = u64::from(if g.layers > 1 {
            0xE000 | (g.layers - 1)
        } else {
            0x8000
        });
        // halSetVdmSegmentCtrlReg: the complex-primitive threshold shift and
        // its cap, as reset, above the align shift (5 on G15C, 4 on G15S),
        // and the segment granularity shift (4).
        let thresh: u64 = if self.cfg.gpu_variant == hw::GpuVariant::S {
            4
        } else {
            5
        };
        let vdm_seg = thresh << 8 | thresh << 19 | 4 << 4;
        let mut entries: [(u32, u64); 68] = [
            (0x1748, 1), // inline, write-enable clear
            (0x10141, 0x200),
            (0x1C039, va40(rt.tilemap())),
            (0x1C9C8, va40(rt.tilemap())),
            (0x1C041, h(&rt.cl_tilemaps)),
            (0x1C9D0, h(&rt.cl_tilemaps)),
            (0x1C0A1, h(&rt.tpc)),
            (0x1C031, heapmeta),
            (0x1C9C0, heapmeta),
            (0x1C051, 0x003A_0012_006B_0003), // as Metal sets it
            (0x1C061, 1),
            (0x10149, g.utile_config),
            (0x10139, cmd.multisamplectl), // PPP_MULTISAMPLECTL
            (0x10111, h(&rt.preempt1)),
            (0x1C9B0, h(&rt.preempt1)),
            (0x10119, h(&rt.preempt2)),
            (0x1C9B8, h(&rt.preempt2)),
            (0x1C958, 1),
            (0x1C950, (h(&rt.preempt3) & !0x1F) | 1 << 50),
            (0x1C930, 0),
            (0x1C880, cmd.vdm.map_or(h(&rt.vdm), va40) & !3),
            (0x1C898, 0),
            (0x1C948, h(&rt.meta2)),
            (0x1C888, h(&rt.meta3)),
            (0x1C890, vdm_seg),
            (0x1C918, 4), // the segment-ID range, as reset
            (0x1C079, va40(rt.layermeta())),
            (0x1C9D8, va40(rt.layermeta())),
            (0x1C089, h(&rt.cl_layermeta)),
            (0x1C9E0, h(&rt.cl_layermeta)),
            (0x16C41, h(&rt.meta4) & !0x7F),
            (0x1CA40, h(&rt.meta4) & !0x7F),
            (0x1C9A8, 0x1C),
            (0x1C920, h(&rt.meta1) & !0x3F),
            (0x10151, 0),
            (0x1C199, 0),
            (0x1C1A1, 0),
            (0x1C1A9, 0),
            (0x1C1B1, 0),
            (0x1C1B9, 0),
            (0x1C8F8, 0x8860),
            (0x1C0B1, u64::from(g.rgn_size())),
            (0x1C850, u64::from(g.rgn_size())),
            (0x10131, cmd.multisamplectl),
            (0x10121, ppp), // PPP_CTRL: 2 | chip+0x650 bit 17 (| 0x800)
            (0x10129, u64::from((g.h - 1) << 16 | (g.w - 1))), // PPP_SCREEN
            (0x101B9, g.te_screen()), // TE_SCREEN
            (0x1C069, u64::from(te_mtile1)),
            (0x1C071, u64::from(te_mtile2)),
            (0x1C081, u64::from(g.tpm_x * g.tpm_y)), // TE_MTILE
            (0x1C0A9, u64::from(2 * g.n)),           // TE_TPC (tpc_stride)
            (0x10171, 0x100),
            (0x10169, rt_max), // TA_RENDER_TARGET_MAX
            (0x12099, 0x1C),
            (0x101E1, 0x1C),
            (0x1C9E8, rt_max & 0x47FF),
            (0x1A099, 0),
            (0x1A0A1, 0),
            (0x1A069, 0),
            (0x1A071, 0),
            (0x1A0C9, 0),
            (0x1A0D1, 0),
            (0x101C9, 0),
            (0xD471, 0),
            (0x1A0F1, 8),
            (0x10799, 0xFF_0000),
            (0xA5A1, 0x60_0040_0020),
            (0xD419, ((0x60 * 8) << 32) | (0x20 * 8)),
        ];
        if let Some(rq) = &cmd.rq_ta {
            rq.apply(G15RqStage::Ta, &mut entries);
        }
        let n_entries = variant_list(&mut entries, self.cfg.gpu_variant);
        // The mesh payload buffer, in a pass with a payload as macOS's
        // (between 0x10798 and 0xA5A0): the buffer's VA with bits 9:0 clear,
        // the slice in KiB in bits 63:48.
        let meshpay: Option<(u32, u64)> =
            rt.meshpay.as_ref().filter(|_| cmd.mesh_payload).map(|b| {
                (
                    0x1CA48,
                    h(b) & !0x3FF | (super::rt::MESHPAY_SLICE_KIB as u64) << 48,
                )
            });
        // The kick IDs while a session runs, as the kext's list writes them
        // after the UMA pair (register-lists.md entries 69–71, the barrier
        // triple): the job's ID (+0x884) and the encoder ID, which an RDE's
        // TA kick records carry.
        let kick: Option<[(u32, u64); 3]> = pw.enc.map(|e| {
            let v = kick_id(id, e);
            [(0x1CA10, v), (0x14A1, v), (0xA349, v)]
        });
        let tail: [(u32, u64); 4] = [
            (0x1C830, u64::from(pb.id)),
            (0x1CA30, slot_elem),
            (0x16C39, slot_elem), // the PM's: 40-bit
            (0x1C910, r1c910),
        ];
        // The job's own fresh buffers: the 0x940-byte job state (its
        // 0x700-byte list body holds the 77 entries' 0x39C bytes at most), the
        // 0x400-byte stream (0x300 bytes used, 0x328 with the perf markers)
        // and the 0x40-byte record.
        let j = W::of(&job_state).sized(c.size)?;
        j.u32(0x00, 0); // tag = TA
        j.u64(0x04, 1); // the queue's job counter
        j.u32(0x0C, ctx);
        j.u64(c.ntf, ntf);
        j.u32(o.pbid, pb.id);
        j.u32(o.zero, 0);
        j.u64(o.info, info);
        j.u64(o.scene, scene);
        j.u64(o.trailer, pb.trailer());
        // With a ray query, `0x17E0` = 1 first, as the kext's TA list
        // has it when its stage has an SCS (`desc+0x13E8` != 0).
        let n = match cmd.rq_ta {
            Some(_) => j.reglist(0x40, &[(0x17E1, 1)]),
            None => 0,
        };
        let n = n + j.reglist(0x40 + n as usize * 12, &entries[..n_entries]);
        let n = n + j.reglist(0x40 + n as usize * 12, meshpay.as_slice());
        let n = n + j.reglist(
            0x40 + n as usize * 12,
            kick.as_ref().map_or(&[][..], |k| &k[..]),
        );
        let n = n + j.reglist(0x40 + n as usize * 12, &tail);
        j.u64(0x740, js + 0x40);
        j.u32(0x748, (n * 12) << 16 | n);
        j.u64(0x760, va(&rt.tpc));
        j.u64(0x768, g.tpc_size() as u64);
        j.u64(0x770, strm);
        j.u32(0x778, perf_slot(st.term + 4, m)); // slot size
        j.u32(0x77C, link.other_index); // the partner 3D's stamp index
        j.u32(0x780, link.other_stamp); // and stamp
        j.u64(0x7A8, h(&rt.preempt1));
        // Out of pages, the TA waits for the host to grow the buffer
        // (event 7, `g15_pb_grow_pending`) where it would otherwise
        // render in parts, as macOS's do in passes that must not
        // (`desc+0xE0C`). At the cap it renders in parts. A pass with
        // mesh payloads renders in parts as macOS's mesh passes do
        // (Metal asks for the wait in memoryless passes only): mesh
        // groups launched after the host's grow read all-zero payloads.
        if (pb.published.load(Ordering::Relaxed) as usize) < self.g15.pb_cap && !cmd.mesh_payload {
            j.u32(o.grow_wait, 1);
        }
        j.u64(c.host_word, words_va); // host stamp word
        j.u64(c.fw_word, fw_word_va); // FW stamp word
        j.u32(c.stamp, stamp);
        j.u32(c.stamp_index, ch.stamp_index);
        j.u32(c.chan_index, 0); // channel index
        j.u32(c.io_fences, 0);
        j.id(c.job_id, id);
        j.u32(o.counter, 0); // the queue's TA counter
        j.u64(c.gpu_start, va(&times)); // the GPU start
        j.u64(c.gpu_start + 8, va(&times) + 8); // and end
        j.u64(c.user_ts, cmd.ts_ta.0); // the user timestamps
        j.u64(c.user_ts + 8, cmd.ts_ta.1);
        if m != 0 {
            // The first and last batch the counters count: Metal's 0 and
            // ~0 but in a session with a range (`g15_perf_pass`).
            j.u32(c.perf_range, pw.range.0);
            j.u32(c.perf_range + 4, pw.range.1);
        }

        // The UMA pool, which the kick registers unconditionally (a NULL
        // descriptor crashes the firmware): its state, the
        // clean+invalidate flag and the metrics slot.
        j.u64(c.uma, uma_state);
        j.u8(c.uma_flag, 1);
        j.u64(c.metrics, metrics_va);

        if m != 0 {
            perf_markers(recs.stream(), st.ts2 + m, 0, id, js);
        }
        let s = recs.stream().at(m);
        let s2 = recs.stream().at(2 * m);
        // Type 5: the TA context record, payload at +4 (0x1CC bytes).
        s.u32(0x00, 5);
        let p = |o: usize| 4 + o;
        s.u64(p(0x10), js + 0x40);
        s.u64(p(0x18), info);
        s.u64(p(0x20), scene);
        s.u64(p(0x28), b218 + 4);
        s.u64(p(0x30), state_va);
        s.u64(p(0x38), js + o.flags as u64);
        s.u32(p(0x40), ctx);
        s.u32(p(0x44), g15_soft_faults()); // isHWSoftFaultEnabled
        s.u32(p(0x48), key);
        s.u32(p(0x4C), pb.id);
        s.u32(p(0x50), 0);
        s.u32(p(0x54), 0);
        s.u32(p(0x58), 0);
        // `desc+0x1420`: the vertex stage has an SCS (macOS: P != 0). The
        // firmware's TA kick then sets the slot's bit in its ray mask
        // (`armfw_g15c_272` `0xfffffc000001a6f0`, BSS `0xC4498`), and
        // `AGFA_KickFlush` appends `0x17D9` = 1 (`0xfffffc0000024d54`).
        s.u32(p(0x5C), u32::from(cmd.rq_ta.is_some()));
        s.u64(p(0x60), js + 0x784);
        s.u64(p(0x68), js + o.barrier as u64);
        s.id(p(st.ctx_job_id), id);
        s.u32(p(st.ctx_count), 0); // no items
        s.u64(p(st.ctx_uma), uma_state); // the command-data descriptor
        s.u64(p(st.ctx_metrics), metrics_va);
        s.u64(p(st.ctx_counter), 1); // js+0x04
        if let Some(a) = st.ctx_stamp_index {
            s.u32(p(a), ch.stamp_index);
        }
        // `desc+0x1019`: the TA on one cluster at a time. The kick then
        // writes `0x1C8E0` = `0xFF << 8k` (k rotating per parameter
        // buffer) and `0x1C8E8` = 0 for both all-ones
        // (`armfw_g15c_272` `sub_FFFFFC0000018020` 0xfffffc000001a5d8);
        // macOS sets it for a render of fewer than 63 primitives
        // (`processRenderSetup` 0xfffffe0008b6d44c, from Metal's
        // `raw+0x247`).
        s.u32(p(0x1C0), u32::from(cmd.ta_one_cluster));
        {
            // [tr] the first small renders, the job's proof that it ran
            static SMALL: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
            if (cmd.ta_one_cluster || cmd.isp_ctl & 1 != 0)
                && SMALL.fetch_add(1, core::sync::atomic::Ordering::Relaxed) < 4
            {
                dev_info!(
                    self.dev.as_ref(),
                    "[tr] G15 small render: TA +0x1C0 {} isp_ctl {:#x}\n",
                    u32::from(cmd.ta_one_cluster),
                    cmd.isp_ctl
                );
            }
        }
        // Type 3: the TA timestamps, around the WFI (`TS_REC`).
        for (off, first) in [(st.ts1, true), (st.ts2, false)] {
            // The first points at the start twice, the second at the end.
            let end = if first { c.gpu_start } else { c.gpu_start + 8 };
            let s = if first { s } else { s2 };
            s.u32(off, if first { 0x8000_0003 } else { 3 });
            s.u64(off + 0x04, js + c.ts_slot as u64);
            s.u64(off + 0x0C, js + c.gpu_start as u64);
            s.u64(off + 0x14, js + end as u64);
            s.u64(off + 0x1C, state_va);
            s.u64(off + 0x24, if user_ts { js + c.user_ts as u64 } else { 0 });
            s.u64(off + 0x2C, js + c.end_slot as u64);
            if let Some(b) = TS_REC::ver.block {
                s.u64(off + b, js + c.ts_block as u64); // the tick block
            }
            s.id(off + TS_REC::ver.job_id, id);
        }
        s.u32(st.wfi, 1); // WFI

        // Type 6: the TA finish record (0x8C bytes; 27.2: 0x94).
        let s = s2;
        let f = st.fin;
        s.u32(f, 6);
        s.u64(f + 0x04, scene);
        s.u64(f + 0x0C, info);
        s.u64(f + 0x14, b218 + 4);
        s.u64(f + 0x1C, state_va);
        s.u64(f + 0x24, js + o.flags as u64);
        s.u32(f + 0x2C, ctx);
        s.u64(f + 0x34, js + 0x784);
        s.id(f + st.fin_job_id, id);
        s.u64(f + st.fin_fw_word, fw_word_va);
        s.u32(f + st.fin_stamp, stamp);
        s.u64(f + st.fin_payload, strm + m as u64 + 4 + st.ctx_uma as u64);
        // A stopped job rewinds to the stream's start: its context
        // record, or the first perf marker before it, as macOS's.
        s.u32(f + st.fin_rewind, 0u32.wrapping_sub((f + 2 * m) as u32));
        s.u64(f + st.fin_word, js + o.fin_word as u64);
        s.u32(st.term, 0x4000_0002); // terminator

        match pm {
            G15Pm::None => {}
            G15Pm::Grow => {
                // Type 5: the PMGrow record (0x18 bytes).
                let r = recs.push()?;
                r.u32(0x00, 5);
                r.u32(0x04, ctx);
                r.u32(0x08, pb.id);
                r.u64(0x0C, info);
                r.u32(0x14, stamp);
            }
            G15Pm::Rebuild | G15Pm::Full => {
                // Type 6: the PMRebuild record (0x20 bytes).
                let r = recs.push()?;
                r.u32(0x00, 6);
                r.u32(0x04, ctx);
                r.u32(0x08, pb.id);
                // The PM's start and head: a head of 0 sends the firmware
                // into its full rebuild (`G15Pm::Full`), which rebuilds the
                // page list from block `start` to the published count.
                r.u32(0x0C, 0);
                r.u32(
                    0x10,
                    if pm == G15Pm::Full {
                        0
                    } else {
                        pb.published.load(Ordering::Relaxed)
                    },
                );
                r.u64(0x14, info);
                r.u32(0x1C, stamp);
            }
        }
        Ok(G15RdJob {
            job_state,
            times,
            recs,
            _notifier: own,
            stamp,
            uma: G15UmaRef::new(uma.clone()),
        })
    }
}
