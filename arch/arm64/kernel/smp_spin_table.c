// SPDX-License-Identifier: GPL-2.0-only
/*
 * Spin Table SMP initialisation
 *
 * Copyright (C) 2013 ARM Ltd.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/iopoll.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pci.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/sort.h>
#include <linux/string_choices.h>
#include <linux/suspend.h>
#include <linux/types.h>
#include <linux/vmalloc.h>
#include <linux/mm.h>
#include <linux/kmsg_dump.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/nmi.h>
#include <linux/sched/idle.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <clocksource/arm_arch_timer.h>

#include <asm/cacheflush.h>
#include <asm/cpu_ops.h>
#include <asm/cputype.h>
#include <asm/io.h>
#include <asm/kexec.h>
#include <asm/mmu_context.h>
#include <asm/pointer_auth.h>
#include <asm/sections.h>
#include <asm/smp_plat.h>
#include <asm/suspend.h>
#include <asm/sysreg.h>
#include <asm/virt.h>

extern void secondary_holding_pen(void);
volatile unsigned long __section(".mmuoff.data.read")
secondary_holding_pen_release = INVALID_HWID;

static phys_addr_t cpu_release_addr[NR_CPUS];

/*
 * Write secondary_holding_pen_release in a way that is guaranteed to be
 * visible to all observers, irrespective of whether they're taking part
 * in coherency or not.  This is necessary for the hotplug code to work
 * reliably.
 */
static void write_pen_release(u64 val)
{
	void *start = (void *)&secondary_holding_pen_release;
	unsigned long size = sizeof(secondary_holding_pen_release);

	secondary_holding_pen_release = val;
	dcache_clean_inval_poc((unsigned long)start, (unsigned long)start + size);
}


#if defined(CONFIG_HOTPLUG_CPU) && defined(CONFIG_KEXEC_CORE)
/*
 * CPU hotplug on Apple Silicon, where the spin table cannot take a core down and nothing restarts
 * one: the PMGR's start pulse only releases a core from its first reset, and does nothing to one
 * that has run (t6034, m1n1's proxy, 2026-11-12). So an offline core is parked here: it sleeps in
 * a power-down WFI no IRQ ends, as XNU's arm64_prepare_for_sleep() leaves a core it takes offline,
 * but with FIQ left to wake it. A fast IPI ends the WFI and the core goes on after it with its
 * general registers lost and its system registers kept (measured), so what m1n1 set up at boot
 * holds. Brought back, it restarts the kernel's secondary entry from the holding pen with the MMU
 * off, as a core m1n1 releases.
 *
 * The core's bit in the PMGR's stopped-cores mask, which macOS sets for a core it takes offline
 * (ApplePMGR::configMiscCores()), stays clear: with it set and SIQ_CFG off, the first IPI to a
 * parked core reset the machine.
 */

#define SYS_IMP_APL_SIQ_CFG_EL1		sys_reg(3, 4, 15, 10, 4)
#define SIQ_CFG_OFF			3	/* no IRQ is routed to the core */
#define SYS_IMP_APL_CYC_OVRD		sys_reg(3, 5, 15, 5, 0)
#define CYC_OVRD_WFI_MODE		GENMASK_ULL(25, 24)
#define CYC_OVRD_WFI_MODE_DOWN		3
#define CYC_OVRD_IRQ_MODE		GENMASK_ULL(23, 22)
#define CYC_OVRD_IRQ_MODE_OFF		2
#define SYS_IMP_APL_IPI_RR_GLOBAL_EL1	sys_reg(3, 5, 15, 0, 1)
#define IPI_RR_CPU			GENMASK(7, 0)
#define IPI_RR_CLUSTER			GENMASK(23, 16)
#define SYS_IMP_APL_IPI_SR_EL1		sys_reg(3, 5, 15, 1, 1)
/* build 59: the core's and the uncore's PMC (apple_m1_pmu.h, irq-apple-aic.c) */
#define S2RAM_PMCR0_EL1			sys_reg(3, 1, 15, 0, 0)
#define S2RAM_UPMCR0_EL1			sys_reg(3, 7, 15, 0, 4)
#define S2RAM_UPMSR_EL1			sys_reg(3, 7, 15, 6, 4)
#define IPI_SR_PENDING			BIT(0)

/* Written by XNU's arm64_prepare_for_sleep() before a core's last WFI of a system sleep; unnamed */
#define SYS_IMP_APL_S3_5_C15_C6_2	sys_reg(3, 5, 15, 6, 2)
#define C6_2_SLEEP			(BIT_ULL(0) | BIT_ULL(63))
#define CYC_OVRD_SLEEP			(FIELD_PREP(CYC_OVRD_WFI_MODE, CYC_OVRD_WFI_MODE_DOWN) | BIT_ULL(0))

static bool apple_parks;
static cpumask_t apple_cpus_parked, apple_cpus_revive;
static int smp_spin_table_cpu_prepare(unsigned int cpu);

/*
 * Suspend to RAM, experimental (docs/hardware/SLEEP.md#toward-a-suspend-to-ram). Off unless
 * "apple_s2ram=FLAGS" is given and m1n1 gave the boot CPU a release address, where its reset
 * path jumps to the address left. One flag a step, so that a sitting tries them in turn:
 *   1  mem_sleep offers "deep": the boot CPU sets macOS's two registers and waits in WFI
 *   2  the secondaries park the same way for it
 *   4  and set their bits in the PMGR's stopped mask, as macOS's cores do before a sleep
 *   8  after a resume through m1n1 they come back by the PMGR's start pulse, not the IPI
 *  16  with 2, in XNU's order (ml_arm_sleep): the secondaries park as for a CPU offline, and the
 *      boot CPU's last step sends them into their sleep WFI just before its own
 *  32  the boot CPU leaves its own two registers alone: its WFI only waits, so an entry that
 *      hangs with the secondaries' votes alone is told apart from the hardware's sleep
 *  64  start the PMGR's S2R timer in the boot CPU's last step, as macOS's quiesce does
 * 128  the CPU clusters' targets to 0 just before the boot CPU's own registers (quiesce row 8)
 * 256  the display's domains and DISP_INT down there too, once the DCP's CPU is stopped
 * 512  the PMP slept in its late suspend (SetIOPPower 0x201), as macOS's PMP driver does before slpa
 * 1024 (retired: the AOP is told the AP sleeps once, in its suspend, for every sleep)
 * 2048 macOS's AP wake mask and every AIC line masked in the boot CPU's last step, both restored after
 * 4096 the memory cache off in the boot CPU's last step, its ways waited for, as macOS's Quiesce 89000; on after
 * 8192 the SEP slept in its late suspend (SLEEP type 2, its mailbox's receive enable off as macOS's stopCPU,
 *      its PS waited to 0), its DART let go in its suspend before (the DART's suspend saves it, the system's resume
 *      leaves it), and in its resume the DART taken back (restored), then the ROM's resume, as macOS's SEP manager
 *      orders its mappers around SLEEP and bootSEP
 * 16384 with 512, the PMP's mailbox receive enable off after the 0x201 ack and on before 0x220 (RTBuddy's
 *      stopCPU and startCPUWithOptions)
 * 32768 with 8192, the SEP's wake touches its DART and mailbox even when ps_sep reads it gated (otherwise the SEP
 *      is reported lost: no S2R power-cycled it)
 * 131072 macOS's order in the boot CPU's last step (quiesceHW and the Quiesce priorities, deep-sleep-272.md §4):
 *      the memory cache, the display and the clusters, the clocks (262144), the S2R timer (quiesceHW's last write,
 *      row 13), the wake masks and AIC (97000), the timer again (the PMU's suspend_helper, 98000), and only then
 *      the secondaries' sleep WFI (ml_arm_sleep); without it the timer goes first and the secondaries before the
 *      display
 * 262144 quiesceHW rows 10 and 11: SIO's and SIO_CPU's PS words (SOC East +0x1F8, +0x210) leave auto (bit 28),
 *      each waited for its actual state to equal its target; the ClkGen SOC words +0x38070, +0x78, +0x74, +0x68,
 *      +0x64 = (old & 0x70FFFFFF) | 0x80000000, each waited for bit 30 to clear; all written back if the WFI returns
 * 524288 the SPMI controller's notify enable (+0x40) at 0x2000001, as macOS leaves it at Sleep (Linux has 0x1;
 *      s2r-handshake.md §1); written back after
 * 1048576 with 131072, the SEP's DEV_DISABLE (SOC East +0xC00 bit 10) after the memory cache, if its PS reads
 *      off (actual 0), as iBoot's halt before its trigger; cleared after, bit 11 waited clear, as macOS's
 *      restoreHW (s2r-trigger.md § A)
 * 2097152 with 512, the PMP's CPU stopped after its 0x201 ack as macOS's stopCPU (ASC +0x44: RUN off, then
 *      bit 5 off; apple_pmp), RUN set again before the 0x220
 * 4194304 with 131072, the GPU stopped first (rung B3): drm/asahi's late suspend sleeps its firmware (0x201),
 *      turns its mailbox off and stops its CPU as macOS's stopCPU; then, after the SEP, quiesceHW's row 7 (unless
 *      mini +0x5D010 bits 19:18 are both set): GPU +0xC220 = 0, AFR (+0x100) to its state 4 and then 0, each waited
 *      for; written back if the WFI returns. At the sleep's end drm/asahi starts it again, not with the PMP lost.
 * 8388608 quiesceHW rows 5-6a before the S2R timer (after the SEP with 131072): MPMGR's fabric word
 *      (0x2_9020_c000) bits 3:0 = 4, then DCS's (+0x400) = 8, then the fabric 3 and DCS 6, each waited for bit 31
 *      clear (deep-sleep-272.md §4; the PMP holds 3 and 6 at idle, so they end where they were)
 * 16777216 [tr] a real entry's observer: CPU apple_s2ram_obs (default 1) does not park; from the boot core's last
 *      step on it polls for 15 s and writes what it saw to the PMU's boot-stage byte (SPMI, 0xf801), then fires
 *      WD1 at once (apple_s2ram_observe())
 * 33554432 [tr] with 16777216, the observer writes its byte as soon as the AON engine leaves its bracket (or after
 *      its 15 s) and then goes down as the other secondaries, so that every core is down: no WD1 of its own
 * 67108864 [tr] iBoot's halt on the PMU (pmu-sleep.md §2): 0x2810 = 1 on chapel_main (SPMI target 0xb) as the
 *      boot core's last step begins, after the SMC's slps (macsmc.s2r_handshake 32) and pm_setting's bit 1
 *      cleared (the caller's, over the PMU's nvmem). macOS does neither; it may cut the power: attended only
 * 134217728 the SMC's reconfig watchdog on from ->begin, as macOS keeps it from boot on: the ADT wdt's reg[3]
 *      (0x2_a02c_000c, "the AP watchdog configuration"), its low byte 4 (AppleARMWatchdogTimer 27.2
 *      _writeApWatchdogConfiguration 0xfffffe0008d06c80, from enableAPWatchdog 0xfffffe0008d06778: 4 with
 *      wdt-version 2 and reconfig-wdog-support, this SoC's; neither halt-on-expiration nor AWL off), with the
 *      deadline armed after it; ->end clears the deadline and puts the byte back as ->begin found it (0 under
 *      Linux), as disableWatchdog (0xfffffe0008d06f4c) clears it.
 *      Every program of the reconfig engines opens with iBoot's op 0xb1, which arms the engine's WD2 for 60 s and
 *      writes 0xA03 to the word at reg[3] + 0x10 with the SMC's doorbell, and closes with op 0xb2 (1 there, WD2
 *      off) (iBoot 27.2 sub_10071B060DC, sub_10071B061A0); iBoot's own halt sets the same bit before its
 *      power-down (0x10071ad576c)
 * 268435456 [tr] with 8192, build 39's control: the SEP keeps its DART through the sleep (the system's resume
 *      restores it) and runs the ROM's resume in its early resume, the order before build 39
 * 536870912 with 8192, the SEP's wake powers an auto-gated SEP on before it touches the block, as macOS's
 *      _setPSLevel powers a device on (auto-PM off, actual 0xF waited, auto-PM back on at the wake's end);
 *      otherwise a SEP not on after DEV_DISABLE's clear is reported lost (sleep.rs: ps_force_on)
 * 1073741824 [tr] build 44, with 16777216: the observer also sleeps, in the WFI a core idles in every day (CYC_OVRD's
 *      WFI mode 3: its system registers kept), and its own timer wakes it for a look at the AON engine, four times
 *      (apple_s2ram_obs_sleep()). With 32, a practice run: nothing starts the S2R engine, the other cores park as for
 *      a CPU offline, and the cycle returns; ->begin refuses it with any flag that tells another block to sleep.
 * apple_s2ram_clu_mask (default 7): the CPU clusters that take part (bit 0 E, 1 P0, 2 P1): the others keep their
 *      power target (flag 128) and their cores stay parked as for a CPU offline. iBoot's own halt sets up E and P0
 *      alone (27.2 sub_10071AD57A8, sub_10071AD58A4); macOS's quiesceHW takes all three (PMGR_272 0xfffffe0009f86960).
 *      An observer in a cluster that takes part goes down for good as the other secondaries do.
 * 4 and 8 use m1n1's "apple,cpu-start" and "apple,cpu-start-bit" in the CPU nodes, or without them the t6031's start
 * block and the first bit of each of the ADT's clusters (build 44: the package's m1n1 gives neither).
 */
#define S2RAM_ENTER	BIT(0)
#define S2RAM_SEC_DEEP	BIT(1)
#define S2RAM_SEC_MASK	BIT(2)
#define S2RAM_SEC_PULSE	BIT(3)
#define S2RAM_SEC_LATE	BIT(4)
#define S2RAM_BOOT_AWAKE	BIT(5)
#define S2RAM_S2RT	BIT(6)	/* start the PMGR's S2R timer before the cores, as macOS's quiesce does */
#define S2RAM_CLU_OFF	BIT(7)	/* the CPU clusters' targets to 0 before the boot core's last step (quiesce row 8) */
#define S2RAM_DISP_OFF	BIT(8)	/* the display's domains and cluster down there, the DCP stopped by its driver */
#define S2RAM_WAKE_MASK	BIT(11)	/* macOS's AP wake mask and AIC's lines masked there (s2r-blockers.md) */
#define S2RAM_SLC_OFF	BIT(12)	/* the memory cache off there, its ways waited for (spec/agx-g15c/slc.md) */
/*
 * The watchdogs as macOS leaves them at the WFI (AppleARMWatchdogTimer's Quiesce 80000,
 * enableReconfigWatchdogMonitoring, deep-sleep-272.md §3): the deadline word 10 s ahead, WD0's
 * control (+0xC) 0, and WD1 off, which macOS never arms. The deadline is then the only way back:
 * an attended entry only. With apple_s2ram_wdoff_s=0 (build 61) there is none either: a stall ends
 * only by the AON engine's own WD2 (not verified) or the power button.
 */
#define S2RAM_WD_OFF	BIT(16)
#define S2RAM_MACOS_ORDER	BIT(17)
#define S2RAM_CLK_QUIESCE	BIT(18)
#define S2RAM_SPMI_NOTIFY	BIT(19)
#define S2RAM_SEP_DISABLE	BIT(20)
#define S2RAM_PMP_SLEEP	BIT(9)	/* apple_pmp's (pmp.rs): the PMP slept (SetIOPPower 0x201) */
#define S2RAM_PMP_STOP	BIT(21)	/* apple_pmp's (pmp.rs): the PMP's CPU stopped after its 0x201 */
#define S2RAM_GPU_STOP	BIT(22)
#define S2RAM_PERF_ROWS	BIT(23)
#define S2RAM_OBSERVER	BIT(24)
#define S2RAM_OBS_PARK	BIT(25)
#define S2RAM_PMU_HALT	BIT(26)
#define S2RAM_APWD	BIT(27)
#define S2RAM_OBS_SLEEP	BIT(30)

static unsigned int apple_s2ram;
core_param(apple_s2ram, apple_s2ram, uint, 0644);
static bool apple_s2ram_entering, apple_s2ram_late_go;
static unsigned int apple_s2ram_clu_mask = 7;
core_param(apple_s2ram_clu_mask, apple_s2ram_clu_mask, uint, 0644);

/*
 * Build 46 (apple_s2ram_b46): steps macOS 27.2 takes before its commit that the builds before lacked
 * (work/scratch/agents/s2r46.md). With 131072 (macOS's order) and a real entry only:
 *   1  the PMP's power domain, then its SRAM's, to target 0 in the boot core's last step, after flag 2097152 stopped
 *      the PMP's CPU (after row 7, before the display and the clusters): macOS 27.2 on the M3 Pro writes the PMP's
 *      word 0x0f0f00ff then 0x0f0f03f0 and, 10.68 ms later, its SRAM's 0x0000000f then 0x00000300, before slpa
 *      (a capture of macOS on the M3 Pro; not verified on this SoC). Here only from the values build 45 read there
 *      (PMP 0x0f0f00ff, PMS_SRAM 0x0f0000ff, #843; PMS_SRAM read after the wait), each waited for its actual
 *      state 0 (10 ms). macOS's PMS_SRAM writes clear PS_AUTO (27:24), inert with AUTO_ENABLE (bit 28) clear.
 *      iBoot 27.2's S2R program for this SoC writes the same PMP word after the AON engine's first wait
 *      (0x292800550 = 0xf00024f,
 *      then its reset: iBoot_272 0x10071d2a8d8). Never put back: Linux does not power the PMP on (power.md § rules);
 *      an entry whose WFIs return is left to the deadline.
 *   2  KeepAlive: all 35 entries of both windows (0x2929dc000, 0x2922d0000, 0x44 apart) to 0 just before the S2R
 *      timer, as quiesceHW's _enableKeepAlive(0) after its clocks (AppleT6031PMGR_272 0xfffffe0009f86d54, from
 *      quiesceHW+0x370); apple-pmgr-misc clears entries 29-31 in its noirq suspend. Read first, put back if the WFIs
 *      return.
 *   Build 47:
 *   4  the PMP's device requests (PTD SOC-DEV-PS-REQ, read 0x2903c2000, write 0x2903d1000) without the CPU
 *      clusters' bits (EACC0 10, PACC0 11, PACC1 12) and, once the display's step will run, DISPINT's (16): macOS's
 *      quiesceHW clears each cluster's request in quiesceACC (rda KC_PMGR_272 ApplePMGR::quiesceHW+0xd0 ->
 *      AppleT6031PMGR::quiesceACC -> ApplePMGR::quiesceACC -> _sendACCStateChangeNotificationGated(cluster, 0) ->
 *      _sendPMPCommand(0xE) -> _pmpWriteDashBoardSetDeviceState 0xfffffe0009bce938: read, clear the bit, write),
 *      and DISP_FE's power-off clears DISPINT's the same way; Linux keeps PACC0, PACC1 and DISPINT requested always
 *      (pmp-report's always-on entries). Needs 512 and 2097152: the PMP is asleep and stopped, so nothing acks
 *      (macOS's ack wait ends at once when PMP-STATUS reads 0). Before the PMP's domain goes off (1), where macOS
 *      writes it after: the PTD's power is not traced. Put back if the WFIs return and the PMP's domain is on.
 *   8  quiesceSOCDPE: bit 0 cleared at +0x300, +0 and +0x200 of the 14 SoC power-estimator channels at
 *      0x290202400 + 0x400 * n (pmgr reg 0x30 = regmap slot 0x4E; kSocDpeOffsetList), after the clusters and before
 *      the clocks, as quiesceHW (AppleT6031PMGR_272 0xfffffe0009f8c4a4, under the ADT's soc-dpe). Read first, put
 *      back as restoreSOCDPE (+0x200, +0, +0x300) if the WFIs return.
 * The third step of build 46 is macsmc.s2r_handshake 64: pmVC, the VDD_CIO rail's request, at macOS's spacings.
 *   Build 50 (work/scratch/agents/s2ratc.md): the PS words left clock-gated since boot (0x244: target 4, no consumer;
 *   pmgr-pwrstate counts target 4 as off, so genpd never writes them) to target 0 after the SMC's late notice and its
 *   spacing, before the commit, children first: every domain macOS's commit has off on the M3 Pro (an inventory of a
 *   capture; not verified on this SoC). Each takes pmgr-pwrstate's off write
 *   (apple_pmgr_ps_set()) and a 1 ms wait for its actual state 0; skipped when already 0 or with RESET set; put back
 *   as read if the WFIs return.
 *  64  ATC3_USB, then ATC0-3_COMMON_DP: the USB-C words on at the engine's wait in builds 48-49 with every port empty
 * 128  FPWM1-2, I2C5, DPA1-4, MCA3, PMGR_SOC_OCLA, MSG (DPA0 and DWI stay: on at macOS's t6030 commit)
 *   Build 53: 1024 the PCIe ports 1 and 0 down first (apple_s2ram_pcie_down(), work/scratch/agents/s2rquiesce.md).
 *   Build 54: 2048 the root complex's PHY parked just before the words are lowered (apple_s2ram_pcie_park()).
 *   Build 56: INTSTAT acknowledged with macOS's constant, not read; each PCIe access named in the observer's
 *   heartbeat (apple_s2ram_sub).
 */
#define S2RAM_B46_PMP_OFF	BIT(0)
#define S2RAM_B46_KEEPALIVE	BIT(1)
#define S2RAM_B46_PSREQ		BIT(2)
#define S2RAM_B46_SOCDPE	BIT(3)
#define S2RAM_B46_MCC_CTR	BIT(4)	/* build 48: MCC Quiesce's counter stop after the memory cache off */
#define S2RAM_B46_ACC		BIT(5)	/* build 48: quiesceACC rows 12-14 (no demand, accumulators, throttlers) */
#define S2RAM_B46_ATC		BIT(6)	/* build 50: the USB-C words left clock-gated, off before the commit */
#define S2RAM_B46_GATED		BIT(7)	/* build 50: the SoC's words left clock-gated, off before the commit */
#define S2RAM_B46_AESPHY	BIT(8)	/* build 51: AES and APCIE_PHY_SW, on at the engine's wait, off at macOS's M3 Pro commit */
#define S2RAM_B46_OCLA		BIT(9)	/* build 52: NUB_OCLA, on at the engine's wait, off from macOS's boot and at its commit */
#define S2RAM_B46_PCIE		BIT(10)	/* build 53: PCIe ports 1 and 0 down as macOS's sleep takes them, first of the steps */
#define S2RAM_B46_PCIE_RC	BIT(11)	/* build 54: the root complex's PHY parked before the commit (needs 1024) */
#define S2RAM_B46_QUIET		BIT(12)	/* build 59: before a core's last WFIs, its timers and PMC off, nothing pending to end them */
#define S2RAM_B46_DVFM		BIT(13)	/* build 62: quiesceACC's DVFM writes, each cluster's sleep p-state and APSC off (with 32) */
#define S2RAM_B46_WITNESS	BIT(14)	/* build 63: the keyboard's light lit again just before the commit, the witness */
#define S2RAM_B46_EL1		BIT(15)	/* build 64: every core's last WFI at EL1, the MMU off: nothing returns */
#define S2RAM_B46_PTD0		BIT(16)	/* build 64: the PTD's request word written 0 (with 4), its actual awaited */
#define S2RAM_B46_AURW		BIT(17)	/* build 65: Aurora's commit: GP clocks, PCIe words, its words off (with 32768) */
#define S2RAM_B46_SPMIACK	BIT(18)	/* build 67: after the commit, every SPMI status acked, the notify enable, commit again */
#define S2RAM_B46_STAGES	BIT(19)	/* [tr] build 68: the boot core's last step in the PMU's boot stage, 0x43-0x46 */
#define S2RAM_B46_PWRGATE	BIT(20)	/* build 69: the SoC's power-gate enables, which macOS has set and iBoot leaves clear */
#define S2RAM_B46_HALTPS	BIT(21)	/* build 71: the AOP's and MTP's words off, as iBoot's halt takes them (macOS keeps them) */
#define S2RAM_B46_SEP_LEFT	BIT(22)	/* after a real sleep the SEP is not resumed: lost until a reboot */
#define S2RAM_B46_DISPCH	BIT(23)	/* build 72: the panel's child words off under their parents; no SPMI write after the commit */
#define S2RAM_B46_SPMIQ		BIT(24)	/* build 72: the SPMI buses quiet before the commit: masks, statuses, notify enables */
#define S2RAM_B46_AUX		BIT(25)	/* build 72: the voltage manager's error status cleared; the PMP's requests 0x1800 (with 4) */
#define S2RAM_B46_PMPLATE	BIT(26)	/* build 73: the PMP awake until its requests are withdrawn and answered, slept in the last step */
#define S2RAM_B46_MCAMUX	BIT(27)	/* build 73: the audio clusters' clock switches off the NCO */
#define S2RAM_B46_LEFT		BIT(28)	/* build 74: SPI2's and I2C6's words, the PTD's, DARTs' and AOP pins' interrupts */
#define S2RAM_B46_LAST		BIT(29)	/* build 75: the first commit after every other step; ANS and ST to the last (with 131072) */
#define S2RAM_B46_TELL		BIT(30)	/* build 76: E's and P1's power managers told they may go; the always-on words on auto */
#define S2RAM_B46_EARLY		BIT(31)	/* build 77: those clusters down first of the last step's rows, all else still up (with TELL) */
#define S2RAM_B46_ALL		(S2RAM_B46_PMP_OFF | S2RAM_B46_KEEPALIVE | S2RAM_B46_PSREQ | S2RAM_B46_SOCDPE | \
				 S2RAM_B46_MCC_CTR | S2RAM_B46_ACC | S2RAM_B46_ATC | S2RAM_B46_GATED | \
				 S2RAM_B46_AESPHY | S2RAM_B46_OCLA | S2RAM_B46_PCIE | S2RAM_B46_PCIE_RC | \
				 S2RAM_B46_QUIET | S2RAM_B46_DVFM | S2RAM_B46_WITNESS | S2RAM_B46_EL1 | \
				 S2RAM_B46_PTD0 | S2RAM_B46_AURW | S2RAM_B46_SPMIACK | S2RAM_B46_STAGES | \
				 S2RAM_B46_PWRGATE | S2RAM_B46_HALTPS | S2RAM_B46_SEP_LEFT | S2RAM_B46_DISPCH | \
				 S2RAM_B46_SPMIQ | S2RAM_B46_AUX | S2RAM_B46_PMPLATE | \
				 S2RAM_B46_MCAMUX | S2RAM_B46_LEFT | S2RAM_B46_LAST | S2RAM_B46_TELL | \
				 S2RAM_B46_EARLY)
static unsigned int apple_s2ram_b46;
core_param(apple_s2ram_b46, apple_s2ram_b46, uint, 0644);
/*
 * Build 81: what macOS 27.3 does round its commit here and builds 46-80 did not, from its own sleep as a guest on this Mac
 * and from KC_PMGR_273. All on by default; a bit cleared leaves build 80's step.
 *   1  the order: every core awake until after the S2R timer's write, E's and P1's words cut before it, all cores gone at
 *      once after it (apple_s2ram_order_cut()). In place of b46 2147483648's step and 1073741824's writes to E and P1.
 *   2  the SIO's outbox enable off and its CPU stopped, before the PMP's sleep. Nothing starts that CPU here (CPU_CONTROL
 *      read 0 from m1n1), so there is no firmware to tell, as macOS does first.
 *   4  the SMC told (slpa, the AP asleep) right after the PMP's sleep, before the clusters, PCIe, ANS and quiesceHW, where
 *      builds 48-80 told it after KeepAlive.
 *   8  six SPMI buses' notify enables at 0x2000001 before that, with no mask, status or later bus write: in place of b46
 *      16777216's step and 262144's after the timer. The stage's own write (b46 524288) stays, acked with 262144.
 *  16  quiesceACC whole on each cluster just before its word: its p-state, its perf counters' control and APSC off, as b46
 *      8192 (which stays off by itself: the b46 value need not change).
 *  32  the PTD's requests as macOS takes them back: P1's between E's word and P1's quiesceACC, P0's before and after P0's
 *      own, not after the words; the fourth DVFS slot (+0x110a0), each twice; 0x10000 alone to the PMP's interrupt word.
 *  64  APCIE_SYS_ST by 0xf and 0x300, its flag bits written 0.
 * 128  DISP_INT's cluster word after the CPU clusters' and ANE0's, not with the display's domains before the PMP's sleep.
 * 256  WD0's control after PCIe and ANS, not in the first step.
 * 512  the TVMs off between P0's quiesceACC and the fabric's rows, the GPU's too; apple-pmgr-misc leaves them on till then.
 * 1024 left out, as macOS leaves them on at its commit: the AOP's and the MTP's words (b46 2097152), AES's, NUB_FABRIC by
 *      hand and the AON counters' enables (b75).
 * 2048 (not in the default) left out: the other ~60 PS words of b65 131072 and b50-52. macOS does not write them, but at
 *      its commit they read off (0x200, 0x300), where Linux leaves some at 0x244.
 * 4096 (not in the default) left out: the wait for the PMP to stand still before its RUN goes (build 83).
 * 16384 APCIE_GE and SYS_GE on before PHY_SW is touched. In the ADT PHY_SW's parents are SYS_GP and SYS_GE; macOS has both
 *      at F as PHY_SW goes down (0x2ff, 0x1f0003ff, a guest's trace), Linux never turns them on (0x200, 0x0f000300).
 *      The values and the order are the engines' wake program's (0x2a140af60). Without it (2047) PHY_SW stays busy after
 *      our lowering, and program 0x20 waits for it for good (#1034).
 * 131072 (not in the default) [tr] build 90: ANE_SYS raised and lowered by the boot core last before the timer, by program
 *      0x20's own two writes (0x0f00030f, +0x1264; 0, +0x1298), its times in 0xa2fe. The program ends for good if the word
 *      is not at F within its limit. Nothing of the ANE behind the word is touched. (8192, 32768 and 65536: arms that are out.)
 * 262144 (not in the default) [tr] build 91: after a real sleep no other core is started: the boot core goes on alone.
 * 524288 (not in the default) [tr] build 91: there only the other cores of the boot core's cluster are.
 * 2097152 (not in the default) build 93: the memory controllers' error enables off just before the memory cache, as macOS
 *      (AppleH15PlatformErrorHandler, Quiesce 89000), and as they were again on the way back. What errh.c did by hand
 *      before the first entries that slept (#1037, #1038), with the masks as macOS has them.
 * 1048576 (not in the default) [tr] build 92: no core's idle is a WFI from the other cores' start to ->end: idle polls.
 */
#define S2RAM_B81_ORDER		BIT(0)
#define S2RAM_B81_SIO		BIT(1)
#define S2RAM_B81_SMC		BIT(2)
#define S2RAM_B81_SPMI		BIT(3)
#define S2RAM_B81_ACC		BIT(4)
#define S2RAM_B81_PTD		BIT(5)
#define S2RAM_B81_SYS_ST	BIT(6)
#define S2RAM_B81_DISP_INT	BIT(7)
#define S2RAM_B81_WD0		BIT(8)
#define S2RAM_B81_TVM		BIT(9)
#define S2RAM_B81_LEAVE		BIT(10)
#define S2RAM_B81_LEAVE_PS	BIT(11)
#define S2RAM_B81_LEAVE_IDLE	BIT(12)
#define S2RAM_B81_GE_ON		BIT(14)
#define S2RAM_B81_ANE_TRY	BIT(17)
#define S2RAM_B81_ALONE		BIT(18)
#define S2RAM_B81_OWN		BIT(19)
#define S2RAM_B81_POLL		BIT(20)
#define S2RAM_B81_ERR		BIT(21)
#define S2RAM_B81_ALL		(GENMASK(10, 0) | S2RAM_B81_GE_ON)
static unsigned int apple_s2ram_b81 = S2RAM_B81_ALL;
core_param(apple_s2ram_b81, apple_s2ram_b81, uint, 0644);
/*
 * [tr] An observer in the down program of a cluster's engine, which runs on after the boot core's last WFI: iBoot's
 * program copied with marks added, its directory slot pointed at the copy (apple_s2ram_eobs_install()). A mark is a
 * byte of the PMU, 0xa2ff, written by the engine itself; the boot core writes 0x60 there as its last step starts.
 * One engine runs E's, P0's and P1's programs, one at a time, P1's last in macOS's order (V, from m1n1: 0xa2ff 0 while
 * E's waited, 0x6b after all three): a wait of ours in E's or P0's for something P1's does would never end.
 *   1  P1's program, a mark after each wait: 0x61 NUB_FABRIC on, 0x62 its cores down (bit 10), 0x63 to 0x65 bits 5, 8
 *      and 8 of its word, 0x66 0x290038810, 0x67 to 0x6a the clock's four, 0x6b its end
 *   2  1, then the AON engine's program: 0xb1 begun, 0x82 AON +0x44 bit 2 set, 0x83 its bit 3 clear. Build 82 (81: 0x85
 *      its step 0x10, nothing between): 0x90 AON +0x40 bit 8 clear; 0x91 DCS's word reads (asked for 6 or 4); then the
 *      master's part, which starts once the AON's program has answered it: 0x92 DCS asked for 4, 0x93 there, 0x94 the
 *      fabric asked for 2, 0x95 there; 0x96 the AON's program has let the master go, 0x97 its step 0x10
 *   3  the marks of 2 alone, after ANE0's program: another engine, the CPU clusters' programs as iBoot left them
 * 1 and 2 need b81 1: with E and P1 off before the S2R timer, 2 would hold the engine that P0's program needs. 3 needs
 * ANE0 on at the entry, else its program does not run.
 * Build 82, added to 2 or 3:
 *   4  after 0x83, 100 ms with no access of the observer's, then 0x84 and the rest. The other two engines' own waits time
 *      out before that (87 ms, inferred), so it finds what they left; 0x98, after 0x91: the AON's program has answered
 *      and the master has not let go
 *   8  the wait for bit 2 with the timeout of the master's first wait: 0xb1 left there, bit 2 came later than that, or never
 * Added to 2 (18) or 3 (19) alone: on through the rest of program 0x20 (offsets in it; its waits here have no timeout). No
 * marks of P1's own, the ones above but 0x97 only as waits. #1034 passed all up to 0xc2, so build 88 keeps few of builds
 * 83 to 87's marks. Those with = are values the program writes that stay until the wake, so it was there:
 *  16  0xa7 SIO's gate 0x292290200 bit 30 (+0x544); 0xb2 APCIE_PHY_SW not busy (+0x560), read 100 us later; 0xab =
 *      APCIE_GE at 4 (+0x638); 0xc1 the PMP's gate 0x292829818 bit 30 (+0x714), perhaps set before; 0xc2 = 0x2a0240070 on
 *      source 1 (+0x724; iBoot has it on 2) and not busy; 0xc4 = the first of the 134 clock switches on the crystal and not
 *      busy (+0x740, +0xa04; on PLL1 awake); 0xd0 = PLL0 told to stop (0x290000004 at 5, +0x12c0): the 134 switches and
 *      ANE_SYS passed; 0xd1 the twelve PLLs not busy (to +0x1400); 0xc3 = AON +0x38 bit 0 (+0x1464): 0x408eb0800, the
 *      GPU's switch, which nothing of ours reads, passed (+0x143c). The observer's end: +0x1480 starts the memory
 *      controllers' programs, on this engine maybe.
 *  32 * set, added to that, for an entry that stopped at 0xc4: looks at the switches themselves, in the program's order. Of
 *      the waits and marks above only build 82's waits and 0xc4 are kept. Bit 30 alone, as the program's own waits: 010 or
 *      014 does not take the source written to it (#1036: not busy, and still not on source 0), perhaps 04c too (the same
 *      source awake). The program writes all 134 before its first wait, so 120 us after 0xc4 none is unwritten. A mark,
 *      0xe0 on, says that the words up to it are not busy: the stuck one is among the next.
 *      1 (50) the likely ones: 0xe0 298 and 010, 0xe1 014, 0xe2 04c, 0xe3 054, 0xe4 0a8 (a display's), 0xe5 1f8, 0xe6 108,
 *        0xe7 118 11c, 0xe8 120 (MCA2's), 0xe9 124, 0xea 134, 0xeb 1e8, 0xec 1ec, 0xed 1f0 1f4, 0xee 294, 0xef 280 (the
 *        panel's), 0xf0 284 288 28c 290
 *      2 to 4 (82, 114, 146) the other 111, 37 a set in apple_s2ram_ckg_sw[]'s order, a mark for each five and the last
 *      Then in each: 0xf7 ANE_SYS asked for F (+0x1264), so all 134 passed; 0xf8 it is there: the stop is at the ANE's
 *      0x3c9868004 or 804, which nothing of ours touches; 0xd0. The word is at F for two writes of a program that passes,
 *      and a look that missed them would wait for good, or with a limit end the observer: none in 18.
 *      Two PMU bytes then say of ANE_SYS last before the timer, not of the clusters. 0xa2fe, with b81 131072: the time to
 *      actual F in 7:4, then from the write of 0 to actual 0 in 3:0, each 0 under 1 us, n under 2^n us, 14 not within 1 ms;
 *      0xff not tried. The last stage: 0x60 | 16 ANE_SYS not off (target or actual) | 8 row 7 ran | 4 the GPU's AFR not off
 *      after it | 2 ANE_SYS busy (bit 11) | 1 one of its parents (AFNC5's and 6's IOA, LS, LW0) without its target F.
 */
#define S2RAM_EOBS_P1		1
#define S2RAM_EOBS_P1_AON	2
#define S2RAM_EOBS_ANE_AON	3
#define S2RAM_EOBS_MODE		GENMASK(1, 0)
#define S2RAM_EOBS_QUIET	BIT(2)
#define S2RAM_EOBS_TIMED	BIT(3)
#define S2RAM_EOBS_LATE		BIT(4)
#define S2RAM_EOBS_SET		GENMASK(7, 5)
#define S2RAM_EOBS_SETS		4
static unsigned int apple_s2ram_eobs;
core_param(apple_s2ram_eobs, apple_s2ram_eobs, uint, 0644);
static cpumask_t apple_cpus_in_reset, apple_cpus_late_deep;
static void __iomem *apple_cpu_start;
static u32 apple_cpu_start_bit[NR_CPUS];

/* The WFI ends with x0 to x30 lost; the stack pointer is kept */
asm(
	".pushsection .text, \"ax\"\n"
	".type apple_cpu_park_wfi, @function\n"
	"apple_cpu_park_wfi:\n"
		"stp x29, x30, [sp, #-112]!\n"
		"stp x19, x20, [sp, #16]\n"
		"stp x21, x22, [sp, #32]\n"
		"stp x23, x24, [sp, #48]\n"
		"stp x25, x26, [sp, #64]\n"
		"stp x27, x28, [sp, #80]\n"
		"str x18, [sp, #96]\n"
		"dsb sy\n"
		"wfi\n"
		"ldr x18, [sp, #96]\n"
		"ldp x27, x28, [sp, #80]\n"
		"ldp x25, x26, [sp, #64]\n"
		"ldp x23, x24, [sp, #48]\n"
		"ldp x21, x22, [sp, #32]\n"
		"ldp x19, x20, [sp, #16]\n"
		"ldp x29, x30, [sp], #112\n"
		"ret\n"
	".size apple_cpu_park_wfi, . - apple_cpu_park_wfi\n"
	".popsection\n"
);
void apple_cpu_park_wfi(void);

/*
 * The boot CPU's WFI for a suspend to RAM: as the park's, and returns 1 when x9's sentinel was
 * lost across it, which says the core went down and resumed after the WFI rather than at reset.
 */
asm(
	".pushsection .text, \"ax\"\n"
	".type apple_cpu_sleep_wfi, @function\n"
	"apple_cpu_sleep_wfi:\n"
		"stp x29, x30, [sp, #-112]!\n"
		"stp x19, x20, [sp, #16]\n"
		"stp x21, x22, [sp, #32]\n"
		"stp x23, x24, [sp, #48]\n"
		"stp x25, x26, [sp, #64]\n"
		"stp x27, x28, [sp, #80]\n"
		"str x18, [sp, #96]\n"
		"movz x9, #0x5a5a\n"
		"movk x9, #0xa5a5, lsl #16\n"
		"dsb sy\n"
		"wfi\n"
		"ldr x18, [sp, #96]\n"
		"ldp x27, x28, [sp, #80]\n"
		"ldp x25, x26, [sp, #64]\n"
		"ldp x23, x24, [sp, #48]\n"
		"ldp x21, x22, [sp, #32]\n"
		"ldp x19, x20, [sp, #16]\n"
		"ldp x29, x30, [sp], #112\n"
		"movz x10, #0x5a5a\n"
		"movk x10, #0xa5a5, lsl #16\n"
		"cmp x9, x10\n"
		"cset x0, ne\n"
		"ret\n"
	".size apple_cpu_sleep_wfi, . - apple_cpu_sleep_wfi\n"
	".popsection\n"
);
unsigned long apple_cpu_sleep_wfi(void);

static void apple_cpu_init(void)
{
	/* Only where it has run */
	apple_parks = of_machine_is_compatible("apple,t6034") ||
		      of_machine_is_compatible("apple,t6031");
}

/* The boot CPU has no release address and stays */
static bool smp_spin_table_cpu_can_disable(unsigned int cpu)
{
	return apple_parks && cpu_release_addr[cpu];
}

static int smp_spin_table_cpu_disable(unsigned int cpu)
{
	return smp_spin_table_cpu_can_disable(cpu) ? 0 : -EOPNOTSUPP;
}

static unsigned int apple_s2ram_obs = 1;
core_param(apple_s2ram_obs, apple_s2ram_obs, uint, 0644);
static bool apple_s2ram_observe(unsigned int cpu);

/* build 44: a practice run, the boot CPU awake and no block told to sleep */
static bool apple_s2ram_dry(void)
{
	return (apple_s2ram & (S2RAM_OBS_SLEEP | S2RAM_BOOT_AWAKE)) == (S2RAM_OBS_SLEEP | S2RAM_BOOT_AWAKE);
}

/* the CPU's cluster takes part in the sleep (MPIDR's Aff1: 0 E, 1 P0, 2 P1) */
static bool apple_s2ram_clu_in(unsigned int cpu)
{
	return apple_s2ram_clu_mask & BIT(MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1));
}

/*
 * [tr] build 59: what can end a core's WFI (a pending timer, even a masked one, may abort the power down: not
 * verified), packed: bits 2:0 ISR_EL1's F, I, A; 6:4 and 10:8 CNTP_CTL and CNTV_CTL (the EL2 timers under VHE:
 * ENABLE, IMASK, ISTATUS); 14:12 and 18:16 their EL02 views; 23:20 PMCR0's IMODE and IACT; 26:24 UPMCR0's IMODE, 27
 * UPMSR's IACT; 28 IPI_SR's pending bit; 31 a reading taken.
 */
static u32 apple_s2ram_fiqsrc(void)
{
	u32 v = BIT(31);

	v |= (read_sysreg(isr_el1) >> 6) & 7;
	v |= (read_sysreg(cntp_ctl_el0) & 7) << 4;
	v |= (read_sysreg(cntv_ctl_el0) & 7) << 8;
	if (is_kernel_in_hyp_mode()) {
		v |= (read_sysreg_s(SYS_CNTP_CTL_EL02) & 7) << 12;
		v |= (read_sysreg_s(SYS_CNTV_CTL_EL02) & 7) << 16;
	}
	v |= ((read_sysreg_s(S2RAM_PMCR0_EL1) >> 8) & 0xf) << 20;
	v |= ((read_sysreg_s(S2RAM_UPMCR0_EL1) >> 16) & 7) << 24;
	v |= (read_sysreg_s(S2RAM_UPMSR_EL1) & 1) << 27;
	v |= (read_sysreg_s(SYS_IMP_APL_IPI_SR_EL1) & IPI_SR_PENDING) << 28;
	return v;
}

/*
 * b46 4096 (build 59): before a core's last WFIs, so that nothing pending ends them: the timers'
 * controls 0 (the EL2 views and, under VHE, the EL02 ones), PMCR0 0 (its counters and their interrupt off), the
 * fast IPI acked. Put back by apple_s2ram_unquiet() when the WFIs return.
 */
struct apple_s2ram_quiet {
	u64 cntp, cntv, cntp02, cntv02, pmcr0;
	bool on;
};

static void apple_s2ram_quiet(struct apple_s2ram_quiet *q)
{
	q->on = apple_s2ram_b46 & S2RAM_B46_QUIET;
	if (!q->on)
		return;
	q->cntp = read_sysreg(cntp_ctl_el0);
	q->cntv = read_sysreg(cntv_ctl_el0);
	q->pmcr0 = read_sysreg_s(S2RAM_PMCR0_EL1);
	write_sysreg(0, cntp_ctl_el0);
	write_sysreg(0, cntv_ctl_el0);
	if (is_kernel_in_hyp_mode()) {
		q->cntp02 = read_sysreg_s(SYS_CNTP_CTL_EL02);
		q->cntv02 = read_sysreg_s(SYS_CNTV_CTL_EL02);
		write_sysreg_s(0, SYS_CNTP_CTL_EL02);
		write_sysreg_s(0, SYS_CNTV_CTL_EL02);
	}
	write_sysreg_s(0, S2RAM_PMCR0_EL1);
	write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
	isb();
}

static void apple_s2ram_unquiet(const struct apple_s2ram_quiet *q)
{
	if (!q->on)
		return;
	write_sysreg(q->cntp, cntp_ctl_el0);
	write_sysreg(q->cntv, cntv_ctl_el0);
	if (is_kernel_in_hyp_mode()) {
		write_sysreg_s(q->cntp02, SYS_CNTP_CTL_EL02);
		write_sysreg_s(q->cntv02, SYS_CNTV_CTL_EL02);
	}
	write_sysreg_s(q->pmcr0, S2RAM_PMCR0_EL1);
	isb();
}

/*
 * b46 32768: a core's last WFI at EL1h, the MMU and stage 2 off, every exception masked, as Aurora's merged
 * M3 Max entry takes it on every core (aurora linux#6131: sleep-t6031.h t6031_deep_wfi_arm, sleep.c
 * t8142_el1_wfi), with their quiet set: SIQ_CFG 0, UPMCR0 3, the guest timers' FIQ enables 0xf, CYC_OVRD's
 * bit 0 clear. Their trace under a hypervisor: macOS's own sleep completed with its cores' last WFI at EL1
 * and reset when the same WFI was taken at EL2 for them, a complex asked off but busy. The stub is cleaned
 * to the PoC at the entry's start. Nothing returns: the deadline's or the engine's reset, or the wake.
 */
extern char apple_s2ram_el1_stub[], apple_s2ram_el1_stub_end[];
asm(".pushsection .text, \"ax\"\n"
    ".balign 64\n"
    ".global apple_s2ram_el1_stub\n"
    "apple_s2ram_el1_stub:\n"
    "1:	dsb	sy\n"
    "	isb\n"
    "	wfi\n"
    "	b	1b\n"
    ".global apple_s2ram_el1_stub_end\n"
    "apple_s2ram_el1_stub_end:\n"
    ".popsection\n");

#define S2RAM_VM_TMR_FIQ_ENA_EL2	sys_reg(3, 5, 15, 1, 3)
static cpumask_t apple_cpus_el1;

/*
 * b46 32768, the boot core: every data cache level it reaches cleaned by set and way before its drop, as macOS's
 * CleanPoC_Dcache and Aurora's M3 Max pre-commit do (theirs: sleep-t6031.h t6031_sleep_clean). HID4 (P cores)
 * and EHID4 (E cores) bits 11 and 44, which m1n1 sets on the M3's cores as XNU does (chickens.c, features_m3),
 * keep DC by VA and set/way from the L2: both lifted for the walk, as XNU's clean does.
 */
#define S2RAM_HID4			sys_reg(3, 0, 15, 4, 0)
#define S2RAM_EHID4			sys_reg(3, 0, 15, 4, 1)
#define S2RAM_HID4_DC_BLOCK		(BIT_ULL(11) | BIT_ULL(44))

static noinline void apple_s2ram_clean_sw(void)
{
	bool pcore = read_cpuid_mpidr() & BIT_ULL(16);
	u64 hid4 = pcore ? read_sysreg_s(S2RAM_HID4) : read_sysreg_s(S2RAM_EHID4);
	bool ccidx = (read_sysreg(id_aa64mmfr2_el1) >> 20) & 0xf;
	u64 clidr = read_sysreg(clidr_el1);
	unsigned int lvl;

	if (pcore)
		write_sysreg_s(hid4 & ~S2RAM_HID4_DC_BLOCK, S2RAM_HID4);
	else
		write_sysreg_s(hid4 & ~S2RAM_HID4_DC_BLOCK, S2RAM_EHID4);
	isb();
	dsb(sy);
	for (lvl = 0; lvl < 7; lvl++) {
		unsigned int ctype = (clidr >> (3 * lvl)) & 7, lshift, wshift;
		u64 ccsidr, ways, sets, w, set;

		if (!ctype)
			break;
		if (ctype < 2 || ctype > 4)	/* instructions only, or reserved */
			continue;
		write_sysreg((u64)lvl << 1, csselr_el1);
		isb();
		ccsidr = read_sysreg(ccsidr_el1);
		lshift = (ccsidr & 7) + 4;
		ways = ccidx ? (ccsidr >> 3) & GENMASK_ULL(20, 0) : (ccsidr >> 3) & GENMASK_ULL(9, 0);
		sets = ccidx ? (ccsidr >> 32) & GENMASK_ULL(23, 0) : (ccsidr >> 13) & GENMASK_ULL(14, 0);
		wshift = ways ? __builtin_clz((u32)ways) : 0;
		for (w = 0; w <= ways; w++)
			for (set = 0; set <= sets; set++)
				asm volatile("dc csw, %0" : : "r"(w << wshift | set << lshift | (u64)lvl << 1) : "memory");
	}
	write_sysreg(0, csselr_el1);
	dsb(sy);
	isb();
	if (pcore)
		write_sysreg_s(hid4, S2RAM_HID4);
	else
		write_sysreg_s(hid4, S2RAM_EHID4);
	isb();
}

/* a real entry whose boot core goes down too: a core at EL1 never comes back for a resume */
static bool apple_s2ram_el1_due(void)
{
	return (apple_s2ram_b46 & S2RAM_B46_EL1) && apple_s2ram_entering && !apple_s2ram_dry() &&
	       !(apple_s2ram & S2RAM_BOOT_AWAKE) && is_kernel_in_hyp_mode();
}

/* b81: a part of it in this entry, a real one with b46 536870912 (nothing returns) */
static bool apple_s2ram_b81_on(unsigned int part)
{
	return (apple_s2ram_b81 & part) && (apple_s2ram_b46 & S2RAM_B46_LAST) && apple_s2ram_el1_due();
}

static void __noreturn apple_s2ram_el1_wfi(unsigned int cpu)
{
	cpumask_set_cpu(cpu, &apple_cpus_el1);
	write_sysreg_s(0xf, S2RAM_VM_TMR_FIQ_ENA_EL2);
	write_sysreg_s(0, SYS_IMP_APL_SIQ_CFG_EL1);
	write_sysreg_s(3, S2RAM_UPMCR0_EL1);
	write_sysreg_s(0, S2RAM_PMCR0_EL1);
	write_sysreg_s(read_sysreg_s(SYS_IMP_APL_CYC_OVRD) & ~BIT_ULL(0), SYS_IMP_APL_CYC_OVRD);
	isb();
	dsb(sy);
	write_sysreg_s(INIT_SCTLR_EL1_MMU_OFF, SYS_SCTLR_EL12);
	isb();
	write_sysreg(HCR_RW | HCR_E2H, hcr_el2);
	write_sysreg(PSR_MODE_EL1h | PSR_D_BIT | PSR_A_BIT | PSR_I_BIT | PSR_F_BIT, spsr_el2);
	write_sysreg(__pa_symbol(apple_s2ram_el1_stub), elr_el2);
	/* the stub acks nothing: no fast IPI may be left pending to end its WFI */
	write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
	isb();
	asm volatile("eret" ::: "memory");
	unreachable();
}

/*
 * b81 1: macOS 27.3's order round the commit (rda KC_PMGR_273; the times from its own sleep as a guest here). Every other
 * core writes its stop bit and stays awake, waiting for a word in memory (0xfffffe000beefc08); E's and P1's words are cut
 * 0.92 ms apart (apple_s2ram_order_cut()), P0's 1.46 ms before the S2R timer. After the timer the boot core lets the
 * others go, and all take the same last writes (0xfffffe000bd11170) at once: the three clusters go down with the AON
 * engine already started. Builds 45-76 cut the words back to back, 77-80 had E and P1 off before the timer.
 * At EL2, the MMU on, no cache walked: macOS does neither. Nothing returns, as from apple_s2ram_el1_wfi().
 */
static bool apple_s2ram_release;

static bool apple_s2ram_order(void)
{
	return apple_s2ram_b81_on(S2RAM_B81_ORDER);
}

/* cyc: the core's CYC_OVRD without the park's masks, which macOS does not set on this path */
static void __noreturn apple_s2ram_order_last(unsigned int cpu, u64 cyc, bool boot)
{
	/* nothing pending may end the WFI */
	write_sysreg(0, cntp_ctl_el0);
	write_sysreg(0, cntv_ctl_el0);
	write_sysreg_s(0, SYS_CNTP_CTL_EL02);
	write_sysreg_s(0, SYS_CNTV_CTL_EL02);
	write_sysreg_s(0, S2RAM_PMCR0_EL1);
	write_sysreg_s(0, SYS_IMP_APL_SIQ_CFG_EL1);
	write_sysreg_s(cyc, SYS_IMP_APL_CYC_OVRD);
	write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
	isb();
	if (boot) {
		smp_store_release(&apple_s2ram_release, true);
	} else {
		writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start);
		dsb(sy);
		cpumask_set_cpu(cpu, &apple_cpus_late_deep);
		while (!smp_load_acquire(&apple_s2ram_release))
			cpu_relax();
	}
	write_sysreg_s(read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2) | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
	write_sysreg_s(cyc | CYC_OVRD_SLEEP, SYS_IMP_APL_CYC_OVRD);
	asm volatile("1:	dsb	sy\n"
		     "	isb\n"
		     "	wfi\n"
		     "	b	1b\n" : : : "memory");
	unreachable();
}

static void __noreturn smp_spin_table_cpu_die(unsigned int cpu)
{
	typeof(cpu_soft_restart) *restart;
	u64 siq = read_sysreg_s(SYS_IMP_APL_SIQ_CFG_EL1);
	u64 cyc = read_sysreg_s(SYS_IMP_APL_CYC_OVRD);
	bool deep = apple_s2ram_entering && (apple_s2ram & S2RAM_SEC_DEEP);
	bool late = deep && (apple_s2ram & S2RAM_SEC_LATE);
	struct apple_s2ram_quiet q = {};
	u64 c6 = 0;

	/* [tr] the observer: back here only if no last step came (the entry ended first) */
	if ((late || (apple_s2ram_entering && apple_s2ram_dry())) && (apple_s2ram & S2RAM_OBSERVER) &&
	    cpu == apple_s2ram_obs && apple_s2ram_observe(cpu))
		late = deep = false;
	if (deep && !late) {
		/* As macOS's cores go down for a system sleep; none is expected back here */
		if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
			writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start);
		c6 = read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2);
		write_sysreg_s(c6 | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
		write_sysreg_s(cyc | CYC_OVRD_SLEEP, SYS_IMP_APL_CYC_OVRD);
		apple_s2ram_quiet(&q);
	} else {
		write_sysreg_s(siq | SIQ_CFG_OFF, SYS_IMP_APL_SIQ_CFG_EL1);
		write_sysreg_s((cyc & ~(CYC_OVRD_IRQ_MODE | CYC_OVRD_WFI_MODE)) |
			       FIELD_PREP(CYC_OVRD_IRQ_MODE, CYC_OVRD_IRQ_MODE_OFF) |
			       FIELD_PREP(CYC_OVRD_WFI_MODE, CYC_OVRD_WFI_MODE_DOWN),
			       SYS_IMP_APL_CYC_OVRD);
	}
	isb();

	do {
		cpumask_set_cpu(cpu, &apple_cpus_parked);
		apple_cpu_park_wfi();
		/* Interrupts are masked: nothing else takes the IPI that ended the WFI */
		write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
		isb();
		/* XNU's order: the boot CPU's last step sends this core into its sleep WFI */
		if (late && READ_ONCE(apple_s2ram_late_go) &&
		    !cpumask_test_cpu(cpu, &apple_cpus_late_deep)) {
			if (!apple_s2ram_clu_in(cpu)) {
				/* its cluster stays out: parked as it is */
				cpumask_set_cpu(cpu, &apple_cpus_late_deep);
				late = deep = false;
				continue;
			}
			if (apple_s2ram_order())
				apple_s2ram_order_last(cpu, cyc, false);
			if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
				writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start);
			c6 = read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2);
			write_sysreg_s(c6 | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
			write_sysreg_s(read_sysreg_s(SYS_IMP_APL_CYC_OVRD) | CYC_OVRD_SLEEP,
				       SYS_IMP_APL_CYC_OVRD);
			isb();
			apple_s2ram_quiet(&q);
			cpumask_set_cpu(cpu, &apple_cpus_late_deep);
			if (apple_s2ram_el1_due())
				apple_s2ram_el1_wfi(cpu);
		}
	} while (!cpumask_test_cpu(cpu, &apple_cpus_revive));

	/* Still here after a sleep that did not power the core down */
	apple_s2ram_unquiet(&q);
	if (deep && (!late || cpumask_test_and_clear_cpu(cpu, &apple_cpus_late_deep))) {
		write_sysreg_s(c6, SYS_IMP_APL_S3_5_C15_C6_2);
		if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
			writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start + 0x4);
	}
	write_sysreg_s(cyc, SYS_IMP_APL_CYC_OVRD);
	write_sysreg_s(siq, SYS_IMP_APL_SIQ_CFG_EL1);
	isb();
	cpumask_clear_cpu(cpu, &apple_cpus_revive);
	cpumask_clear_cpu(cpu, &apple_cpus_parked);

	cpu_install_idmap();
	restart = (void *)__pa_symbol(cpu_soft_restart);
	restart(0, __pa_symbol(secondary_holding_pen), 0, 0, 0);
	BUG();
}

static int smp_spin_table_cpu_kill(unsigned int cpu)
{
	int i;

	for (i = 0; i < 100; i++) {
		if (cpumask_test_cpu(cpu, &apple_cpus_parked))
			return 0;
		usleep_range(1000, 2000);
	}

	pr_err("CPU %d did not park\n", cpu);

	return -ETIMEDOUT;
}

/* A fast IPI to a parked core, which ends its WFI */
static void apple_cpu_ipi(unsigned int cpu)
{
	u64 mpidr = cpu_logical_map(cpu);

	/* its bit is set in the start block's mask: an IPI to such a core reset the Mac (S2RAM.md) */
	if (cpumask_test_cpu(cpu, &apple_cpus_in_reset)) {
		pr_err("CPU %u is in reset: no IPI\n", cpu);
		return;
	}
	write_sysreg_s(FIELD_PREP(IPI_RR_CPU, MPIDR_AFFINITY_LEVEL(mpidr, 0)) |
		       FIELD_PREP(IPI_RR_CLUSTER, MPIDR_AFFINITY_LEVEL(mpidr, 1)),
		       SYS_IMP_APL_IPI_RR_GLOBAL_EL1);
	isb();
}

/* cores that came through m1n1 with no pulse of ours (E's first, as its cluster comes on): they wait in the pen */
static cpumask_t apple_cpus_came;

/* Wake a parked core; the pen's release follows as at boot */
static void apple_cpu_revive(unsigned int cpu)
{
	u64 mpidr = cpu_logical_map(cpu);

	if (!cpumask_test_cpu(cpu, &apple_cpus_parked))
		return;

	/*
	 * Back from a power-down the core is in reset, as before its first start: m1n1's
	 * sequence starts it into m1n1's reset path, which waits at the release address.
	 */
	if (cpumask_test_and_clear_cpu(cpu, &apple_cpus_in_reset) && apple_cpu_start) {
		cpumask_clear_cpu(cpu, &apple_cpus_parked);
		smp_spin_table_cpu_prepare(cpu);
		writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start + 0x4);
		if (!cpumask_test_and_clear_cpu(cpu, &apple_cpus_came))
			writel(BIT(MPIDR_AFFINITY_LEVEL(mpidr, 0)),
			       apple_cpu_start + 0x8 + 4 * MPIDR_AFFINITY_LEVEL(mpidr, 1));
		return;
	}

	cpumask_set_cpu(cpu, &apple_cpus_revive);
	apple_cpu_ipi(cpu);
}

#ifdef CONFIG_SUSPEND
static u64 *apple_boot_release;

/*
 * The way back if the boot CPU never returns: the SoC watchdog's reset (WD1, as apple_wdt arms
 * it; its suspend stopped it), armed in ->prepare, before any secondary goes down, and given back
 * in ->end (apple_s2ram_wdt_back()). Its own resume takes it when it was in use. WD1 did not fire once every core was
 * down (2026-11-12): macOS turns it off and keeps a deadline word instead, the ADT wdt's reg[2],
 * in seconds of the system counter, which resets the SoC once passed (tools/probe/wdtdl.c reset
 * the awake SoC with it; m1n1 clears it at boot). The DT has no node for it: its address is the
 * t6031/t6034 ADT's (work/scratch/agents/s2ram-wayback.md). apple_s2ram_deadline=SECONDS (0 none).
 */
#define APPLE_S2RAM_DEADLINE_PA	0x2a02c0008ULL
static unsigned int apple_s2ram_deadline = 60;
core_param(apple_s2ram_deadline, apple_s2ram_deadline, uint, 0644);
/*
 * [tr] build 59: with WD_OFF, the deadline's seconds from the boot core's first step (10 before): past an RTC alarm,
 * so that an engine that lets the SoC down shows as a wake or a dark Mac rather than the deadline's reset (with the
 * owner at the Mac: the power button is the way back then). Build 61: 0, no deadline at all (the word cleared).
 */
static unsigned int apple_s2ram_wdoff_s = 10;
core_param(apple_s2ram_wdoff_s, apple_s2ram_wdoff_s, uint, 0644);
/*
 * [tr] build 98: WD1 counts on through the boot core's last step and stops right before the commit; 0: as that step
 * begins, from where nothing covered it until the engine arms its own watchdog
 */
static bool apple_s2ram_wd1_late;
core_param(apple_s2ram_wd1_late, apple_s2ram_wd1_late, bool, 0644);
static void __iomem *apple_s2ram_dl;
/* The SMC's AP watchdog configuration, the ADT wdt's reg[3] (flag 134217728); +0x10 the engines' word to the SMC */
#define APPLE_S2RAM_APWD_PA	0x2a02c000cULL
#define APPLE_S2RAM_APWD_MSG	0x10
static void __iomem *apple_s2ram_apwd;
static u32 apple_s2ram_apwd_was;
static bool apple_s2ram_apwd_set;
/* macOS's AppleT6031PMGR::startS2RTimer: the AON master-mini PMGR + 0x4000 = 1 */
#define APPLE_S2RAM_S2RT_PA	0x2a05c4000ULL
static void __iomem *apple_s2ram_s2rt;

/* b46 1: PMGR window 0's PMP (+0x0 here) and PMS_SRAM (+0x10) words, power.md */
#define APPLE_S2RAM_PMPPS_PA	0x292800550ULL
#define APPLE_S2RAM_PMS_OFF	0x10
#define APPLE_S2RAM_PMP_WAS	0x0f0f00ffU
#define APPLE_S2RAM_PMS_WAS	0x0f0000ffU
static void __iomem *apple_s2ram_pmpps;
static u32 apple_s2ram_pmp_seen[4];	/* the PMP's word before, after; PMS_SRAM's before, after (~0: not written) */
/* the PMP's domain was lowered: the deadline is never cleared, the resume would read an unpowered block */
static bool apple_s2ram_pmp_lowered;

/* this entry slept: the boot core came back through its reset vector. Kept to the next ->begin. */
static bool apple_s2ram_slept;
static unsigned int apple_s2ram_sleeps;	/* the real ones of this boot */
/*
 * build 95: taken by a real sleep and not brought back since, so lost in the later entries too: the PMP (its PTD, DART and
 * ASC not to be touched; its PMGR words can be read), and PCIe (its power words up again, its ports and its PHY as a reset
 * leaves them). The SEP's driver keeps its own.
 */
static bool apple_s2ram_pmp_gone, apple_s2ram_pcie_gone;
bool apple_s2ram_pmp_lost(void);
bool apple_s2ram_pcie_lost(void);

/*
 * apple_s2ram_pmp_up: how far the PMP is brought back. The AON engine's wake program (0x2a144dbc0) puts its __TEXT, its
 * vector and its DART back and leaves its word at 0xf000244, its SRAM's at 0xf000300; the rest is the AP's, and each
 * value does one step more of macOS's order (KC_PMGR_273, RTBuddy_273). A step that fails, and the last one a value
 * asks for, leaves the PMP down: apple_s2ram_pmp_lost() stays true, and one line says how far it came.
 *  0  left down
 *  1  a dry run, no power lost (needs flag 32 and b46 0; pm_test does): __DATA copied once its CPU stands still, the
 *     warm word in it looked at, the copy put back, its DART compared and flushed, RUN, the firmware's own 0x20
 *  2  a real sleep: the two power words up, at the place restoreHW has them, and nothing of the block touched
 *  3  __TEXT compared with a copy of before the sleep: reads alone
 *  4  the fabric's and DCS's states by hand, the always-on device requests, __DATA back, the DART, RUN, the 0x20, its
 *     answer to the requests; then apple_s2ram_pmp_lost() is false
 *  5  the request of every other domain genpd holds on, the GPU's if AFR and GFX are on, and the CPU's floors
 * With 2 to 5 an entry that came back with the power kept takes 1's way. But with 0, a PMP put to sleep in the last step
 * is told the AP's 0x201 first, and the AP's 0x20 after its own: its dashboard and PMP-STATUS hang on those.
 */
#define APPLE_S2RAM_PMP_UP_DRY		1
#define APPLE_S2RAM_PMP_UP_TEXT		3
#define APPLE_S2RAM_PMP_UP_RUN		4
#define APPLE_S2RAM_PMP_UP_ALL		5
static unsigned int apple_s2ram_pmp_up;
core_param(apple_s2ram_pmp_up, apple_s2ram_pmp_up, uint, 0644);
static bool apple_s2ram_pmp_powered;	/* both words answered after a real sleep */

/* b46 2: the KeepAlive entries, PMGR window 0 + 0x1DC000 and SOC East + 0x50000 */
static const u64 apple_s2ram_ka_pa[] = { 0x2929dc000ULL, 0x2922d0000ULL };
#define APPLE_S2RAM_KA_N	35
#define APPLE_S2RAM_KA_STRIDE	0x44
static void __iomem *apple_s2ram_ka[ARRAY_SIZE(apple_s2ram_ka_pa)];
static u32 apple_s2ram_ka_saved[ARRAY_SIZE(apple_s2ram_ka_pa)][APPLE_S2RAM_KA_N];
static u32 apple_s2ram_ka_nonzero;	/* entries read not 0 before the write */
static bool apple_s2ram_ka_set;

/* b47 4: the PTD (pmgr reg 50): PMP-STATUS +0x10, SOC-DEV-PS-REQ read +0x2000 and write +0x11000 (pmp.md) */
#define APPLE_S2RAM_PTD_PA	0x2903c0000ULL
#define APPLE_S2RAM_PTD_STATUS	0x10
#define APPLE_S2RAM_PSREQ_RD	0x2000
#define APPLE_S2RAM_PTD_ACTUAL	0x2080
#define APPLE_S2RAM_PSREQ_WR	0x11000
#define APPLE_S2RAM_PSREQ_CLU	(BIT_ULL(10) | BIT_ULL(11) | BIT_ULL(12))
#define APPLE_S2RAM_PSREQ_DISP	BIT_ULL(16)
static void __iomem *apple_s2ram_ptd;
static u64 apple_s2ram_psreq[4];	/* PS-REQ before, after; PMP-STATUS then; with b46 65536, the actual */
static bool apple_s2ram_psreq_set;

/* b47 8: the SoC power estimator's channels, pmgr reg 0x30 */
#define APPLE_S2RAM_SOCDPE_PA	0x290200000ULL
#define APPLE_S2RAM_SOCDPE_N	14
#define APPLE_S2RAM_SOCDPE_OFF(n)	(0x2400 + 0x400 * (n))
static const u16 apple_s2ram_socdpe_reg[] = { 0x300, 0x0, 0x200 };	/* quiesceSOCDPE's order */
static void __iomem *apple_s2ram_socdpe;
static u32 apple_s2ram_socdpe_saved[APPLE_S2RAM_SOCDPE_N][ARRAY_SIZE(apple_s2ram_socdpe_reg)];
static u32 apple_s2ram_socdpe_on;	/* words read with bit 0 set */
static bool apple_s2ram_socdpe_set;

/* pmVC's value as macOS's syncVddCioState computes it: the ATC usb_aon words (AON PMGR + 0xd0..0xe8, 8 apart) */
#define APPLE_S2RAM_USBAON_PA	0x2a02800d0ULL
static void __iomem *apple_s2ram_usbaon;

/*
 * The CPU power clusters' control words, pmgr_cio + 4 x the ADT's soc-clusters physical ID (PMGR.md): bits 3:0 the
 * target and state, bit 4 busy. EACC 0, PACC0 1, PACC1 2 on t6031/t6034, none with a TVM. macOS's quiesceHW sets
 * the three targets to 0 with the boot core running, no wait (row 8, work/scratch/agents/deep-sleep-272.md); the
 * wake's program sets the boot cluster back, the kernel the others before the secondaries return.
 */
#define APPLE_PMGR_CLU_STATE	GENMASK(3, 0)
#define APPLE_PMGR_CLU_BUSY	BIT(4)
#define APPLE_S2RAM_CLU_PA	0x292818000ULL
#define APPLE_S2RAM_CLU_CPU	3
static void __iomem *apple_s2ram_clu;
static u32 apple_s2ram_clu_saved[APPLE_S2RAM_CLU_CPU];	/* build 79: each one's word as this entry found it */
static bool apple_s2ram_clu_down;
static u8 apple_s2ram_clu_lost;		/* build 79: a bit each cluster found off, or its engine not done, when put back */

/*
 * Build 76 (b46 1073741824). A cluster's down program (iBoot's 0x36, 0x38, 0x3a) waits, with no timeout, for bit 10 of
 * its engine's word (CLU + 0x2000 + 4 k). It rises once the cluster's power manager may go and none of its cores runs:
 * CPM_PWRDN_CTL (S3_5_C15_C6_2 of its cores, ACC + 0) bits 63 and 0, by the last core of the cluster to go
 * (rda KC_PMGR_273 0xfffffe000bd11170). A cluster with no core up has nobody to write it: by MMIO, as iBoot's halt does
 * for E and P0 (rda iBoot_273 sub_10071AD5958). Read awake with one core started: 0x44 -> 0x444, then its word at 0
 * gives 0x1a, busy clear, its rail 0; without it 0x41 and busy for good.
 */
#define APPLE_S2RAM_CLU_ENG		0x2000
#define APPLE_S2RAM_CLU_ENG_READY	BIT(10)
#define APPLE_S2RAM_CLU_ENG_DOWN	0x1a
#define APPLE_S2RAM_CPM_PA(k)		(0x210e40000ULL + 0x1000000ULL * (k))
#define APPLE_S2RAM_CPM_OVRD		0x10000	/* ACC_OVRD */
#define APPLE_S2RAM_CPM_STATUS		0x10090
#define APPLE_S2RAM_CPM_WAKE		0x1c000000ULL
static void __iomem *apple_s2ram_cpm[APPLE_S2RAM_CLU_CPU];
static bool apple_s2ram_tell_bad;
static u8 apple_s2ram_tell_at;	/* build 77: where E's (5:3) and P1's (2:0) engines stood when the wait ended */

/* A down program's place by its engine's word (0x36, stage 2 0x10071d344d8 on): 0 done, 1 never started ... */
static u8 apple_s2ram_eng_place(u32 v)
{
	switch (v & 0xff) {
	case APPLE_S2RAM_CLU_ENG_DOWN:
		return 0;
	case 0x40:
	case 0x44:
		return 1;		/* not started */
	case 0x41:
	case 0x45:
		return v & APPLE_S2RAM_CLU_ENG_READY ? 3 : 2;	/* started: at NUB_FABRIC's wait or past bit 10; bit 10 clear */
	case 0x51:
		return v & BIT(9) ? 5 : 4;
	case 0x53:
	case 0x5b:
	case 0x1b:
		return 6;		/* past the clock switch: at its voltage words */
	}
	return 7;
}

static void apple_s2ram_tell_clusters(void)
{
	unsigned int own = MPIDR_AFFINITY_LEVEL(read_cpuid_mpidr(), 1), cpu, k;

	for_each_online_cpu(cpu)	/* one core up only: the others' clusters are told by their own */
		if (cpu != smp_processor_id())
			return;
	for (k = 0; k < APPLE_S2RAM_CLU_CPU; k++) {
		void __iomem *c = apple_s2ram_cpm[k];
		u64 end;
		u32 st;

		if (k == own || !c || !(readl(apple_s2ram_clu + 4 * k) & APPLE_PMGR_CLU_STATE))
			continue;
		writeq(readq(c + APPLE_S2RAM_CPM_OVRD) | APPLE_S2RAM_CPM_WAKE, c + APPLE_S2RAM_CPM_OVRD);
		end = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 1000;
		do {
			st = (readq(c + APPLE_S2RAM_CPM_STATUS) >> 16) & 0xf;
		} while (st != 5 && st != 6 && st != 10 && read_sysreg(cntvct_el0) < end);
		writeq((readq(c + APPLE_S2RAM_CPM_OVRD) & 0xffffffef9c7e1fffULL) | 0x63816000ULL, c + APPLE_S2RAM_CPM_OVRD);
		writeq(readq(c) | BIT_ULL(63) | BIT_ULL(0), c);
		writeq(readq(c + APPLE_S2RAM_CPM_OVRD) & ~APPLE_S2RAM_CPM_WAKE, c + APPLE_S2RAM_CPM_OVRD);
	}
}

/*
 * Build 78: one cluster at a time, P1 then E, each program done (20 ms at most) before the next word: one engine runs
 * the three clusters' programs, one at a time, and one that waits holds it (build 77, the words cut together: E 0x1a,
 * P1 0x441, its program not begun). macOS cuts P1 long before a sleep, at runtime.
 * Build 79: their cores' stop bits (flag 4) first, by this core: they are gone before the late step in which each sets its
 * own, and a core without one runs as soon as its cluster is on again (P1 on r268, by hand: the Mac froze).
 * After a timeout the next word is cut all the same, its program behind one still at work, 20 ms at most. Both words
 * read target 0, so no later step touches either block; the entry's last stage
 * says where the two engines stand (apple_s2ram_tell_at), and the way back judges each cluster by its own engine.
 */
static void apple_s2ram_others_off(void)
{
	unsigned int own = MPIDR_AFFINITY_LEVEL(read_cpuid_mpidr(), 1), k = APPLE_S2RAM_CLU_CPU, cpu;

	if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
		for_each_cpu(cpu, &apple_cpus_parked)
			if (apple_s2ram_clu_in(cpu) && MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1) != own)
				writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start);
	apple_s2ram_tell_clusters();
	while (k--) {
		void __iomem *w = apple_s2ram_clu + 4 * k;
		u64 end = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 50;

		if (k == own || !(apple_s2ram_clu_mask & BIT(k)) || !(readl(w) & APPLE_PMGR_CLU_STATE))
			continue;
		apple_s2ram_clu_down = true;
		writel(readl(w) & ~APPLE_PMGR_CLU_STATE, w);
		while (readl(w + APPLE_S2RAM_CLU_ENG) != APPLE_S2RAM_CLU_ENG_DOWN) {
			if (read_sysreg(cntvct_el0) > end) {
				apple_s2ram_tell_bad = true;
				break;
			}
		}
	}
	apple_s2ram_tell_at = apple_s2ram_eng_place(readl(apple_s2ram_clu + APPLE_S2RAM_CLU_ENG)) << 3 |
			      apple_s2ram_eng_place(readl(apple_s2ram_clu + APPLE_S2RAM_CLU_ENG + 8));
}

static void apple_s2ram_clusters_off(void)
{
	unsigned int i;

	if ((apple_s2ram_b46 & S2RAM_B46_TELL) && !apple_s2ram_order())
		apple_s2ram_tell_clusters();

	/* b81 1: E's and P1's words, cut already, are written again as they read, as macOS does */
	for (i = 0; i < APPLE_S2RAM_CLU_CPU; i++) {
		u32 v = readl(apple_s2ram_clu + 4 * i);

		if (!(apple_s2ram_clu_mask & BIT(i)))
			continue;
		writel(v & ~APPLE_PMGR_CLU_STATE, apple_s2ram_clu + 4 * i);
	}
	apple_s2ram_clu_down = true;
}

/*
 * The display down after its driver stopped the DCP (IOP 0x201, RUN off; appledrm.s2r_stop): DISP_CPU's
 * retention off, then DISP_FE, DISP_CPU and DISP_SYS off, children first, as the pmgr driver's genpd does
 * (pmgr-pwrstate.c), and DISP_INT's cluster target 0, waiting for its busy bit (quiesce row 8). macOS's RTBuddy
 * powers the DCP's domains off the same way (DCP.md); the always-on PMP report keeps genpd from it here.
 * Addresses from the ADT (s2r-coprocessors.md, PMGR.md).
 */
bool apple_s2ram_disp_stopped;
EXPORT_SYMBOL_GPL(apple_s2ram_disp_stopped);
#define APPLE_S2RAM_DISP_RET_PA		0x292290a1cULL	/* DISP_CPU's pwrgate word; +0x24 its memory groups */
#define APPLE_S2RAM_DISP_INT		4		/* DISP_INT's soc-clusters physical ID */
#define APPLE_S2RAM_DISP_EXT		5		/* DISP_EXT's (b65: CLU3-5 as Aurora's commit) */
static const u64 apple_s2ram_disp_ps[] = { 0x292280298, 0x2922802a0, 0x292280200 };	/* FE, CPU, SYS */
static void __iomem *apple_s2ram_disp_psm[ARRAY_SIZE(apple_s2ram_disp_ps)];
static void __iomem *apple_s2ram_disp_ret;
static u32 apple_s2ram_disp_seen[ARRAY_SIZE(apple_s2ram_disp_ps) + 1];

static u32 apple_s2ram_wait(void __iomem *r, u32 mask, u32 val)
{
	u64 t = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 100;
	u32 v;

	while (v = readl(r), (v & mask) != val && read_sysreg(cntvct_el0) < t)
		cpu_relax();
	return v;
}

/* b81 128: DISP_INT's word goes with apple_s2ram_aurw_clu()'s, right after the CPU clusters' */
static bool apple_s2ram_disp_int_late(void)
{
	return apple_s2ram_b81_on(S2RAM_B81_DISP_INT) && (apple_s2ram_b46 & S2RAM_B46_AURW) &&
	       (apple_s2ram & S2RAM_MACOS_ORDER);
}

static void apple_s2ram_disp_off(void)
{
	unsigned int i;
	u32 v;

	writel(readl(apple_s2ram_disp_ret) | GENMASK(1, 0), apple_s2ram_disp_ret);
	writel(readl(apple_s2ram_disp_ret + 0x24) & ~GENMASK(1, 0), apple_s2ram_disp_ret + 0x24);
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_disp_ps); i++) {
		v = readl(apple_s2ram_disp_psm[i]);
		writel(v & ~(BIT(28) | GENMASK(9, 8) | GENMASK(3, 0)), apple_s2ram_disp_psm[i]);
		apple_s2ram_disp_seen[i] = apple_s2ram_wait(apple_s2ram_disp_psm[i], GENMASK(7, 4), 0);
	}
	if (apple_s2ram_disp_int_late())
		return;
	v = readl(apple_s2ram_clu + 4 * APPLE_S2RAM_DISP_INT);
	writel(v & ~APPLE_PMGR_CLU_STATE, apple_s2ram_clu + 4 * APPLE_S2RAM_DISP_INT);
	apple_s2ram_disp_seen[i] = apple_s2ram_wait(apple_s2ram_clu + 4 * APPLE_S2RAM_DISP_INT,
						    APPLE_PMGR_CLU_STATE | APPLE_PMGR_CLU_BUSY, 0);
}

/*
 * The AP wake sources: AOP global + 0x400c to 0x402c is a disable mask, all 0 under Linux (every source
 * enabled). macOS writes valid & ~enabled, the ADT's 22 ap-wake-sources enabled
 * (AppleT6031PMGR::setAPWakeupSources, rda AppleT6031PMGR_272 0xfffffe0009f87ec8; s2r-blockers.md); the RTC's
 * path, NUB.SPMI0, stays enabled. Bus 0xa0004000 in the ADT's pmgr reg.
 */
#define APPLE_S2RAM_WAKE_PA	0x2a0004000ULL
static const u32 apple_s2ram_wake_mask[9] = {
	0x9fff5fff, 0xfd0fb7ff, 0xffffffff, 0xfffdefff, 0xfff00fff, 0xffffefff, 0xffffffff, 0xffffffff, 0x3fff,
};
static void __iomem *apple_s2ram_wake;
static u32 apple_s2ram_wake_saved[9];
/*
 * Build 97: the sources that are up, nine words at + 0x4030 beside the masks, read only, as macOS reads them for its wake
 * reason (AppleT6031PMGR::getAPWakeupSources, rda AppleT6031PMGR_273 0xfffffe0009fb550c). Their numbers and names are the
 * ADT's ap-wake-sources. Read at ->enter and first thing at the wake: that the lines are levels, so that one
 * that is up at the commit ends the sleep at once, is inferred. macOS counts on it: nothing looks at them on its way down
 * (IOCPUSleepKernel, KC_PMGR_273 0xfffffe000c660234, drops what each action returns).
 */
static const struct {
	u16 bit;
	const char *name;
} apple_s2ram_wake_lines[] = {
	{ 13, "AOP.GPIO.IRQ4" }, { 15, "AOP.GPIO.IRQ6" }, { 29, "AOP.OutboxNotEmpty" }, { 30, "AOP.CPUWakeupAP" },
	{ 43, "NUB.WakeupAP" }, { 46, "NUB.GPIO.IRQ2" }, { 52, "NUB.APWatchdog" }, { 53, "NUB.APWakeupTime" },
	{ 54, "NUB.SPMI0Sw0IRQ" }, { 55, "NUB.SPMI0Sw1IRQ" }, { 57, "NUB.SPMI0Sw3IRQ (the PMU: the alarm)" },
	{ 108, "SMC.CPUWakeupAP" }, { 113, "SMC.OutboxNotEmpty" },
	{ 140, "ATC0.PMGRCIOWakeup" }, { 141, "ATC1.PMGRCIOWakeup" }, { 142, "ATC2.PMGRCIOWakeup" },
	{ 143, "ATC3.PMGRCIOWakeup" }, { 144, "ATC0.PMGRUSBWakeup" }, { 145, "ATC1.PMGRUSBWakeup" },
	{ 146, "ATC2.PMGRUSBWakeup" }, { 147, "ATC3.PMGRUSBWakeup" },
	{ 172, "MTP.DOCK.CHANNELS.AP0.IRQ (a key, the touchpad)" },
};
enum { APPLE_S2RAM_AT_ENTER, APPLE_S2RAM_AT_COMMIT, APPLE_S2RAM_AT_WAKE, APPLE_S2RAM_LOOKS };
static u32 apple_s2ram_wake_seen[APPLE_S2RAM_LOOKS][9];
static bool apple_s2ram_wake_set, apple_s2ram_aic_set;
bool apple_aic_s2r_mask(bool mask);
/* irq-apple-aic: its whole state around a real sleep, whichever flags mask it before */
int apple_aic_s2r_alloc(void);
void apple_aic_s2r_save(void);
int apple_aic_s2r_restore(void);

static void apple_s2ram_wake_mask_set(bool on)
{
	unsigned int i;

	if (on) {
		for (i = 0; i < 9; i++) {
			apple_s2ram_wake_saved[i] = readl(apple_s2ram_wake + 0xc + 4 * i);
			writel(apple_s2ram_wake_mask[i], apple_s2ram_wake + 0xc + 4 * i);
		}
		apple_s2ram_wake_set = true;
		apple_s2ram_aic_set = apple_aic_s2r_mask(true);
	} else {
		if (apple_s2ram_aic_set)
			apple_aic_s2r_mask(false);
		if (apple_s2ram_wake_set)
			for (i = 0; i < 9; i++)
				writel(apple_s2ram_wake_saved[i], apple_s2ram_wake + 0xc + 4 * i);
		apple_s2ram_wake_set = false;
	}
}

static void apple_s2ram_wake_look(unsigned int when)
{
	unsigned int i;

	for (i = 0; apple_s2ram_wake && i < 9; i++)
		apple_s2ram_wake_seen[when][i] = readl(apple_s2ram_wake + 0x30 + 4 * i);
}

static void apple_s2ram_wake_print(unsigned int when, const char *what)
{
	static char buf[256];
	unsigned int bit, i, n = 0;

	buf[0] = 0;
	for (bit = 0; bit < 9 * 32; bit++) {
		if (!(apple_s2ram_wake_seen[when][bit / 32] & ~apple_s2ram_wake_mask[bit / 32] & BIT(bit % 32)))
			continue;
		for (i = 0; i < ARRAY_SIZE(apple_s2ram_wake_lines); i++)
			if (apple_s2ram_wake_lines[i].bit == bit)
				break;
		if (i < ARRAY_SIZE(apple_s2ram_wake_lines))
			n += scnprintf(buf + n, sizeof(buf) - n, "%s%s", n ? ", " : "", apple_s2ram_wake_lines[i].name);
		else
			n += scnprintf(buf + n, sizeof(buf) - n, "%s%u", n ? ", " : "", bit);
	}
	pr_info("apple_s2ram: %s: %s\n", what, n ? buf : "none");
}

/*
 * The memory cache: AppleH15MemCacheController::mccEnableCacheMode(false) (rda AppleH15MCD
 * 0xfffffe0009846c64) writes 0 to +0x1c1c00 of each AMCC, then _mccWaitForWaysPwrOn (0xfffffe0009846618)
 * polls each plane's +0x1c04 until its data ways (bits 13:9) and tag ways (bits 8:4) read the target: 0
 * off, 12 on, after a write of 1. Six AMCCs at CPU 0x2_2000_0000 + n * 0x200_0000, four planes each,
 * 0x40000 apart (the ADT's plane-count-per-amcc). Mapped non-posted: posted writes to the AMCCs hung a
 * boot (mcc.c).
 */
#define APPLE_S2RAM_AMCC_PA	0x220000000ULL
#define APPLE_S2RAM_AMCCS	6
#define APPLE_S2RAM_AMCC_PLANES	4
#define AMCC_CACHE_MODE		0x1c1c00
#define AMCC_PLANE_WAYS(p)	((p) * 0x40000 + 0x1c04)
static void __iomem *apple_s2ram_amcc[APPLE_S2RAM_AMCCS];

/*
 * Build 48 (b46 16): MCC Quiesce 89000's counter stop after the memory cache off (AppleH15MCD_272 callPlatformFunction
 * 0xfffffe000970b144, _mccSampleAllPerfCounters; s2rmem.md rows 4-7): each AMCC's +0x158000 (bits 15:0, AMCC 5's
 * 11:0) and each plane's +0x24000 (3:0; AMCC 4's plane 0 1:0), then each AMCC's +0x158800 (3:0) and each plane's
 * +0x24800 (bit 0; AMCC 4's planes 0-1), cleared; put back if the WFIs return. Linux's apple-mcc enables the second
 * bank at boot and stops it only for a firmware suspend, which this is not.
 */
#define AMCC_CTR_G0		0x158000
#define AMCC_CTR_G1		0x158800
#define AMCC_PLANE_CTR0(p)	((p) * 0x40000 + 0x24000)
#define AMCC_PLANE_CTR1(p)	((p) * 0x40000 + 0x24800)
#define APPLE_S2RAM_MCC_CTRS	(2 * APPLE_S2RAM_AMCCS * (1 + APPLE_S2RAM_AMCC_PLANES))
static u64 apple_s2ram_mcc_ctr_old[APPLE_S2RAM_MCC_CTRS];
static bool apple_s2ram_mcc_ctr_set;
static unsigned int apple_s2ram_mcc_ctr_on;	/* words that had a bit of their mask set */

static void apple_s2ram_mcc_ctr_one(unsigned int i, void __iomem *r, u64 mask, bool restore)
{
	if (restore) {
		writeq(apple_s2ram_mcc_ctr_old[i], r);
		return;
	}
	apple_s2ram_mcc_ctr_old[i] = readq(r);
	if (apple_s2ram_mcc_ctr_old[i] & mask)
		apple_s2ram_mcc_ctr_on++;
	writeq(apple_s2ram_mcc_ctr_old[i] & ~mask, r);
}

static void apple_s2ram_mcc_counters(bool restore)
{
	unsigned int n, p, i = 0;

	if (!restore)
		apple_s2ram_mcc_ctr_on = 0;
	for (n = 0; n < APPLE_S2RAM_AMCCS; n++)
		apple_s2ram_mcc_ctr_one(i++, apple_s2ram_amcc[n] + AMCC_CTR_G0, n < 5 ? 0xffff : 0xfff, restore);
	for (n = 0; n < 5; n++)
		for (p = 0; p < (n < 4 ? APPLE_S2RAM_AMCC_PLANES : 1); p++)
			apple_s2ram_mcc_ctr_one(i++, apple_s2ram_amcc[n] + AMCC_PLANE_CTR0(p), n < 4 ? 0xf : 0x3,
						restore);
	for (n = 0; n < APPLE_S2RAM_AMCCS; n++)
		apple_s2ram_mcc_ctr_one(i++, apple_s2ram_amcc[n] + AMCC_CTR_G1, 0xf, restore);
	for (n = 0; n < 5; n++)
		for (p = 0; p < (n < 4 ? APPLE_S2RAM_AMCC_PLANES : 2); p++)
			apple_s2ram_mcc_ctr_one(i++, apple_s2ram_amcc[n] + AMCC_PLANE_CTR1(p), 0x1, restore);
	apple_s2ram_mcc_ctr_set = !restore;
}

/*
 * Build 48 (b46 32): quiesceACC's rows 12-14 for each CPU cluster k (E, P0, P1), as AppleT6031PMGR's (s2rmem.md):
 * its DVFS slot in the PTD's SOC-DEV-DVFS table (+0x11080 + 8 k) at bit 61, no demand (Linux's floor writes 0 at its
 * suspend); the ACC's energy accumulators off (+0xE48080 &= ~0xA800000000000000) and its throttlers 0xC, 0xB and 1
 * off (bit 63 of +0xE40250, +0xE40270, +0xE48400, +0xE48408). Under r252 the accumulators read 0xA8 in the top
 * byte, every throttler's bit 63 set and the slots 0. Put back if the WFIs return.
 */
#define APPLE_S2RAM_DVFS_SLOT		0x11080
#define APPLE_S2RAM_DVFS_NODEMAND	BIT_ULL(61)
#define APPLE_S2RAM_ACC_PA(k)		(0x210e40000ULL + 0x1000000ULL * (k))
#define APPLE_S2RAM_ACCS		3
static const u32 apple_s2ram_acc_off[] = { 0x8080, 0x250, 0x270, 0x8400, 0x8408 };
static const u64 apple_s2ram_acc_mask[] = { 0xA800000000000000ULL, BIT_ULL(63), BIT_ULL(63), BIT_ULL(63), BIT_ULL(63) };
static void __iomem *apple_s2ram_acc[APPLE_S2RAM_ACCS];
static u64 apple_s2ram_acc_old[APPLE_S2RAM_ACCS][ARRAY_SIZE(apple_s2ram_acc_off)];
static u8 apple_s2ram_acc_have;		/* build 79: a bit each cluster whose words were saved in this entry */
static u64 apple_s2ram_dvfs_old[APPLE_S2RAM_ACCS];
static bool apple_s2ram_acc_set;

/* the DVFS slots live in the PTD, the PMP's: written before its domain goes off (step 1), put back only while it is on */
static bool apple_s2ram_dvfs_set;

static void apple_s2ram_dvfs_nodemand(bool restore)
{
	unsigned int k;

	for (k = 0; k < APPLE_S2RAM_ACCS; k++) {
		void __iomem *slot = apple_s2ram_ptd + APPLE_S2RAM_DVFS_SLOT + 8 * k;

		if (restore) {
			writeq(apple_s2ram_dvfs_old[k], slot);
		} else {
			apple_s2ram_dvfs_old[k] = readq(slot);
			writeq(APPLE_S2RAM_DVFS_NODEMAND, slot);
		}
	}
	apple_s2ram_dvfs_set = !restore;
}

/* b81 32: macOS's second round over the slots, with the fourth, +0x110a0; that one is not put back (nothing returns) */
static void apple_s2ram_dvfs_slots(void)
{
	static const u32 slot[] = { 0, 8, 0x10, 0x20 };
	unsigned int i, n;

	for (n = 0; n < 2; n++)
		for (i = 0; i < ARRAY_SIZE(slot); i++)
			writeq(APPLE_S2RAM_DVFS_NODEMAND, apple_s2ram_ptd + APPLE_S2RAM_DVFS_SLOT + slot[i]);
}

/*
 * b46 8192 (build 62): the rest of 27.2's quiesceACC for each cluster, in its order around the CPM words
 * (work/scratch/agents/s2r-dvfm.md; rda AppleT6031PMGR_272): the cluster's DVFM window (ADT pmgr reg[6], reg[15], reg[26])
 * gets its sleep p-state, E 1, P0 2, P1 2 (setPerfState 0xfffffe0009f89318: CMD +0x20 = (CMD & ~0x1f) | PS | SET, BUSY
 * waited before and after), its perf counters' control +0x660 &= ~0x1f (enableCPUPerfCounters 0xfffffe0009f8987c), then
 * after the CPM words APSC off (enableAPSC 0xfffffe0009f88418: CMD |= bit 23, then bit 7 waited clear). Read under r256:
 * CMD 0x00400106 (E), 0x00400115 (P0, P1), CTL 0. If the WFIs return, APSC on with the saved p-state set again, CTL
 * back. Each wait bounded at 400 us; the misses are marked (0x1a6).
 */
#define APPLE_S2RAM_DVFM_PA(k)		(0x210e20000ULL + 0x1000000ULL * (k))
#define APPLE_S2RAM_DVFM_CMD		0x20
#define APPLE_S2RAM_DVFM_CTL		0x660
#define APPLE_S2RAM_DVFM_BUSY		BIT_ULL(31)
#define APPLE_S2RAM_DVFM_SET		BIT_ULL(25)
#define APPLE_S2RAM_DVFM_APSC_OFF	BIT_ULL(23)
#define APPLE_S2RAM_DVFM_APSC_ACT	BIT_ULL(7)
static const u64 apple_s2ram_dvfm_ps[APPLE_S2RAM_ACCS] = { 1, 2, 2 };
static void __iomem *apple_s2ram_dvfm[APPLE_S2RAM_ACCS];
static u64 apple_s2ram_dvfm_old[APPLE_S2RAM_ACCS][2];
static u64 apple_s2ram_dvfm_after[APPLE_S2RAM_ACCS];
static u32 apple_s2ram_dvfm_missed;	/* bit 4k + n: cluster k's wait n (0 busy before, 1 busy after, 2 APSC, 3 restore) */
static bool apple_s2ram_dvfm_set;
static u8 apple_s2ram_dvfm_have;	/* build 80: a bit each cluster whose two words were saved in this entry */

static void apple_s2ram_dvfm_wait(unsigned int k, unsigned int n, u64 bit)
{
	void __iomem *r = apple_s2ram_dvfm[k] + APPLE_S2RAM_DVFM_CMD;
	unsigned int i;

	for (i = 0; i < 400 && (readq(r) & bit); i++)
		udelay(1);
	if (readq(r) & bit)
		apple_s2ram_dvfm_missed |= BIT(4 * k + n);
}

static void apple_s2ram_dvfm_down(unsigned int k)
{
	void __iomem *cmd = apple_s2ram_dvfm[k] + APPLE_S2RAM_DVFM_CMD, *ctl = apple_s2ram_dvfm[k] + APPLE_S2RAM_DVFM_CTL;
	u64 v = readq(cmd);

	apple_s2ram_dvfm_old[k][0] = v;
	apple_s2ram_dvfm_old[k][1] = readq(ctl);
	apple_s2ram_dvfm_have |= BIT(k);
	if ((v & 0x1f) != apple_s2ram_dvfm_ps[k]) {
		apple_s2ram_dvfm_wait(k, 0, APPLE_S2RAM_DVFM_BUSY);
		writeq((readq(cmd) & ~0x1fULL) | apple_s2ram_dvfm_ps[k] | APPLE_S2RAM_DVFM_SET, cmd);
		apple_s2ram_dvfm_wait(k, 1, APPLE_S2RAM_DVFM_BUSY);
	}
	writeq(apple_s2ram_dvfm_old[k][1] & ~0x1fULL, ctl);
}

static void apple_s2ram_dvfm_apsc_off(unsigned int k)
{
	void __iomem *cmd = apple_s2ram_dvfm[k] + APPLE_S2RAM_DVFM_CMD;

	writeq(readq(cmd) | APPLE_S2RAM_DVFM_APSC_OFF, cmd);
	apple_s2ram_dvfm_wait(k, 2, APPLE_S2RAM_DVFM_APSC_ACT);
	apple_s2ram_dvfm_after[k] = readq(cmd);
}

static void apple_s2ram_dvfm_back(unsigned int k)
{
	void __iomem *cmd = apple_s2ram_dvfm[k] + APPLE_S2RAM_DVFM_CMD;

	/* build 80: off before quiesceACC's step, it was not saved: nothing of an earlier entry's, or 0, goes back */
	if (!(apple_s2ram_dvfm_have & BIT(k)))
		return;
	writeq((apple_s2ram_dvfm_old[k][0] & ~(APPLE_S2RAM_DVFM_APSC_OFF | APPLE_S2RAM_DVFM_BUSY)) | APPLE_S2RAM_DVFM_SET, cmd);
	apple_s2ram_dvfm_wait(k, 3, APPLE_S2RAM_DVFM_BUSY);
	writeq(apple_s2ram_dvfm_old[k][1], apple_s2ram_dvfm[k] + APPLE_S2RAM_DVFM_CTL);
}

/*
 * Build 79: the clusters' words and their ACCs' before the first one goes. Build 77 takes E and P1 down before the steps
 * that saved them: apple_s2ram_clusters_off() then kept "off" as the state to go back to, and quiesceACC's step nothing.
 */
static void apple_s2ram_clu_save(void)
{
	unsigned int k, i;

	for (k = 0; k < APPLE_S2RAM_CLU_CPU; k++) {
		apple_s2ram_clu_saved[k] = readl(apple_s2ram_clu + 4 * k);
		if (!apple_s2ram_acc[k] || !(apple_s2ram_clu_saved[k] & APPLE_PMGR_CLU_STATE))
			continue;
		for (i = 0; i < ARRAY_SIZE(apple_s2ram_acc_off); i++)
			apple_s2ram_acc_old[k][i] = readq(apple_s2ram_acc[k] + apple_s2ram_acc_off[i]);
		apple_s2ram_acc_have |= BIT(k);
	}
}

/* its power went since the entry: the engine's up program has written its block, no core of it has run */
static bool apple_s2ram_clu_new(unsigned int k)
{
	return apple_s2ram_slept || (apple_s2ram_clu_lost & BIT(k));
}

/*
 * Build 79: what a cluster's up program (iBoot's 0x30, 0x32, 0x34, as loaded in the NUB's SRAM) does not bring back. It
 * writes every cluster word of iBoot's tunable lists (27.3: 174 of E's, 287 of P0's and of P1's), none of a core's. A P
 * core's (HID13, HID16, HID26 were lost with P1 off on r268; EHID7, EHID9, EHID10 of an E core) are init_cpu()'s in
 * m1n1, which each core passes on its way back. Not through the cores' windows from here, as before build 94: E's first
 * core runs as soon as its cluster is on, and #1043's took an SError with EHID0's address in its window. What is left:
 * ACC +0xe440f8, 1 from m1n1 at boot, lost too, which macOS writes at every wake (AppleT6031PMGR::restoreACC
 * 0xfffffe0009fb4678).
 */
#define APPLE_S2RAM_ACC_40F8		0x40f8

/* A cluster other than the boot core's: its block and its cores' answer only while it is on, its engine done */
static bool apple_s2ram_clu_on(unsigned int k)
{
	u32 v = readl(apple_s2ram_clu + 4 * k);

	return (v & APPLE_PMGR_CLU_STATE) == APPLE_PMGR_CLU_STATE && !(v & APPLE_PMGR_CLU_BUSY) &&
	       apple_s2ram_eng_place(readl(apple_s2ram_clu + APPLE_S2RAM_CLU_ENG + 4 * k)) == 1;
}

static void apple_s2ram_tuning_back(void)
{
	unsigned int own = MPIDR_AFFINITY_LEVEL(read_cpuid_mpidr(), 1), k, clu = 0;

	for (k = 0; k < APPLE_S2RAM_ACCS; k++) {
		if (!apple_s2ram_clu_new(k) || !(apple_s2ram_acc_have & BIT(k)) || (k != own && !apple_s2ram_clu_on(k)))
			continue;
		clu |= (readq(apple_s2ram_acc[k] + APPLE_S2RAM_ACC_40F8) == 1) << (4 * k);
		writeq(1, apple_s2ram_acc[k] + APPLE_S2RAM_ACC_40F8);
	}
	pr_info("apple_s2ram: b79: the tuning: ACC +0x440f8 was still set in %#x\n", clu);
}

static void apple_s2ram_quiesce_acc(bool restore, u8 clusters)
{
	unsigned int own = MPIDR_AFFINITY_LEVEL(read_cpuid_mpidr(), 1);
	bool dvfm = restore ? apple_s2ram_dvfm_set :
			      (apple_s2ram_b46 & S2RAM_B46_DVFM) || apple_s2ram_b81_on(S2RAM_B81_ACC);
	unsigned int k, i;

	/* every cluster's window mapped, or none written (the last one's alone left E's and P0's unchecked) */
	for (k = 0; k < APPLE_S2RAM_ACCS && dvfm && !restore; k++)
		dvfm = !!apple_s2ram_dvfm[k];

	for (k = 0; k < APPLE_S2RAM_ACCS; k++) {
		if (!(clusters & BIT(k)))
			continue;
		/* build 77: a cluster that is off does not answer; b81 1: one whose word is cut had its step */
		if (!restore && apple_s2ram_clu && !(readl(apple_s2ram_clu + 4 * k) & APPLE_PMGR_CLU_STATE))
			continue;
		/* build 79: nor one that did not come back, and what was not saved is not written */
		if (restore && (!(apple_s2ram_acc_have & BIT(k)) || (k != own && !apple_s2ram_clu_on(k))))
			continue;
		/* build 79: a new one is at the engine's p-state, APSC on: cpufreq sets the next */
		if (dvfm && !(restore && apple_s2ram_clu_new(k)))
			restore ? apple_s2ram_dvfm_back(k) : apple_s2ram_dvfm_down(k);
		for (i = 0; i < ARRAY_SIZE(apple_s2ram_acc_off); i++) {
			void __iomem *r = apple_s2ram_acc[k] + apple_s2ram_acc_off[i];

			if (restore) {
				writeq(apple_s2ram_acc_old[k][i], r);
			} else {
				apple_s2ram_acc_old[k][i] = readq(r);
				writeq(apple_s2ram_acc_old[k][i] & ~apple_s2ram_acc_mask[i], r);
			}
		}
		if (dvfm && !restore)
			apple_s2ram_dvfm_apsc_off(k);
	}
	apple_s2ram_acc_set = !restore;
	apple_s2ram_dvfm_set = dvfm && !restore;
}

/* b81 1: the parked cores of these clusters into apple_s2ram_order_last(); false when one did not answer in 10 ms */
static bool apple_s2ram_order_cores(u8 clusters)
{
	u64 end = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 100;
	unsigned int cpu;
	bool all;

	for_each_cpu(cpu, &apple_cpus_parked)
		if (clusters & BIT(MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1)))
			apple_cpu_ipi(cpu);
	do {
		all = true;
		for_each_cpu(cpu, &apple_cpus_parked)
			if ((clusters & BIT(MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1))) &&
			    !cpumask_test_cpu(cpu, &apple_cpus_late_deep))
				all = false;
	} while (!all && read_sysreg(cntvct_el0) < end);
	return all;
}

/*
 * b81 1: E's cores held, its ACC quiesced, its word cut; the other cores held, then the same for P1, 0.92 ms after E.
 * E's program holds the clusters' one engine at bit 10 (place 2) until its cores go, after the timer; P1's and P0's
 * words are cut behind it and wait their turn (place 2 too), then all three run, P1's last (apple_s2ram_eobs).
 * The boot core is P0's, as on every M3 Max. Nothing returns: a core or an engine that is not where it should be is only
 * reported, in the entry's last stage.
 */
static void apple_s2ram_order_cut(bool ptd)
{
	bool acc = (apple_s2ram_b46 & S2RAM_B46_ACC) && apple_s2ram_acc[APPLE_S2RAM_ACCS - 1], all = true;
	u64 f = read_sysreg(cntfrq_el0), t = 0;
	unsigned int k;

	WRITE_ONCE(apple_s2ram_late_go, true);
	dsb(ish);
	apple_s2ram_clu_down = true;
	for (k = 0; k < APPLE_S2RAM_CLU_CPU; k += 2) {
		void __iomem *w = apple_s2ram_clu + 4 * k;

		all &= apple_s2ram_order_cores(k ? BIT(1) | BIT(2) : BIT(0));
		if (k && ptd)	/* what is left is P0's (11); P1's (12) goes */
			writeq(BIT_ULL(11), apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
		if (acc)
			apple_s2ram_quiesce_acc(false, BIT(k));
		while (k && read_sysreg(cntvct_el0) - t < f * 92 / 100000)
			cpu_relax();
		writel(readl(w) & ~APPLE_PMGR_CLU_STATE, w);
		t = read_sysreg(cntvct_el0);
	}
	udelay(100);
	apple_s2ram_tell_at = apple_s2ram_eng_place(readl(apple_s2ram_clu + APPLE_S2RAM_CLU_ENG)) << 3 |
			      apple_s2ram_eng_place(readl(apple_s2ram_clu + APPLE_S2RAM_CLU_ENG + 8));
	if (!all)
		apple_s2ram_tell_at = 0x3f;
	apple_s2ram_tell_bad = apple_s2ram_tell_at != (2 << 3 | 2);
}

/*
 * [tr] build 48: what the AON engine's +0x44 bit 2 waits for (s2rmem.md, s2rsoc.md), read by the observer at the end
 * of its awake watch, the engine waiting: the words of the PMGR's SoC power-state block (PMGR_SOC_PWR_STATE_TRANS, ADT
 * pmgr reg[42], 0x4000 bytes, no 27.2 AP caller; r252 at rest +0 0x10, +4 0x5, +8 0x3f3f007, +0xc 0x201, +0x3ff8 and
 * +0x3ffc 1) and of the AON engine's (+0..+0x13c, +0x500) that differ from ->begin's, mark 0x310 and 0x311: arg2 the
 * count | the first's offset << 16 | its value << 32, arg3 the second's offset | its value << 32; and the SoC's power
 * states still on (the DT's pwrstates in pmgr, pmgr_cio and pmgr_mini, actual state not 0), marks 0x312 and 0x313:
 * arg2 the count | three entries << 16, 32, 48, arg3 four more, each its window << 14 | offset >> 2.
 */
#define APPLE_S2RAM_SPS_PA	0x2928f0000ULL
#define APPLE_S2RAM_SPS_WORDS	(0x4000 / 4)
#define APPLE_S2RAM_AON_PA	0x2a02d0000ULL
#define APPLE_S2RAM_AON_WORDS	(0x140 / 4 + 1)	/* +0..+0x13c, then +0x500 */
static void __iomem *apple_s2ram_sps, *apple_s2ram_aon;
static u32 apple_s2ram_sps_rest[APPLE_S2RAM_SPS_WORDS], apple_s2ram_aon_rest[APPLE_S2RAM_AON_WORDS];
static bool apple_s2ram_rest_have;
static const struct { u64 pa; u32 sz; } apple_s2ram_psw_win[] = {
	{ 0x292280000ULL, 0xc000 }, { 0x292818000ULL, 0x4000 }, { 0x2a0280000ULL, 0x4000 },
};
static void __iomem *apple_s2ram_psw_map[ARRAY_SIZE(apple_s2ram_psw_win)];
#define APPLE_S2RAM_PSW_MAX	320
static u16 apple_s2ram_psw[APPLE_S2RAM_PSW_MAX];
static unsigned int apple_s2ram_npsw;

static u32 apple_s2ram_aon_off(unsigned int i)
{
	return i < APPLE_S2RAM_AON_WORDS - 1 ? 4 * i : 0x500;
}

/* ->begin: the two blocks at rest */
static void apple_s2ram_rest_read(void)
{
	unsigned int i;

	apple_s2ram_rest_have = apple_s2ram_sps && apple_s2ram_aon;
	if (!apple_s2ram_rest_have)
		return;
	for (i = 0; i < APPLE_S2RAM_SPS_WORDS; i++)
		apple_s2ram_sps_rest[i] = readl(apple_s2ram_sps + 4 * i);
	for (i = 0; i < APPLE_S2RAM_AON_WORDS; i++)
		apple_s2ram_aon_rest[i] = readl(apple_s2ram_aon + apple_s2ram_aon_off(i));
}

static void apple_s2ram_socd_mark(u64 step, u64 a2, u64 a3);

/* the engine still at its first wait: past bit 2 it powers the SoC's side, the PMGR windows among it, off */
static bool apple_s2ram_engine_waits(void)
{
	return apple_s2ram_aon && !(readl(apple_s2ram_aon + 0x44) & BIT(2));
}

static void apple_s2ram_diff_mark(u64 step, void __iomem *base, const u32 *rest, unsigned int n,
				  u32 (*off)(unsigned int))
{
	unsigned int i, c = 0;
	u64 d[2] = { 0, 0 };

	for (i = 0; i < n; i++) {
		u32 o = off ? off(i) : 4 * i, v;

		/* cut short, the count's bit 15 set, if the engine moves on meanwhile */
		if (!(i & 0xff) && !apple_s2ram_engine_waits()) {
			c |= 0x8000;
			break;
		}
		v = readl(base + o);
		if (v == rest[i])
			continue;
		if (c < 2)
			d[c] = o | (u64)v << 32;
		c++;
	}
	apple_s2ram_socd_mark(step, min(c, 0xffffU) | (d[0] & 0xffff) << 16 | (d[0] >> 32) << 32, d[1]);
}

static void apple_s2ram_obs_waits(void)
{
	unsigned int i, c = 0;
	u64 on[5] = { 0, 0, 0, 0, 0 };

	if (apple_s2ram_rest_have) {
		apple_s2ram_diff_mark(0x310, apple_s2ram_sps, apple_s2ram_sps_rest, APPLE_S2RAM_SPS_WORDS, NULL);
		apple_s2ram_diff_mark(0x311, apple_s2ram_aon, apple_s2ram_aon_rest, APPLE_S2RAM_AON_WORDS,
				      apple_s2ram_aon_off);
	}
	if (!apple_s2ram_engine_waits())
		return;
	for (i = 0; i < apple_s2ram_npsw; i++) {
		unsigned int w = apple_s2ram_psw[i] >> 14;

		if (!(readl(apple_s2ram_psw_map[w] + 4 * (apple_s2ram_psw[i] & 0x3fff)) & 0xf0))
			continue;
		on[i / 64] |= BIT_ULL(i % 64);
		c++;
	}
	/* bit i the i-th pwrstate in window, then offset order (socd-read.sh sorts /proc/device-tree's the same) */
	apple_s2ram_socd_mark(0x312, on[0], on[1]);
	apple_s2ram_socd_mark(0x313, on[2], on[3]);
	apple_s2ram_socd_mark(0x314, on[4], apple_s2ram_npsw | (u64)c << 16);
}

static int apple_s2ram_psw_cmp(const void *a, const void *b)
{
	return *(const u16 *)a - *(const u16 *)b;
}

/* the DT's pwrstates in the three windows, as window << 14 | offset >> 2, sorted */
static void __init apple_s2ram_psw_init(void)
{
	struct device_node *np;
	unsigned int w;

	for (w = 0; w < ARRAY_SIZE(apple_s2ram_psw_win); w++)
		apple_s2ram_psw_map[w] = ioremap_np(apple_s2ram_psw_win[w].pa, apple_s2ram_psw_win[w].sz);
	for_each_compatible_node(np, NULL, "apple,t8103-pmgr-pwrstate") {
		struct device_node *pp = of_get_parent(np);
		struct resource r;
		u32 off;
		int err = !pp || of_address_to_resource(pp, 0, &r) || of_property_read_u32_index(np, "reg", 0, &off);

		of_node_put(pp);
		if (err || apple_s2ram_npsw == APPLE_S2RAM_PSW_MAX)
			continue;
		for (w = 0; w < ARRAY_SIZE(apple_s2ram_psw_win); w++)
			if (apple_s2ram_psw_map[w] && r.start == apple_s2ram_psw_win[w].pa &&
			    off < apple_s2ram_psw_win[w].sz) {
				apple_s2ram_psw[apple_s2ram_npsw++] = w << 14 | off >> 2;
				break;
			}
	}
	sort(apple_s2ram_psw, apple_s2ram_npsw, sizeof(*apple_s2ram_psw), apple_s2ram_psw_cmp, NULL);
}

/*
 * b81 2097152: the memory controllers' and the DCS's error enables. Words, masks and order: AppleH15MCD_273,
 * AppleH15PlatformErrorHandler::callPlatformFunction 0xfffffe000973444c: _amccEnableErrors 0xfffffe0009733b10,
 * amccEnableEFLErrors 0xfffffe0009736568 and writePoisonEnable 0xfffffe000973645c (all controllers each), then
 * _dcsEnableErrors 0xfffffe0009733c58. A mask is what the driver clears: its table's set and clear halves, and bits 8
 * and 9 for the tables without planes (_amccGenerateEnableMaskforInputTable 0xfffffe0009735c00). A mask of all ones is
 * a word macOS writes 0. The IOAs' words are left out (one that is missing does not answer), and every status word.
 * On the way back macOS sets the same bits (Active); here each word is put back as it was.
 */
#define APPLE_S2RAM_ERR_SZ	0x840000
#define APPLE_S2RAM_ERR_WORDS	93	/* a controller: 8 + 24, 4, 1, 2 * (15 + 13) */
static void __iomem *apple_s2ram_err[APPLE_S2RAM_AMCCS];
static u32 apple_s2ram_err_was[APPLE_S2RAM_AMCCS * APPLE_S2RAM_ERR_WORDS];
static unsigned int apple_s2ram_err_n, apple_s2ram_err_live, apple_s2ram_err_bad, apple_s2ram_err_back;
static bool apple_s2ram_err_set;

static void apple_s2ram_err_one(unsigned int n, u32 off, u32 mask, bool on)
{
	void __iomem *w = apple_s2ram_err[n] + off;
	u32 *was;

	if (apple_s2ram_err_n >= ARRAY_SIZE(apple_s2ram_err_was))
		return;
	was = &apple_s2ram_err_was[apple_s2ram_err_n++];
	if (on) {
		if (readl(w) != *was) {
			writel(*was, w);
			apple_s2ram_err_back++;
		}
		return;
	}
	*was = readl(w);
	apple_s2ram_err_live += !!(*was & mask);
	writel(*was & ~mask, w);
	apple_s2ram_err_bad += !!(readl(w) & mask);
}

static void apple_s2ram_errs(bool on)
{
	static const u32 np[] = { 0x1ffff, 0x3f7f, 0xf030f, 0x3ff }, pl[] = { 0xf7bffdff, 0x7f00, 0x10001 };
	/* mcu: the second channel's word is 4 further; spll: the first channel's alone */
	static const struct { u32 off, mask; bool mcu, spll; } dcs[] = {
		{ 0x2007a0, 0x6c0000, true }, { 0x260010, 0x1111, false, true }, { 0x20db10, ~0U }, { 0x20db14, ~0U },
		{ 0x20db18, ~0U }, { 0x20db1c, ~0U }, { 0x20db20, ~0U }, { 0x20db28, 0xff }, { 0x20db2c, 0xff },
		{ 0x20db00, 1 }, { 0x218080, 1 }, { 0x220080, 1 }, { 0x260088, 1, false, true }, { 0x20db24, ~0U },
		{ 0x200044, 1 },
	};
	unsigned int n, p, i, c;

	apple_s2ram_err_n = 0;
	if (!on)
		apple_s2ram_err_live = apple_s2ram_err_bad = apple_s2ram_err_back = 0;
	for (n = 0; n < APPLE_S2RAM_AMCCS; n++) {
		for (i = 0; i < ARRAY_SIZE(np); i++) {
			apple_s2ram_err_one(n, 0x155000 + 8 * i, np[i], on);
			apple_s2ram_err_one(n, 0x156000 + 8 * i, ~0U, on);
		}
		for (p = 0; p < 4; p++)
			for (i = 0; i < ARRAY_SIZE(pl); i++) {
				apple_s2ram_err_one(n, 0x40000 * p + 0x21000 + 8 * i, pl[i], on);
				apple_s2ram_err_one(n, 0x40000 * p + 0x22000 + 8 * i, ~0U, on);
			}
	}
	for (n = 0; n < APPLE_S2RAM_AMCCS; n++) {
		apple_s2ram_err_one(n, 0x155008, 0x380, on);
		apple_s2ram_err_one(n, 0x156008, ~0U, on);
		apple_s2ram_err_one(n, 0x155020, ~0U, on);
		apple_s2ram_err_one(n, 0x156020, ~0U, on);
	}
	for (n = 0; n < APPLE_S2RAM_AMCCS; n++)
		apple_s2ram_err_one(n, 0x100344, ~0U, on);
	for (n = 0; n < APPLE_S2RAM_AMCCS; n++)
		for (c = 0; c < 4; c++)
			for (i = 0; i < ARRAY_SIZE(dcs); i++)
				if (!(c & 1) || !dcs[i].spll)
					apple_s2ram_err_one(n, 0x400000 * (c >> 1) + 0x200000 * (c & 1) + dcs[i].off +
							    (dcs[i].mcu ? 4 * (c & 1) : 0), dcs[i].mask, on);
	apple_s2ram_err_set = !on;
}

static int apple_s2ram_err_map(void)
{
	unsigned int n;

	for (n = 0; n < APPLE_S2RAM_AMCCS; n++) {
		if (!apple_s2ram_err[n])
			apple_s2ram_err[n] = ioremap_np(APPLE_S2RAM_AMCC_PA + n * 0x2000000ULL, APPLE_S2RAM_ERR_SZ);
		if (!apple_s2ram_err[n])
			return -ENOMEM;
	}
	return 0;
}

static u32 apple_s2ram_slc_seen[2];	/* plane 0 of AMCC 0's ways word after the off and after the on */
static int apple_s2ram_slc_ret = 1;	/* 1 not tried, 0 off and back, -ETIMEDOUT */

static int apple_s2ram_slc_set(bool on, u32 *seen)
{
	u32 want = on ? 12 : 0, v = 0;
	unsigned int n, p;
	u64 t;

	for (n = 0; n < APPLE_S2RAM_AMCCS; n++)
		writel(on, apple_s2ram_amcc[n] + AMCC_CACHE_MODE);
	t = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 10;
	for (n = 0; n < APPLE_S2RAM_AMCCS; n++) {
		for (p = 0; p < APPLE_S2RAM_AMCC_PLANES; p++) {
			do {
				v = readl(apple_s2ram_amcc[n] + AMCC_PLANE_WAYS(p));
				if (((v >> 9) & 0x1f) == want && ((v >> 4) & 0x1f) == want)
					break;
				if (read_sysreg(cntvct_el0) > t) {
					*seen = v;
					return -ETIMEDOUT;
				}
				cpu_relax();
			} while (1);
			if (!n && !p)
				*seen = v;
		}
	}
	return 0;
}

/*
 * Build 79: one cluster at a time, its engine done before the next word, as on the way down (build 78): each up program
 * too starts by putting NUB_FABRIC on and waiting for it with no timeout, and ends by leaving it to gate itself.
 * Build 80: an engine still on its way down first ends (20 ms at most; the boot core's own cannot while this core runs).
 * One that does not has its cluster counted as lost: it may go off at any time, and an IPI does not start a core in reset.
 * After a timeout, there or on the way up, the next cluster's word is written all the same, with two engines at work. For
 * the clusters that follow, their engine may then hang as well: apple_s2ram_clu_on() decides for each alone whether its
 * block is touched, and the line below names each that is not on, whose cores then do not come up.
 */
static void apple_s2ram_cluster_on(unsigned int k, bool own)
{
	void __iomem *w = apple_s2ram_clu + 4 * k;
	u64 f = read_sysreg(cntfrq_el0), end = read_sysreg(cntvct_el0) + f / 50;
	u32 v, was = apple_s2ram_clu_saved[k] & APPLE_PMGR_CLU_STATE;
	u8 at;

	if (!(apple_s2ram_clu_mask & BIT(k)) || !was)
		return;
	do {
		at = apple_s2ram_eng_place(readl(w + APPLE_S2RAM_CLU_ENG));
	} while (!own && at > 1 && read_sysreg(cntvct_el0) < end);
	if (!at || (!own && at > 1))
		apple_s2ram_clu_lost |= BIT(k);
	end = read_sysreg(cntvct_el0) + f / 10;
	v = readl(w);
	if ((v & APPLE_PMGR_CLU_STATE) != was)
		writel((v & ~APPLE_PMGR_CLU_STATE) | was, w);
	while (!apple_s2ram_clu_on(k) && read_sysreg(cntvct_el0) < end)
		cpu_relax();
	/* powered up from nothing: bit 5 written back once it reads set (iBoot's program 7: 0xf, bit 5, 0x2f) */
	v = readl(w);
	if (apple_s2ram_clu_new(k) && (v & APPLE_PMGR_CLU_STATE) && (v & BIT(5)))
		writel(v, w);
	if (!apple_s2ram_clu_on(k))
		pr_err("apple_s2ram: b79: cluster %u: its word %#x, its engine's %#x\n", k, readl(w),
		       readl(w + APPLE_S2RAM_CLU_ENG));
}

static void apple_s2ram_clusters_on(void)
{
	unsigned int own = MPIDR_AFFINITY_LEVEL(read_cpuid_mpidr(), 1), k;

	if (!apple_s2ram_clu || (!apple_s2ram_clu_down && !apple_s2ram_slept))
		return;
	apple_s2ram_cluster_on(own, true);
	for (k = 0; k < APPLE_S2RAM_CLU_CPU; k++)
		if (k != own)
			apple_s2ram_cluster_on(k, false);
	apple_s2ram_clu_down = false;
}
/* [tr] bisecting a reset at about +12 s: 1 no WD1 in ->prepare and ->finish, 2 no deadline there */
static unsigned int apple_s2ram_dbg;
core_param(apple_s2ram_dbg, apple_s2ram_dbg, uint, 0644);

/* not after a real sleep: ->enter says why; WD1 alone is the later entries' way back */
static void apple_s2ram_deadline_arm(void)
{
	if (apple_s2ram_dl && apple_s2ram_deadline && !apple_s2ram_sleeps)
		writel(div_u64(read_sysreg(cntvct_el0), read_sysreg(cntfrq_el0)) + apple_s2ram_deadline,
		       apple_s2ram_dl);
}

#define APPLE_WDT_WD0_CTRL	0x0c
#define APPLE_WDT_WD1_CUR_TIME	0x10
#define APPLE_WDT_WD1_BITE_TIME	0x14
#define APPLE_WDT_WD1_CTRL	0x1c
#define APPLE_WDT_CTRL_RESET_EN	BIT(2)
/* [tr] WD1's seconds in an entry: past the AON engine's own timed waits (about 89 s) shows what it does then */
static unsigned int apple_s2ram_wdt_s = 60;
core_param(apple_s2ram_wdt_s, apple_s2ram_wdt_s, uint, 0644);
static void __iomem *apple_s2ram_wdt;
static unsigned long apple_s2ram_wdt_rate;

/* our bite time: odd, as no whole number of seconds is, so that a WD1 its driver or m1n1 has set tells itself apart */
static u32 apple_s2ram_wdt_bite(void)
{
	return min_t(u64, (u64)apple_s2ram_wdt_rate * apple_s2ram_wdt_s, U32_MAX) | 1;	/* 178 s at 24 MHz */
}

/*
 * [tr] Marks that outlive the SMC's reset (work/scratch/agents/s2r-tracepoint.md): XNU's SoC-debug entries in the
 * kernel's section of the SMC's push buffer, the ADT's /socd-trace-ram, which iBoot sets to the type-8 section of
 * the buffer at the SMC's LGDA (0x2_a5e7_9014, 0x39c bytes here; rda iBoot_272 sub_10071BE5A4C). The SMC copies the
 * push buffer into the PMU's SOCD container (0x8b00) when it resets the Mac (#811: 62 ms after its own record),
 * where it stays until macOS's next boot. Written as XNU writes it (socd_client_init, socd_client_trace and
 * PE_write_socd_client_buffer, rda PMGR_272 0xfffffe000bdb1544, 0xfffffe000bdb17e8, 0xfffffe000c614268): mapped
 * non-posted, aligned 32-bit stores only, never read. The header, 11 words: version 2, the boot's u64 ns, a 16-byte
 * ID (XNU's kernel UUID; here "Linux apple_s2ra"), 16 bytes zero. Entry n at 0x2c + 0x2c * n: u64 ns, u32 debugid,
 * u64 arg0..arg3. Ours: XNU's debugid 0x061f0009 (a platform action's start; 0x061f000a in the observer's slot),
 * arg0 the step, arg1 CNTVCT, arg2 and arg3 a value each:
 *   0x00-0xff    apple_s2ram_mark()'s PMU boot-stage values (the SEP, the PMP, the DART): ps_sep, CLU0
 *   0x101-0x10c  the boot core's last step n (apple_s2ram_down()), 0x10d its WFIs, 0x10e back from them (arg2 the
 *                WFIs, arg3 those that lost their registers); ps_sep, CLU0
 *   0x180-0x185  ->begin, ->prepare, ->enter before and after cpu_suspend() (arg2 its return), ->finish, ->end
 *   0x190-0x193  the SMC told (macsmc): slpw, WKTP (arg2 the result), slpa or slps about to go, AP power 0x201
 *                sent (arg2 the result)
 *   0x200-0x204  the observer: waiting, the last step reached it (arg2 the step), a new bit (arg2 its byte, arg3
 *                AON +0x120 | +0x44 << 32), its report (arg2 its byte), its park; 0x2fe and 0x2ff its heartbeat
 *                while waiting and watching, every 100 ms in the last slot (arg2 its byte | the step << 8)
 *   0x210, 0x218 build 44's observer at the end of its awake watch (apple_s2ram_look_mark()); 0x211, 0x219 the moment it
 *                saw the engine move on with it awake; 0x220 | i, 0x228 | i after its sleep i; in the last slot 0x2fc its
 *                watch (arg2 cores on, arg3 +0x44) and 0x2fd a sleep (arg2 i; arg3 0 about to sleep, 1 awake again)
 *   0x1a5        build 59: what ended the boot core's first and last WFI (arg2, arg3: apple_s2ram_fiqsrc())
 *   0x1a6        build 62: the clusters' DVFM CMD after APSC off (E | P0 << 32, P1 | the missed waits << 32)
 *   0x212        build 59: what ended the observer's dozes' first WFIs (arg2 dozes 0 | 1 << 32, arg3 2 | 3 << 32)
 *   0x400 | n    dbg 16's device n of the resume
 * The other slots are a ring from 0 at ->begin; the reader sorts by time. dbg 128: no SOCD marks (the control).
 */
static void __iomem *apple_s2ram_socd_base;
static unsigned int apple_s2ram_socd_n;	/* entries; the last is the observer's heartbeat */
static atomic_t apple_s2ram_socd_i;
static u32 apple_s2ram_socd_hdr[11];
#define APPLE_S2RAM_SOCD_SZ	0x2c
#define APPLE_S2RAM_SOCD_START	0x061f0009
#define APPLE_S2RAM_SOCD_END	0x061f000a

static bool apple_s2ram_socd_on(void)
{
	return apple_s2ram_socd_base && apple_s2ram_entering && !(apple_s2ram_dbg & 128);
}

static void apple_s2ram_socd_put(unsigned int slot, u32 id, u64 step, u64 a2, u64 a3)
{
	u64 t = read_sysreg(cntvct_el0);
	u64 ns = mul_u64_u32_div(t, NSEC_PER_SEC, (u32)read_sysreg(cntfrq_el0));
	const u32 w[11] = {
		lower_32_bits(ns), upper_32_bits(ns), id, lower_32_bits(step), upper_32_bits(step),
		lower_32_bits(t), upper_32_bits(t), lower_32_bits(a2), upper_32_bits(a2),
		lower_32_bits(a3), upper_32_bits(a3),
	};
	void __iomem *p = apple_s2ram_socd_base + APPLE_S2RAM_SOCD_SZ * (slot + 1);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(w); i++)
		writel_relaxed(w[i], p + 4 * i);
	dsb(sy);	/* at the SMC before the step goes on */
}

static void apple_s2ram_socd_mark(u64 step, u64 a2, u64 a3)
{
	if (apple_s2ram_socd_on())
		apple_s2ram_socd_put(((unsigned int)atomic_inc_return(&apple_s2ram_socd_i) - 1) %
				     (apple_s2ram_socd_n - 1), APPLE_S2RAM_SOCD_START, step, a2, a3);
}

/* The observer's heartbeat: the last slot, written over */
static void apple_s2ram_socd_beat(u64 step, u64 a2, u64 a3)
{
	if (apple_s2ram_socd_on())
		apple_s2ram_socd_put(apple_s2ram_socd_n - 1, APPLE_S2RAM_SOCD_END, step, a2, a3);
}

/* ->begin: the header again (as XNU's at boot) and the ring from slot 0 */
static void apple_s2ram_socd_begin(void)
{
	unsigned int i;

	if (!apple_s2ram_socd_on())
		return;
	atomic_set(&apple_s2ram_socd_i, 0);
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_socd_hdr); i++)
		writel_relaxed(apple_s2ram_socd_hdr[i], apple_s2ram_socd_base + 4 * i);
	dsb(sy);
}

/*
 * [tr] The observer (flag 16777216). What it reads, mapped at init: the boot core's PS (PCPU0_0), its cluster's CPM
 * (PCPM0), the AON engine's bracket (+0x114), step marker (+0x120) and first wait (+0x44), the master mini's
 * +0x4008. Its byte: bit 0 the boot core's actual state 0 seen, 1 PCPM0's, 2 +0x114 left 0x101 (the AON engine
 * ran), 3 +0x4008 bit 24 set (the first acknowledge), 4 +0x44 bit 2 set, 5 the marker past 4 (any value but 0
 * and 4), 6 the marker at 4 (the master's engine ran), 7 always 1. Written as the PMU's boot stage (SPMI target
 * 0xb, 0xf801, an extended write as spmi-apple-controller.c sends it, polled), which LLB copies to 0xf803 at the
 * next boot; then WD1 fires at once, as apple_wdt's restart does. Not parked, it reports as soon as it sees bit 4
 * (the engine past its first wait, which may go on to power off what WD1 needs). If the boot core's last step does
 * not reach the secondaries (late_go) within 20 s of its start, the byte is instead the step it reached (bit 7 clear).
 */
static const u64 apple_s2ram_obs_pa[] = {
	0x292800030, 0x292800098, 0x2a02d0114, 0x2a02d0120, 0x2a02d0044, 0x2a05c4008, 0x2a02d0118, 0x2a02d0040,
	/* build 57: the PS words of ps_gpio (pinctrl_ap's domain, PERST#'s pins) and its parent ps_sbr (pmgr1) */
	0x292800160, 0x292800110,
};
static void __iomem *apple_s2ram_obsm[ARRAY_SIZE(apple_s2ram_obs_pa)];
/* [tr] the boot core's last step, stage by stage (apple_s2ram_down()), for the observer */
static u32 apple_s2ram_step;
/* [tr] build 56: within a step, the access the boot core is about to make (PCIe: port << 8 | n,
 * apple_s2ram_pcie_down(); 0x200 | n apple_s2ram_pcie_park()), in the observer's heartbeat 0x2fe (arg2 bits 47:32):
 * a stalled access names itself; build 57: arg3 ps_gpio's PS word (31:0) and ps_sbr's (63:32) */
static u32 apple_s2ram_sub;
#define APPLE_S2RAM_SUB(n)	do {								\
		WRITE_ONCE(apple_s2ram_sub, (n));						\
		dsb(sy);									\
	} while (0)
#define APPLE_S2RAM_STEP(n)	do {								\
		WRITE_ONCE(apple_s2ram_step, (n));						\
		dsb(sy);									\
		apple_s2ram_socd_vals(0x100 | (n));	/* defined below, before the steps */	\
	} while (0)
static void __iomem *apple_s2ram_spmi;
static u32 apple_s2ram_pmu_ret;	/* [tr] the SPMI reply to S2RAM_PMU_HALT's write */
#define APPLE_S2RAM_SPMI_PA	0x2a1014000ULL

static u32 apple_s2ram_spmi_write(u8 sid, u16 reg, u8 val)
{
	/* build 91: CNTFRQ may not be back after a real sleep; no wait would let the next write flush this one */
	u64 end = read_sysreg(cntvct_el0) + max(read_sysreg(cntfrq_el0), 24000000UL) / 100;

	writel(BIT(0), apple_s2ram_spmi + 0xa4);	/* the FIFO flushed, as after a failure */
	writel(0x30 | sid << 8 | (u32)reg << 16 | BIT(15), apple_s2ram_spmi + 0x4);
	writel(val, apple_s2ram_spmi + 0x4);
	while ((readl(apple_s2ram_spmi) & BIT(24)) && read_sysreg(cntvct_el0) < end)
		cpu_relax();
	return readl(apple_s2ram_spmi + 0x8);
}

/* a byte: the reply word, then the data's */
static u8 apple_s2ram_spmi_read(u8 sid, u16 reg)
{
	u64 end = read_sysreg(cntvct_el0) + max(read_sysreg(cntfrq_el0), 24000000UL) / 100;
	u32 v = 0;
	unsigned int i;

	writel(BIT(0), apple_s2ram_spmi + 0xa4);
	writel(0x38 | sid << 8 | (u32)reg << 16 | BIT(15), apple_s2ram_spmi + 0x4);
	for (i = 0; i < 2; i++) {
		while ((readl(apple_s2ram_spmi) & BIT(24)) && read_sysreg(cntvct_el0) < end)
			cpu_relax();
		v = readl(apple_s2ram_spmi + 0x8);
	}
	return v;
}

/*
 * Build 97: the PMU's alarm, as rtc-macsmc sets it and macOS does (AppleDialogSPMIPMURTC::programRTCAlarm, rda
 * AppleSPMIPMU_273 0xfffffe0009e4b588): its event, then the second, the interrupt's mask, the control. The counter is 48
 * bits at 0x2002, 16 of them below the second (_readRTCUpcountTicks 0xfffffe0009e4b8d0, the ADT's info-rtc).
 */
#define APPLE_S2RAM_RTC_CTRL	0x2000
#define APPLE_S2RAM_RTC_MONITOR	BIT(0)
#define APPLE_S2RAM_RTC_EVENT	BIT(1)
#define APPLE_S2RAM_RTC_ENABLE	BIT(6)
#define APPLE_S2RAM_RTC_SECS	0x2004
#define APPLE_S2RAM_RTC_ALARM	0x2008
#define APPLE_S2RAM_RTC_MASK	0x200e
#define APPLE_S2RAM_RTC_IRQ	BIT(2)	/* the PMU's interrupt, in nub-spmi0's status word 0 (+0x60, its enable +0x20) */

/*
 * ->enter: the alarm rang and its driver has not had it. The PMU's interrupt with no alarm behind it, or no driver, is
 * acked: from here on nothing of the entry acks it, and it would end the sleep.
 */
static bool apple_s2ram_alarm_rang(void)
{
	if (!apple_s2ram_spmi || !(readl(apple_s2ram_spmi + 0x60) & APPLE_S2RAM_RTC_IRQ))
		return false;
	if ((readl(apple_s2ram_spmi + 0x20) & APPLE_S2RAM_RTC_IRQ) &&
	    (apple_s2ram_spmi_read(0xb, APPLE_S2RAM_RTC_CTRL) & APPLE_S2RAM_RTC_EVENT))
		return true;
	writel(APPLE_S2RAM_RTC_IRQ, apple_s2ram_spmi + 0x60);
	return false;
}

static u32 apple_s2ram_rtc_read(u16 reg)
{
	u32 v = 0, was;
	unsigned int i, tries = 0;

	do {	/* a byte at a time: again until two agree */
		was = v;
		for (i = 0, v = 0; i < 4; i++)
			v |= (u32)apple_s2ram_spmi_read(0xb, reg + i) << (8 * i);
	} while ((!tries || v != was) && ++tries < 5);
	return v;
}

static void apple_s2ram_alarm_set(u32 at, u8 mask, u8 ctrl)
{
	unsigned int i;

	if (apple_s2ram_spmi_read(0xb, APPLE_S2RAM_RTC_CTRL) & APPLE_S2RAM_RTC_EVENT)
		apple_s2ram_spmi_write(0xb, APPLE_S2RAM_RTC_CTRL, APPLE_S2RAM_RTC_EVENT);
	/* off while its second is written a byte at a time */
	apple_s2ram_spmi_write(0xb, APPLE_S2RAM_RTC_CTRL, APPLE_S2RAM_RTC_MONITOR);
	for (i = 0; i < 4; i++)
		apple_s2ram_spmi_write(0xb, APPLE_S2RAM_RTC_ALARM + i, at >> (8 * i));
	apple_s2ram_spmi_write(0xb, APPLE_S2RAM_RTC_MASK, mask);
	apple_s2ram_spmi_write(0xb, APPLE_S2RAM_RTC_CTRL, ctrl);
}

/*
 * An event of the SMC's was read by the last step itself, too late to give the entry up: the SMC sends each once, so
 * nothing would end the sleep for it. The alarm does, two seconds from now; the one that was set comes back at the wake.
 */
static struct {
	u32 at;
	u8 mask, ctrl;
	bool set;
} apple_s2ram_alarm_was;

static void apple_s2ram_alarm_soon(void)
{
	u32 now, at;
	u8 ctrl;

	if (!apple_s2ram_spmi || apple_s2ram_alarm_was.set)
		return;
	now = apple_s2ram_rtc_read(APPLE_S2RAM_RTC_SECS);
	at = apple_s2ram_rtc_read(APPLE_S2RAM_RTC_ALARM);
	ctrl = apple_s2ram_spmi_read(0xb, APPLE_S2RAM_RTC_CTRL);
	/* one that rang, or is about to, does it */
	if ((ctrl & APPLE_S2RAM_RTC_ENABLE) && ((ctrl & APPLE_S2RAM_RTC_EVENT) || at - now - 1 < 2))
		return;
	apple_s2ram_alarm_was.at = at;
	apple_s2ram_alarm_was.mask = apple_s2ram_spmi_read(0xb, APPLE_S2RAM_RTC_MASK);
	apple_s2ram_alarm_was.ctrl = ctrl & ~APPLE_S2RAM_RTC_EVENT;
	apple_s2ram_alarm_was.set = true;
	apple_s2ram_alarm_set(now + 2, 0, APPLE_S2RAM_RTC_MONITOR | APPLE_S2RAM_RTC_ENABLE);
}

static void apple_s2ram_alarm_back(void)
{
	u32 now;

	if (!apple_s2ram_alarm_was.set)
		return;
	apple_s2ram_alarm_was.set = false;
	now = apple_s2ram_rtc_read(APPLE_S2RAM_RTC_SECS);
	/* one whose second has passed meanwhile rings now: the PMU looks for the second itself */
	if ((apple_s2ram_alarm_was.ctrl & APPLE_S2RAM_RTC_ENABLE) && (s32)(apple_s2ram_alarm_was.at - now) < 2)
		apple_s2ram_alarm_set(now + 2, 0, APPLE_S2RAM_RTC_MONITOR | APPLE_S2RAM_RTC_ENABLE);
	else
		apple_s2ram_alarm_set(apple_s2ram_alarm_was.at, apple_s2ram_alarm_was.mask, apple_s2ram_alarm_was.ctrl);
	writel(APPLE_S2RAM_RTC_IRQ, apple_s2ram_spmi + 0x60);	/* ours, not its driver's */
	pr_info("apple_s2ram: b97: an event of the SMC's came in the last step: woken by an alarm of our own, the one before put back\n");
}

/*
 * b67 262144: the SPMI buses' pending interrupt statuses, which Linux leaves set where it masks them (every bus
 * read under Linux held some: nub-spmi0 +0x78, nub-spmi1 three words, nub-spmi-a0 four), acked after the commit
 * as Aurora's T6031 post_timer does (sleep-t6031.h, 55c3e0b382a3): nub-spmi0, nub-spmi1 and nub-spmi-a0, and
 * nub-spmi-a1, which Linux drives. Words 0-7 (+0x60) and the notify word (+0x80) are write-1-to-clear.
 * Build 97: but for the PMU's own interrupt on nub-spmi0, the alarm: acked in the entry, it was no wake any more, and
 * at the wake it is rtc-macsmc's. ->enter has acked a stale one.
 */
#define APPLE_S2RAM_SPMI_BUSES	4
static const u64 apple_s2ram_spmi_bus_pa[APPLE_S2RAM_SPMI_BUSES] = {
	APPLE_S2RAM_SPMI_PA, 0x2a1054000ULL, 0x2a1188000ULL, 0x2a1198000ULL,
};
static void __iomem *apple_s2ram_spmi_bus[APPLE_S2RAM_SPMI_BUSES];
/* [tr] mark 0x1a9: a2 the statuses acked, a bit each, bus i's words 0-8 at bits 9i..9i+8, and nub-spmi0's
 * notify enable before: 40 its bit 0, 41 its bit 25, 42 any other; a3 nub-spmi0's word 6 and notify word before */
static u64 apple_s2ram_spmiack_seen[2];

static u64 apple_s2ram_spmi_ack_all(void __iomem *b, unsigned int bus)
{
	u64 seen = 0;
	unsigned int j;

	for (j = 0; j <= 8; j++) {
		u32 pend = readl(b + 0x60 + 4 * j);

		if (!bus && !j)
			pend &= ~APPLE_S2RAM_RTC_IRQ;
		if (!pend)
			continue;
		writel(pend, b + 0x60 + 4 * j);
		seen |= BIT_ULL(9 * bus + j);
	}
	return seen;
}

/*
 * b72 16777216: every SPMI bus quiet before the commit, as Aurora's passing M3 Max entry has them (linux#6131,
 * cb0df205ccdc): nub-spmi0's status 2 masked, nub-spmi-a0's and nub-spmi-a1's enables cut to the wake's, what was
 * pending acked, the notify enables at the sleep's 0x2000001. The buses of the 27.3 ADT; one whose power word reads
 * 0 is left alone. Its enables are put back at the wake.
 */
#define APPLE_S2RAM_SPMIQ_BUSES	10
#define APPLE_S2RAM_SPMIQ_AOP	8	/* the AOP's from here */
static const struct { u32 pa, ps; } apple_s2ram_spmiq_bus[APPLE_S2RAM_SPMIQ_BUSES] = {
	{ 0xa1014000 }, { 0xa1054000 }, { 0xa1188000 },			/* nub-spmi0, nub-spmi1, nub-spmi-a0 */
	{ 0xa1198000, 0x078 }, { 0xa11a8000, 0x080 },			/* nub-spmi-a1, -a2: their words in pmgr_mini */
	{ 0xa1094000, 0x0f0 }, { 0xa10d4000, 0x0f8 }, { 0xa1114000, 0x100 },	/* nub-spmi2-4 */
	{ 0xa8894000 }, { 0xa88d4000 },					/* aop-spmi0, aop-spmi1 */
};
static void __iomem *apple_s2ram_spmiq[APPLE_S2RAM_SPMIQ_BUSES];
static struct { u32 en, mask[3]; bool set; } apple_s2ram_spmiq_was[APPLE_S2RAM_SPMIQ_BUSES];

static void apple_s2ram_spmi_quiet(void __iomem *mini)
{
	static const u32 keep[3][3] = {
		[1] = { 0, 0x2820, 0x82000000 },	/* nub-spmi-a0 */
		[2] = { ~0U, ~0U, 0xa0 },		/* nub-spmi-a1 */
	};
	unsigned int i, j;

	for (i = 0; i < APPLE_S2RAM_SPMIQ_BUSES; i++) {
		void __iomem *b = apple_s2ram_spmiq[i];
		const u32 *k = i == 2 ? keep[1] : i == 3 ? keep[2] : NULL;

		apple_s2ram_spmiq_was[i].set = false;
		if (!b || (apple_s2ram_spmiq_bus[i].ps &&
			   (!mini || !(readl(mini + apple_s2ram_spmiq_bus[i].ps) & GENMASK(7, 4)))))
			continue;
		/* the AOP's two hang from its power words, which b46 2097152 has just taken off: a read would hang */
		if (i >= APPLE_S2RAM_SPMIQ_AOP && (apple_s2ram_b46 & S2RAM_B46_HALTPS) &&
		    !apple_s2ram_b81_on(S2RAM_B81_LEAVE))
			continue;
		apple_s2ram_spmiq_was[i].en = readl(b + 0x40);
		for (j = 0; j < 3; j++)
			apple_s2ram_spmiq_was[i].mask[j] = readl(b + 0x20 + 4 * j);
		apple_s2ram_spmiq_was[i].set = true;
		if (i == 0)
			writel(apple_s2ram_spmiq_was[i].mask[0] | BIT(2), b + 0x20);
		for (j = 0; k && j < 3; j++) {
			if (k[j] == ~0U)
				continue;
			writel(apple_s2ram_spmiq_was[i].mask[j] & k[j], b + 0x20 + 4 * j);
			writel(apple_s2ram_spmiq_was[i].mask[j] & ~k[j], b + 0x60 + 4 * j);
		}
		for (j = 0; j <= 8; j++) {
			u32 pend = readl(b + 0x60 + 4 * j);

			if (!i && !j)	/* an alarm that rang stays a wake */
				pend &= ~APPLE_S2RAM_RTC_IRQ;
			if (pend)
				writel(pend, b + 0x60 + 4 * j);
		}
	}
	for (i = 0; i < APPLE_S2RAM_SPMIQ_BUSES; i++)
		if (apple_s2ram_spmiq_was[i].set)
			writel(0x2000001, apple_s2ram_spmiq[i] + 0x40);
}

/*
 * b81 8: the buses macOS quiets as its SPMI drivers sleep, in its order: nub-spmi0, nub-spmi2, nub-spmi-a1, aop-spmi0,
 * nub-spmi3, nub-spmi-a0. The notify enable alone; saved for apple_s2ram_spmi_unquiet() with the masks as they are.
 */
static void apple_s2ram_spmi_notify(void __iomem *mini)
{
	static const u8 order[] = { 0, 5, 3, 8, 6, 2 };
	unsigned int n, j;

	for (n = 0; n < ARRAY_SIZE(order); n++) {
		unsigned int i = order[n];
		void __iomem *b = apple_s2ram_spmiq[i];

		if (!b || (apple_s2ram_spmiq_bus[i].ps &&
			   (!mini || !(readl(mini + apple_s2ram_spmiq_bus[i].ps) & GENMASK(7, 4)))))
			continue;
		apple_s2ram_spmiq_was[i].en = readl(b + 0x40);
		for (j = 0; j < 3; j++)
			apple_s2ram_spmiq_was[i].mask[j] = readl(b + 0x20 + 4 * j);
		/* the AOP's bus goes with its power words (b46 2097152): not put back */
		apple_s2ram_spmiq_was[i].set = i < APPLE_S2RAM_SPMIQ_AOP || !(apple_s2ram_b46 & S2RAM_B46_HALTPS) ||
					       apple_s2ram_b81_on(S2RAM_B81_LEAVE);
		writel(0x2000001, b + 0x40);
	}
}

static void apple_s2ram_spmi_unquiet(void __iomem *mini)
{
	unsigned int i, j;

	for (i = 0; i < APPLE_S2RAM_SPMIQ_BUSES; i++) {
		if (!apple_s2ram_spmiq_was[i].set)
			continue;
		/*
		 * build 85: after a real sleep only a bus whose word has a target: an access to one that is off hangs the
		 * core. The AOP's two have no word here and no user in Linux: left quiet.
		 */
		if (apple_s2ram_slept &&
		    (i >= APPLE_S2RAM_SPMIQ_AOP ||
		     (apple_s2ram_spmiq_bus[i].ps && (!mini || !(readl(mini + apple_s2ram_spmiq_bus[i].ps) & 0xf))))) {
			apple_s2ram_spmiq_was[i].set = false;
			continue;
		}
		for (j = 0; j < 3; j++)
			writel(apple_s2ram_spmiq_was[i].mask[j], apple_s2ram_spmiq[i] + 0x20 + 4 * j);
		writel(apple_s2ram_spmiq_was[i].en, apple_s2ram_spmiq[i] + 0x40);
		apple_s2ram_spmiq_was[i].set = false;
	}
}

/*
 * [tr] b46 524288 (build 68): with every cluster down no SOCD mark outlives the watchdog's reset, but the PMU's boot
 * stage does (0x42, the PMP's, read after every such entry): the boot core's last step writes it, polled, by the
 * observer's writer: 0x43 its start, 0x44 after the step-11 commit, 0x45 after b46 262144's acks, 0x46 its last
 * instruction before the EL1 drop. With 262144 the write's own statuses on nub-spmi0 are acked again after it.
 */
static bool apple_s2ram_stage_last;	/* b72 8388608: the entry's last stage is written, before the commit */

static void apple_s2ram_stage(u8 stage)
{
	if (!(apple_s2ram_b46 & S2RAM_B46_STAGES) || !apple_s2ram_spmi || !apple_s2ram_el1_due() ||
	    apple_s2ram_stage_last)
		return;
	apple_s2ram_spmi_write(0xb, 0xf801, stage);
	if (apple_s2ram_b46 & S2RAM_B46_SPMIACK)
		apple_s2ram_spmi_ack_all(apple_s2ram_spmi, 0);
}

/*
 * [tr] build 91: marks of a real wake from the memory cache's return (0x36) to ->wake (0x37), all polled:
 *  0x39 the wake mask off                   0x3a ->enter's end, after its prints
 *  0x3b the syscore resume done             0x3c interrupts on, what was pending taken
 *  0x3d the other cores are being started   0x3e all of them tried
 * and bytes at the end of the PMU's SOCD container, which no entry of its table reaches. They are this wake's from 0x39 on:
 *  0xa2f0, 0xa2f1 the CPU hotplug step that began last, and that ended last; 0xa2f2 its CPU (build 92; their numbers:
 *         /sys/devices/system/cpu/hotplug/states)
 *  0xa2f8, 0xa2f9 the cores that came back, a bit each (Linux's numbers)
 *  0xa2fa the first core that did not, as in 0xa2fe; 0 none
 *  0xa2fb 0x80 | 4 WD1 as m1n1's vector arms it | 2 CNTFRQ changed | 1 CNTVCT behind the entry's
 *  0xa2fc, 0xa2fd the last device whose resume callback began, any phase: its name's `sum -r`, low byte first
 *  0xa2fe a core's number, and in bits 7:4: 1 before its start pulse, 2 pulsed, 3 in m1n1's smp_secondary_entry(),
 *         4 leaving it for the pen, 5 in the kernel, 6 there too, after an exception in m1n1 (0xa2fa has the first such);
 *         B left in m1n1 by an exception; C or D m1n1 rebooted the Mac on it, after or before that entry; E nothing for
 *         100 ms
 * An exception in m1n1 on a core's way back ends in its wdt_reboot(): WD1's bite time at 0x100000, 44 ms. The boot core
 * sees that and sets WD1 back, so such a core is lost, not the Mac. Build 92: with m1n1's s2r-wake ce047cd49f9b there is no
 * reboot: it records the exception, clears an SError's cause and lets the core go on; the record is logged here.
 */
#define APPLE_S2RAM_WAKE_REG	0xa2f0
#define APPLE_S2RAM_SPMI_NOTIFY	0x40	/* the notify interrupt's enable, bit 0; its status at 0x80 */
#define APPLE_S2RAM_SPMI_NOTIFIED 0x80
struct mutex *apple_s2ram_spmi_lock;	/* the SPMI driver's, of nub-spmi0 */
EXPORT_SYMBOL_GPL(apple_s2ram_spmi_lock);
static u64 apple_s2ram_cnt_was;
static u32 apple_s2ram_frq_was;
static u8 apple_s2ram_wake_facts;
static u16 apple_s2ram_cores_back;
static bool apple_s2ram_core_bad;
static void apple_s2ram_wdt_rearm(void);
void apple_s2ram_hp_show(unsigned int cpu);	/* kernel/cpu.c */
static int apple_s2ram_core_in = -1, apple_s2ram_core_go = -1;

/* a real sleep's way back, until ->end */
bool apple_s2ram_waking(void)
{
	return apple_s2ram_slept && apple_s2ram_entering && apple_s2ram_spmi && (apple_s2ram_b46 & S2RAM_B46_STAGES);
}

/*
 * [tr] The devices of a real sleep's wake one after another, so that 0xa2fc names the last whose resume began. 0: in
 * parallel, as every other resume (with apple_s2ram_dbg 16 clear too, which makes the normal phase serial).
 */
static bool apple_s2ram_serial = true;
core_param(apple_s2ram_serial, apple_s2ram_serial, bool, 0644);

bool apple_s2ram_wake_serial(void)
{
	return READ_ONCE(apple_s2ram_serial) && apple_s2ram_waking();
}

/*
 * With interrupts on: the driver's lock, and its notify interrupt masked, or a write of ours would end a wait of its own.
 * With them off (one CPU runs, or this one dies) no lock.
 */
static u8 apple_s2ram_wake_xfer(u16 reg, u8 val, bool rd)
{
	struct mutex *lock = irqs_disabled() ? NULL : READ_ONCE(apple_s2ram_spmi_lock);
	u32 en;

	if (lock)
		mutex_lock(lock);
	en = readl(apple_s2ram_spmi + APPLE_S2RAM_SPMI_NOTIFY);
	writel(en & ~BIT(0), apple_s2ram_spmi + APPLE_S2RAM_SPMI_NOTIFY);
	if (rd)
		val = apple_s2ram_spmi_read(0xb, reg);
	else
		apple_s2ram_spmi_write(0xb, reg, val);
	writel(BIT(0), apple_s2ram_spmi + APPLE_S2RAM_SPMI_NOTIFIED);
	writel(en, apple_s2ram_spmi + APPLE_S2RAM_SPMI_NOTIFY);
	if (lock)
		mutex_unlock(lock);
	return val;
}

static void apple_s2ram_wake_put(u16 reg, u8 val)
{
	apple_s2ram_wake_xfer(reg, val, false);
}

/* the L2 cache's error status, address and information, of the cluster of the core that reads them (m1n1's cpu_regs.h) */
#define SYS_IMP_APL_L2C_ERR_STS	sys_reg(3, 3, 15, 8, 0)
#define SYS_IMP_APL_L2C_ERR_ADR	sys_reg(3, 3, 15, 9, 0)
#define SYS_IMP_APL_L2C_ERR_INF	sys_reg(3, 3, 15, 10, 0)
struct apple_s2ram_l2c { u64 sts, adr, inf; };
static struct apple_s2ram_l2c apple_s2ram_l2c[NR_CPUS];

static void apple_s2ram_l2c_read(struct apple_s2ram_l2c *l)
{
	l->sts = read_sysreg_s(SYS_IMP_APL_L2C_ERR_STS);
	l->adr = read_sysreg_s(SYS_IMP_APL_L2C_ERR_ADR);
	l->inf = read_sysreg_s(SYS_IMP_APL_L2C_ERR_INF);
}

static void apple_s2ram_l2c_print(unsigned int cpu)
{
	pr_info("apple_s2ram: [tr] CPU%u: L2C errors %#llx, at %#llx, %#llx\n", cpu, apple_s2ram_l2c[cpu].sts,
		apple_s2ram_l2c[cpu].adr, apple_s2ram_l2c[cpu].inf);
}

/*
 * [tr] build 91a: the wake's log and its first fatal exception, in the part of the PMU's SOCD container (0x8b00, 0x1800
 * bytes) that no entry of its table reaches: three at +0x14, a u16 start and a u16 length each, in words. ->prepare reads
 * the table and clears the part, or leaves it alone when an entry comes that far.
 *  0x9de0 the exception, 56 bytes (to build 91b 32), little endian: 0xd1, its kind (1 die(), 2 an SError, 3 a bad stack),
 *         the CPU, 0, the u32 ESR; the PC less _text, the LR less _text, FAR; the L2C's error status, address and
 *         information. And the stage 0x3f.
 *  0x9e20 to 0xa2ef the kernel's log from the entry's last step on, a ring: a 0 follows the last byte written. A line has
 *         its seconds to the millisecond; "apple_s2ram: " is left out.
 * Written at each mark, before each device's callback, by an oops or a panic once its text is in the log, and twice a
 * second for the first two minutes after ->end: a disk that does not come back leaves no other log.
 */
#define APPLE_S2RAM_KEEP_TABLE	0x8b14
#define APPLE_S2RAM_KEEP_DIE	0x9de0	/* the three entries in use reach 0x9dd4 */
#define APPLE_S2RAM_KEEP_LOG	0x9e20
#define APPLE_S2RAM_KEEP_END	APPLE_S2RAM_WAKE_REG
static bool apple_s2ram_keep;
static unsigned long apple_s2ram_keep_busy, apple_s2ram_died;
static u16 apple_s2ram_keep_at;
static struct kmsg_dump_iter apple_s2ram_keep_iter;
static unsigned int apple_s2ram_keep_late;	/* half seconds left after ->end */
static char *apple_s2ram_keep_match;	/* only the lines that hold one of its words (a comma between two) */
core_param(apple_s2ram_keep_match, apple_s2ram_keep_match, charp, 0644);

static bool apple_s2ram_keep_wanted(const char *line, size_t len)
{
	const char *w = apple_s2ram_keep_match;

	if (!w || !*w)
		return true;
	while (*w) {
		size_t n = strcspn(w, ","), i;

		for (i = 0; n && i + n <= len; i++)
			if (!memcmp(line + i, w, n))
				return true;
		w += n;
		w += *w == ',';
	}
	return false;
}

static void apple_s2ram_keep_prepare(void)
{
	unsigned int i, r;
	u8 t[12];

	apple_s2ram_keep = false;
	apple_s2ram_died = 0;
	apple_s2ram_keep_busy = 0;
	if (!apple_s2ram_spmi || !(apple_s2ram_b46 & S2RAM_B46_STAGES) || !apple_s2ram_el1_due())
		return;
	for (i = 0; i < sizeof(t); i++)
		t[i] = apple_s2ram_wake_xfer(APPLE_S2RAM_KEEP_TABLE + i, 0, true);
	for (i = 0; i < sizeof(t); i += 4) {
		unsigned int end = get_unaligned_le16(t + i) + get_unaligned_le16(t + i + 2);

		if (get_unaligned_le16(t + i + 2) && 4 * end > APPLE_S2RAM_KEEP_DIE - 0x8b00) {
			pr_info("apple_s2ram: [tr] the PMU's container is used to %#x (%12ph): no log kept there\n",
				4 * end, t);
			return;
		}
	}
	for (r = APPLE_S2RAM_KEEP_DIE; r < APPLE_S2RAM_KEEP_END; r++)
		apple_s2ram_wake_put(r, 0);
	apple_s2ram_keep_at = APPLE_S2RAM_KEEP_LOG;
	apple_s2ram_keep = true;
}

static void apple_s2ram_keep_byte(u8 c)
{
	apple_s2ram_wake_put(apple_s2ram_keep_at, c);
	if (++apple_s2ram_keep_at == APPLE_S2RAM_KEEP_END)
		apple_s2ram_keep_at = APPLE_S2RAM_KEEP_LOG;
}

/* force: from the oops' or the panic's path, whoever else was writing */
static void apple_s2ram_keep_log(bool force)
{
	static char line[256], last[32];
	size_t len;

	if (!apple_s2ram_keep || !(apple_s2ram_waking() || READ_ONCE(apple_s2ram_keep_late)))
		return;
	if (test_and_set_bit(0, &apple_s2ram_keep_busy) && !force)
		return;
	if (READ_ONCE(apple_s2ram_died) && !force)	/* the dying CPU's alone from here */
		return;
	while (kmsg_dump_get_line(&apple_s2ram_keep_iter, false, line, sizeof(line), &len)) {
		static const char * const not[] = { " audit: ", "[tr] ps ", "Detected PIPT", "Booted secondary processor",
						    " is up", "EXT4-fs", "systemd", "I/O error", "Buffer I/O" };
		size_t i = 0, from = 0, to = 0;

		/* userspace's audit, the power states' list, each core's usual lines, what a lost disk brings: no room */
		while (i < ARRAY_SIZE(not) && !strnstr(line, not[i], len))
			i++;
		if (i < ARRAY_SIZE(not))
			continue;
		if (!apple_s2ram_keep_wanted(line, len))
			continue;
		i = 0;
		/* "[   12.345678] " to "12.345 " */
		if (len && line[0] == '[') {
			for (from = 1; from < len && line[from] == ' '; from++)
				;
			for (to = from; to < len && line[to] != '.'; to++)
				;
			for (i = to; i < len && line[i] != ' '; i++)
				;
			to = min(to + 4, i);
		}
		/* as the line before it but for its end */
		if (len - i >= sizeof(last)) {
			if (!memcmp(line + i, last, sizeof(last)))
				continue;
			memcpy(last, line + i, sizeof(last));
		}
		for (; from < to; from++)
			apple_s2ram_keep_byte(line[from]);
		if (len - i > 14 && !memcmp(line + i, " apple_s2ram: ", 14)) {
			apple_s2ram_keep_byte(' ');
			i += 14;
		}
		for (; i < len; i++)
			if (line[i])
				apple_s2ram_keep_byte(line[i]);
	}
	apple_s2ram_wake_put(apple_s2ram_keep_at, 0);
	clear_bit(0, &apple_s2ram_keep_busy);
}

static void apple_s2ram_keep_later(struct work_struct *work);
static DECLARE_DELAYED_WORK(apple_s2ram_keep_work, apple_s2ram_keep_later);

static void apple_s2ram_keep_later(struct work_struct *work)
{
	apple_s2ram_keep_log(false);
	if (apple_s2ram_keep_late && --apple_s2ram_keep_late)
		schedule_delayed_work(&apple_s2ram_keep_work, HZ / 2);
}

static void apple_s2ram_keep_dump(struct kmsg_dumper *dumper, struct kmsg_dump_detail *detail)
{
	if (irqs_disabled())
		apple_s2ram_keep_log(true);
}

static struct kmsg_dumper apple_s2ram_keep_dumper = {
	.dump = apple_s2ram_keep_dump,
	.max_reason = KMSG_DUMP_OOPS,
};

/* die(), an SError, a bad stack: the first one's registers, before a lock or a print. Interrupts are off, or go off here. */
void apple_s2ram_die_note(struct pt_regs *regs, unsigned long esr, unsigned int kind)
{
	unsigned long flags;
	u64 far = read_sysreg(far_el1);
	u8 rec[56] = { 0xd1, kind, raw_smp_processor_id(), 0 };
	struct apple_s2ram_l2c l;
	unsigned int i;

	if (!apple_s2ram_waking() || test_and_set_bit(0, &apple_s2ram_died))
		return;
	put_unaligned_le32(esr, rec + 4);
	put_unaligned_le64(regs ? regs->pc - (u64)_text : 0, rec + 8);
	put_unaligned_le64(regs ? ptrauth_strip_kernel_insn_pac(regs->regs[30]) - (u64)_text : 0, rec + 16);
	put_unaligned_le64(far, rec + 24);
	apple_s2ram_l2c_read(&l);
	put_unaligned_le64(l.sts, rec + 32);
	put_unaligned_le64(l.adr, rec + 40);
	put_unaligned_le64(l.inf, rec + 48);
	local_irq_save(flags);
	apple_s2ram_wake_put(0xf801, 0x3f);
	for (i = 0; apple_s2ram_keep && i < sizeof(rec); i++)
		apple_s2ram_wake_put(APPLE_S2RAM_KEEP_DIE + i, rec[i]);
	local_irq_restore(flags);
}

/* m1n1's wdt_reboot() on another core: WD1 set back */
static bool apple_s2ram_wd1_taken(void)
{
	if (!apple_s2ram_wdt || readl(apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME) != 0x100000)
		return false;
	apple_s2ram_wdt_rearm();
	udelay(10);
	apple_s2ram_wdt_rearm();	/* its three writes may still have been on their way */
	pr_err("apple_s2ram: another core set WD1 as m1n1 reboots: set back\n");
	return true;
}

static void apple_s2ram_core_lost(u8 v)
{
	apple_s2ram_wake_put(0xa2fe, v);
	if (!apple_s2ram_core_bad)
		apple_s2ram_wake_put(0xa2fa, v);
	apple_s2ram_core_bad = true;
}

/* a core that is not through in 3 s: where it is, at most three times (cpu_up() waits without a limit once it is online) */
static unsigned int apple_s2ram_slow_cpu, apple_s2ram_slow_n;
static u8 apple_s2ram_clu_told;

static void apple_s2ram_slow(struct work_struct *work)
{
	unsigned int cpu = READ_ONCE(apple_s2ram_slow_cpu), k = MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1);

	if (!apple_s2ram_waking())
		return;
	pr_err("apple_s2ram: [tr] CPU%u not up after %u s: online %d, idle %d, cluster %u's word %#x, engine %#x\n", cpu,
	       3 * ++apple_s2ram_slow_n, cpu_online(cpu), idle_cpu(cpu), k,
	       apple_s2ram_clu ? readl(apple_s2ram_clu + 4 * k) : 0,
	       apple_s2ram_clu ? readl(apple_s2ram_clu + 4 * k + APPLE_S2RAM_CLU_ENG) : 0);
	apple_s2ram_hp_show(cpu);
	apple_s2ram_keep_log(false);
	if (cpu_online(cpu))
		trigger_single_cpu_backtrace(cpu);
	apple_s2ram_keep_log(false);
	if (apple_s2ram_slow_n < 3)
		schedule_delayed_work(to_delayed_work(work), 3 * HZ);
}
static DECLARE_DELAYED_WORK(apple_s2ram_slow_work, apple_s2ram_slow);

/* m1n1's slot of a core, from two words before cpu-release-addr: MPIDR, passes, target, four arguments, return value */
#define APPLE_S2RAM_SLOT_WORDS	8
static u64 *apple_s2ram_slots[NR_CPUS];
static u64 apple_s2ram_slot_was[NR_CPUS];
static cpumask_t apple_s2ram_exc_told, apple_s2ram_pulsed;

/* its passes, written with the MMU off */
static u64 apple_s2ram_core_flag(unsigned int cpu)
{
	u64 *slot = apple_s2ram_slots[cpu];

	if (!slot)
		return 0;
	dcache_inval_poc((unsigned long)(slot + 1), (unsigned long)(slot + 2));
	return READ_ONCE(slot[1]);
}

/* m1n1's record of the core's first exception there (s2r-wake ce047cd49f9b, struct smp_exc) */
#define APPLE_S2RAM_EXC_MAGIC	0x6d316e3165786331ULL
#define APPLE_S2RAM_EXC_WORDS	16
static u64 *apple_s2ram_exc_map(unsigned int cpu)
{
	u64 *slot = apple_s2ram_slots[cpu], *e, pa;

	if (!slot)
		return NULL;
	dcache_inval_poc((unsigned long)(slot + 7), (unsigned long)(slot + 8));
	pa = READ_ONCE(slot[7]);
	/* in m1n1's image, as the slot is */
	if (!pa || (pa & 63) || pa + SZ_16M < cpu_release_addr[cpu] || pa > cpu_release_addr[cpu] + SZ_16M)
		return NULL;
	e = memremap(pa, APPLE_S2RAM_EXC_WORDS * sizeof(*e), MEMREMAP_WB);
	if (!e)
		return NULL;
	dcache_inval_poc((unsigned long)e, (unsigned long)(e + APPLE_S2RAM_EXC_WORDS));
	if (READ_ONCE(e[0]) == APPLE_S2RAM_EXC_MAGIC)
		return e;
	memunmap(e);
	return NULL;
}

/* its kind, 0 none; logged once a wake */
static u64 apple_s2ram_core_exc(unsigned int cpu, bool print)
{
	u64 *e = apple_s2ram_exc_map(cpu), kind;

	if (!e)
		return 0;
	kind = e[2];
	if (print && !cpumask_test_and_set_cpu(cpu, &apple_s2ram_exc_told)) {
		pr_err("apple_s2ram: [tr] CPU%u: %llu exceptions in m1n1, the first %s %llu us ago: ESR %#llx, ELR m1n1+%#llx, LR m1n1+%#llx, FAR %#llx, SPSR %#llx%s\n",
		       cpu, e[1], (kind & 0xff) == 2 ? "an SError" : "synchronous",
		       div64_u64((read_sysreg(cntvct_el0) - e[14]) * 1000000,
				 max(read_sysreg(cntfrq_el0), 24000000UL)), e[3], e[4], e[7], e[5], e[6],
		       kind & BIT(8) ? "; it stays there" : "");
		pr_err("apple_s2ram: [tr] CPU%u: then L2C %#llx, at %#llx, %#llx; LSU %#llx, FED %#llx, MMU %#llx\n", cpu, e[8], e[9],
		       e[10], e[11], e[12], e[13]);
	}
	memunmap(e);
	return kind;
}

/* ->prepare: the slots mapped, the last wake's records gone */
static void apple_s2ram_slots_prepare(void)
{
	unsigned int cpu;
	u64 *e;

	cpumask_clear(&apple_s2ram_exc_told);
	cpumask_clear(&apple_s2ram_pulsed);
	cpumask_clear(&apple_cpus_came);
	for_each_possible_cpu(cpu) {
		if (!cpu || !cpu_release_addr[cpu])	/* CPU0 is the boot core */
			continue;
		if (!apple_s2ram_slots[cpu])
			apple_s2ram_slots[cpu] = memremap(cpu_release_addr[cpu] - 2 * sizeof(u64),
							  APPLE_S2RAM_SLOT_WORDS * sizeof(u64), MEMREMAP_WB);
		e = apple_s2ram_exc_map(cpu);
		if (e) {
			WRITE_ONCE(e[0], 0);
			dcache_clean_inval_poc((unsigned long)e, (unsigned long)(e + 1));
			memunmap(e);
		}
		apple_s2ram_slot_was[cpu] = apple_s2ram_core_flag(cpu);
	}
}

/* a core that went through m1n1, or took an exception there, with no pulse of ours; at: where the boot core is */
static void apple_s2ram_cores_look(const char *at)
{
	unsigned int cpu;
	u64 n;

	for_each_possible_cpu(cpu) {
		if (!apple_s2ram_slots[cpu] || cpumask_test_cpu(cpu, &apple_s2ram_pulsed))
			continue;
		n = apple_s2ram_core_flag(cpu) - apple_s2ram_slot_was[cpu];
		if (n) {
			pr_err("apple_s2ram: [tr] %s: CPU%u came by itself, %llu passes in m1n1\n", at, cpu, n);
			apple_s2ram_slot_was[cpu] += n;
			cpumask_set_cpu(cpu, &apple_cpus_came);
		}
		if (!cpumask_test_cpu(cpu, &apple_s2ram_exc_told) && apple_s2ram_core_exc(cpu, false)) {
			pr_err("apple_s2ram: [tr] %s: CPU%u, not started:\n", at, cpu);
			apple_s2ram_core_exc(cpu, true);
		}
	}
}

static void apple_s2ram_wake_stage(u8 stage)
{
	char at[8];
	unsigned int i;

	if (!apple_s2ram_waking())
		return;
	if (stage == 0x39) {
		apple_s2ram_cores_back = 0;
		apple_s2ram_core_bad = false;
		apple_s2ram_clu_told = 0;
		for (i = 0; i < 15; i++)
			apple_s2ram_wake_put(APPLE_S2RAM_WAKE_REG + i, i == 11 ? apple_s2ram_wake_facts : 0);
		apple_s2ram_l2c_read(&apple_s2ram_l2c[smp_processor_id()]);
		apple_s2ram_l2c_print(smp_processor_id());
	}
	if (stage == 0x3e)
		cancel_delayed_work(&apple_s2ram_slow_work);
	apple_s2ram_wake_put(0xf801, stage);
	if (apple_s2ram_wd1_taken())
		apple_s2ram_core_lost(0xdf);	/* a core that nothing here started */
	snprintf(at, sizeof(at), "%#x", stage);
	apple_s2ram_cores_look(at);
	apple_s2ram_keep_log(false);
}

static u64 apple_s2ram_core_was;

/* a cluster as its first core finds it: its word, its engine's, its DVFS command and status */
static void apple_s2ram_core_cluster(unsigned int cpu)
{
	unsigned int k = MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1);

	if ((apple_s2ram_clu_told & BIT(k)) || k >= APPLE_S2RAM_ACCS || !apple_s2ram_clu || !apple_s2ram_dvfm[k] || !apple_s2ram_clu_on(k))
		return;
	apple_s2ram_clu_told |= BIT(k);
	pr_info("apple_s2ram: [tr] cluster %u: word %#x, engine %#x, DVFS %#llx, status %#llx, ACC +0x440f8 %#llx\n", k,
		readl(apple_s2ram_clu + 4 * k), readl(apple_s2ram_clu + 4 * k + APPLE_S2RAM_CLU_ENG),
		readq(apple_s2ram_dvfm[k] + APPLE_S2RAM_DVFM_CMD), readq(apple_s2ram_dvfm[k] + 0x50),
		apple_s2ram_acc[k] ? readq(apple_s2ram_acc[k] + APPLE_S2RAM_ACC_40F8) : 0);
}

static bool apple_s2ram_polls;

/* before a core's pulse; an error leaves it down */
static int apple_s2ram_core_begin(unsigned int cpu)
{
	if (!apple_s2ram_waking())
		return 0;
	if (apple_s2ram_b81_on(S2RAM_B81_ALONE) ||
	    (apple_s2ram_b81_on(S2RAM_B81_OWN) &&
	     MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1) != MPIDR_AFFINITY_LEVEL(cpu_logical_map(0), 1)))
		return -ENODEV;
	if (apple_s2ram_wd1_taken())
		apple_s2ram_core_lost(0xdf);
	apple_s2ram_cores_look("before a pulse");
	cpumask_set_cpu(cpu, &apple_s2ram_pulsed);
	apple_s2ram_core_was = apple_s2ram_core_flag(cpu);
	WRITE_ONCE(apple_s2ram_core_in, -1);
	WRITE_ONCE(apple_s2ram_core_go, -1);
	apple_s2ram_core_cluster(cpu);
	apple_s2ram_keep_log(false);
	WRITE_ONCE(apple_s2ram_slow_cpu, cpu);
	apple_s2ram_slow_n = 0;
	mod_delayed_work(system_percpu_wq, &apple_s2ram_slow_work, 3 * HZ);
	apple_s2ram_wake_put(0xa2fe, 0x10 | (cpu & 0xf));
	return 0;
}

/* after its pulse and the pen's release: how far it comes */
static int apple_s2ram_core_watch(unsigned int cpu)
{
	u64 end = read_sysreg(cntvct_el0) + max(read_sysreg(cntfrq_el0), 24000000UL) / 10, passes = 0;
	unsigned int at, was = 2;
	u64 exc;
	int ret = 0;

	if (!apple_s2ram_waking())
		return 0;
	apple_s2ram_wake_put(0xa2fe, 0x20 | (cpu & 0xf));
	for (;;) {
		bool late = read_sysreg(cntvct_el0) >= end;

		passes = apple_s2ram_core_flag(cpu) - apple_s2ram_core_was;
		at = smp_load_acquire(&apple_s2ram_core_in) == cpu ? 5 : passes >= 2 ? 4 : passes ? 3 : 2;
		if (at > was) {
			apple_s2ram_wake_put(0xa2fe, at << 4 | (cpu & 0xf));
			was = at;
		}
		exc = apple_s2ram_core_exc(cpu, false);
		if (at == 5) {
			if (exc) {
				apple_s2ram_wake_put(0xa2fe, 0x60 | (cpu & 0xf));
				if (!apple_s2ram_core_bad)
					apple_s2ram_wake_put(0xa2fa, 0x60 | (cpu & 0xf));
				apple_s2ram_core_bad = true;
			}
			apple_s2ram_cores_back |= BIT(cpu & 0xf);
			apple_s2ram_wake_put(cpu & 8 ? 0xa2f9 : 0xa2f8, apple_s2ram_cores_back >> (cpu & 8));
			break;
		}
		if (apple_s2ram_wd1_taken()) {
			apple_s2ram_core_lost((passes ? 0xc0 : 0xd0) | (cpu & 0xf));
			ret = -EIO;
			break;
		}
		if (exc & BIT(8)) {
			apple_s2ram_core_lost(0xb0 | (cpu & 0xf));
			ret = -EIO;
			break;
		}
		if (late) {
			apple_s2ram_core_lost(0xe0 | (cpu & 0xf));
			break;		/* __cpu_up() waits for it on */
		}
		udelay(2);
	}
	pr_info("apple_s2ram: [tr] CPU%u (%#llx): at %u, %llu passes in m1n1\n", cpu, cpu_logical_map(cpu), at, passes);
	if (exc)
		apple_s2ram_core_exc(cpu, true);
	if (at == 5 && apple_s2ram_l2c[cpu].sts)
		apple_s2ram_l2c_print(cpu);
	apple_s2ram_keep_log(false);
	/* no write on the SPMI of this core's from here until that one is online: it may write now, without a lock */
	smp_store_release(&apple_s2ram_core_go, cpu);
	return ret;
}

/* on the core itself, once it runs in the kernel; it goes on when the boot core has written what it saw */
static void apple_s2ram_core_here(void)
{
	unsigned int cpu = smp_processor_id();
	u64 end = read_sysreg(cntvct_el0) + max(read_sysreg(cntfrq_el0), 24000000UL) / 2;

	if (!apple_s2ram_waking())
		return;
	apple_s2ram_l2c_read(&apple_s2ram_l2c[cpu]);
	smp_store_release(&apple_s2ram_core_in, cpu);
	while (smp_load_acquire(&apple_s2ram_core_go) != cpu && read_sysreg(cntvct_el0) < end)
		cpu_relax();
}

/* a CPU's hotplug step on its way up, begun or ended (cpuhp_invoke_callback()) */
void apple_s2ram_hp_note(unsigned int cpu, unsigned int state, bool done)
{
	if (!apple_s2ram_waking())
		return;
	if (!done)
		apple_s2ram_wake_put(0xa2f2, cpu);
	apple_s2ram_wake_put(done ? 0xa2f1 : 0xa2f0, state);
}

/* a device's resume callback begins (dpm_run_callback()) */
void apple_s2ram_dev_note(const char *name)
{
	u16 sum = 0;

	if (!apple_s2ram_waking() || irqs_disabled())
		return;
	while (*name)
		sum = (sum >> 1 | sum << 15) + (u8)*name++;
	apple_s2ram_wake_put(0xa2fc, sum & 0xff);
	apple_s2ram_wake_put(0xa2fd, sum >> 8);
	apple_s2ram_keep_log(false);
}

void arch_suspend_enable_irqs(void)
{
	apple_s2ram_wake_stage(0x3b);
	local_irq_enable();
	apple_s2ram_wake_stage(0x3c);
}

void arch_thaw_secondary_cpus_begin(void)
{
	if (apple_s2ram_waking() && apple_s2ram_b81_on(S2RAM_B81_POLL)) {
		cpu_idle_poll_ctrl(true);
		apple_s2ram_polls = true;
	}
	apple_s2ram_wake_stage(0x3d);
}

void arch_thaw_secondary_cpus_end(void)
{
	apple_s2ram_wake_stage(0x3e);
}

/*
 * [tr] apple_s2ram_eobs. The engines' programs are in an SRAM of the always-on domain, readable and writable while its
 * power word is on (it rests on auto, off): a directory for each engine, 8 bytes a slot, the program's address >> 4. A
 * program is a list of words: a write of n registers of one 1 KiB page (address >> 4 & ~0x3f | (n - 1) << 2 | 1, the
 * registers' numbers a byte each, the values), a poll (address >> 4 & ~0x3f | 2, the interval and the number, mask,
 * value), a delay (24 MHz ticks << 6 | 4), 0 the end. The copy goes to 0x61a00-0x62000, the free end of the part that
 * takes writes.
 */
#define APPLE_S2RAM_CE_RAM_PA	0x2a1400000ULL
#define APPLE_S2RAM_CE_RAM_SZ	0x62000
#define APPLE_S2RAM_CE_RAM_BUS	0xa1400000U
#define APPLE_S2RAM_CE_PS_PA	0x2a0280120ULL
#define APPLE_S2RAM_CE_DIR	0x11f4		/* CLU + this + 8 x the engine: its directory's address >> 8 */
#define APPLE_S2RAM_CE_FREE	0x61a00
#define APPLE_S2RAM_CE_MAX	((APPLE_S2RAM_CE_RAM_SZ - APPLE_S2RAM_CE_FREE) / 4)
#define APPLE_S2RAM_CE_SPMI	0x2a101409U	/* 3 words written on nub-spmi0's page */
#define APPLE_S2RAM_CE_AON	0x2a02d0000ULL
#define APPLE_S2RAM_CE_FAB	0x29020c000ULL	/* the fabric's state; bits 3:0 asked, 11:8 there, 31 busy */
#define APPLE_S2RAM_CE_DCS	0x29020c400ULL	/* DCS's */
#define APPLE_S2RAM_CE_PS0	0x292280000ULL	/* the PMGR's power words */
#define APPLE_S2RAM_CE_PS1	0x292800000ULL
#define APPLE_S2RAM_CE_QUIET	60		/* delays of 40000 ticks, the longest in iBoot's programs: 100 ms */
#define APPLE_S2RAM_CE_PLL	0x290000000ULL	/* the PLLs, +0x2000 each: bit 31 busy, +4 5 as the program stops one */
#define APPLE_S2RAM_CE_MASTER	0x2a05c4008ULL	/* the master's side of its barrier with the AON's program: bit 24 its answer */
#define APPLE_S2RAM_EOBS_REG	0xa2ffU
static void __iomem *apple_s2ram_ce_ram, *apple_s2ram_ce_ps;
static u32 apple_s2ram_ce_slot, apple_s2ram_ce_was;	/* the slot changed (its offset, 0 none) and its word before */

/* iBoot 27.3's down programs, without their end: the directory, the slot, the words and their CRC-32 */
static const struct apple_s2ram_ce {
	u8 dir, slot, n;
	u32 crc;
} apple_s2ram_ces[] = {
	{ 2, 5, 0x58, 0x086c2ed1 },	/* P1's, 0x3a */
	{ 3, 1, 0x4b, 0x34dde40f },	/* ANE0's, 0x40 */
};

/*
 * Program 0x20's 134 clock switches, from 0x290038000, in its order (+0x740 its writes, +0xa04 its waits): S2RAM_EOBS_SET 1's
 * looks have bit 0, and bit 1 with a mark after them. Bit 30 of a word: busy.
 */
#define APPLE_S2RAM_CE_CKG	0x290038000ULL
#define CKG_WITH(o)		((o) | 1)
#define CKG_ONE(o)		((o) | 3)
static const u16 apple_s2ram_ckg_sw[] = {
	0x000, 0x004, 0x008, 0x00c, CKG_WITH(0x298), CKG_ONE(0x010), CKG_ONE(0x014), 0x018, 0x01c, 0x020, 0x024,
	0x028, 0x02c, 0x030, 0x034, 0x038, 0x03c, 0x040, 0x044, 0x048, CKG_ONE(0x04c), 0x050, CKG_ONE(0x054), 0x058,
	0x05c, 0x07c, 0x080, 0x084, 0x088, 0x08c, 0x090, 0x094, 0x098, 0x060, 0x064, 0x068, 0x06c, 0x070, 0x074,
	0x078, 0x09c, 0x0a0, 0x0a4, CKG_ONE(0x0a8), 0x0ac, 0x0b0, 0x0b4, 0x0b8, 0x0bc, 0x0c0, 0x0c4, 0x0c8, 0x0cc,
	0x0d0, 0x0d4, 0x0d8, 0x0dc, 0x0e0, 0x0e4, 0x0e8, 0x0ec, 0x0f0, 0x0f4, 0x0f8, 0x0fc, 0x100, 0x104,
	CKG_ONE(0x1f8), CKG_ONE(0x108), 0x10c, 0x110, 0x114, CKG_WITH(0x118), CKG_ONE(0x11c), CKG_ONE(0x120),
	CKG_ONE(0x124), 0x128, 0x12c, 0x130, CKG_ONE(0x134), 0x138, 0x13c, 0x140, 0x144, 0x148, 0x14c, 0x154, 0x150,
	0x158, 0x15c, 0x160, 0x164, 0x168, 0x16c, 0x178, 0x170, 0x174, 0x17c, 0x180, CKG_ONE(0x1e8), CKG_ONE(0x1ec),
	CKG_WITH(0x1f0), CKG_ONE(0x1f4), 0x184, 0x188, 0x18c, 0x194, 0x190, 0x198, 0x1a0, 0x19c, 0x1a4, 0x1ac, 0x1b0,
	0x1b4, 0x1b8, 0x1bc, 0x1c0, 0x1a8, CKG_ONE(0x294), 0x1c4, 0x1c8, 0x1cc, 0x1d0, CKG_ONE(0x280), 0x1d4,
	CKG_WITH(0x284), 0x1d8, CKG_WITH(0x288), 0x1dc, CKG_WITH(0x28c), 0x1e0, CKG_ONE(0x290), 0x1e4,
};

/* One word more, while there is room; the builder looks at the count at its end */
static unsigned int apple_s2ram_ce_put(u32 *o, unsigned int n, u32 v)
{
	if (n < APPLE_S2RAM_CE_MAX)
		o[n] = v;
	return n + 1;
}

static unsigned int apple_s2ram_ce_mark(u32 *o, unsigned int n, u8 b)
{
	n = apple_s2ram_ce_put(o, n, APPLE_S2RAM_CE_SPMI);
	n = apple_s2ram_ce_put(o, n, 0x00010129);	/* +0xa4 the FIFO flushed, +4 the command, +4 the byte */
	n = apple_s2ram_ce_put(o, n, 1);
	n = apple_s2ram_ce_put(o, n, APPLE_S2RAM_EOBS_REG << 16 | 0xbb30);
	n = apple_s2ram_ce_put(o, n, b);
	return apple_s2ram_ce_put(o, n, (20 * 24) << 6 | 4);
}

static unsigned int apple_s2ram_ce_poll(u32 *o, unsigned int n, u64 pa, u32 mask, u32 val, bool timed)
{
	n = apple_s2ram_ce_put(o, n, (u32)(pa >> 4 & ~0x3fULL) | 2);
	/* the master's own timeout, or none */
	n = apple_s2ram_ce_put(o, n, (timed ? 0x54000000 : 0x0100ff00) | (pa & 0x3ff) >> 2);
	n = apple_s2ram_ce_put(o, n, mask);
	return apple_s2ram_ce_put(o, n, val);
}

/* S2RAM_EOBS_SET's looks: the likely switches, or a part of the others, then ANE_SYS */
static unsigned int apple_s2ram_ce_looks(u32 *o, unsigned int m, unsigned int set)
{
	unsigned int i, n = 0;
	u8 b = 0xe0;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ckg_sw); i++) {
		u16 w = apple_s2ram_ckg_sw[i];
		bool mark;

		if ((w & 1) != (set == 1))
			continue;
		if (set == 1) {
			mark = w & 2;
		} else {
			if (n++ / 37 != set - 2)
				continue;
			mark = !(n % 37 % 5);	/* the 37th too */
		}
		m = apple_s2ram_ce_poll(o, m, APPLE_S2RAM_CE_CKG + (w & ~3), BIT(30), 0, false);
		if (mark)
			m = apple_s2ram_ce_mark(o, m, b++);
	}
	m = apple_s2ram_ce_poll(o, m, APPLE_S2RAM_CE_PS0 + 0x520, GENMASK(3, 0), GENMASK(3, 0), false);
	m = apple_s2ram_ce_mark(o, m, 0xf7);
	m = apple_s2ram_ce_poll(o, m, APPLE_S2RAM_CE_PS0 + 0x520, GENMASK(7, 4), GENMASK(7, 4), false);
	return apple_s2ram_ce_mark(o, m, 0xf8);
}

/* W's N words with the marks of OBS into O (APPLE_S2RAM_CE_MAX words): how many, the end included; 0 one not known, or no room */
static unsigned int apple_s2ram_ce_build(const u32 *w, unsigned int n, unsigned int obs, u32 *o)
{
	/*
	 * Each holds until the wake, or until long after the program is past it: a word that only pulses would keep the
	 * engine here. The master reads the fabric's and DCS's words itself all through both steps.
	 */
	static const struct {
		u64 pa;
		u32 mask, val;
		u8 mark;
		u8 how;		/* with S2RAM_EOBS_LATE; 0: not there */
#define CE_WAIT		BIT(0)
#define CE_MARK		BIT(1)	/* the mark as well, with no set */
#define CE_MARK_SET	BIT(2)	/* with one */
#define CE_NO_SET	BIT(3)	/* the row only with no set */
#define CE_SLOW		BIT(4)	/* 100 us after the mark before it: after the program's own write, which no read shows */
	} aon[] = {
		{ APPLE_S2RAM_CE_AON + 0x114, 0x1ff, 0, 0xb1, CE_WAIT },
		{ APPLE_S2RAM_CE_AON + 0x44, BIT(2), BIT(2), 0x82, CE_WAIT },
		{ APPLE_S2RAM_CE_AON + 0x44, BIT(3), 0, 0x83, CE_WAIT },
		{ APPLE_S2RAM_CE_AON + 0x40, BIT(8), 0, 0x90, CE_WAIT },
		{ APPLE_S2RAM_CE_DCS, BIT(2), BIT(2), 0x91, CE_WAIT },
		{ APPLE_S2RAM_CE_MASTER, BIT(24), BIT(24), 0x98, 0 },	/* only after the 100 ms: it may pulse */
		{ APPLE_S2RAM_CE_DCS, 0xf, 4, 0x92, CE_WAIT },
		{ APPLE_S2RAM_CE_DCS, 0x80000f00, 0x400, 0x93, CE_WAIT },
		{ APPLE_S2RAM_CE_FAB, 0xf, 2, 0x94, CE_WAIT },
		{ APPLE_S2RAM_CE_FAB, 0x80000f00, 0x200, 0x95, CE_WAIT },
		{ APPLE_S2RAM_CE_MASTER, BIT(24), 0, 0x96, CE_WAIT },
		{ APPLE_S2RAM_CE_AON + 0x120, 0xff, 0x10, 0x97, CE_WAIT | CE_MARK },
		/* S2RAM_EOBS_LATE: from here on */
		{ APPLE_S2RAM_CE_PS0 + 0x10200, BIT(30), BIT(30), 0xa7, CE_MARK | CE_NO_SET },
		{ APPLE_S2RAM_CE_PS0 + 0x580, BIT(11), 0, 0xb2, CE_MARK | CE_NO_SET | CE_SLOW },
		{ APPLE_S2RAM_CE_PS0 + 0x110, 0xff, 0x44, 0xab, CE_MARK | CE_NO_SET },
		{ APPLE_S2RAM_CE_PS1 + 0x29818, BIT(30), BIT(30), 0xc1, CE_MARK | CE_NO_SET },
		{ 0x2a0240070ULL, 0x4f000000, 0x01000000, 0xc2, CE_MARK | CE_NO_SET },
		{ APPLE_S2RAM_CE_CKG, 0x4f000000, 0, 0xc4, CE_MARK | CE_MARK_SET },
		{ APPLE_S2RAM_CE_PLL + 4, 0xf, 5, 0xd0, CE_MARK | CE_MARK_SET },
		{ APPLE_S2RAM_CE_AON + 0x38, BIT(0), BIT(0), 0xc3, CE_MARK | CE_NO_SET },
	};
	/* the PLLs whose stop the program awaits, in its order */
	static const u32 pll[] = {
		0x1c000, 0x14000, 0x16000, 0x18000, 0x1a000, 0x0000, 0x2000, 0x4000, 0x6000, 0x8000, 0xa000, 0xc000,
	};
	unsigned int i, k, m = 0, flags = obs, set = FIELD_GET(S2RAM_EOBS_SET, obs);
	bool late = obs & S2RAM_EOBS_LATE;
	u8 b = 0x61;

	obs &= S2RAM_EOBS_MODE;
	for (i = 0; i < n; i += k) {
		u32 h = w[i];
		bool poll = false;

		if (h < 0x10000000) {
			if (h == 0xc)		/* a copy: in none of these */
				return 0;
			k = 1;
		} else if ((h & 3) == 1) {
			unsigned int r = (h >> 2 & 0xf) + 1;

			k = 1 + DIV_ROUND_UP(r, 4) + r;
		} else if ((h & 3) == 2) {
			k = 4;
			poll = true;
		} else {
			return 0;
		}
		if (i + k > n || m + k > APPLE_S2RAM_CE_MAX)
			return 0;
		memcpy(o + m, w + i, k * 4);
		m += k;
		if (poll && obs != S2RAM_EOBS_ANE_AON && !late)
			m = apple_s2ram_ce_mark(o, m, b++);
	}
	if (obs != S2RAM_EOBS_ANE_AON && !late)
		m = apple_s2ram_ce_mark(o, m, b);
	for (i = 0; obs != S2RAM_EOBS_P1 && i < ARRAY_SIZE(aon); i++) {
		if (aon[i].mark == 0x98 && !(flags & S2RAM_EOBS_QUIET))
			continue;
		if (late) {
			u8 how = aon[i].how;

			if (set && (how & CE_NO_SET))
				continue;
			if (how & CE_SLOW)
				m = apple_s2ram_ce_put(o, m, (100 * 24) << 6 | 4);
			m = apple_s2ram_ce_poll(o, m, aon[i].pa, aon[i].mask, aon[i].val, false);
			if (how & (set ? CE_MARK_SET : CE_MARK))
				m = apple_s2ram_ce_mark(o, m, aon[i].mark);
			else
				m = apple_s2ram_ce_put(o, m, (20 * 24) << 6 | 4);	/* the same pace as build 82's */
			if (aon[i].mark == 0xc4 && set) {
				m = apple_s2ram_ce_put(o, m, (100 * 24) << 6 | 4);
				m = apple_s2ram_ce_looks(o, m, set);
			}
			if (aon[i].mark == 0xd0 && !set) {
				for (k = 0; k < ARRAY_SIZE(pll); k++)
					m = apple_s2ram_ce_poll(o, m, APPLE_S2RAM_CE_PLL + pll[k], BIT(31), 0, false);
				m = apple_s2ram_ce_mark(o, m, 0xd1);
			}
			continue;
		}
		if (aon[i].mark >= 0xa0 && aon[i].mark != 0xb1)
			break;
		m = apple_s2ram_ce_poll(o, m, aon[i].pa, aon[i].mask, aon[i].val,
					aon[i].mark == 0x82 && (flags & S2RAM_EOBS_TIMED));
		m = apple_s2ram_ce_mark(o, m, aon[i].mark);
		if (aon[i].mark == 0x83 && (flags & S2RAM_EOBS_QUIET)) {
			for (k = 0; k < APPLE_S2RAM_CE_QUIET; k++)
				m = apple_s2ram_ce_put(o, m, 40000 << 6 | 4);
			m = apple_s2ram_ce_mark(o, m, 0x84);
		}
	}
	if (late)
		m--;	/* the last mark's delay: the engine is free at once */
	m = apple_s2ram_ce_put(o, m, 0);
	return m > APPLE_S2RAM_CE_MAX ? 0 : m;
}

static bool apple_s2ram_ce_power(bool on)
{
	u32 v = readl(apple_s2ram_ce_ps);

	if (!on) {
		writel(v | BIT(28), apple_s2ram_ce_ps);
		return true;
	}
	writel((v & ~BIT(28)) | 0xf, apple_s2ram_ce_ps);
	return !readl_poll_timeout(apple_s2ram_ce_ps, v, FIELD_GET(GENMASK(7, 4), v) == 0xf, 10, 10000);
}

/* ->end: iBoot's program back in its slot, the copy cleared; a reset reloads the SRAM by itself */
static void apple_s2ram_eobs_remove(void)
{
	unsigned int i;

	if (!apple_s2ram_ce_slot)
		return;
	if (!apple_s2ram_ce_power(true)) {
		pr_err("apple_s2ram: [tr] eobs: the engines' SRAM does not come on: the observer stays in its slot\n");
		apple_s2ram_ce_power(false);
		return;
	}
	writel(apple_s2ram_ce_was, apple_s2ram_ce_ram + apple_s2ram_ce_slot);
	readl(apple_s2ram_ce_ram + apple_s2ram_ce_slot);
	for (i = APPLE_S2RAM_CE_FREE; i < APPLE_S2RAM_CE_RAM_SZ; i += 4)
		writel(0, apple_s2ram_ce_ram + i);
	apple_s2ram_ce_slot = 0;
	apple_s2ram_ce_power(false);
}

/* ->begin: nothing is written unless the directory, the program and the free part are as in every boot read */
static int apple_s2ram_eobs_install(void)
{
	const struct apple_s2ram_ce *c = &apple_s2ram_ces[(apple_s2ram_eobs & S2RAM_EOBS_MODE) == S2RAM_EOBS_ANE_AON];
	void __iomem *ram = apple_s2ram_ce_ram;
	const char *why = NULL;
	u32 *w, *o, d, at, i, n = 0;

	if (apple_s2ram_ce_slot)	/* one that ->end could not take out */
		return -EBUSY;
	if (!ram || !apple_s2ram_ce_ps || !apple_s2ram_clu || !apple_s2ram_spmi)
		return -ENODEV;
	if ((apple_s2ram_eobs & S2RAM_EOBS_MODE) == S2RAM_EOBS_ANE_AON && !(readl(apple_s2ram_clu + 0xc) & APPLE_PMGR_CLU_STATE)) {
		pr_err("apple_s2ram: [tr] eobs 3 refused: ANE0 is off (%#x), its program would not run\n",
		       readl(apple_s2ram_clu + 0xc));
		return -EINVAL;
	}
	w = kcalloc(2 * APPLE_S2RAM_CE_MAX, sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	o = w + APPLE_S2RAM_CE_MAX;
	if (!apple_s2ram_ce_power(true)) {
		apple_s2ram_ce_power(false);
		kfree(w);
		return -EIO;
	}
	d = (readl(apple_s2ram_clu + APPLE_S2RAM_CE_DIR + 8 * c->dir) << 8) - APPLE_S2RAM_CE_RAM_BUS;
	if (d != 0x4b000 + 0x100 * c->dir) {
		why = "the directory is elsewhere";
		goto out;
	}
	at = (readl(ram + d + 8 * c->slot) << 4) - APPLE_S2RAM_CE_RAM_BUS;
	if (at <= d || at > 0x61000) {
		why = "the program is elsewhere";
		goto out;
	}
	for (i = 0; i < c->n; i++)
		w[i] = readl(ram + at + 4 * i);
	if (readl(ram + at + 4 * i) || (crc32_le(~0, (u8 *)w, 4 * c->n) ^ ~0U) != c->crc) {
		why = "another program";
		goto out;
	}
	for (i = APPLE_S2RAM_CE_FREE; i < APPLE_S2RAM_CE_RAM_SZ && !why; i += 4)
		if (readl(ram + i))
			why = "its place is not free";
	if (why)
		goto out;
	n = apple_s2ram_ce_build(w, c->n, apple_s2ram_eobs, o);
	if (!n) {
		why = "a word it does not know, or no room";
		goto out;
	}
	for (i = 0; i < n; i++)
		writel(o[i], ram + APPLE_S2RAM_CE_FREE + 4 * i);
	for (i = 0; i < n; i++)
		if (readl(ram + APPLE_S2RAM_CE_FREE + 4 * i) != o[i])
			why = "the copy does not read back";
	if (why) {	/* the slot is untouched: nothing runs the copy */
		for (i = 0; i < n; i++)
			writel(0, ram + APPLE_S2RAM_CE_FREE + 4 * i);
		goto out;
	}
	apple_s2ram_ce_slot = d + 8 * c->slot;
	apple_s2ram_ce_was = readl(ram + apple_s2ram_ce_slot);
	writel((APPLE_S2RAM_CE_RAM_BUS + APPLE_S2RAM_CE_FREE) >> 4 | 0x20000000, ram + apple_s2ram_ce_slot);
	pr_info("apple_s2ram: [tr] eobs %u: %u words in slot %u of engine %u, %#x -> %#x\n", apple_s2ram_eobs, n,
		c->slot, c->dir, apple_s2ram_ce_was, readl(ram + apple_s2ram_ce_slot));
out:
	apple_s2ram_ce_power(false);
	kfree(w);
	if (why)
		pr_err("apple_s2ram: [tr] eobs %u refused: %s\n", apple_s2ram_eobs, why);
	return why ? -EINVAL : 0;
}

/*
 * Build 44 (flag 1073741824): the observer asleep between its looks. Awake, it keeps its own cluster up, and the AON
 * engine's first wait (+0x44 bit 2) may be for every cluster off; a live bit also reads clear to a core that had to
 * wake to read it, so what counts is how far the engine went: its marker (+0x120), its sync (+0x118) and the master's
 * acknowledge (+0x4008 bit 24), which stay. Reads only, of words earlier builds read.
 */
struct apple_s2ram_look {
	u64 t;		/* CNTVCT */
	u32 slept_us, wfis, lost;
	u32 w44, w120, w114, w118, w40, m4008;
	u32 on;		/* actual states not 0: E cores 3:0, P0 9:4, P1 15:10, the cluster managers 18:16 */
	u32 clu;	/* the CPU clusters' control words' low bytes, E, P0, P1 */
	u8 pmp, pms;	/* build 46: the PMP's and PMS_SRAM's power words' low bytes (target, actual) */
};
static const u16 apple_s2ram_obs_ms[] = { 20, 480, 2000, 3500 };
#define APPLE_S2RAM_LOOKS	(ARRAY_SIZE(apple_s2ram_obs_ms) + 2)
/* 0 before the last step, 1 the end of the awake watch, then one after each sleep */
static struct apple_s2ram_look apple_s2ram_looks[APPLE_S2RAM_LOOKS];
static unsigned int apple_s2ram_nlooks;
static bool apple_s2ram_obs_done;
static void __iomem *apple_s2ram_cpups;
#define APPLE_S2RAM_CPUPS_PA	0x292800000ULL
#define APPLE_S2RAM_CPUPS_SZ	0xa8
static const u8 apple_s2ram_cpups_off[] = {	/* / 8: the E cores, P0's, P1's, the cluster managers */
	0x0, 0x1, 0x2, 0x3, 0x6, 0x7, 0x8, 0x9, 0xa, 0xb, 0xc, 0xd, 0xe, 0xf, 0x10, 0x11, 0x12, 0x13, 0x14,
};

static void apple_s2ram_look(struct apple_s2ram_look *l)
{
	unsigned int i;

	l->t = read_sysreg(cntvct_el0);
	l->on = 0;
	l->clu = 0;
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_cpups_off); i++)
		if (readl(apple_s2ram_cpups + 8 * apple_s2ram_cpups_off[i]) & 0xf0)
			l->on |= BIT(i);
	for (i = 0; i < APPLE_S2RAM_CLU_CPU; i++)
		l->clu |= (readl(apple_s2ram_clu + 4 * i) & 0xff) << (8 * i);
	l->w114 = readl(apple_s2ram_obsm[2]);
	l->w120 = readl(apple_s2ram_obsm[3]);
	l->w44 = readl(apple_s2ram_obsm[4]);
	l->m4008 = readl(apple_s2ram_obsm[5]);
	l->w118 = readl(apple_s2ram_obsm[6]);
	l->w40 = readl(apple_s2ram_obsm[7]);
	l->pmp = apple_s2ram_pmpps ? readl(apple_s2ram_pmpps) & 0xff : 0xee;
	l->pms = apple_s2ram_pmpps ? readl(apple_s2ram_pmpps + APPLE_S2RAM_PMS_OFF) & 0xff : 0xee;
}

/*
 * [tr] a look in two marks: @step: arg2 +0x44 | +0x120 << 32, arg3 the master's +0x4008 | +0x114 << 32 | +0x118 << 48 |
 * +0x40 << 56; @step + 8: arg2 cores on | us slept << 32, arg3 clusters | WFIs that lost the registers << 24 | WFIs << 32
 * | the PMP's word's low byte << 48 | PMS_SRAM's << 56 (build 46)
 */
static bool apple_s2ram_cores_same(const struct apple_s2ram_look *a, const struct apple_s2ram_look *b)
{
	return a->on == b->on && a->clu == b->clu && a->lost == b->lost && a->pmp == b->pmp && a->pms == b->pms;
}

static void apple_s2ram_look_mark(u64 step, const struct apple_s2ram_look *l, bool cores)
{
	apple_s2ram_socd_mark(step, l->w44 | (u64)l->w120 << 32,
			      l->m4008 | (u64)(l->w114 & 0xffff) << 32 | (u64)(l->w118 & 0xff) << 48 |
			      (u64)(l->w40 & 0xff) << 56);
	if (!cores)
		return;
	apple_s2ram_socd_mark(step + 8, l->on | (u64)l->slept_us << 32,
			      (l->clu & 0xffffff) | (u64)min(l->lost, 0xffU) << 24 | (u64)min(l->wfis, 0xffffU) << 32 |
			      (u64)l->pmp << 48 | (u64)l->pms << 56);
}

static struct apple_s2ram_look *apple_s2ram_look_next(void)
{
	return &apple_s2ram_looks[min_t(unsigned int, apple_s2ram_nlooks++, APPLE_S2RAM_LOOKS - 1)];
}

/* the engine past its first wait, as far as a core can see it */
static bool apple_s2ram_engine_moved(const struct apple_s2ram_look *l)
{
	return (l->w44 & BIT(2)) || (l->m4008 & BIT(24)) || (l->w120 && l->w120 != 4);
}

/*
 * One sleep: the core's own timer @ms ahead and the daily idle's WFI until then. FIQ is masked, so the timer only ends
 * the WFI. The kernel's timer is off here (the CPU is offline) and off again after.
 */
/* [tr] build 59: what ended each doze's first WFI (apple_s2ram_fiqsrc()), marked 0x212 after the dozes */
static u32 apple_s2ram_obs_fiq[4];

static void apple_s2ram_obs_doze(unsigned int cpu, unsigned int i, unsigned int ms)
{
	u64 f = read_sysreg(cntfrq_el0), t0, now;
	u32 n = 0, lost = 0;
	struct apple_s2ram_look *l;

	apple_s2ram_socd_beat(0x2fd, i, 0);
	isb();
	t0 = read_sysreg(cntpct_el0);
	write_sysreg(t0 + ms * f / 1000, cntp_cval_el0);
	write_sysreg(ARCH_TIMER_CTRL_ENABLE, cntp_ctl_el0);
	isb();
	do {
		lost += apple_cpu_sleep_wfi();
		if (!n && i < ARRAY_SIZE(apple_s2ram_obs_fiq))
			apple_s2ram_obs_fiq[i] = apple_s2ram_fiqsrc();
		n++;
		isb();
		now = read_sysreg(cntpct_el0);
		if (cpumask_test_cpu(cpu, &apple_cpus_revive))
			break;
	} while (now < t0 + ms * f / 1000);
	write_sysreg(0, cntp_ctl_el0);
	isb();
	apple_s2ram_socd_beat(0x2fd, i, 1);	/* before any read of a block */

	l = apple_s2ram_look_next();
	l->slept_us = div_u64((now - t0) * 1000, f / 1000);
	l->wfis = n;
	l->lost = lost;
	apple_s2ram_look(l);
	/* [tr] build 49: the cores' mark only for the last sleep or a change, to keep the ring's older marks */
	apple_s2ram_look_mark(0x220 | i, l, i == ARRAY_SIZE(apple_s2ram_obs_ms) - 1 || apple_s2ram_nlooks < 2 ||
				  !apple_s2ram_cores_same(l, &apple_s2ram_looks[apple_s2ram_nlooks - 2]));
}

/* true: back on the way to the pen (a practice run, or a resume) */
static bool apple_s2ram_obs_sleep(unsigned int cpu)
{
	u64 c6 = read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2), cyc = read_sysreg_s(SYS_IMP_APL_CYC_OVRD);
	u64 f = read_sysreg(cntfrq_el0), end, beat = 0;
	struct apple_s2ram_look *l = apple_s2ram_look_next();
	struct apple_s2ram_quiet q = {};
	bool moved = false;
	unsigned int i;

	/* awake: the others go down; if the engine moves on with this core up, watch it instead of sleeping */
	end = read_sysreg(cntvct_el0) + (apple_s2ram_dry() ? f / 100 : f);
	do {
		apple_s2ram_look(l);
		if (!moved && !apple_s2ram_dry() && apple_s2ram_engine_moved(l)) {
			moved = true;
			end += 6 * f;
			apple_s2ram_look_mark(0x211, l, true);
		}
		if (l->t > beat) {
			apple_s2ram_socd_beat(0x2fc, l->on, l->w44 | (u64)l->w120 << 32);
			beat = l->t + f / 10;
		}
		cpu_relax();
	} while (read_sysreg(cntvct_el0) < end && !cpumask_test_cpu(cpu, &apple_cpus_revive));
	apple_s2ram_look_mark(0x210, l, true);
	/* only while the engine waits: past bit 2 it powers the SoC's side off */
	if (!apple_s2ram_dry() && !moved && apple_s2ram_engine_waits())
		apple_s2ram_obs_waits();

	if (!apple_s2ram_dry() && apple_s2ram_clu_in(cpu)) {
		/* its cluster takes part: down as the late secondaries, for good (no look after this one) */
		if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
			writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start);
		write_sysreg_s(c6 | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
		write_sysreg_s(cyc | CYC_OVRD_SLEEP, SYS_IMP_APL_CYC_OVRD);
		apple_s2ram_quiet(&q);
	} else {
		write_sysreg_s(cyc | FIELD_PREP(CYC_OVRD_WFI_MODE, CYC_OVRD_WFI_MODE_DOWN), SYS_IMP_APL_CYC_OVRD);
		isb();
		for (i = 0; i < ARRAY_SIZE(apple_s2ram_obs_ms) && !moved; i++) {
			if (cpumask_test_cpu(cpu, &apple_cpus_revive))
				break;
			apple_s2ram_obs_doze(cpu, i, apple_s2ram_obs_ms[i]);
		}
		apple_s2ram_socd_mark(0x212, apple_s2ram_obs_fiq[0] | (u64)apple_s2ram_obs_fiq[1] << 32,
				      apple_s2ram_obs_fiq[2] | (u64)apple_s2ram_obs_fiq[3] << 32);
	}
	isb();

	if (apple_s2ram_dry()) {
		smp_store_release(&apple_s2ram_obs_done, true);
		dsb(ish);
		apple_cpu_ipi(0);	/* the boot CPU, waiting in its WFI */
	} else {
		/* until the reset, or the resume's IPI if the boot CPU came back */
		while (!cpumask_test_cpu(cpu, &apple_cpus_revive)) {
			apple_cpu_park_wfi();
			write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
			isb();
		}
		apple_cpu_ipi(cpu);	/* the revival's IPI may be taken above: one for the park's WFI */
		/* as the late secondaries do: a stop bit left set at a revive has reset the Mac */
		if (apple_s2ram_clu_in(cpu) && (apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
			writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start + 0x4);
	}
	apple_s2ram_unquiet(&q);
	write_sysreg_s(c6, SYS_IMP_APL_S3_5_C15_C6_2);
	write_sysreg_s(cyc, SYS_IMP_APL_CYC_OVRD);
	isb();
	cpumask_clear_cpu(cpu, &apple_cpus_parked);
	return true;
}

static void apple_s2ram_looks_print(void)
{
	unsigned int i, n = min_t(unsigned int, apple_s2ram_nlooks, APPLE_S2RAM_LOOKS);

	for (i = 0; i < n; i++) {
		const struct apple_s2ram_look *l = &apple_s2ram_looks[i];

		pr_info("apple_s2ram: look %u: slept %u us in %u WFIs (%u lost the registers), AON +0x44 %#x +0x120 %#x +0x114 %#x +0x118 %#x +0x40 %#x, master +0x4008 %#x, cores on %#x, clusters %#x, PMP %#x PMS_SRAM %#x\n",
			i, l->slept_us, l->wfis, l->lost, l->w44, l->w120, l->w114, l->w118, l->w40, l->m4008,
			l->on, l->clu, l->pmp, l->pms);
	}
}

static bool apple_s2ram_observe(unsigned int cpu)
{
	u64 f = read_sysreg(cntfrq_el0), end = read_sysreg(cntvct_el0) + 120 * f, t1 = 0, beat = 0;
	u8 v = BIT(7), seen = BIT(7);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_obsm); i++)
		if (!apple_s2ram_obsm[i])
			return true;
	if (!apple_s2ram_spmi || !apple_s2ram_wdt)
		return true;
	if ((apple_s2ram & S2RAM_OBS_SLEEP) && (!apple_s2ram_cpups || !apple_s2ram_clu))
		return true;
	WRITE_ONCE(apple_s2ram_step, 0);
	WRITE_ONCE(apple_s2ram_sub, 0);
	cpumask_set_cpu(cpu, &apple_cpus_parked);
	apple_s2ram_socd_mark(0x200, 0, 0);
	if (apple_s2ram & S2RAM_OBS_SLEEP)
		apple_s2ram_look(apple_s2ram_look_next());
	/* the boot core's last step, or the entry's end; a last step stuck for 20 s is reported */
	while (!READ_ONCE(apple_s2ram_late_go)) {
		u32 st = READ_ONCE(apple_s2ram_step);
		u64 now = read_sysreg(cntvct_el0);

		if (cpumask_test_cpu(cpu, &apple_cpus_revive) || now > end) {
			cpumask_clear_cpu(cpu, &apple_cpus_parked);
			return true;
		}
		if (st && !t1)
			t1 = now;	/* the last step began */
		if (t1 && now > t1 + 20 * f) {
			v = st & 0x7f;
			goto report;
		}
		if (now > beat) {
			apple_s2ram_socd_beat(0x2fe, (u64)st << 8 | (u64)READ_ONCE(apple_s2ram_sub) << 32,
					      readl(apple_s2ram_obsm[8]) | (u64)readl(apple_s2ram_obsm[9]) << 32);
			beat = now + f / 10;
		}
		cpu_relax();
	}
	cpumask_set_cpu(cpu, &apple_cpus_late_deep);
	apple_s2ram_socd_mark(0x201, READ_ONCE(apple_s2ram_step), 0);
	if (apple_s2ram & S2RAM_OBS_SLEEP)
		return apple_s2ram_obs_sleep(cpu);
	end = read_sysreg(cntvct_el0) + 15 * f;
	beat = 0;
	while (read_sysreg(cntvct_el0) < end) {
		u32 m = readl(apple_s2ram_obsm[3]), w44;
		u64 now;

		if (!(readl(apple_s2ram_obsm[0]) & 0xf0))
			v |= BIT(0);
		if (!(readl(apple_s2ram_obsm[1]) & 0xf0))
			v |= BIT(1);
		if (readl(apple_s2ram_obsm[2]) != 0x101)
			v |= BIT(2);
		if (readl(apple_s2ram_obsm[5]) & BIT(24))
			v |= BIT(3);
		w44 = readl(apple_s2ram_obsm[4]);
		if (w44 & BIT(2))
			v |= BIT(4);
		if (m && m != 4)
			v |= BIT(5);
		if (m == 4)
			v |= BIT(6);
		if (v != seen) {
			apple_s2ram_socd_mark(0x202, v, m | (u64)w44 << 32);
			seen = v;
		}
		now = read_sysreg(cntvct_el0);
		if (now > beat) {
			apple_s2ram_socd_beat(0x2ff, v | (u64)READ_ONCE(apple_s2ram_step) << 8, m | (u64)w44 << 32);
			beat = now + f / 10;
		}
		if ((apple_s2ram & S2RAM_OBS_PARK) && (v & BIT(2)))
			break;
		/* not parked: AON +0x44 bit 2 seen (the AON engine past its first wait) is reported at once, WD1 then */
		if (!(apple_s2ram & S2RAM_OBS_PARK) && (v & BIT(4)))
			break;
	}
report:
	apple_s2ram_socd_mark(0x203, v, 0);
	apple_s2ram_spmi_write(0xb, 0xf801, v);
	if ((v & BIT(7)) && (apple_s2ram & S2RAM_OBS_PARK)) {
		/* down as the late secondaries go (smp_spin_table_cpu_die()), for good: a wake restarts at m1n1 */
		apple_s2ram_socd_mark(0x204, v, 0);
		if ((apple_s2ram & S2RAM_SEC_MASK) && apple_cpu_start)
			writel(BIT(apple_cpu_start_bit[cpu]), apple_cpu_start);
		write_sysreg_s(read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2) | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
		write_sysreg_s(read_sysreg_s(SYS_IMP_APL_CYC_OVRD) | CYC_OVRD_SLEEP, SYS_IMP_APL_CYC_OVRD);
		isb();
		for (;;)
			apple_cpu_park_wfi();
	}
	writel(APPLE_WDT_CTRL_RESET_EN, apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
	writel(0, apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME);
	writel(0, apple_s2ram_wdt + APPLE_WDT_WD1_CUR_TIME);
	for (;;)
		wfe();
}
static u32 apple_s2ram_wdt_saved[2], apple_s2ram_wdt_ours;
static unsigned int apple_s2ram_wfis, apple_s2ram_lost;

static void apple_s2ram_wdt_arm(void)
{
	if (!apple_s2ram_wdt)
		return;
	apple_s2ram_wdt_saved[0] = readl_relaxed(apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME);
	apple_s2ram_wdt_saved[1] = readl_relaxed(apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
	apple_s2ram_wdt_ours = apple_s2ram_wdt_bite();
	writel_relaxed(0, apple_s2ram_wdt + APPLE_WDT_WD1_CUR_TIME);
	writel_relaxed(apple_s2ram_wdt_ours, apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME);
	writel(APPLE_WDT_CTRL_RESET_EN, apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
}

/* WD1 counting again from 0 with prepare's bite time, its saved state kept for apple_s2ram_wdt_back() */
static void apple_s2ram_wdt_rearm(void)
{
	if (!apple_s2ram_wdt)
		return;
	apple_s2ram_wdt_ours = apple_s2ram_wdt_bite();
	writel_relaxed(0, apple_s2ram_wdt + APPLE_WDT_WD1_CUR_TIME);
	writel_relaxed(apple_s2ram_wdt_ours, apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME);
	writel(APPLE_WDT_CTRL_RESET_EN, apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
}

/* WD1 with our count still: its driver did not take it */
static bool apple_s2ram_wdt_held(void)
{
	return apple_s2ram_wdt && apple_s2ram_wdt_ours &&
	       readl(apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME) == apple_s2ram_wdt_ours;
}

/*
 * Build 93: WD1 back to its driver, after the devices' resume. In use (opened, or left running by the bootloader), its
 * resume has started it with its own time, and feeds it or has userspace feed it: not touched. Else it is ours still, with
 * nobody to feed it: as ->prepare found it, off once its driver's suspend had run. Before, it was put back in both cases,
 * which turned one in use off after every suspend, or left counting after a real sleep, a reset 170 s later.
 */
static void apple_s2ram_wdt_back(void)
{
	if (!apple_s2ram_wdt_held())
		return;
	writel_relaxed(apple_s2ram_wdt_saved[1], apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
	writel_relaxed(0, apple_s2ram_wdt + APPLE_WDT_WD1_CUR_TIME);
	writel(apple_s2ram_wdt_saved[0], apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME);
}

/*
 * [tr] The power states at prepare, at the WFI and after the WFIs returned: the PMGR PS words of the blocks
 * macOS stops before S2R, the cluster words, the S2R engine's words (CPU addresses, from
 * work/scratch/agents/s2r-coprocessors.md and s2r-trigger.md). Reads only. when: 0 every snapshot, else a mask
 * of 1 prepare, 2 the WFI, 4 after.
 */
static const struct { const char *n; u64 pa; u8 when; } apple_s2ram_ps[] = {
	{ "DISP_SYS", 0x292280200 }, { "DISP_FE", 0x292280298 }, { "DISP_CPU", 0x2922802a0 },
	{ "DISP_BE", 0x292280498 }, { "DISP_SPI", 0x2922804a0 }, { "DISP_SPMI", 0x2922804a8 },
	{ "DISP_GP0", 0x2922804b0 }, { "DISP_GP1", 0x2922804b8 }, { "DISP_GPL", 0x2922804c0 },
	{ "DISP_CMB", 0x2922804c8 }, { "DISP_PPP", 0x2922804d0 }, { "DISP_BRC", 0x2922804d8 },
	{ "DISP_BLC", 0x2922804e0 }, { "SIO_CPU", 0x292280210 }, { "ANE_SYS", 0x292280520 },
	{ "ANS", 0x292280550 }, { "SEP", 0x292280c00 }, { "PMP", 0x292800550 },
	{ "PMS_SRAM", 0x292800560 }, { "AOP_BASE", 0x2a0284010 }, { "AFR", 0x408e80100 },
	{ "GFX", 0x408e80110 },
	{ "CLU0", 0x292818000 }, { "CLU1", 0x292818004 }, { "CLU2", 0x292818008 },
	{ "CLU3", 0x29281800c }, { "CLU4", 0x292818010 }, { "CLU5", 0x292818014 },
	{ "SPMI_4040", 0x2a1014040 }, { "MPMGR_FAB", 0x29020c000 },
	{ "MPMGR_DCS", 0x29020c400 }, { "AOPG_4000", 0x2a0004000 }, { "S2RT_4000", 0x2a05c4000 },
	{ "S2RT_4004", 0x2a05c4004 }, { "CKG_38064", 0x290038064 }, { "CKG_38068", 0x290038068 },
	{ "CKG_38070", 0x290038070 }, { "CKG_38074", 0x290038074 }, { "CKG_38078", 0x290038078 },
	/* build 26 (s2r-trigger.md): the master mini's engine pointers and enables, its request/acknowledge pairs
	 * and last words; the AON engine block's step marker and program words; the CPM gates (restoreHW sets bit
	 * 31); the clusters' DVFS status at prepare only (their cores are parked later) */
	{ "MM_200", 0x2a05c0200 }, { "MM_204", 0x2a05c0204 }, { "MM_208", 0x2a05c0208 }, { "MM_20c", 0x2a05c020c },
	{ "MM_210", 0x2a05c0210 }, { "MM_214", 0x2a05c0214 }, { "MM_218", 0x2a05c0218 }, { "MM_21c", 0x2a05c021c },
	{ "MM_220", 0x2a05c0220 }, { "MM_224", 0x2a05c0224 }, { "MM_228", 0x2a05c0228 }, { "MM_22c", 0x2a05c022c },
	{ "MM_230", 0x2a05c0230 }, { "MM_234", 0x2a05c0234 },
	{ "MM_4008", 0x2a05c4008 }, { "MM_400c", 0x2a05c400c }, { "MM_fff8", 0x2a05cfff8 },
	{ "MM_fffc", 0x2a05cfffc },
	{ "AON_2d114", 0x2a02d0114 }, { "AON_2d11c", 0x2a02d011c }, { "AON_2d120", 0x2a02d0120 },
	{ "AON_2d300", 0x2a02d0300 }, { "AON_2d304", 0x2a02d0304 }, { "AON_2d308", 0x2a02d0308 },
	{ "AON_2d30c", 0x2a02d030c }, { "AON_2d310", 0x2a02d0310 }, { "AON_2d314", 0x2a02d0314 },
	{ "AON_2d318", 0x2a02d0318 }, { "AON_2d31c", 0x2a02d031c }, { "AON_2d320", 0x2a02d0320 },
	{ "AON_2d400", 0x2a02d0400 }, { "AON_2d404", 0x2a02d0404 }, { "AON_2d408", 0x2a02d0408 },
	{ "AON_2d40c", 0x2a02d040c }, { "AON_2d410", 0x2a02d0410 }, { "AON_2d414", 0x2a02d0414 },
	{ "AON_2d418", 0x2a02d0418 }, { "AON_2d41c", 0x2a02d041c }, { "AON_2d420", 0x2a02d0420 },
	{ "CPM_PG_E", 0x292828100 }, { "CPM_PG_P0", 0x292828108 }, { "CPM_PG_P1", 0x292828110 },
	/* build 30 (s2r-sequence.md): the S2R master mini's request, the AON engine's controls, syncs and first wait,
	 * the memory controller's request and its answer the entry programs poll */
	{ "MM_4004", 0x2a05c4004 }, { "AON_2d000", 0x2a02d0000 }, { "AON_2d004", 0x2a02d0004 },
	{ "AON_2d008", 0x2a02d0008 }, { "AON_2d034", 0x2a02d0034 }, { "AON_2d040", 0x2a02d0040 },
	{ "AON_2d044", 0x2a02d0044 }, { "AON_2d118", 0x2a02d0118 }, { "PMGR_1a024", 0x29281a024 },
	{ "MCC_100024", 0x220100024 },
	/* build 31: the sleep sequencer's residency counters (pmcnt -s; the always-on PMGR, group 19, counter i's
	 * low count word at 0x2_a02d_8100 + 0x10 i + 8), counting once the sit enabled them (PMCNT_E=1) */
	{ "SLPDDR_N", 0x2a02d8468 }, { "AWAKE_N", 0x2a02d8488 }, { "SLPS2R_T", 0x2a02d8498 },
	{ "SLPS2R_N", 0x2a02d84a8 }, { "DEEPW_T", 0x2a02d84b8 }, { "DEEPW_N", 0x2a02d84c8 },
	{ "SYSS2R_N", 0x2a02d8508 }, { "SYSDDR_N", 0x2a02d8528 },
	{ "DVFS_E", 0x210e20050, 1 }, { "DVFS_P0", 0x211e20050, 1 }, { "DVFS_P1", 0x212e20050, 1 },
};
static void __iomem *apple_s2ram_psm[ARRAY_SIZE(apple_s2ram_ps)];

/* [tr] every PS word of the ADT's pmgr devices (CPU addresses), work/scratch/agents/s2r-coproc/psmap.py names them */
static const u64 apple_s2ram_psall[] = {
	0x292280100, 0x292280108, 0x292280110, 0x292280118,
	0x292280120, 0x292280128, 0x292280138, 0x292280148,
	0x292280158, 0x292280168, 0x292280178, 0x292280188,
	0x292280198, 0x2922801a8, 0x2922801b8, 0x2922801c8,
	0x2922801d8, 0x2922801e8, 0x2922801f8, 0x292280200,
	0x292280208, 0x292280210, 0x292280218, 0x292280220,
	0x292280228, 0x292280230, 0x292280238, 0x292280240,
	0x292280248, 0x292280250, 0x292280258, 0x292280260,
	0x292280268, 0x292280270, 0x292280278, 0x292280280,
	0x292280288, 0x292280290, 0x292280298, 0x2922802a0,
	0x2922802a8, 0x2922802b0, 0x2922802b8, 0x2922802c0,
	0x2922802c8, 0x2922802d0, 0x2922802d8, 0x2922802e0,
	0x2922802e8, 0x2922802f0, 0x2922802f8, 0x292280300,
	0x292280308, 0x292280310, 0x292280318, 0x292280320,
	0x292280328, 0x292280330, 0x292280338, 0x292280340,
	0x292280348, 0x292280350, 0x292280360, 0x292280370,
	0x292280380, 0x292280390, 0x2922803a0, 0x2922803b0,
	0x2922803c0, 0x2922803d0, 0x2922803e0, 0x2922803f0,
	0x292280400, 0x292280410, 0x292280420, 0x292280430,
	0x292280440, 0x292280450, 0x292280460, 0x292280470,
	0x292280480, 0x292280498, 0x2922804a0, 0x2922804a8,
	0x2922804b0, 0x2922804b8, 0x2922804c0, 0x2922804c8,
	0x2922804d0, 0x2922804d8, 0x2922804e0, 0x2922804e8,
	0x2922804f0, 0x2922804f8, 0x292280500, 0x292280508,
	0x292280510, 0x292280518, 0x292280520, 0x292280538,
	0x292280540, 0x292280550, 0x292280560, 0x292280570,
	0x292280580, 0x292280590, 0x2922805a0, 0x2922805a8,
	0x2922805b8, 0x2922805c0, 0x292280c00, 0x292284008,
	0x292284030, 0x292284038, 0x292284040, 0x292284048,
	0x292284050, 0x292288000, 0x292288008, 0x292288010,
	0x292288018, 0x292288020, 0x292800008, 0x292800010,
	0x292800018, 0x292800030, 0x292800038, 0x292800040,
	0x292800048, 0x292800050, 0x292800058, 0x292800060,
	0x292800068, 0x292800070, 0x292800078, 0x292800080,
	0x292800088, 0x292800090, 0x292800098, 0x2928000a0,
	0x292800100, 0x292800108, 0x292800110, 0x292800118,
	0x292800120, 0x292800128, 0x292800130, 0x292800138,
	0x292800140, 0x292800148, 0x292800150, 0x292800158,
	0x292800160, 0x292800168, 0x292800170, 0x292800180,
	0x292800190, 0x2928001a0, 0x2928001b0, 0x2928001c0,
	0x2928001d0, 0x2928001e0, 0x2928001f0, 0x292800200,
	0x292800210, 0x292800220, 0x292800230, 0x292800240,
	0x292800250, 0x292800260, 0x292800270, 0x292800280,
	0x292800290, 0x2928002a0, 0x2928002b0, 0x2928002c0,
	0x2928002d0, 0x2928002e0, 0x2928002f0, 0x292800300,
	0x292800310, 0x292800320, 0x292800330, 0x292800340,
	0x292800350, 0x292800360, 0x292800370, 0x292800380,
	0x292800390, 0x2928003a0, 0x2928003b0, 0x2928003c0,
	0x2928003d0, 0x2928003e0, 0x2928003f0, 0x292800400,
	0x292800410, 0x292800418, 0x292800420, 0x292800428,
	0x292800430, 0x292800438, 0x292800440, 0x292800448,
	0x292800450, 0x292800458, 0x292800460, 0x292800468,
	0x292800470, 0x292800478, 0x292800480, 0x292800488,
	0x292800490, 0x292800498, 0x2928004a0, 0x2928004a8,
	0x2928004b0, 0x2928004b8, 0x2928004c0, 0x2928004c8,
	0x2928004d0, 0x2928004d8, 0x2928004e0, 0x2928004e8,
	0x2928004f0, 0x2928004f8, 0x292800500, 0x292800508,
	0x292800510, 0x292800518, 0x292800520, 0x292800528,
	0x292800530, 0x292800538, 0x292800540, 0x292800548,
	0x292800550, 0x292800560, 0x292800570, 0x292800578,
	0x292800580, 0x292800588, 0x292800590, 0x292800598,
	0x2928005a0, 0x2928005a8, 0x2928005b0, 0x2928005b8,
	0x2928005c0, 0x2928005c8, 0x2928005d0, 0x2928005d8,
	0x2928005e0, 0x2928005e8, 0x2928005f0, 0x2928005f8,
	0x292800600, 0x292800608, 0x292800610, 0x292800618,
	0x292800620, 0x292800638, 0x292800670, 0x2a0280058,
	0x2a0280060, 0x2a0280068, 0x2a0280070, 0x2a0280078,
	0x2a0280080, 0x2a0280090, 0x2a0280098, 0x2a02800a0,
	0x2a02800a8, 0x2a02800b0, 0x2a02800b8, 0x2a02800c0,
	0x2a02800c8, 0x2a02800d0, 0x2a02800d8, 0x2a02800e0,
	0x2a02800e8, 0x2a02800f0, 0x2a02800f8, 0x2a0280100,
	0x2a0280108, 0x2a0280110, 0x2a0280120, 0x2a0280130,
	0x2a0280140, 0x2a0280148, 0x2a0280150, 0x2a0280158,
	0x2a0282000, 0x2a0282008, 0x2a0282010, 0x2a0282018,
	0x2a0282020, 0x2a0282028, 0x2a0282030, 0x2a0282038,
	0x2a0282040, 0x2a0282048, 0x2a0282050, 0x2a0284000,
	0x2a0284008, 0x2a0284010, 0x2a0284018, 0x2a0284020,
	0x2a0284028, 0x2a0284030, 0x2a0284038, 0x2a0284040,
	0x2a0284048, 0x2a0284050, 0x2a0284058, 0x2a0284060,
	0x2a0284068, 0x2a0284070, 0x2a0284078, 0x2a0284080,
	0x2a0284088, 0x2a0284090, 0x2a0284098, 0x2a02840a0,
	0x2a02840a8, 0x2a02840b0, 0x2a02840b8, 0x2a02840c0,
	0x2a02840c8, 0x2a02840d0, 0x2a02840d8, 0x2a02840e0,
	0x2a02840f0, 0x2a02840f8, 0x2a0288010, 0x2a0288018,
	0x2a0288020, 0x2a0288028, 0x2a0288030, 0x2a0288038,
	0x2a0288040, 0x2a0288048, 0x2a0288050, 0x2a0288058,
	0x2a0288060, 0x2a0288068, 0x2a0288070, 0x2a0288078,
	0x2a0288080, 0x2a0288088, 0x2a0288090, 0x2a0288098,
	0x408e80000, 0x408e80100, 0x408e80110,
};
static void __iomem *apple_s2ram_psallm[ARRAY_SIZE(apple_s2ram_psall)];
static u32 apple_s2ram_psallv[3][ARRAY_SIZE(apple_s2ram_psall)];
/* dbg 32: each PS word the S2R sequencer changed in an awake rung, as put back and waited for */
static u32 apple_s2ram_psallr[ARRAY_SIZE(apple_s2ram_psall)];
static unsigned int apple_s2ram_restored, apple_s2ram_dropped;
static u32 apple_s2ram_psv[3][ARRAY_SIZE(apple_s2ram_ps)];
static bool apple_s2ram_psok[3];

static void apple_s2ram_ps_read(int w)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ps); i++)
		if (apple_s2ram_psm[i] && (!apple_s2ram_ps[i].when || (apple_s2ram_ps[i].when & BIT(w))))
			apple_s2ram_psv[w][i] = readl(apple_s2ram_psm[i]);
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++)
		if (apple_s2ram_psallm[i])
			apple_s2ram_psallv[w][i] = readl(apple_s2ram_psallm[i]);
	apple_s2ram_psok[w] = true;
}

static void apple_s2ram_ps_print(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ps); i++)
		pr_info("apple_s2ram: [tr] %-10s %#llx prepare %#010x wfi %#010x after %#010x\n",
			apple_s2ram_ps[i].n, apple_s2ram_ps[i].pa,
			apple_s2ram_psv[0][i], apple_s2ram_psv[1][i], apple_s2ram_psv[2][i]);
	/*
	 * the PS words whose block is not off at the WFI (actual state, bits 7:4), or that changed since prepare or
	 * during the WFIs (the S2R sequencer's doing in an awake rung), with what dbg 32 put back
	 */
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++) {
		u32 a = apple_s2ram_psallv[0][i], b = apple_s2ram_psallv[1][i], c = apple_s2ram_psallv[2][i];

		if ((b & 0xf0) || ((a ^ b) & 0xff) || ((b ^ c) & 0x100004ff))
			pr_info("apple_s2ram: [tr] ps %#llx prepare %#010x wfi %#010x after %#010x restored %#010x\n",
				apple_s2ram_psall[i], a, b, c, apple_s2ram_psallr[i]);
	}
	pr_info("apple_s2ram: [tr] during the WFIs %u PS words went off (actual 0) with their controls unchanged, %u put back\n",
		apple_s2ram_dropped, apple_s2ram_restored);
	memset(apple_s2ram_psallr, 0, sizeof(apple_s2ram_psallr));
	apple_s2ram_dropped = apple_s2ram_restored = 0;
	apple_s2ram_psok[0] = apple_s2ram_psok[1] = apple_s2ram_psok[2] = false;
	memset(apple_s2ram_psv, 0, sizeof(apple_s2ram_psv));
}

/* quiesceHW rows 10 and 11 (262144), and SPMI's notify enable (524288): CPU addresses */
#define APPLE_S2RAM_SOCE_PA	0x292280000ULL
#define APPLE_S2RAM_CKG_PA	0x290038000ULL
static const u16 apple_s2ram_row10[] = { 0x1f8, 0x210 };
static const u16 apple_s2ram_row11[] = { 0x70, 0x78, 0x74, 0x68, 0x64 };
static void __iomem *apple_s2ram_soce, *apple_s2ram_ckg;
static u32 apple_s2ram_row10_old[ARRAY_SIZE(apple_s2ram_row10)], apple_s2ram_row11_old[ARRAY_SIZE(apple_s2ram_row11)];
static u32 apple_s2ram_row10_seen[ARRAY_SIZE(apple_s2ram_row10)], apple_s2ram_row11_seen[ARRAY_SIZE(apple_s2ram_row11)];
static u32 apple_s2ram_spmi_old;
static bool apple_s2ram_clk_set, apple_s2ram_spmi_set;

/* Poll r up to ms milliseconds for (v & mask) == val; the last value read */
static u32 apple_s2ram_poll_ms(void __iomem *r, u32 mask, u32 val, unsigned int ms)
{
	u64 end = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 1000 * ms;
	u32 v;

	do {
		v = readl(r);
	} while ((v & mask) != val && read_sysreg(cntvct_el0) < end);
	return v;
}

static u32 apple_s2ram_poll_1ms(void __iomem *r, u32 mask, u32 val)
{
	return apple_s2ram_poll_ms(r, mask, val, 1);
}

/* 1048576: the SEP's PS word in SOC East, its DEV_DISABLE (bit 10) and the bit that follows it (11) */
#define APPLE_S2RAM_SEP_PS	0xc00
#define APPLE_S2RAM_SEP_DEV_DISABLE	BIT(10)
#define APPLE_S2RAM_SEP_DISABLED	BIT(11)
static u32 apple_s2ram_sep_seen[3];

/* [tr] a SOCD mark with the SEP's PS word and CLU0's control word (the E cluster, the boot core's) */
static void apple_s2ram_socd_vals(u64 step)
{
	if (!apple_s2ram_socd_on())
		return;
	apple_s2ram_socd_mark(step, apple_s2ram_soce ? readl(apple_s2ram_soce + APPLE_S2RAM_SEP_PS) : ~0ULL,
			      apple_s2ram_clu ? readl(apple_s2ram_clu) : ~0ULL);
}
static bool apple_s2ram_sep_set;

static void apple_s2ram_sep_disable(void)
{
	void __iomem *r = apple_s2ram_soce + APPLE_S2RAM_SEP_PS;
	u32 v = readl(r);

	apple_s2ram_sep_seen[0] = v;
	apple_s2ram_sep_seen[1] = apple_s2ram_sep_seen[2] = 0;
	if (v & 0xf0)	/* not off: macOS would have panicked at its Quiesce 89999; leave it */
		return;
	writel(v | APPLE_S2RAM_SEP_DEV_DISABLE, r);
	apple_s2ram_sep_seen[1] = apple_s2ram_poll_1ms(r, APPLE_S2RAM_SEP_DISABLED, APPLE_S2RAM_SEP_DISABLED);
	apple_s2ram_sep_set = true;
}

/*
 * 4194304: quiesceHW's row 7 (deep-sleep-272.md § 4), once drm/asahi stopped the GPU's firmware and CPU. CPU
 * addresses: the mini PMGR's word (ADT pmgr reg[1] + 0x5D010) and the GPU's PMGR block (AFR's PS at +0x100).
 */
#define APPLE_S2RAM_MINI_5D010_PA	0x2a02dd010ULL
#define APPLE_S2RAM_GPU_PM_PA	0x408e80000ULL
#define APPLE_S2RAM_GPU_C220	0xc220
#define APPLE_S2RAM_GPU_AFR	0x100
#define APPLE_S2RAM_GPU_GFX	0x110
static void __iomem *apple_s2ram_mini5d, *apple_s2ram_gpupm;
static bool apple_s2ram_gpu_off, apple_s2ram_row7_set;
static u32 apple_s2ram_row7_seen[6];

void apple_s2ram_gpu_stopped(bool stopped)
{
	WRITE_ONCE(apple_s2ram_gpu_off, stopped);
}
EXPORT_SYMBOL_GPL(apple_s2ram_gpu_stopped);

/* [tr] quiesceHW rows 5-6a: the words before, each wait's last read, the words after */
#define APPLE_S2RAM_MPMGR_PA	0x29020c000ULL
static void __iomem *apple_s2ram_mpmgr;
static u32 apple_s2ram_perf_seen[4], apple_s2ram_perf_was[2], apple_s2ram_perf_now[2];

static void apple_s2ram_perf_set(void __iomem *r, u32 state, int i)
{
	writel((readl(r) & ~0xf) | state, r);
	apple_s2ram_perf_seen[i] = apple_s2ram_poll_ms(r, BIT(31), 0, 10);
}

static void apple_s2ram_rows56(void)
{
	void __iomem *fab = apple_s2ram_mpmgr, *dcs = apple_s2ram_mpmgr + 0x400;

	apple_s2ram_perf_was[0] = readl(fab);
	apple_s2ram_perf_was[1] = readl(dcs);
	apple_s2ram_perf_set(fab, 4, 0);
	apple_s2ram_perf_set(dcs, 8, 1);
	apple_s2ram_perf_set(fab, 3, 2);
	apple_s2ram_perf_set(dcs, 6, 3);
	apple_s2ram_perf_now[0] = readl(fab);
	apple_s2ram_perf_now[1] = readl(dcs);
}

static void apple_s2ram_row7(void)
{
	void __iomem *afr = apple_s2ram_gpupm + APPLE_S2RAM_GPU_AFR;
	u32 m = readl(apple_s2ram_mini5d), v;

	apple_s2ram_row7_seen[0] = m;
	if ((m & GENMASK(19, 18)) == GENMASK(19, 18))
		return;
	apple_s2ram_row7_seen[1] = readl(apple_s2ram_gpupm + APPLE_S2RAM_GPU_C220);
	v = readl(afr);
	apple_s2ram_row7_seen[2] = v;
	apple_s2ram_row7_set = true;
	writel(0, apple_s2ram_gpupm + APPLE_S2RAM_GPU_C220);
	writel((v & 0xfff0ffff) | 0x40000, afr);
	apple_s2ram_row7_seen[3] = apple_s2ram_poll_ms(afr, GENMASK(19, 16), 0x40000, 10);
	apple_s2ram_row7_seen[4] = apple_s2ram_poll_ms(afr, GENMASK(7, 4), 0x40, 10);
	writel(0, afr);
	apple_s2ram_row7_seen[5] = apple_s2ram_poll_ms(afr, GENMASK(7, 4), 0, 10);
}

/*
 * b81 512: the TVMs' enables off and their busy bits waited, in macOS's order (enableTVM 0xfffffe0009fb5998): the PMGR's
 * 0x292910000, the GPU's 0x408e95000, 0x292908000, the GPU's four at 0x408e94000, 0x292918000, 0x292900000. The GPU's only
 * where row 7 may touch its block. DISP2's (0x292920000) goes with DISP_EXT's cluster (pmgr-pwrstate) and reads 0 there.
 */
static const u64 apple_s2ram_tvm_pa[] = {
	0x292910000ULL, 0x408e95000ULL, 0x292908000ULL, 0x408e94000ULL, 0x408e94400ULL, 0x408e94800ULL, 0x408e94c00ULL,
	0x292918000ULL, 0x292900000ULL,
};
static void __iomem *apple_s2ram_tvm[ARRAY_SIZE(apple_s2ram_tvm_pa)];

static void apple_s2ram_tvms_off(void)
{
	bool gpu = (apple_s2ram & S2RAM_GPU_STOP) && READ_ONCE(apple_s2ram_gpu_off) && apple_s2ram_mini5d &&
		   apple_s2ram_gpupm && (readl(apple_s2ram_mini5d) & GENMASK(19, 18)) != GENMASK(19, 18);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_tvm); i++) {
		void __iomem *r = apple_s2ram_tvm[i];
		u32 v;

		if (!r || (apple_s2ram_tvm_pa[i] >= 0x408000000ULL && !gpu))
			continue;
		v = readl(r);
		if (!(v & BIT(0)))
			continue;
		writel(v & ~BIT(0), r);
		apple_s2ram_poll_ms(r + 0x250, BIT(1), 0, 2);
	}
}

/* for apple-pmgr-misc's suspend: true when the boot core's last step takes the TVMs down itself */
bool apple_s2ram_tvm_later(void)
{
	return apple_s2ram_b81_on(S2RAM_B81_TVM) && !(apple_s2ram & S2RAM_BOOT_AWAKE) &&
	       (apple_s2ram & S2RAM_MACOS_ORDER) && apple_s2ram_tvm[0] && apple_s2ram_tvm[2] && apple_s2ram_tvm[7] &&
	       apple_s2ram_tvm[8];
}
EXPORT_SYMBOL_GPL(apple_s2ram_tvm_later);

/* The WFI returned: AFR and +0xC220 as they were, AFR waited for its old state (drm/asahi starts the GPU again) */
static void apple_s2ram_row7_restore(void)
{
	void __iomem *afr = apple_s2ram_gpupm + APPLE_S2RAM_GPU_AFR;

	writel(apple_s2ram_row7_seen[2], afr);
	apple_s2ram_poll_ms(afr, GENMASK(7, 4), apple_s2ram_row7_seen[2] & GENMASK(7, 4), 10);
	writel(apple_s2ram_row7_seen[1], apple_s2ram_gpupm + APPLE_S2RAM_GPU_C220);
	apple_s2ram_row7_set = false;
}

/* macOS's restoreHW: bit 10 cleared, bit 11 waited clear */
static void apple_s2ram_sep_enable(void)
{
	void __iomem *r = apple_s2ram_soce + APPLE_S2RAM_SEP_PS;

	writel(readl(r) & ~APPLE_S2RAM_SEP_DEV_DISABLE, r);
	apple_s2ram_sep_seen[2] = apple_s2ram_poll_ms(r, APPLE_S2RAM_SEP_DISABLED, 0, 10);
	apple_s2ram_sep_set = false;
}

static void apple_s2ram_clk_quiesce(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_row10); i++) {
		void __iomem *r = apple_s2ram_soce + apple_s2ram_row10[i];
		u32 v = readl(r);

		apple_s2ram_row10_old[i] = v;
		writel(v & ~BIT(28), r);
		apple_s2ram_row10_seen[i] = apple_s2ram_poll_1ms(r, 0xf0, (v & 0xf) << 4);
	}
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_row11); i++) {
		void __iomem *r = apple_s2ram_ckg + apple_s2ram_row11[i];
		u32 v = readl(r);

		apple_s2ram_row11_old[i] = v;
		writel((v & 0x70ffffff) | 0x80000000, r);
		apple_s2ram_row11_seen[i] = apple_s2ram_poll_1ms(r, BIT(30), 0);
	}
	apple_s2ram_clk_set = true;
}

/* Last first, as they were */
static void apple_s2ram_clk_restore(void)
{
	int i;

	for (i = ARRAY_SIZE(apple_s2ram_row11) - 1; i >= 0; i--) {
		void __iomem *r = apple_s2ram_ckg + apple_s2ram_row11[i];

		writel(apple_s2ram_row11_old[i], r);
		apple_s2ram_poll_1ms(r, BIT(30), 0);
	}
	for (i = ARRAY_SIZE(apple_s2ram_row10) - 1; i >= 0; i--)
		writel(apple_s2ram_row10_old[i], apple_s2ram_soce + apple_s2ram_row10[i]);
	apple_s2ram_clk_set = false;
}

/* XNU's order: the parked secondaries into their sleep WFI, each acked, 10 ms at most */
static void apple_s2ram_secondaries_down(void)
{
	unsigned int cpu;
	u64 t;

	if (apple_s2ram_dry()) {
		/* the observer alone; the others stay parked */
		WRITE_ONCE(apple_s2ram_late_go, true);
		dsb(ish);
		t = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 100;
		while (!cpumask_test_cpu(apple_s2ram_obs, &apple_cpus_late_deep) && read_sysreg(cntvct_el0) < t)
			cpu_relax();
		return;
	}
	if ((apple_s2ram & (S2RAM_SEC_DEEP | S2RAM_SEC_LATE)) != (S2RAM_SEC_DEEP | S2RAM_SEC_LATE))
		return;
	WRITE_ONCE(apple_s2ram_late_go, true);
	dsb(ish);
	for_each_cpu(cpu, &apple_cpus_parked)
		apple_cpu_ipi(cpu);
	t = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 100;
	while (!cpumask_equal(&apple_cpus_late_deep, &apple_cpus_parked) && read_sysreg(cntvct_el0) < t)
		cpu_relax();
}

/*
 * [tr] dbg 32, an awake rung (the WFIs returned): each PS word whose controls (target, DEV_DISABLE, auto) the S2R
 * sequencer changed during the WFIs gets Linux's back, as the PMGR driver writes them, all first and then each waited
 * for (10 ms), so that the resume finds its blocks powered; one whose block went off with its controls unchanged
 * is only counted. The clusters' targets the same.
 */
#define APPLE_S2RAM_PS_CTL	(GENMASK(3, 0) | BIT(10) | BIT(28))
#define APPLE_S2RAM_PS_W1C	(BIT(11) | BIT(12) | BIT(31))
static void apple_s2ram_ps_putback(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++) {
		u32 b = apple_s2ram_psallv[1][i], c = apple_s2ram_psallv[2][i];

		if (!apple_s2ram_psallm[i])
			continue;
		if ((b ^ c) & APPLE_S2RAM_PS_CTL) {
			writel((c & ~(APPLE_S2RAM_PS_CTL | APPLE_S2RAM_PS_W1C)) | (b & APPLE_S2RAM_PS_CTL),
			       apple_s2ram_psallm[i]);
			apple_s2ram_restored++;
		} else if ((b & 0xf0) && !(c & 0xf0)) {
			apple_s2ram_dropped++;
		}
	}
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++) {
		u32 b = apple_s2ram_psallv[1][i], c = apple_s2ram_psallv[2][i];

		if (apple_s2ram_psallm[i] && ((b ^ c) & APPLE_S2RAM_PS_CTL))
			apple_s2ram_psallr[i] = apple_s2ram_poll_ms(apple_s2ram_psallm[i], 0xf0, (b & 0xf) << 4, 10);
	}
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ps); i++) {
		u32 b = apple_s2ram_psv[1][i], c = apple_s2ram_psv[2][i];

		if (apple_s2ram_psm[i] && !strncmp(apple_s2ram_ps[i].n, "CLU", 3) && ((b ^ c) & 0xf))
			writel((c & ~0xf) | (b & 0xf), apple_s2ram_psm[i]);
	}
}

/* b46: a power word to macOS's two values in turn, then its actual state waited for 0 (10 ms); the last read */
static u32 apple_s2ram_ps_lower(void __iomem *r, u32 first, u32 second)
{
	u64 end;
	u32 v;

	writel(first, r);
	writel(second, r);
	end = read_sysreg(cntvct_el0) + read_sysreg(cntfrq_el0) / 100;
	while (((v = readl(r)) & 0xf0) && read_sysreg(cntvct_el0) < end)
		cpu_relax();
	return v;
}

/*
 * b46 1: the PMP's domain, then (10.68 ms later, as macOS) its SRAM's, off; each only from the value #843 read, the
 * flags macOS's second write clears (WAS_PWRGATED, WAS_CLKGATED, bits 9:8) aside. PMS_SRAM is read after the wait:
 * it may follow the PMP's domain down by itself (seen on an M3 Pro; not verified here), and macOS's first write (target 0xF) would
 * then power it up again.
 */
static void apple_s2ram_pmp_off(void)
{
	void __iomem *pms = apple_s2ram_pmpps + APPLE_S2RAM_PMS_OFF;

	apple_s2ram_pmp_seen[0] = readl(apple_s2ram_pmpps);
	apple_s2ram_pmp_seen[1] = apple_s2ram_pmp_seen[2] = apple_s2ram_pmp_seen[3] = ~0U;
	if ((apple_s2ram_pmp_seen[0] & ~0x300U) != APPLE_S2RAM_PMP_WAS)
		return;
	apple_s2ram_pmp_lowered = true;
	apple_s2ram_pmp_seen[1] = apple_s2ram_ps_lower(apple_s2ram_pmpps, 0x0f0f00ff, 0x0f0f03f0);
	if (apple_s2ram_pmp_seen[1] & 0xf0)
		return;
	udelay(10680);
	apple_s2ram_pmp_seen[2] = readl(pms);
	if ((apple_s2ram_pmp_seen[2] & ~0x300U) != APPLE_S2RAM_PMS_WAS)
		return;
	apple_s2ram_pmp_seen[3] = apple_s2ram_ps_lower(pms, 0x0000000f, 0x00000300);
}

/* b46 2: quiesceHW's _enableKeepAlive(0), both windows; @on puts back what it found */
static void apple_s2ram_keepalive(bool on)
{
	unsigned int w, i;

	if (!on)
		apple_s2ram_ka_nonzero = 0;
	for (w = 0; w < ARRAY_SIZE(apple_s2ram_ka); w++) {
		for (i = 0; i < APPLE_S2RAM_KA_N; i++) {
			void __iomem *r = apple_s2ram_ka[w] + i * APPLE_S2RAM_KA_STRIDE;

			if (on) {
				writel(apple_s2ram_ka_saved[w][i], r);
				continue;
			}
			apple_s2ram_ka_saved[w][i] = readl(r);
			if (apple_s2ram_ka_saved[w][i])
				apple_s2ram_ka_nonzero++;
			writel(0, r);
		}
	}
	apple_s2ram_ka_set = !on;
}

/* b47 4: the CPU clusters' (and DISPINT's) device requests off, as quiesceACC; @on puts back what it found */
static void apple_s2ram_psreq_sleep(bool on, bool disp)
{
	if (on) {
		writeq(apple_s2ram_psreq[0], apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
		apple_s2ram_psreq_set = false;
		return;
	}
	apple_s2ram_psreq[2] = readq(apple_s2ram_ptd + APPLE_S2RAM_PTD_STATUS);
	apple_s2ram_psreq[0] = readq(apple_s2ram_ptd + APPLE_S2RAM_PSREQ_RD);
	if (apple_s2ram_b46 & S2RAM_B46_PTD0) {
		/*
		 * b46 65536: the word written whole, 0, as Aurora's merged M3 Max entry leaves it
		 * (aurora linux#6131, sleep-t6031.h t6031_cpm_entry_p0): read-modify-write here
		 * kept bits 13 and 33 (0x200002000, builds 47-63), which the stopped PMP never
		 * withdraws. The actual follows the request (their wait, 10 ms here).
		 */
		writeq(0, apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
		readq_poll_timeout_atomic(apple_s2ram_ptd + APPLE_S2RAM_PTD_ACTUAL,
					  apple_s2ram_psreq[3], !apple_s2ram_psreq[3], 10, 10000);
	} else if (apple_s2ram_b46 & S2RAM_B46_AUX) {
		/* b72 33554432: P0's and P1's bits alone, as their passing entry leaves it before the PMP's stop */
		u64 want = BIT_ULL(11) | BIT_ULL(12);

		writeq(want, apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
		readq_poll_timeout_atomic(apple_s2ram_ptd + APPLE_S2RAM_PTD_ACTUAL,
					  apple_s2ram_psreq[3], apple_s2ram_psreq[3] == want, 10, 10000);
	} else {
		writeq(apple_s2ram_psreq[0] & ~(APPLE_S2RAM_PSREQ_CLU | (disp ? APPLE_S2RAM_PSREQ_DISP : 0)),
		       apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
	}
	apple_s2ram_psreq[1] = readq(apple_s2ram_ptd + APPLE_S2RAM_PSREQ_RD);
	apple_s2ram_psreq_set = true;
}

/*
 * b73 134217728: the audio clusters' four clock switches (ADT mca-switch, reg 2) at source 0. iBoot leaves them on
 * NCO0-3 (sources 5-8), and Linux stops an NCO nobody plays through, so a switch can stay busy (bit 30) for good:
 * MCA2's reads 0xc7100000 awake on r261's base. A switch needs its old source running to leave it, so the NCO runs
 * meanwhile, as Aurora's entry does. macOS parks them on the M3 Pro (its capture, by their notes).
 */
#define APPLE_S2RAM_MCASW	0x118		/* from APPLE_S2RAM_CKG_PA */
#define APPLE_S2RAM_NCO_PA	0x29003c000ULL	/* a control word every 0x4000, bit 31 its enable (clk-apple-nco) */
static void __iomem *apple_s2ram_nco;
static u32 apple_s2ram_mcasw_was[4];
static bool apple_s2ram_mcasw_set, apple_s2ram_mcasw_bad;

static void apple_s2ram_mcasw_park(void)
{
	unsigned int i;

	apple_s2ram_mcasw_bad = false;
	for (i = 0; i < 4; i++) {
		void __iomem *r = apple_s2ram_ckg + APPLE_S2RAM_MCASW + 4 * i, *n = NULL;
		u32 v = readl(r), src = FIELD_GET(GENMASK(27, 24), v), nco = 0;

		apple_s2ram_mcasw_was[i] = v;
		if (src >= 5 && src <= 8) {
			n = apple_s2ram_nco + (src - 5) * 0x4000;
			nco = readl(n);
			writel(nco | BIT(31), n);
		}
		writel(0, r);
		if (apple_s2ram_poll_ms(r, BIT(30), 0, 1) & BIT(30))
			apple_s2ram_mcasw_bad = true;
		if (n)
			writel(nco, n);
	}
	apple_s2ram_mcasw_set = true;
}

static void apple_s2ram_mcasw_back(void)
{
	unsigned int i;

	for (i = 0; apple_s2ram_mcasw_set && i < 4; i++)
		writel(apple_s2ram_mcasw_was[i] & ~BIT(30), apple_s2ram_ckg + APPLE_S2RAM_MCASW + 4 * i);
	apple_s2ram_mcasw_set = false;
}

/*
 * b73 67108864: the device requests withdrawn while the PMP runs, its answer awaited, and only then its sleep. Its
 * driver's late suspend put it to sleep before genpd's and this file's power-offs, so AGX (13), DISPINT (16) and ANS
 * (33) stood requested and answered in every entry of builds 45-72 (0x200013800 against 0x200013c00 awake, r268); a
 * stopped PMP never withdraws. Aurora's passing M3 Max entry: the displays' and media's bits off, then 0x1800, each
 * with its answer, the slots at no demand, the PMP's sleep, 0 once the clusters are down.
 */
#define APPLE_S2RAM_PSREQ_AGX	BIT_ULL(13)
#define APPLE_S2RAM_PSREQ_BLOCKS	(GENMASK_ULL(23, 16) | GENMASK_ULL(29, 27))
#define APPLE_S2RAM_PMP_ASC_PA	0x290c00044ULL	/* the PMP's CPU_CONTROL: RUN 4, 5 with it (pmp.rs, asc_run) */
static struct apple_rtkit *apple_s2ram_pmp_rtk;
static int (*apple_s2ram_pmp_sleep_fn)(struct apple_rtkit *rtk);
static void __iomem *apple_s2ram_pmp_asc;
/*
 * Its status, what the AON engine's program 0x20 waits on with no timeout for bit 1 (stopped; bit 0 idle, set in its naps
 * too). macOS's stopCPU (AppleA7IOP 0xfffffe0008c26110, _isIdle 0xfffffe0008c22580) reads the same word after the ack, up
 * to ten times more 1 ms apart until one of the two bits is set, and panics past that; only then RUN goes.
 */
#define APPLE_S2RAM_PMP_STAT_PA	0x290c08000ULL
#define APPLE_S2RAM_PMP_IDLE	BIT(0)
#define APPLE_S2RAM_PMP_STOPPED	BIT(1)
static void __iomem *apple_s2ram_pmp_stat;
/* [tr] that word right after the ack, after the wait, after RUN went, just before the timer (0: not read): mark 0x1ae */
static u32 apple_s2ram_pmp_stat_seen[4];
static bool apple_s2ram_pmp_bad;	/* a withdrawal or the sleep went unanswered */

/*
 * The PMP's SRAM. macOS copies the segments iBoot flagged, __DATA alone, to DRAM once the CPU is stopped (saveSRAM,
 * RTBuddy_273 0xfffffe000b7d6604) and back before it runs again (restoreSRAM 0xfffffe000b7d66c8), 32 bits at a time. The
 * firmware's reset code looks at the warm word (t6031pmp_273 0x1000414): 0xcafe4b0b, which its sleep writes (0x1002338),
 * starts it on the context in __DATA; 0xbaadf1ac, there while it runs, ends in a loop; anything else is a cold start.
 */
#define APPLE_S2RAM_PMP_SRAM_PA		0x290700000ULL
#define APPLE_S2RAM_PMP_TEXT_SZ		0x58000
#define APPLE_S2RAM_PMP_DATA_SZ		0xa2000
#define APPLE_S2RAM_PMP_WARM_OFF	0x2bc18		/* in __DATA */
#define APPLE_S2RAM_PMP_WARM		0xcafe4b0bU
static void __iomem *apple_s2ram_pmp_sram;
static u32 *apple_s2ram_pmp_copy;	/* __TEXT, then __DATA */
static bool apple_s2ram_pmp_saved;
static struct {
	u32 warm, text_bad, text_first, data_bad, copy_us;
	u32 text_crc[2];
	u64 status;	/* PMP-STATUS once it sleeps: 0 if it took the AP's 0x201 (macOS's reads 0 there) */
} apple_s2ram_pmp_facts;

/* The value of apple_s2ram_pmp_up while a suspend to RAM is under way, 0 otherwise */
unsigned int apple_s2ram_pmp_way(void)
{
	return apple_s2ram_entering ? apple_s2ram_pmp_up : 0;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_way);

/* The words of the SRAM from @from to @to that are not the copy's; the first one's offset in @first */
static u32 apple_s2ram_pmp_compare(u32 from, u32 to, u32 *first, u32 *crc)
{
	u32 o, n = 0;

	for (o = from; o < to; o += 4) {
		u32 v = readl_relaxed(apple_s2ram_pmp_sram + o);

		if (crc)
			*crc = crc32_le(*crc, (u8 *)&v, 4);
		if (v != apple_s2ram_pmp_copy[o / 4] && !n++ && first)
			*first = o;
	}
	return n;
}

/* The copy, with the PMP's CPU stopped; __TEXT's only where it is compared */
void apple_s2ram_pmp_save(void)
{
	u32 o = apple_s2ram_pmp_way() >= APPLE_S2RAM_PMP_UP_TEXT ? 0 : APPLE_S2RAM_PMP_TEXT_SZ;
	u64 t = read_sysreg(cntvct_el0);

	if (!apple_s2ram_pmp_way() || !apple_s2ram_pmp_copy || !apple_s2ram_pmp_sram)
		return;
	for (; o < APPLE_S2RAM_PMP_TEXT_SZ + APPLE_S2RAM_PMP_DATA_SZ; o += 4)
		apple_s2ram_pmp_copy[o / 4] = readl_relaxed(apple_s2ram_pmp_sram + o);
	apple_s2ram_pmp_facts.copy_us = div_u64((read_sysreg(cntvct_el0) - t) * USEC_PER_SEC, read_sysreg(cntfrq_el0));
	apple_s2ram_pmp_facts.warm = apple_s2ram_pmp_copy[(APPLE_S2RAM_PMP_TEXT_SZ + APPLE_S2RAM_PMP_WARM_OFF) / 4];
	apple_s2ram_pmp_facts.status = apple_s2ram_ptd ? readq(apple_s2ram_ptd + APPLE_S2RAM_PTD_STATUS) : ~0ULL;
	apple_s2ram_pmp_saved = true;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_save);

/* This suspend stopped the PMP's CPU, and its SRAM was copied */
bool apple_s2ram_pmp_stopped(void)
{
	return apple_s2ram_pmp_saved;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_stopped);

/*
 * The PMP's SRAM made ready for RUN: __TEXT compared after a real sleep, then __DATA written back and read again. Its
 * CPU stands still. NULL, or what ends the way back here.
 */
const char *apple_s2ram_pmp_restore(void)
{
	u32 o;

	if (apple_s2ram_slept && !apple_s2ram_pmp_powered)
		return "its power words did not answer";
	if (!apple_s2ram_pmp_saved)
		return "its SRAM was not copied";
	if (apple_s2ram_pmp_facts.warm != APPLE_S2RAM_PMP_WARM)
		return "it did not go to sleep for a warm start";
	if (apple_s2ram_slept) {
		if (apple_s2ram_pmp_up < APPLE_S2RAM_PMP_UP_TEXT)
			return "its power words are up, the end asked for";
		apple_s2ram_pmp_facts.text_crc[0] = crc32_le(~0U, (u8 *)apple_s2ram_pmp_copy, APPLE_S2RAM_PMP_TEXT_SZ);
		apple_s2ram_pmp_facts.text_crc[1] = ~0U;
		apple_s2ram_pmp_facts.text_bad = apple_s2ram_pmp_compare(0, APPLE_S2RAM_PMP_TEXT_SZ,
									 &apple_s2ram_pmp_facts.text_first,
									 &apple_s2ram_pmp_facts.text_crc[1]);
		if (apple_s2ram_pmp_facts.text_bad)
			return "its __TEXT is not the one of before";
		if (apple_s2ram_pmp_up < APPLE_S2RAM_PMP_UP_RUN)
			return "its __TEXT is the one of before, the end asked for";
	}
	for (o = APPLE_S2RAM_PMP_TEXT_SZ; o < APPLE_S2RAM_PMP_TEXT_SZ + APPLE_S2RAM_PMP_DATA_SZ; o += 4)
		writel_relaxed(apple_s2ram_pmp_copy[o / 4], apple_s2ram_pmp_sram + o);
	/* macOS does not read it again: that the SRAM took it is not known yet */
	apple_s2ram_pmp_facts.data_bad = apple_s2ram_pmp_compare(APPLE_S2RAM_PMP_TEXT_SZ,
								 APPLE_S2RAM_PMP_TEXT_SZ + APPLE_S2RAM_PMP_DATA_SZ,
								 NULL, NULL);
	return apple_s2ram_pmp_facts.data_bad ? "its SRAM did not take __DATA" : NULL;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_restore);

/* The end of its way back: @why is NULL when its firmware runs again, else what ended it (and @err), the PMP down */
void apple_s2ram_pmp_end(const char *why, int err)
{
	WRITE_ONCE(apple_s2ram_pmp_gone, why);
	pr_info("apple_s2ram: the PMP %s, apple_s2ram_pmp_up %u: %s (%d); PMP-STATUS %#llx asleep, warm word %#x, the copy %u us, __TEXT %u words changed (the first +%#x, CRC %#x, %#x), __DATA %u not taken\n",
		why ? "stays down" : "is back", apple_s2ram_pmp_up, why ?: "its firmware answers", err,
		apple_s2ram_pmp_facts.status, apple_s2ram_pmp_facts.warm, apple_s2ram_pmp_facts.copy_us,
		apple_s2ram_pmp_facts.text_bad,
		apple_s2ram_pmp_facts.text_first, apple_s2ram_pmp_facts.text_crc[0], apple_s2ram_pmp_facts.text_crc[1],
		apple_s2ram_pmp_facts.data_bad);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_end);

/*
 * [tr] A way back that failed after RUN, the PMP's power on: how far its firmware came. The warm word is 0xbaadf1ac once
 * it took its context (0x10024a8), if its cache wrote it back. Its syslog and crashlog print themselves (rtkit.c).
 */
void apple_s2ram_pmp_tr(u32 cpu, bool crashed)
{
	pr_info("apple_s2ram: [tr] the PMP: PMP-STATUS %#llx, its answer %#llx to %#llx, CPU status %#x, warm word %#x, %s\n",
		apple_s2ram_ptd ? readq(apple_s2ram_ptd + APPLE_S2RAM_PTD_STATUS) : ~0ULL,
		apple_s2ram_ptd ? readq(apple_s2ram_ptd + APPLE_S2RAM_PTD_ACTUAL) : ~0ULL,
		apple_s2ram_ptd ? readq(apple_s2ram_ptd + APPLE_S2RAM_PSREQ_RD) : ~0ULL, cpu,
		readl(apple_s2ram_pmp_sram + APPLE_S2RAM_PMP_TEXT_SZ + APPLE_S2RAM_PMP_WARM_OFF),
		crashed ? "crashed" : "no crash");
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_tr);

/* In ->begin, before anything sleeps: 0, or an error that refuses the entry */
static int apple_s2ram_pmp_begin(void)
{
	const unsigned int need = S2RAM_PMP_SLEEP | S2RAM_PMP_STOP;

	apple_s2ram_pmp_saved = false;
	apple_s2ram_pmp_powered = false;
	memset(&apple_s2ram_pmp_facts, 0, sizeof(apple_s2ram_pmp_facts));
	if (!apple_s2ram_pmp_up)
		return 0;
	if (apple_s2ram_pmp_up > APPLE_S2RAM_PMP_UP_ALL || (apple_s2ram & need) != need ||
	    (apple_s2ram_b46 & S2RAM_B46_PMP_OFF) || !apple_s2ram_pmp_sram || !apple_s2ram_pmpps ||
	    (apple_s2ram_pmp_up == APPLE_S2RAM_PMP_UP_DRY && (!(apple_s2ram & S2RAM_BOOT_AWAKE) || apple_s2ram_b46))) {
		pr_err("apple_s2ram: apple_s2ram_pmp_up %u refused with flags %#x and b46 %#x: at most 5, flags 512 and 2097152, no b46 1; 1 needs flag 32 and b46 0\n",
		       apple_s2ram_pmp_up, apple_s2ram, apple_s2ram_b46);
		return -EINVAL;
	}
	if (!apple_s2ram_pmp_copy)
		apple_s2ram_pmp_copy = vmalloc(APPLE_S2RAM_PMP_TEXT_SZ + APPLE_S2RAM_PMP_DATA_SZ);
	return apple_s2ram_pmp_copy ? 0 : -ENOMEM;
}

bool apple_s2ram_pmp_later(struct apple_rtkit *rtk, int (*sleep)(struct apple_rtkit *rtk))
{
	bool take = (apple_s2ram_b46 & S2RAM_B46_PMPLATE) && apple_s2ram_el1_due() && apple_s2ram_ptd &&
		    apple_s2ram_pmp_asc && apple_s2ram_pmp_stat;

	apple_s2ram_pmp_sleep_fn = sleep;
	apple_s2ram_pmp_rtk = take ? rtk : NULL;
	return take;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_later);

static void apple_s2ram_psreq_put(u64 want, u64 mask)
{
	u64 v;

	writeq(want, apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
	if (readq_poll_timeout_atomic(apple_s2ram_ptd + APPLE_S2RAM_PTD_ACTUAL, v, !((v ^ want) & mask), 10, 10000))
		apple_s2ram_pmp_bad = true;
	apple_s2ram_psreq[3] = v;
}

static void apple_s2ram_psreq_withdraw(bool disp)
{
	u64 req = readq(apple_s2ram_ptd + APPLE_S2RAM_PSREQ_RD), keep = 0;

	apple_s2ram_pmp_bad = false;
	apple_s2ram_psreq[2] = readq(apple_s2ram_ptd + APPLE_S2RAM_PTD_STATUS);
	apple_s2ram_psreq[0] = req;
	/* a block still powered keeps its request: the PMP may take its supply */
	if (!disp)
		keep |= req & APPLE_S2RAM_PSREQ_DISP;
	if (!READ_ONCE(apple_s2ram_gpu_off))
		keep |= req & APPLE_S2RAM_PSREQ_AGX;
	if (keep)
		apple_s2ram_pmp_bad = true;
	req &= ~(APPLE_S2RAM_PSREQ_BLOCKS & ~keep);
	apple_s2ram_psreq_put(req, APPLE_S2RAM_PSREQ_BLOCKS);
	/* EACC0 (10) is answered though never requested here: P0's and P1's stay until their clusters go */
	apple_s2ram_psreq_put(BIT_ULL(11) | BIT_ULL(12) | keep, ~APPLE_S2RAM_PSREQ_CLU);
	apple_s2ram_psreq[1] = readq(apple_s2ram_ptd + APPLE_S2RAM_PSREQ_RD);
	apple_s2ram_psreq_set = true;
}

/*
 * b81 2: AppleA7IOP's stop of the SIO's CPU (RTBuddy 0xfffffe000b7d10a4), its words answering only while SIO_CPU is on:
 * the outbox's enable, then CPU_CONTROL's RUN, written twice as macOS does.
 */
#define APPLE_S2RAM_SIO_CPU_PS		0x292280210ULL
#define APPLE_S2RAM_SIO_CTL_PA		0x391c00044ULL
#define APPLE_S2RAM_SIO_OUTBOX_PA	0x391c08114ULL
static void __iomem *apple_s2ram_sio_ps, *apple_s2ram_sio_ctl, *apple_s2ram_sio_outbox;

static void apple_s2ram_sio_stop(void)
{
	if (!apple_s2ram_sio_ps || !apple_s2ram_sio_ctl || !apple_s2ram_sio_outbox ||
	    (readl(apple_s2ram_sio_ps) & GENMASK(7, 4)) != GENMASK(7, 4))
		return;
	writel(readl(apple_s2ram_sio_outbox) & ~BIT(0), apple_s2ram_sio_outbox);
	writel(readl(apple_s2ram_sio_ctl) & ~BIT(4), apple_s2ram_sio_ctl);
	writel(readl(apple_s2ram_sio_ctl) & ~BIT(4), apple_s2ram_sio_ctl);
}

/* b81 256: WD0's control, after PCIe's and ANS's words */
static void apple_s2ram_wd0_off(void)
{
	if (apple_s2ram_b81_on(S2RAM_B81_WD0) && (apple_s2ram & S2RAM_WD_OFF) && apple_s2ram_wdt && apple_s2ram_dl)
		writel(0, apple_s2ram_wdt + APPLE_WDT_WD0_CTRL);
}

static void apple_s2ram_pmp_sleep(void)
{
	u32 v;

	memset(apple_s2ram_pmp_stat_seen, 0, sizeof(apple_s2ram_pmp_stat_seen));
	if (apple_s2ram_pmp_sleep_fn(apple_s2ram_pmp_rtk)) {
		apple_s2ram_pmp_bad = true;
		return;
	}
	if (apple_s2ram & S2RAM_PMP_STOP) {
		v = readl(apple_s2ram_pmp_stat);
		apple_s2ram_pmp_stat_seen[0] = v;
		/* the copy of its SRAM needs it still, whatever the engine needs */
		if (!apple_s2ram_b81_on(S2RAM_B81_LEAVE_IDLE) || apple_s2ram_pmp_way()) {
			/* macOS's bound; bit 1, as the engine needs it, but bit 0 alone lets it go on as macOS would */
			v = apple_s2ram_poll_ms(apple_s2ram_pmp_stat, APPLE_S2RAM_PMP_STOPPED, APPLE_S2RAM_PMP_STOPPED, 10);
			if (!(v & (APPLE_S2RAM_PMP_STOPPED | APPLE_S2RAM_PMP_IDLE))) {
				apple_s2ram_pmp_bad = true;
				return;
			}
		}
		apple_s2ram_pmp_stat_seen[1] = v;
		writel(readl(apple_s2ram_pmp_asc) & ~BIT(4), apple_s2ram_pmp_asc);
		writel(readl(apple_s2ram_pmp_asc) & ~BIT(5), apple_s2ram_pmp_asc);
		apple_s2ram_pmp_stat_seen[2] = readl(apple_s2ram_pmp_stat);
		apple_s2ram_pmp_save();
	}
}

/* b47 8: quiesceSOCDPE's bit 0 off at each channel's three words; @on puts them back as restoreSOCDPE */
static void apple_s2ram_socdpe_quiesce(bool on)
{
	unsigned int n, i;

	if (!on)
		apple_s2ram_socdpe_on = 0;
	for (n = 0; n < APPLE_S2RAM_SOCDPE_N; n++) {
		for (i = 0; i < ARRAY_SIZE(apple_s2ram_socdpe_reg); i++) {
			unsigned int k = on ? ARRAY_SIZE(apple_s2ram_socdpe_reg) - 1 - i : i;
			void __iomem *r = apple_s2ram_socdpe + APPLE_S2RAM_SOCDPE_OFF(n) + apple_s2ram_socdpe_reg[k];

			if (on) {
				writel(apple_s2ram_socdpe_saved[n][k], r);
				continue;
			}
			apple_s2ram_socdpe_saved[n][k] = readl(r);
			if (apple_s2ram_socdpe_saved[n][k] & 1)
				apple_s2ram_socdpe_on++;
			writel(apple_s2ram_socdpe_saved[n][k] & ~1U, r);
		}
	}
	apple_s2ram_socdpe_set = !on;
}

/* exported for macsmc (build 46): pmVC as syncVddCioState: 0x101 while any ATC's usb_aon target is 0xF, else 0x100 */
/* build 48: macsmc's late notice (include/linux/soc/apple/rtkit.h), its result for the report */
/* b75: ANS's and PCIe's storage words stay on through the noirq suspend (pmgr-pwrstate.c), for the last step to lower */
bool apple_s2ram_ps_hold;
int (*apple_s2ram_late_notice)(void);
EXPORT_SYMBOL_GPL(apple_s2ram_late_notice);
/* build 97: macsmc's mailbox read once more, and the first event that ends a sleep since ->prepare (rtkit.h) */
void (*apple_s2ram_late_look)(void);
EXPORT_SYMBOL_GPL(apple_s2ram_late_look);
u32 apple_s2ram_late_event;
EXPORT_SYMBOL_GPL(apple_s2ram_late_event);
bool apple_s2ram_max_waits;	/* the SMC told at the M3 Max's spacings (macsmc's handshake 256) */
EXPORT_SYMBOL_GPL(apple_s2ram_max_waits);
static int apple_s2ram_late_ret = 1;
/* [tr] build 49: the SMC's summary of the late notice (macsmc): slpa's result 15:0, the echo 31:16, its us 47:32,
 * pmVC sent 48, pmVC's result 63:56; marked 0x1a1 with the notice's return just before the WFIs */
u64 apple_s2ram_late_info;
EXPORT_SYMBOL_GPL(apple_s2ram_late_info);
#define APPLE_S2RAM_IDLE_TO_COMMIT_US	9510
#define APPLE_S2RAM_IDLE_TO_COMMIT_MAX_US	50000	/* the M3 Max's (macsmc's handshake 256) */

/* b50 64 and 128: the words left clock-gated since boot, in the order they are lowered (children first); b51 256: AES
 * (its parent SIO stays on) and APCIE_PHY_SW, words that are on and that macOS's M3 Pro has off at its commit; b52 512:
 * NUB_OCLA in the always-on die, which macOS's boot writes off at 1.9 s and its M3 Pro has off at its commit (the DT
 * keeps it on: its ADT flags have bit 3) */
static const u64 apple_s2ram_lower_pa[] = {
	/* 64: ATC3_USB (its parents ATC3_USB_AON and ATC3_COMMON already off), ATC0-3_COMMON_DP */
	0x2a0280158ULL, 0x2a02800a8ULL, 0x2a02800b0ULL, 0x2a02800b8ULL, 0x2a02800c0ULL,
	/* 128: FPWM1-2, I2C5, DPA1-4, MCA3, PMGR_SOC_OCLA, MSG */
	0x292280220ULL, 0x292280228ULL, 0x292280258ULL, 0x292280330ULL, 0x292280338ULL, 0x292280340ULL,
	0x292280348ULL, 0x292280500ULL, 0x292800130ULL, 0x292800168ULL,
	/* 256: AES, APCIE_PHY_SW */
	0x292280290ULL, 0x292280580ULL,
	/* 512: NUB_OCLA */
	0x2a02800a0ULL,
};
#define APPLE_S2RAM_LOWER_ATC	5
#define APPLE_S2RAM_LOWER_GATED	15
#define APPLE_S2RAM_LOWER_AESPHY	17
#define APPLE_S2RAM_LOWER_N	ARRAY_SIZE(apple_s2ram_lower_pa)
/* pmgr-pwrstate's off write clears these, and sets the target 0 */
#define APPLE_S2RAM_PS_OFF_CLR	(BIT(28) | BIT(12) | BIT(10) | BIT(9) | BIT(8) | 0xf)
static void __iomem *apple_s2ram_lower[APPLE_S2RAM_LOWER_N];
static u32 apple_s2ram_lower_old[APPLE_S2RAM_LOWER_N];
/* [tr] the words lowered (bit i), the waits that timed out, the first one's index << 32 | its word: mark 0x1a2 */
static u32 apple_s2ram_lowered, apple_s2ram_lower_to;
static u64 apple_s2ram_lower_first;

static void apple_s2ram_lower_words(void)
{
	unsigned int i;

	apple_s2ram_lowered = 0;
	apple_s2ram_lower_to = 0;
	apple_s2ram_lower_first = 0;
	for (i = 0; i < APPLE_S2RAM_LOWER_N; i++) {
		u32 v;

		if (!apple_s2ram_lower[i] ||
		    !(apple_s2ram_b46 & (i < APPLE_S2RAM_LOWER_ATC ? S2RAM_B46_ATC :
					 i < APPLE_S2RAM_LOWER_GATED ? S2RAM_B46_GATED :
					 i < APPLE_S2RAM_LOWER_AESPHY ? S2RAM_B46_AESPHY : S2RAM_B46_OCLA)) ||
		    apple_s2ram_b81_on(S2RAM_B81_LEAVE_PS) ||
		    (apple_s2ram_lower_pa[i] == 0x292280290ULL && apple_s2ram_b81_on(S2RAM_B81_LEAVE)))
			continue;
		v = readl(apple_s2ram_lower[i]);
		apple_s2ram_lower_old[i] = v;
		if (!(v & 0xff) || (v & BIT(31)))
			continue;
		writel(v & ~APPLE_S2RAM_PS_OFF_CLR, apple_s2ram_lower[i]);
		apple_s2ram_lowered |= BIT(i);
		v = apple_s2ram_poll_1ms(apple_s2ram_lower[i], 0xf0, 0);
		if ((v & 0xf0) && !apple_s2ram_lower_to++)
			apple_s2ram_lower_first = (u64)i << 32 | v;
	}
}

/*
 * b46 2097152 (build 71): the AOP's 31 power words and the MTP's 11 off, in the order and with the writes of iBoot's own
 * halt (27.3, sub_10071AD5618, sub_10071AD5258, sub_10071AFA4BC): AUTO_ENABLE cleared, the target 0, the actual state
 * waited for before the next word. iBoot's wait has no end; ours is 1 ms. macOS sleeps with both running: a diagnosis of
 * who keeps the memory or the SoC busy. The keyboard, the trackpad and the sensors are gone until a reset.
 */
static const u64 apple_s2ram_halt_pa[] = {
	0x2a02840e0ULL, 0x2a02840b8ULL, 0x2a02840c0ULL, 0x2a02840c8ULL, 0x2a02840d0ULL,
	0x2a02840a0ULL, 0x2a02840a8ULL, 0x2a02840b0ULL, 0x2a02840d8ULL, 0x2a0284030ULL,
	0x2a0284038ULL, 0x2a0284070ULL, 0x2a0284078ULL, 0x2a0284040ULL, 0x2a0284048ULL,
	0x2a0284050ULL, 0x2a0284060ULL, 0x2a0284068ULL, 0x2a0284028ULL, 0x2a0284080ULL,
	0x2a0284058ULL, 0x2a0284088ULL, 0x2a0284098ULL, 0x2a0284090ULL, 0x2a0284020ULL,
	0x2a0284008ULL, 0x2a0284010ULL, 0x2a0284018ULL, 0x2a0284000ULL, 0x2a02840f0ULL,
	0x2a02840f8ULL, 0x2a0282020ULL, 0x2a0282018ULL, 0x2a0282010ULL, 0x2a0282008ULL,
	0x2a0282028ULL, 0x2a0282030ULL, 0x2a0282038ULL, 0x2a0282040ULL, 0x2a0282050ULL,
	0x2a0282048ULL, 0x2a0282000ULL,
};
#define APPLE_S2RAM_HALT_PA	0x2a0282000ULL	/* pmgr_mini: the MTP's words at +0x0, the AOP's at +0x2000 */
#define APPLE_S2RAM_HALT_SZ	0x2100
static void __iomem *apple_s2ram_halt;
/* [tr] the waits that timed out, the first one's index << 32 | its word */
static u32 apple_s2ram_halt_to;
static u64 apple_s2ram_halt_first;

static void apple_s2ram_halt_words(void)
{
	unsigned int i;

	apple_s2ram_halt_to = 0;
	apple_s2ram_halt_first = 0;
	for (i = 0; apple_s2ram_halt && i < ARRAY_SIZE(apple_s2ram_halt_pa); i++) {
		void __iomem *r = apple_s2ram_halt + (apple_s2ram_halt_pa[i] - APPLE_S2RAM_HALT_PA);
		u32 v;

		writel(readl(r) & ~BIT(28), r);
		writel(readl(r) & ~0xf, r);
		v = apple_s2ram_poll_1ms(r, 0xf0, 0);
		if ((v & 0xf0) && !apple_s2ram_halt_to++)
			apple_s2ram_halt_first = (u64)i << 32 | v;
	}
}

/*
 * b63 16384: the keyboard's light as the owner's witness. The LED core turns every pwm-leds light off at the
 * devices' suspend (LED_CORE_SUSPENDRESUME), and genpd may power FPWM0's domain down after it, so the light went dark
 * with the screen and could not show when the engine powers FPWM0 off after its bit-2 wait. Just before the commit,
 * FPWM0's power word is written on as pmgr-pwrstate writes it (reset, DEV_DISABLE, AUTO_ENABLE, the flags and the
 * target cleared, then the target 0xF; its parent SIO stays on to the engine's wait) and the PWM's three words as
 * read at ->begin, the light at the script's 255 (pwm-apple's own writes). Then only the engine turns it off again.
 */
#define APPLE_S2RAM_FPWM0_PS_PA	0x292280218ULL	/* the DT's fpwm0 power-controller in pmgr */
#define APPLE_S2RAM_FPWM0_PA	0x391040000ULL	/* fpwm0, the keyboard light's PWM (pwm-apple) */
#define APPLE_S2RAM_PWM_CTRL	0x00
#define APPLE_S2RAM_PWM_OFF	0x18
#define APPLE_S2RAM_PWM_ON	0x1c
static void __iomem *apple_s2ram_fpwm0_ps, *apple_s2ram_fpwm0;
static u32 apple_s2ram_fpwm0_seen[3];	/* ->begin's CTRL, ON and OFF; CTRL 0: the light was off, nothing to restore */

static void apple_s2ram_witness_read(void)
{
	if (!apple_s2ram_fpwm0 || !apple_s2ram_fpwm0_ps || (readl(apple_s2ram_fpwm0_ps) & 0xf0) != 0xf0) {
		apple_s2ram_fpwm0_seen[0] = 0;
		return;
	}
	apple_s2ram_fpwm0_seen[0] = readl(apple_s2ram_fpwm0 + APPLE_S2RAM_PWM_CTRL);
	apple_s2ram_fpwm0_seen[1] = readl(apple_s2ram_fpwm0 + APPLE_S2RAM_PWM_ON);
	apple_s2ram_fpwm0_seen[2] = readl(apple_s2ram_fpwm0 + APPLE_S2RAM_PWM_OFF);
}

static void apple_s2ram_witness_on(void)
{
	u32 v;

	if (!apple_s2ram_fpwm0_seen[0])
		return;
	v = readl(apple_s2ram_fpwm0_ps) & ~(BIT(12) | BIT(10) | BIT(28) | BIT(9) | BIT(8) | 0xf);
	writel(v | 0xf, apple_s2ram_fpwm0_ps);
	v = apple_s2ram_poll_1ms(apple_s2ram_fpwm0_ps, 0xf0, 0xf0);
	if ((v & 0xf0) != 0xf0)
		return;
	writel(apple_s2ram_fpwm0_seen[1], apple_s2ram_fpwm0 + APPLE_S2RAM_PWM_ON);
	writel(apple_s2ram_fpwm0_seen[2], apple_s2ram_fpwm0 + APPLE_S2RAM_PWM_OFF);
	/* ENABLE, OUTPUT_ENABLE and UPDATE, as pwm-apple's apply, whatever ->begin read beside them */
	writel(BIT(0) | BIT(14) | BIT(5), apple_s2ram_fpwm0 + APPLE_S2RAM_PWM_CTRL);
}

/* the WFIs returned: each lowered word back to its target, AUTO_ENABLE, DEV_DISABLE and PS_RESET as read, last first */
static void apple_s2ram_lower_restore(void)
{
	unsigned int i;

	for (i = APPLE_S2RAM_LOWER_N; i-- > 0;) {
		u32 old = apple_s2ram_lower_old[i];

		if (!(apple_s2ram_lowered & BIT(i)))
			continue;
		writel((readl(apple_s2ram_lower[i]) & ~APPLE_S2RAM_PS_OFF_CLR) |
		       (old & (BIT(28) | BIT(12) | BIT(10) | 0xf)), apple_s2ram_lower[i]);
		apple_s2ram_poll_1ms(apple_s2ram_lower[i], 0xf0, (old & 0xf) << 4);
	}
}

/*
 * b53 1024: the PCIe ports 1 (the SD reader) and 0 (Wi-Fi and BT) down, in that order, as macOS's sleep does
 * (AppleEmbeddedPCIEPort::disableGated, then AppleT6031PCIePort::disablePortHardware: rda AppleEmbeddedPCIE,
 * AppleT6031PCIe; a capture of 27.2 on the M3 Pro writes the same values). Both ADT bridges carry manual-enable-s2r,
 * and pcie-apple has no suspend: the links stay in L1 with PERST# released and the clocks on. Not done: the root port's
 * command and bus numbers, the DARTs' error masks, INTR2AXI +0x20 and the root complex's PHY park. A port the driver
 * left disabled is skipped. pcie-apple's resume brings them back. While it has not, the radios' resume would reach them
 * through a disabled port with PERST# asserted and the refclk off, so an entry that returns after a port went down
 * then keeps the deadline armed and the Mac resets (apple_s2ram_way_kept()).
 */
#define APPLE_S2RAM_PCIE_PORTS		2
#define APPLE_S2RAM_PCIE_PORT_PA(p)	(0x594008000ULL + (p) * 0x1000000ULL)	/* the DT's port0, port1 */
#define APPLE_S2RAM_PCIE_PHY_PA(p)	(0x59e020000ULL + (p) * 0x4000ULL)	/* phy0, phy1: PHY_LANE_CFG at 0 */
#define APPLE_S2RAM_PCIE_LTSSM_PA(p)	(0x580000000ULL + (p) * 0x8000ULL + 0x728)	/* 00:0p.0's config 0x728 */
#define APPLE_S2RAM_PCIE_PIN_PA(p)	(0x2b3000010ULL + (p) * 4)	/* PERST#: pinctrl_ap's pins 4 and 5, low-active */
#define APPLE_S2RAM_PCIE_AXI2AF_PA	0x59c000600ULL	/* the ADT's reg[4] + 0x600 */
#define APPLE_S2RAM_PCIE_AXI2AF_DYN	BIT(16)		/* setAXI2AFDynEna, the bit m1n1 sets */
#define S2RAM_PCIE_PME_TO		0x088	/* requestPMEToBroadcast writes 0x11; bit 0 clears at the ack */
#define S2RAM_PCIE_INTSTAT		0x100
#define S2RAM_PCIE_INTMSK		0x104	/* portEnterDeepSleep masks bits 4-7 (AER) */
#define S2RAM_PCIE_GUARD		0x13c	/* bit 8 around the root port's PERST */
#define S2RAM_PCIE_LINKSTS		0x208	/* isLinkInL2: bit 6 */
#define S2RAM_PCIE_APPCLK		0x800	/* bit 0 the port's enable, bit 8 its clock's auto-disable */
#define S2RAM_PCIE_STATUS		0x804	/* bit 0 ready */
#define S2RAM_PCIE_DRAIN		0x820	/* disablePortHardware waits while bytes 0 and 2 are both non-zero */
#define S2RAM_PCIE_PERST		0x82c	/* _setRootPortPerst: bit 0 clear asserts */
static void __iomem *apple_s2ram_pcie_port[APPLE_S2RAM_PCIE_PORTS];
static void __iomem *apple_s2ram_pcie_phy[APPLE_S2RAM_PCIE_PORTS];
static void __iomem *apple_s2ram_pcie_ltssm[APPLE_S2RAM_PCIE_PORTS];
static void __iomem *apple_s2ram_pcie_pin[APPLE_S2RAM_PCIE_PORTS];
static void __iomem *apple_s2ram_pcie_axi2af;
/*
 * build 57: the port-down's PERST# read stalled the boot core with ps_gpio (pinctrl_ap's domain, pmgr1 +0x160)
 * off: genpd powers it off at suspend_noirq, before this step; macOS asserts PERST# with the GPIO block up. Build 58
 * powers it on first with apple_pmgr_ps_set()'s write (the disable, reset, auto-enable and flag bits cleared, target
 * 0xf), polled 1 ms for the actual state. The pins' registers after a power-off: not verified (the PERST# pin's
 * output may have reset).
 */
#define APPLE_S2RAM_PS_GPIO_PA		0x292800160ULL
static void __iomem *apple_s2ram_ps_gpio;
/* [tr] the word before and after, for the heartbeat */
static u64 apple_s2ram_ps_gpio_seen;

/* b75: GP, SYS_GP and PHY_SW held on, auto-PM off, while the ports go down; GE and SYS_GE with b81 16384 */
static const u32 apple_s2ram_by_hand[][2] = {
	{ (0U << 16) | 0x108, 0x0000000f }, { (0U << 16) | 0x158, 0x0f0000ff },
	{ (0U << 16) | 0x110, 0x0000024f }, { (0U << 16) | 0x540, 0x0f00030f },
	{ (0U << 16) | 0x580, 0x0f00000f },
};

static void apple_s2ram_ps_gpio_on(void)
{
	u64 f = read_sysreg(cntfrq_el0), t;
	u32 v = readl(apple_s2ram_ps_gpio), w = v;

	if (((v >> 4) & 0xf) != 0xf) {
		writel((v & ~(BIT(10) | BIT(12) | BIT(28) | GENMASK(9, 8) | GENMASK(3, 0))) | 0xf, apple_s2ram_ps_gpio);
		t = read_sysreg(cntvct_el0);
		while (w = readl(apple_s2ram_ps_gpio), ((w >> 4) & 0xf) != 0xf && read_sysreg(cntvct_el0) - t < f / 1000)
			cpu_relax();
	}
	apple_s2ram_ps_gpio_seen = v | (u64)w << 32;
}
/*
 * [tr] mark 0x1a3, a word a port: LINKSTS before (bits 15:0), the pin's word before (23:16); the waits in 100 us units,
 * 0xff timed out: the transactions' drain (31:24), the PME_Turn_Off's ack (39:32), L2 (47:40), the port's ready off
 * (55:48); the LTSSM after the guard (61:56), still S_L1_IDLE after 5 ms (62); the port taken down (63)
 */
static u64 apple_s2ram_pcie_seen[APPLE_S2RAM_PCIE_PORTS];
/* pcie-apple has put the root complex and the ports back since */
static bool apple_s2ram_pcie_up;
/*
 * 1: an entry may keep the devices on the PCI bus, as every other machine does. Their drivers then find them reset in
 * the resume, which pm_resume_via_firmware() tells (pcie-apple sets it once a lost port is back). 0 until it ran.
 */
static bool apple_s2ram_pci_keep;
core_param(apple_s2ram_pci_keep, apple_s2ram_pci_keep, bool, 0644);
static bool apple_s2ram_pcie_can;

static u64 apple_s2ram_since_100us(u64 t0, bool timed_out)
{
	u64 f = read_sysreg(cntfrq_el0);

	return timed_out ? 0xff : min_t(u64, div64_u64((read_sysreg(cntvct_el0) - t0) * 10000, f), 0xfe);
}

static void apple_s2ram_pcie_rmw(void __iomem *r, u32 clr, u32 set)
{
	writel((readl(r) & ~clr) | set, r);
}

static void apple_s2ram_pcie_down(unsigned int p)
{
	void __iomem *port = apple_s2ram_pcie_port[p], *phy = apple_s2ram_pcie_phy[p];
	u64 f = read_sysreg(cntfrq_el0), t, seen;
	u32 v;

	apple_s2ram_pcie_seen[p] = 0;
	APPLE_S2RAM_SUB(p << 8 | 1);
	if (!(readl(port + S2RAM_PCIE_APPCLK) & BIT(0)))
		return;
	APPLE_S2RAM_SUB(p << 8 | 2);
	seen = readl(port + S2RAM_PCIE_LINKSTS) & 0xffff;
	/* build 57: build 56 stalled at access 2 (port 1); the pin's read alone is 21 */
	APPLE_S2RAM_SUB(p << 8 | 21);
	seen |= (u64)(readl(apple_s2ram_pcie_pin[p]) & 0xff) << 16;
	/* the port's suspend: its refclk gating off, AER masked, PME_Turn_Off (10 ms for the ack), L2 */
	APPLE_S2RAM_SUB(p << 8 | 3);
	apple_s2ram_pcie_rmw(phy, GENMASK(31, 30), 0);
	APPLE_S2RAM_SUB(p << 8 | 4);
	apple_s2ram_pcie_rmw(port + S2RAM_PCIE_INTMSK, 0, 0xf0);
	writel(0xf0, port + S2RAM_PCIE_INTSTAT);
	APPLE_S2RAM_SUB(p << 8 | 5);
	apple_s2ram_pcie_rmw(port + S2RAM_PCIE_APPCLK, 0, BIT(8));
	writel(0x11, port + S2RAM_PCIE_PME_TO);
	APPLE_S2RAM_SUB(p << 8 | 6);
	t = read_sysreg(cntvct_el0);
	v = apple_s2ram_poll_ms(port + S2RAM_PCIE_PME_TO, BIT(0), 0, 10);
	seen |= apple_s2ram_since_100us(t, v & BIT(0)) << 32;
	APPLE_S2RAM_SUB(p << 8 | 7);
	t = read_sysreg(cntvct_el0);
	v = apple_s2ram_poll_ms(port + S2RAM_PCIE_LINKSTS, BIT(6), BIT(6), 10);
	seen |= apple_s2ram_since_100us(t, !(v & BIT(6))) << 40;
	/* setEndpointReset: PERST# (the pin is already an output: clearing DATA asserts it, as gpiod_set_value) */
	APPLE_S2RAM_SUB(p << 8 | 8);
	apple_s2ram_pcie_rmw(apple_s2ram_pcie_pin[p], BIT(0), 0);
	/* disablePortHardware */
	APPLE_S2RAM_SUB(p << 8 | 9);
	apple_s2ram_pcie_rmw(apple_s2ram_pcie_axi2af, APPLE_S2RAM_PCIE_AXI2AF_DYN, 0);
	APPLE_S2RAM_SUB(p << 8 | 10);
	t = read_sysreg(cntvct_el0);
	while (v = readl(port + S2RAM_PCIE_DRAIN), (v & 0xff) && (v & 0xff0000) && read_sysreg(cntvct_el0) - t < f / 100)
		cpu_relax();
	seen |= apple_s2ram_since_100us(t, (v & 0xff) && (v & 0xff0000)) << 24;
	APPLE_S2RAM_SUB(p << 8 | 11);
	apple_s2ram_pcie_rmw(port + S2RAM_PCIE_GUARD, 0, BIT(8));
	APPLE_S2RAM_SUB(p << 8 | 12);
	t = read_sysreg(cntvct_el0);
	while (v = readl(apple_s2ram_pcie_ltssm[p]) & 0x3f, v == 0x14 && read_sysreg(cntvct_el0) - t < f / 200)
		cpu_relax();
	seen |= (u64)v << 56 | (u64)(v == 0x14) << 62;
	APPLE_S2RAM_SUB(p << 8 | 13);
	apple_s2ram_pcie_rmw(port + S2RAM_PCIE_PERST, BIT(0), 0);
	APPLE_S2RAM_SUB(p << 8 | 14);
	apple_s2ram_pcie_rmw(port + S2RAM_PCIE_GUARD, BIT(8), 0);
	/* _disableRefclkBuffer: gating, REFCLKEN (10, then 9), the buffer off (4), the two refclk requests (0, then 1) */
	APPLE_S2RAM_SUB(p << 8 | 15);
	apple_s2ram_pcie_rmw(phy, GENMASK(31, 30), 0);
	apple_s2ram_pcie_rmw(phy, BIT(10), 0);
	apple_s2ram_pcie_rmw(phy, BIT(9), 0);
	apple_s2ram_pcie_rmw(phy, 0, BIT(4));
	apple_s2ram_pcie_rmw(phy, BIT(0), 0);
	apple_s2ram_pcie_rmw(phy, BIT(1), 0);
	/* setPortEnable(false) and its wait for STATUS_READY clear (10 ms here, no limit in macOS), AXI2AF's dynamic enable */
	APPLE_S2RAM_SUB(p << 8 | 16);
	apple_s2ram_pcie_rmw(port + S2RAM_PCIE_APPCLK, BIT(0), 0);
	APPLE_S2RAM_SUB(p << 8 | 17);
	t = read_sysreg(cntvct_el0);
	v = apple_s2ram_poll_ms(port + S2RAM_PCIE_STATUS, BIT(0), 0, 10);
	seen |= apple_s2ram_since_100us(t, v & BIT(0)) << 48;
	/*
	 * the port's interrupts the link's going down raised, acknowledged as macOS's capture writes them after the
	 * clock: the constant 0x30004200 (LINK_DOWN, bit 14, among them), no read (build 54's read of INTSTAT, with the
	 * port's clock off, is build 55's suspect: its 4095 entry stalled in this step)
	 */
	APPLE_S2RAM_SUB(p << 8 | 18);
	writel(0x30004200, port + S2RAM_PCIE_INTSTAT);
	APPLE_S2RAM_SUB(p << 8 | 19);
	apple_s2ram_pcie_rmw(apple_s2ram_pcie_axi2af, 0, APPLE_S2RAM_PCIE_AXI2AF_DYN);
	APPLE_S2RAM_SUB(p << 8 | 20);
	apple_s2ram_pcie_seen[p] = seen | BIT_ULL(63);
}

/*
 * b54 2048: the root complex's PHY parked, as AppleT6031PCIe::_disableRootComplex (rda AppleT6031PCIe
 * 0xfffffe0009ea89e8; its regions from AppleT6031PCIe::configure: the PHY reg[2] + 0x8000, Aus4L reg[3]) and macOS's M3 Pro
 * commit in a capture, after both ports are down: the PHY's sleep requests and their two
 * acknowledgements (sleep_b_big_out, bit 3; sleep_b_sml_out, bit 2), 10 ms each here (no limit in macOS). Not done:
 * its clock-gate calls and the PLLs (_quiesceClocks, PMGR calls), the GE AXI2AF.
 */
#define APPLE_S2RAM_PCIE_PHYPHY_PA	0x59e00c000ULL
#define APPLE_S2RAM_PCIE_AUS4L_PA	0x59e040000ULL
static void __iomem *apple_s2ram_pcie_phyphy, *apple_s2ram_pcie_aus4l;
/* [tr] mark 0x1a4: the PHY's +0 | +4 << 32 before; the acknowledgements' waits (100 us, 0xff timed out: bit 3's in 7:0,
 * bit 2's in 15:8), +0 after (47:16) and +4's low half after (63:48) */
static u64 apple_s2ram_pcie_park_seen[2];

static void apple_s2ram_pcie_park(void)
{
	void __iomem *phy = apple_s2ram_pcie_phyphy, *ip = apple_s2ram_pcie_aus4l;
	u64 t;
	u32 v;

	APPLE_S2RAM_SUB(0x201);
	apple_s2ram_pcie_park_seen[0] = readl(phy) | (u64)readl(phy + 4) << 32;
	udelay(10);
	apple_s2ram_pcie_rmw(phy, 0, BIT(9));
	udelay(10);
	APPLE_S2RAM_SUB(0x202);
	apple_s2ram_pcie_rmw(ip + 0x6c, 0xc, 0);
	apple_s2ram_pcie_rmw(ip + 0x7c, 0, 0x0f000000);
	udelay(5);
	APPLE_S2RAM_SUB(0x203);
	apple_s2ram_pcie_rmw(phy, 0, BIT(7));
	udelay(1);
	apple_s2ram_pcie_rmw(phy, BIT(1), 0);
	t = read_sysreg(cntvct_el0);
	v = apple_s2ram_poll_ms(phy, BIT(3), 0, 10);
	apple_s2ram_pcie_park_seen[1] = apple_s2ram_since_100us(t, v & BIT(3));
	udelay(1);
	APPLE_S2RAM_SUB(0x204);
	apple_s2ram_pcie_rmw(phy, BIT(0), 0);
	t = read_sysreg(cntvct_el0);
	v = apple_s2ram_poll_ms(phy, BIT(2), 0, 10);
	apple_s2ram_pcie_park_seen[1] |= apple_s2ram_since_100us(t, v & BIT(2)) << 8;
	udelay(1);
	APPLE_S2RAM_SUB(0x205);
	apple_s2ram_pcie_rmw(phy, BIT(9), 0);
	udelay(10);
	apple_s2ram_pcie_rmw(phy + 4, BIT(4), 0);
	apple_s2ram_pcie_rmw(phy + 4, BIT(0), 0);
	APPLE_S2RAM_SUB(0x206);
	apple_s2ram_pcie_park_seen[1] |= (u64)readl(phy) << 16 | (u64)(readl(phy + 4) & 0xffff) << 48;
	APPLE_S2RAM_SUB(0x207);
}

/*
 * b65 131072 (needs 32768: nothing returns, so nothing is put back): the steps of Aurora's merged T6031 commit
 * (aurora linux 55c3e0b382a3, sleep-t6031.h's commit_regs; work/scratch/agents/s2r65-aurora.md) that ours lacks, after
 * the AP-idle acknowledgement and the root complex's PHY park: APCIE_PHY_SW off by their two writes, the GP PCIe clock
 * gate (AXI2AF's enable, then the clock generator's run, off and enable bits, its busy bit awaited each way), then
 * APCIE_SYS_GP and APCIE_GP off by their writes; then every word of their commit list that our DT has and that is
 * still up, children first, by their lowering (AUTO_ENABLE off and the state awaited, then target 0 with both flags,
 * 5 ms for actual 0). Their always-AUTO words (the UARTs, SPI_P, AUDIO_P, AES) and FPWM0 (the witness's) are left, as
 * are the four words our DT lacks. With the display stopped, its cluster words as theirs: CLU3 0, CLU4 0x20, CLU5 0.
 */
#define APPLE_S2RAM_GPCLK_PA	0x59e088000ULL	/* the ADT's apcie0 reg[7]: the GP clock generator, CTRL at +0 */
#define APPLE_S2RAM_GPCLK_ENABLE	BIT(0)
#define APPLE_S2RAM_GPCLK_OFF	BIT(1)
#define APPLE_S2RAM_GPCLK_OFF2	BIT(2)
#define APPLE_S2RAM_GPCLK_RUN	BIT(5)
#define APPLE_S2RAM_GPCLK_BUSY	BIT(31)
#define APPLE_S2RAM_GPCLK_UP	0x239		/* as macOS runs it, and as the engine's wake program sets it with bit 31 */
#define APPLE_S2RAM_GPCLK_CFG_OFF	0x2200
#define APPLE_S2RAM_GPCLK_CFG	0x81f55
#define APPLE_S2RAM_AURW_PS0	(0U << 16)	/* pmgr 0x292280000 */
#define APPLE_S2RAM_AURW_PS1	(1U << 16)	/* pmgr1 0x292800000 */
#define APPLE_S2RAM_AURW_AON	(2U << 16)	/* pmgr_mini 0x2a0280000 */
static const u64 apple_s2ram_aurw_base_pa[3] = { 0x292280000ULL, 0x292800000ULL, 0x2a0280000ULL };
static const u32 apple_s2ram_aurw_size[3] = { 0x4040, 0x5d8, 0x2058 };
static void __iomem *apple_s2ram_aurw_base[3], *apple_s2ram_gpclk;
#define APPLE_S2RAM_VOLMAN_PA	0x292850064ULL	/* pmgr-aux: the voltage manager's error status, two words, write 1 to clear */
static void __iomem *apple_s2ram_volman;
#define APPLE_S2RAM_AURW_PHY_SW	(APPLE_S2RAM_AURW_PS0 | 0x580)
#define APPLE_S2RAM_AURW_SYS_GP	(APPLE_S2RAM_AURW_PS0 | 0x158)
#define APPLE_S2RAM_AURW_GP	(APPLE_S2RAM_AURW_PS0 | 0x108)
#define APPLE_S2RAM_AURW_FPWM0	(APPLE_S2RAM_AURW_PS0 | 0x218)
/* their t6031_commit_off_ps, in its order, the words our t6031-pmgr.dtsi has */
static const u32 apple_s2ram_aurw_list[] = {
	APPLE_S2RAM_AURW_PS1 | 0x428, APPLE_S2RAM_AURW_PS1 | 0x438,			/* SCODEC, PRORES */
	APPLE_S2RAM_AURW_AON | 0x0c0, APPLE_S2RAM_AURW_AON | 0x0b8,			/* ATC3-2_COMMON_DP */
	APPLE_S2RAM_AURW_AON | 0x0b0, APPLE_S2RAM_AURW_AON | 0x0a8,			/* ATC1-0_COMMON_DP */
	APPLE_S2RAM_AURW_AON | 0x158, APPLE_S2RAM_AURW_AON | 0x150,			/* ATC3-2_USB */
	APPLE_S2RAM_AURW_AON | 0x148,							/* ATC1_USB */
	APPLE_S2RAM_AURW_AON | 0x0e8, APPLE_S2RAM_AURW_AON | 0x0e0,			/* ATC3-2_USB_AON */
	APPLE_S2RAM_AURW_AON | 0x0d8,							/* ATC1_USB_AON */
	APPLE_S2RAM_AURW_AON | 0x0a0, APPLE_S2RAM_AURW_AON | 0x2050,			/* NUB_OCLA, MTP_DMA */
	APPLE_S2RAM_AURW_PS1 | 0x460, APPLE_S2RAM_AURW_PS1 | 0x458,			/* ATC3-2_COMMON */
	APPLE_S2RAM_AURW_PS1 | 0x450,							/* ATC1_COMMON */
	APPLE_S2RAM_AURW_PS0 | 0x4038, APPLE_S2RAM_AURW_PS0 | 0x100,			/* DPRX, ISPSENS0 */
	APPLE_S2RAM_AURW_PS0 | 0x348, APPLE_S2RAM_AURW_PS0 | 0x340,			/* DPA4-3 */
	APPLE_S2RAM_AURW_PS0 | 0x338, APPLE_S2RAM_AURW_PS0 | 0x330,			/* DPA2-1 */
	APPLE_S2RAM_AURW_PS0 | 0x328,							/* DPA0 */
	APPLE_S2RAM_AURW_PS0 | 0x500, APPLE_S2RAM_AURW_PS0 | 0x4f8,			/* MCA3-2 */
	APPLE_S2RAM_AURW_PS0 | 0x4f0, APPLE_S2RAM_AURW_PS0 | 0x4e8,			/* MCA1-0 */
	APPLE_S2RAM_AURW_PS0 | 0x320, APPLE_S2RAM_AURW_PS0 | 0x2d8,			/* SIO_ADMA, QSPI */
	APPLE_S2RAM_AURW_PS0 | 0x2d0, APPLE_S2RAM_AURW_PS0 | 0x2c8,			/* SPI5-4 */
	APPLE_S2RAM_AURW_PS0 | 0x2c0, APPLE_S2RAM_AURW_PS0 | 0x2b0,			/* SPI3, SPI1 */
	APPLE_S2RAM_AURW_PS0 | 0x2a8,							/* SPI0 */
	APPLE_S2RAM_AURW_PS0 | 0x270, APPLE_S2RAM_AURW_PS0 | 0x268,			/* I2C8-7 */
	APPLE_S2RAM_AURW_PS0 | 0x258, APPLE_S2RAM_AURW_PS0 | 0x250,			/* I2C5-4 */
	APPLE_S2RAM_AURW_PS0 | 0x248, APPLE_S2RAM_AURW_PS0 | 0x240,			/* I2C3-2 */
	APPLE_S2RAM_AURW_PS0 | 0x238, APPLE_S2RAM_AURW_PS0 | 0x230,			/* I2C1-0 */
	APPLE_S2RAM_AURW_PS0 | 0x228, APPLE_S2RAM_AURW_PS0 | 0x220,			/* FPWM2-1 */
	APPLE_S2RAM_AURW_FPWM0,								/* FPWM0 */
	APPLE_S2RAM_AURW_PS1 | 0x158, APPLE_S2RAM_AURW_PS1 | 0x150,			/* PMS_FPWM4-3 */
	APPLE_S2RAM_AURW_PS1 | 0x148, APPLE_S2RAM_AURW_PS1 | 0x140,			/* PMS_FPWM2-1 */
	APPLE_S2RAM_AURW_PS1 | 0x138,							/* PMS_FPWM0 */
	APPLE_S2RAM_AURW_PS1 | 0x130, APPLE_S2RAM_AURW_PS1 | 0x168,			/* PMGR_SOC_OCLA, MSG */
	APPLE_S2RAM_AURW_PS0 | 0x2b8, APPLE_S2RAM_AURW_PS0 | 0x260,			/* SPI2, I2C6: b74, the last two */
};
/*
 * [tr] mark 0x1a8: a2 the words lowered (7:0), their waits that timed out (15:8), the first one's list index
 * (23:16), 24 APCIE_PHY_SW off, 25 the GP clock gated, 26 APCIE_SYS_GP off, 27 APCIE_GP off, 28 any of those four
 * timed out, 29 the display's cluster words written, 30 the clock gate skipped (APCIE_GP not up), the first
 * timeout's word (63:32); a3 CLU3-5 before (7:0 each, 23:0) and after (55:32)
 */
static u64 apple_s2ram_aurw_seen[2];

static void __iomem *apple_s2ram_aurw_reg(u32 w)
{
	void __iomem *b = apple_s2ram_aurw_base[w >> 16];

	return b ? b + (w & 0xffff) : NULL;
}

/* Their t6031_ps_wait_state(): the actual field (7:4) equal to state, 5 ms; true when it is */
static bool apple_s2ram_aurw_wait(void __iomem *r, u32 state)
{
	return ((apple_s2ram_poll_ms(r, GENMASK(7, 4), state << 4, 5) >> 4) & 0xf) == state;
}

/* Their t6031_ps_lower_off_reg(): 0 already off, 1 lowered, -1 its wait for actual 0 timed out */
static int apple_s2ram_aurw_lower(void __iomem *r)
{
	u32 v = readl(r);

	if (!(v & GENMASK(7, 0)))
		return 0;
	if ((v & BIT(28)) && (v & GENMASK(7, 4))) {
		v &= ~(BIT(28) | GENMASK(9, 8) | BIT(11));
		writel(v, r);
		apple_s2ram_aurw_wait(r, v & 0xf);
	}
	writel((v & ~(BIT(28) | GENMASK(9, 8) | BIT(11) | GENMASK(3, 0))) | GENMASK(9, 8), r);
	if (!apple_s2ram_aurw_wait(r, 0))
		return -1;
	if (apple_s2ram_b46 & S2RAM_B46_LAST)
		apple_s2ram_poll_ms(r, BIT(11), 0, 1);
	return 1;
}

/* Their t6031_ps_set_off(): pre (if not 0) and its actual 0xF, then off, actual 0 and busy (bit 11) clear */
static int apple_s2ram_aurw_set_off(u32 w, u32 pre, u32 off)
{
	void __iomem *r = apple_s2ram_aurw_reg(w);

	if (!r || !(readl(r) & GENMASK(7, 0)))
		return 0;
	if (pre) {
		writel(pre, r);
		apple_s2ram_aurw_wait(r, 0xf);
	}
	writel(off, r);
	if (!apple_s2ram_aurw_wait(r, 0))
		return -1;
	apple_s2ram_poll_ms(r, BIT(11), 0, 1);
	return 1;
}

/*
 * b72 8388608: the panel's child words (27.3 ADT: DISP_BE to DISP_BLC, flag 0x10, so no domain of ours; DPTX_PHY and DP
 * by Aurora's table). The DCP's firmware leaves them on, and FE went off above them: a child's gate closes only while
 * its parent runs (read on DISPEXT0-3, r268: target and actual 0 with the parent off, busy bit 11 left set, 6 gates of
 * 7 open, DISP_EXT's cluster busy for good). So off first, children before BE, as iBoot 27.3 takes DISPEXT's. The
 * DISPEXT ones are the DT's (ps_dispext0_be on).
 */
static const u16 apple_s2ram_disp_child[] = {
	0x530, 0x4e0, 0x4d8, 0x4d0, 0x4c8, 0x4c0, 0x4b8, 0x4b0, 0x4a8, 0x4a0, 0x498, 0x490,
};
static u32 apple_s2ram_disp_child_bad;	/* a bit a word whose wait timed out, or that stayed busy (+16) */

static void apple_s2ram_disp_children(void)
{
	unsigned int i;

	apple_s2ram_disp_child_bad = 0;
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_disp_child); i++) {
		void __iomem *r = apple_s2ram_aurw_reg(APPLE_S2RAM_AURW_PS0 | apple_s2ram_disp_child[i]);

		if (!r)
			continue;
		if (apple_s2ram_aurw_lower(r) < 0)
			apple_s2ram_disp_child_bad |= BIT(i);
		if (apple_s2ram_poll_ms(r, BIT(11), 0, 5) & BIT(11))
			apple_s2ram_disp_child_bad |= BIT(i + 16);
	}
}

/* [tr] b81 131072: a wait for ANE_SYS's actual state from T0 on: 0 under 1 us, n under 2^n us, 14 not within 1 ms */
static u8 apple_s2ram_ane_wait(void __iomem *r, u32 state, u64 t0)
{
	if ((apple_s2ram_poll_1ms(r, GENMASK(7, 4), state << 4) & GENMASK(7, 4)) != state << 4)
		return 14;
	return min(fls64(div64_u64((read_sysreg(cntvct_el0) - t0) * 1000000, read_sysreg(cntfrq_el0))), 13);
}

static u8 apple_s2ram_ane_try(void __iomem *r)
{
	u64 t = read_sysreg(cntvct_el0);
	u8 up;

	writel(0x0f00030f, r);
	up = apple_s2ram_ane_wait(r, 0xf, t);
	t = read_sysreg(cntvct_el0);
	writel(0, r);
	return up << 4 | apple_s2ram_ane_wait(r, 0, t);
}

/* [tr] the entry's last stage, before the commit: 0x60 | ANE0's, DISP_INT's, DISP_EXT's busy | a panel word's failure
 * | 16 the PMP unanswering, or an audio clock switch stuck; with S2RAM_EOBS_LATE ANE_SYS in place of all that */
static u8 apple_s2ram_clu_stage(void)
{
	u8 v = 0x60 | (apple_s2ram_disp_child_bad ? BIT(3) : 0) | ((apple_s2ram_pmp_rtk && apple_s2ram_pmp_bad) ||
							   apple_s2ram_mcasw_bad ? BIT(4) : 0);
	unsigned int i;

	if (apple_s2ram_tell_bad)	/* build 77: where the two engines stand */
		return 0x80 | apple_s2ram_tell_at;

	if (apple_s2ram_eobs & S2RAM_EOBS_LATE) {
		static const u16 parent[] = { 0x198, 0x1a8, 0x1b8, 0x1c8, 0x1d8, 0x1e8 };
		void __iomem *r = apple_s2ram_aurw_reg(APPLE_S2RAM_AURW_PS0 | 0x520);
		u32 now;

		if (!r)
			return v;
		apple_s2ram_spmi_write(0xb, APPLE_S2RAM_EOBS_REG - 1,
				       apple_s2ram_b81_on(S2RAM_B81_ANE_TRY) ? apple_s2ram_ane_try(r) : 0xff);
		if (apple_s2ram_b46 & S2RAM_B46_SPMIACK)
			apple_s2ram_spmi_ack_all(apple_s2ram_spmi, 0);
		now = readl(r);
		v = 0x60 | (now & GENMASK(7, 0) ? BIT(4) : 0) | (now & BIT(11) ? BIT(1) : 0);
		if (apple_s2ram_row7_set)	/* AFR as row 7 last read it: no read here */
			v |= BIT(3) | (apple_s2ram_row7_seen[5] & GENMASK(7, 4) ? BIT(2) : 0);
		for (i = 0; i < ARRAY_SIZE(parent); i++)
			if ((readl(apple_s2ram_aurw_reg(APPLE_S2RAM_AURW_PS0 | parent[i])) & 0xf) != 0xf)
				v |= BIT(0);
		return v;
	}
	for (i = 0; apple_s2ram_clu && i < 3; i++)
		if (readl(apple_s2ram_clu + 4 * (3 + i)) & APPLE_PMGR_CLU_BUSY)
			v |= BIT(i);
	return v;
}

static void apple_s2ram_aurw_clu(void)
{
	void __iomem *c = apple_s2ram_clu;
	u64 before = 0, after = 0;
	unsigned int i;

	for (i = 0; i < 3; i++)
		before |= (u64)(readl(c + 4 * (3 + i)) & 0xff) << (8 * i);
	writel(0, c + 0xc);
	apple_s2ram_poll_ms(c + 0xc, APPLE_PMGR_CLU_BUSY, 0, 2);
	if (readl(c + 4 * APPLE_S2RAM_DISP_INT)) {
		writel(0x20, c + 4 * APPLE_S2RAM_DISP_INT);
		apple_s2ram_poll_ms(c + 4 * APPLE_S2RAM_DISP_INT, APPLE_PMGR_CLU_BUSY, 0, 5);
	}
	if (readl(c + 4 * APPLE_S2RAM_DISP_EXT) & ~0x20U) {
		writel(0, c + 4 * APPLE_S2RAM_DISP_EXT);
		apple_s2ram_poll_ms(c + 4 * APPLE_S2RAM_DISP_EXT, APPLE_PMGR_CLU_BUSY, 0, 5);
	}
	for (i = 0; i < 3; i++)
		after |= (u64)(readl(c + 4 * (3 + i)) & 0xff) << (8 * i);
	apple_s2ram_aurw_seen[0] |= BIT_ULL(29);
	apple_s2ram_aurw_seen[1] = before | after << 32;
}

static void apple_s2ram_aurw_pcie(bool parked)
{
	u64 seen = apple_s2ram_aurw_seen[0];
	void __iomem *gp = apple_s2ram_aurw_reg(APPLE_S2RAM_AURW_GP);
	int r;

	APPLE_S2RAM_SUB(0x301);
	r = apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PHY_SW, 0x0400004f, 0x04000340);
	seen |= (u64)(r > 0) << 24 | (u64)(r < 0) << 28;
	/* the clock generator only while its domain is up: a read of it unpowered could stall the core */
	if (parked && apple_s2ram_gpclk && gp && ((readl(gp) >> 4) & 0xf) == 0xf) {
		void __iomem *c = apple_s2ram_gpclk;
		u32 v;

		APPLE_S2RAM_SUB(0x302);
		/* lost to an earlier sleep: the clock generator, which that wake started, and nothing else of the block */
		if (!READ_ONCE(apple_s2ram_pcie_gone))
			apple_s2ram_pcie_rmw(apple_s2ram_pcie_axi2af, APPLE_S2RAM_PCIE_AXI2AF_DYN, 0);
		writel(readl(c) & ~APPLE_S2RAM_GPCLK_RUN, c);
		writel(readl(c) | APPLE_S2RAM_GPCLK_OFF, c);
		v = apple_s2ram_poll_1ms(c, APPLE_S2RAM_GPCLK_BUSY, APPLE_S2RAM_GPCLK_BUSY);
		seen |= (u64)!(v & APPLE_S2RAM_GPCLK_BUSY) << 28;
		APPLE_S2RAM_SUB(0x303);
		writel(readl(c) & ~APPLE_S2RAM_GPCLK_ENABLE, c);
		v = apple_s2ram_poll_1ms(c, APPLE_S2RAM_GPCLK_BUSY, 0);
		seen |= (u64)!!(v & APPLE_S2RAM_GPCLK_BUSY) << 28;
		writel(readl(c) | APPLE_S2RAM_GPCLK_OFF2, c);
		seen |= BIT_ULL(25);
	} else {
		seen |= BIT_ULL(30);
	}
	APPLE_S2RAM_SUB(0x304);
	r = apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_SYS_GP, 0x0f0000ff, 0x0f0003f0);
	seen |= (u64)(r > 0) << 26 | (u64)(r < 0) << 28;
	/* b75: the storage half, which genpd left on: children first (SYS_GE, SYS_ST, SYS_ST1, ANS; then GP, ST, GE) */
	if (apple_s2ram_b46 & S2RAM_B46_LAST) {
		apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x540, 0x0f0000ff, 0x0f0003f0);
		if (apple_s2ram_b81_on(S2RAM_B81_SYS_ST))
			apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x560, 0x0000000f, 0x00000300);
		else
			apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x560, 0x0f0000ff, 0x0f0003f0);
		apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x570, 0x0000000f, 0x00000300);
		apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x550, 0x0f0000ff, 0x0f0003f0);
	}
	r = apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_GP, 0, 0x000003f0);
	seen |= (u64)(r > 0) << 27 | (u64)(r < 0) << 28;
	if (apple_s2ram_b46 & S2RAM_B46_LAST) {
		apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x118, 0, 0x000003f0);
		apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x110, 0, 0x000003f0);
	}
	apple_s2ram_aurw_seen[0] = seen;
}

/*
 * the PCIe ports down (b46 1024, as macOS's drivers at sleep), their parents' words held by hand meanwhile (b75). @lost:
 * an earlier sleep took them and pcie-apple has not brought them back: none of their registers is touched.
 */
static void apple_s2ram_pcie_ports(bool last, bool lost)
{
	unsigned int i;

	if (!(apple_s2ram_b46 & S2RAM_B46_PCIE) || !apple_s2ram_pcie_axi2af || !apple_s2ram_ps_gpio)
		return;
	APPLE_S2RAM_SUB(0x301);
	for (i = 0; last && i < ARRAY_SIZE(apple_s2ram_by_hand); i++) {
		void __iomem *w = apple_s2ram_aurw_reg(apple_s2ram_by_hand[i][0]);

		if ((apple_s2ram_by_hand[i][0] == (APPLE_S2RAM_AURW_PS0 | 0x110) ||
		     apple_s2ram_by_hand[i][0] == (APPLE_S2RAM_AURW_PS0 | 0x540)) && !apple_s2ram_b81_on(S2RAM_B81_GE_ON))
			continue;
		if (w) {
			writel(apple_s2ram_by_hand[i][1], w);
			apple_s2ram_aurw_wait(w, 0xf);
		}
	}
	apple_s2ram_ps_gpio_on();
	if (lost)
		return;
	apple_s2ram_pcie_down(1);
	apple_s2ram_pcie_down(0);
}

/* b54 2048: the root complex's PHY parked, both ports down, before APCIE_PHY_SW's word goes; true if it was */
static bool apple_s2ram_pcie_rc_down(void)
{
	bool parked = (apple_s2ram_b46 & S2RAM_B46_PCIE_RC) && apple_s2ram_pcie_phyphy &&
		      (apple_s2ram_pcie_seen[0] >> 63) && (apple_s2ram_pcie_seen[1] >> 63);

	if (parked)
		apple_s2ram_pcie_park();
	return parked;
}

/*
 * [tr] a real entry's steps for PCIe alone, for pcie-apple's s2r_try in a dry run: the words held on, port 1, port 0,
 * the PHY parked, APCIE_PHY_SW off, the clock generator stopped, then the power words off. Whether the registers lose
 * their values with the words is what the resume's look at the tunables tells. True when all of it went down.
 */
bool apple_s2ram_pcie_drop(void)
{
	unsigned long flags;
	unsigned int i;
	bool down;

	if (!apple_s2ram_pcie_phyphy || !apple_s2ram_ps_gpio || !apple_s2ram_gpclk)
		return false;
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_by_hand); i++)
		if (!apple_s2ram_aurw_reg(apple_s2ram_by_hand[i][0]))
			return false;
	WRITE_ONCE(apple_s2ram_pcie_up, false);
	local_irq_save(flags);
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_by_hand); i++) {
		void __iomem *w = apple_s2ram_aurw_reg(apple_s2ram_by_hand[i][0]);

		writel(apple_s2ram_by_hand[i][1], w);
		apple_s2ram_aurw_wait(w, 0xf);
	}
	apple_s2ram_ps_gpio_on();
	apple_s2ram_pcie_down(1);
	apple_s2ram_pcie_down(0);
	down = (apple_s2ram_pcie_seen[0] >> 63) && (apple_s2ram_pcie_seen[1] >> 63);
	apple_s2ram_aurw_seen[0] = 0;
	if (down) {
		apple_s2ram_pcie_park();
		apple_s2ram_aurw_pcie(true);
		apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x540, 0x0f0000ff, 0x0f0003f0);
		apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PS0 | 0x110, 0, 0x000003f0);
	}
	local_irq_restore(flags);
	pr_info("apple_s2ram: [tr] the PCIe ports down in a dry run: %#llx %#llx, the park %#llx %#llx, the power %#llx\n",
		apple_s2ram_pcie_seen[0], apple_s2ram_pcie_seen[1], apple_s2ram_pcie_park_seen[0],
		apple_s2ram_pcie_park_seen[1], apple_s2ram_aurw_seen[0]);
	/* bits 24-27: APCIE_PHY_SW, the generator, SYS_GP, GP off; 28, a wait of 1 ms, was set where all were (#1053) */
	return down && FIELD_GET(GENMASK_ULL(27, 24), apple_s2ram_aurw_seen[0]) == 0xf;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_drop);

static void apple_s2ram_aurw(bool disp)
{
	u64 seen = apple_s2ram_aurw_seen[0];
	unsigned int i, n = 0, to = 0;
	int r;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_aurw_list); i++) {
		void __iomem *w = apple_s2ram_aurw_reg(apple_s2ram_aurw_list[i]);

		if (!w || (apple_s2ram_aurw_list[i] == APPLE_S2RAM_AURW_FPWM0 &&
			   (apple_s2ram_b46 & S2RAM_B46_WITNESS)))
			continue;
		if (i >= ARRAY_SIZE(apple_s2ram_aurw_list) - 2 && !(apple_s2ram_b46 & S2RAM_B46_LEFT))
			break;
		if (apple_s2ram_b81_on(S2RAM_B81_LEAVE_PS) ||
		    (apple_s2ram_aurw_list[i] == (APPLE_S2RAM_AURW_AON | 0x2050) && apple_s2ram_b81_on(S2RAM_B81_LEAVE)))
			continue;
		APPLE_S2RAM_SUB(0x400 | i);
		r = apple_s2ram_aurw_lower(w);
		n += r != 0;
		if (r < 0 && !to++)
			seen |= (u64)i << 16 | (u64)readl(w) << 32;
	}
	seen |= min(n, 0xffU) | min(to, 0xffU) << 8;
	apple_s2ram_aurw_seen[0] = seen;
	if (disp)
		apple_s2ram_aurw_clu();
}

u32 apple_s2ram_vdd_cio(void)
{
	unsigned int i;

	if (!apple_s2ram_usbaon)
		return 0x101;
	for (i = 0; i < 4; i++)
		if ((readl(apple_s2ram_usbaon + 8 * i) & 0xf) == 0xf)
			return 0x101;
	return 0x100;
}
EXPORT_SYMBOL_GPL(apple_s2ram_vdd_cio);

/* The boot CPU's last steps: XNU's arm64_prepare_for_sleep(deep). Called by cpu_suspend(). */
/*
 * b46 268435456, build 74: what a T6031 that wakes quiets and ours still left. Before the commit, with nothing
 * returning: the PTD's interrupt enables of entries 0x272 and 0x270 cleared, the error interrupts of the DARTs whose
 * blocks stay powered masked and acknowledged, the AOP pins' pending interrupts acknowledged; SPI2's and I2C6's words
 * go with apple_s2ram_aurw()'s list.
 */
#define APPLE_S2RAM_PTD_IRQ_CLR		0x1834c
#define APPLE_S2RAM_DART_ERROR		0x100
#define APPLE_S2RAM_DART_ERROR_MASK	0x104
#define APPLE_S2RAM_DART_704		0x704
static const u64 apple_s2ram_left_dart_pa[] = { 0x290300000ULL, 0x2ac808000ULL, 0x2a8818000ULL };	/* PMP, MTP, AOP */
#define APPLE_S2RAM_AOP_PINS_PA		0x2a8824000ULL
static void __iomem *apple_s2ram_left_dart[ARRAY_SIZE(apple_s2ram_left_dart_pa)];
static void __iomem *apple_s2ram_aop_pins;

/*
 * b75: the always-on words as the M3 Max entry that sleeps has them: NUB_FABRIC (AON +0x110) raised by hand and given
 * back to auto-PM (read 0x1f00030f on r268: gated), and the AON performance counters' enables at 0x2a02d8000
 * (_enableAONPerfCountersV1 0xfffffe0009bfa8b8, rda ApplePMGR_273; read 0x30000 and zeros on r268). PCIe's phy2 and
 * phy3 (0x0c000070) and the wake block's first word (0) already read as it leaves them.
 */
#define APPLE_S2RAM_AON_CTR_PA	0x2a02d8000ULL
static void __iomem *apple_s2ram_aon_ctr;

/*
 * Build 76 (b46 1073741824): the words that gate themselves (bit 28) under macOS and after Aurora's probe and stay put
 * here (read on r268: DWI 0x244, clock-gated for good; the others 0xf0 with no auto). A parent before its children.
 */
static const u32 apple_s2ram_auto_on[] = {
	APPLE_S2RAM_AURW_PS1 | 0x100, APPLE_S2RAM_AURW_PS1 | 0x108,			/* AIC, DWI */
	APPLE_S2RAM_AURW_PS1 | 0x120, APPLE_S2RAM_AURW_PS1 | 0x128,			/* SOC_DPE, PMS_C1PPT */
	APPLE_S2RAM_AURW_PS1 | 0x160,							/* GPIO */
	APPLE_S2RAM_AURW_PS0 | 0x278, APPLE_S2RAM_AURW_PS0 | 0x280,			/* SPI_P, UART_P */
	APPLE_S2RAM_AURW_PS0 | 0x288, APPLE_S2RAM_AURW_PS0 | 0x290,			/* AUDIO_P, AES */
	APPLE_S2RAM_AURW_PS0 | 0x2e0, APPLE_S2RAM_AURW_PS0 | 0x2e8,			/* UART_N, UART0 */
	APPLE_S2RAM_AURW_PS0 | 0x2f0, APPLE_S2RAM_AURW_PS0 | 0x2f8,			/* UART1-2 */
	APPLE_S2RAM_AURW_PS0 | 0x300, APPLE_S2RAM_AURW_PS0 | 0x308,			/* UART3-4 */
	APPLE_S2RAM_AURW_PS0 | 0x310, APPLE_S2RAM_AURW_PS0 | 0x318,			/* UART5-6 */
	APPLE_S2RAM_AURW_AON | 0x060, APPLE_S2RAM_AURW_AON | 0x098,			/* NUB_SPMI_AHB_FAB, NUB_GPIO */
};

static void apple_s2ram_autos(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_auto_on); i++) {
		void __iomem *r = apple_s2ram_aurw_reg(apple_s2ram_auto_on[i]);
		u32 v;

		if (!r)
			continue;
		v = readl(r) & ~(BIT(28) | BIT(12) | GENMASK(10, 8) | GENMASK(3, 0));
		writel(v | 0xf, r);
		apple_s2ram_aurw_wait(r, 0xf);
		writel(v | 0xf | BIT(28), r);
	}
}

static void apple_s2ram_always_on(void)
{
	void __iomem *f = apple_s2ram_aurw_reg(APPLE_S2RAM_AURW_AON | 0x110);
	bool leave = apple_s2ram_b81_on(S2RAM_B81_LEAVE);
	unsigned int off, i;

	if (apple_s2ram_b46 & S2RAM_B46_TELL)
		apple_s2ram_autos();

	if (f && !leave) {
		writel(0x0f0000ff, f);
		apple_s2ram_aurw_wait(f, 0xf);
		writel(0x1f0000ff, f);
	}
	if (apple_s2ram_aon_ctr && !leave) {
		for (off = 0x100; off <= 0x450; off += 0x10)
			writel(1, apple_s2ram_aon_ctr + off);
		for (off = 0x460; off <= 0x520; off += 0x10)
			writel((off >> 4) & 1 ? 1 : 3, apple_s2ram_aon_ctr + off);
		writel(0x30001, apple_s2ram_aon_ctr);
	}
	/* a latched event (bit 5, write-1-to-clear) of the other three clusters: CLU0-2's goes with their own write */
	for (i = 3; apple_s2ram_clu && i < 6; i++) {
		u32 v = readl(apple_s2ram_clu + 4 * i);

		if (v & BIT(5))
			writel(v, apple_s2ram_clu + 4 * i);
	}
}

static void __init apple_s2ram_left_init(void)
{
	unsigned int i;

	apple_s2ram_aon_ctr = ioremap_np(APPLE_S2RAM_AON_CTR_PA, 0x530);

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_left_dart_pa); i++)
		apple_s2ram_left_dart[i] = ioremap_np(apple_s2ram_left_dart_pa[i], 0x4000);
	apple_s2ram_aop_pins = ioremap_np(APPLE_S2RAM_AOP_PINS_PA, 0x4000);
}

static void apple_s2ram_left(bool pmp)
{
	unsigned int i;

	/* the PMP's DART only while its words stay on, the AOP's and MTP's while build 71's step is not taken */
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_left_dart); i++) {
		void __iomem *d = apple_s2ram_left_dart[i];

		if (!d || (apple_s2ram_b46 & (i ? S2RAM_B46_HALTPS : S2RAM_B46_PMP_OFF)) || (!i && !pmp))
			continue;
		writel(~0U, d + APPLE_S2RAM_DART_ERROR_MASK);
		writel(readl(d + APPLE_S2RAM_DART_ERROR), d + APPLE_S2RAM_DART_ERROR);
		writel(~0U, d + APPLE_S2RAM_DART_704);
	}
	if (apple_s2ram_aop_pins && !(apple_s2ram_b46 & S2RAM_B46_HALTPS))
		for (i = 0; i < 4; i++)
			writel(~0U, apple_s2ram_aop_pins + 0x900 + 4 * i);
}

/* the SMC's sleep actions (macsmc's handshake 128): slpa, 560 us, the AP asleep and its echo */
static u64 apple_s2ram_smc_told;

static void apple_s2ram_tell_smc(void)
{
	int (*late)(void) = READ_ONCE(apple_s2ram_late_notice);

	if (!late)
		return;
	apple_s2ram_late_ret = late();
	/* none was there at ->enter's look: read just now, with the answers */
	if (READ_ONCE(apple_s2ram_late_event))
		apple_s2ram_alarm_soon();
	apple_s2ram_smc_told = __arch_counter_get_cntvct();
}

/* what is left of the least time from there to the commit, the whole of it when it was told just now */
static void apple_s2ram_smc_distance(void)
{
	u64 us = READ_ONCE(apple_s2ram_max_waits) ? APPLE_S2RAM_IDLE_TO_COMMIT_MAX_US : APPLE_S2RAM_IDLE_TO_COMMIT_US;
	u64 ticks = div_u64(us * arch_timer_get_cntfrq(), USEC_PER_SEC);

	if (!apple_s2ram_smc_told)
		return;
	while (__arch_counter_get_cntvct() - apple_s2ram_smc_told < ticks)
		cpu_relax();
}

static int apple_s2ram_down(unsigned long unused)
{
	u64 c6 = read_sysreg_s(SYS_IMP_APL_S3_5_C15_C6_2);
	u64 cyc = read_sysreg_s(SYS_IMP_APL_CYC_OVRD);
	u64 end;
	bool own = !(apple_s2ram & S2RAM_BOOT_AWAKE), pmp_late = false;
	bool last = own && (apple_s2ram_b46 & S2RAM_B46_LAST) && apple_s2ram_el1_due();
	struct apple_s2ram_quiet q = {};
	u32 fiq_first = 0, fiq_last = 0;
	bool smc_first = own && apple_s2ram_b81_on(S2RAM_B81_SMC) && READ_ONCE(apple_s2ram_late_notice);
	bool rc_down = false, wd1_late = false, disp, ptd;
	bool pmp = own && !apple_s2ram_pmp_lost();	/* else its requests, slots and interrupts are skipped, and its sleep */
	bool pcie_lost = apple_s2ram_pcie_lost();	/* before this entry's own marks of the ports are cleared */

	/* b46 32768: the EL1 stub runs with the MMU and the caches off */
	if (apple_s2ram_el1_due())
		dcache_clean_poc((unsigned long)apple_s2ram_el1_stub, (unsigned long)apple_s2ram_el1_stub_end);
	apple_s2ram_stage_last = false;
	if (own)
		apple_s2ram_stage(0x43);
	if (apple_s2ram_ce_slot) {	/* [tr] no program has begun: what an earlier entry left is not this one's */
		apple_s2ram_spmi_write(0xb, APPLE_S2RAM_EOBS_REG, 0x60);
		if (apple_s2ram_b46 & S2RAM_B46_SPMIACK)
			apple_s2ram_spmi_ack_all(apple_s2ram_spmi, 0);
	}
	/* The way back: m1n1's reset path jumps here with the MMU off (none from the package's m1n1: a cold boot) */
	if (apple_boot_release) {
		*apple_boot_release = __pa_symbol(cpu_resume);
		dcache_clean_inval_poc((unsigned long)apple_boot_release,
				       (unsigned long)(apple_boot_release + 1));
	}
	if (apple_s2ram_wdt)
		writel(0, apple_s2ram_wdt + APPLE_WDT_WD1_CUR_TIME);
	if ((apple_s2ram & S2RAM_WD_OFF) && apple_s2ram_wdt && apple_s2ram_dl) {
		/* ->finish counts WD1 again and ->end puts it back as prepare found it */
		/* build 61: 0 clears the word, no deadline at all (m1n1 clears it at every boot): whether an armed
		 * word holds the sleep, which macOS arms 10 s ahead */
		writel(apple_s2ram_wdoff_s && !apple_s2ram_sleeps ?
		       div_u64(read_sysreg(cntvct_el0), read_sysreg(cntfrq_el0)) + clamp(apple_s2ram_wdoff_s, 5U, 120U) : 0,
		       apple_s2ram_dl);
		if (!apple_s2ram_b81_on(S2RAM_B81_WD0))
			writel(0, apple_s2ram_wdt + APPLE_WDT_WD0_CTRL);
		wd1_late = apple_s2ram_wd1_late && last && (apple_s2ram & S2RAM_MACOS_ORDER) &&
			   (apple_s2ram & S2RAM_S2RT) && apple_s2ram_s2rt;
		if (!wd1_late)
			writel(0, apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
	} else {
		apple_s2ram_deadline_arm();
	}
	/* [tr] iBoot's halt: the PMU told before the power-down */
	if ((apple_s2ram & S2RAM_PMU_HALT) && apple_s2ram_spmi)
		apple_s2ram_pmu_ret = apple_s2ram_spmi_write(0xb, 0x2810, 1);
	APPLE_S2RAM_STEP(1);
	/* [tr] marks 0x1a3 and 0x1a4 say 0 when their steps do not run in this entry */
	WRITE_ONCE(apple_s2ram_pcie_up, false);
	memset(apple_s2ram_pcie_seen, 0, sizeof(apple_s2ram_pcie_seen));
	memset(apple_s2ram_pcie_park_seen, 0, sizeof(apple_s2ram_pcie_park_seen));
	apple_s2ram_tell_bad = false;
	apple_s2ram_dvfm_missed = 0;
	apple_s2ram_aurw_seen[0] = 0;
	apple_s2ram_smc_told = 0;
	apple_s2ram_clu_lost = 0;
	memset(apple_s2ram_clu_saved, 0, sizeof(apple_s2ram_clu_saved));
	apple_s2ram_acc_have = 0;
	apple_s2ram_dvfm_have = 0;
	if (own && apple_s2ram_clu)
		apple_s2ram_clu_save();
	if ((apple_s2ram_b46 & S2RAM_B46_EARLY) && (apple_s2ram_b46 & S2RAM_B46_TELL) && own && apple_s2ram_clu &&
	    apple_s2ram_el1_due() && !apple_s2ram_order())
		apple_s2ram_others_off();
	if (apple_s2ram & S2RAM_MACOS_ORDER) {
		if (last && (apple_s2ram_b46 & S2RAM_B46_PCIE) && apple_s2ram_pcie_axi2af && apple_s2ram_ps_gpio)
			apple_s2ram_always_on();
		if (own && !smc_first)
			apple_s2ram_pcie_ports(last, pcie_lost);
		/* At Sleep: SPMI's notify enable */
		if (apple_s2ram_b81_on(S2RAM_B81_SPMI)) {
			apple_s2ram_spmi_notify(apple_s2ram_aurw_base[2]);
		} else if ((apple_s2ram & S2RAM_SPMI_NOTIFY) && apple_s2ram_spmi) {
			apple_s2ram_spmi_old = readl(apple_s2ram_spmi + 0x40);
			writel(0x2000001, apple_s2ram_spmi + 0x40);
			apple_s2ram_spmi_set = true;
		}
		/* b72: the panel's children while FE still runs and DISPINT's request stands; the error status */
		if ((apple_s2ram_b46 & S2RAM_B46_DISPCH) && own && apple_s2ram_el1_due() &&
		    (apple_s2ram & S2RAM_DISP_OFF) && READ_ONCE(apple_s2ram_disp_stopped))
			apple_s2ram_disp_children();
		if ((apple_s2ram_b46 & S2RAM_B46_AUX) && own && apple_s2ram_el1_due() && apple_s2ram_volman) {
			writel(0x00ffffff, apple_s2ram_volman);
			writel(0x00ffffff, apple_s2ram_volman + 4);
		}
		if ((apple_s2ram_b46 & S2RAM_B46_MCAMUX) && own && apple_s2ram_el1_due() && apple_s2ram_ckg && apple_s2ram_nco)
			apple_s2ram_mcasw_park();
		/* b73: the display off now, so that its request goes while the PMP still answers */
		pmp_late = pmp && apple_s2ram_pmp_rtk;
		disp = (apple_s2ram & S2RAM_DISP_OFF) && READ_ONCE(apple_s2ram_disp_stopped) && apple_s2ram_disp_ret &&
		       apple_s2ram_clu && apple_s2ram_disp_psm[0] && apple_s2ram_disp_psm[1] && apple_s2ram_disp_psm[2];
		if (pmp_late) {
			if (disp)
				apple_s2ram_disp_off();
			apple_s2ram_psreq_withdraw(disp);
		}
		/* b47 4: the clusters' and DISPINT's device requests off (macOS: quiesceACC, after; here before the PMP's
		 * domain) */
		else if ((apple_s2ram_b46 & S2RAM_B46_PSREQ) && (apple_s2ram & S2RAM_PMP_STOP) && pmp && apple_s2ram_ptd)
			apple_s2ram_psreq_sleep(false, (apple_s2ram & S2RAM_DISP_OFF) &&
						READ_ONCE(apple_s2ram_disp_stopped));
		/* b48 32: quiesceACC's DVFS slots at no demand, in the PTD, so before the PMP's domain goes off */
		if ((apple_s2ram_b46 & S2RAM_B46_ACC) && pmp && apple_s2ram_ptd)
			apple_s2ram_dvfs_nodemand(false);
		if (pmp && apple_s2ram_ptd && apple_s2ram_b81_on(S2RAM_B81_PTD) && (apple_s2ram_b46 & S2RAM_B46_ACC))
			apple_s2ram_dvfs_slots();
		if ((apple_s2ram_b46 & S2RAM_B46_LEFT) && pmp && apple_s2ram_el1_due() && apple_s2ram_ptd) {
			if (!apple_s2ram_b81_on(S2RAM_B81_PTD))
				writel(BIT(18), apple_s2ram_ptd + APPLE_S2RAM_PTD_IRQ_CLR);
			writel(BIT(16), apple_s2ram_ptd + APPLE_S2RAM_PTD_IRQ_CLR);
		}
		if (apple_s2ram_b81_on(S2RAM_B81_SIO))
			apple_s2ram_sio_stop();
		if (pmp_late)
			apple_s2ram_pmp_sleep();
		/* b46 1: the PMP's domain and its SRAM's off, as macOS after the PMP's sleep (before slpa there) */
		if ((apple_s2ram_b46 & S2RAM_B46_PMP_OFF) && (apple_s2ram & S2RAM_PMP_STOP) && pmp && apple_s2ram_pmpps)
			apple_s2ram_pmp_off();
		APPLE_S2RAM_STEP(2);
		/* the PTD is the PMP's: not once its domain is off (b46 1) */
		ptd = pmp_late && !(apple_s2ram_b46 & S2RAM_B46_PMP_OFF) && apple_s2ram_b81_on(S2RAM_B81_PTD);
		if (smc_first)
			apple_s2ram_tell_smc();
		if (apple_s2ram_order())
			apple_s2ram_order_cut(ptd);
		if (smc_first) {
			apple_s2ram_pcie_ports(last, pcie_lost);
			rc_down = apple_s2ram_pcie_rc_down();
			/* lost ports: the last wake started the clock generator again */
			if (apple_s2ram_b46 & S2RAM_B46_AURW)
				apple_s2ram_aurw_pcie(rc_down || pcie_lost);
			apple_s2ram_wd0_off();
		}
		/* Quiesce 89000: the memory controllers' errors, the memory cache */
		if (own && apple_s2ram_b81_on(S2RAM_B81_ERR) && apple_s2ram_err[APPLE_S2RAM_AMCCS - 1])
			apple_s2ram_errs(false);
		apple_s2ram_slc_ret = 1;
		if ((apple_s2ram & S2RAM_SLC_OFF) && apple_s2ram_amcc[APPLE_S2RAM_AMCCS - 1]) {
			apple_s2ram_slc_ret = apple_s2ram_slc_set(false, &apple_s2ram_slc_seen[0]);
			if (apple_s2ram_slc_ret)	/* half off: back on before the WFI */
				apple_s2ram_slc_set(true, &apple_s2ram_slc_seen[1]);
			/* b48 16: the counters stopped after the cache, as MCC Quiesce 89000 */
			else if (apple_s2ram_b46 & S2RAM_B46_MCC_CTR)
				apple_s2ram_mcc_counters(false);
		}
		APPLE_S2RAM_STEP(3);
		/* 89999: the SEP off (macOS waits for it there); iBoot's halt then sets its DEV_DISABLE */
		if ((apple_s2ram & S2RAM_SEP_DISABLE) && apple_s2ram_soce)
			apple_s2ram_sep_disable();
		APPLE_S2RAM_STEP(4);
		/* b48 32: quiesceACC rows 13-14 (row 12, the slots, at step 1), before quiesceHW's rows 5-6 as macOS */
		if (ptd)
			writeq(0, apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
		if ((apple_s2ram_b46 & S2RAM_B46_ACC) && own && apple_s2ram_acc[APPLE_S2RAM_ACCS - 1])
			apple_s2ram_quiesce_acc(false, 0xff);
		if (ptd)
			writeq(0, apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
		if (own && apple_s2ram_b81_on(S2RAM_B81_TVM))
			apple_s2ram_tvms_off();
		/* quiesceHW rows 5-6a: the fabric's and DCS's perf states */
		if ((apple_s2ram & S2RAM_PERF_ROWS) && apple_s2ram_mpmgr)
			apple_s2ram_rows56();
		APPLE_S2RAM_STEP(5);
		/* quiesceHW row 7: the GPU's AFR down, its firmware stopped first */
		if ((apple_s2ram & S2RAM_GPU_STOP) && READ_ONCE(apple_s2ram_gpu_off) && apple_s2ram_mini5d &&
		    apple_s2ram_gpupm)
			apple_s2ram_row7();
		APPLE_S2RAM_STEP(6);
		/* 90000, quiesceHW: row 8 (the display's cluster among them), rows 10 and 11, row 13 the timer */
		if (disp)
			apple_s2ram_disp_off();
		APPLE_S2RAM_STEP(7);
		if ((apple_s2ram & S2RAM_CLU_OFF) && own && apple_s2ram_clu)
			apple_s2ram_clusters_off();
		if (own && apple_s2ram_disp_int_late() && disp)
			apple_s2ram_aurw_clu();
		if (pmp_late && !ptd)	/* no answer comes: the PMP sleeps */
			writeq(0, apple_s2ram_ptd + APPLE_S2RAM_PSREQ_WR);
		APPLE_S2RAM_STEP(8);
		/* b47 8: quiesceSOCDPE, after the clusters and before the clocks */
		if ((apple_s2ram_b46 & S2RAM_B46_SOCDPE) && own && apple_s2ram_socdpe)
			apple_s2ram_socdpe_quiesce(false);
		if ((apple_s2ram & S2RAM_CLK_QUIESCE) && apple_s2ram_soce && apple_s2ram_ckg)
			apple_s2ram_clk_quiesce();
		/* b46 2: quiesceHW's KeepAlive off, after its clocks and before its S2R timer */
		if ((apple_s2ram_b46 & S2RAM_B46_KEEPALIVE) && own && apple_s2ram_ka[0] && apple_s2ram_ka[1])
			apple_s2ram_keepalive(false);
		APPLE_S2RAM_STEP(9);
		/*
		 * b48: the SMC's sleep actions (macsmc's handshake 128): slpa, 560 us, the AP asleep and its echo; the
		 * commit (the timer again, step 11) 9.51 ms or more after it. b75: no timer write before them. The first
		 * one starts the engines at once (seen by the observers of builds 45-68), so the SMC got their message
		 * with an awake AP, and ~60 words and the buses changed under them. macOS tells the SMC in its Sleep queue
		 * (IOCPUSleepKernel 0xfffffe000c660234: 700, 800) and writes the timer in the boot core's Quiesce queue
		 * (_PE_cpu_machine_quiesce 0xfffffe000c65fd30: PMGR 90000), rda KC_PMGR_273.
		 */
		if ((apple_s2ram & S2RAM_S2RT) && apple_s2ram_s2rt && !(last && READ_ONCE(apple_s2ram_late_notice)))
			writel(1, apple_s2ram_s2rt);
		if (!smc_first)
			apple_s2ram_tell_smc();
		apple_s2ram_smc_distance();
		if (own && !smc_first)
			rc_down = apple_s2ram_pcie_rc_down();
		if ((apple_s2ram_b46 & S2RAM_B46_LEFT) && own && apple_s2ram_el1_due())
			apple_s2ram_left(pmp);
		/* b65 131072: Aurora's commit's steps, only where nothing returns */
		if ((apple_s2ram_b46 & S2RAM_B46_AURW) && own && apple_s2ram_el1_due() && !smc_first)
			apple_s2ram_aurw_pcie(rc_down || pcie_lost);
		if (!smc_first)
			apple_s2ram_wd0_off();
		if ((apple_s2ram_b46 & S2RAM_B46_AURW) && own && apple_s2ram_el1_due())
			apple_s2ram_aurw((apple_s2ram & S2RAM_DISP_OFF) && READ_ONCE(apple_s2ram_disp_stopped) &&
					 apple_s2ram_clu && !(disp && apple_s2ram_disp_int_late()));
		/* b50 64, 128, b51 256 and b52 512: words off just before the commit, as macOS's M3 Pro commit has them (a capture) */
		if (apple_s2ram_b46 & (S2RAM_B46_ATC | S2RAM_B46_GATED | S2RAM_B46_AESPHY | S2RAM_B46_OCLA))
			apple_s2ram_lower_words();
		/* b71 2097152: the AOP and the MTP off, only where nothing returns */
		if ((apple_s2ram_b46 & S2RAM_B46_HALTPS) && own && apple_s2ram_el1_due() &&
		    !apple_s2ram_b81_on(S2RAM_B81_LEAVE)) {
			apple_s2ram_halt_words();
			apple_s2ram_socd_mark(0x1ad, apple_s2ram_halt_to, apple_s2ram_halt_first);
		}
		/* b63 16384: the keyboard's light on again, the owner's witness of the engine */
		if (apple_s2ram_b46 & S2RAM_B46_WITNESS)
			apple_s2ram_witness_on();
		APPLE_S2RAM_STEP(10);
		/* 97000, the AIC; 98000, the PMU's suspend_helper: the timer again */
		if ((apple_s2ram & S2RAM_WAKE_MASK) && apple_s2ram_wake)
			apple_s2ram_wake_mask_set(true);
		apple_s2ram_wake_look(APPLE_S2RAM_AT_COMMIT);	/* [tr] */
		/* [tr] build 83: the PMP's status as the engine will find it, while its domain is on */
		if (pmp_late && apple_s2ram_pmpps && (readl(apple_s2ram_pmpps) & GENMASK(7, 4)) == GENMASK(7, 4)) {
			apple_s2ram_pmp_stat_seen[3] = readl(apple_s2ram_pmp_stat);
			apple_s2ram_socd_mark(0x1ae, apple_s2ram_pmp_stat_seen[0] | (u64)apple_s2ram_pmp_stat_seen[1] << 32,
					      apple_s2ram_pmp_stat_seen[2] | (u64)apple_s2ram_pmp_stat_seen[3] << 32);
		}
		/* b72: the last PMU write, then the buses quiet, both before the commit */
		if ((apple_s2ram_b46 & S2RAM_B46_DISPCH) && own && apple_s2ram_el1_due()) {
			apple_s2ram_stage(apple_s2ram_clu_stage());
			apple_s2ram_stage_last = true;
		}
		/* [tr] nub-spmi0 is the engine's from here: its first mark may follow the timer */
		if (apple_s2ram_ce_slot)
			apple_s2ram_stage_last = true;
		if ((apple_s2ram_b46 & S2RAM_B46_SPMIQ) && own && apple_s2ram_el1_due() &&
		    !apple_s2ram_b81_on(S2RAM_B81_SPMI))
			apple_s2ram_spmi_quiet(apple_s2ram_aurw_base[2]);
		APPLE_S2RAM_STEP(11);
		if (last && !apple_s2ram_order())	/* the caches now, so that little is left of it after the commit */
			apple_s2ram_clean_sw();
		if (wd1_late)
			writel(0, apple_s2ram_wdt + APPLE_WDT_WD1_CTRL);
		if ((apple_s2ram & S2RAM_S2RT) && apple_s2ram_s2rt)
			writel(1, apple_s2ram_s2rt);
		if (own)
			apple_s2ram_stage(0x44);
		/*
		 * b67 262144, only where nothing returns: Aurora's post_timer: 1.2 ms, the commit again, 510 us, every
		 * bus's statuses acked and nub-spmi0's notify enable at 0x2000000 (the sleep's 0x2000001 less the
		 * done bit), 130 us, the commit again; no SPMI after it
		 */
		if ((apple_s2ram_b46 & S2RAM_B46_SPMIACK) && !apple_s2ram_b81_on(S2RAM_B81_SPMI) &&
		    own && apple_s2ram_el1_due() && apple_s2ram_spmi &&
		    (apple_s2ram & S2RAM_S2RT) && apple_s2ram_s2rt) {
			unsigned int i;
			u32 en;

			udelay(1200);
			writel(1, apple_s2ram_s2rt);
			udelay(510);
			en = readl(apple_s2ram_spmi + 0x40);
			apple_s2ram_spmiack_seen[0] = (u64)(en & 1) << 40 | (u64)((en >> 25) & 1) << 41 |
						      (u64)!!(en & ~(BIT(0) | BIT(25))) << 42;
			apple_s2ram_spmiack_seen[1] = readl(apple_s2ram_spmi + 0x78) |
						      (u64)readl(apple_s2ram_spmi + 0x80) << 32;
			for (i = 0; i < APPLE_S2RAM_SPMI_BUSES; i++)
				if (apple_s2ram_spmi_bus[i])
					apple_s2ram_spmiack_seen[0] |=
						apple_s2ram_spmi_ack_all(apple_s2ram_spmi_bus[i], i);
			writel(0x2000000, apple_s2ram_spmi + 0x40);
			udelay(130);
			writel(1, apple_s2ram_s2rt);
			apple_s2ram_stage(0x45);
		}
		APPLE_S2RAM_STEP(12);
		/* ml_arm_sleep: the others, then this core */
		if (apple_s2ram_order())
			apple_s2ram_order_last(smp_processor_id(), cyc, true);
		apple_s2ram_secondaries_down();
	} else {
		if ((apple_s2ram & S2RAM_PERF_ROWS) && apple_s2ram_mpmgr)
			apple_s2ram_rows56();
		if ((apple_s2ram & S2RAM_S2RT) && apple_s2ram_s2rt)
			writel(1, apple_s2ram_s2rt);
		apple_s2ram_secondaries_down();
		if ((apple_s2ram & S2RAM_DISP_OFF) && READ_ONCE(apple_s2ram_disp_stopped) && apple_s2ram_disp_ret &&
		    apple_s2ram_clu && apple_s2ram_disp_psm[0] && apple_s2ram_disp_psm[1] && apple_s2ram_disp_psm[2])
			apple_s2ram_disp_off();
		if ((apple_s2ram & S2RAM_CLU_OFF) && own && apple_s2ram_clu)
			apple_s2ram_clusters_off();
		if ((apple_s2ram & S2RAM_WAKE_MASK) && apple_s2ram_wake)
			apple_s2ram_wake_mask_set(true);
		apple_s2ram_slc_ret = 1;
		if ((apple_s2ram & S2RAM_SLC_OFF) && apple_s2ram_amcc[APPLE_S2RAM_AMCCS - 1]) {
			apple_s2ram_slc_ret = apple_s2ram_slc_set(false, &apple_s2ram_slc_seen[0]);
			if (apple_s2ram_slc_ret)	/* half off: back on before the WFI */
				apple_s2ram_slc_set(true, &apple_s2ram_slc_seen[1]);
		}
	}

	if (own) {
		write_sysreg_s(c6 | C6_2_SLEEP, SYS_IMP_APL_S3_5_C15_C6_2);
		write_sysreg_s(cyc | CYC_OVRD_SLEEP, SYS_IMP_APL_CYC_OVRD);
		isb();
		apple_s2ram_quiet(&q);
	}
	/* b75: nothing but the cores' own registers after the commit: no word read, no mark (a stuck entry loses them) */
	if (last) {
		apple_s2ram_clean_sw();
		apple_s2ram_el1_wfi(smp_processor_id());
	}
	apple_s2ram_ps_read(1);
	/* [tr] dbg bits 23:20: the WFIs' seconds (0: 3), an awake rung's window for the S2R sequencer */
	end = read_sysreg(cntvct_el0) + (((apple_s2ram_dbg >> 20) & 0xf) ?: 3) * read_sysreg(cntfrq_el0);
	apple_s2ram_wfis = 0;
	apple_s2ram_lost = 0;
	/* [tr] build 46's steps: the PMP's word before | after << 32; PMS_SRAM's low halves, KeepAlive's count and flag */
	if (apple_s2ram_b46)
		apple_s2ram_socd_mark(0x10f, apple_s2ram_pmp_seen[0] | (u64)apple_s2ram_pmp_seen[1] << 32,
				      (apple_s2ram_pmp_seen[2] & 0xffff) | (apple_s2ram_pmp_seen[3] & 0xffff) << 16 |
				      (u64)apple_s2ram_ka_nonzero << 32 | (u64)apple_s2ram_ka_set << 48);
	/* [tr] build 47's steps: the PMP's device requests before, and after | PMP-STATUS's low byte << 40 | the SoC
	 * estimator's words with bit 0 << 48 | requests written << 56 | estimator written << 57 */
	if (apple_s2ram_b46 & (S2RAM_B46_PSREQ | S2RAM_B46_SOCDPE))
		apple_s2ram_socd_mark(0x1a0, apple_s2ram_psreq[0],
				      (apple_s2ram_psreq[1] & GENMASK_ULL(39, 0)) | (apple_s2ram_psreq[2] & 0xff) << 40 |
				      (u64)(apple_s2ram_socdpe_on & 0xff) << 48 | (u64)apple_s2ram_psreq_set << 56 |
				      (u64)apple_s2ram_socdpe_set << 57);
	if (apple_s2ram_late_ret != 1)
		apple_s2ram_socd_mark(0x1a1, (u32)apple_s2ram_late_ret, apple_s2ram_late_info);
	/* [tr] build 50-52's words: those lowered | the waits timed out << 32; the first timeout's index << 32 | its word */
	if (apple_s2ram_b46 & (S2RAM_B46_ATC | S2RAM_B46_GATED | S2RAM_B46_AESPHY | S2RAM_B46_OCLA))
		apple_s2ram_socd_mark(0x1a2, apple_s2ram_lowered | (u64)apple_s2ram_lower_to << 32,
				      apple_s2ram_lower_first);
	if (apple_s2ram_b46 & S2RAM_B46_PCIE)
		apple_s2ram_socd_mark(0x1a3, apple_s2ram_pcie_seen[0], apple_s2ram_pcie_seen[1]);
	if (apple_s2ram_b46 & S2RAM_B46_PCIE_RC)
		apple_s2ram_socd_mark(0x1a4, apple_s2ram_pcie_park_seen[0], apple_s2ram_pcie_park_seen[1]);
	/* [tr] build 62: the clusters' DVFM CMD after APSC off, E | P0 << 32; P1 | the missed waits << 32 */
	if (apple_s2ram_dvfm_set)
		apple_s2ram_socd_mark(0x1a6, (u32)apple_s2ram_dvfm_after[0] | apple_s2ram_dvfm_after[1] << 32,
				      (u32)apple_s2ram_dvfm_after[2] | (u64)apple_s2ram_dvfm_missed << 32);
	apple_s2ram_socd_vals(0x10d);
	if (apple_s2ram_dry()) {
		/* until the observer's IPI; were it never to wake, this core's own timer ends the wait after 10 s */
		u64 f = read_sysreg(cntfrq_el0);

		end = read_sysreg(cntvct_el0) + 10 * f;
		isb();
		write_sysreg(read_sysreg(cntpct_el0) + 10 * f, cntp_cval_el0);
		write_sysreg(ARCH_TIMER_CTRL_ENABLE, cntp_ctl_el0);
		isb();
	}
	/* [tr] build 64: the cores already at EL1 | the PTD's actual after its 0 << 16 (b46 65536) */
	if (own && apple_s2ram_el1_due()) {
		apple_s2ram_socd_mark(0x1a7, cpumask_bits(&apple_cpus_el1)[0], apple_s2ram_psreq[3]);
		/* [tr] build 65: Aurora's commit's steps (b46 131072) */
		if (apple_s2ram_b46 & S2RAM_B46_AURW)
			apple_s2ram_socd_mark(0x1a8, apple_s2ram_aurw_seen[0], apple_s2ram_aurw_seen[1]);
		/* [tr] build 67: the SPMI statuses acked after the commit (b46 262144) */
		if (apple_s2ram_b46 & S2RAM_B46_SPMIACK)
			apple_s2ram_socd_mark(0x1a9, apple_s2ram_spmiack_seen[0], apple_s2ram_spmiack_seen[1]);
		apple_s2ram_stage(0x46);
		apple_s2ram_clean_sw();
		apple_s2ram_el1_wfi(smp_processor_id());
	}
	do {
		apple_s2ram_lost += apple_cpu_sleep_wfi();
		/* [tr] build 59: what ended the first and the last WFI */
		fiq_last = apple_s2ram_fiqsrc();
		if (!apple_s2ram_wfis)
			fiq_first = fiq_last;
		apple_s2ram_wfis++;
	} while (read_sysreg(cntvct_el0) < end && !(apple_s2ram_dry() && smp_load_acquire(&apple_s2ram_obs_done)));
	if (apple_s2ram_dry()) {
		write_sysreg(0, cntp_ctl_el0);
		write_sysreg_s(IPI_SR_PENDING, SYS_IMP_APL_IPI_SR_EL1);
		isb();
	}
	apple_s2ram_socd_mark(0x10e, apple_s2ram_wfis, apple_s2ram_lost);
	apple_s2ram_socd_mark(0x1a5, fiq_first, fiq_last);
	apple_s2ram_ps_read(2);
	if (apple_s2ram_dbg & 32)
		apple_s2ram_ps_putback();

	/* Three seconds of WFIs that returned: the core never went through reset */
	if (own) {
		apple_s2ram_unquiet(&q);
		write_sysreg_s(cyc, SYS_IMP_APL_CYC_OVRD);
		write_sysreg_s(c6, SYS_IMP_APL_S3_5_C15_C6_2);
		isb();
	}
	if (apple_boot_release) {
		*apple_boot_release = 0;
		dcache_clean_inval_poc((unsigned long)apple_boot_release,
				       (unsigned long)(apple_boot_release + 1));
	}

	return -EBUSY;
}

/* The flags while a suspend to RAM is under way, for the coprocessors' drivers; 0 otherwise */
unsigned int apple_s2ram_mem_flags(void)
{
	return apple_s2ram_entering ? apple_s2ram : 0;
}
EXPORT_SYMBOL_GPL(apple_s2ram_mem_flags);

bool apple_s2ram_pmp_lost(void)
{
	return READ_ONCE(apple_s2ram_pmp_gone) || apple_s2ram_pmp_lowered;
}
EXPORT_SYMBOL_GPL(apple_s2ram_pmp_lost);

/* this suspend's sleep was a real one: every block the SoC powers was off. Until the next suspend begins. */
bool apple_s2ram_power_lost(void)
{
	return apple_s2ram_slept;
}
EXPORT_SYMBOL_GPL(apple_s2ram_power_lost);

/*
 * A PMGR power word that is on: its target 0xf, no reset and no disable bit, and its actual state 0xf or auto-PM set. A
 * domain under auto-PM that nothing uses reads 0 there and comes on by an access. macOS's _setPSLevel (KC_PMGR_273
 * 0xfffffe0009be3df0) takes such a word as on too, and does not look at the actual state.
 */
static bool apple_s2ram_ps_on(u32 v)
{
	return (v & 0xf) == 0xf && !(v & (BIT(31) | BIT(30) | BIT(10))) && ((v & BIT(28)) || (v & 0xf0) == 0xf0);
}

/*
 * The GPU's AFR and GFX as they stand, for the PMP's request and for drm/asahi after a real sleep, before either has a
 * register of theirs touched: genpd kept them on through it, and what is on is the AON engine's doing. True when both
 * are on. AFR reads 0x1000030f with the GPU idle, awake as after a wake: row 7 puts its auto bit back.
 */
bool apple_s2ram_gfx_on(u32 *afr, u32 *gfx)
{
	if (!apple_s2ram_gpupm)
		return false;
	*afr = readl(apple_s2ram_gpupm + APPLE_S2RAM_GPU_AFR);
	*gfx = readl(apple_s2ram_gpupm + APPLE_S2RAM_GPU_GFX);
	return apple_s2ram_ps_on(*afr) && apple_s2ram_ps_on(*gfx);
}
EXPORT_SYMBOL_GPL(apple_s2ram_gfx_on);

/*
 * GFX's auto bit, which the AON engine's wake leaves clear and genpd sets at a power-on alone: without it GFX never
 * gates. For drm/asahi once the firmware runs, not before: a GFX that gated with its CPU stopped could lose what the
 * engine and the driver have just put back. pmgr-pwrstate.c's write for a domain on at probe; macOS's
 * _syncDevicePsStatusV1 does it at every wake. Returns the word.
 */
u32 apple_s2ram_gfx_auto(void)
{
	void __iomem *r = apple_s2ram_gpupm + APPLE_S2RAM_GPU_GFX;
	u32 v;

	if (!apple_s2ram_gpupm)
		return 0;
	v = readl(r);
	if (!(v & BIT(28)) && apple_s2ram_ps_on(v))
		writel((v & ~GENMASK(9, 8)) | BIT(28), r);
	return readl(r);
}
EXPORT_SYMBOL_GPL(apple_s2ram_gfx_auto);

/* GFX's word reads off (actual state 0), as apple_pd_cycle() has to have it */
bool apple_s2ram_gfx_off(void)
{
	return apple_s2ram_gpupm && !(readl(apple_s2ram_gpupm + APPLE_S2RAM_GPU_GFX) & 0xf0);
}
EXPORT_SYMBOL_GPL(apple_s2ram_gfx_off);

bool apple_s2ram_pcie_lost(void)
{
	return !READ_ONCE(apple_s2ram_pcie_up) &&
	       (READ_ONCE(apple_s2ram_pcie_gone) || ((apple_s2ram_pcie_seen[0] | apple_s2ram_pcie_seen[1]) >> 63));
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_lost);

void apple_s2ram_pcie_back(void)
{
	WRITE_ONCE(apple_s2ram_pcie_gone, false);
	WRITE_ONCE(apple_s2ram_pcie_up, true);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_back);

static const struct {
	u32 word;
	const char *name;
} apple_s2ram_pcie_words[] = {
	{ APPLE_S2RAM_AURW_GP, "APCIE_GP" },
	{ APPLE_S2RAM_AURW_SYS_GP, "APCIE_SYS_GP" },
	{ APPLE_S2RAM_AURW_PS0 | 0x110, "APCIE_GE" },
	{ APPLE_S2RAM_AURW_PS0 | 0x540, "APCIE_SYS_GE" },
	{ APPLE_S2RAM_AURW_PS0 | 0x550, "ANS" },
	{ APPLE_S2RAM_AURW_PS0 | 0x118, "APCIE_ST" },
	{ APPLE_S2RAM_AURW_PS0 | 0x560, "APCIE_SYS_ST" },
	{ APPLE_S2RAM_AURW_PS0 | 0x570, "APCIE_SYS_ST1" },
	{ APPLE_S2RAM_AURW_PHY_SW, "APCIE_PHY_SW" },	/* the last: apple_s2ram_pcie_phy_sw() */
};

/*
 * A word on and held, as ApplePMGR::_setPSLevel does it (rda ApplePMGR_273 0xfffffe0009be3df0): the auto-gating off,
 * the target 0xf, the actual state awaited; the auto-gating comes last, in apple_s2ram_pcie_auto(). PS_MIN is kept.
 */
static int apple_s2ram_pcie_raise(unsigned int i)
{
	void __iomem *r = apple_s2ram_aurw_reg(apple_s2ram_pcie_words[i].word);
	u32 word = apple_s2ram_pcie_words[i].word & 0xffff, v;
	bool on;

	if (!r)
		return -ENODEV;
	v = readl(r);
	on = (v & 0xff) == 0xff && !(v & (BIT(31) | BIT(28) | BIT(10)));
	if (!on) {
		writel((v & ~(BIT(31) | BIT(28) | GENMASK(12, 8))) | 0xf, r);
		on = apple_s2ram_aurw_wait(r, 0xf);
	}
	/* [tr] every word, as found and as left */
	pr_info("apple_s2ram: [tr] PCIe's power: %s %#x: %#010x, now %#010x\n", apple_s2ram_pcie_words[i].name, word, v,
		readl(r));
	if (on)
		return 0;
	pr_err("apple_s2ram: PCIe stays off: power word %#x (%s) reads %#010x\n", word, apple_s2ram_pcie_words[i].name,
	       readl(r));
	return -EIO;
}

/*
 * macOS starts the clock generator only from its stop, or from a loss of power. Here it may run: after a real sleep the
 * engine's wake program and apple_s2ram_phy_sw_back() have started it. Started again as it runs, its bit 31 stayed set
 * for good (#1051), so it is stopped first, as macOS does: APCIE_PHY_SW off (the end of _disableRootComplex, rda
 * AppleT6031PCIe_273 0xfffffe0009faa924), then _shutdownPciePLLs (0xfffffe0009fa76a0).
 */
static int apple_s2ram_gpclk_down(void)
{
	void __iomem *c = apple_s2ram_gpclk;
	u32 v;

	if (!c || !apple_s2ram_pcie_axi2af)
		return -ENODEV;
	v = readl(c);
	pr_info("apple_s2ram: [tr] PCIe's clock generator as found: %#x, %#x\n", v, readl(c + 4));
	if (!(v & (APPLE_S2RAM_GPCLK_BUSY | APPLE_S2RAM_GPCLK_ENABLE)))
		return 0;

	if (apple_s2ram_aurw_set_off(APPLE_S2RAM_AURW_PHY_SW, 0x0400004f, 0x04000340) < 0) {
		pr_err("apple_s2ram: PCIe stays off: APCIE_PHY_SW does not go off: %#010x\n",
		       readl(apple_s2ram_aurw_reg(APPLE_S2RAM_AURW_PHY_SW)));
		return -EIO;
	}
	apple_s2ram_pcie_rmw(apple_s2ram_pcie_axi2af, APPLE_S2RAM_PCIE_AXI2AF_DYN, 0);
	apple_s2ram_pcie_rmw(c, GENMASK(5, 3), 0x18);
	apple_s2ram_pcie_rmw(c, 0, APPLE_S2RAM_GPCLK_OFF);
	apple_s2ram_pcie_rmw(c, APPLE_S2RAM_GPCLK_ENABLE, 0);
	v = apple_s2ram_poll_ms(c, APPLE_S2RAM_GPCLK_BUSY, 0, 5);
	if (v & APPLE_S2RAM_GPCLK_BUSY) {
		pr_err("apple_s2ram: PCIe stays off: its clock generator does not stop: %#x\n", v);
		return -EIO;
	}
	apple_s2ram_pcie_rmw(c, 0, APPLE_S2RAM_GPCLK_OFF2);
	pr_info("apple_s2ram: [tr] PCIe's clock generator stopped: %#x, APCIE_PHY_SW %#010x\n", readl(c),
		readl(apple_s2ram_aurw_reg(APPLE_S2RAM_AURW_PHY_SW)));
	return 0;
}

/*
 * The first step of the PCIe driver's resume, as macOS's (AppleT6031PCIe::_enableRootComplex, rda AppleT6031PCIe_273
 * 0xfffffe0009fa9334): the ADT's clock gates 0-6 on, each after its parents, which macOS's PMGR driver raises first
 * (ApplePMGR::_updateDeviceStatus, rda ApplePMGR_273 0xfffffe0009be68e0). The order is the engine's wake program's
 * (0x2a140af60 +0xac4). The ANS is no gate of PCIe's but SYS_ST's and SYS_ST1's parent: genpd has it off until the
 * NVMe driver's resume, and a child raised under it stays busy with its actual state at 4. The fabric's words above
 * these are always on in the DT. GE and SYS_GE rest off under Linux; an access to GE's AXI2AF hangs the core without
 * them. Then the clock generator, stopped if it runs. APCIE_PHY_SW, gate 7, comes after its start.
 */
int apple_s2ram_pcie_power(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_pcie_words) - 1; i++) {
		int ret = apple_s2ram_pcie_raise(i);

		if (ret)
			return ret;
	}
	return apple_s2ram_gpclk_down();
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_power);

/* gate 7, once the clock generator runs */
int apple_s2ram_pcie_phy_sw(void)
{
	return apple_s2ram_pcie_raise(ARRAY_SIZE(apple_s2ram_pcie_words) - 1);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_phy_sw);

static u32 apple_s2ram_pcie_was[ARRAY_SIZE(apple_s2ram_pcie_words)];

/* pcie-apple's noirq suspend: its words as they are, before an entry holds them on by hand */
void apple_s2ram_pcie_note(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_pcie_words); i++) {
		void __iomem *r = apple_s2ram_aurw_reg(apple_s2ram_pcie_words[i].word);

		apple_s2ram_pcie_was[i] = r ? readl(r) : 0;
	}
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_note);

/*
 * The links are up: the words as apple_s2ram_pcie_note() found them. The auto-gating first, then SYS_GE and GE, which
 * rest off under Linux and which no driver holds, off again by the entry's writes, the child first. The ANS's, ST's,
 * SYS_ST's and SYS_ST1's were off for the sleep alone: genpd raises them for the NVMe driver, by now or soon, so they
 * stay on, under auto-gating as genpd leaves them.
 */
void apple_s2ram_pcie_auto(void)
{
	unsigned int i;

	/* [tr] the PHY as the park found it and as it is, before its word may gate it */
	if (apple_s2ram_pcie_phyphy && apple_s2ram_gpclk)
		pr_info("apple_s2ram: [tr] PCIe's PHY back: %#llx before the sleep, now %#llx, the clock generator %#x\n",
			apple_s2ram_pcie_park_seen[0],
			readl(apple_s2ram_pcie_phyphy) | (u64)readl(apple_s2ram_pcie_phyphy + 4) << 32,
			readl(apple_s2ram_gpclk));
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_pcie_words); i++) {
		void __iomem *r = apple_s2ram_aurw_reg(apple_s2ram_pcie_words[i].word);
		u32 v = readl(r), was = apple_s2ram_pcie_was[i];

		if ((v & 0xf) == 0xf && ((was & BIT(28)) || (!(was & 0xf) && i > 3)))
			writel((v & ~GENMASK(12, 8)) | BIT(28), r);
	}
	for (i = 3; i >= 2; i--)
		if (!(apple_s2ram_pcie_was[i] & 0xf) &&
		    apple_s2ram_aurw_set_off(apple_s2ram_pcie_words[i].word, i == 3 ? 0x0f0000ff : 0,
					     i == 3 ? 0x0f0003f0 : 0x000003f0) < 0)
			pr_warn("apple_s2ram: %s stays on after the sleep: %#010x\n", apple_s2ram_pcie_words[i].name,
				readl(apple_s2ram_aurw_reg(apple_s2ram_pcie_words[i].word)));
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_pcie_words); i++)	/* [tr] */
		pr_info("apple_s2ram: [tr] PCIe's power back: %s: %#010x before the sleep, now %#010x\n",
			apple_s2ram_pcie_words[i].name, apple_s2ram_pcie_was[i],
			readl(apple_s2ram_aurw_reg(apple_s2ram_pcie_words[i].word)));
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_auto);

/* pcie-apple has all it needs to bring the root complex and its ports back from no power */
void apple_s2ram_pcie_ready(void)
{
	WRITE_ONCE(apple_s2ram_pcie_can, true);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_ready);

static u64 apple_s2ram_wake_cnt;

/* since the boot core came back from the last real sleep; UINT_MAX without one: no device's supply was cut */
unsigned int apple_s2ram_awake_ms(void)
{
	if (!apple_s2ram_wake_cnt)
		return UINT_MAX;
	return min_t(u64, div_u64((read_sysreg(cntvct_el0) - apple_s2ram_wake_cnt) * MSEC_PER_SEC,
				  read_sysreg(cntfrq_el0)), UINT_MAX);
}
EXPORT_SYMBOL_GPL(apple_s2ram_awake_ms);

bool apple_s2ram_pci_kept(void)
{
	return READ_ONCE(apple_s2ram_pci_keep) && READ_ONCE(apple_s2ram_pcie_can);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pci_kept);

bool apple_s2ram_sep_left(void)
{
	return apple_s2ram_slept && (apple_s2ram_b46 & S2RAM_B46_SEP_LEFT);
}
EXPORT_SYMBOL_GPL(apple_s2ram_sep_left);

/*
 * [tr] A mark in the PMU's boot stage, which LLB copies into 0xf803 at the next boot when this one does
 * not end cleanly (iboot-wake.md): the last step a silent reset reached. macsmc-reboot sets the writer.
 */
void (*apple_s2ram_mark_fn)(u8 stage);
EXPORT_SYMBOL_GPL(apple_s2ram_mark_fn);

void apple_s2ram_mark(u8 stage)
{
	void (*fn)(u8 stage) = READ_ONCE(apple_s2ram_mark_fn);

	/* [tr] first in the SMC's push buffer, which outlives the reset */
	apple_s2ram_socd_vals(stage);
	/* [tr] dbg 8: no marks (build 21: do the boot stage's writes themselves end the resume?) */
	if (fn && apple_s2ram_entering && !(apple_s2ram_dbg & 8))
		fn(stage);
}
EXPORT_SYMBOL_GPL(apple_s2ram_mark);

/* [tr] a SOCD mark of the caller's (the SMC's handshake: macsmc) */
void apple_s2ram_socd(u64 step, u64 a2, u64 a3)
{
	apple_s2ram_socd_mark(step, a2, a3);
}
EXPORT_SYMBOL_GPL(apple_s2ram_socd);

/*
 * [tr] dbg 16: the normal resume runs serially, each device's call marked 0x80 + its place in dpm_list less dbg
 * bits 31:16 (0 before them), shifted right by dbg bits 10:8 (at most 0x7f), so the last mark names the device a
 * reset cut short; the order is /sys/kernel/debug/dpm_order's
 */
bool apple_s2ram_dev_trace(void)
{
	return apple_s2ram_entering && (apple_s2ram_dbg & 16);
}

void apple_s2ram_dev_mark(unsigned int place)
{
	void (*fn)(u8 stage) = READ_ONCE(apple_s2ram_mark_fn);

	unsigned int off = apple_s2ram_dbg >> 16;

	if (apple_s2ram_dev_trace())
		apple_s2ram_socd_vals(0x400 | place);
	if (fn && apple_s2ram_dev_trace())
		fn(0x80 | (place < off ? 0 : min((place - off) >> ((apple_s2ram_dbg >> 8) & 7), 0x7fU)));
}

static int apple_s2ram_valid(suspend_state_t state)
{
	return state == PM_SUSPEND_MEM && (apple_s2ram & S2RAM_ENTER);
}

/*
 * b46 1048576 (build 69): bit 31 of the PMGR's SoC power-gate words, set for the die at +0 and at +0x40 by macOS's
 * restoreHW (AppleT6031PMGR_273 0xfffffe0009fb4808, through write/readPMGRSOCPwrGateReg) and, on this SoC's bigger
 * bin, by Aurora's driver at its probe and at each wake. Set before any domain goes off and left set, as there: an idle
 * boot with both set ran as one without (docs/power/IDLE-SOC.md).
 */
#define APPLE_S2RAM_PWRGATE_PA	0x292828000ULL
#define APPLE_S2RAM_PWRGATE_EN	BIT(31)
static const u8 apple_s2ram_pwrgate_off[] = { 0x00, 0x40 };
static void __iomem *apple_s2ram_pwrgate;

static void apple_s2ram_pwrgate_enable(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_pwrgate_off); i++) {
		void __iomem *r = apple_s2ram_pwrgate + apple_s2ram_pwrgate_off[i];
		u32 v = readl(r);

		writel(v | APPLE_S2RAM_PWRGATE_EN, r);
		pr_info("apple_s2ram: build 69's step: the power-gate word +%#x %#010x -> %#010x\n",
			apple_s2ram_pwrgate_off[i], v, readl(r));
	}
}

/* [tr] build 70: apple_s2ram_sample_run() */
static unsigned int apple_s2ram_sample;
core_param(apple_s2ram_sample, apple_s2ram_sample, uint, 0644);
#define APPLE_S2RAM_SAMPLE_BUF	SZ_128M
#define APPLE_S2RAM_SAMPLE_VALS	12
static u8 *apple_s2ram_sample_buf;

static void apple_s2ram_pins_save(void);

static void apple_s2ram_last_over(void);

/*
 * Build 95: a real sleep after another. The engine's program raises the PMP, waits with no time-out for its CPU's stopped
 * bit, then lowers it. A PMP that is back is put to sleep and stopped by the entry. One that is lost has not run since its
 * reset, so it should read stopped, as its CPU_STATUS does after the SoC's (0x2a), unless something started it and got no
 * answer. The word is read only with the PMP's power word at 0xf, as the last step reads it: the wake leaves that at
 * clock-gated (0xf000244), where a read is not known to end, and where nothing can have started the CPU.
 */
static bool apple_s2ram_again(void)
{
	bool lost = apple_s2ram_pmp_lost();
	u32 ps = apple_s2ram_pmpps ? readl(apple_s2ram_pmpps) : 0, v = 0;

	if (lost && apple_s2ram_pmp_stat && FIELD_GET(GENMASK(7, 4), ps) == 0xf) {
		v = readl(apple_s2ram_pmp_stat);
		if (!(v & APPLE_S2RAM_PMP_STOPPED)) {
			pr_err("apple_s2ram: refused: the PMP was started and does not answer (its power word %#x, its status %#x): the engine would wait for its stop without end\n",
			       ps, v);
			return false;
		}
	}
	pr_info("apple_s2ram: b95: real sleep %u of this boot; the PMP %s (its power word %#x, its status %#x), PCIe %s\n",
		apple_s2ram_sleeps + 1, lost ? "lost" : "back", ps, v, apple_s2ram_pcie_lost() ? "lost" : "back");
	return true;
}

static int apple_s2ram_begin(suspend_state_t state)
{
	/* build 95: the last sleep's end, then every test asks about this one (->end runs after a refusal here too) */
	apple_s2ram_last_over();
	apple_s2ram_slept = false;
	apple_s2ram_pmp_rtk = NULL;	/* pmp.rs's late suspend sets it, if the PMP is there */
	apple_s2ram_entering = state == PM_SUSPEND_MEM;
	if (apple_s2ram_entering && apple_s2ram_sleeps && !apple_s2ram_again())
		return -EBUSY;
	WRITE_ONCE(apple_s2ram_ps_hold, false);
	if (apple_s2ram_entering && !apple_s2ram_sample) {
		int ret = apple_s2ram_pmp_begin();

		if (ret)
			return ret;
	}
	/* build 70: written, so that its reads go to the memory and not to the zero page's one line */
	if (apple_s2ram_entering && apple_s2ram_sample && !apple_s2ram_sample_buf) {
		apple_s2ram_sample_buf = vmalloc(APPLE_S2RAM_SAMPLE_BUF);
		if (apple_s2ram_sample_buf)
			memset(apple_s2ram_sample_buf, 0x5a, APPLE_S2RAM_SAMPLE_BUF);
	}
	/* [tr] b46 32768: the cores at EL1 counted from here, as the secondaries go down before the entry */
	cpumask_clear(&apple_cpus_el1);
	/* b63: the keyboard light's PWM as lit now, before the LED core turns it off */
	if (apple_s2ram_entering && (apple_s2ram_b46 & S2RAM_B46_WITNESS))
		apple_s2ram_witness_read();
	if (apple_s2ram_entering && (apple_s2ram & S2RAM_OBS_SLEEP)) {
		const unsigned int ok = S2RAM_ENTER | S2RAM_BOOT_AWAKE | S2RAM_MACOS_ORDER | S2RAM_OBSERVER |
					S2RAM_OBS_SLEEP;

		/* a practice run touches no other block; every run needs the deadline as its way back */
		if ((apple_s2ram_dry() && ((apple_s2ram & ~ok) || apple_s2ram_b46)) || !(apple_s2ram & S2RAM_OBSERVER) ||
		    !apple_s2ram_dl ||
		    (apple_s2ram_dbg & 3) || !(apple_s2ram_deadline || (apple_s2ram & S2RAM_WD_OFF)) ||
		    !apple_s2ram_obs || apple_s2ram_obs >= nr_cpu_ids || !cpu_online(apple_s2ram_obs)) {
			pr_err("apple_s2ram: flags %#x refused: no deadline, no observer, or a practice run with other flags\n",
			       apple_s2ram);
			return -EINVAL;
		}
		pr_info("apple_s2ram: %s, the observer CPU %u (cluster %u %s), clusters %#x take part\n",
			apple_s2ram_dry() ? "a practice run" : "a real entry", apple_s2ram_obs,
			(u32)MPIDR_AFFINITY_LEVEL(cpu_logical_map(apple_s2ram_obs), 1),
			apple_s2ram_clu_in(apple_s2ram_obs) ? "takes part" : "stays out", apple_s2ram_clu_mask);
	}
	/* build 80: E and P1 told to go in the clusters' step, not first, would go before their cores have stop bits */
	if (apple_s2ram_entering && !apple_s2ram_sample && (apple_s2ram & S2RAM_CLU_OFF) &&
	    (apple_s2ram_b46 & S2RAM_B46_TELL) && !((apple_s2ram_b46 & S2RAM_B46_EARLY) && apple_s2ram_el1_due())) {
		pr_err("apple_s2ram: b46 %#x refused with flags %#x: 1073741824 with flag 128 needs 2147483648 and 32768\n",
		       apple_s2ram_b46, apple_s2ram);
		return -EINVAL;
	}
	/* b81 1: every core goes through the late step, none returns, and all three clusters take part */
	if (!apple_s2ram_sample && apple_s2ram_order()) {
		const unsigned int need = S2RAM_SEC_DEEP | S2RAM_SEC_MASK | S2RAM_SEC_LATE | S2RAM_CLU_OFF | S2RAM_S2RT |
					  S2RAM_MACOS_ORDER;
		unsigned int cpu, seen = 0;

		if ((apple_s2ram & need) != need || (apple_s2ram & S2RAM_OBSERVER) || !apple_cpu_start ||
		    !apple_s2ram_clu || !apple_s2ram_s2rt || apple_s2ram_clu_mask != 7) {
			pr_err("apple_s2ram: b81 %#x refused with flags %#x: 1 needs %#x without the observer, and all three clusters\n",
			       apple_s2ram_b81, apple_s2ram, need);
			return -EINVAL;
		}
		/* a cluster with no core awake has nobody to raise bit 10, and its program would hold the engine */
		for_each_online_cpu(cpu)
			seen |= BIT(MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1));
		if (seen != 7 || num_online_cpus() != num_possible_cpus()) {
			pr_err("apple_s2ram: b81 %#x refused: 1 needs every core online, in all three clusters (%u of %u, clusters %#x)\n",
			       apple_s2ram_b81, num_online_cpus(), num_possible_cpus(), seen);
			return -EINVAL;
		}
	}
	if (apple_s2ram_entering && !apple_s2ram_sample && apple_s2ram_eobs) {
		unsigned int mode = apple_s2ram_eobs & S2RAM_EOBS_MODE;
		int ret = -EINVAL;

		if (apple_s2ram_eobs >= 32 * (S2RAM_EOBS_SETS + 1) || !mode ||
		    ((apple_s2ram_eobs & S2RAM_EOBS_SET) && !(apple_s2ram_eobs & S2RAM_EOBS_LATE)) ||
		    (apple_s2ram_eobs > S2RAM_EOBS_MODE && mode == S2RAM_EOBS_P1) ||
		    ((apple_s2ram_eobs & S2RAM_EOBS_LATE) && (apple_s2ram_eobs & (S2RAM_EOBS_QUIET | S2RAM_EOBS_TIMED))) ||
		    (apple_s2ram & S2RAM_OBSERVER) ||
		    !(apple_s2ram_b46 & S2RAM_B46_LAST) || !apple_s2ram_el1_due() ||
		    (mode != S2RAM_EOBS_ANE_AON && !apple_s2ram_order()))
			pr_err("apple_s2ram: [tr] eobs %u refused: a real entry with b46 536870912, 1 and 2 with b81 1 (%#x)\n",
			       apple_s2ram_eobs, apple_s2ram_b81);
		else
			ret = apple_s2ram_eobs_install();
		if (ret)
			return ret;
	}
	if (apple_s2ram_entering && apple_s2ram_b46 && !apple_s2ram_sample) {
		/* build 46's steps run in macOS's order only, the PMP's after its CPU's stop */
		if (!(apple_s2ram & S2RAM_MACOS_ORDER) || (apple_s2ram & S2RAM_BOOT_AWAKE) ||
		    ((apple_s2ram_b46 & S2RAM_B46_PMP_OFF) && !(apple_s2ram & S2RAM_PMP_STOP)) ||
		    ((apple_s2ram_b46 & S2RAM_B46_PSREQ) &&
		     (apple_s2ram & (S2RAM_PMP_STOP | S2RAM_PMP_SLEEP)) != (S2RAM_PMP_STOP | S2RAM_PMP_SLEEP)) ||
		    ((apple_s2ram_b46 & S2RAM_B46_PCIE_RC) && !(apple_s2ram_b46 & S2RAM_B46_PCIE)) ||
		    ((apple_s2ram_b46 & S2RAM_B46_PTD0) && !(apple_s2ram_b46 & S2RAM_B46_PSREQ)) ||
		    ((apple_s2ram_b46 & S2RAM_B46_AURW) && !(apple_s2ram_b46 & S2RAM_B46_EL1)) ||
		    ((apple_s2ram_b46 & S2RAM_B46_LAST) && !(apple_s2ram_b46 & S2RAM_B46_AURW)) ||
		    ((apple_s2ram_b46 & S2RAM_B46_PMPLATE) &&
		     (!(apple_s2ram_b46 & S2RAM_B46_EL1) || !(apple_s2ram & S2RAM_PMP_SLEEP))) ||
		    ((apple_s2ram_b46 & S2RAM_B46_SPMIACK) &&
		     (!(apple_s2ram_b46 & S2RAM_B46_EL1) || !(apple_s2ram & S2RAM_S2RT))) ||
		    (apple_s2ram_b46 & ~S2RAM_B46_ALL)) {
			pr_err("apple_s2ram: b46 %#x refused with flags %#x (needs 131072, 2097152 for the PMP's step, 512 and 2097152 for the requests; 2048 needs 1024, 65536 needs 4, 131072 needs 32768, 262144 needs 32768 and flag 64)\n",
			       apple_s2ram_b46, apple_s2ram);
			return -EINVAL;
		}
		pr_info("apple_s2ram: build 46-54's steps %#x: the PMP's domain off %s, KeepAlive off %s, the clusters' requests off %s, the SoC estimator off %s, the words off: USB-C %s, SoC %s, AES and APCIE_PHY_SW %s, NUB_OCLA %s; the PCIe ports down %s, the root complex parked %s\n",
			apple_s2ram_b46, str_yes_no(apple_s2ram_b46 & S2RAM_B46_PMP_OFF),
			str_yes_no(apple_s2ram_b46 & S2RAM_B46_KEEPALIVE), str_yes_no(apple_s2ram_b46 & S2RAM_B46_PSREQ),
			str_yes_no(apple_s2ram_b46 & S2RAM_B46_SOCDPE), str_yes_no(apple_s2ram_b46 & S2RAM_B46_ATC),
			str_yes_no(apple_s2ram_b46 & S2RAM_B46_GATED), str_yes_no(apple_s2ram_b46 & S2RAM_B46_AESPHY),
			str_yes_no(apple_s2ram_b46 & S2RAM_B46_OCLA), str_yes_no(apple_s2ram_b46 & S2RAM_B46_PCIE),
			str_yes_no(apple_s2ram_b46 & S2RAM_B46_PCIE_RC));
	}
	/*
	 * The ports go down. Unless pcie-apple brings them back, a PCI device's resume would read its configuration
	 * space through a dead host, in the noirq resume, and hang the boot core; and its driver must cope with a device
	 * that was reset (apple_s2ram_pci_keep). Not dry runs, which stop short of that.
	 */
	if (apple_s2ram_entering && !apple_s2ram_sample && !apple_s2ram_dry() &&
	    (apple_s2ram_b46 & (S2RAM_B46_PCIE | S2RAM_B46_EL1)) &&
	    (!apple_s2ram_pci_kept() || apple_s2ram_pcie_lost())) {
		struct pci_dev *pdev = pci_get_device(PCI_ANY_ID, PCI_ANY_ID, NULL);

		if (pdev) {
			pr_err("apple_s2ram: b46 %#x refused with %s on the PCI bus: %s; remove the root ports first (echo 1 > /sys/bus/pci/devices/0000:00:0N.0/remove)\n",
			       apple_s2ram_b46, pci_name(pdev),
			       !READ_ONCE(apple_s2ram_pcie_can) ? "no port comes back from a real sleep" :
			       apple_s2ram_pcie_lost() ? "the ports did not come back from the last one" :
			       "apple_s2ram_pci_keep is 0");
			pci_dev_put(pdev);
			return -EBUSY;
		}
	}
	if (apple_s2ram_entering && (apple_s2ram_b46 & S2RAM_B46_PWRGATE)) {
		if (!apple_s2ram_pwrgate) {
			pr_err("apple_s2ram: b46 1048576 refused: the power-gate words are not mapped\n");
			return -ENOMEM;
		}
		apple_s2ram_pwrgate_enable();
	}
	if (apple_s2ram_entering && apple_s2ram_b81_on(S2RAM_B81_ERR) && apple_s2ram_err_map()) {
		pr_err("apple_s2ram: b81 2097152 refused: the memory controllers are not mapped\n");
		return -ENOMEM;
	}
	if (apple_s2ram_entering) {
		int ret = apple_aic_s2r_alloc();

		if (ret) {
			pr_err("apple_s2ram: no room for the AIC's state (%d): no entry\n", ret);
			return ret;
		}
		apple_s2ram_pins_save();
	}
	WRITE_ONCE(apple_s2ram_ps_hold, apple_s2ram_entering && (apple_s2ram_b46 & S2RAM_B46_LAST));
	apple_s2ram_socd_begin();
	apple_s2ram_socd_vals(0x180);
	apple_s2ram_rest_read();
	/*
	 * macOS's SMC watchdog as enableAPWatchdog leaves it, before any device's suspend tells the SMC of the sleep
	 * (macsmc's slpw, WKTP, slpa): the configuration, then the deadline. ->prepare re-arms the deadline.
	 */
	if (apple_s2ram_entering && (apple_s2ram & S2RAM_APWD) && apple_s2ram_apwd) {
		apple_s2ram_apwd_was = readl(apple_s2ram_apwd);
		writel((apple_s2ram_apwd_was & ~0xffU) | 4, apple_s2ram_apwd);
		apple_s2ram_apwd_set = true;
		if (!(apple_s2ram_dbg & 2))
			apple_s2ram_deadline_arm();
		pr_info("apple_s2ram: [tr] the SMC's AP watchdog configuration %#x -> %#x, the engines' word %#x, AON +0x44 %#x\n",
			apple_s2ram_apwd_was, readl(apple_s2ram_apwd), readl(apple_s2ram_apwd + APPLE_S2RAM_APWD_MSG),
			apple_s2ram_obsm[4] ? readl(apple_s2ram_obsm[4]) : ~0U);
	}
	/* as psci_system_suspend_begin(): the drivers whose block loses its registers write them again (apple-mcc's gating) */
	if (apple_s2ram_entering)
		pm_set_suspend_via_firmware();
	return 0;
}

/* ->prepare armed the ways back; ->end, once every device resumed, disarms them (the SEP's wake runs there) */
static bool apple_s2ram_ways;

/* The ways back, before any secondary goes down */
/*
 * [tr] ClkGen's words that program 0x20 puts on the crystal, and the audio oscillators' dividers, before a suspend to RAM
 * and at its end: after a real sleep, those that read otherwise. The wake's programs write 54 of the 134 back and no
 * divider (read in their code); nothing is written here. Bit 30 is a switch under way, bit 8 a clock with no user.
 */
#define APPLE_S2RAM_NCO_N	4
#define APPLE_S2RAM_NCO_WORDS	5	/* control, divider, two increments, the accumulator's start */
static u32 apple_s2ram_ckg_was[ARRAY_SIZE(apple_s2ram_ckg_sw)];
static u32 apple_s2ram_nco_was[APPLE_S2RAM_NCO_N][APPLE_S2RAM_NCO_WORDS];
static bool apple_s2ram_ckg_kept;
static bool apple_s2ram_ckg_due;	/* the last sleep left some otherwise */

static void apple_s2ram_ckg_look(bool after)
{
	unsigned int i, k, n = 0;

	if (!apple_s2ram_ckg || !apple_s2ram_nco || (after && !apple_s2ram_ckg_kept))
		return;
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ckg_sw); i++) {
		u32 o = apple_s2ram_ckg_sw[i] & ~3, v = readl(apple_s2ram_ckg + o);

		if (!after)
			apple_s2ram_ckg_was[i] = v;
		else if ((v ^ apple_s2ram_ckg_was[i]) & ~(BIT(30) | BIT(8)) && ++n)
			pr_info("apple_s2ram: [tr] clock %#05x: %#010x, now %#010x\n", o, apple_s2ram_ckg_was[i], v);
	}
	for (i = 0; i < APPLE_S2RAM_NCO_N; i++) {
		for (k = 0; k < APPLE_S2RAM_NCO_WORDS; k++) {
			u32 v = readl(apple_s2ram_nco + i * 0x4000 + 4 * k);

			if (!after)
				apple_s2ram_nco_was[i][k] = v;
			else if (v != apple_s2ram_nco_was[i][k])
				pr_info("apple_s2ram: [tr] oscillator %u +%#x: %#010x, now %#010x\n", i, 4 * k,
					apple_s2ram_nco_was[i][k], v);
		}
	}
	if (after)
		pr_info("apple_s2ram: [tr] %u of %zu clocks read otherwise than before the sleep\n", n, ARRAY_SIZE(apple_s2ram_ckg_sw));
	apple_s2ram_ckg_kept = !after;
	apple_s2ram_ckg_due = after && n;
}

/*
 * apple_s2ram_ckg_back: the clocks a real sleep left on the crystal put back on the source they had, 1 all but the ANS's,
 * 2 the ANS's; 0 by default. At the command line, at each real sleep's end; written while the system runs, at once, for the
 * last sleep. Only a source on PLL0, 1, 2 or 4, on each of which the wake's own program puts other words: not 0x010, 0x014
 * and 0x134, whose source is the nub's, nor the audio's four (apple_s2ram_mcasw_back()), on the NCOs. A switch that does
 * not end in 1 ms is taken back, and is the last.
 */
#define APPLE_S2RAM_CKG_SRC	GENMASK(27, 24)
#define APPLE_S2RAM_CKG_ANS	0x058
static void apple_s2ram_ckg_put(unsigned int which)
{
	unsigned int i, n = 0;

	if (!which || !apple_s2ram_ckg_due)
		return;
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ckg_sw); i++) {
		u32 o = apple_s2ram_ckg_sw[i] & ~3, was = apple_s2ram_ckg_was[i], v = readl(apple_s2ram_ckg + o);

		if ((v & APPLE_S2RAM_CKG_SRC) || FIELD_GET(APPLE_S2RAM_CKG_SRC, was) < 5 || o == 0x134 ||
		    (o >= APPLE_S2RAM_MCASW && o < APPLE_S2RAM_MCASW + 0x10) ||
		    !(which & (o == APPLE_S2RAM_CKG_ANS ? 2 : 1)))
			continue;
		writel(was & ~BIT(30), apple_s2ram_ckg + o);
		if (apple_s2ram_poll_1ms(apple_s2ram_ckg + o, BIT(30), 0) & BIT(30)) {
			writel(v & ~BIT(30), apple_s2ram_ckg + o);
			pr_err("apple_s2ram: clock %#05x: no switch to %#010x\n", o, was);
			break;
		}
		n++;
	}
	pr_info("apple_s2ram: %u clocks put back on their PLLs\n", n);
}

static unsigned int apple_s2ram_ckg_back;

static int apple_s2ram_ckg_back_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_uint(val, kp);

	if (!ret && system_state == SYSTEM_RUNNING)
		apple_s2ram_ckg_put(apple_s2ram_ckg_back);
	return ret;
}

static const struct kernel_param_ops apple_s2ram_ckg_back_ops = {
	.set = apple_s2ram_ckg_back_set,
	.get = param_get_uint,
};
core_param_cb(apple_s2ram_ckg_back, &apple_s2ram_ckg_back_ops, &apple_s2ram_ckg_back, 0644);

static int apple_s2ram_prepare(void)
{
	apple_s2ram_ckg_look(false);
	cpumask_clear(&apple_cpus_late_deep);
	apple_s2ram_release = false;
	apple_s2ram_nlooks = 0;
	memset(apple_s2ram_pmp_seen, 0xff, sizeof(apple_s2ram_pmp_seen));
	apple_s2ram_ka_nonzero = 0;
	memset(apple_s2ram_psreq, 0xff, sizeof(apple_s2ram_psreq));
	apple_s2ram_socdpe_on = 0;
	memset(apple_s2ram_obs_fiq, 0, sizeof(apple_s2ram_obs_fiq));
	apple_s2ram_obs_done = false;
	if (!(apple_s2ram_dbg & 1))
		apple_s2ram_wdt_arm();
	if (!(apple_s2ram_dbg & 2))
		apple_s2ram_deadline_arm();
	apple_s2ram_ways = true;
	apple_s2ram_keep_prepare();
	apple_s2ram_slots_prepare();
	apple_s2ram_ps_read(0);
	apple_s2ram_socd_vals(0x181);
	pr_info("apple_s2ram: prepared (dbg %#x)\n", apple_s2ram_dbg);
	return 0;
}

/*
 * [tr] build 70: apple_s2ram_sample=MS: the entry stops short of its commit, samples the SoC power-state block's +0x8
 * and +0xc and the AON engine's +0x44 for MS a phase from a loop that stays in the caches, and returns, so the suspend
 * ends as a normal resume. +0x8 at rest is 0x03f3f007: bits 2:0 the clusters, 17:12 and 25:20 six each, as many as
 * t6034's AMCCs (inferred). Quiet, then the control, a read of a buffer larger than the memory cache, then quiet
 * again: do 17:12 follow the memory's traffic, and who makes any with every other core parked?
 */
static void apple_s2ram_sample_phase(const char *what, const u8 *buf)
{
	struct { u32 v, n; } val[APPLE_S2RAM_SAMPLE_VALS] = {};
	u32 bit[32] = {}, n = 0, other = 0, orc = 0, andc = ~0U, or44 = 0, and44 = ~0U, sum = 0;
	u64 end = read_sysreg(cntvct_el0) + (u64)min(apple_s2ram_sample, 5000U) * read_sysreg(cntfrq_el0) / 1000;
	size_t at = 0;
	unsigned int i;

	do {
		u32 v = readl_relaxed(apple_s2ram_sps + 0x8), c;

		for (i = 0; i < 32; i++)
			bit[i] += (v >> i) & 1;
		for (i = 0; i < APPLE_S2RAM_SAMPLE_VALS; i++) {
			if (val[i].n && val[i].v != v)
				continue;
			val[i].v = v;
			val[i].n++;
			break;
		}
		other += i == APPLE_S2RAM_SAMPLE_VALS;
		if (!(n++ & 15)) {
			c = readl_relaxed(apple_s2ram_sps + 0xc);
			orc |= c;
			andc &= c;
			c = readl_relaxed(apple_s2ram_aon + 0x44);
			or44 |= c;
			and44 &= c;
		}
		for (i = 0; buf && i < 256; i++, at = (at + 128) % APPLE_S2RAM_SAMPLE_BUF)
			sum += READ_ONCE(buf[at]);
	} while (read_sysreg(cntvct_el0) < end);

	pr_info("apple_s2ram: [tr] sample %s: %u reads of +0x8; +0xc or %#x and %#x; AON +0x44 or %#x and %#x (%u)\n",
		what, n, orc, andc, or44, and44, sum & 1);
	for (i = 0; i < APPLE_S2RAM_SAMPLE_VALS && val[i].n; i++)
		pr_info("apple_s2ram: [tr] sample %s: %#010x %u\n", what, val[i].v, val[i].n);
	pr_info("apple_s2ram: [tr] sample %s: %u of other values; per mille set, bits 0-2 %u %u %u, 12-17 %u %u %u %u %u %u, 20-25 %u %u %u %u %u %u\n",
		what, other, (u32)(1000ULL * bit[0] / n), (u32)(1000ULL * bit[1] / n), (u32)(1000ULL * bit[2] / n),
		(u32)(1000ULL * bit[12] / n), (u32)(1000ULL * bit[13] / n), (u32)(1000ULL * bit[14] / n),
		(u32)(1000ULL * bit[15] / n), (u32)(1000ULL * bit[16] / n), (u32)(1000ULL * bit[17] / n),
		(u32)(1000ULL * bit[20] / n), (u32)(1000ULL * bit[21] / n), (u32)(1000ULL * bit[22] / n),
		(u32)(1000ULL * bit[23] / n), (u32)(1000ULL * bit[24] / n), (u32)(1000ULL * bit[25] / n));
}

static int apple_s2ram_sample_run(void)
{
	if (!apple_s2ram_sps || !apple_s2ram_aon || !apple_s2ram_sample_buf) {
		pr_err("apple_s2ram: [tr] no sample: the blocks are not mapped, or no buffer\n");
		return -ENODEV;
	}
	apple_s2ram_sample_phase("quiet 1", NULL);
	apple_s2ram_sample_phase("traffic", apple_s2ram_sample_buf);
	apple_s2ram_sample_phase("quiet 2", NULL);
	/* b71: with b46 2097152, again with the AOP and the MTP off; they stay off until the next boot */
	if ((apple_s2ram_b46 & S2RAM_B46_HALTPS) && apple_s2ram_halt) {
		apple_s2ram_halt_words();
		pr_info("apple_s2ram: [tr] the AOP's and MTP's words off: %u waits timed out, the first %#llx\n",
			apple_s2ram_halt_to, apple_s2ram_halt_first);
		apple_s2ram_sample_phase("no AOP, no MTP", NULL);
	}
	return 0;
}

/*
 * A real sleep takes the power of every block outside the always-on island, and leaves the PMGR's words as iBoot's
 * wake programs write them. genpd believes the domains it kept on through the suspend (a wakeup path's, an always-on
 * one's) still are, and an access to a block that is off hangs the core. So the words are read at ->enter, after every
 * driver and genpd, and raised again before anything else is touched, as Aurora's T6031 wake does it
 * (t6031_ps_restore_remaining(), sleep_ps_restore(): sleep-t6031.h, sleep.c): a word Linux had on that reads
 * otherwise gets its target with the auto-gating off, its actual state is waited for, then the auto-gating; one that
 * was off under auto-gating is written once; three passes, for a word whose parent comes later. DEV_DISABLE and RESET
 * are cleared, as pmgr-pwrstate.c does. The display's clusters and words come last, as there.
 */
#define APPLE_S2RAM_PS_TARGET	GENMASK(3, 0)
#define APPLE_S2RAM_PS_ACTUAL	GENMASK(7, 4)
#define APPLE_S2RAM_PS_MIN	GENMASK(19, 16)
#define APPLE_S2RAM_PS_AUTO	BIT(28)
#define APPLE_S2RAM_PS_CLR	(BIT(31) | APPLE_S2RAM_PS_AUTO | APPLE_S2RAM_PS_MIN | GENMASK(12, 8) | APPLE_S2RAM_PS_TARGET)
#define APPLE_S2RAM_PS_PASSES	3
static u32 apple_s2ram_ps_was[ARRAY_SIZE(apple_s2ram_psall)];
static u32 apple_s2ram_clu_was[APPLE_S2RAM_DISP_EXT + 1];
static u32 apple_s2ram_disp_ret_was[2];
static struct { unsigned int raised, late, left; u64 first; u32 firstv; } apple_s2ram_back;

/*
 * Left as the wake has them: words nothing here raises, first and last of each run.
 * - the cores' (iBoot's programs, the start block; never 0x292800000: power.md)
 * - the PMP's and its SRAM's: apple_s2ram_pmp_words_up(), or left as they are and its drivers leave it alone
 * - words outside Aurora's list, no domain of the DT's: PMGR window 0 +0x510-0x530, +0x570-0x590, +0x5d8-0x620
 * - the AOP's and MTP's, which the sleep keeps on (MTP_DMA, +0x2050, is lowered with Aurora's commit's and comes back):
 *   apple_s2ram_nub_back() raises one that did go off
 * - APCIE_PHY_SW, which wants the root complex's clocks first: apple_s2ram_phy_sw_back()
 * - the GPU's GFX, off there too: only the driver's own start raises it
 */
static const u64 apple_s2ram_ps_leave[][2] = {
	{ 0x292800000, 0x2928000a0 }, { 0x292800550, 0x292800560 }, { 0x292800510, 0x292800530 },
	{ 0x292800570, 0x292800590 }, { 0x2928005d8, 0x292800620 }, { 0x2a0282000, 0x2a0282048 },
	{ 0x2a0284000, 0x2a02880ff }, { 0x292280580, 0x292280580 }, { 0x408e80110, 0x408e80110 },
};

static bool apple_s2ram_ps_left(u64 pa)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ps_leave); i++)
		if (pa >= apple_s2ram_ps_leave[i][0] && pa <= apple_s2ram_ps_leave[i][1])
			return true;
	return false;
}

/* DISP_SYS, DISP_FE, DISP_CPU, their children, ANE_SYS: behind the clusters CLU3-5 */
static bool apple_s2ram_ps_clustered(u64 pa)
{
	return pa == 0x292280200 || pa == 0x292280298 || pa == 0x2922802a0 || pa == 0x292280520 ||
	       (pa >= 0x292280498 && pa <= 0x2922804e0);
}

static bool apple_s2ram_ps_lost(u32 was, u32 now)
{
	if (!(was & APPLE_S2RAM_PS_TARGET))
		return false;
	if ((was ^ now) & (APPLE_S2RAM_PS_TARGET | APPLE_S2RAM_PS_AUTO) || (now & (BIT(31) | BIT(10))))
		return true;
	/* an externally clocked one may never read its target: as before the sleep is as good */
	return !(was & APPLE_S2RAM_PS_AUTO) && ((was ^ now) & APPLE_S2RAM_PS_ACTUAL) &&
	       FIELD_GET(APPLE_S2RAM_PS_ACTUAL, now) != FIELD_GET(APPLE_S2RAM_PS_TARGET, was);
}

static void apple_s2ram_ps_raise(void __iomem *r, u32 was)
{
	u32 v = (readl(r) & ~APPLE_S2RAM_PS_CLR) | (was & (APPLE_S2RAM_PS_TARGET | APPLE_S2RAM_PS_MIN));

	if (!(was & APPLE_S2RAM_PS_AUTO) || (was & APPLE_S2RAM_PS_ACTUAL)) {
		writel(v, r);
		apple_s2ram_poll_1ms(r, APPLE_S2RAM_PS_ACTUAL,
				     FIELD_PREP(APPLE_S2RAM_PS_ACTUAL, was & APPLE_S2RAM_PS_TARGET));
	}
	if (was & APPLE_S2RAM_PS_AUTO)
		writel(v | APPLE_S2RAM_PS_AUTO, r);
}

static void apple_s2ram_ps_save(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++)
		apple_s2ram_ps_was[i] = apple_s2ram_psallm[i] ? readl(apple_s2ram_psallm[i]) : 0;
	for (i = 0; apple_s2ram_clu && i < ARRAY_SIZE(apple_s2ram_clu_was); i++)
		apple_s2ram_clu_was[i] = readl(apple_s2ram_clu + 4 * i);
	if (apple_s2ram_disp_ret) {
		apple_s2ram_disp_ret_was[0] = readl(apple_s2ram_disp_ret);
		apple_s2ram_disp_ret_was[1] = readl(apple_s2ram_disp_ret + 0x24);
	}
}

static void apple_s2ram_ps_back_words(bool clustered)
{
	unsigned int i, pass, late = 0;
	u32 v;

	for (pass = 0; pass < APPLE_S2RAM_PS_PASSES; pass++) {
		late = 0;
		for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++) {
			void __iomem *r = apple_s2ram_psallm[i];

			if (!r || apple_s2ram_ps_clustered(apple_s2ram_psall[i]) != clustered ||
			    apple_s2ram_ps_left(apple_s2ram_psall[i]) ||
			    !apple_s2ram_ps_lost(apple_s2ram_ps_was[i], readl(r)))
				continue;
			if (!pass)
				apple_s2ram_back.raised++;
			apple_s2ram_ps_raise(r, apple_s2ram_ps_was[i]);
			v = readl(r);
			if (!apple_s2ram_ps_lost(apple_s2ram_ps_was[i], v))
				continue;
			late++;
			if (pass == APPLE_S2RAM_PS_PASSES - 1 && !apple_s2ram_back.first) {
				apple_s2ram_back.first = apple_s2ram_psall[i];
				apple_s2ram_back.firstv = v;
			}
		}
		if (!late)
			break;
	}
	apple_s2ram_back.late += late;
}

/*
 * Build 85: APCIE_PHY_SW (not the SSD's PHYs: the ANS parks its own), always on for Linux's genpd, which cannot know what a
 * real sleep left: the last of the engines' wake programs (0x2a140af60) raises PCIe's words, sets the ANS up and lowers
 * them all again, PHY_SW to clock-gated (0xf000244, +0xbf4). So its own way up is taken once more, +0xac4 to +0xbc8 less
 * its writes to the ANS: each word awaited (5 ms here, no limit there), the root complex's clock generator between
 * SYS_GP and GE, where its block is on. The words' own autos and targets follow in apple_s2ram_ps_back_words(); GE and
 * SYS_GE, off before the sleep, go off again in apple_s2ram_pcie_auto(), once the PCI driver has its links up.
 */
static const u32 apple_s2ram_phy_sw_up[][2] = {
	{ APPLE_S2RAM_AURW_GP, 0x0000024f }, { APPLE_S2RAM_AURW_SYS_GP, 0x0f00030f },
	{ APPLE_S2RAM_AURW_PS0 | 0x110, 0x0000024f }, { APPLE_S2RAM_AURW_PS0 | 0x540, 0x0f00030f },
	{ APPLE_S2RAM_AURW_PS0 | 0x550, 0x0f00030f }, { APPLE_S2RAM_AURW_PS0 | 0x118, 0x0000024f },
	{ APPLE_S2RAM_AURW_PS0 | 0x560, 0x0f00030f }, { APPLE_S2RAM_AURW_PS0 | 0x570, 0x0f00030f },
	{ APPLE_S2RAM_AURW_PHY_SW, 0x0f00024f },
};

static void apple_s2ram_phy_sw_back(void)
{
	void __iomem *r = apple_s2ram_aurw_reg(APPLE_S2RAM_AURW_PHY_SW);
	unsigned int i;
	u32 was = 0;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++)
		if (apple_s2ram_psall[i] == apple_s2ram_aurw_base_pa[0] + (APPLE_S2RAM_AURW_PHY_SW & 0xffff))
			was = apple_s2ram_ps_was[i];
	if (!r || !apple_s2ram_gpclk || (was & APPLE_S2RAM_PS_TARGET) != 0xf ||
	    (readl(r) & (APPLE_S2RAM_PS_TARGET | APPLE_S2RAM_PS_ACTUAL)) == 0xff)
		return;
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_phy_sw_up); i++) {
		r = apple_s2ram_aurw_reg(apple_s2ram_phy_sw_up[i][0]);
		writel(apple_s2ram_phy_sw_up[i][1], r);
		if (!apple_s2ram_aurw_wait(r, 0xf)) {
			pr_err("apple_s2ram: APCIE_PHY_SW not raised: word %#x reads %#010x\n",
			       apple_s2ram_phy_sw_up[i][0], readl(r));
			return;
		}
		if (apple_s2ram_phy_sw_up[i][0] == APPLE_S2RAM_AURW_SYS_GP) {
			writel(APPLE_S2RAM_GPCLK_CFG, apple_s2ram_gpclk + APPLE_S2RAM_GPCLK_CFG_OFF);
			writel(APPLE_S2RAM_GPCLK_BUSY | APPLE_S2RAM_GPCLK_UP, apple_s2ram_gpclk);
		}
	}
	writel((readl(r) & ~APPLE_S2RAM_PS_CLR) | 0xf | (was & APPLE_S2RAM_PS_AUTO), r);
	pr_info("apple_s2ram: APCIE_PHY_SW raised again, %#010x, the clock generator %#x\n", readl(r),
		readl(apple_s2ram_gpclk));
}

/*
 * Build 85: no engine program writes the AOP's and the MTP's words (read: no write to their pages in the whole SRAM), so
 * they should be as they were. One that lost its target, or its state without auto-gating, is raised all the same: its
 * firmware is gone, but an access to a block that is on ends, where the MTP's mailbox would hang the core.
 */
static void apple_s2ram_nub_back(void)
{
	unsigned int i, n = 0;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++) {
		u32 was = apple_s2ram_ps_was[i], now;

		if (!apple_s2ram_psallm[i] || apple_s2ram_psall[i] < 0x2a0282000 || !apple_s2ram_ps_left(apple_s2ram_psall[i]) ||
		    apple_s2ram_psall[i] > 0x2a02880ff || !(was & APPLE_S2RAM_PS_TARGET))
			continue;
		now = readl(apple_s2ram_psallm[i]);
		if ((now & APPLE_S2RAM_PS_TARGET) &&
		    ((was & APPLE_S2RAM_PS_AUTO) || !(was & APPLE_S2RAM_PS_ACTUAL) || (now & APPLE_S2RAM_PS_ACTUAL)))
			continue;
		n++;
		apple_s2ram_ps_raise(apple_s2ram_psallm[i], was);
	}
	if (n)
		pr_err("apple_s2ram: the sleep took %u of the AOP's and MTP's words: raised, their firmware is gone\n", n);
}

/*
 * The PMP's word, then its SRAM's, up from where the engine's wake program leaves them, as macOS's restoreHW has them on
 * the boot core with every other core down and before any driver (KC_PMGR_273 0xfffffe0009bef0f4 +0xdc,
 * _syncDevicePsStatusV1 0xfffffe0009c08168): the PMP's least auto state 0xf (_setPSAutoMinLevel 0xfffffe0009be3bec), the
 * target 0xf and its actual state awaited (_setPSLevel 0xfffffe0009be3df0: 8 ms, 10 here), the SRAM's alike. The words
 * are not written if one reads otherwise, nor the second if the first does not answer; nothing behind them is touched
 * here. The auto-gating (bit 28), which macOS sets last, stays off, as iBoot leaves it at a boot (0x0f0f00ff, 0x0f0000ff).
 * They stay up: the block is looked at only from its driver's early resume on.
 */
static void apple_s2ram_pmp_words_up(void)
{
	static const u32 left[2] = { 0x0f000044, 0x0f000000 }, min[2] = { 0x000f0000, 0 };
	u32 was[2] = { ~0U, ~0U }, now[2] = { ~0U, ~0U };
	unsigned int i;

	apple_s2ram_pmp_powered = false;
	if (apple_s2ram_pmp_up <= APPLE_S2RAM_PMP_UP_DRY || !apple_s2ram_pmpps)
		return;
	for (i = 0; i < 2; i++) {
		void __iomem *r = apple_s2ram_pmpps + i * APPLE_S2RAM_PMS_OFF;

		was[i] = readl(r);
		if ((was[i] & ~GENMASK(9, 8)) != left[i])
			break;
		if (min[i])
			writel(left[i] | min[i], r);
		writel(left[i] | min[i] | APPLE_S2RAM_PS_TARGET, r);
		now[i] = apple_s2ram_poll_ms(r, APPLE_S2RAM_PS_ACTUAL, APPLE_S2RAM_PS_ACTUAL, 10);
		if ((now[i] & APPLE_S2RAM_PS_ACTUAL) != APPLE_S2RAM_PS_ACTUAL)
			break;
	}
	apple_s2ram_pmp_powered = i == 2;
	pr_info("apple_s2ram: the PMP's word %#010x, then %#010x, its SRAM's %#010x, then %#010x: %s\n", was[0], now[0],
		was[1], now[1], i == 2 ? "both on" : "not on, the block stays untouched");
}

/*
 * The end of AppleT6031PMGR::restoreHW (KC_PMGR_273 0xfffffe0009fb4808), before its KeepAlive: the fabric's state 4, DCS's
 * 8, then 10, each waited for (bit 31), as no PMP answers yet. The entry left them at 3 and 6.
 */
static void apple_s2ram_perf_back(void)
{
	void __iomem *fab = apple_s2ram_mpmgr, *dcs = apple_s2ram_mpmgr + 0x400;
	u32 was[2] = { readl(fab), readl(dcs) };

	memset(apple_s2ram_perf_seen, 0, sizeof(apple_s2ram_perf_seen));
	apple_s2ram_perf_set(fab, 4, 0);
	if (!(apple_s2ram_perf_seen[0] & BIT(31)))
		apple_s2ram_perf_set(dcs, 8, 1);
	if (!((apple_s2ram_perf_seen[0] | apple_s2ram_perf_seen[1]) & BIT(31)))
		apple_s2ram_perf_set(dcs, 10, 2);
	pr_info("apple_s2ram: the fabric's state %#x, DCS's %#x after the sleep; now %#x, %#x (the waits read %#x %#x %#x)\n",
		was[0], was[1], readl(fab), readl(dcs), apple_s2ram_perf_seen[0], apple_s2ram_perf_seen[1],
		apple_s2ram_perf_seen[2]);
}

static void apple_s2ram_ps_back(void)
{
	unsigned int i;

	memset(&apple_s2ram_back, 0, sizeof(apple_s2ram_back));
	/* before any power word, as macOS's restoreHW and Aurora's first wake step: bit 31 of the power-gate words */
	if ((apple_s2ram_b46 & S2RAM_B46_PWRGATE) && apple_s2ram_pwrgate)
		apple_s2ram_pwrgate_enable();
	apple_s2ram_nub_back();
	apple_s2ram_phy_sw_back();
	apple_s2ram_ps_back_words(false);
	apple_s2ram_pmp_words_up();
	/* CLU3-5 (the ANE's, the displays'): the target, busy (bit 4) waited clear, then bit 5 with it */
	for (i = APPLE_S2RAM_CLU_CPU; apple_s2ram_clu && i < ARRAY_SIZE(apple_s2ram_clu_was); i++) {
		void __iomem *r = apple_s2ram_clu + 4 * i;

		if (!(apple_s2ram_clu_was[i] & APPLE_PMGR_CLU_STATE) || (readl(r) & APPLE_PMGR_CLU_STATE))
			continue;
		writel(0xf, r);
		apple_s2ram_poll_ms(r, APPLE_PMGR_CLU_BUSY, 0, 5);
		writel(0x2f, r);
	}
	apple_s2ram_ps_back_words(true);
	/* DISP_CPU's retention as before apple_s2ram_disp_off(), its domain on, as pmgr-pwrstate.c orders them */
	if (apple_s2ram_disp_ret && (apple_s2ram & S2RAM_DISP_OFF)) {
		writel(apple_s2ram_disp_ret_was[0], apple_s2ram_disp_ret);
		writel(apple_s2ram_disp_ret_was[1], apple_s2ram_disp_ret + 0x24);
	}
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++)
		if (apple_s2ram_psallm[i] && apple_s2ram_ps_left(apple_s2ram_psall[i]) &&
		    (apple_s2ram_psall[i] < 0x292800000 || apple_s2ram_psall[i] > 0x2928000a0) &&
		    apple_s2ram_ps_lost(apple_s2ram_ps_was[i], readl(apple_s2ram_psallm[i])))
			apple_s2ram_back.left++;
	pr_info("apple_s2ram: a real sleep: %u PS words raised again, %u not on (the first %#llx: %#010x), %u left off\n",
		apple_s2ram_back.raised, apple_s2ram_back.late, apple_s2ram_back.first, apple_s2ram_back.firstv,
		apple_s2ram_back.left);
}

/*
 * The AP's pins (pinctrl_ap): a real sleep resets them, the pin controller's driver has no sleep of its own, and the
 * ANS's flash link does not come up without them: macOS puts every one back right before the ANS runs, and Aurora's
 * T6031 wake with it (sleep.c apple_sleep_restore_pins()): 1 at +0xc48, each interrupt group's pending bits cleared,
 * then each pin written as it reads, then as it was, its lock (bit 21) last. Read in ->begin, with the pins' domain on.
 * The ADT's no-restore-gpio-pins (gpio0, 190-192 here) are neither read nor written.
 */
#define APPLE_S2RAM_PINS_PA	0x2b3000000ULL
#define APPLE_S2RAM_PINS_N	200
#define APPLE_S2RAM_PINS_SKIP0	190
#define APPLE_S2RAM_PINS_SKIP1	192
#define APPLE_S2RAM_PINS_PERST0	4	/* ports 0-3's PERST#, low-active: no port comes back */
#define APPLE_S2RAM_PINS_PERST1	7
#define APPLE_S2RAM_PINS_CTL	0xc48
#define APPLE_S2RAM_PINS_IRQ(g, w)	(0x800 + 0x40 * (g) + 4 * (w))
#define APPLE_S2RAM_PINS_GROUPS	7
#define APPLE_S2RAM_PIN_DATA	BIT(0)
#define APPLE_S2RAM_PIN_MODE	GENMASK(3, 1)
#define APPLE_S2RAM_PIN_MODE_OUT	1
#define APPLE_S2RAM_PIN_LOCK	BIT(21)
static void __iomem *apple_s2ram_pins;
static u32 apple_s2ram_pins_was[APPLE_S2RAM_PINS_N];
static bool apple_s2ram_pins_ok;

static bool apple_s2ram_pin_skipped(unsigned int pin)
{
	return pin >= APPLE_S2RAM_PINS_SKIP0 && pin <= APPLE_S2RAM_PINS_SKIP1;
}

/* on, or on once touched (auto-gated) */
static bool apple_s2ram_pins_on(void)
{
	u32 v;

	if (!apple_s2ram_pins || !apple_s2ram_ps_gpio)
		return false;
	v = readl(apple_s2ram_ps_gpio);
	return ((v >> 4) & 0xf) == 0xf || ((v & 0xf) == 0xf && (v & BIT(28)) && !(v & (BIT(31) | BIT(10))));
}

static void apple_s2ram_pins_save(void)
{
	unsigned int pin;

	apple_s2ram_pins_ok = false;
	if (!apple_s2ram_pins_on())
		return;
	for (pin = 0; pin < APPLE_S2RAM_PINS_N; pin++)
		if (!apple_s2ram_pin_skipped(pin))
			apple_s2ram_pins_was[pin] = readl(apple_s2ram_pins + 4 * pin);
	apple_s2ram_pins_ok = true;
}

static void apple_s2ram_pins_back(void)
{
	unsigned int pin, g, w, changed = 0;

	/* genpd powered the pins' domain off, so apple_s2ram_ps_back() left it as the wake had it */
	if (apple_s2ram_pins_ok && apple_s2ram_ps_gpio)
		apple_s2ram_ps_gpio_on();
	if (!apple_s2ram_pins_ok || !apple_s2ram_pins_on()) {
		pr_err("apple_s2ram: the AP's pins not put back (%s): the ANS may not start\n",
		       apple_s2ram_pins_ok ? "their domain is off" : "not read before the sleep");
		return;
	}
	writel(1, apple_s2ram_pins + APPLE_S2RAM_PINS_CTL);
	for (g = 0; g < APPLE_S2RAM_PINS_GROUPS; g++)
		for (w = 0; w < DIV_ROUND_UP(APPLE_S2RAM_PINS_N, 32); w++)
			writel(~0U, apple_s2ram_pins + APPLE_S2RAM_PINS_IRQ(g, w));
	for (pin = 0; pin < APPLE_S2RAM_PINS_N; pin++) {
		void __iomem *r = apple_s2ram_pins + 4 * pin;
		u32 was = apple_s2ram_pins_was[pin], now;

		if (apple_s2ram_pin_skipped(pin))
			continue;
		if (pin >= APPLE_S2RAM_PINS_PERST0 && pin <= APPLE_S2RAM_PINS_PERST1 &&
		    FIELD_GET(APPLE_S2RAM_PIN_MODE, was) == APPLE_S2RAM_PIN_MODE_OUT)
			was &= ~APPLE_S2RAM_PIN_DATA;
		now = readl(r);
		changed += now != was;
		writel(now, r);
		if (was & APPLE_S2RAM_PIN_LOCK)
			writel(was & ~APPLE_S2RAM_PIN_LOCK, r);
		writel(was, r);
	}
	pr_info("apple_s2ram: the AP's pins put back, %u of %u changed by the sleep\n", changed, APPLE_S2RAM_PINS_N);
}

/*
 * Build 97: the entry's last look, with interrupts off since the PM core's own and everything still up: from the
 * coprocessors' sleep on it cannot be given up. An event the SMC's mailbox holds is taken here (macsmc makes it a
 * pm_system_wakeup()), an alarm is left to its driver. Anything later stays pending in its block, and ends the sleep.
 */
static bool apple_s2ram_event_pending(void)
{
	void (*look)(void) = READ_ONCE(apple_s2ram_late_look);
	bool rang = false;

	apple_s2ram_wake_look(APPLE_S2RAM_AT_ENTER);
	if (look)
		look();
	/* the PM core's first: an alarm it has been told of is left as it is for its driver */
	if (!pm_wakeup_pending()) {
		rang = apple_s2ram_alarm_rang();
		if (!rang)
			return false;
	}
	pr_info("apple_s2ram: b97: no sleep, an event came during the entry: %s, the SMC's %#x\n",
		rang ? "the alarm" : "not the alarm", READ_ONCE(apple_s2ram_late_event));
	apple_s2ram_wake_print(APPLE_S2RAM_AT_ENTER, "pending then");
	return true;
}

static int apple_s2ram_enter(suspend_state_t state)
{
	unsigned int i;
	int ret;

	if (apple_s2ram_sample)
		return apple_s2ram_sample_run();
	if (!apple_s2ram_dry() && apple_s2ram_event_pending())
		return -EBUSY;

	apple_s2ram_socd_vals(0x182);
	apple_s2ram_late_ret = 1;
	apple_s2ram_late_info = 0;
	apple_s2ram_ps_save();
	apple_aic_s2r_save();
	kmsg_dump_rewind(&apple_s2ram_keep_iter);
	apple_s2ram_keep_iter.cur_seq = apple_s2ram_keep_iter.next_seq;
	apple_s2ram_cnt_was = read_sysreg(cntvct_el0);
	apple_s2ram_frq_was = read_sysreg(cntfrq_el0);
	ret = cpu_suspend(0, apple_s2ram_down);
	if (!ret) {
		u64 cnt = read_sysreg(cntvct_el0);

		apple_s2ram_slept = true;
		apple_s2ram_wake_cnt = cnt;
		pm_set_resume_via_firmware();
		apple_s2ram_sleeps++;
		WRITE_ONCE(apple_s2ram_pmp_gone, true);
		WRITE_ONCE(apple_s2ram_pcie_gone, true);
		apple_s2ram_wake_facts = BIT(7) | (cnt < apple_s2ram_cnt_was) |
					 (read_sysreg(cntfrq_el0) != apple_s2ram_frq_was) << 1;
		if (apple_s2ram_wdt && readl(apple_s2ram_wdt + APPLE_WDT_WD1_BITE_TIME) == 24000000U * 100)
			apple_s2ram_wake_facts |= BIT(2);
		apple_s2ram_stage_last = false;	/* build 85: or 0x31-0x33 below are not written, and the entry's stage stays */
		/*
		 * The last step left WD1 off: on again before anything that can hang. The deadline's word is 0 from here
		 * to the next boot: the SMC compares it with its own seconds, and CNTVCT, which it is made from, may have
		 * begun again in the sleep, so it would be long past. The last step may have left one (apple_s2ram_wdoff_s),
		 * which s2r-wake's m1n1 clears in its vector and the package's does not.
		 */
		if (!(apple_s2ram_dbg & 1))
			apple_s2ram_wdt_rearm();
		if (apple_s2ram_dl && !(apple_s2ram_dbg & 2))
			writel(0, apple_s2ram_dl);
		/*
		 * [tr] a real wake's own marks in the PMU's boot stage, which the next boot reads (b46 524288; no SPMI
		 * before the power words are back): 0x31 the power words back, 0x32 the pins, 0x33 the AIC, 0x34 the
		 * blocks the last step had lowered, 0x35 the clusters, 0x36 the memory cache; then macsmc-reboot's
		 * writer: 0x37 ->wake, the secondaries back, 0x38 ->finish, after its own 0x30 in the early resume
		 */
		apple_s2ram_ps_back();
		apple_s2ram_wake_look(APPLE_S2RAM_AT_WAKE);	/* before a mark's acks, or a driver, takes what is there */
		apple_s2ram_stage(0x31);
		apple_s2ram_pins_back();
		apple_s2ram_stage(0x32);
		pr_info("apple_s2ram: the AIC's state put back, %d IRQ words changed by the sleep\n",
			apple_aic_s2r_restore());
		apple_s2ram_stage(0x33);
		pr_info("apple_s2ram: [tr] CNTVCT %llu before the sleep, %llu after; facts %#x\n", apple_s2ram_cnt_was, cnt,
			apple_s2ram_wake_facts);
	}
	apple_s2ram_socd_mark(0x183, (u32)ret, apple_s2ram_wfis);

	if (apple_s2ram_apwd_set)
		pr_info("apple_s2ram: [tr] after the WFIs: the SMC's AP watchdog configuration %#x, the engines' word %#x, AON +0x44 %#x\n",
			readl(apple_s2ram_apwd), readl(apple_s2ram_apwd + APPLE_S2RAM_APWD_MSG),
			apple_s2ram_obsm[4] ? readl(apple_s2ram_obsm[4]) : ~0U);

	if (apple_s2ram_clk_set) {
		apple_s2ram_clk_restore();
		for (i = 0; i < ARRAY_SIZE(apple_s2ram_row10); i++)
			pr_info("apple_s2ram: row 10 %#x: %#010x, then %#010x\n", apple_s2ram_row10[i],
				apple_s2ram_row10_old[i], apple_s2ram_row10_seen[i]);
		for (i = 0; i < ARRAY_SIZE(apple_s2ram_row11); i++)
			pr_info("apple_s2ram: row 11 %#x: %#010x, then %#010x\n", apple_s2ram_row11[i],
				apple_s2ram_row11_old[i], apple_s2ram_row11_seen[i]);
	}
	if (apple_s2ram & S2RAM_GPU_STOP) {
		bool set = apple_s2ram_row7_set;

		if (set)
			apple_s2ram_row7_restore();
		pr_info("apple_s2ram: row 7 %s: mini +0x5D010 %#x, +0xC220 %#x, AFR %#x, then %#x, %#x, %#x\n",
			!READ_ONCE(apple_s2ram_gpu_off) ? "skipped (the GPU not stopped)" : set ? "ran" : "not needed",
			apple_s2ram_row7_seen[0], apple_s2ram_row7_seen[1], apple_s2ram_row7_seen[2],
			apple_s2ram_row7_seen[3], apple_s2ram_row7_seen[4], apple_s2ram_row7_seen[5]);
	}
	if ((apple_s2ram & S2RAM_PERF_ROWS) && apple_s2ram_mpmgr)
		pr_info("apple_s2ram: [tr] rows 5-6a: fabric %#x, DCS %#x; the waits read %#x %#x %#x %#x; now %#x, %#x\n",
			apple_s2ram_perf_was[0], apple_s2ram_perf_was[1], apple_s2ram_perf_seen[0],
			apple_s2ram_perf_seen[1], apple_s2ram_perf_seen[2], apple_s2ram_perf_seen[3],
			apple_s2ram_perf_now[0], apple_s2ram_perf_now[1]);
	if (apple_s2ram & S2RAM_SEP_DISABLE) {
		bool set = apple_s2ram_sep_set;

		if (set)
			apple_s2ram_sep_enable();
		pr_info("apple_s2ram: the SEP's PS %#010x, %s %#010x, cleared %#010x\n", apple_s2ram_sep_seen[0],
			set ? "DEV_DISABLE set" : "left (not off)", apple_s2ram_sep_seen[1], apple_s2ram_sep_seen[2]);
	}
	if (apple_s2ram_socdpe_set) {
		apple_s2ram_socdpe_quiesce(true);
		pr_info("apple_s2ram: the SoC estimator: %u of %u words had bit 0; put back\n", apple_s2ram_socdpe_on,
			(u32)(APPLE_S2RAM_SOCDPE_N * ARRAY_SIZE(apple_s2ram_socdpe_reg)));
	}
	if (apple_s2ram_psreq_set) {
		pr_info("apple_s2ram: the PMP's device requests %#llx, then %#llx (PMP-STATUS %#llx)%s\n",
			apple_s2ram_psreq[0], apple_s2ram_psreq[1], apple_s2ram_psreq[2],
			apple_s2ram_pmp_lost() ? "; not put back, the PMP's domain is off" : "; put back");
		if (!apple_s2ram_pmp_lost())
			apple_s2ram_psreq_sleep(true, false);
		else
			apple_s2ram_psreq_set = false;
	}
	if (!ret && apple_s2ram_pmp_powered && apple_s2ram_pmp_up >= APPLE_S2RAM_PMP_UP_RUN && apple_s2ram_mpmgr)
		apple_s2ram_perf_back();
	if (apple_s2ram_ka_set) {
		apple_s2ram_keepalive(true);
		pr_info("apple_s2ram: KeepAlive: %u of %u entries read not 0; put back\n", apple_s2ram_ka_nonzero,
			(u32)(APPLE_S2RAM_KA_N * ARRAY_SIZE(apple_s2ram_ka)));
	}
	if (apple_s2ram_b46 & S2RAM_B46_PMP_OFF)
		pr_info("apple_s2ram: the PMP's word %#010x, then %#010x; PMS_SRAM's %#010x, then %#010x (left off)%s\n",
			apple_s2ram_pmp_seen[0], apple_s2ram_pmp_seen[1], apple_s2ram_pmp_seen[2], apple_s2ram_pmp_seen[3],
			apple_s2ram_pmp_lowered ? ": the deadline stays armed, the Mac resets" : "");
	apple_s2ram_stage_last = false;
	apple_s2ram_spmi_unquiet(apple_s2ram_aurw_base[2]);
	apple_s2ram_alarm_back();
	apple_s2ram_mcasw_back();
	if (apple_s2ram_spmi_set) {
		writel(apple_s2ram_spmi_old, apple_s2ram_spmi + 0x40);
		apple_s2ram_spmi_set = false;
		pr_info("apple_s2ram: SPMI's notify enable %#x restored\n", apple_s2ram_spmi_old);
	}
	if (apple_s2ram & S2RAM_PMU_HALT)
		pr_info("apple_s2ram: [tr] PMU 0x2810 = 1, the reply %#x\n", apple_s2ram_pmu_ret);
	if (apple_s2ram_dvfs_set) {
		if (!apple_s2ram_pmp_lost())
			apple_s2ram_dvfs_nodemand(true);
		else
			apple_s2ram_dvfs_set = false;
		pr_info("apple_s2ram: b48: the DVFS slots were %#llx %#llx %#llx; %s\n", apple_s2ram_dvfs_old[0],
			apple_s2ram_dvfs_old[1], apple_s2ram_dvfs_old[2],
			apple_s2ram_pmp_lost() ? "not put back, the PMP's domain is off" : "put back");
	}
	if (apple_s2ram_mcc_ctr_set) {
		apple_s2ram_mcc_counters(true);
		pr_info("apple_s2ram: b48: the MCC's counters put back (%u words had bits on)\n",
			apple_s2ram_mcc_ctr_on);
	}
	if (apple_s2ram_late_ret != 1)
		pr_info("apple_s2ram: b48: the SMC told slpa and the AP asleep in the last step: %d\n",
			apple_s2ram_late_ret);
	if (apple_s2ram_lowered) {
		apple_s2ram_lower_restore();
		pr_info("apple_s2ram: b50: the clock-gated words %#x lowered (%u waits timed out), put back\n",
			apple_s2ram_lowered, apple_s2ram_lower_to);
		apple_s2ram_lowered = 0;
	}
	if ((apple_s2ram_pcie_seen[0] | apple_s2ram_pcie_seen[1]) >> 63)
		pr_info("apple_s2ram: b53: the PCIe ports went down (%#llx %#llx; the park %#llx %#llx): the deadline stays armed unless the PCIe driver brings them back\n",
			apple_s2ram_pcie_seen[0], apple_s2ram_pcie_seen[1], apple_s2ram_pcie_park_seen[0],
			apple_s2ram_pcie_park_seen[1]);
	if (!ret)
		apple_s2ram_stage(0x34);
	/*
	 * Build 92: the other cores' stop bits again, before E and P1 come on. #1038, #1039: a core came into m1n1 before
	 * its pulse, CPU1 by all signs, and died there: the start block may lose them in the sleep. Each core's is cleared
	 * just before its pulse (apple_cpu_revive()), as macOS does.
	 */
	if (!ret && apple_s2ram_slept) {
		apple_s2ram_cores_look("0x34");
		if ((apple_s2ram & S2RAM_SEC_PULSE) && apple_cpu_start) {
			u32 stop = 0, was;

			for_each_possible_cpu(i)
				if (i != smp_processor_id())
					stop |= BIT(apple_cpu_start_bit[i]);
			was = readl(apple_cpu_start);
			writel(stop, apple_cpu_start);
			pr_info("apple_s2ram: b92: the cores' stop bits %#x, set again: %#x, then %#x\n", was, stop,
				readl(apple_cpu_start));
		}
	}
	apple_s2ram_clusters_on();
	if (!ret && apple_s2ram_slept)
		apple_s2ram_cores_look("0x35");
	if (!ret)
		apple_s2ram_stage(0x35);
	if (!ret || apple_s2ram_clu_lost)
		apple_s2ram_tuning_back();
	/* the ACCs are the clusters': put back once they are on */
	if (apple_s2ram_acc_set || !ret || apple_s2ram_clu_lost) {
		apple_s2ram_quiesce_acc(true, 0xff);
		pr_info("apple_s2ram: b48: quiesceACC's accumulators and throttlers put back (E's %#llx)\n",
			apple_s2ram_acc_old[0][0]);
	}
	if (!apple_s2ram_slc_ret) {
		int on = apple_s2ram_slc_set(true, &apple_s2ram_slc_seen[1]);

		pr_info("apple_s2ram: the memory cache off (ways %#x), back on: %d (ways %#x)\n",
			apple_s2ram_slc_seen[0], on, apple_s2ram_slc_seen[1]);
	} else if (apple_s2ram_slc_ret < 0) {
		pr_info("apple_s2ram: the memory cache did not go off (ways %#x), on again (ways %#x)\n",
			apple_s2ram_slc_seen[0], apple_s2ram_slc_seen[1]);
	}
	if (apple_s2ram_err_set) {
		apple_s2ram_errs(true);
		pr_info("apple_s2ram: b93: the memory controllers' error enables: %u words, %u with some on, %u not cleared; %u put back\n",
			apple_s2ram_err_n, apple_s2ram_err_live, apple_s2ram_err_bad, apple_s2ram_err_back);
	}
	if (!ret)
		apple_s2ram_stage(0x36);
	if (!ret && apple_s2ram_slept)
		apple_s2ram_cores_look("0x36");
	if (apple_s2ram_wake_set) {
		apple_s2ram_wake_mask_set(false);
		pr_info("apple_s2ram: the wake mask restored (was %#x...), AIC masks %s\n",
			apple_s2ram_wake_saved[0], apple_s2ram_aic_set ? "restored" : "not readable, left");
	}
	if (!ret) {
		apple_s2ram_wake_print(APPLE_S2RAM_AT_WAKE, "woken by");
		/* [tr] what these name and "woken by" does too, after a short sleep: a pending line ends the sleep at once */
		apple_s2ram_wake_print(APPLE_S2RAM_AT_ENTER, "[tr] pending at ->enter");
		apple_s2ram_wake_print(APPLE_S2RAM_AT_COMMIT, "[tr] pending at the commit");
	}
	apple_s2ram_wake_stage(0x39);

	/*
	 * Through cpu_resume: the cores went through reset, every one but this. Not from the parked mask: its line was
	 * last written by cores whose clusters went off, and a core missing in it would get no pulse.
	 */
	if (!ret && (apple_s2ram & S2RAM_SEC_PULSE)) {
		cpumask_andnot(&apple_cpus_in_reset, cpu_possible_mask, cpumask_of(smp_processor_id()));
		i = cpumask_weight(&apple_cpus_in_reset);
		cpumask_and(&apple_cpus_parked, &apple_cpus_parked, &apple_cpus_in_reset);
		pr_info("apple_s2ram: %u cores in reset, %u of them lost from the parked mask\n", i,
			i - cpumask_weight(&apple_cpus_parked));
		cpumask_copy(&apple_cpus_parked, &apple_cpus_in_reset);
	} else if (apple_s2ram & S2RAM_SEC_PULSE) {
		/* build 79: and those of a cluster that was off while the boot core's WFIs returned */
		for_each_cpu(i, &apple_cpus_parked)
			if (apple_s2ram_clu_lost & BIT(MPIDR_AFFINITY_LEVEL(cpu_logical_map(i), 1)))
				cpumask_set_cpu(i, &apple_cpus_in_reset);
	}
	pr_info("apple_s2ram: %s (%d), flags %#x, %u WFIs returned, %u with the registers lost, %u of %u secondaries sent to sleep\n",
		ret ? "the boot CPU did not go through reset" : "back through the reset vector", ret,
		apple_s2ram, apple_s2ram_wfis, apple_s2ram_lost,
		cpumask_weight(&apple_cpus_late_deep), cpumask_weight(&apple_cpus_parked));
	apple_s2ram_looks_print();
	/* dbg 64 reports from them in ->wake; after a real sleep ->end prints them, its way back has no time for 100 lines */
	if (apple_s2ram_psok[1] && !(apple_s2ram_dbg & 64) && !apple_s2ram_slept)
		apple_s2ram_ps_print();
	if (apple_s2ram & S2RAM_DISP_OFF)
		pr_info("apple_s2ram: the display %s: FE %#x, CPU %#x, SYS %#x, DISP_INT %#x\n",
			READ_ONCE(apple_s2ram_disp_stopped) ? "down" : "left on (the DCP not stopped)",
			apple_s2ram_disp_seen[0], apple_s2ram_disp_seen[1], apple_s2ram_disp_seen[2],
			apple_s2ram_disp_seen[3]);
	WRITE_ONCE(apple_s2ram_late_go, false);
	apple_s2ram_wake_stage(0x3a);

	return ret;
}

/*
 * the deadline is never cleared: the PMP's domain or a PCIe port (b53) went down, or the SoC slept, and nothing
 * brings them back
 */
static bool apple_s2ram_way_kept(void)
{
	return apple_s2ram_slept || apple_s2ram_pmp_lowered || apple_s2ram_pcie_lost();
}

/*
 * The ways back stay armed through the devices' resume, to ->end: the SEP takes its DART back and runs the ROM's
 * resume there (flag 8192), after ->finish, and a wait that never ends there would otherwise hang the Mac.
 */
/*
 * [tr] build 93: apple_s2ram_end_s=SECONDS after a real sleep's ->end for userspace to write 0 here; else the Mac restarts,
 * and WD1 stays ours until then if its driver does not have it. A userspace or a disk that is dead would keep the Mac
 * up and out of reach, with a kernel that goes on feeding WD1. 0: no limit, WD1 back at ->end, as what ships will be.
 */
static unsigned int apple_s2ram_end_s = 150;

static void apple_s2ram_end_late(struct work_struct *work)
{
	pr_emerg("apple_s2ram: [tr] nobody wrote 0 to apple_s2ram_end_s: restarting\n");
	apple_s2ram_keep_late = 1;
	apple_s2ram_keep_log(false);
	emergency_restart();
}
static DECLARE_DELAYED_WORK(apple_s2ram_end_work, apple_s2ram_end_late);

static int apple_s2ram_end_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_uint(val, kp);

	if (ret || apple_s2ram_end_s)
		return ret;
	/* the last entry's wake: over; before ->end nothing is given back here */
	if (cancel_delayed_work_sync(&apple_s2ram_end_work)) {
		apple_s2ram_wdt_back();
		pr_info("apple_s2ram: [tr] userspace is back: WD1 is its driver's or off\n");
	}
	return 0;
}
static const struct kernel_param_ops apple_s2ram_end_ops = { .set = apple_s2ram_end_set, .get = param_get_uint };
__core_param_cb(apple_s2ram_end_s, &apple_s2ram_end_ops, &apple_s2ram_end_s, 0644);

/*
 * Build 95: a suspend while the last sleep's end still runs: userspace is back, so no restart, and WD1 is its driver's or
 * off again before ->prepare saves it; no more of the last wake's log goes to the PMU, where this entry's belongs.
 */
static void apple_s2ram_last_over(void)
{
	WRITE_ONCE(apple_s2ram_keep_late, 0);
	cancel_delayed_work_sync(&apple_s2ram_keep_work);
	if (cancel_delayed_work_sync(&apple_s2ram_end_work))
		apple_s2ram_wdt_back();
}

static void apple_s2ram_ways_off(void)
{
	if (!apple_s2ram_ways)
		return;
	if (apple_s2ram_dl && !(apple_s2ram_dbg & 2) && !apple_s2ram_way_kept())
		writel(0, apple_s2ram_dl);
	if (apple_s2ram_slept && apple_s2ram_end_s) {
		if (apple_s2ram_wdt_held())
			apple_s2ram_wdt_rearm();
		schedule_delayed_work(&apple_s2ram_end_work, apple_s2ram_end_s * HZ);
	} else {
		apple_s2ram_wdt_back();
	}
	pr_info("apple_s2ram: WD1 is %s after the resume\n",
		!apple_s2ram_wdt_held() ? "its driver's or off" : "ours, until apple_s2ram_end_s is 0");
	apple_s2ram_ways = false;
}

static void apple_s2ram_finish(void)
{
	apple_s2ram_socd_vals(0x184);
	/* a full count of each for the devices' resume: the last step may have left the deadline apple_s2ram_wdoff_s out
	 * (or cleared) and WD1 off */
	if (apple_s2ram_ways) {
		if (!(apple_s2ram_dbg & 1))
			apple_s2ram_wdt_rearm();
		if (!(apple_s2ram_dbg & 2) && !apple_s2ram_slept)	/* ->enter */
			apple_s2ram_deadline_arm();
	}
	if (apple_s2ram_slept)
		apple_s2ram_mark(0x38);
	pr_info("apple_s2ram: finished (dbg %#x)\n", apple_s2ram_dbg);
}

static void apple_s2ram_end(void)
{
	apple_s2ram_eobs_remove();
	WRITE_ONCE(apple_s2ram_ps_hold, false);
	apple_s2ram_socd_vals(0x185);
	apple_s2ram_ways_off();
	/* [tr] every device resumed: 0x7f, not the kernel's 0x30 (macsmc-reboot's at probe), so a reset after the resume
	 * tells itself apart from one before any mark */
	apple_s2ram_mark(0x7f);
	if (apple_s2ram_polls)
		cpu_idle_poll_ctrl(false);
	apple_s2ram_polls = false;
	if (apple_s2ram_slept && apple_s2ram_psok[1])
		apple_s2ram_ps_print();
	if (apple_s2ram_entering && !apple_s2ram_slept)
		pr_info("apple_s2ram: b96: no real sleep: the drivers resumed without a power loss\n");
	if (apple_s2ram_slept) {
		apple_s2ram_ckg_look(true);
		apple_s2ram_ckg_put(apple_s2ram_ckg_back);
	}
	/* disableWatchdog's order: the deadline, then the configuration (->finish is skipped when a suspend fails) */
	if (apple_s2ram_apwd_set) {
		u32 v = readl(apple_s2ram_apwd);

		if (apple_s2ram_dl && !(apple_s2ram_dbg & 2) && !apple_s2ram_way_kept())
			writel(0, apple_s2ram_dl);
		writel((v & ~0xffU) | (apple_s2ram_apwd_was & 0xff), apple_s2ram_apwd);
		apple_s2ram_apwd_set = false;
		pr_info("apple_s2ram: [tr] the SMC's AP watchdog configuration %#x -> %#x back, the engines' word %#x\n",
			v, readl(apple_s2ram_apwd), readl(apple_s2ram_apwd + APPLE_S2RAM_APWD_MSG));
	}
	if (apple_s2ram_slept && apple_s2ram_keep) {
		apple_s2ram_keep_late = 240;
		schedule_delayed_work(&apple_s2ram_keep_work, HZ / 2);
	}
	apple_s2ram_entering = false;
}

/*
 * [tr] dbg 64: an awake rung whose resume dies before its log is kept (the S2R timer written with the boot core
 * awake: a reset in the SEP DART's resume, builds 26-28) reports one byte through the PMU's boot stage, which the next
 * boot reads as its boot error stage: ->wake (interrupts on, before the devices' resume) writes it and parks until
 * WD1. dbg bits 15:12 choose it, from the WFI's snapshot (b) and the one after the WFIs (c):
 *  0 PS words whose controls changed (bits 7:4, at most 15) and that went off with them unchanged (bits 3:0)
 *  1, 2 the SEP's PS after, bits 7:0 and 31:24     3, 4 the master mini's +0x400c and +0x4008 after, bits 31:24
 *  5 the AON step marker 0x2a02d0120 after          6, 7 the first PS word that went off: its index, bits 7:0, 15:8
 *  8 the named words that changed (at most 255)     9 the first of them: its index
 * Use with dbg 8 (no other marks).
 */
static int apple_s2ram_named(const char *n)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ps); i++)
		if (!strcmp(apple_s2ram_ps[i].n, n))
			return i;
	return -1;
}

static u32 apple_s2ram_at(const char *n, int w)
{
	int k = apple_s2ram_named(n);

	return k < 0 ? 0 : apple_s2ram_psv[w][k];
}

static u32 apple_s2ram_after(const char *n)
{
	return apple_s2ram_at(n, 2);
}

/* a counter's entries from prepare to after, at most 3 */
static u32 apple_s2ram_entries(const char *n)
{
	return min(apple_s2ram_at(n, 2) - apple_s2ram_at(n, 0), 3U);
}

/*
 * 10: where the entry programs stopped: the AON step marker (bits 4:0), the master mini's +0x4004 at 0x101 (between
 *     programs, bit 5), the AON engine's +0x114 at 0x101 (bit 6), +0x4008's acknowledge, bit 24 (bit 7)
 * 11: the waits: PMGR +0x1a024 bit 0 (bit 0), the memory controller's answer 0x2_2010_0024 bit 0 (bit 1), AON
 *     +0x44 bit 2 (bit 2), +0x4008's request, bit 31 (bit 3), AON +0x0 bit 0 (bit 4), +0x400c bit 31 (bit 5),
 *     AON +0x118 bit 0 (bit 6), the marker past 0x1f (bit 7)
 * 12: the sequencer's counters (PMCNT_E=1): DEEP_WAIT's and SLP_S2R's and SLP_DDR's entries from prepare to after
 *     (bits 1:0, 3:2, 5:4, at most 3), DEEP_WAIT's and SLP_S2R's time moving during the WFIs (bits 6, 7)
 * 13: SYS_SLP_S2R's, SYS_SLP_DDR's and AWAKE's entries (bits 1:0, 3:2, 5:4), DEEP_WAIT's and SLP_S2R's entries
 *     since the counters were enabled, non-zero (bits 6, 7)
 */
static u8 apple_s2ram_packed(int which)
{
	u32 m = apple_s2ram_after("AON_2d120");

	if (which == 2)
		return apple_s2ram_entries("DEEPW_N") | apple_s2ram_entries("SLPS2R_N") << 2 |
		       apple_s2ram_entries("SLPDDR_N") << 4 |
		       (apple_s2ram_at("DEEPW_T", 2) != apple_s2ram_at("DEEPW_T", 1)) << 6 |
		       (apple_s2ram_at("SLPS2R_T", 2) != apple_s2ram_at("SLPS2R_T", 1)) << 7;
	if (which == 3)
		return apple_s2ram_entries("SYSS2R_N") | apple_s2ram_entries("SYSDDR_N") << 2 |
		       apple_s2ram_entries("AWAKE_N") << 4 | (apple_s2ram_after("DEEPW_N") > 0) << 6 |
		       (apple_s2ram_after("SLPS2R_N") > 0) << 7;
	if (!which)
		return (m & 0x1f) | (apple_s2ram_after("MM_4004") == 0x101) << 5 |
		       (apple_s2ram_after("AON_2d114") == 0x101) << 6 | !!(apple_s2ram_after("MM_4008") & BIT(24)) << 7;
	return (apple_s2ram_after("PMGR_1a024") & 1) | (apple_s2ram_after("MCC_100024") & 1) << 1 |
	       !!(apple_s2ram_after("AON_2d044") & BIT(2)) << 2 | !!(apple_s2ram_after("MM_4008") & BIT(31)) << 3 |
	       (apple_s2ram_after("AON_2d000") & 1) << 4 | !!(apple_s2ram_after("MM_400c") & BIT(31)) << 5 |
	       (apple_s2ram_after("AON_2d118") & 1) << 6 | (m > 0x1f) << 7;
}

static void apple_s2ram_report(void)
{
	void (*fn)(u8 stage) = READ_ONCE(apple_s2ram_mark_fn);
	unsigned int sel = (apple_s2ram_dbg >> 12) & 0xf, i, ctl = 0, off = 0, named = 0;
	int first = -1, firstn = -1, k;
	u8 v = 0xff;

	if (!fn || !apple_s2ram_psok[2])
		return;
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_psall); i++) {
		u32 b = apple_s2ram_psallv[1][i], c = apple_s2ram_psallv[2][i];

		if ((b ^ c) & APPLE_S2RAM_PS_CTL)
			ctl++;
		else if ((b & 0xf0) && !(c & 0xf0))
			off++;
		if ((b & 0xf0) && !(c & 0xf0) && first < 0)
			first = i;
	}
	for (i = 0; i < ARRAY_SIZE(apple_s2ram_ps); i++) {
		if (apple_s2ram_ps[i].when && !(apple_s2ram_ps[i].when & BIT(2)))
			continue;
		if (apple_s2ram_psv[1][i] != apple_s2ram_psv[2][i]) {
			named++;
			if (firstn < 0)
				firstn = i;
		}
	}
	switch (sel) {
	case 0: v = min(ctl, 15U) << 4 | min(off, 15U); break;
	case 1: k = apple_s2ram_named("SEP"); v = k < 0 ? 0xff : apple_s2ram_psv[2][k]; break;
	case 2: k = apple_s2ram_named("SEP"); v = k < 0 ? 0xff : apple_s2ram_psv[2][k] >> 24; break;
	case 3: k = apple_s2ram_named("MM_400c"); v = k < 0 ? 0xff : apple_s2ram_psv[2][k] >> 24; break;
	case 4: k = apple_s2ram_named("MM_4008"); v = k < 0 ? 0xff : apple_s2ram_psv[2][k] >> 24; break;
	case 5: k = apple_s2ram_named("AON_2d120"); v = k < 0 ? 0xff : apple_s2ram_psv[2][k]; break;
	case 6: v = first < 0 ? 0xff : first & 0xff; break;
	case 7: v = first < 0 ? 0xff : first >> 8; break;
	case 8: v = min(named, 255U); break;
	case 9: v = firstn < 0 ? 0xff : firstn; break;
	case 10: v = apple_s2ram_packed(0); break;
	case 11: v = apple_s2ram_packed(1); break;
	case 12: v = apple_s2ram_packed(2); break;
	case 13: v = apple_s2ram_packed(3); break;
	}
	pr_info("apple_s2ram: [tr] report %u: %#x; parked until WD1\n", sel, v);
	fn(v);
	for (;;)
		msleep(1000);
}

static void apple_s2ram_wake_cb(void)
{
	if (apple_s2ram_dbg & 64)
		apple_s2ram_report();
	if (apple_s2ram_slept)
		apple_s2ram_mark(0x37);
}

static const struct platform_suspend_ops apple_s2ram_ops = {
	.valid = apple_s2ram_valid,
	.begin = apple_s2ram_begin,
	.prepare = apple_s2ram_prepare,
	.enter = apple_s2ram_enter,
	.wake = apple_s2ram_wake_cb,
	.finish = apple_s2ram_finish,
	.end = apple_s2ram_end,
};

/*
 * [tr] The live ADT (m1n1's phram region "adt", as iBoot left it): a root node's property. A node is u32 nprops, u32
 * nchildren, its properties (name[32], u32 length with bit 31 a flag, the value padded to 4), then its children.
 */
static size_t __init apple_adt_left(const u8 *p, const u8 *end)
{
	return p && p < end ? end - p : 0;
}

/* Past a node's n properties; the value of the one named key, if asked */
static const u8 *__init apple_adt_props(const u8 *p, const u8 *end, u32 n, const char *key,
					const u8 **val, u32 *len)
{
	while (n--) {
		u32 l;

		if (apple_adt_left(p, end) < 36)
			return NULL;
		l = get_unaligned_le32(p + 32) & 0x7fffffff;
		if (apple_adt_left(p + 36, end) < l)
			return NULL;
		if (key && !strncmp((const char *)p, key, 32)) {
			*val = p + 36;
			*len = l;
		}
		p += 36 + ALIGN(l, 4);
	}
	return p;
}

static const u8 *__init apple_adt_skip(const u8 *p, const u8 *end, unsigned int depth)
{
	u32 np, nc;

	if (depth > 32 || apple_adt_left(p, end) < 8)
		return NULL;
	np = get_unaligned_le32(p);
	nc = get_unaligned_le32(p + 4);
	p = apple_adt_props(p + 8, end, np, NULL, NULL, NULL);
	while (p && nc--)
		p = apple_adt_skip(p, end, depth + 1);
	return p;
}

static int __init apple_adt_root_prop(const char *node, const char *key, const u8 **val, u32 *len)
{
	struct device_node *np;
	struct resource r;
	const char *label;
	const u8 *adt = NULL, *p, *end;
	u32 nc, n;
	size_t sz = 0;
	int ret = -ENOENT;

	for_each_compatible_node(np, NULL, "phram") {
		if (of_property_read_string(np, "label", &label) || strcmp(label, "adt") ||
		    of_address_to_resource(np, 0, &r))
			continue;
		sz = resource_size(&r);
		adt = memremap(r.start, sz, MEMREMAP_WB);
		of_node_put(np);
		break;
	}
	if (!adt)
		return -ENODEV;
	end = adt + sz;
	if (apple_adt_left(adt, end) < 8)
		goto out;
	nc = get_unaligned_le32(adt + 4);
	p = apple_adt_props(adt + 8, end, get_unaligned_le32(adt), NULL, NULL, NULL);
	while (p && nc--) {
		const u8 *name = NULL, *v = NULL;
		u32 nl = 0, vl = 0;

		if (apple_adt_left(p, end) < 8)
			break;
		n = get_unaligned_le32(p);
		if (!apple_adt_props(p + 8, end, n, "name", &name, &nl))
			break;
		if (name && nl == strlen(node) + 1 && !memcmp(name, node, nl)) {
			apple_adt_props(p + 8, end, n, key, &v, &vl);
			if (v) {
				/* the caller's copy: the mapping goes */
				u8 *c = kmemdup(v, vl, GFP_KERNEL);

				ret = c ? 0 : -ENOMEM;
				*val = c;
				*len = vl;
			}
			break;
		}
		p = apple_adt_skip(p, end, 1);
	}
out:
	memunmap((void *)adt);
	return ret;
}

/* [tr] the kernel's section of the SMC's push buffer, from the ADT's /socd-trace-ram as XNU takes it */
static void __init apple_s2ram_socd_init(void)
{
	const u8 *reg = NULL;
	u32 len = 0;
	u64 pa, size, ns;
	int ret = apple_adt_root_prop("socd-trace-ram", "reg", &reg, &len);

	if (ret || len < 16) {
		pr_info("apple_s2ram: [tr] SOCD: no /socd-trace-ram reg in the ADT (%d, %u bytes): no marks there\n",
			ret, len);
		kfree(reg);
		return;
	}
	pa = get_unaligned_le64(reg);
	size = get_unaligned_le64(reg + 8);
	kfree(reg);
	/* iBoot's check (rda iBoot_272 sub_10071BE57C8): inside the SMC's region; room for the header and 2 entries */
	if ((pa | size) & 3 || size < 3 * APPLE_S2RAM_SOCD_SZ || pa < 0x2a5e00000ULL ||
	    pa + size > 0x2a5e00000ULL + 0x100000) {
		pr_info("apple_s2ram: [tr] SOCD: /socd-trace-ram %#llx, %#llx bytes: not the SMC's, no marks\n",
			pa, size);
		return;
	}
	apple_s2ram_socd_base = ioremap_np(pa, size);
	if (!apple_s2ram_socd_base)
		return;
	apple_s2ram_socd_n = (size - APPLE_S2RAM_SOCD_SZ) / APPLE_S2RAM_SOCD_SZ;
	ns = mul_u64_u32_div(read_sysreg(cntvct_el0), NSEC_PER_SEC, (u32)read_sysreg(cntfrq_el0));
	apple_s2ram_socd_hdr[0] = 2;
	apple_s2ram_socd_hdr[1] = lower_32_bits(ns);
	apple_s2ram_socd_hdr[2] = upper_32_bits(ns);
	memcpy(&apple_s2ram_socd_hdr[3], "Linux apple_s2ra", 16);
	pr_info("apple_s2ram: [tr] SOCD: the kernel's push section %#llx, %#llx bytes, %u entries (the ADT's /socd-trace-ram)\n",
		pa, size, apple_s2ram_socd_n);
}

/*
 * The cores' start block (PMGR + 0x88000) and each cluster's first bit in its mask, the ADT's clusters. A write to
 * +0x0 sets a core's bit (stopped), as ApplePMGR::configMiscCores() does for each secondary before its last WFI
 * (PMGR_272 0xfffffe0009bbf020, from PE_cpu_machine_quiesce 0xfffffe000c610a40 through disableCPUCore).
 */
#define APPLE_S2RAM_START_PA	0x292888000ULL
static const u8 apple_s2ram_start_bit[] __initconst = { 0, 4, 10 };

static int __init apple_s2ram_init(void)
{
	struct device_node *dn;
	unsigned int cpu;
	u64 addr = 0;

	/* a boot of one CPU sets up no other, whose init is where this is learnt (smp_init_cpus()) */
	apple_cpu_init();
	if (!apple_parks || !(apple_s2ram & S2RAM_ENTER))
		return 0;

	dn = of_get_cpu_node(0, NULL);
	if (dn)
		of_property_read_u64(dn, "cpu-release-addr", &addr);
	of_node_put(dn);
	/* The package's m1n1 gives the boot CPU none: deep is still offered, and a wake is a cold boot */
	if (addr) {
		apple_boot_release = memremap(addr, sizeof(u64), MEMREMAP_WB);
		if (!apple_boot_release)
			return -ENOMEM;
	}

	for_each_possible_cpu(cpu) {
		u64 start = 0;

		dn = of_get_cpu_node(cpu, NULL);
		if (!dn)
			continue;
		if (!of_property_read_u64(dn, "apple,cpu-start", &start) &&
		    !of_property_read_u32(dn, "apple,cpu-start-bit", &apple_cpu_start_bit[cpu]) &&
		    !apple_cpu_start)
			apple_cpu_start = ioremap_np(start, 0x40);
		of_node_put(dn);
	}

	if (!apple_cpu_start) {
		/* the package's m1n1 gives none (S2RAM.md, the start block) */
		apple_cpu_start = ioremap_np(APPLE_S2RAM_START_PA, 0x40);
		for_each_possible_cpu(cpu) {
			u64 mpidr = cpu_logical_map(cpu);
			unsigned int clu = MPIDR_AFFINITY_LEVEL(mpidr, 1);

			if (clu < ARRAY_SIZE(apple_s2ram_start_bit))
				apple_cpu_start_bit[cpu] = apple_s2ram_start_bit[clu] + MPIDR_AFFINITY_LEVEL(mpidr, 0);
		}
	}

	dn = of_find_compatible_node(NULL, NULL, "apple,t8103-wdt");
	if (dn) {
		struct clk *clk = of_clk_get(dn, 0);

		apple_s2ram_wdt_rate = IS_ERR(clk) ? 0 : clk_get_rate(clk);
		if (!IS_ERR(clk))
			clk_put(clk);
		if (apple_s2ram_wdt_rate)
			apple_s2ram_wdt = of_iomap(dn, 0);
		of_node_put(dn);
	}
	if (!apple_s2ram_wdt) {
		pr_info("apple_s2ram: no watchdog for the way back; deep not offered\n");
		return 0;
	}
	apple_s2ram_dl = ioremap_np(APPLE_S2RAM_DEADLINE_PA, 4);
	apple_s2ram_apwd = ioremap_np(APPLE_S2RAM_APWD_PA, APPLE_S2RAM_APWD_MSG + 4);
	if (apple_s2ram_apwd)
		pr_info("apple_s2ram: [tr] the SMC's AP watchdog configuration at boot %#x, the engines' word %#x\n",
			readl(apple_s2ram_apwd), readl(apple_s2ram_apwd + APPLE_S2RAM_APWD_MSG));
	apple_s2ram_s2rt = ioremap_np(APPLE_S2RAM_S2RT_PA, 4);
	apple_s2ram_pmpps = ioremap_np(APPLE_S2RAM_PMPPS_PA, APPLE_S2RAM_PMS_OFF + 4);
	for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_ka_pa); cpu++)
		apple_s2ram_ka[cpu] = ioremap_np(apple_s2ram_ka_pa[cpu], APPLE_S2RAM_KA_N * APPLE_S2RAM_KA_STRIDE);
	apple_s2ram_usbaon = ioremap_np(APPLE_S2RAM_USBAON_PA, 0x1c);
	for (cpu = 0; cpu < APPLE_S2RAM_LOWER_N; cpu++)
		apple_s2ram_lower[cpu] = ioremap_np(apple_s2ram_lower_pa[cpu], 4);
	apple_s2ram_fpwm0_ps = ioremap_np(APPLE_S2RAM_FPWM0_PS_PA, 4);
	for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_aurw_base); cpu++)
		apple_s2ram_aurw_base[cpu] = ioremap_np(apple_s2ram_aurw_base_pa[cpu], apple_s2ram_aurw_size[cpu]);
	apple_s2ram_gpclk = ioremap_np(APPLE_S2RAM_GPCLK_PA, APPLE_S2RAM_GPCLK_CFG_OFF + 4);
	apple_s2ram_volman = ioremap_np(APPLE_S2RAM_VOLMAN_PA, 8);
	for (cpu = 0; cpu < APPLE_S2RAM_SPMIQ_BUSES; cpu++)
		apple_s2ram_spmiq[cpu] = ioremap_np(0x200000000ULL + apple_s2ram_spmiq_bus[cpu].pa, 0x100);
	apple_s2ram_pwrgate = ioremap_np(APPLE_S2RAM_PWRGATE_PA, 0x44);
	if (apple_s2ram_pwrgate)
		pr_info("apple_s2ram: [tr] the power-gate words at boot %#010x %#010x\n",
			readl(apple_s2ram_pwrgate), readl(apple_s2ram_pwrgate + 0x40));
	apple_s2ram_fpwm0 = ioremap_np(APPLE_S2RAM_FPWM0_PA, APPLE_S2RAM_PWM_ON + 4);
	for (cpu = 0; cpu < APPLE_S2RAM_PCIE_PORTS; cpu++) {
		apple_s2ram_pcie_port[cpu] = ioremap_np(APPLE_S2RAM_PCIE_PORT_PA(cpu), S2RAM_PCIE_PERST + 4);
		apple_s2ram_pcie_phy[cpu] = ioremap_np(APPLE_S2RAM_PCIE_PHY_PA(cpu), 4);
		apple_s2ram_pcie_ltssm[cpu] = ioremap_np(APPLE_S2RAM_PCIE_LTSSM_PA(cpu), 4);
		apple_s2ram_pcie_pin[cpu] = ioremap_np(APPLE_S2RAM_PCIE_PIN_PA(cpu), 4);
	}
	if (apple_s2ram_pcie_port[0] && apple_s2ram_pcie_port[1] && apple_s2ram_pcie_phy[0] && apple_s2ram_pcie_phy[1] &&
	    apple_s2ram_pcie_ltssm[0] && apple_s2ram_pcie_ltssm[1] && apple_s2ram_pcie_pin[0] && apple_s2ram_pcie_pin[1])
		apple_s2ram_pcie_axi2af = ioremap_np(APPLE_S2RAM_PCIE_AXI2AF_PA, 4);
	apple_s2ram_pcie_aus4l = ioremap_np(APPLE_S2RAM_PCIE_AUS4L_PA, 0x80);
	apple_s2ram_ps_gpio = ioremap_np(APPLE_S2RAM_PS_GPIO_PA, 4);
	apple_s2ram_pins = ioremap_np(APPLE_S2RAM_PINS_PA, 0x4000);
	if (apple_s2ram_pcie_axi2af && apple_s2ram_pcie_aus4l)
		apple_s2ram_pcie_phyphy = ioremap_np(APPLE_S2RAM_PCIE_PHYPHY_PA, 8);
	apple_s2ram_ptd = ioremap_np(APPLE_S2RAM_PTD_PA, 0x1c000);	/* its registers, the interrupts at +0x18000 */
	apple_s2ram_left_init();
	apple_s2ram_pmp_asc = ioremap_np(APPLE_S2RAM_PMP_ASC_PA, 4);
	apple_s2ram_pmp_stat = ioremap_np(APPLE_S2RAM_PMP_STAT_PA, 4);
	apple_s2ram_pmp_sram = ioremap_np(APPLE_S2RAM_PMP_SRAM_PA, APPLE_S2RAM_PMP_TEXT_SZ + APPLE_S2RAM_PMP_DATA_SZ);
	for (cpu = 0; cpu < APPLE_S2RAM_ACCS; cpu++) {
		apple_s2ram_acc[cpu] = ioremap_np(APPLE_S2RAM_ACC_PA(cpu), 0x8410);
		apple_s2ram_cpm[cpu] = ioremap_np(APPLE_S2RAM_CPM_PA(cpu), APPLE_S2RAM_CPM_STATUS + 8);
		apple_s2ram_dvfm[cpu] = ioremap_np(APPLE_S2RAM_DVFM_PA(cpu), APPLE_S2RAM_DVFM_CTL + 8);
	}
	apple_s2ram_sps = ioremap_np(APPLE_S2RAM_SPS_PA, 4 * APPLE_S2RAM_SPS_WORDS);
	apple_s2ram_aon = ioremap_np(APPLE_S2RAM_AON_PA, 0x504);
	apple_s2ram_halt = ioremap_np(APPLE_S2RAM_HALT_PA, APPLE_S2RAM_HALT_SZ);
	apple_s2ram_psw_init();
	apple_s2ram_socdpe = ioremap_np(APPLE_S2RAM_SOCDPE_PA, APPLE_S2RAM_SOCDPE_OFF(APPLE_S2RAM_SOCDPE_N - 1) + 0x304);
	apple_s2ram_mpmgr = ioremap_np(APPLE_S2RAM_MPMGR_PA, 0x404);
	/* [tr] the observer's reads and the SPMI controller (the flags are set per entry, so always) */
	for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_obs_pa); cpu++)
		apple_s2ram_obsm[cpu] = ioremap_np(apple_s2ram_obs_pa[cpu], 4);
	apple_s2ram_cpups = ioremap_np(APPLE_S2RAM_CPUPS_PA, APPLE_S2RAM_CPUPS_SZ);
	for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_tvm); cpu++)
		apple_s2ram_tvm[cpu] = ioremap_np(apple_s2ram_tvm_pa[cpu], 0x254);
	apple_s2ram_sio_ps = ioremap_np(APPLE_S2RAM_SIO_CPU_PS, 4);
	apple_s2ram_sio_ctl = ioremap_np(APPLE_S2RAM_SIO_CTL_PA, 4);
	apple_s2ram_sio_outbox = ioremap_np(APPLE_S2RAM_SIO_OUTBOX_PA, 4);
	apple_s2ram_spmi = ioremap_np(APPLE_S2RAM_SPMI_PA, 0x100);
	apple_s2ram_spmi_bus[0] = apple_s2ram_spmi;
	for (cpu = 1; cpu < APPLE_S2RAM_SPMI_BUSES; cpu++)
		apple_s2ram_spmi_bus[cpu] = ioremap_np(apple_s2ram_spmi_bus_pa[cpu], 0x100);
	if (apple_s2ram_obs < nr_cpu_ids)
		pr_info("apple_s2ram: [tr] the observer CPU %u: MPIDR %#llx\n", apple_s2ram_obs,
			cpu_logical_map(apple_s2ram_obs));
	apple_s2ram_clu = ioremap_np(APPLE_S2RAM_CLU_PA, APPLE_S2RAM_CLU_ENG + 0x40);
	apple_s2ram_ce_ram = ioremap_np(APPLE_S2RAM_CE_RAM_PA, APPLE_S2RAM_CE_RAM_SZ);
	apple_s2ram_ce_ps = ioremap_np(APPLE_S2RAM_CE_PS_PA, 4);
	apple_s2ram_disp_ret = ioremap_np(APPLE_S2RAM_DISP_RET_PA, 0x28);
	apple_s2ram_wake = ioremap_np(APPLE_S2RAM_WAKE_PA, 0x54);
	apple_s2ram_soce = ioremap_np(APPLE_S2RAM_SOCE_PA, APPLE_S2RAM_SEP_PS + 4);
	apple_s2ram_ckg = ioremap_np(APPLE_S2RAM_CKG_PA, 0x29c);
	apple_s2ram_nco = ioremap_np(APPLE_S2RAM_NCO_PA, 0x10000);
	apple_s2ram_mini5d = ioremap_np(APPLE_S2RAM_MINI_5D010_PA, 4);
	apple_s2ram_gpupm = ioremap_np(APPLE_S2RAM_GPU_PM_PA, APPLE_S2RAM_GPU_C220 + 4);
	for (cpu = 0; cpu < APPLE_S2RAM_AMCCS; cpu++)
		apple_s2ram_amcc[cpu] = ioremap_np(APPLE_S2RAM_AMCC_PA + cpu * 0x2000000ULL, AMCC_CACHE_MODE + 4);
	for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_disp_ps); cpu++)
		apple_s2ram_disp_psm[cpu] = ioremap_np(apple_s2ram_disp_ps[cpu], 4);
	for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_ps); cpu++)
		apple_s2ram_psm[cpu] = ioremap_np(apple_s2ram_ps[cpu].pa, 4);
	/* [tr] the AON engine's step marker after a reset: did a sequence run (s2r-trigger.md, inferred to survive) */
	for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_ps); cpu++)
		if (apple_s2ram_psm[cpu] && apple_s2ram_ps[cpu].pa >= 0x2a02d0114 && apple_s2ram_ps[cpu].pa <= 0x2a02d0120)
			pr_info("apple_s2ram: [tr] %s at boot %#010x\n", apple_s2ram_ps[cpu].n,
				readl(apple_s2ram_psm[cpu]));
	{
		void __iomem *m = NULL;
		u64 pg = 0;

		for (cpu = 0; cpu < ARRAY_SIZE(apple_s2ram_psall); cpu++) {
			u64 a = apple_s2ram_psall[cpu] & ~0x3fffULL;

			if (a != pg) {
				m = ioremap_np(a, 0x4000);
				pg = a;
			}
			apple_s2ram_psallm[cpu] = m ? m + (apple_s2ram_psall[cpu] - a) : NULL;
		}
	}

	apple_s2ram_socd_init();

	kmsg_dump_register(&apple_s2ram_keep_dumper);
	suspend_set_ops(&apple_s2ram_ops);
	pr_info("apple_s2ram: deep offered, flags %#x, the boot CPU's release address %#llx%s, start block %s, watchdog %u s, deadline %u s%s\n",
		apple_s2ram, addr, addr ? "" : " (none: a wake is a cold boot)",
		apple_cpu_start ? "mapped" : "absent", apple_s2ram_wdt_s,
		apple_s2ram_deadline, apple_s2ram_dl ? "" : " (unmapped)");

	return 0;
}
late_initcall(apple_s2ram_init);
#else
static int apple_s2ram_core_begin(unsigned int cpu) { return 0; }
static int apple_s2ram_core_watch(unsigned int cpu) { return 0; }
static void apple_s2ram_core_here(void) { }
#endif

/* A parked core stays in this kernel's text: no kexec leaves it behind */
bool smp_spin_table_parks_cpus(void)
{
	return apple_parks;
}

#else
static void apple_cpu_init(void) { }
static void apple_cpu_revive(unsigned int cpu) { }
static int apple_s2ram_core_begin(unsigned int cpu) { return 0; }
static int apple_s2ram_core_watch(unsigned int cpu) { return 0; }
static void apple_s2ram_core_here(void) { }
bool smp_spin_table_parks_cpus(void) { return false; }
#endif

static int smp_spin_table_cpu_init(unsigned int cpu)
{
	struct device_node *dn;
	int ret;

	dn = of_get_cpu_node(cpu, NULL);
	if (!dn)
		return -ENODEV;

	apple_cpu_init();

	/*
	 * Determine the address from which the CPU is polling.
	 */
	ret = of_property_read_u64(dn, "cpu-release-addr",
				   &cpu_release_addr[cpu]);
	if (ret)
		pr_err("CPU %d: missing or invalid cpu-release-addr property\n",
		       cpu);

	of_node_put(dn);

	return ret;
}

static int smp_spin_table_cpu_prepare(unsigned int cpu)
{
	__le64 __iomem *release_addr;
	phys_addr_t pa_holding_pen = __pa_symbol(secondary_holding_pen);

	if (!cpu_release_addr[cpu])
		return -ENODEV;

	/*
	 * The cpu-release-addr may or may not be inside the linear mapping.
	 * As ioremap_cache will either give us a new mapping or reuse the
	 * existing linear mapping, we can use it to cover both cases. In
	 * either case the memory will be MT_NORMAL.
	 */
	release_addr = ioremap_cache(cpu_release_addr[cpu],
				     sizeof(*release_addr));
	if (!release_addr)
		return -ENOMEM;

	/*
	 * We write the release address as LE regardless of the native
	 * endianness of the kernel. Therefore, any boot-loaders that
	 * read this address need to convert this address to the
	 * boot-loader's endianness before jumping. This is mandated by
	 * the boot protocol.
	 */
	writeq_relaxed(pa_holding_pen, release_addr);
	dcache_clean_inval_poc((__force unsigned long)release_addr,
			    (__force unsigned long)release_addr +
				    sizeof(*release_addr));

	/*
	 * Send an event to wake up the secondary CPU.
	 */
	sev();

	iounmap(release_addr);

	return 0;
}

static int smp_spin_table_cpu_boot(unsigned int cpu)
{
	int ret = apple_s2ram_core_begin(cpu);

	if (ret)
		return ret;
	apple_cpu_revive(cpu);

	/*
	 * Update the pen release flag.
	 */
	write_pen_release(cpu_logical_map(cpu));

	/*
	 * Send an event, causing the secondaries to read pen_release.
	 */
	sev();

	return apple_s2ram_core_watch(cpu);
}

static void smp_spin_table_cpu_postboot(void)
{
	apple_s2ram_core_here();
}

const struct cpu_operations smp_spin_table_ops = {
	.name		= "spin-table",
	.cpu_init	= smp_spin_table_cpu_init,
	.cpu_prepare	= smp_spin_table_cpu_prepare,
	.cpu_boot	= smp_spin_table_cpu_boot,
	.cpu_postboot	= smp_spin_table_cpu_postboot,
#if defined(CONFIG_HOTPLUG_CPU) && defined(CONFIG_KEXEC_CORE)
	.cpu_can_disable = smp_spin_table_cpu_can_disable,
	.cpu_disable	= smp_spin_table_cpu_disable,
	.cpu_die	= smp_spin_table_cpu_die,
	.cpu_kill	= smp_spin_table_cpu_kill,
#endif
};
