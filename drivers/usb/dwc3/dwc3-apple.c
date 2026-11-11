// SPDX-License-Identifier: GPL-2.0
/*
 * Apple Silicon DWC3 Glue driver
 * Copyright (C) The Asahi Linux Contributors
 *
 * Based on:
 *  - dwc3-qcom.c Copyright (c) 2018, The Linux Foundation. All rights reserved.
 *  - dwc3-of-simple.c Copyright (c) 2015 Texas Instruments Incorporated - https://www.ti.com
 */

#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/of.h>
#include <linux/workqueue.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#include "glue.h"

/*
 * This platform requires a very specific sequence of operations to bring up dwc3 and its USB3 PHY:
 *
 * 1) The PHY itself has to be brought up; for this we need to know the mode (USB3,
 *    USB3+DisplayPort, USB4, etc) and the lane orientation. This happens through typec_mux_set.
 * 2) DWC3 has to be brought up but we must not touch the gadget area or start xhci yet.
 * 3) The PHY bring-up has to be finalized and dwc3's PIPE interface has to be switched to the
 *    USB3 PHY, this is done inside phy_set_mode.
 * 4) We can now initialize xhci or gadget mode.
 *
 * We can switch 1 and 2 but 3 has to happen after (1 and 2) and 4 has to happen after 3.
 *
 * And then to bring this all down again:
 *
 * 1) DWC3 has to exit host or gadget mode and must no longer touch those registers
 * 2) The PHY has to switch dwc3's PIPE interface back to the dummy backend
 * 3) The PHY itself can be shut down, this happens from typec_mux_set
 *
 * We also can't transition the PHY from one mode to another while dwc3 is up and running (this is
 * slightly wrong, some transitions are possible, others aren't but because we have no documentation
 * for this I'd rather play it safe).
 *
 * After both the PHY and dwc3 are initialized we will only ever see a single "new device connected"
 * event. If we just keep them running only the first device plugged in will ever work. XHCI's port
 * status register actually does show the correct state but no interrupt ever comes in. In gadget
 * mode we don't even get a USBDisconnected event and everything looks like there's still something
 * connected on the other end.
 * This can be partially explained because the USB2 D+/D- lines are connected through a stateful
 * eUSB2 repeater which in turn is controlled by a variant of the TI TPS6598x USB PD chip which
 * resets the repeater out-of-band everytime the CC lines are (dis)connected. This then requires a
 * PHY reset to make sure the PHY and the eUSB2 repeater state are synchronized again.
 *
 * And to make this all extra fun: If we get the order of some of this wrong either the port is just
 * broken until a phy+dwc3 reset, or it's broken until a full SoC reset (likely because we can't
 * reset some parts of the PHY), or some watchdog kicks in after a few seconds and forces a full SoC
 * reset (mostly seen this with USB4/Thunderbolt but there's clearly some watchdog that hates
 * invalid states).
 *
 * Hence there's really no good way to keep dwc3 fully up and running after we disconnect a cable
 * because then we can't shut down the PHY anymore. And if we kept the PHY running in whatever mode
 * it was until the next cable is connected we'd need to tear it all down and bring it back up again
 * anyway to detect and use the next device.
 *
 * Instead, we just shut down everything when a cable is disconnected and transition to
 * DWC3_APPLE_NO_CABLE.
 * During initial probe we don't have any information about the connected cable and can't bring up
 * the PHY properly and thus also can't fully bring up dwc3. Instead, we just keep everything off
 * and defer the first dwc3 probe until we get the first cable connected event. Until then we stay
 * in DWC3_APPLE_PROBE_PENDING.
 * Once a cable is connected we then keep track of the controller mode here by transitioning to
 * DWC3_APPLE_HOST or DWC3_APPLE_DEVICE.
 */
enum dwc3_apple_state {
	DWC3_APPLE_PROBE_PENDING, /* Before first cable connection, dwc3_core_probe not called */
	DWC3_APPLE_NO_CABLE, /* No cable connected, dwc3 suspended after dwc3_core_exit */
	DWC3_APPLE_HOST, /* Cable connected, dwc3 in host mode */
	DWC3_APPLE_DEVICE, /* Cable connected, dwc3 in device mode */
};

/**
 * struct dwc3_apple - Apple-specific DWC3 USB controller
 * @dwc: Core DWC3 structure
 * @dev: Pointer to the device structure
 * @mmio_resource: Resource to be passed to dwc3_core_probe
 * @apple_regs: Apple-specific DWC3 registers
 * @reset: Reset control
 * @role_sw: USB role switch
 * @lock: Mutex for synchronizing access
 * @state: Current state of the controller, see documentation for the enum for details
 */
struct dwc3_apple {
	struct dwc3 dwc;

	struct device *dev;
	struct resource *mmio_resource;
	void __iomem *apple_regs;

	struct reset_control *reset;
	struct usb_role_switch *role_sw;

	struct mutex lock;

	enum dwc3_apple_state state;

	u32 *tr_hp;
	dma_addr_t tr_hp_dma;
	u32 *tr_sp;
	dma_addr_t tr_sp_dma;
	bool tr_sp_seen;
	struct delayed_work tr_work;
	struct delayed_work tr_fast;
	ktime_t tr_t0;
	int tr_n;
};

#define to_dwc3_apple(d) container_of((d), struct dwc3_apple, dwc)

/*
 * Apple Silicon dwc3 vendor-specific registers
 *
 * These registers were identified by tracing XNU's memory access patterns and correlating them with
 * debug output over serial to determine their names. We don't exactly know what these do but
 * without these USB3 devices sometimes don't work.
 */
#define APPLE_DWC3_REGS_START 0xcd00
#define APPLE_DWC3_REGS_END 0xcdff

#define APPLE_DWC3_CIO_LFPS_OFFSET 0xcd38
#define APPLE_DWC3_CIO_LFPS_OFFSET_VALUE 0xf800f80

#define APPLE_DWC3_CIO_BW_NGT_OFFSET 0xcd3c
#define APPLE_DWC3_CIO_BW_NGT_OFFSET_VALUE 0xfc00fc0

#define APPLE_DWC3_CIO_LINK_TIMER 0xcd40
#define APPLE_DWC3_CIO_PENDING_HP_TIMER GENMASK(23, 16)
#define APPLE_DWC3_CIO_PENDING_HP_TIMER_VALUE 0x14
#define APPLE_DWC3_CIO_PM_LC_TIMER GENMASK(15, 8)
#define APPLE_DWC3_CIO_PM_LC_TIMER_VALUE 0xa
#define APPLE_DWC3_CIO_PM_ENTRY_TIMER GENMASK(7, 0)
#define APPLE_DWC3_CIO_PM_ENTRY_TIMER_VALUE 0x10

/* GCTL.PWRDNSCALE as macOS sets it at each reset (AppleT8122USBXHCI::reset); reset value 0x618 */
#define APPLE_DWC3_PWRDNSCALE 0xd

static inline void dwc3_apple_writel(struct dwc3_apple *appledwc, u32 offset, u32 value)
{
	writel(value, appledwc->apple_regs + offset - APPLE_DWC3_REGS_START);
}

static inline u32 dwc3_apple_readl(struct dwc3_apple *appledwc, u32 offset)
{
	return readl(appledwc->apple_regs + offset - APPLE_DWC3_REGS_START);
}

static inline void dwc3_apple_mask(struct dwc3_apple *appledwc, u32 offset, u32 mask, u32 value)
{
	u32 reg;

	reg = dwc3_apple_readl(appledwc, offset);
	reg &= ~mask;
	reg |= value;
	dwc3_apple_writel(appledwc, offset, reg);
}

static void dwc3_apple_setup_cio(struct dwc3_apple *appledwc)
{
	dwc3_apple_writel(appledwc, APPLE_DWC3_CIO_LFPS_OFFSET, APPLE_DWC3_CIO_LFPS_OFFSET_VALUE);
	dwc3_apple_writel(appledwc, APPLE_DWC3_CIO_BW_NGT_OFFSET,
			  APPLE_DWC3_CIO_BW_NGT_OFFSET_VALUE);
	dwc3_apple_mask(appledwc, APPLE_DWC3_CIO_LINK_TIMER, APPLE_DWC3_CIO_PENDING_HP_TIMER,
			FIELD_PREP(APPLE_DWC3_CIO_PENDING_HP_TIMER,
				   APPLE_DWC3_CIO_PENDING_HP_TIMER_VALUE));
	dwc3_apple_mask(appledwc, APPLE_DWC3_CIO_LINK_TIMER, APPLE_DWC3_CIO_PM_LC_TIMER,
			FIELD_PREP(APPLE_DWC3_CIO_PM_LC_TIMER, APPLE_DWC3_CIO_PM_LC_TIMER_VALUE));
	dwc3_apple_mask(appledwc, APPLE_DWC3_CIO_LINK_TIMER, APPLE_DWC3_CIO_PM_ENTRY_TIMER,
			FIELD_PREP(APPLE_DWC3_CIO_PM_ENTRY_TIMER,
				   APPLE_DWC3_CIO_PM_ENTRY_TIMER_VALUE));
}

/*
 * The power-down scale paces the link's timers while the PHY is in P3. The core sets it only from
 * a suspend clock, which this platform does not describe, so it is set here. Raw MMIO: dwc3_readl()
 * traces through the core module's tracepoints.
 */
static void dwc3_apple_setup_pwrdnscale(struct dwc3_apple *appledwc)
{
	void __iomem *gctl = appledwc->dwc.regs + DWC3_GCTL - DWC3_GLOBALS_REGS_START;
	u32 reg;

	reg = readl(gctl);
	reg &= ~DWC3_GCTL_PWRDNSCALE_MASK;
	reg |= DWC3_GCTL_PWRDNSCALE(APPLE_DWC3_PWRDNSCALE);
	writel(reg, gctl);
}

/* [tr] the Host System Error's writer (work/scratch/agents/usb-hse.md, E4) */
static bool tr_keep_evbuf;
module_param(tr_keep_evbuf, bool, 0644);
MODULE_PARM_DESC(tr_keep_evbuf, "[tr] leave event buffer 0 armed in host mode (the old behaviour)");
static bool tr_honeypot;
/*
 * The core's own scratchpad (device generic commands 0x04/0x05), as m1n1's gadget sets one (usb_dwc3.c: 16 KB, after
 * the soft reset with PRTCAPDIR at device). Linux sets GCTL.GBLHIBERNATIONEN on this core (GHWPARAMS1 power option
 * HIB) but gives it none since upstream dropped scratch buffers, so the soft reset leaves its address at 0: a state
 * save would land at IOVA 0 plus an offset. With tr_scratch a poisoned buffer takes that address before the host
 * switch; with tr_nohib GBLHIBERNATIONEN is cleared there instead, as drd.c does for OTG.
 */
#define TR_SP_POISON 0x3c3c3c3c
#define TR_SP_SIZE SZ_16K
static bool tr_scratch;
module_param(tr_scratch, bool, 0444);
MODULE_PARM_DESC(tr_scratch, "[tr] a poisoned 16 KB scratchpad for the core before the host switch");
static bool tr_nohib;
module_param(tr_nohib, bool, 0444);
MODULE_PARM_DESC(tr_nohib, "[tr] clear GCTL.GBLHIBERNATIONEN before the host switch");
module_param(tr_honeypot, bool, 0444);
MODULE_PARM_DESC(tr_honeypot, "[tr] a poisoned page at IOVA 0 in the controller's domain; log what lands in it");
/* build 9: the honeypot write-only, so a read of page 0 before the stray write faults in the DART with its address */
static bool tr_hp_wo;
module_param(tr_hp_wo, bool, 0444);
MODULE_PARM_DESC(tr_hp_wo, "[tr] map the honeypot write-only: the DART logs a read of it");
#define TR_POISON 0xa5a5a5a5
static uint tr_poison = TR_POISON;
module_param(tr_poison, uint, 0444);
MODULE_PARM_DESC(tr_poison, "[tr] the honeypot's fill word (which bytes a write covers)");

static struct dwc3_apple *tr_dev[4];

/*
 * In device mode every global register reads. In host mode a read of one of them sets GSTS.CSR_TIMEOUT (bit 5, seen
 * on #549), so a host-mode line reads only GCTL, GSTS and GEVNTSIZ; split, at the switch, reads each of the others
 * once with GSTS after it, the first bit 5 naming the register that timed out.
 */
static void dwc3_apple_tr_regs(struct dwc3_apple *appledwc, const char *where)
{
	void __iomem *regs = appledwc->dwc.regs - DWC3_GLOBALS_REGS_START;
	u32 gctl = readl(regs + DWC3_GCTL), gsts = readl(regs + DWC3_GSTS);

	if (DWC3_GSTS_CURMOD(gsts) == DWC3_GSTS_CURMOD_HOST) {
		dev_info(appledwc->dev, "[tr] %s: GCTL %08x GSTS %08x SIZ %08x\n", where, gctl, gsts,
			 readl(regs + DWC3_GEVNTSIZ(0)));
		return;
	}
	dev_info(appledwc->dev, "[tr] %s: GCTL %08x GSTS %08x GBUSERRADDR %08x%08x GEVNTADR %08x%08x SIZ %08x COUNT %08x\n",
		 where, gctl, gsts, readl(regs + DWC3_GBUSERRADDR1), readl(regs + DWC3_GBUSERRADDR0),
		 readl(regs + DWC3_GEVNTADRHI(0)), readl(regs + DWC3_GEVNTADRLO(0)), readl(regs + DWC3_GEVNTSIZ(0)),
		 readl(regs + DWC3_GEVNTCOUNT(0)));
}

static void dwc3_apple_tr_split(struct dwc3_apple *appledwc)
{
	static const struct { u32 off; const char *name; } r[] = {
		{ DWC3_GEVNTADRLO(0), "ADRLO" }, { DWC3_GEVNTADRHI(0), "ADRHI" }, { DWC3_GEVNTSIZ(0), "SIZ" },
		{ DWC3_GEVNTCOUNT(0), "COUNT" }, { DWC3_GBUSERRADDR0, "BUSERR0" }, { DWC3_GBUSERRADDR1, "BUSERR1" },
	};
	void __iomem *regs = appledwc->dwc.regs - DWC3_GLOBALS_REGS_START;
	char line[256];
	int len;

	len = scnprintf(line, sizeof(line), "GSTS %08x", readl(regs + DWC3_GSTS));
	for (int i = 0; i < ARRAY_SIZE(r); i++) {
		u32 v = readl(regs + r[i].off);

		len += scnprintf(line + len, sizeof(line) - len, ", %s %08x GSTS %08x", r[i].name, v,
				 readl(regs + DWC3_GSTS));
	}
	dev_info(appledwc->dev, "[tr] host, split: %s\n", line);
}

static void dwc3_apple_tr_hp(struct dwc3_apple *appledwc, const char *where)
{
	char line[16 * 20];
	int n = 0, len = 0;

	if (!appledwc->tr_hp)
		return;
	for (int i = 0; i < PAGE_SIZE / 4; i++) {
		u32 v = READ_ONCE(appledwc->tr_hp[i]);

		if (v == tr_poison)
			continue;
		if (n++ < 16)
			len += scnprintf(line + len, sizeof(line) - len, " +%#x=%08x", i * 4, v);
	}
	dev_info(appledwc->dev, "[tr] honeypot %s: %d words written%s\n", where, n, n ? line : "");
}

static void dwc3_apple_tr_work(struct work_struct *work)
{
	/* seconds since the host's start: the first pass runs at 1 s */
	static const int at[] = { 1, 5, 30 };
	struct dwc3_apple *appledwc = container_of(to_delayed_work(work), struct dwc3_apple, tr_work);
	char where[24];

	/* a role switch holds the lock across its msleeps: never wait on it here */
	if (!mutex_trylock(&appledwc->lock)) {
		schedule_delayed_work(&appledwc->tr_work, HZ / 10);
		return;
	}
	snprintf(where, sizeof(where), "host +%ds", at[appledwc->tr_n]);
	/* the registers only while the core is up: an unpowered block's read hangs the CPU */
	if (appledwc->state == DWC3_APPLE_HOST)
		dwc3_apple_tr_regs(appledwc, where);
	mutex_unlock(&appledwc->lock);
	dwc3_apple_tr_hp(appledwc, where);
	if (++appledwc->tr_n < ARRAY_SIZE(at))
		schedule_delayed_work(&appledwc->tr_work, (at[appledwc->tr_n] - at[appledwc->tr_n - 1]) * HZ);
}

/* every jiffy for 3 s after the host's start: when the first word lands, for the xhci-hcd trace's timeline */
/* at core init, PRTCAPDIR still device: the registers answer, generic commands run */
static void dwc3_apple_tr_core(struct dwc3_apple *appledwc)
{
	void __iomem *regs = appledwc->dwc.regs - DWC3_GLOBALS_REGS_START;
	u32 p1 = readl(regs + DWC3_GHWPARAMS1), p4 = readl(regs + DWC3_GHWPARAMS4);
	static const u32 cmd[] = { DWC3_DGCMD_SET_SCRATCHPAD_ADDR_LO, DWC3_DGCMD_SET_SCRATCHPAD_ADDR_HI };
	char line[96];
	int len = 0;

	dev_info(appledwc->dev, "[tr] GHWPARAMS1 %08x (power option %u) GHWPARAMS4 %08x (scratch buffers %u)\n", p1,
		 DWC3_GHWPARAMS1_EN_PWROPT(p1), p4, DWC3_GHWPARAMS4_HIBER_SCRATCHBUFS(p4));
	if (tr_nohib) {
		writel(readl(regs + DWC3_GCTL) & ~DWC3_GCTL_GBLHIBERNATIONEN, regs + DWC3_GCTL);
		dev_info(appledwc->dev, "[tr] GBLHIBERNATIONEN cleared: GCTL %08x\n", readl(regs + DWC3_GCTL));
	}
	if (!tr_scratch)
		return;
	if (!appledwc->tr_sp) {
		appledwc->tr_sp = dmam_alloc_coherent(appledwc->dev, TR_SP_SIZE, &appledwc->tr_sp_dma, GFP_KERNEL);
		if (!appledwc->tr_sp)
			return;
	}
	memset32(appledwc->tr_sp, TR_SP_POISON, TR_SP_SIZE / 4);
	appledwc->tr_sp_seen = false;
	for (int c = 0; c < 2; c++) {
		u32 par = c ? upper_32_bits(appledwc->tr_sp_dma) : lower_32_bits(appledwc->tr_sp_dma), v = 0;
		int t = 500;

		writel(par, regs + DWC3_DGCMDPAR);
		writel(cmd[c] | DWC3_DGCMD_CMDACT, regs + DWC3_DGCMD);
		while (t-- && ((v = readl(regs + DWC3_DGCMD)) & DWC3_DGCMD_CMDACT))
			udelay(1);
		len += scnprintf(line + len, sizeof(line) - len, " %#x: DGCMD %08x", cmd[c], v);
	}
	dev_info(appledwc->dev, "[tr] scratchpad at %pad:%s\n", &appledwc->tr_sp_dma, line);
}

/*
 * [tr] macOS's dwc3 tunables (work/scratch/agents/usb-ss-macos.md, "The tunables Linux never applies": the live ADT's
 * tunable_DRD_USB31_GBL_DEFAULT/GBL_HOST/DBG_DEFAULT and tunable_LINK_REGS_DEFAULT), at macOS's point: after HCRST,
 * before the xHC runs (AppleT8122USBXHCI::reset). tr_tun is a mask: 1 the DMA side (0xc164 GBMUCTL, 0xc104
 * GSBUSCFG1), 2 the link side (0xc604, 0xc638, 0xc680 with bit 13 cleared after as macOS does, 0xc628, 0xc62c,
 * 0xd800, 0xd020, 0xd024, 0xd060), 4 GUCTL1, GUCTL and GUSB2PHYCFG. GSTS.CSR_TIMEOUT is checked before and after
 * each read (the split read at the host switch, which sets it on purpose, is skipped with tr_tun); at the first
 * timeout nothing more is written.
 */
static uint tr_tun;
module_param(tr_tun, uint, 0444);
MODULE_PARM_DESC(tr_tun, "[tr] macOS's dwc3 tunables before the xHC runs: 1 DMA, 2 link, 4 GUCTL");

static const struct { u8 grp; u32 off, mask, val; } tr_tunables[] = {
	{ 1, 0xc164, 0x00000002, 0x00000000 }, { 1, 0xc104, 0x0001ef00, 0x00002f00 },
	{ 4, 0xc11c, 0x00000100, 0x00000000 }, { 4, 0xc12c, 0x000a07ff, 0x000a00c8 },
	{ 4, 0xc200, 0x02000100, 0x02000100 },
	{ 2, 0xc604, 0x00001000, 0x00000000 }, { 2, 0xc638, 0x00000800, 0x00000800 },
	{ 2, 0xc680, 0xffffffff, 0x6f000006 }, { 2, 0xc628, 0xff0000ff, 0x06000006 },
	{ 2, 0xc62c, 0xff0000ff, 0x08000008 }, { 2, 0xd800, 0x00000008, 0x00000008 },
	{ 2, 0xd020, 0x7ff00000, 0x4e900000 }, { 2, 0xd024, 0x001f8000, 0x000b8000 },
	{ 2, 0xd060, 0x0003ffff, 0x00000600 },
};

static void dwc3_apple_pre_host_start(struct dwc3 *dwc)
{
	struct dwc3_apple *appledwc = container_of(dwc, struct dwc3_apple, dwc);
	void __iomem *regs = dwc->regs - DWC3_GLOBALS_REGS_START;

	for (int i = 0; tr_tun && i < ARRAY_SIZE(tr_tunables); i++) {
		u32 off = tr_tunables[i].off, v, n;

		if (!(tr_tun & tr_tunables[i].grp))
			continue;
		if (readl(regs + DWC3_GSTS) & DWC3_GSTS_CSR_TIMEOUT) {
			dev_info(appledwc->dev, "[tr] tunables stop at %#x: GSTS.CSR_TIMEOUT already set\n", off);
			return;
		}
		v = readl(regs + off);
		if (readl(regs + DWC3_GSTS) & DWC3_GSTS_CSR_TIMEOUT) {
			dev_info(appledwc->dev, "[tr] tunables stop: the read of %#x timed out, not written\n", off);
			return;
		}
		n = (v & ~tr_tunables[i].mask) | tr_tunables[i].val;
		writel(n, regs + off);
		dev_info(appledwc->dev, "[tr] tunable %#x: %08x -> %08x, reads %08x\n", off, v, n, readl(regs + off));
	}
}

static const struct dwc3_glue_ops dwc3_apple_glue_ops = {
	.pre_host_start = dwc3_apple_pre_host_start,
};

/*
 * build 9: the xHC's own pointers at the catch, read through a mapping of our own (standard xHCI registers of a
 * running controller): each interrupter's event ring registers (Linux programs interrupter 0 alone), the status,
 * DCBAAP and both ports.
 */
static void dwc3_apple_tr_xhci(struct dwc3_apple *appledwc)
{
	struct resource *res = &appledwc->dwc.xhci_resources[0];
	void __iomem *x = ioremap(res->start, 0x1000);
	u32 cap, rt, intrs;

	if (!x)
		return;
	cap = readl(x) & 0xff;
	rt = readl(x + 0x18) & ~0x1f;
	intrs = (readl(x + 4) >> 8) & 0x7ff;
	dev_info(appledwc->dev, "[tr] xhci: USBSTS %08x CONFIG %08x DCBAAP %08x%08x PORTSC %08x %08x, %u interrupters\n",
		 readl(x + cap + 4), readl(x + cap + 0x38), readl(x + cap + 0x34), readl(x + cap + 0x30),
		 readl(x + cap + 0x400), readl(x + cap + 0x410), intrs);
	for (u32 n = 0; n < min(intrs, 8u) && rt + 0x40 + 0x20 * n <= 0x1000; n++) {
		void __iomem *ir = x + rt + 0x20 + 0x20 * n;

		dev_info(appledwc->dev, "[tr] xhci: interrupter %u: IMAN %08x ERSTSZ %08x ERSTBA %08x%08x ERDP %08x%08x\n",
			 n, readl(ir), readl(ir + 8), readl(ir + 0x14), readl(ir + 0x10), readl(ir + 0x1c),
			 readl(ir + 0x18));
	}
	iounmap(x);
}

static void dwc3_apple_tr_fast(struct work_struct *work)
{
	struct dwc3_apple *appledwc = container_of(to_delayed_work(work), struct dwc3_apple, tr_fast);
	s64 us = ktime_us_delta(ktime_get(), appledwc->tr_t0);

	for (int i = 0; appledwc->tr_sp && !appledwc->tr_sp_seen && i < TR_SP_SIZE / 4; i++) {
		u32 v = READ_ONCE(appledwc->tr_sp[i]);

		if (v != TR_SP_POISON) {
			appledwc->tr_sp_seen = true;
			trace_printk("[tr] %s scratchpad written: +%#x=%08x\n", dev_name(appledwc->dev), i * 4, v);
			dev_info(appledwc->dev, "[tr] scratchpad: first write seen at host +%lld us: +%#x=%08x\n", us,
				 i * 4, v);
		}
	}
	for (int i = 0; appledwc->tr_hp && i < PAGE_SIZE / 4; i++) {
		u32 v = READ_ONCE(appledwc->tr_hp[i]);

		if (v != tr_poison) {
			trace_printk("[tr] %s honeypot written: +%#x=%08x\n", dev_name(appledwc->dev), i * 4, v);
			dev_info(appledwc->dev, "[tr] honeypot: first write seen at host +%lld us: +%#x=%08x\n", us, i * 4,
				 v);
			dwc3_apple_tr_xhci(appledwc);
			return;
		}
	}
	if (us < 3 * USEC_PER_SEC)
		schedule_delayed_work(&appledwc->tr_fast, 1);
}

static int tr_dump_set(const char *val, const struct kernel_param *kp)
{
	for (int i = 0; i < ARRAY_SIZE(tr_dev); i++) {
		struct dwc3_apple *appledwc = READ_ONCE(tr_dev[i]);

		if (!appledwc)
			continue;
		mutex_lock(&appledwc->lock);
		if (appledwc->state == DWC3_APPLE_HOST)
			dwc3_apple_tr_regs(appledwc, "dump");
		mutex_unlock(&appledwc->lock);
		dwc3_apple_tr_hp(appledwc, "dump");
	}
	return 0;
}

static const struct kernel_param_ops tr_dump_ops = { .set = tr_dump_set };
module_param_cb(tr_dump, &tr_dump_ops, NULL, 0200);
MODULE_PARM_DESC(tr_dump, "[tr] write anything: log each controller's honeypot and registers now");

static void dwc3_apple_tr_probe(struct dwc3_apple *appledwc)
{
	struct iommu_domain *dom = iommu_get_domain_for_dev(appledwc->dev);
	int ret;

	INIT_DELAYED_WORK(&appledwc->tr_work, dwc3_apple_tr_work);
	INIT_DELAYED_WORK(&appledwc->tr_fast, dwc3_apple_tr_fast);
	for (int i = 0; i < ARRAY_SIZE(tr_dev); i++)
		if (!cmpxchg(&tr_dev[i], NULL, appledwc))
			break;
	if (!tr_honeypot || !dom)
		return;
	appledwc->tr_hp = dmam_alloc_coherent(appledwc->dev, PAGE_SIZE, &appledwc->tr_hp_dma, GFP_KERNEL);
	if (!appledwc->tr_hp)
		return;
	memset32(appledwc->tr_hp, tr_poison, PAGE_SIZE / 4);
	ret = iommu_map(dom, 0, iommu_iova_to_phys(dom, appledwc->tr_hp_dma), PAGE_SIZE,
			tr_hp_wo ? IOMMU_WRITE : IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	dev_info(appledwc->dev, "[tr] honeypot at IOVA 0 (%#zx bytes%s): %d\n", (size_t)PAGE_SIZE,
		 tr_hp_wo ? ", write-only" : "", ret);
	if (ret)
		appledwc->tr_hp = NULL;
}

static void dwc3_apple_tr_remove(struct dwc3_apple *appledwc)
{
	for (int i = 0; i < ARRAY_SIZE(tr_dev); i++)
		cmpxchg(&tr_dev[i], appledwc, NULL);
	cancel_delayed_work_sync(&appledwc->tr_work);
	cancel_delayed_work_sync(&appledwc->tr_fast);
	if (appledwc->tr_hp)
		iommu_unmap(iommu_get_domain_for_dev(appledwc->dev), 0, PAGE_SIZE);
}

static void dwc3_apple_set_ptrcap(struct dwc3_apple *appledwc, u32 mode)
{
	guard(spinlock_irqsave)(&appledwc->dwc.lock);
	dwc3_set_prtcap(&appledwc->dwc, mode, false);
}

/*
 * dwc3_core_init() arms event buffer 0 for the gadget. The switch to host mode clears its address and keeps its size
 * and interrupt, so an event the core still writes there lands at IOVA 0 plus its offset, which the DART refuses: the
 * xHCI then stops with a Host System Error. Host mode reads no event: leave the buffer masked with no size, as macOS
 * does, with the writes dwc3_event_buffers_cleanup() makes when a gadget goes. dwc3_core_init() arms it again for the
 * next cable. Raw MMIO, as above.
 */
static void dwc3_apple_host_evbuf_off(struct dwc3_apple *appledwc)
{
	void __iomem *regs = appledwc->dwc.regs - DWC3_GLOBALS_REGS_START;

	appledwc->dwc.ev_buf->lpos = 0;
	writel(0, regs + DWC3_GEVNTADRLO(0));
	writel(0, regs + DWC3_GEVNTADRHI(0));
	writel(DWC3_GEVNTSIZ_INTMASK | DWC3_GEVNTSIZ_SIZE(0), regs + DWC3_GEVNTSIZ(0));
	writel(readl(regs + DWC3_GEVNTCOUNT(0)), regs + DWC3_GEVNTCOUNT(0));
}

static int dwc3_apple_core_probe(struct dwc3_apple *appledwc)
{
	struct dwc3_probe_data probe_data = {};
	int ret;

	lockdep_assert_held(&appledwc->lock);
	WARN_ON_ONCE(appledwc->state != DWC3_APPLE_PROBE_PENDING);

	appledwc->dwc.dev = appledwc->dev;
	appledwc->dwc.glue_ops = &dwc3_apple_glue_ops;
	probe_data.dwc = &appledwc->dwc;
	probe_data.res = appledwc->mmio_resource;
	probe_data.ignore_clocks_and_resets = true;
	probe_data.skip_core_init_mode = true;
	probe_data.properties = DWC3_DEFAULT_PROPERTIES;

	ret = dwc3_core_probe(&probe_data);
	if (ret)
		return ret;

	appledwc->state = DWC3_APPLE_NO_CABLE;
	return 0;
}

static int dwc3_apple_core_init(struct dwc3_apple *appledwc)
{
	int ret;

	lockdep_assert_held(&appledwc->lock);

	switch (appledwc->state) {
	case DWC3_APPLE_PROBE_PENDING:
		ret = dwc3_apple_core_probe(appledwc);
		if (ret)
			dev_err(appledwc->dev, "Failed to probe DWC3 Core, err=%d\n", ret);
		break;
	case DWC3_APPLE_NO_CABLE:
		ret = dwc3_core_init(&appledwc->dwc);
		if (ret)
			dev_err(appledwc->dev, "Failed to initialize DWC3 Core, err=%d\n", ret);
		break;
	default:
		/* Unreachable unless there's a bug in this driver */
		WARN_ON_ONCE(1);
		ret = -EINVAL;
		break;
	}

	return ret;
}

static int dwc3_apple_init(struct dwc3_apple *appledwc, enum dwc3_apple_state state)
{
	int ret, ret_reset;

	lockdep_assert_held(&appledwc->lock);

	/*
	 * The USB2 PHY on this platform must be configured for host or device mode while it is
	 * still powered off and before dwc3 tries to access it. Otherwise, the new configuration
	 * will sometimes only take affect after the *next* time dwc3 is brought up which causes
	 * the connected device to just not work.
	 * The USB3 PHY must be configured later after dwc3 has already been initialized.
	 */
	switch (state) {
	case DWC3_APPLE_HOST:
		phy_set_mode(appledwc->dwc.usb2_generic_phy[0], PHY_MODE_USB_HOST);
		break;
	case DWC3_APPLE_DEVICE:
		phy_set_mode(appledwc->dwc.usb2_generic_phy[0], PHY_MODE_USB_DEVICE);
		break;
	default:
		/* Unreachable unless there's a bug in this driver */
		return -EINVAL;
	}

	ret = reset_control_deassert(appledwc->reset);
	if (ret) {
		dev_err(appledwc->dev, "Failed to deassert reset, err=%d\n", ret);
		return ret;
	}

	ret = dwc3_apple_core_init(appledwc);
	if (ret)
		goto reset_assert;

	/*
	 * Now that the core is initialized and already went through dwc3_core_soft_reset we can
	 * configure some unknown Apple-specific settings and then bring up xhci or gadget mode.
	 */
	dwc3_apple_setup_cio(appledwc);
	dwc3_apple_setup_pwrdnscale(appledwc);

	switch (state) {
	case DWC3_APPLE_HOST:
		appledwc->dwc.dr_mode = USB_DR_MODE_HOST;
		dwc3_apple_tr_regs(appledwc, "core init");
		dwc3_apple_tr_core(appledwc);
		dwc3_apple_set_ptrcap(appledwc, DWC3_GCTL_PRTCAP_HOST);
		if (!tr_tun)
			dwc3_apple_tr_split(appledwc);
		if (!tr_keep_evbuf)
			dwc3_apple_host_evbuf_off(appledwc);
		dwc3_apple_tr_regs(appledwc, tr_keep_evbuf ? "evbuf kept" : "evbuf off");
		dwc3_apple_tr_hp(appledwc, "before host init");
		appledwc->tr_t0 = ktime_get();
		if (appledwc->tr_hp)
			mod_delayed_work(system_wq, &appledwc->tr_fast, 0);
		/*
		 * This platform requires SUSPHY to be enabled here already in order to properly
		 * configure the PHY and switch dwc3's PIPE interface to USB3 PHY. The USB2 PHY
		 * has already been configured to the correct mode earlier.
		 */
		dwc3_enable_susphy(&appledwc->dwc, true);
		phy_set_mode(appledwc->dwc.usb3_generic_phy[0], PHY_MODE_USB_HOST);
		/* WIP build 12: the USB 2 root port's reset against the USB 3 link (xhci_hcd.tr_ss_first) */
		appledwc->dwc.xhci_ss_first = 1;
		ret = dwc3_host_init(&appledwc->dwc);
		if (ret) {
			dev_err(appledwc->dev, "Failed to initialize host, ret=%d\n", ret);
			goto core_exit;
		}
		dwc3_apple_tr_regs(appledwc, "host init");
		appledwc->tr_n = 0;
		mod_delayed_work(system_wq, &appledwc->tr_work, HZ);

		break;
	case DWC3_APPLE_DEVICE:
		appledwc->dwc.dr_mode = USB_DR_MODE_PERIPHERAL;
		dwc3_apple_set_ptrcap(appledwc, DWC3_GCTL_PRTCAP_DEVICE);
		/*
		 * This platform requires SUSPHY to be enabled here already in order to properly
		 * configure the PHY and switch dwc3's PIPE interface to USB3 PHY. The USB2 PHY
		 * has already been configured to the correct mode earlier.
		 */
		dwc3_enable_susphy(&appledwc->dwc, true);
		phy_set_mode(appledwc->dwc.usb3_generic_phy[0], PHY_MODE_USB_DEVICE);
		ret = dwc3_gadget_init(&appledwc->dwc);
		if (ret) {
			dev_err(appledwc->dev, "Failed to initialize gadget, ret=%d\n", ret);
			goto core_exit;
		}
		break;
	default:
		/* Unreachable unless there's a bug in this driver */
		WARN_ON_ONCE(1);
		ret = -EINVAL;
		goto core_exit;
	}

	appledwc->state = state;
	return 0;

core_exit:
	dwc3_core_exit(&appledwc->dwc);
reset_assert:
	ret_reset = reset_control_assert(appledwc->reset);
	if (ret_reset)
		dev_warn(appledwc->dev, "Failed to assert reset, err=%d\n", ret_reset);

	return ret;
}

static int dwc3_apple_exit(struct dwc3_apple *appledwc)
{
	int ret = 0;

	lockdep_assert_held(&appledwc->lock);

	switch (appledwc->state) {
	case DWC3_APPLE_PROBE_PENDING:
	case DWC3_APPLE_NO_CABLE:
		/* Nothing to do if we're already off */
		return 0;
	case DWC3_APPLE_DEVICE:
		dwc3_gadget_exit(&appledwc->dwc);
		break;
	case DWC3_APPLE_HOST:
		dwc3_host_exit(&appledwc->dwc);
		break;
	}

	/*
	 * This platform requires SUSPHY to be enabled in order to properly power down the PHY
	 * and switch dwc3's PIPE interface back to a dummy PHY (i.e. no USB3 support and USB2 via
	 * a different PHY connected through ULPI).
	 */
	dwc3_enable_susphy(&appledwc->dwc, true);
	dwc3_core_exit(&appledwc->dwc);
	appledwc->state = DWC3_APPLE_NO_CABLE;

	ret = reset_control_assert(appledwc->reset);
	if (ret) {
		dev_err(appledwc->dev, "Failed to assert reset, err=%d\n", ret);
		return ret;
	}

	return 0;
}

static int dwc3_usb_role_switch_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct dwc3_apple *appledwc = usb_role_switch_get_drvdata(sw);
	int ret;

	guard(mutex)(&appledwc->lock);

	/*
	 * Skip role switches if appledwc is already in the desired state. The
	 * USB-C port controller on M2 and M1/M2 Pro/Max/Ultra devices issues
	 * additional interrupts which results in usb_role_switch_set_role()
	 * calls with the current role.
	 * Ignore those calls here to ensure the USB-C port controller and
	 * appledwc are in a consistent state.
	 * This matches the behaviour in __dwc3_set_mode().
	 * Do no handle USB_ROLE_NONE for DWC3_APPLE_NO_CABLE and
	 * DWC3_APPLE_PROBE_PENDING since that is no-op anyway.
	 */
	if (appledwc->state == DWC3_APPLE_HOST && role == USB_ROLE_HOST)
		return 0;
	if (appledwc->state == DWC3_APPLE_DEVICE && role == USB_ROLE_DEVICE)
		return 0;

	/*
	 * We need to tear all of dwc3 down and re-initialize it every time a cable is
	 * connected or disconnected or when the mode changes. See the documentation for enum
	 * dwc3_apple_state for details.
	 */
	ret = dwc3_apple_exit(appledwc);
	if (ret)
		return ret;

	switch (role) {
	case USB_ROLE_NONE:
		/* Nothing to do if no cable is connected */
		return 0;
	case USB_ROLE_HOST:
		return dwc3_apple_init(appledwc, DWC3_APPLE_HOST);
	case USB_ROLE_DEVICE:
		return dwc3_apple_init(appledwc, DWC3_APPLE_DEVICE);
	default:
		dev_err(appledwc->dev, "Invalid target role: %d\n", role);
		return -EINVAL;
	}
}

static enum usb_role dwc3_usb_role_switch_get(struct usb_role_switch *sw)
{
	struct dwc3_apple *appledwc = usb_role_switch_get_drvdata(sw);

	guard(mutex)(&appledwc->lock);

	switch (appledwc->state) {
	case DWC3_APPLE_HOST:
		return USB_ROLE_HOST;
	case DWC3_APPLE_DEVICE:
		return USB_ROLE_DEVICE;
	case DWC3_APPLE_NO_CABLE:
	case DWC3_APPLE_PROBE_PENDING:
		return USB_ROLE_NONE;
	default:
		/* Unreachable unless there's a bug in this driver */
		dev_err(appledwc->dev, "Invalid internal state: %d\n", appledwc->state);
		return USB_ROLE_NONE;
	}
}

static int dwc3_apple_setup_role_switch(struct dwc3_apple *appledwc)
{
	struct usb_role_switch_desc dwc3_role_switch = { NULL };

	dwc3_role_switch.fwnode = dev_fwnode(appledwc->dev);
	dwc3_role_switch.set = dwc3_usb_role_switch_set;
	dwc3_role_switch.get = dwc3_usb_role_switch_get;
	dwc3_role_switch.driver_data = appledwc;
	appledwc->role_sw = usb_role_switch_register(appledwc->dev, &dwc3_role_switch);
	if (IS_ERR(appledwc->role_sw))
		return PTR_ERR(appledwc->role_sw);

	return 0;
}

static int dwc3_apple_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dwc3_apple *appledwc;
	int ret;

	appledwc = devm_kzalloc(&pdev->dev, sizeof(*appledwc), GFP_KERNEL);
	if (!appledwc)
		return -ENOMEM;

	appledwc->dev = &pdev->dev;
	mutex_init(&appledwc->lock);

	appledwc->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(appledwc->reset))
		return dev_err_probe(&pdev->dev, PTR_ERR(appledwc->reset),
				     "Failed to get reset control\n");

	ret = reset_control_assert(appledwc->reset);
	if (ret) {
		dev_err(&pdev->dev, "Failed to assert reset, err=%d\n", ret);
		return ret;
	}

	appledwc->mmio_resource = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dwc3-core");
	if (!appledwc->mmio_resource) {
		dev_err(dev, "Failed to get DWC3 MMIO\n");
		return -EINVAL;
	}

	appledwc->apple_regs = devm_platform_ioremap_resource_byname(pdev, "dwc3-apple");
	if (IS_ERR(appledwc->apple_regs))
		return dev_err_probe(dev, PTR_ERR(appledwc->apple_regs),
				     "Failed to map Apple-specific MMIO\n");

	/*
	 * On this platform, DWC3 can only be brought up after parts of the PHY have been
	 * initialized with knowledge of the target mode and cable orientation from typec_set_mux.
	 * Since this has not happened here we cannot setup DWC3 yet and instead defer this until
	 * the first cable is connected. See the documentation for enum dwc3_apple_state for
	 * details.
	 */
	appledwc->state = DWC3_APPLE_PROBE_PENDING;
	/*
	 * dwc3_core_probe sets the driver data only at the first connection, and remove and suspend
	 * need it before that: a controller that never saw a cable crashed when unbound.
	 */
	platform_set_drvdata(pdev, &appledwc->dwc);
	dwc3_apple_tr_probe(appledwc);
	ret = dwc3_apple_setup_role_switch(appledwc);
	if (ret) {
		dwc3_apple_tr_remove(appledwc);
		return dev_err_probe(&pdev->dev, ret, "Failed to setup role switch\n");
	}

	return 0;
}

static void dwc3_apple_remove(struct platform_device *pdev)
{
	struct dwc3 *dwc = platform_get_drvdata(pdev);
	struct dwc3_apple *appledwc = to_dwc3_apple(dwc);

	dwc3_apple_tr_remove(appledwc);
	guard(mutex)(&appledwc->lock);

	usb_role_switch_unregister(appledwc->role_sw);

	/*
	 * If we're still in DWC3_APPLE_PROBE_PENDING we never got any cable connected event and
	 * dwc3_core_probe was never called and there's hence no need to call dwc3_core_remove.
	 * dwc3_apple_exit can be called unconditionally because it checks the state itself.
	 */
	dwc3_apple_exit(appledwc);
	if (appledwc->state != DWC3_APPLE_PROBE_PENDING)
		dwc3_core_remove(&appledwc->dwc);
}

/*
 * Nothing here saves or restores the controller across system sleep, and
 * xhci-plat's resume restarts the host controller inside a dwc3 core it expects
 * configured. While a cable is connected, keep the power domain the core shares
 * with its PHY and DARTs on: without this, genpd powered it off and the xHCI
 * completed no command after resume, hanging the hub's workers.
 */
static int dwc3_apple_suspend(struct device *dev)
{
	struct dwc3 *dwc = dev_get_drvdata(dev);
	struct dwc3_apple *appledwc;

	if (!dwc)
		return 0;

	appledwc = to_dwc3_apple(dwc);
	guard(mutex)(&appledwc->lock);
	if (appledwc->state == DWC3_APPLE_HOST || appledwc->state == DWC3_APPLE_DEVICE)
		device_set_wakeup_path(dev);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dwc3_apple_pm_ops, dwc3_apple_suspend, NULL);

static const struct of_device_id dwc3_apple_of_match[] = {
	{ .compatible = "apple,t8103-dwc3" },
	{}
};
MODULE_DEVICE_TABLE(of, dwc3_apple_of_match);

static struct platform_driver dwc3_apple_driver = {
	.probe		= dwc3_apple_probe,
	.remove		= dwc3_apple_remove,
	.driver		= {
		.name	= "dwc3-apple",
		.of_match_table	= dwc3_apple_of_match,
		.pm	= pm_sleep_ptr(&dwc3_apple_pm_ops),
	},
};

module_platform_driver(dwc3_apple_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Sven Peter <sven@kernel.org>");
MODULE_DESCRIPTION("DesignWare DWC3 Apple Silicon Glue Driver");
