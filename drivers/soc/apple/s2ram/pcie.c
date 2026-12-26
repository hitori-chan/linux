// SPDX-License-Identifier: GPL-2.0-only
/*
 * Suspend to RAM on Apple's T6034: PCIe's part of the last step
 *
 * pcie-apple's noirq suspend leaves the links in L1. The ports, the root
 * complex's PHY and its clocks go here, after the clusters of the other CPUs, as
 * macOS's drivers take them down (AppleEmbeddedPCIEPort::disableGated,
 * AppleT6031PCIePort::disablePortHardware, AppleT6031PCIe::_disableRootComplex);
 * pcie-apple's noirq resume brings all of it back with the calls below.
 */

#define pr_fmt(fmt) "apple_s2ram: " fmt

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/moduleparam.h>
#include <linux/pci_regs.h>
#include <linux/printk.h>

#include <asm/arch_timer.h>

#include "internal.h"

/* A port's registers */
#define PORT_PME_TO		0x088	/* PME_Turn_Off: bit 0 clears at the ack */
#define PORT_INTSTAT		0x100
#define PORT_INTMSK		0x104
#define PORT_INT_AER		0xf0
#define PORT_GUARD		0x13c	/* bit 8 around the root port's PERST */
#define PORT_LINKSTS		0x208
#define PORT_LINKSTS_L2		BIT(6)
#define PORT_APPCLK		0x800
#define PORT_APPCLK_EN		BIT(0)
#define PORT_APPCLK_AUTO_DIS	BIT(8)
#define PORT_STATUS		0x804
#define PORT_STATUS_READY	BIT(0)
#define PORT_DRAIN		0x820	/* busy while bytes 0 and 2 are both set */
#define PORT_PERST		0x82c	/* bit 0 clear: asserted */

#define CFG_PORT(p)		(0x8000 * (p))	/* a root port's configuration space */
#define CFG_LTSSM(p)		(CFG_PORT(p) + 0x728)
#define LTSSM_STATE		GENMASK(5, 0)
#define LTSSM_L1_IDLE		0x14

#define PHY_LANE_CFG		0x0
#define PHY_LANE_REFCLK0REQ	BIT(0)
#define PHY_LANE_REFCLK1REQ	BIT(1)
#define PHY_LANE_REFCLKBUF_OFF	BIT(4)
#define PHY_LANE_REFCLKCGEN	GENMASK(31, 30)

#define AXI2AF_DYN		BIT(16)
#define PIN_PERST(p)		(0x10 + 4 * (p))	/* pins 4 and 5, low-active */

/* The root complex's clock generator */
#define CLKGEN			0x0
#define CLKGEN_ENABLE		BIT(0)
#define CLKGEN_OFF		BIT(1)
#define CLKGEN_OFF2		BIT(2)
#define CLKGEN_MODE		GENMASK(5, 3)
#define CLKGEN_MODE_OFF		3
#define CLKGEN_RUN		BIT(5)
#define CLKGEN_BUSY		BIT(31)
#define CLKGEN_UP		0x239		/* as macOS and the engine's wake program run it */
#define CLKGEN_CFG		0x2200
#define CLKGEN_CFG_UP		0x81f55

/* APCIE_PHY_SW's own way off: held on, then off with its least state kept at 4 */
#define PHY_SW_HOLD		0x0400004f
#define PHY_SW_OFF		0x04000340

/* The other words' two forms: whether they keep bits 27:24 */
#define WORD_ON			0x0000024f
#define WORD_ON_SYS		0x0f00030f
#define WORD_HOLD_SYS		0x0f0000ff
#define WORD_OFF		0x000003f0
#define WORD_OFF_SYS		0x0f0003f0

/* The clock gates of the ADT's apcie node, a parent before its children */
enum pcie_word {
	WORD_GP,
	WORD_SYS_GP,
	WORD_GE,
	WORD_SYS_GE,
	WORD_ANS,
	WORD_ST,
	WORD_SYS_ST,
	WORD_SYS_ST1,
	WORD_PHY_SW,		/* once the clock generator runs */
	WORDS
};

static const struct {
	u32 word;
	const char *name;
} pcie_words[WORDS] = {
	[WORD_GP] = { PS_APCIE_GP, "APCIE_GP" },
	[WORD_SYS_GP] = { PS_APCIE_SYS_GP, "APCIE_SYS_GP" },
	[WORD_GE] = { PS_APCIE_GE, "APCIE_GE" },
	[WORD_SYS_GE] = { PS_APCIE_SYS_GE, "APCIE_SYS_GE" },
	[WORD_ANS] = { PS_ANS, "ANS" },
	[WORD_ST] = { PS_APCIE_ST, "APCIE_ST" },
	[WORD_SYS_ST] = { PS_APCIE_SYS_ST, "APCIE_SYS_ST" },
	[WORD_SYS_ST1] = { PS_APCIE_SYS_ST1, "APCIE_SYS_ST1" },
	[WORD_PHY_SW] = { PS_APCIE_PHY_SW, "APCIE_PHY_SW" },
};

static u32 words_was[WORDS];
static bool pcie_gone;

/* [tr] 1: the gating on until PERST#; 2: Command and the bus numbers cleared; 0: as r272 */
static unsigned int pcie_l2;
core_param(apple_s2ram_l2, pcie_l2, uint, 0644);

static struct {
	u32 arm, lane, ltssm, ack, linksts, ltssm_end, clkreq;
	unsigned int ack_us, l2_us;
} tr[2];

static u32 tr_ltssm(unsigned int p)
{
	return readl(s2r_reg(S2R_PCIE_CFG, CFG_LTSSM(p))) & LTSSM_STATE;
}

static unsigned int tr_us(u64 start)
{
	return div_u64((__arch_counter_get_cntvct() - start) * 1000, s2r_ticks(1000));
}

static void tr_print(void)
{
	static const char *const what[] = { "Wi-Fi's", "the reader's" };
	unsigned int p;

	for (p = 0; p < 2; p++)
		pr_info("[tr] %s link, arm %u: %s, LTSSM %#x to %#x, ack %#x after %u us, LINKSTS %#x after %u us; lane %#x, clkreq %#x\n",
			what[p], tr[p].arm, tr[p].linksts & PORT_LINKSTS_L2 ? "L2" : "no L2",
			tr[p].ltssm, tr[p].ltssm_end, tr[p].ack, tr[p].ack_us, tr[p].linksts,
			tr[p].l2_us, tr[p].lane, tr[p].clkreq);
}

/* PME_Turn_Off, L2, PERST#, the port's clocks off. False if its driver left it disabled */
static bool port_down(unsigned int p)
{
	void __iomem *port = s2r_reg(S2R_PCIE_PORT0 + p, 0);
	void __iomem *lane = s2r_reg(S2R_PCIE_PHY0 + p, PHY_LANE_CFG);
	void __iomem *axi2af = s2r_reg(S2R_PCIE_AXI2AF, 0);
	void __iomem *cfg = s2r_reg(S2R_PCIE_CFG, CFG_PORT(p));
	u64 start;
	u32 v;

	if (!(readl(port + PORT_APPCLK) & PORT_APPCLK_EN))
		return false;

	tr[p].arm = READ_ONCE(pcie_l2);
	tr[p].ltssm = tr_ltssm(p);
	tr[p].lane = readl(lane);
	if (!(tr[p].arm & 1))
		s2r_rmw(lane, PHY_LANE_REFCLKCGEN, 0);

	s2r_rmw(port + PORT_INTMSK, 0, PORT_INT_AER);
	writel(PORT_INT_AER, port + PORT_INTSTAT);
	/* nothing passes the port from here on; the PCI core's noirq resume writes both back */
	if (tr[p].arm & 2) {
		writew(0, cfg + PCI_COMMAND);
		s2r_rmw(cfg + PCI_PRIMARY_BUS, GENMASK(23, 8), 0);
	}
	s2r_rmw(port + PORT_APPCLK, 0, PORT_APPCLK_AUTO_DIS);
	start = __arch_counter_get_cntvct();
	writel(0x11, port + PORT_PME_TO);
	tr[p].ack = s2r_poll(port + PORT_PME_TO, BIT(0), 0, 10000);
	tr[p].ack_us = tr_us(start);
	v = s2r_poll(port + PORT_LINKSTS, PORT_LINKSTS_L2, PORT_LINKSTS_L2, 10000);
	tr[p].l2_us = tr_us(start);
	tr[p].linksts = v;
	tr[p].ltssm_end = tr_ltssm(p);
	tr[p].clkreq = readl(s2r_reg(S2R_PINS, 4 * p));
	if (!(v & PORT_LINKSTS_L2))
		s2r_note("a PCIe link");

	/* setEndpointReset: the pin is an output already */
	s2r_rmw(s2r_reg(S2R_PINS, PIN_PERST(p)), BIT(0), 0);
	/*
	 * Not before: the devices are in D3hot, their links in L1.2 with no reference
	 * clock, and the message has to wake them by way of the gating's CLKREQ#.
	 */
	s2r_rmw(lane, PHY_LANE_REFCLKCGEN, 0);

	s2r_rmw(axi2af, AXI2AF_DYN, 0);
	start = __arch_counter_get_cntvct();
	while (v = readl(port + PORT_DRAIN), (v & 0xff) && (v & 0xff0000) &&
	       __arch_counter_get_cntvct() - start < s2r_ticks(10000))
		cpu_relax();
	s2r_rmw(port + PORT_GUARD, 0, BIT(8));
	start = __arch_counter_get_cntvct();
	while ((readl(s2r_reg(S2R_PCIE_CFG, CFG_LTSSM(p))) & LTSSM_STATE) == LTSSM_L1_IDLE &&
	       __arch_counter_get_cntvct() - start < s2r_ticks(5000))
		cpu_relax();
	s2r_rmw(port + PORT_PERST, BIT(0), 0);
	s2r_rmw(port + PORT_GUARD, BIT(8), 0);

	/* _disableRefclkBuffer, a bit a write */
	s2r_rmw(lane, PHY_LANE_REFCLKCGEN, 0);
	s2r_rmw(lane, BIT(10), 0);
	s2r_rmw(lane, BIT(9), 0);
	s2r_rmw(lane, 0, PHY_LANE_REFCLKBUF_OFF);
	s2r_rmw(lane, PHY_LANE_REFCLK0REQ, 0);
	s2r_rmw(lane, PHY_LANE_REFCLK1REQ, 0);

	s2r_rmw(port + PORT_APPCLK, PORT_APPCLK_EN, 0);
	if (s2r_poll(port + PORT_STATUS, PORT_STATUS_READY, 0, 10000) & PORT_STATUS_READY)
		s2r_note("a PCIe port");
	/* what the link's end raised, written blind: a read may stall with its clock off */
	writel(0x30004200, port + PORT_INTSTAT);
	s2r_rmw(axi2af, 0, AXI2AF_DYN);
	return true;
}

/* The root complex's PHY parked: its two sleep requests, each acknowledged (_disableRootComplex) */
static void phy_park(void)
{
	void __iomem *phy = s2r_reg(S2R_PCIE_PHY, 0), *ip = s2r_reg(S2R_PCIE_AUS4L, 0);

	udelay(10);
	s2r_rmw(phy, 0, BIT(9));
	udelay(10);
	s2r_rmw(ip + 0x6c, 0xc, 0);
	s2r_rmw(ip + 0x7c, 0, 0x0f000000);
	udelay(5);
	s2r_rmw(phy, 0, BIT(7));
	udelay(1);
	s2r_rmw(phy, BIT(1), 0);
	if (s2r_poll(phy, BIT(3), 0, 10000) & BIT(3))
		s2r_note("PCIe's PHY");
	udelay(1);
	s2r_rmw(phy, BIT(0), 0);
	if (s2r_poll(phy, BIT(2), 0, 10000) & BIT(2))
		s2r_note("PCIe's PHY");
	udelay(1);
	s2r_rmw(phy, BIT(9), 0);
	udelay(10);
	s2r_rmw(phy + 4, BIT(4), 0);
	s2r_rmw(phy + 4, BIT(0), 0);
}

/* The clock generator, if its domain is up: a read of it unpowered could stall the core */
static void clkgen_stop(void)
{
	void __iomem *r = s2r_reg(S2R_PCIE_CLKGEN, CLKGEN);

	if (FIELD_GET(PS_ACTUAL, readl(s2r_word(PS_APCIE_GP))) != PS_ON)
		return;
	s2r_rmw(s2r_reg(S2R_PCIE_AXI2AF, 0), AXI2AF_DYN, 0);
	s2r_rmw(r, CLKGEN_RUN, 0);
	s2r_rmw(r, 0, CLKGEN_OFF);
	s2r_poll(r, CLKGEN_BUSY, CLKGEN_BUSY, 1000);
	s2r_rmw(r, CLKGEN_ENABLE, 0);
	if (s2r_poll(r, CLKGEN_BUSY, 0, 1000) & CLKGEN_BUSY)
		s2r_note("PCIe's clock generator");
	s2r_rmw(r, 0, CLKGEN_OFF2);
}

void s2r_pcie_off(void)
{
	/* the parents held on by hand while the ports go down */
	static const u32 hold[][2] = {
		{ PS_APCIE_GP, 0x0000000f }, { PS_APCIE_SYS_GP, WORD_HOLD_SYS },
		{ PS_APCIE_GE, WORD_ON }, { PS_APCIE_SYS_GE, WORD_ON_SYS },
		{ PS_APCIE_PHY_SW, 0x0f00000f },
	};
	/* the storage half too, which genpd left on: children first */
	static const u32 off[][3] = {
		{ PS_APCIE_SYS_GP, WORD_HOLD_SYS, WORD_OFF_SYS },
		{ PS_APCIE_SYS_GE, WORD_HOLD_SYS, WORD_OFF_SYS },
		{ PS_APCIE_SYS_ST, 0x0000000f, 0x00000300 },
		{ PS_APCIE_SYS_ST1, 0x0000000f, 0x00000300 },
		{ PS_ANS, WORD_HOLD_SYS, WORD_OFF_SYS },
		{ PS_APCIE_GP, 0, WORD_OFF },
		{ PS_APCIE_ST, 0, WORD_OFF },
		{ PS_APCIE_GE, 0, WORD_OFF },
	};
	unsigned int i;
	bool parked;

	for (i = 0; i < ARRAY_SIZE(hold); i++) {
		writel(hold[i][1], s2r_word(hold[i][0]));
		s2r_ps_wait(s2r_word(hold[i][0]), PS_ON);
	}
	s2r_gpio_on();
	parked = port_down(1);
	parked &= port_down(0);
	if (parked)
		phy_park();
	if (!s2r_ps_set_off(PS_APCIE_PHY_SW, PHY_SW_HOLD, PHY_SW_OFF))
		s2r_note("APCIE_PHY_SW");
	if (parked)
		clkgen_stop();
	for (i = 0; i < ARRAY_SIZE(off); i++)
		if (!s2r_ps_set_off(off[i][0], off[i][1], off[i][2]))
			s2r_note("a power word of PCIe's");
}

void s2r_pcie_taken(void)
{
	WRITE_ONCE(pcie_gone, true);
}

/*
 * APCIE_PHY_SW, always on for genpd, is the one word of PCIe's that wants the
 * root complex's clocks first. The engine's wake program raises it on its way to
 * the ANS and lowers it again: its way up (0x2a140af60) once more, without its
 * writes to the ANS. The other words' targets follow with everybody's; GE and
 * SYS_GE go off again in apple_s2ram_pcie_auto().
 */
void s2r_pcie_phy_sw_back(void)
{
	static const u32 up[][2] = {
		{ PS_APCIE_GP, WORD_ON }, { PS_APCIE_SYS_GP, WORD_ON_SYS },
		{ PS_APCIE_GE, WORD_ON }, { PS_APCIE_SYS_GE, WORD_ON_SYS },
		{ PS_ANS, WORD_ON_SYS }, { PS_APCIE_ST, WORD_ON },
		{ PS_APCIE_SYS_ST, WORD_ON_SYS }, { PS_APCIE_SYS_ST1, WORD_ON_SYS },
		{ PS_APCIE_PHY_SW, 0x0f00024f },
	};
	void __iomem *phy_sw = s2r_word(PS_APCIE_PHY_SW);
	unsigned int i;

	if ((words_was[WORD_PHY_SW] & PS_TARGET) != PS_ON ||
	    (readl(phy_sw) & (PS_TARGET | PS_ACTUAL)) == (PS_TARGET | PS_ACTUAL))
		return;
	for (i = 0; i < ARRAY_SIZE(up); i++) {
		void __iomem *r = s2r_word(up[i][0]);

		writel(up[i][1], r);
		if (!s2r_ps_wait(r, PS_ON)) {
			pr_err("APCIE_PHY_SW is not on again: +%#lx reads %#010x\n",
			       up[i][0] & GENMASK(23, 0), readl(r));
			return;
		}
		if (up[i][0] == PS_APCIE_SYS_GP) {
			writel(CLKGEN_CFG_UP, s2r_reg(S2R_PCIE_CLKGEN, CLKGEN_CFG));
			writel(CLKGEN_BUSY | CLKGEN_UP, s2r_reg(S2R_PCIE_CLKGEN, CLKGEN));
		}
	}
	s2r_rmw(phy_sw, PS_RESET | PS_AUTO | PS_MIN | GENMASK(12, 8) | PS_TARGET,
		PS_ON | (words_was[WORD_PHY_SW] & PS_AUTO));
}

bool apple_s2ram_pcie_lost(void)
{
	return READ_ONCE(pcie_gone);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_lost);

void apple_s2ram_pcie_back(void)
{
	WRITE_ONCE(pcie_gone, false);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_back);

void apple_s2ram_pcie_note(void)
{
	unsigned int i;

	for (i = 0; i < WORDS; i++)
		words_was[i] = readl(s2r_word(pcie_words[i].word));
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_note);

/*
 * On and held, as ApplePMGR::_setPSLevel has it (rda ApplePMGR_273
 * 0xfffffe0009be3df0): the auto-gating off, the target, the actual state awaited.
 */
static int word_raise(enum pcie_word w)
{
	void __iomem *r = s2r_word(pcie_words[w].word);
	u32 v = readl(r);

	if ((v & (PS_TARGET | PS_ACTUAL)) == (PS_TARGET | PS_ACTUAL) &&
	    !(v & (PS_RESET | PS_AUTO | PS_DEV_DISABLE)))
		return 0;
	writel((v & ~(PS_RESET | PS_AUTO | GENMASK(12, 8))) | PS_ON, r);
	if (s2r_ps_wait(r, PS_ON))
		return 0;
	pr_err("PCIe stays off: %s reads %#010x\n", pcie_words[w].name, readl(r));
	return -EIO;
}

/*
 * macOS starts the clock generator only from its stop or from a loss of power;
 * started as it runs, its busy bit stays set for good. The engine's wake program
 * and s2r_pcie_phy_sw_back() have started it, so it stops first, as macOS stops
 * it: APCIE_PHY_SW off, then _shutdownPciePLLs (0xfffffe0009fa76a0).
 */
static int clkgen_down(void)
{
	void __iomem *r = s2r_reg(S2R_PCIE_CLKGEN, CLKGEN);

	if (!(readl(r) & (CLKGEN_BUSY | CLKGEN_ENABLE)))
		return 0;
	if (!s2r_ps_set_off(PS_APCIE_PHY_SW, PHY_SW_HOLD, PHY_SW_OFF)) {
		pr_err("PCIe stays off: APCIE_PHY_SW does not go off: %#010x\n",
		       readl(s2r_word(PS_APCIE_PHY_SW)));
		return -EIO;
	}
	s2r_rmw(s2r_reg(S2R_PCIE_AXI2AF, 0), AXI2AF_DYN, 0);
	s2r_rmw(r, CLKGEN_MODE, FIELD_PREP(CLKGEN_MODE, CLKGEN_MODE_OFF));
	s2r_rmw(r, 0, CLKGEN_OFF);
	s2r_rmw(r, CLKGEN_ENABLE, 0);
	if (s2r_poll(r, CLKGEN_BUSY, 0, 5000) & CLKGEN_BUSY) {
		pr_err("PCIe stays off: its clock generator does not stop: %#x\n", readl(r));
		return -EIO;
	}
	s2r_rmw(r, 0, CLKGEN_OFF2);
	return 0;
}

/*
 * The first step of _enableRootComplex (rda AppleT6031PCIe_273
 * 0xfffffe0009fa9334): the clock gates, each after its parents. The ANS is only
 * SYS_ST's and SYS_ST1's parent, but genpd has it off until the NVMe driver's
 * resume, and a child raised under it stays busy.
 */
int apple_s2ram_pcie_power(void)
{
	unsigned int w;
	int ret;

	for (w = 0; w < WORD_PHY_SW; w++) {
		ret = word_raise(w);
		if (ret)
			return ret;
	}
	return clkgen_down();
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_power);

int apple_s2ram_pcie_phy_sw(void)
{
	return word_raise(WORD_PHY_SW);
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_phy_sw);

/*
 * The links are up: the words as apple_s2ram_pcie_note() found them. The
 * auto-gating first, then SYS_GE and GE, which rest off and which no driver
 * holds. The storage half was off for the sleep alone: genpd raises it for the
 * NVMe driver, so it stays on, gated as genpd leaves it.
 */
void apple_s2ram_pcie_auto(void)
{
	unsigned int w;

	tr_print();
	for (w = 0; w < WORDS; w++) {
		void __iomem *r = s2r_word(pcie_words[w].word);
		u32 v = readl(r), was = words_was[w];

		if ((v & PS_TARGET) == PS_ON &&
		    ((was & PS_AUTO) || (!(was & PS_TARGET) && w >= WORD_ANS)))
			writel((v & ~GENMASK(12, 8)) | PS_AUTO, r);
	}
	if (!(words_was[WORD_SYS_GE] & PS_TARGET) &&
	    !s2r_ps_set_off(PS_APCIE_SYS_GE, WORD_HOLD_SYS, WORD_OFF_SYS))
		pr_warn("APCIE_SYS_GE stays on after the sleep\n");
	if (!(words_was[WORD_GE] & PS_TARGET) && !s2r_ps_set_off(PS_APCIE_GE, 0, WORD_OFF))
		pr_warn("APCIE_GE stays on after the sleep\n");
}
EXPORT_SYMBOL_GPL(apple_s2ram_pcie_auto);
