// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host bridge driver for Apple system-on-chips.
 *
 * The HW is ECAM compliant, so once the controller is initialized,
 * the driver mostly deals MSI mapping and handling of per-port
 * interrupts (INTx, management and error signals).
 *
 * Initialization requires enabling power and clocks, along with a
 * number of register pokes.
 *
 * Copyright (C) 2021 Alyssa Rosenzweig <alyssa@rosenzweig.io>
 * Copyright (C) 2021 Google LLC
 * Copyright (C) 2021 Corellium LLC
 * Copyright (C) 2021 Mark Kettenis <kettenis@openbsd.org>
 *
 * Author: Alyssa Rosenzweig <alyssa@rosenzweig.io>
 * Author: Marc Zyngier <maz@kernel.org>
 */

#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/iopoll.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqchip/irq-msi-lib.h>
#include <linux/irqdomain.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/msi.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/pci-ecam.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/tunable.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#include "../pci.h"
#include "pci-host-common.h"

static int link_up_timeout = 500;
module_param(link_up_timeout, int, 0644);
MODULE_PARM_DESC(link_up_timeout, "PCIe link training timeout in milliseconds");

/* [tr] a dry run (pm_test) of a suspend to RAM: the ports and their power down as in an entry, then the resume */
static bool s2r_try;
module_param(s2r_try, bool, 0644);
MODULE_PARM_DESC(s2r_try, "[tr] suspend to RAM: the ports, the PHY and their power down in the noirq suspend, once");
/* [tr] a bit for each port: 1 the radios, 2 the SD reader */
static uint s2r_pwren_off;
module_param(s2r_pwren_off, uint, 0644);
MODULE_PARM_DESC(s2r_pwren_off, "[tr] suspend to RAM: these ports' devices without their supply, the ports down before it");

/* T8103 (original M1) and related SoCs */
#define CORE_RC_PHYIF_CTL		0x00024
#define   CORE_RC_PHYIF_CTL_RUN		BIT(0)
#define CORE_RC_PHYIF_STAT		0x00028
#define   CORE_RC_PHYIF_STAT_REFCLK	BIT(4)
#define CORE_RC_CTL			0x00050
#define   CORE_RC_CTL_RUN		BIT(0)
#define CORE_RC_STAT			0x00058
#define   CORE_RC_STAT_READY		BIT(0)
#define CORE_FABRIC_STAT		0x04000
#define   CORE_FABRIC_STAT_MASK		0x001F001F

#define CORE_PHY_DEFAULT_BASE(port)	(0x84000 + 0x4000 * (port))

#define PHY_LANE_CFG			0x00000
#define   PHY_LANE_CFG_REFCLK0REQ	BIT(0)
#define   PHY_LANE_CFG_REFCLK1REQ	BIT(1)
#define   PHY_LANE_CFG_REFCLK0ACK	BIT(2)
#define   PHY_LANE_CFG_REFCLK1ACK	BIT(3)
#define   PHY_LANE_CFG_REFCLKEN		(BIT(9) | BIT(10))
#define   PHY_LANE_CFG_REFCLKCGEN	(BIT(30) | BIT(31))
#define PHY_LANE_CTL			0x00004
#define   PHY_LANE_CTL_CFGACC		BIT(15)

#define PORT_LTSSMCTL			0x00080
#define   PORT_LTSSMCTL_START		BIT(0)
#define PORT_INTSTAT			0x00100
#define   PORT_INT_TUNNEL_ERR		31
#define   PORT_INT_CPL_TIMEOUT		23
#define   PORT_INT_RID2SID_MAPERR	22
#define   PORT_INT_CPL_ABORT		21
#define   PORT_INT_MSI_BAD_DATA		19
#define   PORT_INT_MSI_ERR		18
#define   PORT_INT_REQADDR_GT32		17
#define   PORT_INT_AF_TIMEOUT		15
#define   PORT_INT_LINK_DOWN		14
#define   PORT_INT_LINK_UP		12
#define   PORT_INT_LINK_BWMGMT		11
#define   PORT_INT_PME			8
#define   PORT_INT_AER_MASK		(15 << 4)
#define   PORT_INT_PORT_ERR		4
#define   PORT_INT_INTx(i)		i
#define   PORT_INT_INTx_MASK		15
#define PORT_INTMSK			0x00104
#define PORT_INTMSKSET			0x00108
#define PORT_INTMSKCLR			0x0010c
#define PORT_MSICFG			0x00124
#define   PORT_MSICFG_EN		BIT(0)
#define   PORT_MSICFG_L2MSINUM_SHIFT	4
#define PORT_MSIBASE			0x00128
#define   PORT_MSIBASE_1_SHIFT		16
#define PORT_MSIADDR			0x00168
#define PORT_LINKSTS			0x00208
#define   PORT_LINKSTS_UP		BIT(0)
#define   PORT_LINKSTS_BUSY		BIT(2)
#define PORT_LINKCMDSTS			0x00210
#define PORT_OUTS_NPREQS		0x00284
#define   PORT_OUTS_NPREQS_REQ		BIT(24)
#define   PORT_OUTS_NPREQS_CPL		BIT(16)
#define PORT_RXWR_FIFO			0x00288
#define   PORT_RXWR_FIFO_HDR		GENMASK(15, 10)
#define   PORT_RXWR_FIFO_DATA		GENMASK(9, 0)
#define PORT_RXRD_FIFO			0x0028C
#define   PORT_RXRD_FIFO_REQ		GENMASK(6, 0)
#define PORT_OUTS_CPLS			0x00290
#define   PORT_OUTS_CPLS_SHRD		GENMASK(14, 8)
#define   PORT_OUTS_CPLS_WAIT		GENMASK(6, 0)
#define PORT_APPCLK			0x00800
#define   PORT_APPCLK_EN		BIT(0)
#define   PORT_APPCLK_CGDIS		BIT(8)
#define PORT_STATUS			0x00804
#define   PORT_STATUS_READY		BIT(0)
#define PORT_REFCLK			0x00810
#define   PORT_REFCLK_EN		BIT(0)
#define   PORT_REFCLK_CGDIS		BIT(8)
#define PORT_PERST			0x00814
#define   PORT_PERST_OFF		BIT(0)
#define PORT_RID2SID			0x00828
#define   PORT_RID2SID_VALID		BIT(31)
#define   PORT_RID2SID_SID_SHIFT	16
#define   PORT_RID2SID_BUS_SHIFT	8
#define   PORT_RID2SID_DEV_SHIFT	3
#define   PORT_RID2SID_FUNC_SHIFT	0
#define PORT_OUTS_PREQS_HDR		0x00980
#define   PORT_OUTS_PREQS_HDR_MASK	GENMASK(9, 0)
#define PORT_OUTS_PREQS_DATA		0x00984
#define   PORT_OUTS_PREQS_DATA_MASK	GENMASK(15, 0)
#define PORT_TUNCTRL			0x00988
#define   PORT_TUNCTRL_PERST_ON		BIT(0)
#define   PORT_TUNCTRL_PERST_ACK_REQ	BIT(1)
#define PORT_TUNSTAT			0x0098c
#define   PORT_TUNSTAT_PERST_ON		BIT(0)
#define   PORT_TUNSTAT_PERST_ACK_PEND	BIT(1)
#define PORT_PREFMEM_ENABLE		0x00994

/* T602x (M2-pro and co) */
#define PORT_T602X_MSIADDR	0x016c
#define PORT_T602X_MSIADDR_HI	0x0170
#define PORT_T602X_PERST	0x082c
#define PORT_T602X_RID2SID	0x3000
#define PORT_T602X_MSIMAP	0x3800

/* T6031 (M3 Max): what m1n1 sets up at boot and a resume from a suspend to RAM sets up again */
#define PORT_T6031_NUM_RID2SID	16
#define PORT_T6031_NUM_MSIMAP	256

#define CORE_T6031_LANE_CFG	0x0004
#define CORE_T6031_CTL2		0x0054

#define AXI2AF_BRIDGE		0x0600
#define   AXI2AF_BRIDGE_DYN_EN	BIT(16)

#define CLKGEN_CTL		0x0000
#define   CLKGEN_CTL_MODE	GENMASK(2, 0)
#define   CLKGEN_CTL_RUN	BIT(5)
#define   CLKGEN_CTL_BUSY	BIT(31)
#define CLKGEN_CFG		0x0004
#define   CLKGEN_CFG_EN		BIT(31)

/* the PHY's common block and its control, in the "phy" region */
#define PHY_COMMON		0x4000
#define   PHY_COMMON_MODE	GENMASK(1, 0)
#define   PHY_COMMON_REFPLL_GOOD	BIT(31)
#define PHY_CTL			0x8000	/* bits 0-3 as PHY_LANE_CFG's */
#define   PHY_CTL_RESET		BIT(7)
#define   PHY_CTL_EN		BIT(9)
#define PHY_CTL2		0x8004
#define   PHY_CTL2_IP_CFG	BIT(0)
#define   PHY_CTL2_IP_RUN	BIT(4)
#define PHY_STAT		0x8008
#define   PHY_STAT_PCLK_GOOD	BIT(0)

#define PHY_LANE_CFG_BUF_OFF	BIT(4)

#define INTR2AXI_CTL		0x0080
#define   INTR2AXI_CTL_EN	BIT(0)

/* the root port's own registers: a DesignWare core's, its PCIe capability at 0x70 */
#define RC_LNKCAP		(0x70 + PCI_EXP_LNKCAP)
#define RC_LNKCAP2		(0x70 + PCI_EXP_LNKCAP2)
#define RC_LNKCTL2		(0x70 + PCI_EXP_LNKCTL2)
#define RC_PORT_LINK_CTL	0x0710
#define   RC_PORT_LINK_MODE	GENMASK(21, 16)
#define RC_WIDTH_SPEED		0x080c
#define   RC_LINK_WIDTH		GENMASK(12, 8)
#define   RC_SPEED_CHANGE	BIT(17)
#define RC_GEN3_RELATED		0x0890
#define   RC_RATE_SHADOW_SEL	GENMASK(25, 24)
#define RC_MISC_CTL1		0x08bc
#define   RC_DBI_RO_WR_EN	BIT(0)

#define PORT_MSIMAP_ENABLE	BIT(31)
#define PORT_MSIMAP_TARGET	GENMASK(7, 0)

/*
 * The doorbell address is set to 0xfffff000, which by convention
 * matches what MacOS does, and it is possible to use any other
 * address (in the bottom 4GB, as the base register is only 32bit).
 * However, it has to be excluded from the IOVA range, and the DART
 * driver has to know about it.
 */
#define DOORBELL_ADDR		CONFIG_PCIE_APPLE_MSI_DOORBELL_ADDR

struct hw_info {
	u32 phy_lane_ctl;
	u32 port_msiaddr;
	u32 port_msiaddr_hi;
	u32 port_refclk;
	u32 port_perst;
	u32 port_rid2sid;
	u32 port_msimap;
	u32 max_rid2sid;
};

static const struct hw_info t8103_hw = {
	.phy_lane_ctl		= PHY_LANE_CTL,
	.port_msiaddr		= PORT_MSIADDR,
	.port_msiaddr_hi	= 0,
	.port_refclk		= PORT_REFCLK,
	.port_perst		= PORT_PERST,
	.port_rid2sid		= PORT_RID2SID,
	.port_msimap		= 0,
	.max_rid2sid		= 64,
};

static const struct hw_info t602x_hw = {
	.phy_lane_ctl		= 0,
	.port_msiaddr		= PORT_T602X_MSIADDR,
	.port_msiaddr_hi	= PORT_T602X_MSIADDR_HI,
	.port_refclk		= 0,
	.port_perst		= PORT_T602X_PERST,
	.port_rid2sid		= PORT_T602X_RID2SID,
	.port_msimap		= PORT_T602X_MSIMAP,
	/* 16 on t602x, guess for autodetect on future HW */
	.max_rid2sid		= 512,
};

/*
 * The bootloader's tunables: iBoot and m1n1 have applied them at boot, and a
 * resume that finds the hardware without power applies them again. Each set of
 * the root complex goes with a block of its own.
 */
enum apple_pcie_rc_set {
	RC_SET_AXI2AF_GE,
	RC_SET_AXI2AF_GP,
	RC_SET_CIO3PLL,
	RC_SET_CLKGEN,
	RC_SET_COMMON,
	RC_SET_PHY,
	RC_SET_PHY_PLL,
	RC_SET_PHY_AUSPMA,
	RC_NUM_SETS,
};

static const struct {
	const char		*prop;
	const char		*reg;
} apple_pcie_rc_sets[RC_NUM_SETS] = {
	[RC_SET_AXI2AF_GE]	= { "apple,tunable-axi2af-ge",	"axi2af-ge" },
	[RC_SET_AXI2AF_GP]	= { "apple,tunable-axi2af-gp",	"axi2af-gp" },
	[RC_SET_CIO3PLL]	= { "apple,tunable-cio3pll",	"cio3pll" },
	[RC_SET_CLKGEN]		= { "apple,tunable-clkgen",	"clkgen" },
	[RC_SET_COMMON]		= { "apple,tunable-common",	"rc" },
	[RC_SET_PHY]		= { "apple,tunable-phy",	"phy" },
	[RC_SET_PHY_PLL]	= { "apple,tunable-phy-pll",	"phy-ip" },
	[RC_SET_PHY_AUSPMA]	= { "apple,tunable-phy-auspma",	"phy-ip" },
};

enum apple_pcie_port_set {
	PORT_SET_CONFIG,
	PORT_SET_RC,
	PORT_SET_RC_GEN3,
	PORT_SET_RC_GEN4,
	PORT_NUM_SETS,
};

static const char * const apple_pcie_port_sets[PORT_NUM_SETS] = {
	[PORT_SET_CONFIG]	= "apple,tunable-config",
	[PORT_SET_RC]		= "apple,tunable-rc",
	[PORT_SET_RC_GEN3]	= "apple,tunable-rc-gen3",
	[PORT_SET_RC_GEN4]	= "apple,tunable-rc-gen4",
};

struct apple_pcie_set {
	void __iomem		*regs;
	struct apple_tunable	*tunable;
};

struct apple_pcie {
	struct mutex		lock;
	struct device		*dev;
	void __iomem            *base;
	const struct hw_info	*hw;
	unsigned long		*bitmap;
	struct list_head	ports;
	struct completion	event;
	struct irq_fwspec	fwspec;
	u32			nvecs;
	/* for a resume after a loss of power */
	bool			can_restore;
	struct apple_pcie_set	sets[RC_NUM_SETS];
	struct work_struct	rescan;
};

#define MAX_AUX_PERST 3

struct apple_pcie_port {
	raw_spinlock_t		lock;
	struct apple_pcie	*pcie;
	struct device_node	*np;
	void __iomem		*base;
	void __iomem		*phy;
	struct irq_domain	*domain;
	struct list_head	entry;
	unsigned long		*sid_map;
	int			sid_map_sz;
	int			idx;
	unsigned int		irq;
	unsigned int		pme_irq;
	struct gpio_desc	*reset[1 + MAX_AUX_PERST];
	/* for a resume after a loss of power */
	bool			irq_dropped;
	struct apple_pcie_set	sets[PORT_NUM_SETS];
	void __iomem		*rc;
	void __iomem		*intr2axi;
	u32			*rid2sid;
	u32			intmsk;
	u32			lnkcap, lnkcap2, link_ctl, width_speed;
	u16			lnkctl2;
	struct gpio_desc	*pwren;
	bool			pwren_off;
};

static void rmw_set(u32 set, void __iomem *addr)
{
	writel_relaxed(readl_relaxed(addr) | set, addr);
}

static void rmw_clear(u32 clr, void __iomem *addr)
{
	writel_relaxed(readl_relaxed(addr) & ~clr, addr);
}

static void apple_msi_compose_msg(struct irq_data *data, struct msi_msg *msg)
{
	msg->address_hi = upper_32_bits(DOORBELL_ADDR);
	msg->address_lo = lower_32_bits(DOORBELL_ADDR);
	msg->data = data->hwirq;
}

static struct irq_chip apple_msi_bottom_chip = {
	.name			= "MSI",
	.irq_mask		= irq_chip_mask_parent,
	.irq_unmask		= irq_chip_unmask_parent,
	.irq_eoi		= irq_chip_eoi_parent,
	.irq_set_affinity	= irq_chip_set_affinity_parent,
	.irq_set_type		= irq_chip_set_type_parent,
	.irq_compose_msi_msg	= apple_msi_compose_msg,
};

static int apple_msi_domain_alloc(struct irq_domain *domain, unsigned int virq,
				  unsigned int nr_irqs, void *args)
{
	struct apple_pcie *pcie = domain->host_data;
	struct irq_fwspec fwspec = pcie->fwspec;
	unsigned int i;
	int ret, hwirq;

	mutex_lock(&pcie->lock);

	hwirq = bitmap_find_free_region(pcie->bitmap, pcie->nvecs,
					order_base_2(nr_irqs));

	mutex_unlock(&pcie->lock);

	if (hwirq < 0)
		return -ENOSPC;

	fwspec.param[fwspec.param_count - 2] += hwirq;

	ret = irq_domain_alloc_irqs_parent(domain, virq, nr_irqs, &fwspec);
	if (ret)
		return ret;

	for (i = 0; i < nr_irqs; i++) {
		irq_domain_set_hwirq_and_chip(domain, virq + i, hwirq + i,
					      &apple_msi_bottom_chip, pcie);
	}

	return 0;
}

static void apple_msi_domain_free(struct irq_domain *domain, unsigned int virq,
				  unsigned int nr_irqs)
{
	struct irq_data *d = irq_domain_get_irq_data(domain, virq);
	struct apple_pcie *pcie = domain->host_data;

	mutex_lock(&pcie->lock);

	bitmap_release_region(pcie->bitmap, d->hwirq, order_base_2(nr_irqs));

	mutex_unlock(&pcie->lock);
}

static const struct irq_domain_ops apple_msi_domain_ops = {
	.alloc	= apple_msi_domain_alloc,
	.free	= apple_msi_domain_free,
};

static void apple_port_irq_mask(struct irq_data *data)
{
	struct apple_pcie_port *port = irq_data_get_irq_chip_data(data);

	guard(raw_spinlock_irqsave)(&port->lock);
	rmw_set(BIT(data->hwirq), port->base + PORT_INTMSK);
}

static void apple_port_irq_unmask(struct irq_data *data)
{
	struct apple_pcie_port *port = irq_data_get_irq_chip_data(data);

	guard(raw_spinlock_irqsave)(&port->lock);
	rmw_clear(BIT(data->hwirq), port->base + PORT_INTMSK);
}

static bool hwirq_is_intx(unsigned int hwirq)
{
	return BIT(hwirq) & PORT_INT_INTx_MASK;
}

static void apple_port_irq_ack(struct irq_data *data)
{
	struct apple_pcie_port *port = irq_data_get_irq_chip_data(data);

	if (!hwirq_is_intx(data->hwirq))
		writel_relaxed(BIT(data->hwirq), port->base + PORT_INTSTAT);
}

static int apple_port_irq_set_type(struct irq_data *data, unsigned int type)
{
	/*
	 * It doesn't seem that there is any way to configure the
	 * trigger, so assume INTx have to be level (as per the spec),
	 * and the rest is edge (which looks likely).
	 */
	if (hwirq_is_intx(data->hwirq) ^ !!(type & IRQ_TYPE_LEVEL_MASK))
		return -EINVAL;

	irqd_set_trigger_type(data, type);
	return 0;
}

static struct irq_chip apple_port_irqchip = {
	.name		= "PCIe",
	.irq_ack	= apple_port_irq_ack,
	.irq_mask	= apple_port_irq_mask,
	.irq_unmask	= apple_port_irq_unmask,
	.irq_set_type	= apple_port_irq_set_type,
	/*
	 * The port's AIC interrupt is chained, so it stays enabled through
	 * s2idle, and an unmasked port interrupt reaches it: nothing to set
	 * for a wakeup.
	 */
	.flags		= IRQCHIP_SKIP_SET_WAKE,
};

static int apple_port_irq_domain_alloc(struct irq_domain *domain,
				       unsigned int virq, unsigned int nr_irqs,
				       void *args)
{
	struct apple_pcie_port *port = domain->host_data;
	struct irq_fwspec *fwspec = args;
	int i;

	for (i = 0; i < nr_irqs; i++) {
		irq_flow_handler_t flow = handle_edge_irq;
		unsigned int type = IRQ_TYPE_EDGE_RISING;

		if (hwirq_is_intx(fwspec->param[0] + i)) {
			flow = handle_level_irq;
			type = IRQ_TYPE_LEVEL_HIGH;
		}

		irq_domain_set_info(domain, virq + i, fwspec->param[0] + i,
				    &apple_port_irqchip, port, flow,
				    NULL, NULL);

		irq_set_irq_type(virq + i, type);
	}

	return 0;
}

static void apple_port_irq_domain_free(struct irq_domain *domain,
				       unsigned int virq, unsigned int nr_irqs)
{
	int i;

	for (i = 0; i < nr_irqs; i++) {
		struct irq_data *d = irq_domain_get_irq_data(domain, virq + i);

		irq_set_handler(virq + i, NULL);
		irq_domain_reset_irq_data(d);
	}
}

static const struct irq_domain_ops apple_port_irq_domain_ops = {
	.translate	= irq_domain_translate_onecell,
	.alloc		= apple_port_irq_domain_alloc,
	.free		= apple_port_irq_domain_free,
};

static void apple_port_irq_handler(struct irq_desc *desc)
{
	struct apple_pcie_port *port = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned long stat;
	int i;

	/*
	 * the port is dead: the AIC masked the line as it was read, and with
	 * no end of interrupt it stays masked, until apple_pcie_resume_noirq()
	 */
	scoped_guard(raw_spinlock_irqsave, &port->lock) {
		if (apple_s2ram_pcie_lost()) {
			port->irq_dropped = true;
			return;
		}
	}

	chained_irq_enter(chip, desc);

	stat = readl_relaxed(port->base + PORT_INTSTAT);

	for_each_set_bit(i, &stat, 32)
		generic_handle_domain_irq(port->domain, i);

	chained_irq_exit(chip, desc);
}

static void apple_pcie_port_disable_irqs(struct apple_pcie_port *port)
{
	writel_relaxed(~0, port->base + PORT_INTMSK);
	writel_relaxed(~0, port->base + PORT_INTSTAT);
	writel_relaxed(~0, port->base + PORT_LINKCMDSTS);
}

static void apple_pcie_port_enable_msi(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	u32 val = 0;

	/* Configure MSI base address */
	BUILD_BUG_ON(upper_32_bits(DOORBELL_ADDR));
	writel_relaxed(lower_32_bits(DOORBELL_ADDR),
		       port->base + pcie->hw->port_msiaddr);
	if (pcie->hw->port_msiaddr_hi)
		writel_relaxed(0, port->base + pcie->hw->port_msiaddr_hi);

	/* Enable MSIs, shared between all ports */
	if (pcie->hw->port_msimap) {
		for (int i = 0; i < pcie->nvecs; i++)
			writel_relaxed(FIELD_PREP(PORT_MSIMAP_TARGET, i) |
				       PORT_MSIMAP_ENABLE,
				       port->base + pcie->hw->port_msimap + 4 * i);
	} else {
		writel_relaxed(0, port->base + PORT_MSIBASE);
		val = ilog2(pcie->nvecs) << PORT_MSICFG_L2MSINUM_SHIFT;
	}

	writel_relaxed(val | PORT_MSICFG_EN, port->base + PORT_MSICFG);
}

static int apple_pcie_port_setup_irq(struct apple_pcie_port *port)
{
	struct fwnode_handle *fwnode = &port->np->fwnode;
	unsigned int irq;

	/* FIXME: consider moving each interrupt under each port */
	irq = irq_of_parse_and_map(to_of_node(dev_fwnode(port->pcie->dev)),
				   port->idx);
	if (!irq)
		return -ENXIO;

	port->domain = irq_domain_create_linear(fwnode, 32,
						&apple_port_irq_domain_ops,
						port);
	if (!port->domain)
		return -ENOMEM;

	port->irq = irq;
	apple_pcie_port_disable_irqs(port);
	irq_set_chained_handler_and_data(irq, apple_port_irq_handler, port);
	apple_pcie_port_enable_msi(port);
	return 0;
}

static irqreturn_t apple_pcie_port_irq(int irq, void *data)
{
	struct apple_pcie_port *port = data;
	unsigned int hwirq = irq_domain_get_irq_data(port->domain, irq)->hwirq;

	switch (hwirq) {
	case PORT_INT_LINK_UP:
		dev_info_ratelimited(port->pcie->dev, "Link up on %pOF\n",
				     port->np);
		complete_all(&port->pcie->event);
		break;
	case PORT_INT_LINK_DOWN:
		dev_info_ratelimited(port->pcie->dev, "Link down on %pOF\n",
				     port->np);
		break;
	default:
		return IRQ_NONE;
	}

	return IRQ_HANDLED;
}

static int apple_pcie_port_register_irqs(struct apple_pcie_port *port)
{
	static struct {
		unsigned int	hwirq;
		const char	*name;
	} port_irqs[] = {
		{ PORT_INT_LINK_UP,	"Link up",	},
		{ PORT_INT_LINK_DOWN,	"Link down",	},
	};
	struct irq_fwspec pme_fwspec = {
		.fwnode		= &port->np->fwnode,
		.param_count	= 1,
		.param		= {
			[0]	= PORT_INT_PME,
		},
	};
	int i, virq;

	for (i = 0; i < ARRAY_SIZE(port_irqs); i++) {
		struct irq_fwspec fwspec = {
			.fwnode		= &port->np->fwnode,
			.param_count	= 1,
			.param		= {
				[0]	= port_irqs[i].hwirq,
			},
		};
		unsigned int irq;
		int ret;

		irq = irq_domain_alloc_irqs(port->domain, 1, NUMA_NO_NODE,
					    &fwspec);
		if (WARN_ON(!irq))
			continue;

		ret = request_irq(irq, apple_pcie_port_irq, 0,
				  port_irqs[i].name, port);
		WARN_ON(ret);
	}

	/* The root port's own interrupt, which portdrv requests */
	virq = irq_domain_alloc_irqs(port->domain, 1, NUMA_NO_NODE, &pme_fwspec);
	if (!WARN_ON(virq <= 0))
		port->pme_irq = virq;

	return 0;
}

static int apple_pcie_setup_refclk(struct apple_pcie *pcie,
				   struct apple_pcie_port *port)
{
	u32 stat;
	int res;

	if (pcie->hw->phy_lane_ctl)
		rmw_set(PHY_LANE_CTL_CFGACC, port->phy + pcie->hw->phy_lane_ctl);

	rmw_set(PHY_LANE_CFG_REFCLK0REQ, port->phy + PHY_LANE_CFG);

	res = readl_relaxed_poll_timeout(port->phy + PHY_LANE_CFG,
					 stat, stat & PHY_LANE_CFG_REFCLK0ACK,
					 100, 50000);
	if (res < 0)
		return res;

	rmw_set(PHY_LANE_CFG_REFCLK1REQ, port->phy + PHY_LANE_CFG);
	res = readl_relaxed_poll_timeout(port->phy + PHY_LANE_CFG,
					 stat, stat & PHY_LANE_CFG_REFCLK1ACK,
					 100, 50000);

	if (res < 0)
		return res;

	if (pcie->hw->phy_lane_ctl)
		rmw_clear(PHY_LANE_CTL_CFGACC, port->phy + pcie->hw->phy_lane_ctl);

	rmw_set(PHY_LANE_CFG_REFCLKEN, port->phy + PHY_LANE_CFG);

	if (pcie->hw->port_refclk)
		rmw_set(PORT_REFCLK_EN, port->base + pcie->hw->port_refclk);

	return 0;
}

static void __iomem *port_rid2sid_addr(struct apple_pcie_port *port, int idx)
{
	return port->base + port->pcie->hw->port_rid2sid + 4 * idx;
}

static u32 apple_pcie_rid2sid_write(struct apple_pcie_port *port,
				    int idx, u32 val)
{
	writel_relaxed(val, port_rid2sid_addr(port, idx));
	/* Read back to ensure completion of the write */
	return readl_relaxed(port_rid2sid_addr(port, idx));
}

static int apple_pcie_setup_link(struct apple_pcie *pcie,
				 struct apple_pcie_port *port,
				 struct device_node *np)
{
	struct gpio_desc *aux_reset[MAX_AUX_PERST] = { NULL };
	u32 num_aux_resets = 0;
	struct gpio_desc *reset, *pwren = NULL;
	u32 stat;
	int ret;

	/*
	 * Assert PERST# and configure the pin as output.
	 * The Aquantia AQC113 10GB nic used desktop macs is sensitive to
	 * deasserting it without prior clock setup.
	 * Observed on M1 Max/Ultra Mac Studios under m1n1's hypervisor.
	 */
	reset = devm_fwnode_gpiod_get(pcie->dev, of_fwnode_handle(np), "reset",
				      GPIOD_OUT_HIGH, "PERST#");
	if (IS_ERR(reset))
		return PTR_ERR(reset);
	// HACK: use additional "reset-gpios" until pci-pwrctrl gains PERST# support.
	for (u32 idx = 0; idx < MAX_AUX_PERST; idx++) {
		aux_reset[idx] = devm_fwnode_gpiod_get_index(pcie->dev,
							     of_fwnode_handle(np),
							     "reset", idx + 1,
							     GPIOD_OUT_HIGH,
							     "PERST#");
		if (IS_ERR(aux_reset[idx])) {
			if (PTR_ERR(aux_reset[idx]) == -ENOENT)
				break;
			else
				return PTR_ERR(aux_reset[idx]);
		}
		num_aux_resets++;
	}
	dev_info(pcie->dev, "Using %u auxiliary PERST#\n", num_aux_resets);
	port->reset[0] = reset;
	for (u32 idx = 0; idx < num_aux_resets; idx++)
		port->reset[1 + idx] = aux_reset[idx];

	pwren = devm_fwnode_gpiod_get(pcie->dev, of_fwnode_handle(np), "pwren",
					    GPIOD_ASIS, "PWREN");
	if (IS_ERR(pwren)) {
		if (PTR_ERR(pwren) == -ENOENT)
			pwren = NULL;
		else
			return PTR_ERR(pwren);
	}

	port->pwren = pwren;

	rmw_set(PORT_APPCLK_EN, port->base + PORT_APPCLK);

	/* Assert PERST# before setting up the clock */
	gpiod_set_value_cansleep(reset, 1);
	for (u32 idx = 0; idx < num_aux_resets; idx++)
		gpiod_set_value_cansleep(aux_reset[idx], 1);

	/* Power on the device if required */
	gpiod_set_value_cansleep(pwren, 1);

	ret = apple_pcie_setup_refclk(pcie, port);
	if (ret < 0)
		return ret;

	/*
	 * The minimal Tperst-clk value is 100us (PCIe CEM r5.0, 2.9.2)
	 * If powering up, the minimal Tpvperl is 100ms
	 */
	if (pwren)
		msleep(100);
	else
		usleep_range(100, 200);

	/* Deassert PERST# */
	rmw_set(PORT_PERST_OFF, port->base + pcie->hw->port_perst);
	gpiod_set_value_cansleep(reset, 0);
	for (u32 idx = 0; idx < num_aux_resets; idx++)
		gpiod_set_value_cansleep(aux_reset[idx], 0);

	/* Wait for 100ms after PERST# deassertion (PCIe r5.0, 6.6.1) */
	msleep(100);

	ret = readl_relaxed_poll_timeout(port->base + PORT_STATUS, stat,
					 stat & PORT_STATUS_READY, 100, 250000);
	if (ret < 0) {
		dev_err(pcie->dev, "port %pOF ready wait timeout\n", np);
		return ret;
	}

	return 0;
}

static int apple_pcie_setup_port(struct apple_pcie *pcie,
				 struct device_node *np)
{
	struct platform_device *platform = to_platform_device(pcie->dev);
	struct apple_pcie_port *port;
	struct resource *res;
	char name[16];
	u32 link_stat, idx;
	int ret, i;

	port = devm_kzalloc(pcie->dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	port->sid_map = devm_bitmap_zalloc(pcie->dev, pcie->hw->max_rid2sid, GFP_KERNEL);
	if (!port->sid_map)
		return -ENOMEM;

	ret = of_property_read_u32_index(np, "reg", 0, &idx);
	if (ret)
		return ret;

	/* Use the first reg entry to work out the port index */
	port->idx = idx >> 11;
	port->pcie = pcie;
	port->np = np;

	raw_spin_lock_init(&port->lock);

	snprintf(name, sizeof(name), "port%d", port->idx);
	res = platform_get_resource_byname(platform, IORESOURCE_MEM, name);
	if (!res)
		res = platform_get_resource(platform, IORESOURCE_MEM, port->idx + 2);

	port->base = devm_ioremap_resource(&platform->dev, res);
	if (IS_ERR(port->base))
		return PTR_ERR(port->base);

	snprintf(name, sizeof(name), "phy%d", port->idx);
	res = platform_get_resource_byname(platform, IORESOURCE_MEM, name);
	if (res)
		port->phy = devm_ioremap_resource(&platform->dev, res);
	else
		port->phy = pcie->base + CORE_PHY_DEFAULT_BASE(port->idx);

	/* link might be already brought up by u-boot, skip setup then */
	link_stat = readl_relaxed(port->base + PORT_LINKSTS);
	if (!(link_stat & PORT_LINKSTS_UP)) {
		ret = apple_pcie_setup_link(pcie, port, np);
		if (ret)
			return ret;
	}

	if (pcie->hw->port_refclk)
		rmw_clear(PORT_REFCLK_CGDIS, port->base + pcie->hw->port_refclk);
	else
		rmw_set(PHY_LANE_CFG_REFCLKCGEN, port->phy + PHY_LANE_CFG);

	rmw_clear(PORT_APPCLK_CGDIS, port->base + PORT_APPCLK);

	ret = apple_pcie_port_setup_irq(port);
	if (ret)
		return ret;

	/* Reset all RID/SID mappings, and check for RAZ/WI registers */
	for (i = 0; i < pcie->hw->max_rid2sid; i++) {
		if (apple_pcie_rid2sid_write(port, i, 0xbad1d) != 0xbad1d)
			break;
		apple_pcie_rid2sid_write(port, i, 0);
	}

	dev_dbg(pcie->dev, "%pOF: %d RID/SID mapping entries\n", np, i);

	port->sid_map_sz = i;

	list_add_tail(&port->entry, &pcie->ports);
	init_completion(&pcie->event);

	/* In the success path, we keep a reference to np around */
	of_node_get(np);

	ret = apple_pcie_port_register_irqs(port);
	WARN_ON(ret);

	link_stat = readl_relaxed(port->base + PORT_LINKSTS);
	if (!(link_stat & PORT_LINKSTS_UP)) {
		unsigned long timeout, left;
		/* start link training */
		writel_relaxed(PORT_LTSSMCTL_START, port->base + PORT_LTSSMCTL);

		timeout = link_up_timeout * HZ / 1000;
		left = wait_for_completion_timeout(&pcie->event, timeout);
		if (!left)
			dev_warn(pcie->dev, "%pOF link didn't come up\n", np);
		else
			dev_info(pcie->dev, "%pOF link up after %ldms\n", np,
				 (timeout - left) * 1000 / HZ);

	}

	return 0;
}

static const struct msi_parent_ops apple_msi_parent_ops = {
	.supported_flags	= (MSI_GENERIC_FLAGS_MASK	|
				   MSI_FLAG_PCI_MSIX		|
				   MSI_FLAG_MULTI_PCI_MSI),
	.required_flags		= (MSI_FLAG_USE_DEF_DOM_OPS	|
				   MSI_FLAG_USE_DEF_CHIP_OPS	|
				   MSI_FLAG_PCI_MSI_MASK_PARENT),
	.chip_flags		= MSI_CHIP_FLAG_SET_EOI,
	.bus_select_token	= DOMAIN_BUS_PCI_MSI,
	.init_dev_msi_info	= msi_lib_init_dev_msi_info,
};

/* AIC2 has no affinity: the hardware hands an interrupt to any core that takes IRQs */
static const struct msi_parent_ops apple_msi_parent_ops_no_affinity = {
	.supported_flags	= (MSI_GENERIC_FLAGS_MASK	|
				   MSI_FLAG_PCI_MSIX		|
				   MSI_FLAG_MULTI_PCI_MSI),
	.required_flags		= (MSI_FLAG_USE_DEF_DOM_OPS	|
				   MSI_FLAG_USE_DEF_CHIP_OPS	|
				   MSI_FLAG_PCI_MSI_MASK_PARENT	|
				   MSI_FLAG_NO_AFFINITY),
	.chip_flags		= MSI_CHIP_FLAG_SET_EOI,
	.bus_select_token	= DOMAIN_BUS_PCI_MSI,
	.init_dev_msi_info	= msi_lib_init_dev_msi_info,
};

static int apple_msi_init(struct apple_pcie *pcie)
{
	struct fwnode_handle *fwnode = dev_fwnode(pcie->dev);
	struct irq_domain_info info = {
		.fwnode		= fwnode,
		.ops		= &apple_msi_domain_ops,
		.size		= pcie->nvecs,
		.host_data	= pcie,
	};
	struct of_phandle_args args = {};
	int ret;

	ret = of_parse_phandle_with_args(to_of_node(fwnode), "msi-ranges",
					 "#interrupt-cells", 0, &args);
	if (ret)
		return ret;

	ret = of_property_read_u32_index(to_of_node(fwnode), "msi-ranges",
					 args.args_count + 1, &pcie->nvecs);
	if (ret)
		return ret;

	of_phandle_args_to_fwspec(args.np, args.args, args.args_count,
				  &pcie->fwspec);

	pcie->bitmap = devm_bitmap_zalloc(pcie->dev, pcie->nvecs, GFP_KERNEL);
	if (!pcie->bitmap)
		return -ENOMEM;

	info.parent = irq_find_matching_fwspec(&pcie->fwspec, DOMAIN_BUS_WIRED);
	if (!info.parent) {
		dev_err(pcie->dev, "failed to find parent domain\n");
		return -ENXIO;
	}

	/*
	 * Only the first AIC routes an interrupt to a CPU. Under the others the MSIs offer no
	 * affinity, rather than fail each change with -ENOSYS (logged at every CPU's offline).
	 */
	if (!msi_create_parent_irq_domain(&info, of_device_is_compatible(args.np, "apple,aic") ?
					  &apple_msi_parent_ops :
					  &apple_msi_parent_ops_no_affinity)) {
		dev_err(pcie->dev, "failed to create IRQ domain\n");
		return -ENOMEM;
	}
	return 0;
}

static struct apple_pcie *apple_pcie_lookup(struct device *dev)
{
	return pci_host_bridge_priv(dev_get_drvdata(dev));
}

static struct apple_pcie_port *apple_pcie_get_port(struct pci_dev *pdev)
{
	struct pci_config_window *cfg = pdev->sysdata;
	struct apple_pcie *pcie;
	struct pci_dev *port_pdev;
	struct apple_pcie_port *port;

	pcie = apple_pcie_lookup(cfg->parent);
	if (WARN_ON(!pcie))
		return NULL;

	/* Find the root port this device is on */
	port_pdev = pcie_find_root_port(pdev);

	/* If finding the port itself, nothing to do */
	if (WARN_ON(!port_pdev) || pdev == port_pdev)
		return NULL;

	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->idx == PCI_SLOT(port_pdev->devfn))
			return port;
	}

	return NULL;
}

/*
 * The link power states macOS sets from the ADT (IOPCIFamily: "pci-max-latency"
 * into the LTR capability, then L1 and its substates from "pci-aspm-default"
 * and "pci-l1pm-control"), carried in the device's DT node. Without the LTR
 * limits the device reports no latency tolerance and the link never enters
 * L1.2. Linux computes the L1.2 timings itself.
 */
static void apple_pcie_link_pm(struct pci_dev *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	u32 lat[2];
	int ltr;

	if (!np)
		return;

	ltr = pci_find_ext_capability(pdev, PCI_EXT_CAP_ID_LTR);
	if (ltr && !of_property_read_u32_array(np, "apple,ltr-max-latency", lat, 2)) {
		pci_write_config_word(pdev, ltr + PCI_LTR_MAX_SNOOP_LAT, lat[0]);
		pci_write_config_word(pdev, ltr + PCI_LTR_MAX_NOSNOOP_LAT, lat[1]);
	}

	if (of_property_read_bool(np, "apple,aspm-l1ss"))
		pci_enable_link_state(pdev, PCIE_LINK_STATE_L1 |
					    PCIE_LINK_STATE_L1_1 |
					    PCIE_LINK_STATE_L1_2 |
					    PCIE_LINK_STATE_L1_1_PCIPM |
					    PCIE_LINK_STATE_L1_2_PCIPM);
}

/*
 * A root port signals its own events (PME, AER, link bandwidth) on its port's
 * interrupt, not by MSI: macOS gives the bridge one vector of the port
 * interrupt, not an MSI (AppleEmbeddedPCIEPort::getInterruptType and
 * handleVector), and a PME latched with PMEIntEna set raised no MSI. So the
 * root port has no MSI, and its INTx, which portdrv's services share, is the
 * port's PME interrupt.
 */
static void apple_pcie_root_port_irq(struct pci_dev *pdev)
{
	struct pci_config_window *cfg = pdev->sysdata;
	struct apple_pcie *pcie = apple_pcie_lookup(cfg->parent);
	struct apple_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, entry) {
		if (port->idx != PCI_SLOT(pdev->devfn) || !port->pme_irq)
			continue;

		pdev->no_msi = 1;
		pdev->irq = port->pme_irq;
		return;
	}
}

static int apple_pcie_enable_device(struct pci_host_bridge *bridge, struct pci_dev *pdev)
{
	u32 sid, rid = pci_dev_id(pdev);
	struct apple_pcie_port *port;
	struct of_phandle_args iommu_spec = {};
	int idx, err;

	if (pci_pcie_type(pdev) == PCI_EXP_TYPE_ROOT_PORT) {
		apple_pcie_root_port_irq(pdev);
		return 0;
	}

	port = apple_pcie_get_port(pdev);
	if (!port)
		return 0;

	dev_dbg(&pdev->dev, "added to bus %s, index %d\n",
		pci_name(pdev->bus->self), port->idx);

	err = of_map_iommu_id(port->pcie->dev->of_node, rid, &iommu_spec);
	if (err)
		return err;

	of_node_put(iommu_spec.np);
	sid = iommu_spec.args[0];
	mutex_lock(&port->pcie->lock);

	idx = bitmap_find_free_region(port->sid_map, port->sid_map_sz, 0);
	if (idx >= 0) {
		apple_pcie_rid2sid_write(port, idx,
					 PORT_RID2SID_VALID |
					 (sid << PORT_RID2SID_SID_SHIFT) | rid);

		dev_dbg(&pdev->dev, "mapping RID%x to SID%x (index %d)\n",
			rid, sid, idx);
	}

	mutex_unlock(&port->pcie->lock);

	if (idx < 0)
		return -ENOSPC;

	apple_pcie_link_pm(pdev);

	return 0;
}

static void apple_pcie_disable_device(struct pci_host_bridge *bridge, struct pci_dev *pdev)
{
	struct apple_pcie_port *port;
	u32 rid = pci_dev_id(pdev);
	int idx;

	port = apple_pcie_get_port(pdev);
	if (!port)
		return;

	mutex_lock(&port->pcie->lock);

	for_each_set_bit(idx, port->sid_map, port->sid_map_sz) {
		u32 val;

		val = readl_relaxed(port_rid2sid_addr(port, idx));
		if ((val & 0xffff) == rid) {
			apple_pcie_rid2sid_write(port, idx, 0);
			bitmap_release_region(port->sid_map, idx, 0);
			dev_dbg(&pdev->dev, "Released %x (%d)\n", val, idx);
			break;
		}
	}

	mutex_unlock(&port->pcie->lock);
}

/* [tr] the words of a set that do not read as the table has them, the first of them */
static void apple_pcie_set_look(struct apple_pcie *pcie, const char *when, const char *name, struct apple_pcie_set *set)
{
	struct apple_tunable *t = set->tunable;
	u32 off = 0, reads = 0, want = 0;
	unsigned int n = 0, top = 0;

	for (size_t i = 0; i < t->sz; i++) {
		u32 v = readl(set->regs + t->values[i].offset);

		if ((v & t->values[i].mask) == t->values[i].value)
			continue;
		n++;
		/* the AXI2AF's flow control words: +0x200 reads its bit 31 as 0, the rest as the table (#1051) */
		if (((v & t->values[i].mask) ^ t->values[i].value) == BIT(31)) {
			top++;
			continue;
		}
		if (n - top == 1) {
			off = t->values[i].offset;
			reads = v & t->values[i].mask;
			want = t->values[i].value;
		}
	}
	if (n)
		dev_info(pcie->dev, "[tr] %s: %s: %u of %zu words differ, %u in bit 31 alone, the first other +%#x: %#x, table %#x\n",
			 when, name, n, t->sz, top, off, reads, want);
	else
		dev_info(pcie->dev, "[tr] %s: %s: all %zu words as the table\n", when, name, t->sz);
}

static void apple_pcie_unmap(void *regs)
{
	iounmap(regs);
}

/* no exclusive request: the ADT's clock generator holds the CIO3PLL's registers, and two sets go to the PHY's IP */
static void __iomem *apple_pcie_map(struct apple_pcie *pcie, const char *name, struct resource *res)
{
	struct device_node *np = pcie->dev->of_node;
	int idx = of_property_match_string(np, "reg-names", name);
	void __iomem *regs;
	int ret;

	if (idx < 0)
		return IOMEM_ERR_PTR(idx);
	ret = of_address_to_resource(np, idx, res);
	if (ret)
		return IOMEM_ERR_PTR(ret);
	regs = of_iomap(np, idx);
	if (!regs)
		return IOMEM_ERR_PTR(-ENOMEM);
	ret = devm_add_action_or_reset(pcie->dev, apple_pcie_unmap, regs);
	return ret ? IOMEM_ERR_PTR(ret) : regs;
}

static int apple_pcie_port_restore_init(struct apple_pcie_port *port, struct pci_config_window *cfg)
{
	struct apple_pcie *pcie = port->pcie;
	struct resource res, *base;
	char name[16];

	port->rc = cfg->win + PCIE_ECAM_OFFSET(0, PCI_DEVFN(port->idx, 0), 0);
	snprintf(name, sizeof(name), "port%d", port->idx);
	base = platform_get_resource_byname(to_platform_device(pcie->dev), IORESOURCE_MEM, name);
	if (!base)
		return -ENODEV;

	for (int i = 0; i < PORT_NUM_SETS; i++) {
		struct apple_pcie_set *set = &port->sets[i];

		/* the root port's: its eight functions' space, as the ECAM lays it out */
		res = i == PORT_SET_CONFIG ? *base : DEFINE_RES_MEM(0, SZ_32K);
		set->regs = i == PORT_SET_CONFIG ? port->base : port->rc;
		set->tunable = devm_apple_tunable_parse(pcie->dev, port->np, apple_pcie_port_sets[i], &res);
		if (IS_ERR(set->tunable))
			return PTR_ERR(set->tunable);
	}

	snprintf(name, sizeof(name), "intr2axi%d", port->idx);
	port->intr2axi = apple_pcie_map(pcie, name, &res);
	if (IS_ERR(port->intr2axi))
		return PTR_ERR(port->intr2axi);

	port->rid2sid = devm_kcalloc(pcie->dev, port->sid_map_sz, sizeof(*port->rid2sid), GFP_KERNEL);
	if (!port->rid2sid)
		return -ENOMEM;

	/* a link that came up before this driver left PERST# alone */
	if (!port->reset[0]) {
		port->reset[0] = devm_fwnode_gpiod_get(pcie->dev, of_fwnode_handle(port->np), "reset",
						       GPIOD_ASIS, "PERST#");
		if (IS_ERR(port->reset[0]))
			return PTR_ERR(port->reset[0]);
	}

	/* the link's speed and width as the bootloader set them */
	port->lnkcap = readl(port->rc + RC_LNKCAP);
	port->lnkcap2 = readl(port->rc + RC_LNKCAP2);
	port->lnkctl2 = readw(port->rc + RC_LNKCTL2);
	port->link_ctl = readl(port->rc + RC_PORT_LINK_CTL);
	port->width_speed = readl(port->rc + RC_WIDTH_SPEED);
	return 0;
}

/*
 * What apple_pcie_resume_noirq() needs: the blocks behind the ports and the
 * bootloader's tunables. A DT without them (an older bootloader, another SoC)
 * works as before; its ports stay off after a suspend to RAM.
 */
static void apple_pcie_restore_init(struct apple_pcie *pcie, struct pci_config_window *cfg)
{
	struct apple_pcie_port *port;
	struct resource res;
	int ret;

	for (int i = 0; i < RC_NUM_SETS; i++) {
		struct apple_pcie_set *set = &pcie->sets[i];

		set->regs = apple_pcie_map(pcie, apple_pcie_rc_sets[i].reg, &res);
		if (IS_ERR(set->regs)) {
			dev_dbg(pcie->dev, "no %s region: no way back from a loss of power\n",
				apple_pcie_rc_sets[i].reg);
			return;
		}
		set->tunable = devm_apple_tunable_parse(pcie->dev, pcie->dev->of_node,
							apple_pcie_rc_sets[i].prop, &res);
		if (IS_ERR(set->tunable)) {
			dev_info(pcie->dev, "%s: %pe: no way back from a loss of power\n",
				 apple_pcie_rc_sets[i].prop, set->tunable);
			return;
		}
	}
	list_for_each_entry(port, &pcie->ports, entry) {
		ret = apple_pcie_port_restore_init(port, cfg);
		if (ret) {
			dev_info(pcie->dev, "%pOF: %pe: no way back from a loss of power\n", port->np, ERR_PTR(ret));
			return;
		}
	}
	pcie->can_restore = true;
	apple_s2ram_pcie_ready();

	/* [tr] no set is read back here, with the PHY running: only in the resume, where macOS reads and writes it */
	dev_info(pcie->dev, "[tr] probe: ready for a loss of power: %zu, %zu, %zu, %zu, %zu, %zu, %zu, %zu words\n",
		 pcie->sets[0].tunable->sz, pcie->sets[1].tunable->sz, pcie->sets[2].tunable->sz, pcie->sets[3].tunable->sz,
		 pcie->sets[4].tunable->sz, pcie->sets[5].tunable->sz, pcie->sets[6].tunable->sz, pcie->sets[7].tunable->sz);
	list_for_each_entry(port, &pcie->ports, entry)
		dev_info(pcie->dev, "[tr] probe: port %d: %zu, %zu, %zu, %zu words, LNKCAP %#x, LNKCAP2 %#x, LNKCTL2 %#x, 0x710 %#x, 0x80c %#x\n",
			 port->idx, port->sets[0].tunable->sz, port->sets[1].tunable->sz, port->sets[2].tunable->sz,
			 port->sets[3].tunable->sz, port->lnkcap, port->lnkcap2, port->lnkctl2, port->link_ctl, port->width_speed);
}

static int apple_pcie_init(struct pci_config_window *cfg)
{
	struct device *dev = cfg->parent;
	struct apple_pcie *pcie;
	int ret;

	pcie = apple_pcie_lookup(dev);
	if (WARN_ON(!pcie))
		return -ENOENT;

	for_each_available_child_of_node_scoped(dev->of_node, of_port) {
		ret = apple_pcie_setup_port(pcie, of_port);
		if (ret) {
			dev_err(dev, "Port %pOF setup fail: %d\n", of_port, ret);
			return ret;
		}
	}
	apple_pcie_restore_init(pcie, cfg);

	return 0;
}

/* A suspend to RAM may have taken the ports and the host's power: no device there, rather than a hang */
static void __iomem *apple_pcie_map_bus(struct pci_bus *bus, unsigned int devfn, int where)
{
	return apple_s2ram_pcie_lost() ? NULL : pci_ecam_map_bus(bus, devfn, where);
}

static const struct pci_ecam_ops apple_pcie_cfg_ecam_ops = {
	.init		= apple_pcie_init,
	.enable_device	= apple_pcie_enable_device,
	.disable_device	= apple_pcie_disable_device,
	.pci_ops	= {
		.map_bus	= apple_pcie_map_bus,
		.read		= pci_generic_config_read,
		.write		= pci_generic_config_write,
	}
};

static int apple_pcie_probe_port(struct device_node *np)
{
	struct gpio_desc *gd;

	/* check whether the GPPIO pin exists but leave it as is */
	gd = fwnode_gpiod_get_index(of_fwnode_handle(np), "reset", 0,
				    GPIOD_ASIS, "PERST#");
	if (IS_ERR(gd))
		return PTR_ERR(gd);

	gpiod_put(gd);

	gd = fwnode_gpiod_get_index(of_fwnode_handle(np), "pwren", 0,
				    GPIOD_ASIS, "PWREN");
	if (IS_ERR(gd)) {
		if (PTR_ERR(gd) != -ENOENT)
			return PTR_ERR(gd);
	} else {
		gpiod_put(gd);
	}

	return 0;
}

/*
 * A suspend to RAM entered with the root ports removed (->begin asks for it
 * unless apple_s2ram_pci_keep is set) leaves an empty bus: probed anew.
 */
static void apple_pcie_rescan(struct work_struct *work)
{
	struct apple_pcie *pcie = container_of(work, struct apple_pcie, rescan);
	struct pci_bus *bus = pci_host_bridge_from_priv(pcie)->bus;
	struct apple_pcie_port *port;

	/* [tr] s2r_pwren_off: the supply again, now that the SMC takes keys, and the link from the start */
	list_for_each_entry(port, &pcie->ports, entry) {
		u32 stat;

		if (!port->pwren_off)
			continue;
		port->pwren_off = false;
		writel(0, port->base + PORT_LTSSMCTL);
		for (int i = 0; i < ARRAY_SIZE(port->reset) && port->reset[i]; i++)
			gpiod_set_value_cansleep(port->reset[i], 1);
		gpiod_set_value_cansleep(port->pwren, 1);
		msleep(250);
		for (int i = 0; i < ARRAY_SIZE(port->reset) && port->reset[i]; i++)
			gpiod_set_value_cansleep(port->reset[i], 0);
		msleep(100);
		writel(PORT_LTSSMCTL_START, port->base + PORT_LTSSMCTL);
		if (readl_poll_timeout(port->base + PORT_LINKSTS, stat, stat & PORT_LINKSTS_UP, 1000,
				       link_up_timeout * USEC_PER_MSEC))
			dev_warn(pcie->dev, "[tr] port %u: no link with its supply back (%#x)\n", port->idx, stat);
		else
			dev_info(pcie->dev, "[tr] port %u: its supply and its link are back\n", port->idx);
	}

	pci_lock_rescan_remove();
	if (bus && list_empty(&bus->devices))
		pci_rescan_bus(bus);
	pci_unlock_rescan_remove();
}

static int apple_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pci_host_bridge *bridge;
	struct device_node *of_port;
	struct apple_pcie *pcie;
	int ret;

	/* Check for probe dependencies for all ports first */
	for_each_available_child_of_node(dev->of_node, of_port) {
		ret = apple_pcie_probe_port(of_port);
		if (ret) {
			of_node_put(of_port);
			return dev_err_probe(dev, ret, "Port %pOF probe fail\n", of_port);
		}
	}

	bridge = devm_pci_alloc_host_bridge(dev, sizeof(*pcie));
	if (!bridge)
		return -ENOMEM;

	pcie = pci_host_bridge_priv(bridge);
	pcie->dev = dev;
	pcie->hw = of_device_get_match_data(dev);
	if (!pcie->hw)
		return -ENODEV;
	pcie->base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(pcie->base))
		return PTR_ERR(pcie->base);

	mutex_init(&pcie->lock);
	INIT_LIST_HEAD(&pcie->ports);
	ret = devm_work_autocancel(dev, &pcie->rescan, apple_pcie_rescan);
	if (ret)
		return ret;

	ret = apple_msi_init(pcie);
	if (ret)
		return ret;

	return pci_host_common_init(pdev, bridge, &apple_pcie_cfg_ecam_ops);
}

static const struct of_device_id apple_pcie_of_match[] = {
	{ .compatible = "apple,t6020-pcie",	.data = &t602x_hw },
	{ .compatible = "apple,pcie",		.data = &t8103_hw },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_pcie_of_match);

/*
 * The host keeps its power domain through a suspend to RAM whether or not an endpoint is a wakeup source: the
 * platform's last step takes the ports down itself and needs their registers. Until now only the radios' wakeup
 * held it (genpd keeps an active-wakeup domain on for a device on the wakeup path).
 */
static int apple_pcie_suspend(struct device *dev)
{
	if (pm_suspend_target_state == PM_SUSPEND_MEM)
		device_set_wakeup_path(dev);
	return 0;
}

/*
 * What the kernel keeps in the ports alone. The ports' chained interrupts still
 * run here, but the ones behind them are suspended: one that comes now is
 * masked, and unmasked by the core when it resumes them.
 */
static int apple_pcie_suspend_noirq(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);
	struct apple_pcie_port *port;

	if (pm_suspend_target_state != PM_SUSPEND_MEM || !pcie->can_restore || apple_s2ram_pcie_lost())
		return 0;
	list_for_each_entry(port, &pcie->ports, entry) {
		scoped_guard(raw_spinlock_irqsave, &port->lock)
			port->intmsk = readl(port->base + PORT_INTMSK);
		for (int i = 0; i < port->sid_map_sz; i++)
			port->rid2sid[i] = test_bit(i, port->sid_map) ? readl(port_rid2sid_addr(port, i)) : 0;
	}
	apple_s2ram_pcie_note();
	/* [tr] with the bus as an entry wants it; no port interrupt while its registers go away */
	if (s2r_try) {
		struct pci_bus *bus = pci_host_bridge_from_priv(pcie)->bus;

		s2r_try = false;
		if (!list_empty(&bus->devices) && !apple_s2ram_pci_kept()) {
			dev_warn(dev, "[tr] s2r_try: the bus is not empty and apple_s2ram_pci_keep is 0: refused\n");
			return 0;
		}
		list_for_each_entry(port, &pcie->ports, entry) {
			writel(~0, port->base + PORT_INTMSK);
			readl(port->base + PORT_INTMSK);
		}
		if (!apple_s2ram_pcie_drop())
			dev_warn(dev, "[tr] s2r_try: not all of it went down\n");
	}
	/*
	 * The ports stay to the entry: dropped here, it raises their parents again with no clock generator, and the
	 * always-on engine waits for good (#1061). The devices alone go: in reset, then without their supply.
	 */
	list_for_each_entry(port, &pcie->ports, entry) {
		if (!(s2r_pwren_off & BIT(port->idx)) || !port->pwren ||
		    !list_empty(&pci_host_bridge_from_priv(pcie)->bus->devices))
			continue;
		writel(~0, port->base + PORT_INTMSK);
		writel(0, port->base + PORT_LTSSMCTL);
		for (int i = 0; i < ARRAY_SIZE(port->reset) && port->reset[i]; i++)
			gpiod_set_value_cansleep(port->reset[i], 1);
		gpiod_set_value_cansleep(port->pwren, 0);
		port->pwren_off = true;
		dev_info(dev, "[tr] suspend: port %u's device without its supply\n", port->idx);
	}
	if (s2r_pwren_off)
		msleep(250);
	return 0;
}

static void apple_pcie_rmw(void __iomem *reg, u32 clr, u32 set)
{
	writel((readl(reg) & ~clr) | set, reg);
}

/* macOS's waits have no limit */
static int apple_pcie_wait(struct apple_pcie *pcie, void __iomem *reg, u32 mask, u32 val, const char *what)
{
	u32 v;
	int ret = readl_poll_timeout(reg, v, (v & mask) == val, 10, 50000);

	if (ret)
		dev_err(pcie->dev, "resume: %s: %#010x\n", what, v);
	return ret;
}

static void apple_pcie_tune(struct apple_pcie *pcie, const char *name, struct apple_pcie_set *set)
{
	apple_pcie_set_look(pcie, "resume", name, set);	/* [tr] */
	apple_tunable_apply(set->regs, set->tunable);
}

/*
 * The root complex from no power, as macOS's wake does it: AppleT6031PCIe::
 * _enableRootComplex(1) (rda AppleT6031PCIe_273 0xfffffe0009fa9334), with
 * _configPciePLLs (0xfffffe0009fa91e8) and _initializePhy (0xfffffe0009fa9e2c).
 * iBoot does the part up to the clock generator at a cold boot, m1n1 the rest.
 */
static int apple_pcie_restore_rc(struct apple_pcie *pcie)
{
	void __iomem *clkgen = pcie->sets[RC_SET_CLKGEN].regs;
	void __iomem *phy = pcie->sets[RC_SET_PHY].regs;
	int ret;

	ret = apple_s2ram_pcie_power();
	if (ret)
		return ret;

	apple_pcie_tune(pcie, apple_pcie_rc_sets[RC_SET_AXI2AF_GE].prop, &pcie->sets[RC_SET_AXI2AF_GE]);
	apple_pcie_tune(pcie, apple_pcie_rc_sets[RC_SET_AXI2AF_GP].prop, &pcie->sets[RC_SET_AXI2AF_GP]);
	apple_pcie_tune(pcie, apple_pcie_rc_sets[RC_SET_CIO3PLL].prop, &pcie->sets[RC_SET_CIO3PLL]);
	apple_pcie_tune(pcie, apple_pcie_rc_sets[RC_SET_CLKGEN].prop, &pcie->sets[RC_SET_CLKGEN]);
	apple_pcie_rmw(clkgen + CLKGEN_CFG, 0, CLKGEN_CFG_EN);
	apple_pcie_rmw(clkgen + CLKGEN_CTL, CLKGEN_CTL_MODE, FIELD_PREP(CLKGEN_CTL_MODE, 1));
	ret = apple_pcie_wait(pcie, clkgen + CLKGEN_CTL, CLKGEN_CTL_BUSY, 0, "clock generator busy");
	if (ret)
		return ret;
	apple_pcie_rmw(clkgen + CLKGEN_CTL, 0, CLKGEN_CTL_RUN);
	dev_info(pcie->dev, "[tr] resume: the clock generator started: %#x, %#x\n", readl(clkgen + CLKGEN_CTL),
		 readl(clkgen + CLKGEN_CFG));
	ret = apple_s2ram_pcie_phy_sw();
	if (ret)
		return ret;

	apple_pcie_tune(pcie, apple_pcie_rc_sets[RC_SET_COMMON].prop, &pcie->sets[RC_SET_COMMON]);
	writel(0, pcie->base + CORE_T6031_LANE_CFG);	/* the ADT's lane-cfg */
	apple_pcie_tune(pcie, apple_pcie_rc_sets[RC_SET_PHY].prop, &pcie->sets[RC_SET_PHY]);
	ret = apple_pcie_wait(pcie, phy + PHY_COMMON, PHY_COMMON_REFPLL_GOOD, PHY_COMMON_REFPLL_GOOD,
			      "no reference PLL");
	if (ret)
		return ret;

	apple_pcie_rmw(phy + PHY_CTL, 0, PHY_LANE_CFG_REFCLK0REQ);
	ret = apple_pcie_wait(pcie, phy + PHY_CTL, PHY_LANE_CFG_REFCLK0ACK, PHY_LANE_CFG_REFCLK0ACK,
			      "PHY's first request");
	if (ret)
		return ret;
	udelay(1);
	apple_pcie_rmw(phy + PHY_CTL, 0, PHY_LANE_CFG_REFCLK1REQ);
	ret = apple_pcie_wait(pcie, phy + PHY_CTL, PHY_LANE_CFG_REFCLK1ACK, PHY_LANE_CFG_REFCLK1ACK,
			      "PHY's second request");
	if (ret)
		return ret;
	apple_pcie_rmw(phy + PHY_CTL, PHY_CTL_RESET, 0);
	readl(phy + PHY_CTL);
	udelay(1);
	apple_pcie_rmw(phy + PHY_CTL2, 0, PHY_CTL2_IP_CFG);
	apple_pcie_tune(pcie, apple_pcie_rc_sets[RC_SET_PHY_PLL].prop, &pcie->sets[RC_SET_PHY_PLL]);
	apple_pcie_tune(pcie, apple_pcie_rc_sets[RC_SET_PHY_AUSPMA].prop, &pcie->sets[RC_SET_PHY_AUSPMA]);
	apple_pcie_rmw(phy + PHY_CTL2, 0, PHY_CTL2_IP_RUN);
	ret = apple_pcie_wait(pcie, phy + PHY_STAT, PHY_STAT_PCLK_GOOD, PHY_STAT_PCLK_GOOD, "no PHY clock");
	if (ret)
		return ret;

	apple_pcie_rmw(phy + PHY_COMMON, PHY_COMMON_MODE, FIELD_PREP(PHY_COMMON_MODE, 1));
	apple_pcie_rmw(phy + PHY_CTL, 0, PHY_CTL_EN);
	writel(0x140, pcie->base + CORE_T6031_CTL2);
	writel(CORE_RC_CTL_RUN, pcie->base + CORE_RC_CTL);
	return apple_pcie_wait(pcie, pcie->base + CORE_RC_STAT, CORE_RC_STAT_READY, CORE_RC_STAT_READY,
			       "root complex not ready");
}

/* AppleT6031PCIePort::_initializeRootComplex, _applyrcTunables (0xfffffe0009fad1a8, 0xfffffe0009fae640) */
static int apple_pcie_restore_root_port(struct apple_pcie_port *port)
{
	void __iomem *rc = port->rc;
	int ret;

	ret = apple_pcie_wait(port->pcie, port->base + PORT_LINKSTS, PORT_LINKSTS_BUSY, 0, "port busy");
	if (ret)
		return ret;

	apple_pcie_rmw(rc + RC_MISC_CTL1, 0, RC_DBI_RO_WR_EN);
	apple_pcie_tune(port->pcie, apple_pcie_port_sets[PORT_SET_RC], &port->sets[PORT_SET_RC]);
	apple_pcie_rmw(rc + RC_GEN3_RELATED, RC_RATE_SHADOW_SEL, 0);
	apple_pcie_tune(port->pcie, apple_pcie_port_sets[PORT_SET_RC_GEN3], &port->sets[PORT_SET_RC_GEN3]);
	apple_pcie_rmw(rc + RC_GEN3_RELATED, RC_RATE_SHADOW_SEL, FIELD_PREP(RC_RATE_SHADOW_SEL, 1));
	apple_pcie_tune(port->pcie, apple_pcie_port_sets[PORT_SET_RC_GEN4], &port->sets[PORT_SET_RC_GEN4]);

	apple_pcie_rmw(rc + RC_LNKCAP, PCI_EXP_LNKCAP_SLS | PCI_EXP_LNKCAP_MLW,
		       port->lnkcap & (PCI_EXP_LNKCAP_SLS | PCI_EXP_LNKCAP_MLW));
	apple_pcie_rmw(rc + RC_LNKCAP2, PCI_EXP_LNKCAP2_SLS, port->lnkcap2 & PCI_EXP_LNKCAP2_SLS);
	writew((readw(rc + RC_LNKCTL2) & ~PCI_EXP_LNKCTL2_TLS) | (port->lnkctl2 & PCI_EXP_LNKCTL2_TLS),
	       rc + RC_LNKCTL2);
	apple_pcie_rmw(rc + RC_PORT_LINK_CTL, RC_PORT_LINK_MODE, port->link_ctl & RC_PORT_LINK_MODE);
	apple_pcie_rmw(rc + RC_WIDTH_SPEED, RC_LINK_WIDTH, port->width_speed & RC_LINK_WIDTH);
	apple_pcie_rmw(rc + RC_MISC_CTL1, RC_DBI_RO_WR_EN, 0);
	if ((port->lnkctl2 & PCI_EXP_LNKCTL2_TLS) > PCI_EXP_LNKCTL2_TLS_2_5GT)
		apple_pcie_rmw(rc + RC_WIDTH_SPEED, 0, RC_SPEED_CHANGE);
	return 0;
}

/* AppleT6031PCIePort::_resetPortHardware (0xfffffe0009facb40), m1n1's list too */
static void apple_pcie_reset_port(struct apple_pcie_port *port)
{
	static const struct {
		u16 reg;
		u32 val;
	} first[] = {
		{ 0x088, 0x110 }, { PORT_INTSTAT, ~0 }, { 0x148, ~0 }, { PORT_LINKCMDSTS, ~0 },
		{ PORT_LTSSMCTL, 0 }, { 0x084, 0 }, { PORT_INTMSK, 0xfffffff0 }, { PORT_MSICFG, 0x100 },
		{ PORT_T602X_MSIADDR, 0 }, { 0x13c, 0x10 }, { PORT_APPCLK, 0x100100 }, { 0x808, 0x1000ff },
		{ PORT_T602X_PERST, 0 },
	}, last[] = {
		{ 0x130, 0x3000000 }, { 0x140, 0x10 }, { 0x144, 0x253770 }, { 0x21c, 0 }, { 0x834, 0 },
		{ 0x83c, 0 },
	};

	for (int i = 0; i < ARRAY_SIZE(first); i++)
		writel(first[i].val, port->base + first[i].reg);
	for (int i = 0; i < PORT_T6031_NUM_RID2SID; i++)
		writel(0, port->base + PORT_T602X_RID2SID + 4 * i);
	for (int i = 0; i < PORT_T6031_NUM_MSIMAP; i++)
		writel(0, port->base + PORT_T602X_MSIMAP + 4 * i);
	for (int i = 0; i < ARRAY_SIZE(last); i++)
		writel(last[i].val, port->base + last[i].reg);
}

/*
 * A port, PERST# asserted, up to its reference clock: AppleT6031PCIePort::
 * enablePortHardware (0xfffffe0009fac840), its interrupts as this driver sets
 * them, _initializeRefclkBuffer (0xfffffe0009fac664).
 */
static int apple_pcie_restore_port(struct apple_pcie_port *port)
{
	struct apple_pcie *pcie = port->pcie;
	void __iomem *axi2af = pcie->sets[RC_SET_AXI2AF_GP].regs + AXI2AF_BRIDGE;
	int ret;

	/*
	 * the way back lowers the pin behind the GPIO driver's register cache:
	 * asserted here, so that the release is written too
	 */
	for (int i = 0; i < ARRAY_SIZE(port->reset) && port->reset[i]; i++)
		gpiod_direction_output(port->reset[i], 1);

	apple_pcie_rmw(axi2af, AXI2AF_BRIDGE_DYN_EN, 0);
	apple_pcie_reset_port(port);
	apple_pcie_tune(port->pcie, apple_pcie_port_sets[PORT_SET_CONFIG], &port->sets[PORT_SET_CONFIG]);
	apple_pcie_rmw(port->base + PORT_APPCLK, 0, PORT_APPCLK_EN);
	apple_pcie_rmw(port->base + PORT_T602X_PERST, 0, PORT_PERST_OFF);
	ret = apple_pcie_wait(pcie, port->base + PORT_STATUS, PORT_STATUS_READY, PORT_STATUS_READY,
			      "port not ready");
	if (ret)
		return ret;
	apple_pcie_rmw(port->base + PORT_APPCLK, PORT_APPCLK_CGDIS, 0);
	ret = apple_pcie_restore_root_port(port);
	if (ret)
		return ret;

	writel(INTR2AXI_CTL_EN, port->intr2axi + INTR2AXI_CTL);
	for (int i = 0; i < port->sid_map_sz; i++)
		apple_pcie_rid2sid_write(port, i, port->rid2sid[i]);
	apple_pcie_rmw(axi2af, 0, AXI2AF_BRIDGE_DYN_EN);
	apple_pcie_port_disable_irqs(port);
	apple_pcie_port_enable_msi(port);
	writel(port->intmsk, port->base + PORT_INTMSK);

	/* the port's way down switches the clock's buffer off, and apple_pcie_setup_refclk() leaves that bit alone */
	apple_pcie_rmw(port->phy + PHY_LANE_CFG, PHY_LANE_CFG_BUF_OFF, 0);
	ret = apple_pcie_setup_refclk(pcie, port);
	if (ret) {
		dev_err(pcie->dev, "resume: %pOF: no reference clock\n", port->np);
		return ret;
	}
	rmw_set(PHY_LANE_CFG_REFCLKCGEN, port->phy + PHY_LANE_CFG);
	return 0;
}

/*
 * No link: the PCI core and the drivers leave the devices kept behind port
 * @idx alone (behind any port with -1), as after a bridge that stays in D3cold.
 */
static void apple_pcie_disconnect(struct apple_pcie *pcie, int idx)
{
	struct pci_bus *bus = pci_host_bridge_from_priv(pcie)->bus;
	struct pci_dev *pdev;

	list_for_each_entry(pdev, &bus->devices, bus_list) {
		if (idx >= 0 && PCI_SLOT(pdev->devfn) != idx)
			continue;
		if (idx < 0)
			pci_dev_set_disconnected(pdev, NULL);
		if (pdev->subordinate)
			pci_walk_bus(pdev->subordinate, pci_dev_set_disconnected, NULL);
	}
}

/*
 * After a suspend to RAM that took the ports: all of it set up again, before
 * the PCI core's noirq resume of the root ports and what is behind them. That
 * finds the links up and writes each configuration space back (the L1
 * substates, LTR, AER and MSI included); the DARTs follow in their own resume,
 * before the drivers', which learn from pm_resume_via_firmware() that their
 * devices were reset. On an error the ports stay lost, and nothing touches
 * them.
 */
static int apple_pcie_resume_noirq(struct device *dev)
{
	struct apple_pcie *pcie = apple_pcie_lookup(dev);
	struct apple_pcie_port *port;
	unsigned int awake;
	int ret;

	if (!apple_s2ram_pcie_lost())
		return 0;
	if (!pcie->can_restore) {
		dev_warn(dev, "resume: the ports stay off: no tunables from the bootloader\n");
		apple_pcie_disconnect(pcie, -1);
		return 0;
	}

	apple_s2ram_socd(0x1b0, 0, 0);	/* [tr] */
	ret = apple_pcie_restore_rc(pcie);
	apple_s2ram_socd(0x1b1, (u32)ret, 0);	/* [tr] */
	list_for_each_entry(port, &pcie->ports, entry) {
		if (ret)
			break;
		ret = apple_pcie_restore_port(port);
		apple_s2ram_socd(0x1b2, port->idx, (u32)ret);	/* [tr] */
	}
	if (ret) {
		dev_err(dev, "resume: the ports stay off: %pe\n", ERR_PTR(ret));
		apple_pcie_disconnect(pcie, -1);
		return 0;
	}

	/*
	 * PERST# off 100 us after the clock, and 100 ms after a device's supply
	 * has come up: the wake at the latest, from which macOS counts them too
	 * (AppleEmbeddedPCIEPort::setEndpointReset).
	 */
	awake = apple_s2ram_awake_ms();
	fsleep(awake < 100 ? (100 - awake) * USEC_PER_MSEC : 100);
	dev_info(dev, "[tr] resume: both ports ready %u ms after the wake, PERST# off at %u ms\n", awake,
		 apple_s2ram_awake_ms());
	list_for_each_entry(port, &pcie->ports, entry) {
		for (int i = 0; i < ARRAY_SIZE(port->reset) && port->reset[i]; i++)
			gpiod_set_value_cansleep(port->reset[i], 0);
		writel(PORT_LTSSMCTL_START, port->base + PORT_LTSSMCTL);
	}
	/* Wait for 100ms after PERST# deassertion (PCIe r5.0, 6.6.1) */
	msleep(100);
	list_for_each_entry(port, &pcie->ports, entry) {
		u32 stat;

		/* the "Link up" interrupt is suspended */
		ret = readl_poll_timeout(port->base + PORT_LINKSTS, stat, stat & PORT_LINKSTS_UP,
					 1000, link_up_timeout * USEC_PER_MSEC);
		if (ret) {
			dev_warn(dev, "resume: %pOF link didn't come up (%#x)\n", port->np, stat);
			apple_pcie_disconnect(pcie, port->idx);
		} else {
			dev_info(dev, "resume: %pOF link up\n", port->np);
		}
	}

	apple_s2ram_socd(0x1b3, 0, 0);	/* [tr] */
	apple_s2ram_pcie_auto();
	apple_s2ram_pcie_back();
	/*
	 * After a real sleep it is said already. After an entry that gave up
	 * with the ports down, the devices behind them were reset as well.
	 */
	pm_set_resume_via_firmware();
	list_for_each_entry(port, &pcie->ports, entry) {
		bool dropped;

		scoped_guard(raw_spinlock_irqsave, &port->lock) {
			dropped = port->irq_dropped;
			port->irq_dropped = false;
		}
		/* the end of interrupt apple_port_irq_handler() left out */
		if (dropped)
			irq_get_chip(port->irq)->irq_eoi(irq_get_irq_data(port->irq));
	}
	queue_work(system_freezable_wq, &pcie->rescan);
	return 0;
}

static const struct dev_pm_ops apple_pcie_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(apple_pcie_suspend, NULL)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(apple_pcie_suspend_noirq, apple_pcie_resume_noirq)
};

static struct platform_driver apple_pcie_driver = {
	.probe	= apple_pcie_probe,
	.driver	= {
		.name			= "pcie-apple",
		.of_match_table		= apple_pcie_of_match,
		.suppress_bind_attrs	= true,
		.pm			= pm_sleep_ptr(&apple_pcie_pm_ops),
	},
};
module_platform_driver(apple_pcie_driver);

MODULE_DESCRIPTION("Apple PCIe host bridge driver");
MODULE_LICENSE("GPL v2");
