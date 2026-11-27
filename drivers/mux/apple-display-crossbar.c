// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple Silicon Display Crossbar multiplexer driver
 *
 * Copyright (C) Asahi Linux Contributors
 *
 * Author: Sven Peter <sven@svenpeter.dev>
 */

#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mux/driver.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

/*
 * The T602x interface, as macOS's AppleT602XATCDPXBAR drives it (rda
 * AppleDisplayCrossbar_272): a connection's UFP bit is 1 << sel, sel being
 * the mux state (2 * dispext + its port), its DFP bit 1 << 8, 0 or 4 for
 * dpphy, dpin0 and dpin1 (getMuxSelector 0xfffffe00093d6b90). 0x30 holds
 * each DFP's selector twice, 0x18 a 2-bit PCLK choice per UFP and 0x28 one
 * per DFP. The 0x8xx words are the enables' status.
 */
#define T602X_UFP_FIFO_WR_EN 0x000
#define T602X_UFP_FIFO_WR_RESET 0x004
#define T602X_UFP_CLK_EN 0x008
#define T602X_UFP_PCLK1_EN 0x00c
#define T602X_UFP_PCLK2_EN 0x010
#define T602X_UFP_FIFO_RD_RESET 0x014
#define T602X_UFP_PCLK_SEL 0x018
#define T602X_DFP_PCLK1_EN 0x01c
#define T602X_DFP_PCLK2_EN 0x020
#define T602X_DFP_RESET 0x024
#define T602X_DFP_PCLK_SEL 0x028
#define T602X_UFP_FIFO_RD_EN 0x02c
#define T602X_MUX_SEL 0x030
#define T602X_DFP_EN 0x034

#define T602X_STAT_UFP_FIFO_WR_EN 0x800
#define T602X_STAT_UFP_FIFO_WR_RESET 0x804
#define T602X_STAT_UFP_PCLK1_EN 0x808
#define T602X_STAT_UFP_PCLK2_EN 0x80c
#define T602X_STAT_UFP_FIFO_RD_RESET 0x810
#define T602X_STAT_DFP_PCLK1_EN 0x814
#define T602X_STAT_DFP_PCLK2_EN 0x818
#define T602X_STAT_DFP_RESET 0x81c

/* PCLK1, the default (pclkForConnection 0xfffffe00093d6bac; what picks PCLK2 is not traced) */
#define T602X_PCLK_SEL_PCLK1 1

/*
 * T8013, T600x, T8112 dp crossbar registers.
 */

#define FIFO_WR_DPTX_CLK_EN 0x000
#define FIFO_WR_N_CLK_EN 0x004
#define FIFO_WR_UNK_EN 0x008
#define FIFO_RD_PCLK1_EN 0x020
#define FIFO_RD_PCLK2_EN 0x024
#define FIFO_RD_N_CLK_EN 0x028
#define FIFO_RD_UNK_EN 0x02c

#define OUT_PCLK1_EN 0x040
#define OUT_PCLK2_EN 0x044
#define OUT_N_CLK_EN 0x048
#define OUT_UNK_EN 0x04c

#define CROSSBAR_DISPEXT_EN 0x050
#define CROSSBAR_MUX_CTRL 0x060
#define CROSSBAR_MUX_CTRL_DPPHY_SELECT0 GENMASK(23, 20)
#define CROSSBAR_MUX_CTRL_DPIN1_SELECT0 GENMASK(19, 16)
#define CROSSBAR_MUX_CTRL_DPIN0_SELECT0 GENMASK(15, 12)
#define CROSSBAR_MUX_CTRL_DPPHY_SELECT1 GENMASK(11, 8)
#define CROSSBAR_MUX_CTRL_DPIN1_SELECT1 GENMASK(7, 4)
#define CROSSBAR_MUX_CTRL_DPIN0_SELECT1 GENMASK(3, 0)
#define CROSSBAR_ATC_EN 0x070

#define FIFO_WR_DPTX_CLK_EN_STAT 0x800
#define FIFO_WR_N_CLK_EN_STAT 0x804
#define FIFO_RD_PCLK1_EN_STAT 0x820
#define FIFO_RD_PCLK2_EN_STAT 0x824
#define FIFO_RD_N_CLK_EN_STAT 0x828

#define OUT_PCLK1_EN_STAT 0x840
#define OUT_PCLK2_EN_STAT 0x844
#define OUT_N_CLK_EN_STAT 0x848

#define UNK_TUNABLE 0xc00

#define ATC_DPIN0 BIT(0)
#define ATC_DPIN1 BIT(4)
#define ATC_DPPHY BIT(8)

enum { MUX_DPPHY = 0, MUX_DPIN0 = 1, MUX_DPIN1 = 2, MUX_MAX = 3 };
static const char *apple_dpxbar_names[MUX_MAX] = { "dpphy", "dpin0", "dpin1" };

struct apple_dpxbar_hw {
	unsigned int n_ufp;
	u32 tunable;
	const struct mux_control_ops *ops;
};

struct apple_dpxbar {
	struct device *dev;
	void __iomem *regs;
	int selected_dispext[MUX_MAX];
	bool pm_held;
	spinlock_t lock;
};

static inline void dpxbar_mask32(struct apple_dpxbar *xbar, u32 reg, u32 mask,
				 u32 set)
{
	u32 value = readl(xbar->regs + reg);
	value &= ~mask;
	value |= set;
	writel(value, xbar->regs + reg);
}

static inline void dpxbar_set32(struct apple_dpxbar *xbar, u32 reg, u32 set)
{
	dpxbar_mask32(xbar, reg, 0, set);
}

static inline void dpxbar_clear32(struct apple_dpxbar *xbar, u32 reg, u32 clear)
{
	dpxbar_mask32(xbar, reg, clear, 0);
}

static const u32 t602x_dfp_bit[MUX_MAX] = { BIT(8), BIT(0), BIT(4) };
static const u32 t602x_dfp_sel[MUX_MAX] = {
	GENMASK(23, 20) | GENMASK(11, 8),
	GENMASK(15, 12) | GENMASK(3, 0),
	GENMASK(19, 16) | GENMASK(7, 4),
};
static const u8 t602x_dfp_pclk_shift[MUX_MAX] = { 8, 0, 4 };

/* AppleT602XATCDPXBAR::bringConnectionUp::block_invoke, 0xfffffe00093e577c */
static void apple_dpxbar_up_t602x(struct apple_dpxbar *dpxbar, unsigned int index,
				  unsigned int sel)
{
	u32 ufp = BIT(sel), dfp = t602x_dfp_bit[index];
	u32 shift = t602x_dfp_pclk_shift[index];

	/* the selector, connect::block_invoke 0xfffffe00093e5428 */
	dpxbar_mask32(dpxbar, T602X_MUX_SEL, t602x_dfp_sel[index],
		      t602x_dfp_sel[index] & (0x111111 * sel));

	dpxbar_clear32(dpxbar, T602X_UFP_FIFO_WR_RESET, ufp);
	dpxbar_clear32(dpxbar, T602X_UFP_FIFO_RD_RESET, ufp);
	dpxbar_clear32(dpxbar, T602X_DFP_RESET, dfp);
	udelay(1);
	if ((readl(dpxbar->regs + T602X_STAT_UFP_FIFO_WR_RESET) & ufp) ||
	    (readl(dpxbar->regs + T602X_STAT_UFP_FIFO_RD_RESET) & ufp) ||
	    (readl(dpxbar->regs + T602X_STAT_DFP_RESET) & dfp))
		dev_warn(dpxbar->dev, "%s: a reset is still asserted\n",
			 apple_dpxbar_names[index]);

	dpxbar_set32(dpxbar, T602X_UFP_CLK_EN, ufp);
	dpxbar_mask32(dpxbar, T602X_UFP_PCLK_SEL, 3 << (2 * sel),
		      T602X_PCLK_SEL_PCLK1 << (2 * sel));
	dpxbar_mask32(dpxbar, T602X_DFP_PCLK_SEL, 3 << shift,
		      T602X_PCLK_SEL_PCLK1 << shift);
	dpxbar_set32(dpxbar, T602X_UFP_FIFO_WR_EN, ufp);
	dpxbar_set32(dpxbar, T602X_UFP_PCLK1_EN, ufp);
	dpxbar_set32(dpxbar, T602X_DFP_PCLK1_EN, dfp);
	dpxbar_set32(dpxbar, T602X_DFP_EN, dfp);
	dpxbar_set32(dpxbar, T602X_UFP_FIFO_RD_EN, ufp);
}

/*
 * AppleT602XATCDPXBAR::takeConnectionDown::block_invoke, 0xfffffe00093e5e74:
 * the selector and the DFP enable stay as they are.
 */
static void apple_dpxbar_down_t602x(struct apple_dpxbar *dpxbar, unsigned int index,
				    unsigned int sel)
{
	u32 ufp = BIT(sel), dfp = t602x_dfp_bit[index];
	u32 shift = t602x_dfp_pclk_shift[index];

	dpxbar_clear32(dpxbar, T602X_UFP_FIFO_RD_EN, ufp);
	dpxbar_clear32(dpxbar, T602X_UFP_FIFO_WR_EN, ufp);
	dpxbar_clear32(dpxbar, T602X_UFP_PCLK1_EN, ufp);
	dpxbar_clear32(dpxbar, T602X_DFP_PCLK1_EN, dfp);
	udelay(1);
	if ((readl(dpxbar->regs + T602X_STAT_UFP_FIFO_WR_EN) & ufp) ||
	    (readl(dpxbar->regs + T602X_STAT_UFP_PCLK1_EN) & ufp) ||
	    (readl(dpxbar->regs + T602X_STAT_DFP_PCLK1_EN) & dfp))
		dev_warn(dpxbar->dev, "%s: an enable is still set\n",
			 apple_dpxbar_names[index]);

	dpxbar_clear32(dpxbar, T602X_UFP_CLK_EN, ufp);
	dpxbar_mask32(dpxbar, T602X_UFP_PCLK_SEL, 3 << (2 * sel), 0);
	dpxbar_mask32(dpxbar, T602X_DFP_PCLK_SEL, 3 << shift, 0);
	dpxbar_set32(dpxbar, T602X_UFP_FIFO_WR_RESET, ufp);
	dpxbar_set32(dpxbar, T602X_UFP_FIFO_RD_RESET, ufp);
	dpxbar_set32(dpxbar, T602X_DFP_RESET, dfp);
}

static int apple_dpxbar_set_t602x(struct mux_control *mux, int state)
{
	struct apple_dpxbar *dpxbar = mux_chip_priv(mux->chip);
	unsigned int index = mux_control_get_index(mux);
	unsigned long flags;
	bool enable, held;
	int ret = 0;

	if (state == MUX_IDLE_DISCONNECT)
		enable = false;
	else if (state >= 0 && state < 9)
		enable = true;
	else
		return -EINVAL;

	/* nothing to take down: no access (the registration's idle state) */
	if (!enable && dpxbar->selected_dispext[index] < 0)
		return 0;

	/* the block is the ATC's: powered only while a connection is up */
	ret = pm_runtime_resume_and_get(dpxbar->dev);
	if (ret)
		return ret;

	spin_lock_irqsave(&dpxbar->lock, flags);

	/* ensure the selected dispext isn't already used in this crossbar */
	if (enable) {
		for (int i = 0; i < MUX_MAX; ++i) {
			if (i == index)
				continue;
			if (dpxbar->selected_dispext[i] == state) {
				ret = -EBUSY;
				goto out;
			}
		}
	}

	if (dpxbar->selected_dispext[index] >= 0) {
		apple_dpxbar_down_t602x(dpxbar, index, dpxbar->selected_dispext[index]);
		dpxbar->selected_dispext[index] = -1;
	}

	if (enable) {
		apple_dpxbar_up_t602x(dpxbar, index, state);
		dpxbar->selected_dispext[index] = state;
	}

out:
	held = false;
	for (int i = 0; i < MUX_MAX; ++i)
		held |= dpxbar->selected_dispext[i] >= 0;
	if (held && !dpxbar->pm_held)
		pm_runtime_get_noresume(dpxbar->dev);
	else if (!held && dpxbar->pm_held)
		pm_runtime_put_noidle(dpxbar->dev);
	dpxbar->pm_held = held;

	spin_unlock_irqrestore(&dpxbar->lock, flags);
	pm_runtime_put(dpxbar->dev);

	if (ret)
		return ret;
	if (enable)
		dev_info(dpxbar->dev, "Switched %s to dispext%u,%u\n",
			 apple_dpxbar_names[index], state >> 1, state & 1);
	else
		dev_info(dpxbar->dev, "Switched %s to disconnected state\n",
			 apple_dpxbar_names[index]);

	return 0;
}

static int apple_dpxbar_set(struct mux_control *mux, int state)
{
	struct apple_dpxbar *dpxbar = mux_chip_priv(mux->chip);
	unsigned int index = mux_control_get_index(mux);
	unsigned long flags;
	unsigned int mux_state;
	unsigned int dispext_bit;
	unsigned int dispext_bit_en;
	unsigned int atc_bit;
	bool enable;
	int ret = 0;
	u32 mux_mask, mux_set;

	if (state == MUX_IDLE_DISCONNECT) {
		/*
		 * Technically this will select dispext0,0 in the mux control
		 * register. Practically that doesn't matter since everything
		 * else is disabled.
		 */
		mux_state = 0;
		enable = false;
	} else if (state >= 0 && state < 9) {
		dispext_bit = 1 << state;
		dispext_bit_en = 1 << (2 * state);
		mux_state = state;
		enable = true;
	} else {
		return -EINVAL;
	}

	switch (index) {
	case MUX_DPPHY:
		mux_mask = CROSSBAR_MUX_CTRL_DPPHY_SELECT0 |
			   CROSSBAR_MUX_CTRL_DPPHY_SELECT1;
		mux_set =
			FIELD_PREP(CROSSBAR_MUX_CTRL_DPPHY_SELECT0, mux_state) |
			FIELD_PREP(CROSSBAR_MUX_CTRL_DPPHY_SELECT1, mux_state);
		atc_bit = ATC_DPPHY;
		break;
	case MUX_DPIN0:
		mux_mask = CROSSBAR_MUX_CTRL_DPIN0_SELECT0 |
			   CROSSBAR_MUX_CTRL_DPIN0_SELECT1;
		mux_set =
			FIELD_PREP(CROSSBAR_MUX_CTRL_DPIN0_SELECT0, mux_state) |
			FIELD_PREP(CROSSBAR_MUX_CTRL_DPIN0_SELECT1, mux_state);
		atc_bit = ATC_DPIN0;
		break;
	case MUX_DPIN1:
		mux_mask = CROSSBAR_MUX_CTRL_DPIN1_SELECT0 |
			   CROSSBAR_MUX_CTRL_DPIN1_SELECT1;
		mux_set =
			FIELD_PREP(CROSSBAR_MUX_CTRL_DPIN1_SELECT0, mux_state) |
			FIELD_PREP(CROSSBAR_MUX_CTRL_DPIN1_SELECT1, mux_state);
		atc_bit = ATC_DPIN1;
		break;
	default:
		return -EINVAL;
	}

	spin_lock_irqsave(&dpxbar->lock, flags);

	/* ensure the selected dispext isn't already used in this crossbar */
	if (enable) {
		for (int i = 0; i < MUX_MAX; ++i) {
			if (i == index)
				continue;
			if (dpxbar->selected_dispext[i] == state) {
				spin_unlock_irqrestore(&dpxbar->lock, flags);
				return -EBUSY;
			}
		}
	}

	dpxbar_set32(dpxbar, OUT_N_CLK_EN, atc_bit);
	dpxbar_clear32(dpxbar, OUT_UNK_EN, atc_bit);
	dpxbar_clear32(dpxbar, OUT_PCLK1_EN, atc_bit);
	dpxbar_clear32(dpxbar, CROSSBAR_ATC_EN, atc_bit);

	if (dpxbar->selected_dispext[index] >= 0) {
		u32 prev_dispext_bit = 1 << dpxbar->selected_dispext[index];
		u32 prev_dispext_bit_en = 1 << (2 * dpxbar->selected_dispext[index]);

		dpxbar_set32(dpxbar, FIFO_WR_N_CLK_EN, prev_dispext_bit);
		dpxbar_set32(dpxbar, FIFO_RD_N_CLK_EN, prev_dispext_bit);
		dpxbar_clear32(dpxbar, FIFO_WR_UNK_EN, prev_dispext_bit);
		dpxbar_clear32(dpxbar, FIFO_RD_UNK_EN, prev_dispext_bit_en);
		dpxbar_clear32(dpxbar, FIFO_WR_DPTX_CLK_EN, prev_dispext_bit);
		dpxbar_clear32(dpxbar, FIFO_RD_PCLK1_EN, prev_dispext_bit);
		dpxbar_clear32(dpxbar, CROSSBAR_DISPEXT_EN, prev_dispext_bit);

		dpxbar->selected_dispext[index] = -1;
	}

	dpxbar_mask32(dpxbar, CROSSBAR_MUX_CTRL, mux_mask, mux_set);

	if (enable) {
		dpxbar_clear32(dpxbar, FIFO_WR_N_CLK_EN, dispext_bit);
		dpxbar_clear32(dpxbar, FIFO_RD_N_CLK_EN, dispext_bit);
		dpxbar_clear32(dpxbar, OUT_N_CLK_EN, atc_bit);
		dpxbar_set32(dpxbar, FIFO_WR_UNK_EN, dispext_bit);
		dpxbar_set32(dpxbar, FIFO_RD_UNK_EN, dispext_bit_en);
		dpxbar_set32(dpxbar, OUT_UNK_EN, atc_bit);
		dpxbar_set32(dpxbar, FIFO_WR_DPTX_CLK_EN, dispext_bit);
		dpxbar_set32(dpxbar, FIFO_RD_PCLK1_EN, dispext_bit);
		dpxbar_set32(dpxbar, OUT_PCLK1_EN, atc_bit);
		dpxbar_set32(dpxbar, CROSSBAR_ATC_EN, atc_bit);
		dpxbar_set32(dpxbar, CROSSBAR_DISPEXT_EN, dispext_bit);

		/*
		 * Work around some HW quirk:
		 * Without toggling the RD_PCLK enable here the connection
		 * doesn't come up. Testing has shown that a delay of about
		 * 5 usec is required which is doubled here to be on the
		 * safe side.
		 */
		dpxbar_clear32(dpxbar, FIFO_RD_PCLK1_EN, dispext_bit);
		udelay(10);
		dpxbar_set32(dpxbar, FIFO_RD_PCLK1_EN, dispext_bit);

		dpxbar->selected_dispext[index] = state;
	}

	spin_unlock_irqrestore(&dpxbar->lock, flags);

	if (enable)
		dev_info(dpxbar->dev, "Switched %s to dispext%u,%u\n",
			 apple_dpxbar_names[index], mux_state >> 1,
			 mux_state & 1);
	else
		dev_info(dpxbar->dev, "Switched %s to disconnected state\n",
			 apple_dpxbar_names[index]);

	return ret;
}

static const struct mux_control_ops apple_dpxbar_ops = {
	.set = apple_dpxbar_set,
};

static const struct mux_control_ops apple_dpxbar_t602x_ops = {
	.set = apple_dpxbar_set_t602x,
};

static int apple_dpxbar_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mux_chip *mux_chip;
	struct apple_dpxbar *dpxbar;
	const struct apple_dpxbar_hw *hw;
	int ret;

	hw = of_device_get_match_data(dev);
	mux_chip = devm_mux_chip_alloc(dev, MUX_MAX, sizeof(*dpxbar));
	if (IS_ERR(mux_chip))
		return PTR_ERR(mux_chip);

	dpxbar = mux_chip_priv(mux_chip);
	mux_chip->ops = hw->ops;
	spin_lock_init(&dpxbar->lock);

	dpxbar->dev = dev;
	dpxbar->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dpxbar->regs))
		return PTR_ERR(dpxbar->regs);

	if (!of_device_is_compatible(dev->of_node, "apple,t6020-display-crossbar")) {
		readl(dpxbar->regs + UNK_TUNABLE);
		writel(hw->tunable, dpxbar->regs + UNK_TUNABLE);
		readl(dpxbar->regs + UNK_TUNABLE);
	}

	for (unsigned int i = 0; i < MUX_MAX; ++i) {
		mux_chip->mux[i].states = hw->n_ufp;
		mux_chip->mux[i].idle_state = MUX_IDLE_DISCONNECT;
		dpxbar->selected_dispext[i] = -1;
	}

	/* T602x: powered on demand, from suspended (its idle state writes nothing) */
	if (hw->ops == &apple_dpxbar_t602x_ops) {
		ret = devm_pm_runtime_enable(dev);
		if (ret)
			return ret;
	}

	ret = devm_mux_chip_register(dev, mux_chip);
	if (ret < 0)
		return ret;

	return 0;
}

static const struct apple_dpxbar_hw apple_dpxbar_hw_t8103 = {
	.n_ufp = 2,
	.tunable = 0,
	.ops = &apple_dpxbar_ops,
};

static const struct apple_dpxbar_hw apple_dpxbar_hw_t8112 = {
	.n_ufp = 4,
	.tunable = 4278196325,
	.ops = &apple_dpxbar_ops,
};

static const struct apple_dpxbar_hw apple_dpxbar_hw_t6000 = {
	.n_ufp = 9,
	.tunable = 5,
	.ops = &apple_dpxbar_ops,
};

static const struct apple_dpxbar_hw apple_dpxbar_hw_t6020 = {
	.n_ufp = 9,
	.ops = &apple_dpxbar_t602x_ops,
};

static const struct of_device_id apple_dpxbar_ids[] = {
	{
		.compatible = "apple,t8103-display-crossbar",
		.data = &apple_dpxbar_hw_t8103,
	},
	{
		.compatible = "apple,t8112-display-crossbar",
		.data = &apple_dpxbar_hw_t8112,
	},
	{
		.compatible = "apple,t6000-display-crossbar",
		.data = &apple_dpxbar_hw_t6000,
	},
	{
		.compatible = "apple,t6020-display-crossbar",
		.data = &apple_dpxbar_hw_t6020,
	},
	{}
};
MODULE_DEVICE_TABLE(of, apple_dpxbar_ids);

static struct platform_driver apple_dpxbar_driver = {
	.driver = {
		.name = "apple-display-crossbar",
		.of_match_table	= apple_dpxbar_ids,
	},
	.probe = apple_dpxbar_probe,
};
module_platform_driver(apple_dpxbar_driver);

MODULE_DESCRIPTION("Apple Silicon display crossbar multiplexer driver");
MODULE_AUTHOR("Sven Peter <sven@svenpeter.dev>");
MODULE_LICENSE("GPL v2");
