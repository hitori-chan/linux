// SPDX-License-Identifier: GPL-2.0-only
/*
 * Suspend to RAM on Apple's T6034: the blocks of the SoC that no driver stops
 *
 * Each step down beside its way back. The order and the values are macOS's
 * (AppleT6031PMGR's quiesceHW and restoreHW, rda KC_PMGR_273) unless a step says
 * otherwise; what a step changes it reads first, and puts back as it was.
 */

#define pr_fmt(fmt) "apple_s2ram: " fmt

#include <linux/bitfield.h>
#include <linux/kernel.h>
#include <linux/printk.h>

#include "internal.h"

/* The voltage manager's error status, two words of write 1 to clear */
void s2r_volman_ack(void)
{
	writel(0x00ffffff, s2r_reg(S2R_VOLMAN, 0));
	writel(0x00ffffff, s2r_reg(S2R_VOLMAN, 4));
}

/*
 * The audio clusters' four clock switches on the crystal. iBoot leaves them on
 * NCO 0 to 3 (sources 5 to 8), and clk-apple-nco stops one that nobody plays
 * through: a switch needs its old source to leave it, or it stays busy for good,
 * so the NCO runs meanwhile.
 */
#define AUDIO_SWITCH(i)		(0x118 + 4 * (i))
#define AUDIO_SWITCHES		4
#define AUDIO_SWITCH_BUSY	BIT(30)
#define AUDIO_SWITCH_SRC	GENMASK(27, 24)
#define AUDIO_SRC_NCO0		5
#define NCO_CTRL(n)		(0x4000 * (n))
#define NCO_ENABLE		BIT(31)

static u32 audio_was[AUDIO_SWITCHES];

void s2r_audio_clocks_park(void)
{
	unsigned int i;

	for (i = 0; i < AUDIO_SWITCHES; i++) {
		void __iomem *r = s2r_reg(S2R_CLOCKS, AUDIO_SWITCH(i)), *nco = NULL;
		u32 src, ctrl = 0;

		audio_was[i] = readl(r);
		src = FIELD_GET(AUDIO_SWITCH_SRC, audio_was[i]);
		if (src >= AUDIO_SRC_NCO0 && src < AUDIO_SRC_NCO0 + 4) {
			nco = s2r_reg(S2R_NCO, NCO_CTRL(src - AUDIO_SRC_NCO0));
			ctrl = readl(nco);
			writel(ctrl | NCO_ENABLE, nco);
		}
		writel(0, r);
		if (s2r_poll(r, AUDIO_SWITCH_BUSY, 0, 1000) & AUDIO_SWITCH_BUSY)
			s2r_note("a clock switch of the audio's");
		if (nco)
			writel(ctrl, nco);
	}
}

void s2r_audio_clocks_back(void)
{
	unsigned int i;

	for (i = 0; i < AUDIO_SWITCHES; i++)
		writel(audio_was[i] & ~AUDIO_SWITCH_BUSY, s2r_reg(S2R_CLOCKS, AUDIO_SWITCH(i)));
}

/*
 * The SIO's CPU, which iBoot started and Linux has no driver for: the outbox's
 * enable, then RUN, twice as AppleA7IOP does. Its registers answer only while
 * SIO_CPU is on.
 */
void s2r_sio_stop(void)
{
	if (FIELD_GET(PS_ACTUAL, readl(s2r_word(PS_SIO_CPU))) != PS_ON)
		return;
	s2r_rmw(s2r_reg(S2R_SIO, 0x8114), BIT(0), 0);
	s2r_rmw(s2r_reg(S2R_SIO, 0x44), BIT(4), 0);
	s2r_rmw(s2r_reg(S2R_SIO, 0x44), BIT(4), 0);
}

/*
 * The memory cache: a mode word a controller, then every plane's data and tag
 * ways read the target, 12 on and 0 off (AppleH15MemCacheController's
 * mccEnableCacheMode and _mccWaitForWaysPwrOn). After it goes off the counters
 * stop, which apple-mcc started.
 */
#define AMCC_CACHE_MODE		0x1c1c00
#define AMCC_WAYS(p)		(0x40000 * (p) + 0x1c04)
#define AMCC_WAYS_DATA		GENMASK(13, 9)
#define AMCC_WAYS_TAG		GENMASK(8, 4)
#define AMCC_WAYS_ON		12
#define AMCC_PLANES		4

static bool cache_set(bool on)
{
	u32 ways = on ? AMCC_WAYS_ON : 0;
	u32 want = FIELD_PREP(AMCC_WAYS_DATA, ways) | FIELD_PREP(AMCC_WAYS_TAG, ways);
	unsigned int n, p;

	for (n = 0; n < S2R_AMCCS; n++)
		writel(on, s2r_reg(S2R_AMCC + n, AMCC_CACHE_MODE));
	for (n = 0; n < S2R_AMCCS; n++)
		for (p = 0; p < AMCC_PLANES; p++)
			if ((s2r_poll(s2r_reg(S2R_AMCC + n, AMCC_WAYS(p)),
				      AMCC_WAYS_DATA | AMCC_WAYS_TAG, want, 100000) &
			     (AMCC_WAYS_DATA | AMCC_WAYS_TAG)) != want)
				return false;
	return true;
}

/* Two banks of counters: a word a controller, then a word a plane of the first five */
static const struct {
	u32 ctrl, plane;
	u16 ctrl_mask, ctrl_mask_last;
	u8 plane_mask, plane_mask_last, planes_last;
} counter_banks[] = {
	{ 0x158000, 0x24000, 0xffff, 0xfff, 0xf, 0x3, 1 },
	{ 0x158800, 0x24800, 0xf, 0xf, 0x1, 0x1, 2 },
};

static u64 counters_was[2 * S2R_AMCCS * (1 + AMCC_PLANES)];
static bool counters_off;

static void counter_put(unsigned int i, void __iomem *r, u64 mask, bool back)
{
	if (back) {
		writeq(counters_was[i], r);
		return;
	}
	counters_was[i] = readq(r);
	writeq(counters_was[i] & ~mask, r);
}

static void counters(bool back)
{
	unsigned int b, n, p, i = 0;

	for (b = 0; b < ARRAY_SIZE(counter_banks); b++) {
		for (n = 0; n < S2R_AMCCS; n++)
			counter_put(i++, s2r_reg(S2R_AMCC + n, counter_banks[b].ctrl),
				    n < 5 ? counter_banks[b].ctrl_mask :
					    counter_banks[b].ctrl_mask_last, back);
		for (n = 0; n < 5; n++)
			for (p = 0; p < (n < 4 ? AMCC_PLANES : counter_banks[b].planes_last); p++)
				counter_put(i++, s2r_reg(S2R_AMCC + n,
							 0x40000 * p + counter_banks[b].plane),
					    n < 4 ? counter_banks[b].plane_mask :
						    counter_banks[b].plane_mask_last, back);
	}
}

void s2r_cache_off(void)
{
	counters_off = cache_set(false);
	if (counters_off) {
		counters(false);
	} else {
		/* half off: on again for the engine */
		s2r_note("the memory cache");
		cache_set(true);
	}
}

void s2r_cache_counters_back(void)
{
	if (counters_off)
		counters(true);
	counters_off = false;
}

void s2r_cache_on(void)
{
	if (!cache_set(true))
		pr_err("the memory cache is not on again\n");
}

/*
 * The SEP's DEV_DISABLE, as iBoot's halt sets it, only with the SEP off: its
 * driver has slept it and waited for the gate.
 */
static bool sep_disabled;

void s2r_sep_disable(void)
{
	void __iomem *r = s2r_word(PS_SEP);
	u32 v = readl(r);

	sep_disabled = !(v & PS_ACTUAL);
	if (!sep_disabled) {
		s2r_note("the SEP's gate");
		return;
	}
	writel(v | PS_DEV_DISABLE, r);
	s2r_poll(r, PS_BUSY, PS_BUSY, 1000);
}

void s2r_sep_enable(void)
{
	if (!sep_disabled)
		return;
	s2r_rmw(s2r_word(PS_SEP), PS_DEV_DISABLE, 0);
	s2r_poll(s2r_word(PS_SEP), PS_BUSY, 0, 10000);
	sep_disabled = false;
}

/* quiesceHW's row 7 leaves the GPU's blocks alone where both of these bits read set */
static bool gpu_left_alone(void)
{
	return (readl(s2r_reg(S2R_GPU_FLAGS, 0)) & GENMASK(19, 18)) == GENMASK(19, 18);
}

/* The voltage managers' enables off, in enableTVM's order (0xfffffe0009fb5998) */
void s2r_tvms_off(void)
{
	static const struct {
		u8 block;
		u32 off;
	} tvms[] = {
		{ S2R_TVM, 0x10000 }, { S2R_GPU_TVM, 0x1000 }, { S2R_TVM, 0x8000 },
		{ S2R_GPU_TVM, 0x0 }, { S2R_GPU_TVM, 0x400 }, { S2R_GPU_TVM, 0x800 },
		{ S2R_GPU_TVM, 0xc00 }, { S2R_TVM, 0x18000 }, { S2R_TVM, 0x0 },
	};
	bool gpu = !gpu_left_alone();
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tvms); i++) {
		void __iomem *r = s2r_reg(tvms[i].block, tvms[i].off);
		u32 v;

		if (tvms[i].block == S2R_GPU_TVM && !gpu)
			continue;
		v = readl(r);
		if (!(v & BIT(0)))
			continue;
		writel(v & ~BIT(0), r);
		s2r_poll(r + 0x250, BIT(1), 0, 2000);
	}
}

/* The fabric's and the DCS's performance states */
#define PERF_FABRIC	0x0
#define PERF_DCS	0x400
#define PERF_BUSY	BIT(31)

static bool perf_set(u32 off, u32 state)
{
	void __iomem *r = s2r_reg(S2R_PERF, off);

	s2r_rmw(r, 0xf, state);
	return !(s2r_poll(r, PERF_BUSY, 0, 10000) & PERF_BUSY);
}

void s2r_perf_low(void)
{
	bool ok = perf_set(PERF_FABRIC, 4);

	ok &= perf_set(PERF_DCS, 8);
	ok &= perf_set(PERF_FABRIC, 3);
	ok &= perf_set(PERF_DCS, 6);
	if (!ok)
		s2r_note("a performance state");
}

/* No PMP answers yet, so by hand as restoreHW does. With the PMP lost they stay low */
void s2r_perf_back(void)
{
	if (!perf_set(PERF_FABRIC, 4) || !perf_set(PERF_DCS, 8) || !perf_set(PERF_DCS, 10))
		pr_err("the fabric's or the DCS's performance state does not settle\n");
}

/* AFR, the GPU's firmware and CPU stopped by drm/asahi */
#define GPU_PM_C220	0xc220
#define AFR_MIN		GENMASK(19, 16)

static u32 afr_was, c220_was;
static bool afr_off;

void s2r_afr_off(void)
{
	void __iomem *r = s2r_word(PS_AFR);

	afr_off = !gpu_left_alone();
	if (!afr_off)
		return;
	c220_was = readl(s2r_reg(S2R_GPU_PM, GPU_PM_C220));
	afr_was = readl(r);
	writel(0, s2r_reg(S2R_GPU_PM, GPU_PM_C220));
	writel((afr_was & ~AFR_MIN) | FIELD_PREP(AFR_MIN, 4), r);
	s2r_poll(r, AFR_MIN, FIELD_PREP(AFR_MIN, 4), 10000);
	s2r_poll(r, PS_ACTUAL, FIELD_PREP(PS_ACTUAL, 4), 10000);
	writel(0, r);
	if (s2r_poll(r, PS_ACTUAL, 0, 10000) & PS_ACTUAL)
		s2r_note("AFR");
}

void s2r_afr_back(void)
{
	void __iomem *r = s2r_word(PS_AFR);

	if (!afr_off)
		return;
	writel(afr_was, r);
	s2r_poll(r, PS_ACTUAL, afr_was & PS_ACTUAL, 10000);
	writel(c220_was, s2r_reg(S2R_GPU_PM, GPU_PM_C220));
	afr_off = false;
}

/* The SoC's power estimator: bit 0 off at three words of each channel */
#define DPE_CHANNELS	14
#define DPE_CHANNEL(n)	(0x2400 + 0x400 * (n))

static const u16 dpe_regs[] = { 0x300, 0x0, 0x200 };
static u32 dpe_was[DPE_CHANNELS][ARRAY_SIZE(dpe_regs)];

void s2r_dpe_off(void)
{
	unsigned int n, i;

	for (n = 0; n < DPE_CHANNELS; n++) {
		for (i = 0; i < ARRAY_SIZE(dpe_regs); i++) {
			void __iomem *r = s2r_reg(S2R_SOC_DPE, DPE_CHANNEL(n) + dpe_regs[i]);

			dpe_was[n][i] = readl(r);
			writel(dpe_was[n][i] & ~BIT(0), r);
		}
	}
}

void s2r_dpe_back(void)
{
	unsigned int n, i;

	for (n = 0; n < DPE_CHANNELS; n++)
		for (i = ARRAY_SIZE(dpe_regs); i--;)
			writel(dpe_was[n][i],
			       s2r_reg(S2R_SOC_DPE, DPE_CHANNEL(n) + dpe_regs[i]));
}

/* quiesceHW's rows 10 and 11: two words out of the auto-gating, five clocks on the crystal */
#define CLOCK_BUSY	BIT(30)

static const u16 gated_regs[] = { 0x1f8, 0x210 };
static const u16 clock_regs[] = { 0x70, 0x78, 0x74, 0x68, 0x64 };
static u32 gated_was[ARRAY_SIZE(gated_regs)], clocks_was[ARRAY_SIZE(clock_regs)];

void s2r_clocks_park(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gated_regs); i++) {
		void __iomem *r = s2r_reg(S2R_PMGR0, gated_regs[i]);

		gated_was[i] = readl(r);
		writel(gated_was[i] & ~PS_AUTO, r);
		s2r_poll(r, PS_ACTUAL, FIELD_PREP(PS_ACTUAL, gated_was[i] & PS_TARGET), 1000);
	}
	for (i = 0; i < ARRAY_SIZE(clock_regs); i++) {
		void __iomem *r = s2r_reg(S2R_CLOCKS, clock_regs[i]);

		clocks_was[i] = readl(r);
		writel((clocks_was[i] & 0x70ffffff) | BIT(31), r);
		if (s2r_poll(r, CLOCK_BUSY, 0, 1000) & CLOCK_BUSY)
			s2r_note("a clock's switch");
	}
}

void s2r_clocks_back(void)
{
	unsigned int i;

	for (i = ARRAY_SIZE(clock_regs); i--;) {
		void __iomem *r = s2r_reg(S2R_CLOCKS, clock_regs[i]);

		writel(clocks_was[i], r);
		s2r_poll(r, CLOCK_BUSY, 0, 1000);
	}
	for (i = ARRAY_SIZE(gated_regs); i--;)
		writel(gated_was[i], s2r_reg(S2R_PMGR0, gated_regs[i]));
}

/* The entries that keep parts of the fabric awake */
#define KEEPALIVE_N	35
#define KEEPALIVE(i)	(0x44 * (i))

static const u8 keepalive_blocks[] = { S2R_KEEPALIVE0, S2R_KEEPALIVE1 };
static u32 keepalive_was[ARRAY_SIZE(keepalive_blocks)][KEEPALIVE_N];

void s2r_keepalive_off(void)
{
	unsigned int b, i;

	for (b = 0; b < ARRAY_SIZE(keepalive_blocks); b++) {
		for (i = 0; i < KEEPALIVE_N; i++) {
			void __iomem *r = s2r_reg(keepalive_blocks[b], KEEPALIVE(i));

			keepalive_was[b][i] = readl(r);
			writel(0, r);
		}
	}
}

void s2r_keepalive_back(void)
{
	unsigned int b, i;

	for (b = 0; b < ARRAY_SIZE(keepalive_blocks); b++)
		for (i = 0; i < KEEPALIVE_N; i++)
			writel(keepalive_was[b][i], s2r_reg(keepalive_blocks[b], KEEPALIVE(i)));
}

/*
 * What stays powered must raise nothing: the error interrupts of the PMP's, the
 * MTP's and the AOP's DARTs masked and acknowledged, the AOP pins' pending ones
 * acknowledged. apple-dart puts the masks back.
 */
void s2r_errors_mask(void)
{
	static const u8 darts[] = { S2R_PMP_DART, S2R_MTP_DART, S2R_AOP_DART };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(darts); i++) {
		writel(~0U, s2r_reg(darts[i], 0x104));
		writel(readl(s2r_reg(darts[i], 0x100)), s2r_reg(darts[i], 0x100));
		writel(~0U, s2r_reg(darts[i], 0x704));
	}
	for (i = 0; i < 4; i++)
		writel(~0U, s2r_reg(S2R_AOP_PINS, 0x900 + 4 * i));
}

/*
 * The AP's pins: a sleep resets them, the pin controller has none of its own,
 * and the ANS's flash link does not come up without them. macOS puts every one
 * back right before the ANS runs. Written as it reads, then as it was, its lock
 * last. The ADT's no-restore-gpio-pins are neither read nor written.
 */
#define PINS_N			200
#define PINS_SKIP_FIRST		190
#define PINS_SKIP_LAST		192
#define PINS_PERST_FIRST	4	/* ports 0 to 3: pcie-apple's resume releases them */
#define PINS_PERST_LAST		7
#define PINS_CTL		0xc48
#define PINS_IRQ(group, w)	(0x800 + 0x40 * (group) + 4 * (w))
#define PINS_IRQ_GROUPS		7
#define PIN_DATA		BIT(0)
#define PIN_MODE		GENMASK(3, 1)
#define PIN_MODE_OUT		1
#define PIN_LOCK		BIT(21)

static u32 pins_was[PINS_N];

static bool pin_skipped(unsigned int pin)
{
	return pin >= PINS_SKIP_FIRST && pin <= PINS_SKIP_LAST;
}

/* ->begin, with the pins' domain still on */
int s2r_pins_save(void)
{
	unsigned int pin;

	if (!s2r_ps_is_on(readl(s2r_word(PS_GPIO))))
		return -EBUSY;
	for (pin = 0; pin < PINS_N; pin++)
		if (!pin_skipped(pin))
			pins_was[pin] = readl(s2r_reg(S2R_PINS, 4 * pin));
	return 0;
}

void s2r_pins_back(void)
{
	unsigned int pin, g, w;

	/* on at ->enter, and so by s2r_ps_back(): only if that failed */
	s2r_gpio_on();
	if (!s2r_ps_is_on(readl(s2r_word(PS_GPIO)))) {
		pr_err("the pins are not put back, their domain is off: the disk may not start\n");
		return;
	}
	writel(1, s2r_reg(S2R_PINS, PINS_CTL));
	for (g = 0; g < PINS_IRQ_GROUPS; g++)
		for (w = 0; w < DIV_ROUND_UP(PINS_N, 32); w++)
			writel(~0U, s2r_reg(S2R_PINS, PINS_IRQ(g, w)));
	for (pin = 0; pin < PINS_N; pin++) {
		void __iomem *r = s2r_reg(S2R_PINS, 4 * pin);
		u32 was = pins_was[pin];

		if (pin_skipped(pin))
			continue;
		if (pin >= PINS_PERST_FIRST && pin <= PINS_PERST_LAST &&
		    FIELD_GET(PIN_MODE, was) == PIN_MODE_OUT)
			was &= ~PIN_DATA;
		writel(readl(r), r);
		if (was & PIN_LOCK)
			writel(was & ~PIN_LOCK, r);
		writel(was, r);
	}
}
