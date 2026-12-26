// SPDX-License-Identifier: GPL-2.0-only
/*
 * Suspend to RAM on Apple's T6034: the PMGR's power words
 *
 * genpd has taken down what Linux has a domain for and no use of. The rest, and
 * what firmware left on, goes here, and all that was on is raised again at the
 * wake, before any driver runs.
 */

#define pr_fmt(fmt) "apple_s2ram: " fmt

#include <linux/bitfield.h>
#include <linux/kernel.h>
#include <linux/printk.h>
#include <linux/slab.h>

#include "internal.h"

/* cleared by every write of a target: no setting, or a flag, which a 1 clears */
#define PS_CLR		(PS_RESET | PS_AUTO | PS_MIN | GENMASK(12, 8) | PS_TARGET)
#define PS_PASSES	3

static struct s2r_ps {
	void __iomem *r;
	u32 word;
	u32 was;
	u8 kind;
} *s2r_ps;
static unsigned int s2r_ps_n;

static u32 s2r_clu_was[CLU_NR];
static u32 s2r_disp_ret_was[2];

#define DISP_RET_GATE	0x0	/* DISP_CPU's retention */
#define DISP_RET_MEM	0x24	/* its memory groups */

int __init s2r_ps_init(void)
{
	const struct s2r_words *w;
	unsigned int i, n = 0;

	for (w = s2r_ps_words; w->kind; w++)
		n += w->n;
	s2r_ps = kcalloc(n, sizeof(*s2r_ps), GFP_KERNEL);
	if (!s2r_ps)
		return -ENOMEM;
	for (w = s2r_ps_words; w->kind; w++) {
		for (i = 0; i < w->n; i++) {
			struct s2r_ps *p = &s2r_ps[s2r_ps_n++];

			p->word = w->word + i * w->stride;
			p->r = s2r_word(p->word);
			p->kind = w->kind;
		}
	}
	return 0;
}

/* the actual state, awaited 5 ms */
bool s2r_ps_wait(void __iomem *r, u32 state)
{
	return FIELD_GET(PS_ACTUAL, s2r_poll(r, PS_ACTUAL, FIELD_PREP(PS_ACTUAL, state), 5000)) ==
	       state;
}

/*
 * On: its target, no reset and no disable bit, and its actual state or the
 * auto-gating, under which a domain that nothing uses reads 0 and comes on by an
 * access. macOS's _setPSLevel (rda KC_PMGR_273 0xfffffe0009be3df0) takes such a
 * word as on too.
 */
bool s2r_ps_is_on(u32 v)
{
	return (v & PS_TARGET) == PS_ON && !(v & (PS_RESET | BIT(30) | PS_DEV_DISABLE)) &&
	       ((v & PS_AUTO) || FIELD_GET(PS_ACTUAL, v) == PS_ON);
}

/* Off: out of the auto-gating first, its state settled. False if it does not go off */
bool s2r_ps_lower(u32 word)
{
	void __iomem *r = s2r_word(word);
	u32 v = readl(r);

	if (!(v & (PS_TARGET | PS_ACTUAL)))
		return true;
	if ((v & PS_AUTO) && (v & PS_ACTUAL)) {
		v &= ~(PS_AUTO | PS_FLAGS | PS_BUSY);
		writel(v, r);
		s2r_ps_wait(r, v & PS_TARGET);
	}
	writel((v & ~(PS_AUTO | PS_BUSY | PS_TARGET)) | PS_FLAGS, r);
	if (!s2r_ps_wait(r, 0))
		return false;
	s2r_poll(r, PS_BUSY, 0, 1000);
	return true;
}

/* Off by two whole words, @on first if not 0. False if it does not go off */
bool s2r_ps_set_off(u32 word, u32 on, u32 off)
{
	void __iomem *r = s2r_word(word);

	if (!(readl(r) & (PS_TARGET | PS_ACTUAL)))
		return true;
	if (on) {
		writel(on, r);
		s2r_ps_wait(r, PS_ON);
	}
	writel(off, r);
	if (!s2r_ps_wait(r, 0))
		return false;
	s2r_poll(r, PS_BUSY, 0, 1000);
	return true;
}

/*
 * The pins' domain, which genpd has off by then: with it off a read of a pin
 * stalls the core.
 */
void s2r_gpio_on(void)
{
	void __iomem *r = s2r_word(PS_GPIO);
	u32 v = readl(r);

	if (FIELD_GET(PS_ACTUAL, v) == PS_ON)
		return;
	writel((v & ~(PS_DEV_DISABLE | BIT(12) | PS_AUTO | PS_FLAGS | PS_TARGET)) | PS_ON, r);
	s2r_poll(r, PS_ACTUAL, PS_ACTUAL, 1000);
}

/*
 * The enable of the SoC's power gates, which the always-on engine's programs
 * need and macOS's restoreHW sets at every wake (AppleT6031PMGR_273
 * 0xfffffe0009fb4808). Set before anything goes off, and left set.
 */
void s2r_pwrgate_on(void)
{
	s2r_rmw(s2r_reg(S2R_PWRGATE, 0x0), 0, BIT(31));
	s2r_rmw(s2r_reg(S2R_PWRGATE, 0x40), 0, BIT(31));
}

/*
 * The always-on engine's sleep program waits for these words' actual state,
 * without a limit: on, then under the auto-gating. The last event of the
 * clusters that are not the CPUs' goes with them.
 */
void s2r_autos_on(void)
{
	const u32 *w;
	unsigned int i;

	for (w = s2r_auto_words; *w; w++) {
		void __iomem *r = s2r_word(*w);
		u32 v = readl(r) & ~(PS_AUTO | BIT(12) | GENMASK(10, 8) | PS_TARGET);

		writel(v | PS_ON, r);
		s2r_ps_wait(r, PS_ON);
		writel(v | PS_ON | PS_AUTO, r);
	}
	for (i = CLU_ANE; i < CLU_NR; i++) {
		void __iomem *r = s2r_reg(S2R_CLU, CLU(i));
		u32 v = readl(r);

		if (v & CLU_EVENT)
			writel(v, r);
	}
}

/*
 * The panel's words, no domain of Linux's: the DCP's firmware leaves them on. A
 * child's gate closes only while its parent runs, so they go before DISP_FE.
 * Without this DISP_INT's cluster stays busy for good.
 */
void s2r_panel_off(void)
{
	const u32 *w;

	for (w = s2r_panel_words; *w; w++) {
		bool off = s2r_ps_lower(*w);

		if (s2r_poll(s2r_word(*w), PS_BUSY, 0, 5000) & PS_BUSY)
			off = false;
		if (!off)
			s2r_note("a word of the panel's");
	}
}

/*
 * The display, its DCP stopped: DISP_CPU's retention off, then its words, as
 * genpd has them (pmgr-pwrstate.c); the always-on PMP report keeps genpd from
 * it. The cluster goes with the others: s2r_display_clusters_off().
 */
void s2r_display_off(void)
{
	static const u32 words[] = { PS_DISP_FE, PS_DISP_CPU, PS_DISP_SYS };
	unsigned int i;

	s2r_rmw(s2r_reg(S2R_DISP_RET, DISP_RET_GATE), 0, GENMASK(1, 0));
	s2r_rmw(s2r_reg(S2R_DISP_RET, DISP_RET_MEM), GENMASK(1, 0), 0);
	for (i = 0; i < ARRAY_SIZE(words); i++) {
		void __iomem *r = s2r_word(words[i]);

		s2r_rmw(r, PS_AUTO | PS_FLAGS | PS_TARGET, 0);
		if (s2r_poll(r, PS_ACTUAL, 0, 10000) & PS_ACTUAL)
			s2r_note("a word of the display's");
	}
}

/* The ANE's and the displays' clusters, right after the CPUs' */
void s2r_display_clusters_off(void)
{
	void __iomem *r = s2r_reg(S2R_CLU, CLU(CLU_ANE));

	writel(0, r);
	s2r_poll(r, CLU_BUSY, 0, 2000);
	r = s2r_reg(S2R_CLU, CLU(CLU_DISP_INT));
	if (readl(r)) {
		writel(CLU_EVENT, r);
		s2r_poll(r, CLU_BUSY, 0, 5000);
	}
	r = s2r_reg(S2R_CLU, CLU(CLU_DISP_EXT));
	if (readl(r) & ~CLU_EVENT) {
		writel(0, r);
		s2r_poll(r, CLU_BUSY, 0, 5000);
	}
}

/* What is still up and has to be off for the commit */
void s2r_last_words_off(void)
{
	const u32 *w;

	for (w = s2r_off_words; *w; w++)
		if (!s2r_ps_lower(*w))
			s2r_note("one of the last power words");
}

/*
 * The USB-C ports that a cable keeps on, before the SMC is told of the sleep, so
 * that none of them holds VDD_CIO through it: s2r_last_words_off() would take the
 * same words down after it.
 */
void s2r_usb_off(void)
{
	const u32 *w;

	for (w = s2r_usb_words; *w; w++)
		if (!s2r_ps_lower(*w))
			s2r_note("a USB-C port's power word");
}

/* ->enter: every word as the wake is to find it, genpd's own changes made */
void s2r_ps_save(void)
{
	unsigned int i;

	for (i = 0; i < s2r_ps_n; i++)
		s2r_ps[i].was = readl(s2r_ps[i].r);
	for (i = 0; i < CLU_NR; i++)
		s2r_clu_was[i] = readl(s2r_reg(S2R_CLU, CLU(i)));
	s2r_disp_ret_was[0] = readl(s2r_reg(S2R_DISP_RET, DISP_RET_GATE));
	s2r_disp_ret_was[1] = readl(s2r_reg(S2R_DISP_RET, DISP_RET_MEM));
}

/* Was on, and the sleep took its target, its auto-gating or its state */
static bool s2r_ps_lost(u32 was, u32 now)
{
	if (!(was & PS_TARGET))
		return false;
	if (((was ^ now) & (PS_TARGET | PS_AUTO)) || (now & (PS_RESET | PS_DEV_DISABLE)))
		return true;
	/* one on an outer clock may never read its target: as before the sleep will do */
	return !(was & PS_AUTO) && ((was ^ now) & PS_ACTUAL) &&
	       FIELD_GET(PS_ACTUAL, now) != FIELD_GET(PS_TARGET, was);
}

static void s2r_ps_raise(void __iomem *r, u32 was)
{
	u32 v = (readl(r) & ~PS_CLR) | (was & (PS_TARGET | PS_MIN));

	if (!(was & PS_AUTO) || (was & PS_ACTUAL)) {
		writel(v, r);
		s2r_poll(r, PS_ACTUAL, FIELD_PREP(PS_ACTUAL, was & PS_TARGET), 1000);
	}
	if (was & PS_AUTO)
		writel(v | PS_AUTO, r);
}

/* In the table's order, again while one is not on: a parent may answer late */
static void s2r_ps_words_back(u8 kind)
{
	unsigned int i, pass, late = 0;
	u32 word = 0;

	for (pass = 0; pass < PS_PASSES; pass++) {
		late = 0;
		for (i = 0; i < s2r_ps_n; i++) {
			struct s2r_ps *p = &s2r_ps[i];

			if (p->kind != kind || !s2r_ps_lost(p->was, readl(p->r)))
				continue;
			s2r_ps_raise(p->r, p->was);
			if (s2r_ps_lost(p->was, readl(p->r)) && !late++)
				word = p->word;
		}
		if (!late)
			return;
	}
	pr_err("%u power words not on after the sleep, the first %u+%#lx: %#010x\n", late,
	       word >> 24, word & GENMASK(23, 0), readl(s2r_word(word)));
}

/*
 * The AOP's and the MTP's: no program of the engine writes them. One that is off
 * all the same has lost its firmware, but an access to its block ends, where the
 * MTP's mailbox would hang the core.
 */
static void s2r_nub_back(void)
{
	unsigned int i, n = 0;

	for (i = 0; i < s2r_ps_n; i++) {
		struct s2r_ps *p = &s2r_ps[i];
		u32 now;

		if (p->kind != S2R_NUB || !(p->was & PS_TARGET))
			continue;
		now = readl(p->r);
		if ((now & PS_TARGET) &&
		    ((p->was & PS_AUTO) || !(p->was & PS_ACTUAL) || (now & PS_ACTUAL)))
			continue;
		s2r_ps_raise(p->r, p->was);
		n++;
	}
	if (n)
		pr_err("the sleep took %u of the AOP's and the MTP's power words\n", n);
}

/*
 * The wake, before anything else of the SoC is touched. genpd does not see that
 * the power went, so each word that was on is raised as it was.
 */
void s2r_ps_back(void)
{
	unsigned int i;

	s2r_pwrgate_on();
	s2r_nub_back();
	s2r_pcie_phy_sw_back();
	s2r_ps_words_back(S2R_RAISE);
	s2r_pmp_words_on();
	for (i = CLU_ANE; i < CLU_NR; i++) {
		void __iomem *r = s2r_reg(S2R_CLU, CLU(i));

		if (!(s2r_clu_was[i] & CLU_STATE) || (readl(r) & CLU_STATE))
			continue;
		writel(CLU_STATE, r);
		s2r_poll(r, CLU_BUSY, 0, 5000);
		writel(CLU_STATE | CLU_EVENT, r);
	}
	s2r_ps_words_back(S2R_CLU_PS);
	/* DISP_CPU's retention once its domain is on, as pmgr-pwrstate.c has it */
	writel(s2r_disp_ret_was[0], s2r_reg(S2R_DISP_RET, DISP_RET_GATE));
	writel(s2r_disp_ret_was[1], s2r_reg(S2R_DISP_RET, DISP_RET_MEM));
}

/* [tr] ->prepare: the words before the noirq phase. ->enter saves its own over them */
void s2r_tr_note(void)
{
	unsigned int i;

	for (i = 0; i < s2r_ps_n; i++)
		s2r_ps[i].was = readl(s2r_ps[i].r);
}

static bool tr_taken(const struct s2r_ps *p)
{
	return (readl(p->r) & PS_TARGET) < (p->was & PS_TARGET);
}

/* [tr] not the GPU's, which only its PMP may raise, nor what no sleep takes */
static bool tr_may_raise(const struct s2r_ps *p)
{
	return p->kind != S2R_NUB && p->word >> 24 != S2R_GPU_PM;
}

/*
 * [tr] ->prepare_late: what the noirq phase took, in the log as block:offset, and by @arm on again:
 * 2 the pins' domain, 3 the ANS's too, 4 all of it
 */
void s2r_tr_words(unsigned int arm)
{
	unsigned int i, pass, len = 0, taken = 0, left = 0;
	static char line[160];

	for (i = 0; i < s2r_ps_n; i++) {
		struct s2r_ps *p = &s2r_ps[i];

		if (!tr_taken(p))
			continue;
		taken++;
		len += scnprintf(line + len, sizeof(line) - len, " %u:%#lx", p->word >> 24,
				 p->word & GENMASK(23, 0));
		if (len < sizeof(line) - 16)
			continue;
		pr_info("[tr] taken:%s\n", line);
		len = 0;
	}
	if (len)
		pr_info("[tr] taken:%s\n", line);

	if (arm >= 2)
		s2r_gpio_on();
	for (pass = 0; arm >= 3 && pass < PS_PASSES; pass++) {
		for (i = 0; i < s2r_ps_n; i++) {
			struct s2r_ps *p = &s2r_ps[i];

			if (!tr_may_raise(p) || (arm == 3 && p->word != PS_ANS))
				continue;
			if (tr_taken(p))
				s2r_ps_raise(p->r, p->was);
		}
	}
	for (i = 0; i < s2r_ps_n; i++)
		left += tr_taken(&s2r_ps[i]);
	pr_info("[tr] arm %u: the noirq phase took %u words, %u of them back on; ps_gpio %#010x, ps_ans %#010x, ps_sep %#010x\n",
		arm, taken, taken - left, readl(s2r_word(PS_GPIO)), readl(s2r_word(PS_ANS)),
		readl(s2r_word(PS_SEP)));
}

/* The USB-C blocks hold VDD_CIO, as macOS's syncVddCioState computes pmVC */
u32 apple_s2ram_vdd_cio(void)
{
	unsigned int i;

	if (!s2r_io[S2R_MINI])
		return 0x101;
	for (i = 0; i < 4; i++)
		if ((readl(s2r_word(MINI(0xd0 + 8 * i))) & PS_TARGET) == PS_ON)
			return 0x101;
	return 0x100;
}
EXPORT_SYMBOL_GPL(apple_s2ram_vdd_cio);

/*
 * The GPU's words after a sleep, before drm/asahi or the PMP's report touches
 * anything of it: genpd kept them on, and what is on is the engine's doing.
 */
bool apple_s2ram_gfx_on(void)
{
	return s2r_io[S2R_GPU_PM] && s2r_ps_is_on(readl(s2r_word(PS_AFR))) &&
	       s2r_ps_is_on(readl(s2r_word(PS_GFX)));
}
EXPORT_SYMBOL_GPL(apple_s2ram_gfx_on);

/*
 * The engine leaves GFX's auto-gating off and genpd sets it at a power-on alone.
 * Only once the firmware runs: a GFX that gated with its CPU stopped could lose
 * what the driver has put back.
 */
void apple_s2ram_gfx_auto(void)
{
	u32 v;

	if (!s2r_io[S2R_GPU_PM])
		return;
	v = readl(s2r_word(PS_GFX));
	if (!(v & PS_AUTO) && s2r_ps_is_on(v))
		writel((v & ~PS_FLAGS) | PS_AUTO, s2r_word(PS_GFX));
}
EXPORT_SYMBOL_GPL(apple_s2ram_gfx_auto);

bool apple_s2ram_gfx_off(void)
{
	return s2r_io[S2R_GPU_PM] && !(readl(s2r_word(PS_GFX)) & PS_ACTUAL);
}
EXPORT_SYMBOL_GPL(apple_s2ram_gfx_off);
