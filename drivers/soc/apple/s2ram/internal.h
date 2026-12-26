/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Suspend to RAM on Apple's T6034: what its files share
 *
 * core.c has the order of both ways. Everything here runs on the boot CPU with
 * interrupts off and every other CPU down, unless it says otherwise.
 */
#ifndef APPLE_S2RAM_INTERNAL_H_
#define APPLE_S2RAM_INTERNAL_H_

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/soc/apple/s2ram.h>
#include <linux/types.h>

#define S2R_CLUSTERS		3	/* E, P0, P1 */
#define S2R_CLUSTER_E		0
#define S2R_CLUSTER_P0		1
#define S2R_CLUSTER_P1		2
#define S2R_AMCCS		6
#define S2R_SPMI_BUSES		6

/* The SoC's blocks, t603x.c */
enum s2r_block {
	S2R_PMGR0,
	S2R_PMGR1,
	S2R_MINI,
	S2R_GPU_PM,
	S2R_DISP_RET,
	S2R_CLU,
	S2R_PWRGATE,
	S2R_VOLMAN,
	S2R_CPU_START,
	S2R_TVM,
	S2R_GPU_TVM,
	S2R_KEEPALIVE0,
	S2R_KEEPALIVE1,
	S2R_CLOCKS,
	S2R_NCO,
	S2R_SOC_DPE,
	S2R_PERF,
	S2R_PMP_ASC,
	S2R_PMP_SRAM,
	S2R_PTD,
	S2R_PMP_DART,
	S2R_MTP_DART,
	S2R_AOP_DART,
	S2R_AOP_PINS,
	S2R_SIO,
	S2R_WAKE,
	S2R_APWD,
	S2R_GPU_FLAGS,
	S2R_COMMIT,
	S2R_PINS,
	S2R_PCIE_CFG,
	S2R_PCIE_PORT0,
	S2R_PCIE_PORT1,
	S2R_PCIE_AXI2AF,
	S2R_PCIE_PHY,
	S2R_PCIE_PHY0,
	S2R_PCIE_PHY1,
	S2R_PCIE_AUS4L,
	S2R_PCIE_CLKGEN,
	S2R_SPMI,
	S2R_ACC = S2R_SPMI + S2R_SPMI_BUSES,
	S2R_DVFM = S2R_ACC + S2R_CLUSTERS,
	S2R_AMCC = S2R_DVFM + S2R_CLUSTERS,
	S2R_NR_BLOCKS = S2R_AMCC + S2R_AMCCS
};

extern void __iomem *s2r_io[S2R_NR_BLOCKS];

int s2r_map(void);

static inline void __iomem *s2r_reg(unsigned int block, u32 off)
{
	return s2r_io[block] + off;
}

/* A PMGR power word as the tables have it: its block and its offset there */
#define S2R_WORD(block, off)	((block) << 24 | (off))
#define PMGR0(off)		S2R_WORD(S2R_PMGR0, off)
#define PMGR1(off)		S2R_WORD(S2R_PMGR1, off)
#define MINI(off)		S2R_WORD(S2R_MINI, off)
#define GPU_PM(off)		S2R_WORD(S2R_GPU_PM, off)

#define PS_TARGET		GENMASK(3, 0)
#define PS_ACTUAL		GENMASK(7, 4)
#define PS_FLAGS		GENMASK(9, 8)
#define PS_DEV_DISABLE		BIT(10)
#define PS_BUSY			BIT(11)
#define PS_MIN			GENMASK(19, 16)
#define PS_AUTO			BIT(28)
#define PS_RESET		BIT(31)
#define PS_ON			0xf

static inline void __iomem *s2r_word(u32 word)
{
	return s2r_reg(word >> 24, word & GENMASK(23, 0));
}

/* What a run of power words needs at the wake */
enum s2r_words_kind {
	S2R_RAISE = 1,	/* on again if the sleep took it */
	S2R_CLU_PS,	/* the same, behind the clusters of the displays and the ANE */
	S2R_NUB,	/* always on: no sleep takes it */
};

struct s2r_words {
	u32 word;
	u8 stride;
	u8 n;
	u8 kind;
};

/* each table ends with a zero */
extern const struct s2r_words s2r_ps_words[];
extern const u32 s2r_auto_words[];
extern const u32 s2r_off_words[];
extern const u32 s2r_usb_words[];
extern const u32 s2r_panel_words[];

/* power words of their own steps */
#define PS_APCIE_GP		PMGR0(0x108)
#define PS_APCIE_GE		PMGR0(0x110)
#define PS_APCIE_ST		PMGR0(0x118)
#define PS_APCIE_SYS_GP		PMGR0(0x158)
#define PS_DISP_SYS		PMGR0(0x200)
#define PS_SIO_CPU		PMGR0(0x210)
#define PS_DISP_FE		PMGR0(0x298)
#define PS_DISP_CPU		PMGR0(0x2a0)
#define PS_APCIE_SYS_GE		PMGR0(0x540)
#define PS_ANS			PMGR0(0x550)
#define PS_APCIE_SYS_ST		PMGR0(0x560)
#define PS_APCIE_SYS_ST1	PMGR0(0x570)
#define PS_APCIE_PHY_SW		PMGR0(0x580)
#define PS_SEP			PMGR0(0xc00)
#define PS_GPIO			PMGR1(0x160)
#define PS_PMP			PMGR1(0x550)
#define PS_PMP_SRAM		PMGR1(0x560)
#define PS_AFR			GPU_PM(0x100)
#define PS_GFX			GPU_PM(0x110)

/* The power clusters' words: E's, P0's, P1's, the ANE's, the displays' */
#define CLU(k)			(4 * (k))
#define CLU_ENGINE(k)		(0x2000 + 4 * (k))
#define CLU_ANE			3
#define CLU_DISP_INT		4
#define CLU_DISP_EXT		5
#define CLU_NR			6
#define CLU_STATE		GENMASK(3, 0)
#define CLU_BUSY		BIT(4)
#define CLU_EVENT		BIT(5)	/* write 1 to clear */

/* core.c */
u64 s2r_ticks(unsigned int us);
u32 s2r_poll(void __iomem *r, u32 mask, u32 val, unsigned int us);
void s2r_note(const char *what);

static inline void s2r_rmw(void __iomem *r, u32 clr, u32 set)
{
	writel((readl(r) & ~clr) | set, r);
}

/* power.c */
int s2r_ps_init(void);
bool s2r_ps_wait(void __iomem *r, u32 state);
bool s2r_ps_lower(u32 word);
bool s2r_ps_set_off(u32 word, u32 on, u32 off);
bool s2r_ps_is_on(u32 v);
void s2r_gpio_on(void);
void s2r_pwrgate_on(void);
void s2r_ps_save(void);
void s2r_ps_back(void);
void s2r_tr_note(void);
void s2r_tr_words(unsigned int arm);
void s2r_autos_on(void);
void s2r_panel_off(void);
void s2r_display_off(void);
void s2r_display_clusters_off(void);
void s2r_last_words_off(void);
void s2r_usb_off(void);

/* soc.c */
void s2r_volman_ack(void);
void s2r_audio_clocks_park(void);
void s2r_audio_clocks_back(void);
void s2r_sio_stop(void);
void s2r_cache_off(void);
void s2r_cache_counters_back(void);
void s2r_cache_on(void);
void s2r_sep_disable(void);
void s2r_sep_enable(void);
void s2r_tvms_off(void);
void s2r_perf_low(void);
void s2r_perf_back(void);
void s2r_afr_off(void);
void s2r_afr_back(void);
void s2r_dpe_off(void);
void s2r_dpe_back(void);
void s2r_clocks_park(void);
void s2r_clocks_back(void);
void s2r_keepalive_off(void);
void s2r_keepalive_back(void);
void s2r_errors_mask(void);
int s2r_pins_save(void);
void s2r_pins_back(void);

/* spmi.c */
void s2r_spmi_ack(void);
void s2r_spmi_quiet(void);
void s2r_spmi_back(void);
bool s2r_alarm_rang(void);
u32 s2r_alarm_in(void);
void s2r_alarm_keep(void);
void s2r_alarm_soon(void);
void s2r_alarm_back(void);
void s2r_wake_mask_set(void);
void s2r_wake_mask_back(void);
void s2r_wake_look(void);
void s2r_wake_print(const char *what);

/* cpu.c */
int s2r_cpu_init(void);
bool s2r_cpus_online(void);
void s2r_cpu_prepare(void);
void s2r_cpu_boot_slot(void);
void s2r_clusters_save(void);
void s2r_clusters_cut(void);
void s2r_acc_quiet(unsigned int k);
void s2r_clusters_off(void);
void __noreturn s2r_commit(void);
void s2r_clusters_back(void);
void s2r_cpus_lost(void);

/* pcie.c */
void s2r_pcie_off(void);
void s2r_pcie_phy_sw_back(void);
void s2r_pcie_taken(void);

/* pmp.c */
#define PSREQ_P0		BIT_ULL(11)	/* the CPU clusters' requests of the PMP */
#define PSREQ_P1		BIT_ULL(12)
int s2r_pmp_begin(void);
bool s2r_pmp_ready(void);
void s2r_pmp_withdraw(void);
void s2r_pmp_sleep(void);
void s2r_pmp_request(u64 blocks);
void s2r_pmp_words_on(void);
bool s2r_pmp_powered(void);
void s2r_pmp_taken(void);

#endif /* APPLE_S2RAM_INTERNAL_H_ */
