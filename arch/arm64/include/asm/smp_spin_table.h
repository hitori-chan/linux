/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The parked CPUs of Apple's SoCs over a suspend to RAM, for
 * drivers/soc/apple/s2ram/: the boot CPU's last step, with interrupts off.
 */
#ifndef __ASM_SMP_SPIN_TABLE_H
#define __ASM_SMP_SPIN_TABLE_H

#include <linux/cpumask.h>
#include <linux/types.h>

/*
 * @last runs on each parked CPU that smp_spin_table_wake_parked() wakes, with
 * the CYC_OVRD it had before it parked, and never returns.
 */
void smp_spin_table_set_last(void (*last)(unsigned int cpu, u64 cyc_ovrd));
void smp_spin_table_wake_parked(const struct cpumask *cpus);

/*
 * The power went: every CPU but this one is in reset. Brought up again each
 * goes through @start, its release address set, in place of the parked WFI.
 */
void smp_spin_table_lost(void (*start)(unsigned int cpu));

#endif
