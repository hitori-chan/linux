/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _APPLE_PMGR_PWRSTATE_H
#define _APPLE_PMGR_PWRSTATE_H

#include <linux/types.h>

struct generic_pm_domain;

#ifdef CONFIG_APPLE_PMGR_PWRSTATE
bool apple_pmgr_ps_parents_on(struct generic_pm_domain *genpd);
#else
static inline bool apple_pmgr_ps_parents_on(struct generic_pm_domain *genpd)
{
	return true;
}
#endif

#endif
