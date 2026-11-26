/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The Apple SoC package power limiter's actors: the blocks whose energy it
 * sums and whose power it holds under a limit, and the meters whose energy it
 * only sums (drivers/powercap/apple_package.c).
 */

#ifndef _LINUX_SOC_APPLE_PACKAGE_H_
#define _LINUX_SOC_APPLE_PACKAGE_H_

#include <linux/cpumask.h>
#include <linux/err.h>
#include <linux/types.h>

struct apple_package_actor;

/**
 * struct apple_package_actor_ops - an actor's callbacks
 * @energy_uj:     the block's energy so far, in uJ, counting up; called in
 *                 process context
 * @set_target_mw: a GPU's power target in mW, by the firmware's measure;
 *                 U32_MAX lifts it. Unused for a CPU cluster, whose limit is
 *                 a cpufreq maximum on its policy, and for a meter.
 */
struct apple_package_actor_ops {
	int (*energy_uj)(void *data, u64 *uj);
	void (*set_target_mw)(void *data, u32 mw);
};

#if IS_ENABLED(CONFIG_APPLE_PACKAGE_LIMIT)
struct apple_package_actor *apple_package_add_cpu(const struct cpumask *cpus,
						  const struct apple_package_actor_ops *ops,
						  void *data);
struct apple_package_actor *apple_package_add_gpu(u32 max_mw,
						  const struct apple_package_actor_ops *ops,
						  void *data);
struct apple_package_actor *apple_package_add_meter(const char *name, u32 clamp_mw,
						    const struct apple_package_actor_ops *ops,
						    void *data);
void apple_package_remove(struct apple_package_actor *actor);
void apple_package_set_profile_limit(u64 uw);
#else
static inline struct apple_package_actor *
apple_package_add_cpu(const struct cpumask *cpus,
		      const struct apple_package_actor_ops *ops, void *data)
{
	return NULL;
}

static inline struct apple_package_actor *
apple_package_add_gpu(u32 max_mw, const struct apple_package_actor_ops *ops,
		      void *data)
{
	return NULL;
}

static inline struct apple_package_actor *
apple_package_add_meter(const char *name, u32 clamp_mw,
			const struct apple_package_actor_ops *ops, void *data)
{
	return NULL;
}

static inline void apple_package_remove(struct apple_package_actor *actor) {}
static inline void apple_package_set_profile_limit(u64 uw) {}
#endif

#endif
