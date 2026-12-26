// SPDX-License-Identifier: GPL-2.0-only

#include <linux/soc/apple/s2ram.h>

__rust_helper bool rust_helper_apple_s2ram_entering(void)
{
	return apple_s2ram_entering();
}

__rust_helper bool rust_helper_apple_s2ram_slept(void)
{
	return apple_s2ram_slept();
}

#ifndef CONFIG_APPLE_S2RAM
__rust_helper void rust_helper_apple_s2ram_stopped(enum apple_s2ram_block block)
{
	apple_s2ram_stopped(block);
}

__rust_helper void rust_helper_apple_s2ram_fall_back(void)
{
	apple_s2ram_fall_back();
}

__rust_helper void rust_helper_apple_s2ram_sep_last(int (*sleep)(void *sep),
						    void *sep)
{
	apple_s2ram_sep_last(sleep, sep);
}

__rust_helper bool rust_helper_apple_s2ram_pmp_lost(void)
{
	return apple_s2ram_pmp_lost();
}

__rust_helper void
rust_helper_apple_s2ram_pmp_handover(struct apple_rtkit *rtk)
{
	apple_s2ram_pmp_handover(rtk);
}

__rust_helper int rust_helper_apple_s2ram_pmp_restore(void)
{
	return apple_s2ram_pmp_restore();
}

__rust_helper void rust_helper_apple_s2ram_pmp_back(void)
{
	apple_s2ram_pmp_back();
}

__rust_helper void rust_helper_apple_pmp_report_ask(void)
{
	apple_pmp_report_ask();
}

__rust_helper int rust_helper_apple_pmp_report_online(void)
{
	return apple_pmp_report_online();
}

__rust_helper int rust_helper_apple_dart_sleep_back(struct device *master)
{
	return apple_dart_sleep_back(master);
}

__rust_helper bool rust_helper_apple_s2ram_gfx_on(void)
{
	return apple_s2ram_gfx_on();
}

__rust_helper void rust_helper_apple_s2ram_gfx_auto(void)
{
	apple_s2ram_gfx_auto();
}

__rust_helper bool rust_helper_apple_s2ram_gfx_off(void)
{
	return apple_s2ram_gfx_off();
}

__rust_helper bool rust_helper_apple_pmp_report_gfx(void)
{
	return apple_pmp_report_gfx();
}

__rust_helper struct apple_sleep_end *
rust_helper_apple_sleep_end_register(struct device *dev,
				     void (*back)(void *data),
				     void (*lost)(void *data), void *data)
{
	return apple_sleep_end_register(dev, back, lost, data);
}

__rust_helper void
rust_helper_apple_sleep_end_unregister(struct apple_sleep_end *e)
{
	apple_sleep_end_unregister(e);
}

__rust_helper void rust_helper_apple_sleep_end_due(struct apple_sleep_end *e)
{
	apple_sleep_end_due(e);
}

__rust_helper int rust_helper_apple_pd_cycle(struct device *dev,
					     bool (*off)(void))
{
	return apple_pd_cycle(dev, off);
}
#endif
