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
#endif
