/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MM_P3S_SWAP_H
#define __MM_P3S_SWAP_H

#include <linux/mm.h>
#include <linux/p3s/vma.h>
#include <linux/swap.h>

#include "../internal.h"

/*
 * P3S sibling lookaround checks folio_ref_count() == folio_mapcount(), while
 * lru_add_drain() only flushes the calling CPU's folio batch. Drain when a
 * folio is inserted in a 4KB VMA and is not yet on the LRU, so sibling faults
 * on other CPUs can pack into it instead of allocating a separate folio.
 */
static inline void p3s_lru_add_drain(const struct vm_area_struct *vma,
				     const struct folio *folio)
{
	if (unlikely(vma_is_p3s_4k(vma)) && !folio_test_lru(folio))
		lru_add_drain();
}

#endif /* __MM_P3S_SWAP_H */
