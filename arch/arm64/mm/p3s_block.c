// SPDX-License-Identifier: GPL-2.0-only
/*
 * 2MB blocks in the tables of a 4KB process
 *
 * A PTE table of a 4KB address space whose 512 entries map one aligned 2MB
 * piece of physical memory with the same attributes is walked by the hardware
 * as one block: one TLB entry instead of 512, and a walk one level shorter.
 * The core mm does not see it. It reads and writes the PTEs as before, through
 * the same API that hides the contiguous bit in native address spaces
 * (contpte.c): the entries are folded when the last one is set, and unfolded
 * before any of them changes.
 *
 * The PMD level is therefore kept twice. A PMD table of a 4KB address space
 * takes the first 4KB of its 16KB page. The core mm's table is there, and its
 * entries always name PTE tables. The next 4KB is the table that the hardware
 * walks, the one that the PGD entry names: its entries are the same, or a block.
 *
 *      PGD entry ──────────────┐
 *                              ▼
 *   ┌──────────────────┬──────────────────┬──────────── ─ ─
 *   │ core mm's PMDs   │ hardware's PMDs  │ unused
 *   └────────┬─────────┴───┬─────────┬────┴──────────── ─ ─
 *            ▼             ▼         ▼
 *        PTE table     PTE table   2MB block
 *
 * No PTE is visible to the hardware while its table is folded, so its entries
 * are marked with bits that the hardware would take for something else:
 * PTE_CONT, which sends every access through contpte.c's slow paths, and
 * PTE_P3S_BLOCK, which tells the two apart where there is no mm to ask.
 *
 * A block has one access flag and one dirty state for its 2MB. Only entries
 * that are young, and dirty if they can be written, are folded: the hardware
 * then has nothing to record in the block, and the PTEs hold all there is.
 */
#include <linux/debugfs.h> /* [tr] */
#include <linux/seq_file.h> /* [tr] */
#include <linux/mm.h>
#include <asm/pgtable.h>
#include <asm/tlbflush.h>

static atomic_long_t tr_folds, tr_unfolds, tr_moved; /* [tr] */
static int tr_show(struct seq_file *m, void *v)
{
	seq_printf(m, "folds %ld\nunfolds %ld\nmoved %ld\n", atomic_long_read(&tr_folds),
		   atomic_long_read(&tr_unfolds), atomic_long_read(&tr_moved));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tr);
static int __init tr_init(void)
{
	debugfs_create_file("p3s_block", 0444, NULL, NULL, &tr_fops);
	return 0;
}
late_initcall(tr_init);

static pte_t *p3s_pte_table(pte_t *ptep)
{
	return PTR_ALIGN_DOWN(ptep, PAGE_SIZE_4KB);
}

static pmd_t *p3s_hw_pmdp(struct mm_struct *mm, unsigned long addr)
{
	pud_t *pudp = (pud_t *)mm_pgd_offset(mm, addr);

	return mm_pmd_offset(mm, pudp, addr) + P3S_PTRS_PER_PMD;
}

static void p3s_unmark_ptes(pte_t *table)
{
	int i;

	for (i = 0; i < P3S_PTRS_PER_PTE; i++)
		WRITE_ONCE(table[i], pte_mknoncont(READ_ONCE(table[i])));
}

/*
 * p3s_block_try_fold - Map a PTE table's 2MB as a block, if it can be
 * @mm: 4KB address space, its page table lock held
 * @addr: Address that @ptep maps
 * @ptep: Entry that was just set
 * @pte: Its value
 *
 * The table is looked at once its last entry is set, as the core mm fills
 * ranges from low to high.
 */
void p3s_block_try_fold(struct mm_struct *mm, unsigned long addr, pte_t *ptep,
			pte_t pte)
{
	struct vm_area_struct vma = TLB_FLUSH_VMA(mm, 0);
	unsigned long start = ALIGN_DOWN(addr, PMD_SIZE_4KB);
	pte_t *table = p3s_pte_table(ptep);
	pteval_t first;
	pmd_t *hw;
	int i;

	if (ptep != table + P3S_PTRS_PER_PTE - 1)
		return;
	if (!IS_ALIGNED(__pte_to_phys(pte) + PAGE_SIZE_4KB, PMD_SIZE_4KB))
		return;
	if (!pte_valid(pte) || !pte_young(pte) || pte_cont(pte))
		return;
	if (pte_write(pte) && !pte_hw_dirty(pte))
		return;

	first = pte_val(pte) - (PMD_SIZE_4KB - PAGE_SIZE_4KB);
	for (i = P3S_PTRS_PER_PTE - 2; i >= 0; i--)
		if (pte_val(READ_ONCE(table[i])) != first + i * PAGE_SIZE_4KB)
			return;

	hw = p3s_hw_pmdp(mm, addr);

	/*
	 * Break before make, the walk caches' pointer to the table included.
	 * A racing access faults and finds a valid PTE, as for contpte.
	 */
	WRITE_ONCE(*hw, __pmd(0));
	__flush_tlb_range(&vma, start, start + PMD_SIZE_4KB, PAGE_SIZE_4KB,
			  TLBI_TTL_UNKNOWN, TLBF_NONE);

	for (i = 0; i < P3S_PTRS_PER_PTE; i++)
		WRITE_ONCE(table[i], __pte((first + i * PAGE_SIZE_4KB) |
					   PTE_CONT | PTE_P3S_BLOCK));

	WRITE_ONCE(*hw, __pmd((first & ~PMD_TYPE_MASK) | PMD_TYPE_SECT));
	atomic_long_inc(&tr_folds); /* [tr] */
	queue_pte_barriers();
}

/*
 * p3s_block_unfold - Give the hardware a folded PTE table back
 * @mm: 4KB address space, its page table lock held
 * @addr: Address that @ptep maps
 * @ptep: An entry of the folded table
 */
void p3s_block_unfold(struct mm_struct *mm, unsigned long addr, pte_t *ptep)
{
	struct vm_area_struct vma = TLB_FLUSH_VMA(mm, 0);
	unsigned long start = ALIGN_DOWN(addr, PMD_SIZE_4KB);
	pmd_t *hw = p3s_hw_pmdp(mm, addr);

	VM_WARN_ON_ONCE(pmd_table(READ_ONCE(*hw)));
	atomic_long_inc(&tr_unfolds); /* [tr] */

	/* The marks may only go once no walk can reach the PTEs, and before one can */
	WRITE_ONCE(*hw, __pmd(0));
	__flush_tlb_range(&vma, start, start + PMD_SIZE_4KB, PMD_SIZE_4KB,
			  TLBI_TTL_UNKNOWN, TLBF_NOWALKCACHE);
	p3s_unmark_ptes(p3s_pte_table(ptep));
	dsb(ishst);

	WRITE_ONCE(*hw, __pmd(pmd_val(READ_ONCE(*(hw - P3S_PTRS_PER_PMD))) &
			      ~PMD_TABLE_P3S));
	queue_pte_barriers();
}

/*
 * p3s_pmd_clear_hw - Clear the hardware's copy of a PMD
 * @pmdp: The core mm's entry, still set
 *
 * The caller flushes the entry's range. A folded table can come here with its
 * entries set when mremap() moves it to another PMD: the new entry names the
 * table, so the marks go.
 */
void p3s_pmd_clear_hw(pmd_t *pmdp)
{
	pmd_t *hw = pmdp + P3S_PTRS_PER_PMD;
	pmd_t old = READ_ONCE(*hw);

	WRITE_ONCE(*hw, __pmd(0));
	if (!pmd_none(old) && !pmd_table(old)) {
		atomic_long_inc(&tr_moved); /* [tr] */
		p3s_unmark_ptes((pte_t *)__va(pmd_page_paddr(READ_ONCE(*pmdp))));
		/* Before the new entry makes the PTEs reachable */
		dsb(ishst);
	}
}
