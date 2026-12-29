/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Apple Neural Engine driver
 *
 * Copyright The Asahi Linux Contributors
 */

#ifndef _APPLE_ANE_H
#define _APPLE_ANE_H

#include <drm/drm_device.h>
#include <drm/gpu_scheduler.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/iommu.h>
#include <linux/irqreturn.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/pm_domain.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define APPLE_ANE_NAME "apple-ane"

#define ANE_MAX_CHANNELS 0x20

/* SHAREDMALLOC's tag of the firmware's own structures, 27.2's network descriptors among them (ane-vm.c) */
#define ANE_TAG_MISC		0x4d495343
/* The firmware's surfaces a file's tables mirror at most */
#define ANE_VM_MIRRORS		16

/* The engine window's second range: the DART parameters, SCRATCH, the doorbell and the IRQs */
#define ANE_CTL_BASE 0x1830000

/* IO_T2H's CSNE_CMD_PROGRAM_EVENT, a procedure call's end */
#define ANE_T2H_PROGRAM_EVENT	0x300
#define ANE_T2H_EVENT_SIZE	0x38

#define ANE_HWX_MAX		(32 << 20)
#define ANE_COOKIE_MASK		0xffffffff00000000ull
/*
 * The calls the firmware holds at once: CREATE_PROCESS gives each process a pool of 32 call slots,
 * a PROCEDURE_CALL takes one before its 0x300 and a call with none left asserts the firmware
 * ("No resource for new Procedure call", CAneProgramManagerH15.cpp:368; rda ane_fw_t603x_1483
 * sub_47484 0x476e4, sub_48580 0x489d8); it acks the message first, so it never refuses one. The
 * kext counts against RESOURCE_INFO_GET's +0x10 (calls a process) and +0x14 (requests a priority),
 * 32 each, under its 64 overall (firmwareResourceIsAvailable, rda AppleH11ANEInterface
 * 0xfffffe0009791830). Every call here goes at one priority, so 32 bounds both.
 */
#define ANE_CALLS_IN_FLIGHT	32

/* IO_T2H 0x300 events that end a procedure call */
#define ANE_EVENT_DONE		1
#define ANE_EVENT_FAILED	2

struct ane_buf {
	void *cpu;
	dma_addr_t iova;
	size_t size;
};

/* A firmware segment: the driver's pages, mapped again at the firmware's address */
struct ane_seg {
	struct ane_buf buf;
	u64 iova;
	size_t size;
};

/*
 * An address space of the engine's DMA (ane-vm.c): a client's buffers and programs, mapped again at the
 * addresses LLT's domain gives them. One is on the engine's DARTs at a time.
 */
struct ane_vm {
	struct kref ref;
	struct apple_ane *ane;
	struct iommu_domain *domain;	/* NULL without the engine's device: nothing is confined */
	u32 fw_gen;			/* the firmware's boot whose window it mirrors (engine_fw_window), 0 none */
	u32 heap_gen;			/* the firmware's boot whose heap it mirrors, 0 none */
	dma_addr_t heap_iova;		/* that heap's place and size */
	size_t heap_size;
	u32 surf_gen;			/* the engine's surfaces it mirrors (ane->surf_gen), 0 none */
	unsigned int nmirror;
	struct {
		dma_addr_t iova;
		size_t size;
	} mirror[ANE_VM_MIRRORS];
};

/* A surface the firmware asked for on SHAREDMALLOC */
struct ane_surface {
	struct list_head node;
	struct ane_buf buf;
	u32 tag;
	bool engine;	/* the engine reads it too: mirrored in every file's tables (ane_vm_engine_surface) */
};

/* IOProcessorChannel (rda AppleH11ANEInterface 0xfffffe000975ba90): a ring of 64-byte slots */
struct ane_channel {
	char name[0x21];
	u8 *ring;
	u32 slots;
	u32 bell;
	u32 kind;		/* the record's +0x40: 0 the host produces, 2 unidirectional */
	u32 type;		/* the slot's bit 0 that means the host holds it */
	s32 rd, wr;		/* -1: nothing to read, no slot to write */
};

#define ANE_CLK_STATES		12

/* The engine's clock (ane-clk.c) */
struct ane_clk {
	struct mutex lock;		/* the word's writes, and what follows */
	bool up;			/* the word may be written: ANE_SYS is on, its table known, no change open */
	bool stuck;			/* a change that did not end: no other, no system sleep */
	unsigned int states;		/* the table's */
	u16 mhz[ANE_CLK_STATES];
	unsigned int state;		/* the one in force */
	unsigned int changes;
	struct delayed_work work;	/* every 4 ms while calls run */
	ktime_t at;			/* its last run, and busy_ns then */
	u64 seen_ns;
	u32 effort;

	/* under job_lock */
	bool busy;			/* calls are in flight, or not, since when */
	ktime_t since;
	u64 busy_ns;			/* up to since */
	bool parked;			/* the work is not queued: the next call does that */
	ktime_t cool_at;		/* the thermal zone's last look, and busy_ns then */
	u64 cool_ns;

	struct thermal_cooling_device *cdev;	/* while the clock may rise; under ane_cool_lock */
	unsigned int hot;		/* the highest states taken away by the thermal zone */
};

struct apple_ane {
	struct drm_device drm;	/* the accel device (ane-accel.c) */
	struct device *dev;
	/*
	 * The engine's window in two: below its DARTs (0x1800000-0x1824000, held by
	 * apple-dart) and above them, from ANE_CTL_BASE. Offsets stay the engine's.
	 */
	void __iomem *regs;
	void __iomem *regs_ctl;
	int irq;
	struct dev_pm_domain_list *pd_list;	/* ANE_SYS first */
	struct dev_pm_domain_list *pmp;		/* the request to the PMP, on top of ANE_SYS; NULL without */
	bool pmp_asked;
	bool pmp_silent;	/* no answer at two tries: not asked again till the module loads again */
	bool gone;	/* no power at two tries: nothing boots till the module loads again */
	struct iommu_domain *domain;

	/*
	 * The engine's DMA (BRD, BWR) as a device of its own, its DARTs on one client's tables at a time
	 * (ane-vm.c). NULL with a DT that puts all three DARTs on ane0: then nothing is confined.
	 */
	struct device *engine;
	struct iommu_group *engine_group;
	struct mutex vm_lock;		/* the attach, and engine_vm's changes */
	struct ane_vm *engine_vm;	/* on the DARTs, under vm_lock and job_lock; no reference */
	struct ane_vm *vm_waiting;	/* a file's whose job waits to switch, under job_lock; never dereferenced */
	struct ane_vm *lab_vm;		/* the lab's debugfs program and buffers */

	phys_addr_t regs_phys;

	/*
	 * The firmware the boot stub carries (ane_fw_select): its file and its window from the DART's
	 * base (__TEXT, __DATA and "PHNI")
	 */
	const char *fw_name;
	u32 fw_window;

	/* From the disk at the first boot (ane-load.c) */
	struct ane_seg text, data;
	void *data_image;	/* __DATA as each boot starts it: the image's, patched */

	/* Everything below is valid while the firmware runs */
	struct mutex lock;
	bool running;
	bool fw_up;		/* from its boot's end to its stop: its terminal lines past the banner */
	u32 fw_gen;		/* counts the firmware's boots: a program is of one */
	struct mutex ring_lock;
	struct ane_buf ipc, heap, dmm;	/* "IPC ", "HEAP", the commands' "DMM" */
	struct ane_buf fwheap;		/* "PHNI": the rest of the firmware's window */
	u64 fwheap_iova;
	u32 num_channels;
	struct ane_channel ch[ANE_MAX_CHANNELS];
	int ch_malloc, ch_terminal, ch_io, ch_io_t2h;
	struct list_head surfaces;	/* under ring_lock while the IRQ thread runs */
	struct list_head parked;	/* the engine's surfaces the firmware freed: kept till its stop */
	u32 surf_gen;			/* the engine's surfaces' changes */

	/* one command at a time, under lock */
	struct completion cmd_done;
	u64 cmd_iova;

	/* the lab's program and its procedure calls (ane-job.c), under lock */
	struct ane_prog *prog;
	void *hwx_stage;
	size_t hwx_len;
	struct completion job_done;
	u8 job_event[ANE_T2H_EVENT_SIZE];
	u64 job_cookie;
	u32 job_seq, job_status;

	struct ane_clk clk;

	struct dentry *debugfs;

	/* The accel device's submissions (ane-accel.c) */
	struct drm_gpu_scheduler sched;
	struct mutex sched_lock;
	spinlock_t fence_lock, job_lock;
	struct list_head inflight;	/* the calls the firmware holds, under job_lock */
	u64 fence_ctx, fence_seq;
	u32 call_seq;
	u32 fw_users;			/* its programs, under lock */
	bool accel_booted;		/* the firmware started for them */
	struct delayed_work idle_work;
	struct list_head progs;		/* every program loaded, under lock: loaded again after a sleep */
	struct notifier_block pm_nb;
	bool asleep;			/* from before a system sleep to after it, under lock: no boot */
	wait_queue_head_t awake;
	bool sleep_boot;		/* the firmware ran for programs when the system slept */
};

int ane_alloc(struct apple_ane *ane, struct ane_buf *buf, size_t size);
void ane_free(struct apple_ane *ane, struct ane_buf *buf);
int ane_command(struct apple_ane *ane, u16 id, void *buf, size_t size, size_t reply);

void ane_job_init(struct apple_ane *ane);
void ane_job_stop(struct apple_ane *ane);
void ane_job_fini(struct apple_ane *ane);
void ane_job_event(struct apple_ane *ane, const u8 *m);

/* The accel device (ane-accel.c) */
extern const struct drm_driver ane_drm_driver;
int ane_accel_init(struct apple_ane *ane);
void ane_accel_fini(struct apple_ane *ane);
void ane_accel_shutdown(struct apple_ane *ane);
void ane_accel_event(struct apple_ane *ane, u64 cookie, u32 event);

/* The engine's clock (ane-clk.c) */
int ane_clk_init(struct apple_ane *ane);
void ane_clk_fini(struct apple_ane *ane);
void ane_clk_debugfs(struct apple_ane *ane);
void ane_clk_cool(struct apple_ane *ane);
void ane_clk_uncool(struct apple_ane *ane);
void ane_clk_begin(struct apple_ane *ane);
void ane_clk_end(struct apple_ane *ane);
void ane_clk_load(struct apple_ane *ane);

/* The engine's address spaces (ane-vm.c) */
int ane_engine_init(struct apple_ane *ane);
struct ane_vm *ane_vm_create(struct apple_ane *ane);
struct ane_vm *ane_vm_get(struct ane_vm *vm);
void ane_vm_put(struct ane_vm *vm);
int ane_vm_map(struct ane_vm *vm, dma_addr_t iova, size_t size, int prot);
void ane_vm_unmap(struct ane_vm *vm, dma_addr_t iova, size_t size);
int ane_vm_attach(struct ane_vm *vm);
bool ane_vm_engine_surface(u32 tag);

/* Programs (ane-job.c), under ane->lock */
struct hwx_buf;
struct ane_prog *ane_prog_create(struct apple_ane *ane, struct ane_vm *vm, const void *hwx, size_t len);
void ane_prog_destroy(struct apple_ane *ane, struct ane_prog *p);
void ane_progs_reload(struct apple_ane *ane, const struct ane_vm *skip);
bool ane_prog_live(struct apple_ane *ane, const struct ane_prog *p);
u32 ane_prog_procs(const struct ane_prog *p);
u32 ane_prog_id(const struct ane_prog *p);
int ane_prog_bufs(const struct ane_prog *p, u32 proc, struct hwx_buf *bufs, int max);
int ane_prog_call(struct apple_ane *ane, struct ane_prog *p, u32 proc, u64 cookie, const struct hwx_buf *bufs,
		  const dma_addr_t *dva, int n);

int ane_fw_select(struct apple_ane *ane);
int ane_fw_load(struct apple_ane *ane);
void ane_fw_unload(struct apple_ane *ane);
int ane_fw_boot(struct apple_ane *ane);
void ane_fw_shutdown(struct apple_ane *ane);
void ane_fw_kill(struct apple_ane *ane);
void ane_sys_hold(struct apple_ane *ane);
void ane_sys_release(struct apple_ane *ane);
irqreturn_t ane_fw_irq(int irq, void *data);
irqreturn_t ane_fw_irq_thread(int irq, void *data);

static inline void __iomem *ane_reg(struct apple_ane *ane, u32 off)
{
	return off >= ANE_CTL_BASE ? ane->regs_ctl + (off - ANE_CTL_BASE) : ane->regs + off;
}

#endif
