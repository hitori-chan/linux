/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple RTKit IPC Library
 * Copyright (C) The Asahi Linux Contributors
 *
 * Apple's SoCs come with various co-processors running their RTKit operating
 * system. This protocol library is used by client drivers to use the
 * features provided by them.
 */
#ifndef _LINUX_APPLE_RTKIT_H_
#define _LINUX_APPLE_RTKIT_H_

#include <linux/device.h>
#include <linux/types.h>
#include <linux/mailbox_client.h>

/*
 * Struct to represent implementation-specific RTKit operations.
 *
 * @buffer:    Shared memory buffer allocated inside normal RAM.
 * @iomem:     Shared memory buffer controlled by the co-processors.
 * @size:      Size of the shared memory buffer.
 * @iova:      Device VA of shared memory buffer.
 * @is_mapped: Shared memory buffer is managed by the co-processor.
 * @private:   Private data pointer for the parent driver.
 */

struct apple_rtkit_shmem {
	void *buffer;
	void __iomem *iomem;
	size_t size;
	dma_addr_t iova;
	bool is_mapped;
	void *private;
};

/*
 * Struct to represent implementation-specific RTKit operations.
 *
 * @crashed:       Called when the co-processor has crashed. Runs in process
 *                 context.
 * @recv_message:  Function called when a message from RTKit is received
 *                 on a non-system endpoint. Called from a worker thread.
 * @recv_message_early:
 *                 Like recv_message, but called from atomic context. It
 *                 should return true if it handled the message. If it
 *                 returns false, the message will be passed on to the
 *                 worker thread.
 * @shmem_setup:   Setup shared memory buffer. If bfr.is_iomem is true the
 *                 buffer is managed by the co-processor and needs to be mapped.
 *                 Otherwise the buffer is managed by Linux and needs to be
 *                 allocated. If not specified dma_alloc_coherent is used.
 *                 Called in process context.
 * @shmem_destroy: Undo the shared memory buffer setup in shmem_setup. If not
 *                 specified dma_free_coherent is used. Called in process
 *                 context.
 */
struct apple_rtkit_ops {
	void (*crashed)(void *cookie, const void *crashlog, size_t crashlog_size);
	void (*recv_message)(void *cookie, u8 endpoint, u64 message);
	bool (*recv_message_early)(void *cookie, u8 endpoint, u64 message);
	int (*shmem_setup)(void *cookie, struct apple_rtkit_shmem *bfr);
	void (*shmem_destroy)(void *cookie, struct apple_rtkit_shmem *bfr);
};

struct apple_rtkit;

/*
 * Initializes the internal state required to handle RTKit. This
 * should usually be called within _probe.
 *
 * @dev:         Pointer to the device node this coprocessor is associated with
 * @cookie:      opaque cookie passed to all functions defined in rtkit_ops
 * @mbox_name:   mailbox name used to communicate with the co-processor
 * @mbox_idx:    mailbox index to be used if mbox_name is NULL
 * @ops:         pointer to rtkit_ops to be used for this co-processor
 */
struct apple_rtkit *devm_apple_rtkit_init(struct device *dev, void *cookie,
					  const char *mbox_name, int mbox_idx,
					  const struct apple_rtkit_ops *ops);
/*
 * Frees internal RTKit state allocated by devm_apple_rtkit_init().
 *
 * @dev:	Pointer to the device node this coprocessor is assocated with
 * @rtk:	Internal RTKit state initialized by devm_apple_rtkit_init()
 */
void devm_apple_rtkit_free(struct device *dev, struct apple_rtkit *rtk);

/*
 * Non-devm version of devm_apple_rtkit_init. Must be freed with
 * apple_rtkit_free.
 *
 * @dev:         Pointer to the device node this coprocessor is associated with
 * @cookie:      opaque cookie passed to all functions defined in rtkit_ops
 * @mbox_name:   mailbox name used to communicate with the co-processor
 * @mbox_idx:    mailbox index to be used if mbox_name is NULL
 * @ops:         pointer to rtkit_ops to be used for this co-processor
 */
struct apple_rtkit *apple_rtkit_init(struct device *dev, void *cookie,
					  const char *mbox_name, int mbox_idx,
					  const struct apple_rtkit_ops *ops);

/*
 * Free an instance of apple_rtkit.
 */
void apple_rtkit_free(struct apple_rtkit *rtk);

/*
 * Reinitialize internal structures. Must only be called with the co-processor
 * is held in reset.
 */
int apple_rtkit_reinit(struct apple_rtkit *rtk);

/*
 * Handle RTKit's boot process. Should be called after the CPU of the
 * co-processor has been started.
 */
int apple_rtkit_boot(struct apple_rtkit *rtk);

/*
 * Quiesce the co-processor.
 */
int apple_rtkit_quiesce(struct apple_rtkit *rtk);

/*
 * Wake the co-processor up from hibernation mode.
 */
int apple_rtkit_wake(struct apple_rtkit *rtk);

/*
 * Put the co-processor to sleep before its domain powers off: the AP's and
 * the IOP's state 0x201, then the mailbox stopped. The caller then stops the
 * CPU. The buffers stay. On a failure the AP's state is back to 0x20: -EBUSY,
 * or -EIO when the co-processor did not echo that either.
 */
int apple_rtkit_sleep(struct apple_rtkit *rtk);

/* [tr] Logs how far the last start came */
void apple_rtkit_dump_state(struct apple_rtkit *rtk);

/*
 * Wake a co-processor put to sleep by apple_rtkit_sleep(), its domain powered
 * on again: apple_rtkit_prepare_resume() before its CPU runs (the mailbox up),
 * apple_rtkit_resume() after (the firmware's own 0x20 ack, through a hello or
 * not, then the AP's 0x20): 1 when the firmware said hello, 0 when it did not,
 * or an error.
 */
int apple_rtkit_prepare_resume(struct apple_rtkit *rtk);
int apple_rtkit_resume(struct apple_rtkit *rtk);

/*
 * Take one RTKit keep-awake reference: the co-processor does not hibernate
 * at idle while one is held.
 */
int apple_rtkit_hold_awake(struct apple_rtkit *rtk);

/*
 * Drop one RTKit keep-awake reference: with none left, the co-processor may
 * nap at idle.
 */
int apple_rtkit_release_awake(struct apple_rtkit *rtk);

/*
 * Tell a running co-processor the AP sleeps (its state kept) or is awake
 * again; the co-processor itself keeps running.
 */
int apple_rtkit_set_ap_asleep(struct apple_rtkit *rtk, bool asleep);
int apple_rtkit_iop_sleep(struct apple_rtkit *rtk);
void apple_rtkit_set_ack_timeout(struct apple_rtkit *rtk, unsigned int ms);
int apple_rtkit_iop_sleep_atomic(struct apple_rtkit *rtk);
/* the AP's 0x201 before it, as macOS; then the AP's 0x20 is due at the wake: 1 sent, 0 not due */
int apple_rtkit_sleep_atomic(struct apple_rtkit *rtk);
int apple_rtkit_send_ap_awake(struct apple_rtkit *rtk);
int apple_rtkit_iop_wake(struct apple_rtkit *rtk);
u32 apple_rtkit_mbox_recv(struct apple_rtkit *rtk, bool on);

/* arch/arm64/kernel/smp_spin_table.c: apple_s2ram's flags during a suspend to RAM, else 0 */
unsigned int apple_s2ram_mem_flags(void);
/* drm/apple's late suspend: the DCP is stopped, so the display's power may go, and its driver wakes it at its next use */
extern bool apple_s2ram_disp_stopped;
/* drm/asahi: the GPU's firmware and CPU stopped in its late suspend (flag 4194304); row 7 may run */
void apple_s2ram_gpu_stopped(bool stopped);
/* the GPU's AFR and GFX words, true when both are on, gated by auto-PM or not; GFX's auto bit; whether GFX reads off */
bool apple_s2ram_gfx_on(u32 *afr, u32 *gfx);
u32 apple_s2ram_gfx_auto(void);
bool apple_s2ram_gfx_off(void);
extern void (*apple_s2ram_mark_fn)(u8 stage);
void apple_s2ram_mark(u8 stage);
/*
 * the PMP went down for a suspend to RAM and does not run again: its blocks (PTD, DART, ASC) are not to be touched. True
 * from a real sleep's return until its driver has it back (apple_s2ram_pmp_up), in its early resume; else until a reboot
 */
bool apple_s2ram_pmp_lost(void);
/*
 * apple_pmp's way back, in this order: apple_s2ram_pmp_way(), apple_s2ram_pmp_up's value during a suspend to RAM, else 0;
 * apple_s2ram_pmp_save() with its CPU stopped; then apple_s2ram_pmp_restore(), apple_pmp_report_ask(),
 * apple_dart_sleep_back(), its start, apple_pmp_report_online(), apple_s2ram_pmp_end() and apple_pmp_report_back(). What
 * returns a string returns what ends the way back, or NULL.
 */
unsigned int apple_s2ram_pmp_way(void);
void apple_s2ram_pmp_save(void);
bool apple_s2ram_pmp_stopped(void);	/* saved in this suspend */
const char *apple_s2ram_pmp_restore(void);
void apple_s2ram_pmp_end(const char *why, int err);
void apple_s2ram_pmp_tr(u32 cpu, bool crashed);	/* [tr] */
/* drivers/pmdomain/apple/pmp-report.c */
void apple_pmp_report_ask(bool slept);
int apple_pmp_report_online(void);
void apple_pmp_report_back(void);
void apple_pmp_report_disp(void);	/* the DCP is about to wake: nothing but after a real sleep */
/* GFX's request: true when an online PMP has it and has answered. Not with the PMP lost: its block aborts */
bool apple_pmp_report_gfx(u64 *req, u64 *ack);
/* drivers/iommu/apple-dart.c: @master's locked DART, before its own resume: compared, its TLB flushed; 0 or an error */
int apple_dart_sleep_back(struct device *master);
/* b46 67108864: true when the boot CPU's last step sleeps the PMP itself, with @sleep, once the requests are withdrawn */
bool apple_s2ram_pmp_later(struct apple_rtkit *rtk, int (*sleep)(struct apple_rtkit *rtk));
/* apple_s2ram_b81 512: true when the boot CPU's last step takes the PMGR's TVMs down itself */
bool apple_s2ram_tvm_later(void);
/* this suspend's sleep was a real one, every block the SoC powers off: from the wake until the next suspend begins */
bool apple_s2ram_power_lost(void);
/* pmgr-pwrstate.c: a device's power states off and on again beneath genpd, for a CPU parked for a sleep that was given up */
int apple_pmgr_ps_cycle(struct device *dev);
/* the PCIe ports went down for a suspend to RAM, this one or an earlier: no access until pcie-apple has them back */
bool apple_s2ram_pcie_lost(void);
/*
 * pcie-apple's resume: the root complex's power words on and its clock generator stopped, else an error; the PHY's word
 * on, with the generator started; the words under auto-gating; then the ports are back
 */
int apple_s2ram_pcie_power(void);
int apple_s2ram_pcie_phy_sw(void);
void apple_s2ram_pcie_auto(void);
/* pcie-apple's suspend: the words as they are, for apple_s2ram_pcie_auto(); its probe: it can bring the ports back */
void apple_s2ram_pcie_note(void);
void apple_s2ram_pcie_ready(void);
/* an entry keeps the devices on the PCI bus (apple_s2ram_pci_keep), and the ports can come back */
bool apple_s2ram_pci_kept(void);
unsigned int apple_s2ram_awake_ms(void);
void apple_s2ram_pcie_back(void);
/* [tr] pcie-apple's s2r_try: the ports, the PHY, the clock generator and their power words down, as in a real entry */
bool apple_s2ram_pcie_drop(void);
/* apple_s2ram_b46 4194304: after a real sleep the SEP is left as the wake has it, its block untouched */
bool apple_s2ram_sep_left(void);
/* [tr] a mark in the SMC's push buffer only (SOCD, outlives the SMC's reset): step, two values */
void apple_s2ram_socd(u64 step, u64 a2, u64 a3);
/* build 46: pmVC's value as macOS's syncVddCioState: 0x101 while any ATC's usb_aon is on, else 0x100 */
u32 apple_s2ram_vdd_cio(void);
/*
 * build 48: macsmc's late notice (handshake 128), called in the boot CPU's last step with interrupts off, after
 * quiesceHW and before the AIC: MBSE = slpa, then the AP asleep with its echo; 0 or a negative error
 */
extern int (*apple_s2ram_late_notice)(void);
/*
 * build 97: macsmc's mailbox read with interrupts off, by ->enter before anything goes down; and the first event since
 * ->prepare that ends a sleep, 0 none: set in the mailbox's rx, by whoever reads it
 */
extern void (*apple_s2ram_late_look)(void);
extern u32 apple_s2ram_late_event;
extern bool apple_s2ram_max_waits;
extern u64 apple_s2ram_late_info;

/*
 * apple_rtkit_set_ap_asleep() in two halves, for a client that sends under a
 * lock its own message handler takes: the request sent, then whether its echo
 * came (1, 0 while not, a negative error), looked for with that lock dropped.
 */
int apple_rtkit_send_ap_asleep(struct apple_rtkit *rtk, bool asleep);
int apple_rtkit_ap_asleep_acked(struct apple_rtkit *rtk, bool asleep);
/* build 48: the same with interrupts off, its echo handled in the mailbox's rx (apple_rtkit_poll()) */
int apple_rtkit_send_ap_asleep_atomic(struct apple_rtkit *rtk);
void apple_rtkit_ap_ack_inline(struct apple_rtkit *rtk, bool on);

/*
 * The same sleep and wake in steps, for a client whose endpoint handlers take
 * a lock it holds around each call (the G15 GPU), with the IOP's 0x201 alone
 * and no AP state either way, as macOS's RTBuddy sleeps the GPU's IOP.
 * apple_rtkit_send_iop_sleep(), then apple_rtkit_iop_sleep_acked() until it
 * is 1 (0 while not acked, or an error), then apple_rtkit_rx_stop() without
 * that lock (it waits for the handlers); the client then stops the CPU. The
 * CPU restarts only from a reset (its domain's power cycle): before it,
 * apple_rtkit_prepare_resume(); after it, apple_rtkit_iop_resumed() until it
 * is back (1 in place, 2 through a hello, its started endpoints started
 * again; 0 while not, or an error).
 */
int apple_rtkit_send_iop_sleep(struct apple_rtkit *rtk);
int apple_rtkit_iop_sleep_acked(struct apple_rtkit *rtk);
void apple_rtkit_rx_stop(struct apple_rtkit *rtk);
int apple_rtkit_iop_resumed(struct apple_rtkit *rtk);

/*
 * Shutdown the co-processor
 */
int apple_rtkit_shutdown(struct apple_rtkit *rtk);

/*
 * Put the co-processor into the lowest power state. Note that it usually
 * is not possible to recover from this state without a full SoC reset.
 */

int apple_rtkit_poweroff(struct apple_rtkit *rtk);

/*
 * Put the co-processor into idle mode
 */
int apple_rtkit_idle(struct apple_rtkit *rtk);

/*
 * Checks if RTKit is running and ready to handle messages.
 */
bool apple_rtkit_is_running(struct apple_rtkit *rtk);

/*
 * Checks if RTKit has crashed.
 */
bool apple_rtkit_is_crashed(struct apple_rtkit *rtk);

/*
 * Starts an endpoint. Must be called after boot but before any messages can be
 * sent or received from that endpoint.
 */
int apple_rtkit_start_ep(struct apple_rtkit *rtk, u8 endpoint);

/*
 * Send a message to the given endpoint.
 *
 * @rtk:            RTKit reference
 * @ep:             target endpoint
 * @message:        message to be sent
 * @completeion:    will be completed once the message has been submitted
 *                  to the hardware FIFO. Can be NULL.
 * @atomic:         if set to true this function can be called from atomic
 *                  context.
 */
int apple_rtkit_send_message(struct apple_rtkit *rtk, u8 ep, u64 message,
			     struct completion *completion, bool atomic);

/*
 * Process incoming messages in atomic context.
 * This only guarantees that messages arrive as far as the recv_message_early
 * callback; drivers expecting to handle incoming messages synchronously
 * by calling this function must do it that way.
 * Will return 1 if some data was processed, 0 if none was, or a
 * negative error code on failure.
 *
 * @rtk:            RTKit reference
 */
int apple_rtkit_poll(struct apple_rtkit *rtk);

/*
 * Checks if an endpoint with a given index exists
 *
 * @rtk:            RTKit reference
 * @ep:             endpoint to check for
 */
bool apple_rtkit_has_endpoint(struct apple_rtkit *rtk, u8 ep);

/*
 * pd-cycle.c: @back runs at the end of each system sleep apple_sleep_end_due() was called in, with every device
 * resumed and @dev's lock held; apple_pd_cycle() there turns @dev's power domains off and on again
 */
struct apple_sleep_end;

struct apple_sleep_end *apple_sleep_end_register(struct device *dev, void (*back)(void *data), void (*lost)(void *data),
						 void *data);
void apple_sleep_end_unregister(struct apple_sleep_end *e);
void apple_sleep_end_due(struct apple_sleep_end *e);
int apple_pd_cycle(struct device *dev, bool (*off)(void));

#endif /* _LINUX_APPLE_RTKIT_H_ */
