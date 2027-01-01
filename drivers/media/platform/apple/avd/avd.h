/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple Video Decoder driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * Based on rkvdec driver by Collabora, Ltd.
 * Copyright (C) 2019 Collabora, Ltd.
 * Based on rkvdec driver by Google LLC. (Tomasz Figa <tfiga@chromium.org>)
 * Based on s5p-mfc driver by Samsung Electronics Co., Ltd.
 * Copyright (C) 2011 Samsung Electronics Co., Ltd.
 */

#ifndef AVD_H_
#define AVD_H_

#include <linux/platform_device.h>
#include <linux/firmware.h>
#include <linux/iommu.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/v4l2-ioctl.h>

#define AVD_CAPABILITY_HEVC	BIT(0)
#define AVD_CAPABILITY_H264	BIT(1)
#define AVD_CAPABILITY_VP9	BIT(2)
#define AVD_CAPABILITY_AV1	BIT(3)

/* Shifts addreses right and bytesperline?? */
#define AVD_QUIRK_LSR	BIT(0)
#define AVD_QUIRK_NO_PIPE_STATE	 BIT(1)

#define VP_SLOT_NONE		255
#define INST_FIFO_SLOT_NONE	255

/*
 * AVD needs most addresses to be aligned to 256
 * the only exception are the compressed buffers, they are aligned to 128
 * instead
 */
#define AVD_ALIGN	256
/* hevc, with a b slice where all references are active and weights are sent */
#define AVD_MAX_INST	512

struct avd_ctx;
struct avd_dev;

/* Matches hdr mode (inst stream) and register layout */
enum avd_codec {
	AVD_CODEC_HEVC = 0,
	AVD_CODEC_H264 = 1,
	AVD_CODEC_VP9 = 2,
	AVD_CODEC_AV1 = 3
};

struct avd_run {
	struct {
		struct vb2_v4l2_buffer *src; /* OUTPUT coded */
		struct vb2_v4l2_buffer *dst; /* CAPTURE decoded */
	} bufs;

	dma_addr_t coded_in;
	dma_addr_t y_out;
	dma_addr_t uv_out;
	dma_addr_t comp_out;
};

struct avd_ctrl_desc {
	struct v4l2_ctrl_config cfg;
};

struct avd_ctrls {
	const struct avd_ctrl_desc *ctrls;
	unsigned int num_ctrls;
};

struct avd_vp9_decoded_buffer_info {
	/* Info needed when the decoded frame serves as a reference frame. */
	unsigned short width;
	unsigned short height;
	unsigned int bit_depth : 4;
};

struct avd_av1_decoded_buffer_info {
	/* Info needed when the decoded frame serves as a reference frame. */
	unsigned short width;
	unsigned short height;
	unsigned short upscaled_width;
	unsigned int bit_depth : 4;
	enum v4l2_av1_frame_type frame_type;
	u32 order_hints[V4L2_AV1_TOTAL_REFS_PER_FRAME];
	u8 ref_frame_idx[V4L2_AV1_REFS_PER_FRAME];
	bool intrabc;
	bool has_seg_map;
	size_t color_size;
};

struct avd_h264_decoded_buffer_info {
	/* Info needed when the decoded frame serves as a reference frame. */
	bool no_motion;
};

struct avd_hevc_decoded_buffer_info {
	/* Info needed when the decoded frame serves as a reference frame. */
	bool is_intra;
};

struct avd_comp {
	u32 size;
	/* offset to start of compressed data */
	size_t start_offset;
	/* relative offsets to start */
	u32 offsets[4];
};

/*
 * The end of what a codec keeps at the end of a capture buffer (the motion vectors, AV1's
 * included): the hardware takes those addresses in AVD_ALIGN units, so the plane's length
 * rounded down. An imported DMA-BUF's length need not be a multiple of AVD_ALIGN.
 */
static inline u32 avd_plane_end(struct vb2_buffer *vb)
{
	return ALIGN_DOWN(vb->planes[0].length, AVD_ALIGN);
}

struct avd_buf {
	void *cpu;
	dma_addr_t addr;
	size_t size;
};

/* memory that outlives the capture buffer it was made for */
struct avd_shared_buf {
	struct kref ref;
	struct avd_dev *avd;
	struct avd_buf buf;
};

struct avd_decoded_buffer {
	/* Must be the first field in this struct. */
	struct v4l2_m2m_buffer base;

	struct avd_comp comp;

	/*
	 * Its plane's address and avd_plane_end() when it was last decoded
	 * into. A later frame's job reads these, not the plane's own: a QBUF
	 * with another DMA-BUF frees those under it.
	 */
	dma_addr_t addr;
	u32 end;
	/* the last of its context's runs that writes or reads it, 0 for none */
	u32 run_id;
	/*
	 * The chroma of the monochrome picture decoded here, in the plane: the
	 * decoder writes none, and the client gets neutral samples
	 * (avd_buf_finish()). No bytes for a picture with chroma.
	 */
	u32 mono_offset;
	u32 mono_size;
	/* of 16 bits */
	bool mono_wide;

	/*
	 * AV1: the CDFs saved at the end of the frame decoded here, which a
	 * later frame loads through its primary reference. The CPU copies
	 * them, so they live in the driver's coherent memory: the capture
	 * buffer itself may be cached and non-coherent with the decoder
	 * (V4L2_MEMORY_FLAG_NON_COHERENT), and the driver never touches it.
	 * Freed with the buffer (avd_buf_cleanup()).
	 */
	struct avd_buf av1_cdfs;
	/*
	 * AV1: its segment map, the decoder's alone. A frame that does not
	 * update its map has its primary reference's.
	 */
	struct avd_shared_buf *av1_seg;

	union {
		struct avd_vp9_decoded_buffer_info vp9;
		struct avd_h264_decoded_buffer_info h264;
		struct avd_hevc_decoded_buffer_info hevc;
		struct avd_av1_decoded_buffer_info av1;
	};
};

static inline struct avd_decoded_buffer *
vb2_to_avd_decoded_buf(struct vb2_buffer *buf)
{
	return container_of(buf, struct avd_decoded_buffer, base.vb.vb2_buf);
}

struct avd_decoded_buffer *
avd_get_ref_buf(struct avd_ctx *ctx, struct vb2_v4l2_buffer *dst, u64 timestamp);

struct avd_coded_fmt_ops {
	void (*adjust_decoded_fmt)(struct avd_ctx *ctx,
			struct v4l2_pix_format_mplane *pix_mp);
	void (*submit)(struct avd_ctx *ctx);
	int (*start)(struct avd_ctx *ctx);
	void (*stop)(struct avd_ctx *ctx);
	int (*run)(struct avd_ctx *ctx);
	void (*done)(struct avd_ctx *ctx, struct vb2_v4l2_buffer *src_buf,
		     struct vb2_v4l2_buffer *dst_buf,
		     enum vb2_buffer_state result);
	int (*try_ctrl)(struct avd_ctx *ctx, struct v4l2_ctrl *ctrl);
	enum avd_image_fmt (*get_image_fmt)(struct avd_ctx *ctx,
					    struct v4l2_ctrl *ctrl);
};

enum avd_image_fmt {
	AVD_IMG_FMT_ANY = 0,
	AVD_IMG_FMT_420_8BIT,
	AVD_IMG_FMT_420_10BIT,
	AVD_IMG_FMT_422_8BIT,
	AVD_IMG_FMT_422_10BIT,
};

struct avd_decoded_fmt_desc {
	u32 fourcc;
	enum avd_image_fmt image_fmt;
};

struct avd_coded_fmt_desc {
	u32 fourcc;
	struct v4l2_frmsize_stepwise frmsize;
	const struct avd_ctrls *ctrls;
	const struct avd_coded_fmt_ops *ops;
	unsigned int num_decoded_fmts;
	const struct avd_decoded_fmt_desc *decoded_fmts;
	u32 subsystem_flags;
	unsigned int capability;
	/*
	 * A frame may be of another size than its references: the formats may
	 * change between two frames, the buffers of the old size kept.
	 */
	bool resizes;
};

struct avd_variant {
	unsigned int vp_slots[4];
	unsigned int fifo_slots;
	unsigned int capabilities;
	void (*configure_stream)(struct avd_dev *avd, dma_addr_t addr,
			u8 fifo_idx, u32 vp_slot);
	const char* fw_name;
	unsigned char revision; /* the same as the device tree */
	/* just for convenience */
	u32 vp_slot_offset;
	u32 submit_offset;
	u32 submit_queue_max_offset;
	u32 submit_queue_status_offset;
	unsigned int quirks;
};

struct avd_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct platform_device *pdev;

	const struct firmware *fw; /* fw is lost on suspend */

	void __iomem *code;
	void __iomem *mbox;
	void __iomem *ctrl;

	struct iommu_domain *domain;
	struct iommu_domain *empty_domain;

	struct mutex vdev_lock;
	/*
	 * Held while a job is made of its context's formats and buffers, which
	 * a request may start in the middle of an ioctl. One for the device,
	 * which makes one job at a time: once submitted, the job may end and
	 * its context go. Taken inside vdev_lock.
	 */
	struct mutex run_lock;

	struct reset_control *rstc;

	const struct avd_variant *variant;
	unsigned int capabilities;

	/* the SoC vote from the decoder's load (avd_vote) */
	unsigned int pstate;
	ktime_t run_start, win_start;
	s64 busy_ns;
};

struct avd_segment {
	size_t num;
	u32 instructions[AVD_MAX_INST];
};

struct avd_job {
	enum avd_codec codec;
	size_t num;
	struct avd_segment *segments;
	/* the picture an open H.264 job, its last slice yet to come, is for */
	struct vb2_v4l2_buffer *dst;
};

struct avd_ctx {
	struct v4l2_fh fh;
	struct avd_dev *dev;

	struct v4l2_format coded_fmt;
	struct v4l2_format decoded_fmt;

	const struct avd_coded_fmt_desc *coded_fmt_desc;
	struct v4l2_ctrl_handler ctrl_hdl;
	enum avd_image_fmt image_fmt;
	bool decomp;

	struct delayed_work watchdog_work;

	/*
	 * The last run's number, one for all the slices of a held picture, and
	 * whether the hardware may still have it.
	 */
	u32 run_id;
	bool running;
	/* REMOVE_BUFS has run_lock (avd_buf_cleanup()); under vdev_lock */
	bool removing;

	void *priv;

	struct avd_comp comp;
	int fifo_idx;
	struct avd_job job;
	struct avd_buf inst;
};

int avd_init_job(struct avd_ctx *ctx, enum avd_codec codec, size_t segments);
int avd_submit_job(struct avd_ctx *ctx);
void avd_drop_job(struct avd_ctx *ctx);

int avd_buf_alloc(struct avd_dev *avd, struct avd_buf *buf, size_t size);

/*
 * The last filter's lines left of a tile, the picture's whole height: the same
 * for HEVC and VP9 (CAHDecIxoraHevc::allocWorkBuf_PPS).
 */
static inline size_t avd_sw_left_size(u32 h, u32 bit_depth)
{
	return bit_depth * 192 +
	       (DIV_ROUND_UP(h, 8) + 2) * (bit_depth * 128 + 8);
}

void avd_buf_free(struct avd_dev *avd, struct avd_buf *buf);
struct avd_shared_buf *avd_shared_buf_alloc(struct avd_dev *avd, size_t size);
void avd_shared_buf_put(struct avd_shared_buf *buf);

void avd_reset_coded_fmt(struct avd_ctx *ctx);
void avd_reset_decoded_fmt(struct avd_ctx *ctx);
int avd_init_ctrls(struct avd_ctx *ctx);

void avd_job_finish_no_pm(struct avd_ctx *ctx, enum vb2_buffer_state result);
void avd_job_finish(struct avd_ctx *ctx, enum vb2_buffer_state result);

bool avd_image_fmt_fits(const struct avd_ctx *ctx, enum avd_image_fmt fmt);
int avd_run_preamble(struct avd_ctx *ctx, struct avd_run *run);
void avd_run_postamble(struct avd_ctx *ctx, struct avd_run *run);

/*
 * A VP9 or AV1 frame the driver refused: its buffer may have the layout of one
 * size and hold a picture of another. To the frames that name it, it is a
 * missing reference (avd_stand_in()), and they go on.
 */
static inline void avd_forget_frame(struct avd_run *run)
{
	run->bufs.dst->vb2_buf.copied_timestamp = 0;
}

int avd_stand_in(struct avd_ctx *ctx, struct avd_decoded_buffer **refs,
		 unsigned int num, struct avd_decoded_buffer *other);

extern const struct avd_coded_fmt_ops avd_h264_fmt_ops;
extern const struct avd_coded_fmt_ops avd_hevc_fmt_ops;
extern const struct avd_coded_fmt_ops avd_vp9_fmt_ops;
extern const struct avd_coded_fmt_ops avd_av1_fmt_ops;

extern const struct v4l2_ctrl_ops avd_ctrl_ops;
extern const struct v4l2_ioctl_ops avd_ioctl_ops;
extern const struct vb2_ops avd_queue_ops;

static inline u32 fmt_height(struct avd_ctx *ctx)
{
	return ctx->coded_fmt.fmt.pix_mp.height;
}
static inline u32 fmt_width(struct avd_ctx *ctx)
{
	return ctx->coded_fmt.fmt.pix_mp.width;
}

void fill_comp(struct avd_comp *comp, enum avd_image_fmt image_fmt,
		u32 width, u32 height);

/*
 * Apple Interchange capture (AX12, 8-bit 4:2:0): the picture is the compressed
 * image the decoder keeps for a reference, fill_comp()'s layout from offset 0,
 * which the display controller scans out; there is no linear picture. Its
 * luma tiles are 32 pixels square, its chroma tiles 16 (32 of the picture).
 */
#define AVD_IX_TILE	32

static inline bool avd_fmt_is_ix(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_APPLE_AX12;
}

bool avd_ix_picture_fits(const struct avd_ctx *ctx, u32 width, u32 height,
			 bool mono);
void avd_run_mono(struct avd_ctx *ctx, struct avd_run *run);

static inline struct avd_ctx *file_to_ctx(struct file *filp)
{
	return container_of(file_to_v4l2_fh(filp), struct avd_ctx, fh);
}

/* hw stuff */
int avd_boot(struct avd_dev *avd);
void avd_shutdown(struct avd_dev *avd);

void avd_status(struct avd_dev *avd, u32 vp);

void t8103_configure_stream(struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot);
void t8112_configure_stream(struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot);
void t8122_configure_stream (struct avd_dev *avd, dma_addr_t addr, u8 fifo_idx,
			  u32 vp_slot);

#endif /* AVD_H_ */
