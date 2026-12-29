// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6763 H.264 engine.
 *
 * The VLD reads Annex B directly. Linux configures the picture registers
 * and advances the barrel shifter to the first macroblock. The MC and PP
 * engines require contiguous MM21 Y and UV and use different address units.
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/hrtimer.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/mux/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/unaligned.h>

#include "mt6763-vdec.h"

static bool completion_irq = true;
module_param(completion_irq, bool, 0644);
MODULE_PARM_DESC(completion_irq, "Try the VDEC picture interrupt before polling");

static bool stage_timing;
module_param(stage_timing, bool, 0644);
MODULE_PARM_DESC(stage_timing, "Sample VDEC buffer and hardware timings in microseconds");

#define VLD_CMD			0x008c
#define VLD_RP			0x00b0
#define VLD_BASE64		0x00b4
#define VLD_END64		0x00b8
#define VLD_CONTROL		0x00c0
#define VLD_FETCH		0x00e8
#define VLD_SRAM		0x00f4
#define VLD_RESET		0x0108
#define VLD_WP			0x0110
#define TOP_PRED		0x0828
#define TOP_PIC_MBS		0x0868
#define TOP_MB_COUNT		0x086c
#define TOP_PIC_SIZE		0x0870
#define MC_CODEC		0x1024
#define MC_PP_Y			0x1224
#define MC_PP_C			0x1228
#define MC_REF_Y(i)		(0x13dc + 4 * (i))
#define MC_CHROMA_OFFSET	0x155c
#define MC_OUTPUT_Y		0x1560
#define MC_LIMIT_END		0x1850
#define MC_LIMIT_START		0x1854
#define MC_LIMIT_ENABLE		0x1858
#define MC_VLD_WRAP		0x1a20
#define MC_PP_WRAP		0x1a24
#define AVC_PEEK		0x2000
#define AVC_SHIFT(n)		(AVC_PEEK + 4 * (n))
#define AVC_MODE		0x2084
#define AVC_SPS			0x2088
#define AVC_FIRST_MB		0x208c
#define AVC_PPS			0x2090
#define AVC_PPS_CABAC		BIT(0)
#define AVC_PPS_LISTS		0x2094
#define AVC_SLICE_TYPE		0x2098
#define AVC_SLICE_PARAMS	0x209c
#define AVC_MAX_PIC_NUM		0x20a0
#define AVC_CUR_PIC_NUM		0x20a4
#define AVC_REF_PIC_NUM		0x20a8
#define AVC_RESET_LIST		0x2228
#define AVC_PRED_WEIGHTS	0x2230
#define AVC_CABAC_INIT		0x2234
#define AVC_START		0x2238
#define AVC_STATUS		0x225c
#define AVC_PICTURE		0x2278
#define AVC_PICTURE_DONE	BIT(31)
#define AVC_ERROR_MASK		0x2280
#define AVC_ERROR		0x2284
#define AVC_RESET		0x228c
#define MV_REF(i)		(0x3180 + 4 * (i))
#define MV_POC			0x3200
#define MV_TOP_POC		0x3204
#define MV_BOTTOM_POC		0x3208
#define MV_OUTPUT		0x320c
#define MISC_PDN		0x5000
#define MISC_LIMIT_ENABLE	0x5028
#define MISC_Y_START		0x503c
#define MISC_Y_END		0x5040
#define MISC_MV_START		0x5054
#define MISC_MV_END		0x5058
#define MISC_INT		0x50a4
#define MISC_INT_DONE		BIT(16)
#define MISC_WEIGHT_CTRL	0x50f0
#define MISC_BREAK		0x5100
#define MISC_BREAK_ACK		0x5104

/* Keep disjoint, page-separated regions within one translated allocation. */
#define FIFO_OFFSET		SZ_4K
#define FIFO_SIZE		(MT6763_MAX_SLICE + SZ_4K)
#define PRED_OFFSET		0x43000
#define VLD_WRAP_OFFSET		0x54000
#define PP_WRAP_OFFSET		0x75000
#define MV_OFFSET		0xb6000
#define GUARD			0xa5

static_assert(FIFO_OFFSET + FIFO_SIZE + SZ_4K <= PRED_OFFSET);
static_assert(PRED_OFFSET + SZ_64K + SZ_4K <= VLD_WRAP_OFFSET);
static_assert(VLD_WRAP_OFFSET + SZ_128K + SZ_4K <= PP_WRAP_OFFSET);
static_assert(PP_WRAP_OFFSET + SZ_256K + SZ_4K <= MV_OFFSET);

/* MV, reference picture, output picture, reference MV. Each ends in a guard. */
#define MAX_Y(w, h)		((w) * MT6763_MM21_HEIGHT(h))
#define PIC_SPAN(w, h)		(ALIGN(MAX_Y(w, h) * 3 / 2, SZ_4K) + SZ_4K)
#define MV_SPAN(mv)		((mv) + SZ_4K)
#define DEFINE_GEOMETRY(name, w, h, step, mv, work)				\
	static_assert(MAX_Y(w, h) / 4 + 512 <= (mv));				\
	static_assert(MV_OFFSET + 2 * (MV_SPAN(mv) + PIC_SPAN(w, h)) <= (work));	\
	static const struct mt6763_geometry name = {				\
		.max_width = (w), .max_height = (h), .height_step = (step),	\
		.work_size = (work), .mv_size = (mv),				\
		.ref_offset = MV_OFFSET + MV_SPAN(mv),				\
		.out_offset = MV_OFFSET + MV_SPAN(mv) + PIC_SPAN(w, h),		\
		.ref_mv_offset = MV_OFFSET + MV_SPAN(mv) + 2 * PIC_SPAN(w, h),	\
	}

DEFINE_GEOMETRY(vga, MT6763_VGA_WIDTH, MT6763_VGA_HEIGHT, 32, SZ_128K, SZ_2M);
DEFINE_GEOMETRY(fhd, 1920, 1088, 16, SZ_512K, SZ_8M);

const struct mt6763_geometry *mt6763_h264_geometry(bool extended)
{
	return extended ? &fhd : &vga;
}

struct avc_frame {
	unsigned int width;
	unsigned int height;
	unsigned int y_size; /* Includes all MM21 tile rows. */
	unsigned int header_bits;
	unsigned int frame_bits;
	unsigned int poc_bits;
	u32 sps;
	u32 pps;
	u32 lists;
	u32 params;
	u32 frame_num;
	u32 poc;
	u32 weight_start;
	u32 weight_end;
	bool idr;
	bool predicted;
	bool b_slice;
	bool spatial;
	bool save_mv;
	u8 count[2];
	u8 list[2][16];
	unsigned int num_refs;
	struct {
		u64 ts;
		u32 pic_num;
		u32 poc;
		u32 y_dma;
		u32 mv_dma;
		u32 index;
	} ref[MT6763_MAX_REFS];
};

struct avc_bits {
	const u8 *src;
	unsigned int size;
	unsigned int pos;
	unsigned int skipped;
	bool invalid;
};

static u32 get_bits(struct avc_bits *b, unsigned int n)
{
	u32 value = 0;

	while (n--) {
		unsigned int byte = b->pos / 8;

		if (!(b->pos % 8) && byte >= 2 && byte < b->size && b->src[byte] == 3 &&
		    !b->src[byte - 1] && !b->src[byte - 2]) {
			b->skipped += 8;
			b->pos += 8;
			byte++;
		}
		if (byte >= b->size) {
			b->invalid = true;
			return 0;
		}
		value = value << 1 | ((b->src[byte] >> (7 - b->pos % 8)) & 1);
		b->pos++;
	}
	return value;
}

/* Every syntax element accepted here fits into a 16-bit unsigned value. */
static u32 get_ue(struct avc_bits *b)
{
	unsigned int zeros = 0;

	while (!get_bits(b, 1)) {
		if (b->invalid || ++zeros > 16) {
			b->invalid = true;
			return 0;
		}
	}
	return BIT(zeros) - 1 + get_bits(b, zeros);
}

static int get_se(struct avc_bits *b)
{
	int code = get_ue(b);

	return code & 1 ? (code + 1) / 2 : -(code / 2);
}

/* Progressive short-term list initialization, H.264 section 8.2.4. */
static bool before(const struct v4l2_h264_dpb_entry *a,
		   const struct v4l2_h264_dpb_entry *b, int poc, bool b_slice, bool l1)
{
	int x = a->top_field_order_cnt, y = b->top_field_order_cnt;

	if (!b_slice)
		return (int)a->pic_num > (int)b->pic_num;
	if ((x < poc) != (y < poc))
		return (x < poc) != l1;
	return x < poc ? x > y : x < y;
}

static int init_lists(struct avc_frame *f, const struct v4l2_ctrl_h264_decode_params *dec,
		      unsigned int limit)
{
	u32 max_pic_num = BIT(f->frame_bits);
	unsigned int i, j, l, refs = 0;

	for (i = 0; i < ARRAY_SIZE(dec->dpb); i++) {
		const struct v4l2_h264_dpb_entry *entry = &dec->dpb[i];
		u32 age = (f->frame_num - entry->frame_num) & (max_pic_num - 1);

		if (!(entry->flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;
		if (f->idr || refs >= limit ||
		    entry->flags != (V4L2_H264_DPB_ENTRY_FLAG_VALID |
				     V4L2_H264_DPB_ENTRY_FLAG_ACTIVE) ||
		    entry->fields != V4L2_H264_FRAME_REF ||
		    entry->top_field_order_cnt != entry->bottom_field_order_cnt ||
		    entry->frame_num >= max_pic_num || !age ||
		    entry->pic_num != f->frame_num - age)
			return -EINVAL;
		for (j = 0; j < refs; j++) {
			const struct v4l2_h264_dpb_entry *r = &dec->dpb[f->list[0][j]];

			if (entry->frame_num == r->frame_num ||
			    entry->reference_ts == r->reference_ts ||
			    (f->b_slice && entry->top_field_order_cnt == r->top_field_order_cnt))
				return -EINVAL;
		}
		for (l = 0; l <= f->b_slice; l++) {
			u8 *list = f->list[l];

			for (j = refs; j; j--) {
				if (!before(entry, &dec->dpb[list[j - 1]],
					    dec->top_field_order_cnt, f->b_slice, l))
					break;
				list[j] = list[j - 1];
			}
			list[j] = i;
		}
		refs++;
	}
	if (f->b_slice && refs > 1 && !memcmp(f->list[0], f->list[1], refs)) {
		u8 tmp = f->list[1][0];

		f->list[1][0] = f->list[1][1];
		f->list[1][1] = tmp;
	}
	return refs;
}

static int edit_list(struct avc_bits *b, struct avc_frame *f,
		     const struct v4l2_ctrl_h264_decode_params *dec, unsigned int l,
		     unsigned int available)
{
	unsigned int i, j, idx, n = f->count[l];
	u32 pred = f->frame_num, mask = BIT(f->frame_bits) - 1;
	u8 *list = f->list[l];

	if (get_bits(b, 1)) {
		for (i = 0; ; i++) {
			u32 idc = get_ue(b), delta;

			if (idc == 3)
				break;
			if (i >= n || idc > 1)
				return -EINVAL;
			delta = get_ue(b) + 1;
			if (delta > mask + 1)
				return -EINVAL;
			pred = (idc ? pred + delta : pred - delta) & mask;
			for (idx = 0; idx < ARRAY_SIZE(dec->dpb); idx++)
				if ((dec->dpb[idx].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE) &&
				    dec->dpb[idx].frame_num == pred)
					break;
			if (idx == ARRAY_SIZE(dec->dpb))
				return -EINVAL;
			/* The same picture may appear twice with different weights. */
			for (j = i; j < available && list[j] != idx; j++)
				;
			if (j == ARRAY_SIZE(f->list[l]))
				j--;
			else if (j == available)
				available++;
			memmove(list + i + 1, list + i, j - i);
			list[i] = idx;
		}
	}
	if (available < n)
		return -EINVAL;

	/* Deduplicate both lists into bounded private DMA slots. */
	for (i = 0; i < n; i++) {
		const struct v4l2_h264_dpb_entry *r = &dec->dpb[list[i]];

		for (j = 0; j < f->num_refs; j++)
			if (f->ref[j].ts == r->reference_ts)
				break;
		if (j >= ARRAY_SIZE(f->ref))
			return -EINVAL;
		if (j == f->num_refs) {
			f->ref[j].ts = r->reference_ts;
			f->ref[j].pic_num = r->pic_num & GENMASK(18, 0);
			f->ref[j].poc = r->top_field_order_cnt & GENMASK(17, 0);
			f->num_refs++;
		}
		list[i] = j;
	}
	return 0;
}

static unsigned int header_bits(const struct avc_bits *b)
{
	/* Four-byte prefix and NAL header, excluding emulation prevention. */
	return 40 + b->pos - b->skipped;
}

static int parse_weights(struct avc_bits *b, struct avc_frame *f)
{
	unsigned int i, l, c;

	f->weight_start = header_bits(b);
	if (get_ue(b) > 7 || get_ue(b) > 7)
		return -EINVAL;
	for (l = 0; l <= f->b_slice; l++) {
		for (i = 0; i < f->count[l]; i++) {
			for (c = 0; c < 2; c++) {
				unsigned int j;

				if (!get_bits(b, 1))
					continue;
				for (j = 0; j < 2 * (c + 1); j++) {
					int v = get_se(b);

					if (v < -128 || v > 127)
						return -EINVAL;
				}
			}
		}
	}
	f->weight_end = header_bits(b);
	return 0;
}

static int parse_slice(struct avc_frame *f, const struct v4l2_ctrl_h264_pps *pps,
		       const struct v4l2_ctrl_h264_decode_params *dec,
		       const u8 *nal, unsigned int size, unsigned int refs)
{
	struct avc_bits b = { .src = nal + 1, .size = size - 1 };
	unsigned int type, deblock = 0, ref = dec->nal_ref_idc, cabac = 0;
	int delta, alpha = 0, beta = 0;
	unsigned int i;

	/* Exactly one complete slice. Reject embedded NALs and invalid escapes. */
	if (*nal != (ref << 5 | (f->idr ? 5 : 1)))
		return -EINVAL;
	for (i = 3; i < size; i++) {
		if (nal[i - 1] || nal[i - 2])
			continue;
		if (nal[i] < 3 || (nal[i] == 3 && (i + 1 == size || nal[i + 1] > 3)))
			return -EINVAL;
	}
	if (get_ue(&b))
		return -EINVAL;
	type = get_ue(&b);
	if (type > 9 || type % 5 != (f->predicted ? f->b_slice : 2) ||
	    get_ue(&b) != pps->pic_parameter_set_id ||
	    get_bits(&b, f->frame_bits) != f->frame_num)
		return -EINVAL;
	if (f->idr && get_ue(&b) != dec->idr_pic_id)
		return -EINVAL;
	if (f->poc_bits && get_bits(&b, f->poc_bits) != dec->pic_order_cnt_lsb)
		return -EINVAL;

	if (f->b_slice)
		f->spatial = get_bits(&b, 1);
	if (f->predicted) {
		bool override = get_bits(&b, 1);

		for (i = 0; i <= f->b_slice; i++) {
			u32 n = override ? get_ue(&b) : (f->lists >> (i * 5)) & 31;

			if (n >= ARRAY_SIZE(f->list[i]))
				return -EINVAL;
			f->count[i] = n + 1;
		}
		for (i = 0; i <= f->b_slice; i++)
			if (edit_list(&b, f, dec, i, refs))
				return -EINVAL;
		if (f->b_slice ? pps->weighted_bipred_idc == 1 :
		    (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED))
			if (parse_weights(&b, f))
				return -EINVAL;
	}
	if (f->idr) {
		if (get_bits(&b, 2) & 1)
			return -EINVAL;
	} else if (ref && get_bits(&b, 1)) {
		/* Userspace applies marking to its DPB after this picture. */
		for (i = 0; ; i++) {
			u32 op = get_ue(&b);

			if (!op)
				break;
			if (i >= 16 || op != 1 || get_ue(&b) >= BIT(f->frame_bits))
				return -EINVAL;
		}
	}
	if (f->predicted && (f->pps & AVC_PPS_CABAC)) {
		cabac = get_ue(&b);
		if (cabac > 2)
			return -EINVAL;
	}

	delta = get_se(&b);
	if (delta + pps->pic_init_qp_minus26 < -26 ||
	    delta + pps->pic_init_qp_minus26 > 25)
		return -EINVAL;
	if (pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) {
		deblock = get_ue(&b);
		if (deblock > 2)
			return -EINVAL;
		if (deblock != 1) {
			alpha = get_se(&b);
			beta = get_se(&b);
			if (abs(alpha) > 6 || abs(beta) > 6)
				return -EINVAL;
		}
	}

	if (b.invalid || b.pos + 1 >= b.size * 8)
		return -EINVAL;
	f->header_bits = header_bits(&b);
	if (f->pps & AVC_PPS_CABAC) {
		/* The hardware consumes the alignment bits during CABAC init. */
		while (b.pos % 8)
			if (!get_bits(&b, 1))
				return -EINVAL;
		if (b.pos + 9 > b.size * 8)
			return -EINVAL;
	}
	f->params = (delta & 0x7f) | (deblock << 7) | ((alpha & 0xf) << 9) |
		    ((beta & 0xf) << 13) | (ref << 17) | (f->idr << 19) | (cabac << 20);
	return 0;
}

static int avc_params(struct mt6763_ctx *ctx, struct avc_frame *f, unsigned int bytes)
{
	const struct v4l2_ctrl_h264_sps *sps = ctx->sps->p_cur.p_h264_sps;
	const struct v4l2_ctrl_h264_pps *pps = ctx->pps->p_cur.p_h264_pps;
	const struct v4l2_ctrl_h264_decode_params *dec = ctx->decode->p_cur.p_h264_decode_params;
	unsigned int modes = V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE |
			     V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE;
	int ret;

	f->idr = dec->flags == V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC;
	f->b_slice = dec->flags == V4L2_H264_DECODE_PARAM_FLAG_BFRAME;
	f->predicted = f->b_slice || dec->flags == V4L2_H264_DECODE_PARAM_FLAG_PFRAME;
	if (dec->flags && !f->predicted && !f->idr)
		return -EINVAL;
	if (sps->profile_idc == 66) {
		if (f->b_slice || pps->weighted_bipred_idc ||
		    (pps->flags & (modes | V4L2_H264_PPS_FLAG_WEIGHTED_PRED)))
			return -EINVAL;
	} else if (sps->profile_idc == 77) {
		if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
			return -EINVAL;
	} else if (sps->profile_idc != 100) {
		return -EINVAL;
	}
	f->save_mv = sps->profile_idc != 66 && dec->nal_ref_idc;

	if (sps->chroma_format_idc != 1 ||
	    sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8 ||
	    sps->max_num_ref_frames > ARRAY_SIZE(dec->dpb) ||
	    sps->log2_max_frame_num_minus4 > 12 ||
	    sps->flags != (V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY |
			   V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE))
		return -EINVAL;
	f->width = ctx->src_fmt.width;
	f->height = ctx->src_fmt.height;
	f->y_size = f->width * MT6763_MM21_HEIGHT(f->height);
	if (sps->pic_width_in_mbs_minus1 + 1 != f->width / 16 ||
	    sps->pic_height_in_map_units_minus1 + 1 != f->height / 16)
		return -EINVAL;
	f->sps = 0x340001 | (sps->log2_max_frame_num_minus4 << 2) |
		 (sps->max_num_ref_frames << 13);
	if (sps->pic_order_cnt_type == 2) {
		f->sps |= 2 << 6;
	} else if (!sps->pic_order_cnt_type) {
		if (sps->log2_max_pic_order_cnt_lsb_minus4 > 12)
			return -EINVAL;
		f->poc_bits = sps->log2_max_pic_order_cnt_lsb_minus4 + 4;
		if ((dec->top_field_order_cnt & (BIT(f->poc_bits) - 1)) != dec->pic_order_cnt_lsb)
			return -EINVAL;
		f->sps |= sps->log2_max_pic_order_cnt_lsb_minus4 << 8;
	} else {
		return -EINVAL;
	}
	if (dec->pic_order_cnt_bit_size != f->poc_bits)
		return -EINVAL;

	/* Intra pictures do not consume either default prediction list. */
	if (pps->seq_parameter_set_id != sps->seq_parameter_set_id ||
	    pps->num_slice_groups_minus1 || pps->weighted_bipred_idc > 2 ||
	    pps->pic_init_qp_minus26 < -26 || pps->pic_init_qp_minus26 > 25 ||
	    abs(pps->chroma_qp_index_offset) > 12 || abs(pps->second_chroma_qp_index_offset) > 12 ||
	    pps->num_ref_idx_l0_default_active_minus1 > 15 ||
	    pps->num_ref_idx_l1_default_active_minus1 > 15 ||
	    pps->flags & ~(modes | V4L2_H264_PPS_FLAG_WEIGHTED_PRED |
			   V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT |
			   V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED))
		return -EINVAL;
	f->lists = pps->num_ref_idx_l0_default_active_minus1 |
		   (pps->num_ref_idx_l1_default_active_minus1 << 5);

	f->pps = (pps->weighted_bipred_idc << 3) |
		 ((pps->pic_init_qp_minus26 & 0x3f) << 5) |
		 ((pps->chroma_qp_index_offset & 0x1f) << 11) |
		 ((pps->second_chroma_qp_index_offset & 0x1f) << 19);
	if (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED)
		f->pps |= BIT(2);
	if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)
		f->pps |= AVC_PPS_CABAC;
	if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
		f->pps |= BIT(18);
	if (pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT)
		f->pps |= BIT(16);
	if (pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED)
		f->pps |= BIT(17);
	f->frame_bits = sps->log2_max_frame_num_minus4 + 4;
	f->frame_num = dec->frame_num;
	f->poc = dec->top_field_order_cnt & GENMASK(17, 0);
	if (dec->top_field_order_cnt != dec->bottom_field_order_cnt ||
	    f->frame_num >= BIT(f->frame_bits) || dec->nal_ref_idc > 3)
		return -EINVAL;
	if (f->idr && (!dec->nal_ref_idc || f->frame_num))
		return -EINVAL;

	ret = init_lists(f, dec, sps->max_num_ref_frames);
	if (ret < 0)
		return ret;
	return parse_slice(f, pps, dec, ctx->vdec->workbuf + FIFO_OFFSET + 4, bytes - 4, ret);
}

static int wait_sram(void __iomem *base)
{
	u32 status;

	return readl_poll_timeout(base + VLD_SRAM, status,
				  !(status & BIT(15)) || (status & BIT(0)), 2, 50000);
}

static int vld_fetch(void __iomem *base, dma_addr_t dma)
{
	u32 start = dma + FIFO_OFFSET;
	u32 end = start + FIFO_SIZE;
	u32 status, val;
	int ret;

	ret = wait_sram(base);
	if (ret)
		return ret;

	/* AVC power and sub-block clock masks for uncompressed output. */
	writel(0x101, base + VLD_RESET);
	writel(2, base + 0x5084);
	val = readl(base + MISC_PDN);
	writel((val & 0xff400000) | 0x801ff0, base + MISC_PDN);
	writel(0x1f7, base + 0x50c8);
	writel(0x53e30180, base + 0x50cc);
	writel(0xffffffe1, base + 0x5178);
	writel(0, base + 0x50f4);
	writel(2, base + 0x5084);
	writel(0, base + VLD_RESET);
	writel(1, base + 0x50ec);
	writel(0x10, base + 0x5004);
	writel(0x65ff10, base + 0x5160);

	writel(BIT(18), base + VLD_CONTROL);
	writel(0xae00e007, base + AVC_MODE);
	writel(readl(base + 0x854) | BIT(0), base + 0x854);
	writel(6, base + MC_CODEC);
	/* FIFO bounds count 64-byte units. The pointers count bytes. */
	writel(start >> 6, base + VLD_BASE64);
	writel(end >> 6, base + VLD_END64);
	writel(readl(base + 0xec) | BIT(28), base + 0xec);
	writel(dma + PRED_OFFSET, base + TOP_PRED);
	writel(1, base + AVC_RESET);
	writel(0, base + AVC_RESET);
	ret = wait_sram(base);
	if (ret)
		return ret;

	writel(readl(base + VLD_WP) | BIT(0), base + VLD_WP);
	writel(start, base + VLD_RP);
	writel(start, base + VLD_RP);
	writel(end, base + VLD_WP);
	writel(1, base + AVC_RESET);
	writel(BIT(8), base + VLD_RESET);
	writel(0, base + VLD_RESET);
	writel(0, base + 0xcc);
	/* FETCH_OK is a level, also high when idle. Check the prefix too. */
	writel(BIT(20), base + VLD_CMD);
	readl(base + VLD_FETCH);
	usleep_range(10, 20);
	ret = readl_poll_timeout(base + VLD_FETCH, status, status & BIT(0), 2, 50000);
	if (ret)
		return ret;

	/* Reading an empty shifter can block the bus indefinitely. */
	writel(BIT(23), base + VLD_CMD);
	writel(0, base + AVC_RESET);
	return readl(base + AVC_PEEK) == 1 ? 0 : -EIO;
}

static int setup_reference(void __iomem *base, const struct avc_frame *f)
{
	unsigned int i, l;
	u32 status;
	int ret;

	writel(0, base + 0x1564);
	writel(1, base + AVC_RESET_LIST);
	ret = readl_poll_timeout(base + AVC_RESET_LIST, status, !(status & BIT(0)), 2, 2000);
	if (ret)
		return ret;

	writel(BIT(f->frame_bits), base + AVC_MAX_PIC_NUM);
	writel(f->frame_num, base + AVC_CUR_PIC_NUM);
	/* Unused indices must never point to a previous context's scratch. */
	for (i = 0; i < 32; i++)
		writel(f->ref[0].mv_dma >> 4, base + MV_REF(i));

	/* The three banks are P list 0, B list 0 and B list 1. Each bank
	 * has 32 picture addresses and 16 pairs of field attributes.
	 */
	for (l = 0; l <= f->b_slice; l++) {
		u32 bank = (l + f->b_slice) * 0x80;

		for (i = 0; i < 32; i++) {
			unsigned int slot = i < f->count[l] ? f->list[l][i] : 0;

			writel(f->ref[slot].y_dma, base + MC_REF_Y(i) + bank);
			writel(0, base + 0x3000 + bank + i * 4);
		}
		for (i = 0; i < f->count[l]; i++) {
			unsigned int slot = f->list[l][i];
			u32 param = BIT(21) | (f->ref[slot].index << 23);
			u32 mv = f->ref[slot].mv_dma >> 4;

			writel(f->ref[slot].pic_num, base + AVC_REF_PIC_NUM + bank + i * 4);
			if (f->b_slice)
				param |= f->ref[slot].poc;
			writel(param, base + 0x3000 + bank + i * 8);
			writel(param | BIT(22), base + 0x3004 + bank + i * 8);
			if (l) {
				/* Reduced MV mode, bottom field starts 32 bytes later. */
				writel(mv, base + MV_REF(2 * i));
				writel(mv + 2, base + MV_REF(2 * i + 1));
			}
		}
	}
	return 0;
}

static void shift_bits(void __iomem *base, unsigned int bits)
{
	while (bits) {
		unsigned int n = min(bits, 32U);

		readl(base + AVC_SHIFT(n));
		bits -= n;
	}
}

static int program_frame(struct mt6763_vdec *vdec, const struct avc_frame *f)
{
	const struct mt6763_geometry *g = vdec->geometry;
	void __iomem *base = vdec->regs;
	u32 mb_cols = f->width / 16, mb_rows = f->height / 16;
	u32 dma = vdec->dma, luma = dma + g->out_offset, mv = dma + MV_OFFSET;
	u32 chroma = luma + f->y_size, end = chroma + f->y_size / 2;
	u32 val;
	int ret;

	writel(f->sps, base + AVC_SPS);
	writel((mb_rows - 1) << 16 | (mb_cols - 1), base + TOP_PIC_MBS);
	writel(0, base + 0x900);
	writel(f->pps, base + AVC_PPS);
	writel(f->lists, base + AVC_PPS_LISTS);
	writel(readl(base + AVC_FIRST_MB) & ~GENMASK(16, 0), base + AVC_FIRST_MB);
	val = readl(base + AVC_SLICE_TYPE) & GENMASK(12, 0);
	if (f->predicted) {
		val |= (f->b_slice << 13) | (f->spatial << 19) | ((f->count[0] - 1) << 20);
		if (f->b_slice)
			val |= (f->count[1] - 1) << 25;
	} else {
		val |= 2 << 13;
	}
	writel(val, base + AVC_SLICE_TYPE);
	if (f->predicted) {
		ret = setup_reference(base, f);
		if (ret)
			return ret;
	} else {
		writel(f->frame_num, base + AVC_CUR_PIC_NUM);
	}

	/* VLD consumes explicit weight tables itself. Advance only through
	 * the header on either side, leaving CABAC alignment to the engine.
	 */
	if (f->weight_end) {
		u32 ctrl = readl(base + MISC_WEIGHT_CTRL);

		shift_bits(base, f->weight_start);
		writel(ctrl | BIT(0), base + MISC_WEIGHT_CTRL);
		writel(1, base + AVC_PRED_WEIGHTS);
		/* WEIGHTS reads as nonzero on completion, unlike RESET_LIST. */
		ret = readl_poll_timeout(base + AVC_PRED_WEIGHTS, val, val, 2, 2000);
		writel(ctrl & ~BIT(0), base + MISC_WEIGHT_CTRL);
		if (ret)
			return ret;
	}
	shift_bits(base, f->header_bits - f->weight_end);
	writel(f->poc, base + MV_TOP_POC);
	writel(f->poc, base + MV_BOTTOM_POC);
	writel(f->poc, base + MV_POC);
	writel(readl(base + 0x3220) | BIT(5), base + 0x3220);

	/* One frame with MC and PP writing the same two tiled planes. */
	writel(3, base + 0x5004);
	writel(4, base + 0x1090);
	writel(U32_MAX, base + 0x858);
	writel(f->width, base + 0x1208);
	writel(f->height, base + 0x120c);
	writel(0x10, base + 0x5004);
	writel(f->width | (f->height << 16), base + TOP_PIC_SIZE);
	writel(0x3fdfbcff, base + AVC_ERROR_MASK);
	writel(1, base + 0x1220);
	writel(luma >> 9, base + MC_PP_Y);
	writel(chroma >> 8, base + MC_PP_C);
	writel(1, base + 0x1250);
	writel(3, base + 0x1238);
	writel(mb_cols - 1, base + 0x1260);
	writel(mb_rows - 1, base + 0x1264);
	writel(mb_cols, base + 0x122c);
	writel(end >> 4, base + MC_LIMIT_END);
	writel(luma >> 4, base + MC_LIMIT_START);
	writel(1, base + MC_LIMIT_ENABLE);
	writel(BIT(17), base + 0x15e4);
	writel(luma, base + MC_OUTPUT_Y);
	writel(f->y_size, base + MC_CHROMA_OFFSET);
	writel(mb_cols, base + 0x1980);
	writel(0xf900a03b, base + 0x22c8);
	writel(mv >> 4, base + MV_OUTPUT);

	writel(f->params, base + AVC_SLICE_PARAMS);
	if (f->pps & AVC_PPS_CABAC)
		writel(1, base + AVC_CABAC_INIT);
	ret = readl_poll_timeout(base + AVC_STATUS, val, !(val & BIT(25)), 2, 2000);
	if (ret)
		return ret;
	writel(readl(base + 0x15e4) | BIT(12), base + 0x15e4);
	writel(readl(base + 0x1920) | BIT(24), base + 0x1920);
	writel((readl(base + 0x1768) & ~GENMASK(2, 0)) | 4, base + 0x1768);
	writel(readl(base + MISC_WEIGHT_CTRL) | BIT(0), base + MISC_WEIGHT_CTRL);
	writel(mb_rows * mb_cols, base + TOP_MB_COUNT);
	writel(U32_MAX, base + 0x850);
	writel(dma + VLD_WRAP_OFFSET, base + MC_VLD_WRAP);
	writel(dma + PP_WRAP_OFFSET, base + MC_PP_WRAP);
	writel(0x1201, base + 0x22d0);
	writel(0x204008, base + 0x22d4);
	writel((readl(base + 0x89c) & ~GENMASK(12, 0)) | 0x400, base + 0x89c);

	/* Program both hardware range checks before starting any output DMA. */
	writel(readl(base + MISC_LIMIT_ENABLE) | BIT(0), base + MISC_LIMIT_ENABLE);
	writel(luma, base + MISC_Y_START);
	writel(end, base + MISC_Y_END);
	writel(mv, base + MISC_MV_START);
	writel(mv + g->mv_size, base + MISC_MV_END);
	writel(0xae00e007, base + AVC_MODE);
	return (readl(base + MISC_INT) & MISC_INT_DONE) ? -EIO : 0;
}

static int vld_stop(void __iomem *base)
{
	u32 status;
	int ret;

	/* Drain the VDEC master before reset, disconnect and power removal. */
	writel(1, base + MISC_BREAK);
	ret = readl_poll_timeout(base + MISC_BREAK_ACK, status,
				 (status & 0x11) == 0x11, 2, 50000);
	writel(1, base + VLD_RESET);
	writel(0, base + VLD_RESET);
	readl(base + VLD_RESET);
	return ret;
}

/* A level IRQ must stay masked until the worker acknowledges MISC_INT. */
static bool mask_picture_irq(struct mt6763_vdec *vdec)
{
	if (!atomic_xchg(&vdec->irq_armed, 0))
		return false;
	disable_irq_nosync(vdec->irq);
	return true;
}

irqreturn_t mt6763_h264_irq(int irq, void *data)
{
	struct mt6763_vdec *vdec = data;

	/* Mask even unexpected assertions. Only a latched DONE can wake us. */
	if (mask_picture_irq(vdec) && (readl(vdec->regs + MISC_INT) & MISC_INT_DONE)) {
		WRITE_ONCE(vdec->picture_done, true);
		wake_up(&vdec->picture_wait);
	}

	return IRQ_HANDLED;
}

static int start_picture(struct mt6763_vdec *vdec, u32 *status)
{
	const s64 budget_us = 200000;
	void __iomem *intr = vdec->regs + MISC_INT;
	/* Keep the same policy until we have drained this picture's IRQ. */
	bool use_irq = READ_ONCE(completion_irq);
	bool signalled = false;
	u32 start_status = 0;
	s64 left = budget_us;
	ktime_t deadline;
	int ret = -ETIMEDOUT;

	if (use_irq) {
		WRITE_ONCE(vdec->picture_done, false);
		atomic_set(&vdec->irq_armed, 1);
		enable_irq(vdec->irq);
	}
	writel(1, vdec->regs + AVC_START);

	/* Some boards latch DONE without delivering an IRQ. Share one budget. */
	if (use_irq) {
		ktime_t start = ktime_get();
		u32 sample;

		deadline = ktime_add_us(start, left);
		/* Flush the START write via the non-destructive DONE latch. */
		start_status = readl(intr);
		sample = start_status;
		/*
		 * Like the MT6763 Android WAITISR path, touch MISC_INT between
		 * waits. IRQ delivery can coincide with this read. Bound
		 * the latency of a missing IRQ independently of the tick rate.
		 */
		while (!(sample & MISC_INT_DONE) && ktime_us_delta(ktime_get(), start) < 10000) {
			signalled = !wait_event_hrtimeout(vdec->picture_wait,
							  READ_ONCE(vdec->picture_done),
							  ns_to_ktime(250 * NSEC_PER_USEC));
			if (signalled)
				break;
			sample = readl(intr);
		}
		left = ktime_us_delta(deadline, ktime_get());
	}

	/* A zero poll timeout means forever. */
	if (left > 0)
		ret = readl_poll_timeout(intr, *status, *status & MISC_INT_DONE, 20, left);

	if (use_irq) {
		/* The IRQ may have won the race during polling. Drain before ACK. */
		mask_picture_irq(vdec);
		synchronize_irq(vdec->irq);
		/* Cover descheduling and DONE racing the last poll. */
		if (ret) {
			*status = readl(intr);
			if (*status & MISC_INT_DONE)
				ret = 0;
		}
		dev_dbg(vdec->dev,
			"picture IRQ %d, MISC_INT %#x, start %#x, wait %d, elapsed %lld us\n",
			READ_ONCE(vdec->picture_done), *status,
			start_status, signalled, budget_us - left);
	}
	return ret;
}

static int submit_picture(struct mt6763_vdec *vdec, const struct avc_frame *f)
{
	void __iomem *base = vdec->regs;
	void __iomem *intr = base + MISC_INT;
	u32 mask, status;
	int ret;

	ret = vld_fetch(base, vdec->dma);
	if (ret)
		return ret;
	ret = program_frame(vdec, f);
	if (ret)
		return ret;

	ret = start_picture(vdec, &status);
	if (ret)
		return ret;

	writel(status | BIT(4) | BIT(0), intr);
	writel(readl(intr) & ~BIT(4), intr);
	status = readl(base + AVC_PICTURE);
	mask = readl(base + AVC_ERROR_MASK);
	if (!(status & AVC_PICTURE_DONE) || (readl(base + AVC_ERROR) & mask))
		return -EBADMSG;
	return 0;
}

static int decode(struct mt6763_vdec *vdec, const struct avc_frame *f)
{
	int ret, err;

	ret = pm_runtime_resume_and_get(vdec->dev);
	if (ret < 0)
		return ret;
	ret = clk_prepare_enable(vdec->clk);
	if (ret)
		goto suspend;
	ret = mux_state_select(vdec->mux);
	if (ret)
		goto disable;

	ret = submit_picture(vdec, f);
	err = vld_stop(vdec->regs);
	if (err) {
		vdec->broken = true;
		dev_err(vdec->dev, "decoder failed to drain, blocking further submissions\n");
		ret = err;
	}
	err = mux_state_deselect(vdec->mux);
	if (err)
		ret = err;
disable:
	clk_disable_unprepare(vdec->clk);
suspend:
	err = pm_runtime_put_sync_suspend(vdec->dev);
	return err < 0 ? err : ret;
}

static int avc_reference(struct mt6763_ctx *ctx, struct vb2_buffer *dst,
			 struct avc_frame *f)
{
	struct mt6763_vdec *vdec = ctx->vdec;
	const struct mt6763_geometry *g = vdec->geometry;
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	unsigned int span = g->out_offset - g->ref_offset;
	unsigned int i, size = f->y_size;

	for (i = 0; i < f->num_refs; i++) {
		struct vb2_buffer *ref = vb2_find_buffer(q, f->ref[i].ts);
		u8 *frame = vdec->workbuf + g->ref_offset;
		u8 *mv = vdec->workbuf + g->ref_mv_offset;
		u32 dma = vdec->dma + g->ref_offset;
		u32 mv_dma = vdec->dma + g->ref_mv_offset;

		if (!ref || ref == dst || ref->state == VB2_BUF_STATE_ACTIVE ||
		    ref->state == VB2_BUF_STATE_ERROR || ref->num_planes != 2 ||
		    vb2_plane_size(ref, 0) < size || vb2_plane_size(ref, 1) < size / 2 ||
		    ref->index >= 32)
			return -EINVAL;
		if (i) {
			int ret = mt6763_vdec_extra(vdec, i - 1, &frame, &dma);

			if (ret)
				return ret;
			memset(frame, 0, span + g->mv_size + 2 * SZ_4K);
			memset(frame, GUARD, SZ_4K);
			frame += SZ_4K;
			dma += SZ_4K;
			mv = frame + span;
			mv_dma = dma + span;
			memset(frame + size * 3 / 2, GUARD, SZ_4K);
			memset(mv + g->mv_size, GUARD, SZ_4K);
		}
		if (f->b_slice) {
			void *saved = mt6763_vdec_mv(ref, false);

			if (!saved)
				return -EINVAL;
			memcpy(mv, saved, g->mv_size);
		}
		memcpy(frame, vb2_plane_vaddr(ref, 0), size);
		memcpy(frame + size, vb2_plane_vaddr(ref, 1), size / 2);
		f->ref[i].y_dma = dma;
		f->ref[i].mv_dma = mv_dma;
		f->ref[i].index = ref->index;
	}
	return 0;
}

static int prepare_fifo(struct mt6763_ctx *ctx, struct avc_frame *f, struct vb2_buffer *src)
{
	static const u8 aud[] = { 0, 0, 0, 1, 9, 0xf0 };
	unsigned int bytes = vb2_get_plane_payload(src, 0);
	u8 *fifo = ctx->vdec->workbuf + FIFO_OFFSET;
	int ret;

	if (bytes < 7 || bytes > MT6763_MAX_SLICE)
		return -EINVAL;
	/*
	 * Parse only the private copy submitted to VLD. Normalize Annex B to
	 * a four-byte prefix and terminate the picture with a delimiter.
	 */
	memcpy(fifo, vb2_plane_vaddr(src, 0), bytes);
	if (get_unaligned_be32(fifo) >> 8 == 1) {
		memmove(fifo + 1, fifo, bytes++);
		fifo[0] = 0;
	}
	if (get_unaligned_be32(fifo) != 1)
		return -EINVAL;

	mutex_lock(ctx->ctrls.lock);
	ret = avc_params(ctx, f, bytes);
	mutex_unlock(ctx->ctrls.lock);
	if (ret)
		return ret;
	memcpy(fifo + bytes, aud, sizeof(aud));
	return 0;
}

int mt6763_h264_run(struct mt6763_ctx *ctx, struct vb2_buffer *src, struct vb2_buffer *dst)
{
	struct mt6763_vdec *vdec = ctx->vdec;
	const struct mt6763_geometry *g = vdec->geometry;
	struct avc_frame frame = {};
	u8 *buf = vdec->workbuf;
	void *mv = NULL;
	bool sample = READ_ONCE(stage_timing) &&
		      (ctx->sequence[1] == 1 || !(ctx->sequence[1] % 16));
	ktime_t start, prepared, synced, done, readable;
	unsigned int bytes, i;
	int ret;
	const unsigned int guard[] = {
		0, PRED_OFFSET - SZ_4K, VLD_WRAP_OFFSET - SZ_4K, PP_WRAP_OFFSET - SZ_4K,
		MV_OFFSET - SZ_4K, g->ref_offset - SZ_4K, g->out_offset - SZ_4K,
		g->ref_mv_offset - SZ_4K, g->ref_mv_offset + g->mv_size,
	};

	if (vdec->broken)
		return -EIO;

	if (sample)
		start = ktime_get();
	/* Separate each context's data, and keep the hardware off userspace pages. */
	memset(buf, 0, g->work_size);
	ret = prepare_fifo(ctx, &frame, src);
	if (ret)
		return ret;
	if (frame.predicted) {
		ret = avc_reference(ctx, dst, &frame);
		if (ret)
			return ret;
	}

	if (frame.save_mv) {
		mv = mt6763_vdec_mv(dst, true);
		if (!mv)
			return -ENOMEM;
	}
	bytes = frame.y_size;
	for (i = 0; i < ARRAY_SIZE(guard); i++)
		memset(buf + guard[i], GUARD, SZ_4K);
	memset(buf + g->out_offset + bytes * 3 / 2, GUARD, SZ_4K);
	if (sample)
		prepared = ktime_get();
	if (vdec->work_sgt) {
		flush_kernel_vmap_range(buf, g->work_size);
		dma_sync_sgtable_for_device(vdec->dev, vdec->work_sgt, DMA_BIDIRECTIONAL);
	}
	dma_wmb();
	if (sample)
		synced = ktime_get();
	ret = decode(vdec, &frame);
	if (sample)
		done = ktime_get();
	dma_rmb();
	/* Reclaim the whole mapping on errors too, before inspecting guards
	 * or allowing the next request to clear the working set.
	 */
	if (vdec->work_sgt) {
		invalidate_kernel_vmap_range(buf, g->work_size);
		dma_sync_sgtable_for_cpu(vdec->dev, vdec->work_sgt, DMA_BIDIRECTIONAL);
	}
	if (sample)
		readable = ktime_get();
	for (i = 0; i < ARRAY_SIZE(guard); i++)
		if (memchr_inv(buf + guard[i], GUARD, SZ_4K))
			goto overrun;
	for (i = 1; i < frame.num_refs; i++) {
		u8 *extra = vdec->extra[i - 1].cpu;
		u8 *end = extra + SZ_4K + g->out_offset - g->ref_offset + g->mv_size;

		if (memchr_inv(extra, GUARD, SZ_4K) ||
		    memchr_inv(extra + SZ_4K + bytes * 3 / 2, GUARD, SZ_4K) ||
		    memchr_inv(end, GUARD, SZ_4K))
			goto overrun;
	}
	if (memchr_inv(buf + g->out_offset + bytes * 3 / 2, GUARD, SZ_4K))
		goto overrun;
	if (ret)
		return ret;
	if (mv)
		memcpy(mv, buf + MV_OFFSET, g->mv_size);
	memcpy(vb2_plane_vaddr(dst, 0), buf + g->out_offset, bytes);
	memcpy(vb2_plane_vaddr(dst, 1), buf + g->out_offset + bytes, bytes / 2);
	if (sample)
		dev_info(vdec->dev,
			 "frame %u cached=%d us prepare=%lld to_dev=%lld decode=%lld to_cpu=%lld copy=%lld\n",
			 ctx->sequence[1], !!vdec->work_sgt, ktime_us_delta(prepared, start),
			 ktime_us_delta(synced, prepared), ktime_us_delta(done, synced),
			 ktime_us_delta(readable, done), ktime_us_delta(ktime_get(), readable));
	return 0;

overrun:
	vdec->broken = true;
	dev_err(vdec->dev, "decoder crossed a DMA boundary, blocking further submissions\n");
	return -EOVERFLOW;
}
