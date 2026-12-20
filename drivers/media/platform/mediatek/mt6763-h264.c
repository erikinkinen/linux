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
#include <linux/iopoll.h>
#include <linux/mux/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/unaligned.h>

#include "mt6763-vdec.h"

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
#define MISC_BREAK		0x5100
#define MISC_BREAK_ACK		0x5104

/* Keep disjoint, page-separated regions within one translated allocation. */
#define FIFO_OFFSET		SZ_4K
#define FIFO_SIZE		(MT6763_MAX_SLICE + SZ_4K)
#define PRED_OFFSET		0x43000
#define VLD_WRAP_OFFSET		0x54000
#define PP_WRAP_OFFSET		0x75000
#define MV_OFFSET		0xb6000
#define MV_SIZE			SZ_128K
#define REF_OFFSET		0xd7000
#define REF_MV_OFFSET		0x1bb000
#define OUT_OFFSET		0x149000
#define MAX_Y			(MT6763_MAX_WIDTH * MT6763_MAX_HEIGHT)
#define GUARD			0xa5

struct avc_frame {
	unsigned int width;
	unsigned int height;
	unsigned int header_bits;
	unsigned int frame_bits;
	unsigned int poc_bits;
	u32 sps;
	u32 pps;
	u32 lists;
	u32 params;
	u32 frame_num;
	u32 poc;
	u32 ref_num;
	u64 ref_ts;
	bool predicted;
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

static int parse_slice(struct avc_frame *f, const struct v4l2_ctrl_h264_pps *pps,
		       const struct v4l2_ctrl_h264_decode_params *dec,
		       const u8 *nal, unsigned int size)
{
	struct avc_bits b = { .src = nal + 1, .size = size - 1 };
	unsigned int type, deblock = 0, ref = dec->nal_ref_idc;
	int delta, alpha = 0, beta = 0;
	unsigned int i;

	/* Exactly one complete slice. Reject embedded NALs and invalid escapes. */
	if (*nal != (ref << 5 | (f->predicted ? 1 : 5)))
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
	if (type > 9 || type % 5 != (f->predicted ? 0 : 2) ||
	    get_ue(&b) != pps->pic_parameter_set_id ||
	    get_bits(&b, f->frame_bits) != f->frame_num)
		return -EINVAL;

	if (f->predicted) {
		/* One default reference, no list modification or adaptive marking. */
		if (get_bits(&b, 1) && get_ue(&b))
			return -EINVAL;
		if (get_bits(&b, 1) || (ref && get_bits(&b, 1)))
			return -EINVAL;
	} else {
		if (get_ue(&b) != dec->idr_pic_id)
			return -EINVAL;
		if (f->poc_bits && get_bits(&b, f->poc_bits) != dec->pic_order_cnt_lsb)
			return -EINVAL;
		if (get_bits(&b, 2) & 1)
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
	f->header_bits = 40 + b.pos - b.skipped;
	if (f->pps & AVC_PPS_CABAC) {
		/* The hardware consumes the alignment bits during CABAC init. */
		while (b.pos % 8)
			if (!get_bits(&b, 1))
				return -EINVAL;
		if (b.pos + 9 > b.size * 8)
			return -EINVAL;
	}
	f->params = (delta & 0x7f) | (deblock << 7) | ((alpha & 0xf) << 9) |
		    ((beta & 0xf) << 13) | (ref << 17) | (!f->predicted << 19);
	return 0;
}

static int avc_params(struct mt6763_ctx *ctx, struct avc_frame *f, unsigned int bytes)
{
	const struct v4l2_ctrl_h264_sps *sps = ctx->sps->p_cur.p_h264_sps;
	const struct v4l2_ctrl_h264_pps *pps = ctx->pps->p_cur.p_h264_pps;
	const struct v4l2_ctrl_h264_decode_params *dec = ctx->decode->p_cur.p_h264_decode_params;
	unsigned int modes = V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE |
			     V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE;
	unsigned int i, refs = 0;

	/* Also accept self-contained High profile IDRs with CABAC and 8x8 transforms. */
	if (sps->profile_idc == 100) {
		if (dec->flags != V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC ||
		    sps->pic_order_cnt_type || (pps->flags & modes) != modes)
			return -EINVAL;
	} else if (sps->profile_idc != 66 || (pps->flags & modes)) {
		return -EINVAL;
	}

	if (sps->chroma_format_idc != 1 ||
	    sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8 ||
	    sps->max_num_ref_frames != 1 ||
	    sps->log2_max_frame_num_minus4 > 12 ||
	    sps->flags != (V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY |
			   V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE))
		return -EINVAL;
	f->width = ctx->src_fmt.width;
	f->height = ctx->src_fmt.height;
	if (sps->pic_width_in_mbs_minus1 + 1 != f->width / 16 ||
	    sps->pic_height_in_map_units_minus1 + 1 != f->height / 16)
		return -EINVAL;
	f->predicted = dec->flags == V4L2_H264_DECODE_PARAM_FLAG_PFRAME;
	f->sps = 0x342001 | (sps->log2_max_frame_num_minus4 << 2);
	if (sps->pic_order_cnt_type == 2) {
		f->sps |= 2 << 6;
	} else if (!sps->pic_order_cnt_type && !f->predicted) {
		if (sps->log2_max_pic_order_cnt_lsb_minus4 > 12 ||
		    dec->top_field_order_cnt != dec->pic_order_cnt_lsb)
			return -EINVAL;
		f->poc_bits = sps->log2_max_pic_order_cnt_lsb_minus4 + 4;
		f->sps |= sps->log2_max_pic_order_cnt_lsb_minus4 << 8;
	} else {
		return -EINVAL;
	}
	if (dec->pic_order_cnt_bit_size != f->poc_bits)
		return -EINVAL;

	/* Intra pictures do not consume either default prediction list. */
	if (pps->seq_parameter_set_id != sps->seq_parameter_set_id ||
	    pps->num_slice_groups_minus1 || pps->weighted_bipred_idc ||
	    pps->num_ref_idx_l0_default_active_minus1 > 1 ||
	    pps->num_ref_idx_l1_default_active_minus1 > 1 ||
	    pps->flags & ~(modes | V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT |
			   V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED))
		return -EINVAL;
	f->lists = pps->num_ref_idx_l0_default_active_minus1 |
		   (pps->num_ref_idx_l1_default_active_minus1 << 5);
	if (f->predicted && f->lists)
		return -EINVAL;

	f->pps = ((pps->pic_init_qp_minus26 & 0x3f) << 5) |
		 ((pps->chroma_qp_index_offset & 0x1f) << 11) |
		 ((pps->second_chroma_qp_index_offset & 0x1f) << 19);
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
	if (!f->predicted && (dec->flags != V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC ||
			      !dec->nal_ref_idc || f->frame_num))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(dec->dpb); i++) {
		const struct v4l2_h264_dpb_entry *entry = &dec->dpb[i];

		if (!(entry->flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;
		if (entry->flags != (V4L2_H264_DPB_ENTRY_FLAG_VALID |
				     V4L2_H264_DPB_ENTRY_FLAG_ACTIVE) ||
		    entry->fields != V4L2_H264_FRAME_REF)
			return -EINVAL;
		f->ref_num = entry->pic_num & GENMASK(18, 0);
		f->ref_ts = entry->reference_ts;
		refs++;
	}
	if (refs != f->predicted)
		return -EINVAL;

	return parse_slice(f, pps, dec, ctx->vdec->workbuf + FIFO_OFFSET + 4, bytes - 4);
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

static int setup_reference(void __iomem *base, const struct avc_frame *f, u32 y, u32 mv)
{
	unsigned int i;
	u32 status;
	int ret;

	/* Every entry addresses the same private short-term reference. */
	writel(0, base + 0x1564);
	writel(1, base + AVC_RESET_LIST);
	ret = readl_poll_timeout(base + AVC_RESET_LIST, status, !(status & BIT(0)), 2, 2000);
	if (ret)
		return ret;

	writel(BIT(f->frame_bits), base + AVC_MAX_PIC_NUM);
	writel(f->frame_num, base + AVC_CUR_PIC_NUM);
	for (i = 0; i < 32; i++) {
		writel(y, base + MC_REF_Y(i));
		writel(mv >> 4, base + MV_REF(i));
		writel(0, base + 0x3000 + 4 * i);
	}
	writel(f->ref_num, base + AVC_REF_PIC_NUM);
	writel(BIT(21), base + 0x3000);
	writel(BIT(21) | BIT(22), base + 0x3004);
	return 0;
}

static int program_frame(struct mt6763_vdec *vdec, const struct avc_frame *f)
{
	void __iomem *base = vdec->regs;
	u32 mb_cols = f->width / 16, mb_rows = f->height / 16;
	u32 dma = vdec->dma, luma = dma + OUT_OFFSET, mv = dma + MV_OFFSET;
	u32 y_size = f->width * f->height;
	u32 chroma = luma + y_size, end = chroma + y_size / 2;
	unsigned int bits = f->header_bits;
	u32 val;
	int ret;

	/* Each read advances by 1 to 32 RBSP bits. */
	while (bits) {
		unsigned int n = min(bits, 32U);

		readl(base + AVC_SHIFT(n));
		bits -= n;
	}

	/* Progressive, 4:2:0, eight bits, one reference. */
	writel(f->sps, base + AVC_SPS);
	writel((mb_rows - 1) << 16 | (mb_cols - 1), base + TOP_PIC_MBS);
	writel(0, base + 0x900);
	writel(f->pps, base + AVC_PPS);
	writel(f->lists, base + AVC_PPS_LISTS);
	writel(readl(base + AVC_FIRST_MB) & ~GENMASK(16, 0), base + AVC_FIRST_MB);
	val = readl(base + AVC_SLICE_TYPE) & GENMASK(12, 0);
	writel(f->predicted ? val : val | (2 << 13), base + AVC_SLICE_TYPE);
	if (f->predicted) {
		ret = setup_reference(base, f, dma + REF_OFFSET, dma + REF_MV_OFFSET);
		if (ret)
			return ret;
	} else {
		writel(0, base + AVC_CUR_PIC_NUM);
	}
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
	writel(y_size, base + MC_CHROMA_OFFSET);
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
	writel(readl(base + 0x50f0) | BIT(0), base + 0x50f0);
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
	writel(mv + MV_SIZE, base + MISC_MV_END);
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

	/* Picture completion is latched even when the interrupt line is masked. */
	writel(1, base + AVC_START);
	ret = readl_poll_timeout(intr, status, status & MISC_INT_DONE, 20, 200000);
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
			 const struct avc_frame *f)
{
	struct vb2_queue *q = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct vb2_buffer *ref = vb2_find_buffer(q, f->ref_ts);
	u8 *frame = ctx->vdec->workbuf + REF_OFFSET;
	unsigned int size = f->width * f->height;

	if (!ref || ref == dst || ref->state == VB2_BUF_STATE_ACTIVE ||
	    ref->state == VB2_BUF_STATE_ERROR || ref->num_planes != 2 ||
	    vb2_plane_size(ref, 0) < size || vb2_plane_size(ref, 1) < size / 2)
		return -EINVAL;
	memcpy(frame, vb2_plane_vaddr(ref, 0), size);
	memcpy(frame + size, vb2_plane_vaddr(ref, 1), size / 2);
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
	struct avc_frame frame = {};
	u8 *buf = vdec->workbuf;
	unsigned int bytes, i;
	int ret;
	const unsigned int guard[] = {
		0, PRED_OFFSET - SZ_4K, VLD_WRAP_OFFSET - SZ_4K, PP_WRAP_OFFSET - SZ_4K,
		MV_OFFSET - SZ_4K, REF_OFFSET - SZ_4K, OUT_OFFSET - SZ_4K,
		REF_MV_OFFSET - SZ_4K, REF_MV_OFFSET + MV_SIZE,
	};

	BUILD_BUG_ON(FIFO_OFFSET + FIFO_SIZE > PRED_OFFSET - SZ_4K);
	BUILD_BUG_ON(MAX_Y / 4 + 512 > MV_SIZE);
	BUILD_BUG_ON(MV_OFFSET + MV_SIZE > REF_OFFSET - SZ_4K);
	BUILD_BUG_ON(REF_OFFSET + MAX_Y * 3 / 2 > OUT_OFFSET - SZ_4K);
	BUILD_BUG_ON(OUT_OFFSET + MAX_Y * 3 / 2 > REF_MV_OFFSET - SZ_4K);
	BUILD_BUG_ON(REF_MV_OFFSET + MV_SIZE + SZ_4K > MT6763_WORK_SIZE);
	if (vdec->broken)
		return -EIO;

	/* Separate each context's data, and keep the hardware off userspace pages. */
	memset(buf, 0, MT6763_WORK_SIZE);
	ret = prepare_fifo(ctx, &frame, src);
	if (ret)
		return ret;
	if (frame.predicted) {
		ret = avc_reference(ctx, dst, &frame);
		if (ret)
			return ret;
	}

	bytes = frame.width * frame.height;
	for (i = 0; i < ARRAY_SIZE(guard); i++)
		memset(buf + guard[i], GUARD, SZ_4K);
	memset(buf + OUT_OFFSET + bytes * 3 / 2, GUARD, SZ_4K);
	dma_wmb();
	ret = decode(vdec, &frame);
	dma_rmb();
	for (i = 0; i < ARRAY_SIZE(guard); i++)
		if (memchr_inv(buf + guard[i], GUARD, SZ_4K))
			goto overrun;
	if (memchr_inv(buf + OUT_OFFSET + bytes * 3 / 2, GUARD, SZ_4K))
		goto overrun;
	if (ret)
		return ret;
	memcpy(vb2_plane_vaddr(dst, 0), buf + OUT_OFFSET, bytes);
	memcpy(vb2_plane_vaddr(dst, 1), buf + OUT_OFFSET + bytes, bytes / 2);
	return 0;

overrun:
	vdec->broken = true;
	dev_err(vdec->dev, "decoder crossed a DMA boundary, blocking further submissions\n");
	return -EOVERFLOW;
}
