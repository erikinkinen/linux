// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/units.h>

#include <video/mipi_display.h>
#include <video/videomode.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_encoder.h>
#include <drm/display/drm_dsc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"

#define DSI_START		0x00
#define SLEEPOUT_START			BIT(2)
#define SLEEPOUT_DONE			BIT(6)
#define SLEEPIN_DONE			BIT(15)
#define DSI_TIME_CON0		0xa0

#define DSI_INTEN		0x08

#define DSI_INTSTA		0x0c
#define LPRX_RD_RDY_INT_FLAG		BIT(0)
#define CMD_DONE_INT_FLAG		BIT(1)
#define TE_RDY_INT_FLAG			BIT(2)
#define VM_DONE_INT_FLAG		BIT(3)
#define FRAME_DONE_INT_FLAG		BIT(4)	/* command-mode frame drained to GRAM */
#define DSI_BUSY			BIT(31)

#define DSI_CON_CTRL		0x10
#define DSI_RESET			BIT(0)
#define DSI_EN				BIT(1)
#define DPHY_RESET			BIT(2)
#define DSI_CM_WAIT_FIFO_FULL_EN		BIT(27)

#define DSI_MODE_CTRL		0x14
#define MODE				(3)
#define CMD_MODE			0
#define SYNC_PULSE_MODE			1
#define SYNC_EVENT_MODE			2
#define BURST_MODE			3
#define FRM_MODE			BIT(16)
#define MIX_MODE			BIT(17)
#define SLEEP_MODE			BIT(20)
#define LANE_ULPM_AS_L0			BIT(3)

#define DSI_TXRX_CTRL		0x18
#define DSI_CMD_TYPE1_HS		0x6c
#define CMD_HS_HFP_BLANKING_HS_EN	BIT(16)

#define DSI_MEM_CONTI		0x90
#define DSI_WMEM_CONTI			0x3c

/* Command-mode DSI buffer / FIFO bandwidth-request thresholds (N4 family). */
#define DSI_CM_WAIT_DATA_EVERY_LINE_EN	BIT(24)
#define DSI_RESERVED		0xf0
#define DSI_VDE_BLOCK_ULTRA		BIT(29)
#define DSI_DEBUG_SEL		0x170
#define MM_RST_SEL			BIT(10)
#define DSI_BUF_CON0		0x400
#define DSI_BUF_CON1		0x404
#define DSI_TX_BUF_RW_TIMES	0x410
#define DSI_PHY_LCPAT		0x100
#define DSI_BUF_SODI_HIGH	0x414
#define DSI_BUF_SODI_LOW	0x418
#define DSI_BUF_PREULTRA_HIGH	0x424
#define DSI_BUF_PREULTRA_LOW	0x428
#define DSI_BUF_ULTRA_HIGH	0x42c
#define DSI_BUF_ULTRA_LOW	0x430
#define DSI_BUF_URGENT_HIGH	0x434
#define DSI_BUF_URGENT_LOW	0x438
#define VC_NUM				BIT(1)
#define LANE_NUM			GENMASK(5, 2)
#define DIS_EOT				BIT(6)
#define NULL_EN				BIT(7)
#define TE_FREERUN			BIT(8)
#define EXT_TE_EN			BIT(9)
#define EXT_TE_EDGE			BIT(10)
#define MAX_RTN_SIZE			GENMASK(15, 12)
#define HSTX_CKLP_EN			BIT(16)

#define DSI_PSCTRL		0x1c
#define DSI_PS_WC			GENMASK(14, 0)
#define DSI_PS_SEL			GENMASK(19, 16)
#define PACKED_PS_16BIT_RGB565		0
#define PACKED_PS_18BIT_RGB666		1
#define LOOSELY_PS_24BIT_RGB666		2
#define PACKED_PS_24BIT_RGB888		3
#define PS_DSC_24BIT			5

#define DSI_VSA_NL		0x20
#define DSI_VBP_NL		0x24
#define DSI_VFP_NL		0x28
#define DSI_VACT_NL		0x2C
#define VACT_NL				GENMASK(14, 0)
#define DSI_SIZE_CON		0x38
#define DSI_HEIGHT				GENMASK(30, 16)
#define DSI_WIDTH				GENMASK(14, 0)
#define DSI_HSA_WC		0x50
#define DSI_HBP_WC		0x54
#define DSI_HFP_WC		0x58
#define MT6763_DSI_BLANK_WC		GENMASK(11, 0)
#define HFP_HS_VB_PS_WC		GENMASK(30, 16)
#define HFP_HS_EN			BIT(31)

#define DSI_CMDQ_SIZE		0x60
#define CMDQ_SIZE			GENMASK(5, 0)
#define CMDQ_SIZE_EXT			GENMASK(7, 0)
#define CMDQ_SIZE_SEL		BIT(15)

#define DSI_HSTX_CKL_WC		0x64
#define HSTX_CKL_WC			GENMASK(15, 2)

#define DSI_RX_DATA0		0x74
#define DSI_RX_DATA1		0x78
#define DSI_RX_DATA2		0x7c
#define DSI_RX_DATA3		0x80

#define DSI_RACK		0x84
#define RACK				BIT(0)

#define DSI_PHY_LCCON		0x104
#define LC_HS_TX_EN			BIT(0)
#define LC_ULPM_EN			BIT(1)
#define LC_WAKEUP_EN			BIT(2)

#define DSI_PHY_LD0CON		0x108
#define LD0_HS_TX_EN			BIT(0)
#define LD0_ULPM_EN			BIT(1)
#define LD0_WAKEUP_EN			BIT(2)

#define DSI_PHY_TIMECON0	0x110
#define LPX				GENMASK(7, 0)
#define HS_PREP				GENMASK(15, 8)
#define HS_ZERO				GENMASK(23, 16)
#define HS_TRAIL			GENMASK(31, 24)

#define DSI_PHY_TIMECON1	0x114
#define TA_GO				GENMASK(7, 0)
#define TA_SURE				GENMASK(15, 8)
#define TA_GET				GENMASK(23, 16)
#define DA_HS_EXIT			GENMASK(31, 24)

#define DSI_PHY_TIMECON2	0x118
#define CONT_DET			GENMASK(7, 0)
#define DA_HS_SYNC			GENMASK(15, 8)
#define CLK_ZERO			GENMASK(23, 16)
#define CLK_TRAIL			GENMASK(31, 24)

#define DSI_PHY_TIMECON3	0x11c
#define CLK_HS_PREP			GENMASK(7, 0)
#define CLK_HS_POST			GENMASK(15, 8)
#define CLK_HS_EXIT			GENMASK(23, 16)

/* DSI_VM_CMD_CON */
#define VM_CMD_EN			BIT(0)
#define TS_VFP_EN			BIT(5)

/* DSI_SHADOW_DEBUG */
#define FORCE_COMMIT			BIT(0)
#define BYPASS_SHADOW			BIT(1)

/* CMDQ related bits */
#define CONFIG				GENMASK(7, 0)
#define SHORT_PACKET			0
#define LONG_PACKET			2
#define BTA				BIT(2)
#define HSTX				BIT(3)
#define DATA_ID				GENMASK(15, 8)
#define DATA_0				GENMASK(23, 16)
#define DATA_1				GENMASK(31, 24)

#define NS_TO_CYCLE(n, c)    ((n) / (c) + (((n) % (c)) ? 1 : 0))

#define MTK_DSI_HOST_IS_READ(type) \
	((type == MIPI_DSI_GENERIC_READ_REQUEST_0_PARAM) || \
	(type == MIPI_DSI_GENERIC_READ_REQUEST_1_PARAM) || \
	(type == MIPI_DSI_GENERIC_READ_REQUEST_2_PARAM) || \
	(type == MIPI_DSI_DCS_READ))

#define MTK_DSI_IS_LONG_RESP(type) \
	(((type) == MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE) || \
	((type) == MIPI_DSI_RX_DCS_LONG_READ_RESPONSE))

struct mtk_phy_timing {
	u32 cont_det;
	u32 lpx;
	u32 da_hs_prepare;
	u32 da_hs_zero;
	u32 da_hs_trail;

	u32 ta_go;
	u32 ta_sure;
	u32 ta_get;
	u32 da_hs_exit;

	u32 clk_hs_zero;
	u32 clk_hs_trail;

	u32 clk_hs_prepare;
	u32 clk_hs_post;
	u32 clk_hs_exit;
};

struct phy;
struct mtk_dsi;

struct mtk_dsi_cmd_buf_data {
	u16 depth;
	u8 buffer_unit;
	u8 sram_unit;
	u8 in_width;
	u8 urgent_lo_us;
	u8 urgent_hi_us;
	u8 preultra_hi_us;
	u8 preultra_lo_us;
	u8 ultra_hi_us;
	u8 ultra_lo_us;
	bool wait_data_every_line;
};

struct mtk_dsi_driver_data {
	void (*calculate_phy_timing)(u32 rate_mhz, struct mtk_phy_timing *timing);
	void (*config_vdo_timing)(struct mtk_dsi *dsi);
	enum drm_mode_status (*validate_mode)(struct mtk_dsi *dsi,
					      const struct drm_display_mode *mode);
	u32 max_lane_rate_kbps;
	bool sync_pulse_lp_rate;
	bool hs_clock_on_video_start;
	bool controller_ulps;
	bool defer_phy_power_on;
	bool ack_cmd_irq_while_busy;
	bool has_relay_clk;
	const u32 reg_cmdq_off;
	const u32 reg_vm_cmd_off;
	const u32 reg_shadow_dbg_off;
	bool has_shadow_ctl;
	bool power_before_connect;
	bool shadow_bypass_only;
	bool wait_fifo_full;
	bool has_size_ctl;
	bool skip_hstx_ckl_wc;
	bool ignore_no_eot;
	bool phy_lcpat;
	bool skip_vm_cmd_in_cmd_mode;
	bool clear_intsta_on_enable;
	bool cmdq_long_packet_ctl;
	bool cmdq_size_ext;
	bool support_per_frame_lp;
	bool cmd_hs_hfp_blanking;
	const struct mtk_dsi_cmd_buf_data *cmd_buf_data;
};

struct mtk_dsi {
	int irq;
	struct device *dev;
	struct mipi_dsi_host host;
	struct drm_encoder encoder;
	struct drm_bridge bridge;
	struct drm_bridge *next_bridge;
	struct drm_connector *connector;
	struct phy *phy;

	void __iomem *regs;

	struct clk *engine_clk;
	struct clk *digital_clk;
	struct clk *relay_clk;
	struct clk *hs_clk;

	u32 data_rate;
	unsigned long hs_rate;

	unsigned long mode_flags;
	enum mipi_dsi_pixel_format format;
	unsigned int lanes;
	struct drm_dsc_config *dsc;
	struct videomode vm;
	struct mtk_phy_timing phy_timing;
	int refcount;
	bool enabled;
	bool lanes_ready;
	bool phy_powered;
	u32 irq_data;
	wait_queue_head_t irq_wait_queue;
	const struct mtk_dsi_driver_data *driver_data;
	struct cmdq_client_reg cmdq_reg;

	/* Command-mode CRTC vblank and frame completion. */
	void (*vblank_cb)(void *data);
	void *vblank_cb_data;
	bool frame_pending;
};

static inline struct mtk_dsi *bridge_to_dsi(struct drm_bridge *b)
{
	return container_of(b, struct mtk_dsi, bridge);
}

static inline struct mtk_dsi *host_to_dsi(struct mipi_dsi_host *h)
{
	return container_of(h, struct mtk_dsi, host);
}

static void mtk_dsi_mask(struct mtk_dsi *dsi, u32 offset, u32 mask, u32 data)
{
	u32 temp = readl(dsi->regs + offset);

	writel((temp & ~mask) | (data & mask), dsi->regs + offset);
}

static void mt6789_dsi_phy_timing(u32 rate_mhz, struct mtk_phy_timing *timing)
{
	u32 ui = max(1000 / rate_mhz, 1U);
	u32 cycle_ns = 8000 / rate_mhz;
	u32 prepare, zero;

	/* MT6789 byte-clock timing counts, including controller constraints. */
	timing->lpx = 75 / cycle_ns + 1;
	prepare = (64 + 5 * ui) / cycle_ns + 1;
	zero = (200 + 10 * ui) / cycle_ns;
	timing->da_hs_zero = zero > prepare ? zero - prepare : zero;
	timing->da_hs_trail = max(9 * ui / cycle_ns, (80 + 5 * ui) / cycle_ns);
	timing->ta_go = 4 * timing->lpx;
	timing->ta_sure = 3 * timing->lpx / 2;
	timing->ta_get = 5 * timing->lpx;
	timing->da_hs_exit = (125 / cycle_ns + 1) | 1;
	timing->clk_hs_prepare = 64 / cycle_ns;
	zero = 350 / cycle_ns;
	timing->clk_hs_zero = zero > timing->clk_hs_prepare ?
		zero - timing->clk_hs_prepare : zero;
	timing->clk_hs_trail = 80 / cycle_ns;
	timing->clk_hs_exit = 125 / cycle_ns + 1;
	timing->clk_hs_post = (90 + 52 * ui) / cycle_ns;
	timing->cont_det = 3;
	timing->lpx = ALIGN(timing->lpx, 2);
	timing->da_hs_prepare = max(ALIGN(prepare, 2), 6U);
}

static void mt6877_dsi_phy_timing(u32 rate_mhz, struct mtk_phy_timing *timing)
{
	u32 ui = 1000 / rate_mhz + 1;
	u32 cycle_ns = 8000 / rate_mhz + 1;
	u32 prepare, zero;

	timing->lpx = rate_mhz * 75 / 8000 + 1;
	prepare = (64 + 5 * ui) / cycle_ns + 1;
	zero = (200 + 10 * ui) / cycle_ns;
	timing->da_hs_prepare = prepare;
	timing->da_hs_zero = zero > prepare ? zero - prepare : zero;
	timing->da_hs_trail = (4 * ui + 80) * rate_mhz / 8000 + 1;
	timing->ta_get = 5 * timing->lpx;
	timing->ta_sure = 3 * timing->lpx / 2;
	timing->ta_go = 4 * timing->lpx;
	timing->da_hs_exit = 2 * timing->lpx;
	timing->clk_hs_prepare = max(80 * rate_mhz / 8000, 1U);
	timing->clk_hs_zero = 400 / cycle_ns;
	timing->clk_hs_trail = max(100 * rate_mhz / 8000 + 1, 2U);
	timing->clk_hs_exit = 2 * timing->lpx;
	timing->clk_hs_post = (96 + 52 * ui) / cycle_ns;
}

static void mt6878_dsi_phy_timing(u32 rate_mhz, struct mtk_phy_timing *timing)
{
	u32 ui = max(1000 / rate_mhz, 1U);
	u32 cycle_ns = max(8000 / rate_mhz, 1U);
	u32 prepare;

	timing->lpx = DIV_ROUND_UP(75, cycle_ns) + 1;
	prepare = DIV_ROUND_UP(64 + 5 * ui, cycle_ns) + 1;
	timing->da_hs_zero = DIV_ROUND_UP(200 + 10 * ui, cycle_ns);
	if (timing->da_hs_zero > prepare)
		timing->da_hs_zero -= prepare;
	timing->da_hs_prepare = max(round_up(prepare, 2), 6U);
	timing->da_hs_trail = DIV_ROUND_UP(max(9 * ui, 80 + 5 * ui), cycle_ns);
	timing->ta_go = 4 * timing->lpx;
	timing->ta_sure = 3 * timing->lpx / 2;
	timing->ta_get = 5 * timing->lpx;
	timing->da_hs_exit = DIV_ROUND_UP(125, cycle_ns) + 1;
	timing->clk_hs_prepare = DIV_ROUND_UP(64, cycle_ns);
	timing->clk_hs_zero = DIV_ROUND_UP(350, cycle_ns);
	if (timing->clk_hs_zero > timing->clk_hs_prepare)
		timing->clk_hs_zero -= timing->clk_hs_prepare;
	timing->clk_hs_trail = DIV_ROUND_UP(80, cycle_ns);
	timing->clk_hs_exit = DIV_ROUND_UP(125, cycle_ns) + 1;
	timing->clk_hs_post = DIV_ROUND_UP(90 + 52 * ui, cycle_ns);
	timing->cont_det = 3;

	timing->lpx = round_up(timing->lpx, 2);
	timing->da_hs_exit |= 1;
}

static void mtk_dsi_calc_phy_timing(const struct mtk_dsi *dsi, u32 rate,
				    struct mtk_phy_timing *timing)
{
	u32 data_rate_mhz = DIV_ROUND_UP(rate, HZ_PER_MHZ);

	timing->lpx = (60 * data_rate_mhz / (8 * 1000)) + 1;
	timing->da_hs_prepare = (80 * data_rate_mhz + 4 * 1000) / 8000;
	timing->da_hs_zero = (170 * data_rate_mhz + 10 * 1000) / 8000 + 1 -
			     timing->da_hs_prepare;
	timing->da_hs_trail = timing->da_hs_prepare + 1;

	timing->ta_go = 4 * timing->lpx - 2;
	timing->ta_sure = timing->lpx + 2;
	timing->ta_get = 4 * timing->lpx;
	timing->da_hs_exit = 2 * timing->lpx + 1;

	timing->clk_hs_prepare = 70 * data_rate_mhz / (8 * 1000);
	timing->clk_hs_post = timing->clk_hs_prepare + 8;
	timing->clk_hs_trail = timing->clk_hs_prepare;
	timing->clk_hs_zero = timing->clk_hs_trail * 4;
	timing->clk_hs_exit = 2 * timing->clk_hs_trail;
	timing->cont_det = 0;
	if (dsi->driver_data->calculate_phy_timing)
		dsi->driver_data->calculate_phy_timing(data_rate_mhz, timing);
}

static void mtk_dsi_phy_timconfig(struct mtk_dsi *dsi)
{
	struct mtk_phy_timing *timing = &dsi->phy_timing;
	u32 timcon0, timcon1, timcon2, timcon3;

	mtk_dsi_calc_phy_timing(dsi, dsi->data_rate, timing);

	timcon0 = FIELD_PREP(LPX, timing->lpx) |
		  FIELD_PREP(HS_PREP, timing->da_hs_prepare) |
		  FIELD_PREP(HS_ZERO, timing->da_hs_zero) |
		  FIELD_PREP(HS_TRAIL, timing->da_hs_trail);

	timcon1 = FIELD_PREP(TA_GO, timing->ta_go) |
		  FIELD_PREP(TA_SURE, timing->ta_sure) |
		  FIELD_PREP(TA_GET, timing->ta_get) |
		  FIELD_PREP(DA_HS_EXIT, timing->da_hs_exit);

	timcon2 = FIELD_PREP(CONT_DET, timing->cont_det) |
		  FIELD_PREP(DA_HS_SYNC, 1) |
		  FIELD_PREP(CLK_ZERO, timing->clk_hs_zero) |
		  FIELD_PREP(CLK_TRAIL, timing->clk_hs_trail);

	timcon3 = FIELD_PREP(CLK_HS_PREP, timing->clk_hs_prepare) |
		  FIELD_PREP(CLK_HS_POST, timing->clk_hs_post) |
		  FIELD_PREP(CLK_HS_EXIT, timing->clk_hs_exit);

	writel(timcon0, dsi->regs + DSI_PHY_TIMECON0);
	writel(timcon1, dsi->regs + DSI_PHY_TIMECON1);
	writel(timcon2, dsi->regs + DSI_PHY_TIMECON2);
	writel(timcon3, dsi->regs + DSI_PHY_TIMECON3);
}

static void mtk_dsi_enable(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_EN, DSI_EN);
	if (dsi->driver_data->wait_fifo_full)
		mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_CM_WAIT_FIFO_FULL_EN,
			     DSI_CM_WAIT_FIFO_FULL_EN);
}

static void mtk_dsi_disable(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_EN, 0);
}

static void mtk_dsi_reset_engine(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_RESET, DSI_RESET);
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_RESET, 0);
}

static void mtk_dsi_reset_dphy(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DPHY_RESET, 0);
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DPHY_RESET, DPHY_RESET);
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DPHY_RESET, 0);
}

static void mtk_dsi_clk_ulp_mode_enter(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_ULPM_EN, 0);
}

static void mtk_dsi_clk_ulp_mode_leave(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_ULPM_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_WAKEUP_EN, LC_WAKEUP_EN);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_WAKEUP_EN, 0);
}

static void mtk_dsi_lane0_ulp_mode_enter(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_HS_TX_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_ULPM_EN, 0);
}

static void mtk_dsi_lane0_ulp_mode_leave(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_ULPM_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_WAKEUP_EN, LD0_WAKEUP_EN);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_WAKEUP_EN, 0);
}

static bool mtk_dsi_clk_hs_state(struct mtk_dsi *dsi)
{
	return readl(dsi->regs + DSI_PHY_LCCON) & LC_HS_TX_EN;
}

static void mtk_dsi_clk_hs_mode(struct mtk_dsi *dsi, bool enter)
{
	if (dsi->driver_data->phy_lcpat)
		writel(0x55, dsi->regs + DSI_PHY_LCPAT);

	if (enter && !mtk_dsi_clk_hs_state(dsi))
		mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, LC_HS_TX_EN);
	else if (!enter && mtk_dsi_clk_hs_state(dsi))
		mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, 0);
}

static void mtk_dsi_set_mode(struct mtk_dsi *dsi)
{
	u32 vid_mode = CMD_MODE;

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO) {
		if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST)
			vid_mode = BURST_MODE;
		else if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE)
			vid_mode = SYNC_PULSE_MODE;
		else
			vid_mode = SYNC_EVENT_MODE;
	}

	writel(vid_mode, dsi->regs + DSI_MODE_CTRL);
}

static void mtk_dsi_set_vm_cmd(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, dsi->driver_data->reg_vm_cmd_off, VM_CMD_EN, VM_CMD_EN);
	mtk_dsi_mask(dsi, dsi->driver_data->reg_vm_cmd_off, TS_VFP_EN, TS_VFP_EN);
}

/* Bytes per line of the DSC-compressed stream, or 0 without DSC. */
static u32 mtk_dsi_dsc_line_bytes(struct mtk_dsi *dsi)
{
	u32 chunk, slices;

	if (!dsi->dsc)
		return 0;

	chunk = DIV_ROUND_UP(dsi->dsc->slice_width *
			     (dsi->dsc->bits_per_pixel >> 4), 8);
	slices = DIV_ROUND_UP(dsi->vm.hactive, dsi->dsc->slice_width);

	return chunk * slices;
}

/*
 * Program the command-mode DSI output buffer bandwidth-request thresholds
 * (SODI / pre-ultra / ultra / urgent) and the valid threshold. In command
 * mode the DSI pulls the frame from the display pipeline into its line buffer
 * and writes it to the panel GRAM. The IPM input width, buffer unit and
 * per-line wait setting differ between MT6877 and MT6878.
 */
static const struct mtk_dsi_cmd_buf_data mt6877_cmd_buf_data = {
	.buffer_unit = 18, .sram_unit = 18, .in_width = 9,
	.urgent_lo_us = 11, .urgent_hi_us = 12,
	.preultra_hi_us = 36, .preultra_lo_us = 35,
	.ultra_hi_us = 26, .ultra_lo_us = 25,
};

static const struct mtk_dsi_cmd_buf_data mt6878_cmd_buf_data = {
	.depth = 1554,
	.buffer_unit = 32, .sram_unit = 32, .in_width = 16,
	.urgent_lo_us = 14, .urgent_hi_us = 15,
	.preultra_hi_us = 26, .preultra_lo_us = 25,
	.ultra_hi_us = 25, .ultra_lo_us = 23,
	.wait_data_every_line = true,
};

static void mtk_dsi_cmdmode_buf_config(struct mtk_dsi *dsi)
{
	const struct mtk_dsi_cmd_buf_data *data = dsi->driver_data->cmd_buf_data;
	u32 data_rate_mhz = DIV_ROUND_UP(dsi->data_rate, HZ_PER_MHZ);
	u32 buffer_unit, sram_unit;
	const u32 dsi_buf_bpp = 3;
	u32 mmsys_clk = clk_get_rate(dsi->engine_clk) / HZ_PER_MHZ;
	u32 lane_rate = data_rate_mhz * dsi->lanes;
	u32 base;
	u32 fill_rate, tmp, sodi_hi, sodi_lo, ps_wc;

	if (!data)
		data = &mt6877_cmd_buf_data;
	buffer_unit = data->buffer_unit;
	sram_unit = data->sram_unit;
	base = lane_rate / 8 / buffer_unit;

	if (!base)
		base = 1;
	if (!mmsys_clk)
		mmsys_clk = 208;
	fill_rate = mmsys_clk * dsi_buf_bpp / buffer_unit;
	tmp = data->depth ? data->depth * sram_unit / buffer_unit :
		(readl(dsi->regs + DSI_BUF_CON1) >> 16) * sram_unit / buffer_unit;

	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_CM_WAIT_DATA_EVERY_LINE_EN,
		     data->wait_data_every_line ? DSI_CM_WAIT_DATA_EVERY_LINE_EN : 0);
	/* valid threshold */
	mtk_dsi_mask(dsi, DSI_BUF_CON1, GENMASK(14, 0),
		     25 * lane_rate / 8 / buffer_unit);
	mtk_dsi_mask(dsi, DSI_DEBUG_SEL, MM_RST_SEL, MM_RST_SEL);
	/* allow ultra request between SOF and VACT */
	mtk_dsi_mask(dsi, DSI_RESERVED, DSI_VDE_BLOCK_ULTRA, 0);

	sodi_hi = (fill_rate > base) ?
		   max_t(int, 0, (int)tmp - 12 * (int)(fill_rate - base) / 10) :
		   tmp + 12 * (base - fill_rate) / 10;
	sodi_lo = 28 * lane_rate / 8 / buffer_unit;

	writel(sodi_hi & 0xfffff, dsi->regs + DSI_BUF_SODI_HIGH);
	writel(sodi_lo & 0xfffff, dsi->regs + DSI_BUF_SODI_LOW);
	writel((data->preultra_hi_us * lane_rate / 8 / buffer_unit) & 0xfffff,
	       dsi->regs + DSI_BUF_PREULTRA_HIGH);
	writel((data->preultra_lo_us * lane_rate / 8 / buffer_unit) & 0xfffff,
	       dsi->regs + DSI_BUF_PREULTRA_LOW);
	writel((data->ultra_hi_us * lane_rate / 8 / buffer_unit) & 0xfffff,
	       dsi->regs + DSI_BUF_ULTRA_HIGH);
	writel((data->ultra_lo_us * lane_rate / 8 / buffer_unit) & 0xfffff,
	       dsi->regs + DSI_BUF_ULTRA_LOW);
	writel((data->urgent_hi_us * lane_rate / 8 / buffer_unit) & 0xfffff,
	       dsi->regs + DSI_BUF_URGENT_HIGH);
	writel((data->urgent_lo_us * lane_rate / 8 / buffer_unit) & 0xfffff,
	       dsi->regs + DSI_BUF_URGENT_LOW);

	/*
	 * Command-mode TX buffer: count input-width reads per line when the
	 * panel waits for each line, or over the whole frame otherwise.
	 */
	ps_wc = mtk_dsi_dsc_line_bytes(dsi);
	if (!ps_wc)
		ps_wc = dsi->vm.hactive * dsi_buf_bpp;
	writel(data->wait_data_every_line ?
	       DIV_ROUND_UP(ps_wc, data->in_width) * dsi->vm.vactive :
	       DIV_ROUND_UP(ps_wc * dsi->vm.vactive, data->in_width),
	       dsi->regs + DSI_TX_BUF_RW_TIMES);
	mtk_dsi_mask(dsi, DSI_BUF_CON0, BIT(0), BIT(0));
}

static void mtk_dsi_rxtx_control(struct mtk_dsi *dsi)
{
	u32 regval, tmp_reg = 0;
	u8 i;

	/* Number of DSI lanes (max 4 lanes), each bit enables one DSI lane. */
	for (i = 0; i < dsi->lanes; i++)
		tmp_reg |= BIT(i);

	regval = FIELD_PREP(LANE_NUM, tmp_reg);

	if (dsi->mode_flags & MIPI_DSI_CLOCK_NON_CONTINUOUS)
		regval |= HSTX_CKLP_EN;

	if ((dsi->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET) &&
	    !dsi->driver_data->ignore_no_eot)
		regval |= DIS_EOT;

	writel(regval, dsi->regs + DSI_TXRX_CTRL);

	/*
	 * Command mode: enable the DSI "write memory continue" path so the
	 * display engine's frame data is forwarded to the panel GRAM as DCS
	 * memory writes. Without this the panel never receives pixels.
	 */
	if (!(dsi->mode_flags & MIPI_DSI_MODE_VIDEO)) {
		writel(DSI_WMEM_CONTI, dsi->regs + DSI_MEM_CONTI);
		mtk_dsi_cmdmode_buf_config(dsi);
	}
}

static void mtk_dsi_ps_control(struct mtk_dsi *dsi, bool config_vact)
{
	u32 dsi_buf_bpp, ps_val, ps_wc, vact_nl;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_buf_bpp = 2;
	else
		dsi_buf_bpp = 3;

	if (dsi->dsc) {
		/*
		 * DSC-compressed stream: the word count is the compressed
		 * line size (chunk bytes per slice x slice count), not the
		 * uncompressed pixel count.
		 */
		u32 bpp = dsi->dsc->bits_per_pixel >> 4;
		u32 chunk = DIV_ROUND_UP(dsi->dsc->slice_width * bpp, 8);
		u32 slices = DIV_ROUND_UP(dsi->vm.hactive, dsi->dsc->slice_width);

		ps_wc = FIELD_PREP(DSI_PS_WC, chunk * slices);
		ps_val = ps_wc | FIELD_PREP(DSI_PS_SEL, PS_DSC_24BIT);
		goto out;
	}

	/* Word count */
	ps_wc = FIELD_PREP(DSI_PS_WC, dsi->vm.hactive * dsi_buf_bpp);
	ps_val = ps_wc;

	/* Pixel Stream type */
	switch (dsi->format) {
	default:
		fallthrough;
	case MIPI_DSI_FMT_RGB888:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_24BIT_RGB888);
		break;
	case MIPI_DSI_FMT_RGB666:
		ps_val |= FIELD_PREP(DSI_PS_SEL, LOOSELY_PS_24BIT_RGB666);
		break;
	case MIPI_DSI_FMT_RGB666_PACKED:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_18BIT_RGB666);
		break;
	case MIPI_DSI_FMT_RGB565:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_16BIT_RGB565);
		break;
	}

out:

	if (config_vact) {
		vact_nl = FIELD_PREP(VACT_NL, dsi->vm.vactive);
		writel(vact_nl, dsi->regs + DSI_VACT_NL);
		if (!dsi->driver_data->skip_hstx_ckl_wc)
			writel(ps_wc, dsi->regs + DSI_HSTX_CKL_WC);
	}
	writel(ps_val, dsi->regs + DSI_PSCTRL);
}

static void mtk_dsi_config_vdo_timing_per_frame_lp(struct mtk_dsi *dsi)
{
	u32 horizontal_sync_active_byte;
	u32 horizontal_backporch_byte;
	u32 horizontal_frontporch_byte;
	u32 hfp_byte_adjust, v_active_adjust;
	u32 cklp_wc_min_adjust, cklp_wc_max_adjust;
	u32 dsi_tmp_buf_bpp;
	unsigned int da_hs_trail;
	unsigned int ps_wc, hs_vb_ps_wc;
	u32 v_active_roundup, hstx_cklp_wc;
	u32 hstx_cklp_wc_max, hstx_cklp_wc_min;
	struct videomode *vm = &dsi->vm;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_tmp_buf_bpp = 2;
	else
		dsi_tmp_buf_bpp = 3;

	da_hs_trail = dsi->phy_timing.da_hs_trail;
	ps_wc = vm->hactive * dsi_tmp_buf_bpp;

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE) {
		horizontal_sync_active_byte =
			vm->hsync_len * dsi_tmp_buf_bpp - 10;
		horizontal_backporch_byte =
			vm->hback_porch * dsi_tmp_buf_bpp - 10;
		hfp_byte_adjust = 12;
		v_active_adjust = 32 + horizontal_sync_active_byte;
		cklp_wc_min_adjust = 12 + 2 + 4 + horizontal_sync_active_byte;
		cklp_wc_max_adjust = 20 + 6 + 4 + horizontal_sync_active_byte;
	} else {
		horizontal_sync_active_byte = vm->hsync_len * dsi_tmp_buf_bpp - 4;
		horizontal_backporch_byte = (vm->hback_porch + vm->hsync_len) *
			dsi_tmp_buf_bpp - 10;
		cklp_wc_min_adjust = 4;
		cklp_wc_max_adjust = 12 + 4 + 4;
		if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST) {
			hfp_byte_adjust = 18;
			v_active_adjust = 28;
		} else {
			hfp_byte_adjust = 12;
			v_active_adjust = 22;
		}
	}
	horizontal_frontporch_byte = vm->hfront_porch * dsi_tmp_buf_bpp - hfp_byte_adjust;
	v_active_roundup = (v_active_adjust + horizontal_backporch_byte + ps_wc +
			   horizontal_frontporch_byte) % dsi->lanes;
	if (v_active_roundup)
		horizontal_backporch_byte += dsi->lanes - v_active_roundup;
	hstx_cklp_wc_min = (DIV_ROUND_UP(cklp_wc_min_adjust, dsi->lanes) + da_hs_trail + 1)
			   * dsi->lanes / 6 - 1;
	hstx_cklp_wc_max = (DIV_ROUND_UP((cklp_wc_max_adjust + horizontal_backporch_byte +
			   ps_wc), dsi->lanes) + da_hs_trail + 1) * dsi->lanes / 6 - 1;

	hstx_cklp_wc = FIELD_PREP(HSTX_CKL_WC, (hstx_cklp_wc_min + hstx_cklp_wc_max) / 2);
	writel(hstx_cklp_wc, dsi->regs + DSI_HSTX_CKL_WC);

	hs_vb_ps_wc = ps_wc - (dsi->phy_timing.lpx + dsi->phy_timing.da_hs_exit +
		      dsi->phy_timing.da_hs_prepare + dsi->phy_timing.da_hs_zero + 2) * dsi->lanes;
	horizontal_frontporch_byte |= FIELD_PREP(HFP_HS_EN, 1) |
				      FIELD_PREP(HFP_HS_VB_PS_WC, hs_vb_ps_wc);

	writel(horizontal_sync_active_byte, dsi->regs + DSI_HSA_WC);
	writel(horizontal_backporch_byte, dsi->regs + DSI_HBP_WC);
	writel(horizontal_frontporch_byte, dsi->regs + DSI_HFP_WC);
}

static void mtk_dsi_config_vdo_timing_per_line_lp(struct mtk_dsi *dsi)
{
	u32 horizontal_sync_active_byte;
	u32 horizontal_backporch_byte;
	u32 horizontal_frontporch_byte;
	u32 horizontal_front_back_byte;
	u32 data_phy_cycles_byte;
	u32 dsi_tmp_buf_bpp, data_phy_cycles;
	u32 delta;
	struct mtk_phy_timing *timing = &dsi->phy_timing;
	struct videomode *vm = &dsi->vm;
	struct drm_device *drm = dsi->bridge.dev;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_tmp_buf_bpp = 2;
	else
		dsi_tmp_buf_bpp = 3;

	horizontal_sync_active_byte = (vm->hsync_len * dsi_tmp_buf_bpp - 10);

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE)
		horizontal_backporch_byte = vm->hback_porch * dsi_tmp_buf_bpp - 10;
	else
		horizontal_backporch_byte = (vm->hback_porch + vm->hsync_len) *
					    dsi_tmp_buf_bpp - 10;

	data_phy_cycles = timing->lpx + timing->da_hs_prepare +
			  timing->da_hs_zero + timing->da_hs_exit + 3;

	delta = dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST ? 18 : 12;
	delta += dsi->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET ? 0 : 2;

	horizontal_frontporch_byte = vm->hfront_porch * dsi_tmp_buf_bpp;
	horizontal_front_back_byte = horizontal_frontporch_byte + horizontal_backporch_byte;
	data_phy_cycles_byte = data_phy_cycles * dsi->lanes + delta;

	if (horizontal_front_back_byte > data_phy_cycles_byte) {
		horizontal_frontporch_byte -= data_phy_cycles_byte *
					      horizontal_frontporch_byte /
					      horizontal_front_back_byte;

		horizontal_backporch_byte -= data_phy_cycles_byte *
					     horizontal_backporch_byte /
					     horizontal_front_back_byte;
	} else {
		drm_warn(drm, "HFP + HBP less than d-phy, FPS will under 60Hz\n");
	}

	if ((dsi->mode_flags & MIPI_DSI_HS_PKT_END_ALIGNED) &&
	    (dsi->lanes == 4)) {
		horizontal_sync_active_byte =
			roundup(horizontal_sync_active_byte, dsi->lanes) - 2;
		horizontal_frontporch_byte =
			roundup(horizontal_frontporch_byte, dsi->lanes) - 2;
		horizontal_backporch_byte =
			roundup(horizontal_backporch_byte, dsi->lanes) - 2;
		horizontal_backporch_byte -=
			(vm->hactive * dsi_tmp_buf_bpp + 2) % dsi->lanes;
	}

	writel(horizontal_sync_active_byte, dsi->regs + DSI_HSA_WC);
	writel(horizontal_backporch_byte, dsi->regs + DSI_HBP_WC);
	writel(horizontal_frontporch_byte, dsi->regs + DSI_HFP_WC);
}

static enum drm_mode_status
mt6789_dsi_mode_valid(struct mtk_dsi *dsi, const struct drm_display_mode *mode)
{
	u32 bpp = dsi->format == MIPI_DSI_FMT_RGB565 ? 2 : 3;
	u32 hsa, hbp, hfp;

	if (mode->hsync_start < mode->hdisplay ||
	    mode->hsync_end < mode->hsync_start ||
	    mode->htotal < mode->hsync_end)
		return MODE_H_ILLEGAL;

	hsa = (mode->hsync_end - mode->hsync_start) * bpp;
	hbp = (mode->htotal - mode->hsync_end) * bpp;
	hfp = (mode->hsync_start - mode->hdisplay) * bpp;

	/* Blanking packets must accommodate their headers and checksums. */
	if (hfp < 12)
		return MODE_H_ILLEGAL;
	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE) {
		if (hsa < 10 || hbp < 10)
			return MODE_H_ILLEGAL;
	} else if (hsa < 4 || hbp + hsa < 10) {
		return MODE_H_ILLEGAL;
	}

	return MODE_OK;
}

struct mtk_dsi_vdo_wc {
	u32 hsa;
	u32 hbp;
	u32 hfp;
};

static struct mtk_dsi_vdo_wc mtk_dsi_aligned_wc(const struct mtk_dsi *dsi,
						const struct videomode *vm)
{
	u32 bpp = dsi->format == MIPI_DSI_FMT_RGB565 ? 2 : 3;
	struct mtk_dsi_vdo_wc wc;

	/* Hardware consumes video blanking packets in four-byte units. */
	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE) {
		wc.hsa = ALIGN(vm->hsync_len * bpp - 10, 4);
		wc.hbp = ALIGN(vm->hback_porch * bpp - 10, 4);
	} else {
		wc.hsa = ALIGN(vm->hsync_len * bpp - 4, 4);
		wc.hbp = ALIGN((vm->hback_porch + vm->hsync_len) * bpp - 10, 4);
	}
	wc.hfp = ALIGN(vm->hfront_porch * bpp - 12, 4);

	return wc;
}

static void mtk_dsi_config_vdo_timing_aligned(struct mtk_dsi *dsi)
{
	struct mtk_dsi_vdo_wc wc = mtk_dsi_aligned_wc(dsi, &dsi->vm);

	writel(wc.hsa, dsi->regs + DSI_HSA_WC);
	writel(wc.hbp, dsi->regs + DSI_HBP_WC);
	writel(wc.hfp, dsi->regs + DSI_HFP_WC);
}

static bool mtk_dsi_use_sync_pulse_rate(const struct mtk_dsi *dsi)
{
	return dsi->driver_data->sync_pulse_lp_rate && dsi->hs_rate &&
	       dsi->lanes == 4 && dsi->format == MIPI_DSI_FMT_RGB888 && !dsi->dsc &&
	       (dsi->mode_flags & ~MIPI_DSI_MODE_LPM) ==
	       (MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE);
}

/*
 * MT6763 can spend longer entering and leaving HS than the panel's
 * porches allow. Keep the aligned blanking packets intact and include
 * the PHY transitions in the lane rate. The timings are integer byte
 * clocks, so recalculate them until the required rate settles.
 */
static enum drm_mode_status
mtk_dsi_sync_pulse_rate(const struct mtk_dsi *dsi, const struct videomode *vm,
			u32 *rate)
{
	u32 max_kbps = dsi->driver_data->max_lane_rate_kbps ?: 1500000;
	u32 htotal, packets, cycles, prev = 0;
	struct mtk_dsi_vdo_wc wc;
	struct mtk_phy_timing t;
	u64 next;
	int i;

	if (!vm->hactive || !FIELD_FIT(DSI_PS_WC, vm->hactive * 3) ||
	    vm->hsync_len < 4 || vm->hback_porch < 4 || vm->hfront_porch < 4)
		return MODE_H_ILLEGAL;

	wc = mtk_dsi_aligned_wc(dsi, vm);
	if (!FIELD_FIT(MT6763_DSI_BLANK_WC, wc.hsa | wc.hbp | wc.hfp))
		return MODE_H_ILLEGAL;

	/* Two short sync packets and four long packets per line. */
	htotal = vm->hactive + vm->hfront_porch + vm->hsync_len + vm->hback_porch;
	packets = DIV_ROUND_UP(vm->hactive * 3 + wc.hsa + wc.hbp + wc.hfp + 32,
			       dsi->lanes);
	cycles = packets;
	for (i = 0; i < 8; i++) {
		next = DIV_ROUND_UP_ULL((u64)vm->pixelclock * 8 * cycles, htotal);
		if (next > dsi->hs_rate || next > max_kbps * HZ_PER_KHZ)
			return MODE_CLOCK_HIGH;
		if (next < 125 * HZ_PER_MHZ)
			return MODE_CLOCK_LOW;
		if (next == prev) {
			*rate = next;
			return MODE_OK;
		}

		prev = next;
		mtk_dsi_calc_phy_timing(dsi, prev, &t);
		/* One byte clock for sync and one for the PHY idle state. */
		cycles = packets + t.lpx + t.da_hs_prepare + t.da_hs_zero +
			 t.da_hs_exit + 2;
	}

	return MODE_CLOCK_RANGE;
}

static void mtk_dsi_config_size(struct mtk_dsi *dsi)
{
	const struct videomode *vm = &dsi->vm;
	u32 width = mtk_dsi_dsc_line_bytes(dsi);

	/* DSC packs the compressed bytes into 24-bit input words. */
	width = width ? DIV_ROUND_UP(width, 3) : vm->hactive;
	writel(FIELD_PREP(DSI_HEIGHT, vm->vactive) | FIELD_PREP(DSI_WIDTH, width),
	       dsi->regs + DSI_SIZE_CON);
}

static void mtk_dsi_config_vdo_timing(struct mtk_dsi *dsi)
{
	struct videomode *vm = &dsi->vm;

	writel(vm->vsync_len, dsi->regs + DSI_VSA_NL);
	writel(vm->vback_porch, dsi->regs + DSI_VBP_NL);
	writel(vm->vfront_porch, dsi->regs + DSI_VFP_NL);
	writel(vm->vactive, dsi->regs + DSI_VACT_NL);

	if (dsi->driver_data->has_size_ctl)
		mtk_dsi_config_size(dsi);

	if (dsi->driver_data->config_vdo_timing)
		dsi->driver_data->config_vdo_timing(dsi);
	else if (mtk_dsi_use_sync_pulse_rate(dsi))
		mtk_dsi_config_vdo_timing_aligned(dsi);
	else if (dsi->driver_data->support_per_frame_lp)
		mtk_dsi_config_vdo_timing_per_frame_lp(dsi);
	else
		mtk_dsi_config_vdo_timing_per_line_lp(dsi);

	mtk_dsi_ps_control(dsi, false);
}

static void mtk_dsi_start(struct mtk_dsi *dsi)
{
	writel(0, dsi->regs + DSI_START);
	writel(1, dsi->regs + DSI_START);
}

static void mtk_dsi_stop(struct mtk_dsi *dsi)
{
	writel(0, dsi->regs + DSI_START);
}

static void mtk_dsi_set_cmd_mode(struct mtk_dsi *dsi)
{
	writel(CMD_MODE, dsi->regs + DSI_MODE_CTRL);
}

static void mtk_dsi_set_interrupt_enable(struct mtk_dsi *dsi)
{
	u32 inten = LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG | VM_DONE_INT_FLAG;

	/*
	 * Command mode: the frame transfer to the panel GRAM is signalled by
	 * FRAME_DONE, and the panel's TE (tearing-effect) vsync by TE_RDY.
	 * TE_RDY drives the CRTC vblank. FRAME_DONE is also acknowledged so it
	 * cannot hold the interrupt line active.
	 */
	if (!(dsi->mode_flags & MIPI_DSI_MODE_VIDEO))
		inten |= TE_RDY_INT_FLAG | FRAME_DONE_INT_FLAG;

	if (dsi->driver_data->clear_intsta_on_enable)
		writel(0, dsi->regs + DSI_INTSTA);
	writel(inten, dsi->regs + DSI_INTEN);
}

static void mtk_dsi_irq_data_set(struct mtk_dsi *dsi, u32 irq_bit)
{
	dsi->irq_data |= irq_bit;
}

static void mtk_dsi_irq_data_clear(struct mtk_dsi *dsi, u32 irq_bit)
{
	dsi->irq_data &= ~irq_bit;
}

static s32 mtk_dsi_wait_for_irq_done(struct mtk_dsi *dsi, u32 irq_flag,
				     unsigned int timeout)
{
	s32 ret = 0;
	unsigned long jiffies = msecs_to_jiffies(timeout);
	struct drm_device *drm = dsi->bridge.dev;

	/* Do not abandon an in-flight hardware command on a userspace signal. */
	ret = wait_event_timeout(dsi->irq_wait_queue,
				 dsi->irq_data & irq_flag, jiffies);
	if (ret == 0) {
		drm_warn(drm, "Wait DSI IRQ(0x%08x) Timeout\n", irq_flag);

		/* Drain the receive thread and exclude new IRQs during reset. */
		if (dsi->driver_data->ack_cmd_irq_while_busy)
			disable_irq(dsi->irq);
		mtk_dsi_enable(dsi);
		mtk_dsi_reset_engine(dsi);
		if (dsi->driver_data->ack_cmd_irq_while_busy) {
			mtk_dsi_set_interrupt_enable(dsi);
			enable_irq(dsi->irq);
		}
	}

	return ret;
}

static irqreturn_t mtk_dsi_irq(int irq, void *dev_id)
{
	struct mtk_dsi *dsi = dev_id;
	u32 status, tmp;
	u32 flag = LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG | VM_DONE_INT_FLAG;
	u32 cmd_status;

	/*
	 * Command-mode completion interrupts are not part of the read-ack
	 * handshake. TE marks one vblank for each displayed frame.
	 */
	cmd_status = readl(dsi->regs + DSI_INTSTA) &
		     (TE_RDY_INT_FLAG | FRAME_DONE_INT_FLAG);
	if (cmd_status) {
		mtk_dsi_mask(dsi, DSI_INTSTA, cmd_status, 0);
		if (cmd_status & FRAME_DONE_INT_FLAG &&
		    READ_ONCE(dsi->frame_pending)) {
			if (dsi->driver_data->cmd_hs_hfp_blanking)
				mtk_dsi_mask(dsi, DSI_CMD_TYPE1_HS,
					     CMD_HS_HFP_BLANKING_HS_EN, 0);
			WRITE_ONCE(dsi->frame_pending, false);
			if (dsi->vblank_cb)
				dsi->vblank_cb(dsi->vblank_cb_data);
		} else if (cmd_status & TE_RDY_INT_FLAG &&
			   !READ_ONCE(dsi->frame_pending) && dsi->vblank_cb) {
			dsi->vblank_cb(dsi->vblank_cb_data);
		}
	}

	status = readl(dsi->regs + DSI_INTSTA) & flag;

	if (status) {
		do {
			mtk_dsi_mask(dsi, DSI_RACK, RACK, RACK);
			tmp = readl(dsi->regs + DSI_INTSTA);
		} while (tmp & DSI_BUSY);

		mtk_dsi_mask(dsi, DSI_INTSTA, status, 0);
		mtk_dsi_irq_data_set(dsi, status);
		wake_up(&dsi->irq_wait_queue);
	}

	return IRQ_HANDLED;
}

static irqreturn_t mtk_dsi_fast_ack_irq(int irq, void *dev_id)
{
	struct mtk_dsi *dsi = dev_id;
	u32 status, frame;

	status = readl(dsi->regs + DSI_INTSTA) &
		 (LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG | TE_RDY_INT_FLAG |
		  VM_DONE_INT_FLAG | FRAME_DONE_INT_FLAG);
	if (!status)
		return IRQ_NONE;

	/* Only the primary handler consumes display events, even during RX. */
	frame = status & (TE_RDY_INT_FLAG | FRAME_DONE_INT_FLAG);
	if (frame)
		writel(~frame, dsi->regs + DSI_INTSTA);

	if (status & FRAME_DONE_INT_FLAG && READ_ONCE(dsi->frame_pending)) {
		if (dsi->driver_data->cmd_hs_hfp_blanking)
			mtk_dsi_mask(dsi, DSI_CMD_TYPE1_HS,
				     CMD_HS_HFP_BLANKING_HS_EN, 0);
		WRITE_ONCE(dsi->frame_pending, false);
		if (dsi->vblank_cb)
			dsi->vblank_cb(dsi->vblank_cb_data);
	} else if (status & TE_RDY_INT_FLAG &&
		   !READ_ONCE(dsi->frame_pending) && dsi->vblank_cb) {
		dsi->vblank_cb(dsi->vblank_cb_data);
	}

	status &= ~frame;
	if (!status)
		return IRQ_HANDLED;

	/* Receive data needs RACK; it must not busy-wait in the hard IRQ. */
	if (status & LPRX_RD_RDY_INT_FLAG)
		return IRQ_WAKE_THREAD;

	/* Command/video completion can arrive while the engine is busy again. */
	writel(~status, dsi->regs + DSI_INTSTA);
	mtk_dsi_irq_data_set(dsi, status);
	/* The waitqueue lock is not hard-IRQ safe on PREEMPT_RT. */
	return IRQ_WAKE_THREAD;
}

static u32 mtk_dsi_receive_ack(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_RACK, RACK, RACK);
	return readl(dsi->regs + DSI_INTSTA);
}

static irqreturn_t mtk_dsi_receive_irq_thread(int irq, void *dev_id)
{
	struct mtk_dsi *dsi = dev_id;
	u32 status, tmp;
	int ret;

	/*
	 * FRAME_DONE can arrive while IRQF_ONESHOT masks the line. Leave it
	 * pending for the primary handler to retire the frame and signal DRM.
	 */
	status = readl(dsi->regs + DSI_INTSTA) &
		 (LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG | VM_DONE_INT_FLAG);
	if (!(status & LPRX_RD_RDY_INT_FLAG))
		goto wake_waiters;

	ret = read_poll_timeout(mtk_dsi_receive_ack, tmp, !(tmp & DSI_BUSY),
				10, 10000, false, dsi);
	if (ret) {
		/* The command waiter will drain this thread, reset and enable IRQs. */
		writel(0, dsi->regs + DSI_INTEN);
		dev_err_ratelimited(dsi->host.dev, "DSI receive handshake timed out: %08x\n",
				    tmp);
		return IRQ_HANDLED;
	}

	writel(~status, dsi->regs + DSI_INTSTA);
	mtk_dsi_irq_data_set(dsi, status);
wake_waiters:
	wake_up(&dsi->irq_wait_queue);
	return IRQ_HANDLED;
}

static s32 mtk_dsi_switch_to_cmd_mode(struct mtk_dsi *dsi, u8 irq_flag, u32 t)
{
	mtk_dsi_irq_data_clear(dsi, irq_flag);
	mtk_dsi_set_cmd_mode(dsi);
	struct drm_device *drm = dsi->bridge.dev;

	if (!mtk_dsi_wait_for_irq_done(dsi, irq_flag, t)) {
		drm_err(drm, "failed to switch cmd mode\n");
		return -ETIME;
	} else {
		return 0;
	}
}

static int mtk_dsi_controller_ulps_exit(struct mtk_dsi *dsi)
{
	u32 status = 0, wakeup;
	int ret;

	/* Each wake-up period unit is 1024 byte-clock cycles; exceed 1 ms. */
	wakeup = DIV_ROUND_UP(dsi->data_rate, 1024 * 8 * 1000) + 1;
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LANE_ULPM_AS_L0, LANE_ULPM_AS_L0);
	writel(~(u32)SLEEPOUT_DONE, dsi->regs + DSI_INTSTA);
	mtk_dsi_mask(dsi, DSI_MODE_CTRL, SLEEP_MODE, SLEEP_MODE);
	mtk_dsi_mask(dsi, DSI_TIME_CON0, GENMASK(15, 0), wakeup);
	if (dsi->driver_data->defer_phy_power_on) {
		/* Transfer the prepared PLL reference to the PHY at lane handoff. */
		ret = phy_power_on(dsi->phy);
		if (ret)
			goto cleanup;
		dsi->phy_powered = true;
		clk_disable_unprepare(dsi->hs_clk);
	}
	mtk_dsi_mask(dsi, DSI_START, SLEEPOUT_START, 0);
	mtk_dsi_mask(dsi, DSI_START, SLEEPOUT_START, SLEEPOUT_START);
	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
				 status & SLEEPOUT_DONE, 10, 100000);
cleanup:
	mtk_dsi_mask(dsi, DSI_START, SLEEPOUT_START, 0);
	mtk_dsi_mask(dsi, DSI_MODE_CTRL, SLEEP_MODE, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LANE_ULPM_AS_L0, 0);
	writel(~(u32)SLEEPOUT_DONE, dsi->regs + DSI_INTSTA);
	if (ret)
		dev_err(dsi->host.dev, "DSI ULPS exit failed: %d, status %#x\n", ret, status);
	return ret;
}

static void mtk_dsi_lane_ready(struct mtk_dsi *dsi)
{
	if (!dsi->lanes_ready) {
		mtk_dsi_rxtx_control(dsi);
		usleep_range(30, 100);
		if (!dsi->driver_data->controller_ulps) {
			mtk_dsi_reset_dphy(dsi);
			mtk_dsi_clk_ulp_mode_leave(dsi);
			mtk_dsi_lane0_ulp_mode_leave(dsi);
		}
		mtk_dsi_clk_hs_mode(dsi, 0);
		usleep_range(1000, 3000);
		/* The reaction time after pulling up the mipi signal for dsi_rx */
		dsi->lanes_ready = true;
	}
}

static int mtk_dsi_poweron(struct mtk_dsi *dsi)
{
	struct device *dev = dsi->host.dev;
	int ret;
	u32 bit_per_pixel;

	if (++dsi->refcount != 1)
		return 0;

	ret = mipi_dsi_pixel_format_to_bpp(dsi->format);
	if (ret < 0) {
		dev_err(dev, "Unknown MIPI DSI format %d\n", dsi->format);
		goto err_refcount;
	}
	bit_per_pixel = ret;

	if (dsi->dsc)
		bit_per_pixel = dsi->dsc->bits_per_pixel >> 4;

	dsi->data_rate = DIV_ROUND_UP_ULL(dsi->vm.pixelclock * bit_per_pixel,
					  dsi->lanes);
	if (mtk_dsi_use_sync_pulse_rate(dsi) &&
	    mtk_dsi_sync_pulse_rate(dsi, &dsi->vm, &dsi->data_rate) != MODE_OK) {
		ret = -EINVAL;
		goto err_refcount;
	}

	/* Burst video and command-mode frames can use the sink's HS rate. */
	if (dsi->hs_rate &&
	    ((dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST) ||
	     !(dsi->mode_flags & MIPI_DSI_MODE_VIDEO)))
		dsi->data_rate = max_t(u32, dsi->data_rate, dsi->hs_rate);
	ret = clk_set_rate(dsi->hs_clk, dsi->data_rate);
	if (ret < 0) {
		dev_err(dev, "Failed to set data rate: %d\n", ret);
		goto err_refcount;
	}

	/* Timing must follow the rate selected by the PHY clock provider. */
	dsi->data_rate = clk_get_rate(dsi->hs_clk);

	if (dsi->driver_data->defer_phy_power_on) {
		/* Keep software lane ownership until the controller is configured. */
		ret = clk_prepare_enable(dsi->hs_clk);
	} else {
		ret = phy_power_on(dsi->phy);
		if (!ret)
			dsi->phy_powered = true;
	}
	if (ret)
		goto err_refcount;

	ret = clk_prepare_enable(dsi->engine_clk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable engine clock: %d\n", ret);
		goto err_phy_power_off;
	}

	ret = clk_prepare_enable(dsi->relay_clk);
	if (ret)
		goto err_disable_engine_clk;
	ret = clk_prepare_enable(dsi->digital_clk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable digital clock: %d\n", ret);
		goto err_disable_relay_clk;
	}

	if (!dsi->driver_data->shadow_bypass_only) {
		mtk_dsi_enable(dsi);
		if (dsi->driver_data->controller_ulps &&
		    !dsi->driver_data->defer_phy_power_on) {
			mtk_dsi_rxtx_control(dsi);
			mtk_dsi_reset_dphy(dsi);
			ret = mtk_dsi_controller_ulps_exit(dsi);
			if (ret)
				goto err_disable_digital_clk;
		}
	}

	/*
	 * Bypass shadow registers before enabling the engine on controllers
	 * that require configuration writes to take effect immediately.
	 */
	if (dsi->driver_data->has_shadow_ctl)
		writel(BYPASS_SHADOW |
		       (dsi->driver_data->shadow_bypass_only ? 0 : FORCE_COMMIT),
		       dsi->regs + dsi->driver_data->reg_shadow_dbg_off);

	mtk_dsi_reset_engine(dsi);
	if (dsi->driver_data->shadow_bypass_only)
		mtk_dsi_enable(dsi);

	/*
	 * mtk_dsi_reset_engine() leaves DSI_MODE_CTRL alone, so a video mode
	 * left there by a bootloader that handed the panel over still running
	 * would make the first command wait for a VM_DONE that never arrives.
	 * mtk_dsi_set_mode() programs the real mode when the stream starts.
	 */
	mtk_dsi_set_cmd_mode(dsi);

	mtk_dsi_phy_timconfig(dsi);

	if (dsi->driver_data->skip_vm_cmd_in_cmd_mode &&
	    !(dsi->mode_flags & MIPI_DSI_MODE_VIDEO)) {
		mtk_dsi_rxtx_control(dsi);
		mtk_dsi_ps_control(dsi, true);
		mtk_dsi_config_size(dsi);
		mtk_dsi_mask(dsi, DSI_CMDQ_SIZE, CMDQ_SIZE_SEL, CMDQ_SIZE_SEL);
	} else {
		mtk_dsi_ps_control(dsi, true);
		mtk_dsi_set_vm_cmd(dsi);
		mtk_dsi_config_vdo_timing(dsi);
	}
	mtk_dsi_set_interrupt_enable(dsi);
	if (dsi->driver_data->controller_ulps &&
	    dsi->driver_data->shadow_bypass_only &&
	    !dsi->driver_data->defer_phy_power_on) {
		mtk_dsi_rxtx_control(dsi);
		mtk_dsi_reset_dphy(dsi);
		ret = mtk_dsi_controller_ulps_exit(dsi);
		if (ret)
			goto err_disable_digital_clk;
		mtk_dsi_reset_engine(dsi);
		mtk_dsi_set_cmd_mode(dsi);
	}
	if (dsi->driver_data->defer_phy_power_on) {
		/* Sleep-out uses the newly programmed byte-clock timing. */
		if (!dsi->driver_data->skip_vm_cmd_in_cmd_mode ||
		    (dsi->mode_flags & MIPI_DSI_MODE_VIDEO))
			mtk_dsi_rxtx_control(dsi);
		mtk_dsi_reset_dphy(dsi);
		ret = mtk_dsi_controller_ulps_exit(dsi);
		if (ret)
			goto err_disable_digital_clk;
		mtk_dsi_reset_engine(dsi);
		mtk_dsi_set_cmd_mode(dsi);
	}
	/* On shadow-bypass controllers, enable after the final reset. */
	if (dsi->driver_data->shadow_bypass_only)
		mtk_dsi_enable(dsi);

	return 0;
err_disable_digital_clk:
	mtk_dsi_disable(dsi);
	clk_disable_unprepare(dsi->digital_clk);
err_disable_relay_clk:
	clk_disable_unprepare(dsi->relay_clk);
err_disable_engine_clk:
	clk_disable_unprepare(dsi->engine_clk);
err_phy_power_off:
	if (dsi->phy_powered) {
		phy_power_off(dsi->phy);
		dsi->phy_powered = false;
	} else if (dsi->driver_data->defer_phy_power_on) {
		clk_disable_unprepare(dsi->hs_clk);
	}
err_refcount:
	dsi->refcount--;
	return ret;
}

static void mtk_dsi_poweroff(struct mtk_dsi *dsi)
{
	if (WARN_ON(dsi->refcount == 0))
		return;

	if (--dsi->refcount != 0)
		return;

	/*
	 * mtk_dsi_stop() and mtk_dsi_start() is asymmetric, since
	 * mtk_dsi_stop() should be called after mtk_crtc_atomic_disable(),
	 * which needs irq for vblank, and mtk_dsi_stop() will disable irq.
	 * mtk_dsi_start() needs to be called in mtk_output_dsi_enable(),
	 * after dsi is fully set.
	 */
	mtk_dsi_stop(dsi);

	/* a command-mode DSI never left command mode: there is no VM_DONE */
	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO)
		mtk_dsi_switch_to_cmd_mode(dsi, VM_DONE_INT_FLAG, 500);
	mtk_dsi_reset_engine(dsi);
	if (dsi->driver_data->controller_ulps) {
		u32 status;
		int ret;

		mtk_dsi_clk_hs_mode(dsi, 0);
		writel(~(u32)SLEEPIN_DONE, dsi->regs + DSI_INTSTA);
		mtk_dsi_mask(dsi, DSI_PHY_LD0CON,
			     LANE_ULPM_AS_L0, LANE_ULPM_AS_L0);
		mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_ULPM_EN, LD0_ULPM_EN);
		mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_ULPM_EN, LC_ULPM_EN);
		ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
					 status & SLEEPIN_DONE, 10, 100000);
		if (ret)
			dev_err(dsi->host.dev, "DSI ULPS entry timed out: %#x\n", status);
		writel(~(u32)SLEEPIN_DONE, dsi->regs + DSI_INTSTA);
	} else {
		mtk_dsi_lane0_ulp_mode_enter(dsi);
		mtk_dsi_clk_ulp_mode_enter(dsi);
	}
	/* set the lane number as 0 to pull down mipi */
	writel(0, dsi->regs + DSI_TXRX_CTRL);
	if (dsi->driver_data->controller_ulps) {
		/* Drain completion handlers before their register clock disappears. */
		writel(0, dsi->regs + DSI_INTEN);
		readl(dsi->regs + DSI_INTEN);
		synchronize_irq(dsi->irq);
	}

	mtk_dsi_disable(dsi);

	clk_disable_unprepare(dsi->engine_clk);
	clk_disable_unprepare(dsi->digital_clk);
	clk_disable_unprepare(dsi->relay_clk);

	phy_power_off(dsi->phy);
	dsi->phy_powered = false;

	dsi->lanes_ready = false;
}

static void mtk_output_dsi_enable(struct mtk_dsi *dsi)
{
	if (dsi->enabled)
		return;

	/* Enable external TE once the panel has finished initialization. */
	if (!(dsi->mode_flags & MIPI_DSI_MODE_VIDEO))
		mtk_dsi_mask(dsi, DSI_TXRX_CTRL, EXT_TE_EN, EXT_TE_EN);

	mtk_dsi_set_mode(dsi);
	if (dsi->driver_data->hs_clock_on_video_start ||
	    (dsi->mode_flags & MIPI_DSI_MODE_LPM))
		mtk_dsi_clk_hs_mode(dsi, 1);

	/* In command mode START must wait for the frame's memory-write packet. */
	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO)
		mtk_dsi_start(dsi);

	dsi->enabled = true;
}

static void mtk_output_dsi_disable(struct mtk_dsi *dsi)
{
	if (!dsi->enabled)
		return;

	dsi->enabled = false;
}

static int mtk_dsi_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	/* Attach the panel or bridge to the dsi bridge */
	return drm_bridge_attach(encoder, dsi->next_bridge,
				 &dsi->bridge, flags);
}

static void mtk_dsi_bridge_mode_set(struct drm_bridge *bridge,
				    const struct drm_display_mode *mode,
				    const struct drm_display_mode *adjusted)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	drm_display_mode_to_videomode(adjusted, &dsi->vm);
}

static void mtk_dsi_bridge_atomic_disable(struct drm_bridge *bridge,
					  struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	mtk_output_dsi_disable(dsi);
}

static void mtk_dsi_bridge_atomic_enable(struct drm_bridge *bridge,
					 struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	if (dsi->refcount == 0)
		return;

	mtk_output_dsi_enable(dsi);
}

static void mtk_dsi_bridge_atomic_pre_enable(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);
	struct drm_device *drm = bridge->dev;
	int ret;

	ret = mtk_dsi_poweron(dsi);
	if (ret < 0) {
		drm_err(drm, "failed to power on dsi\n");
		return;
	}

	mtk_dsi_lane_ready(dsi);
	if (!dsi->driver_data->hs_clock_on_video_start &&
	    !(dsi->mode_flags & MIPI_DSI_MODE_LPM))
		mtk_dsi_clk_hs_mode(dsi, 1);
}

static void mtk_dsi_bridge_atomic_post_disable(struct drm_bridge *bridge,
					       struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	mtk_dsi_poweroff(dsi);
}

static enum drm_mode_status
mtk_dsi_bridge_mode_valid(struct drm_bridge *bridge,
			  const struct drm_display_info *info,
			  const struct drm_display_mode *mode)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);
	int bpp;

	bpp = mipi_dsi_pixel_format_to_bpp(dsi->format);
	if (bpp < 0)
		return MODE_ERROR;

	/*
	 * With DSC the link carries the compressed stream, so the data rate
	 * scales with the compressed bits-per-pixel, not the uncompressed
	 * pixel format.  MediaTek command-mode panels keep a constant HS clock
	 * and stretch the vertical front porch to pick the refresh rate, which
	 * makes the nominal pixel clock high; judging it by the uncompressed
	 * bpp would wrongly reject an otherwise valid compressed mode.
	 */
	if (dsi->dsc)
		bpp = dsi->dsc->bits_per_pixel >> 4;

	if (mode->clock * bpp / dsi->lanes >
	    (dsi->driver_data->max_lane_rate_kbps ?: 1500000))
		return MODE_CLOCK_HIGH;
	if (dsi->hs_rate &&
	    (u64)mode->clock * bpp * 1000 / dsi->lanes > dsi->hs_rate)
		return MODE_CLOCK_HIGH;

	if (dsi->driver_data->validate_mode)
		return dsi->driver_data->validate_mode(dsi, mode);

	if (mtk_dsi_use_sync_pulse_rate(dsi)) {
		struct videomode vm;
		u32 rate;

		drm_display_mode_to_videomode(mode, &vm);
		return mtk_dsi_sync_pulse_rate(dsi, &vm, &rate);
	}

	return MODE_OK;
}

static const struct drm_bridge_funcs mtk_dsi_bridge_funcs = {
	.attach = mtk_dsi_bridge_attach,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_disable = mtk_dsi_bridge_atomic_disable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_enable = mtk_dsi_bridge_atomic_enable,
	.atomic_pre_enable = mtk_dsi_bridge_atomic_pre_enable,
	.atomic_post_disable = mtk_dsi_bridge_atomic_post_disable,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.mode_valid = mtk_dsi_bridge_mode_valid,
	.mode_set = mtk_dsi_bridge_mode_set,
};

/* MT6878 needs the DSI clocks running when the display muxes are restored. */
int mtk_dsi_ddp_clk_enable(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	if (dsi->driver_data->power_before_connect)
		return mtk_dsi_poweron(dsi);

	return 0;
}

void mtk_dsi_ddp_clk_disable(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	if (dsi->driver_data->power_before_connect)
		mtk_dsi_poweroff(dsi);
}

void mtk_dsi_ddp_start(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	if (!dsi->driver_data->power_before_connect)
		mtk_dsi_poweron(dsi);
}

void mtk_dsi_ddp_stop(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	if (!dsi->driver_data->power_before_connect)
		mtk_dsi_poweroff(dsi);
}

static const struct drm_encoder_funcs mtk_dsi_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

const struct drm_dsc_config *mtk_dsi_ddp_get_dsc(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	return dsi->dsc;
}

/*
 * DSI command queue entry for the frame transfer: a DCS write_memory_start
 * long write whose payload is streamed from the display engine (CONFIG bit 0,
 * as the vendor driver programs it) and sent in HS.
 */
#define DSI_CMDQ_WRITE_MEMORY_START \
	((MIPI_DCS_WRITE_MEMORY_START << 16) | (MIPI_DSI_DCS_LONG_WRITE << 8) | \
	 HSTX | BIT(0))

/*
 * Command-mode frame trigger: once the pipeline is configured and its mutex
 * enabled, load write_memory_start into the DSI command queue and pulse
 * DSI_START so the DSI pulls one frame from the pipeline into the panel GRAM.
 * With a cmdq packet the sequence is appended for the GCE (preceded by a wait
 * for the DSI to go idle), otherwise it is written directly. Video mode
 * free-runs, so there is nothing to do.
 *
 * The MT6877 panel does not return to LP on every line, so enable HFP HS
 * blanking for the transfer and clear it when FRAME_DONE arrives.
 */
int mtk_dsi_ddp_wait_idle(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);
	u32 status;

	return readl_poll_timeout_atomic(dsi->regs + DSI_INTSTA, status,
					 !(status & DSI_BUSY), 1, 50000);
}

void mtk_dsi_ddp_trigger(struct device *dev, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);
	u32 val;

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO)
		return;

	if (IS_REACHABLE(CONFIG_MTK_CMDQ) && cmdq_pkt) {
		if (!dsi->cmdq_reg.size) {
			dev_warn_once(dev, "no mediatek,gce-client-reg, cannot trigger via GCE\n");
			return;
		}
		cmdq_pkt_poll_mask(cmdq_pkt, dsi->cmdq_reg.subsys,
				   dsi->cmdq_reg.offset + DSI_INTSTA, 0, DSI_BUSY);
	} else if (readl_poll_timeout_atomic(dsi->regs + DSI_INTSTA, val,
					     !(val & DSI_BUSY), 1, 50000)) {
		dev_warn(dev, "DSI busy, dropping frame trigger\n");
		return;
	}
	if (dsi->driver_data->cmd_hs_hfp_blanking)
		mtk_ddp_write_mask(cmdq_pkt, CMD_HS_HFP_BLANKING_HS_EN,
				   &dsi->cmdq_reg, dsi->regs, DSI_CMD_TYPE1_HS,
				   CMD_HS_HFP_BLANKING_HS_EN);
	WRITE_ONCE(dsi->frame_pending, true);

	mtk_ddp_write(cmdq_pkt, DSI_CMDQ_WRITE_MEMORY_START, &dsi->cmdq_reg,
		      dsi->regs, dsi->driver_data->reg_cmdq_off);
	mtk_ddp_write_mask(cmdq_pkt, 1, &dsi->cmdq_reg, dsi->regs, DSI_CMDQ_SIZE,
			   dsi->driver_data->cmdq_size_ext ? CMDQ_SIZE_EXT : CMDQ_SIZE);
	mtk_ddp_write_mask(cmdq_pkt, CMDQ_SIZE_SEL, &dsi->cmdq_reg, dsi->regs,
			   DSI_CMDQ_SIZE, CMDQ_SIZE_SEL);
	mtk_ddp_write(cmdq_pkt, 0, &dsi->cmdq_reg, dsi->regs, DSI_START);
	mtk_ddp_write(cmdq_pkt, 1, &dsi->cmdq_reg, dsi->regs, DSI_START);
	mtk_ddp_write(cmdq_pkt, 0, &dsi->cmdq_reg, dsi->regs, DSI_START);
}

/*
 * Command-mode CRTC vblank completion: the crtc registers mtk_crtc_ddp_irq
 * here (as it does on the OVL for video mode); the DSI IRQ handler calls it
 * on TE_RDY / FRAME_DONE so the page flip completes.
 */
void mtk_dsi_register_vblank_cb(struct device *dev,
				void (*vblank_cb)(void *),
				void *vblank_cb_data)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	dsi->vblank_cb = vblank_cb;
	dsi->vblank_cb_data = vblank_cb_data;
}

void mtk_dsi_unregister_vblank_cb(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	dsi->vblank_cb = NULL;
	dsi->vblank_cb_data = NULL;
}

void mtk_dsi_enable_vblank(struct device *dev)
{
	/* command-mode TE_RDY/FRAME_DONE are enabled in mtk_dsi_set_interrupt_enable */
}

static int mtk_dsi_encoder_init(struct drm_device *drm, struct mtk_dsi *dsi)
{
	int ret;

	ret = drm_encoder_init(drm, &dsi->encoder, &mtk_dsi_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret) {
		drm_err(drm, "Failed to encoder init to drm\n");
		return ret;
	}

	ret = mtk_find_possible_crtcs(drm, dsi->host.dev);
	if (ret < 0)
		goto err_cleanup_encoder;
	dsi->encoder.possible_crtcs = ret;

	ret = drm_bridge_attach(&dsi->encoder, &dsi->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		goto err_cleanup_encoder;

	dsi->connector = drm_bridge_connector_init(drm, &dsi->encoder);
	if (IS_ERR(dsi->connector)) {
		drm_err(drm, "Unable to create bridge connector\n");
		ret = PTR_ERR(dsi->connector);
		goto err_cleanup_encoder;
	}

	return 0;

err_cleanup_encoder:
	drm_encoder_cleanup(&dsi->encoder);
	return ret;
}

unsigned int mtk_dsi_encoder_index(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);
	unsigned int encoder_index = drm_encoder_index(&dsi->encoder);

	dev_dbg(dev, "encoder index:%d\n", encoder_index);
	return encoder_index;
}

static int mtk_dsi_bind(struct device *dev, struct device *master, void *data)
{
	int ret;
	struct drm_device *drm = data;
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	ret = mtk_dsi_encoder_init(drm, dsi);
	if (ret)
		return ret;

	return device_reset_optional(dev);
}

static void mtk_dsi_unbind(struct device *dev, struct device *master,
			   void *data)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	drm_encoder_cleanup(&dsi->encoder);
}

static const struct component_ops mtk_dsi_component_ops = {
	.bind = mtk_dsi_bind,
	.unbind = mtk_dsi_unbind,
};

static int mtk_dsi_host_attach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *device)
{
	struct mtk_dsi *dsi = host_to_dsi(host);
	struct device *dev = host->dev;
	struct drm_device *drm = dsi->bridge.dev;
	int ret;

	dsi->lanes = device->lanes;
	dsi->format = device->format;
	dsi->mode_flags = device->mode_flags;
	dsi->hs_rate = device->hs_rate;
	dsi->dsc = device->dsc;
	dsi->next_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 1, 0);
	if (IS_ERR(dsi->next_bridge)) {
		ret = PTR_ERR(dsi->next_bridge);
		if (ret == -EPROBE_DEFER)
			return ret;

		/* Old devicetree has only one endpoint */
		dsi->next_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
		if (IS_ERR(dsi->next_bridge))
			return PTR_ERR(dsi->next_bridge);
	}

	drm_bridge_add(&dsi->bridge);

	ret = component_add(host->dev, &mtk_dsi_component_ops);
	if (ret) {
		drm_err(drm, "failed to add dsi_host component: %d\n", ret);
		drm_bridge_remove(&dsi->bridge);
		return ret;
	}

	return 0;
}

static int mtk_dsi_host_detach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *device)
{
	struct mtk_dsi *dsi = host_to_dsi(host);

	component_del(host->dev, &mtk_dsi_component_ops);
	drm_bridge_remove(&dsi->bridge);
	return 0;
}

static void mtk_dsi_wait_for_idle(struct mtk_dsi *dsi)
{
	int ret;
	u32 val;
	struct drm_device *drm = dsi->bridge.dev;

	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, val, !(val & DSI_BUSY),
				 4, 2000000);
	if (ret) {
		drm_warn(drm, "polling dsi wait not busy timeout!\n");

		mtk_dsi_enable(dsi);
		mtk_dsi_reset_engine(dsi);
	}
}

static u32 mtk_dsi_recv_cnt(u8 type, u8 *read_data)
{
	switch (type) {
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
		return 1;
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		return 2;
	case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
	case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
		return read_data[1] + read_data[2] * 16;
	case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
		DRM_INFO("type is 0x02, try again\n");
		break;
	default:
		DRM_INFO("type(0x%x) not recognized\n", type);
		break;
	}

	return 0;
}

static void mtk_dsi_cmdq(struct mtk_dsi *dsi, const struct mipi_dsi_msg *msg)
{
	const char *tx_buf = msg->tx_buf;
	u8 config, cmdq_size, cmdq_off, type = msg->type;
	u32 reg_val, cmdq_mask, i;
	u32 reg_cmdq_off = dsi->driver_data->reg_cmdq_off;

	if (MTK_DSI_HOST_IS_READ(type))
		config = BTA;
	else
		config = (msg->tx_len > 2) ? LONG_PACKET : SHORT_PACKET;

	if (!(msg->flags & MIPI_DSI_MSG_USE_LPM))
		config |= HSTX;

	if (msg->tx_len > 2) {
		cmdq_size = 1 + (msg->tx_len + 3) / 4;
		cmdq_off = 4;
		cmdq_mask = CONFIG | DATA_ID | DATA_0 | DATA_1;
		reg_val = (msg->tx_len << 16) | (type << 8) | config;
	} else {
		cmdq_size = 1;
		cmdq_off = 2;
		cmdq_mask = CONFIG | DATA_ID;
		reg_val = (type << 8) | config;
	}

	for (i = 0; i < msg->tx_len; i++)
		mtk_dsi_mask(dsi, (reg_cmdq_off + cmdq_off + i) & (~0x3U),
			     (0xffUL << (((i + cmdq_off) & 3U) * 8U)),
			     tx_buf[i] << (((i + cmdq_off) & 3U) * 8U));

	mtk_dsi_mask(dsi, reg_cmdq_off, cmdq_mask, reg_val);
	mtk_dsi_mask(dsi, DSI_CMDQ_SIZE,
		     dsi->driver_data->cmdq_size_ext ? CMDQ_SIZE_EXT : CMDQ_SIZE,
		     cmdq_size);
	if (dsi->driver_data->cmdq_long_packet_ctl) {
		/* Disable setting cmdq_size automatically for long packets */
		mtk_dsi_mask(dsi, DSI_CMDQ_SIZE, CMDQ_SIZE_SEL, CMDQ_SIZE_SEL);
	}
}

static ssize_t mtk_dsi_host_send_cmd(struct mtk_dsi *dsi,
				     const struct mipi_dsi_msg *msg, u8 flag)
{
	mtk_dsi_wait_for_idle(dsi);
	mtk_dsi_irq_data_clear(dsi, flag);
	mtk_dsi_cmdq(dsi, msg);
	mtk_dsi_start(dsi);

	if (!mtk_dsi_wait_for_irq_done(dsi, flag, 2000))
		return -ETIME;
	else
		return 0;
}

static ssize_t mtk_dsi_host_transfer(struct mipi_dsi_host *host,
				     const struct mipi_dsi_msg *msg)
{
	struct mtk_dsi *dsi = host_to_dsi(host);
	struct drm_device *drm = dsi->bridge.dev;
	ssize_t recv_cnt;
	u8 read_data[16];
	void *src_addr;
	u8 irq_flag = CMD_DONE_INT_FLAG;
	u32 dsi_mode;
	int ret, i;

	if (!dsi->refcount)
		return -EIO;

	dsi_mode = readl(dsi->regs + DSI_MODE_CTRL);
	if (dsi_mode & MODE) {
		mtk_dsi_stop(dsi);
		ret = mtk_dsi_switch_to_cmd_mode(dsi, VM_DONE_INT_FLAG, 500);
		if (ret)
			goto restore_dsi_mode;
	}

	if (MTK_DSI_HOST_IS_READ(msg->type))
		irq_flag |= LPRX_RD_RDY_INT_FLAG;

	mtk_dsi_lane_ready(dsi);

	ret = mtk_dsi_host_send_cmd(dsi, msg, irq_flag);
	if (ret)
		goto restore_dsi_mode;

	if (!MTK_DSI_HOST_IS_READ(msg->type)) {
		recv_cnt = msg->tx_len;
		goto restore_dsi_mode;
	}

	if (!msg->rx_buf) {
		drm_err(drm, "dsi receive buffer size may be NULL\n");
		ret = -EINVAL;
		goto restore_dsi_mode;
	}

	for (i = 0; i < 16; i++)
		*(read_data + i) = readb(dsi->regs + DSI_RX_DATA0 + i);

	recv_cnt = mtk_dsi_recv_cnt(read_data[0], read_data);

	if (MTK_DSI_IS_LONG_RESP(read_data[0]))
		src_addr = &read_data[4];
	else
		src_addr = &read_data[1];

	if (recv_cnt > 10)
		recv_cnt = 10;

	if (recv_cnt > msg->rx_len)
		recv_cnt = msg->rx_len;

	if (recv_cnt)
		memcpy(msg->rx_buf, src_addr, recv_cnt);

	drm_info(drm, "dsi get %zd byte data from the panel address(0x%x)\n",
		 recv_cnt, *((u8 *)(msg->tx_buf)));

restore_dsi_mode:
	if (dsi_mode & MODE) {
		mtk_dsi_set_mode(dsi);
		mtk_dsi_start(dsi);
	}

	return ret < 0 ? ret : recv_cnt;
}

static const struct mipi_dsi_host_ops mtk_dsi_ops = {
	.attach = mtk_dsi_host_attach,
	.detach = mtk_dsi_host_detach,
	.transfer = mtk_dsi_host_transfer,
};

static int mtk_dsi_probe(struct platform_device *pdev)
{
	struct mtk_dsi *dsi;
	struct device *dev = &pdev->dev;
	int irq_num;
	int ret;

	dsi = devm_drm_bridge_alloc(dev, struct mtk_dsi, bridge,
				    &mtk_dsi_bridge_funcs);
	if (IS_ERR(dsi))
		return PTR_ERR(dsi);

	dsi->driver_data = of_device_get_match_data(dev);

	dsi->engine_clk = devm_clk_get(dev, "engine");
	if (IS_ERR(dsi->engine_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->engine_clk),
				     "Failed to get engine clock\n");


	dsi->digital_clk = devm_clk_get(dev, "digital");
	if (IS_ERR(dsi->digital_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->digital_clk),
				     "Failed to get digital clock\n");

	dsi->hs_clk = devm_clk_get(dev, "hs");
	if (IS_ERR(dsi->hs_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->hs_clk), "Failed to get hs clock\n");
	if (dsi->driver_data->has_relay_clk) {
		dsi->relay_clk = devm_clk_get(dev, "relay");
		if (IS_ERR(dsi->relay_clk))
			return dev_err_probe(dev, PTR_ERR(dsi->relay_clk),
					     "Failed to get relay clock\n");
	}

	dsi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dsi->regs))
		return dev_err_probe(dev, PTR_ERR(dsi->regs), "Failed to ioremap memory\n");

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	/* optional: lets the GCE trigger command-mode frames */
	if (cmdq_dev_get_client_reg(dev, &dsi->cmdq_reg, 0))
		dsi->cmdq_reg.size = 0;
#endif

	dsi->phy = devm_phy_get(dev, "dphy");
	if (IS_ERR(dsi->phy))
		return dev_err_probe(dev, PTR_ERR(dsi->phy), "Failed to get MIPI-DPHY\n");

	irq_num = platform_get_irq(pdev, 0);
	if (irq_num < 0)
		return irq_num;
	dsi->irq = irq_num;

	init_waitqueue_head(&dsi->irq_wait_queue);

	platform_set_drvdata(pdev, dsi);
	if (dsi->driver_data->ack_cmd_irq_while_busy)
		ret = devm_request_threaded_irq(dev, irq_num, mtk_dsi_fast_ack_irq,
						mtk_dsi_receive_irq_thread, IRQF_ONESHOT,
						dev_name(dev), dsi);
	else
		ret = devm_request_irq(dev, irq_num, mtk_dsi_irq,
				       IRQF_TRIGGER_NONE, dev_name(dev), dsi);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to request DSI irq\n");

	dsi->bridge.of_node = dev->of_node;
	dsi->bridge.type = DRM_MODE_CONNECTOR_DSI;

	dsi->host.ops = &mtk_dsi_ops;
	dsi->host.dev = dev;

	ret = mipi_dsi_host_register(&dsi->host);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to register DSI host\n");

	return 0;
}

static void mtk_dsi_remove(struct platform_device *pdev)
{
	struct mtk_dsi *dsi = platform_get_drvdata(pdev);

	mtk_output_dsi_disable(dsi);
	mipi_dsi_host_unregister(&dsi->host);
}

static const struct mtk_dsi_driver_data mt6763_dsi_driver_data = {
	.sync_pulse_lp_rate = true,
	.hs_clock_on_video_start = true,
	.controller_ulps = true,
	.ack_cmd_irq_while_busy = true,
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

static const struct mtk_dsi_driver_data mt6768_dsi_driver_data = {
	.has_relay_clk = true,
	.hs_clock_on_video_start = true,
	.controller_ulps = true,
	.ack_cmd_irq_while_busy = true,
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

static const struct mtk_dsi_driver_data mt6789_dsi_driver_data = {
	.calculate_phy_timing = mt6789_dsi_phy_timing,
	.config_vdo_timing = mtk_dsi_config_vdo_timing_aligned,
	.validate_mode = mt6789_dsi_mode_valid,
	.max_lane_rate_kbps = 2000000,
	.controller_ulps = true,
	.defer_phy_power_on = true,
	.hs_clock_on_video_start = true,
	.wait_fifo_full = true,
	.shadow_bypass_only = true,
	.ack_cmd_irq_while_busy = true,
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0x190,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
	.cmdq_long_packet_ctl = true,
};

static const struct mtk_dsi_driver_data mt6877_dsi_driver_data = {
	.max_lane_rate_kbps = 2000000,
	.calculate_phy_timing = mt6877_dsi_phy_timing,
	.controller_ulps = true,
	.hs_clock_on_video_start = true,
	.wait_fifo_full = true,
	.shadow_bypass_only = true,
	.ack_cmd_irq_while_busy = true,
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
	.cmd_hs_hfp_blanking = true,
};

static const struct mtk_dsi_driver_data mt6878_dsi_driver_data = {
	.power_before_connect = true,
	.max_lane_rate_kbps = 2000000,
	.skip_hstx_ckl_wc = true,
	.ignore_no_eot = true,
	.phy_lcpat = true,
	.skip_vm_cmd_in_cmd_mode = true,
	.defer_phy_power_on = true,
	.cmdq_long_packet_ctl = true,
	.clear_intsta_on_enable = true,
	.cmdq_size_ext = true,
	.calculate_phy_timing = mt6878_dsi_phy_timing,
	.controller_ulps = true,
	.shadow_bypass_only = true,
	.ack_cmd_irq_while_busy = true,
	.cmd_buf_data = &mt6878_cmd_buf_data,
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0xc00,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

static const struct mtk_dsi_driver_data mt8173_dsi_driver_data = {
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190
};

static const struct mtk_dsi_driver_data mt2701_dsi_driver_data = {
	.reg_cmdq_off = 0x180,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190
};

static const struct mtk_dsi_driver_data mt8183_dsi_driver_data = {
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

static const struct mtk_dsi_driver_data mt8186_dsi_driver_data = {
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0xc00,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

static const struct mtk_dsi_driver_data mt8188_dsi_driver_data = {
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0xc00,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
	.cmdq_long_packet_ctl = true,
	.support_per_frame_lp = true,
};

static const struct of_device_id mtk_dsi_of_match[] = {
	{ .compatible = "mediatek,mt2701-dsi", .data = &mt2701_dsi_driver_data },
	{ .compatible = "mediatek,mt6763-dsi", .data = &mt6763_dsi_driver_data },
	{ .compatible = "mediatek,mt6768-dsi", .data = &mt6768_dsi_driver_data },
	{ .compatible = "mediatek,mt6789-dsi", .data = &mt6789_dsi_driver_data },
	{ .compatible = "mediatek,mt6877-dsi", .data = &mt6877_dsi_driver_data },
	{ .compatible = "mediatek,mt6878-dsi", .data = &mt6878_dsi_driver_data },
	{ .compatible = "mediatek,mt8167-dsi", .data = &mt2701_dsi_driver_data },
	{ .compatible = "mediatek,mt8173-dsi", .data = &mt8173_dsi_driver_data },
	{ .compatible = "mediatek,mt8183-dsi", .data = &mt8183_dsi_driver_data },
	{ .compatible = "mediatek,mt8186-dsi", .data = &mt8186_dsi_driver_data },
	{ .compatible = "mediatek,mt8188-dsi", .data = &mt8188_dsi_driver_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_dsi_of_match);

struct platform_driver mtk_dsi_driver = {
	.probe = mtk_dsi_probe,
	.remove = mtk_dsi_remove,
	.driver = {
		.name = "mtk-dsi",
		.of_match_table = mtk_dsi_of_match,
	},
};
