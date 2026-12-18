/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6878_MMSYS_H
#define __SOC_MEDIATEK_MT6878_MMSYS_H

#define MT6878_MMSYS_MISC		0x0f0
#define MT6878_MMSYS_SODI_REQ_MASK	0x0f4
#define MT6878_MMSYS_EMI_REQ_CTL	0x0f8
#define MT6878_DSI_SEL_LSB		0x170
#define MT6878_DSI_SEL_MSB		0x174
#define MT6878_GCE_EVENT_SEL		0x308
#define MT6878_BYPASS_MUX_SHADOW	0xc00
#define MT6878_CROSSBAR_CON		0xc0c

static void mt6878_mmsys_ddp_prepare(void __iomem *regs)
{
	u32 val;

	/* DISP loses the idle and memory request policy on power down. */
	val = readl(regs + MT6878_MMSYS_SODI_REQ_MASK);
	writel(val | GENMASK(7, 6) | GENMASK(10, 9), regs + MT6878_MMSYS_SODI_REQ_MASK);
	writel(0, regs + MT6878_MMSYS_EMI_REQ_CTL);
	val = readl(regs + MT6878_MMSYS_MISC) & ~GENMASK(17, 6);
	writel(val | BIT(20) | BIT(18), regs + MT6878_MMSYS_MISC);

	/* Route the four data lanes and clock lane to DSI0. */
	writel(0, regs + MT6878_DSI_SEL_MSB);
	writel(0x00a43210, regs + MT6878_DSI_SEL_LSB);

	/* Forward events to both GCE engines and update muxes before the first SOF. */
	writel(GENMASK(1, 0), regs + MT6878_GCE_EVENT_SEL);
	writel(BIT(0), regs + MT6878_BYPASS_MUX_SHADOW);
	writel(GENMASK(23, 16), regs + MT6878_CROSSBAR_CON);
}

/* MT6878 main path through the picture quality blocks and DSC0. */
static const struct mtk_mmsys_routes mmsys_mt6878_routing_table[] = {
	MMSYS_ROUTE(OVL_2L, 0, OVL_2L, 1, 0xc08, BIT(2) | BIT(3), BIT(3)),
	MMSYS_ROUTE(OVL_2L, 0, OVL_2L, 1, 0xc10, GENMASK(3, 0), BIT(1)),
	MMSYS_ROUTE(OVL_2L, 1, OVL_2L, 2, 0xc08, BIT(4) | BIT(5), BIT(5)),
	MMSYS_ROUTE(OVL_2L, 1, OVL_2L, 2, 0xc14, GENMASK(3, 0), BIT(2)),
	MMSYS_ROUTE(OVL_2L, 2, RSZ, 0, 0xc08, BIT(6) | BIT(7), BIT(6)),
	MMSYS_ROUTE(OVL_2L, 2, RSZ, 0, 0xc3c, GENMASK(3, 0), BIT(0)),
	MMSYS_ROUTE(OVL_2L, 2, RSZ, 0, 0xd00, GENMASK(4, 0), BIT(0)),
	/* RSZ0 -> TDSHP0 is hardwired. */
	MMSYS_ROUTE(TDSHP, 0, COLOR, 0, 0xe28, GENMASK(2, 0), 1),
	MMSYS_ROUTE(TDSHP, 0, COLOR, 0, 0xe14, GENMASK(2, 0), 1),
	MMSYS_ROUTE(COLOR, 0, CCORR, 0, 0xe18, GENMASK(2, 0), 0),
	MMSYS_ROUTE(COLOR, 0, CCORR, 0, 0xe0c, GENMASK(2, 0), 0),
	/* CCORR0 -> CCORR1 is hardwired. */
	MMSYS_ROUTE(CCORR, 1, C3D, 0, 0xe10, GENMASK(2, 0), 0),
	MMSYS_ROUTE(CCORR, 1, C3D, 0, 0xe04, GENMASK(2, 0), 1),
	MMSYS_ROUTE(C3D, 0, AAL, 0, 0xe08, GENMASK(2, 0), 2),
	MMSYS_ROUTE(C3D, 0, AAL, 0, 0xe20, GENMASK(2, 0), 0),
	MMSYS_ROUTE(AAL, 0, GAMMA, 0, 0xe00, GENMASK(2, 0), 3),
	MMSYS_ROUTE(AAL, 0, GAMMA, 0, 0xe1c, GENMASK(2, 0), 2),
	/* GAMMA0 -> POSTMASK0 is hardwired. */
	MMSYS_ROUTE(POSTMASK, 0, DITHER, 0, 0xe24, GENMASK(2, 0), 0),
	/* Feed DSC0 from PQ output 0 through split output crossbar 2. */
	MMSYS_ROUTE(DITHER, 0, DSC, 0, 0xd20, GENMASK(3, 0), BIT(1)),
	MMSYS_ROUTE(DITHER, 0, DSC, 0, 0xd54, GENMASK(31, 0), BIT(0)),
	MMSYS_ROUTE(DITHER, 0, DSC, 0, 0xd60, GENMASK(31, 0), 2),
	MMSYS_ROUTE(DITHER, 0, DSC, 0, 0xd68, GENMASK(31, 0), 0),
	MMSYS_ROUTE(DITHER, 0, DSC, 0, 0xd7c, GENMASK(31, 0), 0),
	MMSYS_ROUTE(DSC, 0, DSI, 0, 0xd74, GENMASK(31, 0), BIT(0)),
};

#endif /* __SOC_MEDIATEK_MT6878_MMSYS_H */
