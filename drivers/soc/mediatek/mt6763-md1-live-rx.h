/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_LIVE_RX_H
#define __MT6763_MD1_LIVE_RX_H

/* Allocate before release. Leave all four transmit queues unowned. */
static int md1_live_rx_prepare(struct mt6763_md1 *md)
{
	struct md1_cldma *dma __free(kfree) = kzalloc_obj(*dma);
	int ret;

	if (!dma)
		return -ENOMEM;
	if (md->live_rx || !md1_idle(md) || !md1_dma_idle(md))
		return -EBUSY;

	ret = md1_prepare_queues(md->dev, dma);
	if (ret) {
		md1_free_queues(md->dev, dma);
		return ret;
	}

	md->descriptors = MD1_GPD_COUNT;
	md->live_rx = no_free_ptr(dma);
	return 0;
}

/* Start after a valid HS1, before the AP advertises its runtime areas. */
static int md1_live_rx_start(struct mt6763_md1 *md)
{
	struct md1_engine *engine = &md->engine;
	struct md1_cldma *dma = md->live_rx;
	int ret;

	if (!dma || dma->peer || dma->mapped != CLDMA_RX_COUNT || !md->released ||
	    !md->layout.consumed || !md1_dma_idle(md) || md->hs_stage != CCCI_WAIT_HS2 ||
	    md->bus_stage != 3 || md->rx_programmed || md->rx_enabled)
		return -EACCES;
	ret = mt6763_ccci_ap_policy(md->handoff, &md->policy, false);
	if (ret)
		return ret;

	md->rx_programmed = true;
	ret = md1_dma_program(engine, dma->dma);
	if (ret)
		return ret;

	reinit_completion(&engine->event);
	ret = md1_dma_post(engine, dma->descriptors, false, &md->telemetry);
	if (ret)
		return ret;

	md->rx_enabled = true;
	enable_irq(engine->irq);
	md1_dma_unmask(engine);
	return 0;
}

/*
 * The diagnostic session expects only CCIF traffic. The WWAN session
 * also owns TX mappings. Keep both through domain isolation and until
 * every active bit, base and cursor has been checked after hardware reset.
 */
static int md1_live_rx_finish(struct mt6763_md1 *md)
{
	struct md1_cldma *dma = md->live_rx;
	struct md1_engine *engine = &md->engine;
	int ret = 0;

	if (!dma)
		return 0;
	if (md->rx_enabled) {
		disable_irq(engine->irq);
		md->rx_enabled = false;
	}
	if (md->rx_programmed) {
		if (!md1_idle(md))
			return -EUCLEAN;
		ret = md1_dma_stop(engine, &md->resets[1]);
		if (ret == -EUCLEAN)
			return ret;
		md->rx_programmed = false;
		/* Observe final device writes only after the engine has stopped. */
		dma_rmb();
		if (md->wwan && md->wwan->tx_started) {
			struct md1_packets *packets = &md->wwan->packets;

			for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++)
				if (md1_tx_done(packets, q) < 0 || packets->tx[q].count)
					ret = -EIO;
			md1_cancel_packets(packets);
		}
		if (md1_verify_queues(dma, engine->stats.posted) ||
		    (!md->wwan && engine->stats.irqs) || engine->stats.late_rx)
			ret = -EIO;
	}

	md1_free_queues(md->dev, dma);
	kfree(dma);
	md->live_rx = NULL;
	md1_account(&md->telemetry, MD1_RX_RETIRED);
	return ret;
}

#endif
