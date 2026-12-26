/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_DMA_H
#define __MT6763_MD1_DMA_H

#include <linux/interrupt.h>

/* CLDMA power-down bank */
#define CLDMA_TX_BASE(q)	(0x000 + 4 * (q))
#define CLDMA_TX_HIGH		0x010
#define CLDMA_TX_CURRENT(q)	(0x014 + 4 * (q))
#define CLDMA_TX_CURRENT_HIGH	0x024
#define CLDMA_TX_ACTIVE		0x028
#define CLDMA_TX_START		0x030
#define CLDMA_TX_RESUME		0x034
#define CLDMA_TX_STOP		0x038
#define CLDMA_TX_CONFIG		0x040
#define CLDMA_TX_8G		BIT(6)
#define CLDMA_RX_START		0x404
#define CLDMA_RX_RESUME		0x408
#define CLDMA_RX_STOP		0x40c
#define CLDMA_TX_STATUS		0x800
#define CLDMA_TX_MASK		0x804
#define CLDMA_TX_UNMASK		0x808
#define CLDMA_TX_MASK_SET	0x80c
#define CLDMA_L3_TX_STATUS(i)	(0x810 + 4 * (i))
#define CLDMA_L3_TX_MASK(i)	(0x818 + 4 * (i))
#define CLDMA_L3_TX_UNMASK(i)	(0x820 + 4 * (i))
#define CLDMA_L3_TX_MASK_SET(i)	(0x828 + 4 * (i))
#define CLDMA_RX_STATUS		0x830
#define CLDMA_L3_RX_STATUS(i)	(0x838 + 4 * (i))
#define CLDMA_L3_RX_MASK(i)	(0x840 + 4 * (i))
#define CLDMA_L3_RX_UNMASK(i)	(0x848 + 4 * (i))
#define CLDMA_L3_RX_MASK_SET(i)	(0x850 + 4 * (i))
#define CLDMA_BUSY		0x860

/* Always-on bank */
#define CLDMA_TX_BACKUP(q)	(0x004 + 4 * (q))
#define CLDMA_TX_BACKUP_HIGH	0x014
#define CLDMA_TX_SAVED(q)	(0x018 + 4 * (q))
#define CLDMA_TX_SAVED_HIGH	0x028
#define CLDMA_RX_CONFIG		0x400
#define CLDMA_RX_BASE		0x404
#define CLDMA_RX_CURRENT	0x408
#define CLDMA_RX_HIGH		0x40c
#define CLDMA_RX_CURRENT_HIGH	0x410
#define CLDMA_RX_ACTIVE		0x414
#define CLDMA_RX_MTU		0x418
#define CLDMA_RX_MASK		0x800
#define CLDMA_RX_UNMASK		0x804
#define CLDMA_RX_MASK_SET	0x808

#define CLDMA_TX_QUEUES		GENMASK(3, 0)
#define CLDMA_TX_DONE		GENMASK(3, 0)
#define CLDMA_TX_EMPTY		GENMASK(7, 4)
#define CLDMA_TX_ERROR		GENMASK(11, 8)
#define CLDMA_TX_EVENTS		(CLDMA_TX_DONE | CLDMA_TX_EMPTY | CLDMA_TX_ERROR)
#define CLDMA_RX_DONE		BIT(0)
#define CLDMA_RX_EMPTY		BIT(8)
#define CLDMA_RX_ERROR		BIT(16)
#define CLDMA_RX_EVENTS		(CLDMA_RX_DONE | CLDMA_RX_EMPTY | CLDMA_RX_ERROR)
#define CLDMA_RX_MASK_BITS	GENMASK(2, 0)
#define CLDMA_L3_BANKS		2

struct md1_dma_stats {
	u32 irqs;
	u32 tx;
	u32 rx;
	u32 pending;
	u32 posted;
	u32 sent;
	u32 received;
	u32 resets;
	u32 timeouts;
	u32 active;
	u32 mask;
	u32 busy;
	u32 cursors;
	u32 stuck;
	u32 rx_initial;
	u32 busy_initial;
	u32 busy_final;
	u32 rx_current;
	u32 late_tx;
	u32 late_rx;
	u32 l3_tx[CLDMA_L3_BANKS];
	u32 l3_rx[CLDMA_L3_BANKS];
	bool reset_assisted;
};

struct md1_engine {
	void __iomem *ao;
	void __iomem *pd;
	int irq;
	u32 tx_event;
	struct completion event;
	struct md1_dma_stats stats;
};

/* The 6293 AO set/clear registers retain writes. Clear the opposite latch first. */
static void md1_mask_rx(struct md1_engine *engine, bool mask)
{
	void __iomem *set = engine->ao + CLDMA_RX_MASK_SET;
	void __iomem *clear = engine->ao + CLDMA_RX_UNMASK;
	void __iomem *other = mask ? clear : set;

	writel(readl(other) & ~CLDMA_RX_MASK_BITS, other);
	writel(CLDMA_RX_MASK_BITS, mask ? set : clear);
}

static void md1_dma_mask(struct md1_engine *engine)
{
	writel(CLDMA_TX_EVENTS, engine->pd + CLDMA_TX_MASK_SET);
	md1_mask_rx(engine, true);
	for (int i = 0; i < CLDMA_L3_BANKS; i++) {
		writel(~0U, engine->pd + CLDMA_L3_TX_MASK_SET(i));
		writel(~0U, engine->pd + CLDMA_L3_RX_MASK_SET(i));
	}
}

static bool md1_l3_pending(void __iomem *pd)
{
	for (int i = 0; i < CLDMA_L3_BANKS; i++)
		if (readl(pd + CLDMA_L3_TX_STATUS(i)) || readl(pd + CLDMA_L3_RX_STATUS(i)))
			return true;

	return false;
}

/* Preserve masked faults for the final drain with the interrupt disabled. */
static bool md1_ack_l3(struct md1_engine *engine, bool filter)
{
	void __iomem *pd = engine->pd;
	bool error = false;

	for (int i = 0; i < CLDMA_L3_BANKS; i++) {
		u32 tx = readl(pd + CLDMA_L3_TX_STATUS(i));
		u32 rx = readl(pd + CLDMA_L3_RX_STATUS(i));

		if (filter) {
			tx &= ~readl(pd + CLDMA_L3_TX_MASK(i));
			rx &= ~readl(pd + CLDMA_L3_RX_MASK(i));
		}
		if (!tx && !rx)
			continue;
		error = true;
		if (tx) {
			engine->stats.l3_tx[i] |= tx;
			writel(tx, pd + CLDMA_L3_TX_STATUS(i));
		}
		if (rx) {
			engine->stats.l3_rx[i] |= rx;
			writel(rx, pd + CLDMA_L3_RX_STATUS(i));
		}
	}
	return error;
}

static irqreturn_t md1_dma_irq(int irq, void *data)
{
	struct md1_engine *engine = data;
	struct md1_dma_stats *stats = &engine->stats;
	void __iomem *pd = engine->pd;
	u32 tx = readl(pd + CLDMA_TX_STATUS) & CLDMA_TX_EVENTS;
	u32 rx = readl(pd + CLDMA_RX_STATUS) & CLDMA_RX_EVENTS;
	u32 mask = readl(engine->ao + CLDMA_RX_MASK);

	tx &= ~readl(pd + CLDMA_TX_MASK);
	/* RX status has one bit per byte, while its AO mask is packed. */
	for (int i = 0; i < 3; i++)
		if (mask & BIT(i))
			rx &= ~BIT(8 * i);

	if (!md1_ack_l3(engine, true) && !tx && !rx)
		return IRQ_NONE;

	/* The waiter drains one batch with the interrupt sources masked. */
	md1_dma_mask(engine);
	if (tx)
		writel(tx, pd + CLDMA_TX_STATUS);
	if (rx)
		writel(rx, pd + CLDMA_RX_STATUS);
	writel(readl(pd + CLDMA_BUSY), pd + CLDMA_BUSY);
	engine->tx_event = tx;
	stats->tx |= tx;
	stats->rx |= rx;
	stats->irqs++;
	complete(&engine->event);
	return IRQ_HANDLED;
}

static dma_addr_t md1_tx_base(dma_addr_t base, unsigned int q)
{
	return base + (CLDMA_RX_COUNT + q * CLDMA_TX_COUNT) * sizeof(struct cldma_gpd);
}

static u64 md1_dma_pointer(void __iomem *base, u32 lo, u32 hi, unsigned int q)
{
	return readl(base + lo) | (u64)((readl(base + hi) >> (4 * q)) & 0xf) << 32;
}

/* Check both address banks before allowing the engine to fetch a descriptor. */
static int md1_dma_program(struct md1_engine *engine, dma_addr_t base)
{
	void __iomem *ao = engine->ao;
	void __iomem *pd = engine->pd;
	u32 high = 0;

	md1_dma_mask(engine);
	if (readl(pd + CLDMA_TX_STATUS) || readl(pd + CLDMA_RX_STATUS) || md1_l3_pending(pd) ||
	    readl(pd + CLDMA_TX_ACTIVE) || readl(ao + CLDMA_RX_ACTIVE))
		return -EBUSY;

	for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++) {
		dma_addr_t address = md1_tx_base(base, q);

		writel(lower_32_bits(address), pd + CLDMA_TX_BASE(q));
		writel(lower_32_bits(address), ao + CLDMA_TX_BACKUP(q));
		high |= upper_32_bits(address) << (4 * q);
		if (readl(pd + CLDMA_TX_BASE(q)) != lower_32_bits(address) ||
		    readl(ao + CLDMA_TX_BACKUP(q)) != lower_32_bits(address))
			return -EIO;
	}

	writel(high, pd + CLDMA_TX_HIGH);
	writel(high, ao + CLDMA_TX_BACKUP_HIGH);
	writel(lower_32_bits(base), ao + CLDMA_RX_BASE);
	writel(upper_32_bits(base), ao + CLDMA_RX_HIGH);
	writel(CLDMA_RX_SIZE, ao + CLDMA_RX_MTU);
	writel(readl(ao + CLDMA_RX_CONFIG) | BIT(0), ao + CLDMA_RX_CONFIG);
	if (!(readl(ao + CLDMA_RX_CONFIG) & BIT(0)))
		return -EIO;
	if (readl(pd + CLDMA_TX_HIGH) != high || readl(ao + CLDMA_TX_BACKUP_HIGH) != high ||
	    readl(ao + CLDMA_RX_BASE) != lower_32_bits(base) ||
	    readl(ao + CLDMA_RX_HIGH) != upper_32_bits(base) ||
	    readl(ao + CLDMA_RX_MTU) != CLDMA_RX_SIZE)
		return -EIO;

	return 0;
}

static int md1_dma_wait(struct md1_engine *engine)
{
	struct md1_dma_stats *stats = &engine->stats;
	void __iomem *pd = engine->pd;
	unsigned long left;

	left = wait_for_completion_timeout(&engine->event, msecs_to_jiffies(100));
	disable_irq(engine->irq);
	if (stats->tx & CLDMA_TX_ERROR || stats->rx & CLDMA_RX_ERROR)
		return -EIO;
	for (int i = 0; i < CLDMA_L3_BANKS; i++)
		if (stats->l3_tx[i] || stats->l3_rx[i])
			return -EIO;

	/* Check faults that arrived after masking before publishing any GPD. */
	if (readl(pd + CLDMA_RX_STATUS) & CLDMA_RX_ERROR ||
	    readl(pd + CLDMA_TX_STATUS) & CLDMA_TX_ERROR || md1_l3_pending(pd))
		return -EIO;

	if (!left) {
		stats->pending = readl(pd + CLDMA_RX_STATUS);
		stats->timeouts++;
		return -ETIMEDOUT;
	}

	return 0;
}

static void md1_publish(struct cldma_gpd *gpd)
{
	/* Hardware may fetch immediately after seeing the ownership bit. */
	dma_wmb();
	WRITE_ONCE(gpd->flags, CLDMA_IOC | CLDMA_HWO);
}

/* The unowned head prevents a fetch until the rest of the ring is ready. */
static int md1_dma_post(struct md1_engine *engine, struct cldma_gpd *ring, bool resume,
			struct md1_telemetry *telemetry)
{
	void __iomem *pd = engine->pd;
	u32 command = resume ? CLDMA_RX_RESUME : CLDMA_RX_START;
	u32 value;
	int ret;

	for (int i = CLDMA_RX_COUNT - 1; i >= 0; i--)
		md1_publish(&ring[i]);
	engine->stats.posted = CLDMA_RX_COUNT;
	md1_account(telemetry, MD1_RX_POSTED);
	writel(BIT(0), pd + command);
	readl(pd + command);
	ret = readl_poll_timeout(engine->ao + CLDMA_RX_ACTIVE, value, value & BIT(0), 5, 20000);
	if (ret)
		return ret;
	if (!(READ_ONCE(ring->flags) & CLDMA_HWO) || readl(pd + CLDMA_RX_STATUS))
		return -EIO;
	return 0;
}

/* Never give the isolated transmitter a payload. */
static int md1_dma_empty(struct md1_engine *engine, dma_addr_t base,
			 struct cldma_gpd *ring, bool timeout)
{
	struct md1_dma_stats *stats = &engine->stats;
	void __iomem *pd = engine->pd;
	int ret;

	reinit_completion(&engine->event);
	enable_irq(engine->irq);
	if (!timeout) {
		for (int i = 0; i < CLDMA_L3_BANKS; i++) {
			writel(~0U, pd + CLDMA_L3_TX_UNMASK(i));
			writel(~0U, pd + CLDMA_L3_RX_UNMASK(i));
		}
		md1_mask_rx(engine, false);
		writel(CLDMA_TX_EVENTS, pd + CLDMA_TX_UNMASK);
	}
	writel(BIT(0), pd + CLDMA_RX_START);
	readl(pd + CLDMA_RX_START);
	writel(CLDMA_TX_QUEUES, pd + CLDMA_TX_START);
	readl(pd + CLDMA_TX_START);
	ret = md1_dma_wait(engine);
	stats->active = readl(pd + CLDMA_TX_ACTIVE);
	stats->mask = readl(pd + CLDMA_TX_MASK);
	stats->busy = readl(pd + CLDMA_BUSY);
	for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++) {
		dma_addr_t address = md1_tx_base(base, q);

		if (readl(pd + CLDMA_TX_CURRENT(q)) == lower_32_bits(address) &&
		    ((readl(pd + CLDMA_TX_CURRENT_HIGH) >> (4 * q)) & 0xf) ==
		    upper_32_bits(address))
			stats->cursors |= BIT(q);
	}
	if (ret)
		return ret;
	if (timeout || stats->tx & CLDMA_TX_DONE || stats->rx != CLDMA_RX_EMPTY ||
	    readl(engine->ao + CLDMA_RX_ACTIVE) ||
	    stats->cursors != CLDMA_TX_QUEUES || readl(pd + CLDMA_RX_STATUS))
		return -EIO;

	return ring ? md1_dma_post(engine, ring, true, NULL) : 0;
}

/*
 * 6293 full shutdown issues both stops, drains status and resets both
 * banks. With no peer the posted RX queue can stay armed at the first
 * GPD even when IP_BUSY has cleared. Keep all mappings until reset and
 * require the caller to verify every GPD before accepting that case.
 */
static int md1_dma_stop(struct md1_engine *engine, struct reset_control_bulk_data *resets)
{
	struct md1_dma_stats *stats = &engine->stats;
	void __iomem *ao = engine->ao;
	void __iomem *pd = engine->pd;
	u32 value, rx;
	u64 cursor;
	int ret, tx, busy;
	bool late_error;

	md1_dma_mask(engine);
	stats->rx_initial = readl(ao + CLDMA_RX_ACTIVE);
	stats->busy_initial = readl(pd + CLDMA_BUSY);
	writel(CLDMA_TX_QUEUES, pd + CLDMA_TX_STOP);
	readl(pd + CLDMA_TX_STOP);
	writel(BIT(0), pd + CLDMA_RX_STOP);
	readl(pd + CLDMA_RX_STOP);
	tx = readl_poll_timeout(pd + CLDMA_TX_ACTIVE, value, !value, 10, 20000);
	stats->stuck = value;
	writel(readl(pd + CLDMA_BUSY), pd + CLDMA_BUSY);
	busy = readl_poll_timeout(pd + CLDMA_BUSY, value, !value, 50, 20000);
	stats->busy_final = value;
	rx = readl(ao + CLDMA_RX_ACTIVE);
	stats->stuck |= rx << 8;
	cursor = ((u64)readl(ao + CLDMA_RX_HIGH) << 32) | readl(ao + CLDMA_RX_BASE);
	cursor += (stats->received % CLDMA_RX_COUNT) * sizeof(struct cldma_gpd);
	stats->rx_current = readl(ao + CLDMA_RX_CURRENT) == lower_32_bits(cursor) &&
			    readl(ao + CLDMA_RX_CURRENT_HIGH) == upper_32_bits(cursor);
	stats->late_tx = readl(pd + CLDMA_TX_STATUS);
	stats->late_rx = readl(pd + CLDMA_RX_STATUS);
	late_error = md1_ack_l3(engine, false);
	writel(stats->late_tx, pd + CLDMA_TX_STATUS);
	writel(stats->late_rx, pd + CLDMA_RX_STATUS);

	ret = reset_control_bulk_reset(2, resets);
	if (ret || readl(pd + CLDMA_TX_ACTIVE) || readl(ao + CLDMA_RX_ACTIVE) ||
	    readl(pd + CLDMA_BUSY) || readl(pd + CLDMA_TX_STATUS) ||
	    readl(pd + CLDMA_RX_STATUS) || md1_l3_pending(pd) || readl(ao + CLDMA_RX_CURRENT_HIGH))
		return -EUCLEAN;

	for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++)
		if (readl(pd + CLDMA_TX_BASE(q)) || readl(ao + CLDMA_TX_BACKUP(q)) ||
		    readl(pd + CLDMA_TX_CURRENT(q)) || readl(ao + CLDMA_TX_SAVED(q)))
			return -EUCLEAN;

	if (readl(ao + CLDMA_RX_BASE) || readl(ao + CLDMA_RX_CURRENT) ||
	    readl(ao + CLDMA_RX_HIGH) || readl(ao + CLDMA_TX_SAVED_HIGH) ||
	    readl(pd + CLDMA_TX_CURRENT_HIGH) ||
	    readl(pd + CLDMA_TX_HIGH) || readl(ao + CLDMA_TX_BACKUP_HIGH))
		return -EUCLEAN;

	stats->resets++;
	if (late_error || stats->late_tx || (stats->late_rx & ~CLDMA_RX_EMPTY))
		return -EIO;
	if (tx || busy)
		return -ETIMEDOUT;
	if (!rx)
		return 0;
	if (rx != BIT(0) || stats->rx_initial != BIT(0) || stats->posted != CLDMA_RX_COUNT ||
	    !stats->rx_current || stats->late_rx)
		return -ETIMEDOUT;

	stats->reset_assisted = true;
	return 0;
}

#endif
