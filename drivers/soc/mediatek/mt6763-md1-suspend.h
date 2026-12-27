/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_SUSPEND_H
#define __MT6763_MD1_SUSPEND_H

/*
 * The parked RUN owner pins all mappings and leaves RX posted. The noirq
 * path may continue that queue while the owner is frozen. It cannot change
 * descriptors, move a cursor, submit TX or acknowledge an IRQ.
 */
static int md1_retained_access(struct mt6763_md1 *md)
{
	if (!pm_runtime_active(md->pd) || !dev_pm_qos_request_active(&md->vote) ||
	    !md1_domain_ready(md, MD1_INBOUND) || md->bus_stage != 3 ||
	    !md1_matches(md->hw.infra, MD1_PERI_ACK, MD1_INBOUND, MD1_INBOUND) ||
	    !md1_matches(md->hw.infra, MD1_BUS_ACK, MD1_OUTBOUND, 0) ||
	    !md1_matches(md->hw.infra, MD1_AP_DUMMY, BIT(0), BIT(0)) ||
	    !md1_matches(md->hw.infra, MD1_SRC_CLK_ENA, MD1_SRC_MASK, MD1_SRC_ON) ||
	    !md1_matches(md->hw.infra, 0x94, MD1_CCIF_GATES | MD1_CCIF1_GATES, 0) ||
	    !md1_matches(md->hw.infra, 0xac, MD1_CLDMA_GATE, 0))
		return -EHOSTDOWN;

	return 0;
}

static int md1_retained_power(struct mt6763_md1 *md)
{
	struct mt6763_ccci_layout layout;
	struct md1_rail rail;
	int ret;

	ret = md1_retained_access(md);
	if (ret)
		return ret;
	ret = mt6763_dvfsrc_wait_opp0(md->dvfs);
	if (ret)
		return ret;
	ret = md1_read_supply(md, &rail);
	if (ret)
		return ret;
	/* MD1 may select the 675 mV operating point after HS2. Never change
	 * the live selector. Check the same owner and stable enable bits.
	 */
	if (rail.selector == 0x1c && rail.uv == 675000) {
		rail.selector = MD1_VMODEM_SEL;
		rail.uv = MD1_VMODEM_UV;
	}
	if (!md1_rail_matches(&rail, &md->rail[MD1_PREPARED], false))
		return -ESTALE;
	ret = mt6763_ccci_ap_policy(md->handoff, &md->policy, false);
	if (ret)
		return ret;
	ret = mt6763_ccci_snapshot(md->handoff, &layout);
	if (ret)
		return ret;
	/* The A9 lock service keeps private locks. Compare the raw register
	 * view with the original snapshot, and require the confirmed A9 set.
	 */
	if (!layout.consumed || md->confirmed != MD1_A9_LOCKS ||
	    layout.lock_request != MD1_REQUIRED_LOCKS ||
	    layout.lock_readback != md->layout.lock_readback ||
	    !md1_rail_managed(&rail))
		return -ESTALE;
	return md1_rail_valid(&rail);
}

static int md1_check_cursors(struct mt6763_md1 *md, dma_addr_t *next, bool lost)
{
	struct md1_packets *p = &md->wwan->packets;
	struct md1_cldma *dma = md->live_rx;
	void __iomem *ao = md->engine.ao;
	void __iomem *pd = md->engine.pd;
	u64 pos;

	if (!md->rx_enabled || !dma || p->dma != dma || dma->mapped != CLDMA_RX_COUNT ||
	    readl(pd + CLDMA_TX_ACTIVE) || md1_l3_pending(pd) ||
	    (readl(pd + CLDMA_TX_STATUS) & CLDMA_TX_ERROR) ||
	    (readl(pd + CLDMA_RX_STATUS) & CLDMA_RX_ERROR))
		return -EIO;

	if (md1_dma_pointer(ao, CLDMA_RX_BASE, CLDMA_RX_HIGH, 0) != dma->dma ||
	    readl(ao + CLDMA_RX_MTU) != CLDMA_RX_SIZE || !(readl(ao + CLDMA_RX_CONFIG) & BIT(0)))
		return -ESTALE;
	pos = md1_dma_pointer(ao, CLDMA_RX_CURRENT, CLDMA_RX_CURRENT_HIGH, 0);
	if (pos < dma->dma || pos >= md1_tx_base(dma->dma, 0) ||
	    !IS_ALIGNED(pos - dma->dma, sizeof(struct cldma_gpd)))
		return -ERANGE;

	for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++) {
		u64 base = md1_tx_base(dma->dma, q);
		u64 start = md1_dma_pointer(pd, CLDMA_TX_BASE(q), CLDMA_TX_HIGH, q);
		u64 saved = md1_dma_pointer(ao, CLDMA_TX_SAVED(q), CLDMA_TX_SAVED_HIGH, q);

		if (p->tx[q].count)
			return -EBUSY;
		for (unsigned int i = 0; i < CLDMA_TX_COUNT; i++)
			if (READ_ONCE(md1_tx_gpd(dma, q, i)->flags) & CLDMA_HWO)
				return -EBUSY;
		next[q] = base + p->tx[q].head * sizeof(struct cldma_gpd);
		if (saved && saved != next[q])
			return -ESTALE;
		if (lost ? start != 0 : start < base ||
		    start >= md1_tx_base(dma->dma, q + 1) ||
		    !IS_ALIGNED(start - base, sizeof(struct cldma_gpd)))
			return -ESTALE;
		if (!lost && md->wwan->tx_started &&
		    md1_dma_pointer(pd, CLDMA_TX_CURRENT(q), CLDMA_TX_CURRENT_HIGH, q) != next[q])
			return -ESTALE;
	}
	return 0;
}

static void md1_resume_rx(struct mt6763_md1 *md)
{
	void __iomem *pd = md->engine.pd;

	/*
	 * SO_STATUS in the always-on bank can still say active after PD
	 * context loss. Continue at the retained cursor even in that case.
	 * Starting the queue again would replay completed descriptors.
	 */
	writel(BIT(0), pd + CLDMA_RX_RESUME);
	readl(pd + CLDMA_RX_RESUME);
}

static int md1_retained_dma(struct mt6763_md1 *md, bool resume)
{
	struct md1_packets *p = &md->wwan->packets;
	struct md1_cldma *dma = md->live_rx;
	void __iomem *ao = md->engine.ao;
	void __iomem *pd = md->engine.pd;
	dma_addr_t next[CLDMA_TX_RINGS];
	bool lost = resume && !readl(pd + CLDMA_TX_BASE(0));
	u32 high = 0;
	int ret;

	ret = md1_check_cursors(md, next, lost);
	if (ret)
		return ret;
	if (!resume) {
		if (!(readl(ao + CLDMA_RX_ACTIVE) & BIT(0)) ||
		    completion_done(&md->engine.event))
			return -EBUSY;
		for (unsigned int i = 0; i < CLDMA_RX_COUNT; i++)
			if (!(READ_ONCE(dma->descriptors[i].flags) & CLDMA_HWO))
				return -EBUSY;
		md->standby.tx_8g = readl(pd + CLDMA_TX_CONFIG) & CLDMA_TX_8G;
		return 0;
	}

	/* A sleeping PD bank may lose all TX starts. Restore only verified
	 * empty cursors, without reinitializing the AO receive queue.
	 */
	if (lost) {
		u32 config = readl(pd + CLDMA_TX_CONFIG);

		/* Preserve the running modem's addressing mode across PD loss. */
		if (md->standby.tx_8g && !(config & CLDMA_TX_8G)) {
			writel(config | CLDMA_TX_8G, pd + CLDMA_TX_CONFIG);
			if (!(readl(pd + CLDMA_TX_CONFIG) & CLDMA_TX_8G))
				return -EIO;
			md->standby.tx_cfg_restored++;
		}
		if (!md->standby.rx_resumed)
			md1_resume_rx(md);
		for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++) {
			high |= upper_32_bits(next[q]) << (4 * q);
			writel(lower_32_bits(next[q]), pd + CLDMA_TX_BASE(q));
			writel(lower_32_bits(next[q]), ao + CLDMA_TX_BACKUP(q));
		}
		writel(high, pd + CLDMA_TX_HIGH);
		writel(high, ao + CLDMA_TX_BACKUP_HIGH);
		for (unsigned int q = 0; q < CLDMA_TX_RINGS; q++)
			if (md1_dma_pointer(pd, CLDMA_TX_BASE(q), CLDMA_TX_HIGH, q) != next[q] ||
			    md1_dma_pointer(ao, CLDMA_TX_BACKUP(q),
					    CLDMA_TX_BACKUP_HIGH, q) != next[q])
				return -EIO;
		md->wwan->tx_started = false;
		md->standby.restored++;
	}

	/* An RX completion may have raced the power transition. Let the
	 * ordinary service path drain it once, including a full RX queue.
	 */
	disable_irq(md->engine.irq);
	if (!completion_done(&md->engine.event)) {
		if (!(READ_ONCE(dma->descriptors[p->rx].flags) & CLDMA_HWO) ||
		    !(readl(ao + CLDMA_RX_ACTIVE) & BIT(0))) {
			md1_dma_mask(&md->engine);
			md->engine.tx_event = 0;
			md->engine.stats.rx |= CLDMA_RX_DONE;
			complete(&md->engine.event);
		} else {
			md1_dma_unmask(&md->engine);
		}
	}
	enable_irq(md->engine.irq);
	return 0;
}

static bool md1_pause_link(struct net_device *dev, bool pause)
{
	struct md1_link *link;

	if (!dev)
		return true;
	link = netdev_priv(dev);
	if (pause) {
		netif_device_detach(dev);
		netif_tx_disable(dev);
	} else {
		netif_device_attach(dev);
	}
	return skb_queue_empty(&link->data);
}

static bool md1_pause_submissions(struct mt6763_md1 *md, bool pause)
{
	struct md1_wwan *radio = md->wwan;
	struct md1_speech *sp = &md->speech;
	struct md1_ims *ims = &md->ims;
	bool idle;

	scoped_guard(spinlock_bh, &radio->commands.lock) {
		radio->paused = pause;
		idle = !radio->commands.qlen;
	}
	scoped_guard(mutex, &sp->lock) {
		sp->paused = pause;
		idle &= !sp->active && !sp->pending && !sp->expected;
	}
	scoped_guard(mutex, &ims->lock) {
		struct md1_imsm *m = &ims->imsm;

		ims->paused = pause;
		idle &= !ims->queued && (!ims->sent || ims->consumed) &&
			m->query != IMSM_QUEUED && m->query != IMSM_PENDING &&
			m->activation != IMSM_ACT_QUEUED && m->activation != IMSM_ACT_WAIT &&
			m->activation != IMSM_ABORT_WAIT;
	}
	idle &= md1_pause_link(radio->net, pause);
	idle &= md1_pause_link(radio->ims, pause);
	return idle;
}

/* MT6293 CCCI IPC, AP_MOD_CCCIIPC to MD_MOD_IPCORE. The ILM carries
 * presence flags, never pointers. The local parameter is 12 bytes,
 * including the two zero bytes and its little-endian length.
 */
#define MD1_IPC_TX		36
#define MD1_IPC_AP_CCCI		0x80000005
#define MD1_IPC_MD_IPCORE	8
#define MD1_IPC_AP_STATUS_IND	0x80000073

static int md1_ap_status(struct mt6763_md1 *md, struct ccci_ring *ring, bool sleep)
{
	struct md1_session *s = md->session;
	__le32 frame[13] = {
		0, cpu_to_le32(sizeof(frame)),
		cpu_to_le32(BIT(31) | (s->tx_seq[MD1_IPC_TX] << 16) | MD1_IPC_TX),
		cpu_to_le32(MD1_IPC_MD_IPCORE),
		cpu_to_le32(MD1_IPC_AP_CCCI), cpu_to_le32(MD1_IPC_MD_IPCORE),
		0, cpu_to_le32(MD1_IPC_AP_STATUS_IND), cpu_to_le32(1), 0,
		cpu_to_le32(12 << 16), cpu_to_le32(!sleep), cpu_to_le32(sleep),
	};
	int ret;

	/* RUN refreshes its ordinary deadline after unpark. Bound publication
	 * and consumption together well inside the PM notifier's timeout.
	 */
	s->deadline = jiffies + msecs_to_jiffies(100);
	ret = md1_session_publish(md, ring, 1, frame, sizeof(frame));
	if (ret)
		return ret;
	ret = md1_wait_consumer(md, &ring->tx);
	if (ret)
		return ret;
	if (sleep)
		md->standby.ap_sleep++;
	else
		md->standby.ap_awake++;
	return 0;
}

static bool md1_rings_idle(struct ccci_ring *rings)
{
	u32 rd, wr;

	for (unsigned int q = 0; q < CCCI_RING_COUNT; q++) {
		if ((rings[q].rx.size && ccci_fifo_used(&rings[q].rx, &rd, &wr)) ||
		    (rings[q].tx.size && ccci_fifo_used(&rings[q].tx, &rd, &wr)))
			return false;
	}
	return true;
}

static int md1_park_session(struct mt6763_md1 *md, struct ccci_ring *rings)
{
	struct md1_standby *st = &md->standby;
	bool indicated = false;
	int ret = -EBUSY;

	if (atomic_cmpxchg(&st->state, MD1_REQUESTED, MD1_PARKING) != MD1_REQUESTED)
		return 0;
	st->stage = 1;
	if (!md->wwan->managed || md->state != MD1_STATE_READY || md->fault ||
	    md->hs_stage != CCCI_HS_DONE || READ_ONCE(md->blocked))
		goto refuse;
	st->stage = 2;
	if (!md1_pause_submissions(md, true))
		goto reopen;

	st->stage = 3;
	ret = md1_retained_power(md);
	if (ret)
		goto reopen;
	st->stage = 4;
	ret = md1_retained_dma(md, false);
	if (ret)
		goto reopen;
	st->stage = 5;
	ret = -EAGAIN;
	if (!md1_rings_idle(rings) || atomic_read(&st->event))
		goto reopen;
	if (READ_ONCE(ap_status_ind)) {
		if (atomic_read(&st->state) != MD1_PARKING)
			goto reopen;
		ret = md1_ap_status(md, &rings[1], true);
		if (ret)
			goto fault;
		indicated = true;
		ret = -EAGAIN;
		if (!md1_rings_idle(rings) || atomic_read(&st->event))
			goto reopen;
	}

	st->stage = 6;
	st->rx_resumed = false;
	if (atomic_cmpxchg(&st->state, MD1_PARKING, MD1_PARKED) != MD1_PARKING)
		goto reopen;
	wake_up_all(&st->wait);
	/* A signal cannot let the fd owner drop mappings under a PM notifier.
	 * RUN holds only the session and control owner mutexes. Neither
	 * is taken by the retained PM path. The ordinary loop handles
	 * cancellation immediately after unpark.
	 */
	wait_event_state(st->wait, atomic_read(&st->state) != MD1_PARKED,
			 TASK_UNINTERRUPTIBLE | TASK_FREEZABLE_UNSAFE);
	st->stage = 7;
	ret = md1_retained_power(md);
	if (!ret) {
		st->stage = 8;
		ret = md1_retained_dma(md, true);
	}
	if (ret)
		goto fault;
	if (indicated) {
		st->stage = 9;
		ret = md1_ap_status(md, &rings[1], false);
		if (ret)
			goto fault;
	}
	md1_pause_submissions(md, false);
	st->resumes++;
	if (!READ_ONCE(st->error))
		st->stage = 0;
	atomic_set_release(&st->state, MD1_RUNNING);
	wake_up_all(&st->wait);
	return 0;

reopen:
	/* An IRQ or notifier timeout can cancel entry after the sleep
	 * indication. Balance that message even if the option changed.
	 */
	if (indicated) {
		int err = md1_ap_status(md, &rings[1], false);

		if (err) {
			ret = err;
			goto fault;
		}
	}
	md1_pause_submissions(md, false);
refuse:
	st->park_error = ret;
	ret = 0;
	goto finish;

fault:
	/* A failed doorbell can leave a published frame. Let RUN tear down
	 * the session with submissions closed instead of retrying it.
	 */
	st->faults++;
	st->park_error = ret;
finish:
	if (atomic_cmpxchg(&st->state, MD1_PARKING, MD1_REFUSED) != MD1_PARKING) {
		/* Preserve the notifier's cancellation reason unless RUN failed. */
		if (ret)
			WRITE_ONCE(st->error, ret);
		atomic_set_release(&st->state, MD1_RUNNING);
	}
	wake_up_all(&st->wait);
	return ret;
}

#define MD1_WAKE_SOURCES	5

static int md1_enable_wake(struct mt6763_md1 *md, unsigned int index, bool on)
{
	int ret;

	switch (index) {
	case 0:
		if (on && device_can_wakeup(md->pd))
			return -EBUSY;
		ret = device_init_wakeup(md->pd, on);
		if (on && ret)
			device_set_wakeup_capable(md->pd, false);
		return ret;
	case 1:
	case 2:
		return mtk_ccif_set_wake(md->channels[index == 1 ? 0 : 16].chan, on);
	case 3:
		return irq_set_irq_wake(md->engine.irq, on);
	case 4:
		return irq_set_irq_wake(md->wdt_irq, on);
	default:
		return -EINVAL;
	}
}

static void md1_unpark(struct mt6763_md1 *md)
{
	struct md1_standby *st = &md->standby;

	while (st->armed)
		WARN_ON_ONCE(md1_enable_wake(md, --st->armed, false));
	/* Cancel a late park atomically with the worker's acknowledgment. */
	atomic_cmpxchg(&st->state, MD1_REQUESTED, MD1_RUNNING);
	if (atomic_cmpxchg(&st->state, MD1_PARKING, MD1_RESUMING) == MD1_PARKING ||
	    atomic_cmpxchg(&st->state, MD1_PARKED, MD1_RESUMING) == MD1_PARKED) {
		wake_up_all(&st->wait);
		if (!wait_event_timeout(st->wait, atomic_read(&st->state) == MD1_RUNNING, HZ))
			WRITE_ONCE(st->error, -ETIMEDOUT);
	} else {
		atomic_cmpxchg(&st->state, MD1_REFUSED, MD1_RUNNING);
	}
}

static bool md1_park_decided(struct md1_standby *st)
{
	int state = atomic_read(&st->state);

	return state == MD1_PARKED || state == MD1_REFUSED;
}

static int md1_prepare_standby(struct mt6763_md1 *md)
{
	struct md1_standby *st = &md->standby;
	int ret = -EBUSY;

	atomic_set(&st->event, 0);
	st->stage = 0;
	if (atomic_cmpxchg(&st->state, MD1_RUNNING, MD1_REQUESTED) != MD1_RUNNING)
		return NOTIFY_BAD;
	if (mutex_trylock(&md->lock)) {
		int state = atomic_read_acquire(&st->state);

		/* RUN could have refused and powered off before we got the lock. */
		if (state == MD1_REFUSED)
			ret = st->park_error;
		else if (state == MD1_REQUESTED && !md->fault && md1_idle(md) && md1_gated(md))
			ret = 0;
		mutex_unlock(&md->lock);
		if (ret)
			goto abort;
	} else {
		if (!wait_event_timeout(st->wait, md1_park_decided(st), HZ)) {
			ret = -ETIMEDOUT;
			goto abort;
		}
		if (atomic_read_acquire(&st->state) != MD1_PARKED) {
			ret = st->park_error;
			goto abort;
		}
		for (; st->armed < MD1_WAKE_SOURCES; st->armed++) {
			st->stage = 10 + st->armed;
			ret = md1_enable_wake(md, st->armed, true);
			if (ret)
				goto abort;
		}
		if (atomic_read(&st->event) || READ_ONCE(md->blocked) ||
		    !device_may_wakeup(md->pd) || atomic_read(&md->wdt_count) ||
		    completion_done(&md->engine.event)) {
			ret = -EAGAIN;
			goto abort;
		}
		st->entries++;
	}
	st->stage = 0;
	st->error = 0;
	md1_pm_snapshot(&md->telemetry, true);
	return NOTIFY_OK;

abort:
	WRITE_ONCE(st->error, ret);
	st->refused++;
	md1_unpark(md);
	return NOTIFY_BAD;
}

/* The freezer resets the PM wakeup counter after the prepare notifier.
 * Catch a doorbell from that interval even without a userspace handshake.
 * By noirq, wake IRQs are latched by the PM core until device resume.
 */
static int md1_suspend_noirq(struct device *dev)
{
	struct mt6763_md1 *md = dev_get_drvdata(dev);
	struct md1_standby *st = &md->standby;

	if (!retain_session || atomic_read(&st->state) != MD1_PARKED)
		return 0;
	if (!device_may_wakeup(md->pd) || !device_awake_path(md->pd) ||
	    atomic_read(&st->event) || READ_ONCE(md->blocked)) {
		st->refused++;
		st->error = -EAGAIN;
		return -EAGAIN;
	}
	return 0;
}

/*
 * On an incoming packet the modem repeats its peer wake every few ms
 * until RX can run. Waiting until PM_POST_SUSPEND leaves it retrying
 * through the entire device resume. Limit the early kick to verified PD
 * loss on a real firmware wake. Otherwise leave recovery to the owner,
 * which always rechecks power, policy and the queues before unpark.
 */
static int md1_resume_noirq(struct device *dev)
{
	struct mt6763_md1 *md = dev_get_drvdata(dev);
	struct md1_standby *st = &md->standby;
	dma_addr_t next[CLDMA_TX_RINGS];
	bool pending;

	if (!retain_session || atomic_read_acquire(&st->state) != MD1_PARKED ||
	    st->armed != MD1_WAKE_SOURCES || st->rx_resumed ||
	    pm_suspend_target_state != PM_SUSPEND_MEM || !pm_suspend_via_firmware() ||
	    !pm_resume_via_firmware())
		return 0;
	if (READ_ONCE(md->blocked) || md->fault || READ_ONCE(md->peer_conflict) ||
	    atomic_read(&md->wdt_count) || completion_done(&md->engine.event) ||
	    irq_get_irqchip_state(md->wdt_irq, IRQCHIP_STATE_PENDING, &pending) || pending ||
	    md1_retained_access(md) || readl(md->engine.pd + CLDMA_TX_BASE(0)) ||
	    md1_check_cursors(md, next, true))
		return 0;

	md1_resume_rx(md);
	st->rx_resumed = true;
	st->early_rx++;
	return 0;
}

static const struct dev_pm_ops md1_pm_ops = {
	.suspend_noirq = md1_suspend_noirq,
	.resume_noirq = md1_resume_noirq,
};

static int md1_standby_show(struct seq_file *s, void *unused)
{
	struct mt6763_md1 *md = s->private;
	struct md1_standby *st = &md->standby;

	seq_printf(s, "enabled=%u state=%d armed=%u entries=%u resumes=%u refused=%u restored=%u faults=%u error=%d\n",
		   retain_session, atomic_read(&st->state), READ_ONCE(st->armed),
		   READ_ONCE(st->entries), READ_ONCE(st->resumes), READ_ONCE(st->refused),
		   READ_ONCE(st->restored), READ_ONCE(st->faults), READ_ONCE(st->error));
	seq_printf(s, "stage=%u ccif=%d cldma=%d wdt=%d early_rx=%u\n",
		   READ_ONCE(st->stage), atomic_read(&st->ccif), atomic_read(&st->cldma),
		   atomic_read(&st->wdt), READ_ONCE(st->early_rx));
	seq_printf(s, "tx_8g=%u tx_cfg_restored=%u tx_kicks=%u\n",
		   READ_ONCE(st->tx_8g), READ_ONCE(st->tx_cfg_restored), READ_ONCE(st->tx_kicks));
	seq_printf(s, "ap_status=%u ap_sleep=%u ap_awake=%u\n", READ_ONCE(ap_status_ind),
		   READ_ONCE(st->ap_sleep), READ_ONCE(st->ap_awake));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(md1_standby);

#endif
