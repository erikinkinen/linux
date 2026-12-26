/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_TELEMETRY_H
#define __MT6763_MD1_TELEMETRY_H

#include <linux/spinlock.h>

/* Device lifetime, independent of the current request and queue allocation. */
struct md1_progress {
	u64 pm_seq;
	u64 generation;
	u64 hs1;
	u64 tx_submitted;
	u64 tx_reclaimed;
	u64 tx_cancelled;
	u64 rx_returned;
	u64 rx_reposted;
	u32 rx_outstanding;
	u32 state;
};

struct md1_telemetry {
	spinlock_t lock; /* Protect all rows without taking the session mutex. */
	u64 bind_ns;
	struct md1_progress live;
	struct md1_progress prepare;
	struct md1_progress post;
};

enum md1_progress_event {
	MD1_RELEASE,
	MD1_HS1_ACCEPTED,
	MD1_TX_SUBMITTED,
	MD1_TX_RECLAIMED,
	MD1_TX_CANCELLED,
	MD1_RX_POSTED,
	MD1_RX_RETURNED,
	MD1_RX_REPOSTED,
	MD1_RX_RETIRED,
};

/*
 * Only the worker observes ownership returning. Outstanding includes
 * completions it has not yet handled. Never sample DMA from debugfs.
 */
static inline void md1_account(struct md1_telemetry *t, enum md1_progress_event event)
{
	/* Synthetic queues have no telemetry. */
	if (!IS_ENABLED(CONFIG_DEBUG_FS) || !t)
		return;

	guard(spinlock)(&t->lock);
	switch (event) {
	case MD1_RELEASE:
		t->live.generation++;
		break;
	case MD1_HS1_ACCEPTED:
		t->live.hs1++;
		break;
	case MD1_TX_SUBMITTED:
		t->live.tx_submitted++;
		break;
	case MD1_TX_RECLAIMED:
		t->live.tx_reclaimed++;
		break;
	case MD1_TX_CANCELLED:
		t->live.tx_cancelled++;
		break;
	case MD1_RX_POSTED:
		t->live.rx_outstanding = CLDMA_RX_COUNT;
		break;
	case MD1_RX_RETURNED:
		t->live.rx_outstanding--;
		t->live.rx_returned++;
		break;
	case MD1_RX_REPOSTED:
		t->live.rx_outstanding++;
		t->live.rx_reposted++;
		break;
	case MD1_RX_RETIRED:
		t->live.rx_outstanding = 0;
		break;
	}
}

/* POST can follow an aborted suspend. Pair it only with an accepted PREPARE. */
static void md1_pm_snapshot(struct md1_telemetry *t, bool prepare)
{
	guard(spinlock)(&t->lock);
	if (prepare) {
		t->live.pm_seq++;
		t->prepare = t->live;
	} else if (t->prepare.pm_seq != t->post.pm_seq) {
		t->post = t->live;
	}
}

static void md1_progress_show(struct seq_file *s, const char *name, u64 bind_ns,
			      const struct md1_progress *p)
{
	seq_printf(s, "%s bind_ns=%llu pm_seq=%llu generation=%llu hs1=%llu state=%u",
		   name, bind_ns, p->pm_seq, p->generation, p->hs1, p->state);
	seq_printf(s, " rx_outstanding=%u rx_returned=%llu rx_reposted=%llu",
		   p->rx_outstanding, p->rx_returned, p->rx_reposted);
	seq_printf(s, " tx_outstanding=%llu tx_submitted=%llu tx_reclaimed=%llu tx_cancelled=%llu\n",
		   p->tx_submitted - p->tx_reclaimed - p->tx_cancelled,
		   p->tx_submitted, p->tx_reclaimed, p->tx_cancelled);
}

static int md1_telemetry_show(struct seq_file *s, void *unused)
{
	struct md1_telemetry *t = s->private;
	struct md1_progress live, prepare, post;

	scoped_guard(spinlock, &t->lock) {
		live = t->live;
		prepare = t->prepare;
		post = t->post;
	}

	md1_progress_show(s, "live", t->bind_ns, &live);
	md1_progress_show(s, "prepare", t->bind_ns, &prepare);
	md1_progress_show(s, "post", t->bind_ns, &post);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(md1_telemetry);

#endif
