/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_SESSION_H
#define __MT6763_MD1_SESSION_H

/* 16 bytes CCCI, a filesystem operation and up to 3456 payload bytes. */
#define MD1_FS_MAX	3476
#define MD1_FS_SLOTS	5
#define MD1_RPC_MAX	2048
#define MD1_SESSION_LIMIT	16384

struct md1_session {
	struct socket *socket;
	struct md1_wwan *wwan;
	unsigned long deadline;
	unsigned long ready;
	unsigned long next_poll;
	u8 matched;
	u32 serial;
	u16 tx_seq[69];
	u16 rx_seq[176];
	__le32 token;
	__le32 frame[MD1_FS_MAX / 4];
};

/* Never wait for a client or a ring indefinitely with the modem powered. */
static int md1_session_check(struct mt6763_md1 *md)
{
	int ret = md1_runtime_events(md);

	if (ret)
		return ret;
	if (READ_ONCE(md->blocked) || READ_ONCE(md->suspending))
		return -ERFKILL;
	if (signal_pending(current))
		return -EINTR;
	if (time_after_eq(jiffies, md->session->deadline))
		return -ETIMEDOUT;
	return 0;
}

static int md1_session_publish(struct mt6763_md1 *md, struct ccci_ring *ring, u32 q,
			       __le32 *frame, u32 bytes)
{
	struct md1_session *s = md->session;
	u32 channel = le32_to_cpu(frame[2]) & 0xffff;
	int ret;

	if (channel >= ARRAY_SIZE(s->tx_seq))
		return -EPROTO;
	/* FS and RPC tasks become preemptible after HS2. */
	if (md->hs_stage == CCCI_HS_DONE && (channel == 15 || channel == 33))
		frame[2] &= cpu_to_le32(~BIT(31));

	do {
		ret = md1_session_check(md);
		if (ret)
			return ret;
		ret = ccci_fifo_push(&ring->tx, (const u8 *)frame, bytes);
		if (ret == -ENOSPC)
			usleep_range(100, 200);
	} while (ret == -ENOSPC);
	if (ret)
		return ret;

	/* Retry only the doorbell. The producer index is already visible. */
	do {
		ret = md1_session_check(md);
		if (ret)
			return ret;
		ret = mbox_send_message_sync(md->channels[q].chan, NULL);
		if (ret == -EBUSY)
			usleep_range(100, 200);
	} while (ret == -EBUSY);
	if (!ret)
		s->tx_seq[channel] = (s->tx_seq[channel] + 1) & 0x7fff;
	return ret;
}

/*
 * Native service datagrams carry a little-endian transaction number.
 * The request includes the validated CCCI frame. Replies contain the
 * number, a disposition and the operation with its result arguments.
 * The kernel owns channels, sequence, slot, framing and ring indices.
 */
static int md1_send_request(struct mt6763_md1 *md, int bytes)
{
	struct md1_session *s = md->session;
	struct msghdr msg = { .msg_flags = MSG_DONTWAIT | MSG_NOSIGNAL };
	struct kvec vec[] = {
		{ .iov_base = &s->token, .iov_len = sizeof(s->token) },
		{ .iov_base = s->frame, .iov_len = bytes },
	};
	int ret;

	s->token = cpu_to_le32(++s->serial);
	bytes += sizeof(s->token);
	ret = kernel_sendmsg(s->socket, &msg, vec, ARRAY_SIZE(vec), bytes);
	if (ret < 0)
		return ret;
	return ret == bytes ? 0 : -EIO;
}

static int md1_get_response(struct mt6763_md1 *md)
{
	struct md1_session *s = md->session;
	int ret;

	for (;;) {
		struct msghdr msg = {};
		struct kvec vec = {
			.iov_base = s->frame + 2,
			.iov_len = sizeof(s->frame) - 8,
		};

		ret = md1_session_check(md);
		if (ret)
			return ret;
		ret = kernel_recvmsg(s->socket, &msg, &vec, 1, vec.iov_len, MSG_DONTWAIT);
		if (ret != -EAGAIN) {
			if (ret <= 0)
				return ret ?: -EPIPE;
			if (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC))
				return -EMSGSIZE;
			if (ret < 8 || s->frame[2] != s->token)
				return -EPROTO;
			return ret;
		}
		usleep_range(100, 200);
	}
}

/*
 * The MT6293 assigns a fresh CCMNI number on each activation. The single
 * Linux interface follows only normal data mappings while it is down.
 * A running interface must never be rebound to another PDN.
 */
static int md1_map_uplink(struct mt6763_md1 *md, struct ccci_ring *ring, int bytes)
{
	struct md1_session *s = md->session;
	struct md1_wwan *radio = md->wwan;
	__le32 *buf = s->frame;
	int status = -2; /* FS_PARAM_ERROR */

	if (!radio || !radio->port || md->hs_stage != CCCI_HS_DONE)
		return -EOPNOTSUPP;
	if (bytes != 36 || md->rpc_args != 1 || md->rpc_length != 8)
		return -EPROTO;

	md->lhif_interface = le32_to_cpu(buf[7]);
	md->lhif_queue = le32_to_cpu(buf[8]);
	md->lhif_requests++;
	/* Stock LHIF 2 is CLDMA TX0. LHIF 3 is the separate IMS queue. */
	if (md->lhif_interface < 21 && md->lhif_queue == 2) {
		rtnl_lock();
		if (!netif_running(radio->net) || radio->interface == md->lhif_interface) {
			WRITE_ONCE(radio->interface, md->lhif_interface);
			status = 0;
		}
		rtnl_unlock();
	}

	buf[1] = cpu_to_le32(40);
	buf[2] = cpu_to_le32(BIT(31) | (s->tx_seq[33] << 16) | 33);
	buf[4] = cpu_to_le32(0xffff400d);
	buf[5] = cpu_to_le32(2);
	buf[6] = cpu_to_le32(4);
	buf[7] = cpu_to_le32(status);
	buf[8] = cpu_to_le32(4);
	buf[9] = cpu_to_le32(status);
	return md1_session_publish(md, ring, 1, buf, 40);
}

/* Only the fixed, non-secure MT6293 board queries can reach the peer. */
static int md1_board_query(struct mt6763_md1 *md, struct ccci_ring *ring, int bytes)
{
	struct md1_session *s = md->session;
	__le32 *buf = s->frame;
	u32 slot = md->rpc_slot;
	u32 op = md->rpc_op;
	int ret;

	if (buf[0] || bytes != le32_to_cpu(buf[1]) || bytes % 4 || slot > 2 ||
	    md->rpc_args > 6 || md->rpc_length > bytes - 28)
		return -EPROTO;
	switch (op) {
	case 0x4002: /* GPIO number */
	case 0x4003: /* ADC number */
	case 0x4004: /* EMI clock */
	case 0x4008: /* RF clock buffers */
	case 0x4009: /* GPIO and ADC */
	case 0x400e: /* board attributes */
	case 0x400f: /* AP property */
		break;
	case 0x400d: /* LHIF queue mapping */
		return md1_map_uplink(md, ring, bytes);
	default:
		return -EOPNOTSUPP;
	}

	ret = md1_send_request(md, bytes);
	if (ret)
		return ret;
	ret = md1_get_response(md);
	if (ret < 0)
		return ret;
	if (ret == 8 && le32_to_cpu(buf[3]) == 3)
		return -EOPNOTSUPP;
	if (ret < 20 || ret > MD1_RPC_MAX - 8 || ret % 4 || buf[3] ||
	    le32_to_cpu(buf[4]) != (op | 0xffff0000) || le32_to_cpu(buf[5]) > 6)
		return -EPROTO;

	buf[0] = 0;
	buf[1] = cpu_to_le32(ret + 8);
	buf[2] = cpu_to_le32(BIT(31) | (s->tx_seq[33] << 16) | 33);
	buf[3] = cpu_to_le32(slot);
	return md1_session_publish(md, ring, 1, buf, ret + 8);
}

/*
 * The peer owns the consumer cursor. A continuation has no separate
 * request to pace it. Wait for the previous fragment to leave the ring
 * before reusing the slot. Never use a peer cursor as an address here.
 */
static int md1_fragment_drain(struct mt6763_md1 *md, const struct ccci_fifo *tx)
{
	u32 end = readl(tx->ctrl + 4);
	int ret;

	if (end >= tx->size || !IS_ALIGNED(end, 8))
		return -EPROTO;
	while (readl(tx->ctrl) != end) {
		ret = md1_session_check(md);
		if (ret)
			return ret;
		usleep_range(100, 200);
	}
	/* Observe consumption before rechecking the AP producer index. */
	rmb();
	if (readl(tx->ctrl + 4) != end)
		return -EPROTO;
	md->drains++;
	return 0;
}

static int md1_filesystem(struct mt6763_md1 *md, struct ccci_ring *ring, int bytes)
{
	struct md1_session *s = md->session;
	__le32 *buf = s->frame;
	u32 op, slot, fragment;
	int ret;

	if (bytes < 20 || bytes != le32_to_cpu(buf[1]))
		return -EPROTO;
	fragment = le32_to_cpu(buf[0]);
	slot = le32_to_cpu(buf[3]);
	op = le32_to_cpu(buf[4]);
	md->fs_op = op;
	if ((fragment & ~BIT(31)) || slot >= MD1_FS_SLOTS || op < 0x1001 || op > 0x1025)
		return -EPROTO;
	ret = md1_send_request(md, bytes);
	if (ret)
		return ret;

	for (int i = 0; i < 32; i++) {
		u32 mode;

		ret = md1_get_response(md);
		if (ret < 0)
			return ret;
		mode = le32_to_cpu(buf[3]);
		/* Inject a local early exception without sending anything to MD1. */
		if (mode == 4 && ret == 8 && md->hs_stage == CCCI_WAIT_HS2)
			return -ECONNABORTED;
		if (mode == 3 && ret == 8)
			return -EOPNOTSUPP;
		if (fragment)
			return mode == 1 && ret == 8 ? 0 : -EPROTO;
		if ((mode != 0 && mode != 2) || ret < 16 || ret % 4 ||
		    le32_to_cpu(buf[4]) != (op | 0xffff0000))
			return -EPROTO;

		buf[0] = cpu_to_le32(mode ? BIT(31) : 0);
		buf[1] = cpu_to_le32(ret + 8);
		buf[2] = cpu_to_le32(BIT(31) | (s->tx_seq[15] << 16) | 15);
		buf[3] = cpu_to_le32(slot);
		ret = md1_session_publish(md, ring, 4, buf, ret + 8);
		if (ret)
			return ret;
		md->fs_replies++;
		if (!mode)
			return 0;
		ret = md1_fragment_drain(md, &ring->tx);
		if (ret)
			return ret;
	}
	return -ELOOP;
}

/* Stock character ports without a native client or handled by IMS below. */
static bool md1_unclaimed_port(u32 q, u32 channel)
{
	switch (q) {
	case 0:
		return channel == 4; /* PCM notification */
	case 1:
		return channel == 6 || channel == 34 || channel == 38 ||
		       channel == 60 || channel == 94 || channel == 167 ||
		       channel == 169 || channel == 171 || channel == 173 || channel == 175;
	case 2:
		return channel == 42; /* diagnostic log */
	case 3:
		return channel == 165;
	case 6:
		return channel == 53 || channel == 55 || channel == 57 ||
		       channel == 59 || channel == 102;
	default:
		return false;
	}
}

/*
 * The stock status poller depends on a running modem logger. Instead
 * check the command port with a fixed, parameterless attention command.
 * No general command interface or serial data is exposed to userspace.
 */
static int md1_attention(struct mt6763_md1 *md, struct ccci_ring *ring)
{
	struct md1_session *s = md->session;
	__le32 frame[] = {
		0, cpu_to_le32(CCCI_HEADER_SIZE + 3),
		cpu_to_le32(BIT(31) | (s->tx_seq[12] << 16) | 12), 0, 0,
	};
	int ret;

	if (md->polls != md->responses)
		return -ETIMEDOUT;
	memcpy(&frame[4], "AT\r", 3);
	ret = md1_session_publish(md, ring, 5, frame, CCCI_HEADER_SIZE + 3);
	if (!ret) {
		s->matched = 0;
		md->polls++;
		s->next_poll = jiffies + msecs_to_jiffies(15000);
	}
	return ret;
}

static int md1_attention_reply(struct mt6763_md1 *md, int bytes)
{
	static const u8 ok[] = "\r\nOK\r\n";
	struct md1_session *s = md->session;
	const u8 *data = (const u8 *)s->frame;

	if (s->frame[0] || le32_to_cpu(s->frame[1]) != bytes || bytes <= CCCI_HEADER_SIZE)
		return -EPROTO;

	/* Match a complete line across frames. Never log the serial stream. */
	if (md->polls > md->responses) {
		for (int i = CCCI_HEADER_SIZE; i < bytes; i++) {
			if (data[i] == ok[s->matched])
				s->matched++;
			else
				s->matched = data[i] == ok[0];
			if (s->matched == sizeof(ok) - 1) {
				md->responses++;
				s->matched = 0;
				return 0;
			}
		}
	}
	md->unclaimed++;
	return 0;
}

static int md1_command_send(struct mt6763_md1 *md, struct ccci_ring *ring)
{
	struct md1_session *s = md->session;
	struct md1_wwan *radio = md->wwan;
	struct sk_buff *skb;
	int ret;

	skb = skb_dequeue(&radio->commands);
	if (!skb)
		return 0;
	wwan_port_txon(radio->port);
	s->frame[0] = 0;
	s->frame[1] = cpu_to_le32(CCCI_HEADER_SIZE + skb->len);
	s->frame[2] = cpu_to_le32(BIT(31) | (s->tx_seq[12] << 16) | 12);
	s->frame[3] = 0;
	ret = skb_copy_bits(skb, 0, s->frame + 4, skb->len);
	if (!ret)
		ret = md1_session_publish(md, ring, 5, s->frame, CCCI_HEADER_SIZE + skb->len);
	consume_skb(skb);
	return ret;
}

static int md1_native_dispatch(struct mt6763_md1 *md, struct ccci_ring *ring, u32 q, int bytes)
{
	struct md1_session *s = md->session;
	__le32 *buf = s->frame;
	u32 channel = le32_to_cpu(buf[2]);
	u32 seq = (channel >> 16) & 0x7fff;
	u32 rx = channel & 0xffff;
	int ret;

	md->rx_queue = q;
	md->rx_channel = rx;
	md->rx_length = bytes;
	if (rx >= ARRAY_SIZE(s->rx_seq))
		return -EOPNOTSUPP;
	if ((channel & BIT(31)) && s->rx_seq[rx] && seq != ((s->rx_seq[rx] + 1) & 0x7fff)) {
		/*
		 * Several modem tasks share IPC RX. A change of radio mode
		 * can skip sequence numbers even on the first frame after
		 * boot. Discard a well-formed gap on the unclaimed port
		 * and use its sequence only for the next IPC RX check.
		 */
		if (!md->wwan || md->hs_stage != CCCI_HS_DONE || q != 1 || rx != 34 ||
		    !md1_unclaimed_port(q, rx) || le32_to_cpu(buf[0]) == U32_MAX ||
		    bytes <= CCCI_HEADER_SIZE || le32_to_cpu(buf[1]) != bytes)
			return -EPROTO;
		if (s->rx_seq[rx] == U16_MAX)
			md->ipc_initial_seq_drops++;
		s->rx_seq[rx] = seq;
		md->ipc_seq_drops++;
		return 0;
	}
	s->rx_seq[rx] = seq;
	if (q == 4 && rx == 14)
		return md1_filesystem(md, ring, bytes);
	if (q == 1 && rx == 32 && bytes >= 28 && bytes <= MD1_RPC_MAX) {
		__le32 out[MD1_RPC_EINT_REPLY / sizeof(__le32)];

		md->rpc_op = le32_to_cpu(buf[4]);
		md->rpc_args = le32_to_cpu(buf[5]);
		md->rpc_length = le32_to_cpu(buf[6]);
		md->rpc_slot = le32_to_cpu(buf[3]);
		md->rpc_seq = seq;
		ret = md1_rpc_eint(buf, bytes, s->tx_seq[33], out);
		if (ret == -EOPNOTSUPP)
			ret = md1_board_query(md, ring, bytes);
		else if (ret >= 0)
			ret = md1_session_publish(md, ring, 1, out, ret);
		if (!ret)
			md->rpc_replies++;
		return ret;
	}
	if (md->hs_stage == CCCI_HS_DONE && q == 5 && rx == 10) {
		if (md->wwan)
			return md1_port_rx(md->wwan, buf, bytes);
		return md1_attention_reply(md, bytes);
	}
	if (md->hs_stage == CCCI_HS_DONE && md1_unclaimed_port(q, rx)) {
		if (le32_to_cpu(buf[0]) == U32_MAX ? bytes != CCCI_HEADER_SIZE :
		    le32_to_cpu(buf[1]) != bytes)
			return -EPROTO;
		md->unclaimed++;
		return 0;
	}
	if (!q && rx == 2) {
		if (bytes != CCCI_HEADER_SIZE || le32_to_cpu(buf[0]) != U32_MAX)
			return -EPROTO;
		/* No response for the stock system indications. */
		switch (le32_to_cpu(buf[1])) {
		case 0x102: /* TX power */
		case 0x103: /* RF temperature */
		case 0x104: /* 3G RF temperature */
		case 0x107: /* SIM type */
		case 0x1000: /* deprecated watchdog monitor */
			return 0;
		default:
			return -EOPNOTSUPP;
		}
	}
	if (!q && !rx) {
		enum ccci_handshake state = md->hs_stage;
		struct ccci_query control = {};
		u32 hold_ms;

		if (bytes != CCCI_HEADER_SIZE)
			return -EPROTO;
		/* Never mistake an early crash or version error for HS2. */
		switch (le32_to_cpu(buf[1])) {
		case 4: /* MD_EX */
		case 5: /* CCCI_DRV_VER_ERROR */
		case 6: /* MD_EX_REC_OK */
		case 8: /* MD_EX_PASS */
			return -ECONNABORTED;
		}
		memcpy(&control, buf, CCCI_HEADER_SIZE);
		ret = ccci_hs2(&state, &control, bytes);
		if (ret)
			return ret;
		md->hs_stage = state;
		md->frames++;
		md1_transition(md, MD1_STATE_READY);
		s->ready = jiffies;
		/* Return the real HS2 to the supervisor and bound the ready interval. */
		ret = md1_send_request(md, bytes);
		if (ret)
			return ret;
		ret = md1_get_response(md);
		if (ret < 0)
			return ret;
		hold_ms = le32_to_cpu(buf[3]);
		if (md->wwan) {
			if (ret != 8 || hold_ms)
				return -EPROTO;
			return md1_wwan_attach(md);
		}
		if (ret != 8 || hold_ms < 1000 || hold_ms > 60000)
			return -EPROTO;
		s->deadline = s->ready + msecs_to_jiffies(hold_ms);
		/* Give the post-HS2 calibration reads time to run before polling. */
		s->next_poll = s->ready + msecs_to_jiffies(hold_ms >= 6000 ? 3000 : 500);
		return 0;
	}
	return -EOPNOTSUPP;
}

static int md1_native_loop(struct mt6763_md1 *md, struct ccci_ring *rings)
{
	struct md1_session *s = md->session;
	int ret;

	if (!of_machine_is_compatible("volla,yggdrasil") || !md->released || !md->rx_enabled ||
	    md->hs_stage != CCCI_WAIT_HS2 || !md->board_rpc || md->disk_blocks)
		return -EACCES;
	memset(s->rx_seq, 0xff, sizeof(s->rx_seq));
	/* SRAM HS1 already consumed the first control sequence. */
	s->rx_seq[0] = 0;
	s->deadline = jiffies + msecs_to_jiffies(20000);
	for (;;) {
		bool work = false;

		if (md->wwan && md->wwan->port) {
			/* Bound individual operations while the supervisor owns the session. */
			if (READ_ONCE(s->socket->sk->sk_shutdown) & RCV_SHUTDOWN) {
				md->ready_ms = jiffies_to_msecs(jiffies - s->ready);
				return 0;
			}
			s->deadline = jiffies + msecs_to_jiffies(5000);
		}
		ret = md1_session_check(md);
		if (ret == -ETIMEDOUT && md->hs_stage == CCCI_HS_DONE &&
		    md->polls && md->responses == md->polls) {
			md->ready_ms = jiffies_to_msecs(jiffies - s->ready);
			return 0;
		}
		if (ret)
			return ret;
		for (int q = 0; q < CCCI_RING_COUNT; q++) {
			if (!(md->events & BIT(q)))
				continue;
			ret = ccci_fifo_pop(&rings[q].rx, (u8 *)s->frame, sizeof(s->frame));
			if (ret == -EAGAIN)
				continue;
			if (ret < 0)
				return ret;
			if (++md->received > MD1_SESSION_LIMIT && !md->wwan)
				return -ELOOP;
			work = true;
			ret = md1_native_dispatch(md, &rings[q], q, ret);
			if (ret)
				return ret;
		}
		if (md->wwan && md->wwan->port) {
			ret = md1_wwan_dma(md);
			if (ret)
				return ret;
			ret = md1_command_send(md, &rings[5]);
			if (ret)
				return ret;
			if (!work)
				usleep_range(500, 1000);
			continue;
		}
		if (md->hs_stage == CCCI_HS_DONE && time_after_eq(jiffies, s->next_poll)) {
			ret = md1_attention(md, &rings[5]);
			if (ret)
				return ret;
		}
		if (!work)
			usleep_range(100, 200);
	}
}

#endif
