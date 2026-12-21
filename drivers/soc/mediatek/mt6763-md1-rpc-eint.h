/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_RPC_EINT_H
#define __MT6763_MD1_RPC_EINT_H

#define MD1_RPC_EINT_REQUEST	68
#define MD1_RPC_EINT_REPLY	40
#define MD1_RPC_GET_EINT_ATTR	0x4005

/*
 * Yggdrasil's stock tree describes only the first SIM hot-plug interrupt.
 * The caller checks the board, RX ordering and boot state, then supplies a
 * private copy of a queue 1 request and room for ten little-endian words.
 */
static int md1_rpc_eint(const __le32 *in, size_t bytes, unsigned int seq, __le32 *out)
{
	static const char names[][sizeof("MD1_SIM1_HOT_PLUG_EINT")] = {
		"MD1_SIM1_HOT_PLUG_EINT",
		"MD1_SIM2_HOT_PLUG_EINT",
		"MD1_SIM3_HOT_PLUG_EINT",
		"MD1_SIM4_HOT_PLUG_EINT",
	};
	/* Number, debounce in ms, polarity, edge, socket, dedicated, source. */
	static const u32 sim1[] = { 0, 100, 1, 0, 0, 0, 1 };
	const char *name;
	u32 len, type, sim, status;

	if (!in || !out || bytes < 24 || bytes > 2048 || bytes % 4 || seq > 0x7fff)
		return -EPROTO;
	if (in[0] || le32_to_cpu(in[1]) != bytes || (le32_to_cpu(in[2]) & 0xffff) != 32 ||
	    le32_to_cpu(in[3]) > 2 || le32_to_cpu(in[4]) > 0xffff)
		return -EPROTO;
	if (le32_to_cpu(in[4]) != MD1_RPC_GET_EINT_ATTR)
		return -EOPNOTSUPP;

	/* The name occupies six words. Two length-prefixed scalars follow. */
	if (bytes != MD1_RPC_EINT_REQUEST || le32_to_cpu(in[5]) != 3 ||
	    le32_to_cpu(in[13]) != 4 || le32_to_cpu(in[15]) != 4)
		return -EPROTO;
	len = le32_to_cpu(in[6]);
	name = (const char *)&in[7];
	if ((len != sizeof(names[0]) - 1 && len != sizeof(names[0])) ||
	    (len == sizeof(names[0]) && name[len - 1]) || memchr(name, 0, sizeof(names[0]) - 1))
		return -EPROTO;
	for (sim = 0; sim < ARRAY_SIZE(names); sim++)
		if (!memcmp(name, names[sim], len))
			break;
	type = le32_to_cpu(in[16]);
	if (sim == ARRAY_SIZE(names) || type >= ARRAY_SIZE(sim1))
		return -EOPNOTSUPP;

	/* Stock returns ERR_SIM_HOT_PLUG_QUERY_STRING in both absent-slot fields. */
	status = sim ? -11 : 0;
	out[0] = 0;
	out[1] = cpu_to_le32(MD1_RPC_EINT_REPLY);
	out[2] = cpu_to_le32(BIT(31) | (seq << 16) | 33);
	out[3] = in[3];
	out[4] = cpu_to_le32(0xffff0000 | MD1_RPC_GET_EINT_ATTR);
	out[5] = cpu_to_le32(2);
	out[6] = cpu_to_le32(4);
	out[7] = cpu_to_le32(status);
	out[8] = cpu_to_le32(4);
	out[9] = cpu_to_le32(sim ? status : sim1[type]);
	return MD1_RPC_EINT_REPLY;
}

#endif
