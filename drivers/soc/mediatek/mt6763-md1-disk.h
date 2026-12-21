/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_DISK_H
#define __MT6763_MD1_DISK_H

#define MD1_FS_DISK_INFO	0x100e
#define MD1_DISK_REQUEST	44
#define MD1_DISK_REPLY		120
#define MD1_DISK_MAX_BLOCKS	16384

/*
 * The first MD1 GETDISKINFO always describes the nvdata volume. The
 * stock service ignores both arguments and reports the statfs block
 * size and count. The caller supplies the count of 4 KiB blocks.
 */
static int md1_disk_info(const __le32 *in, size_t bytes, u32 blocks, __le32 *out)
{
	__le32 *info;
	u32 channel;

	if (!in || !out || !blocks || blocks > MD1_DISK_MAX_BLOCKS)
		return -EINVAL;
	if (bytes != MD1_DISK_REQUEST || in[0] || le32_to_cpu(in[1]) != bytes)
		return -EPROTO;
	channel = le32_to_cpu(in[2]);
	if ((channel & ~BIT(31)) != 14 || le32_to_cpu(in[3]) > 4)
		return -EPROTO;
	if (le32_to_cpu(in[4]) != MD1_FS_DISK_INFO)
		return -EOPNOTSUPP;
	if (le32_to_cpu(in[5]) != 2 || le32_to_cpu(in[6]) != 8 || le32_to_cpu(in[9]) != 4)
		return -EPROTO;

	/* First TX on channel 15. Echo only the validated request slot. */
	memset(out, 0, MD1_DISK_REPLY);
	out[1] = cpu_to_le32(MD1_DISK_REPLY);
	out[2] = cpu_to_le32(BIT(31) | 15);
	out[3] = in[3];
	out[4] = cpu_to_le32(0xffff0000 | MD1_FS_DISK_INFO);
	out[5] = cpu_to_le32(2);
	out[6] = cpu_to_le32(4);
	out[8] = cpu_to_le32(84);
	info = out + 9;
	info[12] = cpu_to_le32(512);
	info[13] = cpu_to_le32(8);
	info[14] = cpu_to_le32(blocks);
	info[16] = cpu_to_le32(512);
	return MD1_DISK_REPLY;
}

#endif
