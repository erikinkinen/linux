// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6763 Little Kernel handoff for the 6293 modem */

#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>

#include "mt6763-ccci.h"
#include "mt6763-emi.h"

#define MD1_IMAGE		BIT(0)
#define MD1_MPU_AP		31
#define MD1_MPU_APC0		0x00ba8b68
#define MD1_MPU_APC1		0x00b6db40
#define MD1_MPU_COUNT		11
#define MD1_MPU_MASK		(GENMASK(16, 9) | GENMASK(22, 20))
#define MD1_MPU_FIRMWARE	20
#define MD1_MPU_CCB		21
#define MD1_MPU_SHARED		22

/* Bank 4 reserves the last of eight 32 MiB slots for cacheable data. */
#define MD1_BANK4_BASE		0x40000000
#define MD1_CCB_OFFSET		(7 * SZ_32M)

/* The LK tag directory and /chosen property are little endian, even in DT. */
struct ccci_lk_v2 {
	__le64 base;
	__le32 size;
	__le32 error;
	__le32 version;
	__le32 count;
	__le32 loaded;
	__le32 md_error[4];
} __packed;

struct ccci_tag {
	char name[64];
	__le32 offset;
	__le32 size;
	__le32 next;
} __packed;

struct ccci_mpu {
	__le32 start;
	__le32 end;
	__le32 region;
	__le32 apc[2];
	__le32 related;
} __packed;

enum ccci_boot_latch {
	CCCI_BOOT_UNKNOWN,
	CCCI_BOOT_CLEAN,
	CCCI_BOOT_PRESENT,
	CCCI_BOOT_SAMPLED,
	CCCI_BOOT_CLEARED,
};

enum ccci_entry {
	HEADER_COUNT,
	HEADER_TABLE,
	CHECK_HEADER,
	IMAGE_SIZE,
	SHARED_LAYOUT,
	CCB_INFO,
	MPU_COUNT,
	MPU_TABLE,
	CCB_OFFSET,
	PHY_CAPTURE,
	ENTRY_COUNT
};

static const struct {
	const char *name;
	size_t size;
	bool optional;
} ccci_entries[ENTRY_COUNT] = {
	[HEADER_COUNT] = { "hdr_count", 4 },
	[HEADER_TABLE] = { "hdr_tbl_inf", 24 },
	[CHECK_HEADER] = { "md1_chk", 512 },
	[IMAGE_SIZE] = { "md1img", 4 },
	[SHARED_LAYOUT] = { "smem_layout", 40 },
	[CCB_INFO] = { "ccb_info", 16 },
	[MPU_COUNT] = { "md_mpu_num", 4 },
	[MPU_TABLE] = { "md_mpu_inf", MD1_MPU_COUNT * sizeof(struct ccci_mpu) },
	/* The misspelling is part of the LK ABI. */
	[CCB_OFFSET] = { "md1_smem_cahce_offset", 4, true },
	[PHY_CAPTURE] = { "md1_phy_cap", 4, true },
};

struct ccci_handoff {
	struct dentry *debugfs;
	struct resource firmware;
	struct resource shared;
	struct resource ccb;
	u32 shared_md_addr;
	u32 ccb_md_addr;
	u32 image_size;
	u32 count;
	u32 lk_size;
	u32 boot_status;
	u32 boot_offset;
	u32 boot_high;
	enum ccci_boot_latch boot_latch;
	bool boot_acked;
	bool a9_banner;
	bool consumed;
	u32 regions;
	u32 lock_request;
	u32 lock_readback;
	struct ccci_mpu policy[MD1_MPU_COUNT];
};

static int ccci_get_region(struct device_node *np, const char *name,
			   struct resource *res)
{
	int index = of_property_match_string(np, "memory-region-names", name);
	int ret;

	if (index < 0)
		return index;

	struct device_node *mem __free(device_node) =
		of_parse_phandle(np, "memory-region", index);

	if (!mem || !of_property_read_bool(mem, "no-map") ||
	    of_property_read_bool(mem, "reusable"))
		return -EINVAL;

	ret = of_reserved_mem_region_to_resource(np, index, res);
	if (ret)
		return ret;

	if (res->start < SZ_1G || res->end > U32_MAX || res->end < res->start ||
	    !IS_ALIGNED(res->start, SZ_64K) || !IS_ALIGNED(resource_size(res), SZ_64K))
		return -EINVAL;

	return 0;
}

/* This LK version stores each payload between its header and the next tag. */
static int ccci_directory(const u8 *data, u32 size, u32 count, const u8 **entry)
{
	u32 pos = 0;

	for (u32 i = 0; i < count; i++) {
		const struct ccci_tag *tag;
		u32 start, len, next;

		if (size - pos < sizeof(*tag))
			return -EINVAL;

		tag = (const struct ccci_tag *)(data + pos);
		start = le32_to_cpu(tag->offset);
		len = le32_to_cpu(tag->size);
		next = le32_to_cpu(tag->next);
		if (!memchr(tag->name, '\0', sizeof(tag->name)) ||
		    start < pos + sizeof(*tag) || start > next ||
		    next > size || len > next - start)
			return -EINVAL;

		for (int j = 0; j < ENTRY_COUNT; j++) {
			if (strcmp(tag->name, ccci_entries[j].name))
				continue;

			if (entry[j] || len != ccci_entries[j].size)
				return -EINVAL;

			entry[j] = data + start;
			break;
		}
		pos = next;
	}

	for (int i = 0; i < ENTRY_COUNT; i++)
		if (!entry[i] && !ccci_entries[i].optional)
			return -ENOENT;

	return 0;
}

static int ccci_validate_bank4(struct ccci_handoff *md, const u8 **entry)
{
	u32 shared = md->shared.start & (SZ_32M - 1);
	u32 ccb = md->ccb.start & (SZ_1M - 1);
	u32 capture = 0;

	/* 6293 fixes the cacheable offset even when LK omits the tag. */
	if (entry[CCB_OFFSET] && get_unaligned_le32(entry[CCB_OFFSET]) != MD1_CCB_OFFSET)
		return -EINVAL;

	/* Runtime data and CCIF rings precede the optional PHY capture area. */
	if (entry[PHY_CAPTURE])
		capture = get_unaligned_le32(entry[PHY_CAPTURE]);
	if (resource_size(&md->shared) < SZ_1M ||
	    capture > resource_size(&md->shared) - SZ_1M ||
	    resource_size(&md->shared) > MD1_CCB_OFFSET - shared ||
	    resource_size(&md->ccb) < SZ_2M ||
	    resource_size(&md->ccb) > SZ_32M - ccb)
		return -EINVAL;

	md->shared_md_addr = MD1_BANK4_BASE + shared;
	md->ccb_md_addr = MD1_BANK4_BASE + MD1_CCB_OFFSET + ccb;
	return 0;
}

static int ccci_validate_image(struct ccci_handoff *md, const u8 **entry)
{
	const u8 *hdr = entry[HEADER_TABLE];
	const u8 *check = entry[CHECK_HEADER];
	const u8 *smem = entry[SHARED_LAYOUT];
	const u8 *ccb = entry[CCB_INFO];
	u32 mem_size = get_unaligned_le32(hdr + 8);
	u32 image_size = get_unaligned_le32(entry[IMAGE_SIZE]);

	/* Require a single MD1 image with no per-image loader error. */
	if (get_unaligned_le32(entry[HEADER_COUNT]) != 1 || hdr[12] || hdr[13] ||
	    get_unaligned_le64(hdr) != md->firmware.start ||
	    mem_size > resource_size(&md->firmware) ||
	    !image_size || image_size > mem_size)
		return -EINVAL;

	/* The 6293 firmware carries a 512-byte version 6 check header. */
	if (memcmp(check, "CHECK_HEADER", 12) || get_unaligned_le32(check + 12) != 6 ||
	    memcmp(check + 24, "MT6763_", 7) || check[168] != 1 ||
	    get_unaligned_le32(check + 172) != mem_size ||
	    get_unaligned_le32(check + 176) != image_size ||
	    get_unaligned_le32(check + 508) != 512)
		return -EINVAL;

	/* On this single-modem layout AP-MD1 occupies all of shared memory. */
	if (get_unaligned_le64(smem) != md->shared.start ||
	    get_unaligned_le32(smem + 8) ||
	    get_unaligned_le32(smem + 12) != resource_size(&md->shared) ||
	    get_unaligned_le32(smem + 32) != resource_size(&md->shared) ||
	    get_unaligned_le64(ccb) != md->ccb.start ||
	    get_unaligned_le32(ccb + 8) != resource_size(&md->ccb))
		return -EINVAL;

	md->image_size = image_size;
	return ccci_validate_bank4(md, entry);
}

static bool ccci_mpu_bounds(u32 region, u32 start, u32 end)
{
	/* Hardware reports inclusive 64 KiB indices relative to DRAM. */
	return mt6763_emi_read(EMI_MPU_SA(region)) == (start - SZ_1G) >> 16 &&
	       mt6763_emi_read(EMI_MPU_EA(region)) == (end - SZ_1G) >> 16;
}

static int ccci_validate_mpu(struct ccci_handoff *md, const u8 **entry)
{
	const struct ccci_mpu *mpu = (const struct ccci_mpu *)entry[MPU_TABLE];
	u32 count = get_unaligned_le32(entry[MPU_COUNT]);
	u32 seen = 0;

	if (count != hweight32(MD1_MPU_MASK) || count != MD1_MPU_COUNT)
		return -EINVAL;

	for (u32 i = 0; i < count; i++) {
		const struct resource *owner = &md->firmware;
		u32 id = le32_to_cpu(mpu[i].region);
		u32 start = le32_to_cpu(mpu[i].start);
		u32 end = le32_to_cpu(mpu[i].end);
		u32 apc0, apc1;

		if (id >= 32 || !(MD1_MPU_MASK & BIT(id)) || (seen & BIT(id)))
			return -EINVAL;
		seen |= BIT(id);

		if (id == MD1_MPU_CCB)
			owner = &md->ccb;
		else if (id == MD1_MPU_SHARED)
			owner = &md->shared;

		if (start > end || start < owner->start || end > owner->end ||
		    !IS_ALIGNED(start, SZ_64K) || !IS_ALIGNED((u64)end + 1, SZ_64K))
			return -EINVAL;
		if (id >= MD1_MPU_FIRMWARE && (start != owner->start || end != owner->end))
			return -EINVAL;

		if (!ccci_mpu_bounds(id, start, end))
			return -EACCES;

		/* Bit 31 requests locking and is not an access permission. */
		apc0 = mt6763_emi_read(EMI_MPU_APC(id, 0));
		apc1 = mt6763_emi_read(EMI_MPU_APC(id, 1));
		if (le32_to_cpu(mpu[i].apc[0]) & EMI_MPU_LOCK)
			md->lock_request |= BIT(id);
		if (apc0 & EMI_MPU_LOCK)
			md->lock_readback |= BIT(id);
		if (((apc0 ^ le32_to_cpu(mpu[i].apc[0])) & ~EMI_MPU_LOCK) ||
		    apc1 != le32_to_cpu(mpu[i].apc[1]))
			return -EACCES;
	}

	memcpy(md->policy, mpu, sizeof(md->policy));
	md->regions = seen;
	return 0;
}

static int ccci_read_handoff(struct ccci_handoff *md)
{
	struct device_node *chosen __free(device_node) = of_find_node_by_path("/chosen");
	const u8 *entry[ENTRY_COUNT] = {};
	const struct ccci_lk_v2 *lk;
	void __iomem *table;
	u32 size, count;
	int len, ret;

	lk = of_get_property(chosen, "ccci,modem_info_v2", &len);
	if (!lk)
		return -ENODATA;
	if ((len != sizeof(*lk) && len != ALIGN(sizeof(*lk), 8)) ||
	    le32_to_cpu(lk->version) != 2 || le64_to_cpu(lk->base) != md->shared.start)
		return -EINVAL;
	if (lk->error || lk->md_error[0] || !(le32_to_cpu(lk->loaded) & MD1_IMAGE))
		return -ENODATA;

	size = le32_to_cpu(lk->size);
	count = le32_to_cpu(lk->count);
	if (size > SZ_64K || !count || count > size / sizeof(struct ccci_tag))
		return -EINVAL;

	/* Check the AP's shared window before reading any tags from it. */
	if (!ccci_mpu_bounds(MD1_MPU_SHARED, md->shared.start, md->shared.end) ||
	    (mt6763_emi_read(EMI_MPU_APC(MD1_MPU_SHARED, 0)) & GENMASK(2, 0)))
		return -EACCES;

	u8 *data __free(kfree) = kmalloc(size, GFP_KERNEL);

	if (!data)
		return -ENOMEM;

	table = ioremap_wc(md->shared.start, size);
	if (!table)
		return -ENOMEM;

	memcpy_fromio(data, table, size);
	iounmap(table);

	ret = ccci_directory(data, size, count, entry);
	if (ret)
		return ret;

	ret = ccci_validate_image(md, entry);
	if (ret)
		return ret;

	md->count = count;
	md->lk_size = size;
	return ccci_validate_mpu(md, entry);
}

static int ccci_handoff_show(struct seq_file *s, void *unused)
{
	const struct ccci_handoff *md = s->private;

	seq_printf(s, "EMI status at probe: %#x\n", md->boot_status);
	seq_printf(s, "A9 boot banner: %u\n", md->a9_banner);
	seq_printf(s, "LK v2 tags: %u\n", md->count);
	seq_printf(s, "MD1 image size: %u\n", md->image_size);
	seq_printf(s, "Firmware: %pr\n", &md->firmware);
	seq_printf(s, "Shared: %pr\n", &md->shared);
	seq_printf(s, "CCB: %pr\n", &md->ccb);
	seq_printf(s, "MD1 shared base: %#x\n", md->shared_md_addr);
	seq_printf(s, "MD1 CCB base: %#x\n", md->ccb_md_addr);
	seq_printf(s, "LK lock requests: %#x\n", md->lock_request);
	seq_printf(s, "EMI lock bits returned: %#x\n", md->lock_readback);
	seq_printf(s, "Verified EMI regions at probe: %#x\n", md->regions);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(ccci_handoff);

static struct platform_driver mt6763_ccci_driver;

struct ccci_emi_region {
	u32 start;
	u32 end;
	u32 apc0;
	u32 apc1;
};

static void ccci_read_emi(u32 id, struct ccci_emi_region *region)
{
	region->start = mt6763_emi_read(EMI_MPU_SA(id));
	region->end = mt6763_emi_read(EMI_MPU_EA(id));
	region->apc0 = mt6763_emi_read(EMI_MPU_APC(id, 0));
	region->apc1 = mt6763_emi_read(EMI_MPU_APC(id, 1));
}

/* Each group contains eight three-bit permissions. Encoding 7 is reserved. */
static bool ccci_apc_valid(u32 apc)
{
	if (apc & GENMASK(31, 24))
		return false;

	for (; apc; apc >>= 3)
		if ((apc & 7) == 7)
			return false;

	return true;
}

/*
 * The LK handoff covers only the MD1 carveouts. Even with the AP fallback
 * in region 31, another slot could grant access elsewhere or override a
 * carveout. Do not rely on priority to resolve such conflicts.
 */
static void ccci_audit_emi(const struct ccci_handoff *md, struct mt6763_ccci_layout *layout)
{
	struct device_node *np __free(device_node) = of_find_node_by_type(NULL, "memory");
	struct device_node *other __free(device_node) =
		of_find_node_by_type(of_node_get(np), "memory");
	struct ccci_emi_region slots[32];
	struct resource ram;
	u32 last;

	if (!np || other || of_address_to_resource(np, 0, &ram) ||
	    of_get_address(np, 1, NULL, NULL) ||
	    ram.start != SZ_1G || ram.end < ram.start || ram.end >> 16 > GENMASK(23, 0) ||
	    !IS_ALIGNED(ram.end + 1, SZ_64K) || md->firmware.end > ram.end ||
	    md->shared.end > ram.end || md->ccb.end > ram.end || md->regions != MD1_MPU_MASK)
		return;

	/* Reuse the values just verified by ccci_validate_mpu(), including
	 * the lock bit actually returned by firmware, not the LK request.
	 */
	last = (ram.end - ram.start) >> 16;
	for (int i = 0; i < MD1_MPU_COUNT; i++) {
		const struct ccci_mpu *mpu = &md->policy[i];
		u32 id = le32_to_cpu(mpu->region);

		slots[id].start = (le32_to_cpu(mpu->start) - SZ_1G) >> 16;
		slots[id].end = (le32_to_cpu(mpu->end) - SZ_1G) >> 16;
		slots[id].apc0 = le32_to_cpu(mpu->apc[0]) & ~EMI_MPU_LOCK;
		if (md->lock_readback & BIT(id))
			slots[id].apc0 |= EMI_MPU_LOCK;
		slots[id].apc1 = le32_to_cpu(mpu->apc[1]);
	}
	for (u32 id = 0; id < ARRAY_SIZE(slots); id++)
		if (!(md->regions & BIT(id)))
			ccci_read_emi(id, &slots[id]);

	for (u32 id = 0; id < ARRAY_SIZE(slots); id++) {
		const struct ccci_emi_region *r = &slots[id];
		struct ccci_emi_region sample;
		struct resource range;
		u32 apc = r->apc0 & ~EMI_MPU_LOCK;
		bool empty = !(r->start | r->end | r->apc0 | r->apc1);

		/* Reject changes during the scan, including newly occupied slots. */
		ccci_read_emi(id, &sample);
		if (memcmp(r, &sample, sizeof(sample)))
			layout->emi_invalid |= BIT(id);

		if (id == MD1_MPU_AP) {
			layout->ap_checked = true;
			layout->ap_empty = empty;
			layout->ap_protected = !r->start && r->end == last &&
				apc == MD1_MPU_APC0 && r->apc1 == MD1_MPU_APC1;
			layout->ap_locked = !!(r->apc0 & EMI_MPU_LOCK);
		}
		if (empty)
			continue;
		layout->emi_active |= BIT(id);
		if (r->start > r->end || r->end > last ||
		    !ccci_apc_valid(apc) || !ccci_apc_valid(r->apc1))
			layout->emi_invalid |= BIT(id);
		if (md->regions & BIT(id))
			continue;

		/* Both MD (domain 1) and MDHW (domain 7) must be FORBIDDEN. */
		if (((apc >> 3) & 7) != 5 || ((apc >> 21) & 7) != 5)
			layout->emi_grants |= BIT(id);
		if (id == MD1_MPU_AP)
			continue;

		range.start = ram.start + ((u64)r->start << 16);
		range.end = ram.start + ((u64)r->end << 16) + SZ_64K - 1;
		if (resource_overlaps(&range, &md->firmware) ||
		    resource_overlaps(&range, &md->shared) || resource_overlaps(&range, &md->ccb))
			layout->emi_overlaps |= BIT(id);
	}
	layout->emi_checked = true;
}

/*
 * The LK directory is transient. Revalidate it before the first transfer
 * of ownership and return a copy, never a pointer into modem memory.
 * A clear request bit on readback does not establish the lock state.
 */
static int ccci_snapshot(struct device *dev, struct mt6763_ccci_layout *layout)
{
	const struct ccci_handoff *saved;
	struct ccci_handoff md = {};
	int ret;

	lockdep_assert_held(&dev->mutex);
	if (!device_is_bound(dev) || dev->driver != &mt6763_ccci_driver.driver)
		return -ENODEV;

	saved = dev_get_drvdata(dev);
	if (saved->consumed) {
		/* The directory is now modem debug memory. Recheck the
		 * hardware against the immutable policy copied at probe.
		 */
		__le32 count = cpu_to_le32(MD1_MPU_COUNT);
		const u8 *entry[ENTRY_COUNT] = {
			[MPU_COUNT] = (const u8 *)&count,
			[MPU_TABLE] = (const u8 *)saved->policy,
		};

		md = *saved;
		md.lock_request = 0;
		md.lock_readback = 0;
		ret = ccci_validate_mpu(&md, entry);
	} else {
		md.shared = saved->shared;
		md.ccb = saved->ccb;
		md.firmware = saved->firmware;
		ret = ccci_read_handoff(&md);
	}
	if (ret)
		return ret;
	if (md.count != saved->count || md.lk_size != saved->lk_size ||
	    md.image_size != saved->image_size ||
	    md.lock_request != saved->lock_request || md.lock_readback != saved->lock_readback ||
	    memcmp(md.policy, saved->policy, sizeof(md.policy)))
		return -ESTALE;

	*layout = (struct mt6763_ccci_layout) {
		.shared = md.shared.start,
		.ccb = md.ccb.start,
		.shared_size = resource_size(&md.shared),
		.ccb_size = resource_size(&md.ccb),
		.shared_md_addr = md.shared_md_addr,
		.ccb_md_addr = md.ccb_md_addr,
		.image_size = md.image_size,
		.lk_size = md.lk_size,
		.consumed = saved->consumed,
		.lock_request = md.lock_request,
		.lock_readback = md.lock_readback,
	};
	ccci_audit_emi(&md, layout);
	return 0;
}

int mt6763_ccci_snapshot(struct device *dev, struct mt6763_ccci_layout *layout)
{
	guard(device)(dev);
	return ccci_snapshot(dev, layout);
}
EXPORT_SYMBOL_GPL(mt6763_ccci_snapshot);

/* Return ownership of the boot directory to the modem once per LK load. */
int mt6763_ccci_consume(struct device *dev, struct mt6763_ccci_layout *layout)
{
	struct ccci_handoff *saved;
	int ret;

	guard(device)(dev);
	ret = ccci_snapshot(dev, layout);
	if (ret)
		return ret;
	if (layout->consumed)
		return -EALREADY;
	if (!layout->ap_protected || !layout->emi_checked || layout->emi_invalid ||
	    layout->emi_grants || layout->emi_overlaps)
		return -EACCES;

	saved = dev_get_drvdata(dev);
	saved->consumed = true;
	layout->consumed = true;

	return 0;
}
EXPORT_SYMBOL_GPL(mt6763_ccci_consume);

/*
 * A9 takes absolute 64 KiB page numbers. Reapply only the final APC0
 * request for the regions LK marked for locking. Never change a range
 * or permission, or touch the other group or an unlocked region.
 */
static int ccci_lock_region(const struct ccci_mpu *mpu, struct mt6763_ccci_locks *locks)
{
	u32 id = le32_to_cpu(mpu->region);
	u32 first = le32_to_cpu(mpu->start) >> 16;
	u32 last = le32_to_cpu(mpu->end) >> 16;
	u32 apc = le32_to_cpu(mpu->apc[0]);
	struct ccci_emi_region before, after;
	struct arm_smccc_res res;

	if (!(apc & EMI_MPU_LOCK) || id >= 32 || first < (SZ_1G >> 16) || first > last)
		return -EINVAL;
	ccci_read_emi(id, &before);
	if (before.start != first - (SZ_1G >> 16) || before.end != last - (SZ_1G >> 16) ||
	    before.apc0 != (apc & ~EMI_MPU_LOCK) || before.apc1 != le32_to_cpu(mpu->apc[1]))
		return -ESTALE;

	arm_smccc_smc(MT6763_SIP_EMIMPU_SET, first | (id << 24), last, apc, 0, 0, 0, 0, &res);
	ccci_read_emi(id, &after);
	if (memcmp(&before, &after, sizeof(after)))
		return -EUCLEAN;

	/*
	 * The Yggdrasil A9 monitor denies SET on a privately locked
	 * region. Keep denials separate from requests it accepted.
	 */
	if (res.a0 == MT6763_SIP_DENIED)
		locks->denied |= BIT(id);
	else if (!res.a0)
		locks->applied |= BIT(id);
	else
		return -EIO;

	return 0;
}

/* Explicit operation only. The caller serializes MD1 and keeps it off. */
int mt6763_ccci_lock_md1(struct device *dev, struct mt6763_ccci_locks *locks)
{
	const u32 required = GENMASK(11, 9) | GENMASK(16, 13) | BIT(20);
	struct mt6763_ccci_layout before, after;
	const struct ccci_handoff *saved;
	int ret;

	*locks = (struct mt6763_ccci_locks){};
	if (!of_machine_is_compatible("volla,yggdrasil"))
		return -ENODEV;

	guard(device)(dev);
	ret = ccci_snapshot(dev, &before);
	if (ret)
		return ret;
	if (!before.emi_checked || before.emi_invalid || before.emi_grants ||
	    before.emi_overlaps || before.lock_request != required ||
	    (before.emi_active & MD1_MPU_MASK) != MD1_MPU_MASK)
		return -EACCES;

	saved = dev_get_drvdata(dev);
	for (int i = 0; i < MD1_MPU_COUNT; i++) {
		const struct ccci_mpu *mpu = &saved->policy[i];
		u32 id = le32_to_cpu(mpu->region);

		if (!(required & BIT(id)) || (before.lock_readback & BIT(id)))
			continue;
		ret = ccci_lock_region(mpu, locks);
		if (ret) {
			locks->failed |= BIT(id);
			return ret;
		}
	}

	ret = ccci_snapshot(dev, &after);
	if (ret || !after.emi_checked || after.emi_invalid || after.emi_grants ||
	    after.emi_overlaps || before.emi_active != after.emi_active)
		return -EUCLEAN;

	return locks->denied ? -EACCES : 0;
}
EXPORT_SYMBOL_GPL(mt6763_ccci_lock_md1);

#include "mt6763-ccci-a9.h"

#define A9_EMI_MPUT		0x1f8
#define A9_EMI_MPUT_HIGH	0x1fc
#define A9_EMI_ABORT(d)		(0x160 + (d) * 4)
#define A9_EMI_RANGE(d)		(0x200 + (d) * 4)

/*
 * The violation latch can predate the modem driver. Preserve its first
 * sample and never acknowledge a new event or a different master.
 */
static void __iomem *ccci_boot_emi(void)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "mediatek,mt6763-emi");
	struct resource regs;

	if (!of_machine_is_compatible("volla,yggdrasil") || !np ||
	    !of_device_is_available(np) || of_address_to_resource(np, 0, &regs) ||
	    regs.start != 0x10219000 || resource_size(&regs) < A9_EMI_RANGE(15) + sizeof(u32))
		return NULL;

	return ioremap(regs.start, resource_size(&regs));
}

#include "mt6763-ccci-confirm.h"

static int ccci_boot_pending(const struct ccci_handoff *md, void __iomem *emi)
{
	for (int i = 0; i < 16; i++)
		if (readl(emi + A9_EMI_ABORT(i)) != (i ? 0 : BIT(1)) ||
		    readl(emi + A9_EMI_RANGE(i)))
			return -EBUSY;

	/* Compare the complete transaction ID, including the variable bits. */
	if (readl(emi + A9_EMI_MPUT_HIGH) != md->boot_high ||
	    readl(emi + A9_EMI_MPUT) != md->boot_offset ||
	    readl(emi + A9_EMI_MPUS) != md->boot_status)
		return -ESTALE;

	return 0;
}

static void ccci_record_boot_fault(struct device *dev, struct ccci_handoff *md)
{
	struct mt6763_ccci_policy policy = {};
	void __iomem *emi = ccci_boot_emi();

	if (!emi)
		return;
	md->boot_status = readl(emi + A9_EMI_MPUS);
	if (md->boot_status) {
		md->boot_offset = readl(emi + A9_EMI_MPUT);
		md->boot_high = readl(emi + A9_EMI_MPUT_HIGH);
		if (!ccci_boot_pending(md, emi))
			md->boot_latch = CCCI_BOOT_PRESENT;
		dev_warn(dev, "EMI violation at probe: status %#x offset %#x:%08x\n",
			 md->boot_status, md->boot_high, md->boot_offset);
	} else if (ccci_a9_clean(&policy, emi)) {
		/* A missing or partially cleared bank is not a clean handoff. */
		md->boot_latch = CCCI_BOOT_CLEAN;
	}
	iounmap(emi);
}

static bool ccci_a9_boot_read(const struct ccci_handoff *md)
{
	/*
	 * Both APMCU ports can report a denied read of BL31 before Linux.
	 * Keep each address paired with its observed port and AXI IDs.
	 * Only port one has been seen with all four values of MPUS[9:8].
	 */
	switch (md->boot_offset) {
	case 0x14601970:
		return (md->boot_status & ~(BIT(9) | BIT(8))) == 0x40010821;
	case 0x14604e30:
		return md->boot_status == 0x40010920 || md->boot_status == 0x40010a20;
	default:
		return false;
	}
}

static bool ccci_a9_boot_valid(const struct ccci_handoff *md)
{
	if (md->boot_latch == CCCI_BOOT_CLEAN) {
		if (md->boot_status || md->boot_offset || md->boot_high)
			return false;
	} else if (md->boot_high || !ccci_a9_boot_read(md)) {
		return false;
	}

	return ccci_a9_match(1, 0x1460, 0x1463, 0x80b6db69, 0x00b6db6d);
}

static int ccci_rearm_emi(struct ccci_handoff *md, void __iomem *emi)
{
	struct mt6763_ccci_policy policy = {};
	int ret;

	if (md->boot_acked)
		return -EACCES;
	if (!ccci_a9_boot_valid(md)) {
		md->boot_latch = CCCI_BOOT_UNKNOWN;
		return -EACCES;
	}

	/* Consume a clean handoff once, without acknowledging any new fault. */
	if (md->boot_latch == CCCI_BOOT_CLEAN || md->boot_latch == CCCI_BOOT_CLEARED) {
		if (!ccci_a9_clean(&policy, emi)) {
			md->boot_latch = CCCI_BOOT_UNKNOWN;
			return -ESTALE;
		}
		md->boot_acked = true;
		return 0;
	}
	if (md->boot_latch != CCCI_BOOT_PRESENT)
		return -EACCES;
	ret = ccci_boot_pending(md, emi);
	if (ret)
		return ret;

	/* Acknowledge only the recorded domain bit and its debug latch. */
	md->boot_acked = true;
	writel(BIT(1), emi + A9_EMI_ABORT(0));
	writel(BIT(31), emi + A9_EMI_MPUS);
	if (readl(emi + A9_EMI_MPUS) || readl(emi + A9_EMI_ABORT(0)))
		return -EIO;
	return 0;
}

int mt6763_ccci_ack_boot_fault(struct device *dev)
{
	struct ccci_handoff *md;
	void __iomem *emi;
	int ret;

	guard(device)(dev);
	if (!ccci_a9_verified(dev))
		return -ENODEV;

	md = dev_get_drvdata(dev);
	emi = ccci_boot_emi();
	if (!emi) {
		md->boot_latch = CCCI_BOOT_UNKNOWN;
		return -ENODEV;
	}
	ret = ccci_rearm_emi(md, emi);
	iounmap(emi);
	if (!ret && md->boot_latch == CCCI_BOOT_CLEAN)
		dev_info(dev, "Verified clean EMI state at probe and modem startup\n");
	else if (!ret && md->boot_latch == CCCI_BOOT_CLEARED)
		dev_info(dev, "Verified recorded AP read fault cleared across firmware sleep\n");
	else if (!ret)
		dev_info(dev, "Acknowledged recorded AP read fault, EMI monitoring rearmed\n");
	return ret;
}
EXPORT_SYMBOL_GPL(mt6763_ccci_ack_boot_fault);

static int mt6763_ccci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ccci_handoff *md;
	int ret;

	md = devm_kzalloc_obj(dev, *md);
	if (!md)
		return -ENOMEM;

	ccci_record_boot_fault(dev, md);
	ret = ccci_get_region(dev->of_node, "firmware", &md->firmware);
	if (ret)
		return dev_err_probe(dev, ret, "invalid firmware reservation\n");

	ret = ccci_get_region(dev->of_node, "shared", &md->shared);
	if (ret)
		return dev_err_probe(dev, ret, "invalid shared memory reservation\n");

	ret = ccci_get_region(dev->of_node, "ccb", &md->ccb);
	if (ret)
		return dev_err_probe(dev, ret, "invalid CCB reservation\n");

	if (resource_overlaps(&md->firmware, &md->shared) ||
	    resource_overlaps(&md->firmware, &md->ccb) ||
	    resource_overlaps(&md->shared, &md->ccb))
		return -EINVAL;

	ret = ccci_read_handoff(md);
	if (ret)
		return dev_err_probe(dev, ret, "cannot validate LK modem handoff\n");

	/* The BL31 boot banner can roll out of the circular log before MD1 starts. */
	if (of_machine_is_compatible("volla,yggdrasil"))
		md->a9_banner = ccci_a9_build();

	platform_set_drvdata(pdev, md);
	md->debugfs = debugfs_create_file("mt6763-ccci", 0400, NULL, md,
					  &ccci_handoff_fops);
	dev_info(dev, "validated %u LK tags and %u EMI regions for MD1\n",
		 md->count, hweight32(md->regions));
	return 0;
}

static void mt6763_ccci_remove(struct platform_device *pdev)
{
	struct ccci_handoff *md = platform_get_drvdata(pdev);

	debugfs_remove(md->debugfs);
}

/*
 * State 5 can clear the entire EMI violation bank before WWAN first starts.
 * The device PM core holds the same device lock as the explicit ACK path.
 * Keep the original tuple immutable and discard the proof on any mismatch.
 */
static void ccci_track_boot_fault(struct device *dev, bool resume)
{
	struct ccci_handoff *md = dev_get_drvdata(dev);
	enum ccci_boot_latch before = md->boot_latch;
	struct mt6763_ccci_policy policy = {};
	void __iomem *emi;
	bool valid;

	lockdep_assert_held(&dev->mutex);
	if (md->boot_acked || before == CCCI_BOOT_UNKNOWN ||
	    pm_suspend_target_state != PM_SUSPEND_MEM || !pm_suspend_via_firmware())
		return;

	valid = ccci_a9_verified(dev) && ccci_a9_boot_valid(md);
	md->boot_latch = CCCI_BOOT_UNKNOWN;
	if (!valid)
		return;
	emi = ccci_boot_emi();
	if (!emi)
		return;

	if (before == CCCI_BOOT_CLEAN || before == CCCI_BOOT_CLEARED ||
	    (resume && before == CCCI_BOOT_SAMPLED && pm_resume_via_firmware() &&
	     !readl(emi + A9_EMI_MPUS))) {
		if (ccci_a9_clean(&policy, emi))
			md->boot_latch = before == CCCI_BOOT_CLEAN ? before : CCCI_BOOT_CLEARED;
	} else if (before == (resume ? CCCI_BOOT_SAMPLED : CCCI_BOOT_PRESENT) &&
		   !ccci_boot_pending(md, emi)) {
		md->boot_latch = resume ? CCCI_BOOT_PRESENT : CCCI_BOOT_SAMPLED;
	}
	iounmap(emi);
}

static int mt6763_ccci_suspend(struct device *dev)
{
	ccci_track_boot_fault(dev, false);
	return 0;
}

static int mt6763_ccci_resume(struct device *dev)
{
	ccci_track_boot_fault(dev, true);
	return 0;
}

static const struct dev_pm_ops mt6763_ccci_pm_ops = {
	.suspend = mt6763_ccci_suspend,
	.resume = mt6763_ccci_resume,
};

static const struct of_device_id mt6763_ccci_match[] = {
	{ .compatible = "mediatek,mt6763-ccci-lk" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6763_ccci_match);

static struct platform_driver mt6763_ccci_driver = {
	.probe = mt6763_ccci_probe,
	.remove = mt6763_ccci_remove,
	.driver = {
		.name = "mt6763-ccci",
		.suppress_bind_attrs = true,
		.of_match_table = mt6763_ccci_match,
		.pm = pm_sleep_ptr(&mt6763_ccci_pm_ops),
	},
};
module_platform_driver(mt6763_ccci_driver);

MODULE_DESCRIPTION("MediaTek MT6763 modem firmware handoff");
MODULE_LICENSE("GPL");
