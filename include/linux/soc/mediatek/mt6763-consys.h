/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_MEDIATEK_MT6763_CONSYS_H
#define __LINUX_SOC_MEDIATEK_MT6763_CONSYS_H

#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/types.h>

struct device;
struct mt6763_stp_port;

/*
 * The WLAN and Bluetooth children consume the parent's bootloader cells.
 * Only a missing handoff may fall back to legacy calibration files.
 */
static inline int mt6763_consys_read_cell(struct device *parent, const char *name,
					  void *dst, size_t size)
{
	struct nvmem_cell *cell __free(nvmem_cell_put) = NULL;
	void *data __free(kfree) = NULL;
	size_t len;

	if (!device_property_present(parent, "nvmem-cells"))
		return -ENOENT;

	/* A legacy loader leaves the board reservation disabled. An enabled
	 * provider still probing must defer, never fall back to stale data.
	 */
	if (parent->of_node) {
		int index = of_property_match_string(parent->of_node, "nvmem-cell-names", name);
		struct device_node *np __free(device_node) =
			index < 0 ? NULL : of_parse_phandle(parent->of_node, "nvmem-cells", index);
		struct device_node *layout __free(device_node) = of_get_parent(np);
		struct device_node *provider __free(device_node) = of_get_parent(layout);

		if (!np)
			return -EINVAL;
		if (of_device_is_compatible(provider, "volla,yggdrasil-radio-calibration") &&
		    !of_device_is_available(provider))
			return -ENOENT;
	}

	cell = nvmem_cell_get(parent, name);
	if (IS_ERR(cell))
		return PTR_ERR(cell) == -ENOENT ? -ENODATA : PTR_ERR(cell);

	data = nvmem_cell_read(cell, &len);
	if (IS_ERR(data))
		return PTR_ERR(data) == -ENOENT ? -ENODATA : PTR_ERR(data);
	if (len != size)
		return -EINVAL;

	memcpy(dst, data, len);
	return 0;
}

struct mt6763_wlan_power {
	int (*enable)(struct device *parent);
	void (*disable)(struct device *parent);
};

/*
 * Call between WLAN enable and disable with the CONNSYS parent. A successful
 * retain requires one release, including suspend aborts. Release always drops
 * the extra vote. Reclaim HIF ownership only after a successful release.
 */
int mt6763_consys_wlan_retain(struct device *parent);
int mt6763_consys_wlan_release(struct device *parent);

/*
 * Each platform child gets a fixed STP port. A successful open holds one
 * runtime PM reference until close. Close drains callbacks before returning.
 * Operations and receive run in sleepable context. Callbacks must not call
 * back into the transport. Data is borrowed until the callback returns.
 * A fatal transport error queues (NULL, 0) for every open port, even
 * when idle. Buffered ports also receive it in order on packet loss.
 */
struct mt6763_stp_transport {
	struct mt6763_stp_port *port;
	int (*open)(struct mt6763_stp_port *port, void *ctx,
		    void (*receive)(void *ctx, const u8 *data, size_t len));
	void (*close)(struct mt6763_stp_port *port);
	int (*send)(struct mt6763_stp_port *port, const u8 *data, size_t len);
};

#endif
