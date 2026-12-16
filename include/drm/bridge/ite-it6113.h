/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DRM_BRIDGE_ITE_IT6113_H
#define _DRM_BRIDGE_ITE_IT6113_H

#include <linux/types.h>

struct i2c_client;

struct ite_it6113_cmd {
	u8 data_id;
	u8 count;
	u8 data[32];
};

int ite_it6113_prepare(struct i2c_client *client,
		       const struct ite_it6113_cmd *init_cmds, size_t count);
void ite_it6113_unprepare(struct i2c_client *client);

#endif
