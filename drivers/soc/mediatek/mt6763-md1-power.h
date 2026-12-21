/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_MD1_POWER_H
#define __MT6763_MD1_POWER_H

#include <linux/mfd/mt6356/registers.h>

#define MD1_SW_SPM		BIT(0)
#define MD1_SRCLKEN		(BIT(1) | BIT(3))
#define MD1_ON_OP		BIT(8)
#define MD1_VMODEM_UV		775000
#define MD1_VMODEM_SEL		0x2c
#define MD1_BUCK_EN		BIT(0)
#define MD1_BUCK_LP		BIT(1)
#define MD1_BUCK_STABLE		BIT(1)
#define MD1_BUCK_SLEEP		BIT(2)
#define MD1_BUCK_DVS		BIT(4)

/* The eight LK regions whose permissions must survive modem startup. */
#define MD1_REQUIRED_LOCKS	(GENMASK(11, 9) | GENMASK(16, 13) | BIT(20))

enum md1_rail_phase {
	MD1_BEFORE,
	MD1_ARMED,
	MD1_POWERED,
	MD1_PREPARED,
	MD1_AFTER,
	MD1_RESTORED,
	MD1_PHASES,
};

struct md1_rail {
	u32 control;
	u32 enable;
	u32 config;
	u32 status;
	u32 selector;
	int uv;
};

/* Leave the shared SW/SPM enable and voltage selector under firmware control. */
static int md1_rail_valid(const struct md1_rail *rail)
{
	u32 active = MD1_BUCK_EN | MD1_BUCK_STABLE | MD1_BUCK_SLEEP | MD1_BUCK_DVS;

	if ((rail->control & (MD1_BUCK_EN | MD1_BUCK_LP)) != MD1_BUCK_EN ||
	    !(rail->enable & MD1_SW_SPM) ||
	    (rail->status & active) != (MD1_BUCK_EN | MD1_BUCK_STABLE))
		return -EHOSTDOWN;

	if ((rail->selector & GENMASK(6, 0)) != MD1_VMODEM_SEL || rail->uv != MD1_VMODEM_UV)
		return -ERANGE;

	return 0;
}

static bool md1_rail_matches(const struct md1_rail *rail, const struct md1_rail *initial,
			     bool armed)
{
	u32 expected = armed ? MD1_SRCLKEN : 0;

	return rail->control == initial->control && rail->selector == initial->selector &&
	       rail->enable == (initial->enable | expected) &&
	       rail->config == (initial->config | expected);
}

static bool md1_rail_managed(const struct md1_rail *rail)
{
	return (rail->enable & GENMASK(3, 0)) == (MD1_SW_SPM | MD1_SRCLKEN) &&
	       (rail->config & MD1_SRCLKEN) == MD1_SRCLKEN;
}

static int md1_access_check(const struct mt6763_ccci_layout *layout, const struct md1_rail *rail)
{
	u32 locks = layout->lock_request | MD1_REQUIRED_LOCKS;

	if ((layout->lock_request & MD1_REQUIRED_LOCKS) != MD1_REQUIRED_LOCKS ||
	    (layout->lock_readback & locks) != locks || !layout->ap_protected ||
	    !layout->ap_locked || !layout->emi_checked || layout->emi_invalid ||
	    layout->emi_grants || layout->emi_overlaps)
		return -EACCES;

	if (!md1_rail_managed(rail))
		return -EOPNOTSUPP;

	return md1_rail_valid(rail);
}

#endif
