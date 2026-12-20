/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6763_SSPM_PROTOCOL_H
#define __MT6763_SSPM_PROTOCOL_H

#include "mt6763-sspm-suspend.h"

enum mt6763_sspm_command {
	MT6763_SSPM_SUSPEND = 0,
	MT6763_SSPM_RESUME = 1,
	MT6763_SSPM_PREPARE = 8,
	MT6763_SSPM_POST = 9,
	MT6763_SSPM_VCORE_PWRAP = 16,
};

static inline void mt6763_sspm_build_message(u32 message[MT6763_SSPM_SUSPEND_WORDS],
					     u32 command, u64 timestamp, u64 counter)
{
	unsigned int word;

	for (word = 0; word < MT6763_SSPM_SUSPEND_WORDS; word++)
		message[word] = 0;
	message[0] = command;
	if (command == MT6763_SSPM_SUSPEND || command == MT6763_SSPM_RESUME) {
		message[1] = (u32)timestamp;
		message[2] = (u32)(timestamp >> 32);
		message[3] = (u32)counter;
		message[4] = (u32)(counter >> 32);
	}
}

#endif
