/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_MT6293_H
#define _UAPI_LINUX_MT6293_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* A read-only readiness query never acknowledges EMI status or powers MD1. */
#define MT6293_CHECK	_IO('M', 0xe0)
/* Pass a connected AF_UNIX SOCK_SEQPACKET fd. Blocks until shutdown. */
#define MT6293_RUN	_IOW('M', 0xe1, __s32)

#endif
