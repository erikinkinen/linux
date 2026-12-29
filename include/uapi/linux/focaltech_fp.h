/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_FOCALTECH_FP_H
#define _UAPI_LINUX_FOCALTECH_FP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define FT9362_WIDTH		64
#define FT9362_HEIGHT		80
#define FT9362_FRAME_SIZE	(FT9362_WIDTH * FT9362_HEIGHT)
#define FT9362_FRAME_BYTES	(FT9362_FRAME_SIZE * 2)

struct ft9362_info {
	__u16 chip_id;
	__u16 width;
	__u16 height;
	__u16 reserved;
};

/*
 * Opening the node is inert. START powers and identifies the sensor.
 * Each read returns a complete row-major grayscale frame, a native-endian
 * __u16 per pixel, with the low 12 bits significant. Leave the surface
 * clear for the initial calibration read.
 * STOP, close and system suspend invalidate the acquisition session.
 */
#define FT9362_IOC_START	_IO('F', 0x40)
#define FT9362_IOC_STOP		_IO('F', 0x41)
#define FT9362_IOC_GET_INFO	_IOR('F', 0x42, struct ft9362_info)

#endif /* _UAPI_LINUX_FOCALTECH_FP_H */
