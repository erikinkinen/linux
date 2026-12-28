/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_DIP_M2M_H__
#define __MTK_DIP_M2M_H__

struct device;
struct mt6763_dip_video;

/* Register only after the hardware profile and DMA shutdown checks pass. */
struct mt6763_dip_video *mt6763_dip_video_register(struct device *dev);
void mt6763_dip_video_unregister(struct mt6763_dip_video *video);
void mt6763_dip_video_suspend(struct mt6763_dip_video *video);
void mt6763_dip_video_resume(struct mt6763_dip_video *video);

#endif
