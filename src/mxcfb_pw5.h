/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * ioctl ABI of the Kindle Paperwhite 5 display driver (hwtcon_v2).
 *
 * From include/linux/hwtcon_ioctl_cmd.h of Amazon's GPL release
 * (Kindle_src_5.19.2, linux-4.9), only what kdc uses, renamed so that it can
 * be included next to mxcfb_pw4.h. The numbers that carry no struct (markers,
 * temperature, power-down delay) are the same as on the PW4.
 */
#ifndef KDC_MXCFB_PW5_H
#define KDC_MXCFB_PW5_H

#include "mxcfb_pw4.h"

struct hwtcon_update_data {
	struct mxcfb_rect update_region;
	uint32_t waveform_mode;
	uint32_t update_mode;
	uint32_t update_marker;
	int temp;                         /* the driver ignores it */
	unsigned int flags;
	int dither_mode;
	int quant_bit;
	struct mxcfb_alt_buffer_data alt_buffer_data;
	uint32_t swipe_direction, swipe_steps;
	uint32_t hist_bw_waveform_mode;
	uint32_t hist_gray_waveform_mode;
	uint32_t ts_pxp, ts_epdc;
};

_Static_assert(sizeof(struct hwtcon_update_data) == 96, "hwtcon_update_data ABI");

#define HWTCON_SEND_UPDATE _IOW('F', 0x2E, struct hwtcon_update_data)
#define HWTCON_GET_PAUSE   _IOW('F', 0x34, uint32_t)

/* Modes of the waveform file. The driver takes the same numbers. */
#define HWTCON_MODE_DU       1
#define HWTCON_MODE_A2       6
#define HWTCON_MODE_DU_NIGHT 12

#define HWTCON_FB_ID     "hwtcon_v2"
#define HWTCON_FB_ID_OLD "hwtcon"

#endif
