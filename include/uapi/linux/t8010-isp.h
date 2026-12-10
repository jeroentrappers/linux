/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Apple ISP (t8010-isp) controls
 */
#ifndef _UAPI_LINUX_T8010_ISP_H
#define _UAPI_LINUX_T8010_ISP_H

#include <linux/v4l2-controls.h>

/*
 * On a camera's raw still node: take one still into the next queued buffer.
 * Queued buffers wait for it; a still comes from the frames the firmware
 * keeps while the camera's video node streams in the stills' sensor mode;
 * pressed while it does not, or while the raw node does not stream, it has
 * no effect.
 */
#define V4L2_CID_APPLE_ISP_RAW_CAPTURE		(V4L2_CID_USER_APPLE_ISP_BASE + 0)

#endif
