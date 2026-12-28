/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _DT_BINDINGS_GCE_MT6763_H
#define _DT_BINDINGS_GCE_MT6763_H

/* GCE thread priority */
#define CMDQ_THR_PRIO_HIGHEST		7

/* Display and imaging register subsystems */
#define SUBSYS_1400XXXX			1
#define SUBSYS_1401XXXX			2
#define SUBSYS_1502XXXX			4

/* Display and media events */
#define CMDQ_EVENT_DISP_RDMA0_EOF	23
#define CMDQ_EVENT_MDP_RDMA0_EOF	25
#define CMDQ_EVENT_MDP_WROT0_EOF	30
#define CMDQ_EVENT_MDP_WDMA_EOF		31
#define CMDQ_EVENT_DISP_DSI0_EOF	41
#define CMDQ_EVENT_MUTEX0_STREAM_EOF	130

#define CMDQ_EVENT_DIP_CQ_THREAD0_FRAME_DONE	257

#endif
