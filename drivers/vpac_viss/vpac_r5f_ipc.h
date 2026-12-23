/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * Shared-memory IPC mailbox between Linux A72 (ti_vpac_viss_r5f.ko) and
 * bare-metal Cortex-R5F mcu2_0 firmware (j7-main-r5f0_0-fw).
 *
 * Lives at 0xA2000000 (stock DT main_r5fss0_core0_dma_memory_region, 1 MB),
 * mapped Normal Non-Cacheable on both A72 and R5F.
 */
#ifndef VPAC_R5F_IPC_H
#define VPAC_R5F_IPC_H

#include "vpac_viss_hw.h"

#define VPAC_R5F_SHM_PHYS      0xA2000000ULL
#define VPAC_R5F_SHM_SIZE      0x00010000U /* 64 KB mapped by Linux frontend */
#define VPAC_R5F_DMA_OFF       0x00001000U /* R5F-owned UDMA rings & TR9 descs (12 KB) */
#define VPAC_R5F_LSC_OFF       0x00004000U /* Custom 2D Flat-Field LSC table (16 KB, up to 12.3 MP) */
#define VPAC_R5F_H3A_OFF       0x00008000U /* Reserved H3A buffer region */

#define VPAC_R5F_MAGIC         0x56504143U /* "VPAC" */
#define VPAC_R5F_VERSION       4U

#define VPAC_R5F_STATE_BOOTING 0U
#define VPAC_R5F_STATE_READY   1U
#define VPAC_R5F_STATE_ERROR   2U
#define VPAC_R5F_STATE_STOPPED 3U

#define VPAC_R5F_CMD_NOP       0U
#define VPAC_R5F_CMD_FRAME     1U
#define VPAC_R5F_STATUS_STUCK 3U /* recovery failed: engine needs a reboot */
#define VPAC_R5F_CMD_SHUTDOWN  2U
#define VPAC_R5F_CMD_MSC       3U

struct vpac_r5f_shm {
	/* R5F -> A72 boot status */
	viss_u32 magic;
	viss_u32 version;
	viss_u32 state;
	viss_u32 init_step;
	viss_s32 init_err;
	viss_u32 utc_in_ch;
	viss_u32 utc_out_ch;
	viss_u32 cq_in_ring;
	viss_u32 cq_out_ring;
	viss_u32 utc_msc_in_ch;
	viss_u32 utc_msc_out_ch;
	viss_u32 rsv0;

	/* Channel 0 (VISS0 / PIPE0): A72 -> R5F request (written BEFORE cmd_seq++) */
	viss_u32 cmd;
	viss_u32 cmd_seq;
	viss_u64 src_pa;
	viss_u64 dst_pa;
	struct vpac_viss_params params;

	/* Channel 0 (VISS0 / PIPE0): R5F -> A72 completion (written BEFORE ack_seq = cmd_seq) */
	viss_u32 ack_seq;
	viss_u32 status;
	viss_u32 resp_in;
	viss_u32 resp_out;
	viss_u32 hw_us;
	viss_u32 frames_ok;
	viss_u32 frames_err;
	viss_u32 pipe0_status;

	/* Channel 1 (MSC0 / PIPE1, concurrent with VISS0): A72 -> R5F request */
	viss_u32 msc_cmd_seq;
	viss_u32 msc_rsv0;
	viss_u64 msc_src_pa;
	viss_u64 msc_dst_pa;
	struct vpac_msc_params msc_params;

	/* Channel 1 (MSC0 / PIPE1): R5F -> A72 completion */
	viss_u32 msc_ack_seq;
	viss_u32 msc_status;
	viss_u32 msc_resp_in;
	viss_u32 msc_resp_out;
	viss_u32 msc_hw_us;
	viss_u32 msc_pipe1_status;
};

#endif /* VPAC_R5F_IPC_H */
