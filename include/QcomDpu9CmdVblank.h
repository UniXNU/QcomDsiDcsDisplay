// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef QCOM_DPU9_CMD_VBLANK_H
#define QCOM_DPU9_CMD_VBLANK_H

#include <stddef.h>
#include <stdint.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* SM8550 MDSS / DPU 9.0 physical bases and GIC SPI 83. */
#define QCOM_DPU9_MDSS_PHYS_BASE        UINT64_C(0x0ae00000)
#define QCOM_DPU9_MDSS_MMIO_SIZE        UINT64_C(0x00001000)
#define QCOM_DPU9_MDP_PHYS_BASE         UINT64_C(0x0ae01000)
#define QCOM_DPU9_MDP_MMIO_SIZE         UINT64_C(0x0008f000)

#define QCOM_DPU9_MDSS_GIC_SPI          83u
#define QCOM_DPU9_MDSS_GIC_INTID        (32u + QCOM_DPU9_MDSS_GIC_SPI)

/* MDSS top-level IRQ status (MDSS-relative). */
#define QCOM_DPU9_MDSS_HW_INTR_STATUS   0x010u
#define QCOM_DPU9_MDSS_INTR_MDP         (1u << 0)
#define QCOM_DPU9_MDSS_INTR_DSI0        (1u << 4)

/* MDP INTF_1 (DSI0) base and CMD-mode TEAR registers (MDP-relative). */
#define QCOM_DPU9_INTF1_BASE            0x35000u
#define QCOM_DPU9_INTF_TEAR_VSYNC_SEL   0x280u
#define QCOM_DPU9_INTF_TEAR_CHECK_EN    0x284u
#define QCOM_DPU9_INTF_TEAR_SYNC_CFG    0x288u
#define QCOM_DPU9_INTF_TEAR_SYNC_HEIGHT 0x28cu
#define QCOM_DPU9_INTF_TEAR_SYNC_WRCNT  0x290u
#define QCOM_DPU9_INTF_TEAR_VSYNC_INIT  0x294u
#define QCOM_DPU9_INTF_TEAR_INT_COUNT   0x298u /* [31:16] rd_ptr_frame_count, [15:0] rd_ptr_line_count */
#define QCOM_DPU9_INTF_TEAR_SYNC_THRESH 0x29cu
#define QCOM_DPU9_INTF_TEAR_START_POS   0x2a0u
#define QCOM_DPU9_INTF_TEAR_RD_PTR_IRQ  0x2a4u
#define QCOM_DPU9_INTF_TEAR_WR_PTR_IRQ  0x2a8u
#define QCOM_DPU9_INTF_TEAR_OUT_LINE    0x2acu
#define QCOM_DPU9_INTF_TEAR_LINE_COUNT  0x2b0u
#define QCOM_DPU9_INTF_TEAR_AUTOREFRESH 0x2b4u

/* INTF_TEAR_INT_COUNT_VAL (0x298) bitfields (SM8550 DPU 9.0 / Linux dpu_hw_intf.c
 * dpu_hw_intf_get_vsync_info & MiCode fuxi-t-oss sde_hw_intf.c sde_hw_intf_get_vsync_info).
 * Note: Under Xiaomi 13's UEFI-preserved INTF_1 external-TE setup (shgt=65520),
 * [31:16] rd_ptr_frame_count does not tick on TE; use QcomDpu9CmdVblank's RD_PTR
 * IRQ counter (qcom_dpu9_cmd_vblank_irq_count) for frame-boundary tracking. */
#define QCOM_DPU9_TEAR_FRAME_COUNT_SHIFT 16u
#define QCOM_DPU9_TEAR_FRAME_COUNT_MASK  0xffffu
#define QCOM_DPU9_TEAR_LINE_COUNT_MASK   0xffffu

/* INTF_TEAR_SYNC_CONFIG_VSYNC bitfields. */
#define QCOM_DPU9_TE_VSYNC_COUNT_MASK   0x0007ffffu
#define QCOM_DPU9_TE_VSYNC_COUNTER_EN   (1u << 19)
#define QCOM_DPU9_TE_VSYNC_IN_EN        (1u << 20)

/* MDP_INTF_REV_7xxx_TEAR_OFF(1) interrupt registers (MDP-relative: 0x34800 + 1*0x1000). */
#define QCOM_DPU9_INTF1_TEAR_INTR_EN    0x35800u
#define QCOM_DPU9_INTF1_TEAR_INTR_STAT  0x35804u
#define QCOM_DPU9_INTF1_TEAR_INTR_CLR   0x35808u

/* MDP_SSPP_TOP0_INTR (Linux dpu_hwio.h INTR_EN/STATUS/CLEAR); bit 8 is PINGPONG_0 done (dpu_9_0_sm8550.h). */
#define QCOM_DPU9_MDP_INTR_EN           0x010u
#define QCOM_DPU9_MDP_INTR_STATUS       0x014u
#define QCOM_DPU9_MDP_INTR_CLEAR        0x018u
#define QCOM_DPU9_MDP_INTR_PP0_DONE     (1u << 8)

#define QCOM_DPU9_TEAR_IRQ_TE           (1u << 0)
#define QCOM_DPU9_TEAR_IRQ_WR_PTR       (1u << 1)
#define QCOM_DPU9_TEAR_IRQ_RD_PTR       (1u << 2)

/* PINGPONG_0 legacy block offset (MDP-relative, for diagnostics). */
#define QCOM_DPU9_PP0_BASE              0x69000u

/* Locked 120 Hz TE timing constants (SM8550 XO = 19.2 MHz). */
#define QCOM_DPU9_VSYNC_CLK_HZ          19200000u
#define QCOM_DPU9_LOCKED_HZ             120u
#define QCOM_DPU9_LOCKED_PERIOD_NS      8333333u
#define QCOM_DPU9_TE_THRESH_START       4u
#define QCOM_DPU9_TE_THRESH_CONTINUE    4u
#define QCOM_DPU9_VBLANK_MAX_SPURIOUS   50000u
/* 4 missed 120 Hz TE periods (~33.3 ms, strictly below NativeLegacyDisplay's 50 ms latch timeout). */
#define QCOM_DPU9_VBLANK_STALE_PERIODS  4u
#define QCOM_DPU9_VBLANK_STALE_NS       ((uint64_t)QCOM_DPU9_VBLANK_STALE_PERIODS * (uint64_t)QCOM_DPU9_LOCKED_PERIOD_NS)

typedef struct {
    uint32_t vsync_sel;
    uint32_t vsync_count;
    uint32_t sync_config_vsync;
    uint32_t sync_config_height;
    uint32_t vsync_init_val;
    uint32_t start_pos;
    uint32_t rd_ptr_irq;
    uint32_t sync_thresh;
    uint32_t sync_wrcount;
    uint32_t refresh_hz;
    uint32_t frame_period_ns;
} qcom_dpu9_cmd_te_config_t;

typedef struct {
    void *cookie;
    uint32_t (*rd_mdss)(void *cookie, uint32_t offset);
    uint32_t (*rd_mdp)(void *cookie, uint32_t offset);
    void (*wr_mdp)(void *cookie, uint32_t offset, uint32_t value);
    uint64_t (*now_abs)(void *cookie);
    void (*barrier)(void *cookie);
} qcom_dpu9_vblank_io_t;

typedef void (*qcom_dpu9_vblank_cb_t)(void *ctx);

typedef struct {
    qcom_dpu9_vblank_io_t io;
    qcom_dpu9_cmd_te_config_t te;
    bool enabled;
    volatile uint32_t armed;
    volatile uint32_t suspended;
    volatile uint32_t te_reset_pending;
    volatile uint32_t faulted;
    volatile uint32_t spurious;
    volatile uint64_t irq_count;
    volatile uint64_t last_vblank_abs;
    volatile uint64_t max_age_abs;
    qcom_dpu9_vblank_cb_t cb;
    void *cb_ctx;
    qcom_dpu9_vblank_cb_t pp_done;  /* called when PINGPONG_0 has sent a whole frame to the panel */
    void *pp_done_ctx;
} qcom_dpu9_cmd_vblank_t;

/* Compute SM8550 DPU 9.0 INTF_1 CMD-mode TE registers locked strictly to 120 Hz. */
bool qcom_dpu9_cmd_te_compute_120hz(
    uint32_t vdisplay,
    uint32_t vtotal,
    uint32_t vsync_clk_hz,
    uint32_t te_pin_select,
    qcom_dpu9_cmd_te_config_t *out);

/* Program INTF_1 CMD-mode TE registers for 120 Hz (updates SYNC_CONFIG & VSYNC_INIT_VAL). */
bool qcom_dpu9_cmd_te_program_120hz(
    qcom_dpu9_cmd_vblank_t *vb,
    uint32_t vdisplay,
    uint32_t vtotal,
    uint32_t te_pin_select);

void qcom_dpu9_cmd_vblank_init(qcom_dpu9_cmd_vblank_t *vb, const qcom_dpu9_vblank_io_t *io);
int qcom_dpu9_cmd_vblank_register(qcom_dpu9_cmd_vblank_t *vb, qcom_dpu9_vblank_cb_t cb, void *ctx);
void qcom_dpu9_cmd_vblank_arm(qcom_dpu9_cmd_vblank_t *vb, bool enable);
void qcom_dpu9_cmd_vblank_suspend(qcom_dpu9_cmd_vblank_t *vb);
void qcom_dpu9_cmd_vblank_suspend_te(qcom_dpu9_cmd_vblank_t *vb, bool reset_te);
void qcom_dpu9_cmd_vblank_resume(qcom_dpu9_cmd_vblank_t *vb);
/* Unmask the PINGPONG_0 done interrupt with a handler, or mask it (NULL). */
bool qcom_dpu9_cmd_pp_done(qcom_dpu9_cmd_vblank_t *vb, qcom_dpu9_vblank_cb_t cb, void *ctx);
uint64_t qcom_dpu9_cmd_vblank_last_abs(const qcom_dpu9_cmd_vblank_t *vb);
void qcom_dpu9_cmd_vblank_set_max_age(qcom_dpu9_cmd_vblank_t *vb, uint64_t max_age_abs);
uint64_t qcom_dpu9_cmd_vblank_irq_count(const qcom_dpu9_cmd_vblank_t *vb);

/* GIC SPI 83 interrupt handler (dispatches INTF_1 TEAR RD_PTR VBlank). */
void qcom_dpu9_cmd_vblank_isr(void *ctx);

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
void qcom_dpu9_cmd_vblank_probe(void);
void qcom_dpu9_cmd_vblank_kernel_suspend(bool reset_te);
void qcom_dpu9_cmd_vblank_kernel_resume(void);
bool qcom_dpu9_cmd_kernel_pp_done(qcom_dpu9_vblank_cb_t cb, void *ctx);
uint64_t qcom_dpu9_cmd_vblank_kernel_irq_count(void);
int sheng_dpu_vblank_register(void (*cb)(void *), void *ctx);
void sheng_dpu_vblank_arm(bool enable);
uint64_t sheng_dpu_vblank_last_abs(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* QCOM_DPU9_CMD_VBLANK_H */
