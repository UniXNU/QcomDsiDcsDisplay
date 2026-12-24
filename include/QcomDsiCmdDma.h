// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef QCOM_DSI_CMD_DMA_H
#define QCOM_DSI_CMD_DMA_H

#include <stddef.h>
#include <stdint.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* SM8550 DSI0 6G v2.7 physical base and MMIO span (raw offsets include +4 6G shift). */
#define QCOM_DSI0_PHYS_BASE             UINT64_C(0x0ae94000)
#define QCOM_DSI0_MMIO_SIZE             UINT64_C(0x00001000)

#define QCOM_DSI_REG_HW_VERSION         0x000u
#define QCOM_DSI_REG_CTRL               0x004u
#define QCOM_DSI_REG_STATUS0            0x008u
#define QCOM_DSI_REG_FIFO_STATUS        0x00cu
#define QCOM_DSI_REG_CMD_DMA_CTRL       0x03cu
#define QCOM_DSI_REG_DMA_BASE           0x048u
#define QCOM_DSI_REG_DMA_LEN            0x04cu
#define QCOM_DSI_REG_ACK_ERR_STATUS     0x068u
#define QCOM_DSI_REG_TRIG_DMA           0x090u
#define QCOM_DSI_REG_DLN0_PHY_ERR       0x0b4u
#define QCOM_DSI_REG_TIMEOUT_STATUS     0x0c0u
#define QCOM_DSI_REG_ERR_INT_MASK0      0x10cu
#define QCOM_DSI_REG_INTR_CTRL          0x110u
#define QCOM_DSI_REG_SOFT_RESET         0x118u
#define QCOM_DSI_REG_CLK_CTRL           0x11cu
#define QCOM_DSI_REG_CLK_STATUS         0x120u
#define QCOM_DSI_REG_TPG_CTRL           0x15cu
#define QCOM_DSI_REG_TPG_FIFO           0x17cu
#define QCOM_DSI_REG_TPG_FIFO_RESET     0x1ecu
#define QCOM_DSI_REG_DMA_SCHEDULE_CTRL  0x390u

/* DSI_CTRL bits */
#define QCOM_DSI_CTRL_ENABLE            (1u << 0)
#define QCOM_DSI_CTRL_VID_MODE_EN       (1u << 1)
#define QCOM_DSI_CTRL_CMD_MODE_EN       (1u << 2)
#define QCOM_DSI_CTRL_CMD_READY_MASK    (QCOM_DSI_CTRL_ENABLE | QCOM_DSI_CTRL_CMD_MODE_EN)

/* DSI_STATUS0 bits (bit 31 INTERLEAVE_OP_CONTENTION is W1C). */
#define QCOM_DSI_STATUS0_CMD_BUSY       (1u << 0)
#define QCOM_DSI_STATUS0_DMA_BUSY       (1u << 1)
#define QCOM_DSI_STATUS0_MDP_BUSY       (1u << 2)
#define QCOM_DSI_STATUS0_VID_BUSY       (1u << 3)
#define QCOM_DSI_STATUS0_DSI_BUSY       (1u << 4)
#define QCOM_DSI_STATUS0_INTERLEAVE_ERR (1u << 31)

/* Underlying DSI0 W1C error status masks (SM8550 dsi.xml / dsi_ctrl_hw_cmn.c). */
#define QCOM_DSI_FIFO_ERR_MASK          0xcccc0789u
#define QCOM_DSI_DLN0_PHY_ERR_MASK      0x00011111u
#define QCOM_DSI_TIMEOUT_ERR_MASK       0x11111111u
#define QCOM_DSI_CLK_STATUS_PLL_UNLOCK  (1u << 16)

/* Diagnostic bitmask recorded in stats.last_err_sources when clearing BIT 24. */
#define QCOM_DSI_ERR_SRC_INTERLEAVE     (1u << 0)
#define QCOM_DSI_ERR_SRC_FIFO           (1u << 1)
#define QCOM_DSI_ERR_SRC_ACK            (1u << 2)
#define QCOM_DSI_ERR_SRC_PHY            (1u << 3)
#define QCOM_DSI_ERR_SRC_TIMEOUT        (1u << 4)
#define QCOM_DSI_ERR_SRC_PLL_UNLOCK     (1u << 5)

/* DSI_CMD_DMA_CTRL bits */
#define QCOM_DSI_CMD_DMA_LOW_POWER      (1u << 26)
#define QCOM_DSI_CMD_DMA_EMBEDDED_MODE  (1u << 28)
#define QCOM_DSI_CMD_DMA_BROADCAST_EN   (1u << 31)
#define QCOM_DSI_CMD_DMA_PRESERVE_MASK  0x2bffffffu

/* DSI_INTR_CTRL (0x110) bits (even bits = W1C status; odd bits = GIC SPI 83 IRQ enable masks). */
#define QCOM_DSI_INT_CMD_DMA_DONE       (1u << 0)
#define QCOM_DSI_INT_CMD_DMA_DONE_MASK  (1u << 1)
#define QCOM_DSI_INT_CMD_MDP_DONE       (1u << 8)
#define QCOM_DSI_INT_CMD_MDP_DONE_MASK  (1u << 9)
#define QCOM_DSI_INT_CMD_STR0_DONE      (1u << 10)
#define QCOM_DSI_INT_CMD_STR0_DONE_MASK (1u << 11)
#define QCOM_DSI_INT_CMD_STR1_DONE      (1u << 12)
#define QCOM_DSI_INT_CMD_STR1_DONE_MASK (1u << 13)
#define QCOM_DSI_INT_CMD_STR2_DONE      (1u << 14)
#define QCOM_DSI_INT_CMD_STR2_DONE_MASK (1u << 15)
#define QCOM_DSI_INT_VIDEO_DONE         (1u << 16)
#define QCOM_DSI_INT_VIDEO_DONE_MASK    (1u << 17)
#define QCOM_DSI_INT_BTA_DONE           (1u << 20)
#define QCOM_DSI_INT_BTA_DONE_MASK      (1u << 21)
#define QCOM_DSI_INT_ERROR              (1u << 24)
#define QCOM_DSI_INT_ERROR_MASK         (1u << 25)
#define QCOM_DSI_INT_DYN_REFRESH_DONE   (1u << 28)
#define QCOM_DSI_INT_DYN_REFRESH_MASK   (1u << 29)
#define QCOM_DSI_INT_DESKEW_DONE        (1u << 30)
#define QCOM_DSI_INT_DESKEW_DONE_MASK   (1u << 31)
#define QCOM_DSI_INT_STATUS_BITS        0x55115501u
#define QCOM_DSI_INT_ENABLE_MASK_BITS   (QCOM_DSI_INT_CMD_DMA_DONE_MASK | \
                                         QCOM_DSI_INT_CMD_MDP_DONE_MASK | \
                                         QCOM_DSI_INT_CMD_STR0_DONE_MASK | \
                                         QCOM_DSI_INT_CMD_STR1_DONE_MASK | \
                                         QCOM_DSI_INT_CMD_STR2_DONE_MASK | \
                                         QCOM_DSI_INT_VIDEO_DONE_MASK | \
                                         QCOM_DSI_INT_BTA_DONE_MASK | \
                                         QCOM_DSI_INT_ERROR_MASK | \
                                         QCOM_DSI_INT_DYN_REFRESH_MASK | \
                                         QCOM_DSI_INT_DESKEW_DONE_MASK)

/* DSI_TPG_CTRL value enabling Command-DMA TPG FIFO push mode. */
#define QCOM_DSI_TPG_CTRL_CMD_FIFO      0x00030006u

/* MIPI DSI DCS packet data types and MSM DMA header flags. */
#define QCOM_MIPI_DSI_DCS_SHORT_WRITE       0x05u
#define QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM 0x15u
#define QCOM_MIPI_DSI_DCS_LONG_WRITE        0x39u

#define QCOM_DSI_DMA_FLAG_LAST          0x80u
#define QCOM_DSI_DMA_FLAG_LONG          0x40u
#define QCOM_DSI_DMA_FLAG_BTA           0x20u

#define QCOM_DSI_MAX_TPG_WORDS          16u
#define QCOM_DSI_DEFAULT_TIMEOUT_US     50000u
/* Wait up to 20 ms (> 2x 120 Hz frames and > 1x 60 Hz frame) for CMD-mode MDP_BUSY == 0.
 * Under continuous 120 Hz INTF_1_TEAR_AUTOREFRESH, STATUS0.MDP_BUSY == 0 is an unlatched
 * ~300-1000 us inter-frame idle valley: fine-poll (10 us for 200 us, then 25 us through
 * 9500 us > 1 full 120 Hz period) so IOSleep(1) never aliases across the idle valley,
 * then drop to 1 ms sleep steps beyond 9500 us for 60 Hz frames or stuck-MDP teardown. */
#define QCOM_DSI_MDP_QUIESCE_US         20000u
#define QCOM_DSI_MDP_FINE_POLL_US       9500u
#define QCOM_DSI_MDP_FINE_STEP_US       25u
#define QCOM_DSI_KICKOFF_QUIESCE_US     17000u
#define QCOM_DSI_SPIN_BUDGET_US         200u

typedef enum {
    QCOM_DSI_TX_HS = 0,
    QCOM_DSI_TX_LP = 1,
} qcom_dsi_tx_mode_t;

typedef enum {
    QCOM_DSI_OK                 = 0,
    QCOM_DSI_ERR_INVALID_ARG    = -1,
    QCOM_DSI_ERR_NOT_CMD_MODE   = -2,
    QCOM_DSI_ERR_DMA_BUSY       = -3,
    QCOM_DSI_ERR_TPG_IN_USE     = -4,
    QCOM_DSI_ERR_LINK_PRE_ERR   = -5,
    QCOM_DSI_ERR_LINK_POST_ERR  = -6,
    QCOM_DSI_ERR_TIMEOUT        = -7,
    QCOM_DSI_ERR_MDP_BUSY       = -8,
    QCOM_DSI_ERR_NOT_MAPPED     = -9,
} qcom_dsi_status_t;

typedef struct {
    uint8_t dt;
    uint8_t payload_len;
    const uint8_t *payload;
    uint32_t post_delay_us;
} qcom_dsi_dcs_cmd_t;

typedef struct {
    void *cookie;
    uint32_t (*rd32)(void *cookie, uint32_t offset);
    void (*wr32)(void *cookie, uint32_t offset, uint32_t value);
    void (*delay_us)(void *cookie, uint32_t us);
    void (*barrier)(void *cookie);
    void (*lock)(void *cookie);
    void (*unlock)(void *cookie);
} qcom_dsi_io_ops_t;

typedef bool (*qcom_dsi_busy_fn_t)(void *cookie);

typedef struct {
    uint64_t tx_ok;
    uint64_t tx_fail;
    uint32_t max_tx_us;
    int32_t last_err;
    uint32_t error_clears;
    uint32_t deferred_resets;
    uint32_t last_err_sources;
    uint32_t last_err_mask0;
    uint32_t max_mdp_wait_us;
    uint32_t last_status0;
} qcom_dsi_cmd_dma_stats_t;

typedef struct {
    qcom_dsi_io_ops_t io;
    uint32_t timeout_us;
    uint8_t virtual_channel;
    bool initialized;
    qcom_dsi_cmd_dma_stats_t stats;
    qcom_dsi_busy_fn_t is_kickoff_pending;
    void *busy_cookie;
    bool pending_restore;
    uint32_t saved_dma;
    uint32_t saved_sched;
    uint32_t saved_len;
} qcom_dsi_cmd_dma_t;

/* Page-safe MMIO range alignment helper (supports both 4 KiB and 16 KiB CPU pages). */
static inline bool qcom_dsi_page_align(
    uint64_t phys,
    uint64_t bytes,
    uint64_t page_size,
    uint64_t *aligned_phys,
    uint64_t *aligned_span,
    uint64_t *page_offset)
{
    if (!bytes || !page_size || (page_size & (page_size - 1u)) != 0u) {
        return false;
    }
    const uint64_t page_mask = page_size - 1u;
    const uint64_t off = phys & page_mask;
    if (bytes > UINT64_MAX - off || bytes + off > UINT64_MAX - page_mask) {
        return false;
    }
    const uint64_t base = phys - off;
    const uint64_t span = (bytes + off + page_mask) & ~page_mask;
    if (aligned_phys) *aligned_phys = base;
    if (aligned_span) *aligned_span = span;
    if (page_offset) *page_offset = off;
    return true;
}

void qcom_dsi_cmd_dma_init(qcom_dsi_cmd_dma_t *dma, const qcom_dsi_io_ops_t *io);

/* Mask all polled-only DSI0 IRQ enable bits in DSI_INTR_CTRL (0x110) and W1C stale status
 * so DSI0 never asserts unhandled MDSS_HW_INTR_STATUS bit 4 on shared GIC SPI 83. */
void qcom_dsi_cmd_dma_mask_irqs(qcom_dsi_cmd_dma_t *dma);

/* Register an optional DPU CMD-mode kickoff-pending predicate checked under the DSI0 lock
 * before touching TPG/CMD-DMA registers. */
void qcom_dsi_cmd_dma_set_busy_hook(
    qcom_dsi_cmd_dma_t *dma,
    qcom_dsi_busy_fn_t is_kickoff_pending,
    void *cookie);

/* Pack a 4-byte MIPI DSI short write (DT 0x05 or 0x15) into MSM DMA wire format. */
int qcom_dsi_pack_short(
    uint8_t vc,
    uint8_t dt,
    uint8_t d0,
    uint8_t d1,
    bool last_pkt,
    uint32_t *out_word);

/* Pack a MIPI DSI long write (DT 0x39) into 4-byte aligned MSM DMA words (0xFF padded). */
int qcom_dsi_pack_long(
    uint8_t vc,
    uint8_t dt,
    const uint8_t *payload,
    size_t payload_len,
    bool last_pkt,
    uint32_t *out_words,
    size_t max_words,
    size_t *out_word_count);

/* Frame any DCS short/long command (0x05, 0x15, 0x39) into MSM DMA words. */
int qcom_dsi_pack_dcs(
    uint8_t vc,
    uint8_t dt,
    const uint8_t *payload,
    size_t payload_len,
    bool last_pkt,
    uint32_t *out_words,
    size_t max_words,
    size_t *out_word_count);

/* Transmit pre-framed MSM DMA words through DSI0 Command-DMA TPG FIFO. */
int qcom_dsi_cmd_dma_tx_words(
    qcom_dsi_cmd_dma_t *dma,
    const uint32_t *words,
    size_t word_count,
    qcom_dsi_tx_mode_t mode);

/* Transmit one MIPI DCS command in HS or LP mode, serialized with DPU CMD scanout. */
int qcom_dsi_cmd_dma_tx_dcs(
    qcom_dsi_cmd_dma_t *dma,
    uint8_t dt,
    const uint8_t *payload,
    size_t payload_len,
    qcom_dsi_tx_mode_t mode);

/* Transmit an ordered batch of MIPI DCS commands under a single lock acquisition. */
int qcom_dsi_cmd_dma_tx_batch(
    qcom_dsi_cmd_dma_t *dma,
    const qcom_dsi_dcs_cmd_t *cmds,
    size_t count,
    qcom_dsi_tx_mode_t mode);

/* Kernel-mode default DSI0 MMIO singleton (16 KiB page-safe mapping) and shared
 * serialization lock coordinating DPU9 CMD-mode CTL_0 kickoffs with DSI0 CMD-DMA. */
#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
qcom_dsi_cmd_dma_t *qcom_dsi0_kernel_dma(void);
void qcom_dsi_cmd_lock(void);
void qcom_dsi_cmd_unlock(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* QCOM_DSI_CMD_DMA_H */
