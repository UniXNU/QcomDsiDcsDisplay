// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "QcomDsiCmdDma.h"

#include <string.h>

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <mach/vm_param.h>
#endif

static inline uint32_t dsi_rd(const qcom_dsi_cmd_dma_t *dma, uint32_t reg)
{
    return dma->io.rd32(dma->io.cookie, reg);
}

static inline void dsi_wr(const qcom_dsi_cmd_dma_t *dma, uint32_t reg, uint32_t value)
{
    dma->io.wr32(dma->io.cookie, reg, value);
    if (dma->io.barrier) {
        dma->io.barrier(dma->io.cookie);
    }
}

static inline void dsi_delay(const qcom_dsi_cmd_dma_t *dma, uint32_t us)
{
    if (dma->io.delay_us && us > 0u) {
        dma->io.delay_us(dma->io.cookie, us);
    }
}

/* Read & clear underlying SM8550 DSI0 error status registers and W1C DSI_INTR_CTRL BIT 24
 * (QCOM_DSI_INT_ERROR) while keeping all polled-only IRQ enable mask bits cleared to 0. */
static void dsi_clear_link_errors_locked(qcom_dsi_cmd_dma_t *dma)
{
    uint32_t err_sources = 0u;
    const uint32_t err_mask0 = dsi_rd(dma, QCOM_DSI_REG_ERR_INT_MASK0);
    const uint32_t intr = dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL);

    const uint32_t st0 = dsi_rd(dma, QCOM_DSI_REG_STATUS0);
    if ((st0 & QCOM_DSI_STATUS0_INTERLEAVE_ERR) != 0u) {
        err_sources |= QCOM_DSI_ERR_SRC_INTERLEAVE;
        dsi_wr(dma, QCOM_DSI_REG_STATUS0, QCOM_DSI_STATUS0_INTERLEAVE_ERR);
    }

    const uint32_t fifo = dsi_rd(dma, QCOM_DSI_REG_FIFO_STATUS) & QCOM_DSI_FIFO_ERR_MASK;
    if (fifo != 0u) {
        err_sources |= QCOM_DSI_ERR_SRC_FIFO;
        dsi_wr(dma, QCOM_DSI_REG_FIFO_STATUS, fifo);
    }

    const uint32_t ack = dsi_rd(dma, QCOM_DSI_REG_ACK_ERR_STATUS);
    if (ack != 0u) {
        err_sources |= QCOM_DSI_ERR_SRC_ACK;
        /* Qualcomm DSI hardware requires writing status followed by 0 to clear ACK_ERR_STATUS. */
        dsi_wr(dma, QCOM_DSI_REG_ACK_ERR_STATUS, ack);
        dsi_wr(dma, QCOM_DSI_REG_ACK_ERR_STATUS, 0u);
    }

    const uint32_t phy = dsi_rd(dma, QCOM_DSI_REG_DLN0_PHY_ERR) & QCOM_DSI_DLN0_PHY_ERR_MASK;
    if (phy != 0u) {
        err_sources |= QCOM_DSI_ERR_SRC_PHY;
        dsi_wr(dma, QCOM_DSI_REG_DLN0_PHY_ERR, phy);
    }

    const uint32_t to = dsi_rd(dma, QCOM_DSI_REG_TIMEOUT_STATUS) & QCOM_DSI_TIMEOUT_ERR_MASK;
    if (to != 0u) {
        err_sources |= QCOM_DSI_ERR_SRC_TIMEOUT;
        dsi_wr(dma, QCOM_DSI_REG_TIMEOUT_STATUS, to);
    }

    const uint32_t clk = dsi_rd(dma, QCOM_DSI_REG_CLK_STATUS) & QCOM_DSI_CLK_STATUS_PLL_UNLOCK;
    if (clk != 0u) {
        err_sources |= QCOM_DSI_ERR_SRC_PLL_UNLOCK;
        dsi_wr(dma, QCOM_DSI_REG_CLK_STATUS, clk);
    }

    const uint32_t keep = intr & ~(QCOM_DSI_INT_STATUS_BITS | QCOM_DSI_INT_ENABLE_MASK_BITS);
    dsi_wr(dma, QCOM_DSI_REG_INTR_CTRL, keep | QCOM_DSI_INT_ERROR | QCOM_DSI_INT_CMD_DMA_DONE);

    dma->stats.error_clears += 1u;
    dma->stats.last_err_sources = err_sources;
    dma->stats.last_err_mask0 = err_mask0;
}

static void dsi_mask_irqs_locked(qcom_dsi_cmd_dma_t *dma)
{
    if (!dma || !dma->initialized) {
        return;
    }
    const uint32_t cur = dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL);
    if ((cur & QCOM_DSI_INT_ERROR) != 0u) {
        dsi_clear_link_errors_locked(dma);
    }
    const uint32_t after = dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL);
    const uint32_t keep = after & ~(QCOM_DSI_INT_STATUS_BITS | QCOM_DSI_INT_ENABLE_MASK_BITS);
    dsi_wr(dma, QCOM_DSI_REG_INTR_CTRL, keep | (after & QCOM_DSI_INT_STATUS_BITS));
}

static void qcom_dsi_cmd_dma_init_common(
    qcom_dsi_cmd_dma_t *dma,
    const qcom_dsi_io_ops_t *io,
    bool take_lock)
{
    if (!dma) {
        return;
    }
    memset(dma, 0, sizeof(*dma));
    if (io) {
        dma->io = *io;
    }
    dma->timeout_us = QCOM_DSI_DEFAULT_TIMEOUT_US;
    dma->virtual_channel = 0u;
    dma->initialized = (io && io->rd32 && io->wr32);
    if (dma->initialized) {
        if (take_lock) {
            qcom_dsi_cmd_dma_mask_irqs(dma);
        } else {
            dsi_mask_irqs_locked(dma);
        }
    }
}

void qcom_dsi_cmd_dma_init(qcom_dsi_cmd_dma_t *dma, const qcom_dsi_io_ops_t *io)
{
    qcom_dsi_cmd_dma_init_common(dma, io, true);
}

void qcom_dsi_cmd_dma_mask_irqs(qcom_dsi_cmd_dma_t *dma)
{
    if (!dma || !dma->initialized) {
        return;
    }
    if (dma->io.lock) {
        dma->io.lock(dma->io.cookie);
    }
    dsi_mask_irqs_locked(dma);
    if (dma->io.unlock) {
        dma->io.unlock(dma->io.cookie);
    }
}

void qcom_dsi_cmd_dma_set_busy_hook(
    qcom_dsi_cmd_dma_t *dma,
    qcom_dsi_busy_fn_t is_kickoff_pending,
    void *cookie)
{
    if (!dma) {
        return;
    }
    if (dma->io.lock) {
        dma->io.lock(dma->io.cookie);
    }
    dma->is_kickoff_pending = is_kickoff_pending;
    dma->busy_cookie = cookie;
    if (dma->io.unlock) {
        dma->io.unlock(dma->io.cookie);
    }
}

int qcom_dsi_pack_short(
    uint8_t vc,
    uint8_t dt,
    uint8_t d0,
    uint8_t d1,
    bool last_pkt,
    uint32_t *out_word)
{
    if (!out_word) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    if (dt != QCOM_MIPI_DSI_DCS_SHORT_WRITE && dt != QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    const uint8_t b0 = d0;
    const uint8_t b1 = (dt == QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM) ? d1 : 0x00u;
    const uint8_t b2 = (uint8_t)(((vc & 3u) << 6) | (dt & 0x3fu));
    const uint8_t b3 = last_pkt ? QCOM_DSI_DMA_FLAG_LAST : 0x00u;
    *out_word = (uint32_t)b0 |
                ((uint32_t)b1 << 8) |
                ((uint32_t)b2 << 16) |
                ((uint32_t)b3 << 24);
    return QCOM_DSI_OK;
}

int qcom_dsi_pack_long(
    uint8_t vc,
    uint8_t dt,
    const uint8_t *payload,
    size_t payload_len,
    bool last_pkt,
    uint32_t *out_words,
    size_t max_words,
    size_t *out_word_count)
{
    if (!payload || !payload_len || !out_words || !out_word_count) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    if (dt != QCOM_MIPI_DSI_DCS_LONG_WRITE || payload_len > 0xffffu) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    const size_t payload_words = (payload_len + 3u) / 4u;
    const size_t total_words = 1u + payload_words;
    if (total_words > max_words || total_words > QCOM_DSI_MAX_TPG_WORDS) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }

    const uint8_t b0 = (uint8_t)(payload_len & 0xffu);
    const uint8_t b1 = (uint8_t)((payload_len >> 8) & 0xffu);
    const uint8_t b2 = (uint8_t)(((vc & 3u) << 6) | (dt & 0x3fu));
    const uint8_t b3 = (uint8_t)(QCOM_DSI_DMA_FLAG_LONG | (last_pkt ? QCOM_DSI_DMA_FLAG_LAST : 0u));
    out_words[0] = (uint32_t)b0 |
                   ((uint32_t)b1 << 8) |
                   ((uint32_t)b2 << 16) |
                   ((uint32_t)b3 << 24);

    for (size_t w = 0; w < payload_words; ++w) {
        uint8_t lane[4] = {0xffu, 0xffu, 0xffu, 0xffu};
        for (size_t k = 0; k < 4u; ++k) {
            const size_t idx = w * 4u + k;
            if (idx < payload_len) {
                lane[k] = payload[idx];
            }
        }
        out_words[1u + w] = (uint32_t)lane[0] |
                            ((uint32_t)lane[1] << 8) |
                            ((uint32_t)lane[2] << 16) |
                            ((uint32_t)lane[3] << 24);
    }

    *out_word_count = total_words;
    return QCOM_DSI_OK;
}

int qcom_dsi_pack_dcs(
    uint8_t vc,
    uint8_t dt,
    const uint8_t *payload,
    size_t payload_len,
    bool last_pkt,
    uint32_t *out_words,
    size_t max_words,
    size_t *out_word_count)
{
    if (!payload || !payload_len || !out_words || !out_word_count || max_words < 1u) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    if (dt == QCOM_MIPI_DSI_DCS_SHORT_WRITE) {
        if (payload_len < 1u) {
            return QCOM_DSI_ERR_INVALID_ARG;
        }
        const int rc = qcom_dsi_pack_short(vc, dt, payload[0], 0u, last_pkt, &out_words[0]);
        if (rc == QCOM_DSI_OK) {
            *out_word_count = 1u;
        }
        return rc;
    }
    if (dt == QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM) {
        if (payload_len < 2u) {
            return QCOM_DSI_ERR_INVALID_ARG;
        }
        const int rc = qcom_dsi_pack_short(vc, dt, payload[0], payload[1], last_pkt, &out_words[0]);
        if (rc == QCOM_DSI_OK) {
            *out_word_count = 1u;
        }
        return rc;
    }
    if (dt == QCOM_MIPI_DSI_DCS_LONG_WRITE) {
        return qcom_dsi_pack_long(vc, dt, payload, payload_len, last_pkt, out_words, max_words, out_word_count);
    }
    return QCOM_DSI_ERR_INVALID_ARG;
}

static bool dsi_wait_mdp_idle_locked(qcom_dsi_cmd_dma_t *dma, uint32_t budget_us)
{
    uint32_t waited_us = 0u;
    uint32_t st0 = dsi_rd(dma, QCOM_DSI_REG_STATUS0);
    while ((st0 & QCOM_DSI_STATUS0_MDP_BUSY) != 0u) {
        if (waited_us >= budget_us) {
            dma->stats.last_status0 = st0;
            if (waited_us > dma->stats.max_mdp_wait_us) {
                dma->stats.max_mdp_wait_us = waited_us;
            }
            return false;
        }
        uint32_t step;
        if (waited_us < QCOM_DSI_SPIN_BUDGET_US) {
            step = 10u;
        } else if (waited_us < QCOM_DSI_MDP_FINE_POLL_US) {
            step = QCOM_DSI_MDP_FINE_STEP_US;
        } else {
            step = 1000u;
        }
        const uint32_t rem = budget_us - waited_us;
        const uint32_t dt = (step < rem) ? step : rem;
        dsi_delay(dma, dt);
        waited_us += dt;
        st0 = dsi_rd(dma, QCOM_DSI_REG_STATUS0);
    }
    dma->stats.last_status0 = st0;
    if (waited_us > dma->stats.max_mdp_wait_us) {
        dma->stats.max_mdp_wait_us = waited_us;
    }
    return true;
}

static void dsi_restore_tpg_dma_locked(
    const qcom_dsi_cmd_dma_t *dma,
    uint32_t saved_dma,
    uint32_t saved_sched,
    uint32_t saved_len)
{
    dsi_wr(dma, QCOM_DSI_REG_TPG_CTRL, 0u);
    dsi_wr(dma, QCOM_DSI_REG_TPG_FIFO_RESET, 1u);
    dsi_delay(dma, 2u);
    dsi_wr(dma, QCOM_DSI_REG_TPG_FIFO_RESET, 0u);
    dsi_wr(dma, QCOM_DSI_REG_CMD_DMA_CTRL, saved_dma);
    dsi_wr(dma, QCOM_DSI_REG_DMA_SCHEDULE_CTRL, saved_sched);
    dsi_wr(dma, QCOM_DSI_REG_DMA_LEN, saved_len);
}

static int tx_words_locked(
    qcom_dsi_cmd_dma_t *dma,
    const uint32_t *words,
    size_t word_count,
    qcom_dsi_tx_mode_t mode)
{
    if ((dsi_rd(dma, QCOM_DSI_REG_CTRL) & QCOM_DSI_CTRL_CMD_READY_MASK) != QCOM_DSI_CTRL_CMD_READY_MASK) {
        return QCOM_DSI_ERR_NOT_CMD_MODE;
    }

    /* Wait for any already-armed DPU9 CMD-mode CTL_0 kickoff to latch on TE before touching DSI0. */
    if (dma->is_kickoff_pending) {
        uint32_t kickoff_wait_us = 0u;
        bool saw_pending = false;
        while (dma->is_kickoff_pending(dma->busy_cookie)) {
            saw_pending = true;
            if (kickoff_wait_us >= QCOM_DSI_KICKOFF_QUIESCE_US) {
                break;
            }
            const uint32_t step = (kickoff_wait_us < QCOM_DSI_SPIN_BUDGET_US) ? 10u : 1000u;
            const uint32_t rem = QCOM_DSI_KICKOFF_QUIESCE_US - kickoff_wait_us;
            const uint32_t dt = (step < rem) ? step : rem;
            dsi_delay(dma, dt);
            kickoff_wait_us += dt;
        }
        if (saw_pending && !dma->is_kickoff_pending(dma->busy_cookie)) {
            /* Let TE-triggered MDP pixel burst assert STATUS0.MDP_BUSY before inspecting idle state. */
            dsi_delay(dma, 50u);
        }
    }

    /* Serialize against active CMD-mode MDP pixel bursts before touching TPG/DMA. */
    if (!dsi_wait_mdp_idle_locked(dma, QCOM_DSI_MDP_QUIESCE_US)) {
        dma->stats.tx_fail += 1u;
        dma->stats.last_err = QCOM_DSI_ERR_MDP_BUSY;
        return QCOM_DSI_ERR_MDP_BUSY;
    }

    /* Finish any TPG/DMA teardown safely deferred when MDP_BUSY was active on a prior TX. */
    if (dma->pending_restore) {
        dsi_restore_tpg_dma_locked(dma, dma->saved_dma, dma->saved_sched, dma->saved_len);
        dma->pending_restore = false;
    }

    const uint32_t st0 = dsi_rd(dma, QCOM_DSI_REG_STATUS0);
    dma->stats.last_status0 = st0;
    if ((st0 & QCOM_DSI_STATUS0_DMA_BUSY) != 0u) {
        dma->stats.tx_fail += 1u;
        dma->stats.last_err = QCOM_DSI_ERR_DMA_BUSY;
        return QCOM_DSI_ERR_DMA_BUSY;
    }
    if (dsi_rd(dma, QCOM_DSI_REG_TPG_CTRL) != 0u) {
        return QCOM_DSI_ERR_TPG_IN_USE;
    }
    if ((dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL) & QCOM_DSI_INT_ERROR) != 0u) {
        dsi_clear_link_errors_locked(dma);
        if ((dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL) & QCOM_DSI_INT_ERROR) != 0u) {
            dma->stats.tx_fail += 1u;
            dma->stats.last_err = QCOM_DSI_ERR_LINK_PRE_ERR;
            return QCOM_DSI_ERR_LINK_PRE_ERR;
        }
    }

    const uint32_t saved_dma = dsi_rd(dma, QCOM_DSI_REG_CMD_DMA_CTRL);
    const uint32_t saved_sched = dsi_rd(dma, QCOM_DSI_REG_DMA_SCHEDULE_CTRL);
    const uint32_t saved_len = dsi_rd(dma, QCOM_DSI_REG_DMA_LEN);

    /* Clear stale CMD_DMA_DONE W1C status and keep all polled-only IRQ enable bits masked to 0. */
    const uint32_t pre_intr = dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL);
    const uint32_t pre_keep = pre_intr & ~(QCOM_DSI_INT_STATUS_BITS | QCOM_DSI_INT_ENABLE_MASK_BITS);
    dsi_wr(dma, QCOM_DSI_REG_INTR_CTRL, pre_keep | QCOM_DSI_INT_CMD_DMA_DONE);

    /* Enable TPG Command-DMA FIFO and push words in 64-bit pairs. */
    dsi_wr(dma, QCOM_DSI_REG_TPG_CTRL, QCOM_DSI_TPG_CTRL_CMD_FIFO);
    for (size_t i = 0; i < word_count; i += 2u) {
        dsi_wr(dma, QCOM_DSI_REG_TPG_FIFO, words[i]);
        dsi_wr(dma, QCOM_DSI_REG_TPG_FIFO, (i + 1u < word_count) ? words[i + 1u] : 0u);
    }

    uint32_t tx_dma = (saved_dma & QCOM_DSI_CMD_DMA_PRESERVE_MASK) | QCOM_DSI_CMD_DMA_EMBEDDED_MODE;
    if (mode == QCOM_DSI_TX_LP) {
        tx_dma |= QCOM_DSI_CMD_DMA_LOW_POWER;
    }
    dsi_wr(dma, QCOM_DSI_REG_CMD_DMA_CTRL, tx_dma);
    dsi_wr(dma, QCOM_DSI_REG_DMA_SCHEDULE_CTRL, saved_sched & ~2u);
    dsi_wr(dma, QCOM_DSI_REG_DMA_LEN, (uint32_t)(word_count * 4u));
    dsi_wr(dma, QCOM_DSI_REG_TRIG_DMA, 1u);

    int rc = QCOM_DSI_ERR_TIMEOUT;
    uint32_t intr_status = 0u;
    uint32_t elapsed_us = 0u;
    const uint32_t limit_us = dma->timeout_us ? dma->timeout_us : QCOM_DSI_DEFAULT_TIMEOUT_US;

    while (elapsed_us < limit_us) {
        intr_status = dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL);
        if ((intr_status & QCOM_DSI_INT_ERROR) != 0u) {
            rc = QCOM_DSI_ERR_LINK_POST_ERR;
            break;
        }
        if ((intr_status & QCOM_DSI_INT_CMD_DMA_DONE) != 0u) {
            rc = QCOM_DSI_OK;
            break;
        }
        const uint32_t step = (elapsed_us < QCOM_DSI_SPIN_BUDGET_US) ? 10u : 1000u;
        const uint32_t rem = limit_us - elapsed_us;
        const uint32_t dt = (step < rem) ? step : rem;
        dsi_delay(dma, dt);
        elapsed_us += dt;
    }

    /* Acknowledge CMD_DMA_DONE and clear sticky BIT 24 (ERROR) + underlying error registers
     * while keeping polled-only IRQ enable bits masked to 0. */
    intr_status = dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL);
    if (rc == QCOM_DSI_ERR_LINK_POST_ERR || (intr_status & QCOM_DSI_INT_ERROR) != 0u) {
        dsi_clear_link_errors_locked(dma);
    } else {
        const uint32_t post_keep = intr_status & ~(QCOM_DSI_INT_STATUS_BITS | QCOM_DSI_INT_ENABLE_MASK_BITS);
        dsi_wr(dma, QCOM_DSI_REG_INTR_CTRL, post_keep | QCOM_DSI_INT_CMD_DMA_DONE);
    }

    /* Safe teardown: NEVER pulse TPG_FIFO_RESET or clobber CMD_DMA_CTRL/DMA_SCHEDULE_CTRL/DMA_LEN
     * while STATUS0.MDP_BUSY is asserted. Wait boundedly for MDP idle; if still busy, defer restore. */
    if (dsi_wait_mdp_idle_locked(dma, QCOM_DSI_MDP_QUIESCE_US)) {
        dsi_restore_tpg_dma_locked(dma, saved_dma, saved_sched, saved_len);
        dma->pending_restore = false;
    } else {
        dma->pending_restore = true;
        dma->saved_dma = saved_dma;
        dma->saved_sched = saved_sched;
        dma->saved_len = saved_len;
        dma->stats.deferred_resets += 1u;
    }

    if (elapsed_us > dma->stats.max_tx_us) {
        dma->stats.max_tx_us = elapsed_us;
    }
    if (rc == QCOM_DSI_OK) {
        dma->stats.tx_ok += 1u;
    } else {
        dma->stats.tx_fail += 1u;
        dma->stats.last_err = rc;
    }
    return rc;
}

int qcom_dsi_cmd_dma_tx_words(
    qcom_dsi_cmd_dma_t *dma,
    const uint32_t *words,
    size_t word_count,
    qcom_dsi_tx_mode_t mode)
{
    if (!dma || !dma->initialized || !words || !word_count || word_count > QCOM_DSI_MAX_TPG_WORDS) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    if (dma->io.lock) {
        dma->io.lock(dma->io.cookie);
    }
    const int rc = tx_words_locked(dma, words, word_count, mode);
    if (dma->io.unlock) {
        dma->io.unlock(dma->io.cookie);
    }
    return rc;
}

int qcom_dsi_cmd_dma_tx_dcs(
    qcom_dsi_cmd_dma_t *dma,
    uint8_t dt,
    const uint8_t *payload,
    size_t payload_len,
    qcom_dsi_tx_mode_t mode)
{
    uint32_t words[QCOM_DSI_MAX_TPG_WORDS];
    size_t word_count = 0u;
    if (!dma || !dma->initialized) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    const int prc = qcom_dsi_pack_dcs(dma->virtual_channel, dt, payload, payload_len,
                                      true, words, QCOM_DSI_MAX_TPG_WORDS, &word_count);
    if (prc != QCOM_DSI_OK) {
        return prc;
    }
    return qcom_dsi_cmd_dma_tx_words(dma, words, word_count, mode);
}

int qcom_dsi_cmd_dma_tx_batch(
    qcom_dsi_cmd_dma_t *dma,
    const qcom_dsi_dcs_cmd_t *cmds,
    size_t count,
    qcom_dsi_tx_mode_t mode)
{
    if (!dma || !dma->initialized || !cmds || !count) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    if (dma->io.lock) {
        dma->io.lock(dma->io.cookie);
    }
    int rc = QCOM_DSI_OK;
    for (size_t i = 0; i < count; ++i) {
        uint32_t words[QCOM_DSI_MAX_TPG_WORDS];
        size_t word_count = 0u;
        rc = qcom_dsi_pack_dcs(dma->virtual_channel, cmds[i].dt, cmds[i].payload,
                               cmds[i].payload_len, true, words,
                               QCOM_DSI_MAX_TPG_WORDS, &word_count);
        if (rc != QCOM_DSI_OK) {
            break;
        }
        rc = tx_words_locked(dma, words, word_count, mode);
        if (rc != QCOM_DSI_OK) {
            break;
        }
        if (cmds[i].post_delay_us > 0u) {
            dsi_delay(dma, cmds[i].post_delay_us);
        }
    }
    if (dma->io.unlock) {
        dma->io.unlock(dma->io.cookie);
    }
    return rc;
}

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
typedef struct {
    IOMemoryMap *map;
    volatile uint8_t *va;
    IOLock *lock;
    qcom_dsi_cmd_dma_t dma;
    bool ready;
} qcom_dsi0_kernel_ctx_t;

static qcom_dsi0_kernel_ctx_t g_dsi0_kernel;
static IOLock *volatile g_dsi0_shared_lock;

static IOLock *dsi0_ensure_shared_lock(void)
{
    IOLock *lock = __atomic_load_n(&g_dsi0_shared_lock, __ATOMIC_ACQUIRE);
    if (lock) {
        return lock;
    }
    IOLock *fresh = IOLockAlloc();
    if (!fresh) {
        return NULL;
    }
    IOLock *expected = NULL;
    if (!__atomic_compare_exchange_n(&g_dsi0_shared_lock, &expected, fresh, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        IOLockFree(fresh);
        return expected;
    }
    return fresh;
}

void qcom_dsi_cmd_lock(void)
{
    IOLock *lock = dsi0_ensure_shared_lock();
    if (lock) {
        IOLockLock(lock);
    }
}

void qcom_dsi_cmd_unlock(void)
{
    IOLock *lock = __atomic_load_n(&g_dsi0_shared_lock, __ATOMIC_ACQUIRE);
    if (lock) {
        IOLockUnlock(lock);
    }
}

static uint32_t k_dsi0_rd32(void *cookie, uint32_t off)
{
    const qcom_dsi0_kernel_ctx_t *ctx = (const qcom_dsi0_kernel_ctx_t *)cookie;
    return *(const volatile uint32_t *)(ctx->va + off);
}

static void k_dsi0_wr32(void *cookie, uint32_t off, uint32_t val)
{
    qcom_dsi0_kernel_ctx_t *ctx = (qcom_dsi0_kernel_ctx_t *)cookie;
    *(volatile uint32_t *)(ctx->va + off) = val;
}

static void k_dsi0_delay_us(void *cookie, uint32_t us)
{
    (void)cookie;
    if (us >= 1000u) {
        IOSleep(us / 1000u);
        us %= 1000u;
    }
    if (us > 0u) {
        IODelay(us);
    }
}

static void k_dsi0_barrier(void *cookie)
{
    (void)cookie;
    __asm__ volatile("dsb sy" ::: "memory");
}

static void k_dsi0_lock(void *cookie)
{
    qcom_dsi0_kernel_ctx_t *ctx = (qcom_dsi0_kernel_ctx_t *)cookie;
    if (ctx->lock) {
        IOLockLock(ctx->lock);
    }
}

static void k_dsi0_unlock(void *cookie)
{
    qcom_dsi0_kernel_ctx_t *ctx = (qcom_dsi0_kernel_ctx_t *)cookie;
    if (ctx->lock) {
        IOLockUnlock(ctx->lock);
    }
}

qcom_dsi_cmd_dma_t *qcom_dsi0_kernel_dma(void)
{
    if (__atomic_load_n(&g_dsi0_kernel.ready, __ATOMIC_ACQUIRE)) {
        return &g_dsi0_kernel.dma;
    }
    IOLock *lock = dsi0_ensure_shared_lock();
    if (!lock) {
        return NULL;
    }
    IOLockLock(lock);
    if (!__atomic_load_n(&g_dsi0_kernel.ready, __ATOMIC_RELAXED)) {
        uint64_t base = 0u, span = 0u, off = 0u;
        if (qcom_dsi_page_align(QCOM_DSI0_PHYS_BASE, QCOM_DSI0_MMIO_SIZE,
                                (uint64_t)PAGE_SIZE, &base, &span, &off)) {
            IODeviceMemory *mem = IODeviceMemory::withRange(base, span);
            IOMemoryMap *map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : NULL;
            if (mem) {
                mem->release();
            }
            if (map) {
                g_dsi0_kernel.map = map;
                g_dsi0_kernel.va = (volatile uint8_t *)(map->getVirtualAddress() + off);
                g_dsi0_kernel.lock = lock;
                qcom_dsi_io_ops_t ops = {
                    &g_dsi0_kernel,
                    k_dsi0_rd32,
                    k_dsi0_wr32,
                    k_dsi0_delay_us,
                    k_dsi0_barrier,
                    k_dsi0_lock,
                    k_dsi0_unlock,
                };
                qcom_dsi_cmd_dma_init_common(&g_dsi0_kernel.dma, &ops, false);
                __atomic_store_n(&g_dsi0_kernel.ready, true, __ATOMIC_RELEASE);
            }
        }
    }
    IOLockUnlock(lock);
    return __atomic_load_n(&g_dsi0_kernel.ready, __ATOMIC_ACQUIRE) ? &g_dsi0_kernel.dma : NULL;
}
#endif
