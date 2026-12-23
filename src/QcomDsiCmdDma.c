// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "QcomDsiCmdDma.h"

#include <string.h>

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <mach/vm_param.h>
#endif

void qcom_dsi_cmd_dma_init(qcom_dsi_cmd_dma_t *dma, const qcom_dsi_io_ops_t *io)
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

static int tx_words_locked(
    qcom_dsi_cmd_dma_t *dma,
    const uint32_t *words,
    size_t word_count,
    qcom_dsi_tx_mode_t mode)
{
    if ((dsi_rd(dma, QCOM_DSI_REG_CTRL) & QCOM_DSI_CTRL_CMD_READY_MASK) != QCOM_DSI_CTRL_CMD_READY_MASK) {
        return QCOM_DSI_ERR_NOT_CMD_MODE;
    }

    /* Serialize against active CMD-mode MDP pixel bursts before touching TPG/DMA. */
    uint32_t mdp_wait_us = 0u;
    while ((dsi_rd(dma, QCOM_DSI_REG_STATUS0) & QCOM_DSI_STATUS0_MDP_BUSY) != 0u) {
        if (mdp_wait_us >= QCOM_DSI_MDP_QUIESCE_US) {
            return QCOM_DSI_ERR_MDP_BUSY;
        }
        dsi_delay(dma, 10u);
        mdp_wait_us += 10u;
    }

    if ((dsi_rd(dma, QCOM_DSI_REG_STATUS0) & QCOM_DSI_STATUS0_DMA_BUSY) != 0u) {
        return QCOM_DSI_ERR_DMA_BUSY;
    }
    if (dsi_rd(dma, QCOM_DSI_REG_TPG_CTRL) != 0u) {
        return QCOM_DSI_ERR_TPG_IN_USE;
    }
    if ((dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL) & QCOM_DSI_INT_ERROR) != 0u) {
        return QCOM_DSI_ERR_LINK_PRE_ERR;
    }

    const uint32_t saved_dma = dsi_rd(dma, QCOM_DSI_REG_CMD_DMA_CTRL);
    const uint32_t saved_sched = dsi_rd(dma, QCOM_DSI_REG_DMA_SCHEDULE_CTRL);
    const uint32_t saved_len = dsi_rd(dma, QCOM_DSI_REG_DMA_LEN);

    /* Clear stale CMD_DMA_DONE W1C status while preserving IRQ mask bits. */
    dsi_wr(dma, QCOM_DSI_REG_INTR_CTRL,
           (dsi_rd(dma, QCOM_DSI_REG_INTR_CTRL) & ~QCOM_DSI_INT_STATUS_BITS) | QCOM_DSI_INT_CMD_DMA_DONE);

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
        dsi_delay(dma, 10u);
        elapsed_us += 10u;
    }

    /* Always restore TPG and DMA registers so CMD-mode pixel scanout is never disturbed. */
    dsi_wr(dma, QCOM_DSI_REG_INTR_CTRL,
           (intr_status & ~QCOM_DSI_INT_STATUS_BITS) | QCOM_DSI_INT_CMD_DMA_DONE);
    dsi_wr(dma, QCOM_DSI_REG_TPG_CTRL, 0u);
    dsi_wr(dma, QCOM_DSI_REG_TPG_FIFO_RESET, 1u);
    dsi_wr(dma, QCOM_DSI_REG_TPG_FIFO_RESET, 0u);
    dsi_wr(dma, QCOM_DSI_REG_CMD_DMA_CTRL, saved_dma);
    dsi_wr(dma, QCOM_DSI_REG_DMA_SCHEDULE_CTRL, saved_sched);
    dsi_wr(dma, QCOM_DSI_REG_DMA_LEN, saved_len);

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
    if (us >= 2000u) {
        IOSleep(us / 1000u);
    } else {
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
    if (g_dsi0_kernel.ready) {
        return &g_dsi0_kernel.dma;
    }
    uint64_t base = 0u, span = 0u, off = 0u;
    if (!qcom_dsi_page_align(QCOM_DSI0_PHYS_BASE, QCOM_DSI0_MMIO_SIZE,
                             (uint64_t)PAGE_SIZE, &base, &span, &off)) {
        return NULL;
    }
    IODeviceMemory *mem = IODeviceMemory::withRange(base, span);
    IOMemoryMap *map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : NULL;
    if (mem) {
        mem->release();
    }
    if (!map) {
        return NULL;
    }
    IOLock *lock = IOLockAlloc();
    if (!lock) {
        map->release();
        return NULL;
    }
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
    qcom_dsi_cmd_dma_init(&g_dsi0_kernel.dma, &ops);
    g_dsi0_kernel.ready = true;
    return &g_dsi0_kernel.dma;
}
#endif
