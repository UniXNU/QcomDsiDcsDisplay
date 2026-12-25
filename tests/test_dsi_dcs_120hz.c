// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "QcomDpu9CmdVblank.h"
#include "QcomDpu9FuxiScanout.h"
#include "QcomDsiBacklight.h"
#include "QcomDsiCmdDma.h"
#include "QcomSamsungE6Panel.h"

#define MAX_TX_LOG 64u

typedef struct {
    uint32_t words[QCOM_DSI_MAX_TPG_WORDS];
    size_t word_count;
    uint32_t dma_len;
    bool low_power;
} tx_record_t;

typedef struct {
    uint32_t regs[0x400u / 4u];
    uint32_t fifo_buf[QCOM_DSI_MAX_TPG_WORDS];
    size_t fifo_pos;
    tx_record_t log[MAX_TX_LOG];
    size_t log_count;
    uint32_t mdp_busy_polls_remaining;
    bool keep_mdp_busy;
    bool assert_mdp_busy_on_trig;
    bool inject_post_error;
    bool inject_timeout;
    bool sticky_error_stuck;
    int lock_depth;
    uint32_t total_delay_us;
    uint32_t sleep_step_calls;
    uint32_t tpg_fifo_reset_pulses;
    uint32_t ack_err_zero_writes;
    uint32_t kickoff_polls_remaining;
    uint32_t kickoff_to_mdp_busy_polls;
    bool check_idle_on_tx;
    /* Periodic CMD-mode INTF_1_TEAR_AUTOREFRESH timing model (0 = disabled). */
    uint32_t periodic_period_us;
    uint32_t periodic_busy_us;
    uint64_t sim_clock_us;
    uint32_t sleep_overhead_us;
    uint32_t trig_count;
    uint32_t keep_mdp_busy_after_trig;
} mock_dsi_t;

static uint32_t mock_dsi_rd32(void *cookie, uint32_t off)
{
    mock_dsi_t *m = (mock_dsi_t *)cookie;
    assert(off < sizeof(m->regs) && (off & 3u) == 0u);
    if (off == QCOM_DSI_REG_STATUS0) {
        if (m->keep_mdp_busy) {
            return m->regs[off / 4u] | QCOM_DSI_STATUS0_MDP_BUSY;
        }
        if (m->periodic_period_us > 0u) {
            const uint32_t phase = (uint32_t)(m->sim_clock_us % m->periodic_period_us);
            if (phase < m->periodic_busy_us) {
                return m->regs[off / 4u] | QCOM_DSI_STATUS0_MDP_BUSY;
            }
            return m->regs[off / 4u] & ~QCOM_DSI_STATUS0_MDP_BUSY;
        }
        if (m->mdp_busy_polls_remaining > 0u) {
            m->mdp_busy_polls_remaining -= 1u;
            return m->regs[off / 4u] | QCOM_DSI_STATUS0_MDP_BUSY;
        }
    }
    return m->regs[off / 4u];
}

static void mock_dsi_wr32(void *cookie, uint32_t off, uint32_t val)
{
    mock_dsi_t *m = (mock_dsi_t *)cookie;
    assert(off < sizeof(m->regs) && (off & 3u) == 0u);
    if (off == QCOM_DSI_REG_INTR_CTRL) {
        /* W1C clears status bits that are written as 1 while updating mask bits. */
        const uint32_t prev = m->regs[off / 4u];
        uint32_t cleared_status = (prev & QCOM_DSI_INT_STATUS_BITS) & ~(val & QCOM_DSI_INT_STATUS_BITS);
        if (m->sticky_error_stuck && (prev & QCOM_DSI_INT_ERROR) != 0u) {
            cleared_status |= QCOM_DSI_INT_ERROR;
        }
        const uint32_t masks = val & ~QCOM_DSI_INT_STATUS_BITS;
        m->regs[off / 4u] = masks | cleared_status;
        return;
    }
    if (off == QCOM_DSI_REG_STATUS0) {
        /* Only bit 31 INTERLEAVE_OP_CONTENTION is W1C. */
        m->regs[off / 4u] &= ~(val & QCOM_DSI_STATUS0_INTERLEAVE_ERR);
        return;
    }
    if (off == QCOM_DSI_REG_FIFO_STATUS) {
        m->regs[off / 4u] &= ~(val & QCOM_DSI_FIFO_ERR_MASK);
        return;
    }
    if (off == QCOM_DSI_REG_ACK_ERR_STATUS) {
        if (val == 0u) {
            m->ack_err_zero_writes += 1u;
            m->regs[off / 4u] = 0u;
        } else {
            m->regs[off / 4u] &= ~val;
        }
        return;
    }
    if (off == QCOM_DSI_REG_DLN0_PHY_ERR) {
        m->regs[off / 4u] &= ~(val & QCOM_DSI_DLN0_PHY_ERR_MASK);
        return;
    }
    if (off == QCOM_DSI_REG_TIMEOUT_STATUS) {
        m->regs[off / 4u] &= ~(val & QCOM_DSI_TIMEOUT_ERR_MASK);
        return;
    }
    if (off == QCOM_DSI_REG_CLK_STATUS) {
        m->regs[off / 4u] &= ~(val & QCOM_DSI_CLK_STATUS_PLL_UNLOCK);
        return;
    }
    if (off == QCOM_DSI_REG_TPG_FIFO) {
        assert(m->fifo_pos < QCOM_DSI_MAX_TPG_WORDS);
        m->fifo_buf[m->fifo_pos++] = val;
        return;
    }
    if (off == QCOM_DSI_REG_TPG_CTRL && val != 0u && m->check_idle_on_tx) {
        assert(m->lock_depth == 1);
        assert(m->kickoff_polls_remaining == 0u);
        assert(m->mdp_busy_polls_remaining == 0u);
    }
    if (off == QCOM_DSI_REG_TPG_FIFO_RESET && val == 1u) {
        m->tpg_fifo_reset_pulses += 1u;
        m->fifo_pos = 0u;
    }
    m->regs[off / 4u] = val;

    if (off == QCOM_DSI_REG_TRIG_DMA && val == 1u) {
        if (m->check_idle_on_tx) {
            assert(m->lock_depth == 1);
            assert(m->kickoff_polls_remaining == 0u);
            assert(m->mdp_busy_polls_remaining == 0u);
        }
        assert(m->regs[QCOM_DSI_REG_TPG_CTRL / 4u] == QCOM_DSI_TPG_CTRL_CMD_FIFO);
        if (m->log_count < MAX_TX_LOG) {
            tx_record_t *rec = &m->log[m->log_count++];
            memset(rec, 0, sizeof(*rec));
            rec->dma_len = m->regs[QCOM_DSI_REG_DMA_LEN / 4u];
            rec->word_count = rec->dma_len / 4u;
            assert(rec->word_count <= m->fifo_pos);
            for (size_t i = 0; i < rec->word_count; ++i) {
                rec->words[i] = m->fifo_buf[i];
            }
            rec->low_power = (m->regs[QCOM_DSI_REG_CMD_DMA_CTRL / 4u] & QCOM_DSI_CMD_DMA_LOW_POWER) != 0u;
        }
        if (m->assert_mdp_busy_on_trig) {
            m->keep_mdp_busy = true;
        }
        m->trig_count += 1u;
        if (m->keep_mdp_busy_after_trig > 0u && m->trig_count >= m->keep_mdp_busy_after_trig) {
            m->keep_mdp_busy = true;
        }
        if (m->periodic_period_us > 0u) {
            /* Model realistic ~25 us HS packet wire transmission time inside the idle valley. */
            m->sim_clock_us += 25u;
        }
        if (m->inject_post_error) {
            m->regs[QCOM_DSI_REG_INTR_CTRL / 4u] |= QCOM_DSI_INT_ERROR;
        } else if (!m->inject_timeout) {
            m->regs[QCOM_DSI_REG_INTR_CTRL / 4u] |= QCOM_DSI_INT_CMD_DMA_DONE;
        }
    }
}

static void mock_dsi_delay_us(void *cookie, uint32_t us)
{
    mock_dsi_t *m = (mock_dsi_t *)cookie;
    m->total_delay_us += us;
    m->sim_clock_us += us;
    if (us >= 1000u) {
        m->sleep_step_calls += 1u;
        m->sim_clock_us += m->sleep_overhead_us;
    }
}

static void mock_dsi_barrier(void *cookie)
{
    (void)cookie;
}

static void mock_dsi_lock(void *cookie)
{
    mock_dsi_t *m = (mock_dsi_t *)cookie;
    assert(m->lock_depth == 0);
    m->lock_depth += 1;
}

static void mock_dsi_unlock(void *cookie)
{
    mock_dsi_t *m = (mock_dsi_t *)cookie;
    assert(m->lock_depth == 1);
    m->lock_depth -= 1;
}

static void init_mock_dsi(mock_dsi_t *m, qcom_dsi_cmd_dma_t *dma)
{
    memset(m, 0, sizeof(*m));
    m->regs[QCOM_DSI_REG_HW_VERSION / 4u] = 0x20070000u;
    m->regs[QCOM_DSI_REG_CTRL / 4u] = 0x000001f5u; /* ENABLE | CMD_MODE_EN */
    m->regs[QCOM_DSI_REG_STATUS0 / 4u] = 0u;
    m->regs[QCOM_DSI_REG_CMD_DMA_CTRL / 4u] = 0x14000000u;
    m->regs[QCOM_DSI_REG_DMA_SCHEDULE_CTRL / 4u] = 0x00000002u;
    m->regs[QCOM_DSI_REG_DMA_LEN / 4u] = 0x00000000u;
    m->regs[QCOM_DSI_REG_INTR_CTRL / 4u] = 0x02220202u;

    qcom_dsi_io_ops_t ops = {
        m,
        mock_dsi_rd32,
        mock_dsi_wr32,
        mock_dsi_delay_us,
        mock_dsi_barrier,
        mock_dsi_lock,
        mock_dsi_unlock,
    };
    qcom_dsi_cmd_dma_init(dma, &ops);
}

static void test_page_alignment(void)
{
    uint64_t base = 0u, span = 0u, off = 0u;

    /* 16 KiB CPU page alignment on sub-page MDP physical base 0x0ae01000. */
    assert(qcom_dsi_page_align(QCOM_DPU9_MDP_PHYS_BASE, QCOM_DPU9_MDP_MMIO_SIZE,
                               16384u, &base, &span, &off));
    assert(base == UINT64_C(0x0ae00000));
    assert(off == UINT64_C(0x1000));
    assert(span == UINT64_C(0x90000));
    assert((base & 16383u) == 0u);
    assert((span & 16383u) == 0u);
    assert(base + off == QCOM_DPU9_MDP_PHYS_BASE);

    /* 16 KiB CPU page alignment on DSI0 0x0ae94000. */
    assert(qcom_dsi_page_align(QCOM_DSI0_PHYS_BASE, QCOM_DSI0_MMIO_SIZE,
                               16384u, &base, &span, &off));
    assert(base == UINT64_C(0x0ae94000));
    assert(off == 0u);
    assert(span == 16384u);

    /* 4 KiB CPU page alignment on MDP 0x0ae01000. */
    assert(qcom_dsi_page_align(QCOM_DPU9_MDP_PHYS_BASE, QCOM_DPU9_MDP_MMIO_SIZE,
                               4096u, &base, &span, &off));
    assert(base == QCOM_DPU9_MDP_PHYS_BASE);
    assert(off == 0u);
    assert(span == QCOM_DPU9_MDP_MMIO_SIZE);

    /* Invalid non-power-of-two page size rejected. */
    assert(!qcom_dsi_page_align(QCOM_DSI0_PHYS_BASE, 0x1000u, 12000u, &base, &span, &off));
}

static void test_samsung_e6_120hz_sequence(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    qcom_samsung_e6_panel_t panel;

    init_mock_dsi(&m, &dma);
    m.mdp_busy_polls_remaining = 3u; /* Exercise CMD-mode MDP busy serialization wait. */
    qcom_e6_panel_init(&panel, &dma, QCOM_E6_BL_NORMAL_MAX_DBV);

    /* Verify exact raw table first. */
    size_t sw_count = 0u;
    const qcom_dsi_dcs_cmd_t *sw = qcom_e6_120hz_switch_cmds(&sw_count);
    assert(sw != NULL && sw_count == 8u);
    assert(sw[0].dt == 0x39u && sw[0].payload_len == 3u &&
           sw[0].payload[0] == 0xF0u && sw[0].payload[1] == 0x5Au && sw[0].payload[2] == 0x5Au);
    assert(sw[1].dt == 0x15u && sw[1].payload_len == 2u &&
           sw[1].payload[0] == 0x60u && sw[1].payload[1] == 0x00u); /* 120 Hz; NEVER 60 08 */
    assert(sw[2].dt == 0x39u && sw[2].payload_len == 4u &&
           sw[2].payload[0] == 0xB0u && sw[2].payload[1] == 0x00u &&
           sw[2].payload[2] == 0x30u && sw[2].payload[3] == 0xBDu);
    assert(sw[3].dt == 0x15u && sw[3].payload_len == 2u &&
           sw[3].payload[0] == 0xBDu && sw[3].payload[1] == 0x04u);
    assert(sw[4].dt == 0x39u && sw[4].payload_len == 4u &&
           sw[4].payload[0] == 0xB0u && sw[4].payload[1] == 0x00u &&
           sw[4].payload[2] == 0x16u && sw[4].payload[3] == 0xF2u);
    assert(sw[5].dt == 0x39u && sw[5].payload_len == 3u &&
           sw[5].payload[0] == 0xF2u && sw[5].payload[1] == 0x01u && sw[5].payload[2] == 0x70u);
    assert(sw[6].dt == 0x15u && sw[6].payload_len == 2u &&
           sw[6].payload[0] == 0xF7u && sw[6].payload[1] == 0x0Fu);
    assert(sw[7].dt == 0x39u && sw[7].payload_len == 3u &&
           sw[7].payload[0] == 0xF0u && sw[7].payload[1] == 0xA5u && sw[7].payload[2] == 0xA5u);

    /* Transmit full 120 Hz lock + TE ON over mock DSI0 DMA. */
    assert(qcom_e6_lock_120hz(&panel) == QCOM_DSI_OK);
    assert(panel.locked_120hz);
    assert(panel.lock_120hz_count == 1u);
    assert(m.lock_depth == 0);
    assert(m.log_count == 9u);

    /* Expected exact MSM DSI DMA framed words for all 9 HS-mode packets. */
    const struct {
        size_t words;
        uint32_t w0;
        uint32_t w1;
    } expected[9] = {
        {2u, 0xc0390003u, 0xff5a5af0u}, /* 1. 39: F0 5A 5A */
        {1u, 0x80150060u, 0x00000000u}, /* 2. 15: 60 00 (120 Hz!) */
        {2u, 0xc0390004u, 0xbd3000b0u}, /* 3. 39: B0 00 30 BD */
        {1u, 0x801504bdu, 0x00000000u}, /* 4. 15: BD 04 */
        {2u, 0xc0390004u, 0xf21600b0u}, /* 5. 39: B0 00 16 F2 */
        {2u, 0xc0390003u, 0xff7001f2u}, /* 6. 39: F2 01 70 */
        {1u, 0x80150ff7u, 0x00000000u}, /* 7. 15: F7 0F */
        {2u, 0xc0390003u, 0xffa5a5f0u}, /* 8. 39: F0 A5 A5 */
        {1u, 0x80150035u, 0x00000000u}, /* 9. 15: 35 00 (TE ON) */
    };

    for (size_t i = 0; i < 9u; ++i) {
        assert(!m.log[i].low_power); /* HS mode strictly required for 120 Hz switch. */
        assert(m.log[i].word_count == expected[i].words);
        assert(m.log[i].dma_len == expected[i].words * 4u);
        assert(m.log[i].words[0] == expected[i].w0);
        if (expected[i].words == 2u) {
            assert(m.log[i].words[1] == expected[i].w1);
        }
        /* Assert 60 08 (60 Hz) never appears. */
        assert(m.log[i].words[0] != 0x80150860u);
    }

    /* Verify DSI DMA/TPG registers were restored after TX. */
    assert(m.regs[QCOM_DSI_REG_TPG_CTRL / 4u] == 0u);
    assert(m.regs[QCOM_DSI_REG_CMD_DMA_CTRL / 4u] == 0x14000000u);
    assert(m.regs[QCOM_DSI_REG_DMA_SCHEDULE_CTRL / 4u] == 0x00000002u);
    assert(m.regs[QCOM_DSI_REG_DMA_LEN / 4u] == 0u);
}

static void test_standby_sleep_and_wake_restores_120hz(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    qcom_samsung_e6_panel_t panel;

    init_mock_dsi(&m, &dma);
    qcom_e6_panel_init(&panel, &dma, QCOM_E6_BL_NORMAL_MAX_DBV);

    /* Verify smooth dimming DCS 0x53 (0x28 ON / 0x20 OFF). */
    assert(qcom_e6_set_dimming(&panel, true) == QCOM_DSI_OK);
    assert(panel.dimming_enabled && panel.dimming_writes == 1u);
    assert(m.log_count == 1u && !m.log[0].low_power && m.log[0].words[0] == 0x80152853u);
    assert(qcom_e6_set_dimming(&panel, false) == QCOM_DSI_OK);
    assert(!panel.dimming_enabled && panel.dimming_writes == 2u);
    assert(m.log_count == 2u && !m.log[1].low_power && m.log[1].words[0] == 0x80152053u);
    assert(qcom_e6_set_dimming(&panel, true) == QCOM_DSI_OK); /* leave ON to test wake restore */

    assert(qcom_e6_set_dbv(&panel, 0x555u) == QCOM_DSI_OK);
    m.log_count = 0u;
    m.total_delay_us = 0u;

    /* Verify exact 8-cmd MiCode m3_panel_common.dtsi:1-11 off sequence table. */
    size_t off_count = 0u;
    const qcom_dsi_dcs_cmd_t *off_tbl = qcom_e6_off_cmds(&off_count);
    assert(off_tbl != NULL && off_count == QCOM_E6_OFF_CMD_COUNT);

    /* Reversible standby (enter_sleep_in=false): HS DCS 0x28 only (never sends LDO shutdown 98/F6)
     * followed by HS DCS 0x29 -> 9 HS 120 Hz + TE -> HS 53 28 -> HS 51 05 55 restore. */
    assert(qcom_e6_standby_sleep(&panel, false) == QCOM_DSI_OK);
    assert(!panel.awake && !panel.deep_slept && !panel.locked_120hz);
    assert(m.log_count == 1u && !m.log[0].low_power && m.log[0].words[0] == 0x80050028u);
    assert(m.total_delay_us >= 20000u);
    m.log_count = 0u;
    assert(qcom_e6_standby_wake(&panel) == QCOM_DSI_OK);
    assert(panel.awake && !panel.deep_slept && panel.locked_120hz && panel.dimming_enabled);
    assert(m.log_count == 12u);
    assert(!m.log[0].low_power && m.log[0].words[0] == 0x80050029u);
    assert(!m.log[1].low_power && m.log[1].words[0] == 0xc0390003u && m.log[1].words[1] == 0xff5a5af0u);
    assert(!m.log[9].low_power && m.log[9].words[0] == 0x80150035u);
    assert(!m.log[10].low_power && m.log[10].words[0] == 0x80152853u);
    assert(!m.log[11].low_power && m.log[11].words[0] == 0xc0390003u && m.log[11].words[1] == 0xff550551u);

    m.log_count = 0u;
    m.total_delay_us = 0u;

    /* Sleep with MiCode 8-cmd off sequence + Sleep In (10) in LP mode (9 commands total). */
    assert(qcom_e6_standby_sleep(&panel, true) == QCOM_DSI_OK);
    assert(!panel.awake && panel.deep_slept && !panel.locked_120hz);
    assert(m.log_count == 9u);
    const struct {
        size_t words;
        uint32_t w0;
        uint32_t w1;
    } exp_off[9] = {
        {2u, 0xc0390003u, 0xff5a5af0u}, /* 1. 39: F0 5A 5A */
        {1u, 0x80050028u, 0x00000000u}, /* 2. 05: 28 (Display Off, 20 ms) */
        {2u, 0xc0390004u, 0x984e00b0u}, /* 3. 39: B0 00 4E 98 */
        {2u, 0xc0390004u, 0x80090198u}, /* 4. 39: 98 01 09 80 */
        {2u, 0xc0390004u, 0xf60f00b0u}, /* 5. 39: B0 00 0F F6 */
        {1u, 0x801502f6u, 0x00000000u}, /* 6. 15: F6 02 */
        {1u, 0x80150ff7u, 0x00000000u}, /* 7. 15: F7 0F */
        {2u, 0xc0390003u, 0xffa5a5f0u}, /* 8. 39: F0 A5 A5 (100 ms) */
        {1u, 0x80050010u, 0x00000000u}, /* 9. 05: 10 (Sleep In, 120 ms) */
    };
    for (size_t i = 0; i < 9u; ++i) {
        assert(m.log[i].low_power);
        assert(m.log[i].word_count == exp_off[i].words);
        assert(m.log[i].words[0] == exp_off[i].w0);
        if (exp_off[i].words == 2u) {
            assert(m.log[i].words[1] == exp_off[i].w1);
        }
    }
    assert(m.total_delay_us >= 240000u); /* 20ms + 100ms + 120ms */

    /* Wake must send LP 11 -> LP 29 -> 9 HS 120 Hz + TE -> HS 53 28 (dimming) -> HS 51 05 55 restore. */
    m.log_count = 0u;
    assert(qcom_e6_standby_wake(&panel) == QCOM_DSI_OK);
    assert(panel.awake && !panel.deep_slept && panel.locked_120hz && panel.dimming_enabled);
    assert(panel.lock_120hz_count == 2u);
    assert(panel.wake_count == 2u);
    assert(m.log_count == 13u);
    assert(m.log[0].low_power && m.log[0].words[0] == 0x80050011u);
    assert(m.log[1].low_power && m.log[1].words[0] == 0x80050029u);
    assert(!m.log[2].low_power && m.log[2].words[0] == 0xc0390003u && m.log[2].words[1] == 0xff5a5af0u);
    assert(!m.log[3].low_power && m.log[3].words[0] == 0x80150060u); /* 120 Hz restored! */
    assert(!m.log[10].low_power && m.log[10].words[0] == 0x80150035u); /* TE ON restored! */
    assert(!m.log[11].low_power && m.log[11].words[0] == 0x80152853u); /* Smooth dimming restored! */
    assert(!m.log[12].low_power && m.log[12].words[0] == 0xc0390003u && m.log[12].words[1] == 0xff550551u);
}

static void test_backlight_curve_and_dcs51(void)
{
    /* Monotonicity across [0..1000] for normal (0x7ff), extended (0xbff), and HBM (0xfff). */
    const uint32_t ceilings[3] = {
        QCOM_E6_BL_NORMAL_MAX_DBV,
        QCOM_E6_BL_EXTENDED_MAX_DBV,
        QCOM_E6_BL_HBM_MAX_DBV,
    };
    for (size_t c = 0; c < 3u; ++c) {
        const uint32_t max_dbv = ceilings[c];
        assert(qcom_e6_brightness_to_dbv(0u, max_dbv) == 0u);
        uint32_t prev = qcom_e6_brightness_to_dbv(1u, max_dbv);
        assert(prev >= QCOM_E6_BL_MIN_DBV);
        for (uint32_t n = 2u; n <= 1000u; ++n) {
            const uint32_t cur = qcom_e6_brightness_to_dbv(n, max_dbv);
            assert(cur >= prev);
            assert(cur <= max_dbv);
            prev = cur;
        }
        assert(prev == max_dbv);
        assert(qcom_e6_brightness_to_dbv(500u, max_dbv) < max_dbv / 2u); /* Perceptual gamma bend */
    }

    /* Monotonicity of 16-bit slider curve [0..65535]. */
    uint32_t sprev = qcom_e6_slider_to_dbv(0u, QCOM_E6_BL_EXTENDED_MAX_DBV);
    assert(sprev == QCOM_E6_BL_MIN_DBV);
    for (uint32_t s = 1u; s <= 65535u; s += 257u) {
        const uint32_t scur = qcom_e6_slider_to_dbv(s, QCOM_E6_BL_EXTENDED_MAX_DBV);
        assert(scur >= sprev && scur <= QCOM_E6_BL_EXTENDED_MAX_DBV);
        sprev = scur;
    }
    assert(qcom_e6_slider_to_dbv(65535u, QCOM_E6_BL_EXTENDED_MAX_DBV) == QCOM_E6_BL_EXTENDED_MAX_DBV);

    /* Nits Q16.16 mapping helper monotonicity. */
    assert(qcom_dsi_backlight_dbv_for_nits(0, QCOM_E6_BL_NORMAL_MAX_DBV) == 0u);
    assert(qcom_dsi_backlight_dbv_for_nits(2 << 16, QCOM_E6_BL_NORMAL_MAX_DBV) == QCOM_E6_BL_MIN_DBV);
    assert(qcom_dsi_backlight_dbv_for_nits(500 << 16, QCOM_E6_BL_NORMAL_MAX_DBV) == QCOM_E6_BL_NORMAL_MAX_DBV);

    /* Exact DCS 0x51 framing for 0x004, 0x43e, 0x7ff, 0xfff. */
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    qcom_samsung_e6_panel_t panel;
    init_mock_dsi(&m, &dma);
    qcom_e6_panel_init(&panel, &dma, QCOM_E6_BL_HBM_MAX_DBV);

    assert(qcom_e6_set_dbv(&panel, 0x004u) == QCOM_DSI_OK);
    assert(qcom_e6_set_dbv(&panel, 0x43eu) == QCOM_DSI_OK);
    assert(qcom_e6_set_dbv(&panel, 0x7ffu) == QCOM_DSI_OK);
    assert(qcom_e6_set_dbv(&panel, 0xfffu) == QCOM_DSI_OK);
    /* Awake request for 0 clamps to bl_min=4 instead of blacking out awake display. */
    assert(qcom_e6_set_dbv(&panel, 0x000u) == QCOM_DSI_OK);
    assert(m.log_count == 5u);
    assert(m.log[0].words[0] == 0xc0390003u && m.log[0].words[1] == 0xff040051u);
    assert(m.log[1].words[0] == 0xc0390003u && m.log[1].words[1] == 0xff3e0451u);
    assert(m.log[2].words[0] == 0xc0390003u && m.log[2].words[1] == 0xffff0751u);
    assert(m.log[3].words[0] == 0xc0390003u && m.log[3].words[1] == 0xffff0f51u);
    assert(m.log[4].words[0] == 0xc0390003u && m.log[4].words[1] == 0xff040051u);

    /* While asleep, DBV 0x000 is allowed (true OLED off). */
    panel.awake = false;
    assert(qcom_e6_set_dbv(&panel, 0x000u) == QCOM_DSI_OK);
    assert(m.log[5].words[0] == 0xc0390003u && m.log[5].words[1] == 0xff000051u);
}

typedef struct {
    uint32_t mdss_intr;
    uint32_t mdp_regs[0x40000u / 4u];
    uint64_t clock_abs;
    uint32_t cb_calls;
} mock_dpu_vb_t;

static uint32_t mock_vb_rd_mdss(void *c, uint32_t off)
{
    const mock_dpu_vb_t *m = (const mock_dpu_vb_t *)c;
    return (off == QCOM_DPU9_MDSS_HW_INTR_STATUS) ? m->mdss_intr : 0u;
}

static uint32_t mock_vb_rd_mdp(void *c, uint32_t off)
{
    const mock_dpu_vb_t *m = (const mock_dpu_vb_t *)c;
    assert(off < sizeof(m->mdp_regs) && (off & 3u) == 0u);
    return m->mdp_regs[off / 4u];
}

static void mock_vb_wr_mdp(void *c, uint32_t off, uint32_t val)
{
    mock_dpu_vb_t *m = (mock_dpu_vb_t *)c;
    assert(off < sizeof(m->mdp_regs) && (off & 3u) == 0u);
    if (off == QCOM_DPU9_INTF1_TEAR_INTR_CLR) {
        m->mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] &= ~val;
    }
    m->mdp_regs[off / 4u] = val;
}

static uint64_t mock_vb_now(void *c)
{
    return ((mock_dpu_vb_t *)c)->clock_abs;
}

static void mock_vb_cb(void *ctx)
{
    ((mock_dpu_vb_t *)ctx)->cb_calls += 1u;
}

static void test_dpu9_120hz_te_vblank(void)
{
    qcom_dpu9_cmd_te_config_t te;
    assert(qcom_dpu9_cmd_te_compute_120hz(QCOM_E6_PANEL_HEIGHT, QCOM_E6_VTOTAL,
                                          QCOM_DPU9_VSYNC_CLK_HZ, QCOM_E6_TE_PIN_SELECT, &te));
    assert(te.refresh_hz == 120u);
    assert(te.frame_period_ns == 8333333u);
    assert(te.vsync_sel == 1u);
    assert(te.vsync_count == 59u); /* 19,200,000 / (2684 * 120) = 59 (NEVER 119 = 60 Hz!) */
    assert(te.sync_config_vsync == (QCOM_DPU9_TE_VSYNC_IN_EN | QCOM_DPU9_TE_VSYNC_COUNTER_EN | 59u));
    assert(te.sync_config_height == 5368u);
    assert(te.vsync_init_val == 2400u);
    assert(te.start_pos == 2400u);
    assert(te.rd_ptr_irq == 2401u);
    assert(te.sync_thresh == 0x00040004u);
    assert(te.sync_wrcount == 2405u);

    static mock_dpu_vb_t m;
    memset(&m, 0, sizeof(m));
    qcom_dpu9_cmd_vblank_t vb;
    qcom_dpu9_vblank_io_t io = {&m, mock_vb_rd_mdss, mock_vb_rd_mdp, mock_vb_wr_mdp, mock_vb_now, mock_dsi_barrier};
    qcom_dpu9_cmd_vblank_init(&vb, &io);

    assert(qcom_dpu9_cmd_te_program_120hz(&vb, QCOM_E6_PANEL_HEIGHT, QCOM_E6_VTOTAL, QCOM_E6_TE_PIN_SELECT));
    assert(m.mdp_regs[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_VSYNC_SEL) / 4u] == 1u);
    assert(m.mdp_regs[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_SYNC_CFG) / 4u] == te.sync_config_vsync);
    assert(m.mdp_regs[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_VSYNC_INIT) / 4u] == 2400u);
    assert(m.mdp_regs[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_CHECK_EN) / 4u] == 1u);

    assert(qcom_dpu9_cmd_vblank_register(&vb, mock_vb_cb, &m) == 0);
    qcom_dpu9_cmd_vblank_arm(&vb, true);
    assert((m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_EN / 4u] & QCOM_DPU9_TEAR_IRQ_RD_PTR) != 0u);

    /* Simulate two 120 Hz TE VBlank interrupts (200,000 ticks @ 24 MHz = 8.333333 ms apart). */
    m.mdss_intr = QCOM_DPU9_MDSS_INTR_MDP;
    m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] = QCOM_DPU9_TEAR_IRQ_RD_PTR;
    m.clock_abs = 2000000ull;
    qcom_dpu9_cmd_vblank_isr(&vb);
    assert(m.cb_calls == 1u);
    assert(vb.irq_count == 1u);
    assert(qcom_dpu9_cmd_vblank_last_abs(&vb) == 2000000ull);
    assert((m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] & QCOM_DPU9_TEAR_IRQ_RD_PTR) == 0u);

    m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] = QCOM_DPU9_TEAR_IRQ_RD_PTR;
    m.clock_abs = 2200000ull;
    qcom_dpu9_cmd_vblank_isr(&vb);
    assert(m.cb_calls == 2u);
    assert(qcom_dpu9_cmd_vblank_last_abs(&vb) == 2200000ull);

    /* Suspend masks IRQ; resume re-enables because armed == 1. */
    qcom_dpu9_cmd_vblank_suspend(&vb);
    assert((m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_EN / 4u] & QCOM_DPU9_TEAR_IRQ_RD_PTR) == 0u);
    qcom_dpu9_cmd_vblank_resume(&vb);
    assert((m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_EN / 4u] & QCOM_DPU9_TEAR_IRQ_RD_PTR) != 0u);

    /* Sleep In suspend with reset_te=true clears TE state -> resume MUST reprogram 120 Hz TE! */
    qcom_dpu9_cmd_vblank_suspend_te(&vb, true);
    assert(vb.te_reset_pending == 1u);
    m.mdp_regs[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_CHECK_EN) / 4u] = 0u;
    m.mdp_regs[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_SYNC_CFG) / 4u] = 0u;
    qcom_dpu9_cmd_vblank_resume(&vb);
    assert(vb.te_reset_pending == 0u);
    assert(m.mdp_regs[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_CHECK_EN) / 4u] == 1u);
    assert(m.mdp_regs[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_SYNC_CFG) / 4u] == te.sync_config_vsync);
    assert((m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_EN / 4u] & QCOM_DPU9_TEAR_IRQ_RD_PTR) != 0u);
}

static void test_dpu9_vblank_irq_count_gating_and_staleness(void)
{
    assert(QCOM_DPU9_VBLANK_STALE_PERIODS == 4u);
    assert(QCOM_DPU9_VBLANK_STALE_NS == 33333332ull);
    assert(qcom_dpu9_cmd_vblank_irq_count(NULL) == 0ull);

    static mock_dpu_vb_t m;
    memset(&m, 0, sizeof(m));
    qcom_dpu9_cmd_vblank_t vb;
    memset(&vb, 0, sizeof(vb));
    /* Uninitialized / disabled vblank returns 0. */
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 0ull);

    qcom_dpu9_vblank_io_t io = {&m, mock_vb_rd_mdss, mock_vb_rd_mdp, mock_vb_wr_mdp, mock_vb_now, mock_dsi_barrier};
    qcom_dpu9_cmd_vblank_init(&vb, &io);
    /* 4 * 200,000 ticks @ 24 MHz = 800,000 ticks (~33.33 ms). */
    const uint64_t max_age = 800000ull;
    qcom_dpu9_cmd_vblank_set_max_age(&vb, max_age);

    /* Disarmed returns 0; armed with irq_count == 0 returns 0. */
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 0ull);
    qcom_dpu9_cmd_vblank_arm(&vb, true);
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 0ull);

    /* Real RD_PTR TE ISR advances irq_count monotonically. */
    m.mdss_intr = QCOM_DPU9_MDSS_INTR_MDP;
    m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] = QCOM_DPU9_TEAR_IRQ_RD_PTR;
    m.clock_abs = 2000000ull;
    qcom_dpu9_cmd_vblank_isr(&vb);
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 1ull);

    /* Fresh within max_age (including exact boundary and now < last race) stays live. */
    m.clock_abs = 2000000ull - 50ull;
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 1ull);
    m.clock_abs = 2000000ull + max_age;
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 1ull);

    /* Stale (> max_age missed TE periods) returns 0 to prevent 50 ms latch stalls. */
    m.clock_abs = 2000000ull + max_age + 1ull;
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 0ull);

    /* Next RD_PTR TE ISR refreshes last_vblank_abs and advances irq_count to 2. */
    m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] = QCOM_DPU9_TEAR_IRQ_RD_PTR;
    qcom_dpu9_cmd_vblank_isr(&vb);
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 2ull);

    /* Disarmed, suspended, and faulted all force 0. */
    qcom_dpu9_cmd_vblank_arm(&vb, false);
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 0ull);
    qcom_dpu9_cmd_vblank_arm(&vb, true);
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 2ull);

    qcom_dpu9_cmd_vblank_suspend(&vb);
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 0ull);
    /* Resuming after sleep (> max_age) remains 0 until fresh post-wake TE arrives. */
    m.clock_abs += max_age + 100ull;
    qcom_dpu9_cmd_vblank_resume(&vb);
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 0ull);
    m.mdp_regs[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] = QCOM_DPU9_TEAR_IRQ_RD_PTR;
    qcom_dpu9_cmd_vblank_isr(&vb);
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 3ull);

    vb.faulted = 1u;
    assert(qcom_dpu9_cmd_vblank_irq_count(&vb) == 0ull);
}

static void test_ubwc4_and_qseed4_packing(void)
{
    /* SM8550 UBWC 4.0/4.2 global MDSS_UBWC_STATIC (swizzle=6, bank_spread=1, hbb=16, macrotile=1). */
    const uint32_t ubwc_static = qcom_dpu9_encode_mdss_ubwc_static(6u, 16u, true, true);
    assert(ubwc_static == 0x0000103eu);
    assert(qcom_dpu9_encode_mdss_ubwc_static(6u, 15u, true, true) == 0x0000102eu);
    assert(qcom_dpu9_ubwc_ctrl2_tag(QCOM_DPU9_UBWC_VERSION_4_2) == 2u);
    assert(qcom_dpu9_encode_sspp_fetch_config(16u) == 0x000c0087u);
    assert(qcom_dpu9_encode_sspp_fetch_config(15u) == 0x00080087u);

    /* VIG0 QSEED4 v3.2 downscale plan (UniXNU-caihong pixel-center InitPhase & preload): 1206x2622 -> 1080x2400. */
    qcom_dpu9_qseed4_plan_t plan;
    assert(qcom_dpu9_plan_vig0_qseed4(1206u, 2622u, 1080u, 2400u, 0x237ffu, &plan));
    assert(plan.enabled);
    assert(plan.phase_step_x == 0x0023bbbbu);
    assert(plan.phase_step_y == 0x0022f5c2u);
    assert(plan.init_phase_x == 0x00021dddu);
    assert(plan.init_phase_y == 0x0001bae1u);
    assert(plan.preload == 0x03070307u);
    assert(plan.qseed_op_mode == (1u | (3u << 16) | (1u << 14) | (1u << 10) | (1u << 29)));

    /* YUV 4:2:0 (even 1:1 unscaled) MUST enable QSEED4 with half-res UV phase/step/opMode. */
    assert(qcom_dpu9_plan_qseed4_ex(1080u, 2400u, 1080u, 2400u, true, false, &plan));
    assert(plan.enabled);
    assert(plan.phase_step_x == (1u << 21));
    assert(plan.uv_phase_step_x == (1u << 20));
    assert(plan.uv_phase_step_y == (1u << 20));
    assert(plan.uv_req_w == 540u && plan.uv_req_h == 1200u);
    assert(plan.qseed_op_mode == (1u | (3u << 16) | (1u << 14) | (1u << 12) | (3u << 24)));

    /* 1:1 native 1080x2400 RGB disables QSEED4 cleanly. */
    assert(qcom_dpu9_plan_vig0_qseed4(1080u, 2400u, 1080u, 2400u, 0x237ffu, &plan));
    assert(!plan.enabled);
    assert(plan.qseed_op_mode == 0u);

    /* > 4x scale factor rejected. */
    assert(!qcom_dpu9_plan_vig0_qseed4(5000u, 2400u, 1080u, 2400u, 0x237ffu, &plan));
}

static void test_dsi_error_recovery_restores_regs(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    init_mock_dsi(&m, &dma);

    /* Timeout path restores TPG and DMA registers cleanly. */
    m.inject_timeout = true;
    dma.timeout_us = 100u;
    const uint8_t te_on[2] = {0x35u, 0x00u};
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM,
                                   te_on, sizeof(te_on), QCOM_DSI_TX_HS) == QCOM_DSI_ERR_TIMEOUT);
    assert(m.regs[QCOM_DSI_REG_TPG_CTRL / 4u] == 0u);
    assert(m.regs[QCOM_DSI_REG_CMD_DMA_CTRL / 4u] == 0x14000000u);
    assert(m.regs[QCOM_DSI_REG_DMA_SCHEDULE_CTRL / 4u] == 0x00000002u);
    assert(m.lock_depth == 0);

    /* Post-error path restores TPG and DMA registers cleanly and clears sticky BIT 24. */
    m.inject_timeout = false;
    m.inject_post_error = true;
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM,
                                   te_on, sizeof(te_on), QCOM_DSI_TX_HS) == QCOM_DSI_ERR_LINK_POST_ERR);
    assert(m.regs[QCOM_DSI_REG_TPG_CTRL / 4u] == 0u);
    assert(m.regs[QCOM_DSI_REG_CMD_DMA_CTRL / 4u] == 0x14000000u);
    assert((m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] & QCOM_DSI_INT_ERROR) == 0u);
    assert(m.lock_depth == 0);
}

static void test_dsi_intr_ctrl_masks_polled_irqs(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;

    /* Simulate UEFI leaving all SM8550 DSI0 IRQ enable masks + stale status bits armed. */
    memset(&m, 0, sizeof(m));
    m.regs[QCOM_DSI_REG_HW_VERSION / 4u] = 0x20070000u;
    m.regs[QCOM_DSI_REG_CTRL / 4u] = 0x000001f5u;
    m.regs[QCOM_DSI_REG_CMD_DMA_CTRL / 4u] = 0x14000000u;
    m.regs[QCOM_DSI_REG_DMA_SCHEDULE_CTRL / 4u] = 0x00000002u;
    m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] = QCOM_DSI_INT_ENABLE_MASK_BITS |
                                          QCOM_DSI_INT_CMD_DMA_DONE |
                                          QCOM_DSI_INT_CMD_MDP_DONE;

    qcom_dsi_io_ops_t ops = {
        &m, mock_dsi_rd32, mock_dsi_wr32, mock_dsi_delay_us,
        mock_dsi_barrier, mock_dsi_lock, mock_dsi_unlock,
    };
    qcom_dsi_cmd_dma_init(&dma, &ops);
    assert((m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] & QCOM_DSI_INT_ENABLE_MASK_BITS) == 0u);
    assert((m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] & QCOM_DSI_INT_STATUS_BITS) == 0u);
    assert(m.lock_depth == 0);

    /* Even if stray enable bits appear before a TX, TX clears them so DSI0 never asserts SPI 83. */
    m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] |= QCOM_DSI_INT_CMD_DMA_DONE_MASK | QCOM_DSI_INT_ERROR_MASK;
    const uint8_t dcs51[3] = {0x51u, 0x04u, 0x3eu};
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_OK);
    assert((m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] & QCOM_DSI_INT_ENABLE_MASK_BITS) == 0u);

    /* Fade pacing must be 16 ms (~60 Hz integer divisor of 120 Hz, eliminating 125 Hz beat). */
    assert(QCOM_DSI_BL_FADE_STEP_MS == 16u);
}

static void test_sticky_int_error_bit24_clears_and_recovers(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    init_mock_dsi(&m, &dma);

    /* 1. Pre-existing sticky BIT 24 + all 6 underlying error sources must W1C-clear and recover! */
    m.regs[QCOM_DSI_REG_ERR_INT_MASK0 / 4u] = 0x13ff3fe0u;
    m.regs[QCOM_DSI_REG_STATUS0 / 4u] |= QCOM_DSI_STATUS0_INTERLEAVE_ERR;
    m.regs[QCOM_DSI_REG_FIFO_STATUS / 4u] = (1u << 10); /* CMD_DMA_FIFO_UNDERFLOW */
    m.regs[QCOM_DSI_REG_ACK_ERR_STATUS / 4u] = (1u << 16);
    m.regs[QCOM_DSI_REG_DLN0_PHY_ERR / 4u] = (1u << 12);
    m.regs[QCOM_DSI_REG_TIMEOUT_STATUS / 4u] = (1u << 0);
    m.regs[QCOM_DSI_REG_CLK_STATUS / 4u] = QCOM_DSI_CLK_STATUS_PLL_UNLOCK;
    m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] |= QCOM_DSI_INT_ERROR;

    const uint8_t dcs51[3] = {0x51u, 0x03u, 0x20u};
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_OK);
    assert((m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] & QCOM_DSI_INT_ERROR) == 0u);
    assert((m.regs[QCOM_DSI_REG_STATUS0 / 4u] & QCOM_DSI_STATUS0_INTERLEAVE_ERR) == 0u);
    assert((m.regs[QCOM_DSI_REG_FIFO_STATUS / 4u] & QCOM_DSI_FIFO_ERR_MASK) == 0u);
    assert(m.regs[QCOM_DSI_REG_ACK_ERR_STATUS / 4u] == 0u && m.ack_err_zero_writes >= 1u);
    assert((m.regs[QCOM_DSI_REG_DLN0_PHY_ERR / 4u] & QCOM_DSI_DLN0_PHY_ERR_MASK) == 0u);
    assert((m.regs[QCOM_DSI_REG_TIMEOUT_STATUS / 4u] & QCOM_DSI_TIMEOUT_ERR_MASK) == 0u);
    assert((m.regs[QCOM_DSI_REG_CLK_STATUS / 4u] & QCOM_DSI_CLK_STATUS_PLL_UNLOCK) == 0u);
    assert(dma.stats.error_clears == 1u);
    assert(dma.stats.last_err_sources == 0x3fu);
    assert(dma.stats.last_err_mask0 == 0x13ff3fe0u);
    assert(dma.stats.tx_ok == 1u);

    /* 2. Transient post-TX BIT 24 error returns -6, clears BIT 24, and subsequent TX succeeds! */
    m.inject_post_error = true;
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_ERR_LINK_POST_ERR);
    assert((m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] & QCOM_DSI_INT_ERROR) == 0u);
    assert(dma.stats.error_clears == 2u);

    m.inject_post_error = false;
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_OK);
    assert(dma.stats.tx_ok == 2u);

    /* 3. Unrecoverable hardware-stuck BIT 24 still fails cleanly with QCOM_DSI_ERR_LINK_PRE_ERR (-5). */
    m.sticky_error_stuck = true;
    m.regs[QCOM_DSI_REG_INTR_CTRL / 4u] |= QCOM_DSI_INT_ERROR;
    const size_t logs_before = m.log_count;
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_ERR_LINK_PRE_ERR);
    assert(m.log_count == logs_before);
    assert(m.lock_depth == 0);
}

static void test_mdp_busy_prevents_destructive_tpg_fifo_reset(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    init_mock_dsi(&m, &dma);

    /* Timeout while live MDP pixel burst stays active: MUST NOT pulse TPG_FIFO_RESET or clobber DMA! */
    m.inject_timeout = true;
    m.assert_mdp_busy_on_trig = true;
    dma.timeout_us = 2500u;

    const uint8_t dcs51[3] = {0x51u, 0x05u, 0x00u};
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_ERR_TIMEOUT);
    assert(m.tpg_fifo_reset_pulses == 0u);
    assert(m.regs[QCOM_DSI_REG_TPG_CTRL / 4u] == QCOM_DSI_TPG_CTRL_CMD_FIFO);
    assert(dma.pending_restore);
    assert(dma.stats.deferred_resets == 1u);
    /* Polling must transition from 10 us spin to 1 ms sleep steps instead of 58.5 ms busy-spin. */
    assert(m.sleep_step_calls >= 8u);
    assert(m.lock_depth == 0);

    /* Once MDP_BUSY clears, next TX safely completes deferred restore and succeeds cleanly. */
    m.keep_mdp_busy = false;
    m.inject_timeout = false;
    m.assert_mdp_busy_on_trig = false;
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_OK);
    assert(!dma.pending_restore);
    assert(m.tpg_fifo_reset_pulses == 2u); /* 1 deferred cleanup + 1 normal post-TX cleanup */
    assert(m.regs[QCOM_DSI_REG_TPG_CTRL / 4u] == 0u);
    assert(m.regs[QCOM_DSI_REG_CMD_DMA_CTRL / 4u] == 0x14000000u);
    assert(m.regs[QCOM_DSI_REG_DMA_SCHEDULE_CTRL / 4u] == 0x00000002u);
    assert(m.regs[QCOM_DSI_REG_DMA_LEN / 4u] == 0u);
}

static bool mock_kickoff_pending(void *cookie)
{
    mock_dsi_t *m = (mock_dsi_t *)cookie;
    assert(m->lock_depth == 1);
    if (m->kickoff_polls_remaining > 0u) {
        m->kickoff_polls_remaining -= 1u;
        if (m->kickoff_polls_remaining == 0u && m->kickoff_to_mdp_busy_polls > 0u) {
            /* Simulate TE firing when CTL_0_FLUSH clears -> MDP_BUSY asserts for pixel burst. */
            m->mdp_busy_polls_remaining = m->kickoff_to_mdp_busy_polls;
        }
        return true;
    }
    return false;
}

static void test_dpu9_kickoff_serialization_hook(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    init_mock_dsi(&m, &dma);

    qcom_dsi_cmd_dma_set_busy_hook(&dma, mock_kickoff_pending, &m);
    m.kickoff_polls_remaining = 3u;
    m.kickoff_to_mdp_busy_polls = 4u;
    m.check_idle_on_tx = true;

    const uint8_t dcs51[3] = {0x51u, 0x02u, 0x80u};
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_OK);
    assert(m.kickoff_polls_remaining == 0u);
    assert(m.mdp_busy_polls_remaining == 0u);
    assert(m.lock_depth == 0);
}

static void test_periodic_120hz_autorefresh_mdp_valley_zero_failures(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    qcom_samsung_e6_panel_t panel;
    init_mock_dsi(&m, &dma);
    qcom_e6_panel_init(&panel, &dma, QCOM_E6_BL_EXTENDED_MAX_DBV);

    /* Model real Xiaomi 13 120 Hz INTF_1_TEAR_AUTOREFRESH (8333 us period, 8000 us busy,
     * narrow 333 us MDP_BUSY == 0 valley, realistic 500 us IOSleep(1) timer coalescing).
     * Sweep 90 starting phases across the full frame (matching fx_t18's 90 DCS 0x51 sends):
     * every single TX MUST catch the leading edge of the idle valley with zero failures! */
    m.periodic_period_us = 8333u;
    m.periodic_busy_us = 8000u;
    m.sleep_overhead_us = 500u;

    for (uint32_t i = 0u; i < 90u; ++i) {
        m.sim_clock_us = (uint64_t)i * 93u; /* spans all phases [0..8332] */
        const uint32_t dbv = QCOM_E6_BL_MIN_DBV + i * 16u;
        assert(qcom_e6_set_dbv(&panel, dbv) == QCOM_DSI_OK);
    }
    assert(dma.stats.tx_ok == 90u);
    assert(dma.stats.tx_fail == 0u);
    assert(dma.stats.deferred_resets == 0u);
    assert(m.sleep_step_calls == 0u);
    assert(dma.stats.max_mdp_wait_us > 7000u && dma.stats.max_mdp_wait_us <= 8100u);
    assert((dma.stats.last_status0 & QCOM_DSI_STATUS0_MDP_BUSY) == 0u);

    /* Even with an extreme 100 us idle valley (8233 us busy / 8333 us period), 25 us fine
     * polling catches the valley 100% of the time, including full standby sleep + wake! */
    m.periodic_busy_us = 8233u;
    m.sim_clock_us = 100u;
    assert(qcom_e6_standby_sleep(&panel, false) == QCOM_DSI_OK);
    assert(!panel.awake);
    m.sim_clock_us = 150u;
    assert(qcom_e6_standby_wake(&panel) == QCOM_DSI_OK);
    assert(panel.awake && panel.locked_120hz);
    assert(dma.stats.tx_fail == 0u);
    assert(m.lock_depth == 0);
}

static void test_periodic_60hz_frame_burst_sleeps_and_succeeds(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    init_mock_dsi(&m, &dma);

    /* Simulate a 60 Hz frame burst (12000 us busy out of 16667 us): exceeds 9500 us fine-poll
     * window, transitions cleanly to 1 ms sleep steps, and succeeds within 20000 us budget. */
    m.periodic_period_us = 16667u;
    m.periodic_busy_us = 12000u;
    m.sleep_overhead_us = 500u;
    m.sim_clock_us = 0u;

    const uint8_t dcs51[3] = {0x51u, 0x04u, 0x3eu};
    assert(qcom_dsi_cmd_dma_tx_dcs(&dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                   dcs51, sizeof(dcs51), QCOM_DSI_TX_HS) == QCOM_DSI_OK);
    assert(m.sleep_step_calls >= 2u);
    assert(dma.stats.tx_ok == 1u && dma.stats.tx_fail == 0u);
    assert(dma.stats.max_mdp_wait_us >= 10500u && dma.stats.max_mdp_wait_us <= 14000u);
    assert(m.lock_depth == 0);
}

static void test_partial_wake_failure_and_retry_recovery(void)
{
    mock_dsi_t m;
    qcom_dsi_cmd_dma_t dma;
    qcom_samsung_e6_panel_t panel;
    init_mock_dsi(&m, &dma);
    qcom_e6_panel_init(&panel, &dma, QCOM_E6_BL_EXTENDED_MAX_DBV);
    assert(qcom_e6_set_dimming(&panel, true) == QCOM_DSI_OK);
    assert(qcom_e6_set_dbv(&panel, 1623u) == QCOM_DSI_OK);

    /* 1. Enter standby sleep, then inject MDP_BUSY stuck on first wake attempt -> returns -8
     *    and leaves panel.awake == false so caller MUST retry rather than ignoring error. */
    assert(qcom_e6_standby_sleep(&panel, false) == QCOM_DSI_OK);
    assert(!panel.awake && !panel.locked_120hz);

    m.keep_mdp_busy = true;
    assert(qcom_e6_standby_wake(&panel) == QCOM_DSI_ERR_MDP_BUSY);
    assert(!panel.awake && !panel.locked_120hz);
    assert((dma.stats.last_status0 & QCOM_DSI_STATUS0_MDP_BUSY) != 0u);
    assert(dma.stats.max_mdp_wait_us == QCOM_DSI_MDP_QUIESCE_US);

    /* Clearing MDP_BUSY lets retry succeed cleanly (DCS 0x29 + 120 Hz + TE + dimming + DBV). */
    m.keep_mdp_busy = false;
    m.log_count = 0u;
    assert(qcom_e6_standby_wake(&panel) == QCOM_DSI_OK);
    assert(panel.awake && panel.locked_120hz);
    assert(m.log_count == 12u);
    assert(m.log[0].words[0] == 0x80050029u);
    assert(m.log[9].words[0] == 0x80150035u);
    assert(m.log[11].words[0] == 0xc0390003u && m.log[11].words[1] == 0xff570651u); /* 1623 = 0x0657 */

    /* 2. Partial wake: DCS 0x29 succeeds (trig #1), then MDP_BUSY stalls 120 Hz lock (trig #2).
     *    panel.awake is true while panel.locked_120hz is false; retrying lock_120hz completes
     *    120 Hz lock without redundantly re-sending DCS 0x29. */
    assert(qcom_e6_standby_sleep(&panel, false) == QCOM_DSI_OK);
    m.trig_count = 0u;
    m.keep_mdp_busy_after_trig = 1u; /* assert MDP_BUSY right after DCS 0x29 completes */
    assert(qcom_e6_standby_wake(&panel) == QCOM_DSI_ERR_MDP_BUSY);
    assert(panel.awake && !panel.locked_120hz);

    m.keep_mdp_busy_after_trig = 0u;
    m.keep_mdp_busy = false;
    m.log_count = 0u;
    assert(qcom_e6_lock_120hz(&panel) == QCOM_DSI_OK);
    assert(panel.awake && panel.locked_120hz);
    assert(m.log_count == 9u);
    assert(m.log[0].words[0] == 0xc0390003u && m.log[0].words[1] == 0xff5a5af0u);
    assert(m.log[8].words[0] == 0x80150035u);
}

static void test_backlight_wake_dbv_preserves_lit_brightness(void)
{
    assert(QCOM_DSI_BL_WAKE_RETRY_MS == 50u);
    assert(QCOM_DSI_MDP_QUIESCE_US == 20000u);

    /* CoreBrightness pre-sleep ramp-down to kMinDbv (4) MUST NOT overwrite gLastLit. */
    assert(!qcom_dsi_backlight_should_record_lit(0u, false));
    assert(!qcom_dsi_backlight_should_record_lit(QCOM_E6_BL_MIN_DBV, false));
    assert(qcom_dsi_backlight_should_record_lit(QCOM_E6_BL_MIN_DBV + 1u, false));
    assert(qcom_dsi_backlight_should_record_lit(1623u, false));

    /* Explicit user fuxi-slider drag to minimum IS honored. */
    assert(!qcom_dsi_backlight_should_record_lit(0u, true));
    assert(qcom_dsi_backlight_should_record_lit(QCOM_E6_BL_MIN_DBV, true));

    /* Wake restore falls back to visible default DBV when gLastLit <= kMinDbv (non-slider). */
    assert(qcom_dsi_backlight_wake_dbv(0u, false, QCOM_E6_BL_EXTENDED_MAX_DBV) == QCOM_E6_BL_DEFAULT_DBV);
    assert(qcom_dsi_backlight_wake_dbv(QCOM_E6_BL_MIN_DBV, false, QCOM_E6_BL_EXTENDED_MAX_DBV) == QCOM_E6_BL_DEFAULT_DBV);
    assert(qcom_dsi_backlight_wake_dbv(1623u, false, QCOM_E6_BL_EXTENDED_MAX_DBV) == 1623u);
    assert(qcom_dsi_backlight_wake_dbv(QCOM_E6_BL_MIN_DBV, true, QCOM_E6_BL_EXTENDED_MAX_DBV) == QCOM_E6_BL_MIN_DBV);
    assert(qcom_dsi_backlight_wake_dbv(QCOM_E6_BL_HBM_MAX_DBV, false, QCOM_E6_BL_EXTENDED_MAX_DBV) == QCOM_E6_BL_EXTENDED_MAX_DBV);
}

static void test_wake_need_on_guard(void)
{
    /* Prior failed sleep left panel->awake == true; failed wake must NOT clear gNeedDisplayOn. */
    assert(!qcom_dsi_backlight_wake_cleared_need_on(QCOM_DSI_ERR_NOT_CMD_MODE, true, true));
    assert(!qcom_dsi_backlight_wake_cleared_need_on(QCOM_DSI_ERR_MDP_BUSY, true, true));
    /* Partial wake: DCS 0x29 succeeded (false -> true), 120 Hz lock timed out. */
    assert(qcom_dsi_backlight_wake_cleared_need_on(QCOM_DSI_ERR_MDP_BUSY, false, true));
    /* Clean wake success always clears gNeedDisplayOn. */
    assert(qcom_dsi_backlight_wake_cleared_need_on(QCOM_DSI_OK, true, true));
    /* Failed wake while still asleep keeps gNeedDisplayOn armed. */
    assert(!qcom_dsi_backlight_wake_cleared_need_on(QCOM_DSI_ERR_MDP_BUSY, false, false));
}

static void test_corebrightness_q16_properties_and_marketing_table(void)
{
    /* Verify V57AP / CoreBrightness Q16.16 fixed-point nits constants & Aurora float32 bits. */
    assert(QCOM_DSI_BL_MIN_NITS == 2u);
    assert(QCOM_DSI_BL_MID_NITS == 140u);
    assert(QCOM_DSI_BL_NORMAL_MAX_NITS == 500u);
    assert(QCOM_DSI_BL_MAX_NITS == 1200u);
    assert(QCOM_DSI_BL_MIN_NITS_Q16 == 131072);
    assert(QCOM_DSI_BL_MID_NITS_Q16 == 9175040);
    assert(QCOM_DSI_BL_NORMAL_MAX_NITS_Q16 == 32768000);
    assert(QCOM_DSI_BL_MAX_NITS_Q16 == 78643200);

    float fval = 0.0f;
    uint32_t bits = QCOM_DSI_BL_AURORA_MAX_NITS_F32;
    memcpy(&fval, &bits, sizeof(fval));
    assert(fval == 1200.0f);
    bits = QCOM_DSI_BL_AURORA_ENTER_LUX_F32;
    memcpy(&fval, &bits, sizeof(fval));
    assert(fval == 6001.0f);
    bits = QCOM_DSI_BL_AURORA_EXIT_LUX_F32;
    memcpy(&fval, &bits, sizeof(fval));
    assert(fval == 5000.0f);
    bits = QCOM_DSI_BL_AURORA_SAT_LUX_F32;
    memcpy(&fval, &bits, sizeof(fval));
    assert(fval == 24000.0f);
    bits = QCOM_DSI_BL_AURORA_RAMP_UP_F32;
    memcpy(&fval, &bits, sizeof(fval));
    assert(fval == 2.0f);

    /* Marketing table: 101 Q16.16 entries (404 bytes), exact endpoints + pivot at index 50. */
    int32_t table[QCOM_DSI_BL_MARKETING_TABLE_COUNT];
    assert(!qcom_dsi_backlight_fill_marketing_table(NULL, QCOM_DSI_BL_MARKETING_TABLE_COUNT));
    assert(!qcom_dsi_backlight_fill_marketing_table(table, 3u));
    assert(sizeof(table) == 404u);
    assert(qcom_dsi_backlight_fill_marketing_table(table, QCOM_DSI_BL_MARKETING_TABLE_COUNT));
    assert(table[0] == QCOM_DSI_BL_MIN_NITS_Q16);
    assert(table[QCOM_DSI_BL_MARKETING_MID_INDEX] == QCOM_DSI_BL_MID_NITS_Q16);
    assert(table[QCOM_DSI_BL_MARKETING_TABLE_COUNT - 1u] == QCOM_DSI_BL_MAX_NITS_Q16);

    /* Strictly monotonic across all 101 entries and safely indexable at CBSliderMappingLUT 7/8/9. */
    assert(table[7] < table[8] && table[8] < table[9]);
    for (size_t i = 1u; i < QCOM_DSI_BL_MARKETING_TABLE_COUNT; ++i) {
        assert(table[i] > table[i - 1u]);
    }
}

static void test_millinits_clamping_and_hbm_roundtrip(void)
{
    /* DBV == 0 is off; lit DBV [1..MIN_DBV] MUST clamp to minMilli=2000 (never 651 < 2000!). */
    assert(qcom_dsi_backlight_millinits_for_dbv(0u, QCOM_E6_BL_HBM_MAX_DBV) == 0u);
    for (uint32_t d = 1u; d <= QCOM_E6_BL_MIN_DBV; ++d) {
        assert(qcom_dsi_backlight_millinits_for_dbv(d, QCOM_E6_BL_HBM_MAX_DBV) == QCOM_DSI_BL_MIN_NITS * 1000u);
    }

    /* Exact Samsung E6 MiCode breakpoints: 0x004=2 nit, 0x7ff=500 nit SDR, 0xbff=850 nit, 0xfff=1200 nit HBM. */
    assert(qcom_dsi_backlight_millinits_for_dbv(QCOM_E6_BL_MIN_DBV, QCOM_E6_BL_HBM_MAX_DBV) == 2000u);
    assert(qcom_dsi_backlight_millinits_for_dbv(QCOM_E6_BL_NORMAL_MAX_DBV, QCOM_E6_BL_HBM_MAX_DBV) == 500000u);
    assert(qcom_dsi_backlight_millinits_for_dbv(QCOM_E6_BL_EXTENDED_MAX_DBV, QCOM_E6_BL_HBM_MAX_DBV) == 850000u);
    assert(qcom_dsi_backlight_millinits_for_dbv(QCOM_E6_BL_HBM_MAX_DBV, QCOM_E6_BL_HBM_MAX_DBV) == 1200000u);
    assert(qcom_dsi_backlight_millinits_for_dbv(0xffffu, QCOM_E6_BL_HBM_MAX_DBV) == 1200000u);

    /* Exact inverse mapping into normal SDR + HBM DBV ranges. */
    assert(qcom_dsi_backlight_dbv_for_nits(INT32_MIN, QCOM_E6_BL_HBM_MAX_DBV) == 0u);
    assert(qcom_dsi_backlight_dbv_for_nits(0, QCOM_E6_BL_HBM_MAX_DBV) == 0u);
    assert(qcom_dsi_backlight_dbv_for_nits(1, QCOM_E6_BL_HBM_MAX_DBV) == QCOM_E6_BL_MIN_DBV);
    assert(qcom_dsi_backlight_dbv_for_nits(QCOM_DSI_BL_MIN_NITS_Q16, QCOM_E6_BL_HBM_MAX_DBV) == QCOM_E6_BL_MIN_DBV);
    assert(qcom_dsi_backlight_dbv_for_nits(QCOM_DSI_BL_NORMAL_MAX_NITS_Q16, QCOM_E6_BL_HBM_MAX_DBV) == QCOM_E6_BL_NORMAL_MAX_DBV);
    assert(qcom_dsi_backlight_dbv_for_nits(QCOM_DSI_BL_NITS_TO_Q16(850u), QCOM_E6_BL_HBM_MAX_DBV) == QCOM_E6_BL_EXTENDED_MAX_DBV);
    assert(qcom_dsi_backlight_dbv_for_nits(QCOM_DSI_BL_MAX_NITS_Q16, QCOM_E6_BL_HBM_MAX_DBV) == QCOM_E6_BL_HBM_MAX_DBV);
    assert(qcom_dsi_backlight_dbv_for_nits(INT32_MAX, QCOM_E6_BL_HBM_MAX_DBV) == QCOM_E6_BL_HBM_MAX_DBV);

    /* Full round-trip monotonicity & <= 0.25 nit quantization accuracy across [2..1200] nits. */
    uint32_t prev_dbv = QCOM_E6_BL_MIN_DBV;
    for (uint32_t nits = QCOM_DSI_BL_MIN_NITS; nits <= QCOM_DSI_BL_MAX_NITS; ++nits) {
        const uint32_t dbv = qcom_dsi_backlight_dbv_for_nits(QCOM_DSI_BL_NITS_TO_Q16(nits), QCOM_E6_BL_HBM_MAX_DBV);
        assert(dbv >= prev_dbv && dbv <= QCOM_E6_BL_HBM_MAX_DBV);
        const uint32_t mnits = qcom_dsi_backlight_millinits_for_dbv(dbv, QCOM_E6_BL_HBM_MAX_DBV);
        assert(mnits >= QCOM_DSI_BL_MIN_NITS * 1000u && mnits <= QCOM_DSI_BL_MAX_NITS * 1000u);
        const uint32_t target = nits * 1000u;
        const uint32_t err = mnits > target ? (mnits - target) : (target - mnits);
        assert(err <= 250u); /* <= 0.25 nits (within half a DBV LSB across normal + HBM!) */
        prev_dbv = dbv;
    }

    /* Full DBV-space monotonicity across [4..4095]. */
    uint32_t prev_mnits = 0u;
    for (uint32_t dbv = QCOM_E6_BL_MIN_DBV; dbv <= QCOM_E6_BL_HBM_MAX_DBV; ++dbv) {
        const uint32_t mnits = qcom_dsi_backlight_millinits_for_dbv(dbv, QCOM_E6_BL_HBM_MAX_DBV);
        assert(mnits > prev_mnits);
        prev_mnits = mnits;
    }
}

static void test_nits_cap_and_iomfb_level_mapping(void)
{
    /* brightness-nits-cap clamping matches V57AP [lMinPanel, lMaxPanel]. */
    assert(qcom_dsi_backlight_clamp_nits_cap(INT32_MIN) == QCOM_DSI_BL_MIN_NITS_Q16);
    assert(qcom_dsi_backlight_clamp_nits_cap(0) == QCOM_DSI_BL_MIN_NITS_Q16);
    assert(qcom_dsi_backlight_clamp_nits_cap(QCOM_DSI_BL_NITS_TO_Q16(400u)) == QCOM_DSI_BL_NITS_TO_Q16(400u));
    assert(qcom_dsi_backlight_clamp_nits_cap(QCOM_DSI_BL_NITS_TO_Q16(2000u)) == QCOM_DSI_BL_MAX_NITS_Q16);
    assert(qcom_dsi_backlight_clamp_nits_cap(INT32_MAX) == QCOM_DSI_BL_MAX_NITS_Q16);

    /* Applying nits cap preserves off (<=0) and caps HBM requests cleanly. */
    assert(qcom_dsi_backlight_apply_nits_cap(0, QCOM_DSI_BL_NITS_TO_Q16(400u)) == 0);
    assert(qcom_dsi_backlight_apply_nits_cap(-100, QCOM_DSI_BL_NITS_TO_Q16(400u)) == 0);
    assert(qcom_dsi_backlight_apply_nits_cap(QCOM_DSI_BL_NITS_TO_Q16(140u), QCOM_DSI_BL_NITS_TO_Q16(400u)) ==
           QCOM_DSI_BL_NITS_TO_Q16(140u));
    assert(qcom_dsi_backlight_apply_nits_cap(QCOM_DSI_BL_MAX_NITS_Q16, QCOM_DSI_BL_NITS_TO_Q16(500u)) ==
           QCOM_DSI_BL_NORMAL_MAX_NITS_Q16);

    /* IOMFBBrightnessLevel: <=0 off, 1..65536 normalized slider, >65536 Q16.16 nits (including HBM). */
    assert(qcom_dsi_backlight_dbv_for_level(0, QCOM_DSI_BL_MAX_NITS_Q16, QCOM_E6_BL_HBM_MAX_DBV) == 0u);
    assert(qcom_dsi_backlight_dbv_for_level(65536, QCOM_DSI_BL_MAX_NITS_Q16, QCOM_E6_BL_HBM_MAX_DBV) ==
           QCOM_E6_BL_HBM_MAX_DBV);
    assert(qcom_dsi_backlight_dbv_for_level(65536, QCOM_DSI_BL_NORMAL_MAX_NITS_Q16, QCOM_E6_BL_HBM_MAX_DBV) ==
           QCOM_E6_BL_NORMAL_MAX_DBV);
    assert(qcom_dsi_backlight_dbv_for_level(QCOM_DSI_BL_MIN_NITS_Q16, QCOM_DSI_BL_MAX_NITS_Q16, QCOM_E6_BL_HBM_MAX_DBV) ==
           QCOM_E6_BL_MIN_DBV);
    assert(qcom_dsi_backlight_dbv_for_level(QCOM_DSI_BL_MAX_NITS_Q16, QCOM_DSI_BL_MAX_NITS_Q16, QCOM_E6_BL_HBM_MAX_DBV) ==
           QCOM_E6_BL_HBM_MAX_DBV);
    assert(qcom_dsi_backlight_dbv_for_level(QCOM_DSI_BL_MAX_NITS_Q16, QCOM_DSI_BL_NITS_TO_Q16(850u), QCOM_E6_BL_HBM_MAX_DBV) ==
           QCOM_E6_BL_EXTENDED_MAX_DBV);
}

static float u32_bits_to_f32(uint32_t bits)
{
    float val = 0.0f;
    memcpy(&val, &bits, sizeof(val));
    return val;
}

/* Models CoreBrightness CBAurora::evaluateEntryConditions (iOS 27.0.1 24A446):
 *   - Inactive: cap > threshold * enter_mult (strict gt)
 *   - Active:   cap > threshold              (strict gt) */
static bool aurora_cap_allows_hbm(float cap_nits, float threshold_nits, float enter_mult, bool active)
{
    return active ? (cap_nits > threshold_nits) : (cap_nits > threshold_nits * enter_mult);
}

static void test_aurora_cltm_upo_entry_conditions(void)
{
    const float max_nits = u32_bits_to_f32(QCOM_DSI_BL_AURORA_MAX_NITS_F32);
    const float cltm_thresh = u32_bits_to_f32(QCOM_DSI_BL_AURORA_CLTM_THRESH_F32);
    const float upo_thresh = u32_bits_to_f32(QCOM_DSI_BL_AURORA_UPO_THRESH_F32);
    const float cltm_mult = u32_bits_to_f32(QCOM_DSI_BL_AURORA_CLTM_MULT_F32);
    const float upo_mult = u32_bits_to_f32(QCOM_DSI_BL_AURORA_UPO_MULT_F32);

    assert(max_nits == 1200.0f);
    assert(cltm_thresh == 500.0f);
    assert(upo_thresh == 500.0f);
    assert(cltm_thresh == (float)QCOM_DSI_BL_NORMAL_MAX_NITS);
    assert(upo_thresh == (float)QCOM_DSI_BL_NORMAL_MAX_NITS);
    assert(cltm_mult == 1.18f);
    assert(upo_mult == 1.18f);

    /* CBAurora::setConfiguration initializes cltmCap = upoCap = aurora-maximum-nits (1200.0f).
     * With 500.0f * 1.18f = 590.0f < 1200.0f, both entry and active maintenance succeed. */
    assert(cltm_thresh * cltm_mult == 590.0f);
    assert(upo_thresh * upo_mult == 590.0f);
    assert(aurora_cap_allows_hbm(max_nits, cltm_thresh, cltm_mult, false));
    assert(aurora_cap_allows_hbm(max_nits, upo_thresh, upo_mult, false));
    assert(aurora_cap_allows_hbm(max_nits, cltm_thresh, cltm_mult, true));
    assert(aurora_cap_allows_hbm(max_nits, upo_thresh, upo_mult, true));

    /* Hysteresis band (500.0f < cap <= 590.0f): blocks new entry, sustains active HBM. */
    assert(!aurora_cap_allows_hbm(590.0f, cltm_thresh, cltm_mult, false));
    assert(aurora_cap_allows_hbm(590.0f, cltm_thresh, cltm_mult, true));
    assert(!aurora_cap_allows_hbm(550.0f, upo_thresh, upo_mult, false));
    assert(aurora_cap_allows_hbm(550.0f, upo_thresh, upo_mult, true));

    /* At or below SDR floor (<= 500.0f): blocks both entry and active maintenance (strict gt). */
    assert(!aurora_cap_allows_hbm(500.0f, cltm_thresh, cltm_mult, false));
    assert(!aurora_cap_allows_hbm(500.0f, cltm_thresh, cltm_mult, true));
    assert(!aurora_cap_allows_hbm(450.0f, upo_thresh, upo_mult, false));
    assert(!aurora_cap_allows_hbm(450.0f, upo_thresh, upo_mult, true));

    /* Regression guard: Apple AuroraParams defaults (1200.0f, 1.18f -> 1416.0f) deadlock a 1200-nit panel. */
    assert(!aurora_cap_allows_hbm(max_nits, 1200.0f, 1.18f, false));
    assert(!aurora_cap_allows_hbm(max_nits, 1200.0f, 1.18f, true));
}

int main(void)
{
    test_page_alignment();
    test_samsung_e6_120hz_sequence();
    test_standby_sleep_and_wake_restores_120hz();
    test_backlight_curve_and_dcs51();
    test_dpu9_120hz_te_vblank();
    test_dpu9_vblank_irq_count_gating_and_staleness();
    test_ubwc4_and_qseed4_packing();
    test_dsi_error_recovery_restores_regs();
    test_dsi_intr_ctrl_masks_polled_irqs();
    test_sticky_int_error_bit24_clears_and_recovers();
    test_mdp_busy_prevents_destructive_tpg_fifo_reset();
    test_dpu9_kickoff_serialization_hook();
    test_periodic_120hz_autorefresh_mdp_valley_zero_failures();
    test_periodic_60hz_frame_burst_sleeps_and_succeeds();
    test_partial_wake_failure_and_retry_recovery();
    test_backlight_wake_dbv_preserves_lit_brightness();
    test_wake_need_on_guard();
    test_corebrightness_q16_properties_and_marketing_table();
    test_millinits_clamping_and_hbm_roundtrip();
    test_nits_cap_and_iomfb_level_mapping();
    test_aurora_cltm_upo_entry_conditions();
    printf("PASS: test_dsi_dcs_120hz (all 21 test suites passed)\n");
    return 0;
}
