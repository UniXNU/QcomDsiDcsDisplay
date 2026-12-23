// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "QcomSamsungE6Panel.h"

#include <string.h>

/* Official Samsung E6 120 Hz HS-mode MIPI DCS switch sequence (CN m3 & Global m3gl identical).
 * Never emits 60 08 (60 Hz); always selects 60 00 (120 Hz) and latches with F7 0F. */
static const uint8_t k_e6_unlock_l2[]  = {0xF0u, 0x5Au, 0x5Au};
static const uint8_t k_e6_120hz_sel[]  = {0x60u, 0x00u};
static const uint8_t k_e6_b0_bd_off[]  = {0xB0u, 0x00u, 0x30u, 0xBDu};
static const uint8_t k_e6_bd_val[]     = {0xBDu, 0x04u};
static const uint8_t k_e6_b0_f2_off[]  = {0xB0u, 0x00u, 0x16u, 0xF2u};
static const uint8_t k_e6_f2_val[]     = {0xF2u, 0x01u, 0x70u};
static const uint8_t k_e6_update[]     = {0xF7u, 0x0Fu};
static const uint8_t k_e6_lock_l2[]    = {0xF0u, 0xA5u, 0xA5u};
static const uint8_t k_e6_te_on[]      = {QCOM_DCS_SET_TEAR_ON, 0x00u};

static const qcom_dsi_dcs_cmd_t k_e6_120hz_cmds[QCOM_E6_120HZ_SWITCH_CMD_COUNT] = {
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_unlock_l2, 0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_120hz_sel, 0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u, k_e6_b0_bd_off, 0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_bd_val,    0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u, k_e6_b0_f2_off, 0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_f2_val,    0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_update,    0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_lock_l2,   0u},
};

static const qcom_dsi_dcs_cmd_t k_e6_120hz_lock_cmds[QCOM_E6_120HZ_LOCK_CMD_COUNT] = {
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_unlock_l2, 0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_120hz_sel, 0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u, k_e6_b0_bd_off, 0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_bd_val,    0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u, k_e6_b0_f2_off, 0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_f2_val,    0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_update,    0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_lock_l2,   0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_te_on,     0u},
};

static uint32_t sanitize_max_dbv(uint32_t max_dbv)
{
    if (max_dbv < QCOM_E6_BL_MIN_DBV) {
        return QCOM_E6_BL_NORMAL_MAX_DBV;
    }
    if (max_dbv > QCOM_E6_BL_HBM_MAX_DBV) {
        return QCOM_E6_BL_HBM_MAX_DBV;
    }
    return max_dbv;
}

/* Blended perceptual curve: 0.06*t + 0.30*t^2 + 0.64*t^3 in Q16 fixed-point [0..65536]. */
static uint32_t curve_q16_to_dbv(uint32_t t_q16, uint32_t max_dbv)
{
    const uint32_t ceiling = sanitize_max_dbv(max_dbv);
    if (t_q16 > 65536u) {
        t_q16 = 65536u;
    }
    const uint64_t t = (uint64_t)t_q16;
    const uint64_t t2 = (t * t + 32768ull) >> 16;
    const uint64_t t3 = (t2 * t + 32768ull) >> 16;
    const uint64_t blend = (6ull * t + 30ull * t2 + 64ull * t3 + 50ull) / 100ull;
    const uint32_t span = ceiling - QCOM_E6_BL_MIN_DBV;
    const uint32_t dbv = QCOM_E6_BL_MIN_DBV + (uint32_t)((blend * span + 32768ull) >> 16);
    if (dbv < QCOM_E6_BL_MIN_DBV) {
        return QCOM_E6_BL_MIN_DBV;
    }
    if (dbv > ceiling) {
        return ceiling;
    }
    return dbv;
}

void qcom_e6_panel_init(qcom_samsung_e6_panel_t *panel, qcom_dsi_cmd_dma_t *dma, uint32_t max_dbv)
{
    if (!panel) {
        return;
    }
    memset(panel, 0, sizeof(*panel));
    panel->dma = dma;
    panel->max_dbv = sanitize_max_dbv(max_dbv);
    panel->last_dbv = QCOM_E6_BL_DEFAULT_DBV;
    if (panel->last_dbv > panel->max_dbv) {
        panel->last_dbv = panel->max_dbv / 2u;
    }
    panel->awake = true;
    panel->deep_slept = false;
    panel->locked_120hz = false;
}

const qcom_dsi_dcs_cmd_t *qcom_e6_120hz_switch_cmds(size_t *out_count)
{
    if (out_count) {
        *out_count = QCOM_E6_120HZ_SWITCH_CMD_COUNT;
    }
    return k_e6_120hz_cmds;
}

int qcom_e6_lock_120hz(qcom_samsung_e6_panel_t *panel)
{
    if (!panel || !panel->dma) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    const int rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, k_e6_120hz_lock_cmds,
                                             QCOM_E6_120HZ_LOCK_CMD_COUNT, QCOM_DSI_TX_HS);
    if (rc == QCOM_DSI_OK) {
        panel->locked_120hz = true;
        panel->lock_120hz_count += 1u;
    }
    return rc;
}

uint32_t qcom_e6_brightness_to_dbv(uint32_t norm_0_1000, uint32_t max_dbv)
{
    if (norm_0_1000 == 0u) {
        return 0u;
    }
    if (norm_0_1000 >= QCOM_E6_BL_NORM_MAX) {
        return sanitize_max_dbv(max_dbv);
    }
    const uint32_t t_q16 = (uint32_t)(((uint64_t)norm_0_1000 * 65536ull + 500ull) / QCOM_E6_BL_NORM_MAX);
    return curve_q16_to_dbv(t_q16, max_dbv);
}

uint32_t qcom_e6_slider_to_dbv(uint32_t slider_0_65535, uint32_t max_dbv)
{
    const uint32_t clamped = slider_0_65535 > 0xffffu ? 0xffffu : slider_0_65535;
    const uint32_t t_q16 = (uint32_t)(((uint64_t)clamped * 65536ull + 0x7fffu) / 0xffffu);
    return curve_q16_to_dbv(t_q16, max_dbv);
}

int qcom_e6_set_dbv(qcom_samsung_e6_panel_t *panel, uint32_t dbv)
{
    if (!panel || !panel->dma) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    const uint32_t ceiling = sanitize_max_dbv(panel->max_dbv);
    uint32_t clamped = dbv;
    if (clamped == 0u && !panel->awake) {
        clamped = 0u;
    } else if (clamped < QCOM_E6_BL_MIN_DBV) {
        clamped = QCOM_E6_BL_MIN_DBV;
    } else if (clamped > ceiling) {
        clamped = ceiling;
    }

    const uint8_t payload[3] = {
        QCOM_DCS_SET_DISPLAY_BRIGHTNESS,
        (uint8_t)((clamped >> 8) & 0x0fu),
        (uint8_t)(clamped & 0xffu),
    };
    const int rc = qcom_dsi_cmd_dma_tx_dcs(panel->dma, QCOM_MIPI_DSI_DCS_LONG_WRITE,
                                           payload, sizeof(payload), QCOM_DSI_TX_HS);
    if (rc == QCOM_DSI_OK) {
        if (clamped >= QCOM_E6_BL_MIN_DBV) {
            panel->last_dbv = clamped;
        }
        panel->brightness_writes += 1u;
    }
    return rc;
}

int qcom_e6_set_brightness(qcom_samsung_e6_panel_t *panel, uint32_t norm_0_1000)
{
    if (!panel) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    const uint32_t dbv = qcom_e6_brightness_to_dbv(norm_0_1000, panel->max_dbv);
    return qcom_e6_set_dbv(panel, dbv);
}

int qcom_e6_standby_sleep(qcom_samsung_e6_panel_t *panel, bool enter_sleep_in)
{
    if (!panel || !panel->dma) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    static const uint8_t k_disp_off[] = {QCOM_DCS_SET_DISPLAY_OFF};
    static const uint8_t k_sleep_in[] = {QCOM_DCS_ENTER_SLEEP_MODE};

    qcom_dsi_dcs_cmd_t seq[2];
    size_t count = 1u;
    seq[0].dt = QCOM_MIPI_DSI_DCS_SHORT_WRITE;
    seq[0].payload_len = 1u;
    seq[0].payload = k_disp_off;
    seq[0].post_delay_us = 20000u;

    if (enter_sleep_in) {
        seq[1].dt = QCOM_MIPI_DSI_DCS_SHORT_WRITE;
        seq[1].payload_len = 1u;
        seq[1].payload = k_sleep_in;
        seq[1].post_delay_us = 120000u;
        count = 2u;
    }

    const int rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, seq, count, QCOM_DSI_TX_LP);
    if (rc == QCOM_DSI_OK) {
        panel->awake = false;
        panel->deep_slept = enter_sleep_in;
        panel->locked_120hz = false;
        panel->sleep_count += 1u;
    }
    return rc;
}

int qcom_e6_standby_wake(qcom_samsung_e6_panel_t *panel)
{
    if (!panel || !panel->dma) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    static const uint8_t k_sleep_out[] = {QCOM_DCS_EXIT_SLEEP_MODE};
    static const uint8_t k_disp_on[]   = {QCOM_DCS_SET_DISPLAY_ON};

    qcom_dsi_dcs_cmd_t wake_seq[2];
    size_t count = 0u;
    if (panel->deep_slept) {
        wake_seq[count].dt = QCOM_MIPI_DSI_DCS_SHORT_WRITE;
        wake_seq[count].payload_len = 1u;
        wake_seq[count].payload = k_sleep_out;
        wake_seq[count].post_delay_us = 120000u;
        count += 1u;
    }
    wake_seq[count].dt = QCOM_MIPI_DSI_DCS_SHORT_WRITE;
    wake_seq[count].payload_len = 1u;
    wake_seq[count].payload = k_disp_on;
    wake_seq[count].post_delay_us = 20000u;
    count += 1u;

    int rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, wake_seq, count, QCOM_DSI_TX_LP);
    if (rc != QCOM_DSI_OK) {
        return rc;
    }

    panel->awake = true;
    panel->deep_slept = false;

    /* Unconditionally re-apply locked 120 Hz + TE ON on every wake (zero fallback to 60 Hz). */
    rc = qcom_e6_lock_120hz(panel);
    if (rc != QCOM_DSI_OK) {
        return rc;
    }

    if (panel->last_dbv >= QCOM_E6_BL_MIN_DBV) {
        (void)qcom_e6_set_dbv(panel, panel->last_dbv);
    }
    panel->wake_count += 1u;
    return QCOM_DSI_OK;
}
