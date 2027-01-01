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

/* Official Samsung E6 off sequence from MiCode m3_panel_common.dtsi:1-11:
 *   39: F0 5A 5A
 *   05: 28          [20 ms]
 *   39: B0 00 4E 98
 *   39: 98 01 09 80
 *   39: B0 00 0F F6
 *   15: F6 02
 *   15: F7 0F
 *   39: F0 A5 A5    [100 ms]
 * Followed by optional 05: 10 (Sleep In) [120 ms]. */
static const uint8_t k_e6_disp_off[]   = {QCOM_DCS_SET_DISPLAY_OFF};
static const uint8_t k_e6_b0_98_off[]  = {0xB0u, 0x00u, 0x4Eu, 0x98u};
static const uint8_t k_e6_98_val[]     = {0x98u, 0x01u, 0x09u, 0x80u};
static const uint8_t k_e6_b0_f6_off[]  = {0xB0u, 0x00u, 0x0Fu, 0xF6u};
static const uint8_t k_e6_f6_val[]     = {0xF6u, 0x02u};
static const uint8_t k_e6_sleep_in[]   = {QCOM_DCS_ENTER_SLEEP_MODE};

static const qcom_dsi_dcs_cmd_t k_e6_off_cmds[QCOM_E6_OFF_CMD_COUNT] = {
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_unlock_l2, 0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE,       1u, k_e6_disp_off,  20000u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u, k_e6_b0_98_off, 0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u, k_e6_98_val,    0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u, k_e6_b0_f6_off, 0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_f6_val,    0u},
    {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_update,    0u},
    {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_lock_l2,   100000u},
};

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

const qcom_dsi_dcs_cmd_t *qcom_e6_off_cmds(size_t *out_count)
{
    if (out_count) {
        *out_count = QCOM_E6_OFF_CMD_COUNT;
    }
    return k_e6_off_cmds;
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

int qcom_e6_set_dimming(qcom_samsung_e6_panel_t *panel, bool enable)
{
    if (!panel || !panel->dma) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    const uint8_t payload[2] = {
        (uint8_t)QCOM_DCS_WRITE_CTRL_DISPLAY,
        (uint8_t)(enable ? QCOM_E6_CTRL_DIMMING_ON : QCOM_E6_CTRL_DIMMING_OFF),
    };
    const int rc = qcom_dsi_cmd_dma_tx_dcs(panel->dma, QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM,
                                           payload, sizeof(payload), QCOM_DSI_TX_HS);
    if (rc == QCOM_DSI_OK) {
        panel->dimming_enabled = enable;
        panel->dimming_writes += 1u;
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

    int rc;
    if (!enter_sleep_in) {
        /* Reversible standby blanking while UEFI-initialized panel stays powered without
         * a full hardware reset + mdss-dsi-on-command: send ONLY MIPI DCS 0x28 (Display Off)
         * in HS mode. Sending MiCode's full power-down registers (98 01 09 80 / F6 02)
         * shuts down E6 internal LDOs and cannot be reversed by DCS 0x29 alone. */
        const qcom_dsi_dcs_cmd_t standby_off = {
            QCOM_MIPI_DSI_DCS_SHORT_WRITE, 1u, k_e6_disp_off, 20000u,
        };
        rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, &standby_off, 1u, QCOM_DSI_TX_HS);
    } else {
        /* Full panel power-down before rail teardown (MiCode m3_panel_common.dtsi + Sleep In). */
        qcom_dsi_dcs_cmd_t seq[QCOM_E6_OFF_CMD_COUNT + 1u];
        memcpy(seq, k_e6_off_cmds, sizeof(k_e6_off_cmds));
        seq[QCOM_E6_OFF_CMD_COUNT].dt = QCOM_MIPI_DSI_DCS_SHORT_WRITE;
        seq[QCOM_E6_OFF_CMD_COUNT].payload_len = 1u;
        seq[QCOM_E6_OFF_CMD_COUNT].payload = k_e6_sleep_in;
        seq[QCOM_E6_OFF_CMD_COUNT].post_delay_us = 120000u;
        rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, seq, QCOM_E6_OFF_CMD_COUNT + 1u, QCOM_DSI_TX_LP);
    }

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

    const qcom_dsi_tx_mode_t tx_mode = panel->deep_slept ? QCOM_DSI_TX_LP : QCOM_DSI_TX_HS;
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

    int rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, wake_seq, count, tx_mode);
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

    if (panel->dimming_enabled) {
        (void)qcom_e6_set_dimming(panel, true);
    }

    if (panel->last_dbv >= QCOM_E6_BL_MIN_DBV) {
        (void)qcom_e6_set_dbv(panel, panel->last_dbv);
    }
    panel->lhbm_active = false;
    panel->lhbm_mode = QCOM_E6_LHBM_OFF;
    panel->wake_count += 1u;
    return QCOM_DSI_OK;
}

/* Official Xiaomi 13 (fuxi) Samsung E6 dsi_m3_38_0c_0a_dsc_cmd LHBM / FOD spotlight DCS payloads. */
static const uint8_t k_e6_lhbm_b0_92[]       = {0xB0u, 0x03u, 0x87u, 0x92u};
static const uint8_t k_e6_lhbm_92_cfg[]      = {
    0x92u, 0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x19u,
    0xA7u, 0xE4u, 0x29u, 0xE8u, 0xE8u, 0x21u, 0xC8u, 0x66u, 0x60u
};
static const uint8_t k_e6_lhbm_b0_98_b4[]    = {0xB0u, 0x02u, 0xB4u, 0x98u};
static const uint8_t k_e6_lhbm_98_zero[]     = {0x98u, 0x00u, 0x00u};
static const uint8_t k_e6_lhbm_ctrl_on[]     = {QCOM_DCS_WRITE_CTRL_DISPLAY, QCOM_E6_CTRL_LHBM_ON};
static const uint8_t k_e6_lhbm_ctrl_off[]    = {QCOM_DCS_WRITE_CTRL_DISPLAY, QCOM_E6_CTRL_DIMMING_OFF};
static const uint8_t k_e6_lhbm_ctrl_dim[]    = {QCOM_DCS_WRITE_CTRL_DISPLAY, QCOM_E6_CTRL_DIMMING_ON};
static const uint8_t k_e6_fod_hbm_dbv[]      = {QCOM_DCS_SET_DISPLAY_BRIGHTNESS, 0x0Fu, 0xFFu};

int qcom_e6_set_lhbm(qcom_samsung_e6_panel_t *panel, uint32_t mode)
{
    if (!panel || !panel->dma) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    if (mode > QCOM_E6_LHBM_HBM_FOD) {
        return QCOM_DSI_ERR_INVALID_ARG;
    }
    if (!panel->awake) {
        return QCOM_DSI_ERR_NOT_MAPPED;
    }

    if (mode == QCOM_E6_LHBM_OFF) {
        const uint32_t restore_dbv = panel->lhbm_active && panel->pre_lhbm_dbv >= QCOM_E6_BL_MIN_DBV
            ? panel->pre_lhbm_dbv : panel->last_dbv;
        uint8_t dbv_cmd[3] = {
            QCOM_DCS_SET_DISPLAY_BRIGHTNESS,
            (uint8_t)((restore_dbv >> 8) & 0x0Fu),
            (uint8_t)(restore_dbv & 0xFFu),
        };
        const uint8_t *ctrl = panel->dimming_enabled ? k_e6_lhbm_ctrl_dim : k_e6_lhbm_ctrl_off;
        const qcom_dsi_dcs_cmd_t seq[5] = {
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_unlock_l2, 0u},
            {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, ctrl,           0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, dbv_cmd,        0u},
            {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_update,    0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_lock_l2,   0u},
        };
        const int rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, seq, 5u, QCOM_DSI_TX_HS);
        if (rc != QCOM_DSI_OK) {
            return rc;
        }
        panel->lhbm_active = false;
        panel->lhbm_mode = QCOM_E6_LHBM_OFF;
        panel->last_dbv = restore_dbv;
        panel->lhbm_writes += 1u;
        return QCOM_DSI_OK;
    }

    if (!panel->lhbm_active) {
        panel->pre_lhbm_dbv = panel->last_dbv;
    }

    if (mode == QCOM_E6_LHBM_HBM_FOD) {
        const qcom_dsi_dcs_cmd_t seq[4] = {
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_unlock_l2,  0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_fod_hbm_dbv, 0u},
            {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u, k_e6_update,     0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u, k_e6_lock_l2,    0u},
        };
        const int rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, seq, 4u, QCOM_DSI_TX_HS);
        if (rc != QCOM_DSI_OK) {
            return rc;
        }
    } else {
        /* Local HBM white-1000nit (mode=1) or green-500nit (mode=2): program Samsung E6
         * local-HBM spotlight registers (0x92/0x98) and assert CTRL_DISPLAY 0x53=0x30. */
        const uint32_t target_dbv = (mode == QCOM_E6_LHBM_WHITE_1000NIT)
            ? QCOM_E6_BL_HBM_MAX_DBV : QCOM_E6_BL_NORMAL_MAX_DBV;
        uint8_t dbv_cmd[3] = {
            QCOM_DCS_SET_DISPLAY_BRIGHTNESS,
            (uint8_t)((target_dbv >> 8) & 0x0Fu),
            (uint8_t)(target_dbv & 0xFFu),
        };
        const qcom_dsi_dcs_cmd_t seq[9] = {
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u,  k_e6_unlock_l2,    0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u,  k_e6_lhbm_b0_92,   0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        17u, k_e6_lhbm_92_cfg,  0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        4u,  k_e6_lhbm_b0_98_b4, 0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u,  k_e6_lhbm_98_zero, 0u},
            {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u,  k_e6_lhbm_ctrl_on, 0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u,  dbv_cmd,           0u},
            {QCOM_MIPI_DSI_DCS_SHORT_WRITE_PARAM, 2u,  k_e6_update,       0u},
            {QCOM_MIPI_DSI_DCS_LONG_WRITE,        3u,  k_e6_lock_l2,      0u},
        };
        const int rc = qcom_dsi_cmd_dma_tx_batch(panel->dma, seq, 9u, QCOM_DSI_TX_HS);
        if (rc != QCOM_DSI_OK) {
            return rc;
        }
    }

    panel->lhbm_active = true;
    panel->lhbm_mode = mode;
    panel->lhbm_writes += 1u;
    return QCOM_DSI_OK;
}

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
static qcom_samsung_e6_panel_t g_e6_kernel_panel;
static volatile uint32_t g_e6_kernel_panel_ready;

qcom_samsung_e6_panel_t *qcom_e6_kernel_panel(void)
{
    if (__atomic_load_n(&g_e6_kernel_panel_ready, __ATOMIC_ACQUIRE) != 0u) {
        return &g_e6_kernel_panel;
    }
    qcom_dsi_cmd_dma_t *dma = qcom_dsi0_kernel_dma();
    if (!dma) {
        return NULL;
    }
    /* Single-writer init guard: only initialize once and publish with release semantics. */
    static volatile uint32_t init_lock = 0u;
    while (__atomic_exchange_n(&init_lock, 1u, __ATOMIC_ACQUIRE) != 0u) {
        __asm__ volatile("yield" ::: "memory");
    }
    if (__atomic_load_n(&g_e6_kernel_panel_ready, __ATOMIC_RELAXED) == 0u) {
        qcom_e6_panel_init(&g_e6_kernel_panel, dma, QCOM_E6_BL_HBM_MAX_DBV);
        __atomic_store_n(&g_e6_kernel_panel_ready, 1u, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&init_lock, 0u, __ATOMIC_RELEASE);
    return &g_e6_kernel_panel;
}
#endif
