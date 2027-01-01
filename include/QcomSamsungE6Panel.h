// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef QCOM_SAMSUNG_E6_PANEL_H
#define QCOM_SAMSUNG_E6_PANEL_H

#include <stddef.h>
#include <stdint.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "QcomDsiCmdDma.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Samsung E6 AMOLED (dsi_m3_38_0c_0a_dsc_cmd) physical & timing constants. */
#define QCOM_E6_PANEL_WIDTH             1080u
#define QCOM_E6_PANEL_HEIGHT            2400u
#define QCOM_E6_HFP                     124u
#define QCOM_E6_HBP                     124u
#define QCOM_E6_HPW                     32u
#define QCOM_E6_HTOTAL                  (QCOM_E6_PANEL_WIDTH + QCOM_E6_HFP + QCOM_E6_HBP + QCOM_E6_HPW)
#define QCOM_E6_VFP                     128u
#define QCOM_E6_VBP                     132u
#define QCOM_E6_VPW                     24u
#define QCOM_E6_VTOTAL                  (QCOM_E6_PANEL_HEIGHT + QCOM_E6_VFP + QCOM_E6_VBP + QCOM_E6_VPW)

#define QCOM_E6_DSI_CLK_HZ              1100000000u
#define QCOM_E6_MDP_TRANSFER_TIME_US    7300u
#define QCOM_E6_DSC_SLICE_WIDTH         540u
#define QCOM_E6_DSC_SLICE_HEIGHT        40u
#define QCOM_E6_DSC_SLICE_PER_PKT       2u
#define QCOM_E6_DSC_BPC                 8u
#define QCOM_E6_DSC_BPP                 8u

/* Locked 120 Hz timing (ProMotion / VRR disabled; 60 Hz strictly forbidden). */
#define QCOM_E6_LOCKED_REFRESH_HZ       120u
#define QCOM_E6_FRAME_PERIOD_NS         8333333u
#define QCOM_E6_FRAME_STEP_MS           8u

/* Panel TLMM GPIOs and TE select. */
#define QCOM_E6_GPIO_TE                 86u
#define QCOM_E6_TE_PIN_SELECT           1u
#define QCOM_E6_GPIO_RESET              133u
#define QCOM_E6_GPIO_ESD                49u
#define QCOM_E6_GPIO_VCI                127u
#define QCOM_E6_GPIO_VDDIO              126u
#define QCOM_E6_GPIO_VDDD               42u

/* MIPI DCS 0x51 12-bit DBV backlight bounds. */
#define QCOM_E6_BL_MIN_DBV              0x004u
#define QCOM_E6_BL_NORMAL_MAX_DBV       0x7ffu
#define QCOM_E6_BL_EXTENDED_MAX_DBV     0xbffu
#define QCOM_E6_BL_HBM_MAX_DBV          0xfffu
#define QCOM_E6_BL_DEFAULT_DBV          0x43eu
#define QCOM_E6_BL_NORM_MAX             1000u

/* Standard MIPI DCS opcodes used by Samsung E6. */
#define QCOM_DCS_ENTER_SLEEP_MODE       0x10u
#define QCOM_DCS_EXIT_SLEEP_MODE        0x11u
#define QCOM_DCS_SET_DISPLAY_OFF        0x28u
#define QCOM_DCS_SET_DISPLAY_ON         0x29u
#define QCOM_DCS_SET_TEAR_ON            0x35u
#define QCOM_DCS_SET_DISPLAY_BRIGHTNESS 0x51u
#define QCOM_DCS_WRITE_CTRL_DISPLAY     0x53u

/* Samsung E6 CTRL_DISPLAY (0x53) smooth dimming & LHBM values (MiCode m3_panel_common.dtsi). */
#define QCOM_E6_CTRL_DIMMING_ON         0x28u
#define QCOM_E6_CTRL_DIMMING_OFF        0x20u
#define QCOM_E6_CTRL_LHBM_ON            0x30u

/* Samsung E6 optical FOD Local High Brightness Mode (LHBM) spotlight modes (fuxi dsi_m3_38_0c_0a_dsc_cmd). */
#define QCOM_E6_LHBM_OFF                0u
#define QCOM_E6_LHBM_WHITE_1000NIT      1u
#define QCOM_E6_LHBM_GREEN_500NIT       2u
#define QCOM_E6_LHBM_HBM_FOD            3u

/* Exact 8-command 120 Hz switch sequence + TE ON (9 commands total), and 8-command off sequence. */
#define QCOM_E6_120HZ_SWITCH_CMD_COUNT  8u
#define QCOM_E6_120HZ_LOCK_CMD_COUNT    9u
#define QCOM_E6_OFF_CMD_COUNT           8u

typedef struct {
    qcom_dsi_cmd_dma_t *dma;
    uint32_t max_dbv;
    uint32_t last_dbv;
    bool awake;
    bool deep_slept;
    bool locked_120hz;
    bool dimming_enabled;
    uint32_t lock_120hz_count;
    uint32_t sleep_count;
    uint32_t wake_count;
    uint32_t brightness_writes;
    uint32_t dimming_writes;
    bool lhbm_active;
    uint32_t lhbm_mode;
    uint32_t pre_lhbm_dbv;
    uint32_t lhbm_writes;
} qcom_samsung_e6_panel_t;

void qcom_e6_panel_init(qcom_samsung_e6_panel_t *panel, qcom_dsi_cmd_dma_t *dma, uint32_t max_dbv);

/* Returns the exact 8-command Samsung E6 120 Hz HS-mode DCS sequence table. */
const qcom_dsi_dcs_cmd_t *qcom_e6_120hz_switch_cmds(size_t *out_count);

/* Returns the exact 8-command Samsung E6 MiCode m3_panel_common.dtsi Display Off sequence. */
const qcom_dsi_dcs_cmd_t *qcom_e6_off_cmds(size_t *out_count);

/* Sends the 8-command 120 Hz HS-mode DCS sequence + DCS 35 00 (TE ON). */
int qcom_e6_lock_120hz(qcom_samsung_e6_panel_t *panel);

/* Enables or disables Samsung E6 smooth dimming via MIPI DCS 0x53 (0x28 ON / 0x20 OFF). */
int qcom_e6_set_dimming(qcom_samsung_e6_panel_t *panel, bool enable);

/* Perceptual curve mapping normalized [0..1000] -> [0x004..max_dbv] (0 -> 0). */
uint32_t qcom_e6_brightness_to_dbv(uint32_t norm_0_1000, uint32_t max_dbv);

/* Perceptual curve mapping 16-bit slider [0..65535] -> [0x004..max_dbv]. */
uint32_t qcom_e6_slider_to_dbv(uint32_t slider_0_65535, uint32_t max_dbv);

/* Sends MIPI DCS 0x51 <hi> <lo> for a normalized [0..1000] brightness value. */
int qcom_e6_set_brightness(qcom_samsung_e6_panel_t *panel, uint32_t norm_0_1000);

/* Sends raw 12-bit DBV over MIPI DCS 0x51 <hi> <lo> (0x000 allowed when asleep). */
int qcom_e6_set_dbv(qcom_samsung_e6_panel_t *panel, uint32_t dbv);

/* CMD-mode standby sleep: MiCode m3_panel_common.dtsi 8-cmd off sequence [+ optional 10 00 Sleep In]. */
int qcom_e6_standby_sleep(qcom_samsung_e6_panel_t *panel, bool enter_sleep_in);

/* CMD-mode standby wake: [11 00 Sleep Out] + 29 00 (Display On) + 120 Hz lock + dimming/DBV restore. */
int qcom_e6_standby_wake(qcom_samsung_e6_panel_t *panel);

/* Controls Samsung E6 optical fingerprint (FOD) LHBM spotlight (0=off, 1=white-1000nit, 2=green-500nit, 3=hbm-fod). */
int qcom_e6_set_lhbm(qcom_samsung_e6_panel_t *panel, uint32_t mode);

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
/* Unified kernel-wide Samsung E6 panel instance shared between DPU scanout and backlight. */
qcom_samsung_e6_panel_t *qcom_e6_kernel_panel(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* QCOM_SAMSUNG_E6_PANEL_H */
