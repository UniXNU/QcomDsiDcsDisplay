// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef QCOM_DSI_BACKLIGHT_H
#define QCOM_DSI_BACKLIGHT_H

#include <stdint.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "QcomSamsungE6Panel.h"

#ifdef __cplusplus
extern "C" {
#endif

#define QCOM_DSI_BL_MIN_NITS            2u
#define QCOM_DSI_BL_MID_NITS            140u
#define QCOM_DSI_BL_MAX_NITS            500u
/* Pace fade steps at 16 ms (~60 Hz, integer divisor of 120 Hz) to cut DCS 0x51 traffic
 * in half and eliminate the 125 Hz vs 120 Hz beat against DPU9 CMD-mode bursts. */
#define QCOM_DSI_BL_FADE_STEP_MS        16u

/* Fixed-point Q16.16 nits -> 12-bit DBV mapping using the Samsung E6 perceptual curve. */
uint32_t qcom_dsi_backlight_dbv_for_nits(int32_t nits_q16, uint32_t max_dbv);

extern volatile int32_t native_backlight_stats[16];

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
void qcom_dsi_backlight_start(void);
void qcom_dsi_backlight_display_power(bool on);
void qcom_dsi_backlight_probe(void);
int32_t qcom_dsi_backlight_set_level(int32_t level_q16);
int32_t qcom_dsi_backlight_set_nits(int32_t nits_q16);
void sheng_backlight_policy_refresh(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* QCOM_DSI_BACKLIGHT_H */
