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
/* Fast retry interval for transient panel wake/sleep/DBV recovery on the workloop. */
#define QCOM_DSI_BL_WAKE_RETRY_MS       50u

/* Fixed-point Q16.16 nits -> 12-bit DBV mapping using the Samsung E6 perceptual curve. */
uint32_t qcom_dsi_backlight_dbv_for_nits(int32_t nits_q16, uint32_t max_dbv);

/* Returns true if a target DBV should update remembered lit brightness (gLastLit).
 * Prevents CoreBrightness pre-sleep ramp-down to kMinDbv (4) from clobbering wake DBV
 * while still honoring an explicit user fuxi-slider minimum selection. */
bool qcom_dsi_backlight_should_record_lit(uint32_t goal, bool slider_authoritative);

/* Computes the base DBV to restore on display wake, falling back to QCOM_E6_BL_DEFAULT_DBV
 * when last_lit was never set above kMinDbv by an authoritative user slider. */
uint32_t qcom_dsi_backlight_wake_dbv(uint32_t last_lit, bool slider_authoritative, uint32_t max_dbv);

/* Returns true only when qcom_e6_standby_wake() succeeded or transitioned panel->awake
 * from false to true (partial wake: DCS 0x29 succeeded, 120 Hz lock timed out).
 * Prevents falsely clearing gNeedDisplayOn when panel->awake was already true from an
 * earlier failed sleep and standby_wake() failed before sending DCS 0x29. */
bool qcom_dsi_backlight_wake_cleared_need_on(int rc, bool was_awake, bool now_awake);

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
