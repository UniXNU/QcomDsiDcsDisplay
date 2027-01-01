// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef QCOM_DSI_BACKLIGHT_H
#define QCOM_DSI_BACKLIGHT_H

#include <stddef.h>
#include <stdint.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "QcomSamsungE6Panel.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Xiaomi 13 (fuxi) Samsung E6 AMOLED (dsi_m3_38_0c_0a_dsc_cmd) luminance calibration:
 *   - MiCode fuxi-sde-display-mtp.dtsi: bl-min=4, bl-max=4095
 *   - MiCode dsi-panel-m3-38-0c-0a-dsc-cmd.dtsi: fac-bl-max=2047
 *   - Xiaomi fuxi vendor display_id_4630947006070067843.xml:
 *       0.000854597 -> 2 nits, 0.499938 (transitionPoint) -> 500 nits, 1.0 -> 1200 nits,
 *       highBrightnessMode minimumLux=6001, timing timeMaxSecs=0, sdrHdrRatioMap 2..1200 nits
 *   - FrameworkResOverlayFuxi config.xml & V57AP DT: HBM saturation at 24000 lux (1200 nits). */
#define QCOM_DSI_BL_MIN_NITS            2u
#define QCOM_DSI_BL_MID_NITS            140u
#define QCOM_DSI_BL_NORMAL_MAX_NITS     500u
#define QCOM_DSI_BL_MAX_NITS            1200u

#define QCOM_DSI_BL_NITS_TO_Q16(nits)   ((int32_t)((uint32_t)(nits) << 16))
#define QCOM_DSI_BL_MIN_NITS_Q16        QCOM_DSI_BL_NITS_TO_Q16(QCOM_DSI_BL_MIN_NITS)
#define QCOM_DSI_BL_MID_NITS_Q16        QCOM_DSI_BL_NITS_TO_Q16(QCOM_DSI_BL_MID_NITS)
#define QCOM_DSI_BL_NORMAL_MAX_NITS_Q16 QCOM_DSI_BL_NITS_TO_Q16(QCOM_DSI_BL_NORMAL_MAX_NITS)
#define QCOM_DSI_BL_MAX_NITS_Q16        QCOM_DSI_BL_NITS_TO_Q16(QCOM_DSI_BL_MAX_NITS)

/* V57AP / CoreBrightness backlight-marketing-table: 101 Q16.16 entries (404 bytes, 0%..100%). */
#define QCOM_DSI_BL_MARKETING_TABLE_COUNT 101u
#define QCOM_DSI_BL_MARKETING_MID_INDEX   50u

/* V57AP CoreBrightness AAB 3-segment curve constraints & Aurora sunlight HBM anchors. */
#define QCOM_DSI_BL_AAB_EMAX_LUX        5000u
#define QCOM_DSI_BL_AAB_LMAX_NITS       QCOM_DSI_BL_NORMAL_MAX_NITS
#define QCOM_DSI_BL_AAB_E2_LUX          600u
#define QCOM_DSI_BL_AAB_L2_NITS         220u
#define QCOM_DSI_BL_AAB_L0B_NITS        135u
#define QCOM_DSI_BL_PANEL_GAMMA_X1000   2200u

/* IEEE-754 float32 bit patterns for BCAuroraParser (zero FP instructions in kernel). */
#define QCOM_DSI_BL_AURORA_MAX_NITS_F32     0x44960000u /*  1200.0f nits (display_id HBM max)   */
#define QCOM_DSI_BL_AURORA_ENTER_LUX_F32    0x45bb8800u /*  6001.0f lux  (display_id minimumLux)*/
#define QCOM_DSI_BL_AURORA_EXIT_LUX_F32     0x459c4000u /*  5000.0f lux  (aab-constraint-emax)  */
#define QCOM_DSI_BL_AURORA_SAT_LUX_F32      0x46bb8000u /* 24000.0f lux  (fuxi & V57AP HBM peak)*/
#define QCOM_DSI_BL_AURORA_RAMP_UP_F32      0x40000000u /*     2.0f s/stop (V57AP DT)           */
#define QCOM_DSI_BL_AURORA_CLTM_THRESH_F32  0x43fa0000u /*   500.0f nits (SDR max / HBM floor)  */
#define QCOM_DSI_BL_AURORA_UPO_THRESH_F32   0x43fa0000u /*   500.0f nits (SDR max / HBM floor)  */
#define QCOM_DSI_BL_AURORA_CLTM_MULT_F32    0x3f970a3du /*     1.18f (Apple AuroraParams default)*/
#define QCOM_DSI_BL_AURORA_UPO_MULT_F32     0x3f970a3du /*     1.18f (Apple AuroraParams default)*/

/* Pace fade steps at 16 ms (~60 Hz, integer divisor of 120 Hz) to cut DCS 0x51 traffic
 * in half and eliminate the 125 Hz vs 120 Hz beat against DPU9 CMD-mode bursts. */
#define QCOM_DSI_BL_FADE_STEP_MS        16u
/* Fast retry interval for transient panel wake/sleep/DBV recovery on the workloop. */
#define QCOM_DSI_BL_WAKE_RETRY_MS       50u

/* Piecewise-linear physical Q16.16 nits -> 12-bit DBV mapping for Samsung E6:
 *   [2..500] nits <-> [0x004..0x7ff] (normal SDR), [500..1200] nits <-> [0x7ff..0xfff] (HBM). */
uint32_t qcom_dsi_backlight_dbv_for_nits(int32_t nits_q16, uint32_t max_dbv);

/* Exact inverse of qcom_dsi_backlight_dbv_for_nits(): 12-bit DBV -> BrightnessMilliNits.
 * Returns 0 for dbv == 0, and clamps all lit DBV >= 1 to [MIN_NITS*1000, max_milli(max_dbv)]. */
uint32_t qcom_dsi_backlight_millinits_for_dbv(uint32_t dbv, uint32_t max_dbv);

/* Clamps brightness-nits-cap / brightness-nits-max to [MIN_NITS_Q16, MAX_NITS_Q16]. */
int32_t qcom_dsi_backlight_clamp_nits_cap(int32_t cap_q16);

/* Applies thermal/power nits cap (preserving <= 0 as off). */
int32_t qcom_dsi_backlight_apply_nits_cap(int32_t nits_q16, int32_t cap_q16);

/* Maps IOMFBBrightnessLevel (<=0 off, 1..65536 normalized slider, >65536 Q16.16 nits) -> DBV. */
uint32_t qcom_dsi_backlight_dbv_for_level(int32_t level_q16, int32_t cap_q16, uint32_t max_dbv);

/* Fills the 101-entry (404-byte) Q16.16 backlight-marketing-table:
 *   out[0] == MIN_NITS<<16, out[50] == MID_NITS<<16, out[100] == MAX_NITS<<16. */
bool qcom_dsi_backlight_fill_marketing_table(int32_t *out, size_t count);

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
int32_t qcom_dsi_backlight_set_lhbm(uint32_t mode);
uint32_t qcom_dsi_backlight_get_lhbm(void);
void sheng_backlight_policy_refresh(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* QCOM_DSI_BACKLIGHT_H */
