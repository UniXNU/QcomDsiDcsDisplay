// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef QCOM_DPU9_FUXI_SCANOUT_H
#define QCOM_DPU9_FUXI_SCANOUT_H

#include <stddef.h>
#include <stdint.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Xiaomi 13 (fuxi) physical panel and V57AP virtual canvas dimensions. */
#define QCOM_FUXI_PANEL_WIDTH           1080u
#define QCOM_FUXI_PANEL_HEIGHT          2400u
#define QCOM_FUXI_V57_CANVAS_WIDTH      1206u
#define QCOM_FUXI_V57_CANVAS_HEIGHT     2622u
#define QCOM_FUXI_LOCKED_HZ             120u

/* SM8550 DPU 9.0 MDSS UBWC 4.0 / 4.2 registers & encoding constants. */
#define QCOM_DPU9_MDSS_UBWC_DEC_HW_VER  0x0058u
#define QCOM_DPU9_MDSS_UBWC_STATIC      0x0144u
#define QCOM_DPU9_MDSS_UBWC_CTRL_2      0x0150u
#define QCOM_DPU9_MDSS_UBWC_PRED_MODE   0x0154u

#define QCOM_DPU9_UBWC_VERSION_4_2      0x40000002u
#define QCOM_DPU9_UBWC_CTRL2_TAG_4_0    2u
#define QCOM_DPU9_UBWC_DEFAULT_SWIZZLE  6u
#define QCOM_DPU9_UBWC_DEFAULT_HBB      16u
#define QCOM_DPU9_SSPP_FETCH_CFG_RESET  0x00000087u
#define QCOM_DPU9_SSPP_UBWC_FETCH_MODE  (2u << 30)
#define QCOM_DPU9_SSPP_UBWC_UNPACK_WZYX 0x03010002u
#define QCOM_DPU9_SSPP_UBWC_STATIC_RGB4 (1u << 30)
#define QCOM_DPU9_SSPP_OP_BWC_EN        (1u << 0)
#define QCOM_DPU9_SSPP_OP_PE_OVERRIDE   (1u << 31)
#define QCOM_DPU9_SSPP_UBWC_ERR_CLEAR   (1u << 31)

/* SSPP software pixel extension & QSEED4 v3.2 register offsets (pipe-relative). */
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C0_LR 0x0100u
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C0_TB 0x0104u
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C0_RQ 0x0108u
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C1_LR 0x0110u
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C1_TB 0x0114u
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C1_RQ 0x0118u
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C3_LR 0x0120u
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C3_TB 0x0124u
#define QCOM_DPU9_SSPP_SW_PIX_EXT_C3_RQ 0x0128u

/* Pure helpers for UBWC 4.0 register packing and QSEED4 downscale math. */
static inline uint32_t qcom_dpu9_encode_mdss_ubwc_static(
    uint32_t swizzle,
    uint32_t hbb,
    bool bank_spread,
    bool macrotile)
{
    const uint32_t hbb_enc = (hbb >= 13u && hbb <= 20u) ? (hbb - 13u) : 3u;
    return (swizzle & 0x7u) |
           (bank_spread ? (1u << 3) : 0u) |
           ((hbb_enc & 0x7u) << 4) |
           (macrotile ? (1u << 12) : 0u);
}

static inline uint32_t qcom_dpu9_ubwc_ctrl2_tag(uint32_t dec_hw_ver)
{
    (void)dec_hw_ver;
    return QCOM_DPU9_UBWC_CTRL2_TAG_4_0;
}

static inline uint32_t qcom_dpu9_encode_sspp_fetch_config(uint32_t hbb)
{
    const uint32_t hbb_enc = (hbb >= 13u && hbb <= 20u) ? (hbb - 13u) : 3u;
    return QCOM_DPU9_SSPP_FETCH_CFG_RESET | (hbb_enc << 18);
}

typedef struct {
    bool enabled;
    uint32_t src_w;
    uint32_t src_h;
    uint32_t dst_w;
    uint32_t dst_h;
    uint32_t phase_step_x;
    uint32_t phase_step_y;
    uint32_t preload;
    uint32_t qseed_op_mode;
} qcom_dpu9_qseed4_plan_t;

static inline bool qcom_dpu9_plan_vig0_qseed4(
    uint32_t src_w,
    uint32_t src_h,
    uint32_t dst_w,
    uint32_t dst_h,
    uint32_t src_fmt,
    qcom_dpu9_qseed4_plan_t *out)
{
    if (!out || !src_w || !src_h || !dst_w || !dst_h) {
        return false;
    }
    if (dst_w > src_w * 4u || src_w > dst_w * 4u ||
        dst_h > src_h * 4u || src_h > dst_h * 4u) {
        return false;
    }
    out->src_w = src_w;
    out->src_h = src_h;
    out->dst_w = dst_w;
    out->dst_h = dst_h;
    if (src_w == dst_w && src_h == dst_h) {
        out->enabled = false;
        out->phase_step_x = 1u << 21;
        out->phase_step_y = 1u << 21;
        out->preload = 0u;
        out->qseed_op_mode = 0u;
        return true;
    }
    out->enabled = true;
    out->phase_step_x = (uint32_t)((((uint64_t)src_w) << 21) / dst_w) & 0xffffffu;
    out->phase_step_y = (uint32_t)((((uint64_t)src_h) << 21) / dst_h) & 0xffffffu;
    out->preload = (4u << 0) | (2u << 8) | (4u << 16) | (2u << 24);
    uint32_t op = 1u | (3u << 16) | (1u << 31);
    if ((src_fmt & (1u << 14)) == 0u) {
        op |= (1u << 14);
    }
    if ((src_fmt & (1u << 8)) != 0u) {
        op |= (1u << 10) | (1u << 29);
    }
    out->qseed_op_mode = op;
    return true;
}

struct NativeDpuBackendOps;

void qcom_dpu9_fuxi_backend_probe(void);
const struct NativeDpuBackendOps *qcom_dpu9_fuxi_backend_ops(void);

extern volatile int32_t native_dpu9_stats[8];
extern volatile uint32_t native_dpu9_ubwc_diag[10];
extern volatile int32_t native_dpu9_ubwc_mode;

bool native_dpu_ubwc_ready(void);
bool native_adreno_dpu_ubwc_ready(void);
uint32_t native_dpu_ubwc_hbb(void);
void native_dpu_set_scanout_slot(unsigned slot, uint64_t physical);
bool native_adreno_is_dpu_scanout_surface(uint64_t first_pa);
bool native_adreno_note_ubwc_surface(uint64_t first_pa, uint32_t bytes,
                                     uint32_t m0, uint32_t m1, uint32_t m2);
bool native_adreno_note_ubwc_companion(uint64_t anchor_pa, void *companion_desc,
                                       uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2);
void native_adreno_clear_ubwc_surface(uint64_t first_pa);
void native_adreno_clear_ubwc_by_companion(void *companion_desc);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_DPU9_FUXI_SCANOUT_H */
