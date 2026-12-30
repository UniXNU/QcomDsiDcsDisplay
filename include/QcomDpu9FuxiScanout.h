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
#define QCOM_DPU9_SSPP_UBWC_META_ERR    0x012cu

/* Local SM8550 DPU 9.0 corrected offsets (matches sde_hw_ctl.c / sde_hw_sspp.c / UniXNU-caihong). */
#define QCOM_DPU9_CTL_LAYER_EXT4        0x00b8u
#define QCOM_DPU9_CTL_BORDER_EN         (1u << 24)
#define QCOM_DPU9_SSPP_REC1_OUT_SIZE    0x0160u
#define QCOM_DPU9_SSPP_REC1_OUT_XY      0x0164u
#define QCOM_DPU9_SSPP_REC1_SRC_XY      0x0168u
#define QCOM_DPU9_SSPP_REC1_SRC_SIZE    0x016cu
#define QCOM_DPU9_SSPP_MULTIRECT_OP     0x0170u
#define QCOM_DPU9_SSPP_REC1_SRC_FMT     0x0174u
#define QCOM_DPU9_SSPP_REC1_UNPACK_PAT  0x0178u
#define QCOM_DPU9_SSPP_REC1_SRC_OP_MODE 0x017cu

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
    uint32_t init_phase_x;
    uint32_t init_phase_y;
    uint32_t pe_lr;
    uint32_t pe_tb;
    uint32_t req_w;
    uint32_t req_h;
    uint32_t uv_phase_step_x;
    uint32_t uv_phase_step_y;
    uint32_t uv_init_phase_x;
    uint32_t uv_init_phase_y;
    uint32_t uv_pe_lr;
    uint32_t uv_req_w;
    uint32_t uv_req_h;
    uint32_t preload;
    uint32_t qseed_op_mode;
} qcom_dpu9_qseed4_plan_t;

static inline int32_t qcom_dpu9_qseed_left_ext(int64_t init_phase, int32_t tap)
{
    const int64_t clean = init_phase & ~(int64_t)0x7fffLL;
    const int64_t need = clean - ((int64_t)tap << 21);
    if (need < 0) {
        return (int32_t)((-need + 0x1fffffLL) >> 21);
    }
    return -(int32_t)(need >> 21);
}

static inline int32_t qcom_dpu9_qseed_right_ext(
    int64_t init_phase,
    uint32_t out_len,
    uint32_t step,
    uint32_t src_len,
    int32_t tap)
{
    const int64_t end_diff = init_phase + (int64_t)(out_len - 1u) * (int64_t)step -
                             ((int64_t)(src_len - 1u) << 21);
    const int64_t clean = (end_diff & ~(int64_t)0x7fffLL) + ((int64_t)tap << 21) +
                          ((end_diff & 0x1f8000LL) == 0 ? ((int64_t)1LL << 21) : 0LL);
    if (clean > 0) {
        return (int32_t)((clean + 0x1fffffLL) >> 21);
    }
    return -(int32_t)((-clean) >> 21);
}

/* Verbatim UniXNU-caihong PadDpuScanout.inc:2508-2663 QSEED4 pixel-center InitPhase,
 * SW_PIX_EXT overfetch, preload, and half-res UV calculation (single-LM). */
static inline bool qcom_dpu9_plan_qseed4_ex(
    uint32_t src_w,
    uint32_t src_h,
    uint32_t dst_w,
    uint32_t dst_h,
    bool yuv,
    bool is_dx,
    qcom_dpu9_qseed4_plan_t *out)
{
    if (!out || !src_w || !src_h || !dst_w || !dst_h) {
        return false;
    }
    if (yuv && ((src_w & 1u) != 0u || (src_h & 1u) != 0u)) {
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
    out->pe_lr = 0u;
    out->pe_tb = 0u;
    out->req_w = src_w;
    out->req_h = src_h;
    out->uv_pe_lr = 0u;
    out->uv_req_w = yuv ? (src_w / 2u) : src_w;
    out->uv_req_h = yuv ? (src_h / 2u) : src_h;
    if (src_w == dst_w && src_h == dst_h && !yuv) {
        out->enabled = false;
        out->phase_step_x = 1u << 21;
        out->phase_step_y = 1u << 21;
        out->init_phase_x = 0u;
        out->init_phase_y = 0u;
        out->uv_phase_step_x = 1u << 21;
        out->uv_phase_step_y = 1u << 21;
        out->uv_init_phase_x = 0u;
        out->uv_init_phase_y = 0u;
        out->preload = 0u;
        out->qseed_op_mode = 0u;
        return true;
    }
    out->enabled = true;
    const uint32_t step_x = (uint32_t)((((uint64_t)src_w) << 21) / dst_w) & 0xffffffu;
    const uint32_t step_y = (uint32_t)((((uint64_t)src_h) << 21) / dst_h) & 0xffffffu;
    const int64_t g_init_x = (((int64_t)step_x - ((int64_t)1LL << 21)) >> 1) + 0x4000LL;
    const int64_t g_init_y = (((int64_t)step_y - ((int64_t)1LL << 21)) >> 1) + 0x4000LL;

    out->phase_step_x = step_x;
    out->phase_step_y = step_y;
    out->init_phase_x = (uint32_t)(g_init_x & 0x1fffffLL);
    out->init_phase_y = (uint32_t)(g_init_y & 0x1fffffLL);

    const int32_t left_ext = qcom_dpu9_qseed_left_ext(g_init_x, 5);
    const int32_t right_ext = qcom_dpu9_qseed_right_ext(g_init_x, dst_w, step_x, src_w, 5);
    /* Single-LM full layer slice: availLeft == 0, availRight == 0 -> clamp positive fetch to 0. */
    int32_t left_ftch = (left_ext > 0) ? 0 : left_ext;
    int32_t right_ftch = (right_ext > 0) ? 0 : right_ext;
    if (left_ftch < -(int32_t)(src_w - 1u)) {
        left_ftch = -(int32_t)(src_w - 1u);
    }
    if (right_ftch < -(int32_t)(src_w - 1u)) {
        right_ftch = -(int32_t)(src_w - 1u);
    }
    if ((int32_t)src_w + left_ftch + right_ftch < 1) {
        left_ftch = 0;
        right_ftch = 0;
    }
    out->req_w = (uint32_t)((int32_t)src_w + left_ftch + right_ftch);
    out->req_h = src_h;
    out->pe_lr = (((uint32_t)right_ftch & 0xffu) << 24) | (((uint32_t)left_ftch & 0xffu) << 8);
    out->pe_tb = 0u;

    const int32_t top_ext = qcom_dpu9_qseed_left_ext(g_init_y, 1);
    int32_t pl_x = left_ftch - left_ext + 12;
    int32_t pl_y = -top_ext + 4;
    if (pl_x < 1) pl_x = 1;
    if (pl_x > 127) pl_x = 127;
    if (pl_y < 1) pl_y = 1;
    if (pl_y > 127) pl_y = 127;

    uint32_t uv_load_x = (uint32_t)pl_x;
    uint32_t uv_load_y = (uint32_t)pl_y;
    if (yuv) {
        const int64_t ux = (g_init_x >> 1) - ((int64_t)1LL << 19);
        const int64_t uy = (g_init_y >> 1) - ((int64_t)1LL << 19);
        out->uv_phase_step_x = step_x / 2u;
        out->uv_phase_step_y = step_y / 2u;
        out->uv_init_phase_x = (uint32_t)ux & 0x1fffffu;
        out->uv_init_phase_y = (uint32_t)uy & 0x1fffffu;
        const int32_t u_le = qcom_dpu9_qseed_left_ext(ux, 5);
        const int32_t u_te = qcom_dpu9_qseed_left_ext(uy, 1);
        out->uv_pe_lr = 0u;
        out->uv_req_w = src_w / 2u;
        out->uv_req_h = src_h / 2u;
        int32_t u_pl_x = 12 - u_le;
        int32_t u_pl_y = 4 - u_te;
        if (u_pl_x < 1) u_pl_x = 1;
        if (u_pl_x > 127) u_pl_x = 127;
        if (u_pl_y < 1) u_pl_y = 1;
        if (u_pl_y > 127) u_pl_y = 127;
        uv_load_x = (uint32_t)u_pl_x;
        uv_load_y = (uint32_t)u_pl_y;
    } else {
        out->uv_phase_step_x = step_x;
        out->uv_phase_step_y = step_y;
        out->uv_init_phase_x = out->init_phase_x;
        out->uv_init_phase_y = out->init_phase_y;
        out->uv_pe_lr = out->pe_lr;
        out->uv_req_w = out->req_w;
        out->uv_req_h = out->req_h;
    }

    out->preload = (uv_load_y << 24) | (uv_load_x << 16) |
                   ((uint32_t)pl_y << 8) | (uint32_t)pl_x;
    out->qseed_op_mode = 1u | (3u << 16) | (is_dx ? 0u : (1u << 14)) |
                         (yuv ? ((1u << 12) | (3u << 24)) : ((1u << 10) | (1u << 29)));
    return true;
}

static inline bool qcom_dpu9_plan_vig0_qseed4(
    uint32_t src_w,
    uint32_t src_h,
    uint32_t dst_w,
    uint32_t dst_h,
    uint32_t src_fmt,
    qcom_dpu9_qseed4_plan_t *out)
{
    const bool is_dx = ((src_fmt & ((1u << 14) | (1u << 16))) != 0u);
    return qcom_dpu9_plan_qseed4_ex(src_w, src_h, dst_w, dst_h, false, is_dx, out);
}

struct NativeDpuBackendOps;

void qcom_dpu9_fuxi_backend_probe(void);
const struct NativeDpuBackendOps *qcom_dpu9_fuxi_backend_ops(void);

extern volatile int32_t native_dpu9_stats[8];
extern volatile uint32_t native_dpu9_ubwc_diag[10];
extern volatile int32_t native_dpu9_ubwc_mode;
/* Frames started, frames sent, starts left to the interrupt, starts after a timeout, 1 with autorefresh off. */
extern volatile uint32_t native_dpu9_tx[5];
void qcom_dpu9_fuxi_set_autorefresh(bool on);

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
void native_adreno_clear_ubwc_by_anchor(uint64_t anchor_pa);
bool native_dpu_query_ubwc_surface(uint64_t anchor_pa, uint32_t *out_total_bytes,
                                   uint32_t *out_pixel_offset, uint32_t *out_pixel_pitch,
                                   uint32_t *out_flag_pitch);

#ifdef QCOM_DPU9_FUXI_HOST_TEST
typedef struct {
    void *cookie;
    uint32_t (*rd_mdss)(void *cookie, uint32_t off);
    void     (*wr_mdss)(void *cookie, uint32_t off, uint32_t val);
    uint32_t (*rd_mdp)(void *cookie, uint32_t off);
    void     (*wr_mdp)(void *cookie, uint32_t off, uint32_t val);
    uint64_t (*now_abs)(void *cookie);
    uint32_t (*fdt_hbb)(void *cookie);
    void     (*barrier)(void *cookie);
    void     (*vblank_suspend)(void *cookie, bool reset_te);
    void     (*vblank_resume)(void *cookie);
    void     (*scanout_released)(void *cookie);
    uint64_t (*vblank_irq_count)(void *cookie);
} qcom_dpu9_fuxi_host_io_t;

void qcom_dpu9_fuxi_host_reset(const qcom_dpu9_fuxi_host_io_t *io);
void qcom_dpu9_fuxi_host_set_dsi_lock(void (*lock_fn)(void *cookie),
                                      void (*unlock_fn)(void *cookie),
                                      void *cookie);
void qcom_dpu9_fuxi_host_set_ubwc_hooks(void (*lock_fn)(void *cookie),
                                        void (*unlock_fn)(void *cookie),
                                        void (*retain_fn)(void *cookie, void *comp_desc),
                                        void (*release_fn)(void *cookie, void *comp_desc),
                                        void *cookie);
bool native_dpu_ubwc_companion_matches(uint64_t anchor_pa, const void *comp_desc, bool cur_active);
bool qcom_dpu9_fuxi_host_ctl0_flush_pending(void *cookie);
void qcom_dpu9_fuxi_host_exercise_rec1_and_ext4(uint32_t rec0_iova, uint32_t rec0_stride,
                                                uint32_t rec1_iova, uint32_t rec1_stride,
                                                bool time_mx, uint32_t dma4_iova);
#endif

#ifdef __cplusplus
}
#endif

#endif /* QCOM_DPU9_FUXI_SCANOUT_H */
