// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8550 DPU 9.0 single-LM CMD-mode multi-layer scanout backend for Xiaomi 13 (fuxi)
// Samsung E6 1080x2400 @ locked 120 Hz.
// Aligned with breezeczz/UniXNU-caihong (fef30ed58e) for SSPP/SmartDMA REC1,
// LM_BLEND stages, CTL_LAYER_EXT4, BORDER_EN/LM_BORDER_COLOR, VIG0 QoS snapshot,
// CSC10 + FP16 CP masks, QSEED4 pixel-center InitPhase + SW_PIX_EXT + half-res UV,
// UBWC data+meta error clearing, and preparing/armed/shown scanout-busy handoff.

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "QcomDpu9FuxiScanout.h"
#include "QcomDsiCmdDma.h"
#include "QcomSamsungE6Panel.h"
#include "QcomDpu9CmdVblank.h"

#include "NativeDpuBackend.h"
#include "dpu/Sm8550Dpu9Catalog.h"
#include "dpu/Sm8550Dpu9Planes.h"
#include "dpu/Sm8550Dpu9Color.h"
#include "dpu/Sm8550Dpu9Sync.h"

#ifndef QCOM_DPU9_FUXI_HOST_TEST
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSharedPtr.h>
#include <mach/mach_time.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#endif

namespace {

constexpr uint8_t  kFuxiMixers              = 1u;
constexpr uint32_t kCtlFlushLm0             = 1u << 6;
constexpr uint32_t kCtlFlushCtl             = 1u << 17; // CTL_FLUSH_MASK_CTL: latches CTL_LAYER_* & CTL_FETCH_PIPE_ACTIVE
constexpr uint32_t kCtlLayerExt4            = QCOM_DPU9_CTL_LAYER_EXT4; // +0x00b8 (DMA4/DMA5)
constexpr uint32_t kCtlBorderEn             = QCOM_DPU9_CTL_BORDER_EN;  // BIT(24)

/* LM_0 blend stages 3..10 (CTL stages 5..12): premultiplied BGRA alpha-over (PadDpuScanout.inc:2168). */
constexpr uint32_t kLmBlendBase             = 0x0020u;
constexpr uint32_t kLmBlendStride           = 0x0018u;
constexpr uint32_t kLmBlendOpOffset         = 0x0000u;
constexpr uint32_t kLmBlendConstAlphaOffset = 0x0004u;
constexpr uint32_t kLmBlendOpPremul         = 0x00000600u;
constexpr uint32_t kLmBlendConstAlphaPremul = 0x00ff0000u;
constexpr unsigned kLmBlendStageFirst       = 3u;  // CTL stage 5 (base layer 0)
constexpr unsigned kLmBlendStageEnd         = 11u; // exclusive (covers stages 3..10 / CTL 5..12)

/* SSPP SmartDMA v2.5 REC1 & Multi-Rect offsets (sde_hw_sspp.c / PadDpuScanout.inc:2709-2718). */
constexpr uint32_t kSsppRec1OutSize         = QCOM_DPU9_SSPP_REC1_OUT_SIZE;    // 0x0160
constexpr uint32_t kSsppRec1OutXy           = QCOM_DPU9_SSPP_REC1_OUT_XY;      // 0x0164
constexpr uint32_t kSsppRec1SrcXy           = QCOM_DPU9_SSPP_REC1_SRC_XY;      // 0x0168
constexpr uint32_t kSsppRec1SrcSize         = QCOM_DPU9_SSPP_REC1_SRC_SIZE;    // 0x016c
constexpr uint32_t kSsppMultirectOp         = QCOM_DPU9_SSPP_MULTIRECT_OP;     // 0x0170
constexpr uint32_t kSsppRec1SrcFormat       = QCOM_DPU9_SSPP_REC1_SRC_FMT;     // 0x0174
constexpr uint32_t kSsppRec1UnpackPat       = QCOM_DPU9_SSPP_REC1_UNPACK_PAT;  // 0x0178
constexpr uint32_t kSsppRec1SrcOpMode       = QCOM_DPU9_SSPP_REC1_SRC_OP_MODE; // 0x017c
constexpr uint32_t kSsppMultirectParallel   = 0x3u; // EN | PARALLEL
constexpr uint32_t kSsppMultirectTimeMx     = 0x7u; // EN | TIME_MX

/* SSPP QoS / LUT / CDP / CLK / auxiliary init offsets (PadDpuScanout.inc:2138-2161). */
constexpr uint32_t kSsppConstColor          = 0x003cu;
constexpr uint32_t kSsppExclRec             = 0x0040u;
constexpr uint32_t kSsppDangerLut           = 0x0060u;
constexpr uint32_t kSsppSafeLut             = 0x0064u;
constexpr uint32_t kSsppQosCtrl             = 0x006cu;
constexpr uint32_t kSsppCreqLut0            = 0x0074u;
constexpr uint32_t kSsppCreqLut1            = 0x0078u;
constexpr uint32_t kSsppUbwcStatsCtrl       = 0x007cu;
constexpr uint32_t kSsppSysCache            = 0x00b4u;
constexpr uint32_t kSsppUbwcMetaErrStatus   = QCOM_DPU9_SSPP_UBWC_META_ERR; // 0x012c
constexpr uint32_t kSsppClkCtrl             = 0x0330u;

/* SSPP CSC10 sub-block offsets (PadDpuVideo.inc:77-90). */
constexpr uint32_t kSsppCsc10PreClampBase   = 0x1a18u;
constexpr uint32_t kSsppCsc10PostClampBase  = 0x1a24u;
constexpr uint32_t kSsppCsc10PreBiasBase    = 0x1a30u;
constexpr uint32_t kSsppCsc10PostBiasBase   = 0x1a3cu;
constexpr uint32_t kSsppVideoUnpackPat      = 0x00000201u;

/* QSEED4 v3.2 offsets (pipe-relative, PadDpuScanout.inc:2646-2664). */
constexpr uint32_t kQseed4PhaseStepX        = 0x0a10u;
constexpr uint32_t kQseed4PhaseStepY        = 0x0a14u;
constexpr uint32_t kQseed4PhaseStepUVX      = 0x0a18u;
constexpr uint32_t kQseed4PhaseStepUVY      = 0x0a1cu;
constexpr uint32_t kQseed4Preload           = 0x0a20u;
constexpr uint32_t kQseed4SrcSizeY          = 0x0a40u;
constexpr uint32_t kQseed4SrcSizeUV         = 0x0a44u;
constexpr uint32_t kQseed4OutSize           = 0x0a48u;
constexpr uint32_t kQseed4InitPhaseX        = 0x0a90u;
constexpr uint32_t kQseed4InitPhaseY        = 0x0a94u;
constexpr uint32_t kQseed4InitPhaseUVX      = 0x0a98u;
constexpr uint32_t kQseed4InitPhaseUVY      = 0x0a9cu;

struct MmioOps {
    void *cookie;
    uint32_t (*rdMdss)(void *cookie, uint32_t off);
    void     (*wrMdss)(void *cookie, uint32_t off, uint32_t val);
    uint32_t (*rdMdp)(void *cookie, uint32_t off);
    void     (*wrMdp)(void *cookie, uint32_t off, uint32_t val);
    uint64_t (*nowAbs)(void *cookie);
    uint32_t (*fdtHbb)(void *cookie);
    void     (*barrier)(void *cookie);
    void     (*vblankSuspend)(void *cookie, bool resetTe);
    void     (*vblankResume)(void *cookie);
    void     (*scanoutReleased)(void *cookie);
    uint64_t (*vblankIrqCount)(void *cookie);
    void    *dsiLockCookie;
    void     (*dsiLock)(void *cookie);
    void     (*dsiUnlock)(void *cookie);
    void     (*sleepMs)(unsigned ms);
    bool     (*ppDone)(void (*done)(void *ctx), void *ctx);  // PINGPONG_0 done interrupt; without it autorefresh stays on
};

#ifndef QCOM_DPU9_FUXI_HOST_TEST
struct MmioRegion {
    OSSharedPtr<IOMemoryMap> map;
    volatile uint8_t *va = nullptr;

    bool mapPhys(uint64_t phys, uint64_t bytes) {
        const uint64_t pageMask = uint64_t(PAGE_SIZE) - 1u;
        const uint64_t offset = phys & pageMask;
        const uint64_t span = (bytes + offset + pageMask) & ~pageMask;
        IODeviceMemory *mem = IODeviceMemory::withRange(phys - offset, span);
        if (!mem) return false;
        map = OSSharedPtr<IOMemoryMap>(mem->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
        mem->release();
        va = map ? reinterpret_cast<volatile uint8_t *>(map->getVirtualAddress() + offset) : nullptr;
        return va != nullptr;
    }

    void unmap() {
        map.reset();
        va = nullptr;
    }

    uint32_t rd32(uint32_t off) const {
        return va ? *reinterpret_cast<const volatile uint32_t *>(va + off) : 0u;
    }

    void wr32(uint32_t off, uint32_t val) const {
        if (va) *reinterpret_cast<volatile uint32_t *>(va + off) = val;
    }
};

struct KernelMmio {
    MmioRegion mdss;
    MmioRegion mdp;

    bool mapAll() {
        return mdss.mapPhys(sm8550_dpu9::kMdssPhysBase, sm8550_dpu9::kMdssRegionSize) &&
               mdp.mapPhys(sm8550_dpu9::kMdpPhysBase, sm8550_dpu9::kMdpRegionSize);
    }

    void unmapAll() {
        mdp.unmap();
        mdss.unmap();
    }
};

KernelMmio gKernelMmio;

uint32_t kRdMdss(void *c, uint32_t off) { return static_cast<KernelMmio *>(c)->mdss.rd32(off); }
void     kWrMdss(void *c, uint32_t off, uint32_t v) { static_cast<KernelMmio *>(c)->mdss.wr32(off, v); }
uint32_t kRdMdp(void *c, uint32_t off) { return static_cast<KernelMmio *>(c)->mdp.rd32(off); }
void     kWrMdp(void *c, uint32_t off, uint32_t v) { static_cast<KernelMmio *>(c)->mdp.wr32(off, v); }
uint64_t kNowAbs(void *) { return mach_absolute_time(); }
void     kBarrier(void *) { __asm__ volatile("dsb sy" ::: "memory"); }
void     kVblankSuspend(void *, bool resetTe) { qcom_dpu9_cmd_vblank_kernel_suspend(resetTe); }
void     kVblankResume(void *) { qcom_dpu9_cmd_vblank_kernel_resume(); }
void     kScanoutReleased(void *) {
    if (&native_dpu_scanout_released) native_dpu_scanout_released();
}
uint64_t kVblankIrqCount(void *) { return qcom_dpu9_cmd_vblank_kernel_irq_count(); }
void     kDsiLock(void *) { qcom_dsi_cmd_lock(); }
void     kDsiUnlock(void *) { qcom_dsi_cmd_unlock(); }
void     kSleepMs(unsigned ms) { IOSleep(ms); }
bool     kPpDone(void (*done)(void *), void *ctx) { return qcom_dpu9_cmd_kernel_pp_done(done, ctx); }

uint32_t kFdtHbb(void *) {
    static const char *const kPaths[] = {
        "/soc@0/display-subsystem@ae00000",
        "/soc/display-subsystem@ae00000",
        "/chosen",
    };
    for (const char *path : kPaths) {
        IORegistryEntry *entry = IORegistryEntry::fromPath(path, gIODTPlane);
        if (!entry) continue;
        OSData *prop = OSDynamicCast(OSData, entry->getProperty("qcom,highest-bank-bit"));
        if (!prop) prop = OSDynamicCast(OSData, entry->getProperty("highest-bank-bit"));
        uint32_t hbb = 0u;
        if (prop && prop->getLength() == 4u) {
            memcpy(&hbb, prop->getBytesNoCopy(), 4u);
            if (hbb < 14u || hbb > 16u) {
                const uint32_t swapped = __builtin_bswap32(hbb);
                if (swapped >= 14u && swapped <= 16u) hbb = swapped;
            }
        }
        entry->release();
        if (hbb >= 14u && hbb <= 16u) return hbb;
    }
    return 0u;
}
#endif

struct Vig0QosSnapshot {
    uint32_t fetchCfg;
    uint32_t dangerLut;
    uint32_t safeLut;
    uint32_t qosCtrl;
    uint32_t creq0;
    uint32_t creq1;
    uint32_t cdpCntl;
    uint32_t clkCtrl;
    uint32_t opModeBase;
};

struct FuxiDpu9State {
    MmioOps io{};
    sm8550_dpu9::PanelTopology topo{QCOM_FUXI_PANEL_WIDTH, QCOM_FUXI_PANEL_HEIGHT, kFuxiMixers};
    sm8550_dpu9::UbwcConfig ubwc{};
    sm8550_dpu9::UbwcErrorCounters ubwcErrors{};
    sm8550_dpu9::ScanoutWaitCoordinator waitCoord{};

    bool started = false;
    bool blanked = false;
    bool hasLayout = false;
    bool ubwcReady = false;
    bool cmdModeNeedStart = true;
    bool txTracked = false;       // autorefresh is off and PINGPONG_0 done reports each frame sent
    bool keepAutorefresh = false;
    volatile uint32_t txState = 0u;
    volatile uint32_t txDeferredMask = 0u;
    volatile uint64_t txStartAbs = 0u;
    uint64_t txTimeoutAbs = 0u;
    bool lmBlendInited = false;
    bool hasAppliedBg = false;
    uint32_t appliedBg = 0u;

    Vig0QosSnapshot vig0Qos{};
    uint32_t initedPipeMask = 0u;
    uint32_t usedPipeMask = 0u;
    uint32_t usedMrMask = 0u;
    uint32_t ubwcPipeMask = 0u;
    uint32_t cscPipeMask = 0u;
    uint32_t cpPipeMask = 0u;

    uint32_t ubwcDecVer = 0u;
    uint32_t ubwcMdss144 = 0u;
    uint32_t ubwcCtrl2 = 0u;
    uint32_t ubwcPred = 0u;
    uint32_t ubwcMetaErrors = 0u;
    uint32_t defaultBgraFmt = 0x237ffu;
    uint32_t defaultBgraPat = 0x03020001u;
    uint32_t pendingFlushMask = 0u;
    uint32_t panelWidth = QCOM_FUXI_PANEL_WIDTH;
    uint32_t panelHeight = QCOM_FUXI_PANEL_HEIGHT;
    uint32_t canvasWidth = QCOM_FUXI_PANEL_WIDTH;
    uint32_t canvasHeight = QCOM_FUXI_PANEL_HEIGHT;

    native_dpu::FetchLayout lastLayout{};
    sm8550_dpu9::rm::Plan lastPlan{};
    native_dpu::SurfaceKey liveKeys[native_dpu::kMaxLayers]{};
    uint32_t liveKeyCount = 0u;
    native_dpu::SurfaceKey stagedKeys[native_dpu::kMaxLayers]{};
    uint32_t stagedKeyCount = 0u;

    /* Scanout-busy 3-stage handoff matching caihong PadDpuVblank.inc:148-162:
     * preparing (before GPU fence) -> armed (after CTL_FLUSH) -> shown (ONLY in pollLatched).
     * Each stage tracks BOTH companion/scanout PA and anchorPa. */
    uint64_t preparingKeys[native_dpu::kMaxLayers]{};
    uint64_t preparingAnchors[native_dpu::kMaxLayers]{};
    uint64_t armedKeys[native_dpu::kMaxLayers]{};
    uint64_t armedAnchors[native_dpu::kMaxLayers]{};
    uint64_t shownKeys[native_dpu::kMaxLayers]{};
    uint64_t shownAnchors[native_dpu::kMaxLayers]{};

    uint32_t presents = 0u;
    uint32_t fastFlips = 0u;
    uint32_t fullPrograms = 0u;
    uint32_t latches = 0u;
    uint32_t ubwcFlips = 0u;
    uint32_t scaledFlips = 0u;
};

FuxiDpu9State gFuxiDpu9;

extern "C" void fuxiSyncUbwcDiag(void);

static void notifyScanoutReleased(FuxiDpu9State &st) {
    (void)st.waitCoord.scanoutReleased();
    if (st.io.scanoutReleased) {
        st.io.scanoutReleased(st.io.cookie);
    }
}

static void clearPreparingKeys(FuxiDpu9State &st) {
    for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) {
        __atomic_store_n(&st.preparingKeys[i], 0ull, __ATOMIC_RELEASE);
        __atomic_store_n(&st.preparingAnchors[i], 0ull, __ATOMIC_RELEASE);
    }
}

static bool clearAllScanoutBusy(FuxiDpu9State &st) {
    bool hadAny = false;
    for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) {
        hadAny |= (__atomic_exchange_n(&st.preparingKeys[i], 0ull, __ATOMIC_ACQ_REL) != 0ull);
        hadAny |= (__atomic_exchange_n(&st.preparingAnchors[i], 0ull, __ATOMIC_ACQ_REL) != 0ull);
        hadAny |= (__atomic_exchange_n(&st.armedKeys[i], 0ull, __ATOMIC_ACQ_REL) != 0ull);
        hadAny |= (__atomic_exchange_n(&st.armedAnchors[i], 0ull, __ATOMIC_ACQ_REL) != 0ull);
        hadAny |= (__atomic_exchange_n(&st.shownKeys[i], 0ull, __ATOMIC_ACQ_REL) != 0ull);
        hadAny |= (__atomic_exchange_n(&st.shownAnchors[i], 0ull, __ATOMIC_ACQ_REL) != 0ull);
        st.waitCoord.setLiveSlot(i, 0u);
    }
    st.liveKeyCount = 0u;
    st.stagedKeyCount = 0u;
    return hadAny;
}

/* Full proportional virtual-canvas (e.g., V57AP 1206x2622) -> physical panel (1080x2400)
 * destination transform for ALL layers (full-screen, sub-rect, status bar, cursor, PIP). */
static void normalizeLayerForPanel(const FuxiDpu9State &st, const native_dpu::LayerDesc &in,
                                   native_dpu::LayerDesc &out) {
    out = in;
    if (!out.active) return;
    if (!st.canvasWidth || !st.canvasHeight || !st.panelWidth || !st.panelHeight) return;
    if (st.canvasWidth == st.panelWidth && st.canvasHeight == st.panelHeight) return;
    if (!out.geom.dw || !out.geom.dh) return;

    const uint64_t cx0 = out.geom.dx;
    const uint64_t cy0 = out.geom.dy;
    const uint64_t cx1 = cx0 + out.geom.dw;
    const uint64_t cy1 = cy0 + out.geom.dh;

    uint64_t px0 = (cx0 * st.panelWidth + st.canvasWidth / 2u) / st.canvasWidth;
    uint64_t py0 = (cy0 * st.panelHeight + st.canvasHeight / 2u) / st.canvasHeight;
    uint64_t px1 = (cx1 * st.panelWidth + st.canvasWidth / 2u) / st.canvasWidth;
    uint64_t py1 = (cy1 * st.panelHeight + st.canvasHeight / 2u) / st.canvasHeight;

    if (px0 >= st.panelWidth) px0 = st.panelWidth - 1u;
    if (py0 >= st.panelHeight) py0 = st.panelHeight - 1u;
    if (px1 > st.panelWidth) px1 = st.panelWidth;
    if (py1 > st.panelHeight) py1 = st.panelHeight;
    if (px1 <= px0) px1 = px0 + 1u;
    if (py1 <= py0) py1 = py0 + 1u;

    out.geom.dx = uint32_t(px0);
    out.geom.dy = uint32_t(py0);
    out.geom.dw = uint32_t(px1 - px0);
    out.geom.dh = uint32_t(py1 - py0);
    if (out.geom.scaled()) {
        out.mrEligible = false;
    }
}

static bool hasAnyActiveLayer(const native_dpu::LayerDesc *layers, uint32_t count) {
    if (!layers) return false;
    for (uint32_t i = 0; i < count && i < native_dpu::kMaxLayers; ++i) {
        if (layers[i].active) return true;
    }
    return false;
}

static bool validateAndPlan(const FuxiDpu9State &st, const native_dpu::LayerDesc *layers,
                            uint32_t count, sm8550_dpu9::rm::Plan &plan) {
    if (!layers || !count || count > native_dpu::kMaxLayers) return false;
    bool active[sm8550_dpu9::kMaxLayers]{};
    sm8550_dpu9::Geometry geom[sm8550_dpu9::kMaxLayers]{};
    sm8550_dpu9::Video video[sm8550_dpu9::kMaxLayers]{};
    sm8550_dpu9::rm::LayerCaps caps[sm8550_dpu9::kMaxLayers]{};

    for (uint32_t i = 0; i < count; ++i) {
        native_dpu::LayerDesc L{};
        normalizeLayerForPanel(st, layers[i], L);
        active[i] = L.active;
        if (!L.active) continue;
        if (!L.iova) return false;

        geom[i] = {L.geom.sx, L.geom.sy, L.geom.sw, L.geom.sh,
                   L.geom.dx, L.geom.dy, L.geom.dw, L.geom.dh};
        video[i] = {L.video.yBase, L.video.uvBase, L.video.yPitch, L.video.uvPitch,
                    L.video.bytes, L.video.matrix, L.video.tenBit, L.video.fullRange, L.video.transfer};

        if (L.video.enabled()) {
            if (L.ubwc.active || !sm8550_dpu9::isVideoFourcc(L.format)) return false;
            qcom_dpu9_qseed4_plan_t qplan{};
            if (!qcom_dpu9_plan_qseed4_ex(L.geom.sw, L.geom.sh, L.geom.dw, L.geom.dh,
                                          true, L.video.tenBit, &qplan))
                return false;
        } else {
            sm8550_dpu9::PixelFormat pf{};
            if (!sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf))
                return false;
            if (L.ubwc.active) {
                if (!st.ubwcReady) return false;
                if (!sm8550_dpu9::ubwcCovers(L.ubwc.totalBytes, L.ubwc.pixelOffset, L.ubwc.pixelPitch,
                                             L.ubwc.flagPitch, uint64_t(L.geom.sx) + L.geom.sw,
                                             uint64_t(L.geom.sy) + L.geom.sh))
                    return false;
            } else {
                const uint64_t reqRowBytes = (uint64_t(L.geom.sx) + L.geom.sw) * pf.bpp;
                if (!L.stride || reqRowBytes > L.stride) return false;
            }
            if (geom[i].scaled()) {
                qcom_dpu9_qseed4_plan_t qplan{};
                if (!qcom_dpu9_plan_qseed4_ex(L.geom.sw, L.geom.sh, L.geom.dw, L.geom.dh,
                                              false, pf.is10Bit || pf.isFp16, &qplan))
                    return false;
            }
        }
        const bool isRgbSingle = !L.video.enabled() && L.format != native_dpu::kFmtRgba16f &&
                                 !L.ubwc.active && L.transfer == 0u;
        caps[i] = {L.mrEligible && isRgbSingle && !geom[i].scaled()};
    }

    return sm8550_dpu9::rm::allocate(st.topo, active, geom, video, caps, true, true, plan);
}

static void initPipeFromVig0Qos(FuxiDpu9State &st, unsigned pipe) {
    if (pipe >= sm8550_dpu9::kPipeCount) return;
    const uint32_t pBit = 1u << pipe;
    if (st.initedPipeMask & pBit) return;
    const uint32_t base = sm8550_dpu9::ssppBase(pipe);
    const uint32_t fetchCfg = st.vig0Qos.fetchCfg ? st.vig0Qos.fetchCfg : QCOM_DPU9_SSPP_FETCH_CFG_RESET;
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, 0u);
    st.io.wrMdp(st.io.cookie, base + kSsppConstColor, 0u);
    st.io.wrMdp(st.io.cookie, base + kSsppExclRec, 0u);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl, 0u);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig, fetchCfg);
    if (st.vig0Qos.dangerLut) st.io.wrMdp(st.io.cookie, base + kSsppDangerLut, st.vig0Qos.dangerLut);
    if (st.vig0Qos.safeLut)   st.io.wrMdp(st.io.cookie, base + kSsppSafeLut, st.vig0Qos.safeLut);
    if (st.vig0Qos.qosCtrl)   st.io.wrMdp(st.io.cookie, base + kSsppQosCtrl, st.vig0Qos.qosCtrl);
    if (st.vig0Qos.creq0)     st.io.wrMdp(st.io.cookie, base + kSsppCreqLut0, st.vig0Qos.creq0);
    if (st.vig0Qos.creq1)     st.io.wrMdp(st.io.cookie, base + kSsppCreqLut1, st.vig0Qos.creq1);
    st.io.wrMdp(st.io.cookie, base + kSsppSysCache, 0u);
    if (st.vig0Qos.cdpCntl)   st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCdpCntl, st.vig0Qos.cdpCntl);
    st.io.wrMdp(st.io.cookie, base + kSsppMultirectOp, 0u);
    if (st.vig0Qos.clkCtrl)   st.io.wrMdp(st.io.cookie, base + kSsppClkCtrl, st.vig0Qos.clkCtrl);
    st.initedPipeMask |= pBit;
}

static void initLm0BlendStages(FuxiDpu9State &st) {
    if (st.lmBlendInited) return;
    const uint32_t lm0 = sm8550_dpu9::lmBase(0u);
    for (unsigned stage = kLmBlendStageFirst; stage < kLmBlendStageEnd; ++stage) {
        const uint32_t bo = lm0 + kLmBlendBase + stage * kLmBlendStride;
        st.io.wrMdp(st.io.cookie, bo + kLmBlendConstAlphaOffset, kLmBlendConstAlphaPremul);
        st.io.wrMdp(st.io.cookie, bo + kLmBlendOpOffset, kLmBlendOpPremul);
    }
    st.lmBlendInited = true;
}

static bool applyBorderColor(FuxiDpu9State &st, uint32_t bgArgb, bool force) {
    if (!force && st.hasAppliedBg && bgArgb == st.appliedBg) {
        return false;
    }
    uint32_t c0 = 0u, c1 = 0u;
    sm8550_dpu9::packBorderColor(bgArgb, c0, c1);
    const uint32_t lm0 = sm8550_dpu9::lmBase(0u);
    st.io.wrMdp(st.io.cookie, lm0 + sm8550_dpu9::kLmBorderColor0, c0);
    st.io.wrMdp(st.io.cookie, lm0 + sm8550_dpu9::kLmBorderColor1, c1);
    st.appliedBg = bgArgb;
    st.hasAppliedBg = true;
    return true;
}

/* Observe and W1C BOTH UBWC data error (0x138) and meta error (0x12c) (PadDpuScanout.inc:2294-2306). */
static void observeAndClearPipeUbwcErrors(FuxiDpu9State &st, unsigned pipe, bool wasUbwc) {
    const uint32_t base = sm8550_dpu9::ssppBase(pipe);
    if (wasUbwc) {
        const uint32_t data = st.io.rdMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcErrorStatus);
        const uint32_t meta = st.io.rdMdp(st.io.cookie, base + kSsppUbwcMetaErrStatus);
        if (data) st.ubwcErrors.observe(pipe, data);
        if (meta) {
            st.ubwcErrors.observe(pipe, meta);
            ++st.ubwcMetaErrors;
            st.io.wrMdp(st.io.cookie, base + kSsppUbwcMetaErrStatus, QCOM_DPU9_SSPP_UBWC_ERR_CLEAR);
        }
    }
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcErrorStatus, QCOM_DPU9_SSPP_UBWC_ERR_CLEAR);
}

static void resetPipeUbwcState(FuxiDpu9State &st, unsigned pipe) {
    const uint32_t pBit = 1u << pipe;
    if (!(st.ubwcPipeMask & pBit)) return;
    const uint32_t base = sm8550_dpu9::ssppBase(pipe);
    const uint32_t fetchCfg = st.vig0Qos.fetchCfg ? st.vig0Qos.fetchCfg : QCOM_DPU9_SSPP_FETCH_CFG_RESET;
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, 0u);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, 0u);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl, 0u);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig, fetchCfg);
    observeAndClearPipeUbwcErrors(st, pipe, true);
    st.ubwcPipeMask &= ~pBit;
}

static void programPipeAddresses(FuxiDpu9State &st, const sm8550_dpu9::rm::Assign &a,
                                 const native_dpu::LayerDesc &L, bool pipeHasMr) {
    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    if (a.rect == 1u) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, L.iova);
    } else if (L.video.enabled()) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.video.yBase);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, L.iova + L.video.uvBase);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
    } else if (L.ubwc.active) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.ubwc.pixelOffset);
        if (!pipeHasMr) st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, L.iova);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
    } else {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova);
        if (!pipeHasMr) st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
    }
}

static void writeSwPixExtFull(FuxiDpu9State &st, uint32_t base,
                              uint32_t peLr, uint32_t peTb, uint32_t reqSize,
                              uint32_t c1PeLr, uint32_t c1ReqSize) {
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C0_LR, peLr);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C0_TB, peTb);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C0_RQ, reqSize);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C1_LR, c1PeLr);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C1_TB, peTb);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C1_RQ, c1ReqSize);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C3_LR, peLr);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C3_TB, peTb);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C3_RQ, reqSize);
}

static void programPipeRec0(FuxiDpu9State &st, const sm8550_dpu9::rm::Assign &a,
                            const native_dpu::LayerDesc &rawL, bool pipeHasMr) {
    native_dpu::LayerDesc L{};
    normalizeLayerForPanel(st, rawL, L);

    initPipeFromVig0Qos(st, a.pipe);

    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    const uint32_t pBit = 1u << a.pipe;
    const bool isVig = sm8550_dpu9::rm::isVig(a.pipe);
    const uint32_t outW = uint32_t(a.ox1 - a.ox0);
    const uint32_t outH = uint32_t(a.oy1 - a.oy0);
    const uint32_t srcW = L.geom.sw;
    const uint32_t srcH = L.geom.sh;
    const uint32_t srcPacked = (srcH << 16) | srcW;
    const uint32_t imgPacked = ((L.geom.sy + srcH) << 16) | (L.geom.sx + srcW);
    const uint32_t dstPacked = (outH << 16) | outW;
    const bool yuv = L.video.enabled();
    const bool scaled = L.geom.scaled() || yuv;

    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcSize,    srcPacked);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcImgSize, imgPacked);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcXy,      (L.geom.sy << 16) | L.geom.sx);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppOutSize,    dstPacked);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppOutXy,      (uint32_t(a.oy0) << 16) | uint32_t(a.ox0));

    const uint32_t baseOp = (isVig ? st.vig0Qos.opModeBase : 0u) | QCOM_DPU9_SSPP_OP_PE_OVERRIDE;
    uint32_t opMode = baseOp;
    bool isDx = false;

    if (yuv) {
        if (st.ubwcPipeMask & pBit) {
            resetPipeUbwcState(st, a.pipe);
        }
        const sm8550_dpu9::Video v{L.video.yBase, L.video.uvBase, L.video.yPitch, L.video.uvPitch,
                                   L.video.bytes, L.video.matrix, L.video.tenBit, L.video.fullRange, L.video.transfer};
        isDx = v.ten;
        const uint32_t activeFmt = sm8550_dpu9::encodeVideoSrcFormat(v);
        const uint32_t fetchCfg = st.vig0Qos.fetchCfg ? st.vig0Qos.fetchCfg : QCOM_DPU9_SSPP_FETCH_CFG_RESET;
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, (v.uvPitch << 16) | (v.yPitch & 0xffffu));
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, activeFmt);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, kSsppVideoUnpackPat);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig, fetchCfg);

        /* Complete CSC10 programming (PadDpuVideo.inc:77-90): coeff, preClamp, postClamp, preBias, postBias, opMode. */
        const auto csc = sm8550_dpu9::encodeCsc10Regs(v);
        for (unsigned j = 0; j < 5u; ++j)
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10CoeffBase + j * 4u, csc.coeff[j]);
        for (unsigned j = 0; j < 3u; ++j) {
            st.io.wrMdp(st.io.cookie, base + kSsppCsc10PreClampBase + j * 4u, csc.preClamp[j]);
            st.io.wrMdp(st.io.cookie, base + kSsppCsc10PostClampBase + j * 4u, csc.postClamp[j]);
            st.io.wrMdp(st.io.cookie, base + kSsppCsc10PreBiasBase + j * 4u, csc.preBias[j]);
            st.io.wrMdp(st.io.cookie, base + kSsppCsc10PostBiasBase + j * 4u, csc.postBias[j]);
        }
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10Offset, csc.opMode);
        st.cscPipeMask |= pBit;

        /* SM8550 DPU 9.0 has FP16 at +0x200 (no +0x700 UCSC): clear FP16 when switching to YUV. */
        if (st.cpPipeMask & pBit) {
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFp16Rec0Offset, 0u);
            st.cpPipeMask &= ~pBit;
        }
    } else {
        if (isVig && (st.cscPipeMask & pBit)) {
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10Offset, 0u);
            st.cscPipeMask &= ~pBit;
        }
        sm8550_dpu9::PixelFormat pf{};
        (void)sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf);
        isDx = pf.is10Bit || pf.isFp16;

        if (L.ubwc.active) {
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, L.ubwc.pixelPitch);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, L.ubwc.flagPitch);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat,
                        pf.srcFormat | QCOM_DPU9_SSPP_UBWC_FETCH_MODE);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat,
                        QCOM_DPU9_SSPP_UBWC_UNPACK_WZYX);
            const bool scaledUbwcStats = isVig && scaled;
            if (scaledUbwcStats) {
                st.io.wrMdp(st.io.cookie, base + kSsppUbwcStatsCtrl, 0u);
            }
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl,
                        QCOM_DPU9_SSPP_UBWC_STATIC_RGB4 | (scaledUbwcStats ? (1u << 24) : 0u));
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig,
                        qcom_dpu9_encode_sspp_fetch_config(st.ubwc.highestBankBit));
            opMode |= QCOM_DPU9_SSPP_OP_BWC_EN;
            const bool wasUbwc = (st.ubwcPipeMask & pBit) != 0u;
            st.ubwcPipeMask |= pBit;
            observeAndClearPipeUbwcErrors(st, a.pipe, wasUbwc);
            if (st.cpPipeMask & pBit) {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFp16Rec0Offset, 0u);
                st.cpPipeMask &= ~pBit;
            }
        } else {
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, pf.srcFormat);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, pf.unpackPattern);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, L.stride & 0xffffu);
            if (st.ubwcPipeMask & pBit) {
                resetPipeUbwcState(st, a.pipe);
            }
            const auto srcTr = static_cast<sm8550_dpu9::Transfer>(L.transfer);
            const uint32_t fpOp = pf.isFp16 ? sm8550_dpu9::fp16OpMode(srcTr, sm8550_dpu9::Transfer::Sdr) : 0u;
            if (fpOp || (st.cpPipeMask & pBit)) {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFp16Rec0Offset, fpOp);
                if (fpOp) st.cpPipeMask |= pBit;
                else st.cpPipeMask &= ~pBit;
            }
        }
    }

    /* Program SW_PIX_EXT (required with PE_OVERRIDE on every active pipe) and VIG QSEED4. */
    if (isVig) {
        qcom_dpu9_qseed4_plan_t qplan{};
        if (qcom_dpu9_plan_qseed4_ex(srcW, srcH, outW, outH, yuv, isDx, &qplan) && qplan.enabled) {
            const uint32_t reqSize = (qplan.req_h << 16) | qplan.req_w;
            const uint32_t uvReqSize = (qplan.uv_req_h << 16) | qplan.uv_req_w;
            writeSwPixExtFull(st, base, qplan.pe_lr, qplan.pe_tb, reqSize,
                              yuv ? qplan.uv_pe_lr : qplan.pe_lr,
                              yuv ? uvReqSize : reqSize);
            st.io.wrMdp(st.io.cookie, base + kQseed4InitPhaseX,   qplan.init_phase_x);
            st.io.wrMdp(st.io.cookie, base + kQseed4InitPhaseY,   qplan.init_phase_y);
            st.io.wrMdp(st.io.cookie, base + kQseed4InitPhaseUVX, qplan.uv_init_phase_x);
            st.io.wrMdp(st.io.cookie, base + kQseed4InitPhaseUVY, qplan.uv_init_phase_y);
            st.io.wrMdp(st.io.cookie, base + kQseed4PhaseStepX,   qplan.phase_step_x);
            st.io.wrMdp(st.io.cookie, base + kQseed4PhaseStepY,   qplan.phase_step_y);
            st.io.wrMdp(st.io.cookie, base + kQseed4PhaseStepUVX, qplan.uv_phase_step_x);
            st.io.wrMdp(st.io.cookie, base + kQseed4PhaseStepUVY, qplan.uv_phase_step_y);
            st.io.wrMdp(st.io.cookie, base + kQseed4Preload,      qplan.preload);
            st.io.wrMdp(st.io.cookie, base + kQseed4SrcSizeY,     reqSize);
            st.io.wrMdp(st.io.cookie, base + kQseed4SrcSizeUV,    yuv ? uvReqSize : reqSize);
            st.io.wrMdp(st.io.cookie, base + kQseed4OutSize,      dstPacked);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4OpMode, qplan.qseed_op_mode);
            ++st.scaledFlips;
        } else {
            writeSwPixExtFull(st, base, 0u, 0u, srcPacked, 0u, srcPacked);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4OpMode, 0u);
        }
    } else {
        writeSwPixExtFull(st, base, 0u, 0u, srcPacked, 0u, srcPacked);
    }

    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcOpMode, opMode);
    if (!pipeHasMr) {
        st.io.wrMdp(st.io.cookie, base + kSsppMultirectOp, 0u);
    }
    programPipeAddresses(st, a, L, pipeHasMr);
}

/* SmartDMA v2.5 REC1 programming (PadDpuScanout.inc:2696-2720).
 * MUST run after ALL REC0 items so YSTRIDE0[15:0] is already programmed. */
static void programPipeRec1(FuxiDpu9State &st, const sm8550_dpu9::rm::Assign &a,
                            const native_dpu::LayerDesc &rawL) {
    native_dpu::LayerDesc L{};
    normalizeLayerForPanel(st, rawL, L);

    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    const uint32_t outW = uint32_t(a.ox1 - a.ox0);
    const uint32_t outH = uint32_t(a.oy1 - a.oy0);
    const uint32_t sz = (outH << 16) | outW;

    sm8550_dpu9::PixelFormat pf{};
    (void)sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf);

    st.io.wrMdp(st.io.cookie, base + kSsppRec1OutSize,   sz);
    st.io.wrMdp(st.io.cookie, base + kSsppRec1OutXy,     (uint32_t(a.oy0) << 16) | uint32_t(a.ox0));
    st.io.wrMdp(st.io.cookie, base + kSsppRec1SrcSize,   sz);
    st.io.wrMdp(st.io.cookie, base + kSsppRec1SrcXy,     (L.geom.sy << 16) | L.geom.sx);
    st.io.wrMdp(st.io.cookie, base + kSsppRec1SrcFormat, pf.srcFormat);
    st.io.wrMdp(st.io.cookie, base + kSsppRec1UnpackPat, pf.unpackPattern);
    st.io.wrMdp(st.io.cookie, base + kSsppRec1SrcOpMode, QCOM_DPU9_SSPP_OP_PE_OVERRIDE);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, L.iova);
    const uint32_t curYstride0 = st.io.rdMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0);
    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0,
                (curYstride0 & 0xffffu) | ((L.stride & 0xffffu) << 16));
    const uint32_t mrCtl = (a.mrMode == sm8550_dpu9::rm::kTimeMx) ? kSsppMultirectTimeMx : kSsppMultirectParallel;
    st.io.wrMdp(st.io.cookie, base + kSsppMultirectOp, mrCtl);
}

/* Command mode sends one frame per CTL_START (Linux dpu_encoder_phys_cmd.c): a kickoff waits until PINGPONG_0 has sent the frame before
 * it. The wait ends in the interrupt, which leaves the whole gap before the next tearing-effect pulse for the start. */
enum : uint32_t { kTxIdle = 0u, kTxBusy = 1u, kTxBusyNext = 2u };
constexpr uint32_t kKickoffTimeoutMs = 84u;  // KICKOFF_TIMEOUT_MS

static void startTx(FuxiDpu9State &st) {
    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    const uint32_t mask = __atomic_exchange_n(&st.txDeferredMask, 0u, __ATOMIC_ACQ_REL);
    if (st.io.nowAbs) __atomic_store_n(&st.txStartAbs, st.io.nowAbs(st.io.cookie), __ATOMIC_RELAXED);
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlFlush, mask);
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlStart, 1u);
    st.io.barrier(st.io.cookie);
    native_dpu9_tx[0] = native_dpu9_tx[0] + 1u;
}

static void txDone(void *ctx) {
    auto &st = *static_cast<FuxiDpu9State *>(ctx);
    native_dpu9_tx[1] = native_dpu9_tx[1] + 1u;
    uint32_t s = kTxBusy;
    if (__atomic_compare_exchange_n(&st.txState, &s, kTxIdle, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) || s != kTxBusyNext) return;
    startTx(st);
    __atomic_store_n(&st.txState, kTxBusy, __ATOMIC_RELEASE);
}

/* dpu_hw_intf_disable_autorefresh: the external TE off, autorefresh off, wait for the frame on its way, the TE on again. */
static void disableAutorefresh(FuxiDpu9State &st) {
    constexpr uint32_t tear = QCOM_DPU9_INTF1_BASE;
    const uint32_t cfg = st.io.rdMdp(st.io.cookie, tear + QCOM_DPU9_INTF_TEAR_AUTOREFRESH);
    if (!(cfg >> 31)) return;
    const uint32_t te = st.io.rdMdp(st.io.cookie, tear + QCOM_DPU9_INTF_TEAR_SYNC_CFG);
    st.io.wrMdp(st.io.cookie, tear + QCOM_DPU9_INTF_TEAR_SYNC_CFG, te & ~QCOM_DPU9_TE_VSYNC_IN_EN);
    st.io.wrMdp(st.io.cookie, tear + QCOM_DPU9_INTF_TEAR_AUTOREFRESH, cfg & ~(1u << 31));
    uint32_t line = 0u;
    for (uint32_t ms = 0; ms <= kKickoffTimeoutMs; ms += 2u) {
        if (st.io.sleepMs) st.io.sleepMs(2u);
        line = st.io.rdMdp(st.io.cookie, tear + QCOM_DPU9_INTF_TEAR_LINE_COUNT) & QCOM_DPU9_TEAR_LINE_COUNT_MASK;
        if (!line || line >= st.panelHeight) break;
    }
    st.io.wrMdp(st.io.cookie, tear + QCOM_DPU9_INTF_TEAR_SYNC_CFG, te | QCOM_DPU9_TE_VSYNC_IN_EN);
}

static void trackTx(FuxiDpu9State &st) {
    if (st.txTracked || st.keepAutorefresh || !st.io.ppDone || !st.io.ppDone(txDone, &st)) return;
    disableAutorefresh(st);
    st.cmdModeNeedStart = true;
    st.txTracked = true;
    native_dpu9_tx[4] = 1u;
}

static bool ctl0FlushPending(void *cookie) {
    auto *st = static_cast<const FuxiDpu9State *>(cookie ? cookie : &gFuxiDpu9);
    if (!st || !__atomic_load_n(&st->started, __ATOMIC_ACQUIRE) || !st->io.rdMdp) {
        return false;
    }
    if (__atomic_load_n(&st->txState, __ATOMIC_ACQUIRE) == kTxBusyNext) {
        return true;
    }
    if (__atomic_load_n(&st->blanked, __ATOMIC_ACQUIRE) && !st->txTracked) {
        return false;
    }
    const uint32_t mask = __atomic_load_n(&st->pendingFlushMask, __ATOMIC_ACQUIRE);
    if (!mask) {
        return false;
    }
    const uint32_t pending = st->io.rdMdp(st->io.cookie, sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush);
    return (pending & mask) != 0u;
}

static void kickoffCtl0(FuxiDpu9State &st, uint32_t flushMask) {
    if (st.io.dsiLock) st.io.dsiLock(st.io.dsiLockCookie);
    trackTx(st);
    if (st.txTracked) {
        __atomic_store_n(&st.pendingFlushMask, flushMask | __atomic_fetch_or(&st.txDeferredMask, flushMask, __ATOMIC_ACQ_REL),
                         __ATOMIC_RELEASE);
        if (__atomic_load_n(&st.txState, __ATOMIC_ACQUIRE) != kTxIdle && st.txTimeoutAbs && st.io.nowAbs &&
            st.io.nowAbs(st.io.cookie) - __atomic_load_n(&st.txStartAbs, __ATOMIC_RELAXED) > st.txTimeoutAbs) {
            native_dpu9_tx[3] = native_dpu9_tx[3] + 1u;
            __atomic_store_n(&st.txState, kTxIdle, __ATOMIC_RELEASE);
        }
        uint32_t s = kTxBusy;
        if (__atomic_compare_exchange_n(&st.txState, &s, kTxBusyNext, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            native_dpu9_tx[2] = native_dpu9_tx[2] + 1u;
        } else if (s == kTxIdle) {
            __atomic_store_n(&st.txState, kTxBusy, __ATOMIC_RELEASE);
            startTx(st);
        }
        if (st.io.dsiUnlock) st.io.dsiUnlock(st.io.dsiLockCookie);
        return;
    }
    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlFlush, flushMask);
    st.io.barrier(st.io.cookie);
    if (st.cmdModeNeedStart) {
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlStart, 1u);
        st.io.barrier(st.io.cookie);
    }
    __atomic_store_n(&st.pendingFlushMask, flushMask, __ATOMIC_RELEASE);
    if (st.io.dsiUnlock) st.io.dsiUnlock(st.io.dsiLockCookie);
}

static void cleanupRemovedPipes(FuxiDpu9State &st, uint32_t newPipeMask, uint32_t newMrMask,
                                uint32_t &extraFlushMask) {
    for (unsigned pi = 0; pi < sm8550_dpu9::kPipeCount; ++pi) {
        const uint32_t bit = 1u << pi;
        if ((st.usedMrMask & bit) && !(newMrMask & bit)) {
            st.io.wrMdp(st.io.cookie, sm8550_dpu9::ssppBase(pi) + kSsppMultirectOp, 0u);
            extraFlushMask |= sm8550_dpu9::rm::ctlFlushBit(pi);
        }
        if ((st.usedPipeMask & bit) && !(newPipeMask & bit)) {
            const uint32_t base = sm8550_dpu9::ssppBase(pi);
            if (sm8550_dpu9::rm::isVig(pi)) {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4OpMode, 0u);
                if (st.cscPipeMask & bit) {
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10Offset, 0u);
                    st.cscPipeMask &= ~bit;
                }
            }
            if (st.cpPipeMask & bit) {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFp16Rec0Offset, 0u);
                st.cpPipeMask &= ~bit;
            }
            if (st.ubwcPipeMask & bit) {
                resetPipeUbwcState(st, pi);
            }
            extraFlushMask |= sm8550_dpu9::rm::ctlFlushBit(pi);
        }
    }
}

static void programCtl0SingleLm(FuxiDpu9State &st, const sm8550_dpu9::rm::Plan &plan,
                                bool blank, uint32_t bgArgb, uint32_t extraFlushMask) {
    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    uint32_t fetchActive = 0u;
    uint32_t flushMask = kCtlFlushCtl | kCtlFlushLm0 | extraFlushMask;
    uint32_t ext[5] = {};
    ext[0] = kCtlBorderEn; // Always enable LM_0 border layer (PadDpuScanout.inc:2491)

    if (!blank) {
        (void)applyBorderColor(st, bgArgb, false);
        for (unsigned i = 0; i < plan.count; ++i) {
            const auto &a = plan.items[i];
            if (a.slice != 0u) continue;
            sm8550_dpu9::rm::encodeStage(a.pipe, a.rect, a.stage, ext);
            fetchActive |= sm8550_dpu9::rm::fetchActiveBit(a.pipe);
            flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
        }
    } else {
        (void)applyBorderColor(st, bgArgb, true);
    }

    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayer0,    ext[0]);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt0, ext[1]);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt1, ext[2]);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt2, ext[3]);
    st.io.wrMdp(st.io.cookie, ctl + kCtlLayerExt4,              ext[4]);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlFetchPipeActive, fetchActive);
    kickoffCtl0(st, flushMask);
}

static bool fuxiDpu9Start(void *ctx, uint32_t width, uint32_t height, uint32_t hz) {
    (void)hz; /* Always locked to 120 Hz; never honor 60 Hz or VRR requests. */
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st) return false;

    st->panelWidth = QCOM_FUXI_PANEL_WIDTH;
    st->panelHeight = QCOM_FUXI_PANEL_HEIGHT;
    st->canvasWidth = width ? width : QCOM_FUXI_PANEL_WIDTH;
    st->canvasHeight = height ? height : QCOM_FUXI_PANEL_HEIGHT;
    st->topo = {st->panelWidth, st->panelHeight, kFuxiMixers};
    if (!st->topo.valid()) return false;

#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (!st->io.rdMdp) {
        if (!gKernelMmio.mapAll()) return false;
        st->io = {&gKernelMmio, kRdMdss, kWrMdss, kRdMdp, kWrMdp, kNowAbs, kFdtHbb, kBarrier,
                  kVblankSuspend, kVblankResume, kScanoutReleased, kVblankIrqCount,
                  nullptr, kDsiLock, kDsiUnlock, kSleepMs, kPpDone};
        nanoseconds_to_absolutetime(kKickoffTimeoutMs * 1000000ull, &st->txTimeoutAbs);
        unsigned keep = 0u;
        PE_parse_boot_argn("dpu-autorefresh", &keep, sizeof(keep));
        st->keepAutorefresh = keep != 0u;
    }
#else
    if (!st->io.rdMdp) return false;
#endif

    /* The boot loader leaves autorefresh on for its splash; the first kickoff turns it off (trackTx). */
    const uint32_t autoRef = st->io.rdMdp(st->io.cookie, QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_AUTOREFRESH);
    st->cmdModeNeedStart = ((autoRef >> 31) == 0u);

    /* Configure global MDSS UBWC 4.0/4.2 decoder (0x40000002) with readback verification. */
    const uint32_t decVer = st->io.rdMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_DEC_HW_VER);
    const uint32_t fdtHbb = st->io.fdtHbb ? st->io.fdtHbb(st->io.cookie) : 0u;
    const uint32_t hbb = (fdtHbb >= 14u && fdtHbb <= 16u) ? fdtHbb : QCOM_DPU9_UBWC_DEFAULT_HBB;
    st->ubwc = {QCOM_DPU9_UBWC_VERSION_4_2, hbb, QCOM_DPU9_UBWC_DEFAULT_SWIZZLE, 1u, 1u, sm8550_dpu9::kUbwcMinAccLength};
    st->ubwcErrors.reset();
    st->ubwcReady = false;
    st->ubwcPipeMask = 0u;
    st->cscPipeMask = 0u;
    st->cpPipeMask = 0u;
    st->usedPipeMask = 1u << 0; // UEFI boot scans on VIG0
    st->usedMrMask = 0u;
    st->initedPipeMask = 1u << 0;
    st->lmBlendInited = false;
    st->hasAppliedBg = false;
    st->appliedBg = 0u;
    st->ubwcMetaErrors = 0u;
    st->ubwcDecVer = decVer;
    st->ubwcMdss144 = st->io.rdMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_STATIC);
    st->ubwcCtrl2 = st->io.rdMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_CTRL_2);
    st->ubwcPred = st->io.rdMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_PRED_MODE);

    if ((decVer >> 24) == 0x40u) {
        const uint32_t bootRegs[3] = {st->ubwcMdss144, st->ubwcCtrl2, st->ubwcPred};
        const uint32_t targetRegs[3] = {
            qcom_dpu9_encode_mdss_ubwc_static(st->ubwc.swizzle, hbb, true, true),
            qcom_dpu9_ubwc_ctrl2_tag(decVer),
            1u,
        };
        if (bootRegs[0] == targetRegs[0] && bootRegs[1] == targetRegs[1] && bootRegs[2] == targetRegs[2]) {
            st->ubwcReady = true;
        } else {
            st->io.wrMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_STATIC, targetRegs[0]);
            st->io.wrMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_CTRL_2, targetRegs[1]);
            st->io.wrMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_PRED_MODE, targetRegs[2]);
            st->io.barrier(st->io.cookie);
            const uint32_t rb0 = st->io.rdMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_STATIC);
            const uint32_t rb1 = st->io.rdMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_CTRL_2);
            const uint32_t rb2 = st->io.rdMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_PRED_MODE);
            if (rb0 == targetRegs[0] && rb1 == targetRegs[1] && rb2 == targetRegs[2]) {
                st->ubwcMdss144 = rb0;
                st->ubwcCtrl2 = rb1;
                st->ubwcPred = rb2;
                st->ubwcReady = true;
            } else {
                st->io.wrMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_STATIC, bootRegs[0]);
                st->io.wrMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_CTRL_2, bootRegs[1]);
                st->io.wrMdss(st->io.cookie, QCOM_DPU9_MDSS_UBWC_PRED_MODE, bootRegs[2]);
                st->io.barrier(st->io.cookie);
            }
        }
    }

    /* Snapshot live UEFI VIG0 format and QoS/LUT/CDP/CLK once for initializing VIG1..3 and DMA0..5. */
    const uint32_t vig0 = sm8550_dpu9::vigBase(0u);
    const uint32_t liveFmt = st->io.rdMdp(st->io.cookie, vig0 + sm8550_dpu9::kSsppSrcFormat) & ~(3u << 30);
    const uint32_t livePat = st->io.rdMdp(st->io.cookie, vig0 + sm8550_dpu9::kSsppSrcUnpackPat);
    if (liveFmt) st->defaultBgraFmt = liveFmt;
    if (livePat) st->defaultBgraPat = livePat;

    st->vig0Qos.fetchCfg   = st->io.rdMdp(st->io.cookie, vig0 + sm8550_dpu9::kSsppFetchConfig);
    st->vig0Qos.dangerLut  = st->io.rdMdp(st->io.cookie, vig0 + kSsppDangerLut);
    st->vig0Qos.safeLut    = st->io.rdMdp(st->io.cookie, vig0 + kSsppSafeLut);
    st->vig0Qos.qosCtrl    = st->io.rdMdp(st->io.cookie, vig0 + kSsppQosCtrl);
    st->vig0Qos.creq0      = st->io.rdMdp(st->io.cookie, vig0 + kSsppCreqLut0);
    st->vig0Qos.creq1      = st->io.rdMdp(st->io.cookie, vig0 + kSsppCreqLut1);
    st->vig0Qos.cdpCntl    = st->io.rdMdp(st->io.cookie, vig0 + sm8550_dpu9::kSsppCdpCntl);
    st->vig0Qos.clkCtrl    = st->io.rdMdp(st->io.cookie, vig0 + kSsppClkCtrl);
    st->vig0Qos.opModeBase = st->io.rdMdp(st->io.cookie, vig0 + sm8550_dpu9::kSsppSrcOpMode) &
                             ~(QCOM_DPU9_SSPP_OP_BWC_EN | QCOM_DPU9_SSPP_OP_PE_OVERRIDE);

#ifndef QCOM_DPU9_FUXI_HOST_TEST
    /* Use unified kernel panel singleton shared with QcomDsiBacklight. */
    if (qcom_samsung_e6_panel_t *panel = qcom_e6_kernel_panel()) {
        (void)qcom_e6_lock_120hz(panel);
    }
#endif

    if (st->io.dsiLock) st->io.dsiLock(st->io.dsiLockCookie);
    __atomic_store_n(&st->started, true, __ATOMIC_RELEASE);
    __atomic_store_n(&st->blanked, false, __ATOMIC_RELEASE);
    st->hasLayout = false;
    __atomic_store_n(&st->pendingFlushMask, 0u, __ATOMIC_RELEASE);
    if (st->io.dsiUnlock) st->io.dsiUnlock(st->io.dsiLockCookie);
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (qcom_dsi_cmd_dma_t *dma = qcom_dsi0_kernel_dma()) {
        qcom_dsi_cmd_dma_set_busy_hook(dma, ctl0FlushPending, st);
    }
#endif
    fuxiSyncUbwcDiag();
    return true;
}

static void fuxiDpu9Stop(void *ctx) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st) return;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (qcom_dsi_cmd_dma_t *dma = qcom_dsi0_kernel_dma()) {
        qcom_dsi_cmd_dma_set_busy_hook(dma, nullptr, nullptr);
    }
#endif
    auto unlockFn = st->io.dsiUnlock;
    void *unlockCookie = st->io.dsiLockCookie;
    if (st->io.dsiLock) st->io.dsiLock(st->io.dsiLockCookie);
    if (st->txTracked) {
        (void)st->io.ppDone(nullptr, nullptr);
        st->txTracked = false;
        __atomic_store_n(&st->txState, kTxIdle, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&st->started, false, __ATOMIC_RELEASE);
    __atomic_store_n(&st->blanked, false, __ATOMIC_RELEASE);
    st->hasLayout = false;
    st->ubwcReady = false;
    st->lmBlendInited = false;
    st->hasAppliedBg = false;
    st->ubwcPipeMask = 0u;
    st->cscPipeMask = 0u;
    st->cpPipeMask = 0u;
    st->usedPipeMask = 0u;
    st->usedMrMask = 0u;
    st->initedPipeMask = 0u;
    __atomic_store_n(&st->pendingFlushMask, 0u, __ATOMIC_RELEASE);
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (st->io.cookie == &gKernelMmio) {
        gKernelMmio.unmapAll();
        st->io = {};
    }
#endif
    if (unlockFn) unlockFn(unlockCookie);
    if (clearAllScanoutBusy(*st)) {
        notifyScanoutReleased(*st);
    }
}

static bool fuxiDpu9CanScanout(void *ctx, const native_dpu::LayerDesc *layers, uint32_t layerCount) {
    auto *st = static_cast<const FuxiDpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (layerCount == 0u || !hasAnyActiveLayer(layers, layerCount)) return true;
    sm8550_dpu9::rm::Plan plan{};
    return validateAndPlan(*st, layers, layerCount, plan);
}

static void fuxiDpu9ReserveScanout(void *ctx, const native_dpu::SurfaceKey *keys, uint32_t keyCount) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st) return;
    const uint32_t n = (keys && keyCount) ? (keyCount < native_dpu::kMaxLayers ? keyCount : native_dpu::kMaxLayers) : 0u;
    for (uint32_t i = 0; i < n; ++i) {
        const uint64_t k = keys[i].first ? keys[i].first : uint64_t(keys[i].iova);
        const uint64_t a = (keys[i].anchorPa && keys[i].anchorPa != k) ? keys[i].anchorPa : 0ull;
        __atomic_store_n(&st->preparingKeys[i], k, __ATOMIC_RELEASE);
        __atomic_store_n(&st->preparingAnchors[i], a, __ATOMIC_RELEASE);
    }
    for (uint32_t i = n; i < native_dpu::kMaxLayers; ++i) {
        __atomic_store_n(&st->preparingKeys[i], 0ull, __ATOMIC_RELEASE);
        __atomic_store_n(&st->preparingAnchors[i], 0ull, __ATOMIC_RELEASE);
    }
}

static bool fuxiDpu9PresentWithBackground(void *ctx, const native_dpu::LayerDesc *layers,
                                          uint32_t layerCount, uint32_t background,
                                          bool fastFlip, uint64_t *outLatchHint) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st || !st->started) return false;

    /* Zero active layers: render pure border background on LM_0 and detach all previously used pipes. */
    if (!layers || layerCount == 0u || !hasAnyActiveLayer(layers, layerCount)) {
        initLm0BlendStages(*st);
        uint32_t extraFlush = 0u;
        cleanupRemovedPipes(*st, 0u, 0u, extraFlush);
        const sm8550_dpu9::rm::Plan emptyPlan{};
        programCtl0SingleLm(*st, emptyPlan, true, background, extraFlush);
        st->usedPipeMask = 0u;
        st->usedMrMask = 0u;
        st->lastPlan = emptyPlan;
        st->hasLayout = false;
        __atomic_store_n(&st->blanked, ((background & 0x00ffffffu) == 0u), __ATOMIC_RELEASE);
        st->stagedKeyCount = 0u;
        for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) {
            __atomic_store_n(&st->armedKeys[i], 0ull, __ATOMIC_RELEASE);
            __atomic_store_n(&st->armedAnchors[i], 0ull, __ATOMIC_RELEASE);
        }
        clearPreparingKeys(*st);
        ++st->presents;
        ++st->fullPrograms;
        if (outLatchHint && st->io.nowAbs) *outLatchHint = st->io.nowAbs(st->io.cookie);
        fuxiSyncUbwcDiag();
        return true;
    }

    const native_dpu::FetchLayout nextLayout = native_dpu::FetchLayout::fromLayers(layers, layerCount, background);
    native_dpu::FetchLayout layerMatchLayout = nextLayout;
    layerMatchLayout.background = st->lastLayout.background;
    const bool reusePlan = fastFlip && st->hasLayout && !st->blanked && st->lastLayout.matches(layerMatchLayout);

    if (reusePlan) {
        uint32_t flushMask = 0u;
        for (unsigned i = 0; i < st->lastPlan.count; ++i) {
            const auto &a = st->lastPlan.items[i];
            if (a.rect != 0u) continue;
            const bool pipeHasMr = (st->lastPlan.mrPipeMask & (1u << a.pipe)) != 0u;
            programPipeAddresses(*st, a, layers[a.layer], pipeHasMr);
            flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
        }
        for (unsigned i = 0; i < st->lastPlan.count; ++i) {
            const auto &a = st->lastPlan.items[i];
            if (a.rect != 1u) continue;
            programPipeAddresses(*st, a, layers[a.layer], true);
            flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
        }
        if (applyBorderColor(*st, background, false)) {
            flushMask |= kCtlFlushLm0;
        }
        kickoffCtl0(*st, flushMask);
        st->lastLayout.background = background;
        ++st->fastFlips;
    } else {
        sm8550_dpu9::rm::Plan plan{};
        if (!validateAndPlan(*st, layers, layerCount, plan)) return false;
        initLm0BlendStages(*st);
        uint32_t extraFlush = 0u;
        cleanupRemovedPipes(*st, plan.pipeMask, plan.mrPipeMask, extraFlush);

        /* Pass 1: program ALL REC0 items first so YSTRIDE0[15:0] is valid before REC1. */
        for (unsigned i = 0; i < plan.count; ++i) {
            const auto &a = plan.items[i];
            if (a.rect != 0u) continue;
            const bool hasMr = (plan.mrPipeMask & (1u << a.pipe)) != 0u;
            programPipeRec0(*st, a, layers[a.layer], hasMr);
        }
        /* Pass 2: program ALL SmartDMA v2.5 REC1 items. */
        for (unsigned i = 0; i < plan.count; ++i) {
            const auto &a = plan.items[i];
            if (a.rect != 1u) continue;
            programPipeRec1(*st, a, layers[a.layer]);
        }

        programCtl0SingleLm(*st, plan, false, background, extraFlush);
        st->usedPipeMask = plan.pipeMask;
        st->usedMrMask = plan.mrPipeMask;
        st->lastPlan = plan;
        st->lastLayout = nextLayout;
        st->hasLayout = true;
        __atomic_store_n(&st->blanked, false, __ATOMIC_RELEASE);
        ++st->fullPrograms;
    }

    /* Publish armed keys (successor) BEFORE clearing preparing keys (predecessor),
     * leaving shownKeys untouched until hardware latch completes in pollLatched(). */
    st->stagedKeyCount = 0u;
    for (uint32_t i = 0; i < layerCount && st->stagedKeyCount < native_dpu::kMaxLayers; ++i) {
        if (!layers[i].active) continue;
        const uint32_t slotIdx = st->stagedKeyCount++;
        st->stagedKeys[slotIdx] = layers[i].surface;
        const uint64_t key = layers[i].surface.first ? layers[i].surface.first : uint64_t(layers[i].iova);
        const uint64_t anchor = (layers[i].surface.anchorPa && layers[i].surface.anchorPa != key)
                                    ? layers[i].surface.anchorPa
                                    : 0ull;
        __atomic_store_n(&st->armedKeys[slotIdx], key, __ATOMIC_RELEASE);
        __atomic_store_n(&st->armedAnchors[slotIdx], anchor, __ATOMIC_RELEASE);
    }
    for (uint32_t i = st->stagedKeyCount; i < native_dpu::kMaxLayers; ++i) {
        __atomic_store_n(&st->armedKeys[i], 0ull, __ATOMIC_RELEASE);
        __atomic_store_n(&st->armedAnchors[i], 0ull, __ATOMIC_RELEASE);
    }
    clearPreparingKeys(*st);

    /* Sample & clear BOTH data (0x138) and meta (0x12c) UBWC errors on active pipes. */
    uint32_t checkedMask = 0u;
    for (unsigned i = 0; i < st->lastPlan.count; ++i) {
        const unsigned p = st->lastPlan.items[i].pipe;
        const uint32_t pBit = 1u << p;
        if (checkedMask & pBit) continue;
        checkedMask |= pBit;
        if (st->ubwcPipeMask & pBit) {
            observeAndClearPipeUbwcErrors(*st, p, true);
        }
    }

    for (uint32_t i = 0; i < layerCount; ++i) {
        if (layers[i].active && layers[i].ubwc.active) {
            ++st->ubwcFlips;
            break;
        }
    }
    ++st->presents;
    if (outLatchHint && st->io.nowAbs) *outLatchHint = st->io.nowAbs(st->io.cookie);
    fuxiSyncUbwcDiag();
    return true;
}

static bool fuxiDpu9Present(void *ctx, const native_dpu::LayerDesc *layers, uint32_t layerCount,
                            bool fastFlip, uint64_t *outLatchHint) {
    return fuxiDpu9PresentWithBackground(ctx, layers, layerCount, 0u, fastFlip, outLatchHint);
}

static bool fuxiDpu9Blank(void *ctx, bool blankOn) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (blankOn) {
        if (st->io.vblankSuspend) {
            st->io.vblankSuspend(st->io.cookie, false);
        }
        initLm0BlendStages(*st);
        uint32_t extraFlush = 0u;
        cleanupRemovedPipes(*st, 0u, 0u, extraFlush);
        const sm8550_dpu9::rm::Plan emptyPlan{};
        programCtl0SingleLm(*st, emptyPlan, true, 0xff000000u, extraFlush);
        st->usedPipeMask = 0u;
        st->usedMrMask = 0u;
        st->lastPlan = emptyPlan;
        st->hasLayout = false;
        __atomic_store_n(&st->blanked, true, __ATOMIC_RELEASE);
        if (clearAllScanoutBusy(*st)) {
            notifyScanoutReleased(*st);
        }
    } else {
        __atomic_store_n(&st->blanked, false, __ATOMIC_RELEASE);
        st->hasLayout = false;
        st->txTracked = false;  // the next kickoff unmasks the interrupt again
        if (st->io.vblankResume) {
            st->io.vblankResume(st->io.cookie);
        }
    }
    return true;
}

static bool fuxiDpu9PollLatched(void *ctx, uint64_t *outConfirmAbs) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (__atomic_load_n(&st->txState, __ATOMIC_ACQUIRE) == kTxBusyNext) return false;
    const uint32_t pending = st->io.rdMdp(st->io.cookie, sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush);
    if ((pending & __atomic_load_n(&st->pendingFlushMask, __ATOMIC_ACQUIRE)) != 0u) return false;

    __atomic_store_n(&st->pendingFlushMask, 0u, __ATOMIC_RELEASE);
    for (uint32_t i = 0; i < st->stagedKeyCount; ++i) st->liveKeys[i] = st->stagedKeys[i];
    st->liveKeyCount = st->stagedKeyCount;

    /* Promote armed -> shown ONLY upon hardware latch completion (PadDpuScanout.inc:2961-2979). */
    bool released = false;
    for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) {
        const uint64_t nextK = __atomic_load_n(&st->armedKeys[i], __ATOMIC_ACQUIRE);
        const uint64_t nextA = __atomic_load_n(&st->armedAnchors[i], __ATOMIC_ACQUIRE);
        const uint64_t prevK = __atomic_load_n(&st->shownKeys[i], __ATOMIC_ACQUIRE);
        const uint64_t prevA = __atomic_load_n(&st->shownAnchors[i], __ATOMIC_ACQUIRE);
        if ((prevK && prevK != nextK) || (prevA && prevA != nextA)) {
            released = true;
        }
        __atomic_store_n(&st->shownKeys[i], nextK, __ATOMIC_RELEASE);
        __atomic_store_n(&st->shownAnchors[i], nextA, __ATOMIC_RELEASE);
        __atomic_store_n(&st->armedKeys[i], 0ull, __ATOMIC_RELEASE);
        __atomic_store_n(&st->armedAnchors[i], 0ull, __ATOMIC_RELEASE);
        st->waitCoord.setLiveSlot(i, nextK);
    }

    ++st->latches;
    if (outConfirmAbs && st->io.nowAbs) *outConfirmAbs = st->io.nowAbs(st->io.cookie);
    fuxiSyncUbwcDiag();
    if (released || st->waitCoord.scanoutReleased()) {
        if (st->io.scanoutReleased) {
            st->io.scanoutReleased(st->io.cookie);
        }
    }
    return true;
}

static bool fuxiDpu9ScanoutBusy(void *ctx, uint64_t surfaceKey) {
    auto *st = static_cast<const FuxiDpu9State *>(ctx);
    if (!st || !surfaceKey) return false;
    for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) {
        if (__atomic_load_n(&st->preparingKeys[i], __ATOMIC_ACQUIRE) == surfaceKey ||
            __atomic_load_n(&st->preparingAnchors[i], __ATOMIC_ACQUIRE) == surfaceKey ||
            __atomic_load_n(&st->armedKeys[i], __ATOMIC_ACQUIRE) == surfaceKey ||
            __atomic_load_n(&st->armedAnchors[i], __ATOMIC_ACQUIRE) == surfaceKey ||
            __atomic_load_n(&st->shownKeys[i], __ATOMIC_ACQUIRE) == surfaceKey ||
            __atomic_load_n(&st->shownAnchors[i], __ATOMIC_ACQUIRE) == surfaceKey) {
            return true;
        }
    }
    return false;
}

static void fuxiDpu9ScanoutReleased(void *ctx) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (st) (void)st->waitCoord.scanoutReleased();
}

static uint32_t fuxiDpu9ActiveScanoutKeys(void *ctx, native_dpu::SurfaceKey *outKeys, uint32_t maxKeys) {
    auto *st = static_cast<const FuxiDpu9State *>(ctx);
    if (!st || !outKeys || !maxKeys) return 0u;
    const uint32_t n = st->liveKeyCount < maxKeys ? st->liveKeyCount : maxKeys;
    for (uint32_t i = 0; i < n; ++i) outKeys[i] = st->liveKeys[i];
    return n;
}

/* SM8550 DPU 9.0 CMD-mode hardware TE frame counter for Xiaomi 13 (fuxi).
 * Under Xiaomi 13's UEFI-preserved INTF_1 external-TE setup (shgt=65520,
 * rdptr=2401), INTF_TEAR_INT_COUNT_VAL[31:16] (rd_ptr_frame_count) stays frozen
 * across TE pulses (verified on live Xiaomi 13 silicon, CI #51763265563),
 * whereas QcomDpu9CmdVblank's GIC SPI 83 ISR fires on every real 120 Hz
 * hardware RD_PTR TE interrupt and atomically increments vb->irq_count.
 * Return 0 whenever stopped, blanked, or when the VBlank IRQ is unarmed,
 * suspended, faulted, not yet ticking, or stale so NativeLegacyDisplay falls
 * back to CTL_0_FLUSH without hitting its 50 ms latch timeout. OR bit 31
 * (0x80000000u) so a 31-bit wrap (0x7fffffff -> 0x80000000) never returns 0. */
static uint32_t fuxiDpu9FrameCounter(void *ctx) {
    auto *st = static_cast<const FuxiDpu9State *>(ctx);
    if (!st || !__atomic_load_n(&st->started, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&st->blanked, __ATOMIC_ACQUIRE) || !st->io.vblankIrqCount) {
        return 0u;
    }
    const uint64_t vc = st->io.vblankIrqCount(st->io.cookie);
    if (vc == 0ull) {
        return 0u;
    }
    return ((uint32_t)(vc & 0x7fffffffu)) | 0x80000000u;
}

/* Strictly locked 120 Hz: reject every non-120 Hz refresh rate request. */
static bool fuxiDpu9SetRefreshRate(void *ctx, uint32_t hz) {
    auto *st = static_cast<const FuxiDpu9State *>(ctx);
    return st && st->started && hz == QCOM_FUXI_LOCKED_HZ;
}

static uint32_t fuxiDpu9GetRefreshRate(void *ctx) {
    (void)ctx;
    return QCOM_FUXI_LOCKED_HZ;
}

const NativeDpuBackendOps gFuxiDpu9Ops = {
    native_dpu::kBackendAbiVersionV2,
    sizeof(NativeDpuBackendOps),
    native_dpu::kCapMultiLayer |
        native_dpu::kCapSmartDma |
        native_dpu::kCapQseed4 |
        native_dpu::kCapYuvNv12P010 |
        native_dpu::kCap10BitL10r |
        native_dpu::kCapFp16Rgha |
        native_dpu::kCapUbwcDirect |
        native_dpu::kCapUbwcCompanion |
        native_dpu::kCapFastFlip |
        native_dpu::kCapSmmuLeafAudit |
        native_dpu::kCapDefaultMultiLayer,
    "sm8550-dpu9-fuxi-120hz",
    &gFuxiDpu9,
    fuxiDpu9Start,
    fuxiDpu9Stop,
    fuxiDpu9CanScanout,
    fuxiDpu9Present,
    fuxiDpu9Blank,
    fuxiDpu9PollLatched,
    nullptr,
    fuxiDpu9ScanoutBusy,
    fuxiDpu9ScanoutReleased,
    fuxiDpu9ActiveScanoutKeys,
    fuxiDpu9SetRefreshRate,
    fuxiDpu9GetRefreshRate,
    nullptr,
    fuxiDpu9PresentWithBackground,
    fuxiDpu9FrameCounter,
    fuxiDpu9ReserveScanout,
    native_dpu::kMaxAllowedSlotMask, // 0x0fffU: all 12 internal slots (fuxi has no DP; WB slot 12 untouched)
    native_dpu::kMaxLayers,          // default 4 layers (dpu-layers=1 remains boot-arg opt-out)
};

constexpr unsigned kUbwcMaxEntries = 64u;
constexpr unsigned kScanoutMaxSlots = 16u;

struct UbwcRegistryEntry {
    uint64_t physical = 0u;
    void *compDesc = nullptr;
    uint32_t totalBytes = 0u;
    uint32_t pixelOffset = 0u;
    uint32_t pixelPitch = 0u;
    uint32_t flagPitch = 0u;
    uint32_t users = 0u;
};

UbwcRegistryEntry gUbwcEntries[kUbwcMaxEntries];
uint64_t gScanoutSlotPa[kScanoutMaxSlots];
uint32_t gUbwcEntryCount = 0u;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
IOLock *gUbwcLock = nullptr;
void ubwcLock() { if (gUbwcLock) IOLockLock(gUbwcLock); }
void ubwcUnlock() { if (gUbwcLock) IOLockUnlock(gUbwcLock); }
void ubwcRetainComp(void *comp) {
    if (comp) static_cast<IOMemoryDescriptor *>(comp)->retain();
}
void ubwcReleaseComp(void *comp) {
    if (comp) static_cast<IOMemoryDescriptor *>(comp)->release();
}
#else
void *gHostUbwcCookie = nullptr;
void (*gHostUbwcLock)(void *cookie) = nullptr;
void (*gHostUbwcUnlock)(void *cookie) = nullptr;
void (*gHostUbwcRetain)(void *cookie, void *comp_desc) = nullptr;
void (*gHostUbwcRelease)(void *cookie, void *comp_desc) = nullptr;
void ubwcLock() { if (gHostUbwcLock) gHostUbwcLock(gHostUbwcCookie); }
void ubwcUnlock() { if (gHostUbwcUnlock) gHostUbwcUnlock(gHostUbwcCookie); }
void ubwcRetainComp(void *comp) {
    if (comp && gHostUbwcRetain) gHostUbwcRetain(gHostUbwcCookie, comp);
}
void ubwcReleaseComp(void *comp) {
    if (comp && gHostUbwcRelease) gHostUbwcRelease(gHostUbwcCookie, comp);
}
#endif

bool ubwcStoreEntry(uint64_t physical, void *compDesc, uint32_t totalBytes,
                    uint32_t pixelOffset, uint32_t pixelPitch, uint32_t flagPitch) {
    if (!physical || (physical & 4095u) ||
        !sm8550_dpu9::ubwcCovers(totalBytes, pixelOffset, pixelPitch, flagPitch, pixelPitch / 4u, 1u))
        return false;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    bool ok = false;
    ubwcLock();
    int emptyIdx = -1;
    bool matched = false;
    for (unsigned i = 0; i < kUbwcMaxEntries; ++i) {
        auto &e = gUbwcEntries[i];
        if (!e.physical) {
            if (emptyIdx < 0) emptyIdx = int(i);
            continue;
        }
        if (e.physical != physical) {
            if (compDesc && e.compDesc == compDesc) { matched = true; break; }
            continue;
        }
        matched = true;
        if (e.compDesc == compDesc && e.totalBytes == totalBytes &&
            e.pixelOffset == pixelOffset && e.pixelPitch == pixelPitch &&
            e.flagPitch == flagPitch && e.users != UINT32_MAX) {
            if (!e.compDesc) ++e.users;
            ok = true;
        }
        break;
    }
    if (!matched && emptyIdx >= 0) {
        gUbwcEntries[emptyIdx] = {physical, compDesc, totalBytes, pixelOffset, pixelPitch, flagPitch, 1u};
        ++gUbwcEntryCount;
        /* Retain inside gUbwcLock (matching native_dpu_retain_ubwc_companion) so a concurrent
         * native_adreno_clear_ubwc_by_anchor/companion cannot release before the registry's ref exists. */
        if (compDesc) ubwcRetainComp(compDesc);
        ok = true;
    }
    ubwcUnlock();
    return ok;
}

bool ubwcCompanionMatches(uint64_t anchor_pa, const void *comp_desc, bool cur_active) {
    if (!anchor_pa) return !cur_active;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (!gUbwcLock) return !cur_active;
#endif
    bool found = false;
    const void *cur = nullptr;
    ubwcLock();
    for (const auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa) {
            found = true;
            cur = e.compDesc;
            break;
        }
    }
    ubwcUnlock();
    return (found == cur_active) && (!found || cur == comp_desc);
}

} // namespace

extern "C" {

volatile int32_t native_dpu9_stats[8];
volatile uint32_t native_dpu9_ubwc_diag[10];
volatile int32_t native_dpu9_ubwc_mode = 0;
volatile uint32_t native_dpu9_tx[5];

/* kern.unixnu_dpu_autorefresh: 1 has the DPU send the last frame at every tearing-effect pulse again, to compare the two. */
void qcom_dpu9_fuxi_set_autorefresh(bool on) {
    auto &st = gFuxiDpu9;
    if (!st.started || !st.io.ppDone || !st.io.dsiLock) return;
    st.io.dsiLock(st.io.dsiLockCookie);
    st.keepAutorefresh = on;
    if (on && st.txTracked) {
        for (uint32_t ms = 0; ms < kKickoffTimeoutMs && __atomic_load_n(&st.txState, __ATOMIC_ACQUIRE) != kTxIdle; ++ms) st.io.sleepMs(1u);
        (void)st.io.ppDone(nullptr, nullptr);
        __atomic_store_n(&st.txState, kTxIdle, __ATOMIC_RELEASE);
        st.txTracked = false;
        st.cmdModeNeedStart = false;
        st.io.wrMdp(st.io.cookie, QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_AUTOREFRESH, (1u << 31) | 1u);
        native_dpu9_tx[4] = 0u;
    } else if (!on) {
        trackTx(st);
    }
    st.io.dsiUnlock(st.io.dsiLockCookie);
}

void fuxiSyncUbwcDiag(void) {
    native_dpu9_stats[1] = int32_t(gFuxiDpu9.presents);
    native_dpu9_stats[2] = int32_t(gFuxiDpu9.fastFlips);
    native_dpu9_stats[3] = int32_t(gFuxiDpu9.fullPrograms);
    native_dpu9_stats[4] = int32_t(gFuxiDpu9.latches);
    native_dpu9_stats[5] = int32_t(gFuxiDpu9.ubwc.highestBankBit);
    native_dpu9_stats[6] = int32_t(gFuxiDpu9.ubwcErrors.totalEvents);
    native_dpu9_stats[7] = int32_t(gFuxiDpu9.scaledFlips);
    native_dpu9_ubwc_diag[0] = gFuxiDpu9.ubwcReady ? 1u : 0u;
    native_dpu9_ubwc_diag[1] = gFuxiDpu9.ubwcDecVer;
    native_dpu9_ubwc_diag[2] = gFuxiDpu9.ubwcMdss144;
    native_dpu9_ubwc_diag[3] = gFuxiDpu9.ubwcCtrl2;
    native_dpu9_ubwc_diag[4] = gFuxiDpu9.ubwcPred;
    native_dpu9_ubwc_diag[5] = gFuxiDpu9.ubwcFlips;
    native_dpu9_ubwc_diag[6] = gFuxiDpu9.ubwcErrors.totalEvents;
    native_dpu9_ubwc_diag[7] = gFuxiDpu9.ubwcErrors.lastMask;
    native_dpu9_ubwc_diag[8] = __atomic_load_n(&gUbwcEntryCount, __ATOMIC_RELAXED);
    native_dpu9_ubwc_diag[9] = gFuxiDpu9.ubwc.highestBankBit;
}

bool native_dpu_ubwc_ready(void) {
    return __atomic_load_n(&gFuxiDpu9.ubwcReady, __ATOMIC_ACQUIRE);
}

bool native_adreno_dpu_ubwc_ready(void) {
    return native_dpu_ubwc_ready();
}

uint32_t native_dpu_ubwc_hbb(void) {
    return __atomic_load_n(&gFuxiDpu9.ubwcReady, __ATOMIC_ACQUIRE)
        ? gFuxiDpu9.ubwc.highestBankBit
        : QCOM_DPU9_UBWC_DEFAULT_HBB;
}

void native_dpu_set_scanout_slot(unsigned slot, uint64_t physical) {
    if (slot < kScanoutMaxSlots) __atomic_store_n(&gScanoutSlotPa[slot], physical, __ATOMIC_RELEASE);
}

bool native_adreno_is_dpu_scanout_surface(uint64_t first_pa) {
    if (!first_pa) return false;
    for (unsigned i = 0; i < kScanoutMaxSlots; ++i) {
        if (__atomic_load_n(&gScanoutSlotPa[i], __ATOMIC_ACQUIRE) == first_pa) return true;
    }
    return false;
}

bool native_adreno_note_ubwc_surface(uint64_t first_pa, uint32_t bytes,
                                     uint32_t m0, uint32_t m1, uint32_t m2) {
    const bool ok = ubwcStoreEntry(first_pa, nullptr, bytes, m0, m1, m2);
    fuxiSyncUbwcDiag();
    return ok;
}

bool native_adreno_note_ubwc_companion(uint64_t anchor_pa, void *companion_desc,
                                       uint32_t bytes, uint32_t m0, uint32_t m1, uint32_t m2) {
    const bool ok = companion_desc && ubwcStoreEntry(anchor_pa, companion_desc, bytes, m0, m1, m2);
    fuxiSyncUbwcDiag();
    return ok;
}

bool native_dpu_query_ubwc_surface(uint64_t anchor_pa, uint32_t *out_total_bytes,
                                   uint32_t *out_pixel_offset, uint32_t *out_pixel_pitch,
                                   uint32_t *out_flag_pitch) {
    if (!anchor_pa) return false;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (!gUbwcLock) return false;
#endif
    bool found = false;
    uint32_t total = 0u, off = 0u, pitch = 0u, flag = 0u;
    ubwcLock();
    for (const auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa) {
            total = e.totalBytes;
            off = e.pixelOffset;
            pitch = e.pixelPitch;
            flag = e.flagPitch;
            found = true;
            break;
        }
    }
    ubwcUnlock();
    if (!found) return false;
    if (out_total_bytes) *out_total_bytes = total;
    if (out_pixel_offset) *out_pixel_offset = off;
    if (out_pixel_pitch) *out_pixel_pitch = pitch;
    if (out_flag_pitch) *out_flag_pitch = flag;
    return true;
}

void native_adreno_clear_ubwc_surface(uint64_t first_pa) {
    if (!first_pa) return;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (!gUbwcLock) return;
#endif
    ubwcLock();
    for (auto &e : gUbwcEntries) {
        if (e.physical == first_pa && !e.compDesc && e.users) {
            if (!--e.users) { e = {}; if (gUbwcEntryCount) --gUbwcEntryCount; }
            break;
        }
    }
    ubwcUnlock();
    fuxiSyncUbwcDiag();
}

void native_adreno_clear_ubwc_by_companion(void *companion_desc) {
    if (!companion_desc) return;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (!gUbwcLock) return;
#endif
    bool found = false;
    ubwcLock();
    for (auto &e : gUbwcEntries) {
        if (e.compDesc == companion_desc) {
            e = {};
            if (gUbwcEntryCount) --gUbwcEntryCount;
            found = true;
            break;
        }
    }
    ubwcUnlock();
    if (found) ubwcReleaseComp(companion_desc);
    fuxiSyncUbwcDiag();
}

void native_adreno_clear_ubwc_by_anchor(uint64_t anchor_pa) {
    if (!anchor_pa) return;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (!gUbwcLock) return;
#endif
    void *detachedComp = nullptr;
    ubwcLock();
    for (auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa) {
            detachedComp = e.compDesc;
            e = {};
            if (gUbwcEntryCount) --gUbwcEntryCount;
            break;
        }
    }
    ubwcUnlock();
    if (detachedComp) ubwcReleaseComp(detachedComp);
    fuxiSyncUbwcDiag();
}

#ifndef QCOM_DPU9_FUXI_HOST_TEST
bool native_dpu_retain_ubwc_companion(uint64_t anchor_pa, IOMemoryDescriptor **out_comp,
                                      uint32_t *out_total_bytes, uint32_t *out_pixel_offset,
                                      uint32_t *out_pixel_pitch, uint32_t *out_flag_pitch) {
    if (out_comp) *out_comp = nullptr;
    if (!anchor_pa || !gUbwcLock) return false;
    bool found = false;
    void *comp = nullptr;
    uint32_t total = 0u, off = 0u, pitch = 0u, flag = 0u;
    ubwcLock();
    for (const auto &e : gUbwcEntries) {
        if (e.physical == anchor_pa) {
            comp = e.compDesc;
            total = e.totalBytes;
            off = e.pixelOffset;
            pitch = e.pixelPitch;
            flag = e.flagPitch;
            if (comp) static_cast<IOMemoryDescriptor *>(comp)->retain();
            found = true;
            break;
        }
    }
    ubwcUnlock();
    if (!found) return false;
    if (comp) {
        auto *md = static_cast<IOMemoryDescriptor *>(comp);
        if (md->prepare() != kIOReturnSuccess) {
            md->release();
            return false;
        }
    }
    if (out_comp) *out_comp = static_cast<IOMemoryDescriptor *>(comp);
    if (out_total_bytes) *out_total_bytes = total;
    if (out_pixel_offset) *out_pixel_offset = off;
    if (out_pixel_pitch) *out_pixel_pitch = pitch;
    if (out_flag_pitch) *out_flag_pitch = flag;
    fuxiSyncUbwcDiag();
    return true;
}

bool native_dpu_ubwc_companion_matches(uint64_t anchor_pa, const IOMemoryDescriptor *comp_desc, bool cur_active) {
    return ubwcCompanionMatches(anchor_pa, comp_desc, cur_active);
}
#endif

#ifdef QCOM_DPU9_FUXI_HOST_TEST
bool native_dpu_ubwc_companion_matches(uint64_t anchor_pa, const void *comp_desc, bool cur_active) {
    return ubwcCompanionMatches(anchor_pa, comp_desc, cur_active);
}

void qcom_dpu9_fuxi_host_reset(const qcom_dpu9_fuxi_host_io_t *io) {
    gFuxiDpu9 = {};
    memset(gUbwcEntries, 0, sizeof(gUbwcEntries));
    memset(gScanoutSlotPa, 0, sizeof(gScanoutSlotPa));
    gUbwcEntryCount = 0u;
    gHostUbwcCookie = nullptr;
    gHostUbwcLock = nullptr;
    gHostUbwcUnlock = nullptr;
    gHostUbwcRetain = nullptr;
    gHostUbwcRelease = nullptr;
    if (io) {
        gFuxiDpu9.io = {
            io->cookie,
            io->rd_mdss,
            io->wr_mdss,
            io->rd_mdp,
            io->wr_mdp,
            io->now_abs,
            io->fdt_hbb,
            io->barrier,
            io->vblank_suspend,
            io->vblank_resume,
            io->scanout_released,
            io->vblank_irq_count,
            nullptr,
            nullptr,
            nullptr,
            nullptr,
            nullptr,
        };
    }
}

void qcom_dpu9_fuxi_host_set_dsi_lock(void (*lock_fn)(void *cookie),
                                      void (*unlock_fn)(void *cookie),
                                      void *cookie) {
    gFuxiDpu9.io.dsiLockCookie = cookie;
    gFuxiDpu9.io.dsiLock = lock_fn;
    gFuxiDpu9.io.dsiUnlock = unlock_fn;
}

void qcom_dpu9_fuxi_host_set_ubwc_hooks(void (*lock_fn)(void *cookie),
                                        void (*unlock_fn)(void *cookie),
                                        void (*retain_fn)(void *cookie, void *comp_desc),
                                        void (*release_fn)(void *cookie, void *comp_desc),
                                        void *cookie) {
    gHostUbwcCookie = cookie;
    gHostUbwcLock = lock_fn;
    gHostUbwcUnlock = unlock_fn;
    gHostUbwcRetain = retain_fn;
    gHostUbwcRelease = release_fn;
}

bool qcom_dpu9_fuxi_host_ctl0_flush_pending(void *cookie) {
    return ctl0FlushPending(cookie);
}

void qcom_dpu9_fuxi_host_exercise_rec1_and_ext4(uint32_t rec0_iova, uint32_t rec0_stride,
                                                uint32_t rec1_iova, uint32_t rec1_stride,
                                                bool time_mx, uint32_t dma4_iova) {
    /* Exercise SmartDMA v2.5 REC0+REC1 on DMA0 (pipe 4) + DMA4 (pipe 8 -> CTL_LAYER_EXT4 0x00b8). */
    initLm0BlendStages(gFuxiDpu9);
    native_dpu::LayerDesc l0{};
    l0.active = true; l0.mrEligible = true; l0.format = native_dpu::kFmtBgra8;
    l0.stride = rec0_stride; l0.iova = rec0_iova;
    l0.geom = {0, 0, 200, 100, 0, 0, 200, 100};

    native_dpu::LayerDesc l1{};
    l1.active = true; l1.mrEligible = true; l1.format = native_dpu::kFmtBgra8;
    l1.stride = rec1_stride; l1.iova = rec1_iova;
    l1.geom = {16, 32, 300, 120, 0, 200, 300, 120};

    native_dpu::LayerDesc l2{};
    l2.active = true; l2.mrEligible = true; l2.format = native_dpu::kFmtBgra8;
    l2.stride = 400; l2.iova = dma4_iova;
    l2.geom = {0, 0, 100, 100, 500, 500, 100, 100};

    sm8550_dpu9::rm::Plan plan{};
    const uint8_t mrMode = time_mx ? uint8_t(sm8550_dpu9::rm::kTimeMx) : uint8_t(sm8550_dpu9::rm::kParallel);
    plan.count = 3u;
    plan.activeMask = 0x7u;
    plan.pipeMask = (1u << 4) | (1u << 8); // DMA0 + DMA4
    plan.mrPipeMask = (1u << 4);
    plan.mrMode[4] = mrMode;
    plan.usesDma45 = true;
    plan.usesMr = true;
    plan.items[0] = {4u, 0u, 0u, 0u, 5u, mrMode, 0u, 200u, 0u, 100u};
    plan.items[1] = {4u, 1u, 1u, 0u, 6u, mrMode, 0u, 300u, 200u, 320u};
    plan.items[2] = {8u, 0u, 2u, 0u, 7u, sm8550_dpu9::rm::kSolo, 500u, 600u, 500u, 600u};

    uint32_t extraFlush = 0u;
    cleanupRemovedPipes(gFuxiDpu9, plan.pipeMask, plan.mrPipeMask, extraFlush);
    programPipeRec0(gFuxiDpu9, plan.items[0], l0, true);
    programPipeRec0(gFuxiDpu9, plan.items[2], l2, false);
    programPipeRec1(gFuxiDpu9, plan.items[1], l1);
    programCtl0SingleLm(gFuxiDpu9, plan, false, 0xff224466u, extraFlush);
    gFuxiDpu9.usedPipeMask = plan.pipeMask;
    gFuxiDpu9.usedMrMask = plan.mrPipeMask;
    gFuxiDpu9.lastPlan = plan;
    gFuxiDpu9.hasLayout = false;
}
#endif

void qcom_dpu9_fuxi_backend_probe(void) {
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    unsigned enabled = 1u;
    if (PE_parse_boot_argn("dpu9", &enabled, sizeof(enabled)) && enabled == 0u) return;
    unsigned scanout = 2u;
    (void)PE_parse_boot_argn("dpu-scanout", &scanout, sizeof(scanout));
    if (scanout < 2u) return;
    if (!gUbwcLock) gUbwcLock = IOLockAlloc();
    unsigned ubwcMode = 2u;
    if (!PE_parse_boot_argn("dpu-ubwc", &ubwcMode, sizeof(ubwcMode)) || ubwcMode <= 2u) {
        __atomic_store_n(&native_dpu9_ubwc_mode, int32_t(ubwcMode), __ATOMIC_RELEASE);
    }
    qcom_dpu9_cmd_vblank_probe();
    if (!native_dpu_register_backend) {
        native_dpu9_stats[0] = -1;
        return;
    }
    const int rc = native_dpu_register_backend(&gFuxiDpu9Ops);
    native_dpu9_stats[0] = (rc == 0) ? 1 : -2;
#endif
}

const NativeDpuBackendOps *qcom_dpu9_fuxi_backend_ops(void) {
    return &gFuxiDpu9Ops;
}

} // extern "C"
