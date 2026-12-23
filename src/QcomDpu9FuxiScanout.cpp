// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8550 DPU 9.0 single-link CMD-mode scanout backend for Samsung E6 1080x2400 @ locked 120 Hz.
// Provides UBWC 4.0/4.2 direct scanout (dpu-ubwc=2), VIG0 QSEED4 hardware downscale
// (1206x2622 -> 1080x2400), CTL_0 fast-flip with CMD-mode kickoff, and 16 KiB CPU page-safe MMIO.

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

constexpr uint8_t  kFuxiMixers          = 1u;
constexpr uint32_t kCtlFlushLm0         = 1u << 6;
constexpr uint32_t kSsppRec1SrcSize     = 0x0160u;
constexpr uint32_t kSsppRec1OutSize     = 0x0164u;
constexpr uint32_t kSsppRec1SrcXy       = 0x0168u;
constexpr uint32_t kSsppRec1OutXy       = 0x016cu;
constexpr uint32_t kSsppMultirectOp     = 0x0158u;
constexpr uint32_t kQseed4InitPhaseX    = 0x0a90u;
constexpr uint32_t kQseed4InitPhaseY    = 0x0a94u;
constexpr uint32_t kQseed4InitPhaseUVX  = 0x0a98u;
constexpr uint32_t kQseed4InitPhaseUVY  = 0x0a9cu;
constexpr uint32_t kQseed4PhaseStepX    = 0x0a10u;
constexpr uint32_t kQseed4PhaseStepY    = 0x0a14u;
constexpr uint32_t kQseed4PhaseStepUVX  = 0x0a18u;
constexpr uint32_t kQseed4PhaseStepUVY  = 0x0a1cu;
constexpr uint32_t kQseed4Preload       = 0x0a20u;
constexpr uint32_t kQseed4SrcSizeY      = 0x0a40u;
constexpr uint32_t kQseed4SrcSizeUV     = 0x0a44u;
constexpr uint32_t kQseed4OutSize       = 0x0a48u;

struct MmioOps {
    void *cookie;
    uint32_t (*rdMdss)(void *cookie, uint32_t off);
    void     (*wrMdss)(void *cookie, uint32_t off, uint32_t val);
    uint32_t (*rdMdp)(void *cookie, uint32_t off);
    void     (*wrMdp)(void *cookie, uint32_t off, uint32_t val);
    uint64_t (*nowAbs)(void *cookie);
    uint32_t (*fdtHbb)(void *cookie);
    void     (*barrier)(void *cookie);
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
    uint32_t ubwcPipeMask = 0u;
    uint32_t ubwcDecVer = 0u;
    uint32_t ubwcMdss144 = 0u;
    uint32_t ubwcCtrl2 = 0u;
    uint32_t ubwcPred = 0u;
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

    uint32_t presents = 0u;
    uint32_t fastFlips = 0u;
    uint32_t fullPrograms = 0u;
    uint32_t latches = 0u;
    uint32_t ubwcFlips = 0u;
    uint32_t scaledFlips = 0u;
};

FuxiDpu9State gFuxiDpu9;

extern "C" void fuxiSyncUbwcDiag(void);

static void normalizeLayerForPanel(const FuxiDpu9State &st, const native_dpu::LayerDesc &in,
                                   native_dpu::LayerDesc &out) {
    out = in;
    if (!out.active) return;
    /* Map full-screen V57AP virtual canvas (1206x2622) onto physical 1080x2400 via VIG0 QSEED4. */
    if (out.geom.dx == 0u && out.geom.dy == 0u &&
        out.geom.dw == st.canvasWidth && out.geom.dh == st.canvasHeight &&
        (st.canvasWidth != st.panelWidth || st.canvasHeight != st.panelHeight)) {
        out.geom.dw = st.panelWidth;
        out.geom.dh = st.panelHeight;
        out.mrEligible = false;
    }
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
            if (!sm8550_dpu9::isVideoFourcc(L.format)) return false;
            sm8550_dpu9::Qseed4Config qcfg{};
            if (!sm8550_dpu9::computeQseed4Config(L.geom.sw, L.geom.sh, L.geom.dw, L.geom.dh, true, qcfg))
                return false;
        } else {
            sm8550_dpu9::PixelFormat pf{};
            if (!sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf))
                return false;
            if (L.ubwc.active) {
                if (!sm8550_dpu9::ubwcCovers(L.ubwc.totalBytes, L.ubwc.pixelOffset, L.ubwc.pixelPitch,
                                             L.ubwc.flagPitch, uint64_t(L.geom.sx) + L.geom.sw,
                                             uint64_t(L.geom.sy) + L.geom.sh))
                    return false;
            } else if (!L.stride || L.stride < L.geom.sw * pf.bpp) {
                return false;
            }
            if (geom[i].scaled()) {
                qcom_dpu9_qseed4_plan_t qplan{};
                if (!qcom_dpu9_plan_vig0_qseed4(L.geom.sw, L.geom.sh, L.geom.dw, L.geom.dh,
                                                pf.srcFormat, &qplan))
                    return false;
            }
        }
        const bool isRgbSingle = !L.video.enabled() && L.format != native_dpu::kFmtRgba16f && !L.ubwc.active;
        caps[i] = {L.mrEligible && isRgbSingle && !geom[i].scaled()};
    }

    return sm8550_dpu9::rm::allocate(st.topo, active, geom, video, caps, true, true, plan);
}

static void programPipeAddresses(FuxiDpu9State &st, const sm8550_dpu9::rm::Assign &a,
                                 const native_dpu::LayerDesc &L) {
    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    if (L.video.enabled()) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.video.yBase);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, L.iova + L.video.uvBase);
    } else if (L.ubwc.active) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc0Addr, L.iova + L.ubwc.pixelOffset);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, L.iova);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
    } else {
        const uint32_t addrReg = (a.rect == 0u) ? sm8550_dpu9::kSsppSrc0Addr : sm8550_dpu9::kSsppSrc1Addr;
        st.io.wrMdp(st.io.cookie, base + addrReg, L.iova);
    }
}

static void writeSwPixExt(FuxiDpu9State &st, uint32_t base, uint32_t reqSize) {
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C0_LR, 0u);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C0_TB, 0u);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C0_RQ, reqSize);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C1_LR, 0u);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C1_TB, 0u);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C1_RQ, reqSize);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C3_LR, 0u);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C3_TB, 0u);
    st.io.wrMdp(st.io.cookie, base + QCOM_DPU9_SSPP_SW_PIX_EXT_C3_RQ, reqSize);
}

static void programPipeFull(FuxiDpu9State &st, const sm8550_dpu9::rm::Assign &a,
                            const native_dpu::LayerDesc &rawL) {
    native_dpu::LayerDesc L{};
    normalizeLayerForPanel(st, rawL, L);

    const uint32_t base = sm8550_dpu9::ssppBase(a.pipe);
    const uint32_t outW = uint32_t(a.ox1 - a.ox0);
    const uint32_t outH = uint32_t(a.oy1 - a.oy0);
    const uint32_t srcW = L.geom.sw;
    const uint32_t srcH = L.geom.sh;
    const uint32_t srcPacked = (srcH << 16) | srcW;
    const uint32_t dstPacked = (outH << 16) | outW;

    if (a.rect == 0u) {
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcSize,    srcPacked);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcImgSize, srcPacked);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcXy,      (L.geom.sy << 16) | L.geom.sx);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppOutSize,    dstPacked);
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppOutXy,      (uint32_t(a.oy0) << 16) | uint32_t(a.ox0));

        uint32_t opMode = 0u;
        uint32_t activeFmt = st.defaultBgraFmt;

        if (L.video.enabled()) {
            const sm8550_dpu9::Video v{L.video.yBase, L.video.uvBase, L.video.yPitch, L.video.uvPitch,
                                       L.video.bytes, L.video.matrix, L.video.tenBit, L.video.fullRange, L.video.transfer};
            activeFmt = sm8550_dpu9::encodeVideoSrcFormat(v);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, (v.uvPitch << 16) | v.yPitch);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, activeFmt);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, 0x03020001u);

            const auto csc = sm8550_dpu9::encodeCsc10Regs(v);
            st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10Offset, csc.opMode);
            for (unsigned j = 0; j < 5u; ++j)
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppCsc10CoeffBase + j * 4u, csc.coeff[j]);
        } else {
            sm8550_dpu9::PixelFormat pf{};
            (void)sm8550_dpu9::decodePixelFormat(L.format, 0u, st.defaultBgraFmt, st.defaultBgraPat, pf);
            activeFmt = pf.srcFormat;
            const uint32_t pBit = 1u << a.pipe;
            if (L.ubwc.active) {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, L.ubwc.pixelPitch);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, L.ubwc.flagPitch);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat,
                            pf.srcFormat | QCOM_DPU9_SSPP_UBWC_FETCH_MODE);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat,
                            QCOM_DPU9_SSPP_UBWC_UNPACK_WZYX);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl,
                            QCOM_DPU9_SSPP_UBWC_STATIC_RGB4);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig,
                            qcom_dpu9_encode_sspp_fetch_config(st.ubwc.highestBankBit));
                writeSwPixExt(st, base, srcPacked);
                opMode |= QCOM_DPU9_SSPP_OP_BWC_EN | QCOM_DPU9_SSPP_OP_PE_OVERRIDE;
                st.ubwcPipeMask |= pBit;
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcErrorStatus,
                            QCOM_DPU9_SSPP_UBWC_ERR_CLEAR);
            } else {
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcFormat, pf.srcFormat);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcUnpackPat, pf.unpackPattern);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride0, L.stride);
                if (st.ubwcPipeMask & pBit) {
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc1Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc2Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrc3Addr, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcStaticCtrl, 0u);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFetchConfig,
                                QCOM_DPU9_SSPP_FETCH_CFG_RESET);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppUbwcErrorStatus,
                                QCOM_DPU9_SSPP_UBWC_ERR_CLEAR);
                    st.ubwcPipeMask &= ~pBit;
                }
            }
            if (pf.isFp16) {
                const auto srcTr = static_cast<sm8550_dpu9::Transfer>(L.transfer);
                const uint32_t fpOp = sm8550_dpu9::fp16OpMode(srcTr, sm8550_dpu9::Transfer::Sdr);
                st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppFp16Rec0Offset, fpOp);
            }
        }

        /* VIG QSEED4 v3.2 programming (supports 1206x2622 -> 1080x2400 hardware downscale). */
        if (sm8550_dpu9::rm::isVig(a.pipe)) {
            qcom_dpu9_qseed4_plan_t qplan{};
            if (qcom_dpu9_plan_vig0_qseed4(srcW, srcH, outW, outH, activeFmt, &qplan)) {
                if (qplan.enabled) {
                    writeSwPixExt(st, base, srcPacked);
                    opMode |= QCOM_DPU9_SSPP_OP_PE_OVERRIDE;
                    st.io.wrMdp(st.io.cookie, base + kQseed4InitPhaseX,   0u);
                    st.io.wrMdp(st.io.cookie, base + kQseed4InitPhaseY,   0u);
                    st.io.wrMdp(st.io.cookie, base + kQseed4InitPhaseUVX, 0u);
                    st.io.wrMdp(st.io.cookie, base + kQseed4InitPhaseUVY, 0u);
                    st.io.wrMdp(st.io.cookie, base + kQseed4PhaseStepX,   qplan.phase_step_x);
                    st.io.wrMdp(st.io.cookie, base + kQseed4PhaseStepY,   qplan.phase_step_y);
                    st.io.wrMdp(st.io.cookie, base + kQseed4PhaseStepUVX, qplan.phase_step_x);
                    st.io.wrMdp(st.io.cookie, base + kQseed4PhaseStepUVY, qplan.phase_step_y);
                    st.io.wrMdp(st.io.cookie, base + kQseed4Preload,      qplan.preload);
                    st.io.wrMdp(st.io.cookie, base + kQseed4SrcSizeY,     srcPacked);
                    st.io.wrMdp(st.io.cookie, base + kQseed4SrcSizeUV,    srcPacked);
                    st.io.wrMdp(st.io.cookie, base + kQseed4OutSize,      dstPacked);
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4OpMode, qplan.qseed_op_mode);
                    ++st.scaledFlips;
                } else {
                    st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppQseed4OpMode, 0u);
                }
            }
        }

        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcOpMode, opMode);
        const uint32_t mrCtl = (a.mrMode == sm8550_dpu9::rm::kParallel) ? 0x1u :
                               (a.mrMode == sm8550_dpu9::rm::kTimeMx)   ? 0x3u : 0x0u;
        st.io.wrMdp(st.io.cookie, base + kSsppMultirectOp, mrCtl);
    } else {
        st.io.wrMdp(st.io.cookie, base + kSsppRec1SrcSize, srcPacked);
        st.io.wrMdp(st.io.cookie, base + kSsppRec1SrcXy,   (L.geom.sy << 16) | L.geom.sx);
        st.io.wrMdp(st.io.cookie, base + kSsppRec1OutSize, dstPacked);
        st.io.wrMdp(st.io.cookie, base + kSsppRec1OutXy,   (uint32_t(a.oy0) << 16) | uint32_t(a.ox0));
        st.io.wrMdp(st.io.cookie, base + sm8550_dpu9::kSsppSrcYstride1, L.stride);
    }

    programPipeAddresses(st, a, L);
}

static void kickoffCtl0(FuxiDpu9State &st, uint32_t flushMask) {
    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    st.io.barrier(st.io.cookie);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlFlush, flushMask);
    st.io.barrier(st.io.cookie);
    if (st.cmdModeNeedStart) {
        st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlStart, 1u);
        st.io.barrier(st.io.cookie);
    }
    st.pendingFlushMask = flushMask;
}

static void programCtl0SingleLm(FuxiDpu9State &st, const sm8550_dpu9::rm::Plan &plan, bool blank) {
    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    uint32_t fetchActive = 0u;
    uint32_t flushMask = kCtlFlushLm0;
    uint32_t ext[5] = {};

    if (!blank) {
        for (unsigned i = 0; i < plan.count; ++i) {
            const auto &a = plan.items[i];
            if (a.slice != 0u) continue;
            sm8550_dpu9::rm::encodeStage(a.pipe, a.rect, a.stage, ext);
            fetchActive |= sm8550_dpu9::rm::fetchActiveBit(a.pipe);
            flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
        }
    } else {
        uint32_t c0 = 0u, c1 = 0u;
        sm8550_dpu9::packBorderColor(0xff000000u, c0, c1);
        const uint32_t lm0 = sm8550_dpu9::lmBase(0u);
        st.io.wrMdp(st.io.cookie, lm0 + sm8550_dpu9::kLmBorderColor0, c0);
        st.io.wrMdp(st.io.cookie, lm0 + sm8550_dpu9::kLmBorderColor1, c1);
    }

    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayer0,    ext[0]);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt0, ext[1]);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt1, ext[2]);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt2, ext[3]);
    st.io.wrMdp(st.io.cookie, ctl + sm8550_dpu9::kCtlLayerExt3, ext[4]);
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
        st->io = {&gKernelMmio, kRdMdss, kWrMdss, kRdMdp, kWrMdp, kNowAbs, kFdtHbb, kBarrier};
    }
#else
    if (!st->io.rdMdp) return false;
#endif

    /* Detect whether INTF_1 CMD-mode auto-refresh is active; require CTL_START when off. */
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

    const uint32_t liveFmt = st->io.rdMdp(st->io.cookie, sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcFormat);
    const uint32_t livePat = st->io.rdMdp(st->io.cookie, sm8550_dpu9::vigBase(0u) + sm8550_dpu9::kSsppSrcUnpackPat);
    if (liveFmt) st->defaultBgraFmt = liveFmt;
    if (livePat) st->defaultBgraPat = livePat;

#ifndef QCOM_DPU9_FUXI_HOST_TEST
    /* Lock Samsung E6 panel to 120 Hz + TE ON on scanout start. */
    if (qcom_dsi_cmd_dma_t *dma = qcom_dsi0_kernel_dma()) {
        qcom_samsung_e6_panel_t panel{};
        qcom_e6_panel_init(&panel, dma, QCOM_E6_BL_EXTENDED_MAX_DBV);
        (void)qcom_e6_lock_120hz(&panel);
    }
#endif

    st->started = true;
    st->blanked = false;
    st->hasLayout = false;
    st->pendingFlushMask = 0u;
    fuxiSyncUbwcDiag();
    return true;
}

static void fuxiDpu9Stop(void *ctx) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st) return;
    st->started = false;
    st->hasLayout = false;
    st->ubwcReady = false;
    st->ubwcPipeMask = 0u;
    st->pendingFlushMask = 0u;
    for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) st->waitCoord.setLiveSlot(i, 0u);
    st->liveKeyCount = 0u;
    st->stagedKeyCount = 0u;
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (st->io.cookie == &gKernelMmio) {
        gKernelMmio.unmapAll();
        st->io = {};
    }
#endif
}

static bool fuxiDpu9CanScanout(void *ctx, const native_dpu::LayerDesc *layers, uint32_t layerCount) {
    auto *st = static_cast<const FuxiDpu9State *>(ctx);
    if (!st || !st->started) return false;
    sm8550_dpu9::rm::Plan plan{};
    return validateAndPlan(*st, layers, layerCount, plan);
}

static bool fuxiDpu9Present(void *ctx, const native_dpu::LayerDesc *layers, uint32_t layerCount,
                            bool fastFlip, uint64_t *outLatchHint) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st || !st->started) return false;

    const native_dpu::FetchLayout nextLayout = native_dpu::FetchLayout::fromLayers(layers, layerCount);
    const bool reusePlan = fastFlip && st->hasLayout && !st->blanked && st->lastLayout.matches(nextLayout);

    if (reusePlan) {
        uint32_t flushMask = 0u;
        for (unsigned i = 0; i < st->lastPlan.count; ++i) {
            const auto &a = st->lastPlan.items[i];
            programPipeAddresses(*st, a, layers[a.layer]);
            flushMask |= sm8550_dpu9::rm::ctlFlushBit(a.pipe);
        }
        kickoffCtl0(*st, flushMask);
        ++st->fastFlips;
    } else {
        sm8550_dpu9::rm::Plan plan{};
        if (!validateAndPlan(*st, layers, layerCount, plan)) return false;
        for (unsigned i = 0; i < plan.count; ++i) {
            const auto &a = plan.items[i];
            programPipeFull(*st, a, layers[a.layer]);
        }
        programCtl0SingleLm(*st, plan, false);
        st->lastPlan = plan;
        st->lastLayout = nextLayout;
        st->hasLayout = true;
        st->blanked = false;
        ++st->fullPrograms;
    }

    st->stagedKeyCount = 0u;
    for (uint32_t i = 0; i < layerCount && st->stagedKeyCount < native_dpu::kMaxLayers; ++i) {
        if (!layers[i].active) continue;
        st->stagedKeys[st->stagedKeyCount++] = layers[i].surface;
        const uint64_t key = layers[i].surface.first ? layers[i].surface.first : layers[i].iova;
        st->waitCoord.setLiveSlot(st->stagedKeyCount - 1u, key);
    }
    for (uint32_t i = st->stagedKeyCount; i < native_dpu::kMaxLayers; ++i)
        st->waitCoord.setLiveSlot(i, 0u);

    for (unsigned i = 0; i < st->lastPlan.count; ++i) {
        const unsigned p = st->lastPlan.items[i].pipe;
        const uint32_t err = st->io.rdMdp(st->io.cookie, sm8550_dpu9::ssppBase(p) + sm8550_dpu9::kSsppUbwcErrorStatus);
        if (err) {
            st->ubwcErrors.observe(p, err);
            st->io.wrMdp(st->io.cookie, sm8550_dpu9::ssppBase(p) + sm8550_dpu9::kSsppUbwcErrorStatus,
                         QCOM_DPU9_SSPP_UBWC_ERR_CLEAR);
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

static bool fuxiDpu9Blank(void *ctx, bool blankOn) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st || !st->started) return false;
    if (blankOn) {
        programCtl0SingleLm(*st, st->lastPlan, true);
        st->blanked = true;
        for (unsigned i = 0; i < native_dpu::kMaxLayers; ++i) st->waitCoord.setLiveSlot(i, 0u);
        st->liveKeyCount = 0u;
        st->stagedKeyCount = 0u;
    } else {
        st->blanked = false;
        st->hasLayout = false;
    }
    return true;
}

static bool fuxiDpu9PollLatched(void *ctx, uint64_t *outConfirmAbs) {
    auto *st = static_cast<FuxiDpu9State *>(ctx);
    if (!st || !st->started) return false;
    const uint32_t pending = st->io.rdMdp(st->io.cookie, sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush);
    if ((pending & st->pendingFlushMask) != 0u) return false;

    st->pendingFlushMask = 0u;
    for (uint32_t i = 0; i < st->stagedKeyCount; ++i) st->liveKeys[i] = st->stagedKeys[i];
    st->liveKeyCount = st->stagedKeyCount;
    ++st->latches;
    if (outConfirmAbs && st->io.nowAbs) *outConfirmAbs = st->io.nowAbs(st->io.cookie);
    fuxiSyncUbwcDiag();
    if (st->waitCoord.scanoutReleased()) {
#ifndef QCOM_DPU9_FUXI_HOST_TEST
        if (&native_dpu_scanout_released) native_dpu_scanout_released();
#endif
    }
    return true;
}

static bool fuxiDpu9ScanoutBusy(void *ctx, uint64_t surfaceKey) {
    auto *st = static_cast<const FuxiDpu9State *>(ctx);
    return st ? st->waitCoord.scanoutBusy(surfaceKey) : false;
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
    native_dpu::kBackendAbiVersion,
    sizeof(NativeDpuBackendOps),
    native_dpu::kCapMultiLayer |
        native_dpu::kCapSmartDma |
        native_dpu::kCapQseed4 |
        native_dpu::kCapYuvNv12P010 |
        native_dpu::kCap10BitL10r |
        native_dpu::kCapFp16Rgha |
        native_dpu::kCapUbwcDirect |
        native_dpu::kCapFastFlip |
        native_dpu::kCapSmmuLeafAudit,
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
};

constexpr unsigned kUbwcMaxEntries = 64u;
constexpr unsigned kScanoutMaxSlots = 8u;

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
#else
void ubwcLock() {}
void ubwcUnlock() {}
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
    bool addedComp = false;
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
        addedComp = (compDesc != nullptr);
        ok = true;
    }
    ubwcUnlock();
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (addedComp && compDesc) static_cast<IOMemoryDescriptor *>(compDesc)->retain();
#endif
    (void)addedComp;
    return ok;
}

} // namespace

extern "C" {

volatile int32_t native_dpu9_stats[8];
volatile uint32_t native_dpu9_ubwc_diag[10];
volatile int32_t native_dpu9_ubwc_mode = 0;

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
#ifndef QCOM_DPU9_FUXI_HOST_TEST
    if (found) static_cast<IOMemoryDescriptor *>(companion_desc)->release();
#endif
    (void)found;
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
    if (!anchor_pa || !gUbwcLock) return !cur_active;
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
