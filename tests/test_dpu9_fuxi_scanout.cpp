// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan/UBSan test suite for QcomDpu9FuxiScanout.cpp covering all 10 DPU 9.0
// multi-layer, SmartDMA REC1, LM_BLEND, CTL_LAYER_EXT4, VIG0 QoS snapshot, CSC10/FP16,
// QSEED4, removed-pipe flush, preparing/armed/shown scanout-busy, UBWC data+meta errors,
// and sleep/wake VBlank suspend/resume fixes.

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "QcomDpu9FuxiScanout.h"
#include "QcomDpu9CmdVblank.h"
#include "NativeDpuBackend.h"
#include "dpu/Sm8550Dpu9Catalog.h"
#include "dpu/Sm8550Dpu9Planes.h"
#include "dpu/Sm8550Dpu9Color.h"

namespace {

struct MockDpuHw;
uint32_t cbRdMdss(void *c, uint32_t off);
uint32_t cbRdMdp(void *c, uint32_t off);
void     cbWrMdp(void *c, uint32_t off, uint32_t v);
uint64_t cbNowAbs(void *c);
void     cbBarrier(void *);

struct MockDpuHw {
    static constexpr uint64_t kTePeriodTicks = 200000ull; /* 8.333 ms @ 24 MHz */
    static constexpr uint64_t kStaleMaxAgeTicks = QCOM_DPU9_VBLANK_STALE_PERIODS * kTePeriodTicks;

    std::vector<uint32_t> mdss = std::vector<uint32_t>(0x1000u / 4u, 0u);
    std::vector<uint32_t> mdp  = std::vector<uint32_t>(0x8f000u / 4u, 0u);
    qcom_dpu9_cmd_vblank_t vb{};
    uint64_t nowTicks = 1000000ull;
    uint32_t fdtHbb = 16u;
    uint32_t lastCtlFlush = 0u;
    uint32_t ctlFlushCalls = 0u;
    uint32_t ctlStartCalls = 0u;
    uint32_t vbSuspendCalls = 0u;
    uint32_t vbResumeCalls = 0u;
    bool lastVbResetTe = false;
    uint32_t scanoutReleasedCalls = 0u;
    bool keepCtlFlushPending = false;
    uint32_t ubwcDataW1cCount = 0u;
    uint32_t ubwcMetaW1cCount = 0u;
    int *assertDsiLockDepth = nullptr;
    uint32_t lockedKickoffs = 0u;

    uint32_t rdMdss(uint32_t off) const {
        assert(off < mdss.size() * 4u && (off & 3u) == 0u);
        return mdss[off / 4u];
    }
    void wrMdss(uint32_t off, uint32_t val) {
        assert(off < mdss.size() * 4u && (off & 3u) == 0u);
        mdss[off / 4u] = val;
    }
    uint32_t rdMdp(uint32_t off) const {
        assert(off < mdp.size() * 4u && (off & 3u) == 0u);
        return mdp[off / 4u];
    }
    void wrMdp(uint32_t off, uint32_t val) {
        assert(off < mdp.size() * 4u && (off & 3u) == 0u);
        if (off == QCOM_DPU9_INTF1_TEAR_INTR_CLR) {
            mdp[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] &= ~val;
        }
        const uint32_t ctlFlushOff = sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush;
        const uint32_t ctlStartOff = sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlStart;
        if (off == ctlFlushOff) {
            if (assertDsiLockDepth) {
                assert(*assertDsiLockDepth == 1);
            }
            lastCtlFlush = val;
            ++ctlFlushCalls;
            mdp[off / 4u] = keepCtlFlushPending ? val : 0u;
            return;
        }
        if (off == ctlStartOff) {
            if (assertDsiLockDepth) {
                assert(*assertDsiLockDepth == 1);
                ++lockedKickoffs;
            }
            ++ctlStartCalls;
        }
        /* W1C modeling for SSPP UBWC data (0x138) and meta (0x12c) error registers. */
        if ((off & 0x1fffu) == sm8550_dpu9::kSsppUbwcErrorStatus && (val & QCOM_DPU9_SSPP_UBWC_ERR_CLEAR)) {
            ++ubwcDataW1cCount;
            mdp[off / 4u] = 0u;
            return;
        }
        if ((off & 0x1fffu) == QCOM_DPU9_SSPP_UBWC_META_ERR && (val & QCOM_DPU9_SSPP_UBWC_ERR_CLEAR)) {
            ++ubwcMetaW1cCount;
            mdp[off / 4u] = 0u;
            return;
        }
        mdp[off / 4u] = val;
    }

    void fireVblankIrq(uint64_t deltaTicks = kTePeriodTicks) {
        nowTicks += deltaTicks;
        mdss[QCOM_DPU9_MDSS_HW_INTR_STATUS / 4u] = QCOM_DPU9_MDSS_INTR_MDP;
        mdp[QCOM_DPU9_INTF1_TEAR_INTR_STAT / 4u] = QCOM_DPU9_TEAR_IRQ_RD_PTR;
        qcom_dpu9_cmd_vblank_isr(&vb);
    }

    void seedBootState(bool goodUbwc = true) {
        std::fill(mdss.begin(), mdss.end(), 0u);
        std::fill(mdp.begin(), mdp.end(), 0u);
        nowTicks = 1000000ull;
        lastCtlFlush = 0u;
        ctlFlushCalls = 0u;
        ctlStartCalls = 0u;
        vbSuspendCalls = 0u;
        vbResumeCalls = 0u;
        lastVbResetTe = false;
        scanoutReleasedCalls = 0u;
        keepCtlFlushPending = false;
        ubwcDataW1cCount = 0u;
        ubwcMetaW1cCount = 0u;

        mdss[QCOM_DPU9_MDSS_UBWC_DEC_HW_VER / 4u] = goodUbwc ? QCOM_DPU9_UBWC_VERSION_4_2 : 0x00000000u;
        const uint32_t vig0 = sm8550_dpu9::vigBase(0u);
        mdp[(vig0 + sm8550_dpu9::kSsppSrcFormat) / 4u]    = 0x000237ffu;
        mdp[(vig0 + sm8550_dpu9::kSsppSrcUnpackPat) / 4u] = 0x03020001u;
        mdp[(vig0 + sm8550_dpu9::kSsppSrcOpMode) / 4u]    = 0x00000000u;
        /* Distinct UEFI VIG0 QoS/LUT/CDP/CLK sentinels to verify snapshot propagation. */
        mdp[(vig0 + sm8550_dpu9::kSsppFetchConfig) / 4u]  = 0x000c0087u;
        mdp[(vig0 + 0x0060u) / 4u] = 0x11112222u; // DANGER_LUT
        mdp[(vig0 + 0x0064u) / 4u] = 0x33334444u; // SAFE_LUT
        mdp[(vig0 + 0x006cu) / 4u] = 0x00000055u; // QOS_CTRL
        mdp[(vig0 + 0x0074u) / 4u] = 0x55556666u; // CREQ_LUT_0
        mdp[(vig0 + 0x0078u) / 4u] = 0x77778888u; // CREQ_LUT_1
        mdp[(vig0 + 0x0134u) / 4u] = 0x00000013u; // CDP_CNTL
        mdp[(vig0 + 0x0330u) / 4u] = 0x000000aau; // CLK_CTRL
        /* Model Xiaomi 13 UEFI preserved INTF_1 TE (shgt=65520): [31:16] stays 0 while [15:0] moves. */
        mdp[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_CHECK_EN) / 4u] = 1u;
        mdp[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_SYNC_HEIGHT) / 4u] = 65520u;
        mdp[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_RD_PTR_IRQ) / 4u] = 2401u;
        mdp[(QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_INT_COUNT) / 4u] = 0x00000123u;

        qcom_dpu9_vblank_io_t vbio = {this, cbRdMdss, cbRdMdp, cbWrMdp, cbNowAbs, cbBarrier};
        qcom_dpu9_cmd_vblank_init(&vb, &vbio);
        qcom_dpu9_cmd_vblank_set_max_age(&vb, kStaleMaxAgeTicks);
        qcom_dpu9_cmd_vblank_arm(&vb, true);
    }
};

uint32_t cbRdMdss(void *c, uint32_t off) { return static_cast<MockDpuHw *>(c)->rdMdss(off); }
void     cbWrMdss(void *c, uint32_t off, uint32_t v) { static_cast<MockDpuHw *>(c)->wrMdss(off, v); }
uint32_t cbRdMdp(void *c, uint32_t off) { return static_cast<MockDpuHw *>(c)->rdMdp(off); }
void     cbWrMdp(void *c, uint32_t off, uint32_t v) { static_cast<MockDpuHw *>(c)->wrMdp(off, v); }
uint64_t cbNowAbs(void *c) { return static_cast<MockDpuHw *>(c)->nowTicks; }
uint32_t cbFdtHbb(void *c) { return static_cast<MockDpuHw *>(c)->fdtHbb; }
void     cbBarrier(void *) {}
void     cbVbSuspend(void *c, bool resetTe) {
    auto *m = static_cast<MockDpuHw *>(c);
    ++m->vbSuspendCalls;
    m->lastVbResetTe = resetTe;
    qcom_dpu9_cmd_vblank_suspend_te(&m->vb, resetTe);
}
void cbVbResume(void *c) {
    auto *m = static_cast<MockDpuHw *>(c);
    ++m->vbResumeCalls;
    qcom_dpu9_cmd_vblank_resume(&m->vb);
}
void cbScanoutRel(void *c) { ++static_cast<MockDpuHw *>(c)->scanoutReleasedCalls; }
uint64_t cbVbIrqCount(void *c) {
    return qcom_dpu9_cmd_vblank_irq_count(&static_cast<MockDpuHw *>(c)->vb);
}

qcom_dpu9_fuxi_host_io_t makeIo(MockDpuHw &hw) {
    return {&hw, cbRdMdss, cbWrMdss, cbRdMdp, cbWrMdp, cbNowAbs, cbFdtHbb, cbBarrier,
            cbVbSuspend, cbVbResume, cbScanoutRel, cbVbIrqCount};
}

native_dpu::LayerDesc makeRgbLayer(uint32_t iova, uint64_t pa, uint32_t sx, uint32_t sy,
                                   uint32_t sw, uint32_t sh, uint32_t dx, uint32_t dy,
                                   uint32_t dw, uint32_t dh, uint32_t stride,
                                   uint32_t fmt = native_dpu::kFmtBgra8, uint8_t tr = 0u) {
    native_dpu::LayerDesc L{};
    L.active = true;
    L.mrEligible = (fmt == native_dpu::kFmtBgra8 && sw == dw && sh == dh && tr == 0u);
    L.format = fmt;
    L.transfer = tr;
    L.stride = stride;
    L.iova = iova;
    L.geom = {sx, sy, sw, sh, dx, dy, dw, dh};
    L.surface = {pa, pa + 0x10000ull, pa + 0x20000ull, iova, 64u, 1u, 0ull};
    return L;
}

void testV2OpsAndDefaults() {
    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();
    assert(ops != nullptr);
    assert(ops->abiVersion == native_dpu::kBackendAbiVersionV2);
    assert(nativeDpuBackendOpsValid(ops));
    assert(nativeDpuBackendHasV2(ops));
    assert((ops->capabilities & native_dpu::kCapMultiLayer) != 0u);
    assert((ops->capabilities & native_dpu::kCapDefaultMultiLayer) != 0u);
    assert((ops->capabilities & native_dpu::kCapYuvNv12P010) != 0u);
    assert((ops->capabilities & native_dpu::kCapUbwcCompanion) != 0u);
    assert(nativeDpuBackendDefaultLayers(ops) == 4u);
    assert(nativeDpuBackendSlotMask(ops, true) == 0x0fffu);
    assert(ops->presentWithBackground != nullptr);
    assert(ops->frameCounter != nullptr);
    assert(ops->reserveScanout != nullptr);
}

void testRec1Ext4LmBlendAndQosSnapshot() {
    MockDpuHw hw;
    hw.seedBootState(true);
    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);
    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();
    assert(ops->start(ops->context, 1080u, 2400u, 120u));
    assert(ops->frameCounter(ops->context) == 0u);
    hw.fireVblankIrq();
    assert(ops->frameCounter(ops->context) == 0x80000001u);

    /* Fix #1 + #2 + #3 + #5: Exercise SmartDMA REC0+REC1 on DMA0 + DMA4 -> CTL_LAYER_EXT4 (0x00b8). */
    qcom_dpu9_fuxi_host_exercise_rec1_and_ext4(0x10000000u, 800u, 0x20000000u, 1200u, true, 0x30000000u);

    const uint32_t dma0 = sm8550_dpu9::dmaBase(0u);
    const uint32_t dma4 = sm8550_dpu9::dmaBase(4u);
    /* Verify REC1 register map matches PadDpuScanout.inc:2709-2718 verbatim. */
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_REC1_OUT_SIZE) == ((120u << 16) | 300u));
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_REC1_OUT_XY)   == ((200u << 16) | 0u));
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_REC1_SRC_XY)   == ((32u << 16) | 16u));
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_REC1_SRC_SIZE) == ((120u << 16) | 300u));
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_MULTIRECT_OP)  == 0x7u); /* TIME_MX */
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_REC1_SRC_FMT)  == 0x000237ffu);
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_REC1_UNPACK_PAT) == 0x03020001u);
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_REC1_SRC_OP_MODE) == (1u << 31));
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrc0Addr) == 0x10000000u);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrc1Addr) == 0x20000000u);
    /* REC0 stride in [15:0], REC1 stride in [31:16] of YSTRIDE0 (0x24)! */
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrcYstride0) == ((1200u << 16) | 800u));

    /* Verify Fix #5: VIG0 QoS/LUT/CDP/CLK snapshot propagated to DMA0 & DMA4. */
    for (uint32_t base : {dma0, dma4}) {
        assert(hw.rdMdp(base + sm8550_dpu9::kSsppFetchConfig) == 0x000c0087u);
        assert(hw.rdMdp(base + 0x0060u) == 0x11112222u);
        assert(hw.rdMdp(base + 0x0064u) == 0x33334444u);
        assert(hw.rdMdp(base + 0x006cu) == 0x00000055u);
        assert(hw.rdMdp(base + 0x0074u) == 0x55556666u);
        assert(hw.rdMdp(base + 0x0078u) == 0x77778888u);
        assert(hw.rdMdp(base + 0x0134u) == 0x00000013u);
        assert(hw.rdMdp(base + 0x0330u) == 0x000000aau);
    }

    /* Verify Fix #2: CTL_LAYER0 has BORDER_EN (1<<24), DMA4 wrote to CTL_LAYER_EXT4 (0x00b8), NEVER 0x00b0! */
    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    assert((hw.rdMdp(ctl + sm8550_dpu9::kCtlLayer0) & (1u << 24)) != 0u);
    assert(hw.rdMdp(ctl + 0x00b0u) == 0u);
    assert(hw.rdMdp(ctl + 0x00b8u) == 7u); /* DMA4 REC0 @ stage 7 in EXT4[3:0] */

    /* Verify LM_BORDER_COLOR_0/1 packed from 0xff224466u. */
    uint32_t expC0 = 0u, expC1 = 0u;
    sm8550_dpu9::packBorderColor(0xff224466u, expC0, expC1);
    const uint32_t lm0 = sm8550_dpu9::lmBase(0u);
    assert(hw.rdMdp(lm0 + sm8550_dpu9::kLmBorderColor0) == expC0);
    assert(hw.rdMdp(lm0 + sm8550_dpu9::kLmBorderColor1) == expC1);

    /* Verify Fix #3: LM_0 blend stages 3..10 programmed for premultiplied alpha-over. */
    for (unsigned st = 3u; st < 11u; ++st) {
        const uint32_t bo = lm0 + 0x20u + st * 0x18u;
        assert(hw.rdMdp(bo + 0x00u) == 0x00000600u);
        assert(hw.rdMdp(bo + 0x04u) == 0x00ff0000u);
    }

    /* Now switch to a 1-layer VIG0 frame: Fix #7 MUST clear DMA0 0x170=0 and flush removed DMA0 & DMA4! */
    native_dpu::LayerDesc solo = makeRgbLayer(0x40000000u, 0x80000000ull, 0, 0, 1080, 2400,
                                              0, 0, 1080, 2400, 1080 * 4u);
    assert(ops->presentWithBackground(ops->context, &solo, 1u, 0xff102030u, false, nullptr));
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_MULTIRECT_OP) == 0u);
    const uint32_t expectedRemoved = sm8550_dpu9::rm::ctlFlushBit(4u) | sm8550_dpu9::rm::ctlFlushBit(8u);
    assert((hw.lastCtlFlush & expectedRemoved) == expectedRemoved);
    assert((hw.lastCtlFlush & (1u << 17)) != 0u); /* CTL_FLUSH_MASK_CTL latches CTL_LAYER_* & CTL_FETCH_PIPE_ACTIVE */
    assert((hw.lastCtlFlush & (1u << 6)) != 0u); /* LM_0 flushed */
    assert(hw.rdMdp(ctl + 0x00b8u) == 0u); /* DMA4 detached */

    /* Fast-flip with background change MUST update LM_BORDER_COLOR and include kCtlFlushLm0 (1<<6)! */
    solo.iova = 0x41000000u;
    assert(ops->presentWithBackground(ops->context, &solo, 1u, 0xffaabbccu, true, nullptr));
    sm8550_dpu9::packBorderColor(0xffaabbccu, expC0, expC1);
    assert(hw.rdMdp(lm0 + sm8550_dpu9::kLmBorderColor0) == expC0);
    assert(hw.rdMdp(lm0 + sm8550_dpu9::kLmBorderColor1) == expC1);
    assert((hw.lastCtlFlush & (1u << 6)) != 0u);
    ops->stop(ops->context);
}

void testVirtualCanvasScalingAndCroppedStride() {
    MockDpuHw hw;
    hw.seedBootState(true);
    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);
    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();
    /* V57AP virtual canvas 1206x2622 -> Samsung E6 physical 1080x2400. */
    assert(ops->start(ops->context, 1206u, 2622u, 120u));

    /* Fix #4: 4 layers including full-screen, top status bar, right-edge sub-rect, and 1x1 corner cursor! */
    native_dpu::LayerDesc layers[4] = {
        makeRgbLayer(0x10000000u, 0x81000000ull, 0, 0, 1206, 2622, 0, 0, 1206, 2622, 1206 * 4u),
        makeRgbLayer(0x11000000u, 0x82000000ull, 0, 0, 1206, 120,  0, 0, 1206, 120,  1206 * 4u),
        makeRgbLayer(0x12000000u, 0x83000000ull, 0, 0, 206,  200,  1000, 2422, 206, 200, 206 * 4u),
        makeRgbLayer(0x13000000u, 0x84000000ull, 0, 0, 1,    1,    1205, 2621, 1,   1,   16u),
    };
    assert(ops->canScanout(ops->context, layers, 4u));
    assert(ops->presentWithBackground(ops->context, layers, 4u, 0u, false, nullptr));

    /* Verify VIG0 got scaled 1206x2622 -> 1080x2400 with exact caihong pixel-center InitPhase & opMode. */
    const uint32_t vig0 = sm8550_dpu9::vigBase(0u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppOutSize) == ((2400u << 16) | 1080u));
    assert(hw.rdMdp(vig0 + 0x0a90u) == 0x00021dddu);
    assert(hw.rdMdp(vig0 + 0x0a94u) == 0x0001bae1u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppQseed4OpMode) == (1u | (3u << 16) | (1u << 14) | (1u << 10) | (1u << 29)));

    /* Fix #6: Cropped RGB stride check MUST reject (sx + sw) * bpp > stride! */
    native_dpu::LayerDesc badCrop = makeRgbLayer(0x14000000u, 0x85000000ull,
                                                 100u, 0u, 200u, 100u, 0u, 0u, 200u, 100u, 800u);
    assert(!ops->canScanout(ops->context, &badCrop, 1u));
    badCrop.stride = 1200u; /* (100 + 200) * 4 == 1200 -> valid! */
    assert(ops->canScanout(ops->context, &badCrop, 1u));
    ops->stop(ops->context);
}

void testCsc10Fp16AndPipeTransitions() {
    MockDpuHw hw;
    hw.seedBootState(true);
    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);
    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();
    assert(ops->start(ops->context, 1080u, 2400u, 120u));

    /* 1. Present 1:1 unscaled NV12 video on VIG0 -> full CSC10 (+0x1a00..+0x1a44), unpack=0x201, QSEED4 half-res UV. */
    native_dpu::LayerDesc vid{};
    vid.active = true;
    vid.format = native_dpu::kFmtNv12Video;
    vid.stride = 1088u;
    vid.iova = 0x50000000u;
    vid.geom = {0, 0, 1080, 1920, 0, 0, 1080, 1920};
    vid.video = {0u, 1088u * 1920u, 1088u, 1088u, 1088u * 1920u * 3u / 2u, 709u, false, false, 0u};
    vid.surface = {0x90000000ull, 0x90010000ull, 0x90020000ull, vid.iova, 512u, 1u, 0ull};
    assert(ops->presentWithBackground(ops->context, &vid, 1u, 0u, false, nullptr));

    const uint32_t vig0 = sm8550_dpu9::vigBase(0u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrcUnpackPat) == 0x201u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppCsc10Offset) == 3u);
    assert(hw.rdMdp(vig0 + 0x1a18u) == ((64u << 16) | 940u));  /* preClamp Y */
    assert(hw.rdMdp(vig0 + 0x1a1cu) == ((64u << 16) | 960u));  /* preClamp Cb */
    assert(hw.rdMdp(vig0 + 0x1a24u) == 1023u);                 /* postClamp */
    assert(hw.rdMdp(vig0 + 0x1a30u) == 0xffc0u);               /* preBias Y (video range) */
    assert(hw.rdMdp(vig0 + 0x1a34u) == 0xfe00u);               /* preBias Cb */
    assert(hw.rdMdp(vig0 + 0x1a3cu) == 0u);                    /* postBias */
    assert(hw.rdMdp(vig0 + 0x0a18u) == (1u << 20));            /* UV phase step = step/2 */
    assert(hw.rdMdp(vig0 + 0x0a44u) == ((960u << 16) | 540u)); /* UV src size = src/2 */
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppQseed4OpMode) == (1u | (3u << 16) | (1u << 14) | (1u << 12) | (3u << 24)));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc0Addr) == vid.iova + vid.video.yBase);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc1Addr) == vid.iova + vid.video.uvBase);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc2Addr) == 0u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc3Addr) == 0u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrcYstride0) == ((1088u << 16) | 1088u));

    /* 1b. Reject malformed YUV+UBWC layer (matches ShengDpu9Backend::validateAndPlan). */
    native_dpu::LayerDesc badVidUbwc = vid;
    badVidUbwc.ubwc = {true, 4096u, 1024u, 64u, 4096u + 1920u * 1024u};
    assert(!ops->canScanout(ops->context, &badVidUbwc, 1u));

    /* 1c. Present 10-bit P010 full-range ('xf20') -> DX format (no NON_DX bit 14), full-range preClamp=1023, preBias Y=0. */
    native_dpu::LayerDesc p010 = vid;
    p010.format = native_dpu::kFmtP010Full;
    p010.stride = 2176u;
    p010.video = {0u, 2176u * 1920u, 2176u, 2176u, 2176u * 1920u * 3u / 2u, 2020u, true, true, 0u};
    assert(ops->presentWithBackground(ops->context, &p010, 1u, 0u, false, nullptr));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrcYstride0) == ((2176u << 16) | 2176u));
    assert(hw.rdMdp(vig0 + 0x1a18u) == 1023u); /* full-range preClamp Y */
    assert(hw.rdMdp(vig0 + 0x1a30u) == 0u);    /* full-range preBias Y */
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppQseed4OpMode) == (1u | (3u << 16) | (1u << 12) | (3u << 24))); /* isDx=true -> bit 14 clear */

    /* 2. Switch VIG0 to FP16 Linear ('RGhA', Transfer::Linear=1) -> CSC10 MUST clear (+0x1a00=0) and FP16 enable (+0x200=1<<4). */
    native_dpu::LayerDesc fp16 = makeRgbLayer(0x51000000u, 0x91000000ull, 0, 0, 1080, 2400,
                                              0, 0, 1080, 2400, 1080 * 8u, native_dpu::kFmtRgba16f, 1u);
    assert(ops->presentWithBackground(ops->context, &fp16, 1u, 0u, false, nullptr));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppCsc10Offset) == 0u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppFp16Rec0Offset) == (1u << 4));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppQseed4OpMode) == 0u);

    /* 3. Switch VIG0 to BGRA8 -> FP16 MUST clear (+0x200=0). */
    native_dpu::LayerDesc bgra = makeRgbLayer(0x52000000u, 0x92000000ull, 0, 0, 1080, 2400,
                                              0, 0, 1080, 2400, 1080 * 4u);
    assert(ops->presentWithBackground(ops->context, &bgra, 1u, 0u, false, nullptr));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppFp16Rec0Offset) == 0u);
    ops->stop(ops->context);
}

void testScanoutBusyThreeStageHandoffAndBlank() {
    MockDpuHw hw;
    hw.seedBootState(true);
    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);
    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();
    assert(ops->start(ops->context, 1080u, 2400u, 120u));
    hw.keepCtlFlushPending = true;

    const uint64_t compA = 0xA0000000ull, anchorA = 0xA1000000ull;
    const uint64_t compB = 0xB0000000ull, anchorB = 0xB1000000ull;

    /* Reserve Frame A before GPU fence -> busy for both compA and anchorA. */
    native_dpu::SurfaceKey prepA = {compA, compA + 0x1000, compA + 0x2000, 0x10000000u, 64u, 1u, anchorA};
    ops->reserveScanout(ops->context, &prepA, 1u);
    assert(ops->scanoutBusy(ops->context, compA));
    assert(ops->scanoutBusy(ops->context, anchorA));

    /* Present Frame A -> armed (CTL_FLUSH still pending) -> still busy. */
    native_dpu::LayerDesc lA = makeRgbLayer(0x10000000u, compA, 0, 0, 1080, 2400, 0, 0, 1080, 2400, 1080 * 4u);
    lA.surface.anchorPa = anchorA;
    assert(ops->presentWithBackground(ops->context, &lA, 1u, 0u, false, nullptr));
    assert(ops->scanoutBusy(ops->context, compA));
    assert(ops->scanoutBusy(ops->context, anchorA));
    assert(!ops->pollLatched(ops->context, nullptr));

    /* Hardware latches Frame A -> promoted armed -> shown! */
    hw.mdp[(sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush) / 4u] = 0u;
    assert(ops->pollLatched(ops->context, nullptr));
    assert(ops->scanoutBusy(ops->context, compA));
    assert(ops->scanoutBusy(ops->context, anchorA));

    /* Reserve & present Frame B BEFORE Frame B latches -> BOTH Frame A (shown!) AND Frame B (armed!) MUST be busy! */
    native_dpu::SurfaceKey prepB = {compB, compB + 0x1000, compB + 0x2000, 0x14000000u, 64u, 2u, anchorB};
    ops->reserveScanout(ops->context, &prepB, 1u);
    assert(ops->scanoutBusy(ops->context, compA));
    assert(ops->scanoutBusy(ops->context, compB));
    assert(ops->scanoutBusy(ops->context, anchorB));

    native_dpu::LayerDesc lB = makeRgbLayer(0x14000000u, compB, 0, 0, 1080, 2400, 0, 0, 1080, 2400, 1080 * 4u);
    lB.surface.anchorPa = anchorB;
    assert(ops->presentWithBackground(ops->context, &lB, 1u, 0u, true, nullptr));
    assert(ops->scanoutBusy(ops->context, compA));
    assert(ops->scanoutBusy(ops->context, anchorA));
    assert(ops->scanoutBusy(ops->context, compB));
    assert(ops->scanoutBusy(ops->context, anchorB));
    assert(!ops->pollLatched(ops->context, nullptr));

    /* Latch Frame B -> Frame A released (callback fires!), Frame B remains shown busy! */
    const uint32_t relBefore = hw.scanoutReleasedCalls;
    hw.mdp[(sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush) / 4u] = 0u;
    assert(ops->pollLatched(ops->context, nullptr));
    assert(hw.scanoutReleasedCalls == relBefore + 1u);
    assert(!ops->scanoutBusy(ops->context, compA));
    assert(!ops->scanoutBusy(ops->context, anchorA));
    assert(ops->scanoutBusy(ops->context, compB));
    assert(ops->scanoutBusy(ops->context, anchorB));

    /* Fix #10: blank(true) suspends VBlank, detaches pipes, flushes removed pipes, clears busy! */
    assert(ops->blank(ops->context, true));
    assert(hw.vbSuspendCalls == 1u && !hw.lastVbResetTe);
    assert(hw.rdMdp(sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFetchPipeActive) == 0u);
    assert((hw.rdMdp(sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlLayer0) & (1u << 24)) != 0u);
    assert((hw.lastCtlFlush & (1u << 17)) != 0u);
    assert((hw.lastCtlFlush & (1u << 6)) != 0u);
    assert((hw.lastCtlFlush & sm8550_dpu9::rm::ctlFlushBit(0u)) != 0u);
    assert(!ops->scanoutBusy(ops->context, compB));
    assert(!ops->scanoutBusy(ops->context, anchorB));

    assert(ops->blank(ops->context, false));
    assert(hw.vbResumeCalls == 1u);
    ops->stop(ops->context);
}

void testUbwcGatingMetaErrorAnd16Slots() {
    /* 1. When DEC_HW_VER is invalid -> ubwcReady == false -> UBWC layer MUST be rejected! */
    MockDpuHw hw;
    hw.seedBootState(false);
    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);
    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();
    assert(ops->start(ops->context, 1080u, 2400u, 120u));
    assert(!native_dpu_ubwc_ready());

    native_dpu::LayerDesc ubwcL = makeRgbLayer(0x60000000u, 0xC0000000ull, 0, 0, 256, 256, 0, 0, 256, 256, 1024u);
    ubwcL.ubwc = {true, 4096u, 1024u, 64u, 4096u + 256u * 1024u};
    assert(!ops->canScanout(ops->context, &ubwcL, 1u));
    assert(!ops->presentWithBackground(ops->context, &ubwcL, 1u, 0u, false, nullptr));
    ops->stop(ops->context);

    /* 2. When ubwcReady == true -> UBWC succeeds AND both 0x12c (meta) + 0x138 (data) errors are observed & W1C cleared! */
    hw.seedBootState(true);
    qcom_dpu9_fuxi_host_reset(&io);
    assert(ops->start(ops->context, 1080u, 2400u, 120u));
    assert(native_dpu_ubwc_ready());

    assert(ops->presentWithBackground(ops->context, &ubwcL, 1u, 0u, false, nullptr));
    const uint32_t vig0 = sm8550_dpu9::vigBase(0u);
    hw.mdp[(vig0 + sm8550_dpu9::kSsppUbwcErrorStatus) / 4u] = 0x00000005u;
    hw.mdp[(vig0 + QCOM_DPU9_SSPP_UBWC_META_ERR) / 4u]      = 0x00000009u;
    const uint32_t dataW1cBefore = hw.ubwcDataW1cCount;
    const uint32_t metaW1cBefore = hw.ubwcMetaW1cCount;
    assert(ops->presentWithBackground(ops->context, &ubwcL, 1u, 0u, true, nullptr));
    assert(hw.ubwcDataW1cCount > dataW1cBefore);
    assert(hw.ubwcMetaW1cCount > metaW1cBefore);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppUbwcErrorStatus) == 0u);
    assert(hw.rdMdp(vig0 + QCOM_DPU9_SSPP_UBWC_META_ERR) == 0u);
    assert(native_dpu9_ubwc_diag[6] >= 2u); /* both data and meta error events counted */

    /* 3. kScanoutMaxSlots = 16 -> slot 11 works! */
    native_dpu_set_scanout_slot(11u, 0xDEAD0000ull);
    assert(native_adreno_is_dpu_scanout_surface(0xDEAD0000ull));
    native_dpu_set_scanout_slot(11u, 0ull);
    assert(!native_adreno_is_dpu_scanout_surface(0xDEAD0000ull));

    /* 4. native_dpu_query_ubwc_surface returns exact registered UBWC metadata! */
    int dummyComp = 0;
    assert(native_adreno_note_ubwc_companion(0xCAFE0000ull, &dummyComp, 4096u + 256u * 1024u, 4096u, 1024u, 64u));
    uint32_t qTot = 0, qOff = 0, qPitch = 0, qFlag = 0;
    assert(native_dpu_query_ubwc_surface(0xCAFE0000ull, &qTot, &qOff, &qPitch, &qFlag));
    assert(qTot == 4096u + 256u * 1024u && qOff == 4096u && qPitch == 1024u && qFlag == 64u);
    native_adreno_clear_ubwc_by_companion(&dummyComp);
    assert(!native_dpu_query_ubwc_surface(0xCAFE0000ull, nullptr, nullptr, nullptr, nullptr));
    ops->stop(ops->context);
}

struct MockDsiLock {
    int depth = 0;
    uint32_t lockCalls = 0u;
    uint32_t unlockCalls = 0u;
};

void cbDsiLock(void *c) {
    auto *l = static_cast<MockDsiLock *>(c);
    assert(l->depth == 0);
    ++l->depth;
    ++l->lockCalls;
}

void cbDsiUnlock(void *c) {
    auto *l = static_cast<MockDsiLock *>(c);
    assert(l->depth == 1);
    --l->depth;
    ++l->unlockCalls;
}

void testKickoffCtl0SerializationHookAndFlushPending() {
    MockDpuHw hw;
    hw.seedBootState(true);
    MockDsiLock dsiLock;
    hw.assertDsiLockDepth = &dsiLock.depth;

    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);
    qcom_dpu9_fuxi_host_set_dsi_lock(cbDsiLock, cbDsiUnlock, &dsiLock);

    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();
    assert(ops->start(ops->context, 1080u, 2400u, 120u));
    assert(dsiLock.depth == 0);
    assert(!qcom_dpu9_fuxi_host_ctl0_flush_pending(nullptr));

    /* Hold CTL_0_FLUSH pending: kickoffCtl0 must hold shared DSI lock across CTL_FLUSH + CTL_START,
     * and ctl0_flush_pending() must report true until hardware clears CTL_0_FLUSH on TE! */
    hw.keepCtlFlushPending = true;
    native_dpu::LayerDesc frame = makeRgbLayer(0x10000000u, 0x80000000ull, 0, 0, 1080, 2400,
                                               0, 0, 1080, 2400, 1080 * 4u);
    assert(ops->presentWithBackground(ops->context, &frame, 1u, 0u, false, nullptr));
    assert(dsiLock.depth == 0);
    assert(hw.lockedKickoffs == 1u);
    assert(qcom_dpu9_fuxi_host_ctl0_flush_pending(nullptr));

    /* Fast-flip also serializes kickoffCtl0 under the shared DSI lock. */
    frame.iova = 0x11000000u;
    assert(ops->presentWithBackground(ops->context, &frame, 1u, 0u, true, nullptr));
    assert(dsiLock.depth == 0);
    assert(hw.lockedKickoffs == 2u);
    assert(qcom_dpu9_fuxi_host_ctl0_flush_pending(nullptr));

    /* Hardware latches CTL_0_FLUSH on TE -> ctl0_flush_pending() clears to false. */
    hw.mdp[(sm8550_dpu9::ctlBase(0u) + sm8550_dpu9::kCtlFlush) / 4u] = 0u;
    assert(!qcom_dpu9_fuxi_host_ctl0_flush_pending(nullptr));
    assert(ops->pollLatched(ops->context, nullptr));

    /* Blank keeps kickoffCtl0 locked and sets blanked=true so wake DCS commands are never blocked. */
    assert(ops->blank(ops->context, true));
    assert(dsiLock.depth == 0);
    assert(hw.lockedKickoffs == 3u);
    assert(!qcom_dpu9_fuxi_host_ctl0_flush_pending(nullptr));

    ops->stop(ops->context);
    assert(dsiLock.depth == 0);
    assert(dsiLock.lockCalls == dsiLock.unlockCalls && dsiLock.lockCalls >= 5u);
}

} // namespace

void testTwoLayerVideoAndBgraOverlay() {
    MockDpuHw hw;
    hw.seedBootState(true);
    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);
    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();
    /* V57AP virtual canvas 1206x2622 -> Samsung E6 1080x2400 (matches inline YouTube in Safari). */
    assert(ops->start(ops->context, 1206u, 2622u, 120u));

    const uint32_t ctl = sm8550_dpu9::ctlBase(0u);
    const uint32_t vig0 = sm8550_dpu9::vigBase(0u);
    const uint32_t dma0 = sm8550_dpu9::dmaBase(0u);
    const uint32_t lm0 = sm8550_dpu9::lmBase(0u);
    constexpr uint32_t kCtlFlushCtl = 1u << 17;
    constexpr uint32_t kCtlFlushLm0 = 1u << 6;
    const uint32_t flushVig0 = sm8550_dpu9::rm::ctlFlushBit(0u);
    const uint32_t flushDma0 = sm8550_dpu9::rm::ctlFlushBit(4u);
    const uint32_t fetchVig0 = sm8550_dpu9::rm::fetchActiveBit(0u);
    const uint32_t fetchDma0 = sm8550_dpu9::rm::fetchActiveBit(4u);

    /* 1. Start with 1-layer fullscreen BGRA on VIG0 (normal Safari UI). */
    native_dpu::LayerDesc soloBgra = makeRgbLayer(0x10000000u, 0x80000000ull, 0, 0, 1206, 2622,
                                                  0, 0, 1206, 2622, 1206 * 4u);
    assert(ops->presentWithBackground(ops->context, &soloBgra, 1u, 0xff000000u, false, nullptr));
    assert((hw.rdMdp(ctl + sm8550_dpu9::kCtlLayer0) & ~QCOM_DPU9_CTL_BORDER_EN) == 5u);
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlFetchPipeActive) == fetchVig0);
    assert((hw.lastCtlFlush & (kCtlFlushCtl | kCtlFlushLm0 | flushVig0)) ==
           (kCtlFlushCtl | kCtlFlushLm0 | flushVig0));
    assert(native_dpu9_stats[3] == 1);

    /* 2. Transition 1-layer -> 2-layer on V57AP 1206x2622 -> 1080x2400:
     *    L0 = partial-rect '420v' video (VIG0@5), L1 = fullscreen scaled BGRA UI overlay (VIG1@6). */
    const uint32_t vig1 = sm8550_dpu9::vigBase(1u);
    const uint32_t flushVig1 = sm8550_dpu9::rm::ctlFlushBit(1u);
    const uint32_t fetchVig1 = sm8550_dpu9::rm::fetchActiveBit(1u);
    native_dpu::LayerDesc two[2]{};
    two[0].active = true;
    two[0].format = native_dpu::kFmtNv12Video;
    two[0].stride = 1280u;
    two[0].iova = 0x50000000u;
    two[0].geom = {0, 0, 1280, 720, 0, 480, 1206, 678};
    two[0].video = {0u, 1280u * 720u, 1280u, 1280u, 1280u * 720u * 3u / 2u, 709u, false, false, 0u};
    two[0].surface = {0x90000000ull, 0x90010000ull, 0x90020000ull, two[0].iova, 360u, 1u, 0ull};
    two[1] = makeRgbLayer(0x20000000u, 0x81000000ull, 0, 0, 1206, 2622,
                          0, 0, 1206, 2622, 1206 * 4u);
    assert(ops->canScanout(ops->context, two, 2u));
    assert(ops->presentWithBackground(ops->context, two, 2u, 0xff000000u, true, nullptr));
    assert(native_dpu9_stats[3] == 2 && native_dpu9_stats[2] == 0);
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlLayer0) == (QCOM_DPU9_CTL_BORDER_EN | (5u << 0) | (6u << 3)));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlFetchPipeActive) == (fetchVig0 | fetchVig1));
    assert((hw.lastCtlFlush & (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushVig1)) ==
           (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushVig1));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppCsc10Offset) == 3u);
    assert(hw.rdMdp(vig1 + sm8550_dpu9::kSsppSrc0Addr) == two[1].iova);
    assert(hw.rdMdp(vig1 + sm8550_dpu9::kSsppSrc1Addr) == 0u);
    assert(hw.rdMdp(vig1 + sm8550_dpu9::kSsppOutSize) == ((2400u << 16) | 1080u));
    assert(hw.rdMdp(vig1 + sm8550_dpu9::kSsppQseed4OpMode) == (1u | (3u << 16) | (1u << 14) | (1u << 10) | (1u << 29)));
    /* Fast-flip on 1206x2622 updates both VIG0 and VIG1 without CTL_FLUSH_CTL. */
    two[0].iova = 0x51000000u;
    two[1].iova = 0x21000000u;
    assert(ops->presentWithBackground(ops->context, two, 2u, 0xff000000u, true, nullptr));
    assert(native_dpu9_stats[2] == 1 && native_dpu9_stats[3] == 2);
    assert((hw.lastCtlFlush & (flushVig0 | flushVig1)) == (flushVig0 | flushVig1));
    assert((hw.lastCtlFlush & kCtlFlushCtl) == 0u);
    /* Transition back 2-layer -> 1-layer BGRA (App Switcher): VIG1 detached, CTL_FLUSH_CTL set, VIG0 CSC10 cleared! */
    soloBgra.iova = 0x12000000u;
    assert(ops->presentWithBackground(ops->context, &soloBgra, 1u, 0xff000000u, true, nullptr));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlLayer0) == (QCOM_DPU9_CTL_BORDER_EN | 5u));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlFetchPipeActive) == fetchVig0);
    assert((hw.lastCtlFlush & (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushVig1)) ==
           (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushVig1));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppCsc10Offset) == 0u);
    assert(hw.rdMdp(vig1 + sm8550_dpu9::kSsppQseed4OpMode) == 0u);
    ops->stop(ops->context);

    /* Panel-native 1080x2400 canvas: L0 = partial-rect '420v' video (VIG0@5), L1 = fullscreen BGRA UI (DMA0@6). */
    hw.seedBootState(true);
    qcom_dpu9_fuxi_host_reset(&io);
    assert(ops->start(ops->context, 1080u, 2400u, 120u));

    soloBgra = makeRgbLayer(0x10000000u, 0x80000000ull, 0, 0, 1080, 2400,
                            0, 0, 1080, 2400, 1080 * 4u);
    assert(ops->presentWithBackground(ops->context, &soloBgra, 1u, 0xff000000u, true, nullptr));
    assert(native_dpu9_stats[3] == 1 && native_dpu9_stats[2] == 0);
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlFetchPipeActive) == fetchVig0);
    assert((hw.lastCtlFlush & kCtlFlushCtl) != 0u);

    two[0].geom = {0, 0, 1280, 720, 0, 480, 1080, 608};
    two[1] = makeRgbLayer(0x20000000u, 0x81000000ull, 0, 0, 1080, 2400,
                          0, 0, 1080, 2400, 1080 * 4u);
    assert(ops->canScanout(ops->context, two, 2u));
    assert(ops->presentWithBackground(ops->context, two, 2u, 0xff000000u, true, nullptr));
    /* Layout changed -> MUST full-program (NOT fastFlip) and assert CTL_FLUSH_MASK_CTL (1<<17)! */
    assert(native_dpu9_stats[3] == 2 && native_dpu9_stats[2] == 0);
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlLayer0) == (QCOM_DPU9_CTL_BORDER_EN | (5u << 0) | (6u << 18)));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlLayerExt0) == 0u);
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlFetchPipeActive) == (fetchVig0 | fetchDma0));
    assert((hw.lastCtlFlush & (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushDma0)) ==
           (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushDma0));
    /* Verify VIG0 video & DMA0 BGRA registers + LM_0 stages 4 & 5 blend config. */
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc0Addr) == two[0].iova + two[0].video.yBase);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc1Addr) == two[0].iova + two[0].video.uvBase);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppOutSize) == ((608u << 16) | 1080u));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppOutXy) == (480u << 16));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppCsc10Offset) == 3u);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrc0Addr) == two[1].iova);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrc1Addr) == 0u);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrc2Addr) == 0u);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrc3Addr) == 0u);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrcFormat) == 0x000237ffu);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrcUnpackPat) == 0x03020001u);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrcYstride0) == 1080u * 4u);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppOutSize) == ((2400u << 16) | 1080u));
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppOutXy) == 0u);
    assert(hw.rdMdp(dma0 + QCOM_DPU9_SSPP_MULTIRECT_OP) == 0u);
    assert(hw.rdMdp(lm0 + 0x20u + 4u * 0x18u) == 0x00000600u);
    assert(hw.rdMdp(lm0 + 0x20u + 4u * 0x18u + 4u) == 0x00ff0000u);
    assert(hw.rdMdp(lm0 + 0x20u + 5u * 0x18u) == 0x00000600u);
    assert(hw.rdMdp(lm0 + 0x20u + 5u * 0x18u + 4u) == 0x00ff0000u);

    /* 3. Same-layout fast-flip updates BOTH VIG0 (Y+UV) and DMA0 (BGRA, SRC1..3=0). */
    two[0].iova = 0x52000000u;
    two[1].iova = 0x22000000u;
    assert(ops->presentWithBackground(ops->context, two, 2u, 0xff000000u, true, nullptr));
    assert(native_dpu9_stats[2] == 1 && native_dpu9_stats[3] == 2);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc0Addr) == two[0].iova + two[0].video.yBase);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc1Addr) == two[0].iova + two[0].video.uvBase);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrc0Addr) == two[1].iova);
    assert(hw.rdMdp(dma0 + sm8550_dpu9::kSsppSrc1Addr) == 0u);
    assert((hw.lastCtlFlush & (flushVig0 | flushDma0)) == (flushVig0 | flushDma0));
    assert((hw.lastCtlFlush & kCtlFlushCtl) == 0u);

    /* 4. Reverse Z-order: L0 = fullscreen BGRA (DMA0@5), L1 = partial-rect '420v' video (VIG0@6). */
    native_dpu::LayerDesc rev[2] = {two[1], two[0]};
    assert(ops->canScanout(ops->context, rev, 2u));
    assert(ops->presentWithBackground(ops->context, rev, 2u, 0xff000000u, true, nullptr));
    assert(native_dpu9_stats[3] == 3);
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlLayer0) == (QCOM_DPU9_CTL_BORDER_EN | (5u << 18) | (6u << 0)));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlFetchPipeActive) == (fetchVig0 | fetchDma0));
    assert((hw.lastCtlFlush & (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushDma0)) ==
           (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushDma0));

    /* 5. 26C5035r underlay slot layout: {inactive, BGRA UI, '420v' video, inactive} -> video VIG0@5, UI DMA0@6. */
    native_dpu::LayerDesc underlay[4]{};
    underlay[1] = two[1];
    underlay[2] = two[0];
    assert(ops->canScanout(ops->context, underlay, 4u));
    assert(ops->presentWithBackground(ops->context, underlay, 4u, 0xff000000u, true, nullptr));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlLayer0) == (QCOM_DPU9_CTL_BORDER_EN | (5u << 0) | (6u << 18)));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlFetchPipeActive) == (fetchVig0 | fetchDma0));
    assert((hw.lastCtlFlush & kCtlFlushCtl) != 0u);

    /* 6. Transition 2-layer -> 1-layer BGRA (App Switcher): DMA0 detached, VIG0 CSC10 & SRC1..3 cleared, CTL_FLUSH_CTL set! */
    soloBgra.iova = 0x15000000u;
    assert(ops->presentWithBackground(ops->context, &soloBgra, 1u, 0xff000000u, true, nullptr));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlLayer0) == (QCOM_DPU9_CTL_BORDER_EN | 5u));
    assert(hw.rdMdp(ctl + sm8550_dpu9::kCtlFetchPipeActive) == fetchVig0);
    assert((hw.lastCtlFlush & (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushDma0)) ==
           (kCtlFlushCtl | kCtlFlushLm0 | flushVig0 | flushDma0));
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppCsc10Offset) == 0u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc0Addr) == soloBgra.iova);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc1Addr) == 0u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc2Addr) == 0u);
    assert(hw.rdMdp(vig0 + sm8550_dpu9::kSsppSrc3Addr) == 0u);
    ops->stop(ops->context);

    /* 7. Zero UEFI QoS snapshot on VIG0 must NOT clobber non-zero reset defaults on DMA0. */
    hw.seedBootState(true);
    hw.mdp[(vig0 + 0x0060u) / 4u] = 0u;
    hw.mdp[(vig0 + 0x0064u) / 4u] = 0u;
    hw.mdp[(vig0 + 0x006cu) / 4u] = 0u;
    hw.mdp[(vig0 + 0x0074u) / 4u] = 0u;
    hw.mdp[(vig0 + 0x0078u) / 4u] = 0u;
    hw.mdp[(vig0 + 0x0134u) / 4u] = 0u;
    hw.mdp[(vig0 + 0x0330u) / 4u] = 0u;
    hw.mdp[(dma0 + 0x0060u) / 4u] = 0xdead0001u;
    hw.mdp[(dma0 + 0x0330u) / 4u] = 0x00000007u;
    qcom_dpu9_fuxi_host_reset(&io);
    assert(ops->start(ops->context, 1080u, 2400u, 120u));
    assert(ops->presentWithBackground(ops->context, two, 2u, 0xff000000u, false, nullptr));
    assert(hw.rdMdp(dma0 + 0x0060u) == 0xdead0001u);
    assert(hw.rdMdp(dma0 + 0x0330u) == 0x00000007u);
    ops->stop(ops->context);
}

void testFrameCounterVblankIrqWrapAndGating() {
    MockDpuHw hw;
    hw.seedBootState(true);
    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);
    const NativeDpuBackendOps *ops = qcom_dpu9_fuxi_backend_ops();

    const uint32_t intCntOff = (QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_INT_COUNT) / 4u;

    /* 1. Null context and stopped state MUST return 0 (unavailable). */
    assert(ops->frameCounter(nullptr) == 0u);
    assert(ops->frameCounter(ops->context) == 0u);

    /* 1b. Missing vblank_irq_count callback returns 0 cleanly. */
    qcom_dpu9_fuxi_host_io_t noVbIo = io;
    noVbIo.vblank_irq_count = nullptr;
    qcom_dpu9_fuxi_host_reset(&noVbIo);
    assert(ops->start(ops->context, 1080u, 2400u, 120u));
    assert(ops->frameCounter(ops->context) == 0u);
    ops->stop(ops->context);

    /* 2. Started & armed, but before first RD_PTR TE IRQ (irq_count == 0):
     *    MUST return 0u even with INTF_TEAR_CHECK_EN==1 and frozen [31:16]==0
     *    (NEVER returns frozen 0x10000u that stalls NativeLegacyDisplay 50 ms!). */
    qcom_dpu9_fuxi_host_reset(&io);
    assert(ops->start(ops->context, 1080u, 2400u, 120u));
    hw.mdp[intCntOff] = 0x00000123u;
    assert(ops->frameCounter(ops->context) == 0u);

    /* 3. Real Xiaomi 13 live-silicon model: INTF_TEAR_INT_COUNT_VAL[31:16] stays frozen at 0
     *    while scanline [15:0] sweeps across the frame; frameCounter MUST stay constant within
     *    a single TE period and advance by +1 on each real RD_PTR TE ISR! */
    hw.fireVblankIrq();
    const uint32_t fc1 = ops->frameCounter(ops->context);
    assert(fc1 == 0x80000001u);
    hw.mdp[intCntOff] = 0x00000001u;
    assert(ops->frameCounter(ops->context) == fc1);
    hw.mdp[intCntOff] = 0x00000500u;
    assert(ops->frameCounter(ops->context) == fc1);
    hw.mdp[intCntOff] = 0x00000960u;
    assert(ops->frameCounter(ops->context) == fc1);
    hw.mdp[intCntOff] = 0x0000ffffu;
    assert(ops->frameCounter(ops->context) == fc1);

    /* Next real 120 Hz RD_PTR TE interrupt advances counter by +1 even with [31:16]==0! */
    hw.fireVblankIrq();
    const uint32_t fc2 = ops->frameCounter(ops->context);
    assert(fc2 == 0x80000002u);
    assert(fc2 != fc1);

    /* 4. Disarmed VBlank IRQ returns 0u (safe CTL_FLUSH fallback); re-arming restores live counter. */
    qcom_dpu9_cmd_vblank_arm(&hw.vb, false);
    assert(ops->frameCounter(ops->context) == 0u);
    qcom_dpu9_cmd_vblank_arm(&hw.vb, true);
    assert(ops->frameCounter(ops->context) == fc2);

    /* 5. Suspended VBlank IRQ returns 0u; resuming while fresh restores counter. */
    qcom_dpu9_cmd_vblank_suspend(&hw.vb);
    assert(ops->frameCounter(ops->context) == 0u);
    qcom_dpu9_cmd_vblank_resume(&hw.vb);
    assert(ops->frameCounter(ops->context) == fc2);

    /* 6. Blanked display returns 0u; waking after sleep (> max_age_abs) stays 0u during wake edge
     *    until the first fresh post-wake RD_PTR TE interrupt fires! */
    assert(ops->blank(ops->context, true));
    assert(ops->frameCounter(ops->context) == 0u);
    hw.nowTicks += MockDpuHw::kStaleMaxAgeTicks + 1000ull;
    assert(ops->blank(ops->context, false));
    assert(ops->frameCounter(ops->context) == 0u);
    hw.fireVblankIrq();
    assert(ops->frameCounter(ops->context) == 0x80000003u);

    /* 7. Stale TE (4+ missed 120 Hz TE periods without suspend) drops to 0u before 50 ms latch timeout;
     *    next real TE interrupt immediately revives it. */
    hw.nowTicks += MockDpuHw::kStaleMaxAgeTicks;
    assert(ops->frameCounter(ops->context) == 0x80000003u); /* inclusive boundary still fresh */
    hw.nowTicks += 1ull;
    assert(ops->frameCounter(ops->context) == 0u); /* stale -> fallback to CTL_FLUSH */
    hw.fireVblankIrq();
    assert(ops->frameCounter(ops->context) == 0x80000004u);

    /* 8. Faulted VBlank IRQ returns 0u. */
    __atomic_store_n(&hw.vb.faulted, 1u, __ATOMIC_RELEASE);
    assert(ops->frameCounter(ops->context) == 0u);
    __atomic_store_n(&hw.vb.faulted, 0u, __ATOMIC_RELEASE);
    assert(ops->frameCounter(ops->context) == 0x80000004u);

    /* 9. 31-bit wrap (0x7fffffff -> 0x80000000 -> 0x80000001) & 32-bit wrap via real ISR MUST NEVER return 0u! */
    __atomic_store_n(&hw.vb.irq_count, 0x7ffffffeull, __ATOMIC_RELEASE);
    hw.fireVblankIrq(); /* irq_count = 0x7fffffff */
    const uint32_t fcPreWrap = ops->frameCounter(ops->context);
    assert(fcPreWrap == 0xffffffffu);
    hw.fireVblankIrq(); /* irq_count = 0x80000000 */
    const uint32_t fcWrapZero = ops->frameCounter(ops->context);
    assert(fcWrapZero == 0x80000000u);
    assert(fcWrapZero != 0u && fcWrapZero != fcPreWrap);
    hw.fireVblankIrq(); /* irq_count = 0x80000001 */
    const uint32_t fcPostWrap = ops->frameCounter(ops->context);
    assert(fcPostWrap == 0x80000001u);
    assert(fcPostWrap != fcWrapZero);

    __atomic_store_n(&hw.vb.irq_count, 0xfffffffeull, __ATOMIC_RELEASE);
    hw.fireVblankIrq(); /* irq_count = 0xffffffff */
    assert(ops->frameCounter(ops->context) == 0xffffffffu);
    hw.fireVblankIrq(); /* irq_count = 0x100000000 */
    assert(ops->frameCounter(ops->context) == 0x80000000u);

    /* 10. Stopped state returns 0u again. */
    ops->stop(ops->context);
    assert(ops->frameCounter(ops->context) == 0u);
}

struct MockUbwcCompanion {
    uint32_t retains = 0u;
    uint32_t releases = 0u;
    int liveRefs = 1; /* caller's own baseline ref */
};

struct MockUbwcHooks {
    int lockDepth = 0;
    uint32_t lockCalls = 0u;
    uint32_t unlockCalls = 0u;
    uint32_t totalRetains = 0u;
    uint32_t totalReleases = 0u;
};

static void cbUbwcLock(void *c) {
    auto *h = static_cast<MockUbwcHooks *>(c);
    assert(h->lockDepth == 0);
    ++h->lockDepth;
    ++h->lockCalls;
}

static void cbUbwcUnlock(void *c) {
    auto *h = static_cast<MockUbwcHooks *>(c);
    assert(h->lockDepth == 1);
    --h->lockDepth;
    ++h->unlockCalls;
}

static void cbUbwcRetain(void *c, void *comp) {
    auto *h = static_cast<MockUbwcHooks *>(c);
    /* Retain MUST run inside gUbwcLock so concurrent clear cannot release first. */
    assert(h->lockDepth == 1);
    auto *mc = static_cast<MockUbwcCompanion *>(comp);
    assert(mc != nullptr && mc->liveRefs > 0);
    ++mc->retains;
    ++mc->liveRefs;
    ++h->totalRetains;
}

static void cbUbwcRelease(void *c, void *comp) {
    auto *h = static_cast<MockUbwcHooks *>(c);
    /* Release MUST run OUTSIDE gUbwcLock (matching IOLock/IOMemoryDescriptor discipline). */
    assert(h->lockDepth == 0);
    auto *mc = static_cast<MockUbwcCompanion *>(comp);
    assert(mc != nullptr && mc->liveRefs > 1); /* registry ref must exist; catches any double-release! */
    ++mc->releases;
    --mc->liveRefs;
    ++h->totalReleases;
}

void testUbwcClearByAnchorAndRepair() {
    MockDpuHw hw;
    hw.seedBootState(true);
    const auto io = makeIo(hw);
    qcom_dpu9_fuxi_host_reset(&io);

    MockUbwcHooks hooks;
    qcom_dpu9_fuxi_host_set_ubwc_hooks(cbUbwcLock, cbUbwcUnlock, cbUbwcRetain, cbUbwcRelease, &hooks);

    const uint64_t anchorPa = 0xCAFE0000ull;
    const uint64_t otherAnchorPa = 0xBEEF0000ull;
    const uint32_t metaOff1 = 4096u, metaPitch1 = 1024u, metaFlag1 = 64u;
    const uint32_t metaTot1 = metaOff1 + 256u * metaPitch1;
    const uint32_t metaOff2 = 8192u, metaPitch2 = 2048u, metaFlag2 = 128u;
    const uint32_t metaTot2 = metaOff2 + 256u * metaPitch2;

    MockUbwcCompanion comp1{};
    MockUbwcCompanion comp2{};
    MockUbwcCompanion compOther{};

    /* 1. Pair (anchorPa, comp1): companion matches, gUbwcEntryCount == 1, comp1 retained once. */
    assert(native_adreno_note_ubwc_companion(anchorPa, &comp1, metaTot1, metaOff1, metaPitch1, metaFlag1));
    assert(native_dpu_ubwc_companion_matches(anchorPa, &comp1, true));
    assert(!native_dpu_ubwc_companion_matches(anchorPa, &comp2, true));
    assert(!native_dpu_ubwc_companion_matches(anchorPa, nullptr, false));
    assert(native_dpu9_ubwc_diag[8] == 1u);
    assert(comp1.retains == 1u && comp1.releases == 0u && comp1.liveRefs == 2);

    /* Confirm stale pairing blocks re-pairing to comp2 BEFORE anchor clear (live ssh_diag_10 root cause). */
    assert(!native_adreno_note_ubwc_companion(anchorPa, &comp2, metaTot2, metaOff2, metaPitch2, metaFlag2));
    assert(native_dpu9_ubwc_diag[8] == 1u);
    assert(comp2.retains == 0u && comp2.releases == 0u && comp2.liveRefs == 1);

    /* 2. Rotated linear write calls native_adreno_clear_ubwc_by_anchor(anchorPa):
     *    entry removed, companion_matches returns false for cur_active=true (and true for linear cur_active=false),
     *    gUbwcEntryCount == 0, comp1 released exactly once outside gUbwcLock. */
    native_adreno_clear_ubwc_by_anchor(anchorPa);
    assert(!native_dpu_ubwc_companion_matches(anchorPa, &comp1, true));
    assert(native_dpu_ubwc_companion_matches(anchorPa, nullptr, false));
    assert(!native_dpu_query_ubwc_surface(anchorPa, nullptr, nullptr, nullptr, nullptr));
    assert(native_dpu9_ubwc_diag[8] == 0u);
    assert(comp1.retains == 1u && comp1.releases == 1u && comp1.liveRefs == 1);
    assert(hooks.lockDepth == 0 && hooks.lockCalls == hooks.unlockCalls);

    /* 3. Immediately re-pair (anchorPa, comp2) (< 5s Portrait -> Landscape -> Portrait return):
     *    ubwcStoreEntry MUST succeed, gUbwcEntryCount == 1, matches comp2 with exact new metadata. */
    assert(native_adreno_note_ubwc_companion(anchorPa, &comp2, metaTot2, metaOff2, metaPitch2, metaFlag2));
    assert(native_dpu9_ubwc_diag[8] == 1u);
    assert(native_dpu_ubwc_companion_matches(anchorPa, &comp2, true));
    assert(!native_dpu_ubwc_companion_matches(anchorPa, &comp1, true));
    assert(!native_dpu_ubwc_companion_matches(anchorPa, nullptr, false));
    assert(comp2.retains == 1u && comp2.releases == 0u && comp2.liveRefs == 2);
    uint32_t qTot = 0u, qOff = 0u, qPitch = 0u, qFlag = 0u;
    assert(native_dpu_query_ubwc_surface(anchorPa, &qTot, &qOff, &qPitch, &qFlag));
    assert(qTot == metaTot2 && qOff == metaOff2 && qPitch == metaPitch2 && qFlag == metaFlag2);

    /* 4. Delayed freeBo(comp1) 5s later calls native_adreno_clear_ubwc_by_companion(&comp1):
     *    MUST be an idempotent no-op — comp2 stays intact, gUbwcEntryCount == 1, ZERO double-release! */
    native_adreno_clear_ubwc_by_companion(&comp1);
    assert(native_dpu_ubwc_companion_matches(anchorPa, &comp2, true));
    assert(native_dpu9_ubwc_diag[8] == 1u);
    assert(comp1.retains == 1u && comp1.releases == 1u && comp1.liveRefs == 1);
    assert(comp2.retains == 1u && comp2.releases == 0u && comp2.liveRefs == 2);
    assert(native_dpu_query_ubwc_surface(anchorPa, &qTot, &qOff, &qPitch, &qFlag));
    assert(qTot == metaTot2 && qOff == metaOff2 && qPitch == metaPitch2 && qFlag == metaFlag2);

    /* 5. Edge cases: anchor_pa == 0, non-existent anchor, multi-entry isolation, double-clear. */
    assert(native_adreno_note_ubwc_companion(otherAnchorPa, &compOther, metaTot1, metaOff1, metaPitch1, metaFlag1));
    assert(native_dpu9_ubwc_diag[8] == 2u);

    const uint32_t locksBeforeZero = hooks.lockCalls;
    native_adreno_clear_ubwc_by_anchor(0ull);
    assert(hooks.lockCalls == locksBeforeZero); /* returns immediately without locking */
    assert(native_dpu9_ubwc_diag[8] == 2u);

    native_adreno_clear_ubwc_by_anchor(0xDEAD0000ull); /* non-existent anchor */
    assert(native_dpu9_ubwc_diag[8] == 2u);
    assert(native_dpu_ubwc_companion_matches(anchorPa, &comp2, true));
    assert(native_dpu_ubwc_companion_matches(otherAnchorPa, &compOther, true));
    assert(comp2.releases == 0u && compOther.releases == 0u);

    /* Clearing anchorPa leaves otherAnchorPa completely untouched; double-clear is a safe no-op. */
    native_adreno_clear_ubwc_by_anchor(anchorPa);
    assert(native_dpu9_ubwc_diag[8] == 1u);
    assert(!native_dpu_ubwc_companion_matches(anchorPa, &comp2, true));
    assert(native_dpu_ubwc_companion_matches(otherAnchorPa, &compOther, true));
    assert(comp2.retains == 1u && comp2.releases == 1u && comp2.liveRefs == 1);
    assert(compOther.retains == 1u && compOther.releases == 0u && compOther.liveRefs == 2);

    native_adreno_clear_ubwc_by_anchor(anchorPa); /* second clear of same anchor */
    assert(native_dpu9_ubwc_diag[8] == 1u);
    assert(comp2.releases == 1u && comp2.liveRefs == 1);
    assert(native_dpu_ubwc_companion_matches(otherAnchorPa, &compOther, true));

    /* Clean up otherAnchorPa twice (once clears, second does not underflow count or double-release). */
    native_adreno_clear_ubwc_by_anchor(otherAnchorPa);
    assert(native_dpu9_ubwc_diag[8] == 0u);
    assert(compOther.retains == 1u && compOther.releases == 1u && compOther.liveRefs == 1);
    native_adreno_clear_ubwc_by_anchor(otherAnchorPa);
    assert(native_dpu9_ubwc_diag[8] == 0u);
    assert(compOther.releases == 1u && compOther.liveRefs == 1);

    /* 6. Re-pairing the SAME companion comp1 after anchor clear succeeds with balanced refcounts. */
    assert(native_adreno_note_ubwc_companion(anchorPa, &comp1, metaTot1, metaOff1, metaPitch1, metaFlag1));
    assert(native_dpu9_ubwc_diag[8] == 1u);
    assert(native_dpu_ubwc_companion_matches(anchorPa, &comp1, true));
    assert(comp1.retains == 2u && comp1.releases == 1u && comp1.liveRefs == 2);
    native_adreno_clear_ubwc_by_companion(&comp1);
    assert(native_dpu9_ubwc_diag[8] == 0u);
    assert(comp1.retains == 2u && comp1.releases == 2u && comp1.liveRefs == 1);

    /* 7. Direct UBWC surface (compDesc == nullptr, users == 2) cleared by anchor:
     *    clears slot, decrements count to 0, zero companion releases, later clear_ubwc_surface is a no-op. */
    const uint64_t directPa = 0xFACE0000ull;
    const uint32_t relBeforeDirect = hooks.totalReleases;
    assert(native_adreno_note_ubwc_surface(directPa, metaTot1, metaOff1, metaPitch1, metaFlag1));
    assert(native_adreno_note_ubwc_surface(directPa, metaTot1, metaOff1, metaPitch1, metaFlag1));
    assert(native_dpu9_ubwc_diag[8] == 1u);
    assert(native_dpu_ubwc_companion_matches(directPa, nullptr, true));
    native_adreno_clear_ubwc_by_anchor(directPa);
    assert(native_dpu9_ubwc_diag[8] == 0u);
    assert(!native_dpu_ubwc_companion_matches(directPa, nullptr, true));
    assert(hooks.totalReleases == relBeforeDirect);
    native_adreno_clear_ubwc_surface(directPa);
    assert(native_dpu9_ubwc_diag[8] == 0u);
    assert(hooks.totalReleases == relBeforeDirect);

    assert(hooks.lockDepth == 0 && hooks.lockCalls == hooks.unlockCalls);
    assert(hooks.totalRetains == hooks.totalReleases);
}

int main() {
    testV2OpsAndDefaults();
    testRec1Ext4LmBlendAndQosSnapshot();
    testVirtualCanvasScalingAndCroppedStride();
    testCsc10Fp16AndPipeTransitions();
    testScanoutBusyThreeStageHandoffAndBlank();
    testUbwcGatingMetaErrorAnd16Slots();
    testKickoffCtl0SerializationHookAndFlushPending();
    testTwoLayerVideoAndBgraOverlay();
    testFrameCounterVblankIrqWrapAndGating();
    testUbwcClearByAnchorAndRepair();
    std::puts("PASS: test_dpu9_fuxi_scanout (all 14 DPU 9.0 + RD_PTR VBlank frameCounter + UBWC anchor unpair + 2-layer video/BGRA + DSI0 kickoff serialization suites passed)");
    return 0;
}
