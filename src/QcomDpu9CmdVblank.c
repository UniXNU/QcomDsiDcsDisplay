// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "QcomDpu9CmdVblank.h"
#include "QcomDsiCmdDma.h"
#include "QcomSamsungE6Panel.h"

#include <string.h>

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>

#ifdef __cplusplus
extern "C" {
#endif
extern int armcpu_spi_attach(uint32_t intid, bool edge, void (*fn)(void *), void *ctx,
                             uint32_t *outCpu, uint64_t *outAffinity) __attribute__((weak_import));
#ifdef __cplusplus
}
#endif
#endif

static inline uint32_t vb_rd_mdss(const qcom_dpu9_cmd_vblank_t *vb, uint32_t off)
{
    return vb->io.rd_mdss(vb->io.cookie, off);
}

static inline uint32_t vb_rd_mdp(const qcom_dpu9_cmd_vblank_t *vb, uint32_t off)
{
    return vb->io.rd_mdp(vb->io.cookie, off);
}

static inline void vb_wr_mdp(const qcom_dpu9_cmd_vblank_t *vb, uint32_t off, uint32_t val)
{
    vb->io.wr_mdp(vb->io.cookie, off, val);
    if (vb->io.barrier) {
        vb->io.barrier(vb->io.cookie);
    }
}

bool qcom_dpu9_cmd_te_compute_120hz(
    uint32_t vdisplay,
    uint32_t vtotal,
    uint32_t vsync_clk_hz,
    uint32_t te_pin_select,
    qcom_dpu9_cmd_te_config_t *out)
{
    if (!out || !vdisplay || vtotal < vdisplay || !vsync_clk_hz) {
        return false;
    }
    const uint64_t denom = (uint64_t)vtotal * (uint64_t)QCOM_DPU9_LOCKED_HZ;
    if (!denom) {
        return false;
    }
    const uint32_t vsync_count = (uint32_t)((uint64_t)vsync_clk_hz / denom);
    if (!vsync_count || vsync_count > QCOM_DPU9_TE_VSYNC_COUNT_MASK) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->vsync_sel = te_pin_select & 0xfu;
    out->vsync_count = vsync_count;
    out->sync_config_vsync = QCOM_DPU9_TE_VSYNC_IN_EN |
                             QCOM_DPU9_TE_VSYNC_COUNTER_EN |
                             (vsync_count & QCOM_DPU9_TE_VSYNC_COUNT_MASK);
    out->sync_config_height = vtotal * 2u;
    out->vsync_init_val = vdisplay;
    out->start_pos = vdisplay;
    out->rd_ptr_irq = vdisplay + 1u;
    out->sync_thresh = (QCOM_DPU9_TE_THRESH_CONTINUE << 16) | QCOM_DPU9_TE_THRESH_START;
    out->sync_wrcount = vdisplay + QCOM_DPU9_TE_THRESH_START + 1u;
    out->refresh_hz = QCOM_DPU9_LOCKED_HZ;
    out->frame_period_ns = QCOM_DPU9_LOCKED_PERIOD_NS;
    return true;
}

bool qcom_dpu9_cmd_te_program_120hz(
    qcom_dpu9_cmd_vblank_t *vb,
    uint32_t vdisplay,
    uint32_t vtotal,
    uint32_t te_pin_select)
{
    if (!vb || !vb->io.wr_mdp) {
        return false;
    }
    qcom_dpu9_cmd_te_config_t cfg;
    if (!qcom_dpu9_cmd_te_compute_120hz(vdisplay, vtotal, QCOM_DPU9_VSYNC_CLK_HZ,
                                        te_pin_select, &cfg)) {
        return false;
    }
    const uint32_t intf = QCOM_DPU9_INTF1_BASE;
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_VSYNC_SEL, cfg.vsync_sel);
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_SYNC_CFG, cfg.sync_config_vsync);
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_SYNC_HEIGHT, cfg.sync_config_height);
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_VSYNC_INIT, cfg.vsync_init_val);
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_RD_PTR_IRQ, cfg.rd_ptr_irq);
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_START_POS, cfg.start_pos);
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_SYNC_THRESH, cfg.sync_thresh);
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_SYNC_WRCNT, cfg.sync_wrcount);
    vb_wr_mdp(vb, intf + QCOM_DPU9_INTF_TEAR_CHECK_EN, 1u);
    vb->te = cfg;
    return true;
}

static void vblank_apply_hw(qcom_dpu9_cmd_vblank_t *vb, bool enable)
{
    if (!vb || !vb->enabled || !vb->io.rd_mdp || !vb->io.wr_mdp) {
        return;
    }
    if (__atomic_load_n(&vb->faulted, __ATOMIC_ACQUIRE) != 0u) {
        return;
    }
    const uint32_t cur = vb_rd_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_EN);
    if (enable) {
        vb_wr_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_CLR, QCOM_DPU9_TEAR_IRQ_RD_PTR);
        vb_wr_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_EN, cur | QCOM_DPU9_TEAR_IRQ_RD_PTR);
    } else {
        vb_wr_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_EN, cur & ~QCOM_DPU9_TEAR_IRQ_RD_PTR);
        vb_wr_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_CLR, QCOM_DPU9_TEAR_IRQ_RD_PTR);
    }
}

void qcom_dpu9_cmd_vblank_init(qcom_dpu9_cmd_vblank_t *vb, const qcom_dpu9_vblank_io_t *io)
{
    if (!vb) {
        return;
    }
    memset(vb, 0, sizeof(*vb));
    if (io) {
        vb->io = *io;
    }
    vb->enabled = (io && io->rd_mdss && io->rd_mdp && io->wr_mdp);
}

int qcom_dpu9_cmd_vblank_register(qcom_dpu9_cmd_vblank_t *vb, qcom_dpu9_vblank_cb_t cb, void *ctx)
{
    if (!vb || !vb->enabled) {
        return -1;
    }
    __atomic_store_n(&vb->cb_ctx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&vb->cb, cb, __ATOMIC_RELEASE);
    return 0;
}

void qcom_dpu9_cmd_vblank_arm(qcom_dpu9_cmd_vblank_t *vb, bool enable)
{
    if (!vb || !vb->enabled) {
        return;
    }
    const uint32_t want = enable ? 1u : 0u;
    const uint32_t prev = __atomic_exchange_n(&vb->armed, want, __ATOMIC_ACQ_REL);
    if (prev == want) {
        return;
    }
    if (__atomic_load_n(&vb->suspended, __ATOMIC_ACQUIRE) == 0u) {
        vblank_apply_hw(vb, enable);
    }
}

void qcom_dpu9_cmd_vblank_suspend_te(qcom_dpu9_cmd_vblank_t *vb, bool reset_te)
{
    if (!vb || !vb->enabled) {
        return;
    }
    if (reset_te) {
        __atomic_store_n(&vb->te_reset_pending, 1u, __ATOMIC_RELEASE);
    }
    __atomic_store_n(&vb->suspended, 1u, __ATOMIC_RELEASE);
    vblank_apply_hw(vb, false);
}

void qcom_dpu9_cmd_vblank_suspend(qcom_dpu9_cmd_vblank_t *vb)
{
    qcom_dpu9_cmd_vblank_suspend_te(vb, false);
}

void qcom_dpu9_cmd_vblank_resume(qcom_dpu9_cmd_vblank_t *vb)
{
    if (!vb || !vb->enabled) {
        return;
    }
    /* After panel Sleep In, INTF_1 TE state is lost; reprogram locked 120 Hz TE before unmasking IRQ. */
    if (__atomic_exchange_n(&vb->te_reset_pending, 0u, __ATOMIC_ACQ_REL) != 0u) {
        (void)qcom_dpu9_cmd_te_program_120hz(vb, QCOM_E6_PANEL_HEIGHT, QCOM_E6_VTOTAL,
                                             QCOM_E6_TE_PIN_SELECT);
    }
    __atomic_store_n(&vb->suspended, 0u, __ATOMIC_RELEASE);
    if (__atomic_load_n(&vb->armed, __ATOMIC_ACQUIRE) != 0u) {
        vblank_apply_hw(vb, true);
    }
}

bool qcom_dpu9_cmd_pp_done(qcom_dpu9_cmd_vblank_t *vb, qcom_dpu9_vblank_cb_t cb, void *ctx)
{
    if (!vb || !vb->enabled) {
        return false;
    }
    const uint32_t en = vb_rd_mdp(vb, QCOM_DPU9_MDP_INTR_EN) & ~QCOM_DPU9_MDP_INTR_PP0_DONE;
    vb_wr_mdp(vb, QCOM_DPU9_MDP_INTR_EN, en);
    if (cb) {
        __atomic_store_n(&vb->pp_done_ctx, ctx, __ATOMIC_RELEASE);
        __atomic_store_n(&vb->pp_done, cb, __ATOMIC_RELEASE);
        vb_wr_mdp(vb, QCOM_DPU9_MDP_INTR_CLEAR, QCOM_DPU9_MDP_INTR_PP0_DONE);
        vb_wr_mdp(vb, QCOM_DPU9_MDP_INTR_EN, en | QCOM_DPU9_MDP_INTR_PP0_DONE);
    }
    return true;
}

uint64_t qcom_dpu9_cmd_vblank_last_abs(const qcom_dpu9_cmd_vblank_t *vb)
{
    if (!vb) {
        return 0ull;
    }
    return __atomic_load_n(&vb->last_vblank_abs, __ATOMIC_ACQUIRE);
}

void qcom_dpu9_cmd_vblank_set_max_age(qcom_dpu9_cmd_vblank_t *vb, uint64_t max_age_abs)
{
    if (!vb) {
        return;
    }
    __atomic_store_n(&vb->max_age_abs, max_age_abs, __ATOMIC_RELEASE);
}

uint64_t qcom_dpu9_cmd_vblank_irq_count(const qcom_dpu9_cmd_vblank_t *vb)
{
    if (!vb || !vb->enabled ||
        __atomic_load_n(&vb->faulted, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&vb->suspended, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&vb->armed, __ATOMIC_ACQUIRE) == 0u) {
        return 0ull;
    }
    const uint64_t cnt = __atomic_load_n(&vb->irq_count, __ATOMIC_ACQUIRE);
    if (cnt == 0ull) {
        return 0ull;
    }
    const uint64_t max_age = __atomic_load_n(&vb->max_age_abs, __ATOMIC_ACQUIRE);
    if (max_age != 0ull && vb->io.now_abs) {
        const uint64_t now = vb->io.now_abs(vb->io.cookie);
        const uint64_t last = __atomic_load_n(&vb->last_vblank_abs, __ATOMIC_ACQUIRE);
        if (last == 0ull || (now > last && (now - last) > max_age)) {
            return 0ull;
        }
    }
    return cnt;
}

void qcom_dpu9_cmd_vblank_isr(void *ctx)
{
    qcom_dpu9_cmd_vblank_t *vb = (qcom_dpu9_cmd_vblank_t *)ctx;
    if (!vb || !vb->enabled) {
        return;
    }
    const uint32_t mdss_st = vb_rd_mdss(vb, QCOM_DPU9_MDSS_HW_INTR_STATUS);
    qcom_dpu9_vblank_cb_t pp_done = __atomic_load_n(&vb->pp_done, __ATOMIC_ACQUIRE);
    bool sent = false;
    if (pp_done && (mdss_st & QCOM_DPU9_MDSS_INTR_MDP) != 0u &&
        (vb_rd_mdp(vb, QCOM_DPU9_MDP_INTR_STATUS) & vb_rd_mdp(vb, QCOM_DPU9_MDP_INTR_EN) &
         QCOM_DPU9_MDP_INTR_PP0_DONE) != 0u) {
        vb_wr_mdp(vb, QCOM_DPU9_MDP_INTR_CLEAR, QCOM_DPU9_MDP_INTR_PP0_DONE);
        pp_done(__atomic_load_n(&vb->pp_done_ctx, __ATOMIC_ACQUIRE));
        sent = true;
    }
    if (__atomic_load_n(&vb->faulted, __ATOMIC_ACQUIRE) != 0u ||
        __atomic_load_n(&vb->suspended, __ATOMIC_ACQUIRE) != 0u) {
        return;
    }

    if ((mdss_st & QCOM_DPU9_MDSS_INTR_MDP) == 0u) {
        if (__atomic_fetch_add(&vb->spurious, 1u, __ATOMIC_RELAXED) > QCOM_DPU9_VBLANK_MAX_SPURIOUS) {
            __atomic_store_n(&vb->faulted, 1u, __ATOMIC_RELEASE);
            const uint32_t en = vb_rd_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_EN);
            vb_wr_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_EN, en & ~QCOM_DPU9_TEAR_IRQ_RD_PTR);
        }
        return;
    }

    const uint32_t tear_st = vb_rd_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_STAT);
    if ((tear_st & QCOM_DPU9_TEAR_IRQ_RD_PTR) != 0u) {
        vb_wr_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_CLR, QCOM_DPU9_TEAR_IRQ_RD_PTR);
        const uint64_t now = vb->io.now_abs ? vb->io.now_abs(vb->io.cookie) : 0ull;
        __atomic_store_n(&vb->last_vblank_abs, now, __ATOMIC_RELEASE);
        __atomic_fetch_add(&vb->irq_count, 1ull, __ATOMIC_RELEASE);
        qcom_dpu9_vblank_cb_t cb = __atomic_load_n(&vb->cb, __ATOMIC_ACQUIRE);
        void *cb_ctx = __atomic_load_n(&vb->cb_ctx, __ATOMIC_ACQUIRE);
        if (cb) {
            cb(cb_ctx);
        }
        return;
    }
    if (sent) {
        return;
    }

    if (__atomic_fetch_add(&vb->spurious, 1u, __ATOMIC_RELAXED) > QCOM_DPU9_VBLANK_MAX_SPURIOUS) {
        __atomic_store_n(&vb->faulted, 1u, __ATOMIC_RELEASE);
        const uint32_t en = vb_rd_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_EN);
        vb_wr_mdp(vb, QCOM_DPU9_INTF1_TEAR_INTR_EN, en & ~QCOM_DPU9_TEAR_IRQ_RD_PTR);
    }
}

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)
typedef struct {
    IOMemoryMap *mdss_map;
    volatile uint8_t *mdss_va;
    IOMemoryMap *mdp_map;
    volatile uint8_t *mdp_va;
    bool te_programmed;
    qcom_dpu9_cmd_vblank_t vb;
} qcom_dpu9_kernel_vblank_t;

static qcom_dpu9_kernel_vblank_t *volatile g_kernel_vb;

static uint32_t k_vb_rd_mdss(void *cookie, uint32_t off)
{
    const qcom_dpu9_kernel_vblank_t *k = (const qcom_dpu9_kernel_vblank_t *)cookie;
    return *(const volatile uint32_t *)(k->mdss_va + off);
}

static uint32_t k_vb_rd_mdp(void *cookie, uint32_t off)
{
    const qcom_dpu9_kernel_vblank_t *k = (const qcom_dpu9_kernel_vblank_t *)cookie;
    return *(const volatile uint32_t *)(k->mdp_va + off);
}

static void k_vb_wr_mdp(void *cookie, uint32_t off, uint32_t val)
{
    qcom_dpu9_kernel_vblank_t *k = (qcom_dpu9_kernel_vblank_t *)cookie;
    *(volatile uint32_t *)(k->mdp_va + off) = val;
}

static uint64_t k_vb_now_abs(void *cookie)
{
    (void)cookie;
    return mach_absolute_time();
}

static void k_vb_barrier(void *cookie)
{
    (void)cookie;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool map_page_safe(uint64_t phys, uint64_t bytes, IOMemoryMap **out_map, volatile uint8_t **out_va)
{
    uint64_t base = 0u, span = 0u, off = 0u;
    if (!qcom_dsi_page_align(phys, bytes, (uint64_t)PAGE_SIZE, &base, &span, &off)) {
        return false;
    }
    IODeviceMemory *mem = IODeviceMemory::withRange(base, span);
    IOMemoryMap *map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : NULL;
    if (mem) {
        mem->release();
    }
    if (!map) {
        return false;
    }
    *out_map = map;
    *out_va = (volatile uint8_t *)(map->getVirtualAddress() + off);
    return true;
}

void qcom_dpu9_cmd_vblank_probe(void)
{
    if (__atomic_load_n(&g_kernel_vb, __ATOMIC_ACQUIRE) != NULL) {
        return;
    }
    unsigned enabled = 1u;
    (void)PE_parse_boot_argn("dpu-vblank", &enabled, sizeof(enabled));
    if (enabled == 0u || !&armcpu_spi_attach) {
        return;
    }
    qcom_dpu9_kernel_vblank_t *k = (qcom_dpu9_kernel_vblank_t *)IOMallocData(sizeof(*k));
    if (!k) {
        return;
    }
    memset(k, 0, sizeof(*k));
    if (!map_page_safe(QCOM_DPU9_MDSS_PHYS_BASE, QCOM_DPU9_MDSS_MMIO_SIZE, &k->mdss_map, &k->mdss_va) ||
        !map_page_safe(QCOM_DPU9_MDP_PHYS_BASE, QCOM_DPU9_MDP_MMIO_SIZE, &k->mdp_map, &k->mdp_va)) {
        if (k->mdss_map) k->mdss_map->release();
        if (k->mdp_map) k->mdp_map->release();
        IOFreeData(k, sizeof(*k));
        return;
    }

    qcom_dpu9_vblank_io_t io = {k, k_vb_rd_mdss, k_vb_rd_mdp, k_vb_wr_mdp, k_vb_now_abs, k_vb_barrier};
    qcom_dpu9_cmd_vblank_init(&k->vb, &io);
    uint64_t stale_abs = 0ull;
    nanoseconds_to_absolutetime(QCOM_DPU9_VBLANK_STALE_NS, &stale_abs);
    qcom_dpu9_cmd_vblank_set_max_age(&k->vb, stale_abs);

    /* Defer INTF_1 TEAR_CHECK reprogramming until DPU9 actually arms vblank
     * (sheng_dpu_vblank_arm(true)) so UEFI cont_splash keeps refreshing the
     * Samsung E6 CMD-mode panel throughout early boot and diagnostics. */
    const uint32_t cur_en = k_vb_rd_mdp(k, QCOM_DPU9_INTF1_TEAR_INTR_EN);
    k_vb_wr_mdp(k, QCOM_DPU9_INTF1_TEAR_INTR_EN, cur_en & ~QCOM_DPU9_TEAR_IRQ_RD_PTR);
    k_vb_wr_mdp(k, QCOM_DPU9_INTF1_TEAR_INTR_CLR, QCOM_DPU9_TEAR_IRQ_RD_PTR);

    /* Mask polled-only DSI0 IRQ enable bits in DSI0_INTR_CTRL (0x110) before attaching
     * shared GIC SPI 83 so UEFI leftover DSI0 masks cannot assert MDSS_HW_INTR_STATUS
     * bit 4 (QCOM_DPU9_MDSS_INTR_DSI0) and trip vb->faulted. */
    qcom_dsi_cmd_dma_t *dsi = qcom_dsi0_kernel_dma();
    if (dsi) {
        qcom_dsi_cmd_dma_mask_irqs(dsi);
    }

    if (armcpu_spi_attach(QCOM_DPU9_MDSS_GIC_INTID, false, qcom_dpu9_cmd_vblank_isr,
                          &k->vb, NULL, NULL) != 0) {
        k->mdss_map->release();
        k->mdp_map->release();
        IOFreeData(k, sizeof(*k));
        return;
    }

    __atomic_store_n(&g_kernel_vb, k, __ATOMIC_RELEASE);
    IOLog("qcom-dpu9-vblank: INTF_1 CMD-mode 120 Hz TE attached on GIC SPI %u (tearcheck deferred)\n",
          QCOM_DPU9_MDSS_GIC_SPI);
}

int sheng_dpu_vblank_register(void (*cb)(void *), void *ctx)
{
    qcom_dpu9_kernel_vblank_t *k = __atomic_load_n(&g_kernel_vb, __ATOMIC_ACQUIRE);
    return k ? qcom_dpu9_cmd_vblank_register(&k->vb, cb, ctx) : -1;
}

void sheng_dpu_vblank_arm(bool enable)
{
    qcom_dpu9_kernel_vblank_t *k = __atomic_load_n(&g_kernel_vb, __ATOMIC_ACQUIRE);
    if (k) {
        if (enable && !k->te_programmed) {
            const uint32_t tear_en = k_vb_rd_mdp(k, QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_CHECK_EN);
            if ((tear_en & 1u) != 0u) {
                /* Preserve UEFI cont_splash INTF_1 TEAR_CHECK configuration:
                 * overwriting VSYNC_SEL/SYNC_CFG/SYNC_HEIGHT stalls CTL_0 flush latch on fuxi. */
                const uint32_t vsel = k_vb_rd_mdp(k, QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_VSYNC_SEL);
                const uint32_t scfg = k_vb_rd_mdp(k, QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_SYNC_CFG);
                const uint32_t shgt = k_vb_rd_mdp(k, QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_SYNC_HEIGHT);
                const uint32_t rdpt = k_vb_rd_mdp(k, QCOM_DPU9_INTF1_BASE + QCOM_DPU9_INTF_TEAR_RD_PTR_IRQ);
                IOLog("qcom-dpu9-vblank: preserving INTF_1 TE (vsel=%u scfg=0x%x shgt=%u rdptr=%u)\n",
                      vsel, scfg, shgt, rdpt);
            } else {
                (void)qcom_dpu9_cmd_te_program_120hz(&k->vb, QCOM_E6_PANEL_HEIGHT, QCOM_E6_VTOTAL,
                                                     QCOM_E6_TE_PIN_SELECT);
                IOLog("qcom-dpu9-vblank: INTF_1 CMD-mode 120 Hz TE programmed (vsync_cnt=%u)\n",
                      k->vb.te.vsync_count);
            }
            k->te_programmed = true;
        }
        qcom_dpu9_cmd_vblank_arm(&k->vb, enable);
    }
}

void qcom_dpu9_cmd_vblank_kernel_suspend(bool reset_te)
{
    qcom_dpu9_kernel_vblank_t *k = __atomic_load_n(&g_kernel_vb, __ATOMIC_ACQUIRE);
    if (!k) {
        return;
    }
    if (reset_te) {
        k->te_programmed = false;
    }
    qcom_dpu9_cmd_vblank_suspend_te(&k->vb, reset_te);
}

void qcom_dpu9_cmd_vblank_kernel_resume(void)
{
    qcom_dpu9_kernel_vblank_t *k = __atomic_load_n(&g_kernel_vb, __ATOMIC_ACQUIRE);
    if (!k) {
        return;
    }
    qcom_dsi_cmd_dma_t *dsi = qcom_dsi0_kernel_dma();
    if (dsi) {
        qcom_dsi_cmd_dma_mask_irqs(dsi);
    }
    const bool reprogrammed = (__atomic_load_n(&k->vb.te_reset_pending, __ATOMIC_ACQUIRE) != 0u);
    qcom_dpu9_cmd_vblank_resume(&k->vb);
    if (reprogrammed) {
        k->te_programmed = true;
        IOLog("qcom-dpu9-vblank: INTF_1 CMD-mode 120 Hz TE reprogrammed on wake (vsync_cnt=%u)\n",
              k->vb.te.vsync_count);
    }
}

bool qcom_dpu9_cmd_kernel_pp_done(qcom_dpu9_vblank_cb_t cb, void *ctx)
{
    qcom_dpu9_kernel_vblank_t *k = __atomic_load_n(&g_kernel_vb, __ATOMIC_ACQUIRE);
    return k && qcom_dpu9_cmd_pp_done(&k->vb, cb, ctx);
}

uint64_t qcom_dpu9_cmd_vblank_kernel_irq_count(void)
{
    const qcom_dpu9_kernel_vblank_t *k = __atomic_load_n(&g_kernel_vb, __ATOMIC_ACQUIRE);
    return k ? qcom_dpu9_cmd_vblank_irq_count(&k->vb) : 0ull;
}

uint64_t sheng_dpu_vblank_last_abs(void)
{
    qcom_dpu9_kernel_vblank_t *k = __atomic_load_n(&g_kernel_vb, __ATOMIC_ACQUIRE);
    return k ? qcom_dpu9_cmd_vblank_last_abs(&k->vb) : 0ull;
}
#endif
