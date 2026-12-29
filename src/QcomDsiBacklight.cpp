// SPDX-License-Identifier: BSD-2-Clause-Patent
// AppleARMBacklight publisher backed by QcomSamsungE6Panel (MIPI DCS 0x51 + 120 Hz wake restore).

#include "QcomDsiBacklight.h"
#include "QcomDpu9CmdVblank.h"

static uint32_t sanitize_bl_max_dbv(uint32_t max_dbv)
{
    if (max_dbv < QCOM_E6_BL_MIN_DBV) {
        return QCOM_E6_BL_NORMAL_MAX_DBV;
    }
    if (max_dbv > QCOM_E6_BL_HBM_MAX_DBV) {
        return QCOM_E6_BL_HBM_MAX_DBV;
    }
    return max_dbv;
}

extern "C" {
volatile int32_t native_backlight_stats[16];

uint32_t qcom_dsi_backlight_dbv_for_nits(int32_t nits_q16, uint32_t max_dbv)
{
    if (nits_q16 <= 0) {
        return 0u;
    }
    const uint32_t ceiling = sanitize_bl_max_dbv(max_dbv);
    if (nits_q16 <= QCOM_DSI_BL_MIN_NITS_Q16) {
        return QCOM_E6_BL_MIN_DBV;
    }
    uint32_t dbv;
    if (nits_q16 <= QCOM_DSI_BL_NORMAL_MAX_NITS_Q16) {
        const uint64_t span_nits = (uint64_t)(QCOM_DSI_BL_NORMAL_MAX_NITS_Q16 - QCOM_DSI_BL_MIN_NITS_Q16);
        const uint64_t span_dbv = QCOM_E6_BL_NORMAL_MAX_DBV - QCOM_E6_BL_MIN_DBV;
        const uint64_t delta = (uint64_t)(nits_q16 - QCOM_DSI_BL_MIN_NITS_Q16);
        dbv = QCOM_E6_BL_MIN_DBV + (uint32_t)((delta * span_dbv + (span_nits / 2ull)) / span_nits);
    } else if (nits_q16 >= QCOM_DSI_BL_MAX_NITS_Q16) {
        dbv = QCOM_E6_BL_HBM_MAX_DBV;
    } else {
        const uint64_t span_nits = (uint64_t)(QCOM_DSI_BL_MAX_NITS_Q16 - QCOM_DSI_BL_NORMAL_MAX_NITS_Q16);
        const uint64_t span_dbv = QCOM_E6_BL_HBM_MAX_DBV - QCOM_E6_BL_NORMAL_MAX_DBV;
        const uint64_t delta = (uint64_t)(nits_q16 - QCOM_DSI_BL_NORMAL_MAX_NITS_Q16);
        dbv = QCOM_E6_BL_NORMAL_MAX_DBV + (uint32_t)((delta * span_dbv + (span_nits / 2ull)) / span_nits);
    }
    if (dbv < QCOM_E6_BL_MIN_DBV) {
        return QCOM_E6_BL_MIN_DBV;
    }
    return dbv > ceiling ? ceiling : dbv;
}

uint32_t qcom_dsi_backlight_millinits_for_dbv(uint32_t dbv, uint32_t max_dbv)
{
    if (dbv == 0u) {
        return 0u;
    }
    const uint32_t ceiling = sanitize_bl_max_dbv(max_dbv);
    if (dbv < QCOM_E6_BL_MIN_DBV) {
        dbv = QCOM_E6_BL_MIN_DBV;
    } else if (dbv > ceiling) {
        dbv = ceiling;
    }
    if (dbv <= QCOM_E6_BL_NORMAL_MAX_DBV) {
        const uint64_t span_dbv = QCOM_E6_BL_NORMAL_MAX_DBV - QCOM_E6_BL_MIN_DBV;
        const uint64_t span_mnits = (uint64_t)(QCOM_DSI_BL_NORMAL_MAX_NITS - QCOM_DSI_BL_MIN_NITS) * 1000ull;
        return QCOM_DSI_BL_MIN_NITS * 1000u +
               (uint32_t)(((uint64_t)(dbv - QCOM_E6_BL_MIN_DBV) * span_mnits + (span_dbv / 2ull)) / span_dbv);
    }
    const uint64_t span_dbv = QCOM_E6_BL_HBM_MAX_DBV - QCOM_E6_BL_NORMAL_MAX_DBV;
    const uint64_t span_mnits = (uint64_t)(QCOM_DSI_BL_MAX_NITS - QCOM_DSI_BL_NORMAL_MAX_NITS) * 1000ull;
    return QCOM_DSI_BL_NORMAL_MAX_NITS * 1000u +
           (uint32_t)(((uint64_t)(dbv - QCOM_E6_BL_NORMAL_MAX_DBV) * span_mnits + (span_dbv / 2ull)) / span_dbv);
}

int32_t qcom_dsi_backlight_clamp_nits_cap(int32_t cap_q16)
{
    if (cap_q16 < QCOM_DSI_BL_MIN_NITS_Q16) {
        return QCOM_DSI_BL_MIN_NITS_Q16;
    }
    if (cap_q16 > QCOM_DSI_BL_MAX_NITS_Q16) {
        return QCOM_DSI_BL_MAX_NITS_Q16;
    }
    return cap_q16;
}

int32_t qcom_dsi_backlight_apply_nits_cap(int32_t nits_q16, int32_t cap_q16)
{
    if (nits_q16 <= 0) {
        return 0;
    }
    const int32_t clamped_cap = qcom_dsi_backlight_clamp_nits_cap(cap_q16);
    return nits_q16 > clamped_cap ? clamped_cap : nits_q16;
}

uint32_t qcom_dsi_backlight_dbv_for_level(int32_t level_q16, int32_t cap_q16, uint32_t max_dbv)
{
    if (level_q16 <= 0) {
        return 0u;
    }
    const uint32_t cap_dbv = qcom_dsi_backlight_dbv_for_nits(qcom_dsi_backlight_clamp_nits_cap(cap_q16), max_dbv);
    if (level_q16 <= 65536) {
        const uint32_t slider = (level_q16 >= 65535) ? 65535u : (uint32_t)level_q16;
        const uint32_t dbv = qcom_e6_slider_to_dbv(slider, max_dbv);
        return dbv > cap_dbv ? cap_dbv : dbv;
    }
    return qcom_dsi_backlight_dbv_for_nits(qcom_dsi_backlight_apply_nits_cap(level_q16, cap_q16), max_dbv);
}

bool qcom_dsi_backlight_fill_marketing_table(int32_t *out, size_t count)
{
    if (!out || count != QCOM_DSI_BL_MARKETING_TABLE_COUNT) {
        return false;
    }
    const uint64_t lmin = (uint64_t)QCOM_DSI_BL_MIN_NITS_Q16;
    const uint64_t lmid = (uint64_t)QCOM_DSI_BL_MID_NITS_Q16;
    const uint64_t lmax = (uint64_t)QCOM_DSI_BL_MAX_NITS_Q16;
    const uint64_t lo_span = lmid - lmin;
    const uint64_t hi_span = lmax - lmid;

    /* 0..50%: perceptual cubic (0.06u + 0.30u^2 + 0.64u^3) over u = i/50, exact at i=0 and i=50.
     * 50..100%: C1-matched convex quadratic (0.34v + 0.66v^2) over v = (i-50)/50, exact at i=100. */
    for (uint64_t i = 0u; i <= QCOM_DSI_BL_MARKETING_MID_INDEX; ++i) {
        const uint64_t num = 6ull * i * 2500ull + 30ull * i * i * 50ull + 64ull * i * i * i;
        const uint64_t den = 12500000ull; /* 100 * 50^3 */
        out[i] = (int32_t)(lmin + (lo_span * num + (den / 2ull)) / den);
    }
    for (uint64_t i = QCOM_DSI_BL_MARKETING_MID_INDEX + 1u; i < QCOM_DSI_BL_MARKETING_TABLE_COUNT; ++i) {
        const uint64_t j = i - QCOM_DSI_BL_MARKETING_MID_INDEX;
        const uint64_t num = 34ull * 50ull * j + 66ull * j * j;
        const uint64_t den = 250000ull; /* 100 * 50^2 */
        out[i] = (int32_t)(lmid + (hi_span * num + (den / 2ull)) / den);
    }
    return true;
}

bool qcom_dsi_backlight_should_record_lit(uint32_t goal, bool slider_authoritative)
{
    if (goal < QCOM_E6_BL_MIN_DBV) {
        return false;
    }
    return slider_authoritative || (goal > QCOM_E6_BL_MIN_DBV);
}

uint32_t qcom_dsi_backlight_wake_dbv(uint32_t last_lit, bool slider_authoritative, uint32_t max_dbv)
{
    const uint32_t ceiling = (max_dbv >= QCOM_E6_BL_MIN_DBV && max_dbv <= QCOM_E6_BL_HBM_MAX_DBV)
        ? max_dbv
        : QCOM_E6_BL_EXTENDED_MAX_DBV;
    uint32_t restore = last_lit;
    if (restore < QCOM_E6_BL_MIN_DBV || (!slider_authoritative && restore <= QCOM_E6_BL_MIN_DBV)) {
        restore = QCOM_E6_BL_DEFAULT_DBV;
    }
    if (restore > ceiling) {
        restore = ceiling;
    }
    return restore;
}

bool qcom_dsi_backlight_wake_cleared_need_on(int rc, bool was_awake, bool now_awake)
{
    return rc == QCOM_DSI_OK || (!was_awake && now_awake);
}
}

#if defined(KERNEL) || defined(XNU_KERNEL_PRIVATE)

#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/clock.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
uint64_t mach_continuous_time(void);
void fuxi_cpufreq_display_power(bool on) __attribute__((weak_import));
void fuxi_gpu_display_power(bool on) __attribute__((weak_import));
void fuxi_wifi_display_power(bool on) __attribute__((weak_import));
void fuxi_touch_display_power(bool on) __attribute__((weak_import));
void fuxi_sensors_display_power(int on) __attribute__((weak_import));
void fuxi_gnss_display_power(bool on) __attribute__((weak_import));
uint32_t sheng_power_read_mode(void) __attribute__((weak_import));
uint32_t sheng_backlight_lpm_scale(uint32_t level) __attribute__((weak_import));
void qcom_dsi_backlight_static_init(void) __asm__("__GLOBAL__sub_I_QcomDsiBacklight.cpp");
}

namespace {

constexpr uint32_t kMaxDbv = QCOM_E6_BL_HBM_MAX_DBV;
constexpr uint32_t kMinDbv = QCOM_E6_BL_MIN_DBV;

volatile uint32_t gLastLit = QCOM_E6_BL_DEFAULT_DBV;
volatile int32_t gNitsCapQ16 = QCOM_DSI_BL_MAX_NITS_Q16;
volatile bool gDisplayPowered = true;
volatile uint64_t gDisplayOnTs = 0u;
volatile bool gSliderAuthoritative = false;
volatile bool gReqScheduled = false;
volatile bool gForceSend = false;
volatile bool gWakePending = false;
volatile bool gNeedDisplayOn = false;
volatile bool gSleepPending = false;
volatile uint64_t gRequest = 0u;
volatile uint64_t gQuietUntil = 0u;
uint32_t gLastSentDbv = 0xffffffffu;

void syncDmaStats(const qcom_samsung_e6_panel_t *panel) {
    if (!panel || !panel->dma) return;
    const qcom_dsi_cmd_dma_stats_t &s = panel->dma->stats;
    if ((int32_t)s.max_tx_us > native_backlight_stats[10]) {
        native_backlight_stats[10] = (int32_t)s.max_tx_us;
    }
    native_backlight_stats[11] = (int32_t)s.error_clears;
    native_backlight_stats[12] = (int32_t)s.deferred_resets;
    native_backlight_stats[13] = (int32_t)s.last_err_sources;
    if ((int32_t)s.max_mdp_wait_us > native_backlight_stats[14]) {
        native_backlight_stats[14] = (int32_t)s.max_mdp_wait_us;
    }
    native_backlight_stats[15] = (int32_t)s.last_status0;
}

uint32_t applyPolicyScale(uint32_t dbv) {
    if (dbv < kMinDbv) return dbv;
    const int32_t capQ16 = __atomic_load_n(&gNitsCapQ16, __ATOMIC_ACQUIRE);
    if (capQ16 < QCOM_DSI_BL_MAX_NITS_Q16) {
        const uint32_t capDbv = qcom_dsi_backlight_dbv_for_nits(capQ16, kMaxDbv);
        if (dbv > capDbv) dbv = capDbv;
    }
    if (&sheng_backlight_lpm_scale) {
        const uint32_t scaled = sheng_backlight_lpm_scale(dbv);
        return scaled < kMinDbv ? kMinDbv : (scaled > kMaxDbv ? kMaxDbv : scaled);
    }
    if (&sheng_power_read_mode && sheng_power_read_mode() != 0u) {
        const uint32_t scaled = (dbv * 4u + 2u) / 5u;
        return scaled < kMinDbv ? kMinDbv : scaled;
    }
    return dbv;
}

void failInit(int step, int error) {
    native_backlight_stats[9] = error;
    native_backlight_stats[0] = -step;
    printf("[qcom-dsi-bl] setup failed step=%d error=%d\n", step, error);
}

int sendDbv(uint32_t dbv) {
    const uint64_t quietUntil = __atomic_load_n(&gQuietUntil, __ATOMIC_ACQUIRE);
    if (quietUntil && mach_absolute_time() < quietUntil) return -1;
    qcom_samsung_e6_panel_t *panel = qcom_e6_kernel_panel();
    if (!panel) return QCOM_DSI_ERR_INVALID_ARG;
    const int rc = qcom_e6_set_dbv(panel, dbv);
    syncDmaStats(panel);
    if (rc != QCOM_DSI_OK) {
        native_backlight_stats[8] = native_backlight_stats[8] + 1;
        native_backlight_stats[9] = rc;
        if (rc == QCOM_DSI_ERR_LINK_POST_ERR || rc == QCOM_DSI_ERR_TIMEOUT) {
            uint64_t delta = 0;
            nanoseconds_to_absolutetime(NSEC_PER_SEC, &delta);
            __atomic_store_n(&gQuietUntil, mach_absolute_time() + delta, __ATOMIC_RELEASE);
        }
        return rc;
    }
    native_backlight_stats[7] = native_backlight_stats[7] + 1;
    native_backlight_stats[2] = (int32_t)dbv;
    return 0;
}

} // namespace

class QcomDsiBacklight : public IOService {
    OSDeclareDefaultStructors(QcomDsiBacklight)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *fade = nullptr, *request = nullptr, *retry = nullptr, *sleepPower = nullptr;
    unsigned retries = 0, wakeRetries = 0, sleepRetries = 0;
    uint32_t level = 0, from = 0, to = 0;
    uint64_t start = 0, period = 0;

    static uint64_t now() { return mach_absolute_time(); }

    /* Serialize panel wake (DCS 0x29 + 120 Hz lock + TE ON) exclusively on the workloop.
     * Never silently drop wake failures: retry until panel->awake && panel->locked_120hz
     * so the display can never remain stuck in DCS 0x28 Display OFF while powered ON. */
    bool ensurePanelAwake(uint32_t targetDbv) {
        if (!__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) {
            return false;
        }
        qcom_samsung_e6_panel_t *panel = qcom_e6_kernel_panel();
        if (!panel) {
            return false;
        }
        const bool needOn = __atomic_load_n(&gNeedDisplayOn, __ATOMIC_ACQUIRE) || !panel->awake;
        const bool need120 = !panel->locked_120hz;
        if (!needOn && !need120 && !__atomic_load_n(&gWakePending, __ATOMIC_ACQUIRE)) {
            return true;
        }

        int rc = QCOM_DSI_OK;
        if (needOn) {
            const bool wasAwake = panel->awake;
            if (targetDbv >= kMinDbv) {
                panel->last_dbv = targetDbv;
            }
            rc = qcom_e6_standby_wake(panel);
            syncDmaStats(panel);
            if (qcom_dsi_backlight_wake_cleared_need_on(rc, wasAwake, panel->awake)) {
                __atomic_store_n(&gNeedDisplayOn, false, __ATOMIC_RELEASE);
            }
        } else if (need120) {
            rc = qcom_e6_lock_120hz(panel);
            if (rc == QCOM_DSI_OK && panel->dimming_enabled) {
                (void)qcom_e6_set_dimming(panel, true);
            }
            syncDmaStats(panel);
        }

        if (rc != QCOM_DSI_OK || !panel->awake || !panel->locked_120hz) {
            native_backlight_stats[8] = native_backlight_stats[8] + 1;
            native_backlight_stats[9] = rc;
            if (__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) {
                __atomic_store_n(&gWakePending, true, __ATOMIC_RELEASE);
                const unsigned attempt = wakeRetries++;
                if (attempt == 0u || (attempt & 15u) == 0u) {
                    const uint32_t ctrl = (panel->dma && panel->dma->io.rd32)
                        ? panel->dma->io.rd32(panel->dma->io.cookie, QCOM_DSI_REG_CTRL)
                        : 0u;
                    IOLog("qcom-dsi-bl: wake recovery retry #%u rc=%d awake=%u 120hz=%u st0=0x%x ctrl=0x%x\n",
                          attempt + 1u, rc, panel->awake ? 1u : 0u, panel->locked_120hz ? 1u : 0u,
                          panel->dma ? panel->dma->stats.last_status0 : 0u, ctrl);
                }
                retry->setTimeoutMS(attempt < 20u ? QCOM_DSI_BL_WAKE_RETRY_MS : 200u);
            }
            return false;
        }

        if (wakeRetries > 0u) {
            IOLog("qcom-dsi-bl: wake recovery succeeded after %u retries\n", wakeRetries);
        }
        wakeRetries = 0u;
        __atomic_store_n(&gNeedDisplayOn, false, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakePending, false, __ATOMIC_RELEASE);
        gLastSentDbv = 0xffffffffu;
        qcom_dpu9_cmd_vblank_kernel_resume();
        return true;
    }

    bool tryPanelSleep() {
        if (__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) {
            __atomic_store_n(&gSleepPending, false, __ATOMIC_RELEASE);
            sleepRetries = 0u;
            return false;
        }
        qcom_samsung_e6_panel_t *panel = qcom_e6_kernel_panel();
        if (!panel || !panel->awake) {
            __atomic_store_n(&gSleepPending, false, __ATOMIC_RELEASE);
            sleepRetries = 0u;
            return true;
        }
        const int rc = qcom_e6_standby_sleep(panel, false);
        syncDmaStats(panel);
        if (rc != QCOM_DSI_OK) {
            native_backlight_stats[8] = native_backlight_stats[8] + 1;
            native_backlight_stats[9] = rc;
            if (!__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE) && sleepRetries++ < 20u) {
                retry->setTimeoutMS(QCOM_DSI_BL_WAKE_RETRY_MS);
            } else {
                __atomic_store_n(&gSleepPending, false, __ATOMIC_RELEASE);
                sleepRetries = 0u;
            }
            return false;
        }
        __atomic_store_n(&gSleepPending, false, __ATOMIC_RELEASE);
        sleepRetries = 0u;
        retry->cancelTimeout();
        return true;
    }

    void applyDbv(uint32_t value) {
        const bool powered = __atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE);
        const uint32_t clamped = (!value && !powered) ? 0u
            : (value < kMinDbv ? kMinDbv : value > kMaxDbv ? kMaxDbv : value);
        const bool force = __atomic_exchange_n(&gForceSend, false, __ATOMIC_ACQ_REL);
        if (force) {
            gLastSentDbv = 0xffffffffu;
        }
        if (powered && !ensurePanelAwake(clamped)) {
            return;
        }
        if (clamped == gLastSentDbv) {
            retries = 0;
            retry->cancelTimeout();
            return;
        }
        if (sendDbv(clamped) != 0) {
            const uint32_t delayMs = (retries < 20u) ? QCOM_DSI_BL_WAKE_RETRY_MS : 200u;
            if (retries++ < 50u) retry->setTimeoutMS(delayMs);
        } else {
            gLastSentDbv = clamped;
            retries = 0;
            retry->cancelTimeout();
        }
    }

    static void retryFired(OSObject *owner, IOTimerEventSource *) {
        auto *self = static_cast<QcomDsiBacklight *>(owner);
        if (!self) return;
        if (!__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE) &&
            __atomic_load_n(&gSleepPending, __ATOMIC_ACQUIRE)) {
            if (self->tryPanelSleep()) {
                self->applyDbv(0u);
            }
            return;
        }
        self->applyDbv(self->level);
    }

    static void fadeStep(OSObject *owner, IOTimerEventSource *sender) {
        auto *self = static_cast<QcomDsiBacklight *>(owner);
        if (!self) return;
        const uint64_t elapsed = now() - self->start;
        uint32_t next = self->to;
        if (elapsed < self->period) {
            next = (uint32_t)((int64_t)self->from +
                              ((int64_t)self->to - (int64_t)self->from) * (int64_t)elapsed / (int64_t)self->period);
        }
        const bool powered = __atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE);
        if (next == 0u && !powered && next == self->to) {
            self->level = 0u;
            self->retries = 0u;
            __atomic_store_n(&gSleepPending, true, __ATOMIC_RELEASE);
            self->sleepRetries = 0u;
            if (self->tryPanelSleep()) {
                /* Panel is now asleep (DCS 0x28): emit DBV 0x000 without clobbering panel->last_dbv. */
                self->applyDbv(0u);
            }
            return;
        }
        if (next != self->level ||
            __atomic_load_n(&gForceSend, __ATOMIC_ACQUIRE) ||
            (powered && __atomic_load_n(&gWakePending, __ATOMIC_ACQUIRE))) {
            self->level = next;
            self->retries = 0;
            self->applyDbv(next);
        }
        if (next != self->to) {
            sender->setTimeoutMS(QCOM_DSI_BL_FADE_STEP_MS);
        }
    }

    void beginFade(uint32_t goal, uint32_t milliseconds) {
        fade->cancelTimeout();
        from = level;
        to = goal;
        start = now();
        nanoseconds_to_absolutetime((uint64_t)milliseconds * NSEC_PER_MSEC, &period);
        fadeStep(this, fade);
    }

    static void requestFired(OSObject *owner, IOTimerEventSource *) {
        auto *self = static_cast<QcomDsiBacklight *>(owner);
        if (!self) return;
        __atomic_store_n(&gReqScheduled, false, __ATOMIC_RELEASE);
        const uint64_t req = __atomic_exchange_n(&gRequest, 0ull, __ATOMIC_ACQUIRE);
        if (req >> 63) {
            self->beginFade((uint32_t)(req >> 16) & 0xffffu, (uint32_t)req & 0xffffu);
        }
    }

    static void sleepPowerFired(OSObject *, IOTimerEventSource *) {
        if (!__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) {
            if (&fuxi_cpufreq_display_power) fuxi_cpufreq_display_power(false);
            if (&fuxi_gpu_display_power) fuxi_gpu_display_power(false);
            if (&fuxi_wifi_display_power) fuxi_wifi_display_power(false);
        }
    }

    void setDataProp(const char *key, const void *bytes, unsigned len) {
        if (OSData *data = OSData::withBytes(bytes, len)) {
            setProperty(key, data);
            data->release();
        }
    }

    void publish(uint32_t value) {
        const uint32_t clampedDbv = (value == 0u) ? 0u
            : (value < kMinDbv ? kMinDbv : (value > kMaxDbv ? kMaxDbv : value));
        const uint32_t minMilliVal = QCOM_DSI_BL_MIN_NITS * 1000u;
        const uint32_t maxMilliVal = qcom_dsi_backlight_millinits_for_dbv(kMaxDbv, kMaxDbv);
        const uint32_t curMilliVal = qcom_dsi_backlight_millinits_for_dbv(clampedDbv, kMaxDbv);
        const uint32_t curNitsVal = (curMilliVal + 500u) / 1000u;

        OSDictionary *brightness = OSDictionary::withCapacity(3);
        OSDictionary *milliNits = OSDictionary::withCapacity(4);
        OSDictionary *parameters = OSDictionary::withCapacity(2);
        OSNumber *min = OSNumber::withNumber(0ULL, 32);
        OSNumber *max = OSNumber::withNumber(kMaxDbv, 32);
        OSNumber *current = OSNumber::withNumber(clampedDbv, 32);
        OSNumber *minMilli = OSNumber::withNumber(minMilliVal, 32);
        OSNumber *maxMilli = OSNumber::withNumber(maxMilliVal, 32);
        OSNumber *currentMilli = OSNumber::withNumber(curMilliVal, 32);
        if (brightness && milliNits && parameters && min && max && current && minMilli && maxMilli && currentMilli) {
            brightness->setObject("min", min);
            brightness->setObject("max", max);
            brightness->setObject("value", current);
            milliNits->setObject("min", minMilli);
            milliNits->setObject("max", maxMilli);
            milliNits->setObject("value", currentMilli);
            milliNits->setObject("uncalMilliNits", currentMilli);
            parameters->setObject("brightness", brightness);
            parameters->setObject("BrightnessMilliNits", milliNits);
            setProperty("IODisplayParameters", parameters);
        }
        if (OSNumber *nitsNum = OSNumber::withNumber(curNitsVal, 32)) {
            setProperty("CurrentNits", nitsNum);
            nitsNum->release();
        }
        OSSafeReleaseNULL(min);
        OSSafeReleaseNULL(max);
        OSSafeReleaseNULL(current);
        OSSafeReleaseNULL(minMilli);
        OSSafeReleaseNULL(maxMilli);
        OSSafeReleaseNULL(currentMilli);
        OSSafeReleaseNULL(brightness);
        OSSafeReleaseNULL(milliNits);
        OSSafeReleaseNULL(parameters);
    }

    void publishCalibration() {
        int32_t table[QCOM_DSI_BL_MARKETING_TABLE_COUNT];
        if (qcom_dsi_backlight_fill_marketing_table(table, QCOM_DSI_BL_MARKETING_TABLE_COUNT)) {
            setDataProp("backlight-marketing-table", table, (unsigned)sizeof(table));
        }

        /* V57AP / BCAppleBacklightBrtControl product calibration: all 4-byte LE Q16.16 OSData. */
        const int32_t lMinQ16 = QCOM_DSI_BL_MIN_NITS_Q16;
        const int32_t lMidQ16 = QCOM_DSI_BL_MID_NITS_Q16;
        const int32_t lMaxQ16 = QCOM_DSI_BL_MAX_NITS_Q16;
        const int32_t userMaxQ16 = QCOM_DSI_BL_NORMAL_MAX_NITS_Q16;
        setDataProp("LminProduct", &lMinQ16, sizeof(lMinQ16));
        setDataProp("LmidProduct", &lMidQ16, sizeof(lMidQ16));
        setDataProp("LmaxProduct", &lMaxQ16, sizeof(lMaxQ16));
        setDataProp("user-accessible-max-nits", &userMaxQ16, sizeof(userMaxQ16));
        /* The panel's EDR range. The DPU 9.0 pipes output SDR and apply neither a surface's EDR factor nor per-layer EDR compensation, so
         * the headroom is 1.0 (Q16.16) and CoreAnimation tone maps HDR layers to SDR. BrightnessControl assumes 2.0 when the property is
         * missing. backlight-edr=1 declares the panel's peak and leaves the headroom to that default. */
        const int32_t noHeadroomQ16 = 0x10000;
        uint32_t edr = 0u;
        PE_parse_boot_argn("backlight-edr", &edr, sizeof(edr));
        if (edr) setDataProp("edr-max-nits", &lMaxQ16, sizeof(lMaxQ16));
        else setDataProp("EDRPotentialHeadroom", &noHeadroomQ16, sizeof(noHeadroomQ16));

        /* Hardware metadata, AAB 3-segment curve anchors (u32), and Aurora parameters (u32 / IEEE-754 f32). */
        const struct { const char *key; uint32_t val; } u32Props[] = {
            {"max-nit-value",                QCOM_DSI_BL_MAX_NITS},
            {"DBVMin",                       kMinDbv},
            {"DBVMax",                       kMaxDbv},
            {"panel-gamma",                  QCOM_DSI_BL_PANEL_GAMMA_X1000},
            {"aab-constraint-emax",          QCOM_DSI_BL_AAB_EMAX_LUX},
            {"aab-constraint-lmax",          QCOM_DSI_BL_AAB_LMAX_NITS},
            {"aab-constraint-e2",            QCOM_DSI_BL_AAB_E2_LUX},
            {"aab-constraint-l2",            QCOM_DSI_BL_AAB_L2_NITS},
            {"aab-constraint-l0b",           QCOM_DSI_BL_AAB_L0B_NITS},
            /* CoreBrightness CBAurora sunlight HBM (500 -> 1200 nits over 6001..24000 lux).
             * Override AuroraParams defaults (cltm/upoThreshold=1200.0f * 1.18f = 1416.0f)
             * to the panel's 500.0f SDR floor (500.0f * 1.18f = 590.0f < 1200.0f) so
             * CBAurora::evaluateEntryConditions passes on Samsung E6 (aurora-maximum-nits=1200). */
            {"supports-aurora",              1u},
            {"aurora-ignore-apce",           1u},
            {"aurora-ignore-session-limit",  1u},
            {"aurora-allow-edr",             1u},
            {"aurora-maximum-nits",          QCOM_DSI_BL_AURORA_MAX_NITS_F32},
            {"aurora-cltm-threshold",        QCOM_DSI_BL_AURORA_CLTM_THRESH_F32},
            {"aurora-cltm-enter-multiplier", QCOM_DSI_BL_AURORA_CLTM_MULT_F32},
            {"aurora-upo-threshold",         QCOM_DSI_BL_AURORA_UPO_THRESH_F32},
            {"aurora-upo-enter-multiplier",  QCOM_DSI_BL_AURORA_UPO_MULT_F32},
            {"aurora-ramp-up-speed",         QCOM_DSI_BL_AURORA_RAMP_UP_F32},
        };
        for (const auto &p : u32Props) {
            setDataProp(p.key, &p.val, sizeof(p.val));
        }

        const uint32_t enterLux[3] = {
            QCOM_DSI_BL_AURORA_ENTER_LUX_F32, QCOM_DSI_BL_AURORA_ENTER_LUX_F32, QCOM_DSI_BL_AURORA_ENTER_LUX_F32,
        };
        const uint32_t exitLux[3] = {
            QCOM_DSI_BL_AURORA_EXIT_LUX_F32, QCOM_DSI_BL_AURORA_EXIT_LUX_F32, QCOM_DSI_BL_AURORA_EXIT_LUX_F32,
        };
        const uint32_t satLux[3] = {
            QCOM_DSI_BL_AURORA_SAT_LUX_F32, QCOM_DSI_BL_AURORA_SAT_LUX_F32, QCOM_DSI_BL_AURORA_SAT_LUX_F32,
        };
        setDataProp("aurora-enter-lux", enterLux, sizeof(enterLux));
        setDataProp("aurora-exit-lux", exitLux, sizeof(exitLux));
        setDataProp("aurora-saturation-lux", satLux, sizeof(satLux));

        if (OSNumber *capNum = OSNumber::withNumber((uint32_t)QCOM_DSI_BL_MAX_NITS_Q16, 32)) {
            setProperty("brightness-nits-cap", capNum);
            capNum->release();
        }

        OSDictionary *cal = OSDictionary::withCapacity(6);
        if (!cal) return;
        const struct { const char *key; uint32_t nits; } fields[] = {
            {"lMinProduct", QCOM_DSI_BL_MIN_NITS}, {"lMidProduct", QCOM_DSI_BL_MID_NITS}, {"lMaxProduct", QCOM_DSI_BL_MAX_NITS},
            {"lMinPanel", QCOM_DSI_BL_MIN_NITS},   {"lMidPanel", QCOM_DSI_BL_MID_NITS},   {"lMaxPanel", QCOM_DSI_BL_MAX_NITS},
        };
        for (const auto &f : fields) {
            if (OSNumber *num = OSNumber::withNumber((uint64_t)f.nits << 16, 32)) {
                cal->setObject(f.key, num);
                num->release();
            }
        }
        setProperty("backlight-calibration-parameters", cal);
        cal->release();
    }

public:
    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;
    static inline QcomDsiBacklight *volatile gInstance = nullptr;

    bool impersonate() {
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
    }

    bool startBacklight() {
        loop = IOWorkLoop::workLoop();
        fade = IOTimerEventSource::timerEventSource(this, &QcomDsiBacklight::fadeStep);
        request = IOTimerEventSource::timerEventSource(this, &QcomDsiBacklight::requestFired);
        retry = IOTimerEventSource::timerEventSource(this, &QcomDsiBacklight::retryFired);
        sleepPower = IOTimerEventSource::timerEventSource(this, &QcomDsiBacklight::sleepPowerFired);
        if (!loop || !fade || !request || !retry || !sleepPower ||
            loop->addEventSource(fade) || loop->addEventSource(request) ||
            loop->addEventSource(retry) || loop->addEventSource(sleepPower)) {
            return false;
        }

        level = to = QCOM_E6_BL_DEFAULT_DBV;
        uint32_t control = 1u;
        PE_parse_boot_argn("backlight-control", &control, sizeof(control));
        const bool impersonated = (control == 1u) && impersonate();
        if (impersonated) {
            setProperty("NativeSandboxGrantProcess", "backboardd,WindowServer,corebrightnessd");
            setProperty("backlight-control", true);
            const uint8_t force = 1u;
            if (OSData *data = OSData::withBytes(&force, sizeof(force))) {
                setProperty("force-brightness-control", data);
                data->release();
            }
        }
        publishCalibration();
        publish(level);
        const uint64_t bootTs = mach_continuous_time();
        __atomic_store_n(&gDisplayOnTs, bootTs, __ATOMIC_RELEASE);
        setProperty("displayOnContinuousTimestamp", (unsigned long long)bootTs, 64);
        __atomic_store_n(&gInstance, this, __ATOMIC_RELEASE);
        registerService();
        native_backlight_stats[0] = impersonated ? 4 : 3;
        if (qcom_samsung_e6_panel_t *panel = qcom_e6_kernel_panel()) {
            if (!panel->awake || !panel->locked_120hz) {
                if (!panel->awake) {
                    __atomic_store_n(&gNeedDisplayOn, true, __ATOMIC_RELEASE);
                }
                __atomic_store_n(&gWakePending, true, __ATOMIC_RELEASE);
                retry->setTimeoutMS(QCOM_DSI_BL_WAKE_RETRY_MS);
            }
        }
        return true;
    }

    void onDisplayPower(bool on) {
        const bool wasOn = __atomic_exchange_n(&gDisplayPowered, on, __ATOMIC_ACQ_REL);
        if (on) {
            __atomic_store_n(&gSleepPending, false, __ATOMIC_RELEASE);
            __atomic_store_n(&gQuietUntil, 0ull, __ATOMIC_RELEASE);
            if (sleepPower) sleepPower->cancelTimeout();
            if (fade) fade->cancelTimeout();
            if (retry) retry->cancelTimeout();
            if (&fuxi_touch_display_power) fuxi_touch_display_power(true);
            if (&fuxi_sensors_display_power) fuxi_sensors_display_power(1);
            if (&fuxi_gnss_display_power) fuxi_gnss_display_power(true);
            if (&fuxi_cpufreq_display_power) fuxi_cpufreq_display_power(true);
            if (&fuxi_gpu_display_power) fuxi_gpu_display_power(true);
            if (&fuxi_wifi_display_power) fuxi_wifi_display_power(true);

            /* Schedule panel wake (DCS 0x29 + 120 Hz + TE ON) on the workloop with retry
             * whenever transitioning from OFF or panel state is incomplete. */
            qcom_samsung_e6_panel_t *panel = qcom_e6_kernel_panel();
            if (!wasOn || !panel || !__atomic_load_n(&panel->awake, __ATOMIC_ACQUIRE)) {
                __atomic_store_n(&gNeedDisplayOn, true, __ATOMIC_RELEASE);
                __atomic_store_n(&gWakePending, true, __ATOMIC_RELEASE);
            } else if (!__atomic_load_n(&panel->locked_120hz, __ATOMIC_ACQUIRE)) {
                __atomic_store_n(&gWakePending, true, __ATOMIC_RELEASE);
            }
            qcom_dpu9_cmd_vblank_kernel_resume();

            const uint32_t wakeBase = qcom_dsi_backlight_wake_dbv(
                __atomic_load_n(&gLastLit, __ATOMIC_ACQUIRE),
                __atomic_load_n(&gSliderAuthoritative, __ATOMIC_ACQUIRE),
                kMaxDbv);
            uint32_t restore = applyPolicyScale(wakeBase);
            if (restore < kMinDbv) restore = QCOM_E6_BL_DEFAULT_DBV;
            if (!wasOn || !__atomic_load_n(&gDisplayOnTs, __ATOMIC_ACQUIRE)) {
                const uint64_t wakeTs = mach_continuous_time();
                __atomic_store_n(&gDisplayOnTs, wakeTs, __ATOMIC_RELEASE);
                setProperty("displayOnContinuousTimestamp", (unsigned long long)wakeTs, 64);
            }
            publish(restore);
            __atomic_store_n(&gForceSend, true, __ATOMIC_RELEASE);
            __atomic_store_n(&gRequest, (1ull << 63) | ((uint64_t)restore << 16), __ATOMIC_RELEASE);
            __atomic_store_n(&gReqScheduled, true, __ATOMIC_RELEASE);
            request->setTimeoutUS(1);
        } else {
            __atomic_store_n(&gNeedDisplayOn, false, __ATOMIC_RELEASE);
            __atomic_store_n(&gWakePending, false, __ATOMIC_RELEASE);
            if (&fuxi_touch_display_power) fuxi_touch_display_power(false);
            if (&fuxi_sensors_display_power) fuxi_sensors_display_power(0);
            if (&fuxi_gnss_display_power) fuxi_gnss_display_power(false);
            if (&fuxi_cpufreq_display_power) fuxi_cpufreq_display_power(false);
            if (&fuxi_gpu_display_power) fuxi_gpu_display_power(false);
            if (&fuxi_wifi_display_power) fuxi_wifi_display_power(false);
            if (sleepPower) sleepPower->setTimeoutMS(1500);
            qcom_dpu9_cmd_vblank_kernel_suspend(false);
            /* Fade smoothly to DBV=0 first; fadeStep issues HS DCS 0x28 standby_sleep
             * cleanly on the workloop once brightness reaches 0 (no DSI bus race). */
            const uint32_t fadeMs = wasOn ? 185u : 0u;
            __atomic_store_n(&gForceSend, true, __ATOMIC_RELEASE);
            __atomic_store_n(&gRequest, (1ull << 63) | (uint64_t)fadeMs, __ATOMIC_RELEASE);
            __atomic_store_n(&gReqScheduled, true, __ATOMIC_RELEASE);
            request->setTimeoutUS(1);
        }
    }

    void requestDbvTarget(uint32_t goal, uint32_t fadeMs, bool forceSend) {
        const bool powered = __atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE);
        const bool sliderAuth = __atomic_load_n(&gSliderAuthoritative, __ATOMIC_ACQUIRE);
        if (goal == 0u && powered) {
            uint32_t keep = applyPolicyScale(qcom_dsi_backlight_wake_dbv(
                __atomic_load_n(&gLastLit, __ATOMIC_ACQUIRE), sliderAuth, kMaxDbv));
            if (keep < kMinDbv) keep = QCOM_E6_BL_DEFAULT_DBV;
            publish(keep);
            return;
        }
        native_backlight_stats[1] = native_backlight_stats[1] + 1;
        if (qcom_dsi_backlight_should_record_lit(goal, sliderAuth)) {
            __atomic_store_n(&gLastLit, goal, __ATOMIC_RELEASE);
        }
        const uint32_t effective = goal ? applyPolicyScale(goal) : 0u;
        if (forceSend) __atomic_store_n(&gForceSend, true, __ATOMIC_RELEASE);
        __atomic_store_n(&gRequest, (1ull << 63) | ((uint64_t)effective << 16) | (fadeMs & 0xffffu), __ATOMIC_RELEASE);
        if (forceSend || !__atomic_exchange_n(&gReqScheduled, true, __ATOMIC_ACQ_REL)) {
            request->setTimeoutUS(forceSend ? 1 : (effective == 0u ? 1000 : QCOM_DSI_BL_FADE_STEP_MS * 1000u));
        }
        publish(effective ? effective : __atomic_load_n(&gLastLit, __ATOMIC_ACQUIRE));
    }

    void refreshPolicy() {
        if (!__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) return;
        const uint32_t base = qcom_dsi_backlight_wake_dbv(
            __atomic_load_n(&gLastLit, __ATOMIC_ACQUIRE),
            __atomic_load_n(&gSliderAuthoritative, __ATOMIC_ACQUIRE),
            kMaxDbv);
        const uint32_t effective = applyPolicyScale(base);
        __atomic_store_n(&gForceSend, true, __ATOMIC_RELEASE);
        __atomic_store_n(&gRequest, (1ull << 63) | ((uint64_t)effective << 16), __ATOMIC_RELEASE);
        __atomic_store_n(&gReqScheduled, true, __ATOMIC_RELEASE);
        request->setTimeoutUS(1);
        publish(effective);
    }

    using IOService::copyProperty;
    OSObject *copyDisplayTimestamp() const {
        uint64_t ts = __atomic_load_n(&gDisplayOnTs, __ATOMIC_ACQUIRE);
        if (!ts) {
            ts = mach_continuous_time();
            __atomic_store_n(&gDisplayOnTs, ts, __ATOMIC_RELEASE);
        }
        return OSNumber::withNumber((unsigned long long)ts, 64);
    }
    OSObject *copyProperty(const char *aKey) const override {
        if (aKey && !strcmp(aKey, "displayOnContinuousTimestamp")) return copyDisplayTimestamp();
        return IOService::copyProperty(aKey);
    }
    OSObject *copyProperty(const OSSymbol *aKey) const override {
        if (aKey && !strcmp(aKey->getCStringNoCopy(), "displayOnContinuousTimestamp")) return copyDisplayTimestamp();
        return IOService::copyProperty(aKey);
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;

        if (OSNumber *pwr = OSDynamicCast(OSNumber, dict->getObject("fuxi-display-power"))) {
            onDisplayPower(pwr->unsigned32BitValue() != 0u);
            return kIOReturnSuccess;
        }
        if (OSNumber *dim = OSDynamicCast(OSNumber, dict->getObject("fuxi-dim-factor"))) {
            if (!__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) return kIOReturnSuccess;
            uint32_t factor = dim->unsigned32BitValue();
            if (factor > 65535u) factor = 65535u;
            const uint32_t base = qcom_dsi_backlight_wake_dbv(
                __atomic_load_n(&gLastLit, __ATOMIC_ACQUIRE),
                __atomic_load_n(&gSliderAuthoritative, __ATOMIC_ACQUIRE),
                kMaxDbv);
            uint32_t target = factor >= 65535u ? base
                : (uint32_t)(((uint64_t)base * factor + 32767ull) / 65535ull);
            if (target < kMinDbv) target = kMinDbv;
            const uint32_t fadeMs = factor >= 65535u ? 120u : 300u;
            __atomic_store_n(&gRequest, (1ull << 63) | ((uint64_t)target << 16) | fadeMs, __ATOMIC_RELEASE);
            if (!__atomic_exchange_n(&gReqScheduled, true, __ATOMIC_ACQ_REL)) request->setTimeoutUS(1);
            return kIOReturnSuccess;
        }

        bool capChanged = false;
        OSNumber *capObj = OSDynamicCast(OSNumber, dict->getObject("brightness-nits-cap"));
        if (!capObj) {
            capObj = OSDynamicCast(OSNumber, dict->getObject("brightness-nits-max"));
        }
        if (capObj) {
            const int32_t newCap = qcom_dsi_backlight_clamp_nits_cap((int32_t)capObj->unsigned32BitValue());
            const int32_t oldCap = __atomic_exchange_n(&gNitsCapQ16, newCap, __ATOMIC_ACQ_REL);
            capChanged = (newCap != oldCap);
            if (OSNumber *capProp = OSNumber::withNumber((uint32_t)newCap, 32)) {
                setProperty("brightness-nits-cap", capProp);
                capProp->release();
            }
        }

        uint32_t goal = 0u;
        uint64_t milliseconds = 0u;
        OSNumber *fadePeriod = OSDynamicCast(OSNumber, dict->getObject("FadePeriod"));
        if (fadePeriod) {
            milliseconds = ((uint64_t)fadePeriod->unsigned32BitValue() * 1000ull) >> 16;
            if (milliseconds > 5000ull) milliseconds = 5000ull;
        }
        if (OSNumber *slider = OSDynamicCast(OSNumber, dict->getObject("fuxi-slider"))) {
            __atomic_store_n(&gSliderAuthoritative, true, __ATOMIC_RELEASE);
            goal = qcom_e6_slider_to_dbv(slider->unsigned32BitValue(), kMaxDbv);
            if (!__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) {
                onDisplayPower(true);
            }
        } else if (__atomic_load_n(&gSliderAuthoritative, __ATOMIC_ACQUIRE)) {
            return kIOReturnSuccess;
        } else if (OSNumber *nits = OSDynamicCast(OSNumber, dict->getObject("brightness-nits"))) {
            goal = qcom_dsi_backlight_dbv_for_nits((int32_t)nits->unsigned32BitValue(), kMaxDbv);
            if (goal && !__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) onDisplayPower(true);
        } else if (OSNumber *brt = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
            const int32_t requested = (int32_t)brt->unsigned32BitValue();
            goal = requested < 0 ? 0u : (uint32_t)requested > kMaxDbv ? kMaxDbv : (uint32_t)requested;
        } else if (OSNumber *lvl = OSDynamicCast(OSNumber, dict->getObject("IOMFBBrightnessLevel"))) {
            const int32_t raw = (int32_t)lvl->unsigned32BitValue();
            goal = qcom_dsi_backlight_dbv_for_level(raw, QCOM_DSI_BL_MAX_NITS_Q16, kMaxDbv);
            if (goal && !__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) onDisplayPower(true);
        } else {
            if (capChanged) {
                refreshPolicy();
            }
            return kIOReturnSuccess;
        }

        requestDbvTarget(goal, (uint32_t)milliseconds, false);
        return kIOReturnSuccess;
    }
};

#if __has_feature(ptrauth_calls)
QcomDsiBacklight::MetaClass QcomDsiBacklight::gMetaClass;
const OSMetaClass *const QcomDsiBacklight::metaClass = &QcomDsiBacklight::gMetaClass;
const OSMetaClass *const QcomDsiBacklight::superClass = &IOService::gMetaClass;
QcomDsiBacklight::QcomDsiBacklight(const OSMetaClass *meta) : IOService(meta) {}
QcomDsiBacklight::~QcomDsiBacklight() {}
const OSMetaClass *QcomDsiBacklight::getMetaClass() const
{
    return __atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(QcomDsiBacklight, IOService, )
OSDefineDefaultStructors(QcomDsiBacklight, IOService)
#else
OSDefineMetaClassAndStructors(QcomDsiBacklight, IOService)
#endif

extern "C" void qcom_dsi_backlight_display_power(bool on) {
    if (auto *instance = __atomic_load_n(&QcomDsiBacklight::gInstance, __ATOMIC_ACQUIRE)) {
        instance->onDisplayPower(on);
    } else {
        __atomic_store_n(&gDisplayPowered, on, __ATOMIC_RELEASE);
    }
}

extern "C" void qcom_dsi_backlight_start(void) {
    qcom_dsi_cmd_dma_t *dma = qcom_dsi0_kernel_dma();
    if (!dma) {
        failInit(1, -12);
        return;
    }
    native_backlight_stats[0] = 1;
    const uint32_t ctrl = dma->io.rd32(dma->io.cookie, QCOM_DSI_REG_CTRL);
    native_backlight_stats[4] = (int32_t)ctrl;
    if ((ctrl & QCOM_DSI_CTRL_CMD_READY_MASK) != QCOM_DSI_CTRL_CMD_READY_MASK) {
        failInit(3, (int)ctrl);
        return;
    }
    native_backlight_stats[0] = 2;
    qcom_samsung_e6_panel_t *panel = qcom_e6_kernel_panel();
    if (!panel) {
        failInit(4, -12);
        return;
    }
    /* Lock Samsung E6 panel to 120 Hz + TE ON and enable hardware smooth dimming at bring-up. */
    const int lockRc = qcom_e6_lock_120hz(panel);
    const int dimRc = qcom_e6_set_dimming(panel, true);
    syncDmaStats(panel);
    if (lockRc != QCOM_DSI_OK) {
        native_backlight_stats[8] = native_backlight_stats[8] + 1;
        native_backlight_stats[9] = lockRc;
    } else if (dimRc != QCOM_DSI_OK) {
        native_backlight_stats[8] = native_backlight_stats[8] + 1;
        native_backlight_stats[9] = dimRc;
    }

    QcomDsiBacklight *bl = OSTypeAlloc(QcomDsiBacklight);
    if (!bl || !bl->init() || !bl->attach(IOService::getPlatform()) || !bl->startBacklight()) {
        if (bl) bl->release();
        failInit(7, -19);
        return;
    }
    bl->release();
}

extern "C" void qcom_dsi_backlight_probe(void) {
    unsigned enabled = 1u;
    (void)PE_parse_boot_argn("backlight", &enabled, sizeof(enabled));
    if (enabled != 1u || native_backlight_stats[0]) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        native_backlight_stats[9] = -12;
        native_backlight_stats[0] = -8;
        return;
    }
    qcom_dsi_backlight_static_init();
    const OSReturn status = OSMetaClass::postModLoad(handle);
    if (status) {
        native_backlight_stats[9] = status;
        native_backlight_stats[0] = -8;
        return;
    }
    qcom_dsi_backlight_start();
}

extern "C" int32_t qcom_dsi_backlight_set_level(int32_t level_q16) {
    QcomDsiBacklight *bl = __atomic_load_n(&QcomDsiBacklight::gInstance, __ATOMIC_ACQUIRE);
    if (!bl) return kIOReturnNotReady;
    const uint32_t goal = qcom_dsi_backlight_dbv_for_level(level_q16, QCOM_DSI_BL_MAX_NITS_Q16, kMaxDbv);
    if (goal && !__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) {
        bl->onDisplayPower(true);
    }
    bl->requestDbvTarget(goal, 0u, false);
    return kIOReturnSuccess;
}

extern "C" int32_t qcom_dsi_backlight_set_nits(int32_t nits_q16) {
    QcomDsiBacklight *bl = __atomic_load_n(&QcomDsiBacklight::gInstance, __ATOMIC_ACQUIRE);
    if (!bl) return kIOReturnNotReady;
    const uint32_t goal = qcom_dsi_backlight_dbv_for_nits(nits_q16, kMaxDbv);
    if (goal && !__atomic_load_n(&gDisplayPowered, __ATOMIC_ACQUIRE)) {
        bl->onDisplayPower(true);
    }
    bl->requestDbvTarget(goal, 0u, false);
    return kIOReturnSuccess;
}

extern "C" void sheng_backlight_policy_refresh(void) {
    if (QcomDsiBacklight *bl = __atomic_load_n(&QcomDsiBacklight::gInstance, __ATOMIC_ACQUIRE)) {
        bl->refreshPolicy();
    }
}

#endif /* KERNEL || XNU_KERNEL_PRIVATE */
