#include "media_clock.h"
#include "rate.h"
#include "mclk_hw.h"
#include "jitterbuf.h"
#include "gptp.h"
#include "avtp_rx.h"
#include "eth_ts.h"
#include "app_config.h"
#include "telem.h"
#include "esp_log.h"

static const char *TAG = "mclk";

mclk_state_t g_mclk;

static int32_t  s_offset_us;
static uint32_t s_block_count;
static uint32_t s_blocks_per_update;
static uint32_t s_last_ptp_steps;
static uint8_t  s_lock_streak;

// A timeline point is usable if a packet arrived this recently. Longer than a
// few class A intervals so one lost burst does not flip the source.
#define TIMELINE_MAX_AGE_MS   200
#define LOCK_BAND_NS          (2 * 1000000000LL / 48000)     // 2 samples
#define LOCK_STREAK           20                              // 2 s at 10 Hz

esp_err_t mclk_init(uint32_t dma_depth_frames)
{
    g_mclk.dma_depth_frames = dma_depth_frames;
    g_mclk.armed = true;

    uint32_t blocks_per_s = rate_hz() / rate_get()->dma_frames;
    s_blocks_per_update = blocks_per_s / AP_MCLK_UPDATE_HZ;
    if (s_blocks_per_update == 0) s_blocks_per_update = 1;

    return mclk_hw_init();
}

static inline int64_t idx_to_ns(uint64_t idx, uint32_t fs)
{
    return (int64_t)(idx / fs) * 1000000000LL + (int64_t)((idx % fs) * 1000000000ULL / fs);
}

static inline uint64_t ns_to_idx(int64_t ns, uint32_t fs)
{
    uint64_t s = (uint64_t)ns / 1000000000ULL, r = (uint64_t)ns % 1000000000ULL;
    return s * fs + r * fs / 1000000000ULL;
}

// The gPTP time at which sample `idx` must leave the I2S port, on the current
// timeline. AP_DAC_DELAY_NS moves it earlier by the DAC's own pipeline so the
// ANALOG output is what lands on the presentation time.
static bool due_ns(uint64_t idx, int64_t *out)
{
    uint32_t fs = rate_hz();
    uint64_t ia; int64_t pa;
    int64_t shift = (int64_t)s_offset_us * 1000 - AP_DAC_DELAY_NS;
    if (avtp_rx_timeline(&ia, &pa, TIMELINE_MAX_AGE_MS)) {
        int64_t d = (int64_t)(idx - ia);
        *out = pa + d * 1000000000LL / (int64_t)fs + shift;
        g_mclk.on_stream = true;
        return true;
    }
    g_mclk.on_stream = false;
    *out = idx_to_ns(idx, fs) + shift;
    return true;
}

// The sample that should be leaving the I2S port now.
static bool target_idx(int64_t now_ns, uint64_t *out)
{
    uint32_t fs = rate_hz();
    uint64_t ia; int64_t pa;
    int64_t t = now_ns - ((int64_t)s_offset_us * 1000 - AP_DAC_DELAY_NS);
    if (avtp_rx_timeline(&ia, &pa, TIMELINE_MAX_AGE_MS)) {
        *out = ia + (uint64_t)((t - pa) * (int64_t)fs / 1000000000LL);
        g_mclk.on_stream = true;
        return true;
    }
    g_mclk.on_stream = false;
    if (t <= 0) return false;
    *out = ns_to_idx(t, fs);
    return true;
}

void mclk_anchor(void)
{
    if (!g_gptp.locked) return;
    int64_t now = gptp_now_ns();
    uint64_t tgt;
    if (!now || !target_idx(now, &tgt)) return;

    // The frame handed to DMA now leaves the port dma_depth frames later, so
    // the pointer sits that much AHEAD of the sample being emitted.
    uint64_t playout = tgt + g_mclk.dma_depth_frames;
    jb_reset(playout);

    g_mclk.integral_ns = 0;
    g_mclk.ppb_applied = 0;
    g_mclk.anchored = true;
    g_mclk.locked = false;
    s_lock_streak = 0;
    g_mclk.anchors++;
    s_last_ptp_steps = g_gptp.step_count;
    ESP_LOGI(TAG, "anchor #%u at sample %llu (%s)", (unsigned)g_mclk.anchors,
             (unsigned long long)playout, g_mclk.on_stream ? "stream PT" : "gPTP");
    telem_push(TELEM_T_MCLK, TELEM_F_ANCHOR, (int32_t)g_mclk.anchors, 0, 0, 0);
}

static void apply(void)
{
    mclk_hw_set_ppb(g_mclk.ppb_ff + g_mclk.ppb_applied);
}

void mclk_arm(bool on)
{
    g_mclk.armed = on;
    if (!on) { g_mclk.ppb_applied = 0; g_mclk.integral_ns = 0; apply(); }
    ESP_LOGI(TAG, "phase loop %s", on ? "ARMED" : "disarmed");
}

bool mclk_is_armed(void) { return g_mclk.armed; }

void mclk_set_offset_us(int32_t us)
{
    if (us < -AP_OFFSET_US_MAX) us = -AP_OFFSET_US_MAX;
    if (us >  AP_OFFSET_US_MAX) us =  AP_OFFSET_US_MAX;
    s_offset_us = us;
    ESP_LOGI(TAG, "output offset -> %d us", (int)us);
    mclk_anchor();
}

int32_t mclk_get_offset_us(void) { return s_offset_us; }

void mclk_tick(void)
{
    if (++s_block_count < s_blocks_per_update) return;
    s_block_count = 0;

    if (!g_gptp.locked) {
        // gPTP is the timeline. Without it the error term is meaningless, so
        // hold the last rate rather than servoing on noise.
        return;
    }

    // Feed-forward, armed or not.
    int32_t ff = g_gptp.rate_ppb;
    avtp_rx_stats_t st;
    avtp_rx_get_stats(&st);
    bool stream = avtp_rx_aaf_active();
    g_mclk.ppb_talker = (stream && st.aaf_ppb_valid) ? st.aaf_ppb : 0;
    ff += g_mclk.ppb_talker;
    if (ff >  AP_MCLK_FF_PPB_MAX) ff =  AP_MCLK_FF_PPB_MAX;
    if (ff < -AP_MCLK_FF_PPB_MAX) ff = -AP_MCLK_FF_PPB_MAX;
    g_mclk.ppb_ff = ff;
    apply();

    // A gPTP step moved absolute time out from under the anchor.
    if (g_gptp.step_count != s_last_ptp_steps) {
        ESP_LOGW(TAG, "gPTP stepped -- re-anchoring");
        mclk_anchor();
        return;
    }
    if (!g_mclk.anchored) { mclk_anchor(); return; }

    // Sample leaving the port now, and when it was due.
    int64_t now = gptp_now_ns();
    uint64_t out_idx = jb_playout_idx() - g_mclk.dma_depth_frames;
    int64_t due;
    bool was_stream = g_mclk.on_stream;
    if (!now || !due_ns(out_idx, &due)) return;
    if (g_mclk.on_stream != was_stream)
        ESP_LOGI(TAG, "timeline -> %s", g_mclk.on_stream ? "stream PT" : "gPTP");

    int64_t err = now - due;                     // + = the sample is late: speed up
    g_mclk.error_ns = (int32_t)(err > INT32_MAX ? INT32_MAX : err < INT32_MIN ? INT32_MIN : err);
    g_mclk.error_frames = (int32_t)(err * (int64_t)rate_hz() / 1000000000LL);

    if (g_mclk.error_frames > AP_MCLK_RESET_FRAMES || g_mclk.error_frames < -AP_MCLK_RESET_FRAMES) {
        // Beyond anything the rate loop can walk back in reasonable time --
        // a stream starting on a different timeline, or a talker restart.
        // Stepping is audible, so it is counted and reported, never silent.
        ESP_LOGW(TAG, "phase error %d frames exceeds band -- stepping playout",
                 (int)g_mclk.error_frames);
        jb_step_playout(g_mclk.error_frames);
        g_mclk.integral_ns = 0;
        g_mclk.locked = false;
        s_lock_streak = 0;
        g_mclk.reset_steps++;
        telem_push(TELEM_T_MCLK, TELEM_F_STEP, g_mclk.error_frames,
                   (int32_t)g_mclk.reset_steps, 0, 0);
        return;
    }

    int64_t mag = err < 0 ? -err : err;
    if (mag < LOCK_BAND_NS) {
        if (s_lock_streak < LOCK_STREAK) s_lock_streak++;
        if (s_lock_streak >= LOCK_STREAK) g_mclk.locked = true;
    } else if (mag > 4 * LOCK_BAND_NS) {
        s_lock_streak = 0;
        g_mclk.locked = false;
    }

    if (!g_mclk.armed) {
        telem_push(TELEM_T_MCLK, 0, g_mclk.error_ns, 0, g_mclk.ppb_ff, 0);
        return;
    }

    g_mclk.integral_ns += err;
    const int64_t imax = (int64_t)AP_MCLK_PPB_CLAMP * 1000 * AP_MCLK_KI_DEN / AP_MCLK_KI_NUM;
    if (g_mclk.integral_ns >  imax) g_mclk.integral_ns =  imax;
    if (g_mclk.integral_ns < -imax) g_mclk.integral_ns = -imax;

    // ppb = Kp * err_us + Ki * sum(err_us)
    int64_t ppb = err * AP_MCLK_KP_NUM / (1000LL * AP_MCLK_KP_DEN)
                + g_mclk.integral_ns * AP_MCLK_KI_NUM / (1000LL * AP_MCLK_KI_DEN);
    if (ppb >  AP_MCLK_PPB_CLAMP) ppb =  AP_MCLK_PPB_CLAMP;
    if (ppb < -AP_MCLK_PPB_CLAMP) ppb = -AP_MCLK_PPB_CLAMP;
    g_mclk.ppb_target = (int32_t)ppb;

    // SLEW LIMIT -- the constraint whose absence cost two bench sessions on
    // the FPGA (MCR_REPLACEMENT.md): stepping the clock at loop rate produced
    // underrun storms. It applies to the phase term only.
    int32_t step_max = AP_MCLK_SLEW_PPB_PER_S / AP_MCLK_UPDATE_HZ;
    if (step_max < 1) step_max = 1;
    int32_t d = g_mclk.ppb_target - g_mclk.ppb_applied;
    if (d >  step_max) d =  step_max;
    if (d < -step_max) d = -step_max;
    g_mclk.ppb_applied += d;
    apply();

    jb_stats_t jst;
    jb_get_stats(&jst);
    telem_push(TELEM_T_MCLK, g_mclk.locked ? TELEM_F_LOCKED : 0, g_mclk.error_ns,
               g_mclk.ppb_applied, jst.level_frames, (int32_t)jst.frames_underrun);
}
