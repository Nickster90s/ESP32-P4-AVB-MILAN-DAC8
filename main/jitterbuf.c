#include "jitterbuf.h"
#include "rate.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

// ---------------------------------------------------------------------------
// The ring = the I2S DMA buffers, learned from the TX interrupt.
//
// Slots are counted UNWRAPPED from the moment the channel started: the DMA
// begins at descriptor 0, so slot s lives in buffer (s / F) % N at frame s % F.
// An absolute AoIP sample index A lives in slot A + s_off; s_off is set by the
// anchor and moved only by a step.
// ---------------------------------------------------------------------------
#define JB_MAX_BUFS  (AP_RING_FRAMES / 16)

static int32_t  *s_buf[JB_MAX_BUFS];
static uint32_t  s_nbufs;
static uint32_t  s_F, s_fshift;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_mapped;        // buffers learned so far (first lap)
static bool     s_ready;
static uint32_t s_next_k;        // descriptor expected to finish next
static uint64_t s_dma_end;       // unwrapped slot the DMA has read up to
static int64_t  s_t_isr;         // esp_timer us of the last TX interrupt
// THE DMA'S TIME BASE, FILTERED (2026-12-04). The interrupt's own timestamp
// carries its latency: another interrupt, a critical section, the driver's
// auto_clear before our callback. A late one made dma_pos_now() lag by that
// much, the DMA's read head was taken to be earlier than it was, and a packet
// landing in that gap was written where the DMA had already read: lost, and
// no counter could see it. s_t_ref follows the EARLIEST interrupts (the least
// latency): it drops to any earlier-than-predicted one at once and rises
// towards later ones by 1/64 per interrupt (the APLL's few tens of ppm).
static int64_t  s_t_ref_q8;      // us << 8
static bool     s_ref_ok;
volatile bool   g_jb_filt = true;        // /api/transit?filt=0|1 (A/B)
uint32_t g_isr_late_hist[JB_ISR_LATE_BINS];   // 5 us bins of (interrupt - filtered base)
uint32_t g_isr_late_max_us;
static int64_t  s_off;           // slot = A + s_off
static bool     s_anchored;
static uint64_t s_rx_head;
static jb_stats_t s_st;
static uint32_t s_isr_max_us;
static int64_t  s_t_enable, s_t_first;   // channel enable, first TX interrupt (esp_timer us)

static int64_t s_t_enable_end;
void jb_mark_enable(int64_t t0, int64_t t1) { s_t_enable = t0; s_t_enable_end = t1; }
uint32_t jb_enable_us(void) { return (uint32_t)(s_t_enable_end - s_t_enable); }

// Frames between the memory the DMA has read and the DAC pins (DMA FIFO + I2S
// TX FIFO), from the first EOF: descriptor 0 is fully pushed out of memory
// once F - depth frames have been played. -1 if not measured.
int32_t jb_dma_depth_frames(void)
{
    if (!s_t_enable || !s_t_first) return -1;
    const int64_t played = (s_t_first - s_t_enable) * (int64_t)rate_hz() / 1000000;
    return (int32_t)s_F - (int32_t)played;
}
uint32_t jb_first_eof_us(void) { return s_t_first ? (uint32_t)(s_t_first - s_t_enable) : 0; }

// ---------------------------------------------------------------------------
// OUTPUT GAIN. The PCM1690 is already at 0 dB (its attenuators only cut), and
// the breakout takes VOUT+ alone -- half the differential swing. Digital gain
// is the remaining lever: Q16, applied as packets are written, saturating so
// a hot source clips instead of wrapping. -60..+4 dB (the web page's volume),
// kept in NVS. Mute is not kept: after a power cycle there is sound again.
// ---------------------------------------------------------------------------
#include <math.h>
#include "nvs.h"
static volatile uint32_t s_gain_q16 = 65536;
static int s_gain_db;
static volatile bool s_mute;

static void gain_apply(int db)
{
    if (db < JB_GAIN_MIN_DB) db = JB_GAIN_MIN_DB;
    if (db > JB_GAIN_MAX_DB) db = JB_GAIN_MAX_DB;
    s_gain_db = db;
    s_gain_q16 = s_mute ? 0 : (uint32_t)lroundf(65536.0f * powf(10.0f, db / 20.0f));
}

void jb_set_gain_db(int db)
{
    gain_apply(db);
    nvs_handle_t h;
    if (nvs_open("out", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "gain_db", s_gain_db);
        nvs_commit(h);
        nvs_close(h);
    }
}

void jb_set_mute(bool on)
{
    s_mute = on;
    gain_apply(s_gain_db);
}

bool jb_get_mute(void) { return s_mute; }

int jb_get_gain_db(void) { return s_gain_db; }

static void gain_load(void)
{
    nvs_handle_t h; int32_t v = 0;
    if (nvs_open("out", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_i32(h, "gain_db", &v);
        nvs_close(h);
    }
    gain_apply((int)v);
}

void jb_init(void)
{
    gain_load();
    memset(&s_st, 0, sizeof(s_st));
    s_rx_head = 0;
}

void jb_attach_dma(uint32_t nbufs, uint32_t frames_per_buf)
{
    s_nbufs = nbufs;
    s_F = frames_per_buf;
    s_fshift = 0;
    while ((1u << s_fshift) < s_F) s_fshift++;
    s_mapped = 0; s_ready = false; s_next_k = 0; s_dma_end = 0;
}

bool jb_ready(void) { return s_ready; }

void IRAM_ATTR jb_isr_sent(void *buf)
{
    int64_t t = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_mux);
    if (!s_ready) {
        // First lap: descriptors finish in order from 0, so this is buffer
        // s_mapped. Record it.
        s_buf[s_mapped++] = (int32_t *)buf;
        s_dma_end += s_F;
        s_next_k = s_mapped % s_nbufs;
        if (s_mapped == s_nbufs) s_ready = true;
    } else {
        uint32_t k = s_next_k, adv = 1;
        if (s_buf[k] != buf) {
            // An interrupt was late enough to cover two descriptors: find
            // which one this is. Position stays exact; only the count shows it.
            for (uint32_t j = 0; j < s_nbufs; j++) {
                if (s_buf[j] == buf) { adv = ((j + s_nbufs - k) % s_nbufs) + 1; k = j; break; }
            }
            s_st.isr_gaps++;
        }
        s_dma_end += (uint64_t)adv * s_F;
        s_next_k = (k + 1) % s_nbufs;

        const int64_t tq = t << 8;
        if (!s_ref_ok) {
            s_t_ref_q8 = tq; s_ref_ok = true;
        } else {
            const int64_t period_q8 = (int64_t)s_F * 256000000LL / (int64_t)rate_hz();
            const int64_t pred = s_t_ref_q8 + (int64_t)adv * period_q8;
            const int64_t late = tq - pred;
            if (late <= 0) s_t_ref_q8 = tq;
            else {
                s_t_ref_q8 = pred + late / 64;
                const uint32_t us = (uint32_t)(late >> 8);
                if (us > g_isr_late_max_us) g_isr_late_max_us = us;
                g_isr_late_hist[us / 5 < JB_ISR_LATE_BINS ? us / 5 : JB_ISR_LATE_BINS - 1]++;
            }
        }
    }
    s_t_isr = t;
    if (!s_t_first && s_t_enable) s_t_first = t;

    // Underrun: the descriptor just played held frames nobody wrote.
    if (s_anchored) {
        int64_t a_end   = (int64_t)s_dma_end - s_off;
        int64_t a_start = a_end - (int64_t)s_F;
        int64_t head    = (int64_t)s_rx_head;
        if (head < a_end) {
            int64_t from = head > a_start ? head : a_start;
            s_st.frames_underrun += (uint32_t)(a_end - from);
        }
    }
    portEXIT_CRITICAL_ISR(&s_mux);

    uint32_t us = (uint32_t)(esp_timer_get_time() - t);
    if (us > s_isr_max_us) s_isr_max_us = us;
}

// Where the DMA is now, in unwrapped slots: the last interrupt's position plus
// the frames played since. Clamped, so a stalled interrupt cannot make the
// estimate run away.
static int64_t dma_pos_now(int64_t *off_out)
{
    portENTER_CRITICAL(&s_mux);
    uint64_t e = s_dma_end;
    int64_t  ti = g_jb_filt && s_ref_ok ? (s_t_ref_q8 >> 8) : s_t_isr;
    int64_t  off = s_off;
    portEXIT_CRITICAL(&s_mux);
    int64_t el = (esp_timer_get_time() - ti) * (int64_t)rate_hz() / 1000000;
    if (el < 0) el = 0;
    if (el > 2 * (int64_t)s_F) el = 2 * (int64_t)s_F;
    if (off_out) *off_out = off;
    return (int64_t)e + el;
}

static void clear_ring(void)
{
    const size_t bytes = (size_t)s_F * AP_NCH * sizeof(int32_t);
    for (uint32_t k = 0; k < s_mapped; k++) {
        memset(s_buf[k], 0, bytes);
        esp_cache_msync(s_buf[k], bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
    }
}

void jb_reset(uint64_t playout_idx)
{
    if (!s_ready) return;
    int64_t pos = dma_pos_now(NULL) - AP_I2S_FIFO_FRAMES;   // slot at the DAC
    portENTER_CRITICAL(&s_mux);
    s_off = pos - (int64_t)playout_idx;
    s_rx_head = playout_idx;
    s_anchored = true;
    portEXIT_CRITICAL(&s_mux);
    clear_ring();
}

uint64_t jb_playout_idx(void)
{
    int64_t off;
    int64_t pos = dma_pos_now(&off) - AP_I2S_FIFO_FRAMES;
    return (uint64_t)(pos - off);
}

uint64_t jb_rx_head(void)
{
    portENTER_CRITICAL(&s_mux);
    uint64_t v = s_rx_head;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

void jb_step_playout(int64_t delta_frames)
{
    // playout = pos - off, so moving playout by +delta is off -= delta. What
    // was written under the old mapping would now play at the wrong time:
    // clear it. A step is audible either way.
    portENTER_CRITICAL(&s_mux);
    s_off -= delta_frames;
    s_st.playout_steps++;
    portEXIT_CRITICAL(&s_mux);
    clear_ring();
}

static inline void sync_out(int32_t *p, size_t frames)
{
    if (frames)
        esp_cache_msync(p, frames * AP_NCH * sizeof(int32_t),
                        ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

// The DMA's read head as an absolute index: a frame before it is not heard.
int64_t jb_play_peek(void)
{
    int64_t off;
    const int64_t head_slot = dma_pos_now(&off) + AP_DMA_AHEAD_FRAMES;
    return head_slot - off;
}

// AAF (and AM824), STRAIGHT FROM THE ETHERNET DMA BUFFER (eth_ts.c, avtp_rx.c;
// the word layout is AVB16's jitterbuf.c).
//
// AAF samples are 32-bit big endian. They start 24 bytes after the AVTP
// header, which sits at byte 14 or 18 of the frame, so every sample starts at
// byte 2 of a word: sample b0 b1 b2 b3 (b0 = MSB) is the top half of word k
// and the bottom half of word k+1:
//
//     word k   = [ x  x  b0 b1 ]  (bytes 0..3 of the word, little-endian load)
//     word k+1 = [ b2 b3 y  y  ]
//
// The I2S slot wants the same 32-bit MSB-justified value as a native int32
// (the PCM1690 converts the top 24 bits). AM824 (IEC 61883-6) quadlets are
// [label s0 | s1 s2] (8 bytes further on, the CIP header): 24 bits, low byte 0.
// `wd` points at word k of the first sample; each word is loaded exactly once
// (non-cached memory: every load is a bus access). `nch_wire` channels per
// frame on the wire, the first `nch_use` go to output channels ch0.. . The
// written rows are written back to memory (the DMA reads memory, not cache).
// Returns false if the packet was dropped whole (late / future).
bool jb_write_aaf_words(uint64_t first_idx, uint32_t nframes, uint32_t nch_wire,
                        uint32_t ch0, uint32_t nch_use, const volatile uint32_t *wd,
                        uint32_t *peaks, bool am824)
{
    if (!nframes || !nch_wire) { s_st.pkt_malformed++; return false; }
    if (!s_ready || !s_anchored) return false;
    int64_t off;
    const int64_t read_a = dma_pos_now(&off) + AP_DMA_AHEAD_FRAMES - off;
    const int64_t ahead = (int64_t)first_idx - read_a;
    if (ahead + (int64_t)nframes <= 0) { s_st.pkt_late++; return false; }
    if (ahead + (int64_t)nframes > AP_FUTURE_GUARD_FRAMES) { s_st.pkt_future++; return false; }
    if (ch0 + nch_use > AP_NCH) nch_use = ch0 < AP_NCH ? AP_NCH - ch0 : 0;

    const uint32_t gain = s_gain_q16;
    int32_t *seg = NULL; size_t seg_n = 0;       // contiguous run to write back
    uint32_t a = *wd++;
    for (uint32_t f = 0; f < nframes; f++) {
        const int64_t ix = (int64_t)first_idx + f;
        if (ix < read_a) {                          // already read: skip, keep the carry word
            s_st.frames_part_late++;
            wd += nch_wire;
            a = wd[-1];
            continue;
        }
        const uint64_t slot = (uint64_t)(ix + off) & AP_RING_MASK;
        int32_t *row = s_buf[(slot >> s_fshift) % s_nbufs] + (slot & (s_F - 1)) * AP_NCH;
        if (!seg || row != seg + seg_n * AP_NCH) { sync_out(seg, seg_n); seg = row; seg_n = 0; }
        seg_n++;
        for (uint32_t c = 0; c < nch_wire; c++) {
            const uint32_t b = *wd++;
            if (c < nch_use) {
                uint32_t u;
                if (am824) u = (a >> 24) << 24 | (b & 0xff) << 16 | (b & 0xff00);            // s0 s1 s2 0
                else       u = (a >> 16 & 0xff) << 24 | (a >> 24) << 16 | (b & 0xff) << 8 | (b >> 8 & 0xff);
                int32_t v = (int32_t)u;
                if (peaks && f == 0) {
                    const int32_t sv = v >> 8;
                    const uint32_t m = (uint32_t)(sv < 0 ? -sv : sv);
                    if (m > peaks[c]) peaks[c] = m;         // `peaks` points at channel ch0
                }
                if (gain != 65536) {
                    // Output gain, saturating: clip at full scale, never wrap.
                    const int64_t g = ((int64_t)v * gain) >> 16;
                    v = g > INT32_MAX ? INT32_MAX : g < INT32_MIN ? INT32_MIN : (int32_t)g;
                }
                row[AP_OUT_SLOT(ch0 + c)] = v;
            }
            a = b;
        }
    }
    sync_out(seg, seg_n);

    const uint64_t end = first_idx + nframes;
    portENTER_CRITICAL(&s_mux);
    if ((int64_t)end - (int64_t)s_rx_head > 0) s_rx_head = end;
    s_st.pkt_written++;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

void jb_peek_peaks(uint32_t peaks[AP_NCH])
{
    for (int c = 0; c < AP_NCH; c++) peaks[c] = 0;
    if (!s_ready) return;
    int64_t pos = dma_pos_now(NULL);
    const int32_t *b = s_buf[((uint64_t)pos >> s_fshift) % s_nbufs];
    for (uint32_t f = 0; f < s_F; f++) {
        for (int c = 0; c < AP_NCH; c++) {
            int32_t v = b[f * AP_NCH + AP_OUT_SLOT(c)];
            uint32_t a = (uint32_t)(v < 0 ? -(int64_t)v : v);
            if (a > peaks[c]) peaks[c] = a;
        }
    }
}

void jb_get_stats(jb_stats_t *out)
{
    uint64_t play = s_ready ? jb_playout_idx() : 0;
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    out->rx_head     = s_rx_head;
    portEXIT_CRITICAL(&s_mux);
    out->playout_idx  = play;
    out->level_frames = (int32_t)((int64_t)out->rx_head - (int64_t)play);
}

uint32_t jb_take_isr_max_us(void)
{
    uint32_t v = s_isr_max_us;
    s_isr_max_us = 0;
    return v;
}
