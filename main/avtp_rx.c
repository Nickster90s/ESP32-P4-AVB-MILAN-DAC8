#include "avtp_rx.h"
#include "app_config.h"
#include "rate.h"
#include "jitterbuf.h"
#include "gptp.h"
#include "avb_util.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

// AAF header (IEEE 1722-2016 7.2), offsets from the subtype byte:
//   0 subtype  1 sv|ver|mr|rsv|tv  2 seq  3 rsv|tu  4..11 stream_id
//  12..15 avtp_timestamp  16 format  17..18 nsr(4)|rsv(2)|channels(10)
//  19 bit_depth  20..21 stream_data_length  22 rsv|sp|evt  23 rsv  24.. data
#define AAF_HDR_LEN         24
#define AAF_FMT_INT_32BIT   0x02
#define AAF_FMT_INT_24BIT   0x03
#define AAF_FMT_INT_16BIT   0x04
#define AAF_NSR_48K         0x05

// CRF header (IEEE 1722-2016 10.4):
//   0 subtype  1 sv|ver|mr|rsv|fs|tu  2 seq  3 type  4..11 stream_id
//  12..15 pull(3)|base_frequency(29)  16..17 crf_data_length
//  18..19 timestamp_interval  20.. 64-bit timestamps
#define CRF_HDR_LEN         20

// A presentation time that jumps by more than this against the frame count
// is a discontinuity (talker restart, source switch), not clock drift.
#define PT_JUMP_NS          1000000
#define ACTIVE_MS           100

typedef struct {
    bool     bound;
    uint8_t  sid[8];
    uint32_t gen;                 // bumps on every (re)bind
} binding_t;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static binding_t s_aaf, s_crf;
static avtp_rx_stats_t s_st;

// AAF stream state -- touched only by the receive task, reset on rebind.
static uint32_t s_aaf_gen_seen;
static bool     s_aaf_started;
static uint8_t  s_aaf_last_seq;
static uint64_t s_aaf_next_idx;           // index the next in-sequence packet starts at
static int64_t  s_aaf_last_pt;
static uint16_t s_aaf_last_nframes;
static int8_t   s_slot_to_ch[64];
// Talker rate window: PT advance against sample advance.
static uint64_t s_rw_idx0;
static int64_t  s_rw_pt0;
static bool     s_rw_open;

// Published timeline (read by the media clock on core 0, written here).
static uint64_t s_tl_idx;
static int64_t  s_tl_pt;
static uint32_t s_tl_ms;
static bool     s_tl_valid;

static volatile uint32_t s_aaf_rx_ms, s_crf_rx_ms;
static volatile uint32_t s_peak[AP_NCH];

// CRF
static uint32_t s_crf_gen_seen;
static bool     s_crf_started;
static uint8_t  s_crf_last_seq;
static int64_t  s_crf_win_ts0;
static uint64_t s_crf_win_n;              // timestamp intervals since ts0

void avtp_rx_init(void)
{
    memset(&s_st, 0, sizeof(s_st));
    for (int i = 0; i < (int)sizeof(s_slot_to_ch); i++)
        s_slot_to_ch[i] = i < AP_NCH ? (int8_t)i : -1;   // stream channel n -> DAC n
}

static void bind(binding_t *b, const uint8_t *sid)
{
    taskENTER_CRITICAL(&s_mux);
    memcpy(b->sid, sid, 8);
    b->bound = true;
    b->gen++;
    taskEXIT_CRITICAL(&s_mux);
}

static void unbind(binding_t *b)
{
    taskENTER_CRITICAL(&s_mux);
    b->bound = false;
    b->gen++;
    taskEXIT_CRITICAL(&s_mux);
}

void avtp_rx_bind_aaf(const uint8_t *sid)
{
    bind(&s_aaf, sid);
    taskENTER_CRITICAL(&s_mux);
    s_tl_valid = false;
    taskEXIT_CRITICAL(&s_mux);
    s_st.aaf_transit_min_us = INT32_MAX;
    s_st.aaf_ppb_valid = false;
}
void avtp_rx_unbind_aaf(void)
{
    unbind(&s_aaf);
    taskENTER_CRITICAL(&s_mux);
    s_tl_valid = false;
    taskEXIT_CRITICAL(&s_mux);
}
void avtp_rx_bind_crf(const uint8_t *sid)   { bind(&s_crf, sid); }
void avtp_rx_unbind_crf(void)               { unbind(&s_crf); }

// Is this packet for the bound stream? Returns the binding generation, or 0.
static uint32_t match(binding_t *b, const uint8_t *sid)
{
    uint32_t gen = 0;
    taskENTER_CRITICAL(&s_mux);
    if (b->bound && memcmp(b->sid, sid, 8) == 0) gen = b->gen;
    taskEXIT_CRITICAL(&s_mux);
    return gen;
}

// The low 32 bits of gPTP ns, extended to 64 against a nearby reference: the
// packet's own receive stamp, which is within milliseconds of it. No clock
// read per packet.
static inline int64_t extend_pt(uint32_t pt32, int64_t ref_ns)
{
    return ref_ns + (int32_t)(pt32 - (uint32_t)ref_ns);
}

static inline uint64_t ns_to_idx(int64_t ns, uint32_t fs)
{
    uint64_t s = (uint64_t)ns / 1000000000ULL, r = (uint64_t)ns % 1000000000ULL;
    return s * fs + (r * fs + 500000000ULL) / 1000000000ULL;
}

void avtp_rx_aaf(const uint8_t *p, uint32_t len, const eth_ts_time_t *ts)
{
    if (len < AAF_HDR_LEN) return;
    uint32_t gen = match(&s_aaf, p + 4);
    if (!gen) { s_st.aaf_other_stream++; return; }
    s_st.aaf_packets++;
    s_aaf_rx_ms = avb_ms();

    if (gen != s_aaf_gen_seen) {                 // fresh bind: forget the old stream
        s_aaf_gen_seen = gen;
        s_aaf_started = false;
    }

    uint8_t  format = p[16];
    uint16_t nsr_ch = rd16(p + 17);
    uint8_t  nsr = nsr_ch >> 12;
    uint16_t nch = nsr_ch & 0x3FF;
    uint8_t  depth = p[19];
    uint16_t dlen = rd16(p + 20);
    uint32_t bps = format == AAF_FMT_INT_32BIT ? 4 : format == AAF_FMT_INT_24BIT ? 3
                 : format == AAF_FMT_INT_16BIT ? 2 : 0;
    if (dlen > len - AAF_HDR_LEN) dlen = (uint16_t)(len - AAF_HDR_LEN);
    // 48 kHz only (rate.c), and the rate must be the one we run at: a 96 kHz
    // stream written into a 48 kHz ring would play at half speed.
    if (!bps || nch == 0 || nch > 64 || nsr != AAF_NSR_48K || rate_hz() != 48000 ||
        dlen % (nch * bps)) {
        s_st.aaf_bad_format++;
        return;
    }
    uint32_t nframes = dlen / (nch * bps);
    if (!nframes) { s_st.aaf_bad_format++; return; }
    s_st.aaf_channels = (uint8_t)nch;
    s_st.aaf_bit_depth = depth;
    s_st.aaf_format = format;
    s_st.aaf_frames_per_pkt = (uint16_t)nframes;

    uint8_t seq = p[2];
    bool tv = p[1] & 0x01;
    if (p[3] & 0x01) s_st.aaf_tu++;
    if (!tv) s_st.aaf_tv_clear++;

    int64_t ref = ts ? eth_ts_to_ns(ts) : gptp_now_ns();
    if (!ts) s_st.aaf_no_rx_ts++;
    int64_t pt = tv ? extend_pt(rd32(p + 12), ref) : 0;

    uint64_t idx;
    if (!s_aaf_started) {
        // Cannot place it yet: without a timestamp there is no index, and
        // before gPTP has set our clock the receive stamp is seconds off, so
        // the 32-bit PT would be extended into the wrong second.
        if (!tv || !g_gptp.locked) return;
        idx = ns_to_idx(pt, 48000);
        s_aaf_started = true;
        s_rw_open = false;
        s_st.aaf_transit_min_us = INT32_MAX;
        s_st.aaf_ppb_valid = false;
    } else {
        uint8_t gap = (uint8_t)(seq - s_aaf_last_seq);
        if (gap != 1) s_st.aaf_seq_errors++;
        // Duplicate, or "ahead" by more than half the sequence space -- which
        // is really an old, reordered packet. Either way it must not move the
        // index; the samples it carries have already been placed or played.
        if (gap == 0 || gap > 128) return;
        idx = s_aaf_next_idx + (uint64_t)(gap - 1) * s_aaf_last_nframes;
        if (tv) {
            // Discontinuity check on the PT step, not on PT x fs (see header).
            int64_t want = s_aaf_last_pt +
                           (int64_t)((idx - (s_aaf_next_idx - s_aaf_last_nframes)) *
                                     1000000000ULL / 48000);
            int64_t jump = pt - want;
            if (jump > PT_JUMP_NS || jump < -PT_JUMP_NS) {
                idx = (s_aaf_next_idx - s_aaf_last_nframes) +
                      (int64_t)((pt - s_aaf_last_pt) * 48000 / 1000000000LL);
                s_st.aaf_resyncs++;
                s_rw_open = false;
            }
        } else {
            pt = s_aaf_last_pt + (int64_t)((idx - (s_aaf_next_idx - s_aaf_last_nframes)) *
                                           1000000000ULL / 48000);
        }
    }
    // The talker's media clock rate, measured from its own timestamps: over a
    // 2 s window, the gPTP time its PTs advanced against the time the same
    // number of samples takes at nominal 48 kHz. PTs are computed numbers, not
    // measurements, so this is clean -- it is the feed-forward that lets the
    // DAC follow a talker that is not gPTP-derived (media_clock.c).
    if (tv) {
        if (!s_rw_open) {
            s_rw_open = true; s_rw_idx0 = idx; s_rw_pt0 = pt;
        } else if (pt - s_rw_pt0 >= 2000000000LL) {
            int64_t elapsed = pt - s_rw_pt0;
            int64_t nominal = (int64_t)((idx - s_rw_idx0) * 1000000000ULL / 48000);
            int64_t ppb = (nominal - elapsed) * 1000000000LL / elapsed;
            if (ppb > -300000 && ppb < 300000) {
                s_st.aaf_ppb = (int32_t)ppb;
                s_st.aaf_ppb_valid = true;
            }
            s_rw_idx0 = idx; s_rw_pt0 = pt;
        }
    }

    s_aaf_last_seq = seq;
    s_aaf_last_pt = pt;
    s_aaf_last_nframes = (uint16_t)nframes;
    s_aaf_next_idx = idx + nframes;

    if (ts) {
        int32_t transit = (int32_t)((pt - ref) / 1000);
        s_st.aaf_transit_us = transit;
        if (transit < s_st.aaf_transit_min_us) s_st.aaf_transit_min_us = transit;
    }

    taskENTER_CRITICAL(&s_mux);
    s_tl_idx = idx;
    s_tl_pt = pt;
    s_tl_ms = s_aaf_rx_ms;
    s_tl_valid = true;
    taskEXIT_CRITICAL(&s_mux);

    const uint8_t *data = p + AAF_HDR_LEN;
    jb_write(idx, nframes, nch, s_slot_to_ch, data, bps);

    // Input meter, first frame of the packet only: 1 in 6 samples is plenty
    // for a peak meter and keeps this path short.
    for (uint32_t c = 0; c < nch && c < AP_NCH; c++) {
        const uint8_t *s = data + c * bps;
        int32_t v = (int32_t)(((uint32_t)s[0] << 24) | ((uint32_t)s[1] << 16));
        uint32_t a = (uint32_t)(v < 0 ? -(int64_t)v : v);
        if (a > s_peak[c]) s_peak[c] = a;
    }
}

void avtp_rx_crf(const uint8_t *p, uint32_t len, const eth_ts_time_t *ts)
{
    (void)ts;
    if (len < CRF_HDR_LEN + 8) return;
    uint32_t gen = match(&s_crf, p + 4);
    if (!gen) { s_st.crf_other_stream++; return; }
    s_st.crf_packets++;
    s_crf_rx_ms = avb_ms();

    if (gen != s_crf_gen_seen) {
        s_crf_gen_seen = gen;
        s_crf_started = false;
    }

    uint32_t pb = rd32(p + 12);
    uint32_t base = pb & 0x1FFFFFFF;
    uint16_t dlen = rd16(p + 16);
    uint16_t interval = rd16(p + 18);
    uint32_t n = dlen / 8;
    if ((uint32_t)(len - CRF_HDR_LEN) / 8 < n) n = (len - CRF_HDR_LEN) / 8;
    if (!n || !base || !interval) return;
    s_st.crf_base_hz = base;
    s_st.crf_ts_interval = interval;

    uint8_t seq = p[2];
    if (s_crf_started && (uint8_t)(seq - s_crf_last_seq) != 1) {
        s_st.crf_seq_errors++;
        s_crf_started = false;                   // restart the rate window
    }
    s_crf_last_seq = seq;

    // Rate of the CRF media clock against gPTP: timestamps are `interval`
    // media samples apart, so over a window the elapsed gPTP time against the
    // nominal one is the talker clock's error. Pull must be 1/1 for this.
    int64_t last = (int64_t)rd64(p + CRF_HDR_LEN + 8 * (n - 1));
    if (!s_crf_started) {
        s_crf_started = true;
        s_crf_win_ts0 = last;
        s_crf_win_n = 0;
        return;
    }
    s_crf_win_n += n;
    int64_t elapsed = last - s_crf_win_ts0;
    if (elapsed >= 2000000000LL && (pb >> 29) == 0) {
        int64_t nominal = (int64_t)(s_crf_win_n * interval * 1000000000ULL / base);
        if (nominal > 0)
            s_st.crf_ppb = (int32_t)((nominal - elapsed) * 1000000000LL / elapsed);
        s_crf_win_ts0 = last;
        s_crf_win_n = 0;
    }
}

bool avtp_rx_timeline(uint64_t *idx, int64_t *pt_ns, uint32_t max_age_ms)
{
    bool ok;
    taskENTER_CRITICAL(&s_mux);
    ok = s_tl_valid && s_aaf.bound && (avb_ms() - s_tl_ms) <= max_age_ms;
    if (ok) { *idx = s_tl_idx; *pt_ns = s_tl_pt; }
    taskEXIT_CRITICAL(&s_mux);
    return ok;
}

bool avtp_rx_aaf_active(void) { return s_aaf.bound && s_st.aaf_packets && avb_ms() - s_aaf_rx_ms < ACTIVE_MS; }
bool avtp_rx_crf_active(void) { return s_crf.bound && s_st.crf_packets && avb_ms() - s_crf_rx_ms < ACTIVE_MS; }

void avtp_rx_get_stats(avtp_rx_stats_t *out) { *out = s_st; }

void avtp_rx_take_peaks(uint32_t *out)
{
    for (int c = 0; c < AP_NCH; c++) { out[c] = s_peak[c]; s_peak[c] = 0; }
}
