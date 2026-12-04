#include "telem.h"
#include <math.h>
#include "app_config.h"
#include "rate.h"
#include "gptp.h"
#include "media_clock.h"
#include "mclk_hw.h"
#include "jitterbuf.h"
#include "avtp_rx.h"
#include "avb.h"
#include "srp.h"
#include "avdecc.h"
#include "eth_ts.h"
#include "audio_out.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <string.h>
#include <stdio.h>

static const char *TAG = "telem";

#define TELEM_PORT_STREAM   7778
#define TELEM_PORT_STATS    7779
#define RING_N              256

typedef struct {
    uint32_t t_ms;
    uint8_t  type;
    uint8_t  pad;
    uint16_t flags;
    int32_t  a, b, c, d;
} rec_t;

static rec_t   s_ring[RING_N];
static volatile uint32_t s_wr, s_rd;
static uint32_t s_dest_ip;
static uint16_t s_dest_port = TELEM_PORT_STREAM;

void telem_set_dest(uint32_t ip, uint16_t port)
{
    s_dest_ip   = ip;
    s_dest_port = port ? port : TELEM_PORT_STREAM;
}

void telem_push(uint8_t type, uint16_t flags, int32_t a, int32_t b, int32_t c, int32_t d)
{
    uint32_t w = s_wr;
    uint32_t next = (w + 1) % RING_N;
    if (next == s_rd) return;          // full: drop, never block
    rec_t *r = &s_ring[w];
    r->t_ms  = (uint32_t)(esp_timer_get_time() / 1000);
    r->type  = type;
    r->flags = flags;
    r->a = a; r->b = b; r->c = c; r->d = d;
    s_wr = next;
}

// ---------------------------------------------------------------------------
// Stats reply -- SELF-DESCRIBING, parsed by name.
//
// Emitted as newline-separated "key=value" text rather than a packed struct.
// That is deliberate and it costs nothing at 1 Hz: a packed reply is exactly
// what produced two wrong conclusions from stale hand-counted offsets, and
// growing one by 8 bytes once killed a port outright for reasons never found.
// ---------------------------------------------------------------------------

static int build_stats(char *out, size_t cap)
{
    jb_stats_t jb;        jb_get_stats(&jb);
    avtp_rx_stats_t a;    avtp_rx_get_stats(&a);
    avb_rx_stats_t rx;    avb_get_rx_stats(&rx);
    srp_stats_t sp;       srp_get_stats(&sp);
    avdecc_stats_t ad;    avdecc_get_stats(&ad);
    avdecc_input_info_t in0, in1;
    avdecc_get_input(AVDECC_INPUT_AAF, &in0);
    avdecc_get_input(AVDECC_INPUT_CRF, &in1);
    int32_t lat_rx, lat_tx;
    eth_ts_get_latency_ns(&lat_rx, &lat_tx);

    int n = snprintf(out, cap,
        "v=4\n"
        "uptime_ms=%u\n"
        "rate_hz=%u\n"
        "link_up=%d\n"
        "ptp_locked=%d\n"
        "ptp_have_master=%d\n"
        "ptp_as_capable=%d\n"
        "ptp_offset_ns=%lld\n"
        "ptp_filtered_ns=%lld\n"
        "ptp_path_delay_ns=%lld\n"
        "ptp_nrr_ppb=%d\n"
        "ptp_rate_ppb=%d\n"
        "ptp_out_ppb=%d\n"
        "ptp_steps=%u\n"
        "ptp_phase_shifts=%u\n"
        "ptp_rx_sync=%u\n"
        "ptp_rx_followup=%u\n"
        "ptp_rx_announce=%u\n"
        "ptp_rx_pdelay_req=%u\n"
        "ptp_rx_pdelay_resp=%u\n"
        "ptp_tx_pdelay_req=%u\n"
        "ptp_tx_pdelay_resp=%u\n"
        "ptp_tx_failed=%u\n"
        "ptp_pdelay_timeouts=%u\n"
        "ptp_pdelay_rejected=%u\n"
        "ptp_lost_followup=%u\n"
        "ptp_orphan_followup=%u\n"
        "ptp_no_hw_ts=%u\n"
        "ptp_rx_dropped=%u\n"
        "ptp_sync_timeouts=%u\n"
        "ptp_gm=%02x%02x%02x%02x%02x%02x%02x%02x\n"
        "ptp_gm_changes=%u\n"
        "ts_latency_rx_ns=%d\n"
        "ts_latency_tx_ns=%d\n"
        "mclk_armed=%d\n"
        "mclk_anchored=%d\n"
        "mclk_locked=%d\n"
        "mclk_on_stream=%d\n"
        "mclk_error_ns=%d\n"
        "mclk_error_frames=%d\n"
        "mclk_ppb_target=%d\n"
        "mclk_ppb_applied=%d\n"
        "mclk_ppb_ff=%d\n"
        "mclk_ppb_talker=%d\n"
        "mclk_lsb_ppb=%u\n"
        "mclk_anchors=%u\n"
        "mclk_reset_steps=%u\n"
        "mclk_offset_us=%d\n"
        "jb_level_frames=%d\n"
        "jb_underrun_frames=%u\n"
        "jb_pkt_written=%u\n"
        "jb_pkt_late=%u\n"
        "jb_pkt_future=%u\n"
        "jb_playout_steps=%u\n"
        "aaf_packets=%u\n"
        "aaf_other_stream=%u\n"
        "aaf_seq_errors=%u\n"
        "aaf_bad_format=%u\n"
        "aaf_resyncs=%u\n"
        "aaf_tu=%u\n"
        "aaf_channels=%u\n"
        "aaf_bit_depth=%u\n"
        "aaf_frames_per_pkt=%u\n"
        "aaf_transit_us=%d\n"
        "aaf_transit_min_us=%d\n"
        "aaf_ppb=%d\n"
        "crf_packets=%u\n"
        "crf_seq_errors=%u\n"
        "crf_ppb=%d\n"
        "rx_ptp=%u\n"
        "rx_aaf=%u\n"
        "rx_crf=%u\n"
        "rx_control=%u\n"
        "rx_msrp=%u\n"
        "rx_control_dropped=%u\n"
        "srp_domain=%d\n"
        "srp_sr_prio=%u\n"
        "srp_sr_vid=%u\n"
        "srp_tx=%u\n"
        "srp_rx=%u\n"
        "srp_rx_leaveall=%u\n"
        "srp_talker_adv=%u\n"
        "srp_talker_failed=%u\n"
        "adp_tx=%u\n"
        "aecp_rx=%u\n"
        "aecp_tx=%u\n"
        "acmp_rx=%u\n"
        "acmp_tx=%u\n"
        "unsol_tx=%u\n"
        "unsol_controllers=%u\n"
        "clock_source=%u\n"
        "clock_locked=%d\n"
        "aaf_bound=%d\n"
        "aaf_connected=%d\n"
        "aaf_probing=%u\n"
        "aaf_talker_seen=%d\n"
        "crf_bound=%d\n"
        "crf_connected=%d\n"
        "crf_probing=%u\n"
        "audio_blocks=%u\n",
        (unsigned)(esp_timer_get_time() / 1000), (unsigned)rate_hz(), eth_ts_link_up(),
        g_gptp.locked, g_gptp.have_master, g_gptp.as_capable,
        (long long)g_gptp.offset_ns, (long long)g_gptp.filtered_ns,
        (long long)g_gptp.mean_path_delay_ns, (int)g_gptp.nrr_ppb,
        (int)g_gptp.rate_ppb, (int)g_gptp.out_ppb,
        (unsigned)g_gptp.step_count, (unsigned)g_gptp.phase_shifts,
        (unsigned)g_gptp.rx_sync, (unsigned)g_gptp.rx_followup, (unsigned)g_gptp.rx_announce,
        (unsigned)g_gptp.rx_pdelay_req, (unsigned)g_gptp.rx_pdelay_resp,
        (unsigned)g_gptp.tx_pdelay_req, (unsigned)g_gptp.tx_pdelay_resp,
        (unsigned)g_gptp.tx_failed, (unsigned)g_gptp.pdelay_timeouts,
        (unsigned)g_gptp.pdelay_rejected, (unsigned)g_gptp.lost_followup,
        (unsigned)g_gptp.orphan_followup, (unsigned)g_gptp.no_hw_ts,
        (unsigned)g_gptp.rx_dropped, (unsigned)g_gptp.sync_timeouts,
        g_gptp.gm_id[0], g_gptp.gm_id[1], g_gptp.gm_id[2], g_gptp.gm_id[3],
        g_gptp.gm_id[4], g_gptp.gm_id[5], g_gptp.gm_id[6], g_gptp.gm_id[7],
        (unsigned)g_gptp.gm_changes, (int)lat_rx, (int)lat_tx,
        g_mclk.armed, g_mclk.anchored, g_mclk.locked, g_mclk.on_stream,
        (int)g_mclk.error_ns, (int)g_mclk.error_frames,
        (int)g_mclk.ppb_target, (int)g_mclk.ppb_applied, (int)g_mclk.ppb_ff,
        (int)g_mclk.ppb_talker, (unsigned)mclk_hw_lsb_ppb(), (unsigned)g_mclk.anchors,
        (unsigned)g_mclk.reset_steps, (int)mclk_get_offset_us(),
        (int)jb.level_frames, (unsigned)jb.frames_underrun,
        (unsigned)jb.pkt_written, (unsigned)jb.pkt_late, (unsigned)jb.pkt_future,
        (unsigned)jb.playout_steps,
        (unsigned)a.aaf_packets, (unsigned)a.aaf_other_stream, (unsigned)a.aaf_seq_errors,
        (unsigned)a.aaf_bad_format, (unsigned)a.aaf_resyncs, (unsigned)a.aaf_tu,
        (unsigned)a.aaf_channels, (unsigned)a.aaf_bit_depth, (unsigned)a.aaf_frames_per_pkt,
        (int)a.aaf_transit_us, (int)(a.aaf_transit_min_us == INT32_MAX ? 0 : a.aaf_transit_min_us),
        (int)a.aaf_ppb,
        (unsigned)a.crf_packets, (unsigned)a.crf_seq_errors, (int)a.crf_ppb,
        (unsigned)rx.ptp, (unsigned)rx.aaf, (unsigned)rx.crf, (unsigned)rx.control,
        (unsigned)rx.msrp, (unsigned)rx.control_dropped,
        sp.domain_received, (unsigned)sp.sr_prio, (unsigned)sp.sr_vid,
        (unsigned)sp.tx_pdus, (unsigned)sp.rx_pdus, (unsigned)sp.rx_leaveall,
        (unsigned)sp.rx_talker_adv, (unsigned)sp.rx_talker_failed,
        (unsigned)ad.adp_tx, (unsigned)ad.aecp_rx, (unsigned)ad.aecp_tx,
        (unsigned)ad.acmp_rx, (unsigned)ad.acmp_tx, (unsigned)ad.unsol_tx,
        (unsigned)ad.unsol_controllers, (unsigned)ad.clock_source, ad.clock_locked,
        in0.bound, in0.connected, (unsigned)in0.probing,
        srp_listener_talker_seen(AVDECC_INPUT_AAF),
        in1.bound, in1.connected, (unsigned)in1.probing,
        (unsigned)audio_out_blocks());
    if (n < 0 || (size_t)n >= cap) return n;

    // Level meters, dBFS per DAC channel; -999 = digital silence.
    uint32_t pin[AP_NCH], pout[AP_NCH];
    avtp_rx_take_peaks(pin);
    audio_out_take_peaks(pout);
    const char *key[2] = { "peak_in_dbfs=", "peak_out_dbfs=" };
    for (int k = 0; k < 2; k++) {
        n += snprintf(out + n, cap - n, "%s", key[k]);
        for (int c = 0; c < AP_NCH && (size_t)n < cap; c++) {
            uint32_t v = k ? pout[c] : pin[c];
            int db = v ? (int)lround(20.0 * log10(v / 2147483648.0)) : -999;
            n += snprintf(out + n, cap - n, "%d%s", db, c + 1 < AP_NCH ? "," : "\n");
        }
    }
    return n;
}

static void telem_task(void *arg)
{
    (void)arg;
    int stream = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    int stats  = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

    struct sockaddr_in a = {
        .sin_family = AF_INET,
        .sin_addr.s_addr = htonl(INADDR_ANY),
        .sin_port = htons(TELEM_PORT_STATS),
    };
    bind(stats, (struct sockaddr *)&a, sizeof(a));

    static char txt[4096];
    uint8_t batch[sizeof(rec_t) * 16 + 4];

    for (;;) {
        // Drain the event ring to the collector.
        if (s_dest_ip) {
            uint32_t n = 0;
            batch[0] = 2;                  // record format version
            batch[1] = sizeof(rec_t);
            uint32_t off = 4;
            while (s_rd != s_wr && n < 16) {
                memcpy(batch + off, &s_ring[s_rd], sizeof(rec_t));
                off += sizeof(rec_t);
                s_rd = (s_rd + 1) % RING_N;
                n++;
            }
            if (n) {
                batch[2] = (uint8_t)n;
                batch[3] = 0;
                struct sockaddr_in d = {
                    .sin_family = AF_INET,
                    .sin_addr.s_addr = htonl(s_dest_ip),
                    .sin_port = htons(s_dest_port),
                };
                sendto(stream, batch, off, 0, (struct sockaddr *)&d, sizeof(d));
            }
        } else {
            s_rd = s_wr;                   // nobody listening; don't back up
        }

        // Answer stats queries.
        struct sockaddr_in from;
        socklen_t flen = sizeof(from);
        char q[8];
        int qn = recvfrom(stats, q, sizeof(q), MSG_DONTWAIT,
                          (struct sockaddr *)&from, &flen);
        if (qn > 0) {
            int len = build_stats(txt, sizeof(txt));
            if (len > 0) {
                sendto(stats, txt, (size_t)len, 0, (struct sockaddr *)&from, flen);
                // The querier is presumably also where the stream should go.
                if (!s_dest_ip) s_dest_ip = ntohl(from.sin_addr.s_addr);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

esp_err_t telem_start(void)
{
    BaseType_t ok = xTaskCreatePinnedToCore(telem_task, "telem", 8192, NULL,
                                            AP_PRIO_CONTROL, NULL, AP_CORE_CONTROL);
    ESP_LOGI(TAG, "stats on udp/%d, stream to udp/%d", TELEM_PORT_STATS, TELEM_PORT_STREAM);
    return ok == pdPASS ? ESP_OK : ESP_FAIL;
}
