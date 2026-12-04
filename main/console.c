// UART console.
//
// The escape hatch: anything that can take the device off the network or
// wedge a binding must be reachable from here without the network.

#include "console.h"
#include "rate.h"
#include "app_config.h"
#include "media_clock.h"
#include "mclk_hw.h"
#include "pcm1690.h"
#include "gptp.h"
#include "srp.h"
#include "avdecc.h"
#include "avtp_rx.h"
#include "avb.h"
#include "eth_ts.h"
#include "jitterbuf.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static void help(void)
{
    printf(
      "\n"
      "  s            status\n"
      "  a [0|1]      media clock phase loop: disarm / arm (toggle if no arg)\n"
      "  o <us>       output offset against presentation time, +-%d us\n"
      "  r            re-anchor the playout pointer now\n"
      "  y <rx> <tx>  timestamp latency, ns (MAC to wire), e.g. 'y 300 100'\n"
      "  n <name>     entity name\n"
      "  u            forget both stream bindings (stale saved state)\n"
      "  m [0|1]      DAC mute\n"
      "  b            reboot\n"
      "  ?            this help\n\n", AP_OFFSET_US_MAX);
}

static const char *probing_name(uint8_t p)
{
    static const char *const n[] = { "disabled", "passive", "active", "completed" };
    return p < 4 ? n[p] : "?";
}

static void print_input(const char *label, int i)
{
    avdecc_input_info_t in;
    avdecc_get_input(i, &in);
    if (!in.bound) { printf("  %-8s unbound\n", label); return; }
    printf("  %-8s talker %02x%02x%02x%02x%02x%02x%02x%02x[%u] %s  probing %s (acmp %u, %u probes)\n",
           label, in.talker_id[0], in.talker_id[1], in.talker_id[2], in.talker_id[3],
           in.talker_id[4], in.talker_id[5], in.talker_id[6], in.talker_id[7],
           (unsigned)in.talker_uid, in.talker_present ? "present" : "not seen",
           probing_name(in.probing), in.acmp_status, (unsigned)in.probes_sent);
    if (in.connected)
        printf("           stream %02x%02x%02x%02x%02x%02x:%02x%02x -> %02x:%02x:%02x:%02x:%02x:%02x"
               "  msrp talker %s\n",
               in.stream_id[0], in.stream_id[1], in.stream_id[2], in.stream_id[3],
               in.stream_id[4], in.stream_id[5], in.stream_id[6], in.stream_id[7],
               in.dest_mac[0], in.dest_mac[1], in.dest_mac[2],
               in.dest_mac[3], in.dest_mac[4], in.dest_mac[5],
               srp_listener_talker_seen(i) ? "registered" : "NOT SEEN");
}

static void status(void)
{
    jb_stats_t jb; jb_get_stats(&jb);
    avtp_rx_stats_t a; avtp_rx_get_stats(&a);
    avb_rx_stats_t rx; avb_get_rx_stats(&rx);
    srp_stats_t sp; srp_get_stats(&sp);
    avdecc_stats_t ad; avdecc_get_stats(&ad);

    printf("\n  entity    \"%s\"  %02x%02x%02x%02x%02x%02x%02x%02x  link %s\n",
           avdecc_entity_name(),
           avdecc_entity_id()[0], avdecc_entity_id()[1], avdecc_entity_id()[2],
           avdecc_entity_id()[3], avdecc_entity_id()[4], avdecc_entity_id()[5],
           avdecc_entity_id()[6], avdecc_entity_id()[7], eth_ts_link_up() ? "up" : "DOWN");
    printf("  gPTP      %s%s  offset %lld ns  link delay %lld ns  nrr %d ppb  rate %d ppb  steps %u\n",
           g_gptp.locked ? "LOCKED" : (g_gptp.have_master ? "acquiring" : "no master"),
           g_gptp.as_capable ? ", asCapable" : ", NOT asCapable",
           (long long)g_gptp.offset_ns, (long long)g_gptp.mean_path_delay_ns,
           (int)g_gptp.nrr_ppb, (int)g_gptp.rate_ppb, (unsigned)g_gptp.step_count);
    printf("            sync %u  fup %u  announce %u  pdelay req in %u / resp out %u  "
           "our req %u / resp in %u  timeouts %u\n",
           (unsigned)g_gptp.rx_sync, (unsigned)g_gptp.rx_followup, (unsigned)g_gptp.rx_announce,
           (unsigned)g_gptp.rx_pdelay_req, (unsigned)g_gptp.tx_pdelay_resp,
           (unsigned)g_gptp.tx_pdelay_req, (unsigned)g_gptp.rx_pdelay_resp,
           (unsigned)g_gptp.pdelay_timeouts);
    if (g_gptp.gm_valid)
        printf("            GM %02x%02x%02x%02x%02x%02x%02x%02x  prio %u  class %u  steps removed %u\n",
               g_gptp.gm_id[0], g_gptp.gm_id[1], g_gptp.gm_id[2], g_gptp.gm_id[3],
               g_gptp.gm_id[4], g_gptp.gm_id[5], g_gptp.gm_id[6], g_gptp.gm_id[7],
               g_gptp.gm_priority1, g_gptp.gm_class, g_gptp.gm_steps_removed);
    printf("  SRP       domain %s prio %u vid %u  tx %u rx %u  leaveall %u  talker adv %u failed %u\n",
           sp.domain_received ? "heard" : "default", sp.sr_prio, sp.sr_vid,
           (unsigned)sp.tx_pdus, (unsigned)sp.rx_pdus, (unsigned)sp.rx_leaveall,
           (unsigned)sp.rx_talker_adv, (unsigned)sp.rx_talker_failed);
    printf("  AVDECC    clock source %u %s  aecp %u/%u  acmp %u/%u  unsol %u ctl, %u sent\n",
           ad.clock_source, ad.clock_locked ? "locked" : "unlocked",
           (unsigned)ad.aecp_rx, (unsigned)ad.aecp_tx, (unsigned)ad.acmp_rx,
           (unsigned)ad.acmp_tx, ad.unsol_controllers, (unsigned)ad.unsol_tx);
    print_input("audio", AVDECC_INPUT_AAF);
    print_input("clock", AVDECC_INPUT_CRF);
    printf("  AAF       %u pkts  %u ch x %u-bit, %u frames/pkt  seq err %u  bad fmt %u  resync %u\n"
           "            arrives %d us before PT (min %d)  talker rate %d ppb\n",
           (unsigned)a.aaf_packets, a.aaf_channels, a.aaf_bit_depth, a.aaf_frames_per_pkt,
           (unsigned)a.aaf_seq_errors, (unsigned)a.aaf_bad_format, (unsigned)a.aaf_resyncs,
           (int)a.aaf_transit_us, (int)(a.aaf_transit_min_us == INT32_MAX ? 0 : a.aaf_transit_min_us),
           (int)a.aaf_ppb);
    printf("  CRF       %u pkts  seq err %u  %u Hz / %u  rate %d ppb\n",
           (unsigned)a.crf_packets, (unsigned)a.crf_seq_errors, (unsigned)a.crf_base_hz,
           a.crf_ts_interval, (int)a.crf_ppb);
    printf("  mclk      %s %s %s  timeline %s  err %d ns (%d frames)  ff %d ppb (talker %d)  "
           "phase %d ppb  anchors %u  steps %u\n",
           g_mclk.armed ? "ARMED" : "disarmed", g_mclk.anchored ? "anchored" : "unanchored",
           g_mclk.locked ? "LOCKED" : "unlocked", g_mclk.on_stream ? "stream PT" : "gPTP",
           (int)g_mclk.error_ns, (int)g_mclk.error_frames, (int)g_mclk.ppb_ff,
           (int)g_mclk.ppb_talker, (int)g_mclk.ppb_applied, (unsigned)g_mclk.anchors,
           (unsigned)g_mclk.reset_steps);
    printf("  buffer    level %d frames  underruns %u  late %u  early %u\n",
           (int)jb.level_frames, (unsigned)jb.frames_underrun,
           (unsigned)jb.pkt_late, (unsigned)jb.pkt_future);
    printf("  rx        ptp %u  aaf %u  crf %u  control %u  msrp %u  dropped %u\n\n",
           (unsigned)rx.ptp, (unsigned)rx.aaf, (unsigned)rx.crf, (unsigned)rx.control,
           (unsigned)rx.msrp, (unsigned)rx.control_dropped);
}

static void console_task(void *arg)
{
    (void)arg;
    char line[96];
    printf("\nAVB DAC8 -- '?' for help\n");

    for (;;) {
        if (!fgets(line, sizeof(line), stdin)) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        char *p = line;
        while (*p == ' ') p++;
        char cmd = *p++;
        while (*p == ' ') p++;
        char *arg = p;
        arg[strcspn(arg, "\r\n")] = 0;

        switch (cmd) {
        case 's': status(); break;
        case '?': help(); break;
        case 'a': mclk_arm(*arg ? (atoi(arg) != 0) : !mclk_is_armed()); break;
        case 'o':
            if (*arg) mclk_set_offset_us(atoi(arg));
            printf("offset %d us\n", (int)mclk_get_offset_us());
            break;
        case 'r': mclk_anchor(); break;
        case 'y': {
            int32_t rx_ns, tx_ns;
            eth_ts_get_latency_ns(&rx_ns, &tx_ns);
            if (*arg) {
                char *end;
                rx_ns = strtol(arg, &end, 10);
                tx_ns = strtol(end, NULL, 10);
                eth_ts_set_latency_ns(rx_ns, tx_ns);
            }
            printf("timestamp latency rx %d ns, tx %d ns\n", (int)rx_ns, (int)tx_ns);
            break;
        }
        case 'n':
            if (*arg) { avdecc_set_entity_name(arg); printf("name -> %s\n", arg); }
            break;
        case 'u': avdecc_unbind_all(); printf("bindings cleared\n"); break;
        case 'm': pcm1690_set_mute(*arg ? (atoi(arg) != 0) : true); break;
        case 'b': esp_restart(); break;
        case '\n': case '\r': case 0: break;
        default: printf("? '%c'\n", cmd); break;
        }
    }
}

esp_err_t console_start(void)
{
    setvbuf(stdin, NULL, _IONBF, 0);
    BaseType_t ok = xTaskCreatePinnedToCore(console_task, "console", 4096, NULL,
                                            AP_PRIO_CONTROL - 1, NULL, AP_CORE_CONTROL);
    return ok == pdPASS ? ESP_OK : ESP_FAIL;
}
