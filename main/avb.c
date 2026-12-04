#include "avb.h"
#include "app_config.h"
#include "avb_util.h"
#include "eth_ts.h"
#include "gptp.h"
#include "srp.h"
#include "avdecc.h"
#include "avtp_rx.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "avb";

// Whole control frames, VLAN tag removed. MSRP PDUs from a bridge with many
// streams can approach a full frame, so the item is sized for one.
typedef struct {
    uint16_t len;
    uint8_t  frame[1518];
} ctl_item_t;

static QueueHandle_t  s_ctl_q;
static avb_rx_stats_t s_rx;
static uint8_t        s_dmac[AVDECC_N_INPUTS][6];
static bool           s_dmac_set[AVDECC_N_INPUTS];

// ---------------------------------------------------------------------------
// L2 dispatcher -- EMAC receive task, every frame
// ---------------------------------------------------------------------------

static void to_control(const uint8_t *frame, uint32_t hdr, uint32_t len, uint16_t et)
{
    static ctl_item_t it;          // receive task only: one at a time
    uint32_t body = len - hdr;
    if (body + 14 > sizeof(it.frame)) body = sizeof(it.frame) - 14;
    memcpy(it.frame, frame, 12);                 // dst + src
    wr16(it.frame + 12, et);
    memcpy(it.frame + 14, frame + hdr, body);
    it.len = (uint16_t)(14 + body);
    if (xQueueSend(s_ctl_q, &it, 0) != pdTRUE) s_rx.control_dropped++;
}

static bool l2_dispatch(const uint8_t *f, uint32_t len, const eth_ts_time_t *ts)
{
    if (len < 14) return false;
    uint32_t hdr = 14;
    uint16_t et = rd16(f + 12);
    if (et == ETHERTYPE_VLAN) {
        // Class A streams arrive tagged (VID 2, PCP 3).
        if (len < 18) return false;
        et = rd16(f + 16);
        hdr = 18;
        s_rx.vlan_tagged++;
    }

    switch (et) {
    case ETHERTYPE_PTP:
        s_rx.ptp++;
        if (hdr == 14) gptp_rx(f, len, ts);
        return true;

    case ETHERTYPE_AVTP: {
        if (len < hdr + 4) return true;
        const uint8_t *pdu = f + hdr;
        switch (pdu[0]) {
        case AVTP_SUBTYPE_AAF:
            s_rx.aaf++;
            avtp_rx_aaf(pdu, len - hdr, ts);
            break;
        case AVTP_SUBTYPE_CRF:
            s_rx.crf++;
            avtp_rx_crf(pdu, len - hdr, ts);
            break;
        case AVTP_SUBTYPE_ADP:
        case AVTP_SUBTYPE_AECP:
        case AVTP_SUBTYPE_ACMP:
            s_rx.control++;
            to_control(f, hdr, len, et);
            break;
        default:
            s_rx.other_avtp++;
            break;
        }
        return true;
    }

    case ETHERTYPE_MSRP:
    case ETHERTYPE_MVRP:
        s_rx.msrp++;
        to_control(f, hdr, len, et);
        return true;

    default:
        return false;                           // IP, ARP: lwIP's
    }
}

// ---------------------------------------------------------------------------
// Binding: AVDECC decided which stream an input plays
// ---------------------------------------------------------------------------

static void on_bind(int input, const uint8_t *sid, const uint8_t *dmac)
{
    if (input == AVDECC_INPUT_AAF) avtp_rx_bind_aaf(sid);
    else avtp_rx_bind_crf(sid);
    srp_listener_set(input, sid);

    // The stream's multicast address into the EMAC's perfect filter. The
    // bridge forwards it to us only once our Listener declaration lands.
    int other = input ^ 1;
    if (!(s_dmac_set[other] && memcmp(s_dmac[other], dmac, 6) == 0))
        eth_ts_mac_filter_add(dmac);
    memcpy(s_dmac[input], dmac, 6);
    s_dmac_set[input] = true;
}

static void on_unbind(int input, const uint8_t *sid, const uint8_t *dmac)
{
    (void)sid; (void)dmac;
    if (input == AVDECC_INPUT_AAF) avtp_rx_unbind_aaf();
    else avtp_rx_unbind_crf();
    srp_listener_set(input, NULL);
    if (s_dmac_set[input]) {
        int other = input ^ 1;
        if (!(s_dmac_set[other] && memcmp(s_dmac[other], s_dmac[input], 6) == 0))
            eth_ts_mac_filter_del(s_dmac[input]);
        s_dmac_set[input] = false;
    }
}

static void on_talker_advertise(const uint8_t *sid, const uint8_t *dmac)
{
    avdecc_talker_advertised(sid, dmac);
}

// ---------------------------------------------------------------------------
// AVB control task -- core 1
// ---------------------------------------------------------------------------

static void avb_task(void *arg)
{
    (void)arg;
    static ctl_item_t it;
    for (;;) {
        if (xQueueReceive(s_ctl_q, &it, pdMS_TO_TICKS(10)) == pdTRUE) {
            uint16_t et = rd16(it.frame + 12);
            if (et == ETHERTYPE_AVTP) avdecc_rx(it.frame, it.len);
            else srp_rx(it.frame, it.len);
            // Drain what else is queued before the timers run.
            while (xQueueReceive(s_ctl_q, &it, 0) == pdTRUE) {
                et = rd16(it.frame + 12);
                if (et == ETHERTYPE_AVTP) avdecc_rx(it.frame, it.len);
                else srp_rx(it.frame, it.len);
            }
        }
        srp_poll();
        avdecc_poll();
    }
}

esp_err_t avb_start(void)
{
    const uint8_t *mac = eth_ts_mac();
    avtp_rx_init();
    srp_init(mac, on_talker_advertise);
    ESP_ERROR_CHECK(avdecc_init(mac, on_bind, on_unbind));

    // 3 of the EMAC's 8 perfect filters; each bound stream takes one more.
    eth_ts_mac_filter_add(MAC_NEAREST_BRIDGE);   // gPTP, MSRP
    eth_ts_mac_filter_add(MAC_MVRP);
    eth_ts_mac_filter_add(MAC_AVDECC);

    s_ctl_q = xQueueCreate(16, sizeof(ctl_item_t));
    if (!s_ctl_q) return ESP_ERR_NO_MEM;
    eth_ts_register_l2_cb(l2_dispatch);

    BaseType_t ok = xTaskCreatePinnedToCore(avb_task, "avb", 6144, NULL,
                                            AP_PRIO_AVB, NULL, AP_CORE_CONTROL);
    ESP_LOGI(TAG, "AVB control task up");
    return ok == pdPASS ? ESP_OK : ESP_FAIL;
}

void avb_get_rx_stats(avb_rx_stats_t *out) { *out = s_rx; }
