// Ethernet bring-up plus the IEEE-1588 timestamp shim.
//
// EVERY ESP-IDF call whose exact spelling is version- or target-dependent lives
// in eth_ts.c and nowhere else. The AVB code above it is written against this
// header, so when the IDF API moves -- and the timestamping API has moved
// between versions -- exactly one file needs editing.
//
// AVB is layer 2 end to end: gPTP (0x88F7), AVTP audio/clock and AVDECC
// (0x22F0), MSRP (0x22EA) and MVRP (0x88F5) are raw Ethernet frames that lwIP
// never sees. This file hands them to one L2 callback, WITH the hardware
// receive timestamp, and sends raw frames back out, optionally returning the
// hardware transmit timestamp. IP (ARP, telemetry) still goes to lwIP.

#ifndef ETH_TS_H
#define ETH_TS_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_netif.h"

typedef struct {
    uint32_t seconds;
    uint32_t nanoseconds;
} eth_ts_time_t;

static inline int64_t eth_ts_to_ns(const eth_ts_time_t *t)
{
    return (int64_t)t->seconds * 1000000000LL + t->nanoseconds;
}

// Called from the EMAC receive task for EVERY frame before lwIP sees it.
// `ts` is NULL when the descriptor carried no stamp. Return true to consume
// the frame (it then never reaches lwIP), false to pass it on.
//
// Keep it short: it runs on the receive task, which also carries 8000 audio
// packets a second, pinned to the audio core.
typedef bool (*eth_ts_l2_cb_t)(const uint8_t *frame, uint32_t len,
                               const eth_ts_time_t *ts);

esp_err_t eth_ts_init(void);
esp_err_t eth_ts_start(void);
bool      eth_ts_link_up(void);
uint32_t  eth_ts_link_changes(void);
const uint8_t *eth_ts_mac(void);
esp_netif_t   *eth_ts_netif(void);

void eth_ts_register_l2_cb(eth_ts_l2_cb_t cb);

// --- PTP hardware clock ----------------------------------------------------

esp_err_t eth_ts_get_time(eth_ts_time_t *t);
esp_err_t eth_ts_set_time(const eth_ts_time_t *t);
int64_t   eth_ts_now_ns(void);                // 0 on failure

// Coarse step and fine rate. The gPTP servo drives these.
esp_err_t eth_ts_step_time(int64_t delta_ns);
esp_err_t eth_ts_set_rate_ppb(int32_t ppb);
int32_t   eth_ts_get_rate_ppb(void);

// Where the MAC stamps is not where the wire is: the IP101 sits between.
// These move every stamp to the wire (rx stamp earlier, tx stamp later), the
// same correction linuxptp calls ingressLatency / egressLatency.
//
// WHY THIS MATTERS MORE THAN FOR PTPv1: the bridge measures OUR link with
// Pdelay and declares the port not asCapable -- and stops sending us Sync --
// if the measured delay exceeds neighborPropDelayThresh (800 ns by default).
// Uncorrected PHY latency lands in that measurement. If the switch never
// sends Sync, this is the first thing to look at.
void eth_ts_set_latency_ns(int32_t rx_ns, int32_t tx_ns);
void eth_ts_get_latency_ns(int32_t *rx_ns, int32_t *tx_ns);

// --- Raw transmit ----------------------------------------------------------

// Send one complete Ethernet frame (from the destination MAC, no FCS). With
// `tx_ts` non-NULL the call waits for and returns the hardware TX stamp, and
// fails with ESP_ERR_TIMEOUT if the MAC produced none.
esp_err_t eth_ts_send_raw(const uint8_t *frame, uint32_t len, eth_ts_time_t *tx_ts);

// --- Receive filtering -----------------------------------------------------

// The EMAC has 8 perfect destination-address filters. AVB needs the
// nearest-bridge group (gPTP + MSRP), MVRP, AVDECC, and one per bound
// stream: 5 today, so there is room. Removing is by value.
esp_err_t eth_ts_mac_filter_add(const uint8_t mac[6]);
esp_err_t eth_ts_mac_filter_del(const uint8_t mac[6]);

// IPv4 multicast convenience (01:00:5e + low 23 bits).
esp_err_t eth_ts_mcast_allow(uint32_t group_ip);

#endif // ETH_TS_H
