// IEEE 1722.1 AVDECC entity for a Milan listener: ADP, AECP (AEM + Milan
// vendor unique), ACMP with Milan binding and probing.
//
// Entity model (listener only -- this is a DAC):
//
//   ENTITY
//   CONFIGURATION 0
//     AUDIO_UNIT 0 (48 kHz)
//       STREAM_PORT_INPUT 0
//     STREAM_INPUT 0   "Audio Input"        AAF, 1..8 ch, 32/24-bit
//     STREAM_INPUT 1   "Media Clock Input"  CRF 48 kHz
//     AVB_INTERFACE 0
//     CLOCK_SOURCE 0   Internal (gPTP-derived)
//     CLOCK_SOURCE 1   Audio Input stream
//     CLOCK_SOURCE 2   Media Clock Input stream
//     CLOCK_DOMAIN 0
//     LOCALE 0 / STRINGS 0
//
// Stream channel n plays on DAC output n+1. No AUDIO_CLUSTER / AUDIO_MAP yet
// (the FPGA endpoint shipped the same way and Hive accepted it); per-channel
// routing is a later addition.
//
// MILAN BINDING (Milan 5.5): a controller's CONNECT_RX (BIND_RX) names only
// the talker entity and stream index. We answer at once, store the binding
// (it survives reboot), and PROBE the talker ourselves with CONNECT_TX
// (PROBE_TX) to learn stream_id and destination MAC -- whenever the talker is
// present on ADP, again after it reboots, and every few seconds while it does
// not answer. The FPGA deferred the controller's response until the talker
// answered (plain 1722.1); Milan wants the answer now and the probing status
// reported in GET_STREAM_INFO.

#ifndef AVDECC_H
#define AVDECC_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define AVDECC_N_INPUTS     2
#define AVDECC_INPUT_AAF    0
#define AVDECC_INPUT_CRF    1

#define AVDECC_CLK_INTERNAL 0
#define AVDECC_CLK_AAF      1
#define AVDECC_CLK_CRF      2

// Milan probing status (GET_STREAM_INFO / GET_STREAM_INPUT_INFO_EX)
#define PROBING_DISABLED    0
#define PROBING_PASSIVE     1
#define PROBING_ACTIVE      2
#define PROBING_COMPLETED   3

typedef struct {
    bool     bound;                 // a controller bound this input to a talker
    uint8_t  talker_id[8];
    uint16_t talker_uid;
    bool     talker_present;        // talker currently advertised on ADP
    uint8_t  probing;
    uint8_t  acmp_status;           // of the last probe
    bool     connected;             // stream identity known, stream bound
    uint8_t  stream_id[8];
    uint8_t  dest_mac[6];
    uint16_t vlan_id;
    uint32_t probes_sent, probe_timeouts;
    uint32_t media_locked, media_unlocked, interrupted;
} avdecc_input_info_t;

typedef struct {
    uint32_t adp_tx, adp_rx, aecp_rx, aecp_tx, acmp_rx, acmp_tx;
    uint32_t unsol_tx;
    uint16_t clock_source;
    bool     clock_locked;
    uint8_t  unsol_controllers;
} avdecc_stats_t;

// Bind / unbind a stream on the data path. Called on the AVB control task.
typedef void (*avdecc_stream_cb_t)(int input, const uint8_t *stream_id, const uint8_t *dest_mac);

esp_err_t avdecc_init(const uint8_t mac[6], avdecc_stream_cb_t on_bind, avdecc_stream_cb_t on_unbind);

void avdecc_rx(const uint8_t *frame, uint32_t len);   // whole frame, AVTP control subtype
void avdecc_poll(void);                                // every ~10 ms from the AVB task

// SRP saw a TalkerAdvertise: refresh MSRP-derived stream info.
void avdecc_talker_advertised(const uint8_t *stream_id, const uint8_t *dest_mac);

void avdecc_get_input(int input, avdecc_input_info_t *out);
void avdecc_get_stats(avdecc_stats_t *out);
const uint8_t *avdecc_entity_id(void);
const char *avdecc_entity_name(void);
void avdecc_set_entity_name(const char *name);

// Forget both bindings (console escape hatch for a stale saved state).
void avdecc_unbind_all(void);

#endif // AVDECC_H
