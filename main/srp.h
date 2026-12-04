// IEEE 802.1Qat SRP for a listener-only end station: MSRP Domain + Listener
// declarations, MVRP membership of the SR class VLAN, and a registrar table of
// the TalkerAdvertise attributes the bridge propagates to us.
//
// Ported from the FPGA (firmware/srp.c), keeping every interop fix it paid
// for:
//   - AttributeListLength INCLUDES the inner EndMark (off by 2 and the bridge
//     drops everything after the first attribute).
//   - NEW for the first two declarations after attach, then JoinIn. JoinMt
//     forever leaves the bridge half-registered and it answers TalkerFailed.
//   - Listener declares READY at enable time, not AskingFailed: Milan talkers
//     (Auvitran, MOTU) hold the stream back from an AskingFailed listener.
//   - MVRP carries no AttributeListLength (unlike MSRP).
//   - The Domain we declare follows the bridge's (priority remaps otherwise
//     end in failure 0x13, SR class priority mismatch).
//
// Changed from the FPGA:
//   - Several listener declarations at once (one per stream input). The FPGA
//     declared only the most recent, so binding CRF dropped the AAF reservation.
//   - No talker: this is a DAC.
//   - A received LeaveAll triggers an immediate re-declaration. The bridge's
//     leave timer (600-1000 ms) is shorter than our 1 s join period, so
//     waiting for the next period could let a reservation lapse -- a plausible
//     cause of the FPGA's "talker stops sourcing after LeaveAll" stalls.

#ifndef SRP_H
#define SRP_H

#include <stdint.h>
#include <stdbool.h>

#define SRP_MAX_LISTENERS       2
#define SRP_MAX_REMOTE_TALKERS  8

#define MSRP_LISTENER_ASKFAILED 1
#define MSRP_LISTENER_READY     2

typedef struct {
    bool     valid;
    uint8_t  stream_id[8];
    uint8_t  dest_mac[6];
    uint16_t vlan_id;
    uint16_t max_frame_size;
    uint16_t max_interval_frames;
    uint8_t  priority_and_rank;
    uint32_t accumulated_latency_ns;
    bool     failed;                // last seen as TalkerFailed
    uint8_t  failure_code;
    uint8_t  failure_bridge[8];
    uint32_t last_seen_ms;
} srp_talker_t;

typedef struct {
    bool     domain_received;
    uint8_t  sr_class, sr_prio;
    uint16_t sr_vid;
    uint32_t tx_pdus, rx_pdus, rx_leaveall;
    uint32_t rx_talker_adv, rx_talker_failed, rx_listener, rx_domain;
} srp_stats_t;

// Called (on the AVB control task) for every TalkerAdvertise heard, so a
// saved-state binding that only knows the talker or dest MAC can learn the
// stream_id.
typedef void (*srp_talker_cb_t)(const uint8_t *stream_id, const uint8_t *dest_mac);

void srp_init(const uint8_t mac[6], srp_talker_cb_t on_talker);

// Declare (stream_id non-NULL) or withdraw (NULL) listener slot `slot`.
void srp_listener_set(int slot, const uint8_t *stream_id);

void srp_rx(const uint8_t *frame, uint32_t len);   // MSRP or MVRP, whole frame
void srp_poll(void);

// Copy of the registrar entry for `stream_id`; false if not heard / aged out.
bool srp_find_talker(const uint8_t *stream_id, srp_talker_t *out);
// True once a TalkerAdvertise matching listener `slot` has been seen.
bool srp_listener_talker_seen(int slot);

void srp_get_stats(srp_stats_t *out);

#endif // SRP_H
