// AVTP stream reception: AAF audio into the jitter buffer, CRF media clock
// observed, and the presentation-time TIMELINE the media clock locks to.
//
// Everything here runs on the EMAC receive task (core 0), once per frame,
// before lwIP. 8000 AAF packets a second at class A: no allocation, no
// logging, no blocking.
//
// THE TIMELINE. An AAF packet says "the first sample in me is presented at
// gPTP time PT". On the first packet of a stream the sample index is
// PT x fs, which puts the stream on the same index space as the gPTP-derived
// one the media clock uses when no stream is bound. After that the index
// advances by the frame count (sequence gaps included), NOT by re-deriving it
// from PT: a talker whose media clock is not gPTP-locked produces PTs that
// walk away from PT x fs, and re-deriving would click every time the walk
// crossed a sample. The latest (index, PT) pair is published for the media
// clock, which converges the DAC onto it -- that is what makes the DAC follow
// the talker's clock rather than just gPTP's.

#ifndef AVTP_RX_H
#define AVTP_RX_H

#include <stdint.h>
#include <stdbool.h>
#include "eth_ts.h"

typedef struct {
    // AAF
    uint32_t aaf_packets;
    uint32_t aaf_other_stream;     // AAF for a stream we are not bound to
    uint32_t aaf_seq_errors;
    uint32_t aaf_bad_format;       // unsupported format / rate / length
    uint32_t aaf_tv_clear;         // timestamp not valid
    uint32_t aaf_tu;               // talker flagged timestamp uncertain
    uint32_t aaf_resyncs;          // presentation-time discontinuity
    uint32_t aaf_no_rx_ts;
    uint8_t  aaf_channels;         // as last received
    uint8_t  aaf_bit_depth;
    uint8_t  aaf_format;
    uint16_t aaf_frames_per_pkt;
    int32_t  aaf_transit_us;       // PT - arrival, last packet (how early it came)
    int32_t  aaf_transit_min_us;   // smallest since bind
    int32_t  aaf_ppb;              // talker media clock against gPTP, from PTs
    bool     aaf_ppb_valid;
    // CRF
    uint32_t crf_packets;
    uint32_t crf_other_stream;
    uint32_t crf_seq_errors;
    uint32_t crf_base_hz;
    uint16_t crf_ts_interval;
    int32_t  crf_ppb;              // CRF media clock against gPTP, last window
} avtp_rx_stats_t;

void avtp_rx_init(void);

// Bind / unbind. Called from the AVB control task.
void avtp_rx_bind_aaf(const uint8_t *stream_id);
void avtp_rx_unbind_aaf(void);
void avtp_rx_bind_crf(const uint8_t *stream_id);
void avtp_rx_unbind_crf(void);

// From the L2 dispatcher: `pdu` points at the AVTP subtype byte.
void avtp_rx_aaf(const uint8_t *pdu, uint32_t len, const eth_ts_time_t *ts);
void avtp_rx_crf(const uint8_t *pdu, uint32_t len, const eth_ts_time_t *ts);

// Latest (sample index, presentation time) of the bound AAF stream. False if
// no stream is bound or none has arrived within `max_age_ms`.
bool avtp_rx_timeline(uint64_t *idx, int64_t *pt_ns, uint32_t max_age_ms);

// Receiving right now (a packet within the last 100 ms)?
bool avtp_rx_aaf_active(void);
bool avtp_rx_crf_active(void);

void avtp_rx_get_stats(avtp_rx_stats_t *out);

// Peak |sample| per DAC channel since the last call, 32-bit full scale.
void avtp_rx_take_peaks(uint32_t *out);          // AP_NCH entries

#endif // AVTP_RX_H
