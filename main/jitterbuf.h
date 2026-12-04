// Timestamp-indexed jitter buffer: the whole receive data plane.
//
// One ring addressed by ABSOLUTE media sample index. For AVB that index is
// derived from the AAF presentation time on the first packet of a stream
// (gPTP ns x fs) and then advanced by the frame count, so it stays continuous
// even when the talker's media clock is not gPTP-derived (see avtp_rx.c).
//
// Single writer (the EMAC receive task, via avtp_rx), single reader (the
// audio_out task). The
// only shared mutable state is two 64-bit counters, guarded by a spinlock
// because a 32-bit core tears a 64-bit read.

#ifndef JITTERBUF_H
#define JITTERBUF_H

#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"

typedef struct {
    uint64_t rx_head;          // highest (timestamp + fpp) written, absolute
    uint64_t playout_idx;      // next frame the reader will hand to the DAC
    uint32_t pkt_written;
    uint32_t pkt_late;         // arrived after playout had passed -- dropped
    uint32_t pkt_future;       // timestamp beyond the guard -- dropped
    uint32_t pkt_malformed;
    uint32_t frames_underrun;  // read with nothing written -> silence emitted
    uint32_t playout_steps;    // servo gave up and stepped the pointer
    int32_t  level_frames;     // rx_head - playout_idx, last observed
} jb_stats_t;

void jb_init(void);

// Reset the ring and place the playout pointer. Called on (re)anchor only.
void jb_reset(uint64_t playout_idx);

// Write one packet's worth of audio.
//
//   first_idx   absolute sample index of the OLDEST frame in the packet
//   nframes     frames in the packet (fpp)
//   nslots      channels interleaved per frame on the wire
//   slot_to_ch  slot -> local channel, or -1 to discard that slot
//   data        nframes * nslots big-endian samples of `bps` bytes each
//   bps         2, 3 or 4 (AAF INT_16BIT / INT_24BIT / INT_32BIT)
//
// Returns true if the packet landed, false if it was dropped (late/future).
bool jb_write(uint64_t first_idx, uint32_t nframes, uint32_t nslots,
              const int8_t *slot_to_ch, const uint8_t *data, uint32_t bps);

// Hand `nframes` interleaved AP_NCH frames to the caller and advance the
// playout pointer. Frames nobody wrote come out as silence and are counted.
// The region read is zeroed, so a packet that arrives late cannot be heard
// a ring-length later.
void jb_read(int32_t *dst, uint32_t nframes);

uint64_t jb_playout_idx(void);
uint64_t jb_rx_head(void);
void     jb_step_playout(int64_t delta_frames);

void jb_get_stats(jb_stats_t *out);

#endif // JITTERBUF_H
