// Media clock: the loop that makes the DAC present each sample at the time
// the network says it should, and keeps doing it.
//
// One controller, one buffer. MCR_REPLACEMENT.md (FPGA) records what happens
// when that is violated: two controllers on one buffer produced underrun
// storms twice. Here there is exactly one actuator (the APLL trim) and one
// observable (playout phase against the timeline). Do not add a second.
//
// THE TIMELINE -- what "the sample that should be at the DAC now" means:
//
//   AAF stream bound and arriving   the talker's presentation times
//                                   (avtp_rx.h): sample n is presented at
//                                   PT_a + (n - idx_a) / fs.
//   otherwise                       gPTP itself: sample n at n / fs. The DAC
//                                   idles on silence, locked, so a stream that
//                                   starts later plays without a re-anchor --
//                                   its first index is PT x fs, the same space.
//
// THE ACTUATOR = feed-forward + phase term:
//   feed-forward   gPTP servo integral (this board's crystal against the
//                  grandmaster, since the APLL and the PTP clock share one
//                  crystal) PLUS, with a stream, the talker's own media clock
//                  rate against gPTP, measured from its PTs (avtp_rx). Neither
//                  looks at the buffer, so neither is a second controller.
//   phase term     a slewed PI on the playout error, ALWAYS ARMED here. The
//                  AoIP receiver could leave it off because its talker was
//                  gPTP-equivalent by definition; an AVB talker need not be.

#ifndef MEDIA_CLOCK_H
#define MEDIA_CLOCK_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    bool     armed;            // phase term acting on the clock
    bool     anchored;         // playout pointer placed on the timeline
    bool     on_stream;        // timeline = AAF presentation times (else gPTP)
    int32_t  error_ns;         // last phase error: + = we are late
    int32_t  error_frames;
    int32_t  ppb_target;       // what the PI loop wants
    int32_t  ppb_applied;      // phase term after the slew limiter
    int32_t  ppb_ff;           // feed-forward: crystal + talker rate
    int32_t  ppb_talker;       // the talker part of it
    int64_t  integral_ns;
    uint32_t anchors;          // re-anchor count
    uint32_t reset_steps;      // error exceeded the band; pointer was stepped
    uint32_t dma_depth_frames;
    bool     locked;           // |error| inside the lock band for a while
} mclk_state_t;

extern mclk_state_t g_mclk;

esp_err_t mclk_init(uint32_t dma_depth_frames);

// Place the playout pointer on the timeline. Called when gPTP first locks,
// after any gPTP step, and when the timeline source changes.
void mclk_anchor(void);

void mclk_arm(bool on);
bool mclk_is_armed(void);

// Extra output delay on top of presentation time, for aligning against other
// listeners by ear or scope. 0 = present exactly at PT.
void     mclk_set_offset_us(int32_t us);
int32_t  mclk_get_offset_us(void);

// Called from the audio task, once per I2S block. Runs the loop at
// AP_MCLK_UPDATE_HZ and does nothing on the other calls.
void mclk_tick(void);

#endif // MEDIA_CLOCK_H
