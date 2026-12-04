// Board, stream geometry and servo tunables for the 8-channel AVB/Milan
// listener ("AVB DAC8").
//
// Target: Waveshare ESP32-P4-ETH  ->  PCM1690 8-channel DAC over I2S TDM8.
//
// The DAC half (pins, clocking, ring, media-clock servo) is the AoIP DAC8's
// (../esp32p4-aoip-rx, v1.1.1); the AVB values are AVB16's
// (../esp32p4-avb-usb16). Both trees are the measured history.
//
// Every number here that was learned on the FPGA bench cites where. Do not
// "tidy" a value without reading the citation first -- several of these look
// arbitrary and are not.

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

// ---------------------------------------------------------------------------
// Stream geometry
// ---------------------------------------------------------------------------

#define AP_NCH              8           // PCM1690 = 8 channels, DAC only
#define AP_BITS_PER_SAMPLE  24          // the PCM1690 converts 24 bits of each 32-bit slot

// AVB: one 8-channel AAF input (outputs 1-8) and the CRF media-clock input.
#define AP_AAF_STREAMS      1
#define AP_AAF_CH           8
// Class A: one AAF packet per stream every 125 us -> 6 frames at 48 kHz, 12 at 96.
#define AP_CLASS_A_PPS      8000

// Output order. 1: receive channel 1 plays on DAC output 8 (VOUT8) and channel
// 8 on output 1; 0: channel n on output n. Only where the samples enter the
// playout ring (jitterbuf.c) -- the controller, the meters and the web page
// keep the receive channel numbers.
#define AP_OUTPUT_REVERSED  1
#define AP_OUT_SLOT(ch)     (AP_OUTPUT_REVERSED ? AP_NCH - 1 - (ch) : (ch))

// ---------------------------------------------------------------------------
// SAMPLE RATE -- selected by a pin at boot
// ---------------------------------------------------------------------------
//
// One SPDT switch (or a jumper) to AP_PIN_RATE_SEL:
//
//     open / high  ->  48 kHz     (internal pull-up, so an unfitted switch
//                                  gives the conservative bring-up rate)
//     closed / low ->  96 kHz
//
// Read ONCE at boot, before any audio hardware is touched. Flipping it needs a
// power cycle, which is not a limitation worth engineering around: an AoIP
// sample-rate change tears down every subscription and re-anchors the media
// clock anyway, and devices in different clock domains cannot subscribe to
// each other at all.
//
// -DSAMPLE_RATE=96000 still works and PINS the rate, ignoring the switch.
// -DAP_PIN_RATE_SEL=-1 disables the switch and uses AP_RATE_DEFAULT.
//
// The controller can also set the rate (AVDECC SET_SAMPLING_RATE): stored in
// NVS "rate", the same key the AoIP firmware uses, and applied after a reboot.

#define AP_RATE_48K         48000
#define AP_RATE_96K         96000

#ifndef AP_RATE_DEFAULT
# ifdef AP_SAMPLE_RATE
#  define AP_RATE_DEFAULT   AP_SAMPLE_RATE      // -DSAMPLE_RATE pins it
#  define AP_RATE_PINNED    1
# else
#  define AP_RATE_DEFAULT   AP_RATE_48K
# endif
#endif
#ifndef AP_RATE_PINNED
# define AP_RATE_PINNED     0
#endif

#ifndef AP_PIN_RATE_SEL
// GPIO19: confirmed free on the Waveshare ESP32-P4-ETH, and confirmed NOT a
// strapping pin.
//
// BOTH CHECKS MATTER, and the second is the one that bites. This pin is tied
// to GND by a switch and read at boot, which is exactly what a strapping pin
// does -- put the rate switch on one and closing it for 96 kHz would stop the
// board booting at all, presenting as "96 kHz mode is dead" rather than as a
// pin conflict.
//
// ESP32-P4 strapping pins are GPIO34, 35, 36, 37, 38. GPIO35 low at reset
// enters the serial bootloader; GPIO36 = 0 with GPIO35 = 0 is an invalid
// combination with undefined behaviour. Keep the rate switch off all five.
//
// The board's Ethernet occupies 28/29/30/31/34/35/49/50/52 (RMII + MDIO), so
// avoid those too if you move this pin.
#define AP_PIN_RATE_SEL     19      // to GND = 96 kHz; open = 48 kHz
#endif

// Sync LED (sync_led.c): GPIO -> resistor (~1 k) -> LED -> GND. On = PTP and
// media clock locked. -1 = no LED. Same rules as above: off the strapping and
// Ethernet pins.
#define AP_PIN_SYNC_LED     15

// ---------------------------------------------------------------------------
// What each rate demands of the PCM1690  (datasheet SBAS448B, Table 5,
// software control, 24-bit)
// ---------------------------------------------------------------------------
//
//   format                        max fS    SCKI        BCK      pins
//   I2S TDM                       48 kHz    256/512 fs  256 fs   DIN1
//   I2S TDM                       96 kHz    128/256 fs  128 fs   DIN1/2  <- two wires
//   high-speed I2S TDM            96 kHz    256 fs      256 fs   DIN1    <- what we use
//   high-speed I2S TDM           192 kHz    128 fs      128 fs   DIN1/2  <- out of scope
//
// THE COINCIDENCE THAT MAKES A BOOT PIN ENOUGH:
//
//     48 kHz: SCKI = 512 fs = 24.576 MHz
//     96 kHz: SCKI = 256 fs = 24.576 MHz
//
// SCKI IS THE SAME FREQUENCY AT BOTH RATES. Only BCK changes (12.288 ->
// 24.576 MHz). So the DAC's system clock is a FIXED 24.576 MHz oscillator that
// never needs reconfiguring, and the PCM1690's automatic sampling-mode
// detection -- which keys on the SCKI:LRCK ratio -- lands on single rate at
// 48 kHz and dual rate at 96 kHz by itself. Nothing to set, nothing to rewire.
//
// That fixed 24.576 MHz comes from a SECOND I2S port used as nothing but an
// MCLK generator (AP_PIN_I2S_MCLK). It cannot come from the audio port's own
// MCLK, because at 96 kHz that would make the bclk divider 1 and the hardware
// will not go below 2. Both ports divide the same APLL, so the SCKI:LRCK ratio
// is exact and constant -- which is the only thing the datasheet demands:
//
//   "does not need a specific phase relationship between the audio interface
//    clocks (LRCK, BCK) and the system clock (SCKI), but does require a
//    specific frequency relationship (ratiometric)"
//
// Keep it that way. If the SCKI-to-LRCK relationship ever shifts by more than
// +-2 BCK the DAC stops, forces its outputs to VCOM and needs 38/fS to
// recover. One APLL cannot drift against itself; two oscillators will.

#define AP_SCKI_HZ          24576000    // fixed, both rates
#define AP_I2S_MCLK_MULTIPLE 1024       // audio port, internal: BCK divider 4, even -> 50 % duty (BCK is also SCKI)

// Slot width is NOT a free choice. The PCM1690's TDM formats require
// BCK = 256 fs, and 8 slots x 32 bits is exactly 256 fs. 24-bit slots give
// 192 fs, which the part rejects at every rate -- so it is not the workaround
// for ESP-IDF issue #14311, however much it looks like one.
#define AP_SLOT_BIT_WIDTH   32
#define AP_BCK_FS           (AP_NCH * AP_SLOT_BIT_WIDTH)    // 256 fs

// ---------------------------------------------------------------------------
// Buffers are sized for the FASTEST rate and under-filled at the slower one
// ---------------------------------------------------------------------------

#define AP_RATE_MAX         AP_RATE_96K

// Blocks per second, held constant across rates so the audio task wakes at the
// same cadence either way: 16 frames at 48 kHz, 32 at 96 kHz.
//
// 16 IS THE FLOOR, not a round number -- the Espressif AES67 work on this chip
// found DMA descriptors below 16 frames unreliable under load. 48 kHz sits
// exactly on that limit.
#define AP_BLOCKS_PER_S     3000
#define AP_DMA_FRAMES_MAX   (AP_RATE_MAX / AP_BLOCKS_PER_S)

// ---------------------------------------------------------------------------
// Latency
// ---------------------------------------------------------------------------

// EXTRA latency on top of the talker's presentation time. AVB says WHEN a
// sample is presented (avtp_timestamp = capture + max transit time, 2 ms for
// class A by default), so the DAC converts each sample at its presentation
// time and 0 is right: then every Milan listener on the stream is in phase.
// The physical constraint is that a packet must land before the DMA reads its
// slot (AP_DMA_AHEAD_FRAMES); the talker's presentation offset covers that.
// A positive value plays everything that much later (bench knob, NVS
// "avb_lat"/"us" -- NOT the AoIP firmware's "latency", which means device
// latency there and would be 1000 us of extra delay here).
#define AP_LATENCY_US_DEFAULT   0
#define AP_LATENCY_US_MAX       10000

// The DAC's own delay from the pins to the analog output (PCM1690 digital
// filter, ~20/fs) is NOT compensated: unmeasured. When it is, subtract it
// here so the analog output, not the I2S pins, sits on the presentation time.
#define AP_DAC_DELAY_FRAMES     0

// ---------------------------------------------------------------------------
// Jitter buffer
// ---------------------------------------------------------------------------

// Ring depth in frames. MUST be a power of two.
//
// Fixed at 4096 for both rates -- 85 ms at 48 kHz, 42 ms at 96 kHz, 128 KiB of
// internal SRAM either way. Sizing it for the faster rate and letting it be
// generous at the slower one costs 64 KiB and removes a rate-dependent array
// bound, which is the kind of thing that goes wrong quietly.
//
// It must stay in internal SRAM. PSRAM access latency on the DMA feed path is
// exactly the kind of jitter this design exists to avoid.
#define AP_RING_FRAMES      4096
#define AP_RING_MASK        (AP_RING_FRAMES - 1)

// A packet whose timestamp is further ahead than this is rejected rather than
// written. Without it a single corrupt timestamp scribbles over the whole ring.
#define AP_FUTURE_GUARD_FRAMES  (AP_RING_FRAMES / 2)

// ---------------------------------------------------------------------------
// I2S / DMA
// ---------------------------------------------------------------------------

// THE DMA PLAYS THE RING (jitterbuf.h). The I2S DMA walks AP_RING_FRAMES /
// dma_frames descriptors in a closed loop, and packets are written straight to
// the slot where they play. dma_frames (16 at 48 kHz, 32 at 96 kHz) now only
// sets the TX interrupt rate -- 3000/s -- and the position granularity, which
// the interrupt timestamp interpolates; no task has a deadline per block.
//
// Two physical constants replace the old DMA depth:
//
//   AP_DMA_AHEAD_FRAMES  how far past the last finished descriptor the DMA
//                        may already have READ. A packet must land beyond it.
//   AP_I2S_FIFO_FRAMES   frames between the DMA and the DAC pins (I2S TX
//                        FIFO). The DAC plays that much behind the DMA.
//
// Both are estimates to be tightened on the bench: pkt_late with audio clean
// says AHEAD is too large; a click with pkt_late = 0 says too small.
// Their sum, plus the arrival margin, is the minimum latency (rate.c).
// MEASURED 2026-12-04 (AVB DAC8, 96 kHz, v3 board): the first descriptor's
// EOF comes 326-348 us after the channel starts -- 31-33 of its 32 frames
// have been PLAYED by then, so between the memory the DMA has read and the
// DAC pins there are 0-1 frames (/api/transit "dma_depth_measured", taken at
// every boot). The DAC8's estimates of 16 + 8 were 23 frames too many: frames
// that could still have been played were discarded, cutting 0.24 ms off
// every talker's presentation margin, and the DAC played ~8 frames EARLY
// (it assumed 8 frames of FIFO in front of the pins that are not there).
// 3 = the measured 1 + 2 for the TX interrupt's latency in dma_pos_now().
#define AP_DMA_AHEAD_FRAMES 3
#define AP_I2S_FIFO_FRAMES  0

// Clock rates that result, for reference when you put a scope on it:
//
//            fS        BCK = 256 fs      SCKI            MCLK pin
//   48 kHz             12.288 MHz        24.576 MHz      yes, 512 fs
//   96 kHz             24.576 MHz        24.576 MHz      NO -- SCKI <- BCK
//
// tBCY (BCK cycle time) minimum is 40 ns. At 96 kHz the period is 40.69 ns --
// legal, with 1.7% of margin, against 100% at 48 kHz. Keep BCK and DIN traces
// short and consider series termination before blaming the software.

// ---------------------------------------------------------------------------
// Pins -- Waveshare ESP32-P4-ETH, 40-pin header
// ---------------------------------------------------------------------------
// The onboard ES8311 sits on GPIO9..13. It is a mono codec and useless for 8
// channels; we leave it alone and put the PCM1690 on header pins. Adjust to
// match how the DAC board is actually wired.

// SCKI is a fixed 24.576 MHz from the auxiliary I2S port at BOTH rates
// (512 fs at 48 kHz, 256 fs at 96 kHz) -- audio_out.c mclk_gen_init().
#define AP_PIN_I2S_MCLK     20      // -> PCM1690 SCKI (pin 14), both rates
#define AP_PIN_I2S_BCLK     21      // -> PCM1690 BCK
#define AP_PIN_I2S_WS       22      // -> PCM1690 LRCK
#define AP_PIN_I2S_DOUT     23      // -> PCM1690 DIN1

// Control port: SPI or I2C, detected at start (pcm1690.c). Board labels in
// quotes are the common PCM1690 breakout's.
#define AP_PIN_DAC_SPI_CS   24      // "CS"  -> MS/ADR0 (pin 22)
#define AP_PIN_DAC_SPI_CLK  25      // "SCL" -> MC/SCL  (pin 21)
#define AP_PIN_DAC_SPI_MOSI 26      // "SDA" -> MD/SDA  (pin 20)
#define AP_PIN_DAC_RST      27      // "RST" -> RST     (pin 15), active low

// Ethernet -- see sdkconfig.defaults. IP101 on RMII, MDC/MDIO below.
#define AP_PIN_ETH_MDC      31
#define AP_PIN_ETH_MDIO     52
#define AP_PIN_ETH_REF_CLK  50      // 50 MHz IN from the board's oscillator
#define AP_PIN_ETH_PHY_RST  -1      // not wired on this board
#define AP_ETH_PHY_ADDR     1

// ---------------------------------------------------------------------------
// Media clock servo
// ---------------------------------------------------------------------------

// Rate authority. DRIFT_HANDOFF.md ran the FPGA phase term against a 2000 ppb
// clamp and it never needed more than 65 ppb once the actuator quantisation
// was removed. Same clamp here.
#define AP_MCLK_PPB_CLAMP       2000

// FEED-FORWARD: the crystal's own error, taken from the PTP servo.
//
// The APLL and the EMAC's PTP clock run from the SAME 40 MHz crystal, so the
// rate the PTP servo settles on (ptp_servo integral, g_ptpv1.rate_ppb) is that
// crystal's error against the Leader -- exactly the correction the audio clock
// needs too. First P4 bench run: +43.5 ppm. Against the 2000 ppb phase clamp
// above that was unreachable, and the ramp at 100 ppb/s would have taken
// seven minutes, so the phase loop alone could never hold the buffer.
//
// Applied directly, NOT slewed: it moves only as fast as the PTP integral does
// (tens of ppb per second once locked), and the slew limit exists for the
// phase term that caused the FPGA's underrun storms. It is not a second
// controller on the buffer -- it never looks at the buffer.
//
// Bounded at 200 ppm: a crystal further off than that is broken, not trimmed.
#define AP_MCLK_FF_PPB_MAX      200000
#define AP_MCLK_TOTAL_PPB_MAX   (AP_MCLK_FF_PPB_MAX + AP_MCLK_PPB_CLAMP)

// Slew limit, ppb per second.
//
// THIS IS THE ONE THAT COST TWO BENCH SESSIONS. MCR_REPLACEMENT.md: both
// earlier attempts stepped the clock at main-loop rate and produced underrun
// storms. The missing constraint was slew rate, not the choice of rate
// estimate. 100 ppb/s is what worked.
#define AP_MCLK_SLEW_PPB_PER_S  100

// Servo update rate (Hz) and gains. PI on playout phase error in frames.
#define AP_MCLK_UPDATE_HZ       10
#define AP_MCLK_KP_NUM          40      // ppb per frame of error
#define AP_MCLK_KI_NUM          3       // ppb per frame per update

// Error beyond this means the buffer is nowhere near where it belongs and the
// servo cannot pull it back in reasonable time -- step the playout pointer
// instead and count it. Every step is an audible discontinuity; if this fires
// in steady state, something upstream is wrong.
#define AP_MCLK_RESET_FRAMES    480     // 10 ms

// ---------------------------------------------------------------------------
// Identity
// ---------------------------------------------------------------------------

#define AP_DEFAULT_NAME     "N-Series AVB DAC8"
#define AP_VENDOR_NAME      "N-Series"
#define AP_MODEL_NAME       "ESP32-P4 AVB DAC8"
#define AP_FIRMWARE_VERSION "0.1.0"
// Entity model ID: identifies the PRODUCT, same on every unit. Locally
// administered OUI placeholder | "NSAV" | 0x02 (FPGA endpoint 0x01, DAC8 0x02,
// AVB16 0x03). A NEW MODEL ID IS NEEDED WHENEVER THE DESCRIPTOR TREE CHANGES:
// Hive caches the model by this ID and does not re-read descriptors it
// believes it knows. (0x02 01 was the never-run September model.)
#define AP_ENTITY_MODEL_ID  { 0x02, 0xFF, 0xEE, 0x4E, 0x53, 0x41, 0x56, 0x02 }

// ---------------------------------------------------------------------------
// Timestamp latency (eth_ts.h)
// ---------------------------------------------------------------------------
// MAC-to-wire latency of the IP101 at 100 Mbit/s, applied to every hardware
// stamp. 0 on AVB16 too, and its bridge accepted the link delay (435-475 ns,
// threshold 800 ns). The console 'y' command sets it live.
#define AP_TS_RX_LATENCY_NS 0
#define AP_TS_TX_LATENCY_NS 0

// ---------------------------------------------------------------------------
// Task layout
// ---------------------------------------------------------------------------
// Core 0: Ethernet receive -- emac_rx decodes AAF straight into the DMA ring
//         (the I2S DMA plays it; there is no audio task) -- gPTP, net_in.
// Core 1: the AVB control task (AVDECC, MSRP/MVRP), the timeline publisher,
//         the media-clock service, lwIP, the web server, console.
//
// Do not move a control-plane task to core 0. Never pin emac_rx to core 1
// (DAC8: 3-6 ms I2S stalls).

#define AP_CORE_AUDIO       0
#define AP_CORE_CONTROL     1

// emac_rx is the one task that must never wait: highest on core 0. A task on
// core 1 that inherits its priority through an lwIP mutex is harmless here
// (no audio task on core 1), but nothing on core 0 may use lwIP above net_in.
#define AP_PRIO_EMAC_RX     24      // emac_rx, core 0, pinned
#define AP_PRIO_TL          22      // timeline publisher, core 1 (media_clock.c)
#define AP_PRIO_PTP         20      // gptp, core 0
#define AP_PRIO_NET_IN      19      // hands IP frames to lwIP (core 0), just above tcpip
#define AP_PRIO_MCLK        8       // media-clock service, 10 Hz, core 1 (audio_out.c)
#define AP_PRIO_AVB         6       // AVB control task (AVDECC, SRP), core 1
#define AP_PRIO_CONTROL     5


// ---------------------------------------------------------------------------
// Compile-time sanity
// ---------------------------------------------------------------------------
// The rate-dependent checks moved to rate.c, where the rate is known. These
// are the ones that hold whatever the pin says.

#include <assert.h>

// jitterbuf.c masks with AP_RING_MASK; a non-power-of-two silently corrupts.
static_assert((AP_RING_FRAMES & (AP_RING_FRAMES - 1)) == 0,
              "AP_RING_FRAMES must be a power of two");

// The PCM1690's TDM formats require BCK = 256 fs. 8 x 32 is the only way there.
static_assert(AP_BCK_FS == 256,
              "PCM1690 TDM requires BCK = 256 fs: AP_NCH * AP_SLOT_BIT_WIDTH must be 256");

// The AES67 work on this chip found sub-16-frame DMA descriptors unreliable.
static_assert(AP_RATE_48K / AP_BLOCKS_PER_S >= 16,
              "DMA descriptors below 16 frames are unreliable under load on this chip");

// SCKI is the same at both rates only if these ratios hold. If this fails, the
// whole "one fixed SCKI oscillator" argument above has stopped being true.
static_assert(AP_SCKI_HZ == 512 * AP_RATE_48K && AP_SCKI_HZ == 256 * AP_RATE_96K,
              "SCKI must be 512 fs at 48 kHz and 256 fs at 96 kHz -- the same frequency");

// PCM1690 absolute maximum system clock is 36.864 MHz; tBCY min 40 ns caps BCK
// at 25 MHz.
static_assert(AP_SCKI_HZ <= 36864000, "SCKI exceeds the PCM1690 maximum");
static_assert((uint64_t)AP_BCK_FS * AP_RATE_MAX <= 25000000ULL,
              "BCK exceeds the PCM1690's 40 ns minimum cycle time");

#endif // APP_CONFIG_H
