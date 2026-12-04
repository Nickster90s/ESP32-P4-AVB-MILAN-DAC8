// Board, stream geometry and servo tunables for the AVB/Milan 8-channel DAC.
//
// Target: Waveshare ESP32-P4-ETH  ->  PCM1690 8-channel DAC over I2S TDM8.
//
// The audio half (clocking, DAC, DMA) is the verified esp32p4-aoip-rx design,
// unchanged; see that project's README "Clocking" before touching any of it.

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

// ---------------------------------------------------------------------------
// Stream geometry
// ---------------------------------------------------------------------------

#define AP_NCH              8           // PCM1690 = 8 channels, DAC only

// ---------------------------------------------------------------------------
// Sample rate: 48 kHz
// ---------------------------------------------------------------------------
//
// SCKI = BCK = 256 fs from the APLL, which must run at 2 x 1024 x fs: 98.3 MHz
// at 48 kHz, 196.6 MHz at 96 kHz against a 125 MHz ceiling. rate.c refuses
// 96 kHz at boot. 48 kHz is also the rate Milan requires every entity to
// support, so this costs nothing for AVB.
//
// GPIO19 is still read (open = 48 kHz) so a board wired for the AoIP firmware
// behaves the same; closing it makes boot stop with a message.

#define AP_RATE_48K         48000
#define AP_RATE_96K         96000
#ifndef AP_RATE_DEFAULT
# ifdef AP_SAMPLE_RATE
#  define AP_RATE_DEFAULT   AP_SAMPLE_RATE
#  define AP_RATE_PINNED    1
# else
#  define AP_RATE_DEFAULT   AP_RATE_48K
# endif
#endif
#ifndef AP_RATE_PINNED
# define AP_RATE_PINNED     0
#endif
#ifndef AP_PIN_RATE_SEL
#define AP_PIN_RATE_SEL     19          // not a strapping pin (those are 34-38)
#endif

// ---------------------------------------------------------------------------
// PCM1690 clocking (verified: ../../stm32/ESP32-P4/p4-uac-pcm1690)
// ---------------------------------------------------------------------------
//
// SCKI = BCK = 256 fs = 12.288 MHz, 24-bit high-speed I2S TDM (FMTDA 1000),
// eight 32-bit slots on DIN1. IDF's TDM driver forces mclk_multiple >= 768 fs,
// so the P4's MCLK can never be the 256/512 fs the PCM1690 accepts; the bit
// clock is routed out a second time as SCKI instead (audio_out.c).
// mclk_multiple 1024 makes the BCK divider 4, even, so SCKI has 50 % duty.

#define AP_I2S_MCLK_MULTIPLE 1024
#define AP_SLOT_BIT_WIDTH   32          // 8 x 32 = 256 fs; 24-bit slots give 192 fs, rejected
#define AP_BCK_FS           (AP_NCH * AP_SLOT_BIT_WIDTH)

// ---------------------------------------------------------------------------
// I2S / DMA
// ---------------------------------------------------------------------------

#define AP_RATE_MAX         AP_RATE_96K
// 3000 blocks/s: 16 frames per DMA descriptor at 48 kHz. 16 is the floor --
// the Espressif AES67 work on this chip found smaller descriptors unreliable.
#define AP_BLOCKS_PER_S     3000
#define AP_DMA_FRAMES_MAX   (AP_RATE_MAX / AP_BLOCKS_PER_S)
// 3 x 16 = 48 frames = 1 ms between a sample entering DMA and leaving the
// port. AAF must therefore arrive at least 1 ms before its presentation time;
// class A allows the network 2 ms, so a talker's 2 ms offset leaves ~1 ms for
// transit. Packets later than that count as late (LATE_TIMESTAMP).
#define AP_DMA_DESC_NUM     3

// ---------------------------------------------------------------------------
// Jitter buffer
// ---------------------------------------------------------------------------

// 4096 frames = 85 ms at 48 kHz, internal SRAM (never PSRAM: that is the
// jitter this design exists to avoid). Power of two.
#define AP_RING_FRAMES      4096
#define AP_RING_MASK        (AP_RING_FRAMES - 1)
#define AP_FUTURE_GUARD_FRAMES  (AP_RING_FRAMES / 2)

// Kept for rate.c's boot banner.
#define AP_LATENCY_US_MAX   10000

// ---------------------------------------------------------------------------
// Pins -- Waveshare ESP32-P4-ETH, 40-pin header (same wiring as the AoIP build)
// ---------------------------------------------------------------------------

#define AP_PIN_I2S_MCLK     20      // -> PCM1690 SCKI: the BCK signal, routed twice
#define AP_PIN_I2S_BCLK     21      // -> BCK
#define AP_PIN_I2S_WS       22      // -> LRCK
#define AP_PIN_I2S_DOUT     23      // -> DIN1, all 8 channels

#define AP_PIN_DAC_SPI_CS   24      // GPIO24-27 are USB PHY pads: pcm1690.c
#define AP_PIN_DAC_SPI_CLK  25      // releases them (usb_pad_enable) first
#define AP_PIN_DAC_SPI_MOSI 26
#define AP_PIN_DAC_RST      27

#define AP_PIN_ETH_MDC      31
#define AP_PIN_ETH_MDIO     52
#define AP_PIN_ETH_REF_CLK  50      // 50 MHz IN from the board's oscillator
#define AP_PIN_ETH_PHY_RST  -1
#define AP_ETH_PHY_ADDR     1

// ---------------------------------------------------------------------------
// Timestamp latency (eth_ts.h)
// ---------------------------------------------------------------------------
//
// MAC-to-wire latency of the IP101 at 100 Mbit/s, applied to every hardware
// stamp. UNMEASURED: 0 until a bench number exists. If the bridge reports our
// link delay above 800 ns and stops sending Sync, this is where it is fixed;
// the console 'y' command sets it live.
#define AP_TS_RX_LATENCY_NS 0
#define AP_TS_TX_LATENCY_NS 0

// ---------------------------------------------------------------------------
// Media clock servo (media_clock.h)
// ---------------------------------------------------------------------------

#define AP_MCLK_UPDATE_HZ       10

// Phase term, on the error in us. Kp 20 ppb/us is a ~50 s time constant: slow
// on purpose, because the feed-forward (crystal + talker rate) carries the
// rate and this only removes residual phase. Starting values -- not yet tuned
// on the bench.
#define AP_MCLK_KP_NUM          20      // ppb per us
#define AP_MCLK_KP_DEN          1
#define AP_MCLK_KI_NUM          1       // ppb per us, per update
#define AP_MCLK_KI_DEN          2
#define AP_MCLK_PPB_CLAMP       20000   // phase term authority, +-20 ppm
#define AP_MCLK_SLEW_PPB_PER_S  1000    // the FPGA's lesson: slew-limit the phase term

// Feed-forward bound: crystal error plus talker offset. A clock further off
// than 200 ppm is broken, not trimmed.
#define AP_MCLK_FF_PPB_MAX      200000
#define AP_MCLK_TOTAL_PPB_MAX   (AP_MCLK_FF_PPB_MAX + AP_MCLK_PPB_CLAMP)

// Beyond this the pointer is stepped instead of slewed (audible, counted).
#define AP_MCLK_RESET_FRAMES    480     // 10 ms

// The PCM1690's digital filter delays the analog output relative to the I2S
// sample. Subtracted so the ANALOG edge lands on the presentation time.
// UNMEASURED: 0 until scoped against another listener.
#define AP_DAC_DELAY_NS         0
#define AP_OFFSET_US_MAX        5000    // console trim range

// ---------------------------------------------------------------------------
// Identity (AVDECC)
// ---------------------------------------------------------------------------

#define AP_VENDOR_NAME      "N-Series"
#define AP_MODEL_NAME       "ESP32-P4 AVB DAC8"
#define AP_DEFAULT_NAME     "P4-DAC8"
#define AP_FIRMWARE_VERSION "0.1.0"
// Entity model ID: identifies the PRODUCT, same on every unit. Locally
// administered OUI placeholder | "NSAV" | 0x02 (the FPGA endpoint is 0x01).
#define AP_ENTITY_MODEL_ID  { 0x02, 0xFF, 0xEE, 0x4E, 0x53, 0x41, 0x56, 0x02 }

// ---------------------------------------------------------------------------
// Task layout
// ---------------------------------------------------------------------------
// Core 0: audio out, EMAC receive (AAF straight into the ring), gPTP.
// Core 1: lwIP, AVDECC / MSRP (the AVB control task), telemetry, console.
// Do not move a control-plane task to core 0.

#define AP_CORE_AUDIO       0
#define AP_CORE_CONTROL     1

#define AP_PRIO_I2S         23
#define AP_PRIO_EMAC_RX     22
#define AP_PRIO_PTP         21
#define AP_PRIO_AVB         6
#define AP_PRIO_CONTROL     5

// ---------------------------------------------------------------------------
// Compile-time sanity
// ---------------------------------------------------------------------------

#include <assert.h>

static_assert((AP_RING_FRAMES & (AP_RING_FRAMES - 1)) == 0,
              "AP_RING_FRAMES must be a power of two");
static_assert(AP_BCK_FS == 256,
              "PCM1690 TDM requires BCK = 256 fs: AP_NCH * AP_SLOT_BIT_WIDTH must be 256");
static_assert(AP_RATE_48K / AP_BLOCKS_PER_S >= 16,
              "DMA descriptors below 16 frames are unreliable under load on this chip");

#endif // APP_CONFIG_H
