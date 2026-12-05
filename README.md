# AVB DAC8 — AVB/Milan listener → 8-channel DAC on an ESP32-P4

A Waveshare ESP32-P4-ETH with a PCM1690 8-channel DAC that is an **AVB/Milan
listener**: one 8-channel AAF (or AM824) stream input and a CRF media-clock
input, gPTP-synchronised, presenting every sample at the talker's
presentation time. 48 or 96 kHz, chosen from the controller.

The same board runs the AoIP DAC8 firmware (`../esp32p4-aoip-rx`); the two
accept each other's signed image over the web page, so one DAC8 can switch
between AoIP and AVB without USB.

Bench and research use. Not affiliated with Avnu, Audinate or any maker of
the gear named here.

## Status (2026-12-04)

Running on the bench DAC8 (ESP32-P4 v3.2 board, 96 kHz), listening to the
AVB16 USB bridge (`../esp32p4-avb-usb16`) through an AVB bridge, controlled
from Hive. Audio confirmed by ear.

Measured over 20 s with the talker at a 2 ms presentation offset and our
clock source on the Media Clock Input (AVB16's CRF):

| | |
|---|---|
| packets | 8 008/s, 8 ch × 12 frames, 0 sequence errors |
| late / early / partly late | 0 / 0 / 0 |
| arrival before presentation | 1.71–1.86 ms |
| timeline | −3.80 ppm against gPTP = the talker's −3.80 ppm, locked |
| DAC phase error | 1 frame, 0 steps |
| gPTP | locked in ~20 s, offset ±40 ns, link delay 446–461 ns |
| internal heap free | ~250 KB |

Two settings matter (see [Talker settings](#talker-settings)): a 0.5 ms
presentation offset at the talker and a clock source that did not match the
talker's media clock produced thousands of skipped frames and a slip every
~4 s before they were changed.

## Where the code came from

| part | origin |
|---|---|
| I2S TDM8, SCKI = BCK, PCM1690 control, APLL trim, the DMA playing the ring, output gain, web page, signed update, partition table | AoIP DAC8 `../esp32p4-aoip-rx` v1.1.1 |
| gPTP, ptp_servo, MSRP/MVRP, AVDECC (Milan 1.2 items), AAF/AM824 receive from the EMAC DMA, CRF, the media timeline and its clock-source servo, Ethernet driver patches | AVB16 `../esp32p4-avb-usb16`, listener side |
| AAF into the DMA ring, the DAC phase loop on the timeline, listener-only entity model | new |

The September version of this tree (built, never run on AVB) is the first
commit.

## How it works

```
        core 0                                       core 1
 EMAC ─ emac_rx (24, pinned) ─ zero-copy peek:      timeline (22): every 1 ms, move the
        AAF / AM824 words → the I2S DMA buffers       timeline anchor to now (media_clock.c)
        at round(presentation time on the timeline)  audio (8): 10 Hz, APLL = crystal error
        other L2 → gptp (20) / avb queue               + timeline rate + PI on (now − DAC pos)
        IP / ARP → net_in (19) → lwIP                avb (6): AVDECC, MSRP/MVRP
                                                     web, console, mDNS
 I2S DMA plays the ring by itself → PCM1690 (TDM8, high-speed I2S mode)
```

- **The timeline** (`media_clock.c`): sample index = f(gPTP time). Clock
  source Internal = gPTP × fs exactly; Media Clock Input (CRF) or Input 1-8 =
  the timeline's rate follows that talker's media clock (feed-forward from its
  timestamps over 2 s, plus a P term on the phase).
- **Receive** (`avtp_rx.c`, `jitterbuf.c`): each AAF packet is written straight
  into the I2S DMA buffer slots where its samples will be played, from the
  Ethernet DMA buffer's non-cached view, each word read once, then written
  back from the cache. The DMA's `auto_clear` zeroes what it has played.
- **The DAC clock** (`media_clock.c mclk_tick`, `mclk_hw.c`): the APLL runs at
  feed-forward (the crystal's error against gPTP, plus the timeline's rate) and
  a slewed PI term on the difference between the timeline's "now" and the
  sample the DAC is playing. The result: the DAC converts each sample at its
  presentation time.

## Talker settings

- **Presentation offset (max transit time): 0.375 ms is clean with AVB16**
  (62 s, 495 000 packets, 0 lost; 0.25 ms loses ~4 frames per 30 s, audible).
  **0.5 ms works** with AVB16 since
  2026-12-04 (60 s, 494 000 packets, 0 lost; arrival 0.20-0.425 ms before
  presentation; the DAC8 needs ~31 us). Before that day it did not: AVB16
  sent on a 250 us tick (250 us of arrival spread), the RX interrupt was
  coalesced for ~62 us, and the DAC8 assumed 24 frames (250 us) of DMA
  read-ahead where 0-1 were measured. `/api/transit` (and
  `tools/transit.py`) shows the arrival histogram.
- **Clock source = the talker's media clock** when it is not gPTP-derived.
  AVB16 following the Auvitran runs at -3.8 ppm; with our clock source on
  Internal one frame slipped every ~4 s (`resyncs`).

## Web page

`http://169.254.127.2/` on the bench (link-local, as before under AoIP), also
`http://n-series-avb-dac8-XXXXXX.local/`. Status (gPTP, input, talker, clock
source, DAC phase), output volume (−60..+4 dB, kept) and mute, firmware
update. `/api/status` is the JSON the page reads and what the bench reads.

**Switching between AoIP and AVB:** choose **AoIP** or **AVB / Milan** under
Firmware and press **Switch to ...** (the latest of that firmware on the
update server, products `dac8`/`dac8v3` and `avbdac8`/`avbdac8v3`; since
0.1.7 / AoIP 1.1.3), or upload the other firmware's `.fw` on the page. Both accept `aoip-rx-8ch` and `avb-rx-8ch` images signed with the
DAC8 key. "Go back" boots the other app slot, whatever is in it.

**Trial:** a new image confirms itself only after 60 s AND a request to
`/api/status` after that: if the page cannot be reached, a power cycle boots
the previous firmware again.

NVS is shared with the AoIP firmware where the meaning is the same (`rate`,
output gain `out`); AVB keeps its own (`avdecc`, extra latency `avb_lat` —
not `latency`, which is device latency under AoIP).

## Build, release

```bash
. ~/esp/esp-idf-v5.5.6/export.sh
idf.py build                                         # v1.x chips
idf.py -B build-p4v3 -D SDKCONFIG=sdkconfig.p4v3 \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.p4v3" build   # v3.x chips
echo 0.1.2 > version.txt && tools/release.sh "notes"  # both, signed: dist/avbdac8[v3]/
```

`tools/release.sh` needs `.secrets/fw-sign-key.pem` (the DAC8 key, not in
git) and optionally `.secrets/update-url`. Update-server products:
`avbdac8`, `avbdac8v3`.

## Known gaps

- The v1.x image is built but has not run on a v1 board.
- The PCM1690's own delay (~20 samples of digital filter) is not compensated
  (`AP_DAC_DELAY_FRAMES` = 0): the I2S pins, not the analog output, sit on the
  presentation time. Unmeasured against another Milan listener.
- Not yet: soaks of hours, 48 kHz on AVB, other talkers (Auvitran, MOTU
  AM824), Hive's full Milan report for this entity.
