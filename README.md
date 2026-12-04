# AVB / Milan → 8-channel DAC on an ESP32-P4

An AVB **listener** for the Waveshare ESP32-P4-ETH, playing out to the PCM1690
breakout (`../../stm32/pcm1690/pcm1690-breakout`) over one-wire I2S TDM. It is
meant to show up in Hive as a Milan entity with one 8-channel AAF input and one
CRF media-clock input, sync to gPTP, and present the audio at the talker's
presentation time.

**Board:** Waveshare ESP32-P4-ETH (ESP32-P4, IP101 PHY, 100 Mbit/s)
**DAC:** PCM1690 breakout, same wiring as `../esp32p4-aoip-rx`
**Rate:** 48 kHz only (the APLL ceiling; see the AoIP README, "Why 48 kHz")
**Toolchain:** ESP-IDF v5.5

## Status: builds, NOT yet run on hardware

What exists is a complete first version: gPTP, MSRP/MVRP, AVDECC with Milan
binding, AAF reception into the jitter buffer, and a media clock that follows
the talker. It compiles without warnings. **None of it has touched an AVB
network yet.** Expect the bench to find things; the checklist below is the
order to look.

## Where the code came from

| part | origin |
|---|---|
| I2S TDM8, SCKI = BCK, PCM1690 control, APLL trim, jitter ring, servo core | `../esp32p4-aoip-rx`, verified there by ear. Unchanged except the ring now takes 16/24/32-bit AAF samples |
| gPTP message handling | `avb-aes3/firmware/gptp.c` (FPGA), rewritten on the P4's EMAC timestamps and the AoIP board's proven `ptp_servo` |
| MSRP / MVRP | `avb-aes3/firmware/srp.c`, keeping every interop fix; extended to two listener declarations |
| AVDECC descriptors, AECP, MVU | `avb-aes3/firmware/avdecc.c`, reorganised for a listener-only model; two wire bugs fixed (see below) |
| Milan binding / probing, AAF timeline, talker-rate feed-forward | new |

### Bugs found in the FPGA code while porting (fixed here, still present there)

- **GET_NAME** was handled as command `0x0019`, which is GET_CONTROL. GET_NAME
  is `0x0011`.
- **STREAM_INPUT/OUTPUT descriptor:** `avb_interface_index` and `buffer_length`
  were written at offsets 104/106, inside the backup-talker fields. They belong
  at 126/128.
- **SRP** declared only the most recently bound listener stream, so binding CRF
  withdrew the AAF reservation (and the reverse).

## Architecture

```
 EMAC receive task, core 0 (prio 22)        AVB control task, core 1
 ---------------------------------          ------------------------
 0x88F7 gPTP  -> queue -> gptp task (core 0) AVDECC: ADP, AECP, ACMP
 0x22F0 AAF   -> jitter buffer, timeline      MSRP / MVRP
 0x22F0 CRF   -> rate / lock                  binding -> avtp_rx + SRP + MAC filter
 ADP/AECP/ACMP, MSRP, MVRP -> queue ------->
 IP / ARP     -> lwIP (telemetry only)

 audio task, core 0 (prio 23): jitter buffer -> I2S TDM8 (blocking write = pacing)
                               mclk_tick: phase against the timeline -> APLL trim
```

- **AVB is layer 2.** No IP address is needed for audio; lwIP stays up only for
  the telemetry port.
- **The data path never leaves core 0.** AAF goes from the receive hook
  straight into the ring, with no queue, lwIP or allocation.
- **Listener only.** There is no talker, so the P4's lack of credit-based
  shaping does not matter.

### The media clock

The AoIP receiver's loop, with two changes:

1. **Timeline.** With an AAF stream bound, the target for the sample leaving the
   DAC is the talker's presentation time; without one it is gPTP itself. A
   stream's first index is `PT × fs`, which puts it in the gPTP index space, so
   a stream starting does not re-anchor. After the first packet the index
   follows the frame count (sequence gaps included), not `PT × fs`. That way a
   talker whose clock is not derived from gPTP causes no clicks.
2. **Feed-forward** = gPTP servo integral (this board's crystal) **plus** the
   talker's media-clock rate, measured from its own presentation times over 2 s
   windows. The PI phase loop is **armed by default** and only removes the
   remaining phase.

### Milan binding

`CONNECT_RX` (BIND_RX) is answered immediately. The binding is stored in NVS and
survives a reboot. The listener then probes the talker itself (`CONNECT_TX` as
PROBE_TX) to learn the stream ID and destination MAC:

- when the talker appears on ADP;
- again when the talker's `available_index` goes backwards (it rebooted);
- every 4 s while the talker is present but not answering;
- every 10 s, with an ADP DISCOVER, while the talker has not been seen.

GET_STREAM_INFO reports the Milan extension with the probing status.

## Bench bring-up checklist (in this order)

1. **Link and gPTP.** `s` on the console, or `tools/stats.py <ip>`.
   `ptp_rx_pdelay_req` should count up: the bridge measures us. `ptp_rx_sync`
   should count up: the bridge considers us asCapable.
   - Pdelay requests arrive but no Sync: the bridge probably measures our link
     delay above 800 ns. Our `ptp_path_delay_ns` shows our own view of it. Set
     the IP101's timestamp latency with `y <rx_ns> <tx_ns>` until the bridge
     accepts us, then put the values in `AP_TS_RX/TX_LATENCY_NS`.
   - No Pdelay requests at all: check the MAC filter
     (`01:80:C2:00:00:0E` is logged at boot).
2. **Lock.** `ptp_locked=1`, `ptp_offset_ns` within about ±100 ns (gPTP has
   correctionField; the AoIP board saw ±0.5 µs with PTPv1).
3. **Hive discovery.** Entity "P4-DAC8" appears; the descriptor tree loads with
   no AEM errors. Check the Milan compliance flags Hive reports.
4. **Bind.** Patch a talker to "Audio Input". The console should show
   `probing completed`, a stream ID, and `msrp talker registered`.
   `aaf_packets` should then count up about 8000/s.
   - Stream known but no packets: MSRP/MVRP. Check `srp_talker_failed` and the
     failure code logged by `srp`.
5. **Audio.** `peak_in_dbfs` shows signal and `jb_underrun_frames` stays flat.
   `aaf_transit_us` (how early packets arrive) must stay above ~1000 µs, which
   is the DMA depth.
6. **Clock.** With the stream playing: `mclk_locked=1`, `mclk_error_ns` within
   a few µs, and `mclk_ppb_talker` about 0 for a gPTP-locked talker.
7. **Alignment.** Scope our analog output against another Milan listener on
   the same talker. Put the constant difference into `AP_DAC_DELAY_NS` (it
   covers the PCM1690 filter delay and any I2S/DMA offset).

## Known gaps / not done

- **Unmeasured constants:** IP101 timestamp latency, DAC output delay, and the
  media-clock PI gains (`app_config.h`, all marked).
- **Channel mapping:** no AUDIO_CLUSTER / AUDIO_MAP descriptors, so stream
  channel n plays on output n. The FPGA endpoint shipped the same way and Hive
  accepted it. Per-channel routing in Hive needs dynamic mappings.
- **CRF** is received, rate-measured and counted for lock and counters, but it
  does not yet drive the DAC clock on its own. With an AAF stream from a talker
  on the same CRF, the AAF timeline already follows that clock.
- **Milan items not implemented:** IDENTIFY control, LOCK_ENTITY ownership and
  timeout, GET_DYNAMIC_INFO, SYSTEM_UNIQUE_ID, and redundancy. Hive's
  compliance report will list what else it wants.
- **100 Mbit/s only.** Check the Milan spec's link-speed requirement before
  calling this "Milan"; interoperating with Hive and Milan gear does not depend
  on it.

## Build, flash, watch

```bash
. ~/esp/esp-idf/export.sh
idf.py build
idf.py -p /dev/ttyACM0 flash
tools/stats.py <ip>            # needs an IP (DHCP or link-local) for telemetry only
```

Opening the serial port can reset this board (CH343 DTR/RTS), same as the AoIP
build. Console: `s` status, `a` phase loop, `o` output offset, `y` timestamp
latency, `n` name, `u` forget bindings, `m` mute, `b` reboot.

## Files

| file | role |
|---|---|
| `app_config.h` | pins and tunables; unmeasured values are marked |
| `eth_ts.[ch]` | EMAC bring-up, raw L2 in/out with hardware timestamps, MAC filter |
| `avb.[ch]` | L2 dispatcher, AVB control task, stream bind/unbind glue |
| `gptp.[ch]`, `ptp_servo.[ch]` | 802.1AS slave (Pdelay requester + responder), servo |
| `srp.[ch]` | MSRP Domain + Listener, MVRP, TalkerAdvertise registrar |
| `avdecc.[ch]` | ADP, AECP/AEM + Milan MVU, ACMP with Milan binding / probing, NVS |
| `avtp_rx.[ch]` | AAF → jitter buffer, presentation-time timeline, talker rate; CRF |
| `media_clock.[ch]`, `mclk_hw.[ch]` | playout phase against the timeline, APLL trim |
| `jitterbuf.[ch]`, `audio_out.[ch]`, `pcm1690.[ch]`, `rate.[ch]` | from the AoIP build |
| `telem.[ch]`, `console.[ch]`, `tools/stats.py` | telemetry (UDP 7779 key=value) and console |
