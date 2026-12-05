# AVB DAC8 — AVB/Milan listener → PCM1690 on an ESP32-P4

Working notebook. `README.md` is for people. Talk to the user in **Dutch**;
code and docs English; no "dante" in names. Not affiliated with Avnu or
Audinate.

This tree = the AoIP DAC8's DAC side (`../esp32p4-aoip-rx`; its README is the
measured history) + AVB16's listener stack
(`../esp32p4-avb-usb16/CLAUDE.md` — **read it** before touching gPTP, SRP,
AVDECC, eth_ts or tasks; its inherited rules apply here too). Rebuilt
2026-12-04; the September attempt is the first commit.

Git: `origin` = `git@github.com:Nickster90s/ESP32-P4-AVB-MILAN-DAC8.git`,
branch `main`, author `Nickster90s <Nickster90s@users.noreply.github.com>`.
Never commit `.secrets/` (DAC8 signing key, update URL) or `dist/`.

## Bench

- Board: the user's **DAC8-2** (ESP32-P4 v3.2, MAC `e8:f6:0a:e8:02:7e`,
  entity ID `e8f60afffee8027e`), `169.254.127.2`, no USB console attached.
  It is also the user's AoIP DAC8: switch by web upload (both firmwares
  accept both project names). Build/upload the **v3** image for it.
- Update: `curl -X POST --data-binary @dist/avbdac8v3/N-Series-AVB-DAC8-<v>.fw http://169.254.127.2/api/update`.
  A new image confirms itself only after 60 s + one `/api/status` request:
  poll the status after uploading, or it rolls back at the next reset.
- Page: `http://n-series-dac8-e8027e.local/` (0.1.8+; was `n-series-avb-dac8-...`).
  mDNS host name fixed per board, the same under AoIP and AVB (2026-12-05):
  `n-series-usb16-xxxxxx.local` / `n-series-dac8-xxxxxx.local` (the MAC's last
  three bytes); it does not follow a rename. In the AoIP firmwares the device
  name is the services' instance name (what Dante Controller shows) -- a
  Prodigy's host is `DANTE-IO-xxxxxx.local` too -- and `_http` is advertised.
- Arrival histogram: `/api/transit[?reset=1]` (25 us bins, input 0).
- Read state: `/api/status` (JSON, `avb` object: packets, part_late_frames,
  resyncs, transit, talker_ppb, clock_source, timeline_ppb, dac_err_frames,
  dac_steps). A 2-s delta poller was a scratch script (`avbst.py`); write one
  again rather than eyeballing totals.
- Controller: Hive (`~/Hive/_build_linux_x64_makefiles_release/src/Hive`,
  start detached with `setsid nohup ./Hive &`). The PC has no raw sockets:
  bindings and clock source are set by the user in Hive (or the serial
  console `c`/`C`, not attached). Ask before changing other devices (Auvitran,
  MOTU `0001f2fffe00d369` — Hive's "no Configuration Descriptor" complaint is
  the MOTU, not us).
- First talker: AVB16 Output 1-8 at 2 ms offset; our clock source Media Clock
  Input bound to AVB16's CRF output. AVB16 itself follows the Auvitran
  (−3.8 ppm against gPTP).

## Measured 2026-12-04 (96 kHz)

Clean after two Hive settings: 0 late / early / part-late / seq errors /
resyncs, arrival 1.71–1.86 ms before presentation, timeline −3.80 ppm locked
to the talker, DAC phase 1 frame, 0 steps, gPTP ±40 ns. Before: AVB16's
stored 0.5 ms offset → packets 0.23–0.36 ms before presentation, thousands
of part-late frames per 2 s; clock source Internal against a −3.8 ppm talker
→ one resync every ~4 s. Both audible; the user could not tell which device
was at fault until the counters were read.

### Why 0.5 ms failed (measured 2026-12-04, `/api/transit`)

Arrival histogram with AVB16 at 2 ms, 54 000 packets: every packet reached
our decode **1.625-1.900 ms** before presentation (median 1.775). The offset
only shifts this, so at 0.5 ms: **0.125-0.400 ms**. The DAC8 needs **0.25 ms**
(DMA read-ahead 16 + I2S FIFO 8 frames, `jb_play_peek`): 36 % of packets
short, ~18 000 frames lost per 2 s predicted (measured 0.5-33 k per 2 s,
varying -- the send phase drifts, see below).

Where the 0.10-0.375 ms goes between AVB16's timestamp and our decode:
- AVB16 sends a packet stamped T when `now + lead >= T + fpp` (lead 0.25 ms,
  fpp 0.125 ms), checked every 250 us: it leaves between 125 us BEFORE and
  125 us after T. That alone is a 250 us spread (the histogram's width,
  275 us). Its tick runs on the crystal, T on the talker's media clock, so
  the phase of that window slides: the loss comes and goes.
- The rest, ~225 us nearly constant: AVB16's pass (USB pump before the
  sends), queueing behind its other frames of the same wake (2 x AAF + CRF,
  ~35 us each at 100 Mbit), wire and the bridge (store and forward), our RX
  interrupt coalescing (up to ~62 us).
- Not split by parity: the two packets of one wake are not 125 us apart on
  arrival because the second one queues behind the first round.

Thresholds from that data: 0.625 ms just worked, 0.75 ms left 125 us.

### Fixed the same day: 0.5 ms runs clean

1. **AVB16 sends on a 125 us tick** (pump still every 250 us): a packet
   leaves 0-125 us before T. Arrival spread 275 -> 125 us.
2. **RX interrupt coalescing ~11 us** here (RIWT 8, was 44 = ~62 us).
3. **The DMA depth was measured, not guessed** (`dma_depth_measured` in
   `/api/transit`, every boot): the first descriptor EOF comes 326-348 us
   after the start (enable takes 22 us), i.e. 31-33 of its 32 frames already
   played -> 0-1 frames between DMA memory reads and the pins. The DAC8's
   16 ahead + 8 FIFO were guesses: 23 frames too many. Now 3 + 0. The
   requirement fell from 250 to 31 us, and the DAC no longer plays ~8 frames
   (~80 us) ahead of the presentation time. (This applies to the AoIP DAC8
   too -- same constants, same hardware -- not changed there yet.)

Result, AVB16 at 0.5 ms (console `o 500`), 60 s, 494 000 packets: arrival
0.20-0.425 ms before presentation, 0 late / part-late / seq errors / resyncs
/ DAC steps. ~170 us of margin left: 0.375 ms should be possible.

Lower: at **0.25 ms** arrival 0-175 us, 16 of 248 000 packets inside the
31 us -> 4 frames lost per 30 s, and the user could just hear it. At
**0.375 ms** (AVB16 stored, console `o 375`): arrival 0.075-0.325 ms,
495 000 packets in 62 s, 0 lost, tightest ~45 us above the requirement.
0.375 ms is the setting with AVB16 today.

### Silent losses the counters cannot see (0.1.6)

`part_late_frames` is computed from the MODEL of the DMA read head
(`dma_pos_now`): last TX interrupt time + elapsed. A late interrupt made the
model lag, and a packet written into that gap was lost uncounted. Measured
(`/api/transit` `isr_late_hist_5us`, 2 min, ~360 000 interrupts): 99 % within
5 us of the earliest, but ~1 600 between 10 and 35 us (max 32 us) -- as large
as the whole 3-frame read-ahead margin. Since 0.1.6 the position runs on a
filtered time base that follows the earliest interrupts (`s_t_ref_q8`);
`/api/transit?filt=0` restores the old one for an A/B. The user heard
something at 0.375 ms on 0.1.5 with all counters at 0 (AVB16 and PipeWire,
ERR 0, clean too); not yet re-judged on 0.1.6.

## Design notes (what differs from both parents)

- No audio task. emac_rx (24, core 0, pinned) writes AAF straight into the
  I2S DMA buffers (`jb_write_aaf_words`, the DAC8 ring + AVB16 word decode),
  `esp_cache_msync` per contiguous run. `jb_play_peek()` = the DMA read head.
- `media_clock.c`: AVB16's timeline + source servo; the timeline anchor is
  moved by the `timeline` task (1 ms, core 1, prio 22) — AVB16 did it in its
  250 us audio task. The fast clock goes invalid after 100 ms without a
  publish, and then avtp_rx drops every packet: keep that task alive.
- DAC loop (`mclk_tick`, 10 Hz, `audio` task core 1 prio 8): APLL =
  `g_gptp.rate_ppb` + timeline ppb (feed-forward) + DAC8's PI (Kp 40, Ki 3,
  clamp 2000 ppb, slew 100 ppb/s) on (timeline now − extra latency − DAC
  delay) − DMA position; step after 0.5 s beyond 32 frames, at once beyond
  480.
- Extra latency default 0 (presentation time is the target); NVS `avb_lat`.
- `AP_DMA_AHEAD_FRAMES` 3, `AP_I2S_FIFO_FRAMES` 0: measured (above). Check
  `dma_depth_measured` (expected -1..+1) after any I2S / DMA change.
- Entity model ID `...4E 53 41 56 02` (bump on any descriptor change); one
  AAF input "Input 1-8", CRF "Media Clock Input", clusters "DAC 1".."DAC 8",
  no outputs (`AVDECC_TALKER` 0 compiles AVB16's talker out; this leaves
  `-Wtype-limits` warnings on `di < 0` — harmless).
- No MAAP (listener only). EMAC perfect filters: 3 AVB + 1 per stream + 2 IP.
- No PSRAM (as the AoIP DAC8): control queue and everything internal; ~250 KB
  free.

## Open work

1. Hive's Milan report for this entity (never read yet).
2. The PCM1690 output delay (`AP_DAC_DELAY_FRAMES`) against another Milan
   listener on a scope. Try talker offsets below 0.5 ms (0.375).
3. Soaks of hours; 48 kHz; other talkers (Auvitran AAF, MOTU AM824); clock
   source Internal with a gPTP-derived talker; the v1 image on a v1 board.
4. Update server: deployed with `../tools/deploy.sh` (0.1.8 on 2026-12-05).
