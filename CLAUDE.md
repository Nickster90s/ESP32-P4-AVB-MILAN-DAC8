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
- Entity model ID `...4E 53 41 56 02` (bump on any descriptor change); one
  AAF input "Input 1-8", CRF "Media Clock Input", clusters "DAC 1".."DAC 8",
  no outputs (`AVDECC_TALKER` 0 compiles AVB16's talker out; this leaves
  `-Wtype-limits` warnings on `di < 0` — harmless).
- No MAAP (listener only). EMAC perfect filters: 3 AVB + 1 per stream + 2 IP.
- No PSRAM (as the AoIP DAC8): control queue and everything internal; ~250 KB
  free.

## Open work

1. Hive's Milan report for this entity (never read yet).
2. Measure `AP_DMA_AHEAD_FRAMES` (sets the smallest talker offset) and the
   PCM1690 output delay (`AP_DAC_DELAY_FRAMES`) against another Milan
   listener on a scope.
3. Soaks of hours; 48 kHz; other talkers (Auvitran AAF, MOTU AM824); clock
   source Internal with a gPTP-derived talker; the v1 image on a v1 board.
4. Update server: `dist/avbdac8*` not uploaded.
