# Rail integration without the magnet — Fri 27 Nov 2026 (afternoon)

Every package was on the rail except the magnet (MCTR 1 lateral, MCTR 2 hoist, EEII 1 drive, load cell, E-stop, status light, REII link). Crane firmware v5.5.0, dashboard keys: ← → = trolley 100 %, ↑ ↓ = hoist 60 %. Ground station on COM9, channel 77, 2 Mbps, **PA LOW** on both radios (PA HIGH was set on the ground station only, 14:55:52–session end, without `--rig-port`, so the crane replies stayed LOW).

Sessions: `06_Dashboard_Sessions/20261127_142437` (14:51–15:12, the first 27 min were COM9 not plugged in) and `20261127_151243` (15:12–15:29). Video: `Videos/Rail integration (minus magnet).mp4` (3 min 32 s). The analysis was done from `telemetry.csv` / `events.log` (20 Hz telemetry, ±50 ms).

## Results

| Item | Result | Files |
|---|---|---|
| Trolley speed (PT1) | Steady **≈ 400 mm/s** at 100 % (forward median 399, reverse 408–427 mm/s), peak 454 / 456 mm/s; full runs 3.6–4.9 m at a mean 374–393 mm/s; ≈ 3.7 s to cover the first 1 m. That is the v5.5.0 setting (100 % = 400 mm/s) and the motor limit measured on the bench (≈ 450 mm/s at 100 % duty). **PT1 (1 m/s) not met — 0.40 m/s.** | rail_trolley_runs.csv, rail_trolley_speed.png, run_*_trolley.png |
| Bends | Trolley went through the bends at full speed in both directions: no encoder fault (b5), no rail-limit (b3), the encoder speed stayed 380–440 mm/s over the full-length runs that include the bends; 6.5 m of encoder travel (−1 263 → +5 281 mm) | video, rail_trolley_speed.png |
| Normal stop (key released) | Trolley coasts 150–370 mm and takes 1.3–2.8 s to rest (session_report "Trolley runs") | 151243/SUMMARY.md |
| Hoist speed | 60 % command → **48 mm/s** up and down (consistent with 80 mm/s at 100 % = 60 Hz). PT2 at 100 % not run (the keys send 60 %) | 151243/SUMMARY.md |
| Hoist position | **Zero position at the bottom** at 14:56:34 and again at 15:00:11 (hoist_pos → 0); **half-way up** the dashboard read **757–772 mm** (15:18–15:21) against half of the 1.6 m stroke ≈ 800 mm (not taped) | rail_hoist_position.png, events.log |
| Load cell | ≈ 14.4–16.0 kg read with the test weight on the hook (14:53–14:58), 0.0–1.0 kg without | telemetry.csv |
| E-stop while driving (15:18:58.8, trolley −100 % + hoist −60 %) | Hoist 0 mm/s in the next frame, brake clamped, VFD off (health 11), soft stop latched on the dashboard. **Trolley: ENA 0 % at once but it coasted 319 mm and was at rest only after 1.85 s (position) / 2.18 s (speed < 5 mm/s) — over the 1.5 s limit (R3.2)** | rail_estop_coast.png, rail_safety_events.csv |
| E-stop while hoisting (15:21:07.9) | Hoist 0 in the next frame, brake clamped | rail_safety_events.csv |
| E-stop latch / Reset | 9 E-stops: each latched, Reset refused while pressed, accepted after twist-out | events.log |
| Ground station unplugged while hoisting (15:21:47.1) | Dashboard latched soft stop at once; on reconnect (12 s later) the crane showed hoist 0, brake clamped, b7 latched, hoist moved 23 mm after the last frame; speeds stayed 0 until the operator commanded again | rail_safety_events.csv |
| Link | PER 7.4 % / 13.6 % overall (including the deliberate unplugs and power-off). Without lost-link episodes: idle 1.9 / 5.1 %, trolley only 0.0 / 4.8 %, **hoist (VFD) running 20.7 / 35.4 %**. 26 lost-link events: 12 with the hoist running, 9 in one 2-min stretch (15:23–15:26) with the E-stop latched and the trolley parked at 1.85 m (cause not found), the rest at connect, PA change and power-off. RTT p95 0.81 / 1.59 ms, max 4.78 ms. Command rate 19.3 / 17.9 Hz (crane console open on COM12) | rail_per_by_state.csv/.png, link.png |
| Watch items | Magnet current read up to 18.4 A with the magnet unplugged (noise into the ADS1220, as on 26 Nov); VFD current read 9.9 A for 0.5 s with the VFD off during an E-stop latch (15:05:20) — no trip because the VFD was disabled | telemetry.csv |

## Operator notes (Adriaan, 27 Nov evening)

- **Rail length measured: 19.9 m.**
- Driven from 5–10 m away; crane MCU on its power bank. Adriaan set the radios to HIGH, but the log shows only the ground station changed (14:55:52, no `--rig-port`), so the crane stayed at LOW.
- Lost links put down to the **10 µF decoupling on the radio modules** → 100 µF on both radios before Monday. Firmware v5.5.1 starts the crane radio at PA MAX and the dashboard defaults to `--pa MAX`.
- The 9 lost-link events at 15:23–15:26 (E-stop latched): the dashboard page crashed in Microsoft Edge (error shown) and recovered after leaving full-screen. That was the PC, not the radio.
- Overload (> 35 kg) will not be tested: the lateral trolley is not designed for it.
- Wheel turns cannot be counted from the video (trolley a few pixels tall, wheels inside the flange, camera panning). Scale check Mon 30 Nov: zero at one end stop, drive to the other end of the 19.9 m rail.
- Stopping: needs to be 50–100 mm after a key release → firmware v5.5.1 trolley braking (crane_rig_IDF/main/trolley/README.md).

## Not measured today (needs the rail again)

Encoder scale over the full rail, tape checks of trolley_pos / hoist_pos, v5.5.1 stop distances, RF sweep vs distance (PA MAX, 100 µF), PT2 at 100 %, sway (REII-50/51), Auto cycle, usability, magnet items. Overload: not tested (lateral design limit).
