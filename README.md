# REII327 Group 13 – Evidence repository

Evidence for the REII 327 individual report *Remote Control Dashboard and RF Ground Station for the Group 13 Rail-Mounted
Gantry Hoisting System* (R. Nel, 40496325, Engineering Design 2026). Every file cited in the report is here; the report's
Appendix D (Table 36) points to these folders. References such as `E05/20261127_151243` in the report's verification table
(Table 31) mean `evidence/E05_dashboard_sessions/20261127_151243/`.

Test videos are on YouTube (report Table 37, [V1]–[V20]); they are not stored here.

## Source code (frozen for the 2 Dec 2026 demonstration)

| Folder | Contents | Version |
|---|---|---|
| `firmware/crane_rig_IDF/` | ESP32-S3 crane controller firmware (ESP-IDF v6.1): radio, safety, drive (EEII 1), trolley (MCTR 1), magnet (EEII 2), load cell (MCTR 2), anti-sway, Auto, PINTEST. Settings and change log in `main/rig_config.h` and `main/main.c`; one README per module. | **v5.5.8**, 1 Dec 2026 |
| `firmware/groundstation_C3/` | ESP32-C3 USB ground station (PlatformIO, RF24 1.6.x) | v4.1.0-c3 |
| `dashboard/` | Python backend (`server.py`, `link.py`, `icd.py`, `ramp.py`) and browser UI (`web/`) | dashboard v5.5.7 |
| `tools/` | `smoke_test.py` (bench / distance sweep), `session_report.py` (session statistics and plots), `latency_stats.py` (one-sided t-test for REII-17/20/21), `rig_console_log.py`, `breakout_map.py` | – |
| `docs/` | Crane console command reference | v5.5.1 |

v5.5.8 final settings: drive overcurrent trip 3.0 A RMS held for 1 s (b0, latched); trolley open loop by default; soft rail
limits disabled (trolley encoders failed); magnet fault check can be overridden from the dashboard ("Ignore magnet faults",
ICD Table 33 b5) while the J6.8 current-sensor joint is broken; lost-link timeout 1000 ms.

Build: `idf.py build flash monitor` in `firmware/crane_rig_IDF` (ESP-IDF v6.1); `pio run -t upload` in
`firmware/groundstation_C3`; `pip install -r dashboard/requirements.txt` then `python dashboard/server.py` (http://localhost:5000).

## Evidence folders

| Folder | What it holds | Report section |
|---|---|---|
| `evidence/E01_rf_characterisation_inc2/` | Increment 2 checkpoint report (nRF24 link characterisation), packet-loss / ACK-reliability plots, channel surveys | §3.1.4, §4.3.1, Figs 8, 9, 17 |
| `evidence/E02_icd_wiring_architecture/` | ICD-001 Rev A, MCU wiring and pin allocation Rev C, system architecture and FFBD sources (draw.io) | Ch. 2, Table 19, App. C |
| `evidence/E03_test_procedures/` | ITP-REII and PINTEST procedures, per-package test procedures | Ch. 4 |
| `evidence/E04_bench_smoke_tests/` | 200-PING smoke tests: 16 Oct (Inc 3), 28 Oct (stage 2a PASS), 26 Nov (assembled rig), 30 Nov distance sweep 5–20 m (`20261130_115305` … `_115712`) | Tables 24, 25 |
| `evidence/E05_dashboard_sessions/` | Per-command `telemetry.csv` and `events.log` for every session the report cites (22 Nov – 1 Dec), incl. current-sensor calibration (23 Nov), rail runs (27 and 30 Nov) and the open-loop session of 1 Dec | Tables 24, 30, 31; §4.3.4, §4.5 |
| `evidence/E06_integration/` | PINTEST dry run (22 Nov, 22/22) and full-crane PINTEST (25 Nov, 20/20); E-stop without link (26 Nov); REII-15 start-up / Reset interlock; REII-17 E-stop latency, REII-20 command latency, REII-21 lost link (scope trials, CSV, statistics, photos); rail run 27 Nov; encoder logs 30 Nov and 1 Dec | Tables 22, 26, 27; Figs 19–21; §4.5 |
| `evidence/E07_firmware_status/` | Firmware status documents v5.0.0-rc1 … v5.4.3 and the v5.4 boot console log (later versions: `rig_config.h` change log) | Table 20 |
| `evidence/E08_photos/` | Ground station, controller with breakout boards, sensor dividers, brake / light switch boards, wired rig, rail 30 Nov | Figs 11, 14, 15 |
| `evidence/E09_simulation/` | Sway / ramp / figure scripts; the anti-sway host test is in `firmware/crane_rig_IDF/main/antisway/host_test/` | §3.1.5, §3.2.6 |
| `evidence/E10_timesheet/` | Final REII timesheet (real minutes per task, increments 2–4) | App. A |

## How the key results can be reproduced

* Latency statistics (Table 26): `python tools/latency_stats.py evidence/E06_integration/REII-17_estop_latency/REII-17_trials.csv --limit 50 --alpha 0.005`
  (REII-20 with `--limit 50`, REII-21 with `--limit 1500`, both α = 0.05).
* Packet loss and RTT per session (Tables 24, 25): `python tools/session_report.py evidence/E05_dashboard_sessions/<session>`.
* Anti-sway simulation (§3.2.6): see `firmware/crane_rig_IDF/main/antisway/host_test/README.md`.
