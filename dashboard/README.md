# REII Crane Dashboard

The operator's PC application for the Group 13 gantry crane: **live monitoring of every telemetry field and full command of the crane** over the nRF24 radio link (SysRS FR12, FR13, OQ3; REII SoW items 3–5).

It has two parts:
* **Backend (`server.py`), run in a terminal.** It owns the ground station's USB port and runs the ICD IF10.0 operating sequence: USB check → radio set-up → 20 Hz command loop.
* **Web page (`web/`), opened in a browser** at `http://localhost:5000`. It works offline; nothing is loaded from the internet.

```
 Browser page ──HTTP / SSE──► server.py ──USB 115 200──► ground station ──nRF24 ch77 2 Mbps──► crane MCU
 (controls, drawing,           (20 Hz Table 33 loop,       (NodeMCU-32S, COM10)    ◄── Table 34 telemetry
  readouts, log)                ramp, deadman, CSV)                                    in every auto-ACK
                     optional ──USB──► crane console (COM12): load cross-check, tare / calibrate, PA / channel
```

---

## Build progress

| Date | State | Where |
|---|---|---|
| 18–20 Oct | **First dashboard** (Increment 3): Flask + Socket.IO, Table 33 / 34 pack and unpack, sliders, fault list. Never saw an ACK, because the radio link itself was down (0 frames on the crane), so it was never verified | `Increment 3/dashboard_Pycharm_firmware/` (superseded) |
| 28 Oct | **Rewritten for Increment 4.** Python standard library HTTP server + Server-Sent Events, so the only dependency is `pyserial`. Added the ICD operating sequence, 20 Hz control loop, full Table 34 decode, gantry drawing, S-curve ramp, deadman, soft stop, per-command CSV and event log | this folder |
| 28 Oct ~22:48 | **Live load cell.** Real load in the readout, the bar and the chart. USB cross-check against the crane's own reading. **Tare** / **Calibrate** buttons | snapshot: `../Backup Dashboard with load cell working/` |
| 28 Oct ~23:23 | **Radio panel.** Power LOW / HIGH on both ends. Clean-channel switching (75–81, 2–4) with automatic fall-back. The crane is put back on the dashboard's channel after a reboot | snapshot: `../Backup Channel swithcing  added plus RP/` |
| 29 Oct 00:00 | Verified: link up, crane resync after reboot, **channel 77 → 80 → 77 switched and confirmed** with the crane answering on each | `../results/dashboard/20261029_000031/` |
| 20 Nov | **Physical E-stop shown like a fault.** Table 34 health b1 (latched on the crane until Reset) → soft stop latched here (speeds 0), red E-STOP banner, fault event in the log; cleared event after the crane accepts Reset | `link.py` `_check_estop`, `web/app.js`, `web/index.html` |
| 20 Nov | **Current-sensor calibration** like the load cell: under *Hoist drive current* (EEII 1, J6.7) and *Magnet* (EEII 2, J6.8): **Zero**, **known A** + **Calibrate** (crane console `DRIVE IZERO` / `DRIVE ICAL` / `MAGNET ZERO` / `MAGNET CAL`, saved in the crane's NVS from v5.2.2), plus the crane's own sensor voltage / zero / V/A under each reading. Needs `--rig-port COM12` | `link.py`, `web/app.js`, `web/index.html` |
| 21 Nov | **Overload 35 kg** (MCTR 2; load cell rated 100 kg): fault label, load bar 0–50 kg with the marker at 35 kg | `icd.py`, `web/app.js`, `web/index.html`, `web/style.css` |
| 22 Nov | **v5.4.0 (final, with crane firmware v5.4.0).** *Anti-sway* readout: shaper (ZVD / ZV / off), pendulum length L (measured / assumed, follows the hook), period T, **estimated** sway angle with 30 s peak, from Table 34 bytes 19–24; the hook in the drawing swings by that angle; sway trace in the 30 s chart; *Set period* / *Set length* / shaper select send `SWAY T` / `SWAY L` / `SWAY SHAPER` to the crane (needs `--rig-port`). **FW-R2:** deadman heartbeat from a Web Worker (no more 60 s trips in a background tab). **FW-R8:** 20 Hz grid kept (re-anchored only when > 1 period late) + measured *Rate* in the header and `rate_hz_meas` in the state; bench test 19.9 Hz. `--accel` default 70 %/s (= the crane's 0.70 m/s² limit). `telemetry.csv` gains `sway_flags, sway_len_mm, sway_period_s, sway_angle_deg_est` (appended). Tool rows now really hide without `--rig-port` | `icd.py`, `link.py`, `server.py`, `web/` |
| 23 Nov (evening) | Magnet *Calibrate* tooltip: a known current through the sensor — magnet on **or a bench supply with the magnet off** (needs crane firmware 5.4.2; 5.4.1 refused every magnet CAL with the magnet off). | `web/index.html` |
| 23 Nov | **v5.4.1 VFD current RMS (with crane firmware v5.4.1).** The *Hoist drive current* check line shows mean V, AC RMS mV, noise floor, samples / window and turns red with an ADC-limit warning; Zero / Calibrate tooltips say drive off 2 s / motor steady 2 s + true-RMS meter; clip / undivided-sensor messages are logged as warnings. Why: `../crane_rig_IDF/main/drive_electronics/README.md` (v5.4.1 section). **Verified 23 Nov** (`../results/dashboard/20261123_135614/`): Zero + 35 Calibrate points 0.27–3.21 A from the dashboard, the *Hoist drive current* readout within 6 mA of the clamp meter | `link.py`, `web/app.js`, `web/index.html` |
| 21 Nov | **Auto mode** (crane firmware v5.3.0 runs the pick-and-place cycle): switching *Auto mode* on holds the sliders at 0, greys out the sliders and the magnet switch, and the magnet switch follows the crane (so after Auto ends or is aborted with a load on the hook the dashboard keeps the magnet ON). The crane's steps (GRIP, LIFT, TRAVEL, SETTLE, LOWER, RELEASE, RAISE, DONE / ABORTED + reason) show under the switch and in the log — needs `--rig-port COM12` | `link.py`, `web/app.js`, `web/index.html` |

**Next** (B1–B6 in `../README.md` → *Dashboard*):
* ~~background-tab heartbeat fix~~ done 22 Nov (v5.4.0, Web Worker);
* measured / modelled badges;
* PA MAX in the UI;
* ~~auto mode~~ done 21 Nov (crane firmware v5.3.0; no obstacles in the demo);
* ~~**ZV anti-sway**~~ done 22 Nov: on the crane (v5.4.0, ZVD default) so it also works for Auto and through a lost page;
* session summary.

---

## Features

### Monitoring (FR12)

| Area | What it shows |
|---|---|
| **Gantry drawing** | Trolley position along the rail, hook height, magnet on / off, the load box with its weight, rail end-stops (red at a rail limit), direction arrows |
| **Readouts** | Every ICD Table 34 field in engineering units: trolley position (m) / speed (m/s), hook height (m), hoist speed (mm/s), load (kg) with a 20 kg bar, hoist-drive current (A), magnet current (A) + status, telemetry age |
| **Faults** | The 8 `fault_flags` lamps (VFD overcurrent, overload > 20 kg, brake, rail limit, magnet, encoder, VFD fault, wireless timeout) and `error_code` |
| **Crane status** | The 5 `system_health` lamps: link OK, E-stop, auto mode, brake clamped, VFD enabled |
| **Link bar** | State, loss over the last 100 commands, round-trip time, retries, commands sent, radio power and channel |
| **Last 30 s chart** | Trolley position, hook height, load |
| **Last frames on air** | The 32 bytes of the last command (Table 33) and the last reply (Table 34), coloured by field; hover a byte for its name |
| **Event log** | Link up / lost, faults raised / cleared, deadman, soft stop, channel / power changes, crane warnings |

### Control (FR13)

| Control | Effect (Table 33) |
|---|---|
| **Trolley / Hoist sliders** (−100…+100 %) | Target speed. The value actually sent ("Sent to crane") follows it through the **S-curve ramp** (100 %/s acceleration, 400 %/s² jerk). `segment_idx` counts ramp steps |
| **Return to zero when released** (on by default) | Slider springs back to 0 when let go |
| **Keyboard** | ← → trolley, ↑ ↓ hoist (60 % while held), **M** magnet, **Space** soft stop |
| **Energise magnet** | byte 6 `magnet_state` |
| **Hold hoist brake** / **Auto mode** | byte 3 bits b4 / b2 |
| **Reset faults** / **Zero position** | b1 / b3, sent for 5 commands |
| **Current Zero / Calibrate** (with `--rig-port`) | crane console: `DRIVE IZERO`, `DRIVE ICAL <A>`, `MAGNET ZERO`, `MAGNET CAL <A>` (not over the radio) |
| **Ping crane** | one `msg_type` 1 frame |
| **Soft stop** | b0 + both speeds to 0 at once; latched until **Release soft stop** |

**Soft stop is a software command.** The red hardware E-stop (SysRS PHY2) is the safety stop and cuts HV on its own.

**E-stop on the crane (20 Nov):** when telemetry shows health b1 (E-stop latched), the dashboard latches the soft stop itself, zeroes both speeds, shows a red banner and logs it as a fault. To drive again: twist the E-stop out → **Reset faults** → **Release soft stop**.

### Radio panel

* **Power: Low (−12 dBm) / High (−6 dBm).** Changed on the ground station, and on the crane too when `--rig-port` is given. MIN / MAX come from the command line (`--pa MAX` for the rail).
* **Channel: the clean channels from the Increment 2 surveys.** 75–81 (above Wi-Fi ch 11; 77 is the ICD default) and 2–4 (below Wi-Fi ch 1). Hover for the worst measured occupancy; the list is in `radio.py`.
  * Needs `--rig-port`; the trolley and hoist must be at rest.
  * The crane switches first, then the ground station.
  * If no ACK arrives within 6 commands (0.3 s), both ends go back to the previous channel by themselves.
  * On Ctrl+C the crane is put back on 77.

### Load cell (with `--rig-port`)

* The big number is the **radio value** (Table 34 bytes 10–11, 20 times a second).
* The green line under it is the **crane's own reading over USB** (`LOAD WATCH`, 5 Hz). "Radio value matches" means the two agree to within 0.15 kg.
* **Tare** (hook empty).
* **Calibrate:** hang a known mass, type its kg, press Calibrate. The event log shows *load cal done*.

### Safety built in

* **Deadman.** If the page's heartbeat stops for 1 s (tab closed, PC asleep), both targets go to 0 and the ramp stops the crane. A banner is shown.
* **Lost link.** After 10 missed ACKs in a row (~0.5 s) the link shows **No reply from crane**. The crane's own 500 ms timer puts it in **Safe Hold** (speeds 0, brake clamped, magnet kept on; ICD D8) and latches *Wireless timeout* until **Reset faults**.
* **Dashboard closed.** Commands stop, so the crane enters Safe Hold by itself.

---

## Setup

**Needs:** Windows PC, Python ≥ 3.10, the ground station on COM10 (and optionally the crane's USB on COM12), a browser.

1. **Flash both boards** with the Increment 4 firmware: crane `crane_rig_IDF` v4.4.1, ground station `groundstation_PIO` v4.1.0 (see `../README.md`).
2. **Check the link** with the smoke test (`../tools/smoke_test.py`). The dashboard assumes a working link.
3. **Close every serial monitor.** Windows lets only one program hold a COM port.
4. Install the one dependency:

   ```powershell
   cd "D:\DESIGN GIT\Design-Material\Increment 4\dashboard"
   python -m pip install -r requirements.txt
   ```

## Usage

```powershell
python server.py --port COM10                          # ground station only
python server.py --port COM10 --rig-port COM12 --open  # + crane console: load cross-check, tare / calibrate, channel switching
python server.py --port COM10 --rig-port COM12 --pa MAX --open   # on the rail (5-10 m)
```

Open **http://localhost:5000** (`--open` does it for you). Stop with **Ctrl+C**.

On start the terminal and event log show the operating sequence:

```
Link connecting: checking ground station on COM10
Ground station ready: ch 77, 2Mbps, PA LOW, profile ICD
Link running
```

A *Wireless timeout* fault can appear right after start. If the crane was already running before the dashboard, it latched the fault while no commands were arriving. Press **Reset faults** to clear it. After a fresh crane boot it clears by itself within a few commands.

| Option | Default | Meaning |
|---|---|---|
| `--port` | (required) | Ground-station port, e.g. COM10 |
| `--rig-port` | none | Crane USB console (COM12): load cross-check, tare / calibrate, power / channel on the crane |
| `--rate` | 20 | Command rate in Hz (ICD: 20–50) |
| `--pa` | LOW | Radio power at start: LOW on the bench (< 2 m), MAX on the rail |
| `--accel` / `--jerk` | 100 / 400 | S-curve limits in %/s and %/s² |
| `--rail-mm` / `--stroke-mm` | 20000 / 1600 | Size of the drawing (rail: MCTR 1 estimate 20–30 m; set to the measured rail and hoist stroke) |
| `--http-port` / `--host` | 5000 / 127.0.0.1 | Web server; `--host 0.0.0.0` lets another PC on the network open it |
| `--open` | off | Open the browser automatically |

**Keep the dashboard tab in the foreground while operating.** A hidden tab currently makes the deadman trip once a minute (B1 will fix this).

---

## Evidence written by every session

`../results/dashboard/<YYYYMMDD_HHMMSS>/`

* **`telemetry.csv`** — one row per command (20 per second). Columns:

  | Group | Columns |
  |---|---|
  | Link | `time, seq, ack, rtt_us, arc` |
  | Every Table 33 field | `msg_type, mode_flags, trolley_cmd, hoist_cmd, magnet_state, segment_idx` |
  | Every decoded Table 34 field | `tlm_seq_ack, trolley_pos_mm, hoist_pos_mm, trolley_vel_mm_s, hoist_vel_mm_s, load_kg, vfd_current_a, magnet_current_a, magnet_status, error_code, fault_flags, system_health` |
  | Both raw 32-byte frames | `downlink_hex, uplink_hex` |

* **`events.log`** — timestamped link, fault, deadman, soft-stop, power / channel and crane events.

These files are the FR12 / FR13 verification evidence for the report. Use them for PER / RTT over a session, load vs reference masses, position vs tape, and the timing of the lost-link stop.

---

## Files

| File | Role |
|---|---|
| `server.py` | Entry point: options, web server, HTTP API |
| `link.py` | Ground-station link: operating sequence, 20 Hz loop, ACK / telemetry handling, deadman, soft stop, power / channel changes, crane console, CSV / log |
| `icd.py` | Table 33 / 34 pack and unpack (`python icd.py` runs its self-test) |
| `ramp.py` | Jerk-limited S-curve ramp (`python ramp.py` prints a 0 → 100 % → 0 profile) |
| `radio.py` | Power levels and the clean-channel list with its survey sources |
| `web/index.html`, `app.js`, `style.css` | The page |

HTTP API (JSON), used by the page:

| Endpoint | Purpose |
|---|---|
| `GET /api/state` | Snapshot |
| `GET /api/icd` | Byte maps |
| `GET /api/history` | Last 30 s |
| `GET /events` | SSE: snapshot every 100 ms + new log events |
| `POST /api/control` | Targets and switches; also the deadman heartbeat |
| `POST /api/action` | `soft_stop`, `release_stop`, `reset`, `zero`, `ping`, `pa`, `channel`, `load_tare`, `load_cal` |

---

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `could not open port COM10` | A monitor or the smoke test still holds the port. Close it |
| Link stays **No reply from crane** | Run the smoke test. If G4 fails, the radio link is down; the dashboard can't fix that. Check `cfg_errors=0` and `ce_j3_3=1` on the crane |
| Values move although nothing is connected to the crane | The crane is in `TLM MODEL` (bench model). Only the load cell is measured until the crane interfaces C1–C7 are done |
| Channel selector greyed out | Start with `--rig-port COM12`, and bring trolley and hoist to rest |
| Deadman banner every minute | The tab is in the background. Keep it in front (B1) |
| Load shows **over range** | A J6 signal wire is open or crossed (`saturated=1` on the crane); counts as an overload |

## 30 Nov 2026 (crane firmware v5.5.7) - Ignore magnet faults

* New switch **Ignore magnet faults** (and `--no-magnet-faults` to start with it on). It sets Table 33
  `mode_flags` b5 on every frame; the crane then reports the magnet from the command only and never raises
  the magnet fault (b4). The crane echoes it in Table 34 `system_health` b5 ("Magnet fault check off"), shown
  under the switch. The state is held by the server, so a page reload keeps it.
* Reason: the J6.8 magnet current sensor read 2.51 V at 0 A on 30 Nov (25 A shown idle) - see
  `crane_rig_IDF/main/magnet/README.md`.
* Browser note (30 Nov): the 20 Hz rate drops / "Deadman: no heartbeat from the dashboard page" events coincided
  with msedge.exe system errors ("unknown hard error"). Use Chrome or Firefox for the demo if Edge misbehaves.
