# Drive electronics firmware (EEII 1 VFD, ICD IF6.0) — crane MCU v4.5.0

> **v5.1.0 changes (19 Nov 2026) — these replace what is written further down:**
> - **No drive-enable pin (v5.2.4, EEII 1 21 Nov).** J3.4 is not driven any more; "drive off" = SPWM idle on all three phases. Without it nothing holds the bridge off while the MCU resets or is flashed (SPWM pins float) — EEII 1 to check the gate-driver inputs have pull-downs. `drv_en_bit = 1` in `main.c` brings J3.4 back.
> - **Hoist (v5.2.4, MCTR 2 21 Nov):** spool 66 mm with cable, gearbox 76.15:1, motor Askari MS632-4 (4-pole, 1360 rpm at 0.18 kW). Rope speed at 50 Hz ≈ **67 mm/s** (≈ 1480 rpm at the light hoist load: π × 66 × 1480 / 76.15 / 60). **No travel limits** (rope long enough); Zero Position with the hook on the ground; lifts ~1.6–2 m. Load cell 100 kg, **overload 35 kg**.
> - **No DRV_FAULT output exists:** J3.5 is unused. All fault handling is in this firmware.
> - **VFD current is read** from J6.7 (AIN2) through the shared ADS1220, every 0.5 s (v5.4.1: true RMS, **calibrated 23 Nov to within 6 mA of a clamp meter, 0.27–3.21 A**). Overcurrent **≥ 1.5 A RMS for 1 s** (v5.5.1; 3 A from v5.4.1, 10 A before; console `DRIVE ITRIP <A> [ms]`, until reboot) → fault b0: drive off, brake clamped, latched until Reset. There is no "no current while running" fault. **v5.2.2: the sensor is an Allegro ACS712** — wiring, battery test and calibration in the section *VFD current sensor (ACS712)* below.
> - **Physical E-stop** (J7.10) stops the drive at once (no ramp), clamps the brake, latched until Reset.
> - **Tested 19 Nov** on a 150 V AC supply, dashboard → link → MCU → optos → drive → motor + gearbox: all three phases, both directions. Start current ~1 A, running ~0.3 A. Motor line-line voltage at 50 Hz = 0.612 × 0.70 × 212 V ≈ 91 V (≈ 90 V measured).
> - Telemetry bytes 12–13 now carry the VFD current (A × 10).

Added 17 Nov 2026. Everything new lives in this folder. Every assumed value is in **one place**: `main.c` → `start_drive_electronics()`. Each line there is marked **CONFIRMED** or **ASSUMED**.

| File | What it does |
|---|---|
| `drive_spwm.c/.h` | 3-phase SPWM on the MCPWM peripheral: **10 kHz carrier**, V/f amplitude, B/C swap for reverse, opto inversion, idle hold, fixed-duty square test mode |
| `drive_control.c/.h` | Hoist drive state machine (100 Hz task): dashboard `hoist_cmd` → SPWM + DRV_EN + brake; fault inputs; lost link; overload; `DRIVE …` console commands |
| `mcp_shared.c/.h` | One owner for the MCP23017 latches, so the nRF CE (GPA0), DRV_EN (GPA1) and the brake (GPB5) never overwrite each other |

## Pins

| Header | Signal | MCU | Dir | Level / behaviour |
|---|---|---|---|---|
| J7.8 | VFD_SPWM_A | GPIO38 | out | 10 kHz SPWM. **Pin is inverted** (the 4N25 inverts back) |
| J7.7 | VFD_SPWM_B | GPIO39 | out | lags A by 120° on UP |
| J7.6 | VFD_SPWM_C | GPIO40 | out | lags A by 240° on UP |
| J3.4 | — | MCP GPA1 | — | **not used from v5.2.4** (no drive-enable pin, EEII 1 21 Nov) |
| J4.8 | HOIST_BRAKE | MCP GPB5 | out | **LOW = brake APPLIED (engaged), HIGH = released** (final v5.4.0, verified on the rig; `brake_release_high = true`). LOW from boot; HIGH only while hoisting. Spring-applied brake (MCTR 2): no 12 V / MCU off → holds (SysRS FR6 met). Same sense as ICD Table 38 ("HIGH = release"); the v5.2.3 "HIGH = applied" note is withdrawn |
| J3.5 | DRV_FAULT_IN | MCP GPA2 | in | **assumed** active LOW, pull-up on → fault b6 |
| J6.7 (AN2) | VFD_CURR_IN | ADS1220 AIN2 | in | ACS712 OUT through a 10 kΩ series / 11 kΩ to ground divider (v5.4.1). True RMS from a 200 ms burst every 0.5 s on the shared ADC; calibrated 23 Nov (1.268 V, 0.04965 V/A) |

While stopped, all three SPWM pins sit **HIGH** (IR2104 IN LOW = low-side IGBTs on). An unconnected input reads "no fault" because of the pull-up.

## v5.4.1 (23 Nov 2026) — VFD current is now a TRUE RMS (replaces the reading / calibration notes below)

**Why the old reading jumped.** Up to v5.4.0 the current was **one** ADS1220 conversion every 0.5 s at 20 SPS. The 20 SPS sinc³ filter averages its input over ~50–150 ms, so an AC phase current is almost averaged away before it is read (gain ≈ |sin(πf/20)/(πf/20)|³: 50 Hz 0.2 %, 25 Hz 0.6 %, 10 Hz 26 %, 5 Hz 73 %), and `|V − zero|` of that one sample lands at a random phase. The 23 Nov calibration log (`results/dashboard/20261123_123916/events.log`) shows exactly this: with 0.27–2.98 A on the meter the sensor sat within ±60 mV of the zero with a **random sign**, `DRIVE ICAL` stored slopes from −0.0219 to +0.0173 V/A (true value ≈ 0.066 V/A), and a 0.0028 V/A slope turned noise into > 10 A → overcurrent fault.

**What it does now.** Every `cur_period_ms` (500 ms) the load-cell task switches the ADS1220 to AIN2 at **2000 SPS (turbo), no 50/60 Hz filter**, reads **~1 sample per ms for `cur_window_ms` (200 ms)** — stretched to a **whole number of drive periods** while the motor runs (e.g. 7 Hz → 286 ms) — then goes back to the bridge. Per burst:

| Step | Formula |
|---|---|
| mean (DC, 0 A point) | V̄ = Σv / N |
| AC RMS (mean removed) | V_ac = √(Σv²/N − V̄²) |
| noise removed in quadrature | V_sig = √(V_ac² − V_noise²) (V_noise measured by **Zero**) |
| current (`cur_ac = true`, phase lead) | I_rms = V_sig / slope |
| current (`cur_ac = false`, DC bus) | I_rms = √((V̄ − zero)² + V_sig²) / slope |

Worked example (30A part through the 10 k / 11 k divider, 0.0346 V/A, 2 mV RMS noise): 0.30 A RMS → 10.4 mV RMS; measured √(10.4² + 2²) = 10.6 mV; corrected √(10.6² − 2²) = 10.4 mV → **0.30 A**. Host simulation of this exact algorithm (5–50 Hz, 0.3–2.9 A, jittered 1 ms sampling): every 200 ms window within ±1 %; the old single sample read 0.00–0.26 A for 1.00 A at 25–50 Hz.

Cost: the load cell loses ~200 ms of every 500 ms (≈ 5 instead of 10 samples/s after the switch discards).

**Calibrating (dashboard *Hoist drive current*, or the console):**
1. **Zero** (`DRIVE IZERO`) — drive **off** for ≥ 2 s. Stores the 0 A point (mean) **and the noise floor** (AC RMS) from the last 4 bursts. Refused if > 30 mV RMS (current still flowing).
2. **Calibrate** (`DRIVE ICAL <A>`) — motor **running at a steady speed for ≥ 2 s**, **true-RMS** clamp meter on the **same phase lead** as IP+/IP−; type the meter's A. Slope = noise-corrected AC RMS (average of the last 4 bursts) / A. With the drive off and a DC test current (9 V battery test below) the slope comes from the DC shift instead. A slope outside **0.020–0.200 V/A** is refused and not saved.
3. `DRIVE ICLEAR` forgets zero, slope and noise floor.

At boot a stored slope outside 0.020–0.200 V/A (left by the old ICAL) is replaced by `main.c`'s value and re-saved; the stored zero is kept. **Redo Zero + Calibrate after flashing 5.4.1.**

The status line (`DRIVE STATUS`, every 5 s on the dashboard) adds `vfd_ac_mv, i_noise_mv, vfd_dc_a, i_n, i_win_ms, i_clip, i_mode`.

**Divider and trip (CONFIRMED 23 Nov, v5.4.1):** 10 kΩ in series from ACS712 OUT to J6.7 + **11 kΩ from J6.7 to ground** (11.1 kΩ measured, ITP-DRV DRV-02) — the same on the magnet sensor (J6.8). Ratio 11 / 21 = **0.524** (0.526 with 11.1 kΩ); replaces the 10 k / 20 k × 2/3 in the tables below. **Overcurrent trip: 1.5 A RMS for 1 s from v5.5.1** (3 A on 23 Nov, 10 A before), latched until Reset. At 1.5 A the signal peaks at 1.268 + 1.5 × 0.04965 × √2 = **1.37 V** (FR9 / IR2 ≤ 2.048 V). `DRIVE ITRIP` alone prints the level, time and present current; `DRIVE ITRIP 2.0 1500` sets 2 A for 1.5 s until reboot (0.3–10 A, 100–10 000 ms; a warning is printed above the agreed 3 A).

### Calibration result — TESTED 23 Nov 2026 (v5.4.1, divider fitted)

Session `Increment 4/results/dashboard/20261123_135614/events.log` (13:56–14:03), motor running from the dashboard, true-RMS clamp meter on the same phase lead as IP+/IP−. Zero with the drive off, then `DRIVE ICAL` at 35 steady currents.

| Quantity | Result | Now in |
|---|---|---|
| 0 A point (`DRIVE IZERO`) | **1.2680 V** (1.2677–1.2685 V during the run) | NVS + `cur_zero_v = 1.268f` |
| Noise floor | **0.68 mV RMS = 0.014 A** | NVS (`vfdn`) |
| Slope (`DRIVE ICAL`, last point 159.46 mV RMS at 3.212 A) | **0.04965 V/A** | NVS + `cur_v_per_a = 0.04965f` |
| Straight-line fit, 35 points 0.27–3.21 A | 49.70 mV/A, offset −0.14 mV, **R² = 0.99999** | — |
| Per-point slope | 49.56 ± 0.16 mV/A (48.97–49.76) | — |
| Reading error with the saved slope | **max 6 mA** (max 1.4 % at 0.29 A, mean −0.2 %) | — |
| 3 A trip | Fault b0 raised at 14:02:57 as the current passed ≈ 3 A; again at 14:04:47 / 14:06:31 | `oc_trip_a = 3.0f` |
| Signal at the trip | 1.268 V + 3 A × 0.04965 × √2 = **1.48 V peak** (≤ 2.048 V, FR9 / IR2) | — |

| # | Clamp meter (A RMS) | Sensor AC RMS (mV) | Reading with 0.04965 V/A (A) | Error |
|---|---|---|---|---|
| 1 | 0.271 | 13.34 | 0.269 | -0.002 (-0.9 %) |
| 2 | 0.290 | 14.20 | 0.286 | -0.004 (-1.4 %) |
| 3 | 0.334 | 16.59 | 0.334 | +0.000 (+0.0 %) |
| 4 | 0.397 | 19.60 | 0.395 | -0.002 (-0.6 %) |
| 5 | 0.452 | 22.49 | 0.453 | +0.001 (+0.2 %) |
| 6 | 0.518 | 25.60 | 0.516 | -0.002 (-0.5 %) |
| 7 | 0.565 | 27.99 | 0.564 | -0.001 (-0.2 %) |
| 8 | 0.630 | 31.12 | 0.627 | -0.003 (-0.5 %) |
| 9 | 0.722 | 35.64 | 0.718 | -0.004 (-0.6 %) |
| 10 | 0.829 | 41.05 | 0.827 | -0.002 (-0.3 %) |
| 11 | 0.868 | 42.93 | 0.865 | -0.003 (-0.4 %) |
| 12 | 0.920 | 45.61 | 0.919 | -0.001 (-0.1 %) |
| 13 | 0.999 | 49.44 | 0.996 | -0.003 (-0.3 %) |
| 14 | 1.044 | 51.75 | 1.042 | -0.002 (-0.2 %) |
| 15 | 1.198 | 59.41 | 1.197 | -0.001 (-0.1 %) |
| 16 | 1.256 | 62.26 | 1.254 | -0.002 (-0.2 %) |
| 17 | 1.310 | 65.01 | 1.309 | -0.001 (-0.0 %) |
| 18 | 1.409 | 69.83 | 1.406 | -0.003 (-0.2 %) |
| 19 | 1.621 | 80.57 | 1.623 | +0.002 (+0.1 %) |
| 20 | 1.724 | 85.32 | 1.718 | -0.006 (-0.3 %) |
| 21 | 1.834 | 90.91 | 1.831 | -0.003 (-0.2 %) |
| 22 | 1.955 | 97.05 | 1.955 | -0.000 (-0.0 %) |
| 23 | 2.036 | 101.17 | 2.038 | +0.002 (+0.1 %) |
| 24 | 2.127 | 105.79 | 2.131 | +0.004 (+0.2 %) |
| 25 | 2.209 | 109.51 | 2.206 | -0.003 (-0.2 %) |
| 26 | 2.306 | 114.31 | 2.302 | -0.004 (-0.2 %) |
| 27 | 2.421 | 120.06 | 2.418 | -0.003 (-0.1 %) |
| 28 | 2.515 | 124.90 | 2.516 | +0.001 (+0.0 %) |
| 29 | 2.614 | 129.97 | 2.618 | +0.004 (+0.1 %) |
| 30 | 2.712 | 134.44 | 2.708 | -0.004 (-0.2 %) |
| 31 | 2.821 | 140.02 | 2.820 | -0.001 (-0.0 %) |
| 32 | 2.933 | 145.94 | 2.939 | +0.006 (+0.2 %) |
| 33 | 3.033 | 150.61 | 3.033 | +0.000 (+0.0 %) |
| 34 | 3.125 | 155.12 | 3.124 | -0.001 (-0.0 %) |
| 35 | 3.212 | 159.46 | 3.212 | -0.000 (-0.0 %) |

What it says about the hardware:
- Zero 1.268 V ÷ 0.526 = 2.41 V at the sensor → the ACS712 VCC (J9.1) is ≈ 4.82 V (ratiometric part: 0 A = VCC / 2).
- 49.65 mV/A ÷ 0.526 ≈ 94 mV/A at the sensor. Both modules are **marked 30A** (checked 23 Nov); the measured slope is what the firmware uses, and J6.7 stays ≤ 2.37 V over the whole output range.
- The v5.4.0 single-sample readings (session `20261123_123916`) put slopes of −0.022 … +0.017 V/A into NVS; v5.4.1 discards those at boot.

> 14:06:51 (session `20261123_140319`): J6.7 and J6.8 both left their range — this was the planned divider rework (one resistor was in the wrong hole on **both** dividers; fixed 23 Nov). The magnet zero measured after the fix (1.2668 V) equals the drive zero above, so the divider ratio used for this calibration stands.

## VFD current sensor (ACS712) — v5.2.2

The module (datasheet: `Current Sensor Datasheet/ACS712.PDF`) has **VCC, OUT, GND** on the logic side and two screw terminals (**IP+ / IP−**) that the measured current flows through.

| ACS712 pin | Goes to | Why |
|---|---|---|
| **VCC** | **J9.1 (+5 V)** | The ACS712 needs 4.5–5.5 V; J6 only has 3.3 V. It draws about 10 mA |
| **GND** | **J6.4 (GNDREF)** | EEII 1's analog ground return next to J6.7 |
| **OUT** | **10 kΩ → J6.7 (AN2)**, plus **20 kΩ from J6.7 to J6.4** | Divider × 2/3: the ACS712 output swings 0.5–4.5 V around 2.5 V, the ADS1220 input must stay ≤ 3.3 V. Optional 100 nF from J6.7 to J6.4 to smooth noise |
| IP+ / IP− | in series with the current to measure (VFD DC bus or a phase lead — EEII 1) | Isolated from the logic side (2.1 kV) |

**Numbers (at J6.7, after the 2/3 divider):**

| Quantity | Calculation | Value |
|---|---|---|
| 0 A | 5 V / 2 = 2.50 V × 2/3 | **1.667 V** (`cur_zero_v`) |
| ACS712-05B | 185 mV/A × 2/3 | 0.1233 V/A — saturates at 5 A, so the 10 A trip can never fire |
| ACS712-20A | 100 mV/A × 2/3 | 0.0667 V/A; 10 A → 2.33 V |
| **ACS712-30A (fitted, 20 Nov)** | 66 mV/A × 2/3 | **0.0440 V/A** (`cur_v_per_a`); 10 A → 2.11 V |
| Highest possible input | 4.5 V × 2/3 | 3.0 V (< 3.3 V, safe) |

The fitted module is the **30A** type (confirmed 20 Nov). VCC must be 5 V: the datasheet's operating range is 4.5–5.5 V; at 3.3 V the part is outside its specification (offset and sensitivity are not guaranteed). Calibrate (below) to refine the 0.0440 V/A.

- A reading outside 0.30–3.20 V (unplugged / unpowered) shows 0 A, prints `RIG,DRIVE,SENSOR,…` and does **not** trip the drive.
- Auto-zero follows slow drift only while the drive has been off for 2 s and the reading is within 0.15 A of the zero.

### Quick test with a 9 V battery (no drive needed)

1. Wire VCC / GND / OUT as above. Flash v5.2.2. Start the dashboard **with `--rig-port COM12`** (the calibration tools need the crane console). Boot log: `RIG,DRIVE,SENSOR,J6.7 reads 1.6xx V - VFD current sensor present`.
2. No current flowing → **Zero** under *Hoist drive current* (= `DRIVE IZERO`). The line under the reading shows about 1.667 V → 0.00 A.
3. Loop: **9 V battery + → multimeter (10 A range) → IP+ → IP− → load → battery −**. Load: about 22 Ω, ≥ 5 W (≈ 0.4 A, 3.7 W), or a 12 V car bulb. Never the battery straight across IP+/IP− — that is a short circuit.
4. The dashboard *Hoist drive current* shows the current (0.1 A steps, every 0.5 s). Expected for 0.41 A on the 30A type: 0.41 × 0.0440 = 18 mV above the zero (noise ≈ 7 mV p-p × 2/3 ≈ 5 mV, so the reading may flicker by 0.1 A).
5. Type the meter reading into **known A** → **Calibrate** (= `DRIVE ICAL <A>`). Both values are saved in the crane (NVS) and survive a reboot; `DRIVE ICLEAR` goes back to `main.c`.
6. Reversed battery: the reading is the same (the firmware uses the magnitude).

## How the dashboard drives it (no dashboard change needed)

The hoist slider sends `hoist_cmd` −100…+100 % (+ = up) at 20 Hz.

1. **Start:** `|cmd| ≥ 2 %` → DRV_EN HIGH and SPWM at 5 Hz. After 50 ms the brake releases → RUN.
2. **Run:** frequency ramps at 25 Hz/s to `|cmd| × 50 Hz`. Amplitude follows V/f: m = 0.70 × f / 50, minimum 0.15.
3. **Stop** (cmd 0): ramp down to 5 Hz → brake clamps → 50 ms → SPWM idle, DRV_EN LOW.
4. **Reverse** (EEII 1: stop first): full stop as above, at rest ≥ 500 ms, then restart with B and C swapped.
5. **Lost link** (no frame for 500 ms) or **Soft stop**: the same stop, but ramping at 100 Hz/s.
6. **Hold brake** flag → treated as hoist 0.
7. **Overload** (> 20 kg) → UP blocked, DOWN still allowed.
8. **DRV_FAULT input:** everything off at once (SPWM idle, DRV_EN LOW, brake clamped). The fault latches until the dashboard **Reset** button (Table 33 b1) or `DRIVE RESET`. After a reset the hoist must go back to 0 before it will start again.

**Telemetry back to the dashboard:**
- `hoist_vel` / `hoist_pos`: estimated from the drive frequency: 67 mm/s × f / 50 Hz (v5.2.4). 0 = hook on the ground (Zero Position); may go below 0 when more rope is let out. Check once: 10 s at 100 % → rope travel ≈ 670 mm.
- `system_health`: b4 VFD enabled = drive running (no pin from v5.2.4); b3 brake clamped.
- `fault_flags`: b6 (b0 VFD overcurrent once J6.7 is read).

## Console test commands (COM12) — for measuring one phase at a time

These work without the radio. While a test mode is on, dashboard hoist commands are ignored; `DRIVE STOP` hands control back.

| Command | Output |
|---|---|
| `DRIVE` | status line |
| `DRIVE SQUARE` | **the "yellow" signal**: 10 kHz, 50 % at the MCU pin, all three phases |
| `DRIVE SQUARE A` / `B` / `C` | the same on one phase only (the others held idle) |
| `DRIVE SQUARE B 30` | phase B, 30 % at the pin (the IR2104 IN sees 70 %) |
| `DRIVE SINE 20 UP` | 3-phase SPWM at 20 Hz (V/f amplitude), order A-B-C |
| `DRIVE SINE 20 DOWN` | same, A-C-B (from rest only: `DRIVE STOP` first) |
| `DRIVE EN 1` / `DRIVE EN 0` | DRV_EN J3.4 by hand (test mode only; does nothing from v5.2.4 — no pin) |
| `DRIVE BRAKE RELEASE` / `CLAMP` | brake J4.8 by hand (test mode only) |
| `DRIVE STOP` | all idle, DRV_EN LOW, brake clamped, dashboard control back |
| `DRIVE RESET` | clear latched faults |

**Suggested bench order (HV off, scope on one phase at a time):**
1. `DRIVE SQUARE A` → 10.00 kHz, 50 %, 0/3.3 V on J7.8. Compare it with the signal-generator trace. Repeat for B and C.
2. `DRIVE SQUARE A 15`, then `DRIVE SQUARE A 85` → check that the opto output still makes a full pulse at both ends. This sets `duty_min` / `duty_max`.
3. `DRIVE SINE 5 UP`, then `DRIVE SINE 50 UP` → filtered (or averaged) duty traces a sine. Check two channels 120° apart.
4. `DRIVE STOP`, `DRIVE SINE 50 DOWN` → B and C swapped.
5. `DRIVE STOP` → from the dashboard, hoist up and down → watch `RIG,DRIVE,STATE,…` lines plus J3.4 and J4.8.

## Numbers

| Quantity | Calculation | Value |
|---|---|---|
| Carrier period | 1 / 10 kHz | 100 µs |
| Timer ticks per period | 40 MHz / 10 kHz | 4000 (25 ns resolution) |
| Samples per sine cycle at 50 Hz | 10 000 / 50 | 200 |
| Phase step at 50 Hz | 50 / 10 000 × 2³² | 21 474 836 |
| Duty swing at 50 Hz | 0.5 ± 0.70 × 0.5 | 15 % … 85 % (= the clamps, so the sine is never clipped) |
| Shortest pulse at the IR2104 IN | 15 % × 100 µs | 15 µs |
| Normal stop from 50 Hz | (50 − 5) / 25 + 0.05 | 1.85 s |
| Lost-link stop from 50 Hz | 0.5 s detection + (50 − 5) / 100 + 0.05 | ≈ 1.0 s |
| ISR load | 10 000 interrupts/s × ~3 compare writes | half the starter's 20 kHz |

## What changed outside this folder (all marked `DRIVE`)

- `main.c`: `start_drive_electronics()` (all assumptions), `mcp_shared_init()`, and the drive starts straight after the MCP23017 is probed.
- `rf_link.c`: CE writes through `mcp_shared`; every MOVE frame → `drive_on_move()`; `DRIVE` console command; `RIG,DRIVE,…` line in every heartbeat.
- `rig_telemetry.c/.h`: hoist fields follow the real drive; `rig_tlm_overloaded()` exported.
- `rig_config.h`: v4.5.0, `RIG_ENABLE_DRIVE 1` (the starter `RIG_ENABLE_SPWM` stays 0; enabling both is a compile error).
- `CMakeLists.txt`: the three sources plus the include folder.

## Verified here / still to verify on the board

- **Checked:**
  - Every new and changed file passes a host C syntax and type check against the ESP-IDF v6.1 MCPWM / GPIO / I2C signatures (`-Wall -Wextra`, clean).
  - A host simulation of `drive_spwm.c` + `drive_control.c` with a fake clock and peripherals confirmed: start/stop/brake timing, the 25 and 100 Hz/s ramps, the 500 ms reverse dwell, lost-link stop, fault latch and reset, overload, the test commands, the 15–85 % clamps, and phase order (UP A-B-C, DOWN A-C-B).
- **Not done:**
  - No real `idf.py build`: the Xtensa toolchain couldn't be downloaded in the cloud workspace. The first build on the PC is the compile check.
  - Nothing measured on hardware yet.

## v5.5.7 (30 Nov 2026, firmware freeze)

* Hoist overcurrent trip **2.1 A RMS** for 1000 ms (main.c `oc_trip_a`; was 1.8 A in v5.5.3, 1.5 A in v5.5.1).
  `DRIVE ITRIP <A> [ms]` still changes it until reboot.
* Session 20261130_141247 (16 trips): every trip was at a start with 2.0-3.0 A for 1-2 s (start surge), mostly with
  no load on the hook; 13 of the 17 episodes stayed above 2.1 A for >= 1 s, so 2.1 A alone will not stop every
  start trip. If they persist: `DRIVE ITRIP 2.1 2000` (ride through a 2 s start) and check the brake releases
  before the drive ramps.

## v5.5.8 (1 Dec 2026, FINAL - demonstration freeze, 2 Dec)

* Hoist (drive electronics) overcurrent trip **3.0 A RMS held for more than 1 s** (main.c `oc_trip_a = 3.0f`,
  `oc_trip_ms = 1000`) -> fault b0: drive off, brake clamped, latched until Reset. Was 2.1 A in v5.5.7.
  The 30 Nov start surges (2-3 A for 1-2 s, session 20261130_141247) stay below the trip; 3 A is the level agreed on 23 Nov.
* At 3 A the J6.7 signal peaks at 1.268 + 3.0 x 0.04965 x 1.414 = **1.48 V**, inside the 2.048 V ADC limit (FR9 / IR2).
* `DRIVE ITRIP <A> [ms]` still changes the level until reboot; the frozen default is 3.0 A / 1000 ms.
* v5.5.7's `3f` literal (a C syntax error left in the working copy) corrected to `3.0f`.
