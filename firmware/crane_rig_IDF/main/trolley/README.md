# Trolley firmware (MCTR 1 lateral movement, ICD IF1.0) — crane MCU v5.5.1 (first added v4.6.0)

Added 17 Nov 2026. Everything new lives in this folder. All assumed values are in **one place**: `main.c` → `start_trolley()`, each marked **CONFIRMED** or **ASSUMED**.

**Pins come only from `Increment 4/Documentation/Wiring/MCU_Wiring_Diagram_and_Header_Pin_Allocation (1).docx`** (the final pinout for every package; Rev C, Section 6 = trolley wiring).

| File | What it does |
|---|---|
| `trolley_io.c/.h` | Hardware: ENA PWM on J7.9 (LEDC, 5 kHz, 10-bit), IN1–IN4 on J4.4–J4.7 in one MCP23017 write, encoder on J7.12 (PCNT, rising edges) |
| `trolley_control.c/.h` | 100 Hz task: dashboard `trolley_cmd` → direction + duty, encoder position and speed, 20 m rail limits with a slow-down zone, lost link / soft stop, encoder check, `TROLLEY …` console commands |

It uses `drive_electronics/mcp_shared.c` (one owner for the MCP23017), so the radio CE, DRV_EN, the brake and IN1–IN4 never overwrite each other.

## v5.5.1 (27 Nov 2026, after the first rail run): the trolley brakes

**Why:** on the rail the HW-095 only ever drove or free-wheeled. With ENA at 0 % the motors coast, so after a key release the trolley ran on 150–370 mm (1.3–2.8 s), and after an E-stop at 0.39 m/s it coasted 319 mm and stopped only after 1.85–2.18 s (limit 1.5 s). A falling set-point (stop, shaped speed reduction) could never be followed faster than the natural coast (≈ 0.2 m/s²). Requirement from Adriaan: stop within **50–100 mm** of where the key is released.

**How:** the L298N on the HW-095 brakes a motor when **IN1 = IN2 = HIGH** with ENA high (“fast motor stop”); a PWM on ENA / ENB sets how hard. IN1/IN2 are shared by both sides (IN3/IN4 jumpered), so both sides drive or brake together.

| Where | v5.5.0 | v5.5.1 |
|---|---|---|
| Speed loop slowing down (any state) | ENA lowered, motor coasts | **two-quadrant**: brake when the average side speed is > v_ref + 25 mm/s while the set-point is coming down (75 mm/s at cruise, so the ±40 mm/s cruise wobble never brakes); drive again below v_ref + 5 mm/s. Brake duty per side = 1 % per mm/s over its set-point |
| Key released (manual) | ZVD-shaped tail + 1 m/s² ramp, then coast | **precise stop**: shaper bypassed, set-point ramps down at **1.2 m/s²** with braking (≈ 70 mm from 400 mm/s) |
| Set-point reaches 0 (any stop) | coast | **full brake** until both encoders are still for 150 ms (max 1.5 s), then coast |
| E-stop | ENA 0 %, coast | **full brake** until still, then coast; latched as before |
| Skew / encoder trip | coast | full brake (time-limited 1.5 s), then coast |
| Lost link / soft stop / rail limit | 2.5 m/s² ramp, then coast | same ramp, **now followed** with braking, then full brake |
| Auto (mode flag b2) | shaped | unchanged: shaped (period-matched ramps), braking follows the shaped deceleration |

The encoder-silent / no-count checks are off while braking (one side may stop a few counts earlier). No reversal during the final brake.

**Host simulation** (motor model fitted to the 26–27 Nov data, coast 0.21 m/s²): v5.5.0 release 395 mm / 1.9 s, E-stop 385 mm / 1.9 s (rail: 319 mm / 1.85 s). v5.5.1 with braking time constant 0.15 / 0.4 / 1.0 s: release **83 / 124 / 196 mm**, E-stop **51 / 105 / 180 mm** in 0.39 / 0.70 / 1.07 s. How hard the motors brake is unknown until the rail test.

**Settings** (`main.c` → `start_trolley()`): `brake_enable`, `brake_kp`, `brake_max_pct`, `brake_band_in_mm_s`, `brake_band_out_mm_s`, `brake_still_ms`, `brake_max_ms`, `precise_stop`, `release_decel_mm_s2`.

**Console (until reboot):** `TROLLEY STOPDECEL <mm/s²>` (stop distance ≈ v²/2a), `TROLLEY PRECISE <0|1>`, `TROLLEY BRAKING <0|1>`. `TROLLEY` status shows `braking` / `full_brake`; each final brake logs `RIG,TROLLEY,BRAKE,stopped after … ms at … mm - coast`.

**Trade-off:** a precise manual stop is not sway-shaped. From 0.4 m/s at 1.2 m/s² the hook will swing more than after a shaped stop; Auto stays shaped. `TROLLEY PRECISE 0` brings the shaped stop back (with braking it now follows the shaped ramp, ≈ 0.1 m + v·T/2).

**Test Mon 30 Nov (before the freeze):** wheels free on the bench: `TROLLEY BRAKING 1`, dashboard → at full speed, release → stops, log line; E-stop → stops. On the rail: 5 releases and 5 E-stops at full speed, stop distance from session_report (Stops / Trolley runs); target 50–100 mm and ≤ 1.5 s; tune `TROLLEY STOPDECEL`.

**Also in v5.5.1:** the crane radio starts at **PA MAX** (`RIG_DEFAULT_PA 3`, rig_config.h) and the dashboard defaults to `--pa MAX` (server.py), so full power no longer needs `--rig-port`.

## v5.4.0 (22 Nov 2026, final): anti-sway in front of the speed loop

Every `trolley_cmd` (dashboard or Auto) now passes `antisway_step()` (`../antisway/`) every 10 ms before it becomes the speed target: **0.70 m/s² acceleration limit → ZVD input shaper** (impulses ¼, ½, ¼ at 0, T/2, T; T from the hook height). The speed loop's own `accel_mm_s2` (1 m/s²) is therefore never the active limit in normal driving.

- **Bypassed (history cleared, fast stop at once):** E-stop, lost link (500 ms), soft stop, skew / encoder trip, rail limit, console test modes.
- **Approach cap:** heading for an armed rail limit, the *input* is capped to the slow-zone speed (30 %) once the distance is below `slow_zone_mm + v²/2a + v·T + 50 mm`, so the shaped command is already slow when the slow zone starts (no abrupt, sway-exciting cap).
- **Pendulum model:** the signed speed set-point drives a pendulum model each tick → estimated sway angle in Table 34 byte 24 (no sensor).


## v5.2.0 (20 Nov 2026): an encoder on both motors + closed-loop speed control

**Why:** MCTR 1 found that the two trolley motors do not run at the same speed at the same PWM, so one side of the trolley pulls ahead and the trolley twists ("skews") on the rail. Fix: each motor gets its own PWM and its own encoder, and the firmware runs a speed loop per side and keeps the two positions together.

### New pins (wiring document Rev C, both were "Free")

| Header | Signal | MCU | Dir | Behaviour |
|---|---|---|---|---|
| J7.4 (silkscreen IO5) | LAT_PWM_ENB | GPIO42 | out | 5 kHz PWM to HW-095 **ENB** (same LEDC timer as ENA, channel 2). 0 % at boot |
| J7.11 (IO_C) | ENC_B | GPIO4 | in | motor B encoder, one channel, rising edges (second PCNT unit). **≤ 3.3 V**, same divider as J7.12 |

- Side A = ENA (J7.9) + encoder J7.12. Side B = ENB (J7.4) + encoder J7.11.
- IN3/IN4: **MCTR 1 jumpers them to IN1/IN2 on the HW-095** (20 Nov), so both sides always turn the same way and **J4.6/J4.7 are not connected**. The firmware still copies IN1/IN2 onto J4.6/J4.7 (harmless). **ENB must not be jumpered to ENA any more**: it needs its own wire from J7.4, and the ENA/ENB jumper caps come off.
- **Encoder supply (MCTR 1, 20 Nov):** both encoders run from the HW-095 on-board 5 V regulator, so **J4.2 (+5 V) is not connected** (two 5 V supplies must not be joined). That regulator only works with the 5V-EN jumper fitted and a motor supply ≤ 12 V. The encoder outputs are then 5 V → a 10 kΩ / 20 kΩ divider on each (3.33 V).
- **Wires MCU ↔ trolley (7):** J7.9 ENA, J7.4 ENB, J4.4 IN1, J4.5 IN2, J7.12 ENC_A, J7.11 ENC_B, J4.1 GND (MCU GND to driver logic GND; MCTR 1 joins his PSU GND to it). JST breakout pinout: to come from MCTR 1.
- `pwm_gpio_b = -1` or `enc_gpio_b = -1` in `main.c` → the old single-sided open-loop behaviour (ENB jumpered to ENA).

### The control law (every 10 ms, speeds measured over 50 ms windows)

```
v_ref   ramps to |trolley_cmd| % x v_max  (1 m/s = 100 %)  at 1 m/s2 (stop: 2.5 m/s2)
skew    = dir x (pos_A - pos_B)                 positive = side A ahead
ref_A   = v_ref - K_sync x skew                 ref_B = v_ref + K_sync x skew
duty_X  = ref_X / v_full_X x 100   (feed-forward)
        + Kp x (ref_X - v_X)       (proportional)
        + I_X                      (integral, += Ki x error x 0.05 s, frozen while the duty is at 0 or 100 %)
```

- **Feed-forward** puts each motor near the right duty at once; the **PI loop** removes the difference between the motors; the **sync term** pulls the positions back together (10 mm skew → the leading side 20 mm/s slower and the lagging side 20 mm/s faster).
- **Ramp hold-back:** while accelerating, `v_ref` may lead the slower side by at most 100 mm/s, so a lagging motor holds the ramp back.
- **Weaker motor sets the top speed:** if one side is at 100 % duty and still > 30 mm/s short for 0.3 s, `v_ref` is capped at that side's speed for the rest of the run, with a one-time `RIG,TROLLEY,WARN,…` line. Then lower `v_max_mm_s`.
- Dashboard position / speed = average of the two sides.

### OPEN: bends in the rail (MCTR 1, 20 Nov)

MCTR 1: "50 mm is too small, because it still has to go around the bends." On a bend the outer wheel travels further than the inner one:

```
difference = bend angle (rad) x track width       e.g. 90 deg, 200 mm: 1.571 x 200 = 314 mm
```

So (a) the 50 mm skew limit would trip on the first bend, and (b) the position sync (`k_sync`) would force both sides to the same distance and make the wheels scrub through the bend. MCTR 1 measures on 21 Nov. Needed: track width between the driven wheels, angle of each bend, and where each bend is (distance from the "−" end). Then one of:

1. **Speed matching only:** `k_sync = 0`, trip on a speed difference instead of a distance difference (simplest).
2. **Bend map:** the firmware knows where the bends are (from the position) and allows the expected difference there (keeps the sync on straight parts).

**Until then, to drive through a bend:** in `main.c` set `k_sync = 0.0f` and `skew_limit_mm = 1000`; `TROLLEY` shows `skew_mm` live, so the difference after each bend can be read off.

### Trips (fault b5, latched, both sides coast at once)

| Trip | Condition | Typical cause |
|---|---|---|
| Skew | \|pos_A − pos_B\| > 50 mm while the loop is running (**too small for the bends — open, see above**) | wheel blocked, motor or driver channel dead, trolley jammed |
| One side silent | one encoder no counts for 0.5 s while the other counts | encoder B / A unplugged or broken |
| Both silent | driving ≥ 20 % for 1 s, no counts on either side | both encoders or the encoder supply missing |

- After a trip: check the trolley, square it on the rail if needed, then **Reset** on the dashboard (or `TROLLEY RESET`). Reset re-zeros the skew reference (the current difference becomes 0).
- The skew check is off during open-loop console tests (`TROLLEY PWM`, `TROLLEY RUN`); `TROLLEY STOP` after such a test re-zeros the skew reference and prints the difference that built up.

### New / changed console commands

| Command | Output |
|---|---|
| `TROLLEY SPEED 500 FWD` | **closed loop** at 500 mm/s, "+" (REV for "−"). Skew trips active |
| `TROLLEY PWM 40 30` | ENA 40 %, ENB 30 % (one number = both). IN unchanged |
| `TROLLEY RUN 100 FWD` | **open loop**, both sides 100 % → use this to measure `v_full_a / v_full_b` |
| `TROLLEY` | extra line `RIG,TROLLEY,SIDES,mode=…,v_ref=…,vel_a=…,vel_b=…,duty_a=…,duty_b=…,skew_mm=…,counts_b=…,enc_b=…,trip=…` |

### Tuning on Wednesday (wheels lifted first, then on the rail)

0. Wire the 7 wires above; HW-095 ENA/ENB caps off, IN3→IN1 / IN4→IN2 jumpers on, 5V-EN jumper on (motor supply ≤ 12 V). Measure J7.11 and J7.12 ≤ 3.3 V with the encoder output high.
1. `TROLLEY PWM 50` → scope J7.9 **and** J7.4: both 5 kHz, 50 %. `TROLLEY PWM 40 30` → 40 % / 30 %.
2. Turn each wheel by hand: `TROLLEY` → `counts` rises for side A, `counts_b` for side B (≈ 1050 per turn). If they are swapped, swap the encoder wires (or the pin numbers in `main.c`).
3. Wheels lifted, `TROLLEY RUN 100 FWD` for 2 s, read `vel_a` / `vel_b`, `TROLLEY STOP`. Write them into `v_full_a_mm_s` / `v_full_b_mm_s`. If the slower one is under 1000 mm/s, set `v_max_mm_s` about 50 mm/s below it.
4. On the rail: `TROLLEY SPEED 300 FWD`, then 600, then 1000 — `skew_mm` should stay within ±20 mm. `TROLLEY STOP` between runs.
5. If the speeds oscillate: halve `kp`. If a side stays below `v_ref` for a long time: raise `ki`. If the skew is slow to come back: raise `k_sync` (3–4).
6. Then drive from the dashboard.

### Numbers (v5.2)

| Quantity | Calculation | Value |
|---|---|---|
| Wheel circumference | π × 60 mm | 188.5 mm |
| 1 m/s in wheel speed | 1000 / 188.5 × 60 | 5.31 turns/s = 318 rpm |
| 1 m/s in encoder counts | 1000 / 0.1795 | ≈ 5570 counts/s per side |
| Counts in one 50 ms speed window at 1 m/s | 5570 × 0.05 | ≈ 279 → speed resolution 0.1795 / 0.05 = 3.6 mm/s |
| Counts in one window at the 2 % deadband (20 mm/s) | 111 × 0.05 | ≈ 5.6 |
| Sync correction at 10 mm skew | 2.0 × 10 | ± 20 mm/s per side (2 % of 1 m/s) |
| Skew limit | ASSUMED, to confirm with MCTR 1 | 50 mm = 279 counts difference |
| Normal stop from 1 m/s | 1² / (2 × 1.0) | 0.5 m |
| Lost-link stop from 0.8 m/s | 0.5 s at speed + coast | ≈ 0.7 m (simulated) |

### Host simulation results (two motors: A 11.5 / B 10.2 mm/s per % duty, 0.15 s lag, frame coupling)

| Scenario | Open loop (v5.1) | Speed control (v5.2) |
|---|---|---|
| Dashboard 100 % for 5 s | sides 1121 / 1035 mm/s, skew **182 mm** after 3 s and growing | both 1000 mm/s, skew peak 23 mm, then < 1 mm |
| Motor B loses 15 % (friction) at 60 % | — | skew 13 mm, back to 2 mm in 2 s |
| Motor B weak (900 mm/s at 100 %) | — | WARN, both sides 911 mm/s, skew peak 47 mm, settles to ~33 mm then falls |
| Encoder B unplugged | — | trip in < 0.1 s, fault b5 |
| Wheel B blocked | — | trip in < 0.3 s, fault b5 |
| `TROLLEY SPEED 500 REV` | — | 506 / 507 mm/s, skew < 1 mm |

### Limitations (to know on the day)

- **Bends:** see the OPEN section above — the skew limit and the sync are for a straight rail until MCTR 1's measurements are in.
- **Wheel slip is invisible:** the encoders are on the motors/wheels, so a wheel spinning on the rail looks like movement. Position can drift; re-zero at the "−" end when needed.
- **The weak-motor case runs close to the 50 mm limit** (47 mm peak in the simulation). Measuring `v_full` and setting `v_max` below the slower side removes this.
- **Lost-link stopping distance** is ≈ 0.7 m from 0.8 m/s (0.5 s link timeout at full speed, then coasting). Keep the 0.2 m rail margin in mind; the slow zone (0.3 m/s in the last 1 m) limits this near the ends.

## Pins (wiring document, MCTR 1) — v4.6 single-sided set (side A)

| Header | Signal | MCU | Dir | Behaviour |
|---|---|---|---|---|
| J7.9 (IO_A) | LAT_PWM_ENA | GPIO18 | out | 5 kHz PWM, duty = \|trolley_cmd\| %. 0 % at boot |
| J4.4 | MOT_IN1 | MCP GPB1 | out | HIGH on "+" (FWD) |
| J4.5 | MOT_IN2 | MCP GPB2 | out | HIGH on "−" (REV) |
| J4.6 / J4.7 | MOT_IN3 / IN4 | MCP GPB3 / GPB4 | out | copies of IN1 / IN2. **v5.2: not connected** (IN3/IN4 jumpered on the HW-095) |
| J7.12 (IO_D) | ENC_A | GPIO21 | in | rising edges counted by the PCNT; must arrive at ≤ 3.3 V |
| J4.2 / J4.1 | +5 V / GND | — | power | **v5.2: J4.2 not connected** (encoders on the HW-095 5 V); J4.1 GND to the driver logic GND |

At boot and whenever the trolley is stopped: ENA 0 %, IN1–IN4 LOW (L298N: EN low = free running).

## How the dashboard drives it (no dashboard change needed)

The trolley slider sends `trolley_cmd` −100 … +100 % at 20 Hz.

1. **Start:** |cmd| ≥ 2 % → IN1/IN2 set for the direction, ENA duty ramps at 100 %/s to |cmd| %.
2. **Stop** (cmd 0): duty ramps to 0, then IN1–IN4 LOW (coast).
3. **Reverse:** stop first, then wait until the encoder shows standstill (no counts for 100 ms, at least 300 ms after the stop, at most 3 s), then the other way. Counts that arrive while coasting keep the old direction's sign, so the position stays right.
4. **Lost link** (500 ms) / **Soft stop** / **rail limit**: the same stop, ramping at 250 %/s.
5. **Rail limits** (20 m rail, 0.2 m margin), armed after **Zero Position**:
   - Put the trolley at the end a **"−"** command drives it to, then press the dashboard's Zero Position button (Table 33 b3) or type `TROLLEY ZERO`.
   - **Armed:** no "+" beyond 19.8 m, no "−" below 0.2 m, and at most **30 % duty in the last 1 m** before either limit. Table 34 fault **b3** shows while a limit is stopping the trolley.
   - Which end is "+" does not matter, as long as you zero at the "−" end.
6. **Encoder check:** driving at ≥ 20 % for 1 s with no counts → Table 34 fault **b5** (indication only; motion is not stopped). It clears when counts return, or with Reset.

**Telemetry:** `trolley_pos` / `trolley_vel` in Table 34 come from the encoder, in both MODEL and ZERO telemetry modes.

## Console test commands (COM12, inside the serial monitor)

These work without the radio. While a test is running, dashboard trolley commands are ignored; `TROLLEY STOP` hands control back.

| Command | Output |
|---|---|
| `TROLLEY` | status: state, duty, IN state, position, speed, raw counts, limits, faults |
| `TROLLEY PWM` | J7.9 at 5 kHz, **50 %**, IN unchanged (LOW/LOW: the motor is **not driven**) — pure signal check |
| `TROLLEY PWM 25` | the same at 25 % |
| `TROLLEY RUN 30 FWD` | IN1 HIGH / IN2 LOW and 30 % → the motor turns ("+") |
| `TROLLEY RUN 30 REV` | IN1 LOW / IN2 HIGH ("−"). Changing direction needs `TROLLEY STOP` first |
| `TROLLEY IN FWD` / `REV` / `COAST` / `BRAKE` | IN1–IN4 only (for checking J4.4–J4.7 with a meter). BRAKE = both HIGH |
| `TROLLEY ZERO` | position = 0 mm, arms the rail limits |
| `TROLLEY LIMITS 0` / `1` | rail limits off / on |
| `TROLLEY RESET` | clear the encoder / rail-limit indications |
| `TROLLEY STOP` | ENA 0 %, IN1–IN4 LOW, dashboard control back |

**Suggested bench order (motor supply off first):**
1. `TROLLEY PWM` → scope J7.9: 5.00 kHz, 50 %, 0 / 3.3 V. Then `TROLLEY PWM 10` and `TROLLEY PWM 90`.
2. `TROLLEY IN FWD` → meter J4.4 = 3.3 V, J4.5 = 0 V (J4.6 / J4.7 the same). `TROLLEY IN REV` → swapped. `TROLLEY STOP`.
3. **Before connecting ENC_A:** measure the encoder output (this is the open MCTR 1 question). It must be ≤ 3.3 V at J7.12.
4. Motor supply on, wheels off the rail: `TROLLEY RUN 20 FWD` → wheels turn, `TROLLEY` shows counts rising. Turn the wheel 10 times by hand with `TROLLEY STOP` active → counts ≈ 10 500.
5. `TROLLEY STOP`, then drive from the dashboard.

## Numbers

| Quantity | Calculation | Value |
|---|---|---|
| Distance per count | π × 60 mm / 1050 | 0.1795 mm |
| Counts over the 20 m rail | 20 000 / 0.1795 | ≈ 111 400 |
| Encoder rate at 1 m/s (SysRS PT1) | 1000 / 0.1795 | ≈ 5.6 kHz (PCNT limit is MHz; glitch filter 1 µs) |
| Counts per 10 ms poll at 1 m/s | 5 570 × 0.01 | ≈ 56 (wrap point 30 000, so a wrap can't be missed) |
| ENA resolution | 10 bit at 5 kHz | 0.1 % |
| Normal ramp 0 → 100 % | 100 / 100 %/s | 1.0 s |
| Lost-link stop from 100 % | 0.5 s detection + 100 / 250 %/s | ≈ 0.9 s |
| Slow-zone speed (if 100 % ≈ 1 m/s) | 30 % | ≈ 0.3 m/s over the last 1 m |

## What changed outside this folder (all marked `TROLLEY`)

- `main.c`: `start_trolley()` (all assumptions) is called after the drive. The drive's optional digital overcurrent input on J3.8 is now **off** (J3.8 is a spare pin in the wiring document).
- `rf_link.c`: every MOVE frame → `trolley_on_move()`; `TROLLEY` console command; `RIG,TROLLEY,…` in every heartbeat.
- `rig_telemetry.c`: trolley position / speed / faults come from the encoder.
- `rig_config.h`: v4.6.0, `RIG_ENABLE_TROLLEY 1`.
- `CMakeLists.txt`: the two sources, the include folder, `esp_driver_ledc` and `esp_driver_pcnt`.
- `drive_electronics/mcp_shared.c/.h`: `mcp_shared_write_mask()`, so IN1–IN4 change in one write.

## Verified here / still to verify on the board

- **Checked:**
  - Host C syntax and type check of every file against the ESP-IDF v6.1 LEDC / PCNT / GPIO signatures (`-Wall -Wextra`, clean).
  - Host simulation (fake LEDC / PCNT / MCP23017, simple trolley model) passed: pins and IN3/IN4 copy, ramps, stop, standstill-before-reverse, lost link, Zero Position + limits + slow zone (stops inside the margin from full speed), encoder fault and recovery, all console commands, position bookkeeping while braking.
  - The drive simulation was re-run after the shared changes and still passes.
- **Not done:**
  - The board build (`idf.py build`) and any measurement on hardware.
  - The encoder output type is still open with MCTR 1: measure it before connecting J7.12.

## v5.5.8 (1 Dec 2026, FINAL - demonstration freeze)

* **Open loop is the default** (main.c `.speed_ctrl = false`, since v5.5.5): the same duty on both sides, dashboard
  0-100 % mapped onto 40-100 % duty; braked stops (HW-095 fast stop) unchanged - 80-100 mm measured on 30 Nov.
* **Soft rail limits disabled** (main.c `.soft_limits = false`): they act on `trolley_pos`, which the encoders cannot
  give (30 Nov: 25.6 m on the 19.9 m rail and 29 false rail-limit faults; 1 Dec: no counts, suspected failed Hall
  sensor on side B). The operator stops the trolley by sight with the E-stop at hand.
* Auto mode is still in the firmware but needs `trolley_pos`; it is not used in the demonstration.
