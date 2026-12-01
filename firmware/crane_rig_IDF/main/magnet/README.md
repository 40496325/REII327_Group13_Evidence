# Magnet firmware (EEII 2 load attachment, ICD IF12.0) — crane MCU v4.7.0

## v5.4.3 (24 Nov 2026) — PWM only, dashboard ON / OFF fixed

- **MAG_LOGIC (J3.6) is not used any more** (EEII 2, 24 Nov). The magnet is switched by the PWM duty on J7.5 alone, **20 kHz from v5.5.1** (15 kHz before, EEII 2 27 Nov): **99 % = on (energised)**, **10 % = off (not attaching)**. Boot duty 10 %. `main.c`: `logic_used = false`; `MAGNET LOGIC` answers "not used". PINTEST magnet steps are now `MAGNET ON` (99 %) and `MAGNET STOP` (10 %) — 20 steps in total.
- Tested by EEII 2 from the monitor terminal on 24 Nov: `MAGNET ON` / `MAGNET OFF` engage and release correctly.
- **Dashboard ON / OFF did nothing (24 Nov)** — telemetry of sessions `20261124_114141` and `_114446`: the dashboard sent magnet_state 1 five times, the crane kept magnet_status 0. Cause: any console `MAGNET ON / OFF / PWM` puts the module in *test* mode, and up to v5.4.2 test mode ignored every dashboard magnet command until `MAGNET STOP`. **Fix:** the next *change* of the dashboard's magnet switch ends the console test and the dashboard is in control again (`RIG,MAGNET,TEST,dashboard switched the magnet ON - console test ended`). `MAGNET STOP` still works too.
- After flashing: dashboard magnet ON → the crane prints `RIG,MAGNET,ENGAGE,PWM 99 %` and the magnet status turns 1 (holding) or 2 (on, low current); OFF → `RIG,MAGNET,RELEASE,PWM 10 %`.

## v5.4.2 (23 Nov 2026) — magnet sensor zeroed and calibrated on the bench

**What was done (sessions `results/dashboard/20261123_141406` and `…_142038`):** divider fixed (10 kΩ series + 11 kΩ to ground, one resistor had been in the wrong hole), magnet released, **MAGNET ZERO = 1.2668 V** (saved; 1.2669 V again after restarting the dashboard). Then a bench supply drove a known current through the sensor with the magnet **off**, and 30 meter readings from 0.15 A to 3.11 A were entered under *Calibrate*.

**What the firmware did with it (v5.4.1):** every CAL was refused — `MAGNET,CAL,engage the magnet first (MAGNET ON)` — so only the zero was saved and the slope stayed at the unmeasured scaled default −0.0518 V/A. In addition, the auto-zero (magnet off for 2 s, reading within 0.026 V of the zero) followed the slowly rising bench current up to ~0.5 A, leaving a ~0.42 A offset on every later reading.

**Slope recovered from the telemetry:** the dashboard reading (telemetry `magnet_current_a`, 0.1 A steps) in the 3 s before each meter entry, fitted against the meter for the 22 points above 0.9 A (outside the auto-zero region): meter = 1.039 × reading + 0.42 A, residual σ 0.026 A, max 0.06 A → **sensitivity = −0.0518 / 1.039 = −0.0499 V/A (± 2 %)**. That is the same as the drive sensor (0.04965 V/A) — same part, same divider, same 5 V supply.

**v5.4.2 fixes:**
- `MAGNET CAL <A>` no longer needs MAGNET ON: any known current through the sensor (coil or bench supply). Needs > 5 mV from zero (≈ 0.1 A); refuses slopes outside 0.020–0.200 V/A.
- Auto-zero waits 30 s after a ZERO / CAL and only follows readings within 0.08 A of the present zero.
- `main.c`: zero 1.2668 V, −0.0499 V/A (TESTED). At boot the unmeasured −0.0518 V/A left in NVS is replaced by −0.0499 V/A; the stored zero is kept.
- Confirm with one `MAGNET CAL` at ~3 A (bench supply, magnet off is fine): it should save −0.049 … −0.051 V/A.

At the holding threshold: 7.5 A → 1.2668 − 7.5 × 0.0499 = 0.89 V at J6.8; 11.9 A → 0.67 V (inside 0.30–3.20 V).

| Time | Meter (A) | Dashboard reading (A, v5.4.1) | Used |
|---|---|---|---|
| 14:14:39 | 0.150 | 0.0 | auto-zero region |
| 14:14:46 | 0.253 | 0.1 | auto-zero region |
| 14:14:52 | 0.347 | 0.1 | auto-zero region |
| 14:15:03 | 0.440 | 0.0 | auto-zero region |
| 14:15:11 | 0.550 | 0.1 | auto-zero region |
| 14:15:17 | 0.670 | 0.2 | auto-zero region |
| 14:15:22 | 0.760 | 0.3 | auto-zero region |
| 14:15:26 | 0.820 | 0.4 | auto-zero region |
| 14:15:32 | 0.920 | 0.5 | fit |
| 14:15:40 | 1.160 | 0.7 | fit |
| 14:15:44 | 1.230 | 0.8 | fit |
| 14:15:50 | 1.360 | 0.9 | fit |
| 14:15:54 | 1.450 | 1.0 | fit |
| 14:16:05 | 1.530 | 1.1 | fit |
| 14:16:23 | 1.600 | 1.1 | fit |
| 14:16:29 | 1.690 | 1.2 | fit |
| 14:16:33 | 1.750 | 1.3 | fit |
| 14:16:39 | 1.870 | 1.4 | fit |
| 14:16:46 | 1.990 | 1.5 | fit |
| 14:17:19 | 2.100 | 1.6 | fit |
| 14:17:25 | 2.200 | 1.7 | fit |
| 14:17:29 | 2.350 | 1.8 | fit |
| 14:17:34 | 2.420 | 1.9 | fit |
| 14:17:39 | 2.560 | 2.1 | fit |
| 14:17:45 | 2.650 | 2.2 | fit |
| 14:17:50 | 2.730 | 2.2 | fit |
| 14:17:53 | 2.820 | 2.3 | fit |
| 14:17:58 | 2.920 | 2.4 | fit |
| 14:18:04 | 3.010 | 2.5 | fit |
| 14:18:09 | 3.110 | 2.6 | fit |

> **v5.4.1 (23 Nov 2026):** J6.8 now has the same divider as J6.7: **10 kΩ series + 11 kΩ to ground (× 11/21 = 0.5238)**. Defaults in `main.c`: zero **1.346 V** (2.57 × 0.5238), slope **−0.0518 V/A** (−0.0988 × 0.5238), auto-zero window 0.026 V. At 7.5 A the input is ≈ 0.96 V, at 11.9 A ≈ 0.73 V. A stored zero > 0.4 V from `main.c` (pre-divider) is discarded at boot — **redo MAGNET ZERO and MAGNET CAL**. The numbers below are at the sensor output (before the divider).

Added 18 Nov 2026. Everything new lives in this folder, plus a small shared-ADC hook in `loadcell.c`. All assumed values are in **one place**: `main.c` → `start_magnet()`, each marked **CONFIRMED** or **ASSUMED**.

**Pins come only from `MCU_Wiring_Diagram_and_Header_Pin_Allocation (1).docx`** (the final pinout).

> **Final pass (18 Nov evening).** EEII 2 confirmed: magnet supply **12 V**, **99 %** stays on 12 V, holding current **7.5 A**, coil resistance **≈ 1 Ω**, and the 5 V bench supply in the video was **current-limited** (so 2.53 A was the supply's limit, not what the coil would draw). Any further change is made only in `main.c` → `start_magnet()`.
>
> On 12 V: 12 × 0.99 / ~1.04 Ω (coil + switch + wiring) ≈ **11.4 A** (up to 11.9 A), ≈ **140 W** in the coils — about 1.5× the ICD 7.5 A. The firmware warns above 12 A (raised from 10 A on 30 Nov); see *Problems to expect* below.

| File | What it does |
|---|---|
| `magnet_control.c/.h` | MAG_PWM on J7.5 (LEDC timer 1, 20 kHz from v5.5.1, 10-bit), MAG_LOGIC on J3.6, engage / release sequence, coil current from J6.8, holding status and fault, `MAGNET …` console commands |
| `../loadcell.c` (hook, marked `MAGNET`) | `loadcell_set_aux()` / `loadcell_get_aux()`: the load-cell task shares the ADS1220 and reads AIN3 every 500 ms |

## Pins (wiring document, EEII 2)

| Header | Signal | MCU | Dir | Behaviour |
|---|---|---|---|---|
| J7.5 (silkscreen IO4) | MAG_PWM | **GPIO41** | out | 20 kHz (v5.5.1; was 15 kHz). ON 99 % (12 V supply), release 10 %, boot 0 % |
| J3.6 | MAG_LOGIC | MCP23017 GPA3 | out | enable: HIGH while engaged, LOW at boot and when released |
| J6.8 (AN3) / J6.9 | MAG_CURR_IN | ADS1220 AIN3 | in | current sensor output, 0–3.3 V (1 kΩ + 2.2 nF on board) |

**"IO4" is the breakout's silkscreen number, not GPIO4.** The board map gives J7.3–J7.8 = GPIO 1, 42, **41**, 40, 39, 38. GPIO4 is J7.11 (IO_C, the trolley's spare encoder pin).

## How the dashboard drives it (no dashboard change needed)

The magnet button sends `magnet_state` (Table 33 byte 6: 0 off, 1 on) at 20 Hz.

1. **ON:** MAG_LOGIC HIGH, then 5 ms later the PWM goes to 99 %.
2. **OFF:** the PWM goes to 10 % (EEII 2: disengages, 0.00 A measured), then MAG_LOGIC LOW.
3. **Boot:** PWM 0 %, MAG_LOGIC LOW, until the first command.
4. **Lost link / soft stop:** the magnet **keeps its state** (ICD safe hold — never drop the load). Only an explicit OFF releases it.
5. **Telemetry (Table 34):**
   - `magnet_current` = |I| × 10 (byte 14).
   - `magnet_status` (byte 15): 0 off, 1 holding, 2 fault.
   - Fault **b4** when the magnet is engaged but the current is still below the holding threshold 2 s later, or when the sensor reading is implausible. **The firmware never switches the magnet off because of a fault.**

## Current measurement

The ADS1220 is shared with the load cell. Every 500 ms the load-cell task:
1. switches to AIN3 against ground (gain 1, PGA bypassed, reference = AVDD);
2. takes two conversions, keeping the second;
3. restores the bridge setup;
4. throws away the next bridge sample.

```
V = code / 2^23 × AVDD                     (AVDD = 3.30 V, assumed)
I = (V − V_zero) / S                        S = −0.0988 V/A (from EEII 2's measurement)
```

**Calibration from EEII 2's bench test (18 Nov, video):**

| Reading | Duty | Coil current (supply meter) | Sensor |
|---|---|---|---|
| release | 10 % | 0.00 A | 2.57 V |
| engaged | 99 % | 2.53 A | 2.32 V |

S = (2.32 − 2.57) V / 2.53 A = **−0.0988 V/A**.

The output **falls** as current rises, so the sensor is fitted "backwards". That is why no divider is needed: at the full 7.5 A it reads 2.57 − 0.0988 × 7.5 ≈ **1.83 V**, well inside 0–3.3 V.

Note: the datasheet graph EEII 2 sent has a slope of about **+0.185 V/A** around 2.5 V (0.65 V at −10 A, 4.4 V at +10 A). The measured slope is about half that. Check it with `MAGNET CAL` (below).

- **Auto-zero:** while the magnet has been released for 2 s, `V_zero` slowly follows the sensor output (it starts at 2.57 V).
- **Plausibility:** readings outside 0.3–3.2 V (sensor unplugged or unpowered) are treated as a sensor fault, not as current. Without this, 0 V would read as about +26 A, i.e. "holding".

## Console test commands (COM12, inside the serial monitor)

These work without the radio. While a test is running, dashboard magnet commands are ignored. After `MAGNET STOP` the magnet follows the dashboard again straight away: if the dashboard still says ON, it re-engages.

| Command | Output |
|---|---|
| `MAGNET` | status: duty, J3.6 level, sensor V, zero V, current, holding status, faults |
| `MAGNET PWM` / `MAGNET PWM 30` | J7.5 at 20 kHz, 50 % (or 30 %). MAG_LOGIC unchanged — pure signal check |
| `MAGNET LOGIC 1` / `0` | J3.6 HIGH / LOW only |
| `MAGNET ON` / `MAGNET OFF` | the full engage / release sequence |
| `MAGNET ZERO` | take the present sensor voltage as 0 A (magnet released). v5.2.2: saved (NVS); dashboard *Magnet* → Zero |
| `MAGNET CAL 2.53` | while ON: sets the slope from the current flowing now (e.g. the supply's meter). v5.2.2: saved in the crane (NVS), survives a reboot; also on the dashboard (*Magnet* → known A → Calibrate) |
| `MAGNET CALCLEAR` | v5.2.2: forget the saved zero / slope, back to `main.c` |
| `MAGNET THRESHOLD 2` | holding threshold until reboot. The `main.c` default is 7.5 A; use about 2 A on the 5 V bench |
| `MAGNET IMAX [A]` | v5.5.1: over-current **warning** level while engaged, 1–30 A, until reboot (default 12 A; 10 A before 30 Nov). Alone it prints the level and the present current. Warning + `over_current` flag only: the firmware never releases the magnet on its own (D13) |
| `MAGNET RESET` | clear the fault |
| `MAGNET STOP` | release (10 %, J3.6 LOW), dashboard control back |

**Suggested bench order:**
1. Magnet supply off. `MAGNET PWM` → scope J7.5: 15.00 kHz, 50 %, 0 / 3.3 V. Then `MAGNET PWM 99` and `MAGNET PWM 10`.
2. `MAGNET LOGIC 1` → J3.6 = 3.3 V; `MAGNET LOGIC 0` → 0 V.
3. Sensor powered, magnet supply off: `MAGNET` → `sensor_v` about 2.5–2.6 V. Then `MAGNET ZERO`.
4. 12 V supply (rated ≥ 12 A), clamp meter on a coil lead: `MAGNET ON` → ≈ 11 A. `MAGNET CAL <clamp amps>` (or the dashboard's Calibrate); the value is saved in the crane. Status **holding** (1); `over_current=1` only above 12 A. Feel / measure the coil temperature over a few minutes. `MAGNET OFF`.
5. Released: `MAGNET` → `release_i_high` must be 0 and the plate must drop. If not, `release_duty_pct = 0.0f`.
6. `MAGNET STOP`, then the dashboard magnet button: holding (1) on, 0 off.
(On a current-limited bench supply use `MAGNET THRESHOLD 2`.)

## Warnings (console + `MAGNET` status flags; nothing is ever switched)

| Flag | When | Meaning / what to do |
|---|---|---|
| `release_i_high=1` | released ≥ 2 s and \|I\| > 0.5 A | the 10 % release duty still drives current (≈ 1.2 A on 12 V) — the plate may stay stuck. Set `release_duty_pct = 0.0f` |
| `over_current=1` | engaged and \|I\| > 12 A | above the ICD 7.5 A by a margin — check coil temperature and the 12 V supply's rating; ≈ 65 % duty gives ≈ 7.7 A |
| fault b4, status 2 | engaged, \|I\| < 7.5 A after 2 s, or sensor outside 0.3–3.2 V | not holding properly (weak / current-limited supply, broken coil, sensor clipping or unplugged) |

Auto-zero only follows drift smaller than 0.05 V (≈ 0.5 A), so a real current at the release duty is shown instead of being zeroed away.

## v5.5.1 (27 Nov): 20 kHz

EEII 2 asked for 20 kHz instead of 15 kHz (the ICD value). Only `pwm_hz` in `main.c` changed; duties stay 99 % on / 10 % off. At 99 % the switch is off for only 0.5 µs per period; if the gate driver cannot follow that, the magnet simply sees ~100 % (still on). Check on the scope Mon 30 Nov: `MAGNET PWM 50` → 50.0 µs period on J7.5.

## Numbers

| Quantity | Calculation | Value |
|---|---|---|
| PWM period | 1 / 20 kHz (v5.5.1) | 50.0 µs |
| ON pulse at 99 % / release pulse at 10 % | 0.99 × 50 / 0.10 × 50 | 49.5 µs (0.5 µs off) / 5.0 µs |
| PWM resolution | 10 bit at 20 kHz: 80 MHz / (20 kHz × 1024) = 3.9 ≥ 1 | 0.1 % (49 ns) |
| Sensor slope (bench) | (2.32 − 2.57) / 2.53 | −0.0988 V/A (≈ ACS712-20A, 100 mV/A) |
| Coil current on 12 V at 99 % | 12 × 0.99 / 1.04 Ω | ≈ 11.4 A (11.9 A at exactly 1 Ω) |
| Coil power on 12 V at 99 % | 11.4² × 1.0 | ≈ 130–140 W |
| Duty for the ICD 7.5 A on 12 V | 7.5 × 1.04 / 12 | ≈ 65 % |
| Coil current at 10 % release on 12 V | 12 × 0.10 / 1.04 | ≈ 1.15 A |
| Sensor at 7.5 A / 11.4 A | 2.57 − 0.0988 × I | 1.83 V / 1.44 V (inside 0–3.3 V) |
| Telemetry byte 14 at 11.4 A | 11.4 × 10 | 114 (max 255 = 25.5 A) |
| Current update rate | one reading per ~0.5 s | ≈ 2 /s |
| Load-cell rate with sharing | 20 SPS minus 3 conversions per 0.5 s | ≈ 12–14 /s (was 20) |

## Problems to expect from the bench test in the video

1. **The calibration point is only 2.53 A** because the bench supply was current-limited. The slope is extrapolated to 7.5–11.4 A. Fix: on the 12 V supply, `MAGNET ON`, read the true current with a clamp meter (or the 12 V supply's meter, if it is **not** limiting), `MAGNET CAL <amps>`.
2. **Which sensor is fitted?** −0.0988 V/A matches a **±20 A** ACS712-type (100 mV/A). The graph EEII 2 sent (≈ 185 mV/A) is the **±5 A** version. If the ±5 A part is fitted it clips near 5 A, and 11 A coils would read wrong (simulated: 11.4 A reads as 9.3 A with the bench slope — it still looks "holding"). Test: `MAGNET CAL` at full current. If the new slope differs from −0.0988 by more than ~10 %, the sensor is clipping or non-linear.
3. **"10 % disengages, 0.00 A" was measured on the current-limited 5 V supply.** On 12 V with ~1 Ω coils, 10 % is ≈ 1.2 V → ≈ 1.15 A of holding current. A light plate may not drop. Watch `release_i_high`; if it shows 1 or the load stays stuck, set `release_duty_pct = 0.0f`.
4. **Heat.** 99 % on 12 V with ~1 Ω is ≈ 11–12 A, ≈ 140 W — about 1.5× the ICD current and ~2.4× its power. Coil resistance rises ~0.4 %/°C, so the current drops slowly as it warms. Time how long the coil can stay on before it is too hot; if needed, lower `on_duty_pct` (≈ 65 % = ICD 7.5 A).
5. **12 V supply rating.** It must deliver ≈ 12 A continuously. A supply that current-limits below 7.5 A gives fault b4 (simulated with a 6 A limit) while the magnet is on.
6. **Turn-off spike.** Dropping ≈ 11 A in an inductive coil needs a freewheel diode across the coil on EEII 2's module. Ask EEII 2 to confirm it is fitted.
7. **The 2.7 V / 2.5 V readings** EEII 2 quoted earlier don't match 2.57 V / 2.32 V. Auto-zero handles a different zero; it does not fix a different slope — `MAGNET CAL` does.
8. **Sensor zero 2.57 V instead of the nominal 2.50 V.** A ratiometric 5 V sensor shows this if its supply is ≈ 5.14 V. If the sensor's 5 V supply on the crane differs from the bench, the zero moves (auto-zero handles it) and the slope changes by the same ratio (re-check with `MAGNET CAL`).

## What changed outside this folder (all marked `MAGNET`)

- `main.c`: `start_magnet()` (all assumptions), called after the trolley.
- `loadcell.c/.h`: shared-ADC side channel (`loadcell_set_aux` / `loadcell_get_aux`) — README C4.
- `rf_link.c`: every MOVE frame → `magnet_on_move()`; `MAGNET` console command; `RIG,MAGNET,…` in every heartbeat.
- `rig_telemetry.c`: magnet current, status and fault b4 are real (both telemetry modes).
- `rig_config.h`: v4.7.0, `RIG_ENABLE_MAGNET 1`.
- `CMakeLists.txt`: `magnet/magnet_control.c` and the include folder.

## Verified here / still to verify on the board

- **Checked:**
  - Host C syntax / type check of every file against the ESP-IDF v6.1 signatures (`-Wall -Wextra`, clean).
  - Host simulation of `magnet_control.c` (fake LEDC / MCP23017 and a sensor model from EEII 2's numbers): pins, boot state, auto-zero, engage / release order, 2 s holding fault without switching off, threshold change, lost link keeps the magnet on, all console commands, CAL recovering a 0.185 V/A sensor, unplugged sensor → fault (not "holding"). Final 12 V model (1.04 Ω): 11.4 A → holding + over-current warning; 10 % release → 1.15 A shown (not zeroed away) + release warning; release 0 % → 0 A; 12 V supply limited at 6 A → fault b4 with the magnet kept on; ±5 A sensor clipping → reads 9.3 A, CAL at full current exposes it.
  - Simulation of the real `loadcell.c` with a fake ADS1220: never read in the wrong mode, every first bridge sample after a switch discarded, current read ~2× per second.
- **Not done:**
  - The board build and any hardware measurement.
  - Calibration at full current, the release at 10 %, and coil heating on 12 V (*Problems to expect*).

## v5.5.7 (30 Nov 2026, firmware freeze) - magnet fault check bypass

* **Why:** on 30 Nov J6.8 read a steady **2.51 V with the magnet off** (console logs `results/integration/ENCODERS/20261130_*`),
  so the dashboard showed ~25 A idle and ~0 A engaged. 2.51 V is the bare ACS712 zero (VCC / 2); with the
  10 k / 11 k divider fitted (23 Nov calibration) the zero is 1.267 V. The divider's 11 k leg to ground on J6.8 is
  the first thing to check (DMM on J6.8 with the magnet off: ~1.27 V = divider OK, ~2.5 V = ground leg open).
  The hold check (status 2 + fault b4) then fired at random (555 magnet-fault events in session 20261130_133003).
* **Bypass:** Table 33 `mode_flags` b5 (`ICD_MODE_MAGNET_FAULT_OFF`, dashboard switch **Ignore magnet faults**, or
  `python server.py ... --no-magnet-faults`) or console `MAGNET FAULTS OFF` (until reboot). While bypassed the magnet
  status follows the command (1 when engaged), fault b4 is never set, a sensor reading outside 0.3-3.2 V is ignored,
  and Table 34 `system_health` b5 is set so the dashboard can confirm it. The PWM / ON / OFF behaviour is unchanged.
  `MAGNET FAULTS` alone prints the state; `MAGNET FAULTS ON` restores the check.
* **Software workaround if the divider cannot be fixed in time:** with the magnet off `MAGNET ZERO` (stores ~2.51 V),
  then with the magnet on `MAGNET CAL <clamp-meter amps>` (expect ~-0.095 V/A, inside the accepted 0.020-0.200 V/A).

## v5.5.8 (1 Dec 2026, FINAL - demonstration freeze) - root cause of the J6.8 reading

* **Root cause found 1 Dec:** a solder joint on the magnet current-sensor lead (J6.8 side) had broken loose from
  cable pulling, so the divider no longer loaded the ACS712 output (hence the bare 2.51 V zero). The joint sits
  underneath the drive electronics; re-working it the day before the demonstration risks disturbing the drive wiring,
  so it is **not repaired before 2 Dec**.
* The demonstration runs with the dashboard override (**Ignore magnet faults**, Table 33 b5, or `--no-magnet-faults`):
  magnet ON / OFF works as normal, the status follows the command and no fault b4 is raised. No code change from v5.5.7.
* After the demonstration: re-solder the joint, check ~1.27 V on J6.8 with the magnet off, then `MAGNET ZERO` and
  `MAGNET CAL`, and switch the fault check back on.
