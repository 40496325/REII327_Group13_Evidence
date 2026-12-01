# Safety: physical E-stop + status light — crane MCU v5.1.0 (E-stop indication updated v5.2.1)

Added 19 Nov 2026. Code: `estop.c/.h`, `status_light.c/.h`. Settings: `main.c` → `start_estop()` and `start_status_light()`.

## Pins (Free pins of the wiring document → note for ICD Rev B / wiring document)

| Header | Signal | MCU | Dir | Use |
|---|---|---|---|---|
| J7.10 (silkscreen B / IO_B) | ESTOP_IN | **GPIO10** | in | E-stop NO contact to GND; pressed = LOW. Internal pull-up, 20 ms debounce |
| J3.12 or J3.1 | GND | — | — | Other side of the E-stop contact |
| J3.7 | LIGHT_RED | MCP23017 GPA4 | out | HIGH = on (through a driver, 24 V lamp) |
| J3.8 | LIGHT_AMBER | GPA5 | out | HIGH = on (yellow wire) |
| J3.9 | LIGHT_GREEN | GPA6 | out | HIGH = on |
| J3.10 | — | GPA7 | — | Free (the light has no buzzer) |
| J3.5 | — | GPA2 | — | **Free again** (EEII 1 has no fault output) |

The E-stop is on a **direct MCU pin**, not on the I/O expander. It still works if the I2C bus to the MCP23017 fails.

## E-stop

The button in the photo (19 Nov) is a red mushroom (twist to release) with two contact blocks, both marked **NO**.

| Event | Hoist drive | Brake | Trolley | Magnet |
|---|---|---|---|---|
| Pressed | SPWM idle **at once** (no ramp; no DRV_EN pin from v5.2.4) | Clamps at once | ENA 0 %, coast at once | **Keeps holding** |
| Still pressed | Reset refused | — | Reset refused | — |
| Twisted out | Stays stopped (latched) | — | Stays stopped | — |
| Dashboard Reset (or DRIVE / TROLLEY RESET) | Back to idle, hoist to 0 first | — | Back to idle | — |

- Telemetry: Table 34 health b1 (E-stop) while latched. The ICD has no E-stop *fault* bit, so the dashboard's fault lamps stay off; from 20 Nov the dashboard reacts to health b1 itself (below).
- Status light: red steady.
- **Board RGB LED (v5.2.1):** fast red flash while the E-stop is latched, red breathing while a drive fault is latched — both until **Reset** on the dashboard. Otherwise the normal green / orange breathing.
- **Dashboard (20 Nov):** on health b1 it does what the soft stop does — speeds to 0, soft stop latched — shows a red E-STOP banner and logs a fault event. To drive again: twist the E-stop out → **Reset faults** (clears the latch on the crane; refused while still pressed) → **Release soft stop**.
- Tested 20 Nov on the board (v5.2.0): press → `RIG,ESTOP,PRESSED`, drive → FAULT, trolley latched, status light ESTOP, `ESTOP` → `pressed=1,pin_level=0`.
- Console: `ESTOP` prints the state; boot log says `PRESSED AT BOOT` if it already is.

**Limitations of a NO button:**
- A broken wire reads "not pressed". Check `ESTOP` (press → `pressed=1`) before every session.
- It is a firmware stop: it only works while the MCU runs. (The earlier DRV_EN back-up idea for the second contact is gone: from v5.2.4 there is no drive-enable pin. The SysRS PHY2 hardware E-stop cuts the HV bus on its own.)

## Status light — LTE-5002T-ROG, 24 V DC

One dome, three colours (R = red, O = orange/amber, G = green), **no buzzer**, four wires:

| Wire | Function | MCU pin |
|---|---|---|
| RED | Red lamp | J3.7 (GPA4) through a driver |
| YELLOW | Amber (orange) lamp | J3.8 (GPA5) through a driver |
| GREEN | Green lamp | J3.9 (GPA6) through a driver |
| GREY | Common | 0 V **or** +24 V — test first (below) |

J3.10 (GPA7) stays free. **Never connect a lamp wire straight to J3.x.** The MCP23017 pins give 3.3 V at a few mA; the lamp needs 24 V.

### Step 1 — find which way the common works (2 minutes, before soldering)

Use a 24 V supply with a **1 kΩ resistor in series** (limits the current to ≤ 24 mA, so a wrong guess does no harm).

1. GREY → 0 V; RED → 1 kΩ → +24 V. **Red glows → common NEGATIVE → circuit A.**
2. If not: GREY → 1 kΩ → +24 V; RED → 0 V. **Red glows → common POSITIVE → circuit B.**
3. Then, without the 1 kΩ, measure the current of one colour at 24 V. Both circuits below handle up to ~100 mA per colour.

### Circuit A — common negative (GREY to 0 V): high-side switch per colour

![Circuit A](wiring/light_case_a.png)

Build three times (red, yellow, green): Q1 2N2222 (or BC547), Q2 2N2907 (or BC557), R1 4.7 kΩ, R2 10 kΩ, R3 10 kΩ.

- **J3.x HIGH:** Q1 base current = (3.3 − 0.7) / 4.7 kΩ ≈ 0.55 mA. Q1 pulls about (24 − 0.7) / 10 kΩ ≈ 2.3 mA out of Q2's base. Q2 saturates for loads up to ~100 mA and the lamp gets about 23.7 V.
- **J3.x LOW:** R3 holds Q2 off.

### Circuit B — common positive (GREY to +24 V): ULN2003A low-side

![Circuit B](wiring/light_case_b.png)

- ULN2003A input current at 3.3 V ≈ (3.3 − 1.4) / 2.7 kΩ ≈ 0.7 mA. Each output sinks up to 500 mA.
- Pin 8 goes to MCU GND **and** the 24 V supply's 0 V. Pin 9 (COM) goes to +24 V.

### Both circuits

- **Firmware:** HIGH = lamp on, so `active_high = true` (no change).
- **Power:** a 24 V DC supply (or a 12 → 24 V boost module, e.g. XL6009) with a **0.5 A fuse**. Its 0 V must be joined to the MCU GND (J3.12). At 12 V the lamp is too dim or does not light at all.

| Light | Meaning (highest priority first) |
|---|---|
| All on 1.5 s | Lamp test at boot |
| **Red steady** | E-stop pressed, or released but not yet Reset |
| **Red flashing** 2 Hz | Drive fault latched (overcurrent) — Reset needed |
| **Amber + green alternating** 1 Hz | Console test or PINTEST running (dashboard ignored) |
| **Amber steady** | Warning: overload > 20 kg, magnet not holding, encoder fault, rail / hoist limit |
| **Amber flashing** 2 Hz | Lost link (safe hold) or soft stop |
| **Green flashing** 2 Hz | Hoist or trolley moving |
| **Green steady** | Ready: link OK, idle |
| **Amber flashing** 0.5 Hz | Waiting for the first link from the dashboard |

Console:
- `LIGHT` shows what is displayed and why.
- `LIGHT TEST` turns all lamps on for 3 s.
- `LIGHT R 1` / `LIGHT A 1` / `LIGHT G 0` switch single lamps by hand.
- `LIGHT AUTO` goes back to automatic.

## E-stop wiring

![E-stop](wiring/estop.png)

## Hoist brake (MCTR 2) — for reference

J4.8 drives the LR7843 switch stage for the brake coil (12 V supply + buck converter). **Final (v5.4.0, connections verified on the rig): J4.8 LOW = brake APPLIED (engaged), HIGH = released** (`brake_release_high = true`). LOW from boot, whenever the hoist is stopped, *Hold hoist brake* is on, on a fault / E-stop / lost link; HIGH only while hoisting (released 50 ms after the motor is energised, applied again at the lowest speed before the motor switches off). MCTR 2: it is a **spring-applied** brake (coil energised = released), so without 12 V, with the MCU off or with J4.8 LOW the spring holds the load — SysRS FR6 and the power-loss requirement are met. Same sense as ICD Table 38 ("HIGH = release"); the v5.2.3 note "HIGH = applied" is withdrawn. While the MCP23017 is in reset J4.8 floats, so the switch-stage input needs its pull-down (floating = LOW = applied). Fit a flyback diode across the coil.

![Brake](wiring/brake.png)

## Checked

- Host C syntax / type check (clean).
- Drive simulation:
  - E-stop while running → all off within 20 ms.
  - Reset refused while the button is pressed; accepted after it is released.
- Light pattern simulation for every state in the table.
