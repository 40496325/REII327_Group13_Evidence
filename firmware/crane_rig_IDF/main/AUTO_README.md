# Auto mode — crane MCU v5.3.0 (anti-sway final in v5.4.0) (`auto_seq.c`, settings in `main.c` → `start_auto()`)

**Decision 21 Nov (REII):** the SysRS has no automatic-sequence requirement; the REII SoW (items 4–5) asks for planned, open-loop moves with anti-sway profiles; the demo has **no obstacles**. Auto mode is therefore **one pick-and-place cycle** run by the crane MCU when the dashboard's *Auto mode* switch goes ON. Every interlock of the drive, trolley and magnet modules still applies; the dashboard frames must keep coming (they carry the Auto flag), so a lost link stops it.

## Before switching Auto on
1. Trolley at the pick-up point (0 m), hook **on the ground** on the plate.
2. **Zero Position** on the dashboard (zeroes the trolley encoder and the hoist estimate together).
3. No fault, E-stop released and Reset, Soft stop and Hold brake off.
4. Start the dashboard with `--rig-port COM12` to see the steps.

## The cycle
| Step | Action | Ends when |
|---|---|---|
| GRIP | magnet ON | magnet reports "holding" (Table 34 byte 15 = 1); > 3 s → abort |
| LIFT | hoist 100 % up | estimate ≥ `max_height_mm` − 70 mm, drive stopped; load recorded |
| TRAVEL | trolley to `drop_mm` (clamped to `reach_mm`), anti-sway ramps | within ±30 mm and stopped |
| SETTLE | wait | one sway period |
| LOWER | hoist down (last 150 mm at 30 %) | load cell: load < 30 % of the lifted load or < 1 kg (weight on the ground) |
| RELEASE | magnet OFF | 3 s |
| RAISE | empty hook up to `max_height_mm` | → DONE |

## Anti-sway (worked numbers, v5.4.0 final)
Sway period of the load: **T = 2π √(L / g)**, with L from `antisway` (hook at the top after LIFT: L = `rope_top_mm` = 0.40 m ASSUMED + (1600 − hook height); measure with `SWAY T`, see `antisway/README.md`).

- A speed ramp of constant acceleration that lasts **exactly n whole periods** leaves no residual swing.
- n is the smallest whole number with: ramp ≥ `min_ramp_s` (2.4 s), a ≤ 0.70 m/s², and an **unshaped** peak atan(2a/g) ≤ 5° (a ≤ 0.43 m/s²) — so the 5° limit holds during the ramp even with `SWAY SHAPER OFF`. L 0.40 m → T 1.27 s → **n = 2, ramps 2.54 s, 0.39 m/s²**. (v5.3.x used n = 1: 0.79 m/s², 9.2° peak during the ramp — report A3.)
- The command then passes the ZVD shaper in the trolley task (delay T, mean delay T/2), so the deceleration starts **v·T/2 earlier** (0.64 m at 1 m/s) and a **TAIL** phase waits for the shaped command to finish before the FINE creep.
- Host simulation (real `antisway.c`, 18.8 m, hook at 1.51 m → L 0.49 m): peak **2.1°**, residual ≤ 0.02°, stop within ±30 mm; L −25 % / +25 %: 2.4° / 2.2°.

## Aborts
Auto switched off, Soft stop, Hold brake, E-stop, any drive / trolley fault, link lost > 0.5 s, a step timing out, or the ground not found 150 mm below 0 → motion stops, **the magnet stays ON** (a load is never dropped) until the dashboard's magnet switch is ON. While Auto is on the dashboard's magnet switch follows the crane, so it hands back at once. Run again: switch Auto off and on.

## Settings (`main.c` → `start_auto()`)
`pick_mm` 0, `drop_mm` 20 000, `reach_mm` = rail − 0.2 m − 1 m slow zone (18 800 with the rail at 20 m — set `RIG_MODEL_RAIL_MM` to the real rail), **`max_height_mm` 1 600**, `min_ramp_s` 2.4, `travel_pct` 100, `lift_pct` / `lower_pct` 100, `ground_pct` 30, `hoist_stop_mm` 70, `ground_frac` 0.3, `ground_min_kg` 1, `grip_timeout_ms` 3 000, `release_ms` 3 000.

Console: `AUTO` (state, step, reason). Lines: `RIG,AUTO,STEP,…`, `RIG,AUTO,ABORT,…`, `RIG,AUTO,WARN,…`.
