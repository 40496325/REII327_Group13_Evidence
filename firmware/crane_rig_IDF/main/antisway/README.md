# Anti-sway — crane MCU v5.4.0 (final)

REII SoW item 4 (open-loop anti-sway, no IMU) and general requirement 3 (sway ≤ 5° during transport). Code: `antisway.c/.h`; settings in `main.c` → `start_antisway()`; used by `trolley/trolley_control.c` (every command) and `auto_seq.c` (ramp length, braking lead).

## Signal path (every 10 ms, trolley task)

```
trolley_cmd % ──► [1] accel limit 0.70 m/s² ──► [2] ZVD shaper ──► trolley speed loop (1 m/s² ramp, two-sided PI)
 (dashboard or Auto)                              ¼ @0, ½ @T/2, ¼ @T
E-stop / lost link / soft stop / trip / rail limit ──► shaper history cleared, fast stop at once
```

* **[1]** With a shaped command the largest sway angle is the quasi-static one, θ = atan(a/g): 0.70 m/s² → **4.1°**. An unshaped acceleration step swings to twice that (the old 1 m/s² S-curve: 10.6° simulated).
* **[2]** T = 2π√(L/g). **L follows the hook height**: L = `rope_top_mm` + (`max_height_mm` − hook height), using the hoist estimate once *Zero Position* was pressed with the hook on the ground (before that L = `rope_top_mm`). ZVD costs a delay of T (1.27 s at L = 0.4 m) but tolerates L errors of ±25–50 %.

## Simulated (host, real `antisway.c`, 1 m/s move, trolley 1 m/s² ramp, true pendulum)

| L error | −50 % | −25 % | 0 | +25 % | +50 % |
|---|---|---|---|---|---|
| No shaper, peak / residual (°) | 14.3 / 14.2 | 8.2 / 3.5 | 10.6 / 6.3 | 8.2 / 0.4 | 10.2 / 3.1 |
| ZV, peak / residual (°) | 10.4 / 8.7 | 5.1 / 0.8 | 4.1 / 0.1 | 4.7 / 0.2 | 5.8 / 0.9 |
| **ZVD (default)**, peak / residual (°) | 7.8 / 5.3 | **4.3 / 0.2** | **4.1 / 0.0** | **4.2 / 0.0** | **4.6 / 0.2** |

**Auto mode** (18.8 m, period-matched ramps n = 2 → 2.81 s at L 0.49 m, then ZVD): peak **2.1°** (2.4° at L −25 %), residual ≤ 0.02°, stop within the 30 mm tolerance, travel 23.4 s (22.1 s without the shaper, peak 4.1°, 7.5° at L −25 %).

## Measure L once (REII-50) — the only open value

Hook at the top (`max_height_mm`), give the load a small swing, time **10 swings**, then on COM12:

```
SWAY T 1.27          # period = time / 10; stored in NVS, L and rope_top derived
SWAY T 2.05 800      # ... or at another hook height (mm above the ground)
SWAY L 400           # or the measured length trolley pivot → load centre, hook at the top
SWAY                 # status: shaper, L, T, accel, estimated angle, peak since last STATUS
SWAY SHAPER ZV       # ZV / ZVD / OFF (OFF = accel limit only; peak = 2 × atan(a/g))
SWAY ACCEL 500       # until reboot
SWAY CLEAR           # back to main.c defaults
```
The dashboard can send `SWAY T` / `SWAY L` / `SWAY SHAPER` too (needs `--rig-port COM12`).

## Telemetry (Table 34, ICD Rev B item 10 — were padding)

| Byte | Field | Meaning |
|---|---|---|
| 19 | `sway_flags` | b0 shaper on, b1 ZVD (else ZV), b2 shaping in progress, b3 L follows the hook, b4 rope length measured (else assumed), b5 approach cap at a rail end |
| 20–21 | `sway_len_mm` | pendulum length in use, mm |
| 22–23 | `sway_period_ms` | sway period in use, ms |
| 24 | `sway_angle_d10` | **estimated** sway angle, 0.1° (pendulum model from the speed set-point — no sensor) |
