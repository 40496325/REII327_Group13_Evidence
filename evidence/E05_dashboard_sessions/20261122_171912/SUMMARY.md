# Dashboard session 20261122_171912
Start 2026-11-22T17:19:13.142000, 511.8 s, 9513 commands at 18.59 Hz.
## Link (ICD Table 32)
| Quantity | Value | Limit | Pass |
|---|---|---|---|
| PER (all commands) | 22.948 % | < 5 % | NO |
| PER without deliberate lost-link episodes | 0.014 % | < 5 % | |
| RTT min / mean / p95 / max | 0.778 / 0.8 / 0.81 / 3.198 ms | < 4.15 ms | yes |
| Retries (ARC) histogram | {'0': 7290, '1': 29, '2': 3, '3': 8} | | |
| Lost-link episodes (>= 10 missed) | 2 | | |

## Trolley runs (PT1: >= 1 m/s at 1 m from departure, unloaded)
_none_

## Hoist runs (PT2: 1.6 m in <= 20 s with 20 kg)
| run | start_s | dir | cmd_pct_max | travel_mm | duration_s | mean_speed_mm_s | peak_speed_mm_s | time_for_1600mm_s | load_kg_mean | pt2_pass_1600mm_in_20s |
|---|---|---|---|---|---|---|---|---|---|---|
| 2 | 245.79 | UP | 60 | 99.0 | 4.5 | 22.0 | 48.0 |  | 0.0 | False |

## Magnet (engage -> holding <= 2 s, release -> < 0.5 A <= 3 s)
_none_

## Stops (FR5 / general requirement 5: stationary <= 1.5 s; lost link: safe hold)
| t_s | kind | was_moving | time_to_rest_s | limit_s | pass | gap_s | trolley_speed_before_mm_s | trolley_moved_during_gap_mm | speeds_zero_on_return | wireless_fault_latched |
|---|---|---|---|---|---|---|---|---|---|---|
| 62.41 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 62.47 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 128.56 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 128.62 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 191.29 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 191.34 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 233.21 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 233.27 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 257.69 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 257.74 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 113.04 | Lost link |  |  |  |  | 1.45 | 0.0 | 0.0 | True | True |

## Faults seen in telemetry
| t_s | fault | state |
|---|---|---|
| 0.0 | Wireless timeout | raised |
| 0.06 | Wireless timeout | cleared |
| 114.49 | Wireless timeout | raised |
| 114.54 | Wireless timeout | cleared |

## Load
{'min': 0.0, 'max': 0.0, 'mean': 0.0, 'stdev': 0.0}

Times have +/- 50 ms resolution (20 Hz telemetry).

Files: link.png, motion.png
