# Dashboard session 20261122_171515
Start 2026-11-22T17:15:16.049000, 182.5 s, 3153 commands at 17.27 Hz.
## Link (ICD Table 32)
| Quantity | Value | Limit | Pass |
|---|---|---|---|
| PER (all commands) | 0.032 % | < 5 % | yes |
| PER without deliberate lost-link episodes | 0.032 % | < 5 % | |
| RTT min / mean / p95 / max | 0.667 / 0.855 / 0.811 / 3.99 ms | < 4.15 ms | yes |
| Retries (ARC) histogram | {'0': 3020, '1': 67, '2': 31, '3': 21, '4': 13} | | |
| Lost-link episodes (>= 10 missed) | 0 | | |

## Trolley runs (PT1: >= 1 m/s at 1 m from departure, unloaded)
_none_

## Hoist runs (PT2: 1.6 m in <= 20 s with 20 kg)
| run | start_s | dir | cmd_pct_max | travel_mm | duration_s | mean_speed_mm_s | peak_speed_mm_s | time_for_1600mm_s | load_kg_mean | pt2_pass_1600mm_in_20s |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 17.57 | UP | 60 | 86.0 | 2.73 | 31.5 | 48.0 |  | 0.0 | False |

## Magnet (engage -> holding <= 2 s, release -> < 0.5 A <= 3 s)
_none_

## Stops (FR5 / general requirement 5: stationary <= 1.5 s; lost link: safe hold)
| t_s | kind | was_moving | time_to_rest_s | limit_s | pass | gap_s | trolley_speed_before_mm_s | trolley_moved_during_gap_mm | speeds_zero_on_return | wireless_fault_latched |
|---|---|---|---|---|---|---|---|---|---|---|
| 9.96 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 13.57 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |

## Faults seen in telemetry
| t_s | fault | state |
|---|---|---|
| 0.0 | Wireless timeout | raised |
| 0.06 | Wireless timeout | cleared |

## Load
{'min': 0.0, 'max': 0.0, 'mean': 0.0, 'stdev': 0.0}

Times have +/- 50 ms resolution (20 Hz telemetry).

Files: link.png, motion.png
