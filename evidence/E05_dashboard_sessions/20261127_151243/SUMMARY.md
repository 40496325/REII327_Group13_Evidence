# Dashboard session 20261127_151243
Start 2026-11-27T15:12:44.207000, 1015.7 s, 18217 commands at 17.94 Hz.
## Link (ICD Table 32)
| Quantity | Value | Limit | Pass |
|---|---|---|---|
| PER (all commands) | 13.608 % | < 5 % | NO |
| PER without deliberate lost-link episodes | 7.287 % | < 5 % | |
| RTT min / mean / p95 / max | 0.651 / 0.933 / 1.588 / 4.78 ms | < 4.15 ms | NO |
| Retries (ARC) histogram | {'0': 14409, '1': 607, '2': 278, '3': 183, '4': 135, '5': 126} | | |
| Lost-link episodes (>= 10 missed) | 10 | | |

## Trolley runs (PT1: >= 1 m/s at 1 m from departure, unloaded)
| run | start_s | cmd_pct_max | travel_mm | speed_at_1m_mm_s | time_to_1m_s | peak_speed_mm_s | mean_accel_0_to_90pct_mm_s2 | stop_time_after_cmd0_s | stop_distance_after_cmd0_mm | pt1_pass_1m_s |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 214.8 | 100 | 5497.0 | 420.0 | 3.67 | 454.0 | 175.0 | 1.28 | 153.0 | False |
| 2 | 230.42 | 65 | -815.0 |  |  | 422.0 | 79.0 |  |  | False |
| 3 | 232.75 | 100 | -4841.0 | 451.0 | 3.56 | 451.0 | 140.0 | 1.73 | 192.0 | False |
| 4 | 248.66 | 62 | -548.0 |  |  | 214.0 | 152.0 | 1.94 | 288.0 | False |
| 5 | 257.48 | 100 | -787.0 | 169.0 | 4.38 | 399.0 | 162.0 | 1.48 | 232.0 | False |
| 6 | 261.55 | 54 | 339.0 |  |  | 235.0 |  | 2.78 | 365.0 | False |
| 7 | 270.7 | 100 | 4360.0 | 431.0 | 3.76 | 442.0 | 163.0 | 2.06 | 213.0 | False |
| 8 | 284.57 | 100 | -1844.0 | 395.0 | 3.96 | 445.0 | 165.0 |  |  | False |
| 9 | 290.24 | 54 | -1125.0 | 408.0 | 5.11 | 416.0 | 83.0 |  |  | False |
| 10 | 292.17 | 100 | -2073.0 | 427.0 | 3.85 | 436.0 | 147.0 | 2.02 | 273.0 | False |
| 11 | 310.79 | 100 | -736.0 |  |  | 427.0 | 74.0 |  |  | False |
| 12 | 317.78 | 7 | -497.0 |  |  | 307.0 |  |  |  | False |
| 13 | 318.66 | 20 | -312.0 |  |  | 163.0 | 158.0 | 2.16 | 231.0 | False |
| 14 | 323.52 | 100 | 3686.0 | 443.0 | 3.75 | 452.0 | 162.0 | 0.28 | 3.0 | False |
| 15 | 367.19 | 100 | -668.0 |  |  | 456.0 | 72.0 | 2.18 | 319.0 | False |
| 16 | 455.78 | 100 | -1274.0 | 275.0 | 4.01 | 418.0 | 169.0 | 1.95 | 300.0 | False |
| 17 | 492.35 | 63 | 223.0 |  |  | 233.0 | 92.0 | 1.5 | 220.0 | False |
| 18 | 494.92 | 73 | -382.0 |  |  | 246.0 |  | 2.08 | 337.0 | False |
| 19 | 557.84 | 100 | 943.0 |  |  | 386.0 | 157.0 | 1.94 | 246.0 | False |

## Hoist runs (PT2: 1.6 m in <= 20 s with 20 kg)
| run | start_s | dir | cmd_pct_max | travel_mm | duration_s | mean_speed_mm_s | peak_speed_mm_s | time_for_1600mm_s | load_kg_mean | pt2_pass_1600mm_in_20s |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 18.5 | UP | 60 | 67.0 | 2.44 | 27.5 | 48.0 |  | 0.08 | False |
| 2 | 33.91 | UP | 50 | 33.0 | 1.62 | 20.4 | 35.0 |  | 0.0 | False |
| 3 | 57.29 | UP | 60 | 332.0 | 7.81 | 42.5 | 48.0 |  | 0.07 | False |
| 4 | 101.25 | UP | 60 | 72.0 | 2.47 | 29.2 | 48.0 |  | 0.1 | False |
| 5 | 135.4 | DOWN | 60 | -443.0 | 10.12 | 43.8 | 48.0 |  | 0.1 | False |
| 6 | 161.38 | UP | 6 | 2.0 | 0.3 | 6.8 | 7.0 |  | 0.0 | False |
| 7 | 204.04 | UP | 60 | 86.0 | 2.76 | 31.2 | 48.0 |  | 0.11 | False |
| 8 | 265.14 | UP | 60 | 133.0 | 3.83 | 34.7 | 48.0 |  | 0.09 | False |
| 9 | 281.76 | DOWN | 60 | -96.0 | 2.87 | 33.5 | 48.0 |  | 0.09 | False |
| 10 | 291.06 | UP | 15 | 6.0 | 0.75 | 8.0 | 11.0 |  | 0.08 | False |
| 11 | 292.22 | UP | 60 | 204.0 | 5.28 | 38.7 | 48.0 |  | 0.14 | False |
| 12 | 326.97 | UP | 60 | 183.0 | 4.78 | 38.3 | 48.0 |  | 0.12 | False |
| 13 | 332.77 | DOWN | 60 | -10.0 | 4.05 | 2.5 | 13.0 |  | 0.08 | False |
| 14 | 372.48 | DOWN | 60 | -61.0 | 2.12 | 28.8 | 48.0 |  | 0.13 | False |
| 15 | 500.77 | UP | 60 | 66.0 | 2.28 | 29.0 | 48.0 |  | 0.09 | False |
| 16 | 503.22 | DOWN | 41 | 6.0 | 0.52 | 11.6 | 20.0 |  | 0.0 | False |
| 17 | 538.49 | DOWN | 60 | -162.0 | 4.3 | 37.7 | 48.0 |  | 0.05 | False |
| 18 | 560.29 | DOWN | 60 | -59.0 | 2.2 | 26.8 | 47.0 |  | 0.05 | False |
| 19 | 816.45 | DOWN | 60 | -156.0 | 4.36 | 35.8 | 48.0 |  | 0.08 | False |
| 20 | 822.33 | DOWN | 60 | -31.0 | 1.51 | 20.5 | 46.0 |  | 0.0 | False |

## Magnet (engage -> holding <= 2 s, release -> < 0.5 A <= 3 s)
_none_

## Stops (FR5 / general requirement 5: stationary <= 1.5 s; lost link: safe hold)
| t_s | kind | was_moving | time_to_rest_s | limit_s | pass | gap_s | trolley_speed_before_mm_s | trolley_moved_during_gap_mm | speeds_zero_on_return | wireless_fault_latched |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.06 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 354.04 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 354.1 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 374.6 | E-stop (health b1) | True | 2.18 | 1.5 | False |  |  |  |  |  |
| 374.66 | Soft stop (b0) | True | 2.12 | 1.5 | False |  |  |  |  |  |
| 464.1 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 464.15 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 503.73 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 503.8 | Soft stop (b0) | True | 0.12 | 1.5 | True |  |  |  |  |  |
| 652.55 | Soft stop (b0) | False | 0.23 | 1.5 | True |  |  |  |  |  |
| 677.38 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 824.28 | Soft stop (b0) | False | 0.8 | 1.5 | True |  |  |  |  |  |
| 894.58 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 746.87 | Lost link |  |  |  |  | 0.6 | 0.0 | 0.0 | True | True |
| 823.88 | Lost link |  |  |  |  | 1.2 | 0.0 | 0.0 | True | True |

## Faults seen in telemetry
| t_s | fault | state |
|---|---|---|
| 0.0 | Wireless timeout | raised |
| 14.51 | Wireless timeout | cleared |
| 333.65 | Wireless timeout | raised |
| 362.72 | Wireless timeout | cleared |
| 555.63 | Wireless timeout | raised |
| 815.2 | Wireless timeout | cleared |
| 825.08 | Wireless timeout | raised |
| 836.86 | Wireless timeout | cleared |
| 906.91 | Wireless timeout | raised |

## Load
{'min': 0.0, 'max': 1.0, 'mean': 0.051, 'stdev': 0.07}

Times have +/- 50 ms resolution (20 Hz telemetry).

Files: link.png, motion.png, run_1_trolley.png, run_3_trolley.png, run_5_trolley.png, run_7_trolley.png, run_8_trolley.png, run_9_trolley.png, run_10_trolley.png, run_14_trolley.png, run_16_trolley.png
