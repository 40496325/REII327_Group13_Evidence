# Dashboard session 20261127_142437
Start 2026-11-27T14:51:56.464000, 1242.0 s, 23969 commands at 19.3 Hz.
## Link (ICD Table 32)
| Quantity | Value | Limit | Pass |
|---|---|---|---|
| PER (all commands) | 11.127 % | < 5 % | NO |
| PER without deliberate lost-link episodes | 2.708 % | < 5 % | |
| RTT min / mean / p95 / max | 0.651 / 0.869 / 0.811 / 4.781 ms | < 4.15 ms | NO |
| Retries (ARC) histogram | {'0': 20437, '1': 333, '2': 184, '3': 121, '4': 106, '5': 121} | | |
| Lost-link episodes (>= 10 missed) | 16 | | |

## Trolley runs (PT1: >= 1 m/s at 1 m from departure, unloaded)
| run | start_s | cmd_pct_max | travel_mm | speed_at_1m_mm_s | time_to_1m_s | peak_speed_mm_s | mean_accel_0_to_90pct_mm_s2 | stop_time_after_cmd0_s | stop_distance_after_cmd0_mm | pt1_pass_1m_s |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 575.45 | 60 | -573.0 |  |  | 248.0 | 90.0 | 1.95 | 320.0 | False |
| 2 | 944.29 | 100 | 78.0 |  |  | 172.0 | 168.0 | 0.0 | 0.0 | False |
| 3 | 976.66 | 56 | -532.0 |  |  | 203.0 | 89.0 | 2.16 | 309.0 | False |
| 4 | 979.3 | 99 | 205.0 |  |  | 199.0 |  | 0.0 | 0.0 | False |
| 5 | 986.6 | 100 | 1328.0 | 305.0 | 3.88 | 424.0 | 167.0 | 2.28 | 372.0 | False |
| 6 | 998.6 | 67 | -610.0 |  |  | 253.0 | 117.0 | 2.2 | 311.0 | False |
| 7 | 1005.74 | 48 | 558.0 |  |  | 230.0 | 92.0 | 2.36 | 366.0 | False |
| 8 | 1012.72 | 28 | -417.0 |  |  | 212.0 | 91.0 | 2.4 | 339.0 | False |
| 9 | 1133.55 | 56 | -526.0 |  |  | 226.0 | 86.0 | 2.08 | 315.0 | False |

## Hoist runs (PT2: 1.6 m in <= 20 s with 20 kg)
| run | start_s | dir | cmd_pct_max | travel_mm | duration_s | mean_speed_mm_s | peak_speed_mm_s | time_for_1600mm_s | load_kg_mean | pt2_pass_1600mm_in_20s |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 310.68 | UP | 59 | 30.0 | 11.3 | 2.7 | 18.0 |  | 0.6 | False |
| 2 | 322.69 | UP | 59 | 43.0 | 9.89 | 4.3 | 25.0 |  | 9.57 | False |
| 3 | 464.21 | UP | 60 | 236.0 | 5.91 | 39.9 | 48.0 |  | 0.38 | False |
| 4 | 485.3 | DOWN | 60 | -178.0 | 4.7 | 37.9 | 48.0 |  | 0.41 | False |
| 5 | 490.81 | DOWN | 27 | -11.0 | 0.93 | 11.8 | 20.0 |  | 0.45 | False |
| 6 | 492.31 | DOWN | 16 | -6.0 | 0.77 | 7.8 | 12.0 |  | 0.0 | False |
| 7 | 497.1 | UP | 60 | 267.0 | 6.41 | 41.6 | 48.0 |  | 0.22 | False |
| 8 | 965.03 | UP | 60 | 190.0 | 6.16 | 30.8 | 48.0 |  | 0.04 | False |
| 10 | 1065.62 | DOWN | 60 | -6.0 | 0.71 | 8.5 | 14.0 |  | 0.0 | False |
| 11 | 1081.03 | DOWN | 50 | -30.0 | 1.62 | 18.5 | 35.0 |  | 0.09 | False |
| 12 | 1085.76 | DOWN | 60 | -42.0 | 1.71 | 24.5 | 46.0 |  | 0.06 | False |
| 13 | 1093.37 | DOWN | 60 | -79.0 | 2.44 | 32.4 | 48.0 |  | 0.03 | False |
| 14 | 1097.87 | DOWN | 60 | -36.0 | 1.54 | 23.3 | 48.0 |  | 0.05 | False |
| 15 | 1141.16 | UP | 46 | 1.0 | 0.28 | 3.5 | 7.0 |  | 0.0 | False |
| 16 | 1143.44 | UP | 60 | 61.0 | 2.27 | 26.9 | 47.0 |  | 0.08 | False |
| 17 | 1155.8 | UP | 60 | 20.0 | 1.15 | 17.3 | 37.0 |  | 0.09 | False |
| 18 | 1159.63 | UP | 60 | 21.0 | 1.2 | 17.5 | 37.0 |  | 0.02 | False |
| 19 | 1171.11 | UP | 60 | 12.0 | 1.07 | 11.2 | 27.0 |  | 0.08 | False |
| 20 | 1187.09 | UP | 60 | 7.0 | 0.81 | 8.7 | 22.0 |  | 0.0 | False |
| 21 | 1214.81 | UP | 60 | 0.0 | 1.69 | 0.0 | 0 |  | 0.01 | False |

## Magnet (engage -> holding <= 2 s, release -> < 0.5 A <= 3 s)
_none_

## Stops (FR5 / general requirement 5: stationary <= 1.5 s; lost link: safe hold)
| t_s | kind | was_moving | time_to_rest_s | limit_s | pass | gap_s | trolley_speed_before_mm_s | trolley_moved_during_gap_mm | speeds_zero_on_return | wireless_fault_latched |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.59 | Soft stop (b0) | False |  | 1.5 | False |  |  |  |  |  |
| 239.55 | Soft stop (b0) | False | 5.47 | 1.5 | False |  |  |  |  |  |
| 397.42 | Soft stop (b0) | False |  | 1.5 | False |  |  |  |  |  |
| 504.15 | Soft stop (b0) | False | 5.44 | 1.5 | False |  |  |  |  |  |
| 588.16 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 588.2 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 1055.88 | Soft stop (b0) | False | 0.24 | 1.5 | True |  |  |  |  |  |
| 1066.76 | Soft stop (b0) | False | 0.4 | 1.5 | True |  |  |  |  |  |
| 1087.91 | Soft stop (b0) | False | 0.24 | 1.5 | True |  |  |  |  |  |
| 1096.23 | Soft stop (b0) | False | 0.6 | 1.5 | True |  |  |  |  |  |
| 1099.83 | Soft stop (b0) | False | 0.68 | 1.5 | True |  |  |  |  |  |
| 1141.87 | Soft stop (b0) | False | 0.4 | 1.5 | True |  |  |  |  |  |
| 1157.39 | Soft stop (b0) | False | 0.92 | 1.5 | True |  |  |  |  |  |
| 1161.27 | Soft stop (b0) | False | 0.52 | 1.5 | True |  |  |  |  |  |
| 1172.88 | Soft stop (b0) | False | 0.16 | 1.5 | True |  |  |  |  |  |
| 1188.33 | Soft stop (b0) | False | 0.39 | 1.5 | True |  |  |  |  |  |
| 1233.71 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 1233.71 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 219.03 | Lost link |  |  |  |  | 3.78 | 0.0 | 0.0 | True | True |
| 238.97 | Lost link |  |  |  |  | 6.04 | 0.0 | 0.0 | True | True |
| 396.82 | Lost link |  |  |  |  | 37.85 | 0.0 | 0.0 | True | True |
| 503.57 | Lost link |  |  |  |  | 6.02 | 0.0 | 0.0 | True | True |
| 1055.48 | Lost link |  |  |  |  | 0.52 | 0.0 | 0.0 | False | False |
| 1066.37 | Lost link |  |  |  |  | 0.39 | 0.0 | 0.0 | False | False |
| 1087.52 | Lost link |  |  |  |  | 0.59 | -2.0 | 0.0 | False | True |
| 1095.83 | Lost link |  |  |  |  | 0.96 | 0.0 | 0.0 | False | True |
| 1099.43 | Lost link |  |  |  |  | 0.68 | 0.0 | 0.0 | False | True |
| 1141.47 | Lost link |  |  |  |  | 0.78 | 0.0 | 0.0 | False | True |
| 1157.01 | Lost link |  |  |  |  | 1.1 | 0.0 | 0.0 | False | True |
| 1160.87 | Lost link |  |  |  |  | 0.88 | 0.0 | 0.0 | False | True |
| 1172.21 | Lost link |  |  |  |  | 0.83 | 0.0 | 0.0 | True | True |
| 1187.92 | Lost link |  |  |  |  | 0.44 | 0.0 | 0.0 | False | True |

## Faults seen in telemetry
| t_s | fault | state |
|---|---|---|
| 57.66 | Wireless timeout | raised |
| 57.72 | Wireless timeout | cleared |
| 89.57 | Wireless timeout | raised |
| 222.87 | Wireless timeout | cleared |
| 245.01 | Wireless timeout | raised |
| 245.47 | Wireless timeout | cleared |
| 248.93 | Wireless timeout | raised |
| 269.25 | Wireless timeout | cleared |
| 275.7 | Wireless timeout | raised |
| 321.55 | Wireless timeout | cleared |
| 331.53 | Wireless timeout | raised |
| 345.2 | Wireless timeout | cleared |
| 349.25 | Wireless timeout | raised |
| 358.22 | Wireless timeout | cleared |
| 361.49 | Wireless timeout | raised |
| 366.15 | Wireless timeout | cleared |
| 372.46 | Wireless timeout | raised |
| 434.72 | Wireless timeout | cleared |
| 509.59 | Wireless timeout | raised |
| 509.64 | Wireless timeout | cleared |
| 901.98 | Wireless timeout | raised |
| 961.52 | Wireless timeout | cleared |
| 970.11 | Wireless timeout | raised |
| 974.62 | Wireless timeout | cleared |
| 975.3 | Wireless timeout | raised |
| 975.34 | Wireless timeout | cleared |
| 982.75 | Wireless timeout | raised |
| 985.88 | Wireless timeout | cleared |
| 1076.67 | Wireless timeout | raised |

## Load
{'min': 0.0, 'max': 16.0, 'mean': 1.3, 'stdev': 3.978}

Times have +/- 50 ms resolution (20 Hz telemetry).

Files: link.png, motion.png, run_5_trolley.png
