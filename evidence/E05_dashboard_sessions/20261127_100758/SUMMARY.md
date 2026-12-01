# Dashboard session 20261127_100758
Start 2026-11-27T10:07:59.105000, 1910.9 s, 29837 commands at 15.61 Hz.
## Link (ICD Table 32)
| Quantity | Value | Limit | Pass |
|---|---|---|---|
| PER (all commands) | 0.211 % | < 5 % | yes |
| PER without deliberate lost-link episodes | 0.02 % | < 5 % | |
| RTT min / mean / p95 / max | 0.67 / 0.794 / 0.809 / 4.772 ms | < 4.15 ms | NO |
| Retries (ARC) histogram | {'0': 29752, '1': 20, '2': 1, '5': 1} | | |
| Lost-link episodes (>= 10 missed) | 1 | | |

## Trolley runs (PT1: >= 1 m/s at 1 m from departure, unloaded)
_none_

## Hoist runs (PT2: 1.6 m in <= 20 s with 20 kg)
| run | start_s | dir | cmd_pct_max | travel_mm | duration_s | mean_speed_mm_s | peak_speed_mm_s | time_for_1600mm_s | load_kg_mean | pt2_pass_1600mm_in_20s |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 46.99 | UP | 60 | 168.0 | 4.48 | 37.5 | 48.0 |  | 0.0 | False |
| 2 | 65.63 | UP | 60 | 142.0 | 3.99 | 35.6 | 48.0 |  | 0.0 | False |
| 3 | 86.77 | UP | 60 | 69.0 | 2.46 | 28.0 | 48.0 |  | 0.0 | False |
| 4 | 110.93 | UP | 60 | 150.0 | 3.9 | 38.5 | 48.0 |  | 0.0 | False |
| 5 | 262.82 | DOWN | 60 | -71.0 | 2.4 | 29.6 | 48.0 |  | 0.2 | False |
| 6 | 265.33 | UP | 60 | 224.0 | 6.68 | 33.5 | 48.0 |  | 0.2 | False |
| 7 | 273.2 | DOWN | 60 | -104.0 | 3.22 | 32.3 | 48.0 |  | 0.2 | False |
| 8 | 424.61 | UP | 60 | 17.0 | 1.09 | 15.6 | 33.0 |  | 0.2 | False |
| 9 | 468.15 | UP | 60 | 135.0 | 3.62 | 37.3 | 48.0 |  | 0.2 | False |
| 10 | 516.0 | UP | 60 | 162.0 | 4.37 | 37.1 | 48.0 |  | 0.2 | False |
| 11 | 528.41 | UP | 60 | 22.0 | 1.24 | 17.7 | 38.0 |  | 0.2 | False |
| 12 | 1082.45 | UP | 60 | 104.0 | 3.19 | 32.6 | 48.0 |  | 0.2 | False |
| 13 | 1086.48 | UP | 60 | 193.0 | 7.76 | 24.9 | 48.0 |  | 0.2 | False |
| 14 | 1094.62 | DOWN | 60 | -64.0 | 4.3 | 14.9 | 44.0 |  | 0.2 | False |
| 15 | 1135.06 | UP | 60 | 152.0 | 4.21 | 36.1 | 48.0 |  | 0.2 | False |
| 16 | 1139.7 | DOWN | 60 | -174.0 | 4.91 | 35.5 | 48.0 |  | 0.2 | False |
| 17 | 1186.06 | UP | 60 | 86.0 | 2.81 | 30.7 | 48.0 |  | 0.2 | False |
| 18 | 1190.17 | UP | 60 | 49.0 | 2.03 | 24.1 | 42.0 |  | 0.2 | False |
| 20 | 1194.23 | UP | 6 | 2.0 | 0.41 | 4.9 | 7.0 |  | 0.2 | False |
| 21 | 1194.76 | DOWN | 60 | -178.0 | 5.0 | 35.6 | 48.0 |  | 0.2 | False |
| 22 | 1206.42 | DOWN | 21 | -8.0 | 0.88 | 9.1 | 17.0 |  | 0.2 | False |
| 23 | 1213.42 | DOWN | 60 | -164.0 | 4.41 | 37.2 | 48.0 |  | 0.2 | False |
| 24 | 1221.42 | DOWN | 58 | -43.0 | 1.91 | 22.6 | 40.0 |  | 0.18 | False |
| 25 | 1224.94 | DOWN | 60 | -83.0 | 2.73 | 30.4 | 48.0 |  | 0.2 | False |
| 26 | 1236.15 | DOWN | 60 | -144.0 | 4.11 | 35.1 | 48.0 |  | 0.2 | False |
| 27 | 1292.31 | UP | 60 | 251.0 | 5.97 | 42.0 | 48.0 |  | 0.19 | False |
| 28 | 1798.62 | UP | 59 | 15.0 | 0.97 | 15.4 | 32.0 |  | 0.1 | False |
| 29 | 1835.37 | UP | 60 | 91.0 | 2.64 | 34.4 | 48.0 |  | 0.19 | False |
| 30 | 1878.82 | UP | 60 | 0.0 | 2.44 | 0.0 | 0 |  | 0.14 | False |
| 31 | 1892.83 | UP | 60 | 7.0 | 5.66 | 1.2 | 7.0 |  | 0.11 | False |
| 32 | 1907.85 | UP | 60 | 50.0 | 2.71 | 18.5 | 48.0 |  | 0.14 | False |

## Magnet (engage -> holding <= 2 s, release -> < 0.5 A <= 3 s)
_none_

## Stops (FR5 / general requirement 5: stationary <= 1.5 s; lost link: safe hold)
| t_s | kind | was_moving | time_to_rest_s | limit_s | pass | gap_s | trolley_speed_before_mm_s | trolley_moved_during_gap_mm | speeds_zero_on_return | wireless_fault_latched |
|---|---|---|---|---|---|---|---|---|---|---|
| 5.95 | Soft stop (b0) | False | 2.75 | 1.5 | False |  |  |  |  |  |
| 114.83 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 114.88 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 306.61 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 306.67 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 425.7 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 425.76 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 471.77 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 471.83 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 529.65 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 529.71 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 1098.91 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 1098.98 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 1240.26 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 1240.32 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 1298.28 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 1298.34 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 1809.18 | E-stop (health b1) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 1809.23 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 1829.15 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 1910.56 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 1910.59 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 5.37 | Lost link |  |  |  |  | 3.33 | 0.0 | 0.0 | True | True |

## Faults seen in telemetry
| t_s | fault | state |
|---|---|---|
| 0.0 | Wireless timeout | raised |
| 0.07 | Wireless timeout | cleared |
| 8.7 | Wireless timeout | raised |
| 8.76 | Wireless timeout | cleared |
| 53.92 | Wireless timeout | raised |
| 184.88 | Wireless timeout | cleared |
| 441.94 | Wireless timeout | raised |
| 462.02 | Wireless timeout | cleared |
| 485.96 | Wireless timeout | raised |
| 513.73 | Wireless timeout | cleared |
| 523.57 | Wireless timeout | raised |
| 539.46 | Wireless timeout | cleared |
| 866.74 | Wireless timeout | raised |
| 1093.69 | Wireless timeout | cleared |
| 1098.85 | Wireless timeout | raised |
| 1130.98 | Wireless timeout | cleared |
| 1240.26 | Wireless timeout | raised |
| 1289.72 | Wireless timeout | cleared |
| 1709.22 | Wireless timeout | raised |
| 1791.29 | Wireless timeout | cleared |
| 1802.49 | Wireless timeout | raised |
| 1832.8 | Wireless timeout | cleared |
| 1840.7 | Wireless timeout | raised |
| 1876.89 | Wireless timeout | cleared |
| 1878.82 | Wireless timeout | raised |
| 1884.2 | Wireless timeout | cleared |
| 1893.61 | Wireless timeout | raised |
| 1902.19 | Wireless timeout | cleared |
| 1904.51 | Wireless timeout | raised |

## Load
{'min': 0.0, 'max': 0.2, 'mean': 0.166, 'stdev': 0.063}

Times have +/- 50 ms resolution (20 Hz telemetry).

Files: link.png, motion.png
