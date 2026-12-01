# Dashboard session 20261127_104024
Start 2026-11-27T10:40:25.272000, 893.6 s, 19853 commands at 22.22 Hz.
## Link (ICD Table 32)
| Quantity | Value | Limit | Pass |
|---|---|---|---|
| PER (all commands) | 0.005 % | < 5 % | yes |
| PER without deliberate lost-link episodes | 0.005 % | < 5 % | |
| RTT min / mean / p95 / max | 0.778 / 0.792 / 0.809 / 1.59 ms | < 4.15 ms | yes |
| Retries (ARC) histogram | {'0': 19851, '1': 1} | | |
| Lost-link episodes (>= 10 missed) | 0 | | |

## Trolley runs (PT1: >= 1 m/s at 1 m from departure, unloaded)
_none_

## Hoist runs (PT2: 1.6 m in <= 20 s with 20 kg)
| run | start_s | dir | cmd_pct_max | travel_mm | duration_s | mean_speed_mm_s | peak_speed_mm_s | time_for_1600mm_s | load_kg_mean | pt2_pass_1600mm_in_20s |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 19.72 | UP | 60 | 56.0 | 2.17 | 25.8 | 45.0 |  | 0.11 | False |
| 2 | 22.12 | DOWN | 59 | -23.0 | 2.11 | 10.9 | 29.0 |  | 0.1 | False |
| 3 | 157.53 | UP | 60 | 352.0 | 8.16 | 43.1 | 48.0 |  | 0.14 | False |
| 4 | 495.81 | UP | 60 | 0.0 | 3.11 | 0.0 | 0 |  | 0.1 | False |
| 5 | 506.94 | UP | 60 | 118.0 | 3.25 | 36.3 | 48.0 |  | 0.1 | False |
| 6 | 592.22 | UP | 60 | 98.0 | 2.84 | 34.5 | 48.0 |  | 0.1 | False |
| 7 | 614.41 | DOWN | 60 | -132.0 | 3.59 | 36.8 | 48.0 |  | 0.1 | False |
| 8 | 638.74 | UP | 60 | 43.0 | 1.68 | 25.6 | 48.0 |  | 0.1 | False |
| 9 | 653.94 | UP | 60 | 95.0 | 2.76 | 34.4 | 48.0 |  | 0.1 | False |
| 10 | 685.58 | UP | 60 | 30.0 | 1.44 | 20.8 | 45.0 |  | 0.1 | False |
| 11 | 709.77 | UP | 60 | 39.0 | 1.61 | 24.3 | 48.0 |  | 0.1 | False |
| 12 | 723.38 | UP | 60 | 32.0 | 1.44 | 22.2 | 45.0 |  | 0.1 | False |
| 13 | 736.82 | UP | 60 | 88.0 | 2.66 | 33.1 | 48.0 |  | 0.1 | False |
| 14 | 758.7 | UP | 60 | 36.0 | 1.56 | 23.1 | 48.0 |  | 0.1 | False |
| 15 | 771.5 | UP | 60 | 55.0 | 1.96 | 28.0 | 48.0 |  | 0.1 | False |

## Magnet (engage -> holding <= 2 s, release -> < 0.5 A <= 3 s)
_none_

## Stops (FR5 / general requirement 5: stationary <= 1.5 s; lost link: safe hold)
| t_s | kind | was_moving | time_to_rest_s | limit_s | pass | gap_s | trolley_speed_before_mm_s | trolley_moved_during_gap_mm | speeds_zero_on_return | wireless_fault_latched |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.06 | Soft stop (b0) | False | 0.0 | 1.5 | True |  |  |  |  |  |
| 165.69 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 165.72 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 510.19 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 510.22 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 595.06 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 595.1 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 618.0 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 618.01 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 640.42 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 640.46 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 656.7 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 656.74 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 687.01 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 687.06 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 711.38 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 711.41 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 724.82 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 724.86 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 739.48 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 739.5 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 760.26 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 760.31 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 773.46 | E-stop (health b1) | True | 0.0 | 1.5 | True |  |  |  |  |  |
| 773.5 | Soft stop (b0) | True | 0.0 | 1.5 | True |  |  |  |  |  |

## Faults seen in telemetry
| t_s | fault | state |
|---|---|---|
| 0.0 | Wireless timeout | raised |
| 13.14 | Wireless timeout | cleared |
| 238.09 | Wireless timeout | raised |
| 485.89 | Wireless timeout | cleared |
| 505.62 | Wireless timeout | raised |
| 505.68 | Wireless timeout | cleared |
| 533.93 | Wireless timeout | raised |
| 574.26 | Wireless timeout | cleared |
| 831.27 | Wireless timeout | raised |
| 887.79 | Wireless timeout | cleared |

## Load
{'min': 0.1, 'max': 0.2, 'mean': 0.107, 'stdev': 0.025}

Times have +/- 50 ms resolution (20 Hz telemetry).

Files: link.png, motion.png
