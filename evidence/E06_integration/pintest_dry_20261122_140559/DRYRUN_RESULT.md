# PINTEST dry run — MCU alone — 22 Nov 2026, 14:05–14:20

Firmware v5.3.1 (fw=5.3.1, probe OK, cfg_errors=0, ce_j3_3=1). No package connected. Measured by REII (Adriaan) at the breakout terminals A1 / B1.

| Check | Result |
|---|---|
| PINTEST steps 1–22 (A1.5, A1.8–A1.11, A1.13–A1.15, A1.21, A1.22, B1.2–B1.4) | PASS — all as in PINTEST document 7.2 (operator: "all pins measured as expected, no notes") |
| Firmware side | 22/22 steps completed in 6 runs (DONE lines); 3 runs aborted on purpose |
| CE (B1.7) | PASS — `CE 0` → ce_j3_3=0, `CE 1` → ce_j3_3=1 |
| E-stop (B1.6 shorted to B1.5) | PASS — `RIG,ESTOP,PRESSED`, pressed=1 pin_level=0, light ESTOP (red), drive + trolley latched; `RELEASED`; DRIVE RESET / TROLLEY RESET clear |
| Inputs | ESTOP pressed=0 at start; LOAD valid=1; sensors unplugged (expected) |

## Finding
Unconnected encoder inputs A1.12 (GPIO21) and B1.8 (GPIO4) were floating (no pull) and counted noise
(A: 197 → 48 488 counts, B: 0 → 9 053 while touched by the probe). During step 4 the firmware saw "A counts,
B silent" and tripped the trolley (fault b5, 14:12:42); the trip stayed latched, so trolley steps 1–5 were refused
(`ERR,TROLLEY,trip latched`) in the last four runs. The trolley terminals were measured in the earlier runs.
Fix in v5.3.2: internal pull-down on both encoder inputs; PINTEST clears trolley / drive latches at the start.

Not a wiring fault. Note for later: the drive current calibration stored in flash is an old bench value
(i_zero 1.7528 V, v_per_a −0.0558) — redo DRIVE IZERO / ICAL on the circuit (DRV-13 / DRV-18).
