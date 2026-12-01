# REII-15 — E-stop latch and Reset interlock (Fri 27 Nov 2026)

Crane firmware v5.5.0 (operator-confirmed on the bench; the boot banner falls before the console reconnects after EN, so it is not in the log). Rig with lateral and magnet unplugged, HV off.

| Check | Result | Evidence |
|---|---|---|
| E-stop press stops everything at once | PASS — drive IDLE→FAULT, drv_en=0, brake CLAMPED, trolley ENA 0 % / coast, light ESTOP (red) | console_094403/console.log (09:44), ESTOP.csv, DRIVE.csv, LIGHT.csv |
| Latched after twist-out | PASS — "RELEASED - press Reset on the dashboard"; drive stays FAULT, light stays red | console_094403/console.log |
| Reset refused while the E-stop is pressed | PASS — "Fault reset sent" without "E-stop cleared" at 10:48:31, 10:49:59, 10:51:10, 10:52:11, 10:52:39; observed on the dashboard | ../../06_Dashboard_Sessions/20261127_104024/events.log |
| Reset accepted after twist-out | PASS — "E-stop cleared on the crane (Reset accepted)" on the next Reset each time (e.g. 10:48:50, 10:50:15, 10:51:11) | 20261127_104024/events.log; also 20261127_094552 and 20261127_100758 |
| Clean boot, every package detected | PASS — MCP23017 0x20, AHT20 0x38, RTC 0x51, ADS1220, both trolley encoders ok, load cell tared | console_110434/console.log |

Observation: magnet sensor reads 0.50 A with the magnet released (10 % duty) and warns "consider release_duty_pct = 0" — offset / release-duty item for the Saturday magnet tests, not a safety fault.
