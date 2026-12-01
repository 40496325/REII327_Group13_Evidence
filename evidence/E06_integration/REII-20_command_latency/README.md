# REII-20 — command latency: dashboard command → crane output (Fri 27 Nov 2026)

Method: magnet driver unplugged (signal only), HV off, dashboard without --rig-port. CH1 = ground-station nRF24 CE (NodeMCU GPIO4, one pulse per transmitted command), CH2 = MAG_PWM A1.22 (J7.5, 15 kHz: 10 % = release, 99 % = on). Trigger: CH2 pulse width > 30 µs (first "on" pulse), 10 ms/div. Click "Energise magnet"; Δt = last CE pulse before the change → first wide pulse. 30 trials.

Result: see REII-20_trials_stats.md and REII-20_trials.png (limit 50 ms, ICD / R5.1).

Notes for the report:
- At 12.5 kS/s the 15 kHz PWM aliases on screen (the "bursts" before the trigger and the dips after it); only the change from narrow to wide pulses is read.
- The CE line shows when a frame was sent, not which frame carried the magnet command. Δt is measured from the last transmission before the output changed, i.e. the shortest path; the 12–17 ms spread fits the crane applying a received command on its next control tick.
