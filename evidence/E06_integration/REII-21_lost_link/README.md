# REII-21 — lost link to safe hold (Fri 27 Nov 2026, HV off)

Method: hoist at 50 % from the dashboard (SPWM running, motor unpowered). CH1 = ground-station nRF24 CE (NodeMCU GPIO4, one pulse per command), CH2 = hoist brake A1.5 (HIGH released, LOW applied). Trigger CH2 falling 1.68 V, 200 ms/div. Unplug the ground-station USB; Δt = last CE pulse → brake LOW. Crane: 500 ms link timeout, drive ramp-down (stop 100 Hz/s), 50 ms brake delay, then brake applied; wireless fault (b7) latched until Reset.

Result: see REII-21_trials_stats.md and REII-21_trials.png (limit 1500 ms). Every trial applied the brake.

Note: at 625 S/s a CE pulse (~10 µs) can fall between samples, so the true last command may be slightly later than the last pulse drawn; that makes the measured Δt conservative (longer), never shorter.
