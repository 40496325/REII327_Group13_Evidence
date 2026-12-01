// =============================================================================
// trolley_control.h - trolley (MCTR 1 lateral movement, ICD IF1.0) on the crane MCU
// =============================================================================
// Added with the trolley firmware (Increment 4, 17 Nov 2026).
//
// What it does
//   * Takes trolley_cmd (Table 33 byte 4, -100..+100 %) from every MOVE frame:
//       sign      -> direction: + = IN1 HIGH / IN2 LOW (FWD), - = IN1 LOW / IN2 HIGH (REV)
//       |cmd| %   -> ENA PWM duty on J7.9 (ICD: duty = |trolley_cmd| %)
//     Which end of the rail "+" is does not matter (MCTR 1 / REII, 17 Nov).
//   * Counts the wheel encoder (J7.12, single channel, rising edges). The sign
//     of each count comes from the commanded direction (ICD Table 15).
//     Position (mm) = counts x pi x wheel diameter / counts per wheel turn.
//   * Sends real trolley_pos / trolley_vel in Table 34 (bytes 2-3, 6-7).
//   * Runs in its own 100 Hz task:
//       IDLE --cmd!=0--> set IN1/IN2 for the direction, ramp ENA duty up
//       RUN  --cmd 0 / lost link / soft stop / rail limit--> ramp duty to 0, IN1=IN2=LOW (coast)
//       direction change: ramp to 0, coast until the encoder shows standstill (and at
//       least reverse_dwell_ms), then the other way
//   * Slow-down zone: within slow_zone_mm of an armed limit, moving towards it, the
//     duty is capped so the trolley can stop inside the margin.
//   * Rail limits (20 m rail): armed after the position is zeroed with the
//     trolley at the end it reaches on a "-" command (dashboard Zero Position =
//     Table 33 b3, or TROLLEY ZERO). Armed: no "+" past rail - margin, no "-"
//     below margin; Table 34 fault b3 (rail limit) while it is stopping it.
//   * Encoder check: driving >= enc_check_min_duty for enc_check_ms with no
//     counts -> Table 34 fault b5 (encoder). Indication only, does not stop.
//   * Console test modes (COM12), see trolley_command(). The dashboard is
//     ignored while a test mode is active; TROLLEY STOP hands control back.
//
// All assumed values are set in main.c, start_trolley(), marked ASSUMED.
// =============================================================================
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "icd_frames.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    // --- Pins (wiring document) ---
    int pwm_gpio;                 // J7.9 = GPIO18
    uint32_t pwm_hz;
    int in1_bit, in2_bit;         // J4.4 = GPB1, J4.5 = GPB2
    bool mirror_in34;
    int in3_bit, in4_bit;         // J4.6 = GPB3, J4.7 = GPB4
    int enc_gpio;                 // J7.12 = GPIO21
    bool enc_pullup;
    bool enc_no_pull;             // v5.4.5: no internal pull (divider 20 k holds the pin low)
    uint32_t enc_glitch_ns;

    // --- Mechanics ---
    float wheel_diameter_mm;
    float counts_per_wheel_rev;
    float rail_length_mm;
    float limit_margin_mm;        // stop this far before each end
    bool soft_limits;             // enforce the rail limits once the position has been zeroed
    float slow_zone_mm;           // within this distance of a limit (moving towards it) ...
    int slow_zone_duty_pct;       // ... the ENA duty is capped at this

    // --- Motion profile ---
    float slew_pct_s;             // ENA duty change rate, normal
    float stop_slew_pct_s;        // ENA duty change rate, lost link / soft stop / rail limit
    int min_run_duty_pct;         // smallest duty applied while moving (0 = duty follows the command)
    int max_duty_pct;             // cap on ENA duty
    int cmd_deadband_pct;         // |trolley_cmd| below this = stop
    uint32_t reverse_dwell_ms;    // coast at least this long before running the other way ...
    uint32_t standstill_ms;       // ... and until the encoder has seen no counts for this long
    uint32_t reverse_max_wait_ms; // give up waiting for standstill after this (encoder missing / noisy)
    uint32_t link_timeout_ms;     // no MOVE frame for this long = stop (ICD 500 ms)

    // --- Encoder check ---
    bool enc_check;
    int enc_check_min_duty_pct;
    uint32_t enc_check_ms;
    bool estop_enabled;           // v5.1: physical E-stop -> ENA 0 %, coast at once, latched until Reset

    // --- v5.2: second motor side + speed control (MCTR 1, 20 Nov) ---
    int pwm_gpio_b;               // J7.4 = GPIO42 -> ENB; -1 = ENB tied to ENA (no speed matching)
    int enc_gpio_b;               // J7.11 = GPIO4 -> motor B encoder; -1 = not fitted
    bool speed_ctrl;              // closed-loop speed per side (needs both of the above)
    float v_max_mm_s;             // dashboard 100 % = this speed
    float v_full_a_mm_s;          // speed of motor A at 100 % duty (feed-forward) ...
    float v_full_b_mm_s;          // ... and of motor B (measure: TROLLEY RUN 100 FWD, read vel_a / vel_b)
    float kp;                     // duty % per mm/s of speed error
    float ki;                     // duty % per (mm/s x s) of speed error
    float k_sync;                 // mm/s set-point correction per mm of position difference A - B
    float accel_mm_s2;            // speed ramp, normal
    float stop_decel_mm_s2;       // speed ramp, lost link / soft stop / rail limit
    float skew_limit_mm;          // |pos A - pos B| above this -> stop, fault b5, latched until Reset
    uint32_t side_silent_ms;      // one encoder silent this long while the other counts -> stop, fault b5
    // --- v5.5.0: breakaway start + running floor (MCTR 1 bench, 26 Nov) ---
    int start_duty_pct;           // a side that is not turning yet starts at this duty ...
    float start_ramp_pct_s;       // ... and ramps up at this rate (to max_duty) until its encoder counts
    int run_floor_pct;            // duty never below this while a side is turning and the set-point > 0
    // ---- v5.5.1 braking (HW-095 fast stop: IN1 = IN2 = HIGH, ENA / ENB PWM = brake strength) ----
    bool brake_enable;            // brake when faster than the set-point, at the end of every stop, E-stop, trip
    float brake_kp;               // brake duty % per mm/s the side is faster than its set-point
    int brake_max_pct;            // brake duty cap (also the final / E-stop brake)
    float brake_band_in_mm_s;     // start braking when faster than v_ref by this ...
    float brake_band_out_mm_s;    // ... drive again when within this of v_ref
    uint32_t brake_still_ms;      // final brake ends when both encoders have been still this long ...
    uint32_t brake_max_ms;        // ... or after this (then coast)
    bool precise_stop;            // manual key release: braked stop at release_decel, no shaped tail
    float release_decel_mm_s2;    // key-release deceleration (stop distance ~ v^2 / 2a)
} trolley_cfg_t;

typedef struct {
    bool present;
    bool test_mode;
    const char *state;            // IDLE / RUN / STOPPING / REVERSE_DWELL / TEST
    int dir;                      // +1 FWD, -1 REV, 0 stopped
    float duty_pct;               // applied ENA duty
    float speed_pct;              // signed duty (Table 34 / model)
    float pos_mm;                 // encoder position since zero
    float vel_mm_s;               // encoder speed, signed by direction
    bool zeroed;                  // position zeroed -> limits armed
    bool rail_limit;              // a rail limit is stopping the trolley
    bool encoder_fault;
    uint32_t enc_total;
    bool estop_latched;           // v5.1
    // v5.2
    bool speed_ctrl;              // two-sided closed-loop speed control active
    float v_ref_mm_s;             // speed set-point (ramped)
    float vel_a_mm_s, vel_b_mm_s; // measured speed per side (magnitude)
    float duty_a_pct, duty_b_pct; // applied ENA / ENB duty
    float skew_mm;                // pos A - pos B since Zero Position / Reset
    bool trip;                    // skew / one-side encoder fault latched (stops the trolley)
    uint32_t enc_total_b;
} trolley_status_t;

esp_err_t trolley_start(const trolley_cfg_t *cfg);
void trolley_on_move(const icd_downlink_t *cmd, int64_t now_us);
void trolley_command(const char *sub, const char *a1, const char *a2);
void trolley_print(const char *tag);
void trolley_get_status(trolley_status_t *out);

#ifdef __cplusplus
}
#endif
