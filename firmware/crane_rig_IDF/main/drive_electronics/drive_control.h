// =============================================================================
// drive_control.h - hoist drive (EEII 1 VFD, ICD IF6.0 + brake IF15.0) on the crane MCU
// =============================================================================
// Added with the drive electronics firmware (Increment 4, 17 Nov 2026).
//
// What it does
//   * Takes hoist_cmd (Table 33 byte 5, -100..+100 %, + = up) from every MOVE
//     frame the dashboard sends and turns it into the VFD signals:
//       J7.8 / J7.7 / J7.6  VFD_SPWM_A/B/C   3-phase SPWM, 10 kHz carrier (drive_spwm.c)
//       J3.4 (MCP GPA1)     DRV_EN_LOGIC     HIGH = DC-bus IGBT on (EEII 1)
//       J4.8 (MCP GPB5)     HOIST_BRAKE      LOW = brake APPLIED (engaged), HIGH = released
//                                            (verified on the rig, v5.4.0; brake_release_high = true)
//   * Reads the drive's inputs:
//       J3.5 (MCP GPA2)     DRV_FAULT_IN     -> Table 34 fault b6 (VFD fault)
//       (VFD current: wiring doc J6.7 = AN2 analog, not read yet - C4. The optional
//        digital overcurrent input below is OFF: J3.8 is a spare pin in the wiring doc.)
//   * Runs the start / stop / reverse sequence in its own 100 Hz task:
//
//       IDLE --cmd!=0--> STARTING: DRV_EN on, SPWM at f_start, wait brake delay
//            --> brake released --> RUN: ramp f towards |cmd| * f_max, V/f amplitude
//       RUN --cmd 0 / direction change / lost link / soft stop--> STOPPING:
//            ramp down to f_start, clamp the brake, wait brake delay,
//            SPWM idle, DRV_EN off --> (direction change) REVERSE_DWELL --> IDLE
//       any state --fault input--> FAULT: everything off at once, latched
//            until RESET (dashboard Reset button = Table 33 b1, or DRIVE RESET)
//
//   * Console test modes (typed on COM12, see drive_command()), for measuring
//     one phase at a time with external instruments. The dashboard is ignored
//     while a test mode is active; DRIVE STOP hands control back.
//
// All assumed values (frequencies, V/f, ramps, input polarities, pins) are set
// in main.c, start_drive_electronics(), each marked ASSUMED / ADJUST HERE.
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
    // --- SPWM outputs (drive_spwm.c) ---
    int spwm_gpio_a, spwm_gpio_b, spwm_gpio_c;
    uint32_t carrier_hz;
    bool opto_inverts;
    int idle_in_level;
    float duty_min, duty_max;

    // --- DRV_EN output (MCP23017 port A) ---
    int drv_en_bit;                 // GPA1 = J3.4
    bool drv_en_active_high;

    // --- Hoist brake output (MCP23017 port B) ---
    bool brake_enabled;
    int brake_bit;                  // GPB5 = J4.8
    bool brake_release_high;        // true: J4.8 HIGH = brake released, LOW = applied (final, v5.4.0)
    uint32_t brake_delay_ms;        // motor energised this long before the brake opens / after it closes

    // --- Inputs (MCP23017 port A) ---
    bool fault_enabled;
    int fault_bit;                  // GPA2 = J3.5
    int fault_active_level;
    bool fault_pullup;
    bool oc_enabled;
    int oc_bit;                     // optional digital overcurrent input (off by default)
    int oc_active_level;
    bool oc_pullup;

    // --- Motion profile ---
    float f_max_hz;                 // frequency at |hoist_cmd| = 100 %
    float f_start_hz;               // lowest running frequency
    float f_base_hz;                // V/f base: m reaches m_max here
    float m_max;                    // modulation index at f_base
    float m_boost;                  // minimum modulation index (low-speed boost)
    float ramp_hz_s;                // normal acceleration / deceleration
    float stop_ramp_hz_s;           // lost link / soft stop deceleration
    uint32_t reverse_dwell_ms;      // standstill time before the phases are swapped
    int cmd_deadband_pct;           // |hoist_cmd| below this = 0
    bool up_is_abc;                 // true: UP = A-B-C, DOWN = A-C-B
    uint32_t link_timeout_ms;       // no MOVE frame for this long = stop (ICD 500 ms)
    float hoist_mm_s_at_fmax;       // telemetry estimate: hoist speed at f_max

    // --- VFD current (v5.1): EEII 1 analog voltage on J6.7 = ADS1220 AIN2 (shared ADC) ---
    bool cur_enabled;
    uint8_t cur_adc_channel;        // 2 = AIN2 = J6.7
    uint32_t cur_period_ms;         // shared-ADC read period
    uint32_t cur_window_ms;         // v5.4.1: fast-burst length for the RMS (whole drive periods when running)
    bool cur_ac;                    // v5.4.1: sensor on a VFD phase lead -> current = AC RMS (DC part ignored)
    float cur_avdd_v;               // ADC reference (AVDD)
    float cur_zero_v;               // sensor output at 0 A
    float cur_v_per_a;              // sensor slope (V per A)
    bool cur_auto_zero;             // follow the 0 A voltage while the drive is off (DRV_EN disabled > 2 s)
    float oc_trip_a;                // overcurrent trip level ...
    uint32_t oc_trip_ms;            // ... held this long -> fault b0, latched until Reset

    // --- Physical E-stop (v5.1, safety/estop.c) ---
    bool estop_enabled;             // estop_active() stops the drive at once, latched until Reset

    // --- Hoist travel limits from the position ESTIMATE (v5.0) ---
    bool hoist_limits;              // armed by Zero Position (hook at the bottom = 0 mm)
    float hoist_stroke_mm;          // top limit
    float hoist_limit_margin_mm;    // stop this far before each end (stopping distance)
} drive_cfg_t;

typedef struct {
    bool present;                   // drive_start() succeeded
    bool test_mode;                 // console test mode active
    const char *state;              // IDLE / STARTING / RUN / STOPPING / REVERSE_DWELL / FAULT / TEST
    bool drv_en;
    bool brake_released;
    float freq_hz;                  // applied sine frequency, 0 when not switching
    float m;                        // applied modulation index
    int dir;                        // +1 up, -1 down, 0 stopped
    float speed_pct;                // signed, freq / f_max * 100
    float hoist_vel_mm_s;           // estimate for Table 34 bytes 8-9
    uint8_t fault_flags;            // ICD_FAULT_VFD_OVERCURRENT / ICD_FAULT_VFD (latched)
    float hoist_pos_mm;             // ESTIMATE: integrated hoist_vel_mm_s, 0 = Zero Position
    bool limits_armed;              // hoist limits active (after Zero Position)
    bool zeroed;                    // v5.4.0: Zero Position done since boot (hoist_pos_mm is a height)
    int at_limit;                   // +1 top limit, -1 bottom limit, 0 none
    bool current_valid;             // VFD current reading fresh
    float vfd_current_a;            // |I| from J6.7 (0 if not valid)
    float vfd_sensor_v;             // mean sensor voltage over the last burst (0 A point when no DC flows)
    float vfd_ac_v;                 // v5.4.1: AC RMS of the sensor voltage over the last burst (noise included)
    bool estop_latched;             // E-stop pressed since the last Reset
} drive_status_t;

/** Configure the pins (all outputs safe: SPWM idle, DRV_EN off, brake clamped)
 *  and start the drive task. Needs mcp_shared_init() first for DRV_EN / brake /
 *  inputs; without the MCP23017 only the SPWM pins are driven. */
esp_err_t drive_start(const drive_cfg_t *cfg);

/** A Table 33 MOVE frame arrived (called from the radio task). */
void drive_on_move(const icd_downlink_t *cmd, int64_t now_us);

/** Console: DRIVE [sub] [arg1] [arg2] (already upper-case). */
void drive_command(const char *sub, const char *a1, const char *a2);

/** One machine-readable status line: RIG,<tag>,... */
void drive_print(const char *tag);

void drive_get_status(drive_status_t *out);

#ifdef __cplusplus
}
#endif
