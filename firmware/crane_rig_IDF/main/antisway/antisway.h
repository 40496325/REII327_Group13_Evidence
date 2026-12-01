// =============================================================================
// antisway.h - v5.4.0: open-loop anti-sway for the trolley (REII SoW item 4,
//              general requirement 3: sway <= 5 deg during transport)
// =============================================================================
// Where it sits (trolley task, 100 Hz, every trolley_cmd from the dashboard OR the
// Auto sequence goes through it):
//
//   trolley_cmd %  -> [1] acceleration limit  -> [2] input shaper  -> trolley speed loop
//                     a <= accel_max_mm_s2       ZV / ZVD impulses     (its own 1 m/s2 ramp
//                     (quasi-static sway         spaced at the sway     is never the active
//                      angle = atan(a/g))        period T                limit any more)
//
//   [1] With a shaped command the peak sway angle is the quasi-static one,
//       theta = atan(a / g), so a <= 0.70 m/s2 gives <= 4.1 deg (5 deg allowed).
//       An UNshaped acceleration step swings the load to twice that.
//   [2] T = 2 pi sqrt(L / g). The pendulum length L follows the hook height in real
//       time: L = rope_top_mm + (max_height_mm - hook height). Before Zero Position the
//       hook height is unknown, so L = rope_top_mm (hook up, the travel position).
//         ZV : 1/2, 1/2       at 0, T/2      (delay T/2)
//         ZVD: 1/4, 1/2, 1/4  at 0, T/2, T   (delay T, insensitive to L errors of +-25 %)
//       Host simulation (sim/ in the v5.4.0 status doc), 1 m/s move, 0.7 m/s2:
//         L error     -50 %   -25 %    0     +25 %  +50 %
//         none   peak 14.3    8.2    10.6    8.2   10.2 deg
//         ZV     peak 10.3    5.1     4.1    4.8    5.8 deg
//         ZVD    peak  7.8    4.3     4.1    4.2    4.6 deg   <- default
//   Stops that must not wait (lost link, soft stop, E-stop, trip, rail limit) BYPASS
//   the shaper: the history is cleared and the trolley's fast-stop ramp acts at once.
//
// A pendulum model driven by the trolley's speed set-point gives an ESTIMATED sway
// angle for telemetry (Table 34 byte 24, badge "modelled" on the dashboard). There is
// no angle sensor (SoW 4: open loop, no IMU).
//
// Console (COM12):  SWAY [STATUS] | SWAY L <mm> | SWAY T <s> [hook_mm] |
//                   SWAY SHAPER <OFF|ZV|ZVD> | SWAY ACCEL <mm/s2> | SWAY CLEAR
//   L / T / SHAPER are kept in NVS (REII-50: time 10 periods, SWAY T <T>).
// =============================================================================
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { AS_SHAPER_OFF = 0, AS_SHAPER_ZV = 1, AS_SHAPER_ZVD = 2 } as_shaper_t;

typedef struct {
    bool enabled;                 // false = pass-through (still accel-limited)
    as_shaper_t shaper;           // default shaper (NVS overrides)
    float accel_max_mm_s2;        // [1] acceleration limit of the shaped command
    float sway_limit_deg;         // general requirement 3 (design check + Auto ramp choice)
    float rope_top_mm;            // L with the hook at max_height_mm (ASSUMED until REII-50; NVS overrides)
    float max_height_mm;          // hook height at the top (Auto lift height)
    float rope_min_mm, rope_max_mm;   // clamp for L
    bool track_hoist;             // L follows the hoist estimate once the hoist is zeroed
    float v_max_mm_s;             // trolley 100 % = this speed
    float tick_s;                 // call period of antisway_step() (trolley task: 0.01 s)
    float model_damping;          // damping ratio of the pendulum MODEL (telemetry only)
} antisway_cfg_t;

typedef struct {
    bool enabled;
    as_shaper_t shaper;
    bool busy;                    // shaped output still differs from the input (shaping in progress)
    bool tracking;                // L currently follows the hoist estimate
    bool stored;                  // rope_top_mm came from NVS (measured, SWAY L / SWAY T)
    bool approach_cap;            // the input was capped ahead of a slow zone (set by the trolley)
    float rope_top_mm;
    float L_mm;                   // pendulum length in use
    float T_s;                    // sway period in use
    float delay_s;                // shaper length (last impulse)
    float mean_delay_s;           // average delay of the shaped command (sum A_i t_i)
    float accel_max_mm_s2;
    float in_pct, lim_pct, out_pct;
    float angle_deg;              // pendulum-model estimate
    float angle_peak_deg;         // largest |angle| since the last SWAY STATUS / move start
    float pred_peak_deg;          // design check: atan(a_max / g) (x2 without a shaper)
} antisway_status_t;

/** Hook height source: returns true and the hook height (mm, 0 = ground) when the hoist
 *  position is known (zeroed). Set by main.c (drive estimate); NULL = always unknown. */
typedef bool (*antisway_hook_fn)(float *hook_mm);

void antisway_init(const antisway_cfg_t *cfg, antisway_hook_fn hook);

/** One tick (cfg.tick_s): input = requested trolley command (signed %, after deadband /
 *  clamps), returns the shaped command (signed %). Called by the trolley task only. */
float antisway_step(float in_pct);

/** Clear the history at once (fast stop: lost link, soft stop, E-stop, trip, rail limit,
 *  test mode). The next output is 0. */
void antisway_reset(void);

/** Pendulum model input: the trolley's signed speed set-point (mm/s), every tick. */
void antisway_model(float v_mm_s);

/** Trolley tells whether it capped the input ahead of a slow zone (telemetry flag). */
void antisway_set_approach_cap(bool on);

float antisway_L_m(void);
float antisway_T_s(void);
float antisway_delay_s(void);         // last impulse time (ZV T/2, ZVD T, OFF 0)
float antisway_mean_delay_s(void);    // extra stopping distance = v x this
float antisway_accel_max_mm_s2(void);
bool antisway_shaping(void);          // shaper on (not OFF / disabled)

/** Auto mode (period-matched ramps): the ramp time for a move at v_mm_s. It is the
 *  smallest whole number n of sway periods with ramp >= min_ramp_s, acceleration
 *  <= accel_max_mm_s2 and an UNshaped peak angle atan(2 a / g) <= sway_limit_deg (so
 *  the limit holds even with SWAY SHAPER OFF). Returns the ramp in s, n in *n_out. */
float antisway_auto_ramp_s(float v_mm_s, float min_ramp_s, int *n_out);

void antisway_get_status(antisway_status_t *out);

/** Telemetry bytes 19..24 (ICD Rev B item 10). */
uint8_t antisway_tlm_flags(void);
void antisway_print(const char *tag);
void antisway_command(const char *a1, const char *a2, const char *a3);

// Table 34 byte 19 (sway_flags)
#define AS_TLM_SHAPER_ON    0x01
#define AS_TLM_SHAPER_ZVD   0x02
#define AS_TLM_SHAPING      0x04
#define AS_TLM_L_TRACKS     0x08
#define AS_TLM_L_MEASURED   0x10
#define AS_TLM_APPROACH_CAP 0x20

#ifdef __cplusplus
}
#endif
