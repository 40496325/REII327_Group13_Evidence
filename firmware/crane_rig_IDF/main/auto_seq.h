// auto_seq.h - v5.3.0: Auto mode (ICD Table 33 mode_flags b2) on the crane MCU.
//
// Decision 21 Nov (REII, from SysRS + REII SoW items 4-5 + ICD): one pick-and-place cycle
// with no obstacles, started from the dashboard's "Auto mode" switch:
//
//   CHECK     hook on the ground at the pick-up point, trolley zeroed, no fault / E-stop
//   GRIP      magnet ON, wait until the magnet reports "holding" (Table 34 byte 15 = 1)
//   LIFT      hoist up to max_height_mm (position ESTIMATE from the drive)
//   TRAVEL    trolley to drop_mm with an anti-sway profile: linear speed ramps lasting a
//             whole number of sway periods T = 2 pi sqrt(L / g), so the load does not swing;
//             v5.4.0: n chosen for the 5 deg limit (antisway_auto_ramp_s), and the command
//             also passes the ZVD shaper in the trolley task (braking starts T/2 x v earlier)
//   SETTLE    wait one sway period
//   LOWER     hoist down to the ground; release only once the load cell confirms the
//             weight is on the ground (general requirement 4)
//   RELEASE   magnet OFF, wait release_ms
//   RAISE     empty hook back up to max_height_mm
//   DONE
//
// The sequence replaces trolley_cmd / hoist_cmd / magnet_state of the dashboard frames
// while it runs; every safety interlock in the drive / trolley / magnet modules still
// applies. It needs the dashboard frames to keep coming (they carry the Auto flag), so a
// lost link stops it. Switching Auto off, Soft stop, Hold brake, the E-stop, a fault or a
// lost link ABORTS it: motion stops, the magnet stays as it is (the load is never dropped)
// until the operator switches the magnet on the dashboard.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "icd_frames.h"

typedef struct {
    bool enabled;
    float pick_mm;              // trolley position of the pick-up point (after Zero Position)
    float drop_mm;              // trolley position of the drop-off point
    float reach_mm;             // furthest point the trolley reaches at full speed (before its slow zone /
                                //   end limit); a drop_mm beyond it is clamped with a warning
    float pick_tol_mm;          // start only within this distance of pick_mm
    float max_height_mm;        // lift to this hook height (0 = on the ground)
    float ground_tol_mm;        // start only with |hoist position| below this
    float rope_top_mm;          // v5.4.0: not used - L / T come from antisway (SWAY L / SWAY T, NVS)
    float min_ramp_s;           // speed ramps last at least this long (v5.4.0: 2.4 s, report A3)
    int travel_pct;             // cruise speed, % of v_max (100 % = 1 m/s)
    int creep_pct;              // final approach / correction speed
    float pos_tol_mm;           // trolley stop tolerance at the drop-off point
    int lift_pct, lower_pct;    // hoist speeds
    int ground_pct;             // hoist speed for the last ground_slow_mm before the ground
    float ground_slow_mm;       // slow down this far above the ground
    float hoist_stop_mm;        // the hoist coasts this far after the command goes to 0
    float ground_extra_mm;      // keep lowering at most this far below 0 looking for the ground
    float ground_frac;          // weight on the ground: load below this fraction of the lifted load
    float ground_min_kg;        // ... or below this many kg
    uint32_t grip_timeout_ms;   // magnet must report "holding" within this time
    uint32_t release_ms;        // wait after magnet OFF before lifting the empty hook
    uint32_t link_gap_ms;       // frames further apart than this = lost link -> abort
} auto_cfg_t;

void auto_seq_init(const auto_cfg_t *cfg);

/** Called by rf_link for every dashboard MOVE frame, before it is dispatched: runs the
 *  sequence and, while it is active (or holding the magnet after it), rewrites the
 *  frame's trolley_cmd / hoist_cmd / magnet_state in place. */
void auto_seq_apply(icd_downlink_t *cmd, int64_t now_us);

bool auto_seq_active(void);
void auto_seq_print(const char *tag);
void auto_seq_command(const char *a1);
