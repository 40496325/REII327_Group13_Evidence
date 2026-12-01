// auto_seq.c - v5.3.0: Auto mode pick-and-place sequence. See auto_seq.h.
// v5.4.0: travel ramps from antisway_auto_ramp_s() (n periods, 5 deg limit), braking point moved
//         earlier by the shaper's mean delay, TAIL phase while the shaped command finishes.
#include "auto_seq.h"
#include "antisway.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rig_config.h"
#include "estop.h"
#include "loadcell.h"
#if RIG_ENABLE_DRIVE
#include "drive_control.h"
#endif
#if RIG_ENABLE_TROLLEY
#include "trolley_control.h"
#endif
#if RIG_ENABLE_MAGNET
#include "magnet_control.h"
#endif

typedef enum { A_IDLE, A_GRIP, A_LIFT, A_TRAVEL, A_SETTLE, A_LOWER, A_RELEASE, A_RAISE, A_DONE, A_ABORTED } astate_t;
static const char *A_NAME[] = {"IDLE", "GRIP", "LIFT", "TRAVEL", "SETTLE", "LOWER", "RELEASE", "RAISE", "DONE", "ABORTED"};
typedef enum { TP_ACC, TP_CRUISE, TP_DEC, TP_TAIL, TP_FINE } tphase_t;
static const char *TP_NAME[] = {"ACC", "CRUISE", "DEC", "TAIL", "FINE"};

static struct {
    auto_cfg_t cfg;
    bool init;
    astate_t st;
    int64_t st_us, last_us, start_us;
    bool prev_flag;
    // outputs
    int trolley_pct, hoist_pct;
    bool magnet;
    bool mag_hold;            // after an abort: keep the magnet ON until the dashboard sends ON once
    // travel profile
    tphase_t tp;
    int64_t tp_us;
    float v_mm_s, ramp_s, sway_s, dir, drop_eff;
    float lead_mm;            // v5.4.0: brake this much earlier (shaper mean delay x speed)
    int n_periods;
    int stopped_n;
    // hoist
    bool hoist_cmd_zero;      // command already 0, waiting for the drive to stop
    float carried_kg;
    int ground_n, hold_n;
    char reason[96];
} a;

// -----------------------------------------------------------------------------
// Inputs (each module optional)
// -----------------------------------------------------------------------------
typedef struct {
    bool have_t, have_h, have_m, have_l;
    float t_pos, t_vel;
    bool t_zeroed, t_bad;
    float h_pos;
    bool h_idle, h_bad;
    uint8_t m_status;
    bool l_valid;
    float kg;
} inputs_t;

static void read_inputs(inputs_t *in)
{
    memset(in, 0, sizeof(*in));
#if RIG_ENABLE_TROLLEY
    trolley_status_t ts;
    trolley_get_status(&ts);
    if (ts.present) {
        in->have_t = true;
        in->t_pos = ts.pos_mm;
        in->t_vel = ts.vel_mm_s;
        in->t_zeroed = ts.zeroed;
        in->t_bad = ts.trip || ts.encoder_fault || ts.estop_latched;
    }
#endif
#if RIG_ENABLE_DRIVE
    drive_status_t ds;
    drive_get_status(&ds);
    if (ds.present) {
        in->have_h = true;
        in->h_pos = ds.hoist_pos_mm;
        in->h_idle = !strcmp(ds.state, "IDLE");
        in->h_bad = ds.fault_flags != 0 || ds.estop_latched || !strcmp(ds.state, "FAULT");
    }
#endif
#if RIG_ENABLE_MAGNET
    magnet_status_t ms;
    magnet_get_status(&ms);
    in->have_m = true;
    in->m_status = ms.status;
#endif
#if RIG_ENABLE_LOADCELL
    loadcell_status_t ls;
    loadcell_get(&ls);
    in->have_l = ls.valid && !ls.saturated;
    in->l_valid = in->have_l;
    in->kg = ls.kg;
#endif
}

// -----------------------------------------------------------------------------
static void go(astate_t s, int64_t now, const char *detail)
{
    a.st = s;
    a.st_us = now;
    a.hoist_cmd_zero = false;
    a.ground_n = a.hold_n = a.stopped_n = 0;
    printf("RIG,AUTO,STEP,%s,%s\n", A_NAME[s], detail ? detail : "");
}

static void stop_outputs(void)
{
    a.trolley_pct = 0;
    a.hoist_pct = 0;
}

static void abort_seq(int64_t now, const char *why)
{
    snprintf(a.reason, sizeof(a.reason), "%s", why);
    stop_outputs();
    a.mag_hold = a.magnet;   // never drop a load: keep the magnet as it is
    printf("RIG,AUTO,ABORT,%s - motion stopped, magnet %s%s\n", why, a.magnet ? "kept ON" : "OFF",
           a.magnet ? " until you switch it on the dashboard" : "");
    a.st = A_ABORTED;
    a.st_us = now;
}

static float secs(int64_t from, int64_t to) { return (float)(to - from) / 1e6f; }

static bool start_checks(const inputs_t *in, int64_t now)
{
    char why[96] = "";
    if (!in->have_t || !in->have_h) snprintf(why, sizeof(why), "trolley or hoist drive not running");
    else if (estop_active() || in->t_bad || in->h_bad) snprintf(why, sizeof(why), "fault / E-stop active - Reset first");
    else if (!in->t_zeroed) snprintf(why, sizeof(why), "not zeroed - Zero Position at the pick-up point, hook on the ground");
    else if (fabsf(in->t_pos - a.cfg.pick_mm) > a.cfg.pick_tol_mm)
        snprintf(why, sizeof(why), "trolley at %.0f mm, not at the pick-up point %.0f mm", in->t_pos, a.cfg.pick_mm);
    else if (fabsf(in->h_pos) > a.cfg.ground_tol_mm)
        snprintf(why, sizeof(why), "hook at %.0f mm, not on the ground (0 mm)", in->h_pos);
    if (why[0]) {
        abort_seq(now, why);
        return false;
    }
    return true;
}

// Anti-sway travel profile (v5.4.0). A linear speed ramp that lasts exactly a whole number n
// of sway periods leaves the pendulum with no residual swing; n comes from antisway (5 deg
// limit, accel limit, min_ramp_s) and T from the hook height at the top. The command then
// goes through the ZVD shaper in the trolley task, which delays it by mean_delay on average,
// so the deceleration is started v x mean_delay earlier.
static void travel_begin(const inputs_t *in, int64_t now)
{
    if (a.cfg.reach_mm > 0.0f && a.cfg.drop_mm > a.cfg.reach_mm) {
        printf("RIG,AUTO,WARN,drop-off %.0f mm is past the trolley's slow zone / end limit - using %.0f mm "
               "(set RIG_MODEL_RAIL_MM to the real rail length)\n", a.cfg.drop_mm, a.cfg.reach_mm);
        a.drop_eff = a.cfg.reach_mm;
    } else {
        a.drop_eff = a.cfg.drop_mm;
    }
    const float dist = a.drop_eff - in->t_pos;
    a.dir = dist >= 0 ? 1.0f : -1.0f;
    a.v_mm_s = (float)a.cfg.travel_pct * RIG_MODEL_TROLLEY_MAX_MM_S / 100.0f;
    a.ramp_s = antisway_auto_ramp_s(a.v_mm_s, a.cfg.min_ramp_s, &a.n_periods);
    a.sway_s = antisway_T_s();
    const float md = antisway_mean_delay_s();
    // short move: no cruise (ramp up + ramp down + braking lead must fit)
    if (fabsf(dist) < a.v_mm_s * (a.ramp_s + md)) a.v_mm_s = fabsf(dist) / (a.ramp_s + md);
    a.lead_mm = a.v_mm_s * md;
    a.tp = TP_ACC;
    a.tp_us = now;
    char d[160];
    snprintf(d, sizeof(d), "%.0f mm at %.0f mm/s, ramps %.2f s = %d x sway period %.2f s (L %.2f m), %.2f m/s2, "
             "shaper %s (brake %.0f mm early)", fabsf(dist), a.v_mm_s, a.ramp_s, a.n_periods, a.sway_s, antisway_L_m(),
             a.v_mm_s / a.ramp_s / 1000.0f, antisway_shaping() ? "on" : "OFF", a.lead_mm);
    go(A_TRAVEL, now, d);
    a.tp = TP_ACC;
    a.tp_us = now;
}

static int pct_of(float v_mm_s) { return (int)lroundf(v_mm_s * 100.0f / RIG_MODEL_TROLLEY_MAX_MM_S); }

static void travel_step(const inputs_t *in, int64_t now)
{
    const float t = secs(a.tp_us, now);
    const float remain = a.dir * (a.drop_eff - in->t_pos);      // > 0 = still to go
    const float brake_mm = a.v_mm_s * a.ramp_s / 2.0f + a.lead_mm; // linear ramp to 0 + shaper delay (v5.4.0)
    float v = 0.0f;
    switch (a.tp) {
    case TP_ACC:
        v = a.v_mm_s * fminf(1.0f, t / a.ramp_s);
        if (t >= a.ramp_s) {
            a.tp = remain <= brake_mm + a.v_mm_s * 0.05f ? TP_DEC : TP_CRUISE;
            a.tp_us = now;
        }
        break;
    case TP_CRUISE:
        v = a.v_mm_s;
        if (remain <= brake_mm + a.v_mm_s * 0.05f) {
            a.tp = TP_DEC;
            a.tp_us = now;
        }
        break;
    case TP_DEC:
        v = a.v_mm_s * fmaxf(0.0f, 1.0f - t / a.ramp_s);
        if (t >= a.ramp_s) {
            a.tp = TP_TAIL;
            a.tp_us = now;
        }
        break;
    case TP_TAIL:   // v5.4.0: command is 0; the shaped command reaches 0 one shaper length later
        v = 0.0f;
        if (t >= antisway_delay_s() + 0.2f && fabsf(in->t_vel) < 20.0f) {
            a.tp = TP_FINE;
            a.tp_us = now;
            printf("RIG,AUTO,TRAVEL,ramp done at %.0f mm (%+.0f mm from the drop-off point)\n", in->t_pos, -remain);
        } else if (t > antisway_delay_s() + 3.0f) {
            a.tp = TP_FINE;   // trolley speed not reading 0 (encoder?) - carry on, FINE checks again
            a.tp_us = now;
        }
        break;
    case TP_FINE: {
        const float creep = (float)a.cfg.creep_pct * RIG_MODEL_TROLLEY_MAX_MM_S / 100.0f;
        if (fabsf(remain) > a.cfg.pos_tol_mm) {
            a.stopped_n = 0;
            v = remain > 0 ? creep : -creep;
        } else if (fabsf(in->t_vel) < 20.0f && ++a.stopped_n >= 3) {
            char d[64];
            snprintf(d, sizeof(d), "trolley at %.0f mm, waiting one sway period %.2f s", in->t_pos, a.sway_s);
            go(A_SETTLE, now, d);
        }
        break;
    }
    }
    a.trolley_pct = pct_of(a.dir * v);   // v < 0 only in FINE (overshoot: back up)
}

// -----------------------------------------------------------------------------
void auto_seq_init(const auto_cfg_t *cfg)
{
    memset(&a, 0, sizeof(a));
    a.cfg = *cfg;
    a.init = true;
    int n = 0;
    const float r = antisway_auto_ramp_s((float)cfg->travel_pct * RIG_MODEL_TROLLEY_MAX_MM_S / 100.0f, cfg->min_ramp_s, &n);
    printf("RIG,AUTO,ready=%d,pick=%.0f mm,drop=%.0f mm,max_height=%.0f mm,travel=%d %%,ramps=%.2f s (%d x T %.2f s at "
           "L %.2f m, hook at the top)\n",
           cfg->enabled, cfg->pick_mm, cfg->drop_mm, cfg->max_height_mm, cfg->travel_pct, r, n, antisway_T_s(),
           antisway_L_m());
}

bool auto_seq_active(void) { return a.st != A_IDLE && a.st != A_DONE && a.st != A_ABORTED; }

void auto_seq_apply(icd_downlink_t *cmd, int64_t now)
{
    if (!a.init || !a.cfg.enabled) return;
    const bool flag = (cmd->mode_flags & ICD_MODE_AUTO) != 0;
    const bool gap = a.last_us && (now - a.last_us) > (int64_t)a.cfg.link_gap_ms * 1000;
    a.last_us = now;
    inputs_t in;
    read_inputs(&in);

    // Start on the rising edge of the dashboard's Auto switch.
    if (flag && !a.prev_flag && !auto_seq_active()) {
        a.reason[0] = '\0';
        a.magnet = false;
        a.mag_hold = false;
        a.start_us = now;
        if (start_checks(&in, now)) go(A_GRIP, now, "magnet ON, waiting for 'holding'");
    }
    a.prev_flag = flag;

    if (auto_seq_active()) {
        // Abort conditions
        if (!flag) abort_seq(now, "Auto switched off");
        else if (gap) abort_seq(now, "radio link lost");
        else if (cmd->mode_flags & (ICD_MODE_SOFT_STOP | ICD_MODE_HOLD_BRAKE)) abort_seq(now, "Soft stop / Hold brake");
        else if (estop_active() || in.t_bad || in.h_bad) abort_seq(now, "fault / E-stop");
    }

    const float t = secs(a.st_us, now);
    switch (a.st) {
    case A_GRIP:
        a.magnet = true;
        stop_outputs();
        if (!in.have_m) {
            go(A_LIFT, now, "no magnet module - lifting");
        } else if (in.m_status == 1) {
            if (++a.hold_n >= 3) go(A_LIFT, now, "holding - lifting");
        } else {
            a.hold_n = 0;
            if (t * 1000.0f > (float)a.cfg.grip_timeout_ms) abort_seq(now, "magnet not 'holding' in time (plate under the magnet?)");
        }
        break;
    case A_LIFT:
    case A_RAISE:
        if (!a.hoist_cmd_zero && in.h_pos < a.cfg.max_height_mm - a.cfg.hoist_stop_mm) {
            a.hoist_pct = a.cfg.lift_pct;
        } else {
            a.hoist_pct = 0;
            a.hoist_cmd_zero = true;
            if (in.h_idle) {
                if (a.st == A_LIFT) {
                    a.carried_kg = in.l_valid ? in.kg : 0.0f;
                    printf("RIG,AUTO,LIFT,hook at %.0f mm, load %.2f kg\n", in.h_pos, a.carried_kg);
                    travel_begin(&in, now);
                } else {
                    char d[64];
                    snprintf(d, sizeof(d), "cycle %.1f s", secs(a.start_us, now));
                    go(A_DONE, now, d);
                }
            }
        }
        if (t > 3.0f * a.cfg.max_height_mm / 40.0f + 10.0f) abort_seq(now, "hoist did not reach the height (overload? drive?)");
        break;
    case A_TRAVEL:
        travel_step(&in, now);
        if (t > fabsf(a.drop_eff - a.cfg.pick_mm) / 100.0f + 4.0f * a.ramp_s + 2.0f * antisway_delay_s() + 20.0f)
            abort_seq(now, "trolley did not reach the drop-off point (rail limit? encoder?)");
        break;
    case A_SETTLE:
        a.trolley_pct = 0;
        if (t >= a.sway_s) go(A_LOWER, now, "lowering to the ground");
        break;
    case A_LOWER: {
        const bool can_confirm = in.l_valid && a.carried_kg >= 2.0f * a.cfg.ground_min_kg;
        const bool on_ground = can_confirm ? in.kg < fmaxf(a.carried_kg * a.cfg.ground_frac, a.cfg.ground_min_kg)
                                           : in.h_pos <= 0.0f;
        a.ground_n = on_ground ? a.ground_n + 1 : 0;
        if (!a.hoist_cmd_zero && a.ground_n < 3 && in.h_pos > -a.cfg.ground_extra_mm) {
            a.hoist_pct = -(in.h_pos > a.cfg.ground_slow_mm ? a.cfg.lower_pct : a.cfg.ground_pct);
        } else {
            a.hoist_pct = 0;
            if (!a.hoist_cmd_zero) {
                a.hoist_cmd_zero = true;
                if (a.ground_n < 3) {
                    abort_seq(now, "weight not on the ground after lowering below 0 (hoist estimate off?)");
                    break;
                }
                printf("RIG,AUTO,LOWER,on the ground at %.0f mm (%s, load %.2f kg)\n", in.h_pos,
                       can_confirm ? "load cell confirmed" : "by position only - load too small to confirm", in.kg);
            }
            if (in.h_idle) go(A_RELEASE, now, "magnet OFF");
        }
        if (t > 3.0f * a.cfg.max_height_mm / 40.0f + 10.0f) abort_seq(now, "hoist did not reach the ground");
        break;
    }
    case A_RELEASE:
        a.magnet = false;
        stop_outputs();
        if (t * 1000.0f >= (float)a.cfg.release_ms) go(A_RAISE, now, "raising the empty hook");
        break;
    default:
        break;
    }

    // Outputs
    if (auto_seq_active()) {
        cmd->trolley_cmd = (int8_t)(a.trolley_pct > 100 ? 100 : (a.trolley_pct < -100 ? -100 : a.trolley_pct));
        cmd->hoist_cmd = (int8_t)a.hoist_pct;
        cmd->magnet_state = a.magnet ? 1 : 0;
    } else if (a.mag_hold) {
        if (cmd->magnet_state) {
            a.mag_hold = false;   // the operator has the magnet ON on the dashboard: hand over
            printf("RIG,AUTO,MAGNET,dashboard has the magnet ON - control handed back\n");
        } else {
            cmd->magnet_state = 1;
        }
    }
}

void auto_seq_print(const char *tag)
{
    printf("RIG,%s,enabled=%d,state=%s,travel=%s,trolley_cmd=%d,hoist_cmd=%d,magnet=%d,mag_hold=%d,carried_kg=%.2f,"
           "sway_s=%.2f,ramp_s=%.2f,n=%d,lead_mm=%.0f,v_mm_s=%.0f,pick=%.0f,drop=%.0f,max_height=%.0f,reason=%s\n",
           tag, a.cfg.enabled, A_NAME[a.st], a.st == A_TRAVEL ? TP_NAME[a.tp] : "-", a.trolley_pct, a.hoist_pct, a.magnet,
           a.mag_hold, a.carried_kg, a.sway_s, a.ramp_s, a.n_periods, a.lead_mm, a.v_mm_s, a.cfg.pick_mm, a.cfg.drop_mm, a.cfg.max_height_mm,
           a.reason[0] ? a.reason : "-");
}

void auto_seq_command(const char *a1)
{
    if (!a1 || !strcmp(a1, "STATUS")) {
        auto_seq_print("AUTO");
    } else {
        printf("RIG,AUTO,HELP,AUTO [STATUS] - the cycle is started / stopped with the dashboard's Auto mode switch\n");
    }
}
