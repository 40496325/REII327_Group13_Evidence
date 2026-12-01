// trolley_control.c - see trolley_control.h
#include "trolley_control.h"
#include "estop.h"          // v5.1

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "trolley_io.h"
#include "antisway.h"     // v5.4.0: acceleration limit + ZV/ZVD shaper on every trolley command

static const char *TAG = "trolley";

#define TICK_MS 10
#define VEL_WINDOW_TICKS 10   // speed measured over 100 ms
#define SC_TICKS 5            // v5.2: speed loop runs every 50 ms
#define REQ_SLOTS 4

typedef enum { ST_IDLE, ST_RUN, ST_STOPPING, ST_TEST } st_t;
static const char *const ST_NAME[] = {"IDLE", "RUN", "STOPPING", "TEST"};

typedef enum { REQ_NONE, REQ_PWM, REQ_RUN, REQ_IN, REQ_STOP, REQ_ZERO, REQ_LIMITS, REQ_RESET } req_type_t;
typedef struct {
    req_type_t type;
    float value;   // duty 0..100 (side A, or both)
    float value_b; // v5.2: duty for side B (PWM with two numbers), -1 = same as A
    int flag;      // direction / IN state / on-off
    int flag2;     // v5.2: RUN = closed-loop SPEED (value in mm/s)
} req_t;

static struct {
    trolley_cfg_t cfg;
    bool present;
    float mm_per_count;
    SemaphoreHandle_t lock;
    StaticSemaphore_t lock_buf;

    // Written by the radio task (under lock)
    icd_downlink_t cmd;
    int64_t cmd_us;
    bool have_cmd;
    bool reset_req, zero_req;
    req_t req[REQ_SLOTS];
    uint8_t req_head, req_count;

    // Trolley task
    st_t st;
    int dir;                 // applied direction
    float duty;              // applied duty, %
    int last_dir;            // direction of the last motion (for counts while coasting)
    int64_t stopped_ms;
    bool waiting_reverse;
    bool fast_stop;
    float pos_mm;
    float vel_mm_s;
    int32_t win_counts;
    int win_ticks;
    bool zeroed;
    bool limits_on;
    bool rail_limit;
    bool encoder_fault;
    bool estop;              // v5.1 latched E-stop
    int64_t no_count_since_ms;
    int64_t last_count_ms;   // last time the encoder counted (standstill detection)
    int test_dir;            // direction the console RUN asked for
    float test_duty;
    // v5.2 two-sided speed control
    bool sc;                 // speed control active (configured + both sides present)
    float pos_a, pos_b;      // per-side position, mm
    int32_t wa, wb;          // counts in the current 50 ms window
    int wticks;
    float va, vb;            // measured speeds, mm/s (magnitude)
    bool vnew;               // a new speed sample is ready
    float v_ref;             // ramped set-point, mm/s
    float ia, ib;            // PI integrators, duty %
    float da, db;            // applied duties, %
    float test_speed;        // TROLLEY SPEED set-point (0 = none)
    int64_t a_silent_ms, b_silent_ms;
    bool trip;               // latched skew / one-side encoder fault
    bool sat_warned;
    float v_cap;             // top-speed cap found this run (0 = none)
    int sat_n;               // consecutive saturated samples
    // v5.5.0 breakaway: a side that is not turning yet gets a duty kick that ramps up until it counts
    bool mv_a, mv_b;         // side turning (encoder counted in the last 50 ms window)
    float kick_a, kick_b;    // breakaway duty, % (0 = not kicking)
    bool squared;            // skew reference re-squared once both sides turned (this run)
    // v5.5.1 braking (HW-095 fast stop: IN1 = IN2 = HIGH, ENA / ENB = brake strength)
    bool braking;            // speed loop is braking (motor faster than the set-point), d.dir kept
    bool full_brake;         // final / E-stop / trip brake: full strength until both encoders are still
    int64_t brake_t0;        // start of the full brake
} d;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

static void go(st_t st)
{
    if (st == d.st) return;
    printf("RIG,TROLLEY,STATE,%s->%s,duty=%.1f,dir=%s,in=%s,pos=%.0f\n", ST_NAME[d.st], ST_NAME[st], d.duty,
           d.dir > 0 ? "FWD" : (d.dir < 0 ? "REV" : "-"), trolley_io_in_name(trolley_io_in()), d.pos_mm);
    d.st = st;
}

static void apply(void)
{
    trolley_io_set_duty(d.duty / 100.0f);
    d.da = d.db = d.duty;
}

static void apply2(float a, float b)
{
    d.da = a;
    d.db = b;
    d.duty = 0.5f * (a + b);
    trolley_io_set_duty2(a / 100.0f, b / 100.0f);
}

// v5.5.0: forget the breakaway state (call whenever the motors stop or a run starts).
static void kick_reset(void)
{
    d.mv_a = d.mv_b = false;
    d.kick_a = d.kick_b = 0.0f;
    d.squared = false;
}

static void coast_now(void)
{
    d.braking = false;      // v5.5.1
    d.full_brake = false;
    kick_reset();
    d.duty = 0.0f;
    d.v_ref = 0.0f;
    d.v_cap = 0.0f;
    d.ia = d.ib = 0.0f;
    apply();
    trolley_io_set_in(TROLLEY_IN_COAST);
    if (d.dir) d.last_dir = d.dir;
    d.dir = 0;
    d.stopped_ms = now_ms();
}

static float slew_to(float from, float to, float rate_pct_s)
{
    const float step = rate_pct_s * (TICK_MS / 1000.0f);
    if (from < to) return fminf(to, from + step);
    return fmaxf(to, from - step);
}

// -----------------------------------------------------------------------------
// v5.5.1 braking. 27 Nov rail run: with ENA 0 % the DC motors free-wheel, so the trolley
// coasted 150-370 mm after a key release and 319 mm (1.85-2.18 s) after an E-stop at
// 0.39 m/s. The HW-095 (L298N) brakes a motor when IN1 = IN2 = HIGH with ENA high
// ("fast motor stop"); a PWM on ENA / ENB sets how hard. IN1/IN2 are shared by both
// sides (IN3/IN4 jumpered), so both sides always drive or brake together.
// -----------------------------------------------------------------------------
static void brake_full(int64_t t)
{
    kick_reset();
    d.v_ref = 0.0f;
    d.v_cap = 0.0f;
    d.ia = d.ib = 0.0f;
    trolley_io_set_in(TROLLEY_IN_BRAKE);
    const float b = (float)d.cfg.brake_max_pct;
    apply2(b, b);
    if (d.dir) d.last_dir = d.dir;   // encoder counts keep the direction of travel
    d.dir = 0;                       // not driven: no encoder-silent / no-count checks while braking
    d.braking = false;
    d.full_brake = true;
    d.brake_t0 = t;
}

// Stop at once: full brake (then coast, brake_service) or, with braking off, coast as before.
static void stop_hard(int64_t t)
{
    if (d.cfg.brake_enable) brake_full(t);
    else coast_now();
}

// Ends the full brake once both encoders have been still for brake_still_ms (or after brake_max_ms).
static void brake_service(int64_t t)
{
    if (!d.full_brake) return;
    const int64_t on = t - d.brake_t0;
    const bool still = on >= (int64_t)d.cfg.brake_still_ms && (t - d.last_count_ms) >= (int64_t)d.cfg.brake_still_ms;
    if (still || on >= (int64_t)d.cfg.brake_max_ms) {
        printf("RIG,TROLLEY,BRAKE,%s after %lld ms at %.0f mm - coast\n", still ? "stopped" : "time limit",
               (long long)on, d.pos_mm);
        coast_now();
    }
}

// Would moving in direction dir run past an armed rail limit?
static bool limit_blocks(int dir)
{
    if (!d.cfg.soft_limits || !d.limits_on || !d.zeroed) return false;
    if (dir > 0 && d.pos_mm >= d.cfg.rail_length_mm - d.cfg.limit_margin_mm) return true;
    if (dir < 0 && d.pos_mm <= d.cfg.limit_margin_mm) return true;
    return false;
}

// Distance to the limit the trolley is heading for (armed limits only); large if none.
static float dist_to_limit(int dir)
{
    if (!d.cfg.soft_limits || !d.limits_on || !d.zeroed) return 1e9f;
    if (dir > 0) return (d.cfg.rail_length_mm - d.cfg.limit_margin_mm) - d.pos_mm;
    if (dir < 0) return d.pos_mm - d.cfg.limit_margin_mm;
    return 1e9f;
}

// -----------------------------------------------------------------------------
// v5.2: two-sided speed control. Called every 10 ms while moving.
//   skew    = dir * (pos_A - pos_B)        positive = side A ahead
//   ref_A   = v_ref - K_sync * skew        ref_B = v_ref + K_sync * skew   (mm/s)
//   duty_X  = feed-forward (ref_X / v_full_X) + Kp * (ref_X - v_X) + I_X
// The skew correction acts on the speed set-points, so the integrators help it
// instead of cancelling it. Integrators update on each new 50 ms speed sample and
// stop when the duty is saturated (anti-windup). If one side is at full duty and
// still slower than the set-point, the set-point is lowered to that side's speed
// (the weaker motor sets the top speed) instead of letting the other side run ahead.
// -----------------------------------------------------------------------------
static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void speed_step(float v_tgt, float rate_mm_s2)
{
    const float dt = TICK_MS / 1000.0f;
    if (d.v_cap > 0.0f && v_tgt > d.v_cap) v_tgt = d.v_cap;   // weaker motor's top speed (this run)
    const bool slowing = v_tgt <= 0.0f || v_tgt < d.v_ref - 0.5f;   // v5.5.1: set-point coming down
    if (d.v_ref < v_tgt) {
        // Accelerating: the set-point may lead the SLOWER side by at most 100 mm/s, so a weak or
        // lagging motor holds the ramp back instead of the other side running ahead.
        d.v_ref = fminf(fminf(v_tgt, d.v_ref + rate_mm_s2 * dt), fmaxf(fminf(d.va, d.vb) + 100.0f, 100.0f));
    } else {
        d.v_ref = fmaxf(v_tgt, d.v_ref - rate_mm_s2 * dt);
    }
    if (d.v_ref <= 0.0f) {
        d.v_ref = 0.0f;
        apply2(0.0f, 0.0f);
        return;
    }
    const float maxd = (float)d.cfg.max_duty_pct;
    const float sk = (float)d.dir * (d.pos_a - d.pos_b);
    const float corr = clampf(d.cfg.k_sync * sk, -0.3f * d.v_ref, 0.3f * d.v_ref);
    const float ra = fmaxf(0.0f, d.v_ref - corr), rb = fmaxf(0.0f, d.v_ref + corr);
    const float ea = ra - d.va, eb = rb - d.vb;

    // v5.5.1 two-quadrant: driving can only add speed, so when the trolley is faster than the
    // set-point (slowing down, stopping, a shaped speed reduction) the motors brake instead of
    // free-wheeling. Hysteresis: brake above v_ref + band_in, drive again below v_ref + band_out.
    if (d.cfg.brake_enable && d.mv_a && d.mv_b && d.squared) {
        const float vm = 0.5f * (d.va + d.vb);
        // Cruise speed wobbles +-40 mm/s (bends, 50 ms windows): brake only while the set-point is
        // coming down, or when clearly too fast (3 x band).
        const bool too_fast = vm > d.v_ref + (slowing ? 1.0f : 3.0f) * d.cfg.brake_band_in_mm_s;
        if (!d.braking && too_fast) {
            d.braking = true;
            trolley_io_set_in(TROLLEY_IN_BRAKE);
        } else if (d.braking && vm < d.v_ref + d.cfg.brake_band_out_mm_s) {
            d.braking = false;
            trolley_io_set_in(d.dir > 0 ? TROLLEY_IN_FWD : TROLLEY_IN_REV);
            d.ia = d.ib = 0.0f;   // the PI restarts from the feed-forward
        }
    } else if (d.braking) {
        d.braking = false;
        trolley_io_set_in(d.dir > 0 ? TROLLEY_IN_FWD : TROLLEY_IN_REV);
    }
    if (d.braking) {
        const float bm = (float)d.cfg.brake_max_pct;
        d.ia = d.ib = 0.0f;
        d.vnew = false;
        apply2(clampf(d.cfg.brake_kp * (d.va - ra), 0.0f, bm), clampf(d.cfg.brake_kp * (d.vb - rb), 0.0f, bm));
        return;
    }
    // v5.5.0 feed-forward: the motors do not turn below ~40-50 % duty (MCTR 1 bench 26 Nov:
    // 25 % stalls, 50 % = ~190 mm/s, 100 % = ~450 mm/s), so it starts at the running floor.
    const float fl = (float)d.cfg.run_floor_pct;
    const float ffa = ra > 0.0f ? fl + (100.0f - fl) * ra / d.cfg.v_full_a_mm_s : 0.0f;
    const float ffb = rb > 0.0f ? fl + (100.0f - fl) * rb / d.cfg.v_full_b_mm_s : 0.0f;
    float ua = ffa + d.cfg.kp * ea + d.ia;
    float ub = ffb + d.cfg.kp * eb + d.ib;

    // v5.5.0 breakaway, per side. Not turning yet: start at start_duty_pct and ramp up (to max_duty)
    // until the encoder counts; then hand over to the PI loop without a jump (integrator preset).
    // A side that stops counting while the set-point is > 0 (stall) is kicked again from its duty.
    const float dt_k = TICK_MS / 1000.0f;
    if (d.vnew && d.mv_a && d.va <= 0.0f) { d.mv_a = false; d.kick_a = fmaxf((float)d.cfg.start_duty_pct, d.da); }
    if (d.vnew && d.mv_b && d.vb <= 0.0f) { d.mv_b = false; d.kick_b = fmaxf((float)d.cfg.start_duty_pct, d.db); }
    if (!d.mv_a && d.va > 0.0f) {
        d.mv_a = true;
        d.ia = clampf(fmaxf(d.kick_a, fl) - (ffa + d.cfg.kp * ea), -50.0f, 50.0f);
        ua = ffa + d.cfg.kp * ea + d.ia;
        d.kick_a = 0.0f;
    }
    if (!d.mv_b && d.vb > 0.0f) {
        d.mv_b = true;
        d.ib = clampf(fmaxf(d.kick_b, fl) - (ffb + d.cfg.kp * eb), -50.0f, 50.0f);
        ub = ffb + d.cfg.kp * eb + d.ib;
        d.kick_b = 0.0f;
    }
    if (!d.mv_a && v_tgt <= 0.0f) {   // stopping: never kick a side that is not turning
        ua = 0.0f;
        d.kick_a = 0.0f;
        d.ia = 0.0f;
    } else if (!d.mv_a) {
        d.kick_a = d.kick_a <= 0.0f ? (float)d.cfg.start_duty_pct : fminf(maxd, d.kick_a + d.cfg.start_ramp_pct_s * dt_k);
        ua = d.kick_a;
        d.ia = 0.0f;
    } else if (ua < fl) {
        ua = fl;   // never below the running floor while turning (it would stall)
    }
    if (!d.mv_b && v_tgt <= 0.0f) {   // stopping: never kick a side that is not turning
        ub = 0.0f;
        d.kick_b = 0.0f;
        d.ib = 0.0f;
    } else if (!d.mv_b) {
        d.kick_b = d.kick_b <= 0.0f ? (float)d.cfg.start_duty_pct : fminf(maxd, d.kick_b + d.cfg.start_ramp_pct_s * dt_k);
        ub = d.kick_b;
        d.ib = 0.0f;
    } else if (ub < fl) {
        ub = fl;
    }
    // Both sides turning for the first time this run: the start-up difference (one side breaking
    // away later) is not real skew - take the current positions as square.
    if (d.mv_a && d.mv_b && !d.squared) {
        d.squared = true;
        d.pos_a = d.pos_b = 0.5f * (d.pos_a + d.pos_b);
    }
    if (d.vnew && d.mv_a && d.mv_b) {
        const float dts = SC_TICKS * TICK_MS / 1000.0f;
        if (!((ua >= maxd && ea > 0.0f) || (ua <= 0.0f && ea < 0.0f))) d.ia = clampf(d.ia + d.cfg.ki * ea * dts, -50.0f, 50.0f);
        if (!((ub >= maxd && eb > 0.0f) || (ub <= 0.0f && eb < 0.0f))) d.ib = clampf(d.ib + d.cfg.ki * eb * dts, -50.0f, 50.0f);
        // Ramp finished, one side flat out and still > 30 mm/s short for 0.3 s: the weaker motor
        // sets the speed. The cap creeps back up (5 mm/s per 50 ms) while neither side is flat out.
        const bool sat_a = ua >= maxd && ea > 30.0f, sat_b = ub >= maxd && eb > 30.0f;
        d.sat_n = (d.v_ref >= v_tgt - 1.0f && (sat_a || sat_b)) ? d.sat_n + 1 : 0;
        if (d.v_cap > 0.0f && ua < maxd - 3.0f && ub < maxd - 3.0f) d.v_cap += 5.0f;
        if (d.sat_n >= 6) {
            d.sat_n = 0;
            const float vs = sat_a ? d.va : d.vb;
            if (!d.sat_warned) {
                d.sat_warned = true;
                printf("RIG,TROLLEY,WARN,motor %s at %d %% duty only reaches %.0f mm/s - top speed limited to it; "
                       "lower v_max_mm_s in main.c\n", sat_a ? "A" : "B", d.cfg.max_duty_pct, vs);
            }
            d.v_cap = fmaxf(vs, 50.0f);
            d.v_ref = d.v_cap;
        }
        d.vnew = false;
    }
    d.vnew = false;   // v5.5.0: consumed every step (also while a side is still breaking away)
    apply2(clampf(ua, 0.0f, maxd), clampf(ub, 0.0f, maxd));
}

// -----------------------------------------------------------------------------
// Encoder: position, speed, encoder check
// -----------------------------------------------------------------------------
static void trip(const char *why)
{
    if (d.trip) return;
    d.trip = true;
    d.encoder_fault = true;   // Table 34 fault b5
    printf("RIG,TROLLEY,TRIP,%s - trolley stopped, fault b5, latched until Reset\n", why);
}

static void update_encoder(int64_t t)
{
    const int32_t na = trolley_io_encoder_delta();
    const int32_t nb = trolley_io_encoder_delta_b();
    if (na > 0 || nb > 0) d.last_count_ms = t;
    const int sign = d.dir ? d.dir : d.last_dir;    // a single channel has no direction of its own
    d.pos_a += (float)(na * sign) * d.mm_per_count;
    d.pos_b += (float)(nb * sign) * d.mm_per_count;
    const int32_t n = d.sc ? (na + nb + 1) / 2 : na;   // trolley = average of the two sides
    d.pos_mm = d.sc ? 0.5f * (d.pos_a + d.pos_b) : d.pos_a;
    d.win_counts += n * sign;

    // v5.2: per-side speed every 50 ms, side checks, skew check.
    d.wa += na;
    d.wb += nb;
    if (++d.wticks >= SC_TICKS) {
        const float win_s = SC_TICKS * TICK_MS / 1000.0f;
        d.va = (float)d.wa * d.mm_per_count / win_s;
        d.vb = (float)d.wb * d.mm_per_count / win_s;
        d.vnew = true;
        if (d.sc) {
            // One side silent while the other clearly moves (>= 10 counts = 1.8 mm in 50 ms) - only
            // while the motors are driven (v5.2.1: an unconnected / floating encoder input counts
            // noise at rest, which tripped the trolley at boot).
            // v5.5.0 (MCTR 1 bench 26 Nov): the motors need up to ~75-100 % duty to break away and do
            // not start together, so a side only counts as "silent" once ITS duty has reached
            // enc_check_min_duty_pct (100 %) - i.e. after the breakaway ramp has run out.
            const float full = (float)d.cfg.enc_check_min_duty_pct - 0.5f;
            const bool drv = d.dir != 0 && !d.braking;   // v5.5.1: not while braking
            if (drv && d.da >= full && d.wa == 0 && d.wb >= 10) { if (!d.a_silent_ms) d.a_silent_ms = t; } else d.a_silent_ms = 0;
            if (drv && d.db >= full && d.wb == 0 && d.wa >= 10) { if (!d.b_silent_ms) d.b_silent_ms = t; } else d.b_silent_ms = 0;
            if (d.a_silent_ms && t - d.a_silent_ms >= (int64_t)d.cfg.side_silent_ms) trip("encoder A (J7.12) silent at full duty while B counts");
            if (d.b_silent_ms && t - d.b_silent_ms >= (int64_t)d.cfg.side_silent_ms) trip("encoder B (J7.11) silent at full duty while A counts");
            // Skew check only while the speed loop is in charge (not in open-loop console tests,
            // which are meant for measuring each motor, ideally with the wheels lifted).
            const bool looping = (d.st == ST_RUN || d.st == ST_STOPPING || (d.st == ST_TEST && d.test_speed > 0.0f)) &&
                                 d.squared;   // v5.5.0: not during the breakaway
            if (looping && d.cfg.skew_limit_mm > 0.0f && fabsf(d.pos_a - d.pos_b) > d.cfg.skew_limit_mm) {   // v5.5.3: 0 = off
                char m[96];
                snprintf(m, sizeof m, "skew %.0f mm (A %.0f, B %.0f) > %.0f mm", d.pos_a - d.pos_b, d.pos_a, d.pos_b,
                         d.cfg.skew_limit_mm);
                trip(m);
            }
        }
        d.wa = d.wb = 0;
        d.wticks = 0;
    }
    if (++d.win_ticks >= VEL_WINDOW_TICKS) {
        d.vel_mm_s = (float)d.win_counts * d.mm_per_count / (VEL_WINDOW_TICKS * TICK_MS / 1000.0f);
        d.win_counts = 0;
        d.win_ticks = 0;
    }

    if (!d.cfg.enc_check || !trolley_io_encoder_ready()) return;
    // v5.5.0: both sides at full duty (breakaway ramp finished) and still no count for enc_check_ms
    const bool driving = d.dir != 0 && !d.braking && d.duty >= (float)d.cfg.enc_check_min_duty_pct - 0.5f;
    if (d.sc && driving && n == 0 && (t - d.no_count_since_ms) >= (int64_t)d.cfg.enc_check_ms) {
        trip("no counts on either encoder at full duty");   // the speed loop would wind up: stop
    }
    if (n > 0 || !driving) {
        d.no_count_since_ms = t;
        if (n > 0 && d.encoder_fault && !d.trip) {   // v5.2: a trip keeps fault b5 until Reset
            d.encoder_fault = false;
            printf("RIG,TROLLEY,ENCODER,counts seen again - encoder fault cleared\n");
        }
    } else if (!d.encoder_fault && (t - d.no_count_since_ms) >= (int64_t)d.cfg.enc_check_ms) {
        d.encoder_fault = true;
        printf("RIG,TROLLEY,ENCODER,no counts on J7.12 for %u ms at %.0f %% duty - fault b5 (motion not stopped)\n",
               (unsigned)d.cfg.enc_check_ms, d.duty);
    }
}

static void do_zero(const char *who)
{
    d.pos_mm = 0.0f;
    d.pos_a = d.pos_b = 0.0f;   // v5.2: also the skew reference (trolley square at the end stop)
    d.zeroed = true;
    d.rail_limit = false;
    printf("RIG,TROLLEY,ZERO,%s: position 0 mm, rail limits %s (0..%.0f mm, margin %.0f mm)\n", who,
           (d.cfg.soft_limits && d.limits_on) ? "ARMED" : "off", d.cfg.rail_length_mm, d.cfg.limit_margin_mm);
}

// -----------------------------------------------------------------------------
// Console requests (executed in the trolley task)
// -----------------------------------------------------------------------------
static void run_request(const req_t *r)
{
    switch (r->type) {
    case REQ_ZERO:
        do_zero("console");
        printf("OK,TROLLEY,ZERO\n");
        return;
    case REQ_LIMITS:
        d.limits_on = r->flag != 0;
        printf("OK,TROLLEY,LIMITS,%s%s\n", d.limits_on ? "ON" : "OFF",
               d.limits_on && !d.zeroed ? " (armed once the position is zeroed)" : "");
        return;
    case REQ_RESET:
        if (d.estop && d.cfg.estop_enabled && estop_active()) {
            printf("ERR,TROLLEY,RESET refused - E-stop still pressed (twist it out first)\n");
            return;
        }
        d.estop = false;
        d.encoder_fault = false;
        d.rail_limit = false;
        d.no_count_since_ms = now_ms();
        if (d.trip) {
            d.trip = false;
            d.pos_b = d.pos_a = 0.5f * (d.pos_a + d.pos_b);   // new skew reference: trolley assumed square now
            printf("RIG,TROLLEY,RESET,trip cleared - skew reference reset (make sure the trolley is square)\n");
        }
        printf("OK,TROLLEY,RESET,encoder / rail-limit indications cleared\n");
        return;
    case REQ_STOP:
        if (d.st == ST_TEST && d.test_speed <= 0.0f && fabsf(d.pos_a - d.pos_b) > 1.0f) {
            printf("RIG,TROLLEY,SKEW,%.0f mm after the open-loop test - skew reference reset (trolley square?)\n",
                   d.pos_a - d.pos_b);
            d.pos_a = d.pos_b = 0.5f * (d.pos_a + d.pos_b);
        }
        coast_now();
        d.test_dir = 0;
        d.test_speed = 0.0f;
        go(ST_IDLE);
        printf("OK,TROLLEY,STOP,ENA 0 %%, IN1-IN4 LOW (coast) - dashboard control restored\n");
        return;
    default:
        break;
    }

    if (d.estop) {
        printf("ERR,TROLLEY,E-stop latched - twist it out, then TROLLEY RESET / dashboard Reset\n");
        return;
    }
    if (d.trip) {
        printf("ERR,TROLLEY,trip latched (skew / encoder) - TROLLEY RESET or dashboard Reset first\n");
        return;
    }
    if (d.full_brake) {   // v5.5.1
        printf("ERR,TROLLEY,still braking to a stop - try again in a moment\n");
        return;
    }
    if (d.st == ST_RUN || d.st == ST_STOPPING) {
        printf("ERR,TROLLEY,trolley is %s - set the dashboard trolley to 0 or TROLLEY STOP first\n", ST_NAME[d.st]);
        return;
    }
    if (d.st == ST_IDLE) {
        go(ST_TEST);
        printf("RIG,TROLLEY,TEST,dashboard trolley commands ignored until TROLLEY STOP\n");
    }

    switch (r->type) {
    case REQ_PWM:
        d.test_speed = 0.0f;
        d.test_duty = r->value;
        if (r->value_b >= 0.0f) apply2(r->value, r->value_b);
        else {
            d.duty = r->value;
            apply();
        }
        printf("OK,TROLLEY,PWM,J7.9 ENA %.1f %%, J7.4 ENB %.1f %% at %u Hz, IN=%s (motor %s)\n", d.da, d.db,
               (unsigned)trolley_io_pwm_hz(),
               trolley_io_in_name(trolley_io_in()),
               (trolley_io_in() == TROLLEY_IN_FWD || trolley_io_in() == TROLLEY_IN_REV) ? "DRIVEN" : "not driven");
        break;
    case REQ_RUN: {
        const int dir = r->flag;
        if (d.test_dir && dir != d.test_dir && d.duty > 0.0f) {
            printf("ERR,TROLLEY,RUN,direction change needs a stop first - TROLLEY STOP, then TROLLEY RUN\n");
            break;
        }
        if (d.last_dir && dir != d.last_dir && (now_ms() - d.last_count_ms) < (int64_t)d.cfg.standstill_ms) {
            printf("ERR,TROLLEY,RUN,still rolling the other way - wait until it has stopped (v5.5.0)\n");
            break;
        }
        if (limit_blocks(dir)) {
            printf("ERR,TROLLEY,RUN,rail limit: pos %.0f mm - only the other direction is allowed\n", d.pos_mm);
            break;
        }
        trolley_io_set_in(dir > 0 ? TROLLEY_IN_FWD : TROLLEY_IN_REV);
        d.dir = dir;
        d.last_dir = dir;
        d.test_dir = dir;
        if (r->flag2) {                     // v5.2 TROLLEY SPEED: closed loop at value mm/s
            d.test_speed = r->value;
            d.v_ref = 0.0f;
            d.ia = d.ib = 0.0f;
            kick_reset();
            printf("OK,TROLLEY,SPEED,%s at %.0f mm/s (closed loop, both sides), limits %s\n", dir > 0 ? "FWD" : "REV",
                   d.test_speed, (d.cfg.soft_limits && d.limits_on && d.zeroed) ? "armed" : "not armed");
            break;
        }
        d.test_speed = 0.0f;
        d.duty = r->value;
        d.test_duty = r->value;
        apply();
        printf("OK,TROLLEY,RUN,%s at %.1f %% (IN1=%d IN2=%d), limits %s\n", dir > 0 ? "FWD" : "REV", d.duty,
               dir > 0, dir < 0, (d.cfg.soft_limits && d.limits_on && d.zeroed) ? "armed" : "not armed");
        break;
    }
    case REQ_IN: {
        // v5.5.0: never reverse a turning motor (gears, sway) - stop first, wait for standstill.
        const int want = (r->flag == TROLLEY_IN_FWD) ? 1 : (r->flag == TROLLEY_IN_REV ? -1 : 0);
        const int moving_dir = d.dir ? d.dir : d.last_dir;
        if (want && moving_dir && want != moving_dir &&
            (d.dir || (now_ms() - d.last_count_ms) < (int64_t)d.cfg.standstill_ms)) {
            printf("ERR,TROLLEY,IN,direction change while %s - TROLLEY IN COAST (or STOP), wait until it has "
                   "stopped, then the other way\n", d.dir ? "driven" : "still rolling");
            break;
        }
        trolley_io_set_in((trolley_in_t)r->flag);
        if (d.dir) d.last_dir = d.dir;   // counts while braking / coasting keep the last direction
        d.dir = (r->flag == TROLLEY_IN_FWD) ? 1 : (r->flag == TROLLEY_IN_REV ? -1 : 0);
        if (d.dir) d.last_dir = d.dir;
        d.test_dir = d.dir;
        printf("OK,TROLLEY,IN,%s (J4.4 IN1=%d, J4.5 IN2=%d%s), ENA %.1f %%\n", trolley_io_in_name(trolley_io_in()),
               r->flag == TROLLEY_IN_FWD || r->flag == TROLLEY_IN_BRAKE, r->flag == TROLLEY_IN_REV || r->flag == TROLLEY_IN_BRAKE,
               d.cfg.mirror_in34 ? ", J4.6/J4.7 copied" : "", d.duty);
        break;
    }
    default:
        break;
    }
}

// -----------------------------------------------------------------------------
// Trolley task: 100 Hz
// -----------------------------------------------------------------------------
static void trolley_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(TICK_MS));
        const int64_t t = now_ms();

        icd_downlink_t cmd;
        int64_t cmd_us;
        bool have_cmd, reset_req, zero_req;
        req_t reqs[REQ_SLOTS];
        int nreq = 0;
        xSemaphoreTake(d.lock, portMAX_DELAY);
        cmd = d.cmd;
        cmd_us = d.cmd_us;
        have_cmd = d.have_cmd;
        reset_req = d.reset_req;
        zero_req = d.zero_req;
        d.reset_req = d.zero_req = false;
        while (d.req_count) {
            reqs[nreq++] = d.req[d.req_head];
            d.req_head = (uint8_t)((d.req_head + 1) % REQ_SLOTS);
            d.req_count--;
        }
        xSemaphoreGive(d.lock);

        update_encoder(t);
        brake_service(t);   // v5.5.1: end a full brake once the trolley is still
        // v5.4.0: pendulum model (telemetry estimate) from the signed speed set-point of the last tick
        antisway_model((float)d.dir * (d.sc ? d.v_ref : d.duty / 100.0f * d.cfg.v_max_mm_s));
        for (int i = 0; i < nreq; i++) run_request(&reqs[i]);
        if (zero_req) do_zero("dashboard Zero Position");
        if (reset_req) {
            d.encoder_fault = false;
            d.no_count_since_ms = t;
            if (d.estop && !(d.cfg.estop_enabled && estop_active())) {
                d.estop = false;
                printf("RIG,TROLLEY,RESET,E-stop cleared from the dashboard\n");
            }
            if (d.trip && d.st == ST_IDLE) {                 // v5.2: only once the trolley has stopped
                d.trip = false;
                d.pos_b = d.pos_a = 0.5f * (d.pos_a + d.pos_b);
                printf("RIG,TROLLEY,RESET,trip cleared from the dashboard - skew reference reset (trolley square?)\n");
            }
        }

        // ---- v5.1 physical E-stop, in every state. v5.5.1: full brake until still, then coast ----
        if (d.cfg.estop_enabled && estop_active() && !d.estop) {
            d.estop = true;
            stop_hard(t);
            d.test_dir = 0;
            go(ST_IDLE);
            printf("RIG,TROLLEY,ESTOP,%s - latched until Reset\n",
                   d.cfg.brake_enable ? "IN BRAKE at full ENA until still, then coast" : "ENA 0 %, IN coast");
        }
        if (d.estop) {
            if (!d.full_brake && (d.duty > 0.0f || d.dir)) coast_now();
            antisway_reset();   // v5.4.0: the E-stop never waits for the shaper
            continue;
        }

        // ---- v5.2 trip: both sides off AT ONCE (a sensor is not trustworthy, so no controlled ramp) ----
        if (d.trip && d.st != ST_TEST && !d.full_brake && (d.duty > 0.0f || d.dir)) {
            stop_hard(t);   // v5.5.1
            d.fast_stop = false;
            go(ST_IDLE);
        }

        // ---- Console test mode: only the rail limit (and the v5.2 trips) act on their own ----
        if (d.st == ST_TEST) {
            antisway_reset();   // v5.4.0: console tests bypass the shaper
            if (d.dir && (d.duty > 0.0f || d.test_speed > 0.0f) && limit_blocks(d.dir)) {
                coast_now();
                d.test_speed = 0.0f;
                d.rail_limit = true;
                printf("RIG,TROLLEY,LIMIT,test run stopped at %.0f mm (rail limit)\n", d.pos_mm);
            }
            if (d.trip && (d.duty > 0.0f || d.test_speed > 0.0f)) {
                coast_now();
                d.test_speed = 0.0f;
            }
            if (d.test_speed > 0.0f && d.dir) {
                if (d.sc) speed_step(d.test_speed, d.cfg.accel_mm_s2);
                else {                                  // no side B: open loop at the matching duty
                    d.duty = clampf(d.test_speed / d.cfg.v_full_a_mm_s * 100.0f, 0.0f, (float)d.cfg.max_duty_pct);
                    apply();
                }
            }
            continue;
        }

        // ---- Dashboard command -> target ----
        const bool fresh = have_cmd && (esp_timer_get_time() - cmd_us) < (int64_t)d.cfg.link_timeout_ms * 1000;
        const bool soft_stop = (cmd.mode_flags & ICD_MODE_SOFT_STOP) != 0;
        float req = (fresh && !soft_stop && !d.trip) ? (float)cmd.trolley_cmd : 0.0f;
        if (fabsf(req) < (float)d.cfg.cmd_deadband_pct) req = 0.0f;
        if (req > (float)d.cfg.max_duty_pct) req = (float)d.cfg.max_duty_pct;
        if (req < -(float)d.cfg.max_duty_pct) req = -(float)d.cfg.max_duty_pct;

        // ---- v5.4.0 anti-sway (antisway.c): acceleration limit + ZV/ZVD shaper ----
        // Approach cap: the shaper delays a slow-down by up to its length, so ahead of an armed
        // limit the INPUT is capped to the slow-zone speed early enough for the shaped command to
        // be down to that speed when the slow zone starts (smooth, sway-free approach to the ends).
        bool cap = false;
        const int req_dir = req > 0.0f ? 1 : (req < 0.0f ? -1 : 0);
        if (req_dir && fabsf(req) > (float)d.cfg.slow_zone_duty_pct) {
            const float v_now = d.sc ? d.v_ref : d.duty / 100.0f * d.cfg.v_max_mm_s;
            const float a = fmaxf(antisway_accel_max_mm_s2(), 100.0f);
            const float need = d.cfg.slow_zone_mm + v_now * v_now / (2.0f * a) + v_now * antisway_delay_s() + 50.0f;
            if (dist_to_limit(req_dir) < need) {
                req = (float)req_dir * (float)d.cfg.slow_zone_duty_pct;
                cap = true;
            }
        }
        antisway_set_approach_cap(cap);
        // Stops that must not wait for the shaper: lost link, soft stop, trip (E-stop above).
        // v5.5.1 precise stop: a released key (manual, trolley_cmd 0) stops at release_decel with
        // braking instead of the shaped tail (stop where the operator lets go). Auto keeps the shaper.
        const bool precise = d.cfg.precise_stop && !(cmd.mode_flags & ICD_MODE_AUTO);
        float shaped;
        if (!fresh || soft_stop || d.trip) {
            antisway_reset();
            shaped = 0.0f;
        } else if (precise && req == 0.0f) {
            antisway_reset();
            shaped = 0.0f;
        } else {
            shaped = antisway_step(req);
        }
        if (fabsf(shaped) < 0.5f * (float)d.cfg.cmd_deadband_pct) shaped = 0.0f;
        int tgt_dir = shaped > 0.0f ? 1 : (shaped < 0.0f ? -1 : 0);
        float tgt_duty = fabsf(shaped);
        // v5.5.6: open loop uses the 40-100 % mapping below instead of this minimum
        if (d.sc && tgt_dir && tgt_duty < (float)d.cfg.min_run_duty_pct) tgt_duty = (float)d.cfg.min_run_duty_pct;
        if (tgt_duty > (float)d.cfg.max_duty_pct) tgt_duty = (float)d.cfg.max_duty_pct;

        bool limited = false;
        if (tgt_dir && limit_blocks(tgt_dir)) {
            limited = true;
            tgt_dir = 0;
            tgt_duty = 0.0f;
            antisway_reset();   // rail limit = fast stop, no shaped tail
        } else if (tgt_dir && dist_to_limit(tgt_dir) < d.cfg.slow_zone_mm &&
                   tgt_duty > (float)d.cfg.slow_zone_duty_pct) {
            tgt_duty = (float)d.cfg.slow_zone_duty_pct;   // slow-down zone near an armed limit
        }
        d.rail_limit = limited;
        // v5.5.6 (30 Nov, rail): open loop maps the dashboard command 0-100 % onto run_floor_pct-100 %
        // duty (40-100 %), so any command above the deadband moves the trolley (< ~45 % only hums).
        // Applied after the rail slow-zone cap, so the slow zone (30 % command) still moves (58 %).
        const float ol_floor = (float)d.cfg.run_floor_pct;
        if (!d.sc && tgt_dir && tgt_duty > 0.0f) {
            tgt_duty = ol_floor + ((float)d.cfg.max_duty_pct - ol_floor) * fminf(tgt_duty, 100.0f) / 100.0f;
        }
        const bool fast = !fresh || soft_stop || limited || d.trip;

        switch (d.st) {
        case ST_IDLE:
            d.waiting_reverse = false;
            if (tgt_dir) {
                // v5.5.1: never reverse during the final brake; same direction = resume driving.
                if (d.full_brake && tgt_dir == -d.last_dir) {
                    d.waiting_reverse = true;
                    break;
                }
                d.full_brake = false;
                d.braking = false;
                // Stop first, then the other way: coast reverse_dwell_ms before reversing.
                if (tgt_dir == -d.last_dir) {
                    const int64_t since_stop = t - d.stopped_ms;
                    const bool still = (t - d.last_count_ms) >= (int64_t)d.cfg.standstill_ms;
                    if (since_stop < (int64_t)d.cfg.reverse_dwell_ms ||
                        (!still && since_stop < (int64_t)d.cfg.reverse_max_wait_ms)) {
                        d.waiting_reverse = true;
                        break;
                    }
                }
                trolley_io_set_in(tgt_dir > 0 ? TROLLEY_IN_FWD : TROLLEY_IN_REV);
                d.dir = tgt_dir;
                d.last_dir = tgt_dir;
                d.duty = 0.0f;
                d.v_ref = 0.0f;
                d.ia = d.ib = 0.0f;
                kick_reset();
                d.no_count_since_ms = t;
                go(ST_RUN);
            }
            break;

        case ST_RUN:
            if (tgt_dir != d.dir || fast) {
                d.fast_stop = fast;
                go(ST_STOPPING);
                break;
            }
            if (d.sc) speed_step(tgt_duty / 100.0f * d.cfg.v_max_mm_s, d.cfg.accel_mm_s2);   // v5.2
            else {
                if (d.duty < ol_floor) d.duty = ol_floor;   // v5.5.6: start at the floor, no humming ramp
                d.duty = slew_to(d.duty, tgt_duty, d.cfg.slew_pct_s);
                apply();
            }
            break;

        case ST_STOPPING:
            if (tgt_dir == d.dir && !fast && !d.fast_stop) {   // same direction asked for again
                go(ST_RUN);
                break;
            }
            if (d.sc) {
                // v5.5.1: a released key ramps down at release_decel (precise stop), braking as needed
                const float rate = (d.fast_stop || fast) ? d.cfg.stop_decel_mm_s2
                                                         : (precise ? d.cfg.release_decel_mm_s2 : d.cfg.accel_mm_s2);
                speed_step(0.0f, rate);
                if (d.v_ref <= 0.0f) d.duty = 0.0f;
            } else {
                d.duty = slew_to(d.duty, 0.0f, (d.fast_stop || fast) ? d.cfg.stop_slew_pct_s : d.cfg.slew_pct_s);
                if (d.duty < ol_floor) d.duty = 0.0f;   // v5.5.6: below the floor it only hums - stop now
                apply();
            }
            if (d.duty <= 0.0f) {
                stop_hard(t);   // v5.5.1: set-point at 0 -> full brake until still, then coast
                d.fast_stop = false;
                go(ST_IDLE);
            }
            break;

        default:
            break;
        }
    }
}

// -----------------------------------------------------------------------------
// Public API
// -----------------------------------------------------------------------------
esp_err_t trolley_start(const trolley_cfg_t *cfg)
{
    memset(&d, 0, sizeof(d));
    d.cfg = *cfg;
    d.lock = xSemaphoreCreateMutexStatic(&d.lock_buf);
    d.st = ST_IDLE;
    d.limits_on = cfg->soft_limits;
    d.stopped_ms = -100000;
    d.mm_per_count = (float)M_PI * cfg->wheel_diameter_mm / cfg->counts_per_wheel_rev;

    trolley_io_cfg_t io = {
        .pwm_gpio = cfg->pwm_gpio,
        .pwm_hz = cfg->pwm_hz,
        .in1_bit = cfg->in1_bit,
        .in2_bit = cfg->in2_bit,
        .mirror_in34 = cfg->mirror_in34,
        .in3_bit = cfg->in3_bit,
        .in4_bit = cfg->in4_bit,
        .enc_gpio = cfg->enc_gpio,
        .enc_pullup = cfg->enc_pullup,
        .enc_no_pull = cfg->enc_no_pull,
        .enc_glitch_ns = cfg->enc_glitch_ns,
        .pwm_gpio_b = cfg->pwm_gpio_b,
        .enc_gpio_b = cfg->enc_gpio_b,
    };
    esp_err_t err = trolley_io_init(&io);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "trolley I/O incomplete (%s) - running with what initialised", esp_err_to_name(err));
    }

    d.sc = cfg->speed_ctrl && trolley_io_has_b();
    if (cfg->speed_ctrl && !d.sc) {
        ESP_LOGW(TAG, "speed control configured but side B (ENB J7.4 / encoder J7.11) is not running - open loop");
    }
    ESP_LOGI(TAG, "%s: dashboard 100 %% = %.0f mm/s, full-duty speed A %.0f / B %.0f mm/s, Kp %.3f Ki %.3f Ksync %.2f, "
                  "skew limit %.0f mm, breakaway %d %% +%.0f %%/s, running floor %d %%, encoder trip only at %d %% duty",
             d.sc ? "two-sided SPEED CONTROL" : "open loop (duty = command)", cfg->v_max_mm_s, cfg->v_full_a_mm_s,
             cfg->v_full_b_mm_s, cfg->kp, cfg->ki, cfg->k_sync, cfg->skew_limit_mm, cfg->start_duty_pct,
             cfg->start_ramp_pct_s, cfg->run_floor_pct, cfg->enc_check_min_duty_pct);

    d.present = true;
    xTaskCreate(trolley_task, "trolley", 4096, NULL, tskIDLE_PRIORITY + 4, NULL);
    ESP_LOGI(TAG, "trolley ready: wheel %.0f mm, %.0f counts/turn -> %.4f mm/count, rail %.0f mm (limits %s, margin "
                  "%.0f mm, slow zone %.0f mm at <= %d %%, armed after ZERO), slew %.0f %%/s (stop %.0f %%/s), "
                  "reverse after >= %u ms and %u ms standstill",
             cfg->wheel_diameter_mm, cfg->counts_per_wheel_rev, d.mm_per_count, cfg->rail_length_mm,
             cfg->soft_limits ? "on" : "off", cfg->limit_margin_mm, cfg->slow_zone_mm, cfg->slow_zone_duty_pct,
             cfg->slew_pct_s, cfg->stop_slew_pct_s, (unsigned)cfg->reverse_dwell_ms, (unsigned)cfg->standstill_ms);
    ESP_LOGI(TAG, "v5.5.1 braking %s (brake Kp %.2f %%/(mm/s), max %d %%, band %.0f/%.0f mm/s, still %u ms, max %u ms); "
                  "key release: %s at %.0f mm/s2 (%.0f mm from %.0f mm/s)",
             cfg->brake_enable ? "ON" : "OFF", cfg->brake_kp, cfg->brake_max_pct, cfg->brake_band_in_mm_s,
             cfg->brake_band_out_mm_s, (unsigned)cfg->brake_still_ms, (unsigned)cfg->brake_max_ms,
             cfg->precise_stop ? "precise braked stop" : "shaped stop", cfg->release_decel_mm_s2,
             cfg->v_max_mm_s * cfg->v_max_mm_s / (2.0f * cfg->release_decel_mm_s2), cfg->v_max_mm_s);
    trolley_print("TROLLEY");
    return ESP_OK;
}

void trolley_on_move(const icd_downlink_t *cmd, int64_t now_us)
{
    if (!d.present) return;
    xSemaphoreTake(d.lock, portMAX_DELAY);
    d.cmd = *cmd;
    d.cmd_us = now_us;
    d.have_cmd = true;
    if (cmd->mode_flags & ICD_MODE_RESET) d.reset_req = true;
    if (cmd->mode_flags & ICD_MODE_ZERO_POS) d.zero_req = true;
    xSemaphoreGive(d.lock);
}

static bool is_number(const char *s)
{
    if (!s || !*s) return false;
    char *end;
    strtof(s, &end);
    return *end == '\0' || *end == '%';
}

static void print_help(void)
{
    printf("RIG,TROLLEY,HELP,TROLLEY [STATUS] | TROLLEY PWM [dutyA%%=50] [dutyB%%] | TROLLEY RUN <duty%%> <FWD|REV> | "
           "TROLLEY SPEED <mm/s> <FWD|REV> | "
           "TROLLEY IN <FWD|REV|COAST|BRAKE> | TROLLEY STOP | TROLLEY ZERO | TROLLEY LIMITS <0|1> | TROLLEY RESET | "
           "TROLLEY STOPDECEL <mm/s2> | TROLLEY PRECISE <0|1> | TROLLEY BRAKING <0|1> | "
           "TROLLEY SKEW <mm, 0 = off> | TROLLEY SILENT <ms> | TROLLEY NOCOUNT <ms> | TROLLEY LOOP <OPEN|CLOSED>\n");
    printf("RIG,TROLLEY,HELP,PWM = ENA duty on J7.9 with IN unchanged (LOW/LOW = motor not driven); RUN = motor on; "
           "both ignore the dashboard until TROLLEY STOP\n");
}

void trolley_command(const char *sub, const char *a1, const char *a2)
{
    if (!d.present) {
        printf("ERR,TROLLEY,trolley firmware not running (see boot log)\n");
        return;
    }
    if (!sub || !strcmp(sub, "STATUS")) {
        trolley_print("TROLLEY");
        printf("OK,TROLLEY\n");
        return;
    }
    if (!strcmp(sub, "HELP")) {
        print_help();
        printf("OK,TROLLEY,HELP\n");
        return;
    }

    req_t r = {.type = REQ_NONE};
    if (!strcmp(sub, "PWM")) {
        r.type = REQ_PWM;
        r.value = a1 ? strtof(a1, NULL) : 50.0f;
        r.value_b = a2 ? strtof(a2, NULL) : -1.0f;
        if ((a1 && !is_number(a1)) || (a2 && !is_number(a2)) || r.value < 0.0f || r.value > 100.0f || r.value_b > 100.0f) {
            printf("ERR,usage: TROLLEY PWM [dutyA 0-100 %%] [dutyB 0-100 %%]\n");
            return;
        }
    } else if (!strcmp(sub, "SPEED")) {
        // TROLLEY SPEED 500 FWD  (also accepts TROLLEY SPEED FWD 500)
        const char *sp = a1, *dr = a2;
        if (a1 && !is_number(a1)) {
            sp = a2;
            dr = a1;
        }
        r.type = REQ_RUN;
        r.flag2 = 1;
        r.value = sp ? strtof(sp, NULL) : -1.0f;
        r.flag = (dr && !strcmp(dr, "FWD")) ? 1 : ((dr && !strcmp(dr, "REV")) ? -1 : 0);
        if (r.value < 10.0f || r.value > 2000.0f || !r.flag) {
            printf("ERR,usage: TROLLEY SPEED <10-2000 mm/s> <FWD|REV>\n");
            return;
        }
    } else if (!strcmp(sub, "RUN")) {
        // TROLLEY RUN 30 FWD  (also accepts TROLLEY RUN FWD 30)
        const char *du = a1, *dr = a2;
        if (a1 && !is_number(a1)) {
            du = a2;
            dr = a1;
        }
        r.type = REQ_RUN;
        r.value = du ? strtof(du, NULL) : -1.0f;
        r.flag = (dr && !strcmp(dr, "FWD")) ? 1 : ((dr && !strcmp(dr, "REV")) ? -1 : 0);
        if (r.value < 1.0f || r.value > 100.0f || !r.flag) {
            printf("ERR,usage: TROLLEY RUN <duty 1-100 %%> <FWD|REV>\n");
            return;
        }
    } else if (!strcmp(sub, "IN")) {
        r.type = REQ_IN;
        if (a1 && !strcmp(a1, "FWD")) r.flag = TROLLEY_IN_FWD;
        else if (a1 && !strcmp(a1, "REV")) r.flag = TROLLEY_IN_REV;
        else if (a1 && !strcmp(a1, "COAST")) r.flag = TROLLEY_IN_COAST;
        else if (a1 && !strcmp(a1, "BRAKE")) r.flag = TROLLEY_IN_BRAKE;
        else {
            printf("ERR,usage: TROLLEY IN <FWD|REV|COAST|BRAKE>\n");
            return;
        }
    } else if (!strcmp(sub, "STOPDECEL")) {
        // v5.5.1: TROLLEY STOPDECEL <mm/s2> - key-release deceleration (stop distance ~ v^2 / 2a)
        const float a = a1 ? strtof(a1, NULL) : -1.0f;
        if (a < 100.0f || a > 5000.0f) {
            printf("ERR,usage: TROLLEY STOPDECEL <100-5000 mm/s2> (now %.0f)\n", d.cfg.release_decel_mm_s2);
            return;
        }
        d.cfg.release_decel_mm_s2 = a;
        printf("OK,TROLLEY,STOPDECEL,%.0f mm/s2 -> %.0f mm from 400 mm/s (until reboot)\n", a, 400.0f * 400.0f / (2.0f * a));
        return;
    } else if (!strcmp(sub, "SKEW") || !strcmp(sub, "SILENT") || !strcmp(sub, "NOCOUNT")) {
        // v5.5.3 (30 Nov, rail): fault margins without reflashing (until reboot; main.c keeps the defaults)
        //   TROLLEY SKEW <mm>     skew trip, 0 = off (a dead encoder is still caught by SILENT / NOCOUNT)
        //   TROLLEY SILENT <ms>   one encoder silent at 100 % duty while the other counts
        //   TROLLEY NOCOUNT <ms>  no counts on either encoder at 100 % duty
        const float v = (a1 && is_number(a1)) ? strtof(a1, NULL) : -1.0f;
        if (!strcmp(sub, "SKEW")) {
            if (v < 0.0f || v > 20000.0f) {
                printf("ERR,usage: TROLLEY SKEW <0-20000 mm, 0 = off> (now %.0f)\n", d.cfg.skew_limit_mm);
                return;
            }
            d.cfg.skew_limit_mm = v;
            printf("OK,TROLLEY,SKEW,%s (until reboot)\n", v > 0.0f ? a1 : "OFF");
        } else {
            uint32_t *p = !strcmp(sub, "SILENT") ? &d.cfg.side_silent_ms : &d.cfg.enc_check_ms;
            if (v < 200.0f || v > 30000.0f) {
                printf("ERR,usage: TROLLEY %s <200-30000 ms> (now %u)\n", sub, (unsigned)*p);
                return;
            }
            *p = (uint32_t)v;
            printf("OK,TROLLEY,%s,%u ms (until reboot)\n", sub, (unsigned)*p);
        }
        return;
    } else if (!strcmp(sub, "LOOP")) {
        // v5.5.4 (30 Nov, rail): TROLLEY LOOP <OPEN|CLOSED> (until reboot). OPEN = the same duty on
        // both sides (duty = command, no per-side speed loop, no SILENT / NOCOUNT / SKEW trips;
        // encoder A still gives the position). SKEW 0 alone only switches the skew trip off.
        if (!a1 || (strcmp(a1, "OPEN") && strcmp(a1, "CLOSED"))) {
            printf("ERR,usage: TROLLEY LOOP <OPEN|CLOSED> (now %s)\n", d.sc ? "CLOSED" : "OPEN");
            return;
        }
        if (d.st != ST_IDLE || d.dir != 0) {
            printf("ERR,TROLLEY,LOOP only while the trolley is stopped (state %s)\n", ST_NAME[d.st]);
            return;
        }
        const bool want = !strcmp(a1, "CLOSED");
        if (want && !trolley_io_has_b()) {
            printf("ERR,TROLLEY,LOOP CLOSED needs side B (ENB J7.4 / encoder J7.11) running\n");
            return;
        }
        d.sc = want;
        d.a_silent_ms = d.b_silent_ms = 0;
        d.v_ref = 0.0f;
        d.ia = d.ib = 0.0f;
        printf("OK,TROLLEY,LOOP,%s (until reboot)\n",
               want ? "CLOSED - two-sided speed control" : "OPEN - same duty both sides, duty = command");
        return;
    } else if (!strcmp(sub, "PRECISE") || !strcmp(sub, "BRAKING")) {
        // v5.5.1: TROLLEY PRECISE <0|1> (key release: braked stop / shaped stop), TROLLEY BRAKING <0|1>
        if (!a1 || (strcmp(a1, "0") && strcmp(a1, "1"))) {
            printf("ERR,usage: TROLLEY %s <0|1>\n", sub);
            return;
        }
        if (!strcmp(sub, "PRECISE")) d.cfg.precise_stop = a1[0] == '1';
        else d.cfg.brake_enable = a1[0] == '1';
        printf("OK,TROLLEY,%s,%s (until reboot)\n", sub, a1[0] == '1' ? "ON" : "OFF");
        return;
    } else if (!strcmp(sub, "STOP")) {
        r.type = REQ_STOP;
    } else if (!strcmp(sub, "ZERO")) {
        r.type = REQ_ZERO;
    } else if (!strcmp(sub, "LIMITS")) {
        if (!a1 || (strcmp(a1, "0") && strcmp(a1, "1") && strcmp(a1, "ON") && strcmp(a1, "OFF"))) {
            printf("ERR,usage: TROLLEY LIMITS <0|1>\n");
            return;
        }
        r.type = REQ_LIMITS;
        r.flag = (!strcmp(a1, "1") || !strcmp(a1, "ON")) ? 1 : 0;
    } else if (!strcmp(sub, "RESET")) {
        r.type = REQ_RESET;
    } else {
        print_help();
        printf("ERR,unknown TROLLEY command '%s'\n", sub);
        return;
    }

    xSemaphoreTake(d.lock, portMAX_DELAY);
    const bool busy = d.req_count >= REQ_SLOTS;
    if (!busy) {
        d.req[(d.req_head + d.req_count) % REQ_SLOTS] = r;
        d.req_count++;
    }
    xSemaphoreGive(d.lock);
    if (busy) printf("ERR,TROLLEY,busy - %d TROLLEY commands already waiting\n", REQ_SLOTS);
}

void trolley_get_status(trolley_status_t *out)
{
    memset(out, 0, sizeof(*out));
    out->present = d.present;
    if (!d.present) {
        out->state = "OFF";
        return;
    }
    out->test_mode = d.st == ST_TEST;
    out->state = (d.st == ST_IDLE && d.waiting_reverse) ? "REVERSE_DWELL" : ST_NAME[d.st];
    out->dir = d.duty > 0.0f ? d.dir : 0;
    out->duty_pct = d.duty;
    out->speed_pct = (float)out->dir * d.duty;
    out->pos_mm = d.pos_mm;
    out->vel_mm_s = d.vel_mm_s;
    out->zeroed = d.zeroed;
    out->rail_limit = d.rail_limit;
    out->encoder_fault = d.encoder_fault;
    out->enc_total = trolley_io_encoder_total();
    out->estop_latched = d.estop;
    out->speed_ctrl = d.sc;
    out->v_ref_mm_s = d.v_ref;
    out->vel_a_mm_s = d.va;
    out->vel_b_mm_s = d.vb;
    out->duty_a_pct = d.da;
    out->duty_b_pct = d.db;
    out->skew_mm = d.pos_a - d.pos_b;
    out->trip = d.trip;
    out->enc_total_b = trolley_io_encoder_total_b();
}

void trolley_print(const char *tag)
{
    trolley_status_t s;
    trolley_get_status(&s);
    printf("RIG,%s,state=%s,dir=%s,duty=%.1f,pwm=%uHz,in=%s,pos_mm=%.0f,vel_mm_s=%.0f,counts=%u,zeroed=%d,limits=%s,"
           "rail_limit=%d,enc_fault=%d,enc=%s,estop=%d\n",
           tag, s.state, s.dir > 0 ? "FWD" : (s.dir < 0 ? "REV" : "-"), s.duty_pct, (unsigned)trolley_io_pwm_hz(),
           trolley_io_in_name(trolley_io_in()), s.pos_mm, s.vel_mm_s, (unsigned)s.enc_total, s.zeroed,
           (d.cfg.soft_limits && d.limits_on) ? (s.zeroed ? "ARMED" : "WAIT_ZERO") : "OFF", s.rail_limit,
           s.encoder_fault, trolley_io_encoder_ready() ? "ok" : "FAILED", s.estop_latched);
    printf("RIG,%s,SIDES,mode=%s,v_ref=%.0f,vel_a=%.0f,vel_b=%.0f,duty_a=%.1f,duty_b=%.1f,skew_mm=%.1f,counts_b=%u,"
           "enc_b=%s,trip=%d,braking=%d,full_brake=%d\n",
           tag, s.speed_ctrl ? "SPEED_CTRL" : "OPEN_LOOP", s.v_ref_mm_s, s.vel_a_mm_s, s.vel_b_mm_s, s.duty_a_pct,
           s.duty_b_pct, s.skew_mm, (unsigned)s.enc_total_b,
           trolley_io_encoder_ready_b() ? "ok" : "not fitted/FAILED", s.trip, d.braking, d.full_brake);
}
