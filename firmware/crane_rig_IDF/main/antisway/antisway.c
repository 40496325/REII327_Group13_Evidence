// antisway.c - v5.4.0: acceleration limit + ZV / ZVD input shaper + pendulum model.
// See antisway.h for the method, the numbers and the console commands.
#include "antisway.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
#define AS_LOCK()   taskENTER_CRITICAL(&s_mux)
#define AS_UNLOCK() taskEXIT_CRITICAL(&s_mux)
#else
#define AS_LOCK()   ((void)0)
#define AS_UNLOCK() ((void)0)
#endif

#define G_MM_S2 9810.0f
#define AS_HIST 512                       // samples of input history (5.12 s at 10 ms; ZVD at L 2.5 m needs 3.2 s)
#define NVS_NS "antisway"

static struct {
    antisway_cfg_t cfg;
    antisway_hook_fn hook;
    bool init;
    // settings in use (cfg defaults, NVS / console overrides)
    as_shaper_t shaper;
    float rope_top_mm;
    float accel_max;
    bool stored;
    // shaper state
    float hist[AS_HIST];                  // rate-limited input, newest at head
    int head;
    float lim;                            // [1] rate-limited command, %
    float in, out;
    float L_mm, T_s;
    bool tracking;
    bool approach_cap;
    // pendulum model
    float th, om, v_prev;
    bool v_have;
    float peak;
} s;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float deg(float rad) { return rad * 57.29578f; }

static const char *shaper_name(as_shaper_t k)
{
    return k == AS_SHAPER_ZVD ? "ZVD" : (k == AS_SHAPER_ZV ? "ZV" : "OFF");
}

// -----------------------------------------------------------------------------
// NVS (measured rope length + shaper choice survive a reboot)
// -----------------------------------------------------------------------------
static void nvs_load(void)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    uint32_t mm = 0;
    uint8_t k = 0;
    if (nvs_get_u32(h, "rope_top", &mm) == ESP_OK && mm >= 50 && mm <= 5000) {
        s.rope_top_mm = (float)mm;
        s.stored = true;
    }
    if (nvs_get_u8(h, "shaper", &k) == ESP_OK && k <= AS_SHAPER_ZVD) s.shaper = (as_shaper_t)k;
    nvs_close(h);
#endif
}

static void nvs_save(void)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        printf("RIG,WARN,SWAY,NVS open failed - setting kept until reboot only\n");
        return;
    }
    if (s.stored) nvs_set_u32(h, "rope_top", (uint32_t)lroundf(s.rope_top_mm));
    else nvs_erase_key(h, "rope_top");
    nvs_set_u8(h, "shaper", (uint8_t)s.shaper);
    nvs_commit(h);
    nvs_close(h);
#endif
}

static void nvs_clear(void)
{
#ifdef ESP_PLATFORM
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_erase_all(h);
    nvs_commit(h);
    nvs_close(h);
#endif
}

// -----------------------------------------------------------------------------
// Pendulum length / period
// -----------------------------------------------------------------------------
static void update_length(void)
{
    float hook = 0.0f;
    const bool known = s.cfg.track_hoist && s.hook && s.hook(&hook);
    float L = s.rope_top_mm;
    if (known) L += fmaxf(0.0f, s.cfg.max_height_mm - hook);
    s.tracking = known;
    s.L_mm = clampf(L, s.cfg.rope_min_mm, s.cfg.rope_max_mm);
    s.T_s = 2.0f * (float)M_PI * sqrtf(s.L_mm / G_MM_S2);
}

static float delay_of(as_shaper_t k, float T)
{
    return k == AS_SHAPER_ZVD ? T : (k == AS_SHAPER_ZV ? 0.5f * T : 0.0f);
}

static float mean_delay_of(as_shaper_t k, float T)
{
    // sum A_i t_i: ZV 1/2 x T/2 = T/4; ZVD 1/2 x T/2 + 1/4 x T = T/2
    return k == AS_SHAPER_ZVD ? 0.5f * T : (k == AS_SHAPER_ZV ? 0.25f * T : 0.0f);
}

static bool shaping_on(void) { return s.cfg.enabled && s.shaper != AS_SHAPER_OFF; }

// History sample i ticks ago (0 = newest), linear interpolation for a fractional delay.
static float past(float ticks_ago)
{
    if (ticks_ago <= 0.0f) return s.hist[s.head];
    if (ticks_ago > (float)(AS_HIST - 2)) ticks_ago = (float)(AS_HIST - 2);
    const int k = (int)ticks_ago;
    const float f = ticks_ago - (float)k;
    const float a = s.hist[(s.head - k + AS_HIST) % AS_HIST];
    const float b = s.hist[(s.head - k - 1 + 2 * AS_HIST) % AS_HIST];
    return a + f * (b - a);
}

// -----------------------------------------------------------------------------
// Public
// -----------------------------------------------------------------------------
void antisway_init(const antisway_cfg_t *cfg, antisway_hook_fn hook)
{
    memset(&s, 0, sizeof(s));
    s.cfg = *cfg;
    if (s.cfg.tick_s <= 0.0f) s.cfg.tick_s = 0.01f;
    if (s.cfg.v_max_mm_s <= 0.0f) s.cfg.v_max_mm_s = 1000.0f;
    s.hook = hook;
    s.shaper = cfg->shaper;
    s.rope_top_mm = cfg->rope_top_mm;
    s.accel_max = cfg->accel_max_mm_s2;
    nvs_load();
    update_length();
    s.init = true;
    printf("RIG,SWAY,ready,enabled=%d,shaper=%s,accel_max=%.0f mm/s2 (peak %.1f deg shaped),rope_top=%.0f mm (%s),"
           "L=%.0f mm,T=%.2f s,limit=%.1f deg\n",
           cfg->enabled, shaper_name(s.shaper), s.accel_max, deg(atanf(s.accel_max / G_MM_S2)), s.rope_top_mm,
           s.stored ? "MEASURED, NVS" : "ASSUMED, main.c", s.L_mm, s.T_s, cfg->sway_limit_deg);
    const float pk = deg(atanf(s.accel_max / G_MM_S2)) * (shaping_on() ? 1.0f : 2.0f);
    if (pk > cfg->sway_limit_deg) {
        printf("RIG,WARN,SWAY,accel_max %.0f mm/s2 gives a peak of ~%.1f deg > %.1f deg allowed\n", s.accel_max, pk,
               cfg->sway_limit_deg);
    }
}

float antisway_step(float in_pct)
{
    if (!s.init) return in_pct;
    update_length();   // the hoist may move while the trolley runs
    AS_LOCK();
    s.in = in_pct;
    // [1] acceleration limit (in % of v_max per second)
    const float rate = s.accel_max / s.cfg.v_max_mm_s * 100.0f * s.cfg.tick_s;
    s.lim += clampf(in_pct - s.lim, -rate, rate);
    s.head = (s.head + 1) % AS_HIST;
    s.hist[s.head] = s.lim;
    // [2] shaper
    float y;
    const float T_ticks = s.T_s / s.cfg.tick_s;
    if (!shaping_on()) {
        y = s.lim;
    } else if (s.shaper == AS_SHAPER_ZV) {
        y = 0.5f * past(0.0f) + 0.5f * past(0.5f * T_ticks);
    } else {
        y = 0.25f * past(0.0f) + 0.5f * past(0.5f * T_ticks) + 0.25f * past(T_ticks);
    }
    if (fabsf(y) < 0.05f) y = 0.0f;
    s.out = y;
    AS_UNLOCK();
    return y;
}

void antisway_reset(void)
{
    AS_LOCK();
    memset(s.hist, 0, sizeof(s.hist));
    s.lim = s.out = s.in = 0.0f;
    AS_UNLOCK();
}

void antisway_model(float v_mm_s)
{
    if (!s.init) return;
    const float dt = s.cfg.tick_s;
    if (!s.v_have) {
        s.v_prev = v_mm_s;
        s.v_have = true;
    }
    const float a = (v_mm_s - s.v_prev) / dt;   // trolley acceleration, mm/s2
    s.v_prev = v_mm_s;
    const float w2 = G_MM_S2 / s.L_mm;
    const float w = sqrtf(w2);
    // theta'' = -(g/L) sin(theta) - 2 zeta w theta' - (a/L) cos(theta)   (semi-implicit Euler, 10 ms << T)
    const float al = -w2 * sinf(s.th) - 2.0f * s.cfg.model_damping * w * s.om - a / s.L_mm * cosf(s.th);
    s.om += al * dt;
    s.th += s.om * dt;
    if (!isfinite(s.th) || fabsf(s.th) > 1.2f) s.th = s.om = 0.0f;
    const float d = fabsf(deg(s.th));
    if (d > s.peak) s.peak = d;
}

void antisway_set_approach_cap(bool on) { s.approach_cap = on; }

float antisway_L_m(void) { return s.L_mm / 1000.0f; }
float antisway_T_s(void) { return s.T_s; }
float antisway_delay_s(void) { return shaping_on() ? delay_of(s.shaper, s.T_s) : 0.0f; }
float antisway_mean_delay_s(void) { return shaping_on() ? mean_delay_of(s.shaper, s.T_s) : 0.0f; }
float antisway_accel_max_mm_s2(void) { return s.accel_max; }
bool antisway_shaping(void) { return shaping_on(); }

float antisway_auto_ramp_s(float v_mm_s, float min_ramp_s, int *n_out)
{
    update_length();
    const float T = s.T_s;
    // Unshaped peak = atan(2a/g) <= limit  ->  a <= g tan(limit) / 2; and a <= accel_max.
    const float a_ang = G_MM_S2 * tanf(s.cfg.sway_limit_deg / 57.29578f) / 2.0f;
    const float a_lim = fminf(a_ang, s.accel_max);
    float need = fmaxf(min_ramp_s, a_lim > 0.0f ? fabsf(v_mm_s) / a_lim : min_ramp_s);
    int n = (int)ceilf(need / T - 1e-3f);
    if (n < 1) n = 1;
    if (n_out) *n_out = n;
    return (float)n * T;
}

uint8_t antisway_tlm_flags(void)
{
    uint8_t f = 0;
    if (shaping_on()) f |= AS_TLM_SHAPER_ON;
    if (shaping_on() && s.shaper == AS_SHAPER_ZVD) f |= AS_TLM_SHAPER_ZVD;
    if (fabsf(s.out - s.in) > 0.5f) f |= AS_TLM_SHAPING;
    if (s.tracking) f |= AS_TLM_L_TRACKS;
    if (s.stored) f |= AS_TLM_L_MEASURED;
    if (s.approach_cap) f |= AS_TLM_APPROACH_CAP;
    return f;
}

void antisway_get_status(antisway_status_t *o)
{
    memset(o, 0, sizeof(*o));
    AS_LOCK();
    o->enabled = s.cfg.enabled;
    o->shaper = s.shaper;
    o->busy = fabsf(s.out - s.in) > 0.5f;
    o->tracking = s.tracking;
    o->stored = s.stored;
    o->approach_cap = s.approach_cap;
    o->rope_top_mm = s.rope_top_mm;
    o->L_mm = s.L_mm;
    o->T_s = s.T_s;
    o->delay_s = antisway_delay_s();
    o->mean_delay_s = antisway_mean_delay_s();
    o->accel_max_mm_s2 = s.accel_max;
    o->in_pct = s.in;
    o->lim_pct = s.lim;
    o->out_pct = s.out;
    o->angle_deg = deg(s.th);
    o->angle_peak_deg = s.peak;
    o->pred_peak_deg = deg(atanf(s.accel_max / G_MM_S2)) * (shaping_on() ? 1.0f : 2.0f);
    AS_UNLOCK();
}

void antisway_print(const char *tag)
{
    antisway_status_t st;
    antisway_get_status(&st);
    printf("RIG,%s,enabled=%d,shaper=%s,L_mm=%.0f,T_s=%.3f,delay_s=%.2f,rope_top_mm=%.0f,rope_src=%s,L_tracks_hoist=%d,"
           "accel_max=%.0f,pred_peak_deg=%.1f,limit_deg=%.1f,in=%.1f,lim=%.1f,out=%.1f,angle_deg=%.2f,peak_deg=%.2f,"
           "approach_cap=%d\n",
           tag, st.enabled, shaper_name(st.shaper), st.L_mm, st.T_s, st.delay_s, st.rope_top_mm,
           st.stored ? "MEASURED" : "ASSUMED", st.tracking, st.accel_max_mm_s2, st.pred_peak_deg, s.cfg.sway_limit_deg,
           st.in_pct, st.lim_pct, st.out_pct, st.angle_deg, st.angle_peak_deg, st.approach_cap);
}

static bool num(const char *a, float *v)
{
    if (!a || !*a) return false;
    char *e;
    *v = strtof(a, &e);
    return *e == '\0' && isfinite(*v);
}

void antisway_command(const char *a1, const char *a2, const char *a3)
{
    float v = 0.0f;
    if (!a1 || !strcmp(a1, "STATUS")) {
        antisway_print("SWAY");
        s.peak = 0.0f;   // peak since the last STATUS
        printf("OK,SWAY\n");
    } else if (!strcmp(a1, "L") && num(a2, &v) && v >= 50.0f && v <= 5000.0f) {
        s.rope_top_mm = v;
        s.stored = true;
        nvs_save();
        update_length();
        printf("OK,SWAY,L,rope_top=%.0f mm (hook at the top) -> T top %.3f s; now L %.0f mm T %.3f s (saved)\n", v,
               2.0f * (float)M_PI * sqrtf(v / G_MM_S2), s.L_mm, s.T_s);
    } else if (!strcmp(a1, "T") && num(a2, &v) && v >= 0.3f && v <= 5.0f) {
        // REII-50: time 10 swings, T = t / 10. L = g T^2 / 4 pi^2 at the hook height of the test.
        float hook = s.cfg.max_height_mm;
        float h2;
        const char *src = "hook at the top (max_height)";
        if (num(a3, &h2)) {
            hook = h2;
            src = "hook height given";
        } else if (s.hook && s.hook(&h2)) {
            hook = h2;
            src = "hook height from the hoist estimate";
        }
        const float L = G_MM_S2 * v * v / (4.0f * (float)M_PI * (float)M_PI);
        const float top = L - fmaxf(0.0f, s.cfg.max_height_mm - hook);
        if (top < 50.0f) {
            printf("ERR,SWAY,T %.3f s -> L %.0f mm at hook %.0f mm gives rope_top %.0f mm - check the hook height\n", v, L,
                   hook, top);
            return;
        }
        s.rope_top_mm = top;
        s.stored = true;
        nvs_save();
        update_length();
        printf("OK,SWAY,T,T=%.3f s -> L=%.0f mm at hook %.0f mm (%s) -> rope_top=%.0f mm (saved); now L %.0f mm T %.3f s\n",
               v, L, hook, src, top, s.L_mm, s.T_s);
    } else if (!strcmp(a1, "SHAPER") && a2) {
        as_shaper_t k;
        if (!strcmp(a2, "OFF")) k = AS_SHAPER_OFF;
        else if (!strcmp(a2, "ZV")) k = AS_SHAPER_ZV;
        else if (!strcmp(a2, "ZVD")) k = AS_SHAPER_ZVD;
        else {
            printf("ERR,usage: SWAY SHAPER <OFF|ZV|ZVD>\n");
            return;
        }
        AS_LOCK();
        s.shaper = k;   // history kept: the change acts smoothly from the next tick
        AS_UNLOCK();
        nvs_save();
        printf("OK,SWAY,SHAPER,%s (saved)%s\n", shaper_name(k),
               k == AS_SHAPER_OFF ? " - WARNING: peak sway = 2 x atan(a/g), the 5 deg limit is not met at full accel" : "");
    } else if (!strcmp(a1, "ACCEL") && num(a2, &v) && v >= 50.0f && v <= 2500.0f) {
        s.accel_max = v;
        printf("OK,SWAY,ACCEL,%.0f mm/s2 -> peak ~%.1f deg (until reboot; change main.c to keep)\n", v,
               deg(atanf(v / G_MM_S2)) * (shaping_on() ? 1.0f : 2.0f));
    } else if (!strcmp(a1, "CLEAR")) {
        nvs_clear();
        s.rope_top_mm = s.cfg.rope_top_mm;
        s.shaper = s.cfg.shaper;
        s.accel_max = s.cfg.accel_max_mm_s2;
        s.stored = false;
        update_length();
        printf("OK,SWAY,CLEAR,defaults from main.c: rope_top %.0f mm, shaper %s\n", s.rope_top_mm, shaper_name(s.shaper));
    } else {
        printf("RIG,SWAY,HELP,SWAY [STATUS] | SWAY L <rope_top_mm> | SWAY T <period_s> [hook_mm] | "
               "SWAY SHAPER <OFF|ZV|ZVD> | SWAY ACCEL <mm/s2> | SWAY CLEAR\n");
        printf("RIG,SWAY,HELP,REII-50: hook at the top, give the load a small swing, time 10 swings, SWAY T <time/10>\n");
    }
}
