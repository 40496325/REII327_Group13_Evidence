// drive_control.c - see drive_control.h
#include "drive_control.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "drive_spwm.h"
#include "mcp_shared.h"
#include "rig_telemetry.h"
#include "loadcell.h"      // v5.1: VFD current on the shared ADS1220 (AIN2)
#include "cal_store.h"     // v5.2.2: IZERO / ICAL kept in NVS

static float s_def_zero, s_def_vpa;   // v5.2.2: main.c values, for DRIVE ICLEAR
static float s_def_trip_a;            // v5.5.1: main.c overcurrent trip, shown by DRIVE ITRIP
// v5.4.1: accepted slope range for DRIVE ICAL / the NVS value. ACS712: 30A 66 mV/A, 20A 100 mV/A,
// 5A 185 mV/A; x 11/21 with the J6.7 divider (10 k + 11 k) -> 0.035 ... 0.097 V/A, undivided up to 0.185 V/A.
// Anything outside 0.020 ... 0.200 V/A is a bad calibration
// (the v5.4.0 single-sample ICAL stored -0.017 ... +0.017 V/A on 23 Nov, which tripped the 10 A fault).
#define CUR_VPA_MIN 0.020f
#define CUR_VPA_MAX 0.200f
#define CUR_ADC_FS  8388608.0f
#include "estop.h"         // v5.1: physical E-stop

static const char *TAG = "drive";

#define TICK_MS 10
#define INPUT_DEBOUNCE_TICKS 2   // an input must read active on 2 consecutive 10 ms polls

typedef enum { ST_IDLE, ST_STARTING, ST_RUN, ST_STOPPING, ST_FAULT, ST_TEST } st_t;
static const char *const ST_NAME[] = {"IDLE", "STARTING", "RUN", "STOPPING", "FAULT", "TEST"};

typedef enum { REQ_NONE, REQ_SQUARE, REQ_SINE, REQ_EN, REQ_BRAKE, REQ_STOP, REQ_RESET } req_type_t;
typedef struct {
    req_type_t type;
    uint8_t mask;
    float value;    // duty (0..1) or sine Hz
    int flag;       // reverse / on / release
} req_t;

static struct {
    drive_cfg_t cfg;
    bool present;
    SemaphoreHandle_t lock;
    StaticSemaphore_t lock_buf;

    // Written by the radio task (under lock)
    icd_downlink_t cmd;
    int64_t cmd_us;
    bool have_cmd;
    bool reset_req, zero_req;
    req_t req[4];            // console requests, FIFO
    uint8_t req_head, req_count;

    // Drive task state
    st_t st;
    int64_t st_since_ms;
    float f;                 // applied sine frequency
    int dir;                 // +1 up, -1 down, 0 none
    bool drv_en, brake_released;
    bool fast_stop;
    bool need_zero;          // after a fault reset / test: wait for hoist_cmd = 0 before starting again
    int last_dir;
    int64_t stopped_ms;
    bool waiting_reverse;
    uint8_t faults;          // latched ICD fault bits
    uint8_t cnt_fault, cnt_oc;
    int in_fault, in_oc;     // last raw input levels, -1 = not read
    bool mcp_err_reported;
    float pos_mm;            // hoist position ESTIMATE (mm, 0 = Zero Position, + = up)
    // v5.1 VFD current + E-stop
    uint32_t cur_count;
    int64_t cur_us;
    float cur_v, cur_a;
    float cur_zero_v, cur_v_per_a;   // runtime (start from cfg; DRIVE IZERO / ICAL / auto-zero)
    bool cur_plaus_prev;             // v5.2.2: last plausibility state (for the one-line message)
    // v5.4.1: true RMS from a fast burst every cur_period_ms (see poll_current_estop())
    float cur_ac_v;                  // AC RMS of the sensor voltage (mean removed, noise included)
    float cur_noise_v;               // noise floor (AC RMS with no current), measured by DRIVE IZERO
    float cur_dc_a;                  // (mean - zero) / slope: the DC part, for DC (battery) checks
    uint32_t cur_n, cur_win_us;      // samples and span of the last burst
    bool cur_clip, cur_clip_prev;    // a sample reached the ADC limit (AVDD)
    float ring_mean[4], ring_ac2[4]; // last 4 bursts (2 s) for IZERO / ICAL
    uint8_t ring_idx, ring_fill;
    bool cur_valid;
    int64_t oc_since_ms;     // >0 while |I| >= trip
    bool estop;              // latched
    bool limits_armed;
    bool zeroed;             // v5.4.0: Zero Position done since boot (anti-sway L follows the hook)
    int at_limit;            // +1 top, -1 bottom, 0 none
} d;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

// -----------------------------------------------------------------------------
// Outputs
// -----------------------------------------------------------------------------
static void set_drv_en(bool on)
{
    if (on == d.drv_en) return;
    d.drv_en = on;
    if (d.cfg.drv_en_bit < 0) return;   // v5.2.4: no drive-enable pin (EEII 1, 21 Nov) - state kept for telemetry
    const int level = on ? (d.cfg.drv_en_active_high ? 1 : 0) : (d.cfg.drv_en_active_high ? 0 : 1);
    if (mcp_shared_write(MCP23017_PORT_A, d.cfg.drv_en_bit, level) != ESP_OK && mcp_shared_ok()) {
        printf("RIG,WARN,DRIVE,DRV_EN write to MCP23017 failed\n");
    }
}

static void set_brake(bool release)
{
    if (release == d.brake_released) return;
    d.brake_released = release;
    if (!d.cfg.brake_enabled) return;
    const int level = release ? (d.cfg.brake_release_high ? 1 : 0) : (d.cfg.brake_release_high ? 0 : 1);
    if (mcp_shared_write(MCP23017_PORT_B, d.cfg.brake_bit, level) != ESP_OK && mcp_shared_ok()) {
        printf("RIG,WARN,DRIVE,brake write to MCP23017 failed\n");
    }
}

static void all_off_now(void)
{
    drive_spwm_idle();
    set_brake(false);
    set_drv_en(false);
    if (d.dir) d.last_dir = d.dir;
    d.f = 0.0f;
    d.dir = 0;
    d.stopped_ms = now_ms();
}

static float m_for(float f)
{
    float m = d.cfg.m_max * f / d.cfg.f_base_hz;   // V/f: amplitude proportional to frequency
    if (m < d.cfg.m_boost) m = d.cfg.m_boost;
    if (m > d.cfg.m_max) m = d.cfg.m_max;
    return m;
}

static bool reverse_for(int dir)
{
    // UP = A-B-C when up_is_abc; the other direction swaps B and C.
    return (dir > 0) ? !d.cfg.up_is_abc : d.cfg.up_is_abc;
}

static void go(st_t st)
{
    if (st == d.st) return;
    printf("RIG,DRIVE,STATE,%s->%s,f=%.1f,dir=%s,drv_en=%d,brake=%s\n", ST_NAME[d.st], ST_NAME[st], d.f,
           d.dir > 0 ? "UP" : (d.dir < 0 ? "DOWN" : "-"), d.drv_en, d.brake_released ? "RELEASED" : "CLAMPED");
    d.st = st;
    d.st_since_ms = now_ms();
}

// -----------------------------------------------------------------------------
// Inputs (DRV_FAULT J3.5, VFD overcurrent J3.8)
// -----------------------------------------------------------------------------
static void poll_current_estop(void);

static void poll_inputs(void)
{
    poll_current_estop();
    if (!mcp_shared_ok() || (!d.cfg.fault_enabled && !d.cfg.oc_enabled)) return;
    uint8_t v;
    if (mcp_shared_read_port(MCP23017_PORT_A, &v) != ESP_OK) {
        if (!d.mcp_err_reported) printf("RIG,WARN,DRIVE,MCP23017 read failed - fault inputs not checked\n");
        d.mcp_err_reported = true;
        return;
    }
    d.mcp_err_reported = false;

    if (d.cfg.fault_enabled) {
        d.in_fault = (v >> d.cfg.fault_bit) & 1;
        d.cnt_fault = (d.in_fault == d.cfg.fault_active_level) ? (uint8_t)(d.cnt_fault + 1) : 0;
        if (d.cnt_fault >= INPUT_DEBOUNCE_TICKS && !(d.faults & ICD_FAULT_VFD)) {
            d.faults |= ICD_FAULT_VFD;
            printf("RIG,DRIVE,FAULT,DRV_FAULT (J3.5) active - drive stopped, latched until RESET\n");
        }
    }
    if (d.cfg.oc_enabled) {
        d.in_oc = (v >> d.cfg.oc_bit) & 1;
        d.cnt_oc = (d.in_oc == d.cfg.oc_active_level) ? (uint8_t)(d.cnt_oc + 1) : 0;
        if (d.cnt_oc >= INPUT_DEBOUNCE_TICKS && !(d.faults & ICD_FAULT_VFD_OVERCURRENT)) {
            d.faults |= ICD_FAULT_VFD_OVERCURRENT;
            printf("RIG,DRIVE,FAULT,VFD overcurrent (J3.8) active - drive stopped, latched until RESET\n");
        }
    }
}

// v5.1: VFD current from the shared ADC (AIN2) + physical E-stop.
static void poll_current_estop(void)
{
    const int64_t t = esp_timer_get_time() / 1000;
    if (d.cfg.cur_enabled) {
        int64_t when;
        uint32_t count;
        ads1220_burst_t b;
        const bool ok = loadcell_get_aux_burst(d.cfg.cur_adc_channel, &b, &when, &count);
        if (ok && count != d.cur_count) {
            // v5.4.1: TRUE RMS. One burst = ~1 sample per ms at 2000 SPS for cur_window_ms (a whole
            // number of drive periods while running). Before v5.4.1 this was ONE 20 SPS conversion:
            // the ADS1220 sinc3 filter averages a 50 Hz sine to ~0.2 %, and |one sample| of what is
            // left lands at a random phase -> readings that jump and calibrations with random sign.
            d.cur_count = count;
            d.cur_us = when;
            const float k = d.cfg.cur_avdd_v / CUR_ADC_FS;
            d.cur_v = (float)b.mean_code * k;               // DC: 0 A point (+ any DC current)
            d.cur_ac_v = (float)b.ac_rms_code * k;          // AC RMS (mean removed), noise included
            d.cur_n = b.n;
            d.cur_win_us = b.window_us;
            d.cur_clip = b.max_code >= (int32_t)(0.995f * CUR_ADC_FS) || b.min_code <= (int32_t)(0.005f * CUR_ADC_FS);
            d.ring_mean[d.ring_idx] = d.cur_v;
            d.ring_ac2[d.ring_idx] = d.cur_ac_v * d.cur_ac_v;
            d.ring_idx = (d.ring_idx + 1) & 3;
            if (d.ring_fill < 4) d.ring_fill++;
            // Auto-zero: drive off for > 2 s -> no current flows; follow small drift only: within 0.1 V of
            // the configured / stored zero AND within 0.15 A of the present zero (v5.2.2: the old 0.1 V
            // window = 1.5 A on the ACS712 swallowed a real test current, e.g. a battery with the drive off).
            if (d.cfg.cur_auto_zero && !d.drv_en && d.st == ST_IDLE && (t - d.stopped_ms) > 2000 &&
                fabsf(d.cur_v - d.cfg.cur_zero_v) < 0.1f &&
                fabsf(d.cur_v - d.cur_zero_v) < 0.15f * fabsf(d.cur_v_per_a)) {
                d.cur_zero_v += 0.2f * (d.cur_v - d.cur_zero_v);
            }
            const float vpa = fabsf(d.cur_v_per_a);
            const float dc_v = d.cur_v - d.cur_zero_v;
            float ac2 = d.cur_ac_v * d.cur_ac_v - d.cur_noise_v * d.cur_noise_v;   // noise removed in quadrature
            if (ac2 < 0.0f) ac2 = 0.0f;
            d.cur_dc_a = (vpa > 0.0f) ? dc_v / vpa : 0.0f;
            if (vpa <= 0.0f) {
                d.cur_a = 0.0f;
            } else if (d.cfg.cur_ac) {
                d.cur_a = sqrtf(ac2) / vpa;                         // phase lead: AC RMS only
            } else {
                d.cur_a = sqrtf(dc_v * dc_v + ac2) / vpa;           // total RMS (DC + AC)
            }
            if (d.cur_clip != d.cur_clip_prev) {
                d.cur_clip_prev = d.cur_clip;
                if (d.cur_clip)
                    printf("RIG,DRIVE,SENSOR,J6.7 reaches the ADC limit (%.3f-%.3f V of 0-%.2f V) - current reads LOW. "
                           "Check the 10k / 11k divider (0 A should be ~1.31 V, not 2.5 V)\n",
                           b.min_code * k, b.max_code * k, d.cfg.cur_avdd_v);
                else
                    printf("RIG,DRIVE,SENSOR,J6.7 back inside the ADC range\n");
            }
            // Next window: a whole number of periods of the present drive frequency (>= cur_window_ms
            // where possible, <= 400 ms), so a part cycle does not bias the RMS at low speeds.
            const float f = drive_spwm_freq();
            uint32_t win = d.cfg.cur_window_ms;
            if (f >= 2.5f) {
                float periods = ceilf((float)d.cfg.cur_window_ms * f / 1000.0f);
                if (periods < 1.0f) periods = 1.0f;
                while (periods > 1.0f && periods * 1000.0f / f > 400.0f) periods -= 1.0f;
                win = (uint32_t)lroundf(periods * 1000.0f / f);
            }
            loadcell_set_aux_window(d.cfg.cur_adc_channel, win);
        }
        // Fresh = a reading within 3 periods. v5.2.2: plausible = 0.3-3.2 V (the ACS712 sits at ~1.31 V
        // at 0 A through the 10k/11k divider; ~0 V means unplugged / unpowered - then no current and no
        // trip, instead of reading 25 A and tripping the drive at boot).
        const bool plaus = d.cur_v >= 0.3f && d.cur_v <= 3.2f;
        if (ok && count && plaus != d.cur_plaus_prev) {
            d.cur_plaus_prev = plaus;
            if (!plaus) printf("RIG,DRIVE,SENSOR,J6.7 reads %.3f V (outside 0.30-3.20 V) - VFD current sensor unplugged / unpowered? "
                               "current shown as 0, no overcurrent trip\n", d.cur_v);
            else printf("RIG,DRIVE,SENSOR,J6.7 reads %.3f V - VFD current sensor present\n", d.cur_v);
        }
        d.cur_valid = ok && plaus && (esp_timer_get_time() - d.cur_us) < (int64_t)d.cfg.cur_period_ms * 3000;
        if (!d.cur_valid) d.cur_a = 0.0f;
        if (d.cur_valid && d.cur_a >= d.cfg.oc_trip_a) {
            if (!d.oc_since_ms) d.oc_since_ms = t ? t : 1;
            if (t - d.oc_since_ms >= (int64_t)d.cfg.oc_trip_ms && !(d.faults & ICD_FAULT_VFD_OVERCURRENT)) {
                d.faults |= ICD_FAULT_VFD_OVERCURRENT;
                printf("RIG,DRIVE,FAULT,VFD overcurrent %.1f A >= %.1f A for %u ms - drive off, brake clamped, "
                       "latched until Reset\n", d.cur_a, d.cfg.oc_trip_a, (unsigned)d.cfg.oc_trip_ms);
            }
        } else {
            d.oc_since_ms = 0;
        }
    }
    if (d.cfg.estop_enabled && estop_active() && !d.estop) {
        d.estop = true;
        printf("RIG,DRIVE,ESTOP,drive off at once, brake clamped - twist the E-stop out, then Reset\n");
    }
}

static bool inputs_clear(void)
{
    return d.cnt_fault == 0 && d.cnt_oc == 0 && d.oc_since_ms == 0 && !(d.cfg.estop_enabled && estop_active());
}

// -----------------------------------------------------------------------------
// Console test requests (executed in the drive task)
// -----------------------------------------------------------------------------
static void run_request(const req_t *r)
{
    switch (r->type) {
    case REQ_RESET:
        if (d.st != ST_FAULT && !d.faults && !d.estop) {
            printf("OK,DRIVE,RESET,no faults latched\n");
        } else if (!inputs_clear()) {
            printf("ERR,DRIVE,RESET refused - still active (estop=%d,current=%.1fA,in_fault=%d,in_oc=%d)\n",
                   estop_active(), d.cur_a, d.in_fault, d.in_oc);
        } else {
            d.faults = 0;
            d.estop = false;
            d.need_zero = true;
            go(ST_IDLE);
            printf("OK,DRIVE,RESET,faults cleared - set the hoist to 0 before driving again\n");
        }
        return;
    case REQ_STOP:
        all_off_now();
        if (d.st != ST_FAULT) {
            d.need_zero = true;
            go(ST_IDLE);
        }
        printf("OK,DRIVE,STOP,outputs idle, DRV_EN off, brake clamped%s\n",
               d.st == ST_FAULT ? " (fault still latched)" : " - dashboard control restored");
        return;
    default:
        break;
    }

    // Test modes: only from rest, never over a fault.
    if (d.st == ST_FAULT) {
        printf("ERR,DRIVE,fault latched (flags=%02X) - DRIVE RESET first\n", d.faults);
        return;
    }
    if (d.st != ST_IDLE && d.st != ST_TEST) {
        printf("ERR,DRIVE,hoist is %s - bring it to rest (dashboard hoist 0) or DRIVE STOP first\n", ST_NAME[d.st]);
        return;
    }
    if (d.st == ST_IDLE) {
        go(ST_TEST);
        printf("RIG,DRIVE,TEST,dashboard hoist commands ignored until DRIVE STOP\n");
    }

    switch (r->type) {
    case REQ_SQUARE:
        drive_spwm_fixed(r->mask, r->value);
        d.dir = 0;
        d.f = 0.0f;
        printf("OK,DRIVE,SQUARE,phases=%s%s%s,pin_duty=%.1f%%,freq=%uHz (at the MCU pin; IR2104 IN sees %.1f%%)\n",
               (r->mask & DRIVE_PHASE_A) ? "A" : "", (r->mask & DRIVE_PHASE_B) ? "B" : "",
               (r->mask & DRIVE_PHASE_C) ? "C" : "", r->value * 100.0f, (unsigned)d.cfg.carrier_hz,
               (d.cfg.opto_inverts ? 1.0f - r->value : r->value) * 100.0f);
        break;
    case REQ_SINE: {
        const int dir = r->flag ? -1 : 1;
        if (drive_spwm_mode() == DRIVE_SPWM_SINE && dir != d.dir) {
            printf("ERR,DRIVE,SINE,direction change needs a stop first (EEII 1) - DRIVE STOP, then DRIVE SINE\n");
            break;
        }
        const float f = r->value;
        if (drive_spwm_start_sine(f, m_for(f), reverse_for(dir)) == ESP_OK) {
            d.dir = dir;
            d.f = drive_spwm_freq();
            printf("OK,DRIVE,SINE,f=%.1fHz,m=%.2f,dir=%s,order=%s,carrier=%uHz\n", d.f, drive_spwm_m(),
                   dir > 0 ? "UP" : "DOWN", reverse_for(dir) ? "A-C-B" : "A-B-C", (unsigned)d.cfg.carrier_hz);
        } else {
            printf("ERR,DRIVE,SINE,could not start\n");
        }
        break;
    }
    case REQ_EN:
        set_drv_en(r->flag != 0);
        if (d.cfg.drv_en_bit < 0) printf("OK,DRIVE,EN,%d (no drive-enable pin - nothing switched)\n", d.drv_en);
        else printf("OK,DRIVE,EN,%d (J3.4 level %d)\n", d.drv_en, d.drv_en == d.cfg.drv_en_active_high ? 1 : 0);
        break;
    case REQ_BRAKE:
        set_brake(r->flag != 0);
        printf("OK,DRIVE,BRAKE,%s%s\n", d.brake_released ? "RELEASED" : "CLAMPED",
               d.cfg.brake_enabled ? "" : " (brake output disabled in main.c)");
        break;
    default:
        break;
    }
}

// -----------------------------------------------------------------------------
// Drive task: 100 Hz
// -----------------------------------------------------------------------------
static void drive_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    const float dt = TICK_MS / 1000.0f;

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(TICK_MS));
        const int64_t t = now_ms();

        poll_inputs();

        // Snapshot the latest command / requests.
        icd_downlink_t cmd;
        int64_t cmd_us;
        bool have_cmd, reset_req, zero_req;
        req_t reqs[4];
        int nreq = 0;
        xSemaphoreTake(d.lock, portMAX_DELAY);
        cmd = d.cmd;
        cmd_us = d.cmd_us;
        have_cmd = d.have_cmd;
        reset_req = d.reset_req;
        zero_req = d.zero_req;
        d.reset_req = d.zero_req = false;
        while (d.req_count) {                 // every queued console request, in order
            reqs[nreq++] = d.req[d.req_head];
            d.req_head = (uint8_t)((d.req_head + 1) % 4);
            d.req_count--;
        }
        xSemaphoreGive(d.lock);

        for (int i = 0; i < nreq; i++) {
            poll_inputs();                    // a fault must still win over a queued test command
            if ((d.faults || d.estop) && d.st != ST_FAULT) {
                all_off_now();
                go(ST_FAULT);
            }
            run_request(&reqs[i]);
        }

        // Hoist position ESTIMATE: integrate the speed the drive is actually producing.
        if (zero_req) {
            d.pos_mm = 0.0f;
            d.zeroed = true;
            d.limits_armed = d.cfg.hoist_limits;
            printf("RIG,DRIVE,ZERO,hoist position = 0 mm (hook on the ground)%s\n",
                   d.limits_armed ? ", travel limits armed" : "");
        }
        if (drive_spwm_mode() == DRIVE_SPWM_SINE && d.st != ST_TEST) {
            d.pos_mm += (float)d.dir * drive_spwm_freq() / d.cfg.f_max_hz * d.cfg.hoist_mm_s_at_fmax * dt;
        }

        // Faults and the E-stop stop everything immediately, in every state including TEST.
        if ((d.faults || d.estop) && d.st != ST_FAULT) {
            all_off_now();
            go(ST_FAULT);
        }

        // Dashboard command -> target direction and frequency.
        const bool fresh = have_cmd && (esp_timer_get_time() - cmd_us) < (int64_t)d.cfg.link_timeout_ms * 1000;
        const bool soft_stop = (cmd.mode_flags & ICD_MODE_SOFT_STOP) != 0;
        const bool hold_brake = (cmd.mode_flags & ICD_MODE_HOLD_BRAKE) != 0;
        int pct = (fresh && !soft_stop && !hold_brake) ? cmd.hoist_cmd : 0;
        if (pct > 0 && rig_tlm_overloaded()) pct = 0;                  // ICD IF13.0 overload inhibit: no lifting
        if (abs(pct) < d.cfg.cmd_deadband_pct) pct = 0;
        // Hoist travel limits (estimate, armed by Zero Position): no further motion past an end.
        int lim = 0;
        if (d.limits_armed) {
            if (d.pos_mm >= d.cfg.hoist_stroke_mm - d.cfg.hoist_limit_margin_mm) lim = 1;
            else if (d.pos_mm <= d.cfg.hoist_limit_margin_mm) lim = -1;
        }
        if (lim != d.at_limit && lim) {
            printf("RIG,DRIVE,LIMIT,%s limit reached (estimate %.0f mm) - no further %s until the hoist is reversed\n",
                   lim > 0 ? "top" : "bottom", d.pos_mm, lim > 0 ? "lifting" : "lowering");
        }
        d.at_limit = lim;
        if ((lim > 0 && pct > 0) || (lim < 0 && pct < 0)) pct = 0;
        const int tgt_dir = pct > 0 ? 1 : (pct < 0 ? -1 : 0);
        float tgt_f = (float)abs(pct) / 100.0f * d.cfg.f_max_hz;
        if (tgt_dir && tgt_f < d.cfg.f_start_hz) tgt_f = d.cfg.f_start_hz;
        const bool fast = !fresh || soft_stop;
        if (tgt_dir == 0) d.need_zero = false;

        switch (d.st) {
        case ST_FAULT:
            if (reset_req) {
                if (inputs_clear()) {
                    d.faults = 0;
                    d.estop = false;
                    d.need_zero = true;
                    go(ST_IDLE);
                    printf("RIG,DRIVE,RESET,faults cleared from the dashboard - set the hoist to 0 before driving again\n");
                } else {
                    printf("RIG,DRIVE,RESET refused - still active (E-stop pressed or current >= trip)\n");
                }
            }
            break;

        case ST_TEST:
            break;   // outputs are set by the console requests only

        case ST_IDLE:
            d.waiting_reverse = false;
            if (tgt_dir && !d.need_zero) {
                // EEII 1: stop first, then swap. A start in the opposite direction
                // waits until the motor has been at rest for reverse_dwell_ms.
                if (tgt_dir == -d.last_dir && (t - d.stopped_ms) < (int64_t)d.cfg.reverse_dwell_ms) {
                    d.waiting_reverse = true;
                    break;
                }
                d.dir = tgt_dir;
                d.f = d.cfg.f_start_hz;
                set_drv_en(true);
                drive_spwm_start_sine(d.f, m_for(d.f), reverse_for(d.dir));
                go(ST_STARTING);
            }
            break;

        case ST_STARTING:
            if (tgt_dir != d.dir || fast) {
                d.fast_stop = fast;
                go(ST_STOPPING);
            } else if (t - d.st_since_ms >= (int64_t)d.cfg.brake_delay_ms) {
                set_brake(true);   // motor is energised: now let the brake go
                go(ST_RUN);
            }
            break;

        case ST_RUN:
            if (tgt_dir != d.dir || fast) {
                d.fast_stop = fast;
                go(ST_STOPPING);
                break;
            }
            if (d.f < tgt_f) d.f = fminf(tgt_f, d.f + d.cfg.ramp_hz_s * dt);
            else if (d.f > tgt_f) d.f = fmaxf(tgt_f, d.f - d.cfg.ramp_hz_s * dt);
            drive_spwm_set_sine(d.f, m_for(d.f));
            break;

        case ST_STOPPING:
            if (d.brake_released) {
                // Same direction asked for again (not a lost link / soft stop): carry on.
                if (tgt_dir == d.dir && !fast && !d.fast_stop) {
                    go(ST_RUN);
                    break;
                }
                const float rate = (d.fast_stop || fast) ? d.cfg.stop_ramp_hz_s : d.cfg.ramp_hz_s;
                d.f = fmaxf(d.cfg.f_start_hz, d.f - rate * dt);
                drive_spwm_set_sine(d.f, m_for(d.f));
                if (d.f <= d.cfg.f_start_hz) {
                    set_brake(false);          // clamp at the lowest speed, motor still holding
                    d.st_since_ms = t;
                }
            } else if (t - d.st_since_ms >= (int64_t)d.cfg.brake_delay_ms) {
                all_off_now();                 // brake has closed: switching off, DRV_EN off
                d.fast_stop = false;
                go(ST_IDLE);
            }
            break;
        }
    }
}

// -----------------------------------------------------------------------------
// Public API
// -----------------------------------------------------------------------------
esp_err_t drive_start(const drive_cfg_t *cfg)
{
    memset(&d, 0, sizeof(d));
    d.cfg = *cfg;
    d.lock = xSemaphoreCreateMutexStatic(&d.lock_buf);
    d.in_fault = d.in_oc = -1;
    d.st = ST_IDLE;
    d.stopped_ms = -100000;
    d.cur_zero_v = cfg->cur_zero_v;
    d.cur_v_per_a = cfg->cur_v_per_a;
    d.cur_plaus_prev = true;
    s_def_zero = cfg->cur_zero_v;
    s_def_vpa = cfg->cur_v_per_a;
    s_def_trip_a = cfg->oc_trip_a;
    if (cfg->cur_enabled && cal_store_load("vfd", &d.cur_zero_v, &d.cur_v_per_a)) {   // v5.2.2
        d.cfg.cur_zero_v = d.cur_zero_v;   // auto-zero follows drift around the stored zero
        ESP_LOGI(TAG, "VFD current calibration from NVS: zero %.4f V, %.5f V/A (main.c: %.4f V, %.5f V/A; "
                 "DRIVE ICLEAR goes back to main.c)", d.cur_zero_v, d.cur_v_per_a, cfg->cur_zero_v, cfg->cur_v_per_a);
        if (fabsf(d.cur_zero_v - cfg->cur_zero_v) > 0.4f) {   // v5.4.1: taken before the 10k/11k divider
            ESP_LOGW(TAG, "stored VFD zero %.3f V is > 0.4 V from main.c %.3f V (divider changed?) - using main.c; "
                     "redo Zero + Calibrate", d.cur_zero_v, cfg->cur_zero_v);
            d.cur_zero_v = d.cfg.cur_zero_v = cfg->cur_zero_v;
            d.cur_v_per_a = cfg->cur_v_per_a;
            cal_store_clear("vfd");
            cal_store_clear("vfdn");
        }
        if (fabsf(d.cur_v_per_a) < CUR_VPA_MIN || fabsf(d.cur_v_per_a) > CUR_VPA_MAX) {   // v5.4.1
            ESP_LOGW(TAG, "stored VFD slope %.5f V/A is outside %.3f-%.3f V/A (old single-sample ICAL) - "
                     "using main.c %.5f V/A; keeping the stored zero. Redo Calibrate.",
                     d.cur_v_per_a, CUR_VPA_MIN, CUR_VPA_MAX, cfg->cur_v_per_a);
            d.cur_v_per_a = cfg->cur_v_per_a;
            cal_store_save("vfd", d.cur_zero_v, d.cur_v_per_a);
        }
        d.cur_v_per_a = fabsf(d.cur_v_per_a);
    }
    if (cfg->cur_enabled && cal_store_load_f("vfdn", &d.cur_noise_v)) {   // v5.4.1
        if (d.cur_noise_v < 0.0f || d.cur_noise_v > 0.030f) d.cur_noise_v = 0.0f;
        ESP_LOGI(TAG, "VFD current noise floor from NVS: %.2f mV RMS", d.cur_noise_v * 1000.0f);
    }

    // 1. DRV_EN off and brake clamped FIRST, before any switching can happen.
    if (mcp_shared_ok()) {
        const int en_off = cfg->drv_en_active_high ? 0 : 1;
        if (cfg->drv_en_bit >= 0 && mcp_shared_config_output(MCP23017_PORT_A, cfg->drv_en_bit, en_off) != ESP_OK) {
            ESP_LOGE(TAG, "DRV_EN (MCP GPA%d) could not be configured", cfg->drv_en_bit);
        }
        if (cfg->brake_enabled) {
            const int clamp = cfg->brake_release_high ? 0 : 1;
            mcp_shared_config_output(MCP23017_PORT_B, cfg->brake_bit, clamp);
            ESP_LOGI(TAG, "hoist brake J4.8 (GPB%d): %s = APPLIED (engaged), %s = released - set to APPLIED at boot",
                     cfg->brake_bit, clamp ? "HIGH" : "LOW", clamp ? "LOW" : "HIGH");
        }
        if (cfg->fault_enabled) mcp_shared_config_input(MCP23017_PORT_A, cfg->fault_bit, cfg->fault_pullup);
    }
    if (cfg->cur_enabled)   // v5.1: J6.7 on the shared ADC; v5.4.1: fast burst -> true RMS
        loadcell_set_aux_burst(cfg->cur_adc_channel, cfg->cur_period_ms, cfg->cur_window_ms ? cfg->cur_window_ms : 200);
    if (mcp_shared_ok()) {
        if (cfg->oc_enabled) mcp_shared_config_input(MCP23017_PORT_A, cfg->oc_bit, cfg->oc_pullup);
    } else {
        ESP_LOGE(TAG, "MCP23017 missing: DRV_EN (J3.4), brake (J4.8) and the fault inputs are NOT driven/read");
    }

    // 2. SPWM pins: created straight into the idle level.
    drive_spwm_cfg_t scfg = {
        .gpio_a = cfg->spwm_gpio_a,
        .gpio_b = cfg->spwm_gpio_b,
        .gpio_c = cfg->spwm_gpio_c,
        .carrier_hz = cfg->carrier_hz,
        .opto_inverts = cfg->opto_inverts,
        .idle_in_level = cfg->idle_in_level,
        .duty_min = cfg->duty_min,
        .duty_max = cfg->duty_max,
        .max_drive_strength = true,
    };
    esp_err_t err = drive_spwm_init(&scfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPWM init failed (%s) - drive NOT running", esp_err_to_name(err));
        return err;
    }

    d.present = true;
    xTaskCreate(drive_task, "drive", 4096, NULL, tskIDLE_PRIORITY + 4, NULL);
    ESP_LOGI(TAG, "hoist drive ready: f %.0f-%.0f Hz, V/f m=%.2f@%.0fHz (boost %.2f), ramp %.0f Hz/s "
                  "(stop %.0f Hz/s), brake delay %u ms, reverse dwell %u ms, UP=%s",
             cfg->f_start_hz, cfg->f_max_hz, cfg->m_max, cfg->f_base_hz, cfg->m_boost, cfg->ramp_hz_s,
             cfg->stop_ramp_hz_s, (unsigned)cfg->brake_delay_ms, (unsigned)cfg->reverse_dwell_ms,
             cfg->up_is_abc ? "A-B-C" : "A-C-B");
    drive_print("DRIVE");
    return ESP_OK;
}

void drive_on_move(const icd_downlink_t *cmd, int64_t now_us)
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

static uint8_t parse_phases(const char *s)
{
    if (!s || !strcmp(s, "ALL")) return DRIVE_PHASE_ALL;
    uint8_t m = 0;
    for (const char *p = s; *p; p++) {
        if (*p == 'A') m |= DRIVE_PHASE_A;
        else if (*p == 'B') m |= DRIVE_PHASE_B;
        else if (*p == 'C') m |= DRIVE_PHASE_C;
        else return 0;
    }
    return m;
}

static bool is_number(const char *s)
{
    if (!s || !*s) return false;
    char *end;
    strtof(s, &end);
    return *end == '\0' || *end == '%';
}

static void print_drive_help(void)
{
    printf("RIG,DRIVE,HELP,DRIVE [STATUS] | DRIVE SQUARE [A|B|C|AB..|ALL] [duty%%=50] | DRIVE SINE <Hz> [UP|DOWN] | "
           "DRIVE EN <0|1> | DRIVE BRAKE <CLAMP|RELEASE> | DRIVE STOP | DRIVE RESET | DRIVE ZERO | DRIVE IZERO | DRIVE ICAL <amps> | DRIVE ICLEAR | DRIVE ITRIP [A] [ms]\n");
    printf("RIG,DRIVE,HELP,SQUARE = fixed-duty %u Hz square at the MCU pin (the signal-generator test); "
           "SINE = 3-phase SPWM at a fixed frequency; both ignore the dashboard until DRIVE STOP\n",
           (unsigned)d.cfg.carrier_hz);
}

void drive_command(const char *sub, const char *a1, const char *a2)
{
    if (!d.present) {
        printf("ERR,DRIVE,drive firmware not running (see boot log)\n");
        return;
    }
    if (!sub || !strcmp(sub, "STATUS")) {
        drive_print("DRIVE");
        printf("OK,DRIVE\n");
        return;
    }
    if (!strcmp(sub, "HELP")) {
        print_drive_help();
        printf("OK,DRIVE,HELP\n");
        return;
    }

    req_t r = {.type = REQ_NONE};
    if (!strcmp(sub, "SQUARE")) {
        // DRIVE SQUARE            -> all phases, 50 %
        // DRIVE SQUARE A          -> phase A, 50 %
        // DRIVE SQUARE 30         -> all phases, 30 %
        // DRIVE SQUARE B 30       -> phase B, 30 %
        const char *ph = a1, *du = a2;
        if (is_number(a1)) {
            ph = NULL;
            du = a1;
        }
        r.type = REQ_SQUARE;
        r.mask = parse_phases(ph);
        r.value = du ? strtof(du, NULL) / 100.0f : 0.5f;
        if (!r.mask || r.value < 0.01f || r.value > 0.99f) {
            printf("ERR,usage: DRIVE SQUARE [A|B|C|AB|ALL] [duty 1-99 %%]\n");
            return;
        }
    } else if (!strcmp(sub, "SINE")) {
        r.type = REQ_SINE;
        r.value = a1 ? strtof(a1, NULL) : 0.0f;
        r.flag = (a2 && !strcmp(a2, "DOWN")) ? 1 : 0;
        if (r.value < 0.5f || r.value > 100.0f || (a2 && strcmp(a2, "UP") && strcmp(a2, "DOWN"))) {
            printf("ERR,usage: DRIVE SINE <0.5-100 Hz> [UP|DOWN]\n");
            return;
        }
    } else if (!strcmp(sub, "EN")) {
        if (!a1 || (strcmp(a1, "0") && strcmp(a1, "1") && strcmp(a1, "ON") && strcmp(a1, "OFF"))) {
            printf("ERR,usage: DRIVE EN <0|1>\n");
            return;
        }
        r.type = REQ_EN;
        r.flag = (!strcmp(a1, "1") || !strcmp(a1, "ON")) ? 1 : 0;
    } else if (!strcmp(sub, "BRAKE")) {
        if (!a1 || (strcmp(a1, "CLAMP") && strcmp(a1, "RELEASE") && strcmp(a1, "0") && strcmp(a1, "1"))) {
            printf("ERR,usage: DRIVE BRAKE <CLAMP|RELEASE>\n");
            return;
        }
        r.type = REQ_BRAKE;
        r.flag = (!strcmp(a1, "RELEASE") || !strcmp(a1, "1")) ? 1 : 0;
    } else if (!strcmp(sub, "STOP")) {
        r.type = REQ_STOP;
    } else if (!strcmp(sub, "RESET")) {
        r.type = REQ_RESET;
    } else if (!strcmp(sub, "IZERO")) {          // v5.1: VFD current sensor 0 A point (drive OFF)
        // v5.4.1: zero = mean and noise floor = AC RMS, both averaged over the last 4 bursts (2 s).
        if (d.drv_en || !d.cur_valid || d.ring_fill == 0) {
            printf("ERR,DRIVE,IZERO needs the drive off (DRV_EN disabled) and a fresh J6.7 reading\n");
            return;
        }
        float m = 0, a2 = 0;
        for (int i = 0; i < d.ring_fill; i++) { m += d.ring_mean[i]; a2 += d.ring_ac2[i]; }
        m /= d.ring_fill;
        const float noise = sqrtf(a2 / d.ring_fill);
        if (noise > 0.030f) {
            printf("ERR,DRIVE,IZERO refused - %.1f mV RMS of AC on J6.7 with the drive off (current flowing, or noise?)\n",
                   noise * 1000.0f);
            return;
        }
        d.cur_zero_v = m;
        d.cfg.cur_zero_v = m;
        d.cur_noise_v = noise;
        cal_store_save("vfd", d.cur_zero_v, d.cur_v_per_a);
        cal_store_save_f("vfdn", d.cur_noise_v);
        printf("OK,DRIVE,IZERO,0 A = %.4f V noise %.2f mV RMS = %.3f A (saved; optional: cur_zero_v = %.4ff in main.c)\n",
               m, noise * 1000.0f, noise / fabsf(d.cur_v_per_a), m);
        if (m > 2.0f)
            printf("RIG,DRIVE,SENSOR,0 A sits at %.3f V: ACS712 OUT looks UNDIVIDED (expected ~1.31 V through 10k / 11k "
                   "to ground) - check the 11 k reaches J6.4, then Zero + Calibrate again\n", m);
        return;
    } else if (!strcmp(sub, "ICLEAR")) {         // v5.2.2: forget the stored calibration
        cal_store_clear("vfd");
        cal_store_clear("vfdn");
        d.cur_zero_v = d.cfg.cur_zero_v = s_def_zero;
        d.cur_v_per_a = s_def_vpa;
        d.cur_noise_v = 0.0f;
        printf("OK,DRIVE,ICLEAR,back to main.c: zero %.4f V, %.5f V/A, no noise floor\n", d.cur_zero_v, d.cur_v_per_a);
        return;
    } else if (!strcmp(sub, "ICAL")) {           // v5.1: slope from a known current (clamp meter)
        // v5.4.1: drive RUNNING -> AC: slope = noise-corrected AC RMS / meter RMS (true-RMS meter).
        //         drive OFF, DC test current (battery) -> slope = (mean - zero) / meter DC.
        // Both averaged over the last 4 bursts (2 s): keep the current steady for 2 s before pressing.
        const float amps = a1 ? strtof(a1, NULL) : 0.0f;
        if (amps < 0.2f || !d.cur_valid || d.ring_fill == 0) {
            printf("ERR,usage: DRIVE ICAL <amps> while that known current flows (>= 0.2 A RMS, steady for 2 s)\n");
            return;
        }
        float m = 0, a2 = 0;
        for (int i = 0; i < d.ring_fill; i++) { m += d.ring_mean[i]; a2 += d.ring_ac2[i]; }
        m /= d.ring_fill;
        a2 /= d.ring_fill;
        float ac2 = a2 - d.cur_noise_v * d.cur_noise_v;
        if (ac2 < 0.0f) ac2 = 0.0f;
        const float ac = sqrtf(ac2), dc = fabsf(m - d.cur_zero_v);
        const bool running = drive_spwm_mode() == DRIVE_SPWM_SINE && drive_spwm_freq() > 0.0f;
        const bool use_ac = running || (d.cfg.cur_ac && ac > dc);
        const float sig = use_ac ? ac : dc;
        if (sig < 0.005f) {
            printf("ERR,DRIVE,ICAL refused - only %.1f mV %s on J6.7 for %.2f A (needs > 5 mV: more current, or is the "
                   "sensor in the measured lead?)\n", sig * 1000.0f, use_ac ? "AC RMS" : "DC", amps);
            return;
        }
        const float vpa = sig / amps;
        if (vpa < CUR_VPA_MIN || vpa > CUR_VPA_MAX) {
            printf("ERR,DRIVE,ICAL refused - %.1f mV %s for %.2f A = %.5f V/A, outside %.3f-%.3f V/A "
                   "(meter reading wrong / not true RMS, or current not steady?) - not saved\n",
                   sig * 1000.0f, use_ac ? "AC RMS" : "DC", amps, vpa, CUR_VPA_MIN, CUR_VPA_MAX);
            return;
        }
        d.cur_v_per_a = vpa;
        cal_store_save("vfd", d.cur_zero_v, d.cur_v_per_a);
        printf("OK,DRIVE,ICAL,%s %.2f mV RMS at %.2f A, zero %.4f V, noise %.2f mV -> %.5f V/A (saved; optional: cur_v_per_a = %.5ff in main.c)\n",
               use_ac ? "AC" : "DC", sig * 1000.0f, amps, d.cur_zero_v, d.cur_noise_v * 1000.0f, d.cur_v_per_a, d.cur_v_per_a);
        return;
    } else if (!strcmp(sub, "ITRIP")) {          // v5.5.1: overcurrent trip level (and time) from the console
        if (!a1) {
            printf("OK,DRIVE,ITRIP,%.2f A RMS for %u ms (now %.2f A) - DRIVE ITRIP <0.3-10 A> [100-10000 ms]\n",
                   d.cfg.oc_trip_a, (unsigned)d.cfg.oc_trip_ms, d.cur_a);
            return;
        }
        const float amps = is_number(a1) ? strtof(a1, NULL) : -1.0f;
        const float ms = (a2 && is_number(a2)) ? strtof(a2, NULL) : (float)d.cfg.oc_trip_ms;
        if (amps < 0.3f || amps > 10.0f || ms < 100.0f || ms > 10000.0f) {
            printf("ERR,usage: DRIVE ITRIP <0.3-10 A RMS> [100-10000 ms] (now %.2f A, %u ms)\n", d.cfg.oc_trip_a,
                   (unsigned)d.cfg.oc_trip_ms);
            return;
        }
        xSemaphoreTake(d.lock, portMAX_DELAY);
        d.cfg.oc_trip_a = amps;
        d.cfg.oc_trip_ms = (uint32_t)ms;
        d.oc_since_ms = 0;                       // restart the timer against the new level
        xSemaphoreGive(d.lock);
        printf("OK,DRIVE,ITRIP,%.2f A RMS for %u ms (until reboot; main.c default %.2f A)%s\n", amps, (unsigned)ms,
               s_def_trip_a, amps > 3.0f ? " - WARNING: above the 3 A agreed with EEII 1" : "");
        return;
    } else if (!strcmp(sub, "ZERO")) {
        xSemaphoreTake(d.lock, portMAX_DELAY);
        d.zero_req = true;               // same as the dashboard Zero Position button
        xSemaphoreGive(d.lock);
        printf("OK,DRIVE,ZERO\n");
        return;
    } else {
        print_drive_help();
        printf("ERR,unknown DRIVE command '%s'\n", sub);
        return;
    }

    xSemaphoreTake(d.lock, portMAX_DELAY);
    const bool busy = d.req_count >= 4;
    if (!busy) {
        d.req[(d.req_head + d.req_count) % 4] = r;
        d.req_count++;
    }
    xSemaphoreGive(d.lock);
    if (busy) printf("ERR,DRIVE,busy - 4 DRIVE commands already waiting\n");
    // The drive task executes it within 10 ms and prints OK/ERR.
}

void drive_get_status(drive_status_t *out)
{
    memset(out, 0, sizeof(*out));
    out->present = d.present;
    if (!d.present) {
        out->state = "OFF";
        return;
    }
    out->test_mode = d.st == ST_TEST;
    out->state = (d.st == ST_IDLE && d.waiting_reverse) ? "REVERSE_DWELL" : ST_NAME[d.st];
    out->drv_en = d.drv_en;
    out->brake_released = d.brake_released;
    out->freq_hz = drive_spwm_freq();
    out->m = drive_spwm_m();
    out->dir = (drive_spwm_mode() == DRIVE_SPWM_SINE) ? d.dir : 0;
    out->speed_pct = (float)out->dir * out->freq_hz / d.cfg.f_max_hz * 100.0f;
    out->hoist_vel_mm_s = (float)out->dir * out->freq_hz / d.cfg.f_max_hz * d.cfg.hoist_mm_s_at_fmax;
    out->fault_flags = d.faults;
    out->hoist_pos_mm = d.pos_mm;
    out->limits_armed = d.limits_armed;
    out->zeroed = d.zeroed;
    out->at_limit = d.at_limit;
    out->current_valid = d.cur_valid;
    out->vfd_current_a = d.cur_valid ? d.cur_a : 0.0f;
    out->vfd_sensor_v = d.cur_v;
    out->vfd_ac_v = d.cur_ac_v;
    out->estop_latched = d.estop;
}

void drive_print(const char *tag)
{
    drive_status_t s;
    drive_get_status(&s);
    const drive_spwm_mode_t mode = drive_spwm_mode();
    const uint8_t mask = drive_spwm_phase_mask();
    printf("RIG,%s,state=%s,spwm=%s,carrier=%uHz,f=%.1f,m=%.2f,dir=%s,phases=%s%s%s,pin_duty=%.1f,drv_en=%d,"
           "brake=%s,faults=%02X,in_fault_j3_5=%d,in_oc_j3_8=%d,isr=%u,hoist_pos_est=%.0f,limits=%d,at_limit=%d,vfd_i=%.2f,vfd_v=%.3f,i_zero=%.4f,v_per_a=%.5f,i_valid=%d,estop=%d,"
           "vfd_ac_mv=%.2f,i_noise_mv=%.2f,vfd_dc_a=%.2f,i_n=%u,i_win_ms=%.0f,i_clip=%d,i_mode=%s\n",
           tag, s.state, mode == DRIVE_SPWM_SINE ? "SINE" : (mode == DRIVE_SPWM_FIXED ? "SQUARE" : "IDLE"),
           (unsigned)d.cfg.carrier_hz, s.freq_hz, s.m, s.dir > 0 ? "UP" : (s.dir < 0 ? "DOWN" : "-"),
           (mask & DRIVE_PHASE_A) ? "A" : "", (mask & DRIVE_PHASE_B) ? "B" : "", (mask & DRIVE_PHASE_C) ? "C" : "",
           mode == DRIVE_SPWM_FIXED ? drive_spwm_fixed_duty() * 100.0f : 0.0f, s.drv_en,
           s.brake_released ? "RELEASED" : "CLAMPED", s.fault_flags, d.in_fault, d.in_oc,
           (unsigned)drive_spwm_isr_count(), s.hoist_pos_mm, s.limits_armed, s.at_limit, s.vfd_current_a, s.vfd_sensor_v, d.cur_zero_v, d.cur_v_per_a, s.current_valid, s.estop_latched,
           d.cur_ac_v * 1000.0f, d.cur_noise_v * 1000.0f, d.cur_dc_a, (unsigned)d.cur_n, d.cur_win_us / 1000.0f,
           d.cur_clip, d.cfg.cur_ac ? "AC_RMS" : "TOTAL_RMS");
}
