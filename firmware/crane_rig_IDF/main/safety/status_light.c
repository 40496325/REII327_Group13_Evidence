// status_light.c - external status light (v5.1). See status_light.h for the patterns.
#include "status_light.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "estop.h"
#include "mcp_shared.h"
#include "pintest.h"
#include "rig_config.h"
#include "rig_telemetry.h"
#include "status_led.h"     // v5.2.1: board RGB LED follows E-stop / fault
#if RIG_ENABLE_DRIVE
#include "drive_control.h"
#endif
#if RIG_ENABLE_TROLLEY
#include "trolley_control.h"
#endif
#if RIG_ENABLE_MAGNET
#include "magnet_control.h"
#endif

static const char *TAG = "light";
#define TICK_MS 50

enum { L_R = 1, L_A = 2, L_G = 4, L_B = 8 };

static status_light_cfg_t s_cfg;
static bool s_present;
static volatile bool s_manual;
static volatile uint8_t s_manual_mask;
static volatile int64_t s_test_until_ms;
static uint8_t s_lamps;          // last applied L_* mask
static const char *s_reason = "BOOT";

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

static bool blink(int64_t t, int period_ms) { return (t % period_ms) < period_ms / 2; }

static void apply(uint8_t lamps)
{
    if (lamps == s_lamps) return;
    uint8_t mask = 0, lv = 0;
    const int bits[4] = {s_cfg.red_bit, s_cfg.amber_bit, s_cfg.green_bit, s_cfg.buzzer_bit};
    for (int i = 0; i < 4; i++) {
        if (bits[i] < 0 || bits[i] > 7) continue;
        if (i == 3 && !s_cfg.buzzer_enabled) lamps &= (uint8_t)~L_B;
        const bool on = (lamps >> i) & 1;
        mask |= (uint8_t)(1u << bits[i]);
        if (on == s_cfg.active_high) lv |= (uint8_t)(1u << bits[i]);
    }
    if (mcp_shared_write_mask(MCP23017_PORT_A, mask, lv) == ESP_OK) s_lamps = lamps;
}

// Decide the pattern from the state of every module.
static uint8_t pattern(int64_t t)
{
    bool estop = estop_active(), fault = false, warn = false, moving = false, test = pintest_running();
#if RIG_ENABLE_DRIVE
    drive_status_t ds;
    drive_get_status(&ds);
    if (ds.present) {
        estop |= ds.estop_latched;
        fault |= ds.fault_flags != 0;
        warn |= ds.at_limit != 0;
        moving |= ds.freq_hz > 0.0f && ds.dir != 0;
        test |= ds.test_mode;
    }
#endif
#if RIG_ENABLE_TROLLEY
    trolley_status_t ts;
    trolley_get_status(&ts);
    if (ts.present) {
        estop |= ts.estop_latched;
        warn |= ts.encoder_fault || ts.rail_limit;
        moving |= ts.duty_pct > 0.0f && ts.dir != 0;
        test |= ts.test_mode;
    }
#endif
#if RIG_ENABLE_MAGNET
    magnet_status_t ms;
    magnet_get_status(&ms);
    warn |= ms.status == 2;
    test |= ms.test_mode;
#endif
    warn |= rig_tlm_overloaded();
    const bool linked = rig_tlm_link_ok();
    const bool lost = rig_tlm_ever_linked() && !linked;

    if (estop) {
        s_reason = "ESTOP";
        return L_R | ((t % 2000) < 200 ? L_B : 0);
    }
    if (fault) {
        s_reason = "FAULT";
        return blink(t, 500) ? L_R : 0;
    }
    if (test) {
        s_reason = "TEST";
        return blink(t, 1000) ? L_A : L_G;
    }
    if (warn) {
        s_reason = "WARNING";
        return L_A;
    }
    if (lost || (linked && rig_tlm_soft_stop())) {
        s_reason = lost ? "LINK_LOST" : "SOFT_STOP";
        return blink(t, 500) ? L_A : 0;
    }
    if (moving) {
        s_reason = "MOVING";
        return (blink(t, 500) ? L_G : 0) | (s_cfg.buzzer_on_move && (t % 1000) < 80 ? L_B : 0);
    }
    if (linked) {
        s_reason = "READY";
        return L_G;
    }
    s_reason = "WAIT_LINK";
    return blink(t, 2000) ? L_A : 0;
}

static void light_task(void *arg)
{
    (void)arg;
    const int64_t boot_end = now_ms() + s_cfg.lamp_test_ms;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(TICK_MS));
        const int64_t t = now_ms();
        uint8_t l;
        if (t < boot_end || t < s_test_until_ms) {
            s_reason = "LAMP_TEST";
            l = L_R | L_A | L_G | ((t % 1000) < 200 ? L_B : 0);
        } else if (s_manual) {
            s_reason = "MANUAL";
            l = s_manual_mask;
        } else {
            l = pattern(t);
        }
        // v5.2.1: the board's RGB LED shows the same latched states as the tower light:
        // fast red flash = E-stop, red breathing = fault, both until Reset on the dashboard.
        const char *shown = s_reason;
        if (strcmp(shown, "ESTOP") && strcmp(shown, "FAULT")) (void)pattern(t);   // lamp test / manual
        status_led_set_alarm(!strcmp(s_reason, "ESTOP") ? STATUS_LED_ESTOP
                             : !strcmp(s_reason, "FAULT") ? STATUS_LED_FAULT : STATUS_LED_NORMAL);
        s_reason = shown;
        apply(l);
    }
}

void status_light_start(const status_light_cfg_t *cfg)
{
    s_cfg = *cfg;
    if (!cfg->enabled) {
        ESP_LOGW(TAG, "status light disabled in main.c");
        return;
    }
    if (!mcp_shared_ok()) {
        ESP_LOGE(TAG, "MCP23017 missing - status light not driven");
        return;
    }
    const int off = cfg->active_high ? 0 : 1;
    const int bits[4] = {cfg->red_bit, cfg->amber_bit, cfg->green_bit, cfg->buzzer_bit};
    for (int i = 0; i < 4; i++) {
        if (bits[i] >= 0 && bits[i] <= 7) mcp_shared_config_output(MCP23017_PORT_A, bits[i], off);
    }
    s_lamps = 0;
    s_present = true;
    xTaskCreate(light_task, "light", 3072, NULL, tskIDLE_PRIORITY + 2, NULL);
    ESP_LOGI(TAG, "status light: R GPA%d (J3.7) A GPA%d (J3.8) G GPA%d (J3.9) buzzer GPA%d (J3.10)%s, %s", cfg->red_bit,
             cfg->amber_bit, cfg->green_bit, cfg->buzzer_bit, cfg->buzzer_enabled ? "" : " off",
             cfg->active_high ? "HIGH = on" : "LOW = on");
}

void status_light_print(const char *tag)
{
    printf("RIG,%s,present=%d,showing=%s,R=%d,A=%d,G=%d,B=%d,mode=%s\n", tag, s_present, s_reason, s_lamps & L_R ? 1 : 0,
           s_lamps & L_A ? 1 : 0, s_lamps & L_G ? 1 : 0, s_lamps & L_B ? 1 : 0, s_manual ? "MANUAL" : "AUTO");
}

void status_light_command(const char *a1, const char *a2)
{
    if (!s_present) {
        printf("ERR,LIGHT,not running (disabled in main.c or MCP23017 missing)\n");
        return;
    }
    if (!a1 || !strcmp(a1, "STATUS")) {
        status_light_print("LIGHT");
        return;
    }
    if (!strcmp(a1, "AUTO")) {
        s_manual = false;
        printf("OK,LIGHT,AUTO\n");
        return;
    }
    if (!strcmp(a1, "TEST")) {
        s_test_until_ms = now_ms() + 3000;
        printf("OK,LIGHT,TEST,all lamps on for 3 s\n");
        return;
    }
    uint8_t bit = 0;
    if (!strcmp(a1, "R")) bit = L_R;
    else if (!strcmp(a1, "A")) bit = L_A;
    else if (!strcmp(a1, "G")) bit = L_G;
    else if (!strcmp(a1, "B")) bit = L_B;
    if (!bit || !a2 || (strcmp(a2, "0") && strcmp(a2, "1"))) {
        printf("ERR,usage: LIGHT [STATUS|TEST|AUTO] | LIGHT <R|A|G|B> <0|1>\n");
        return;
    }
    if (!s_manual) s_manual_mask = 0;
    s_manual = true;
    s_manual_mask = !strcmp(a2, "1") ? (uint8_t)(s_manual_mask | bit) : (uint8_t)(s_manual_mask & ~bit);
    printf("OK,LIGHT,%s,%s (manual until LIGHT AUTO)\n", a1, a2);
}
