// estop.c - physical emergency-stop input (v5.1). See estop.h.
#include "estop.h"

#include <stdio.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "estop";
#define POLL_MS 5

static estop_cfg_t s_cfg;
static volatile bool s_active, s_present;
static volatile uint32_t s_count;
static int s_raw_level = -1;

static void estop_task(void *arg)
{
    (void)arg;
    int stable_ms = 0;
    bool raw_prev = false;
    for (;;) {
        s_raw_level = gpio_get_level(s_cfg.gpio);
        const bool raw = s_raw_level == s_cfg.active_level;
        stable_ms = (raw == raw_prev) ? stable_ms + POLL_MS : 0;
        raw_prev = raw;
        if (stable_ms >= (int)s_cfg.debounce_ms && raw != s_active) {
            s_active = raw;
            if (raw) s_count++;
            printf("RIG,ESTOP,%s\n", raw ? "PRESSED - hoist and trolley stopped at once, brake clamped, magnet keeps holding"
                                         : "RELEASED - press Reset on the dashboard to drive again");
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

void estop_start(const estop_cfg_t *cfg)
{
    s_cfg = *cfg;
    if (!cfg->enabled) {
        ESP_LOGW(TAG, "E-stop input disabled in main.c");
        return;
    }
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << cfg->gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = cfg->pullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&io) != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d could not be configured - E-stop NOT active", cfg->gpio);
        return;
    }
    // Read the button straight away, so a button already pressed at power-up counts.
    s_active = gpio_get_level(cfg->gpio) == cfg->active_level;
    s_present = true;
    xTaskCreate(estop_task, "estop", 2560, NULL, configMAX_PRIORITIES - 2, NULL);
    ESP_LOGI(TAG, "E-stop on GPIO%d (J7.10), pressed = %s, debounce %u ms%s", cfg->gpio,
             cfg->active_level ? "HIGH" : "LOW", (unsigned)cfg->debounce_ms, s_active ? " - PRESSED AT BOOT" : "");
}

bool estop_active(void) { return s_present && s_active; }
bool estop_present(void) { return s_present; }
uint32_t estop_count(void) { return s_count; }

void estop_print(const char *tag)
{
    printf("RIG,%s,present=%d,pressed=%d,pin_level=%d,presses=%u\n", tag, s_present, s_present && s_active, s_raw_level,
           (unsigned)s_count);
}
