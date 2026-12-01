// cal_store.c - v5.2.2: current-sensor calibrations in NVS. See cal_store.h.
#include "cal_store.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "nvs.h"

#define NS "curcal"

typedef struct {
    float zero_v, v_per_a;
} pair_t;

bool cal_store_load(const char *key, float *zero_v, float *v_per_a)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) return false;
    pair_t p;
    size_t len = sizeof(p);
    const bool ok = nvs_get_blob(h, key, &p, &len) == ESP_OK && len == sizeof(p) && isfinite(p.zero_v) &&
                    isfinite(p.v_per_a) && p.v_per_a != 0.0f;
    nvs_close(h);
    if (ok) {
        *zero_v = p.zero_v;
        *v_per_a = p.v_per_a;
    }
    return ok;
}

void cal_store_save(const char *key, float zero_v, float v_per_a)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) {
        printf("RIG,WARN,calibration '%s' not saved (NVS not available) - it is lost at reboot\n", key);
        return;
    }
    const pair_t p = {zero_v, v_per_a};
    if (nvs_set_blob(h, key, &p, sizeof(p)) != ESP_OK || nvs_commit(h) != ESP_OK) {
        printf("RIG,WARN,calibration '%s' not saved (NVS write failed)\n", key);
    }
    nvs_close(h);
}

void cal_store_clear(const char *key)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_erase_key(h, key);
    nvs_commit(h);
    nvs_close(h);
}

bool cal_store_load_f(const char *key, float *value)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) return false;
    float v;
    size_t len = sizeof(v);
    const bool ok = nvs_get_blob(h, key, &v, &len) == ESP_OK && len == sizeof(v) && isfinite(v);
    nvs_close(h);
    if (ok) *value = v;
    return ok;
}

void cal_store_save_f(const char *key, float value)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) {
        printf("RIG,WARN,calibration '%s' not saved (NVS not available) - it is lost at reboot\n", key);
        return;
    }
    if (nvs_set_blob(h, key, &value, sizeof(value)) != ESP_OK || nvs_commit(h) != ESP_OK) {
        printf("RIG,WARN,calibration '%s' not saved (NVS write failed)\n", key);
    }
    nvs_close(h);
}
