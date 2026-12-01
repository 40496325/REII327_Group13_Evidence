// cal_store.h - v5.2.2: keeps current-sensor calibrations (zero volts + volts per amp)
// in NVS, like the load cell keeps its scale, so DRIVE IZERO / ICAL and MAGNET ZERO / CAL
// (also sent from the dashboard) survive a reboot. main.c holds the defaults used when
// nothing is stored, or after DRIVE ICLEAR / MAGNET CALCLEAR.
#pragma once
#include <stdbool.h>

// key: "vfd" (EEII 1, J6.7) or "mag" (EEII 2, J6.8). Returns true when a stored pair was loaded.
bool cal_store_load(const char *key, float *zero_v, float *v_per_a);
void cal_store_save(const char *key, float zero_v, float v_per_a);
void cal_store_clear(const char *key);

// v5.4.1: one extra float per key (e.g. "vfdn" = VFD current-sensor noise floor, V RMS).
bool cal_store_load_f(const char *key, float *value);
void cal_store_save_f(const char *key, float value);
