// =============================================================================
// estop.h - physical emergency-stop input (v5.1, 19 Nov 2026)
// =============================================================================
// Red mushroom push-button (twist to release), NO contact, wired between
// J7.10 (GPIO10, silkscreen B / IO_B, free in the wiring document) and GND
// (J3.12). Pressed = contact closed = pin LOW.
//
// What pressing it does (each module reads estop_active() every tick):
//   hoist drive  : SPWM idle, DRV_EN -> disable, brake clamps AT ONCE (no ramp)
//   trolley      : ENA 0 %, IN coast AT ONCE
//   magnet       : unchanged - it keeps holding (never drop the load)
//   telemetry    : Table 34 health b1 (E-stop) set
//   status light : red steady
// Latched: after twisting the button out, the dashboard Reset (or DRIVE RESET /
// TROLLEY RESET) is needed before anything moves again.
//
// NOTE: this is a FIRMWARE stop. It relies on the MCU running. See main.c for
// the hardware back-up using the button's second contact.
// =============================================================================
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool enabled;
    int gpio;                 // J7.10 = GPIO10
    bool pullup;              // internal ~45 k pull-up (add an external 4.7 k for long wires)
    int active_level;         // 0 = pressed pulls LOW (NO contact to GND)
    uint32_t debounce_ms;     // must be stable this long to change state
} estop_cfg_t;

void estop_start(const estop_cfg_t *cfg);
/** Debounced: true while the button is pressed (or the input says so). */
bool estop_active(void);
/** True if the E-stop is configured and running. */
bool estop_present(void);
/** Number of presses since boot. */
uint32_t estop_count(void);
void estop_print(const char *tag);
