// =============================================================================
// status_light.h - external status light (signal tower) driven by the crane MCU (v5.1)
// =============================================================================
// Light: LTE-5002T-ROG, 24 V DC, one dome, Red / Orange (amber) / Green, no buzzer.
// Wires: RED, YELLOW (= amber), GREEN, GREY (= common). Outputs (wiring document Rev B):
//   J3.7  GPA4  RED      J3.8  GPA5  AMBER (yellow wire)      J3.9  GPA6  GREEN      (J3.10 free)
// The MCP23017 gives 3.3 V at a few mA per pin: each colour needs a driver between J3.x
// and the 24 V lamp (see safety/README.md and safety/wiring/*.png).
//
// What the light shows (highest priority wins):
//   all on 1.5 s ............. lamp test at boot (bulb + wiring check)
//   RED steady ............... E-stop pressed or latched
//   RED flashing 2 Hz ........ drive fault latched (overcurrent) - Reset needed
//   AMBER steady ............. warning: overload, magnet not holding, encoder fault, rail / hoist limit
//   AMBER flashing 2 Hz ...... lost link (safe hold) or soft stop
//   AMBER+GREEN alternate .... console test / PINTEST running (dashboard ignored)
//   GREEN flashing 2 Hz ...... moving (hoist or trolley)
//   GREEN steady ............. ready, link OK, idle
//   AMBER flashing 0.5 Hz .... waiting for the first link from the dashboard
// =============================================================================
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool enabled;
    int red_bit, amber_bit, green_bit, buzzer_bit;   // MCP23017 port A bits (-1 = not fitted)
    bool active_high;                                 // driver input: HIGH = lamp on
    bool buzzer_enabled;                              // beep on E-stop (and lamp test)
    bool buzzer_on_move;                              // short beeps while moving
    uint32_t lamp_test_ms;                            // all on at boot
} status_light_cfg_t;

void status_light_start(const status_light_cfg_t *cfg);
/** Console: LIGHT [STATUS|TEST|AUTO] | LIGHT <R|A|G|B> <0|1> (manual until LIGHT AUTO). */
void status_light_command(const char *a1, const char *a2);
void status_light_print(const char *tag);
