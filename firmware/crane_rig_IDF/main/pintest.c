// =============================================================================
// pintest.c - PINTEST: step every crane output and print every input (v5.0)
// =============================================================================
// For ICD Table 43 stage 4 (unpowered signal handshake with every package).
// RUN WITH THE HIGH VOLTAGE, MOTOR AND MAGNET SUPPLIES OFF.
// v5.3.1 (22 Nov): pins printed as breakout terminal = header pin (A1.11=J7.9);
//   ENA and ENB stepped separately (22 steps, ~44 s).
//
// Console (COM12):  PINTEST        run the whole sequence (~50 s)
//                   PINTEST STOP   abort: every module back to its safe state
//
// Each step holds for PINTEST_STEP_MS and prints one line
//   RIG,PINTEST,<n>/<total>,<header pin>,<signal>,<what is set>,<what to measure>
// so the result can be copied into handshake.csv. It only uses the modules'
// own console test commands, so the outputs go through exactly the same code
// as in normal use. Pins are only those in the wiring document (final pinout).
// =============================================================================
#include "pintest.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "rig_config.h"
#include "loadcell.h"
#include "estop.h"
#include "status_light.h"
#if RIG_ENABLE_DRIVE
#include "drive_control.h"
#endif
#if RIG_ENABLE_TROLLEY
#include "trolley_control.h"
#endif
#if RIG_ENABLE_MAGNET
#include "magnet_control.h"
#endif

#define PINTEST_STEP_MS 2000

typedef enum { MOD_TROLLEY, MOD_DRIVE, MOD_MAGNET, MOD_LIGHT } mod_t;

typedef struct {
    mod_t mod;
    const char *sub, *a1, *a2;  // the module's own console command
    const char *pin, *signal, *set, *measure;
} step_t;

static const step_t STEPS[] = {
    // Pin field = breakout terminal (A1 = 24-way rail, B1 = 8-way rail) = MCU header pin (v5.3.1).
    // MCTR 1 trolley (IF1.0). ENA and ENB are stepped separately so a swapped A1.8 / A1.11 shows up.
    {MOD_TROLLEY, "PWM", "25", "0", "A1.11=J7.9", "LAT_PWM_ENA", "ENA 5 kHz 25 % / ENB 0 %", "scope A1.11: 5 kHz 25 % 0/3.3 V; A1.8 0 V"},
    {MOD_TROLLEY, "PWM", "0", "25", "A1.8=J7.4", "LAT_PWM_ENB", "ENB 5 kHz 25 % / ENA 0 %", "scope A1.8: 5 kHz 25 % 0/3.3 V; A1.11 0 V"},
    {MOD_TROLLEY, "IN", "FWD", NULL, "A1.9=J4.4 A1.10=J4.5", "IN1/IN2", "IN1 HIGH IN2 LOW", "A1.9 3.3 V; A1.10 0 V"},
    {MOD_TROLLEY, "IN", "REV", NULL, "A1.9=J4.4 A1.10=J4.5", "IN1/IN2", "IN1 LOW IN2 HIGH", "A1.9 0 V; A1.10 3.3 V"},
    {MOD_TROLLEY, "STOP", NULL, NULL, "A1.8-A1.11", "trolley", "all off", "0 V on A1.8 A1.9 A1.10 A1.11"},
    // MCTR 2 hoist brake (IF15.0)
    {MOD_DRIVE, "BRAKE", "RELEASE", NULL, "A1.5=J4.8", "HOIST_BRAKE", "release", "A1.5 3.3 V (HIGH = released)"},
    {MOD_DRIVE, "BRAKE", "CLAMP", NULL, "A1.5=J4.8", "HOIST_BRAKE", "apply", "A1.5 0 V (LOW = applied / engaged)"},
    // EEII 1 drive (IF6.0). No DRV_EN pin (EEII 1 21 Nov; group 22 Nov: A1.16 stays unconnected).
    {MOD_DRIVE, "SQUARE", "A", "50", "A1.13=J7.8", "VFD_SPWM_A", "10 kHz 50 %", "scope A1.13 only (A1.14 A1.15 idle HIGH)"},
    {MOD_DRIVE, "SQUARE", "B", "50", "A1.14=J7.7", "VFD_SPWM_B", "10 kHz 50 %", "scope A1.14 only (A1.13 A1.15 idle HIGH)"},
    {MOD_DRIVE, "SQUARE", "C", "50", "A1.15=J7.6", "VFD_SPWM_C", "10 kHz 50 %", "scope A1.15 only (A1.13 A1.14 idle HIGH)"},
    {MOD_DRIVE, "STOP", NULL, NULL, "A1.13-A1.15 A1.5", "drive", "all off", "A1.13-A1.15 idle HIGH 3.3 V; A1.5 0 V (brake applied)"},
    // EEII 2 magnet (IF12.0)
    // v5.4.3: MAG_LOGIC (J3.6 / A1.21) not used - PWM only, 99 % on / 10 % off.
    {MOD_MAGNET, "ON", NULL, NULL, "A1.22=J7.5", "MAG_PWM", "20 kHz 99 % (on)", "scope A1.22: 20 kHz 99 % (50 us period)"},
    {MOD_MAGNET, "STOP", NULL, NULL, "A1.22=J7.5", "magnet", "released", "A1.22 20 kHz 10 % (off)"},
    // REII status light (v5.1)
    {MOD_LIGHT, "R", "1", NULL, "B1.4=J3.7", "LIGHT_RED", "on", "B1.4 3.3 V; red lamp on"},
    {MOD_LIGHT, "R", "0", NULL, "B1.4=J3.7", "LIGHT_RED", "off", "B1.4 0 V"},
    {MOD_LIGHT, "A", "1", NULL, "B1.3=J3.8", "LIGHT_AMBER", "on", "B1.3 3.3 V; amber lamp on"},
    {MOD_LIGHT, "A", "0", NULL, "B1.3=J3.8", "LIGHT_AMBER", "off", "B1.3 0 V"},
    {MOD_LIGHT, "G", "1", NULL, "B1.2=J3.9", "LIGHT_GREEN", "on", "B1.2 3.3 V; green lamp on"},
    {MOD_LIGHT, "G", "0", NULL, "B1.2=J3.9", "LIGHT_GREEN", "off", "B1.2 0 V"},
    {MOD_LIGHT, "AUTO", NULL, NULL, "B1.2-B1.4", "light", "back to automatic", "pattern = TEST (amber + green alternating)"},
};
#define N_STEPS (int)(sizeof(STEPS) / sizeof(STEPS[0]))

static volatile bool s_running, s_abort;

static void send(mod_t m, const char *sub, const char *a1, const char *a2)
{
    switch (m) {
#if RIG_ENABLE_TROLLEY
    case MOD_TROLLEY: trolley_command(sub, a1, a2); break;
#endif
#if RIG_ENABLE_DRIVE
    case MOD_DRIVE: drive_command(sub, a1, a2); break;
#endif
#if RIG_ENABLE_MAGNET
    case MOD_MAGNET: magnet_command(sub, a1, a2); break;
#endif
    case MOD_LIGHT: status_light_command(sub, a1); break;
    default: printf("RIG,PINTEST,module not built in - step skipped\n"); break;
    }
}

static void all_safe(void)
{
    send(MOD_TROLLEY, "STOP", NULL, NULL);
    send(MOD_DRIVE, "STOP", NULL, NULL);
    send(MOD_MAGNET, "STOP", NULL, NULL);
    send(MOD_LIGHT, "AUTO", NULL, NULL);
}

static void print_inputs(void)
{
    printf("RIG,PINTEST,INPUTS,B1.6=J7.10 E-stop = ESTOP pressed | A1.12=J7.12 ENC_A = TROLLEY counts | "
           "B1.8=J7.11 ENC_B = TROLLEY SIDES counts_b | A1.23=J6.8 MAG_CURR_IN = MAGNET sensor_v | "
           "A1.17=J6.7 VFD_CURR_IN = DRIVE vfd_v | A1.3/A1.4=J6.5/J6.6 load cell = LOAD kg\n");
    estop_print("PINTEST,ESTOP");
#if RIG_ENABLE_DRIVE
    drive_print("PINTEST,DRIVE");
#endif
#if RIG_ENABLE_TROLLEY
    trolley_print("PINTEST,TROLLEY");
#endif
#if RIG_ENABLE_MAGNET
    magnet_print("PINTEST,MAGNET");
#endif
    loadcell_print("PINTEST,LOAD");
}

static void pintest_task(void *arg)
{
    (void)arg;
    printf("RIG,PINTEST,START,%d steps x %d ms - HV, motor and magnet supplies must be OFF. "
           "Dashboard commands are ignored until the end. PINTEST STOP aborts.\n",
           N_STEPS, PINTEST_STEP_MS);
    send(MOD_TROLLEY, "RESET", NULL, NULL);   // v5.3.2: a latched trip (e.g. noise on a floating encoder
                                              // input) would refuse the trolley steps 1-5
    send(MOD_DRIVE, "RESET", NULL, NULL);
    print_inputs();
    int i = 0;
    for (; i < N_STEPS && !s_abort; i++) {
        const step_t *st = &STEPS[i];
        send(st->mod, st->sub, st->a1, st->a2);
        printf("RIG,PINTEST,%d/%d,%s,%s,%s,%s\n", i + 1, N_STEPS, st->pin, st->signal, st->set, st->measure);
        for (int w = 0; w < PINTEST_STEP_MS / 100 && !s_abort; w++) vTaskDelay(pdMS_TO_TICKS(100));
    }
    all_safe();
    vTaskDelay(pdMS_TO_TICKS(200));
    print_inputs();
    printf("RIG,PINTEST,%s,%d/%d steps - all outputs back to safe, dashboard control restored\n",
           s_abort ? "ABORTED" : "DONE", i, N_STEPS);
    s_running = false;
    vTaskDelete(NULL);
}

bool pintest_running(void) { return s_running; }

void pintest_command(const char *a1)
{
    if (a1 && !strcmp(a1, "STOP")) {
        if (!s_running) {
            all_safe();
            printf("OK,PINTEST,STOP,not running - outputs set safe anyway\n");
            return;
        }
        s_abort = true;
        printf("OK,PINTEST,STOP\n");
        return;
    }
    if (a1 && strcmp(a1, "RUN")) {
        printf("ERR,usage: PINTEST [RUN|STOP]\n");
        return;
    }
    if (s_running) {
        printf("ERR,PINTEST,already running - PINTEST STOP to abort\n");
        return;
    }
    if (estop_active()) {
        printf("ERR,PINTEST,E-stop pressed - twist it out and Reset first (the E-stop blocks the drive / trolley steps)\n");
        return;
    }
    s_running = true;
    s_abort = false;
    if (xTaskCreate(pintest_task, "pintest", 4096, NULL, tskIDLE_PRIORITY + 2, NULL) != pdPASS) {
        s_running = false;
        printf("ERR,PINTEST,could not start the task\n");
        return;
    }
    printf("OK,PINTEST\n");
}
