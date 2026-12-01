// pintest.h - PINTEST console command (v5.0): steps every crane output, prints every input.
// Run with the HV, motor and magnet supplies OFF (ICD Table 43 stage 4 handshake).
#pragma once
#include <stdbool.h>

/** Console: PINTEST [RUN|STOP] (argument already upper-case, may be NULL). */
void pintest_command(const char *a1);

/** True while the sequence runs (status light shows TEST). */
bool pintest_running(void);
