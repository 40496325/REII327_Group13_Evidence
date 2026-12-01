// =============================================================================
// rig_config.h - every pin and radio setting the crane rig firmware uses
// =============================================================================
//
// Source of truth: ICD v1 (Group 13 report) IF10.0, Tables 31-34, and the REII
// progress record (progress_and_milestones.md, "Interface Control Document" +
// "ESP32-S3 controller RF integration" rows). Board nets checked against
// ESP32S3Devboard.pdf (J1 "Comms Exander", J3 EXP_PortA, J7, U4 MCP23017).
//
// Change things HERE only; nrf24.c / rf_link.c / main.c take everything from
// this file.
// =============================================================================
#pragma once

#include <stdint.h>

#define RIG_FW_VERSION "5.5.8"       // 4.5.0 drive (EEII 1, IF6.0); 4.6.0 trolley (MCTR 1, IF1.0); 4.7.0 magnet (EEII 2, IF12.0);
                                     // 5.0.0-rc1 (18 Nov): TLM REAL default, hoist position estimate + limits, PINTEST
                                     // 5.1.0 (19 Nov): EEII 1 answers (DRV_EN HIGH = disable, no fault pin, VFD current
                                     //   on the shared ADC + 10 A trip), physical E-stop (J7.10), status light (J3.7-J3.10)
                                     // 5.2.0 (20 Nov): trolley encoder + PWM on both motors (J7.11 ENC_B, J7.4 ENB),
                                     //   closed-loop speed per side (1 m/s = 100 %), skew / one-side encoder trips
                                     // 5.2.1 (20 Nov): board RGB LED red while E-stop / fault latched (until Reset);
                                     //   one-side encoder trip only while driving (no trip from a floating input at rest)
                                     // 5.2.2 (20 Nov): VFD current = ACS712-30A (zero 1.667 V, 0.0440 V/A via 2/3 divider);
                                     //   current-sensor calibrations (DRIVE IZERO/ICAL, MAGNET ZERO/CAL) kept in NVS
                                     // 5.2.3 (21 Nov): hoist brake J4.8 HIGH = coil on = brake APPLIED (brake_release_high false)
                                     //   - WITHDRAWN in 5.4.0: verified J4.8 LOW = APPLIED, HIGH = released (true)
                                     // 5.2.4 (21 Nov): no DRV_EN pin; hoist 67 mm/s at 50 Hz (spool 66 mm, 76.15:1, 4-pole), no hoist
                                     //   limits, stroke 2 m; load cell 100 kg, overload 35 kg
                                     // 5.3.0 (21 Nov): Auto mode pick-and-place (auto_seq.c): grip, lift to max height, anti-sway
                                     //   travel 0 -> 20 m, lower with weight-on-ground check, release, raise
                                     // 5.3.1 (22 Nov): PINTEST with breakout terminals (A1.x / B1.x) and separate ENA / ENB
                                     //   steps; group answers 22 Nov: rail 20 m with bends (track 65 mm) -> k_sync 0, skew
                                     //   limit 200 mm; auto drop-off 18.8 m; hoist f_max 60 Hz (PT2) -> ~80 mm/s
                                     // 5.3.2 (22 Nov, PINTEST dry run): encoder inputs pulled down instead of floating
                                     //   (noise counts tripped the trolley); PINTEST clears trolley / drive latches at start
                                     // 5.4.0 (22 Nov, FINAL - freeze tag v5.4-demo): from the report / evidence roadmap:
                                     //   * anti-sway final (antisway/): every trolley command -> 0.70 m/s2 limit -> ZVD
                                     //     shaper, L from the hook height in real time, rope length SWAY L / SWAY T in NVS;
                                     //     fast stops bypass it; approach cap before the end slow zones; pendulum-model
                                     //     sway estimate. Auto: n periods from the 5 deg limit (n = 2 at L 0.4 m, A3),
                                     //     braking lead for the shaper delay, TAIL phase
                                     //   * Table 34 bytes 19..24: sway flags / L / T / estimated angle (ICD Rev B item 10)
                                     //   * hoist brake final: J4.8 LOW = applied (engaged), HIGH = released (verified, A1)
                                     //   * FW-R1: fast radio re-init while frames are missing (REII-I1)
                                     //   * SWAY / AUTO console commands also work without the radio
                                     // 5.4.1 (23 Nov): VFD current = TRUE RMS. J6.7 is read as a 200 ms burst at
                                     //   2000 SPS (~1 sample/ms, whole drive periods) instead of one 20 SPS sample
                                     //   (which filtered the AC away). Noise floor from DRIVE IZERO removed in quadrature;
                                     //   DRIVE ICAL uses AC RMS (drive running) or DC (drive off, battery), averaged
                                     //   over 2 s, and refuses slopes outside 0.030-0.200 V/A; a bad stored slope is
                                     //   replaced by main.c at boot. Clip warning when J6.7 reaches AVDD.
                                     //   Divider CONFIRMED 23 Nov: 10 k series + 11 k to ground on J6.7 AND J6.8
                                     //   (x 11/21): VFD 1.310 V / 0.0346 V/A, magnet 1.346 V / -0.0518 V/A.
                                     //   VFD overcurrent trip 10 A -> 3 A RMS (1 s, latched).
                                     //   TESTED 23 Nov: zero 1.268 V, 0.04965 V/A, noise 0.014 A; 35 points
                                     //   0.27-3.21 A within 6 mA of the clamp meter; 3 A trip fired (main.c).
                                     // 5.4.2 (23 Nov): MAGNET CAL works with the magnet off (bench current through
                                     //   the sensor) - on 23 Nov every CAL was refused "engage the magnet first".
                                     //   Magnet auto-zero waits 30 s after ZERO / CAL and follows only < 0.08 A
                                     //   (it had zeroed away ~0.4 A of bench current). Magnet defaults TESTED:
                                     //   zero 1.2668 V, -0.0499 V/A; the unmeasured -0.0518 V/A left in NVS is
                                     //   replaced at boot.
                                     // 5.4.3 (24 Nov): magnet PWM only - MAG_LOGIC (J3.6) not used (EEII 2): 99 % on,
                                     //   10 % off, boot 10 %. Dashboard magnet ON / OFF fixed: after any console
                                     //   MAGNET command the dashboard was ignored until MAGNET STOP; now the next
                                     //   change of the dashboard switch takes control back. PINTEST magnet steps:
                                     //   ON (99 %) and STOP (10 %), no LOGIC steps (20 steps).
                                     // 5.4.4 (26 Nov): RE-ARM INTERLOCK (rf_link.c). Found in the lost-link test:
                                     //   after a ground-station replug the hoist resumed at once from the old
                                     //   command. Now after a lost link (and at boot) trolley / hoist speeds are
                                     //   forced to 0 until a frame arrives with both speeds at 0. Magnet unchanged.
                                     // 5.4.5 (26 Nov): trolley encoders read 0 counts (HIGH 1.15 V < V_IH 2.48 V).
                                     //   Encoders are open collector: MCTR 1 fitted 1 k pull-ups to 5 V; firmware
                                     //   drops the internal pull-down on J7.12 / J7.11 (enc_no_pull, main.c).
                                     // 5.5.0 (26 Nov, MCTR 1 bench with both encoders counting): the motors
                                     //   do not start on a step below ~75 %. Speed loop: breakaway kick per side
                                     //   (50 % ramping 50 %/s to 100 %, then hand-over to the PI without a jump),
                                     //   running floor 40 %, feed-forward from the floor. Encoder faults (no
                                     //   counts / one side silent) only after 100 % duty; skew check only once
                                     //   both sides turn (start-up difference re-squared). Measured 100 % =
                                     //   ~450 mm/s -> v_max 400 mm/s (trolley + anti-sway). Reversal: stop,
                                     //   0.5 s dwell + 0.3 s standstill on both encoders; console IN/RUN refuse
                                     //   a direction change while driven or still rolling.
                                     // 5.5.1 (27 Nov, after the first rail run): trolley BRAKES (HW-095 fast
                                     //   stop, IN1 = IN2 = HIGH) whenever it is faster than its set-point, to
                                     //   standstill at the end of every stop, on E-stop and on a trip (rail:
                                     //   319 mm / 2.2 s coast after an E-stop, 150-370 mm after a key release).
                                     //   Key release = precise braked stop at 1.2 m/s2 (~70 mm from 400 mm/s),
                                     //   no shaped tail; Auto keeps the shaper. Radio PA MAX at boot.
                                     //   Magnet PWM 20 kHz (EEII 2, 27 Nov; was 15 kHz). Rail 19.9 m (measured 27 Nov).
                                     //   Hoist overcurrent trip 1.5 A RMS (DRIVE ITRIP), magnet warning level MAGNET IMAX.
                                     // 5.5.2 (30 Nov, 10 kg tests): lost-link timeout 1000 ms (was 500, ICD D8),
                                     //   hoist ramp 50 Hz/s (was 25), Auto hoist_stop_mm 50, magnet IMAX 12 A.
                                     // 5.5.3 (30 Nov, rail): trolley encoder-fault margins longer - no counts at 100 %
                                     //   duty 5000 ms (was 1000), one side silent 3000 ms (was 500), skew 2000 mm
                                     //   (was 200); the loaded trolley faulted at start and ~2 m into a run.
                                     //   New console: TROLLEY SKEW <mm|0>, TROLLEY SILENT <ms>, TROLLEY NOCOUNT <ms>.
                                     //   Hoist overcurrent trip 1.8 A RMS (was 1.5 A).
                                     // 5.5.4 (30 Nov, rail): TROLLEY LOOP <OPEN|CLOSED> - open loop = same duty both sides (no
                                     //   per-side speed loop / encoder trips); for running with encoder B (J7.11) not counting.
                                     // 5.5.5 (30 Nov, rail): open loop is the DEFAULT (main.c .speed_ctrl = false) - two-sided
                                     //   closed-loop speed control abandoned; dashboard commands set the same duty on both sides.
                                     // 5.5.6 (30 Nov, rail): open loop maps the dashboard trolley command 0-100 % onto 40-100 % duty
                                     //   (run_floor_pct); starts at 40 %, drops to 0 below 40 % when stopping (below ~45 % it only hums).
                                     // 5.5.7 (30 Nov, FINAL - firmware freeze for the 2 Dec demo):
                                     //   * hoist overcurrent trip 2.1 A RMS (was 1.8 A; 16 trips in the loaded run
                                     //     20261130_141247). DRIVE ITRIP still changes it until reboot.
                                     //   * magnet fault check BYPASS: Table 33 mode_flags b5 (dashboard "Ignore magnet
                                     //     faults") or console MAGNET FAULTS OFF -> status follows the command, no
                                     //     fault b4; echoed in Table 34 health b5. J6.8 read 2.51 V at 0 A all day
                                     //     (25 A shown idle, ~0 A engaged: divider ground leg on J6.8 suspected open).
                                     //   * anti-sway rope_top_mm 201 mm, MEASURED (REII-50: 10 swings 9.00 s at the top).
                                     // 5.5.8 (1 Dec, FINAL - demo freeze, 2 Dec):
                                     //   * hoist (drive electronics) overcurrent trip 3.0 A RMS held for more than
                                     //     1 s (main.c oc_trip_a / oc_trip_ms), latched until Reset (was 2.1 A).
                                     //   * trolley open loop by default (main.c .speed_ctrl = false, unchanged
                                     //     since 5.5.5): same duty on both sides, dashboard 0-100 % -> 40-100 % duty.
                                     //   * magnet fault check: dashboard "Ignore magnet faults" (Table 33 b5) or
                                     //     dashboard --no-magnet-faults overrides it (unchanged since 5.5.7). Root
                                     //     cause found 1 Dec: a solder joint on the magnet current sensor (J6.8)
                                     //     broke loose from cable pulling; it sits under the drive electronics
                                     //     and is not repaired before the demo.
                                     //   * trolley soft rail limits DISABLED (main.c .soft_limits = false): they need
                                     //     trolley_pos from the encoders, which failed (false rail-limit faults 30 Nov).
                                     //     Auto mode is left available but is not used without position feedback.
                                     //   * lost-link timeout stays 1000 ms (RIG_LINK_TIMEOUT_MS, 30 Nov).
#define RIG_FW_NAME    "REII crane rig (Increment 4)"

// -----------------------------------------------------------------------------
// Board power / shared buses (from the starter project, unchanged)
// -----------------------------------------------------------------------------
#define RIG_PERIPH_PWR_EN_GPIO 47   // PWR_EN_3V3P -> +3.3VP rail (feeds J1.8 = nRF VCC)
#define RIG_STATUS_LED_GPIO    48   // STAT_LED -> WS2812B (confirmed on schematic)
#define RIG_BOOT_BUTTON_GPIO   0    // ESP_BOOT button, pressed = LOW -> runs the radio self-test

#define RIG_I2C_SDA_GPIO 8
#define RIG_I2C_SCL_GPIO 9

#define RIG_SPI_HOST      SPI2_HOST
#define RIG_SPI_SCK_GPIO  12        // J1.3 SPI_CLK
#define RIG_SPI_MOSI_GPIO 11        // J1.2 SPI_MOSI
#define RIG_SPI_MISO_GPIO 13        // J1.4 SPI_MISO
#define RIG_ADC_CS_GPIO   14        // ADS1220 /CS (on-board)
#define RIG_ADC_DRDY_GPIO 15
#define RIG_MMC_CS_GPIO   2         // SD card CS (on-board)

// MCP23017 U4 (I2C 0x20). Its /RESET is net PX_RESET = GPIO5 (10k pull-up to
// +3.3VP). We drive it explicitly so the expander is always out of reset.
#define RIG_MCP_RESET_GPIO 5

// -----------------------------------------------------------------------------
// nRF24L01+ wiring (ICD v1 Table 31)
// -----------------------------------------------------------------------------
//   nRF pin 1 GND  -> J1.5 / J1.6
//   nRF pin 2 VCC  -> J1.8 +3.3VP   (NEVER J1.7 = +5 V), 10 uF + 100 nF at the module
//   nRF pin 3 CE   -> J3.3 = MCP23017 GPA0 (I2C 0x20) - ICD v1 Table 31, FINAL
//                     (J7.10 / GPIO10 was the bring-up alternative; no longer driven)
//   nRF pin 4 CSN  -> J1.1 SPI_xCS = GPIO17
//   nRF pin 5 SCK  -> J1.3 = GPIO12
//   nRF pin 6 MOSI -> J1.2 = GPIO11
//   nRF pin 7 MISO -> J1.4 = GPIO13
//   nRF pin 8 IRQ  -> not connected (STATUS is polled over SPI)
#define RIG_NRF_CSN_GPIO  17
#define RIG_NRF_SPI_HZ    4000000   // ICD: SPI capped at 4 MHz
#define RIG_NRF_CE_GPIO   10        // J7.10
#define RIG_NRF_CE_MCP_BIT 0        // GPA0 = J3.3

// CE is driven through the MCP23017 on J3.3 only, as in ICD v1 Table 31. The crane
// is a receiver, so CE is set HIGH once and stays high; the heartbeat re-checks it
// and re-drives it if the expander ever glitches. J7.10 is left free.
// (Bring-up option: RIG_CE_PATH_MCP_J3_3 | RIG_CE_PATH_GPIO_J7_10 drives both.)
#define RIG_CE_PATH_MCP_J3_3   0x01
#define RIG_CE_PATH_GPIO_J7_10 0x02
#define RIG_CE_PATHS RIG_CE_PATH_MCP_J3_3

// -----------------------------------------------------------------------------
// RF link (ICD v1 IF10.0 Table 32 / progress record D-00a, D-00c)
// -----------------------------------------------------------------------------
// Addresses are written to the radio in this byte order (same as the RF24
// library on the ground station), so they print as 0x3249494552 / 0x3149494552.
#define RIG_ADDR_CRANE      {'R', 'E', 'I', 'I', '2'}   // crane listens here (pipe 1)
#define RIG_ADDR_GS         {'R', 'E', 'I', 'I', '1'}   // ground station listens here
#define RIG_PAYLOAD_BYTES   32

// Normal Crane Control Mode ("APP"): ch 77 / 2 Mbps / ARC 5 / ARD 500 us
#define RIG_APP_CHANNEL     77
#define RIG_APP_ARC         5
#define RIG_APP_ARD_STEPS   1       // (1 + 1) * 250 us = 500 us
// Low-speed range test mode ("CTRL"): ch 80 / 250 kbps / ARC 15 / ARD 1500 us
#define RIG_CTRL_CHANNEL    80
#define RIG_CTRL_ARC        15
#define RIG_CTRL_ARD_STEPS  5       // (5 + 1) * 250 us = 1500 us

// PA level at boot: 0=MIN(-18 dBm) 1=LOW(-12) 2=HIGH(-6) 3=MAX(0).
// ICD: low power under 2 m on the bench, full power at 5-10 m on the rail.
// v5.5.1 (27 Nov): MAX by default - the rail run stayed at LOW on the crane (no --rig-port).
#define RIG_DEFAULT_PA      3

// Payload profile at boot:
//   ICD    = dynamic payload length + 32-byte ACK-payload telemetry (Table 34)
//            -> Normal Crane Control Mode as written in the ICD
//   STATIC = fixed 32-byte payloads, plain auto-ACK (the 16 Oct smoke-test setup)
// Both ends MUST use the same profile; smoke_test.py sets both.
#define RIG_DEFAULT_PROFILE_ICD 1

// Lost-link threshold for the telemetry flags (Table 34 fault_flags b7 /
// system_health b0). The ICD leaves the freshness value TBD (Q10); 500 ms is a
// placeholder used for flags only. Since v4.5.0 the hoist drive also stops on it
// (drive_cfg_t.link_timeout_ms in main.c is set from this value).
// 30 Nov (Adriaan): raised 500 -> 1000 ms - after moving the nRF, short RF drop-outs (0.5-1 s) still
// tripped the wireless-timeout fault on the rail. DEVIATES from ICD D8 (500 ms): note it in the report.
#define RIG_LINK_TIMEOUT_MS 1000

// Status heartbeat on the console
#define RIG_HEARTBEAT_MS    5000

// -----------------------------------------------------------------------------
// Telemetry source for the ICD Table 34 ACK payload (rig_telemetry.c)
// -----------------------------------------------------------------------------
// v5.0: three sources, switch at runtime on COM12 with TLM REAL / TLM MODEL / TLM ZERO.
//   REAL  (demo default) every field from the crane: encoder, drive estimate,
//         load cell, magnet sensor, drive / trolley / magnet faults. Fields with
//         no sensor yet are 0 (VFD current: open with EEII 1). TLM / INFO list
//         the source of every field.
//   MODEL bench loopback (commands drive positions / speeds / flags)
//   ZERO  only link status + the real sensors
// The load cell, drive, trolley and magnet states are real in all three.
#define RIG_TLM_REAL  0
#define RIG_TLM_MODEL 1
#define RIG_TLM_ZERO  2
#define RIG_TLM_DEFAULT RIG_TLM_REAL
#define RIG_TLM_DEFAULT_MODEL (RIG_TLM_DEFAULT == RIG_TLM_MODEL)   // kept for older code

// Model placeholders - replace with the MCTR / EEII values when agreed (D-01)
#define RIG_MODEL_TROLLEY_MAX_MM_S   1000   // SysRS PT1: lateral >= 1 m/s
#define RIG_MODEL_HOIST_MAX_MM_S     80     // 22 Nov: rope speed at f_max 60 Hz (67 mm/s at 50 Hz x 60/50; MODEL telemetry only)
#define RIG_MODEL_RAIL_MM            19900  // v5.5.1 MEASURED 27 Nov (tape on the rail): 19.9 m. Was 20 m (22 Nov map)

// Lateral drive (ICD IF1.0) - values from MCTR 1
#define RIG_LAT_WHEEL_DIA_MM         60.0f  // MCTR 1, 29 Oct
#define RIG_LAT_COUNTS_PER_WHEEL     1050   // ICD Table 15 (700/motor turn x 1.5). MCTR 1 note 29 Oct implies ~467:
                                            // count 10 wheel turns at the C1 test and set the measured value
#define RIG_MODEL_HOIST_STROKE_MM    2000   // MCTR 2, 21 Nov: lifts ~1.6-2 m from the ground
#define RIG_OVERLOAD_X10             350    // MCTR 2, 21 Nov: overload above 35.0 kg (ICD said 20 kg)
#define RIG_MODEL_VFD_FULL_X10       42     // 4.2 A at 100 % hoist (ICD Table 34 example)
#define RIG_MODEL_MAGNET_X10         75     // 7.5 A nominal (ICD Table 34)
#define RIG_TLM_TICK_MS              20     // model integration period

// -----------------------------------------------------------------------------
// Load cell (ICD IF13.0) - loadcell.c
// -----------------------------------------------------------------------------
// Two ways to connect the S-type cell; pick the one that matches your hardware:
//
//   RIG_LOADCELL_HX711   the cell sits on an HX711 amplifier board
//                        with pins GND / CLK / DAT / VCC:
//                          VCC -> J3.11 (+3.3VP)   NEVER J3.2, that is +5 V
//                          GND -> J3.1  (GND)
//                          DAT -> J7.11 (GPIO4,  direct ESP32 pin)
//                          CLK -> J7.4  (GPIO42, direct ESP32 pin)
//                        CLK/DAT must be direct GPIOs: the ICD's J3.7/J3.8 are
//                        behind the I2C expander, which cannot clock the HX711
//                        fast enough (it powers down if CLK stays high > 60 us).
//
//   RIG_LOADCELL_ADS1220 (default, ICD primary) bare bridge wired to J6 (ICD
//                        Table 38), read by the on-board 24-bit ADS1220:
//                          J6.1 EXC+  J6.2 EXC-  J6.5 SIG+  J6.6 SIG-
#define RIG_LOADCELL_ADS1220       1
#define RIG_LOADCELL_HX711         2
#define RIG_ENABLE_LOADCELL        1
#define RIG_LOADCELL_SOURCE        RIG_LOADCELL_ADS1220

#define RIG_HX711_DOUT_GPIO        4       // J7.11 (IO_C)  <- HX711 DAT
#define RIG_HX711_SCK_GPIO         42      // J7.4  (IO5)   -> HX711 CLK

#define RIG_LOADCELL_RATED_KG      100.0f  // MCTR 2, 21 Nov: rated capacity 100 kg - default scale only
#define RIG_LOADCELL_SENS_MV_V     2.002f  // rated output, mV/V (MCTR 2, 29 Oct) - default scale only
                                           // LOAD CAL <kg> with a known mass replaces both
#define RIG_LOADCELL_GAIN_LOG2     7       // ADS1220 PGA gain 128 (HX711 channel A is always 128)
#define RIG_LOADCELL_AVG           4       // moving average over the last 4 samples
#define RIG_LOADCELL_TARE_AT_BOOT  1       // ICD start-up: record the zero-load tare offset
#define RIG_LOADCELL_TARE_SAMPLES  20      // samples averaged for TARE / CAL (2 s at 10 SPS)

// -----------------------------------------------------------------------------
// Optional starter-kit peripherals. The radio does not need any of them.
// -----------------------------------------------------------------------------
#define RIG_ENABLE_AHT20    1       // I2C temp/humidity, logged every RIG_SENSOR_LOG_MS
#define RIG_ENABLE_ADS1220  1       // on-board SPI ADC (load cell on J6 if RIG_LOADCELL_ADS1220)
#define RIG_ENABLE_SDCARD   0       // no card fitted on the bench -> only a timeout
#define RIG_ENABLE_SPWM     0       // starter 3-phase PWM (20 kHz, free-running). Keep 0: replaced by the drive below

// Drive electronics (EEII 1 VFD, ICD IF6.0) - main/drive_electronics/, added v4.5.0.
// Owns J7.8/J7.7/J7.6 (SPWM A/B/C, 10 kHz), J3.4 DRV_EN, J4.8 brake, J3.5 / J3.8 inputs.
// Every assumed value is in main.c, start_drive_electronics().
#define RIG_ENABLE_DRIVE    1

// Trolley (MCTR 1 lateral, ICD IF1.0) - main/trolley/, added v4.6.0.
// Owns J7.9 (ENA PWM), J7.12 (ENC_A), J4.4-J4.7 (IN1-IN4). Pins: wiring document only.
// Every assumed value is in main.c, start_trolley().
#define RIG_ENABLE_TROLLEY  1

// Magnet (EEII 2 load attachment, ICD IF12.0) - main/magnet/, added v4.7.0.
// Owns J7.5 (MAG_PWM, GPIO41), J3.6 (MAG_LOGIC, GPA3), J6.8 (current sensor, ADS1220 AIN3
// shared with the load cell). Pins: wiring document only. Assumptions: main.c, start_magnet().
#define RIG_ENABLE_MAGNET   1

#if RIG_ENABLE_SPWM && RIG_ENABLE_DRIVE
#error "RIG_ENABLE_SPWM and RIG_ENABLE_DRIVE both drive GPIO38-40 - enable only one"
#endif
#define RIG_SENSOR_LOG_MS   5000
