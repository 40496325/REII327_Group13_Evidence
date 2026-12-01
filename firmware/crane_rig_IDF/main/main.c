// =============================================================================
// EngDes26 starter project - main.c  ->  REII crane rig, Increment 4
// =============================================================================
//
// REII CHANGES (Increment 4, built fresh from the provided starter project)
// -----------------------------------------------------------------------
// This is the provided starter's main.c with the nRF24L01+ link added per the
// ICD v1 IF10.0 operating sequence:
//   1. +3.3VP rail on (GPIO47), then every SPI chip select HIGH (nRF CSN
//      GPIO17, ADS1220 CS GPIO14, SD CS GPIO2) so nothing clashes on SPI2.
//   2. MCP23017 taken out of reset (PX_RESET = GPIO5) - its GPA0 (J3.3) is the
//      nRF CE line in ICD Table 31.
//   3. SPI2 bus on J1 (GPIO11/12/13), radio attached at 4 MHz, configured as
//      the primary receiver on 'REII2' ch 77 / 2 Mbps, CE HIGH (rf_link.c).
//   4. Typed commands on COM12 (rig_console.c) for the smoke test tool.
// All pins and link settings are in rig_config.h. Optional starter peripherals
// (AHT20, ADS1220, SD, SPWM) are switched by RIG_ENABLE_* in rig_config.h; the
// sensor tasks now log every RIG_SENSOR_LOG_MS instead of 4x per second so the
// radio's RIG,... lines stay readable.
//
// Original starter description follows.
// -----------------------------------------------------------------------
//
// This is the entry point and "wiring diagram in code" for the board. Each
// peripheral driver lives in its own module (one .c/.h pair per chip), and
// this file is responsible for:
//   1. Bringing every peripheral up, in the right order, at boot.
//   2. Starting one FreeRTOS task per peripheral that needs to be polled
//      continuously (sensors), while one-shot setups (SPWM, status LED)
//      just get configured once and then run themselves in the background.
//
// Module map (see each header for what it does):
//   status_led.c   - WS2812 RGB LED, "breathing" idle animation
//   mcp23017.c     - I2C 16-bit GPIO expander
//   ads1220.c      - SPI 24-bit ADC (REII: load cell on J6, see loadcell.c)
//   sdcard.c       - SPI SD card (identification only, no filesystem yet)
//   spwm.c         - 3-phase sinusoidal PWM generator (MCPWM peripheral)
//   oled.c         - SSD1306/SH1106 I2C OLED dashboard (DISABLED by default,
//                    see "OLED support" below)
//
// WHAT'S MISSING COMPARED TO THE FULL LAB PROJECT, AND WHY
// -----------------------------------------------------------------------
// The full project also has a WiFi station + web dashboard (wifi_app.c,
// web_server.c, an embedded index.html). That has been removed completely
// from this starter, on purpose:
//
//   Turning on the ESP32-S3's radio (esp_wifi_start(), which the removed
//   wifi_app_init_sta() called) drives real RF power out of the antenna
//   pin. If no antenna is actually connected, that power has nowhere to
//   go and reflects back into the radio's power amplifier - repeatedly
//   doing this can degrade or outright kill the PA. Not every student's
//   board has an antenna connected, and there's no way for firmware to
//   detect "no antenna" before transmitting, so the only reliable fix is:
//   this starter never calls esp_wifi_start() at all. If your board *does*
//   have an antenna and you want the WiFi dashboard back, ask for the full
//   reference project rather than re-adding it here from scratch.
//
// Everything that isn't RF (I2C, SPI, PWM, the SD card, the status LED) is
// completely unaffected by this and works exactly like the full project.
// Sensor readings that used to also feed the web dashboard now just go to
// the serial log via ESP_LOGI() - open the serial monitor to see them.
// =============================================================================

#include <stdio.h>
#include <inttypes.h>
#include "esp_log.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "status_led.h"
#include "mcp23017.h"
#include "ads1220.h"
#include "sdcard.h"
#include "spwm.h"
#include "oled.h"
#include "rig_config.h"
#include "rf_link.h"
#include "auto_seq.h"     // v5.3.0 Auto mode
#include "antisway.h"     // v5.4.0 anti-sway (acceleration limit + ZVD shaper)
#include "rig_console.h"
#include "rig_telemetry.h"
#include "loadcell.h"
#include "mcp_shared.h"      // DRIVE: shared MCP23017 owner (main/drive_electronics/)
#if RIG_ENABLE_DRIVE
#include "drive_control.h"   // DRIVE: hoist drive (main/drive_electronics/)
#endif
#if RIG_ENABLE_TROLLEY
#include "trolley_control.h" // TROLLEY: lateral drive + encoder (main/trolley/)
#endif
#if RIG_ENABLE_MAGNET
#include "magnet_control.h"  // MAGNET: electromagnet (main/magnet/)
#endif
#include "estop.h"           // v5.1: physical E-stop (main/safety/)
#include "status_light.h"    // v5.1: status light (main/safety/)

// -----------------------------------------------------------------------------
// OLED support - OFF by default
// -----------------------------------------------------------------------------
// Most students won't have an SSD1306/SH1106 I2C OLED wired up, so the OLED
// dashboard is compiled in (oled.c is still part of the build, so you can
// read it as a reference) but not started unless you flip this to 1.
//
// Everything below guarded by "#if OLED_ENABLED ... #endif" is the OLED
// feature: the shared display-state variables, the task that redraws the
// screen, and the init call in app_main(). The preprocessor strips all of it
// out of the build when OLED_ENABLED is 0, so there's no runtime cost and
// nothing to accidentally call if you don't have the display - the code is
// simply not there, same as if you'd commented it out by hand, just easier
// to turn back on.
//
// If you wire up an OLED (I2C, address 0x3C, SDA/SCL same bus as everything
// else below): change the 0 to a 1 and rebuild.
#define OLED_ENABLED 0

// REII: GPIO48 -> STAT_LED -> WS2812B confirmed on ESP32S3Devboard.pdf, so the
// starter's TODO here is closed. All pins now come from rig_config.h.
#define STATUS_LED_GPIO RIG_STATUS_LED_GPIO

#define PERIPH_PWR_EN_GPIO RIG_PERIPH_PWR_EN_GPIO

// --- I2C bus pins ---
// I2C ("I-squared-C") is a 2-wire serial bus: SDA carries data, SCL is the
// clock. Every device on the bus shares these same two lines and is told
// apart by a 7-bit address (see i2c_scan() below, and AHT20_I2C_ADDR,
// MCP23017_I2C_ADDR_DEFAULT, OLED_I2C_ADDR in the respective driver files).
// Only one bus is set up here; AHT20, MCP23017 and the (optional) OLED all
// share it.
#define I2C_SDA_GPIO RIG_I2C_SDA_GPIO
#define I2C_SCL_GPIO RIG_I2C_SCL_GPIO

#define AHT20_I2C_ADDR      0x38
#define AHT20_CAL_MASK      0x18  // status bits [4:3] - both set means calibrated
#define AHT20_BUSY_BIT      0x80  // status bit [7] - 1 while a measurement is in progress

// --- SPI bus pins ---
// SPI is a 4-wire serial bus: SCK (clock), MOSI (controller->peripheral),
// MISO (peripheral->controller), and one CS ("chip select") line per
// device - unlike I2C, each device needs its own dedicated CS pin, which is
// how the controller picks which single device is "listening" for a given
// transaction. The ADS1220 ADC and the SD card share the same SCK/MOSI/MISO
// below, but each gets its own CS (ADC_CS_GPIO vs MMC_CS_GPIO).
// REII: the nRF24L01+ is a third device on this same bus (CSN = GPIO17 on J1.1).
#define SPI_HOST_ID   RIG_SPI_HOST
#define SPI_SCK_GPIO  RIG_SPI_SCK_GPIO
#define SPI_MOSI_GPIO RIG_SPI_MOSI_GPIO
#define SPI_MISO_GPIO RIG_SPI_MISO_GPIO
#define ADC_CS_GPIO   RIG_ADC_CS_GPIO
#define ADC_DRDY_GPIO RIG_ADC_DRDY_GPIO

// Nominal AVDD for display purposes only - the ADS1220 reads ratiometrically
// against the real AVDD rail (see ads1220_read_single_ended()), so the
// measurement itself doesn't depend on this being exact.
#define ADC_AVDD_NOMINAL_V 3.3f

#define MMC_CS_GPIO RIG_MMC_CS_GPIO

// Starter SPWM (spwm.c, RIG_ENABLE_SPWM) - superseded by the drive electronics below.
#define SPWM_PHASE_A_GPIO 38
#define SPWM_PHASE_B_GPIO 39
#define SPWM_PHASE_C_GPIO 40
#define SPWM_DEFAULT_FREQ_HZ 50.0f

static const char *TAG = "main";

// Persistent handle used by ads1220_poll_task for the rest of the program's
// life - must be static, not a local in app_main, since app_main's own stack
// frame is reclaimed once it returns.
__attribute__((unused)) static ads1220_handle_t s_ads1220;

#if OLED_ENABLED
// Kept for any future screen updates (not currently redrawn by a task, but
// u8g2_t is the kind of handle worth keeping alive rather than local).
static u8g2_t s_u8g2;

// Latest sensor readings, for the OLED task to display. In the full lab
// project this lived in web_server.c behind a mutex, because the HTTP server
// task could read it at the same moment a sensor task was writing it. Here
// there's only one reader (oled_dashboard_task) and the two writers below,
// and a dashboard refresh is cosmetic - so if a read ever catches a value
// mid-write, the worst case is one frame showing a slightly stale number,
// not a crash. We skip the mutex for that reason. If you reuse this pattern
// for anything where a torn read would actually matter, protect it with a
// FreeRTOS mutex (see xSemaphoreCreateMutex() / xSemaphoreTake() /
// xSemaphoreGive(), or look at how the removed web_server.c used to do it).
static volatile float s_display_temp_c;
static volatile float s_display_humidity_pct;
static volatile float s_display_adc_v;
#endif

// Drives the 3.3V peripheral rail's enable pin high and gives it a moment to
// settle before anything tries to talk to a device on that rail. The AHT20
// datasheet (7.1) specifically requires >=100ms after its own power-up
// before it'll accept commands - it'll NACK (ESP_ERR_INVALID_RESPONSE) if
// addressed too early, even though it already ACKs a bare address probe.
static void init_peripheral_power(void)
{
    gpio_config_t pwr_cfg = {
        .pin_bit_mask = 1ULL << PERIPH_PWR_EN_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&pwr_cfg));
    gpio_set_level(PERIPH_PWR_EN_GPIO, 1);

    // REII (ICD IF10.0 operating sequence): straight after the rail comes up,
    // hold every SPI chip select HIGH so no device on SPI2 drives MISO while
    // another is being addressed. The SPI driver takes each pin over again
    // when its device is added (ADS1220 / SD / nRF24).
    gpio_config_t cs_cfg = {
        .pin_bit_mask = (1ULL << RIG_NRF_CSN_GPIO) | (1ULL << ADC_CS_GPIO) | (1ULL << MMC_CS_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&cs_cfg));
    gpio_set_level(RIG_NRF_CSN_GPIO, 1);
    gpio_set_level(ADC_CS_GPIO, 1);
    gpio_set_level(MMC_CS_GPIO, 1);

    // REII: MCP23017 /RESET is net PX_RESET on GPIO5. Pulse it so the expander
    // always starts from its documented reset state, then hold it released.
    gpio_config_t rst_cfg = {
        .pin_bit_mask = 1ULL << RIG_MCP_RESET_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&rst_cfg));
    gpio_set_level(RIG_MCP_RESET_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    gpio_set_level(RIG_MCP_RESET_GPIO, 1);

    vTaskDelay(pdMS_TO_TICKS(150));
}

// Sets up one I2C controller ("master") bus on the SDA/SCL pins above. This
// doesn't talk to any specific chip yet - it just configures the two GPIOs
// as an I2C bus so that AHT20/MCP23017/(OLED) can each be attached to it as
// a device afterwards (see e.g. i2c_master_bus_add_device() inside
// mcp23017_init()).
static i2c_master_bus_handle_t init_i2c_bus(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = -1,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));
    return bus_handle;
}

// Probes every valid 7-bit I2C address and logs the ones that ACK.
//
// I2C addresses are 7 bits (0x00-0x7F), but 0x00-0x02 and 0x78-0x7F are
// reserved for bus protocol features (general call, 10-bit addressing,
// etc.) rather than real devices, which is why the scan only covers
// 0x03-0x77. "ACK" (acknowledge) is the one bit a device pulls low after
// hearing its own address - no ACK means nothing on the bus claims that
// address. Handy for checking wiring/soldering before writing any
// device-specific code at all.
static void i2c_scan(i2c_master_bus_handle_t bus_handle)
{
    ESP_LOGI(TAG, "Scanning I2C bus (SDA=%d, SCL=%d)...", I2C_SDA_GPIO, I2C_SCL_GPIO);

    int found = 0;
    for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
        if (i2c_master_probe(bus_handle, addr, 50) == ESP_OK) {
            ESP_LOGI(TAG, "  found device at 0x%02X", addr);
            found++;
        }
    }

    if (found == 0) {
        ESP_LOGW(TAG, "I2C scan: no devices responded");
    } else {
        ESP_LOGI(TAG, "I2C scan complete: %d device(s) found", found);
    }
}

// Sets up the shared SPI bus (SCK/MOSI/MISO only - no CS here, see the SPI
// bus pins comment above). Both the ADS1220 and the SD card attach to this
// same bus afterwards, each supplying their own CS pin when they do
// (ads1220_init()'s cs_gpio, sdcard_init()'s cs_gpio).
static void init_spi_bus(void)
{
    spi_bus_config_t bus_config = {
        .sclk_io_num = SPI_SCK_GPIO,
        .mosi_io_num = SPI_MOSI_GPIO,
        .miso_io_num = SPI_MISO_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI_HOST_ID, &bus_config, SPI_DMA_CH_AUTO));
}

// One-shot bring-up read, following the AHT20 datasheet's sensor reading
// process (section 7.4): check calibration status, init if needed, trigger
// a measurement, wait for it, then decode the 20-bit humidity/temperature
// fields packed across the 6 data bytes.
static esp_err_t aht20_read(i2c_master_bus_handle_t bus_handle, float *temperature_c, float *humidity_pct)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AHT20_I2C_ADDR,
        .scl_speed_hz = 50000,
    };
    i2c_master_dev_handle_t dev;
    esp_err_t err = i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t status_cmd = 0x71;
    uint8_t status = 0;
    err = i2c_master_transmit_receive(dev, &status_cmd, 1, &status, 1, pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "AHT20: status read failed (%s)", esp_err_to_name(err));
        goto done;
    }

    if ((status & AHT20_CAL_MASK) != AHT20_CAL_MASK) {
        uint8_t init_cmd[3] = {0xBE, 0x08, 0x00};
        err = i2c_master_transmit(dev, init_cmd, sizeof(init_cmd), pdMS_TO_TICKS(100));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "AHT20: init command failed (%s)", esp_err_to_name(err));
            goto done;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    uint8_t trigger_cmd[3] = {0xAC, 0x33, 0x00};
    err = i2c_master_transmit(dev, trigger_cmd, sizeof(trigger_cmd), pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "AHT20: trigger command failed (%s)", esp_err_to_name(err));
        goto done;
    }
    vTaskDelay(pdMS_TO_TICKS(80));

    // Datasheet: wait 80ms, then read and check the busy bit, continuing to
    // wait if it's still set. Poll a few more times with margin rather than
    // treating one read past 80ms as final.
    uint8_t data[6] = {0};
    for (int attempt = 0; ; attempt++) {
        err = i2c_master_receive(dev, data, sizeof(data), pdMS_TO_TICKS(100));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "AHT20: data read failed on attempt %d (%s)", attempt, esp_err_to_name(err));
            goto done;
        }
        if (!(data[0] & AHT20_BUSY_BIT)) {
            break;
        }
        ESP_LOGI(TAG, "AHT20: still busy (status=0x%02X) on attempt %d", data[0], attempt);
        if (attempt >= 4) {
            err = ESP_ERR_TIMEOUT;
            goto done;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // The AHT20 packs humidity and temperature together across 6 bytes as
    // two 20-bit fields (not byte-aligned!), encoded as a fraction of 2^20
    // (1048576) of their respective full-scale range. data[3]'s top nibble
    // belongs to humidity, its bottom nibble belongs to temperature - that's
    // the ">> 4" / "& 0x0F" split below.
    uint32_t raw_humidity = ((uint32_t)data[1] << 12) | ((uint32_t)data[2] << 4) | (data[3] >> 4);
    uint32_t raw_temp = (((uint32_t)data[3] & 0x0F) << 16) | ((uint32_t)data[4] << 8) | data[5];

    *humidity_pct = ((float)raw_humidity / 1048576.0f) * 100.0f;
    *temperature_c = ((float)raw_temp / 1048576.0f) * 200.0f - 50.0f;

done:
    i2c_master_bus_rm_device(dev);
    return err;
}

// Reads once a second, forever - each log line's own boot-uptime timestamp
// shows whether NACKs only happen right after power-up or keep recurring,
// which is the point of running this continuously rather than a one-shot.
// Deliberately left slower than the ADS1220 poll: a read here can take up to
// ~180ms worst-case (80ms conversion + busy-bit retries), and temperature/
// humidity don't change fast enough for sub-second polling to buy anything.
//
// This is a FreeRTOS task: a function that runs forever in its own stack,
// scheduled cooperatively alongside every other task (see xTaskCreate() in
// app_main() below, which is what actually starts this running). Tasks are
// how this whole program gets away with "doing several things at once" on
// one CPU core - the AHT20 read, the ADC poll, the status LED animation etc.
// are each their own task, and vTaskDelay() below is what lets the
// scheduler run other tasks while this one is waiting.
__attribute__((unused)) static void aht20_poll_task(void *arg)
{
    i2c_master_bus_handle_t bus_handle = (i2c_master_bus_handle_t)arg;

    while (1) {
        float temp_c, humidity_pct;
        esp_err_t err = aht20_read(bus_handle, &temp_c, &humidity_pct);
        if (err == ESP_OK) {
            // REII: log once per RIG_SENSOR_LOG_MS (was every read) to keep the console readable.
            ESP_LOGI(TAG, "AHT20: %.2f degC, %.2f %%RH", temp_c, humidity_pct);
#if OLED_ENABLED
            s_display_temp_c = temp_c;
            s_display_humidity_pct = humidity_pct;
#endif
        } else {
            ESP_LOGW(TAG, "AHT20 read failed (%s)", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(RIG_SENSOR_LOG_MS));
    }
}

// Continuous version of the boot-time ADS1220 probe read: keeps the latest
// potentiometer reading flowing to the serial log. Polled faster than AHT20
// (250ms vs 1s) - a single-shot conversion at the current data rate only
// takes ~50-60ms, so there's ample margin, and this is the value a student
// gets live feedback from while turning the pot.
__attribute__((unused)) static void ads1220_poll_task(void *arg)
{
    ads1220_handle_t *ads1220 = (ads1220_handle_t *)arg;
    // REII: still sampled every 250 ms, but only logged every RIG_SENSOR_LOG_MS.
    const int log_every = RIG_SENSOR_LOG_MS / 250;
    int n = 0;

    while (1) {
        int32_t code;
        esp_err_t err = ads1220_read_single_ended(ads1220, 0, &code);  // AIN0 - the pot's wiper
        if (err == ESP_OK) {
            // The ADS1220 returns a signed 24-bit "code": the raw ADC
            // counts, sign-extended into an int32_t (see the comment in
            // ads1220_read_single_ended() for the sign-extension itself).
            // code/2^23 (8388608 = 2^23, the positive full-scale count for a
            // 24-bit signed value) is the wiper/AVDD ratio directly, since
            // this channel is configured ratiometric to AVDD with gain=1 -
            // multiplying by AVDD's nominal voltage here is just to turn
            // that ratio into a human-readable number for the log.
            float voltage = ((float)code / 8388608.0f) * ADC_AVDD_NOMINAL_V;
            if (n++ % log_every == 0) {
                ESP_LOGI(TAG, "ADS1220 AIN0: %.4f V", voltage);
            }
#if OLED_ENABLED
            s_display_adc_v = voltage;
#endif
        } else {
            ESP_LOGW(TAG, "ADS1220 poll read failed (%s)", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

// =============================================================================
// DRIVE ELECTRONICS (EEII 1 VFD, ICD IF6.0) - added v4.5.0, 17 Nov 2026
// =============================================================================
// Code: main/drive_electronics/ (drive_control.c, drive_spwm.c, mcp_shared.c).
// This block is the ONE place to adjust the drive. Every value is tagged:
//   CONFIRMED - stated in ICD-001 Rev A or by EEII 1 / MCTR 2
//   ASSUMED   - not given anywhere yet; chosen here, change it when known
//
// Signal chain per phase: GPIO -> R -> 4N25 LED | 4N25 transistor + pull-up
// -> IR2104 IN (HO/LO with 520 ns built-in dead time) -> IGBT half bridge.
// "IN duty" below = fraction of each carrier period that IR2104 IN is HIGH
// (high-side IGBT on). The pin itself is the inverse (the opto inverts).
// =============================================================================
#if RIG_ENABLE_DRIVE
static void start_drive_electronics(void)
{
    const drive_cfg_t cfg = {
        // ---- SPWM outputs ---------------------------------------------------
        .spwm_gpio_a = 38,          // CONFIRMED J7.8 VFD_SPWM_A (ICD Table 19)
        .spwm_gpio_b = 39,          // CONFIRMED J7.7 VFD_SPWM_B
        .spwm_gpio_c = 40,          // CONFIRMED J7.6 VFD_SPWM_C
        .carrier_hz = 10000,        // CONFIRMED EEII 1, 17 Nov (ICD Rev A said 20 kHz -> ICD Rev B)
        .opto_inverts = true,       // CONFIRMED EEII 1, 17 Nov (4N25 output falls when the MCU pin is HIGH)
                                    // TESTED 19 Nov: dashboard -> link -> MCU -> optos -> drive -> motor +
                                    //   gearbox, all three phases, both directions, on a 150 V AC supply
                                    //   (start ~1 A, running ~0.3 A AC). Values below kept as tested.
        .idle_in_level = 0,         // TESTED 19 Nov: stopped = IR2104 IN LOW on all legs (low-side IGBTs on,
                                    //   bootstrap caps charged). Pin is then HIGH (opto LED on).
        .duty_min = 0.15f,          // TESTED 19 Nov: shortest IN pulse 15 % of 100 us = 15 us (opto rise
        .duty_max = 0.85f,          //   time, EEII 1 scope photo 10 Nov).

        // ---- DRV_EN output --------------------------------------------------
        .drv_en_bit = -1,           // CONFIRMED EEII 1, 21 Nov: NO drive-enable pin any more - J3.4 (GPA1)
                                    //   is not driven. "Drive off" = SPWM idle (0 % / IN = 0 on all phases).
                                    //   (Was J3.4 = MCP23017 GPA1, ICD Table 19; set 1 to use it again.)
                                    //   NOTE: without it, nothing holds the bridge off while the MCU is in
                                    //   reset / being flashed (SPWM pins float) - EEII 1 to check the gate
                                    //   driver inputs have pull-downs. The settings below apply only if >= 0.
        .drv_en_active_high = false,// CONFIRMED EEII 1, 19 Nov: HIGH = DISABLE the drive circuit, LOW = enable
                                    //   (replaces the 29 Oct answer). Boot: J3.4 set HIGH before anything else;
                                    //   while the MCP23017 is still in reset / the MCU reboots / the cable is
                                    //   off, the pin floats -> the pull-up resistor soldered on EEII 1's board
                                    //   holds it HIGH = disabled.

        // ---- Hoist brake output (MCTR 2, IF15.0) ----------------------------
        .brake_enabled = true,      // CONFIRMED pin J4.8 = MCP23017 GPB5 (ICD Table 38)
        .brake_bit = 5,
        .brake_release_high = true, // FINAL v5.4.0 - connections VERIFIED on the rig: J4.8 LOW = brake
                                    //   APPLIED (engaged), J4.8 HIGH = released.
                                    //   (stopped / Hold brake / fault / E-stop / lost link / boot -> LOW;
                                    //   HIGH only while hoisting, 50 ms after the motor is energised).
                                    //   Spring-applied brake (MCTR 2): coil energised = released, so the
                                    //   switch stage gives the coil 12 V when J4.8 is HIGH. No 12 V, MCU
                                    //   off or J4.8 LOW -> the spring holds: SysRS FR6 met. Same sense as
                                    //   ICD Table 38 ("HIGH = release"); the v5.2.3 note "HIGH = applied"
                                    //   and the report's Appendix C row 3 are withdrawn.
                                    //   While the MCP23017 is in reset its pins float: the switch-stage
                                    //   input needs its pull-down so a floating J4.8 reads LOW = applied.
        .brake_delay_ms = 50,       // ASSUMED 50 ms (README D12). Order used: motor energised at f_start
                                    //   -> 50 ms -> brake released; on stop: brake clamped at f_start
                                    //   -> 50 ms -> SPWM off, DRV_EN off. MCTR 2 to confirm.

        // ---- Inputs (less strict for now) ------------------------------------
        .fault_enabled = false,     // CONFIRMED EEII 1, 19 Nov: there is NO fault output - all fault
        .fault_bit = 2,             //   handling is in this firmware (overcurrent below, E-stop, link).
        .fault_active_level = 0,    //   J3.5 (GPA2) is now unused (ICD Rev B: DRV_FAULT_IN removed).
        .fault_pullup = true,
        .oc_enabled = false,        // OFF (v4.6.0): J3.8 is "Free (Spare)" in the wiring document, which
        .oc_bit = 5,                //   is the final pinout - only stated pins are used. The wiring doc
        .oc_active_level = 0,       //   puts EEII 1's VFD current sensor on J6.7 (AN2, ADS1220 analog);
        .oc_pullup = true,          //   reading it needs the shared-ADC work (C4). Still open with EEII 1.

        // ---- VFD current (v5.1): EEII 1 analog voltage on J6.7 = ADS1220 AIN2 -----
        // CONFIRMED EEII 1, 19 Nov: analog voltage, read through the shared ADC (as ICD IF6.0 / SoW
        // item 7). TESTED 23 Nov (v5.4.1, session results/dashboard/20261123_135614): characterised on
        // the circuit - drive off: DRIVE IZERO; motor running, true-RMS clamp meter on the phase lead:
        // DRIVE ICAL at 35 currents 0.27-3.21 A. The printed numbers are copied below.
        .cur_enabled = true,
        .cur_adc_channel = 2,       // CONFIRMED J6.7 (AN2) = AIN2 (wiring document)
        .cur_period_ms = 500,       // ASSUMED: one reading every 0.5 s (EEII 1, 19 Nov: the delay is fine,
                                    //   his board has its own fast short-circuit protection)
        .cur_window_ms = 200,       // v5.4.1: TRUE RMS from a 200 ms burst (~200 samples, 10 cycles at 50 Hz;
                                    //   stretched to a whole number of drive periods while running).
                                    //   The load cell loses these 200 ms of every 500 ms (~10 -> ~5 samples/s).
        .cur_ac = true,             // v5.4.1: sensor in a VFD PHASE lead (AC): current = AC RMS, DC part
                                    //   ignored (immune to zero drift). false = DC bus: total RMS about the zero.
        .cur_avdd_v = 3.30f,        // ASSUMED: ADC reference = AVDD (same as the magnet sensor)
        // v5.2.2: sensor = Allegro ACS712 module (datasheet in drive_electronics/Current Sensor
        //   Datasheet). VCC = +5 V (J9.1), GND = J6.4.
        // v5.4.1 (CONFIRMED 23 Nov): divider = 10 k in series (OUT -> J6.7) + 11 k from J6.7 to ground
        //   (11.1 k measured, ITP-DRV DRV-02), the same on the magnet sensor (J6.8). Ratio 11 / 21 = 0.5238
        //   (0.526 with 11.1 k).
        //   0 A = VCC/2 = 2.50 V -> 2.50 x 0.5238 = 1.310 V at J6.7; max 4.5 V -> 2.36 V (< 3.3 V).
        //   Sensitivity at J6.7 = datasheet mV/A x 0.5238:
        //     ACS712-05B 185 mV/A -> 0.0969 V/A
        //     ACS712-20A 100 mV/A -> 0.0524 V/A
        //     ACS712-30A  66 mV/A -> 0.0346 V/A (3 A -> 1.310 + 0.104 = 1.41 V)   <- fitted (CONFIRMED 20 Nov)
        //   TESTED 23 Nov 13:56-14:03 (divider fitted, v5.4.1 true RMS):
        //     Zero 1.268 V (-> ACS712 VCC ~4.82 V), noise 0.68 mV RMS = 0.014 A.
        //     35 points 0.27-3.21 A (true-RMS clamp): 49.70 mV/A, offset -0.14 mV, R^2 = 0.99999;
        //     with the saved 0.04965 V/A every point reads within 6 mA (max 1.4 % at 0.29 A, mean -0.2 %).
        //     3 A trip fired as the current passed ~3 A (14:02:57).
        //   Both modules are marked 30A (checked 23 Nov). The measured slope (~94 mV/A at the sensor) is
        //   higher than the 30A datasheet value; the calibration uses the measured value, which is all
        //   that matters for the reading and the trip.
        //   14:06:51 sensor dropout = the planned divider rework (a resistor in the wrong hole on both
        //   dividers, fixed 23 Nov). Magnet zero after the fix (1.2668 V) equals this zero.
        //   VCC must be 5 V: the datasheet's operating range is 4.5-5.5 V (3.3 V is outside it).
        //   Calibrate on the circuit (dashboard Zero / Calibrate, or DRIVE IZERO / DRIVE ICAL <A>):
        //   the result is kept in NVS and overrides these two lines (DRIVE ICLEAR = back to these).
        .cur_zero_v = 1.268f,       // TESTED 23 Nov: DRIVE IZERO 1.2680 V (also in NVS)
        .cur_v_per_a = 0.04965f,    // TESTED 23 Nov: DRIVE ICAL 159.46 mV RMS at 3.212 A (also in NVS)
        .cur_auto_zero = true,      // ASSUMED: follow drift < 0.1 V while the drive has been off > 2 s
        .oc_trip_a = 3.0f,          // v5.5.8 FINAL (1 Dec, demo freeze): 3.0 A RMS for more than 1 s (oc_trip_ms)
                                    //   -> fault b0, drive off, brake clamped, latched until Reset. The loaded
                                    //   hoist start (2-3 A for 1-2 s, 30 Nov) no longer trips; 3 A is the level
                                    //   agreed with EEII 1 on 23 Nov.
                                    // v5.5.7 (30 Nov, Adriaan): 2.1 A RMS - the loaded hoist tripped 1.8 A
                                    //   16x in session 20261130_141247. v5.5.3: 1.8 A (was 1.5 A from 27 Nov,
                                    //   3 A from 23 Nov, 10 A before). Start surge ~1 A, running ~0.3 A unloaded;
                                    //   raised for the loaded hoist. Console: DRIVE ITRIP <A> [ms] (until reboot).
        .oc_trip_ms = 1000,         // v5.5.8 FINAL: trip only when >= 3 A lasts 1000 ms. ASSUMED: "for a while" = 1 s (start surge measured ~1 A, running
                                    //   ~0.3 A on 150 V AC, so 3 A is ~3x the start). Latched until the
                                    //   dashboard Reset (CONFIRMED EEII 1, 19 Nov: drive off, brake
                                    //   clamped, latched). No "no current while running" fault (EEII 1:
                                    //   the running current is too small to judge).
        .estop_enabled = true,      // v5.1: physical E-stop stops the drive at once (start_estop() below)

        // ---- Motion profile (ICD Table 20: 0-50 Hz, amplitude + frequency set speed)
        .f_max_hz = 60.0f,          // DECIDED 22 Nov (group, HST-Q6 / DRV-Q6): |hoist_cmd| 100 % = 60 Hz for
                                    //   SysRS PT2 (1.6 m in <= 20 s needs ~80 mm/s). ICD Table 20 said 50 Hz
                                    //   (ICD Rev B). Above f_base the voltage stays at m_max (field weakening,
                                    //   ~50/60 of the torque). VERIFY with 20 kg: test HST-24 (DRIVE SINE 60 UP).
        .f_start_hz = 5.0f,         // TESTED 19 Nov: lowest running frequency (start and stop point)
        .f_base_hz = 50.0f,         // TESTED 19 Nov: V/f base frequency = motor rated 50 Hz
        .m_max = 0.70f,             // TESTED 19 Nov: modulation index at 50 Hz (inside the 15-85 % limits).
                                    //   Line-line motor voltage (sine PWM) = 0.612 x m x Vdc:
                                    //   150 V AC test: Vdc = 150 x 1.414 = 212 V -> 0.612 x 0.70 x 212 = 91 V
                                    //   (matches the ~90 V measured across two motor phases on 19 Nov);
                                    //   220 V AC: Vdc = 311 V -> 133 V at 50 Hz.
        .m_boost = 0.15f,           // TESTED 19 Nov: low-speed voltage boost (motor started from the dashboard)
        .ramp_hz_s = 50.0f,         // 30 Nov (Adriaan, 10 kg lift test): 25 -> 50 Hz/s, 5 -> 60 Hz in 1.1 s (was 2.2 s).
                                    //   The motor did not like sitting at low frequency on short taps. If the
                                    //   1.5 A / 1 s overcurrent trip fires on start: back to 35 Hz/s.
        .stop_ramp_hz_s = 100.0f,   // ASSUMED (not exercised 19 Nov): lost link / soft stop 50 -> 5 Hz in 0.45 s
        .reverse_dwell_ms = 500,    // TESTED 19 Nov: stop, rest 0.5 s, then the other way (EEII 1 17 Nov)
        .cmd_deadband_pct = 2,      // TESTED 19 Nov: |hoist_cmd| < 2 % = stop
        .up_is_abc = true,          // TESTED 19 Nov: both directions turn correctly from the dashboard.
                                    //   CHECK once the rope is on: an UP command must LIFT the hook; if it
                                    //   lowers, set false (swaps B and C for both directions).
        .link_timeout_ms = RIG_LINK_TIMEOUT_MS,       // 30 Nov: 1000 ms lost link -> safe hold (ICD said 500 ms)
        .hoist_mm_s_at_fmax = 80.0f,// 22 Nov: at f_max = 60 Hz -> 67 x 60 / 50 = 80 mm/s (estimate; MEASURE in
                                    //   HST-21: 10 s at 100 %, rope travel / 10 s). Basis at 50 Hz (21 Nov):
                                    // CALCULATED 21 Nov (MCTR 2 + nameplate): rope speed at 50 Hz = 67 mm/s.
                                    //   Motor Askari MS632-4: 4-pole, 1500 rpm synchronous, 1360 rpm at its
                                    //   rated 0.18 kW. The hoist needs only ~20-30 W (20 kg x 9.81 x 0.067 m/s
                                    //   = 13 W at the rope, gearbox ~50 % ASSUMED - MCTR 2 22 Nov: NO worm gear
                                    //   (spur stages + one bevel), so efficiency is higher), slip ~1/7 of rated:
                                    //   ~1480 rpm (ASSUMED light-load slip).
                                    //   spool rpm = 1480 / 76.15 (gear ratio, CONFIRMED) = 19.4 rpm
                                    //   rope speed = pi x 66 mm (spool + cable, CONFIRMED) x 19.4 / 60 = 67 mm/s
                                    //   (range 61.7 mm/s at 1360 rpm .. 68.1 mm/s at 1500 rpm).
                                    //   CHECK: lift for 10 s at 100 %, measure the rope travel, / 10 s.

        // ---- Hoist travel limits from the position ESTIMATE (v5.0) ------------
        .hoist_limits = false,      // CONFIRMED MCTR 2, 21 Nov: the rope is long enough - no hoist limits.
                                    //   Zero Position on the dashboard with the hook on the GROUND sets 0;
                                    //   the estimate then reads the height (~1.6-2 m in use; below 0 if the
                                    //   rope is let out further). Set true to stop at 0 and at the stroke.
        .hoist_stroke_mm = (float)RIG_MODEL_HOIST_STROKE_MM, // CONFIRMED MCTR 2: lifts ~1.6-2 m -> 2000 mm
        .hoist_limit_margin_mm = 100.0f, // ASSUMED: stopping distance at full speed with the 25 Hz/s ramp:
                                    //   (80 + 8) / 2 mm/s x 1.8 s = ~80 mm, so 100 mm margin each end.
                                    //   The estimate drifts (motor slip, rope layering): Zero Position
                                    //   again at the bottom whenever possible.
    };
    esp_err_t err = drive_start(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "drive electronics NOT running (%s)", esp_err_to_name(err));
    }
}
#endif

// =============================================================================
// TROLLEY (MCTR 1 lateral movement, ICD IF1.0) - added v4.6.0, 17 Nov 2026
// =============================================================================
// Code: main/trolley/ (trolley_control.c, trolley_io.c).
// Pins: ONLY "MCU_Wiring_Diagram_and_Header_Pin_Allocation (1).docx" (final
// pinout). Header-pin -> GPIO from the board schematic: J7.9 = IO_A = GPIO18,
// J7.12 = IO_D = GPIO21.
// Tags: CONFIRMED (ICD / wiring doc / MCTR 1 / REII decision) or ASSUMED.
// =============================================================================
#if RIG_ENABLE_TROLLEY
static void start_trolley(void)
{
    const trolley_cfg_t cfg = {
        // ---- Pins (wiring document, MCTR 1) ---------------------------------
        .pwm_gpio = 18,             // CONFIRMED J7.9 (IO_A) LAT_PWM_ENA -> HW-095 ENA
        .pwm_hz = 5000,             // ASSUMED 5 kHz (wiring doc / ICD allow 1-10 kHz)
        .in1_bit = 1,               // CONFIRMED J4.4 = MCP23017 GPB1 MOT_IN1
        .in2_bit = 2,               // CONFIRMED J4.5 = MCP23017 GPB2 MOT_IN2
        .mirror_in34 = true,        // CONFIRMED MCTR 1 20 Nov: IN3/IN4 jumpered to IN1/IN2 on the HW-095, so
        .in3_bit = 3,               //   J4.6 / J4.7 (GPB3 / GPB4) are NOT connected. The copy is kept (harmless,
        .in4_bit = 4,               //   and still works if they are ever wired). ENB has its own pin (J7.4).
        .enc_gpio = 21,             // CONFIRMED J7.12 (IO_D) ENC_A, one encoder, channel A only
        .enc_pullup = false,        // false = internal PULL-DOWN from v5.3.2 (no floating input / noise counts).
        .enc_no_pull = true,        // v5.4.5 (26 Nov): NO internal pull. Encoders are open collector (MCTR 1
                                    //   encoder-side 1 k pull-up to 5 V fitted 26 Nov); the 45 k pull-down
                                    //   loaded the 10 k / 20 k divider: HIGH 2.5 V at the pin (V_IH 2.48 V).
                                    //   Without it ~2.9 V. The divider's 20 k to GND still holds the pin LOW
                                    //   if the encoder is unplugged. Set false to go back to the pull-down.
                                    // MCTR 1 20 Nov: encoders powered from the HW-095 on-board 5 V (J4.2 not
                                    //   connected), so each output needs a 10 k / 20 k divider to <= 3.3 V.
                                    // ASSUMED: encoder output arrives already stepped down to 3.3 V
                                    //   (wiring doc: "3.3 V level-shifted"). OPEN with MCTR 1: if the
                                    //   encoder is open collector, fit 4.7 k to 3.3 V (or set true).
        .enc_glitch_ns = 1000,      // ASSUMED: ignore pulses < 1 us (real edges are >= ~50 us apart)

        // ---- Mechanics --------------------------------------------------------
        .wheel_diameter_mm = 60.0f,       // CONFIRMED MCTR 1, 29 Oct
        .counts_per_wheel_rev = 1050.0f,  // CONFIRMED ICD Table 15 / wiring doc (rising edges per wheel turn);
                                          //   v5.2: MCTR 1 20 Nov: both encoders the same.
                                          //   MCTR 1's note implied ~467; closed 17 Nov ("doesn't matter").
                                          //   -> pi * 60 / 1050 = 0.1795 mm per count
        .rail_length_mm = 19900.0f,       // v5.5.1 MEASURED 19.9 m with a tape (27 Nov rail run); was 20 m (17 Nov)
        .limit_margin_mm = 200.0f,        // ASSUMED: stop 0.2 m before each end
        .slow_zone_mm = 1000.0f,          // ASSUMED: last 1 m before an armed limit ...
        .slow_zone_duty_pct = 30,         //   ... at most 30 % (speed control: 30 % of 1 m/s = 0.3 m/s), so it
                                          //   can stop inside the 0.2 m margin (0.3 m/s at 2.5 m/s2 = 18 mm)
        .soft_limits = false,             // v5.5.8 FINAL (1 Dec): rail limits DISABLED - they act on trolley_pos, which
                                          //   the failed encoders cannot give (30 Nov: 25.6 m on the 19.9 m rail, 29 false
                                          //   rail-limit faults; 1 Dec: no counts). Operator stops by sight, E-stop at hand.
                                          // Was true: armed only after Zero Position with the trolley at the
                                          //   end it reaches on a "-" (REV) command. Which end is "+" does
                                          //   not matter (closed 17 Nov). TROLLEY LIMITS 0 disables.

        // ---- Motion profile ---------------------------------------------------
        .slew_pct_s = 100.0f,       // ASSUMED: ENA duty 0 -> 100 % in 1 s (the dashboard S-curve ramps too)
        .stop_slew_pct_s = 250.0f,  // ASSUMED: lost link / soft stop / rail limit: 100 -> 0 % in 0.4 s
        .min_run_duty_pct = 45,     // v5.5.0 MEASURED 26 Nov: 25 % stalls, 50 % runs (~190 mm/s). Open-loop
                                    //   fallback only - with speed control run_floor_pct / start_duty_pct apply.
        .max_duty_pct = 100,        // ASSUMED: no cap
        .cmd_deadband_pct = 2,      // ASSUMED: |trolley_cmd| < 2 % = stop
        .reverse_dwell_ms = 500,    // v5.5.0 (MCTR 1 26 Nov: stop first, save the gears and the sway):
                                    //   coast >= 0.5 s at zero duty before reversing ...
        .standstill_ms = 300,       //   ... and until BOTH encoders show no counts for 0.3 s (stopped)
        .reverse_max_wait_ms = 5000,//   ... but never wait longer than 5 s (encoder missing)
        .link_timeout_ms = RIG_LINK_TIMEOUT_MS,   // 30 Nov: 1000 ms lost link -> stop (ICD said 500 ms)

        // ---- Encoder check ------------------------------------------------------
        .enc_check = true,          // v5.5.0: no counts with the duty at 100 % for enc_check_ms -> fault b5
        .enc_check_min_duty_pct = 100,  // v5.5.0 MCTR 1 26 Nov: the motors may need up to 75-100 % to break
                                    //   away, so encoder faults (none / one side silent) only count once the
                                    //   breakaway ramp has reached 100 %. Was 20 % (tripped at every start).
        .enc_check_ms = 5000,       // v5.5.3 (30 Nov, rail): was 1000 ms - the loaded trolley had not broken away
                                    //   before the fault. Now 1 s ramp (50 -> 100 %) + 5 s at 100 % = 6 s to start. Console: TROLLEY NOCOUNT <ms>.
        .estop_enabled = true,      // v5.1: physical E-stop, latched until Reset; v5.5.1: full brake until still, then coast

        // ---- v5.2: encoder on BOTH motors + speed control (MCTR 1, 20 Nov) -----
        // The two motors do not run at the same speed at the same PWM, so each side gets its
        // own encoder and its own PWM and the firmware matches them. Direction pins: IN3/IN4
        // may be jumpered to IN1/IN2 on the driver (both sides always turn the same way),
        // but ENB needs its own wire from J7.4. Pins: free in the wiring document -> Rev C.
        .pwm_gpio_b = 42,           // J7.4 (silkscreen IO5) = GPIO42 -> HW-095 ENB. -1 = ENB tied to ENA
                                    //   (then: open loop, both sides same duty, as before)
        .enc_gpio_b = 4,            // J7.11 (IO_C) = GPIO4 <- motor B encoder, one channel, stepped down
                                    //   to 3.3 V like J7.12 (MCTR 1: same encoder as side A)
        .speed_ctrl = false,        // v5.5.5 (30 Nov, rail): closed loop ABANDONED - open loop, the same duty
                                    //   on both sides (dashboard command = duty). The per-side speed loop drove
                                    //   side B to full duty on a non-counting encoder and tripped the trolley.
                                    //   Encoder A gives position; TROLLEY LOOP CLOSED re-enables it for a test.
        .v_max_mm_s = 400.0f,       // v5.5.0 MEASURED 26 Nov: 100 % duty only gives ~450 mm/s (bench), so
                                    //   dashboard 100 % = 400 mm/s leaves the loop ~10 % to correct with.
                                    //   (Target was 1 m/s - not reachable with these motors / HW-095.)
                                    //   Re-measure on the rail with the load: TROLLEY RUN 100 FWD, vel_a / vel_b.
        .v_full_a_mm_s = 450.0f,    // v5.5.0 MEASURED 26 Nov bench: A 438-460, B 449-456 mm/s at 100 % (FWD and
        .v_full_b_mm_s = 450.0f,    //   REV, wheels free). Feed-forward only; the loop corrects the rest. MEASURE: TROLLEY RUN 100 FWD, read
                                    //   vel_a / vel_b in TROLLEY. v_max must stay BELOW the slower one,
                                    //   or the loop has no duty left to correct with.
        .kp = 0.03f,                // ASSUMED: 0.03 % duty per mm/s error (100 mm/s -> 3 %)
        .ki = 0.15f,                // ASSUMED: 0.15 % duty per mm/s per s (100 mm/s error -> +15 %/s)
        .k_sync = 0.0f,             // DECIDED 22 Nov: speed matching only. The rail has S-bends (map, 20 m) and
                                    //   a 65 mm track (MCTR 1): position sync would fight the bends. (Was 2.0 =
                                    //   2 mm/s correction per mm of skew, for a straight rail.)
        .accel_mm_s2 = 1000.0f,     // ASSUMED: 0 -> 1 m/s in 1 s. From v5.4.0 the command reaching this ramp is
                                    //   already limited to 0.70 m/s2 and shaped (antisway.c), so this ramp
                                    //   never limits normal motion; keep it ABOVE accel_max_mm_s2.
        .stop_decel_mm_s2 = 2500.0f,// ASSUMED: lost link / soft stop / limit: 1 m/s -> 0 in 0.4 s (200 mm)
        .skew_limit_mm = 2000.0f,   // v5.5.3 (30 Nov, rail): 2000 mm (was 200, then 500 - still tripped ~2 m into a run).
                                    //   Console: TROLLEY SKEW <mm> (0 = off). Skew = difference of the two
                                    //   encoder distances, built up over a whole run: bends ~115 mm (below) plus
                                    //   wheel-size / slip mismatch, 1.5 % x 19.9 m = ~300 mm over a full traverse.
                                    //   A dead encoder is still caught by side_silent_ms.
                                    // DECIDED 22 Nov (200 mm): bends turn the heading by up to ~90-100 deg net -> the
                                    //   outer side runs 1.75 rad x 65 mm = ~115 mm ahead; 200 mm leaves room for
                                    //   wheel slip. CHECK in LAT-24 (skew_mm after each bend).
                                    // Before (50 mm), MCTR 1 20 Nov: "50 mm is too small - it still has to go
                                    //   around the bends". On a bend the outer wheel travels angle x track
                                    //   width further (90 deg x 200 mm = 314 mm), and k_sync would fight the
                                    //   bend. MCTR 1 measures 21 Nov; until then, for driving through a bend:
                                    //   k_sync = 0.0f and skew_limit_mm = 1000 (speed matching only).
        .side_silent_ms = 3000,     // one encoder silent 3 s AT 100 % DUTY while the other counts -> stop, b5
                                    //   Console: TROLLEY SILENT <ms>.
                                    //   v5.5.3 (30 Nov, rail): was 500 ms - one side broke away later than the other.
        // ---- v5.5.0 breakaway (MCTR 1 26 Nov: step input does not turn the motors below ~75 %) ----
        .start_duty_pct = 50,       // a side that is not turning yet starts at 50 % ...
        .start_ramp_pct_s = 50.0f,  //   ... and ramps 50 -> 100 % in 1 s until its encoder counts (then the
                                    //   speed loop takes over without a jump); enc_check_ms more at 100 % -> fault b5
        .run_floor_pct = 40,        // never below 40 % while turning (25 % stalled, 50 % = ~190 mm/s), so the
                                    //   slowest steady speed is ~150 mm/s
        // ---- v5.5.1 braking (27 Nov rail run: 150-370 mm coast after a key release, 319 mm /
        //      1.85-2.18 s after an E-stop at 0.39 m/s - the motors free-wheeled with ENA 0 %) ----
        .brake_enable = true,       // HW-095 fast stop (IN1 = IN2 = HIGH) whenever the trolley is too fast
        .brake_kp = 1.0f,           // ASSUMED: 1 % brake duty per mm/s over the set-point (100 mm/s -> 100 %)
        .brake_max_pct = 100,       // full brake at the end of a stop and on E-stop (same current as a stall
                                    //   start at 100 %, which the breakaway already does)
        .brake_band_in_mm_s = 25.0f,//   brake when > v_ref + 25 mm/s while slowing (75 mm/s at cruise), drive again below v_ref + 5
        .brake_band_out_mm_s = 5.0f,
        .brake_still_ms = 150,      // final brake ends 150 ms after the last encoder count ...
        .brake_max_ms = 1500,       //   ... or after 1.5 s (encoder missing), then coast
        .precise_stop = true,       // REQUIRED 27 Nov (Adriaan): stop within 50-100 mm of the key release
        .release_decel_mm_s2 = 1200.0f, // 400 mm/s -> 0 in 0.33 s = 67 mm (+ ~1 loop period of lag)
                                    //   TUNE Mon 30 Nov: TROLLEY STOPDECEL <mm/s2> (stop distance ~ v^2 / 2a)
    };
    esp_err_t err = trolley_start(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "trolley NOT running (%s)", esp_err_to_name(err));
    }
}
#endif

// =============================================================================
// PHYSICAL E-STOP + STATUS LIGHT (REII, v5.1, 19 Nov 2026) - code in main/safety/
// =============================================================================
// Pins: only "Free" pins of the wiring document -> ICD Rev B / wiring doc update:
//   J7.10 (silkscreen B, IO_B) = GPIO10 ......... E-STOP input (direct MCU pin, not via I2C)
//   J3.7 GPA4 / J3.8 GPA5 / J3.9 GPA6 ............ status light RED / AMBER / GREEN
//   J3.10 GPA7 .................................... free (the light has no buzzer)
//   J3.5 GPA2 is free again (EEII 1 has no fault output).
//
// E-stop button (photo 19 Nov): red mushroom, twist to release, 4 tabs = two
// contact blocks, both marked "NO" (normally open). Wiring used here:
//   one NO contact: J7.10 (GPIO10) -- contact -- GND (J3.12 or J3.1)
//   pressed = contact closed = pin LOW.
// LIMITATIONS (because the contacts are NO):
//   * a broken wire / unplugged button reads "not pressed" - check it with
//     ESTOP before every session (press -> pressed=1).
//   * it is a FIRMWARE stop: it only works while the MCU runs. (The DRV_EN
//     back-up idea is gone from v5.2.4 - no drive-enable pin; the SysRS PHY2
//     hardware E-stop cuts the HV bus on its own.)
// =============================================================================
static void start_estop(void)
{
    const estop_cfg_t cfg = {
        .enabled = true,
        .gpio = 10,                 // J7.10 = GPIO10 (silkscreen B / IO_B, "Free" in the wiring document)
        .pullup = true,             // internal ~45 k pull-up. ASSUMED enough for a short lead; for a long
                                    //   cable add 4.7 k to +3.3 V (J3.11) and 100 nF to GND at the board.
        .active_level = 0,          // NO contact to GND: pressed = LOW
        .debounce_ms = 20,          // ASSUMED: 20 ms stable before it counts (contact bounce)
    };
    estop_start(&cfg);
}

static void start_status_light(void)
{
    const status_light_cfg_t cfg = {
        .enabled = true,
        .red_bit = 4,               // J3.7  = MCP23017 GPA4 ("Free" in the wiring document)
        .amber_bit = 5,             // J3.8  = GPA5
        .green_bit = 6,             // J3.9  = GPA6
        .buzzer_bit = -1,           // CONFIRMED 19 Nov: the light has no buzzer (4 wires) -> J3.10 stays free
        .active_high = true,        // HIGH = lamp on. The light (box: LTE-5002T-ROG, 24 V DC, one dome,
                                    //   Red / Orange(amber) / Green, 4 wires: RED, YELLOW = amber, GREEN,
                                    //   GREY = common) is driven through a driver, never straight from J3.x
                                    //   (MCP23017 pin = 3.3 V, max ~25 mA):
                                    //   * GREY = common NEGATIVE: high-side NPN + PNP per colour (2N2222 +
                                    //     2N2907, 4.7 k / 10 k / 10 k), grey to 0 V.
                                    //   * GREY = common POSITIVE: ULN2003A low-side, grey to +24 V.
                                    //   Both: HIGH = on, so this stays true. Test which one first: grey to
                                    //   0 V, red to +24 V through 1 k -> red glows = common negative.
                                    //   Wiring diagrams: safety/README.md and the wiring document (Rev B).
        .buzzer_enabled = false,    // no buzzer fitted
        .buzzer_on_move = false,    // short beep every second while moving (if the buzzer is enabled)
        .lamp_test_ms = 1500,       // all lamps on at boot: bulb + wiring check
    };
    status_light_start(&cfg);
}

// =============================================================================
// v5.3.0: AUTO MODE (dashboard "Auto mode" switch, ICD Table 33 b2) - auto_seq.c
// =============================================================================
// One pick-and-place cycle, no obstacles (REII decision 21 Nov):
//   hook on the ground at the pick-up point (after Zero Position there) -> magnet ON until
//   "holding" -> lift to max_height_mm -> travel to drop_mm with anti-sway ramps -> wait one
//   sway period -> lower until the load cell says the weight is on the ground -> magnet OFF
//   -> raise the empty hook -> DONE.
// Switching Auto off, Soft stop, Hold brake, the E-stop, a fault or a lost link aborts it:
// motion stops and the magnet stays ON (the load is never dropped) until the dashboard's
// magnet switch is ON (the dashboard follows the crane's magnet state while in Auto).
// Anti-sway (v5.4.0, final): a linear speed ramp lasting a whole number n of sway periods
//   T = 2 pi sqrt(L / g) leaves no swing, AND the trolley command then passes through the ZVD
//   shaper (antisway.c), which halves the swing during the ramps and keeps the residual small
//   if L is off by +-50 %. n is the smallest whole number with a <= g tan(5 deg) / 2 = 0.43 m/s2
//   (the 5 deg limit holds during the ramp even with the shaper off), a <= 0.70 m/s2 and
//   ramp >= min_ramp_s:  L 0.40 m -> T 1.27 s -> n = 2: 2.54 s ramps, 0.39 m/s2,
//   simulated peak 2.3 deg (<= 3.3 deg for L -50..+50 %), residual <= 0.24 deg.
//   The decision to brake is taken the shaper's mean delay (T/2) earlier, so the trolley
//   still stops at drop_mm. (Report Table 15 / sec. 3.2.6: was n = 1, 1.27 s, 9.2 deg peak.)
// Tags: CONFIRMED (REII / MCTR 2, 21 Nov) or ASSUMED.
// =============================================================================
// v5.4.0: ANTI-SWAY (REII SoW 4, general requirement 3) - antisway/antisway.c
// =============================================================================
// Every trolley command (dashboard sliders AND Auto) -> acceleration limit -> ZVD
// shaper -> trolley speed loop. Stops that must not wait (E-stop, lost link, soft
// stop, trip, rail limit) bypass it. Pendulum length L follows the hook height:
//   L = rope_top_mm + (max_height_mm - hook height)   (hook height = hoist ESTIMATE,
//   used once Zero Position was pressed with the hook on the ground; before that
//   L = rope_top_mm). Period T = 2 pi sqrt(L/g): L 0.4 m 1.27 s, 1.2 m 2.20 s, 2.0 m 2.84 s.
// Manual driving at full slider: 0.70 m/s2 -> peak sway ~4.1 deg (shaped) vs 10.6 deg
// for the old 1 m/s2 S-curve (simulated), residual < 0.1 deg; L error +-25 %: <= 4.3 deg.
// Tags: ASSUMED until REII-50 (rope_top_mm), DECIDED (shaper, accel).
static bool hook_height_mm(float *hook_mm)
{
#if RIG_ENABLE_DRIVE
    drive_status_t ds;
    drive_get_status(&ds);
    if (ds.present && ds.zeroed) {
        *hook_mm = ds.hoist_pos_mm;
        return true;
    }
#endif
    (void)hook_mm;
    return false;
}

static void start_antisway(void)
{
    const antisway_cfg_t cfg = {
        .enabled = true,
        .shaper = AS_SHAPER_ZVD,    // DECIDED v5.4.0: ZVD (robust to L errors; ZV: SWAY SHAPER ZV)
        .accel_max_mm_s2 = 700.0f,  // DECIDED v5.4.0: atan(0.7 / 9.81) = 4.1 deg < 5 deg (general req. 3)
        .sway_limit_deg = 5.0f,     // CONFIRMED general requirement 3
        .rope_top_mm = 201.0f,      // v5.5.7 MEASURED (REII-50, 30 Nov): hook at the top, 10 swings in 9.00 s ->
                                    //   T = 0.900 s -> L = g (T / 2 pi)^2 = 201 mm (was ASSUMED 400 mm). Half-way
                                    //   down: 10 swings in 10.57 s -> L = 278 mm, NOT the ~1.0 m the hook-height
                                    //   model predicts - see the report. SWAY T <t/10> on COM12 still overrides (NVS).
        .max_height_mm = 1600.0f,   // CONFIRMED MCTR 2 21 Nov (= Auto max_height_mm)
        .rope_min_mm = 200.0f,
        .rope_max_mm = 2500.0f,
        .track_hoist = true,        // L follows the hoist estimate after Zero Position
        .v_max_mm_s = 400.0f,       // v5.5.0: = trolley v_max_mm_s (100 % = 400 mm/s measured 26 Nov)
        .tick_s = 0.01f,            // trolley task 100 Hz
        .model_damping = 0.01f,     // ASSUMED: lightly damped pendulum (estimate only)
    };
    antisway_init(&cfg, hook_height_mm);
}

static void start_auto(void)
{
    const auto_cfg_t cfg = {
        .enabled = true,
        .pick_mm = 0.0f,            // CONFIRMED REII 21 Nov: pick-up at 0 m (Zero Position there)
        .drop_mm = 18700.0f,        // v5.5.1: rail measured 19.9 m -> 19.9 - 0.2 m end margin - 1 m slow zone = 18.7 m.
                                    // 22 Nov: the rail is 20 m, so the furthest clean stop is 20 - 0.2 m end
                                    //   margin - 1 m slow zone = 18.8 m (was 20 000, clamped with a warning).
                                    // 21 Nov: drop-off 20 m along the rail. NOTE: must be
                                    //   at least trolley limit_margin_mm (0.2 m) before the rail end, and
                                    //   inside the slow zone (last 1 m) the trolley is capped at 30 % -
                                    //   so RIG_MODEL_RAIL_MM must be >= ~21.2 m for a clean stop at 20 m.
        .reach_mm = (float)RIG_MODEL_RAIL_MM - 200.0f - 1000.0f, // rail length - end margin - slow zone
                                    //   (trolley settings below): with the rail at 20 m this is 18.8 m and
                                    //   drop_mm is clamped to it - set RIG_MODEL_RAIL_MM to the real rail.
        .pick_tol_mm = 100.0f,      // ASSUMED: start only within 0.1 m of the pick-up point
        .max_height_mm = 1600.0f,   // CONFIRMED MCTR 2 21 Nov: ~1.6 m available. CHANGE HERE.
        .ground_tol_mm = 50.0f,     // ASSUMED: start only with the hook within 50 mm of the ground (0)
        .rope_top_mm = 400.0f,      // not used from v5.4.0: L comes from antisway (start_antisway(), SWAY L /
                                    //   SWAY T on COM12, kept in NVS). Kept for the AUTO status line.
        .min_ramp_s = 2.4f,         // v5.4.0 (report A3): >= 2.4 s -> n = 2 at L = 0.4 m. The ramp is also
                                    //   made long enough for the 5 deg limit at any L (antisway_auto_ramp_s)
        .travel_pct = 100,          // CONFIRMED MCTR 1: 100 % = 1 m/s (SysRS PT1)
        .creep_pct = 5,             // ASSUMED: 50 mm/s final correction
        .pos_tol_mm = 30.0f,        // ASSUMED: stop within 30 mm of the drop-off point
        .lift_pct = 100,            // hoist 100 % = 60 Hz = ~80 mm/s (v5.3.1)
        .lower_pct = 100,
        .ground_pct = 30,           // ASSUMED: last ground_slow_mm at 30 % (~20 mm/s)
        .ground_slow_mm = 150.0f,   // ASSUMED
        .hoist_stop_mm = 50.0f,     // CALCULATED 30 Nov: 50 Hz/s ramp from 60 Hz -> 80 mm/s to 0 in 1.1 s ->
                                    //   80 x 1.1 / 2 = 44 mm (+ margin). Was 90 mm at 25 Hz/s
        .ground_extra_mm = 150.0f,  // ASSUMED: give up 0.15 m below 0 (abort, magnet kept ON)
        .ground_frac = 0.30f,       // ASSUMED: weight on the ground = load below 30 % of the lifted load ...
        .ground_min_kg = 1.0f,      //   ... or below 1 kg
        .grip_timeout_ms = 3000,    // ASSUMED (requirement: holding within 2 s of the engage command)
        .release_ms = 3000,         // general requirement 4: plate free within 3 s of release
        .link_gap_ms = RIG_LINK_TIMEOUT_MS,
    };
    auto_seq_init(&cfg);
}

// =============================================================================
// MAGNET (EEII 2 load attachment, ICD IF12.0) - added v4.7.0, 18 Nov 2026
// =============================================================================
// Code: main/magnet/ (magnet_control.c). Current sensor read through the shared
// ADS1220 in loadcell.c (loadcell_set_aux).
// Pins: ONLY "MCU_Wiring_Diagram_and_Header_Pin_Allocation (1).docx". J7.5 is
// silkscreen "IO4" = GPIO41 (board map: J7.3-J7.8 = GPIO 1, 42, 41, 40, 39, 38),
// NOT GPIO4 (GPIO4 is J7.11 / IO_C).
// Tags: CONFIRMED (ICD / wiring doc / EEII 2 18 Nov) or ASSUMED.
//
// EEII 2 bench test 18 Nov (video, at the old 15 kHz; 20 kHz from v5.5.1): 99 % duty, 5 V supply CURRENT-LIMITED at
// 2.53 A, sensor 2.32 V; at 10 % duty -> 0.00 A, sensor 2.57 V.
// EEII 2, 18 Nov (final): magnet supply = 12 V, 99 % stays on 12 V, holding = 7.5 A,
// coil resistance ~1 ohm -> on 12 V at 99 %: ~11.9 V / ~1 ohm = up to ~11.9 A (less
// with MOSFET + wiring resistance), ~140 W in the coils.
// FINAL PASS 18 Nov: later changes are made only in this block.
// =============================================================================
#if RIG_ENABLE_MAGNET
static void start_magnet(void)
{
    const magnet_cfg_t cfg = {
        // ---- Outputs -------------------------------------------------------------
        .pwm_gpio = 41,              // CONFIRMED J7.5 (silkscreen IO4) MAG_PWM
        .pwm_hz = 20000,             // v5.5.1 CONFIRMED EEII 2, 27 Nov: 20 kHz (was 15 kHz, 18 Nov). ICD / wiring
                                     //   doc: 20 kHz. Period 50 us: 99 % = 49.5 us on / 0.5 us off, 10 % = 5.0 us on
        .on_duty_pct = 99.0f,        // CONFIRMED EEII 2, 18 Nov: 99 % on the 12 V supply. With ~1 ohm coils this
                                     //   is up to ~11.9 A / ~140 W (above the ICD 7.5 A). If the coils get hot
                                     //   or over_current_warn_a trips: ~65 % gives ~7.7 A (12 x 0.65 / 1 ohm).
        .release_duty_pct = 10.0f,   // CONFIRMED EEII 2, 18 Nov: 10 % disengages (0.00 A measured - but on a
                                     //   current-limited 5 V supply). On 12 V, 10 % = ~1.2 V -> up to ~1.2 A
                                     //   through ~1 ohm: may keep a light plate stuck. If MAGNET shows
                                     //   release_i_high=1 or the load won't drop: set 0.0f here.
        .boot_duty_pct = 10.0f,      // v5.4.3 (EEII 2, 24 Nov): only two states - 10 % = off, 99 % = on
        .logic_bit = 3,              // J3.6 = MCP23017 GPA3 MAG_LOGIC - NOT USED from v5.4.3
        .logic_on_high = true,
        .logic_lead_ms = 0,          // v5.4.3: no MAG_LOGIC, so no lead
        .logic_used = false,         // CONFIRMED EEII 2, 24 Nov: logic pin unused; PWM alone (tested from the
                                     //   monitor terminal: MAGNET ON / OFF engage and release correctly)

        // ---- Current sensor: J6.8 (AN3) -> ADS1220 AIN3, shared with the load cell
        .sense_enabled = true,       // v5.4.1 (CONFIRMED 23 Nov): J6.8 now has the same divider as J6.7
                                     //   (10 k series + 11 k to ground, x 0.5238). EEII 2's bench numbers at the
                                     //   sensor (2.57 V at 0 A -> 2.32 V at 2.53 A) become 1.346 V -> 1.215 V at
                                     //   J6.8: 7.5 A -> ~0.96 V, 11.9 A -> ~0.73 V. The output FALLS with current.
        .adc_channel = 3,            // CONFIRMED J6.8 = AN3 = ADS1220 AIN3
        .aux_period_ms = 1000,       // v5.1: 1 s (was 0.5 s) because the shared ADC now also reads the VFD current
                                     //   (J6.7, every 0.5 s). Simulated load-cell rate: magnet 0.5 s + VFD 0.5 s
                                     //   = 8.5 SPS; magnet 1 s + VFD 0.5 s = 10.1 SPS (chosen); both 1 s = 12.8 SPS.
                                     //   The 2 s holding check still gets two readings.
        .avdd_v = 3.30f,             // ASSUMED: ADS1220 reference = AVDD = +3.3VP. Measure J6.1 to J6.2/GND
        .zero_v = 1.2668f,           // TESTED 23 Nov: MAGNET ZERO 1.2668 V (14:14) and 1.2669 V (14:21, after a
                                     //   restart), also in NVS. Same as the drive sensor (1.268 V): same part,
                                     //   divider and 5 V supply. Start value only:
        .auto_zero = true,           //   re-measured automatically after the magnet has been off
        .auto_zero_after_ms = 2000,  //   for 2 s (ASSUMED), or by hand with MAGNET ZERO
        .auto_zero_window_v = 0.026f,// v5.4.1: 0.05 V x 11/21 - auto-zero follows only drift < ~0.5 A, so a real
                                     //   current at the 10 % release duty is shown, not zeroed away
        .sens_v_per_a = -0.0499f,    // TESTED 23 Nov (bench supply through the sensor, magnet off, 30 meter points
                                     //   0.15-3.11 A, session results/dashboard/20261123_141406): fit of the
                                     //   dashboard reading vs the meter above 0.9 A gives -0.0499 V/A +- 2 %
                                     //   (0.1 A telemetry steps), the same as the drive sensor's 0.04965 V/A.
                                     //   Negative: current enters the "-" side. The CAL presses themselves were
                                     //   refused by v5.4.1 (magnet off), so this value comes from the telemetry;
                                     //   one MAGNET CAL <amps> at ~3 A with v5.4.2 confirms it.
        .sensor_min_v = 0.30f,       // ASSUMED: outside 0.3-3.2 V = sensor unplugged / unpowered ->
        .sensor_max_v = 3.20f,       //   fault b4 while engaged (instead of a false "holding")

        // ---- Holding check -------------------------------------------------------
        .hold_check = true,
        .hold_threshold_a = 7.5f,    // CONFIRMED EEII 2, 18 Nov (final): holding = 7.5 A. On 12 V with ~1 ohm
                                     //   coils ~11.9 A is expected, so 7.5 A is reached. On a current-limited
                                     //   bench supply (2.53 A) use MAGNET THRESHOLD 2.
        .hold_timeout_ms = 2000,     // ASSUMED: below the threshold 2 s after engaging = fault b4 (indication only,
                                     //   the magnet is never switched off by the firmware)

        // ---- Warnings (console + status flags only) --------------------------------
        .release_warn_a = 0.5f,      // ASSUMED: > 0.5 A while released = load may not let go (see release_duty_pct)
        .over_current_warn_a = 12.0f,// 30 Nov: raised 10 -> 12 A (Adriaan) - 99 % on 12 V draws ~11-11.9 A, so
                                     //   10 A flagged every normal engage. > 12 A while engaged = above the
                                     //   expected coil current; check coil heating / supply (must deliver ~12 A)
    };
    esp_err_t err = magnet_start(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "magnet NOT fully running (%s)", esp_err_to_name(err));
    }
}
#endif

#if OLED_ENABLED
// Mirrors the latest sensor readings (and the current SPWM frequency) onto
// the OLED. There's no WiFi/IP address to show in this starter project, so
// an empty string is passed for that field - oled_draw_dashboard() already
// knows to print "(no wifi)" in that case.
static void oled_dashboard_task(void *arg)
{
    u8g2_t *u8g2 = (u8g2_t *)arg;

    while (1) {
        oled_draw_dashboard(u8g2, s_display_temp_c, s_display_humidity_pct, s_display_adc_v,
                             spwm_get_frequency(), "");

        // A full 128x64 flush is ~25-30ms of I2C at 400kHz, well within
        // budget to match the ADS1220's 250ms poll rate.
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}
#endif

void app_main(void)
{
    // NVS (non-volatile storage) is flash-backed key/value storage that
    // several ESP-IDF components rely on internally. It's good practice to
    // bring it up unconditionally near the top of app_main like this, even
    // though nothing in this starter project reads/writes it directly yet.
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    esp_chip_info_t chip_info;
    esp_chip_info(&chip_info);

    uint32_t flash_size = 0;
    esp_flash_get_size(NULL, &flash_size);

    ESP_LOGI(TAG, "%s v%s on %s", RIG_FW_NAME, RIG_FW_VERSION, CONFIG_IDF_TARGET);
    ESP_LOGI(TAG, "%d CPU core(s), WiFi%s%s, silicon revision v%d.%d",
             chip_info.cores,
             (chip_info.features & CHIP_FEATURE_BT) ? "/BT" : "",
             (chip_info.features & CHIP_FEATURE_BLE) ? "/BLE" : "",
             chip_info.revision / 100, chip_info.revision % 100);
    ESP_LOGI(TAG, "%" PRIu32 "MB flash", flash_size / (1024 * 1024));

    // REII: rail on + all SPI chip selects HIGH + MCP23017 out of reset.
    init_peripheral_power();

    // REII: console first, so every later boot line can be followed and so the
    // smoke test can talk to the board as soon as the radio is up.
    rig_console_start();

    i2c_master_bus_handle_t i2c_bus = init_i2c_bus();
    i2c_scan(i2c_bus);

#if RIG_ENABLE_AHT20
    // xTaskCreate(function, name, stack_size_in_bytes, arg_passed_to_function,
    //             priority, out_handle). NULL for the handle here just means
    //             "we don't need to reference this task again later" (no
    //             need to delete/suspend/resume it from elsewhere).
    xTaskCreate(aht20_poll_task, "aht20_poll", 4096, i2c_bus, tskIDLE_PRIORITY + 1, NULL);
#endif

    // REII: the MCP23017 handle must outlive app_main - it drives nRF CE on J3.3 (GPA0).
    static mcp23017_handle_t mcp23017;
    esp_err_t mcp23017_err = mcp23017_init(i2c_bus, MCP23017_I2C_ADDR_DEFAULT, &mcp23017);
    if (mcp23017_err == ESP_OK) {
        mcp23017_err = mcp23017_probe(&mcp23017);
    }
    if (mcp23017_err == ESP_OK) {
        ESP_LOGI(TAG, "MCP23017 at 0x%02X responding with sane register defaults", MCP23017_I2C_ADDR_DEFAULT);
    } else {
        ESP_LOGE(TAG, "MCP23017 probe failed (%s) - nRF CE on J3.3 will NOT be driven", esp_err_to_name(mcp23017_err));
    }
    // DRIVE: from here on every MCP23017 pin (CE, DRV_EN, brake, inputs) goes through mcp_shared.
    mcp_shared_init(mcp23017_err == ESP_OK ? &mcp23017 : NULL);
    // v5.1: E-stop first, so a button already pressed at power-up is seen before anything can move.
    start_estop();
#if RIG_ENABLE_DRIVE
    // DRIVE: as early as possible, so the brake is applied from boot (no DRV_EN pin from v5.2.4).
    start_drive_electronics();
#endif
    // v5.4.0: anti-sway first - the trolley task shapes every command through it.
    start_antisway();
#if RIG_ENABLE_TROLLEY
    // TROLLEY: IN1-IN4 LOW (coast) and ENA 0 % from boot.
    start_trolley();
#endif
#if RIG_ENABLE_MAGNET
    // MAGNET: MAG_LOGIC LOW and MAG_PWM 0 % from boot; current read via the load-cell task once it runs.
    start_magnet();
#endif
    // v5.3.0: Auto mode sequence (reads the modules above, rewrites dashboard frames while it runs).
    start_auto();
    // v5.1: status light last - it reads the state of every module above.
    start_status_light();

#if OLED_ENABLED
    esp_err_t oled_err = oled_init(i2c_bus, &s_u8g2);
    if (oled_err == ESP_OK) {
        ESP_LOGI(TAG, "SSD1306 OLED responding, u8g2 initialized");
        xTaskCreate(oled_dashboard_task, "oled_dashboard", 4096, &s_u8g2, tskIDLE_PRIORITY + 1, NULL);
    } else {
        ESP_LOGE(TAG, "SSD1306 OLED init failed (%s)", esp_err_to_name(oled_err));
    }
#else
    ESP_LOGI(TAG, "OLED support disabled (OLED_ENABLED=0 in main.c) - skipping init");
#endif

    init_spi_bus();

#if RIG_ENABLE_ADS1220
    esp_err_t ads1220_err = ads1220_init(SPI_HOST_ID, ADC_CS_GPIO, ADC_DRDY_GPIO, &s_ads1220);
    if (ads1220_err == ESP_OK) {
        ads1220_err = ads1220_probe(&s_ads1220);
    }
    if (ads1220_err == ESP_OK) {
        ESP_LOGI(TAG, "ADS1220 responding with sane register defaults");
#if RIG_ENABLE_LOADCELL && RIG_LOADCELL_SOURCE == RIG_LOADCELL_ADS1220
        // REII (ICD IF13.0): the ADS1220 reads the bare load-cell bridge on J6 (AIN0-AIN1).
        esp_err_t lc_err = loadcell_start(&s_ads1220);
        if (lc_err != ESP_OK) {
            ESP_LOGE(TAG, "load cell start failed (%s) - load_cell telemetry stays 0", esp_err_to_name(lc_err));
        }
#else
        xTaskCreate(ads1220_poll_task, "ads1220_poll", 4096, &s_ads1220, tskIDLE_PRIORITY + 1, NULL);
#endif
    } else {
        ESP_LOGE(TAG, "ADS1220 probe failed (%s)", esp_err_to_name(ads1220_err));
    }
#else
    ESP_LOGI(TAG, "ADS1220 disabled (RIG_ENABLE_ADS1220=0) - CS GPIO%d held HIGH", ADC_CS_GPIO);
#endif

#if RIG_ENABLE_LOADCELL && RIG_LOADCELL_SOURCE == RIG_LOADCELL_HX711
    // REII (ICD IF13.0 alternative): load cell on an HX711 board, DAT J7.11 / CLK J7.4.
    esp_err_t hx_err = loadcell_start(NULL);
    if (hx_err != ESP_OK) {
        ESP_LOGE(TAG, "HX711 load cell start failed (%s) - load_cell telemetry stays 0", esp_err_to_name(hx_err));
    }
#endif

#if RIG_ENABLE_SDCARD
    sdcard_handle_t sdcard;
    esp_err_t sdcard_err = sdcard_init(SPI_HOST_ID, MMC_CS_GPIO, &sdcard);
    if (sdcard_err == ESP_OK) {
        sdcard_err = sdcard_probe(&sdcard);
    }
    if (sdcard_err != ESP_OK) {
        ESP_LOGE(TAG, "SD card not responding (%s)", esp_err_to_name(sdcard_err));
    }
#else
    ESP_LOGI(TAG, "SD card disabled (RIG_ENABLE_SDCARD=0) - CS GPIO%d held HIGH", MMC_CS_GPIO);
#endif

#if RIG_ENABLE_SPWM
    esp_err_t spwm_err = spwm_init(SPWM_PHASE_A_GPIO, SPWM_PHASE_B_GPIO, SPWM_PHASE_C_GPIO, SPWM_DEFAULT_FREQ_HZ);
    if (spwm_err != ESP_OK) {
        ESP_LOGE(TAG, "SPWM init failed (%s)", esp_err_to_name(spwm_err));
    }
#else
    ESP_LOGI(TAG, "SPWM disabled (RIG_ENABLE_SPWM=0) - J7.6-J7.8 idle");
#endif

    // No WiFi station / web dashboard in this starter project - see the
    // big comment block at the top of this file for why. (The nRF24 below is
    // a separate 2.4 GHz radio on J1, not the ESP32-S3's own WiFi radio.)

    status_led_start(STATUS_LED_GPIO);

    // REII: the wireless link to the ground station (ICD IF10.0).
    esp_err_t rf_err = rf_link_start(mcp23017_err == ESP_OK ? &mcp23017 : NULL);
    if (rf_err != ESP_OK) {
        ESP_LOGE(TAG, "radio link NOT running (%s) - type INFO / REINIT on this port after fixing wiring",
                 esp_err_to_name(rf_err));
    }
}
