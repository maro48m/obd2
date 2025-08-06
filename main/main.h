#ifndef MAIN_H
#define MAIN_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "esp_event.h"
#include "esp_lcd_types.h"
#include "esp_http_client.h"
#include "esp_lcd_panel_io.h"
#include "driver/gpio.h"
#include "lvgl.h"
#include "types.h"           // Include common types
#include "ui_types.h"        // Include UI-specific types

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// HARDWARE CONFIGURATION
// =============================================================================

#define LCD_HOST  SPI2_HOST
#define I2C_HOST   0
//#define USE_GC9A01 1

#define LCD_BK_LIGHT_ON_LEVEL  1
#define LCD_BK_LIGHT_OFF_LEVEL !LCD_BK_LIGHT_ON_LEVEL

// =============================================================================
// DISPLAY PIN DEFINITIONS
// =============================================================================

#ifdef USE_GC9A01
    // GC9A01 Display Configuration
    #define LCD_PIXEL_CLOCK_HZ     (20 * 1000 * 1000)

    #define PIN_NUM_SCLK           6
    #define PIN_NUM_MOSI           7
    #define PIN_NUM_MISO           -1
    #define PIN_NUM_LCD_DC         2
    #define PIN_NUM_LCD_RST        -1
    #define PIN_NUM_LCD_CS         10
    #define PIN_NUM_BK_LIGHT       GPIO_NUM_3
    #define PIN_NUM_TOUCH_CS       -1

    #define LCD_H_RES              240
    #define LCD_V_RES              240

    #define TOUCH_PIN_NUM_I2C_SCL  5
    #define TOUCH_PIN_NUM_I2C_SDA  4
    #define TOUCH_PIN_NUM_INT      -1
    #define TOUCH_PIN_NUM_RST      -1

#else
    // ST77916 Display Configuration (default)
    #define LCD_PIXEL_CLOCK_HZ     (20 * 1000 * 1000)

    #define PIN_NUM_BK_LIGHT       15

    #define TFT_RST                47
    #define TFT_CS                 10
    #define TFT_DC                 -1
    #define TFT_SCK                9
    #define TFT_SDA0               11
    #define TFT_SDA1               12
    #define TFT_SDA2               13
    #define TFT_SDA3               14

    #define BTN_PIN                0

    #define TOUCH_PIN_NUM_I2C_SCL  8
    #define TOUCH_PIN_NUM_I2C_SDA  7
    #define TOUCH_PIN_NUM_INT      41
    #define TOUCH_PIN_NUM_RST      40

    #define LCD_H_RES              360
    #define LCD_V_RES              360
#endif

// =============================================================================
// ADDITIONAL HARDWARE PIN DEFINITIONS
// =============================================================================

// SD Card Pins
#define SD_MMC_D0_PIN          2
#define SD_MMC_D1_PIN          1
#define SD_MMC_D2_PIN          6
#define SD_MMC_D3_PIN          5
#define SD_MMC_CLK_PIN         3
#define SD_MMC_CMD_PIN         4

// Audio I2S Pins
#define AUDIO_I2S_MCK_IO       -1  // MCK
#define AUDIO_I2S_BCK_IO       18  // BCK
#define AUDIO_I2S_WS_IO        16  // LCK
#define AUDIO_I2S_DO_IO        17  // DIN
#define AUDIO_MUTE_PIN         48  // 低电平静音

// Microphone I2S Pins
#define MIC_I2S_WS             45
#define MIC_I2S_SD             46
#define MIC_I2S_SCK            42

// =============================================================================
// LCD CONFIGURATION PARAMETERS
// =============================================================================

// Bit number used to represent command and parameter
#define LCD_CMD_BITS           8
#define LCD_PARAM_BITS         8

// =============================================================================
// SYSTEM CONFIGURATION CONSTANTS
// =============================================================================

#define WIFI_CONNECTED_BIT     BIT0
#define WIFI_FAIL_BIT          BIT1
#define MAX_HTTP_RECV_BUFFER   512
#define MAX_HTTP_OUTPUT_BUFFER 2048

// =============================================================================
// DISPLAY FUNCTIONS
// =============================================================================

bool lcd_notify_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx);
void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map);
void lvgl_port_update_callback(lv_display_t *disp);
void touch_lcd_cb(lv_indev_t * indev, lv_indev_data_t * data);
void increase_lvgl_tick(void *arg);
lv_display_t* init_display();
void screen_off(void *arg);

// =============================================================================
// MAIN APPLICATION FUNCTIONS
// =============================================================================

void app_main(void);
void obd2_response_cb(const char *pid, const char *value);
void obd2_task(void *arg);
void display_task(void *arg);
void update_pid_value(const char *name, const char *value);

// =============================================================================
// CONFIGURATION TRACKING FUNCTIONS
// =============================================================================

// Called by BLE module to track current device
void mark_current_device_validated(bool validated);
void update_current_device_info(const char* name, const char* address);
void get_current_device_info(char* name_out, size_t name_size, 
                            char* address_out, size_t address_size, 
                            bool* is_validated_out);

// =============================================================================
// WIFI FUNCTIONS
// =============================================================================

esp_err_t app_wifi_init(void);
esp_err_t app_wifi_deinit(void);

// =============================================================================
// STATUS UPDATE FUNCTIONS
// =============================================================================

// Update connection status (uses connection_status_t from types.h)
void update_connection_status(connection_status_t status);

#ifdef __cplusplus
} /*extern "C"*/
#endif

#endif /*MAIN_H*/