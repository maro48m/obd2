#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "lvgl.h"
#include "esp_lcd_touch_cst816s.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "main.h"
#include "lvgl_ui.h"
#include "ble.h"
#include "obd2.h"
#include "elm327.h"
#ifdef USE_GC9A01
#include "esp_lcd_gc9a01.h"
#else
#include "esp_lcd_st77916.h"
#endif

static const char *TAG = "MAIN";
static bool wifi_initialized = false;

#define LVGL_TICK_RATE_MS 10
#define SCREEN_OFF_TIMEOUT 60
#define MIN_HEAP_THRESHOLD 100000 // 100KB

esp_lcd_touch_handle_t tp = NULL;
int screen_off_time = SCREEN_OFF_TIMEOUT;

// Debug state tracking for LCD display
typedef struct {
    int devices_found;
    int devices_tested;
    int connection_attempts;
    bool elm327_found;
    char last_error[64];
    char current_status[64];
    char device_name[32];
    char device_mac[18];
    bool show_debug;
    uint32_t last_status_update;
    uint32_t connection_start_time;
    uint32_t last_touch_time;
} debug_info_t;

static debug_info_t debug_info = {0};
static connection_status_t current_connection_status = STATUS_SCANNING;

// Enhanced debug logging with timestamps
static void log_debug_event(const char* event, const char* details) {
    uint32_t timestamp = esp_timer_get_time() / 1000; // Convert to milliseconds
    ESP_LOGI(TAG, "🐛 DEBUG EVENT [%lu ms]: %s", timestamp, event);
    if (details) {
        ESP_LOGI(TAG, "   Details: %s", details);
    }
    ESP_LOGI(TAG, "   Current status: %s", debug_info.current_status);
    ESP_LOGI(TAG, "   Devices found: %d, tested: %d", debug_info.devices_found, debug_info.devices_tested);
    ESP_LOGI(TAG, "   Connection attempts: %d", debug_info.connection_attempts);
    ESP_LOGI(TAG, "   ELM327 found: %s", debug_info.elm327_found ? "YES" : "NO");
}

// Update LCD with BLE debugging info
void update_debug_display(void) {
    if (!debug_info.show_debug) return;
    
    char debug_text[300];
    uint32_t current_time = esp_timer_get_time() / 1000;
    uint32_t elapsed_time = current_time - debug_info.connection_start_time;
    
    if (debug_info.elm327_found) {
        snprintf(debug_text, sizeof(debug_text), 
                "🎉 ELM327 CONNECTED!\n"
                "Device: %s\n"
                "MAC: %s\n"
                "Time: %lu.%03lu s\n"
                "Ready for OBD2", 
                debug_info.device_name[0] ? debug_info.device_name : "Unknown", 
                debug_info.device_mac,
                elapsed_time / 1000, elapsed_time % 1000);
    } else {
        snprintf(debug_text, sizeof(debug_text), 
                "🔍 BLE DEBUG INFO\n"
                "📱 Found: %d devices\n"
                "🧪 Tested: %d devices\n"
                "🔗 Attempts: %d\n"
                "⏱️ Time: %lu.%03lu s\n"
                "📊 Status: %s", 
                debug_info.devices_found, 
                debug_info.devices_tested, 
                debug_info.connection_attempts,
                elapsed_time / 1000, elapsed_time % 1000,
                debug_info.current_status);
    }
    
    //lvgl_ui_update_pid("BLE Debug", debug_text);
    ESP_LOGD(TAG, "🖥️ Debug display updated: %s", debug_text);
}

void update_simple_status_display(connection_status_t status, const char* details) {
    uint32_t current_time = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "🖥️ STATUS UPDATE (BLE-safe)");
    ESP_LOGI(TAG, "   Status: %d", status);
    ESP_LOGI(TAG, "   Details: %s", details ? details : "none");
    
    current_connection_status = status;
    debug_info.last_status_update = current_time;
    
    // Just log the update, don't call LVGL from BLE context
    // The main loop will update the UI based on current_connection_status
}

void ble_debug_device_found(const char* name) {
    debug_info.devices_found++;
    
    ESP_LOGI(TAG, "📱 BLE DEVICE FOUND (non-blocking)");
    ESP_LOGI(TAG, "   Device name: %s", name ? name : "Unknown");
    ESP_LOGI(TAG, "   Total devices found: %d", debug_info.devices_found);
    
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), 
             "Found: %s", name ? name : "Unknown");
    
    // Don't call UI updates directly - let main loop handle it
}

void ble_debug_testing_device(int device_num, int total, const char* mac) {
    debug_info.devices_tested = device_num;
    debug_info.connection_attempts++;
    
    ESP_LOGI(TAG, "🧪 BLE TESTING DEVICE (non-blocking)");
    ESP_LOGI(TAG, "   Device: %d/%d", device_num, total);
    ESP_LOGI(TAG, "   MAC: %s", mac ? mac : "unknown");
    
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), 
             "Testing %d/%d", device_num, total);
    
    if (mac) {
        strncpy(debug_info.device_mac, mac, sizeof(debug_info.device_mac) - 1);
        debug_info.device_mac[sizeof(debug_info.device_mac) - 1] = '\0';
    }
    
    // Don't call UI updates directly
}

void ble_debug_connecting(const char* details) {
    ESP_LOGI(TAG, "🔗 BLE CONNECTING (non-blocking)");
    ESP_LOGI(TAG, "   Details: %s", details ? details : "none");
    
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), 
             "Connecting...");
    
    // Don't call UI updates directly
}

void ble_debug_elm327_connected(const char* name, const char* mac) {
    debug_info.elm327_found = true;
    
    ESP_LOGI(TAG, "🎉 BLE ELM327 CONNECTED (non-blocking)");
    ESP_LOGI(TAG, "   Device name: %s", name ? name : "Unknown");
    ESP_LOGI(TAG, "   MAC address: %s", mac ? mac : "unknown");
    
    if (name) {
        strncpy(debug_info.device_name, name, sizeof(debug_info.device_name) - 1);
        debug_info.device_name[sizeof(debug_info.device_name) - 1] = '\0';
    }
    if (mac) {
        strncpy(debug_info.device_mac, mac, sizeof(debug_info.device_mac) - 1);
        debug_info.device_mac[sizeof(debug_info.device_mac) - 1] = '\0';
    }
    
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), "Connected!");
    
    // Don't call UI updates directly
}

void ble_debug_error(const char* error) {
    ESP_LOGE(TAG, "❌ BLE ERROR (non-blocking)");
    ESP_LOGE(TAG, "   Error: %s", error ? error : "Unknown error");
    
    strncpy(debug_info.last_error, error ? error : "Unknown", sizeof(debug_info.last_error) - 1);
    debug_info.last_error[sizeof(debug_info.last_error) - 1] = '\0';
    
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), "Error: %s", 
             error ? error : "Unknown");
    
    // Don't call UI updates directly
}

void start_ble_debug_display(void) {
    ESP_LOGI(TAG, "🚀 STARTING BLE DEBUG DISPLAY");
    
    memset(&debug_info, 0, sizeof(debug_info));
    debug_info.show_debug = true;
    debug_info.connection_start_time = esp_timer_get_time() / 1000;
    debug_info.last_status_update = debug_info.connection_start_time;
    
    ESP_LOGI(TAG, "   Debug info initialized:");
    ESP_LOGI(TAG, "      Start time: %lu ms", debug_info.connection_start_time);
    ESP_LOGI(TAG, "      Show debug: %s", debug_info.show_debug ? "YES" : "NO");
    
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), "Starting scan...");
    
    log_debug_event("DEBUG_DISPLAY_START", "BLE scanning initiated");
    update_simple_status_display(STATUS_SCANNING, "Initializing BLE...");
    update_debug_display();
}

// Toggle between debug and normal view with touch
void toggle_debug_view(void) {
    uint32_t current_time = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "👆 TOGGLE DEBUG VIEW");
    ESP_LOGI(TAG, "   Previous show_debug: %s", debug_info.show_debug ? "YES" : "NO");
    ESP_LOGI(TAG, "   Time since last touch: %lu ms", current_time - debug_info.last_touch_time);
    
    debug_info.show_debug = !debug_info.show_debug;
    debug_info.last_touch_time = current_time;
    
    ESP_LOGI(TAG, "   New show_debug: %s", debug_info.show_debug ? "YES" : "NO");
    
    if (debug_info.show_debug) {
        ESP_LOGI(TAG, "   📊 Switching to debug view");
        log_debug_event("DEBUG_VIEW_ON", "Showing detailed debug info");
        update_debug_display();
    } else {
        ESP_LOGI(TAG, "   📱 Switching to normal view");
        // Return to normal status view
        const char* details = debug_info.elm327_found ? "Ready" : "Searching...";
        connection_status_t status = debug_info.elm327_found ? STATUS_CONNECTED : STATUS_SCANNING;
        log_debug_event("DEBUG_VIEW_OFF", "Showing normal status");
        update_simple_status_display(status, details);
    }
}

static void update_ui_from_main_loop(void) {
    static uint32_t last_ui_update = 0;
    uint32_t current_time = esp_timer_get_time() / 1000;
    
    // Update UI every 500ms to avoid overwhelming it
    if (current_time - last_ui_update < 500) {
        return;
    }
    last_ui_update = current_time;
    
    char status_text[200];
    uint32_t elapsed_time = current_time - debug_info.connection_start_time;
    
    if (debug_info.elm327_found) {
        snprintf(status_text, sizeof(status_text), 
                "✅ ELM327 Connected!\n"
                "Device: %s\n"
                "⏱️ %lu.%03lu s", 
                debug_info.device_name[0] ? debug_info.device_name : "ELM327",
                elapsed_time / 1000, elapsed_time % 1000);
    } else {
        switch (current_connection_status) {
            case STATUS_SCANNING:
                snprintf(status_text, sizeof(status_text), 
                        "🔍 Scanning...\n"
                        "Found: %d devices\n"
                        "⏱️ %lu.%03lu s", 
                        debug_info.devices_found,
                        elapsed_time / 1000, elapsed_time % 1000);
                break;
            case STATUS_CONNECTING:
                snprintf(status_text, sizeof(status_text), 
                        "🔗 Connecting...\n"
                        "Testing: %d/%d\n"
                        "⏱️ %lu.%03lu s", 
                        debug_info.devices_tested, debug_info.devices_found,
                        elapsed_time / 1000, elapsed_time % 1000);
                break;
            case STATUS_TESTING:
                snprintf(status_text, sizeof(status_text), 
                        "🧪 Testing device...\n"
                        "Attempts: %d\n"
                        "⏱️ %lu.%03lu s", 
                        debug_info.connection_attempts,
                        elapsed_time / 1000, elapsed_time % 1000);
                break;
            case STATUS_ERROR:
                snprintf(status_text, sizeof(status_text), 
                        "❌ Error\n"
                        "%s\n"
                        "⏱️ %lu.%03lu s", 
                        debug_info.last_error,
                        elapsed_time / 1000, elapsed_time % 1000);
                break;
            default:
                snprintf(status_text, sizeof(status_text), 
                        "🔄 Initializing...\n"
                        "⏱️ %lu.%03lu s", 
                        elapsed_time / 1000, elapsed_time % 1000);
                break;
        }
    }
    
    // Safe to call LVGL from main task
    //lvgl_ui_update_pid("BLE Status", status_text);
}

bool lcd_notify_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *event_data, void *user_data) {
    lv_display_t *disp = (lv_display_t *)user_data;
    lv_display_flush_ready(disp);
    return false;
}

void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
    esp_lcd_panel_handle_t panel_handle = (esp_lcd_panel_handle_t)lv_display_get_user_data(disp);
    int x1 = area->x1;
    int x2 = area->x2;
    int y1 = area->y1;
    int y2 = area->y2;
    esp_lcd_panel_draw_bitmap(panel_handle, x1, y1, x2 + 1, y2 + 1, px_map);
}

void lvgl_port_update_callback(lv_display_t *disp) {
    esp_lcd_panel_handle_t panel_handle = (esp_lcd_panel_handle_t)lv_display_get_user_data(disp);
    lv_display_rotation_t rotation = lv_display_get_rotation(disp);

    switch (rotation) {
        case LV_DISPLAY_ROTATION_0:
            esp_lcd_panel_swap_xy(panel_handle, false);
            esp_lcd_panel_mirror(panel_handle, true, false);
            esp_lcd_touch_set_mirror_x(tp, false);
            esp_lcd_touch_set_mirror_y(tp, false);
            break;
        case LV_DISPLAY_ROTATION_90:
            esp_lcd_panel_swap_xy(panel_handle, true);
            esp_lcd_panel_mirror(panel_handle, true, true);
            esp_lcd_touch_set_mirror_x(tp, false);
            esp_lcd_touch_set_mirror_y(tp, false);
            break;
        case LV_DISPLAY_ROTATION_180:
            esp_lcd_panel_swap_xy(panel_handle, false);
            esp_lcd_panel_mirror(panel_handle, false, true);
            esp_lcd_touch_set_mirror_x(tp, false);
            esp_lcd_touch_set_mirror_y(tp, false);
            break;
        case LV_DISPLAY_ROTATION_270:
            esp_lcd_panel_swap_xy(panel_handle, true);
            esp_lcd_panel_mirror(panel_handle, false, false);
            esp_lcd_touch_set_mirror_x(tp, false);
            esp_lcd_touch_set_mirror_y(tp, false);
            break;
    }
}

void touch_lcd_cb(lv_indev_t *indev, lv_indev_data_t *data) {
    uint16_t x[1] = {0};
    uint16_t y[1] = {0};
    uint8_t count = 0;

    esp_lcd_touch_read_data((esp_lcd_touch_handle_t)lv_indev_get_user_data(indev));
    bool pressed = esp_lcd_touch_get_coordinates((esp_lcd_touch_handle_t)lv_indev_get_user_data(indev), x, y, NULL, &count, 1);

    if (pressed && count > 0) {
        data->point.x = x[0];
        data->point.y = y[0];
        data->state = LV_INDEV_STATE_PRESSED;
        
        uint32_t now = esp_timer_get_time() / 1000;
        
        ESP_LOGI(TAG, "👆 TOUCH DETECTED");
        ESP_LOGI(TAG, "   Position: (%d, %d)", x[0], y[0]);
        ESP_LOGI(TAG, "   Time since last touch: %lu ms", now - debug_info.last_touch_time);
        
        // Toggle debug view on touch (useful for debugging)
        if (now - debug_info.last_touch_time > 1000) { // Debounce 1 second
            ESP_LOGI(TAG, "   🔄 Toggling debug view (debounced)");
            toggle_debug_view();
        } else {
            ESP_LOGI(TAG, "   ⏸️ Touch ignored (debounce)");
        }
        
        // Screen wake-up logic
        if (screen_off_time <= -9999) {
            ESP_LOGI(TAG, "   💡 Waking up screen");
            screen_off_time = SCREEN_OFF_TIMEOUT;
            gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_ON_LEVEL);
        } else {
            screen_off_time = SCREEN_OFF_TIMEOUT;
        }
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

void lvgl_tick(void *arg) {
    lv_tick_inc(LVGL_TICK_RATE_MS);
}

lv_display_t *init_display()
{
    ESP_LOGI(TAG, "🖥️ INITIALIZING DISPLAY");

    ESP_LOGI(TAG, "📚 Initialize LVGL library");
    lv_init();

    // Create display object
    lv_display_t *disp = lv_display_create(LCD_H_RES, LCD_V_RES);
    ESP_LOGI(TAG, "✅ LVGL display object created (%dx%d)", LCD_H_RES, LCD_V_RES);

    ESP_LOGI(TAG, "💡 Configure LCD backlight");
    gpio_config_t bk_gpio_config = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << PIN_NUM_BK_LIGHT};
    ESP_ERROR_CHECK(gpio_config(&bk_gpio_config));
    ESP_LOGI(TAG, "✅ Backlight GPIO configured (pin %d)", PIN_NUM_BK_LIGHT);

#ifdef USE_GC9A01
    ESP_LOGI(TAG, "🚌 Initialize SPI bus for GC9A01");
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * 80 * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_LOGI(TAG, "✅ SPI bus initialized");

    ESP_LOGI(TAG, "📡 Install panel IO for GC9A01");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = PIN_NUM_LCD_CS,
        .dc_gpio_num = PIN_NUM_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_PIXEL_CLOCK_HZ,
        .trans_queue_depth = 10,
        .on_color_trans_done = lcd_notify_flush_ready,
        .user_ctx = disp,
        .lcd_cmd_bits = LCD_CMD_BITS,
        .lcd_param_bits = LCD_PARAM_BITS};
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config, &io_handle));
    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = PIN_NUM_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };

    ESP_LOGI(TAG, "🖥️ Install GC9A01 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(io_handle, &panel_config, &panel_handle));
#else
    ESP_LOGI(TAG, "🚌 Initialize QSPI bus for ST77916");
    const spi_bus_config_t buscfg_qspi = ST77916_PANEL_BUS_QSPI_CONFIG(TFT_SCK,
                                                                       TFT_SDA0,
                                                                       TFT_SDA1,
                                                                       TFT_SDA2,
                                                                       TFT_SDA3,
                                                                       LCD_H_RES * 80 * sizeof(uint16_t));
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg_qspi, SPI_DMA_CH_AUTO));
    ESP_LOGI(TAG, "✅ QSPI bus initialized");

    ESP_LOGI(TAG, "📡 Install panel IO for ST77916");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    const esp_lcd_panel_io_spi_config_t io_config_qspi = ST77916_PANEL_IO_QSPI_CONFIG(TFT_CS, lcd_notify_flush_ready, disp);
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config_qspi, &io_handle));

    ESP_LOGI(TAG, "🖥️ Install ST77916 panel driver");
    esp_lcd_panel_handle_t panel_handle = NULL;
    st77916_vendor_config_t vendor_config = {
        .flags = {
            .use_qspi_interface = 1,
        },
    };
    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = TFT_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
        .vendor_config = &vendor_config,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st77916(io_handle, &panel_config, &panel_handle));
#endif

    ESP_LOGI(TAG, "🔄 Initializing LCD panel");
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));

#ifdef USE_GC9A01
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, true, false));
#endif

    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
    ESP_LOGI(TAG, "✅ LCD panel initialized and turned on");

    ESP_LOGI(TAG, "👆 Initialize touch controller");
    esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_CST816S_CONFIG();

    ESP_LOGI(TAG, "🚌 Initialize I2C master bus for touch");
    i2c_master_bus_config_t i2c_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_HOST,
        .scl_io_num = TOUCH_PIN_NUM_I2C_SCL,
        .sda_io_num = TOUCH_PIN_NUM_I2C_SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t i2c_bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &i2c_bus_handle));
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus_handle, &tp_io_config, &tp_io_handle));

    esp_lcd_touch_config_t tp_cfg = {
        .x_max = LCD_H_RES,
        .y_max = LCD_V_RES,
        .rst_gpio_num = TOUCH_PIN_NUM_RST,
        .int_gpio_num = TOUCH_PIN_NUM_INT,
        .flags = {
            .swap_xy = 0,
            .mirror_x = 0,
            .mirror_y = 0,
        },
    };

    ESP_LOGI(TAG, "👆 Initialize touch controller CST816S");
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst816s(tp_io_handle, &tp_cfg, &tp));

    ESP_LOGI(TAG, "🎨 Configure LVGL buffers");
    size_t draw_buffer_sz = LCD_H_RES * 20 * sizeof(lv_color_t);
    void *buf1 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA);
    assert(buf1);
    void *buf2 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA);
    assert(buf2);
    ESP_LOGI(TAG, "✅ Draw buffers allocated (%zu bytes each)", draw_buffer_sz);

    lv_display_set_buffers(disp, buf1, buf2, draw_buffer_sz, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(disp, lvgl_flush_cb);
    lv_display_set_user_data(disp, panel_handle);

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touch_lcd_cb);
    lv_indev_set_user_data(indev, tp);
    ESP_LOGI(TAG, "✅ Touch input device configured");

    ESP_LOGI(TAG, "💡 Turn on LCD backlight");
    gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_ON_LEVEL);

    ESP_LOGI(TAG, "🎉 Display initialization complete");
    return disp;
}

void obd2_task(void *arg) {
    int pid_index = 0;
    int connection_check_count = 0;
    int successful_requests = 0;
    int failed_requests = 0;
    uint32_t task_start_time = esp_timer_get_time() / 1000;
    
    // Get PID count from OBD2 module
    size_t total_pids = obd2_get_pid_count();
    
    ESP_LOGI(TAG, "🚗 OBD2 TASK STARTED");
    ESP_LOGI(TAG, "   Available PIDs: %zu", total_pids);
    ESP_LOGI(TAG, "   Task start time: %lu ms", task_start_time);
    
    while (true) {
        uint32_t current_time = esp_timer_get_time() / 1000;
        uint32_t task_runtime = current_time - task_start_time;
        
        if (!elm327_is_connected()) {
            connection_check_count++;
            
            if (connection_check_count % 10 == 1) {  // Every 20 seconds
                ESP_LOGW(TAG, "⚠️ ELM327 NOT CONNECTED");
                ESP_LOGW(TAG, "   Connection checks: %d", connection_check_count);
                ESP_LOGW(TAG, "   Task runtime: %lu.%03lu s", task_runtime / 1000, task_runtime % 1000);
                ESP_LOGW(TAG, "   Waiting for ELM327 connection...");
                
                // Update display only if not showing debug info
                if (!debug_info.show_debug && current_connection_status != STATUS_CONNECTED) {
                    update_simple_status_display(STATUS_SCANNING, "Waiting for ELM327...");
                }
            }
            
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        
        // Reset connection check counter when connected
        if (connection_check_count > 0) {
            ESP_LOGI(TAG, "✅ ELM327 CONNECTION ESTABLISHED");
            ESP_LOGI(TAG, "   Previous disconnected time: %d s", (connection_check_count * 2));
            ESP_LOGI(TAG, "   Task runtime: %lu.%03lu s", task_runtime / 1000, task_runtime % 1000);
            ESP_LOGI(TAG, "   Starting PID request sequence");
            
            connection_check_count = 0;
            
            // Update to connected status
            ble_debug_elm327_connected("ELM327", "Active");
            
            // Wait a bit more to ensure ELM327 is fully initialized
            ESP_LOGI(TAG, "⏳ Waiting 2 seconds for ELM327 initialization");
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        
        // Get current PID info
        const char *current_pid_request = obd2_get_pid_request(pid_index);
        const char *current_pid_name = obd2_get_pid_name(pid_index);
        
        if (!current_pid_request || !current_pid_name) {
            ESP_LOGE(TAG, "❌ Invalid PID index: %d", pid_index);
            ESP_LOGE(TAG, "   Total PIDs available: %zu", total_pids);
            pid_index = 0;  // Reset to first PID
            continue;
        }
        
        ESP_LOGI(TAG, "📤 SENDING PID REQUEST");
        ESP_LOGI(TAG, "   Request #%d", successful_requests + failed_requests + 1);
        ESP_LOGI(TAG, "   PID: %s (%s)", current_pid_request, current_pid_name);
        ESP_LOGI(TAG, "   PID index: %d/%zu", pid_index, total_pids - 1);
        ESP_LOGI(TAG, "   Success rate: %d/%d (%.1f%%)", 
                 successful_requests, 
                 successful_requests + failed_requests,
                 (successful_requests + failed_requests > 0) ? 
                 (100.0 * successful_requests / (successful_requests + failed_requests)) : 0.0);
        
        // Send PID request
        esp_err_t ret = obd2_send_pid_by_index(pid_index);
        if (ret != ESP_OK) {
            failed_requests++;
            ESP_LOGE(TAG, "❌ PID REQUEST FAILED");
            ESP_LOGE(TAG, "   PID: %s (%s)", current_pid_request, current_pid_name);
            ESP_LOGE(TAG, "   Error: %s", esp_err_to_name(ret));
            ESP_LOGE(TAG, "   Total failures: %d", failed_requests);
        } else {
            successful_requests++;
            ESP_LOGI(TAG, "✅ PID REQUEST SENT");
            ESP_LOGI(TAG, "   PID: %s (%s)", current_pid_request, current_pid_name);
            ESP_LOGI(TAG, "   Total successful: %d", successful_requests);
        }
        
        // Move to next PID (cycle through all available PIDs)
        //pid_index = (pid_index + 1) % total_pids;
        if (pid_index == 0) {
            ESP_LOGI(TAG, "🔄 PID cycle complete, restarting from first PID");
        }
        
        // Wait before next request
        ESP_LOGI(TAG, "⏳ Waiting 3 seconds before next request");
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

void screen_off_timer(void *arg) {
    screen_off_time--;
    if (screen_off_time <= 0 && screen_off_time > -9999) {
        ESP_LOGI(TAG, "💤 SCREEN OFF TIMER TRIGGERED");
        ESP_LOGI(TAG, "   Turning off backlight after %d seconds", SCREEN_OFF_TIMEOUT);
        gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_OFF_LEVEL);
        screen_off_time = -9999;
    }
}

void app_main(void) {
    uint32_t app_start_time = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "🚀 ESP32 OBD2 SCANNER STARTING");
    ESP_LOGI(TAG, "=== SYSTEM INFORMATION ===");
    ESP_LOGI(TAG, "   App start time: %lu ms", app_start_time);
    ESP_LOGI(TAG, "   Free heap: %ld bytes", esp_get_free_heap_size());
    ESP_LOGI(TAG, "   Minimum free heap: %ld bytes", esp_get_minimum_free_heap_size());
    ESP_LOGI(TAG, "   Largest free block: %d bytes", heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT));
    ESP_LOGI(TAG, "==========================");

    // Initialize NVS
    ESP_LOGI(TAG, "💾 Initializing NVS Flash");
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "   NVS partition was truncated, erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_LOGI(TAG, "✅ NVS Flash initialized");

    // Initialize display first for visual feedback
    ESP_LOGI(TAG, "🖥️ Initializing display system");
    lv_display_t *disp = init_display();
    if (!disp) {
        ESP_LOGE(TAG, "❌ FATAL: Failed to initialize display");
        ESP_LOGE(TAG, "   System cannot continue without display");
        while (true) vTaskDelay(portMAX_DELAY);
    }
    ESP_LOGI(TAG, "✅ Display system ready");

    // Install LVGL tick timer
    ESP_LOGI(TAG, "⏰ Installing LVGL tick timer");
    esp_timer_create_args_t lvgl_timer_args = {
        .callback = lvgl_tick,
        .name = "lvgl_tick",
    };
    esp_timer_handle_t lvgl_timer;
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_timer_args, &lvgl_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_timer, LVGL_TICK_RATE_MS * 1000));
    ESP_LOGI(TAG, "✅ LVGL tick timer running (%d ms period)", LVGL_TICK_RATE_MS);

    // Initialize UI
    ESP_LOGI(TAG, "🎨 Initializing user interface");
    init_screen();
    ESP_LOGI(TAG, "✅ User interface ready");
    
    // Initialize LCD debugging EARLY for visual feedback
    ESP_LOGI(TAG, "🐛 Starting debug display system");
    start_ble_debug_display();

    // Install screen off timer
    ESP_LOGI(TAG, "💤 Installing screen off timer");
    esp_timer_create_args_t screen_timer_args = {
        .callback = screen_off_timer,
        .name = "screen_off",
    };
    esp_timer_handle_t screen_timer;
    ESP_ERROR_CHECK(esp_timer_create(&screen_timer_args, &screen_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(screen_timer, 1000000)); // 1 second
    ESP_LOGI(TAG, "✅ Screen off timer running (%d second timeout)", SCREEN_OFF_TIMEOUT);

    // Initialize ELM327 module
    ESP_LOGI(TAG, "🔧 Initializing ELM327 module");
    ESP_ERROR_CHECK(elm327_init());
    ESP_LOGI(TAG, "✅ ELM327 module ready");
    
    // Initialize OBD2 with response callback
    ESP_LOGI(TAG, "🚗 Initializing OBD2 module");
    ESP_ERROR_CHECK(obd2_init(obd2_response_cb));
    ESP_LOGI(TAG, "✅ OBD2 module ready");

    // Initialize BLE (this will start scanning automatically)
    ESP_LOGI(TAG, "📡 Initializing BLE module");
    update_simple_status_display(STATUS_SCANNING, "Starting BLE...");
    ESP_ERROR_CHECK(ble_init());
    ESP_LOGI(TAG, "✅ BLE module ready and scanning started");

    // Create OBD2 task
    ESP_LOGI(TAG, "🔧 Creating OBD2 task");
    BaseType_t task_result = xTaskCreate(obd2_task, "obd2_task", 4096, NULL, 4, NULL);
    if (task_result != pdPASS) {
        ESP_LOGE(TAG, "❌ Failed to create OBD2 task");
    } else {
        ESP_LOGI(TAG, "✅ OBD2 task created successfully");
    }

    uint32_t init_complete_time = esp_timer_get_time() / 1000;
    uint32_t init_duration = init_complete_time - app_start_time;
    
    ESP_LOGI(TAG, "🎉 INITIALIZATION COMPLETE");
    ESP_LOGI(TAG, "=== STARTUP SUMMARY ===");
    ESP_LOGI(TAG, "   Initialization time: %lu.%03lu seconds", init_duration / 1000, init_duration % 1000);
    ESP_LOGI(TAG, "   Free heap after init: %ld bytes", esp_get_free_heap_size());
    ESP_LOGI(TAG, "   Entering main loop...");
    ESP_LOGI(TAG, "=======================");

    // Main loop with enhanced monitoring
    uint32_t loop_count = 0;
    uint32_t last_heap_check = 0;
    uint32_t last_status_log = 0;
    
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10));
        update_ui_from_main_loop();
        lv_timer_handler();
        loop_count++;
        
        uint32_t current_time = esp_timer_get_time() / 1000;
        
        // Periodic heap monitoring (every 10 seconds)
        if (current_time - last_heap_check >= 10000) {
            size_t free_heap = esp_get_free_heap_size();
            size_t min_heap = esp_get_minimum_free_heap_size();
            
            if (free_heap < MIN_HEAP_THRESHOLD) {
                ESP_LOGW(TAG, "⚠️ LOW HEAP WARNING");
                ESP_LOGW(TAG, "   Current free heap: %zu bytes", free_heap);
                ESP_LOGW(TAG, "   Minimum reached: %zu bytes", min_heap);
                ESP_LOGW(TAG, "   Threshold: %d bytes", MIN_HEAP_THRESHOLD);
            } else {
                ESP_LOGD(TAG, "💾 Heap status: %zu bytes free (min: %zu)", free_heap, min_heap);
            }
            
            last_heap_check = current_time;
        }
        
        // Periodic status logging (every 30 seconds)
        if (current_time - last_status_log >= 30000) {
            uint32_t uptime = current_time - app_start_time;
            ESP_LOGI(TAG, "📊 SYSTEM STATUS");
            ESP_LOGI(TAG, "   Uptime: %lu.%03lu seconds", uptime / 1000, uptime % 1000);
            ESP_LOGI(TAG, "   Main loop iterations: %lu", loop_count);
            ESP_LOGI(TAG, "   Connection status: %d", current_connection_status);
            ESP_LOGI(TAG, "   ELM327 connected: %s", elm327_is_connected() ? "YES" : "NO");
            ESP_LOGI(TAG, "   BLE connected: %s", ble_is_connected() ? "YES" : "NO");
            ESP_LOGI(TAG, "   Debug display: %s", debug_info.show_debug ? "ON" : "OFF");
            
            last_status_log = current_time;
        }
    }
}

esp_err_t app_wifi_init(void) {
    ESP_LOGI(TAG, "📶 INITIALIZING WIFI");
    
    if (wifi_initialized) {
        ESP_LOGW(TAG, "⚠️ WiFi already initialized");
        return ESP_OK;
    }

    esp_err_t ret = esp_netif_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Netif init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "✅ Network interface initialized");

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Event loop creation failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "✅ Event loop created");

    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ WiFi init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    wifi_initialized = true;
    ESP_LOGI(TAG, "✅ WiFi initialized successfully");
    return ESP_OK;
}

esp_err_t app_wifi_deinit(void) {
    if (!wifi_initialized) {
        ESP_LOGW(TAG, "⚠️ WiFi not initialized");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "📶 DEINITIALIZING WIFI");
    esp_err_t ret = esp_wifi_deinit();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ WiFi deinit failed: %s", esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "✅ WiFi deinitialized");
    }
    
    esp_event_loop_delete_default();
    esp_netif_deinit();
    wifi_initialized = false;
    ESP_LOGI(TAG, "✅ WiFi cleanup complete");
    return ESP_OK;
}

void obd2_response_cb(const char *pid_name, const char *value) {
    static int response_count = 0;
    static uint32_t last_response_time = 0;
    
    response_count++;
    uint32_t current_time = esp_timer_get_time() / 1000;
    uint32_t time_since_last = current_time - last_response_time;
    
    ESP_LOGI(TAG, "📈 OBD2 RESPONSE RECEIVED");
    ESP_LOGI(TAG, "   Response #%d", response_count);
    ESP_LOGI(TAG, "   PID: %s", pid_name ? pid_name : "unknown");
    ESP_LOGI(TAG, "   Value: %s", value ? value : "null");
    ESP_LOGI(TAG, "   Time since last response: %lu ms", time_since_last);
    ESP_LOGI(TAG, "   Response rate: %.2f responses/min", 
             (response_count > 1 && current_time > 0) ? (response_count * 60000.0 / current_time) : 0.0);
    
    last_response_time = current_time;
    
    // Update UI with the response - this will override debug display when data flows
    if (pid_name && value) {
        ESP_LOGI(TAG, "🖥️ Updating UI display");
        debug_info.show_debug = false; // Switch to normal OBD2 display
        lvgl_ui_update_pid(pid_name, value);
    } else {
        ESP_LOGW(TAG, "⚠️ Invalid response data, not updating UI");
    }
}