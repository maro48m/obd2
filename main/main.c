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
} debug_info_t;

static debug_info_t debug_info = {0};

static connection_status_t current_connection_status = STATUS_SCANNING;

// Update LCD with BLE debugging info
void update_debug_display(void) {
    if (!debug_info.show_debug) return;
    
    char debug_text[200];
    
    if (debug_info.elm327_found) {
        snprintf(debug_text, sizeof(debug_text), 
                "ELM327 CONNECTED!\nDevice: %s\nMAC: %s\nReady for OBD2", 
                debug_info.device_name[0] ? debug_info.device_name : "Unknown", 
                debug_info.device_mac);
    } else {
        snprintf(debug_text, sizeof(debug_text), 
                "BLE Status:\nFound: %d devices\nTested: %d devices\nAttempts: %d\nStatus: %s", 
                debug_info.devices_found, debug_info.devices_tested, 
                debug_info.connection_attempts, debug_info.current_status);
    }
    
    lvgl_ui_update_pid("BLE Debug", debug_text);
}

void update_simple_status_display(connection_status_t status, const char* details) {
    current_connection_status = status;
    
    char status_text[150];
    switch (status) {
        case STATUS_SCANNING:
            snprintf(status_text, sizeof(status_text), "🔍 Scanning for ELM327...\n%s", details ? details : "Please wait...");
            break;
        case STATUS_CONNECTING:
            snprintf(status_text, sizeof(status_text), "🔗 Connecting to device...\n%s", details ? details : "Establishing connection...");
            break;
        case STATUS_TESTING:
            snprintf(status_text, sizeof(status_text), "🧪 Testing device...\n%s", details ? details : "Checking compatibility...");
            break;
        case STATUS_CONNECTED:
            snprintf(status_text, sizeof(status_text), "✅ ELM327 Connected!\n%s", details ? details : "Ready for OBD2 data");
            debug_info.show_debug = false; // Switch to normal display
            break;
        case STATUS_ERROR:
            snprintf(status_text, sizeof(status_text), "❌ Connection Error\n%s", details ? details : "Will retry...");
            break;
    }
    
    lvgl_ui_update_pid("Connection Status", status_text);
}

// Called from BLE module
void ble_debug_device_found(const char* name) {
    debug_info.devices_found++;
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), 
             "Found: %s", name ? name : "Unknown");
    
    char details[64];
    snprintf(details, sizeof(details), "Found %d devices", debug_info.devices_found);
    update_simple_status_display(STATUS_SCANNING, details);
    update_debug_display();
}

void ble_debug_testing_device(int device_num, int total, const char* mac) {
    debug_info.devices_tested = device_num;
    debug_info.connection_attempts++;
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), 
             "Testing %d/%d", device_num, total);
    if (mac) {
        strncpy(debug_info.device_mac, mac, sizeof(debug_info.device_mac) - 1);
        debug_info.device_mac[sizeof(debug_info.device_mac) - 1] = '\0';
    }
    
    char details[64];
    snprintf(details, sizeof(details), "Testing device %d of %d", device_num, total);
    update_simple_status_display(STATUS_TESTING, details);
    update_debug_display();
}

void ble_debug_connecting(const char* details) {
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), 
             "Connecting...");
    update_simple_status_display(STATUS_CONNECTING, details);
    update_debug_display();
}

void ble_debug_elm327_connected(const char* name, const char* mac) {
    debug_info.elm327_found = true;
    if (name) {
        strncpy(debug_info.device_name, name, sizeof(debug_info.device_name) - 1);
        debug_info.device_name[sizeof(debug_info.device_name) - 1] = '\0';
    }
    if (mac) {
        strncpy(debug_info.device_mac, mac, sizeof(debug_info.device_mac) - 1);
        debug_info.device_mac[sizeof(debug_info.device_mac) - 1] = '\0';
    }
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), "Connected!");
    
    char details[64];
    snprintf(details, sizeof(details), "Device: %s", name ? name : "ELM327");
    update_simple_status_display(STATUS_CONNECTED, details);
    update_debug_display();
}

void ble_debug_error(const char* error) {
    strncpy(debug_info.last_error, error, sizeof(debug_info.last_error) - 1);
    debug_info.last_error[sizeof(debug_info.last_error) - 1] = '\0';
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), "Error: %s", error);
    update_simple_status_display(STATUS_ERROR, error);
    update_debug_display();
}

void start_ble_debug_display(void) {
    memset(&debug_info, 0, sizeof(debug_info));
    debug_info.show_debug = true;
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), "Starting scan...");
    update_simple_status_display(STATUS_SCANNING, "Initializing BLE...");
    update_debug_display();
}

// Toggle between debug and normal view with touch
void toggle_debug_view(void) {
    debug_info.show_debug = !debug_info.show_debug;
    if (debug_info.show_debug) {
        update_debug_display();
    } else {
        // Return to normal status view
        const char* details = debug_info.elm327_found ? "Ready" : "Searching...";
        connection_status_t status = debug_info.elm327_found ? STATUS_CONNECTED : STATUS_SCANNING;
        update_simple_status_display(status, details);
    }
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
        ESP_LOGI(TAG, "Touch at: %d, %d", x[0], y[0]);
        data->state = LV_INDEV_STATE_PRESSED;
        
        // Toggle debug view on touch (useful for debugging)
        static uint32_t last_touch = 0;
        uint32_t now = esp_timer_get_time() / 1000;
        if (now - last_touch > 1000) { // Debounce 1 second
            toggle_debug_view();
            last_touch = now;
        }
        
        if (screen_off_time == -9999) {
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
    ESP_LOGI(TAG, "Initialize LVGL library");
    lv_init();

    // Create display object
    lv_display_t *disp = lv_display_create(LCD_H_RES, LCD_V_RES);

    ESP_LOGI(TAG, "Turn off LCD backlight");
    gpio_config_t bk_gpio_config = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << PIN_NUM_BK_LIGHT};
    ESP_ERROR_CHECK(gpio_config(&bk_gpio_config));

#ifdef USE_GC9A01
    ESP_LOGI(TAG, "Initialize SPI bus");
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * 80 * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG, "Install panel IO");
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

    ESP_LOGI(TAG, "Install GC9A01 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(io_handle, &panel_config, &panel_handle));
#else
    ESP_LOGI(TAG, "Initialize QSPI bus");
    const spi_bus_config_t buscfg_qspi = ST77916_PANEL_BUS_QSPI_CONFIG(TFT_SCK,
                                                                       TFT_SDA0,
                                                                       TFT_SDA1,
                                                                       TFT_SDA2,
                                                                       TFT_SDA3,
                                                                       LCD_H_RES * 80 * sizeof(uint16_t));
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg_qspi, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG, "Install panel IO");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    const esp_lcd_panel_io_spi_config_t io_config_qspi = ST77916_PANEL_IO_QSPI_CONFIG(TFT_CS, lcd_notify_flush_ready, disp);
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config_qspi, &io_handle));

    ESP_LOGI(TAG, "Install ST77916 panel driver");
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
    ESP_LOGI(TAG, "Install ST77916 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_st77916(io_handle, &panel_config, &panel_handle));
#endif

    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));

#ifdef USE_GC9A01
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, true, false));
#endif

    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_CST816S_CONFIG();

    ESP_LOGI(TAG, "Initialize I2C master bus");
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

    ESP_LOGI(TAG, "Initialize touch controller cst816s");
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst816s(tp_io_handle, &tp_cfg, &tp));

    size_t draw_buffer_sz = LCD_H_RES * 20 * sizeof(lv_color_t);
    void *buf1 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA);
    assert(buf1);
    void *buf2 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA);
    assert(buf2);

    lv_display_set_buffers(disp, buf1, buf2, draw_buffer_sz, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(disp, lvgl_flush_cb);
    lv_display_set_user_data(disp, panel_handle);

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touch_lcd_cb);
    lv_indev_set_user_data(indev, tp);

    ESP_LOGI(TAG, "Turn on LCD backlight");
    gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_ON_LEVEL);

    return disp;
}

void obd2_task(void *arg) {
    int pid_index = 0;
    int connection_check_count = 0;
    int successful_requests = 0;
    int failed_requests = 0;
    
    // Get PID count from OBD2 module
    size_t total_pids = obd2_get_pid_count();
    
    ESP_LOGI(TAG, "OBD2 task started - %zu PIDs available", total_pids);
    
    while (true) {
        if (!elm327_is_connected()) {
            connection_check_count++;
            
            if (connection_check_count % 10 == 1) {  // Every 20 seconds
                ESP_LOGW(TAG, "ELM327 not connected, waiting... (%d checks)", connection_check_count);
                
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
            ESP_LOGI(TAG, "ELM327 connected! Starting PID requests");
            connection_check_count = 0;
            
            // Update to connected status
            ble_debug_elm327_connected("ELM327", "Active");
            
            // Wait a bit more to ensure ELM327 is fully initialized
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        
        // Get current PID info
        const char *current_pid_request = obd2_get_pid_request(pid_index);
        const char *current_pid_name = obd2_get_pid_name(pid_index);
        
        if (!current_pid_request || !current_pid_name) {
            ESP_LOGE(TAG, "Invalid PID index: %zu", (size_t)pid_index);
            pid_index = 0;  // Reset to first PID
            continue;
        }
        
        ESP_LOGI(TAG, "Sending PID request #%d: %s (%s)", 
                 successful_requests + failed_requests + 1, current_pid_request, current_pid_name);
        
        // Send PID request
        esp_err_t ret = obd2_send_pid_by_index(pid_index);
        if (ret != ESP_OK) {
            failed_requests++;
            ESP_LOGE(TAG, "Failed to send PID %s: %s (failures: %d)", 
                     current_pid_request, esp_err_to_name(ret), failed_requests);
        } else {
            ESP_LOGI(TAG, "Successfully sent PID request: %s (%s)", current_pid_request, current_pid_name);
            successful_requests++;
        }
        
        // Move to next PID (cycle through all available PIDs)
        //pid_index = (pid_index + 1) % total_pids;
        
        // Wait before next request
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

void screen_off_timer(void *arg) {
    screen_off_time--;
    if (screen_off_time <= 0 && screen_off_time != -9999) {
        ESP_LOGI(TAG, "Screen off");
        gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_OFF_LEVEL);
        screen_off_time = -9999;
    }
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "=== ESP32 OBD2 Scanner Starting ===");
    ESP_LOGI(TAG, "Free heap: %ld bytes", esp_get_free_heap_size());

    // Initialize display first for visual feedback
    ESP_LOGI(TAG, "Initializing display...");
    lv_display_t *disp = init_display();
    if (!disp) {
        ESP_LOGE(TAG, "Failed to init display");
        while (true) vTaskDelay(portMAX_DELAY);
    }

    ESP_LOGI(TAG, "Installing LVGL tick timer");
    esp_timer_create_args_t lvgl_timer_args = {
        .callback = lvgl_tick,
        .name = "lvgl_tick",
    };
    esp_timer_handle_t lvgl_timer;
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_timer_args, &lvgl_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_timer, LVGL_TICK_RATE_MS * 1000));

    ESP_LOGI(TAG, "Initializing UI");
    init_screen();
    
    // Initialize LCD debugging EARLY for visual feedback
    start_ble_debug_display();

    esp_timer_create_args_t screen_timer_args = {
        .callback = screen_off_timer,
        .name = "screen_off",
    };
    esp_timer_handle_t screen_timer;
    ESP_ERROR_CHECK(esp_timer_create(&screen_timer_args, &screen_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(screen_timer, 1000000));

    // Initialize ELM327 module
    ESP_LOGI(TAG, "Initializing ELM327 module...");
    ESP_ERROR_CHECK(elm327_init());
    
    // Initialize OBD2 with response callback
    ESP_LOGI(TAG, "Initializing OBD2 module...");
    ESP_ERROR_CHECK(obd2_init(obd2_response_cb));

    // Initialize BLE (this will start scanning automatically)
    ESP_LOGI(TAG, "Initializing BLE module...");
    update_simple_status_display(STATUS_SCANNING, "Starting BLE...");
    ESP_ERROR_CHECK(ble_init());

    ESP_LOGI(TAG, "Creating OBD2 task...");
    xTaskCreate(obd2_task, "obd2_task", 4096, NULL, 4, NULL);

    ESP_LOGI(TAG, "=== Initialization complete, entering main loop ===");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10));
        lv_timer_handler();
        
        // Periodic heap monitoring
        static int heap_check_counter = 0;
        if (++heap_check_counter >= 1000) { // Every ~10 seconds
            size_t free_heap = esp_get_free_heap_size();
            if (free_heap < MIN_HEAP_THRESHOLD) {
                ESP_LOGW(TAG, "Low heap warning: %zu bytes", free_heap);
            }
            heap_check_counter = 0;
        }
    }
}

esp_err_t app_wifi_init(void) {
    ESP_LOGI(TAG, "Initializing WiFi");
    if (wifi_initialized) {
        ESP_LOGW(TAG, "WiFi already initialized");
        return ESP_OK;
    }

    esp_err_t ret = esp_netif_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Netif init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Event loop creation failed: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    wifi_initialized = true;
    ESP_LOGI(TAG, "WiFi initialized successfully");
    return ESP_OK;
}

esp_err_t app_wifi_deinit(void) {
    if (!wifi_initialized) {
        ESP_LOGW(TAG, "WiFi not initialized");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Deinitializing WiFi");
    esp_err_t ret = esp_wifi_deinit();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi deinit failed: %s", esp_err_to_name(ret));
    }
    esp_event_loop_delete_default();
    esp_netif_deinit();
    wifi_initialized = false;
    ESP_LOGI(TAG, "WiFi deinitialized successfully");
    return ESP_OK;
}

void obd2_response_cb(const char *pid_name, const char *value) {
    static int response_count = 0;
    response_count++;
    
    ESP_LOGI(TAG, "OBD2 Response #%d - PID: %s, Value: %s", response_count, pid_name, value);
    
    // Update UI with the response - this will override debug display when data flows
    debug_info.show_debug = false; // Switch to normal OBD2 display
    lvgl_ui_update_pid(pid_name, value);
}