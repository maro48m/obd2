#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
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
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_task_wdt.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "main.h"
#include "lvgl_ui.h"
#include "ble.h"
#include "obd2.h"
#include "elm327.h"
#include "config.h"
#include "web_server.h"
#include "logger.h"
#ifdef USE_GC9A01
#include "esp_lcd_gc9a01.h"
#else
#include "esp_lcd_st77916.h"
#endif

#include "ui_types.h"


static const char *TAG = "MAIN";

// Logging macros - errors always enabled, others controlled by MAIN_VERBOSE_LOGS
#if MAIN_VERBOSE_LOGS
    #define LOG_I(tag, format, ...) ESP_LOGI(tag, format, ##__VA_ARGS__)
    #define LOG_W(tag, format, ...) ESP_LOGW(tag, format, ##__VA_ARGS__)
    #define LOG_D(tag, format, ...) ESP_LOGD(tag, format, ##__VA_ARGS__)
#else
    #define LOG_I(tag, format, ...)
    #define LOG_W(tag, format, ...)
    #define LOG_D(tag, format, ...)
#endif
// Errors always enabled
#define LOG_E(tag, format, ...) ESP_LOGE(tag, format, ##__VA_ARGS__)

static bool wifi_initialized = false;
static bool wifi_ap_initialized = false;
static volatile bool wifi_mode_active = false;  // Volatile: accessed by multiple tasks
static device_config_t saved_device_config = {0};
static bool has_saved_device = false;

#define LVGL_TICK_RATE_MS 20

#ifdef CONFIG_IDF_TARGET_ESP32C3
#define MIN_HEAP_THRESHOLD 10000 // 10KB
#define DISPLAY_TASK_STACK_SIZE 8192     // Add this new constant (increased stack)
#else
    #define MIN_HEAP_THRESHOLD 500000 // 500KB
    #define DISPLAY_TASK_STACK_SIZE 12288     // Add this new constant (increased stack)
#endif
#define LONG_PRESS_THRESHOLD_MS 3000 // 3 seconds for long press (WiFi toggle)
#define DEMO_MODE_LONG_PRESS_MS 5000 // 5 seconds for demo mode toggle

#define CRITICAL_HEAP_THRESHOLD (16 * 1024) // 16KB critical
#define MEMORY_CHECK_INTERVAL 30000         // 30 seconds

#define UI_QUEUE_SIZE 10


#define DISPLAY_TASK_PRIORITY 10

#define SWIPE_THRESHOLD_VERTICAL 50    // Minimum vertical distance for swipe (pixels)
#define SWIPE_THRESHOLD_HORIZONTAL 30  // Maximum horizontal drift allowed (pixels)
#define SWIPE_MAX_DURATION_MS 1000
#define SCREEN_OFF_TIMEOUT 60000        // 60 seconds

static size_t initial_heap = 0;

esp_lcd_touch_handle_t tp = NULL;
int screen_off_time = SCREEN_OFF_TIMEOUT;

static touch_state_t touch_state = {0};

static debug_info_t debug_info = {0};
static connection_status_t current_connection_status = STATUS_SCANNING;

// Memory management variables
static uint32_t last_memory_check = 0;
static uint32_t memory_warning_count = 0;

static bool memory_critical_mode = false;

// pid_table index of the PID currently shown on screen (SIZE_MAX = none).
// Written by obd2_task (before each request) and by the swipe handler;
// read by obd2_response_cb in the NimBLE context, whose filter path must not
// touch the config (it would block on the config lock). Exception (existing
// behaviour): update_connection_status() reads the config under its lock once,
// on the transition to STATUS_CONNECTED. A size_t store/load is atomic on
// Xtensa/RISC-V.
static volatile size_t s_active_pid_table_index = SIZE_MAX;

// UI task communication
static QueueHandle_t ui_command_queue = NULL;
static SemaphoreHandle_t ui_mutex = NULL;

// Current PID display values
static char current_pid_name[16] = {0};
static char current_pid_value[16] = {0};

// Forward declarations
static void init_configuration_system(void);
static void handle_long_press_config_operation(void);
static void clear_device_config(void);

static void send_ui_command(const ui_command_t *cmd);
static void send_ui_connection_update(connection_status_t status, const char* device_name, const char* details);
static void send_ui_pid_update(size_t pid_index, const char* name, const char* value);



static bool wifi_ap_active = false;
static char wifi_ap_ssid[32];
static char wifi_ap_password[64];

// Demo mode state
static demo_mode_t g_demo_mode = {0};

// Forward declarations for WiFi AP functionality
static void start_wifi_ap_with_random_credentials(void);
static void stop_wifi_ap(void);
static void generate_random_string(char* buffer, size_t length, bool alphanumeric_only);
static void show_wlan_qr_screen(void);
static void wifi_ap_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data);
static void resume_ble_operations_after_wifi(void);
static void pause_ble_operations_for_wifi(void);
static void show_web_qr_screen_with_server(void);

// Forward declarations for demo mode
static void demo_mode_start(void);
static void demo_mode_stop(void);
static bool demo_mode_is_active(void);
static void demo_mode_tick(void);
static void demo_mode_on_response(size_t pid_index, const char* value);

// UI command sending functions
static void send_ui_command(const ui_command_t *cmd) {
    
    if (ui_command_queue == NULL) {
        LOG_W(TAG, "⚠️ UI command queue not initialized");
        return;
    }
    
    BaseType_t result = xQueueSend(ui_command_queue, cmd, pdMS_TO_TICKS(100));
    if (result != pdPASS) {
        LOG_W(TAG, "⚠️ Failed to send UI command (queue full?)");
    }
}

static void send_ui_connection_update(connection_status_t status, const char* device_name, const char* details) {
    ui_command_t cmd = {0};
    cmd.cmd_type = UI_CMD_UPDATE_CONNECTION_STATUS;
    cmd.data.connection_info.status = status;
    
    if (device_name) {
        strncpy(cmd.data.connection_info.device_name, device_name, 
                sizeof(cmd.data.connection_info.device_name) - 1);
    }
    
    if (details) {
        strncpy(cmd.data.connection_info.details, details, 
                sizeof(cmd.data.connection_info.details) - 1);
    }
    
    send_ui_command(&cmd);
}

static void send_ui_pid_update(size_t pid_index, const char* name, const char* value) {
    if (!name || !value) return;

    ui_command_t cmd = {0};
    cmd.cmd_type = UI_CMD_UPDATE_PID_VALUE;

    // Copy name and value
    strncpy(cmd.data.pid_value.name, name, sizeof(cmd.data.pid_value.name) - 1);
    strncpy(cmd.data.pid_value.value, value, sizeof(cmd.data.pid_value.value) - 1);

    // Look up and add PID metadata
    if (pid_index != SIZE_MAX) {
        pid_info_t *pid_info = obd2_get_pid_info(pid_index);
        if (pid_info) {
            strncpy(cmd.data.pid_value.unit, pid_info->unit ? pid_info->unit : "",
                    sizeof(cmd.data.pid_value.unit) - 1);
            cmd.data.pid_value.min_value = pid_info->min_value;
            cmd.data.pid_value.max_value = pid_info->max_value;
            cmd.data.pid_value.label_scale_factor = pid_info->label_scale_factor;
            cmd.data.pid_value.needle_scale_factor = pid_info->needle_scale_factor;
        }
    } else {
        // Error/unknown PID - use safe defaults
        cmd.data.pid_value.unit[0] = '\0';
        cmd.data.pid_value.min_value = 0.0f;
        cmd.data.pid_value.max_value = 100.0f;
        cmd.data.pid_value.label_scale_factor = 1.0f;
        cmd.data.pid_value.needle_scale_factor = 1.0f;
    }

    send_ui_command(&cmd);
}

static void cleanup_memory(void) {
    size_t before = esp_get_free_heap_size();

    // OBD2 parser buffers are not cleared here: obd2_parse_response() clears
    // them itself after every response, and clearing them from this task
    // would race with the parser running in the NimBLE context.

    // Basic heap defrag
    void *temp = malloc(1024);
    if (temp) free(temp);
    
    // Task yield
    vTaskDelay(pdMS_TO_TICKS(5));
    
    size_t after = esp_get_free_heap_size();
    
    LOG_I(TAG, "🧹 Memory: %zu → %zu bytes", before, after);
}

static void monitor_system_health(void) {
    uint32_t current_time = esp_timer_get_time() / 1000;
    
    // Check memory every 30 seconds during operation
    if (current_time - last_memory_check > MEMORY_CHECK_INTERVAL) {
        size_t free_heap = esp_get_free_heap_size();
        size_t min_heap = esp_get_minimum_free_heap_size();
        
        LOG_I(TAG, "💾 HEAP STATUS:");
        LOG_I(TAG, "  Current free: %zu bytes", free_heap);
        LOG_I(TAG, "  Minimum free: %zu bytes", min_heap);
        LOG_I(TAG, "  Memory warnings: %lu", memory_warning_count);
        
        if (free_heap < CRITICAL_HEAP_THRESHOLD) {
            LOG_E(TAG, "🚨 CRITICAL HEAP EXHAUSTION DETECTED");
            LOG_E(TAG, "  Free heap: %zu bytes (critical threshold: %d)", free_heap, CRITICAL_HEAP_THRESHOLD);
            LOG_E(TAG, "  Initiating emergency cleanup and restart...");
            
            memory_critical_mode = true;
            cleanup_memory();
            
            // If still critical after cleanup, restart
            if (esp_get_free_heap_size() < CRITICAL_HEAP_THRESHOLD) {
                LOG_E(TAG, "💀 MEMORY STILL CRITICAL AFTER CLEANUP - RESTARTING");
                vTaskDelay(pdMS_TO_TICKS(1000)); // Give time for log output
                esp_restart();
            }
        } else if (free_heap < MIN_HEAP_THRESHOLD) {
            LOG_W(TAG, "🚨 LOW HEAP WARNING - System may become unstable");
            LOG_W(TAG, "  Free heap: %zu bytes (threshold: %d)", free_heap, MIN_HEAP_THRESHOLD);
            LOG_W(TAG, "  Performing preventive memory cleanup");
            
            memory_warning_count++;
            cleanup_memory();
            
            if (memory_warning_count > 5) {
                LOG_W(TAG, "⚠️ Multiple memory warnings detected, enabling critical mode");
                memory_critical_mode = true;
            }
        } else {
            // Reset warning count if memory is healthy
            if (memory_warning_count > 0 && free_heap > MIN_HEAP_THRESHOLD * 1.5) {
                LOG_I(TAG, "✅ Memory health restored, resetting warning count");
                memory_warning_count = 0;
                memory_critical_mode = false;
            }
        }
        
        last_memory_check = current_time;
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

static void cycle_to_next_pid(bool forward) {
    LOG_I(TAG, "🔄 CYCLING TO %s PID", forward ? "NEXT" : "PREVIOUS");
    
    // Check if we have any PIDs configured
    uint8_t display_count = config_get_display_list_count();
    if (display_count == 0) {
        LOG_W(TAG, "⚠️ No PIDs configured in display list");
        return;
    }
    
    // Cycle to next/previous PID
    esp_err_t ret = config_cycle_active_pid(forward);
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to cycle PID: %s", esp_err_to_name(ret));
        return;
    }
    
    // Get the new active PID info
    uint8_t active_index = config_get_active_pid_index();
    pid_display_config_t display_list[MAX_PID_LIST_SIZE];
    uint8_t list_count = config_get_display_list_snapshot(display_list, MAX_PID_LIST_SIZE);
    if (active_index >= list_count) {
        LOG_E(TAG, "❌ Active index %d outside display list (%d entries)", active_index, list_count);
        return;
    }

    const pid_display_config_t *display_config = &display_list[active_index];
    pid_info_t *pid_info = obd2_get_pid_info(display_config->pid_table_index);
    
    if (!pid_info) {
        LOG_E(TAG, "❌ Failed to get PID info for index %d", display_config->pid_table_index);
        return;
    }
    
    LOG_I(TAG, "📊 Switched to PID: %s (%s)", pid_info->name, pid_info->request_pid);
    LOG_I(TAG, "   Display type: %s", 
             display_config->display_type == PID_DISPLAY_GAUGE ? "GAUGE" :
             display_config->display_type == PID_DISPLAY_NUMERIC ? "NUMERIC" : "BAR");
    
    // From now on only values of the new PID reach the screen; a response
    // still in flight for the previous PID is dropped on purpose.
    s_active_pid_table_index = display_config->pid_table_index;

    // Transition to appropriate screen type
    show_pid_display_screen(display_config->display_type);

    // Request the new PID immediately
    if (elm327_is_connected()) {
        LOG_I(TAG, "📤 Requesting new PID: %s", pid_info->request_pid);
        obd2_request_pid(display_config->pid_table_index);
    }
}

void touch_lcd_cb(lv_indev_t *indev, lv_indev_data_t *data) {
    uint16_t x[1] = {0};
    uint16_t y[1] = {0};
    uint8_t count = 0;

    esp_lcd_touch_read_data((esp_lcd_touch_handle_t)lv_indev_get_user_data(indev));
    bool pressed = esp_lcd_touch_get_coordinates((esp_lcd_touch_handle_t)lv_indev_get_user_data(indev), x, y, NULL, &count, 1);

    uint32_t now = esp_timer_get_time() / 1000;

    if (pressed && count > 0) {
        data->point.x = x[0];
        data->point.y = y[0];
        data->state = LV_INDEV_STATE_PRESSED;
        
        // Handle press start
        if (!touch_state.is_pressed) {
            // Start of new press
            touch_state.is_pressed = true;
            touch_state.press_start_time = now;
            touch_state.press_start_x = x[0];
            touch_state.press_start_y = y[0];
            touch_state.last_x = x[0];
            touch_state.last_y = y[0];
            touch_state.long_press_triggered = false;
            touch_state.config_operation_pending = false;
            touch_state.demo_mode_pending = false;
            touch_state.swipe_detected = false;

            LOG_I(TAG, "👆 TOUCH START at (%d, %d)", x[0], y[0]);
        } else {
            // Update current position
            touch_state.last_x = x[0];
            touch_state.last_y = y[0];
            
            uint32_t press_duration = now - touch_state.press_start_time;
            
            // Check for swipe gesture (only if not already detected and not a long press)
            if (!touch_state.swipe_detected && press_duration < SWIPE_MAX_DURATION_MS) {
                int16_t delta_y = y[0] - touch_state.press_start_y;
                int16_t delta_x = abs(x[0] - touch_state.press_start_x);
                
                // Detect vertical swipe: significant Y movement, minimal X movement
                if (abs(delta_y) > SWIPE_THRESHOLD_VERTICAL && delta_x < SWIPE_THRESHOLD_HORIZONTAL) {
                    touch_state.swipe_detected = true;
                    
                    bool swipe_down = (delta_y > 0);
                    LOG_I(TAG, "👆 SWIPE DETECTED: %s (ΔY=%d, ΔX=%d)", 
                             swipe_down ? "DOWN" : "UP", delta_y, delta_x);
                    
                    // Swipe down = next PID, swipe up = previous PID
                    cycle_to_next_pid(swipe_down);
                }
            }
            
            // Check for long press (only if no swipe detected)
            if (!touch_state.swipe_detected && !touch_state.long_press_triggered) {
                // 5 seconds = demo mode toggle
                if (press_duration >= DEMO_MODE_LONG_PRESS_MS) {
                    touch_state.long_press_triggered = true;
                    touch_state.demo_mode_pending = true;
                    touch_state.config_operation_pending = false; // Override config operation

                    LOG_I(TAG, "🎬 DEMO MODE LONG PRESS DETECTED!");
                    LOG_I(TAG, "   Duration: %lu ms", press_duration);
                    LOG_I(TAG, "   Will toggle demo mode on release");

                    // Show visual feedback
                    if (demo_mode_is_active()) {
                        lvgl_ui_update_pid("Long Press", "Stop Demo", "", 0.0f, 100.0f, 1.0f, 1.0f);
                    } else {
                        lvgl_ui_update_pid("Long Press", "Start Demo", "", 0.0f, 100.0f, 1.0f, 1.0f);
                    }
                }
                // 3 seconds = WiFi config toggle
                else if (press_duration >= LONG_PRESS_THRESHOLD_MS && !touch_state.config_operation_pending) {
                    touch_state.config_operation_pending = true;

                    LOG_I(TAG, "🔥 WIFI CONFIG LONG PRESS DETECTED!");
                    LOG_I(TAG, "   Duration: %lu ms", press_duration);
                    LOG_I(TAG, "   Continue holding for demo mode (5s)");

                    // Show visual feedback
                    lvgl_ui_update_pid("Long Press", "WiFi Config", "", 0.0f, 100.0f, 1.0f, 1.0f);
                }
            }
        }
        
        // Screen wake-up logic
        if (screen_off_time <= -9999) {
            LOG_I(TAG, "   💡 Waking up screen");
            screen_off_time = SCREEN_OFF_TIMEOUT;
            gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_ON_LEVEL);
        } else {
            screen_off_time = SCREEN_OFF_TIMEOUT;
        }
        
        touch_state.last_touch_time = now;
        
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
        
        // Handle touch release
        if (touch_state.is_pressed) {
            uint32_t press_duration = now - touch_state.press_start_time;
            
            LOG_I(TAG, "👆 TOUCH RELEASE");
            LOG_I(TAG, "   Total press duration: %lu ms", press_duration);
            LOG_I(TAG, "   Swipe detected: %s", touch_state.swipe_detected ? "YES" : "NO");
            LOG_I(TAG, "   Long press triggered: %s", touch_state.long_press_triggered ? "YES" : "NO");
            
            if (touch_state.demo_mode_pending) {
                // Toggle demo mode
                LOG_I(TAG, "🎬 Toggling demo mode...");
                if (demo_mode_is_active()) {
                    demo_mode_stop();
                } else {
                    if (elm327_is_connected()) {
                        demo_mode_start();
                    } else {
                        LOG_W(TAG, "⚠️ Cannot start demo mode - ELM327 not connected");
                    }
                }
            } else if (touch_state.config_operation_pending) {
                // Perform config operation
                LOG_I(TAG, "⚙️ Executing config operation...");
                handle_long_press_config_operation();
            } else if (!touch_state.swipe_detected && press_duration > 1000) {
                // Regular long press but not config operation (and not a swipe)
                LOG_I(TAG, "🔄 Regular long press - toggling debug view");
                debug_info.show_debug = !debug_info.show_debug;
            }
            
            // Reset touch state
            touch_state.is_pressed = false;
            touch_state.long_press_triggered = false;
            touch_state.config_operation_pending = false;
            touch_state.demo_mode_pending = false;
            touch_state.swipe_detected = false;
        }
    }
}

void lvgl_tick(void *arg) {
    lv_tick_inc(LVGL_TICK_RATE_MS);
}

lv_display_t *init_display()
{
    LOG_I(TAG, "🖥️ INITIALIZING DISPLAY");

    LOG_I(TAG, "📚 Initialize LVGL library");
    lv_init();

    // Create display object
    lv_display_t *disp = lv_display_create(LCD_H_RES, LCD_V_RES);
    LOG_I(TAG, "✅ LVGL display object created (%dx%d)", LCD_H_RES, LCD_V_RES);

    LOG_I(TAG, "💡 Configure LCD backlight");
    gpio_config_t bk_gpio_config = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << PIN_NUM_BK_LIGHT};
    ESP_ERROR_CHECK(gpio_config(&bk_gpio_config));
    LOG_I(TAG, "✅ Backlight GPIO configured (pin %d)", PIN_NUM_BK_LIGHT);

#ifdef USE_GC9A01
    LOG_I(TAG, "🚌 Initialize SPI bus for GC9A01");
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * 80 * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));
    LOG_I(TAG, "✅ SPI bus initialized");

    LOG_I(TAG, "📡 Install panel IO for GC9A01");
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
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };

    LOG_I(TAG, "🖥️ Install GC9A01 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(io_handle, &panel_config, &panel_handle));
#else
    LOG_I(TAG, "🚌 Initialize QSPI bus for ST77916");
    const spi_bus_config_t buscfg_qspi = ST77916_PANEL_BUS_QSPI_CONFIG(TFT_SCK,
                                                                       TFT_SDA0,
                                                                       TFT_SDA1,
                                                                       TFT_SDA2,
                                                                       TFT_SDA3,
                                                                       LCD_H_RES * 80 * sizeof(uint16_t));
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg_qspi, SPI_DMA_CH_AUTO));
    LOG_I(TAG, "✅ QSPI bus initialized");

    LOG_I(TAG, "📡 Install panel IO for ST77916");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    const esp_lcd_panel_io_spi_config_t io_config_qspi = ST77916_PANEL_IO_QSPI_CONFIG(TFT_CS, lcd_notify_flush_ready, disp);
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config_qspi, &io_handle));

    LOG_I(TAG, "🖥️ Install ST77916 panel driver");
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

    LOG_I(TAG, "🔄 Initializing LCD panel");
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));

#ifdef USE_GC9A01
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, true, false));
#endif

    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
    LOG_I(TAG, "✅ LCD panel initialized and turned on");

    LOG_I(TAG, "👆 Initialize touch controller");
    esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_CST816S_CONFIG();

    LOG_I(TAG, "🚌 Initialize I2C master bus for touch");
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

    LOG_I(TAG, "👆 Initialize touch controller CST816S");
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst816s(tp_io_handle, &tp_cfg, &tp));

    LOG_I(TAG, "🎨 Configure LVGL buffers");

    // Check available memory first
    LOG_I(TAG, "📊 Available memory: %ld bytes, largest block: %d bytes", 
            esp_get_free_heap_size(), 
            heap_caps_get_largest_free_block(MALLOC_CAP_DMA));

    // Use conservative buffer size
    size_t draw_buffer_sz = 0;

    void *buf1 = NULL;
    void *buf2 = NULL;
    int lines_multiply = 3;
    #ifdef CONFIG_IDF_TARGET_ESP32S3
        lines_multiply = LCD_V_RES / 20;
    #endif

    do {
        size_t total_lines = lines_multiply * 1;
        draw_buffer_sz =  LCD_H_RES * total_lines * sizeof(lv_color_t);
        LOG_I(TAG, "🎨 Trying to allocate %zu bytes per buffer", draw_buffer_sz);

        #ifdef CONFIG_IDF_TARGET_ESP32S3
        buf1 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_SPIRAM);
        buf2 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_SPIRAM);
        #endif
        if (!buf1 || !buf2) {
            LOG_W(TAG, "⚠️ PSRAM allocation failed, trying internal memory");
            if (buf1) { heap_caps_free(buf1); buf1 = NULL; }
            if (buf2) { heap_caps_free(buf2); buf2 = NULL; }
        
            buf1 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA);
            buf2 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA);
            if (!buf1 || !buf2) {
                LOG_W(TAG, "⚠️ DMA allocation failed, trying internal memory");
                if (buf1) { heap_caps_free(buf1); buf1 = NULL; }
                if (buf2) { heap_caps_free(buf2); buf2 = NULL; }
                
                // Fallback to internal memory
                buf1 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_INTERNAL);
                buf2 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_INTERNAL);
                if (!buf1 || !buf2) {
                    LOG_W(TAG, "⚠️ INTERNAL allocation failed, lowering buffer");
                    if (buf1) { heap_caps_free(buf1); buf1 = NULL; }
                    if (buf2) { heap_caps_free(buf2); buf2 = NULL; }
                    lines_multiply--;
                }
            }
        }
    }while ((!buf1 || !buf2) && lines_multiply > 0);

    // Setup buffers
    lv_display_set_buffers(disp, buf1, buf2, draw_buffer_sz / sizeof(lv_color_t), LV_DISPLAY_RENDER_MODE_PARTIAL);

    lv_display_set_flush_cb(disp, lvgl_flush_cb);
    lv_display_set_user_data(disp, panel_handle);

    // Configure display properties
    lv_obj_t *scr = lv_disp_get_scr_act(disp);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touch_lcd_cb);
    lv_indev_set_user_data(indev, tp);
    LOG_I(TAG, "✅ Touch input device configured");

    LOG_I(TAG, "💡 Turn on LCD backlight");
    gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_ON_LEVEL);

    LOG_I(TAG, "🎉 Display initialization complete");
    return disp;
}

void screen_off_timer(void *arg) {
    screen_off_time--;
    if (screen_off_time <= 0 && screen_off_time > -9999) {
        LOG_I(TAG, "💤 SCREEN OFF TIMER TRIGGERED");
        LOG_I(TAG, "   Turning off backlight after %d seconds", SCREEN_OFF_TIMEOUT);
        gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_OFF_LEVEL);
        screen_off_time = -9999;
    }
}

static void init_configuration_system(void) {
    LOG_I(TAG, "🔧 INITIALIZING CONFIGURATION SYSTEM");
    
    // Initialize configuration system
    esp_err_t ret = config_init();
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to initialize configuration system: %s", esp_err_to_name(ret));
        LOG_E(TAG, "   System will continue with discovery mode");
        return;
    }
    
    // Load existing configuration
    ret = config_load();
    if (ret == ESP_ERR_NOT_FOUND) {
        LOG_I(TAG, "📄 No existing configuration found, using discovery mode");
    } else if (ret != ESP_OK) {
        LOG_W(TAG, "⚠️ Failed to load configuration: %s", esp_err_to_name(ret));
        LOG_W(TAG, "   Using discovery mode");
    } else {
        LOG_I(TAG, "✅ Configuration loaded successfully");
        
        // Check if we have a valid device configuration
        if (config_is_device_valid()) {
            const device_config_t* device_config = config_get_device();
            LOG_I(TAG, "🎯 SAVED DEVICE CONFIGURATION FOUND:");
            LOG_I(TAG, "   Device: %s (%s)", device_config->device_name, device_config->device_address);
            LOG_I(TAG, "   Service: %s", device_config->service_uuid);
            LOG_I(TAG, "   Write: %s", device_config->write_char_uuid);
            LOG_I(TAG, "   Response: %s (%s)", device_config->response_char_uuid,
                     config_response_method_to_string(device_config->response_method));
            LOG_I(TAG, "   📡 BLE will connect directly to this device");
            LOG_I(TAG, "   💡 Long press (3s) to clear config if connection fails");
        } else {
            LOG_I(TAG, "📄 No valid device configuration stored");
            LOG_I(TAG, "   💡 System will scan for ELM327 devices");
            LOG_I(TAG, "   💡 Connect to device, then long press (3s) to save config");
        }
    }
    
    LOG_I(TAG, "✅ Configuration system ready");
    LOG_I(TAG, "   🖱️ TOUCH CONTROLS:");
    LOG_I(TAG, "   - Long press (3s): Save current device OR clear config");

    // Initialize logger (uses same SPIFFS partition as config)
    ret = logger_init();
    if (ret != ESP_OK) {
        LOG_W(TAG, "⚠️ Failed to initialize logger: %s", esp_err_to_name(ret));
    } else {
        LOG_I(TAG, "📝 Logger initialized");
    }
}

// =============================================================================
// DEMO MODE FUNCTIONS
// =============================================================================

static void demo_mode_start(void) {
    LOG_I(TAG, "🎬 DEMO MODE STARTING");

    // Initialize demo mode state
    g_demo_mode.state = DEMO_MODE_ACTIVE;
    g_demo_mode.current_pid_index = 0;
    g_demo_mode.request_count = 0;
    g_demo_mode.response_count = 0;
    g_demo_mode.last_request_time = 0;
    g_demo_mode.waiting_for_response = false;

    size_t total_pids = obd2_get_pid_count();
    LOG_I(TAG, "   Total PIDs to test: %zu", total_pids);
    LOG_I(TAG, "   Requests per PID: %d", DEMO_REQUESTS_PER_PID);

    // Show demo screen
    show_demo_screen();

    // Update initial display
    pid_info_t *pid_info = obd2_get_pid_info(0);
    if (pid_info) {
        update_demo_screen(pid_info->name, "---", pid_info->unit,
                          0, total_pids, 0);
    }
}

static void demo_mode_stop(void) {
    LOG_I(TAG, "🛑 DEMO MODE STOPPING");
    LOG_I(TAG, "   PIDs tested: %zu/%zu", g_demo_mode.current_pid_index, obd2_get_pid_count());

    g_demo_mode.state = DEMO_MODE_DISABLED;
    g_demo_mode.waiting_for_response = false;

    // Return to connection screen or previous state
    if (elm327_is_connected()) {
        // If still connected, show PID screen
        pid_display_config_t display_list[MAX_PID_LIST_SIZE];
        uint8_t display_count = config_get_display_list_snapshot(display_list, MAX_PID_LIST_SIZE);
        if (display_count > 0) {
            pid_display_type_t display_type = PID_DISPLAY_NUMERIC;
            uint8_t active_index = config_get_active_pid_index();
            if (active_index < display_count) {
                display_type = display_list[active_index].display_type;
            }
            show_pid_display_screen(display_type);
        } else {
            transition_to_screen(SCREEN_CONNECTION_INFO);
        }
    } else {
        transition_to_screen(SCREEN_CONNECTION_INFO);
    }
}

static bool demo_mode_is_active(void) {
    return g_demo_mode.state == DEMO_MODE_ACTIVE;
}

static void demo_mode_tick(void) {
    if (g_demo_mode.state != DEMO_MODE_ACTIVE) {
        return;
    }

    uint32_t current_time = esp_timer_get_time() / 1000;
    size_t total_pids = obd2_get_pid_count();

    // Check if demo is complete
    if (g_demo_mode.current_pid_index >= total_pids) {
        LOG_I(TAG, "🏁 DEMO MODE COMPLETE - All PIDs tested!");
        demo_mode_stop();
        return;
    }

    // Check for response timeout
    if (g_demo_mode.waiting_for_response) {
        uint32_t wait_time = current_time - g_demo_mode.last_request_time;
        if (wait_time >= DEMO_RESPONSE_TIMEOUT_MS) {
            LOG_W(TAG, "⏱️ Demo mode timeout for PID %zu (request %d)",
                     g_demo_mode.current_pid_index, g_demo_mode.request_count);
            g_demo_mode.response_count++;
            g_demo_mode.waiting_for_response = false;

            // Update screen to show timeout
            pid_info_t *pid_info = obd2_get_pid_info(g_demo_mode.current_pid_index);
            update_demo_screen(pid_info ? pid_info->name : "Unknown",
                              "TIMEOUT",
                              pid_info ? pid_info->unit : "",
                              g_demo_mode.current_pid_index, total_pids,
                              g_demo_mode.response_count);
        }
        return; // Still waiting
    }

    // Check if we have enough responses for current PID
    if (g_demo_mode.response_count >= DEMO_REQUESTS_PER_PID) {
        // Move to next PID
        g_demo_mode.current_pid_index++;
        g_demo_mode.request_count = 0;
        g_demo_mode.response_count = 0;

        LOG_I(TAG, "➡️ Demo mode advancing to PID %zu/%zu",
                 g_demo_mode.current_pid_index + 1, total_pids);

        // Small delay between PIDs
        vTaskDelay(pdMS_TO_TICKS(500));
        return;
    }

    // Check if we need to send another request
    if (g_demo_mode.request_count < DEMO_REQUESTS_PER_PID) {
        // Ensure minimum time between requests
        uint32_t time_since_last = current_time - g_demo_mode.last_request_time;
        if (g_demo_mode.request_count > 0 && time_since_last < DEMO_INTER_REQUEST_MS) {
            return; // Wait more time
        }

        // Send request
        pid_info_t *pid_info = obd2_get_pid_info(g_demo_mode.current_pid_index);
        if (pid_info) {
            LOG_I(TAG, "📤 Demo sending request %d/3 for PID %zu: %s (%s)",
                     g_demo_mode.request_count + 1,
                     g_demo_mode.current_pid_index,
                     pid_info->request_pid,
                     pid_info->name);

            // Update screen before request
            update_demo_screen(pid_info->name, "...", pid_info->unit,
                              g_demo_mode.current_pid_index, total_pids,
                              g_demo_mode.request_count + 1);

            esp_err_t ret = obd2_request_pid(g_demo_mode.current_pid_index);
            if (ret == ESP_OK) {
                g_demo_mode.request_count++;
                g_demo_mode.waiting_for_response = true;
                g_demo_mode.last_request_time = current_time;
            } else {
                LOG_E(TAG, "❌ Demo mode failed to send request: %s", esp_err_to_name(ret));
                // Count as failed response
                g_demo_mode.response_count++;
                update_demo_screen(pid_info->name, "ERROR", pid_info->unit,
                                  g_demo_mode.current_pid_index, total_pids,
                                  g_demo_mode.response_count);
            }
        } else {
            // Invalid PID, skip it
            LOG_W(TAG, "⚠️ Demo mode: Invalid PID at index %zu, skipping",
                     g_demo_mode.current_pid_index);
            g_demo_mode.current_pid_index++;
        }
    }
}

static void demo_mode_on_response(size_t pid_index, const char* value) {
    if (g_demo_mode.state != DEMO_MODE_ACTIVE) {
        return;
    }

    // Check if this response matches our current PID
    if (pid_index == g_demo_mode.current_pid_index) {
        g_demo_mode.response_count++;
        g_demo_mode.waiting_for_response = false;

        size_t total_pids = obd2_get_pid_count();
        pid_info_t *pid_info = obd2_get_pid_info(pid_index);

        LOG_I(TAG, "📥 Demo received response %d/3 for PID %zu: %s",
                 g_demo_mode.response_count, pid_index, value ? value : "null");

        // Update screen with received value
        update_demo_screen(pid_info ? pid_info->name : "Unknown",
                          value ? value : "NO DATA",
                          pid_info ? pid_info->unit : "",
                          g_demo_mode.current_pid_index, total_pids,
                          g_demo_mode.response_count);
    } else if (pid_index == SIZE_MAX) {
        LOG_W(TAG, "⚠️ Demo mode: Error response while expecting PID %zu: %s",
                 g_demo_mode.current_pid_index, value ? value : "null");
    } else {
        // Normal for blocks: every custom PID sharing the response code gets
        // its own callback, so this is noise rather than a warning
        LOG_D(TAG, "Demo mode: Received response for PID %zu but expected %zu",
                 pid_index, g_demo_mode.current_pid_index);
    }
}

static void handle_long_press_config_operation(void) {
    LOG_I(TAG, "📶 HANDLING LONG PRESS - SAFER BLE→WiFi TOGGLE");
    
    if (wifi_ap_active) {
        LOG_I(TAG, "⚠️ WiFi AP already active, stopping and restoring BLE");
        stop_wifi_ap();
        return;
    }
    else
    {
        // Step 1: Stop BLE operations (but keep stack running)
        LOG_I(TAG, "⏸️ Stopping BLE operations for WiFi...");
        pause_ble_operations_for_wifi();
        // Step 2: Start WiFi AP (should have more memory available now)
        LOG_I(TAG, "📶 Starting WiFi AP...");
        start_wifi_ap_with_random_credentials();
    }
    
    if (wifi_ap_active) {
        show_wlan_qr_screen();
    } else {
        LOG_E(TAG, "❌ WiFi AP failed to start, restoring BLE");
        resume_ble_operations_after_wifi();
    }
}


void update_connection_status(const char *name,connection_status_t status) {
    if (current_connection_status != status) {
        LOG_I(TAG, "🔄 CONNECTION STATUS CHANGE: %d -> %d", current_connection_status, status);
        current_connection_status = status;
        
        // Handle different status updates via UI commands
        switch (status) {
            case STATUS_SCANNING:
                send_ui_connection_update(STATUS_SCANNING, NULL, "Szukanie...");
                break;
                
            case STATUS_CONNECTING:
                send_ui_connection_update(STATUS_CONNECTING, name, "Łączenie...");
                break;
                
            case STATUS_TESTING:
                send_ui_connection_update(STATUS_TESTING, name, "Testing ELM327...");
                break;
                
            case STATUS_CONNECTED:
                LOG_I(TAG, "✅ Status: CONNECTED");
                send_ui_connection_update(STATUS_CONNECTED, name, "Połączono!...");

                // Get the configured display type for the active PID
                pid_display_type_t display_type = PID_DISPLAY_GAUGE;  // Default fallback

                pid_display_config_t display_list[MAX_PID_LIST_SIZE];
                uint8_t display_count = config_get_display_list_snapshot(display_list, MAX_PID_LIST_SIZE);
                if (display_count > 0) {
                    uint8_t active_index = config_get_active_pid_index();

                    if (active_index < display_count) {
                        display_type = display_list[active_index].display_type;
                        LOG_I(TAG, "Using configured display type: %s",
                                 display_type == PID_DISPLAY_GAUGE ? "GAUGE" :
                                 display_type == PID_DISPLAY_NUMERIC ? "NUMERIC" : "BAR");
                    }
                }

                // Send command to switch to configured screen type
                ui_command_t cmd = {0};
                cmd.cmd_type = UI_CMD_SHOW_PID_SCREEN;
                cmd.data.pid_screen.mode = display_type;
                send_ui_command(&cmd);
                break;
                
            case STATUS_ERROR:
                LOG_I(TAG, "❌ Status: ERROR");
                ui_command_t error_cmd = {0};
                error_cmd.cmd_type = UI_CMD_SHOW_NO_DEVICE_SCREEN;
                error_cmd.data.no_device.reason = NO_DEVICE_REASON_NO_OBD;
                strncpy(error_cmd.data.no_device.message, "Connection failed. Touch to retry.",
                       sizeof(error_cmd.data.no_device.message) - 1);
                send_ui_command(&error_cmd);
                break;
                
            case STATUS_RECONNECTING:
                LOG_I(TAG, "🔄 Status: RECONNECTING");
                // Don't change screen - just log and keep current screen
                // Optionally show a subtle indicator
                send_ui_connection_update(STATUS_RECONNECTING, name, "Reconnecting...");
                break;
        }
    }
}

void obd2_task(void *arg) {
    int connection_check_count = 0;
    int successful_requests = 0;
    int failed_requests = 0;
    uint32_t task_start_time = esp_timer_get_time() / 1000;
    uint32_t last_cleanup_time = 0;
    
    // Get PID count from OBD2 module (for logging)
    size_t total_pids = obd2_get_pid_count();
    
    LOG_I(TAG, "🚗 OBD2 TASK STARTED");
    LOG_I(TAG, "   Total available PIDs: %zu", total_pids);
    LOG_I(TAG, "   Task start time: %lu ms", task_start_time);
    LOG_I(TAG, "   Memory critical mode: %s", memory_critical_mode ? "YES" : "NO");
    
    while (true) {
        uint32_t current_time = esp_timer_get_time() / 1000;
        uint32_t task_runtime = current_time - task_start_time;
        
        // Periodic heap cleanup
        if (current_time - last_cleanup_time > 60000) {
            LOG_I(TAG, "🧹 Periodic heap cleanup");
            heap_caps_check_integrity_all(true);
            last_cleanup_time = current_time;
        }

        // Check WiFi mode FIRST before any BLE operations
        if (wifi_mode_active) {
            if (connection_check_count % 10 == 1) {  // Log every ~20 seconds
                LOG_I(TAG, "⏸️ PAUSED FOR WIFI CONFIG MODE");
                LOG_I(TAG, "   BLE connection maintained, PID requests paused");
            }
            s_active_pid_table_index = SIZE_MAX;
            connection_check_count++;
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        // Check demo mode - handles its own PID requests
        if (demo_mode_is_active()) {
            s_active_pid_table_index = SIZE_MAX;
            demo_mode_tick();
            vTaskDelay(pdMS_TO_TICKS(100)); // Fast tick for responsive demo
            continue;
        }

        if (!elm327_is_connected()) {
            s_active_pid_table_index = SIZE_MAX;
            connection_check_count++;

            if (connection_check_count % 10 == 1) {  // Every 20 seconds
                LOG_W(TAG, "⚠️ ELM327 NOT CONNECTED");
                LOG_W(TAG, "   Connection checks: %d", connection_check_count);
                LOG_W(TAG, "   Task runtime: %lu.%03lu s", task_runtime / 1000, task_runtime % 1000);
                LOG_W(TAG, "   Waiting for ELM327 connection...");
            }

            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        
        // Reset connection check counter when connected
        if (connection_check_count > 0) {
            LOG_I(TAG, "✅ ELM327 CONNECTION ESTABLISHED");
            LOG_I(TAG, "   Previous disconnected time: %d s", (connection_check_count * 2));
            LOG_I(TAG, "   Task runtime: %lu.%03lu s", task_runtime / 1000, task_runtime % 1000);
            LOG_I(TAG, "   Starting PID request sequence");
            
            connection_check_count = 0;
            
            // Wait a bit more to ensure ELM327 is fully initialized
            LOG_I(TAG, "⏳ Waiting 2 seconds for ELM327 initialization");
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        
        // Take a snapshot of the display list - the HTTP task can rewrite the
        // live list at any point while this task is working through it
        pid_display_config_t display_list[MAX_PID_LIST_SIZE];
        uint8_t display_count = config_get_display_list_snapshot(display_list, MAX_PID_LIST_SIZE);

        if (display_count == 0) {
            s_active_pid_table_index = SIZE_MAX;
            // No PIDs configured - wait and log periodically
            if (successful_requests + failed_requests == 0 || (successful_requests + failed_requests) % 10 == 0) {
                LOG_W(TAG, "⚠️ NO PIDS CONFIGURED");
                LOG_W(TAG, "   Please configure PIDs via web interface");
                LOG_W(TAG, "   Waiting for configuration...");
            }
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        
        // Get current active PID from configuration
        uint8_t active_index = config_get_active_pid_index();
        
        // Ensure active index is valid
        if (active_index >= display_count) {
            LOG_W(TAG, "⚠️ Active PID index %d out of range, resetting to 0", active_index);
            config_set_active_pid_index(0);
            active_index = 0;
        }
        
        const pid_display_config_t *current_display = &display_list[active_index];
        size_t pid_table_index = current_display->pid_table_index;
        
        // Get PID info
        pid_info_t *pid_info = obd2_get_pid_info(pid_table_index);
        if (!pid_info) {
            LOG_E(TAG, "❌ Invalid PID table index: %zu", pid_table_index);
            vTaskDelay(pdMS_TO_TICKS(3000));
            continue;
        }
        
        const char *current_pid_request = pid_info->request_pid;
        const char *current_pid_name = pid_info->name;
        
        LOG_I(TAG, "📤 SENDING PID REQUEST");

        // Safety check - double verify WiFi mode isn't active
        if (wifi_mode_active) {
            s_active_pid_table_index = SIZE_MAX;
            LOG_W(TAG, "⚠️ WiFi mode activated during PID send - skipping");
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        LOG_I(TAG, "   Request #%d", successful_requests + failed_requests + 1);
        LOG_I(TAG, "   PID: %s (%s)", current_pid_request, current_pid_name);
        LOG_I(TAG, "   Display index: %d/%d", active_index, display_count - 1);
        LOG_I(TAG, "   PID table index: %zu/%zu", pid_table_index, total_pids - 1);
        LOG_I(TAG, "   Display type: %s", 
                 current_display->display_type == PID_DISPLAY_GAUGE ? "GAUGE" :
                 current_display->display_type == PID_DISPLAY_NUMERIC ? "NUMERIC" : "BAR");
        LOG_I(TAG, "   Success rate: %d/%d (%.1f%%)", 
                 successful_requests, 
                 successful_requests + failed_requests,
                 (successful_requests + failed_requests > 0) ? 
                 (100.0 * successful_requests / (successful_requests + failed_requests)) : 0.0);
        
        // Low-memory cleanup, once per request (moved here from
        // obd2_response_cb: it yields with vTaskDelay, which must not run in
        // the NimBLE context)
        if (memory_critical_mode || esp_get_free_heap_size() < MIN_HEAP_THRESHOLD) {
            cleanup_memory();
        }

        // A swipe may have changed the active PID since the snapshot above;
        // do not send (and mark active) the stale one - the swipe handler has
        // already requested the new PID
        if (config_get_active_pid_index() != active_index) {
            continue;
        }

        // Mark the PID as active before the request, so its response (which
        // arrives in the NimBLE context) is shown on screen
        s_active_pid_table_index = pid_table_index;

        // Send PID request
        esp_err_t ret = obd2_request_pid(pid_table_index);
        if (ret != ESP_OK) {
            failed_requests++;
            LOG_E(TAG, "❌ PID REQUEST FAILED");
            LOG_E(TAG, "   PID: %s (%s)", current_pid_request, current_pid_name);
            LOG_E(TAG, "   Error: %s", esp_err_to_name(ret));
            LOG_E(TAG, "   Total failures: %d", failed_requests);
        } else {
            successful_requests++;
            LOG_I(TAG, "✅ PID REQUEST SENT");
            LOG_I(TAG, "   PID: %s (%s)", current_pid_request, current_pid_name);
            LOG_I(TAG, "   Total successful: %d", successful_requests);
        }
        
        // NOTE: PID cycling is now done via touch swipes (cycle_to_next_pid)
        // We stay on the same PID until user swipes to change it
        
        // Wait before next request (use configured interval or default)
        uint32_t wait_ms = current_display->update_interval_ms > 0 ? 
                           current_display->update_interval_ms : 3000;
        LOG_I(TAG, "⏳ Waiting %lu ms before next request", wait_ms);
        vTaskDelay(pdMS_TO_TICKS(wait_ms));
    }
}

void obd2_response_cb(size_t pid_index, const char *pid, const char *value) {
    #if MAIN_VERBOSE_LOGS == 2
    LOG_I(TAG, "📊 OBD2 Response: %s = %s", pid ? pid : "Unknown", value ? value : "No data");
    #endif

    // Forward to demo mode if active
    if (demo_mode_is_active()) {
        // Log PID data even in demo mode
        if (logger_is_enabled() && pid && value) {
            logger_log_pid(pid, value, logger_get_pending_raw());
        }
        demo_mode_on_response(pid_index, value);
        return; // Demo mode handles its own display
    }

    // Log every value, including the ones not shown on screen. Only the first
    // row of a response carries the raw ELM327 text (logger_log_pid() consumes it).
    if (pid && value && logger_is_enabled()) {
        logger_log_pid(pid, value, logger_get_pending_raw());
    }

    // One response can yield several values (custom PIDs sharing a block),
    // and a response for the previous PID may still arrive after a swipe.
    // Only the active PID and errors (SIZE_MAX) reach the screen and status.
    // Read the volatile once so both comparisons see the same value.
    size_t active_index = s_active_pid_table_index;
    if (pid_index != active_index && pid_index != SIZE_MAX) {
        return;
    }

    // Update debug info
    snprintf(debug_info.current_status, sizeof(debug_info.current_status), "Data: %s", value ? value : "None");
    debug_info.last_status_update = esp_timer_get_time() / 1000;

    if (current_connection_status != STATUS_CONNECTED) {
        update_connection_status("", STATUS_CONNECTED);
    }

    // Update UI via command queue (thread-safe)
    if (pid && value) {
        send_ui_pid_update(pid_index, pid, value);
    }

    // OBD2 parser buffers are cleared by obd2_parse_response() after its match
    // loop; low-memory cleanup runs in obd2_task (it may block).
}

void display_task(void *arg) {
    LOG_I(TAG, "🎨 DISPLAY TASK STARTED");
    
    ui_command_t cmd;
    uint32_t last_lvgl_update = 0;
    
    while (true) {
        uint32_t now = esp_timer_get_time() / 1000;

        // Process UI commands from queue
        while (xQueueReceive(ui_command_queue, &cmd, pdMS_TO_TICKS(1)) == pdPASS) {
            //#if MAIN_VERBOSE_LOGS == 2
            LOG_I(TAG, "🎨 Processing UI command type: %d", cmd.cmd_type);
            //#endif
            if (wifi_mode_active){
                if (cmd.cmd_type != UI_CMD_SHOW_WIFI_AP_SCREEN && 
                    cmd.cmd_type != UI_CMD_SHOW_WEB_QR_SCREEN) {
                    LOG_I(TAG, "🔒 Blocking non-WiFi UI command %d during WiFi mode", cmd.cmd_type);
                    vTaskDelay(pdMS_TO_TICKS(100));
                    continue;
                }
            }
            // Take mutex before any LVGL operation
            if (xSemaphoreTake(ui_mutex, pdMS_TO_TICKS(100)) == pdPASS) {
                switch (cmd.cmd_type) {
                    case UI_CMD_UPDATE_CONNECTION_STATUS:
                        show_connection_info_screen(cmd.data.connection_info.status,
                                                  strlen(cmd.data.connection_info.device_name) > 0 ? cmd.data.connection_info.device_name : NULL,
                                                  strlen(cmd.data.connection_info.details) > 0 ? cmd.data.connection_info.details : NULL);
                        break;
                        
                    case UI_CMD_SHOW_PID_SCREEN:
                        #if MAIN_VERBOSE_LOGS == 2
                        LOG_I(TAG, "🎨 Switching to PID screen, mode: %d", cmd.data.pid_screen.mode);
                        #endif
                        // Small delay to show "Connected!" message
                        vTaskDelay(pdMS_TO_TICKS(500));
                        show_pid_display_screen(cmd.data.pid_screen.mode);
                        break;
                        
                    case UI_CMD_UPDATE_PID_VALUE:
                        #if MAIN_VERBOSE_LOGS == 2 || 1==1
                        LOG_I(TAG, "📊 Updating PID: %s = %s", cmd.data.pid_value.name, cmd.data.pid_value.value);
                        #endif
                        // Update local values
                        strncpy(current_pid_name, cmd.data.pid_value.name, sizeof(current_pid_name) - 1);
                        current_pid_name[sizeof(current_pid_name) - 1] = '\0';
                        strncpy(current_pid_value, cmd.data.pid_value.value, sizeof(current_pid_value) - 1);
                        current_pid_value[sizeof(current_pid_value) - 1] = '\0';

                        // Pass metadata to UI
                        lvgl_ui_update_pid(current_pid_name,
                                          current_pid_value,
                                          cmd.data.pid_value.unit,
                                          cmd.data.pid_value.min_value,
                                          cmd.data.pid_value.max_value,
                                          cmd.data.pid_value.label_scale_factor,
                                          cmd.data.pid_value.needle_scale_factor);
                        break;
                        
                    case UI_CMD_SHOW_NO_DEVICE_SCREEN:
                        show_no_device_screen(cmd.data.no_device.reason, cmd.data.no_device.message);
                        break;
                        
                    case UI_CMD_SHOW_CONNECTION_INFO:
                        // Already handled in UPDATE_CONNECTION_STATUS
                        break;
                    case UI_CMD_SHOW_WIFI_AP_SCREEN:
                        wifi_mode_active = true;
                        
                        show_wifi_qr_screen(wifi_ap_ssid, wifi_ap_password, cmd.data.connection_info.details, stop_wifi_ap);
                        break;
                    case UI_CMD_SHOW_WEB_QR_SCREEN:
                        LOG_I(TAG, "📊 WEB QR screen: %s", cmd.data.web_qr.url);
                        show_web_qr_screen(cmd.data.web_qr.url, stop_wifi_ap);
                        break;
                }
                
                xSemaphoreGive(ui_mutex);
            } else {
                LOG_W(TAG, "⚠️ Failed to take UI mutex for command %d", cmd.cmd_type);
            }
        }
        
        // Handle LVGL timer at regular intervals
        if (now - last_lvgl_update >= 20) {  // Every 5ms minimum
            if (xSemaphoreTake(ui_mutex, pdMS_TO_TICKS(10)) == pdPASS) {
                lv_timer_handler();
                xSemaphoreGive(ui_mutex);
                last_lvgl_update = now;
            }
        }
        
        // Small delay to prevent 100% CPU usage
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void app_main(void) {
    uint32_t app_start_time = esp_timer_get_time() / 1000;
    memory_track_start();
    
    LOG_I(TAG, "🚀 ESP32 OBD2 SCANNER STARTING");
    LOG_I(TAG, "=== SYSTEM INFORMATION ===");
    LOG_I(TAG, "   App start time: %lu ms", app_start_time);
    LOG_I(TAG, "   Free heap: %ld bytes", esp_get_free_heap_size());
    LOG_I(TAG, "   Minimum free heap: %ld bytes", esp_get_minimum_free_heap_size());
    LOG_I(TAG, "   Largest free block: %d bytes", heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT));
    LOG_I(TAG, "==========================");

    // Initialize NVS
    LOG_I(TAG, "💾 Initializing NVS Flash");
    esp_err_t ret = nvs_flash_init();
    memory_track_checkpoint("After NVS");
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        LOG_W(TAG, "   NVS partition was truncated, erasing...");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    LOG_I(TAG, "✅ NVS Flash initialized");

    // Create UI synchronization objects
    LOG_I(TAG, "🔧 Creating UI synchronization objects");
    ui_command_queue = xQueueCreate(UI_QUEUE_SIZE, sizeof(ui_command_t));
    ui_mutex = xSemaphoreCreateMutex();
    if (ui_command_queue == NULL || ui_mutex == NULL) {
        LOG_E(TAG, "❌ FATAL: Failed to create UI synchronization objects");
        while (true) vTaskDelay(portMAX_DELAY);
    }
    LOG_I(TAG, "✅ UI synchronization objects created");

    // CONFIGURATION SYSTEM - Initialize early to load device settings
    init_configuration_system();
    memory_track_checkpoint("After config");
    // Initialize display first for visual feedback
    LOG_I(TAG, "🖥️ Initializing display system");
    lv_display_t *disp = init_display();
    if (!disp) {
        LOG_E(TAG, "❌ FATAL: Failed to initialize display");
        LOG_E(TAG, "   System cannot continue without display");
        while (true) vTaskDelay(portMAX_DELAY);
    }
    LOG_I(TAG, "✅ Display system ready");
    memory_track_checkpoint("After display");
    // Install LVGL tick timer
    LOG_I(TAG, "⏰ Installing LVGL tick timer");
    esp_timer_create_args_t lvgl_timer_args = {
        .callback = lvgl_tick,
        .name = "lvgl_tick",
    };
    esp_timer_handle_t lvgl_timer;
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_timer_args, &lvgl_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_timer, LVGL_TICK_RATE_MS * 1000));
    LOG_I(TAG, "✅ LVGL tick timer running (%d ms period)", LVGL_TICK_RATE_MS);
    memory_track_checkpoint("After lvgl timer");
    // Initialize UI
    LOG_I(TAG, "🎨 Initializing user interface");
    init_screen();
    LOG_I(TAG, "✅ User interface ready");
    memory_track_checkpoint("After LVGL screens");
    // Install screen off timer
    
    LOG_I(TAG, "💤 Installing screen off timer");
    esp_timer_create_args_t screen_timer_args = {
        .callback = screen_off_timer,
        .name = "screen_off",
    };
    esp_timer_handle_t screen_timer;
    ESP_ERROR_CHECK(esp_timer_create(&screen_timer_args, &screen_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(screen_timer, 1000000)); // 1 second
    LOG_I(TAG, "✅ Screen off timer running (%d second timeout)", SCREEN_OFF_TIMEOUT);
    memory_track_checkpoint("After screen off timers");
    // Initialize ELM327 module
    LOG_I(TAG, "🔧 Initializing ELM327 module");
    ESP_ERROR_CHECK(elm327_init());
    LOG_I(TAG, "✅ ELM327 module ready");
    memory_track_checkpoint("After elm init");
    // Initialize OBD2 with response callback
    LOG_I(TAG, "🚗 Initializing OBD2 module");
    ESP_ERROR_CHECK(obd2_init(obd2_response_cb));
    LOG_I(TAG, "✅ OBD2 module ready");
    memory_track_checkpoint("After obd2 init");

    // Initialize BLE (this will start scanning automatically)
    LOG_I(TAG, "📡 Initializing BLE module");
    ESP_ERROR_CHECK(ble_init());
    LOG_I(TAG, "✅ BLE module ready and scanning started");
    memory_track_checkpoint("After ble init");
    // Create display task FIRST (it handles all LVGL operations)
    LOG_I(TAG, "🔧 Creating display task");
    BaseType_t task_result = xTaskCreatePinnedToCore(display_task, "display_task", DISPLAY_TASK_STACK_SIZE, NULL, DISPLAY_TASK_PRIORITY, NULL,1); // Higher priority
    if (task_result != pdPASS) {
        LOG_E(TAG, "❌ Failed to create display task");
        while (true) vTaskDelay(portMAX_DELAY);
    } else {
        LOG_I(TAG, "✅ Display task created successfully");
    }
    memory_track_checkpoint("After display task");
    // Create OBD2 task
    LOG_I(TAG, "🔧 Creating OBD2 task");
    task_result = xTaskCreatePinnedToCore(obd2_task, "obd2_task", 8192, NULL, 5, NULL, 0); // Lower priority
    if (task_result != pdPASS) {
        LOG_E(TAG, "❌ Failed to create OBD2 task %d",task_result);
    } else {
        LOG_I(TAG, "✅ OBD2 task created successfully");
    }
    memory_track_checkpoint("After obd2 task");
    uint32_t init_complete_time = esp_timer_get_time() / 1000;
    uint32_t init_duration = init_complete_time - app_start_time;
    memory_track_detailed("init finished");

    LOG_I(TAG, "🎉 INITIALIZATION COMPLETE");
    LOG_I(TAG, "=== STARTUP SUMMARY ===");
    LOG_I(TAG, "   Initialization time: %lu.%03lu seconds", init_duration / 1000, init_duration % 1000);
    LOG_I(TAG, "   Free heap after init: %ld bytes", esp_get_free_heap_size());
    LOG_I(TAG, "   Configuration system: %s", config_is_device_valid() ? "Device configured" : "Discovery mode");
    LOG_I(TAG, "   🖱️ Touch controls: Long press (3s) for config operations");
    LOG_I(TAG, "   Entering main loop...");
    LOG_I(TAG, "=======================");

    // Main loop - NO LONGER CALLS lv_timer_handler() (display task handles it)
    uint32_t loop_count = 0;
    uint32_t last_heap_check = 0;
    uint32_t last_status_log = 0;
    
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(100));  // Main loop can run much slower now
        loop_count++;
        
        uint32_t current_time = esp_timer_get_time() / 1000;
        
        // Periodic heap monitoring (every 10 seconds)
        if (current_time - last_heap_check >= 10000) {
            size_t free_heap = esp_get_free_heap_size();
            size_t min_heap = esp_get_minimum_free_heap_size();
            
            if (free_heap < MIN_HEAP_THRESHOLD) {
                LOG_W(TAG, "⚠️ LOW HEAP WARNING");
                LOG_W(TAG, "   Current free heap: %zu bytes", free_heap);
                LOG_W(TAG, "   Minimum reached: %zu bytes", min_heap);
                LOG_W(TAG, "   Threshold: %d bytes", MIN_HEAP_THRESHOLD);
                LOG_W(TAG, "   Memory warnings: %lu", memory_warning_count);
                LOG_W(TAG, "   Critical mode: %s", memory_critical_mode ? "YES" : "NO");
                cleanup_memory();
            } else {
                LOG_D(TAG, "💾 Heap status: %zu bytes free (min: %zu)", free_heap, min_heap);
            }
            
            last_heap_check = current_time;
        }
        
        // Periodic status logging (every 30 seconds)
        if (current_time - last_status_log >= 30000) {
            uint32_t uptime = current_time - app_start_time;
            LOG_I(TAG, "📊 SYSTEM STATUS");
            LOG_I(TAG, "   Uptime: %lu.%03lu seconds", uptime / 1000, uptime % 1000);
            LOG_I(TAG, "   Main loop iterations: %lu", loop_count);
            LOG_I(TAG, "   Connection status: %d", current_connection_status);
            LOG_I(TAG, "   ELM327 connected: %s", elm327_is_connected() ? "YES" : "NO");
            LOG_I(TAG, "   BLE connected: %s", ble_is_connected() ? "YES" : "NO");
            LOG_I(TAG, "   Configuration: %s", config_is_device_valid() ? "Device configured" : "Discovery mode");
            LOG_I(TAG, "   Config file size: %zu bytes", config_get_file_size());
            LOG_I(TAG, "   Free heap: %lu bytes", esp_get_free_heap_size());
            LOG_I(TAG, "   Memory warnings: %lu", memory_warning_count);
            LOG_I(TAG, "   Memory critical mode: %s", memory_critical_mode ? "ENABLED" : "DISABLED");
            #if MAIN_VERBOSE_LOGS == 2
            LOG_I(TAG, "   Single PID monitoring: Index 0 only");
            LOG_I(TAG, "   Current PID: %s = %s", current_pid_name, current_pid_value);
            #endif
            
            last_status_log = current_time;
        }
    }
}

esp_err_t app_wifi_init(void) {
    LOG_I(TAG, "📶 INITIALIZING WIFI");
    
    if (wifi_initialized) {
        LOG_W(TAG, "⚠️ WiFi already initialized");
        return ESP_OK;
    }

    esp_err_t ret = esp_netif_init();
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Netif init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    LOG_I(TAG, "✅ Network interface initialized");
    
    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        LOG_E(TAG, "❌ Event loop creation failed: %s", esp_err_to_name(ret));
        return ret;
    }
    LOG_I(TAG, "✅ Event loop created");

    // esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ WiFi init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    wifi_initialized = true;
    LOG_I(TAG, "✅ WiFi initialized successfully");
    return ESP_OK;
}

static void start_wifi_ap_with_random_credentials(void) {
    LOG_I(TAG, "🔧 Starting WiFi AP with random credentials");
    memory_track_detailed("wifi init");
    // Generate random SSID (8 chars + "OBD2_" prefix)
    strcpy(wifi_ap_ssid, "OBD2_");
    generate_random_string(&wifi_ap_ssid[5], 8, true);
    
    // Generate random password (12 characters)
    generate_random_string(wifi_ap_password, 12, true);
    memory_track_checkpoint("wifi 2");
    
    LOG_I(TAG, "📶 Generated credentials:");
    LOG_I(TAG, "   SSID: %s", wifi_ap_ssid);
    LOG_I(TAG, "   Password: %s", wifi_ap_password);
    
    // Initialize WiFi using existing function if not already done
    if (!wifi_initialized) {
        esp_err_t ret = app_wifi_init();
        if (ret != ESP_OK) {
            LOG_E(TAG, "❌ Failed to initialize WiFi: %s", esp_err_to_name(ret));
            return;
        }
    }
    memory_track_checkpoint("after wifi init");
    
    // Stop WiFi if running and switch to AP mode
    esp_wifi_stop();
    memory_track_checkpoint("after wifi stop");
    
    // Create AP netif (existing init created STA netif)
    if (!wifi_ap_initialized) {
      esp_netif_create_default_wifi_sta();
      esp_netif_create_default_wifi_ap();
      wifi_ap_initialized = true;
    }
    memory_track_checkpoint("after wifi create ap");
    
    // Register WiFi and IP event handlers
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_ap_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &wifi_ap_event_handler, NULL));
    
    // Configure WiFi AP
    wifi_config_t wifi_ap_config = {
        .ap = {
            .ssid_len = strlen(wifi_ap_ssid),
            .channel = 1,
            .password = "",
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = {
                .required = false,
            },
        },
    };

    // Copy SSID and password
    strcpy((char*)wifi_ap_config.ap.ssid, wifi_ap_ssid);
    strcpy((char*)wifi_ap_config.ap.password, wifi_ap_password);

    // AP-only: the configuration portal must not join any external network.
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_ap_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    memory_track_detailed("after wifi START");
    
    wifi_ap_active = true;
    LOG_I(TAG, "✅ WiFi AP started successfully");
}

static void stop_wifi_ap(void) {
    if (!wifi_ap_active) return;
    
    LOG_I(TAG, "🛑 STOPPING WiFi AND RESTARTING BLE OPERATIONS");
    
    // Stop HTTP server first
    web_server_stop();
    
    // Stop WiFi
    esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_ap_event_handler);
    esp_event_handler_unregister(IP_EVENT, ESP_EVENT_ANY_ID, &wifi_ap_event_handler);
    esp_wifi_stop();
    
    vTaskDelay(pdMS_TO_TICKS(2000)); // 2 second breathing room
    wifi_ap_active = false;
    wifi_mode_active = false;
    
    // Restart BLE operations (safe since stack is still alive)
    resume_ble_operations_after_wifi();
    const discovered_device_t* active_device = elm327_get_active_device();
    if (active_device && active_device->conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        // Connection is still alive - check if PIDs are configured
        LOG_I(TAG, "📱 Connection maintained, checking PID configuration");

        uint8_t pid_count = config_get_display_list_count();
        if (pid_count == 0) {
            // No PIDs configured - show "no config" screen
            LOG_I(TAG, "⚠️ No PIDs configured, showing 'no config' screen");
            ui_command_t no_config_cmd = {0};
            no_config_cmd.cmd_type = UI_CMD_SHOW_NO_DEVICE_SCREEN;
            no_config_cmd.data.no_device.reason = NO_DEVICE_REASON_NO_PIDS;
            strncpy(no_config_cmd.data.no_device.message, "Brak skonfigurowanych PIDow",
                   sizeof(no_config_cmd.data.no_device.message) - 1);
            send_ui_command(&no_config_cmd);
        } else {
            // PIDs configured - get updated display type from config and show PID screen
            LOG_I(TAG, "✅ PIDs configured (%d), loading display type from config", pid_count);
            pid_display_type_t display_type = config_get_active_display_type();

            ui_command_t cmd = {0};
            cmd.cmd_type = UI_CMD_SHOW_PID_SCREEN;
            cmd.data.pid_screen.mode = display_type; // Use display type from updated config
            send_ui_command(&cmd);

            // Update connection status to ensure display is proper
            update_connection_status(active_device->name, STATUS_CONNECTED);
        }
    } else {
        // No connection - show scanning screen
        LOG_I(TAG, "📱 No connection, showing scanning screen");
        send_ui_connection_update(STATUS_SCANNING, NULL, "Scanning for devices...");
    }
    LOG_I(TAG, "✅ Back to normal operation");
}

static void generate_random_string(char* buffer, size_t length, bool alphanumeric_only) {
    const char charset[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";
    const size_t charset_size = strlen(charset);
    
    // Use ESP32's hardware random number generator
    for (size_t i = 0; i < length; i++) {
        uint32_t random_val = esp_random();
        buffer[i] = charset[random_val % charset_size];
    }
    buffer[length] = '\0';
}

static void show_wlan_qr_screen(void) {
    LOG_I(TAG, "📱 Showing WiFi QR code screen");
    
    // Create WiFi QR code content
    char qr_content[256];
    snprintf(qr_content, sizeof(qr_content), 
             "WIFI:T:WPA;S:%s;P:%s;H:false;", 
             wifi_ap_ssid, wifi_ap_password);
    
    LOG_I(TAG, "🔲 QR Code content: %s", qr_content);
    
    // Show the WiFi configuration screen with QR code

    ui_command_t cmd = {0};
    cmd.cmd_type = UI_CMD_SHOW_WIFI_AP_SCREEN;
    strncpy(cmd.data.connection_info.details, qr_content, sizeof(cmd.data.connection_info.details) - 1);

    send_ui_command(&cmd);
}

static void show_web_qr_screen_with_server(void) {
    LOG_I(TAG, "🔥 🌐 show_web_qr_screen_with_server() CALLED");
    
    // Start HTTP server
    esp_err_t ret = web_server_start();
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to start HTTP server: %s", esp_err_to_name(ret));
        return;
    }
    LOG_I(TAG, "🔥 ✅ HTTP server started successfully");
    
    // Get web configuration URL
    char web_url[128];
    ret = web_server_get_url(web_url, sizeof(web_url));
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to get web URL: %s", esp_err_to_name(ret));
        web_server_stop();
        return;
    }
    
    LOG_I(TAG, "🔥 🔗 Web configuration URL: %s", web_url);
    
    // Show the web configuration screen with QR code
    ui_command_t cmd = {0};
    cmd.cmd_type = UI_CMD_SHOW_WEB_QR_SCREEN;
    strncpy(cmd.data.web_qr.url, web_url, sizeof(cmd.data.web_qr.url) - 1);

    LOG_I(TAG, "🔥 📤 Sending UI_CMD_SHOW_WEB_QR_SCREEN command...");
    send_ui_command(&cmd);
    LOG_I(TAG, "🔥 📤 UI command sent successfully");
}

static void wifi_ap_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    LOG_I(TAG, "🔥 WiFi Event Handler Called - Event Base: %s, Event ID: %ld", event_base, event_id);

    if (event_base == WIFI_EVENT) {
        switch (event_id) {
            case WIFI_EVENT_AP_START:
                LOG_I(TAG, "📶 WiFi AP started, showing WiFi QR screen");
                show_wlan_qr_screen();
                break;

            case WIFI_EVENT_AP_STACONNECTED: {
                wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*) event_data;
                LOG_I(TAG, "🔥 🔗 STATION CONNECTED TO AP!");
                LOG_I(TAG, "🔥 Now calling show_web_qr_screen_with_server()...");

                // Add small delay to ensure WiFi connection is stable
                vTaskDelay(pdMS_TO_TICKS(1000));

                // Switch to web QR screen when someone connects to WiFi
                show_web_qr_screen_with_server();
                LOG_I(TAG, "🔥 show_web_qr_screen_with_server() completed");
                break;
            }

            case WIFI_EVENT_AP_STADISCONNECTED: {
                wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*) event_data;
                LOG_I(TAG, "📶 Station disconnected from AP");
                break;
            }

            case WIFI_EVENT_STA_START:
                LOG_I(TAG, "📶 WiFi STA started, attempting connection...");
                break;

            case WIFI_EVENT_STA_CONNECTED:
                LOG_I(TAG, "✅ WiFi STA connected to AP");
                break;

            case WIFI_EVENT_STA_DISCONNECTED:
                LOG_W(TAG, "⚠️ WiFi STA disconnected, retrying...");
                esp_wifi_connect();
                break;

            default:
                LOG_I(TAG, "📶 WiFi event: %ld", event_id);
                break;
        }
    } else if (event_base == IP_EVENT) {
        switch (event_id) {
            case IP_EVENT_STA_GOT_IP: {
                ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
                LOG_I(TAG, "🌐 WiFi STA got IP address:");
                LOG_I(TAG, "   IP: " IPSTR, IP2STR(&event->ip_info.ip));
                LOG_I(TAG, "   Netmask: " IPSTR, IP2STR(&event->ip_info.netmask));
                LOG_I(TAG, "   Gateway: " IPSTR, IP2STR(&event->ip_info.gw));
                break;
            }

            case IP_EVENT_STA_LOST_IP:
                LOG_W(TAG, "⚠️ WiFi STA lost IP address");
                break;

            default:
                LOG_I(TAG, "📶 IP event: %ld", event_id);
                break;
        }
    } else {
        LOG_W(TAG, "⚠️ Unexpected event base: %s", event_base);
    }
}


void memory_track_start(void) {
    initial_heap = esp_get_free_heap_size();
    LOG_I(TAG, "🔍 MEMORY TRACKING STARTED");
    LOG_I(TAG, "   Initial free heap: %zu KB", initial_heap / 1024);
}

/**
 * @brief Check memory at any point during initialization
 */
void memory_track_checkpoint(const char* checkpoint_name) {
    size_t current_heap = esp_get_free_heap_size();
    size_t used_since_start = initial_heap - current_heap;
    
    LOG_I(TAG, "📍 CHECKPOINT: %s", checkpoint_name);
    LOG_I(TAG, "   Current free heap: %zu KB", current_heap / 1024);
    LOG_I(TAG, "   Used since start:  %zu KB", used_since_start / 1024);
    
    // Flag concerning memory usage
    if (used_since_start > 50000) {  // More than 50KB used
        LOG_W(TAG, "   ⚠️ HIGH memory usage at this checkpoint!");
    }

    if (current_heap < 5000) {  // Less than 5KB remaining
        LOG_E(TAG, "   🚨 CRITICAL memory remaining!");
    }
}

/**
 * @brief Detailed memory analysis at specific point
 */
void memory_track_detailed(const char* checkpoint_name) {
    size_t current_heap = esp_get_free_heap_size();
    size_t min_heap = esp_get_minimum_free_heap_size();
    size_t used_since_start = initial_heap - current_heap;
    
    LOG_I(TAG, "🔬 DETAILED CHECKPOINT: %s", checkpoint_name);
    LOG_I(TAG, "   Current free:      %zu KB", current_heap / 1024);
    LOG_I(TAG, "   Minimum reached:   %zu KB", min_heap / 1024);
    LOG_I(TAG, "   Used since start:  %zu KB", used_since_start / 1024);
    LOG_I(TAG, "   Usage rate:        %.1f%%", 
             ((float)used_since_start / initial_heap) * 100.0);
    
    // Check different heap types
    size_t dram_free = heap_caps_get_free_size(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
    size_t dma_free = heap_caps_get_free_size(MALLOC_CAP_DMA);
    
    LOG_I(TAG, "   DRAM free:         %zu KB", dram_free / 1024);
    LOG_I(TAG, "   DMA free:          %zu KB", dma_free / 1024);
    
    if (current_heap < 10000) {
        LOG_E(TAG, "   🚨 MEMORY CRITICAL - System may crash!");
    }
}

static void pause_ble_operations_for_wifi(void) {
    LOG_I(TAG, "⏸️ PAUSING BLE OPERATIONS FOR WIFI CONFIG MODE");
    
    // SET THE WIFI CONFIG MODE FLAG - This prevents new BLE operations
    wifi_mode_active = true;
    LOG_I(TAG, "🚫 WiFi config mode activated - BLE operations paused");
    
    // Stop any ongoing BLE scanning (but keep connections alive)
    LOG_I(TAG, "   Stopping BLE scanning...");
    int rc = ble_gap_disc_cancel();
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        LOG_W(TAG, "   Scan cancel result: %d (may already be stopped)", rc);
    }
    
    // Get current active device info for status display
    const discovered_device_t* active_device = elm327_get_active_device();
    if (active_device && active_device->conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        char addr_str[18];
        addr_to_string(&active_device->addr, addr_str, sizeof(addr_str));
        LOG_I(TAG, "   Keeping connection alive to: %s (%s)", active_device->name, addr_str);
        LOG_I(TAG, "   PID requests will pause automatically via wifi_mode_active flag");
    } else {
        LOG_I(TAG, "   No active BLE connection to maintain");
    }
    
    LOG_I(TAG, "✅ BLE operations paused successfully for WiFi config mode");
    LOG_I(TAG, "   Connection maintained, stack remains active");
}

static void resume_ble_operations_after_wifi(void) {
    LOG_I(TAG, "▶️ RESUMING BLE OPERATIONS AFTER WIFI CONFIG");
    
    // CLEAR THE WIFI CONFIG MODE FLAG - This allows BLE to work again
    wifi_mode_active = false;
    LOG_I(TAG, "✅ WiFi config mode deactivated - BLE operations resumed");
    
    // Check if we still have an active connection
    const discovered_device_t* active_device = elm327_get_active_device();
    if (active_device && active_device->conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        char addr_str[18];
        addr_to_string(&active_device->addr, addr_str, sizeof(addr_str));
        LOG_I(TAG, "✅ Connection still active: %s (%s)", active_device->name, addr_str);
        LOG_I(TAG, "   PID requests will resume automatically");
        LOG_I(TAG, "   No reconnection needed - instant restoration");
        
        // Optionally send a quick test command to verify connection is still good
        // The OBD2 task will handle this automatically when it resumes
        
    } else {
        LOG_W(TAG, "⚠️ Connection lost during WiFi mode, starting scan");
        LOG_I(TAG, "📡 Starting BLE device scanning...");
        start_ble_scanning();
    }
    
    LOG_I(TAG, "✅ BLE operations resumed successfully");
}

bool is_wifi_config_mode_active(void) {
    return wifi_mode_active;
}