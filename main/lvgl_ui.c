#include "lvgl.h"
#include "esp_log.h"
#include "lvgl_ui.h"
#include <stdio.h>
#include <string.h>
#include "types.h"
#include "main.h"
#include "ui_types.h"
#include "config.h"

// Declare Polish-enabled fonts
LV_FONT_DECLARE(lv_font_montserrat_12_pl);
LV_FONT_DECLARE(lv_font_montserrat_14_pl);
LV_FONT_DECLARE(lv_font_montserrat_16_pl);
LV_FONT_DECLARE(lv_font_montserrat_18_pl);
LV_FONT_DECLARE(lv_font_montserrat_20_pl);
LV_FONT_DECLARE(lv_font_montserrat_24_pl);
LV_FONT_DECLARE(lv_font_montserrat_28_pl);
LV_FONT_DECLARE(lv_font_montserrat_32_pl);
LV_FONT_DECLARE(lv_font_montserrat_48_pl);


// Current screen tracking
screen_type_t current_screen_type = SCREEN_CONNECTION_INFO;
pid_display_type_t current_pid_display_type = PID_DISPLAY_NUMERIC;

static const char *LVGL_TAG = "LVGL_UI";

// Logging macros - errors always enabled, others controlled by LVGL_VERBOSE_LOGS
#if LVGL_VERBOSE_LOGS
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

// Global screen objects
static lv_obj_t *connection_screen = NULL;
static lv_obj_t *no_device_screen = NULL;
static lv_obj_t *pid_gauge_screen = NULL;
static lv_obj_t *pid_numeric_screen = NULL;
static lv_obj_t *pid_bar_screen = NULL;
static lv_obj_t *wifi_qr_screen = NULL;
static lv_obj_t *web_qr_screen = NULL;
static lv_obj_t *demo_screen = NULL;



// Connection screen widgets
static lv_obj_t *connection_status_label = NULL;
static lv_obj_t *connection_device_label = NULL;
static lv_obj_t *connection_details_label = NULL;
static lv_obj_t *connection_spinner = NULL;

// No device screen widgets
static lv_obj_t *no_device_title_label = NULL;
static lv_obj_t *no_device_message_label = NULL;
static lv_obj_t *no_device_retry_label = NULL;

// PID Gauge screen widgets
static lv_obj_t *gauge_title_label = NULL;
static lv_obj_t *gauge_scale = NULL;
static lv_obj_t *gauge_value_label = NULL;
static lv_obj_t *gauge_needle = NULL;  // Now an arc widget

// Custom gauge labels (static storage for lv_scale_set_text_src)
// Support up to 15 ticks (3-15 range), need 17 pointers (15 labels + NULL + 1 extra)
static char gauge_label_buffers[16][8];     // 15 ticks + 1 extra, max 7 chars each + null
static const char* gauge_label_ptrs[17];    // 15 pointers + NULL + 1 extra

// PID Numeric screen widgets
static lv_obj_t *numeric_title_label = NULL;
static lv_obj_t *numeric_value_label = NULL;
static lv_obj_t *numeric_unit_label = NULL;

// PID Bar screen widgets
static lv_obj_t *bar_title_label = NULL;
static lv_obj_t *bar_widget = NULL;
static lv_obj_t *bar_value_label = NULL;
static lv_obj_t *bar_unit_label = NULL;
static lv_obj_t *bar_min_label = NULL;
static lv_obj_t *bar_max_label = NULL;

static lv_obj_t *wifi_qr_title_label = NULL;
static lv_obj_t *wifi_qr_code = NULL;
static lv_obj_t *wifi_ssid_label = NULL;
static lv_obj_t *wifi_password_label = NULL;
static lv_obj_t *wifi_cancel_button = NULL;
static lv_obj_t *wifi_instructions_label = NULL;
static void (*wifi_cancel_callback_func)(void) = NULL;


// Web QR screen widgets
static lv_obj_t *web_qr_title_label = NULL;
static lv_obj_t *web_qr_code = NULL;
static lv_obj_t *web_url_label = NULL;
static lv_obj_t *web_exit_button = NULL;
static lv_obj_t *web_instructions_label = NULL;
static void (*web_exit_callback_func)(void) = NULL;

// Demo screen widgets
static lv_obj_t *demo_title_label = NULL;
static lv_obj_t *demo_progress_label = NULL;
static lv_obj_t *demo_pid_name_label = NULL;
static lv_obj_t *demo_value_label = NULL;
static lv_obj_t *demo_unit_label = NULL;
static lv_obj_t *demo_request_label = NULL;
static lv_obj_t *demo_hint_label = NULL;

static bool screens_initialized = false;

// Forward declarations
static void create_connection_screen(void);
static void create_no_device_screen(void);
static void create_pid_gauge_screen(void);
static void create_pid_numeric_screen(void);
static void create_pid_bar_screen(void);
static const char* connection_status_to_string(connection_status_t status);

static void create_wifi_qr_screen(void);
static void wifi_cancel_button_event_cb(lv_event_t * e);

static void create_web_qr_screen(void);
static void web_cancel_button_event_cb(lv_event_t * e);

static void create_demo_screen(void);

void init_screen() {
    LOG_I(LVGL_TAG, "Initializing LVGL UI system");
    
    if (screens_initialized) {
        LOG_I(LVGL_TAG, "Screens already initialized, skipping");
        return;
    }
    
    // Create ALL screens once during initialization
    LOG_I(LVGL_TAG, "Creating all screens...");
    
    create_connection_screen();
    create_no_device_screen();
    create_pid_gauge_screen();
    create_pid_numeric_screen();
    create_pid_bar_screen();
    create_wifi_qr_screen();
    create_web_qr_screen();
    create_demo_screen();

    screens_initialized = true;
    
    // Start with connection screen
    current_screen_type = SCREEN_CONNECTION_INFO;
    lv_screen_load(connection_screen);

    // Set initial status
    show_connection_info_screen(STATUS_SCANNING, NULL, "Starting up...");

    LOG_I(LVGL_TAG, "UI initialized - all screens created and ready");

    // Initialize display type from configuration
    current_pid_display_type = config_get_active_display_type();
    LOG_I(LVGL_TAG, "Current PID display type set to: %s",
          current_pid_display_type == PID_DISPLAY_GAUGE ? "GAUGE" :
          current_pid_display_type == PID_DISPLAY_NUMERIC ? "NUMERIC" : "BAR");
}

void transition_to_screen(screen_type_t screen_type) {
    if (current_screen_type == screen_type) {
        LOG_I(LVGL_TAG, "Already on screen type %d, skipping transition", screen_type);
        return; // Already on this screen
    }
    
    // Detect potentially dangerous context
    TaskHandle_t current_task = xTaskGetCurrentTaskHandle();
    const char* task_name = pcTaskGetName(current_task);
    bool in_ble_context = (strstr(task_name, "nimble") != NULL || 
                          strstr(task_name, "ble") != NULL || 
                          strstr(task_name, "host") != NULL);
    
    if (in_ble_context) {
        LOG_W(LVGL_TAG, "⚠️ Screen transition from BLE context (%s) to type %d", task_name, screen_type);
        LOG_W(LVGL_TAG, "   This could cause watchdog timeouts!");
        // Could defer this too, but for now just log the warning
    }
    
    LOG_I(LVGL_TAG, "Switching to screen type: %d", screen_type);
    current_screen_type = screen_type;
    
    // Simply load the existing screen
    switch (screen_type) {
        case SCREEN_CONNECTION_INFO:
            lv_screen_load(connection_screen);
            break;
        case SCREEN_NO_DEVICE:
            lv_screen_load(no_device_screen);
            break;
        case SCREEN_PID_GAUGE:
            lv_screen_load(pid_gauge_screen);
            break;
        case SCREEN_PID_NUMERIC:
            lv_screen_load(pid_numeric_screen);
            break;
        case SCREEN_PID_BAR:
            lv_screen_load(pid_bar_screen);
            break;
        case SCREEN_WIFI_QR:
            lv_screen_load(wifi_qr_screen);
            break;
        case SCREEN_WEB_QR:
            lv_screen_load(web_qr_screen);
            break;
        case SCREEN_DEMO_MODE:
            lv_screen_load(demo_screen);
            break;
    }

    LOG_I(LVGL_TAG, "Screen transition complete");
}

static void create_connection_screen(void) {
    if (connection_screen)
    {
        return;
    }
    connection_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(connection_screen, lv_color_hex(0x000000), 0);
    
    // Title
    lv_obj_t *title = lv_label_create(connection_screen);
    lv_label_set_text(title, "OBD2 Scanner");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24_pl, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 40);
    
    // Spinner for activity indication
    connection_spinner = lv_spinner_create(connection_screen);
    lv_obj_set_size(connection_spinner, 60, 60);
    lv_obj_align(connection_spinner, LV_ALIGN_CENTER, 0, -40);
    lv_obj_set_style_arc_color(connection_spinner, lv_color_hex(0x00A8FF), 0);
    
    // Status label
    connection_status_label = lv_label_create(connection_screen);
    lv_obj_set_style_text_color(connection_status_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(connection_status_label, &lv_font_montserrat_18_pl, 0);
    lv_obj_align(connection_status_label, LV_ALIGN_CENTER, 0, 20);
    lv_label_set_text(connection_status_label, "Inicjalizacja...");
    
    // Device label
    connection_device_label = lv_label_create(connection_screen);
    lv_obj_set_style_text_color(connection_device_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(connection_device_label, &lv_font_montserrat_14_pl, 0);
    lv_obj_align(connection_device_label, LV_ALIGN_CENTER, 0, 50);
    lv_label_set_text(connection_device_label, "");
    
    // Details label
    connection_details_label = lv_label_create(connection_screen);
    lv_obj_set_style_text_color(connection_details_label, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(connection_details_label, &lv_font_montserrat_12_pl, 0);
    lv_obj_align(connection_details_label, LV_ALIGN_CENTER, 0, 80);
    lv_label_set_text(connection_details_label, "");
}

static void create_no_device_screen(void) {
    if (no_device_screen)
    {
        return;
    }
    no_device_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(no_device_screen, lv_color_hex(0x000000), 0);
    
    // Error icon (using text)
    lv_obj_t *error_icon = lv_label_create(no_device_screen);
    lv_label_set_text(error_icon, LV_SYMBOL_WARNING);
    lv_obj_set_style_text_color(error_icon, lv_color_hex(0xFF4444), 0);
    lv_obj_set_style_text_font(error_icon, &lv_font_montserrat_48_pl, 0);
    lv_obj_align(error_icon, LV_ALIGN_CENTER, 0, -60);
    
    // Title
    no_device_title_label = lv_label_create(no_device_screen);
    lv_label_set_text(no_device_title_label, "BRAK URZĄDZENIA");
    lv_obj_set_style_text_color(no_device_title_label, lv_color_hex(0xFF4444), 0);
    lv_obj_set_style_text_font(no_device_title_label, &lv_font_montserrat_20_pl, 0);
    lv_obj_align(no_device_title_label, LV_ALIGN_CENTER, 0, -10);
    
    // Message
    no_device_message_label = lv_label_create(no_device_screen);
    lv_obj_set_style_text_color(no_device_message_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(no_device_message_label, &lv_font_montserrat_14_pl, 0);
    lv_obj_set_width(no_device_message_label, 280);
    lv_obj_set_style_text_align(no_device_message_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(no_device_message_label, LV_LABEL_LONG_WRAP);
    lv_obj_align(no_device_message_label, LV_ALIGN_CENTER, 0, 30);
    
    // Retry instruction
    no_device_retry_label = lv_label_create(no_device_screen);
    lv_label_set_text(no_device_retry_label, "Dotknij, aby skanować ponownie");
    lv_obj_set_style_text_color(no_device_retry_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(no_device_retry_label, &lv_font_montserrat_12_pl, 0);
    lv_obj_align(no_device_retry_label, LV_ALIGN_BOTTOM_MID, 0, -20);
}

static void create_pid_gauge_screen(void) {
    if (pid_gauge_screen)
    {
        return;
    }
    pid_gauge_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(pid_gauge_screen, lv_color_hex(0x000000), 0);
    
    // Scale (gauge) widget - LVGL v9
    gauge_scale = lv_scale_create(pid_gauge_screen);
    lv_obj_set_size(gauge_scale, LCD_H_RES-2, LCD_V_RES-2);
    lv_obj_align(gauge_scale, LV_ALIGN_CENTER, 0, 0);
    
    // Configure scale properties
    lv_scale_set_mode(gauge_scale, LV_SCALE_MODE_ROUND_INNER);
    lv_scale_set_range(gauge_scale, 0, 800);
    lv_scale_set_total_tick_count(gauge_scale, 9);
    lv_scale_set_major_tick_every(gauge_scale, 1);
    lv_obj_set_style_length(gauge_scale, 14, LV_PART_INDICATOR);
    lv_obj_set_style_line_width(gauge_scale, 0, LV_PART_INDICATOR);
    
    // Style the scale - using correct LVGL v9 parts
    lv_obj_set_style_arc_color(gauge_scale, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_set_style_arc_width(gauge_scale, 4, LV_PART_MAIN);
    lv_obj_set_style_text_color(gauge_scale, lv_color_hex(0xFFFFFF), LV_PART_ITEMS);
    
    // Create a needle indicator
    gauge_needle = lv_line_create(gauge_scale);
    lv_obj_set_style_line_width(gauge_needle, 6, LV_PART_MAIN);
    lv_obj_set_style_line_color(gauge_needle, lv_color_hex(0xFA0000), LV_PART_MAIN);
    lv_obj_set_style_line_rounded(gauge_needle, false, LV_PART_MAIN);

     static lv_style_t main_line_style;
    lv_style_init(&main_line_style);
    /* Main line properties */
    lv_style_set_pad_gap(&main_line_style, 10);
    lv_obj_add_style(gauge_scale, &main_line_style, LV_PART_INDICATOR);
    

    // Title
    gauge_title_label = lv_label_create(pid_gauge_screen);
    lv_obj_set_style_text_color(gauge_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(gauge_title_label, &lv_font_montserrat_16_pl, 0);
    lv_obj_align(gauge_title_label, LV_ALIGN_CENTER, 0, -80);
    lv_label_set_text(gauge_title_label, "Dane PID");

    // Value label
    gauge_value_label = lv_label_create(pid_gauge_screen);
    lv_obj_set_style_text_color(gauge_value_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(gauge_value_label, &lv_font_montserrat_32_pl, 0);
    lv_obj_align(gauge_value_label, LV_ALIGN_BOTTOM_MID, 0, -LCD_V_RES/4);
    lv_label_set_text(gauge_value_label, "-- --");
}

// Calculate optimal tick count for gauge range (3-15 ticks)
// Prefers round intervals: 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000
static uint8_t calculate_gauge_tick_count(int32_t needle_min, int32_t needle_max) {
    int32_t range = needle_max - needle_min;
    if (range <= 0) return 5; // Safety fallback

    // Preferred intervals for clean tick marks
    const int32_t intervals[] = {1, 2, 5, 10, 20, 50, 100, 200, 500, 1000};

    // Try each interval to find one that gives 5-12 ticks (optimal readability)
    for (int i = 0; i < 10; i++) {
        int32_t ticks = (range / intervals[i]) + 1;
        if (ticks >= 5 && ticks <= 12) {
            return (uint8_t)ticks;
        }
    }

    // Fallback based on range magnitude
    if (range <= 20) return 5;
    if (range <= 50) return 6;
    if (range <= 100) return 11;
    if (range <= 200) return 9;
    if (range <= 500) return 11;
    if (range <= 1000) return 11;

    return 11; // Default for unexpected ranges
}

// PID update functions
void update_pid_gauge(const char *pid_name, const char *value, const char *unit,
                     float min_val, float max_val,
                     float label_scale, float needle_scale) {
    if (!gauge_title_label || !gauge_value_label || !gauge_scale || !gauge_needle) return;

    if (current_screen_type != SCREEN_PID_GAUGE)
      return;

    lv_label_set_text(gauge_title_label, pid_name);
    lv_label_set_text_fmt(gauge_value_label, "%s %s", value, unit ? unit : "");

    // Parse actual value from display string
    float actual_value = atof(value);

    // Clamp to configured range
    if (actual_value < min_val) actual_value = min_val;
    if (actual_value > max_val) actual_value = max_val;

    // Calculate needle positioning values (integers only!)
    int32_t needle_value = (int32_t)(actual_value * needle_scale);
    int32_t needle_min = (int32_t)(min_val * needle_scale);
    int32_t needle_max = (int32_t)(max_val * needle_scale);

    // Calculate optimal tick count for this range (3-15 ticks)
    uint8_t tick_count = calculate_gauge_tick_count(needle_min, needle_max);

    // Update gauge range and tick configuration
    lv_scale_set_range(gauge_scale, needle_min, needle_max);
    lv_scale_set_total_tick_count(gauge_scale, tick_count);
    lv_scale_set_major_tick_every(gauge_scale, 1);

    // Update needle position
    lv_scale_set_line_needle_value(gauge_scale, gauge_needle, -30, needle_value);

    // Generate custom labels using label_scale_factor
    // Example: For RPM (0-8000, label_scale 0.001), labels show: 0, 1, 2... 8 (×1000)
    float scaled_min = min_val * label_scale;
    float scaled_max = max_val * label_scale;
    float scaled_step = (scaled_max - scaled_min) / (float)(tick_count - 1);

    for (int i = 0; i < tick_count; i++) {
        float label_value = scaled_min + (i * scaled_step);

        // Format label based on magnitude
        if (label_scale < 0.01f) {
            // Very small scale (like 0.001) - show decimal
            snprintf(gauge_label_buffers[i], sizeof(gauge_label_buffers[i]), "%.1f", label_value);
        } else if (label_scale < 0.1f) {
            // Small scale - show 1-2 decimals
            snprintf(gauge_label_buffers[i], sizeof(gauge_label_buffers[i]), "%.1f", label_value);
        } else {
            // Normal scale - show as integer
            snprintf(gauge_label_buffers[i], sizeof(gauge_label_buffers[i]), "%.0f", label_value);
        }

        gauge_label_ptrs[i] = gauge_label_buffers[i];
    }
    gauge_label_ptrs[tick_count] = NULL;  // Null terminator

    // Apply custom labels to scale
    lv_scale_set_text_src(gauge_scale, gauge_label_ptrs);
}

static void create_pid_numeric_screen(void) {
    if (pid_numeric_screen)
    {
        return;
    }
    pid_numeric_screen = lv_obj_create(NULL);
    // Black background
    lv_obj_set_style_bg_color(pid_numeric_screen, lv_color_hex(0x000000), 0);

    // PID name on top (white, medium size)
    numeric_title_label = lv_label_create(pid_numeric_screen);
    lv_obj_set_style_text_color(numeric_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(numeric_title_label, &lv_font_montserrat_24_pl, 0);
    lv_obj_align(numeric_title_label, LV_ALIGN_TOP_MID, 0, 45);
    lv_label_set_text(numeric_title_label, "PID Data");

    // Very large numeric value in center (no unit, fits 6 digits on screen)
    numeric_value_label = lv_label_create(pid_numeric_screen);
    lv_obj_set_style_text_color(numeric_value_label, lv_color_hex(0xFA0000), 0);  // Cyan for consistency
    lv_obj_set_style_text_font(numeric_value_label, &lv_font_montserrat_96_numeric, 0);
    lv_obj_align(numeric_value_label, LV_ALIGN_CENTER, 0, 15);
    lv_label_set_text(numeric_value_label, "------");  // 6 digit placeholder

    // Unit label below value (large size, gray)
    numeric_unit_label = lv_label_create(pid_numeric_screen);
    lv_obj_set_style_text_color(numeric_unit_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(numeric_unit_label, &lv_font_montserrat_48_pl, 0);  // Larger unit
    lv_obj_align(numeric_unit_label, LV_ALIGN_BOTTOM_MID, 0, -50);
    lv_label_set_text(numeric_unit_label, "");
}

void update_pid_numeric(const char *pid_name, const char *value, const char *unit) {
    if (!numeric_title_label || !numeric_value_label || !numeric_unit_label) return;

    if (current_screen_type != SCREEN_PID_NUMERIC)   
      return;
    float actual_value = atof(value); 
    lv_label_set_text(numeric_title_label, pid_name);
    lv_label_set_text(numeric_value_label, value);
    lv_label_set_text(numeric_unit_label, unit ? unit : "");
}

static void create_pid_bar_screen(void) {
    if (pid_bar_screen)
    {
        return;
    }
    pid_bar_screen = lv_obj_create(NULL);
    // Black background
    lv_obj_set_style_bg_color(pid_bar_screen, lv_color_hex(0x000000), 0);
    

    // Full-screen bar - filling entire device
    bar_widget = lv_bar_create(pid_bar_screen);
    // Full device width and height
    int bar_width = LCD_H_RES-1;       // Full device width
    int bar_height = LCD_V_RES;      // Full device height
    lv_obj_set_size(bar_widget, bar_width, bar_height);
    lv_obj_align(bar_widget, LV_ALIGN_CENTER, 0, 0);  // Centered, filling entire screen

    // Background color (very dark gray/black)
    lv_obj_set_style_bg_color(bar_widget, lv_color_hex(0x000000), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(bar_widget, LV_OPA_COVER, LV_PART_MAIN);

    // Indicator with solid red color - same as gauge needle (0xFA0000)
    lv_obj_set_style_bg_color(bar_widget, lv_color_hex(0xFA0000), LV_PART_INDICATOR);

    // No rounded corners for full-width bar
    lv_obj_set_style_radius(bar_widget, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(bar_widget, 0, LV_PART_INDICATOR);

    // Remove all padding for full width
    lv_obj_set_style_pad_all(bar_widget, 0, LV_PART_MAIN);

    lv_bar_set_range(bar_widget, 0, 500);  // Higher resolution for smoother bar movement
    lv_bar_set_value(bar_widget, 0, LV_ANIM_OFF);

    // Value label - centered vertically and horizontally (large, cyan, no unit)
    bar_value_label = lv_label_create(pid_bar_screen);
    lv_obj_set_style_text_color(bar_value_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(bar_value_label, &lv_font_montserrat_48_pl, 0);
    lv_obj_align(bar_value_label, LV_ALIGN_CENTER, 0, -5);
    lv_label_set_text(bar_value_label, "---");

    // Unit label below value (smaller, gray)
    bar_unit_label = lv_label_create(pid_bar_screen);
    lv_obj_set_style_text_color(bar_unit_label, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(bar_unit_label, &lv_font_montserrat_20_pl, 0);
    lv_obj_align(bar_unit_label, LV_ALIGN_CENTER, 0, 40);
    lv_label_set_text(bar_unit_label, "");

    // Max value label at top of bar (centered, gray)
    bar_max_label = lv_label_create(pid_bar_screen);
    lv_obj_set_style_text_color(bar_max_label, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(bar_max_label, &lv_font_montserrat_18_pl, 0);
    lv_obj_align(bar_max_label, LV_ALIGN_TOP_MID, 0, 20);  // Above bar
    lv_label_set_text(bar_max_label, "100");

    // Min value label at bottom of bar (centered, gray)
    bar_min_label = lv_label_create(pid_bar_screen);
    lv_obj_set_style_text_color(bar_min_label, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(bar_min_label, &lv_font_montserrat_18_pl, 0);
    lv_obj_align(bar_min_label, LV_ALIGN_BOTTOM_MID, 0, -20);  // Below bar
    lv_label_set_text(bar_min_label, "0");

    // PID title label at very bottom (white)
    bar_title_label = lv_label_create(pid_bar_screen);
    lv_obj_set_style_text_color(bar_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(bar_title_label, &lv_font_montserrat_20_pl, 0);
    lv_obj_align(bar_title_label, LV_ALIGN_CENTER, 0, -45);
    lv_label_set_text(bar_title_label, "PID Data");

}


// Screen transition functions
void show_connection_info_screen(connection_status_t status, const char* device_name, const char* details) {
    // If we're not on connection screen, check if transition is safe
    if (current_screen_type != SCREEN_CONNECTION_INFO) {
        TaskHandle_t current_task = xTaskGetCurrentTaskHandle();
        const char* task_name = pcTaskGetName(current_task);
        bool in_ble_context = (strstr(task_name, "nimble") != NULL || 
                              strstr(task_name, "ble") != NULL || 
                              strstr(task_name, "host") != NULL);
        
        if (in_ble_context) {
            LOG_W(LVGL_TAG, "⚠️ Deferring connection screen transition from BLE context");
            // Could schedule deferred transition here, but for connection screen it's usually safe
        }
        
        transition_to_screen(SCREEN_CONNECTION_INFO);
    }

    if (status == STATUS_RECONNECTING) {
        return;
    }
    
    // These are very lightweight - just text updates
    if (connection_status_label) {
        lv_label_set_text(connection_status_label, connection_status_to_string(status));
    }
    
    if (connection_device_label && device_name) {
        lv_label_set_text(connection_device_label, device_name);
    } else if (connection_device_label) {
        lv_label_set_text(connection_device_label, "");
    }
    
    if (connection_details_label && details) {
        lv_label_set_text(connection_details_label, details);
    } else if (connection_details_label) {
        lv_label_set_text(connection_details_label, "");
    }
}

void show_no_device_screen(no_device_reason_t reason, const char* error_message) {
    if (current_screen_type != SCREEN_NO_DEVICE) {
        transition_to_screen(SCREEN_NO_DEVICE);
    }

    // Update labels based on reason
    if (reason == NO_DEVICE_REASON_NO_PIDS) {
        // No PIDs configured case
        if (no_device_title_label) {
            lv_label_set_text(no_device_title_label, "BRAK KONFIGURACJI");
        }
        if (no_device_message_label) {
            lv_label_set_text(no_device_message_label,
                error_message ? error_message : "Brak skonfigurowanych PIDów");
        }
        if (no_device_retry_label) {
            lv_label_set_text(no_device_retry_label, "Skonfiguruj PIDy przez interfejs WWW");
        }
    } else {
        // No OBD2 device case (default)
        if (no_device_title_label) {
            lv_label_set_text(no_device_title_label, "BRAK URZĄDZENIA");
        }
        if (no_device_message_label) {
            lv_label_set_text(no_device_message_label,
                error_message ? error_message : "");
        }
        if (no_device_retry_label) {
            lv_label_set_text(no_device_retry_label, "Dotknij, aby skanować ponownie");
        }
    }
}

void show_pid_display_screen(pid_display_type_t display_type) {
    LOG_I(LVGL_TAG, "Switching PID display type: %s → %s",
          current_pid_display_type == PID_DISPLAY_GAUGE ? "GAUGE" :
          current_pid_display_type == PID_DISPLAY_NUMERIC ? "NUMERIC" : "BAR",
          display_type == PID_DISPLAY_GAUGE ? "GAUGE" :
          display_type == PID_DISPLAY_NUMERIC ? "NUMERIC" : "BAR");

    current_pid_display_type = display_type;

    switch (display_type) {
        case PID_DISPLAY_GAUGE:
            if (current_screen_type != SCREEN_PID_GAUGE) {
                transition_to_screen(SCREEN_PID_GAUGE);
            }
            break;
        case PID_DISPLAY_NUMERIC:
            if (current_screen_type != SCREEN_PID_NUMERIC) {
                transition_to_screen(SCREEN_PID_NUMERIC);
            }
            break;
        case PID_DISPLAY_BAR:
            if (current_screen_type != SCREEN_PID_BAR) {
                transition_to_screen(SCREEN_PID_BAR);
            }
            break;
    }
}

void update_pid_bar(const char *pid_name, const char *value, const char *unit,
                   float min_val, float max_val, float label_scale, float needle_scale) {
    if (!bar_title_label || !bar_value_label || !bar_unit_label || !bar_widget || !bar_min_label || !bar_max_label) return;

    if (current_screen_type != SCREEN_PID_BAR)
      return;

    lv_label_set_text(bar_title_label, pid_name);
    lv_label_set_text(bar_value_label, value);
    lv_label_set_text(bar_unit_label, unit ? unit : "");

    // Display range using label_scale for proper scaling
    float scaled_min = min_val * label_scale;
    float scaled_max = max_val * label_scale;

    // Format based on scale factor and update min/max labels separately
    if (label_scale < 0.01f) {
        lv_label_set_text_fmt(bar_min_label, "%.1f", scaled_min);
        lv_label_set_text_fmt(bar_max_label, "%.1f", scaled_max);
    } else if (label_scale < 0.1f) {
        lv_label_set_text_fmt(bar_min_label, "%.1f", scaled_min);
        lv_label_set_text_fmt(bar_max_label, "%.1f", scaled_max);
    } else {
        lv_label_set_text_fmt(bar_min_label, "%.0f", scaled_min);
        lv_label_set_text_fmt(bar_max_label, "%.0f", scaled_max);
    }

    // Update bar progress with higher resolution (0-500 for smoother movement)
    float numeric_value = atof(value);
    float bar_value = ((numeric_value - min_val) / (max_val - min_val)) * 500.0f;
    if (bar_value < 0) bar_value = 0;
    if (bar_value > 500) bar_value = 500;

    lv_bar_set_value(bar_widget, (int32_t)bar_value, LV_ANIM_ON);
}

// Main PID update function with metadata
void lvgl_ui_update_pid(const char *pid_name, const char *value,
                        const char *unit, float min_val, float max_val,
                        float label_scale, float needle_scale) {
    switch (current_pid_display_type) {
        case PID_DISPLAY_GAUGE:
            update_pid_gauge(pid_name, value, unit, min_val, max_val, label_scale, needle_scale);
            break;
        case PID_DISPLAY_NUMERIC:
            update_pid_numeric(pid_name, value, unit);
            break;
        case PID_DISPLAY_BAR:
            update_pid_bar(pid_name, value, unit, min_val, max_val, label_scale, needle_scale);
            break;
    }
}

// Helper functions
static const char* connection_status_to_string(connection_status_t status) {
    LOG_I(LVGL_TAG, "status: %d", status);
    switch (status) {
        case STATUS_SCANNING: return "Szukanie OBD2...";
        case STATUS_CONNECTING: return "Łączenie...";
        case STATUS_TESTING: return "Testowanie...";
        case STATUS_CONNECTED: return "Połączone";
        case STATUS_ERROR: return "Błąd połączenia";
        case STATUS_RECONNECTING: return "Ponowne łączenie...";
        default: return "Nieznany status";
    }
}


static void create_wifi_qr_screen(void) {
    if (wifi_qr_screen) {
        return;
    }
    
    LOG_I(LVGL_TAG, "Creating WiFi QR code screen");
    
    wifi_qr_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(wifi_qr_screen, lv_color_hex(0x000000), 0);
    
    // Title
    wifi_qr_title_label = lv_label_create(wifi_qr_screen);
    lv_label_set_text(wifi_qr_title_label, "WIFI");
    lv_obj_set_style_text_color(wifi_qr_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(wifi_qr_title_label, &lv_font_montserrat_28_pl, 0);
    lv_obj_align(wifi_qr_title_label, LV_ALIGN_TOP_MID, 0, 40);
    
    // QR Code widget
    wifi_qr_code = lv_qrcode_create(wifi_qr_screen);
    lv_obj_set_size(wifi_qr_code, 182, 182);
    lv_obj_align(wifi_qr_code, LV_ALIGN_CENTER, 0, 20);
    lv_obj_set_style_bg_color(wifi_qr_code, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_color(wifi_qr_code, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(wifi_qr_code, 2, 0);
    
    
    // Cancel button
    wifi_cancel_button = lv_btn_create(wifi_qr_screen);
    lv_obj_set_size(wifi_cancel_button, 100, 35);
    lv_obj_align(wifi_cancel_button, LV_ALIGN_BOTTOM_MID, 0, -20);
    lv_obj_set_style_bg_color(wifi_cancel_button, lv_color_hex(0xFF4444), 0);
    lv_obj_set_style_bg_color(wifi_cancel_button, lv_color_hex(0xFF6666), LV_STATE_PRESSED);
    
    lv_obj_t *cancel_label = lv_label_create(wifi_cancel_button);
    lv_label_set_text(cancel_label, "Anuluj");
    lv_obj_set_style_text_font(cancel_label, &lv_font_montserrat_20_pl, 0);
    lv_obj_set_style_text_color(cancel_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(cancel_label);
    
    // Add button event
    lv_obj_add_event_cb(wifi_cancel_button, wifi_cancel_button_event_cb, LV_EVENT_CLICKED, NULL);
    
    LOG_I(LVGL_TAG, "WiFi QR screen created successfully");
}

// Cancel button event handler
static void wifi_cancel_button_event_cb(lv_event_t * e) {
    LOG_I(LVGL_TAG, "WiFi QR cancel button pressed");
    
    if (wifi_cancel_callback_func) {
        wifi_cancel_callback_func();
    }
}
    
// Public function to show WiFi QR screen
void show_wifi_qr_screen(const char* ssid, const char* password, 
                                 const char* qr_content, void (*cancel_callback)(void)) {
    LOG_I(LVGL_TAG, "Showing WiFi QR screen");
    LOG_I(LVGL_TAG, "SSID: %s", ssid);
    LOG_I(LVGL_TAG, "Password: %s", password);
    LOG_I(LVGL_TAG, "QR Content: %s", qr_content);
    
    // Store cancel callback
    wifi_cancel_callback_func = cancel_callback;
    
    // Update QR code
        if (wifi_qr_code && qr_content) {
        lv_qrcode_set_size(wifi_qr_code, 180);
        lv_qrcode_update(wifi_qr_code, qr_content, strlen(qr_content));
    }
    
    // Switch to WiFi QR screen
    transition_to_screen(SCREEN_WIFI_QR);
}

static void create_web_qr_screen(void) {
    if (web_qr_screen) {
        return;
    }
    
    LOG_I(LVGL_TAG, "Creating Web QR code screen");
    
    web_qr_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(web_qr_screen, lv_color_hex(0x000000), 0);
    
    // Title
    web_qr_title_label = lv_label_create(web_qr_screen);
    lv_label_set_text(web_qr_title_label, "WWW");
    lv_obj_set_style_text_color(web_qr_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(web_qr_title_label, &lv_font_montserrat_28_pl, 0);
    lv_obj_align(web_qr_title_label, LV_ALIGN_TOP_MID, 0, 40);
    
    // QR Code widget
    web_qr_code = lv_qrcode_create(web_qr_screen);
    lv_obj_set_size(web_qr_code, 182, 182);
    lv_obj_align(web_qr_code, LV_ALIGN_CENTER, 0, 20);
    lv_obj_set_style_bg_color(web_qr_code, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_color(web_qr_code, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_width(web_qr_code, 2, 0);
    
    
    
    // Exit button
    web_exit_button = lv_btn_create(web_qr_screen);
    lv_obj_set_size(web_exit_button, 100, 35);
    lv_obj_align(web_exit_button, LV_ALIGN_BOTTOM_MID, 0, -20);
    lv_obj_set_style_bg_color(web_exit_button, lv_color_hex(0xFF4444), 0);
    lv_obj_set_style_bg_color(web_exit_button, lv_color_hex(0xFF6666), LV_STATE_PRESSED);
    
    lv_obj_t *exit_label = lv_label_create(web_exit_button);
    lv_label_set_text(exit_label, "Anuluj");
    lv_obj_set_style_text_font(exit_label, &lv_font_montserrat_20_pl, 0);
    lv_obj_set_style_text_color(exit_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_center(exit_label);
    
    // Add button event
    lv_obj_add_event_cb(web_exit_button, web_cancel_button_event_cb, LV_EVENT_CLICKED, NULL);
    
    LOG_I(LVGL_TAG, "Web QR screen created successfully");
}

// Exit button event handler for web QR screen
static void web_cancel_button_event_cb(lv_event_t * e) {
    LOG_I(LVGL_TAG, "Web QR exit button pressed");
    
    if (web_exit_callback_func) {
        web_exit_callback_func();
    }
}

void show_web_qr_screen(const char* url, void (*exit_callback)(void)) {
    LOG_I(LVGL_TAG, "Showing Web QR screen");
    LOG_I(LVGL_TAG, "URL: %s", url);
    
    // Store exit callback
    web_exit_callback_func = exit_callback;
    
    // Update QR code with URL
    if (web_qr_code && url) {
        lv_qrcode_set_size(web_qr_code, 180);
        lv_qrcode_update(web_qr_code, url, strlen(url));
    }
    
    // Update URL label
    if (web_url_label && url) {
        lv_label_set_text(web_url_label, url);
    }
    
    // Switch to Web QR screen
    transition_to_screen(SCREEN_WEB_QR);
}

// =============================================================================
// DEMO MODE SCREEN
// =============================================================================

static void create_demo_screen(void) {
    if (demo_screen) {
        return;
    }
    demo_screen = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(demo_screen, lv_color_hex(0x000000), 0);

    // Title "DEMO MODE" at top
    demo_title_label = lv_label_create(demo_screen);
    lv_label_set_text(demo_title_label, "DEMO MODE");
    lv_obj_set_style_text_color(demo_title_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(demo_title_label, &lv_font_montserrat_24_pl, 0);
    lv_obj_align(demo_title_label, LV_ALIGN_TOP_MID, 0, 30);

    // Progress label "PID 47/220"
    demo_progress_label = lv_label_create(demo_screen);
    lv_label_set_text(demo_progress_label, "PID 0/0");
    lv_obj_set_style_text_color(demo_progress_label, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(demo_progress_label, &lv_font_montserrat_18_pl, 0);
    lv_obj_align(demo_progress_label, LV_ALIGN_TOP_MID, 0, 65);

    // PID name label
    demo_pid_name_label = lv_label_create(demo_screen);
    lv_label_set_text(demo_pid_name_label, "---");
    lv_obj_set_style_text_color(demo_pid_name_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(demo_pid_name_label, &lv_font_montserrat_20_pl, 0);
    lv_obj_set_width(demo_pid_name_label, 300);
    lv_obj_set_style_text_align(demo_pid_name_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(demo_pid_name_label, LV_LABEL_LONG_WRAP);
    lv_obj_align(demo_pid_name_label, LV_ALIGN_CENTER, 0, -40);

    // Large value label
    demo_value_label = lv_label_create(demo_screen);
    lv_label_set_text(demo_value_label, "---");
    lv_obj_set_style_text_color(demo_value_label, lv_color_hex(0xFA0000), 0);
    lv_obj_set_style_text_font(demo_value_label, &lv_font_montserrat_48_pl, 0);
    lv_obj_align(demo_value_label, LV_ALIGN_CENTER, 0, 20);

    // Unit label
    demo_unit_label = lv_label_create(demo_screen);
    lv_label_set_text(demo_unit_label, "");
    lv_obj_set_style_text_color(demo_unit_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(demo_unit_label, &lv_font_montserrat_24_pl, 0);
    lv_obj_align(demo_unit_label, LV_ALIGN_CENTER, 0, 65);

    // Request counter "Request 2/3"
    demo_request_label = lv_label_create(demo_screen);
    lv_label_set_text(demo_request_label, "Request 0/3");
    lv_obj_set_style_text_color(demo_request_label, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(demo_request_label, &lv_font_montserrat_16_pl, 0);
    lv_obj_align(demo_request_label, LV_ALIGN_BOTTOM_MID, 0, -55);

    // Hint label at bottom
    demo_hint_label = lv_label_create(demo_screen);
    lv_label_set_text(demo_hint_label, "Przytrzymaj aby zatrzymać");
    lv_obj_set_style_text_color(demo_hint_label, lv_color_hex(0x666666), 0);
    lv_obj_set_style_text_font(demo_hint_label, &lv_font_montserrat_14_pl, 0);
    lv_obj_align(demo_hint_label, LV_ALIGN_BOTTOM_MID, 0, -25);

    LOG_I(LVGL_TAG, "Demo screen created successfully");
}

void show_demo_screen(void) {
    LOG_I(LVGL_TAG, "Showing demo screen");
    transition_to_screen(SCREEN_DEMO_MODE);
}

void update_demo_screen(const char *pid_name, const char *value, const char *unit,
                        size_t current_pid, size_t total_pids, uint8_t request_num) {
    if (!demo_screen) return;
    if (current_screen_type != SCREEN_DEMO_MODE) return;

    // Update progress "PID 47/220"
    if (demo_progress_label) {
        char progress_text[32];
        snprintf(progress_text, sizeof(progress_text), "PID %zu/%zu", current_pid + 1, total_pids);
        lv_label_set_text(demo_progress_label, progress_text);
    }

    // Update PID name
    if (demo_pid_name_label && pid_name) {
        lv_label_set_text(demo_pid_name_label, pid_name);
    }

    // Update value
    if (demo_value_label) {
        lv_label_set_text(demo_value_label, value ? value : "---");
    }

    // Update unit
    if (demo_unit_label) {
        lv_label_set_text(demo_unit_label, unit ? unit : "");
    }

    // Update request counter "Request 2/3"
    if (demo_request_label) {
        char request_text[32];
        snprintf(request_text, sizeof(request_text), "Request %u/%d", request_num, DEMO_REQUESTS_PER_PID);
        lv_label_set_text(demo_request_label, request_text);
    }
}