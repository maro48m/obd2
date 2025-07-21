#include "lvgl.h"
#include "esp_log.h"
#include "lvgl_ui.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

static const char *LVGL_TAG = "LVGL_UI";

// Global screen objects
static lv_obj_t *current_screen = NULL;
static lv_obj_t *connection_screen = NULL;
static lv_obj_t *no_device_screen = NULL;
static lv_obj_t *pid_gauge_screen = NULL;
static lv_obj_t *pid_numeric_screen = NULL;
static lv_obj_t *pid_bar_screen = NULL;
static lv_obj_t *settings_screen = NULL;

// Current screen tracking
screen_type_t current_screen_type = SCREEN_CONNECTION_INFO;
pid_display_type_t current_pid_display_type = PID_DISPLAY_NUMERIC;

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

// PID Numeric screen widgets
static lv_obj_t *numeric_title_label = NULL;
static lv_obj_t *numeric_value_label = NULL;
static lv_obj_t *numeric_unit_label = NULL;

// PID Bar screen widgets
static lv_obj_t *bar_title_label = NULL;
static lv_obj_t *bar_widget = NULL;
static lv_obj_t *bar_value_label = NULL;
static lv_obj_t *bar_range_label = NULL;

// Settings screen widgets
static lv_obj_t *settings_title_label = NULL;
static lv_obj_t *settings_qr_label = NULL;
static lv_obj_t *settings_instructions_label = NULL;

// Forward declarations
static void create_connection_screen(void);
static void create_no_device_screen(void);
static void create_pid_gauge_screen(void);
static void create_pid_numeric_screen(void);
static void create_pid_bar_screen(void);
static void create_settings_screen(void);
static const char* connection_status_to_string(connection_status_t status);

void init_screen() {
    ESP_LOGI(LVGL_TAG, "Initializing LVGL UI system");
    
    // FIXED: Force creation of connection screen on startup
    cleanup_current_screen();
    create_connection_screen();
    
    // Set initial status
    show_connection_info_screen(STATUS_SCANNING, NULL, "Starting up...");
    
    ESP_LOGI(LVGL_TAG, "UI initialized with connection screen");
}

void cleanup_current_screen(void) {
    if (current_screen != NULL) {
        lv_obj_del(current_screen);
        current_screen = NULL;
    }
    
    // Reset all screen pointers
    connection_screen = NULL;
    no_device_screen = NULL;
    pid_gauge_screen = NULL;
    pid_numeric_screen = NULL;
    pid_bar_screen = NULL;
    settings_screen = NULL;
}

void transition_to_screen(screen_type_t screen_type) {
    ESP_LOGI(LVGL_TAG, "Transitioning to screen type: %d", screen_type);
    
    cleanup_current_screen();
    current_screen_type = screen_type;
    
    switch (screen_type) {
        case SCREEN_CONNECTION_INFO:
            create_connection_screen();
            break;
        case SCREEN_NO_DEVICE:
            create_no_device_screen();
            break;
        case SCREEN_PID_GAUGE:
            create_pid_gauge_screen();
            break;
        case SCREEN_PID_NUMERIC:
            create_pid_numeric_screen();
            break;
        case SCREEN_PID_BAR:
            create_pid_bar_screen();
            break;
        case SCREEN_SETTINGS:
            create_settings_screen();
            break;
    }
}

static void create_connection_screen(void) {
    connection_screen = lv_obj_create(NULL);
    current_screen = connection_screen;
    lv_obj_set_style_bg_color(connection_screen, lv_color_hex(0x1E1E1E), 0);
    
    // Title
    lv_obj_t *title = lv_label_create(connection_screen);
    lv_label_set_text(title, "OBD2 Scanner");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 20);
    
    // Spinner for activity indication
    connection_spinner = lv_spinner_create(connection_screen);
    lv_obj_set_size(connection_spinner, 60, 60);
    lv_obj_align(connection_spinner, LV_ALIGN_CENTER, 0, -40);
    lv_obj_set_style_arc_color(connection_spinner, lv_color_hex(0x00A8FF), 0);
    
    // Status label
    connection_status_label = lv_label_create(connection_screen);
    lv_obj_set_style_text_color(connection_status_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(connection_status_label, &lv_font_montserrat_18, 0);
    lv_obj_align(connection_status_label, LV_ALIGN_CENTER, 0, 20);
    lv_label_set_text(connection_status_label, "Initializing...");
    
    // Device label
    connection_device_label = lv_label_create(connection_screen);
    lv_obj_set_style_text_color(connection_device_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(connection_device_label, &lv_font_montserrat_14, 0);
    lv_obj_align(connection_device_label, LV_ALIGN_CENTER, 0, 50);
    lv_label_set_text(connection_device_label, "");
    
    // Details label
    connection_details_label = lv_label_create(connection_screen);
    lv_obj_set_style_text_color(connection_details_label, lv_color_hex(0xAAAAAA), 0);
    lv_obj_set_style_text_font(connection_details_label, &lv_font_montserrat_12, 0);
    lv_obj_align(connection_details_label, LV_ALIGN_BOTTOM_MID, 0, -20);
    lv_label_set_text(connection_details_label, "");
    
    lv_scr_load(connection_screen);
}

static void create_no_device_screen(void) {
    no_device_screen = lv_obj_create(NULL);
    current_screen = no_device_screen;
    lv_obj_set_style_bg_color(no_device_screen, lv_color_hex(0x2D1B1B), 0);
    
    // Error icon (using text)
    lv_obj_t *error_icon = lv_label_create(no_device_screen);
    lv_label_set_text(error_icon, LV_SYMBOL_WARNING);
    lv_obj_set_style_text_color(error_icon, lv_color_hex(0xFF4444), 0);
    lv_obj_set_style_text_font(error_icon, &lv_font_montserrat_48, 0);
    lv_obj_align(error_icon, LV_ALIGN_CENTER, 0, -60);
    
    // Title
    no_device_title_label = lv_label_create(no_device_screen);
    lv_label_set_text(no_device_title_label, "No Device Found");
    lv_obj_set_style_text_color(no_device_title_label, lv_color_hex(0xFF4444), 0);
    lv_obj_set_style_text_font(no_device_title_label, &lv_font_montserrat_20, 0);
    lv_obj_align(no_device_title_label, LV_ALIGN_CENTER, 0, -10);
    
    // Message
    no_device_message_label = lv_label_create(no_device_screen);
    lv_obj_set_style_text_color(no_device_message_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(no_device_message_label, &lv_font_montserrat_14, 0);
    lv_obj_set_width(no_device_message_label, 280);
    lv_obj_set_style_text_align(no_device_message_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(no_device_message_label, LV_LABEL_LONG_WRAP);
    lv_obj_align(no_device_message_label, LV_ALIGN_CENTER, 0, 30);
    
    // Retry instruction
    no_device_retry_label = lv_label_create(no_device_screen);
    lv_label_set_text(no_device_retry_label, "Touch to retry scan");
    lv_obj_set_style_text_color(no_device_retry_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(no_device_retry_label, &lv_font_montserrat_12, 0);
    lv_obj_align(no_device_retry_label, LV_ALIGN_BOTTOM_MID, 0, -20);
    
    lv_scr_load(no_device_screen);
}

static void create_pid_gauge_screen(void) {
    pid_gauge_screen = lv_obj_create(NULL);
    current_screen = pid_gauge_screen;
    lv_obj_set_style_bg_color(pid_gauge_screen, lv_color_hex(0x000000), 0);
    
    // Title
    gauge_title_label = lv_label_create(pid_gauge_screen);
    lv_obj_set_style_text_color(gauge_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(gauge_title_label, &lv_font_montserrat_16, 0);
    lv_obj_align(gauge_title_label, LV_ALIGN_TOP_MID, 0, 10);
    lv_label_set_text(gauge_title_label, "PID Data");
    
    // Scale (gauge) widget - LVGL v9
    gauge_scale = lv_scale_create(pid_gauge_screen);
    lv_obj_set_size(gauge_scale, 200, 200);
    lv_obj_align(gauge_scale, LV_ALIGN_CENTER, 0, -20);
    
    // Configure scale properties
    lv_scale_set_mode(gauge_scale, LV_SCALE_MODE_ROUND_OUTER);
    lv_scale_set_range(gauge_scale, 0, 6000);
    lv_scale_set_total_tick_count(gauge_scale, 11);
    lv_scale_set_major_tick_every(gauge_scale, 5);
    
    // Style the scale - using correct LVGL v9 parts
    lv_obj_set_style_arc_color(gauge_scale, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_set_style_arc_width(gauge_scale, 4, LV_PART_MAIN);
    lv_obj_set_style_text_color(gauge_scale, lv_color_hex(0xFFFFFF), LV_PART_ITEMS);
    lv_obj_set_style_line_color(gauge_scale, lv_color_hex(0x00A8FF), LV_PART_INDICATOR);
    lv_obj_set_style_line_width(gauge_scale, 6, LV_PART_INDICATOR);
    
    // Create a simple arc as needle indicator
    gauge_needle = lv_arc_create(gauge_scale);
    lv_obj_set_size(gauge_needle, 160, 160);
    lv_obj_center(gauge_needle);
    lv_arc_set_range(gauge_needle, 0, 6000);
    lv_arc_set_value(gauge_needle, 0);
    lv_arc_set_bg_angles(gauge_needle, 135, 45);  // 270 degree range
    lv_obj_set_style_arc_width(gauge_needle, 8, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(gauge_needle, lv_color_hex(0xFF0000), LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(gauge_needle, 0, LV_PART_MAIN);  // Hide background arc
    
    // Value label
    gauge_value_label = lv_label_create(pid_gauge_screen);
    lv_obj_set_style_text_color(gauge_value_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(gauge_value_label, &lv_font_montserrat_24, 0);
    lv_obj_align(gauge_value_label, LV_ALIGN_CENTER, 0, 60);
    lv_label_set_text(gauge_value_label, "-- --");
    
    lv_scr_load(pid_gauge_screen);
}

static void create_pid_numeric_screen(void) {
    pid_numeric_screen = lv_obj_create(NULL);
    current_screen = pid_numeric_screen;
    lv_obj_set_style_bg_color(pid_numeric_screen, lv_color_hex(0x1A1A1A), 0);
    
    // Title
    numeric_title_label = lv_label_create(pid_numeric_screen);
    lv_obj_set_style_text_color(numeric_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(numeric_title_label, &lv_font_montserrat_18, 0);
    lv_obj_align(numeric_title_label, LV_ALIGN_TOP_MID, 0, 30);
    lv_label_set_text(numeric_title_label, "PID Data");
    
    // Large numeric value
    numeric_value_label = lv_label_create(pid_numeric_screen);
    lv_obj_set_style_text_color(numeric_value_label, lv_color_hex(0x00FF88), 0);
    lv_obj_set_style_text_font(numeric_value_label, &lv_font_montserrat_48, 0);
    lv_obj_align(numeric_value_label, LV_ALIGN_CENTER, 0, -20);
    lv_label_set_text(numeric_value_label, "---");
    
    // Unit label
    numeric_unit_label = lv_label_create(pid_numeric_screen);
    lv_obj_set_style_text_color(numeric_unit_label, lv_color_hex(0xAAAAA), 0);
    lv_obj_set_style_text_font(numeric_unit_label, &lv_font_montserrat_20, 0);
    lv_obj_align(numeric_unit_label, LV_ALIGN_CENTER, 0, 40);
    lv_label_set_text(numeric_unit_label, "");
    
    lv_scr_load(pid_numeric_screen);
}

static void create_pid_bar_screen(void) {
    pid_bar_screen = lv_obj_create(NULL);
    current_screen = pid_bar_screen;
    lv_obj_set_style_bg_color(pid_bar_screen, lv_color_hex(0x0F1419), 0);
    
    // Title
    bar_title_label = lv_label_create(pid_bar_screen);
    lv_obj_set_style_text_color(bar_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(bar_title_label, &lv_font_montserrat_18, 0);
    lv_obj_align(bar_title_label, LV_ALIGN_TOP_MID, 0, 20);
    lv_label_set_text(bar_title_label, "PID Data");
    
    // Progress bar
    bar_widget = lv_bar_create(pid_bar_screen);
    lv_obj_set_size(bar_widget, 280, 40);
    lv_obj_align(bar_widget, LV_ALIGN_CENTER, 0, -30);
    lv_obj_set_style_bg_color(bar_widget, lv_color_hex(0x333333), LV_PART_MAIN);
    lv_obj_set_style_bg_color(bar_widget, lv_color_hex(0x00A8FF), LV_PART_INDICATOR);
    lv_bar_set_range(bar_widget, 0, 100);
    lv_bar_set_value(bar_widget, 0, LV_ANIM_OFF);
    
    // Current value label
    bar_value_label = lv_label_create(pid_bar_screen);
    lv_obj_set_style_text_color(bar_value_label, lv_color_hex(0x00A8FF), 0);
    lv_obj_set_style_text_font(bar_value_label, &lv_font_montserrat_24, 0);
    lv_obj_align(bar_value_label, LV_ALIGN_CENTER, 0, 20);
    lv_label_set_text(bar_value_label, "-- --");
    
    // Range label
    bar_range_label = lv_label_create(pid_bar_screen);
    lv_obj_set_style_text_color(bar_range_label, lv_color_hex(0xAAAAA), 0);
    lv_obj_set_style_text_font(bar_range_label, &lv_font_montserrat_12, 0);
    lv_obj_align(bar_range_label, LV_ALIGN_BOTTOM_MID, 0, -20);
    lv_label_set_text(bar_range_label, "Range: 0 - 100");
    
    lv_scr_load(pid_bar_screen);
}

static void create_settings_screen(void) {
    settings_screen = lv_obj_create(NULL);
    current_screen = settings_screen;
    lv_obj_set_style_bg_color(settings_screen, lv_color_hex(0x2A1A4A), 0);
    
    // Title
    settings_title_label = lv_label_create(settings_screen);
    lv_label_set_text(settings_title_label, "Settings & Configuration");
    lv_obj_set_style_text_color(settings_title_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(settings_title_label, &lv_font_montserrat_16, 0);
    lv_obj_align(settings_title_label, LV_ALIGN_TOP_MID, 0, 20);
    
    // QR Code placeholder (simplified representation)
    settings_qr_label = lv_label_create(settings_screen);
    lv_label_set_text(settings_qr_label, 
        "█████████████████████\n"
        "█ ▄▄▄▄▄ █▀▄█▄ ▄▄▄▄▄ █\n"
        "█ █   █ █▄▀▄▀ █   █ █\n"
        "█ █▄▄▄█ █▄█▀▄ █▄▄▄█ █\n"
        "█▄▄▄▄▄▄▄█ ▀ █▄▄▄▄▄▄▄█\n"
        "█▀█▄█▄▄▄▄█▄▄▄▀▀█▄▀▄██\n"
        "█▄  ▄█▄██ ▀▄▄▄ ▄▄▄▄▄█\n"
        "█▄▄▄▄▄▄▄█▄█▄█▄▄▄▄▄▄▄█\n"
        "█████████████████████");
    lv_obj_set_style_text_color(settings_qr_label, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(settings_qr_label, &lv_font_unscii_8, 0);
    lv_obj_align(settings_qr_label, LV_ALIGN_CENTER, 0, -10);
    
    // Instructions
    settings_instructions_label = lv_label_create(settings_screen);
    lv_label_set_text(settings_instructions_label, 
        "Scan QR code to configure\n"
        "WiFi, PID settings, and more\n\n"
        "Touch anywhere to return");
    lv_obj_set_style_text_color(settings_instructions_label, lv_color_hex(0xCCCCCC), 0);
    lv_obj_set_style_text_font(settings_instructions_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(settings_instructions_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(settings_instructions_label, LV_ALIGN_BOTTOM_MID, 0, -20);
    
    lv_scr_load(settings_screen);
}

// Screen transition functions
void show_connection_info_screen(connection_status_t status, const char* device_name, const char* details) {
    if (current_screen_type != SCREEN_CONNECTION_INFO) {
        transition_to_screen(SCREEN_CONNECTION_INFO);
    }
    
    if (connection_status_label) {
        lv_label_set_text(connection_status_label, connection_status_to_string(status));
    }
    
    if (connection_device_label && device_name) {
        lv_label_set_text(connection_device_label, device_name);
    }
    
    if (connection_details_label && details) {
        lv_label_set_text(connection_details_label, details);
    }
}

void show_no_device_screen(const char* error_message) {
    if (current_screen_type != SCREEN_NO_DEVICE) {
        transition_to_screen(SCREEN_NO_DEVICE);
    }
    
    if (no_device_message_label && error_message) {
        lv_label_set_text(no_device_message_label, error_message);
    }
}

void show_pid_display_screen(pid_display_type_t display_type) {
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

void show_settings_screen(void) {
    if (current_screen_type != SCREEN_SETTINGS) {
        transition_to_screen(SCREEN_SETTINGS);
    }
}

// PID update functions
void update_pid_gauge(const char *pid_name, const char *value, float min_val, float max_val) {
    if (!gauge_title_label || !gauge_value_label || !gauge_scale || !gauge_needle) return;
    
    lv_label_set_text(gauge_title_label, pid_name);
    lv_label_set_text(gauge_value_label, value);
    
    // Update gauge needle position
    float numeric_value = atof(value);
    float percentage = ((numeric_value - min_val) / (max_val - min_val)) * 100.0f;
    if (percentage < 0) percentage = 0;
    if (percentage > 100) percentage = 100;
    
    // Update the arc needle position
    lv_arc_set_value(gauge_needle, (int32_t)percentage);
}

void update_pid_numeric(const char *pid_name, const char *value, const char *unit) {
    if (!numeric_title_label || !numeric_value_label || !numeric_unit_label) return;
    
    lv_label_set_text(numeric_title_label, pid_name);
    lv_label_set_text(numeric_value_label, value);
    lv_label_set_text(numeric_unit_label, unit ? unit : "");
}

void update_pid_bar(const char *pid_name, const char *value, float min_val, float max_val) {
    if (!bar_title_label || !bar_value_label || !bar_widget || !bar_range_label) return;
    
    lv_label_set_text(bar_title_label, pid_name);
    lv_label_set_text_fmt(bar_value_label, "%s", value);
    lv_label_set_text_fmt(bar_range_label, "Range: %.0f - %.0f", min_val, max_val);
    
    // Update bar progress
    float numeric_value = atof(value);
    float percentage = ((numeric_value - min_val) / (max_val - min_val)) * 100.0f;
    if (percentage < 0) percentage = 0;
    if (percentage > 100) percentage = 100;
    
    lv_bar_set_value(bar_widget, (int32_t)percentage, LV_ANIM_ON);
}

// Legacy compatibility function
void lvgl_ui_update_pid(const char *pid_name, const char *value) {
    switch (current_pid_display_type) {
        case PID_DISPLAY_GAUGE:
            update_pid_gauge(pid_name, value, 0.0f, 6000.0f);
            break;
        case PID_DISPLAY_NUMERIC:
            update_pid_numeric(pid_name, value, NULL);
            break;
        case PID_DISPLAY_BAR:
            update_pid_bar(pid_name, value, 0.0f, 100.0f);
            break;
    }
}

// Helper functions
static const char* connection_status_to_string(connection_status_t status) {
    switch (status) {
        case STATUS_SCANNING: return "Scanning for devices...";
        case STATUS_CONNECTING: return "Connecting to device...";
        case STATUS_TESTING: return "Testing connection...";
        case STATUS_CONNECTED: return "Connected";
        case STATUS_ERROR: return "Connection failed";
        default: return "Unknown status";
    }
}

void generate_qr_code_for_settings(void) {
    // This would generate a real QR code in a full implementation
    // For now, we'll use the placeholder QR code
    ESP_LOGI(LVGL_TAG, "QR code generated for settings access");
}

void handle_settings_interaction(void) {
    // Handle user interaction with settings screen
    ESP_LOGI(LVGL_TAG, "Settings screen interaction");
}