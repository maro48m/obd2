#ifndef UI_TYPES_H
#define UI_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include "types.h"

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// UI SCREEN TYPES
// =============================================================================

// Screen types
typedef enum {
    SCREEN_CONNECTION_INFO,
    SCREEN_NO_DEVICE,
    SCREEN_PID_GAUGE,
    SCREEN_PID_NUMERIC,
    SCREEN_PID_BAR,
    SCREEN_WIFI_QR,
    SCREEN_WEB_QR,
    SCREEN_DEMO_MODE
} screen_type_t;

// No device screen reasons
typedef enum {
    NO_DEVICE_REASON_NO_OBD,      // No OBD2 device found
    NO_DEVICE_REASON_NO_PIDS      // No PIDs configured
} no_device_reason_t;


// =============================================================================
// TOUCH AND INPUT STRUCTURES
// =============================================================================

// Long press detection state
typedef struct {
    bool is_pressed;
    uint32_t press_start_time;
    uint32_t last_touch_time;
    bool long_press_triggered;
    bool config_operation_pending;
    bool demo_mode_pending;         // 5 second long press for demo mode

    // Swipe detection fields
    int16_t press_start_x;
    int16_t press_start_y;
    int16_t last_x;
    int16_t last_y;
    bool swipe_detected;
} touch_state_t;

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

typedef struct {
    bool pending;
    screen_type_t target_screen;
    connection_status_t status;
    char device_name[64];
    char details[128];
    char error_message[128];
    uint32_t timestamp;
} deferred_transition_t;


// UI command types
typedef enum {
    UI_CMD_UPDATE_CONNECTION_STATUS,
    UI_CMD_SHOW_PID_SCREEN,
    UI_CMD_UPDATE_PID_VALUE,
    UI_CMD_SHOW_NO_DEVICE_SCREEN,
    UI_CMD_SHOW_CONNECTION_INFO,
    UI_CMD_SHOW_WIFI_AP_SCREEN,
    UI_CMD_SHOW_WEB_QR_SCREEN
} ui_command_type_t;

// UI command structure
typedef struct {
    ui_command_type_t cmd_type;
    union {
        struct {
            connection_status_t status;
            char device_name[64];
            char details[128];
        } connection_info;
        struct {
            pid_display_type_t mode;
        } pid_screen;
        struct {
            char name[32];
            char value[32];
            char unit[16];              // "rpm", "°C", "%", etc.
            float min_value;            // For gauge/bar range
            float max_value;            // For gauge/bar range
            float label_scale_factor;   // For gauge label scaling (e.g., 0.001 = x1000)
            float needle_scale_factor;  // For needle positioning (e.g., 0.1 = x10)
        } pid_value;
        struct {
            no_device_reason_t reason;
            char message[128];
        } no_device;
        struct {
            char url[256];
        } web_qr;
    } data;
} ui_command_t;

// =============================================================================
// UI CONFIGURATION CONSTANTS
// =============================================================================

#ifdef __cplusplus
}
#endif

#endif // UI_TYPES_H