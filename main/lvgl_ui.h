#ifndef LVGL_UI_H
#define LVGL_UI_H

#include "lvgl.h"
#include "types.h"           // Include common types
#include "ui_types.h"        // Include UI-specific types

// Custom large numeric font declarations
LV_FONT_DECLARE(lv_font_montserrat_96_numeric);

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// GLOBAL SCREEN VARIABLES
// =============================================================================

extern int screen_num;
extern int screen_off_tick;
extern int gauge;
extern int gauge_change;
extern screen_type_t current_screen_type;
extern pid_display_type_t current_pid_display_type;

// =============================================================================
// CORE UI FUNCTIONS
// =============================================================================

void init_screen();
void lvgl_ui_update_pid(const char *pid_name, const char *value,
                        const char *unit, float min_val, float max_val,
                        float label_scale, float needle_scale);

// =============================================================================
// SCREEN MANAGEMENT FUNCTIONS
// =============================================================================

void show_connection_info_screen(connection_status_t status, const char* device_name, const char* details);
void show_no_device_screen(no_device_reason_t reason, const char* error_message);
void show_pid_display_screen(pid_display_type_t display_type);
void show_settings_screen(void);
void show_wifi_qr_screen(const char* ssid, const char* password, 
                                 const char* qr_content, void (*cancel_callback)(void));
void show_web_qr_screen(const char* url, void (*exit_callback)(void));

// =============================================================================
// DEMO MODE SCREEN FUNCTIONS
// =============================================================================

void show_demo_screen(void);
void update_demo_screen(const char *pid_name, const char *value, const char *unit,
                        size_t current_pid, size_t total_pids, uint8_t request_num);

// =============================================================================
// PID UPDATE FUNCTIONS FOR SPECIFIC DISPLAY TYPES
// =============================================================================

void update_pid_gauge(const char *pid_name, const char *value, const char *unit,
                     float min_val, float max_val, float label_scale, float needle_scale);
void update_pid_numeric(const char *pid_name, const char *value, const char *unit);
void update_pid_bar(const char *pid_name, const char *value, const char *unit,
                   float min_val, float max_val, float label_scale, float needle_scale);

// =============================================================================
// SCREEN TRANSITION FUNCTIONS
// =============================================================================

void transition_to_screen(screen_type_t screen_type);

#ifdef __cplusplus
} /*extern "C"*/
#endif

#endif /*LVGL_UI_H*/