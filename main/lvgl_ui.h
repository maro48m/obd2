#ifndef LVGL_UI_H
#define LVGL_UI_H

#include "lvgl.h"
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

// Screen types
typedef enum {
    SCREEN_CONNECTION_INFO,
    SCREEN_NO_DEVICE,
    SCREEN_PID_GAUGE,
    SCREEN_PID_NUMERIC,
    SCREEN_PID_BAR,
    SCREEN_SETTINGS
} screen_type_t;

// PID display types
typedef enum {
    PID_DISPLAY_GAUGE,
    PID_DISPLAY_NUMERIC,
    PID_DISPLAY_BAR
} pid_display_type_t;

// Global screen variables
extern int screen_num;
extern int screen_off_tick;
extern int gauge;
extern int gauge_change;
extern screen_type_t current_screen_type;
extern pid_display_type_t current_pid_display_type;

// Core UI functions
void init_screen();
void lvgl_ui_update_pid(const char *pid_name, const char *value);

// Screen management functions
void show_connection_info_screen(connection_status_t status, const char* device_name, const char* details);
void show_no_device_screen(const char* error_message);
void show_pid_display_screen(pid_display_type_t display_type);
void show_settings_screen(void);

// PID update functions for specific display types
void update_pid_gauge(const char *pid_name, const char *value, float min_val, float max_val);
void update_pid_numeric(const char *pid_name, const char *value, const char *unit);
void update_pid_bar(const char *pid_name, const char *value, float min_val, float max_val);

// Settings screen functions
void generate_qr_code_for_settings(void);
void handle_settings_interaction(void);

// Screen transition functions
void transition_to_screen(screen_type_t screen_type);
void cleanup_current_screen(void);

#ifdef __cplusplus
} /*extern "C"*/
#endif

#endif /*LVGL_UI_H*/