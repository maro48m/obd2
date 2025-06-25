#ifndef LVGL_UI_H
#define LVGL_UI_H

#include "lvgl.h"
extern int screen_num;
extern int screen_off_tick;
extern int gauge;
extern int gauge_change;

#ifdef __cplusplus
extern "C" {
#endif

void init_screen();
void lvgl_ui_update_status(const char *status);
void lvgl_ui_update_pid(const char *pid_name, const char *value);

#ifdef __cplusplus
} /*extern "C"*/
#endif

#endif /*LVGL_UI_H*/