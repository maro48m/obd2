#include "lvgl.h"
#include "esp_log.h"
#include "lvgl_ui.h"
#include "main.h"

static const char *LVGL_TAG = "LVGL";
static lv_obj_t *screen2 = NULL;
static lv_obj_t *status_label = NULL;
static lv_obj_t *pid_label = NULL;

void init_screen() {
    if (screen2 != NULL) return;
    
    screen2 = lv_obj_create(NULL);
    lv_obj_set_style_text_color(screen2, lv_color_hex(0xFFFFFF), 0);  // Blue for status
    
   
    // Create PID data label (center of screen)
    pid_label = lv_label_create(screen2);
    lv_obj_set_width(pid_label, 300);
    lv_obj_set_style_text_align(pid_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(pid_label);
    lv_obj_set_style_text_color(pid_label, lv_color_hex(0x000000), 0);  // Black for PID data
    lv_obj_set_style_text_font(pid_label, &lv_font_montserrat_20, 0);
    lv_label_set_text(pid_label, "");
    
    lv_scr_load(screen2);
}

void lvgl_ui_update_pid(const char *pid_name, const char *value) {
    if (pid_label != NULL) {
        lv_label_set_text_fmt(pid_label, "%s: %s", pid_name, value);
    }
}