/*
 * SPDX-FileCopyrightText: 2021-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

// This demo UI is adapted from LVGL official example: https://docs.lvgl.io/master/widgets/extra/meter.html#simple-meter

#include "lvgl.h"
#include "esp_log.h"
#include "lvgl_ui.h"
#include "main.h"

static const char *LVGL_TAG = "LVGL";
static lv_obj_t *screen2 = NULL;
static lv_obj_t *rpm_label = NULL;

void init_screen() {
    if (screen2 != NULL) return;
    screen2 = lv_obj_create(NULL);
    rpm_label = lv_label_create(screen2);
    lv_obj_set_width(rpm_label, 150);
    lv_obj_set_style_text_align(rpm_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(rpm_label);
    lv_obj_set_style_text_color(rpm_label, lv_color_hex(0x000000), 0);
    lv_obj_set_style_text_font(rpm_label, &lv_font_montserrat_20, 0);
    lv_label_set_text(rpm_label, "Waiting...");
    lv_scr_load(screen2);
}

void lvgl_ui_update_pid(const char *pid_name, const char *value) {
  lv_label_set_text_fmt(rpm_label, "%s: %s", pid_name, value);
}