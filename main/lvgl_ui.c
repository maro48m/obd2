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
static lv_obj_t *btn2 = NULL;
static lv_obj_t *btn3 = NULL;
static lv_obj_t *arc = NULL;
lv_obj_t * label = NULL;
int screen_num = 0;
int gauge = 0;
int gauge_change = -1;

void init_screen2()
{
    if  (screen2 != NULL)
      return;
    screen2 = lv_obj_create(NULL);
    label = lv_label_create(screen2);
  
    lv_obj_set_width(label, 100);

    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(label);
    lv_obj_set_style_text_color(label, lv_color_hex(0x000000), 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_label_set_text_fmt(label, "aaaa");
    lv_scr_load(screen2);
}