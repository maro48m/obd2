#ifndef LV_CONF_H
#define LV_CONF_H

// LVGL configuration

// Enable UTF-8 encoding for Polish characters
#define LV_TXT_ENC LV_TXT_ENC_UTF8

// Declare custom Polish fonts
#define LV_FONT_CUSTOM_DECLARE \
    LV_FONT_DECLARE(lv_font_montserrat_12_pl) \
    LV_FONT_DECLARE(lv_font_montserrat_14_pl) \
    LV_FONT_DECLARE(lv_font_montserrat_16_pl) \
    LV_FONT_DECLARE(lv_font_montserrat_18_pl) \
    LV_FONT_DECLARE(lv_font_montserrat_20_pl) \
    LV_FONT_DECLARE(lv_font_montserrat_24_pl) \
    LV_FONT_DECLARE(lv_font_montserrat_28_pl) \
    LV_FONT_DECLARE(lv_font_montserrat_32_pl) \
    LV_FONT_DECLARE(lv_font_montserrat_48_pl)

// Set default font to Polish-enabled version
#define LV_FONT_DEFAULT &lv_font_montserrat_14_pl

#endif // LV_CONF_H