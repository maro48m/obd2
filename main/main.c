#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "lvgl.h"
#include "esp_lcd_touch_cst816s.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "main.h"
#include "lvgl_ui.h"
#include "ble.h"
#include "obd2.h"
#include "elm327.h"
#ifdef USE_GC9A01
#include "esp_lcd_gc9a01.h"
#else
#include "esp_lcd_st77916.h"
#endif

static const char *TAG = "MAIN";
static bool wifi_initialized = false;

#define LVGL_TICK_RATE_MS 10
#define SCREEN_OFF_TIMEOUT 60

esp_lcd_touch_handle_t tp = NULL;
int screen_off_time = SCREEN_OFF_TIMEOUT;

bool lcd_notify_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *event_data, void *user_data) {
    lv_display_t *disp = (lv_display_t *)user_data;
    lv_display_flush_ready(disp);
    return false;
}

void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
    esp_lcd_panel_handle_t panel_handle = (esp_lcd_panel_handle_t)lv_display_get_user_data(disp);
    int x1 = area->x1;
    int x2 = area->x2;
    int y1 = area->y1;
    int y2 = area->y2;
    esp_lcd_panel_draw_bitmap(panel_handle, x1, y1, x2 + 1, y2 + 1, px_map);
}

void lvgl_port_update_callback(lv_display_t *disp) {
    esp_lcd_panel_handle_t panel_handle = (esp_lcd_panel_handle_t)lv_display_get_user_data(disp);
    lv_display_rotation_t rotation = lv_display_get_rotation(disp);

    switch (rotation) {
        case LV_DISPLAY_ROTATION_0:
            esp_lcd_panel_swap_xy(panel_handle, false);
            esp_lcd_panel_mirror(panel_handle, true, false);
            esp_lcd_touch_set_mirror_x(tp, false);
            esp_lcd_touch_set_mirror_y(tp, false);
            break;
        case LV_DISPLAY_ROTATION_90:
            esp_lcd_panel_swap_xy(panel_handle, true);
            esp_lcd_panel_mirror(panel_handle, true, true);
            esp_lcd_touch_set_mirror_x(tp, false);
            esp_lcd_touch_set_mirror_y(tp, false);
            break;
        case LV_DISPLAY_ROTATION_180:
            esp_lcd_panel_swap_xy(panel_handle, false);
            esp_lcd_panel_mirror(panel_handle, false, true);
            esp_lcd_touch_set_mirror_x(tp, false);
            esp_lcd_touch_set_mirror_y(tp, false);
            break;
        case LV_DISPLAY_ROTATION_270:
            esp_lcd_panel_swap_xy(panel_handle, true);
            esp_lcd_panel_mirror(panel_handle, false, false);
            esp_lcd_touch_set_mirror_x(tp, false);
            esp_lcd_touch_set_mirror_y(tp, false);
            break;
    }
}

void touch_lcd_cb(lv_indev_t *indev, lv_indev_data_t *data) {
    uint16_t x[1] = {0};
    uint16_t y[1] = {0};
    uint8_t count = 0;

    esp_lcd_touch_read_data((esp_lcd_touch_handle_t)lv_indev_get_user_data(indev));
    bool pressed = esp_lcd_touch_get_coordinates((esp_lcd_touch_handle_t)lv_indev_get_user_data(indev), x, y, NULL, &count, 1);

    if (pressed && count > 0) {
        data->point.x = x[0];
        data->point.y = y[0];
        ESP_LOGI(TAG, "Touch at: %d, %d", x[0], y[0]);
        data->state = LV_INDEV_STATE_PRESSED;
        if (screen_off_time == -9999) {
            screen_off_time = SCREEN_OFF_TIMEOUT;
            gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_ON_LEVEL);
        } else {
            screen_off_time = SCREEN_OFF_TIMEOUT;
        }
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

void lvgl_tick(void *arg) {
    lv_tick_inc(LVGL_TICK_RATE_MS);
}

lv_display_t *init_display()
{
    ESP_LOGI(TAG, "Initialize LVGL library");
    lv_init();

    // Create display object
    lv_display_t *disp = lv_display_create(LCD_H_RES, LCD_V_RES);

    ESP_LOGI(TAG, "Turn off LCD backlight");
    gpio_config_t bk_gpio_config = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << PIN_NUM_BK_LIGHT};
    ESP_ERROR_CHECK(gpio_config(&bk_gpio_config));

#ifdef USE_GC9A01

    ESP_LOGI(TAG, "Initialize SPI bus");
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * 80 * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG, "Install panel IO");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = PIN_NUM_LCD_CS,
        .dc_gpio_num = PIN_NUM_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_PIXEL_CLOCK_HZ,
        .trans_queue_depth = 10,
        .on_color_trans_done = notify_lvgl_flush_ready,
        .user_ctx = disp, // Will be set later
        .lcd_cmd_bits = LCD_CMD_BITS,
        .lcd_param_bits = LCD_PARAM_BITS};
    // Attach the LCD to the SPI bus

    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config, &io_handle));
    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = PIN_NUM_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };

    ESP_LOGI(TAG, "Install GC9A01 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_gc9a01(io_handle, &panel_config, &panel_handle));
#else

    ESP_LOGI(TAG, "Initialize QSPI bus");
    const spi_bus_config_t buscfg_qspi = ST77916_PANEL_BUS_QSPI_CONFIG(TFT_SCK,
                                                                       TFT_SDA0,
                                                                       TFT_SDA1,
                                                                       TFT_SDA2,
                                                                       TFT_SDA3,
                                                                       LCD_H_RES * 80 * sizeof(uint16_t));
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &buscfg_qspi, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG, "Install panel IO");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    const esp_lcd_panel_io_spi_config_t io_config_qspi = ST77916_PANEL_IO_QSPI_CONFIG(TFT_CS, lcd_notify_flush_ready, disp); // user_ctx will be set later
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config_qspi, &io_handle));

    ESP_LOGI(TAG, "Install ST77916 panel driver");
    esp_lcd_panel_handle_t panel_handle = NULL;
    st77916_vendor_config_t vendor_config = {
        // .init_cmds = lcd_init_cmds,         // Uncomment these line if use custom initialization commands
        // .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(ST77916_lcd_init_cmd_t),
        .flags = {
            .use_qspi_interface = 1,
        },
    };
    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = TFT_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR, // Implemented by LCD command `36h`
        .bits_per_pixel = 16,                       // Implemented by LCD command `3Ah` (16/18)
        .vendor_config = &vendor_config,
    };
    ESP_LOGI(TAG, "Install ST77916 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_st77916(io_handle, &panel_config, &panel_handle));

#endif

    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));

#ifdef USE_GC9A01
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, true, false));
#endif

    // user can flush pre-defined pattern to the screen before we turn on the screen or backlight
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    esp_lcd_panel_io_handle_t tp_io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_CST816S_CONFIG();

    ESP_LOGI(TAG, "Initialize I2C master bus");
    // New I2C master bus configuration
    i2c_master_bus_config_t i2c_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_HOST,
        .scl_io_num = TOUCH_PIN_NUM_I2C_SCL,
        .sda_io_num = TOUCH_PIN_NUM_I2C_SDA,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t i2c_bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &i2c_bus_handle));

    // Now use the bus handle with the LCD panel IO
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus_handle, &tp_io_config, &tp_io_handle));

    esp_lcd_touch_config_t tp_cfg = {
        .x_max = LCD_H_RES,
        .y_max = LCD_V_RES,
        .rst_gpio_num = TOUCH_PIN_NUM_RST,
        .int_gpio_num = TOUCH_PIN_NUM_INT,
        .flags = {
            .swap_xy = 0,
            .mirror_x = 0,
            .mirror_y = 0,
        },
    };

    ESP_LOGI(TAG, "Initialize touch controller cst816s");
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst816s(tp_io_handle, &tp_cfg, &tp));


    // alloc draw buffers used by LVGL
    // it's recommended to choose the size of the draw buffer(s) to be at least 1/10 screen sized
    size_t draw_buffer_sz = LCD_H_RES * 20 * sizeof(lv_color_t);
    void *buf1 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA);
    assert(buf1);
    void *buf2 = heap_caps_malloc(draw_buffer_sz, MALLOC_CAP_DMA);
    assert(buf2);

    // Set draw buffers
    lv_display_set_buffers(disp, buf1, buf2, draw_buffer_sz, LV_DISPLAY_RENDER_MODE_PARTIAL);

    // Set callback functions
    lv_display_set_flush_cb(disp, lvgl_flush_cb);
    lv_display_set_user_data(disp, panel_handle);

    // Create input device for touch
    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, touch_lcd_cb);
    lv_indev_set_user_data(indev, tp);

    ESP_LOGI(TAG, "Turn on LCD backlight");
    gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_ON_LEVEL);

    return disp;
}

void obd2_task(void *arg) {
    const char *pids[] = {"010C", "010D", "0105"};
    while (true) {
        for (size_t i = 0; i < 3; i++) {
            esp_err_t ret = obd2_send_pid(pids[i]);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to send PID %s: %s", pids[i], esp_err_to_name(ret));
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
}

void screen_off_timer(void *arg) {
    screen_off_time--;
    if (screen_off_time <= 0 && screen_off_time != -9999) {
        ESP_LOGI(TAG, "Screen off");
        gpio_set_level(PIN_NUM_BK_LIGHT, LCD_BK_LIGHT_OFF_LEVEL);
        screen_off_time = -9999;
    }
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    lv_display_t *disp = init_display();
    if (!disp) {
        ESP_LOGE(TAG, "Failed to init display");
        while (true) vTaskDelay(portMAX_DELAY);
    }

    ESP_LOGI(TAG, "Installing LVGL tick timer");
    esp_timer_create_args_t lvgl_timer_args = {
        .callback = lvgl_tick,
        .name = "lvgl_tick",
    };
    esp_timer_handle_t lvgl_timer;
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_timer_args, &lvgl_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_timer, LVGL_TICK_RATE_MS * 1000));

    ESP_LOGI(TAG, "Initializing UI");
    init_screen();

    ESP_LOGI(TAG, "Initializing BLE");
    ret = ble_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BLE init failed: %s, retrying...", esp_err_to_name(ret));
        ble_deinit();
        vTaskDelay(pdMS_TO_TICKS(100));
        ret = ble_init();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "BLE init failed again: %s", esp_err_to_name(ret));
            while (true) vTaskDelay(portMAX_DELAY);
        }
    }

    //ESP_ERROR_CHECK(obd2_init(obd2_response_cb));
    //ESP_ERROR_CHECK(elm327_init());

    //ESP_ERROR_CHECK(ble_discover_elm327("ELM327", elm327_validate_cb));
    //ESP_ERROR_CHECK(ble_start_scan());
    //ESP_ERROR_CHECK(ble_wait_discovery());

    //char cmd[] = "ATZ\r";
    //ESP_ERROR_CHECK(elm327_send_command(cmd, sizeof(cmd)));

    vTaskDelay(pdMS_TO_TICKS(500));
    ret = app_wifi_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "WiFi init failed: %s", esp_err_to_name(ret));
    }

    esp_timer_create_args_t screen_timer_args = {
        .callback = screen_off_timer,
        .name = "screen_off",
    };
    esp_timer_handle_t screen_timer;
    ESP_ERROR_CHECK(esp_timer_create(&screen_timer_args, &screen_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(screen_timer, 1000000)); // 1s

    xTaskCreate(obd2_task, "obd2_task", 4096, NULL, 5, NULL);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10));
        lv_timer_handler();
    }
}

esp_err_t app_wifi_init(void) {
    ESP_LOGI(TAG, "Initializing WiFi");
    if (wifi_initialized) {
        ESP_LOGW(TAG, "WiFi already initialized");
        return ESP_OK;
    }

    esp_err_t ret = esp_netif_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Netif init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Event loop creation failed: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    wifi_initialized = true;
    ESP_LOGI(TAG, "WiFi initialized successfully");
    return ESP_OK;
}

esp_err_t app_wifi_deinit(void) {
    if (!wifi_initialized) {
        ESP_LOGW(TAG, "WiFi not initialized");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Deinitializing WiFi");
    esp_err_t ret = esp_wifi_deinit();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi deinit failed: %s", esp_err_to_name(ret));
    }
    esp_event_loop_delete_default();
    esp_netif_deinit();
    wifi_initialized = false;
    ESP_LOGI(TAG, "WiFi deinitialized successfully");
    return ESP_OK;
}

void obd2_response_cb(const char *pid_name, const char *value) {
    ESP_LOGI(TAG, "PID: %s, Value: %s", pid_name, value);
    //lvgl_ui_update_pid(pid_name, value);
}