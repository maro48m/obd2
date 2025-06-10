#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "ble.h"
#include "obd2.h"
#include "elm327.h"

#define TAG "ELM327"

// ELM327 UUIDs (set to zeros for auto-discovery)
static const uint8_t ELM327_SERVICE_UUID[16] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t ELM327_CHAR_UUID[16] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

static void elm327_data_cb(const uint8_t *data, uint16_t len) {
    ESP_LOGI(TAG, "Received: %.*s", len, data);
    obd2_parse_response(data, len);
}

static bool elm327_validate_response(const uint8_t *data, uint16_t len) {
    char response[128];
    if (len >= sizeof(response)) {
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';
    return strstr(response, "ELM327") != NULL;
}

esp_err_t elm327_init(void) {
    esp_err_t ret = ble_set_service_uuid(ELM327_SERVICE_UUID);
    if (ret) {
        ESP_LOGE(TAG, "Set service UUID failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = ble_register_notify(ELM327_CHAR_UUID, elm327_data_cb);
    if (ret) {
        ESP_LOGE(TAG, "Register notify failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = ble_discover_elm327("ELM327", elm327_validate_response);
    if (ret) {
        ESP_LOGE(TAG, "Discover ELM327 failed: %s", esp_err_to_name(ret));
        return ret;
    }

    return ESP_OK;
}

esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    esp_err_t ret = ble_write_char(ELM327_CHAR_UUID, (const uint8_t *)cmd, len);
    if (ret) {
        ESP_LOGE(TAG, "Send command failed: %s", esp_err_to_name(ret));
        return ret;
    }
    return ESP_OK;
}