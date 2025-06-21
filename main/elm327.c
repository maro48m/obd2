#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "host/ble_gap.h"
#include "ble.h"
#include "obd2.h"
#include "elm327.h"

#define TAG "ELM327"
#define ATZ_CMD "ATI\r"
#define ATZ_TIMEOUT_MS 10000
#define ATZ_CMD_LEN 4
#define MAX_ATZ_RETRIES 3

//static const uint8_t ELM327_SERVICE_UUID[16] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
//static const uint8_t ELM327_CHAR_UUID[16] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

static TimerHandle_t atz_timer = NULL;
static uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
//static ble_elm327_validate_cb_t validate_callback = NULL;
//static ble_validation_complete_cb_t validation_complete_callback = NULL;
static int atz_retries = 0;

void atz_timeout_cb(TimerHandle_t xTimer) {
    ESP_LOGW(TAG, "ATZ timeout for conn_handle=%d", current_conn_handle);
    if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
    if (atz_timer) {
        xTimerDelete(atz_timer, 0);
        atz_timer = NULL;
    }
    // if (validation_complete_callback) {
    //     validation_complete_callback(current_conn_handle, false);
    // }
}

void elm327_data_cb(const uint8_t *data, uint16_t len) {
    char buf[128];
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    memcpy(buf, data, len);
    buf[len] = '\0';
    ESP_LOGI(TAG, "Received: %s", buf);
    // if (validate_callback && len > 0 && atz_timer) {
    //     bool validated = validate_callback(data, len);
    //     if (validated) {
    //         ESP_LOGI(TAG, "Validated ELM327 device on conn_handle=%d", current_conn_handle);
    //         if (atz_timer) {
    //             xTimerDelete(atz_timer, 0);
    //             atz_timer = NULL;
    //         }
    //         if (validation_complete_callback) {
    //             validation_complete_callback(current_conn_handle, true);
    //         }
    //     }
    // }
    obd2_parse_response(data, len);
}

bool elm327_validate_response(const uint8_t *data, uint16_t len) {
    if (data == NULL && len == 0) {
        if (atz_retries >= MAX_ATZ_RETRIES) {
            ESP_LOGE(TAG, "Max ATZ retries reached for conn_handle=%d", current_conn_handle);
            // if (validation_complete_callback) {
            //     validation_complete_callback(current_conn_handle, false);
            // }
            return false;
        }
        if (current_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
            ESP_LOGE(TAG, "No connection handle available");
            return false;
        }
        atz_timer = xTimerCreate("ATZTimer", pdMS_TO_TICKS(ATZ_TIMEOUT_MS),
                                 pdFALSE, NULL, atz_timeout_cb);
        if (atz_timer) {
            xTimerStart(atz_timer, 0);
            // esp_err_t ret = ble_send_initial_cmd((uint8_t *)ATZ_CMD, ATZ_CMD_LEN);
            // if (ret != ESP_OK) {
            //     ESP_LOGE(TAG, "Failed to send ATZ: %s", esp_err_to_name(ret));
            //     if (atz_timer) {
            //         xTimerDelete(atz_timer, 0);
            //         atz_timer = NULL;
            //     }
            //     return false;
            // }
            atz_retries++;
            ESP_LOGI(TAG, "Sent ATZ (retry %d/%d)", atz_retries, MAX_ATZ_RETRIES);
        }
        return false;
    }
    atz_retries = 0;
    char response[128];
    if (len >= sizeof(response)) {
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';
    bool validated = strstr(response, "ELM327") != NULL;
    ESP_LOGI(TAG, "Validation response: %s, Validated: %s", response, validated ? "Yes" : "No");
    return validated;
}

void elm327_validation_complete(uint16_t conn_handle, bool validated) {
    ESP_LOGI(TAG, "Validation complete for conn_handle=%d, validated=%s", conn_handle, validated ? "Yes" : "No");
    current_conn_handle = validated ? conn_handle : BLE_HS_CONN_HANDLE_NONE;
    // if (validation_complete_callback) {
    //     validation_complete_callback(conn_handle, validated);
    // }
}

esp_err_t elm327_init(void) {
    // esp_err_t ret = ble_set_service_uuid(ELM327_SERVICE_UUID);
    // if (ret) {
    //     ESP_LOGE(TAG, "Set service UUID failed: %s", esp_err_to_name(ret));
    //     return ret;
    // }

    // ret = ble_register_notify(ELM327_CHAR_UUID, elm327_data_cb);
    // if (ret) {
    //     ESP_LOGE(TAG, "Register notify failed: %s", esp_err_to_name(ret));
    //     return ret;
    // }

    //validate_callback = elm327_validate_response;
    //validation_complete_callback = elm327_validation_complete;
    // ret = ble_discover_elm327(NULL, elm327_validate_response, elm327_validation_complete);
    // if (ret) {
    //     ESP_LOGE(TAG, "Discover ELM327 failed: %s", esp_err_to_name(ret));
    //     return ret;
    // }

    return ESP_OK;
}

esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    // esp_err_t ret = ble_write_char((const uint8_t *)cmd, len);
    // if (ret) {
    //     ESP_LOGE(TAG, "Send command failed: %s", esp_err_to_name(ret));
    //     return ret;
    // }
    return ESP_OK;
    }