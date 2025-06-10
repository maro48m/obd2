#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "obd2.h"

#define TAG "OBD2"

static obd2_response_cb_t response_callback = NULL;

esp_err_t obd2_init(obd2_response_cb_t callback) {
    response_callback = callback;
    return ESP_OK;
}

esp_err_t obd2_send_pid(const char *pid) {
    // This function would interface with the ELM327 module to send the PID
    // For now, we assume the ELM327 module handles the actual write
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "%s\r", pid);
    // Note: Actual implementation will call elm327_send_command(cmd, strlen(cmd));
    ESP_LOGI(TAG, "Sending PID: %s", pid);
    return ESP_OK;
}

void obd2_parse_response(const uint8_t *data, uint16_t len) {
    // Simplified parsing: assume response is ASCII, e.g., "41 0C 1A F8" for RPM
    char response[128];
    if (len >= sizeof(response)) {
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';

    // Example parsing (customize based on ELM327 response format)
    char *pid = strtok(response, " ");
    char *value = strtok(NULL, "\r\n");
    if (pid && value && response_callback) {
        response_callback(pid, value);
    }
}