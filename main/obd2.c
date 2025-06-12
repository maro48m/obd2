#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "obd2.h"
#include "elm327.h"

#define TAG "OBD2"

static obd2_response_cb_t response_callback = NULL;

// PID parsing function type
typedef void (*pid_parse_fn_t)(const char *value, char *output, size_t output_size);

// PID metadata structure
typedef struct {
    const char *name;        // e.g., "RPM"
    const char *response_pid; // e.g., "41 0C"
    const char *unit;        // e.g., "rpm"
    pid_parse_fn_t parse_fn; // Parsing function
} pid_info_t;

// Parsing functions
static void parse_rpm(const char *value, char *output, size_t output_size) {
    uint16_t a, b;
    if (sscanf(value, "%2hx %2hx", &a, &b) == 2) {
        uint16_t rpm = ((a * 256) + b) / 4;
        snprintf(output, output_size, "%u rpm", rpm);
    } else {
        snprintf(output, output_size, "0 rpm");
    }
}

static void parse_speed(const char *value, char *output, size_t output_size) {
    uint16_t speed;
    if (sscanf(value, "%2hx", &speed) == 1) {
        snprintf(output, output_size, "%u km/h", speed);
    } else {
        snprintf(output, output_size, "0 km/h");
    }
}

static void parse_coolant_temp(const char *value, char *output, size_t output_size) {
    uint16_t temp;
    if (sscanf(value, "%2hx", &temp) == 1) {
        int16_t coolant_temp = temp - 40;
        snprintf(output, output_size, "%d °C", coolant_temp);
    } else {
        snprintf(output, output_size, "0 °C");
    }
}

// PID definitions
static const pid_info_t pid_table[] = {
    {"RPM", "41 0C", "rpm", parse_rpm},
    {"Speed", "41 0D", "km/h", parse_speed},
    {"Coolant Temp", "41 05", "°C", parse_coolant_temp},
};

// Number of PIDs
static const size_t pid_table_size = sizeof(pid_table) / sizeof(pid_table[0]);

esp_err_t obd2_init(obd2_response_cb_t callback) {
    response_callback = callback;
    return ESP_OK;
}

esp_err_t obd2_send_pid(const char *pid) {
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "%s\r", pid);
    esp_err_t ret = elm327_send_command(cmd, strlen(cmd));
    if (ret) {
        ESP_LOGE(TAG, "Send PID failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "Sending PID: %s", pid);
    return ESP_OK;
}

void obd2_parse_response(const uint8_t *data, uint16_t len) {
    char response[128];
    if (len >= sizeof(response)) {
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';

    // Handle error responses
    if (strstr(response, "NO DATA") || strstr(response, "ERROR")) {
        ESP_LOGW(TAG, "Invalid response: %s", response);
        if (response_callback) {
            response_callback("Error", "N/A");
        }
        return;
    }

    char *pid = strtok(response, " ");
    char *value = strtok(NULL, "\r\n");
    if (pid && value && response_callback) {
        for (size_t i = 0; i < pid_table_size; i++) {
            if (strcmp(pid, pid_table[i].response_pid) == 0) {
                char parsed_value[32];
                pid_table[i].parse_fn(value, parsed_value, sizeof(parsed_value));
                response_callback(pid_table[i].name, parsed_value);
                ESP_LOGI(TAG, "Parsed %s: %s", pid_table[i].name, parsed_value);
                return;
            }
        }
        ESP_LOGW(TAG, "Unknown PID: %s", pid);
        response_callback("Unknown", "N/A");
    } else {
        ESP_LOGW(TAG, "Invalid response format: %s", response);
    }
}