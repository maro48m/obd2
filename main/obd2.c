#include <stdio.h>
#include <string.h>
#include <ctype.h>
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
    const char *request_pid;  // e.g., "010C" (what to send to ELM327)
    const char *response_pid; // e.g., "410C" (what to expect in response)
    const char *unit;        // e.g., "rpm"
    pid_parse_fn_t parse_fn; // Parsing function
} pid_info_t;

// Parsing functions
static void parse_rpm(const char *value, char *output, size_t output_size) {
    // Value comes as hex string like "1234" (without spaces due to ATS0)
    if (strlen(value) >= 4) {
        unsigned int hex_value;
        if (sscanf(value, "%4x", &hex_value) == 1) {
            uint16_t rpm = hex_value / 4;
            snprintf(output, output_size, "%u", rpm);
            return;
        }
    }
    snprintf(output, output_size, "0");
}

static void parse_speed(const char *value, char *output, size_t output_size) {
    // Value comes as hex string like "32" (without spaces due to ATS0)
    if (strlen(value) >= 2) {
        unsigned int speed;
        if (sscanf(value, "%2x", &speed) == 1) {
            snprintf(output, output_size, "%u", speed);
            return;
        }
    }
    snprintf(output, output_size, "0");
}

static void parse_coolant_temp(const char *value, char *output, size_t output_size) {
    // Value comes as hex string like "5A" (without spaces due to ATS0)
    if (strlen(value) >= 2) {
        unsigned int temp;
        if (sscanf(value, "%2x", &temp) == 1) {
            int16_t coolant_temp = temp - 40;
            snprintf(output, output_size, "%d", coolant_temp);
            return;
        }
    }
    snprintf(output, output_size, "0");
}

static void parse_throttle_position(const char *value, char *output, size_t output_size) {
    // Value comes as hex string like "80" (without spaces due to ATS0)
    if (strlen(value) >= 2) {
        unsigned int throttle;
        if (sscanf(value, "%2x", &throttle) == 1) {
            float throttle_percent = (throttle * 100.0) / 255.0;
            snprintf(output, output_size, "%.1f", throttle_percent);
            return;
        }
    }
    snprintf(output, output_size, "0.0");
}

static void parse_engine_load(const char *value, char *output, size_t output_size) {
    // Value comes as hex string like "3F" (without spaces due to ATS0)
    if (strlen(value) >= 2) {
        unsigned int load;
        if (sscanf(value, "%2x", &load) == 1) {
            float load_percent = (load * 100.0) / 255.0;
            snprintf(output, output_size, "%.1f", load_percent);
            return;
        }
    }
    snprintf(output, output_size, "0.0");
}

// PID definitions - Complete request/response pairs
static const pid_info_t pid_table[] = {
    {"RPM", "010C", "410C", "rpm", parse_rpm},
    {"Speed", "010D", "410D", "km/h", parse_speed},
    {"Coolant Temp", "0105", "4105", "°C", parse_coolant_temp},
    {"Throttle Position", "0111", "4111", "%", parse_throttle_position},
    {"Engine Load", "0104", "4104", "%", parse_engine_load},
    // Easy to add more PIDs here:
    // {"Intake Air Temp", "010F", "410F", "°C", parse_intake_air_temp},
    // {"Fuel Pressure", "010A", "410A", "kPa", parse_fuel_pressure},
};

// Number of PIDs
static const size_t pid_table_size = sizeof(pid_table) / sizeof(pid_table[0]);

// Helper function to clean and normalize response
static void clean_response(char *response) {
    // Remove common ELM327 artifacts
    char *pos;
    
    // Remove carriage returns and line feeds
    while ((pos = strchr(response, '\r')) != NULL) *pos = ' ';
    while ((pos = strchr(response, '\n')) != NULL) *pos = ' ';
    
    // Remove prompt character
    while ((pos = strchr(response, '>')) != NULL) *pos = ' ';
    
    // Remove extra spaces and make uppercase
    int write_pos = 0;
    bool in_space = false;
    
    for (int read_pos = 0; response[read_pos]; read_pos++) {
        char c = toupper(response[read_pos]);
        
        if (isspace(c)) {
            if (!in_space && write_pos > 0) {
                response[write_pos++] = ' ';
                in_space = true;
            }
        } else {
            response[write_pos++] = c;
            in_space = false;
        }
    }
    
    // Remove trailing space
    if (write_pos > 0 && response[write_pos - 1] == ' ') {
        write_pos--;
    }
    
    response[write_pos] = '\0';
}

esp_err_t obd2_init(obd2_response_cb_t callback) {
    response_callback = callback;
    ESP_LOGI(TAG, "OBD2 initialized with %zu supported PIDs", pid_table_size);
    return ESP_OK;
}

size_t obd2_get_pid_count(void) {
    return pid_table_size;
}

const char* obd2_get_pid_request(size_t index) {
    if (index >= pid_table_size) {
        return NULL;
    }
    return pid_table[index].request_pid;
}

const char* obd2_get_pid_name(size_t index) {
    if (index >= pid_table_size) {
        return NULL;
    }
    return pid_table[index].name;
}

const char* obd2_get_pid_unit(size_t index) {
    if (index >= pid_table_size) {
        return NULL;
    }
    return pid_table[index].unit;
}

esp_err_t obd2_send_pid_by_index(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "Invalid PID index: %zu", index);
        return ESP_ERR_INVALID_ARG;
    }
    
    const char *pid = pid_table[index].request_pid;
    return obd2_send_pid(pid);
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
    char response[256];
    if (len >= sizeof(response)) {
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';

    ESP_LOGI(TAG, "Raw response: '%s' (len=%d)", response, len);

    // Clean and normalize the response
    clean_response(response);
    
    ESP_LOGI(TAG, "Cleaned response: '%s'", response);

    // Handle error responses
    if (strstr(response, "NO DATA") || strstr(response, "ERROR") || 
        strstr(response, "UNABLE TO CONNECT") || strstr(response, "BUS INIT")) {
        ESP_LOGW(TAG, "Error response: %s", response);
        if (response_callback) {
            response_callback("Error", response);
        }
        return;
    }
    
    // Handle ELM327 information responses (ignore these)
    if (strstr(response, "ELM327") || strstr(response, "OK") || 
        strlen(response) == 0) {
        ESP_LOGI(TAG, "ELM327 info response, ignoring: %s", response);
        return;
    }

    // Parse OBD2 response
    // With ATS0 (spaces off), responses look like "410C1234" instead of "41 0C 12 34"
    ESP_LOGI(TAG, "Parsing OBD2 response: '%s'", response);
    
    // Try to match against known PID patterns
    bool found = false;
    for (size_t i = 0; i < pid_table_size; i++) {
        size_t pid_len = strlen(pid_table[i].response_pid);
        
        if (strlen(response) >= pid_len && 
            strncmp(response, pid_table[i].response_pid, pid_len) == 0) {
            
            // Extract the data part (everything after the PID)
            const char *data_part = response + pid_len;
            
            ESP_LOGI(TAG, "Matched PID %s, data part: '%s'", 
                     pid_table[i].response_pid, data_part);
            
            char parsed_value[64];
            pid_table[i].parse_fn(data_part, parsed_value, sizeof(parsed_value));
            
            // Combine value with unit for display
            char final_value[128];
            snprintf(final_value, sizeof(final_value), "%s %s", parsed_value, pid_table[i].unit);
            
            if (response_callback) {
                response_callback(pid_table[i].name, final_value);
            }
            
            ESP_LOGI(TAG, "Successfully parsed %s: %s", pid_table[i].name, final_value);
            found = true;
            break;
        }
    }
    
    if (!found) {
        ESP_LOGW(TAG, "Unknown PID response format: '%s'", response);
        if (response_callback) {
            response_callback("Unknown", response);
        }
    }
}