#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "obd2.h"
#include "elm327.h"

#define TAG "OBD2"

static obd2_response_cb_t response_callback = NULL;

// ELM327 configuration state tracking
typedef struct {
    bool echo_enabled;          // ATE0/ATE1 - Echo commands back
    bool linefeeds_enabled;     // ATL0/ATL1 - Add line feeds to responses
    bool spaces_enabled;        // ATS0/ATS1 - Add spaces between hex bytes
    bool headers_enabled;       // ATH0/ATH1 - Include CAN headers in responses
    uint8_t protocol;           // ATSP0-9 - OBD protocol selection
    bool initialized;           // Track if we know the state
} elm327_config_t;

// Default ELM327 settings (after ATZ reset)
static elm327_config_t elm327_state = {
    .echo_enabled = true,       // Default: ATE1 (echo ON)
    .linefeeds_enabled = true,  // Default: ATL1 (linefeeds ON) 
    .spaces_enabled = true,     // Default: ATS1 (spaces ON)
    .headers_enabled = false,   // Default: ATH0 (headers OFF)
    .protocol = 0,              // Default: ATSP0 (auto protocol)
    .initialized = false        // Will be set true after first ATZ
};

// Static buffers to avoid stack overflow
static char g_working_buffer[512];
static char g_pid_code[8];
static char g_data_part[256];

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

static void parse_intake_air_temp(const char *value, char *output, size_t output_size) {
    if (strlen(value) >= 2) {
        unsigned int temp;
        if (sscanf(value, "%2x", &temp) == 1) {
            int16_t air_temp = temp - 40;
            snprintf(output, output_size, "%d", air_temp);
            return;
        }
    }
    snprintf(output, output_size, "0");
}

static void parse_fuel_pressure(const char *value, char *output, size_t output_size) {
    if (strlen(value) >= 2) {
        unsigned int pressure;
        if (sscanf(value, "%2x", &pressure) == 1) {
            uint16_t fuel_pressure = pressure * 3;
            snprintf(output, output_size, "%u", fuel_pressure);
            return;
        }
    }
    snprintf(output, output_size, "0");
}

// PID definitions
static const pid_info_t pid_table[] = {
    {"RPM", "010C", "410C", "rpm", parse_rpm},
    {"Speed", "010D", "410D", "km/h", parse_speed},
    {"Coolant Temp", "0105", "4105", "°C", parse_coolant_temp},
    {"Throttle Position", "0111", "4111", "%", parse_throttle_position},
    {"Engine Load", "0104", "4104", "%", parse_engine_load},
    {"Intake Air Temp", "010F", "410F", "°C", parse_intake_air_temp},
    {"Fuel Pressure", "010A", "410A", "kPa", parse_fuel_pressure},
};

static const size_t pid_table_size = sizeof(pid_table) / sizeof(pid_table[0]);

// STATE-AWARE PARSER: Track ELM327 command and update state
void obd2_track_elm327_command(const char *command) {
    if (!command) return;
    
    // Convert to uppercase for comparison
    char cmd[32];
    strncpy(cmd, command, sizeof(cmd) - 1);
    cmd[sizeof(cmd) - 1] = '\0';
    
    for (int i = 0; cmd[i]; i++) {
        cmd[i] = toupper((unsigned char)cmd[i]);
    }
    
    // Remove trailing \r\n
    char *end = strchr(cmd, '\r');
    if (end) *end = '\0';
    end = strchr(cmd, '\n');
    if (end) *end = '\0';
    
    ESP_LOGI(TAG, "Tracking ELM327 command: '%s'", cmd);
    
    // Update state based on command
    if (strcmp(cmd, "ATZ") == 0) {
        // Reset to defaults
        elm327_state.echo_enabled = true;
        elm327_state.linefeeds_enabled = true;
        elm327_state.spaces_enabled = true;
        elm327_state.headers_enabled = false;
        elm327_state.protocol = 0;
        elm327_state.initialized = true;
        ESP_LOGI(TAG, "ELM327 reset to defaults");
    }
    else if (strcmp(cmd, "ATE0") == 0) {
        elm327_state.echo_enabled = false;
        ESP_LOGI(TAG, "Echo disabled");
    }
    else if (strcmp(cmd, "ATE1") == 0) {
        elm327_state.echo_enabled = true;
        ESP_LOGI(TAG, "Echo enabled");
    }
    else if (strcmp(cmd, "ATL0") == 0) {
        elm327_state.linefeeds_enabled = false;
        ESP_LOGI(TAG, "Line feeds disabled");
    }
    else if (strcmp(cmd, "ATL1") == 0) {
        elm327_state.linefeeds_enabled = true;
        ESP_LOGI(TAG, "Line feeds enabled");
    }
    else if (strcmp(cmd, "ATS0") == 0) {
        elm327_state.spaces_enabled = false;
        ESP_LOGI(TAG, "Spaces disabled");
    }
    else if (strcmp(cmd, "ATS1") == 0) {
        elm327_state.spaces_enabled = true;
        ESP_LOGI(TAG, "Spaces enabled");
    }
    else if (strcmp(cmd, "ATH0") == 0) {
        elm327_state.headers_enabled = false;
        ESP_LOGI(TAG, "Headers disabled");
    }
    else if (strcmp(cmd, "ATH1") == 0) {
        elm327_state.headers_enabled = true;
        ESP_LOGI(TAG, "Headers enabled");
    }
    else if (strncmp(cmd, "ATSP", 4) == 0 && strlen(cmd) >= 5) {
        elm327_state.protocol = cmd[4] - '0';
        ESP_LOGI(TAG, "Protocol set to %d", elm327_state.protocol);
    }
    
    // Log current state
    ESP_LOGI(TAG, "ELM327 State: Echo=%s, LF=%s, Spaces=%s, Headers=%s, Protocol=%d",
             elm327_state.echo_enabled ? "ON" : "OFF",
             elm327_state.linefeeds_enabled ? "ON" : "OFF", 
             elm327_state.spaces_enabled ? "ON" : "OFF",
             elm327_state.headers_enabled ? "ON" : "OFF",
             elm327_state.protocol);
}

// STATE-AWARE PARSER: Parse based on known configuration
static void parse_based_on_state(const char *raw_response, char *pid_code, char *data_part,
                                 size_t pid_size, size_t data_size) {
    // Use static buffer instead of stack allocation
    strncpy(g_working_buffer, raw_response, sizeof(g_working_buffer) - 1);
    g_working_buffer[sizeof(g_working_buffer) - 1] = '\0';
    
    ESP_LOGI(TAG, "Parsing with state - Raw: '%s'", g_working_buffer);
    ESP_LOGI(TAG, "Parser state: Echo=%s, LF=%s, Spaces=%s, Headers=%s",
             elm327_state.echo_enabled ? "ON" : "OFF",
             elm327_state.linefeeds_enabled ? "ON" : "OFF",
             elm327_state.spaces_enabled ? "ON" : "OFF", 
             elm327_state.headers_enabled ? "ON" : "OFF");
    
    // Step 1: Remove line feeds if disabled
    if (!elm327_state.linefeeds_enabled) {
        ESP_LOGI(TAG, "Step 1: Line feeds disabled - no removal needed");
    } else {
        // Remove \r\n that ELM327 added
        char *pos;
        int removed = 0;
        while ((pos = strchr(g_working_buffer, '\r')) != NULL) { *pos = ' '; removed++; }
        while ((pos = strchr(g_working_buffer, '\n')) != NULL) { *pos = ' '; removed++; }
        if (removed > 0) {
            ESP_LOGI(TAG, "Step 1: Removed %d line feed characters", removed);
        }
    }
    
    // Step 2: Remove prompt character
    char *pos;
    int prompts_removed = 0;
    while ((pos = strchr(g_working_buffer, '>')) != NULL) { 
        *pos = ' '; 
        prompts_removed++; 
    }
    if (prompts_removed > 0) {
        ESP_LOGI(TAG, "Step 2: Removed %d prompt characters", prompts_removed);
    }
    ESP_LOGI(TAG, "After prompt removal: '%s'", g_working_buffer);
    
    // Step 3: Remove echo if enabled
    if (elm327_state.echo_enabled) {
        ESP_LOGI(TAG, "Step 3: Echo enabled - checking for echo removal");
        // Look for echoed command and remove it
        for (size_t i = 0; i < pid_table_size; i++) {
            const char *request = pid_table[i].request_pid;
            
            // Check with and without spaces
            if (elm327_state.spaces_enabled) {
                // Echo might be "01 0C" format
                char spaced_request[16];
                if (strlen(request) == 4) {
                    snprintf(spaced_request, sizeof(spaced_request), "%c%c %c%c", 
                            request[0], request[1], request[2], request[3]);
                    
                    char *echo_pos = strstr(g_working_buffer, spaced_request);
                    if (echo_pos) {
                        // Remove the echo
                        size_t echo_len = strlen(spaced_request);
                        memmove(echo_pos, echo_pos + echo_len, strlen(echo_pos + echo_len) + 1);
                        ESP_LOGI(TAG, "Step 3: Removed spaced echo: '%s'", spaced_request);
                        break;
                    }
                }
            }
            
            // Check for non-spaced echo
            char *echo_pos = strstr(g_working_buffer, request);
            if (echo_pos) {
                size_t echo_len = strlen(request);
                memmove(echo_pos, echo_pos + echo_len, strlen(echo_pos + echo_len) + 1);
                ESP_LOGI(TAG, "Step 3: Removed echo: '%s'", request);
                break;
            }
        }
    } else {
        ESP_LOGI(TAG, "Step 3: Echo disabled - no echo removal");
    }
    ESP_LOGI(TAG, "After echo removal: '%s'", g_working_buffer);
    
    // Step 4: Handle spaces in response
    if (elm327_state.spaces_enabled) {
        ESP_LOGI(TAG, "Step 4: Spaces enabled - removing spaces to normalize");
        // Remove spaces to normalize - use static buffer to avoid stack allocation
        static char no_spaces[512];
        int write_pos = 0;
        for (int read_pos = 0; g_working_buffer[read_pos] && write_pos < sizeof(no_spaces) - 1; read_pos++) {
            if (g_working_buffer[read_pos] != ' ') {
                no_spaces[write_pos++] = toupper((unsigned char)g_working_buffer[read_pos]);
            }
        }
        no_spaces[write_pos] = '\0';
        strcpy(g_working_buffer, no_spaces);
        ESP_LOGI(TAG, "Step 4: After space removal and uppercase: '%s'", g_working_buffer);
    } else {
        ESP_LOGI(TAG, "Step 4: Spaces disabled - just converting to uppercase");
        // No spaces - just normalize to uppercase
        for (int i = 0; g_working_buffer[i]; i++) {
            g_working_buffer[i] = toupper((unsigned char)g_working_buffer[i]);
        }
        ESP_LOGI(TAG, "Step 4: After uppercase: '%s'", g_working_buffer);
    }
    
    // Step 5: Handle CAN headers if enabled
    if (elm327_state.headers_enabled) {
        ESP_LOGI(TAG, "Step 5: Headers enabled - checking for CAN header removal");
        // Look for CAN header pattern: "7E8041F14" -> extract "410C1F14"
        if (strlen(g_working_buffer) >= 5) {
            unsigned int can_id, length;
            if (sscanf(g_working_buffer, "%3X%2X", &can_id, &length) == 2) {
                if ((can_id >= 0x7E0 && can_id <= 0x7EF) || can_id == 0x7DF) {
                    // Valid CAN header - skip ID (3) + length (2) = 5 chars
                    ESP_LOGI(TAG, "Step 5: Found CAN header - ID=%03X, Length=%02X", can_id, length);
                    memmove(g_working_buffer, g_working_buffer + 5, strlen(g_working_buffer) - 5 + 1);
                    ESP_LOGI(TAG, "Step 5: After CAN header removal: '%s'", g_working_buffer);
                } else {
                    ESP_LOGI(TAG, "Step 5: Parsed as %03X%02X but not valid CAN ID", can_id, length);
                }
            } else {
                ESP_LOGI(TAG, "Step 5: Could not parse CAN header pattern");
            }
        } else {
            ESP_LOGI(TAG, "Step 5: Response too short for CAN header");
        }
    } else {
        ESP_LOGI(TAG, "Step 5: Headers disabled - no header removal");
        // BUT: Check if we have headers anyway (state might be wrong)
        if (strlen(g_working_buffer) >= 5) {
            unsigned int can_id, length;
            if (sscanf(g_working_buffer, "%3X%2X", &can_id, &length) == 2) {
                if ((can_id >= 0x7E0 && can_id <= 0x7EF) || can_id == 0x7DF) {
                    ESP_LOGW(TAG, "Step 5: WARNING! Found CAN header but headers are disabled in state!");
                    ESP_LOGW(TAG, "Step 5: This suggests state tracking is incorrect!");
                    ESP_LOGW(TAG, "Step 5: Forcing header removal - ID=%03X, Length=%02X", can_id, length);
                    memmove(g_working_buffer, g_working_buffer + 5, strlen(g_working_buffer) - 5 + 1);
                    ESP_LOGI(TAG, "Step 5: After forced CAN header removal: '%s'", g_working_buffer);
                }
            }
        }
    }
    
    // Step 6: Extract PID and data
    ESP_LOGI(TAG, "Step 6: Final normalized response: '%s'", g_working_buffer);
    
    if (strlen(g_working_buffer) >= 4 && 
        g_working_buffer[0] == '4' && g_working_buffer[1] == '1' &&
        isxdigit((unsigned char)g_working_buffer[2]) && isxdigit((unsigned char)g_working_buffer[3])) {
        
        // Extract PID code
        if (pid_size >= 5) {
            strncpy(pid_code, g_working_buffer, 4);
            pid_code[4] = '\0';
        }
        
        // Extract data part
        if (strlen(g_working_buffer) > 4 && data_size > 0) {
            size_t data_len = strlen(g_working_buffer) - 4;
            size_t copy_len = (data_len < data_size - 1) ? data_len : data_size - 1;
            strncpy(data_part, g_working_buffer + 4, copy_len);
            data_part[copy_len] = '\0';
        }
        
        ESP_LOGI(TAG, "Step 6: SUCCESS! Extracted PID='%s', Data='%s'", pid_code, data_part);
    } else {
        ESP_LOGW(TAG, "Step 6: FAILED! Could not find 41XX pattern in: '%s'", g_working_buffer);
    }
}

esp_err_t obd2_init(obd2_response_cb_t callback) {
    response_callback = callback;
    ESP_LOGI(TAG, "State-aware OBD2 parser initialized with %zu PIDs", pid_table_size);
    
    // Initialize with ELM327 defaults
    elm327_state.echo_enabled = true;
    elm327_state.linefeeds_enabled = true;
    elm327_state.spaces_enabled = true;
    elm327_state.headers_enabled = false;
    elm327_state.protocol = 0;
    elm327_state.initialized = false;  // Will be true after first ATZ
    
    ESP_LOGI(TAG, "ELM327 state initialized to defaults");
    
    // Log all supported PIDs for debugging
    ESP_LOGI(TAG, "Supported PIDs:");
    for (size_t i = 0; i < pid_table_size; i++) {
        ESP_LOGI(TAG, "  %zu: %s (%s -> %s) [%s]", i, 
                 pid_table[i].name, pid_table[i].request_pid, 
                 pid_table[i].response_pid, pid_table[i].unit);
    }
    
    return ESP_OK;
}

size_t obd2_get_pid_count(void) {
    return pid_table_size;
}

const char* obd2_get_pid_request(size_t index) {
    if (index >= pid_table_size) return NULL;
    return pid_table[index].request_pid;
}

const char* obd2_get_pid_name(size_t index) {
    if (index >= pid_table_size) return NULL;
    return pid_table[index].name;
}

const char* obd2_get_pid_unit(size_t index) {
    if (index >= pid_table_size) return NULL;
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
    
    ESP_LOGI(TAG, "Sending PID command: %s", pid);
    
    esp_err_t ret = elm327_send_command(cmd, strlen(cmd));
    if (ret) {
        ESP_LOGE(TAG, "Send PID failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    return ESP_OK;
}

void obd2_parse_response(const uint8_t *data, uint16_t len) {
    // Use static buffer to avoid stack allocation
    static char response[512];
    if (len >= sizeof(response)) {
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';

    ESP_LOGI(TAG, "=== STATE-AWARE OBD2 PARSER ===");
    ESP_LOGI(TAG, "Raw response: '%s' (len=%d)", response, len);
    ESP_LOGI(TAG, "Current ELM327 state: Echo=%s, LF=%s, Spaces=%s, Headers=%s",
             elm327_state.echo_enabled ? "ON" : "OFF",
             elm327_state.linefeeds_enabled ? "ON" : "OFF",
             elm327_state.spaces_enabled ? "ON" : "OFF", 
             elm327_state.headers_enabled ? "ON" : "OFF");

    // Pre-check for error responses
    if (strstr(response, "NO DATA") || strstr(response, "ERROR") || 
        strstr(response, "UNABLE TO CONNECT") || strstr(response, "BUS INIT") ||
        strstr(response, "CAN ERROR") || strstr(response, "?")) {
        ESP_LOGW(TAG, "Error response: %s", response);
        if (response_callback) {
            response_callback("Error", response);
        }
        return;
    }
    
    // Pre-check for ELM327 info responses
    if (strstr(response, "ELM327") || strstr(response, "ELM 327") ||
        (strstr(response, "OK") && strlen(response) < 10) || 
        strlen(response) == 0) {
        ESP_LOGI(TAG, "ELM327 info response, ignoring");
        return;
    }

    // Parse using known state - use static globals to avoid stack allocation
    memset(g_pid_code, 0, sizeof(g_pid_code));
    memset(g_data_part, 0, sizeof(g_data_part));
    
    parse_based_on_state(response, g_pid_code, g_data_part, sizeof(g_pid_code), sizeof(g_data_part));
    
    if (strlen(g_pid_code) == 0) {
        ESP_LOGW(TAG, "Could not extract PID from response");
        if (response_callback) {
            response_callback("Parse Error", response);
        }
        return;
    }

    // Match against known PIDs
    bool found = false;
    for (size_t i = 0; i < pid_table_size; i++) {
        if (strcmp(g_pid_code, pid_table[i].response_pid) == 0) {
            ESP_LOGI(TAG, "✓ Matched PID %s (%s)", g_pid_code, pid_table[i].name);
            
            char parsed_value[64];
            pid_table[i].parse_fn(g_data_part, parsed_value, sizeof(parsed_value));
            
            char final_value[128];
            snprintf(final_value, sizeof(final_value), "%s %s", parsed_value, pid_table[i].unit);
            
            if (response_callback) {
                response_callback(pid_table[i].name, final_value);
            }
            
            ESP_LOGI(TAG, "✓ Successfully parsed %s: %s", pid_table[i].name, final_value);
            found = true;
            break;
        }
    }
    
    if (!found) {
        ESP_LOGW(TAG, "Unknown PID: %s with data: %s", g_pid_code, g_data_part);
        if (response_callback) {
            // Ensure safe formatting - truncate data_part if needed
            char safe_data[240];  // Leave room for pid_code + ": " + null terminator
            size_t data_len = strlen(g_data_part);
            if (data_len >= sizeof(safe_data)) {
                strncpy(safe_data, g_data_part, sizeof(safe_data) - 1);
                safe_data[sizeof(safe_data) - 1] = '\0';
                ESP_LOGW(TAG, "Data truncated for display (original length: %zu)", data_len);
            } else {
                strcpy(safe_data, g_data_part);
            }
            
            char unknown_msg[256];  // Increased buffer size
            snprintf(unknown_msg, sizeof(unknown_msg), "%s: %s", g_pid_code, safe_data);
            response_callback("Unknown PID", unknown_msg);
        }
    }
    
    ESP_LOGI(TAG, "=== PARSER COMPLETE ===");
}