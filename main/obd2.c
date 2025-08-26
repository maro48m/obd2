#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "obd2.h"
#include "elm327.h"
#include "types.h"


#define TAG "OBD2"

static obd2_response_cb_t response_callback = NULL;

// Default ELM327 settings (after ATZ reset)
static elm327_config_t elm327_state = {
    .echo_enabled = true,       // Default: ATE1 (echo ON)
    .linefeeds_enabled = true,  // Default: ATL1 (linefeeds ON) 
    .spaces_enabled = true,     // Default: ATS1 (spaces ON)
    .headers_enabled = false,   // Default: ATH0 (headers OFF)
    .protocol = 0,              // Default: ATSP0 (auto protocol)
    .initialized = false,       // Will be set true after first ATZ
    .last_update_time = 0,
    .commands_tracked = 0
};

static parse_stats_t parse_stats = {0};

// Static buffers to avoid stack overflow
static char g_working_buffer[512];
static char g_pid_code[8];
static char g_data_part[256];

static const char* current_support_pid_request = NULL;

// PID parsing function type
typedef void (*pid_parse_fn_t)(const char *value, char *output, size_t output_size);

// Forward declarations for custom parsing functions
static void parse_supported_pids(const char *value, char *output, size_t output_size);
static void parse_monitor_status(const char *value, char *output, size_t output_size);
static void parse_freeze_frame_dtc(const char *value, char *output, size_t output_size);
static void parse_fuel_system_status(const char *value, char *output, size_t output_size);
static void parse_secondary_air_status(const char *value, char *output, size_t output_size);
static void parse_oxygen_sensors_present(const char *value, char *output, size_t output_size);
static void parse_obd_standards(const char *value, char *output, size_t output_size);
static void parse_fuel_type(const char *value, char *output, size_t output_size);
static void parse_oxygen_sensor_voltage(const char *value, char *output, size_t output_size);
static void parse_oxygen_sensor_lambda(const char *value, char *output, size_t output_size);
static void parse_max_values_record(const char *value, char *output, size_t output_size);
static void parse_engine_percent_torque(const char *value, char *output, size_t output_size);
static void parse_auxiliary_io(const char *value, char *output, size_t output_size);

// Comprehensive OBD-II PID table using enhanced structure
static pid_info_t pid_table[] = {
    // ==================== MODE 01 SERVICE PIDs ====================
    
    // PID Support and Status PIDs (require custom parsing)
    {"PIDs Supported 01-20",     "0100", "4100", "",      NULL, 4, 0, 0, 0, 0, parse_supported_pids, true},
    {"PIDs Supported 21-40",     "0120", "4120", "",      NULL, 4, 0, 0, 0, 0, parse_supported_pids, true},
    {"PIDs Supported 41-60",     "0140", "4140", "",      NULL, 4, 0, 0, 0, 0, parse_supported_pids, true},
    {"PIDs Supported 61-80",     "0160", "4160", "",      NULL, 4, 0, 0, 0, 0, parse_supported_pids, true},
    
    {"Monitor Status",           "0101", "4101", "",      NULL, 4, 0, 0, 0, 0, parse_monitor_status, false},
    {"Freeze Frame DTC",         "0102", "4102", "",      NULL, 2, 0, 0, 0, 0, parse_freeze_frame_dtc, false},
    {"Fuel System Status",       "0103", "4103", "",      NULL, 2, 0, 0, 0, 0, parse_fuel_system_status, false},
    
    // Engine Performance PIDs (universal formula)
    {"Engine Load",              "0104", "4104", "%%",     NULL, 1, 0, 0.3922, 0, 1, NULL, false},        // A*100/255
    {"Coolant Temperature",      "0105", "4105", "°C",    NULL, 1, 0, 1, -40, 0, NULL, false},           // A-40
    {"Short Fuel Trim Bank 1",   "0106", "4106", "%%",     NULL, 1, -128, 0.78125, 0, 1, NULL, false},    // (A-128)*100/128
    {"Long Fuel Trim Bank 1",    "0107", "4107", "%%",     NULL, 1, -128, 0.78125, 0, 1, NULL, false},    // (A-128)*100/128
    {"Short Fuel Trim Bank 2",   "0108", "4108", "%%",     NULL, 1, -128, 0.78125, 0, 1, NULL, false},    // (A-128)*100/128
    {"Long Fuel Trim Bank 2",    "0109", "4109", "%%",     NULL, 1, -128, 0.78125, 0, 1, NULL, false},    // (A-128)*100/128
    {"Fuel Pressure",            "010A", "410A", "kPa",   NULL, 1, 0, 3, 0, 0, NULL, false},             // A*3
    {"Intake Manifold Pressure", "010B", "410B", "kPa",   NULL, 1, 0, 1, 0, 0, NULL, false},             // A
    {"Engine RPM",               "010C", "410C", "rpm",   NULL, 2, 0, 0.25, 0, 0, NULL, false},          // (A*256+B)/4
    {"Vehicle Speed",            "010D", "410D", "km/h",  NULL, 1, 0, 1, 0, 0, NULL, false},             // A
    {"Timing Advance",           "010E", "410E", "°",     NULL, 1, -128, 0.5, 0, 1, NULL, false},        // (A-128)/2
    {"Intake Air Temperature",   "010F", "410F", "°C",    NULL, 1, 0, 1, -40, 0, NULL, false},           // A-40
    {"MAF Air Flow Rate",        "0110", "4110", "g/s",   NULL, 2, 0, 0.01, 0, 2, NULL, false},          // (A*256+B)/100
    {"Throttle Position",        "0111", "4111", "%%",     NULL, 1, 0, 0.3922, 0, 1, NULL, false},        // A*100/255
    
    // Secondary Air and Oxygen Sensor PIDs
    {"Secondary Air Status",     "0112", "4112", "",      NULL, 1, 0, 0, 0, 0, parse_secondary_air_status, false},
    {"Oxygen Sensors Present",   "0113", "4113", "",      NULL, 1, 0, 0, 0, 0, parse_oxygen_sensors_present, false},
    {"O2 Sensor 1 Bank 1",       "0114", "4114", "V/%%",   NULL, 2, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false},
    {"O2 Sensor 2 Bank 1",       "0115", "4115", "V/%%",   NULL, 2, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false},
    {"O2 Sensor 3 Bank 1",       "0116", "4116", "V/%%",   NULL, 2, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false},
    {"O2 Sensor 4 Bank 1",       "0117", "4117", "V/%%",   NULL, 2, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false},
    {"O2 Sensor 1 Bank 2",       "0118", "4118", "V/%%",   NULL, 2, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false},
    {"O2 Sensor 2 Bank 2",       "0119", "4119", "V/%%",   NULL, 2, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false},
    {"O2 Sensor 3 Bank 2",       "011A", "411A", "V/%%",   NULL, 2, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false},
    {"O2 Sensor 4 Bank 2",       "011B", "411B", "V/%%",   NULL, 2, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false},
    {"OBD Standards",            "011C", "411C", "",      NULL, 1, 0, 0, 0, 0, parse_obd_standards, false},
    {"O2 Sensors Present",       "011D", "411D", "",      NULL, 1, 0, 0, 0, 0, parse_oxygen_sensors_present, false},
    {"Auxiliary Input Status",   "011E", "411E", "",      NULL, 1, 0, 1, 0, 0, NULL, false},             // A (bitfield)
    {"Run Time Since Start",     "011F", "411F", "s",     NULL, 2, 0, 1, 0, 0, NULL, false},             // A*256+B
    
          
    // Distance and Fuel Rail PIDs
    {"Distance with MIL On",     "0121", "4121", "km",    NULL, 2, 0, 1, 0, 0, NULL, false},             // A*256+B
    {"Fuel Rail Pressure",       "0122", "4122", "kPa",   NULL, 2, 0, 0.079, 0, 2, NULL, false},         // (A*256+B)*0.079
    {"Fuel Rail Gauge Pressure", "0123", "4123", "kPa",   NULL, 2, 0, 10, 0, 0, NULL, false},            // (A*256+B)*10
    
    // Most commonly used additional PIDs
    {"Fuel Tank Level",          "012F", "412F", "%%",     NULL, 1, 0, 0.3922, 0, 1, NULL, false},        // A*100/255
    {"Absolute Barometric Pressure", "0133", "4133", "kPa", NULL, 1, 0, 1, 0, 0, NULL, false},          // A
    {"Control Module Voltage",   "0142", "4142", "V",     NULL, 2, 0, 0.001, 0, 3, NULL, false},         // (A*256+B)/1000
    {"Absolute Load Value",      "0143", "4143", "%%",     NULL, 2, 0, 0.3922, 0, 1, NULL, false},        // (A*256+B)*100/255
    {"Relative Throttle Position", "0145", "4145", "%%",   NULL, 1, 0, 0.3922, 0, 1, NULL, false},        // A*100/255
    {"Ambient Air Temperature",  "0146", "4146", "°C",    NULL, 1, 0, 1, -40, 0, NULL, false},           // A-40
    {"Time Run with MIL On",     "014D", "414D", "min",   NULL, 2, 0, 1, 0, 0, NULL, false},             // A*256+B
    {"Time Since Codes Cleared", "014E", "414E", "min",   NULL, 2, 0, 1, 0, 0, NULL, false},             // A*256+B
    {"Fuel Type",                "0151", "4151", "",      NULL, 1, 0, 0, 0, 0, parse_fuel_type, false},
    {"Ethanol Fuel Percentage",  "0152", "4152", "%%",     NULL, 1, 0, 0.3922, 0, 1, NULL, false},        // A*100/255
    {"Engine Oil Temperature",   "015C", "415C", "°C",    NULL, 1, 0, 1, -40, 0, NULL, false},           // A-40
    {"Engine Fuel Rate",         "015E", "415E", "L/h",   NULL, 2, 0, 0.05, 0, 2, NULL, false},          // (A*256+B)*0.05
    {"Driver Demand Torque",     "0161", "4161", "%%",     NULL, 1, -125, 1, 0, 0, NULL, false},          // A-125
    {"Actual Engine Torque",     "0162", "4162", "%%",     NULL, 1, -125, 1, 0, 0, NULL, false},          // A-125
    {"Engine Reference Torque",  "0163", "4163", "Nm",    NULL, 2, 0, 1, 0, 0, NULL, false},             // A*256+B
    
    // ==================== COMMON MANUFACTURER-SPECIFIC EXAMPLES ====================
    // Note: Add manufacturer-specific PIDs here, example Kia/Hyundai:
    // {"Transmission Temp",        "21A0", "61A0", "°F",    "7E1", 1, 0, 0.75, -48, 1, NULL, false},    // Kia/Hyundai
    // {"Oil Temperature",          "2180", "6180", "°C",    "7E0", 1, 0, 1, -40, 0, NULL, false},       // Kia/Hyundai N-series
    
    // ==================== TRUNCATED FOR BREVITY ====================
    // Note: This table can be extended with the remaining 100+ PIDs from the OBD-II standard
    // including diesel-specific PIDs, turbo PIDs, EGT sensors, etc.
};
static const size_t pid_table_size = sizeof(pid_table) / sizeof(pid_table[0]);

// Helper function to log hex data
static void log_hex_data(const char* prefix, const uint8_t *data, uint16_t len) {
    #if OBD2_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "%s (%d bytes):", prefix, len);
    
    for (int i = 0; i < len; i += 16) {
        char hex_line[64] = {0};
        char ascii_line[20] = {0};
        int line_pos = 0;
        
        line_pos += sprintf(hex_line + line_pos, "  %04x: ", i);
        
        for (int j = 0; j < 16 && (i + j) < len; j++) {
            line_pos += sprintf(hex_line + line_pos, "%02x ", data[i + j]);
            ascii_line[j] = (data[i + j] >= 32 && data[i + j] < 127) ? data[i + j] : '.';
        }
        
        // Pad hex part if needed
        while (line_pos < 54) {
            hex_line[line_pos++] = ' ';
        }
        hex_line[line_pos] = '\0';
        ESP_LOGI(TAG, "%s|%s|", hex_line, ascii_line);
        
    }
    #endif
}

// STATE-AWARE PARSER: Track ELM327 command and update state
void obd2_track_elm327_command(const char *command) {
    uint32_t current_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS >= 2
    ESP_LOGI(TAG, "📝 TRACKING ELM327 COMMAND");
    ESP_LOGI(TAG, "  Command: '%s'", command ? command : "NULL");
    ESP_LOGI(TAG, "  Timestamp: %lu ms", current_time);
    ESP_LOGI(TAG, "  Commands tracked so far: %d", elm327_state.commands_tracked);
    #endif
    if (!command) {
        ESP_LOGW(TAG, "  ❌ NULL command received");
        return;
    }
    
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
    #if OBD2_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "  Normalized command: '%s'", cmd);
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📊 PREVIOUS STATE:");
    ESP_LOGI(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Protocol: %d", elm327_state.protocol);
    ESP_LOGI(TAG, "    Initialized: %s", elm327_state.initialized ? "YES" : "NO");
    #endif
    #endif
    // Update state based on command
    bool state_changed = false;
    
    if (strcmp(cmd, "ATZ") == 0) {
        // Reset to defaults
        elm327_state.echo_enabled = true;
        elm327_state.linefeeds_enabled = true;
        elm327_state.spaces_enabled = true;
        elm327_state.headers_enabled = false;
        elm327_state.protocol = 0;
        elm327_state.initialized = true;
        state_changed = true;
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  🔄 RESET COMMAND - All settings restored to defaults");
        #endif
    }
    else if (strcmp(cmd, "ATE0") == 0) {
        if (elm327_state.echo_enabled) state_changed = true;
        elm327_state.echo_enabled = false;
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "  📢 Echo disabled");
        #endif
    }
    else if (strcmp(cmd, "ATE1") == 0) {
        if (!elm327_state.echo_enabled) state_changed = true;
        elm327_state.echo_enabled = true;
        #if OBD2_VERBOSE_LOGS > 0
        ESP_LOGI(TAG, "  📢 Echo enabled");
        #endif
    }
    else if (strcmp(cmd, "ATL0") == 0) {
        if (elm327_state.linefeeds_enabled) state_changed = true;
        elm327_state.linefeeds_enabled = false;
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "  📄 Line feeds disabled");
        #endif
    }
    else if (strcmp(cmd, "ATL1") == 0) {
        if (!elm327_state.linefeeds_enabled) state_changed = true;
        elm327_state.linefeeds_enabled = true;
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "  📄 Line feeds enabled");
        #endif
    }
    else if (strcmp(cmd, "ATS0") == 0) {
        if (elm327_state.spaces_enabled) state_changed = true;
        elm327_state.spaces_enabled = false;
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "  ⌨️ Spaces disabled");
        #endif
    }
    else if (strcmp(cmd, "ATS1") == 0) {
        if (!elm327_state.spaces_enabled) state_changed = true;
        elm327_state.spaces_enabled = true;
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "  ⌨️ Spaces enabled");
        #endif
    }
    else if (strcmp(cmd, "ATH0") == 0) {
        if (elm327_state.headers_enabled) state_changed = true;
        elm327_state.headers_enabled = false;
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "  📋 Headers disabled");
        #endif
    }
    else if (strcmp(cmd, "ATH1") == 0) {
        if (!elm327_state.headers_enabled) state_changed = true;
        elm327_state.headers_enabled = true;
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "  📋 Headers enabled");
        #endif
    }
    else if (strncmp(cmd, "ATSP", 4) == 0 && strlen(cmd) >= 5) {
        uint8_t new_protocol = cmd[4] - '0';
        if (new_protocol != elm327_state.protocol) state_changed = true;
        elm327_state.protocol = new_protocol;
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  🔌 Protocol set to %d", elm327_state.protocol);
        #endif
    }
    else {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  📝 Non-configuration command (no state change)");
        #endif
    }
    
    // Update tracking info
    elm327_state.commands_tracked++;
    elm327_state.last_update_time = current_time;
    
    // Log new state if changed
    #if OBD2_VERBOSE_LOGS == 2
    if (state_changed) {
        ESP_LOGI(TAG, "  📊 NEW STATE:");
        ESP_LOGI(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
        ESP_LOGI(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
        ESP_LOGI(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
        ESP_LOGI(TAG, "    Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
        ESP_LOGI(TAG, "    Protocol: %d", elm327_state.protocol);
        ESP_LOGI(TAG, "    Initialized: %s", elm327_state.initialized ? "YES" : "NO");
        ESP_LOGI(TAG, "  ✅ State updated successfully");
    } else {
        ESP_LOGI(TAG, "  ➡️ State unchanged");
    }
    
    ESP_LOGI(TAG, "  📈 Total commands tracked: %d", elm327_state.commands_tracked);
    #endif
}

// STATE-AWARE PARSER: Parse based on known configuration
static void parse_based_on_state(const char *raw_response, char *pid_code, char *data_part,
                                 size_t pid_size, size_t data_size) {
    uint32_t parse_start_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 STARTING STATE-AWARE PARSING");
    ESP_LOGI(TAG, "  Parse start time: %lu ms", parse_start_time);
    ESP_LOGI(TAG, "  Raw response length: %zu", strlen(raw_response));
    #endif
    
    // Use static buffer instead of stack allocation
    strncpy(g_working_buffer, raw_response, sizeof(g_working_buffer) - 1);
    g_working_buffer[sizeof(g_working_buffer) - 1] = '\0';
    #if OBD2_VERBOSE_LOGS > 0
    
    ESP_LOGI(TAG, "  📥 Input: '%s'", g_working_buffer);
    #if OBD2_VERBOSE_LOGS ==2
    ESP_LOGI(TAG, "  📊 Current parser state:");
    ESP_LOGI(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Protocol: %d", elm327_state.protocol);
    ESP_LOGI(TAG, "    State initialized: %s", elm327_state.initialized ? "YES" : "NO");
    #endif
    #endif
    // Step 1: Remove line feeds if enabled
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔧 STEP 1: Line feed processing");
    #endif
    if (elm327_state.linefeeds_enabled) {
        char *pos;
        int removed = 0;
        while ((pos = strchr(g_working_buffer, '\r')) != NULL) { *pos = ' '; removed++; }
        while ((pos = strchr(g_working_buffer, '\n')) != NULL) { *pos = ' '; removed++; }
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "    Line feeds enabled - removed %d LF characters", removed);
        #endif
    } else {
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "    Line feeds disabled - no removal needed");
        #endif
    }
    #if OBD2_VERBOSE_LOGS ==2
    ESP_LOGI(TAG, "    After LF processing: '%s'", g_working_buffer);
    #endif

    // Step 2: Remove prompt character
    #if OBD2_VERBOSE_LOGS ==2
    ESP_LOGI(TAG, "  🔧 STEP 2: Prompt character removal");
    #endif

    char *pos;
    int prompts_removed = 0;
    while ((pos = strchr(g_working_buffer, '>')) != NULL) { 
        *pos = ' '; 
        prompts_removed++; 
    }
    #if OBD2_VERBOSE_LOGS ==2
    ESP_LOGI(TAG, "    Removed %d prompt characters", prompts_removed);
    ESP_LOGI(TAG, "    After prompt removal: '%s'", g_working_buffer);
    #endif

    // Step 3: Remove echo if enabled
    #if OBD2_VERBOSE_LOGS ==2
    ESP_LOGI(TAG, "  🔧 STEP 3: Echo removal processing");
    #endif

    if (elm327_state.echo_enabled) {
        #if OBD2_VERBOSE_LOGS ==2
        ESP_LOGI(TAG, "    Echo enabled - checking for echo patterns");
        #endif

        // Check against all known PID requests
        bool echo_found = false;
        for (size_t i = 0; i < pid_table_size; i++) {
            const char *request = pid_table[i].request_pid;
            
            // Check with spaces if spaces are enabled
            if (elm327_state.spaces_enabled) {
                char spaced_request[16];
                if (strlen(request) == 4) {
                    snprintf(spaced_request, sizeof(spaced_request), "%c%c %c%c", 
                            request[0], request[1], request[2], request[3]);
                    
                    char *echo_pos = strstr(g_working_buffer, spaced_request);
                    if (echo_pos) {
                        size_t echo_len = strlen(spaced_request);
                        memmove(echo_pos, echo_pos + echo_len, strlen(echo_pos + echo_len) + 1);
                        #if OBD2_VERBOSE_LOGS ==2
                        ESP_LOGI(TAG, "    ✅ Removed spaced echo: '%s'", spaced_request);
                        #endif
                        echo_found = true;
                        break;
                    }
                }
            }
            
            // Check for non-spaced echo
            char *echo_pos = strstr(g_working_buffer, request);
            if (echo_pos) {
                size_t echo_len = strlen(request);
                memmove(echo_pos, echo_pos + echo_len, strlen(echo_pos + echo_len) + 1);
                #if OBD2_VERBOSE_LOGS ==2
                ESP_LOGI(TAG, "    ✅ Removed echo: '%s'", request);
                #endif
                echo_found = true;
                break;
            }
        }
        #if OBD2_VERBOSE_LOGS == 2
        if (!echo_found) {
            ESP_LOGI(TAG, "    No recognized echo pattern found");
        }
        #endif

    } else {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "    Echo disabled - no echo removal");
        #endif
    }
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "    After echo removal: '%s'", g_working_buffer);
    #endif
    
    // Step 4: Handle spaces in response
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔧 STEP 4: Space processing");
    #endif
    if (elm327_state.spaces_enabled) {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "    Spaces enabled - normalizing by removing spaces");
        #endif
        
        // Remove spaces to normalize - use static buffer to avoid stack allocation
        static char no_spaces[512];
        int write_pos = 0;
        int spaces_removed = 0;
        
        for (int read_pos = 0; g_working_buffer[read_pos] && write_pos < sizeof(no_spaces) - 1; read_pos++) {
            if (g_working_buffer[read_pos] != ' ') {
                no_spaces[write_pos++] = toupper((unsigned char)g_working_buffer[read_pos]);
            } else {
                spaces_removed++;
            }
        }
        no_spaces[write_pos] = '\0';
        strcpy(g_working_buffer, no_spaces);
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "    Removed %d spaces and converted to uppercase", spaces_removed);
        #endif
    } else {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "    Spaces disabled - just converting to uppercase");
        #endif
        for (int i = 0; g_working_buffer[i]; i++) {
            g_working_buffer[i] = toupper((unsigned char)g_working_buffer[i]);
        }
    }
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "    After space processing: '%s'", g_working_buffer);
    #endif
    
    // Step 5: Handle CAN headers if enabled
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔧 STEP 5: CAN header processing");
    #endif
    if (elm327_state.headers_enabled) {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "    Headers enabled - checking for CAN header removal");
        #endif
        
        if (strlen(g_working_buffer) >= 5) {
            unsigned int can_id, length;
            int parsed = sscanf(g_working_buffer, "%3X%2X", &can_id, &length);
            
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    Header parse attempt: ID=0x%03X, Length=0x%02X, parsed=%d", 
                     can_id, length, parsed);
            #endif
            
            if (parsed == 2 && ((can_id >= 0x7E0 && can_id <= 0x7EF) || can_id == 0x7DF)) {
                
                memmove(g_working_buffer, g_working_buffer + 5, strlen(g_working_buffer) - 5 + 1);
                #if OBD2_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    ✅ Valid CAN header detected - removing 5 characters");
                ESP_LOGI(TAG, "    After header removal: '%s'", g_working_buffer);
                #endif
            } else {
                #if OBD2_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    No valid CAN header pattern found");
                #endif
            }
        } else {
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    Response too short for CAN header");
            #endif
        }
    } else {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "    Headers disabled - checking for unexpected headers");
        #endif
        
        if (strlen(g_working_buffer) >= 5) {
            unsigned int can_id, length;
            int parsed = sscanf(g_working_buffer, "%3X%2X", &can_id, &length);
            
            if (parsed == 2 && ((can_id >= 0x7E0 && can_id <= 0x7EF) || can_id == 0x7DF)) {
                ESP_LOGW(TAG, "    ⚠️ UNEXPECTED CAN HEADER DETECTED!");
                ESP_LOGW(TAG, "    Headers disabled but found: ID=0x%03X, Length=0x%02X", can_id, length);
                ESP_LOGW(TAG, "    State tracking may be incorrect - forcing removal");
                memmove(g_working_buffer, g_working_buffer + 5, strlen(g_working_buffer) - 5 + 1);
                #if OBD2_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    After forced header removal: '%s'", g_working_buffer);
                #endif
            } else {
                #if OBD2_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    No headers found (as expected)");
                #endif
            }
        }
    }
    
    // Step 6: Extract PID and data
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔧 STEP 6: PID and data extraction");
    ESP_LOGI(TAG, "    Final normalized response: '%s'", g_working_buffer);
    ESP_LOGI(TAG, "    Response length: %zu", strlen(g_working_buffer));
    #endif
    if (strlen(g_working_buffer) >= 4) {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "    Checking for 41XX pattern...");
        ESP_LOGI(TAG, "    First 4 chars: '%c%c%c%c'", 
                 g_working_buffer[0], g_working_buffer[1], g_working_buffer[2], g_working_buffer[3]);
        ESP_LOGI(TAG, "    Is hex digit checks: %d %d %d %d",
                 isxdigit((unsigned char)g_working_buffer[0]),
                 isxdigit((unsigned char)g_working_buffer[1]),
                 isxdigit((unsigned char)g_working_buffer[2]),
                 isxdigit((unsigned char)g_working_buffer[3]));
        #endif
        
        if (g_working_buffer[0] == '4' && g_working_buffer[1] == '1' &&
            isxdigit((unsigned char)g_working_buffer[2]) && isxdigit((unsigned char)g_working_buffer[3])) {
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    ✅ Valid 41XX pattern found");
            #endif
            
            // Extract PID code
            if (pid_size >= 5) {
                strncpy(pid_code, g_working_buffer, 4);
                pid_code[4] = '\0';
                #if OBD2_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    PID code extracted: '%s'", pid_code);
                #endif
            }
            
            // Extract data part
            if (strlen(g_working_buffer) > 4 && data_size > 0) {
                size_t data_len = strlen(g_working_buffer) - 4;
                size_t copy_len = (data_len < data_size - 1) ? data_len : data_size - 1;
                strncpy(data_part, g_working_buffer + 4, copy_len);
                data_part[copy_len] = '\0';
                #if OBD2_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    Data part extracted: '%s' (%zu bytes)", data_part, copy_len);
                #endif
            } else {
                ESP_LOGW(TAG, "    No data part available");
                data_part[0] = '\0';
            }
            #if OBD2_VERBOSE_LOGS > 0
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    ✅ EXTRACTION SUCCESSFUL");
            #endif
            ESP_LOGI(TAG, "      PID: '%s'", pid_code);
            ESP_LOGI(TAG, "      Data: '%s'", data_part);
            #endif
        } else {
            ESP_LOGE(TAG, "    ❌ NO VALID 41XX PATTERN FOUND");
            ESP_LOGE(TAG, "    Response does not match OBD2 format");
            pid_code[0] = '\0';
            data_part[0] = '\0';
        }
    } else {
        ESP_LOGE(TAG, "    ❌ RESPONSE TOO SHORT");
        ESP_LOGE(TAG, "    Minimum length for OBD2 response is 4 characters");
        pid_code[0] = '\0';
        data_part[0] = '\0';
    }
    
    uint32_t parse_end_time = esp_timer_get_time() / 1000;
    uint32_t parse_duration = parse_end_time - parse_start_time;
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📊 PARSING COMPLETE");
    ESP_LOGI(TAG, "    Parse duration: %lu ms", parse_duration);
    ESP_LOGI(TAG, "    Success: %s", (strlen(pid_code) > 0) ? "YES" : "NO");
    #endif
}

esp_err_t obd2_init(obd2_response_cb_t callback) {
    uint32_t init_start_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "🚀 INITIALIZING OBD2 MODULE");
    ESP_LOGI(TAG, "  Initialization start time: %lu ms", init_start_time);
    ESP_LOGI(TAG, "  Callback function: %p", (void*)callback);
    #endif
    response_callback = callback;
    
    // Initialize with ELM327 defaults
    elm327_state.echo_enabled = true;
    elm327_state.linefeeds_enabled = true;
    elm327_state.spaces_enabled = true;
    elm327_state.headers_enabled = false;
    elm327_state.protocol = 0;
    elm327_state.initialized = false;  // Will be true after first ATZ
    elm327_state.last_update_time = init_start_time;
    elm327_state.commands_tracked = 0;
    
    // Initialize parse statistics
    memset(&parse_stats, 0, sizeof(parse_stats));
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📊 ELM327 state initialized:");
    ESP_LOGI(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Headers: %s", elm327_state.headers_enabled ? "OFF" : "OFF");
    ESP_LOGI(TAG, "    Protocol: %d (auto)", elm327_state.protocol);
    
    ESP_LOGI(TAG, "  📋 Available PIDs:");
    for (size_t i = 0; i < pid_table_size; i++) {
        ESP_LOGI(TAG, "    %zu: %s (%s -> %s) [%s]", i, 
                 pid_table[i].name, 
                 pid_table[i].request_pid, 
                 pid_table[i].response_pid, 
                 pid_table[i].unit);
    }
    #endif
    
    #if OBD2_VERBOSE_LOGS > 0
    uint32_t init_end_time = esp_timer_get_time() / 1000;
    uint32_t init_duration = init_end_time - init_start_time;
    
    ESP_LOGI(TAG, "✅ OBD2 MODULE INITIALIZATION COMPLETE");
    ESP_LOGI(TAG, "  Initialization duration: %lu ms", init_duration);
    ESP_LOGI(TAG, "  Total PIDs available: %zu", pid_table_size);
    ESP_LOGI(TAG, "  State-aware parser enabled");
    #endif
    return ESP_OK;
}

size_t obd2_get_pid_count(void) {
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📊 PID count requested: %zu", pid_table_size);
    #endif
    return pid_table_size;
}

const char* obd2_get_pid_request(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for request: %zu (max: %zu)", index, pid_table_size - 1);
        return NULL;
    }
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📤 PID request %zu: %s", index, pid_table[index].request_pid);
    #endif
    return pid_table[index].request_pid;
}

const char* obd2_get_pid_name(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for name: %zu (max: %zu)", index, pid_table_size - 1);
        return NULL;
    }
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🏷️ PID name %zu: %s", index, pid_table[index].name);
    #endif
    return pid_table[index].name;
}

const char* obd2_get_pid_unit(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for unit: %zu (max: %zu)", index, pid_table_size - 1);
        return NULL;
    }
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📏 PID unit %zu: %s", index, pid_table[index].unit);
    #endif
    return pid_table[index].unit;
}

esp_err_t obd2_send_pid_by_index(size_t index) {
    uint32_t request_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📤 SENDING PID BY INDEX");
    ESP_LOGI(TAG, "  Index: %zu", index);
    ESP_LOGI(TAG, "  Request time: %lu ms", request_time);
    #endif
    
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index: %zu (max: %zu)", index, pid_table_size - 1);
        return ESP_ERR_INVALID_ARG;
    }
    
    pid_info_t *pid_info = &pid_table[index];
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📋 PID details:");
    ESP_LOGI(TAG, "    Name: %s", pid_info->name);
    ESP_LOGI(TAG, "    Request: %s", pid_info->request_pid);
    ESP_LOGI(TAG, "    Expected response: %s", pid_info->response_pid);
    ESP_LOGI(TAG, "    Unit: %s", pid_info->unit);
    #endif
    
  
    const char *pid = pid_info->request_pid;
    esp_err_t result = obd2_send_pid(pid);
    
    if (result == ESP_OK) {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ PID request sent successfully");
        #endif
    } else {
        ESP_LOGE(TAG, "❌ PID request failed: %s", esp_err_to_name(result));
    }
    clear_obd2_static_buffers();
    return result;
}

static void set_current_support_pid(const char* pid_request) {
    current_support_pid_request = pid_request;
}

esp_err_t obd2_send_pid(const char *pid) {
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📤 SENDING PID COMMAND");
    ESP_LOGI(TAG, "  PID: %s", pid ? pid : "NULL");
    #endif
    
    if (!pid) {
        ESP_LOGE(TAG, "❌ NULL PID provided");
        return ESP_ERR_INVALID_ARG;
    }
    
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "%s\r", pid);
    #if OBD2_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "  Full command: '%s'", cmd);
    ESP_LOGI(TAG, "  Command length: %zu", strlen(cmd));
    #endif

    if (pid && (strcmp(pid, "0100") == 0 || strcmp(pid, "0120") == 0 || 
                strcmp(pid, "0140") == 0 || strcmp(pid, "0160") == 0)) {
        set_current_support_pid(pid);
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "📍 Tracking support PID request: %s", pid);
        #endif
    }
    
    esp_err_t ret = elm327_send_command(cmd, strlen(cmd));
    if (ret != ESP_OK) {
        #if OBD2_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "❌ ELM327 send failed: %s", esp_err_to_name(ret));
        #endif
        return ret;
    }
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ PID command sent to ELM327");
    #endif
    return ESP_OK;
}

void obd2_parse_response(const uint8_t *data, uint16_t len) {
    uint32_t parse_start_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "=== OBD2 RESPONSE PARSER START ===");
    ESP_LOGI(TAG, "📥 Parse request time: %lu ms", parse_start_time);
    ESP_LOGI(TAG, "📦 Response data length: %d bytes", len);
    #endif
    
    parse_stats.total_responses++;
    parse_stats.last_response_time = parse_start_time;
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📊 Parser statistics:");
    ESP_LOGI(TAG, "  Total responses: %d", parse_stats.total_responses);
    ESP_LOGI(TAG, "  Successful parses: %d", parse_stats.successful_parses);
    ESP_LOGI(TAG, "  Failed parses: %d", parse_stats.failed_parses);
    ESP_LOGI(TAG, "  Unknown PIDs: %d", parse_stats.unknown_pids);
    ESP_LOGI(TAG, "  Error responses: %d", parse_stats.error_responses);
    
    if (parse_stats.total_responses > 1) {
        float success_rate = (100.0 * parse_stats.successful_parses) / parse_stats.total_responses;
        ESP_LOGI(TAG, "  Overall success rate: %.1f%%", success_rate);
    }
    #endif
    // Log raw data
    log_hex_data("📥 RAW RESPONSE DATA", data, len);
    
    // Use static buffer to avoid stack allocation
    static char response[512];
    if (len >= sizeof(response)) {
        #if OBD2_VERBOSE_LOGS > 0
        ESP_LOGW(TAG, "⚠️ Response too large, truncating from %d to %zu bytes", len, sizeof(response) - 1);
        #endif
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📋 Response as string: '%s'", response);
    ESP_LOGI(TAG, "🔧 Current ELM327 parser state:");
    ESP_LOGI(TAG, "  Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "  Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "  Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "  Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "  Protocol: %d", elm327_state.protocol);
    ESP_LOGI(TAG, "  State initialized: %s", elm327_state.initialized ? "YES" : "NO");
    #endif
    // Pre-check for error responses
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 Checking for error responses...");
    #endif
    if (strstr(response, "NO DATA") || strstr(response, "ERROR") || 
        strstr(response, "UNABLE TO CONNECT") || strstr(response, "BUS INIT") ||
        strstr(response, "CAN ERROR") || strstr(response, "?")) {
        
        parse_stats.error_responses++;
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "❌ ERROR RESPONSE DETECTED");
        ESP_LOGW(TAG, "  Error type: %s", response);
        ESP_LOGW(TAG, "  Total error responses: %d", parse_stats.error_responses);
        #endif
        
        strncpy(parse_stats.last_failed_response, response, sizeof(parse_stats.last_failed_response) - 1);
        parse_stats.last_failed_response[sizeof(parse_stats.last_failed_response) - 1] = '\0';
        
        if (response_callback) {
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "📤 Forwarding error to callback");
            #endif
            response_callback("Error", response);
        }
        return;
    }
    
    // Pre-check for ELM327 info responses
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 Checking for ELM327 info responses...");
    #endif
    if (strstr(response, "ELM327") || strstr(response, "ELM 327") ||
        (strstr(response, "OK") && strlen(response) < 10) || 
        strlen(response) == 0) {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "📋 ELM327 info response detected - ignoring");
        ESP_LOGI(TAG, "  Response: '%s'", response);
        #endif
        return;
    }

    // Parse using known state - use static globals to avoid stack allocation
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 Starting state-aware parsing...");
    #endif
    memset(g_pid_code, 0, sizeof(g_pid_code));
    memset(g_data_part, 0, sizeof(g_data_part));
    
    parse_based_on_state(response, g_pid_code, g_data_part, sizeof(g_pid_code), sizeof(g_data_part));
    
    if (strlen(g_pid_code) == 0) {
        parse_stats.failed_parses++;
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "❌ PARSING FAILED");
        ESP_LOGW(TAG, "  Could not extract PID from response");
        ESP_LOGW(TAG, "  Total failed parses: %d", parse_stats.failed_parses);
        #endif
        
        strncpy(parse_stats.last_failed_response, response, sizeof(parse_stats.last_failed_response) - 1);
        parse_stats.last_failed_response[sizeof(parse_stats.last_failed_response) - 1] = '\0';
        
        if (response_callback) {
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "📤 Forwarding parse error to callback");
            #endif
            response_callback("Parse Error", response);
        }
        return;
    }
    #if OBD2_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "✅ PARSING SUCCESSFUL");
    ESP_LOGI(TAG, "  Extracted PID: '%s'", g_pid_code);
    ESP_LOGI(TAG, "  Extracted data: '%s'", g_data_part);
    #endif
    // Match against known PIDs
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 Searching for matching PID...");
    #endif
    bool found = false;
    for (size_t i = 0; i < pid_table_size; i++) {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGD(TAG, "  Checking PID %zu: %s vs %s", i, g_pid_code, pid_table[i].response_pid);
        #endif
        if (strcmp(g_pid_code, pid_table[i].response_pid) == 0) {
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "✅ PID MATCH FOUND");
            ESP_LOGI(TAG, "  Index: %zu", i);
            ESP_LOGI(TAG, "  Name: %s", pid_table[i].name);
            ESP_LOGI(TAG, "  Expected PID: %s", pid_table[i].response_pid);
            ESP_LOGI(TAG, "  Unit: %s", pid_table[i].unit);
            #endif
            
            // Update PID statistics
            strncpy(parse_stats.last_successful_pid, g_pid_code, sizeof(parse_stats.last_successful_pid) - 1);
            parse_stats.last_successful_pid[sizeof(parse_stats.last_successful_pid) - 1] = '\0';
            
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "🔧 Calling parsing function...");
            #endif
            char parsed_value[64];
            if (pid_table[i].parse_fn) {
                pid_table[i].parse_fn(g_data_part, parsed_value, sizeof(parsed_value));
            }
            else{
                transform_pid_value(g_data_part,pid_table[i].data_bytes, 
                                    pid_table[i].pre_offset, pid_table[i].scale, 
                                    pid_table[i].post_offset,pid_table[i].decimal_places,
                                     parsed_value, sizeof(parsed_value));
            }

            char final_value[128];
            snprintf(final_value, sizeof(final_value), "%s %s", parsed_value, pid_table[i].unit);
            
            #if OBD2_VERBOSE_LOGS > 0
            ESP_LOGI(TAG, "✅ VALUE PARSING COMPLETE");
            ESP_LOGI(TAG, "  Parsed value: %s", parsed_value);
            ESP_LOGI(TAG, "  Final value: %s", final_value);
            #endif
            
            parse_stats.successful_parses++;
            
            if (response_callback) {
                #if OBD2_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "📤 Forwarding result to callback");
                #endif
                response_callback(pid_table[i].name, final_value);
            }
            
            found = true;
            break;
        }
    }
    
    if (!found) {
        parse_stats.unknown_pids++;
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "❌ UNKNOWN PID");
        ESP_LOGW(TAG, "  PID: %s", g_pid_code);
        ESP_LOGW(TAG, "  Data: %s", g_data_part);
        ESP_LOGW(TAG, "  Total unknown PIDs: %d", parse_stats.unknown_pids);
        #endif
        
        if (response_callback) {
            // Ensure safe formatting - truncate data_part if needed
            char safe_data[240];  // Leave room for pid_code + ": " + null terminator
            size_t data_len = strlen(g_data_part);
            if (data_len >= sizeof(safe_data)) {
                strncpy(safe_data, g_data_part, sizeof(safe_data) - 1);
                safe_data[sizeof(safe_data) - 1] = '\0';
                #if OBD2_VERBOSE_LOGS == 2
                ESP_LOGW(TAG, "  Data truncated for display (original: %zu chars)", data_len);
                #endif
            } else {
                strcpy(safe_data, g_data_part);
            }
            
            char unknown_msg[256];  // Increased buffer size
            snprintf(unknown_msg, sizeof(unknown_msg), "%s: %s", g_pid_code, safe_data);
            #if OBD2_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "📤 Forwarding unknown PID to callback: %s", unknown_msg);
            #endif
            response_callback("Unknown PID", unknown_msg);
        }
    }
    
    uint32_t parse_end_time = esp_timer_get_time() / 1000;
    uint32_t parse_duration = parse_end_time - parse_start_time;
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📊 FINAL PARSING STATISTICS:");
    ESP_LOGI(TAG, "  Parse duration: %lu ms", parse_duration);
    ESP_LOGI(TAG, "  Result: %s", found ? "SUCCESS" : "UNKNOWN PID");
    ESP_LOGI(TAG, "  Total responses processed: %d", parse_stats.total_responses);
    ESP_LOGI(TAG, "  Overall success rate: %.1f%%", 
             (parse_stats.total_responses > 0) ? 
             (100.0 * parse_stats.successful_parses / parse_stats.total_responses) : 0.0);
    
    ESP_LOGI(TAG, "=== OBD2 RESPONSE PARSER END ===");
    #endif
}

void clear_obd2_static_buffers(void) {
    // These are the static buffers from obd2.c that accumulate data:
    // extern char g_working_buffer[512];
    // extern char g_pid_code[8]; 
    // extern char g_data_part[256];
    
    // If you can't access them as extern, add this function inside obd2.c:
    memset(g_working_buffer, 0, sizeof(g_working_buffer));
    memset(g_pid_code, 0, sizeof(g_pid_code));
    memset(g_data_part, 0, sizeof(g_data_part));
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGD(TAG, "🧹 Cleared OBD2 static buffers");
    #endif
}

esp_err_t transform_pid_value(const char *hex_data, 
                              uint8_t data_bytes,
                              float pre_offset,
                              float scale, 
                              float post_offset,
                              uint8_t decimal_places,
                              char *output, 
                              size_t output_size) {
    unsigned int raw_value = 0;
    float result;
    
    if (data_bytes == 1) {
        sscanf(hex_data, "%2x", &raw_value);
    } else if (data_bytes == 2) {
        unsigned int byte_a, byte_b;
        sscanf(hex_data, "%2x%2x", &byte_a, &byte_b);
        raw_value = (byte_a * 256) + byte_b;
    } else if (data_bytes == 4) {
        unsigned int a, b, c, d;
        sscanf(hex_data, "%2x%2x%2x%2x", &a, &b, &c, &d);
        raw_value = (a << 24) + (b << 16) + (c << 8) + d;
    } else {
        return ESP_ERR_INVALID_ARG;
    }
    
    // Universal formula: (raw + pre_offset) * scale + post_offset
    result = (raw_value + pre_offset) * scale + post_offset;
    
    // Format based on decimal_places
    char format_str[16];
    snprintf(format_str, sizeof(format_str), "%%.%df", decimal_places);
    snprintf(output, output_size, format_str, result);
    
    return ESP_OK;
}

static void parse_supported_pids(const char *value, char *output, size_t output_size) {
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 PARSING PID SUPPORT BITMAP");
    ESP_LOGI(TAG, "  Input value: '%s'", value ? value : "NULL");
    #endif
    
    if (!value || strlen(value) < 8) {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "❌ Invalid PID support data");
        #endif
        snprintf(output, output_size, "Invalid data");
        return;
    }
    
    // Parse 4-byte bitmap
    unsigned int a, b, c, d;
    if (sscanf(value, "%2x%2x%2x%2x", &a, &b, &c, &d) != 4) {
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "❌ Failed to parse PID support bitmap");
        #endif
        snprintf(output, output_size, "Parse error");
        return;
    }
    
    // Combine into 32-bit bitmap
    uint32_t bitmap = (a << 24) | (b << 16) | (c << 8) | d;
    int total_count = __builtin_popcount(bitmap);
    #if OBD2_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📊 PID Support bitmap: %08lX (%d PIDs supported)", 
             (unsigned long)bitmap, total_count);
    #endif   
    
    // CORRECTED: Determine base_pid from tracked support PID request
    uint8_t base_pid = 0x01; // Default to 01-20 range
    
    if (current_support_pid_request) {
        if (strcmp(current_support_pid_request, "0100") == 0) base_pid = 0x01;
        else if (strcmp(current_support_pid_request, "0120") == 0) base_pid = 0x21;
        else if (strcmp(current_support_pid_request, "0140") == 0) base_pid = 0x41;
        else if (strcmp(current_support_pid_request, "0160") == 0) base_pid = 0x61;
        
        #if OBD2_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🎯 Determined PID range %02X-%02X from request %s", 
                 base_pid, base_pid + 0x1F, current_support_pid_request);
        #endif
    }
    
    // Mark individual PIDs as supported (KEEP YOUR EXISTING CODE)
    int marked_count = 0;
    
    if (base_pid > 0) {
        for (int bit = 0; bit < 32; bit++) {
            if (bitmap & (1UL << (31 - bit))) {  // MSB first
                uint8_t pid_num = base_pid + bit;
                char pid_request[8];
                char pid_response[8];
                
                snprintf(pid_request, sizeof(pid_request), "01%02X", pid_num);
                snprintf(pid_response, sizeof(pid_response), "41%02X", pid_num);
                
                // Find and mark PID in table (KEEP YOUR EXISTING CODE)
                for (size_t i = 0; i < pid_table_size; i++) {
                    if (strcmp(pid_table[i].request_pid, pid_request) == 0 ||
                        strcmp(pid_table[i].response_pid, pid_response) == 0) {
                        
                        if (!pid_table[i].is_supported) {  // Only log new discoveries
                            pid_table[i].is_supported = true;
                            marked_count++;
                            ESP_LOGI(TAG, "✅ PID %02X (%s) marked as SUPPORTED", 
                                     pid_num, pid_table[i].name);
                        }
                        break;
                    }
                }
            }
        }
        #if OBD2_VERBOSE_LOGS > 0
        ESP_LOGI(TAG, "📈 PID Discovery Summary:");
        ESP_LOGI(TAG, "   Range: %02X-%02X", base_pid, base_pid + 0x1F);
        ESP_LOGI(TAG, "   Total bits set: %d", total_count);
        ESP_LOGI(TAG, "   PIDs marked in table: %d", marked_count);
        #endif
    } else {
        #if OBD2_VERBOSE_LOGS > 0
        ESP_LOGW(TAG, "⚠️ Could not determine PID range for bitmap");
        #endif
    }
    
    // Return user-friendly message (KEEP YOUR EXISTING CODE)
    snprintf(output, output_size, "%d PIDs", total_count);
}

static void parse_monitor_status(const char *value, char *output, size_t output_size) {
    unsigned int a, b, c, d;
    if (sscanf(value, "%2x%2x%2x%2x", &a, &b, &c, &d) == 4) {
        bool mil_on = (a & 0x80) != 0;
        uint8_t dtc_count = a & 0x7F;
        snprintf(output, output_size, "MIL:%s DTCs:%d", 
                 mil_on ? "ON" : "OFF", dtc_count);
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_fuel_system_status(const char *value, char *output, size_t output_size) {
    unsigned int sys1, sys2;
    if (sscanf(value, "%2x%2x", &sys1, &sys2) == 2) {
        const char* status[] = {"Off", "Open-Cold", "Closed", "", "Open-Load", "", "", "", "Open-Fault"};
        if (sys1 < 9) {
            snprintf(output, output_size, "%s", status[sys1]);
        } else {
            snprintf(output, output_size, "Unknown:%d", sys1);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_secondary_air_status(const char *value, char *output, size_t output_size) {
    unsigned int status;
    if (sscanf(value, "%2x", &status) == 1) {
        const char* air_status[] = {"", "Upstream", "Downstream", "", "Outside/Off", "", "", "", "Pump On"};
        if (status < 9) {
            snprintf(output, output_size, "%s", air_status[status]);
        } else {
            snprintf(output, output_size, "Unknown:%d", status);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_oxygen_sensors_present(const char *value, char *output, size_t output_size) {
    unsigned int sensors;
    if (sscanf(value, "%2x", &sensors) == 1) {
        snprintf(output, output_size, "B1:%d B2:%d", 
                 __builtin_popcount(sensors & 0x0F),
                 __builtin_popcount((sensors & 0xF0) >> 4));
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_obd_standards(const char *value, char *output, size_t output_size) {
    unsigned int std;
    if (sscanf(value, "%2x", &std) == 1) {
        const char* standards[] = {"", "OBD-II CARB", "OBD EPA", "OBD/OBD-II", "OBD-I", 
                                   "NO OBD", "EOBD", "EOBD/OBD-II", "EOBD/OBD", "EOBD/OBD/OBD-II",
                                   "JOBD", "JOBD/OBD-II", "JOBD/EOBD", "JOBD/EOBD/OBD-II"};
        if (std > 0 && std < 14) {
            snprintf(output, output_size, "%s", standards[std]);
        } else {
            snprintf(output, output_size, "Standard:%d", std);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_fuel_type(const char *value, char *output, size_t output_size) {
    unsigned int fuel;
    if (sscanf(value, "%2x", &fuel) == 1) {
        const char* fuels[] = {"N/A", "Gasoline", "Methanol", "Ethanol", "Diesel", "LPG", 
                               "CNG", "Propane", "Electric", "Bifuel-Gas", "Bifuel-Methanol", 
                               "Bifuel-Ethanol", "Bifuel-LPG", "Bifuel-CNG", "Bifuel-Propane", "Bifuel-Electric"};
        if (fuel < 16) {
            snprintf(output, output_size, "%s", fuels[fuel]);
        } else {
            snprintf(output, output_size, "Type:%d", fuel);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_oxygen_sensor_voltage(const char *value, char *output, size_t output_size) {
    unsigned int volt, trim;
    if (sscanf(value, "%2x%2x", &volt, &trim) == 2) {
        float voltage = volt * 0.005f;  // 5mV per count
        float fuel_trim = (trim == 0xFF) ? 0 : (trim - 128) * 100.0f / 128.0f;
        snprintf(output, output_size, "%.3fV %.1f%%", voltage, fuel_trim);
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_oxygen_sensor_lambda(const char *value, char *output, size_t output_size) {
    unsigned int lambda_high, lambda_low, volt_high, volt_low;
    if (sscanf(value, "%2x%2x%2x%2x", &lambda_high, &lambda_low, &volt_high, &volt_low) == 4) {
        float lambda = ((lambda_high * 256) + lambda_low) / 32768.0f;
        float voltage = ((volt_high * 256) + volt_low) / 8192.0f;
        snprintf(output, output_size, "λ%.3f %.3fV", lambda, voltage);
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_tire_pressures(const char *value, char *output, size_t output_size) {
    // Complex multi-token parsing for Hyundai/Kia tire pressure system
    // This is a simplified version - full implementation would parse all 32 bytes
    unsigned int fl, fr, rl, rr;
    if (sscanf(value, "%*18s%2x%*6s%2x%*6s%2x%*6s%2x", &fl, &fr, &rl, &rr) == 4) {
        snprintf(output, output_size, "FL:%.1f FR:%.1f RL:%.1f RR:%.1f", 
                 fl/5.0f, fr/5.0f, rl/5.0f, rr/5.0f);
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_dtc_list(const char *value, char *output, size_t output_size) {
    // Parse diagnostic trouble codes (variable length)
    size_t len = strlen(value);
    int dtc_count = len / 4;  // Each DTC is 2 bytes = 4 hex chars
    snprintf(output, output_size, "%d DTCs found", dtc_count);
}

static void parse_freeze_frame_dtc(const char *value, char *output, size_t output_size) {
    // Parse the DTC that caused freeze frame storage
    unsigned int dtc_high, dtc_low;
    if (sscanf(value, "%2x%2x", &dtc_high, &dtc_low) == 2) {
        if (dtc_high == 0 && dtc_low == 0) {
            snprintf(output, output_size, "No freeze frame");
        } else {
            // Convert to standard DTC format (P0XXX, etc.)
            char category = 'P';  // Default to powertrain
            switch ((dtc_high >> 6) & 0x03) {
                case 0: category = 'P'; break;
                case 1: category = 'C'; break;
                case 2: category = 'B'; break;
                case 3: category = 'U'; break;
            }
            uint16_t code = ((dtc_high & 0x3F) << 8) | dtc_low;
            snprintf(output, output_size, "%c%04X", category, code);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

const char* obd2_get_pid_response(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for response: %zu (max: %zu)", 
                 index, pid_table_size - 1);
        return NULL;
    }
    return pid_table[index].response_pid;
}

bool obd2_is_pid_supported(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for support check: %zu (max: %zu)", 
                 index, pid_table_size - 1);
        return false;
    }
    return pid_table[index].is_supported;
}

bool obd2_is_pid_custom(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for custom check: %zu (max: %zu)", 
                 index, pid_table_size - 1);
        return false;
    }
    
    // In your system, custom PIDs have headers or don't start with "01"
    const char* header = pid_table[index].header;
    const char* request_pid = pid_table[index].request_pid;
    
    // Has manufacturer-specific header
    if (header && strlen(header) > 0) {
        return true;
    }
    
    // Request PID doesn't start with "01" (standard Mode 01)
    if (request_pid && strlen(request_pid) >= 2) {
        if (strncmp(request_pid, "01", 2) != 0) {
            return true;
        }
    }
    
    return false;
}

size_t obd2_find_pid_by_request(const char* request_pid) {
    if (!request_pid) {
        ESP_LOGE(TAG, "❌ Request PID is NULL");
        return SIZE_MAX;
    }
    
    for (size_t i = 0; i < pid_table_size; i++) {
        if (strcmp(pid_table[i].request_pid, request_pid) == 0) {
            return i;
        }
    }
    
    ESP_LOGW(TAG, "⚠️ PID not found by request: %s", request_pid);
    return SIZE_MAX;
}

size_t obd2_get_supported_pid_count(void) {
    size_t supported_count = 0;
    for (size_t i = 0; i < pid_table_size; i++) {
        if (pid_table[i].is_supported) {
            supported_count++;
        }
    }
    return supported_count;
}

esp_err_t obd2_clear_pid_support(void) {
    ESP_LOGI(TAG, "🧹 Clearing all PID support flags");
    size_t cleared_count = 0;
    
    for (size_t i = 0; i < pid_table_size; i++) {
        if (pid_table[i].is_supported) {
            pid_table[i].is_supported = false;
            cleared_count++;
        }
    }
    
    ESP_LOGI(TAG, "✅ Cleared %zu PID support flags", cleared_count);
    return ESP_OK;
}