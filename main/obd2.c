#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"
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
    uint32_t last_update_time;  // When state was last updated
    int commands_tracked;       // Number of commands tracked
} elm327_config_t;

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

// Response parsing statistics
typedef struct {
    int total_responses;
    int successful_parses;
    int failed_parses;
    int unknown_pids;
    int error_responses;
    uint32_t last_response_time;
    char last_successful_pid[8];
    char last_failed_response[64];
} parse_stats_t;

static parse_stats_t parse_stats = {0};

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
    int request_count;       // How many times this PID has been requested
    int success_count;       // How many times it was successfully parsed
    uint32_t last_request_time; // When it was last requested
} pid_info_t;

// Helper function to log hex data
static void log_hex_data(const char* prefix, const uint8_t *data, uint16_t len) {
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
}

// Parsing functions with enhanced debugging
static void parse_rpm(const char *value, char *output, size_t output_size) {
    ESP_LOGI(TAG, "🔧 PARSING RPM");
    ESP_LOGI(TAG, "  Input value: '%s'", value ? value : "NULL");
    ESP_LOGI(TAG, "  Input length: %zu", value ? strlen(value) : 0);
    
    if (!value || strlen(value) < 4) {
        ESP_LOGW(TAG, "  ❌ Insufficient data for RPM parsing");
        snprintf(output, output_size, "0");
        return;
    }
    
    unsigned int hex_value;
    int parsed = sscanf(value, "%4x", &hex_value);
    
    ESP_LOGI(TAG, "  Hex value parsed: 0x%04X (%u decimal)", hex_value, hex_value);
    ESP_LOGI(TAG, "  sscanf result: %d", parsed);
    
    if (parsed == 1) {
        uint16_t rpm = hex_value / 4;
        snprintf(output, output_size, "%u", rpm);
        ESP_LOGI(TAG, "  ✅ RPM calculated: %u rpm", rpm);
    } else {
        ESP_LOGW(TAG, "  ❌ Failed to parse hex value");
        snprintf(output, output_size, "0");
    }
}

static void parse_speed(const char *value, char *output, size_t output_size) {
    ESP_LOGI(TAG, "🔧 PARSING SPEED");
    ESP_LOGI(TAG, "  Input value: '%s'", value ? value : "NULL");
    
    if (!value || strlen(value) < 2) {
        ESP_LOGW(TAG, "  ❌ Insufficient data for speed parsing");
        snprintf(output, output_size, "0");
        return;
    }
    
    unsigned int speed;
    int parsed = sscanf(value, "%2x", &speed);
    
    ESP_LOGI(TAG, "  Hex value: 0x%02X (%u decimal)", speed, speed);
    ESP_LOGI(TAG, "  sscanf result: %d", parsed);
    
    if (parsed == 1) {
        snprintf(output, output_size, "%u", speed);
        ESP_LOGI(TAG, "  ✅ Speed: %u km/h", speed);
    } else {
        ESP_LOGW(TAG, "  ❌ Failed to parse speed value");
        snprintf(output, output_size, "0");
    }
}

static void parse_coolant_temp(const char *value, char *output, size_t output_size) {
    ESP_LOGI(TAG, "🔧 PARSING COOLANT TEMPERATURE");
    ESP_LOGI(TAG, "  Input value: '%s'", value ? value : "NULL");
    
    if (!value || strlen(value) < 2) {
        ESP_LOGW(TAG, "  ❌ Insufficient data for coolant temp parsing");
        snprintf(output, output_size, "0");
        return;
    }
    
    unsigned int temp;
    int parsed = sscanf(value, "%2x", &temp);
    
    ESP_LOGI(TAG, "  Raw hex value: 0x%02X (%u decimal)", temp, temp);
    ESP_LOGI(TAG, "  sscanf result: %d", parsed);
    
    if (parsed == 1) {
        int16_t coolant_temp = temp - 40;
        snprintf(output, output_size, "%d", coolant_temp);
        ESP_LOGI(TAG, "  ✅ Coolant temp: %d°C (raw: %u - 40)", coolant_temp, temp);
    } else {
        ESP_LOGW(TAG, "  ❌ Failed to parse coolant temp value");
        snprintf(output, output_size, "0");
    }
}

static void parse_throttle_position(const char *value, char *output, size_t output_size) {
    ESP_LOGI(TAG, "🔧 PARSING THROTTLE POSITION");
    ESP_LOGI(TAG, "  Input value: '%s'", value ? value : "NULL");
    
    if (!value || strlen(value) < 2) {
        ESP_LOGW(TAG, "  ❌ Insufficient data for throttle position parsing");
        snprintf(output, output_size, "0.0");
        return;
    }
    
    unsigned int throttle;
    int parsed = sscanf(value, "%2x", &throttle);
    
    ESP_LOGI(TAG, "  Raw hex value: 0x%02X (%u decimal)", throttle, throttle);
    ESP_LOGI(TAG, "  sscanf result: %d", parsed);
    
    if (parsed == 1) {
        float throttle_percent = (throttle * 100.0) / 255.0;
        snprintf(output, output_size, "%.1f", throttle_percent);
        ESP_LOGI(TAG, "  ✅ Throttle position: %.1f%% (raw: %u/255)", throttle_percent, throttle);
    } else {
        ESP_LOGW(TAG, "  ❌ Failed to parse throttle position value");
        snprintf(output, output_size, "0.0");
    }
}

static void parse_engine_load(const char *value, char *output, size_t output_size) {
    ESP_LOGI(TAG, "🔧 PARSING ENGINE LOAD");
    ESP_LOGI(TAG, "  Input value: '%s'", value ? value : "NULL");
    
    if (!value || strlen(value) < 2) {
        ESP_LOGW(TAG, "  ❌ Insufficient data for engine load parsing");
        snprintf(output, output_size, "0.0");
        return;
    }
    
    unsigned int load;
    int parsed = sscanf(value, "%2x", &load);
    
    ESP_LOGI(TAG, "  Raw hex value: 0x%02X (%u decimal)", load, load);
    ESP_LOGI(TAG, "  sscanf result: %d", parsed);
    
    if (parsed == 1) {
        float load_percent = (load * 100.0) / 255.0;
        snprintf(output, output_size, "%.1f", load_percent);
        ESP_LOGI(TAG, "  ✅ Engine load: %.1f%% (raw: %u/255)", load_percent, load);
    } else {
        ESP_LOGW(TAG, "  ❌ Failed to parse engine load value");
        snprintf(output, output_size, "0.0");
    }
}

static void parse_intake_air_temp(const char *value, char *output, size_t output_size) {
    ESP_LOGI(TAG, "🔧 PARSING INTAKE AIR TEMPERATURE");
    ESP_LOGI(TAG, "  Input value: '%s'", value ? value : "NULL");
    
    if (!value || strlen(value) < 2) {
        ESP_LOGW(TAG, "  ❌ Insufficient data for intake air temp parsing");
        snprintf(output, output_size, "0");
        return;
    }
    
    unsigned int temp;
    int parsed = sscanf(value, "%2x", &temp);
    
    ESP_LOGI(TAG, "  Raw hex value: 0x%02X (%u decimal)", temp, temp);
    ESP_LOGI(TAG, "  sscanf result: %d", parsed);
    
    if (parsed == 1) {
        int16_t air_temp = temp - 40;
        snprintf(output, output_size, "%d", air_temp);
        ESP_LOGI(TAG, "  ✅ Intake air temp: %d°C (raw: %u - 40)", air_temp, temp);
    } else {
        ESP_LOGW(TAG, "  ❌ Failed to parse intake air temp value");
        snprintf(output, output_size, "0");
    }
}

static void parse_fuel_pressure(const char *value, char *output, size_t output_size) {
    ESP_LOGI(TAG, "🔧 PARSING FUEL PRESSURE");
    ESP_LOGI(TAG, "  Input value: '%s'", value ? value : "NULL");
    
    if (!value || strlen(value) < 2) {
        ESP_LOGW(TAG, "  ❌ Insufficient data for fuel pressure parsing");
        snprintf(output, output_size, "0");
        return;
    }
    
    unsigned int pressure;
    int parsed = sscanf(value, "%2x", &pressure);
    
    ESP_LOGI(TAG, "  Raw hex value: 0x%02X (%u decimal)", pressure, pressure);
    ESP_LOGI(TAG, "  sscanf result: %d", parsed);
    
    if (parsed == 1) {
        uint16_t fuel_pressure = pressure * 3;
        snprintf(output, output_size, "%u", fuel_pressure);
        ESP_LOGI(TAG, "  ✅ Fuel pressure: %u kPa (raw: %u * 3)", fuel_pressure, pressure);
    } else {
        ESP_LOGW(TAG, "  ❌ Failed to parse fuel pressure value");
        snprintf(output, output_size, "0");
    }
}

// PID definitions with statistics tracking
static pid_info_t pid_table[] = {
    {"RPM", "010C", "410C", "rpm", parse_rpm, 0, 0, 0},
    {"Speed", "010D", "410D", "km/h", parse_speed, 0, 0, 0},
    {"Coolant Temp", "0105", "4105", "°C", parse_coolant_temp, 0, 0, 0},
    {"Throttle Position", "0111", "4111", "%", parse_throttle_position, 0, 0, 0},
    {"Engine Load", "0104", "4104", "%", parse_engine_load, 0, 0, 0},
    {"Intake Air Temp", "010F", "410F", "°C", parse_intake_air_temp, 0, 0, 0},
    {"Fuel Pressure", "010A", "410A", "kPa", parse_fuel_pressure, 0, 0, 0},
};

static const size_t pid_table_size = sizeof(pid_table) / sizeof(pid_table[0]);

// STATE-AWARE PARSER: Track ELM327 command and update state
void obd2_track_elm327_command(const char *command) {
    uint32_t current_time = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "📝 TRACKING ELM327 COMMAND");
    ESP_LOGI(TAG, "  Command: '%s'", command ? command : "NULL");
    ESP_LOGI(TAG, "  Timestamp: %lu ms", current_time);
    ESP_LOGI(TAG, "  Commands tracked so far: %d", elm327_state.commands_tracked);
    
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
    
    ESP_LOGI(TAG, "  Normalized command: '%s'", cmd);
    
    // Log previous state for comparison
    ESP_LOGI(TAG, "  📊 PREVIOUS STATE:");
    ESP_LOGI(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Protocol: %d", elm327_state.protocol);
    ESP_LOGI(TAG, "    Initialized: %s", elm327_state.initialized ? "YES" : "NO");
    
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
        ESP_LOGI(TAG, "  🔄 RESET COMMAND - All settings restored to defaults");
    }
    else if (strcmp(cmd, "ATE0") == 0) {
        if (elm327_state.echo_enabled) state_changed = true;
        elm327_state.echo_enabled = false;
        ESP_LOGI(TAG, "  📢 Echo disabled");
    }
    else if (strcmp(cmd, "ATE1") == 0) {
        if (!elm327_state.echo_enabled) state_changed = true;
        elm327_state.echo_enabled = true;
        ESP_LOGI(TAG, "  📢 Echo enabled");
    }
    else if (strcmp(cmd, "ATL0") == 0) {
        if (elm327_state.linefeeds_enabled) state_changed = true;
        elm327_state.linefeeds_enabled = false;
        ESP_LOGI(TAG, "  📄 Line feeds disabled");
    }
    else if (strcmp(cmd, "ATL1") == 0) {
        if (!elm327_state.linefeeds_enabled) state_changed = true;
        elm327_state.linefeeds_enabled = true;
        ESP_LOGI(TAG, "  📄 Line feeds enabled");
    }
    else if (strcmp(cmd, "ATS0") == 0) {
        if (elm327_state.spaces_enabled) state_changed = true;
        elm327_state.spaces_enabled = false;
        ESP_LOGI(TAG, "  ⌨️ Spaces disabled");
    }
    else if (strcmp(cmd, "ATS1") == 0) {
        if (!elm327_state.spaces_enabled) state_changed = true;
        elm327_state.spaces_enabled = true;
        ESP_LOGI(TAG, "  ⌨️ Spaces enabled");
    }
    else if (strcmp(cmd, "ATH0") == 0) {
        if (elm327_state.headers_enabled) state_changed = true;
        elm327_state.headers_enabled = false;
        ESP_LOGI(TAG, "  📋 Headers disabled");
    }
    else if (strcmp(cmd, "ATH1") == 0) {
        if (!elm327_state.headers_enabled) state_changed = true;
        elm327_state.headers_enabled = true;
        ESP_LOGI(TAG, "  📋 Headers enabled");
    }
    else if (strncmp(cmd, "ATSP", 4) == 0 && strlen(cmd) >= 5) {
        uint8_t new_protocol = cmd[4] - '0';
        if (new_protocol != elm327_state.protocol) state_changed = true;
        elm327_state.protocol = new_protocol;
        ESP_LOGI(TAG, "  🔌 Protocol set to %d", elm327_state.protocol);
    }
    else {
        ESP_LOGI(TAG, "  📝 Non-configuration command (no state change)");
    }
    
    // Update tracking info
    elm327_state.commands_tracked++;
    elm327_state.last_update_time = current_time;
    
    // Log new state if changed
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
}

// STATE-AWARE PARSER: Parse based on known configuration
static void parse_based_on_state(const char *raw_response, char *pid_code, char *data_part,
                                 size_t pid_size, size_t data_size) {
    uint32_t parse_start_time = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "🔄 STARTING STATE-AWARE PARSING");
    ESP_LOGI(TAG, "  Parse start time: %lu ms", parse_start_time);
    ESP_LOGI(TAG, "  Raw response length: %zu", strlen(raw_response));
    
    // Use static buffer instead of stack allocation
    strncpy(g_working_buffer, raw_response, sizeof(g_working_buffer) - 1);
    g_working_buffer[sizeof(g_working_buffer) - 1] = '\0';
    
    ESP_LOGI(TAG, "  📥 Input: '%s'", g_working_buffer);
    ESP_LOGI(TAG, "  📊 Current parser state:");
    ESP_LOGI(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Protocol: %d", elm327_state.protocol);
    ESP_LOGI(TAG, "    State initialized: %s", elm327_state.initialized ? "YES" : "NO");
    
    // Step 1: Remove line feeds if enabled
    ESP_LOGI(TAG, "  🔧 STEP 1: Line feed processing");
    if (elm327_state.linefeeds_enabled) {
        char *pos;
        int removed = 0;
        while ((pos = strchr(g_working_buffer, '\r')) != NULL) { *pos = ' '; removed++; }
        while ((pos = strchr(g_working_buffer, '\n')) != NULL) { *pos = ' '; removed++; }
        ESP_LOGI(TAG, "    Line feeds enabled - removed %d LF characters", removed);
    } else {
        ESP_LOGI(TAG, "    Line feeds disabled - no removal needed");
    }
    ESP_LOGI(TAG, "    After LF processing: '%s'", g_working_buffer);
    
    // Step 2: Remove prompt character
    ESP_LOGI(TAG, "  🔧 STEP 2: Prompt character removal");
    char *pos;
    int prompts_removed = 0;
    while ((pos = strchr(g_working_buffer, '>')) != NULL) { 
        *pos = ' '; 
        prompts_removed++; 
    }
    ESP_LOGI(TAG, "    Removed %d prompt characters", prompts_removed);
    ESP_LOGI(TAG, "    After prompt removal: '%s'", g_working_buffer);
    
    // Step 3: Remove echo if enabled
    ESP_LOGI(TAG, "  🔧 STEP 3: Echo removal processing");
    if (elm327_state.echo_enabled) {
        ESP_LOGI(TAG, "    Echo enabled - checking for echo patterns");
        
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
                        ESP_LOGI(TAG, "    ✅ Removed spaced echo: '%s'", spaced_request);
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
                ESP_LOGI(TAG, "    ✅ Removed echo: '%s'", request);
                echo_found = true;
                break;
            }
        }
        
        if (!echo_found) {
            ESP_LOGI(TAG, "    No recognized echo pattern found");
        }
    } else {
        ESP_LOGI(TAG, "    Echo disabled - no echo removal");
    }
    ESP_LOGI(TAG, "    After echo removal: '%s'", g_working_buffer);
    
    // Step 4: Handle spaces in response
    ESP_LOGI(TAG, "  🔧 STEP 4: Space processing");
    if (elm327_state.spaces_enabled) {
        ESP_LOGI(TAG, "    Spaces enabled - normalizing by removing spaces");
        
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
        
        ESP_LOGI(TAG, "    Removed %d spaces and converted to uppercase", spaces_removed);
    } else {
        ESP_LOGI(TAG, "    Spaces disabled - just converting to uppercase");
        for (int i = 0; g_working_buffer[i]; i++) {
            g_working_buffer[i] = toupper((unsigned char)g_working_buffer[i]);
        }
    }
    ESP_LOGI(TAG, "    After space processing: '%s'", g_working_buffer);
    
    // Step 5: Handle CAN headers if enabled
    ESP_LOGI(TAG, "  🔧 STEP 5: CAN header processing");
    if (elm327_state.headers_enabled) {
        ESP_LOGI(TAG, "    Headers enabled - checking for CAN header removal");
        
        if (strlen(g_working_buffer) >= 5) {
            unsigned int can_id, length;
            int parsed = sscanf(g_working_buffer, "%3X%2X", &can_id, &length);
            
            ESP_LOGI(TAG, "    Header parse attempt: ID=0x%03X, Length=0x%02X, parsed=%d", 
                     can_id, length, parsed);
            
            if (parsed == 2 && ((can_id >= 0x7E0 && can_id <= 0x7EF) || can_id == 0x7DF)) {
                ESP_LOGI(TAG, "    ✅ Valid CAN header detected - removing 5 characters");
                memmove(g_working_buffer, g_working_buffer + 5, strlen(g_working_buffer) - 5 + 1);
                ESP_LOGI(TAG, "    After header removal: '%s'", g_working_buffer);
            } else {
                ESP_LOGI(TAG, "    No valid CAN header pattern found");
            }
        } else {
            ESP_LOGI(TAG, "    Response too short for CAN header");
        }
    } else {
        ESP_LOGI(TAG, "    Headers disabled - checking for unexpected headers");
        
        if (strlen(g_working_buffer) >= 5) {
            unsigned int can_id, length;
            int parsed = sscanf(g_working_buffer, "%3X%2X", &can_id, &length);
            
            if (parsed == 2 && ((can_id >= 0x7E0 && can_id <= 0x7EF) || can_id == 0x7DF)) {
                ESP_LOGW(TAG, "    ⚠️ UNEXPECTED CAN HEADER DETECTED!");
                ESP_LOGW(TAG, "    Headers disabled but found: ID=0x%03X, Length=0x%02X", can_id, length);
                ESP_LOGW(TAG, "    State tracking may be incorrect - forcing removal");
                memmove(g_working_buffer, g_working_buffer + 5, strlen(g_working_buffer) - 5 + 1);
                ESP_LOGI(TAG, "    After forced header removal: '%s'", g_working_buffer);
            } else {
                ESP_LOGI(TAG, "    No headers found (as expected)");
            }
        }
    }
    
    // Step 6: Extract PID and data
    ESP_LOGI(TAG, "  🔧 STEP 6: PID and data extraction");
    ESP_LOGI(TAG, "    Final normalized response: '%s'", g_working_buffer);
    ESP_LOGI(TAG, "    Response length: %zu", strlen(g_working_buffer));
    
    if (strlen(g_working_buffer) >= 4) {
        ESP_LOGI(TAG, "    Checking for 41XX pattern...");
        ESP_LOGI(TAG, "    First 4 chars: '%c%c%c%c'", 
                 g_working_buffer[0], g_working_buffer[1], g_working_buffer[2], g_working_buffer[3]);
        ESP_LOGI(TAG, "    Is hex digit checks: %d %d %d %d",
                 isxdigit((unsigned char)g_working_buffer[0]),
                 isxdigit((unsigned char)g_working_buffer[1]),
                 isxdigit((unsigned char)g_working_buffer[2]),
                 isxdigit((unsigned char)g_working_buffer[3]));
        
        if (g_working_buffer[0] == '4' && g_working_buffer[1] == '1' &&
            isxdigit((unsigned char)g_working_buffer[2]) && isxdigit((unsigned char)g_working_buffer[3])) {
            
            ESP_LOGI(TAG, "    ✅ Valid 41XX pattern found");
            
            // Extract PID code
            if (pid_size >= 5) {
                strncpy(pid_code, g_working_buffer, 4);
                pid_code[4] = '\0';
                ESP_LOGI(TAG, "    PID code extracted: '%s'", pid_code);
            }
            
            // Extract data part
            if (strlen(g_working_buffer) > 4 && data_size > 0) {
                size_t data_len = strlen(g_working_buffer) - 4;
                size_t copy_len = (data_len < data_size - 1) ? data_len : data_size - 1;
                strncpy(data_part, g_working_buffer + 4, copy_len);
                data_part[copy_len] = '\0';
                ESP_LOGI(TAG, "    Data part extracted: '%s' (%zu bytes)", data_part, copy_len);
            } else {
                ESP_LOGW(TAG, "    No data part available");
                data_part[0] = '\0';
            }
            
            ESP_LOGI(TAG, "    ✅ EXTRACTION SUCCESSFUL");
            ESP_LOGI(TAG, "      PID: '%s'", pid_code);
            ESP_LOGI(TAG, "      Data: '%s'", data_part);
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
    
    ESP_LOGI(TAG, "  📊 PARSING COMPLETE");
    ESP_LOGI(TAG, "    Parse duration: %lu ms", parse_duration);
    ESP_LOGI(TAG, "    Success: %s", (strlen(pid_code) > 0) ? "YES" : "NO");
}

esp_err_t obd2_init(obd2_response_cb_t callback) {
    uint32_t init_start_time = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "🚀 INITIALIZING OBD2 MODULE");
    ESP_LOGI(TAG, "  Initialization start time: %lu ms", init_start_time);
    ESP_LOGI(TAG, "  Callback function: %p", (void*)callback);
    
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
    
    ESP_LOGI(TAG, "  📊 ELM327 state initialized:");
    ESP_LOGI(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "    Headers: %s", elm327_state.headers_enabled ? "OFF" : "OFF");
    ESP_LOGI(TAG, "    Protocol: %d (auto)", elm327_state.protocol);
    
    // Initialize PID statistics
    for (size_t i = 0; i < pid_table_size; i++) {
        pid_table[i].request_count = 0;
        pid_table[i].success_count = 0;
        pid_table[i].last_request_time = 0;
    }
    
    ESP_LOGI(TAG, "  📋 Available PIDs:");
    for (size_t i = 0; i < pid_table_size; i++) {
        ESP_LOGI(TAG, "    %zu: %s (%s -> %s) [%s]", i, 
                 pid_table[i].name, 
                 pid_table[i].request_pid, 
                 pid_table[i].response_pid, 
                 pid_table[i].unit);
    }
    
    uint32_t init_end_time = esp_timer_get_time() / 1000;
    uint32_t init_duration = init_end_time - init_start_time;
    
    ESP_LOGI(TAG, "✅ OBD2 MODULE INITIALIZATION COMPLETE");
    ESP_LOGI(TAG, "  Initialization duration: %lu ms", init_duration);
    ESP_LOGI(TAG, "  Total PIDs available: %zu", pid_table_size);
    ESP_LOGI(TAG, "  State-aware parser enabled");
    
    return ESP_OK;
}

size_t obd2_get_pid_count(void) {
    ESP_LOGD(TAG, "📊 PID count requested: %zu", pid_table_size);
    return pid_table_size;
}

const char* obd2_get_pid_request(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for request: %zu (max: %zu)", index, pid_table_size - 1);
        return NULL;
    }
    
    ESP_LOGD(TAG, "📤 PID request %zu: %s", index, pid_table[index].request_pid);
    return pid_table[index].request_pid;
}

const char* obd2_get_pid_name(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for name: %zu (max: %zu)", index, pid_table_size - 1);
        return NULL;
    }
    
    ESP_LOGD(TAG, "🏷️ PID name %zu: %s", index, pid_table[index].name);
    return pid_table[index].name;
}

const char* obd2_get_pid_unit(size_t index) {
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index for unit: %zu (max: %zu)", index, pid_table_size - 1);
        return NULL;
    }
    
    ESP_LOGD(TAG, "📏 PID unit %zu: %s", index, pid_table[index].unit);
    return pid_table[index].unit;
}

esp_err_t obd2_send_pid_by_index(size_t index) {
    uint32_t request_time = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "📤 SENDING PID BY INDEX");
    ESP_LOGI(TAG, "  Index: %zu", index);
    ESP_LOGI(TAG, "  Request time: %lu ms", request_time);
    
    if (index >= pid_table_size) {
        ESP_LOGE(TAG, "❌ Invalid PID index: %zu (max: %zu)", index, pid_table_size - 1);
        return ESP_ERR_INVALID_ARG;
    }
    
    pid_info_t *pid_info = &pid_table[index];
    
    ESP_LOGI(TAG, "  📋 PID details:");
    ESP_LOGI(TAG, "    Name: %s", pid_info->name);
    ESP_LOGI(TAG, "    Request: %s", pid_info->request_pid);
    ESP_LOGI(TAG, "    Expected response: %s", pid_info->response_pid);
    ESP_LOGI(TAG, "    Unit: %s", pid_info->unit);
    ESP_LOGI(TAG, "    Previous requests: %d", pid_info->request_count);
    ESP_LOGI(TAG, "    Previous successes: %d", pid_info->success_count);
    
    if (pid_info->request_count > 0) {
        float success_rate = (100.0 * pid_info->success_count) / pid_info->request_count;
        uint32_t time_since_last = request_time - pid_info->last_request_time;
        ESP_LOGI(TAG, "    Success rate: %.1f%%", success_rate);
        ESP_LOGI(TAG, "    Time since last request: %lu ms", time_since_last);
    }
    
    // Update statistics
    pid_info->request_count++;
    pid_info->last_request_time = request_time;
    
    const char *pid = pid_info->request_pid;
    esp_err_t result = obd2_send_pid(pid);
    
    if (result == ESP_OK) {
        ESP_LOGI(TAG, "✅ PID request sent successfully");
    } else {
        ESP_LOGE(TAG, "❌ PID request failed: %s", esp_err_to_name(result));
    }
    
    return result;
}

esp_err_t obd2_send_pid(const char *pid) {
    ESP_LOGI(TAG, "📤 SENDING PID COMMAND");
    ESP_LOGI(TAG, "  PID: %s", pid ? pid : "NULL");
    
    if (!pid) {
        ESP_LOGE(TAG, "❌ NULL PID provided");
        return ESP_ERR_INVALID_ARG;
    }
    
    char cmd[16];
    snprintf(cmd, sizeof(cmd), "%s\r", pid);
    
    ESP_LOGI(TAG, "  Full command: '%s'", cmd);
    ESP_LOGI(TAG, "  Command length: %zu", strlen(cmd));
    
    esp_err_t ret = elm327_send_command(cmd, strlen(cmd));
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ ELM327 send failed: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI(TAG, "✅ PID command sent to ELM327");
    return ESP_OK;
}

void obd2_parse_response(const uint8_t *data, uint16_t len) {
    uint32_t parse_start_time = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "=== OBD2 RESPONSE PARSER START ===");
    ESP_LOGI(TAG, "📥 Parse request time: %lu ms", parse_start_time);
    ESP_LOGI(TAG, "📦 Response data length: %d bytes", len);
    
    parse_stats.total_responses++;
    parse_stats.last_response_time = parse_start_time;
    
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
    
    // Log raw data
    log_hex_data("📥 RAW RESPONSE DATA", data, len);
    
    // Use static buffer to avoid stack allocation
    static char response[512];
    if (len >= sizeof(response)) {
        ESP_LOGW(TAG, "⚠️ Response too large, truncating from %d to %zu bytes", len, sizeof(response) - 1);
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';

    ESP_LOGI(TAG, "📋 Response as string: '%s'", response);
    ESP_LOGI(TAG, "🔧 Current ELM327 parser state:");
    ESP_LOGI(TAG, "  Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "  Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "  Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "  Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    ESP_LOGI(TAG, "  Protocol: %d", elm327_state.protocol);
    ESP_LOGI(TAG, "  State initialized: %s", elm327_state.initialized ? "YES" : "NO");

    // Pre-check for error responses
    ESP_LOGI(TAG, "🔍 Checking for error responses...");
    if (strstr(response, "NO DATA") || strstr(response, "ERROR") || 
        strstr(response, "UNABLE TO CONNECT") || strstr(response, "BUS INIT") ||
        strstr(response, "CAN ERROR") || strstr(response, "?")) {
        
        parse_stats.error_responses++;
        ESP_LOGW(TAG, "❌ ERROR RESPONSE DETECTED");
        ESP_LOGW(TAG, "  Error type: %s", response);
        ESP_LOGW(TAG, "  Total error responses: %d", parse_stats.error_responses);
        
        strncpy(parse_stats.last_failed_response, response, sizeof(parse_stats.last_failed_response) - 1);
        parse_stats.last_failed_response[sizeof(parse_stats.last_failed_response) - 1] = '\0';
        
        if (response_callback) {
            ESP_LOGI(TAG, "📤 Forwarding error to callback");
            response_callback("Error", response);
        }
        return;
    }
    
    // Pre-check for ELM327 info responses
    ESP_LOGI(TAG, "🔍 Checking for ELM327 info responses...");
    if (strstr(response, "ELM327") || strstr(response, "ELM 327") ||
        (strstr(response, "OK") && strlen(response) < 10) || 
        strlen(response) == 0) {
        ESP_LOGI(TAG, "📋 ELM327 info response detected - ignoring");
        ESP_LOGI(TAG, "  Response: '%s'", response);
        return;
    }

    // Parse using known state - use static globals to avoid stack allocation
    ESP_LOGI(TAG, "🔄 Starting state-aware parsing...");
    memset(g_pid_code, 0, sizeof(g_pid_code));
    memset(g_data_part, 0, sizeof(g_data_part));
    
    parse_based_on_state(response, g_pid_code, g_data_part, sizeof(g_pid_code), sizeof(g_data_part));
    
    if (strlen(g_pid_code) == 0) {
        parse_stats.failed_parses++;
        ESP_LOGW(TAG, "❌ PARSING FAILED");
        ESP_LOGW(TAG, "  Could not extract PID from response");
        ESP_LOGW(TAG, "  Total failed parses: %d", parse_stats.failed_parses);
        
        strncpy(parse_stats.last_failed_response, response, sizeof(parse_stats.last_failed_response) - 1);
        parse_stats.last_failed_response[sizeof(parse_stats.last_failed_response) - 1] = '\0';
        
        if (response_callback) {
            ESP_LOGI(TAG, "📤 Forwarding parse error to callback");
            response_callback("Parse Error", response);
        }
        return;
    }

    ESP_LOGI(TAG, "✅ PARSING SUCCESSFUL");
    ESP_LOGI(TAG, "  Extracted PID: '%s'", g_pid_code);
    ESP_LOGI(TAG, "  Extracted data: '%s'", g_data_part);

    // Match against known PIDs
    ESP_LOGI(TAG, "🔍 Searching for matching PID...");
    bool found = false;
    for (size_t i = 0; i < pid_table_size; i++) {
        ESP_LOGD(TAG, "  Checking PID %zu: %s vs %s", i, g_pid_code, pid_table[i].response_pid);
        
        if (strcmp(g_pid_code, pid_table[i].response_pid) == 0) {
            ESP_LOGI(TAG, "✅ PID MATCH FOUND");
            ESP_LOGI(TAG, "  Index: %zu", i);
            ESP_LOGI(TAG, "  Name: %s", pid_table[i].name);
            ESP_LOGI(TAG, "  Expected PID: %s", pid_table[i].response_pid);
            ESP_LOGI(TAG, "  Unit: %s", pid_table[i].unit);
            
            // Update PID statistics
            pid_table[i].success_count++;
            strncpy(parse_stats.last_successful_pid, g_pid_code, sizeof(parse_stats.last_successful_pid) - 1);
            parse_stats.last_successful_pid[sizeof(parse_stats.last_successful_pid) - 1] = '\0';
            
            ESP_LOGI(TAG, "  📊 PID statistics:");
            ESP_LOGI(TAG, "    Requests: %d", pid_table[i].request_count);
            ESP_LOGI(TAG, "    Successes: %d", pid_table[i].success_count);
            if (pid_table[i].request_count > 0) {
                float pid_success_rate = (100.0 * pid_table[i].success_count) / pid_table[i].request_count;
                ESP_LOGI(TAG, "    Success rate: %.1f%%", pid_success_rate);
            }
            
            ESP_LOGI(TAG, "🔧 Calling parsing function...");
            char parsed_value[64];
            pid_table[i].parse_fn(g_data_part, parsed_value, sizeof(parsed_value));
            
            char final_value[128];
            snprintf(final_value, sizeof(final_value), "%s %s", parsed_value, pid_table[i].unit);
            
            ESP_LOGI(TAG, "✅ VALUE PARSING COMPLETE");
            ESP_LOGI(TAG, "  Parsed value: %s", parsed_value);
            ESP_LOGI(TAG, "  Final value: %s", final_value);
            
            parse_stats.successful_parses++;
            
            if (response_callback) {
                ESP_LOGI(TAG, "📤 Forwarding result to callback");
                response_callback(pid_table[i].name, final_value);
            }
            
            found = true;
            break;
        }
    }
    
    if (!found) {
        parse_stats.unknown_pids++;
        ESP_LOGW(TAG, "❌ UNKNOWN PID");
        ESP_LOGW(TAG, "  PID: %s", g_pid_code);
        ESP_LOGW(TAG, "  Data: %s", g_data_part);
        ESP_LOGW(TAG, "  Total unknown PIDs: %d", parse_stats.unknown_pids);
        
        if (response_callback) {
            // Ensure safe formatting - truncate data_part if needed
            char safe_data[240];  // Leave room for pid_code + ": " + null terminator
            size_t data_len = strlen(g_data_part);
            if (data_len >= sizeof(safe_data)) {
                strncpy(safe_data, g_data_part, sizeof(safe_data) - 1);
                safe_data[sizeof(safe_data) - 1] = '\0';
                ESP_LOGW(TAG, "  Data truncated for display (original: %zu chars)", data_len);
            } else {
                strcpy(safe_data, g_data_part);
            }
            
            char unknown_msg[256];  // Increased buffer size
            snprintf(unknown_msg, sizeof(unknown_msg), "%s: %s", g_pid_code, safe_data);
            
            ESP_LOGI(TAG, "📤 Forwarding unknown PID to callback: %s", unknown_msg);
            response_callback("Unknown PID", unknown_msg);
        }
    }
    
    uint32_t parse_end_time = esp_timer_get_time() / 1000;
    uint32_t parse_duration = parse_end_time - parse_start_time;
    
    ESP_LOGI(TAG, "📊 FINAL PARSING STATISTICS:");
    ESP_LOGI(TAG, "  Parse duration: %lu ms", parse_duration);
    ESP_LOGI(TAG, "  Result: %s", found ? "SUCCESS" : "UNKNOWN PID");
    ESP_LOGI(TAG, "  Total responses processed: %d", parse_stats.total_responses);
    ESP_LOGI(TAG, "  Overall success rate: %.1f%%", 
             (parse_stats.total_responses > 0) ? 
             (100.0 * parse_stats.successful_parses / parse_stats.total_responses) : 0.0);
    
    ESP_LOGI(TAG, "=== OBD2 RESPONSE PARSER END ===");
}