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
    {"PIDs Supported 01-20",     "0100", "4100", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    {"Monitor Status",           "0101", "4101", "",      NULL, 4, 0, 0, 0, parse_monitor_status},
    {"Freeze Frame DTC",         "0102", "4102", "",      NULL, 2, 0, 0, 0, parse_freeze_frame_dtc},
    {"Fuel System Status",       "0103", "4103", "",      NULL, 2, 0, 0, 0, parse_fuel_system_status},
    
    // Engine Performance PIDs (universal formula)
    {"Engine Load",              "0104", "4104", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Coolant Temperature",      "0105", "4105", "°C",    NULL, 1, 0, 1, -40, NULL},           // A-40
    {"Short Fuel Trim Bank 1",   "0106", "4106", "%%",     NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Long Fuel Trim Bank 1",    "0107", "4107", "%%",     NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Short Fuel Trim Bank 2",   "0108", "4108", "%%",     NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Long Fuel Trim Bank 2",    "0109", "4109", "%%",     NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Fuel Pressure",            "010A", "410A", "kPa",   NULL, 1, 0, 3, 0, NULL},             // A*3
    {"Intake Manifold Pressure", "010B", "410B", "kPa",   NULL, 1, 0, 1, 0, NULL},             // A
    {"Engine RPM",               "010C", "410C", "rpm",   NULL, 2, 0, 0.25, 0, NULL},          // (A*256+B)/4
    {"Vehicle Speed",            "010D", "410D", "km/h",  NULL, 1, 0, 1, 0, NULL},             // A
    {"Timing Advance",           "010E", "410E", "°",     NULL, 1, -128, 0.5, 0, NULL},        // (A-128)/2
    {"Intake Air Temperature",   "010F", "410F", "°C",    NULL, 1, 0, 1, -40, NULL},           // A-40
    {"MAF Air Flow Rate",        "0110", "4110", "g/s",   NULL, 2, 0, 0.01, 0, NULL},          // (A*256+B)/100
    {"Throttle Position",        "0111", "4111", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    
    // Secondary Air and Oxygen Sensor PIDs
    {"Secondary Air Status",     "0112", "4112", "",      NULL, 1, 0, 0, 0, parse_secondary_air_status},
    {"Oxygen Sensors Present",   "0113", "4113", "",      NULL, 1, 0, 0, 0, parse_oxygen_sensors_present},
    {"O2 Sensor 1 Bank 1",       "0114", "4114", "V/%%",   NULL, 2, 0, 0, 0, parse_oxygen_sensor_voltage},
    {"O2 Sensor 2 Bank 1",       "0115", "4115", "V/%%",   NULL, 2, 0, 0, 0, parse_oxygen_sensor_voltage},
    {"O2 Sensor 3 Bank 1",       "0116", "4116", "V/%%",   NULL, 2, 0, 0, 0, parse_oxygen_sensor_voltage},
    {"O2 Sensor 4 Bank 1",       "0117", "4117", "V/%%",   NULL, 2, 0, 0, 0, parse_oxygen_sensor_voltage},
    {"O2 Sensor 1 Bank 2",       "0118", "4118", "V/%%",   NULL, 2, 0, 0, 0, parse_oxygen_sensor_voltage},
    {"O2 Sensor 2 Bank 2",       "0119", "4119", "V/%%",   NULL, 2, 0, 0, 0, parse_oxygen_sensor_voltage},
    {"O2 Sensor 3 Bank 2",       "011A", "411A", "V/%%",   NULL, 2, 0, 0, 0, parse_oxygen_sensor_voltage},
    {"O2 Sensor 4 Bank 2",       "011B", "411B", "V/%%",   NULL, 2, 0, 0, 0, parse_oxygen_sensor_voltage},
    {"OBD Standards",            "011C", "411C", "",      NULL, 1, 0, 0, 0, parse_obd_standards},
    {"O2 Sensors Present",       "011D", "411D", "",      NULL, 1, 0, 0, 0, parse_oxygen_sensors_present},
    {"Auxiliary Input Status",   "011E", "411E", "",      NULL, 1, 0, 1, 0, NULL},             // A (bitfield)
    {"Run Time Since Start",     "011F", "411F", "s",     NULL, 2, 0, 1, 0, NULL},             // A*256+B
    
    // Next block of supported PIDs
    {"PIDs Supported 21-40",     "0120", "4120", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    
    // Distance and Fuel Rail PIDs
    {"Distance with MIL On",     "0121", "4121", "km",    NULL, 2, 0, 1, 0, NULL},             // A*256+B
    {"Fuel Rail Pressure",       "0122", "4122", "kPa",   NULL, 2, 0, 0.079, 0, NULL},         // (A*256+B)*0.079
    {"Fuel Rail Gauge Pressure", "0123", "4123", "kPa",   NULL, 2, 0, 10, 0, NULL},            // (A*256+B)*10
    
    // Lambda Oxygen Sensors (complex 4-byte responses)
    {"O2 Sensor 1 Bank 1 Lambda", "0124", "4124", "",     NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 2 Bank 1 Lambda", "0125", "4125", "",     NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 3 Bank 1 Lambda", "0126", "4126", "",     NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 4 Bank 1 Lambda", "0127", "4127", "",     NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 1 Bank 2 Lambda", "0128", "4128", "",     NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 2 Bank 2 Lambda", "0129", "4129", "",     NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 3 Bank 2 Lambda", "012A", "412A", "",     NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 4 Bank 2 Lambda", "012B", "412B", "",     NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    
    // EGR and Evaporative System PIDs
    {"Commanded EGR",            "012C", "412C", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"EGR Error",                "012D", "412D", "%%",     NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Commanded Evap Purge",     "012E", "412E", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Fuel Tank Level",          "012F", "412F", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Warm-ups Since Clear",     "0130", "4130", "",      NULL, 1, 0, 1, 0, NULL},             // A
    {"Distance Since Clear",     "0131", "4131", "km",    NULL, 2, 0, 1, 0, NULL},             // A*256+B
    {"Evap System Vapor Pressure", "0132", "4132", "Pa",  NULL, 2, -8192, 0.25, 0, NULL},     // (A*256+B)/4-8192
    {"Absolute Barometric Pressure", "0133", "4133", "kPa", NULL, 1, 0, 1, 0, NULL},          // A
    
    // More Lambda Oxygen Sensors
    {"O2 Sensor 1 Bank 1 Lambda2", "0134", "4134", "",    NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 2 Bank 1 Lambda2", "0135", "4135", "",    NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 3 Bank 1 Lambda2", "0136", "4136", "",    NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 4 Bank 1 Lambda2", "0137", "4137", "",    NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 1 Bank 2 Lambda2", "0138", "4138", "",    NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 2 Bank 2 Lambda2", "0139", "4139", "",    NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 3 Bank 2 Lambda2", "013A", "413A", "",    NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    {"O2 Sensor 4 Bank 2 Lambda2", "013B", "413B", "",    NULL, 4, 0, 0, 0, parse_oxygen_sensor_lambda},
    
    // Catalyst Temperature PIDs
    {"Catalyst Temp Bank 1 S1",  "013C", "413C", "°C",   NULL, 2, -40, 0.1, 0, NULL},         // (A*256+B)/10-40
    {"Catalyst Temp Bank 2 S1",  "013D", "413D", "°C",   NULL, 2, -40, 0.1, 0, NULL},         // (A*256+B)/10-40
    {"Catalyst Temp Bank 1 S2",  "013E", "413E", "°C",   NULL, 2, -40, 0.1, 0, NULL},         // (A*256+B)/10-40
    {"Catalyst Temp Bank 2 S2",  "013F", "413F", "°C",   NULL, 2, -40, 0.1, 0, NULL},         // (A*256+B)/10-40
    
    // Next block of supported PIDs
    {"PIDs Supported 41-60",     "0140", "4140", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    
    // Monitor Status and Control PIDs
    {"Monitor Status Drive Cycle", "0141", "4141", "",    NULL, 4, 0, 0, 0, parse_monitor_status},
    {"Control Module Voltage",   "0142", "4142", "V",     NULL, 2, 0, 0.001, 0, NULL},         // (A*256+B)/1000
    {"Absolute Load Value",      "0143", "4143", "%%",     NULL, 2, 0, 0.3922, 0, NULL},        // (A*256+B)*100/255
    {"Air-Fuel Equivalence Ratio", "0144", "4144", "",    NULL, 2, 0, 0.0000305, 0, NULL},     // (A*256+B)/32768
    {"Relative Throttle Position", "0145", "4145", "%%",   NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Ambient Air Temperature",  "0146", "4146", "°C",    NULL, 1, 0, 1, -40, NULL},           // A-40
    {"Absolute Throttle Pos B",  "0147", "4147", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Absolute Throttle Pos C",  "0148", "4148", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Accelerator Pedal Pos D",  "0149", "4149", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Accelerator Pedal Pos E",  "014A", "414A", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Accelerator Pedal Pos F",  "014B", "414B", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Commanded Throttle Actuator", "014C", "414C", "%%",  NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Time Run with MIL On",     "014D", "414D", "min",   NULL, 2, 0, 1, 0, NULL},             // A*256+B
    {"Time Since Codes Cleared", "014E", "414E", "min",   NULL, 2, 0, 1, 0, NULL},             // A*256+B
    
    // Maximum Values Records (complex multi-field)
    {"Max Values Record",        "014F", "414F", "",      NULL, 4, 0, 0, 0, parse_max_values_record},
    {"Max Air Flow Rate Record", "0150", "4150", "",      NULL, 4, 0, 0, 0, parse_max_values_record},
    
    // Fuel Type and Advanced PIDs
    {"Fuel Type",                "0151", "4151", "",      NULL, 1, 0, 0, 0, parse_fuel_type},
    {"Ethanol Fuel Percentage",  "0152", "4152", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Absolute Evap Vapor Pressure", "0153", "4153", "kPa", NULL, 2, 0, 0.005, 0, NULL},       // (A*256+B)/200
    {"Evap Vapor Pressure",      "0154", "4154", "Pa",    NULL, 2, -32767, 1, 0, NULL},        // (A*256+B)-32767
    {"Short Term O2 Trim Bank 1", "0155", "4155", "%%",    NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Long Term O2 Trim Bank 1", "0156", "4156", "%%",     NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Short Term O2 Trim Bank 2", "0157", "4157", "%%",    NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Long Term O2 Trim Bank 2", "0158", "4158", "%%",     NULL, 1, -128, 0.78125, 0, NULL},    // (A-128)*100/128
    {"Fuel Rail Pressure Abs",  "0159", "4159", "kPa",    NULL, 2, 0, 10, 0, NULL},            // (A*256+B)*10
    {"Relative Accel Pedal Pos", "015A", "415A", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Hybrid Battery Life",      "015B", "415B", "%%",     NULL, 1, 0, 0.3922, 0, NULL},        // A*100/255
    {"Engine Oil Temperature",   "015C", "415C", "°C",    NULL, 1, 0, 1, -40, NULL},           // A-40
    {"Fuel Injection Timing",    "015D", "415D", "°",     NULL, 2, -210, 0.0078125, 0, NULL},  // (A*256+B)/128-210
    {"Engine Fuel Rate",         "015E", "415E", "L/h",   NULL, 2, 0, 0.05, 0, NULL},          // (A*256+B)*0.05
    {"Emission Requirements",    "015F", "415F", "",      NULL, 1, 0, 0, 0, parse_obd_standards},
    
    // Next block of supported PIDs
    {"PIDs Supported 61-80",     "0160", "4160", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    
    // Torque and Advanced Engine PIDs
    {"Driver Demand Torque",     "0161", "4161", "%%",     NULL, 1, -125, 1, 0, NULL},          // A-125
    {"Actual Engine Torque",     "0162", "4162", "%%",     NULL, 1, -125, 1, 0, NULL},          // A-125
    {"Engine Reference Torque",  "0163", "4163", "Nm",    NULL, 2, 0, 1, 0, NULL},             // A*256+B
    {"Engine Percent Torque",    "0164", "4164", "",      NULL, 5, 0, 0, 0, parse_engine_percent_torque},
    {"Auxiliary Input/Output",   "0165", "4165", "",      NULL, 2, 0, 0, 0, parse_auxiliary_io},
    
    // Advanced Sensor PIDs (require complex parsing for multi-sensor data)
    {"Mass Air Flow Sensor",     "0166", "4166", "",      NULL, 6, 0, 0, 0, NULL}, // Complex multi-sensor
    {"Engine Coolant Temp Sensor", "0167", "4167", "",    NULL, 3, 0, 0, 0, NULL}, // Complex multi-sensor  
    {"Intake Air Temp Sensor",   "0168", "4168", "",      NULL, 7, 0, 0, 0, NULL}, // Complex multi-sensor
    
    // ==================== DIESEL-SPECIFIC PIDs ====================
    
    {"Commanded EGR and Error",  "0169", "4169", "",      NULL, 7, 0, 0, 0, NULL}, // Complex
    {"Commanded Diesel Intake",  "016A", "416A", "",      NULL, 5, 0, 0, 0, NULL}, // Complex
    {"EGR Temperature",          "016B", "416B", "",      NULL, 7, 0, 0, 0, NULL}, // Complex
    {"Commanded Throttle Control", "016C", "416C", "",    NULL, 5, 0, 0, 0, NULL}, // Complex
    {"Fuel Pressure Control",    "016D", "416D", "",      NULL, 6, 0, 0, 0, NULL}, // Complex
    {"Injection Pressure Control", "016E", "416E", "",    NULL, 5, 0, 0, 0, NULL}, // Complex
    
    // ==================== TURBOCHARGER PIDs ====================
    
    {"Turbo Compressor Inlet Pressure", "016F", "416F", "",  NULL, 3, 0, 0, 0, NULL}, // Complex
    {"Boost Pressure Control",  "0170", "4170", "",      NULL, 9, 0, 0, 0, NULL}, // Complex
    {"Variable Geometry Turbo", "0171", "4171", "",      NULL, 7, 0, 0, 0, NULL}, // Complex
    {"Wastegate Control",        "0172", "4172", "",      NULL, 5, 0, 0, 0, NULL}, // Complex
    {"Exhaust Pressure",         "0173", "4173", "",      NULL, 9, 0, 0, 0, NULL}, // Complex
    {"Turbocharger RPM",         "0174", "4174", "",      NULL, 5, 0, 0, 0, NULL}, // Complex
    {"Turbocharger Temperature", "0175", "4175", "",      NULL, 7, 0, 0, 0, NULL}, // Complex
    {"Turbocharger Temperature B", "0176", "4176", "",    NULL, 7, 0, 0, 0, NULL}, // Complex
    {"Charge Air Cooler Temp",   "0177", "4177", "",      NULL, 5, 0, 0, 0, NULL}, // Complex
    
    // ==================== EXHAUST GAS TEMPERATURE PIDs ====================
    
    {"EGT Bank 1",               "0178", "4178", "",      NULL, 9, 0, 0, 0, NULL}, // Complex EGT parsing
    {"EGT Bank 2",               "0179", "4179", "",      NULL, 9, 0, 0, 0, NULL}, // Complex EGT parsing
    
    // PID support ranges
    {"PIDs Supported 7A-80",     "017A", "417A", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    {"DPF Temperature",          "017B", "417B", "",      NULL, 9, 0, 0, 0, NULL}, // Complex
    {"PIDs Supported 7C-9F",     "017C", "417C", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    {"PIDs Supported 7D-9F",     "017D", "417D", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    {"PIDs Supported 7E-9F",     "017E", "417E", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    
    // ==================== LONG-TERM PIDs ====================
    
    {"Engine Run Time",          "017F", "417F", "s",     NULL, 4, 0, 1, 0, NULL}, // A*16777216+B*65536+C*256+D
    
    // ==================== EXTENDED PIDs (80+) ====================
    
    {"PIDs Supported 81-A0",     "0180", "4180", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    {"PIDs Supported A1-C0",     "01A0", "41A0", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    {"PIDs Supported C1-E0",     "01C0", "41C0", "",      NULL, 4, 0, 0, 0, parse_supported_pids},
    
    // ==================== MANUFACTURER-SPECIFIC PLACEHOLDER SECTION ====================
    // Note: These would be added separately based on vehicle manufacturer
};
static const size_t pid_table_size = sizeof(pid_table) / sizeof(pid_table[0]);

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
    
    
  
    const char *pid = pid_info->request_pid;
    esp_err_t result = obd2_send_pid(pid);
    
    if (result == ESP_OK) {
        ESP_LOGI(TAG, "✅ PID request sent successfully");
    } else {
        ESP_LOGE(TAG, "❌ PID request failed: %s", esp_err_to_name(result));
    }
    clear_obd2_static_buffers();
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
            strncpy(parse_stats.last_successful_pid, g_pid_code, sizeof(parse_stats.last_successful_pid) - 1);
            parse_stats.last_successful_pid[sizeof(parse_stats.last_successful_pid) - 1] = '\0';
            
          
            ESP_LOGI(TAG, "🔧 Calling parsing function...");
            char parsed_value[64];
            if (pid_table[i].parse_fn) {
                pid_table[i].parse_fn(g_data_part, parsed_value, sizeof(parsed_value));
            }
            else{
                transform_pid_value(g_data_part,pid_table[i].data_bytes, 
                                    pid_table[i].pre_offset, pid_table[i].scale, 
                                    pid_table[i].post_offset, parsed_value, sizeof(parsed_value));
            }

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

void clear_obd2_static_buffers(void) {
    // These are the static buffers from obd2.c that accumulate data:
    // extern char g_working_buffer[512];
    // extern char g_pid_code[8]; 
    // extern char g_data_part[256];
    
    // If you can't access them as extern, add this function inside obd2.c:
    memset(g_working_buffer, 0, sizeof(g_working_buffer));
    memset(g_pid_code, 0, sizeof(g_pid_code));
    memset(g_data_part, 0, sizeof(g_data_part));
    
    ESP_LOGD(TAG, "🧹 Cleared OBD2 static buffers");
}

esp_err_t transform_pid_value(const char *hex_data, 
                              uint8_t data_bytes,
                              float pre_offset,
                              float scale, 
                              float post_offset,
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
    } else {
        return ESP_ERR_INVALID_ARG;
    }
    
    // Universal formula: (raw + pre_offset) * scale + post_offset
    result = (raw_value + pre_offset) * scale + post_offset;
    
    snprintf(output, output_size, "%.1f", result);
    return ESP_OK;
}

static void parse_supported_pids(const char *value, char *output, size_t output_size) {
    // Parse 4-byte bitfield showing which PIDs are supported
    // Implementation needed
    snprintf(output, output_size, "PID Support Bitfield");
}

static void parse_monitor_status(const char *value, char *output, size_t output_size) {
    // Parse 4-byte monitor status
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
    // Parse fuel system status bytes
    unsigned int sys1, sys2;
    if (sscanf(value, "%2x%2x", &sys1, &sys2) == 2) {
        const char* status_names[] = {"Off", "Open Loop-Cold", "Closed Loop", "", 
                                      "Open Loop-Load", "", "", "", "Open Loop-Fault"};
        if (sys1 < 9) {
            snprintf(output, output_size, "Sys1:%s", status_names[sys1]);
        } else {
            snprintf(output, output_size, "Sys1:Unknown");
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
            snprintf(output, output_size, "Unknown");
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_oxygen_sensors_present(const char *value, char *output, size_t output_size) {
    int sensors;
    if (sscanf(value, "%2x", &sensors) == 1) {
        snprintf(output, output_size, "Bank1:%d Bank2:%d", 
                 __builtin_popcount(sensors & 0x0F),
                 __builtin_popcount(sensors & 0xF0) >> 4);
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_obd_standards(const char *value, char *output, size_t output_size) {
    int standard;
    if (sscanf(value, "%2x", &standard) == 1) {
        const char* standards[] = {"Unknown", "OBD-II CARB", "OBD EPA", "OBD/OBD-II", 
                                   "OBD-I", "NO OBD", "EOBD", "EOBD/OBD-II", "EOBD/OBD", 
                                   "EOBD/OBD/OBD-II", "JOBD", "JOBD/OBD-II", "JOBD/EOBD", 
                                   "JOBD/EOBD/OBD-II"};
        if (standard < 14) {
            snprintf(output, output_size, "%s", standards[standard]);
        } else {
            snprintf(output, output_size, "Standard %d", standard);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_fuel_type(const char *value, char *output, size_t output_size) {
    int fuel_type;
    if (sscanf(value, "%2x", &fuel_type) == 1) {
        const char* fuels[] = {"N/A", "Gasoline", "Methanol", "Ethanol", "Diesel", 
                               "LPG", "CNG", "Propane", "Electric", "Bifuel-Gas", 
                               "Bifuel-Methanol", "Bifuel-Ethanol", "Bifuel-LPG", 
                               "Bifuel-CNG", "Bifuel-Propane", "Bifuel-Electric"};
        if (fuel_type < 16) {
            snprintf(output, output_size, "%s", fuels[fuel_type]);
        } else {
            snprintf(output, output_size, "Type %d", fuel_type);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

// Placeholder implementations for complex parsing functions
static void parse_freeze_frame_dtc(const char *value, char *output, size_t output_size) {
    snprintf(output, output_size, "DTC:%s", value); // Simplified
}

static void parse_oxygen_sensor_voltage(const char *value, char *output, size_t output_size) {
    unsigned int volt, trim;
    if (sscanf(value, "%2x%2x", &volt, &trim) == 2) {
        float voltage = volt * 0.005; // 5mV per count
        float fuel_trim = (trim == 0xFF) ? 0 : (trim - 128) * 100.0 / 128;
        snprintf(output, output_size, "%.3fV %.1f%%", voltage, fuel_trim);
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_oxygen_sensor_lambda(const char *value, char *output, size_t output_size) {
    // Complex 4-byte lambda + voltage parsing - simplified implementation
    snprintf(output, output_size, "Lambda:%s", value);
}

static void parse_max_values_record(const char *value, char *output, size_t output_size) {
    // Complex multi-field record - simplified implementation  
    snprintf(output, output_size, "MaxRec:%s", value);
}

static void parse_engine_percent_torque(const char *value, char *output, size_t output_size) {
    // 5-byte torque data - simplified implementation
    snprintf(output, output_size, "TorqueData:%s", value);
}

static void parse_auxiliary_io(const char *value, char *output, size_t output_size) {
    // 2-byte auxiliary I/O bitfield - simplified implementation
    snprintf(output, output_size, "AuxIO:%s", value);
}