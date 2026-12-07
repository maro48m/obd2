#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "obd2.h"
#include "elm327.h"
#include "types.h"


#define TAG "OBD2"

// Logging macros - errors always enabled, others controlled by OBD2_VERBOSE_LOGS
#if OBD2_VERBOSE_LOGS
    #define LOG_I(tag, format, ...) ESP_LOGI(tag, format, ##__VA_ARGS__)
    #define LOG_W(tag, format, ...) ESP_LOGW(tag, format, ##__VA_ARGS__)
    #define LOG_D(tag, format, ...) ESP_LOGD(tag, format, ##__VA_ARGS__)
#else
    #define LOG_I(tag, format, ...)
    #define LOG_W(tag, format, ...)
    #define LOG_D(tag, format, ...)
#endif
// Errors always enabled
#define LOG_E(tag, format, ...) ESP_LOGE(tag, format, ##__VA_ARGS__)

static obd2_response_cb_t response_callback = NULL;

#define DEFAULT_BROADCAST_HEADER "7DF"

// CAN header the adapter currently sends to; "" = unknown (a failed ATSH), which
// forces an ATSH before the next request. Guarded by req_mux.
static char current_active_header[8] = DEFAULT_BROADCAST_HEADER;

// CAN receive filter the adapter currently uses: "" = default (ATZ / plain
// "ATCRA" - answers from 7E8-7EF), "7CE" etc. = set by "ATCRA<id>",
// RX_FILTER_UNKNOWN after a failed ATCRA. Guarded by req_mux.
#define RX_FILTER_UNKNOWN "?"
static char current_rx_filter[OBD2_RX_FILTER_LEN] = "";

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
static char g_line_buffer[512];     // raw response split into lines in place
static char g_working_buffer[512];  // assembled answer as continuous hex
static char g_pid_code[8];
static char g_data_part[256];

// Copies of the extracted code and data used while matching table entries.
// The response callback may clear g_pid_code/g_data_part (clear_obd2_static_buffers),
// and one answer can feed several entries (e.g. fields of one 2101 block).
static char g_match_code[sizeof(g_pid_code)];
static char g_match_data[sizeof(g_data_part)];

// Largest assembled answer (response code + data) the parser accepts, in bytes.
// Keeps the data part, stored as hex text, within g_data_part.
#define OBD2_MAX_MESSAGE_BYTES 127

// Range base for parse_supported_pids(), which only receives the data bytes
static uint8_t current_support_base_pid = 0;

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
static void parse_oxygen_sensors_present_2bank(const char *value, char *output, size_t output_size);
static void parse_emission_requirements(const char *value, char *output, size_t output_size);

static const char* get_effective_header(const pid_info_t *pid_info);

// Comprehensive OBD-II PID table using enhanced structure
// Format: {name, request_pid, response_pid, unit, header, data_bytes, start_byte, pre_offset, scale, post_offset, decimal, parse_fn, is_supported, min, max, label_scale, needle_scale, is_signed, bit_mask}
static pid_info_t pid_table[] = {
    // ==================== MODE 01 SERVICE PIDs ====================

    // PID Support and Status PIDs (require custom parsing)
    {"PIDs Supported 01-20",     "0100", "4100", "",      NULL, 4, 0, 0, 0, 0, 0, parse_supported_pids, true, 0, 0, 1.0, 1.0, false, 0},
    {"PIDs Supported 21-40",     "0120", "4120", "",      NULL, 4, 0, 0, 0, 0, 0, parse_supported_pids, true, 0, 0, 1.0, 1.0, false, 0},
    {"PIDs Supported 41-60",     "0140", "4140", "",      NULL, 4, 0, 0, 0, 0, 0, parse_supported_pids, true, 0, 0, 1.0, 1.0, false, 0},
    {"PIDs Supported 61-80",     "0160", "4160", "",      NULL, 4, 0, 0, 0, 0, 0, parse_supported_pids, true, 0, 0, 1.0, 1.0, false, 0},

    {"Monitor Status",           "0101", "4101", "",      NULL, 4, 0, 0, 0, 0, 0, parse_monitor_status, false, 0, 0, 1.0, 1.0, false, 0},
    {"Freeze Frame DTC",         "0102", "4102", "",      NULL, 2, 0, 0, 0, 0, 0, parse_freeze_frame_dtc, false, 0, 0, 1.0, 1.0, false, 0},
    {"Fuel System Status",       "0103", "4103", "",      NULL, 2, 0, 0, 0, 0, 0, parse_fuel_system_status, false, 0, 0, 1.0, 1.0, false, 0},

    // Engine Performance PIDs (universal formula) - Updated with realistic ranges
    {"Engine Load",              "0104", "4104", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Coolant Temperature",      "0105", "4105", "°C",    NULL, 1, 0, 0, 1, -40, 0, NULL, false, -40, 150, 1.0, 1.0, false, 0},         // -40°C to 150°C
    {"Short Fuel Trim Bank 1",   "0106", "4106", "%",     NULL, 1, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to +99.2%
    {"Long Fuel Trim Bank 1",    "0107", "4107", "%",     NULL, 1, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to +99.2%
    {"Short Fuel Trim Bank 2",   "0108", "4108", "%",     NULL, 1, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to +99.2%
    {"Long Fuel Trim Bank 2",    "0109", "4109", "%",     NULL, 1, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to +99.2%
    {"Fuel Pressure",            "010A", "410A", "kPa",   NULL, 1, 0, 0, 3, 0, 0, NULL, false, 0, 765, 0.1, 0.1, false, 0},             // 0-765 kPa, labels 0-76.5 (×10kPa)
    {"Intake Manifold Pressure", "010B", "410B", "kPa",   NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 255, 1.0, 1.0, false, 0},            // 0-255 kPa
    {"Engine RPM",               "010C", "410C", "rpm",   NULL, 2, 0, 0, 0.25, 0, 0, NULL, false, 0, 8000, 0.001, 0.1, false, 0},       // 0-8000 RPM, label_scale 0.001, needle_scale 0.1
    {"Vehicle Speed",            "010D", "410D", "km/h",  NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 255, 1.0, 1.0, false, 0},             // 0-255 km/h
    {"Timing Advance",           "010E", "410E", "°",     NULL, 1, 0, 0, 0.5, -64, 1, NULL, false, -64, 63.5, 1.0, 1.0, false, 0},      // -64° to 63.5°
    {"Intake Air Temperature",   "010F", "410F", "°C",    NULL, 1, 0, 0, 1, -40, 0, NULL, false, -40, 215, 1.0, 1.0, false, 0},         // -40°C to 215°C
    {"MAF Air Flow Rate",        "0110", "4110", "g/s",   NULL, 2, 0, 0, 0.01, 0, 2, NULL, false, 0, 655.35, 0.01, 0.1, false, 0},      // 0-655.35 g/s, label_scale 0.01, needle_scale 0.1
    {"Throttle Position",        "0111", "4111", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Secondary Air Status",     "0112", "4112", "",      NULL, 1, 0, 0, 0, 0, 0, parse_secondary_air_status, false, 0, 0, 1.0, 1.0, false, 0},
    {"O2 Sensors Present",       "0113", "4113", "",      NULL, 1, 0, 0, 0, 0, 0, parse_oxygen_sensors_present_2bank, false, 0, 0, 1.0, 1.0, false, 0},

    // O2 Sensor PIDs with voltage ranges
    {"O2 Sensor 1 Bank 1",       "0114", "4114", "V/%",   NULL, 2, 0, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false, 0, 1.275, 0.001, 0.1, false, 0}, // 0-1.275V
    {"O2 Sensor 2 Bank 1",       "0115", "4115", "V/%",   NULL, 2, 0, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false, 0, 1.275, 0.001, 0.1, false, 0}, // 0-1.275V
    {"O2 Sensor 3 Bank 1",       "0116", "4116", "V/%",   NULL, 2, 0, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false, 0, 1.275, 0.001, 0.1, false, 0}, // 0-1.275V
    {"O2 Sensor 4 Bank 1",       "0117", "4117", "V/%",   NULL, 2, 0, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false, 0, 1.275, 0.001, 0.1, false, 0}, // 0-1.275V
    {"O2 Sensor 1 Bank 2",       "0118", "4118", "V/%",   NULL, 2, 0, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false, 0, 1.275, 0.001, 0.1, false, 0}, // 0-1.275V
    {"O2 Sensor 2 Bank 2",       "0119", "4119", "V/%",   NULL, 2, 0, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false, 0, 1.275, 0.001, 0.1, false, 0}, // 0-1.275V
    {"O2 Sensor 3 Bank 2",       "011A", "411A", "V/%",   NULL, 2, 0, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false, 0, 1.275, 0.001, 0.1, false, 0}, // 0-1.275V
    {"O2 Sensor 4 Bank 2",       "011B", "411B", "V/%",   NULL, 2, 0, 0, 0, 0, 0, parse_oxygen_sensor_voltage, false, 0, 1.275, 0.001, 0.1, false, 0}, // 0-1.275V
    {"OBD Standards",            "011C", "411C", "",      NULL, 1, 0, 0, 0, 0, 0, parse_obd_standards, false, 0, 0, 1.0, 1.0, false, 0},
    {"O2 Sensors Present",       "011D", "411D", "",      NULL, 1, 0, 0, 0, 0, 0, parse_oxygen_sensors_present, false, 0, 0, 1.0, 1.0, false, 0},
    {"Auxiliary Input Status",   "011E", "411E", "",      NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 1, 1.0, 1.0, false, 0},               // Binary 0-1
    {"Run Time Since Start",     "011F", "411F", "s",     NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 0.001, 0.01, false, 0},          // 0-65535 seconds (18+ hours), labels 0-65.5 (×1000s), needle 0-655

    // Additional Performance PIDs - Updated with realistic ranges
    {"Distance with MIL On",     "0121", "4121", "km",    NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 0.001, 0.01, false, 0},          // 0-65535 km, labels 0-65.5 (×1000km), needle 0-655
    {"Fuel Rail Pressure",       "0122", "4122", "kPa",   NULL, 2, 0, 0, 0.079, 0, 2, NULL, false, 0, 5177, 0.1, 0.1, false, 0},        // 0-5177 kPa, labels 0-517.7 (×10kPa)
    {"Fuel Rail Gauge Pressure", "0123", "4123", "kPa",   NULL, 2, 0, 0, 10, 0, 0, NULL, false, 0, 655350, 0.001, 0.01, false, 0},       // 0-655350 kPa (ultra-high pressure)

    // O2 Sensor PIDs (Lambda) with A/F ratio ranges
    {"O2 Sensor 1 Bank 1 Lambda", "0124", "4124", "λ/V",  NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 2 Bank 1 Lambda", "0125", "4125", "λ/V",  NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 3 Bank 1 Lambda", "0126", "4126", "λ/V",  NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 4 Bank 1 Lambda", "0127", "4127", "λ/V",  NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 1 Bank 2 Lambda", "0128", "4128", "λ/V",  NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 2 Bank 2 Lambda", "0129", "4129", "λ/V",  NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 3 Bank 2 Lambda", "012A", "412A", "λ/V",  NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 4 Bank 2 Lambda", "012B", "412B", "λ/V",  NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda

    {"Commanded EGR",            "012C", "412C", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"EGR Error",                "012D", "412D", "%",     NULL, 1, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to 99.2%
    {"Commanded Evap Purge",     "012E", "412E", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Fuel Tank Level",          "012F", "412F", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%

    {"Warm-ups Since Clear",     "0130", "4130", "count", NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 255, 1.0, 1.0, false, 0},             // 0-255 cycles
    {"Distance Since Clear",     "0131", "4131", "km",    NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 0.001, 0.01, false, 0},          // 0-65535 km, labels 0-65.5 (×1000km), needle 0-655
    {"Evap System Pressure",     "0132", "4132", "Pa",    NULL, 2, 0, 0, 0.25, -8192, 2, NULL, false, -8192, 8191.75, 0.001, 0.01, false, 0}, // -8192 to 8191.75 Pa, labels -8.2 to 8.2 (×1000Pa), needle -82 to 82
    {"Absolute Barometric Pressure", "0133", "4133", "kPa", NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 255, 1.0, 1.0, false, 0},          // 0-255 kPa (sea level ~101 kPa)

    // O2 Sensor Current PIDs with current ranges
    {"O2 Sensor 1 Bank 1 Current", "0134", "4134", "λ/mA", NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 2 Bank 1 Current", "0135", "4135", "λ/mA", NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 3 Bank 1 Current", "0136", "4136", "λ/mA", NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 4 Bank 1 Current", "0137", "4137", "λ/mA", NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 1 Bank 2 Current", "0138", "4138", "λ/mA", NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 2 Bank 2 Current", "0139", "4139", "λ/mA", NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 3 Bank 2 Current", "013A", "413A", "λ/mA", NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda
    {"O2 Sensor 4 Bank 2 Current", "013B", "413B", "λ/mA", NULL, 4, 0, 0, 0, 0, 0, parse_oxygen_sensor_lambda, false, 0.5, 2.0, 0.001, 0.1, false, 0}, // 0.5-2.0 lambda

    {"Catalyst Temperature B1S1", "013C", "413C", "°C",   NULL, 2, 0, 0, 0.1, -40, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},    // -40°C to 6513.5°C (very hot!)
    {"Catalyst Temperature B2S1", "013D", "413D", "°C",   NULL, 2, 0, 0, 0.1, -40, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},    // -40°C to 6513.5°C
    {"Catalyst Temperature B1S2", "013E", "413E", "°C",   NULL, 2, 0, 0, 0.1, -40, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},    // -40°C to 6513.5°C
    {"Catalyst Temperature B2S2", "013F", "413F", "°C",   NULL, 2, 0, 0, 0.1, -40, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},    // -40°C to 6513.5°C

    // More Advanced PIDs with realistic ranges
    {"Monitor Status This Cycle", "0141", "4141", "",     NULL, 4, 0, 0, 0, 0, 0, parse_monitor_status, false, 0, 0, 1.0, 1.0, false, 0},
    {"Control Module Voltage",   "0142", "4142", "V",     NULL, 2, 0, 0, 0.001, 0, 3, NULL, false, 8, 18, 0.001, 0.1, false, 0},         // 8-18V typical automotive range
    {"Absolute Load Value",      "0143", "4143", "%",     NULL, 2, 0, 0, 0.3922, 0, 1, NULL, false, 0, 25700, 1.0, 10.0, false, 0},       // 0-25700% (can exceed 100%)
    {"Fuel-Air Ratio",           "0144", "4144", "λ",     NULL, 2, 0, 0, 0.0000305, 0, 4, NULL, false, 0.5, 2.0, 0.0001, 0.01, false, 0}, // 0.5-2.0 lambda (A/F ratio)
    {"Relative Throttle Position", "0145", "4145", "%",   NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Ambient Air Temperature",  "0146", "4146", "°C",    NULL, 1, 0, 0, 1, -40, 0, NULL, false, -40, 215, 1.0, 1.0, false, 0},         // -40°C to 215°C

    {"Absolute Throttle Pos B",  "0147", "4147", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Absolute Throttle Pos C",  "0148", "4148", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Accelerator Pedal Pos D",  "0149", "4149", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Accelerator Pedal Pos E",  "014A", "414A", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Accelerator Pedal Pos F",  "014B", "414B", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Commanded Throttle Actuator", "014C", "414C", "%",  NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%

    {"Time Run with MIL On",     "014D", "414D", "min",   NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 0.001, 0.01, false, 0},          // 0-65535 minutes, labels 0-65.5 (×1000min), needle 0-655
    {"Time Since Codes Cleared", "014E", "414E", "min",   NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 0.001, 0.01, false, 0},          // 0-65535 minutes, labels 0-65.5 (×1000min), needle 0-655
    {"Max Values",               "014F", "414F", "",      NULL, 4, 0, 0, 0, 0, 0, parse_max_values_record, false, 0, 0, 1.0, 1.0, false, 0}, // Max equiv ratio, O2 voltage, O2 current, intake pressure

    // Advanced Fuel System PIDs
    {"Max MAF Rate",             "0150", "4150", "g/s",   NULL, 1, 0, 0, 10, 0, 0, NULL, false, 0, 2550, 0.1, 0.1, false, 0},           // 0-2550 g/s, labels 0-255 (×10g/s)
    {"Fuel Type",                "0151", "4151", "",      NULL, 1, 0, 0, 0, 0, 0, parse_fuel_type, false, 0, 0, 1.0, 1.0, false, 0},
    {"Ethanol Fuel Percentage",  "0152", "4152", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100% (E85 = 85%)

    // Advanced Temperature PIDs
    {"Absolute Evap Pressure",   "0153", "4153", "kPa",   NULL, 2, 0, 0, 0.005, 0, 3, NULL, false, 0, 327.675, 1.0, 1.0, false, 0},     // 0-327.675 kPa
    {"Evap Pressure",            "0154", "4154", "Pa",    NULL, 2, 0, 0, 1, -32767, 0, NULL, false, -32767, 32768, 0.001, 0.1, false, 0},  // -32767 to 32768 Pa, labels -32.8 to 32.8 (×1000Pa)
    {"Short Fuel Trim B1&B2",    "0155", "4155", "%",     NULL, 2, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to 99.2%
    {"Long Fuel Trim B1&B2",     "0156", "4156", "%",     NULL, 2, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to 99.2%
    {"Short Fuel Trim B3&B4",    "0157", "4157", "%",     NULL, 2, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to 99.2%
    {"Long Fuel Trim B3&B4",     "0158", "4158", "%",     NULL, 2, 0, -128, 0.78125, 0, 1, NULL, false, -100, 99.2, 1.0, 1.0, false, 0}, // -100% to 99.2%
    {"Fuel Rail Absolute Press", "0159", "4159", "kPa",   NULL, 2, 0, 0, 10, 0, 0, NULL, false, 0, 655350, 0.001, 0.001, false, 0},        // 0-655350 kPa, labels 0-655 (×1000kPa), needle 0-655
    {"Relative Accel Pedal Pos", "015A", "415A", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100%
    {"Hybrid Battery Remaining", "015B", "415B", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},        // 0-100% (hybrid vehicles)
    {"Engine Oil Temperature",   "015C", "415C", "°C",    NULL, 1, 0, 0, 1, -40, 0, NULL, false, -40, 215, 1.0, 1.0, false, 0},         // -40°C to 215°C
    {"Fuel Injection Timing",    "015D", "415D", "°",     NULL, 2, 0, 0, 0.0078125, -210, 3, NULL, false, -210, 301.99, 1.0, 1.0, false, 0}, // -210° to 301.99°
    {"Engine Fuel Rate",         "015E", "415E", "L/h",   NULL, 2, 0, 0, 0.05, 0, 2, NULL, false, 0, 3276.75, 0.1, 0.1, false, 0},      // 0-3276.75 L/h
    {"Emission Requirements",    "015F", "415F", "",      NULL, 1, 0, 0, 0, 0, 0, parse_emission_requirements, false, 0, 0, 1.0, 1.0, false, 0},

    // PIDs 61-80 Series with realistic automotive ranges
    {"Driver Demand Torque",     "0161", "4161", "%",     NULL, 1, 0, -125, 1, 0, 0, NULL, false, -125, 130, 1.0, 1.0, false, 0},        // -125% to 130%
    {"Actual Engine Torque",     "0162", "4162", "%",     NULL, 1, 0, -125, 1, 0, 0, NULL, false, -125, 130, 1.0, 1.0, false, 0},        // -125% to 130%
    {"Engine Reference Torque",  "0163", "4163", "Nm",    NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 0.001, 0.01, false, 0},          // 0-65535 Nm, labels 0-65.5 (×1000Nm), needle 0-655
    {"Engine Percent Torque",    "0164", "4164", "%",     NULL, 5, 0, 0, 0, 0, 0, parse_engine_percent_torque, false, -125, 130, 1.0, 1.0, false, 0}, // Multiple torque values

    // Advanced Auxiliary Systems
    {"Auxiliary I/O Supported",  "0165", "4165", "",      NULL, 2, 0, 0, 0, 0, 0, parse_auxiliary_io, false, 0, 0, 1.0, 1.0, false, 0},

    // ==================== PIDs 66-7F Series - Advanced sensors ====================
    // Note: start_byte=1 for PIDs with "supported" byte at position 0
    {"Mass Air Flow Sensor A",   "0166", "4166", "g/s",   NULL, 2, 1, 0, 0.03125, 0, 2, NULL, false, 0, 655.35, 0.01, 0.1, false, 0},      // Sensor A only (bytes 1-2)
    {"Engine Coolant Temp 2",    "0167", "4167", "°C",    NULL, 1, 1, -40, 1, 0, 0, NULL, false, -40, 215, 1.0, 1.0, false, 0},            // Sensor 1 only (byte 1)
    {"Intake Air Temp 2",        "0168", "4168", "°C",    NULL, 1, 1, -40, 1, 0, 0, NULL, false, -40, 215, 1.0, 1.0, false, 0},            // Sensor 1 only
    {"Commanded EGR 2",          "0169", "4169", "%",     NULL, 1, 1, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},           // Commanded only (byte A)
    {"Diesel Intake Air Flow",   "016A", "416A", "%",     NULL, 1, 1, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},           // Commanded only
    {"EGR Temperature",          "016B", "416B", "°C",    NULL, 2, 1, -40, 0.03125, 0, 1, NULL, false, -40, 2007, 1.0, 1.0, false, 0},
    {"Throttle Actuator Ctrl 2", "016C", "416C", "%",     NULL, 1, 1, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},           // Commanded only
    {"Fuel Pressure Control",    "016D", "416D", "kPa",   NULL, 2, 1, 0, 10, 0, 0, NULL, false, 0, 655350, 0.1, 0.1, false, 0},            // Commanded pressure (bytes 1-2)
    {"Injection Pressure Ctrl",  "016E", "416E", "kPa",   NULL, 2, 1, 0, 10, 0, 0, NULL, false, 0, 655350, 0.1, 0.1, false, 0},            // Commanded pressure
    {"Turbo Compressor Inlet",   "016F", "416F", "kPa",   NULL, 2, 1, 0, 0.03125, 0, 2, NULL, false, 0, 2047.97, 1.0, 1.0, false, 0},      // Pressure (bytes 1-2)
    {"Boost Pressure Control",   "0170", "4170", "kPa",   NULL, 2, 1, 0, 0.03125, 0, 2, NULL, false, 0, 2047.97, 1.0, 1.0, false, 0},      // Pressure A (bytes 1-2)
    {"VGT Control",              "0171", "4171", "%",     NULL, 2, 1, 0, 0.001526, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},         // Commanded (100/65535)
    {"Wastegate Control",        "0172", "4172", "%",     NULL, 2, 1, 0, 0.001526, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},         // Commanded
    {"Exhaust Pressure",         "0173", "4173", "kPa",   NULL, 2, 1, 0, 0.01, 0, 2, NULL, false, 0, 655.35, 1.0, 1.0, false, 0},
    {"Turbocharger RPM A",       "0174", "4174", "rpm",   NULL, 2, 1, 0, 1, 0, 0, NULL, false, 0, 65535, 0.001, 0.01, false, 0},           // Turbo A only
    {"Turbocharger Temp A1",     "0175", "4175", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},       // Temp 1 only
    {"Turbocharger Temp B1",     "0176", "4176", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},       // Temp 1 only
    {"Charge Air Cooler Temp",   "0177", "4177", "°C",    NULL, 1, 1, -40, 1, 0, 0, NULL, false, -40, 215, 1.0, 1.0, false, 0},            // Inlet temp only
    {"EGT Bank 1 Sensor 1",      "0178", "4178", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},       // Sensor 1 only
    {"EGT Bank 2 Sensor 1",      "0179", "4179", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},       // Sensor 1 only
    {"DPF Differential Press",   "017A", "417A", "kPa",   NULL, 2, 1, 0, 0.01, 0, 2, NULL, false, 0, 655.35, 1.0, 1.0, false, 0},
    {"DPF Temperature",          "017B", "417B", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},
    {"DPF Inlet Temperature",    "017C", "417C", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},       // Inlet temp only
    {"NOx NTE Status",           "017D", "417D", "",      NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 3, 1.0, 1.0, false, 0},                  // Raw status code
    {"PM NTE Status",            "017E", "417E", "",      NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 3, 1.0, 1.0, false, 0},                  // Raw status code
    {"Engine Run Time",          "017F", "417F", "s",     NULL, 4, 1, 0, 1, 0, 0, NULL, false, 0, 4294967295, 0.000001, 0.00001, false, 0}, // Total seconds

    // ==================== PIDs 80+ Series - Extended Range ====================
    {"PIDs Supported 81-A0",     "0180", "4180", "",      NULL, 4, 0, 0, 0, 0, 0, parse_supported_pids, true, 0, 0, 1.0, 1.0, false, 0},
    {"AECD Timer 1",             "0181", "4181", "s",     NULL, 4, 1, 0, 1, 0, 0, NULL, false, 0, 4294967295, 0.000001, 0.00001, false, 0}, // First timer only
    {"AECD Timer 6",             "0182", "4182", "s",     NULL, 4, 1, 0, 1, 0, 0, NULL, false, 0, 4294967295, 0.000001, 0.00001, false, 0}, // First timer only
    {"NOx Sensor Bank 1",        "0183", "4183", "ppm",   NULL, 2, 1, -200, 0.05, 0, 1, NULL, false, -200, 3012, 1.0, 1.0, false, 0},      // Bank 1 only (bytes 1-2)
    {"Manifold Surface Temp",    "0184", "4184", "°C",    NULL, 1, 0, -40, 1, 0, 0, NULL, false, -40, 215, 1.0, 1.0, false, 0},
    {"NOx Reagent Level",        "0185", "4185", "%",     NULL, 1, 1, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},           // Level only (byte 1)
    {"PM Sensor Output",         "0186", "4186", "mg/m3", NULL, 2, 1, 0, 0.0125, 0, 3, NULL, false, 0, 819, 1.0, 1.0, false, 0},           // PM concentration
    {"Intake MAP Sensor A",      "0187", "4187", "kPa",   NULL, 1, 1, 0, 10, 0, 0, NULL, false, 0, 2550, 1.0, 1.0, false, 0},              // Sensor A only
    {"SCR Inducement Level",     "0188", "4188", "%",     NULL, 1, 1, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},           // Level only
    {"AECD Timer 11",            "0189", "4189", "s",     NULL, 4, 1, 0, 1, 0, 0, NULL, false, 0, 4294967295, 0.000001, 0.00001, false, 0},
    {"AECD Timer 16",            "018A", "418A", "s",     NULL, 4, 1, 0, 1, 0, 0, NULL, false, 0, 4294967295, 0.000001, 0.00001, false, 0},
    {"Aftertreatment Intake",    "018B", "418B", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},       // Intake temp only
    {"O2 Sensor WR Lambda",      "018C", "418C", "λ",     NULL, 2, 1, 0, 0.0000305, 0, 4, NULL, false, 0, 2, 0.0001, 0.01, false, 0},      // Lambda only
    {"Throttle Position G",      "018D", "418D", "%",     NULL, 1, 0, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},
    {"Engine Friction Torque",   "018E", "418E", "%",     NULL, 1, 0, -125, 1, 0, 0, NULL, false, -125, 130, 1.0, 1.0, false, 0},
    {"PM Sensor Bank 1",         "018F", "418F", "mg/m3", NULL, 2, 1, 0, 0.0125, 0, 3, NULL, false, 0, 819, 1.0, 1.0, false, 0},
    {"WWH-OBD Counter",          "0190", "4190", "",      NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 1.0, 1.0, false, 0},              // Counter value
    {"WWH-OBD Data",             "0191", "4191", "",      NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 1.0, 1.0, false, 0},
    {"Fuel System Control",      "0192", "4192", "",      NULL, 2, 0, 0, 1, 0, 0, NULL, false, 0, 65535, 1.0, 1.0, false, 0},              // Raw status
    {"WWH-OBD B-CDMN",           "0193", "4193", "",      NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 255, 1.0, 1.0, false, 0},
    {"NOx Warning Level",        "0194", "4194", "",      NULL, 1, 0, 0, 1, 0, 0, NULL, false, 0, 255, 1.0, 1.0, false, 0},                // Status byte
    {"EGT Bank 1 Sensor 1",      "0198", "4198", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},
    {"EGT Bank 2 Sensor 1",      "0199", "4199", "°C",    NULL, 2, 1, -40, 0.1, 0, 1, NULL, false, -40, 6513.5, 0.1, 0.1, false, 0},
    {"Hybrid Battery SOC",       "019A", "419A", "%",     NULL, 1, 1, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},           // SOC only
    {"DEF Tank Level",           "019B", "419B", "%",     NULL, 1, 1, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},           // Level only
    {"O2 Sensor Extended",       "019C", "419C", "λ",     NULL, 2, 1, 0, 0.0000305, 0, 4, NULL, false, 0, 2, 0.0001, 0.01, false, 0},
    {"Engine Fuel Rate",         "019D", "419D", "L/h",   NULL, 2, 1, 0, 0.05, 0, 2, NULL, false, 0, 3276.75, 0.1, 0.1, false, 0},         // Rate 1 only
    {"Engine Exhaust Flow Rate", "019E", "419E", "kg/h",  NULL, 2, 0, 0, 0.2, 0, 1, NULL, false, 0, 51.2, 1.0, 1.0, false, 0},
    {"Fuel System Diesel %",     "019F", "419F", "%",     NULL, 1, 1, 0, 0.3922, 0, 1, NULL, false, 0, 100, 1.0, 1.0, false, 0},           // Diesel % only
    {"PIDs Supported A1-C0",     "01A0", "41A0", "",      NULL, 4, 0, 0, 0, 0, 0, parse_supported_pids, true, 0, 0, 1.0, 1.0, false, 0},
    {"NOx Sensor Corrected",     "01A1", "41A1", "ppm",   NULL, 2, 1, -200, 0.05, 0, 1, NULL, false, -200, 3012, 1.0, 1.0, false, 0},
    {"Cylinder Fuel Rate",       "01A2", "41A2", "mg/str",NULL, 2, 1, 0, 0.00390625, 0, 3, NULL, false, 0, 255.996, 1.0, 1.0, false, 0},
    {"Evap System Vapor Press",  "01A3", "41A3", "Pa",    NULL, 2, 0, 0, 1, 0, 0, NULL, false, -32767, 32768, 1.0, 1.0, false, 0},         // Signed
    {"Transmission Gear Ratio",  "01A4", "41A4", "",      NULL, 2, 0, 0, 0.001, 0, 3, NULL, false, 0, 65.535, 1.0, 1.0, false, 0},         // Gear ratio
    {"DEF Dosing",               "01A5", "41A5", "g/s",   NULL, 2, 0, 0, 0.005, 0, 3, NULL, false, 0, 327.675, 1.0, 1.0, false, 0},        // Commanded rate
    {"Odometer",                 "01A6", "41A6", "km",    NULL, 4, 0, 0, 0.1, 0, 1, NULL, false, 0, 429496729.5, 0.000001, 0.00001, false, 0},
    {"PIDs Supported C1-E0",     "01C0", "41C0", "",      NULL, 4, 0, 0, 0, 0, 0, parse_supported_pids, true, 0, 0, 1.0, 1.0, false, 0},

    // Manufacturer PIDs (Mode 21/22) are not built in: their data blocks differ
    // between models and ECU software versions. Users define them as custom PIDs
    // (the web UI offers templates from documented sources).
    // Removing entries changes builtin_pid_count - config.c migrates the saved
    // display list (see BUILTIN_PID_COUNT_LEGACY there).

    // ==================== END OF TABLE ====================
};
static const size_t builtin_pid_count = sizeof(pid_table) / sizeof(pid_table[0]);

// User-defined PIDs, appended to the built-in table by obd2_set_custom_pids().
// Their string fields point into config.c's custom_pid_entry_t storage, which
// lives for the whole run, so only the descriptors are copied here.
static pid_info_t custom_pid_table[MAX_CUSTOM_PIDS];
static size_t custom_pid_count = 0;

// Total addressable PIDs: indices [0, builtin_pid_count) are built-in,
// [builtin_pid_count, pid_table_size) are custom
static size_t pid_table_size = sizeof(pid_table) / sizeof(pid_table[0]);

/**
 * @brief Resolve a PID index against the built-in table and the custom PIDs
 *
 * @return NULL when the index is out of range
 */
static pid_info_t* pid_at(size_t index) {
    if (index < builtin_pid_count) {
        return &pid_table[index];
    }
    size_t custom_index = index - builtin_pid_count;
    if (custom_index < custom_pid_count) {
        return &custom_pid_table[custom_index];
    }
    return NULL;
}

esp_err_t obd2_set_custom_pids(const custom_pid_entry_t *entries, size_t count) {
    if (count > MAX_CUSTOM_PIDS) {
        LOG_E(TAG, "❌ Too many custom PIDs: %zu (max: %d)", count, MAX_CUSTOM_PIDS);
        return ESP_ERR_INVALID_ARG;
    }
    if (count > 0 && !entries) {
        return ESP_ERR_INVALID_ARG;
    }

    for (size_t i = 0; i < count; i++) {
        custom_pid_table[i] = entries[i].info;
    }
    custom_pid_count = count;
    pid_table_size = builtin_pid_count + custom_pid_count;

    LOG_I(TAG, "📋 Custom PIDs registered: %zu (table size now %zu)",
          custom_pid_count, pid_table_size);

    return ESP_OK;
}

size_t obd2_get_builtin_pid_count(void) {
    return builtin_pid_count;
}

size_t obd2_migrate_pid_index(size_t index, size_t saved_builtin_count) {
    if (index < saved_builtin_count) {
        // Built-in PID: kept if it is still in the (possibly shorter) table
        return (index < builtin_pid_count) ? index : SIZE_MAX;
    }
    // Custom PID: follows the end of the built-in table
    return index - saved_builtin_count + builtin_pid_count;
}

// Helper function to log hex data
static void log_hex_data(const char* prefix, const uint8_t *data, uint16_t len) {
    #if OBD2_VERBOSE_LOGS > 0
    LOG_I(TAG, "%s (%d bytes):", prefix, len);
    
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
        LOG_I(TAG, "%s|%s|", hex_line, ascii_line);
        
    }
    #endif
}

// STATE-AWARE PARSER: Track ELM327 command and update state
void obd2_track_elm327_command(const char *command) {
    uint32_t current_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS >= 2
    LOG_I(TAG, "📝 TRACKING ELM327 COMMAND");
    LOG_I(TAG, "  Command: '%s'", command ? command : "NULL");
    LOG_I(TAG, "  Timestamp: %lu ms", current_time);
    LOG_I(TAG, "  Commands tracked so far: %d", elm327_state.commands_tracked);
    #endif
    if (!command) {
        LOG_W(TAG, "  ❌ NULL command received");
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
    LOG_I(TAG, "  Normalized command: '%s'", cmd);
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "  📊 PREVIOUS STATE:");
    LOG_I(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Protocol: %d", elm327_state.protocol);
    LOG_I(TAG, "    Initialized: %s", elm327_state.initialized ? "YES" : "NO");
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
        LOG_I(TAG, "  🔄 RESET COMMAND - All settings restored to defaults");
        #endif
    }
    else if (strcmp(cmd, "ATE0") == 0) {
        if (elm327_state.echo_enabled) state_changed = true;
        elm327_state.echo_enabled = false;
        #if OBD2_VERBOSE_LOGS ==2
        LOG_I(TAG, "  📢 Echo disabled");
        #endif
    }
    else if (strcmp(cmd, "ATE1") == 0) {
        if (!elm327_state.echo_enabled) state_changed = true;
        elm327_state.echo_enabled = true;
        #if OBD2_VERBOSE_LOGS > 0
        LOG_I(TAG, "  📢 Echo enabled");
        #endif
    }
    else if (strcmp(cmd, "ATL0") == 0) {
        if (elm327_state.linefeeds_enabled) state_changed = true;
        elm327_state.linefeeds_enabled = false;
        #if OBD2_VERBOSE_LOGS ==2
        LOG_I(TAG, "  📄 Line feeds disabled");
        #endif
    }
    else if (strcmp(cmd, "ATL1") == 0) {
        if (!elm327_state.linefeeds_enabled) state_changed = true;
        elm327_state.linefeeds_enabled = true;
        #if OBD2_VERBOSE_LOGS ==2
        LOG_I(TAG, "  📄 Line feeds enabled");
        #endif
    }
    else if (strcmp(cmd, "ATS0") == 0) {
        if (elm327_state.spaces_enabled) state_changed = true;
        elm327_state.spaces_enabled = false;
        #if OBD2_VERBOSE_LOGS ==2
        LOG_I(TAG, "  ⌨️ Spaces disabled");
        #endif
    }
    else if (strcmp(cmd, "ATS1") == 0) {
        if (!elm327_state.spaces_enabled) state_changed = true;
        elm327_state.spaces_enabled = true;
        #if OBD2_VERBOSE_LOGS ==2
        LOG_I(TAG, "  ⌨️ Spaces enabled");
        #endif
    }
    else if (strcmp(cmd, "ATH0") == 0) {
        if (elm327_state.headers_enabled) state_changed = true;
        elm327_state.headers_enabled = false;
        #if OBD2_VERBOSE_LOGS ==2
        LOG_I(TAG, "  📋 Headers disabled");
        #endif
    }
    else if (strcmp(cmd, "ATH1") == 0) {
        if (!elm327_state.headers_enabled) state_changed = true;
        elm327_state.headers_enabled = true;
        #if OBD2_VERBOSE_LOGS ==2
        LOG_I(TAG, "  📋 Headers enabled");
        #endif
    }
    else if (strncmp(cmd, "ATSP", 4) == 0 && strlen(cmd) >= 5) {
        uint8_t new_protocol = cmd[4] - '0';
        if (new_protocol != elm327_state.protocol) state_changed = true;
        elm327_state.protocol = new_protocol;
        #if OBD2_VERBOSE_LOGS == 2
        LOG_I(TAG, "  🔌 Protocol set to %d", elm327_state.protocol);
        #endif
    }
    else {
        #if OBD2_VERBOSE_LOGS == 2
        LOG_I(TAG, "  📝 Non-configuration command (no state change)");
        #endif
    }
    
    // Update tracking info
    elm327_state.commands_tracked++;
    elm327_state.last_update_time = current_time;
    
    // Log new state if changed
    #if OBD2_VERBOSE_LOGS == 2
    if (state_changed) {
        LOG_I(TAG, "  📊 NEW STATE:");
        LOG_I(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
        LOG_I(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
        LOG_I(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
        LOG_I(TAG, "    Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
        LOG_I(TAG, "    Protocol: %d", elm327_state.protocol);
        LOG_I(TAG, "    Initialized: %s", elm327_state.initialized ? "YES" : "NO");
        LOG_I(TAG, "  ✅ State updated successfully");
    } else {
        LOG_I(TAG, "  ➡️ State unchanged");
    }
    
    LOG_I(TAG, "  📈 Total commands tracked: %d", elm327_state.commands_tracked);
    #endif
}

// Case-insensitive comparison of an extracted response code with a table entry
static bool pid_code_equals(const char *code, const char *expected) {
    if (!code || !expected) {
        return false;
    }
    while (*code && *expected) {
        if (toupper((unsigned char)*code) != toupper((unsigned char)*expected)) {
            return false;
        }
        code++;
        expected++;
    }
    return *code == '\0' && *expected == '\0';
}

static bool is_hex_string(const char *s) {
    if (*s == '\0') {
        return false;
    }
    for (; *s; s++) {
        if (!isxdigit((unsigned char)*s)) {
            return false;
        }
    }
    return true;
}

// "41XX" / "42XX" / "61XX" / "62XX..." - an answer to one of the supported modes.
// Echoed requests (01/02/21/22...) and banners like "SEARCHING..." never match.
static bool looks_like_response(const char *line) {
    return strlen(line) >= 4 && is_hex_string(line) &&
           (line[0] == '4' || line[0] == '6') && (line[1] == '1' || line[1] == '2');
}

// Drops spaces, tabs and the prompt and uppercases the line, in place
static void normalize_line(char *line) {
    char *w = line;
    for (const char *r = line; *r; r++) {
        if (*r == ' ' || *r == '\t' || *r == '>') {
            continue;
        }
        *w++ = (char)toupper((unsigned char)*r);
    }
    *w = '\0';
}

// Removes an 11-bit CAN header (ID + length byte, 5 hex chars) from the start of a line.
// With ATH1 every answer line starts with one, whatever ECU answered (7E8, 7CE,
// 7A8...). With ATH0 only the 7DF/7E0-7EF range is taken as a header (adapters
// that ignore ATH0) - any wider and a data line such as "410C0FA0" would lose
// its first 5 chars.
static void strip_can_header(char *line) {
    if (strlen(line) < 5) {
        return;
    }
    for (int i = 0; i < 5; i++) {
        if (!isxdigit((unsigned char)line[i])) {
            return;
        }
    }
    unsigned int can_id, length;
    if (sscanf(line, "%3X%2X", &can_id, &length) != 2) {
        return;
    }
    if (elm327_state.headers_enabled) {
        if (can_id > 0x7FF) {
            return;
        }
    } else {
        if (!((can_id >= 0x7E0 && can_id <= 0x7EF) || can_id == 0x7DF)) {
            return;
        }
        LOG_W(TAG, "    ⚠️ Headers disabled but found: ID=0x%03X, Length=0x%02X - removing", can_id, length);
    }
    memmove(line, line + 5, strlen(line + 5) + 1);
}

// Turns the raw ELM327 text into one continuous hex answer in g_working_buffer.
//
// Lines that are not part of an answer (echo, "SEARCHING...") are skipped. When
// several ECUs answer a broadcast with single frames, the first answer wins (with
// ATH0 there is no way to tell them apart). ISO-TP multi-frame answers, printed
// by the ELM327 with ATCAF1/ATH0 as
//     03E              <- total length in bytes
//     0:6101FFFFFFFF   <- frame 0: 6 bytes
//     1:FFFFFFFFFFFFFF <- frames 1..F, 0, 1...: 7 bytes each, the last one padded
// are joined in sequence and cut to the declared length.
//
// Returns false when there is no answer or a multi-frame answer is incomplete
// or malformed - a partial block would put values at wrong offsets.
static bool assemble_response(const char *raw_response) {
    strncpy(g_line_buffer, raw_response, sizeof(g_line_buffer) - 1);
    g_line_buffer[sizeof(g_line_buffer) - 1] = '\0';
    g_working_buffer[0] = '\0';

    bool multiframe = false;
    unsigned int declared_len = 0;   // bytes, 0 = no length line
    unsigned int expected_seq = 0;
    int frames = 0;
    size_t assembled = 0;            // hex chars collected from frames
    const char *single = NULL;
    const char *error = NULL;

    char *line = g_line_buffer;
    while (line) {
        char *end = strpbrk(line, "\r\n");
        if (end) {
            *end = '\0';
        }
        normalize_line(line);
        strip_can_header(line);
        size_t len = strlen(line);

        if (len == 3 && is_hex_string(line)) {
            multiframe = true;
            if (declared_len == 0) {
                sscanf(line, "%3X", &declared_len);
            }
        } else if (len >= 2 && line[1] == ':' && isxdigit((unsigned char)line[0])) {
            multiframe = true;
            unsigned int seq = isdigit((unsigned char)line[0]) ? (unsigned int)(line[0] - '0')
                                                               : (unsigned int)(line[0] - 'A' + 10);
            const char *payload = line + 2;
            size_t payload_len = strlen(payload);

            if (error) {
                // Keep the first reason
            } else if (seq != (expected_seq & 0xF)) {
                error = (frames == 0) ? "first frame missing" : "frame out of sequence";
            } else if (payload_len == 0 || (payload_len % 2) != 0 || !is_hex_string(payload)) {
                error = "malformed frame";
            } else if (assembled + payload_len >= sizeof(g_working_buffer)) {
                error = "answer too long";
            } else {
                memcpy(g_working_buffer + assembled, payload, payload_len);
                assembled += payload_len;
                g_working_buffer[assembled] = '\0';
                expected_seq++;
                frames++;
            }
        } else if (!single && looks_like_response(line)) {
            single = line;
        } else if (len > 0) {
            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "    Skipping line: '%s'", line);
            #endif
        }

        line = end ? end + 1 : NULL;
    }

    if (multiframe) {
        if (!error && frames == 0) {
            error = "no frames";
        }
        if (!error && declared_len > 0) {
            if (declared_len > OBD2_MAX_MESSAGE_BYTES) {
                error = "answer too long";
            } else if (assembled < declared_len * 2) {
                error = "fewer bytes than declared";
            } else {
                g_working_buffer[declared_len * 2] = '\0';   // drop padding
            }
        }
        if (!error && declared_len == 0 && assembled > OBD2_MAX_MESSAGE_BYTES * 2) {
            error = "answer too long";
        }
        if (error) {
            LOG_W(TAG, "⚠️ Multi-frame answer rejected: %s (%d frames, %u bytes declared)",
                  error, frames, declared_len);
            g_working_buffer[0] = '\0';
            return false;
        }
        #if OBD2_VERBOSE_LOGS == 2
        LOG_I(TAG, "    Multi-frame answer: %d frames, %zu bytes", frames, strlen(g_working_buffer) / 2);
        #endif
        return true;
    }

    if (single) {
        strcpy(g_working_buffer, single);   // same size as g_line_buffer
        return true;
    }
    return false;
}

// STATE-AWARE PARSER: Parse based on known configuration
static void parse_based_on_state(const char *raw_response, char *pid_code, char *data_part,
                                 size_t pid_size, size_t data_size) {
    uint32_t parse_start_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔄 STARTING STATE-AWARE PARSING");
    LOG_I(TAG, "  Parse start time: %lu ms", parse_start_time);
    LOG_I(TAG, "  Raw response length: %zu", strlen(raw_response));
    #endif
    
    #if OBD2_VERBOSE_LOGS > 0
    LOG_I(TAG, "  📥 Input: '%s'", raw_response);
    #if OBD2_VERBOSE_LOGS ==2
    LOG_I(TAG, "  📊 Current parser state:");
    LOG_I(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Protocol: %d", elm327_state.protocol);
    LOG_I(TAG, "    State initialized: %s", elm327_state.initialized ? "YES" : "NO");
    #endif
    #endif
    // Lines -> one continuous uppercase hex answer (echo, banners, extra ECUs
    // and multi-frame framing removed) in g_working_buffer
    if (!assemble_response(raw_response)) {
        #if OBD2_VERBOSE_LOGS > 0
        LOG_W(TAG, "    ❌ No usable answer in response");
        #endif
        pid_code[0] = '\0';
        data_part[0] = '\0';
        return;
    }

    // Extract PID and data
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "  🔧 PID and data extraction");
    LOG_I(TAG, "    Final normalized response: '%s'", g_working_buffer);
    LOG_I(TAG, "    Response length: %zu", strlen(g_working_buffer));
    #endif
    if (strlen(g_working_buffer) >= 4) {
        #if OBD2_VERBOSE_LOGS == 2
        LOG_I(TAG, "    Checking for OBD2 response pattern (41XX/42XX/61XX/62XX)...");
        LOG_I(TAG, "    First 4 chars: '%c%c%c%c'", 
                 g_working_buffer[0], g_working_buffer[1], g_working_buffer[2], g_working_buffer[3]);
        LOG_I(TAG, "    Is hex digit checks: %d %d %d %d",
                 isxdigit((unsigned char)g_working_buffer[0]),
                 isxdigit((unsigned char)g_working_buffer[1]),
                 isxdigit((unsigned char)g_working_buffer[2]),
                 isxdigit((unsigned char)g_working_buffer[3]));
        #endif
        
        // Check for valid OBD2 response patterns:
        // 41XX = Mode 01 response (standard OBD2)
        // 42XX = Mode 02 response (freeze frame)
        // 61XX = Mode 21 response (manufacturer-specific)
        // 62XX = Mode 22 response (manufacturer-specific enhanced)
        bool valid_pattern = false;
        if (isxdigit((unsigned char)g_working_buffer[2]) && isxdigit((unsigned char)g_working_buffer[3])) {
            if ((g_working_buffer[0] == '4' && (g_working_buffer[1] == '1' || g_working_buffer[1] == '2')) ||
                (g_working_buffer[0] == '6' && (g_working_buffer[1] == '1' || g_working_buffer[1] == '2'))) {
                valid_pattern = true;
            }
        }

        // Mode 22 (UDS ReadDataByIdentifier) echoes a 2-byte DID: "62" + "XXXX".
        // All other supported modes echo a 1-byte PID: "41"/"42"/"61" + "XX".
        size_t code_len = 4;
        if (valid_pattern && g_working_buffer[0] == '6' && g_working_buffer[1] == '2') {
            code_len = 6;
            if (strlen(g_working_buffer) < code_len ||
                !isxdigit((unsigned char)g_working_buffer[4]) ||
                !isxdigit((unsigned char)g_working_buffer[5])) {
                valid_pattern = false;
            }
        }

        if (valid_pattern && pid_size <= code_len) {
            LOG_E(TAG, "    ❌ PID code buffer too small (%zu) for %zu-char code", pid_size, code_len);
            valid_pattern = false;
        }

        if (valid_pattern) {
            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "    ✅ Valid OBD2 response pattern found: %c%c", g_working_buffer[0], g_working_buffer[1]);
            #endif

            // Extract PID code
            memcpy(pid_code, g_working_buffer, code_len);
            pid_code[code_len] = '\0';
            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "    PID code extracted: '%s'", pid_code);
            #endif

            // Extract data part
            if (strlen(g_working_buffer) > code_len && data_size > 0) {
                size_t data_len = strlen(g_working_buffer) - code_len;
                size_t copy_len = (data_len < data_size - 1) ? data_len : data_size - 1;
                strncpy(data_part, g_working_buffer + code_len, copy_len);
                data_part[copy_len] = '\0';
                #if OBD2_VERBOSE_LOGS == 2
                LOG_I(TAG, "    Data part extracted: '%s' (%zu bytes)", data_part, copy_len);
                #endif
            } else {
                LOG_W(TAG, "    No data part available");
                data_part[0] = '\0';
            }
            #if OBD2_VERBOSE_LOGS > 0
            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "    ✅ EXTRACTION SUCCESSFUL");
            #endif
            LOG_I(TAG, "      PID: '%s'", pid_code);
            LOG_I(TAG, "      Data: '%s'", data_part);
            #endif
        } else {
            LOG_E(TAG, "    ❌ NO VALID OBD2 RESPONSE PATTERN FOUND (expected 41XX/42XX/61XX/62XX)");
            LOG_E(TAG, "    Response does not match OBD2 format");
            pid_code[0] = '\0';
            data_part[0] = '\0';
        }
    } else {
        LOG_E(TAG, "    ❌ RESPONSE TOO SHORT");
        LOG_E(TAG, "    Minimum length for OBD2 response is 4 characters");
        pid_code[0] = '\0';
        data_part[0] = '\0';
    }
    
    uint32_t parse_end_time = esp_timer_get_time() / 1000;
    uint32_t parse_duration = parse_end_time - parse_start_time;
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "  📊 PARSING COMPLETE");
    LOG_I(TAG, "    Parse duration: %lu ms", parse_duration);
    LOG_I(TAG, "    Success: %s", (strlen(pid_code) > 0) ? "YES" : "NO");
    #endif
}

esp_err_t obd2_init(obd2_response_cb_t callback) {
    uint32_t init_start_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS > 0
    LOG_I(TAG, "🚀 INITIALIZING OBD2 MODULE");
    LOG_I(TAG, "  Initialization start time: %lu ms", init_start_time);
    LOG_I(TAG, "  Callback function: %p", (void*)callback);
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
    LOG_I(TAG, "  📊 ELM327 state initialized:");
    LOG_I(TAG, "    Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    LOG_I(TAG, "    Headers: %s", elm327_state.headers_enabled ? "OFF" : "OFF");
    LOG_I(TAG, "    Protocol: %d (auto)", elm327_state.protocol);
    
    LOG_I(TAG, "  📋 Available PIDs:");
    for (size_t i = 0; i < pid_table_size; i++) {
        const pid_info_t *entry = pid_at(i);
        if (!entry) continue;
        LOG_I(TAG, "    %zu: %s (%s -> %s) [%s]", i,
                 entry->name,
                 entry->request_pid,
                 entry->response_pid,
                 entry->unit);
    }
    #endif
    
    #if OBD2_VERBOSE_LOGS > 0
    uint32_t init_end_time = esp_timer_get_time() / 1000;
    uint32_t init_duration = init_end_time - init_start_time;
    
    LOG_I(TAG, "✅ OBD2 MODULE INITIALIZATION COMPLETE");
    LOG_I(TAG, "  Initialization duration: %lu ms", init_duration);
    LOG_I(TAG, "  Total PIDs available: %zu", pid_table_size);
    LOG_I(TAG, "  State-aware parser enabled");
    #endif
    return ESP_OK;
}

size_t obd2_get_pid_count(void) {
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "📊 PID count requested: %zu", pid_table_size);
    #endif
    return pid_table_size;
}

pid_info_t* obd2_get_pid_info(size_t index) {
    pid_info_t *entry = pid_at(index);
    if (!entry) {
        LOG_E(TAG, "❌ Invalid PID index: %zu (max: %zu)",
                 index, pid_table_size - 1);
        return NULL;
    }

    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "📋 Getting PID info %zu: %s", index, entry->name);
    #endif

    return entry;
}

// =============================================================================
// REQUEST SCHEDULER - one ELM327 command in flight
// =============================================================================
//
// A PID request is up to three commands: "ATSH<header>" (only when the CAN
// header must change), "ATCRA<id>" / "ATCRA" (only when the receive filter must
// change - ECUs outside 7E0-7E7) and then the PID itself. The next command goes out only
// after the previous one got its reply or timed out. A request made while
// another is in progress is kept as the next one; newer requests replace it,
// because a live display only cares about the latest PID.
//
// Requests come from obd2_task and display_task (swipe); completions come from
// the NimBLE host (reply) and the timer service task (timeout). State changes
// are made under req_mux; commands are sent outside of it.

typedef enum {
    REQ_IDLE,
    REQ_WAIT_HEADER_OK,   // "ATSH..." sent, waiting for "OK"
    REQ_WAIT_FILTER_OK,   // "ATCRA..." sent, waiting for "OK"
    REQ_WAIT_PID,         // PID request sent, waiting for data
} req_state_t;

static portMUX_TYPE req_mux = portMUX_INITIALIZER_UNLOCKED;
static req_state_t req_state = REQ_IDLE;
static size_t req_index = SIZE_MAX;     // PID of the request in progress
static size_t req_next = SIZE_MAX;      // PID to request once idle (SIZE_MAX = none)
static char req_header[sizeof(current_active_header)];  // Header the request needs
static char req_filter[OBD2_RX_FILTER_LEN];             // Receive filter the request needs

bool obd2_rx_filter_for_header(const char *header, char *out) {
    if (!header || strlen(header) != 3 || !is_hex_string(header)) {
        return false;
    }
    unsigned int id = (unsigned int)strtoul(header, NULL, 16);
    if (id > 0x7F7) {
        return false;   // header + 8 would not be an 11-bit ID
    }
    if (out) {
        if (id == 0x7DF || (id >= 0x7E0 && id <= 0x7E7)) {
            out[0] = '\0';
        } else {
            snprintf(out, OBD2_RX_FILTER_LEN, "%03X", id + 8);
        }
    }
    return true;
}

// Writes the receive filter command for `filter` ("" = back to the default)
static void format_filter_command(char *cmd, size_t size, const char *filter) {
    snprintf(cmd, size, "ATCRA%s", filter);
}

// Sends a command for the request in progress; on failure the scheduler goes
// back to idle and drops the queued request (the poll loop asks again)
static esp_err_t send_request_command(const char *cmd) {
    esp_err_t ret = elm327_send_command(cmd, strlen(cmd));
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to send \"%s\": %s", cmd, esp_err_to_name(ret));
        portENTER_CRITICAL(&req_mux);
        req_state = REQ_IDLE;
        req_index = SIZE_MAX;
        req_next = SIZE_MAX;
        portEXIT_CRITICAL(&req_mux);
    }
    return ret;
}

esp_err_t obd2_request_pid(size_t index) {
    pid_info_t *pid_info = pid_at(index);
    if (!pid_info) {
        LOG_E(TAG, "❌ Invalid PID index: %zu", index);
        return ESP_ERR_INVALID_ARG;
    }

    const char *header = get_effective_header(pid_info);
    char filter[OBD2_RX_FILTER_LEN];
    if (!obd2_rx_filter_for_header(header, filter)) {
        LOG_E(TAG, "❌ Invalid header for %s: %s", pid_info->name, header);
        return ESP_ERR_INVALID_ARG;
    }

    if (!elm327_is_connected()) {
        return ESP_ERR_INVALID_STATE;
    }

    bool header_change;
    bool filter_change;
    portENTER_CRITICAL(&req_mux);
    if (req_state != REQ_IDLE) {
        req_next = index;
        portEXIT_CRITICAL(&req_mux);
        #if OBD2_VERBOSE_LOGS > 0
        LOG_I(TAG, "⏳ %s queued - previous request still in progress", pid_info->name);
        #endif
        return ESP_OK;
    }
    req_index = index;
    strcpy(req_header, header);
    strcpy(req_filter, filter);
    header_change = strcmp(current_active_header, header) != 0;
    filter_change = strcmp(current_rx_filter, filter) != 0;
    if (header_change) {
        req_state = REQ_WAIT_HEADER_OK;
    } else if (filter_change) {
        req_state = REQ_WAIT_FILTER_OK;
    } else {
        req_state = REQ_WAIT_PID;
    }
    portEXIT_CRITICAL(&req_mux);

    char cmd[24];
    if (header_change) {
        #if OBD2_VERBOSE_LOGS > 0
        LOG_I(TAG, "📡 Header change %s -> %s before %s",
              current_active_header[0] ? current_active_header : "?", header, pid_info->request_pid);
        #endif
        snprintf(cmd, sizeof(cmd), "ATSH%s", header);
    } else if (filter_change) {
        format_filter_command(cmd, sizeof(cmd), filter);
    } else {
        snprintf(cmd, sizeof(cmd), "%s", pid_info->request_pid);
    }
    return send_request_command(cmd);
}

// Ends the request in progress and starts the queued one, if any
static void finish_request(void) {
    size_t next;
    portENTER_CRITICAL(&req_mux);
    next = req_next;
    req_next = SIZE_MAX;
    req_state = REQ_IDLE;
    req_index = SIZE_MAX;
    portEXIT_CRITICAL(&req_mux);

    if (next != SIZE_MAX) {
        obd2_request_pid(next);
    }
}

// The ATSH in flight failed: the adapter's header is now unknown, so the next
// request re-sends ATSH whatever header it needs
static void header_change_failed(const char *reason) {
    portENTER_CRITICAL(&req_mux);
    current_active_header[0] = '\0';
    portEXIT_CRITICAL(&req_mux);

    LOG_E(TAG, "❌ Header change to %s failed: %s", req_header, reason);
    if (response_callback) {
        response_callback(SIZE_MAX, "Error", reason);
    }
}

// The ATCRA in flight failed: the adapter's receive filter is now unknown, so
// the next request re-sends ATCRA whatever filter it needs
static void filter_change_failed(const char *reason) {
    portENTER_CRITICAL(&req_mux);
    strcpy(current_rx_filter, RX_FILTER_UNKNOWN);
    portEXIT_CRITICAL(&req_mux);

    LOG_E(TAG, "❌ Receive filter change to %s failed: %s",
          req_filter[0] ? req_filter : "default", reason);
    if (response_callback) {
        response_callback(SIZE_MAX, "Error", reason);
    }
}

// Sends the PID of the request in progress, or ends the request when the PID
// is gone (custom PIDs replaced while the setup commands were in flight)
static void send_request_pid(size_t index) {
    pid_info_t *pid_info = pid_at(index);
    portENTER_CRITICAL(&req_mux);
    req_state = REQ_WAIT_PID;
    portEXIT_CRITICAL(&req_mux);

    if (!pid_info) {
        finish_request();
        return;
    }
    send_request_command(pid_info->request_pid);
}

void obd2_on_command_complete(const char *response) {
    if (!response) {
        response = "";
    }

    req_state_t state;
    size_t index;
    portENTER_CRITICAL(&req_mux);
    state = req_state;
    index = req_index;
    portEXIT_CRITICAL(&req_mux);

    switch (state) {
        case REQ_WAIT_HEADER_OK: {
            if (!strstr(response, "OK")) {
                header_change_failed(response[0] ? response : "no reply");
                finish_request();
                return;
            }

            bool filter_change;
            portENTER_CRITICAL(&req_mux);
            strcpy(current_active_header, req_header);
            filter_change = strcmp(current_rx_filter, req_filter) != 0;
            if (filter_change) {
                req_state = REQ_WAIT_FILTER_OK;
            }
            portEXIT_CRITICAL(&req_mux);

            if (filter_change) {
                char cmd[24];
                format_filter_command(cmd, sizeof(cmd), req_filter);
                send_request_command(cmd);
            } else {
                send_request_pid(index);
            }
            return;
        }

        case REQ_WAIT_FILTER_OK:
            if (!strstr(response, "OK")) {
                filter_change_failed(response[0] ? response : "no reply");
                finish_request();
                return;
            }
            portENTER_CRITICAL(&req_mux);
            strcpy(current_rx_filter, req_filter);
            portEXIT_CRITICAL(&req_mux);
            send_request_pid(index);
            return;

        case REQ_WAIT_PID:
            obd2_parse_response((const uint8_t *)response, (uint16_t)strlen(response));
            finish_request();
            return;

        case REQ_IDLE:
        default:
            // A late reply to a command that already timed out: still worth
            // showing if it carries PID data
            obd2_parse_response((const uint8_t *)response, (uint16_t)strlen(response));
            return;
    }
}

void obd2_on_command_timeout(void) {
    req_state_t state;
    portENTER_CRITICAL(&req_mux);
    state = req_state;
    portEXIT_CRITICAL(&req_mux);

    if (state == REQ_IDLE) {
        return;
    }
    if (state == REQ_WAIT_HEADER_OK) {
        header_change_failed("TIMEOUT");
    } else if (state == REQ_WAIT_FILTER_OK) {
        filter_change_failed("TIMEOUT");
    } else {
        LOG_W(TAG, "⏰ PID request timed out");
    }
    finish_request();
}

void obd2_on_link_reset(void) {
    portENTER_CRITICAL(&req_mux);
    req_state = REQ_IDLE;
    req_index = SIZE_MAX;
    req_next = SIZE_MAX;
    portEXIT_CRITICAL(&req_mux);

    obd2_init_header_state();
}

void obd2_parse_response(const uint8_t *data, uint16_t len) {
    uint32_t parse_start_time = esp_timer_get_time() / 1000;
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "=== OBD2 RESPONSE PARSER START ===");
    LOG_I(TAG, "📥 Parse request time: %lu ms", parse_start_time);
    LOG_I(TAG, "📦 Response data length: %d bytes", len);
    #endif
    
    parse_stats.total_responses++;
    parse_stats.last_response_time = parse_start_time;
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "📊 Parser statistics:");
    LOG_I(TAG, "  Total responses: %d", parse_stats.total_responses);
    LOG_I(TAG, "  Successful parses: %d", parse_stats.successful_parses);
    LOG_I(TAG, "  Failed parses: %d", parse_stats.failed_parses);
    LOG_I(TAG, "  Unknown PIDs: %d", parse_stats.unknown_pids);
    LOG_I(TAG, "  Error responses: %d", parse_stats.error_responses);
    
    if (parse_stats.total_responses > 1) {
        float success_rate = (100.0 * parse_stats.successful_parses) / parse_stats.total_responses;
        LOG_I(TAG, "  Overall success rate: %.1f%%", success_rate);
    }
    #endif
    // Log raw data
    log_hex_data("📥 RAW RESPONSE DATA", data, len);
    
    // Use static buffer to avoid stack allocation
    static char response[512];
    if (len >= sizeof(response)) {
        #if OBD2_VERBOSE_LOGS > 0
        LOG_W(TAG, "⚠️ Response too large, truncating from %d to %zu bytes", len, sizeof(response) - 1);
        #endif
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "📋 Response as string: '%s'", response);
    LOG_I(TAG, "🔧 Current ELM327 parser state:");
    LOG_I(TAG, "  Echo: %s", elm327_state.echo_enabled ? "ON" : "OFF");
    LOG_I(TAG, "  Line feeds: %s", elm327_state.linefeeds_enabled ? "ON" : "OFF");
    LOG_I(TAG, "  Spaces: %s", elm327_state.spaces_enabled ? "ON" : "OFF");
    LOG_I(TAG, "  Headers: %s", elm327_state.headers_enabled ? "ON" : "OFF");
    LOG_I(TAG, "  Protocol: %d", elm327_state.protocol);
    LOG_I(TAG, "  State initialized: %s", elm327_state.initialized ? "YES" : "NO");
    #endif
    // Pre-check for error responses
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔍 Checking for error responses...");
    #endif
    if (strstr(response, "NO DATA") || strstr(response, "ERROR") || 
        strstr(response, "UNABLE TO CONNECT") || strstr(response, "BUS INIT") ||
        strstr(response, "CAN ERROR") || strstr(response, "?")) {
        
        parse_stats.error_responses++;
        #if OBD2_VERBOSE_LOGS == 2
        LOG_W(TAG, "❌ ERROR RESPONSE DETECTED");
        LOG_W(TAG, "  Error type: %s", response);
        LOG_W(TAG, "  Total error responses: %d", parse_stats.error_responses);
        #endif
        
        strncpy(parse_stats.last_failed_response, response, sizeof(parse_stats.last_failed_response) - 1);
        parse_stats.last_failed_response[sizeof(parse_stats.last_failed_response) - 1] = '\0';
        
        if (response_callback) {
            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "📤 Forwarding error to callback");
            #endif
            response_callback(SIZE_MAX, "Error", response);
        }
        return;
    }
    
    // Pre-check for ELM327 info responses
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔍 Checking for ELM327 info responses...");
    #endif
    if (strstr(response, "ELM327") || strstr(response, "ELM 327") ||
        (strstr(response, "OK") && strlen(response) < 10) || 
        strlen(response) == 0) {
        #if OBD2_VERBOSE_LOGS == 2
        LOG_I(TAG, "📋 ELM327 info response detected - ignoring");
        LOG_I(TAG, "  Response: '%s'", response);
        #endif
        return;
    }

    // Parse using known state - use static globals to avoid stack allocation
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔄 Starting state-aware parsing...");
    #endif
    memset(g_pid_code, 0, sizeof(g_pid_code));
    memset(g_data_part, 0, sizeof(g_data_part));
    
    parse_based_on_state(response, g_pid_code, g_data_part, sizeof(g_pid_code), sizeof(g_data_part));
    
    if (strlen(g_pid_code) == 0) {
        parse_stats.failed_parses++;
        #if OBD2_VERBOSE_LOGS == 2
        LOG_W(TAG, "❌ PARSING FAILED");
        LOG_W(TAG, "  Could not extract PID from response");
        LOG_W(TAG, "  Total failed parses: %d", parse_stats.failed_parses);
        #endif
        
        strncpy(parse_stats.last_failed_response, response, sizeof(parse_stats.last_failed_response) - 1);
        parse_stats.last_failed_response[sizeof(parse_stats.last_failed_response) - 1] = '\0';
        
        if (response_callback) {
            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "📤 Forwarding parse error to callback");
            #endif
            response_callback(SIZE_MAX, "Parse Error", response);
        }
        clear_obd2_static_buffers();
        return;
    }
    #if OBD2_VERBOSE_LOGS > 0
    LOG_I(TAG, "✅ PARSING SUCCESSFUL");
    LOG_I(TAG, "  Extracted PID: '%s'", g_pid_code);
    LOG_I(TAG, "  Extracted data: '%s'", g_data_part);
    #endif
    // Match against known PIDs. Work on copies: the callback may clear the
    // parser buffers, and every matching entry gets its own callback.
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔍 Searching for matching PID...");
    #endif
    snprintf(g_match_code, sizeof(g_match_code), "%s", g_pid_code);
    snprintf(g_match_data, sizeof(g_match_data), "%s", g_data_part);

    bool found = false;
    for (size_t i = 0; i < pid_table_size; i++) {
        const pid_info_t *entry = pid_at(i);
        if (!entry) continue;
        #if OBD2_VERBOSE_LOGS == 2
        LOG_D(TAG, "  Checking PID %zu: %s vs %s", i, g_match_code, entry->response_pid);
        #endif
        // Case-insensitive: the response is uppercased, custom PIDs may be entered in lowercase
        if (pid_code_equals(g_match_code, entry->response_pid)) {
            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "✅ PID MATCH FOUND");
            LOG_I(TAG, "  Index: %zu", i);
            LOG_I(TAG, "  Name: %s", entry->name);
            LOG_I(TAG, "  Expected PID: %s", entry->response_pid);
            LOG_I(TAG, "  Unit: %s", entry->unit);
            #endif

            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "🔧 Calling parsing function...");
            #endif
            char parsed_value[64];
            snprintf(parsed_value, sizeof(parsed_value), "ERR");
            if (entry->parse_fn == parse_supported_pids) {
                // The bitmap parser only gets the data bytes; hand it the range
                // taken from the response code itself ("41A0" -> PIDs A1-C0)
                unsigned int range_start = 0;
                current_support_base_pid =
                    (sscanf(g_match_code + 2, "%2x", &range_start) == 1 && (range_start % 0x20) == 0)
                        ? (uint8_t)(range_start + 1) : 0;
            }
            if (entry->parse_fn) {
                entry->parse_fn(g_match_data, parsed_value, sizeof(parsed_value));
            }
            else{
                transform_pid_value(g_match_data, entry->data_bytes,
                                    entry->start_byte, entry->is_signed,
                                    entry->bit_mask, entry->pre_offset,
                                    entry->scale, entry->post_offset,
                                    entry->decimal_places,
                                    parsed_value, sizeof(parsed_value));
            }

            char final_value[128];
            snprintf(final_value, sizeof(final_value), "%s", parsed_value);
            
            #if OBD2_VERBOSE_LOGS > 0
            LOG_I(TAG, "✅ VALUE PARSING COMPLETE");
            LOG_I(TAG, "  Parsed value: %s", parsed_value);
            LOG_I(TAG, "  Final value: %s", final_value);
            #endif
            
            if (response_callback) {
                #if OBD2_VERBOSE_LOGS == 2
                LOG_I(TAG, "📤 Forwarding result to callback");
                #endif
                response_callback(i, entry->name, final_value);
            }
            
            found = true;
        }
    }
    
    if (found) {
        // Statistics count answers, not the entries fed from one answer
        strncpy(parse_stats.last_successful_pid, g_match_code, sizeof(parse_stats.last_successful_pid) - 1);
        parse_stats.last_successful_pid[sizeof(parse_stats.last_successful_pid) - 1] = '\0';
        parse_stats.successful_parses++;
    } else {
        parse_stats.unknown_pids++;
        #if OBD2_VERBOSE_LOGS == 2
        LOG_W(TAG, "❌ UNKNOWN PID");
        LOG_W(TAG, "  PID: %s", g_match_code);
        LOG_W(TAG, "  Data: %s", g_match_data);
        LOG_W(TAG, "  Total unknown PIDs: %d", parse_stats.unknown_pids);
        #endif
        
        if (response_callback) {
            // Ensure safe formatting - truncate data_part if needed
            char safe_data[240];  // Leave room for pid_code + ": " + null terminator
            size_t data_len = strlen(g_match_data);
            if (data_len >= sizeof(safe_data)) {
                strncpy(safe_data, g_match_data, sizeof(safe_data) - 1);
                safe_data[sizeof(safe_data) - 1] = '\0';
                #if OBD2_VERBOSE_LOGS == 2
                LOG_W(TAG, "  Data truncated for display (original: %zu chars)", data_len);
                #endif
            } else {
                strcpy(safe_data, g_match_data);
            }
            
            char unknown_msg[256];  // Increased buffer size
            snprintf(unknown_msg, sizeof(unknown_msg), "%s: %s", g_match_code, safe_data);
            #if OBD2_VERBOSE_LOGS == 2
            LOG_I(TAG, "📤 Forwarding unknown PID to callback: %s", unknown_msg);
            #endif
            response_callback(SIZE_MAX, "Unknown PID", unknown_msg);
        }
    }

    // The parser owns its buffers: clear them once all callbacks have run
    clear_obd2_static_buffers();
    memset(g_match_code, 0, sizeof(g_match_code));
    memset(g_match_data, 0, sizeof(g_match_data));
    
    uint32_t parse_end_time = esp_timer_get_time() / 1000;
    uint32_t parse_duration = parse_end_time - parse_start_time;
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "📊 FINAL PARSING STATISTICS:");
    LOG_I(TAG, "  Parse duration: %lu ms", parse_duration);
    LOG_I(TAG, "  Result: %s", found ? "SUCCESS" : "UNKNOWN PID");
    LOG_I(TAG, "  Total responses processed: %d", parse_stats.total_responses);
    LOG_I(TAG, "  Overall success rate: %.1f%%", 
             (parse_stats.total_responses > 0) ? 
             (100.0 * parse_stats.successful_parses / parse_stats.total_responses) : 0.0);
    
    LOG_I(TAG, "=== OBD2 RESPONSE PARSER END ===");
    #endif
}

void clear_obd2_static_buffers(void) {
    // These are the static buffers from obd2.c that accumulate data:
    // extern char g_working_buffer[512];
    // extern char g_pid_code[8]; 
    // extern char g_data_part[256];
    
    // If you can't access them as extern, add this function inside obd2.c:
    memset(g_line_buffer, 0, sizeof(g_line_buffer));
    memset(g_working_buffer, 0, sizeof(g_working_buffer));
    memset(g_pid_code, 0, sizeof(g_pid_code));
    memset(g_data_part, 0, sizeof(g_data_part));
    #if OBD2_VERBOSE_LOGS == 2
    LOG_D(TAG, "🧹 Cleared OBD2 static buffers");
    #endif
}

static void transform_set_error(char *output, size_t output_size) {
    if (output && output_size > 0) {
        snprintf(output, output_size, "ERR");
    }
}

// Decodes one field of a PID answer:
//   1. raw = data_bytes big-endian bytes from start_byte, unsigned (hex digits only)
//   2. bit_mask != 0: bits above data_bytes * 8 are dropped (nothing left -> error);
//      raw = (raw & bit_mask) >> (trailing zero bits of bit_mask);
//      field width = bit length of the shifted mask (its top bit is the sign bit),
//      without a mask the width is data_bytes * 8
//   3. is_signed: two's complement in the field width
//   4. (value + pre_offset) * scale + post_offset, in double; "-0" printed as "0"
// The mask is not checked for gaps here (config/API require a contiguous one);
// a mask with gaps is applied as is, without compacting the bits. Every error
// path writes "ERR" to output.
esp_err_t transform_pid_value(const char *hex_data,
                              uint8_t data_bytes,
                              uint8_t start_byte,
                              bool is_signed,
                              uint32_t bit_mask,
                              float pre_offset,
                              float scale,
                              float post_offset,
                              uint8_t decimal_places,
                              char *output,
                              size_t output_size) {
    if (!hex_data || !output || output_size == 0) {
        transform_set_error(output, output_size);
        return ESP_ERR_INVALID_ARG;
    }
    if (data_bytes < 1 || data_bytes > 4) {
        transform_set_error(output, output_size);
        return ESP_ERR_INVALID_ARG;
    }

    // Verify we have enough data (each byte = 2 hex characters)
    size_t available_len = strlen(hex_data);
    size_t required_offset = (size_t)start_byte * 2;
    size_t required_len = required_offset + ((size_t)data_bytes * 2);
    if (available_len < required_len) {
        transform_set_error(output, output_size);
        return ESP_ERR_INVALID_SIZE;
    }

    const char *data_ptr = hex_data + required_offset;
    uint32_t raw = 0;
    for (uint8_t i = 0; i < data_bytes; i++) {
        const char *byte_ptr = data_ptr + (i * 2);
        unsigned int byte_value = 0;
        // sscanf alone would accept "-1", " F" or a single digit before a non-hex char
        if (!isxdigit((unsigned char)byte_ptr[0]) || !isxdigit((unsigned char)byte_ptr[1]) ||
            sscanf(byte_ptr, "%2x", &byte_value) != 1) {
            transform_set_error(output, output_size);
            return ESP_ERR_INVALID_ARG;
        }
        raw = (raw << 8) | (byte_value & 0xFFu);
    }

    unsigned int width = (unsigned int)data_bytes * 8u;
    if (bit_mask != 0) {
        // Mask bits above the read field select nothing; a mask left empty is an error
        if (data_bytes < 4) {
            bit_mask &= ((uint32_t)1u << width) - 1u;
        }
        if (bit_mask == 0) {
            transform_set_error(output, output_size);
            return ESP_ERR_INVALID_ARG;
        }

        unsigned int shift = 0;
        while (((bit_mask >> shift) & 1u) == 0) {
            shift++;
        }
        raw = (raw & bit_mask) >> shift;

        uint32_t field_mask = bit_mask >> shift;
        width = 0;
        while (width < 32 && (field_mask >> width) != 0) {
            width++;
        }
    }

    // double: int32/uint32 values above 2^24 stay exact
    double value;
    if (is_signed) {
        if (width >= 32) {
            value = (double)(int32_t)raw;
        } else {
            // Width 1-31: flip the sign bit and subtract it; no shift by 32, no overflow
            uint32_t sign_bit = (uint32_t)1u << (width - 1);
            value = (double)((int32_t)(raw ^ sign_bit) - (int32_t)sign_bit);
        }
    } else {
        value = (double)raw;
    }

    // Universal formula: (raw + pre_offset) * scale + post_offset
    double result = (value + (double)pre_offset) * (double)scale + (double)post_offset;

    // Format based on decimal_places
    char format_str[16];
    snprintf(format_str, sizeof(format_str), "%%.%df", decimal_places);
    snprintf(output, output_size, format_str, result);

    // A small negative value rounded to zero prints as "-0" / "-0.0": drop the sign
    if (output[0] == '-') {
        const char *c = output + 1;
        while (*c == '0' || *c == '.') {
            c++;
        }
        if (*c == '\0') {
            memmove(output, output + 1, strlen(output));
        }
    }

    return ESP_OK;
}

// Marks the Mode 01 PIDs set in a "PIDs supported" bitmap (MSB = base_pid).
// Returns the number of table entries newly marked as supported.
static int mark_supported_pids(uint8_t base_pid, uint32_t bitmap) {
    int marked_count = 0;

    for (int bit = 0; bit < 32; bit++) {
        if (!(bitmap & (1UL << (31 - bit)))) {
            continue;
        }

        int pid_num = base_pid + bit;
        if (pid_num > 0xFF) {
            break;  // Mode 01 PIDs are one byte; the E1-FF range ends at FF
        }
        char pid_request[8];
        char pid_response[8];
        snprintf(pid_request, sizeof(pid_request), "01%02X", pid_num);
        snprintf(pid_response, sizeof(pid_response), "41%02X", pid_num);

        for (size_t i = 0; i < pid_table_size; i++) {
            pid_info_t *entry = pid_at(i);
            if (!entry) continue;
            if (strcmp(entry->request_pid, pid_request) == 0 ||
                strcmp(entry->response_pid, pid_response) == 0) {
                if (!entry->is_supported) {  // Only log new discoveries
                    entry->is_supported = true;
                    marked_count++;
                    #if OBD2_VERBOSE_LOGS > 0
                    LOG_I(TAG, "✅ PID %02X (%s) marked as SUPPORTED", pid_num, entry->name);
                    #endif
                }
                break;
            }
        }
    }

    return marked_count;
}

esp_err_t obd2_process_support_response(const char *request_pid, const char *response) {
    if (!request_pid || !response) {
        return ESP_ERR_INVALID_ARG;
    }

    // Only "01" + a range start (00, 20, 40, ...) is a "PIDs supported" request
    unsigned int range_start;
    if (strlen(request_pid) != 4 || request_pid[0] != '0' || request_pid[1] != '1' ||
        !isxdigit((unsigned char)request_pid[2]) || !isxdigit((unsigned char)request_pid[3]) ||
        sscanf(request_pid + 2, "%2x", &range_start) != 1 || (range_start % 0x20) != 0) {
        return ESP_ERR_INVALID_ARG;
    }

    // Uppercase and drop whitespace / prompt so the expected code can be located.
    // Searching (instead of requiring it at the start) skips the "SEARCHING..."
    // banner the adapter prints before the first answer after ATSP0.
    char compact[256];
    size_t n = 0;
    for (const char *p = response; *p && n < sizeof(compact) - 1; p++) {
        if (*p == ' ' || *p == '\r' || *p == '\n' || *p == '\t' || *p == '>') {
            continue;
        }
        compact[n++] = (char)toupper((unsigned char)*p);
    }
    compact[n] = '\0';

    char expected[12];  // range_start <= 0xE0, but sized for any unsigned value
    snprintf(expected, sizeof(expected), "41%02X", range_start);
    const char *code = strstr(compact, expected);
    if (!code) {
        // NO DATA, UNABLE TO CONNECT, etc. - the ECU did not answer this range
        #if OBD2_VERBOSE_LOGS > 0
        LOG_W(TAG, "⚠️ No %s in support response for %s: '%s'", expected, request_pid, compact);
        #endif
        return ESP_ERR_NOT_FOUND;
    }

    unsigned int a, b, c, d;
    if (sscanf(code + 4, "%2x%2x%2x%2x", &a, &b, &c, &d) != 4) {
        return ESP_ERR_INVALID_SIZE;
    }

    uint32_t bitmap = ((uint32_t)a << 24) | ((uint32_t)b << 16) | ((uint32_t)c << 8) | (uint32_t)d;
    int marked = mark_supported_pids((uint8_t)(range_start + 1), bitmap);
    (void)marked;

    #if OBD2_VERBOSE_LOGS > 0
    LOG_I(TAG, "📈 Support bitmap %s: %08lX, %d PIDs newly marked",
          request_pid, (unsigned long)bitmap, marked);
    #endif
    return ESP_OK;
}

static void parse_supported_pids(const char *value, char *output, size_t output_size) {
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔍 PARSING PID SUPPORT BITMAP");
    LOG_I(TAG, "  Input value: '%s'", value ? value : "NULL");
    #endif
    
    if (!value || strlen(value) < 8) {
        #if OBD2_VERBOSE_LOGS == 2
        LOG_W(TAG, "❌ Invalid PID support data");
        #endif
        snprintf(output, output_size, "Invalid data");
        return;
    }
    
    // Parse 4-byte bitmap
    unsigned int a, b, c, d;
    if (sscanf(value, "%2x%2x%2x%2x", &a, &b, &c, &d) != 4) {
        #if OBD2_VERBOSE_LOGS == 2
        LOG_W(TAG, "❌ Failed to parse PID support bitmap");
        #endif
        snprintf(output, output_size, "Parse error");
        return;
    }
    
    // Combine into 32-bit bitmap
    uint32_t bitmap = (a << 24) | (b << 16) | (c << 8) | d;
    int total_count = __builtin_popcount(bitmap);
    #if OBD2_VERBOSE_LOGS == 2
    LOG_I(TAG, "📊 PID Support bitmap: %08lX (%d PIDs supported)", 
             (unsigned long)bitmap, total_count);
    #endif   
    
    // First PID of the range, set by obd2_parse_response() from the matched
    // response code (4100 -> 0x01, 4180 -> 0x81, ...); 0 = unknown range
    uint8_t base_pid = current_support_base_pid;
    current_support_base_pid = 0;

    // Mark individual PIDs as supported
    if (base_pid > 0) {
        int marked_count = mark_supported_pids(base_pid, bitmap);
        (void)marked_count;
        #if OBD2_VERBOSE_LOGS > 0
        LOG_I(TAG, "📈 PID Discovery Summary:");
        LOG_I(TAG, "   Range: %02X-%02X", base_pid, base_pid + 0x1F);
        LOG_I(TAG, "   Total bits set: %d", total_count);
        LOG_I(TAG, "   PIDs marked in table: %d", marked_count);
        #endif
    } else {
        #if OBD2_VERBOSE_LOGS > 0
        LOG_W(TAG, "⚠️ Could not determine PID range for bitmap");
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
    const pid_info_t *entry = pid_at(index);
    if (!entry) {
        LOG_E(TAG, "❌ Invalid PID index for response: %zu (max: %zu)",
                 index, pid_table_size - 1);
        return NULL;
    }
    return entry->response_pid;
}

bool obd2_is_pid_supported(size_t index) {
    const pid_info_t *entry = pid_at(index);
    if (!entry) {
        LOG_E(TAG, "❌ Invalid PID index for support check: %zu (max: %zu)",
                 index, pid_table_size - 1);
        return false;
    }
    return entry->is_supported;
}

bool obd2_is_pid_custom(size_t index) {
    if (index >= pid_table_size) {
        LOG_E(TAG, "❌ Invalid PID index for custom check: %zu (max: %zu)",
                 index, pid_table_size - 1);
        return false;
    }

    // User-defined PIDs live past the built-in table. The old heuristic
    // (has a header, or does not start with "01") misreported every
    // manufacturer-specific Mode 21/22 entry in the built-in table as custom.
    return index >= builtin_pid_count;
}

size_t obd2_find_pid_by_request(const char* request_pid) {
    if (!request_pid) {
        LOG_E(TAG, "❌ Request PID is NULL");
        return SIZE_MAX;
    }

    for (size_t i = 0; i < pid_table_size; i++) {
        const pid_info_t *entry = pid_at(i);
        if (entry && strcmp(entry->request_pid, request_pid) == 0) {
            return i;
        }
    }

    LOG_W(TAG, "⚠️ PID not found by request: %s", request_pid);
    return SIZE_MAX;
}

size_t obd2_get_supported_pid_count(void) {
    size_t supported_count = 0;
    for (size_t i = 0; i < pid_table_size; i++) {
        const pid_info_t *entry = pid_at(i);
        if (entry && entry->is_supported) {
            supported_count++;
        }
    }
    return supported_count;
}

esp_err_t obd2_clear_pid_support(void) {
    LOG_I(TAG, "🧹 Clearing all PID support flags");
    size_t cleared_count = 0;

    for (size_t i = 0; i < pid_table_size; i++) {
        pid_info_t *entry = pid_at(i);
        if (entry && entry->is_supported) {
            entry->is_supported = false;
            cleared_count++;
        }
    }

    LOG_I(TAG, "✅ Cleared %zu PID support flags", cleared_count);
    return ESP_OK;
}


static void parse_oxygen_sensors_present_2bank(const char *value, char *output, size_t output_size) {
    unsigned int sensors;
    if (sscanf(value, "%2x", &sensors) == 1) {
        // PID 0113: Oxygen sensors present (2 bank)
        // Bit pattern: 
        // Bit 0: Bank 1, Sensor 1
        // Bit 1: Bank 1, Sensor 2  
        // Bit 2: Bank 1, Sensor 3
        // Bit 3: Bank 1, Sensor 4
        // Bit 4: Bank 2, Sensor 1
        // Bit 5: Bank 2, Sensor 2
        // Bit 6: Bank 2, Sensor 3
        // Bit 7: Bank 2, Sensor 4
        
        int bank1_count = 0;
        int bank2_count = 0;
        
        // Count sensors in Bank 1 (bits 0-3)
        for (int i = 0; i < 4; i++) {
            if (sensors & (1 << i)) bank1_count++;
        }
        
        // Count sensors in Bank 2 (bits 4-7) 
        for (int i = 4; i < 8; i++) {
            if (sensors & (1 << i)) bank2_count++;
        }
        
        // Format output showing which specific sensors are present
        char bank1_sensors[16] = "";
        char bank2_sensors[16] = "";
        
        // Build Bank 1 sensor list
        bool first1 = true;
        for (int i = 0; i < 4; i++) {
            if (sensors & (1 << i)) {
                if (!first1) strcat(bank1_sensors, ",");
                char sensor_num[4];
                sprintf(sensor_num, "%d", i + 1);
                strcat(bank1_sensors, sensor_num);
                first1 = false;
            }
        }
        
        // Build Bank 2 sensor list  
        bool first2 = true;
        for (int i = 4; i < 8; i++) {
            if (sensors & (1 << i)) {
                if (!first2) strcat(bank2_sensors, ",");
                char sensor_num[4];
                sprintf(sensor_num, "%d", (i - 4) + 1);
                strcat(bank2_sensors, sensor_num);
                first2 = false;
            }
        }
        
        if (bank1_count > 0 && bank2_count > 0) {
            snprintf(output, output_size, "B1:[%s] B2:[%s]", 
                     strlen(bank1_sensors) > 0 ? bank1_sensors : "none",
                     strlen(bank2_sensors) > 0 ? bank2_sensors : "none");
        } else if (bank1_count > 0) {
            snprintf(output, output_size, "B1:[%s] B2:none", bank1_sensors);
        } else if (bank2_count > 0) {
            snprintf(output, output_size, "B1:none B2:[%s]", bank2_sensors);
        } else {
            snprintf(output, output_size, "No O2 sensors");
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_emission_requirements(const char *value, char *output, size_t output_size) {
    unsigned int req;
    if (sscanf(value, "%2x", &req) == 1) {
        // PID 015F: Emission requirements to which vehicle is designed
        // Based on OBD-II standard emission requirements
        const char* requirements[] = {
            "N/A",                              // 0
            "OBD-II California ARB",            // 1
            "OBD-II EPA",                       // 2
            "OBD-II and OBD California ARB",    // 3
            "OBD-I California ARB",             // 4
            "Not intended to meet OBD req.",    // 5
            "EOBD (Europe)",                    // 6
            "EOBD and OBD-II",                  // 7
            "EOBD and OBD",                     // 8
            "EOBD, OBD and OBD-II",            // 9
            "JOBD (Japan)",                     // 10
            "JOBD and OBD-II",                  // 11
            "JOBD and EOBD",                    // 12
            "JOBD, EOBD, and OBD-II",          // 13
            "Reserved",                         // 14
            "Reserved",                         // 15
            "Reserved",                         // 16
            "Engine Manufacturer Diagnostics", // 17
            "Engine Manufacturer Diagnostics Enhanced", // 18
            "HD OBD-C (Heavy Duty)",           // 19
            "HD OBD (Heavy Duty)",             // 20
            "WWH OBD (World Wide Harmonized)", // 21
            "Reserved",                         // 22
            "HD EOBD-I (Heavy Duty Europe)",   // 23
            "HD EOBD-I N (Heavy Duty Europe)", // 24
            "HD EOBD-II (Heavy Duty Europe)",  // 25
            "HD EOBD-II N (Heavy Duty Europe)", // 26
            "Reserved",                         // 27
            "OBD-II (Brazil)",                 // 28
            "Korean OBD (Korea)",              // 29
            "Indian OBD-I (India)",            // 30
            "Indian OBD-II (India)",           // 31
            "HD EOBD-IV (Heavy Duty Europe)"   // 32
        };
        
        const size_t requirements_count = sizeof(requirements) / sizeof(requirements[0]);
        
        if (req < requirements_count) {
            snprintf(output, output_size, "%s", requirements[req]);
        } else if (req >= 33 && req <= 250) {
            snprintf(output, output_size, "Reserved (%d)", req);
        } else if (req >= 251 && req <= 255) {
            snprintf(output, output_size, "Not available (%d)", req);
        } else {
            snprintf(output, output_size, "Unknown (%d)", req);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_engine_percent_torque(const char *value, char *output, size_t output_size) {
    unsigned int idle, ep1, ep2, ep3, ep4;
    if (sscanf(value, "%2x%2x%2x%2x%2x", &idle, &ep1, &ep2, &ep3, &ep4) == 5) {
        // PID 0164: Engine Percent Torque Data (5 bytes)
        // Each byte represents torque as percentage: (value - 125) = actual percentage
        // Idle torque, Engine Point 1-4 torque values
        
        int idle_torque = (int)idle - 125;      // A - 125
        int ep1_torque = (int)ep1 - 125;        // B - 125  
        int ep2_torque = (int)ep2 - 125;        // C - 125
        int ep3_torque = (int)ep3 - 125;        // D - 125
        int ep4_torque = (int)ep4 - 125;        // E - 125
        
        // Format output showing the different torque points
        // For display purposes, show the most relevant values compactly
        if (idle_torque != ep1_torque || ep1_torque != ep2_torque || 
            ep2_torque != ep3_torque || ep3_torque != ep4_torque) {
            // Values are different, show range
            int min_torque = idle_torque;
            int max_torque = idle_torque;
            
            if (ep1_torque < min_torque) min_torque = ep1_torque;
            if (ep1_torque > max_torque) max_torque = ep1_torque;
            if (ep2_torque < min_torque) min_torque = ep2_torque;  
            if (ep2_torque > max_torque) max_torque = ep2_torque;
            if (ep3_torque < min_torque) min_torque = ep3_torque;
            if (ep3_torque > max_torque) max_torque = ep3_torque;
            if (ep4_torque < min_torque) min_torque = ep4_torque;
            if (ep4_torque > max_torque) max_torque = ep4_torque;
            
            snprintf(output, output_size, "I:%d%% R:%d-%d%%", 
                     idle_torque, min_torque, max_torque);
        } else {
            // All values the same
            snprintf(output, output_size, "All:%d%%", idle_torque);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_auxiliary_io(const char *value, char *output, size_t output_size) {
    unsigned int byte1, byte2;
    if (sscanf(value, "%2x%2x", &byte1, &byte2) == 2) {
        // PID 0165: Auxiliary Input/Output supported (2 bytes)
        // This is a bitfield indicating which auxiliary I/O systems are supported
        
        uint16_t aux_systems = (byte1 << 8) | byte2;
        int supported_count = 0;
        char systems_list[64] = "";
        bool first = true;
        
        // Check common auxiliary systems based on OBD-II specification
        // Note: Exact bit assignments may vary by manufacturer
        
        const char* aux_names[] = {
            "AUX1", "AUX2", "AUX3", "AUX4",         // Bits 0-3
            "PTO", "4WD", "A/C", "HEAT",            // Bits 4-7  
            "FAN1", "FAN2", "PUMP", "VALVE",        // Bits 8-11
            "PWR1", "PWR2", "PWR3", "PWR4"          // Bits 12-15
        };
        
        // Check each bit and build list of supported systems
        for (int i = 0; i < 16; i++) {
            if (aux_systems & (1 << i)) {
                if (!first && supported_count < 4) { // Limit display to first 4 systems
                    strcat(systems_list, ",");
                }
                if (supported_count < 4) { // Only show first 4 to fit in display
                    strcat(systems_list, aux_names[i]);
                    first = false;
                }
                supported_count++;
            }
        }
        
        if (supported_count == 0) {
            snprintf(output, output_size, "None");
        } else if (supported_count <= 4) {
            snprintf(output, output_size, "%s", systems_list);
        } else {
            snprintf(output, output_size, "%s +%d", systems_list, supported_count - 4);
        }
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

static void parse_max_values_record(const char *value, char *output, size_t output_size) {
    // PID 0x4F: Maximum values for equiv ratio, O2 voltage, O2 current, intake manifold pressure
    unsigned int max_er, max_o2v, max_o2c, max_map;
    if (sscanf(value, "%2x%2x%2x%2x", &max_er, &max_o2v, &max_o2c, &max_map) == 4) {
        float equiv_ratio = max_er; // Scale factor
        float o2_voltage = max_o2v * 0.01; // V
        float o2_current = (max_o2c == 0) ? 0 : (max_o2c - 128); // mA
        float map = max_map * 10; // kPa
        snprintf(output, output_size, "ER:%.0f O2V:%.2fV O2I:%.0fmA MAP:%.0fkPa",
                 equiv_ratio, o2_voltage, o2_current, map);
    } else {
        snprintf(output, output_size, "Parse Error");
    }
}

// Removed extended PID parsers - using generic transform_pid_value instead

static const char* get_effective_header(const pid_info_t *pid_info) {
    if (pid_info && pid_info->header && strlen(pid_info->header) > 0) {
        return pid_info->header;
    }
    return DEFAULT_BROADCAST_HEADER;
}

const char* obd2_get_current_header(void) {
    return current_active_header;
}

const char* obd2_get_current_rx_filter(void) {
    return current_rx_filter;
}

// After ATZ (and before any ATSH/ATCRA) the adapter sends to the functional
// broadcast address and uses the default receive filter
void obd2_init_header_state(void) {
    portENTER_CRITICAL(&req_mux);
    strcpy(current_active_header, DEFAULT_BROADCAST_HEADER);
    current_rx_filter[0] = '\0';
    portEXIT_CRITICAL(&req_mux);

    #if OBD2_VERBOSE_LOGS > 0
    LOG_I(TAG, "📡 Header state initialized to: %s", DEFAULT_BROADCAST_HEADER);
    #endif
}
