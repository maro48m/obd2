#ifndef TYPES_H
#define TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "host/ble_gatt.h"      // Required for BLE type definitions
#include "host/ble_gap.h"       // Required for BLE type definitions

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// COMMON CONFIGURATION CONSTANTS
// =============================================================================

#define OBD2_VERBOSE_LOGS 1
#define ELM327_VERBOSE_LOGS 1
#define BLE_VERBOSE_LOGS 2
#define LVGL_VERBOSE_LOGS 0
#define MAIN_VERBOSE_LOGS 1
#define CONFIG_VERBOSE_LOGS 0
#define WEB_SERVER_VERBOSE_LOGS 0
#define LOGGER_VERBOSE_LOGS 0

#define MAX_DEVICE_NAME_LEN 64
#define MAX_DEVICE_ADDR_LEN 18  // "XX:XX:XX:XX:XX:XX"
#define MAX_UUID_LEN 37         // "XXXXXXXX-XXXX-XXXX-XXXX-XXXXXXXXXXXX"
#define MAX_DISCOVERED_CHARACTERISTICS 20
#ifdef CONFIG_IDF_TARGET_ESP32S3
#define MAX_CHARACTERISTICS 10
#define MAX_SERVICES 20
#define MAX_RESPONSE_SIZE 512
#else
#define MAX_CHARACTERISTICS 5
#define MAX_SERVICES 3
#define MAX_RESPONSE_SIZE 128
#endif

#ifdef CONFIG_IDF_TARGET_ESP32C3
    #define RESPONSE_TIMEOUT_MS 1000         // 1 second per characteristic  
    #define SMART_DETECTION_TIMEOUT_MS 3000  // 3 seconds overall (safety net)
    #define BLE_SCAN_TIMEOUT_SEC 15          // Faster BLE scanning
    #define CONNECTION_TIMEOUT_MS 5000       // Faster connection timeout
    #define SCAN_DURATION_MS 5000
#else
    // Keep longer timeouts for ESP32-S3 (has more memory)
    #define RESPONSE_TIMEOUT_MS 1000         // 2 seconds per characteristic
    #define SMART_DETECTION_TIMEOUT_MS 3000  // 6 seconds overall  
    #define BLE_SCAN_TIMEOUT_SEC 30          // More thorough scanning
    #define CONNECTION_TIMEOUT_MS 5000      // Longer connection timeout
    #define SCAN_DURATION_MS 5000
#endif

#define MAX_PID_NAME_LEN 32
#define MAX_PID_CODE_LEN 8
#define MAX_PID_UNIT_LEN 16
#define MAX_PID_LIST_SIZE 5
#define MAX_CUSTOM_PIDS 20

#define MAX_PID_COMMAND_LEN 16      // Maximum length of PID command
#define MAX_PID_RESPONSE_LEN 16     // Maximum length of expected response
#define MAX_PID_HEADER_LEN 16       // Maximum length of PID header


// =============================================================================
// COMMON ENUMERATIONS
// =============================================================================

// Connection and device states
typedef enum {
    STATUS_SCANNING,
    STATUS_CONNECTING, 
    STATUS_TESTING,
    STATUS_CONNECTED,
    STATUS_ERROR,
    STATUS_RECONNECTING
} connection_status_t;

// BLE connection states
typedef enum {
    BLE_STATE_SCANNING,
    BLE_STATE_CONNECTING,
    BLE_STATE_DISCOVERING_SERVICES,
    BLE_STATE_TESTING_ELM327,
    BLE_STATE_CONNECTED,
    BLE_STATE_IDLE
} ble_state_t;

// ELM327 connection state
typedef enum {
    ELM327_STATE_DISCONNECTED,
    ELM327_STATE_SMART_DETECTING,
    ELM327_STATE_TESTING,
    ELM327_STATE_INITIALIZING,
    ELM327_STATE_READY,
    ELM327_STATE_ERROR
} elm327_state_t;

// Configuration response method
typedef enum {
    CONFIG_RESPONSE_METHOD_READ = 0,
    CONFIG_RESPONSE_METHOD_NOTIFY = 1
} config_response_method_t;

// =============================================================================
// DEVICE AND CHARACTERISTIC STRUCTURES
// =============================================================================

// Characteristic information for smart detection
typedef struct {
    uint16_t handle;
    uint8_t properties;
    bool can_write;
    bool can_notify;
    bool can_read;
    char uuid_str[64];
} char_info_t;

// Discovered BLE device structure (consolidated from ble.h)
typedef struct {
    uint16_t conn_handle;
    ble_addr_t addr;                // FIXED: Added missing addr field
    char name[32];
    int8_t rssi;
    bool is_elm327;
    
        // All discovered characteristics with properties
    char_info_t all_characteristics[MAX_DISCOVERED_CHARACTERISTICS];
    int all_char_count;
    
    bool has_elm327_service;
    uint8_t service_count;

    char service_uuid[64];           // NEW: Store service UUID
    char write_char_uuid[64];        // NEW: Store write characteristic UUID  
    char notify_char_uuid[64];       // NEW: Store notify/response characteristic UUID
    char read_char_uuid[64];         // NEW: Store read characteristic UUID
    
    // Working communication pair (discovered through testing)
    uint16_t working_write_handle;
    uint16_t working_notify_handle;
    uint16_t working_read_handle;
    
    // Enhanced testing state
    int current_write_test;
    bool retry_with_crlf;           // Track if we need to retry with \r\n
    int last_command_format;        // 0 = \r, 1 = \r\n
    bool initialized;               // Track if device has been initialized
} discovered_device_t;

typedef struct {
    uint16_t handle;
    char buffer[1024];
    size_t buffer_pos;
    bool is_complete;
    bool is_notification;
    uint32_t last_activity;
    bool is_active;                // Track if this buffer is currently in use
    char source_info[32]; 
} universal_buffer_t;

// Service discovery queue structure
typedef struct {
    uint16_t start_handle;
    uint16_t end_handle;
    ble_uuid_any_t uuid;            // FIXED: Added missing uuid field
    char uuid_str[64];
    bool discovered;
} service_queue_t;

// =============================================================================
// ELM327 AND OBD2 STRUCTURES
// =============================================================================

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

// Response parsing statistics
typedef struct {
    int total_responses;
    int successful_parses;
    int failed_parses;
    int unknown_pids;
    int error_responses;
    uint32_t last_response_time;
    char last_successful_pid[MAX_PID_CODE_LEN];
    char last_failed_response[64];
} parse_stats_t;

// PID parsing function type
typedef void (*pid_parse_fn_t)(const char *value, char *output, size_t output_size);

// PID metadata structure
typedef struct {
    const char *name;
    const char *request_pid;
    const char *response_pid; 
    const char *unit;
    const char *header;        // For manufacturer PIDs
    uint8_t data_bytes;        // 1-4, big-endian
    uint8_t start_byte;        // Byte offset to start reading from (0 = first byte)
    float pre_offset;          // Applied before scaling
    float scale;
    float post_offset;         // Applied after scaling
    uint8_t decimal_places;
    pid_parse_fn_t parse_fn;
    bool is_supported;

    float min_value;              // NEW: Minimum expected value (for gauges/bars)
    float max_value;              // NEW: Maximum expected value (for gauges/bars)
    float label_scale_factor;     // For gauge tick labels (e.g., 0.001 = x1000)
    float needle_scale_factor;    // For needle positioning (e.g., 0.1 = x10) - must produce integers

    bool is_signed;               // Field is two's complement (width = mask bits, or data_bytes * 8)
    uint32_t bit_mask;            // 0 = whole field; else raw = (raw & mask) >> trailing zeros of mask
} pid_info_t;

// =============================================================================
// CONFIGURATION MANAGEMENT STRUCTURES
// =============================================================================
typedef enum {
    PID_DISPLAY_GAUGE,
    PID_DISPLAY_NUMERIC,
    PID_DISPLAY_BAR
} pid_display_type_t;

// =============================================================================
// DEMO MODE STRUCTURES
// =============================================================================

typedef enum {
    DEMO_MODE_DISABLED,
    DEMO_MODE_ACTIVE
} demo_mode_state_t;

typedef struct {
    demo_mode_state_t state;
    size_t current_pid_index;      // 0 to pid_table_size
    uint8_t request_count;         // 0-3 requests sent for current PID
    uint8_t response_count;        // 0-3 responses received for current PID
    uint32_t last_request_time;    // For timeout tracking
    bool waiting_for_response;
} demo_mode_t;

#define DEMO_REQUESTS_PER_PID      3
#define DEMO_RESPONSE_TIMEOUT_MS   5000
#define DEMO_INTER_REQUEST_MS      1000

typedef struct {
    uint16_t pid_table_index;               // Index in the main PID table
    pid_display_type_t display_type;        // How to display this PID (gauge, numeric, bar)
    uint16_t update_interval_ms;            // How often to request this PID (0 = manual)
} pid_display_config_t;

// User-defined PID.
//
// pid_info_t holds const char* fields because the static PID table initializes
// them from string literals. A runtime-defined PID has no literals to point at,
// so it carries its own storage and info.name/request_pid/... point into these
// buffers. Call config_custom_pid_bind() after any copy or move of this struct -
// a plain struct copy leaves the pointers aimed at the source's buffers.
#define CUSTOM_PID_NAME_LEN   32
#define CUSTOM_PID_UNIT_LEN   16
#define CUSTOM_PID_HEADER_LEN 16

typedef struct {
    char name[CUSTOM_PID_NAME_LEN];
    char request_pid[MAX_PID_CODE_LEN];
    char response_pid[MAX_PID_CODE_LEN];
    char unit[CUSTOM_PID_UNIT_LEN];
    char header[CUSTOM_PID_HEADER_LEN];
    pid_info_t info;                        // Pointer fields reference the buffers above
} custom_pid_entry_t;


typedef struct {
    pid_display_config_t display_list[MAX_PID_LIST_SIZE];   // PIDs to display
    uint8_t display_list_count;                             // Number of active display PIDs
    custom_pid_entry_t custom_pids[MAX_CUSTOM_PIDS];        // Custom PID definitions
    uint8_t custom_pids_count;                              // Number of custom PIDs
    uint8_t active_pid_index;                               // Currently displayed PID (for cycling)
} pid_config_t;


// Enhanced device configuration structure
typedef struct {
    bool valid;                                          // Configuration validity flag
    char device_name[MAX_DEVICE_NAME_LEN];              // Device name (e.g., "OBDII", "ELM327")
    char device_address[MAX_DEVICE_ADDR_LEN];           // BLE MAC address "XX:XX:XX:XX:XX:XX"
    char service_uuid[MAX_UUID_LEN];                    // Service UUID
    char write_char_uuid[MAX_UUID_LEN];                 // Write characteristic UUID
    char response_char_uuid[MAX_UUID_LEN];              // Response characteristic UUID  
    config_response_method_t response_method;           // READ or NOTIFY
    uint32_t last_updated;                              // Timestamp of last update
} device_config_t;

// Configuration manager structure
typedef struct {
    bool initialized;
    device_config_t device;                               // Device connection settings
    char config_file_path[64];
    
    // Application-level PID configuration:
    pid_display_config_t display_list[MAX_PID_LIST_SIZE]; // PIDs to display
    uint8_t display_list_count;                           // Number of active display PIDs
    custom_pid_entry_t custom_pids[MAX_CUSTOM_PIDS];      // Custom PID definitions
    uint8_t custom_pids_count;                            // Number of custom PIDs
    uint8_t active_pid_index;                             // Currently displayed PID
} config_manager_t;

// =============================================================================
// CALLBACK TYPE DEFINITIONS
// =============================================================================

// OBD2 response callback
typedef void (*obd2_response_cb_t)(size_t pid_index, const char *pid_name, const char *value);



#ifdef __cplusplus
}
#endif

#endif // TYPES_H