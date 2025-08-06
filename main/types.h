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

#define MAX_DEVICE_NAME_LEN 64
#define MAX_DEVICE_ADDR_LEN 18  // "XX:XX:XX:XX:XX:XX"
#define MAX_UUID_LEN 37         // "XXXXXXXX-XXXX-XXXX-XXXX-XXXXXXXXXXXX"
#define MAX_DISCOVERED_CHARACTERISTICS 20
#define MAX_CHARACTERISTICS 10
#define MAX_SERVICES 20
#define MAX_RESPONSE_SIZE 512
#define MAX_PID_NAME_LEN 32
#define MAX_PID_CODE_LEN 8
#define MAX_PID_UNIT_LEN 16
#define VERBOSE_LOGGING 1
// =============================================================================
// COMMON ENUMERATIONS
// =============================================================================

// Connection and device states
typedef enum {
    STATUS_SCANNING,
    STATUS_CONNECTING, 
    STATUS_TESTING,
    STATUS_CONNECTED,
    STATUS_ERROR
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
    bool is_primary;    // true if this is a primary ELM327 characteristic
} char_info_t;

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

// Discovered BLE device structure (consolidated from ble.h)
typedef struct {
    uint16_t conn_handle;
    ble_addr_t addr;                // FIXED: Added missing addr field
    char name[32];
    int8_t rssi;
    bool is_elm327;
    
    // Primary characteristics (highest priority)
    uint16_t primary_write_handle;
    uint16_t primary_notify_handle;
    uint16_t primary_read_handle;
    
    // Fallback characteristics (lower priority)
    uint16_t fallback_write_handle;
    uint16_t fallback_notify_handle;
    uint16_t fallback_read_handle;
    
    // All discovered characteristics with properties
    char_info_t all_characteristics[MAX_DISCOVERED_CHARACTERISTICS];
    int all_char_count;
    
    // Legacy compatibility
    uint16_t write_char_handle;
    uint16_t notify_char_handle;
    uint16_t read_char_handle;
    bool has_elm327_service;
    uint8_t service_count;
    
    // Working communication pair (discovered through testing)
    uint16_t working_write_handle;
    uint16_t working_notify_handle;
    uint16_t working_read_handle;
    
    // Enhanced testing state
    int current_write_test;
    bool retry_with_crlf;           // Track if we need to retry with \r\n
    int last_command_format;        // 0 = \r, 1 = \r\n
    bool detection_complete;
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
    bool is_elm327_service;
    bool discovered;
} service_queue_t;

// =============================================================================
// ELM327 AND OBD2 STRUCTURES
// =============================================================================


typedef struct {
    uint16_t conn_handle;
    char name[32];
    char addr_str[18];
    
    // All discovered characteristics
    char_info_t characteristics[MAX_CHARACTERISTICS];
    int char_count;
    
    // Working communication pair (discovered through testing)
    uint16_t working_write_handle;
    uint16_t working_notify_handle;
    uint16_t working_read_handle;
    
    // Enhanced testing state
    int current_write_test;
    bool retry_with_crlf;           // Track if we need to retry with \r\n
    int last_command_format;        // 0 = \r, 1 = \r\n
    bool detection_complete;
    bool initialized;               // Track if device has been initialized by our software
} elm327_device_info_t;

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
    const char *name;                    // e.g., "RPM"
    const char *request_pid;             // e.g., "010C"
    const char *response_pid;            // e.g., "410C"
    const char *unit;                    // e.g., "rpm"
    pid_parse_fn_t parse_fn;             // FIXED: Changed from parse_function to parse_fn
    int request_count;                   // FIXED: Changed from uint32_t to int
    int success_count;                   // FIXED: Changed from uint32_t to int
    uint32_t last_request_time;          // Keep as uint32_t for timestamp
} pid_info_t;

// =============================================================================
// CONFIGURATION MANAGEMENT STRUCTURES
// =============================================================================

// Configuration manager structure
typedef struct {
    bool initialized;
    device_config_t device;
    char config_file_path[64];
} config_manager_t;

// =============================================================================
// CALLBACK TYPE DEFINITIONS
// =============================================================================

// OBD2 response callback
typedef void (*obd2_response_cb_t)(const char *pid_name, const char *value);



#ifdef __cplusplus
}
#endif

#endif // TYPES_H