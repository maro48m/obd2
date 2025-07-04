#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "elm327.h"
#include "ble.h"
#include "obd2.h"
#include "main.h"

#define TAG "ELM327"
#define RESPONSE_TIMEOUT_MS 3000
#define COMMAND_QUEUE_SIZE 10
#define MAX_RESPONSE_SIZE 512
#define SMART_DETECTION_TIMEOUT_MS 8000
#define ELM327_INIT_DELAY_MS 2000
#define MAX_CHARACTERISTICS 10

// ELM327 connection state
typedef enum {
    ELM327_STATE_DISCONNECTED,
    ELM327_STATE_SMART_DETECTING,
    ELM327_STATE_TESTING,
    ELM327_STATE_INITIALIZING,
    ELM327_STATE_READY,
    ELM327_STATE_ERROR
} elm327_state_t;

// Characteristic info for smart detection
typedef struct {
    uint16_t handle;
    uint8_t properties;
    bool can_write;
    bool can_notify;
    bool can_read;
    char uuid_str[64];
} char_info_t;

// Device info structure for smart detection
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
    
    // Smart detection state
    int current_write_test;
    bool detection_complete;
} elm327_device_info_t;

// Static state variables
static elm327_state_t current_state = ELM327_STATE_DISCONNECTED;
static elm327_device_info_t current_device = {0};
static QueueHandle_t command_queue = NULL;
static QueueHandle_t response_queue = NULL;
static TimerHandle_t response_timer = NULL;
static TimerHandle_t smart_detection_timer = NULL;
static bool waiting_for_response = false;
static char expected_response[64] = {0};
static bool device_validated = false;
static bool notifications_enabled = false;
static int command_count = 0;
static int response_count = 0;
static int validation_step = 0;

// Forward declarations
static void response_timeout_callback(TimerHandle_t timer);
static void smart_detection_timeout_callback(TimerHandle_t timer);
static void log_raw_data(const char* prefix, const uint8_t *data, uint16_t len);
static void process_elm327_response(const uint8_t *data, uint16_t len);
static bool validate_elm327_response(const char *response, const char *expected);
static void start_elm327_initialization(void);
static void send_next_init_command(void);
static const char* get_state_name(elm327_state_t state);
static void start_smart_detection(void);
static void try_next_write_characteristic(void);
static void enable_all_notifications(void);
static bool extract_characteristics_from_device_info(void *device_info);

// Helper function to get state name for debugging
static const char* get_state_name(elm327_state_t state) {
    switch (state) {
        case ELM327_STATE_DISCONNECTED: return "DISCONNECTED";
        case ELM327_STATE_SMART_DETECTING: return "SMART_DETECTING";
        case ELM327_STATE_TESTING: return "TESTING";
        case ELM327_STATE_INITIALIZING: return "INITIALIZING";
        case ELM327_STATE_READY: return "READY";
        case ELM327_STATE_ERROR: return "ERROR";
        default: return "UNKNOWN";
    }
}

// Helper function to log raw data in hex format
static void log_raw_data(const char* prefix, const uint8_t *data, uint16_t len) {
    ESP_LOGI(TAG, "%s (%d bytes):", prefix, len);
    
    // Log as hex dump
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
    
    // Also log as string if printable
    bool is_printable = true;
    for (int i = 0; i < len; i++) {
        if (data[i] < 32 && data[i] != '\r' && data[i] != '\n') {
            is_printable = false;
            break;
        }
    }
    
    if (is_printable) {
        char printable[MAX_RESPONSE_SIZE];
        int print_len = (len < MAX_RESPONSE_SIZE - 1) ? len : MAX_RESPONSE_SIZE - 1;
        memcpy(printable, data, print_len);
        printable[print_len] = '\0';
        ESP_LOGI(TAG, "  As string: \"%s\"", printable);
    }
}

// ELM327 initialization sequence
static const char* init_commands[] = {
    "ATZ\r",           // Reset to defaults
    "ATE0\r",          // Echo off  
    "ATL1\r",          // Line feeds on
    "ATS1\r",          // Spaces on
    "ATH0\r",          // Headers off
    "ATSP0\r",         // Auto protocol
    "ATI\r",           // Get device info
    NULL
};

esp_err_t elm327_init(void) {
    ESP_LOGI(TAG, "[INIT] INITIALIZING ELM327 MODULE WITH SMART DETECTION");
    
    // Create command queue
    command_queue = xQueueCreate(COMMAND_QUEUE_SIZE, sizeof(char*));
    if (!command_queue) {
        ESP_LOGE(TAG, "[ERR] Failed to create command queue");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "[OK] Command queue created (%d slots)", COMMAND_QUEUE_SIZE);
    
    // Create response queue
    response_queue = xQueueCreate(10, MAX_RESPONSE_SIZE);
    if (!response_queue) {
        ESP_LOGE(TAG, "[ERR] Failed to create response queue");
        vQueueDelete(command_queue);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "[OK] Response queue created");
    
    // Create response timeout timer
    response_timer = xTimerCreate("elm327_timeout", pdMS_TO_TICKS(RESPONSE_TIMEOUT_MS),
                                  pdFALSE, NULL, response_timeout_callback);
    if (!response_timer) {
        ESP_LOGE(TAG, "[ERR] Failed to create response timer");
        vQueueDelete(command_queue);
        vQueueDelete(response_queue);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "[OK] Response timer created (%d ms timeout)", RESPONSE_TIMEOUT_MS);
    
    // Create smart detection timer
    smart_detection_timer = xTimerCreate("smart_detect", pdMS_TO_TICKS(SMART_DETECTION_TIMEOUT_MS),
                                        pdFALSE, NULL, smart_detection_timeout_callback);
    if (!smart_detection_timer) {
        ESP_LOGE(TAG, "[ERR] Failed to create smart detection timer");
        vQueueDelete(command_queue);
        vQueueDelete(response_queue);
        xTimerDelete(response_timer, 0);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "[OK] Smart detection timer created (%d ms)", SMART_DETECTION_TIMEOUT_MS);
    
    // Initialize state
    current_state = ELM327_STATE_DISCONNECTED;
    memset(&current_device, 0, sizeof(current_device));
    waiting_for_response = false;
    device_validated = false;
    notifications_enabled = false;
    command_count = 0;
    response_count = 0;
    validation_step = 0;
    
    ESP_LOGI(TAG, "[OK] State initialized");
    ESP_LOGI(TAG, "  Initial state: %s", get_state_name(current_state));
    ESP_LOGI(TAG, "[SUCCESS] ELM327 MODULE WITH SMART DETECTION READY");
    
    return ESP_OK;
}

bool elm327_is_connected(void) {
    bool connected = (current_state == ELM327_STATE_READY && current_device.conn_handle != 0);
    ESP_LOGD(TAG, "🔗 Connection status: %s (state=%s, handle=%d)", 
             connected ? "CONNECTED" : "NOT CONNECTED", 
             get_state_name(current_state), current_device.conn_handle);
    return connected;
}

void elm327_disconnect(void) {
    ESP_LOGI(TAG, "💔 DISCONNECTING ELM327");
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    ESP_LOGI(TAG, "  Device: %s", current_device.name);
    
    // Stop timers
    if (response_timer && xTimerIsTimerActive(response_timer)) {
        ESP_LOGI(TAG, "  ⏹️ Stopping response timer");
        xTimerStop(response_timer, 0);
    }
    
    if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
        ESP_LOGI(TAG, "  ⏹️ Stopping smart detection timer");
        xTimerStop(smart_detection_timer, 0);
    }
    
    // Clear queues
    if (command_queue) {
        ESP_LOGI(TAG, "  🗑️ Clearing command queue");
        char* cmd;
        while (xQueueReceive(command_queue, &cmd, 0) == pdTRUE) {
            // Commands are freed when processed
        }
    }
    
    if (response_queue) {
        ESP_LOGI(TAG, "  🗑️ Clearing response queue");
        char response[MAX_RESPONSE_SIZE];
        while (xQueueReceive(response_queue, response, 0) == pdTRUE) {
            // Just clear the queue
        }
    }
    
    // Reset state
    current_state = ELM327_STATE_DISCONNECTED;
    memset(&current_device, 0, sizeof(current_device));
    waiting_for_response = false;
    device_validated = false;
    notifications_enabled = false;
    command_count = 0;
    response_count = 0;
    validation_step = 0;
    
    ESP_LOGI(TAG, "✅ ELM327 disconnected and state reset");
    ESP_LOGI(TAG, "  New state: %s", get_state_name(current_state));
}

// SMART DETECTION: Extract all characteristics from device info using BLE helper
static bool extract_characteristics_from_device_info(void *device_info) {
    ESP_LOGI(TAG, "🔍 EXTRACTING CHARACTERISTICS FOR SMART DETECTION");
    
    current_device.char_count = 0;
    
    // Get characteristics from BLE module
    uint16_t write_handles[MAX_CHARACTERISTICS];
    uint16_t notify_handles[MAX_CHARACTERISTICS];
    uint16_t read_handles[MAX_CHARACTERISTICS];
    int write_count = 0, notify_count = 0, read_count = 0;
    
    ble_extract_characteristics_for_elm327(current_device.conn_handle,
                                          write_handles, &write_count,
                                          notify_handles, &notify_count,
                                          read_handles, &read_count);
    
    ESP_LOGI(TAG, "📊 BLE EXTRACTION RESULTS:");
    ESP_LOGI(TAG, "  Write handles: %d", write_count);
    ESP_LOGI(TAG, "  Notify handles: %d", notify_count);
    ESP_LOGI(TAG, "  Read handles: %d", read_count);
    
    // Convert write handles to characteristic info
    for (int i = 0; i < write_count && current_device.char_count < MAX_CHARACTERISTICS; i++) {
        char_info_t *ch = &current_device.characteristics[current_device.char_count++];
        ch->handle = write_handles[i];
        ch->properties = 0x0C; // Assume Write+WriteNoRsp
        ch->can_write = true;
        ch->can_notify = false;
        ch->can_read = false;
        snprintf(ch->uuid_str, sizeof(ch->uuid_str), "WRITE_%d", write_handles[i]);
        ESP_LOGI(TAG, "  Added write characteristic: handle %d", ch->handle);
    }
    
    // Convert notify handles to characteristic info (but don't duplicate)
    for (int i = 0; i < notify_count && current_device.char_count < MAX_CHARACTERISTICS; i++) {
        // Check if this handle is already added as a write characteristic
        bool already_added = false;
        for (int j = 0; j < current_device.char_count; j++) {
            if (current_device.characteristics[j].handle == notify_handles[i]) {
                // Update existing entry to include notify capability
                current_device.characteristics[j].can_notify = true;
                current_device.characteristics[j].properties |= 0x10; // Add notify
                snprintf(current_device.characteristics[j].uuid_str, 
                        sizeof(current_device.characteristics[j].uuid_str), 
                        "WRITE_NOTIFY_%d", notify_handles[i]);
                ESP_LOGI(TAG, "  Updated handle %d: added notify capability", notify_handles[i]);
                already_added = true;
                break;
            }
        }
        
        if (!already_added) {
            char_info_t *ch = &current_device.characteristics[current_device.char_count++];
            ch->handle = notify_handles[i];
            ch->properties = 0x10; // Notify
            ch->can_write = false;
            ch->can_notify = true;
            ch->can_read = false;
            snprintf(ch->uuid_str, sizeof(ch->uuid_str), "NOTIFY_%d", notify_handles[i]);
            ESP_LOGI(TAG, "  Added notify-only characteristic: handle %d", ch->handle);
        }
    }
    
    // Convert read handles to characteristic info (but don't duplicate)
    for (int i = 0; i < read_count && current_device.char_count < MAX_CHARACTERISTICS; i++) {
        // Check if this handle is already added
        bool already_added = false;
        for (int j = 0; j < current_device.char_count; j++) {
            if (current_device.characteristics[j].handle == read_handles[i]) {
                // Update existing entry to include read capability
                current_device.characteristics[j].can_read = true;
                current_device.characteristics[j].properties |= 0x02; // Add read
                ESP_LOGI(TAG, "  Updated handle %d: added read capability", read_handles[i]);
                already_added = true;
                break;
            }
        }
        
        if (!already_added) {
            char_info_t *ch = &current_device.characteristics[current_device.char_count++];
            ch->handle = read_handles[i];
            ch->properties = 0x02; // Read
            ch->can_write = false;
            ch->can_notify = false;
            ch->can_read = true;
            snprintf(ch->uuid_str, sizeof(ch->uuid_str), "READ_%d", read_handles[i]);
            ESP_LOGI(TAG, "  Added read-only characteristic: handle %d", ch->handle);
        }
    }
    
    ESP_LOGI(TAG, "✅ Extracted %d unique characteristics for testing", current_device.char_count);
    
    // Log final characteristic list
    ESP_LOGI(TAG, "📋 FINAL CHARACTERISTIC LIST:");
    for (int i = 0; i < current_device.char_count; i++) {
        char_info_t *ch = &current_device.characteristics[i];
        ESP_LOGI(TAG, "  %d: %s (handle %d) - %s%s%s", 
                 i + 1, ch->uuid_str, ch->handle,
                 ch->can_write ? "W" : "",
                 ch->can_notify ? "N" : "",
                 ch->can_read ? "R" : "");
    }
    
    return current_device.char_count > 0;
}

// SMART DETECTION: Enable notifications on all notify-capable characteristics
static void enable_all_notifications(void) {
    ESP_LOGI(TAG, "📢 ENABLING ALL AVAILABLE NOTIFICATIONS");
    
    int notifications_enabled_count = 0;
    
    for (int i = 0; i < current_device.char_count; i++) {
        char_info_t *ch = &current_device.characteristics[i];
        
        if (ch->can_notify) {
            ESP_LOGI(TAG, "  📢 Enabling notifications on %s (handle %d)", ch->uuid_str, ch->handle);
            
            esp_err_t ret = ble_enable_notifications(current_device.conn_handle, ch->handle);
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "    ✅ Notifications enabled successfully");
                notifications_enabled_count++;
            } else {
                ESP_LOGW(TAG, "    ⚠️ Failed to enable notifications");
            }
            
            // Small delay between notification enables
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    
    ESP_LOGI(TAG, "📊 Enabled notifications on %d characteristics", notifications_enabled_count);
}

// SMART DETECTION: Try writing ATI command to next writable characteristic
static void try_next_write_characteristic(void) {
    ESP_LOGI(TAG, "🔧 TRYING NEXT WRITE CHARACTERISTIC");
    ESP_LOGI(TAG, "  Current test index: %d", current_device.current_write_test);
    ESP_LOGI(TAG, "  Total characteristics: %d", current_device.char_count);
    
    // Find next writable characteristic
    while (current_device.current_write_test < current_device.char_count) {
        char_info_t *ch = &current_device.characteristics[current_device.current_write_test];
        
        if (ch->can_write) {
            ESP_LOGI(TAG, "  📤 Testing %s (handle %d)", ch->uuid_str, ch->handle);
            
            const char *ati_cmd = "ATI\r";
            esp_err_t ret = ble_write_characteristic(current_device.conn_handle, 
                                                   ch->handle,
                                                   (const uint8_t*)ati_cmd, strlen(ati_cmd));
            
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "    ✅ ATI command sent successfully to %s", ch->uuid_str);
                command_count++;
                
                // Also try reading from all read characteristics to catch responses
                ESP_LOGI(TAG, "    📖 Attempting reads from all read characteristics...");
                for (int i = 0; i < current_device.char_count; i++) {
                    char_info_t *read_ch = &current_device.characteristics[i];
                    if (read_ch->can_read) {
                        ESP_LOGI(TAG, "      📖 Reading from %s (handle %d)", read_ch->uuid_str, read_ch->handle);
                        esp_err_t read_ret = ble_read_characteristic(current_device.conn_handle, read_ch->handle);
                        if (read_ret == ESP_OK) {
                            ESP_LOGI(TAG, "        ✅ Read initiated successfully");
                        } else {
                            ESP_LOGW(TAG, "        ⚠️ Read failed: %s", esp_err_to_name(read_ret));
                        }
                        
                        // Small delay between reads
                        vTaskDelay(pdMS_TO_TICKS(50));
                    }
                }
                
                // Wait for response before trying next characteristic
                ESP_LOGI(TAG, "    ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                xTimerStart(response_timer, 0);
                waiting_for_response = true;
                
                // Move to next characteristic for next attempt
                current_device.current_write_test++;
                return;
            } else {
                ESP_LOGW(TAG, "    ❌ Failed to send to %s: %s", ch->uuid_str, esp_err_to_name(ret));
            }
        } else {
            ESP_LOGI(TAG, "  ⏭️ Skipping %s (handle %d) - not writable", ch->uuid_str, ch->handle);
        }
        
        current_device.current_write_test++;
    }
    
    // All characteristics tested
    ESP_LOGW(TAG, "❌ ALL WRITE CHARACTERISTICS TESTED");
    ESP_LOGW(TAG, "  No valid ELM327 response received from any characteristic");
    ESP_LOGW(TAG, "  Device does not appear to be a compatible ELM327");
    
    current_state = ELM327_STATE_ERROR;
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    
    ble_set_elm327_validated(current_device.conn_handle, false);
}

// SMART DETECTION: Start the smart detection process
static void start_smart_detection(void) {
    ESP_LOGI(TAG, "🧠 STARTING SMART CHARACTERISTIC DETECTION");
    ESP_LOGI(TAG, "  Device: %s", current_device.name);
    ESP_LOGI(TAG, "  Connection handle: %d", current_device.conn_handle);
    ESP_LOGI(TAG, "  Available characteristics: %d", current_device.char_count);
    
    current_state = ELM327_STATE_SMART_DETECTING;
    current_device.current_write_test = 0;
    current_device.detection_complete = false;
    current_device.working_write_handle = 0;
    current_device.working_notify_handle = 0;
    current_device.working_read_handle = 0;
    
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    
    // Step 1: Enable notifications on all notify-capable characteristics
    enable_all_notifications();
    
    // Step 2: Start smart detection timeout
    ESP_LOGI(TAG, "⏱️ Starting smart detection timeout (%d ms)", SMART_DETECTION_TIMEOUT_MS);
    xTimerStart(smart_detection_timer, 0);
    
    // Step 3: Start testing writable characteristics
    ESP_LOGI(TAG, "🔍 Starting write characteristic testing sequence");
    strcpy(expected_response, "ELM327");
    try_next_write_characteristic();
}

// MAIN ENTRY POINT: Smart ELM327 device testing
void elm327_test_device(uint16_t conn_handle, void *device_info) {
    ESP_LOGI(TAG, "🧪 STARTING SMART ELM327 DEVICE TEST");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    
    if (!device_info) {
        ESP_LOGE(TAG, "❌ Device info is NULL");
        ble_set_elm327_validated(conn_handle, false);
        return;
    }
    
    // Initialize device structure
    memset(&current_device, 0, sizeof(current_device));
    current_device.conn_handle = conn_handle;
    strcpy(current_device.name, "OBDII"); // From advertising data
    
    ESP_LOGI(TAG, "📋 SMART TEST DETAILS:");
    ESP_LOGI(TAG, "  📱 Device: '%s'", current_device.name);
    ESP_LOGI(TAG, "  🔢 Connection handle: %d", current_device.conn_handle);
    
    // Extract all available characteristics
    if (!extract_characteristics_from_device_info(device_info)) {
        ESP_LOGE(TAG, "❌ Failed to extract characteristics");
        ble_set_elm327_validated(conn_handle, false);
        return;
    }
    
    ESP_LOGI(TAG, "📊 DISCOVERED CHARACTERISTICS:");
    for (int i = 0; i < current_device.char_count; i++) {
        char_info_t *ch = &current_device.characteristics[i];
        ESP_LOGI(TAG, "  %d: %s (handle %d) - %s%s%s", 
                 i + 1, ch->uuid_str, ch->handle,
                 ch->can_write ? "W" : "",
                 ch->can_notify ? "N" : "",
                 ch->can_read ? "R" : "");
    }
    
    // Start smart detection process
    start_smart_detection();
}

void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle, struct os_mbuf *om) {
    ESP_LOGI(TAG, "📢 NOTIFICATION RECEIVED");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Attribute handle: %d", attr_handle);
    ESP_LOGI(TAG, "  Data length: %d bytes", OS_MBUF_PKTLEN(om));
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    // Verify this is for our current device
    if (conn_handle != current_device.conn_handle) {
        ESP_LOGW(TAG, "⚠️ Notification for different connection handle");
        ESP_LOGW(TAG, "  Expected: %d, Received: %d", current_device.conn_handle, conn_handle);
        return;
    }
    
    // Extract data from mbuf
    uint16_t data_len = OS_MBUF_PKTLEN(om);
    if (data_len > MAX_RESPONSE_SIZE - 1) {
        ESP_LOGW(TAG, "⚠️ Response too large, truncating");
        ESP_LOGW(TAG, "  Received: %d bytes, Max: %d bytes", data_len, MAX_RESPONSE_SIZE - 1);
        data_len = MAX_RESPONSE_SIZE - 1;
    }
    
    uint8_t data[MAX_RESPONSE_SIZE];
    os_mbuf_copydata(om, 0, data_len, data);
    data[data_len] = '\0';
    
    log_raw_data("📥 NOTIFICATION DATA", data, data_len);
    
    response_count++;
    ESP_LOGI(TAG, "📊 Response statistics:");
    ESP_LOGI(TAG, "  Commands sent: %d", command_count);
    ESP_LOGI(TAG, "  Responses received: %d", response_count);
    
    if (current_state == ELM327_STATE_SMART_DETECTING) {
        ESP_LOGI(TAG, "🧠 SMART DETECTION MODE - ANALYZING RESPONSE");
        ESP_LOGI(TAG, "  Response from notify handle: %d", attr_handle);
        
        // Find which characteristic this notification came from
        const char *char_name = "UNKNOWN";
        for (int i = 0; i < current_device.char_count; i++) {
            if (current_device.characteristics[i].handle == attr_handle) {
                char_name = current_device.characteristics[i].uuid_str;
                break;
            }
        }
        ESP_LOGI(TAG, "  Characteristic: %s", char_name);
        
        // Validate if this looks like an ELM327 response
        char response[MAX_RESPONSE_SIZE];
        int copy_len = (data_len < MAX_RESPONSE_SIZE - 1) ? data_len : MAX_RESPONSE_SIZE - 1;
        memcpy(response, data, copy_len);
        response[copy_len] = '\0';
        
        ESP_LOGI(TAG, "  Response as string: \"%s\"", response);
        
        bool is_elm327 = validate_elm327_response(response, expected_response);
        ESP_LOGI(TAG, "  🎯 Validation result: %s", is_elm327 ? "✅ VALID ELM327" : "❌ NOT ELM327");
        
        if (is_elm327) {
            ESP_LOGI(TAG, "🎉 SMART DETECTION SUCCESS!");
            
            // Stop timers
            if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
                xTimerStop(smart_detection_timer, 0);
            }
            if (response_timer && xTimerIsTimerActive(response_timer)) {
                xTimerStop(response_timer, 0);
            }
            
            // Record working characteristics
            // The last tested write characteristic is the one that worked
            int working_write_index = current_device.current_write_test - 1;
            if (working_write_index >= 0 && working_write_index < current_device.char_count) {
                current_device.working_write_handle = current_device.characteristics[working_write_index].handle;
                ESP_LOGI(TAG, "  📤 Working write handle: %d (%s)", 
                         current_device.working_write_handle,
                         current_device.characteristics[working_write_index].uuid_str);
            }
            
            current_device.working_notify_handle = attr_handle;
            ESP_LOGI(TAG, "  📢 Working notify handle: %d (%s)", current_device.working_notify_handle, char_name);
            
            // Find a read handle if available
            for (int i = 0; i < current_device.char_count; i++) {
                if (current_device.characteristics[i].can_read) {
                    current_device.working_read_handle = current_device.characteristics[i].handle;
                    ESP_LOGI(TAG, "  📖 Working read handle: %d (%s)", 
                             current_device.working_read_handle,
                             current_device.characteristics[i].uuid_str);
                    break;
                }
            }
            
            current_device.detection_complete = true;
            device_validated = true;
            current_state = ELM327_STATE_READY;
            ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
            
            ESP_LOGI(TAG, "✅ SMART DETECTION COMPLETE - ELM327 VALIDATED");
            ble_set_elm327_validated(current_device.conn_handle, true);
            return;
        } else {
            ESP_LOGI(TAG, "  ❌ Response not valid ELM327, continuing detection");
        }
    }
    
    // Process the response normally for other states
    process_elm327_response(data, data_len);
}

int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg) {
    ESP_LOGI(TAG, "📖 READ CALLBACK");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Error status: %d", error->status);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    if (error->status != 0) {
        ESP_LOGE(TAG, "❌ Read error: %d", error->status);
        return 0;
    }
    
    if (attr && attr->om) {
        uint16_t data_len = OS_MBUF_PKTLEN(attr->om);
        ESP_LOGI(TAG, "  Data length: %d bytes", data_len);
        ESP_LOGI(TAG, "  Attribute handle: %d", attr->handle);
        
        uint8_t data[MAX_RESPONSE_SIZE];
        if (data_len > MAX_RESPONSE_SIZE - 1) {
            data_len = MAX_RESPONSE_SIZE - 1;
        }
        
        os_mbuf_copydata(attr->om, 0, data_len, data);
        data[data_len] = '\0';
        
        log_raw_data("📥 READ DATA", data, data_len);
        
        response_count++;
        
        if (current_state == ELM327_STATE_SMART_DETECTING) {
            ESP_LOGI(TAG, "🧠 SMART DETECTION MODE - READ RESPONSE");
            ESP_LOGI(TAG, "  Response from read handle: %d", attr->handle);
            
            // Find which characteristic this read response came from
            const char *char_name = "UNKNOWN";
            for (int i = 0; i < current_device.char_count; i++) {
                if (current_device.characteristics[i].handle == attr->handle) {
                    char_name = current_device.characteristics[i].uuid_str;
                    break;
                }
            }
            ESP_LOGI(TAG, "  Characteristic: %s", char_name);
            
            char response[MAX_RESPONSE_SIZE];
            int copy_len = (data_len < MAX_RESPONSE_SIZE - 1) ? data_len : MAX_RESPONSE_SIZE - 1;
            memcpy(response, data, copy_len);
            response[copy_len] = '\0';
            
            ESP_LOGI(TAG, "  Response as string: \"%s\"", response);
            
            bool is_elm327 = validate_elm327_response(response, expected_response);
            ESP_LOGI(TAG, "  🎯 Read validation result: %s", is_elm327 ? "✅ VALID ELM327" : "❌ NOT ELM327");
            
            if (is_elm327) {
                ESP_LOGI(TAG, "🎉 SMART DETECTION SUCCESS VIA READ!");
                
                // Stop timers
                if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
                    xTimerStop(smart_detection_timer, 0);
                }
                if (response_timer && xTimerIsTimerActive(response_timer)) {
                    xTimerStop(response_timer, 0);
                }
                
                // Record working characteristics (similar to notification path)
                int working_write_index = current_device.current_write_test - 1;
                if (working_write_index >= 0 && working_write_index < current_device.char_count) {
                    current_device.working_write_handle = current_device.characteristics[working_write_index].handle;
                    ESP_LOGI(TAG, "  📤 Working write handle: %d (%s)", 
                             current_device.working_write_handle,
                             current_device.characteristics[working_write_index].uuid_str);
                }
                
                // In this case, responses come via read, not notify
                current_device.working_notify_handle = 0;
                current_device.working_read_handle = attr->handle;
                ESP_LOGI(TAG, "  📖 Working read handle: %d (%s)", current_device.working_read_handle, char_name);
                
                current_device.detection_complete = true;
                device_validated = true;
                current_state = ELM327_STATE_READY;
                ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
                
                ESP_LOGI(TAG, "✅ SMART DETECTION COMPLETE - ELM327 VALIDATED VIA READ");
                ble_set_elm327_validated(current_device.conn_handle, true);
                return 0;
            }
        }
        
        process_elm327_response(data, data_len);
    } else {
        ESP_LOGW(TAG, "⚠️ No data in read callback");
    }
    
    return 0;
}

static void process_elm327_response(const uint8_t *data, uint16_t len) {
    ESP_LOGI(TAG, "🔄 PROCESSING ELM327 RESPONSE");
    ESP_LOGI(TAG, "  Data length: %d bytes", len);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    // Convert to string for easier processing
    char response[MAX_RESPONSE_SIZE];
    int copy_len = (len < MAX_RESPONSE_SIZE - 1) ? len : MAX_RESPONSE_SIZE - 1;
    memcpy(response, data, copy_len);
    response[copy_len] = '\0';
    
    ESP_LOGI(TAG, "  Response as string: \"%s\"", response);
    
    if (current_state == ELM327_STATE_INITIALIZING) {
        ESP_LOGI(TAG, "🔧 DEVICE INITIALIZATION MODE");
        
        // Stop response timer
        if (response_timer && xTimerIsTimerActive(response_timer)) {
            ESP_LOGI(TAG, "  ⏹️ Stopping response timer");
            xTimerStop(response_timer, 0);
        }
        
        waiting_for_response = false;
        
        // Track ELM327 command for state-aware parsing
        ESP_LOGI(TAG, "  📝 Tracking ELM327 command for OBD2 parser");
        
        ESP_LOGI(TAG, "  ➡️ Sending next initialization command");
        send_next_init_command();
        
    } else if (current_state == ELM327_STATE_READY) {
        ESP_LOGI(TAG, "📡 OPERATIONAL MODE - OBD2 RESPONSE");
        
        // Forward to OBD2 module for parsing
        ESP_LOGI(TAG, "  📤 Forwarding to OBD2 parser");
        obd2_parse_response(data, len);
        
    } else {
        ESP_LOGW(TAG, "⚠️ Unexpected response in state: %s", get_state_name(current_state));
        ESP_LOGW(TAG, "  Response: \"%s\"", response);
    }
}

static bool validate_elm327_response(const char *response, const char *expected) {
    ESP_LOGI(TAG, "🔍 VALIDATING ELM327 RESPONSE");
    ESP_LOGI(TAG, "  Response: \"%s\"", response);
    ESP_LOGI(TAG, "  Expected contains: \"%s\"", expected);
    
    if (!response || !expected) {
        ESP_LOGW(TAG, "  ❌ NULL input parameters");
        return false;
    }
    
    // Convert to uppercase for comparison
    char upper_response[MAX_RESPONSE_SIZE];
    char upper_expected[64];
    
    strncpy(upper_response, response, sizeof(upper_response) - 1);
    upper_response[sizeof(upper_response) - 1] = '\0';
    
    strncpy(upper_expected, expected, sizeof(upper_expected) - 1);
    upper_expected[sizeof(upper_expected) - 1] = '\0';
    
    for (int i = 0; upper_response[i]; i++) {
        upper_response[i] = toupper((unsigned char)upper_response[i]);
    }
    
    for (int i = 0; upper_expected[i]; i++) {
        upper_expected[i] = toupper((unsigned char)upper_expected[i]);
    }
    
    ESP_LOGI(TAG, "  Uppercase response: \"%s\"", upper_response);
    ESP_LOGI(TAG, "  Uppercase expected: \"%s\"", upper_expected);
    
    // Check if expected string is contained in response
    bool found = strstr(upper_response, upper_expected) != NULL;
    ESP_LOGI(TAG, "  Contains check: %s", found ? "✅ FOUND" : "❌ NOT FOUND");
    
    // Additional validation: look for common ELM327 indicators
    if (!found) {
        ESP_LOGI(TAG, "  🔍 Checking for alternative ELM327 indicators...");
        
        if (strstr(upper_response, "ELM") != NULL) {
            ESP_LOGI(TAG, "    ✅ Found 'ELM' in response");
            found = true;
        } else if (strstr(upper_response, "327") != NULL) {
            ESP_LOGI(TAG, "    ✅ Found '327' in response");
            found = true;
        } else if (strstr(upper_response, "OK") != NULL && strlen(response) < 10) {
            ESP_LOGI(TAG, "    ✅ Found 'OK' response (might be ELM327)");
            found = true;
        } else if (strstr(upper_response, ">") != NULL) {
            ESP_LOGI(TAG, "    ✅ Found prompt character (ELM327 style)");
            found = true;
        }
    }
    
    ESP_LOGI(TAG, "  🎯 Final validation result: %s", found ? "✅ VALID ELM327" : "❌ NOT ELM327");
    return found;
}

static void response_timeout_callback(TimerHandle_t timer) {
    ESP_LOGW(TAG, "⏰ RESPONSE TIMEOUT CALLBACK");
    ESP_LOGW(TAG, "  Current state: %s", get_state_name(current_state));
    
    if (current_state == ELM327_STATE_SMART_DETECTING) {
        ESP_LOGI(TAG, "🧠 SMART DETECTION TIMEOUT - TRYING NEXT CHARACTERISTIC");
        waiting_for_response = false;
        try_next_write_characteristic();
    } else if (current_state == ELM327_STATE_INITIALIZING) {
        ESP_LOGE(TAG, "❌ Initialization timeout");
        current_state = ELM327_STATE_ERROR;
        ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    }
}

static void smart_detection_timeout_callback(TimerHandle_t timer) {
    ESP_LOGE(TAG, "⏰ SMART DETECTION GLOBAL TIMEOUT");
    ESP_LOGE(TAG, "  No valid ELM327 response within %d ms", SMART_DETECTION_TIMEOUT_MS);
    ESP_LOGE(TAG, "  Device does not appear to be ELM327 compatible");
    
    current_state = ELM327_STATE_ERROR;
    waiting_for_response = false;
    
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    ESP_LOGE(TAG, "❌ SMART DETECTION FAILED - Not an ELM327 device");
    
    ble_set_elm327_validated(current_device.conn_handle, false);
}

void elm327_connect_final(void *device_info) {
    ESP_LOGI(TAG, "🎉 ESTABLISHING FINAL ELM327 CONNECTION");
    ESP_LOGI(TAG, "  Using previously detected characteristics:");
    ESP_LOGI(TAG, "    Write handle: %d", current_device.working_write_handle);
    ESP_LOGI(TAG, "    Notify handle: %d", current_device.working_notify_handle);
    ESP_LOGI(TAG, "    Read handle: %d", current_device.working_read_handle);
    
    if (!current_device.detection_complete) {
        ESP_LOGE(TAG, "❌ Smart detection not complete");
        return;
    }
    
    // Device is already connected and validated, start initialization
    ESP_LOGI(TAG, "🔧 Starting ELM327 initialization sequence");
    start_elm327_initialization();
}

static void start_elm327_initialization(void) {
    ESP_LOGI(TAG, "🔧 STARTING ELM327 INITIALIZATION SEQUENCE");
    
    current_state = ELM327_STATE_INITIALIZING;
    validation_step = 0;
    
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    ESP_LOGI(TAG, "  ⏳ Waiting %d ms for device to be ready...", ELM327_INIT_DELAY_MS);
    
    // Wait a bit for the device to be ready
    vTaskDelay(pdMS_TO_TICKS(ELM327_INIT_DELAY_MS));
    
    ESP_LOGI(TAG, "✅ Starting initialization command sequence");
    send_next_init_command();
}

static void send_next_init_command(void) {
    ESP_LOGI(TAG, "📤 SENDING NEXT INITIALIZATION COMMAND");
    ESP_LOGI(TAG, "  Command step: %d", validation_step);
    
    if (validation_step >= sizeof(init_commands)/sizeof(init_commands[0]) - 1 || 
        init_commands[validation_step] == NULL) {
        
        ESP_LOGI(TAG, "🎉 INITIALIZATION SEQUENCE COMPLETE");
        ESP_LOGI(TAG, "  All commands sent successfully");
        
        current_state = ELM327_STATE_READY;
        waiting_for_response = false;
        
        ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
        ESP_LOGI(TAG, "✅ ELM327 is ready for OBD2 operations");
        return;
    }
    
    const char *cmd = init_commands[validation_step];
    ESP_LOGI(TAG, "  📋 Command %d: \"%s\"", validation_step + 1, 
             cmd ? cmd : "NULL");
    
    if (!cmd) {
        ESP_LOGE(TAG, "❌ NULL command in initialization sequence");
        current_state = ELM327_STATE_ERROR;
        ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
        return;
    }
    
    // Track command for OBD2 parser state
    ESP_LOGI(TAG, "  📝 Tracking command for OBD2 state-aware parsing");
    obd2_track_elm327_command(cmd);
    
    esp_err_t ret = ble_write_characteristic(current_device.conn_handle,
                                           current_device.working_write_handle,
                                           (const uint8_t*)cmd, strlen(cmd));
    
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Command sent successfully");
        waiting_for_response = true;
        command_count++;
        validation_step++;
        
        ESP_LOGI(TAG, "⏱️ Starting response timeout timer");
        xTimerStart(response_timer, 0);
    } else {
        ESP_LOGE(TAG, "❌ Failed to send command: %s", esp_err_to_name(ret));
        current_state = ELM327_STATE_ERROR;
        ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    }
}

esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    ESP_LOGI(TAG, "📤 SENDING ELM327 COMMAND");
    ESP_LOGI(TAG, "  Command: \"%.*s\"", len, cmd);
    ESP_LOGI(TAG, "  Length: %d bytes", len);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    if (current_state != ELM327_STATE_READY) {
        ESP_LOGE(TAG, "❌ ELM327 not ready for commands");
        ESP_LOGE(TAG, "  Current state: %s", get_state_name(current_state));
        return ESP_ERR_INVALID_STATE;
    }
    
    if (current_device.conn_handle == 0 || current_device.working_write_handle == 0) {
        ESP_LOGE(TAG, "❌ Invalid device handles");
        ESP_LOGE(TAG, "  Connection handle: %d", current_device.conn_handle);
        ESP_LOGE(TAG, "  Write handle: %d", current_device.working_write_handle);
        return ESP_ERR_INVALID_STATE;
    }
    
    // Track command for OBD2 parser state
    ESP_LOGI(TAG, "📝 Tracking command for OBD2 state-aware parsing");
    obd2_track_elm327_command(cmd);
    
    esp_err_t ret = ble_write_characteristic(current_device.conn_handle,
                                           current_device.working_write_handle,
                                           (const uint8_t*)cmd, len);
    
    if (ret == ESP_OK) {
        command_count++;
        ESP_LOGI(TAG, "✅ Command sent successfully");
        ESP_LOGI(TAG, "📊 Total commands sent: %d", command_count);
    } else {
        ESP_LOGE(TAG, "❌ Failed to send command: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

// Legacy functions for compatibility
void send_manual_ati_command(void) {
    ESP_LOGI(TAG, "🔄 LEGACY MANUAL ATI - REDIRECTED TO SMART DETECTION");
    start_smart_detection();
}

void auto_response_timeout_task(void *param) {
    ESP_LOGI(TAG, "🔄 LEGACY AUTO TIMEOUT - REDIRECTED TO SMART DETECTION");
    start_smart_detection();
}

void manual_ati_timeout_task(void *param) {
    ESP_LOGI(TAG, "🔄 LEGACY MANUAL TIMEOUT - REDIRECTED TO SMART DETECTION");
    smart_detection_timeout_callback(NULL);
}

// Data callback for forwarding parsed OBD2 data
void elm327_data_cb(const uint8_t *data, uint16_t len) {
    ESP_LOGI(TAG, "📊 ELM327 DATA CALLBACK");
    ESP_LOGI(TAG, "  Data length: %d bytes", len);
    
    // This would typically forward parsed data to the application
    // For now, just log it
    log_raw_data("📈 PARSED OBD2 DATA", data, len);
}