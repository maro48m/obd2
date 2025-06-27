#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "ble.h"
#include "obd2.h"
#include "elm327.h"

#define TAG "ELM327"
#define ATI_CMD "ATI\r"          // Identification - best for connectivity testing
#define ATZ_CMD "ATZ\r"          // Reset - use later for initialization
#define RESPONSE_TIMEOUT_MS 3000 // Reduced timeout to prevent long waits
#define MAX_ATI_RETRIES 2        // Reduced retries to speed up discovery
#define RESPONSE_BUFFER_SIZE 256

typedef struct {
    uint16_t conn_handle;
    uint16_t write_char_handle;
    uint16_t notify_char_handle;
    uint16_t read_char_handle;
    bool is_testing;
    bool notifications_enabled;
    int retry_count;
    bool waiting_for_response;
    TaskHandle_t timeout_task;
    bool initialized;  // Track if ELM327 is properly initialized
} elm327_device_t;

// FIXED: Match the EXACT struct from ble.c
typedef struct {
    ble_addr_t addr;
    int8_t rssi;
    bool is_elm327;
    uint16_t conn_handle;
    uint16_t service_handle;
    
    // Legacy interface for compatibility
    uint16_t write_char_handle;
    uint16_t notify_char_handle;
    uint16_t read_char_handle;
    
    // Primary characteristics (from main service)
    uint16_t primary_write_handle;
    uint16_t primary_notify_handle;
    uint16_t primary_read_handle;
    
    // Fallback characteristics (from any service)
    uint16_t fallback_write_handle;
    uint16_t fallback_notify_handle;
    uint16_t fallback_read_handle;
    
    // Service context tracking
    bool main_service_found;
    uint16_t main_service_start;
    uint16_t main_service_end;
} discovered_device_t;

static elm327_device_t current_device;
static elm327_device_t connected_device;
static bool is_elm327_connected = false;
static char response_buffer[RESPONSE_BUFFER_SIZE];
static int response_length = 0;

// Forward declarations for static (internal) functions
static void timeout_task(void *param);
static void send_test_command(void);
static void setup_notifications(void);
static void cleanup_timeout_task(void);

static void cleanup_timeout_task(void) {
    if (current_device.timeout_task) {
        vTaskDelete(current_device.timeout_task);
        current_device.timeout_task = NULL;
    }
}

static void timeout_task(void *param) {
    // Simple timeout - just wait for the timeout period
    vTaskDelay(pdMS_TO_TICKS(RESPONSE_TIMEOUT_MS));
    
    // Check if we're still waiting for response
    if (current_device.waiting_for_response) {
        ESP_LOGW(TAG, "Response timeout - device not responding after %d ms", RESPONSE_TIMEOUT_MS);
        current_device.waiting_for_response = false;
        
        // Try next retry or fail
        if (current_device.retry_count < MAX_ATI_RETRIES) {
            current_device.retry_count++;
            ESP_LOGI(TAG, "Retrying test command (attempt %d/%d)", 
                     current_device.retry_count + 1, MAX_ATI_RETRIES + 1);
            
            // Clean up this task before retry
            current_device.timeout_task = NULL;
            
            // Wait before retry and send command
            vTaskDelay(pdMS_TO_TICKS(1000));
            send_test_command();
        } else {
            ESP_LOGW(TAG, "Max retries reached - marking device as not ELM327");
            current_device.timeout_task = NULL;
            ble_set_elm327_validated(current_device.conn_handle, false);
        }
    } else {
        // Response was received, just clean up
        ESP_LOGI(TAG, "Timeout task cleaned up - response received");
        current_device.timeout_task = NULL;
    }
    
    // Task will delete itself
    vTaskDelete(NULL);
}

static void send_test_command(void) {
    if (current_device.write_char_handle == 0) {
        ESP_LOGE(TAG, "No write characteristic available");
        ble_set_elm327_validated(current_device.conn_handle, false);
        return;
    }
    
    // Clear response buffer
    memset(response_buffer, 0, sizeof(response_buffer));
    response_length = 0;
    
    // Use ATI for connectivity testing - it's designed for this purpose
    const char *cmd = ATI_CMD;
    int cmd_len = strlen(cmd);
    
    ESP_LOGI(TAG, "Sending ATI connectivity test (attempt %d/%d)", 
             current_device.retry_count + 1, MAX_ATI_RETRIES + 1);
    
    esp_err_t ret = ble_write_characteristic(current_device.conn_handle, 
                                           current_device.write_char_handle,
                                           (const uint8_t *)cmd, cmd_len);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send ATI command: %s", esp_err_to_name(ret));
        ble_set_elm327_validated(current_device.conn_handle, false);
        return;
    }
    
    ESP_LOGI(TAG, "Sent ATI command for connectivity test");
    current_device.waiting_for_response = true;
    
    // If no notify characteristic, try reading response from read characteristic
    if (current_device.notify_char_handle == 0 && current_device.read_char_handle != 0) {
        ESP_LOGI(TAG, "No notify characteristic - will read response from read characteristic");
        // Wait a bit for device to process command, then read
        vTaskDelay(pdMS_TO_TICKS(500)); // Increased delay for real devices
        
        esp_err_t read_ret = ble_read_characteristic(current_device.conn_handle, 
                                                   current_device.read_char_handle);
        if (read_ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to read response: %s", esp_err_to_name(read_ret));
        } else {
            ESP_LOGI(TAG, "Reading response from read characteristic handle %d", 
                     current_device.read_char_handle);
        }
    }
    
    // Clean up any existing timeout task
    cleanup_timeout_task();
    
    // Create simplified timeout task (no BLE operations to avoid stack overflow)
    BaseType_t task_created = xTaskCreate(
        timeout_task,
        "elm327_timeout",
        2048,  // Sufficient stack for simplified timeout task
        NULL,
        5,     // Priority
        &current_device.timeout_task
    );
    
    if (task_created != pdPASS) {
        ESP_LOGE(TAG, "Failed to create timeout task");
        current_device.waiting_for_response = false;
        ble_set_elm327_validated(current_device.conn_handle, false);
    }
}

static void setup_notifications(void) {
    if (current_device.notify_char_handle != 0) {
        esp_err_t ret = ble_enable_notifications(current_device.conn_handle, 
                                               current_device.notify_char_handle);
        if (ret == ESP_OK) {
            current_device.notifications_enabled = true;
            ESP_LOGI(TAG, "Notifications enabled for characteristic %d", 
                     current_device.notify_char_handle);
        } else {
            ESP_LOGW(TAG, "Failed to enable notifications: %s", esp_err_to_name(ret));
        }
    } else {
        ESP_LOGW(TAG, "No notify characteristic available");
    }
}

void elm327_test_device(uint16_t conn_handle, void *device_info) {
    // Cast to the correct struct that matches ble.c
    discovered_device_t *device = (discovered_device_t *)device_info;
    
    ESP_LOGI(TAG, "Testing device for ELM327 compatibility");
    ESP_LOGI(TAG, "Device characteristics: write=%d, notify=%d, read=%d",
             device->write_char_handle, device->notify_char_handle, device->read_char_handle);
    
    // Validation: Check if handles are valid
    if (device->write_char_handle == 0) {
        ESP_LOGE(TAG, "CRITICAL: BLE module passed invalid write handle!");
        ESP_LOGE(TAG, "Expected handles from BLE logs: write=13, notify=10, read=3");
        ESP_LOGE(TAG, "Received handles: write=%d, notify=%d, read=%d", 
                 device->write_char_handle, device->notify_char_handle, device->read_char_handle);
        ble_set_elm327_validated(conn_handle, false);
        return;
    }
    
    // Clean up any previous timeout task
    cleanup_timeout_task();
    
    // Setup current device for testing
    current_device.conn_handle = conn_handle;
    current_device.write_char_handle = device->write_char_handle;
    current_device.notify_char_handle = device->notify_char_handle;
    current_device.read_char_handle = device->read_char_handle;
    current_device.is_testing = true;
    current_device.notifications_enabled = false;
    current_device.retry_count = 0;
    current_device.waiting_for_response = false;
    current_device.timeout_task = NULL;
    current_device.initialized = false;
    
    ESP_LOGI(TAG, "Using handles: write=%d, notify=%d, read=%d", 
             current_device.write_char_handle, 
             current_device.notify_char_handle,
             current_device.read_char_handle);
    
    // Setup notifications first
    setup_notifications();
    
    // Wait a bit for notifications to be enabled
    vTaskDelay(pdMS_TO_TICKS(200));
    
    // Send test command
    send_test_command();
}

void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle, 
                               struct os_mbuf *om) {
    char temp_buffer[RESPONSE_BUFFER_SIZE];
    uint16_t len = OS_MBUF_PKTLEN(om);
    
    if (len >= RESPONSE_BUFFER_SIZE) {
        len = RESPONSE_BUFFER_SIZE - 1;
    }
    
    // Copy data from mbuf
    os_mbuf_copydata(om, 0, len, temp_buffer);
    temp_buffer[len] = '\0';
    
    ESP_LOGI(TAG, "Received notification: '%s' (len=%d) on handle=%d", temp_buffer, len, attr_handle);
    
    // Log hex dump for debugging real device responses
    if (len > 0) {
        char hex_str[256];
        int hex_pos = 0;
        for (int i = 0; i < len && hex_pos < sizeof(hex_str) - 3; i++) {
            hex_pos += snprintf(hex_str + hex_pos, sizeof(hex_str) - hex_pos, "%02X ", temp_buffer[i]);
        }
        ESP_LOGI(TAG, "Notification hex: %s", hex_str);
    }
    
    // Handle based on current state
    if (is_elm327_connected && conn_handle == connected_device.conn_handle) {
        // Normal operation - forward to OBD2 parser
        ESP_LOGI(TAG, "Processing notification during normal operation");
        elm327_data_cb((const uint8_t *)temp_buffer, len);
        return;
    }
    
    if (current_device.is_testing && conn_handle == current_device.conn_handle) {
        // Testing phase - accumulate response
        ESP_LOGI(TAG, "Processing notification during testing phase");
        
        // Accumulate response data
        int available_space = sizeof(response_buffer) - response_length - 1;
        if (len <= available_space) {
            memcpy(response_buffer + response_length, temp_buffer, len);
            response_length += len;
            response_buffer[response_length] = '\0';
        }
        
        // Check if we have a complete response (more robust detection)
        bool complete_response = (strchr(response_buffer, '>') != NULL) ||
                               (strstr(response_buffer, "ELM327") != NULL) ||
                               (strstr(response_buffer, "ELM 327") != NULL) ||
                               (strstr(response_buffer, "elm327") != NULL) ||
                               (strstr(response_buffer, "OK") != NULL) ||
                               (strstr(response_buffer, "NO DATA") != NULL) ||
                               (strstr(response_buffer, "ERROR") != NULL) ||
                               (strstr(response_buffer, "?") != NULL);
        
        if (complete_response && current_device.waiting_for_response) {
            ESP_LOGI(TAG, "Complete response received: '%s'", response_buffer);
            current_device.waiting_for_response = false;
            cleanup_timeout_task(); // Stop timeout task
            elm327_validate_response((const uint8_t *)response_buffer, response_length);
        }
        
        return;
    }
    
    ESP_LOGI(TAG, "Notification received outside active context");
}

int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg) {
    if (error->status != 0) {
        ESP_LOGE(TAG, "Read error: %d", error->status);
        return 0;
    }
    
    char temp_buffer[RESPONSE_BUFFER_SIZE];
    uint16_t len = OS_MBUF_PKTLEN(attr->om);
    
    if (len >= RESPONSE_BUFFER_SIZE) {
        len = RESPONSE_BUFFER_SIZE - 1;
    }
    
    os_mbuf_copydata(attr->om, 0, len, temp_buffer);
    temp_buffer[len] = '\0';
    
    ESP_LOGI(TAG, "Read response: '%s' (len=%d)", temp_buffer, len);
    
    // Log hex dump for debugging real device responses
    if (len > 0) {
        char hex_str[256];
        int hex_pos = 0;
        for (int i = 0; i < len && hex_pos < sizeof(hex_str) - 3; i++) {
            hex_pos += snprintf(hex_str + hex_pos, sizeof(hex_str) - hex_pos, "%02X ", temp_buffer[i]);
        }
        ESP_LOGI(TAG, "Read response hex: %s", hex_str);
    }
    
    if (current_device.is_testing && conn_handle == current_device.conn_handle) {
        // Testing phase - process read response
        ESP_LOGI(TAG, "Processing read response during testing phase");
        
        // Accumulate response data (same as notification handling)
        int available_space = sizeof(response_buffer) - response_length - 1;
        if (len <= available_space) {
            memcpy(response_buffer + response_length, temp_buffer, len);
            response_length += len;
            response_buffer[response_length] = '\0';
        }
        
        // Check if we have a complete response
        bool complete_response = (strchr(response_buffer, '>') != NULL) ||
                               (strstr(response_buffer, "ELM327") != NULL) ||
                               (strstr(response_buffer, "ELM 327") != NULL) ||
                               (strstr(response_buffer, "elm327") != NULL) ||
                               (strstr(response_buffer, "OK") != NULL) ||
                               (strstr(response_buffer, "NO DATA") != NULL) ||
                               (strstr(response_buffer, "ERROR") != NULL) ||
                               (strstr(response_buffer, "?") != NULL);
        
        if (complete_response && current_device.waiting_for_response) {
            ESP_LOGI(TAG, "Complete response received via read: '%s'", response_buffer);
            current_device.waiting_for_response = false;
            cleanup_timeout_task(); // Stop timeout task
            elm327_validate_response((const uint8_t *)response_buffer, response_length);
        } else if (current_device.waiting_for_response) {
            ESP_LOGI(TAG, "Partial response via read: '%s' - waiting for more", response_buffer);
        }
    } else if (is_elm327_connected && conn_handle == connected_device.conn_handle) {
        // Normal operation - forward to OBD2 parser
        elm327_data_cb((const uint8_t *)temp_buffer, len);
    }
    
    return 0;
}

void elm327_data_cb(const uint8_t *data, uint16_t len) {
    char buf[RESPONSE_BUFFER_SIZE];
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    memcpy(buf, data, len);
    buf[len] = '\0';
    
    ESP_LOGI(TAG, "ELM327 Data received: '%s' (len=%d)", buf, len);
    
    // Forward to OBD2 parser for processing
    obd2_parse_response(data, len);
}

bool elm327_validate_response(const uint8_t *data, uint16_t len) {
    if (data == NULL || len == 0) {
        ESP_LOGW(TAG, "Empty response received");
        return false;
    }
    
    char response[RESPONSE_BUFFER_SIZE];
    if (len >= sizeof(response)) {
        len = sizeof(response) - 1;
    }
    memcpy(response, data, len);
    response[len] = '\0';
    
    // Remove leading/trailing whitespace and control characters
    char *start = response;
    while (*start && (*start == ' ' || *start == '\r' || *start == '\n' || *start == '\t' || *start == '>')) {
        start++;
    }
    
    char *end = start + strlen(start) - 1;
    while (end > start && (*end == ' ' || *end == '\r' || *end == '\n' || *end == '\t' || *end == '>')) {
        *end = '\0';
        end--;
    }
    
    ESP_LOGI(TAG, "Validating ATI response: '%s'", start);
    
    // Check for ELM327 identification strings (case insensitive)
    char upper_response[RESPONSE_BUFFER_SIZE];
    for (int i = 0; start[i] && i < sizeof(upper_response) - 1; i++) {
        upper_response[i] = toupper(start[i]);
    }
    upper_response[strlen(start)] = '\0';
    
    bool is_elm327 = (strstr(upper_response, "ELM327") != NULL) || 
                     (strstr(upper_response, "ELM 327") != NULL);
    
    // Also accept responses that look like version strings
    bool looks_like_version = (strstr(upper_response, "V1.") != NULL) ||
                             (strstr(upper_response, "V2.") != NULL) ||
                             (strstr(upper_response, "VERSION") != NULL);
    
    if (is_elm327 || looks_like_version) {
        ESP_LOGI(TAG, "✓ ELM327 device validated successfully with ATI response!");
        
        // Clean up timeout task
        cleanup_timeout_task();
        current_device.waiting_for_response = false;
        
        // Save as connected device but DON'T initialize yet
        connected_device = current_device;
        connected_device.is_testing = false;
        connected_device.timeout_task = NULL;
        connected_device.initialized = false;  // Will be set true after initialization
        is_elm327_connected = false; // Keep false until final connection
        
        ESP_LOGI(TAG, "Device characteristics during testing: write=%d, notify=%d, read=%d",
                 connected_device.write_char_handle, 
                 connected_device.notify_char_handle,
                 connected_device.read_char_handle);
        
        // Notify BLE module that this device is ELM327
        ble_set_elm327_validated(current_device.conn_handle, true);
        
        return true;
    } else {
        ESP_LOGW(TAG, "✗ Response does not indicate ELM327 device: '%s'", start);
        
        // Check for error responses
        if (strstr(upper_response, "NO DATA") || strstr(upper_response, "ERROR") || 
            strstr(upper_response, "UNABLE") || strstr(upper_response, "?")) {
            ESP_LOGW(TAG, "Device returned error to ATI command - not ELM327 compatible");
            return false;
        }
        
        return false;
    }
}

void elm327_connect_final(void *device_info) {
    // Cast to the correct struct that matches ble.c  
    discovered_device_t *device = (discovered_device_t *)device_info;
    
    ESP_LOGI(TAG, "Final connection to ELM327 device established");
    
    // Clean up any remaining timeout tasks
    cleanup_timeout_task();
    
    // Use discovered handles
    uint16_t write_handle = device->write_char_handle;
    uint16_t notify_handle = device->notify_char_handle;
    uint16_t read_handle = device->read_char_handle;
    
    ESP_LOGI(TAG, "Using DISCOVERED characteristics: write=%d, notify=%d, read=%d",
             write_handle, notify_handle, read_handle);
    
    // Validate that we have the required handles
    if (write_handle == 0) {
        ESP_LOGE(TAG, "ERROR: No write characteristic discovered! Cannot communicate with ELM327");
        elm327_disconnect();
        return;
    }
    
    // Setup connected device for normal operation
    connected_device.conn_handle = device->conn_handle;
    connected_device.write_char_handle = write_handle;
    connected_device.notify_char_handle = notify_handle;
    connected_device.read_char_handle = read_handle;
    connected_device.is_testing = false;
    connected_device.notifications_enabled = false;
    connected_device.waiting_for_response = false;
    connected_device.timeout_task = NULL;
    connected_device.initialized = false;  // Will be set true after initialization
    
    is_elm327_connected = true;
    
    ESP_LOGI(TAG, "Starting ELM327 initialization for normal operation");
    
    // Setup notifications if available
    if (connected_device.notify_char_handle != 0) {
        esp_err_t ret = ble_enable_notifications(connected_device.conn_handle, 
                                               connected_device.notify_char_handle);
        if (ret == ESP_OK) {
            connected_device.notifications_enabled = true;
            ESP_LOGI(TAG, "Notifications enabled on discovered handle %d", 
                     connected_device.notify_char_handle);
        } else {
            ESP_LOGW(TAG, "Failed to enable notifications on discovered handle %d", 
                     connected_device.notify_char_handle);
        }
    }
    
    // Wait a bit for notifications to be set up
    vTaskDelay(pdMS_TO_TICKS(500));
    
    // Initialize ELM327 with basic commands
    ESP_LOGI(TAG, "Sending initialization commands to discovered write handle %d", 
             connected_device.write_char_handle);
    elm327_initialize_device();
}

void elm327_initialize_device(void) {
    ESP_LOGI(TAG, "Initializing ELM327 device with basic commands");
    
    // Send initialization commands with delays
    // NOW we use ATZ for reset during initialization, not testing
    const char *init_commands[] = {
        "ATZ\r",      // Reset - now used for initialization only
        "ATE0\r",     // Echo off - Important!
        "ATL0\r",     // Line feeds off
        "ATS0\r",     // Spaces off - Important! Responses will be like "410C1234" not "41 0C 12 34"
        "ATH1\r",     // Headers on (optional, provides more info)
        "ATSP0\r"     // Auto protocol
    };
    
    const int num_commands = sizeof(init_commands) / sizeof(init_commands[0]);
    
    for (int i = 0; i < num_commands; i++) {
        vTaskDelay(pdMS_TO_TICKS(800)); // Longer delay between commands
        
        esp_err_t ret = ble_write_characteristic(connected_device.conn_handle,
                                               connected_device.write_char_handle,
                                               (const uint8_t *)init_commands[i],
                                               strlen(init_commands[i]));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to send init command %d (%s): %s", 
                     i, init_commands[i], esp_err_to_name(ret));
        } else {
            ESP_LOGI(TAG, "Sent init command %d: %s", i, init_commands[i]);
        }
        
        // Read response if no notifications
        if (connected_device.notify_char_handle == 0 && connected_device.read_char_handle != 0) {
            vTaskDelay(pdMS_TO_TICKS(300));
            ble_read_characteristic(connected_device.conn_handle, connected_device.read_char_handle);
        }
    }
    
    // Mark as fully initialized
    connected_device.initialized = true;
    ESP_LOGI(TAG, "ELM327 initialization complete - device ready for PID requests");
}

esp_err_t elm327_init(void) {
    ESP_LOGI(TAG, "Initializing ELM327 module");
    
    // Initialize device structures
    memset(&current_device, 0, sizeof(current_device));
    memset(&connected_device, 0, sizeof(connected_device));
    memset(response_buffer, 0, sizeof(response_buffer));
    response_length = 0;
    is_elm327_connected = false;
    
    return ESP_OK;
}

esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    if (!is_elm327_connected) {
        ESP_LOGW(TAG, "ELM327 not connected, cannot send command");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (!connected_device.initialized) {
        ESP_LOGW(TAG, "ELM327 not fully initialized, cannot send command yet");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (connected_device.write_char_handle == 0) {
        ESP_LOGE(TAG, "No write characteristic available");
        return ESP_ERR_INVALID_STATE;
    }
    
    esp_err_t ret = ble_write_characteristic(connected_device.conn_handle,
                                           connected_device.write_char_handle,
                                           (const uint8_t *)cmd, len);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send command: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI(TAG, "Sent ELM327 command: %.*s", len, cmd);
    
    // If no notify characteristic, read response from read characteristic
    if (connected_device.notify_char_handle == 0 && connected_device.read_char_handle != 0) {
        ESP_LOGI(TAG, "No notify - reading response from read characteristic");
        // Wait a bit for device to process command, then read
        vTaskDelay(pdMS_TO_TICKS(300));
        
        esp_err_t read_ret = ble_read_characteristic(connected_device.conn_handle, 
                                                   connected_device.read_char_handle);
        if (read_ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to read response: %s", esp_err_to_name(read_ret));
        }
    }
    
    return ESP_OK;
}

bool elm327_is_connected(void) {
    return is_elm327_connected && connected_device.initialized;
}

void elm327_disconnect(void) {
    ESP_LOGI(TAG, "Disconnecting from ELM327 device");
    
    // Mark as disconnected
    is_elm327_connected = false;
    
    // Clean up any timeout tasks
    cleanup_timeout_task();
    
    // Clear device information
    memset(&connected_device, 0, sizeof(connected_device));
    memset(&current_device, 0, sizeof(current_device));
    memset(response_buffer, 0, sizeof(response_buffer));
    response_length = 0;
    
    ESP_LOGI(TAG, "ELM327 disconnection cleanup complete");
}