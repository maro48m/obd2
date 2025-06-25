#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "ble.h"
#include "obd2.h"
#include "elm327.h"

#define TAG "ELM327"
#define ATI_CMD "ATI\r"
#define ATZ_CMD "ATZ\r"
#define RESPONSE_TIMEOUT_MS 3000
#define MAX_ATI_RETRIES 2
#define RESPONSE_BUFFER_SIZE 256

// External debug functions
extern void ble_debug_elm327_connected(const char* name, const char* mac);
extern void ble_debug_error(const char* error);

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

static elm327_device_t current_device;
static elm327_device_t connected_device;
static bool is_elm327_connected = false;
static char response_buffer[RESPONSE_BUFFER_SIZE];
static int response_length = 0;

// Forward declarations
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
    // Wait for timeout period
    vTaskDelay(pdMS_TO_TICKS(RESPONSE_TIMEOUT_MS));
    
    // Check if we're still waiting for response
    if (current_device.waiting_for_response) {
        ESP_LOGW(TAG, "Response timeout - device not responding");
        current_device.waiting_for_response = false;
        
        // Try next retry or fail
        if (current_device.retry_count < MAX_ATI_RETRIES) {
            current_device.retry_count++;
            ESP_LOGI(TAG, "Retrying test command (attempt %d/%d)", 
                     current_device.retry_count + 1, MAX_ATI_RETRIES + 1);
            
            // Clean up this task before retry
            current_device.timeout_task = NULL;
            
            // Wait before retry and send command from this task context
            vTaskDelay(pdMS_TO_TICKS(500));
            send_test_command();
        } else {
            ESP_LOGW(TAG, "Max retries reached - marking device as not ELM327");
            current_device.timeout_task = NULL;
            ble_set_elm327_validated(current_device.conn_handle, false);
        }
    } else {
        // Response was received, just clean up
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
    
    // First try ATZ (reset), then ATI if that fails
    const char *cmd = (current_device.retry_count == 0) ? ATZ_CMD : ATI_CMD;
    int cmd_len = strlen(cmd);
    
    esp_err_t ret = ble_write_characteristic(current_device.conn_handle, 
                                           current_device.write_char_handle,
                                           (const uint8_t *)cmd, cmd_len);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send test command: %s", esp_err_to_name(ret));
        ble_set_elm327_validated(current_device.conn_handle, false);
        return;
    }
    
    ESP_LOGI(TAG, "Sent test command: %s", cmd);
    current_device.waiting_for_response = true;
    
    // CRITICAL: If no notify characteristic, try reading response from read characteristic
    if (current_device.notify_char_handle == 0 && current_device.read_char_handle != 0) {
        ESP_LOGI(TAG, "No notify characteristic - will read response from read characteristic");
        // Wait a bit for device to process command, then read
        vTaskDelay(pdMS_TO_TICKS(300));
        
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
    
    // Create timeout task with sufficient stack
    BaseType_t task_created = xTaskCreate(
        timeout_task,
        "elm327_timeout",
        2048,  // Sufficient stack size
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
    // Cast device_info to get characteristics
    typedef struct {
        ble_addr_t addr;
        int8_t rssi;
        bool is_elm327;
        uint16_t conn_handle;
        uint16_t service_handle;
        char device_name[32];
        uint16_t write_char_handle;
        uint16_t notify_char_handle;
        uint16_t read_char_handle;
    } discovered_device_t;
    
    discovered_device_t *device = (discovered_device_t *)device_info;
    
    ESP_LOGI(TAG, "Testing device '%s' for ELM327 compatibility", 
             device->device_name[0] ? device->device_name : "Unknown");
    ESP_LOGI(TAG, "Device characteristics: write=%d, notify=%d, read=%d",
             device->write_char_handle, device->notify_char_handle, device->read_char_handle);
    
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
        
        // Check if we have a complete response
        bool complete_response = (strchr(response_buffer, '>') != NULL) ||
                               (strstr(response_buffer, "ELM327") != NULL) ||
                               (strstr(response_buffer, "OK") != NULL);
        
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
                               (strstr(response_buffer, "OK") != NULL);
        
        if (complete_response && current_device.waiting_for_response) {
            ESP_LOGI(TAG, "Complete response received via read: '%s'", response_buffer);
            current_device.waiting_for_response = false;
            cleanup_timeout_task(); // Stop timeout task
            elm327_validate_response((const uint8_t *)response_buffer, response_length);
        } else if (current_device.waiting_for_response) {
            // Try reading again if response seems incomplete
            ESP_LOGI(TAG, "Incomplete response, trying to read more...");
            vTaskDelay(pdMS_TO_TICKS(100));
            ble_read_characteristic(current_device.conn_handle, current_device.read_char_handle);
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
    
    ESP_LOGI(TAG, "Validating response: '%s'", start);
    
    // Check for ELM327 identification strings
    bool is_elm327 = (strstr(start, "ELM327") != NULL) || 
                     (strstr(start, "ELM 327") != NULL) ||
                     (strstr(start, "elm327") != NULL);
    
    if (is_elm327) {
        ESP_LOGI(TAG, "ELM327 device validated successfully!");
        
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
        ESP_LOGW(TAG, "Response does not indicate ELM327 device: '%s'", start);
        
        // If we haven't tried reading yet and have a read characteristic, try it
        if (current_device.read_char_handle != 0 && current_device.retry_count == 0) {
            ESP_LOGI(TAG, "Trying to read from characteristic");
            esp_err_t ret = ble_read_characteristic(current_device.conn_handle, 
                                                  current_device.read_char_handle);
            if (ret == ESP_OK) {
                current_device.retry_count++; // Mark as tried
                return false; // Don't fail yet, wait for read response
            }
        }
        
        return false;
    }
}

void elm327_connect_final(void *device_info) {
    // Cast device_info to get characteristics
    typedef struct {
        ble_addr_t addr;
        int8_t rssi;
        bool is_elm327;
        uint16_t conn_handle;
        uint16_t service_handle;
        char device_name[32];
        uint16_t write_char_handle;
        uint16_t notify_char_handle;
        uint16_t read_char_handle;
    } discovered_device_t;
    
    discovered_device_t *device = (discovered_device_t *)device_info;
    
    ESP_LOGI(TAG, "Final connection to ELM327 device '%s' established", 
             device->device_name[0] ? device->device_name : "Unknown");
    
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
        ble_debug_error("No write handle");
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
    const char *init_commands[] = {
        "ATZ\r",      // Reset - this will be tracked by OBD2 parser
        "ATE0\r",     // Echo off - tracked
        "ATL0\r",     // Line feeds off - tracked
        "ATS0\r",     // Spaces off - tracked
        "ATH1\r",     // Headers on - tracked (for better debugging)
        "ATSP0\r"     // Auto protocol - tracked
    };
    
    const int num_commands = sizeof(init_commands) / sizeof(init_commands[0]);
    
    for (int i = 0; i < num_commands; i++) {
        vTaskDelay(pdMS_TO_TICKS(800)); // Longer delay between commands
        
        // FIXED: Track the command before sending
        obd2_track_elm327_command(init_commands[i]);
        
        esp_err_t ret = ble_write_characteristic(connected_device.conn_handle,
                                               connected_device.write_char_handle,
                                               (const uint8_t *)init_commands[i],
                                               strlen(init_commands[i]));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to send init command %d (%s): %s", 
                     i, init_commands[i], esp_err_to_name(ret));
            ble_debug_error("Init command failed");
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
    ESP_LOGI(TAG, "Final ELM327 state after initialization:");
    
    // Update debug display
    ble_debug_elm327_connected("ELM327", "Initialized");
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
    
    // TRACK THE COMMAND for state-aware parsing (only AT commands)
    if (strncmp(cmd, "AT", 2) == 0) {
        obd2_track_elm327_command(cmd);
    }
    
    esp_err_t ret = ble_write_characteristic(connected_device.conn_handle,
                                           connected_device.write_char_handle,
                                           (const uint8_t *)cmd, len);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send command: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI(TAG, "Sent ELM327 command: %.*s", len, cmd);
    
    // CRITICAL: If no notify characteristic, read response from read characteristic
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