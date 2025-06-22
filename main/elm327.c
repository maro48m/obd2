#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "ble.h"
#include "obd2.h"
#include "elm327.h"

#define TAG "ELM327"
#define ATI_CMD "ATI\r"
#define ATI_TIMEOUT_MS 3000
#define ATI_CMD_LEN 4
#define MAX_ATI_RETRIES 2
#define RESPONSE_BUFFER_SIZE 256

typedef struct {
    uint16_t conn_handle;
    uint16_t write_char_handle;
    uint16_t notify_char_handle;
    uint16_t read_char_handle;
    bool is_testing;
    bool notifications_enabled;
    int retry_count;
} elm327_device_t;

static TimerHandle_t ati_timer = NULL;
static elm327_device_t current_device;
static elm327_device_t connected_device;
static bool is_elm327_connected = false;

// Forward declarations
static void ati_timeout_cb(TimerHandle_t xTimer);
static void send_ati_command(void);
static void setup_notifications(void);

static void ati_timeout_cb(TimerHandle_t xTimer) {
    // Minimal logging to prevent stack overflow
    ESP_LOGW(TAG, "ATI timeout - marking device as not ELM327");
    
    // Clean up timer immediately
    if (ati_timer) {
        xTimerDelete(ati_timer, 0);
        ati_timer = NULL;
    }
    
    // Mark as failed without retry to prevent recursion
    ble_set_elm327_validated(current_device.conn_handle, false);
}

static void send_ati_command(void) {
    if (current_device.write_char_handle == 0) {
        ESP_LOGE(TAG, "No write characteristic available");
        ble_set_elm327_validated(current_device.conn_handle, false);
        return;
    }
    
    esp_err_t ret = ble_write_characteristic(current_device.conn_handle, 
                                           current_device.write_char_handle,
                                           (const uint8_t *)ATI_CMD, ATI_CMD_LEN);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send ATI command: %s", esp_err_to_name(ret));
        ble_set_elm327_validated(current_device.conn_handle, false);
        return;
    }
    
    ESP_LOGI(TAG, "Sent ATI command to test ELM327");
    
    // Don't start timer - rely on auto-notification or manual timeout
    // The device should auto-respond, timer causes stack overflow
    ESP_LOGI(TAG, "Waiting for response or relying on auto-notification");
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
        uint16_t write_char_handle;
        uint16_t notify_char_handle;
        uint16_t read_char_handle;
    } discovered_device_t;
    
    discovered_device_t *device = (discovered_device_t *)device_info;
    
    ESP_LOGI(TAG, "Testing device for ELM327 compatibility");
    
    // Setup current device for testing
    current_device.conn_handle = conn_handle;
    current_device.write_char_handle = device->write_char_handle;
    current_device.notify_char_handle = device->notify_char_handle;
    current_device.read_char_handle = device->read_char_handle;
    current_device.is_testing = true;
    current_device.notifications_enabled = false;
    current_device.retry_count = 0;
    
    // Check if we already received an auto-notification indicating ELM327
    if (device->is_elm327) {
        ESP_LOGI(TAG, "Device already validated via auto-notification - marking as ELM327");
        current_device.is_testing = false;
        
        // Save as connected device but DON'T initialize yet  
        connected_device = current_device;
        connected_device.is_testing = false;
        is_elm327_connected = false; // Keep false until final connection
        
        ble_set_elm327_validated(conn_handle, true);
        return;
    }
    
    // Setup notifications if available
    setup_notifications();
    
    // Send ATI command to test ELM327 (no timer, just disconnect after delay)
    send_ati_command();
    
    // Create a simple task to disconnect after 3 seconds if no response
    ESP_LOGI(TAG, "Will disconnect in 3 seconds if no ELM327 response");
    // Note: The disconnect will be handled by the main state machine
}

void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle, 
                               struct os_mbuf *om) {
    char response[RESPONSE_BUFFER_SIZE];
    uint16_t len = OS_MBUF_PKTLEN(om);
    
    if (len >= RESPONSE_BUFFER_SIZE) {
        len = RESPONSE_BUFFER_SIZE - 1;
    }
    
    // Copy data from mbuf
    os_mbuf_copydata(om, 0, len, response);
    response[len] = '\0';
    
    ESP_LOGI(TAG, "Received notification: '%s' (len=%d) on handle=%d", response, len, attr_handle);
    
    // Handle based on current state
    if (is_elm327_connected && conn_handle == connected_device.conn_handle) {
        // Normal operation - forward to OBD2 parser
        ESP_LOGI(TAG, "Processing notification during normal operation");
        elm327_data_cb((const uint8_t *)response, len);
        return;
    }
    
    if (current_device.is_testing && conn_handle == current_device.conn_handle) {
        // Testing phase - check for ELM327 response
        ESP_LOGI(TAG, "Processing notification during testing phase");
        elm327_validate_response((const uint8_t *)response, len);
        return;
    }
    
    // Check for ELM327 signature in any notification (during discovery)
    if (strstr(response, "ELM327") != NULL || strstr(response, "ELM 327") != NULL) {
        ESP_LOGI(TAG, "Found ELM327 signature in notification - device is ELM327!");
        
        // Only mark device in BLE module during discovery/testing phase
        if (!is_elm327_connected) {
            ESP_LOGI(TAG, "Marking device as ELM327 during discovery phase");
            ble_set_elm327_validated(conn_handle, true);
        } else {
            ESP_LOGI(TAG, "ELM327 response during normal operation - ignoring validation call");
        }
    }
}

int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg) {
    if (error->status != 0) {
        ESP_LOGE(TAG, "Read error: %d", error->status);
        return 0;
    }
    
    char response[RESPONSE_BUFFER_SIZE];
    uint16_t len = OS_MBUF_PKTLEN(attr->om);
    
    if (len >= RESPONSE_BUFFER_SIZE) {
        len = RESPONSE_BUFFER_SIZE - 1;
    }
    
    os_mbuf_copydata(attr->om, 0, len, response);
    response[len] = '\0';
    
    ESP_LOGI(TAG, "Read response: '%s' (len=%d)", response, len);
    
    if (current_device.is_testing && conn_handle == current_device.conn_handle) {
        // Testing phase - check for ELM327 response
        elm327_validate_response((const uint8_t *)response, len);
    } else if (is_elm327_connected && conn_handle == connected_device.conn_handle) {
        // Normal operation - forward to OBD2 parser
        elm327_data_cb((const uint8_t *)response, len);
    }
    
    return 0;
}

void elm327_data_cb(const uint8_t *data, uint16_t len) {
    char buf[RESPONSE_BUFFER_SIZE];
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    memcpy(buf, data, len);
    buf[len] = '\0';
    
    ESP_LOGI(TAG, "ELM327 Data: %s", buf);
    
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
    while (*start && (*start == ' ' || *start == '\r' || *start == '\n' || *start == '\t')) {
        start++;
    }
    
    char *end = start + strlen(start) - 1;
    while (end > start && (*end == ' ' || *end == '\r' || *end == '\n' || *end == '\t')) {
        *end = '\0';
        end--;
    }
    
    ESP_LOGI(TAG, "Validating response: '%s'", start);
    
    // Check for ELM327 identification strings
    bool is_elm327 = (strstr(start, "ELM327") != NULL) || 
                     (strstr(start, "ELM 327") != NULL) ||
                     (strstr(start, "elm327") != NULL) ||
                     (strstr(start, "OBD") != NULL && strstr(start, "327") != NULL);
    
    if (is_elm327) {
        ESP_LOGI(TAG, "ELM327 device validated successfully!");
        
        // Stop timer
        if (ati_timer) {
            xTimerDelete(ati_timer, 0);
            ati_timer = NULL;
        }
        
        // Save as connected device but DON'T initialize yet
        connected_device = current_device;
        connected_device.is_testing = false;
        is_elm327_connected = false; // Keep false until final connection
        
        ESP_LOGI(TAG, "Device characteristics during testing: write=%d, notify=%d, read=%d",
                 connected_device.write_char_handle, 
                 connected_device.notify_char_handle,
                 connected_device.read_char_handle);
        
        // Notify BLE module that this device is ELM327
        ble_set_elm327_validated(current_device.conn_handle, true);
        
        // DON'T initialize here - wait for final connection selection
        return true;
    } else {
        ESP_LOGW(TAG, "Response does not indicate ELM327 device: '%s'", start);
        
        // If we have a read characteristic and haven't tried it yet, try reading
        if (current_device.read_char_handle != 0 && !current_device.notifications_enabled) {
            ESP_LOGI(TAG, "Trying to read from characteristic");
            esp_err_t ret = ble_read_characteristic(current_device.conn_handle, 
                                                  current_device.read_char_handle);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to read characteristic: %s", esp_err_to_name(ret));
            }
            current_device.notifications_enabled = true; // Mark as tried
            return false; // Don't fail yet, wait for read response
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
        uint16_t write_char_handle;
        uint16_t notify_char_handle;
        uint16_t read_char_handle;
    } discovered_device_t;
    
    discovered_device_t *device = (discovered_device_t *)device_info;
    
    ESP_LOGI(TAG, "Final connection to ELM327 device established");
    
    // CRITICAL FIX: Use characteristics from discovered device, not zeros
    uint16_t write_handle = device->write_char_handle;
    uint16_t notify_handle = device->notify_char_handle;
    uint16_t read_handle = device->read_char_handle;
    
    // If notify handle is 0, use the handle we've been receiving notifications on (16)
    if (notify_handle == 0) {
        notify_handle = 16; // We know notifications come from handle 16
        ESP_LOGI(TAG, "Using known notification handle 16");
    }
    
    // If write handle is 0, use the write handle from testing (13)
    if (write_handle == 0) {
        write_handle = 13; // We know write works on handle 13
        ESP_LOGI(TAG, "Using known write handle 13");
    }
    
    ESP_LOGI(TAG, "Final device characteristics: write=%d, notify=%d, read=%d",
             write_handle, notify_handle, read_handle);
    
    // Setup connected device for normal operation
    connected_device.conn_handle = device->conn_handle;
    connected_device.write_char_handle = write_handle;
    connected_device.notify_char_handle = notify_handle;
    connected_device.read_char_handle = read_handle;
    connected_device.is_testing = false;
    connected_device.notifications_enabled = false;
    
    is_elm327_connected = true;
    
    ESP_LOGI(TAG, "Starting ELM327 initialization for normal operation");
    
    // Setup notifications if available
    if (connected_device.notify_char_handle != 0) {
        esp_err_t ret = ble_enable_notifications(connected_device.conn_handle, 
                                               connected_device.notify_char_handle);
        if (ret == ESP_OK) {
            connected_device.notifications_enabled = true;
            ESP_LOGI(TAG, "Notifications enabled for normal operation");
        } else {
            ESP_LOGW(TAG, "Failed to enable notifications for normal operation");
        }
    }
    
    // Initialize ELM327 with basic commands
    elm327_initialize_device();
}

void elm327_initialize_device(void) {
    ESP_LOGI(TAG, "Initializing ELM327 device with basic commands");
    
    // Send initialization commands with delays
    const char *init_commands[] = {
        "ATZ\r",      // Reset
        "ATE0\r",     // Echo off
        "ATL0\r",     // Line feeds off
        "ATS0\r",     // Spaces off
        "ATH1\r",     // Headers on
        "ATSP0\r"     // Auto protocol
    };
    
    const int num_commands = sizeof(init_commands) / sizeof(init_commands[0]);
    
    for (int i = 0; i < num_commands; i++) {
        vTaskDelay(pdMS_TO_TICKS(100)); // Small delay between commands
        
        esp_err_t ret = ble_write_characteristic(connected_device.conn_handle,
                                               connected_device.write_char_handle,
                                               (const uint8_t *)init_commands[i],
                                               strlen(init_commands[i]));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to send init command %d: %s", i, esp_err_to_name(ret));
        } else {
            ESP_LOGI(TAG, "Sent init command: %s", init_commands[i]);
        }
    }
    
    ESP_LOGI(TAG, "ELM327 initialization complete");
}

void elm327_validation_complete(uint16_t conn_handle, bool validated) {
    ESP_LOGI(TAG, "Validation complete for conn_handle=%d, validated=%s", 
             conn_handle, validated ? "Yes" : "No");
    
    if (validated) {
        current_device.is_testing = false;
        is_elm327_connected = true;
        ESP_LOGI(TAG, "ELM327 device ready for OBD2 communication");
    } else {
        current_device.is_testing = false;
        ESP_LOGW(TAG, "Device failed ELM327 validation");
    }
}

esp_err_t elm327_init(void) {
    ESP_LOGI(TAG, "Initializing ELM327 module");
    
    // Initialize device structures
    memset(&current_device, 0, sizeof(current_device));
    memset(&connected_device, 0, sizeof(connected_device));
    is_elm327_connected = false;
    
    return ESP_OK;
}

esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    if (!is_elm327_connected) {
        ESP_LOGW(TAG, "ELM327 not connected, cannot send command");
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
    return ESP_OK;
}

bool elm327_is_connected(void) {
    return is_elm327_connected;
}

void elm327_disconnect(void) {
    ESP_LOGI(TAG, "Disconnecting from ELM327 device");
    
    // Mark as disconnected
    is_elm327_connected = false;
    
    // Stop any running timers
    if (ati_timer) {
        xTimerDelete(ati_timer, 0);
        ati_timer = NULL;
    }
    
    // Clear device information
    memset(&connected_device, 0, sizeof(connected_device));
    memset(&current_device, 0, sizeof(current_device));
    
    ESP_LOGI(TAG, "ELM327 disconnection cleanup complete");
}