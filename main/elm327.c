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
#include "types.h"

#define TAG "ELM327"
#define RESPONSE_TIMEOUT_MS 3000
#define COMMAND_QUEUE_SIZE 10
#define MAX_RESPONSE_SIZE 512
#define SMART_DETECTION_TIMEOUT_MS 8000
#define ELM327_INIT_DELAY_MS 2000
#define MAX_CHARACTERISTICS 10
#define MAX_UNIVERSAL_BUFFERS 5
#define UNIVERSAL_BUFFER_SIZE 128

// Static state variables
static elm327_state_t current_state = ELM327_STATE_DISCONNECTED;
static QueueHandle_t command_queue = NULL;
static QueueHandle_t response_queue = NULL;
static TimerHandle_t response_timer = NULL;
static TimerHandle_t smart_detection_timer = NULL;
static bool waiting_for_response = false;
static char expected_response[16] = {0};
static bool device_validated = false;
static bool notifications_enabled = false;
static int command_count = 0;
static int response_count = 0;
static int validation_step = 0;

static universal_buffer_t universal_buffers[MAX_UNIVERSAL_BUFFERS];
static int universal_buffer_count = 0;

static discovered_device_t* active_device = NULL;
static discovered_device_t* temp_device = NULL;

static void response_timeout_callback(TimerHandle_t timer);
static void smart_detection_timeout_callback(TimerHandle_t timer);
static void log_raw_data(const char* prefix, const uint8_t *data, uint16_t len);
static void process_complete_response(const char* response);
static void handle_smart_detection_response(const char* response, uint16_t source_handle, const char* source_type);
static void handle_initialization_response(const char* response);
static void handle_operational_response(const char* response);
static void send_next_init_command(void);
static bool validate_elm327_response(const char *response, const char *expected);
static void start_elm327_initialization(void);
static const char* get_state_name(elm327_state_t state);
static void start_smart_detection(void);
static void try_next_write_characteristic(void);
static void try_next_write_characteristic_crlf(void);
static void enable_all_notifications(void);
static bool extract_characteristics_from_device_info(void *device_info);
static bool clean_elm327_response(char* response);

// NEW: Universal buffer system forward declarations
static universal_buffer_t* get_universal_buffer(uint16_t handle, bool is_notification);
static bool process_universal_buffer(uint16_t handle, const uint8_t *data, uint16_t len, bool is_notification);
static void update_universal_buffer_active_status(void);
static void cleanup_universal_buffers(void);
static void init_universal_buffers(void);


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
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "%s (%d bytes):", prefix, len);
    #endif
    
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
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "%s|%s|", hex_line, ascii_line);
        #endif
    }
    
    // Also log as string if printable
    bool is_printable = true;
    for (int i = 0; i < len; i++) {
        if (data[i] < 32 && data[i] != '\r' && data[i] != '\n') {
            is_printable = false;
            break;
        }
    }
    #if ELM327_VERBOSE_LOGS == 2
    if (is_printable) {
        char printable[MAX_RESPONSE_SIZE];
        int print_len = (len < MAX_RESPONSE_SIZE - 1) ? len : MAX_RESPONSE_SIZE - 1;
        memcpy(printable, data, print_len);
        printable[print_len] = '\0';
        ESP_LOGI(TAG, "  As string: \"%s\"", printable);
    }
    #endif
}


// CRITICAL FIX: Process a complete response
static void process_complete_response(const char* response) {
    response_count++;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 PROCESSING COMPLETE RESPONSE");
    ESP_LOGI(TAG, "  Raw response: \"%s\"", response);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    
    ESP_LOGI(TAG, "📊 Response statistics:");
    ESP_LOGI(TAG, "  Commands sent: %d", command_count);
    ESP_LOGI(TAG, "  Responses received: %d", response_count);
    #endif
    
    // Stop response timer if it's running
    if (response_timer && xTimerIsTimerActive(response_timer)) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  ⏹️ Stopping response timer");
        #endif
        xTimerStop(response_timer, 0);
    }
    waiting_for_response = false;
    
    // Make a working copy for cleaning
    char cleaned_response[UNIVERSAL_BUFFER_SIZE];  // CHANGED: Use new constant
    strncpy(cleaned_response, response, sizeof(cleaned_response) - 1);
    cleaned_response[sizeof(cleaned_response) - 1] = '\0';
    
    // Clean the response
    bool has_content = clean_elm327_response(cleaned_response);
    
    if (has_content) {
        #if ELM327_VERBOSE_LOGS > 0
        ESP_LOGI(TAG, "  Response after cleaning: \"%s\"", cleaned_response);
        #endif
        
        // Route to appropriate handler based on state
        switch (current_state) {
            case ELM327_STATE_INITIALIZING:
                handle_initialization_response(cleaned_response);
                break;
                
            case ELM327_STATE_READY:
                handle_operational_response(cleaned_response);
                break;
                
            default:
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGW(TAG, "  ⚠️ Unexpected state for response processing: %s", 
                         get_state_name(current_state));
                #endif
                break;
        }
    } else {
        ESP_LOGW(TAG, "  ⚠️ Response has no content after cleaning");
    }
}

// Clean ELM327 response by removing control characters and prompt
static bool clean_elm327_response(char* response) {
    if (!response) return false;
    
    int len = strlen(response);
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔧 Cleaning response: \"%s\" (length: %d)", response, len);
    #endif
    
    // Remove trailing prompt '>' and any whitespace/control chars
    while (len > 0) {
        char c = response[len-1];
        if (c == '>' || c == '\r' || c == '\n' || c == ' ' || c == '\t') {
            response[len-1] = '\0';
            len--;
        } else {
            break;
        }
    }
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  After cleaning: \"%s\" (length: %d)", response, len);
    #endif
    
    // Return true if there's meaningful content left
    bool has_content = (len > 0);
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  Has content: %s", has_content ? "YES" : "NO");
    #endif
    
    return has_content;
}

// FIXED: Notification handler buffers data and waits for complete responses
void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle, struct os_mbuf *om) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📢 NOTIFICATION RECEIVED");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Attribute handle: %d", attr_handle);
    ESP_LOGI(TAG, "  Data length: %d bytes", OS_MBUF_PKTLEN(om));
    #endif
    
    // Verify this is for our current device
    if (conn_handle != active_device->conn_handle) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "⚠️ Notification for different connection handle");
        #endif
        return;
    }

    if (current_state != ELM327_STATE_SMART_DETECTING) {
        if (attr_handle != active_device->working_notify_handle) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGD(TAG, "🔇 FILTERED OUT: Handle %d (expected: %d)", 
                    attr_handle, active_device->working_notify_handle);
            ESP_LOGD(TAG, "   This prevents doubled responses from unused subscriptions");
            #endif
            return; // Filter only during normal operation
        }
    } else {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🧠 SMART DETECTION MODE: Processing notification from handle %d", attr_handle);
        #endif
    }
    
    // Extract data from mbuf
    uint16_t data_len = OS_MBUF_PKTLEN(om);
    if (data_len > MAX_RESPONSE_SIZE - 1) {
        data_len = MAX_RESPONSE_SIZE - 1;
    }
    
    uint8_t data[MAX_RESPONSE_SIZE];
    os_mbuf_copydata(om, 0, data_len, data);
    data[data_len] = '\0';
    
    // UNIVERSAL APPROACH: Always use individual buffers with source enforcement
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 Using universal individual buffer system");
    #endif
    process_universal_buffer(attr_handle, data, data_len, true);
}

// FIXED: Read callback buffers data and waits for complete responses
int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📖 READ CALLBACK");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Error status: %d", error->status);
    #endif
    
    if (error->status == 0 && attr && attr->om) {
        uint16_t data_len = OS_MBUF_PKTLEN(attr->om);
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  Read data length: %d bytes", data_len);
        ESP_LOGI(TAG, "  Attribute handle: %d", attr->handle);
        #endif
        if (attr->handle != active_device->working_read_handle) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGD(TAG, "🔇 FILTERED OUT: Handle %d (expected: %d)", 
                     attr->handle, active_device->working_read_handle);
            ESP_LOGD(TAG, "   This prevents doubled responses from unused subscriptions");
            #endif
            return 0; // Silently ignore responses from other handles
        }
        
        if (data_len > 0) {
            uint8_t data[MAX_RESPONSE_SIZE];
            int copy_len = (data_len < MAX_RESPONSE_SIZE - 1) ? data_len : MAX_RESPONSE_SIZE - 1;
            os_mbuf_copydata(attr->om, 0, copy_len, data);
            data[copy_len] = '\0';
            
            // UNIVERSAL APPROACH: Always use individual buffers with source enforcement
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "🔄 Using universal individual buffer system");
            #endif
            process_universal_buffer(attr->handle, data, copy_len, false);
        }
    }
    
    return 0;
}

// Helper function for smart detection responses
static void handle_smart_detection_response(const char* response, uint16_t source_handle, const char* source_type) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🧠 SMART DETECTION MODE - ANALYZING RESPONSE");
    ESP_LOGI(TAG, "  Response from %s (handle %d)", source_type, source_handle);
    ESP_LOGI(TAG, "  Response content: \"%s\"", response);
    #endif
    
    // Validate ELM327 response
    bool is_elm327 = validate_elm327_response(response, expected_response);
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🎯 Validation result: %s", is_elm327 ? "✅ VALID ELM327" : "❌ NOT ELM327");
    #endif
    
    if (is_elm327) {
        #if ELM327_VERBOSE_LOGS  > 0
        ESP_LOGI(TAG, "🎉 SMART DETECTION SUCCESS VIA %s!", source_type);
        #endif
        
        // Stop detection timer
        if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
            xTimerStop(smart_detection_timer, 0);
        }
        
        // CRITICAL FIX: Set working write handle to the characteristic that was being tested
        // The write handle is the one we're currently testing (sent the ATI command)
        if (active_device->current_write_test < active_device->all_char_count) {
            active_device->working_write_handle = active_device->all_characteristics[active_device->current_write_test].handle;
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📤 Working write handle: %d (from current test)", active_device->working_write_handle);
            #endif
        } else {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGE(TAG, "  ❌ Cannot determine write handle - invalid test index");
            #endif
        }
        
        // Set response handles based on source type
        if (strcmp(source_type, "NOTIFICATION") == 0) {
            active_device->working_notify_handle = source_handle;
            active_device->working_read_handle = 0;  // Use notifications, not reads
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📢 Working notify handle: %d", active_device->working_notify_handle);
            ESP_LOGI(TAG, "  📖 Working read handle: 0 (using notifications)");
            #endif
        } else {
            active_device->working_read_handle = source_handle;
            active_device->working_notify_handle = 0;  // Use reads, not notifications
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📢 Working notify handle: 0 (using reads)");
            ESP_LOGI(TAG, "  📖 Working read handle: %d", active_device->working_read_handle);
            #endif
        }
        
        // Set command format based on what worked
        active_device->last_command_format = active_device->retry_with_crlf ? 1 : 0;
        active_device->detection_complete = true;
        #if ELM327_VERBOSE_LOGS  > 0
        ESP_LOGI(TAG, "📋 FINAL SMART DETECTION RESULTS:");
        ESP_LOGI(TAG, "  📤 Write handle: %d", active_device->working_write_handle);
        ESP_LOGI(TAG, "  📢 Notify handle: %d", active_device->working_notify_handle);
        ESP_LOGI(TAG, "  📖 Read handle: %d", active_device->working_read_handle);
        ESP_LOGI(TAG, "  📝 Command format: %s", (active_device->last_command_format == 1) ? "\\r\\n" : "\\r");
        #endif
        
        // CRITICAL: Switch from detection to operational mode
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🔄 SWITCHING TO OPERATIONAL MODE");
        #endif
        cleanup_universal_buffers();  // Clean detection-phase buffers
        
        // Clean up unused subscriptions
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🧹 PERFORMING SUBSCRIPTION CLEANUP");
        #endif
        //ble_cleanup_all_characteristic_subscriptions(active_device->conn_handle);
        
        vTaskDelay(pdMS_TO_TICKS(100));
        
        // Subscribe ONLY to the final working characteristic
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🎯 SUBSCRIBING TO FINAL WORKING CHARACTERISTIC");
        #endif
        
        ble_subscribe_to_final_characteristic(active_device->conn_handle, 
                                            active_device->working_notify_handle,
                                            active_device->working_read_handle);
        
        // Update global device handles for ELM327 use
        elm327_update_device_handles(active_device->conn_handle, 
                                   active_device->working_write_handle,
                                   active_device->working_notify_handle,
                                   active_device->working_read_handle,
                                   active_device->last_command_format);                                   

        // Mark as validated and proceed to initialization
        device_validated = true;
        active_device->is_elm327 = true;
        current_state = ELM327_STATE_READY;
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🎉 SMART DETECTION COMPLETE - SWITCHED TO OPERATIONAL MODE");
        #endif
        
        //ble_set_elm327_validated(active_device->conn_handle, true);
        /*
        device_config_t new_config = create_config_from_device(active_device);
        ble_gap_terminate(active_device->conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        cleanup_universal_buffers();
        elm327_disconnect();
        vTaskDelay(pdMS_TO_TICKS(2000));
        start_direct_connection(&new_config);
        */
        
    } else {
        ESP_LOGI(TAG, "  ❌ Response not recognized as valid ELM327");
        ESP_LOGI(TAG, "  Continuing with next test characteristic...");
        
        // Continue testing next characteristic
        try_next_write_characteristic();
    }
}

// Helper function for initialization responses  
static void handle_initialization_response(const char* response) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔧 DEVICE INITIALIZATION MODE");
    ESP_LOGI(TAG, "  Response: \"%s\"", response);
    #endif
    
    waiting_for_response = false;
    
    // Track ELM327 command for state-aware parsing
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📝 Tracking ELM327 command for OBD2 parser");
    #endif
    
    // Move to next initialization command
    validation_step++;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  ➡️ Moving to next initialization command");
    #endif
    
    // Small delay before next command to ensure device processes current command
    vTaskDelay(pdMS_TO_TICKS(100));
    send_next_init_command();
}

// Helper function for operational responses
static void handle_operational_response(const char* response) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📡 OPERATIONAL MODE - OBD2 RESPONSE");
    ESP_LOGI(TAG, "  📤 Forwarding to OBD2 parser: \"%s\"", response);
    #endif
    
    // Convert back to bytes for OBD2 parser (it expects raw data)
    uint8_t response_data[UNIVERSAL_BUFFER_SIZE];
    size_t response_len = strlen(response);
    memcpy(response_data, response, response_len);
    
    // Forward to OBD2 module for parsing
    obd2_parse_response(response_data, response_len);
}

// Timer callbacks
static void response_timeout_callback(TimerHandle_t timer) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGW(TAG, "⏰ RESPONSE TIMEOUT CALLBACK");
    ESP_LOGW(TAG, "  Current state: %s", get_state_name(current_state));
    ESP_LOGW(TAG, "  Active universal buffers: %d", universal_buffer_count);
    #endif
    
    // Show current buffer states for debugging
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffer_t *buf = &universal_buffers[i];
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "  Buffer %d (handle %d): %d bytes, %s, %s", 
                 i, buf->handle, buf->buffer_pos,
                 buf->is_active ? "ACTIVE" : "inactive",
                 buf->is_complete ? "COMPLETE" : "INCOMPLETE");
        #endif
    }
    
    if (current_state == ELM327_STATE_SMART_DETECTING) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🧠 SMART DETECTION TIMEOUT - TRYING NEXT CHARACTERISTIC");
        #endif
        waiting_for_response = false;
        
        // Try next characteristic (will handle \r vs \r\n automatically)
        if (active_device->retry_with_crlf) {
            try_next_write_characteristic_crlf();
        } else {
            try_next_write_characteristic();
        }
    } else if (current_state == ELM327_STATE_INITIALIZING) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "⏰ Initialization command timeout");
        ESP_LOGW(TAG, "  Command step: %d", validation_step);
        #endif
        
        waiting_for_response = false;
        
        // Move to next command even if current one timed out
        validation_step++;
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  ➡️ Continuing with next initialization command after timeout");
        #endif
        send_next_init_command();
    }
}


static void smart_detection_timeout_callback(TimerHandle_t timer) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGW(TAG, "⏰ SMART DETECTION TIMEOUT");
    ESP_LOGW(TAG, "  No valid ELM327 responses received within timeout period");
    ESP_LOGW(TAG, "  Tested %d/%d write characteristics", 
             active_device->current_write_test, active_device->all_char_count);
    
    // CRITICAL FIX: Clean up detection buffers even on timeout
    ESP_LOGI(TAG, "🧹 CLEANING UP DETECTION BUFFERS AFTER TIMEOUT");
    #endif
    cleanup_universal_buffers();
    
    // Clean up subscriptions
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🧹 CLEANING UP SUBSCRIPTIONS AFTER TIMEOUT");
    #endif
    ble_cleanup_all_characteristic_subscriptions(active_device->conn_handle);
    
    // Mark as failed
    current_state = ELM327_STATE_ERROR;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    #endif
    
    // Notify BLE layer that validation failed
    ble_set_elm327_validated(active_device->conn_handle, false);
}

// ENHANCED: Response validation that handles both \r and \r\n
static bool validate_elm327_response(const char *response, const char *expected) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 VALIDATING ELM327 RESPONSE");
    ESP_LOGI(TAG, "  Raw response: \"%s\"", response);
    ESP_LOGI(TAG, "  Expected contains: \"%s\"", expected);
    #endif
    if (!response || !expected) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "  ❌ NULL input parameters");
        #endif
        return false;
    }
    
    // Clean the response - remove \r, \n, and prompt characters
    char cleaned_response[MAX_RESPONSE_SIZE];
    int clean_idx = 0;
    
    for (int i = 0; response[i] && clean_idx < (MAX_RESPONSE_SIZE - 1); i++) {
        char c = response[i];
        // Skip carriage returns, line feeds, and prompt characters
        if (c != '\r' && c != '\n' && c != '>') {
            cleaned_response[clean_idx++] = c;
        }
    }
    cleaned_response[clean_idx] = '\0';
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  Cleaned response: \"%s\"", cleaned_response);
    #endif
    
    // Convert to uppercase for comparison
    char upper_response[MAX_RESPONSE_SIZE];
    char upper_expected[64];
    
    strncpy(upper_response, cleaned_response, sizeof(upper_response) - 1);
    upper_response[sizeof(upper_response) - 1] = '\0';
    
    strncpy(upper_expected, expected, sizeof(upper_expected) - 1);
    upper_expected[sizeof(upper_expected) - 1] = '\0';
    
    for (int i = 0; upper_response[i]; i++) {
        upper_response[i] = toupper((unsigned char)upper_response[i]);
    }
    
    for (int i = 0; upper_expected[i]; i++) {
        upper_expected[i] = toupper((unsigned char)upper_expected[i]);
    }
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  Uppercase response: \"%s\"", upper_response);
    ESP_LOGI(TAG, "  Uppercase expected: \"%s\"", upper_expected);
    #endif
    
    // Check if expected string is contained in response
    bool found = strstr(upper_response, upper_expected) != NULL;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  Contains check: %s", found ? "✅ FOUND" : "❌ NOT FOUND");
    #endif
    
    // Additional validation: look for common ELM327 indicators
    if (!found) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  🔍 Checking for alternative ELM327 indicators...");
        #endif
        
        if (strstr(upper_response, "ELM") != NULL) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    ✅ Found 'ELM' in response");
            #endif
            found = true;
        } else if (strstr(upper_response, "327") != NULL) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    ✅ Found '327' in response");
            #endif
            found = true;
        } else if (strstr(upper_response, "OK") != NULL && strlen(cleaned_response) < 10) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    ✅ Found 'OK' response (might be ELM327)");
            #endif
            found = true;
        }
    }
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🎯 Final validation result: %s", found ? "✅ VALID ELM327" : "❌ NOT ELM327");
    #endif
    return found;
}

// SMART DETECTION: Start the smart detection process
static void start_smart_detection(void) {
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "🧠 STARTING SMART CHARACTERISTIC DETECTION");
    ESP_LOGI(TAG, "  Device: %s", active_device->name);
    ESP_LOGI(TAG, "  Connection handle: %d", active_device->conn_handle);
    ESP_LOGI(TAG, "  Available characteristics: %d", active_device->all_char_count);
    #endif
    
    current_state = ELM327_STATE_SMART_DETECTING;
    active_device->current_write_test = 0;
    active_device->retry_with_crlf = false;
    active_device->last_command_format = 0;
    active_device->detection_complete = false;
    active_device->working_write_handle = 0;
    active_device->working_notify_handle = 0;
    active_device->working_read_handle = 0;

    // CRITICAL: Initialize universal buffers for smart detection
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔧 INITIALIZING UNIVERSAL BUFFERS FOR DETECTION");
    #endif
    init_universal_buffers();
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    #endif
    
    // Enable notifications on all notify-capable characteristics
    enable_all_notifications();
    
    // Start smart detection timeout
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "⏱️ Starting smart detection timeout (%d ms)", SMART_DETECTION_TIMEOUT_MS);
    #endif
    xTimerStart(smart_detection_timer, 0);
    
    // Start testing writable characteristics
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 Starting write characteristic testing sequence");
    #endif
    strcpy(expected_response, "ELM327");
    try_next_write_characteristic();
}

// SMART DETECTION: Enable notifications on all notify-capable characteristics
static void enable_all_notifications(void) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📢 ENABLING ALL AVAILABLE NOTIFICATIONS");
    #endif
    
    int notifications_enabled_count = 0;
    
    for (int i = 0; i < active_device->all_char_count; i++) {
        char_info_t *ch = &active_device->all_characteristics[i];

        if (ch->can_notify) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📢 Enabling notifications on %s (handle %d)", ch->uuid_str, ch->handle);
            #endif

            esp_err_t ret = ble_enable_notifications(active_device->conn_handle, ch->handle);
            if (ret == ESP_OK) {
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    ✅ Notifications enabled successfully");
                #endif
                notifications_enabled_count++;
            } else {
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGW(TAG, "    ⚠️ Failed to enable notifications");
                #endif
            }
            
            // Small delay between notification enables
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📊 Enabled notifications on %d characteristics", notifications_enabled_count);
    #endif
}

// ENHANCED: Try writing ATI command to next writable characteristic with \r
static void try_next_write_characteristic(void) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 TRY NEXT WRITE CHARACTERISTIC");
    ESP_LOGI(TAG, "  Current test index: %d/%d", active_device->current_write_test, active_device->all_char_count);
    ESP_LOGI(TAG, "  Using CRLF: %s", active_device->retry_with_crlf ? "YES" : "NO");
    #endif
    
    // Deactivate all universal buffers first
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffers[i].is_active = false;
    }
    
    // Find next writable characteristic
    while (active_device->current_write_test < active_device->all_char_count) {
        char_info_t *ch = &active_device->all_characteristics[active_device->current_write_test];
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  Testing %s (handle %d)", ch->uuid_str, ch->handle);
        #endif
        
        if (ch->can_write) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📤 Sending ATI command to %s (handle %d)", ch->uuid_str, ch->handle);
            #endif
            
            // CRITICAL FIX: Manually activate universal buffers for this test
            // Activate notify buffer if this characteristic supports notify
            if (ch->can_notify) {
                universal_buffer_t *notify_buf = get_universal_buffer(ch->handle, true);
                if (notify_buf) {
                    notify_buf->is_active = true;
                    #if ELM327_VERBOSE_LOGS == 3
                    ESP_LOGI(TAG, "    🎯 MANUALLY activated notify buffer for handle %d", ch->handle);
                    #endif
                }
            }
            
            // Activate read buffer if this characteristic supports read
            if (ch->can_read) {
                universal_buffer_t *read_buf = get_universal_buffer(ch->handle, false);
                if (read_buf) {
                    read_buf->is_active = true;
                    #if ELM327_VERBOSE_LOGS == 3
                    ESP_LOGI(TAG, "    🎯 MANUALLY activated read buffer for handle %d", ch->handle);
                    #endif
                }
            }
            
            // Also activate any other read-capable characteristics for this test session
            for (int j = 0; j < active_device->all_char_count; j++) {
                char_info_t *read_ch = &active_device->all_characteristics[j];
                if (read_ch->can_read && read_ch != ch) {
                    universal_buffer_t *read_buf = get_universal_buffer(read_ch->handle, false);
                    if (read_buf) {
                        read_buf->is_active = true;
                        #if ELM327_VERBOSE_LOGS == 3
                        ESP_LOGI(TAG, "    🎯 MANUALLY activated read buffer for handle %d", read_ch->handle);
                        #endif
                    }
                }
            }
            
            const char* cmd = active_device->retry_with_crlf ? "ATI\r\n" : "ATI\r";
            esp_err_t ret = ble_write_characteristic(active_device->conn_handle, ch->handle, 
                                                   (uint8_t*)cmd, strlen(cmd));
            
            if (ret == ESP_OK) {
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "  ✅ Command sent successfully");
                ESP_LOGI(TAG, "  ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                #endif
                xTimerStart(response_timer, 0);
                waiting_for_response = true;
                return;
            } else {
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGW(TAG, "    ⚠️ Failed to send to %s: %s", ch->uuid_str, esp_err_to_name(ret));
                #endif
            }
        } else {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  ⏭️ Skipping %s (handle %d) - not writable", ch->uuid_str, ch->handle);
            #endif
        }
        
        active_device->current_write_test++;
    }
    
    // All characteristics tested with current format, try with CRLF if not done yet
    if (!active_device->retry_with_crlf) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🔄 RETRYING ALL CHARACTERISTICS WITH \\r\\n FORMAT");
        #endif
        active_device->retry_with_crlf = true;
        active_device->current_write_test = 0;
        try_next_write_characteristic();
        return;
    }
    
    // All characteristics tested with both formats
    #if ELM327_VERBOSE_LOGS  > 0
    ESP_LOGW(TAG, "❌ ALL WRITE CHARACTERISTICS TESTED WITH BOTH FORMATS");
    ESP_LOGW(TAG, "  No valid ELM327 response received from any characteristic");
    ESP_LOGW(TAG, "  Device does not appear to be a compatible ELM327");
    #endif
    current_state = ELM327_STATE_ERROR;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    #endif
    ble_set_elm327_validated(active_device->conn_handle, false);
}

// NEW: Test characteristics with \r\n format
static void try_next_write_characteristic_crlf(void) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔧 TRYING NEXT WRITE CHARACTERISTIC WITH \\r\\n");
    ESP_LOGI(TAG, "  Current test index: %d", active_device->current_write_test);
    ESP_LOGI(TAG, "  Total characteristics: %d", active_device->all_char_count);
    #endif
    
    // CRITICAL FIX: Deactivate all universal buffers first
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffers[i].is_active = false;
    }
    
    // Find next writable characteristic for \r\n testing
    while (active_device->current_write_test < active_device->all_char_count) {
        char_info_t *ch = &active_device->all_characteristics[active_device->current_write_test];
        
        if (ch->can_write) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📤 Testing %s (handle %d) with \\r\\n", ch->uuid_str, ch->handle);
            #endif
            
            // CRITICAL FIX: Manually activate universal buffers for this test
            // Activate notify buffer if this characteristic supports notify
            if (ch->can_notify) {
                universal_buffer_t *notify_buf = get_universal_buffer(ch->handle, true);
                if (notify_buf) {
                    notify_buf->is_active = true;
                    #if ELM327_VERBOSE_LOGS == 3
                    ESP_LOGI(TAG, "    🎯 MANUALLY activated notify buffer for handle %d", ch->handle);
                    #endif
                }
            }
            
            // Activate read buffer if this characteristic supports read
            if (ch->can_read) {
                universal_buffer_t *read_buf = get_universal_buffer(ch->handle, false);
                if (read_buf) {
                    read_buf->is_active = true;
                    #if ELM327_VERBOSE_LOGS == 3
                    ESP_LOGI(TAG, "    🎯 MANUALLY activated read buffer for handle %d", ch->handle);
                    #endif
                }
            }
            
            // Also activate any other read-capable characteristics for this test session
            for (int j = 0; j < active_device->all_char_count; j++) {
                char_info_t *read_ch = &active_device->all_characteristics[j];
                if (read_ch->can_read && read_ch != ch) {
                    universal_buffer_t *read_buf = get_universal_buffer(read_ch->handle, false);
                    if (read_buf) {
                        read_buf->is_active = true;
                        #if ELM327_VERBOSE_LOGS == 3
                        ESP_LOGI(TAG, "    🎯 MANUALLY activated read buffer for handle %d", read_ch->handle);
                        #endif
                    }
                }
            }
            
            const char *ati_cmd = "ATI\r\n";
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    🔄 Sending ATI command with \\r\\n termination");
            #endif
            
            esp_err_t ret = ble_write_characteristic(active_device->conn_handle, ch->handle,
                                                   (const uint8_t*)ati_cmd, strlen(ati_cmd));
            
            if (ret == ESP_OK) {
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    ✅ ATI command sent successfully to %s with \\r\\n", ch->uuid_str);
                #endif
                
                // Try reading from all read characteristics (buffers are now active)
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    📖 Attempting reads from all read characteristics...");
                #endif
                for (int i = 0; i < active_device->all_char_count; i++) {
                    if (active_device->all_characteristics[i].can_read) {
                        #if ELM327_VERBOSE_LOGS == 2
                        ESP_LOGI(TAG, "      📖 Reading from %s (handle %d)", 
                                active_device->all_characteristics[i].uuid_str, 
                                active_device->all_characteristics[i].handle);
                        #endif
                        esp_err_t read_ret = ble_read_characteristic(active_device->conn_handle, 
                                                                   active_device->all_characteristics[i].handle);
                        #if ELM327_VERBOSE_LOGS == 2
                        if (read_ret == ESP_OK) {
                            ESP_LOGI(TAG, "        ✅ Read initiated successfully");
                        } else {
                            ESP_LOGW(TAG, "        ⚠️ Read failed: %s", esp_err_to_name(read_ret));
                        }
                        #endif
                    }
                }
                
                // Start response timer and wait
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                #endif
                xTimerStart(response_timer, 0);
                waiting_for_response = true;
                return;
            } else {
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGW(TAG, "    ⚠️ Failed to send \\r\\n command to %s: %s", 
                         ch->uuid_str, esp_err_to_name(ret));
                #endif
            }
        } else {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  ⏭️ Skipping %s (handle %d) - not writable", ch->uuid_str, ch->handle);
            #endif
        }
        
        active_device->current_write_test++;
    }
    
    // All characteristics tested with both \r and \r\n - truly finished
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGW(TAG, "❌ ALL WRITE CHARACTERISTICS TESTED WITH BOTH \\r AND \\r\\n");
    ESP_LOGW(TAG, "  No valid ELM327 response received from any characteristic");
    ESP_LOGW(TAG, "  Device does not appear to be a compatible ELM327");
    #endif
    current_state = ELM327_STATE_ERROR;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    #endif
    ble_set_elm327_validated(active_device->conn_handle, false);
}

static bool extract_characteristics_from_device_info(void *device_info) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 EXTRACTING ALL CHARACTERISTICS FOR SMART DETECTION");
    #endif
    if (!device_info) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "❌ Device info is NULL");
        #endif
        return false;
    }
    
    // Initialize characteristics array
    active_device->all_char_count = 0;
    
    // Extract characteristics via BLE module using existing function
    uint16_t write_handles[MAX_CHARACTERISTICS];
    uint16_t notify_handles[MAX_CHARACTERISTICS];
    uint16_t read_handles[MAX_CHARACTERISTICS];
    int write_count = 0, notify_count = 0, read_count = 0;
    
    // Use the existing BLE extraction function
    ble_extract_all_writable_characteristics_for_elm327(active_device->conn_handle, 
                                                       write_handles, &write_count,
                                                       notify_handles, &notify_count,
                                                       read_handles, &read_count);
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "📊 BLE EXTRACTION RESULTS:");
    ESP_LOGI(TAG, "  Write handles: %d", write_count);
    ESP_LOGI(TAG, "  Notify handles: %d", notify_count);
    ESP_LOGI(TAG, "  Read handles: %d", read_count);
    
    // Log found handles
    for (int i = 0; i < write_count; i++) {
        ESP_LOGI(TAG, "    Write[%d]: handle %d", i, write_handles[i]);
    }
    for (int i = 0; i < notify_count; i++) {
        ESP_LOGI(TAG, "    Notify[%d]: handle %d", i, notify_handles[i]);
    }
    for (int i = 0; i < read_count; i++) {
        ESP_LOGI(TAG, "    Read[%d]: handle %d", i, read_handles[i]);
    }
    #endif
    // First pass: Add all write capabilities
    for (int i = 0; i < write_count && active_device->all_char_count < MAX_CHARACTERISTICS; i++) {
        char_info_t *ch = &active_device->all_characteristics[active_device->all_char_count++];
        ch->handle = write_handles[i];
        ch->properties = 0x08; // Write without response assumed
        ch->can_write = true;
        ch->can_notify = false;
        ch->can_read = false;
        //snprintf(ch->uuid_str, sizeof(ch->uuid_str), "WRITE_%d", write_handles[i]);
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  Added write characteristic: handle %d", ch->handle);
        #endif
    }
    
    // Second pass: Add notify capabilities to existing or create new entries
    for (int i = 0; i < notify_count; i++) {
        bool found_existing = false;
        
        // Check if this notify handle matches an existing write handle
        for (int j = 0; j < active_device->all_char_count; j++) {
            if (active_device->all_characteristics[j].handle == notify_handles[i]) {
                // Update existing characteristic to include notify
                active_device->all_characteristics[j].can_notify = true;
                active_device->all_characteristics[j].properties |= 0x10; // Add notify
                /*snprintf(active_device->all_characteristics[j].uuid_str, 
                        sizeof(active_device->all_characteristics[j].uuid_str), 
                        "WRITE_NOTIFY_%d", notify_handles[i]);
                */
                #if ELM327_VERBOSE_LOGS == 2                        
                ESP_LOGI(TAG, "  Updated handle %d: added notify capability", notify_handles[i]);
                #endif
                found_existing = true;
                break;
            }
        }
        
        // If not found and we have space, add as notify-only
        if (!found_existing && active_device->all_char_count < MAX_CHARACTERISTICS) {
            char_info_t *ch = &active_device->all_characteristics[active_device->all_char_count++];
            ch->handle = notify_handles[i];
            ch->properties = 0x10; // Notify only
            ch->can_write = false;
            ch->can_notify = true;
            ch->can_read = false;
            //snprintf(ch->uuid_str, sizeof(ch->uuid_str), "NOTIFY_%d", notify_handles[i]);
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  Added notify-only characteristic: handle %d", ch->handle);
            #endif
        }
    }
    
    // Third pass: Add read capabilities
    for (int i = 0; i < read_count; i++) {
        bool found_existing = false;
        
        // Check if this read handle matches an existing characteristic
        for (int j = 0; j < active_device->all_char_count; j++) {
            if (active_device->all_characteristics[j].handle == read_handles[i]) {
                // Update existing characteristic to include read
                active_device->all_characteristics[j].can_read = true;
                active_device->all_characteristics[j].properties |= 0x02; // Add read
                #if ELM327_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "  Updated handle %d: added read capability", read_handles[i]);
                #endif
                found_existing = true;
                break;
            }
        }
        
        // If not found and we have space, add as read-only
        if (!found_existing && active_device->all_char_count < MAX_CHARACTERISTICS) {
            char_info_t *ch = &active_device->all_characteristics[active_device->all_char_count++];
            ch->handle = read_handles[i];
            ch->properties = 0x02; // Read only
            ch->can_write = false;
            ch->can_notify = false;
            ch->can_read = true;
            //snprintf(ch->uuid_str, sizeof(ch->uuid_str), "READ_%d", read_handles[i]);
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  Added read-only characteristic: handle %d", ch->handle);
            #endif
        }
    }
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ Extracted %d unique characteristics for testing", active_device->all_char_count);
    #endif

    // Log final characteristic list
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "📋 FINAL CHARACTERISTIC LIST FOR TESTING:");
    for (int i = 0; i < active_device->all_char_count; i++) {
        char_info_t *ch = &active_device->all_characteristics[i];
        ESP_LOGI(TAG, "  %d: %s (handle %d) - %s%s%s", 
                 i + 1, ch->uuid_str, ch->handle,
                 ch->can_write ? "W" : "",
                 ch->can_notify ? "N" : "",
                 ch->can_read ? "R" : "");
    }
    #endif
    return active_device->all_char_count > 0;
    // Start smart detection process
    start_smart_detection();
}

void elm327_disconnect(void) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔌 DISCONNECTING ELM327 - FULL STATE RESET");
    #endif
    
    // Stop all active timers to prevent race conditions
    if (response_timer && xTimerIsTimerActive(response_timer)) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  ⏹️ Stopping response timer");
        #endif
        if (xTimerStop(response_timer, pdMS_TO_TICKS(100)) != pdPASS) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGW(TAG, "  ⚠️ Failed to stop response timer");
            #endif
        }
    }
    
    if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  ⏹️ Stopping smart detection timer");
        #endif
        if (xTimerStop(smart_detection_timer, pdMS_TO_TICKS(100)) != pdPASS) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGW(TAG, "  ⚠️ Failed to stop smart detection timer");
            #endif
        }
    }

    // NEW: Clean up universal buffers
    cleanup_universal_buffers();
    
    // Reset all state variables
    current_state = ELM327_STATE_DISCONNECTED;
    device_validated = false;
    notifications_enabled = false;
    waiting_for_response = false;
    validation_step = 0;
    
    // Reset command/response tracking
    command_count = 0;
    response_count = 0;
    
    // Clear expected response buffer
    memset(expected_response, 0, sizeof(expected_response));
    
    // Reset device info structure
    memset(&active_device, 0, sizeof(active_device));
    active_device = NULL;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ ELM327 state completely reset");
    #endif
}

// Enhanced initialization process with proper response handling
static void start_elm327_initialization(void) {
    #if ELM327_VERBOSE_LOGS  > 0
    ESP_LOGI(TAG, "🔧 START ELM327 INITIALIZATION");
    #endif
    current_state = ELM327_STATE_INITIALIZING;
    active_device->initialized = true; // Mark as initialized by our software
    validation_step = 0;
    waiting_for_response = false; // Reset response waiting flag
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "⏳ Starting initialization with working characteristics:");
    ESP_LOGI(TAG, "  📤 Write handle: %d", active_device->working_write_handle);
    ESP_LOGI(TAG, "  📢 Notify handle: %d", active_device->working_notify_handle);
    ESP_LOGI(TAG, "  📖 Read handle: %d", active_device->working_read_handle);
    #endif
    update_connection_status(active_device->name,STATUS_TESTING);
    send_next_init_command();
}

static void send_next_init_command(void) {
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "➡️ SEND NEXT INIT COMMAND (step %d)", validation_step);
    #endif
    
    const char* init_commands[] = {
        "ATZ",    // Reset
        "ATE0",   // Echo off
        "ATL0",   // Linefeeds off  
        "ATS0",   // Spaces off
        "ATH0",   // Headers off
        "ATSP0",// Auto protocol
        "0100",         // *** PID Discovery: PIDs 01-20 support ***
        "0120",         // *** PID Discovery: PIDs 21-40 support ***
        "0140",         // *** PID Discovery: PIDs 41-60 support ***
        "0160"         // *** PID Discovery: PIDs 61-80 support ***
    };
    
    if (validation_step < sizeof(init_commands) / sizeof(init_commands[0])) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  Sending: %s", init_commands[validation_step]);
        #endif
        
        esp_err_t ret = elm327_send_command(init_commands[validation_step], 
                                          strlen(init_commands[validation_step]));
        
        if (ret == ESP_OK) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  ✅ Command sent, waiting for response...");
            #endif
            waiting_for_response = true;
            
            // Start response timer for initialization
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  ⏱️ Starting initialization response timer (%d ms)", RESPONSE_TIMEOUT_MS);
            #endif
            xTimerStart(response_timer, 0);
        } else {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGE(TAG, "  ❌ Failed to send command: %s", esp_err_to_name(ret));
            #endif
            // Try to continue with next command
            validation_step++;
            send_next_init_command();
        }
    } else {
        #if ELM327_VERBOSE_LOGS > 0
        ESP_LOGI(TAG, "✅ ELM327 initialization complete");
        #endif
        current_state = ELM327_STATE_READY;
        waiting_for_response = false;
        
        // Stop response timer if running
        if (response_timer && xTimerIsTimerActive(response_timer)) {
            xTimerStop(response_timer, 0);
        }
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
        ESP_LOGI(TAG, "🎉 ELM327 READY FOR OBD2 COMMANDS");
        #endif
        update_connection_status(active_device->name, STATUS_CONNECTED);
    }
}

// MAIN ENTRY POINT: Smart ELM327 device testing
void elm327_test_device(uint16_t conn_handle, void *device_info) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🧪 TESTING UNKNOWN ELM327 DEVICE");
    ESP_LOGI(TAG, "   Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "   Note: Saved devices bypass this function");
    #endif
    
    if (!device_info) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "❌ NULL device info provided");
        #endif
        ble_set_elm327_validated(conn_handle, false);
        return;
    }
    discovered_device_t *device = (discovered_device_t *)device_info;
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "🎯 Setting device as active: %s", device->name);
    #endif
    
    esp_err_t ret = elm327_set_active_device(device);

    active_device->conn_handle = conn_handle;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ Set active_device.conn_handle to %d", conn_handle);
    #endif

    // Always do smart detection - we only get here for unknown devices
    if (extract_characteristics_from_device_info(device_info)) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "📋 EXTRACTED %d CHARACTERISTICS FOR TESTING", active_device->all_char_count);
        #endif

        if (active_device->all_char_count > 0) {
            start_smart_detection();
        } else {
            ESP_LOGE(TAG, "❌ No characteristics found");
            ble_set_elm327_validated(conn_handle, false);
        }
    } else {
        ESP_LOGE(TAG, "❌ Failed to extract characteristics");
        ble_set_elm327_validated(conn_handle, false);
    }
}

void elm327_connect_final(void *device_info) {
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "🔗 ELM327 FINAL CONNECTION");
    #endif
    discovered_device_t *device = (discovered_device_t *)device_info;
    elm327_set_active_device(device);
    start_elm327_initialization();
}

// Initialize ELM327 module
esp_err_t elm327_init(void) {
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "🔧 INITIALIZING ELM327 MODULE");
    #endif
    
    // Clear response buffer
    init_universal_buffers();
    
    // Create queues
    command_queue = xQueueCreate(COMMAND_QUEUE_SIZE, sizeof(char*));
    response_queue = xQueueCreate(COMMAND_QUEUE_SIZE, sizeof(char*));
    
    if (!command_queue || !response_queue) {
        ESP_LOGE(TAG, "❌ Failed to create queues");
        return ESP_ERR_NO_MEM;
    }
    
    // Create timers
    response_timer = xTimerCreate("response_timer", pdMS_TO_TICKS(RESPONSE_TIMEOUT_MS), 
                                 pdFALSE, NULL, response_timeout_callback);
    smart_detection_timer = xTimerCreate("smart_detection_timer", pdMS_TO_TICKS(SMART_DETECTION_TIMEOUT_MS), 
                                        pdFALSE, NULL, smart_detection_timeout_callback);
    
    if (!response_timer || !smart_detection_timer) {
        ESP_LOGE(TAG, "❌ Failed to create timers");
        return ESP_ERR_NO_MEM;
    }
    
    #if ELM327_VERBOSE_LOGS  > 0
    ESP_LOGI(TAG, "✅ ELM327 module initialized successfully");
    #endif
    return ESP_OK;
}

// FIXED: Send command with proper buffering support
esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "📤 SENDING ELM327 COMMAND");
    ESP_LOGI(TAG, "  Command: \"%.*s\"", len, cmd);
    ESP_LOGI(TAG, "  Length: %d bytes", len);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    #endif
    
    // Allow commands during both READY and INITIALIZING states
    if (current_state != ELM327_STATE_READY && current_state != ELM327_STATE_INITIALIZING) {
        ESP_LOGE(TAG, "❌ ELM327 not ready for commands");
        ESP_LOGE(TAG, "  Current state: %s", get_state_name(current_state));
        return ESP_ERR_INVALID_STATE;
    }
    
    // Clear any existing buffered data before sending new command
    // NOTE: No global buffer to clear - universal buffers handle this automatically
    
    // FIXED: Correct handle validation - connection handle 0 is VALID!
    if (active_device->conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGE(TAG, "❌ Invalid connection handle");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (active_device->working_write_handle == 0) {
        ESP_LOGE(TAG, "❌ No write handle available");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Set up command formatting
    char formatted_cmd[MAX_RESPONSE_SIZE];
    int cmd_len = snprintf(formatted_cmd, sizeof(formatted_cmd), "%.*s", len, cmd);
    
    // Add line ending based on device preference
    if (active_device->last_command_format == 1) {
        // Use \r\n
        if (cmd_len < sizeof(formatted_cmd) - 2) {
            formatted_cmd[cmd_len++] = '\r';
            formatted_cmd[cmd_len++] = '\n';
            formatted_cmd[cmd_len] = '\0';
        }
    } else {
        // Use \r (default)
        if (cmd_len < sizeof(formatted_cmd) - 1) {
            formatted_cmd[cmd_len++] = '\r';
            formatted_cmd[cmd_len] = '\0';
        }
    }
    
    // Track command for state-aware parsing
    obd2_track_elm327_command(formatted_cmd);
    
    // Send command via BLE
    esp_err_t ret = ble_write_characteristic(active_device->conn_handle, 
                                   active_device->working_write_handle,  // From central storage!
                                   (const uint8_t*)formatted_cmd, cmd_len);
    
    if (ret == ESP_OK) {
        command_count++;
        waiting_for_response = true;  // Set this, not waiting_for_complete_response
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Command sent successfully");
        ESP_LOGI(TAG, "  📊 Total commands sent: %d", command_count);
        ESP_LOGI(TAG, "  ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
        #endif
        // Start response timeout timer
        if (response_timer) {
            xTimerStart(response_timer, 0);
        }
    } else {
        ESP_LOGE(TAG, "❌ Failed to send command: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

// Send OBD2 command via ELM327
esp_err_t elm327_send_obd_command(const char *pid) {
    #if ELM327_VERBOSE_LOGS > 0 
    ESP_LOGI(TAG, "📤 SENDING PID COMMAND");
    ESP_LOGI(TAG, "  PID: %s", pid);
    ESP_LOGI(TAG, "  Full command: '%s'", pid);
    ESP_LOGI(TAG, "  Command length: %zu", strlen(pid));
    #endif
    
    return elm327_send_command(pid, strlen(pid));
}

// Check if ELM327 is ready for commands
bool elm327_is_connected(void) {
    bool is_ready = (current_state == ELM327_STATE_READY);
    bool device_validated_flag = device_validated;
    if (active_device == NULL) {
        return false;
    }
    bool has_working_handles = (active_device->working_write_handle > 0);
    // FIXED: Check connection handle properly
    bool has_connection = (active_device->conn_handle != BLE_HS_CONN_HANDLE_NONE);
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGD(TAG, "🔍 ELM327 CONNECTION CHECK:");
    ESP_LOGD(TAG, "  State: %s", get_state_name(current_state));
    ESP_LOGD(TAG, "  Device validated: %s", device_validated_flag ? "YES" : "NO");
    ESP_LOGD(TAG, "  Connection handle: %d (valid: %s)", active_device->conn_handle, has_connection ? "YES" : "NO");
    ESP_LOGD(TAG, "  Working write handle: %d", active_device->working_write_handle);
    ESP_LOGD(TAG, "  Has working handles: %s", has_working_handles ? "YES" : "NO");
    #endif
    return is_ready && device_validated_flag && has_working_handles && has_connection;
}

void elm327_update_device_handles(uint16_t conn_handle, uint16_t write_handle,
                                 uint16_t notify_handle, uint16_t read_handle, 
                                 int command_format) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📝 UPDATING GLOBAL DEVICE HANDLES");
    ESP_LOGI(TAG, "   Connection: %d", conn_handle);
    ESP_LOGI(TAG, "   Write: %d", write_handle);
    ESP_LOGI(TAG, "   Notify: %d", notify_handle);
    ESP_LOGI(TAG, "   Read: %d", read_handle);
    ESP_LOGI(TAG, "   Command format: %s", command_format == 0 ? "\\r" : "\\r\\n");
    #endif
    // Update device info
    active_device->conn_handle = conn_handle;
    active_device->working_write_handle = write_handle;
    active_device->working_notify_handle = notify_handle;
    active_device->working_read_handle = read_handle;
    active_device->last_command_format = command_format;

    // NEW: Update universal buffer active status
    update_universal_buffer_active_status();
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ Global device handles updated successfully");
    #endif
}

// Get current state for debugging
elm327_state_t elm327_get_state(void) {
    return current_state;
}

// Start smart detection manually
esp_err_t elm327_start_smart_detection(void) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 MANUAL SMART DETECTION START");
    #endif
    
    if (current_state != ELM327_STATE_DISCONNECTED) {
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "⚠️ Smart detection can only start from disconnected state");
        ESP_LOGW(TAG, "  Current state: %s", get_state_name(current_state));
        #endif
        return ESP_ERR_INVALID_STATE;
    }
    
    start_smart_detection();
    return ESP_OK;
}

// Validate ELM327 response
bool elm327_validate_response(const uint8_t *data, uint16_t len) {
    char response[MAX_RESPONSE_SIZE];
    int copy_len = (len < MAX_RESPONSE_SIZE - 1) ? len : MAX_RESPONSE_SIZE - 1;
    memcpy(response, data, copy_len);
    response[copy_len] = '\0';
    
    return validate_elm327_response(response, "ELM327");
}

void elm327_initialize_device(void) {
    start_elm327_initialization();
}

// Data callback for forwarding parsed OBD2 data
void elm327_data_cb(const uint8_t *data, uint16_t len) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📊 ELM327 DATA CALLBACK");
    ESP_LOGI(TAG, "  Data length: %d bytes", len);
    #endif
    // This would typically forward parsed data to the application
    // For now, just log it
    log_raw_data("📈 PARSED OBD2 DATA", data, len);
}


static universal_buffer_t* get_universal_buffer(uint16_t handle, bool is_notification) {
    // Find existing buffer
    for (int i = 0; i < universal_buffer_count; i++) {
        if (universal_buffers[i].handle == handle) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "📋 Found existing universal buffer %d for handle %d", i, handle);
            #endif
            return &universal_buffers[i];
        }
    }
    
    // Create new buffer if space available
    if (universal_buffer_count < MAX_UNIVERSAL_BUFFERS) {
        universal_buffer_t *buf = &universal_buffers[universal_buffer_count];
        buf->handle = handle;
        buf->buffer[0] = '\0';
        buf->buffer_pos = 0;
        buf->is_complete = false;
        buf->is_notification = is_notification;
        buf->last_activity = xTaskGetTickCount();
        
        // Mark as active if this is the working characteristic
        buf->is_active = (handle == active_device->working_notify_handle || 
                         handle == active_device->working_read_handle);
        
        snprintf(buf->source_info, sizeof(buf->source_info), "%s", 
                is_notification ? "NOTIFY" : "READ");
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "📋 Created universal buffer %d for handle %d (%s, active: %s)", 
                 universal_buffer_count, handle, 
                 is_notification ? "NOTIFY" : "READ",
                 buf->is_active ? "YES" : "NO");
        #endif
        universal_buffer_count++;
        return buf;
    }
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGW(TAG, "⚠️ No space for new universal buffer (handle %d)", handle);
    #endif
    return NULL;
}

// Universal buffer processing with source enforcement
static bool process_universal_buffer(uint16_t handle, const uint8_t *data, 
                                   uint16_t len, bool is_notification) {
    universal_buffer_t *buf = get_universal_buffer(handle, is_notification);
    if (!buf) {
        return false;
    }
    
    // Log all incoming data for debugging
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📥 UNIVERSAL BUFFER %d (handle %d, %s):", 
             handle, handle, is_notification ? "NOTIFY" : "READ");
    ESP_LOGI(TAG, "  Active: %s, Incoming: %d bytes", 
             buf->is_active ? "YES" : "NO", len);
    
    // Always buffer the data (for debugging visibility)
    if (buf->buffer_pos + len >= UNIVERSAL_BUFFER_SIZE - 1) {
        ESP_LOGW(TAG, "⚠️ Universal buffer %d overflow, clearing", handle);
        buf->buffer_pos = 0;
        buf->buffer[0] = '\0';
    }
    #endif
    
    memcpy(buf->buffer + buf->buffer_pos, data, len);
    buf->buffer_pos += len;
    buf->buffer[buf->buffer_pos] = '\0';
    buf->last_activity = xTaskGetTickCount();
    #if ELM327_VERBOSE_LOGS > 0
    ESP_LOGI(TAG, "  Buffer content: \"%s\"", buf->buffer);
    #endif

    
    // Check if response is complete
    if (!buf->is_complete && strstr(buf->buffer, ">") != NULL) {
        buf->is_complete = true;
        #if ELM327_VERBOSE_LOGS > 0
        ESP_LOGI(TAG, "  ✅ COMPLETE RESPONSE in buffer %d", handle);
        #endif
        
        // SOURCE ENFORCEMENT: Only process if this is the active characteristic
        if (!buf->is_active) {
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGW(TAG, "  ⚠️ IGNORING complete response from inactive handle %d", handle);
            ESP_LOGW(TAG, "      Working notify: %d, Working read: %d", 
                     active_device->working_notify_handle, 
                     active_device->working_read_handle);
            ESP_LOGW(TAG, "      This indicates incomplete BLE cleanup!");
            #endif
            
            // Clear the buffer but don't process
            buf->buffer_pos = 0;
            buf->buffer[0] = '\0';
            buf->is_complete = false;
            return false;
        }
        
        // Process the response from the active characteristic
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  🎯 PROCESSING response from ACTIVE handle %d", handle);
        #endif
        
        if (current_state == ELM327_STATE_SMART_DETECTING) {
            handle_smart_detection_response(buf->buffer, handle, 
                                          is_notification ? "NOTIFICATION" : "READ");
        } else {
            process_complete_response(buf->buffer);
        }
        
        // Clear buffer after processing
        buf->buffer_pos = 0;
        buf->buffer[0] = '\0';
        buf->is_complete = false;
        
        return true;
    }
    
    return false;
}

// Update active characteristics when device is validated
static void update_universal_buffer_active_status(void) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📋 UPDATING UNIVERSAL BUFFER ACTIVE STATUS");
    ESP_LOGI(TAG, "  Working notify: %d, Working read: %d", 
             active_device->working_notify_handle, 
             active_device->working_read_handle);
    #endif         
    
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffer_t *buf = &universal_buffers[i];
        bool was_active = buf->is_active;
        
        buf->is_active = (buf->handle == active_device->working_notify_handle || 
                         buf->handle == active_device->working_read_handle);
        
        #if ELM327_VERBOSE_LOGS == 2
        if (was_active != buf->is_active) {
            ESP_LOGI(TAG, "  Buffer %d (handle %d): %s -> %s", 
                     i, buf->handle, 
                     was_active ? "ACTIVE" : "inactive",
                     buf->is_active ? "ACTIVE" : "inactive");
        }
        #endif
    }
}

// Cleanup universal buffers
static void cleanup_universal_buffers(void) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🧹 CLEANING UP UNIVERSAL BUFFERS");
    ESP_LOGI(TAG, "  Active buffers: %d", universal_buffer_count);
    
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffer_t *buf = &universal_buffers[i];
        ESP_LOGI(TAG, "  Buffer %d: handle %d, %d bytes, %s, %s", 
                 i, buf->handle, buf->buffer_pos, 
                 buf->is_complete ? "COMPLETE" : "INCOMPLETE",
                 buf->is_active ? "ACTIVE" : "inactive");
    }
    
    ESP_LOGI(TAG, "✅ Universal buffers cleaned up");
    #endif
    universal_buffer_count = 0;
}

static void init_universal_buffers(void) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔧 INITIALIZING UNIVERSAL BUFFERS");
    #endif
    universal_buffer_count = 0;
    
    for (int i = 0; i < MAX_UNIVERSAL_BUFFERS; i++) {
        universal_buffers[i].handle = 0;
        universal_buffers[i].buffer[0] = '\0';
        universal_buffers[i].buffer_pos = 0;
        universal_buffers[i].is_complete = false;
        universal_buffers[i].is_notification = false;
        universal_buffers[i].last_activity = 0;
        universal_buffers[i].is_active = false;
        universal_buffers[i].source_info[0] = '\0';
    }
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ Universal buffers initialized");
    #endif
}

esp_err_t elm327_set_active_device(const discovered_device_t* device) {
    active_device = device;  // Just store pointer, BLE owns the data
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🎯 Active device set: %s", device->name);
    #endif
    return ESP_OK;
}

static bool find_service_uuid_for_handle(uint16_t char_handle, char* service_uuid_out, size_t max_len) {
    // Search through service queue to find which service contains this handle
    for (int i = 0; i < service_queue_count; i++) {
        if (char_handle >= service_queue[i].start_handle && 
            char_handle <= service_queue[i].end_handle) {
            strncpy(service_uuid_out, service_queue[i].uuid_str, max_len - 1);
            service_uuid_out[max_len - 1] = '\0';
            return true;
        }
    }
    return false;
}

// Helper function to create device config from discovered active device
device_config_t create_config_from_device(const discovered_device_t* device) {
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🏗️ CREATING DEVICE CONFIG FROM DISCOVERED DEVICE");
    #endif
    device_config_t config = {0};  // Initialize to zero
    
    if (!device) {
        ESP_LOGE(TAG, "❌ Invalid device pointer");
        return config;
    }
    
    // Copy device basic info
    strncpy(config.device_name, device->name, sizeof(config.device_name) - 1);
    config.device_name[sizeof(config.device_name) - 1] = '\0';
    
    // Convert address to string
    char addr_str[18];
    addr_to_string(&device->addr, addr_str, sizeof(addr_str));
    strncpy(config.device_address, addr_str, sizeof(config.device_address) - 1);
    config.device_address[sizeof(config.device_address) - 1] = '\0';
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📱 Device: %s (%s)", config.device_name, config.device_address);
    #endif
    // Find service UUID using the working write handle
    bool service_found = find_service_uuid_for_handle(device->working_write_handle, 
                                                     config.service_uuid, 
                                                     sizeof(config.service_uuid));
    #if ELM327_VERBOSE_LOGS == 2
    if (service_found) {
        ESP_LOGI(TAG, "  🔧 Service: %s", config.service_uuid);
    } else {
        ESP_LOGW(TAG, "  ⚠️ Service UUID not found for write handle %d", device->working_write_handle);
    }
    #endif
    
    // Find write characteristic UUID
    bool write_char_found = false;
    for (int i = 0; i < device->all_char_count; i++) {
        if (device->all_characteristics[i].handle == device->working_write_handle) {
            strncpy(config.write_char_uuid, device->all_characteristics[i].uuid_str, 
                    sizeof(config.write_char_uuid) - 1);
            config.write_char_uuid[sizeof(config.write_char_uuid) - 1] = '\0';
            write_char_found = true;
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  ✍️ Write Char: %s", config.write_char_uuid);
            #endif
            break;
        }
    }
    
    #if ELM327_VERBOSE_LOGS > 0
    if (!write_char_found) {
        ESP_LOGW(TAG, "  ⚠️ Write characteristic UUID not found for handle %d", device->working_write_handle);
    }
    #endif
    
    // Find response characteristic UUID
    bool response_char_found = false;
    uint16_t response_handle = (device->working_notify_handle != 0) ? 
                               device->working_notify_handle : device->working_read_handle;
    
    for (int i = 0; i < device->all_char_count; i++) {
        if (device->all_characteristics[i].handle == response_handle) {
            strncpy(config.response_char_uuid, device->all_characteristics[i].uuid_str, 
                    sizeof(config.response_char_uuid) - 1);
            config.response_char_uuid[sizeof(config.response_char_uuid) - 1] = '\0';
            response_char_found = true;
            #if ELM327_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📨 Response Char: %s", config.response_char_uuid);
            #endif
            break;
        }
    }
    
    #if ELM327_VERBOSE_LOGS  > 0
    if (!response_char_found) {
        ESP_LOGW(TAG, "  ⚠️ Response characteristic UUID not found for handle %d", response_handle);
    }
    #endif
    
    // Set response method based on what was found working
    if (device->working_notify_handle != 0) {
        config.response_method = CONFIG_RESPONSE_METHOD_NOTIFY;
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  📢 Response Method: NOTIFY");
        #endif
    } else if (device->working_read_handle != 0) {
        config.response_method = CONFIG_RESPONSE_METHOD_READ;
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  📖 Response Method: READ");
        #endif
    } else {
        config.response_method = CONFIG_RESPONSE_METHOD_NOTIFY;  // Default fallback
        #if ELM327_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "  ⚠️ No working response handle found, defaulting to NOTIFY");
        #endif
    }
    
    // Mark as valid if we have minimum required data
    config.valid = (strlen(config.device_name) > 0 && 
                   strlen(config.device_address) > 0 && 
                   write_char_found && 
                   response_char_found);
    
    #if ELM327_VERBOSE_LOGS == 2
    if (config.valid) {
        ESP_LOGI(TAG, "✅ Device config created successfully");
    } else {
        ESP_LOGW(TAG, "⚠️ Device config created but marked as invalid due to missing data");
    }
    #endif
    
    return config;
}

const discovered_device_t* elm327_get_active_device(void) {
    return active_device;
}

esp_err_t elm327_set_temp_device(const discovered_device_t* device) {
    temp_device = device;
    #if ELM327_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🎯 Active device set: %s", device->name);
    #endif
    return ESP_OK;
}

const discovered_device_t* elm327_get_temp_device(void) {
    return temp_device;
}
