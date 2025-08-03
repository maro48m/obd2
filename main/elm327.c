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
#define MAX_DETECTION_BUFFERS 10

// RESPONSE BUFFERING - Critical fix for ELM327 response handling
#define RESPONSE_BUFFER_SIZE 1024
static char response_buffer[RESPONSE_BUFFER_SIZE];
static size_t response_buffer_pos = 0;
static bool waiting_for_complete_response = false;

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

static detection_buffer_t detection_buffers[MAX_DETECTION_BUFFERS];
static int detection_buffer_count = 0;
static bool smart_detection_active = false;

// Forward declarations
static void response_timeout_callback(TimerHandle_t timer);
static void smart_detection_timeout_callback(TimerHandle_t timer);
static void log_raw_data(const char* prefix, const uint8_t *data, uint16_t len);
static void buffer_response_data(const uint8_t *data, uint16_t len);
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
static void clear_response_buffer(void);

static bool should_use_detection_buffers(void);
static void init_detection_buffers(void);
static detection_buffer_t* get_detection_buffer(uint16_t handle, bool is_notification);
static bool add_to_detection_buffer(uint16_t handle, const uint8_t *data, uint16_t len, bool is_notification);
static void cleanup_detection_buffers(void);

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

// CRITICAL FIX: Clear response buffer
static void clear_response_buffer(void) {
    response_buffer_pos = 0;
    response_buffer[0] = '\0';
    waiting_for_complete_response = false;
    ESP_LOGD(TAG, "🧹 Response buffer cleared");
}

// CRITICAL FIX: Buffer incoming response data and process when complete
static void buffer_response_data(const uint8_t *data, uint16_t len) {
    ESP_LOGI(TAG, "📥 BUFFERING RESPONSE DATA");
    ESP_LOGI(TAG, "  Buffer position: %zu", response_buffer_pos);
    ESP_LOGI(TAG, "  Incoming length: %d", len);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    log_raw_data("📦 INCOMING DATA", data, len);
    
    // Check if we have space in buffer
    if (response_buffer_pos + len >= RESPONSE_BUFFER_SIZE - 1) {
        ESP_LOGW(TAG, "⚠️ Response buffer overflow, clearing and starting fresh");
        clear_response_buffer();
    }
    
    // Append data to buffer
    memcpy(response_buffer + response_buffer_pos, data, len);
    response_buffer_pos += len;
    response_buffer[response_buffer_pos] = '\0';
    
    ESP_LOGI(TAG, "📊 Buffer status:");
    ESP_LOGI(TAG, "  New position: %zu", response_buffer_pos);
    ESP_LOGI(TAG, "  Buffer content: \"%s\"", response_buffer);
    
    // Check if we have a complete response (ending with '>')
    bool has_prompt = false;
    char *prompt_pos = strchr(response_buffer, '>');
    if (prompt_pos) {
        has_prompt = true;
        ESP_LOGI(TAG, "  ✅ Found prompt character at position %td", prompt_pos - response_buffer);
    }
    
    // Process complete response if we have prompt
    if (has_prompt) {
        ESP_LOGI(TAG, "🎯 COMPLETE RESPONSE DETECTED");
        
        // Extract the complete response up to and including the prompt
        char complete_response[RESPONSE_BUFFER_SIZE];
        size_t response_len = (prompt_pos - response_buffer) + 1;
        
        // CRITICAL FIX: Validate response_len before using it
        if (response_len > response_buffer_pos) {
            ESP_LOGE(TAG, "❌ INVALID RESPONSE LENGTH CALCULATION");
            ESP_LOGE(TAG, "  response_len: %zu, buffer_pos: %zu", response_len, response_buffer_pos);
            ESP_LOGE(TAG, "  prompt_pos: %p, buffer: %p, offset: %td", 
                     prompt_pos, response_buffer, prompt_pos - response_buffer);
            // Clear buffer and abort
            clear_response_buffer();
            return;
        }
        
        // CRITICAL FIX: Validate response_len against buffer size
        if (response_len >= RESPONSE_BUFFER_SIZE) {
            ESP_LOGE(TAG, "❌ RESPONSE LENGTH TOO LARGE: %zu", response_len);
            clear_response_buffer();
            return;
        }
        
        memcpy(complete_response, response_buffer, response_len);
        complete_response[response_len] = '\0';
        
        ESP_LOGI(TAG, "  📋 Complete response: \"%s\"", complete_response);
        
        // Process the complete response
        process_complete_response(complete_response);
        
        // CRITICAL FIX: Check for remaining data safely
        if (response_len <= response_buffer_pos) {
            size_t remaining = response_buffer_pos - response_len;
            
            if (remaining > 0) {
                ESP_LOGI(TAG, "  📦 Remaining data after prompt: %zu bytes", remaining);
                
                // ADDITIONAL FIX: Validate remaining data bounds
                if (remaining < RESPONSE_BUFFER_SIZE && (prompt_pos + 1) < (response_buffer + RESPONSE_BUFFER_SIZE)) {
                    memmove(response_buffer, prompt_pos + 1, remaining);
                    response_buffer_pos = remaining;
                    response_buffer[response_buffer_pos] = '\0';
                    ESP_LOGI(TAG, "  📝 Buffered remaining: \"%s\"", response_buffer);
                } else {
                    ESP_LOGW(TAG, "  ⚠️ Invalid remaining data bounds, clearing buffer");
                    clear_response_buffer();
                }
            } else {
                // No remaining data, clear buffer
                clear_response_buffer();
            }
        } else {
            ESP_LOGE(TAG, "❌ RESPONSE LENGTH INCONSISTENCY AFTER VALIDATION");
            clear_response_buffer();
        }
    } else {
        ESP_LOGI(TAG, "  ⏳ Incomplete response, waiting for more data");
        waiting_for_complete_response = true;
    }
}

// CRITICAL FIX: Process a complete response
static void process_complete_response(const char* response) {
    ESP_LOGI(TAG, "🔄 PROCESSING COMPLETE RESPONSE");
    ESP_LOGI(TAG, "  Raw response: \"%s\"", response);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    response_count++;
    ESP_LOGI(TAG, "📊 Response statistics:");
    ESP_LOGI(TAG, "  Commands sent: %d", command_count);
    ESP_LOGI(TAG, "  Responses received: %d", response_count);
    
    // Stop response timer if it's running
    if (response_timer && xTimerIsTimerActive(response_timer)) {
        ESP_LOGI(TAG, "  ⏹️ Stopping response timer");
        xTimerStop(response_timer, 0);
    }
    waiting_for_response = false;
    waiting_for_complete_response = false;
    
    // Make a working copy for cleaning
    char cleaned_response[RESPONSE_BUFFER_SIZE];
    strncpy(cleaned_response, response, sizeof(cleaned_response) - 1);
    cleaned_response[sizeof(cleaned_response) - 1] = '\0';
    
    // Clean response
    if (!clean_elm327_response(cleaned_response)) {
        ESP_LOGI(TAG, "  📝 Ignoring empty response after cleaning");
        return;
    }
    
    ESP_LOGI(TAG, "  Response after cleaning: \"%s\"", cleaned_response);
    
    // Route based on current state
    switch (current_state) {
        case ELM327_STATE_SMART_DETECTING:
            handle_smart_detection_response(cleaned_response, current_device.working_write_handle, "NOTIFICATION");
            break;
            
        case ELM327_STATE_INITIALIZING:
            handle_initialization_response(cleaned_response);
            break;
            
        case ELM327_STATE_READY:
            handle_operational_response(cleaned_response);
            break;
            
        default:
            ESP_LOGW(TAG, "⚠️ Unexpected response in state: %s", get_state_name(current_state));
            ESP_LOGW(TAG, "  Response: \"%s\"", cleaned_response);
            break;
    }
}

// Clean ELM327 response by removing control characters and prompt
static bool clean_elm327_response(char* response) {
    if (!response) return false;
    
    int len = strlen(response);
    ESP_LOGI(TAG, "🔧 Cleaning response: \"%s\" (length: %d)", response, len);
    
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
    
    ESP_LOGI(TAG, "  After cleaning: \"%s\" (length: %d)", response, len);
    
    // Return true if there's meaningful content left
    bool has_content = (len > 0);
    ESP_LOGI(TAG, "  Has content: %s", has_content ? "YES" : "NO");
    
    return has_content;
}

// FIXED: Notification handler buffers data and waits for complete responses
void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle, struct os_mbuf *om) {
    ESP_LOGI(TAG, "📢 NOTIFICATION RECEIVED");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Attribute handle: %d", attr_handle);
    ESP_LOGI(TAG, "  Data length: %d bytes", OS_MBUF_PKTLEN(om));
    
    // Verify this is for our current device
    if (conn_handle != current_device.conn_handle) {
        ESP_LOGW(TAG, "⚠️ Notification for different connection handle");
        return;
    }
    
    // Extract data from mbuf
    uint16_t data_len = OS_MBUF_PKTLEN(om);
    if (data_len > MAX_RESPONSE_SIZE - 1) {
        data_len = MAX_RESPONSE_SIZE - 1;
    }
    
    uint8_t data[MAX_RESPONSE_SIZE];
    os_mbuf_copydata(om, 0, data_len, data);
    data[data_len] = '\0';
    
    // CRITICAL: Check which buffer mode to use
    if (should_use_detection_buffers()) {
        ESP_LOGI(TAG, "🔍 DETECTION MODE: Using separate buffer for handle %d", attr_handle);
        
        // Add to detection buffer
        if (add_to_detection_buffer(attr_handle, data, data_len, true)) {
            ESP_LOGI(TAG, "✅ Complete response processed from detection buffer");
        }
    } else {
        ESP_LOGI(TAG, "🎯 OPERATIONAL MODE: Using global buffer (saved device or post-detection)");
        
        // Use global buffer (saved devices or after detection complete)
        buffer_response_data(data, data_len);
        
        if (strstr(response_buffer, ">") != NULL) {
            ESP_LOGI(TAG, "📋 Complete response received via NOTIFICATION");
            process_complete_response(response_buffer);
            
            // Clear buffer for next response
            response_buffer_pos = 0;
            response_buffer[0] = '\0';
        }
    }
}

// FIXED: Read callback buffers data and waits for complete responses
int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg) {
    ESP_LOGI(TAG, "📖 READ CALLBACK");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Error status: %d", error->status);
    
    if (error->status == 0 && attr && attr->om) {
        uint16_t data_len = OS_MBUF_PKTLEN(attr->om);
        ESP_LOGI(TAG, "  Read data length: %d bytes", data_len);
        ESP_LOGI(TAG, "  Attribute handle: %d", attr->handle);
        
        if (data_len > 0) {
            uint8_t data[MAX_RESPONSE_SIZE];
            int copy_len = (data_len < MAX_RESPONSE_SIZE - 1) ? data_len : MAX_RESPONSE_SIZE - 1;
            os_mbuf_copydata(attr->om, 0, copy_len, data);
            data[copy_len] = '\0';
            
            // CRITICAL: Check which buffer mode to use
            if (should_use_detection_buffers()) {
                ESP_LOGI(TAG, "🔍 DETECTION MODE: Using separate buffer for handle %d", attr->handle);
                
                // Add to detection buffer
                if (add_to_detection_buffer(attr->handle, data, copy_len, false)) {
                    ESP_LOGI(TAG, "✅ Complete response processed from detection buffer");
                }
            } else {
                ESP_LOGI(TAG, "🎯 OPERATIONAL MODE: Using global buffer (saved device or post-detection)");
                
                // Use global buffer (saved devices or after detection complete)
                buffer_response_data(data, copy_len);
                
                if (strstr(response_buffer, ">") != NULL) {
                    ESP_LOGI(TAG, "📋 Complete response received via READ");
                    process_complete_response(response_buffer);
                    
                    // Clear buffer for next response
                    response_buffer_pos = 0;
                    response_buffer[0] = '\0';
                }
            }
        }
    }
    
    return 0;
}

// Helper function for smart detection responses
static void handle_smart_detection_response(const char* response, uint16_t source_handle, const char* source_type) {
    ESP_LOGI(TAG, "🧠 SMART DETECTION MODE - ANALYZING RESPONSE");
    ESP_LOGI(TAG, "  Response from %s (handle %d)", source_type, source_handle);
    ESP_LOGI(TAG, "  Response content: \"%s\"", response);
    
    // Validate ELM327 response
    bool is_elm327 = validate_elm327_response(response, expected_response);
    ESP_LOGI(TAG, "  🎯 Validation result: %s", is_elm327 ? "✅ VALID ELM327" : "❌ NOT ELM327");
    
    if (is_elm327) {
        ESP_LOGI(TAG, "🎉 SMART DETECTION SUCCESS VIA %s!", source_type);
        
        // Stop smart detection timer
        if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
            xTimerStop(smart_detection_timer, 0);
        }
        
        // Store the working handles
        if (strcmp(source_type, "NOTIFICATION") == 0) {
            current_device.working_notify_handle = source_handle;
            
            if (current_device.current_write_test < current_device.char_count) {
                char_info_t *write_char = &current_device.characteristics[current_device.current_write_test];
                if (write_char->can_write) {
                    current_device.working_write_handle = write_char->handle;
                }
            }
        } else if (strcmp(source_type, "READ") == 0) {
            current_device.working_read_handle = source_handle;
            
            if (current_device.current_write_test < current_device.char_count) {
                char_info_t *write_char = &current_device.characteristics[current_device.current_write_test];
                if (write_char->can_write) {
                    current_device.working_write_handle = write_char->handle;
                }
            }
        }
        
        ESP_LOGI(TAG, "  📤 Working write handle: %d", current_device.working_write_handle);
        ESP_LOGI(TAG, "  📢 Working notify handle: %d", current_device.working_notify_handle);
        ESP_LOGI(TAG, "  📖 Working read handle: %d", current_device.working_read_handle);
        
        // CRITICAL: Switch from detection buffers to global buffer mode
        ESP_LOGI(TAG, "🔄 SWITCHING FROM DETECTION BUFFERS TO GLOBAL BUFFER MODE");
        cleanup_detection_buffers();  // This sets smart_detection_active = false
        
        // Clean up unused subscriptions
        ESP_LOGI(TAG, "🧹 PERFORMING SUBSCRIPTION CLEANUP");
        ble_cleanup_all_characteristic_subscriptions(current_device.conn_handle);
        
        vTaskDelay(pdMS_TO_TICKS(100));
        
        // Subscribe ONLY to the final working characteristic
        ESP_LOGI(TAG, "🎯 SUBSCRIBING TO FINAL WORKING CHARACTERISTIC");
        ble_subscribe_to_final_characteristic(current_device.conn_handle, 
                                            current_device.working_notify_handle,
                                            current_device.working_read_handle);
        
        // Mark detection as complete
        current_device.detection_complete = true;
        current_device.initialized = true;
        
        // Update global device handles for ELM327 use
        elm327_update_device_handles(current_device.conn_handle, 
                                   current_device.working_write_handle,
                                   current_device.working_notify_handle,
                                   current_device.working_read_handle,
                                   current_device.last_command_format);
        
        // Switch to operational mode
        device_validated = true;
        current_state = ELM327_STATE_READY;
        
        ESP_LOGI(TAG, "🎉 SMART DETECTION COMPLETE - SWITCHED TO GLOBAL BUFFER MODE");
        ble_set_elm327_validated(current_device.conn_handle, true);
        
        return;
    }
    
    // Response not valid, continue testing...
    if (strcmp(source_type, "READ") == 0) {
        try_next_write_characteristic();
    }
}

// Helper function for initialization responses  
static void handle_initialization_response(const char* response) {
    ESP_LOGI(TAG, "🔧 DEVICE INITIALIZATION MODE");
    ESP_LOGI(TAG, "  Response: \"%s\"", response);
    
    waiting_for_response = false;
    
    // Track ELM327 command for state-aware parsing
    ESP_LOGI(TAG, "  📝 Tracking ELM327 command for OBD2 parser");
    
    // Move to next initialization command
    validation_step++;
    ESP_LOGI(TAG, "  ➡️ Moving to next initialization command");
    
    // Small delay before next command to ensure device processes current command
    vTaskDelay(pdMS_TO_TICKS(100));
    send_next_init_command();
}

// Helper function for operational responses
static void handle_operational_response(const char* response) {
    ESP_LOGI(TAG, "📡 OPERATIONAL MODE - OBD2 RESPONSE");
    ESP_LOGI(TAG, "  📤 Forwarding to OBD2 parser: \"%s\"", response);
    
    // Convert back to bytes for OBD2 parser (it expects raw data)
    uint8_t response_data[RESPONSE_BUFFER_SIZE];
    size_t response_len = strlen(response);
    memcpy(response_data, response, response_len);
    
    // Forward to OBD2 module for parsing
    obd2_parse_response(response_data, response_len);
}

// Timer callbacks
static void response_timeout_callback(TimerHandle_t timer) {
    ESP_LOGW(TAG, "⏰ RESPONSE TIMEOUT CALLBACK");
    ESP_LOGW(TAG, "  Current state: %s", get_state_name(current_state));
    ESP_LOGW(TAG, "  Buffer position: %zu", response_buffer_pos);
    ESP_LOGW(TAG, "  Buffer content: \"%s\"", response_buffer);
    
    // Clear incomplete buffer
    clear_response_buffer();
    
    if (current_state == ELM327_STATE_SMART_DETECTING) {
        ESP_LOGI(TAG, "🧠 SMART DETECTION TIMEOUT - TRYING NEXT CHARACTERISTIC");
        waiting_for_response = false;
        
        // Try next characteristic (will handle \r vs \r\n automatically)
        if (current_device.retry_with_crlf) {
            try_next_write_characteristic_crlf();
        } else {
            try_next_write_characteristic();
        }
    } else if (current_state == ELM327_STATE_INITIALIZING) {
        ESP_LOGW(TAG, "⏰ Initialization command timeout");
        ESP_LOGW(TAG, "  Command step: %d", validation_step);
        
        waiting_for_response = false;
        
        // Move to next command even if current one timed out
        validation_step++;
        ESP_LOGI(TAG, "  ➡️ Continuing with next initialization command after timeout");
        send_next_init_command();
    }
}

// Check if we should use detection buffers or global buffer
static bool should_use_detection_buffers(void) {
    // Use detection buffers ONLY if:
    // 1. Smart detection is active AND
    // 2. We're in the detection state
    return (smart_detection_active && current_state == ELM327_STATE_SMART_DETECTING);
}

// Initialize detection buffers
static void init_detection_buffers(void) {
    ESP_LOGI(TAG, "🔧 INITIALIZING DETECTION BUFFERS");
    detection_buffer_count = 0;
    smart_detection_active = true;
    
    for (int i = 0; i < MAX_DETECTION_BUFFERS; i++) {
        detection_buffers[i].handle = 0;
        detection_buffers[i].buffer[0] = '\0';
        detection_buffers[i].buffer_pos = 0;
        detection_buffers[i].is_complete = false;
        detection_buffers[i].is_notification = false;
        detection_buffers[i].last_activity = 0;
    }
    
    ESP_LOGI(TAG, "✅ Detection buffers initialized");
}

// Find or create detection buffer for handle
static detection_buffer_t* get_detection_buffer(uint16_t handle, bool is_notification) {
    // First, try to find existing buffer for this handle
    for (int i = 0; i < detection_buffer_count; i++) {
        if (detection_buffers[i].handle == handle) {
            ESP_LOGI(TAG, "📋 Found existing buffer %d for handle %d", i, handle);
            return &detection_buffers[i];
        }
    }
    
    // Create new buffer if we have space
    if (detection_buffer_count < MAX_DETECTION_BUFFERS) {
        detection_buffer_t *buf = &detection_buffers[detection_buffer_count];
        buf->handle = handle;
        buf->buffer[0] = '\0';
        buf->buffer_pos = 0;
        buf->is_complete = false;
        buf->is_notification = is_notification;
        buf->last_activity = xTaskGetTickCount();
        
        ESP_LOGI(TAG, "📋 Created new buffer %d for handle %d (%s)", 
                 detection_buffer_count, handle, is_notification ? "NOTIFY" : "READ");
        
        detection_buffer_count++;
        return buf;
    }
    
    ESP_LOGW(TAG, "⚠️ No space for new detection buffer (handle %d)", handle);
    return NULL;
}

// Add data to detection buffer
static bool add_to_detection_buffer(uint16_t handle, const uint8_t *data, uint16_t len, bool is_notification) {
    if (!smart_detection_active) {
        ESP_LOGW(TAG, "⚠️ Detection not active, ignoring data for handle %d", handle);
        return false;
    }
    
    detection_buffer_t *buf = get_detection_buffer(handle, is_notification);
    if (!buf) {
        return false;
    }
    
    // Check if we have space in buffer
    if (buf->buffer_pos + len >= DETECTION_BUFFER_SIZE - 1) {
        ESP_LOGW(TAG, "⚠️ Detection buffer %d full, truncating data", handle);
        len = DETECTION_BUFFER_SIZE - 1 - buf->buffer_pos;
    }
    
    // Add data to buffer
    memcpy(buf->buffer + buf->buffer_pos, data, len);
    buf->buffer_pos += len;
    buf->buffer[buf->buffer_pos] = '\0';
    buf->last_activity = xTaskGetTickCount();
    
    ESP_LOGI(TAG, "📥 DETECTION BUFFER %d (handle %d):", handle, handle);
    ESP_LOGI(TAG, "  Added %d bytes (%s)", len, is_notification ? "NOTIFY" : "READ");
    ESP_LOGI(TAG, "  Buffer pos: %d/%d", buf->buffer_pos, DETECTION_BUFFER_SIZE);
    ESP_LOGI(TAG, "  Content: \"%s\"", buf->buffer);
    
    // Check if response is complete (contains prompt)
    if (!buf->is_complete && strstr(buf->buffer, ">") != NULL) {
        buf->is_complete = true;
        ESP_LOGI(TAG, "  ✅ COMPLETE RESPONSE DETECTED in buffer %d", handle);
        
        // Process this complete response
        handle_smart_detection_response(buf->buffer, handle, is_notification ? "NOTIFICATION" : "READ");
        return true;
    }
    
    return false;
}

// Clean up detection buffers
static void cleanup_detection_buffers(void) {
    ESP_LOGI(TAG, "🧹 CLEANING UP DETECTION BUFFERS");
    ESP_LOGI(TAG, "  Active buffers: %d", detection_buffer_count);
    
    for (int i = 0; i < detection_buffer_count; i++) {
        detection_buffer_t *buf = &detection_buffers[i];
        ESP_LOGI(TAG, "  Buffer %d: handle %d, %d bytes, %s", 
                 i, buf->handle, buf->buffer_pos, buf->is_complete ? "COMPLETE" : "INCOMPLETE");
    }
    
    detection_buffer_count = 0;
    smart_detection_active = false;
    ESP_LOGI(TAG, "✅ Detection buffers cleaned up");
}

static void smart_detection_timeout_callback(TimerHandle_t timer) {
    ESP_LOGW(TAG, "⏰ SMART DETECTION TIMEOUT");
    ESP_LOGW(TAG, "  No valid ELM327 responses received within timeout period");
    ESP_LOGW(TAG, "  Tested %d/%d write characteristics", 
             current_device.current_write_test, current_device.char_count);
    
    // CRITICAL FIX: Clean up detection buffers even on timeout
    ESP_LOGI(TAG, "🧹 CLEANING UP DETECTION BUFFERS AFTER TIMEOUT");
    cleanup_detection_buffers();
    
    // Clean up subscriptions
    ESP_LOGI(TAG, "🧹 CLEANING UP SUBSCRIPTIONS AFTER TIMEOUT");
    ble_cleanup_all_characteristic_subscriptions(current_device.conn_handle);
    
    // Mark as failed
    current_state = ELM327_STATE_ERROR;
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    
    // Notify BLE layer that validation failed
    ble_set_elm327_validated(current_device.conn_handle, false);
}

// ENHANCED: Response validation that handles both \r and \r\n
static bool validate_elm327_response(const char *response, const char *expected) {
    ESP_LOGI(TAG, "🔍 VALIDATING ELM327 RESPONSE");
    ESP_LOGI(TAG, "  Raw response: \"%s\"", response);
    ESP_LOGI(TAG, "  Expected contains: \"%s\"", expected);
    
    if (!response || !expected) {
        ESP_LOGW(TAG, "  ❌ NULL input parameters");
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
    
    ESP_LOGI(TAG, "  Cleaned response: \"%s\"", cleaned_response);
    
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
        } else if (strstr(upper_response, "OK") != NULL && strlen(cleaned_response) < 10) {
            ESP_LOGI(TAG, "    ✅ Found 'OK' response (might be ELM327)");
            found = true;
        }
    }
    
    ESP_LOGI(TAG, "  🎯 Final validation result: %s", found ? "✅ VALID ELM327" : "❌ NOT ELM327");
    return found;
}

// SMART DETECTION: Start the smart detection process
static void start_smart_detection(void) {
    ESP_LOGI(TAG, "🧠 STARTING SMART CHARACTERISTIC DETECTION");
    ESP_LOGI(TAG, "  Device: %s", current_device.name);
    ESP_LOGI(TAG, "  Connection handle: %d", current_device.conn_handle);
    ESP_LOGI(TAG, "  Available characteristics: %d", current_device.char_count);
    
    current_state = ELM327_STATE_SMART_DETECTING;
    current_device.current_write_test = 0;
    current_device.retry_with_crlf = false;
    current_device.last_command_format = 0;
    current_device.detection_complete = false;
    current_device.working_write_handle = 0;
    current_device.working_notify_handle = 0;
    current_device.working_read_handle = 0;
    
    // CRITICAL: Initialize detection buffers ONLY for unknown devices
    ESP_LOGI(TAG, "🔧 ENABLING DETECTION BUFFER MODE");
    init_detection_buffers();  // This sets smart_detection_active = true
    
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    
    // Enable notifications on all notify-capable characteristics
    enable_all_notifications();
    
    // Start smart detection timeout
    ESP_LOGI(TAG, "⏱️ Starting smart detection timeout (%d ms)", SMART_DETECTION_TIMEOUT_MS);
    xTimerStart(smart_detection_timer, 0);
    
    // Start testing writable characteristics
    ESP_LOGI(TAG, "🔍 Starting write characteristic testing sequence");
    strcpy(expected_response, "ELM327");
    try_next_write_characteristic();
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

// ENHANCED: Try writing ATI command to next writable characteristic with \r
static void try_next_write_characteristic(void) {
    ESP_LOGI(TAG, "🔧 TRYING NEXT WRITE CHARACTERISTIC");
    ESP_LOGI(TAG, "  Current test index: %d", current_device.current_write_test);
    ESP_LOGI(TAG, "  Total characteristics: %d", current_device.char_count);
    
    // Find next writable characteristic
    while (current_device.current_write_test < current_device.char_count) {
        char_info_t *ch = &current_device.characteristics[current_device.current_write_test];
        
        if (ch->can_write) {
            ESP_LOGI(TAG, "  📤 Testing %s (handle %d)", ch->uuid_str, ch->handle);
            
            // Test with \r first (most common for ELM327)
            const char *ati_cmd = "ATI\r";
            ESP_LOGI(TAG, "    🔄 Sending ATI command with \\r termination");
            
            esp_err_t ret = ble_write_characteristic(current_device.conn_handle, ch->handle,
                                                   (const uint8_t*)ati_cmd, strlen(ati_cmd));
            
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "    ✅ ATI command sent successfully to %s", ch->uuid_str);
                
                // Try reading from all read characteristics
                ESP_LOGI(TAG, "    📖 Attempting reads from all read characteristics...");
                for (int i = 0; i < current_device.char_count; i++) {
                    if (current_device.characteristics[i].can_read) {
                        ESP_LOGI(TAG, "      📖 Reading from %s (handle %d)", 
                                current_device.characteristics[i].uuid_str, 
                                current_device.characteristics[i].handle);
                        
                        esp_err_t read_ret = ble_read_characteristic(current_device.conn_handle, 
                                                                   current_device.characteristics[i].handle);
                        if (read_ret == ESP_OK) {
                            ESP_LOGI(TAG, "        ✅ Read initiated successfully");
                        } else {
                            ESP_LOGW(TAG, "        ⚠️ Read failed: %s", esp_err_to_name(read_ret));
                        }
                    }
                }
                
                // Start response timer and wait
                ESP_LOGI(TAG, "    ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                xTimerStart(response_timer, 0);
                waiting_for_response = true;
                return;
            } else {
                ESP_LOGW(TAG, "    ⚠️ Failed to send to %s: %s", ch->uuid_str, esp_err_to_name(ret));
            }
        } else {
            ESP_LOGI(TAG, "  ⏭️ Skipping %s (handle %d) - not writable", ch->uuid_str, ch->handle);
        }
        
        current_device.current_write_test++;
    }
    
    // All characteristics tested with \r format, now try \r\n format if needed
    if (current_device.current_write_test >= current_device.char_count && 
        current_device.retry_with_crlf == false) {
        
        ESP_LOGI(TAG, "🔄 ALL CHARACTERISTICS TESTED WITH \\r - RETRYING WITH \\r\\n");
        current_device.retry_with_crlf = true;
        current_device.current_write_test = 0; // Reset for second pass
        try_next_write_characteristic_crlf();
        return;
    }
    
    // Truly finished - no valid ELM327 found
    ESP_LOGW(TAG, "❌ ALL WRITE CHARACTERISTICS TESTED WITH BOTH \\r AND \\r\\n");
    ESP_LOGW(TAG, "  No valid ELM327 response received from any characteristic");
    ESP_LOGW(TAG, "  Device does not appear to be a compatible ELM327");
    
    current_state = ELM327_STATE_ERROR;
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    ble_set_elm327_validated(current_device.conn_handle, false);
}

// NEW: Test characteristics with \r\n format
static void try_next_write_characteristic_crlf(void) {
    ESP_LOGI(TAG, "🔧 TRYING NEXT WRITE CHARACTERISTIC WITH \\r\\n");
    ESP_LOGI(TAG, "  Current test index: %d", current_device.current_write_test);
    ESP_LOGI(TAG, "  Total characteristics: %d", current_device.char_count);
    
    // Find next writable characteristic for \r\n testing
    while (current_device.current_write_test < current_device.char_count) {
        char_info_t *ch = &current_device.characteristics[current_device.current_write_test];
        
        if (ch->can_write) {
            ESP_LOGI(TAG, "  📤 Testing %s (handle %d) with \\r\\n", ch->uuid_str, ch->handle);
            
            const char *ati_cmd = "ATI\r\n";
            ESP_LOGI(TAG, "    🔄 Sending ATI command with \\r\\n termination");
            
            esp_err_t ret = ble_write_characteristic(current_device.conn_handle, ch->handle,
                                                   (const uint8_t*)ati_cmd, strlen(ati_cmd));
            
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "    ✅ ATI command sent successfully to %s with \\r\\n", ch->uuid_str);
                
                // Try reading from all read characteristics
                ESP_LOGI(TAG, "    📖 Attempting reads from all read characteristics...");
                for (int i = 0; i < current_device.char_count; i++) {
                    if (current_device.characteristics[i].can_read) {
                        ESP_LOGI(TAG, "      📖 Reading from %s (handle %d)", 
                                current_device.characteristics[i].uuid_str, 
                                current_device.characteristics[i].handle);
                        
                        esp_err_t read_ret = ble_read_characteristic(current_device.conn_handle, 
                                                                   current_device.characteristics[i].handle);
                        if (read_ret == ESP_OK) {
                            ESP_LOGI(TAG, "        ✅ Read initiated successfully");
                        } else {
                            ESP_LOGW(TAG, "        ⚠️ Read failed: %s", esp_err_to_name(read_ret));
                        }
                    }
                }
                
                // Start response timer and wait
                ESP_LOGI(TAG, "    ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                xTimerStart(response_timer, 0);
                waiting_for_response = true;
                return;
            } else {
                ESP_LOGW(TAG, "    ⚠️ Failed to send to %s: %s", ch->uuid_str, esp_err_to_name(ret));
            }
        } else {
            ESP_LOGI(TAG, "  ⏭️ Skipping %s (handle %d) - not writable", ch->uuid_str, ch->handle);
        }
        
        current_device.current_write_test++;
    }
    
    // All characteristics tested with both formats
    ESP_LOGW(TAG, "❌ ALL WRITE CHARACTERISTICS TESTED WITH BOTH FORMATS");
    ESP_LOGW(TAG, "  No valid ELM327 response received from any characteristic");
    ESP_LOGW(TAG, "  Device does not appear to be a compatible ELM327");
    
    current_state = ELM327_STATE_ERROR;
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    ble_set_elm327_validated(current_device.conn_handle, false);
}

static bool extract_characteristics_from_device_info(void *device_info) {
    ESP_LOGI(TAG, "🔍 EXTRACTING ALL CHARACTERISTICS FOR SMART DETECTION");
    
    if (!device_info) {
        ESP_LOGE(TAG, "❌ Device info is NULL");
        return false;
    }
    
    // Initialize characteristics array
    current_device.char_count = 0;
    
    // Extract characteristics via BLE module using existing function
    uint16_t write_handles[MAX_CHARACTERISTICS];
    uint16_t notify_handles[MAX_CHARACTERISTICS];
    uint16_t read_handles[MAX_CHARACTERISTICS];
    int write_count = 0, notify_count = 0, read_count = 0;
    
    // Use the existing BLE extraction function
    ble_extract_all_writable_characteristics_for_elm327(current_device.conn_handle, 
                                                       write_handles, &write_count,
                                                       notify_handles, &notify_count,
                                                       read_handles, &read_count);
    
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
    
    // First pass: Add all write capabilities
    for (int i = 0; i < write_count && current_device.char_count < MAX_CHARACTERISTICS; i++) {
        char_info_t *ch = &current_device.characteristics[current_device.char_count++];
        ch->handle = write_handles[i];
        ch->properties = 0x08; // Write without response assumed
        ch->can_write = true;
        ch->can_notify = false;
        ch->can_read = false;
        snprintf(ch->uuid_str, sizeof(ch->uuid_str), "WRITE_%d", write_handles[i]);
        ESP_LOGI(TAG, "  Added write characteristic: handle %d", ch->handle);
    }
    
    // Second pass: Add notify capabilities to existing or create new entries
    for (int i = 0; i < notify_count; i++) {
        bool found_existing = false;
        
        // Check if this notify handle matches an existing write handle
        for (int j = 0; j < current_device.char_count; j++) {
            if (current_device.characteristics[j].handle == notify_handles[i]) {
                // Update existing characteristic to include notify
                current_device.characteristics[j].can_notify = true;
                current_device.characteristics[j].properties |= 0x10; // Add notify
                snprintf(current_device.characteristics[j].uuid_str, 
                        sizeof(current_device.characteristics[j].uuid_str), 
                        "WRITE_NOTIFY_%d", notify_handles[i]);
                ESP_LOGI(TAG, "  Updated handle %d: added notify capability", notify_handles[i]);
                found_existing = true;
                break;
            }
        }
        
        // If not found and we have space, add as notify-only
        if (!found_existing && current_device.char_count < MAX_CHARACTERISTICS) {
            char_info_t *ch = &current_device.characteristics[current_device.char_count++];
            ch->handle = notify_handles[i];
            ch->properties = 0x10; // Notify only
            ch->can_write = false;
            ch->can_notify = true;
            ch->can_read = false;
            snprintf(ch->uuid_str, sizeof(ch->uuid_str), "NOTIFY_%d", notify_handles[i]);
            ESP_LOGI(TAG, "  Added notify-only characteristic: handle %d", ch->handle);
        }
    }
    
    // Third pass: Add read capabilities
    for (int i = 0; i < read_count; i++) {
        bool found_existing = false;
        
        // Check if this read handle matches an existing characteristic
        for (int j = 0; j < current_device.char_count; j++) {
            if (current_device.characteristics[j].handle == read_handles[i]) {
                // Update existing characteristic to include read
                current_device.characteristics[j].can_read = true;
                current_device.characteristics[j].properties |= 0x02; // Add read
                ESP_LOGI(TAG, "  Updated handle %d: added read capability", read_handles[i]);
                found_existing = true;
                break;
            }
        }
        
        // If not found and we have space, add as read-only
        if (!found_existing && current_device.char_count < MAX_CHARACTERISTICS) {
            char_info_t *ch = &current_device.characteristics[current_device.char_count++];
            ch->handle = read_handles[i];
            ch->properties = 0x02; // Read only
            ch->can_write = false;
            ch->can_notify = false;
            ch->can_read = true;
            snprintf(ch->uuid_str, sizeof(ch->uuid_str), "READ_%d", read_handles[i]);
            ESP_LOGI(TAG, "  Added read-only characteristic: handle %d", ch->handle);
        }
    }
    
    ESP_LOGI(TAG, "✅ Extracted %d unique characteristics for testing", current_device.char_count);
    
    // Log final characteristic list
    ESP_LOGI(TAG, "📋 FINAL CHARACTERISTIC LIST FOR TESTING:");
    for (int i = 0; i < current_device.char_count; i++) {
        char_info_t *ch = &current_device.characteristics[i];
        ESP_LOGI(TAG, "  %d: %s (handle %d) - %s%s%s", 
                 i + 1, ch->uuid_str, ch->handle,
                 ch->can_write ? "W" : "",
                 ch->can_notify ? "N" : "",
                 ch->can_read ? "R" : "");
    }
    
    return current_device.char_count > 0;
    // Start smart detection process
    start_smart_detection();
}

void elm327_disconnect(void) {
    ESP_LOGI(TAG, "🔌 DISCONNECTING ELM327 - FULL STATE RESET");
    
    // Stop all active timers to prevent race conditions
    if (response_timer && xTimerIsTimerActive(response_timer)) {
        ESP_LOGI(TAG, "  ⏹️ Stopping response timer");
        if (xTimerStop(response_timer, pdMS_TO_TICKS(100)) != pdPASS) {
            ESP_LOGW(TAG, "  ⚠️ Failed to stop response timer");
        }
    }
    
    if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
        ESP_LOGI(TAG, "  ⏹️ Stopping smart detection timer");
        if (xTimerStop(smart_detection_timer, pdMS_TO_TICKS(100)) != pdPASS) {
            ESP_LOGW(TAG, "  ⚠️ Failed to stop smart detection timer");
        }
    }

    clear_response_buffer();
    
    // Reset all state variables
    current_state = ELM327_STATE_DISCONNECTED;
    device_validated = false;
    notifications_enabled = false;
    waiting_for_response = false;
    validation_step = 0;  // CRITICAL: Reset initialization progress
    
    // Reset command/response tracking
    command_count = 0;
    response_count = 0;
    
    // Clear expected response buffer
    memset(expected_response, 0, sizeof(expected_response));
    
    // Reset device info structure
    memset(&current_device, 0, sizeof(current_device));
    
    ESP_LOGI(TAG, "✅ ELM327 state completely reset");
}

// Enhanced initialization process with proper response handling
static void start_elm327_initialization(void) {
    ESP_LOGI(TAG, "🔧 START ELM327 INITIALIZATION");
    current_state = ELM327_STATE_INITIALIZING;
    current_device.initialized = true; // Mark as initialized by our software
    validation_step = 0;
    waiting_for_response = false; // Reset response waiting flag
    
    ESP_LOGI(TAG, "⏳ Starting initialization with working characteristics:");
    ESP_LOGI(TAG, "  📤 Write handle: %d", current_device.working_write_handle);
    ESP_LOGI(TAG, "  📢 Notify handle: %d", current_device.working_notify_handle);
    ESP_LOGI(TAG, "  📖 Read handle: %d", current_device.working_read_handle);
    update_connection_status(STATUS_TESTING);
    send_next_init_command();
}

static void send_next_init_command(void) {
    ESP_LOGI(TAG, "➡️ SEND NEXT INIT COMMAND (step %d)", validation_step);
    
    const char* init_commands[] = {
        "ATZ",    // Reset
        "ATE0",   // Echo off
        "ATL0",   // Linefeeds off  
        "ATS0",   // Spaces off
        "ATH0",   // Headers off
        "ATSP0"   // Auto protocol
    };
    
    if (validation_step < sizeof(init_commands) / sizeof(init_commands[0])) {
        ESP_LOGI(TAG, "  Sending: %s", init_commands[validation_step]);
        
        esp_err_t ret = elm327_send_command(init_commands[validation_step], 
                                          strlen(init_commands[validation_step]));
        
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "  ✅ Command sent, waiting for response...");
            waiting_for_response = true;
            
            // Start response timer for initialization
            ESP_LOGI(TAG, "  ⏱️ Starting initialization response timer (%d ms)", RESPONSE_TIMEOUT_MS);
            xTimerStart(response_timer, 0);
        } else {
            ESP_LOGE(TAG, "  ❌ Failed to send command: %s", esp_err_to_name(ret));
            // Try to continue with next command
            validation_step++;
            send_next_init_command();
        }
    } else {
        ESP_LOGI(TAG, "✅ ELM327 initialization complete");
        current_state = ELM327_STATE_READY;
        waiting_for_response = false;
        
        // Stop response timer if running
        if (response_timer && xTimerIsTimerActive(response_timer)) {
            xTimerStop(response_timer, 0);
        }
        
        ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
        ESP_LOGI(TAG, "🎉 ELM327 READY FOR OBD2 COMMANDS");
        update_connection_status(STATUS_CONNECTED);
    }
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
    
    discovered_device_t *device = (discovered_device_t *)device_info;
    
    // Initialize device structure
    memset(&current_device, 0, sizeof(current_device));
    current_device.conn_handle = conn_handle;
    strcpy(current_device.name, device->name);
    current_device.initialized = false;
    
    ESP_LOGI(TAG, "📋 SMART TEST DETAILS:");
    ESP_LOGI(TAG, "  📱 Device: '%s'", current_device.name);
    ESP_LOGI(TAG, "  🔢 Connection handle: %d", current_device.conn_handle);
    
    // Check if this is a saved device with known working characteristics
    bool has_saved_characteristics = (device->primary_write_handle > 0 && 
                                     (device->primary_notify_handle > 0 || device->primary_read_handle > 0));
    
    if (has_saved_characteristics && ble_is_using_saved_device()) {
        // ========================================================================
        // PATH 1: SAVED DEVICE - SKIP DETECTION, USE GLOBAL BUFFER IMMEDIATELY
        // ========================================================================
        ESP_LOGI(TAG, "🎯 SAVED DEVICE WITH KNOWN CHARACTERISTICS DETECTED");
        ESP_LOGI(TAG, "  Write handle: %d", device->primary_write_handle);
        ESP_LOGI(TAG, "  Notify handle: %d", device->primary_notify_handle);
        ESP_LOGI(TAG, "  Read handle: %d", device->primary_read_handle);
        ESP_LOGI(TAG, "  💡 SKIPPING SMART DETECTION - USING SAVED CONFIG");
        
        // CRITICAL: Ensure detection mode is OFF for saved devices
        smart_detection_active = false;  // Never use detection buffers
        detection_buffer_count = 0;      // No detection buffers needed
        
        // Copy the working characteristics directly
        current_device.working_write_handle = device->primary_write_handle;
        current_device.working_notify_handle = device->primary_notify_handle;
        current_device.working_read_handle = device->primary_read_handle;
        current_device.last_command_format = 0;
        current_device.detection_complete = true;
        current_device.initialized = true;
        
        // Update global device handles for ELM327 use
        elm327_update_device_handles(conn_handle, 
                                   current_device.working_write_handle,
                                   current_device.working_notify_handle,
                                   current_device.working_read_handle,
                                   current_device.last_command_format);
        
        // Enable notifications only on the saved working characteristic
        if (current_device.working_notify_handle > 0) {
            ESP_LOGI(TAG, "📢 Enabling notifications on saved notify handle");
            esp_err_t ret = ble_enable_notifications(conn_handle, current_device.working_notify_handle);
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "✅ Notifications enabled successfully");
            } else {
                ESP_LOGW(TAG, "⚠️ Failed to enable notifications, but continuing");
            }
        }
        
        // Skip smart detection and go directly to ready state
        device_validated = true;
        current_state = ELM327_STATE_READY;
        ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
        
        ESP_LOGI(TAG, "🎉 SAVED DEVICE VALIDATED - READY FOR USE (GLOBAL BUFFER MODE)");
        ble_set_elm327_validated(current_device.conn_handle, true);
        
        return;
        
    } else {
        // ========================================================================
        // PATH 2: UNKNOWN DEVICE - USE DETECTION WITH SEPARATE BUFFERS
        // ========================================================================
        ESP_LOGI(TAG, "🔍 UNKNOWN DEVICE - PROCEEDING WITH SMART DETECTION");
        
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
        
        if (current_device.char_count == 0) {
            ESP_LOGE(TAG, "❌ No characteristics found for testing");
            ble_set_elm327_validated(conn_handle, false);
            return;
        }
        
        // Start smart detection process (this will enable detection buffer mode)
        start_smart_detection();
    }
}

void elm327_connect_final(void *device_info) {
    ESP_LOGI(TAG, "🔗 ELM327 FINAL CONNECTION");
    start_elm327_initialization();
}

// Initialize ELM327 module
esp_err_t elm327_init(void) {
    ESP_LOGI(TAG, "🔧 INITIALIZING ELM327 MODULE");
    
    // Clear response buffer
    clear_response_buffer();
    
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
    
    ESP_LOGI(TAG, "✅ ELM327 module initialized successfully");
    return ESP_OK;
}

// FIXED: Send command with proper buffering support
esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    ESP_LOGI(TAG, "📤 SENDING ELM327 COMMAND");
    ESP_LOGI(TAG, "  Command: \"%.*s\"", len, cmd);
    ESP_LOGI(TAG, "  Length: %d bytes", len);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    // Allow commands during both READY and INITIALIZING states
    if (current_state != ELM327_STATE_READY && current_state != ELM327_STATE_INITIALIZING) {
        ESP_LOGE(TAG, "❌ ELM327 not ready for commands");
        ESP_LOGE(TAG, "  Current state: %s", get_state_name(current_state));
        return ESP_ERR_INVALID_STATE;
    }
    
    // Clear any existing buffered data before sending new command
    clear_response_buffer();
    
    // FIXED: Correct handle validation - connection handle 0 is VALID!
    if (current_device.conn_handle == BLE_HS_CONN_HANDLE_NONE || current_device.working_write_handle == 0) {
        ESP_LOGE(TAG, "❌ Invalid device handles");
        ESP_LOGE(TAG, "  Connection handle: %d (BLE_HS_CONN_HANDLE_NONE = %d)", 
                 current_device.conn_handle, BLE_HS_CONN_HANDLE_NONE);
        ESP_LOGE(TAG, "  Write handle: %d", current_device.working_write_handle);
        return ESP_ERR_INVALID_STATE;
    }
    
    // Validate device handles
    ESP_LOGI(TAG, "✅ Device handles validated:");
    ESP_LOGI(TAG, "  Connection handle: %d", current_device.conn_handle);
    ESP_LOGI(TAG, "  Write handle: %d", current_device.working_write_handle);
    ESP_LOGI(TAG, "  Notify handle: %d", current_device.working_notify_handle);
    ESP_LOGI(TAG, "  Read handle: %d", current_device.working_read_handle);
    
    // Use the line ending format that worked during detection, or default to \r
    char formatted_cmd[256];
    if (current_state == ELM327_STATE_INITIALIZING) {
        // During initialization, use the format that worked during detection
        if (current_device.last_command_format == 1) {
            // Use \r\n format
            snprintf(formatted_cmd, sizeof(formatted_cmd), "%.*s\r\n", len, cmd);
        } else {
            // Use \r format for first pass testing  
            snprintf(formatted_cmd, sizeof(formatted_cmd), "%.*s\r", len, cmd);
        }
    } else {
        // During normal operation, use the detected format
        if (current_device.last_command_format == 1) {
            // Use \r\n format
            snprintf(formatted_cmd, sizeof(formatted_cmd), "%.*s\r\n", len, cmd);
        } else {
            // Use \r format (default)
            snprintf(formatted_cmd, sizeof(formatted_cmd), "%.*s\r", len, cmd);
        }
    }
    
    ESP_LOGI(TAG, "📝 Using line ending format: %s", 
             current_device.last_command_format == 1 ? "\\r\\n" : "\\r");
    
    // Track command for OBD2 parser state
    ESP_LOGI(TAG, "📝 Tracking command for OBD2 state-aware parsing");
    obd2_track_elm327_command(cmd);
    
    esp_err_t ret = ble_write_characteristic(current_device.conn_handle,
                                           current_device.working_write_handle,
                                           (const uint8_t*)formatted_cmd, strlen(formatted_cmd));
    
    if (ret == ESP_OK) {
        command_count++;
        ESP_LOGI(TAG, "✅ Command sent successfully");
        ESP_LOGI(TAG, "📊 Total commands sent: %d", command_count);
        waiting_for_response = true;
        waiting_for_complete_response = true;
    } else {
        ESP_LOGE(TAG, "❌ Failed to send command: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

// Send OBD2 command via ELM327
esp_err_t elm327_send_obd_command(const char *pid) {
    ESP_LOGI(TAG, "📤 SENDING PID COMMAND");
    ESP_LOGI(TAG, "  PID: %s", pid);
    ESP_LOGI(TAG, "  Full command: '%s'", pid);
    ESP_LOGI(TAG, "  Command length: %zu", strlen(pid));
    
    return elm327_send_command(pid, strlen(pid));
}

// Check if ELM327 is ready for commands
bool elm327_is_connected(void) {
    bool is_ready = (current_state == ELM327_STATE_READY);
    bool device_validated_flag = device_validated;
    bool has_working_handles = (current_device.working_write_handle > 0);
    // FIXED: Check connection handle properly
    bool has_connection = (current_device.conn_handle != BLE_HS_CONN_HANDLE_NONE);
    
    ESP_LOGD(TAG, "🔍 ELM327 CONNECTION CHECK:");
    ESP_LOGD(TAG, "  State: %s", get_state_name(current_state));
    ESP_LOGD(TAG, "  Device validated: %s", device_validated_flag ? "YES" : "NO");
    ESP_LOGD(TAG, "  Connection handle: %d (valid: %s)", current_device.conn_handle, has_connection ? "YES" : "NO");
    ESP_LOGD(TAG, "  Working write handle: %d", current_device.working_write_handle);
    ESP_LOGD(TAG, "  Has working handles: %s", has_working_handles ? "YES" : "NO");
    
    return is_ready && device_validated_flag && has_working_handles && has_connection;
}

void elm327_update_device_handles(uint16_t conn_handle, uint16_t write_handle, 
                                 uint16_t notify_handle, uint16_t read_handle, 
                                 int command_format) {
    ESP_LOGI(TAG, "📝 UPDATING GLOBAL DEVICE HANDLES");
    ESP_LOGI(TAG, "   Connection: %d", conn_handle);
    ESP_LOGI(TAG, "   Write: %d", write_handle);
    ESP_LOGI(TAG, "   Notify: %d", notify_handle);
    ESP_LOGI(TAG, "   Read: %d", read_handle);
    ESP_LOGI(TAG, "   Command format: %s", command_format == 1 ? "\\r\\n" : "\\r");
    
    // Update global current_device structure
    current_device.conn_handle = conn_handle;
    current_device.working_write_handle = write_handle;
    current_device.working_notify_handle = notify_handle;
    current_device.working_read_handle = read_handle;
    current_device.last_command_format = command_format;
    current_device.detection_complete = true;
    current_device.initialized = true;
    
    ESP_LOGI(TAG, "✅ Global device handles updated successfully");
}

// Get current state for debugging
elm327_state_t elm327_get_state(void) {
    return current_state;
}

// Start smart detection manually
esp_err_t elm327_start_smart_detection(void) {
    ESP_LOGI(TAG, "🔄 MANUAL SMART DETECTION START");
    
    if (current_state != ELM327_STATE_DISCONNECTED) {
        ESP_LOGW(TAG, "⚠️ Smart detection can only start from disconnected state");
        ESP_LOGW(TAG, "  Current state: %s", get_state_name(current_state));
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

// Legacy functions for compatibility (redirect to smart detection)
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