#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "elm327.h"
#include "ble.h"
#include "obd2.h"
#include "main.h"
#include "types.h"
#include "logger.h"

#define TAG "ELM327"

// Multi-level logging macros for ELM327
// Errors always enabled
#define LOG_E(tag, format, ...) ESP_LOGE(tag, format, ##__VA_ARGS__)

// Level 1: Basic operational logs
#if ELM327_VERBOSE_LOGS >= 1
    #define LOG_I(tag, format, ...) ESP_LOGI(tag, format, ##__VA_ARGS__)
    #define LOG_W(tag, format, ...) ESP_LOGW(tag, format, ##__VA_ARGS__)
    #define LOG_D(tag, format, ...) ESP_LOGD(tag, format, ##__VA_ARGS__)
#else
    #define LOG_I(tag, format, ...)
    #define LOG_W(tag, format, ...)
    #define LOG_D(tag, format, ...)
#endif

// Level 2: Detailed debug logs (for use inside #if ELM327_VERBOSE_LOGS == 2 blocks)
#if ELM327_VERBOSE_LOGS >= 2
    #define LOG_I2(tag, format, ...) ESP_LOGI(tag, format, ##__VA_ARGS__)
#else
    #define LOG_I2(tag, format, ...)
#endif

// Level 3: Ultra-verbose tracing (for use inside #if ELM327_VERBOSE_LOGS == 3 blocks)
#if ELM327_VERBOSE_LOGS >= 3
    #define LOG_I3(tag, format, ...) ESP_LOGI(tag, format, ##__VA_ARGS__)
#else
    #define LOG_I3(tag, format, ...)
#endif

#define ELM327_INIT_DELAY_MS 2000
#define MAX_CHARACTERISTICS 10
#define MAX_UNIVERSAL_BUFFERS 8
// Must match the size of universal_buffer_t.buffer in types.h. A smaller value
// here previously (a) disabled the real overflow guard and (b) truncated OBD
// responses longer than this in process_complete_response().
#define UNIVERSAL_BUFFER_SIZE 1024



// Static state variables
static elm327_state_t current_state = ELM327_STATE_DISCONNECTED;
static TimerHandle_t response_timer = NULL;
static TimerHandle_t smart_detection_timer = NULL;
static TimerHandle_t init_step_timer = NULL;  // Pause between init commands

// One command in flight. Set by elm327_send_command(), cleared when the reply
// ('>') arrives, on response timeout, and on disconnect. In READY a second
// command is refused while it is set. Accessed from obd2_task, display_task,
// the NimBLE host and the timer service task, hence the spinlock.
static portMUX_TYPE command_mux = portMUX_INITIALIZER_UNLOCKED;
static bool command_in_flight = false;
static char expected_response[16] = {0};
static bool device_validated = false;
static bool notifications_enabled = false;
static int command_count = 0;
static int response_count = 0;
static int validation_step = 0;

// Initialization sequence; validation_step indexes into it
static const char *const init_commands[] = {
    "ATZ",    // Reset
    "ATE0",   // Echo off
    "ATL0",   // Linefeeds off
    "ATS0",   // Spaces off
    "ATH0",   // Headers off
    "ATSP0",  // Auto protocol
    "0100",   // PIDs supported 01-20
    "0120",   // PIDs supported 21-40
    "0140",   // PIDs supported 41-60
    "0160"    // PIDs supported 61-80
};
#define INIT_COMMAND_COUNT ((int)(sizeof(init_commands) / sizeof(init_commands[0])))
#define INIT_COMMAND_GAP_MS 100  // Pause between an init response and the next command

static universal_buffer_t universal_buffers[MAX_UNIVERSAL_BUFFERS];
static int universal_buffer_count = 0;

static discovered_device_t* active_device = NULL;
static discovered_device_t* temp_device = NULL;

static void response_timeout_callback(TimerHandle_t timer);
static void smart_detection_timeout_callback(TimerHandle_t timer);
static void init_step_timer_callback(TimerHandle_t timer);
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

static void release_command_slot(void) {
    portENTER_CRITICAL(&command_mux);
    command_in_flight = false;
    portEXIT_CRITICAL(&command_mux);
}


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
    LOG_I(TAG, "%s (%d bytes):", prefix, len);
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
        LOG_I(TAG, "%s|%s|", hex_line, ascii_line);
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
        LOG_I(TAG, "  As string: \"%s\"", printable);
    }
    #endif
}


// CRITICAL FIX: Process a complete response
static void process_complete_response(const char* response) {
    response_count++;
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔄 PROCESSING COMPLETE RESPONSE");
    LOG_I(TAG, "  Raw response: \"%s\"", response);
    LOG_I(TAG, "  Current state: %s", get_state_name(current_state));
    
    
    LOG_I(TAG, "📊 Response statistics:");
    LOG_I(TAG, "  Commands sent: %d", command_count);
    LOG_I(TAG, "  Responses received: %d", response_count);
    #endif
    
    // Stop response timer if it's running
    if (response_timer && xTimerIsTimerActive(response_timer)) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  ⏹️ Stopping response timer");
        #endif
        xTimerStop(response_timer, 0);
    }
    // The prompt ends the command; the next one may go out from here on
    release_command_slot();

    // Make a working copy for cleaning
    char cleaned_response[UNIVERSAL_BUFFER_SIZE];  // CHANGED: Use new constant
    strncpy(cleaned_response, response, sizeof(cleaned_response) - 1);
    cleaned_response[sizeof(cleaned_response) - 1] = '\0';

    // Clean the response
    bool has_content = clean_elm327_response(cleaned_response);

    if (current_state == ELM327_STATE_READY) {
        // Store raw response for logging before it's processed
        if (has_content && logger_is_enabled()) {
            logger_set_pending_raw(response);
        }
        // Even an empty reply completes the command, so the scheduler moves on
        handle_operational_response(has_content ? cleaned_response : "");
        return;
    }

    if (has_content) {
        #if ELM327_VERBOSE_LOGS > 0
        LOG_I(TAG, "  Response after cleaning: \"%s\"", cleaned_response);
        #endif
        
        // Route to appropriate handler based on state
        switch (current_state) {
            case ELM327_STATE_INITIALIZING:
                handle_initialization_response(cleaned_response);
                break;
                
            default:
                #if ELM327_VERBOSE_LOGS == 2
                LOG_W(TAG, "  ⚠️ Unexpected state for response processing: %s", 
                         get_state_name(current_state));
                #endif
                break;
        }
    } else {
        LOG_W(TAG, "  ⚠️ Response has no content after cleaning");
    }
}

// Clean ELM327 response by removing control characters and prompt
static bool clean_elm327_response(char* response) {
    if (!response) return false;
    
    int len = strlen(response);
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔧 Cleaning response: \"%s\" (length: %d)", response, len);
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
    LOG_I(TAG, "  After cleaning: \"%s\" (length: %d)", response, len);
    #endif
    
    // Return true if there's meaningful content left
    bool has_content = (len > 0);
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  Has content: %s", has_content ? "YES" : "NO");
    #endif
    
    return has_content;
}

// FIXED: Notification handler buffers data and waits for complete responses
void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle, struct os_mbuf *om) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "📢 NOTIFICATION RECEIVED");
    LOG_I(TAG, "  Connection handle: %d", conn_handle);
    LOG_I(TAG, "  Attribute handle: %d", attr_handle);
    LOG_I(TAG, "  Data length: %d bytes", OS_MBUF_PKTLEN(om));
    #endif

    // Guard against notifications arriving before a device is set or after
    // elm327_disconnect() cleared active_device (BLE_GAP_EVENT_DISCONNECT).
    if (active_device == NULL) {
        return;
    }

    // Verify this is for our current device
    if (conn_handle != active_device->conn_handle) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_W(TAG, "⚠️ Notification for different connection handle");
        #endif
        return;
    }

    if (current_state != ELM327_STATE_SMART_DETECTING) {
        if (attr_handle != active_device->working_notify_handle) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_D(TAG, "🔇 FILTERED OUT: Handle %d (expected: %d)", 
                    attr_handle, active_device->working_notify_handle);
            LOG_D(TAG, "   This prevents doubled responses from unused subscriptions");
            #endif
            return; // Filter only during normal operation
        }
    } else {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "🧠 SMART DETECTION MODE: Processing notification from handle %d", attr_handle);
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
    LOG_I(TAG, "🔄 Using universal individual buffer system");
    #endif
    process_universal_buffer(attr_handle, data, data_len, true);
}

// FIXED: Read callback buffers data and waits for complete responses
int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "📖 READ CALLBACK");
    LOG_I(TAG, "  Connection handle: %d", conn_handle);
    LOG_I(TAG, "  Error status: %d", error->status);
    #endif

    // A read initiated before disconnect can complete after active_device was
    // cleared by elm327_disconnect(); avoid dereferencing a NULL pointer.
    if (active_device == NULL) {
        return 0;
    }

    if (error->status == 0 && attr && attr->om) {
        uint16_t data_len = OS_MBUF_PKTLEN(attr->om);
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  Read data length: %d bytes", data_len);
        LOG_I(TAG, "  Attribute handle: %d", attr->handle);
        #endif
        if (attr->handle != active_device->working_read_handle) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_D(TAG, "🔇 FILTERED OUT: Handle %d (expected: %d)", 
                     attr->handle, active_device->working_read_handle);
            LOG_D(TAG, "   This prevents doubled responses from unused subscriptions");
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
            LOG_I(TAG, "🔄 Using universal individual buffer system");
            #endif
            process_universal_buffer(attr->handle, data, copy_len, false);
        }
    }
    
    return 0;
}

// Helper function for smart detection responses
static void handle_smart_detection_response(const char* response, uint16_t source_handle, const char* source_type) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🧠 SMART DETECTION MODE - ANALYZING RESPONSE");
    LOG_I(TAG, "  Response from %s (handle %d)", source_type, source_handle);
    LOG_I(TAG, "  Response content: \"%s\"", response);
    #endif
    
    // Validate ELM327 response
    bool is_elm327 = validate_elm327_response(response, expected_response);
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  🎯 Validation result: %s", is_elm327 ? "✅ VALID ELM327" : "❌ NOT ELM327");
    #endif
    
    if (is_elm327) {
        LOG_I(TAG, "🎉 SMART DETECTION SUCCESS VIA %s!", source_type);
        
        // Stop detection timer
        if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
            xTimerStop(smart_detection_timer, 0);
        }
        
        // Determine working handles
        uint16_t write_handle = active_device->all_characteristics[active_device->current_write_test].handle;
        uint16_t notify_handle = (strcmp(source_type, "NOTIFICATION") == 0) ? source_handle : 0;
        uint16_t read_handle = (strcmp(source_type, "READ") == 0) ? source_handle : 0;
        int command_format = active_device->retry_with_crlf ? 1 : 0;
        
        // Mark this device as validated ELM327 (internal)
        active_device->is_elm327 = true;
        active_device->working_write_handle = write_handle;
        active_device->working_notify_handle = notify_handle;
        active_device->working_read_handle = read_handle;
        active_device->last_command_format = command_format;
        
        LOG_I(TAG, "📋 DETECTION RESULTS:");
        LOG_I(TAG, "  📤 Write handle: %d", write_handle);
        LOG_I(TAG, "  📢 Notify handle: %d", notify_handle);
        LOG_I(TAG, "  📖 Read handle: %d", read_handle);
        LOG_I(TAG, "  📝 Command format: %s", command_format ? "\\r\\n" : "\\r");
        
        ble_mark_current_device_as_elm327(active_device->conn_handle, 
                                     write_handle, notify_handle, read_handle, command_format);
        
        // Disconnect and continue testing next device
        //LOG_I(TAG, "⚡ Disconnecting to continue testing other devices");
        //ble_gap_terminate(active_device->conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        
        // DON'T call these during detection:
        // elm327_update_device_handles() ← Operational setup (later)
        // ble_set_elm327_validated() ← Triggers selection (later)
        
    } else {
        // Continue testing next characteristic
        try_next_write_characteristic();
    }
    
}

// Helper function for initialization responses  
static void handle_initialization_response(const char* response) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔧 DEVICE INITIALIZATION MODE");
    LOG_I(TAG, "  Response: \"%s\"", response);
    #endif

    // The "PIDs supported" queries (0100/0120/...) are part of the init sequence;
    // decode their bitmaps so is_supported is filled before polling starts
    if (validation_step >= 0 && validation_step < INIT_COMMAND_COUNT) {
        const char *sent = init_commands[validation_step];
        if (strncmp(sent, "01", 2) == 0) {
            esp_err_t ret = obd2_process_support_response(sent, response);
            if (ret != ESP_OK) {
                LOG_W(TAG, "⚠️ PID support query %s not decoded: %s", sent, esp_err_to_name(ret));
            }
        }
    }

    // Move to next initialization command
    validation_step++;
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  ➡️ Moving to next initialization command");
    #endif

    // Give the adapter a short pause before the next command. This runs in the
    // NimBLE host task, so the pause is a one-shot timer instead of vTaskDelay,
    // which would stall all BLE event processing.
    if (init_step_timer && xTimerStart(init_step_timer, 0) == pdPASS) {
        return;
    }
    LOG_W(TAG, "⚠️ Init step timer unavailable - sending next command immediately");
    send_next_init_command();
}

static void init_step_timer_callback(TimerHandle_t timer) {
    (void)timer;
    // The connection may have dropped or been reset while the timer was pending
    if (current_state != ELM327_STATE_INITIALIZING || active_device == NULL) {
        return;
    }
    send_next_init_command();
}

// Helper function for operational responses
static void handle_operational_response(const char* response) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "📡 OPERATIONAL MODE - OBD2 RESPONSE");
    LOG_I(TAG, "  📤 Forwarding to OBD2 parser: \"%s\"", response);
    #endif
    
    // The OBD2 request scheduler decides what the reply means (ATSH/ATCRA ack or PID
    // data) and sends the next command
    obd2_on_command_complete(response);
}

// Timer callbacks
static void response_timeout_callback(TimerHandle_t timer) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_W(TAG, "⏰ RESPONSE TIMEOUT CALLBACK");
    LOG_W(TAG, "  Current state: %s", get_state_name(current_state));
    LOG_W(TAG, "  Active universal buffers: %d", universal_buffer_count);
    #endif
    
    // Show current buffer states for debugging
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffer_t *buf = &universal_buffers[i];
        #if ELM327_VERBOSE_LOGS == 2
        LOG_W(TAG, "  Buffer %d (handle %d): %d bytes, %s, %s", 
                 i, buf->handle, buf->buffer_pos,
                 buf->is_active ? "ACTIVE" : "inactive",
                 buf->is_complete ? "COMPLETE" : "INCOMPLETE");
        #endif
    }
    
    release_command_slot();

    if (current_state == ELM327_STATE_READY) {
        LOG_W(TAG, "⏰ No reply from ELM327 within %d ms", RESPONSE_TIMEOUT_MS);
        obd2_on_command_timeout();
    } else if (current_state == ELM327_STATE_SMART_DETECTING) {
        LOG_I(TAG, "🧠 SMART DETECTION TIMEOUT");

        // Try next characteristic (will handle \r vs \r\n automatically)
        if (!active_device->retry_with_crlf) {
            // First timeout (\r format) - try same characteristic with \r\n
            LOG_I(TAG, "  Switching to \\r\\n format for same characteristic");
            active_device->retry_with_crlf = true;
            try_next_write_characteristic_crlf();  // Call CRLF function
        } else {
            // Second timeout (\r\n format) - advance to next characteristic with \r
            LOG_I(TAG, "  Both formats failed - advancing to next characteristic");
            active_device->current_write_test++;
            active_device->retry_with_crlf = false;  // Reset to \r format
            try_next_write_characteristic();  // Call CR function
        }
    } else if (current_state == ELM327_STATE_INITIALIZING) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_W(TAG, "⏰ Initialization command timeout");
        LOG_W(TAG, "  Command step: %d", validation_step);
        #endif

        // Move to next command even if current one timed out
        validation_step++;
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  ➡️ Continuing with next initialization command after timeout");
        #endif
        send_next_init_command();
    }
}


static void smart_detection_timeout_callback(TimerHandle_t timer) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_W(TAG, "⏰ SMART DETECTION TIMEOUT");
    LOG_W(TAG, "  No valid ELM327 responses received within timeout period");
    LOG_W(TAG, "  Tested %d/%d write characteristics", 
             active_device->current_write_test, active_device->all_char_count);
    
    // CRITICAL FIX: Clean up detection buffers even on timeout
    LOG_I(TAG, "🧹 CLEANING UP DETECTION BUFFERS AFTER TIMEOUT");
    #endif
    cleanup_universal_buffers();
    
    // Clean up subscriptions
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🧹 CLEANING UP SUBSCRIPTIONS AFTER TIMEOUT");
    #endif
    ble_cleanup_all_characteristic_subscriptions(active_device->conn_handle);
    
    // Mark as failed
    current_state = ELM327_STATE_ERROR;
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    #endif
    
    // Notify BLE layer that validation failed
    ble_set_elm327_validated(active_device->conn_handle, false);
}

// ENHANCED: Response validation that handles both \r and \r\n
static bool validate_elm327_response(const char *response, const char *expected) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔍 VALIDATING ELM327 RESPONSE");
    LOG_I(TAG, "  Raw response: \"%s\"", response);
    LOG_I(TAG, "  Expected contains: \"%s\"", expected);
    #endif
    if (!response || !expected) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_W(TAG, "  ❌ NULL input parameters");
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
    LOG_I(TAG, "  Cleaned response: \"%s\"", cleaned_response);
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
    LOG_I(TAG, "  Uppercase response: \"%s\"", upper_response);
    LOG_I(TAG, "  Uppercase expected: \"%s\"", upper_expected);
    #endif
    
    // Check if expected string is contained in response
    bool found = strstr(upper_response, upper_expected) != NULL;
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  Contains check: %s", found ? "✅ FOUND" : "❌ NOT FOUND");
    #endif
    
    // Additional validation: look for common ELM327 indicators
    if (!found) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  🔍 Checking for alternative ELM327 indicators...");
        #endif
        
        if (strstr(upper_response, "ELM") != NULL) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "    ✅ Found 'ELM' in response");
            #endif
            found = true;
        } else if (strstr(upper_response, "327") != NULL) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "    ✅ Found '327' in response");
            #endif
            found = true;
        } else if (strstr(upper_response, "OK") != NULL && strlen(cleaned_response) < 10) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "    ✅ Found 'OK' response (might be ELM327)");
            #endif
            found = true;
        }
    }
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  🎯 Final validation result: %s", found ? "✅ VALID ELM327" : "❌ NOT ELM327");
    #endif
    return found;
}

// SMART DETECTION: Start the smart detection process
static void start_smart_detection(void) {
    #if ELM327_VERBOSE_LOGS > 0
    LOG_I(TAG, "🧠 STARTING SMART CHARACTERISTIC DETECTION");
    LOG_I(TAG, "  Device: %s", active_device->name);
    LOG_I(TAG, "  Connection handle: %d", active_device->conn_handle);
    LOG_I(TAG, "  Available characteristics: %d", active_device->all_char_count);
    #endif
    
    current_state = ELM327_STATE_SMART_DETECTING;
    active_device->current_write_test = 0;
    active_device->retry_with_crlf = false;
    active_device->last_command_format = 0;
    active_device->working_write_handle = 0;
    active_device->working_notify_handle = 0;
    active_device->working_read_handle = 0;

    // CRITICAL: Initialize universal buffers for smart detection
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔧 INITIALIZING UNIVERSAL BUFFERS FOR DETECTION");
    #endif
    init_universal_buffers();
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    #endif
    
    // Enable notifications on all notify-capable characteristics; testing the
    // write characteristics starts once the last CCCD write has completed
    enable_all_notifications();
}

// Called once every notify-capable characteristic has been handled
static void begin_write_characteristic_tests(void) {
    // Start smart detection timeout
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "⏱️ Starting smart detection timeout (%d ms)", SMART_DETECTION_TIMEOUT_MS);
    #endif
    xTimerStart(smart_detection_timer, 0);

    // Start testing writable characteristics
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔍 Starting write characteristic testing sequence");
    #endif
    strcpy(expected_response, "ELM327");
    try_next_write_characteristic();
}

// SMART DETECTION: Enable notifications on all notify-capable characteristics.
// The CCCD writes are chained - each one starts from the completion callback of
// the previous one - so the NimBLE host task is never put to sleep and only one
// ATT write request is outstanding at a time.
static int notify_enable_index = 0;
static uint32_t notify_enable_generation = 0;  // Invalidates callbacks of an aborted chain

static void enable_next_notification(void);

static int notify_enable_done_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                 struct ble_gatt_attr *attr, void *arg) {
    (void)attr;
    // Stale callback: the chain was restarted, or the device disconnected/reset
    if ((uint32_t)(uintptr_t)arg != notify_enable_generation ||
        current_state != ELM327_STATE_SMART_DETECTING ||
        active_device == NULL || active_device->conn_handle != conn_handle) {
        return 0;
    }

    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  📢 CCCD write for characteristic %d done (status %d)",
          notify_enable_index, error ? error->status : -1);
    #else
    (void)error;
    #endif

    notify_enable_index++;
    enable_next_notification();
    return 0;
}

static void enable_next_notification(void) {
    while (notify_enable_index < active_device->all_char_count) {
        char_info_t *ch = &active_device->all_characteristics[notify_enable_index];
        if (ch->can_notify) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "  📢 Enabling notifications on %s (handle %d)", ch->uuid_str, ch->handle);
            #endif
            esp_err_t ret = ble_enable_notifications_cb(active_device->conn_handle, ch->handle,
                                                        notify_enable_done_cb,
                                                        (void *)(uintptr_t)notify_enable_generation);
            if (ret == ESP_OK) {
                return;  // Continues in notify_enable_done_cb
            }
            #if ELM327_VERBOSE_LOGS == 2
            LOG_W(TAG, "    ⚠️ Failed to enable notifications");
            #endif
        }
        notify_enable_index++;
    }

    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "📊 Notification setup finished for %d characteristics", active_device->all_char_count);
    #endif
    begin_write_characteristic_tests();
}

static void enable_all_notifications(void) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "📢 ENABLING ALL AVAILABLE NOTIFICATIONS");
    #endif
    notify_enable_generation++;
    notify_enable_index = 0;
    enable_next_notification();
}

// ENHANCED: Try writing ATI command to next writable characteristic with \r
static void try_next_write_characteristic(void) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔄 TRY NEXT WRITE CHARACTERISTIC");
    LOG_I(TAG, "  Current test index: %d/%d", active_device->current_write_test, active_device->all_char_count);
    LOG_I(TAG, "  Using CRLF: %s", active_device->retry_with_crlf ? "YES" : "NO");
    #endif
    
    // Deactivate all universal buffers first
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffers[i].is_active = false;
    }
    
    // Find next writable characteristic
    while (active_device->current_write_test < active_device->all_char_count) {
        char_info_t *ch = &active_device->all_characteristics[active_device->current_write_test];
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  Testing %s (handle %d)", ch->uuid_str, ch->handle);
        #endif
        
        if (ch->can_write) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "  📤 Sending ATI command to %s (handle %d)", ch->uuid_str, ch->handle);
            #endif
            
            // CRITICAL FIX: Manually activate universal buffers for this test
            // Activate notify buffer if this characteristic supports notify
            if (ch->can_notify) {
                universal_buffer_t *notify_buf = get_universal_buffer(ch->handle, true);
                if (notify_buf) {
                    notify_buf->is_active = true;
                    #if ELM327_VERBOSE_LOGS == 3
                    LOG_I(TAG, "    🎯 MANUALLY activated notify buffer for handle %d", ch->handle);
                    #endif
                }
            }
            
            // Activate read buffer if this characteristic supports read
            if (ch->can_read) {
                universal_buffer_t *read_buf = get_universal_buffer(ch->handle, false);
                if (read_buf) {
                    read_buf->is_active = true;
                    #if ELM327_VERBOSE_LOGS == 3
                    LOG_I(TAG, "    🎯 MANUALLY activated read buffer for handle %d", ch->handle);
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
                        LOG_I(TAG, "    🎯 MANUALLY activated read buffer for handle %d", read_ch->handle);
                        #endif
                    }
                }
            }
            
            const char* cmd = active_device->retry_with_crlf ? "ATI\r\n" : "ATI\r";
            esp_err_t ret = ble_write_characteristic(active_device->conn_handle, ch->handle, 
                                                   (uint8_t*)cmd, strlen(cmd));
            
            if (ret == ESP_OK) {
                #if ELM327_VERBOSE_LOGS == 2
                LOG_I(TAG, "  ✅ Command sent successfully");
                LOG_I(TAG, "  ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                #endif
                xTimerStart(response_timer, 0);
                return;
            } else {
                #if ELM327_VERBOSE_LOGS == 2
                LOG_W(TAG, "    ⚠️ Failed to send to %s: %s", ch->uuid_str, esp_err_to_name(ret));
                #endif
            }
        } else {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "  ⏭️ Skipping %s (handle %d) - not writable", ch->uuid_str, ch->handle);
            #endif
        }
        
        active_device->current_write_test++;
    }
    
    // All characteristics tested with current format, try with CRLF if not done yet
    if (!active_device->retry_with_crlf) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "🔄 RETRYING ALL CHARACTERISTICS WITH \\r\\n FORMAT");
        #endif
        active_device->retry_with_crlf = true;
        active_device->current_write_test = 0;
        try_next_write_characteristic();
        return;
    }
    
    // All characteristics tested with both formats
    #if ELM327_VERBOSE_LOGS  > 0
    LOG_W(TAG, "❌ ALL WRITE CHARACTERISTICS TESTED WITH BOTH FORMATS");
    LOG_W(TAG, "  No valid ELM327 response received from any characteristic");
    LOG_W(TAG, "  Device does not appear to be a compatible ELM327");
    #endif
    current_state = ELM327_STATE_ERROR;
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    #endif
    ble_set_elm327_validated(active_device->conn_handle, false);
}

// NEW: Test characteristics with \r\n format
static void try_next_write_characteristic_crlf(void) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔧 TRYING NEXT WRITE CHARACTERISTIC WITH \\r\\n");
    LOG_I(TAG, "  Current test index: %d", active_device->current_write_test);
    LOG_I(TAG, "  Total characteristics: %d", active_device->all_char_count);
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
            LOG_I(TAG, "  📤 Testing %s (handle %d) with \\r\\n", ch->uuid_str, ch->handle);
            #endif
            
            // CRITICAL FIX: Manually activate universal buffers for this test
            // Activate notify buffer if this characteristic supports notify
            if (ch->can_notify) {
                universal_buffer_t *notify_buf = get_universal_buffer(ch->handle, true);
                if (notify_buf) {
                    notify_buf->is_active = true;
                    #if ELM327_VERBOSE_LOGS == 3
                    LOG_I(TAG, "    🎯 MANUALLY activated notify buffer for handle %d", ch->handle);
                    #endif
                }
            }
            
            // Activate read buffer if this characteristic supports read
            if (ch->can_read) {
                universal_buffer_t *read_buf = get_universal_buffer(ch->handle, false);
                if (read_buf) {
                    read_buf->is_active = true;
                    #if ELM327_VERBOSE_LOGS == 3
                    LOG_I(TAG, "    🎯 MANUALLY activated read buffer for handle %d", ch->handle);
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
                        LOG_I(TAG, "    🎯 MANUALLY activated read buffer for handle %d", read_ch->handle);
                        #endif
                    }
                }
            }
            
            const char *ati_cmd = "ATI\r\n";
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "    🔄 Sending ATI command with \\r\\n termination");
            #endif
            
            esp_err_t ret = ble_write_characteristic(active_device->conn_handle, ch->handle,
                                                   (const uint8_t*)ati_cmd, strlen(ati_cmd));
            
            if (ret == ESP_OK) {
                #if ELM327_VERBOSE_LOGS == 2
                LOG_I(TAG, "    ✅ ATI command sent successfully to %s with \\r\\n", ch->uuid_str);
                #endif
                
                // Try reading from all read characteristics (buffers are now active)
                #if ELM327_VERBOSE_LOGS == 2
                LOG_I(TAG, "    📖 Attempting reads from all read characteristics...");
                #endif
                for (int i = 0; i < active_device->all_char_count; i++) {
                    if (active_device->all_characteristics[i].can_read) {
                        #if ELM327_VERBOSE_LOGS == 2
                        LOG_I(TAG, "      📖 Reading from %s (handle %d)", 
                                active_device->all_characteristics[i].uuid_str, 
                                active_device->all_characteristics[i].handle);
                        #endif
                        esp_err_t read_ret = ble_read_characteristic(active_device->conn_handle, 
                                                                   active_device->all_characteristics[i].handle);
                        #if ELM327_VERBOSE_LOGS == 2
                        if (read_ret == ESP_OK) {
                            LOG_I(TAG, "        ✅ Read initiated successfully");
                        } else {
                            LOG_W(TAG, "        ⚠️ Read failed: %s", esp_err_to_name(read_ret));
                        }
                        #endif
                    }
                }
                
                // Start response timer and wait
                #if ELM327_VERBOSE_LOGS == 2
                LOG_I(TAG, "    ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                #endif
                xTimerStart(response_timer, 0);
                return;
            } else {
                #if ELM327_VERBOSE_LOGS == 2
                LOG_W(TAG, "    ⚠️ Failed to send \\r\\n command to %s: %s", 
                         ch->uuid_str, esp_err_to_name(ret));
                #endif
            }
        } else {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "  ⏭️ Skipping %s (handle %d) - not writable", ch->uuid_str, ch->handle);
            #endif
        }
        
        active_device->current_write_test++;
    }
    
    // All characteristics tested with both \r and \r\n - truly finished
    #if ELM327_VERBOSE_LOGS > 0
    LOG_W(TAG, "❌ ALL WRITE CHARACTERISTICS TESTED WITH BOTH \\r AND \\r\\n");
    LOG_W(TAG, "  No valid ELM327 response received from any characteristic");
    LOG_W(TAG, "  Device does not appear to be a compatible ELM327");
    #endif
    current_state = ELM327_STATE_ERROR;
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    #endif
    ble_set_elm327_validated(active_device->conn_handle, false);
}

static bool extract_characteristics_from_device_info(void *device_info) {
    if (!device_info) {
        LOG_E(TAG, "❌ NULL device info provided to extract_characteristics_from_device_info");
        return false;
    }
    
    discovered_device_t *device = (discovered_device_t *)device_info;
    
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "📋 EXTRACT CHARACTERISTICS FROM DEVICE INFO");
    LOG_I(TAG, "  Device: %s", device->name);
    LOG_I(TAG, "  BLE already discovered %d characteristics", device->all_char_count);
    #endif
    
    // CRITICAL FIX: DON'T rebuild the characteristics array!
    // The BLE discovery already populated it correctly with UUIDs, properties, and capability flags
    // Just copy the array from the BLE device to the active device
    
    if (device->all_char_count == 0) {
        LOG_E(TAG, "❌ No characteristics discovered by BLE - cannot proceed");
        return false;
    }
    
    // Copy the properly discovered characteristics directly
    active_device->all_char_count = device->all_char_count;
    memcpy(active_device->all_characteristics, device->all_characteristics, 
           sizeof(char_info_t) * device->all_char_count);
    
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "✅ COPIED %d CHARACTERISTICS FROM BLE DISCOVERY:", active_device->all_char_count);
    
    // Log what we actually have
    int write_count = 0, notify_count = 0, read_count = 0;
    for (int i = 0; i < active_device->all_char_count; i++) {
        char_info_t *ch = &active_device->all_characteristics[i];
        LOG_I(TAG, "  [%d] Handle %d: %s (0x%02x) - %s%s%s", 
                 i, ch->handle, ch->uuid_str, ch->properties,
                 ch->can_write ? "W" : "-",
                 ch->can_notify ? "N" : "-", 
                 ch->can_read ? "R" : "-");
        
        if (ch->can_write) write_count++;
        if (ch->can_notify) notify_count++;
        if (ch->can_read) read_count++;
    }
    
    LOG_I(TAG, "📊 CAPABILITY SUMMARY:");
    LOG_I(TAG, "  Writable: %d, Notify-capable: %d, Readable: %d", 
             write_count, notify_count, read_count);
    
    if (write_count == 0) {
        LOG_E(TAG, "❌ No writable characteristics found - cannot test ELM327");
        return false;
    }
    
    LOG_I(TAG, "✅ Ready for ELM327 smart detection testing");
    #endif
    
    return true;
}

void elm327_disconnect(void) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔌 DISCONNECTING ELM327 - FULL STATE RESET");
    #endif
    
    // Stop all active timers to prevent race conditions
    if (response_timer && xTimerIsTimerActive(response_timer)) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  ⏹️ Stopping response timer");
        #endif
        if (xTimerStop(response_timer, pdMS_TO_TICKS(100)) != pdPASS) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_W(TAG, "  ⚠️ Failed to stop response timer");
            #endif
        }
    }
    
    if (smart_detection_timer && xTimerIsTimerActive(smart_detection_timer)) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  ⏹️ Stopping smart detection timer");
        #endif
        if (xTimerStop(smart_detection_timer, pdMS_TO_TICKS(100)) != pdPASS) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_W(TAG, "  ⚠️ Failed to stop smart detection timer");
            #endif
        }
    }

    if (init_step_timer && xTimerIsTimerActive(init_step_timer)) {
        xTimerStop(init_step_timer, pdMS_TO_TICKS(100));
    }

    // NEW: Clean up universal buffers
    cleanup_universal_buffers();
    
    // Reset all state variables
    current_state = ELM327_STATE_DISCONNECTED;
    device_validated = false;
    notifications_enabled = false;
    release_command_slot();
    validation_step = 0;

    // Reset command/response tracking
    command_count = 0;
    response_count = 0;

    // Clear expected response buffer
    memset(expected_response, 0, sizeof(expected_response));

    // Drop reference to BLE-owned device data (BLE layer owns the struct).
    active_device = NULL;

    // Forget any request in flight and the tracked CAN header
    obd2_on_link_reset();
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "✅ ELM327 state completely reset");
    #endif
}

// Enhanced initialization process with proper response handling
static void start_elm327_initialization(void) {
    #if ELM327_VERBOSE_LOGS  > 0
    LOG_I(TAG, "🔧 START ELM327 INITIALIZATION");
    #endif
    current_state = ELM327_STATE_INITIALIZING;
    active_device->initialized = true; // Mark as initialized by our software
    validation_step = 0;
    release_command_slot();
    #if ELM327_VERBOSE_LOGS > 0
    LOG_I(TAG, "⏳ Starting initialization with working characteristics:");
    LOG_I(TAG, "  📤 Write handle: %d", active_device->working_write_handle);
    LOG_I(TAG, "  📢 Notify handle: %d", active_device->working_notify_handle);
    LOG_I(TAG, "  📖 Read handle: %d", active_device->working_read_handle);
    #endif
    update_connection_status(active_device->name,STATUS_TESTING);
    send_next_init_command();
}

static void send_next_init_command(void) {
    #if ELM327_VERBOSE_LOGS > 0
    LOG_I(TAG, "➡️ SEND NEXT INIT COMMAND (step %d)", validation_step);
    #endif
    
    if (validation_step < INIT_COMMAND_COUNT) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  Sending: %s", init_commands[validation_step]);
        #endif
        
        esp_err_t ret = elm327_send_command(init_commands[validation_step], 
                                          strlen(init_commands[validation_step]));
        
        if (ret == ESP_OK) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "  ✅ Command sent, waiting for response...");
            #endif
            // elm327_send_command() has already started the response timer
        } else {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_E(TAG, "  ❌ Failed to send command: %s", esp_err_to_name(ret));
            #endif
            // Try to continue with next command
            validation_step++;
            send_next_init_command();
        }
    } else {
        #if ELM327_VERBOSE_LOGS > 0
        LOG_I(TAG, "✅ ELM327 initialization complete");
        #endif
        // ATZ reset the adapter's header to the default; the scheduler must
        // start from the same state
        obd2_on_link_reset();
        release_command_slot();

        // Stop response timer if running
        if (response_timer && xTimerIsTimerActive(response_timer)) {
            xTimerStop(response_timer, 0);
        }

        device_validated = true;
        current_state = ELM327_STATE_READY;
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
        LOG_I(TAG, "🎉 ELM327 READY FOR OBD2 COMMANDS");
        #endif
        //update_connection_status(active_device->name, STATUS_CONNECTED);
    }
}

// MAIN ENTRY POINT: Smart ELM327 device testing
void elm327_test_device(uint16_t conn_handle, void *device_info) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🧪 TESTING UNKNOWN ELM327 DEVICE");
    LOG_I(TAG, "   Connection handle: %d", conn_handle);
    LOG_I(TAG, "   Note: Saved devices bypass this function");
    #endif
    
    if (!device_info) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_E(TAG, "❌ NULL device info provided");
        #endif
        ble_set_elm327_validated(conn_handle, false);
        return;
    }
    discovered_device_t *device = (discovered_device_t *)device_info;
    #if ELM327_VERBOSE_LOGS > 0
    LOG_I(TAG, "🎯 Setting device as active: %s", device->name);
    #endif
    
    esp_err_t ret = elm327_set_active_device(device);

    active_device->conn_handle = conn_handle;
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "✅ Set active_device.conn_handle to %d", conn_handle);
    #endif

    // Always do smart detection - we only get here for unknown devices
    if (extract_characteristics_from_device_info(device_info)) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "📋 EXTRACTED %d CHARACTERISTICS FOR TESTING", active_device->all_char_count);
        #endif

        if (active_device->all_char_count > 0) {
            start_smart_detection();
        } else {
            LOG_E(TAG, "❌ No characteristics found");
            ble_set_elm327_validated(conn_handle, false);
        }
    } else {
        LOG_E(TAG, "❌ Failed to extract characteristics");
        ble_set_elm327_validated(conn_handle, false);
    }
}

void elm327_connect_final(void *device_info) {
    #if ELM327_VERBOSE_LOGS > 0
    LOG_I(TAG, "🔗 ELM327 FINAL CONNECTION");
    #endif
    discovered_device_t *device = (discovered_device_t *)device_info;
    elm327_set_active_device(device);
    start_elm327_initialization();
}

// Initialize ELM327 module
esp_err_t elm327_init(void) {
    #if ELM327_VERBOSE_LOGS > 0
    LOG_I(TAG, "🔧 INITIALIZING ELM327 MODULE");
    #endif
    
    // Clear response buffer
    init_universal_buffers();
    
    // Create timers
    response_timer = xTimerCreate("response_timer", pdMS_TO_TICKS(RESPONSE_TIMEOUT_MS), 
                                 pdFALSE, NULL, response_timeout_callback);
    smart_detection_timer = xTimerCreate("smart_detection_timer", pdMS_TO_TICKS(SMART_DETECTION_TIMEOUT_MS),
                                        pdFALSE, NULL, smart_detection_timeout_callback);
    init_step_timer = xTimerCreate("elm_init_step", pdMS_TO_TICKS(INIT_COMMAND_GAP_MS),
                                   pdFALSE, NULL, init_step_timer_callback);

    if (!response_timer || !smart_detection_timer || !init_step_timer) {
        LOG_E(TAG, "❌ Failed to create timers");
        return ESP_ERR_NO_MEM;
    }
    
    #if ELM327_VERBOSE_LOGS  > 0
    LOG_I(TAG, "✅ ELM327 module initialized successfully");
    #endif
    return ESP_OK;
}

// FIXED: Send command with proper buffering support
esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    #if ELM327_VERBOSE_LOGS > 0
    LOG_I(TAG, "📤 SENDING ELM327 COMMAND");
    LOG_I(TAG, "  Command: \"%.*s\"", len, cmd);
    LOG_I(TAG, "  Length: %d bytes", len);
    LOG_I(TAG, "  Current state: %s", get_state_name(current_state));
    #endif
    
    // Allow commands during both READY and INITIALIZING states
    if (current_state != ELM327_STATE_READY && current_state != ELM327_STATE_INITIALIZING) {
        LOG_E(TAG, "❌ ELM327 not ready for commands");
        LOG_E(TAG, "  Current state: %s", get_state_name(current_state));
        return ESP_ERR_INVALID_STATE;
    }
    
    // FIXED: Correct handle validation - connection handle 0 is VALID!
    if (active_device == NULL || active_device->conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        LOG_E(TAG, "❌ Invalid connection handle");
        return ESP_ERR_INVALID_STATE;
    }

    if (active_device->working_write_handle == 0) {
        LOG_E(TAG, "❌ No write handle available");
        return ESP_ERR_INVALID_STATE;
    }

    // A new command would make the ELM327 abort the one in progress ("STOPPED").
    // During initialization the init sequence itself waits for each reply.
    bool busy = false;
    portENTER_CRITICAL(&command_mux);
    if (command_in_flight && current_state == ELM327_STATE_READY) {
        busy = true;
    } else {
        command_in_flight = true;
    }
    portEXIT_CRITICAL(&command_mux);
    if (busy) {
        LOG_W(TAG, "⏳ Command \"%.*s\" refused - previous command still in progress", len, cmd);
        return ESP_ERR_NOT_FINISHED;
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
    
    // Start the response timer before writing: a fast reply stops it from the
    // NimBLE context, and that stop must not be overtaken by a late start
    if (response_timer) {
        xTimerStart(response_timer, 0);
    }

    // Send command via BLE
    esp_err_t ret = ble_write_characteristic(active_device->conn_handle,
                                   active_device->working_write_handle,  // From central storage!
                                   (const uint8_t*)formatted_cmd, cmd_len);

    if (ret == ESP_OK) {
        command_count++;
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "✅ Command sent successfully");
        LOG_I(TAG, "  📊 Total commands sent: %d", command_count);
        #endif
    } else {
        if (response_timer) {
            xTimerStop(response_timer, 0);
        }
        release_command_slot();
        LOG_E(TAG, "❌ Failed to send command: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

// Send OBD2 command via ELM327
esp_err_t elm327_send_obd_command(const char *pid) {
    #if ELM327_VERBOSE_LOGS > 0 
    LOG_I(TAG, "📤 SENDING PID COMMAND");
    LOG_I(TAG, "  PID: %s", pid);
    LOG_I(TAG, "  Full command: '%s'", pid);
    LOG_I(TAG, "  Command length: %zu", strlen(pid));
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
    LOG_D(TAG, "🔍 ELM327 CONNECTION CHECK:");
    LOG_D(TAG, "  State: %s", get_state_name(current_state));
    LOG_D(TAG, "  Device validated: %s", device_validated_flag ? "YES" : "NO");
    LOG_D(TAG, "  Connection handle: %d (valid: %s)", active_device->conn_handle, has_connection ? "YES" : "NO");
    LOG_D(TAG, "  Working write handle: %d", active_device->working_write_handle);
    LOG_D(TAG, "  Has working handles: %s", has_working_handles ? "YES" : "NO");
    #endif
    return is_ready && device_validated_flag && has_working_handles && has_connection;
}

void elm327_update_device_handles(uint16_t conn_handle, uint16_t write_handle,
                                 uint16_t notify_handle, uint16_t read_handle, 
                                 int command_format) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "📝 UPDATING GLOBAL DEVICE HANDLES");
    LOG_I(TAG, "   Connection: %d", conn_handle);
    LOG_I(TAG, "   Write: %d", write_handle);
    LOG_I(TAG, "   Notify: %d", notify_handle);
    LOG_I(TAG, "   Read: %d", read_handle);
    LOG_I(TAG, "   Command format: %s", command_format == 0 ? "\\r" : "\\r\\n");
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
    LOG_I(TAG, "✅ Global device handles updated successfully");
    #endif
}

// Get current state for debugging
elm327_state_t elm327_get_state(void) {
    return current_state;
}

// Start smart detection manually
esp_err_t elm327_start_smart_detection(void) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔄 MANUAL SMART DETECTION START");
    #endif
    
    if (current_state != ELM327_STATE_DISCONNECTED) {
        #if ELM327_VERBOSE_LOGS == 2
        LOG_W(TAG, "⚠️ Smart detection can only start from disconnected state");
        LOG_W(TAG, "  Current state: %s", get_state_name(current_state));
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
    LOG_I(TAG, "📊 ELM327 DATA CALLBACK");
    LOG_I(TAG, "  Data length: %d bytes", len);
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
            LOG_I(TAG, "📋 Found existing universal buffer %d for handle %d", i, handle);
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
        LOG_I(TAG, "📋 Created universal buffer %d for handle %d (%s, active: %s)", 
                 universal_buffer_count, handle, 
                 is_notification ? "NOTIFY" : "READ",
                 buf->is_active ? "YES" : "NO");
        #endif
        universal_buffer_count++;
        return buf;
    }
    #if ELM327_VERBOSE_LOGS == 2
    LOG_W(TAG, "⚠️ No space for new universal buffer (handle %d)", handle);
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
    LOG_I(TAG, "📥 UNIVERSAL BUFFER %d (handle %d, %s):",
             handle, handle, is_notification ? "NOTIFY" : "READ");
    LOG_I(TAG, "  Active: %s, Incoming: %d bytes",
             buf->is_active ? "YES" : "NO", len);
    #endif

    // Overflow guard MUST run in every build (was previously gated behind
    // ELM327_VERBOSE_LOGS == 2). buffer_pos accumulates fragments until a '>'
    // terminator; a response that never terminates would overflow buf->buffer.
    if (buf->buffer_pos + len >= sizeof(buf->buffer) - 1) {
        ESP_LOGW(TAG, "⚠️ Universal buffer %d overflow, clearing", handle);
        buf->buffer_pos = 0;
        buf->buffer[0] = '\0';
    }

    // Clamp a single oversized fragment so it can never exceed the buffer.
    if (len >= sizeof(buf->buffer) - 1) {
        len = sizeof(buf->buffer) - 1;
    }

    memcpy(buf->buffer + buf->buffer_pos, data, len);
    buf->buffer_pos += len;
    buf->buffer[buf->buffer_pos] = '\0';
    buf->last_activity = xTaskGetTickCount();
    #if ELM327_VERBOSE_LOGS > 0
    LOG_I(TAG, "  Buffer content: \"%s\"", buf->buffer);
    #endif

    
    // Check if response is complete
    if (!buf->is_complete && strstr(buf->buffer, ">") != NULL) {
        buf->is_complete = true;
        #if ELM327_VERBOSE_LOGS > 0
        LOG_I(TAG, "  ✅ COMPLETE RESPONSE in buffer %d", handle);
        #endif
        
        // SOURCE ENFORCEMENT: Only process if this is the active characteristic
        if (!buf->is_active) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_W(TAG, "  ⚠️ IGNORING complete response from inactive handle %d", handle);
            LOG_W(TAG, "      Working notify: %d, Working read: %d", 
                     active_device->working_notify_handle, 
                     active_device->working_read_handle);
            LOG_W(TAG, "      This indicates incomplete BLE cleanup!");
            #endif
            
            // Clear the buffer but don't process
            buf->buffer_pos = 0;
            buf->buffer[0] = '\0';
            buf->is_complete = false;
            return false;
        }
        
        // Process the response from the active characteristic
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  🎯 PROCESSING response from ACTIVE handle %d", handle);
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
    LOG_I(TAG, "📋 UPDATING UNIVERSAL BUFFER ACTIVE STATUS");
    LOG_I(TAG, "  Working notify: %d, Working read: %d", 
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
            LOG_I(TAG, "  Buffer %d (handle %d): %s -> %s", 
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
    LOG_I(TAG, "🧹 CLEANING UP UNIVERSAL BUFFERS");
    LOG_I(TAG, "  Active buffers: %d", universal_buffer_count);
    
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffer_t *buf = &universal_buffers[i];
        LOG_I(TAG, "  Buffer %d: handle %d, %d bytes, %s, %s", 
                 i, buf->handle, buf->buffer_pos, 
                 buf->is_complete ? "COMPLETE" : "INCOMPLETE",
                 buf->is_active ? "ACTIVE" : "inactive");
    }
    
    LOG_I(TAG, "✅ Universal buffers cleaned up");
    #endif
    universal_buffer_count = 0;
}

static void init_universal_buffers(void) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I(TAG, "🔧 INITIALIZING UNIVERSAL BUFFERS");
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
    LOG_I(TAG, "✅ Universal buffers initialized");
    #endif
}

esp_err_t elm327_set_active_device(const discovered_device_t* device) {
    active_device = device;  // Just store pointer, BLE owns the data
    #if ELM327_VERBOSE_LOGS == 2
    if (device)
        LOG_I(TAG, "🎯 Active device set: %s", device->name);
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
    LOG_I(TAG, "🏗️ CREATING DEVICE CONFIG FROM DISCOVERED DEVICE");
    device_config_t config = {0};  // Initialize to zero

    if (!device) {
        LOG_E(TAG, "❌ Invalid device pointer");
        return config;
    }

    LOG_I(TAG, "  📱 Device name: '%s'", device->name);
    LOG_I(TAG, "  🔧 Service UUID in device: '%s' (len=%zu)",
          device->service_uuid, strlen(device->service_uuid));
    LOG_I(TAG, "  📤 Working write handle: %d", device->working_write_handle);
    LOG_I(TAG, "  📢 Working notify handle: %d", device->working_notify_handle);
    LOG_I(TAG, "  📖 Working read handle: %d", device->working_read_handle);

    // Copy device basic info
    strncpy(config.device_name, device->name, sizeof(config.device_name) - 1);
    config.device_name[sizeof(config.device_name) - 1] = '\0';

    // Convert address to string
    char addr_str[18];
    addr_to_string(&device->addr, addr_str, sizeof(addr_str));
    strncpy(config.device_address, addr_str, sizeof(config.device_address) - 1);
    config.device_address[sizeof(config.device_address) - 1] = '\0';
    LOG_I(TAG, "  📱 Device: %s (%s)", config.device_name, config.device_address);

    // Find service UUID
    bool service_found = false;
    if (device->service_uuid[0] != '\0') {
        strncpy(config.service_uuid, device->service_uuid, sizeof(config.service_uuid) - 1);
        config.service_uuid[sizeof(config.service_uuid) - 1] = '\0';
        service_found = true;
        LOG_I(TAG, "  ✅ Service UUID copied from device: '%s'", config.service_uuid);
    } else {
        LOG_W(TAG, "  ⚠️ Service UUID is EMPTY in discovered_device, trying lookup from handle");
        // Fallback: Look up service UUID from working write handle
        if (device->working_write_handle > 0) {
            if (find_service_uuid_for_handle(device->working_write_handle, config.service_uuid, sizeof(config.service_uuid))) {
                service_found = true;
                LOG_I(TAG, "  ✅ Service UUID found via handle lookup: '%s'", config.service_uuid);
            } else {
                LOG_E(TAG, "  ❌ Failed to find service UUID for handle %d", device->working_write_handle);
            }
        } else {
            LOG_E(TAG, "  ❌ No working write handle available");
        }
    }
    
    // Find write characteristic UUID
    bool write_char_found = false;
    for (int i = 0; i < device->all_char_count; i++) {
        if (device->all_characteristics[i].handle == device->working_write_handle) {
            strncpy(config.write_char_uuid, device->all_characteristics[i].uuid_str, 
                    sizeof(config.write_char_uuid) - 1);
            config.write_char_uuid[sizeof(config.write_char_uuid) - 1] = '\0';
            write_char_found = true;
            #if ELM327_VERBOSE_LOGS == 2
            LOG_I(TAG, "  ✍️ Write Char: %s", config.write_char_uuid);
            #endif
            break;
        }
    }
    
    #if ELM327_VERBOSE_LOGS > 0
    if (!write_char_found) {
        LOG_W(TAG, "  ⚠️ Write characteristic UUID not found for handle %d", device->working_write_handle);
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
            LOG_I(TAG, "  📨 Response Char: %s", config.response_char_uuid);
            #endif
            break;
        }
    }
    
    #if ELM327_VERBOSE_LOGS  > 0
    if (!response_char_found) {
        LOG_W(TAG, "  ⚠️ Response characteristic UUID not found for handle %d", response_handle);
    }
    #endif
    
    // Set response method based on what was found working
    if (device->working_notify_handle != 0) {
        config.response_method = CONFIG_RESPONSE_METHOD_NOTIFY;
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  📢 Response Method: NOTIFY");
        #endif
    } else if (device->working_read_handle != 0) {
        config.response_method = CONFIG_RESPONSE_METHOD_READ;
        #if ELM327_VERBOSE_LOGS == 2
        LOG_I(TAG, "  📖 Response Method: READ");
        #endif
    } else {
        config.response_method = CONFIG_RESPONSE_METHOD_NOTIFY;  // Default fallback
        #if ELM327_VERBOSE_LOGS == 2
        LOG_W(TAG, "  ⚠️ No working response handle found, defaulting to NOTIFY");
        #endif
    }
    
    // Mark as valid if we have minimum required data
    config.valid = (strlen(config.device_name) > 0 &&
                   strlen(config.device_address) > 0 &&
                   write_char_found &&
                   response_char_found);
    
    #if ELM327_VERBOSE_LOGS == 2
    if (config.valid) {
        LOG_I(TAG, "✅ Device config created successfully");
    } else {
        LOG_W(TAG, "⚠️ Device config created but marked as invalid due to missing data");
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
    LOG_I(TAG, "🎯 Active device set: %s", device->name);
    #endif
    return ESP_OK;
}

const discovered_device_t* elm327_get_temp_device(void) {
    return temp_device;
}


void elm327_cleanup_device_buffers_for_handle(uint16_t conn_handle) {
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I("ELM327", "🧹 Cleaning ELM327 buffers for handle %d", conn_handle);
    #endif
    
    int buffers_cleared = 0;
    
    // Clear universal buffers NOT associated with the selected connection
    for (int i = 0; i < universal_buffer_count; i++) {
        universal_buffer_t *buf = &universal_buffers[i];
        
        if (buf->handle > 0 && buf->handle != conn_handle) {
            #if ELM327_VERBOSE_LOGS == 2
            LOG_D("ELM327", "  Clearing buffer %d (handle %d)", i, buf->handle);
            #endif
            memset(buf, 0, sizeof(universal_buffer_t));
            buffers_cleared++;
        }
    }
    
    // Compact the buffers array - keep only buffers for selected device
    int write_index = 0;
    for (int read_index = 0; read_index < universal_buffer_count; read_index++) {
        universal_buffer_t *buf = &universal_buffers[read_index];
        
        // Keep buffers for the selected device or empty buffers
        if (buf->handle == conn_handle || buf->handle == 0) {
            if (write_index != read_index) {
                universal_buffers[write_index] = universal_buffers[read_index];
            }
            write_index++;
        }
    }
    
    universal_buffer_count = write_index;
    
    #if ELM327_VERBOSE_LOGS == 2
    LOG_I("ELM327", "✅ Cleared %d discovery buffers, %d operational buffers remaining", 
             buffers_cleared, universal_buffer_count);
    #endif
}