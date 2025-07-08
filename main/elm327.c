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

// Enhanced device info structure for smart detection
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
static void try_next_write_characteristic_crlf(void);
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

// ENHANCED: Extract ALL characteristics from device info using BLE helper
static bool extract_characteristics_from_device_info(void *device_info) {
    ESP_LOGI(TAG, "🔍 EXTRACTING ALL CHARACTERISTICS FOR SMART DETECTION");
    
    current_device.char_count = 0;
    
    // Get characteristics from BLE module
    uint16_t write_handles[MAX_CHARACTERISTICS];
    uint16_t notify_handles[MAX_CHARACTERISTICS];
    uint16_t read_handles[MAX_CHARACTERISTICS];
    int write_count = 0, notify_count = 0, read_count = 0;
    
    // Use enhanced extraction function to get ALL writable characteristics
    ble_extract_all_writable_characteristics_for_elm327(current_device.conn_handle,
                                                       write_handles, &write_count,
                                                       notify_handles, &notify_count,
                                                       read_handles, &read_count);
    
    ESP_LOGI(TAG, "📊 BLE EXTRACTION RESULTS:");
    ESP_LOGI(TAG, "  Write handles: %d", write_count);
    ESP_LOGI(TAG, "  Notify handles: %d", notify_count);
    ESP_LOGI(TAG, "  Read handles: %d", read_count);
    
    // Build comprehensive characteristic list
    // First pass: Add all writable characteristics
    for (int i = 0; i < write_count && current_device.char_count < MAX_CHARACTERISTICS; i++) {
        char_info_t *ch = &current_device.characteristics[current_device.char_count++];
        ch->handle = write_handles[i];
        ch->properties = 0x0C; // Assume Write+WriteNoRsp initially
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
    
    // Log final comprehensive characteristic list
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
            
            esp_err_t ret = ble_write_characteristic(current_device.conn_handle, 
                                                   ch->handle,
                                                   (const uint8_t*)ati_cmd, strlen(ati_cmd));
            
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "    ✅ ATI command sent successfully to %s", ch->uuid_str);
                command_count++;
                
                // Store which command format we used for this test
                current_device.last_command_format = 0; // 0 = \r
                
                // Also try reading from all read characteristics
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
                        vTaskDelay(pdMS_TO_TICKS(50)); // Small delay between reads
                    }
                }
                
                // Start response timer and wait
                ESP_LOGI(TAG, "    ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                xTimerStart(response_timer, 0);
                waiting_for_response = true;
                
                // Move to next characteristic index for next attempt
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
            
            esp_err_t ret = ble_write_characteristic(current_device.conn_handle, 
                                                   ch->handle,
                                                   (const uint8_t*)ati_cmd, strlen(ati_cmd));
            
            if (ret == ESP_OK) {
                ESP_LOGI(TAG, "    ✅ ATI command sent successfully to %s", ch->uuid_str);
                command_count++;
                
                // Store which command format we used
                current_device.last_command_format = 1; // 1 = \r\n
                
                // Read from all read characteristics
                for (int i = 0; i < current_device.char_count; i++) {
                    char_info_t *read_ch = &current_device.characteristics[i];
                    if (read_ch->can_read) {
                        esp_err_t read_ret = ble_read_characteristic(current_device.conn_handle, read_ch->handle);
                        vTaskDelay(pdMS_TO_TICKS(50));
                    }
                }
                
                ESP_LOGI(TAG, "    ⏱️ Starting response timer (%d ms)", RESPONSE_TIMEOUT_MS);
                xTimerStart(response_timer, 0);
                waiting_for_response = true;
                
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
    
    // All done with both formats
    ESP_LOGW(TAG, "❌ ALL CHARACTERISTICS TESTED WITH BOTH FORMATS");
    current_state = ELM327_STATE_ERROR;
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
    current_device.initialized = false; // Device not initialized yet
    
    ESP_LOGI(TAG, "📋 SMART TEST DETAILS:");
    ESP_LOGI(TAG, "  📱 Device: '%s'", current_device.name);
    ESP_LOGI(TAG, "  🔢 Connection handle: %d", current_device.conn_handle);
    ESP_LOGI(TAG, "  🔧 Device initialized: %s", current_device.initialized ? "YES" : "NO");
    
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

static bool is_prompt_only_response(const char* response) {
    if (!response) return false;
    
    ESP_LOGI(TAG, "🔍 Checking if prompt-only: \"%s\"", response);
    
    // Remove whitespace and control characters
    char cleaned[64];
    int clean_idx = 0;
    
    for (int i = 0; response[i] && clean_idx < sizeof(cleaned) - 1; i++) {
        char c = response[i];
        if (c != '\r' && c != '\n' && c != ' ' && c != '\t') {
            cleaned[clean_idx++] = c;
        }
    }
    cleaned[clean_idx] = '\0';
    
    ESP_LOGI(TAG, "  Cleaned: \"%s\"", cleaned);
    
    // Check if it's just a prompt character
    if (strcmp(cleaned, ">") == 0) {
        ESP_LOGI(TAG, "  ✅ Is prompt-only response");
        return true;
    }
    
    // Check if it's empty after cleaning
    if (strlen(cleaned) == 0) {
        ESP_LOGI(TAG, "  ✅ Is empty response");
        return true;
    }
    
    ESP_LOGI(TAG, "  ❌ Is NOT prompt-only response");
    return false;
}

// Enhanced notification handler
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

    char response[MAX_RESPONSE_SIZE];
        int copy_len = (data_len < MAX_RESPONSE_SIZE - 1) ? data_len : MAX_RESPONSE_SIZE - 1;
        memcpy(response, data, copy_len);
        response[copy_len] = '\0';
        
        ESP_LOGI(TAG, "  Response as string: \"%s\"", response);
    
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
            
            ESP_LOGI(TAG, "  🔧 Command format that worked: %s", 
                     current_device.last_command_format == 0 ? "\\r" : "\\r\\n");
            
            current_device.detection_complete = true;
            device_validated = true;
            current_state = ELM327_STATE_READY;
            ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
            
            ESP_LOGI(TAG, "✅ SMART DETECTION COMPLETE - ELM327 VALIDATED");
            ble_set_elm327_validated(current_device.conn_handle, true);
            return;
        }
    }
    
    if (current_state == ELM327_STATE_READY) {
        ESP_LOGI(TAG, "📡 OPERATIONAL MODE - OBD2 RESPONSE");
        
        // Convert to string for filtering
        
        response[copy_len] = '\0';
        
        // Filter out prompt-only responses
        if (!clean_elm327_response(response)) {
            ESP_LOGI(TAG, "  📝 Ignoring prompt-only response: \"%s\"", response);
            return;
        }
        
        ESP_LOGI(TAG, "  📤 Forwarding to OBD2 parser");
        
        // Forward to OBD2 module for parsing
        obd2_parse_response(data, data_len);
        
    } else {
        ESP_LOGW(TAG, "⚠️ Unexpected response in state: %s", get_state_name(current_state));
        ESP_LOGW(TAG, "  Response: \"%s\"", response);
    }
}

// Enhanced read callback with better response validation
int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg) {
    ESP_LOGI(TAG, "📖 READ CALLBACK");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Error status: %d", error->status);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    if (error->status == 0 && attr && attr->om) {
        uint16_t data_len = OS_MBUF_PKTLEN(attr->om);
        ESP_LOGI(TAG, "  Read data length: %d bytes", data_len);
        ESP_LOGI(TAG, "  Attribute handle: %d", attr->handle);
        
        if (data_len > 0) {
            uint8_t data[MAX_RESPONSE_SIZE];
            int copy_len = (data_len < MAX_RESPONSE_SIZE - 1) ? data_len : MAX_RESPONSE_SIZE - 1;
            os_mbuf_copydata(attr->om, 0, copy_len, data);
            data[copy_len] = '\0';
            
            log_raw_data("📖 READ DATA", data, copy_len);
            
            if (current_state == ELM327_STATE_SMART_DETECTING) {
                // Find which characteristic this read came from
                const char *char_name = "UNKNOWN";
                for (int i = 0; i < current_device.char_count; i++) {
                    if (current_device.characteristics[i].handle == attr->handle) {
                        char_name = current_device.characteristics[i].uuid_str;
                        break;
                    }
                }
                
                char response[MAX_RESPONSE_SIZE];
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
            
            // Process response if we didn't return early from smart detection
            process_elm327_response(data, copy_len);
        }
    } else {
        ESP_LOGW(TAG, "⚠️ No data in read callback");
    }
    
    return 0;
}

// Timer callbacks
static void response_timeout_callback(TimerHandle_t timer) {
    ESP_LOGW(TAG, "⏰ RESPONSE TIMEOUT CALLBACK");
    ESP_LOGW(TAG, "  Current state: %s", get_state_name(current_state));
    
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

static void smart_detection_timeout_callback(TimerHandle_t timer) {
    ESP_LOGE(TAG, "⏰ SMART DETECTION GLOBAL TIMEOUT");
    ESP_LOGE(TAG, "  No valid ELM327 response within %d ms", SMART_DETECTION_TIMEOUT_MS);
    ESP_LOGE(TAG, "  Device does not appear to be ELM327 compatible");
    
    current_state = ELM327_STATE_ERROR;
    waiting_for_response = false;
    
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    ble_set_elm327_validated(current_device.conn_handle, false);
}

// Process ELM327 response (operational mode)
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
        
        // Move to next initialization command
        validation_step++;
        ESP_LOGI(TAG, "  ➡️ Moving to next initialization command");
        
        // Small delay before next command to ensure device processes current command
        vTaskDelay(pdMS_TO_TICKS(100));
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

// ELM327 initialization and command sending (rest of functions remain the same...)
esp_err_t elm327_init(void) {
    ESP_LOGI(TAG, "🔧 INITIALIZING ELM327 MODULE");
    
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

bool elm327_is_connected(void) {
    bool is_ready = (current_state == ELM327_STATE_READY);
    bool device_validated_flag = device_validated;
    bool has_working_handles = (current_device.working_write_handle > 0);
    
    ESP_LOGD(TAG, "🔍 ELM327 CONNECTION CHECK:");
    ESP_LOGD(TAG, "  State: %s", get_state_name(current_state));
    ESP_LOGD(TAG, "  Device validated: %s", device_validated_flag ? "YES" : "NO");
    ESP_LOGD(TAG, "  Working write handle: %d", current_device.working_write_handle);
    ESP_LOGD(TAG, "  Has working handles: %s", has_working_handles ? "YES" : "NO");
    
    return is_ready && device_validated_flag && has_working_handles;
}

void elm327_disconnect(void) {
    ESP_LOGI(TAG, "🔌 DISCONNECTING ELM327");
    current_state = ELM327_STATE_DISCONNECTED;
    device_validated = false;
    notifications_enabled = false;
    memset(&current_device, 0, sizeof(current_device));
}

// Enhanced command sending that uses the determined line ending format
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
    
    if (current_device.conn_handle == 0 || current_device.working_write_handle == 0) {
        ESP_LOGE(TAG, "❌ Invalid device handles");
        ESP_LOGE(TAG, "  Connection handle: %d", current_device.conn_handle);
        ESP_LOGE(TAG, "  Write handle: %d", current_device.working_write_handle);
        return ESP_ERR_INVALID_STATE;
    }
    
    // Use the line ending format that worked during detection, or default to \r
    char formatted_cmd[256];
    if (current_state == ELM327_STATE_INITIALIZING) {
        // During initialization, use the format that worked during detection
        if (current_device.last_command_format == 1) {
            // Use \r\n format
            snprintf(formatted_cmd, sizeof(formatted_cmd), "%.*s\r\n", len, cmd);
        } else {
            // Use \r format (default)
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
    } else {
        ESP_LOGE(TAG, "❌ Failed to send command: %s", esp_err_to_name(ret));
    }
    
    return ret;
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
    }
}

void elm327_connect_final(void *device_info) {
    ESP_LOGI(TAG, "🔗 ELM327 FINAL CONNECTION");
    start_elm327_initialization();
}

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