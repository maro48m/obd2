#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "ble.h"
#include "elm327.h"
#include "main.h"
#include "config.h"
#include "types.h"
#include "esp_nimble_hci.h"


#define TAG "BLE"
#define MAX_DISCOVERED_DEVICES 10
#define MAX_CONNECTION_RETRIES 2
#define SERVICE_DISCOVERY_TIMEOUT_MS 10000  // 10 seconds

// Static state variables
static ble_state_t current_state = BLE_STATE_IDLE;
static uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static discovered_device_t discovered_devices[MAX_DISCOVERED_DEVICES];
static int discovered_count = 0;
static int current_test_device = 0;
static TimerHandle_t service_discovery_timer = NULL;

// Direct connection state - NEW
static bool using_saved_device = false;
static device_config_t saved_device_config = {0};
static int direct_connection_attempts = 0;

// Sequential discovery state
service_queue_t service_queue[MAX_SERVICES];
int service_queue_count = 0;
static int current_service_discovery = 0;
static bool all_services_found = false;

// EMULATOR-OPTIMIZED: More aggressive scan parameters
static struct ble_gap_disc_params scan_params = {
    .itvl = BLE_GAP_SCAN_ITVL_MS(30),           // Faster scanning
    .window = BLE_GAP_SCAN_WIN_MS(30),          // 100% duty cycle
    .filter_policy = BLE_HCI_SCAN_FILT_NO_WL,
    .limited = 0,
    .passive = 0,
    .filter_duplicates = 1,
};

// Forward declarations
void process_next_service_discovery(uint16_t conn_handle);
static bool characteristic_has_write_property_improved(discovered_device_t *device, uint16_t handle);
static void handle_direct_connection_failure(void);
static void on_direct_connection_complete(uint16_t conn_handle, const device_config_t* config);
static void start_targeted_gatt_discovery(uint16_t conn_handle, const device_config_t* config);
static int targeted_gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                     const struct ble_gatt_svc *service, void *arg);
static void process_targeted_characteristic_discovery(uint16_t conn_handle, const device_config_t* config);
static int targeted_gatt_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                     const struct ble_gatt_chr *chr, void *arg);

static void service_discovery_timeout_callback(TimerHandle_t timer);


static void create_service_discovery_timer(void) {
    if (!service_discovery_timer) {
        service_discovery_timer = xTimerCreate("service_discovery_timer", 
                                             pdMS_TO_TICKS(SERVICE_DISCOVERY_TIMEOUT_MS),
                                             pdFALSE, NULL, 
                                             service_discovery_timeout_callback);
        if (!service_discovery_timer) {
            ESP_LOGE(TAG, "❌ Failed to create service discovery timer");
        }
    }
}

// Helper function to convert address to string for debugging
void addr_to_string(const ble_addr_t *addr, char *addr_str, size_t len) {
    snprintf(addr_str, len, "%02x:%02x:%02x:%02x:%02x:%02x",
             addr->val[5], addr->val[4], addr->val[3],
             addr->val[2], addr->val[1], addr->val[0]);
}

// Helper function to get state name for debugging
static const char* get_state_name(ble_state_t state) {
    switch (state) {
        case BLE_STATE_SCANNING: return "SCANNING";
        case BLE_STATE_CONNECTING: return "CONNECTING";
        case BLE_STATE_DISCOVERING_SERVICES: return "DISCOVERING_SERVICES";
        case BLE_STATE_TESTING_ELM327: return "TESTING_ELM327";
        case BLE_STATE_CONNECTED: return "CONNECTED";
        case BLE_STATE_IDLE: return "IDLE";
        default: return "UNKNOWN";
    }
}

// Helper function to log connection parameters
static void log_connection_params(const struct ble_gap_conn_params *params) {
    #if BLE_VERBOSE_LOGS > 0 
    ESP_LOGI(TAG, "[CONFIG] CONNECTION PARAMETERS:");
    ESP_LOGI(TAG, "  [SCAN] Scan Interval: %.2f ms", params->scan_itvl * 0.625);
    ESP_LOGI(TAG, "  [SCAN] Scan Window: %.2f ms", params->scan_window * 0.625);
    ESP_LOGI(TAG, "  [CONN] Connection Interval: %.2f - %.2f ms", 
             params->itvl_min * 1.25, params->itvl_max * 1.25);
    ESP_LOGI(TAG, "  [LATENCY] Latency: %d", params->latency);
    ESP_LOGI(TAG, "  [TIMEOUT] Supervision Timeout: %d ms", params->supervision_timeout * 10);
    #endif
}

// NEW: Direct connection functions
bool ble_connect_to_saved_device(void) {
    #if BLE_VERBOSE_LOGS  ==2 
    ESP_LOGI(TAG, "🔍 CHECKING FOR SAVED DEVICE CONFIGURATION");
    #endif
    
    // Get saved device configuration
    const device_config_t* config = config_get_device();
    if (!config) {
        #if BLE_VERBOSE_LOGS > 0 
        ESP_LOGW(TAG, "❌ No configuration available");
        #endif
        return false;
    }
    
    // Validate configuration
    if (!config_is_device_valid()) {
        #if BLE_VERBOSE_LOGS > 0 
        ESP_LOGW(TAG, "❌ Saved device configuration is invalid");
        #endif
        config_print_current(); // Show what we have for debugging
        return false;
    }
    #if BLE_VERBOSE_LOGS  > 0
    ESP_LOGI(TAG, "✅ VALID SAVED DEVICE CONFIGURATION FOUND");
    ESP_LOGI(TAG, "📱 SAVED DEVICE DETAILS:");
    ESP_LOGI(TAG, "   Device: %s", config->device_name);
    ESP_LOGI(TAG, "   Address: %s", config->device_address);
    ESP_LOGI(TAG, "   Service: %s", config->service_uuid);
    ESP_LOGI(TAG, "   Write Char: %s", config->write_char_uuid);
    ESP_LOGI(TAG, "   Response Char: %s", config->response_char_uuid);
    ESP_LOGI(TAG, "   Response Method: %s", config_response_method_to_string(config->response_method));
    #endif
    // Copy configuration for use during connection
    memcpy(&saved_device_config, config, sizeof(device_config_t));
    using_saved_device = true;
    direct_connection_attempts = 0;
    
    // Start direct connection
    return start_direct_connection(config);
}

bool start_direct_connection(const device_config_t* config) {
    using_saved_device = true;
    #if BLE_VERBOSE_LOGS  == 2
    ESP_LOGI(TAG, "🔗 STARTING DIRECT CONNECTION TO SAVED DEVICE");
    ESP_LOGI(TAG, "   Attempt: %d", direct_connection_attempts + 1);
    ESP_LOGI(TAG, "   Target: %s (%s)", config->device_name, config->device_address);
    #endif

    // Parse the MAC address
    ble_addr_t target_addr;
    int addr_bytes[6];
    int parsed = sscanf(config->device_address, "%02x:%02x:%02x:%02x:%02x:%02x",
                       &addr_bytes[5], &addr_bytes[4], &addr_bytes[3], 
                       &addr_bytes[2], &addr_bytes[1], &addr_bytes[0]);
    
    if (parsed != 6) {
        #if BLE_VERBOSE_LOGS > 0 
        ESP_LOGE(TAG, "❌ Invalid MAC address format: %s", config->device_address);
        #endif
        return false;
    }
    
    // Convert to ble_addr_t
    target_addr.type = BLE_ADDR_PUBLIC; // Assume public address
    for (int i = 0; i < 6; i++) {
        target_addr.val[i] = (uint8_t)addr_bytes[i];
    }
    #if BLE_VERBOSE_LOGS  == 2
    ESP_LOGI(TAG, "📍 Parsed address: %02x:%02x:%02x:%02x:%02x:%02x",
             target_addr.val[5], target_addr.val[4], target_addr.val[3],
             target_addr.val[2], target_addr.val[1], target_addr.val[0]);
    #endif
    // Set connection state
    current_state = BLE_STATE_CONNECTING;
    direct_connection_attempts++;
    
    // Attempt direct connection
    #if BLE_VERBOSE_LOGS  == 2
    ESP_LOGI(TAG, "🔌 Initiating direct BLE connection...");
    #endif
    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &target_addr, 
                            CONNECTION_TIMEOUT_MS, NULL, 
                            gap_event_handler, NULL);
    
    if (rc != 0) {
        #if BLE_VERBOSE_LOGS > 0 
        ESP_LOGE(TAG, "❌ Failed to initiate direct connection: %d", rc);
        #endif
        handle_direct_connection_failure();
        return false;
    }
    #if BLE_VERBOSE_LOGS > 0 
    ESP_LOGI(TAG, "✅ Direct connection attempt initiated successfully");
    #endif
    return true;
}

static void handle_direct_connection_failure(void) {
    #if BLE_VERBOSE_LOGS > 0 
    ESP_LOGW(TAG, "⚠️ DIRECT CONNECTION TO SAVED DEVICE FAILED");
    ESP_LOGW(TAG, "   Attempt: %d", direct_connection_attempts);
    ESP_LOGW(TAG, "   Device: %s (%s)", saved_device_config.device_name, saved_device_config.device_address);
    
    // For saved devices, NEVER give up - keep retrying forever
    ESP_LOGI(TAG, "🔄 RETRYING SAVED DEVICE CONNECTION IN 5 SECONDS...");
    ESP_LOGI(TAG, "   💡 This will continue until device is found or config is cleared");
    ESP_LOGI(TAG, "   🖱️ Long press (3s) to clear config if you want to scan for other devices");
    #endif
    // Wait before retry
    vTaskDelay(pdMS_TO_TICKS(5000));
    
    // Reset connection state and try again
    current_state = BLE_STATE_IDLE;
    direct_connection_attempts = 0; // Reset attempts to avoid overflow
    
    // Start fresh connection attempt
    if (!start_direct_connection(&saved_device_config)) {
        #if BLE_VERBOSE_LOGS > 0 
        ESP_LOGE(TAG, "❌ Failed to restart connection attempt");
        #endif
        // Even if restart fails, wait and try again
        vTaskDelay(pdMS_TO_TICKS(2000));
        start_direct_connection(&saved_device_config);
    }
}

static int targeted_gatt_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                              const struct ble_gatt_chr *chr, void *arg) {
    device_config_t *config = (device_config_t *)arg;
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "[TARGETED] CHARACTERISTIC DISCOVERY CALLBACK");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Error status: %d", error->status);
    #endif
    // Find the device in our list
    discovered_device_t *device = NULL;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            #if BLE_VERBOSE_LOGS  ==2
            ESP_LOGI(TAG, "  Found device %d in list", i);
            #endif
            break;
        }
    }
    
    if (!device) {
        #if BLE_VERBOSE_LOGS > 0 
        ESP_LOGE(TAG, "[ERR] Device not found in discovered list for conn_handle %d", conn_handle);
        #endif
        return 0;
    }
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&chr->uuid.u, uuid_str);
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "[TARGETED] CHARACTERISTIC FOUND:");
        ESP_LOGI(TAG, "  [UUID] UUID: %s", uuid_str);
        ESP_LOGI(TAG, "  [HANDLE] Handle: %d", chr->val_handle);
        ESP_LOGI(TAG, "  [PROP] Properties: 0x%02x", chr->properties);
        
        
        // Log human-readable properties
        if (chr->properties & BLE_GATT_CHR_PROP_READ) ESP_LOGI(TAG, "    [read] READ");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) ESP_LOGI(TAG, "    [write] WRITE_NO_RSP");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE) ESP_LOGI(TAG, "    [write] WRITE");
        if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) ESP_LOGI(TAG, "    [notify] NOTIFY");
        if (chr->properties & BLE_GATT_CHR_PROP_INDICATE) ESP_LOGI(TAG, "    [indicate] INDICATE");
        #endif
        
        // Check if this matches our target write characteristic
        bool is_write_char = false;
        bool is_response_char = false;
        
        if (strcasecmp(uuid_str, config->write_char_uuid) == 0) {
            is_write_char = true;
        } else if (strlen(config->write_char_uuid) == 4 && strstr(uuid_str, config->write_char_uuid) != NULL) {
            is_write_char = true;
        }
        
        if (strcasecmp(uuid_str, config->response_char_uuid) == 0) {
            is_response_char = true;
        } else if (strlen(config->response_char_uuid) == 4 && strstr(uuid_str, config->response_char_uuid) != NULL) {
            is_response_char = true;
        }
        
        // Store characteristics that match our saved config
        if (is_write_char) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  🎯 FOUND TARGET WRITE CHARACTERISTIC!");
            #endif
            device->working_write_handle = chr->val_handle;
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    Set primary write handle: %d", chr->val_handle);
            #endif
        }
        
        if (is_response_char) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  🎯 FOUND TARGET RESPONSE CHARACTERISTIC!");
            #endif
            
            if (config->response_method == CONFIG_RESPONSE_METHOD_NOTIFY) {
                device->working_notify_handle = chr->val_handle;
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    Set primary notify handle: %d", chr->val_handle);
                #endif
            } else {
                device->working_read_handle = chr->val_handle;
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    Set primary read handle: %d", chr->val_handle);
                #endif
            }
        }
        
        // Store in all_characteristics array for compatibility
        if (device->all_char_count < MAX_DISCOVERED_CHARACTERISTICS) {
             int idx = device->all_char_count++;
            device->all_characteristics[idx].handle = chr->val_handle;
            device->all_characteristics[idx].properties = chr->properties;
            char_info_t *ch = &device->all_characteristics[idx];
            
            ch->handle = chr->val_handle;
            ch->properties = chr->properties;
             strncpy(device->all_characteristics[idx].uuid_str, uuid_str, 
                    sizeof(device->all_characteristics[idx].uuid_str) - 1);
            
            // CRITICAL FIX: Set capability flags based on actual BLE properties
            // Without this, ELM327 testing will fail because it can't find writable characteristics
            ch->can_write = (chr->properties & BLE_GATT_CHR_PROP_WRITE) || 
                           (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP);
            ch->can_notify = (chr->properties & BLE_GATT_CHR_PROP_NOTIFY);
            ch->can_read = (chr->properties & BLE_GATT_CHR_PROP_READ);
            
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  [STORED] Char[%d]: handle %d, capabilities %s%s%s, UUID %s", 
                     idx, ch->handle,
                     ch->can_write ? "W" : "-",
                     ch->can_notify ? "N" : "-", 
                     ch->can_read ? "R" : "-",
                     ch->uuid_str);
            #endif
         } 
        
    } else if (error->status == BLE_HS_EDONE) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "[TARGETED] CHARACTERISTIC DISCOVERY COMPLETE");
        #endif
        
        // Check if we found our required characteristics
        bool has_write = (device->working_write_handle > 0);
        bool has_response = (device->working_notify_handle > 0 || device->working_read_handle > 0);

        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🎯 TARGETED DISCOVERY RESULTS:");
        ESP_LOGI(TAG, "  Write characteristic: %s (handle %d)", 
                 has_write ? "FOUND" : "NOT FOUND", device->working_write_handle);
        ESP_LOGI(TAG, "  Response characteristic: %s (handle %d/%d)", 
                 has_response ? "FOUND" : "NOT FOUND", 
                 device->working_notify_handle, device->working_read_handle);
        #endif
        
        if (has_write && has_response) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "✅ ALL REQUIRED CHARACTERISTICS FOUND!");
            ESP_LOGI(TAG, "🚀 SKIPPING SMART DETECTION - USING SAVED CONFIG");
            #endif
            
            // Skip smart detection entirely and go straight to ELM327 testing
            device->has_elm327_service = true;
            device->is_elm327 = false; // Will be validated by ELM327 test
            
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "🧪 Starting ELM327 device test with saved config");
            #endif
            current_state = BLE_STATE_TESTING_ELM327;
            elm327_test_device(conn_handle, device);
            
        } else {
            #if BLE_VERBOSE_LOGS > 0
            ESP_LOGE(TAG, "❌ REQUIRED CHARACTERISTICS NOT FOUND");
            ESP_LOGE(TAG, "   This may indicate:");
            ESP_LOGE(TAG, "   - Saved configuration is outdated");
            ESP_LOGE(TAG, "   - Device firmware has changed");
            ESP_LOGE(TAG, "   - Wrong device connected");
            #endif

            
            // Reset device and do full discovery
            memset(device, 0, sizeof(discovered_device_t));
            device->conn_handle = conn_handle;
            start_gatt_discovery(conn_handle);
        }
        
    } else {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "[ERR] Targeted characteristic discovery error: %d", error->status);
        ESP_LOGE(TAG, "🔄 Falling back to full discovery mode");
        #endif
        start_gatt_discovery(conn_handle);
    }
    
    return 0;
}

static void process_targeted_characteristic_discovery(uint16_t conn_handle, const device_config_t* config) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🎯 STARTING TARGETED CHARACTERISTIC DISCOVERY");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Looking for write char: %s", config->write_char_uuid);
    ESP_LOGI(TAG, "  Looking for response char: %s", config->response_char_uuid);
    #endif
    
    if (current_service_discovery >= service_queue_count) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "❌ No services to discover characteristics for");
        #endif
        return;
    }
    
    service_queue_t *service = &service_queue[current_service_discovery];
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  Discovering characteristics in service: %s", service->uuid_str);
    ESP_LOGI(TAG, "  Handle range: %d-%d", service->start_handle, service->end_handle);
    #endif
    
    // Store config for use in characteristic callback
    int rc = ble_gattc_disc_all_chrs(conn_handle, 
                                    service->start_handle, 
                                    service->end_handle, 
                                    targeted_gatt_disc_chr_cb, (void*)config);
    if (rc != 0) {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "❌ Failed to start targeted characteristic discovery: %d", rc);
        #endif
        // Fallback to regular discovery
        start_gatt_discovery(conn_handle);
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Targeted characteristic discovery initiated");
        #endif
    }
}



void ble_extract_all_writable_characteristics_for_elm327(uint16_t conn_handle, 
                                                        uint16_t* write_handles, int* write_count,
                                                        uint16_t* notify_handles, int* notify_count,
                                                        uint16_t* read_handles, int* read_count) {
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 EXTRACTING ALL CHARACTERISTICS FOR ELM327 TESTING");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    #endif
    
    *write_count = 0;
    *notify_count = 0;
    *read_count = 0;
    
    // Find the device in our list
    discovered_device_t *device = NULL;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  Found device %d in list", i);
            #endif
            break;
        }
    }
    
    if (!device) {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "❌ Device not found in discovered list");
        #endif
        return;
    }
    
    char addr_str[18];
    addr_to_string(&device->addr, addr_str, sizeof(addr_str));
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  Device: '%s' (%s)", device->name, addr_str);
    ESP_LOGI(TAG, "  Total characteristics discovered: %d", device->all_char_count);
    ESP_LOGI(TAG, "📋 EXTRACTING FROM all_characteristics ARRAY (ignoring working handles):");
    #endif
    
    // FIXED: Extract directly from all_characteristics array
    for (int i = 0; i < device->all_char_count; i++) {
        char_info_t *ch = &device->all_characteristics[i];
        
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  [%d] Handle %d: %s (0x%02x) - %s%s%s", 
                 i, ch->handle, ch->uuid_str, ch->properties,
                 ch->can_write ? "W" : "-",
                 ch->can_notify ? "N" : "-", 
                 ch->can_read ? "R" : "-");
        #endif
        
        // Add to write handles if writable
        if (ch->can_write && *write_count < MAX_DISCOVERED_CHARACTERISTICS) {
            write_handles[(*write_count)++] = ch->handle;
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    ✍️ Added to write list[%d]", *write_count - 1);
            #endif
        }
        
        // Add to notify handles if notify-capable
        if (ch->can_notify && *notify_count < MAX_DISCOVERED_CHARACTERISTICS) {
            notify_handles[(*notify_count)++] = ch->handle;
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    📢 Added to notify list[%d]", *notify_count - 1);
            #endif
        }
        
        // Add to read handles if readable
        if (ch->can_read && *read_count < MAX_DISCOVERED_CHARACTERISTICS) {
            read_handles[(*read_count)++] = ch->handle;
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    📖 Added to read list[%d]", *read_count - 1);
            #endif
        }
    }
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📊 EXTRACTION COMPLETE:");
    ESP_LOGI(TAG, "  Write handles found: %d", *write_count);
    for (int i = 0; i < *write_count; i++) {
        ESP_LOGI(TAG, "    Write[%d]: handle %d", i, write_handles[i]);
    }
    
    ESP_LOGI(TAG, "  Notify handles found: %d", *notify_count);
    for (int i = 0; i < *notify_count; i++) {
        ESP_LOGI(TAG, "    Notify[%d]: handle %d", i, notify_handles[i]);
    }
    
    ESP_LOGI(TAG, "  Read handles found: %d", *read_count);
    for (int i = 0; i < *read_count; i++) {
        ESP_LOGI(TAG, "    Read[%d]: handle %d", i, read_handles[i]);
    }
    
    ESP_LOGI(TAG, "🧪 ELM327 testing will now try ATI/ATZ on each writable characteristic");
    #endif
}

static int targeted_gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                              const struct ble_gatt_svc *service, void *arg) {
    device_config_t *config = (device_config_t *)arg;
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&service->uuid.u, uuid_str);
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🔍 [TARGETED] Service found: %s (handles %d-%d)", 
                 uuid_str, service->start_handle, service->end_handle);
        #endif
        // Check if this matches our target service UUID
        bool is_target_service = false;
        
        // Compare with saved service UUID (handle both short and long format)
        if (strcasecmp(uuid_str, config->service_uuid) == 0) {
            is_target_service = true;
        } else {
            // Try short UUID comparison (e.g., "fff0" vs "0000fff0-...")
            if (strlen(config->service_uuid) == 4) {
                if (strstr(uuid_str, config->service_uuid) != NULL) {
                    is_target_service = true;
                }
            }
        }
        
        if (is_target_service) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "🎯 TARGET SERVICE FOUND: %s", uuid_str);
            ESP_LOGI(TAG, "   Handle range: %d-%d", service->start_handle, service->end_handle);
            #endif
            
            // Add to service queue for characteristic discovery
            if (service_queue_count < MAX_SERVICES) {
                service_queue_t *svc = &service_queue[service_queue_count];
                svc->start_handle = service->start_handle;
                svc->end_handle = service->end_handle;
                svc->uuid = service->uuid;
                strncpy(svc->uuid_str, uuid_str, sizeof(svc->uuid_str) - 1);
                svc->discovered = false;
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "   Added target service to queue[%d]", service_queue_count);
                #endif
                service_queue_count++;
            }
        } else {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "   Skipping non-target service: %s", uuid_str);
            #endif
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🔍 [TARGETED] Service discovery complete");
        ESP_LOGI(TAG, "   Target services found: %d", service_queue_count);
        #endif
        
        if (service_queue_count > 0) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "✅ Target service found - starting characteristic discovery");
            #endif
            current_service_discovery = 0;
            process_targeted_characteristic_discovery(conn_handle, config);
        } else {
            #if BLE_VERBOSE_LOGS > 0
            ESP_LOGE(TAG, "❌ Target service not found!");
            ESP_LOGE(TAG, "   Expected service: %s", config->service_uuid);
            ESP_LOGE(TAG, "   Falling back to full discovery");
            #endif
            start_gatt_discovery(conn_handle);
        }
    }
    
    return 0;
}

static void start_targeted_gatt_discovery(uint16_t conn_handle, const device_config_t* config) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🎯 STARTING TARGETED GATT DISCOVERY");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Target service: %s", config->service_uuid);
    ESP_LOGI(TAG, "  Target write char: %s", config->write_char_uuid);
    ESP_LOGI(TAG, "  Target response char: %s", config->response_char_uuid);
    ESP_LOGI(TAG, "  Response method: %s", config_response_method_to_string(config->response_method));
    #endif
    
    // Store the saved config for use during discovery
    static device_config_t saved_discovery_config;
    memcpy(&saved_discovery_config, config, sizeof(device_config_t));
    
    // Reset discovery state for targeted discovery
    service_queue_count = 0;
    current_service_discovery = 0;
    
    // Start with service discovery - but we'll filter for only our target service
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 Starting service discovery (will filter for target service)");
    #endif
    int rc = ble_gattc_disc_all_svcs(conn_handle, targeted_gatt_disc_svc_cb, &saved_discovery_config);
    if (rc != 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "❌ Failed to start targeted service discovery: %d", rc);
        // Fallback to full discovery
        ESP_LOGW(TAG, "🔄 Falling back to full GATT discovery");
        #endif
        start_gatt_discovery(conn_handle);
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Targeted service discovery initiated");
        #endif
    }
}

static void on_direct_connection_complete(uint16_t conn_handle, const device_config_t* config) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🎉 DIRECT CONNECTION COMPLETED SUCCESSFULLY");
    ESP_LOGI(TAG, "   Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "   Device: %s (%s)", config->device_name, config->device_address);
    #endif
    
    // CRITICAL FIX: Add device to discovered_devices list for ELM327 testing
    if (discovered_count < MAX_DISCOVERED_DEVICES) {
        discovered_device_t *device = &discovered_devices[discovered_count];
        
        // Initialize device structure
        memset(device, 0, sizeof(discovered_device_t));
        device->conn_handle = conn_handle;
        
        // Parse and set device address
        int addr_bytes[6];
        int parsed = sscanf(config->device_address, "%02x:%02x:%02x:%02x:%02x:%02x",
                           &addr_bytes[5], &addr_bytes[4], &addr_bytes[3], 
                           &addr_bytes[2], &addr_bytes[1], &addr_bytes[0]);
        
        if (parsed == 6) {
            device->addr.type = BLE_ADDR_PUBLIC;
            for (int i = 0; i < 6; i++) {
                device->addr.val[i] = (uint8_t)addr_bytes[i];
            }
        }
        
        // Set device info
        strncpy(device->name, config->device_name, sizeof(device->name) - 1);
        device->name[sizeof(device->name) - 1] = '\0';
        device->rssi = -50; // Assume good signal for direct connection
        device->is_elm327 = false; // Will be validated later
        device->has_elm327_service = true; // We know this from saved config
        
        // Initialize all characteristic handles to 0
        device->working_write_handle = 0;
        device->working_notify_handle = 0;
        device->working_read_handle = 0;
        device->all_char_count = 0;
        
        // Increment discovered count
        discovered_count++;
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Added saved device to discovered list [%d]", discovered_count);
        #endif
        
        char addr_str[18];
        addr_to_string(&device->addr, addr_str, sizeof(addr_str));
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "   Device: %s (%s)", device->name, addr_str);
        #endif
        
        // FIXED: For saved devices, do targeted discovery instead of full discovery
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🎯 Starting targeted GATT discovery for saved device...");
        ESP_LOGI(TAG, "   Will search for saved UUIDs only");
        ESP_LOGI(TAG, "   Service: %s", config->service_uuid);
        ESP_LOGI(TAG, "   Write: %s", config->write_char_uuid);
        ESP_LOGI(TAG, "   Response: %s", config->response_char_uuid);
        #endif

        elm327_set_active_device(device);
        
        current_state = BLE_STATE_DISCOVERING_SERVICES;
        start_targeted_gatt_discovery(conn_handle, config);
        
    } else {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "❌ Cannot add device to discovered list - list full");
        ESP_LOGE(TAG, "   Terminating connection");
        #endif
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        using_saved_device = false;
        current_state = BLE_STATE_IDLE;
    }
}

static bool characteristic_has_write_property_improved(discovered_device_t *device, uint16_t handle) {
    if (!device) return false;
    
    // Check stored characteristic properties only - no hardcoded patterns
    for (int i = 0; i < device->all_char_count; i++) {
        if (device->all_characteristics[i].handle == handle) {
            bool has_write = device->all_characteristics[i].can_write;
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "    Handle %d: Properties from discovery - Write capability: %s", 
                     handle, has_write ? "YES" : "NO");
            #endif
            return has_write;
        }
    }
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGW(TAG, "    Handle %d: Not found in discovered characteristics - assuming not writable", handle);
    #endif
    return false;
}

int gatt_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                     const struct ble_gatt_chr *chr, void *arg) {
    discovered_device_t *device = NULL;
    
    // Find the device in our list
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            break;
        }
    }
    
    if (!device) {
        ESP_LOGE(TAG, "[ERR] Device not found in discovered list");
        return 0;
    }
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&chr->uuid.u, uuid_str);
        
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "[CHR] CHARACTERISTIC FOUND:");
        ESP_LOGI(TAG, "  UUID: %s", uuid_str);
        ESP_LOGI(TAG, "  Handle: %d", chr->val_handle);
        ESP_LOGI(TAG, "  Properties: 0x%02x", chr->properties);
        
        // Log human-readable properties
        if (chr->properties & BLE_GATT_CHR_PROP_READ) ESP_LOGI(TAG, "    READ");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) ESP_LOGI(TAG, "    WRITE_NO_RSP");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE) ESP_LOGI(TAG, "    WRITE");
        if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) ESP_LOGI(TAG, "    NOTIFY");
        if (chr->properties & BLE_GATT_CHR_PROP_INDICATE) ESP_LOGI(TAG, "    INDICATE");
        #endif
        
        // Store ALL characteristics with proper capability flags
        if (device->all_char_count < MAX_DISCOVERED_CHARACTERISTICS) {
            int idx = device->all_char_count++;
            char_info_t *ch = &device->all_characteristics[idx];
            
            ch->handle = chr->val_handle;
            ch->properties = chr->properties;
            strncpy(ch->uuid_str, uuid_str, sizeof(ch->uuid_str) - 1);
            
            // CRITICAL: Set capability flags based on actual BLE properties
            ch->can_write = (chr->properties & BLE_GATT_CHR_PROP_WRITE) || 
                           (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP);
            ch->can_notify = (chr->properties & BLE_GATT_CHR_PROP_NOTIFY);
            ch->can_read = (chr->properties & BLE_GATT_CHR_PROP_READ);

            if (ch->can_write) {
                strncpy(device->write_char_uuid, uuid_str, sizeof(device->write_char_uuid) - 1);
            }
            if (ch->can_notify) {
                strncpy(device->notify_char_uuid, uuid_str, sizeof(device->notify_char_uuid) - 1);
            }
            if (ch->can_read) {
                strncpy(device->read_char_uuid, uuid_str, sizeof(device->read_char_uuid) - 1);
            }
            
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  [STORED] Char[%d]: handle %d, capabilities %s%s%s, UUID %s", 
                     idx, ch->handle,
                     ch->can_write ? "W" : "-",
                     ch->can_notify ? "N" : "-", 
                     ch->can_read ? "R" : "-",
                     ch->uuid_str);
            #endif

            if (device->all_char_count == 0 && current_service_discovery < service_queue_count) {
                strncpy(device->service_uuid, service_queue[current_service_discovery].uuid_str,
                       sizeof(device->service_uuid) - 1);
                device->service_uuid[sizeof(device->service_uuid) - 1] = '\0';
            }
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "[CHR] Characteristic discovery complete for service %d", 
                 current_service_discovery);
        #endif
        
        // Mark current service as discovered
        if (current_service_discovery < service_queue_count) {
            service_queue[current_service_discovery].discovered = true;
        }
        
        // Move to next service
        current_service_discovery++;
        process_next_service_discovery(conn_handle);
        
    } else {
        ESP_LOGE(TAG, "[ERR] Characteristic discovery error: %d", error->status);
        
        // Mark as discovered (failed) and continue
        if (current_service_discovery < service_queue_count) {
            service_queue[current_service_discovery].discovered = true;
        }
        current_service_discovery++;
        process_next_service_discovery(conn_handle);
    }
    
    return 0;
}

// Sequential characteristic discovery processor
void process_next_service_discovery(uint16_t conn_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "[DISC] PROCESS_NEXT_SERVICE_DISCOVERY");
    ESP_LOGI(TAG, "  Current service: %d/%d", current_service_discovery, service_queue_count);
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    #endif
    
    // Check if we've processed all services
    if (current_service_discovery >= service_queue_count) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "[COMPLETE] ALL CHARACTERISTIC DISCOVERIES COMPLETE");
        ESP_LOGI(TAG, "  Total services processed: %d", service_queue_count);
        #endif
        
        // Find the device and check capabilities
        for (int i = 0; i < discovered_count; i++) {
            if (discovered_devices[i].conn_handle == conn_handle) {
                discovered_device_t *device = &discovered_devices[i];
                
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "[ANALYSIS] ANALYZING DISCOVERED CHARACTERISTICS");
                ESP_LOGI(TAG, "  Device name: '%s'", device->name);
                
                char addr_str[18];
                addr_to_string(&device->addr, addr_str, sizeof(addr_str));
                ESP_LOGI(TAG, "  Device address: %s", addr_str);
                ESP_LOGI(TAG, "  Total characteristics found: %d", device->all_char_count);
                #endif
                
                // FIXED: Count writable characteristics in all_characteristics array
                int writable_count = 0;
                int notify_count = 0;
                int read_count = 0;
                
                for (int j = 0; j < device->all_char_count; j++) {
                    char_info_t *ch = &device->all_characteristics[j];
                    if (ch->can_write) writable_count++;
                    if (ch->can_notify) notify_count++;
                    if (ch->can_read) read_count++;
                    
                    #if BLE_VERBOSE_LOGS == 2
                    ESP_LOGI(TAG, "    [%d] Handle %d: %s (%s%s%s)", 
                             j, ch->handle, ch->uuid_str,
                             ch->can_write ? "W" : "-",
                             ch->can_notify ? "N" : "-", 
                             ch->can_read ? "R" : "-");
                    #endif
                }
                
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "📊 CAPABILITY SUMMARY:");
                ESP_LOGI(TAG, "  Writable characteristics: %d", writable_count);
                ESP_LOGI(TAG, "  Notify-capable characteristics: %d", notify_count);  
                ESP_LOGI(TAG, "  Read-capable characteristics: %d", read_count);
                #endif
                
                // FIXED: Check for writable characteristics instead of pre-assigned handles
                if (writable_count > 0) {
                    // Mark device as having potential ELM327 service
                    device->has_elm327_service = true;
                    
                    #if BLE_VERBOSE_LOGS == 2
                    ESP_LOGI(TAG, "✅ DEVICE HAS WRITABLE CHARACTERISTICS - STARTING ELM327 TEST");
                    ESP_LOGI(TAG, "🧪 ELM327 module will test each of the %d writable characteristics", writable_count);
                    ESP_LOGI(TAG, "🎯 Testing will use ATI/ATZ commands to identify real ELM327 device");
                    #endif
                    
                    // Call ELM327 testing - this will trigger smart detection
                    elm327_test_device(conn_handle, device);
                } else {
                    #if BLE_VERBOSE_LOGS == 2
                    ESP_LOGW(TAG, "❌ NO WRITABLE CHARACTERISTICS FOUND");
                    ESP_LOGW(TAG, "  Device cannot be used for ELM327 communication");
                    ESP_LOGW(TAG, "  Terminating connection and trying next device");
                    #endif
                    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                }
                break;
            }
        }
        return;
    }
    
    // Continue with next service discovery (unchanged)
    service_queue_t *service = &service_queue[current_service_discovery];
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔎 STARTING CHARACTERISTIC DISCOVERY");
    ESP_LOGI(TAG, "  Service %d/%d: %s", current_service_discovery + 1, service_queue_count, service->uuid_str);
    ESP_LOGI(TAG, "  Handle range: %d-%d", service->start_handle, service->end_handle);
    #endif
    
    int rc = ble_gattc_disc_all_chrs(conn_handle, 
                                    service->start_handle, 
                                    service->end_handle, 
                                    gatt_disc_chr_cb, NULL);
    if (rc != 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "❌ Failed to start characteristic discovery for service %d", current_service_discovery);
        ESP_LOGE(TAG, "  Error code: %d", rc);
        ESP_LOGE(TAG, "  Service UUID: %s", service->uuid_str);
        #endif
        
        // Mark as discovered (failed) and move to next
        service->discovered = true;
        current_service_discovery++;
        
        vTaskDelay(pdMS_TO_TICKS(100));
        process_next_service_discovery(conn_handle);
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Characteristic discovery initiated successfully");
        #endif
    }
}


// ELM327 validation result handler
void ble_set_elm327_validated(uint16_t conn_handle, bool is_elm327) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🎯 ELM327 VALIDATION RESULT");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Is ELM327: %s", is_elm327 ? "✅ YES" : "❌ NO");
    #endif
    
    // Find device and mark as ELM327
    bool device_found = false;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            char addr_str[18];
            addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
            
            discovered_devices[i].is_elm327 = is_elm327;
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📱 Updated device %d ('%s' - %s): ELM327 = %s", 
                     i + 1, discovered_devices[i].name, addr_str, is_elm327 ? "YES" : "NO");
            #endif
            device_found = true;
            break;
        }
    }
    
    if (!device_found) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "⚠️ Could not find device with connection handle %d", conn_handle);
        #endif
    }
    
    // Continue with device validation process
    if (is_elm327) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🎉 ELM327 DEVICE VALIDATED");
        #endif
        current_state = BLE_STATE_CONNECTED;
        if (using_saved_device) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "✅ SAVED DEVICE VALIDATION COMPLETE - PROCEEDING TO INITIALIZATION");
            #endif
            elm327_connect_final(&discovered_devices[0]);
        } else {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "🎯 NEW DEVICE VALIDATED - PROCEEDING WITH SELECTION");
            #endif
            select_best_elm327_device();
        }
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "❌ Device failed ELM327 validation");
        #endif
        update_connection_status("", STATUS_ERROR);

        if (using_saved_device) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGE(TAG, "❌ SAVED DEVICE FAILED ELM327 VALIDATION!");
            ESP_LOGE(TAG, "   This indicates the saved device is not ELM327 compatible");
            ESP_LOGE(TAG, "   🔄 DISCONNECTING AND RETRYING CONNECTION");
            ESP_LOGE(TAG, "   💡 If this persists, long press (3s) to clear config");
            #endif
            
            // Disconnect and retry connection (maybe device was in wrong state)
            if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
                ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                // The disconnect event will trigger reconnection
            } else {
                // No connection, just retry
                vTaskDelay(pdMS_TO_TICKS(1000));
                start_direct_connection(&saved_device_config);
            }
        } else {
            // Normal discovery mode - try next device
            if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
                ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            } else {
                current_test_device++;
                test_next_device();
            }
        }
    }
}

// Service discovery callback 
int gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                     const struct ble_gatt_svc *service, void *arg) {
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&service->uuid.u, uuid_str);
        
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "[SVC] Service found: %s (handles %d-%d)", 
                 uuid_str, service->start_handle, service->end_handle);
        #endif

       
        // Add to service queue for sequential characteristic discovery
        if (service_queue_count < MAX_SERVICES) {
            service_queue_t *svc = &service_queue[service_queue_count];
            svc->start_handle = service->start_handle;
            svc->end_handle = service->end_handle;
            svc->uuid = service->uuid;
            strncpy(svc->uuid_str, uuid_str, sizeof(svc->uuid_str) - 1);
            svc->discovered = false;
            
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  [QUEUE] Added to service queue[%d]: %s", 
                     service_queue_count, uuid_str);
            #endif
            if (strstr(uuid_str, "fff0") != NULL) {
                for (int i = 0; i < discovered_count; i++) {
                    if (discovered_devices[i].conn_handle == conn_handle) {
                        strncpy(discovered_devices[i].service_uuid, uuid_str, 
                            sizeof(discovered_devices[i].service_uuid) - 1);
                        ESP_LOGI(TAG, "  📝 Stored service UUID in device: %s", uuid_str);
                        break;
                    }
                }
            }

            service_queue_count++;
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "[SVC] Service discovery complete, found %d services", service_queue_count);
        #endif
        if (service_discovery_timer && xTimerIsTimerActive(service_discovery_timer)) {
            xTimerStop(service_discovery_timer, 0);
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "⏹️ Stopped service discovery timeout timer");
            #endif
        }

        // Start sequential characteristic discovery
        current_service_discovery = 0;
        process_next_service_discovery(conn_handle);
    }
    
    return 0;
}

// GATT operations
esp_err_t ble_write_characteristic(uint16_t conn_handle, uint16_t char_handle, 
                                  const uint8_t *data, uint16_t len) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✍️ WRITING TO CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  Data length: %d bytes", len);
    #endif
    
    // Log data being written (safely)
    if (len > 0 && data) {
        char hex_str[len * 3 + 1];
        for (int i = 0; i < len && i < 20; i++) { // Limit to first 20 bytes
            sprintf(&hex_str[i * 3], "%02X ", data[i]);
        }
        hex_str[len * 3] = '\0';
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGI(TAG, "  Data: %s%s", hex_str, len > 20 ? "..." : "");
        #endif
    }
    
    // Try write without response first (faster)
    int rc = ble_gattc_write_no_rsp_flat(conn_handle, char_handle, data, len);
    
    if (rc == 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Characteristic write without response successful");
        #endif
        return ESP_OK;
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "⚠️ Write without response failed (%d), trying write with response", rc);
        #endif
        
        // Fallback to write with response
        rc = ble_gattc_write_flat(conn_handle, char_handle, data, len, NULL, NULL);
        
        if (rc == 0) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "✅ Characteristic write with response successful");
            #endif
            return ESP_OK;
        } else {
            #if BLE_VERBOSE_LOGS > 0
            ESP_LOGE(TAG, "❌ Both write methods failed: %d", rc);
            #endif
            return ESP_FAIL;
        }
    }
}

esp_err_t ble_read_characteristic(uint16_t conn_handle, uint16_t char_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📖 READING CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    #endif
    
    int rc = ble_gattc_read(conn_handle, char_handle, elm327_read_callback, NULL);
    
    if (rc == 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Characteristic read initiated successfully");
        #endif
        return ESP_OK;
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "❌ Failed to initiate characteristic read: %d", rc);
        #endif
        return ESP_FAIL;
    }
}

esp_err_t ble_enable_notifications(uint16_t conn_handle, uint16_t char_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📢 ENABLING NOTIFICATIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    #endif
    
    // Calculate CCCD handle (typically char_handle + 1)
    uint16_t cccd_handle = char_handle + 1;
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📝 CCCD Configuration:");
    ESP_LOGI(TAG, "  Target characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  CCCD handle (calculated): %d", cccd_handle);
    ESP_LOGI(TAG, "  CCCD value: [0x01, 0x00]");
    #endif
    // Enable notifications by writing 0x0001 to CCCD
    uint8_t notify_value[2] = {0x01, 0x00};
    
    int rc = ble_gattc_write_flat(conn_handle, cccd_handle, notify_value, sizeof(notify_value), NULL, NULL);
    
    if (rc == 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Notifications enabled successfully");
        #endif
        return ESP_OK;
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "❌ Failed to enable notifications: %d", rc);
        #endif
        return ESP_FAIL;
    }
}

static void reconnect_timer_callback(TimerHandle_t timer) {
    bool *reconnection_scheduled = (bool*)pvTimerGetTimerID(timer);
    *reconnection_scheduled = false;
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 EXECUTING SCHEDULED RECONNECTION");
    #endif
    
    // Reset attempt counter and try again
    direct_connection_attempts = 0;
    if (!start_direct_connection(&saved_device_config)) {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "❌ Failed to start reconnection attempt");
        #endif
        // Schedule another retry
        *reconnection_scheduled = true;
        xTimerChangePeriod(timer, pdMS_TO_TICKS(5000), 0);
        xTimerStart(timer, 0);
    }
    
    // Delete the timer if reconnection succeeded
    if (!*reconnection_scheduled) {
        xTimerDelete(timer, 0);
    }
}

// GAP event handler - MODIFIED to handle direct connections
int gap_event_handler(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_DISC: {
            // Only process discovery events if we're in scanning mode (not direct connection)
            if (using_saved_device) {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGD(TAG, "⏩ Ignoring discovery event - using direct connection");
                #endif
                return 0;
            }
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "📱 DEVICE DISCOVERED");
            #endif
            
            char addr_str[18];
            addr_to_string(&event->disc.addr, addr_str, sizeof(addr_str));
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  Address: %s", addr_str);
            ESP_LOGI(TAG, "  RSSI: %d dBm", event->disc.rssi);
            ESP_LOGI(TAG, "  Data length: %d bytes", event->disc.length_data);
            #endif
            
            // Extract device name from advertisement data
            char device_name[32] = "Unknown";
            extract_device_name(event->disc.data, event->disc.length_data, 
                               device_name, sizeof(device_name));
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  Name: '%s'", device_name);
            #endif
            
            // Check if this looks like an ELM327 device
            bool is_potential_elm327 = is_potential_elm327_device(device_name, event->disc.rssi);
            
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  Potential ELM327: %s", is_potential_elm327 ? "YES" : "NO");
            #endif
            
            if (is_potential_elm327) {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "🎯 POTENTIAL ELM327 DEVICE FOUND!");
                #endif
                
                // Check for duplicates before adding
                bool is_duplicate = false;
                for (int i = 0; i < discovered_count; i++) {
                    if (memcmp(&discovered_devices[i].addr, &event->disc.addr, sizeof(ble_addr_t)) == 0) {
                        #if BLE_VERBOSE_LOGS == 2
                        ESP_LOGI(TAG, "  📄 Duplicate device - updating RSSI only");
                        #endif
                        discovered_devices[i].rssi = event->disc.rssi;
                        is_duplicate = true;
                        break;
                    }
                }
                
                if (!is_duplicate) {
                    // Add to discovered devices list
                    if (discovered_count < MAX_DISCOVERED_DEVICES) {
                        discovered_device_t *device = &discovered_devices[discovered_count];
                        
                        device->conn_handle = BLE_HS_CONN_HANDLE_NONE;
                        device->addr = event->disc.addr;
                        strncpy(device->name, device_name, sizeof(device->name) - 1);
                        device->name[sizeof(device->name) - 1] = '\0';
                        device->rssi = event->disc.rssi;
                        device->is_elm327 = false;
                        
                        // Initialize handles
                        device->working_write_handle = 0;
                        device->working_notify_handle = 0;
                        device->working_read_handle = 0;

                        device->all_char_count = 0;
                        
                        discovered_count++;
                        #if BLE_VERBOSE_LOGS == 2
                        ESP_LOGI(TAG, "  ✅ Added to device list [%d/%d]", 
                                 discovered_count, MAX_DISCOVERED_DEVICES);
                        #endif
                    } else {
                        #if BLE_VERBOSE_LOGS == 2
                        ESP_LOGW(TAG, "⚠️ Device list full, ignoring device");
                        #endif
                    }
                }
            }
            
            return 0;
        }
        
        case BLE_GAP_EVENT_DISC_COMPLETE: {
            // Only process discovery complete if we're in scanning mode
            if (using_saved_device) {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGD(TAG, "⏩ Ignoring discovery complete - using direct connection");
                #endif
                return 0;
            }
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "🔍 SCANNING COMPLETE");
            ESP_LOGI(TAG, "  Total devices found: %d", discovered_count);
            #endif
            
            // Debug: List all discovered devices
            if (discovered_count > 0) {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "📋 DISCOVERED DEVICE LIST:");
                #endif
                for (int i = 0; i < discovered_count; i++) {
                    char addr_str[18];
                    addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
                    #if BLE_VERBOSE_LOGS == 2
                    ESP_LOGI(TAG, "  Device %d: '%s' (%s) RSSI: %d dBm", 
                             i + 1, discovered_devices[i].name, addr_str, discovered_devices[i].rssi);
                    #endif
                }
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "🔗 Starting connection attempts...");
                #endif
                current_test_device = 0;
                test_next_device();
            } else {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGW(TAG, "❌ No potential ELM327 devices found");
                ESP_LOGI(TAG, "🔄 Restarting scan in 5 seconds...");
                #endif
                vTaskDelay(pdMS_TO_TICKS(5000));
                start_ble_scanning();
            }
            
            return 0;
        }
            
        case BLE_GAP_EVENT_CONNECT: {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "🔗 CONNECTION EVENT");
            ESP_LOGI(TAG, "  Status: %d", event->connect.status);
            ESP_LOGI(TAG, "  Connection handle: %d", event->connect.conn_handle);
            ESP_LOGI(TAG, "  Using saved device: %s", using_saved_device ? "YES" : "NO");
            #endif
            
            if (event->connect.status == 0) {
                current_conn_handle = event->connect.conn_handle;
                
                if (using_saved_device) {
                    #if BLE_VERBOSE_LOGS == 2
                    ESP_LOGI(TAG, "✅ DIRECT CONNECTION SUCCESSFUL");
                    ESP_LOGI(TAG, "   Connected to saved device: %s", saved_device_config.device_name);
                    #endif
                    
                    // Handle direct connection completion
                    on_direct_connection_complete(current_conn_handle, &saved_device_config);
                } else {
                    // Normal discovery flow
                    current_state = BLE_STATE_DISCOVERING_SERVICES;
                    
                    // Update the device with connection handle
                    if (current_test_device < discovered_count) {
                        discovered_devices[current_test_device].conn_handle = current_conn_handle;
                    }
                    #if BLE_VERBOSE_LOGS == 2
                    ESP_LOGI(TAG, "✅ Connected successfully, starting service discovery");
                    #endif
                    start_gatt_discovery(current_conn_handle);
                }
            } else {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGE(TAG, "❌ Connection failed: %d", event->connect.status);
                #endif
                update_connection_status("", STATUS_ERROR);
                
                if (using_saved_device) {
                    #if BLE_VERBOSE_LOGS > 0
                    ESP_LOGE(TAG, "❌ Direct connection to saved device failed");
                    ESP_LOGE(TAG, "   WILL RETRY FOREVER - NO FALLBACK TO DISCOVERY");
                    #endif
                    handle_direct_connection_failure();
                } else {
                    // Normal discovery flow - try next device
                    current_test_device++;
                    test_next_device();
                }
            }
            
            return 0;
        }

        case BLE_GAP_EVENT_DISCONNECT: {
            
            #if BLE_VERBOSE_LOGS >=0
            ESP_LOGI(TAG, "🔌 DISCONNECTION EVENT");
            ESP_LOGI(TAG, "  Reason: %d", event->disconnect.reason);
            ESP_LOGI(TAG, "  Connection handle: %d", event->disconnect.conn.conn_handle);
            ESP_LOGI(TAG, "  Was using saved device: %s", using_saved_device ? "YES" : "NO");
            ESP_LOGI(TAG, "  discovered_count BEFORE cleanup: %d", discovered_count);  // ✅ ADD THIS
            ESP_LOGI(TAG, "🧹 CLEANING UP SUBSCRIPTIONS ON DISCONNECT");
            #endif
            ble_cleanup_all_characteristic_subscriptions(event->disconnect.conn.conn_handle);
            
            // FIXED: Set connection handle first to prevent race conditions
            current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            current_state = BLE_STATE_IDLE;

            
            // FIXED: Stop service discovery timer safely
            if (service_discovery_timer && xTimerIsTimerActive(service_discovery_timer)) {
                xTimerStop(service_discovery_timer, pdMS_TO_TICKS(100));
            }
            
            // FIXED: Call elm327_disconnect() first, then reset BLE state
            elm327_disconnect();
            
            // FIXED: Reset BLE discovery state safely
            service_queue_count = 0;
            current_service_discovery = 0;
            all_services_found = false;
            
            bool still_testing = (discovered_count > 0 && 
                         current_test_device < discovered_count);
    
            if (!using_saved_device && still_testing) {
                ESP_LOGI(TAG, "  ✅ IN testing phase - preserving discovered_count");
                ESP_LOGI(TAG, "     Current device: %d/%d", current_test_device + 1, discovered_count);
                // Don't clear discovered_count!
            } else {
                ESP_LOGI(TAG, "  ❌ NOT in testing phase - clearing discovered_count");
                discovered_count = 0;
            }
            
            if (using_saved_device || current_state == BLE_STATE_TESTING_ELM327) {
                update_connection_status("", STATUS_RECONNECTING);
            } else {
                update_connection_status("", STATUS_ERROR);
            }
            
            if (using_saved_device) {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGW(TAG, "⚠️ SAVED DEVICE DISCONNECTED - STARTING RECONNECTION");
                ESP_LOGW(TAG, "   Reason code: %d", event->disconnect.reason);
                #endif
                
                // FIXED: Use task delay instead of immediate retry
                // Schedule reconnection from a task, not interrupt context
                static bool reconnection_scheduled = false;
                if (!reconnection_scheduled) {
                    reconnection_scheduled = true;
                    // Create a one-shot timer for reconnection instead of immediate retry
                    TimerHandle_t reconnect_timer = xTimerCreate("reconnect", 
                                                            pdMS_TO_TICKS(2000), 
                                                            pdFALSE, 
                                                            &reconnection_scheduled, 
                                                            reconnect_timer_callback);
                    if (reconnect_timer) {
                        xTimerStart(reconnect_timer, 0);
                    }
                }
            } else {
                // FIXED: Schedule next device test instead of immediate call
                current_test_device++;
                // Use a small delay before testing next device
                vTaskDelay(pdMS_TO_TICKS(100));
                test_next_device();
            }
            
            return 0;
        }
            
        case BLE_GAP_EVENT_NOTIFY_RX: {
            // Forward notifications to ELM327 handler
            elm327_handle_notification(event->notify_rx.conn_handle, 
                                     event->notify_rx.attr_handle, 
                                     event->notify_rx.om);
            return 0;
        }
            
        default:
            return 0;
    }
}

// Additional BLE functions
esp_err_t ble_init(void) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔧 INITIALIZING BLE MODULE");
    #endif
    
    // Initialize NimBLE
    nimble_port_init();
    
    // Configure host
    ble_hs_cfg.sync_cb = on_ble_sync;
    ble_hs_cfg.reset_cb = on_ble_reset;
    
    // Start host task
    nimble_port_freertos_init(nimble_host_task);
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ BLE module initialized successfully");
    #endif
    return ESP_OK;
}

esp_err_t ble_deinit(void) {
    ESP_LOGI(TAG, "🛑 COMPLETELY DEINITIALIZING BLE MODULE");
    
    // 1. Stop all active BLE operations first
    ESP_LOGI(TAG, "   Stopping all BLE operations...");
    
    // Cancel scanning
    int rc = ble_gap_disc_cancel();
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "   Scan cancel result: %d", rc);
    }
    
    // Terminate any active connections
    if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGI(TAG, "   Terminating connection (handle %d)...", current_conn_handle);
        rc = ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        if (rc == 0) {
            // Wait for disconnect to complete
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    }
    
    // Stop any timers
    if (service_discovery_timer != NULL) {
        xTimerStop(service_discovery_timer, 0);
        xTimerDelete(service_discovery_timer, 0);
        service_discovery_timer = NULL;
    }
    
    // 2. Stop the NimBLE port (this stops the host task)
    ESP_LOGI(TAG, "   Stopping NimBLE port...");
    rc = nimble_port_stop();
    if (rc != 0) {
        ESP_LOGW(TAG, "   nimble_port_stop returned: %d", rc);
    }
    
    // 3. CRITICAL: Wait for the host task to actually terminate
    ESP_LOGI(TAG, "   Waiting for nimble_host_task to terminate...");
    vTaskDelay(pdMS_TO_TICKS(3000));  // Give it time to stop properly
    
    // 4. Now safely deinitialize the stack
    ESP_LOGI(TAG, "   Deinitializing NimBLE stack...");
    rc = nimble_port_deinit();
    if (rc != 0) {
        ESP_LOGW(TAG, "   nimble_port_deinit returned: %d", rc);
    }
    
    // 5. Deinitialize HCI layer
    ESP_LOGI(TAG, "   Deinitializing HCI layer...");
    esp_err_t ret = esp_nimble_hci_deinit();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "   esp_nimble_hci_deinit returned: %s", esp_err_to_name(ret));
    }
    
    // 6. Deinitialize FreeRTOS components
    ESP_LOGI(TAG, "   Deinitializing FreeRTOS components...");
    nimble_port_freertos_deinit();
    
    // 7. Reset all state variables
    current_state = BLE_STATE_IDLE;
    discovered_count = 0;
    current_test_device = 0;
    service_queue_count = 0;
    current_service_discovery = 0;
    all_services_found = false;
    
    ESP_LOGI(TAG, "✅ BLE module completely deinitialized");
    return ESP_OK;
}

esp_err_t ble_reinit(void) {
    ESP_LOGI(TAG, "🔄 REINITIALIZING BLE MODULE FROM SCRATCH");
    
    // Call the original ble_init() function
    esp_err_t ret = ble_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "   Failed to reinitialize BLE: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Wait for BLE to sync
    ESP_LOGI(TAG, "   Waiting for BLE host to sync...");
    int wait_count = 0;
    while (!ble_hs_synced() && wait_count < 100) {  // Wait up to 10 seconds
        vTaskDelay(pdMS_TO_TICKS(100));
        wait_count++;
    }
    
    if (!ble_hs_synced()) {
        ESP_LOGE(TAG, "   BLE host failed to sync after 10 seconds");
        return ESP_FAIL;
    }
    
    ESP_LOGI(TAG, "✅ BLE module reinitialized successfully");
    return ESP_OK;
}

bool ble_is_connected(void) {
    return (current_conn_handle != BLE_HS_CONN_HANDLE_NONE);
}

static void service_discovery_timeout_callback(TimerHandle_t timer) {
    #if BLE_VERBOSE_LOGS > 0
    ESP_LOGE(TAG, "⏰ SERVICE DISCOVERY TIMEOUT");
    ESP_LOGE(TAG, "  Current service: %d/%d", current_service_discovery, service_queue_count);
    ESP_LOGE(TAG, "  Device may have disconnected or GATT is unresponsive");
    #endif
    
    // Clean up discovery state
    service_queue_count = 0;
    current_service_discovery = 0;
    all_services_found = false;
    
    // Move to next device or restart scan
    if (using_saved_device) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "🔄 Saved device GATT discovery failed - retrying connection");
        #endif
        if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        // Disconnect handler will trigger reconnection
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "🔄 Device GATT discovery failed - moving to next device");
        #endif
        if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        } else {
            current_test_device++;
            test_next_device();
        }
    }
}

void start_gatt_discovery(uint16_t conn_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 STARTING GATT DISCOVERY");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    #endif
    
    // Reset discovery state
    service_queue_count = 0;
    current_service_discovery = 0;

    // FIXED: Safe timer creation and start
    create_service_discovery_timer();
    
    if (service_discovery_timer) {
        if (xTimerStart(service_discovery_timer, pdMS_TO_TICKS(100)) == pdPASS) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "⏱️ Service discovery timeout timer started");
            #endif
        } else {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGW(TAG, "⚠️ Failed to start service discovery timer");
            #endif
        }
    }
    
    // Start service discovery
    int rc = ble_gattc_disc_all_svcs(conn_handle, gatt_disc_svc_cb, NULL);
    if (rc != 0) {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "❌ Failed to start service discovery: %d", rc);
        #endif
        
        // FIXED: Safe timer cleanup on failure
        if (service_discovery_timer && xTimerIsTimerActive(service_discovery_timer)) {
            xTimerStop(service_discovery_timer, pdMS_TO_TICKS(100));
        }
        
        // Continue with next device instead of hanging
        if (using_saved_device) {
            handle_direct_connection_failure();
        } else {
            current_test_device++;
            vTaskDelay(pdMS_TO_TICKS(100));
            test_next_device();
        }
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Service discovery initiated with timeout protection");
        #endif
    }
}

// Callback stubs for BLE stack - MODIFIED on_ble_sync
void on_ble_sync(void) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📡 BLE stack synchronized");
    #endif
    
    // NEW: Check if we're in WiFi configuration mode
    if (is_wifi_config_mode_active()) {
        ESP_LOGI(TAG, "🚫 WiFi config mode active - skipping BLE operations");
        ESP_LOGI(TAG, "   BLE scanning will NOT start automatically");
        ESP_LOGI(TAG, "   Use web interface to configure device, then exit WiFi mode");
        return; // Exit early - don't start any BLE operations!
    }
    
    // Check for saved device configuration first
    if (ble_connect_to_saved_device()) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "🎯 Using saved device configuration - skipping discovery");
        #endif
        update_connection_status("", STATUS_CONNECTING);
        return;
    }
    
    // No saved device - start normal discovery
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 No saved device found - starting discovery scanning");
    #endif
    start_ble_scanning();
}

void on_ble_reset(int reason) {
    #if BLE_VERBOSE_LOGS > 0
    ESP_LOGW(TAG, "🔄 BLE stack reset, reason: %d", reason);
    #endif
}

void nimble_host_task(void *param) {
    nimble_port_run();
}

// Start BLE scanning for ELM327 devices
void start_ble_scanning(void) {
    if (is_wifi_config_mode_active())
        return;
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 STARTING BLE SCANNING FOR ELM327 DEVICES");
    #endif
    
    // Reset discovery state
    discovered_count = 0;
    current_test_device = 0;
    current_state = BLE_STATE_SCANNING;
    using_saved_device = false; // Ensure we're not in saved device mode
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📋 SCAN CONFIGURATION:");
    ESP_LOGI(TAG, "  Scan interval: %.2f ms", scan_params.itvl * 0.625);
    ESP_LOGI(TAG, "  Scan window: %.2f ms", scan_params.window * 0.625);
    ESP_LOGI(TAG, "  Scan duration: %d ms", SCAN_DURATION_MS);
    ESP_LOGI(TAG, "  Filter duplicates: %s", scan_params.filter_duplicates ? "YES" : "NO");
    ESP_LOGI(TAG, "  RSSI filtering: DISABLED (for debugging weak signals)");
    ESP_LOGI(TAG, "📊 RSSI Reference:");
    ESP_LOGI(TAG, "  -30 to -50 dBm: Excellent (very close)");
    ESP_LOGI(TAG, "  -50 to -70 dBm: Good (normal operating range)");
    ESP_LOGI(TAG, "  -70 to -85 dBm: Weak (usable but concerning)");
    ESP_LOGI(TAG, "  -85 to -100 dBm: Very weak (poor quality/distant)");
    #endif
    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params, 
                          gap_event_handler, NULL);
    
    if (rc != 0) {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "❌ Failed to start scanning: %d", rc);
        #endif
        static int scan_retry_count = 0;
        const int MAX_SCAN_RETRIES = 5;
        const int SCAN_RETRY_DELAY_MS = 2000;
        
        scan_retry_count++;
        if (scan_retry_count <= MAX_SCAN_RETRIES) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGW(TAG, "🔄 Scan start failed, retrying in %d ms (attempt %d/%d)", 
                     SCAN_RETRY_DELAY_MS, scan_retry_count, MAX_SCAN_RETRIES);
            #endif
            
            current_state = BLE_STATE_IDLE;  // Temporary state
            update_connection_status("", STATUS_ERROR);
            
            // Schedule retry
            vTaskDelay(pdMS_TO_TICKS(SCAN_RETRY_DELAY_MS));
            start_ble_scanning();  // Recursive retry
        } else {
            #if BLE_VERBOSE_LOGS > 0
            ESP_LOGE(TAG, "❌ Max scan retries exceeded - BLE system may be faulty");
            ESP_LOGE(TAG, "💡 Consider restarting the device or checking BLE configuration");
            #endif
            current_state = BLE_STATE_IDLE;
            update_connection_status("", STATUS_ERROR);
            // Reset retry counter for next attempt
            scan_retry_count = 0;
        }
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ BLE scanning started successfully");
        ESP_LOGI(TAG, "🔍 Looking for potential ELM327 devices...");
        #endif
        update_connection_status("", STATUS_SCANNING);
    }
}

// Device management function stubs
void test_next_device(void) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 TEST NEXT DEVICE");
    ESP_LOGI(TAG, "  Current device: %d/%d", current_test_device + 1, discovered_count);
    #endif
    ESP_LOGI(TAG, "  📋 Devices in array:");  // ✅ ADD THIS BLOCK
    for (int i = 0; i < discovered_count; i++) {
        ESP_LOGI(TAG, "    [%d] '%s' - is_elm327=%s", 
                 i, discovered_devices[i].name,
                 discovered_devices[i].is_elm327 ? "YES" : "NO");
    }
    
    if (current_test_device >= discovered_count) {
        int elm327_count = 0;
        ESP_LOGI(TAG, "  🎯 All devices tested - checking for ELM327 devices");  // ✅ ADD THIS
        
        for (int i = 0; i < discovered_count; i++) {
            ESP_LOGI(TAG, "    Checking device %d: is_elm327=%s",   // ✅ ADD THIS
                     i, discovered_devices[i].is_elm327 ? "YES" : "NO");
            if (discovered_devices[i].is_elm327) {
                elm327_count++;
            }
        }
        
        ESP_LOGI(TAG, "  Found %d ELM327 devices", elm327_count);  // ✅ ADD THIS
        
        if (elm327_count > 0) {
            ESP_LOGI(TAG, "🎯 All devices tested - found %d ELM327 device(s)", elm327_count);
            select_best_elm327_device();
        } else {
            ESP_LOGW(TAG, "❌ No ELM327 devices found, restarting scan");
            restart_scan_sequence();
        }
        return;
    }
    
    discovered_device_t *device = &discovered_devices[current_test_device];
    
    char addr_str[18];
    addr_to_string(&device->addr, addr_str, sizeof(addr_str));
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔗 Connecting to device %d:", current_test_device + 1);
    ESP_LOGI(TAG, "  Name: '%s'", device->name);
    ESP_LOGI(TAG, "  Address: %s", addr_str);
    ESP_LOGI(TAG, "  RSSI: %d dBm", device->rssi);
    #endif
    

    
    current_state = BLE_STATE_CONNECTING;
    update_connection_status(device->name,STATUS_CONNECTING);

    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &device->addr, 
                            CONNECTION_TIMEOUT_MS, NULL, 
                            gap_event_handler, NULL);
    
    if (rc != 0) {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGE(TAG, "❌ Failed to initiate connection: %d", rc);
        #endif
        current_test_device++;
        update_connection_status(device->name,STATUS_ERROR);
        test_next_device();
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Connection attempt initiated");
        #endif
    }
}

static device_config_t create_device_config_from_discovered(const discovered_device_t *device) {
    device_config_t config;
    memset(&config, 0, sizeof(device_config_t));
    
    // Copy basic info
    strncpy(config.device_name, device->name, sizeof(config.device_name) - 1);
    
    // Convert address to string format
    char addr_str[18];
    addr_to_string(&device->addr, addr_str, sizeof(addr_str));
    strncpy(config.device_address, addr_str, sizeof(config.device_address) - 1);
    
    // Extract UUIDs from the characteristics we already discovered
    bool service_uuid_found = false;
    bool write_char_found = false;
    bool response_char_found = false;
    
    if (strlen(device->service_uuid) > 0) {
        strncpy(config.service_uuid, device->service_uuid, sizeof(config.service_uuid) - 1);
        service_uuid_found = true;
        ESP_LOGI(TAG, "  📝 Using stored service UUID from device: %s", device->service_uuid);
    } else {
        ESP_LOGW(TAG, "  ⚠️ No service UUID stored in device!");
    }
    
    for (int i = 0; i < device->all_char_count; i++) {
        char_info_t *ch = &device->all_characteristics[i];
        
        // Find write characteristic
        if (ch->handle == device->working_write_handle) {
            strncpy(config.write_char_uuid, ch->uuid_str, sizeof(config.write_char_uuid) - 1);
            write_char_found = true;
        }
        
        // Find response characteristic (notify or read)
        if (device->working_notify_handle > 0 && ch->handle == device->working_notify_handle) {
            strncpy(config.response_char_uuid, ch->uuid_str, sizeof(config.response_char_uuid) - 1);
            config.response_method = CONFIG_RESPONSE_METHOD_NOTIFY;
            response_char_found = true;
        } else if (device->working_read_handle > 0 && ch->handle == device->working_read_handle) {
            strncpy(config.response_char_uuid, ch->uuid_str, sizeof(config.response_char_uuid) - 1);
            config.response_method = CONFIG_RESPONSE_METHOD_READ;
            response_char_found = true;
        }
    }
    
    config.valid = (service_uuid_found && write_char_found && response_char_found);
    
    ESP_LOGI(TAG, "📋 Created device config from discovered device:");
    ESP_LOGI(TAG, "   Device: %s (%s)", config.device_name, config.device_address);
    ESP_LOGI(TAG, "   Service: %s", config.service_uuid);
    ESP_LOGI(TAG, "   Write: %s", config.write_char_uuid);
    ESP_LOGI(TAG, "   Response: %s (%s)", config.response_char_uuid,
             config.response_method == CONFIG_RESPONSE_METHOD_NOTIFY ? "NOTIFY" : "READ");
    ESP_LOGI(TAG, "   Valid: %s", config.valid ? "YES" : "NO");
    
    return config;
}

void select_best_elm327_device(void) {
    ESP_LOGI(TAG, "🎯 SELECT_BEST_ELM327_DEVICE");
    
    // Step 1: Find best ELM327 device by RSSI
    int best_rssi = -100;
    int best_index = -1;
    
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].is_elm327) {
            if (best_index == -1 || discovered_devices[i].rssi > best_rssi) {
                best_rssi = discovered_devices[i].rssi;
                best_index = i;
            }
        }
    }
    
    if (best_index == -1) {
        ESP_LOGW(TAG, "❌ No validated ELM327 devices found");
        restart_scan_sequence();
        return;
    }
    
    ESP_LOGI(TAG, "✅ Selected best ELM327 device: '%s' (RSSI: %d dBm)", 
             discovered_devices[best_index].name, best_rssi);
    
    // Step 2: Create configuration from selected device (BEFORE cleanup!)
    ESP_LOGI(TAG, "💾 Creating device configuration from test results");
    device_config_t selected_config = create_config_from_device(&discovered_devices[best_index]);
    
    if (!selected_config.valid) {
        ESP_LOGE(TAG, "❌ Failed to create valid configuration from device");
        restart_scan_sequence();
        return;
    }
    
    ESP_LOGI(TAG, "📋 Selected device configuration:");
    ESP_LOGI(TAG, "   Name: %s", selected_config.device_name);
    ESP_LOGI(TAG, "   Address: %s", selected_config.device_address);
    ESP_LOGI(TAG, "   Service: %s", selected_config.service_uuid);
    ESP_LOGI(TAG, "   Write: %s", selected_config.write_char_uuid);
    ESP_LOGI(TAG, "   Response: %s", selected_config.response_char_uuid);
    ESP_LOGI(TAG, "   Method: %s", config_response_method_to_string(selected_config.response_method));
    
    // Step 3: Clean up all test connections
    ESP_LOGI(TAG, "🧹 Cleaning up all test connections");
    ble_cleanup_discovery_phase_after_selection(best_index);
    
    // Step 4: Copy configuration to saved_device_config for reconnection
    ESP_LOGI(TAG, "📥 Saving configuration for reconnection");
    memcpy(&saved_device_config, &selected_config, sizeof(device_config_t));
    
    // Step 5: Clear discovered devices array (will be repopulated during reconnection)
    ESP_LOGI(TAG, "🗑️ Clearing discovered devices array");
    discovered_count = 0;
    current_test_device = 0;
    
    // Step 6: Set flag to use saved device mode for reconnection
    ESP_LOGI(TAG, "🔄 Switching to saved device reconnection mode");
    using_saved_device = true;
    direct_connection_attempts = 0;
    
    // Step 7: Initiate fresh connection with saved config
    ESP_LOGI(TAG, "🔌 Starting fresh connection to selected device");
    if (!start_direct_connection(&saved_device_config)) {
        ESP_LOGE(TAG, "❌ Failed to start connection to selected device");
        // Reset and try again
        using_saved_device = false;
        restart_scan_sequence();
    }
}

void ble_cleanup_discovery_phase_after_selection(int selected_index) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🧹 CLEANING UP DISCOVERY PHASE AFTER DEVICE SELECTION");
    ESP_LOGI(TAG, "  Selected device index: %d", selected_index);
    #endif
    
    if (selected_index < 0 || selected_index >= discovered_count) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGE(TAG, "❌ Invalid selected device index: %d (count: %d)", selected_index, discovered_count);
        #endif
        return;
    }
    
    size_t memory_before = esp_get_free_heap_size();
    
    // Get selected device (no search needed!)
    discovered_device_t *selected_device = &discovered_devices[selected_index];
    uint16_t selected_conn_handle = selected_device->conn_handle;
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📱 Selected device: '%s' (handle %d)", selected_device->name, selected_conn_handle);
    #endif
    
    // Step 1: Clean up ALL other devices
    int devices_cleaned = 0;
    int subscriptions_cleaned = 0;
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🗑️ Cleaning up %d other discovered devices", discovered_count - 1);
    #endif
    
    for (int i = 0; i < discovered_count; i++) {
        if (i == selected_index) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGD(TAG, "    ⏭️ Skipping selected device %d", i);
            #endif
            continue; // Skip the selected device
        }
        
        discovered_device_t *device = &discovered_devices[i];
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "    🧹 Cleaning device %d: '%s' (handle %d)", 
                 i, device->name, device->conn_handle);
        #endif
        
        // Clean up BLE subscriptions for this device
        if (device->all_char_count > 0) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGD(TAG, "      📵 Cleaning %d characteristic subscriptions", device->all_char_count);
            #endif
            
            for (int j = 0; j < device->all_char_count; j++) {
                char_info_t *ch = &device->all_characteristics[j];
                
                if (ch->can_notify && ch->handle > 0) {
                    ble_disable_notifications(device->conn_handle, ch->handle);
                    subscriptions_cleaned++;
                }
                
                if (ch->can_read && ch->handle > 0) {
                    ble_stop_read_operations(device->conn_handle, ch->handle);
                    subscriptions_cleaned++;
                }
            }
        }
        
        // Disconnect the device if connected (including selected device!)
        if (device->conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGD(TAG, "      ⚡ Disconnecting device");
            #endif
            ble_gap_terminate(device->conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        
        // Clean up ELM327 buffers for this device
        elm327_cleanup_device_buffers_for_handle(device->conn_handle);
        
        devices_cleaned++;
    }
    
    // Step 2: Wait for cleanup operations to complete
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  ⏳ Waiting for cleanup operations to complete...");
    #endif
    vTaskDelay(pdMS_TO_TICKS(200));
    
    // Step 3: Clear ALL devices from array (will be repopulated on reconnection)
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📦 Clearing discovered devices array (reconnection will repopulate)");
    #endif
    
    int old_discovered_count = discovered_count;
    
    // Clear ALL entries (including selected)
    for (int i = 0; i < discovered_count; i++) {
        memset(&discovered_devices[i], 0, sizeof(discovered_device_t));
    }
    
    // Update counts - array is now empty
    discovered_count = 0;
    current_test_device = 0;
    
    // Step 4: Clean up service discovery data
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🔧 Cleaning up service discovery data");
    #endif
    service_queue_count = 0;
    current_service_discovery = 0;
    all_services_found = false;
    
    // Clear service queue
    memset(service_queue, 0, sizeof(service_queue));
    
    // Step 5: Final memory cleanup
    vTaskDelay(pdMS_TO_TICKS(50)); // Allow garbage collection
    
    size_t memory_after = esp_get_free_heap_size();
    size_t memory_freed = memory_after - memory_before;
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ DISCOVERY PHASE CLEANUP COMPLETE");
    ESP_LOGI(TAG, "  Devices cleaned: %d", devices_cleaned);
    ESP_LOGI(TAG, "  Subscriptions cleaned: %d", subscriptions_cleaned);
    ESP_LOGI(TAG, "  Discovered devices: %d → %d", old_discovered_count, discovered_count);
    ESP_LOGI(TAG, "  Memory freed: %zu bytes (%zu KB)", memory_freed, memory_freed / 1024);
    ESP_LOGI(TAG, "  Free heap: %zu KB", memory_after / 1024);
    ESP_LOGI(TAG, "  Selected device: '%s' ready for operation", discovered_devices[0].name);
    #endif
}

void restart_scan_sequence(void) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 RESTART SCAN SEQUENCE");
    #endif
    
    // Reset state
    discovered_count = 0;
    current_test_device = 0;
    current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    current_state = BLE_STATE_IDLE;
    using_saved_device = false; // Reset saved device mode
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "⏳ Waiting 3 seconds before restarting scan...");
    #endif
    vTaskDelay(pdMS_TO_TICKS(3000));
    
    start_ble_scanning();
}

// Smart device detection functions
bool is_potential_elm327_device(const char* name, int8_t rssi) {
    if (!name) return false;
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔍 Evaluating device: '%s' (RSSI: %d)", name, rssi);
    #endif
    // Check for common ELM327 device names
    bool name_match = (strstr(name, "OBD") != NULL || 
                      strstr(name, "ELM") != NULL ||
                      strstr(name, "327") != NULL ||
                      strstr(name, "OBDII") != NULL ||
                      strstr(name, "OBD2") != NULL ||
                      strstr(name, "ELM327") != NULL);
    
    // TEMPORARILY DISABLE RSSI CHECK FOR DEBUGGING
    bool rssi_ok = true; // Accept any RSSI for now
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  Name match: %s, RSSI check: DISABLED (actual RSSI: %d dBm)", 
             name_match ? "YES" : "NO", rssi);
    
    if (rssi < -70) {
        ESP_LOGW(TAG, "  ⚠️ WARNING: Very weak signal (%d dBm) - this is unusual at close range!", rssi);
        ESP_LOGW(TAG, "     Normal BLE at 50cm should be -50 to -65 dBm");
        ESP_LOGW(TAG, "     Possible causes: weak ELM327 radio, interference, or ESP32 BLE issue");
    }
    #endif
    bool result = name_match && rssi_ok;
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  🎯 Final decision: %s", result ? "ACCEPT" : "REJECT");
    #endif
    
    return result;
}

void extract_device_name(const uint8_t *data, uint8_t len, char *name, size_t name_size) {
    // Initialize with default
    strncpy(name, "Unknown", name_size - 1);
    name[name_size - 1] = '\0';
    
    if (!data || len == 0) {
        return;
    }
    
    // Parse BLE advertisement data
    int i = 0;
    while (i < len) {
        uint8_t field_len = data[i];
        if (field_len == 0 || i + field_len >= len) {
            break;
        }
        
        uint8_t field_type = data[i + 1];
        
        // Check for Complete Local Name (0x09) or Shortened Local Name (0x08)
        if (field_type == 0x09 || field_type == 0x08) {
            int name_len = field_len - 1; // Subtract 1 for type byte
            if (name_len > 0 && name_len < name_size) {
                memcpy(name, &data[i + 2], name_len);
                name[name_len] = '\0';
                #if BLE_VERBOSE_LOGS == 2            
                ESP_LOGI(TAG, "  📛 Extracted name: '%s'", name);
                #endif
                return;
            }
        }
        
        i += field_len + 1;
    }
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "  📛 No name found in advertisement data");
    #endif
}

bool has_elm327_service_uuid(const uint8_t *data, uint8_t len) {
    if (!data || len == 0) {
        return false;
    }
    
    // Parse advertisement data looking for service UUIDs
    int i = 0;
    while (i < len) {
        uint8_t field_len = data[i];
        if (field_len == 0 || i + field_len >= len) {
            break;
        }
        
        uint8_t field_type = data[i + 1];
        
        // Check for 16-bit Service UUIDs (0x02 = incomplete, 0x03 = complete)
        if (field_type == 0x02 || field_type == 0x03) {
            // Check for ELM327 service UUID 0xFFF0
            for (int j = 2; j < field_len; j += 2) {
                if (i + j + 1 < len) {
                    uint16_t uuid = (data[i + j + 2] << 8) | data[i + j + 1];
                    if (uuid == 0xFFF0) {
                        #if BLE_VERBOSE_LOGS == 2
                        ESP_LOGI(TAG, "  🎯 Found ELM327 service UUID: 0x%04X", uuid);
                        #endif
                        return true;
                    }
                }
            }
        }
        
        i += field_len + 1;
    }
    
    return false;
}

int gap_event_handler_final(struct ble_gap_event *event, void *arg) {
    return gap_event_handler(event, arg);
}

bool ble_is_using_saved_device(void) {
    return using_saved_device;
}


// NEW: Comprehensive cleanup of all BLE subscriptions
void ble_cleanup_subscriptions(uint16_t conn_handle, 
                              const char_info_t *characteristics, 
                              int char_count,
                              uint16_t keep_notify_handle,
                              uint16_t keep_read_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🧹 CLEANING UP BLE SUBSCRIPTIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Total characteristics: %d", char_count);
    ESP_LOGI(TAG, "  Keep notify handle: %d", keep_notify_handle);
    ESP_LOGI(TAG, "  Keep read handle: %d", keep_read_handle);
    #endif
    if (!characteristics || char_count == 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "⚠️ No characteristics to clean up");
        #endif
        return;
    }
    
    int notifications_disabled = 0;
    int reads_cleaned = 0;
    
    for (int i = 0; i < char_count; i++) {
        const char_info_t *ch = &characteristics[i];
        
        // Disable notifications on all characteristics except the one we want to keep
        if (ch->can_notify && ch->handle != keep_notify_handle) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📵 Disabling notifications on %s (handle %d)", ch->uuid_str, ch->handle);
            #endif
            
            esp_err_t ret = ble_disable_notifications(conn_handle, ch->handle);
            if (ret == ESP_OK) {
                notifications_disabled++;
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "    ✅ Disabled successfully");
                #endif
            } else {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGW(TAG, "    ⚠️ Failed to disable");
                #endif
            }
            
            // Small delay between operations
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        
        // Note: Read callbacks are automatically unsubscribed when new reads are initiated
        // The BLE stack handles this internally, but we count them for logging
        if (ch->can_read && ch->handle != keep_read_handle) {
            reads_cleaned++;
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "  📖 Read subscription cleaned on %s (handle %d)", ch->uuid_str, ch->handle);
            #endif
        }
    }
    
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🧹 CLEANUP COMPLETE:");
    ESP_LOGI(TAG, "  Notifications disabled: %d", notifications_disabled);
    ESP_LOGI(TAG, "  Read subscriptions cleaned: %d", reads_cleaned);
    
    if (keep_notify_handle > 0) {
        ESP_LOGI(TAG, "  📢 Keeping notifications on handle: %d", keep_notify_handle);
    }
    #endif
    
    if (keep_read_handle > 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  📖 Keeping read subscription on handle: %d", keep_read_handle);
        #endif
        
        // Subscribe to the final read characteristic if needed
        esp_err_t ret = ble_read_characteristic(conn_handle, keep_read_handle);
        #if BLE_VERBOSE_LOGS == 2
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "    ✅ Final read subscription established");
        } else {
            ESP_LOGW(TAG, "    ⚠️ Failed to establish final read subscription");
        }
        #endif
    }
}

esp_err_t ble_disable_notifications(uint16_t conn_handle, uint16_t char_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📢❌ DISABLING NOTIFICATIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    #endif
    // Calculate CCCD handle (typically char_handle + 1)
    uint16_t cccd_handle = char_handle + 1;
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📝 CCCD Disable Configuration:");
    ESP_LOGI(TAG, "  Target characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  CCCD handle (calculated): %d", cccd_handle);
    ESP_LOGI(TAG, "  CCCD value: [0x00, 0x00] (disable)");
    #endif
    // Disable notifications by writing 0x0000 to CCCD
    uint8_t cccd_value[2] = {0x00, 0x00};
    
    int rc = ble_gattc_write_flat(conn_handle, cccd_handle, cccd_value, sizeof(cccd_value), NULL, NULL);
    
    if (rc == 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "✅ Notifications disabled successfully");
        #endif
        return ESP_OK;
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "⚠️ Failed to disable notifications: %d", rc);
        #endif
        return ESP_FAIL;
    }
}

void ble_cleanup_all_characteristic_subscriptions(uint16_t conn_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🧹 CLEANING UP ALL CHARACTERISTIC SUBSCRIPTIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    #endif
    
    // Find the device in our list
    discovered_device_t *device = NULL;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            break;
        }
    }
    
    if (!device) {
        #if BLE_VERBOSE_LOGS > 0
        ESP_LOGW(TAG, "⚠️ Device not found for cleanup");
        #endif
        return;
    }
    
    int cleanup_count = 0;
    
    // Disable notifications on ALL characteristics that were tested
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📢 Disabling notifications on all tested characteristics:");
    #endif

    // Clean up working characteristics
    if (device->working_notify_handle > 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  Disabling working notify handle: %d", device->working_notify_handle);
        #endif
        ble_disable_notifications(conn_handle, device->working_notify_handle);
        cleanup_count++;
    }
    
    // NEW: Stop read operations on all read characteristics
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📖 Stopping read operations on all tested characteristics:");
    #endif

    if (device->working_read_handle > 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "  Stopping working read handle: %d", device->working_read_handle);
        #endif
        ble_stop_read_operations(conn_handle, device->working_read_handle);
        cleanup_count++;
    }

    
    // Clean up discovered characteristics array
    if (device->all_char_count > 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "📋 Cleaning up discovered characteristics array (%d characteristics):", device->all_char_count);
        #endif
        
        for (int i = 0; i < device->all_char_count; i++) {
            char_info_t *ch = &device->all_characteristics[i];
            
            if (ch->can_notify && ch->handle > 0) {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "  Disabling notify on %s (handle %d)", ch->uuid_str, ch->handle);
                #endif
                ble_disable_notifications(conn_handle, ch->handle);
                cleanup_count++;
            }
            
            // NEW: Stop read operations on all read-capable characteristics
            if (ch->can_read && ch->handle > 0) {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "  Stopping read on %s (handle %d)", ch->uuid_str, ch->handle);
                #endif
                ble_stop_read_operations(conn_handle, ch->handle);
                cleanup_count++;
            }
        }
    }
    
    // NEW: Add delay to ensure cleanup completes
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "⏳ Waiting for cleanup to complete...");
    #endif
    vTaskDelay(pdMS_TO_TICKS(200));
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "✅ Cleanup complete - disabled %d characteristic operations", cleanup_count);
    #endif
}

void ble_subscribe_to_final_characteristic(uint16_t conn_handle, uint16_t notify_handle, uint16_t read_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🎯 SUBSCRIBING TO FINAL CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Notify handle: %d", notify_handle);
    ESP_LOGI(TAG, "  Read handle: %d", read_handle);
    
    // NEW: Ensure complete cleanup before subscribing
    ESP_LOGI(TAG, "🧹 Performing final cleanup before subscription");
    #endif
    ble_cleanup_all_characteristic_subscriptions(conn_handle);
    
    // Wait for cleanup to complete
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Priority: Use notification if available, otherwise use read
    if (notify_handle > 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "📢 Enabling notifications on final characteristic (handle %d)", notify_handle);
        #endif
        esp_err_t ret = ble_enable_notifications(conn_handle, notify_handle);
        if (ret == ESP_OK) {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGI(TAG, "✅ Final notification subscription successful");
            
            // NEW: Explicitly mark this as the only active notification
            ESP_LOGI(TAG, "📌 This is now the ONLY active notification source");
            #endif
        } else {
            #if BLE_VERBOSE_LOGS == 2
            ESP_LOGW(TAG, "⚠️ Failed to subscribe to final notify characteristic");
            #endif
            // Fallback to read if notify fails
            if (read_handle > 0) {
                #if BLE_VERBOSE_LOGS == 2
                ESP_LOGI(TAG, "🔄 Falling back to read characteristic");
                ESP_LOGI(TAG, "📖 Read mode - will use periodic polling");
                #endif
            }
        }
    } else if (read_handle > 0) {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGI(TAG, "📖 Using read characteristic (handle %d) - no notify available", read_handle);
        ESP_LOGI(TAG, "📌 This is now the ONLY active read source");
        #endif
    } else {
        #if BLE_VERBOSE_LOGS == 2
        ESP_LOGW(TAG, "⚠️ No valid response characteristic available");
        #endif
    }
}

esp_err_t ble_stop_read_operations(uint16_t conn_handle, uint16_t char_handle) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "📖❌ STOPPING READ OPERATIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    #endif
    
    // There's no direct "stop read" in NimBLE, but we can:
    // 1. Cancel any pending read operations
    // 2. Mark the characteristic as inactive in our tracking
    
    // Additional approach: Try to read once more to clear any pending state
    // This often helps clear internal NimBLE state
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 Performing cleanup read to clear internal state");
    #endif
    ble_gattc_read(conn_handle, char_handle, NULL, NULL);
    
    return ESP_OK;
}



void ble_mark_current_device_as_elm327(uint16_t conn_handle, 
                                      uint16_t write_handle,
                                      uint16_t notify_handle, 
                                      uint16_t read_handle,
                                      int command_format) {
    ESP_LOGI(TAG, "🏷️ MARKING DEVICE AS ELM327");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  discovered_count BEFORE marking: %d", discovered_count);  // ✅ ADD THIS
    
    // Find the specific device
    bool device_found = false;  // ✅ ADD THIS
    for (int i = 0; i < discovered_count; i++) {
        ESP_LOGI(TAG, "  Checking device %d: handle=%d, name='%s'", i, 
                 discovered_devices[i].conn_handle, discovered_devices[i].name);  // ✅ ADD THIS
        
        if (discovered_devices[i].conn_handle == conn_handle) {
            discovered_devices[i].is_elm327 = true;
            discovered_devices[i].working_write_handle = write_handle;
            discovered_devices[i].working_notify_handle = notify_handle;
            discovered_devices[i].working_read_handle = read_handle;
            discovered_devices[i].last_command_format = command_format;
            
            ESP_LOGI(TAG, "✅ Device '%s' at index %d marked as validated ELM327", 
                     discovered_devices[i].name, i);  // ✅ MODIFIED
            ESP_LOGI(TAG, "  📤 Write: %d, 📢 Notify: %d, 📖 Read: %d", 
                     write_handle, notify_handle, read_handle);
            device_found = true;  // ✅ ADD THIS
            break;
        }
    }
    
    if (!device_found) {  // ✅ ADD THIS WHOLE BLOCK
        ESP_LOGE(TAG, "❌ DEVICE NOT FOUND IN ARRAY!");
        ESP_LOGE(TAG, "  Looking for handle: %d", conn_handle);
        ESP_LOGE(TAG, "  Array has %d devices", discovered_count);
    }
    
    ESP_LOGI(TAG, "  discovered_count AFTER marking: %d", discovered_count);  // ✅ ADD THIS
    
    // Disconnect and continue testing
    if (using_saved_device) {
        // Saved device validated - stay connected and proceed to initialization
        ESP_LOGI(TAG, "✅ SAVED DEVICE VALIDATED - STAYING CONNECTED");
        current_state = BLE_STATE_CONNECTED;
        
        // Find and use the marked device
        for (int i = 0; i < discovered_count; i++) {
            if (discovered_devices[i].conn_handle == conn_handle) {
                elm327_connect_final(&discovered_devices[i]);
                return;
            }
        }
        // Fallback
        if (discovered_count > 0) {
            elm327_connect_final(&discovered_devices[0]);
        }
    } else {
        // Discovery mode - disconnect to test more devices
        ESP_LOGI(TAG, "⚡ Disconnecting to continue testing other devices");
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}

static void handle_selection_reconnection_disconnect(void) {
    #if BLE_VERBOSE_LOGS == 2
    ESP_LOGI(TAG, "🔄 SELECTION RECONNECTION DISCONNECT");
    ESP_LOGI(TAG, "   This is expected - cleaning up test connections");
    #endif
    
    // Reset connection state
    current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    current_state = BLE_STATE_IDLE;
    
    // Don't restart scan - we're in the middle of reconnection
    // The select_best_elm327_device() function will handle reconnection
}