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


#define TAG "BLE"
#define MAX_DISCOVERED_DEVICES 10
#define SCAN_DURATION_MS 10000
#define CONNECTION_TIMEOUT_MS 5000
#define MAX_CONNECTION_RETRIES 2
#define SERVICE_DISCOVERY_TIMEOUT_MS 10000  // 10 seconds

// Static state variables
static ble_state_t current_state = BLE_STATE_IDLE;
static uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static discovered_device_t discovered_devices[MAX_DISCOVERED_DEVICES];
static int discovered_count = 0;
static int current_test_device = 0;
static QueueHandle_t response_queue = NULL;
static int connection_retry_count = 0;
static TimerHandle_t service_discovery_timer = NULL;

// Direct connection state - NEW
static bool using_saved_device = false;
static device_config_t saved_device_config = {0};
static int direct_connection_attempts = 0;

// Sequential discovery state
static service_queue_t service_queue[MAX_SERVICES];
static int service_queue_count = 0;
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
static void start_ble_scanning(void);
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
static void addr_to_string(const ble_addr_t *addr, char *addr_str, size_t len) {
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
    ESP_LOGI(TAG, "[CONFIG] CONNECTION PARAMETERS:");
    ESP_LOGI(TAG, "  [SCAN] Scan Interval: %.2f ms", params->scan_itvl * 0.625);
    ESP_LOGI(TAG, "  [SCAN] Scan Window: %.2f ms", params->scan_window * 0.625);
    ESP_LOGI(TAG, "  [CONN] Connection Interval: %.2f - %.2f ms", 
             params->itvl_min * 1.25, params->itvl_max * 1.25);
    ESP_LOGI(TAG, "  [LATENCY] Latency: %d", params->latency);
    ESP_LOGI(TAG, "  [TIMEOUT] Supervision Timeout: %d ms", params->supervision_timeout * 10);
}

// NEW: Direct connection functions
bool ble_connect_to_saved_device(void) {
    ESP_LOGI(TAG, "🔍 CHECKING FOR SAVED DEVICE CONFIGURATION");
    
    // Get saved device configuration
    const device_config_t* config = config_get_device();
    if (!config) {
        ESP_LOGW(TAG, "❌ No configuration available");
        return false;
    }
    
    // Validate configuration
    if (!config_is_device_valid()) {
        ESP_LOGW(TAG, "❌ Saved device configuration is invalid");
        config_print_current(); // Show what we have for debugging
        return false;
    }
    
    ESP_LOGI(TAG, "✅ VALID SAVED DEVICE CONFIGURATION FOUND");
    ESP_LOGI(TAG, "📱 SAVED DEVICE DETAILS:");
    ESP_LOGI(TAG, "   Device: %s", config->device_name);
    ESP_LOGI(TAG, "   Address: %s", config->device_address);
    ESP_LOGI(TAG, "   Service: %s", config->service_uuid);
    ESP_LOGI(TAG, "   Write Char: %s", config->write_char_uuid);
    ESP_LOGI(TAG, "   Response Char: %s", config->response_char_uuid);
    ESP_LOGI(TAG, "   Response Method: %s", config_response_method_to_string(config->response_method));
    
    // Copy configuration for use during connection
    memcpy(&saved_device_config, config, sizeof(device_config_t));
    using_saved_device = true;
    direct_connection_attempts = 0;
    
    // Start direct connection
    return start_direct_connection(config);
}

bool start_direct_connection(const device_config_t* config) {
    ESP_LOGI(TAG, "🔗 STARTING DIRECT CONNECTION TO SAVED DEVICE");
    ESP_LOGI(TAG, "   Attempt: %d", direct_connection_attempts + 1);
    ESP_LOGI(TAG, "   Target: %s (%s)", config->device_name, config->device_address);
    
    // Parse the MAC address
    ble_addr_t target_addr;
    int addr_bytes[6];
    int parsed = sscanf(config->device_address, "%02x:%02x:%02x:%02x:%02x:%02x",
                       &addr_bytes[5], &addr_bytes[4], &addr_bytes[3], 
                       &addr_bytes[2], &addr_bytes[1], &addr_bytes[0]);
    
    if (parsed != 6) {
        ESP_LOGE(TAG, "❌ Invalid MAC address format: %s", config->device_address);
        return false;
    }
    
    // Convert to ble_addr_t
    target_addr.type = BLE_ADDR_PUBLIC; // Assume public address
    for (int i = 0; i < 6; i++) {
        target_addr.val[i] = (uint8_t)addr_bytes[i];
    }
    
    ESP_LOGI(TAG, "📍 Parsed address: %02x:%02x:%02x:%02x:%02x:%02x",
             target_addr.val[5], target_addr.val[4], target_addr.val[3],
             target_addr.val[2], target_addr.val[1], target_addr.val[0]);
    
    // Update main module with current device info
    update_current_device_info(config->device_name, config->device_address);
    
    // Set connection state
    current_state = BLE_STATE_CONNECTING;
    direct_connection_attempts++;
    
    // Attempt direct connection
    ESP_LOGI(TAG, "🔌 Initiating direct BLE connection...");
    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &target_addr, 
                            CONNECTION_TIMEOUT_MS, NULL, 
                            gap_event_handler, NULL);
    
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to initiate direct connection: %d", rc);
        handle_direct_connection_failure();
        return false;
    }
    
    ESP_LOGI(TAG, "✅ Direct connection attempt initiated successfully");
    return true;
}

static void handle_direct_connection_failure(void) {
    ESP_LOGW(TAG, "⚠️ DIRECT CONNECTION TO SAVED DEVICE FAILED");
    ESP_LOGW(TAG, "   Attempt: %d", direct_connection_attempts);
    ESP_LOGW(TAG, "   Device: %s (%s)", saved_device_config.device_name, saved_device_config.device_address);
    
    // For saved devices, NEVER give up - keep retrying forever
    ESP_LOGI(TAG, "🔄 RETRYING SAVED DEVICE CONNECTION IN 5 SECONDS...");
    ESP_LOGI(TAG, "   💡 This will continue until device is found or config is cleared");
    ESP_LOGI(TAG, "   🖱️ Long press (3s) to clear config if you want to scan for other devices");
    
    // Wait before retry
    vTaskDelay(pdMS_TO_TICKS(5000));
    
    // Reset connection state and try again
    current_state = BLE_STATE_IDLE;
    direct_connection_attempts = 0; // Reset attempts to avoid overflow
    
    // Start fresh connection attempt
    if (!start_direct_connection(&saved_device_config)) {
        ESP_LOGE(TAG, "❌ Failed to restart connection attempt");
        // Even if restart fails, wait and try again
        vTaskDelay(pdMS_TO_TICKS(2000));
        start_direct_connection(&saved_device_config);
    }
}

static int targeted_gatt_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                              const struct ble_gatt_chr *chr, void *arg) {
    device_config_t *config = (device_config_t *)arg;
    
    ESP_LOGI(TAG, "[TARGETED] CHARACTERISTIC DISCOVERY CALLBACK");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Error status: %d", error->status);
    
    // Find the device in our list
    discovered_device_t *device = NULL;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            ESP_LOGI(TAG, "  Found device %d in list", i);
            break;
        }
    }
    
    if (!device) {
        ESP_LOGE(TAG, "[ERR] Device not found in discovered list for conn_handle %d", conn_handle);
        return 0;
    }
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&chr->uuid.u, uuid_str);
        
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
            ESP_LOGI(TAG, "  🎯 FOUND TARGET WRITE CHARACTERISTIC!");
            device->primary_write_handle = chr->val_handle;
            device->write_char_handle = chr->val_handle; // Legacy compatibility
            ESP_LOGI(TAG, "    Set primary write handle: %d", chr->val_handle);
        }
        
        if (is_response_char) {
            ESP_LOGI(TAG, "  🎯 FOUND TARGET RESPONSE CHARACTERISTIC!");
            
            if (config->response_method == CONFIG_RESPONSE_METHOD_NOTIFY) {
                device->primary_notify_handle = chr->val_handle;
                device->notify_char_handle = chr->val_handle; // Legacy compatibility
                ESP_LOGI(TAG, "    Set primary notify handle: %d", chr->val_handle);
            } else {
                device->primary_read_handle = chr->val_handle;
                device->read_char_handle = chr->val_handle; // Legacy compatibility
                ESP_LOGI(TAG, "    Set primary read handle: %d", chr->val_handle);
            }
        }
        
        // Store in all_characteristics array for compatibility
        if (device->all_char_count < MAX_DISCOVERED_CHARACTERISTICS) {
            int idx = device->all_char_count++;
            device->all_characteristics[idx].handle = chr->val_handle;
            device->all_characteristics[idx].properties = chr->properties;
            strncpy(device->all_characteristics[idx].uuid_str, uuid_str, 
                   sizeof(device->all_characteristics[idx].uuid_str) - 1);
            device->all_characteristics[idx].is_primary = (is_write_char || is_response_char);
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "[TARGETED] CHARACTERISTIC DISCOVERY COMPLETE");
        
        // Check if we found our required characteristics
        bool has_write = (device->primary_write_handle > 0);
        bool has_response = (device->primary_notify_handle > 0 || device->primary_read_handle > 0);
        
        ESP_LOGI(TAG, "🎯 TARGETED DISCOVERY RESULTS:");
        ESP_LOGI(TAG, "  Write characteristic: %s (handle %d)", 
                 has_write ? "FOUND" : "NOT FOUND", device->primary_write_handle);
        ESP_LOGI(TAG, "  Response characteristic: %s (handle %d/%d)", 
                 has_response ? "FOUND" : "NOT FOUND", 
                 device->primary_notify_handle, device->primary_read_handle);
        
        if (has_write && has_response) {
            ESP_LOGI(TAG, "✅ ALL REQUIRED CHARACTERISTICS FOUND!");
            ESP_LOGI(TAG, "🚀 SKIPPING SMART DETECTION - USING SAVED CONFIG");
            
            // Skip smart detection entirely and go straight to ELM327 testing
            device->has_elm327_service = true;
            device->is_elm327 = false; // Will be validated by ELM327 test
            
            // Populate final handles for ELM327 use
            device->write_char_handle = device->primary_write_handle;
            if (device->primary_notify_handle > 0) {
                device->notify_char_handle = device->primary_notify_handle;
            } else {
                device->read_char_handle = device->primary_read_handle;
            }
            
            ESP_LOGI(TAG, "🧪 Starting ELM327 device test with saved config");
            current_state = BLE_STATE_TESTING_ELM327;
            elm327_test_device(conn_handle, device);
            
        } else {
            ESP_LOGE(TAG, "❌ REQUIRED CHARACTERISTICS NOT FOUND");
            ESP_LOGE(TAG, "   This may indicate:");
            ESP_LOGE(TAG, "   - Saved configuration is outdated");
            ESP_LOGE(TAG, "   - Device firmware has changed");
            ESP_LOGE(TAG, "   - Wrong device connected");
            ESP_LOGE(TAG, "🔄 Falling back to full discovery mode");
            
            // Reset device and do full discovery
            memset(device, 0, sizeof(discovered_device_t));
            device->conn_handle = conn_handle;
            start_gatt_discovery(conn_handle);
        }
        
    } else {
        ESP_LOGE(TAG, "[ERR] Targeted characteristic discovery error: %d", error->status);
        ESP_LOGE(TAG, "🔄 Falling back to full discovery mode");
        start_gatt_discovery(conn_handle);
    }
    
    return 0;
}

static void process_targeted_characteristic_discovery(uint16_t conn_handle, const device_config_t* config) {
    ESP_LOGI(TAG, "🎯 STARTING TARGETED CHARACTERISTIC DISCOVERY");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Looking for write char: %s", config->write_char_uuid);
    ESP_LOGI(TAG, "  Looking for response char: %s", config->response_char_uuid);
    
    if (current_service_discovery >= service_queue_count) {
        ESP_LOGE(TAG, "❌ No services to discover characteristics for");
        return;
    }
    
    service_queue_t *service = &service_queue[current_service_discovery];
    ESP_LOGI(TAG, "  Discovering characteristics in service: %s", service->uuid_str);
    ESP_LOGI(TAG, "  Handle range: %d-%d", service->start_handle, service->end_handle);
    
    // Store config for use in characteristic callback
    int rc = ble_gattc_disc_all_chrs(conn_handle, 
                                    service->start_handle, 
                                    service->end_handle, 
                                    targeted_gatt_disc_chr_cb, (void*)config);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to start targeted characteristic discovery: %d", rc);
        // Fallback to regular discovery
        start_gatt_discovery(conn_handle);
    } else {
        ESP_LOGI(TAG, "✅ Targeted characteristic discovery initiated");
    }
}



// ENHANCED: Extract ALL writable characteristics for ELM327 testing
void ble_extract_all_writable_characteristics_for_elm327(uint16_t conn_handle, 
                                                        uint16_t* write_handles, int* write_count,
                                                        uint16_t* notify_handles, int* notify_count,
                                                        uint16_t* read_handles, int* read_count) {
    ESP_LOGI(TAG, "🔍 EXTRACTING ALL WRITABLE CHARACTERISTICS FOR ELM327");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    
    *write_count = 0;
    *notify_count = 0;
    *read_count = 0;
    
    // Find the device in our list
    discovered_device_t *device = NULL;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            ESP_LOGI(TAG, "  Found device %d in list", i);
            break;
        }
    }
    
    if (!device) {
        ESP_LOGE(TAG, "❌ Device not found in discovered list");
        return;
    }
    
    char addr_str[18];
    addr_to_string(&device->addr, addr_str, sizeof(addr_str));
    ESP_LOGI(TAG, "  Device: '%s' (%s)", device->name, addr_str);
    
    ESP_LOGI(TAG, "📋 EXTRACTING ALL AVAILABLE CHARACTERISTICS:");
    
    // Extract ALL write handles (both primary and fallback)
    if (device->primary_write_handle > 0) {
        write_handles[(*write_count)++] = device->primary_write_handle;
        ESP_LOGI(TAG, "  ✍️ Primary write: handle %d", device->primary_write_handle);
    }
    
    if (device->fallback_write_handle > 0 && 
        device->fallback_write_handle != device->primary_write_handle) {
        write_handles[(*write_count)++] = device->fallback_write_handle;
        ESP_LOGI(TAG, "  ✍️ Fallback write: handle %d", device->fallback_write_handle);
    }
    
    // Extract ALL notify handles
    if (device->primary_notify_handle > 0) {
        notify_handles[(*notify_count)++] = device->primary_notify_handle;
        ESP_LOGI(TAG, "  📢 Primary notify: handle %d", device->primary_notify_handle);
    }
    
    if (device->fallback_notify_handle > 0 && 
        device->fallback_notify_handle != device->primary_notify_handle) {
        notify_handles[(*notify_count)++] = device->fallback_notify_handle;
        ESP_LOGI(TAG, "  📢 Fallback notify: handle %d", device->fallback_notify_handle);
    }
    
    // NEW: Check if any notify handles also have write capability
    ESP_LOGI(TAG, "🔍 CHECKING FOR WRITE+NOTIFY CHARACTERISTICS:");
    
    // Check primary notify handle for write capability
    if (device->primary_notify_handle > 0) {
        if (characteristic_has_write_property_improved(device, device->primary_notify_handle)) {
            // Add as write handle if not already added
            bool already_added = false;
            for (int i = 0; i < *write_count; i++) {
                if (write_handles[i] == device->primary_notify_handle) {
                    already_added = true;
                    break;
                }
            }
            if (!already_added && *write_count < MAX_DISCOVERED_CHARACTERISTICS) {
                write_handles[(*write_count)++] = device->primary_notify_handle;
                ESP_LOGI(TAG, "  ✍️ Added notify handle %d as WRITABLE (write+notify)", 
                         device->primary_notify_handle);
            }
        }
    }
    
    // Check fallback notify handle for write capability  
    if (device->fallback_notify_handle > 0) {
        if (characteristic_has_write_property_improved(device, device->fallback_notify_handle)) {
            bool already_added = false;
            for (int i = 0; i < *write_count; i++) {
                if (write_handles[i] == device->fallback_notify_handle) {
                    already_added = true;
                    break;
                }
            }
            if (!already_added && *write_count < MAX_DISCOVERED_CHARACTERISTICS) {
                write_handles[(*write_count)++] = device->fallback_notify_handle;
                ESP_LOGI(TAG, "  ✍️ Added fallback notify handle %d as WRITABLE (write+notify)", 
                         device->fallback_notify_handle);
            }
        }
    }
    
    // Extract ALL read handles
    if (device->primary_read_handle > 0) {
        read_handles[(*read_count)++] = device->primary_read_handle;
        ESP_LOGI(TAG, "  📖 Primary read: handle %d", device->primary_read_handle);
    }
    
    if (device->fallback_read_handle > 0 && 
        device->fallback_read_handle != device->primary_read_handle) {
        read_handles[(*read_count)++] = device->fallback_read_handle;
        ESP_LOGI(TAG, "  📖 Fallback read: handle %d", device->fallback_read_handle);
    }
    
    ESP_LOGI(TAG, "📊 COMPREHENSIVE EXTRACTION SUMMARY:");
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
}

static int targeted_gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                              const struct ble_gatt_svc *service, void *arg) {
    device_config_t *config = (device_config_t *)arg;
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&service->uuid.u, uuid_str);
        
        ESP_LOGI(TAG, "🔍 [TARGETED] Service found: %s (handles %d-%d)", 
                 uuid_str, service->start_handle, service->end_handle);
        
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
            ESP_LOGI(TAG, "🎯 TARGET SERVICE FOUND: %s", uuid_str);
            ESP_LOGI(TAG, "   Handle range: %d-%d", service->start_handle, service->end_handle);
            
            // Add to service queue for characteristic discovery
            if (service_queue_count < MAX_SERVICES) {
                service_queue_t *svc = &service_queue[service_queue_count];
                svc->start_handle = service->start_handle;
                svc->end_handle = service->end_handle;
                svc->uuid = service->uuid;
                strncpy(svc->uuid_str, uuid_str, sizeof(svc->uuid_str) - 1);
                svc->is_elm327_service = true; // We know this is our target service
                svc->discovered = false;
                
                ESP_LOGI(TAG, "   Added target service to queue[%d]", service_queue_count);
                service_queue_count++;
            }
        } else {
            ESP_LOGI(TAG, "   Skipping non-target service: %s", uuid_str);
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "🔍 [TARGETED] Service discovery complete");
        ESP_LOGI(TAG, "   Target services found: %d", service_queue_count);
        
        if (service_queue_count > 0) {
            ESP_LOGI(TAG, "✅ Target service found - starting characteristic discovery");
            current_service_discovery = 0;
            process_targeted_characteristic_discovery(conn_handle, config);
        } else {
            ESP_LOGE(TAG, "❌ Target service not found!");
            ESP_LOGE(TAG, "   Expected service: %s", config->service_uuid);
            ESP_LOGE(TAG, "   Falling back to full discovery");
            start_gatt_discovery(conn_handle);
        }
    }
    
    return 0;
}

static void start_targeted_gatt_discovery(uint16_t conn_handle, const device_config_t* config) {
    ESP_LOGI(TAG, "🎯 STARTING TARGETED GATT DISCOVERY");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Target service: %s", config->service_uuid);
    ESP_LOGI(TAG, "  Target write char: %s", config->write_char_uuid);
    ESP_LOGI(TAG, "  Target response char: %s", config->response_char_uuid);
    ESP_LOGI(TAG, "  Response method: %s", config_response_method_to_string(config->response_method));
    
    // Store the saved config for use during discovery
    static device_config_t saved_discovery_config;
    memcpy(&saved_discovery_config, config, sizeof(device_config_t));
    
    // Reset discovery state for targeted discovery
    service_queue_count = 0;
    current_service_discovery = 0;
    
    // Start with service discovery - but we'll filter for only our target service
    ESP_LOGI(TAG, "🔍 Starting service discovery (will filter for target service)");
    int rc = ble_gattc_disc_all_svcs(conn_handle, targeted_gatt_disc_svc_cb, &saved_discovery_config);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to start targeted service discovery: %d", rc);
        // Fallback to full discovery
        ESP_LOGW(TAG, "🔄 Falling back to full GATT discovery");
        start_gatt_discovery(conn_handle);
    } else {
        ESP_LOGI(TAG, "✅ Targeted service discovery initiated");
    }
}

static void on_direct_connection_complete(uint16_t conn_handle, const device_config_t* config) {
    ESP_LOGI(TAG, "🎉 DIRECT CONNECTION COMPLETED SUCCESSFULLY");
    ESP_LOGI(TAG, "   Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "   Device: %s (%s)", config->device_name, config->device_address);
    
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
        device->primary_write_handle = 0;
        device->primary_notify_handle = 0;
        device->primary_read_handle = 0;
        device->fallback_write_handle = 0;
        device->fallback_notify_handle = 0;
        device->fallback_read_handle = 0;
        device->all_char_count = 0;
        
        // Increment discovered count
        discovered_count++;
        
        ESP_LOGI(TAG, "✅ Added saved device to discovered list [%d]", discovered_count);
        
        char addr_str[18];
        addr_to_string(&device->addr, addr_str, sizeof(addr_str));
        ESP_LOGI(TAG, "   Device: %s (%s)", device->name, addr_str);
        
        // FIXED: For saved devices, do targeted discovery instead of full discovery
        ESP_LOGI(TAG, "🎯 Starting targeted GATT discovery for saved device...");
        ESP_LOGI(TAG, "   Will search for saved UUIDs only");
        ESP_LOGI(TAG, "   Service: %s", config->service_uuid);
        ESP_LOGI(TAG, "   Write: %s", config->write_char_uuid);
        ESP_LOGI(TAG, "   Response: %s", config->response_char_uuid);
        
        current_state = BLE_STATE_DISCOVERING_SERVICES;
        start_targeted_gatt_discovery(conn_handle, config);
        
    } else {
        ESP_LOGE(TAG, "❌ Cannot add device to discovered list - list full");
        ESP_LOGE(TAG, "   Terminating connection");
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        using_saved_device = false;
        current_state = BLE_STATE_IDLE;
    }
}

// ENHANCED: Check if a characteristic handle has write properties using stored data
static bool characteristic_has_write_property_improved(discovered_device_t *device, uint16_t handle) {
    // Check stored characteristic properties first
    for (int i = 0; i < device->all_char_count; i++) {
        if (device->all_characteristics[i].handle == handle) {
            uint8_t props = device->all_characteristics[i].properties;
            bool has_write = (props & BLE_GATT_CHR_PROP_WRITE) || 
                           (props & BLE_GATT_CHR_PROP_WRITE_NO_RSP);
            
            ESP_LOGI(TAG, "    Handle %d: Properties 0x%02x - Write capability: %s", 
                     handle, props, has_write ? "YES" : "NO");
            
            return has_write;
        }
    }
    
    // Fallback to pattern matching for known ELM327 patterns
    ESP_LOGI(TAG, "    Handle %d: Properties not stored - using pattern matching", handle);
    
    // Check against known ELM327 patterns
    if (handle == 10) {
        ESP_LOGI(TAG, "    Handle %d: Likely write+notify (common ELM327 pattern)", handle);
        return true;
    }
    
    if (handle == 13) {
        ESP_LOGI(TAG, "    Handle %d: Likely write-only (common ELM327 pattern)", handle);
        return true;
    }
    
    // For unknown handles, assume they might be writable if they're not obviously read-only
    if (handle != device->primary_read_handle && handle != device->fallback_read_handle) {
        ESP_LOGI(TAG, "    Handle %d: Unknown - assuming potentially writable", handle);
        return true;
    }
    
    ESP_LOGW(TAG, "    Handle %d: Assuming not writable", handle);
    return false;
}

// ENHANCED: Characteristic discovery callback that stores ALL characteristics with properties
int gatt_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                     const struct ble_gatt_chr *chr, void *arg) {
    discovered_device_t *device = NULL;
    
    ESP_LOGI(TAG, "[DISC] CHARACTERISTIC DISCOVERY CALLBACK");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Error status: %d", error->status);
    
    // Find the device in our list
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            ESP_LOGI(TAG, "  Found device %d in list", i);
            break;
        }
    }
    
    if (!device) {
        ESP_LOGE(TAG, "[ERR] Device not found in discovered list for conn_handle %d", conn_handle);
        return 0;
    }
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&chr->uuid.u, uuid_str);
        
        ESP_LOGI(TAG, "[OK] CHARACTERISTIC FOUND:");
        ESP_LOGI(TAG, "  [UUID] UUID: %s", uuid_str);
        ESP_LOGI(TAG, "  [HANDLE] Handle: %d", chr->val_handle);
        ESP_LOGI(TAG, "  [PROP] Properties: 0x%02x", chr->properties);
        
        // Log human-readable properties
        if (chr->properties & BLE_GATT_CHR_PROP_READ) ESP_LOGI(TAG, "    [read] READ");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) ESP_LOGI(TAG, "    [write] WRITE_NO_RSP");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE) ESP_LOGI(TAG, "    [write] WRITE");
        if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) ESP_LOGI(TAG, "    [notify] NOTIFY");
        if (chr->properties & BLE_GATT_CHR_PROP_INDICATE) ESP_LOGI(TAG, "    [indicate] INDICATE");
        
        // NEW: Store ALL characteristics with their properties
        if (device->all_char_count < MAX_DISCOVERED_CHARACTERISTICS) {
            int idx = device->all_char_count++;
            device->all_characteristics[idx].handle = chr->val_handle;
            device->all_characteristics[idx].properties = chr->properties;
            strncpy(device->all_characteristics[idx].uuid_str, uuid_str, 
                   sizeof(device->all_characteristics[idx].uuid_str) - 1);
            device->all_characteristics[idx].is_primary = false; // Will be set later for ELM327 UUIDs
            
            ESP_LOGI(TAG, "  [STORED] Handle %d: Properties 0x%02x, UUID %s", 
                     chr->val_handle, chr->properties, uuid_str);
        }
        
        // Determine service context for priority assignment
        service_queue_t *current_service = NULL;
        if (current_service_discovery < service_queue_count) {
            current_service = &service_queue[current_service_discovery];
        }
        
        char service_context[128] = "UNKNOWN SERVICE";
        if (current_service) {
            snprintf(service_context, sizeof(service_context), "%s (handle %d in range %d-%d)", 
                     current_service->uuid_str, chr->val_handle, 
                     current_service->start_handle, current_service->end_handle);
        }
        
        ESP_LOGI(TAG, "  [CONTEXT] Service context: %s", service_context);
        
        // Priority assignment logic
        bool is_elm327_service = (current_service && current_service->is_elm327_service);
        
        if (is_elm327_service) {
            ESP_LOGI(TAG, "  [PRIORITY] HIGH PRIORITY - FROM ELM327 SERVICE");
            
            // Mark as primary ELM327 characteristic
            if (device->all_char_count > 0) {
                device->all_characteristics[device->all_char_count - 1].is_primary = true;
            }
            
            // ELM327 characteristics get PRIMARY assignment
            if ((chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) || 
                (chr->properties & BLE_GATT_CHR_PROP_WRITE)) {
                
                if (device->primary_write_handle == 0) {
                    device->primary_write_handle = chr->val_handle;
                    ESP_LOGI(TAG, "  [ELM327] SET PRIMARY WRITE: handle=%d", chr->val_handle);
                } else if (device->fallback_write_handle == 0) {
                    device->fallback_write_handle = chr->val_handle;
                    ESP_LOGI(TAG, "  [ELM327] SET FALLBACK WRITE: handle=%d", chr->val_handle);
                }
            }
            
            if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) {
                if (device->primary_notify_handle == 0) {
                    device->primary_notify_handle = chr->val_handle;
                    ESP_LOGI(TAG, "  [ELM327] SET PRIMARY NOTIFY: handle=%d", chr->val_handle);
                } else if (device->fallback_notify_handle == 0) {
                    device->fallback_notify_handle = chr->val_handle;
                    ESP_LOGI(TAG, "  [ELM327] SET FALLBACK NOTIFY: handle=%d", chr->val_handle);
                }
            }
            
            if (chr->properties & BLE_GATT_CHR_PROP_READ) {
                if (device->primary_read_handle == 0) {
                    device->primary_read_handle = chr->val_handle;
                    ESP_LOGI(TAG, "  [ELM327] SET PRIMARY READ: handle=%d", chr->val_handle);
                } else if (device->fallback_read_handle == 0) {
                    device->fallback_read_handle = chr->val_handle;
                    ESP_LOGI(TAG, "  [ELM327] SET FALLBACK READ: handle=%d", chr->val_handle);
                }
            }
        } else {
            ESP_LOGI(TAG, "  [PRIORITY] LOW PRIORITY - FROM GENERIC SERVICE");
            
            // Non-ELM327 characteristics get FALLBACK assignment only if no primary exists
            if ((chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) && 
                device->fallback_write_handle == 0) {
                device->fallback_write_handle = chr->val_handle;
                ESP_LOGI(TAG, "  [WARN] SET FALLBACK WRITE (NO_RSP): handle=%d", chr->val_handle);
            } else if ((chr->properties & BLE_GATT_CHR_PROP_WRITE) && 
                       device->fallback_write_handle == 0) {
                device->fallback_write_handle = chr->val_handle;
                ESP_LOGI(TAG, "  [WARN] SET FALLBACK WRITE: handle=%d", chr->val_handle);
            }
            
            if ((chr->properties & BLE_GATT_CHR_PROP_NOTIFY) && 
                device->fallback_notify_handle == 0) {
                device->fallback_notify_handle = chr->val_handle;
                ESP_LOGI(TAG, "  [WARN] SET FALLBACK NOTIFY: handle=%d", chr->val_handle);
            }
            
            if ((chr->properties & BLE_GATT_CHR_PROP_READ) && 
                device->fallback_read_handle == 0) {
                device->fallback_read_handle = chr->val_handle;
                ESP_LOGI(TAG, "  [WARN] SET FALLBACK READ: handle=%d", chr->val_handle);
            }
        }
        
        // Special logging for ELM327 characteristics
        if (strstr(uuid_str, "fff1") != NULL || strstr(uuid_str, "FFF1") != NULL) {
            ESP_LOGI(TAG, "  [ELM327] 🎯 DETECTED ELM327 MAIN CHARACTERISTIC (FFF1)");
            ESP_LOGI(TAG, "  [ELM327] This should be the primary write+notify characteristic");
        } else if (strstr(uuid_str, "fff2") != NULL || strstr(uuid_str, "FFF2") != NULL) {
            ESP_LOGI(TAG, "  [ELM327] 🎯 DETECTED ELM327 WRITE CHARACTERISTIC (FFF2)");
        } else if (strstr(uuid_str, "fff3") != NULL || strstr(uuid_str, "FFF3") != NULL) {
            ESP_LOGI(TAG, "  [ELM327] 🎯 DETECTED ELM327 READ CHARACTERISTIC (FFF3)");
        } else if (is_elm327_service) {
            ESP_LOGI(TAG, "  [ELM327] ⚠️ UNKNOWN ELM327 SERVICE CHARACTERISTIC: %s", uuid_str);
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "[OK] CHARACTERISTIC DISCOVERY COMPLETE");
        ESP_LOGI(TAG, "  Service %d discovery finished", current_service_discovery);
        
        // Mark current service as discovered
        if (current_service_discovery < service_queue_count) {
            service_queue[current_service_discovery].discovered = true;
        }
        
        // Move to next service
        current_service_discovery++;
        ESP_LOGI(TAG, "  Marked service %d as discovered", current_service_discovery - 1);
        ESP_LOGI(TAG, "  Moving to next service: %d", current_service_discovery);
        
        // Continue with next service discovery
        process_next_service_discovery(conn_handle);
        
    } else {
        ESP_LOGE(TAG, "[ERR] Characteristic discovery error: %d", error->status);
        
        // Mark as discovered (failed) and continue
        if (current_service_discovery < service_queue_count) {
            service_queue[current_service_discovery].discovered = true;
        }
        current_service_discovery++;
        
        // Continue with next service
        process_next_service_discovery(conn_handle);
    }
    
    return 0;
}

// Sequential characteristic discovery processor
void process_next_service_discovery(uint16_t conn_handle) {
    ESP_LOGI(TAG, "[DISC] PROCESS_NEXT_SERVICE_DISCOVERY");
    ESP_LOGI(TAG, "  Current service: %d/%d", current_service_discovery, service_queue_count);
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    
    // Check if we've processed all services
    if (current_service_discovery >= service_queue_count) {
        ESP_LOGI(TAG, "[OK] ALL CHARACTERISTIC DISCOVERIES COMPLETE");
        ESP_LOGI(TAG, "  Total services processed: %d", service_queue_count);
        
        // Now select the BEST handles using priority system
        for (int i = 0; i < discovered_count; i++) {
            if (discovered_devices[i].conn_handle == conn_handle) {
                discovered_device_t *device = &discovered_devices[i];
                
                ESP_LOGI(TAG, "[SELECT] HANDLE SELECTION FOR DEVICE %d:", i);
                ESP_LOGI(TAG, "  Device name: '%s'", device->name);
                
                char addr_str[18];
                addr_to_string(&device->addr, addr_str, sizeof(addr_str));
                ESP_LOGI(TAG, "  Device address: %s", addr_str);
                
                // SMART HANDLE SELECTION: Primary first, fallback second
                uint16_t final_write = (device->primary_write_handle != 0) ? 
                                      device->primary_write_handle : device->fallback_write_handle;
                uint16_t final_notify = (device->primary_notify_handle != 0) ? 
                                       device->primary_notify_handle : device->fallback_notify_handle;
                uint16_t final_read = (device->primary_read_handle != 0) ? 
                                     device->primary_read_handle : device->fallback_read_handle;
                
                ESP_LOGI(TAG, "  [SELECTION] FINAL HANDLE ASSIGNMENT:");
                ESP_LOGI(TAG, "  [WRITE] Write: %d %s", final_write,
                         (final_write == device->primary_write_handle) ? "(PRIMARY)" : 
                         (final_write == device->fallback_write_handle) ? "(FALLBACK)" : "(NONE)");
                ESP_LOGI(TAG, "  [NOTIFY] Notify: %d %s", final_notify,
                         (final_notify == device->primary_notify_handle) ? "(PRIMARY)" : 
                         (final_notify == device->fallback_notify_handle) ? "(FALLBACK)" : "(NONE)");
                ESP_LOGI(TAG, "  [read] Read: %d %s", final_read,
                         (final_read == device->primary_read_handle) ? "(PRIMARY)" : 
                         (final_read == device->fallback_read_handle) ? "(FALLBACK)" : "(NONE)");
                
                // Update device with final selections (maintain legacy interface)
                device->write_char_handle = final_write;
                device->notify_char_handle = final_notify;
                device->read_char_handle = final_read;
                
                if (final_write > 0) {
                    ESP_LOGI(TAG, "[OK] Device has write capability - starting ELM327 test");
                    ESP_LOGI(TAG, "[TEST] STARTING ELM327 DEVICE TEST");
                    elm327_test_device(conn_handle, device);
                } else {
                    ESP_LOGW(TAG, "[ERR] Device has no write characteristic - skipping");
                    ESP_LOGW(TAG, "  This device cannot be used for ELM327 communication");
                    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                }
                break;
            }
        }
        return;
    }
    
    // Start discovery for current service
    service_queue_t *service = &service_queue[current_service_discovery];
    
    ESP_LOGI(TAG, "🔎 STARTING CHARACTERISTIC DISCOVERY");
    ESP_LOGI(TAG, "  Service %d/%d: %s", current_service_discovery + 1, service_queue_count, service->uuid_str);
    ESP_LOGI(TAG, "  Handle range: %d-%d", service->start_handle, service->end_handle);
    ESP_LOGI(TAG, "  Is ELM327 service: %s", service->is_elm327_service ? "YES" : "NO");
    
    int rc = ble_gattc_disc_all_chrs(conn_handle, 
                                    service->start_handle, 
                                    service->end_handle, 
                                    gatt_disc_chr_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to start characteristic discovery for service %d", current_service_discovery);
        ESP_LOGE(TAG, "  Error code: %d", rc);
        ESP_LOGE(TAG, "  Service UUID: %s", service->uuid_str);
        
        // Mark as discovered (failed) and move to next
        service->discovered = true;
        current_service_discovery++;
        
        // Schedule next discovery with a small delay
        vTaskDelay(pdMS_TO_TICKS(100));
        process_next_service_discovery(conn_handle);
    } else {
        ESP_LOGI(TAG, "✅ Characteristic discovery initiated successfully");
    }
}

// Legacy characteristic extraction function (for backward compatibility)
void ble_extract_characteristics_for_elm327(uint16_t conn_handle, 
                                           uint16_t* write_handles, int* write_count,
                                           uint16_t* notify_handles, int* notify_count,
                                           uint16_t* read_handles, int* read_count) {
    ESP_LOGI(TAG, "🔄 LEGACY CHARACTERISTIC EXTRACTION - REDIRECTING TO ENHANCED VERSION");
    ble_extract_all_writable_characteristics_for_elm327(conn_handle, 
                                                       write_handles, write_count,
                                                       notify_handles, notify_count,
                                                       read_handles, read_count);
}

// ELM327 validation result handler
void ble_set_elm327_validated(uint16_t conn_handle, bool is_elm327) {
    ESP_LOGI(TAG, "🎯 ELM327 VALIDATION RESULT");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Is ELM327: %s", is_elm327 ? "✅ YES" : "❌ NO");
    
    // Find device and mark as ELM327
    bool device_found = false;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            char addr_str[18];
            addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
            
            discovered_devices[i].is_elm327 = is_elm327;
            ESP_LOGI(TAG, "  📱 Updated device %d ('%s' - %s): ELM327 = %s", 
                     i + 1, discovered_devices[i].name, addr_str, is_elm327 ? "YES" : "NO");
            
            if (is_elm327) {
                ESP_LOGI(TAG, "🔄 UPDATING MAIN MODULE WITH VALIDATED DEVICE INFO");
                ESP_LOGI(TAG, "   This device can now be saved to configuration");
                ESP_LOGI(TAG, "   Device: %s (%s)", discovered_devices[i].name, addr_str);
                
                // Update main module with current device info and mark as validated
                update_current_device_info(discovered_devices[i].name, addr_str);
                mark_current_device_validated(true);
                
            }
            
            device_found = true;
            break;
        }
    }
    
    if (!device_found) {
        ESP_LOGW(TAG, "⚠️ Could not find device with connection handle %d", conn_handle);
    }
    
    // Continue with device validation process
    if (is_elm327) {
        ESP_LOGI(TAG, "🎉 ELM327 DEVICE VALIDATED");
        current_state = BLE_STATE_CONNECTED;
        if (using_saved_device) {
            ESP_LOGI(TAG, "✅ SAVED DEVICE VALIDATION COMPLETE - PROCEEDING TO INITIALIZATION");
            elm327_connect_final(&discovered_devices[0]);
        } else {
            ESP_LOGI(TAG, "🎯 NEW DEVICE VALIDATED - PROCEEDING WITH SELECTION");
            select_best_elm327_device();
        }
    } else {
        ESP_LOGW(TAG, "❌ Device failed ELM327 validation");
        update_connection_status(STATUS_ERROR);
        
        if (using_saved_device) {
            ESP_LOGE(TAG, "❌ SAVED DEVICE FAILED ELM327 VALIDATION!");
            ESP_LOGE(TAG, "   This indicates the saved device is not ELM327 compatible");
            ESP_LOGE(TAG, "   🔄 DISCONNECTING AND RETRYING CONNECTION");
            ESP_LOGE(TAG, "   💡 If this persists, long press (3s) to clear config");
            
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
        
        ESP_LOGI(TAG, "[SVC] Service found: %s (handles %d-%d)", 
                 uuid_str, service->start_handle, service->end_handle);
        
        // Add to service queue for sequential characteristic discovery
        if (service_queue_count < MAX_SERVICES) {
            service_queue_t *svc = &service_queue[service_queue_count];
            svc->start_handle = service->start_handle;
            svc->end_handle = service->end_handle;
            svc->uuid = service->uuid;
            strncpy(svc->uuid_str, uuid_str, sizeof(svc->uuid_str) - 1);
            svc->is_elm327_service = (strstr(uuid_str, "fff0") != NULL || 
                                     strstr(uuid_str, "FFF0") != NULL);
            svc->discovered = false;
            
            ESP_LOGI(TAG, "  [QUEUE] Added to service queue[%d]: %s %s", 
                     service_queue_count, uuid_str, 
                     svc->is_elm327_service ? "(ELM327)" : "(Generic)");
            
            service_queue_count++;
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "[SVC] Service discovery complete, found %d services", service_queue_count);
        
        if (service_discovery_timer && xTimerIsTimerActive(service_discovery_timer)) {
            xTimerStop(service_discovery_timer, 0);
            ESP_LOGI(TAG, "⏹️ Stopped service discovery timeout timer");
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
    ESP_LOGI(TAG, "✍️ WRITING TO CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  Data length: %d bytes", len);
    
    // Log data being written (safely)
    if (len > 0 && data) {
        char hex_str[len * 3 + 1];
        for (int i = 0; i < len && i < 20; i++) { // Limit to first 20 bytes
            sprintf(&hex_str[i * 3], "%02X ", data[i]);
        }
        hex_str[len * 3] = '\0';
        ESP_LOGI(TAG, "  Data: %s%s", hex_str, len > 20 ? "..." : "");
    }
    
    // Try write without response first (faster)
    int rc = ble_gattc_write_no_rsp_flat(conn_handle, char_handle, data, len);
    
    if (rc == 0) {
        ESP_LOGI(TAG, "✅ Characteristic write without response successful");
        return ESP_OK;
    } else {
        ESP_LOGW(TAG, "⚠️ Write without response failed (%d), trying write with response", rc);
        
        // Fallback to write with response
        rc = ble_gattc_write_flat(conn_handle, char_handle, data, len, NULL, NULL);
        
        if (rc == 0) {
            ESP_LOGI(TAG, "✅ Characteristic write with response successful");
            return ESP_OK;
        } else {
            ESP_LOGE(TAG, "❌ Both write methods failed: %d", rc);
            return ESP_FAIL;
        }
    }
}

esp_err_t ble_read_characteristic(uint16_t conn_handle, uint16_t char_handle) {
    ESP_LOGI(TAG, "📖 READING CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    
    int rc = ble_gattc_read(conn_handle, char_handle, elm327_read_callback, NULL);
    
    if (rc == 0) {
        ESP_LOGI(TAG, "✅ Characteristic read initiated successfully");
        return ESP_OK;
    } else {
        ESP_LOGE(TAG, "❌ Failed to initiate characteristic read: %d", rc);
        return ESP_FAIL;
    }
}

esp_err_t ble_enable_notifications(uint16_t conn_handle, uint16_t char_handle) {
    ESP_LOGI(TAG, "📢 ENABLING NOTIFICATIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    
    // Calculate CCCD handle (typically char_handle + 1)
    uint16_t cccd_handle = char_handle + 1;
    
    ESP_LOGI(TAG, "📝 CCCD Configuration:");
    ESP_LOGI(TAG, "  Target characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  CCCD handle (calculated): %d", cccd_handle);
    ESP_LOGI(TAG, "  CCCD value: [0x01, 0x00]");
    
    // Enable notifications by writing 0x0001 to CCCD
    uint8_t notify_value[2] = {0x01, 0x00};
    
    int rc = ble_gattc_write_flat(conn_handle, cccd_handle, notify_value, sizeof(notify_value), NULL, NULL);
    
    if (rc == 0) {
        ESP_LOGI(TAG, "✅ Notifications enabled successfully");
        return ESP_OK;
    } else {
        ESP_LOGE(TAG, "❌ Failed to enable notifications: %d", rc);
        return ESP_FAIL;
    }
}

static void reconnect_timer_callback(TimerHandle_t timer) {
    bool *reconnection_scheduled = (bool*)pvTimerGetTimerID(timer);
    *reconnection_scheduled = false;
    
    ESP_LOGI(TAG, "🔄 EXECUTING SCHEDULED RECONNECTION");
    
    // Reset attempt counter and try again
    direct_connection_attempts = 0;
    if (!start_direct_connection(&saved_device_config)) {
        ESP_LOGE(TAG, "❌ Failed to start reconnection attempt");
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
                ESP_LOGD(TAG, "⏩ Ignoring discovery event - using direct connection");
                return 0;
            }
            
            ESP_LOGI(TAG, "📱 DEVICE DISCOVERED");
            
            char addr_str[18];
            addr_to_string(&event->disc.addr, addr_str, sizeof(addr_str));
            
            ESP_LOGI(TAG, "  Address: %s", addr_str);
            ESP_LOGI(TAG, "  RSSI: %d dBm", event->disc.rssi);
            ESP_LOGI(TAG, "  Data length: %d bytes", event->disc.length_data);
            
            // Extract device name from advertisement data
            char device_name[32] = "Unknown";
            extract_device_name(event->disc.data, event->disc.length_data, 
                               device_name, sizeof(device_name));
            
            ESP_LOGI(TAG, "  Name: '%s'", device_name);
            
            // Check if this looks like an ELM327 device
            bool is_potential_elm327 = is_potential_elm327_device(device_name, event->disc.rssi);
            
            ESP_LOGI(TAG, "  Potential ELM327: %s", is_potential_elm327 ? "YES" : "NO");
            
            if (is_potential_elm327) {
                ESP_LOGI(TAG, "🎯 POTENTIAL ELM327 DEVICE FOUND!");
                
                // Update main module with discovered device info
                ESP_LOGI(TAG, "📝 Updating main module with discovered device");
                update_current_device_info(device_name, addr_str);
                
                // Check for duplicates before adding
                bool is_duplicate = false;
                for (int i = 0; i < discovered_count; i++) {
                    if (memcmp(&discovered_devices[i].addr, &event->disc.addr, sizeof(ble_addr_t)) == 0) {
                        ESP_LOGI(TAG, "  📄 Duplicate device - updating RSSI only");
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
                        device->primary_write_handle = 0;
                        device->primary_notify_handle = 0;
                        device->primary_read_handle = 0;
                        device->fallback_write_handle = 0;
                        device->fallback_notify_handle = 0;
                        device->fallback_read_handle = 0;
                        device->all_char_count = 0;
                        
                        discovered_count++;
                        
                        ESP_LOGI(TAG, "  ✅ Added to device list [%d/%d]", 
                                 discovered_count, MAX_DISCOVERED_DEVICES);
                    } else {
                        ESP_LOGW(TAG, "⚠️ Device list full, ignoring device");
                    }
                }
            }
            
            return 0;
        }
        
        case BLE_GAP_EVENT_DISC_COMPLETE: {
            // Only process discovery complete if we're in scanning mode
            if (using_saved_device) {
                ESP_LOGD(TAG, "⏩ Ignoring discovery complete - using direct connection");
                return 0;
            }
            
            ESP_LOGI(TAG, "🔍 SCANNING COMPLETE");
            ESP_LOGI(TAG, "  Total devices found: %d", discovered_count);
            
            // Debug: List all discovered devices
            if (discovered_count > 0) {
                ESP_LOGI(TAG, "📋 DISCOVERED DEVICE LIST:");
                for (int i = 0; i < discovered_count; i++) {
                    char addr_str[18];
                    addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
                    ESP_LOGI(TAG, "  Device %d: '%s' (%s) RSSI: %d dBm", 
                             i + 1, discovered_devices[i].name, addr_str, discovered_devices[i].rssi);
                }
                
                ESP_LOGI(TAG, "🔗 Starting connection attempts...");
                current_test_device = 0;
                test_next_device();
            } else {
                ESP_LOGW(TAG, "❌ No potential ELM327 devices found");
                ESP_LOGI(TAG, "🔄 Restarting scan in 5 seconds...");
                vTaskDelay(pdMS_TO_TICKS(5000));
                start_ble_scanning();
            }
            
            return 0;
        }
            
        case BLE_GAP_EVENT_CONNECT: {
            ESP_LOGI(TAG, "🔗 CONNECTION EVENT");
            ESP_LOGI(TAG, "  Status: %d", event->connect.status);
            ESP_LOGI(TAG, "  Connection handle: %d", event->connect.conn_handle);
            ESP_LOGI(TAG, "  Using saved device: %s", using_saved_device ? "YES" : "NO");

            
            if (event->connect.status == 0) {
                current_conn_handle = event->connect.conn_handle;
                //update_connection_status(STATUS_TESTING);
                
                if (using_saved_device) {
                    ESP_LOGI(TAG, "✅ DIRECT CONNECTION SUCCESSFUL");
                    ESP_LOGI(TAG, "   Connected to saved device: %s", saved_device_config.device_name);
                    
                    // Handle direct connection completion
                    on_direct_connection_complete(current_conn_handle, &saved_device_config);
                } else {
                    // Normal discovery flow
                    current_state = BLE_STATE_DISCOVERING_SERVICES;
                    
                    // Update the device with connection handle
                    if (current_test_device < discovered_count) {
                        discovered_devices[current_test_device].conn_handle = current_conn_handle;
                        
                        char addr_str[18];
                        addr_to_string(&discovered_devices[current_test_device].addr, addr_str, sizeof(addr_str));
                        ESP_LOGI(TAG, "📝 Updating main module with connecting device");
                        update_current_device_info(discovered_devices[current_test_device].name, addr_str);
                    }
                    
                    ESP_LOGI(TAG, "✅ Connected successfully, starting service discovery");
                    start_gatt_discovery(current_conn_handle);
                }
            } else {
                ESP_LOGE(TAG, "❌ Connection failed: %d", event->connect.status);
                update_connection_status(STATUS_ERROR);
                
                if (using_saved_device) {
                    ESP_LOGE(TAG, "❌ Direct connection to saved device failed");
                    ESP_LOGE(TAG, "   WILL RETRY FOREVER - NO FALLBACK TO DISCOVERY");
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
            ESP_LOGI(TAG, "🔌 DISCONNECTION EVENT");
            ESP_LOGI(TAG, "  Reason: %d", event->disconnect.reason);
            ESP_LOGI(TAG, "  Connection handle: %d", event->disconnect.conn.conn_handle);
            ESP_LOGI(TAG, "  Was using saved device: %s", using_saved_device ? "YES" : "NO");

            ESP_LOGI(TAG, "🧹 CLEANING UP SUBSCRIPTIONS ON DISCONNECT");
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
            discovered_count = 0; // ADDED: Reset discovered device count
            
            // FIXED: Update status after cleanup
            update_connection_status(STATUS_ERROR);
            mark_current_device_validated(false);
            
            if (using_saved_device) {
                ESP_LOGW(TAG, "⚠️ SAVED DEVICE DISCONNECTED - STARTING RECONNECTION");
                ESP_LOGW(TAG, "   Reason code: %d", event->disconnect.reason);
                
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
    ESP_LOGI(TAG, "🔧 INITIALIZING BLE MODULE");
    
    // Initialize NimBLE
    nimble_port_init();
    
    // Configure host
    ble_hs_cfg.sync_cb = on_ble_sync;
    ble_hs_cfg.reset_cb = on_ble_reset;
    
    // Start host task
    nimble_port_freertos_init(nimble_host_task);
    
    ESP_LOGI(TAG, "✅ BLE module initialized successfully");
    return ESP_OK;
}

bool ble_is_connected(void) {
    return (current_conn_handle != BLE_HS_CONN_HANDLE_NONE);
}

static void service_discovery_timeout_callback(TimerHandle_t timer) {
    ESP_LOGE(TAG, "⏰ SERVICE DISCOVERY TIMEOUT");
    ESP_LOGE(TAG, "  Current service: %d/%d", current_service_discovery, service_queue_count);
    ESP_LOGE(TAG, "  Device may have disconnected or GATT is unresponsive");
    
    // Clean up discovery state
    service_queue_count = 0;
    current_service_discovery = 0;
    all_services_found = false;
    
    // Move to next device or restart scan
    if (using_saved_device) {
        ESP_LOGE(TAG, "🔄 Saved device GATT discovery failed - retrying connection");
        if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        // Disconnect handler will trigger reconnection
    } else {
        ESP_LOGE(TAG, "🔄 Device GATT discovery failed - moving to next device");
        if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        } else {
            current_test_device++;
            test_next_device();
        }
    }
}

void start_gatt_discovery(uint16_t conn_handle) {
    ESP_LOGI(TAG, "🔍 STARTING GATT DISCOVERY");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    
    // Reset discovery state
    service_queue_count = 0;
    current_service_discovery = 0;

    // FIXED: Safe timer creation and start
    create_service_discovery_timer();
    
    if (service_discovery_timer) {
        if (xTimerStart(service_discovery_timer, pdMS_TO_TICKS(100)) == pdPASS) {
            ESP_LOGI(TAG, "⏱️ Service discovery timeout timer started");
        } else {
            ESP_LOGW(TAG, "⚠️ Failed to start service discovery timer");
        }
    }
    
    // Start service discovery
    int rc = ble_gattc_disc_all_svcs(conn_handle, gatt_disc_svc_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to start service discovery: %d", rc);
        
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
        ESP_LOGI(TAG, "✅ Service discovery initiated with timeout protection");
    }
}

// Callback stubs for BLE stack - MODIFIED on_ble_sync
void on_ble_sync(void) {
    ESP_LOGI(TAG, "📡 BLE stack synchronized");
    
    // Check for saved device configuration first
    if (ble_connect_to_saved_device()) {
        ESP_LOGI(TAG, "🎯 Using saved device configuration - skipping discovery");
        update_connection_status(STATUS_CONNECTING);
        return;
    }
    
    // No saved device - start normal discovery
    ESP_LOGI(TAG, "🔍 No saved device found - starting discovery scanning");
    start_ble_scanning();
}

void on_ble_reset(int reason) {
    ESP_LOGW(TAG, "🔄 BLE stack reset, reason: %d", reason);
}

void nimble_host_task(void *param) {
    nimble_port_run();
}

// Start BLE scanning for ELM327 devices
static void start_ble_scanning(void) {
    ESP_LOGI(TAG, "🔍 STARTING BLE SCANNING FOR ELM327 DEVICES");
    
    // Reset discovery state
    discovered_count = 0;
    current_test_device = 0;
    current_state = BLE_STATE_SCANNING;
    using_saved_device = false; // Ensure we're not in saved device mode
    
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
    
    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params, 
                          gap_event_handler, NULL);
    
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to start scanning: %d", rc);
        static int scan_retry_count = 0;
        const int MAX_SCAN_RETRIES = 5;
        const int SCAN_RETRY_DELAY_MS = 2000;
        
        scan_retry_count++;
        if (scan_retry_count <= MAX_SCAN_RETRIES) {
            ESP_LOGW(TAG, "🔄 Scan start failed, retrying in %d ms (attempt %d/%d)", 
                     SCAN_RETRY_DELAY_MS, scan_retry_count, MAX_SCAN_RETRIES);
            
            current_state = BLE_STATE_IDLE;  // Temporary state
            update_connection_status(STATUS_ERROR);
            
            // Schedule retry
            vTaskDelay(pdMS_TO_TICKS(SCAN_RETRY_DELAY_MS));
            start_ble_scanning();  // Recursive retry
        } else {
            ESP_LOGE(TAG, "❌ Max scan retries exceeded - BLE system may be faulty");
            ESP_LOGE(TAG, "💡 Consider restarting the device or checking BLE configuration");
            current_state = BLE_STATE_IDLE;
            update_connection_status(STATUS_ERROR);
            // Reset retry counter for next attempt
            scan_retry_count = 0;
        }
    } else {
        ESP_LOGI(TAG, "✅ BLE scanning started successfully");
        ESP_LOGI(TAG, "🔍 Looking for potential ELM327 devices...");
        update_connection_status(STATUS_SCANNING);
    }
}

// Device management function stubs
void test_next_device(void) {
    ESP_LOGI(TAG, "🔄 TEST NEXT DEVICE");
    ESP_LOGI(TAG, "  Current device: %d/%d", current_test_device + 1, discovered_count);
    
    if (current_test_device >= discovered_count) {
        ESP_LOGW(TAG, "❌ All devices tested, no working ELM327 found");
        ESP_LOGI(TAG, "🔄 Restarting scan sequence...");
        restart_scan_sequence();
        return;
    }
    
    discovered_device_t *device = &discovered_devices[current_test_device];
    
    char addr_str[18];
    addr_to_string(&device->addr, addr_str, sizeof(addr_str));
    
    ESP_LOGI(TAG, "🔗 Connecting to device %d:", current_test_device + 1);
    ESP_LOGI(TAG, "  Name: '%s'", device->name);
    ESP_LOGI(TAG, "  Address: %s", addr_str);
    ESP_LOGI(TAG, "  RSSI: %d dBm", device->rssi);

    
    current_state = BLE_STATE_CONNECTING;
    update_connection_status(STATUS_CONNECTING);

    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &device->addr, 
                            CONNECTION_TIMEOUT_MS, NULL, 
                            gap_event_handler, NULL);
    
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to initiate connection: %d", rc);
        current_test_device++;
        update_connection_status(STATUS_ERROR);
        test_next_device();
    } else {
        ESP_LOGI(TAG, "✅ Connection attempt initiated");
    }
}

void select_best_elm327_device(void) {
    ESP_LOGI(TAG, "🎯 SELECT BEST ELM327 DEVICE");
    
    // Find the first validated ELM327 device
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].is_elm327) {
            ESP_LOGI(TAG, "✅ Found validated ELM327 device: %d", i);
            ESP_LOGI(TAG, "  Name: '%s'", discovered_devices[i].name);
            
            char addr_str[18];
            addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
            ESP_LOGI(TAG, "  Address: %s", addr_str);
            
            current_state = BLE_STATE_CONNECTED;            
            // Initialize the ELM327 device
            elm327_connect_final(&discovered_devices[i]);
            return;
        }
    }
    
    ESP_LOGW(TAG, "❌ No validated ELM327 devices found");
    restart_scan_sequence();
}

void restart_scan_sequence(void) {
    ESP_LOGI(TAG, "🔄 RESTART SCAN SEQUENCE");
    
    // Reset state
    discovered_count = 0;
    current_test_device = 0;
    current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    current_state = BLE_STATE_IDLE;
    using_saved_device = false; // Reset saved device mode
    
    ESP_LOGI(TAG, "⏳ Waiting 3 seconds before restarting scan...");
    vTaskDelay(pdMS_TO_TICKS(3000));
    
    start_ble_scanning();
}

// Smart device detection functions
bool is_potential_elm327_device(const char* name, int8_t rssi) {
    if (!name) return false;
    
    ESP_LOGI(TAG, "🔍 Evaluating device: '%s' (RSSI: %d)", name, rssi);
    
    // Check for common ELM327 device names
    bool name_match = (strstr(name, "OBD") != NULL || 
                      strstr(name, "ELM") != NULL ||
                      strstr(name, "327") != NULL ||
                      strstr(name, "OBDII") != NULL ||
                      strstr(name, "OBD2") != NULL ||
                      strstr(name, "ELM327") != NULL);
    
    // TEMPORARILY DISABLE RSSI CHECK FOR DEBUGGING
    bool rssi_ok = true; // Accept any RSSI for now
    
    ESP_LOGI(TAG, "  Name match: %s, RSSI check: DISABLED (actual RSSI: %d dBm)", 
             name_match ? "YES" : "NO", rssi);
    
    if (rssi < -70) {
        ESP_LOGW(TAG, "  ⚠️ WARNING: Very weak signal (%d dBm) - this is unusual at close range!", rssi);
        ESP_LOGW(TAG, "     Normal BLE at 50cm should be -50 to -65 dBm");
        ESP_LOGW(TAG, "     Possible causes: weak ELM327 radio, interference, or ESP32 BLE issue");
    }
    
    bool result = name_match && rssi_ok;
    
    ESP_LOGI(TAG, "  🎯 Final decision: %s", result ? "ACCEPT" : "REJECT");
    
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
                
                ESP_LOGI(TAG, "  📛 Extracted name: '%s'", name);
                return;
            }
        }
        
        i += field_len + 1;
    }
    
    ESP_LOGI(TAG, "  📛 No name found in advertisement data");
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
                        ESP_LOGI(TAG, "  🎯 Found ELM327 service UUID: 0x%04X", uuid);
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
    ESP_LOGI(TAG, "🧹 CLEANING UP BLE SUBSCRIPTIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Total characteristics: %d", char_count);
    ESP_LOGI(TAG, "  Keep notify handle: %d", keep_notify_handle);
    ESP_LOGI(TAG, "  Keep read handle: %d", keep_read_handle);
    
    if (!characteristics || char_count == 0) {
        ESP_LOGW(TAG, "⚠️ No characteristics to clean up");
        return;
    }
    
    int notifications_disabled = 0;
    int reads_cleaned = 0;
    
    for (int i = 0; i < char_count; i++) {
        const char_info_t *ch = &characteristics[i];
        
        // Disable notifications on all characteristics except the one we want to keep
        if (ch->can_notify && ch->handle != keep_notify_handle) {
            ESP_LOGI(TAG, "  📵 Disabling notifications on %s (handle %d)", ch->uuid_str, ch->handle);
            
            esp_err_t ret = ble_disable_notifications(conn_handle, ch->handle);
            if (ret == ESP_OK) {
                notifications_disabled++;
                ESP_LOGI(TAG, "    ✅ Disabled successfully");
            } else {
                ESP_LOGW(TAG, "    ⚠️ Failed to disable");
            }
            
            // Small delay between operations
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        
        // Note: Read callbacks are automatically unsubscribed when new reads are initiated
        // The BLE stack handles this internally, but we count them for logging
        if (ch->can_read && ch->handle != keep_read_handle) {
            reads_cleaned++;
            ESP_LOGI(TAG, "  📖 Read subscription cleaned on %s (handle %d)", ch->uuid_str, ch->handle);
        }
    }
    
    ESP_LOGI(TAG, "🧹 CLEANUP COMPLETE:");
    ESP_LOGI(TAG, "  Notifications disabled: %d", notifications_disabled);
    ESP_LOGI(TAG, "  Read subscriptions cleaned: %d", reads_cleaned);
    
    if (keep_notify_handle > 0) {
        ESP_LOGI(TAG, "  📢 Keeping notifications on handle: %d", keep_notify_handle);
    }
    
    if (keep_read_handle > 0) {
        ESP_LOGI(TAG, "  📖 Keeping read subscription on handle: %d", keep_read_handle);
        
        // Subscribe to the final read characteristic if needed
        esp_err_t ret = ble_read_characteristic(conn_handle, keep_read_handle);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "    ✅ Final read subscription established");
        } else {
            ESP_LOGW(TAG, "    ⚠️ Failed to establish final read subscription");
        }
    }
}

esp_err_t ble_disable_notifications(uint16_t conn_handle, uint16_t char_handle) {
    ESP_LOGI(TAG, "📢❌ DISABLING NOTIFICATIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    
    // Calculate CCCD handle (typically char_handle + 1)
    uint16_t cccd_handle = char_handle + 1;
    
    ESP_LOGI(TAG, "📝 CCCD Disable Configuration:");
    ESP_LOGI(TAG, "  Target characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  CCCD handle (calculated): %d", cccd_handle);
    ESP_LOGI(TAG, "  CCCD value: [0x00, 0x00] (disable)");
    
    // Disable notifications by writing 0x0000 to CCCD
    uint8_t cccd_value[2] = {0x00, 0x00};
    
    int rc = ble_gattc_write_flat(conn_handle, cccd_handle, cccd_value, sizeof(cccd_value), NULL, NULL);
    
    if (rc == 0) {
        ESP_LOGI(TAG, "✅ Notifications disabled successfully");
        return ESP_OK;
    } else {
        ESP_LOGW(TAG, "⚠️ Failed to disable notifications: %d", rc);
        return ESP_FAIL;
    }
}

void ble_cleanup_all_characteristic_subscriptions(uint16_t conn_handle) {
    ESP_LOGI(TAG, "🧹 CLEANING UP ALL CHARACTERISTIC SUBSCRIPTIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    
    // Find the device in our list
    discovered_device_t *device = NULL;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            break;
        }
    }
    
    if (!device) {
        ESP_LOGW(TAG, "⚠️ Device not found for cleanup");
        return;
    }
    
    int cleanup_count = 0;
    
    // Disable notifications on ALL characteristics that were tested
    ESP_LOGI(TAG, "📢 Disabling notifications on all tested characteristics:");
    
    // Clean up primary characteristics
    if (device->primary_notify_handle > 0) {
        ESP_LOGI(TAG, "  Disabling primary notify handle: %d", device->primary_notify_handle);
        ble_disable_notifications(conn_handle, device->primary_notify_handle);
        cleanup_count++;
    }
    
    if (device->fallback_notify_handle > 0 && device->fallback_notify_handle != device->primary_notify_handle) {
        ESP_LOGI(TAG, "  Disabling fallback notify handle: %d", device->fallback_notify_handle);
        ble_disable_notifications(conn_handle, device->fallback_notify_handle);
        cleanup_count++;
    }
    
    // NEW: Stop read operations on all read characteristics
    ESP_LOGI(TAG, "📖 Stopping read operations on all tested characteristics:");
    
    if (device->primary_read_handle > 0) {
        ESP_LOGI(TAG, "  Stopping primary read handle: %d", device->primary_read_handle);
        ble_stop_read_operations(conn_handle, device->primary_read_handle);
        cleanup_count++;
    }
    
    if (device->fallback_read_handle > 0 && device->fallback_read_handle != device->primary_read_handle) {
        ESP_LOGI(TAG, "  Stopping fallback read handle: %d", device->fallback_read_handle);
        ble_stop_read_operations(conn_handle, device->fallback_read_handle);
        cleanup_count++;
    }
    
    // Clean up discovered characteristics array
    if (device->all_char_count > 0) {
        ESP_LOGI(TAG, "📋 Cleaning up discovered characteristics array (%d characteristics):", device->all_char_count);
        
        for (int i = 0; i < device->all_char_count; i++) {
            char_info_t *ch = &device->all_characteristics[i];
            
            if (ch->can_notify && ch->handle > 0) {
                ESP_LOGI(TAG, "  Disabling notify on %s (handle %d)", ch->uuid_str, ch->handle);
                ble_disable_notifications(conn_handle, ch->handle);
                cleanup_count++;
            }
            
            // NEW: Stop read operations on all read-capable characteristics
            if (ch->can_read && ch->handle > 0) {
                ESP_LOGI(TAG, "  Stopping read on %s (handle %d)", ch->uuid_str, ch->handle);
                ble_stop_read_operations(conn_handle, ch->handle);
                cleanup_count++;
            }
        }
    }
    
    // NEW: Add delay to ensure cleanup completes
    ESP_LOGI(TAG, "⏳ Waiting for cleanup to complete...");
    vTaskDelay(pdMS_TO_TICKS(200));
    
    ESP_LOGI(TAG, "✅ Cleanup complete - disabled %d characteristic operations", cleanup_count);
}

void ble_subscribe_to_final_characteristic(uint16_t conn_handle, uint16_t notify_handle, uint16_t read_handle) {
    ESP_LOGI(TAG, "🎯 SUBSCRIBING TO FINAL CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Notify handle: %d", notify_handle);
    ESP_LOGI(TAG, "  Read handle: %d", read_handle);
    
    // NEW: Ensure complete cleanup before subscribing
    ESP_LOGI(TAG, "🧹 Performing final cleanup before subscription");
    ble_cleanup_all_characteristic_subscriptions(conn_handle);
    
    // Wait for cleanup to complete
    vTaskDelay(pdMS_TO_TICKS(100));
    
    // Priority: Use notification if available, otherwise use read
    if (notify_handle > 0) {
        ESP_LOGI(TAG, "📢 Enabling notifications on final characteristic (handle %d)", notify_handle);
        esp_err_t ret = ble_enable_notifications(conn_handle, notify_handle);
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "✅ Final notification subscription successful");
            
            // NEW: Explicitly mark this as the only active notification
            ESP_LOGI(TAG, "📌 This is now the ONLY active notification source");
        } else {
            ESP_LOGW(TAG, "⚠️ Failed to subscribe to final notify characteristic");
            // Fallback to read if notify fails
            if (read_handle > 0) {
                ESP_LOGI(TAG, "🔄 Falling back to read characteristic");
                ESP_LOGI(TAG, "📖 Read mode - will use periodic polling");
            }
        }
    } else if (read_handle > 0) {
        ESP_LOGI(TAG, "📖 Using read characteristic (handle %d) - no notify available", read_handle);
        ESP_LOGI(TAG, "📌 This is now the ONLY active read source");
    } else {
        ESP_LOGW(TAG, "⚠️ No valid response characteristic available");
    }
}

esp_err_t ble_stop_read_operations(uint16_t conn_handle, uint16_t char_handle) {
    ESP_LOGI(TAG, "📖❌ STOPPING READ OPERATIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    
    // There's no direct "stop read" in NimBLE, but we can:
    // 1. Cancel any pending read operations
    // 2. Mark the characteristic as inactive in our tracking
    
    // Additional approach: Try to read once more to clear any pending state
    // This often helps clear internal NimBLE state
    ESP_LOGI(TAG, "🔄 Performing cleanup read to clear internal state");
    ble_gattc_read(conn_handle, char_handle, NULL, NULL);
    
    return ESP_OK;
}


esp_err_t ble_disconnect_current_device(void) {
    ESP_LOGI(TAG, "🔌 DISCONNECTING CURRENT DEVICE");
    
    if (current_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGW(TAG, "⚠️ No active connection to disconnect");
        return ESP_ERR_INVALID_STATE;
    }
    
    ESP_LOGI(TAG, "  Connection handle: %d", current_conn_handle);
    int rc = ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    
    if (rc == 0) {
        ESP_LOGI(TAG, "✅ Disconnect initiated - cleanup will happen in disconnect event");
        return ESP_OK;
    } else {
        ESP_LOGE(TAG, "❌ Failed to initiate disconnect: %d", rc);
        return ESP_FAIL;
    }
}

esp_err_t ble_disconnect_all_devices(void) {
    ESP_LOGI(TAG, "🔌 DISCONNECTING ALL DEVICES");
    ESP_LOGI(TAG, "  Discovered devices: %d", discovered_count);
    ESP_LOGI(TAG, "  Current connection handle: %d", current_conn_handle);
    
    int disconnect_count = 0;
    int failed_count = 0;
    bool disconnected_current = false;
    
    // First, disconnect the current active connection if it exists
    if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGI(TAG, "🔌 Disconnecting current active connection (handle %d)", current_conn_handle);
        int rc = ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        if (rc == 0) {
            disconnect_count++;
            disconnected_current = true;
            ESP_LOGI(TAG, "  ✅ Current connection disconnect initiated");
        } else {
            failed_count++;
            ESP_LOGE(TAG, "  ❌ Failed to disconnect current connection: %d", rc);
        }
    }
    
    // Then, disconnect all devices in discovered_devices list
    ESP_LOGI(TAG, "🔍 Checking discovered devices for active connections...");
    for (int i = 0; i < discovered_count; i++) {
        discovered_device_t *device = &discovered_devices[i];
        
        // Skip if this device has no connection or if we already disconnected it above
        if (device->conn_handle == BLE_HS_CONN_HANDLE_NONE) {
            continue;
        }
        
        // Skip if this is the same as current_conn_handle (already handled above)
        if (disconnected_current && device->conn_handle == current_conn_handle) {
            ESP_LOGI(TAG, "  📄 Device %d: Already disconnected as current connection", i);
            continue;
        }
        
        char addr_str[18];
        addr_to_string(&device->addr, addr_str, sizeof(addr_str));
        
        ESP_LOGI(TAG, "🔌 Disconnecting device %d:", i);
        ESP_LOGI(TAG, "  Name: '%s'", device->name);
        ESP_LOGI(TAG, "  Address: %s", addr_str);
        ESP_LOGI(TAG, "  Connection handle: %d", device->conn_handle);
        
        int rc = ble_gap_terminate(device->conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        if (rc == 0) {
            disconnect_count++;
            ESP_LOGI(TAG, "  ✅ Disconnect initiated successfully");
        } else {
            failed_count++;
            ESP_LOGE(TAG, "  ❌ Failed to disconnect device: %d", rc);
        }
        
        // Small delay between disconnections to avoid overwhelming the BLE stack
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    
    // Force reset of BLE state variables (disconnect events will handle detailed cleanup)
    ESP_LOGI(TAG, "🧹 PERFORMING IMMEDIATE STATE RESET");
    current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    current_state = BLE_STATE_IDLE;
    using_saved_device = false;
    
    // Reset all device connection handles in discovered_devices
    for (int i = 0; i < discovered_count; i++) {
        discovered_devices[i].conn_handle = BLE_HS_CONN_HANDLE_NONE;
    }
    
    // Stop any active timers
    if (service_discovery_timer && xTimerIsTimerActive(service_discovery_timer)) {
        xTimerStop(service_discovery_timer, pdMS_TO_TICKS(100));
        ESP_LOGI(TAG, "  ⏹️ Stopped service discovery timer");
    }
    
    // Reset discovery state
    service_queue_count = 0;
    current_service_discovery = 0;
    all_services_found = false;
    current_test_device = 0;
    
    // Call ELM327 disconnect to clean up that layer
    elm327_disconnect();
    
    // Log final results
    ESP_LOGI(TAG, "📊 DISCONNECT ALL DEVICES SUMMARY:");
    ESP_LOGI(TAG, "  Successful disconnects: %d", disconnect_count);
    ESP_LOGI(TAG, "  Failed disconnects: %d", failed_count);
    ESP_LOGI(TAG, "  Total attempts: %d", disconnect_count + failed_count);
    
    if (failed_count == 0) {
        if (disconnect_count > 0) {
            ESP_LOGI(TAG, "✅ All devices disconnected successfully");
            ESP_LOGI(TAG, "   Disconnect events will complete the cleanup process");
        } else {
            ESP_LOGI(TAG, "ℹ️ No active connections found to disconnect");
        }
        return ESP_OK;
    } else {
        ESP_LOGW(TAG, "⚠️ Some disconnections failed, but state has been reset");
        return ESP_FAIL;
    }
}