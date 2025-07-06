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

#define TAG "BLE"
#define MAX_DISCOVERED_DEVICES 10
#define MAX_SERVICES 20
#define MAX_DISCOVERED_CHARACTERISTICS 20
#define SCAN_DURATION_MS 10000
#define CONNECTION_TIMEOUT_MS 5000
#define MAX_CONNECTION_RETRIES 2

// BLE connection states
typedef enum {
    BLE_STATE_SCANNING,
    BLE_STATE_CONNECTING,
    BLE_STATE_DISCOVERING_SERVICES,
    BLE_STATE_TESTING_ELM327,
    BLE_STATE_CONNECTED,
    BLE_STATE_IDLE
} ble_state_t;

// Service queue for sequential discovery
typedef struct {
    uint16_t start_handle;
    uint16_t end_handle;
    ble_uuid_any_t uuid;
    char uuid_str[64];
    bool is_elm327_service;
    bool discovered;
} service_queue_t;

// Enhanced device structure to store ALL characteristics with properties
typedef struct {
    uint16_t conn_handle;
    ble_addr_t addr;
    char name[32];
    int8_t rssi;
    bool is_elm327;
    
    // Primary characteristics (highest priority)
    uint16_t primary_write_handle;
    uint16_t primary_notify_handle;
    uint16_t primary_read_handle;
    
    // Fallback characteristics (lower priority)
    uint16_t fallback_write_handle;
    uint16_t fallback_notify_handle;
    uint16_t fallback_read_handle;
    
    // Enhanced: Store all discovered characteristics with properties
    struct {
        uint16_t handle;
        uint8_t properties; // BLE_GATT_CHR_PROP_* flags
        char uuid_str[40];
        bool is_primary;    // true if this is a primary ELM327 characteristic
    } all_characteristics[MAX_DISCOVERED_CHARACTERISTICS];
    int all_char_count;
    
    // Legacy compatibility
    uint16_t write_char_handle;
    uint16_t notify_char_handle;
    uint16_t read_char_handle;
    bool has_elm327_service;
    uint8_t service_count;
} discovered_device_t;

// Static state variables
static ble_state_t current_state = BLE_STATE_IDLE;
static uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static discovered_device_t discovered_devices[MAX_DISCOVERED_DEVICES];
static int discovered_count = 0;
static int current_test_device = 0;
static QueueHandle_t response_queue = NULL;
static int connection_retry_count = 0;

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
    // This is the key enhancement - handle 10 might be write+notify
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
        if (chr->properties & BLE_GATT_CHR_PROP_READ) ESP_LOGI(TAG, "    [READ] READ");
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
                ESP_LOGI(TAG, "  [READ] Read: %d %s", final_read,
                         (final_read == device->primary_read_handle) ? "(PRIMARY)" : 
                         (final_read == device->fallback_read_handle) ? "(FALLBACK)" : "(NONE)");
                
                // Update device with final selections (maintain legacy interface)
                device->write_char_handle = final_write;
                device->notify_char_handle = final_notify;
                device->read_char_handle = final_read;
                
                if (final_write > 0) {
                    ESP_LOGI(TAG, "[OK] Device has write capability - starting ELM327 test");
                    ESP_LOGI(TAG, "[TEST] STARTING ELM327 DEVICE TEST");
                    ble_debug_testing_device(current_test_device, discovered_count, addr_str);
                    elm327_test_device(conn_handle, device);
                } else {
                    ESP_LOGW(TAG, "[ERR] Device has no write characteristic - skipping");
                    ESP_LOGW(TAG, "  This device cannot be used for ELM327 communication");
                    ble_debug_error("No write capability");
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
            device_found = true;
            break;
        }
    }
    
    if (!device_found) {
        ESP_LOGW(TAG, "⚠️ Could not find device with connection handle %d", conn_handle);
    }
    
    // Continue with device validation process
    if (is_elm327) {
        ESP_LOGI(TAG, "🎉 ELM327 DEVICE VALIDATED - proceeding with final connection");
        current_state = BLE_STATE_CONNECTED;
        select_best_elm327_device();
    } else {
        ESP_LOGW(TAG, "❌ Device failed ELM327 validation - trying next device");
        // Disconnect and try next device
        if (current_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
            ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        } else {
            // Move to next device immediately
            current_test_device++;
            test_next_device();
        }
    }
}

// Service discovery callback (implementation continues with existing logic...)
int gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                     const struct ble_gatt_svc *service, void *arg) {
    // Existing service discovery implementation...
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
        
        // Start sequential characteristic discovery
        current_service_discovery = 0;
        process_next_service_discovery(conn_handle);
    }
    
    return 0;
}

// GATT operations
esp_err_t ble_write_characteristic(uint16_t conn_handle, uint16_t char_handle, 
                                  const uint8_t *data, uint16_t len) {
    ESP_LOGI(TAG, "✍️ WRITING CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  Data length: %d bytes", len);
    
    // Log data being written
    ESP_LOGI(TAG, "  Data to write:");
    for (int i = 0; i < len; i += 16) {
        char hex_str[64] = {0};
        int pos = sprintf(hex_str, "    %04x:", i);
        
        for (int j = 0; j < 16 && (i + j) < len; j++) {
            pos += sprintf(hex_str + pos, " %02x", data[i + j]);
        }
        
        ESP_LOGI(TAG, "%s", hex_str);
    }
    
    // Try write without response first (most common for ELM327)
    int rc = ble_gattc_write_no_rsp_flat(conn_handle, char_handle, data, len);
    
    if (rc == 0) {
        ESP_LOGI(TAG, "✅ Characteristic write successful");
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
    uint8_t notify_enable[2] = {0x01, 0x00};
    
    ESP_LOGI(TAG, "🔧 Attempting CCCD write with response...");
    int rc = ble_gattc_write_flat(conn_handle, cccd_handle, notify_enable, 2, NULL, NULL);
    
    if (rc == 0) {
        ESP_LOGI(TAG, "✅ CCCD written successfully with write-with-response");
        ESP_LOGI(TAG, "⏳ Waiting 200ms for device to process CCCD...");
        vTaskDelay(pdMS_TO_TICKS(200));
        return ESP_OK;
    } else {
        ESP_LOGW(TAG, "⚠️ CCCD write with response failed (%d), trying no-response", rc);
        
        // Try without response as fallback
        rc = ble_gattc_write_no_rsp_flat(conn_handle, cccd_handle, notify_enable, 2);
        
        if (rc == 0) {
            ESP_LOGI(TAG, "✅ CCCD written successfully with write-no-response");
            vTaskDelay(pdMS_TO_TICKS(200));
            return ESP_OK;
        } else {
            ESP_LOGE(TAG, "❌ Both CCCD write methods failed: %d", rc);
            return ESP_FAIL;
        }
    }
}

// GAP event handler and other BLE stack functions (keep existing implementations...)
int gap_event_handler(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_DISC: {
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
            
            if (!is_potential_elm327) {
                ESP_LOGI(TAG, "  ❌ Device '%s' rejected due to:", device_name);
                bool name_match = (strstr(device_name, "OBD") != NULL || 
                                  strstr(device_name, "ELM") != NULL ||
                                  strstr(device_name, "327") != NULL ||
                                  strstr(device_name, "OBDII") != NULL ||
                                  strstr(device_name, "OBD2") != NULL ||
                                  strstr(device_name, "ELM327") != NULL);
                bool rssi_ok = (event->disc.rssi >= -100);
                
                if (!name_match) {
                    ESP_LOGI(TAG, "    - Name doesn't match ELM327 patterns");
                }
                if (!rssi_ok) {
                    ESP_LOGI(TAG, "    - RSSI too weak: %d dBm (threshold: -100 dBm)", event->disc.rssi);
                }
            }
            
            if (is_potential_elm327) {
                ESP_LOGI(TAG, "🎯 POTENTIAL ELM327 DEVICE FOUND!");
                
                // Check for duplicates before adding
                bool is_duplicate = false;
                for (int i = 0; i < discovered_count; i++) {
                    if (memcmp(&discovered_devices[i].addr, &event->disc.addr, sizeof(ble_addr_t)) == 0) {
                        ESP_LOGI(TAG, "  📄 Duplicate device - updating RSSI only");
                        discovered_devices[i].rssi = event->disc.rssi; // Update with latest RSSI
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
                        device->is_elm327 = false; // Will be validated later
                        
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
                        
                        ble_debug_device_found(device_name);
                    } else {
                        ESP_LOGW(TAG, "⚠️ Device list full, ignoring device");
                    }
                } else {
                    ESP_LOGI(TAG, "  📋 Device already in list, skipping add");
                }
            } else {
                ESP_LOGI(TAG, "  ❌ Device rejected (name/RSSI criteria not met)");
            }
            
            return 0;
        }
        
        case BLE_GAP_EVENT_DISC_COMPLETE: {
            ESP_LOGI(TAG, "🔍 SCANNING COMPLETE");
            ESP_LOGI(TAG, "  Total devices found: %d", discovered_count);
            ESP_LOGI(TAG, "  Potential ELM327 devices: %d", discovered_count);
            
            // Debug: List all discovered devices
            if (discovered_count > 0) {
                ESP_LOGI(TAG, "📋 DISCOVERED DEVICE LIST:");
                for (int i = 0; i < discovered_count; i++) {
                    char addr_str[18];
                    addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
                    ESP_LOGI(TAG, "  Device %d: '%s' (%s) RSSI: %d dBm", 
                             i + 1, discovered_devices[i].name, addr_str, discovered_devices[i].rssi);
                }
            }
            
            if (discovered_count > 0) {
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
            
            if (event->connect.status == 0) {
                current_conn_handle = event->connect.conn_handle;
                current_state = BLE_STATE_DISCOVERING_SERVICES;
                
                // Update the device with connection handle
                if (current_test_device < discovered_count) {
                    discovered_devices[current_test_device].conn_handle = current_conn_handle;
                }
                
                ESP_LOGI(TAG, "✅ Connected successfully, starting service discovery");
                
                char addr_str[18];
                if (current_test_device < discovered_count) {
                    addr_to_string(&discovered_devices[current_test_device].addr, addr_str, sizeof(addr_str));
                    ble_debug_connecting(addr_str);
                }
                
                start_gatt_discovery(current_conn_handle);
            } else {
                ESP_LOGE(TAG, "❌ Connection failed: %d", event->connect.status);
                
                // Try next device
                current_test_device++;
                test_next_device();
            }
            
            return 0;
        }
        
        case BLE_GAP_EVENT_DISCONNECT: {
            ESP_LOGI(TAG, "🔌 DISCONNECTION EVENT");
            ESP_LOGI(TAG, "  Reason: %d", event->disconnect.reason);
            ESP_LOGI(TAG, "  Connection handle: %d", event->disconnect.conn.conn_handle);
            
            current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            current_state = BLE_STATE_IDLE;
            
            // Try next device
            current_test_device++;
            test_next_device();
            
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

// Additional BLE functions (keep existing implementations...)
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

void start_gatt_discovery(uint16_t conn_handle) {
    ESP_LOGI(TAG, "🔍 STARTING GATT DISCOVERY");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    
    // Reset discovery state
    service_queue_count = 0;
    current_service_discovery = 0;
    
    // Start service discovery
    int rc = ble_gattc_disc_all_svcs(conn_handle, gatt_disc_svc_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to start service discovery: %d", rc);
    } else {
        ESP_LOGI(TAG, "✅ Service discovery initiated");
    }
}

// Callback stubs for BLE stack
void on_ble_sync(void) {
    ESP_LOGI(TAG, "📡 BLE stack synchronized");
    
    // Start scanning immediately after sync
    ESP_LOGI(TAG, "🔍 Starting BLE device scanning...");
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
        current_state = BLE_STATE_IDLE;
    } else {
        ESP_LOGI(TAG, "✅ BLE scanning started successfully");
        ESP_LOGI(TAG, "🔍 Looking for potential ELM327 devices...");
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
    
    ble_debug_testing_device(current_test_device + 1, discovered_count, addr_str);
    
    current_state = BLE_STATE_CONNECTING;
    
    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &device->addr, 
                            CONNECTION_TIMEOUT_MS, NULL, 
                            gap_event_handler, NULL);
    
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to initiate connection: %d", rc);
        current_test_device++;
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
            ble_debug_elm327_connected(discovered_devices[i].name, addr_str);
            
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