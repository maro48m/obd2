#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_nimble_hci.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"
#include "services/gap/ble_svc_gap.h"
#include "esp_bt.h"
#include "ble.h"
#include "elm327.h"
#include "main.h"
#include <ctype.h>

#define TAG "BLE"
#define MAX_DISCOVERED_DEVICES 20
#define GATT_SCAN_TIMEOUT_MS 5000
#define SCAN_DURATION_MS 10000  // 10 seconds is plenty for device discovery
#define MAX_SERVICES 10
#define MAX_CONNECTION_RETRIES 3

typedef enum {
    BLE_STATE_SCANNING,
    BLE_STATE_CONNECTING,
    BLE_STATE_DISCOVERING_SERVICES,
    BLE_STATE_TESTING_ELM327,
    BLE_STATE_CONNECTED,
    BLE_STATE_IDLE
} ble_state_t;

typedef struct {
    ble_addr_t addr;
    int8_t rssi;
    bool is_elm327;
    uint16_t conn_handle;
    uint16_t service_handle;
    char name[32];  // Added for better debugging
    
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

typedef struct {
    uint16_t start_handle;
    uint16_t end_handle;
    char uuid_str[64];
    bool discovered;
    bool is_elm327_service;
} service_queue_t;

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
                
                ESP_LOGI(TAG, "=== FINAL HANDLE SELECTION ===");
                ESP_LOGI(TAG, "[INFO] PRIMARY HANDLES:");
                ESP_LOGI(TAG, "  [WRITE] Write: %d", device->primary_write_handle);
                ESP_LOGI(TAG, "  [NOTIFY] Notify: %d", device->primary_notify_handle);
                ESP_LOGI(TAG, "  [READ] Read: %d", device->primary_read_handle);
                ESP_LOGI(TAG, "[INFO] FALLBACK HANDLES:");
                ESP_LOGI(TAG, "  [WRITE] Write: %d", device->fallback_write_handle);
                ESP_LOGI(TAG, "  [NOTIFY] Notify: %d", device->fallback_notify_handle);
                ESP_LOGI(TAG, "  [READ] Read: %d", device->fallback_read_handle);
                ESP_LOGI(TAG, "[SELECT] SELECTED HANDLES:");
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

// UPDATED: Service-aware characteristic discovery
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
        
        // Log individual properties for clarity
        if (chr->properties & BLE_GATT_CHR_PROP_READ) 
            ESP_LOGI(TAG, "    [READ] READ");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE) 
            ESP_LOGI(TAG, "    [WRITE] WRITE");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) 
            ESP_LOGI(TAG, "    [WRITE_NR] WRITE_NO_RSP");
        if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) 
            ESP_LOGI(TAG, "    [NOTIFY] NOTIFY");
        if (chr->properties & BLE_GATT_CHR_PROP_INDICATE) 
            ESP_LOGI(TAG, "    [IND] INDICATE");
        
        // Determine if this characteristic is from the main service
        bool is_from_main_service = (chr->val_handle >= device->main_service_start && 
                                    chr->val_handle <= device->main_service_end);
        
        ESP_LOGI(TAG, "  [CONTEXT] Service context: %s (handle %d in range %d-%d)", 
                 is_from_main_service ? "MAIN SERVICE" : "GENERIC SERVICE",
                 chr->val_handle, device->main_service_start, device->main_service_end);
        
        // Priority 1: Characteristics from the main service (likely ELM327/UART service)
        if (is_from_main_service) {
            ESP_LOGI(TAG, "  [PRIORITY] HIGH PRIORITY - FROM MAIN SERVICE");
            
            // Save write capability (prioritize WriteNoRsp, then Write)
            if (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) {
                device->primary_write_handle = chr->val_handle;
                ESP_LOGI(TAG, "  [OK] SET PRIMARY WRITE (NO_RSP): handle=%d", chr->val_handle);
            } else if ((chr->properties & BLE_GATT_CHR_PROP_WRITE) && 
                       device->primary_write_handle == 0) {
                device->primary_write_handle = chr->val_handle;
                ESP_LOGI(TAG, "  [OK] SET PRIMARY WRITE: handle=%d", chr->val_handle);
            }
            
            // Save notify capability
            if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) {
                device->primary_notify_handle = chr->val_handle;
                ESP_LOGI(TAG, "  [OK] SET PRIMARY NOTIFY: handle=%d", chr->val_handle);
            }
            
            // Save read capability
            if (chr->properties & BLE_GATT_CHR_PROP_READ) {
                device->primary_read_handle = chr->val_handle;
                ESP_LOGI(TAG, "  [OK] SET PRIMARY READ: handle=%d", chr->val_handle);
            }
        } else {
            ESP_LOGI(TAG, "  [PRIORITY] LOW PRIORITY - FROM GENERIC SERVICE");
            
            // Priority 2: Fallback characteristics (only if primary not found)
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
            ESP_LOGI(TAG, "  [ELM327] DETECTED ELM327 MAIN CHARACTERISTIC (FFF1)");
        } else if (strstr(uuid_str, "fff2") != NULL || strstr(uuid_str, "FFF2") != NULL) {
            ESP_LOGI(TAG, "  [ELM327] DETECTED ELM327 WRITE CHARACTERISTIC (FFF2)");
        } else if (strstr(uuid_str, "fff3") != NULL || strstr(uuid_str, "FFF3") != NULL) {
            ESP_LOGI(TAG, "  [ELM327] DETECTED ELM327 READ CHARACTERISTIC (FFF3)");
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "[OK] CHARACTERISTIC DISCOVERY COMPLETE");
        ESP_LOGI(TAG, "  Service %d discovery finished", current_service_discovery);
        
        // Mark current service as discovered
        if (current_service_discovery < service_queue_count) {
            service_queue[current_service_discovery].discovered = true;
            ESP_LOGI(TAG, "  Marked service %d as discovered", current_service_discovery);
        }
        
        // Move to next service
        current_service_discovery++;
        ESP_LOGI(TAG, "  Moving to next service: %d", current_service_discovery);
        process_next_service_discovery(conn_handle);
        
    } else {
        ESP_LOGE(TAG, "[ERR] CHARACTERISTIC DISCOVERY ERROR");
        ESP_LOGE(TAG, "  Status: %d", error->status);
        ESP_LOGE(TAG, "  Service: %d", current_service_discovery);
        
        // Mark current service as discovered (even with error)
        if (current_service_discovery < service_queue_count) {
            service_queue[current_service_discovery].discovered = true;
            ESP_LOGE(TAG, "  Marked service %d as discovered (with error)", current_service_discovery);
        }
        
        // Move to next service
        current_service_discovery++;
        ESP_LOGE(TAG, "  Moving to next service after error: %d", current_service_discovery);
        process_next_service_discovery(conn_handle);
    }
    
    return 0;
}

// UPDATED: Service discovery with main service detection
int gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                     const struct ble_gatt_svc *service, void *arg) {
    ESP_LOGI(TAG, "🔍 SERVICE DISCOVERY CALLBACK");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Error status: %d", error->status);
    
    if (error->status == 0) {
        if (service_queue_count < MAX_SERVICES) {
            service_queue_t *svc_info = &service_queue[service_queue_count];
            
            // Store service information - USE ORIGINAL HANDLE RANGE (NO LIMITATIONS!)
            svc_info->start_handle = service->start_handle;
            svc_info->end_handle = service->end_handle;  // CRITICAL: No artificial range limits
            svc_info->discovered = false;
            svc_info->is_elm327_service = false;
            
            ble_uuid_to_str(&service->uuid.u, svc_info->uuid_str);
            
            ESP_LOGI(TAG, "✅ SERVICE FOUND [%d]:", service_queue_count + 1);
            ESP_LOGI(TAG, "  🏷️ UUID: %s", svc_info->uuid_str);
            ESP_LOGI(TAG, "  🔢 Handle range: %d-%d", svc_info->start_handle, svc_info->end_handle);
            ESP_LOGI(TAG, "  📏 Handle span: %d", svc_info->end_handle - svc_info->start_handle);
            
            // Identify main service using HEURISTICS, not hardcoded UUIDs
            bool is_main_service = false;
            const char *service_type = "GENERIC";
            
            // Heuristic 1: ELM327 FFF0 service (exact match)
            if (strstr(svc_info->uuid_str, "fff0") != NULL || strstr(svc_info->uuid_str, "FFF0") != NULL) {
                is_main_service = true;
                service_type = "ELM327 FFF0";
                ESP_LOGI(TAG, "  🎯 MAIN SERVICE DETECTED: ELM327 FFF0 Service");
            }
            // Heuristic 2: Custom 128-bit UUID (likely ELM327/UART service)
            else if (strlen(svc_info->uuid_str) > 10) {  // 128-bit UUID
                is_main_service = true;
                service_type = "CUSTOM 128-BIT";
                ESP_LOGI(TAG, "  🎯 MAIN SERVICE DETECTED: Custom 128-bit UUID (likely ELM327/UART)");
            }
            // Heuristic 3: Large handle range (lots of characteristics)
            else if ((svc_info->end_handle - svc_info->start_handle) > 10) {
                is_main_service = true;
                service_type = "LARGE RANGE";
                ESP_LOGI(TAG, "  🎯 MAIN SERVICE DETECTED: Large handle range (%d handles)", 
                         svc_info->end_handle - svc_info->start_handle);
            }
            // Heuristic 4: Nordic UART service pattern
            else if (strstr(svc_info->uuid_str, "6e40") != NULL) {
                is_main_service = true;
                service_type = "NORDIC UART";
                ESP_LOGI(TAG, "  🎯 MAIN SERVICE DETECTED: Nordic UART pattern");
            }
            // Standard services
            else if (strcmp(svc_info->uuid_str, "0x1800") == 0) {
                service_type = "GENERIC ACCESS";
                ESP_LOGI(TAG, "  📋 STANDARD SERVICE: Generic Access Service");
            }
            else if (strcmp(svc_info->uuid_str, "0x1801") == 0) {
                service_type = "GENERIC ATTRIBUTE";
                ESP_LOGI(TAG, "  📋 STANDARD SERVICE: Generic Attribute Service");
            }
            else {
                ESP_LOGI(TAG, "  📋 GENERIC SERVICE: Unknown/Custom");
            }
            
            ESP_LOGI(TAG, "  🏷️ Service type: %s", service_type);
            ESP_LOGI(TAG, "  ⭐ Priority: %s", is_main_service ? "HIGH (will be searched first)" : "LOW");
            
            if (is_main_service) {
                svc_info->is_elm327_service = true;
                
                // Update device with main service info
                for (int i = 0; i < discovered_count; i++) {
                    if (discovered_devices[i].conn_handle == conn_handle) {
                        discovered_devices[i].main_service_found = true;
                        discovered_devices[i].main_service_start = svc_info->start_handle;
                        discovered_devices[i].main_service_end = svc_info->end_handle;
                        ESP_LOGI(TAG, "  ✅ Updated device %d with main service range %d-%d", 
                                 i, svc_info->start_handle, svc_info->end_handle);
                        
                        char addr_str[18];
                        addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
                        ESP_LOGI(TAG, "  Device: %s (%s)", discovered_devices[i].name, addr_str);
                        break;
                    }
                }
            }
            
            service_queue_count++;
            ESP_LOGI(TAG, "  📊 Total services found so far: %d", service_queue_count);
        } else {
            ESP_LOGW(TAG, "⚠️ Service queue full! Cannot store more services");
            ESP_LOGW(TAG, "  Current limit: %d services", MAX_SERVICES);
            ESP_LOGW(TAG, "  Consider increasing MAX_SERVICES if needed");
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "🎉 ALL SERVICES DISCOVERED");
        ESP_LOGI(TAG, "  📊 Total services found: %d", service_queue_count);
        
        // Log summary of all discovered services
        ESP_LOGI(TAG, "📋 SERVICE DISCOVERY SUMMARY:");
        for (int i = 0; i < service_queue_count; i++) {
            ESP_LOGI(TAG, "  %d: %s (%d-%d) %s", 
                     i + 1, 
                     service_queue[i].uuid_str,
                     service_queue[i].start_handle, 
                     service_queue[i].end_handle,
                     service_queue[i].is_elm327_service ? "[ELM327]" : "[GENERIC]");
        }
        
        all_services_found = true;
        
        if (service_queue_count > 0) {
            ESP_LOGI(TAG, "🔄 STARTING SEQUENTIAL CHARACTERISTIC DISCOVERY");
            ESP_LOGI(TAG, "  Will process %d services sequentially", service_queue_count);
            current_service_discovery = 0;
            process_next_service_discovery(conn_handle);
        } else {
            ESP_LOGW(TAG, "❌ No services found - disconnecting");
            ESP_LOGW(TAG, "  This device doesn't appear to have any GATT services");
            ble_debug_error("No GATT services found");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    } else {
        ESP_LOGE(TAG, "❌ SERVICE DISCOVERY ERROR");
        ESP_LOGE(TAG, "  Status: %d", error->status);
        ESP_LOGE(TAG, "  Connection handle: %d", conn_handle);
        ble_debug_error("Service discovery failed");
    }
    
    return 0;
}

void start_gatt_discovery(uint16_t conn_handle) {
    ESP_LOGI(TAG, "🔍 STARTING GATT DISCOVERY");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    
    // Find the device in our list
    discovered_device_t *device = NULL;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            ESP_LOGI(TAG, "  Found device %d in list", i);
            
            char addr_str[18];
            addr_to_string(&device->addr, addr_str, sizeof(addr_str));
            ESP_LOGI(TAG, "  Device: '%s' (%s)", device->name, addr_str);
            break;
        }
    }
    
    if (!device) {
        ESP_LOGE(TAG, "❌ Device not found in discovered list for conn_handle %d", conn_handle);
        return;
    }
    
    // Reset discovery state
    service_queue_count = 0;
    current_service_discovery = 0;
    all_services_found = false;
    memset(service_queue, 0, sizeof(service_queue));
    
    // Reset device characteristics
    device->primary_write_handle = 0;
    device->primary_notify_handle = 0;
    device->primary_read_handle = 0;
    device->fallback_write_handle = 0;
    device->fallback_notify_handle = 0;
    device->fallback_read_handle = 0;
    device->main_service_found = false;
    device->main_service_start = 0;
    device->main_service_end = 0;
    
    ESP_LOGI(TAG, "✅ Discovery state reset");
    ESP_LOGI(TAG, "  Service queue cleared");
    ESP_LOGI(TAG, "  Device characteristics reset");
    
    current_state = BLE_STATE_DISCOVERING_SERVICES;
    ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
    
    ble_debug_connecting("Discovering GATT services...");
    
    ESP_LOGI(TAG, "🚀 Initiating service discovery...");
    int rc = ble_gattc_disc_all_svcs(conn_handle, gatt_disc_svc_cb, device);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to discover services");
        ESP_LOGE(TAG, "  Error code: %d", rc);
        ESP_LOGE(TAG, "  Connection handle: %d", conn_handle);
        ble_debug_error("GATT discovery initiation failed");
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    } else {
        ESP_LOGI(TAG, "✅ Service discovery initiated successfully");
    }
}

// SMART DEVICE TESTING - Test high-priority devices first
void test_next_device(void) {
    ESP_LOGI(TAG, "🧪 TEST_NEXT_DEVICE");
    ESP_LOGI(TAG, "  Current device index: %d", current_test_device);
    ESP_LOGI(TAG, "  Total discovered devices: %d", discovered_count);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    if (current_test_device >= discovered_count) {
        ESP_LOGI(TAG, "✅ ALL DEVICES TESTED");
        ESP_LOGI(TAG, "  Total devices tested: %d", discovered_count);
        ESP_LOGI(TAG, "  Moving to device selection phase");
        select_best_elm327_device();
        return;
    }
    
    discovered_device_t *device = &discovered_devices[current_test_device];
    
    char addr_str[18];
    addr_to_string(&device->addr, addr_str, sizeof(addr_str));
    
    ESP_LOGI(TAG, "🔗 CONNECTING TO DEVICE %d/%d", current_test_device + 1, discovered_count);
    ESP_LOGI(TAG, "  📱 Name: '%s'", device->name);
    ESP_LOGI(TAG, "  📍 Address: %s", addr_str);
    ESP_LOGI(TAG, "  📶 RSSI: %d dBm", device->rssi);
    ESP_LOGI(TAG, "  🏷️ Address Type: %s", (device->addr.type == BLE_ADDR_PUBLIC) ? "PUBLIC" : "RANDOM");
    
    // Move to next device for next call
    current_test_device++;
    
    current_state = BLE_STATE_CONNECTING;
    ESP_LOGI(TAG, "  🔄 State changed to: %s", get_state_name(current_state));
    
    // EMULATOR-SPECIFIC: Use faster connection parameters for better success
    struct ble_gap_conn_params emulator_conn_params = {
        .scan_itvl = BLE_GAP_SCAN_ITVL_MS(30),      // Fast scanning
        .scan_window = BLE_GAP_SCAN_WIN_MS(30),     // 100% duty cycle
        .itvl_min = BLE_GAP_CONN_ITVL_MS(15),       // Fast connection interval
        .itvl_max = BLE_GAP_CONN_ITVL_MS(30),       
        .latency = 0,                               
        .supervision_timeout = BLE_GAP_SUPERVISION_TIMEOUT_MS(2000), // Longer timeout
        .min_ce_len = 0,
        .max_ce_len = 0
    };
    
    ESP_LOGI(TAG, "🔧 Using emulator-optimized connection parameters:");
    log_connection_params(&emulator_conn_params);
    ESP_LOGI(TAG, "  ⏰ Connection timeout: 15000ms");
    
    ble_debug_connecting("Attempting connection...");
    
    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &device->addr, 
                            15000,  // 15 second timeout - good for emulators
                            &emulator_conn_params,
                            gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ FAILED TO INITIATE CONNECTION");
        ESP_LOGE(TAG, "  Error code: %d", rc);
        
        // Log specific error meanings
        const char *error_desc = "Unknown error";
        switch (rc) {
            case BLE_HS_EALREADY:
                error_desc = "Connection already in progress";
                break;
            case BLE_HS_EBUSY:
                error_desc = "BLE stack is busy";
                break;
            case BLE_HS_EINVAL:
                error_desc = "Invalid connection parameters";
                break;
            case BLE_HS_ENOMEM:
                error_desc = "Out of memory";
                break;
            case BLE_HS_ENOTCONN:
                error_desc = "Not connected";
                break;
        }
        ESP_LOGE(TAG, "  Error description: %s", error_desc);
        
        ble_debug_error(error_desc);
        test_next_device(); // Try next device immediately
    } else {
        ESP_LOGI(TAG, "✅ CONNECTION ATTEMPT INITIATED SUCCESSFULLY");
        ESP_LOGI(TAG, "  Waiting for connection result...");
    }
}

// UPDATED: Final connection with even more conservative settings
void select_best_elm327_device(void) {
    discovered_device_t *best_device = NULL;
    int8_t best_rssi = -127;
    
    ESP_LOGI(TAG, "🎯 SELECTING BEST ELM327 DEVICE");
    ESP_LOGI(TAG, "  Total devices to evaluate: %d", discovered_count);
    
    // Find ELM327 device with best signal strength
    for (int i = 0; i < discovered_count; i++) {
        char addr_str[18];
        addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
        
        ESP_LOGI(TAG, "  📱 Device %d evaluation:", i + 1);
        ESP_LOGI(TAG, "    Name: '%s'", discovered_devices[i].name);
        ESP_LOGI(TAG, "    Address: %s", addr_str);
        ESP_LOGI(TAG, "    RSSI: %d dBm", discovered_devices[i].rssi);
        ESP_LOGI(TAG, "    ELM327 validated: %s", discovered_devices[i].is_elm327 ? "✅ YES" : "❌ NO");
        
        if (discovered_devices[i].is_elm327) {
            ESP_LOGI(TAG, "    🎯 CANDIDATE for best device selection");
            if (discovered_devices[i].rssi > best_rssi) {
                best_device = &discovered_devices[i];
                best_rssi = discovered_devices[i].rssi;
                ESP_LOGI(TAG, "    ⭐ NEW BEST DEVICE (RSSI: %d dBm)", best_rssi);
            }
        }
    }
    
    // AGGRESSIVE: If no confirmed ELM327 found, try the best signal device anyway
    if (!best_device && discovered_count > 0) {
        ESP_LOGW(TAG, "⚠️ AGGRESSIVE DEVICE SELECTION MODE");
        ESP_LOGW(TAG, "  No confirmed ELM327 found, checking potential devices...");
        
        for (int i = 0; i < discovered_count; i++) {
            char addr_str[18];
            addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
            
            if (discovered_devices[i].rssi > -80) { // Strong signal threshold
                ESP_LOGW(TAG, "  📱 Strong signal device %d:", i + 1);
                ESP_LOGW(TAG, "    Name: '%s'", discovered_devices[i].name);
                ESP_LOGW(TAG, "    Address: %s", addr_str);
                ESP_LOGW(TAG, "    RSSI: %d dBm (above -80 dBm threshold)", discovered_devices[i].rssi);
                ESP_LOGW(TAG, "    🤔 Might be ELM327 device, worth testing");
                
                if (discovered_devices[i].rssi > best_rssi) {
                    best_device = &discovered_devices[i];
                    best_rssi = discovered_devices[i].rssi;
                    ESP_LOGW(TAG, "    ⭐ SELECTED as best candidate (RSSI: %d dBm)", best_rssi);
                }
            }
        }
    }
    
    if (best_device) {
        char addr_str[18];
        addr_to_string(&best_device->addr, addr_str, sizeof(addr_str));
        
        ESP_LOGI(TAG, "🎉 BEST DEVICE SELECTED");
        ESP_LOGI(TAG, "  📱 Name: '%s'", best_device->name);
        ESP_LOGI(TAG, "  📍 Address: %s", addr_str);
        ESP_LOGI(TAG, "  📶 RSSI: %d dBm", best_rssi);
        ESP_LOGI(TAG, "  ✅ Confirmed ELM327: %s", best_device->is_elm327 ? "YES" : "NO (but trying anyway)");
        ESP_LOGI(TAG, "  📊 Selected from %d candidates", discovered_count);
        
        // Wait longer to ensure previous connection is fully cleaned up
        ESP_LOGI(TAG, "⏳ Waiting 3 seconds for connection cleanup...");
        vTaskDelay(pdMS_TO_TICKS(3000)); // Increased from 2000ms
        
        ESP_LOGI(TAG, "🔗 INITIATING FINAL CONNECTION");
        current_state = BLE_STATE_CONNECTING;
        ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
        
        // BALANCED: Slightly more conservative final connection parameters
        struct ble_gap_conn_params final_conn_params = {
            .scan_itvl = BLE_GAP_SCAN_ITVL_MS(30),      // Fast for emulators
            .scan_window = BLE_GAP_SCAN_WIN_MS(30),
            .itvl_min = BLE_GAP_CONN_ITVL_MS(15),       // Fast for emulators
            .itvl_max = BLE_GAP_CONN_ITVL_MS(50),       // Slightly wider for final
            .latency = 0,
            .supervision_timeout = BLE_GAP_SUPERVISION_TIMEOUT_MS(2000), // Good for emulators
            .min_ce_len = 0,
            .max_ce_len = 0
        };
        
        ESP_LOGI(TAG, "🔧 Final connection parameters:");
        log_connection_params(&final_conn_params);
        ESP_LOGI(TAG, "  ⏰ Connection timeout: 20000ms");
        
        ble_debug_connecting("Final connection to best device...");
        
        int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &best_device->addr, 
                                20000, // 20 second timeout for final connection
                                &final_conn_params,
                                gap_event_handler_final, NULL);
        if (rc != 0) {
            ESP_LOGE(TAG, "❌ FAILED TO CONNECT TO BEST ELM327 DEVICE");
            ESP_LOGE(TAG, "  Error code: %d", rc);
            ESP_LOGE(TAG, "  Device: '%s' (%s)", best_device->name, addr_str);
            
            ble_debug_error("Final connection failed");
            current_state = BLE_STATE_IDLE;
            ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
        } else {
            ESP_LOGI(TAG, "✅ Final connection attempt initiated successfully");
        }
    } else {
        ESP_LOGW(TAG, "❌ NO SUITABLE ELM327 DEVICES FOUND");
        ESP_LOGW(TAG, "  Total devices scanned: %d", discovered_count);
        ESP_LOGW(TAG, "  ELM327 devices found: 0");
        ESP_LOGW(TAG, "  Strong signal devices: 0");
        ESP_LOGW(TAG, "  🔄 Will restart scan in 5 seconds...");
        
        ble_debug_error("No ELM327 devices found");
        
        vTaskDelay(pdMS_TO_TICKS(5000));
        
        // Reset for new scan
        discovered_count = 0;
        current_test_device = 0;
        current_state = BLE_STATE_SCANNING;
        ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
        
        ESP_LOGI(TAG, "🔍 RESTARTING DEVICE SCAN");
        ble_debug_device_found("Restarting scan...");
        
        ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                     gap_event_handler, NULL);
    }
}

// GAP event handler (for scanning and testing)
int gap_event_handler(struct ble_gap_event *event, void *arg) {
    ESP_LOGI(TAG, "[GAP] GAP EVENT: %d", event->type);
    ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
    
    switch (event->type) {
    case BLE_GAP_EVENT_DISC:
        ESP_LOGI(TAG, "[DEV] DEVICE DISCOVERED");
        
        if (current_state == BLE_STATE_SCANNING && discovered_count < MAX_DISCOVERED_DEVICES) {
            char addr_str[18];
            addr_to_string(&event->disc.addr, addr_str, sizeof(addr_str));
            
            ESP_LOGI(TAG, "  [ADDR] Address: %s", addr_str);
            ESP_LOGI(TAG, "  [TYPE] Address type: %s", (event->disc.addr.type == BLE_ADDR_PUBLIC) ? "PUBLIC" : "RANDOM");
            ESP_LOGI(TAG, "  [RSSI] RSSI: %d dBm", event->disc.rssi);
            
            // Check if we already discovered this device
            bool already_found = false;
            int existing_device_index = -1;
            
            for (int i = 0; i < discovered_count; i++) {
                if (memcmp(&discovered_devices[i].addr.val, event->disc.addr.val, 6) == 0 &&
                    discovered_devices[i].addr.type == event->disc.addr.type) {
                    already_found = true;
                    existing_device_index = i;
                    break;
                }
            }
            
            if (already_found) {
                // Update RSSI if this is a better signal
                if (event->disc.rssi > discovered_devices[existing_device_index].rssi) {
                    int old_rssi = discovered_devices[existing_device_index].rssi;
                    discovered_devices[existing_device_index].rssi = event->disc.rssi;
                    ESP_LOGI(TAG, "  [UPDATE] UPDATED EXISTING DEVICE %d", existing_device_index + 1);
                    ESP_LOGI(TAG, "    RSSI improved: %d -> %d dBm", old_rssi, event->disc.rssi);
                } else {
                    ESP_LOGI(TAG, "  [DUP] DUPLICATE DEVICE (no RSSI improvement)");
                }
            } else {
                // Add new device to our list
                discovered_device_t *device = &discovered_devices[discovered_count];
                memcpy(&device->addr, &event->disc.addr, sizeof(ble_addr_t));
                device->rssi = event->disc.rssi;
                device->is_elm327 = false;
                device->conn_handle = BLE_HS_CONN_HANDLE_NONE;
                memset(device->name, 0, sizeof(device->name));
                
                // Initialize legacy interface
                device->write_char_handle = 0;
                device->notify_char_handle = 0;
                device->read_char_handle = 0;
                
                // Initialize new robust discovery fields
                device->primary_write_handle = 0;
                device->primary_notify_handle = 0;
                device->primary_read_handle = 0;
                device->fallback_write_handle = 0;
                device->fallback_notify_handle = 0;
                device->fallback_read_handle = 0;
                device->main_service_found = false;
                device->main_service_start = 0;
                device->main_service_end = 0;
                
                discovered_count++;
                
                ESP_LOGI(TAG, "  [OK] NEW DEVICE ADDED [%d/%d]", discovered_count, MAX_DISCOVERED_DEVICES);
                
                // Extract and analyze device name
                bool has_name = false;
                
                if (event->disc.length_data > 0) {
                    const uint8_t *data = event->disc.data;
                    uint8_t len = event->disc.length_data;
                    
                    ESP_LOGI(TAG, "  [AD] Parsing advertising data (%d bytes)", len);
                    
                    for (int i = 0; i < len; ) {
                        if (i >= len) break;
                        
                        uint8_t field_len = data[i];
                        if (field_len == 0 || i + field_len >= len) break;
                        
                        uint8_t field_type = data[i + 1];
                        
                        ESP_LOGI(TAG, "    AD field: type=0x%02x, len=%d", field_type, field_len);
                        
                        if (field_type == BLE_HS_ADV_TYPE_COMP_NAME || 
                            field_type == BLE_HS_ADV_TYPE_INCOMP_NAME) {
                            int name_len = field_len - 1;
                            if (name_len > 31) name_len = 31;
                            memcpy(device->name, &data[i + 2], name_len);
                            device->name[name_len] = '\0';
                            has_name = true;
                            ESP_LOGI(TAG, "    [NAME] Device name extracted: '%s'", device->name);
                            break;
                        }
                        i += field_len + 1;
                    }
                }
                
                if (!has_name) {
                    strcpy(device->name, "Unknown");
                    ESP_LOGI(TAG, "  [NAME] No name in advertising data, using 'Unknown'");
                }
                
                // SMART DEVICE PRIORITIZATION
                bool is_likely_elm327 = false;
                const char *priority_reason = NULL;
                
                if (has_name && strlen(device->name) > 0) {
                    char upper_name[32];
                    for (int i = 0; device->name[i] && i < 31; i++) {
                        upper_name[i] = toupper(device->name[i]);
                    }
                    upper_name[strlen(device->name)] = '\0';
                    
                    ESP_LOGI(TAG, "  [ANALYZE] Analyzing device name: '%s'", upper_name);
                    
                    // Check for ELM327/OBD indicators in name
                    if (strstr(upper_name, "OBDII") || strstr(upper_name, "OBD-II") || 
                        strstr(upper_name, "OBD2") || strstr(upper_name, "OBD")) {
                        is_likely_elm327 = true;
                        priority_reason = "Name contains OBD identifier";
                    } else if (strstr(upper_name, "ELM327") || strstr(upper_name, "ELM")) {
                        is_likely_elm327 = true;
                        priority_reason = "Name contains ELM identifier";
                    } else if (strstr(upper_name, "CAR") || strstr(upper_name, "AUTO") ||
                               strstr(upper_name, "DIAG")) {
                        is_likely_elm327 = true;
                        priority_reason = "Name suggests automotive device";
                    }
                }
                
                // Additional heuristics based on signal strength and address patterns
                if (!is_likely_elm327) {
                    ESP_LOGI(TAG, "  [ANALYZE] Applying additional heuristics");
                    
                    // Strong signal devices are more likely to be our target
                    if (device->rssi > -70) {
                        is_likely_elm327 = true;
                        priority_reason = "Strong signal strength (> -70 dBm)";
                    }
                    // Some ELM327 devices have specific MAC address patterns
                    else if (device->addr.val[5] == 0xCC || device->addr.val[5] == 0x00) {
                        is_likely_elm327 = true;
                        priority_reason = "MAC pattern suggests ELM327";
                    }
                }
                
                if (is_likely_elm327) {
                    ESP_LOGI(TAG, "  [PRIORITY] HIGH PRIORITY DEVICE DETECTED");
                    ESP_LOGI(TAG, "    Reason: %s", priority_reason);
                    ESP_LOGI(TAG, "    Will be tested first in connection sequence");
                    
                    // Move this device to the front of the list for priority testing
                    if (discovered_count > 1) {
                        // Swap with first device
                        discovered_device_t temp = discovered_devices[0];
                        discovered_devices[0] = discovered_devices[discovered_count - 1];
                        discovered_devices[discovered_count - 1] = temp;
                        ESP_LOGI(TAG, "    [MOVE] Moved to position 1 (high priority)");
                    }
                } else {
                    ESP_LOGI(TAG, "  [PRIORITY] Standard priority device");
                    ESP_LOGI(TAG, "    Will be tested after high-priority devices");
                }
                
                // Update UI
                ble_debug_device_found(device->name);
            }
        } else if (discovered_count >= MAX_DISCOVERED_DEVICES) {
            ESP_LOGW(TAG, "  [WARN] Device limit reached (%d), ignoring new devices", MAX_DISCOVERED_DEVICES);
        } else {
            ESP_LOGI(TAG, "  [SKIP] Device ignored (not in scanning state)");
        }
        break;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        ESP_LOGI(TAG, "[SCAN] SCAN COMPLETE");
        ESP_LOGI(TAG, "  [STAT] Total devices found: %d", discovered_count);
        ESP_LOGI(TAG, "  [STATE] Current state: %s", get_state_name(current_state));
        
        if (current_state == BLE_STATE_SCANNING) {
            if (discovered_count > 0) {
                ESP_LOGI(TAG, "[OK] STARTING DEVICE TESTING SEQUENCE");
                ESP_LOGI(TAG, "  [ORDER] Device testing order:");
                
                for (int i = 0; i < discovered_count; i++) {
                    char addr_str[18];
                    addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
                    ESP_LOGI(TAG, "    %d: '%s' (%s) - %d dBm", 
                             i + 1, discovered_devices[i].name, addr_str, discovered_devices[i].rssi);
                }
                
                current_test_device = 0;
                test_next_device();
            } else {
                ESP_LOGW(TAG, "[ERR] NO DEVICES FOUND");
                ESP_LOGW(TAG, "  [RETRY] Restarting scan in 2 seconds...");
                
                ble_debug_error("No devices found, retrying...");
                
                vTaskDelay(pdMS_TO_TICKS(2000));
                
                discovered_count = 0;
                current_test_device = 0;
                current_state = BLE_STATE_SCANNING;
                
                ESP_LOGI(TAG, "[SCAN] RESTARTING SCAN");
                ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                             gap_event_handler, NULL);
            }
        }
        break;

    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "[CONN] CONNECTION EVENT");
        ESP_LOGI(TAG, "  Status: %d", event->connect.status);
        ESP_LOGI(TAG, "  Connection handle: %d", event->connect.conn_handle);
        
        if (event->connect.status == 0) {
            ESP_LOGI(TAG, "[OK] CONNECTION SUCCESSFUL");
            current_conn_handle = event->connect.conn_handle;
            connection_retry_count = 0; // Reset retry count on success
            
            // Get connection descriptor to find the peer address and log details
            struct ble_gap_conn_desc desc;
            int rc = ble_gap_conn_find(event->connect.conn_handle, &desc);
            if (rc == 0) {
                char addr_str[18];
                addr_to_string(&desc.peer_id_addr, addr_str, sizeof(addr_str));
                
                ESP_LOGI(TAG, "[INFO] CONNECTION DETAILS:");
                ESP_LOGI(TAG, "  [ADDR] Peer address: %s", addr_str);
                ESP_LOGI(TAG, "  [INTERVAL] Connection interval: %d units (%.2f ms)", 
                         desc.conn_itvl, desc.conn_itvl * 1.25);
                ESP_LOGI(TAG, "  [LATENCY] Latency: %d", desc.conn_latency);
                ESP_LOGI(TAG, "  [TIMEOUT] Supervision timeout: %d units (%d ms)", 
                         desc.supervision_timeout, desc.supervision_timeout * 10);
                
                // Update device with connection handle by finding matching address
                bool device_found = false;
                for (int i = 0; i < discovered_count; i++) {
                    if (memcmp(&discovered_devices[i].addr.val, desc.peer_id_addr.val, 6) == 0 &&
                        discovered_devices[i].addr.type == desc.peer_id_addr.type) {
                        discovered_devices[i].conn_handle = event->connect.conn_handle;
                        ESP_LOGI(TAG, "  [OK] Matched with device %d ('%s')", i + 1, discovered_devices[i].name);
                        device_found = true;
                        break;
                    }
                }
                
                if (!device_found) {
                    ESP_LOGW(TAG, "  [WARN] Could not match connection with discovered device list");
                }
            } else {
                ESP_LOGW(TAG, "  [WARN] Could not get connection descriptor (rc=%d)", rc);
            }
            
            if (current_state == BLE_STATE_CONNECTING) {
                ESP_LOGI(TAG, "[DISC] Starting GATT service discovery...");
                start_gatt_discovery(event->connect.conn_handle);
            }
        } else {
            // Enhanced error reporting
            ESP_LOGE(TAG, "[ERR] CONNECTION FAILED");
            ESP_LOGE(TAG, "  Status code: %d", event->connect.status);
            
            const char *error_description = "Unknown error";
            const char *user_advice = "Generic connection failure";
            
            switch (event->connect.status) {
                case 2:  // BLE_ERR_UNK_CONN_ID
                    error_description = "Unknown connection identifier";
                    user_advice = "Device addressing issue";
                    break;
                case 8:  // BLE_ERR_CONN_LIMIT
                    error_description = "Connection limit exceeded";
                    user_advice = "Too many active connections";
                    break;
                case 12: // BLE_ERR_ACL_CONN_EXISTS
                    error_description = "ACL connection already exists";
                    user_advice = "Device already connected elsewhere";
                    break;
                case 13: // BLE_ERR_CONN_ESTABLISH
                    error_description = "Connection establishment failed";
                    user_advice = "Device not accepting connections or out of range";
                    break;
                case 14: // BLE_ERR_CONN_CANCELLED
                    error_description = "Connection cancelled";
                    user_advice = "Connection was cancelled";
                    break;
                case 15: // BLE_ERR_UNK_DEV
                    error_description = "Unknown device";
                    user_advice = "Device not recognized";
                    break;
                case 16: // BLE_ERR_DEV_NOT_FOUND
                    error_description = "Device not found or moved out of range";
                    user_advice = "Device disappeared or moved away";
                    break;
                case 17: // BLE_ERR_CONN_TIMEOUT
                    error_description = "Connection timeout";
                    user_advice = "Device took too long to respond";
                    break;
                case 525: // BLE_HS_ETIMEOUT
                    error_description = "Host stack timeout";
                    user_advice = "BLE stack internal timeout";
                    break;
                default:
                    break;
            }
            
            ESP_LOGE(TAG, "  [DESC] Description: %s", error_description);
            ESP_LOGE(TAG, "  [ADVICE] Likely cause: %s", user_advice);
            ESP_LOGE(TAG, "  [RETRY] Retry attempt: %d/%d", connection_retry_count + 1, MAX_CONNECTION_RETRIES + 1);
            
            // Special advice for common errors
            if (event->connect.status == 13) {
                ESP_LOGW(TAG, "[HELP] Status 13 troubleshooting:");
                ESP_LOGW(TAG, "   - Device may have stopped advertising");
                ESP_LOGW(TAG, "   - Device may not accept connections");
                ESP_LOGW(TAG, "   - Connection parameters incompatible");
                ESP_LOGW(TAG, "   - Device moved out of range");
                ESP_LOGW(TAG, "   - Device battery may be low");
            }
            
            // Find which device this was for better logging
            discovered_device_t *failed_device = NULL;
            if (current_test_device > 0 && current_test_device <= discovered_count) {
                failed_device = &discovered_devices[current_test_device - 1];
                char addr_str[18];
                addr_to_string(&failed_device->addr, addr_str, sizeof(addr_str));
                ESP_LOGE(TAG, "  [DEV] Failed device: '%s' (%s)", failed_device->name, addr_str);
            }
            
            if (current_state == BLE_STATE_CONNECTING && connection_retry_count < MAX_CONNECTION_RETRIES) {
                connection_retry_count++;
                ESP_LOGW(TAG, "[RETRY] RETRYING CONNECTION");
                ESP_LOGW(TAG, "  Attempt: %d/%d", connection_retry_count + 1, MAX_CONNECTION_RETRIES + 1);
                ESP_LOGW(TAG, "  Waiting 2 seconds before retry...");
                
                vTaskDelay(pdMS_TO_TICKS(2000));
                
                if (failed_device) {
                    // Use even more conservative parameters for retry
                    struct ble_gap_conn_params retry_params = {
                        .scan_itvl = BLE_GAP_SCAN_ITVL_MS(50),
                        .scan_window = BLE_GAP_SCAN_WIN_MS(50),
                        .itvl_min = BLE_GAP_CONN_ITVL_MS(20),
                        .itvl_max = BLE_GAP_CONN_ITVL_MS(50),
                        .latency = 0,
                        .supervision_timeout = BLE_GAP_SUPERVISION_TIMEOUT_MS(3000),
                        .min_ce_len = 0,
                        .max_ce_len = 0
                    };
                    
                    ESP_LOGI(TAG, "[CONFIG] Using conservative retry parameters:");
                    log_connection_params(&retry_params);
                    
                    ble_debug_connecting("Retrying with conservative parameters...");
                    
                    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &failed_device->addr, 
                                            20000, &retry_params, gap_event_handler, NULL);
                    if (rc != 0) {
                        ESP_LOGE(TAG, "[ERR] Retry connection failed to initiate: %d", rc);
                        connection_retry_count = 0;
                        test_next_device();
                    } else {
                        ESP_LOGI(TAG, "[OK] Retry connection attempt initiated");
                    }
                } else {
                    ESP_LOGE(TAG, "[ERR] Cannot retry - device info not available");
                    connection_retry_count = 0;
                    test_next_device();
                }
            } else {
                connection_retry_count = 0;
                if (current_state == BLE_STATE_CONNECTING) {
                    ESP_LOGI(TAG, "[NEXT] Moving to next device (max retries exceeded)");
                    test_next_device(); // Try next device
                }
            }
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "[DISC] DISCONNECTION EVENT");
        ESP_LOGI(TAG, "  Connection handle: %d", event->disconnect.conn.conn_handle);
        ESP_LOGI(TAG, "  Reason: %d", event->disconnect.reason);
        ESP_LOGI(TAG, "  Current state: %s", get_state_name(current_state));
        
        current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        
        // Find and log which device was disconnected
        for (int i = 0; i < discovered_count; i++) {
            if (discovered_devices[i].conn_handle == event->disconnect.conn.conn_handle) {
                char addr_str[18];
                addr_to_string(&discovered_devices[i].addr, addr_str, sizeof(addr_str));
                ESP_LOGI(TAG, "  [DEV] Disconnected device: '%s' (%s)", 
                         discovered_devices[i].name, addr_str);
                discovered_devices[i].conn_handle = BLE_HS_CONN_HANDLE_NONE;
                break;
            }
        }
        
        if (current_state == BLE_STATE_TESTING_ELM327 || current_state == BLE_STATE_DISCOVERING_SERVICES) {
            // Continue testing next device
            ESP_LOGI(TAG, "[NEXT] Continuing device testing sequence...");
            test_next_device();
        } else if (current_state == BLE_STATE_CONNECTED) {
            // Lost connection to ELM327, restart scanning
            ESP_LOGW(TAG, "[LOST] Lost connection to ELM327 device");
            ESP_LOGW(TAG, "[RESTART] Restarting scan sequence...");
            
            ble_debug_error("Connection lost, restarting...");
            
            discovered_count = 0;
            current_test_device = 0;
            current_state = BLE_STATE_SCANNING;
            ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
            
            ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                         gap_event_handler, NULL);
        }
        break;

    case BLE_GAP_EVENT_NOTIFY_RX:
        ESP_LOGI(TAG, "[NOTIFY] NOTIFICATION RECEIVED");
        ESP_LOGI(TAG, "  Connection handle: %d", event->notify_rx.conn_handle);
        ESP_LOGI(TAG, "  Attribute handle: %d", event->notify_rx.attr_handle);
        ESP_LOGI(TAG, "  Data length: %d bytes", OS_MBUF_PKTLEN(event->notify_rx.om));
        
        // Forward to ELM327 module first
        elm327_handle_notification(event->notify_rx.conn_handle, 
                                  event->notify_rx.attr_handle,
                                  event->notify_rx.om);
        
        // Check if ELM327 module validated the device via auto-notification
        for (int i = 0; i < discovered_count; i++) {
            if (discovered_devices[i].conn_handle == event->notify_rx.conn_handle) {
                // ELM327 module may have updated the device status, check logs for validation
                break;
            }
        }
        break;

    default:
        ESP_LOGI(TAG, "[GAP] Other GAP event: %d", event->type);
        break;
    }
    return 0;
}

// Final connection event handler (for connecting to selected ELM327)
int gap_event_handler_final(struct ble_gap_event *event, void *arg) {
    ESP_LOGI(TAG, "🎯 FINAL GAP EVENT: %d", event->type);
    
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "🎉 FINAL CONNECTION EVENT");
        ESP_LOGI(TAG, "  Status: %d", event->connect.status);
        ESP_LOGI(TAG, "  Connection handle: %d", event->connect.conn_handle);
        
        if (event->connect.status == 0) {
            ESP_LOGI(TAG, "✅ FINAL CONNECTION ESTABLISHED SUCCESSFULLY");
            current_conn_handle = event->connect.conn_handle;
            current_state = BLE_STATE_CONNECTED;
            ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
            
            // Find the selected device and update its connection handle
            struct ble_gap_conn_desc desc;
            int rc = ble_gap_conn_find(event->connect.conn_handle, &desc);
            if (rc == 0) {
                char addr_str[18];
                addr_to_string(&desc.peer_id_addr, addr_str, sizeof(addr_str));
                ESP_LOGI(TAG, "  📍 Connected to: %s", addr_str);
                
                for (int i = 0; i < discovered_count; i++) {
                    if (memcmp(&discovered_devices[i].addr.val, desc.peer_id_addr.val, 6) == 0 &&
                        discovered_devices[i].addr.type == desc.peer_id_addr.type &&
                        discovered_devices[i].is_elm327) {
                        
                        discovered_devices[i].conn_handle = event->connect.conn_handle;
                        ESP_LOGI(TAG, "✅ FINAL CONNECTION TO ELM327 DEVICE ESTABLISHED");
                        ESP_LOGI(TAG, "  📱 Device: '%s'", discovered_devices[i].name);
                        ESP_LOGI(TAG, "  📍 Address: %s", addr_str);
                        ESP_LOGI(TAG, "  🔢 Connection handle: %d", event->connect.conn_handle);
                        
                        // Update UI
                        ble_debug_elm327_connected(discovered_devices[i].name, addr_str);
                        
                        // Now initialize the ELM327 device for actual use
                        ESP_LOGI(TAG, "🚀 Initializing ELM327 for operational use...");
                        elm327_connect_final(&discovered_devices[i]);
                        break;
                    }
                }
            } else {
                ESP_LOGW(TAG, "⚠️ Could not get connection descriptor for final connection");
            }
        } else {
            ESP_LOGE(TAG, "❌ FINAL CONNECTION FAILED");
            ESP_LOGE(TAG, "  Status: %d", event->connect.status);
            ESP_LOGI(TAG, "🔄 Restarting entire scan sequence...");
            
            ble_debug_error("Final connection failed");
            
            // Restart the whole process
            discovered_count = 0;
            current_test_device = 0;
            current_state = BLE_STATE_SCANNING;
            ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
            
            ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                         gap_event_handler, NULL);
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(TAG, "💔 FINAL ELM327 CONNECTION LOST");
        ESP_LOGW(TAG, "  Connection handle: %d", event->disconnect.conn.conn_handle);
        ESP_LOGW(TAG, "  Reason: %d", event->disconnect.reason);
        ESP_LOGW(TAG, "🔄 Restarting scan sequence...");
        
        current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        current_state = BLE_STATE_SCANNING;
        ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
        
        // Reset and restart scanning
        discovered_count = 0;
        current_test_device = 0;
        elm327_disconnect();
        
        ble_debug_error("ELM327 disconnected, restarting...");
        
        ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                     gap_event_handler, NULL);
        break;

    case BLE_GAP_EVENT_NOTIFY_RX:
        ESP_LOGI(TAG, "📢 ELM327 NOTIFICATION RECEIVED");
        ESP_LOGI(TAG, "  Connection handle: %d", event->notify_rx.conn_handle);
        ESP_LOGI(TAG, "  Attribute handle: %d", event->notify_rx.attr_handle);
        ESP_LOGI(TAG, "  Data length: %d bytes", OS_MBUF_PKTLEN(event->notify_rx.om));
        
        // Forward to ELM327 module for OBD2 responses
        elm327_handle_notification(event->notify_rx.conn_handle, 
                                  event->notify_rx.attr_handle,
                                  event->notify_rx.om);
        break;

    default:
        ESP_LOGI(TAG, "📡 Other final GAP event: %d", event->type);
        break;
    }
    return 0;
}

// BLE stack synchronization callback
void on_ble_sync(void) {
    ESP_LOGI(TAG, "[INIT] BLE STACK SYNCHRONIZED");
    ESP_LOGI(TAG, "  Stack is ready for operations");
    
    current_state = BLE_STATE_SCANNING;
    discovered_count = 0;
    current_test_device = 0;
    connection_retry_count = 0;
    
    ESP_LOGI(TAG, "  State changed to: %s", get_state_name(current_state));
    ESP_LOGI(TAG, "  Scan parameters:");
    ESP_LOGI(TAG, "    Duration: %d ms", SCAN_DURATION_MS);
    ESP_LOGI(TAG, "    Interval: %.2f ms", scan_params.itvl * 0.625);
    ESP_LOGI(TAG, "    Window: %.2f ms", scan_params.window * 0.625);
    ESP_LOGI(TAG, "    Filter duplicates: %s", scan_params.filter_duplicates ? "YES" : "NO");
    
    ble_debug_device_found("Starting BLE scan...");
    
    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                          gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "[ERR] Failed to start scanning");
        ESP_LOGE(TAG, "  Error code: %d", rc);
        ble_debug_error("Failed to start scan");
        return;
    }
    
    ESP_LOGI(TAG, "[OK] BLE SCANNING STARTED");
    ESP_LOGI(TAG, "  Looking for ELM327 devices...");
}

// BLE stack reset callback
void on_ble_reset(int reason) {
    ESP_LOGE(TAG, "[RESET] BLE STACK RESET");
    ESP_LOGE(TAG, "  Reason: %d", reason);
    ESP_LOGE(TAG, "  Current state: %s", get_state_name(current_state));
    
    current_state = BLE_STATE_IDLE;
    current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    connection_retry_count = 0;
    
    ESP_LOGE(TAG, "  State changed to: %s", get_state_name(current_state));
    ESP_LOGE(TAG, "  All connections lost");
    ESP_LOGE(TAG, "  Stack will reinitialize automatically");
    
    ble_debug_error("BLE stack reset");
}

// NimBLE host task
void nimble_host_task(void *param) {
    ESP_LOGI(TAG, "[TASK] NIMBLE HOST TASK STARTING");
    nimble_port_run();
    ESP_LOGI(TAG, "[TASK] NIMBLE HOST TASK ENDING");
    nimble_port_freertos_deinit();
}

esp_err_t ble_init(void) {
    ESP_LOGI(TAG, "[INIT] INITIALIZING BLE MODULE");
    
    // Initialize response queue for ELM327 communication
    response_queue = xQueueCreate(10, sizeof(char*));
    if (!response_queue) {
        ESP_LOGE(TAG, "[ERR] Failed to create response queue");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "[OK] Response queue created");
    
    // Initialize Bluetooth controller and HCI
    esp_err_t ret;
    ESP_LOGI(TAG, "[CONFIG] Releasing classic BT memory...");
    ret = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "[ERR] Failed to release memory for classic BT: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "[OK] Classic BT memory released");

    ESP_LOGI(TAG, "[CONFIG] Initializing NimBLE port...");
    ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "[ERR] Failed to initialize NimBLE port: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "[OK] NimBLE port initialized");

    ESP_LOGI(TAG, "[CONFIG] Initializing NimBLE HCI...");
    ret = esp_nimble_hci_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "[ERR] Failed to initialize NimBLE HCI: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "[OK] NimBLE HCI initialized");
    
    // Configure host
    ESP_LOGI(TAG, "[CONFIG] Configuring BLE host...");
    ble_hs_cfg.sync_cb = on_ble_sync;
    ble_hs_cfg.reset_cb = on_ble_reset;
    ESP_LOGI(TAG, "[OK] BLE host configured");
    
    // Initialize GAP service
    ESP_LOGI(TAG, "[CONFIG] Initializing GAP service...");
    ble_svc_gap_init();
    ESP_LOGI(TAG, "[OK] GAP service initialized");
    
    ESP_LOGI(TAG, "[CONFIG] Setting device name...");
    int rc = ble_svc_gap_device_name_set("ESP32-OBD2-Scanner");
    if (rc != 0) {
        ESP_LOGE(TAG, "[ERR] Failed to set device name, error: %d", rc);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "[OK] Device name set to 'ESP32-OBD2-Scanner'");
    
    // Start BLE host task
    ESP_LOGI(TAG, "[CONFIG] Starting NimBLE host task...");
    nimble_port_freertos_init(nimble_host_task);
    ESP_LOGI(TAG, "[OK] NimBLE host task started");
    
    ESP_LOGI(TAG, "[SUCCESS] BLE MODULE INITIALIZATION COMPLETE");
    return ESP_OK;
}

bool ble_is_connected(void) {
    bool connected = (current_conn_handle != BLE_HS_CONN_HANDLE_NONE && current_state == BLE_STATE_CONNECTED);
    ESP_LOGD(TAG, "🔗 Connection status check: %s (handle=%d, state=%s)", 
             connected ? "CONNECTED" : "NOT CONNECTED", 
             current_conn_handle, get_state_name(current_state));
    return connected;
}

esp_err_t ble_write_characteristic(uint16_t conn_handle, uint16_t char_handle, 
                                  const uint8_t *data, uint16_t len) {
    ESP_LOGI(TAG, "✍️ WRITING CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  Data length: %d bytes", len);
    
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGE(TAG, "❌ Invalid connection handle");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Log data being written (first 32 bytes for debugging)
    ESP_LOGI(TAG, "  Data to write:");
    for (int i = 0; i < len && i < 32; i++) {
        if (i % 16 == 0) ESP_LOGI(TAG, "    %04x:", i);
        printf(" %02x", data[i]);
        if (i % 16 == 15) printf("\n");
    }
    if (len % 16 != 0) printf("\n");
    
    int rc = ble_gattc_write_no_rsp_flat(conn_handle, char_handle, data, len);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to write characteristic: %d", rc);
        return ESP_FAIL;
    }
    
    ESP_LOGI(TAG, "✅ Characteristic write successful");
    return ESP_OK;
}

esp_err_t ble_read_characteristic(uint16_t conn_handle, uint16_t char_handle) {
    ESP_LOGI(TAG, "📖 READING CHARACTERISTIC");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGE(TAG, "❌ Invalid connection handle");
        return ESP_ERR_INVALID_STATE;
    }
    
    int rc = ble_gattc_read(conn_handle, char_handle, elm327_read_callback, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to read characteristic: %d", rc);
        return ESP_FAIL;
    }
    
    ESP_LOGI(TAG, "✅ Characteristic read initiated");
    return ESP_OK;
}

// CRITICAL FIX: Use write WITH response for CCCD (required by most real ELM327 devices)
esp_err_t ble_enable_notifications(uint16_t conn_handle, uint16_t char_handle) {
    ESP_LOGI(TAG, "📢 ENABLING NOTIFICATIONS");
    ESP_LOGI(TAG, "  Connection handle: %d", conn_handle);
    ESP_LOGI(TAG, "  Characteristic handle: %d", char_handle);
    
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGE(TAG, "❌ Invalid connection handle");
        return ESP_ERR_INVALID_STATE;
    }
    
    uint8_t notify_enable[2] = {0x01, 0x00}; // Enable notifications
    uint16_t cccd_handle = char_handle + 1;
    
    ESP_LOGI(TAG, "📝 CCCD Configuration:");
    ESP_LOGI(TAG, "  Target characteristic handle: %d", char_handle);
    ESP_LOGI(TAG, "  CCCD handle (calculated): %d", cccd_handle);
    ESP_LOGI(TAG, "  CCCD value: [0x%02x, 0x%02x]", notify_enable[0], notify_enable[1]);
    
    // CRITICAL FIX: Use write WITH response for CCCD (required by most real ELM327 devices)
    ESP_LOGI(TAG, "🔧 Attempting CCCD write with response...");
    int rc = ble_gattc_write_flat(conn_handle, cccd_handle, 
                                 notify_enable, sizeof(notify_enable),
                                 NULL, NULL);  // No callback needed for CCCD
    
    if (rc == 0) {
        ESP_LOGI(TAG, "✅ CCCD written successfully with write-with-response");
        ESP_LOGI(TAG, "⏳ Waiting 200ms for device to process CCCD...");
        
        // Give the device time to process the CCCD write
        vTaskDelay(pdMS_TO_TICKS(200));
        return ESP_OK;
    } else {
        ESP_LOGW(TAG, "⚠️ CCCD write-with-response failed (rc=%d)", rc);
        ESP_LOGW(TAG, "🔧 Trying write-no-response fallback...");
        
        // FALLBACK: Try write without response
        rc = ble_gattc_write_no_rsp_flat(conn_handle, cccd_handle, 
                                        notify_enable, sizeof(notify_enable));
        if (rc == 0) {
            ESP_LOGI(TAG, "✅ CCCD written with write-no-response fallback");
            ESP_LOGI(TAG, "⏳ Waiting 200ms for device to process CCCD...");
            vTaskDelay(pdMS_TO_TICKS(200));
            return ESP_OK;
        } else {
            ESP_LOGE(TAG, "❌ Both CCCD write methods failed: %d", rc);
            ESP_LOGE(TAG, "  This device may not support notifications");
            ESP_LOGE(TAG, "  or the CCCD handle calculation is incorrect");
            return ESP_FAIL;
        }
    }
}


void ble_set_elm327_validated(uint16_t conn_handle, bool is_elm327) {
    ESP_LOGI(TAG, "✅ ELM327 VALIDATION RESULT");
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
    
    // Continue with device validation process if ELM327 found
    if (is_elm327) {
        ESP_LOGI(TAG, "🎉 ELM327 DEVICE VALIDATED - proceeding with connection");
        // Set state to testing - will be handled by BLE module
        ESP_LOGI(TAG, "  Device validation successful");
    } else {
        ESP_LOGW(TAG, "❌ Device failed ELM327 validation - will try next device");
        // BLE module will handle moving to next device
    }
}

void ble_extract_characteristics_for_elm327(uint16_t conn_handle, 
                                           uint16_t* write_handles, int* write_count,
                                           uint16_t* notify_handles, int* notify_count,
                                           uint16_t* read_handles, int* read_count) {
    ESP_LOGI(TAG, "🔍 EXTRACTING CHARACTERISTICS FOR ELM327 SMART DETECTION");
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
    
    ESP_LOGI(TAG, "📋 AVAILABLE CHARACTERISTICS:");
    
    // Extract primary characteristics (preferred)
    if (device->primary_write_handle > 0) {
        write_handles[(*write_count)++] = device->primary_write_handle;
        ESP_LOGI(TAG, "  ✍️ Primary write: handle %d", device->primary_write_handle);
    }
    
    if (device->primary_notify_handle > 0) {
        notify_handles[(*notify_count)++] = device->primary_notify_handle;
        ESP_LOGI(TAG, "  📢 Primary notify: handle %d", device->primary_notify_handle);
    }
    
    if (device->primary_read_handle > 0) {
        read_handles[(*read_count)++] = device->primary_read_handle;
        ESP_LOGI(TAG, "  📖 Primary read: handle %d", device->primary_read_handle);
    }
    
    // Add fallback characteristics if different from primary
    if (device->fallback_write_handle > 0 && 
        device->fallback_write_handle != device->primary_write_handle) {
        write_handles[(*write_count)++] = device->fallback_write_handle;
        ESP_LOGI(TAG, "  ✍️ Fallback write: handle %d", device->fallback_write_handle);
    }
    
    if (device->fallback_notify_handle > 0 && 
        device->fallback_notify_handle != device->primary_notify_handle) {
        notify_handles[(*notify_count)++] = device->fallback_notify_handle;
        ESP_LOGI(TAG, "  📢 Fallback notify: handle %d", device->fallback_notify_handle);
    }
    
    if (device->fallback_read_handle > 0 && 
        device->fallback_read_handle != device->primary_read_handle) {
        read_handles[(*read_count)++] = device->fallback_read_handle;
        ESP_LOGI(TAG, "  📖 Fallback read: handle %d", device->fallback_read_handle);
    }
    
    ESP_LOGI(TAG, "📊 EXTRACTION SUMMARY:");
    ESP_LOGI(TAG, "  Write handles: %d", *write_count);
    ESP_LOGI(TAG, "  Notify handles: %d", *notify_count);
    ESP_LOGI(TAG, "  Read handles: %d", *read_count);
}