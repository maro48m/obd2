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

// BALANCED: Close to original parameters that work with emulator
static struct ble_gap_conn_params conn_params = {
    .scan_itvl = BLE_GAP_SCAN_ITVL_MS(100),     // Back to original-ish values
    .scan_window = BLE_GAP_SCAN_WIN_MS(50),
    .itvl_min = BLE_GAP_CONN_ITVL_MS(40),       // Original range but slightly wider
    .itvl_max = BLE_GAP_CONN_ITVL_MS(80),
    .latency = 0,                                
    .supervision_timeout = BLE_GAP_SUPERVISION_TIMEOUT_MS(500), // Back to shorter timeout
    .min_ce_len = 0,
    .max_ce_len = 0
};

// BALANCED: Close to original scan parameters
static struct ble_gap_disc_params scan_params = {
    .itvl = BLE_GAP_SCAN_ITVL_MS(100),          // Back to original values
    .window = BLE_GAP_SCAN_WIN_MS(50),
    .filter_policy = BLE_HCI_SCAN_FILT_NO_WL,
    .limited = 0,
    .passive = 0,
    .filter_duplicates = 1,
};

// Forward declarations
void process_next_service_discovery(uint16_t conn_handle);

// Sequential characteristic discovery processor
void process_next_service_discovery(uint16_t conn_handle) {
    // Check if we've processed all services
    if (current_service_discovery >= service_queue_count) {
        ESP_LOGI(TAG, "All characteristic discoveries complete");
        
        // Now select the BEST handles using priority system
        for (int i = 0; i < discovered_count; i++) {
            if (discovered_devices[i].conn_handle == conn_handle) {
                discovered_device_t *device = &discovered_devices[i];
                
                // SMART HANDLE SELECTION: Primary first, fallback second
                uint16_t final_write = (device->primary_write_handle != 0) ? 
                                      device->primary_write_handle : device->fallback_write_handle;
                uint16_t final_notify = (device->primary_notify_handle != 0) ? 
                                       device->primary_notify_handle : device->fallback_notify_handle;
                uint16_t final_read = (device->primary_read_handle != 0) ? 
                                     device->primary_read_handle : device->fallback_read_handle;
                
                ESP_LOGI(TAG, "=== FINAL HANDLE SELECTION ===");
                ESP_LOGI(TAG, "Primary handles: write=%d, notify=%d, read=%d", 
                         device->primary_write_handle, device->primary_notify_handle, device->primary_read_handle);
                ESP_LOGI(TAG, "Fallback handles: write=%d, notify=%d, read=%d", 
                         device->fallback_write_handle, device->fallback_notify_handle, device->fallback_read_handle);
                ESP_LOGI(TAG, "SELECTED handles: write=%d, notify=%d, read=%d", 
                         final_write, final_notify, final_read);
                
                // Update device with final selections (maintain legacy interface)
                device->write_char_handle = final_write;
                device->notify_char_handle = final_notify;
                device->read_char_handle = final_read;
                
                if (final_write > 0) {
                    ESP_LOGI(TAG, "Device has write capability - testing with ATI command");
                    elm327_test_device(conn_handle, device);
                } else {
                    ESP_LOGW(TAG, "Device has no write characteristic - skipping");
                    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
                }
                break;
            }
        }
        return;
    }
    
    // Start discovery for current service
    service_queue_t *service = &service_queue[current_service_discovery];
    
    ESP_LOGI(TAG, "Discovering characteristics for service %d/%d: %s", 
             current_service_discovery + 1, service_queue_count, service->uuid_str);
    ESP_LOGI(TAG, "  Handle range: %d-%d", service->start_handle, service->end_handle);
    
    int rc = ble_gattc_disc_all_chrs(conn_handle, 
                                    service->start_handle, 
                                    service->end_handle, 
                                    gatt_disc_chr_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to start characteristic discovery: %d", rc);
        
        // Mark as discovered (failed) and move to next
        service->discovered = true;
        current_service_discovery++;
        
        // Schedule next discovery with a small delay
        vTaskDelay(pdMS_TO_TICKS(100));
        process_next_service_discovery(conn_handle);
    }
}

// UPDATED: Service-aware characteristic discovery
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
        ESP_LOGE(TAG, "Device not found in discovered list");
        return 0;
    }
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&chr->uuid.u, uuid_str);
        ESP_LOGI(TAG, "Found characteristic: UUID=%s, handle=%d, properties=0x%02x", 
                 uuid_str, chr->val_handle, chr->properties);
        
        // Determine if this characteristic is from the main service
        bool is_from_main_service = (chr->val_handle >= device->main_service_start && 
                                    chr->val_handle <= device->main_service_end);
        
        // Priority 1: Characteristics from the main service (likely ELM327/UART service)
        if (is_from_main_service) {
            ESP_LOGI(TAG, "  >> FROM MAIN SERVICE - HIGH PRIORITY");
            
            // Save write capability (prioritize WriteNoRsp, then Write)
            if (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) {
                device->primary_write_handle = chr->val_handle;
                ESP_LOGI(TAG, "  *** PRIMARY WRITE (NO_RSP): handle=%d ***", chr->val_handle);
            } else if ((chr->properties & BLE_GATT_CHR_PROP_WRITE) && 
                       device->primary_write_handle == 0) {
                device->primary_write_handle = chr->val_handle;
                ESP_LOGI(TAG, "  *** PRIMARY WRITE: handle=%d ***", chr->val_handle);
            }
            
            // Save notify capability
            if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) {
                device->primary_notify_handle = chr->val_handle;
                ESP_LOGI(TAG, "  *** PRIMARY NOTIFY: handle=%d ***", chr->val_handle);
            }
            
            // Save read capability
            if (chr->properties & BLE_GATT_CHR_PROP_READ) {
                device->primary_read_handle = chr->val_handle;
                ESP_LOGI(TAG, "  *** PRIMARY READ: handle=%d ***", chr->val_handle);
            }
        } else {
            ESP_LOGI(TAG, "  >> FROM GENERIC SERVICE - LOW PRIORITY");
            
            // Priority 2: Fallback characteristics (only if primary not found)
            if ((chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) && 
                device->fallback_write_handle == 0) {
                device->fallback_write_handle = chr->val_handle;
                ESP_LOGI(TAG, "  *** FALLBACK WRITE (NO_RSP): handle=%d ***", chr->val_handle);
            } else if ((chr->properties & BLE_GATT_CHR_PROP_WRITE) && 
                       device->fallback_write_handle == 0) {
                device->fallback_write_handle = chr->val_handle;
                ESP_LOGI(TAG, "  *** FALLBACK WRITE: handle=%d ***", chr->val_handle);
            }
            
            if ((chr->properties & BLE_GATT_CHR_PROP_NOTIFY) && 
                device->fallback_notify_handle == 0) {
                device->fallback_notify_handle = chr->val_handle;
                ESP_LOGI(TAG, "  *** FALLBACK NOTIFY: handle=%d ***", chr->val_handle);
            }
            
            if ((chr->properties & BLE_GATT_CHR_PROP_READ) && 
                device->fallback_read_handle == 0) {
                device->fallback_read_handle = chr->val_handle;
                ESP_LOGI(TAG, "  *** FALLBACK READ: handle=%d ***", chr->val_handle);
            }
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "Characteristic discovery complete for service %d", current_service_discovery);
        
        // Mark current service as discovered
        if (current_service_discovery < service_queue_count) {
            service_queue[current_service_discovery].discovered = true;
        }
        
        // Move to next service
        current_service_discovery++;
        process_next_service_discovery(conn_handle);
        
    } else {
        ESP_LOGE(TAG, "Characteristic discovery error: status=%d", error->status);
        
        // Mark current service as discovered (even with error)
        if (current_service_discovery < service_queue_count) {
            service_queue[current_service_discovery].discovered = true;
        }
        
        // Move to next service
        current_service_discovery++;
        process_next_service_discovery(conn_handle);
    }
    
    return 0;
}

// UPDATED: Service discovery with main service detection
int gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                     const struct ble_gatt_svc *service, void *arg) {
    if (error->status == 0) {
        if (service_queue_count < MAX_SERVICES) {
            service_queue_t *svc_info = &service_queue[service_queue_count];
            
            // Store service information - USE ORIGINAL HANDLE RANGE (NO LIMITATIONS!)
            svc_info->start_handle = service->start_handle;
            svc_info->end_handle = service->end_handle;  // CRITICAL: No artificial range limits
            svc_info->discovered = false;
            svc_info->is_elm327_service = false;
            
            ble_uuid_to_str(&service->uuid.u, svc_info->uuid_str);
            
            ESP_LOGI(TAG, "Found service: UUID=%s, handle=%d-%d", 
                     svc_info->uuid_str, svc_info->start_handle, svc_info->end_handle);
            
            // Identify main service using HEURISTICS, not hardcoded UUIDs
            bool is_main_service = false;
            
            // Heuristic 1: ELM327 FFF0 service (exact match)
            if (strstr(svc_info->uuid_str, "fff0") != NULL || strstr(svc_info->uuid_str, "FFF0") != NULL) {
                is_main_service = true;
                ESP_LOGI(TAG, "  >> MAIN SERVICE (ELM327 FFF0 Service)");
            }
            // Heuristic 2: Custom 128-bit UUID (likely ELM327/UART service)
            else if (strlen(svc_info->uuid_str) > 10) {  // 128-bit UUID
                is_main_service = true;
                ESP_LOGI(TAG, "  >> MAIN SERVICE (Custom 128-bit UUID)");
            }
            // Heuristic 2: Large handle range (lots of characteristics)
            else if ((svc_info->end_handle - svc_info->start_handle) > 10) {
                is_main_service = true;
                ESP_LOGI(TAG, "  >> MAIN SERVICE (Large handle range)");
            }
            // Heuristic 3: Nordic UART service pattern
            else if (strstr(svc_info->uuid_str, "6e40") != NULL) {
                is_main_service = true;
                ESP_LOGI(TAG, "  >> MAIN SERVICE (Nordic UART pattern)");
            }
            else {
                ESP_LOGI(TAG, "  >> GENERIC SERVICE");
            }
            
            if (is_main_service) {
                svc_info->is_elm327_service = true;
                
                // Update device with main service info
                for (int i = 0; i < discovered_count; i++) {
                    if (discovered_devices[i].conn_handle == conn_handle) {
                        discovered_devices[i].main_service_found = true;
                        discovered_devices[i].main_service_start = svc_info->start_handle;
                        discovered_devices[i].main_service_end = svc_info->end_handle;
                        ESP_LOGI(TAG, "  >> Device %d: Main service range %d-%d", 
                                 i, svc_info->start_handle, svc_info->end_handle);
                        break;
                    }
                }
            }
            
            service_queue_count++;
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "=== ALL SERVICES DISCOVERED ===");
        ESP_LOGI(TAG, "Found %d services total", service_queue_count);
        
        all_services_found = true;
        
        if (service_queue_count > 0) {
            ESP_LOGI(TAG, "Starting SEQUENTIAL characteristic discovery...");
            current_service_discovery = 0;
            process_next_service_discovery(conn_handle);
        } else {
            ESP_LOGI(TAG, "No services found, disconnecting...");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    } else {
        ESP_LOGE(TAG, "Service discovery error: status=%d", error->status);
    }
    
    return 0;
}

void start_gatt_discovery(uint16_t conn_handle) {
    // Find the device in our list
    discovered_device_t *device = NULL;
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            device = &discovered_devices[i];
            break;
        }
    }
    
    if (!device) {
        ESP_LOGE(TAG, "Device not found in discovered list");
        return;
    }
    
    // Reset discovery state
    service_queue_count = 0;
    current_service_discovery = 0;
    all_services_found = false;
    memset(service_queue, 0, sizeof(service_queue));
    
    current_state = BLE_STATE_DISCOVERING_SERVICES;
    ESP_LOGI(TAG, "Starting GATT service discovery");
    
    int rc = ble_gattc_disc_all_svcs(conn_handle, gatt_disc_svc_cb, device);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to discover services: %d", rc);
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}

// UPDATED: Connection function with retry mechanism
void test_next_device(void) {
    if (current_test_device >= discovered_count) {
        ESP_LOGI(TAG, "All %d devices tested, selecting best ELM327", discovered_count);
        select_best_elm327_device();
        return;
    }
    
    discovered_device_t *device = &discovered_devices[current_test_device];
    current_test_device++;
    
    ESP_LOGI(TAG, "=== CONNECTING TO DEVICE %d/%d ===", 
             current_test_device, discovered_count);
    ESP_LOGI(TAG, "Address: %02x:%02x:%02x:%02x:%02x:%02x", 
             device->addr.val[5], device->addr.val[4], device->addr.val[3],
             device->addr.val[2], device->addr.val[1], device->addr.val[0]);
    ESP_LOGI(TAG, "RSSI: %d dBm", device->rssi);
    ESP_LOGI(TAG, "Name: Unknown");
    
    current_state = BLE_STATE_CONNECTING;
    
    // BALANCED: Use moderate connection parameters that work with both devices
    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &device->addr, 
                            30000,  // 30 second timeout - compromise
                            &conn_params, // Use balanced connection parameters
                            gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to connect to device: %d", rc);
        test_next_device(); // Try next device
    } else {
        ESP_LOGI(TAG, "Connection attempt initiated...");
    }
}

// UPDATED: Final connection with even more conservative settings
void select_best_elm327_device(void) {
    discovered_device_t *best_device = NULL;
    int8_t best_rssi = -127;
    
    ESP_LOGI(TAG, "All %d devices tested, selecting best ELM327", discovered_count);
    
    // Find ELM327 device with best signal strength
    for (int i = 0; i < discovered_count; i++) {
        ESP_LOGI(TAG, "Device %d: ELM327=%s, RSSI=%d", i, 
                 discovered_devices[i].is_elm327 ? "YES" : "NO", 
                 discovered_devices[i].rssi);
        
        if (discovered_devices[i].is_elm327 && discovered_devices[i].rssi > best_rssi) {
            best_device = &discovered_devices[i];
            best_rssi = discovered_devices[i].rssi;
        }
    }
    
    // AGGRESSIVE: If no confirmed ELM327 found, try the best signal device anyway
    if (!best_device && discovered_count > 0) {
        ESP_LOGW(TAG, "=== AGGRESSIVE DEVICE SELECTION ===");
        ESP_LOGW(TAG, "No confirmed ELM327 found, checking potential devices...");
        
        for (int i = 0; i < discovered_count; i++) {
            if (discovered_devices[i].rssi > -80) { // Strong signal threshold
                ESP_LOGW(TAG, "Device has strong signal (%d dBm), worth testing", discovered_devices[i].rssi);
                ESP_LOGW(TAG, "Device %d () might be ELM327", i);
                if (discovered_devices[i].rssi > best_rssi) {
                    best_device = &discovered_devices[i];
                    best_rssi = discovered_devices[i].rssi;
                }
            }
        }
    }
    
    if (best_device) {
        ESP_LOGI(TAG, "Selected device 'Unknown' with RSSI %d from %d candidates", best_rssi, discovered_count);
        
        // Wait longer to ensure previous connection is fully cleaned up
        vTaskDelay(pdMS_TO_TICKS(3000)); // Increased from 2000ms
        
        ESP_LOGI(TAG, "Connecting for final use...");
        current_state = BLE_STATE_CONNECTING;
        
        // BALANCED: Slightly more conservative final connection parameters
        struct ble_gap_conn_params final_conn_params = {
            .scan_itvl = BLE_GAP_SCAN_ITVL_MS(100),     // Same as regular params
            .scan_window = BLE_GAP_SCAN_WIN_MS(50),
            .itvl_min = BLE_GAP_CONN_ITVL_MS(40),       // Slightly wider for final connection
            .itvl_max = BLE_GAP_CONN_ITVL_MS(100),
            .latency = 0,
            .supervision_timeout = BLE_GAP_SUPERVISION_TIMEOUT_MS(1000), // Slightly longer for final
            .min_ce_len = 0,
            .max_ce_len = 0
        };
        
        int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &best_device->addr, 
                                40000, // 40 second timeout for final connection
                                &final_conn_params,
                                gap_event_handler_final, NULL);
        if (rc != 0) {
            ESP_LOGE(TAG, "Failed to connect to best ELM327 device: %d", rc);
            current_state = BLE_STATE_IDLE;
        }
    } else {
        ESP_LOGW(TAG, "No ELM327 devices found, restarting scan in 5 seconds...");
        
        vTaskDelay(pdMS_TO_TICKS(5000));
        
        discovered_count = 0;
        current_test_device = 0;
        current_state = BLE_STATE_SCANNING;
        ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                     gap_event_handler, NULL);
    }
}

// GAP event handler (for scanning and testing)
int gap_event_handler(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
    case BLE_GAP_EVENT_DISC:
        if (current_state == BLE_STATE_SCANNING && discovered_count < MAX_DISCOVERED_DEVICES) {
            // Check if we already discovered this device
            bool already_found = false;
            for (int i = 0; i < discovered_count; i++) {
                if (memcmp(&discovered_devices[i].addr.val, event->disc.addr.val, 6) == 0 &&
                    discovered_devices[i].addr.type == event->disc.addr.type) {
                    // Update RSSI if this is a better signal
                    if (event->disc.rssi > discovered_devices[i].rssi) {
                        discovered_devices[i].rssi = event->disc.rssi;
                        ESP_LOGI(TAG, "Updated RSSI for device %d: %d", i, event->disc.rssi);
                    }
                    already_found = true;
                    break;
                }
            }
            
            if (!already_found) {
                // Add new device to our list
                discovered_device_t *device = &discovered_devices[discovered_count];
                memcpy(&device->addr, &event->disc.addr, sizeof(ble_addr_t));
                device->rssi = event->disc.rssi;
                device->is_elm327 = false;
                device->conn_handle = BLE_HS_CONN_HANDLE_NONE;
                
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
                
                ESP_LOGI(TAG, "=== DEVICE DISCOVERED [%d] ===", discovered_count);
                ESP_LOGI(TAG, "Address: %02x:%02x:%02x:%02x:%02x:%02x",
                         event->disc.addr.val[5], event->disc.addr.val[4],
                         event->disc.addr.val[3], event->disc.addr.val[2],
                         event->disc.addr.val[1], event->disc.addr.val[0]);
                ESP_LOGI(TAG, "RSSI: %d dBm", event->disc.rssi);
                ESP_LOGI(TAG, "Name: Unknown");
                
                // Print device name if available
                if (event->disc.length_data > 0) {
                    const uint8_t *data = event->disc.data;
                    uint8_t len = event->disc.length_data;
                    
                    for (int i = 0; i < len; ) {
                        uint8_t field_len = data[i];
                        uint8_t field_type = data[i + 1];
                        
                        if (field_type == BLE_HS_ADV_TYPE_COMP_NAME || 
                            field_type == BLE_HS_ADV_TYPE_INCOMP_NAME) {
                            char name[32] = {0};
                            int name_len = field_len - 1;
                            if (name_len > 31) name_len = 31;
                            memcpy(name, &data[i + 2], name_len);
                            ESP_LOGI(TAG, "  Name: %s", name);
                            break;
                        }
                        i += field_len + 1;
                    }
                }
            }
        }
        break;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        if (current_state == BLE_STATE_SCANNING) {
            ESP_LOGI(TAG, "=== SCAN COMPLETE ===");
            ESP_LOGI(TAG, "Total devices found: %d", discovered_count);
            ESP_LOGI(TAG, "Starting device testing sequence...");
            
            if (discovered_count > 0) {
                current_test_device = 0;
                test_next_device();
            } else {
                ESP_LOGW(TAG, "No devices found, restarting scan...");
                discovered_count = 0;
                current_test_device = 0;
                current_state = BLE_STATE_SCANNING;
                ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                             gap_event_handler, NULL);
            }
        }
        break;

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            ESP_LOGI(TAG, "Connected to device, conn_handle=%d", event->connect.conn_handle);
            current_conn_handle = event->connect.conn_handle;
            connection_retry_count = 0; // Reset retry count on success
            
            // Get connection descriptor to find the peer address
            struct ble_gap_conn_desc desc;
            int rc = ble_gap_conn_find(event->connect.conn_handle, &desc);
            if (rc == 0) {
                // Update device with connection handle by finding matching address
                for (int i = 0; i < discovered_count; i++) {
                    if (memcmp(&discovered_devices[i].addr.val, desc.peer_id_addr.val, 6) == 0 &&
                        discovered_devices[i].addr.type == desc.peer_id_addr.type) {
                        discovered_devices[i].conn_handle = event->connect.conn_handle;
                        ESP_LOGI(TAG, "Matched device %d with connection", i);
                        break;
                    }
                }
            }
            
            if (current_state == BLE_STATE_CONNECTING) {
                start_gatt_discovery(event->connect.conn_handle);
            }
        } else {
            ESP_LOGE(TAG, "Connection failed, status=%d (attempt %d/%d)", 
                     event->connect.status, connection_retry_count + 1, MAX_CONNECTION_RETRIES + 1);
            
            if (current_state == BLE_STATE_CONNECTING && connection_retry_count < MAX_CONNECTION_RETRIES) {
                connection_retry_count++;
                ESP_LOGW(TAG, "Retrying connection in 2 seconds... (attempt %d/%d)", 
                         connection_retry_count + 1, MAX_CONNECTION_RETRIES + 1);
                
                vTaskDelay(pdMS_TO_TICKS(2000));
                
                // Retry the same device
                discovered_device_t *device = &discovered_devices[current_test_device - 1];
                int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &device->addr, 
                                        30000, &conn_params, gap_event_handler, NULL);
                if (rc != 0) {
                    ESP_LOGE(TAG, "Retry connection failed: %d", rc);
                    connection_retry_count = 0;
                    test_next_device();
                }
            } else {
                connection_retry_count = 0;
                if (current_state == BLE_STATE_CONNECTING) {
                    test_next_device(); // Try next device
                }
            }
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Disconnected, conn_handle=%d, reason=%d", 
                 event->disconnect.conn.conn_handle, event->disconnect.reason);
        current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        
        if (current_state == BLE_STATE_TESTING_ELM327 || current_state == BLE_STATE_DISCOVERING_SERVICES) {
            // Continue testing next device
            ESP_LOGI(TAG, "Continuing to test next device...");
            test_next_device();
        } else if (current_state == BLE_STATE_CONNECTED) {
            // Lost connection to ELM327, restart scanning
            ESP_LOGW(TAG, "Lost connection to ELM327, restarting scan...");
            discovered_count = 0;
            current_test_device = 0;
            current_state = BLE_STATE_SCANNING;
            ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                         gap_event_handler, NULL);
        }
        break;

    case BLE_GAP_EVENT_NOTIFY_RX:
        ESP_LOGI(TAG, "Notification received, conn_handle=%d, attr_handle=%d, len=%d",
                 event->notify_rx.conn_handle, event->notify_rx.attr_handle,
                 OS_MBUF_PKTLEN(event->notify_rx.om));
        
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
        break;
    }
    return 0;
}

// Final connection event handler (for connecting to selected ELM327)
int gap_event_handler_final(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            ESP_LOGI(TAG, "Final connection established, conn_handle=%d", event->connect.conn_handle);
            current_conn_handle = event->connect.conn_handle;
            current_state = BLE_STATE_CONNECTED;
            
            // Find the selected device and update its connection handle
            struct ble_gap_conn_desc desc;
            int rc = ble_gap_conn_find(event->connect.conn_handle, &desc);
            if (rc == 0) {
                for (int i = 0; i < discovered_count; i++) {
                    if (memcmp(&discovered_devices[i].addr.val, desc.peer_id_addr.val, 6) == 0 &&
                        discovered_devices[i].addr.type == desc.peer_id_addr.type &&
                        discovered_devices[i].is_elm327) {
                        
                        discovered_devices[i].conn_handle = event->connect.conn_handle;
                        ESP_LOGI(TAG, "Final connection to ELM327 device %d established", i);
                        
                        // Now initialize the ELM327 device for actual use
                        elm327_connect_final(&discovered_devices[i]);
                        break;
                    }
                }
            }
        } else {
            ESP_LOGE(TAG, "Final connection failed, status=%d", event->connect.status);
            ESP_LOGI(TAG, "Restarting scan sequence...");
            // Restart the whole process
            discovered_count = 0;
            current_test_device = 0;
            current_state = BLE_STATE_SCANNING;
            ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                         gap_event_handler, NULL);
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Final ELM327 connection lost, restarting scan...");
        current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        current_state = BLE_STATE_SCANNING;
        
        // Reset and restart scanning
        discovered_count = 0;
        current_test_device = 0;
        elm327_disconnect();
        
        ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                     gap_event_handler, NULL);
        break;

    case BLE_GAP_EVENT_NOTIFY_RX:
        // Forward to ELM327 module for OBD2 responses
        elm327_handle_notification(event->notify_rx.conn_handle, 
                                  event->notify_rx.attr_handle,
                                  event->notify_rx.om);
        break;

    default:
        break;
    }
    return 0;
}

// BLE stack synchronization callback
void on_ble_sync(void) {
    ESP_LOGI(TAG, "BLE stack synchronized, starting scan...");
    current_state = BLE_STATE_SCANNING;
    discovered_count = 0;
    current_test_device = 0;
    connection_retry_count = 0;
    
    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                          gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to start scanning, error: %d", rc);
        return;
    }
    
    ESP_LOGI(TAG, "BLE scanning started for %d ms", SCAN_DURATION_MS);
}

// BLE stack reset callback
void on_ble_reset(int reason) {
    ESP_LOGE(TAG, "BLE reset, reason: %d", reason);
    current_state = BLE_STATE_IDLE;
    current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    connection_retry_count = 0;
}

// NimBLE host task
void nimble_host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_init(void) {
    // Initialize response queue for ELM327 communication
    response_queue = xQueueCreate(10, sizeof(char*));
    if (!response_queue) {
        ESP_LOGE(TAG, "Failed to create response queue");
        return ESP_FAIL;
    }
    
    // Initialize Bluetooth controller and HCI
    esp_err_t ret;
    ret = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to release memory for classic BT: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize NimBLE port: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_nimble_hci_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize NimBLE HCI: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Configure host
    ble_hs_cfg.sync_cb = on_ble_sync;
    ble_hs_cfg.reset_cb = on_ble_reset;
    
    // Initialize GAP service
    ble_svc_gap_init();
    
    int rc = ble_svc_gap_device_name_set("ESP32-OBD2-Scanner");
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to set device name, error: %d", rc);
        return ESP_FAIL;
    }
    
    // Start BLE host task
    nimble_port_freertos_init(nimble_host_task);
    
    return ESP_OK;
}

bool ble_is_connected(void) {
    return current_conn_handle != BLE_HS_CONN_HANDLE_NONE && current_state == BLE_STATE_CONNECTED;
}

esp_err_t ble_write_characteristic(uint16_t conn_handle, uint16_t char_handle, 
                                  const uint8_t *data, uint16_t len) {
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return ESP_ERR_INVALID_STATE;
    }
    
    int rc = ble_gattc_write_no_rsp_flat(conn_handle, char_handle, data, len);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to write characteristic: %d", rc);
        return ESP_FAIL;
    }
    
    return ESP_OK;
}

esp_err_t ble_read_characteristic(uint16_t conn_handle, uint16_t char_handle) {
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return ESP_ERR_INVALID_STATE;
    }
    
    int rc = ble_gattc_read(conn_handle, char_handle, elm327_read_callback, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to read characteristic: %d", rc);
        return ESP_FAIL;
    }
    
    return ESP_OK;
}

esp_err_t ble_enable_notifications(uint16_t conn_handle, uint16_t char_handle) {
    if (conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return ESP_ERR_INVALID_STATE;
    }
    
    uint8_t notify_enable[2] = {0x01, 0x00}; // Enable notifications
    int rc = ble_gattc_write_no_rsp_flat(conn_handle, char_handle + 1, 
                                        notify_enable, sizeof(notify_enable));
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to enable notifications: %d", rc);
        return ESP_FAIL;
    }
    
    return ESP_OK;
}

void ble_set_elm327_validated(uint16_t conn_handle, bool is_elm327) {
    // Find device and mark as ELM327
    for (int i = 0; i < discovered_count; i++) {
        if (discovered_devices[i].conn_handle == conn_handle) {
            discovered_devices[i].is_elm327 = is_elm327;
            ESP_LOGI(TAG, "Device %d marked as ELM327: %s", i, is_elm327 ? "YES" : "NO");
            break;
        }
    }
    
    if (is_elm327) {
        // This device is confirmed ELM327 during testing - disconnect and continue testing
        ESP_LOGI(TAG, "ELM327 device found during testing - continuing to test other devices");
        current_state = BLE_STATE_TESTING_ELM327;
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    } else {
        // Not ELM327, disconnect and test next device
        current_state = BLE_STATE_TESTING_ELM327;
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}