#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_nimble_hci.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"
#include "services/gap/ble_svc_gap.h"
#include "esp_bt.h"

#define TAG "BLE_DEBUG"
#define MAX_DEVICES 10
#define SCAN_DURATION_MS 10000
#define MAX_SERVICES 10

// Forward declarations
void debug_connect_next_device(void);
void debug_start_scan(void);
void process_next_service_discovery(void);

typedef struct {
    ble_addr_t addr;
    int8_t rssi;
    char name[32];
    uint16_t conn_handle;
} debug_device_t;

typedef struct {
    uint16_t start_handle;
    uint16_t end_handle;
    char uuid_str[64];
    char type_str[64];
    bool discovered;
} service_info_t;

static debug_device_t devices[MAX_DEVICES];
static int device_count = 0;
static int current_device = 0;
static uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;

// Service discovery state
static service_info_t services[MAX_SERVICES];
static int service_count = 0;
static int current_service_discovery = 0;
static bool all_services_found = false;

// Debug characteristic discovery callback
int debug_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                 const struct ble_gatt_chr *chr, void *arg) {
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&chr->uuid.u, uuid_str);
        ESP_LOGI(TAG, "  📋 CHARACTERISTIC FOUND:");
        ESP_LOGI(TAG, "    UUID: %s", uuid_str);
        ESP_LOGI(TAG, "    Handle: %d", chr->val_handle);
        ESP_LOGI(TAG, "    Properties: 0x%02X", chr->properties);
        
        if (chr->properties & BLE_GATT_CHR_PROP_READ) ESP_LOGI(TAG, "      - READ");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE) ESP_LOGI(TAG, "      - WRITE");
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) ESP_LOGI(TAG, "      - WRITE_NO_RSP");
        if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) ESP_LOGI(TAG, "      - NOTIFY");
        if (chr->properties & BLE_GATT_CHR_PROP_INDICATE) ESP_LOGI(TAG, "      - INDICATE");
        
        // Special highlighting for ELM327 characteristics
        if (strstr(uuid_str, "fff1") != NULL) {
            ESP_LOGI(TAG, "      🎯 ELM327 MAIN CHARACTERISTIC (FFF1)");
        } else if (strstr(uuid_str, "fff2") != NULL) {
            ESP_LOGI(TAG, "      🎯 ELM327 WRITE CHARACTERISTIC (FFF2)");
        } else if (strstr(uuid_str, "fff3") != NULL) {
            ESP_LOGI(TAG, "      🎯 ELM327 READ CHARACTERISTIC (FFF3)");
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "  ✅ Characteristic discovery complete for service %d", current_service_discovery);
        
        // Mark current service as discovered
        if (current_service_discovery < service_count) {
            services[current_service_discovery].discovered = true;
        }
        
        // Move to next service
        current_service_discovery++;
        process_next_service_discovery();
        
    } else {
        ESP_LOGE(TAG, "  ❌ Characteristic discovery error: status=%d", error->status);
        
        // Mark current service as discovered (even with error)
        if (current_service_discovery < service_count) {
            services[current_service_discovery].discovered = true;
        }
        
        // Move to next service
        current_service_discovery++;
        process_next_service_discovery();
    }
    
    return 0;
}

void process_next_service_discovery(void) {
    // Check if we've processed all services
    if (current_service_discovery >= service_count) {
        ESP_LOGI(TAG, "🎉 ALL CHARACTERISTIC DISCOVERIES COMPLETE");
        ESP_LOGI(TAG, "📊 DISCOVERY SUMMARY:");
        
        for (int i = 0; i < service_count; i++) {
            ESP_LOGI(TAG, "  Service %d: %s (%s) - %s", 
                     i, services[i].uuid_str, services[i].type_str,
                     services[i].discovered ? "✅ DISCOVERED" : "❌ FAILED");
        }
        
        ESP_LOGI(TAG, "==================================================");
        ESP_LOGI(TAG, "Disconnecting to test next device...");
        ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return;
    }
    
    // Start discovery for current service
    service_info_t *service = &services[current_service_discovery];
    
    ESP_LOGI(TAG, "🔎 DISCOVERING CHARACTERISTICS for service %d/%d:", 
             current_service_discovery + 1, service_count);
    ESP_LOGI(TAG, "  Service: %s (%s)", service->uuid_str, service->type_str);
    ESP_LOGI(TAG, "  Handle Range: %d-%d", service->start_handle, service->end_handle);
    
    int rc = ble_gattc_disc_all_chrs(current_conn_handle, 
                                    service->start_handle, 
                                    service->end_handle, 
                                    debug_chr_cb, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to start characteristic discovery: %d", rc);
        
        // Mark as discovered (failed) and move to next
        service->discovered = true;
        current_service_discovery++;
        
        // Schedule next discovery with a small delay
        vTaskDelay(pdMS_TO_TICKS(100));
        process_next_service_discovery();
    }
}

// Debug service discovery callback
int debug_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                 const struct ble_gatt_svc *service, void *arg) {
    if (error->status == 0) {
        if (service_count < MAX_SERVICES) {
            service_info_t *svc_info = &services[service_count];
            
            // Store service information
            svc_info->start_handle = service->start_handle;
            svc_info->end_handle = service->end_handle;
            svc_info->discovered = false;
            
            ble_uuid_to_str(&service->uuid.u, svc_info->uuid_str);
            
            ESP_LOGI(TAG, "🔍 SERVICE FOUND [%d]:", service_count + 1);
            ESP_LOGI(TAG, "  UUID: %s", svc_info->uuid_str);
            ESP_LOGI(TAG, "  Handle Range: %d-%d", svc_info->start_handle, svc_info->end_handle);
            
            // Determine service type
            if (strcmp(svc_info->uuid_str, "0x1800") == 0) {
                strcpy(svc_info->type_str, "Generic Access Service");
            } else if (strcmp(svc_info->uuid_str, "0x1801") == 0) {
                strcpy(svc_info->type_str, "Generic Attribute Service");
            } else if (strstr(svc_info->uuid_str, "fff0") != NULL) {
                strcpy(svc_info->type_str, "⭐ ELM327 Service (FFF0) - TARGET");
            } else if (strstr(svc_info->uuid_str, "6e400001") != NULL) {
                strcpy(svc_info->type_str, "Nordic UART Service");
            } else {
                strcpy(svc_info->type_str, "Custom/Unknown Service");
            }
            
            ESP_LOGI(TAG, "  Type: %s", svc_info->type_str);
            
            service_count++;
        }
        
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "🎯 ALL SERVICES DISCOVERED - Found %d services", service_count);
        ESP_LOGI(TAG, "==================================================");
        
        all_services_found = true;
        
        if (service_count > 0) {
            ESP_LOGI(TAG, "🔄 Starting SERIALIZED characteristic discovery...");
            current_service_discovery = 0;
            process_next_service_discovery();
        } else {
            ESP_LOGI(TAG, "❌ No services found, disconnecting...");
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
        
    } else {
        ESP_LOGE(TAG, "❌ Service discovery error: status=%d", error->status);
    }
    
    return 0;
}

// Debug GAP event handler
int debug_gap_handler(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
    case BLE_GAP_EVENT_DISC:
        if (device_count < MAX_DEVICES) {
            // Check if we already found this device
            bool already_found = false;
            for (int i = 0; i < device_count; i++) {
                if (memcmp(&devices[i].addr.val, event->disc.addr.val, 6) == 0 &&
                    devices[i].addr.type == event->disc.addr.type) {
                    // Update RSSI
                    devices[i].rssi = event->disc.rssi;
                    already_found = true;
                    break;
                }
            }
            
            if (!already_found) {
                // Add new device
                memcpy(&devices[device_count].addr, &event->disc.addr, sizeof(ble_addr_t));
                devices[device_count].rssi = event->disc.rssi;
                devices[device_count].conn_handle = BLE_HS_CONN_HANDLE_NONE;
                memset(devices[device_count].name, 0, sizeof(devices[device_count].name));
                
                ESP_LOGI(TAG, "📱 DEVICE DISCOVERED [%d]:", device_count + 1);
                ESP_LOGI(TAG, "  Address: %02x:%02x:%02x:%02x:%02x:%02x",
                         event->disc.addr.val[5], event->disc.addr.val[4],
                         event->disc.addr.val[3], event->disc.addr.val[2],
                         event->disc.addr.val[1], event->disc.addr.val[0]);
                ESP_LOGI(TAG, "  RSSI: %d dBm", event->disc.rssi);
                ESP_LOGI(TAG, "  Address Type: %d", event->disc.addr.type);
                
                // Extract device name from advertising data
                if (event->disc.length_data > 0) {
                    const uint8_t *data = event->disc.data;
                    uint8_t len = event->disc.length_data;
                    
                    for (int i = 0; i < len; ) {
                        uint8_t field_len = data[i];
                        if (field_len == 0) break;
                        
                        uint8_t field_type = data[i + 1];
                        
                        if (field_type == 0x09 || field_type == 0x08) { // Complete or incomplete local name
                            int name_len = field_len - 1;
                            if (name_len > 31) name_len = 31;
                            memcpy(devices[device_count].name, &data[i + 2], name_len);
                            devices[device_count].name[name_len] = '\0';
                            ESP_LOGI(TAG, "  Name: '%s'", devices[device_count].name);
                            break;
                        }
                        i += field_len + 1;
                    }
                }
                
                device_count++;
            }
        }
        break;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        ESP_LOGI(TAG, "🏁 SCAN COMPLETE - Found %d devices", device_count);
        ESP_LOGI(TAG, "==================================================");
        
        if (device_count > 0) {
            current_device = 0;
            debug_connect_next_device();
        } else {
            ESP_LOGW(TAG, "No devices found, restarting scan...");
            debug_start_scan();
        }
        break;

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            current_conn_handle = event->connect.conn_handle;
            
            // Reset discovery state
            service_count = 0;
            current_service_discovery = 0;
            all_services_found = false;
            memset(services, 0, sizeof(services));
            
            ESP_LOGI(TAG, "🔗 CONNECTED to device %d", current_device + 1);
            ESP_LOGI(TAG, "  Connection Handle: %d", current_conn_handle);
            ESP_LOGI(TAG, "==================================================");
            ESP_LOGI(TAG, "🔍 Starting GATT service discovery...");
            
            int rc = ble_gattc_disc_all_svcs(current_conn_handle, debug_svc_cb, NULL);
            if (rc != 0) {
                ESP_LOGE(TAG, "❌ Failed to start service discovery: %d", rc);
                ble_gap_terminate(current_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            }
        } else {
            ESP_LOGE(TAG, "❌ Connection failed, status=%d", event->connect.status);
            debug_connect_next_device();
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "❌ DISCONNECTED from device %d", current_device + 1);
        ESP_LOGI(TAG, "  Reason: %d", event->disconnect.reason);
        current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        
        current_device++;
        debug_connect_next_device();
        break;

    default:
        break;
    }
    return 0;
}

void debug_connect_next_device(void) {
    if (current_device >= device_count) {
        ESP_LOGI(TAG, "🎉 ALL DEVICES TESTED");
        ESP_LOGI(TAG, "==================================================");
        ESP_LOGI(TAG, "Restarting scan in 5 seconds...");
        vTaskDelay(pdMS_TO_TICKS(5000));
        
        // Reset and restart
        device_count = 0;
        current_device = 0;
        debug_start_scan();
        return;
    }
    
    debug_device_t *device = &devices[current_device];
    
    ESP_LOGI(TAG, "🔄 CONNECTING TO DEVICE %d/%d", current_device + 1, device_count);
    ESP_LOGI(TAG, "  Name: '%s'", device->name[0] ? device->name : "Unknown");
    ESP_LOGI(TAG, "  Address: %02x:%02x:%02x:%02x:%02x:%02x",
             device->addr.val[5], device->addr.val[4], device->addr.val[3],
             device->addr.val[2], device->addr.val[1], device->addr.val[0]);
    ESP_LOGI(TAG, "  RSSI: %d dBm", device->rssi);
    
    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &device->addr, 
                            30000, NULL, debug_gap_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to initiate connection: %d", rc);
        current_device++;
        debug_connect_next_device();
    }
}

void debug_start_scan(void) {
    ESP_LOGI(TAG, "🔍 STARTING BLE SCAN");
    ESP_LOGI(TAG, "  Duration: %d ms", SCAN_DURATION_MS);
    ESP_LOGI(TAG, "==================================================");
    
    struct ble_gap_disc_params scan_params = {
        .itvl = BLE_GAP_SCAN_ITVL_MS(100),
        .window = BLE_GAP_SCAN_WIN_MS(50),
        .filter_policy = BLE_HCI_SCAN_FILT_NO_WL,
        .limited = 0,
        .passive = 0,
        .filter_duplicates = 1,
    };
    
    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, SCAN_DURATION_MS, &scan_params,
                          debug_gap_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "❌ Failed to start scanning: %d", rc);
    }
}

void debug_on_sync(void) {
    ESP_LOGI(TAG, "🚀 BLE STACK SYNCHRONIZED");
    ESP_LOGI(TAG, "==================================================");
    debug_start_scan();
}

void debug_on_reset(int reason) {
    ESP_LOGE(TAG, "💥 BLE STACK RESET, reason: %d", reason);
}

void nimble_host_task(void *param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_debug_init(void) {
    ESP_LOGI(TAG, "⚡ INITIALIZING BLE DEBUG TOOL");
    ESP_LOGI(TAG, "==================================================");
    
    esp_err_t ret;
    
    // Release classic BT memory
    ret = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to release memory: %s", esp_err_to_name(ret));
        return ret;
    }

    // Initialize NimBLE port
    ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init NimBLE port: %s", esp_err_to_name(ret));
        return ret;
    }

    // Initialize HCI
    ret = esp_nimble_hci_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init HCI: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Configure host
    ble_hs_cfg.sync_cb = debug_on_sync;
    ble_hs_cfg.reset_cb = debug_on_reset;
    
    // Start host task
    nimble_port_freertos_init(nimble_host_task);
    
    ESP_LOGI(TAG, "✅ BLE DEBUG TOOL INITIALIZED");
    return ESP_OK;
}

void debug_main(void) {
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, "🛠️  BLE DISCOVERY DEBUG TOOL - SERIALIZED VERSION");
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, "Purpose: Debug what ESP32 can discover");
    ESP_LOGI(TAG, "Target: Your real ELM327 structure emulator");
    ESP_LOGI(TAG, "Fix: Serialized characteristic discoveries");
    ESP_LOGI(TAG, "==============================================");
    
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize BLE debug tool
    ESP_ERROR_CHECK(ble_debug_init());

    // Main loop - just wait
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}