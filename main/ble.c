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
#define SCAN_DURATION_MS 15000  // Scan for 15 seconds to find more devices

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
    uint16_t write_char_handle;
    uint16_t notify_char_handle;
    uint16_t read_char_handle;
} discovered_device_t;

static ble_state_t current_state = BLE_STATE_IDLE;
static uint16_t current_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static discovered_device_t discovered_devices[MAX_DISCOVERED_DEVICES];
static int discovered_count = 0;
static int current_test_device = 0;
static QueueHandle_t response_queue = NULL;

static struct ble_gap_disc_params scan_params = {
    .itvl = BLE_GAP_SCAN_ITVL_MS(100),
    .window = BLE_GAP_SCAN_WIN_MS(50),
    .filter_policy = BLE_HCI_SCAN_FILT_NO_WL,
    .limited = 0,
    .passive = 0,
    .filter_duplicates = 1,
};

// GATT discovery callbacks
int gatt_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                           const struct ble_gatt_chr *chr, void *arg) {
    discovered_device_t *device = (discovered_device_t *)arg;
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&chr->uuid.u, uuid_str);
        ESP_LOGI(TAG, "Discovered characteristic: UUID=%s, handle=%d, properties=0x%02x", 
                 uuid_str, chr->val_handle, chr->properties);
        
        // Debug: Check for specific Nordic UART UUIDs
        if (strstr(uuid_str, "6e400002") != NULL) {
            ESP_LOGI(TAG, "*** FOUND Nordic UART TX characteristic (6e400002) ***");
        }
        if (strstr(uuid_str, "6e400003") != NULL) {
            ESP_LOGI(TAG, "*** FOUND Nordic UART RX characteristic (6e400003) ***");
        }
        
        // Look for any writable characteristics (prioritize UART but accept any)
        if (chr->properties & BLE_GATT_CHR_PROP_WRITE || 
            chr->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP) {
            
            // Prefer Nordic UART TX characteristic if found
            if (strstr(uuid_str, "6e400002") != NULL) {
                device->write_char_handle = chr->val_handle;
                ESP_LOGI(TAG, "Set Nordic UART TX (write) characteristic: handle=%d", chr->val_handle);
            }
            // Otherwise use any writable characteristic
            else if (device->write_char_handle == 0) {
                device->write_char_handle = chr->val_handle;
                ESP_LOGI(TAG, "Set generic write characteristic: handle=%d", chr->val_handle);
            }
        }
        
        // Look for any notify characteristics  
        if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) {
            // Prefer Nordic UART RX characteristic if found
            if (strstr(uuid_str, "6e400003") != NULL) {
                device->notify_char_handle = chr->val_handle;
                ESP_LOGI(TAG, "Set Nordic UART RX (notify) characteristic: handle=%d", chr->val_handle);
            }
            // Otherwise use any notify characteristic
            else if (device->notify_char_handle == 0) {
                device->notify_char_handle = chr->val_handle;
                ESP_LOGI(TAG, "Set generic notify characteristic: handle=%d", chr->val_handle);
            }
        }
        
        // Look for readable characteristics (alternative response method)
        if (chr->properties & BLE_GATT_CHR_PROP_READ) {
            device->read_char_handle = chr->val_handle;
            ESP_LOGI(TAG, "Set read characteristic: handle=%d", chr->val_handle);
        }
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "Characteristic discovery complete for service");
        
        // Add special logging for Nordic UART service
        if (device->write_char_handle == 0 || device->notify_char_handle == 0) {
            ESP_LOGW(TAG, "Nordic UART characteristics may be missing after discovery");
            ESP_LOGW(TAG, "This could indicate the service doesn't have standard UART characteristics");
        }
        
        // Don't test here - wait for all services to complete
    }
    
    return 0;
}

int gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                           const struct ble_gatt_svc *service, void *arg) {
    discovered_device_t *device = (discovered_device_t *)arg;
    
    if (error->status == 0) {
        char uuid_str[64];
        ble_uuid_to_str(&service->uuid.u, uuid_str);
        ESP_LOGI(TAG, "Discovered service: UUID=%s, handle=%d-%d", 
                 uuid_str, service->start_handle, service->end_handle);
        
        // Discover characteristics for this service
        int rc = ble_gattc_disc_all_chrs(conn_handle, service->start_handle, 
                                        service->end_handle, gatt_disc_chr_cb, device);
        if (rc != 0) {
            ESP_LOGE(TAG, "Failed to discover characteristics: %d", rc);
        }
    } else if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "All services discovered - waiting for characteristic discovery");
        
        // Wait longer for all characteristic discoveries to complete
        vTaskDelay(pdMS_TO_TICKS(1000));
        
        ESP_LOGI(TAG, "Final characteristics: write=%d, notify=%d, read=%d",
                 device->write_char_handle, device->notify_char_handle, device->read_char_handle);
        
        // ONLY test if device has a writable characteristic AND hasn't been validated yet
        if (device->write_char_handle > 0) {
            if (device->is_elm327) {
                ESP_LOGI(TAG, "Device already validated via auto-notification - skipping ATI test");
                elm327_test_device(conn_handle, device);  // Will skip ATI and mark as validated
            } else {
                ESP_LOGI(TAG, "Device has write capability - testing for ELM327 with ATI command");
                elm327_test_device(conn_handle, device);
            }
        } else {
            ESP_LOGW(TAG, "Device has no writable characteristics - skipping ELM327 test");
            ESP_LOGW(TAG, "This might be due to incomplete characteristic discovery");
            current_state = BLE_STATE_TESTING_ELM327;
            ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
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
    
    current_state = BLE_STATE_DISCOVERING_SERVICES;
    ESP_LOGI(TAG, "Starting GATT service discovery");
    
    int rc = ble_gattc_disc_all_svcs(conn_handle, gatt_disc_svc_cb, device);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to discover services: %d", rc);
        ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}

void test_next_device(void) {
    if (current_test_device >= discovered_count) {
        ESP_LOGI(TAG, "All %d devices tested, selecting best ELM327", discovered_count);
        select_best_elm327_device();
        return;
    }
    
    discovered_device_t *device = &discovered_devices[current_test_device];
    current_test_device++;
    
    ESP_LOGI(TAG, "Connecting to device %d/%d for testing: %02x:%02x:%02x:%02x:%02x:%02x", 
             current_test_device, discovered_count,
             device->addr.val[5], device->addr.val[4], device->addr.val[3],
             device->addr.val[2], device->addr.val[1], device->addr.val[0]);
    
    current_state = BLE_STATE_CONNECTING;
    int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &device->addr, 
                            10000, NULL, gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to connect to device: %d", rc);
        test_next_device(); // Try next device
    }
}

void select_best_elm327_device(void) {
    discovered_device_t *best_device = NULL;
    int8_t best_rssi = -127; // Worst possible RSSI
    
    ESP_LOGI(TAG, "Selecting best ELM327 device from %d discovered devices", discovered_count);
    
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
    
    if (best_device) {
        ESP_LOGI(TAG, "Selected ELM327 device with RSSI %d, waiting before final connection...", best_rssi);
        
        // Wait a bit to ensure previous connection is fully cleaned up
        vTaskDelay(pdMS_TO_TICKS(2000));
        
        ESP_LOGI(TAG, "Connecting for final use...");
        current_state = BLE_STATE_CONNECTING;
        
        int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &best_device->addr, 
                                30000, NULL, gap_event_handler_final, NULL);  // Longer timeout
        if (rc != 0) {
            ESP_LOGE(TAG, "Failed to connect to best ELM327 device: %d", rc);
            current_state = BLE_STATE_IDLE;
        }
    } else {
        ESP_LOGW(TAG, "No ELM327 devices found, restarting scan in 5 seconds...");
        
        // Wait a bit before restarting scan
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
                device->write_char_handle = 0;
                device->notify_char_handle = 0;
                device->read_char_handle = 0;
                
                discovered_count++;
                
                ESP_LOGI(TAG, "Device found [%d]: %02x:%02x:%02x:%02x:%02x:%02x, RSSI: %d, Type: %d",
                         discovered_count,
                         event->disc.addr.val[5], event->disc.addr.val[4],
                         event->disc.addr.val[3], event->disc.addr.val[2],
                         event->disc.addr.val[1], event->disc.addr.val[0],
                         event->disc.rssi, event->disc.addr.type);
                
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
            ESP_LOGI(TAG, "Scan complete, found %d devices. Starting GATT discovery...", discovered_count);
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
            ESP_LOGE(TAG, "Connection failed, status=%d", event->connect.status);
            if (current_state == BLE_STATE_CONNECTING) {
                test_next_device(); // Try next device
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