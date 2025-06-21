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
#include "services/gap/ble_svc_gap.h"
#include "esp_bt.h"

#define TAG "BLE"

static uint16_t conn_handle = 0;

static struct ble_gap_disc_params scan_params = {
    .itvl = BLE_GAP_SCAN_ITVL_MS(100),    // Scan interval (100ms)
    .window = BLE_GAP_SCAN_WIN_MS(50), // Scan window (50ms)
    .filter_policy = BLE_HCI_SCAN_FILT_NO_WL, // No whitelist
    .limited = 0,                         // General discovery
    .passive = 0,                         // Active scanning
    .filter_duplicates = 1,               // Filter duplicates
};

// GAP event handler
static int gap_event_handler(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_DISC:
        // Device discovered during scan
        ESP_LOGI(TAG, "Device found: %02x:%02x:%02x:%02x:%02x:%02x, RSSI: %d",
                 event->disc.addr.val[5], event->disc.addr.val[4],
                 event->disc.addr.val[3], event->disc.addr.val[2],
                 event->disc.addr.val[1], event->disc.addr.val[0],
                 event->disc.rssi);
        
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
        break;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        ESP_LOGI(TAG, "Scan complete, restarting scan...");
        // Restart scanning
        ble_gap_disc(BLE_OWN_ADDR_PUBLIC, BLE_HS_FOREVER, &scan_params,
                     gap_event_handler, NULL);
        break;

    default:
        break;
    }
    return 0;
}

// BLE stack synchronization callback
static void on_ble_sync(void)
{
    int rc;
    
    // Start scanning
    rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, BLE_HS_FOREVER, &scan_params,
                      gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to start scanning, error: %d", rc);
        return;
    }
    
    ESP_LOGI(TAG, "BLE scanning started");
}

// BLE stack reset callback
static void on_ble_reset(int reason)
{
    ESP_LOGE(TAG, "BLE reset, reason: %d", reason);
}

// NimBLE host task
static void nimble_host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_init(void) {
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
    
    int rc = ble_svc_gap_device_name_set("ESP32-Scanner");
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to set device name, error: %d", rc);
        return ESP_FAIL;
    }
    // Start BLE host task
    nimble_port_freertos_init(nimble_host_task);
    
    return ESP_OK;
}
bool ble_is_connected(void){
    return conn_handle != 0;
}