#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "ble.h"

#define TAG "BLE"
#define INVALID_HANDLE 0
#define MAX_DEVICES 10
#define ATZ_CMD "ATZ\r"
#define ATZ_TIMEOUT_MS 5000
#define ATZ_CMD_LEN 4

struct ble_profile_inst {
    uint16_t conn_handle;
    uint16_t service_start_handle;
    uint16_t service_end_handle;
    uint16_t char_handle;
    ble_data_cb_t notify_cb;
};

struct discovered_device {
    ble_addr_t addr;
    int8_t rssi;
    uint16_t conn_handle;
    uint16_t char_handle;
    bool validated;
    TimerHandle_t atz_timer;
};

static struct ble_profile_inst gl_profile = {
    .conn_handle = BLE_HS_CONN_HANDLE_NONE,
    .service_start_handle = INVALID_HANDLE,
    .service_end_handle = INVALID_HANDLE,
    .char_handle = INVALID_HANDLE,
    .notify_cb = NULL,
};

static char *target_device_name = NULL;
static ble_uuid128_t target_service_uuid;
static ble_uuid128_t target_char_uuid;
static bool use_specific_uuids = false;
static struct discovered_device devices[MAX_DEVICES];
static int num_devices = 0;
static ble_elm327_validate_cb_t elm327_validate_cb = NULL;
static SemaphoreHandle_t discovery_semaphore = NULL;
static bool ble_initialized = false;

static int ble_gap_event(struct ble_gap_event *event, void *arg);
static int ble_gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                const struct ble_gatt_svc *service, void *arg);
static int ble_gatt_disc_char_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                 const struct ble_gatt_chr *chr, void *arg);
static int ble_gatt_notify_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                              const struct ble_gatt_attr *attr, void *arg);
static int ble_gatt_atz_response_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                    const struct ble_gatt_attr *attr, void *arg);
static void atz_timeout_cb(TimerHandle_t xTimer);
static void ble_on_reset(int reason);
static void ble_on_sync(void);

esp_err_t ble_init(void) {
    ESP_LOGI(TAG, "Initializing BLE, free heap: %lu", esp_get_free_heap_size());

    if (ble_initialized) {
        ESP_LOGW(TAG, "BLE already initialized");
        return ESP_OK;
    }

    discovery_semaphore = xSemaphoreCreateBinary();
    if (!discovery_semaphore) {
        ESP_LOGE(TAG, "Failed to create discovery semaphore");
        return ESP_ERR_NO_MEM;
    }

    // Initialize NimBLE
    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE port init failed: %s", esp_err_to_name(ret));
        vSemaphoreDelete(discovery_semaphore);
        discovery_semaphore = NULL;
        return ret;
    }

    // Configure NimBLE host
    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.store_status_cb = NULL; // No persistent storage for now
    ble_hs_cfg.gatts_register_cb = NULL;
    ble_hs_cfg.sm_io_cap = 0;
    ble_hs_cfg.sm_bonding = 0;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 0;
    ble_hs_cfg.sm_our_key_dist = 0;
    ble_hs_cfg.sm_their_key_dist = 0;

    // Initialize GAP and GATT services
    ble_svc_gap_init();
    ble_svc_gatt_init();

    // Set device name
    int rc = ble_svc_gap_device_name_set("OBD2-Watch");
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to set device name: %d", rc);
        nimble_port_deinit();
        vSemaphoreDelete(discovery_semaphore);
        discovery_semaphore = NULL;
        return ESP_FAIL;
    }

    // Start NimBLE host task
    //nimble_port_freertos_init(NULL);
    

    ble_initialized = true;
    ESP_LOGI(TAG, "BLE initialized successfully, free heap: %lu", esp_get_free_heap_size());
    return ESP_OK;
}

esp_err_t ble_deinit(void) {
    if (!ble_initialized) {
        ESP_LOGW(TAG, "BLE not initialized");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "Deinitializing BLE");
    int rc = nimble_port_stop();
    if (rc != 0) {
        ESP_LOGE(TAG, "NimBLE port stop failed: %d", rc);
    }
    nimble_port_freertos_deinit();
    nimble_port_deinit();

    if (target_device_name) {
        free(target_device_name);
        target_device_name = NULL;
    }
    if (discovery_semaphore) {
        vSemaphoreDelete(discovery_semaphore);
        discovery_semaphore = NULL;
    }

    ble_initialized = false;
    ESP_LOGI(TAG, "BLE deinitialized successfully");
    return ESP_OK;
}

static void ble_on_reset(int reason) {
    ESP_LOGE(TAG, "NimBLE reset, reason: %d", reason);
    ble_initialized = false;
    // Reinitialize if needed
}

static void ble_on_sync(void) {
    int rc;
    ESP_LOGI(TAG, "NimBLE synced");

    // Ensure identity address
    rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to ensure address: %d", rc);
        return;
    }

    // Start scanning (moved to ble_start_scan in your flow)
    ESP_LOGI(TAG, "Ready to start scanning");
}

// Rest of ble.c remains unchanged
esp_err_t ble_start_scan(void) {
    struct ble_gap_disc_params params = {
        .itvl = 0x50,
        .window = 0x30,
        .filter_policy = BLE_HCI_SCAN_FILT_NO_WL,
        .limited = 0,
        .passive = 0,
        .filter_duplicates = 1,
    };

    uint8_t own_addr_type;
    int rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "Failed to infer address type: %d", rc);
        return ESP_FAIL;
    }

    rc = ble_gap_disc(own_addr_type, 0, &params, ble_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Start scanning failed: %d", rc);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Scanning started");
    return ESP_OK;
}

esp_err_t ble_connect_by_name(const char *name) {
    if (target_device_name) {
        free(target_device_name);
    }
    target_device_name = strdup(name);
    if (!target_device_name) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t ble_set_service_uuid(const uint8_t *uuid) {
    use_specific_uuids = false;
    for (size_t i = 0; i < 16; i++) {
        if (uuid[i] != 0) {
            use_specific_uuids = true;
            break;
        }
    }
    if (use_specific_uuids) {
        target_service_uuid.u.type = BLE_UUID_TYPE_128;
        memcpy(target_service_uuid.value, uuid, 16);
    }
    return ESP_OK;
}

esp_err_t ble_write_char(const uint8_t *data, uint16_t len) {
    if (gl_profile.char_handle == INVALID_HANDLE) {
        ESP_LOGE(TAG, "No characteristic handle available");
        return ESP_ERR_INVALID_STATE;
    }

    int rc = ble_gattc_write_flat(gl_profile.conn_handle, gl_profile.char_handle,
                                  data, len, NULL, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Write char failed: %d", rc);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Write successful");
    return ESP_OK;
}

esp_err_t ble_register_notify(const uint8_t *uuid, ble_data_cb_t callback) {
    use_specific_uuids = false;
    for (size_t i = 0; i < 16; i++) {
        if (uuid[i] != 0) {
            use_specific_uuids = true;
            break;
        }
    }
    if (use_specific_uuids) {
        target_char_uuid.u.type = BLE_UUID_TYPE_128;
        memcpy(target_char_uuid.value, uuid, 16);
    }
    gl_profile.notify_cb = callback;
    return ESP_OK;
}

esp_err_t ble_discover_elm327(const char *name, ble_elm327_validate_cb_t validate_cb) {
    elm327_validate_cb = validate_cb;
    num_devices = 0;
    memset(devices, 0, sizeof(devices));
    return ble_connect_by_name(name);
}

esp_err_t ble_wait_discovery(void) {
    if (xSemaphoreTake(discovery_semaphore, pdMS_TO_TICKS(30000)) == pdTRUE) {
        return ESP_OK;
    }
    ESP_LOGE(TAG, "Discovery timeout");
    return ESP_FAIL;
}

static void atz_timeout_cb(TimerHandle_t xTimer) {
    uint16_t conn_handle = (uint16_t)pvTimerGetTimerID(xTimer);
    ESP_LOGW(TAG, "ATZ timeout for conn_handle=%d", conn_handle);
    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
}

static int ble_gap_event(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_DISC: {
            struct ble_hs_adv_fields fields;
            int rc = ble_hs_adv_parse_fields(&fields, event->disc.data, event->disc.length_data);
            if (rc != 0) {
                return 0;
            }
            if (target_device_name && fields.name &&
                strstr((const char *)fields.name, target_device_name) != NULL) {
                ESP_LOGI(TAG, "Found device: %s, RSSI: %d", target_device_name, event->disc.rssi);
                if (num_devices < MAX_DEVICES) {
                    devices[num_devices].addr = event->disc.addr;
                    devices[num_devices].rssi = event->disc.rssi;
                    devices[num_devices].conn_handle = BLE_HS_CONN_HANDLE_NONE;
                    devices[num_devices].char_handle = INVALID_HANDLE;
                    devices[num_devices].validated = false;
                    devices[num_devices].atz_timer = NULL;
                    num_devices++;
                }
            }
            break;
        }

        case BLE_GAP_EVENT_DISC_COMPLETE:
            ESP_LOGI(TAG, "Scan complete, found %d devices", num_devices);
            if (num_devices > 0) {
                uint8_t own_addr_type;
                int rc = ble_hs_id_infer_auto(0, &own_addr_type);
                if (rc != 0) {
                    ESP_LOGE(TAG, "Failed to infer address type: %d", rc);
                    return 0;
                }
                ble_gap_connect(own_addr_type, &devices[0].addr, 30000, NULL, ble_gap_event, NULL);
            }
            break;

        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                ESP_LOGI(TAG, "Connected to device, conn_handle=%d", event->connect.conn_handle);
                for (int i = 0; i < num_devices; i++) {
                    if (devices[i].conn_handle == BLE_HS_CONN_HANDLE_NONE) {
                        devices[i].conn_handle = event->connect.conn_handle;
                        break;
                    }
                }
                gl_profile.conn_handle = event->connect.conn_handle;
                if (use_specific_uuids) {
                    ble_gattc_disc_svc_by_uuid(gl_profile.conn_handle, &target_service_uuid.u,
                                               ble_gatt_disc_svc_cb, NULL);
                } else {
                    ble_gattc_disc_all_svcs(gl_profile.conn_handle, ble_gatt_disc_svc_cb, NULL);
                }
            } else {
                ESP_LOGE(TAG, "Connection failed: %d", event->connect.status);
                for (int i = 0; i < num_devices; i++) {
                    if (devices[i].conn_handle == event->connect.conn_handle) {
                        if (devices[i].atz_timer) {
                            xTimerDelete(devices[i].atz_timer, 0);
                            devices[i].atz_timer = NULL;
                        }
                        devices[i].conn_handle = BLE_HS_CONN_HANDLE_NONE;
                        if (i + 1 < num_devices) {
                            uint8_t own_addr_type;
                            ble_hs_id_infer_auto(0, &own_addr_type);
                            ble_gap_connect(own_addr_type, &devices[i + 1].addr, 30000, NULL, ble_gap_event, NULL);
                        }
                        break;
                    }
                }
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "Disconnected, conn_handle=%d, reason=%d", 
                     event->disconnect.conn.conn_handle, event->disconnect.reason);
            gl_profile.conn_handle = BLE_HS_CONN_HANDLE_NONE;
            gl_profile.char_handle = INVALID_HANDLE;
            gl_profile.service_start_handle = INVALID_HANDLE;
            gl_profile.service_end_handle = INVALID_HANDLE;
            for (int i = 0; i < num_devices; i++) {
                if (devices[i].conn_handle == event->disconnect.conn.conn_handle) {
                    if (devices[i].atz_timer) {
                        xTimerDelete(devices[i].atz_timer, 0);
                        devices[i].atz_timer = NULL;
                    }
                    devices[i].conn_handle = BLE_HS_CONN_HANDLE_NONE;
                    devices[i].char_handle = INVALID_HANDLE;
                    if (i + 1 < num_devices) {
                        uint8_t own_addr_type;
                        ble_hs_id_infer_auto(0, &own_addr_type);
                        ble_gap_connect(own_addr_type, &devices[i + 1].addr, 30000, NULL, ble_gap_event, NULL);
                    } else {
                        int best_idx = -1;
                        int8_t best_rssi = -128;
                        for (int j = 0; j < num_devices; j++) {
                            if (devices[j].validated && devices[j].rssi > best_rssi) {
                                best_idx = j;
                                best_rssi = devices[j].rssi;
                            }
                        }
                        if (best_idx >= 0) {
                            ESP_LOGI(TAG, "Selected device with RSSI: %d", best_rssi);
                            gl_profile.conn_handle = devices[best_idx].conn_handle;
                            gl_profile.char_handle = devices[best_idx].char_handle;
                            uint8_t own_addr_type;
                            ble_hs_id_infer_auto(0, &own_addr_type);
                            ble_gap_connect(own_addr_type, &devices[best_idx].addr, 30000, NULL, ble_gap_event, NULL);
                            xSemaphoreGive(discovery_semaphore);
                        } else {
                            ESP_LOGE(TAG, "No valid ELM327 devices found");
                        }
                    }
                    break;
                }
            }
            break;

        default:
            ESP_LOGD(TAG, "Unhandled GAP event: %d", event->type);
            break;
    }
    return 0;
}

static int ble_gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                const struct ble_gatt_svc *service, void *arg) {
    if (error->status != 0 && error->status != BLE_HS_EDONE) {
        ESP_LOGE(TAG, "Service discovery failed: %d", error->status);
        return error->status;
    }
    if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "Service discovery complete");
        if (gl_profile.service_start_handle != INVALID_HANDLE) {
            if (use_specific_uuids) {
                ble_gattc_disc_chrs_by_uuid(conn_handle, gl_profile.service_start_handle,
                                            gl_profile.service_end_handle, &target_char_uuid.u,
                                            ble_gatt_disc_char_cb, NULL);
            } else {
                ble_gattc_disc_all_chrs(conn_handle, gl_profile.service_start_handle,
                                        gl_profile.service_end_handle, ble_gatt_disc_char_cb, NULL);
            }
        }
        return 0;
    }

    gl_profile.service_start_handle = service->start_handle;
    gl_profile.service_end_handle = service->end_handle;
    ESP_LOGI(TAG, "Found service: start=%d, end=%d", service->start_handle, service->end_handle);
    return 0;
}

static int ble_gatt_disc_char_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                 const struct ble_gatt_chr *chr, void *arg) {
    if (error->status != 0 && error->status != BLE_HS_EDONE) {
        ESP_LOGE(TAG, "Characteristic discovery failed: %d", error->status);
        return error->status;
    }
    if (error->status == BLE_HS_EDONE) {
        ESP_LOGI(TAG, "Characteristic discovery complete");
        if (!use_specific_uuids && gl_profile.char_handle != INVALID_HANDLE) {
            for (int i = 0; i < MAX_DEVICES; i++) {
                if (devices[i].conn_handle == conn_handle) {
                    devices[i].char_handle = gl_profile.char_handle;
                    devices[i].atz_timer = xTimerCreate("ATZTimer", pdMS_TO_TICKS(ATZ_TIMEOUT_MS),
                                                        pdFALSE, (void *)conn_handle, atz_timeout_cb);
                    if (devices[i].atz_timer) {
                        xTimerStart(devices[i].atz_timer, 0);
                    }
                    ble_gattc_write_flat(conn_handle, gl_profile.char_handle,
                                         (uint8_t *)ATZ_CMD, ATZ_CMD_LEN, NULL, NULL);
                    break;
                }
            }
        } else if (use_specific_uuids && gl_profile.char_handle != INVALID_HANDLE) {
            uint8_t value[2] = {0x01, 0x00};
            ble_gattc_write_flat(conn_handle, gl_profile.char_handle + 1, value, sizeof(value), NULL, NULL);
        }
        return 0;
    }

    if (chr->properties & (BLE_GATT_CHR_PROP_WRITE | BLE_GATT_CHR_PROP_NOTIFY)) {
        ESP_LOGI(TAG, "Found characteristic: handle=%d, props=0x%x", chr->val_handle, chr->properties);
        gl_profile.char_handle = chr->val_handle;
        if (use_specific_uuids && (chr->properties & BLE_GATT_CHR_PROP_NOTIFY)) {
            uint8_t value[2] = {0x01, 0x00};
            ble_gattc_write_flat(conn_handle, chr->val_handle + 1, value, sizeof(value), NULL, NULL);
        }
    }
    return 0;
}

static int ble_gatt_notify_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                              const struct ble_gatt_attr *attr, void *arg) {
    if (error->status == 0 && gl_profile.notify_cb) {
        gl_profile.notify_cb(attr->om->om_data, attr->om->om_len);
    }
    return 0;
}

static int ble_gatt_atz_response_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                    const struct ble_gatt_attr *attr, void *arg) {
    if (error->status == 0 && elm327_validate_cb) {
        if (elm327_validate_cb(attr->om->om_data, attr->om->om_len)) {
            for (int i = 0; i < num_devices; i++) {
                if (devices[i].conn_handle == conn_handle) {
                    devices[i].validated = true;
                    ESP_LOGI(TAG, "Validated ELM327 device, conn_handle=%d", conn_handle);
                    if (devices[i].atz_timer) {
                        xTimerDelete(devices[i].atz_timer, 0);
                        devices[i].atz_timer = NULL;
                    }
                    break;
                }
            }
            xSemaphoreGive(discovery_semaphore);
        }
    }
    ble_gap_terminate(conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    return 0;
}