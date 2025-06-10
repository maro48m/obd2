#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_bt.h"
#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "ble.h"

#define TAG "BLE"
#define INVALID_HANDLE 0

// BLE client profile structure
struct ble_profile_inst {
    uint16_t conn_handle;
    uint16_t char_handle;
    ble_data_cb_t notify_cb;
};

// Global profile instance
static struct ble_profile_inst gl_profile = {
    .conn_handle = BLE_HS_CONN_HANDLE_NONE,
    .char_handle = INVALID_HANDLE,
    .notify_cb = NULL,
};

static char *target_device_name = NULL;
static const uint8_t *target_service_uuid = NULL;
static const uint8_t *target_char_uuid = NULL;

static int ble_gap_event(struct ble_gap_event *event, void *arg);
static int ble_gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                const struct ble_gatt_svc *service, void *arg);
static int ble_gatt_disc_char_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                 const struct ble_gatt_chr *chr, void *arg);
static int ble_gatt_notify_cb(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_attr *attr, void *arg);

esp_err_t ble_init(void) {
    esp_err_t ret = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    if (ret) {
        ESP_LOGE(TAG, "Controller mem release failed: %s", esp_err_to_name(ret));
        return ret;
    }

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret) {
        ESP_LOGE(TAG, "Bluetooth controller init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret) {
        ESP_LOGE(TAG, "Bluetooth controller enable failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = nimble_port_init();
    if (ret) {
        ESP_LOGE(TAG, "NimBLE port init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ble_hs_cfg.gattc_cb = NULL;
    ble_svc_gap_init();
    ble_svc_gatt_init();

    nimble_port_freertos_init(NULL);
    return ESP_OK;
}

esp_err_t ble_start_scan(void) {
    struct ble_gap_disc_params params = {
        .itvl = 0x50,
        .window = 0x30,
        .filter_policy = BLE_HCI_SCAN_FILT_NO_WL,
        .limited = 0,
        .passive = 0,
        .filter_duplicates = 1,
    };

    int rc = ble_gap_disc(BLE_OWN_ADDR_PUBLIC, 0, &params, ble_gap_event, NULL);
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
    target_service_uuid = uuid;
    return ESP_OK;
}

esp_err_t ble_write_char(const uint8_t *uuid, const uint8_t *data, uint16_t len) {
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
    target_char_uuid = uuid;
    gl_profile.notify_cb = callback;
    return ESP_OK;
}

static int ble_gap_event(struct ble_gap_event *event, void *arg) {
    switch (event->type) {
        case BLE_GAP_EVENT_DISC:
            if (target_device_name &&
                strstr((const char *)event->disc.name, target_device_name) != NULL) {
                ESP_LOGI(TAG, "Found device: %s", target_device_name);
                ble_addr_t addr = event->disc.addr;
                ble_gap_disc_cancel();
                int rc = ble_gap_connect(BLE_OWN_ADDR_PUBLIC, &addr, 0, NULL, ble_gap_event, NULL);
                if (rc != 0) {
                    ESP_LOGE(TAG, "Connect failed: %d", rc);
                }
            }
            break;

        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                ESP_LOGI(TAG, "Connected to device");
                gl_profile.conn_handle = event->connect.conn_handle;
                if (target_service_uuid) {
                    ble_uuid128_t svc_uuid;
                    memcpy(svc_uuid.u128.value, target_service_uuid, 16);
                    svc_uuid.u.type = BLE_UUID_TYPE_128;
                    ble_gattc_disc_svc_by_uuid(gl_profile.conn_handle, &svc_uuid,
                                               ble_gatt_disc_svc_cb, NULL);
                } else {
                    ble_gattc_disc_all_svcs(gl_profile.conn_handle, ble_gatt_disc_svc_cb, NULL);
                }
            } else {
                ESP_LOGE(TAG, "Connection failed: %d", event->connect.status);
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "Disconnected");
            gl_profile.conn_handle = BLE_HS_CONN_HANDLE_NONE;
            gl_profile.char_handle = INVALID_HANDLE;
            break;

        default:
            break;
    }
    return 0;
}

static int ble_gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                const struct ble_gatt_svc *service, void *arg) {
    if (error->status != 0) {
        ESP_LOGI(TAG, "Service discovery complete");
        if (target_char_uuid && gl_profile.service_start_handle != INVALID_HANDLE) {
            ble_uuid128_t chr_uuid;
            memcpy(chr_uuid.u128.value, target_char_uuid, 16);
            chr_uuid.u.type = BLE_UUID_TYPE_128;
            ble_gattc_disc_chrs_by_uuid(conn_handle, gl_profile.service_start_handle,
                                        gl_profile.service_end_handle, &chr_uuid,
                                        ble_gatt_disc_char_cb, NULL);
        }
        return error->status == BLE_HS_EDONE ? 0 : error->status;
    }

    gl_profile.service_start_handle = service->start_handle;
    gl_profile.service_end_handle = service->end_handle;
    ESP_LOGI(TAG, "Found service: start=%d, end=%d", service->start_handle, service->end_handle);
    return 0;
}

static int ble_gatt_disc_char_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                                 const struct ble_gatt_chr *chr, void *arg) {
    if (error->status != 0) {
        ESP_LOGI(TAG, "Characteristic discovery complete");
        return error->status == BLE_HS_EDONE ? 0 : error->status;
    }

    if (chr->properties & BLE_GATT_CHR_PROP_NOTIFY) {
        ESP_LOGI(TAG, "Found characteristic: handle=%d", chr->val_handle);
        gl_profile.char_handle = chr->val_handle;
        ble_gattc_subscribe(conn_handle, chr->val_handle, ble_gatt_notify_cb, NULL);
    }
    return 0;
}

static int ble_gatt_notify_cb(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_attr *attr, void *arg)
{
    if (gl_profile.notify_cb) {
        gl_profile.notify_cb(attr->value, attr->value_len);
    }
    return 0;
}