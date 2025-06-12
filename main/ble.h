#ifndef BLE_H
#define BLE_H

#include "esp_err.h"
#include "nimble/nimble_port.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"

typedef void (*ble_data_cb_t)(const uint8_t *data, uint16_t len);
typedef bool (*ble_elm327_validate_cb_t)(const uint8_t *data, uint16_t len);
typedef void (*ble_validation_complete_cb_t)(uint16_t conn_handle, bool validated);

esp_err_t ble_init(void);
esp_err_t ble_deinit(void);
esp_err_t ble_start_scan(void);
esp_err_t ble_connect_by_name(const char *name);
esp_err_t ble_set_service_uuid(const uint8_t *uuid);
esp_err_t ble_write_char(const uint8_t *data, uint16_t len);
esp_err_t ble_register_notify(const uint8_t *uuid, ble_data_cb_t callback);
esp_err_t ble_discover_elm327(const char *name, ble_elm327_validate_cb_t validate_cb, ble_validation_complete_cb_t complete_cb);
esp_err_t ble_wait_discovery(void);
bool ble_is_connected(void);
esp_err_t ble_send_initial_cmd(const uint8_t *data, uint16_t len);

int ble_gap_event(struct ble_gap_event *event, void *arg);
int ble_gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                         const struct ble_gatt_svc *service, void *arg);
int ble_gatt_disc_char_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                          const struct ble_gatt_chr *chr, void *arg);
int ble_gatt_notify_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                       const struct ble_gatt_attr *attr, void *arg);
int ble_gatt_write_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                      struct ble_gatt_attr *attr, void *arg);
void ble_on_reset(int reason);
void ble_on_sync(void);

#endif // BLE_H