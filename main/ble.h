#ifndef BLE_H
#define BLE_H

#include "esp_err.h"
#include "nimble/nimble_port.h"

typedef void (*ble_data_cb_t)(const uint8_t *data, uint16_t len);
typedef bool (*ble_elm327_validate_cb_t)(const uint8_t *data, uint16_t len);

esp_err_t ble_init(void);
esp_err_t ble_deinit(void);
esp_err_t ble_start_scan(void);
esp_err_t ble_connect_by_name(const char *name);
esp_err_t ble_set_service_uuid(const uint8_t *uuid);
esp_err_t ble_write_char(const uint8_t *data, uint16_t len);
esp_err_t ble_register_notify(const uint8_t *uuid, ble_data_cb_t callback);
esp_err_t ble_discover_elm327(const char *name, ble_elm327_validate_cb_t validate_cb);
esp_err_t ble_wait_discovery(void);

#endif // BLE_H