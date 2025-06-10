#ifndef BLE_H
#define BLE_H

#include "esp_err.h"
#include "nimble/nimble_port.h"

// Callback for received data
typedef void (*ble_data_cb_t)(const uint8_t *data, uint16_t len);

// Callback for validating ELM327 response
typedef bool (*ble_elm327_validate_cb_t)(const uint8_t *data, uint16_t len);

// Initialize BLE stack
esp_err_t ble_init(void);

// Start scanning for devices
esp_err_t ble_start_scan(void);

// Connect to a device by name
esp_err_t ble_connect_by_name(const char *name);

// Set target service UUID
esp_err_t ble_set_service_uuid(const uint8_t *uuid);

// Write data to a characteristic
esp_err_t ble_write_char(const uint8_t *uuid, const uint8_t *data, uint16_t len);

// Register callback for notifications
esp_err_t ble_register_notify(const uint8_t *uuid, ble_data_cb_t callback);

// Discover ELM327 device with response validation
esp_err_t ble_discover_elm327(const char *name, ble_elm327_validate_cb_t validate_cb);

#endif // BLE_H