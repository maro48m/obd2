#ifndef BLE_H
#define BLE_H

#include "esp_err.h"

// Callback for received data
typedef void (*ble_data_cb_t)(const uint8_t *data, uint16_t len);

// Initialize BLE stack
esp_err_t ble_init(void);

// Start scanning for devices
esp_err_t ble_start_scan(void);

// Connect to a device by name
esp_err_t ble_connect_by_name(const char *name);

// Write data to a characteristic
esp_err_t ble_write_char(const uint8_t *uuid, const uint8_t *data, uint16_t len);

// Register callback for notifications
esp_err_t ble_register_notify(const uint8_t *uuid, ble_data_cb_t callback);

#endif // BLE_H