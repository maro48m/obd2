#ifndef BLE_H
#define BLE_H

#include "esp_err.h"
#include "nimble/nimble_port.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"

esp_err_t ble_init(void);
bool ble_is_connected(void);
#endif // BLE_H