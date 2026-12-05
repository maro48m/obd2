// Host-test stub for NimBLE host/ble_gatt.h
#ifndef STUB_BLE_GATT_H
#define STUB_BLE_GATT_H

#include <stdint.h>

typedef struct {
    uint8_t type;
} ble_uuid_t;

typedef struct {
    ble_uuid_t u;
    uint16_t value;
} ble_uuid16_t;

typedef union {
    ble_uuid_t u;
    ble_uuid16_t u16;
    uint8_t bytes[18];
} ble_uuid_any_t;

#endif
