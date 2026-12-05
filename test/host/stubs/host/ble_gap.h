// Host-test stub for NimBLE host/ble_gap.h
#ifndef STUB_BLE_GAP_H
#define STUB_BLE_GAP_H

#include <stdint.h>

#define BLE_HS_CONN_HANDLE_NONE 0xFFFF

typedef struct {
    uint8_t type;
    uint8_t val[6];
} ble_addr_t;

#endif
