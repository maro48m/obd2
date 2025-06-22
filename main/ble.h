#ifndef BLE_H
#define BLE_H

#include "esp_err.h"
#include "nimble/nimble_port.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"

// Forward declaration for mbuf
struct os_mbuf;

// Main BLE functions
esp_err_t ble_init(void);
bool ble_is_connected(void);

// GATT operations
esp_err_t ble_write_characteristic(uint16_t conn_handle, uint16_t char_handle, 
                                  const uint8_t *data, uint16_t len);
esp_err_t ble_read_characteristic(uint16_t conn_handle, uint16_t char_handle);
esp_err_t ble_enable_notifications(uint16_t conn_handle, uint16_t char_handle);

// Device discovery and management
void start_gatt_discovery(uint16_t conn_handle);
void test_next_device(void);
void select_best_elm327_device(void);

// Event handlers
int gap_event_handler(struct ble_gap_event *event, void *arg);
int gap_event_handler_final(struct ble_gap_event *event, void *arg);

// GATT discovery callbacks
int gatt_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                    const struct ble_gatt_chr *chr, void *arg);
int gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                    const struct ble_gatt_svc *service, void *arg);

// BLE stack callbacks
void on_ble_sync(void);
void on_ble_reset(int reason);
void nimble_host_task(void *param);

// ELM327 specific functions (called by elm327.c)
void ble_set_elm327_validated(uint16_t conn_handle, bool is_elm327);

#endif // BLE_H