#ifndef ELM327_H
#define ELM327_H

#include "esp_err.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "freertos/timers.h"

// Forward declaration for BLE module
struct os_mbuf;

// Initialization and basic functions
esp_err_t elm327_init(void);
esp_err_t elm327_send_command(const char *cmd, uint16_t len);
bool elm327_is_connected(void);
void elm327_disconnect(void);

// Device testing and validation (called by BLE module)
void elm327_test_device(uint16_t conn_handle, void *device_info);
void elm327_connect_final(void *device_info);
void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle, 
                               struct os_mbuf *om);
int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg);

// ELM327 protocol functions
bool elm327_validate_response(const uint8_t *data, uint16_t len);
void elm327_validation_complete(uint16_t conn_handle, bool validated);
void elm327_initialize_device(void);

// Data handling callbacks
void elm327_data_cb(const uint8_t *data, uint16_t len);

#endif // ELM327_H