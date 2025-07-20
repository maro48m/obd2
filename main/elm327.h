#ifndef ELM327_H
#define ELM327_H

#include "esp_err.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"

// Forward declaration for BLE module
struct os_mbuf;

// ===== PUBLIC API FUNCTIONS =====
// These functions are called from other modules (main.c, obd2.c, ble.c)

// Initialization and connection management
esp_err_t elm327_init(void);
bool elm327_is_connected(void);
void elm327_disconnect(void);

// Command sending (called from obd2.c)
esp_err_t elm327_send_command(const char *cmd, uint16_t len);

// ===== BLE MODULE INTERFACE =====
// These functions are called by ble.c during device discovery and connection

// Device testing during BLE discovery phase
void elm327_test_device(uint16_t conn_handle, void *device_info);

// Final connection establishment
void elm327_connect_final(void *device_info);

// BLE data handling
void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle, 
                               struct os_mbuf *om);
int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg);

// ===== AUTO-RESPONSE HANDLING =====
// New functions for handling ELM327 auto-responses when notifications are enabled

void auto_response_timeout_task(void *param);
void send_manual_ati_command(void);
void manual_ati_timeout_task(void *param);

// ===== PROTOCOL VALIDATION =====
// Response validation and device initialization

bool elm327_validate_response(const uint8_t *data, uint16_t len);
void elm327_initialize_device(void);
void elm327_update_device_handles(uint16_t conn_handle, uint16_t write_handle, 
                                 uint16_t notify_handle, uint16_t read_handle, 
                                 int command_format);

// ===== DATA CALLBACKS =====
// Data processing callback (forwards to obd2.c)

void elm327_data_cb(const uint8_t *data, uint16_t len);

#endif // ELM327_H