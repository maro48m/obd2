#ifndef BLE_H
#define BLE_H

#include "esp_err.h"
#include "nimble/nimble_port.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"
#include "types.h"           // Include common types

#ifdef __cplusplus
extern "C" {
#endif

// Forward declaration for mbuf
struct os_mbuf;

// =============================================================================
// MAIN BLE FUNCTIONS
// =============================================================================

esp_err_t ble_init(void);
bool ble_is_connected(void);

// =============================================================================
// GATT OPERATIONS
// =============================================================================

esp_err_t ble_write_characteristic(uint16_t conn_handle, uint16_t char_handle, 
                                  const uint8_t *data, uint16_t len);
esp_err_t ble_read_characteristic(uint16_t conn_handle, uint16_t char_handle);
esp_err_t ble_enable_notifications(uint16_t conn_handle, uint16_t char_handle);

// NEW: Subscription cleanup functions
esp_err_t ble_disable_notifications(uint16_t conn_handle, uint16_t char_handle);
void ble_cleanup_all_characteristic_subscriptions(uint16_t conn_handle);
void ble_subscribe_to_final_characteristic(uint16_t conn_handle, uint16_t notify_handle, uint16_t read_handle);

/**
 * @brief Callback for BLE read operations (used by ELM327)
 * 
 * @param conn_handle Connection handle
 * @param error GATT error information
 * @param attr Attribute information
 * @param arg User argument
 * @return Status code
 */
int elm327_read_callback(uint16_t conn_handle, const struct ble_gatt_error *error,
                        struct ble_gatt_attr *attr, void *arg);

// =============================================================================
// DEVICE DISCOVERY AND MANAGEMENT
// =============================================================================

void start_gatt_discovery(uint16_t conn_handle);
void test_next_device(void);
void select_best_elm327_device(void);
void restart_scan_sequence(void);
bool start_direct_connection(const device_config_t* config);

// Smart device detection functions
bool is_potential_elm327_device(const char* name, int8_t rssi);
void extract_device_name(const uint8_t *data, uint8_t len, char *name, size_t name_size);
bool has_elm327_service_uuid(const uint8_t *data, uint8_t len);

// Discovery management
void process_next_service_discovery(uint16_t conn_handle);

// ENHANCED: Characteristic extraction functions
// Legacy function for backward compatibility
void ble_extract_characteristics_for_elm327(uint16_t conn_handle, 
                                           uint16_t* write_handles, int* write_count,
                                           uint16_t* notify_handles, int* notify_count,
                                           uint16_t* read_handles, int* read_count);

// NEW: Enhanced function that finds ALL writable characteristics including write+notify combos
void ble_extract_all_writable_characteristics_for_elm327(uint16_t conn_handle, 
                                                        uint16_t* write_handles, int* write_count,
                                                        uint16_t* notify_handles, int* notify_count,
                                                        uint16_t* read_handles, int* read_count);

bool ble_is_using_saved_device(void);

// =============================================================================
// DIRECT CONNECTION FUNCTIONS
// =============================================================================

bool ble_connect_to_saved_device(void);

// =============================================================================
// EVENT HANDLERS
// =============================================================================

int gap_event_handler(struct ble_gap_event *event, void *arg);
int gap_event_handler_final(struct ble_gap_event *event, void *arg);

// =============================================================================
// GATT DISCOVERY CALLBACKS
// =============================================================================

int gatt_disc_chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                    const struct ble_gatt_chr *chr, void *arg);
int gatt_disc_svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error,
                    const struct ble_gatt_svc *service, void *arg);

// =============================================================================
// BLE STACK CALLBACKS
// =============================================================================

void on_ble_sync(void);
void on_ble_reset(int reason);
void nimble_host_task(void *param);

// =============================================================================
// ELM327 SPECIFIC FUNCTIONS
// =============================================================================

// Called by elm327.c
void ble_set_elm327_validated(uint16_t conn_handle, bool is_validated);
esp_err_t ble_stop_read_operations(uint16_t conn_handle, uint16_t char_handle);


/**
 * @brief Disconnect from current device
 * 
 * @return ESP_OK if disconnect initiated, ESP_ERR_INVALID_STATE if no connection
 */
esp_err_t ble_disconnect_current_device(void);

/**
 * @brief Disconnect from ALL connected devices
 * 
 * Terminates connections to all devices in the discovered_devices list
 * and any other active connections. Performs comprehensive cleanup.
 * 
 * @return ESP_OK if all disconnects initiated successfully, error code otherwise
 */
esp_err_t ble_disconnect_all_devices(void);

#ifdef __cplusplus
}
#endif

#endif // BLE_H