#ifndef BLE_H
#define BLE_H



#include "esp_err.h"
#include "nimble/nimble_port.h"
#include "host/ble_gatt.h"
#include "host/ble_gap.h"


#define MAX_DISCOVERED_CHARACTERISTICS 20

// Forward declaration for mbuf
struct os_mbuf;

typedef struct {
    uint16_t conn_handle;
    ble_addr_t addr;
    char name[32];
    int8_t rssi;
    bool is_elm327;
    
    // Primary characteristics (highest priority)
    uint16_t primary_write_handle;
    uint16_t primary_notify_handle;
    uint16_t primary_read_handle;
    
    // Fallback characteristics (lower priority)
    uint16_t fallback_write_handle;
    uint16_t fallback_notify_handle;
    uint16_t fallback_read_handle;
    
    // Enhanced: Store all discovered characteristics with properties
    struct {
        uint16_t handle;
        uint8_t properties; // BLE_GATT_CHR_PROP_* flags
        char uuid_str[40];
        bool is_primary;    // true if this is a primary ELM327 characteristic
    } all_characteristics[MAX_DISCOVERED_CHARACTERISTICS];
    int all_char_count;
    
    // Legacy compatibility
    uint16_t write_char_handle;
    uint16_t notify_char_handle;
    uint16_t read_char_handle;
    bool has_elm327_service;
    uint8_t service_count;
} discovered_device_t;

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
void restart_scan_sequence(void);

// NEW: Direct connection functions
bool ble_connect_to_saved_device(void);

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

#endif // BLE_H