#ifndef ELM327_H
#define ELM327_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "types.h"           // Include common types

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// ELM327 INITIALIZATION AND CONTROL
// =============================================================================

/**
 * @brief Initialize the ELM327 communication module
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t elm327_init(void);

/**
 * @brief Check if ELM327 device is connected and ready
 * 
 * @return true if connected and ready, false otherwise
 */
bool elm327_is_ready(void);

/**
 * @brief Get current ELM327 connection state
 * 
 * @return Current elm327_state_t (from types.h)
 */
elm327_state_t elm327_get_state(void);

// =============================================================================
// DEVICE MANAGEMENT
// =============================================================================

/**
 * @brief Start ELM327 device connection and testing
 * 
 * @param device_info Pointer to discovered device information
 * @return ESP_OK on success, error code on failure
 */
esp_err_t elm327_connect_device(const discovered_device_t* device_info);

/**
 * @brief Disconnect from current ELM327 device
 * 
 * @return void (FIXED: Changed from esp_err_t to void)
 */
void elm327_disconnect(void);

/**
 * @brief Start smart detection process for ELM327 device
 * 
 * This function attempts to automatically detect the correct communication
 * characteristics and configure the ELM327 device.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t elm327_start_smart_detection(void);

// =============================================================================
// COMMAND SENDING AND RESPONSE HANDLING
// =============================================================================

/**
 * @brief Send command to ELM327 device
 *
 * Appends the line ending detected for this adapter ("\r" or "\r\n").
 * Callers must pass the bare command without any terminator.
 *
 * Only one command may be in flight: it ends when the reply prompt ('>')
 * arrives or the response timer expires. In READY state the reply is handed to
 * obd2_on_command_complete() and a timeout to obd2_on_command_timeout().
 *
 * @param cmd Command string to send (without trailing CR/LF)
 * @param len Length of command
 * @return ESP_OK on success, ESP_ERR_NOT_FINISHED while a previous command is
 *         still in flight (READY state), ESP_ERR_INVALID_STATE when not
 *         connected, or the BLE write error
 */
esp_err_t elm327_send_command(const char *cmd, uint16_t len);

/**
 * @brief Send OBD2 PID request via ELM327
 * 
 * @param pid PID request string (e.g., "010C")
 * @return ESP_OK on success, error code on failure
 */
esp_err_t elm327_send_obd_command(const char *pid);

/**
 * @brief Test ELM327 device connection and characteristics
 * 
 * @param conn_handle Connection handle
 * @param device_info Pointer to discovered device information (void*)
 */
void elm327_test_device(uint16_t conn_handle, void *device_info);

/**
 * @brief Finalize ELM327 connection after successful testing
 * 
 * @param device_info Pointer to discovered device information (void*)
 */
void elm327_connect_final(void *device_info);

/**
 * @brief Check if ELM327 is connected and ready
 * 
 * @return true if connected, false otherwise
 */
bool elm327_is_connected(void);

/**
 * @brief Update device handles for ELM327 communication
 * 
 * @param conn_handle Connection handle
 * @param write_handle Write characteristic handle
 * @param notify_handle Notification characteristic handle
 * @param read_handle Read characteristic handle
 * @param command_format Communication method (0=\r, 1=\r\n)
 */
void elm327_update_device_handles(uint16_t conn_handle, uint16_t write_handle,
                                 uint16_t notify_handle, uint16_t read_handle, int command_format);

/**
 * @brief Handle notification data from ELM327 device
 * 
 * @param conn_handle Connection handle
 * @param attr_handle Attribute handle
 * @param om OS mbuf containing data
 */
void elm327_handle_notification(uint16_t conn_handle, uint16_t attr_handle,
                               struct os_mbuf *om);

/**
 * @brief Process received data from ELM327 device
 * 
 * This function should be called when data is received from the BLE connection.
 * 
 * @param data Raw data received
 * @param len Length of received data
 * @param source_handle Handle of the characteristic that sent the data
 * @param source_type Description of the source (for debugging)
 */
void elm327_process_response(const uint8_t *data, uint16_t len, 
                           uint16_t source_handle, const char* source_type);

// =============================================================================
// CONFIGURATION AND STATUS
// =============================================================================

/**
 * @brief Get current ELM327 configuration state
 * 
 * @return Pointer to elm327_config_t structure (from types.h)
 */
const elm327_config_t* elm327_get_config(void);

/**
 * @brief Set ELM327 validation status
 * 
 * @param is_validated Whether the device has been validated as working ELM327
 */
void elm327_set_validated(bool is_validated);

/**
 * @brief Check if ELM327 device has been validated
 * 
 * @return true if device is validated as working ELM327, false otherwise
 */
bool elm327_is_validated(void);
esp_err_t elm327_set_active_device(const discovered_device_t* device);
esp_err_t elm327_set_temp_device(const discovered_device_t* device);
const discovered_device_t* elm327_get_active_device(void);
const discovered_device_t* elm327_get_temp_device(void);
device_config_t create_config_from_device(const discovered_device_t* device);
void elm327_cleanup_device_buffers_for_handle(uint16_t conn_handle);
#ifdef __cplusplus
}
#endif

#endif // ELM327_H
