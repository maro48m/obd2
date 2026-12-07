#ifndef CONFIG_H
#define CONFIG_H

#include "esp_err.h"
#include "types.h"           // Include common types
#include "cJSON.h"

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// CONFIGURATION SYSTEM FUNCTIONS
// =============================================================================

/**
 * @brief Initialize the configuration system
 * 
 * Initializes SPIFFS filesystem and prepares configuration manager.
 * Must be called before any other configuration functions.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t config_init(void);

/**
 * @brief Load configuration from persistent storage
 * 
 * Reads configuration from JSON file in SPIFFS. If file doesn't exist
 * or is corrupted, initializes with default empty configuration.
 * 
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if no config exists, other error codes on failure
 */
esp_err_t config_load(void);

/**
 * @brief Save current configuration to persistent storage
 * 
 * Writes current configuration to JSON file in SPIFFS.
 * This function should be called manually when you want to persist changes.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t config_save(void);

/**
 * @brief Clear configuration and delete file
 *
 * Clears the current configuration in memory and deletes the config file
 * from SPIFFS. Configuration will be reset to default empty state.
 *
 * @return ESP_OK on success, error code on failure
 */
esp_err_t config_clear(void);

/**
 * @brief Clear only device configuration, preserving PIDs
 *
 * Clears only the device connection settings (name, address, UUIDs etc.)
 * while preserving all PID configuration (display list, custom PIDs).
 *
 * @return ESP_OK on success, error code on failure
 */
esp_err_t config_clear_device_only(void);

// =============================================================================
// CONFIGURATION ACCESS FUNCTIONS
// =============================================================================

/**
 * @brief Get current device configuration
 * 
 * Returns a pointer to the current device configuration structure.
 * The returned pointer is valid until the next config operation.
 * 
 * @return Pointer to device configuration, or NULL if not initialized
 */
const device_config_t* config_get_device(void);

/**
 * @brief Set device configuration
 * 
 * Updates the device configuration in memory. Call config_save() to persist.
 * 
 * @param config Pointer to device configuration to set
 * @return ESP_OK on success, error code on failure
 */
esp_err_t config_set_device(const device_config_t* config);

/**
 * @brief Update configuration with discovered device information
 * 
 * Updates the configuration with information from a successfully discovered device.
 * 
 * @param device_name Device name
 * @param device_address Device MAC address
 * @param service_uuid Service UUID
 * @param write_uuid Write characteristic UUID
 * @param response_uuid Response characteristic UUID
 * @param response_method Response method (READ or NOTIFY)
 * @return ESP_OK on success, error code on failure
 */
esp_err_t config_update_discovered_device(const char* device_name,
                                          const char* device_address,
                                          const char* service_uuid,
                                          const char* write_uuid,
                                          const char* response_uuid,
                                          config_response_method_t response_method);

bool config_is_device_valid(void);

/**
 * @brief Save currently active ELM327 device to persistent configuration
 *
 * Validates and saves the active device discovered through ELM327 detection
 * to persistent storage. The device must be validated as ELM327.
 *
 * @return ESP_OK on success
 * @return ESP_ERR_INVALID_STATE if no active device is available
 * @return ESP_ERR_NOT_SUPPORTED if device is not a validated ELM327
 * @return Other esp_err_t codes from config_set_device() or config_save()
 */
esp_err_t save_current_device_to_config(void);

// =============================================================================
// UTILITY FUNCTIONS
// =============================================================================
size_t config_get_file_size(void);
void config_print_current(void);
const char* config_response_method_to_string(config_response_method_t method);
config_response_method_t config_response_method_from_string(const char* method_str);
uint8_t config_get_display_list_count(void);

/**
 * @brief Copy the PID display list into a caller-owned buffer
 *
 * Returns a snapshot rather than a pointer into the live configuration: the
 * HTTP server task rewrites that list while obd2_task and display_task read it.
 *
 * @param out          Destination buffer, at least out_capacity entries
 * @param out_capacity Entries the buffer can hold (MAX_PID_LIST_SIZE is enough)
 * @return Number of entries written
 */
uint8_t config_get_display_list_snapshot(pid_display_config_t *out, uint8_t out_capacity);
/**
 * @brief Replace the PID display list from a Web API request
 *
 * Request: {"rev": <custom PID revision>, "displayedPids": [{"id": <PID table
 * index>, "displayType": "gauge|numeric|bar"}, ...]}. Items without "id" fall
 * back to "pidNumber" (request code; refused when several PIDs share it).
 * A "rev" other than config_get_custom_pids_rev() → ESP_ERR_INVALID_VERSION.
 */
esp_err_t config_save_displayed_pids(const cJSON *request, char *err, size_t err_size);

/**
 * @brief Revision of the custom PID list, bumped by every add/update/delete
 *
 * Custom PID ids shift when one is deleted; the page sends back the revision it
 * loaded ("rev") and requests made against an older list are refused with
 * ESP_ERR_INVALID_VERSION. Requests without "rev" (older pages) are not checked.
 */
uint32_t config_get_custom_pids_rev(void);

/*
 * Custom PID management. A custom PID is identified by "id" - its index in the
 * PID table (built-in PIDs first, then custom ones), as /api/all-pids lists it.
 * Several custom PIDs may share a request code; none may reuse a built-in one.
 *
 * On failure, err (optional, err_size bytes) receives a readable reason that
 * the Web API returns to the user. update/delete check "rev" like
 * config_save_displayed_pids(). If the change succeeded in RAM but writing
 * flash failed, the flash error is returned and the revision has changed.
 */

/** @brief Add a custom PID from an add request (pidCode, name, layout, scaling) */
esp_err_t config_add_custom_pid(const cJSON *custom_pid_data, char *err, size_t err_size);

/**
 * @brief Replace the custom PID named by "id" (legacy: "originalPidCode")
 *
 * The request is the complete definition - omitted fields reset to defaults.
 */
esp_err_t config_update_custom_pid(const cJSON *update_data, char *err, size_t err_size);

/**
 * @brief Delete the custom PID named by "id" (legacy: "pidId" request code)
 *
 * Display list entries showing it are removed and later table indices shifted.
 */
esp_err_t config_delete_custom_pid(const cJSON *delete_data, char *err, size_t err_size);
uint8_t config_get_active_pid_index(void);
esp_err_t config_set_active_pid_index(uint8_t index);
esp_err_t config_cycle_active_pid(bool forward);
pid_display_type_t config_get_active_display_type(void);


#ifdef __cplusplus
}
#endif

#endif // CONFIG_H