#ifndef CONFIG_H
#define CONFIG_H

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

// Maximum string lengths for configuration parameters
#define CONFIG_MAX_DEVICE_NAME_LEN 64
#define CONFIG_MAX_DEVICE_ADDR_LEN 18  // "XX:XX:XX:XX:XX:XX"
#define CONFIG_MAX_UUID_LEN 37         // "XXXXXXXX-XXXX-XXXX-XXXX-XXXXXXXXXXXX"

// Response method enumeration
typedef enum {
    CONFIG_RESPONSE_METHOD_READ = 0,
    CONFIG_RESPONSE_METHOD_NOTIFY = 1
} config_response_method_t;

// Device configuration structure
typedef struct {
    bool valid;                                          // Configuration validity flag
    char device_name[CONFIG_MAX_DEVICE_NAME_LEN];       // Device name (e.g., "OBDII", "ELM327")
    char device_address[CONFIG_MAX_DEVICE_ADDR_LEN];    // BLE MAC address "XX:XX:XX:XX:XX:XX"
    char service_uuid[CONFIG_MAX_UUID_LEN];             // Service UUID (e.g., "0000fff0-0000-1000-8000-00805f9b34fb")
    char write_char_uuid[CONFIG_MAX_UUID_LEN];          // Write characteristic UUID
    char response_char_uuid[CONFIG_MAX_UUID_LEN];       // Response characteristic UUID  
    config_response_method_t response_method;           // READ or NOTIFY
    uint32_t last_updated;                              // Timestamp of last update
} device_config_t;

// Configuration manager structure
typedef struct {
    bool initialized;
    device_config_t device;
    char config_file_path[64];
} config_manager_t;

#ifdef __cplusplus
extern "C" {
#endif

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
 * @brief Get current device configuration
 * 
 * Returns a pointer to the current device configuration structure.
 * The returned pointer is valid until the next config operation.
 * 
 * @return Pointer to device configuration, NULL if not initialized
 */
const device_config_t* config_get_device(void);

/**
 * @brief Set device configuration
 * 
 * Updates the device configuration in memory. Call config_save() 
 * to persist changes to storage.
 * 
 * @param device_config Pointer to new device configuration
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if config is NULL
 */
esp_err_t config_set_device(const device_config_t* device_config);

/**
 * @brief Update device configuration with discovered BLE device info
 * 
 * Helper function to update configuration with information discovered
 * during BLE scanning and service discovery.
 * 
 * @param device_name Device name from advertising data
 * @param device_address Device BLE MAC address  
 * @param service_uuid Primary service UUID
 * @param write_char_uuid Write characteristic UUID
 * @param response_char_uuid Response characteristic UUID
 * @param response_method Response method (READ or NOTIFY)
 * @return ESP_OK on success, error code on failure
 */
esp_err_t config_update_discovered_device(const char* device_name,
                                         const char* device_address,
                                         const char* service_uuid,
                                         const char* write_char_uuid,
                                         const char* response_char_uuid,
                                         config_response_method_t response_method);

/**
 * @brief Check if device configuration is valid and complete
 * 
 * Validates that all required fields are present and properly formatted.
 * 
 * @return true if configuration is valid, false otherwise
 */
bool config_is_device_valid(void);

/**
 * @brief Get configuration file size
 * 
 * Returns the size of the configuration file in bytes.
 * 
 * @return File size in bytes, 0 if file doesn't exist
 */
size_t config_get_file_size(void);

/**
 * @brief Print current configuration to console
 * 
 * Debug function to print current configuration state to ESP_LOGI.
 * Useful for debugging and verification.
 */
void config_print_current(void);

/**
 * @brief Convert response method enum to string
 * 
 * @param method Response method enum value
 * @return String representation ("READ" or "NOTIFY")
 */
const char* config_response_method_to_string(config_response_method_t method);

/**
 * @brief Convert response method string to enum
 * 
 * @param method_str String representation ("READ" or "NOTIFY")
 * @return Response method enum value, CONFIG_RESPONSE_METHOD_READ if invalid
 */
config_response_method_t config_response_method_from_string(const char* method_str);

#ifdef __cplusplus
}
#endif

#endif // CONFIG_H