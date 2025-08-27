#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include "esp_err.h"
#include "cJSON.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// WEB SERVER MANAGEMENT FUNCTIONS
// =============================================================================

/**
 * @brief Initialize and start the enhanced web server
 * 
 * Starts the HTTP server with all endpoints for device and PID configuration.
 * Includes enhanced functionality for saving/clearing configurations.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t web_server_start(void);

/**
 * @brief Stop the web server
 * 
 * Stops the HTTP server and cleans up resources.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t web_server_stop(void);

/**
 * @brief Check if web server is currently running
 * 
 * @return true if server is running, false otherwise
 */
bool web_server_is_running(void);

/**
 * @brief Get the web server URL
 * 
 * Copies the complete URL where the web interface can be accessed into the provided buffer.
 * 
 * @param url_buffer Buffer to store the URL string
 * @param buffer_size Size of the URL buffer
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if server not running, 
 *         ESP_ERR_INVALID_ARG for invalid parameters, ESP_ERR_INVALID_SIZE if buffer too small
 */
esp_err_t web_server_get_url(char* url_buffer, size_t buffer_size);

// =============================================================================
// ENHANCED CONFIGURATION FUNCTIONS
// =============================================================================

/**
 * @brief Write web configuration data received from web interface to config file
 * 
 * This function processes JSON configuration data from the web interface and 
 * writes it to the persistent configuration file using the existing config system.
 * It handles PID configurations including display types, ranges, and enable/disable states.
 * 
 * Features:
 * - Processes JSON array of PID configurations from web interface
 * - Updates web PID configuration storage
 * - Saves to persistent configuration file via config_save()
 * - Supports display types: gauge, bar, numeric
 * - Handles min/max ranges for gauges and bars
 * - Manages enable/disable states for each PID
 * 
 * @param config_data JSON object containing configuration data from web interface
 * @return ESP_OK on success, error code on failure
 */
esp_err_t write_web_config_to_file(cJSON *config_data);

/**
 * @brief Clear complete device configuration (enhanced version)
 * 
 * Clears both the device configuration and web PID configurations,
 * providing a complete reset of the system. This is more comprehensive
 * than the basic config_clear() function.
 * 
 * Features:
 * - Clears device configuration (Bluetooth device info)
 * - Clears all web PID configurations  
 * - Clears persistent configuration file
 * - Resets internal web PID storage
 * - Saves cleared state to NVS
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t clear_device_configuration(void);

#ifdef __cplusplus
}
#endif

#endif // WEB_SERVER_H