#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// WEB SERVER FUNCTIONS
// =============================================================================

/**
 * @brief Initialize and start the HTTP server
 * 
 * Starts HTTP server on port 80 with basic configuration page
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t web_server_start(void);

/**
 * @brief Stop the HTTP server
 * 
 * Cleanly stops the HTTP server and frees resources
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t web_server_stop(void);

/**
 * @brief Check if web server is running
 * 
 * @return true if server is active, false otherwise
 */
bool web_server_is_running(void);

/**
 * @brief Get the web configuration URL
 * 
 * Returns the full HTTP URL for accessing the configuration page
 * 
 * @param url_buffer Buffer to store the URL string
 * @param buffer_size Size of the URL buffer
 * @return ESP_OK on success, error code on failure
 */
esp_err_t web_server_get_url(char* url_buffer, size_t buffer_size);

#ifdef __cplusplus
}
#endif

#endif // WEB_SERVER_H