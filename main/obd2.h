#ifndef OBD2_H
#define OBD2_H

#include "esp_err.h"
#include "types.h"           // Include common types

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// INITIALIZATION FUNCTIONS
// =============================================================================

/**
 * @brief Initialize the OBD2 system
 * 
 * @param callback Response callback function (uses obd2_response_cb_t from types.h)
 * @return ESP_OK on success, error code on failure
 */
esp_err_t obd2_init(obd2_response_cb_t callback);

// =============================================================================
// PID MANAGEMENT FUNCTIONS
// =============================================================================

/**
 * @brief Get the total number of available PIDs
 * 
 * @return Number of PIDs available
 */
size_t obd2_get_pid_count(void);

/**
 * @brief Get PID request string by index
 * 
 * @param index PID index (0 to obd2_get_pid_count()-1)
 * @return PID request string (e.g., "010C"), or NULL if invalid index
 */
const char* obd2_get_pid_request(size_t index);

/**
 * @brief Get PID name by index
 * 
 * @param index PID index (0 to obd2_get_pid_count()-1)
 * @return PID name (e.g., "RPM"), or NULL if invalid index
 */
const char* obd2_get_pid_name(size_t index);

/**
 * @brief Get PID unit by index
 * 
 * @param index PID index (0 to obd2_get_pid_count()-1)
 * @return PID unit (e.g., "rpm"), or NULL if invalid index
 */
const char* obd2_get_pid_unit(size_t index);

/**
 * @brief Send PID request by index
 * 
 * @param index PID index (0 to obd2_get_pid_count()-1)
 * @return ESP_OK on success, error code on failure
 */
esp_err_t obd2_send_pid_by_index(size_t index);

// =============================================================================
// DIRECT PID FUNCTIONS (Legacy)
// =============================================================================

/**
 * @brief Send a PID request directly
 * 
 * @param pid PID request string (e.g., "010C")
 * @return ESP_OK on success, error code on failure
 */
esp_err_t obd2_send_pid(const char *pid);

/**
 * @brief Parse OBD2 response data
 * 
 * @param data Raw response data
 * @param len Data length
 */
void obd2_parse_response(const uint8_t *data, uint16_t len);

// =============================================================================
// ELM327 COMMAND TRACKING
// =============================================================================

/**
 * @brief Track ELM327 command for state-aware parsing
 * 
 * This function helps the parser understand the current ELM327 configuration
 * state (echo, linefeeds, spaces, etc.) for better response parsing.
 * 
 * @param command ELM327 command string (e.g., "ATE0", "ATL1")
 */
void obd2_track_elm327_command(const char *command);
void clear_obd2_static_buffers(void);
esp_err_t transform_pid_value(const char *hex_data, 
                              uint8_t data_bytes,
                              float pre_offset,
                              float scale, 
                              float post_offset,
                              uint8_t decimal_places,
                              char *output, 
                              size_t output_size);

esp_err_t discover_supported_pids(void);
esp_err_t parse_pid_support_response(const char *response_pid, const char *hex_data);                              

const char* obd2_get_pid_response(size_t index);
bool obd2_is_pid_supported(size_t index);
bool obd2_is_pid_custom(size_t index);
size_t obd2_find_pid_by_request(const char* request_pid);
size_t obd2_get_supported_pid_count(void);
#ifdef __cplusplus
}
#endif

#endif // OBD2_H