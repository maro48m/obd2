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
 * @brief Get the total number of available PIDs (built-in plus custom)
 *
 * @return Number of PIDs available
 */
size_t obd2_get_pid_count(void);

/**
 * @brief Get the number of built-in PIDs
 *
 * Indices below this value address the built-in table; indices from here up to
 * obd2_get_pid_count() address user-defined PIDs.
 */
size_t obd2_get_builtin_pid_count(void);

/**
 * @brief Translate a table index saved with an older built-in table
 *
 * Built-in entries are only ever added or removed at the end of the table, so
 * indices below both counts are unchanged, indices of removed built-ins have no
 * equivalent and custom PIDs move by the difference in the built-in count.
 *
 * @param index               Index saved in the configuration
 * @param saved_builtin_count Built-in count when the index was saved
 * @return Index in the current table, or SIZE_MAX if the built-in PID was removed
 */
size_t obd2_migrate_pid_index(size_t index, size_t saved_builtin_count);

/**
 * @brief Register the user-defined PIDs with the OBD2 module
 *
 * Appends the given entries after the built-in table so they can be requested
 * and parsed like any other PID. Replaces any previously registered set.
 *
 * The entries' string fields are referenced, not copied, so the caller must
 * keep them alive (config.c owns them for the lifetime of the run) and must
 * call this again after any move that invalidates those pointers.
 *
 * @param entries Custom PID definitions, may be NULL when count is 0
 * @param count   Number of entries, at most MAX_CUSTOM_PIDS
 * @return ESP_OK on success
 */
esp_err_t obd2_set_custom_pids(const custom_pid_entry_t *entries, size_t count);

pid_info_t* obd2_get_pid_info(size_t index);

// =============================================================================
// REQUEST SCHEDULER - one ELM327 command in flight
// =============================================================================

/**
 * @brief Request a PID value by index
 *
 * Non-blocking. When the PID needs a different CAN header, "ATSH<header>" is
 * sent first; when it needs a different receive filter (see
 * obd2_rx_filter_for_header), "ATCRA<id>" or a plain "ATCRA" follows. Each
 * setup command must be answered "OK" before the next one. While a request
 * is in progress the index is stored as the next one to send; a newer call
 * replaces it, so only the latest request is kept.
 *
 * @param index PID index (0 to obd2_get_pid_count()-1)
 * @return ESP_OK when sent or queued as next, ESP_ERR_INVALID_ARG for a bad
 *         index or header, ESP_ERR_INVALID_STATE when the ELM327 is not ready,
 *         or the send error
 */
esp_err_t obd2_request_pid(size_t index);

/**
 * @brief Called by elm327.c when the command in flight got its reply (READY state)
 *
 * @param response Reply with the prompt and trailing CR/LF removed; may be empty
 */
void obd2_on_command_complete(const char *response);

/**
 * @brief Called by elm327.c when the command in flight got no reply in time
 */
void obd2_on_command_timeout(void);

/**
 * @brief Drop any request in progress and reset the tracked CAN header
 *
 * Called on disconnect and when the ELM327 initialization (ATZ) completes.
 */
void obd2_on_link_reset(void);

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
// Clears the parser's line/working/code/data buffers. obd2_parse_response()
// calls it itself after the last callback; callers need not.
void clear_obd2_static_buffers(void);

/**
 * @brief Decode one field of a PID answer into text
 *
 * raw = data_bytes (1-4) big-endian bytes from start_byte; with bit_mask != 0
 * raw = (raw & bit_mask) >> trailing zeros of the mask (mask bits above
 * data_bytes * 8 are dropped; an empty result is an error), field width = bit
 * length of the shifted mask (else data_bytes * 8); is_signed = two's complement
 * in that width; then (value + pre_offset) * scale + post_offset in double.
 *
 * @return ESP_OK, ESP_ERR_INVALID_SIZE (too little data) or ESP_ERR_INVALID_ARG;
 *         on error output holds "ERR"
 */
esp_err_t transform_pid_value(const char *hex_data,
                              uint8_t data_bytes,
                              uint8_t start_byte,
                              bool is_signed,
                              uint32_t bit_mask,
                              float pre_offset,
                              float scale,
                              float post_offset,
                              uint8_t decimal_places,
                              char *output,
                              size_t output_size);

esp_err_t discover_supported_pids(void);

/**
 * @brief Decode a "PIDs supported" answer and mark the PIDs in the table
 *
 * Used for the 0100/0120/0140/0160 queries sent during ELM327 initialization.
 * Only updates is_supported - it does not invoke the response callback, so
 * the UI and logger are not touched.
 *
 * @param request_pid The query that was sent ("0100", "0120", ...)
 * @param response    Raw adapter response (may contain "SEARCHING...", CR/LF, '>')
 * @return ESP_OK when a bitmap was decoded, ESP_ERR_NOT_FOUND when the response
 *         holds no answer for this range (e.g. NO DATA), ESP_ERR_INVALID_ARG for
 *         a request that is not a "PIDs supported" query
 */
esp_err_t obd2_process_support_response(const char *request_pid, const char *response);

const char* obd2_get_pid_response(size_t index);
bool obd2_is_pid_supported(size_t index);
bool obd2_is_pid_custom(size_t index);
size_t obd2_find_pid_by_request(const char* request_pid);
size_t obd2_get_supported_pid_count(void);

const char* obd2_get_current_header(void);

/** Size of a receive filter string: 3 hex chars + NUL */
#define OBD2_RX_FILTER_LEN 4

/**
 * @brief CAN receive filter needed for a request header
 *
 * Only 11-bit headers (exactly 3 hex chars, 000-7F7) are valid. 7DF and the
 * physical ECU addresses 7E0-7E7 answer on 7E8-7EF, which the ELM327 accepts
 * by default: out = "". Any other header answers on header + 8 (Kia/Hyundai and
 * ISO 15765-4 convention): out = that ID, e.g. "7C6" -> "7CE".
 *
 * @param header Request header (case-insensitive)
 * @param out    OBD2_RX_FILTER_LEN bytes, may be NULL (validation only)
 * @return false for an invalid header (out untouched)
 */
bool obd2_rx_filter_for_header(const char *header, char *out);

/** Receive filter the adapter uses now ("" = default, "?" = unknown) */
const char* obd2_get_current_rx_filter(void);

void obd2_init_header_state(void);
#ifdef __cplusplus
}
#endif

#endif // OBD2_H