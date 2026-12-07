#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// =============================================================================
// CONFIGURATION
// =============================================================================

#define LOGGER_MAX_FILE_SIZE        (256 * 1024)    // 256KB max log file
#define LOGGER_BUFFER_SIZE          (4 * 1024)      // 4KB write buffer
#define LOGGER_FLUSH_INTERVAL_MS    (30 * 1000)     // Flush every 30 seconds
#define LOGGER_MAX_ENTRY_SIZE       256             // Max size of single log entry
#define LOGGER_FILE_PATH            "/spiffs/obd2_log.csv"

// =============================================================================
// DATA TYPES
// =============================================================================

typedef struct {
    bool enabled;
    size_t file_size;
    size_t entry_count;
    size_t buffer_used;
    uint32_t last_flush_time;
} logger_status_t;

// =============================================================================
// INITIALIZATION
// =============================================================================

/**
 * Initialize the logger subsystem
 * Must be called after SPIFFS is mounted
 * @return ESP_OK on success
 */
esp_err_t logger_init(void);

/**
 * Deinitialize the logger, flush any pending data
 */
void logger_deinit(void);

// =============================================================================
// CONTROL
// =============================================================================

/**
 * Enable or disable logging
 * @param enabled true to enable, false to disable
 */
void logger_set_enabled(bool enabled);

/**
 * Check if logging is enabled
 * @return true if enabled
 */
bool logger_is_enabled(void);

/**
 * Get current logger status
 * @param status Pointer to status structure to fill
 * @return ESP_OK on success
 */
esp_err_t logger_get_status(logger_status_t* status);

// =============================================================================
// LOGGING FUNCTIONS
// =============================================================================

/**
 * Store pending raw response for pairing with parsed value
 * Called from elm327.c when raw response is received
 * Truncated to LOGGER_MAX_ENTRY_SIZE - 1 characters (more never fits in a row)
 * @param raw_response The raw ELM327 response string
 */
void logger_set_pending_raw(const char* raw_response);

/**
 * Get the pending raw response
 * @return The stored raw response, or empty string if none
 */
const char* logger_get_pending_raw(void);

/**
 * Log a PID response with its raw data
 *
 * A row is always shorter than LOGGER_MAX_ENTRY_SIZE: a raw response that
 * does not fit (long multi-frame blocks) is truncated, the row is kept.
 * The pending raw response is consumed by the first row, so when one
 * response yields several values only the first row carries it.
 *
 * @param pid_name Name of the PID (e.g., "RPM", "SPEED")
 * @param parsed_value Parsed/formatted value string
 * @param raw_response Raw hex response from ELM327
 * @return ESP_OK on success
 */
esp_err_t logger_log_pid(const char* pid_name, const char* parsed_value,
                         const char* raw_response);

/**
 * Flush the write buffer to file
 * @return ESP_OK on success
 */
esp_err_t logger_flush(void);

// =============================================================================
// DATA EXTRACTION
// =============================================================================

/**
 * Get current log file size in bytes
 * @return File size, or 0 if no log file
 */
size_t logger_get_size(void);

/**
 * Get number of log entries
 * @return Entry count
 */
size_t logger_get_entry_count(void);

/**
 * Read a chunk of log data for streaming
 * @param buffer Buffer to read into
 * @param offset Byte offset to start reading from
 * @param len Maximum bytes to read
 * @return Number of bytes actually read, 0 if EOF or error
 */
size_t logger_read_chunk(char* buffer, size_t offset, size_t len);

/**
 * Clear all log data
 * @return ESP_OK on success
 */
esp_err_t logger_clear(void);

#ifdef __cplusplus
}
#endif

#endif /* LOGGER_H */
