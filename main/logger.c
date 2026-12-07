#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "logger.h"
#include "types.h"

#define TAG "LOGGER"

// Logging macros
#if LOGGER_VERBOSE_LOGS
    #define LOG_I(tag, format, ...) ESP_LOGI(tag, format, ##__VA_ARGS__)
    #define LOG_D(tag, format, ...) ESP_LOGD(tag, format, ##__VA_ARGS__)
#else
    #define LOG_I(tag, format, ...)
    #define LOG_D(tag, format, ...)
#endif
#define LOG_E(tag, format, ...) ESP_LOGE(tag, format, ##__VA_ARGS__)
#define LOG_W(tag, format, ...) ESP_LOGW(tag, format, ##__VA_ARGS__)

// =============================================================================
// STATIC VARIABLES
// =============================================================================

static bool s_initialized = false;
static bool s_enabled = false;
static SemaphoreHandle_t s_mutex = NULL;
static TimerHandle_t s_flush_timer = NULL;

// Write buffer
static char s_buffer[LOGGER_BUFFER_SIZE];
static size_t s_buffer_used = 0;

// Pending raw response for pairing
static char s_pending_raw[LOGGER_MAX_ENTRY_SIZE];

// Statistics
static size_t s_entry_count = 0;
static uint32_t s_last_flush_time = 0;

// =============================================================================
// FORWARD DECLARATIONS
// =============================================================================

static void flush_timer_callback(TimerHandle_t timer);
static esp_err_t write_buffer_to_file(void);
static esp_err_t rotate_log_if_needed(void);
static size_t get_file_size(void);
static void escape_csv_field(const char* input, char* output, size_t max_len);

// =============================================================================
// INITIALIZATION
// =============================================================================

esp_err_t logger_init(void) {
    if (s_initialized) {
        LOG_W(TAG, "Logger already initialized");
        return ESP_OK;
    }

    // Create mutex
    s_mutex = xSemaphoreCreateMutex();
    if (!s_mutex) {
        LOG_E(TAG, "Failed to create mutex");
        return ESP_ERR_NO_MEM;
    }

    // Initialize buffer
    memset(s_buffer, 0, sizeof(s_buffer));
    s_buffer_used = 0;
    memset(s_pending_raw, 0, sizeof(s_pending_raw));

    // Create flush timer
    s_flush_timer = xTimerCreate(
        "log_flush",
        pdMS_TO_TICKS(LOGGER_FLUSH_INTERVAL_MS),
        pdTRUE,  // Auto-reload
        NULL,
        flush_timer_callback
    );

    if (!s_flush_timer) {
        LOG_E(TAG, "Failed to create flush timer");
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
        return ESP_ERR_NO_MEM;
    }

    // Count existing entries if log file exists
    FILE* file = fopen(LOGGER_FILE_PATH, "r");
    if (file) {
        char line[LOGGER_MAX_ENTRY_SIZE];
        s_entry_count = 0;
        while (fgets(line, sizeof(line), file)) {
            s_entry_count++;
        }
        // Subtract 1 for header line if exists
        if (s_entry_count > 0) {
            s_entry_count--;
        }
        fclose(file);
        LOG_I(TAG, "Found existing log with %zu entries", s_entry_count);
    }

    s_initialized = true;
    s_last_flush_time = (uint32_t)(esp_timer_get_time() / 1000);

    ESP_LOGI(TAG, "Logger initialized, file: %s", LOGGER_FILE_PATH);
    return ESP_OK;
}

void logger_deinit(void) {
    if (!s_initialized) {
        return;
    }

    // Flush any remaining data
    logger_flush();

    // Stop and delete timer
    if (s_flush_timer) {
        xTimerStop(s_flush_timer, portMAX_DELAY);
        xTimerDelete(s_flush_timer, portMAX_DELAY);
        s_flush_timer = NULL;
    }

    // Delete mutex
    if (s_mutex) {
        vSemaphoreDelete(s_mutex);
        s_mutex = NULL;
    }

    s_initialized = false;
    s_enabled = false;
    ESP_LOGI(TAG, "Logger deinitialized");
}

// =============================================================================
// CONTROL
// =============================================================================

void logger_set_enabled(bool enabled) {
    if (!s_initialized) {
        LOG_W(TAG, "Logger not initialized");
        return;
    }

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return;
    }

    bool was_enabled = s_enabled;
    s_enabled = enabled;

    if (enabled && !was_enabled) {
        // Starting logging - start flush timer
        xTimerStart(s_flush_timer, 0);

        // Create file with header if it doesn't exist
        FILE* file = fopen(LOGGER_FILE_PATH, "r");
        if (!file) {
            file = fopen(LOGGER_FILE_PATH, "w");
            if (file) {
                fprintf(file, "timestamp_ms,pid_name,parsed_value,raw_response\n");
                fclose(file);
                LOG_I(TAG, "Created new log file with header");
            }
        } else {
            fclose(file);
        }

        ESP_LOGI(TAG, "Logging ENABLED");
    } else if (!enabled && was_enabled) {
        // Stopping logging - flush and stop timer
        xTimerStop(s_flush_timer, 0);
        xSemaphoreGive(s_mutex);  // Release before flush (flush will take it)
        logger_flush();
        ESP_LOGI(TAG, "Logging DISABLED");
        return;
    }

    xSemaphoreGive(s_mutex);
}

bool logger_is_enabled(void) {
    return s_initialized && s_enabled;
}

esp_err_t logger_get_status(logger_status_t* status) {
    if (!status) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_initialized) {
        memset(status, 0, sizeof(logger_status_t));
        return ESP_OK;
    }

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    status->enabled = s_enabled;
    status->file_size = get_file_size();
    status->entry_count = s_entry_count;
    status->buffer_used = s_buffer_used;
    status->last_flush_time = s_last_flush_time;

    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

// =============================================================================
// LOGGING FUNCTIONS
// =============================================================================

void logger_set_pending_raw(const char* raw_response) {
    if (!raw_response) {
        s_pending_raw[0] = '\0';
        return;
    }
    strncpy(s_pending_raw, raw_response, sizeof(s_pending_raw) - 1);
    s_pending_raw[sizeof(s_pending_raw) - 1] = '\0';
}

const char* logger_get_pending_raw(void) {
    return s_pending_raw;
}

esp_err_t logger_log_pid(const char* pid_name, const char* parsed_value,
                         const char* raw_response) {
    if (!s_initialized || !s_enabled) {
        return ESP_OK;  // Silent return if not logging
    }

    if (!pid_name || !parsed_value) {
        return ESP_ERR_INVALID_ARG;
    }

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    // Get timestamp
    int64_t timestamp = esp_timer_get_time() / 1000;  // Convert to ms

    // Escape CSV fields
    char escaped_pid[64];
    char escaped_value[64];
    char escaped_raw[LOGGER_MAX_ENTRY_SIZE];

    escape_csv_field(pid_name, escaped_pid, sizeof(escaped_pid));
    escape_csv_field(parsed_value, escaped_value, sizeof(escaped_value));

    // Format the fixed part of the row first (timestamp, name, value)
    char entry[LOGGER_MAX_ENTRY_SIZE];
    int prefix_len = snprintf(entry, sizeof(entry), "%lld,%s,%s,",
                              timestamp, escaped_pid, escaped_value);

    // Room left for the raw field, keeping space for '\n' and the terminator.
    // A row must stay shorter than LOGGER_MAX_ENTRY_SIZE: the entry counter
    // and log rotation read the file with fgets() into buffers of that size.
    if (prefix_len <= 0 || (size_t)prefix_len + 2 > sizeof(entry)) {
        xSemaphoreGive(s_mutex);
        return ESP_ERR_INVALID_SIZE;
    }
    size_t raw_room = sizeof(entry) - (size_t)prefix_len - 1;  // incl. terminator
    if (raw_room > sizeof(escaped_raw)) {
        raw_room = sizeof(escaped_raw);
    }

    // A long raw response (multi-frame blocks such as 2101) is truncated
    // instead of dropping the whole row. escape_csv_field() always closes the
    // quotes and never splits a doubled quote, so the truncated field stays
    // valid CSV.
    escape_csv_field(raw_response ? raw_response : "", escaped_raw, raw_room);

    int len = prefix_len + snprintf(entry + prefix_len, sizeof(entry) - (size_t)prefix_len,
                                    "%s\n", escaped_raw);

    if (len <= prefix_len || len >= (int)sizeof(entry)) {
        xSemaphoreGive(s_mutex);
        return ESP_ERR_INVALID_SIZE;
    }

    // Check if buffer has room
    if (s_buffer_used + len >= LOGGER_BUFFER_SIZE - 1) {
        // Buffer full, need to flush first
        xSemaphoreGive(s_mutex);
        logger_flush();
        if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
        // logger_flush() can time out on its own mutex and leave the buffer
        // full; re-check so we never memcpy past the end of s_buffer.
        if (s_buffer_used + len >= LOGGER_BUFFER_SIZE - 1) {
            xSemaphoreGive(s_mutex);
            LOG_W(TAG, "Log buffer still full after flush, dropping entry");
            return ESP_ERR_NO_MEM;
        }
    }

    // Add to buffer
    memcpy(s_buffer + s_buffer_used, entry, len);
    s_buffer_used += len;
    s_entry_count++;

    // Clear pending raw after use: when one response yields several values
    // (custom PIDs reading the same block), only the first row of that
    // response carries raw_response - the following rows leave it empty.
    s_pending_raw[0] = '\0';

    LOG_D(TAG, "Logged: %s = %s", pid_name, parsed_value);

    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

esp_err_t logger_flush(void) {
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    if (s_buffer_used == 0) {
        xSemaphoreGive(s_mutex);
        return ESP_OK;  // Nothing to flush
    }

    // Check if rotation needed before writing
    esp_err_t ret = rotate_log_if_needed();
    if (ret != ESP_OK) {
        LOG_W(TAG, "Rotation check failed: %d", ret);
    }

    // Write buffer to file
    ret = write_buffer_to_file();

    s_last_flush_time = (uint32_t)(esp_timer_get_time() / 1000);

    xSemaphoreGive(s_mutex);
    return ret;
}

// =============================================================================
// DATA EXTRACTION
// =============================================================================

size_t logger_get_size(void) {
    return get_file_size();
}

size_t logger_get_entry_count(void) {
    return s_entry_count;
}

size_t logger_read_chunk(char* buffer, size_t offset, size_t len) {
    if (!buffer || len == 0) {
        return 0;
    }

    // Flush first to ensure all data is in file
    logger_flush();

    FILE* file = fopen(LOGGER_FILE_PATH, "r");
    if (!file) {
        return 0;
    }

    // Seek to offset
    if (fseek(file, offset, SEEK_SET) != 0) {
        fclose(file);
        return 0;
    }

    // Read chunk
    size_t read = fread(buffer, 1, len, file);
    fclose(file);

    return read;
}

esp_err_t logger_clear(void) {
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xSemaphoreTake(s_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    // Clear buffer
    s_buffer_used = 0;
    s_entry_count = 0;

    // Delete file
    remove(LOGGER_FILE_PATH);

    // Create new file with header
    FILE* file = fopen(LOGGER_FILE_PATH, "w");
    if (file) {
        fprintf(file, "timestamp_ms,pid_name,parsed_value,raw_response\n");
        fclose(file);
    }

    ESP_LOGI(TAG, "Log cleared");

    xSemaphoreGive(s_mutex);
    return ESP_OK;
}

// =============================================================================
// STATIC FUNCTIONS
// =============================================================================

static void flush_timer_callback(TimerHandle_t timer) {
    (void)timer;
    logger_flush();
}

static esp_err_t write_buffer_to_file(void) {
    // Caller must hold mutex
    if (s_buffer_used == 0) {
        return ESP_OK;
    }

    FILE* file = fopen(LOGGER_FILE_PATH, "a");
    if (!file) {
        LOG_E(TAG, "Failed to open log file for append");
        return ESP_FAIL;
    }

    size_t written = fwrite(s_buffer, 1, s_buffer_used, file);
    fclose(file);

    if (written != s_buffer_used) {
        LOG_E(TAG, "Write incomplete: %zu of %zu bytes", written, s_buffer_used);
        return ESP_FAIL;
    }

    LOG_I(TAG, "Flushed %zu bytes to file", s_buffer_used);
    s_buffer_used = 0;

    return ESP_OK;
}

static esp_err_t rotate_log_if_needed(void) {
    // Caller must hold mutex
    size_t file_size = get_file_size();

    if (file_size < LOGGER_MAX_FILE_SIZE) {
        return ESP_OK;  // No rotation needed
    }

    LOG_I(TAG, "Log file full (%zu bytes), rotating...", file_size);

    // Simple rotation: delete oldest ~25% by rewriting file
    FILE* old_file = fopen(LOGGER_FILE_PATH, "r");
    if (!old_file) {
        return ESP_FAIL;
    }

    // Create temp file
    const char* temp_path = "/spiffs/obd2_log.tmp";
    FILE* new_file = fopen(temp_path, "w");
    if (!new_file) {
        fclose(old_file);
        return ESP_FAIL;
    }

    // Write header
    fprintf(new_file, "timestamp_ms,pid_name,parsed_value,raw_response\n");

    // Skip header in old file
    char line[LOGGER_MAX_ENTRY_SIZE];
    fgets(line, sizeof(line), old_file);

    // Count lines to skip first 25%
    size_t total_lines = 0;
    while (fgets(line, sizeof(line), old_file)) {
        total_lines++;
    }
    rewind(old_file);
    fgets(line, sizeof(line), old_file);  // Skip header again

    size_t skip_lines = total_lines / 4;
    size_t skipped = 0;
    size_t copied = 0;

    while (fgets(line, sizeof(line), old_file)) {
        if (skipped < skip_lines) {
            skipped++;
            continue;
        }
        fputs(line, new_file);
        copied++;
    }

    fclose(old_file);
    fclose(new_file);

    // Replace old file with new
    remove(LOGGER_FILE_PATH);
    rename(temp_path, LOGGER_FILE_PATH);

    s_entry_count = copied;
    LOG_I(TAG, "Rotation complete: removed %zu entries, kept %zu", skipped, copied);

    return ESP_OK;
}

static size_t get_file_size(void) {
    struct stat st;
    if (stat(LOGGER_FILE_PATH, &st) != 0) {
        return 0;
    }
    return st.st_size;
}

static void escape_csv_field(const char* input, char* output, size_t max_len) {
    if (!input || !output || max_len < 3) {
        if (output && max_len > 0) {
            output[0] = '\0';
        }
        return;
    }

    // Check if escaping needed
    bool needs_quotes = false;
    for (const char* p = input; *p; p++) {
        if (*p == ',' || *p == '"' || *p == '\n' || *p == '\r') {
            needs_quotes = true;
            break;
        }
    }

    if (!needs_quotes) {
        strncpy(output, input, max_len - 1);
        output[max_len - 1] = '\0';
        return;
    }

    // Escape with quotes, doubling internal quotes
    size_t out_idx = 0;
    output[out_idx++] = '"';

    for (const char* p = input; *p && out_idx < max_len - 2; p++) {
        if (*p == '"') {
            if (out_idx < max_len - 3) {
                output[out_idx++] = '"';
                output[out_idx++] = '"';
            }
        } else if (*p == '\r' || *p == '\n') {
            // Replace newlines with space
            output[out_idx++] = ' ';
        } else {
            output[out_idx++] = *p;
        }
    }

    output[out_idx++] = '"';
    output[out_idx] = '\0';
}
