#ifndef OBD2_H
#define OBD2_H

#include "esp_err.h"

// Callback for OBD2 responses
typedef void (*obd2_response_cb_t)(const char *pid_name, const char *value);

// Initialization
esp_err_t obd2_init(obd2_response_cb_t callback);

// PID management functions
size_t obd2_get_pid_count(void);
const char* obd2_get_pid_request(size_t index);
const char* obd2_get_pid_name(size_t index);
const char* obd2_get_pid_unit(size_t index);
esp_err_t obd2_send_pid_by_index(size_t index);

// Direct PID functions (legacy)
esp_err_t obd2_send_pid(const char *pid);
void obd2_parse_response(const uint8_t *data, uint16_t len);

// ELM327 command tracking for state-aware parsing
void obd2_track_elm327_command(const char *command);

#endif // OBD2_H