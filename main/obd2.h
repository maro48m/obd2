#ifndef OBD2_H
#define OBD2_H

#include "esp_err.h"

// Callback for OBD2 response
typedef void (*obd2_response_cb_t)(const char *pid, const char *value);

// Initialize OBD2 module
esp_err_t obd2_init(obd2_response_cb_t callback);

// Send an OBD2 PID request
esp_err_t obd2_send_pid(const char *pid);

void obd2_parse_response(const uint8_t *data, uint16_t len);

#endif // OBD2_H