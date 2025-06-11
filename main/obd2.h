#ifndef OBD2_H
#define OBD2_H

#include "esp_err.h"

// Callback for OBD2 responses
typedef void (*obd2_response_cb_t)(const char *pid_name, const char *value);

esp_err_t obd2_init(obd2_response_cb_t callback);
esp_err_t obd2_send_pid(const char *pid);
void obd2_parse_response(const uint8_t *data, uint16_t len);

#endif // OBD2_H