#ifndef ELM327_H
#define ELM327_H

#include "esp_err.h"
#include "host/ble_gap.h"
#include "ble.h"
#include "obd2.h"
#include "freertos/timers.h"

esp_err_t elm327_init(void);
esp_err_t elm327_send_command(const char *cmd, uint16_t len);

void atz_timeout_cb(TimerHandle_t xTimer);
void elm327_data_cb(const uint8_t *data, uint16_t len);
bool elm327_validate_response(const uint8_t *data, uint16_t len);
void elm327_validation_complete(uint16_t conn_handle, bool validated);

#endif // ELM327_H