#ifndef ELM327_H
#define ELM327_H

#include "esp_err.h"

// Initialize ELM327 communication
esp_err_t elm327_init(void);

// Send an ELM327 command (AT or PID)
esp_err_t elm327_send_command(const char *cmd, uint16_t len);

#endif // ELM327_H