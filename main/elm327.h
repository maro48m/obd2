#ifndef ELM327_H
#define ELM327_H

#include "esp_err.h"

esp_err_t elm327_init(void);
esp_err_t elm327_send_command(const char *cmd, uint16_t len);

#endif // ELM327_H