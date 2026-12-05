// Host-test stub for ESP-IDF esp_log.h
#ifndef STUB_ESP_LOG_H
#define STUB_ESP_LOG_H

#include <stdio.h>

// Quiet by default so test output stays readable; define STUB_LOG_VERBOSE to see them
#ifdef STUB_LOG_VERBOSE
#define STUB_LOG(level, tag, format, ...) \
    fprintf(stderr, "[" level "] %s: " format "\n", tag, ##__VA_ARGS__)
#else
#define STUB_LOG(level, tag, format, ...) ((void)0)
#endif

#define ESP_LOGE(tag, format, ...) STUB_LOG("E", tag, format, ##__VA_ARGS__)
#define ESP_LOGW(tag, format, ...) STUB_LOG("W", tag, format, ##__VA_ARGS__)
#define ESP_LOGI(tag, format, ...) STUB_LOG("I", tag, format, ##__VA_ARGS__)
#define ESP_LOGD(tag, format, ...) STUB_LOG("D", tag, format, ##__VA_ARGS__)
#define ESP_LOGV(tag, format, ...) STUB_LOG("V", tag, format, ##__VA_ARGS__)

#endif
