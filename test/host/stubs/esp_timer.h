// Host-test stub for ESP-IDF esp_timer.h
#ifndef STUB_ESP_TIMER_H
#define STUB_ESP_TIMER_H

#include <stdint.h>

// Monotonic-enough for tests: the code under test only uses this for elapsed-time
// logging and header-change throttling
static inline int64_t esp_timer_get_time(void) {
    static int64_t fake_us = 0;
    fake_us += 1000;
    return fake_us;
}

#endif
