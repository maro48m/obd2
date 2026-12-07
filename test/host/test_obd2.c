// Host tests for the OBD2 value parser and the PID table (built-in + custom).
//
// obd2.c is compiled directly against the stubs in stubs/, so these tests run on
// a workstation with no ESP32 and no hardware. Functions that talk to the ELM327
// are stubbed out below.
//
// Build and run:  make -C test/host

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "obd2.h"
#include "types.h"

// =============================================================================
// TEST HARNESS
// =============================================================================

static int tests_run = 0;
static int tests_failed = 0;

#define CHECK(cond, fmt, ...)                                               \
    do {                                                                    \
        tests_run++;                                                        \
        if (!(cond)) {                                                      \
            tests_failed++;                                                 \
            printf("  FAIL %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__); \
        }                                                                   \
    } while (0)

#define CHECK_STR(actual, expected)                                         \
    CHECK(strcmp((actual), (expected)) == 0,                                \
          "expected \"%s\", got \"%s\"", (expected), (actual))

// =============================================================================
// STUBS for the ELM327 transport - commands are recorded instead of sent
// =============================================================================

#define MAX_SENT 32
static char sent_commands[MAX_SENT][32];
static int sent_total = 0;
static esp_err_t stub_send_result = ESP_OK;
static bool stub_connected = true;

esp_err_t elm327_send_command(const char *cmd, uint16_t len) {
    if (stub_send_result != ESP_OK) {
        return stub_send_result;
    }
    if (sent_total < MAX_SENT) {
        snprintf(sent_commands[sent_total], sizeof(sent_commands[0]), "%.*s", (int)len, cmd);
    }
    sent_total++;
    return ESP_OK;
}
bool elm327_is_connected(void) { return stub_connected; }
bool elm327_is_ready(void) { return stub_connected; }

static void sent_reset(void) {
    sent_total = 0;
    stub_send_result = ESP_OK;
    stub_connected = true;
}

static int sent_count(void) { return sent_total; }

static const char *sent_at(int i) {
    return (i >= 0 && i < sent_total && i < MAX_SENT) ? sent_commands[i] : "";
}

// =============================================================================
// transform_pid_value - the universal (raw + pre) * scale + post formula
// =============================================================================

static void test_transform_single_byte(void) {
    char out[32];

    // Vehicle Speed 0x010D: raw km/h, no scaling
    CHECK(transform_pid_value("4B", 1, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "speed parse");
    CHECK_STR(out, "75");

    // Coolant temperature 0x0105: raw - 40, in degrees C
    CHECK(transform_pid_value("5A", 1, 0, false, 0, 0, 1, -40, 0, out, sizeof(out)) == ESP_OK, "coolant parse");
    CHECK_STR(out, "50");

    // Below freezing: raw 0x00 maps to -40 C
    CHECK(transform_pid_value("00", 1, 0, false, 0, 0, 1, -40, 0, out, sizeof(out)) == ESP_OK, "coolant min");
    CHECK_STR(out, "-40");

    // Engine load 0x0104: raw * 100/255, one decimal
    CHECK(transform_pid_value("FF", 1, 0, false, 0, 0, 0.3922f, 0, 1, out, sizeof(out)) == ESP_OK, "load parse");
    CHECK_STR(out, "100.0");
}

static void test_transform_two_bytes(void) {
    char out[32];

    // Engine RPM 0x010C: ((A*256)+B) / 4
    CHECK(transform_pid_value("0FA0", 2, 0, false, 0, 0, 0.25f, 0, 0, out, sizeof(out)) == ESP_OK, "rpm parse");
    CHECK_STR(out, "1000");

    // Idle around 750 rpm
    CHECK(transform_pid_value("0BB8", 2, 0, false, 0, 0, 0.25f, 0, 0, out, sizeof(out)) == ESP_OK, "rpm idle");
    CHECK_STR(out, "750");

    // MAF 0x0110: ((A*256)+B) / 100, two decimals
    CHECK(transform_pid_value("1A2B", 2, 0, false, 0, 0, 0.01f, 0, 2, out, sizeof(out)) == ESP_OK, "maf parse");
    CHECK_STR(out, "66.99");
}

static void test_transform_start_byte(void) {
    char out[32];

    // start_byte skips leading bytes: read the second byte of "FF4B"
    CHECK(transform_pid_value("FF4B", 1, 1, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "start_byte 1");
    CHECK_STR(out, "75");

    // Read bytes 2-3 of a four-byte payload
    CHECK(transform_pid_value("00000FA0", 2, 2, false, 0, 0, 0.25f, 0, 0, out, sizeof(out)) == ESP_OK, "start_byte 2");
    CHECK_STR(out, "1000");
}

static void test_transform_four_bytes(void) {
    char out[32];

    CHECK(transform_pid_value("00000100", 4, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "4-byte parse");
    CHECK_STR(out, "256");

    // Top bit set - must not be treated as a negative number
    CHECK(transform_pid_value("80000000", 4, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "4-byte high bit");
    CHECK_STR(out, "2147483648");
}

static void test_transform_pre_offset(void) {
    char out[32];

    // Short fuel trim 0x0106: (raw - 128) * 100/128
    CHECK(transform_pid_value("80", 1, 0, false, 0, -128, 0.78125f, 0, 1, out, sizeof(out)) == ESP_OK, "trim zero");
    CHECK_STR(out, "0.0");

    CHECK(transform_pid_value("00", 1, 0, false, 0, -128, 0.78125f, 0, 1, out, sizeof(out)) == ESP_OK, "trim min");
    CHECK_STR(out, "-100.0");
}

static void test_transform_rejects_short_data(void) {
    char out[32];

    // Two-byte PID given one byte of data
    CHECK(transform_pid_value("0F", 2, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_SIZE,
          "short data must be rejected");
    CHECK_STR(out, "ERR");

    // start_byte pushes the read past the end of the payload
    CHECK(transform_pid_value("4B", 1, 4, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_SIZE,
          "start_byte past end must be rejected");
    CHECK_STR(out, "ERR");

    // Empty payload
    CHECK(transform_pid_value("", 1, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_SIZE,
          "empty data must be rejected");
    CHECK_STR(out, "ERR");
}

static void test_transform_rejects_bad_width(void) {
    char out[32];

    // Only 1-4 byte reads are defined
    snprintf(out, sizeof(out), "stale");
    CHECK(transform_pid_value("0F", 0, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_ARG,
          "0-byte width must be rejected");
    CHECK_STR(out, "ERR");

    snprintf(out, sizeof(out), "stale");
    CHECK(transform_pid_value("0F0F0F0F0F", 5, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_ARG,
          "5-byte width must be rejected");
    CHECK_STR(out, "ERR");

    // Not hex: sscanf reads nothing
    snprintf(out, sizeof(out), "stale");
    CHECK(transform_pid_value("ZZ", 1, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_ARG,
          "non-hex data must be rejected");
    CHECK_STR(out, "ERR");
}

static void test_transform_three_bytes(void) {
    char out[32];

    CHECK(transform_pid_value("0F0F0F", 3, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK,
          "3-byte width must be accepted");
    CHECK_STR(out, "986895");

    CHECK(transform_pid_value("00FFFFFF", 3, 1, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK,
          "3-byte read at start_byte 1");
    CHECK_STR(out, "16777215");
}

static void test_transform_signed(void) {
    char out[32];

    // int8
    CHECK(transform_pid_value("FF", 1, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int8 -1");
    CHECK_STR(out, "-1");
    CHECK(transform_pid_value("80", 1, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int8 min");
    CHECK_STR(out, "-128");
    CHECK(transform_pid_value("7F", 1, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int8 max");
    CHECK_STR(out, "127");

    // int16, e.g. BMS current x0.1 A
    CHECK(transform_pid_value("FF38", 2, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int16 -200");
    CHECK_STR(out, "-200");
    CHECK(transform_pid_value("FF38", 2, 0, true, 0, 0, 0.1f, 0, 1, out, sizeof(out)) == ESP_OK, "int16 scaled");
    CHECK_STR(out, "-20.0");
    CHECK(transform_pid_value("0064", 2, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int16 positive");
    CHECK_STR(out, "100");

    // int24
    CHECK(transform_pid_value("FFFFFE", 3, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int24 -2");
    CHECK_STR(out, "-2");
    CHECK(transform_pid_value("800000", 3, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int24 min");
    CHECK_STR(out, "-8388608");
    CHECK(transform_pid_value("7FFFFF", 3, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int24 max");
    CHECK_STR(out, "8388607");

    // int32 without a mask (width 32: no 1u << 32)
    CHECK(transform_pid_value("80000000", 4, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int32 min");
    CHECK_STR(out, "-2147483648");
    CHECK(transform_pid_value("FFFFFFFF", 4, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int32 -1");
    CHECK_STR(out, "-1");
    CHECK(transform_pid_value("00000064", 4, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int32 positive");
    CHECK_STR(out, "100");

    // Offsets apply to the signed value
    CHECK(transform_pid_value("FF", 1, 0, true, 0, 1, 2, 3, 0, out, sizeof(out)) == ESP_OK, "signed + formula");
    CHECK_STR(out, "3");   // (-1 + 1) * 2 + 3
}

static void test_transform_bit_mask(void) {
    char out[32];

    // Single bit flag 0x08
    CHECK(transform_pid_value("08", 1, 0, false, 0x08, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "bit set");
    CHECK_STR(out, "1");
    CHECK(transform_pid_value("F7", 1, 0, false, 0x08, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "bit clear");
    CHECK_STR(out, "0");
    CHECK(transform_pid_value("FF0C", 1, 1, false, 0x08, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "bit at start_byte");
    CHECK_STR(out, "1");

    // Multi-bit field shifted down: nibble 0x0F00 of a 2-byte read
    CHECK(transform_pid_value("0A50", 2, 0, false, 0x0F00, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "nibble");
    CHECK_STR(out, "10");
    CHECK(transform_pid_value("F3FF", 2, 0, false, 0x0F00, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "nibble other bits");
    CHECK_STR(out, "3");

    // Mask + sign: 4-bit two's complement field
    CHECK(transform_pid_value("0A50", 2, 0, true, 0x0F00, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "signed nibble neg");
    CHECK_STR(out, "-6");
    CHECK(transform_pid_value("0750", 2, 0, true, 0x0F00, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "signed nibble pos");
    CHECK_STR(out, "7");

    // Full 32-bit mask behaves like no mask
    CHECK(transform_pid_value("80000000", 4, 0, false, 0xFFFFFFFFu, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "mask32");
    CHECK_STR(out, "2147483648");
    CHECK(transform_pid_value("80000000", 4, 0, true, 0xFFFFFFFFu, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "mask32 signed");
    CHECK_STR(out, "-2147483648");
    CHECK(transform_pid_value("FFFFFFFF", 4, 0, true, 0xFFFFFFFFu, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "mask32 signed -1");
    CHECK_STR(out, "-1");

    // Top bit only
    CHECK(transform_pid_value("80000000", 4, 0, false, 0x80000000u, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "top bit");
    CHECK_STR(out, "1");

    // Mask with a gap (config rejects it): bits are cut out and shifted, not compacted
    CHECK(transform_pid_value("0F", 1, 0, false, 0x0A, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "gapped mask");
    CHECK_STR(out, "5");
    // ... signed: width 3 (bit length of 0b101), sign bit set -> -3
    CHECK(transform_pid_value("0F", 1, 0, true, 0x0A, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "gapped mask signed");
    CHECK_STR(out, "-3");

    // Mask wider than the data: clipped to the 16 read bits, sign bit is bit 15
    CHECK(transform_pid_value("FFFF", 2, 0, true, 0xFFFFFFFFu, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK,
          "mask clipped to data width");
    CHECK_STR(out, "-1");

    // Mask entirely above the data selects nothing
    snprintf(out, sizeof(out), "stale");
    CHECK(transform_pid_value("FF", 1, 0, false, 0x0100, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_ARG,
          "mask outside the data must be rejected");
    CHECK_STR(out, "ERR");
}

static void test_transform_rejects_non_hex(void) {
    char out[32];

    snprintf(out, sizeof(out), "stale");
    CHECK(transform_pid_value("001Z", 2, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_ARG,
          "half-hex byte must be rejected");
    CHECK_STR(out, "ERR");

    snprintf(out, sizeof(out), "stale");
    CHECK(transform_pid_value("-1", 1, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_ARG,
          "sign character must be rejected");
    CHECK_STR(out, "ERR");

    snprintf(out, sizeof(out), "stale");
    CHECK(transform_pid_value(" F", 1, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_ERR_INVALID_ARG,
          "space must be rejected");
    CHECK_STR(out, "ERR");
}

static void test_transform_negative_zero(void) {
    char out[32];

    // -3 * 0.1 = -0.3 rounds to zero: no "-0"
    CHECK(transform_pid_value("FFFD", 2, 0, true, 0, 0, 0.1f, 0, 0, out, sizeof(out)) == ESP_OK, "-0.3 -> 0");
    CHECK_STR(out, "0");

    CHECK(transform_pid_value("FFFF", 2, 0, true, 0, 0, 0.01f, 0, 1, out, sizeof(out)) == ESP_OK, "-0.01 -> 0.0");
    CHECK_STR(out, "0.0");

    // A real negative value keeps its sign
    CHECK(transform_pid_value("FFF6", 2, 0, true, 0, 0, 0.1f, 0, 1, out, sizeof(out)) == ESP_OK, "-1.0 stays");
    CHECK_STR(out, "-1.0");
}

static void test_transform_double_precision(void) {
    char out[32];

    // Above 2^24 a float would round these
    CHECK(transform_pid_value("7FFFFFFF", 4, 0, true, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "int32 max");
    CHECK_STR(out, "2147483647");
    CHECK(transform_pid_value("FFFFFFFF", 4, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "uint32 max");
    CHECK_STR(out, "4294967295");
    CHECK(transform_pid_value("01000001", 4, 0, false, 0, 0, 1, 0, 0, out, sizeof(out)) == ESP_OK, "2^24 + 1");
    CHECK_STR(out, "16777217");
}

// =============================================================================
// Built-in PID table lookup
// =============================================================================

static void test_builtin_table(void) {
    size_t builtin = obd2_get_builtin_pid_count();
    CHECK(builtin > 100, "expected a populated built-in table, got %zu", builtin);
    CHECK(obd2_get_pid_count() == builtin, "with no custom PIDs the counts must match");

    size_t rpm = obd2_find_pid_by_request("010C");
    CHECK(rpm != SIZE_MAX, "Engine RPM must be in the table");

    pid_info_t *info = obd2_get_pid_info(rpm);
    CHECK(info != NULL, "PID info for a valid index must not be NULL");
    if (info) {
        CHECK_STR(info->request_pid, "010C");
        CHECK_STR(info->response_pid, "410C");
    }

    CHECK(obd2_find_pid_by_request("ZZZZ") == SIZE_MAX, "unknown PID must not be found");
    CHECK(obd2_find_pid_by_request(NULL) == SIZE_MAX, "NULL request must not be found");

    // Out-of-range indices must be refused, not read past the table
    CHECK(obd2_get_pid_info(builtin + 999) == NULL, "out-of-range index must return NULL");
    CHECK(obd2_get_pid_response(builtin + 999) == NULL, "out-of-range response must return NULL");
    CHECK(obd2_is_pid_supported(builtin + 999) == false, "out-of-range support must be false");
}

static void test_builtin_pids_are_not_custom(void) {
    // The old heuristic reported every manufacturer PID (those with a header, or
    // a request not starting with "01") as custom
    size_t mode21 = obd2_find_pid_by_request("2110");
    if (mode21 != SIZE_MAX) {
        CHECK(obd2_is_pid_custom(mode21) == false,
              "a built-in Mode 21 PID must not be reported as custom");
    }

    size_t rpm = obd2_find_pid_by_request("010C");
    CHECK(obd2_is_pid_custom(rpm) == false, "a built-in Mode 01 PID must not be custom");
}

// =============================================================================
// Custom PID registration
// =============================================================================

// Fills an entry in place and points its info fields at its own buffers, the
// same contract config.c's custom_pid_bind() implements.
static void init_entry(custom_pid_entry_t *e, const char *name, const char *request,
                       const char *response, const char *unit, const char *header) {
    memset(e, 0, sizeof(*e));

    snprintf(e->name, sizeof(e->name), "%s", name);
    snprintf(e->request_pid, sizeof(e->request_pid), "%s", request);
    snprintf(e->response_pid, sizeof(e->response_pid), "%s", response);
    snprintf(e->unit, sizeof(e->unit), "%s", unit);
    snprintf(e->header, sizeof(e->header), "%s", header);

    e->info.name = e->name;
    e->info.request_pid = e->request_pid;
    e->info.response_pid = e->response_pid;
    e->info.unit = e->unit;
    e->info.header = e->header;
    e->info.data_bytes = 2;
    e->info.scale = 1.0f;
    e->info.decimal_places = 1;
    e->info.is_supported = true;
}

static void test_custom_pid_registration(void) {
    size_t builtin = obd2_get_builtin_pid_count();

    // Entries must outlive the call: obd2 stores pointers into their buffers
    static custom_pid_entry_t entries[2];
    init_entry(&entries[0], "Boost Pressure", "2201", "6201", "kPa", "7E0");
    init_entry(&entries[1], "Oil Temp", "2202", "6202", "C", "7E0");

    CHECK(obd2_set_custom_pids(entries, 2) == ESP_OK, "registering two custom PIDs must succeed");
    CHECK(obd2_get_pid_count() == builtin + 2, "table must grow by the custom PID count");
    CHECK(obd2_get_builtin_pid_count() == builtin, "built-in count must not change");

    // Custom PIDs are addressable like any other
    size_t boost = obd2_find_pid_by_request("2201");
    CHECK(boost == builtin, "first custom PID must sit right after the built-ins");
    CHECK(obd2_is_pid_custom(boost) == true, "a registered custom PID must report as custom");

    pid_info_t *info = obd2_get_pid_info(boost);
    CHECK(info != NULL, "custom PID info must be reachable");
    if (info) {
        CHECK_STR(info->name, "Boost Pressure");
        CHECK_STR(info->request_pid, "2201");
        CHECK_STR(info->unit, "kPa");
        CHECK_STR(info->header, "7E0");
    }

    const char *response = obd2_get_pid_response(boost);
    CHECK(response != NULL && strcmp(response, "6201") == 0, "custom response PID must match");

    // The slot just past the last custom PID is still out of range
    CHECK(obd2_get_pid_info(builtin + 2) == NULL, "index past the custom PIDs must be NULL");
}

static void test_custom_pid_replacement(void) {
    size_t builtin = obd2_get_builtin_pid_count();

    static custom_pid_entry_t single;
    init_entry(&single, "Only One", "2203", "6203", "V", "7E0");

    // Registering again replaces the previous set rather than appending
    CHECK(obd2_set_custom_pids(&single, 1) == ESP_OK, "re-registering must succeed");
    CHECK(obd2_get_pid_count() == builtin + 1, "table must shrink back to one custom PID");
    CHECK(obd2_find_pid_by_request("2201") == SIZE_MAX, "replaced custom PID must be gone");
    CHECK(obd2_find_pid_by_request("2203") == builtin, "new custom PID must be addressable");

    // Clearing them leaves only the built-ins
    CHECK(obd2_set_custom_pids(NULL, 0) == ESP_OK, "clearing custom PIDs must succeed");
    CHECK(obd2_get_pid_count() == builtin, "table must return to the built-in size");
    CHECK(obd2_find_pid_by_request("2203") == SIZE_MAX, "cleared custom PID must be gone");
}

static void test_custom_pid_limits(void) {
    static custom_pid_entry_t one;
    init_entry(&one, "X", "2210", "6210", "", "");

    CHECK(obd2_set_custom_pids(&one, MAX_CUSTOM_PIDS + 1) == ESP_ERR_INVALID_ARG,
          "more than MAX_CUSTOM_PIDS must be rejected");
    CHECK(obd2_set_custom_pids(NULL, 1) == ESP_ERR_INVALID_ARG,
          "a NULL array with a non-zero count must be rejected");

    // A rejected call must not have changed the table
    CHECK(obd2_get_pid_count() == obd2_get_builtin_pid_count(),
          "a rejected registration must leave the table untouched");
}

// =============================================================================
// obd2_parse_response - full path from raw ELM327 text to the callback
// =============================================================================

static size_t last_cb_index;
static char last_cb_name[64];
static char last_cb_value[256];

static void capture_response(size_t index, const char *name, const char *value) {
    last_cb_index = index;
    snprintf(last_cb_name, sizeof(last_cb_name), "%s", name ? name : "");
    snprintf(last_cb_value, sizeof(last_cb_value), "%s", value ? value : "");
}

static void parse_raw(const char *raw) {
    last_cb_index = SIZE_MAX;
    last_cb_name[0] = '\0';
    last_cb_value[0] = '\0';
    obd2_parse_response((const uint8_t *)raw, (uint16_t)strlen(raw));
}

// Puts the parser into the state the firmware's init sequence leaves it in
static void init_parser(void) {
    obd2_init(capture_response);
    obd2_track_elm327_command("ATE0");
    obd2_track_elm327_command("ATL0");
    obd2_track_elm327_command("ATS0");
    obd2_track_elm327_command("ATH0");
}

static void test_parse_mode01(void) {
    init_parser();

    parse_raw("410C0FA0\r\r>");
    CHECK(last_cb_index == obd2_find_pid_by_request("010C"), "Mode 01 RPM must match its table entry");
    CHECK_STR(last_cb_name, "Engine RPM");
    CHECK_STR(last_cb_value, "1000");
}

static void test_builtin_table_is_mode01_only(void) {
    // Manufacturer PIDs are custom-only; the removed Kia entries must stay gone
    size_t builtin = obd2_get_builtin_pid_count();
    CHECK(builtin == 165, "built-in table must hold the 165 Mode 01 PIDs, got %zu", builtin);
    for (size_t i = 0; i < builtin; i++) {
        pid_info_t *info = obd2_get_pid_info(i);
        CHECK(info && strncmp(info->request_pid, "01", 2) == 0,
              "built-in PID #%zu must be Mode 01 (got %s)", i, info ? info->request_pid : "NULL");
        CHECK(info && info->header == NULL, "built-in PID #%zu must use the default header", i);
    }
    CHECK(obd2_find_pid_by_request("22E001") == SIZE_MAX, "removed Kia PID must not be found");
    CHECK(obd2_find_pid_by_request("2180") == SIZE_MAX, "removed Kia PID must not be found");
}

static void test_migrate_pid_index(void) {
    size_t builtin = obd2_get_builtin_pid_count();   // 165
    size_t legacy = builtin + 11;                    // 176-entry table

    // Same table: identity
    CHECK(obd2_migrate_pid_index(12, builtin) == 12, "unchanged table must keep built-in indices");
    CHECK(obd2_migrate_pid_index(builtin + 3, builtin) == builtin + 3,
          "unchanged table must keep custom indices");

    // Legacy 176-entry table
    CHECK(obd2_migrate_pid_index(0, legacy) == 0, "first built-in must stay");
    CHECK(obd2_migrate_pid_index(builtin - 1, legacy) == builtin - 1, "last kept built-in must stay");
    CHECK(obd2_migrate_pid_index(builtin, legacy) == SIZE_MAX, "first removed built-in must be dropped");
    CHECK(obd2_migrate_pid_index(legacy - 1, legacy) == SIZE_MAX, "last removed built-in must be dropped");
    CHECK(obd2_migrate_pid_index(legacy, legacy) == builtin, "first custom PID must follow the built-ins");
    CHECK(obd2_migrate_pid_index(legacy + 19, legacy) == builtin + 19, "last custom PID must shift too");

    // Built-ins appended later: custom PIDs move up, built-ins stay
    CHECK(obd2_migrate_pid_index(5, builtin - 2) == 5, "built-in must stay when the table grew");
    CHECK(obd2_migrate_pid_index(builtin - 2, builtin - 2) == builtin,
          "custom PID must move up when the table grew");
}

static void test_parse_mode22_truncated(void) {
    init_parser();

    // "62" + only one DID byte: must not be reported as a valid PID
    parse_raw("62E0\r\r>");
    CHECK(last_cb_index == SIZE_MAX, "truncated Mode 22 response must not match a PID");
}

static void test_parse_custom_pids(void) {
    init_parser();
    size_t builtin = obd2_get_builtin_pid_count();

    static custom_pid_entry_t entries[2];
    // Lowercase on purpose - users type codes into the web form this way
    init_entry(&entries[0], "Custom DID", "22abcd", "62abcd", "kPa", "7E0");
    init_entry(&entries[1], "Custom Mode21", "2101", "6101", "V", "7E0");
    CHECK(obd2_set_custom_pids(entries, 2) == ESP_OK, "registering custom PIDs must succeed");

    parse_raw("62ABCD0064\r\r>");
    CHECK(last_cb_index == builtin, "custom Mode 22 PID must match case-insensitively (got %zu)",
          last_cb_index);
    CHECK_STR(last_cb_value, "100.0");

    parse_raw("61010064\r\r>");
    CHECK(last_cb_index == builtin + 1, "custom Mode 21 PID must still match on 4 chars (got %zu)",
          last_cb_index);
    CHECK_STR(last_cb_value, "100.0");

    CHECK(obd2_set_custom_pids(NULL, 0) == ESP_OK, "clearing custom PIDs must succeed");
}

// Several values from one answer: every matching entry gets its own callback

#define MAX_CB_RECORDS 8

typedef struct {
    size_t index;
    char value[64];
} cb_record_t;

static cb_record_t cb_records[MAX_CB_RECORDS];
static int cb_record_count;

static void record_response(size_t index, const char *name, const char *value) {
    (void)name;
    if (cb_record_count < MAX_CB_RECORDS) {
        cb_records[cb_record_count].index = index;
        snprintf(cb_records[cb_record_count].value, sizeof(cb_records[0].value), "%s", value ? value : "");
    }
    cb_record_count++;
}

// Same as the firmware callback used to do: clear the parser buffers right away
static void record_and_clear_response(size_t index, const char *name, const char *value) {
    record_response(index, name, value);
    clear_obd2_static_buffers();
}

// Three custom PIDs on one block answer "6101":
//   [0] int16 at byte 0, x0.1          FF38 -> -20.0
//   [1] bit 0x08 of byte 2             0C   -> 1
//   [2] signed nibble 0xF0 of byte 3   E5   -> -2
static size_t set_sibling_pids(void) {
    static custom_pid_entry_t entries[3];
    init_entry(&entries[0], "BMS Current", "2101", "6101", "A", "7E4");
    entries[0].info.is_signed = true;
    entries[0].info.scale = 0.1f;

    init_entry(&entries[1], "Charging Flag", "2101", "6101", "", "7E4");
    entries[1].info.data_bytes = 1;
    entries[1].info.start_byte = 2;
    entries[1].info.bit_mask = 0x08;
    entries[1].info.decimal_places = 0;

    init_entry(&entries[2], "Signed Nibble", "2101", "6101", "", "7E4");
    entries[2].info.data_bytes = 1;
    entries[2].info.start_byte = 3;
    entries[2].info.is_signed = true;
    entries[2].info.bit_mask = 0xF0;
    entries[2].info.decimal_places = 0;

    obd2_set_custom_pids(entries, 3);
    return obd2_get_builtin_pid_count();
}

static void check_sibling_records(size_t first, const char *what) {
    CHECK(cb_record_count == 3, "%s: expected 3 callbacks, got %d", what, cb_record_count);
    if (cb_record_count < 3) {
        return;
    }
    CHECK(cb_records[0].index == first, "%s: first entry index (got %zu)", what, cb_records[0].index);
    CHECK_STR(cb_records[0].value, "-20.0");
    CHECK(cb_records[1].index == first + 1, "%s: second entry index (got %zu)", what, cb_records[1].index);
    CHECK_STR(cb_records[1].value, "1");
    CHECK(cb_records[2].index == first + 2, "%s: third entry index (got %zu)", what, cb_records[2].index);
    CHECK_STR(cb_records[2].value, "-2");
}

static void parse_recorded(obd2_response_cb_t cb, const char *raw) {
    obd2_init(cb);
    obd2_track_elm327_command("ATE0");
    obd2_track_elm327_command("ATL0");
    obd2_track_elm327_command("ATS0");
    obd2_track_elm327_command("ATH0");
    cb_record_count = 0;
    obd2_parse_response((const uint8_t *)raw, (uint16_t)strlen(raw));
}

static void test_parse_sibling_pids(void) {
    size_t first = set_sibling_pids();

    parse_recorded(record_response, "6101FF380CE5\r\r>");
    check_sibling_records(first, "plain callback");

    // A callback that clears the parser buffers must not break later matches
    parse_recorded(record_and_clear_response, "6101FF380CE5\r\r>");
    check_sibling_records(first, "clearing callback");

    // Same answer as an ISO-TP block
    parse_recorded(record_and_clear_response,
                   "008\r0:6101FF380CE5\r1:AAAAAAAAAAAAAA\r\r>");
    check_sibling_records(first, "multi-frame block");

    // One field past the data: only that sibling reports ERR
    parse_recorded(record_response, "6101FF380C\r\r>");
    CHECK(cb_record_count == 3, "short block: every sibling still gets a callback (got %d)", cb_record_count);
    if (cb_record_count == 3) {
        CHECK_STR(cb_records[0].value, "-20.0");
        CHECK_STR(cb_records[1].value, "1");
        CHECK_STR(cb_records[2].value, "ERR");
    }

    obd2_set_custom_pids(NULL, 0);
}

// =============================================================================
// obd2_process_support_response - "PIDs supported" bitmaps from the init sequence
// =============================================================================

static bool supported(const char *request) {
    size_t index = obd2_find_pid_by_request(request);
    return index != SIZE_MAX && obd2_is_pid_supported(index);
}

static void test_support_bitmap_first_range(void) {
    init_parser();
    last_cb_index = SIZE_MAX - 1;

    // First answer after ATSP0 carries the "SEARCHING..." banner.
    // BE1FA813: 0xBE = 1011 1110 -> 01 yes, 02 no, 03-07 yes, 08 no
    //           0x1F = 0001 1111 -> 09-0B no, 0C-10 yes
    CHECK(obd2_process_support_response("0100", "SEARCHING...\r4100BE1FA813\r\r>") == ESP_OK,
          "0100 bitmap must decode");
    CHECK(supported("0101"), "PID 01 must be marked supported");
    CHECK(!supported("0102"), "PID 02 must stay unsupported");
    CHECK(supported("0105"), "PID 05 must be marked supported");
    CHECK(supported("010C"), "PID 0C must be marked supported");
    CHECK(!supported("010A"), "PID 0A must stay unsupported");

    CHECK(last_cb_index == SIZE_MAX - 1, "decoding a support bitmap must not invoke the callback");
}

static void test_support_bitmap_other_range(void) {
    init_parser();

    // Spaces on: 0x80 -> PID 21, low bit of 0x01 -> PID 40
    CHECK(obd2_process_support_response("0120", "41 20 80 00 00 01 \r>") == ESP_OK,
          "0120 bitmap must decode");
    CHECK(supported("0121"), "PID 21 must be marked supported");
    CHECK(supported("0140"), "PID 40 must be marked supported");
    CHECK(!supported("0122"), "PID 22 must stay unsupported");
}

static void test_support_bitmap_rejects(void) {
    init_parser();

    CHECK(obd2_process_support_response("0140", "NO DATA\r\r>") == ESP_ERR_NOT_FOUND,
          "NO DATA must be reported as not found");
    // An answer to a different range (e.g. a late reply after a timeout) is ignored
    CHECK(obd2_process_support_response("0160", "4140FED00400\r>") == ESP_ERR_NOT_FOUND,
          "an answer for another range must not be decoded");
    CHECK(obd2_process_support_response("0160", "4160FE\r>") == ESP_ERR_INVALID_SIZE,
          "a truncated bitmap must be rejected");
    CHECK(obd2_process_support_response("010C", "410C0FA0\r>") == ESP_ERR_INVALID_ARG,
          "a regular PID request is not a support query");
    CHECK(obd2_process_support_response(NULL, "4100BE1FA813") == ESP_ERR_INVALID_ARG,
          "NULL request must be rejected");
}

// Runtime path: a "PIDs supported" query polled while READY goes through
// obd2_parse_response(); the range must come from the response, not default to 01-20
static void test_support_bitmap_runtime_high_ranges(void) {
    init_parser();

    // Bit 1 set -> second PID of the range. With the old 01-20 default this
    // marked PID 02 instead (02 is left unsupported by the earlier tests).
    CHECK(!supported("0102"), "precondition: PID 02 starts unsupported");

    parse_raw("418040000000\r\r>");
    CHECK(last_cb_index == obd2_find_pid_by_request("0180"), "0180 answer must match its entry");
    CHECK_STR(last_cb_value, "1 PIDs");
    CHECK(supported("0182"), "PID 82 must be marked supported from the 81-A0 bitmap");

    parse_raw("41A040000000\r\r>");
    CHECK(supported("01A2"), "PID A2 must be marked supported from the A1-C0 bitmap");

    CHECK(!supported("0102"), "high-range bitmaps must not mark PID 02");
}

// =============================================================================
// Multi-line and multi-frame (ISO-TP) responses
// =============================================================================

// Payload of a block answer: response code bytes, then data bytes
// d[k] = (k + 0x10) & 0xFF, so every offset in the block has a distinct value
static size_t mf_payload(uint8_t *payload, const uint8_t *code, size_t code_len, size_t total_len) {
    for (size_t i = 0; i < total_len; i++) {
        payload[i] = (i < code_len) ? code[i] : (uint8_t)((i - code_len + 0x10) & 0xFF);
    }
    return total_len;
}

// Value a 2-byte big-endian read at data offset k returns for mf_payload() data
static unsigned int mf_word_at(size_t k) {
    return (((k + 0x10) & 0xFF) << 8) | ((k + 0x11) & 0xFF);
}

#define MF_MAX_FRAMES 32

// Frames as an ELM327 prints them with ATCAF1/ATH0: "N:" + 6 bytes in frame 0,
// 7 bytes in every next one, the last frame padded with AA
static int mf_frames(char frames[][64], const uint8_t *payload, size_t len, bool spaces) {
    int count = 0;
    size_t pos = 0;
    while (pos < len && count < MF_MAX_FRAMES) {
        size_t chunk = (count == 0) ? 6 : 7;
        int o = sprintf(frames[count], spaces ? "%X: " : "%X:", count & 0xF);
        for (size_t i = 0; i < chunk; i++) {
            uint8_t b = (pos + i < len) ? payload[pos + i] : 0xAA;
            o += sprintf(frames[count] + o, spaces ? "%02X " : "%02X", b);
        }
        pos += chunk;
        count++;
    }
    return count;
}

// Length line, the frames listed in order[] and the prompt
static void mf_join(char *out, size_t declared_len, bool spaces,
                    char frames[][64], const int *order, int n) {
    int o = sprintf(out, spaces ? "%03X \r" : "%03X\r", (unsigned int)declared_len);
    for (int i = 0; i < n; i++) {
        o += sprintf(out + o, "%s\r", frames[order[i]]);
    }
    sprintf(out + o, "\r>");
}

// Raw answer with every frame in order
static void mf_build(char *out, const uint8_t *payload, size_t len, bool spaces) {
    char frames[MF_MAX_FRAMES][64];
    int order[MF_MAX_FRAMES];
    int n = mf_frames(frames, payload, len, spaces);
    for (int i = 0; i < n; i++) {
        order[i] = i;
    }
    mf_join(out, len, spaces, frames, order, n);
}

// Registers a single 2-byte custom PID reading the block at start_byte
static size_t set_block_pid(const char *request, const char *response, uint8_t start_byte) {
    static custom_pid_entry_t entry;
    init_entry(&entry, "Block", request, response, "", "7E0");
    entry.info.start_byte = start_byte;
    entry.info.decimal_places = 0;
    obd2_set_custom_pids(&entry, 1);
    return obd2_get_builtin_pid_count();
}

static void check_block_value(size_t expected_index, size_t k) {
    char expected[16];
    snprintf(expected, sizeof(expected), "%u", mf_word_at(k));
    CHECK(last_cb_index == expected_index, "block PID must match (got %zu)", last_cb_index);
    CHECK_STR(last_cb_value, expected);
}

static const uint8_t CODE_6101[] = { 0x61, 0x01 };
static const uint8_t CODE_620101[] = { 0x62, 0x01, 0x01 };

static void test_multiframe_mode21(void) {
    static char raw[1024];
    uint8_t payload[128];
    size_t len = mf_payload(payload, CODE_6101, 2, 0x3E);

    init_parser();
    mf_build(raw, payload, len, false);

    // Data offset 20 lies in frame 3, offset 40 in frame 6
    size_t pid = set_block_pid("2101", "6101", 20);
    parse_raw(raw);
    check_block_value(pid, 20);

    pid = set_block_pid("2101", "6101", 40);
    parse_raw(raw);
    check_block_value(pid, 40);

    // Same answer with spaces (ATS1)
    obd2_track_elm327_command("ATS1");
    mf_build(raw, payload, len, true);
    parse_raw(raw);
    check_block_value(pid, 40);

    obd2_set_custom_pids(NULL, 0);
}

static void test_multiframe_mode22(void) {
    static char raw[1024];
    uint8_t payload[128];
    size_t len = mf_payload(payload, CODE_620101, 3, 0x3E);

    init_parser();
    mf_build(raw, payload, len, false);

    size_t pid = set_block_pid("220101", "620101", 50);
    parse_raw(raw);
    check_block_value(pid, 50);

    obd2_set_custom_pids(NULL, 0);
}

static void test_multiframe_padding(void) {
    static char raw[1024];
    uint8_t payload[128];
    // 0x3C bytes: the last frame carries 5 real bytes and 2 bytes of AA padding
    size_t len = mf_payload(payload, CODE_6101, 2, 0x3C);

    init_parser();
    mf_build(raw, payload, len, false);

    // Last two data bytes (offsets 56, 57)
    size_t pid = set_block_pid("2101", "6101", 56);
    parse_raw(raw);
    check_block_value(pid, 56);

    // Offset 57 + 1 is padding beyond the declared length
    set_block_pid("2101", "6101", 57);
    parse_raw(raw);
    CHECK(last_cb_index == pid, "block PID must still match");
    CHECK_STR(last_cb_value, "ERR");

    obd2_set_custom_pids(NULL, 0);
}

static void test_multiframe_sequence_wrap(void) {
    static char raw[1024];
    uint8_t payload[128];
    // 127 bytes = 19 frames, frame numbers wrap F -> 0
    size_t len = mf_payload(payload, CODE_6101, 2, 127);

    init_parser();
    mf_build(raw, payload, len, false);

    size_t pid = set_block_pid("2101", "6101", 123);
    parse_raw(raw);
    check_block_value(pid, 123);

    obd2_set_custom_pids(NULL, 0);
}

static void test_multiframe_rejects(void) {
    static char raw[1024];
    char frames[MF_MAX_FRAMES][64];
    uint8_t payload[160];
    size_t len = mf_payload(payload, CODE_6101, 2, 0x3E);
    int n = mf_frames(frames, payload, len, false);   // 9 frames

    init_parser();
    set_block_pid("2101", "6101", 0);

    const int missing[] = { 0, 1, 2, 4, 5, 6, 7, 8 };
    mf_join(raw, len, false, frames, missing, 8);
    parse_raw(raw);
    CHECK(last_cb_index == SIZE_MAX, "a missing frame must not produce a value");

    const int swapped[] = { 0, 1, 3, 2, 4, 5, 6, 7, 8 };
    mf_join(raw, len, false, frames, swapped, 9);
    parse_raw(raw);
    CHECK(last_cb_index == SIZE_MAX, "frames out of order must not produce a value");

    const int truncated[] = { 0, 1, 2, 3, 4, 5, 6, 7 };
    mf_join(raw, len, false, frames, truncated, n - 1);
    parse_raw(raw);
    CHECK(last_cb_index == SIZE_MAX, "fewer bytes than declared must not produce a value");

    const int no_first[] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    mf_join(raw, len, false, frames, no_first, 8);
    parse_raw(raw);
    CHECK(last_cb_index == SIZE_MAX, "frames without frame 0 must not produce a value");

    // Over the 127-byte limit
    len = mf_payload(payload, CODE_6101, 2, 128);
    mf_build(raw, payload, len, false);
    parse_raw(raw);
    CHECK(last_cb_index == SIZE_MAX, "a block over the size limit must be rejected");

    obd2_set_custom_pids(NULL, 0);
}

// Answers captured from obd2_emulator.py (BLOCK_PIDS): RPM 800 at data offsets 20-21,
// coolant 70 C (raw 0x6E) at 45, battery 12.60 V (raw 0x04EC) at 56-57
static void test_multiframe_emulator_capture(void) {
    init_parser();

    size_t pid = set_block_pid("2101", "6101", 20);
    parse_raw("03E\r0:610100010203\r1:0405060708090A\r2:0B0C0D0E0F1011\r3:12130320161718\r"
              "4:191A1B1C1D1E1F\r5:20212223242526\r6:2728292A2B2C6E\r7:2E2F3031323334\r"
              "8:35363704EC3A3B\r>");
    CHECK(last_cb_index == pid, "emulator 2101 block must match (got %zu)", last_cb_index);
    CHECK_STR(last_cb_value, "800");

    pid = set_block_pid("220101", "620101", 56);
    obd2_track_elm327_command("ATS1");
    parse_raw("03E\r0: 62 01 01 00 01 02\r1: 03 04 05 06 07 08 09\r2: 0A 0B 0C 0D 0E 0F 10\r"
              "3: 11 12 13 03 20 16 17\r4: 18 19 1A 1B 1C 1D 1E\r5: 1F 20 21 22 23 24 25\r"
              "6: 26 27 28 29 2A 2B 2C\r7: 6E 2E 2F 30 31 32 33\r8: 34 35 36 37 04 EC 3A\r>");
    CHECK(last_cb_index == pid, "emulator 220101 block must match (got %zu)", last_cb_index);
    CHECK_STR(last_cb_value, "1260");

    obd2_set_custom_pids(NULL, 0);
}

static void test_multiline_single_frames(void) {
    size_t rpm = obd2_find_pid_by_request("010C");

    // Two ECUs answer a broadcast request: the first line wins
    init_parser();
    parse_raw("410C0FA0\r410C1000\r\r>");
    CHECK(last_cb_index == rpm, "two-ECU answer must match RPM");
    CHECK_STR(last_cb_value, "1000");

    obd2_track_elm327_command("ATS1");
    parse_raw("41 0C 0F A0 \r41 0C 10 00 \r\r>");
    CHECK(last_cb_index == rpm, "two-ECU answer with spaces must match RPM");
    CHECK_STR(last_cb_value, "1000");

    // Echo on its own line
    init_parser();
    obd2_track_elm327_command("ATE1");
    parse_raw("010C\r410C0FA0\r\r>");
    CHECK(last_cb_index == rpm, "echoed request must be skipped (got %zu)", last_cb_index);
    CHECK_STR(last_cb_value, "1000");

    // Protocol search banner before the first answer
    init_parser();
    parse_raw("SEARCHING...\r410C0FA0\r\r>");
    CHECK(last_cb_index == rpm, "SEARCHING banner must be skipped (got %zu)", last_cb_index);
    CHECK_STR(last_cb_value, "1000");
}

// =============================================================================
// Request scheduler - one ELM327 command in flight, ATSH acknowledged first
// =============================================================================

static size_t sched_rpm;
static size_t sched_speed;
static size_t sched_mfr;      // custom PID behind header 7E0
static size_t sched_bms;      // custom PID behind header 7E4 (answers on 7EC - default filter)
static size_t sched_cluster;  // custom PID behind header 7C6 (answers on 7CE - needs ATCRA)

// Fresh parser, a link reset (header 7DF, default receive filter, scheduler
// idle) and custom PIDs behind 7E0, 7E4 and 7C6
static void init_scheduler(void) {
    static custom_pid_entry_t pids[3];

    init_parser();
    // Codes are not built-in: a custom PID may not reuse a built-in request (config.c)
    init_entry(&pids[0], "Mfr Temp", "21F0", "61F0", "C", "7E0");
    init_entry(&pids[1], "BMS SOC", "220101", "620101", "%", "7E4");
    init_entry(&pids[2], "Odometer", "22B002", "62B002", "km", "7C6");
    obd2_set_custom_pids(pids, 3);
    obd2_on_link_reset();
    sent_reset();

    sched_rpm = obd2_find_pid_by_request("010C");
    sched_speed = obd2_find_pid_by_request("010D");
    sched_mfr = obd2_find_pid_by_request("21F0");
    sched_bms = obd2_find_pid_by_request("220101");
    sched_cluster = obd2_find_pid_by_request("22B002");
}

static void test_scheduler_default_header(void) {
    init_scheduler();

    CHECK(obd2_request_pid(sched_rpm) == ESP_OK, "request must succeed");
    CHECK(sent_count() == 1, "one command expected, got %d", sent_count());
    CHECK_STR(sent_at(0), "010C");

    last_cb_index = SIZE_MAX;
    obd2_on_command_complete("410C0FA0");
    CHECK(last_cb_index == sched_rpm, "reply must be parsed into the RPM entry");
    CHECK_STR(last_cb_value, "1000");
}

static void test_scheduler_header_change(void) {
    init_scheduler();
    CHECK(obd2_is_pid_custom(sched_mfr), "scheduler tests must drive the custom PID");

    CHECK(obd2_request_pid(sched_mfr) == ESP_OK, "request must succeed");
    CHECK(sent_count() == 1, "only ATSH may go out before its OK, got %d", sent_count());
    CHECK_STR(sent_at(0), "ATSH7E0");

    obd2_on_command_complete("OK");
    CHECK(sent_count() == 2, "PID must follow the OK");
    CHECK_STR(sent_at(1), "21F0");
    CHECK_STR(obd2_get_current_header(), "7E0");

    obd2_on_command_complete("61F0007B");
    CHECK(last_cb_index == sched_mfr, "manufacturer reply must be parsed");

    // Same header again: no second ATSH
    obd2_request_pid(sched_mfr);
    CHECK(sent_count() == 3 && strcmp(sent_at(2), "21F0") == 0, "no ATSH when the header matches");
    obd2_on_command_complete("61F0007B");

    // Back to a broadcast PID: ATSH7DF first
    obd2_request_pid(sched_rpm);
    CHECK_STR(sent_at(3), "ATSH7DF");
}

static void test_scheduler_header_rejected(void) {
    init_scheduler();

    obd2_request_pid(sched_mfr);
    last_cb_index = 0;
    last_cb_name[0] = '\0';
    obd2_on_command_complete("?");
    CHECK(sent_count() == 1, "PID must not be sent after a rejected ATSH");
    CHECK(last_cb_index == SIZE_MAX, "a rejected ATSH must be reported as an error");
    CHECK_STR(last_cb_name, "Error");
    CHECK_STR(obd2_get_current_header(), "");

    // Header is unknown now: even the broadcast PID needs ATSH7DF
    obd2_request_pid(sched_rpm);
    CHECK_STR(sent_at(1), "ATSH7DF");
}

static void test_scheduler_header_timeout(void) {
    init_scheduler();

    obd2_request_pid(sched_mfr);
    obd2_on_command_timeout();
    CHECK(sent_count() == 1, "PID must not be sent after an ATSH timeout");

    obd2_request_pid(sched_mfr);
    CHECK(sent_count() == 2, "scheduler must be idle again after the timeout");
    CHECK_STR(sent_at(1), "ATSH7E0");
}

static void test_scheduler_busy_keeps_latest(void) {
    init_scheduler();

    obd2_request_pid(sched_rpm);
    CHECK(obd2_request_pid(sched_speed) == ESP_OK, "a request while busy is accepted");
    CHECK(obd2_request_pid(sched_mfr) == ESP_OK, "a newer request while busy is accepted");
    CHECK(sent_count() == 1, "nothing may be sent while a command is in flight, got %d", sent_count());

    obd2_on_command_complete("410C0FA0");
    CHECK(sent_count() == 2, "only the latest queued request must start");
    CHECK_STR(sent_at(1), "ATSH7E0");

    obd2_on_command_complete("OK");
    obd2_on_command_complete("61F0007B");
    CHECK(sent_count() == 3, "queue must be empty afterwards, got %d", sent_count());
    CHECK_STR(sent_at(2), "21F0");
}

static void test_scheduler_pid_timeout_starts_next(void) {
    init_scheduler();

    obd2_request_pid(sched_rpm);
    obd2_request_pid(sched_speed);
    obd2_on_command_timeout();
    CHECK(sent_count() == 2, "the queued request must start after a PID timeout");
    CHECK_STR(sent_at(1), "010D");
}

static void test_scheduler_link_reset(void) {
    init_scheduler();

    obd2_request_pid(sched_mfr);
    obd2_on_command_complete("OK");          // header now 7E0, PID in flight
    obd2_request_pid(sched_speed);           // queued
    obd2_on_link_reset();
    CHECK_STR(obd2_get_current_header(), "7DF");

    // The queued request is dropped and the scheduler is idle
    obd2_on_command_complete("61F0007B");
    CHECK(sent_count() == 2, "nothing may start from a dropped queue, got %d", sent_count());

    obd2_request_pid(sched_speed);
    CHECK(sent_count() == 3 && strcmp(sent_at(2), "010D") == 0,
          "after reset a broadcast PID needs no ATSH");
}

static void test_scheduler_send_failure(void) {
    init_scheduler();

    stub_send_result = ESP_ERR_INVALID_STATE;
    CHECK(obd2_request_pid(sched_rpm) == ESP_ERR_INVALID_STATE, "send error must be returned");

    stub_send_result = ESP_OK;
    CHECK(obd2_request_pid(sched_rpm) == ESP_OK, "scheduler must be idle after a failed send");
    CHECK(sent_count() == 1 && strcmp(sent_at(0), "010C") == 0, "request must go out");
}

static void test_scheduler_rejects(void) {
    init_scheduler();

    CHECK(obd2_request_pid(obd2_get_pid_count() + 5) == ESP_ERR_INVALID_ARG, "bad index rejected");
    stub_connected = false;
    CHECK(obd2_request_pid(sched_rpm) == ESP_ERR_INVALID_STATE, "not connected rejected");
    CHECK(sent_count() == 0, "nothing may be sent");

    obd2_set_custom_pids(NULL, 0);
}

// =============================================================================
// Receive filter (ATCRA) for ECUs outside 7E0-7E7
// =============================================================================

static void check_rx_filter(const char *header, bool valid, const char *expected) {
    char out[OBD2_RX_FILTER_LEN] = "-";
    bool ok = obd2_rx_filter_for_header(header, out);
    CHECK(ok == valid, "header '%s' validity: expected %d", header, valid);
    if (valid) {
        CHECK(strcmp(out, expected) == 0, "header '%s': filter '%s', expected '%s'",
              header, out, expected);
    }
}

static void test_rx_filter_for_header(void) {
    check_rx_filter("7DF", true, "");
    check_rx_filter("7E0", true, "");
    check_rx_filter("7E4", true, "");
    check_rx_filter("7E7", true, "");
    check_rx_filter("7C6", true, "7CE");
    check_rx_filter("7c6", true, "7CE");
    check_rx_filter("7A0", true, "7A8");
    check_rx_filter("770", true, "778");
    check_rx_filter("7E8", true, "7F0");
    check_rx_filter("7F7", true, "7FF");
    check_rx_filter("7F8", false, NULL);
    check_rx_filter("800", false, NULL);
    check_rx_filter("7E", false, NULL);
    check_rx_filter("7E00", false, NULL);
    check_rx_filter("18DA10F1", false, NULL);
    check_rx_filter("7G0", false, NULL);
    check_rx_filter("", false, NULL);
    CHECK(!obd2_rx_filter_for_header(NULL, NULL), "NULL header is invalid");
    CHECK(obd2_rx_filter_for_header("7C6", NULL), "out may be NULL");
}

static void test_scheduler_rx_filter(void) {
    init_scheduler();

    // 7C6: ATSH, then ATCRA with the answer ID, then the PID
    obd2_request_pid(sched_cluster);
    CHECK(sent_count() == 1, "only ATSH may go out first, got %d", sent_count());
    CHECK_STR(sent_at(0), "ATSH7C6");
    obd2_on_command_complete("OK");
    CHECK(sent_count() == 2, "ATCRA must follow the ATSH OK");
    CHECK_STR(sent_at(1), "ATCRA7CE");
    obd2_on_command_complete("OK");
    CHECK(sent_count() == 3, "PID must follow the ATCRA OK");
    CHECK_STR(sent_at(2), "22B002");
    CHECK_STR(obd2_get_current_rx_filter(), "7CE");
    last_cb_index = SIZE_MAX;
    obd2_on_command_complete("62B0020186A0");
    CHECK(last_cb_index == sched_cluster, "cluster reply must be parsed");

    // Same header again: neither ATSH nor ATCRA
    obd2_request_pid(sched_cluster);
    CHECK(sent_count() == 4 && strcmp(sent_at(3), "22B002") == 0, "no setup when header and filter match");
    obd2_on_command_complete("62B0020186A0");

    // 7E0: ATSH, then a plain ATCRA restores the default filter
    obd2_request_pid(sched_mfr);
    CHECK_STR(sent_at(4), "ATSH7E0");
    obd2_on_command_complete("OK");
    CHECK_STR(sent_at(5), "ATCRA");
    obd2_on_command_complete("OK");
    CHECK_STR(sent_at(6), "21F0");
    CHECK_STR(obd2_get_current_rx_filter(), "");
    obd2_on_command_complete("61F0007B");

    // 7E4 and 7DF keep the default filter: no ATCRA
    obd2_request_pid(sched_bms);
    CHECK_STR(sent_at(7), "ATSH7E4");
    obd2_on_command_complete("OK");
    CHECK_STR(sent_at(8), "220101");
    obd2_on_command_complete("NO DATA");
    obd2_request_pid(sched_rpm);
    CHECK_STR(sent_at(9), "ATSH7DF");
    obd2_on_command_complete("OK");
    CHECK_STR(sent_at(10), "010C");
    CHECK(sent_count() == 11, "no extra commands, got %d", sent_count());
}

static void test_scheduler_rx_filter_back_to_broadcast(void) {
    init_scheduler();

    obd2_request_pid(sched_cluster);
    obd2_on_command_complete("OK");
    obd2_on_command_complete("OK");
    obd2_on_command_complete("62B0020186A0");

    obd2_request_pid(sched_rpm);
    CHECK_STR(sent_at(3), "ATSH7DF");
    obd2_on_command_complete("OK");
    CHECK_STR(sent_at(4), "ATCRA");
    obd2_on_command_complete("OK");
    CHECK_STR(sent_at(5), "010C");
}

static void test_scheduler_rx_filter_rejected(void) {
    init_scheduler();

    obd2_request_pid(sched_cluster);
    obd2_on_command_complete("OK");          // ATSH7C6 accepted
    last_cb_index = 0;
    last_cb_name[0] = '\0';
    obd2_on_command_complete("?");           // ATCRA7CE rejected
    CHECK(sent_count() == 2, "PID must not be sent after a rejected ATCRA");
    CHECK(last_cb_index == SIZE_MAX, "a rejected ATCRA must be reported as an error");
    CHECK_STR(last_cb_name, "Error");
    CHECK_STR(obd2_get_current_header(), "7C6");
    CHECK_STR(obd2_get_current_rx_filter(), "?");

    // Header is set, filter unknown: only ATCRA is repeated
    obd2_request_pid(sched_cluster);
    CHECK(sent_count() == 3, "scheduler must be idle again");
    CHECK_STR(sent_at(2), "ATCRA7CE");
    obd2_on_command_complete("OK");
    CHECK_STR(sent_at(3), "22B002");
    obd2_on_command_complete("62B0020186A0");

    // Unknown filter also forces the default to be restored explicitly
    init_scheduler();
    obd2_request_pid(sched_cluster);
    obd2_on_command_complete("OK");
    obd2_on_command_complete("?");
    obd2_request_pid(sched_bms);
    CHECK_STR(sent_at(2), "ATSH7E4");
    obd2_on_command_complete("OK");
    CHECK_STR(sent_at(3), "ATCRA");
}

static void test_scheduler_rx_filter_timeout(void) {
    init_scheduler();

    obd2_request_pid(sched_cluster);
    obd2_on_command_complete("OK");
    last_cb_index = 0;
    obd2_on_command_timeout();
    CHECK(sent_count() == 2, "PID must not be sent after an ATCRA timeout");
    CHECK(last_cb_index == SIZE_MAX, "an ATCRA timeout must be reported as an error");
    CHECK_STR(obd2_get_current_rx_filter(), "?");

    obd2_request_pid(sched_cluster);
    CHECK_STR(sent_at(2), "ATCRA7CE");
}

static void test_scheduler_rx_filter_link_reset(void) {
    init_scheduler();

    obd2_request_pid(sched_cluster);
    obd2_on_command_complete("OK");
    obd2_on_command_complete("OK");
    CHECK_STR(obd2_get_current_rx_filter(), "7CE");

    obd2_on_link_reset();
    CHECK_STR(obd2_get_current_rx_filter(), "");
    obd2_request_pid(sched_rpm);
    CHECK(sent_count() == 4 && strcmp(sent_at(3), "010C") == 0,
          "after reset a broadcast PID needs neither ATSH nor ATCRA");
}

static void test_scheduler_invalid_header(void) {
    static custom_pid_entry_t bad;

    init_scheduler();
    init_entry(&bad, "29-bit", "22F190", "62F190", "", "18DA10F1");
    obd2_set_custom_pids(&bad, 1);
    size_t index = obd2_find_pid_by_request("22F190");
    CHECK(obd2_request_pid(index) == ESP_ERR_INVALID_ARG, "a non 11-bit header must be rejected");
    CHECK(sent_count() == 0, "nothing may be sent for an invalid header");
    obd2_set_custom_pids(NULL, 0);
}

// With ATH1 every line starts with the CAN ID of the answering ECU - also IDs
// outside 7E8-7EF
static void test_parse_headers_on(void) {
    static custom_pid_entry_t cluster;

    init_parser();
    init_entry(&cluster, "Odometer", "22B002", "62B002", "km", "7C6");
    cluster.info.data_bytes = 3;
    obd2_set_custom_pids(&cluster, 1);
    size_t odo = obd2_find_pid_by_request("22B002");
    size_t rpm = obd2_find_pid_by_request("010C");

    obd2_track_elm327_command("ATH1");
    last_cb_index = SIZE_MAX;
    parse_raw("7CE0662B0020186A0\r\r>");
    CHECK(last_cb_index == odo, "answer from 7CE must be parsed (got %zu)", last_cb_index);
    CHECK_STR(last_cb_value, "100000.0");

    last_cb_index = SIZE_MAX;
    parse_raw("7E804410C0FA0\r\r>");
    CHECK(last_cb_index == rpm, "answer from 7E8 must be parsed (got %zu)", last_cb_index);
    CHECK_STR(last_cb_value, "1000");

    // ATH0: a data line is never mistaken for a header
    obd2_track_elm327_command("ATH0");
    last_cb_index = SIZE_MAX;
    parse_raw("410C0FA0\r\r>");
    CHECK(last_cb_index == rpm, "plain answer must still parse with ATH0");
    CHECK_STR(last_cb_value, "1000");

    obd2_set_custom_pids(NULL, 0);
}

// =============================================================================

int main(void) {
    printf("OBD2 host tests\n");
    printf("===============\n");

    test_transform_single_byte();
    test_transform_two_bytes();
    test_transform_start_byte();
    test_transform_four_bytes();
    test_transform_pre_offset();
    test_transform_rejects_short_data();
    test_transform_rejects_bad_width();
    test_transform_three_bytes();
    test_transform_signed();
    test_transform_bit_mask();
    test_transform_rejects_non_hex();
    test_transform_negative_zero();
    test_transform_double_precision();

    test_builtin_table();
    test_builtin_pids_are_not_custom();

    test_custom_pid_registration();
    test_custom_pid_replacement();
    test_custom_pid_limits();

    test_parse_mode01();
    test_builtin_table_is_mode01_only();
    test_migrate_pid_index();
    test_parse_mode22_truncated();
    test_parse_custom_pids();
    test_parse_sibling_pids();

    test_support_bitmap_first_range();
    test_support_bitmap_other_range();
    test_support_bitmap_rejects();
    test_support_bitmap_runtime_high_ranges();

    test_multiframe_mode21();
    test_multiframe_mode22();
    test_multiframe_padding();
    test_multiframe_sequence_wrap();
    test_multiframe_rejects();
    test_multiframe_emulator_capture();
    test_multiline_single_frames();

    test_scheduler_default_header();
    test_scheduler_header_change();
    test_scheduler_header_rejected();
    test_scheduler_header_timeout();
    test_scheduler_busy_keeps_latest();
    test_scheduler_pid_timeout_starts_next();
    test_scheduler_link_reset();
    test_scheduler_send_failure();
    test_scheduler_rejects();
    test_rx_filter_for_header();
    test_scheduler_rx_filter();
    test_scheduler_rx_filter_back_to_broadcast();
    test_scheduler_rx_filter_rejected();
    test_scheduler_rx_filter_timeout();
    test_scheduler_rx_filter_link_reset();
    test_scheduler_invalid_header();
    test_parse_headers_on();

    printf("\n%d checks, %d failed\n", tests_run, tests_failed);
    return tests_failed == 0 ? 0 : 1;
}
