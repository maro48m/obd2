#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_spiffs.h"
#include "cJSON.h"
#include "config.h"
#include <ctype.h>
#include "types.h"
#include "obd2.h"
#include "elm327.h"

#define TAG "CONFIG"

// Logging macros - errors always enabled, others controlled by CONFIG_VERBOSE_LOGS
#if CONFIG_VERBOSE_LOGS
    #define LOG_I(tag, format, ...) ESP_LOGI(tag, format, ##__VA_ARGS__)
    #define LOG_W(tag, format, ...) ESP_LOGW(tag, format, ##__VA_ARGS__)
    #define LOG_D(tag, format, ...) ESP_LOGD(tag, format, ##__VA_ARGS__)
#else
    #define LOG_I(tag, format, ...)
    #define LOG_W(tag, format, ...)
    #define LOG_D(tag, format, ...)
#endif
// Errors always enabled
#define LOG_E(tag, format, ...) ESP_LOGE(tag, format, ##__VA_ARGS__)

#define CONFIG_FILE_PATH "/spiffs/device_config.json"
#define CONFIG_FILE_TMP_PATH "/spiffs/device_config.tmp"
#define CONFIG_SPIFFS_PARTITION_LABEL "storage"
// Must fit device config + display list + MAX_CUSTOM_PIDS custom PID definitions
#define CONFIG_MAX_FILE_SIZE 16384

// Global configuration manager
static config_manager_t g_config_manager = {
    .initialized = false,
    .config_file_path = CONFIG_FILE_PATH
};

// Bumped on every custom PID add/update/delete. Custom PIDs are addressed by
// table index, which shifts on delete, so a page holding an older list must not
// act on it: it sends the revision it loaded and stale requests are refused.
static uint32_t s_custom_pids_rev = 0;

// Display list entries store raw table indices, which depend on the size of the
// built-in table. Files saved before "builtin_pid_count" was written come from
// the 176-entry table (which still had 11 unverified Kia PIDs at its end).
#define BUILTIN_PID_COUNT_LEGACY 176

// Set when the loaded display list was translated to the current table, so
// config_load() writes the migrated indices back
static bool s_pid_indices_migrated = false;

// Guards the PID display list against concurrent access: the HTTP server task
// rewrites it while obd2_task and display_task read it.
static SemaphoreHandle_t s_config_mutex = NULL;

#define CONFIG_LOCK_TIMEOUT_MS 500

static bool config_lock(void) {
    if (!s_config_mutex) {
        return false;
    }
    return xSemaphoreTake(s_config_mutex, pdMS_TO_TICKS(CONFIG_LOCK_TIMEOUT_MS)) == pdTRUE;
}

static void config_unlock(void) {
    if (s_config_mutex) {
        xSemaphoreGive(s_config_mutex);
    }
}

// Forward declarations
static esp_err_t ensure_spiffs_mounted(void);
static esp_err_t write_config_to_file(const device_config_t* config);
static esp_err_t read_config_from_file(device_config_t* config);
static cJSON* device_config_to_json(const device_config_t* config);
static esp_err_t device_config_from_json(const cJSON* json, device_config_t* config);
static void init_default_config(device_config_t* config);
static bool validate_device_config(const device_config_t* config);
static bool is_valid_mac_address(const char* mac);
static bool is_valid_uuid(const char* uuid);
static esp_err_t load_pid_config_from_json(const cJSON* pid_config, config_manager_t* config);
static void custom_pid_bind(custom_pid_entry_t* entry);
static void derive_response_pid(const char *request, char *out, size_t out_size);
static void custom_pids_publish(void);
static bool json_get_uint(const cJSON *item, double max, uint32_t *out);
static bool custom_pid_validate_layout(pid_info_t *info, bool repair, char *err, size_t err_size);
static bool builtin_pid_has_response(const char *response_pid);
static bool custom_pids_rev_matches(const cJSON *data, char *err, size_t err_size);
static size_t find_pid_by_request_unique(const char *request_pid, bool *ambiguous);
static esp_err_t config_save_after_change(char *err, size_t err_size);

esp_err_t config_init(void) {
    LOG_I(TAG, "🔧 INITIALIZING CONFIGURATION SYSTEM");
    
    if (g_config_manager.initialized) {
        LOG_W(TAG, "⚠️ Configuration already initialized");
        return ESP_OK;
    }
    
    if (!s_config_mutex) {
        s_config_mutex = xSemaphoreCreateMutex();
        if (!s_config_mutex) {
            LOG_E(TAG, "❌ Failed to create configuration mutex");
            return ESP_ERR_NO_MEM;
        }
    }

    // Ensure SPIFFS is mounted
    esp_err_t ret = ensure_spiffs_mounted();
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to mount SPIFFS: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Recover from a power loss between unlink() and rename() in write_config_to_file()
    struct stat tmp_st;
    if (stat(CONFIG_FILE_TMP_PATH, &tmp_st) == 0) {
        struct stat cfg_st;
        if (stat(g_config_manager.config_file_path, &cfg_st) != 0) {
            LOG_W(TAG, "⚠️ Recovering configuration from interrupted write");
            if (rename(CONFIG_FILE_TMP_PATH, g_config_manager.config_file_path) != 0) {
                LOG_E(TAG, "❌ Failed to recover temporary config file");
                unlink(CONFIG_FILE_TMP_PATH);
            }
        } else {
            // Live config is intact - the temporary file is a leftover
            unlink(CONFIG_FILE_TMP_PATH);
        }
    }

    // Initialize with default configuration
    init_default_config(&g_config_manager.device);

    g_config_manager.initialized = true;
    
    LOG_I(TAG, "✅ Configuration system initialized successfully");
    LOG_I(TAG, "  📂 Config file path: %s", g_config_manager.config_file_path);
    
    return ESP_OK;
}

esp_err_t config_load(void) {
    LOG_I(TAG, "📖 LOADING CONFIGURATION FROM STORAGE");
    
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Check if config file exists
    struct stat st;
    if (stat(g_config_manager.config_file_path, &st) != 0) {
        LOG_W(TAG, "📄 No existing config file found - using defaults");
        init_default_config(&g_config_manager.device);
        return ESP_ERR_NOT_FOUND;
    }
    
    LOG_I(TAG, "  📄 Config file exists (%ld bytes)", st.st_size);
    
    // Read configuration from file
    esp_err_t ret = read_config_from_file(&g_config_manager.device);
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to read config file - using defaults");
        init_default_config(&g_config_manager.device);
        return ret;
    }
    
    LOG_I(TAG, "✅ Configuration loaded successfully");
    config_print_current();

    if (s_pid_indices_migrated) {
        s_pid_indices_migrated = false;
        if (config_save() != ESP_OK) {
            // Not fatal: the file keeps its old count and is migrated again next boot
            LOG_E(TAG, "❌ Failed to save migrated PID indices");
        }
    }

    return ESP_OK;
}

esp_err_t config_save(void) {
    LOG_I(TAG, "💾 SAVING CONFIGURATION TO PERSISTENT STORAGE");
    
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    LOG_I(TAG, "📊 Configuration to save:");
    LOG_I(TAG, "   Device: %s (%s)", g_config_manager.device.device_name, 
             g_config_manager.device.device_address);
    LOG_I(TAG, "   Display PIDs: %d", g_config_manager.display_list_count);
    LOG_I(TAG, "   Custom PIDs: %d", g_config_manager.custom_pids_count);
    LOG_I(TAG, "   Active index: %d", g_config_manager.active_pid_index);
    
    // Write complete configuration (device + PIDs)
    esp_err_t ret = write_config_to_file(&g_config_manager.device);
    
    if (ret == ESP_OK) {
        LOG_I(TAG, "✅ CONFIGURATION SAVED SUCCESSFULLY");
        LOG_I(TAG, "   File: %s", g_config_manager.config_file_path);
        LOG_I(TAG, "   Size: %zu bytes", config_get_file_size());
    } else {
        LOG_E(TAG, "❌ Failed to save configuration: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

esp_err_t save_current_device_to_config(void) {
    LOG_I(TAG, "💾 SAVING CURRENT ACTIVE DEVICE TO CONFIG");

    const discovered_device_t* active_device = elm327_get_active_device();


    if (!active_device) {
        LOG_E(TAG, "❌ No active device available");
        return ESP_ERR_INVALID_STATE;
    }

    if (!active_device->is_elm327) {
        LOG_E(TAG, "❌ Device is not a validated ELM327 adapter");
        return ESP_ERR_NOT_SUPPORTED;
    }


    
    LOG_I(TAG, "✅ Saving real device configuration:");
    LOG_I(TAG, "   Device: %s", active_device->name);
    LOG_I(TAG, "   Write: %d, Notify: %d, Read: %d", 
             active_device->working_write_handle,
             active_device->working_notify_handle, 
             active_device->working_read_handle);
    
    // Create config from active device (using existing function)
    device_config_t real_config = create_config_from_device(active_device);
    
    LOG_I(TAG, "📋 Generated configuration:");
    LOG_I(TAG, "   Service: %s", real_config.service_uuid);
    LOG_I(TAG, "   Write Char: %s", real_config.write_char_uuid);
    LOG_I(TAG, "   Response Char: %s", real_config.response_char_uuid);
    LOG_I(TAG, "   Response Method: %s", config_response_method_to_string(real_config.response_method));
    
    // Save to persistent storage
    esp_err_t ret = config_set_device(&real_config);
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to set device config: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = config_save();
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to save: %s", esp_err_to_name(ret));
        return ret;
    }

    LOG_I(TAG, "✅ REAL DEVICE CONFIG SAVED SUCCESSFULLY");
    LOG_I(TAG, "   💾 Exact working characteristics saved to flash");
    LOG_I(TAG, "   ⚡ Next boot will connect directly - no discovery needed");

    return ESP_OK;
}

esp_err_t config_clear(void) {
    LOG_I(TAG, "🗑️ CLEARING CONFIGURATION");

    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    // Delete config file
    if (unlink(g_config_manager.config_file_path) != 0) {
        LOG_W(TAG, "⚠️ Could not delete config file (may not exist)");
    } else {
        LOG_I(TAG, "  🗑️ Config file deleted");
    }

    // Reset to default configuration
    init_default_config(&g_config_manager.device);

    LOG_I(TAG, "✅ Configuration cleared successfully");

    return ESP_OK;
}

esp_err_t config_clear_device_only(void) {
    LOG_I(TAG, "🗑️ CLEARING DEVICE CONFIGURATION (preserving PIDs)");

    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    // Reset only device configuration to defaults
    init_default_config(&g_config_manager.device);

    // Save to file - this preserves PID configuration
    esp_err_t ret = config_save();

    if (ret == ESP_OK) {
        LOG_I(TAG, "✅ Device configuration cleared (PIDs preserved)");
    } else {
        LOG_E(TAG, "❌ Failed to save after clearing device");
    }

    return ret;
}

const device_config_t* config_get_device(void) {
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return NULL;
    }
    
    return &g_config_manager.device;
}

esp_err_t config_set_device(const device_config_t* device_config) {
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (!device_config) {
        LOG_E(TAG, "❌ Device config is NULL");
        return ESP_ERR_INVALID_ARG;
    }
    
    LOG_I(TAG, "📝 Setting device configuration");
    
    // Copy configuration
    memcpy(&g_config_manager.device, device_config, sizeof(device_config_t));
    
    LOG_I(TAG, "✅ Device configuration updated in memory");
    LOG_I(TAG, "  📱 Device: %s (%s)", 
             g_config_manager.device.device_name,
             g_config_manager.device.device_address);
    
    return ESP_OK;
}

esp_err_t config_update_discovered_device(const char* device_name,
                                         const char* device_address,
                                         const char* service_uuid,
                                         const char* write_char_uuid,
                                         const char* response_char_uuid,
                                         config_response_method_t response_method) {
    
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    LOG_I(TAG, "🔧 UPDATING CONFIGURATION WITH DISCOVERED DEVICE");
    LOG_I(TAG, "  📱 Device Name: %s", device_name ? device_name : "NULL");
    LOG_I(TAG, "  📍 Device Address: %s", device_address ? device_address : "NULL");
    LOG_I(TAG, "  🔧 Service UUID: %s", service_uuid ? service_uuid : "NULL");
    LOG_I(TAG, "  ✍️ Write Char UUID: %s", write_char_uuid ? write_char_uuid : "NULL");
    LOG_I(TAG, "  📨 Response Char UUID: %s", response_char_uuid ? response_char_uuid : "NULL");
    LOG_I(TAG, "  📡 Response Method: %s", config_response_method_to_string(response_method));
    
    device_config_t* config = &g_config_manager.device;
    
    // Update device configuration
    if (device_name) {
        strncpy(config->device_name, device_name, sizeof(config->device_name) - 1);
        config->device_name[sizeof(config->device_name) - 1] = '\0';
    }
    
    if (device_address) {
        strncpy(config->device_address, device_address, sizeof(config->device_address) - 1);
        config->device_address[sizeof(config->device_address) - 1] = '\0';
    }
    
    if (service_uuid) {
        strncpy(config->service_uuid, service_uuid, sizeof(config->service_uuid) - 1);
        config->service_uuid[sizeof(config->service_uuid) - 1] = '\0';
    }
    
    if (write_char_uuid) {
        strncpy(config->write_char_uuid, write_char_uuid, sizeof(config->write_char_uuid) - 1);
        config->write_char_uuid[sizeof(config->write_char_uuid) - 1] = '\0';
    }
    
    if (response_char_uuid) {
        strncpy(config->response_char_uuid, response_char_uuid, sizeof(config->response_char_uuid) - 1);
        config->response_char_uuid[sizeof(config->response_char_uuid) - 1] = '\0';
    }
    
    config->response_method = response_method;
    config->last_updated = esp_timer_get_time() / 1000;
    
    // Validate the updated configuration
    config->valid = validate_device_config(config);
    
    LOG_I(TAG, "  ✅ Configuration updated (valid: %s)", config->valid ? "YES" : "NO");
    
    return ESP_OK;
}

bool config_is_device_valid(void) {
    if (!g_config_manager.initialized) {
        return false;
    }
    
    return g_config_manager.device.valid;
}

size_t config_get_file_size(void) {
    struct stat st;
    if (stat(g_config_manager.config_file_path, &st) == 0) {
        return st.st_size;
    }
    return 0;
}

void config_print_current(void) {
    if (!g_config_manager.initialized) {
        LOG_W(TAG, "Configuration not initialized");
        return;
    }
    
    const device_config_t* config = &g_config_manager.device;
    
    LOG_I(TAG, "📋 CURRENT CONFIGURATION:");
    LOG_I(TAG, "  ✅ Valid: %s", config->valid ? "YES" : "NO");
    LOG_I(TAG, "  📱 Device Name: '%s'", config->device_name);
    LOG_I(TAG, "  📍 Device Address: '%s'", config->device_address);
    LOG_I(TAG, "  🔧 Service UUID: '%s'", config->service_uuid);
    LOG_I(TAG, "  ✍️ Write Char UUID: '%s'", config->write_char_uuid);
    LOG_I(TAG, "  📨 Response Char UUID: '%s'", config->response_char_uuid);
    LOG_I(TAG, "  📡 Response Method: %s", config_response_method_to_string(config->response_method));
    LOG_I(TAG, "  🕐 Last Updated: %lu ms", config->last_updated);
}

const char* config_response_method_to_string(config_response_method_t method) {
    switch (method) {
        case CONFIG_RESPONSE_METHOD_READ:
            return "READ";
        case CONFIG_RESPONSE_METHOD_NOTIFY:
            return "NOTIFY";
        default:
            return "UNKNOWN";
    }
}

config_response_method_t config_response_method_from_string(const char* method_str) {
    if (!method_str) {
        return CONFIG_RESPONSE_METHOD_READ;
    }
    
    if (strcasecmp(method_str, "NOTIFY") == 0) {
        return CONFIG_RESPONSE_METHOD_NOTIFY;
    }
    
    return CONFIG_RESPONSE_METHOD_READ;  // Default
}

// Private function implementations

static esp_err_t ensure_spiffs_mounted(void) {
    LOG_I(TAG, "📂 Ensuring SPIFFS is mounted");
    
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = NULL,  // Will use first SPIFFS partition found
        .max_files = 5,
        .format_if_mount_failed = true
    };

    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    
    if (ret != ESP_OK) {
        if (ret == ESP_FAIL) {
            LOG_E(TAG, "❌ Failed to mount or format filesystem");
        } else if (ret == ESP_ERR_NOT_FOUND) {
            LOG_E(TAG, "❌ Failed to find SPIFFS partition");
        } else {
            LOG_E(TAG, "❌ Failed to initialize SPIFFS (%s)", esp_err_to_name(ret));
        }
        return ret;
    }
    
    size_t total = 0, used = 0;
    ret = esp_spiffs_info(NULL, &total, &used);
    if (ret != ESP_OK) {
        LOG_W(TAG, "⚠️ Could not get SPIFFS partition information (%s)", esp_err_to_name(ret));
        LOG_I(TAG, "✅ SPIFFS mounted successfully (size info unavailable)");
    } else {
        LOG_I(TAG, "✅ SPIFFS mounted successfully");
        LOG_I(TAG, "📊 SPIFFS: %d KB total, %d KB used", total / 1024, used / 1024);
    }
    
    return ESP_OK;
}

static esp_err_t write_config_to_file(const device_config_t* config) {
    LOG_I(TAG, "📝 Writing configuration to file");
    
    // Convert to JSON
    cJSON* json = device_config_to_json(config);
    if (!json) {
        LOG_E(TAG, "❌ Failed to create JSON object");
        return ESP_ERR_NO_MEM;
    }
    
    // Convert JSON to string (unformatted - saves ~40% of SPIFFS space)
    char* json_string = cJSON_PrintUnformatted(json);
    cJSON_Delete(json);

    if (!json_string) {
        LOG_E(TAG, "❌ Failed to serialize JSON");
        return ESP_ERR_NO_MEM;
    }

    size_t json_length = strlen(json_string);
    LOG_I(TAG, "  📄 JSON size: %zu bytes", json_length);

    if (json_length > CONFIG_MAX_FILE_SIZE) {
        LOG_E(TAG, "❌ Configuration too large: %zu bytes (max: %d)",
              json_length, CONFIG_MAX_FILE_SIZE);
        free(json_string);
        return ESP_ERR_INVALID_SIZE;
    }

    // Write to a temporary file first, then atomically replace the live config.
    // A power loss or full filesystem then leaves the previous config intact.
    FILE* file = fopen(CONFIG_FILE_TMP_PATH, "w");
    if (!file) {
        LOG_E(TAG, "❌ Failed to open temporary config file for writing");
        free(json_string);
        return ESP_ERR_NOT_FOUND;
    }

    size_t written = fwrite(json_string, 1, json_length, file);
    free(json_string);

    bool write_ok = (written == json_length);
    if (!write_ok) {
        LOG_E(TAG, "❌ Partial write to config file: %zu of %zu bytes", written, json_length);
    }

    if (fflush(file) != 0) {
        LOG_E(TAG, "❌ Failed to flush config file");
        write_ok = false;
    }

    if (fclose(file) != 0) {
        LOG_E(TAG, "❌ Failed to close config file");
        write_ok = false;
    }

    if (!write_ok) {
        unlink(CONFIG_FILE_TMP_PATH);
        return ESP_ERR_INVALID_SIZE;
    }

    // SPIFFS rename() does not overwrite an existing destination
    unlink(g_config_manager.config_file_path);

    if (rename(CONFIG_FILE_TMP_PATH, g_config_manager.config_file_path) != 0) {
        LOG_E(TAG, "❌ Failed to replace config file");
        unlink(CONFIG_FILE_TMP_PATH);
        return ESP_FAIL;
    }

    LOG_I(TAG, "✅ Configuration written successfully (%zu bytes)", written);

    return ESP_OK;
}

static esp_err_t read_config_from_file(device_config_t* config) {
    LOG_I(TAG, "📖 Reading configuration from file");
    
    FILE* file = fopen(g_config_manager.config_file_path, "r");
    if (!file) {
        LOG_E(TAG, "❌ Failed to open config file for reading");
        return ESP_ERR_NOT_FOUND;
    }
    
    // Get file size
    fseek(file, 0, SEEK_END);
    long file_size = ftell(file);
    fseek(file, 0, SEEK_SET);
    
    if (file_size <= 0 || file_size > CONFIG_MAX_FILE_SIZE) {
        LOG_E(TAG, "❌ Invalid file size: %ld bytes", file_size);
        fclose(file);
        return ESP_ERR_INVALID_SIZE;
    }
    
    // Read file content
    char* buffer = malloc(file_size + 1);
    if (!buffer) {
        LOG_E(TAG, "❌ Failed to allocate memory for file content");
        fclose(file);
        return ESP_ERR_NO_MEM;
    }
    
    size_t read_size = fread(buffer, 1, file_size, file);
    fclose(file);
    
    if (read_size != file_size) {
        LOG_E(TAG, "❌ Failed to read complete file");
        free(buffer);
        return ESP_ERR_INVALID_SIZE;
    }
    
    buffer[file_size] = '\0';
    LOG_I(TAG, "  📄 Read %zu bytes from config file", read_size);

    // Parse JSON
    cJSON* json = cJSON_Parse(buffer);
    free(buffer);
    
    if (!json) {
        LOG_E(TAG, "❌ Failed to parse JSON: %s", cJSON_GetErrorPtr());
        return ESP_ERR_INVALID_ARG;
    }
    
    // Convert JSON to config structure
    esp_err_t ret = device_config_from_json(json, config);
    cJSON_Delete(json);
    
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to parse device configuration");
        return ret;
    }
    
    LOG_I(TAG, "✅ Configuration read successfully");
    
    return ESP_OK;
}

static cJSON* device_config_to_json(const device_config_t* config) {
    LOG_I(TAG, "🔄 Converting configuration to JSON (with PID config)");
    
    cJSON* json = cJSON_CreateObject();
    if (!json) {
        LOG_E(TAG, "❌ Failed to create JSON object");
        return NULL;
    }
    
    // Device configuration
    cJSON_AddBoolToObject(json, "valid", config->valid);
    cJSON_AddStringToObject(json, "device_name", config->device_name);
    cJSON_AddStringToObject(json, "device_address", config->device_address);
    cJSON_AddStringToObject(json, "service_uuid", config->service_uuid);
    cJSON_AddStringToObject(json, "write_char_uuid", config->write_char_uuid);
    cJSON_AddStringToObject(json, "response_char_uuid", config->response_char_uuid);
    cJSON_AddStringToObject(json, "response_method", 
                            config_response_method_to_string(config->response_method));
    cJSON_AddNumberToObject(json, "last_updated", config->last_updated);
    
    // ADD PID CONFIGURATION HERE
    cJSON* pid_config = cJSON_CreateObject();
    if (pid_config) {
        // Add display list
        cJSON* display_list_array = cJSON_CreateArray();
        if (display_list_array) {
            for (int i = 0; i < g_config_manager.display_list_count; i++) {
                cJSON* display_item = cJSON_CreateObject();
                if (display_item) {
                    const pid_display_config_t* display = &g_config_manager.display_list[i];
                    cJSON_AddNumberToObject(display_item, "pid_index", display->pid_table_index);
                    
                    const char* display_type_str = 
                        display->display_type == PID_DISPLAY_GAUGE ? "gauge" :
                        display->display_type == PID_DISPLAY_NUMERIC ? "numeric" : "bar";
                    cJSON_AddStringToObject(display_item, "display_type", display_type_str);
                    
                    cJSON_AddNumberToObject(display_item, "update_interval", display->update_interval_ms);
                    cJSON_AddItemToArray(display_list_array, display_item);
                }
            }
            cJSON_AddItemToObject(pid_config, "display_list", display_list_array);
        }
        
        // Add custom PIDs
        cJSON* custom_pids_array = cJSON_CreateArray();
        if (custom_pids_array) {
            for (int i = 0; i < g_config_manager.custom_pids_count; i++) {
                cJSON* custom_item = cJSON_CreateObject();
                if (custom_item) {
                    const pid_info_t* custom = &g_config_manager.custom_pids[i].info;
                    cJSON_AddStringToObject(custom_item, "name", custom->name);
                    cJSON_AddStringToObject(custom_item, "request_pid", custom->request_pid);
                    cJSON_AddStringToObject(custom_item, "response_pid", custom->response_pid);
                    cJSON_AddStringToObject(custom_item, "unit", custom->unit);
                    cJSON_AddStringToObject(custom_item, "header", custom->header);
                    cJSON_AddNumberToObject(custom_item, "data_bytes", custom->data_bytes);
                    cJSON_AddNumberToObject(custom_item, "start_byte", custom->start_byte);
                    cJSON_AddBoolToObject(custom_item, "is_signed", custom->is_signed);
                    // A double holds every uint32_t exactly; read back via valuedouble
                    cJSON_AddNumberToObject(custom_item, "bit_mask", (double)custom->bit_mask);
                    cJSON_AddNumberToObject(custom_item, "pre_offset", custom->pre_offset);
                    cJSON_AddNumberToObject(custom_item, "scale", custom->scale);
                    cJSON_AddNumberToObject(custom_item, "post_offset", custom->post_offset);
                    cJSON_AddNumberToObject(custom_item, "decimal_places", custom->decimal_places);
                    cJSON_AddNumberToObject(custom_item, "min_value", custom->min_value);
                    cJSON_AddNumberToObject(custom_item, "max_value", custom->max_value);
                    cJSON_AddNumberToObject(custom_item, "label_scale_factor", custom->label_scale_factor);
                    cJSON_AddNumberToObject(custom_item, "needle_scale_factor", custom->needle_scale_factor);
                    cJSON_AddBoolToObject(custom_item, "is_supported", custom->is_supported);
                    cJSON_AddItemToArray(custom_pids_array, custom_item);
                }
            }
            cJSON_AddItemToObject(pid_config, "custom_pids", custom_pids_array);
        }
        
        // Add active PID index
        cJSON_AddNumberToObject(pid_config, "active_pid_index", g_config_manager.active_pid_index);

        // Table layout the pid_index values refer to (see BUILTIN_PID_COUNT_LEGACY)
        cJSON_AddNumberToObject(pid_config, "builtin_pid_count", (double)obd2_get_builtin_pid_count());
        
        // Add PID config to main JSON
        cJSON_AddItemToObject(json, "pid_config", pid_config);
        
        LOG_I(TAG, "✅ PID configuration added to JSON");
        LOG_I(TAG, "   Display list: %d PIDs", g_config_manager.display_list_count);
        LOG_I(TAG, "   Custom PIDs: %d", g_config_manager.custom_pids_count);
        LOG_I(TAG, "   Active index: %d", g_config_manager.active_pid_index);
    }
    
    return json;
}

static esp_err_t device_config_from_json(const cJSON* json, device_config_t* config) {
    if (!json || !config) {
        return ESP_ERR_INVALID_ARG;
    }
    
    // Initialize with defaults first
    init_default_config(config);
    
    // Extract JSON values
    const cJSON* valid = cJSON_GetObjectItem(json, "valid");
    const cJSON* device_name = cJSON_GetObjectItem(json, "device_name");
    const cJSON* device_address = cJSON_GetObjectItem(json, "device_address");
    const cJSON* service_uuid = cJSON_GetObjectItem(json, "service_uuid");
    const cJSON* write_char_uuid = cJSON_GetObjectItem(json, "write_char_uuid");
    const cJSON* response_char_uuid = cJSON_GetObjectItem(json, "response_char_uuid");
    const cJSON* response_method = cJSON_GetObjectItem(json, "response_method");
    const cJSON* last_updated = cJSON_GetObjectItem(json, "last_updated");
    
    // Update configuration from JSON
    if (cJSON_IsBool(valid)) {
        config->valid = cJSON_IsTrue(valid);
    }
    
    if (cJSON_IsString(device_name) && device_name->valuestring) {
        strncpy(config->device_name, device_name->valuestring, sizeof(config->device_name) - 1);
        config->device_name[sizeof(config->device_name) - 1] = '\0';
    }
    
    if (cJSON_IsString(device_address) && device_address->valuestring) {
        strncpy(config->device_address, device_address->valuestring, sizeof(config->device_address) - 1);
        config->device_address[sizeof(config->device_address) - 1] = '\0';
    }
    
    if (cJSON_IsString(service_uuid) && service_uuid->valuestring) {
        strncpy(config->service_uuid, service_uuid->valuestring, sizeof(config->service_uuid) - 1);
        config->service_uuid[sizeof(config->service_uuid) - 1] = '\0';
    }
    
    if (cJSON_IsString(write_char_uuid) && write_char_uuid->valuestring) {
        strncpy(config->write_char_uuid, write_char_uuid->valuestring, sizeof(config->write_char_uuid) - 1);
        config->write_char_uuid[sizeof(config->write_char_uuid) - 1] = '\0';
    }
    
    if (cJSON_IsString(response_char_uuid) && response_char_uuid->valuestring) {
        strncpy(config->response_char_uuid, response_char_uuid->valuestring, sizeof(config->response_char_uuid) - 1);
        config->response_char_uuid[sizeof(config->response_char_uuid) - 1] = '\0';
    }
    
    if (cJSON_IsString(response_method) && response_method->valuestring) {
        config->response_method = config_response_method_from_string(response_method->valuestring);
    }
    
    if (cJSON_IsNumber(last_updated)) {
        config->last_updated = (uint32_t)last_updated->valuedouble;
    }
    
    // Re-validate configuration after loading
    config->valid = validate_device_config(config);

    bool locked = config_lock();  // May run before config_init() on first load

    const cJSON* pid_config_node = cJSON_GetObjectItem(json, "pid_config");
    if (pid_config_node && cJSON_IsObject(pid_config_node)) {
        LOG_I(TAG, "📊 Found PID configuration in file");
        load_pid_config_from_json(pid_config_node, &g_config_manager);
    } else {
        LOG_I(TAG, "📄 No PID configuration in file (will be created by web config)");
        // Initialize with empty PID config
        memset(&g_config_manager.display_list, 0, sizeof(g_config_manager.display_list));
        g_config_manager.display_list_count = 0;
        g_config_manager.custom_pids_count = 0;
        g_config_manager.active_pid_index = 0;
    }

    // Custom PIDs must reach the OBD2 module before the display list is resolved,
    // since display entries can reference them by table index
    custom_pids_publish();

    if (locked) {
        config_unlock();
    }

    return ESP_OK;
}

static void init_default_config(device_config_t* config) {
    memset(config, 0, sizeof(device_config_t));
    
    config->valid = false;
    strcpy(config->device_name, "");
    strcpy(config->device_address, "");
    strcpy(config->service_uuid, "");
    strcpy(config->write_char_uuid, "");
    strcpy(config->response_char_uuid, "");
    config->response_method = CONFIG_RESPONSE_METHOD_READ;
    config->last_updated = 0;
}

static bool validate_device_config(const device_config_t* config) {
    if (!config) {
        LOG_E(TAG, "❌ Validation failed: config is NULL");
        return false;
    }

    // Check if all required fields are present
    if (strlen(config->device_name) == 0) {
        LOG_E(TAG, "❌ Validation failed: device_name is empty");
        return false;
    }
    if (strlen(config->device_address) == 0) {
        LOG_E(TAG, "❌ Validation failed: device_address is empty");
        return false;
    }
    if (strlen(config->service_uuid) == 0) {
        LOG_E(TAG, "❌ Validation failed: service_uuid is empty");
        return false;
    }
    if (strlen(config->write_char_uuid) == 0) {
        LOG_E(TAG, "❌ Validation failed: write_char_uuid is empty");
        return false;
    }
    if (strlen(config->response_char_uuid) == 0) {
        LOG_E(TAG, "❌ Validation failed: response_char_uuid is empty");
        return false;
    }

    // Validate MAC address format
    if (!is_valid_mac_address(config->device_address)) {
        LOG_E(TAG, "❌ Validation failed: invalid MAC address format: '%s'", config->device_address);
        return false;
    }

    // Validate UUID formats (basic check)
    if (!is_valid_uuid(config->service_uuid)) {
        LOG_E(TAG, "❌ Validation failed: invalid service_uuid format: '%s' (len=%zu)",
              config->service_uuid, strlen(config->service_uuid));
        return false;
    }
    if (!is_valid_uuid(config->write_char_uuid)) {
        LOG_E(TAG, "❌ Validation failed: invalid write_char_uuid format: '%s' (len=%zu)",
              config->write_char_uuid, strlen(config->write_char_uuid));
        return false;
    }
    if (!is_valid_uuid(config->response_char_uuid)) {
        LOG_E(TAG, "❌ Validation failed: invalid response_char_uuid format: '%s' (len=%zu)",
              config->response_char_uuid, strlen(config->response_char_uuid));
        return false;
    }
    
    return true;
}

static bool is_valid_mac_address(const char* mac) {
    if (!mac || strlen(mac) != 17) {
        return false;
    }
    
    for (int i = 0; i < 17; i++) {
        if (i % 3 == 2) {
            if (mac[i] != ':') return false;
        } else {
            if (!isxdigit((unsigned char)mac[i])) return false;
        }
    }
    
    return true;
}

static bool is_valid_uuid(const char* uuid) {
    if (!uuid) {
        return false;
    }
    
    size_t len = strlen(uuid);
    
    // Support both short UUIDs (4 chars) and full UUIDs (36 chars with dashes)
    if (len != 4 && len != 36) {
        return false;
    }
    
    // For 4-character short UUIDs, just check if all are hex digits
    if (len == 4) {
        for (int i = 0; i < 4; i++) {
            if (!isxdigit((unsigned char)uuid[i])) {
                return false;
            }
        }
        return true;
    }
    
    // For 36-character full UUIDs, check format: XXXXXXXX-XXXX-XXXX-XXXX-XXXXXXXXXXXX
    if (len == 36) {
        for (int i = 0; i < 36; i++) {
            if (i == 8 || i == 13 || i == 18 || i == 23) {
                if (uuid[i] != '-') return false;
            } else {
                if (!isxdigit((unsigned char)uuid[i])) return false;
            }
        }
        return true;
    }
    
    return false;
}


static pid_display_type_t config_pid_display_type_from_string(const char* type_str) {
    if (!type_str) return PID_DISPLAY_NUMERIC;
    
    if (strcmp(type_str, "gauge") == 0) return PID_DISPLAY_GAUGE;
    if (strcmp(type_str, "bar") == 0) return PID_DISPLAY_BAR;
    if (strcmp(type_str, "numeric") == 0) return PID_DISPLAY_NUMERIC;
    
    return PID_DISPLAY_NUMERIC; // default
}


/**
 * @brief Translate the loaded display list to the current built-in table
 *
 * Entries showing a built-in PID that no longer exists are dropped; the active
 * position stays on the same PID where possible.
 */
static void migrate_display_list(config_manager_t* config, size_t saved_builtin_count) {
    LOG_W(TAG, "⚠️ Built-in PID table changed (%u -> %u entries) - migrating display list",
          (unsigned)saved_builtin_count, (unsigned)obd2_get_builtin_pid_count());

    uint8_t old_count = config->display_list_count;
    uint8_t active = config->active_pid_index;
    uint8_t kept = 0;
    for (uint8_t i = 0; i < old_count; i++) {
        pid_display_config_t item = config->display_list[i];
        size_t index = obd2_migrate_pid_index(item.pid_table_index, saved_builtin_count);
        if (index == SIZE_MAX || index > UINT16_MAX) {
            LOG_W(TAG, "⚠️ Display position %u: built-in PID #%u was removed - dropped",
                  (unsigned)i, (unsigned)item.pid_table_index);
            if (i < config->active_pid_index && active > 0) {
                active--;   // Keep the active position on the same PID
            }
            continue;
        }
        item.pid_table_index = (uint16_t)index;
        config->display_list[kept++] = item;
    }
    for (uint8_t i = kept; i < old_count; i++) {
        memset(&config->display_list[i], 0, sizeof(pid_display_config_t));
    }
    config->display_list_count = kept;
    config->active_pid_index = (active < kept) ? active : 0;

    s_pid_indices_migrated = true;
}

static esp_err_t load_pid_config_from_json(const cJSON* pid_config, config_manager_t* config) {
    if (!pid_config || !config) return ESP_ERR_INVALID_ARG;
    const cJSON* item;
    
    // Load display list
    if ((item = cJSON_GetObjectItem(pid_config, "display_list")) && cJSON_IsArray(item)) {
        int array_size = cJSON_GetArraySize(item);
        config->display_list_count = (array_size > MAX_PID_LIST_SIZE) ? MAX_PID_LIST_SIZE : array_size;
        
        for (int i = 0; i < config->display_list_count; i++) {
            cJSON* display_item = cJSON_GetArrayItem(item, i);
            if (display_item && cJSON_IsObject(display_item)) {
                pid_display_config_t* display = &config->display_list[i];
                
                cJSON* field;
                if ((field = cJSON_GetObjectItem(display_item, "pid_index")) && cJSON_IsNumber(field)) {
                    display->pid_table_index = field->valueint;
                }
                if ((field = cJSON_GetObjectItem(display_item, "display_type")) && cJSON_IsString(field)) {
                    display->display_type = config_pid_display_type_from_string(field->valuestring);
                }
                if ((field = cJSON_GetObjectItem(display_item, "update_interval")) && cJSON_IsNumber(field)) {
                    display->update_interval_ms = field->valueint;
                }
            }
        }
    }
    
    // Load custom PIDs
    if ((item = cJSON_GetObjectItem(pid_config, "custom_pids")) && cJSON_IsArray(item)) {
        int array_size = cJSON_GetArraySize(item);
        config->custom_pids_count = (array_size > MAX_CUSTOM_PIDS) ? MAX_CUSTOM_PIDS : array_size;
        
        // Keys must match device_config_to_json() exactly, or a saved custom PID
        // comes back stripped of everything but its name
        for (int i = 0; i < config->custom_pids_count; i++) {
            cJSON* pid_item = cJSON_GetArrayItem(item, i);
            if (pid_item && cJSON_IsObject(pid_item)) {
                custom_pid_entry_t* entry = &config->custom_pids[i];
                memset(entry, 0, sizeof(*entry));
                custom_pid_bind(entry);
                pid_info_t* custom = &entry->info;

                cJSON* field;
                if ((field = cJSON_GetObjectItem(pid_item, "name")) && cJSON_IsString(field)) {
                    strncpy(entry->name, field->valuestring, sizeof(entry->name) - 1);
                }
                if ((field = cJSON_GetObjectItem(pid_item, "request_pid")) && cJSON_IsString(field)) {
                    strncpy(entry->request_pid, field->valuestring, sizeof(entry->request_pid) - 1);
                }
                if ((field = cJSON_GetObjectItem(pid_item, "response_pid")) && cJSON_IsString(field)) {
                    strncpy(entry->response_pid, field->valuestring, sizeof(entry->response_pid) - 1);
                }
                // Older firmware stored the request code as the default response,
                // which never matches an answer; repair such entries on load
                if (entry->response_pid[0] == '\0' ||
                    strcasecmp(entry->response_pid, entry->request_pid) == 0) {
                    derive_response_pid(entry->request_pid, entry->response_pid,
                                        sizeof(entry->response_pid));
                }
                // Kept as-is (the API rejects it now), but such an entry also
                // receives a built-in PID's responses
                if (builtin_pid_has_response(entry->response_pid)) {
                    LOG_W(TAG, "⚠️ Custom PID '%s': response %s collides with a built-in PID",
                          entry->name, entry->response_pid);
                }
                if ((field = cJSON_GetObjectItem(pid_item, "unit")) && cJSON_IsString(field)) {
                    strncpy(entry->unit, field->valuestring, sizeof(entry->unit) - 1);
                }
                if ((field = cJSON_GetObjectItem(pid_item, "header")) && cJSON_IsString(field)) {
                    strncpy(entry->header, field->valuestring, sizeof(entry->header) - 1);
                }
                // Kept as-is (the API rejects it now); the request scheduler
                // refuses to send such a PID
                if (entry->header[0] != '\0' && !obd2_rx_filter_for_header(entry->header, NULL)) {
                    LOG_W(TAG, "⚠️ Custom PID '%s': header '%s' is not an 11-bit CAN ID (3 hex chars, max 7F7)",
                          entry->name, entry->header);
                }
                uint32_t number;
                if ((field = cJSON_GetObjectItem(pid_item, "data_bytes")) && cJSON_IsNumber(field)) {
                    // Out-of-range values become 0 and are repaired by the layout check below
                    custom->data_bytes = json_get_uint(field, 255, &number) ? (uint8_t)number : 0;
                }
                // Optional - files written before these fields existed read as 0 / false
                if ((field = cJSON_GetObjectItem(pid_item, "start_byte"))) {
                    if (json_get_uint(field, 255, &number)) {
                        custom->start_byte = (uint8_t)number;
                    } else {
                        LOG_W(TAG, "⚠️ Custom PID '%s': invalid start_byte, using 0", entry->name);
                    }
                }
                if ((field = cJSON_GetObjectItem(pid_item, "is_signed"))) {
                    if (cJSON_IsBool(field)) {
                        custom->is_signed = cJSON_IsTrue(field);
                    } else {
                        LOG_W(TAG, "⚠️ Custom PID '%s': invalid is_signed, using false", entry->name);
                    }
                }
                if ((field = cJSON_GetObjectItem(pid_item, "bit_mask"))) {
                    // valuedouble, not valueint: cJSON saturates valueint at INT_MAX
                    if (json_get_uint(field, 4294967295.0, &number)) {
                        custom->bit_mask = number;
                    } else {
                        LOG_W(TAG, "⚠️ Custom PID '%s': invalid bit_mask, using none", entry->name);
                    }
                }
                if ((field = cJSON_GetObjectItem(pid_item, "pre_offset")) && cJSON_IsNumber(field)) {
                    custom->pre_offset = field->valuedouble;
                }
                if ((field = cJSON_GetObjectItem(pid_item, "scale")) && cJSON_IsNumber(field)) {
                    custom->scale = field->valuedouble;
                }
                if ((field = cJSON_GetObjectItem(pid_item, "post_offset")) && cJSON_IsNumber(field)) {
                    custom->post_offset = field->valuedouble;
                }
                if ((field = cJSON_GetObjectItem(pid_item, "decimal_places")) && cJSON_IsNumber(field)) {
                    custom->decimal_places = (uint8_t)field->valueint;
                }
                if ((field = cJSON_GetObjectItem(pid_item, "min_value")) && cJSON_IsNumber(field)) {
                    custom->min_value = field->valuedouble;
                }
                if ((field = cJSON_GetObjectItem(pid_item, "max_value")) && cJSON_IsNumber(field)) {
                    custom->max_value = field->valuedouble;
                }
                if ((field = cJSON_GetObjectItem(pid_item, "label_scale_factor")) && cJSON_IsNumber(field)) {
                    custom->label_scale_factor = field->valuedouble;
                }
                if ((field = cJSON_GetObjectItem(pid_item, "needle_scale_factor")) && cJSON_IsNumber(field)) {
                    custom->needle_scale_factor = field->valuedouble;
                }

                // Apply the same rules as config_add_custom_pid(), but repair
                // instead of rejecting - a bad entry must not block the whole file
                char layout_err[96];
                if (!custom_pid_validate_layout(custom, true, layout_err, sizeof(layout_err))) {
                    LOG_W(TAG, "⚠️ Custom PID '%s': %s - repaired", entry->name, layout_err);
                }
                if (custom->decimal_places > 3) custom->decimal_places = 3;
                if (custom->scale <= 0) custom->scale = 1.0;
                if (custom->label_scale_factor <= 0) custom->label_scale_factor = 1.0;
                if (custom->needle_scale_factor <= 0) custom->needle_scale_factor = 1.0;

                custom->is_supported = true;
            }
        }
    }
    
    if ((item = cJSON_GetObjectItem(pid_config, "active_pid_index")) && cJSON_IsNumber(item)) {
        config->active_pid_index = item->valueint;
    }

    size_t saved_builtin_count = BUILTIN_PID_COUNT_LEGACY;
    if ((item = cJSON_GetObjectItem(pid_config, "builtin_pid_count")) && cJSON_IsNumber(item) &&
        item->valuedouble >= 0) {
        saved_builtin_count = (size_t)item->valuedouble;
    }
    if (saved_builtin_count != obd2_get_builtin_pid_count()) {
        migrate_display_list(config, saved_builtin_count);
    }

    return ESP_OK;
}

uint8_t config_get_display_list_count(void) {
    if (!g_config_manager.initialized) {
        LOG_W(TAG, "⚠️ Configuration not initialized - returning 0 display count");
        return 0;
    }

    if (!config_lock()) {
        LOG_W(TAG, "⚠️ Config lock timeout - returning 0 display count");
        return 0;
    }
    uint8_t count = g_config_manager.display_list_count;
    config_unlock();

    return count;
}

uint8_t config_get_display_list_snapshot(pid_display_config_t *out, uint8_t out_capacity) {
    if (!out || out_capacity == 0) {
        return 0;
    }

    if (!g_config_manager.initialized) {
        LOG_W(TAG, "⚠️ Configuration not initialized - returning empty display list");
        return 0;
    }

    if (!config_lock()) {
        LOG_W(TAG, "⚠️ Config lock timeout - returning empty display list");
        return 0;
    }

    uint8_t count = g_config_manager.display_list_count;
    if (count > out_capacity) {
        count = out_capacity;
    }
    memcpy(out, g_config_manager.display_list, count * sizeof(pid_display_config_t));

    config_unlock();

    return count;
}

esp_err_t config_save_displayed_pids(const cJSON *request, char *err, size_t err_size) {
    LOG_I(TAG, "💾 Saving displayed PIDs configuration");

    if (err && err_size) {
        err[0] = '\0';
    }
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    const cJSON *displayed_pids_array = request ? cJSON_GetObjectItem(request, "displayedPids") : NULL;
    if (!displayed_pids_array || !cJSON_IsArray(displayed_pids_array)) {
        LOG_E(TAG, "❌ Invalid displayed PIDs array");
        if (err) snprintf(err, err_size, "Missing or invalid displayedPids array");
        return ESP_ERR_INVALID_ARG;
    }

    int array_size = cJSON_GetArraySize(displayed_pids_array);
    if (array_size > MAX_PID_LIST_SIZE) {
        LOG_W(TAG, "⚠️ Too many PIDs (%d), limiting to %d", array_size, MAX_PID_LIST_SIZE);
        array_size = MAX_PID_LIST_SIZE;
    }

    // Hold the lock while resolving and committing: the ids refer to the custom
    // PID list as it is now, which add/update/delete change under the same lock
    if (!config_lock()) {
        LOG_E(TAG, "❌ Config lock timeout - display list not saved");
        if (err) snprintf(err, err_size, "Configuration busy, try again");
        return ESP_ERR_TIMEOUT;
    }

    if (!custom_pids_rev_matches(request, err, err_size)) {
        config_unlock();
        return ESP_ERR_INVALID_VERSION;
    }

    // Build the new list aside, so a rejected request leaves the old one intact
    pid_display_config_t new_list[MAX_PID_LIST_SIZE];
    uint8_t new_count = 0;
    memset(new_list, 0, sizeof(new_list));

    for (int i = 0; i < array_size; i++) {
        const cJSON *pid_item = cJSON_GetArrayItem(displayed_pids_array, i);
        if (!pid_item || !cJSON_IsObject(pid_item)) {
            LOG_W(TAG, "⚠️ Skipping invalid PID item at index %d", i);
            continue;
        }

        const cJSON *id = cJSON_GetObjectItem(pid_item, "id");
        const cJSON *pid_number = cJSON_GetObjectItem(pid_item, "pidNumber");
        const cJSON *display_type = cJSON_GetObjectItem(pid_item, "displayType");

        if (!display_type || !cJSON_IsString(display_type)) {
            LOG_W(TAG, "⚠️ Missing displayType in PID item %d", i);
            continue;
        }

        // A PID is identified by its table index: several custom PIDs may share
        // one request code (values read from the same response block)
        size_t pid_index = SIZE_MAX;
        if (id) {
            uint32_t index;
            if (json_get_uint(id, UINT16_MAX, &index) && index < obd2_get_pid_count()) {
                pid_index = index;
            }
        } else if (pid_number && cJSON_IsString(pid_number)) {
            // Older pages send the request code - only usable while it is unique
            bool ambiguous = false;
            pid_index = find_pid_by_request_unique(pid_number->valuestring, &ambiguous);
            if (ambiguous) {
                config_unlock();
                if (err) snprintf(err, err_size, "PID %s is ambiguous - reload the page",
                                  pid_number->valuestring);
                return ESP_ERR_INVALID_ARG;
            }
        }
        if (pid_index == SIZE_MAX || !obd2_get_pid_info(pid_index)) {
            LOG_W(TAG, "⚠️ PID item %d does not name a known PID", i);
            continue;
        }

        pid_display_config_t *display_config = &new_list[new_count++];
        display_config->pid_table_index = (uint16_t)pid_index;
        display_config->display_type = config_pid_display_type_from_string(display_type->valuestring);
        display_config->update_interval_ms = 1000; // Default 1 second

        LOG_I(TAG, "✅ Added PID to display list: #%u (%s)",
                 (unsigned)pid_index, display_type->valuestring);
    }

    memcpy(g_config_manager.display_list, new_list, sizeof(new_list));
    g_config_manager.display_list_count = new_count;

    LOG_I(TAG, "📊 Display PIDs configuration updated: %d PIDs",
             g_config_manager.display_list_count);

    config_unlock();

    // Save to persistent storage
    return config_save_after_change(err, err_size);
}

/**
 * @brief Point a custom PID's info pointers at its own string buffers.
 *
 * Must run after every struct copy or move - a plain copy leaves the pointers
 * aimed at the source entry's buffers.
 */
static void custom_pid_bind(custom_pid_entry_t *entry) {
    entry->info.name = entry->name;
    entry->info.request_pid = entry->request_pid;
    entry->info.response_pid = entry->response_pid;
    entry->info.unit = entry->unit;
    entry->info.header = entry->header;
}

/**
 * @brief Derive the expected response code from a request code
 *
 * An OBD2 positive response echoes the request with the mode byte + 0x40:
 * "2180" -> "6180", "22E001" -> "62E001". Falls back to the request itself
 * when the mode byte is not valid hex.
 */
static void derive_response_pid(const char *request, char *out, size_t out_size) {
    unsigned int mode = 0;
    if (strlen(request) >= 2 &&
        isxdigit((unsigned char)request[0]) && isxdigit((unsigned char)request[1]) &&
        sscanf(request, "%2x", &mode) == 1 && mode < 0x40) {
        snprintf(out, out_size, "%02X%s", mode + 0x40, request + 2);
    } else {
        snprintf(out, out_size, "%s", request);
    }
}

/**
 * @brief Set a custom PID's response code from the request, or keep the explicit one
 */
static void custom_pid_set_response(custom_pid_entry_t *entry, const cJSON *response_pid) {
    if (response_pid && cJSON_IsString(response_pid) && strlen(response_pid->valuestring) > 0) {
        strncpy(entry->response_pid, response_pid->valuestring, sizeof(entry->response_pid) - 1);
        entry->response_pid[sizeof(entry->response_pid) - 1] = '\0';
    } else {
        derive_response_pid(entry->request_pid, entry->response_pid, sizeof(entry->response_pid));
    }
}

/**
 * @brief Re-bind every custom PID and push the list into the OBD2 module
 */
static void custom_pids_publish(void) {
    for (int i = 0; i < g_config_manager.custom_pids_count; i++) {
        custom_pid_bind(&g_config_manager.custom_pids[i]);
    }

    esp_err_t ret = obd2_set_custom_pids(g_config_manager.custom_pids,
                                         g_config_manager.custom_pids_count);
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to publish custom PIDs to OBD2: %s", esp_err_to_name(ret));
    }
}

// Response data is held as hex text in obd2.c's g_data_part[256], so a field
// must end within the first 127 bytes of the response payload
#define CUSTOM_PID_MAX_DATA_END 127

/**
 * @brief Read a JSON number that must be a whole value in [0, max]
 *
 * Uses valuedouble: cJSON saturates valueint at INT_MAX, which would corrupt
 * 32-bit masks such as 0x80000000.
 */
static bool json_get_uint(const cJSON *item, double max, uint32_t *out) {
    if (!item || !cJSON_IsNumber(item)) {
        return false;
    }
    double value = item->valuedouble;
    if (!(value >= 0.0 && value <= max)) {   // also rejects NaN
        return false;
    }
    uint32_t whole = (uint32_t)value;
    if ((double)whole != value) {
        return false;
    }
    *out = whole;
    return true;
}

/**
 * @brief Parse a bit mask given as a JSON number or a hex string ("0x08", "08", "")
 *
 * An empty string means no mask. At most 8 significant hex digits.
 */
static bool parse_bit_mask(const cJSON *item, uint32_t *out) {
    if (cJSON_IsNumber(item)) {
        return json_get_uint(item, 4294967295.0, out);
    }
    if (!cJSON_IsString(item) || !item->valuestring) {
        return false;
    }

    const char *s = item->valuestring;
    if (*s == '\0') {
        *out = 0;
        return true;
    }
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s += 2;
        if (*s == '\0') {
            return false;
        }
    }

    uint32_t value = 0;
    int significant_digits = 0;
    for (; *s; s++) {
        char c = *s;
        uint32_t nibble;
        if (c >= '0' && c <= '9')      nibble = (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') nibble = (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') nibble = (uint32_t)(c - 'A' + 10);
        else return false;

        if (value != 0 || nibble != 0) {
            if (++significant_digits > 8) {
                return false;
            }
        }
        value = (value << 4) | nibble;
    }
    *out = value;
    return true;
}

/**
 * @brief Width in bits of a contiguous mask, 0 for an empty mask or one with gaps
 *
 * Loops instead of __builtin_ctz - the host tests also build with MSVC.
 */
static uint8_t bit_mask_width(uint32_t mask, uint8_t *shift_out) {
    if (mask == 0) {
        return 0;
    }
    uint8_t shift = 0;
    while ((mask & 1u) == 0) {
        mask >>= 1;
        shift++;
    }
    // Contiguous run of ones: v & (v + 1) == 0 (0xFFFFFFFF + 1 wraps to 0)
    if ((mask & (mask + 1u)) != 0) {
        return 0;
    }
    uint8_t width = 0;
    while (mask) {
        mask >>= 1;
        width++;
    }
    if (shift_out) {
        *shift_out = shift;
    }
    return width;
}

/**
 * @brief Check how a custom PID extracts its value from the response
 *
 * Single rule set for the add/update API and for loading the config file:
 * data_bytes 1-4, start_byte + data_bytes <= 127, a non-zero mask must be one
 * contiguous run of bits inside data_bytes * 8 bits, and a signed masked field
 * needs at least 2 bits.
 *
 * @param info   Descriptor to check
 * @param repair false: stop at the first problem. true: replace every invalid
 *               setting with a safe default and keep going (config file load)
 * @param err    Optional buffer for a readable message about the (last) problem
 * @return true when the descriptor was valid as given
 */
static bool custom_pid_validate_layout(pid_info_t *info, bool repair, char *err, size_t err_size) {
    bool valid = true;

    if (info->data_bytes < 1 || info->data_bytes > 4) {
        if (err) snprintf(err, err_size, "Data bytes must be 1-4 (got %u)", (unsigned)info->data_bytes);
        if (!repair) return false;
        info->data_bytes = 2;
        valid = false;
    }

    if ((unsigned)info->start_byte + info->data_bytes > CUSTOM_PID_MAX_DATA_END) {
        if (err) snprintf(err, err_size, "Start byte %u + %u data bytes exceeds %d",
                          (unsigned)info->start_byte, (unsigned)info->data_bytes,
                          CUSTOM_PID_MAX_DATA_END);
        if (!repair) return false;
        info->start_byte = 0;
        valid = false;
    }

    if (info->bit_mask != 0) {
        uint8_t shift = 0;
        uint8_t width = bit_mask_width(info->bit_mask, &shift);
        if (width == 0) {
            if (err) snprintf(err, err_size, "Bit mask 0x%lX must be one contiguous run of bits",
                              (unsigned long)info->bit_mask);
            if (!repair) return false;
            info->bit_mask = 0;
            valid = false;
        } else if ((unsigned)shift + width > (unsigned)info->data_bytes * 8u) {
            if (err) snprintf(err, err_size, "Bit mask 0x%lX does not fit in %u data byte(s)",
                              (unsigned long)info->bit_mask, (unsigned)info->data_bytes);
            if (!repair) return false;
            info->bit_mask = 0;
            valid = false;
        } else if (info->is_signed && width < 2) {
            if (err) snprintf(err, err_size, "A signed field needs at least 2 bits (mask 0x%lX)",
                              (unsigned long)info->bit_mask);
            if (!repair) return false;
            info->is_signed = false;
            valid = false;
        }
    }

    return valid;
}

/**
 * @brief Upper-case a hex code in place, so codes compare like the built-in table
 */
static void str_to_upper(char *s) {
    for (; *s; s++) {
        *s = (char)toupper((unsigned char)*s);
    }
}

/**
 * @brief Check the custom PID revision a page sent ("rev")
 *
 * No "rev" means an older page - accepted without the check. Call under
 * config_lock(), together with the change it guards.
 */
static bool custom_pids_rev_matches(const cJSON *data, char *err, size_t err_size) {
    const cJSON *rev = data ? cJSON_GetObjectItem(data, "rev") : NULL;
    if (!rev || cJSON_IsNull(rev)) {
        return true;
    }
    uint32_t value;
    if (json_get_uint(rev, 4294967295.0, &value) && value == s_custom_pids_rev) {
        return true;
    }
    if (err) snprintf(err, err_size, "PID list changed - reload the page");
    return false;
}

/**
 * @brief Find a PID by request code, flagging codes several PIDs share
 *
 * For legacy requests that name a PID by its code: with sibling custom PIDs
 * the first match may not be the one the user meant.
 */
static size_t find_pid_by_request_unique(const char *request_pid, bool *ambiguous) {
    size_t found = SIZE_MAX;
    size_t count = obd2_get_pid_count();
    *ambiguous = false;
    for (size_t i = 0; i < count; i++) {
        const pid_info_t *pid = obd2_get_pid_info(i);
        if (pid && pid->request_pid && strcmp(pid->request_pid, request_pid) == 0) {
            if (found != SIZE_MAX) {
                *ambiguous = true;
                return SIZE_MAX;
            }
            found = i;
        }
    }
    return found;
}

uint32_t config_get_custom_pids_rev(void) {
    return s_custom_pids_rev;
}

/**
 * @brief Persist a change already applied in RAM
 *
 * On failure the change stays live until reboot; the message tells the user
 * not to simply retry (a repeated add would create a duplicate).
 */
static esp_err_t config_save_after_change(char *err, size_t err_size) {
    esp_err_t ret = config_save();
    if (ret != ESP_OK && err) {
        snprintf(err, err_size, "Saved in memory, but writing flash failed");
    }
    return ret;
}

/**
 * @brief Whether any built-in PID answers with this response code
 *
 * Case-insensitive, like the parser's response matching.
 */
static bool builtin_pid_has_response(const char *response_pid) {
    size_t builtin_count = obd2_get_builtin_pid_count();
    for (size_t i = 0; i < builtin_count; i++) {
        const pid_info_t *builtin = obd2_get_pid_info(i);
        if (builtin && builtin->response_pid &&
            strcasecmp(builtin->response_pid, response_pid) == 0) {
            return true;
        }
    }
    return false;
}

/**
 * @brief Build a complete custom PID from an add/update request
 *
 * Fills a caller-owned entry, so a rejected request leaves the stored PID
 * untouched. Missing optional fields take their defaults - an update replaces
 * the whole definition.
 */
static esp_err_t custom_pid_from_request(const cJSON *data, custom_pid_entry_t *entry,
                                         char *err, size_t err_size) {
    const cJSON *pid_code = cJSON_GetObjectItem(data, "pidCode");
    const cJSON *name = cJSON_GetObjectItem(data, "name");
    const cJSON *unit = cJSON_GetObjectItem(data, "unit");
    const cJSON *response_pid = cJSON_GetObjectItem(data, "responsePid");
    const cJSON *header = cJSON_GetObjectItem(data, "header");
    const cJSON *data_bytes = cJSON_GetObjectItem(data, "dataBytes");
    const cJSON *start_byte = cJSON_GetObjectItem(data, "startByte");
    const cJSON *is_signed = cJSON_GetObjectItem(data, "isSigned");
    const cJSON *bit_mask = cJSON_GetObjectItem(data, "bitMask");
    const cJSON *pre_offset = cJSON_GetObjectItem(data, "preOffset");
    const cJSON *scale = cJSON_GetObjectItem(data, "scale");
    const cJSON *post_offset = cJSON_GetObjectItem(data, "postOffset");
    const cJSON *min_value = cJSON_GetObjectItem(data, "minValue");
    const cJSON *max_value = cJSON_GetObjectItem(data, "maxValue");
    const cJSON *label_scale = cJSON_GetObjectItem(data, "labelScaleFactor");
    const cJSON *decimal_places = cJSON_GetObjectItem(data, "decimalPlaces");

    if (!cJSON_IsString(pid_code) || !pid_code->valuestring || pid_code->valuestring[0] == '\0' ||
        !cJSON_IsString(name) || !name->valuestring || name->valuestring[0] == '\0') {
        if (err) snprintf(err, err_size, "PID code and name are required");
        return ESP_ERR_INVALID_ARG;
    }

    memset(entry, 0, sizeof(*entry));
    custom_pid_bind(entry);
    pid_info_t *info = &entry->info;

    strncpy(entry->name, name->valuestring, sizeof(entry->name) - 1);
    strncpy(entry->request_pid, pid_code->valuestring, sizeof(entry->request_pid) - 1);
    str_to_upper(entry->request_pid);

    // Custom PIDs may share a request code with each other (several values from
    // one response block), but must not shadow a built-in PID
    size_t existing = obd2_find_pid_by_request(entry->request_pid);
    if (existing != SIZE_MAX && existing < obd2_get_builtin_pid_count()) {
        if (err) snprintf(err, err_size, "PID %s already exists in the built-in table",
                          entry->request_pid);
        return ESP_ERR_INVALID_ARG;
    }

    // Response PID: explicit value, or derived from the request (mode + 0x40)
    custom_pid_set_response(entry, response_pid);
    str_to_upper(entry->response_pid);

    // The parser hands a response to every entry whose code matches it, so a
    // custom PID answering like a built-in one would hijack that built-in's data
    if (builtin_pid_has_response(entry->response_pid)) {
        if (err) snprintf(err, err_size, "Response %s already belongs to a built-in PID",
                          entry->response_pid);
        return ESP_ERR_INVALID_ARG;
    }

    if (cJSON_IsString(unit) && unit->valuestring) {
        strncpy(entry->unit, unit->valuestring, sizeof(entry->unit) - 1);
    }
    if (cJSON_IsString(header) && header->valuestring && header->valuestring[0] != '\0') {
        if (!obd2_rx_filter_for_header(header->valuestring, NULL)) {
            if (err) snprintf(err, err_size, "Header must be an 11-bit CAN ID: 3 hex chars, 000-7F7 (e.g. 7E0, 7C6)");
            return ESP_ERR_INVALID_ARG;
        }
        strncpy(entry->header, header->valuestring, sizeof(entry->header) - 1);
        str_to_upper(entry->header);
    }

    // Value layout - present fields must be valid, missing ones take defaults
    uint32_t number;
    info->data_bytes = 2;
    if (data_bytes) {
        if (!json_get_uint(data_bytes, 4, &number) || number < 1) {
            if (err) snprintf(err, err_size, "Data bytes must be 1-4");
            return ESP_ERR_INVALID_ARG;
        }
        info->data_bytes = (uint8_t)number;
    }
    if (start_byte) {
        if (!json_get_uint(start_byte, CUSTOM_PID_MAX_DATA_END, &number)) {
            if (err) snprintf(err, err_size, "Start byte must be a whole number 0-%d",
                              CUSTOM_PID_MAX_DATA_END - 1);
            return ESP_ERR_INVALID_ARG;
        }
        info->start_byte = (uint8_t)number;
    }
    if (is_signed && !cJSON_IsNull(is_signed)) {
        if (!cJSON_IsBool(is_signed)) {
            if (err) snprintf(err, err_size, "isSigned must be true or false");
            return ESP_ERR_INVALID_ARG;
        }
        info->is_signed = cJSON_IsTrue(is_signed);
    }
    if (bit_mask && !cJSON_IsNull(bit_mask)) {
        if (!parse_bit_mask(bit_mask, &number)) {
            if (err) snprintf(err, err_size, "Bit mask must be a hex value up to 0xFFFFFFFF");
            return ESP_ERR_INVALID_ARG;
        }
        info->bit_mask = number;
    }
    if (!custom_pid_validate_layout(info, false, err, err_size)) {
        return ESP_ERR_INVALID_ARG;
    }

    info->pre_offset = cJSON_IsNumber(pre_offset) ? pre_offset->valuedouble : 0.0;
    info->scale = cJSON_IsNumber(scale) ? scale->valuedouble : 1.0;
    info->post_offset = cJSON_IsNumber(post_offset) ? post_offset->valuedouble : 0.0;
    info->min_value = cJSON_IsNumber(min_value) ? min_value->valuedouble : 0.0;
    info->max_value = cJSON_IsNumber(max_value) ? max_value->valuedouble : 100.0;
    info->label_scale_factor = cJSON_IsNumber(label_scale) ? label_scale->valuedouble : 1.0;
    info->decimal_places = cJSON_IsNumber(decimal_places) ? (uint8_t)decimal_places->valueint : 1;

    // Display settings are clamped rather than rejected, as before
    if (info->decimal_places > 3) {
        LOG_W(TAG, "⚠️ Invalid decimal_places %d, limiting to 3", info->decimal_places);
        info->decimal_places = 3;
    }
    if (info->scale <= 0) {
        LOG_W(TAG, "⚠️ Invalid scale %.3f, defaulting to 1.0", info->scale);
        info->scale = 1.0;
    }
    if (info->label_scale_factor <= 0) {
        LOG_W(TAG, "⚠️ Invalid label scale %.3f, defaulting to 1.0", info->label_scale_factor);
        info->label_scale_factor = 1.0;
    }

    info->is_supported = true;
    return ESP_OK;
}

/**
 * @brief Find the custom PID slot a request addresses
 *
 * The PID is named by "id" - its index in the PID table, as listed by
 * /api/all-pids. Older pages send the request code under legacy_key instead;
 * that resolves to the first custom PID with that code.
 *
 * @return Slot in g_config_manager.custom_pids, or -1 if not found
 */
static int custom_pid_resolve_slot(const cJSON *data, const char *legacy_key,
                                   char *err, size_t err_size) {
    size_t builtin_count = obd2_get_builtin_pid_count();
    const cJSON *id = cJSON_GetObjectItem(data, "id");

    if (id) {
        uint32_t index;
        if (json_get_uint(id, UINT16_MAX, &index) && index >= builtin_count &&
            index - builtin_count < g_config_manager.custom_pids_count) {
            return (int)(index - builtin_count);
        }
        if (err) snprintf(err, err_size, "No custom PID with this id");
        return -1;
    }

    const cJSON *legacy = cJSON_GetObjectItem(data, legacy_key);
    if (cJSON_IsString(legacy) && legacy->valuestring) {
        int found = -1;
        for (int i = 0; i < g_config_manager.custom_pids_count; i++) {
            if (strcmp(g_config_manager.custom_pids[i].request_pid, legacy->valuestring) == 0) {
                if (found >= 0) {
                    // Sibling PIDs share the code - cannot tell which one is meant
                    if (err) snprintf(err, err_size, "PID %s is ambiguous - reload the page",
                                      legacy->valuestring);
                    return -1;
                }
                found = i;
            }
        }
        if (found < 0 && err) {
            snprintf(err, err_size, "Custom PID %s not found", legacy->valuestring);
        }
        return found;
    }

    if (err) snprintf(err, err_size, "Missing custom PID id");
    return -1;
}

/**
 * @brief Add custom PID from JSON data
 */
esp_err_t config_add_custom_pid(const cJSON *custom_pid_data, char *err, size_t err_size) {
    if (err && err_size) {
        err[0] = '\0';
    }
    if (!custom_pid_data) {
        return ESP_ERR_INVALID_ARG;
    }
    if (g_config_manager.custom_pids_count >= MAX_CUSTOM_PIDS) {
        LOG_E(TAG, "❌ Maximum custom PIDs reached (%d)", MAX_CUSTOM_PIDS);
        if (err) snprintf(err, err_size, "Maximum of %d custom PIDs reached", MAX_CUSTOM_PIDS);
        return ESP_ERR_NO_MEM;
    }

    custom_pid_entry_t new_entry;
    esp_err_t ret = custom_pid_from_request(custom_pid_data, &new_entry, err, err_size);
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Custom PID rejected: %s", err ? err : "invalid request");
        return ret;
    }

    if (!config_lock()) {
        if (err) snprintf(err, err_size, "Configuration busy, try again");
        return ESP_ERR_TIMEOUT;
    }

    custom_pid_entry_t *entry = &g_config_manager.custom_pids[g_config_manager.custom_pids_count];
    *entry = new_entry;
    custom_pid_bind(entry);
    g_config_manager.custom_pids_count++;
    s_custom_pids_rev++;

    LOG_I(TAG, "✅ Added custom PID: %s (%s)", entry->info.request_pid, entry->info.name);
    LOG_I(TAG, "   📦 Layout: %u byte(s) at %u, mask 0x%lX, %s",
          (unsigned)entry->info.data_bytes, (unsigned)entry->info.start_byte,
          (unsigned long)entry->info.bit_mask, entry->info.is_signed ? "signed" : "unsigned");

    // Make the new PID queryable before persisting it
    custom_pids_publish();

    config_unlock();

    return config_save_after_change(err, err_size);
}

/**
 * @brief Delete a custom PID named by "id" (or legacy "pidId" request code)
 */
esp_err_t config_delete_custom_pid(const cJSON *delete_data, char *err, size_t err_size) {
    if (err && err_size) {
        err[0] = '\0';
    }
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    if (!delete_data) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!config_lock()) {
        LOG_E(TAG, "❌ Config lock timeout - custom PID not deleted");
        if (err) snprintf(err, err_size, "Configuration busy, try again");
        return ESP_ERR_TIMEOUT;
    }

    if (!custom_pids_rev_matches(delete_data, err, err_size)) {
        config_unlock();
        return ESP_ERR_INVALID_VERSION;
    }

    int found_index = custom_pid_resolve_slot(delete_data, "pidId", err, err_size);
    if (found_index < 0) {
        config_unlock();
        LOG_E(TAG, "❌ Custom PID to delete not found");
        return ESP_ERR_NOT_FOUND;
    }

    size_t deleted_table_index = obd2_get_builtin_pid_count() + (size_t)found_index;
    LOG_I(TAG, "🗑️ Deleting custom PID #%u: %s", (unsigned)deleted_table_index,
          g_config_manager.custom_pids[found_index].name);

    // Removing a custom PID shifts every later PID's table index down by one:
    // drop all display entries showing the deleted PID and renumber later ones
    uint8_t old_count = g_config_manager.display_list_count;
    uint8_t active = g_config_manager.active_pid_index;
    uint8_t kept = 0;
    for (uint8_t i = 0; i < old_count; i++) {
        pid_display_config_t item = g_config_manager.display_list[i];
        if (item.pid_table_index == deleted_table_index) {
            LOG_I(TAG, "Removing PID from display list at position %u", (unsigned)i);
            if (i < g_config_manager.active_pid_index && active > 0) {
                active--;   // Keep the active position on the same PID
            }
            continue;
        }
        if (item.pid_table_index > deleted_table_index) {
            item.pid_table_index--;
        }
        g_config_manager.display_list[kept++] = item;
    }
    for (uint8_t i = kept; i < old_count; i++) {
        memset(&g_config_manager.display_list[i], 0, sizeof(pid_display_config_t));
    }
    g_config_manager.display_list_count = kept;
    g_config_manager.active_pid_index = (active < kept) ? active : 0;

    // Remove from custom PIDs array
    for (int i = found_index; i < g_config_manager.custom_pids_count - 1; i++) {
        g_config_manager.custom_pids[i] = g_config_manager.custom_pids[i + 1];
    }
    g_config_manager.custom_pids_count--;

    // Clear the last slot
    memset(&g_config_manager.custom_pids[g_config_manager.custom_pids_count], 0,
           sizeof(custom_pid_entry_t));

    // Shifting moved the entries, so their pointers must be re-bound
    custom_pids_publish();
    s_custom_pids_rev++;

    config_unlock();

    LOG_I(TAG, "✅ Custom PID deleted successfully");
    LOG_I(TAG, "   Remaining custom PIDs: %d", g_config_manager.custom_pids_count);

    // Save to persistent storage
    return config_save_after_change(err, err_size);
}

/**
 * @brief Replace a custom PID named by "id" (or legacy "originalPidCode")
 *
 * The request carries the complete definition; omitted fields reset to defaults.
 */
esp_err_t config_update_custom_pid(const cJSON *update_data, char *err, size_t err_size) {
    if (err && err_size) {
        err[0] = '\0';
    }
    if (!update_data) {
        return ESP_ERR_INVALID_ARG;
    }

    custom_pid_entry_t new_entry;
    esp_err_t ret = custom_pid_from_request(update_data, &new_entry, err, err_size);
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Custom PID update rejected: %s", err ? err : "invalid request");
        return ret;
    }

    if (!config_lock()) {
        if (err) snprintf(err, err_size, "Configuration busy, try again");
        return ESP_ERR_TIMEOUT;
    }

    if (!custom_pids_rev_matches(update_data, err, err_size)) {
        config_unlock();
        return ESP_ERR_INVALID_VERSION;
    }

    int slot = custom_pid_resolve_slot(update_data, "originalPidCode", err, err_size);
    if (slot < 0) {
        config_unlock();
        LOG_E(TAG, "❌ Custom PID to update not found");
        return ESP_ERR_NOT_FOUND;
    }

    custom_pid_entry_t *entry = &g_config_manager.custom_pids[slot];
    *entry = new_entry;
    custom_pid_bind(entry);

    LOG_I(TAG, "✅ Updated custom PID: %s (%s)", entry->info.request_pid, entry->info.name);

    custom_pids_publish();
    s_custom_pids_rev++;

    config_unlock();

    // Save configuration
    return config_save_after_change(err, err_size);
}

uint8_t config_get_active_pid_index(void) {
    if (!g_config_manager.initialized) {
        LOG_W(TAG, "⚠️ Configuration not initialized - returning index 0");
        return 0;
    }
    
    // Ensure index is within bounds
    if (g_config_manager.active_pid_index >= g_config_manager.display_list_count) {
        LOG_W(TAG, "⚠️ Active PID index %d out of range (count: %d), resetting to 0",
                 g_config_manager.active_pid_index, g_config_manager.display_list_count);
        g_config_manager.active_pid_index = 0;
    }
    
    return g_config_manager.active_pid_index;
}

esp_err_t config_set_active_pid_index(uint8_t index) {
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (g_config_manager.display_list_count == 0) {
        LOG_W(TAG, "⚠️ No PIDs in display list, cannot set active index");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (index >= g_config_manager.display_list_count) {
        LOG_E(TAG, "❌ Index %d out of range (count: %d)", index, g_config_manager.display_list_count);
        return ESP_ERR_INVALID_ARG;
    }
    
    LOG_I(TAG, "🔄 Setting active PID index: %d -> %d", g_config_manager.active_pid_index, index);
    g_config_manager.active_pid_index = index;
    
    // Save to persistent storage
    return config_save();
}

esp_err_t config_cycle_active_pid(bool forward) {
    if (!g_config_manager.initialized) {
        LOG_E(TAG, "❌ Configuration not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    
    if (!config_lock()) {
        LOG_E(TAG, "❌ Config lock timeout - PID not cycled");
        return ESP_ERR_TIMEOUT;
    }

    if (g_config_manager.display_list_count == 0) {
        LOG_W(TAG, "⚠️ No PIDs in display list, cannot cycle");
        config_unlock();
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t old_index = g_config_manager.active_pid_index;

    if (forward) {
        // Cycle forward (next PID)
        g_config_manager.active_pid_index = (g_config_manager.active_pid_index + 1) % g_config_manager.display_list_count;
    } else {
        // Cycle backward (previous PID)
        if (g_config_manager.active_pid_index == 0) {
            g_config_manager.active_pid_index = g_config_manager.display_list_count - 1;
        } else {
            g_config_manager.active_pid_index--;
        }
    }
    
    LOG_I(TAG, "🔄 PID cycle: %d -> %d (%s)", old_index, g_config_manager.active_pid_index,
             forward ? "forward" : "backward");

    // Get PID info for logging
    const pid_display_config_t *display_config = &g_config_manager.display_list[g_config_manager.active_pid_index];
    pid_info_t *pid_info = obd2_get_pid_info(display_config->pid_table_index);
    if (pid_info) {
        LOG_I(TAG, "📊 Now showing: %s (%s)", pid_info->name, pid_info->request_pid);
    }

    config_unlock();

    // Save to persistent storage
    return config_save();
}

pid_display_type_t config_get_active_display_type(void) {
    if (!g_config_manager.initialized) {
        ESP_LOGW(TAG, "⚠️ Config not initialized, defaulting to NUMERIC display");
        return PID_DISPLAY_NUMERIC;
    }

    if (g_config_manager.display_list_count == 0) {
        ESP_LOGI(TAG, "ℹ️ No PIDs configured, defaulting to NUMERIC display");
        return PID_DISPLAY_NUMERIC;
    }

    uint8_t active_index = g_config_manager.active_pid_index;
    if (active_index >= g_config_manager.display_list_count) {
        ESP_LOGW(TAG, "⚠️ Active PID index %d out of bounds (count: %d), defaulting to NUMERIC",
                 active_index, g_config_manager.display_list_count);
        return PID_DISPLAY_NUMERIC;
    }

    pid_display_type_t type = g_config_manager.display_list[active_index].display_type;
    ESP_LOGI(TAG, "📺 Active PID display type: %s",
             type == PID_DISPLAY_GAUGE ? "GAUGE" :
             type == PID_DISPLAY_NUMERIC ? "NUMERIC" : "BAR");
    return type;
}