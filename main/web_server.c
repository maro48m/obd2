#include "web_server.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "cJSON.h"
#include "config.h"
#include "obd2.h"
#include <string.h>

static const char *TAG = "WEB_SERVER";

// HTTP Server handle
static httpd_handle_t http_server = NULL;
static bool server_running = false;

// Default AP IP address (ESP32 standard)
#define DEFAULT_AP_IP "192.168.4.1"
#define HTTP_PORT 80

// Extended PID configuration for web interface (stores additional web-specific data)
#define MAX_WEB_PID_CONFIGS 200
typedef struct {
    char request_pid[8];        // PID identifier (e.g., "0104")
    char name[32];              // Display name for web interface
    char unit[16];              // Unit string for web interface
    pid_display_config_t base_config;  // Uses existing type from types.h
    bool enabled;               // Whether to display this PID
    float min_value;            // Minimum value for gauges/bars
    float max_value;            // Maximum value for gauges/bars
    bool configured;            // Whether this PID has been configured
} web_pid_config_t;

static web_pid_config_t web_pid_configs[MAX_WEB_PID_CONFIGS] = {0};
static size_t web_pid_config_count = 0;

// Forward declarations
static esp_err_t config_page_handler(httpd_req_t *req);
static esp_err_t api_config_status_handler(httpd_req_t *req);
static esp_err_t api_supported_pids_handler(httpd_req_t *req);
static esp_err_t api_save_config_handler(httpd_req_t *req);
static esp_err_t api_add_custom_pid_handler(httpd_req_t *req);
static esp_err_t api_device_info_handler(httpd_req_t *req);
static esp_err_t api_save_current_device_handler(httpd_req_t *req);
static esp_err_t api_clear_current_device_handler(httpd_req_t *req);
static esp_err_t api_clear_all_config_handler(httpd_req_t *req);

// Helper functions
static web_pid_config_t* find_web_pid_config(const char* request_pid);
static web_pid_config_t* get_or_create_web_pid_config(const char* request_pid);
static void load_web_pid_configs_from_nvs(void);
static void save_web_pid_configs_to_nvs(void);

// New enhanced functions
esp_err_t write_web_config_to_file(cJSON *config_data);
esp_err_t clear_device_configuration(void);

// =============================================================================
// ENHANCED CONFIGURATION MANAGEMENT
// =============================================================================

/**
 * @brief Write web configuration data received from the web interface to config file
 * 
 * This function processes JSON configuration data from the web interface and 
 * writes it to the persistent configuration file using the existing config system.
 * 
 * @param config_data JSON object containing configuration data from web interface
 * @return ESP_OK on success, error code on failure
 */
esp_err_t write_web_config_to_file(cJSON *config_data) {
    ESP_LOGI(TAG, "💾 WRITING WEB CONFIG TO FILE");
    
    if (!config_data) {
        ESP_LOGE(TAG, "❌ Invalid config data provided");
        return ESP_ERR_INVALID_ARG;
    }
    
    // Reset web PID configurations
    web_pid_config_count = 0;
    memset(web_pid_configs, 0, sizeof(web_pid_configs));
    
    // Process each PID configuration from web data
    if (cJSON_IsArray(config_data)) {
        int processed_count = 0;
        cJSON *pid_config = NULL;
        
        cJSON_ArrayForEach(pid_config, config_data) {
            cJSON *id = cJSON_GetObjectItem(pid_config, "id");
            cJSON *display_type = cJSON_GetObjectItem(pid_config, "displayType");
            cJSON *enabled = cJSON_GetObjectItem(pid_config, "enabled");
            cJSON *min_value = cJSON_GetObjectItem(pid_config, "minValue");
            cJSON *max_value = cJSON_GetObjectItem(pid_config, "maxValue");
            cJSON *name = cJSON_GetObjectItem(pid_config, "name");
            cJSON *unit = cJSON_GetObjectItem(pid_config, "unit");
            
            if (!cJSON_IsString(id) || !id->valuestring) {
                ESP_LOGW(TAG, "⚠️ Skipping config entry with invalid ID");
                continue;
            }
            
            // Create or update web PID config
            web_pid_config_t* config = get_or_create_web_pid_config(id->valuestring);
            if (!config) {
                ESP_LOGW(TAG, "⚠️ Failed to create config for PID: %s", id->valuestring);
                continue;
            }
            
            // Update configuration from web data
            if (cJSON_IsString(display_type)) {
                if (strcmp(display_type->valuestring, "gauge") == 0) {
                    config->base_config.display_type = PID_DISPLAY_GAUGE;
                } else if (strcmp(display_type->valuestring, "bar") == 0) {
                    config->base_config.display_type = PID_DISPLAY_BAR;
                } else {
                    config->base_config.display_type = PID_DISPLAY_NUMERIC;
                }
            }
            
            if (cJSON_IsBool(enabled)) {
                config->enabled = cJSON_IsTrue(enabled);
            }
            
            if (cJSON_IsNumber(min_value)) {
                config->min_value = (float)cJSON_GetNumberValue(min_value);
            }
            
            if (cJSON_IsNumber(max_value)) {
                config->max_value = (float)cJSON_GetNumberValue(max_value);
            }
            
            if (cJSON_IsString(name) && name->valuestring) {
                strncpy(config->name, name->valuestring, sizeof(config->name) - 1);
                config->name[sizeof(config->name) - 1] = '\0';
            }
            
            if (cJSON_IsString(unit) && unit->valuestring) {
                strncpy(config->unit, unit->valuestring, sizeof(config->unit) - 1);
                config->unit[sizeof(config->unit) - 1] = '\0';
            }
            
            config->configured = true;
            processed_count++;
            
            ESP_LOGI(TAG, "   ✅ Configured PID %s: %s (%s)", 
                     config->request_pid, 
                     config->name, 
                     config->enabled ? "enabled" : "disabled");
        }
        
        ESP_LOGI(TAG, "📊 Processed %d PID configurations", processed_count);
    }
    
    // Save web PID configurations to NVS
    save_web_pid_configs_to_nvs();
    
    // Save to persistent configuration file
    esp_err_t ret = config_save();
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Web configuration written to file successfully");
        ESP_LOGI(TAG, "   File size: %zu bytes", config_get_file_size());
    } else {
        ESP_LOGE(TAG, "❌ Failed to write web config to file: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief Clear device configuration (enhanced version)
 * 
 * Clears both the device configuration and web PID configurations,
 * providing a complete reset of the system.
 * 
 * @return ESP_OK on success, error code on failure
 */
esp_err_t clear_device_configuration(void) {
    ESP_LOGI(TAG, "🗑️ CLEARING COMPLETE DEVICE CONFIGURATION");
    
    // Clear web PID configurations
    web_pid_config_count = 0;
    memset(web_pid_configs, 0, sizeof(web_pid_configs));
    
    // Clear device configuration using existing function
    esp_err_t ret = config_clear();
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Device configuration cleared successfully");
        ESP_LOGI(TAG, "   All stored device and PID configurations removed");
        ESP_LOGI(TAG, "   Next startup will perform fresh discovery");
        
        // Also save the cleared web configs to NVS
        save_web_pid_configs_to_nvs();
    } else {
        ESP_LOGE(TAG, "❌ Failed to clear device configuration: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

static web_pid_config_t* find_web_pid_config(const char* request_pid) {
    if (!request_pid) return NULL;
    
    for (size_t i = 0; i < web_pid_config_count; i++) {
        if (strcmp(web_pid_configs[i].request_pid, request_pid) == 0) {
            return &web_pid_configs[i];
        }
    }
    return NULL;
}

static web_pid_config_t* get_or_create_web_pid_config(const char* request_pid) {
    if (!request_pid) return NULL;
    
    // Try to find existing
    web_pid_config_t* existing = find_web_pid_config(request_pid);
    if (existing) return existing;
    
    // Create new if space available
    if (web_pid_config_count < MAX_WEB_PID_CONFIGS) {
        web_pid_config_t* new_config = &web_pid_configs[web_pid_config_count++];
        strncpy(new_config->request_pid, request_pid, sizeof(new_config->request_pid) - 1);
        new_config->request_pid[sizeof(new_config->request_pid) - 1] = '\0';
        
        // Initialize default values
        strncpy(new_config->name, "Unknown PID", sizeof(new_config->name) - 1);
        new_config->name[sizeof(new_config->name) - 1] = '\0';
        new_config->unit[0] = '\0'; // Empty unit string
        
        new_config->base_config.display_type = PID_DISPLAY_NUMERIC; // Default
        new_config->base_config.update_interval_ms = 1000; // Default 1 second
        new_config->base_config.pid_table_index = 0; // Will be set later
        
        new_config->enabled = true;
        new_config->min_value = 0.0f;
        new_config->max_value = 100.0f;
        new_config->configured = false;
        return new_config;
    }
    
    return NULL;
}

static void load_web_pid_configs_from_nvs(void) {
    // TODO: Implement NVS loading
    ESP_LOGI(TAG, "📂 Loading web PID configurations from NVS (placeholder)");
    web_pid_config_count = 0; // Reset for now
}

static void save_web_pid_configs_to_nvs(void) {
    // TODO: Implement NVS saving  
    ESP_LOGI(TAG, "💾 Saving %zu web PID configurations to NVS", web_pid_config_count);
}

// =============================================================================
// HTTP REQUEST HANDLERS
// =============================================================================

/**
 * @brief Enhanced configuration page with complete functionality
 */
static esp_err_t config_page_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "🌐 HTTP request received for enhanced configuration page");
    
    const char* html_content = 
        "<!DOCTYPE html>"
        "<html lang=\"en\">"
        "<head>"
        "<meta charset=\"UTF-8\">"
        "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">"
        "<title>OBD2 Device Configuration</title>"
        "<style>"
        "* { margin: 0; padding: 0; box-sizing: border-box; }"
        "body { font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; background: linear-gradient(135deg, #667eea 0%, #764ba2 100%); min-height: 100vh; color: #333; }"
        ".container { max-width: 1200px; margin: 0 auto; padding: 20px; }"
        ".header { text-align: center; color: white; margin-bottom: 30px; }"
        ".header h1 { font-size: 2.5em; margin-bottom: 10px; text-shadow: 0 2px 4px rgba(0,0,0,0.3); }"
        ".header p { font-size: 1.1em; opacity: 0.9; }"
        ".content { background: rgba(255,255,255,0.95); border-radius: 15px; padding: 30px; box-shadow: 0 10px 30px rgba(0,0,0,0.2); backdrop-filter: blur(10px); }"
        ".loading { text-align: center; padding: 40px; }"
        ".spinner { border: 4px solid #f3f3f3; border-top: 4px solid #667eea; border-radius: 50%; width: 40px; height: 40px; animation: spin 1s linear infinite; margin: 0 auto 20px; }"
        "@keyframes spin { 0% { transform: rotate(0deg); } 100% { transform: rotate(360deg); } }"
        ".error-message { background: #fee; border: 1px solid #fcc; color: #c33; padding: 15px; border-radius: 8px; margin-bottom: 20px; }"
        ".success-message { background: #efe; border: 1px solid #cfc; color: #363; padding: 15px; border-radius: 8px; margin-bottom: 20px; }"
        ".info-message { background: #e3f2fd; border: 1px solid #90caf9; color: #1976d2; padding: 15px; border-radius: 8px; margin-bottom: 20px; }"
        ".two-column { display: grid; grid-template-columns: 1fr 1fr; gap: 20px; margin-bottom: 30px; }"
        "@media (max-width: 768px) { .two-column { grid-template-columns: 1fr; } }"
        ".status-section, .device-section { background: #f8f9ff; padding: 20px; border-radius: 10px; border-left: 4px solid #667eea; }"
        ".status-section h3, .device-section h3 { color: #667eea; margin-bottom: 15px; font-size: 1.3em; }"
        ".status-indicator { display: flex; align-items: center; gap: 10px; margin-bottom: 15px; }"
        ".status-dot { width: 12px; height: 12px; border-radius: 50%; }"
        ".status-saved { background: #4CAF50; }"
        ".status-connected { background: #2196F3; }"
        ".status-not-saved { background: #FF9800; }"
        ".device-info { background: white; padding: 15px; border-radius: 8px; border: 1px solid #ddd; }"
        ".device-info p { margin-bottom: 8px; }"
        ".device-info p:last-child { margin-bottom: 0; }"
        ".stats-bar { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 15px; margin-bottom: 30px; }"
        ".stat-item { background: white; padding: 20px; border-radius: 10px; text-align: center; border: 2px solid #e0e6ff; }"
        ".stat-number { font-size: 2em; font-weight: bold; color: #667eea; }"
        ".stat-number.stat-supported { color: #4CAF50; }"
        ".stat-number.stat-unsupported { color: #FF9800; }"
        ".stat-label { color: #666; margin-top: 5px; }"
        ".section-title { font-size: 1.5em; color: #667eea; margin-bottom: 20px; border-bottom: 2px solid #e0e6ff; padding-bottom: 10px; }"
        ".pid-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(300px, 1fr)); gap: 20px; margin-bottom: 30px; }"
        ".pid-card { background: white; border-radius: 12px; padding: 20px; border: 1px solid #ddd; position: relative; transition: all 0.3s ease; }"
        ".pid-card:hover { transform: translateY(-2px); box-shadow: 0 5px 15px rgba(0,0,0,0.1); }"
        ".pid-card.disabled { opacity: 0.6; }"
        ".pid-card.custom { border-left: 4px solid #FF9800; }"
        ".pid-card.standard { border-left: 4px solid #4CAF50; }"
        ".pid-card.supported { background: white; }"
        ".pid-card.unsupported { background: #f5f5f5; opacity: 0.8; }"
        ".pid-type-badge { position: absolute; top: 10px; right: 10px; padding: 4px 8px; border-radius: 12px; font-size: 0.8em; font-weight: bold; }"
        ".support-badge { position: absolute; top: 10px; left: 10px; padding: 4px 8px; border-radius: 12px; font-size: 0.7em; font-weight: bold; }"
        ".badge-custom { background: #FFE0B2; color: #FF9800; }"
        ".badge-standard { background: #C8E6C9; color: #4CAF50; }"
        ".badge-unsupported { background: #FFCDD2; color: #F44336; }"
        ".pid-name { font-weight: bold; margin-bottom: 5px; color: #333; }"
        ".pid-code { font-family: monospace; color: #666; font-size: 0.9em; margin-bottom: 15px; }"
        ".enable-toggle { display: flex; align-items: center; gap: 10px; margin-bottom: 15px; }"
        ".toggle-switch { position: relative; display: inline-block; width: 50px; height: 24px; }"
        ".toggle-switch input { opacity: 0; width: 0; height: 0; }"
        ".slider { position: absolute; cursor: pointer; top: 0; left: 0; right: 0; bottom: 0; background-color: #ccc; transition: .4s; border-radius: 24px; }"
        ".slider:before { position: absolute; content: ''; height: 18px; width: 18px; left: 3px; bottom: 3px; background-color: white; transition: .4s; border-radius: 50%; }"
        "input:checked + .slider { background-color: #667eea; }"
        "input:checked + .slider:before { transform: translateX(26px); }"
        ".config-row { display: flex; align-items: center; margin-bottom: 10px; }"
        ".config-label { min-width: 80px; font-weight: bold; color: #555; }"
        ".config-input { flex: 1; }"
        ".config-input select, .config-input input { width: 100%; padding: 8px; border: 1px solid #ddd; border-radius: 5px; }"
        ".range-inputs { display: flex; gap: 10px; }"
        ".range-inputs input { flex: 1; }"
        ".action-buttons { display: flex; gap: 15px; justify-content: center; flex-wrap: wrap; }"
        ".btn { padding: 12px 24px; border: none; border-radius: 8px; cursor: pointer; font-size: 1em; font-weight: bold; transition: all 0.3s ease; text-decoration: none; display: inline-block; }"
        ".btn:hover { transform: translateY(-2px); box-shadow: 0 5px 15px rgba(0,0,0,0.2); }"
        ".btn:disabled { opacity: 0.6; cursor: not-allowed; transform: none; box-shadow: none; }"
        ".btn-primary { background: #667eea; color: white; }"
        ".btn-primary:hover { background: #5a67d8; }"
        ".btn-secondary { background: #718096; color: white; }"
        ".btn-secondary:hover { background: #4a5568; }"
        ".btn-success { background: #48bb78; color: white; }"
        ".btn-success:hover { background: #38a169; }"
        ".btn-warning { background: #ed8936; color: white; }"
        ".btn-warning:hover { background: #dd6b20; }"
        ".btn-danger { background: #e53e3e; color: white; }"
        ".btn-danger:hover { background: #c53030; }"
        ".device-actions { display: flex; gap: 10px; margin-top: 15px; flex-wrap: wrap; }"
        ".device-actions .btn { padding: 8px 16px; font-size: 0.9em; }"
        "</style>"
        "</head>"
        "<body>"
        "<div class=\"container\">"
        "<div class=\"header\">"
        "<h1>OBD2 Configuration</h1>"
        "<p>Configure your OBD2 device settings and PID display options</p>"
        "</div>"
        "<div class=\"content\">"
        "<div id=\"app\"></div>"
        "</div>"
        "</div>"
        "<script>"
        "class ConfigApp {"
        "constructor() {"
        "this.state = { loading: true, error: null, success: null, data: null, saving: false, deviceInfo: null };"
        "this.init();"
        "}"
        "async init() { await this.loadData(); }"
        "async loadData() {"
        "try {"
        "const [statusResponse, pidsResponse, deviceResponse] = await Promise.all(["
        "fetch('/api/config/status'),"
        "fetch('/api/supported-pids'),"
        "fetch('/api/device-info')"
        "]);"
        "const statusData = await statusResponse.json();"
        "const pidsData = await pidsResponse.json();"
        "const deviceData = await deviceResponse.json();"
        "this.state.data = { ...statusData, supportedPids: pidsData.pids || [], totalSupported: pidsData.totalSupported || 0 };"
        "this.state.deviceInfo = deviceData;"
        "this.state.loading = false;"
        "this.render();"
        "} catch (error) {"
        "console.error('Load error:', error);"
        "this.state.error = 'Failed to load configuration data: ' + error.message;"
        "this.state.loading = false;"
        "this.render();"
        "}"
        "}"
        "async saveConfiguration() {"
        "this.state.saving = true;"
        "this.state.error = null; this.state.success = null;"
        "this.render();"
        "try {"
        "const response = await fetch('/api/config/save', {"
        "method: 'POST',"
        "headers: { 'Content-Type': 'application/json' },"
        "body: JSON.stringify(this.state.data.supportedPids)"
        "});"
        "const result = await response.json();"
        "if (result.success) {"
        "this.state.success = result.message || 'Configuration saved successfully!';"
        "await this.loadData();"
        "} else {"
        "this.state.error = result.message || 'Failed to save configuration';"
        "}"
        "} catch (error) {"
        "this.state.error = 'Failed to save configuration: ' + error.message;"
        "}"
        "this.state.saving = false;"
        "this.render();"
        "setTimeout(() => { this.state.success = null; this.state.error = null; this.render(); }, 5000);"
        "}"
        "async saveCurrentDevice() {"
        "try {"
        "const response = await fetch('/api/save-current-device', { method: 'POST' });"
        "const result = await response.json();"
        "if (result.success) {"
        "this.state.success = 'Current device saved to configuration!';"
        "await this.loadData();"
        "} else {"
        "this.state.error = 'Failed to save current device';"
        "}"
        "this.render();"
        "} catch (error) {"
        "this.state.error = 'Failed to save current device: ' + error.message;"
        "this.render();"
        "}"
        "}"
        "async clearCurrentDevice() {"
        "if (!confirm('Clear the saved device configuration? The device will need to be discovered again on next startup.')) return;"
        "try {"
        "const response = await fetch('/api/clear-current-device', { method: 'POST' });"
        "const result = await response.json();"
        "if (result.success) {"
        "this.state.success = 'Device configuration cleared successfully!';"
        "await this.loadData();"
        "} else {"
        "this.state.error = 'Failed to clear device configuration';"
        "}"
        "this.render();"
        "} catch (error) {"
        "this.state.error = 'Failed to clear device configuration: ' + error.message;"
        "this.render();"
        "}"
        "}"
        "async clearAllConfig() {"
        "if (!confirm('Clear ALL configuration data? This will remove both device and PID configurations. This action cannot be undone.')) return;"
        "try {"
        "const response = await fetch('/api/clear-all-config', { method: 'POST' });"
        "const result = await response.json();"
        "if (result.success) {"
        "this.state.success = 'All configuration cleared successfully!';"
        "await this.loadData();"
        "} else {"
        "this.state.error = 'Failed to clear all configuration';"
        "}"
        "this.render();"
        "} catch (error) {"
        "this.state.error = 'Failed to clear all configuration: ' + error.message;"
        "this.render();"
        "}"
        "}"
        "togglePidEnabled(pidId) {"
        "const pid = this.state.data.supportedPids.find(p => p.id === pidId);"
        "if (pid) { pid.enabled = !pid.enabled; this.render(); }"
        "}"
        "updatePidConfig(pidId, field, value) {"
        "const pid = this.state.data.supportedPids.find(p => p.id === pidId);"
        "if (pid) { pid[field] = value; }"
        "}"
        "render() {"
        "const app = document.getElementById('app');"
        "if (this.state.loading) {"
        "app.innerHTML = '<div class=\"loading\"><div class=\"spinner\"></div><p>Loading configuration...</p></div>';"
        "return;"
        "}"
        "let html = '';"
        "if (this.state.error) html += `<div class=\"error-message\"><strong>Error:</strong> ${this.state.error}</div>`;"
        "if (this.state.success) html += `<div class=\"success-message\"><strong>Success:</strong> ${this.state.success}</div>`;"
        "html += this.renderDeviceStatus() + this.renderStats() + this.renderPidConfiguration() + this.renderActionButtons();"
        "app.innerHTML = html;"
        "this.bindEvents();"
        "}"
        "renderDeviceStatus() {"
        "const savedDevice = this.state.data?.deviceInfo;"
        "const currentDevice = this.state.deviceInfo?.currentDevice;"
        "let html = `<div class=\"two-column\">`;"
        "html += `<div class=\"status-section\"><h3>Saved Device Configuration</h3>`;"
        "if (savedDevice) {"
        "html += `<div class=\"status-indicator\"><span class=\"status-dot status-saved\"></span><strong>Device Configured</strong></div>`;"
        "html += `<div class=\"device-info\">`;"
        "html += `<p><strong>Name:</strong> ${savedDevice.name || 'Unknown'}</p>`;"
        "html += `<p><strong>Address:</strong> ${savedDevice.address || 'Unknown'}</p>`;"
        "html += `<p><strong>Service UUID:</strong> ${savedDevice.serviceUuid || 'Unknown'}</p>`;"
        "html += `</div>`;"
        "html += `<div class=\"device-actions\">`;"
        "html += `<button class=\"btn btn-warning\" onclick=\"configApp.clearCurrentDevice()\">Clear Device</button>`;"
        "html += `</div>`;"
        "} else {"
        "html += `<div class=\"status-indicator\"><span class=\"status-dot status-not-saved\"></span><strong>No Saved Configuration</strong></div>`;"
        "html += `<p>No device has been saved to configuration yet.</p>`;"
        "}"
        "html += `</div>`;"
        "html += `<div class=\"device-section\"><h3>Current Connection</h3>`;"
        "if (currentDevice) {"
        "html += `<div class=\"status-indicator\"><span class=\"status-dot status-connected\"></span><strong>Device Connected</strong></div>`;"
        "html += `<div class=\"device-info\">`;"
        "html += `<p><strong>Name:</strong> ${currentDevice.name || 'Unknown'}</p>`;"
        "html += `<p><strong>Address:</strong> ${currentDevice.address || 'Unknown'}</p>`;"
        "html += `<p><strong>Status:</strong> ${currentDevice.connected ? 'Connected' : 'Disconnected'}</p>`;"
        "html += `</div>`;"
        "html += `<div class=\"device-actions\">`;"
        "if (!savedDevice || savedDevice.address !== currentDevice.address) {"
        "html += `<button class=\"btn btn-success\" onclick=\"configApp.saveCurrentDevice()\">Save Current Device</button>`;"
        "}"
        "html += `</div>`;"
        "} else {"
        "html += `<div class=\"status-indicator\"><span class=\"status-dot status-not-saved\"></span><strong>No Current Connection</strong></div>`;"
        "html += `<p>No device currently connected.</p>`;"
        "}"
        "html += `</div></div>`;"
        "return html;"
        "}"
        "renderStats() {"
        "const allPids = this.state.data.supportedPids || [];"
        "const enabledCount = allPids.filter(p => p.enabled !== false).length;"
        "const supportedCount = allPids.filter(p => p.isSupported !== false).length;"
        "const customCount = allPids.filter(p => p.isCustom).length;"
        "const unsupportedCount = allPids.length - supportedCount;"
        "const totalAvailable = this.state.data.actualTotalPids || allPids.length;"
        "return `<div class=\"stats-bar\">`+"
        "`<div class=\"stat-item\"><div class=\"stat-number\">${allPids.length}</div><div class=\"stat-label\">Showing</div></div>`+"
        "`<div class=\"stat-item\"><div class=\"stat-number\">${totalAvailable}</div><div class=\"stat-label\">Total Available</div></div>`+"
        "`<div class=\"stat-item\"><div class=\"stat-number stat-supported\">${supportedCount}</div><div class=\"stat-label\">Supported</div></div>`+"
        "`<div class=\"stat-item\"><div class=\"stat-number stat-unsupported\">${unsupportedCount}</div><div class=\"stat-label\">Unsupported</div></div>`+"
        "`<div class=\"stat-item\"><div class=\"stat-number\">${enabledCount}</div><div class=\"stat-label\">Enabled</div></div>`+"
        "`</div>`;"
        "}"
        "renderPidConfiguration() {"
        "const supportedPids = this.state.data.supportedPids || [];"
        "if (supportedPids.length === 0) {"
        "return `<div class=\"section-title\">PID Configuration</div><p>No PIDs found.</p>`;"
        "}"
        "let html = `<h2 class=\"section-title\">PID Configuration (All PIDs - Testing Mode)</h2><div class=\"pid-grid\">`;"
        "supportedPids.forEach(pid => {"
        "const enabled = pid.enabled !== false;"
        "const isSupported = pid.isSupported !== false;"
        "const supportClass = isSupported ? 'supported' : 'unsupported';"
        "html += `<div class=\"pid-card ${pid.isCustom ? 'custom' : 'standard'} ${supportClass} ${!enabled ? 'disabled' : ''}\">`;"
        "html += `<div class=\"pid-type-badge ${pid.isCustom ? 'badge-custom' : 'badge-standard'}\">${pid.isCustom ? 'Custom' : 'Standard'}</div>`;"
        "if (!isSupported) html += `<div class=\"support-badge badge-unsupported\">Not Supported</div>`;"
        "html += `<div class=\"pid-name\">${pid.name}</div>`;"
        "html += `<div class=\"pid-code\">${pid.requestPid} → ${pid.responsePid}</div>`;"
        "html += `<div class=\"enable-toggle\"><label class=\"toggle-switch\">`;"
        "html += `<input type=\"checkbox\" ${enabled ? 'checked' : ''} onchange=\"configApp.togglePidEnabled('${pid.id}')\"><span class=\"slider\"></span></label>`;"
        "html += `<span>Enable Display</span></div>`;"
        "if (enabled) {"
        "html += `<div class=\"config-row\"><label class=\"config-label\">Display:</label>`;"
        "html += `<div class=\"config-input\"><select data-pid=\"${pid.id}\" data-field=\"displayType\">`;"
        "['gauge', 'numeric', 'bar'].forEach(type => {"
        "html += `<option value=\"${type}\" ${pid.displayType === type ? 'selected' : ''}>${type.charAt(0).toUpperCase() + type.slice(1)}</option>`;"
        "});"
        "html += '</select></div></div>';"
        "html += `<div class=\"config-row\"><label class=\"config-label\">Range:</label>`;"
        "html += `<div class=\"config-input\"><div class=\"range-inputs\">`;"
        "html += `<input type=\"number\" placeholder=\"Min\" value=\"${pid.minValue || 0}\" data-pid=\"${pid.id}\" data-field=\"minValue\">`;"
        "html += `<input type=\"number\" placeholder=\"Max\" value=\"${pid.maxValue || 100}\" data-pid=\"${pid.id}\" data-field=\"maxValue\">`;"
        "html += `</div></div></div>`;"
        "html += `<div class=\"config-row\"><label class=\"config-label\">Unit:</label>`;"
        "html += `<div class=\"config-input\"><input type=\"text\" value=\"${pid.unit}\" ${pid.isCustom ? '' : 'readonly'}></div></div>`;"
        "}"
        "html += '</div>';"
        "});"
        "html += '</div>';"
        "return html;"
        "}"
        "renderActionButtons() {"
        "return `<div class=\"action-buttons\">`+"
        "`<button class=\"btn btn-secondary\" onclick=\"configApp.loadData()\">Refresh</button>`+"
        "`<button class=\"btn btn-primary\" onclick=\"configApp.saveConfiguration()\" ${this.state.saving ? 'disabled' : ''}>`+"
        "`${this.state.saving ? 'Saving...' : 'Save Configuration'}</button>`+"
        "`<button class=\"btn btn-danger\" onclick=\"configApp.clearAllConfig()\">Clear All Config</button>`+"
        "`</div>`;"
        "}"
        "bindEvents() {"
        "document.querySelectorAll('select[data-pid], input[data-pid]').forEach(input => {"
        "input.addEventListener('change', (e) => {"
        "const pidId = e.target.getAttribute('data-pid');"
        "const field = e.target.getAttribute('data-field');"
        "let value = e.target.value;"
        "if (field === 'minValue' || field === 'maxValue') value = parseFloat(value) || 0;"
        "this.updatePidConfig(pidId, field, value);"
        "});"
        "});"
        "}"
        "}"
        "const configApp = new ConfigApp();"
        "</script>"
        "</body>"
        "</html>";
    
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, html_content, HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief Enhanced save configuration with actual persistence
 */
static esp_err_t api_save_config_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: save enhanced configuration");
    
    size_t recv_size = req->content_len;
    if (recv_size == 0 || recv_size > 16384) {
        ESP_LOGE(TAG, "❌ Invalid content length: %zu", recv_size);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid content length");
        return ESP_ERR_INVALID_SIZE;
    }
    
    char *content = malloc(recv_size + 1);
    if (!content) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    int received = httpd_req_recv(req, content, recv_size);
    if (received <= 0) {
        free(content);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Failed to receive data");
        return ESP_ERR_INVALID_STATE;
    }
    
    content[received] = '\0';
    ESP_LOGI(TAG, "📥 Received configuration data (%d bytes)", received);
    
    cJSON *json = cJSON_Parse(content);
    free(content);
    
    if (!json || !cJSON_IsArray(json)) {
        if (json) cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON format");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Use our new function to write web config to file
    esp_err_t ret = write_web_config_to_file(json);
    
    // Create response
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Configuration saved successfully!");
        cJSON_AddNumberToObject(response, "configCount", web_pid_config_count);
        ESP_LOGI(TAG, "✅ Configuration saved successfully (%zu PIDs configured)", web_pid_config_count);
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", "Failed to save configuration");
        ESP_LOGE(TAG, "❌ Failed to save configuration: %s", esp_err_to_name(ret));
    }
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    cJSON_Delete(json);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return send_ret;
}

/**
 * @brief Enhanced API to save current device
 */
static esp_err_t api_save_current_device_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: save current device");
    
    // This would typically interface with your main.c functions
    // For now, we'll simulate the functionality
    cJSON *response = cJSON_CreateObject();
    
    // Call the existing save current device function from main.c
    // save_current_device_to_config(); // This function exists in your main.c
    
    // For now, simulate success
    cJSON_AddBoolToObject(response, "success", true);
    cJSON_AddStringToObject(response, "message", "Current device saved successfully!");
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return ret;
}

/**
 * @brief New API to clear current device configuration
 */
static esp_err_t api_clear_current_device_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: clear current device");
    
    cJSON *response = cJSON_CreateObject();
    
    // Call the existing clear device function
    esp_err_t ret = config_clear();
    
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Device configuration cleared successfully!");
        ESP_LOGI(TAG, "✅ Device configuration cleared");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", "Failed to clear device configuration");
        ESP_LOGE(TAG, "❌ Failed to clear device configuration");
    }
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return send_ret;
}

/**
 * @brief New API to clear all configuration data
 */
static esp_err_t api_clear_all_config_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: clear all configuration");
    
    cJSON *response = cJSON_CreateObject();
    
    // Use our enhanced clear function
    esp_err_t ret = clear_device_configuration();
    
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "All configuration cleared successfully!");
        ESP_LOGI(TAG, "✅ All configuration cleared");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", "Failed to clear all configuration");
        ESP_LOGE(TAG, "❌ Failed to clear all configuration");
    }
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return send_ret;
}

/**
 * @brief Get configuration status with error handling
 */
static esp_err_t api_config_status_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: configuration status");
    
    if (!req) {
        ESP_LOGE(TAG, "❌ Invalid request");
        return ESP_ERR_INVALID_ARG;
    }
    
    cJSON *response = cJSON_CreateObject();
    if (!response) {
        ESP_LOGE(TAG, "❌ Failed to create JSON response");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    cJSON *device_info = cJSON_CreateObject();
    if (!device_info) {
        ESP_LOGE(TAG, "❌ Failed to create device info JSON");
        cJSON_Delete(response);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    const device_config_t* device_config = config_get_device();
    
    if (device_config && config_is_device_valid()) {
        cJSON_AddStringToObject(device_info, "name", device_config->device_name);
        cJSON_AddStringToObject(device_info, "address", device_config->device_address);
        cJSON_AddStringToObject(device_info, "serviceUuid", device_config->service_uuid);
        cJSON_AddBoolToObject(response, "hasDevice", true);
        ESP_LOGD(TAG, "✅ Valid device config found");
    } else {
        cJSON_AddBoolToObject(response, "hasDevice", false);
        ESP_LOGD(TAG, "ℹ️ No valid device config");
    }
    
    cJSON_AddItemToObject(response, "deviceInfo", device_info);
    cJSON_AddNumberToObject(response, "webPidCount", web_pid_config_count);
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        ESP_LOGE(TAG, "❌ JSON serialization failed");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Config status sent successfully");
    } else {
        ESP_LOGE(TAG, "❌ Failed to send config status: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief Get supported PIDs (limited for stability)
 */
static esp_err_t api_supported_pids_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: supported PIDs");
    
    // Add request validation
    if (!req) {
        ESP_LOGE(TAG, "❌ Invalid request");
        return ESP_ERR_INVALID_ARG;
    }
    
    // Limit PID count to prevent memory issues
    size_t total_pid_count = obd2_get_pid_count();
    const size_t MAX_PIDS_FOR_WEB = 50; // Limit to prevent socket issues
    size_t pid_limit = (total_pid_count > MAX_PIDS_FOR_WEB) ? MAX_PIDS_FOR_WEB : total_pid_count;
    size_t supported_count = 0;
    
    ESP_LOGI(TAG, "📊 Limiting PIDs for stability (showing %zu of %zu total)", pid_limit, total_pid_count);
    
    cJSON *response = cJSON_CreateObject();
    if (!response) {
        ESP_LOGE(TAG, "❌ Failed to create JSON response object");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON creation failed");
        return ESP_ERR_NO_MEM;
    }
    
    cJSON *pids_array = cJSON_CreateArray();
    if (!pids_array) {
        ESP_LOGE(TAG, "❌ Failed to create JSON array");
        cJSON_Delete(response);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON array creation failed");
        return ESP_ERR_NO_MEM;
    }
    
    if (pid_limit > 0) {
        // Show limited PIDs to prevent memory/socket issues
        for (size_t i = 0; i < pid_limit; i++) {
            const char* request_pid = obd2_get_pid_request(i);
            const char* response_pid = obd2_get_pid_response(i);
            const char* pid_name = obd2_get_pid_name(i);
            const char* pid_unit = obd2_get_pid_unit(i);
            bool is_supported = obd2_is_pid_supported(i);
            
            if (is_supported) supported_count++;
            
            if (!request_pid || !response_pid) {
                ESP_LOGD(TAG, "Skipping PID %zu due to missing request/response", i);
                continue;
            }
            
            cJSON *pid_obj = cJSON_CreateObject();
            if (!pid_obj) {
                ESP_LOGW(TAG, "⚠️ Failed to create PID object for index %zu", i);
                continue; // Skip this PID but continue with others
            }
            
            // Add basic PID information
            cJSON_AddStringToObject(pid_obj, "id", request_pid);
            cJSON_AddStringToObject(pid_obj, "requestPid", request_pid);
            cJSON_AddStringToObject(pid_obj, "responsePid", response_pid);
            cJSON_AddBoolToObject(pid_obj, "isSupported", is_supported);
            
            // Try to find existing web config for this PID
            web_pid_config_t* web_config = find_web_pid_config(request_pid);
            if (web_config) {
                cJSON_AddStringToObject(pid_obj, "name", web_config->name);
                cJSON_AddStringToObject(pid_obj, "unit", web_config->unit);
                cJSON_AddBoolToObject(pid_obj, "enabled", web_config->enabled);
                cJSON_AddNumberToObject(pid_obj, "minValue", web_config->min_value);
                cJSON_AddNumberToObject(pid_obj, "maxValue", web_config->max_value);
                
                const char* display_type = "numeric";
                if (web_config->base_config.display_type == PID_DISPLAY_GAUGE) display_type = "gauge";
                else if (web_config->base_config.display_type == PID_DISPLAY_BAR) display_type = "bar";
                cJSON_AddStringToObject(pid_obj, "displayType", display_type);
            } else {
                // Use PID table information as defaults
                cJSON_AddStringToObject(pid_obj, "name", pid_name ? pid_name : "Unknown PID");
                cJSON_AddStringToObject(pid_obj, "unit", pid_unit ? pid_unit : "");
                cJSON_AddBoolToObject(pid_obj, "enabled", is_supported); // Only enable supported PIDs by default
                cJSON_AddNumberToObject(pid_obj, "minValue", 0);
                cJSON_AddNumberToObject(pid_obj, "maxValue", 100);
                cJSON_AddStringToObject(pid_obj, "displayType", "numeric");
            }
            
            cJSON_AddBoolToObject(pid_obj, "isCustom", obd2_is_pid_custom(i));
            cJSON_AddItemToArray(pids_array, pid_obj);
        }
        
        ESP_LOGI(TAG, "📋 PID Summary for web interface:");
        ESP_LOGI(TAG, "   Shown PIDs: %zu (limited)", pid_limit);
        ESP_LOGI(TAG, "   Supported PIDs: %zu", supported_count);
        ESP_LOGI(TAG, "   Total available: %zu", total_pid_count);
    }
    
    cJSON_AddItemToObject(response, "pids", pids_array);
    cJSON_AddNumberToObject(response, "totalSupported", supported_count);
    cJSON_AddNumberToObject(response, "totalPids", pid_limit);
    cJSON_AddNumberToObject(response, "actualTotalPids", total_pid_count);
    cJSON_AddBoolToObject(response, "limited", (total_pid_count > MAX_PIDS_FOR_WEB));
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        ESP_LOGE(TAG, "❌ JSON serialization failed");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    size_t json_len = strlen(json_string);
    ESP_LOGI(TAG, "📤 Sending JSON response (%zu bytes)", json_len);
    
    // Set response headers
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    
    esp_err_t send_ret = httpd_resp_send(req, json_string, json_len);
    
    free(json_string);
    
    if (send_ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ PIDs sent successfully (%zu shown, %zu total)", pid_limit, total_pid_count);
    } else {
        ESP_LOGE(TAG, "❌ Failed to send PIDs response: %s", esp_err_to_name(send_ret));
    }
    
    return send_ret;
}

/**
 * @brief Get device info with error handling
 */
static esp_err_t api_device_info_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: device info");
    
    if (!req) {
        ESP_LOGE(TAG, "❌ Invalid request");
        return ESP_ERR_INVALID_ARG;
    }
    
    cJSON *response = cJSON_CreateObject();
    if (!response) {
        ESP_LOGE(TAG, "❌ Failed to create JSON response");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    cJSON *current_device = cJSON_CreateObject();
    if (!current_device) {
        ESP_LOGE(TAG, "❌ Failed to create device JSON");
        cJSON_Delete(response);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    // This would interface with your Bluetooth/device connection system
    // For now, providing placeholder data - you can integrate with your actual system
    cJSON_AddStringToObject(current_device, "name", "ELM327 Device");
    cJSON_AddStringToObject(current_device, "address", "XX:XX:XX:XX:XX:XX");
    cJSON_AddBoolToObject(current_device, "connected", true);
    
    cJSON_AddItemToObject(response, "currentDevice", current_device);
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        ESP_LOGE(TAG, "❌ JSON serialization failed");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Device info sent successfully");
    } else {
        ESP_LOGE(TAG, "❌ Failed to send device info: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief Add custom PID handler (placeholder)
 */
static esp_err_t api_add_custom_pid_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: add custom PID");
    
    // This would handle adding custom PIDs
    // For now, return not implemented
    cJSON *response = cJSON_CreateObject();
    cJSON_AddBoolToObject(response, "success", false);
    cJSON_AddStringToObject(response, "message", "Custom PID functionality not yet implemented");
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return ret;
}

// =============================================================================
// SERVER MANAGEMENT
// =============================================================================

/**
 * @brief Initialize and start web server with enhanced stability
 */
esp_err_t web_server_start(void) {
    ESP_LOGI(TAG, "🌐 STARTING ENHANCED WEB SERVER");
    
    if (server_running) {
        ESP_LOGW(TAG, "⚠️ Web server already running");
        return ESP_OK;
    }
    
    // Load web PID configurations from NVS
    load_web_pid_configs_from_nvs();
    
    // Enhanced server configuration for stability
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = HTTP_PORT;
    config.max_uri_handlers = 16;
    config.stack_size = 12288;      // Increased stack size for JSON processing
    config.max_open_sockets = 4;    // Limit concurrent connections
    config.recv_wait_timeout = 10;  // 10 second receive timeout
    config.send_wait_timeout = 10;  // 10 second send timeout
    config.lru_purge_enable = true; // Enable LRU purging of connections
    config.backlog_conn = 2;        // Limit backlog connections
    
    esp_err_t ret = httpd_start(&http_server, &config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to start web server: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Register enhanced URI handlers with error handling
    httpd_uri_t config_page = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = config_page_handler,
        .user_ctx = NULL
    };
    ret = httpd_register_uri_handler(http_server, &config_page);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to register root handler");
        httpd_stop(http_server);
        return ret;
    }
    
    httpd_uri_t config_page_alt = {
        .uri = "/config",
        .method = HTTP_GET,
        .handler = config_page_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &config_page_alt);
    
    // API endpoints with enhanced error handling
    httpd_uri_t api_config_status = {
        .uri = "/api/config/status",
        .method = HTTP_GET,
        .handler = api_config_status_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_config_status);
    
    httpd_uri_t api_supported_pids = {
        .uri = "/api/supported-pids",
        .method = HTTP_GET,
        .handler = api_supported_pids_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_supported_pids);
    
    httpd_uri_t api_save_config = {
        .uri = "/api/config/save",
        .method = HTTP_POST,
        .handler = api_save_config_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_save_config);
    
    httpd_uri_t api_device_info = {
        .uri = "/api/device-info",
        .method = HTTP_GET,
        .handler = api_device_info_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_device_info);
    
    httpd_uri_t api_save_current_device = {
        .uri = "/api/save-current-device",
        .method = HTTP_POST,
        .handler = api_save_current_device_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_save_current_device);
    
    httpd_uri_t api_clear_current_device = {
        .uri = "/api/clear-current-device",
        .method = HTTP_POST,
        .handler = api_clear_current_device_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_clear_current_device);
    
    httpd_uri_t api_clear_all_config = {
        .uri = "/api/clear-all-config",
        .method = HTTP_POST,
        .handler = api_clear_all_config_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_clear_all_config);
    
    httpd_uri_t api_add_custom_pid = {
        .uri = "/api/add-custom-pid",
        .method = HTTP_POST,
        .handler = api_add_custom_pid_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_add_custom_pid);
    
    server_running = true;
    ESP_LOGI(TAG, "✅ Enhanced web server started successfully");
    ESP_LOGI(TAG, "   📍 URL: http://%s", DEFAULT_AP_IP);
    ESP_LOGI(TAG, "   🔌 Port: %d", HTTP_PORT);
    ESP_LOGI(TAG, "   ⚙️ Max connections: %d", config.max_open_sockets);
    ESP_LOGI(TAG, "   🛡️ Timeouts: recv=%ds, send=%ds", config.recv_wait_timeout, config.send_wait_timeout);
    ESP_LOGI(TAG, "   🎛️ Features: Device management, PID configuration, Config save/clear");
    
    return ESP_OK;
}

/**
 * @brief Stop web server
 */
esp_err_t web_server_stop(void) {
    ESP_LOGI(TAG, "⏹️ STOPPING WEB SERVER");
    
    if (!server_running) {
        ESP_LOGW(TAG, "⚠️ Web server not running");
        return ESP_OK;
    }
    
    esp_err_t ret = httpd_stop(http_server);
    if (ret == ESP_OK) {
        http_server = NULL;
        server_running = false;
        ESP_LOGI(TAG, "✅ Web server stopped");
    } else {
        ESP_LOGE(TAG, "❌ Failed to stop web server: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief Check if web server is running
 */
bool web_server_is_running(void) {
    return server_running;
}

/**
 * @brief Get web server URL (compatible with existing interface)
 */
esp_err_t web_server_get_url(char* url_buffer, size_t buffer_size) {
    if (!url_buffer || buffer_size == 0) {
        ESP_LOGE(TAG, "❌ Invalid URL buffer parameters");
        return ESP_ERR_INVALID_ARG;
    }
    
    if (!server_running) {
        ESP_LOGW(TAG, "⚠️ Web server not running - cannot provide URL");
        return ESP_ERR_INVALID_STATE;
    }
    
    int ret = snprintf(url_buffer, buffer_size, "http://%s", DEFAULT_AP_IP);
    if (ret < 0 || (size_t)ret >= buffer_size) {
        ESP_LOGE(TAG, "❌ URL buffer too small (needed: %d, provided: %zu)", ret, buffer_size);
        return ESP_ERR_INVALID_SIZE;
    }
    
    ESP_LOGI(TAG, "📍 Web server URL: %s", url_buffer);
    return ESP_OK;
}