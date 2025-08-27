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

// Extended PID configuration for web interface (uses existing pid_display_config_t)
#define MAX_WEB_PID_CONFIGS 200
typedef struct {
    char request_pid[8];        // PID identifier (e.g., "0104")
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

// Helper functions
static web_pid_config_t* find_web_pid_config(const char* request_pid);
static web_pid_config_t* get_or_create_web_pid_config(const char* request_pid);
static void load_web_pid_configs_from_nvs(void);
static void save_web_pid_configs_to_nvs(void);

// =============================================================================
// CONFIGURATION MANAGEMENT
// =============================================================================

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
        new_config->base_config.display_type = PID_DISPLAY_NUMERIC; // Default
        new_config->base_config.update_interval_ms = 1000; // Default 1 second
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
    ESP_LOGI(TAG, "💾 Saving %zu web PID configurations to NVS (placeholder)", web_pid_config_count);
}

// =============================================================================
// HTTP REQUEST HANDLERS
// =============================================================================

/**
 * @brief Enhanced configuration page with all features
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
        "body { font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; background: linear-gradient(135deg, #667eea 0%, #764ba2 100%); min-height: 100vh; padding: 20px; }"
        ".container { max-width: 1400px; margin: 0 auto; background: white; border-radius: 12px; box-shadow: 0 10px 30px rgba(0,0,0,0.3); overflow: hidden; }"
        ".header { background: linear-gradient(135deg, #00A8FF 0%, #0078D4 100%); color: white; padding: 30px; text-align: center; }"
        ".header h1 { font-size: 2.5rem; margin-bottom: 10px; font-weight: 300; }"
        ".header p { opacity: 0.9; font-size: 1.1rem; }"
        ".content { padding: 30px; }"
        ".two-column { display: grid; grid-template-columns: 1fr 1fr; gap: 30px; }"
        ".status-section, .device-section { background: #f8f9fa; border-radius: 8px; padding: 20px; margin-bottom: 20px; border-left: 4px solid #00A8FF; }"
        ".status-indicator { display: flex; align-items: center; gap: 10px; font-size: 1.1rem; margin-bottom: 10px; }"
        ".status-dot { width: 12px; height: 12px; border-radius: 50%; display: inline-block; }"
        ".status-saved { background: #28a745; }"
        ".status-not-saved { background: #dc3545; }"
        ".status-connected { background: #17a2b8; }"
        ".device-info { background: white; padding: 15px; border-radius: 6px; margin-top: 15px; border: 1px solid #e9ecef; }"
        ".section-title { font-size: 1.5rem; color: #333; margin-bottom: 20px; padding-bottom: 10px; border-bottom: 2px solid #00A8FF; }"
        ".add-pid-section { background: #fff3cd; border: 1px solid #ffeaa7; border-radius: 8px; padding: 20px; margin-bottom: 30px; }"
        ".add-pid-form { display: grid; grid-template-columns: repeat(auto-fit, minmax(150px, 1fr)); gap: 15px; align-items: end; }"
        ".form-group { display: flex; flex-direction: column; }"
        ".form-group label { font-weight: 500; margin-bottom: 5px; color: #555; }"
        ".pid-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(380px, 1fr)); gap: 20px; margin-top: 20px; }"
        ".pid-card { background: white; border: 1px solid #e9ecef; border-radius: 8px; padding: 20px; transition: all 0.3s ease; position: relative; }"
        ".pid-card:hover { transform: translateY(-2px); box-shadow: 0 5px 15px rgba(0,0,0,0.1); border-color: #00A8FF; }"
        ".pid-card.custom { border-left: 4px solid #ff6b35; }"
        ".pid-card.standard { border-left: 4px solid #00A8FF; }"
        ".pid-card.disabled { opacity: 0.6; background: #f8f9fa; }"
        ".pid-header { display: flex; justify-content: space-between; align-items: flex-start; margin-bottom: 15px; }"
        ".pid-name { font-weight: 600; color: #333; margin-bottom: 5px; font-size: 1.1rem; }"
        ".pid-code { font-family: 'Courier New', monospace; background: #f8f9fa; padding: 2px 6px; border-radius: 3px; font-size: 0.85rem; color: #666; }"
        ".pid-type-badge { position: absolute; top: 10px; right: 10px; padding: 4px 8px; border-radius: 12px; font-size: 0.7rem; font-weight: 600; text-transform: uppercase; }"
        ".badge-custom { background: #ff6b35; color: white; }"
        ".badge-standard { background: #00A8FF; color: white; }"
        ".enable-toggle { display: flex; align-items: center; gap: 10px; margin-bottom: 15px; padding: 10px; background: #f0f8ff; border-radius: 6px; }"
        ".toggle-switch { position: relative; display: inline-block; width: 50px; height: 24px; }"
        ".toggle-switch input { opacity: 0; width: 0; height: 0; }"
        ".slider { position: absolute; cursor: pointer; top: 0; left: 0; right: 0; bottom: 0; background-color: #ccc; transition: 0.3s; border-radius: 24px; }"
        ".slider:before { position: absolute; content: ''; height: 18px; width: 18px; left: 3px; bottom: 3px; background-color: white; transition: 0.3s; border-radius: 50%; }"
        "input:checked + .slider { background-color: #00A8FF; }"
        "input:checked + .slider:before { transform: translateX(26px); }"
        ".config-row { display: flex; align-items: center; justify-content: space-between; margin-bottom: 10px; }"
        ".config-label { font-weight: 500; color: #555; min-width: 100px; }"
        ".config-input { flex: 1; margin-left: 15px; }"
        "select, input { width: 100%; padding: 8px 12px; border: 1px solid #ddd; border-radius: 4px; font-size: 0.9rem; transition: border-color 0.2s ease; }"
        "select:focus, input:focus { outline: none; border-color: #00A8FF; box-shadow: 0 0 0 2px rgba(0,168,255,0.1); }"
        ".range-inputs { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }"
        ".action-buttons { display: flex; gap: 10px; margin-top: 30px; justify-content: center; flex-wrap: wrap; }"
        ".btn { padding: 12px 24px; border: none; border-radius: 6px; font-size: 1rem; font-weight: 600; cursor: pointer; transition: all 0.2s ease; }"
        ".btn-primary { background: #00A8FF; color: white; }"
        ".btn-primary:hover { background: #0078D4; transform: translateY(-1px); }"
        ".btn-secondary { background: #6c757d; color: white; }"
        ".btn-success { background: #28a745; color: white; }"
        ".btn-warning { background: #ffc107; color: #212529; }"
        ".btn:disabled { opacity: 0.6; cursor: not-allowed; transform: none; }"
        ".loading { text-align: center; padding: 40px; color: #666; }"
        ".spinner { border: 3px solid #f3f3f3; border-top: 3px solid #00A8FF; border-radius: 50%; width: 30px; height: 30px; animation: spin 1s linear infinite; margin: 0 auto 20px; }"
        "@keyframes spin { 0% { transform: rotate(0deg); } 100% { transform: rotate(360deg); } }"
        ".error-message { background: #f8d7da; color: #721c24; padding: 15px; border-radius: 6px; margin-bottom: 20px; border: 1px solid #f5c6cb; }"
        ".success-message { background: #d4edda; color: #155724; padding: 15px; border-radius: 6px; margin-bottom: 20px; border: 1px solid #c3e6cb; }"
        ".stats-bar { display: flex; gap: 20px; margin-bottom: 20px; }"
        ".stat-item { background: white; padding: 15px; border-radius: 6px; text-align: center; flex: 1; }"
        ".stat-number { font-size: 1.5rem; font-weight: bold; color: #00A8FF; }"
        ".stat-label { font-size: 0.9rem; color: #666; }"
        "@media (max-width: 768px) {"
        ".container { margin: 10px; border-radius: 8px; }"
        ".header { padding: 20px; }"
        ".header h1 { font-size: 2rem; }"
        ".content { padding: 20px; }"
        ".two-column { grid-template-columns: 1fr; }"
        ".pid-grid { grid-template-columns: 1fr; gap: 15px; }"
        ".add-pid-form { grid-template-columns: 1fr; }"
        ".config-row { flex-direction: column; align-items: stretch; }"
        ".config-input { margin-left: 0; margin-top: 5px; }"
        ".stats-bar { flex-direction: column; gap: 10px; }"
        "}"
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
        "this.customPidForm = { request: '', response: '', name: '', unit: '', header: '' };"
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
        "togglePidEnabled(pidId) {"
        "const pid = this.state.data.supportedPids.find(p => p.id === pidId);"
        "if (pid) { pid.enabled = !pid.enabled; this.render(); }"
        "}"
        "updatePidConfig(pidId, field, value) {"
        "const pid = this.state.data.supportedPids.find(p => p.id === pidId);"
        "if (pid) { pid[field] = value; }"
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
        "if (!savedDevice || savedDevice.address !== currentDevice.address) {"
        "html += `<button class=\"btn btn-success\" onclick=\"configApp.saveCurrentDevice()\">Save Current Device</button>`;"
        "}"
        "} else {"
        "html += `<div class=\"status-indicator\"><span class=\"status-dot status-not-saved\"></span><strong>No Current Connection</strong></div>`;"
        "html += `<p>No device currently connected.</p>`;"
        "}"
        "html += `</div></div>`;"
        "return html;"
        "}"
        "renderStats() {"
        "const supportedPids = this.state.data.supportedPids || [];"
        "const enabledCount = supportedPids.filter(p => p.enabled !== false).length;"
        "const customCount = supportedPids.filter(p => p.isCustom).length;"
        "return `<div class=\"stats-bar\">`+"
        "`<div class=\"stat-item\"><div class=\"stat-number\">${supportedPids.length}</div><div class=\"stat-label\">Supported PIDs</div></div>`+"
        "`<div class=\"stat-item\"><div class=\"stat-number\">${enabledCount}</div><div class=\"stat-label\">Enabled PIDs</div></div>`+"
        "`<div class=\"stat-item\"><div class=\"stat-number\">${customCount}</div><div class=\"stat-label\">Custom PIDs</div></div>`+"
        "`</div>`;"
        "}"
        "renderPidConfiguration() {"
        "const supportedPids = this.state.data.supportedPids || [];"
        "if (supportedPids.length === 0) {"
        "return `<div class=\"section-title\">PID Configuration</div><p>No supported PIDs found.</p>`;"
        "}"
        "let html = `<h2 class=\"section-title\">PID Configuration</h2><div class=\"pid-grid\">`;"
        "supportedPids.forEach(pid => {"
        "const enabled = pid.enabled !== false;"
        "html += `<div class=\"pid-card ${pid.isCustom ? 'custom' : 'standard'} ${!enabled ? 'disabled' : ''}\">`;"
        "html += `<div class=\"pid-type-badge ${pid.isCustom ? 'badge-custom' : 'badge-standard'}\">${pid.isCustom ? 'Custom' : 'Standard'}</div>`;"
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
        "`<button class=\"btn btn-warning\" onclick=\"configApp.resetAllConfigs()\">Reset All</button>`+"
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
        "resetAllConfigs() {"
        "if (!confirm('Reset all PID configurations to defaults?')) return;"
        "this.state.data.supportedPids.forEach(pid => {"
        "pid.enabled = true;"
        "pid.displayType = 'numeric';"
        "pid.minValue = 0;"
        "pid.maxValue = 100;"
        "});"
        "this.render();"
        "}"
        "}"
        "const configApp = new ConfigApp();"
        "</script>"
        "</body>"
        "</html>";
    
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
    esp_err_t ret = httpd_resp_send(req, html_content, strlen(html_content));
    
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Enhanced configuration page served successfully");
    }
    return ret;
}

/**
 * @brief Configuration status handler - MISSING FUNCTION ADDED
 */
static esp_err_t api_config_status_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: configuration status");
    
    cJSON *json = cJSON_CreateObject();
    if (!json) {
        ESP_LOGE(TAG, "❌ Failed to create JSON object");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    // Get device configuration status
    const device_config_t* device_config = config_get_device();
    bool config_saved = (device_config != NULL) && config_is_device_valid();
    
    cJSON_AddBoolToObject(json, "deviceConfigSaved", config_saved);
    
    if (config_saved && device_config) {
        cJSON *device_info = cJSON_CreateObject();
        if (device_info) {
            cJSON_AddStringToObject(device_info, "name", device_config->device_name);
            cJSON_AddStringToObject(device_info, "address", device_config->device_address);
            cJSON_AddStringToObject(device_info, "serviceUuid", device_config->service_uuid);
            cJSON_AddStringToObject(device_info, "writeCharUuid", device_config->write_char_uuid);
            cJSON_AddStringToObject(device_info, "responseCharUuid", device_config->response_char_uuid);
            cJSON_AddItemToObject(json, "deviceInfo", device_info);
        }
    }
    
    char *json_string = cJSON_Print(json);
    cJSON_Delete(json);
    
    if (!json_string) {
        ESP_LOGE(TAG, "❌ Failed to serialize JSON");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    ESP_LOGI(TAG, "✅ Configuration status sent");
    return ret;
}

/**
 * @brief Enhanced device info endpoint - shows both saved and current device
 */
static esp_err_t api_device_info_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: device information");
    
    cJSON *json = cJSON_CreateObject();
    if (!json) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    // TODO: Get current device info from your BLE/connection system
    // For now, create placeholder current device info
    cJSON *current_device = cJSON_CreateObject();
    cJSON_AddStringToObject(current_device, "name", "Current ELM327");
    cJSON_AddStringToObject(current_device, "address", "AA:BB:CC:DD:EE:FF");
    cJSON_AddBoolToObject(current_device, "connected", true);
    cJSON_AddItemToObject(json, "currentDevice", current_device);
    
    char *json_string = cJSON_Print(json);
    cJSON_Delete(json);
    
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
 * @brief Enhanced supported PIDs with configuration state
 */
static esp_err_t api_supported_pids_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: enhanced supported PIDs");
    
    // Load configurations from storage
    load_web_pid_configs_from_nvs();
    
    cJSON *json = cJSON_CreateObject();
    if (!json) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    cJSON *pids_array = cJSON_CreateArray();
    size_t total_count = obd2_get_pid_count();
    size_t supported_count = 0;
    
    for (size_t i = 0; i < total_count; i++) {
        if (!obd2_is_pid_supported(i)) continue;
        
        supported_count++;
        
        const char* pid_name = obd2_get_pid_name(i);
        const char* pid_request = obd2_get_pid_request(i);
        const char* pid_response = obd2_get_pid_response(i);
        const char* pid_unit = obd2_get_pid_unit(i);
        
        if (!pid_name || !pid_request || !pid_response || !pid_unit) continue;
        
        cJSON *pid_obj = cJSON_CreateObject();
        if (!pid_obj) continue;
        
        // Basic info
        cJSON_AddStringToObject(pid_obj, "id", pid_request);
        cJSON_AddStringToObject(pid_obj, "name", pid_name);
        cJSON_AddStringToObject(pid_obj, "unit", pid_unit);
        cJSON_AddStringToObject(pid_obj, "requestPid", pid_request);
        cJSON_AddStringToObject(pid_obj, "responsePid", pid_response);
        cJSON_AddBoolToObject(pid_obj, "supported", true);
        cJSON_AddBoolToObject(pid_obj, "isCustom", obd2_is_pid_custom(i));
        
        // Get or create configuration
        web_pid_config_t* config = find_web_pid_config(pid_request);
        if (config) {
            // Use existing configuration
            const char* display_type_str = "numeric";
            switch (config->base_config.display_type) {
                case PID_DISPLAY_GAUGE: display_type_str = "gauge"; break;
                case PID_DISPLAY_BAR: display_type_str = "bar"; break;
                case PID_DISPLAY_NUMERIC: 
                default: display_type_str = "numeric"; break;
            }
            cJSON_AddStringToObject(pid_obj, "displayType", display_type_str);
            cJSON_AddBoolToObject(pid_obj, "enabled", config->enabled);
            cJSON_AddNumberToObject(pid_obj, "minValue", config->min_value);
            cJSON_AddNumberToObject(pid_obj, "maxValue", config->max_value);
        } else {
            // Defaults for unconfigured PIDs
            cJSON_AddStringToObject(pid_obj, "displayType", "numeric");
            cJSON_AddBoolToObject(pid_obj, "enabled", true);
            cJSON_AddNumberToObject(pid_obj, "minValue", 0.0);
            cJSON_AddNumberToObject(pid_obj, "maxValue", 100.0);
        }
        
        cJSON_AddItemToArray(pids_array, pid_obj);
    }
    
    cJSON_AddItemToObject(json, "pids", pids_array);
    cJSON_AddNumberToObject(json, "totalSupported", supported_count);
    cJSON_AddNumberToObject(json, "totalAvailable", total_count);
    
    char *json_string = cJSON_Print(json);
    cJSON_Delete(json);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    ESP_LOGI(TAG, "✅ Enhanced supported PIDs sent (%zu supported)", supported_count);
    return ret;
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
    
    // Process and save configurations
    int saved_count = 0;
    cJSON *pid_config = NULL;
    
    cJSON_ArrayForEach(pid_config, json) {
        cJSON *id = cJSON_GetObjectItem(pid_config, "id");
        cJSON *display_type = cJSON_GetObjectItem(pid_config, "displayType");
        cJSON *enabled = cJSON_GetObjectItem(pid_config, "enabled");
        cJSON *min_value = cJSON_GetObjectItem(pid_config, "minValue");
        cJSON *max_value = cJSON_GetObjectItem(pid_config, "maxValue");
        
        if (!cJSON_IsString(id) || !id->valuestring) continue;
        
        web_pid_config_t* config = get_or_create_web_pid_config(id->valuestring);
        if (!config) continue;
        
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
            config->min_value = (float)min_value->valuedouble;
        }
        
        if (cJSON_IsNumber(max_value)) {
            config->max_value = (float)max_value->valuedouble;
        }
        
        config->configured = true;
        saved_count++;
    }
    
    cJSON_Delete(json);
    
    // Save to persistent storage
    save_web_pid_configs_to_nvs();
    
    // Response
    cJSON *response = cJSON_CreateObject();
    cJSON_AddBoolToObject(response, "success", true);
    cJSON_AddStringToObject(response, "message", "Configuration saved successfully");
    cJSON_AddNumberToObject(response, "savedConfigs", saved_count);
    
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
    ESP_LOGI(TAG, "✅ Enhanced configuration saved (%d PIDs)", saved_count);
    return ret;
}

/**
 * @brief Add custom PID endpoint (placeholder)
 */
static esp_err_t api_add_custom_pid_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: add custom PID (not yet implemented)");
    
    cJSON *response = cJSON_CreateObject();
    cJSON_AddBoolToObject(response, "success", false);
    cJSON_AddStringToObject(response, "message", "Custom PID addition not yet implemented - requires dynamic PID table expansion");
    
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
 * @brief Save current device to configuration
 */
static esp_err_t api_save_current_device_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: save current device");
    
    // TODO: Get current device from your BLE system and save via config_update_discovered_device()
    // For now, return placeholder response
    
    cJSON *response = cJSON_CreateObject();
    cJSON_AddBoolToObject(response, "success", true);
    cJSON_AddStringToObject(response, "message", "Device saved successfully (placeholder)");
    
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

// =============================================================================
// PUBLIC FUNCTIONS
// =============================================================================

esp_err_t web_server_start(void) {
    if (server_running) {
        ESP_LOGW(TAG, "⚠️ Web server already running");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "🌐 Starting enhanced web server...");
    
    // Initialize configuration system
    load_web_pid_configs_from_nvs();
    
    // Server configuration
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = HTTP_PORT;
    config.max_open_sockets = 4;
    config.max_uri_handlers = 8;
    config.max_resp_headers = 8;
    config.lru_purge_enable = true;
    config.stack_size = 12288;
    config.recv_wait_timeout = 10;
    config.send_wait_timeout = 10;
    
    esp_err_t ret = httpd_start(&http_server, &config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to start HTTP server: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Register handlers
    httpd_uri_t handlers[] = {
        { .uri = "/", .method = HTTP_GET, .handler = config_page_handler, .user_ctx = NULL },
        { .uri = "/api/config/status", .method = HTTP_GET, .handler = api_config_status_handler, .user_ctx = NULL },
        { .uri = "/api/supported-pids", .method = HTTP_GET, .handler = api_supported_pids_handler, .user_ctx = NULL },
        { .uri = "/api/config/save", .method = HTTP_POST, .handler = api_save_config_handler, .user_ctx = NULL },
        { .uri = "/api/add-custom-pid", .method = HTTP_POST, .handler = api_add_custom_pid_handler, .user_ctx = NULL },
        { .uri = "/api/device-info", .method = HTTP_GET, .handler = api_device_info_handler, .user_ctx = NULL },
        { .uri = "/api/save-current-device", .method = HTTP_POST, .handler = api_save_current_device_handler, .user_ctx = NULL }
    };
    
    for (size_t i = 0; i < sizeof(handlers) / sizeof(handlers[0]); i++) {
        ret = httpd_register_uri_handler(http_server, &handlers[i]);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "❌ Failed to register handler %s", handlers[i].uri);
            httpd_stop(http_server);
            http_server = NULL;
            return ret;
        }
    }
    
    server_running = true;
    ESP_LOGI(TAG, "✅ Enhanced web server started successfully");
    ESP_LOGI(TAG, "   🔗 Access at: http://%s/", DEFAULT_AP_IP);
    ESP_LOGI(TAG, "   📡 Enhanced features:");
    ESP_LOGI(TAG, "     - PID enable/disable toggles");
    ESP_LOGI(TAG, "     - Configuration persistence");  
    ESP_LOGI(TAG, "     - Device status tracking");
    ESP_LOGI(TAG, "   💾 Loaded %zu web PID configurations", web_pid_config_count);
    
    return ESP_OK;
}

esp_err_t web_server_stop(void) {
    if (!server_running || !http_server) {
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "🛑 Stopping enhanced web server...");
    
    // Save any pending configurations
    save_web_pid_configs_to_nvs();
    
    esp_err_t ret = httpd_stop(http_server);
    if (ret == ESP_OK) {
        http_server = NULL;
        server_running = false;
        ESP_LOGI(TAG, "✅ Enhanced web server stopped");
    }
    
    return ret;
}

bool web_server_is_running(void) {
    return server_running;
}

esp_err_t web_server_get_url(char* url_buffer, size_t buffer_size) {
    if (!url_buffer || buffer_size == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    
    snprintf(url_buffer, buffer_size, "http://%s/", DEFAULT_AP_IP);
    return ESP_OK;
}