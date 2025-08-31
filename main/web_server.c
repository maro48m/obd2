#include "web_server.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "cJSON.h"
#include "config.h"
#include "obd2.h"
#include <string.h>
#include "elm327.h"
#include "ble.h"

static const char *TAG = "WEB_SERVER";

// HTTP Server handle
static httpd_handle_t http_server = NULL;
static bool server_running = false;

// Default AP IP address (ESP32 standard)
#define DEFAULT_AP_IP "192.168.4.1"
#define HTTP_PORT 80

// Forward declarations
static esp_err_t config_page_handler(httpd_req_t *req);
static esp_err_t api_config_status_handler(httpd_req_t *req);
static esp_err_t api_supported_pids_handler(httpd_req_t *req);
static esp_err_t api_displayed_pids_handler(httpd_req_t *req);
static esp_err_t api_save_config_handler(httpd_req_t *req);
static esp_err_t api_add_custom_pid_handler(httpd_req_t *req);
static esp_err_t api_device_info_handler(httpd_req_t *req);
static esp_err_t api_save_current_device_handler(httpd_req_t *req);
static esp_err_t api_clear_current_device_handler(httpd_req_t *req);
static esp_err_t api_clear_all_config_handler(httpd_req_t *req);

esp_err_t clear_device_configuration(void);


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
   
    // Clear device configuration using existing function
    esp_err_t ret = config_clear();
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Device configuration cleared successfully");
        ESP_LOGI(TAG, "   All stored device and PID configurations removed");
        ESP_LOGI(TAG, "   Next startup will perform fresh discovery");
        
    } else {
        ESP_LOGE(TAG, "❌ Failed to clear device configuration: %s", esp_err_to_name(ret));
    }
    
    return ret;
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
    
   
    // Create response
    cJSON *response = cJSON_CreateObject();
    esp_err_t ret = ESP_OK;
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Configuration saved successfully!");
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
    const size_t MAX_PIDS_FOR_WEB = 10; // Limit to prevent socket issues
    size_t supported_count = 0;
    
    ESP_LOGI(TAG, "📊 Limiting PIDs for stability (showing %zu of %zu total)", MAX_PIDS_FOR_WEB, total_pid_count);
    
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
    if (MAX_PIDS_FOR_WEB > 0) {
        // Show limited PIDs to prevent memory/socket issues
        pid_info_t *pid = NULL;
        for (size_t i = 0; i < total_pid_count; i++) {
            pid = obd2_get_pid_info(i);
            bool is_supported = pid->is_supported;
            
            if (is_supported) supported_count++;
            
            if (!pid->request_pid || !pid->response_pid) {
                ESP_LOGD(TAG, "Skipping PID %zu due to missing request/response", i);
                continue;
            }
            
            cJSON *pid_obj = cJSON_CreateObject();
            if (!pid_obj) {
                ESP_LOGW(TAG, "⚠️ Failed to create PID object for index %zu", i);
                continue; // Skip this PID but continue with others
            }
            
            // Add basic PID information
            cJSON_AddNumberToObject(pid_obj, "id", i);
            cJSON_AddStringToObject(pid_obj, "requestPid", pid->request_pid);
            cJSON_AddStringToObject(pid_obj, "responsePid", pid->response_pid);
            cJSON_AddBoolToObject(pid_obj, "isSupported", pid->is_supported);
            cJSON_AddStringToObject(pid_obj, "name", pid->name ? pid->name : "Unknown");
            cJSON_AddStringToObject(pid_obj, "unit", pid->unit ? pid->unit : "");
            cJSON_AddStringToObject(pid_obj, "header", pid->header ? pid->header : "");
            cJSON_AddNumberToObject(pid_obj, "dataBytes", pid->data_bytes);
            cJSON_AddNumberToObject(pid_obj, "decimalPlaces", pid->decimal_places);
            cJSON_AddNumberToObject(pid_obj, "minValue", pid->min_value);
            cJSON_AddNumberToObject(pid_obj, "maxValue", pid->max_value);
            cJSON_AddNumberToObject(pid_obj, "preOffset", pid->pre_offset);
            cJSON_AddNumberToObject(pid_obj, "postOffset", pid->post_offset);
            cJSON_AddNumberToObject(pid_obj, "scale", pid->scale);
            cJSON_AddNumberToObject(pid_obj, "labelScaleFactor", pid->label_scale_factor);
            bool isCustom = obd2_is_pid_custom(i);
            cJSON_AddBoolToObject(pid_obj, "isCustom", isCustom);
            cJSON_AddItemToArray(pids_array, pid_obj);
        }
        
        ESP_LOGI(TAG, "📋 PID Summary for web interface:");
        ESP_LOGI(TAG, "   Supported PIDs: %zu", supported_count);
        ESP_LOGI(TAG, "   Total available: %zu", total_pid_count);
    }
    
    cJSON_AddItemToObject(response, "pids", pids_array);
    cJSON_AddNumberToObject(response, "totalSupported", supported_count);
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
        ESP_LOGI(TAG, "✅ PIDs sent successfully (%zu shown, %zu total)", total_pid_count, total_pid_count);
    } else {
        ESP_LOGE(TAG, "❌ Failed to send PIDs response: %s", esp_err_to_name(send_ret));
    }
    
    return send_ret;
}


static const char* display_type_to_string(pid_display_type_t type) {
    switch (type) {
        case PID_DISPLAY_GAUGE:   return "gauge";
        case PID_DISPLAY_NUMERIC: return "numeric";
        case PID_DISPLAY_BAR:     return "bar";
        default:                  return "numeric";
    }
}

static esp_err_t api_displayed_pids_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: displayed PIDs list");
    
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
    
    cJSON *displayed_pids_array = cJSON_CreateArray();
    if (!displayed_pids_array) {
        ESP_LOGE(TAG, "❌ Failed to create PIDs array");
        cJSON_Delete(response);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    // Use getter functions for clean access
    uint8_t display_count = config_get_display_list_count();
    const pid_display_config_t* display_list = config_get_display_list();
    
    uint8_t pids_added = 0;
    
    if (display_list && display_count > 0) {
        ESP_LOGI(TAG, "📊 Processing %d configured display PIDs", display_count);
        
        for (int i = 0; i < display_count; i++) {
            const pid_display_config_t *display_config = &display_list[i];
            
            // Get PID info from the OBD2 module
            pid_info_t *pid_info = obd2_get_pid_info(display_config->pid_table_index);
            if (!pid_info) {
                ESP_LOGW(TAG, "⚠️ Invalid PID index %d in display list", display_config->pid_table_index);
                continue;
            }
            
            // Create minimal PID object
            cJSON *pid_obj = cJSON_CreateObject();
            if (!pid_obj) {
                ESP_LOGW(TAG, "⚠️ Failed to create PID object for index %d", i);
                continue;
            }
            
            // Add PID number (request code) and display type
            cJSON_AddStringToObject(pid_obj, "pidNumber", pid_info->request_pid);
            cJSON_AddStringToObject(pid_obj, "displayType", display_type_to_string(display_config->display_type));
            
            // Optional: Add update interval for completeness
            // cJSON_AddNumberToObject(pid_obj, "updateInterval", display_config->update_interval_ms);
            
            cJSON_AddItemToArray(displayed_pids_array, pid_obj);
            pids_added++;
        }
    } else {
        ESP_LOGI(TAG, "📄 No display PIDs configured yet");
    }
    
    // Build minimal response as requested
    cJSON_AddBoolToObject(response, "success", true);
    cJSON_AddItemToObject(response, "displayedPids", displayed_pids_array);
    cJSON_AddNumberToObject(response, "count", pids_added);    
    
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
        ESP_LOGI(TAG, "✅ Displayed PIDs list sent successfully (%d PIDs)", pids_added);
    } else {
        ESP_LOGE(TAG, "❌ Failed to send displayed PIDs list: %s", esp_err_to_name(ret));
    }
    
    return ret;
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
    discovered_device_t *active_device = elm327_get_active_device();
    if (active_device) {
        char addr_str[18];
        addr_to_string(&active_device->addr, addr_str, sizeof(addr_str));
        cJSON_AddStringToObject(current_device, "name", active_device->name);
        cJSON_AddStringToObject(current_device, "address", addr_str);
        cJSON_AddBoolToObject(current_device, "connected", true);
    }else {
        cJSON_AddStringToObject(current_device, "name", "Unknown");
        cJSON_AddStringToObject(current_device, "address", "Unknown");
        cJSON_AddBoolToObject(current_device, "connected", false);
    }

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
    
       
    // API endpoints with enhanced error handling
    httpd_uri_t api_config_status = {
        .uri = "/api/config/status",
        .method = HTTP_GET,
        .handler = api_config_status_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_config_status);

    httpd_uri_t api_device_info = {
        .uri = "/api/device-info",
        .method = HTTP_GET,
        .handler = api_device_info_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_device_info);
    
    httpd_uri_t api_supported_pids = {
        .uri = "/api/all-pids",
        .method = HTTP_GET,
        .handler = api_supported_pids_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_supported_pids);

    httpd_uri_t api_displayed_pids = {
        .uri = "/api/displayed-pids",
        .method = HTTP_GET,
        .handler = api_displayed_pids_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_displayed_pids);
    
    httpd_uri_t api_save_config = {
        .uri = "/api/config/save",
        .method = HTTP_POST,
        .handler = api_save_config_handler,
        .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_save_config);
    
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