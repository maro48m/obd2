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

// Forward declarations
static esp_err_t config_page_handler(httpd_req_t *req);
static esp_err_t api_config_status_handler(httpd_req_t *req);
static esp_err_t api_supported_pids_handler(httpd_req_t *req);
static esp_err_t api_save_config_handler(httpd_req_t *req);

// =============================================================================
// HTTP REQUEST HANDLERS
// =============================================================================

/**
 * @brief Main configuration page handler - serves the complete HTML interface
 */
static esp_err_t config_page_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "🌐 HTTP request received for configuration page");
    
    // Complete HTML page with embedded Point.js configuration interface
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
        ".container { max-width: 1200px; margin: 0 auto; background: white; border-radius: 12px; box-shadow: 0 10px 30px rgba(0,0,0,0.3); overflow: hidden; }"
        ".header { background: linear-gradient(135deg, #00A8FF 0%, #0078D4 100%); color: white; padding: 30px; text-align: center; }"
        ".header h1 { font-size: 2.5rem; margin-bottom: 10px; font-weight: 300; }"
        ".header p { opacity: 0.9; font-size: 1.1rem; }"
        ".content { padding: 30px; }"
        ".status-section { background: #f8f9fa; border-radius: 8px; padding: 20px; margin-bottom: 30px; border-left: 4px solid #00A8FF; }"
        ".status-indicator { display: flex; align-items: center; gap: 10px; font-size: 1.1rem; margin-bottom: 10px; }"
        ".status-dot { width: 12px; height: 12px; border-radius: 50%; display: inline-block; }"
        ".status-saved { background: #28a745; }"
        ".status-not-saved { background: #dc3545; }"
        ".device-info { background: white; padding: 15px; border-radius: 6px; margin-top: 15px; border: 1px solid #e9ecef; }"
        ".section-title { font-size: 1.5rem; color: #333; margin-bottom: 20px; padding-bottom: 10px; border-bottom: 2px solid #00A8FF; }"
        ".pid-grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(350px, 1fr)); gap: 20px; margin-top: 20px; }"
        ".pid-card { background: white; border: 1px solid #e9ecef; border-radius: 8px; padding: 20px; transition: all 0.3s ease; position: relative; }"
        ".pid-card:hover { transform: translateY(-2px); box-shadow: 0 5px 15px rgba(0,0,0,0.1); border-color: #00A8FF; }"
        ".pid-card.custom { border-left: 4px solid #ff6b35; }"
        ".pid-card.standard { border-left: 4px solid #00A8FF; }"
        ".pid-name { font-weight: 600; color: #333; margin-bottom: 5px; font-size: 1.1rem; }"
        ".pid-code { font-family: 'Courier New', monospace; background: #f8f9fa; padding: 2px 6px; border-radius: 3px; font-size: 0.85rem; color: #666; }"
        ".pid-type-badge { position: absolute; top: 10px; right: 10px; padding: 4px 8px; border-radius: 12px; font-size: 0.7rem; font-weight: 600; text-transform: uppercase; }"
        ".badge-custom { background: #ff6b35; color: white; }"
        ".badge-standard { background: #00A8FF; color: white; }"
        ".config-row { display: flex; align-items: center; justify-content: space-between; margin-bottom: 10px; }"
        ".config-label { font-weight: 500; color: #555; min-width: 100px; }"
        ".config-input { flex: 1; margin-left: 15px; }"
        "select, input { width: 100%; padding: 8px 12px; border: 1px solid #ddd; border-radius: 4px; font-size: 0.9rem; transition: border-color 0.2s ease; }"
        "select:focus, input:focus { outline: none; border-color: #00A8FF; box-shadow: 0 0 0 2px rgba(0,168,255,0.1); }"
        ".action-buttons { display: flex; gap: 10px; margin-top: 30px; justify-content: center; }"
        ".btn { padding: 12px 24px; border: none; border-radius: 6px; font-size: 1rem; font-weight: 600; cursor: pointer; transition: all 0.2s ease; }"
        ".btn-primary { background: #00A8FF; color: white; }"
        ".btn-primary:hover { background: #0078D4; transform: translateY(-1px); }"
        ".btn-secondary { background: #6c757d; color: white; }"
        ".loading { text-align: center; padding: 40px; color: #666; }"
        ".spinner { border: 3px solid #f3f3f3; border-top: 3px solid #00A8FF; border-radius: 50%; width: 30px; height: 30px; animation: spin 1s linear infinite; margin: 0 auto 20px; }"
        "@keyframes spin { 0% { transform: rotate(0deg); } 100% { transform: rotate(360deg); } }"
        ".error-message { background: #f8d7da; color: #721c24; padding: 15px; border-radius: 6px; margin-bottom: 20px; border: 1px solid #f5c6cb; }"
        ".success-message { background: #d4edda; color: #155724; padding: 15px; border-radius: 6px; margin-bottom: 20px; border: 1px solid #c3e6cb; }"
        "@media (max-width: 768px) {"
        ".container { margin: 10px; border-radius: 8px; }"
        ".header { padding: 20px; }"
        ".header h1 { font-size: 2rem; }"
        ".content { padding: 20px; }"
        ".pid-grid { grid-template-columns: 1fr; gap: 15px; }"
        ".config-row { flex-direction: column; align-items: stretch; }"
        ".config-input { margin-left: 0; margin-top: 5px; }"
        "}"
        "</style>"
        "</head>"
        "<body>"
        "<div class=\"container\">"
        "<div class=\"header\">"
        "<h1>Konfiguracja OBD2</h1>"
        "<p>Skonfiguruj ustawienia swojego urządzenia OBD2 i opcje wyświetlania PID</p>"
        "</div>"
        "<div class=\"content\">"
        "<div id=\"app\"></div>"
        "</div>"
        "</div>"
        "<script>"
        "class ConfigApp {"
        "constructor() {"
        "this.state = { loading: true, error: null, success: null, data: null, saving: false };"
        "this.init();"
        "}"
        "async init() { await this.loadData(); }"
        "async loadData() {"
        "try {"
        "const [statusResponse, pidsResponse] = await Promise.all(["
        "fetch('/api/config/status'),"
        "fetch('/api/supported-pids')"
        "]);"
        "if (!statusResponse.ok || !pidsResponse.ok) throw new Error('Failed to load data');"
        "const statusData = await statusResponse.json();"
        "const pidsData = await pidsResponse.json();"
        "this.state.data = { ...statusData, supportedPids: pidsData.pids, totalSupported: pidsData.totalSupported };"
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
        "this.state.saving = false;"
        "this.render();"
        "setTimeout(() => { this.state.success = null; this.state.error = null; this.render(); }, 5000);"
        "} catch (error) {"
        "console.error('Save error:', error);"
        "this.state.error = 'Failed to save configuration: ' + error.message;"
        "this.state.saving = false;"
        "this.render();"
        "}"
        "}"
        "updatePidDisplayType(pidId, displayType) {"
        "const pid = this.state.data.supportedPids.find(p => p.id === pidId);"
        "if (pid) { pid.displayType = displayType; }"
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
        "html += this.renderDeviceStatus() + this.renderPidConfiguration() + this.renderActionButtons();"
        "app.innerHTML = html;"
        "this.bindEvents();"
        "}"
        "renderDeviceStatus() {"
        "const { deviceConfigSaved, deviceInfo } = this.state.data;"
        "let html = `<div class=\"status-section\"><h2 class=\"section-title\">Device Status</h2>`;"
        "html += `<div class=\"status-indicator\"><span class=\"status-dot ${deviceConfigSaved ? 'status-saved' : 'status-not-saved'}\"></span>`;"
        "html += `<strong>Configuration: ${deviceConfigSaved ? 'SAVED' : 'NOT SAVED'}</strong></div>`;"
        "if (deviceConfigSaved && deviceInfo) {"
        "html += `<div class=\"device-info\"><h4>Connected Device Information</h4>`;"
        "html += `<p><strong>Name:</strong> ${deviceInfo.name || 'Unknown'}</p>`;"
        "html += `<p><strong>Address:</strong> ${deviceInfo.address || 'Unknown'}</p>`;"
        "html += `<p><strong>Service UUID:</strong> ${deviceInfo.serviceUuid || 'Unknown'}</p>`;"
        "html += `</div>`;"
        "} else {"
        "html += '<p>No device configuration found. Please connect and configure a device first.</p>';"
        "}"
        "html += '</div>';"
        "return html;"
        "}"
        "renderPidConfiguration() {"
        "const supportedPids = this.state.data.supportedPids || [];"
        "const totalSupported = this.state.data.totalSupported || supportedPids.length;"
        "if (supportedPids.length === 0) {"
        "return `<div class=\"section-title\">Supported PIDs</div><p>No supported PIDs found. Please ensure your OBD2 device is connected and run PID discovery.</p>`;"
        "}"
        "let html = `<div><h2 class=\"section-title\">PID Configuration (${totalSupported} supported)</h2>`;"
        "html += '<div class=\"pid-grid\">';"
        "supportedPids.forEach(pid => {"
        "html += `<div class=\"pid-card ${pid.isCustom ? 'custom' : 'standard'}\">`;"
        "html += `<div class=\"pid-type-badge ${pid.isCustom ? 'badge-custom' : 'badge-standard'}\">${pid.isCustom ? 'Custom' : 'Standard'}</div>`;"
        "html += `<div class=\"pid-name\">${pid.name}</div>`;"
        "html += `<div class=\"pid-code\">${pid.requestPid} → ${pid.responsePid}</div>`;"
        "html += `<div class=\"config-row\"><label class=\"config-label\">Display:</label>`;"
        "html += `<div class=\"config-input\"><input type=\"bool\" class=\"config-label\">Display:</label>`;"
        "html += `<div class=\"config-input\"><select data-pid=\"${pid.id}\" data-field=\"displayType\">`;"
        "['','gauge', 'numeric', 'bar'].forEach(type => {"
        "html += `<option value=\"${type}\" ${pid.displayType === type ? 'selected' : ''}>${type.charAt(0).toUpperCase() + type.slice(1)}</option>`;"
        "});"
        "html += '</select></div></div>';"
        "html += `<div class=\"config-row\"><label class=\"config-label\">Unit:</label>`;"
        "html += `<div class=\"config-input\"><input type=\"text\" value=\"${pid.unit}\" readonly></div></div>`;"
        "html += '</div>';"
        "});"
        "html += '</div></div>';"
        "return html;"
        "}"
        "renderActionButtons() {"
        "return `<div class=\"action-buttons\">`+"
        "`<button class=\"btn btn-secondary\" onclick=\"configApp.loadData()\">Refresh</button>`+"
        "`<button class=\"btn btn-primary\" onclick=\"configApp.saveConfiguration()\" ${this.state.saving ? 'disabled' : ''}>`+"
        "`${this.state.saving ? 'Saving...' : 'Save Configuration'}</button></div>`;"
        "}"
        "bindEvents() {"
        "document.querySelectorAll('select[data-pid]').forEach(select => {"
        "select.addEventListener('change', (e) => {"
        "const pidId = e.target.getAttribute('data-pid');"
        "const field = e.target.getAttribute('data-field');"
        "if (field === 'displayType') {"
        "this.updatePidDisplayType(pidId, e.target.value);"
        "}"
        "});"
        "});"
        "}"
        "}"
        "const configApp = new ConfigApp();"
        "</script>"
        "</body>"
        "</html>";
    
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache, no-store, must-revalidate");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Expires", "0");
    
    esp_err_t ret = httpd_resp_send(req, html_content, strlen(html_content));
    
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Configuration page served successfully");
    } else {
        ESP_LOGE(TAG, "❌ Failed to send response: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief API endpoint to get configuration status
 */
static esp_err_t api_config_status_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: configuration status");
    
    cJSON *json = cJSON_CreateObject();
    if (!json) {
        ESP_LOGE(TAG, "❌ Failed to create JSON object");
        httpd_resp_send_500(req);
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
        httpd_resp_send_500(req);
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
 * @brief API endpoint to get supported PIDs - uses only your implemented functions
 */
static esp_err_t api_supported_pids_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: supported PIDs");
    
    cJSON *json = cJSON_CreateObject();
    if (!json) {
        ESP_LOGE(TAG, "❌ Failed to create main JSON object");
        httpd_resp_send_500(req);
        return ESP_ERR_NO_MEM;
    }
    
    cJSON *pids_array = cJSON_CreateArray();
    if (!pids_array) {
        ESP_LOGE(TAG, "❌ Failed to create PIDs array");
        cJSON_Delete(json);
        httpd_resp_send_500(req);
        return ESP_ERR_NO_MEM;
    }
    
    // Get counts
    size_t total_count = obd2_get_pid_count();
    size_t supported_count = 0;
    size_t processed_count = 0;
    
    ESP_LOGI(TAG, "Processing %zu total PIDs", total_count);
    
    // Iterate through all PIDs and include only supported ones
    for (size_t i = 0; i < total_count; i++) {
        // Check if supported - ONLY SUPPORTED PIDS ARE INCLUDED
        // if (!obd2_is_pid_supported(i)) {
        //     continue;
        // }
        
        supported_count++;
        
        // Get basic information using your functions
        const char* pid_name = obd2_get_pid_name(i);
        const char* pid_request = obd2_get_pid_request(i);
        const char* pid_response = obd2_get_pid_response(i);
        const char* pid_unit = obd2_get_pid_unit(i);
        
        if (!pid_name || !pid_request || !pid_response || !pid_unit) {
            ESP_LOGW(TAG, "⚠️ Skipping PID %zu - missing basic info", i);
            continue;
        }
        
        // Create PID object
        cJSON *pid_obj = cJSON_CreateObject();
        if (!pid_obj) {
            ESP_LOGW(TAG, "⚠️ Failed to create PID object for index %zu", i);
            continue;
        }
        
        // Add basic PID information
        cJSON_AddStringToObject(pid_obj, "id", pid_request);
        cJSON_AddStringToObject(pid_obj, "name", pid_name);
        cJSON_AddStringToObject(pid_obj, "unit", pid_unit);
        cJSON_AddStringToObject(pid_obj, "requestPid", pid_request);
        cJSON_AddStringToObject(pid_obj, "responsePid", pid_response);
        cJSON_AddBoolToObject(pid_obj, "supported", true);
        
        // Check if custom using your function
        bool is_custom = obd2_is_pid_custom(i);
        cJSON_AddBoolToObject(pid_obj, "isCustom", is_custom);
        
        // Add default display configuration (basic defaults)
        cJSON_AddStringToObject(pid_obj, "display", false);
        cJSON_AddStringToObject(pid_obj, "displayType", "");
        cJSON_AddBoolToObject(pid_obj, "enabled", true);
        cJSON_AddNumberToObject(pid_obj, "minValue", 0.0);
        cJSON_AddNumberToObject(pid_obj, "maxValue", 100.0);
        cJSON_AddNumberToObject(pid_obj, "decimalPlaces", 1);
        
        // Add to array
        cJSON_AddItemToArray(pids_array, pid_obj);
        processed_count++;
        
        // Memory check every 10 PIDs
        if (processed_count % 10 == 0) {
            size_t free_heap = esp_get_free_heap_size();
            if (free_heap < 40000) { // Less than 40KB free
                ESP_LOGW(TAG, "⚠️ Low memory (%zu bytes), stopping at %zu PIDs", free_heap, processed_count);
                break;
            }
        }
    }
    
    // Add to main JSON
    cJSON_AddItemToObject(json, "pids", pids_array);
    cJSON_AddNumberToObject(json, "totalSupported", supported_count);
    cJSON_AddNumberToObject(json, "totalAvailable", total_count);
    cJSON_AddNumberToObject(json, "processed", processed_count);
    
    ESP_LOGI(TAG, "✅ JSON created: %zu supported PIDs, %zu processed", supported_count, processed_count);
    
    // Convert to string
    char *json_string = cJSON_Print(json);
    cJSON_Delete(json);
    
    if (!json_string) {
        ESP_LOGE(TAG, "❌ Failed to serialize JSON");
        httpd_resp_send_500(req);
        return ESP_ERR_NO_MEM;
    }
    
    ESP_LOGI(TAG, "📤 Sending JSON response (%zu bytes)", strlen(json_string));
    
    // Send response
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✅ Supported PIDs sent successfully (%zu supported)", supported_count);
    } else {
        ESP_LOGE(TAG, "❌ Failed to send response: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief API endpoint to save configuration - basic implementation
 */
static esp_err_t api_save_config_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: save configuration");
    
    // Get content length
    size_t recv_size = req->content_len;
    if (recv_size == 0 || recv_size > 8192) { // 8KB limit
        ESP_LOGE(TAG, "❌ Invalid content length: %zu", recv_size);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad Request");
        return ESP_ERR_INVALID_SIZE;
    }
    
    // Allocate buffer for request body
    char *content = malloc(recv_size + 1);
    if (!content) {
        ESP_LOGE(TAG, "❌ Failed to allocate memory for request body");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Internal Server Error");
        return ESP_ERR_NO_MEM;
    }
    
    // Receive request body
    int received = httpd_req_recv(req, content, recv_size);
    if (received <= 0) {
        ESP_LOGE(TAG, "❌ Failed to receive request body");
        free(content);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad Request");
        return ESP_ERR_INVALID_STATE;
    }
    
    content[received] = '\0';
    ESP_LOGI(TAG, "📥 Received configuration data (%d bytes)", received);
    
    // Parse JSON (basic validation)
    cJSON *json = cJSON_Parse(content);
    free(content);
    
    if (!json) {
        ESP_LOGE(TAG, "❌ Failed to parse JSON configuration");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad Request");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Basic processing - count PIDs received
    int configs_processed = 0;
    if (cJSON_IsArray(json)) {
        configs_processed = cJSON_GetArraySize(json);
        ESP_LOGI(TAG, "📊 Received configuration for %d PIDs", configs_processed);
        
        // TODO: Here you would implement actual saving logic
        // For now, we just log that we received the data
        
        cJSON *pid_config = NULL;
        int index = 0;
        cJSON_ArrayForEach(pid_config, json) {
            if (index >= 5) break; // Only log first 5 for brevity
            
            cJSON *id = cJSON_GetObjectItem(pid_config, "id");
            cJSON *display_type = cJSON_GetObjectItem(pid_config, "displayType");
            
            if (cJSON_IsString(id) && cJSON_IsString(display_type)) {
                ESP_LOGI(TAG, "  PID %s: display type = %s", 
                         id->valuestring, display_type->valuestring);
            }
            index++;
        }
        if (configs_processed > 5) {
            ESP_LOGI(TAG, "  ... and %d more PIDs", configs_processed - 5);
        }
    }
    
    cJSON_Delete(json);
    
    // Prepare success response
    cJSON *response = cJSON_CreateObject();
    if (!response) {
        httpd_resp_send_500(req);
        return ESP_ERR_NO_MEM;
    }
    
    cJSON_AddBoolToObject(response, "success", true);
    cJSON_AddStringToObject(response, "message", "Configuration received successfully");
    cJSON_AddNumberToObject(response, "processed", configs_processed);
    cJSON_AddNumberToObject(response, "timestamp", esp_timer_get_time() / 1000);
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        httpd_resp_send_500(req);
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_status(req, "200 OK");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    ESP_LOGI(TAG, "✅ Configuration save response sent");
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
    
    ESP_LOGI(TAG, "🌐 Starting web server...");
    
    // Check memory before starting
    size_t free_heap = esp_get_free_heap_size();
    ESP_LOGI(TAG, "💾 Free heap before start: %zu bytes", free_heap);
    
    if (free_heap < 100000) {
        ESP_LOGW(TAG, "⚠️ Low memory detected - web server may have issues");
    }
    
    // Conservative configuration for reliable operation
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = HTTP_PORT;
    config.max_open_sockets = 3;        // Conservative: 1 server + 2 clients max
    config.max_uri_handlers = 6;        // Just what we need
    config.max_resp_headers = 6;
    config.lru_purge_enable = true;
    config.stack_size = 10240;          // 10KB - sufficient for our operations
    config.recv_wait_timeout = 10;
    config.send_wait_timeout = 10;
    
    // Start the HTTP server
    esp_err_t ret = httpd_start(&http_server, &config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to start HTTP server: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Register URI handlers
    httpd_uri_t handlers[] = {
        {
            .uri = "/",
            .method = HTTP_GET,
            .handler = config_page_handler,
            .user_ctx = NULL
        },
        {
            .uri = "/api/config/status",
            .method = HTTP_GET,
            .handler = api_config_status_handler,
            .user_ctx = NULL
        },
        {
            .uri = "/api/supported-pids",
            .method = HTTP_GET,
            .handler = api_supported_pids_handler,
            .user_ctx = NULL
        },
        {
            .uri = "/api/config/save",
            .method = HTTP_POST,
            .handler = api_save_config_handler,
            .user_ctx = NULL
        }
    };
    
    for (size_t i = 0; i < sizeof(handlers) / sizeof(handlers[0]); i++) {
        ret = httpd_register_uri_handler(http_server, &handlers[i]);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "❌ Failed to register URI handler %s: %s", 
                     handlers[i].uri, esp_err_to_name(ret));
            httpd_stop(http_server);
            http_server = NULL;
            return ret;
        }
    }
    
    server_running = true;
    ESP_LOGI(TAG, "✅ Web server started successfully");
    ESP_LOGI(TAG, "   🔗 Access at: http://%s/", DEFAULT_AP_IP);
    ESP_LOGI(TAG, "   📊 Configuration:");
    ESP_LOGI(TAG, "     - Max sockets: %d", config.max_open_sockets);
    ESP_LOGI(TAG, "     - Max handlers: %d", config.max_uri_handlers);
    ESP_LOGI(TAG, "     - Stack size: %d KB", config.stack_size / 1024);
    ESP_LOGI(TAG, "   📡 API endpoints registered:");
    ESP_LOGI(TAG, "     - GET  / (configuration page)");
    ESP_LOGI(TAG, "     - GET  /api/config/status");
    ESP_LOGI(TAG, "     - GET  /api/supported-pids");
    ESP_LOGI(TAG, "     - POST /api/config/save");
    ESP_LOGI(TAG, "   💾 Free heap after start: %ld bytes", esp_get_free_heap_size());
    
    return ESP_OK;
}

esp_err_t web_server_stop(void) {
    if (!server_running || !http_server) {
        ESP_LOGW(TAG, "⚠️ Web server not running");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "🛑 Stopping web server...");
    
    esp_err_t ret = httpd_stop(http_server);
    if (ret == ESP_OK) {
        http_server = NULL;
        server_running = false;
        ESP_LOGI(TAG, "✅ Web server stopped successfully");
        ESP_LOGI(TAG, "   💾 Free heap after stop: %ld bytes", esp_get_free_heap_size());
    } else {
        ESP_LOGE(TAG, "❌ Failed to stop web server: %s", esp_err_to_name(ret));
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
    
    int ret = snprintf(url_buffer, buffer_size, "http://%s/", DEFAULT_AP_IP);
    
    if (ret < 0 || (size_t)ret >= buffer_size) {
        ESP_LOGE(TAG, "❌ URL buffer too small");
        return ESP_ERR_INVALID_SIZE;
    }
    
    return ESP_OK;
}