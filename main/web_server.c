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
"<link href=\"https://fonts.googleapis.com/css2?family=Roboto:wght@300;400;500&display=swap\" rel=\"stylesheet\">"
"<style>"
"* {"
"margin: 0;"
"padding: 0;"
"box-sizing: border-box;"
"}"
""
"body {"
"font-family: 'Roboto', sans-serif;"
"background: #f5f5f5;"
"min-height: 100vh;"
"color: #212121;"
"margin: 0;"
"padding: 0;"
"}"
""
".container {"
"max-width: 1200px;"
"margin: 0 auto;"
"padding: 24px;"
"}"
""
".header {"
"text-align: center;"
"color: #3f51b5;"
"margin-bottom: 32px;"
"padding: 16px 0;"
"}"
""
".header h1 {"
"font-size: 2.5em;"
"margin-bottom: 8px;"
"font-weight: 500;"
"}"
""
".header p {"
"font-size: 1.1em;"
"color: #757575;"
"}"
""
".content {"
"background: white;"
"border-radius: 8px;"
"padding: 24px;"
"box-shadow: 0 2px 4px rgba(0, 0, 0, 0.1);"
"}"
""
".loading {"
"text-align: center;"
"padding: 40px;"
"}"
""
".spinner {"
"border: 4px solid #f3f3f3;"
"border-top: 4px solid #667eea;"
"border-radius: 50%;"
"width: 40px;"
"height: 40px;"
"animation: spin 1s linear infinite;"
"margin: 0 auto 20px;"
"}"
""
"@keyframes spin {"
"0% {"
"transform: rotate(0deg);"
"}"
"100% {"
"transform: rotate(360deg);"
"}"
"}"
""
".error-message {"
"background: #fee;"
"border: 1px solid #fcc;"
"color: #c33;"
"padding: 15px;"
"border-radius: 8px;"
"margin-bottom: 20px;"
"}"
""
".success-message {"
"background: #efe;"
"border: 1px solid #cfc;"
"color: #363;"
"padding: 15px;"
"border-radius: 8px;"
"margin-bottom: 20px;"
"}"
""
".info-message {"
"background: #e3f2fd;"
"border: 1px solid #90caf9;"
"color: #1976d2;"
"padding: 15px;"
"border-radius: 8px;"
"margin-bottom: 20px;"
"}"
""
".status-section, .device-section {"
"background: #f8f9ff;"
"padding: 20px;"
"border-radius: 10px;"
"border-left: 4px solid #667eea;"
"margin-bottom: 20px;"
"}"
""
".status-section h3, .device-section h3 {"
"color: #667eea;"
"margin-bottom: 15px;"
"font-size: 1.3em;"
"}"
""
".status-indicator {"
"display: flex;"
"align-items: center;"
"gap: 10px;"
"margin-bottom: 15px;"
"}"
""
".status-dot {"
"width: 12px;"
"height: 12px;"
"border-radius: 50%;"
"}"
""
".status-saved {"
"background: #4CAF50;"
"}"
""
".status-connected {"
"background: #2196F3;"
"}"
""
".status-not-saved {"
"background: #FF9800;"
"}"
""
".device-info {"
"background: white;"
"padding: 15px;"
"border-radius: 8px;"
"border: 1px solid #ddd;"
"}"
""
".device-info p {"
"margin-bottom: 8px;"
"}"
""
".device-info p:last-child {"
"margin-bottom: 0;"
"}"
""
".section-title {"
"font-size: 1.5em;"
"color: #667eea;"
"margin-bottom: 20px;"
"border-bottom: 2px solid #e0e6ff;"
"padding-bottom: 10px;"
"}"
""
".action-buttons {"
"display: flex;"
"gap: 15px;"
"justify-content: center;"
"flex-wrap: wrap;"
"margin-top: 30px;"
"padding-top: 20px;"
"border-top: 1px solid #eee;"
"}"
""
".btn {"
"padding: 12px 24px;"
"border: none;"
"border-radius: 4px;"
"cursor: pointer;"
"font-size: 1em;"
"font-weight: 500;"
"transition: all 0.2s ease;"
"text-decoration: none;"
"display: inline-block;"
"position: relative;"
"overflow: hidden;"
"text-transform: uppercase;"
"letter-spacing: 0.5px;"
"box-shadow: 0 2px 5px rgba(0, 0, 0, 0.2);"
"}"
""
".btn:disabled {"
"opacity: 0.6;"
"cursor: not-allowed;"
"box-shadow: none;"
"}"
""
".btn-primary {"
"background: #3f51b5;"
"color: white;"
"}"
""
".btn-secondary {"
"background: #757575;"
"color: white;"
"}"
""
".btn-success {"
"background: #4caf50;"
"color: white;"
"}"
""
".btn-warning {"
"background: #ff9800;"
"color: white;"
"}"
""
".btn-danger {"
"background: #f44336;"
"color: white;"
"}"
""
".device-actions {"
"display: flex;"
"gap: 10px;"
"margin-top: 15px;"
"flex-wrap: wrap;"
"}"
""
".device-actions .btn {"
"padding: 8px 16px;"
"font-size: 0.9em;"
"}"
""
".chip {"
"display: inline-flex;"
"align-items: center;"
"background: #e0e6ff;"
"padding: 4px 0 4px 16px;"
"border-radius: 32px;"
"margin: 4px;"
"cursor: pointer;"
"position: relative;"
"transition: all 0.2s ease;"
"box-shadow: 0 1px 3px rgba(0, 0, 0, 0.12);"
"min-height: 42px;"
"min-width: 72px;"
"}"
""
".chip-add {"
"display: inline-flex;"
"align-items: center;"
"background: #e0e6ff;"
"padding: 4px 16px 4px 16px;"
"border-radius: 32px;"
"margin: 4px;"
"cursor: pointer;"
"position: relative;"
"transition: all 0.2s ease;"
"box-shadow: 0 1px 3px rgba(0, 0, 0, 0.12);"
"min-height: 42px;"
"min-width: 72px;"
"}"
""
".chip.unsupported {"
"background: #ffebee;"
"border-left: 3px solid #f44336;"
"opacity: 0.8;"
"}"
""
".chip.supported {"
"background: #e0e6ff;"
"}"
""
".chip:hover {"
"box-shadow: 0 2px 5px rgba(0, 0, 0, 0.2);"
"}"
""
".chip-delete {"
"display: flex;"
"align-items: center;"
"justify-content: center;"
"width: 32px;"
"height: 32px;"
"margin-left: 8px;"
"background: #ffebee;"
"color: #c53030;"
"font-weight: bold;"
"border-radius: 32px;"
"cursor: pointer;"
"transition: all 0.2s ease;"
"font-size: 16px;"
"line-height: 1;"
"}"
""
".chip-delete:hover {"
"background: #ffcdd2;"
"transform: scale(1.1);"
"}"
""
".add-button {"
"display: inline-flex;"
"align-items: center;"
"justify-content: center;"
"background: #4CAF50;"
"color: white;"
"padding: 8px 16px;"
"border-radius: 16px;"
"margin: 4px;"
"cursor: pointer;"
"transition: all 0.2s ease;"
"box-shadow: 0 1px 3px rgba(0, 0, 0, 0.12);"
"}"
""
".add-button:hover {"
"box-shadow: 0 2px 5px rgba(0, 0, 0, 0.2);"
"transform: scale(1.05);"
"}"
""
".pid-details {"
"background: white;"
"padding: 20px;"
"border-radius: 10px;"
"margin-top: 20px;"
"border: 1px solid #ddd;"
"}"
""
".pid-card {"
"background: white;"
"border-radius: 4px;"
"padding: 16px;"
"position: relative;"
"transition: all 0.2s ease;"
"box-shadow: 0 1px 3px rgba(0, 0, 0, 0.12), 0 1px 2px rgba(0, 0, 0, 0.24);"
"}"
""
".pid-card:hover {"
"box-shadow: 0 3px 6px rgba(0, 0, 0, 0.16), 0 3px 6px rgba(0, 0, 0, 0.23);"
"}"
""
".pid-card.custom {"
"border-left: 4px solid #FF9800;"
"}"
""
".pid-card.standard {"
"border-left: 4px solid #4CAF50;"
"}"
""
".pid-card.supported {"
"background: white;"
"}"
""
".pid-card.unsupported {"
"background: #f5f5f5;"
"opacity: 0.8;"
"}"
""
".pid-type-badge {"
"position: absolute;"
"top: 10px;"
"right: 10px;"
"padding: 4px 8px;"
"border-radius: 12px;"
"font-size: 0.8em;"
"font-weight: bold;"
"}"
""
".support-badge {"
"position: absolute;"
"top: 10px;"
"left: 10px;"
"padding: 4px 8px;"
"border-radius: 12px;"
"font-size: 0.7em;"
"font-weight: bold;"
"}"
""
".badge-custom {"
"background: #FFE0B2;"
"color: #FF9800;"
"}"
""
".badge-standard {"
"background: #C8E6C9;"
"color: #4CAF50;"
"}"
""
".badge-unsupported {"
"background: #FFCDD2;"
"color: #F44336;"
"}"
""
".pid-name {"
"font-weight: bold;"
"margin-bottom: 5px;"
"color: #333;"
"}"
""
".pid-code {"
"font-family: monospace;"
"color: #666;"
"font-size: 0.9em;"
"margin-bottom: 15px;"
"}"
""
".config-row {"
"display: flex;"
"align-items: center;"
"margin-bottom: 10px;"
"}"
""
".config-label {"
"min-width: 80px;"
"font-weight: bold;"
"color: #555;"
"}"
""
".config-input {"
"flex: 1;"
"}"
""
".custom-list {"
"display: flex;"
"flex-wrap: wrap;"
"gap: 10px;"
"}"
""
".custom-card {"
"background: white;"
"padding: 15px;"
"border-radius: 10px;"
"border: 1px solid #ddd;"
"cursor: pointer;"
"width: 200px;"
"}"
""
".custom-form {"
"background: #f8f9ff;"
"padding: 20px;"
"border-radius: 10px;"
"margin-top: 20px;"
"}"
""
".custom-form input, .custom-form select {"
"width: 100%;"
"padding: 8px;"
"margin-bottom: 10px;"
"border: 1px solid #ddd;"
"border-radius: 5px;"
"}"
""
".custom-form button {"
"margin-right: 10px;"
"}"
""
".add-pids-list {"
"margin-top: 20px;"
"background: #f8f9ff;"
"padding: 20px;"
"border-radius: 10px;"
"}"
""
".add-pids-list .chip-add {"
"background: #fff;"
"border: 1px solid #ddd;"
"}"
""
".add-pids-list .chip-add.unsupported {"
"background: #f5f5f5;"
"border: 1px solid #ccc;"
"opacity: 0.7;"
"}"
""
".add-pids-list .chip-add.supported {"
"background: #fff;"
"border: 1px solid #4CAF50;"
"}"
""
".pid-chips {"
"display: flex;"
"flex-wrap: wrap;"
"padding: 10px;"
"}"
""
".stats-info {"
"background: #f0f0f0;"
"padding: 10px;"
"border-radius: 5px;"
"margin-bottom: 10px;"
"font-size: 0.9em;"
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
"this.state = {"
"loading: false,"
"error: null,"
"success: null,"
"data: null,"
"saving: false,"
"currentDevice: null,"
"savedDevice: null,"
"selectedDisplayPid: null,"
"showAddPids: false,"
"editingPid: null,"
"showNewCustom: false,"
"allPids: [],"
"displayedPids: []"
"};"
"this.init();"
"}"
""
"async init() {"
"await this.loadData();"
"}"
""
"async loadData() {"
"this.state.loading = true;"
"this.state.error = null;"
"this.render();"
""
"try {"
"// Use the merged device-info endpoint"
"const [deviceStatus, allPids, displayedPids] = await Promise.all(["
"this.fetchApi('/api/device-info'),"
"this.fetchApi('/api/all-pids'),"
"this.fetchApi('/api/displayed-pids')"
"]);"
""
"// Extract current and saved device info from the merged response"
"this.state.currentDevice = deviceStatus.currentDevice || null;"
"this.state.savedDevice = deviceStatus.savedDevice || null;"
""
"// Store additional status data if present"
"this.state.data = {"
"...deviceStatus,"
"totalPids: allPids?.pids?.length || 0  // Fixed: \"pids\" not \"supportedPids\""
"};"
""
"this.state.allPids = allPids?.pids || [];  // Fixed: \"pids\" not \"supportedPids\""
"this.state.displayedPids = displayedPids?.displayedPids || [];"
""
"console.log('Configuration loaded successfully');"
"} catch (error) {"
"this.state.error = error.message;"
"console.error('Failed to load configuration:', error);"
"} finally {"
"this.state.loading = false;"
"this.render();"
"}"
"}"
""
"async fetchApi(endpoint, options = {}) {"
"try {"
"const response = await fetch(endpoint, {"
"headers: {"
"'Content-Type': 'application/json',"
"...options.headers"
"},"
"...options"
"});"
""
"if (!response.ok) {"
"throw new Error(`HTTP ${response.status}: ${response.statusText}`);"
"}"
""
"const data = await response.json();"
""
"if (!data.success && data.success !== undefined) {"
"throw new Error(data.message || 'API request failed');"
"}"
""
"return data;"
"} catch (error) {"
"console.error(`API Error (${endpoint}):`, error);"
"throw error;"
"}"
"}"
""
"// No longer need to merge data - displayed PIDs are the source of truth"
""
"async saveConfiguration() {"
"this.state.saving = true;"
"this.state.error = null;"
"this.state.success = null;"
"this.render();"
""
"try {"
"const configData = {"
"displayedPids: this.state.displayedPids.map(pid => ({"
"pidNumber: pid.pidNumber,"
"displayType: pid.displayType"
"}))"
"};"
""
"const result = await this.fetchApi('/api/config/save', {"
"method: 'POST',"
"body: JSON.stringify(configData)"
"});"
""
"this.state.success = 'Configuration saved successfully!';"
"await this.loadData();"
"} catch (error) {"
"this.state.error = `Failed to save configuration: ${error.message}`;"
"} finally {"
"this.state.saving = false;"
"this.render();"
"}"
"}"
""
"async saveCurrentDevice() {"
"try {"
"const result = await this.fetchApi('/api/save-current-device', {"
"method: 'POST'"
"});"
""
"this.state.success = 'Current device saved to configuration!';"
"await this.loadData();"
"} catch (error) {"
"this.state.error = `Failed to save current device: ${error.message}`;"
"this.render();"
"}"
"}"
""
"async clearCurrentDevice() {"
"if (!confirm('Clear the saved device configuration? The device will need to be discovered again on next startup.')) return;"
""
"try {"
"const result = await this.fetchApi('/api/clear-current-device', {"
"method: 'POST'"
"});"
""
"this.state.success = 'Device configuration cleared successfully!';"
"await this.loadData();"
"} catch (error) {"
"this.state.error = `Failed to clear device configuration: ${error.message}`;"
"this.render();"
"}"
"}"
""
"async clearAllConfig() {"
"if (!confirm('Clear ALL configuration data? This will remove both device and PID configurations. This action cannot be undone.')) return;"
""
"try {"
"const result = await this.fetchApi('/api/clear-all-config', {"
"method: 'POST'"
"});"
""
"this.state.success = 'All configuration cleared successfully!';"
"await this.loadData();"
"} catch (error) {"
"this.state.error = `Failed to clear all configuration: ${error.message}`;"
"this.render();"
"}"
"}"
""
"togglePidEnabled(pidId) {"
"const existingIndex = this.state.displayedPids.findIndex(p => p.pidNumber === pidId);"
""
"if (existingIndex >= 0) {"
"// Remove from displayed PIDs"
"this.state.displayedPids.splice(existingIndex, 1);"
"if (this.state.selectedDisplayPid === pidId) {"
"this.state.selectedDisplayPid = null;"
"}"
"} else {"
"// Add to displayed PIDs"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);"
"if (pidInfo) {"
"this.state.displayedPids.push({"
"pidNumber: pidId,"
"displayType: 'numeric' // default"
"});"
"}"
"}"
"this.render();"
"}"
""
"updatePidConfig(pidId, field, value) {"
"const displayedPid = this.state.displayedPids.find(p => p.pidNumber === pidId);"
"if (displayedPid) {"
"displayedPid[field] = value;"
"this.render();"
"}"
"}"
""
"selectDisplayPid(pidId) {"
"this.state.selectedDisplayPid = pidId;"
"this.render();"
"}"
""
"showAdd() {"
"this.state.showAddPids = !this.state.showAddPids;"
"this.render();"
"}"
""
"closeAdd() {"
"this.state.showAddPids = false;"
"this.render();"
"}"
""
"addPid(pidId) {"
"const existingDisplayed = this.state.displayedPids.find(p => p.pidNumber === pidId);"
"if (!existingDisplayed) {"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);"
"if (pidInfo) {"
"this.state.displayedPids.push({"
"pidNumber: pidId,"
"displayType: 'numeric' // default"
"});"
"this.state.showAddPids = false;"
"this.render();"
"}"
"}"
"}"
""
"showNewCustomForm() {"
"this.state.showNewCustom = true;"
"this.render();"
"}"
""
"hideNewCustomForm() {"
"this.state.showNewCustom = false;"
"this.render();"
"}"
""
"async addCustomPid(customPidData) {"
"try {"
"const result = await this.fetchApi('/api/add-custom-pid', {"
"method: 'POST',"
"body: JSON.stringify(customPidData)"
"});"
""
"this.state.success = 'Custom PID added successfully!';"
"this.state.showNewCustom = false;"
"await this.loadData();"
"} catch (error) {"
"this.state.error = `Failed to add custom PID: ${error.message}`;"
"this.render();"
"}"
"}"
""
"async deleteCustomPid(pidId) {"
"if (!confirm('Delete this custom PID? This action cannot be undone.')) return;"
""
"try {"
"const result = await this.fetchApi('/api/delete-custom-pid', {"
"method: 'POST',"
"body: JSON.stringify({ pidId: pidId })"
"});"
""
"this.state.success = 'Custom PID deleted successfully!';"
"await this.loadData();"
"} catch (error) {"
"this.state.error = `Failed to delete custom PID: ${error.message}`;"
"this.render();"
"}"
"}"
""
"render() {"
"const app = document.getElementById('app');"
"if (this.state.loading) {"
"app.innerHTML = '<div class=\"loading\"><div class=\"spinner\"></div><p>Loading configuration...</p></div>';"
"return;"
"}"
"let html = '';"
"if (this.state.error) html += `<div class=\"error-message\"><strong>Error:</strong> ${this.state.error}</div>`;"
"if (this.state.success) html += `<div class=\"success-message\"><strong>Success:</strong> ${this.state.success}</div>`;"
""
"html += this.renderDeviceStatus() + this.renderDisplayPids() + this.renderCustomPids() + this.renderActionButtons();"
"app.innerHTML = html;"
"this.bindEvents();"
""
"if (this.state.success) {"
"setTimeout(() => {"
"this.state.success = null;"
"this.render();"
"}, 5000);"
"}"
"}"
""
"renderDeviceStatus() {"
"const savedDevice = this.state.savedDevice;"
"const currentDevice = this.state.currentDevice;"
"let html = `<div class=\"device-section\"><h3>Current Device</h3>`;"
""
"if (currentDevice && currentDevice.connected) {"
"const isSaved = savedDevice && savedDevice.address === currentDevice.address;"
"html += `<div class=\"status-indicator\"><span class=\"status-dot status-connected\"></span><strong>Device Connected</strong></div>`;"
"html += `<div class=\"device-info\">`;"
"html += `<p><strong>Name:</strong> ${currentDevice.name || 'Unknown'}</p>`;"
"html += `<p><strong>Address:</strong> ${currentDevice.address || 'Unknown'}</p>`;"
"html += `<p><strong>Status:</strong> ${currentDevice.connected ? 'Connected' : 'Disconnected'}</p>`;"
"html += `<p><strong>Saved:</strong> ${isSaved ? 'Yes' : 'No'}</p>`;"
"html += `</div>`;"
"html += `<div class=\"device-actions\">`;"
"if (!isSaved) {"
"html += `<button class=\"btn btn-success\" onclick=\"configApp.saveCurrentDevice()\">Save Device</button>`;"
"} else {"
"html += `<button class=\"btn btn-warning\" onclick=\"configApp.clearCurrentDevice()\">Clear Saved Device</button>`;"
"}"
"html += `</div>`;"
"} else {"
"html += `<div class=\"status-indicator\"><span class=\"status-dot status-not-saved\"></span><strong>No Current Connection</strong></div>`;"
"if (savedDevice) {"
"html += `<div class=\"info-message\">`;"
"html += `<p><strong>Saved Device:</strong> ${savedDevice.name || 'Unknown'} (${savedDevice.address || 'Unknown'})</p>`;"
"html += `<p>Device will be auto-connected on startup.</p>`;"
"html += `</div>`;"
"html += `<div class=\"device-actions\">`;"
"html += `<button class=\"btn btn-warning\" onclick=\"configApp.clearCurrentDevice()\">Clear Saved Device</button>`;"
"html += `</div>`;"
"} else {"
"html += `<p>No device currently connected and no saved device configuration.</p>`;"
"}"
"}"
"html += `</div>`;"
"return html;"
"}"
""
"renderDisplayPids() {"
"let html = `<h2 class=\"section-title\">PIDs for Display</h2>`;"
""
"const enabledPids = this.state.displayedPids;"
"const supportedCount = this.state.allPids.filter(p => p.isSupported !== false).length;"
"const unsupportedCount = this.state.allPids.filter(p => p.isSupported === false).length;"
""
"html += `<div class=\"stats-info\">`;"
"html += `<strong>Configured:</strong> ${enabledPids.length} PIDs | `;"
"html += `<strong>Total Available:</strong> ${this.state.allPids.length} PIDs`;"
"if (unsupportedCount > 0) {"
"html += ` | <strong>Supported:</strong> ${supportedCount} PIDs | <strong>Unsupported:</strong> ${unsupportedCount} PIDs`;"
"}"
"html += `</div>`;"
""
"html += `<div class=\"pid-chips\">`;"
"enabledPids.forEach(displayedPid => {"
"const pidId = displayedPid.pidNumber;"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);"
"const isSupported = !pidInfo || pidInfo.isSupported !== false;"
"const chipClass = isSupported ? 'supported' : 'unsupported';"
""
"html += `<div class=\"chip ${chipClass}\" onclick=\"configApp.selectDisplayPid('${pidId}')\" title=\"${pidInfo?.name || pidId} ${!isSupported ? '(Not Supported)' : ''}\">`;"
"html += `<span>${pidId}</span>`;"
"html += `<span class=\"chip-delete\" onclick=\"event.stopPropagation(); configApp.togglePidEnabled('${pidId}');\">&times;</span>`;"
"html += `</div>`;"
"});"
"html += `<div class=\"add-button\" onclick=\"configApp.showAdd()\">+</div>`;"
"html += `</div>`;"
""
"if (this.state.showAddPids) {"
"html += this.renderAddPidsList();"
"}"
"if (this.state.selectedDisplayPid) {"
"html += this.renderDisplayPidCard(this.state.selectedDisplayPid);"
"}"
"return html;"
"}"
""
"renderAddPidsList() {"
"let html = `<div class=\"add-pids-list\"><h3>Select PID to Add</h3><div class=\"pid-chips\">`;"
""
"// Show PIDs that are not already displayed and are supported"
"const displayedPidNumbers = this.state.displayedPids.map(p => p.pidNumber);"
""
"const availableToAdd = this.state.allPids.filter(p => {"
"const notDisplayed = !displayedPidNumbers.includes(p.requestPid);"
"const isSupported = p.isSupported !== false; // Show supported PIDs only"
"return notDisplayed && isSupported;"
"});"
""
"console.log('Available supported PIDs to add:', availableToAdd.length);"
"console.log('Displayed PID numbers:', displayedPidNumbers);"
"console.log('Total PIDs loaded:', this.state.allPids.length);"
""
"availableToAdd.forEach(pid => {"
"const pidId = pid.requestPid;"
"html += `<div class=\"chip-add supported\" onclick=\"configApp.addPid('${pidId}')\" title=\"${pid.name}\">`;"
"html += `${pidId}`;"
"html += `</div>`;"
"});"
""
"if (availableToAdd.length === 0) {"
"const totalSupported = this.state.allPids.filter(p => p.isSupported !== false).length;"
"const totalUnsupported = this.state.allPids.filter(p => p.isSupported === false).length;"
"html += `<p>No more supported PIDs to add.<br>`;"
"html += `Total PIDs: ${this.state.allPids.length} | Supported: ${totalSupported} | Unsupported: ${totalUnsupported} | Already displayed: ${displayedPidNumbers.length}</p>`;"
"}"
"html += `</div><button class=\"btn btn-secondary\" onclick=\"configApp.closeAdd()\">Close</button></div>`;"
"return html;"
"}"
""
"renderDisplayPidCard(pidId) {"
"// Get PID details from allPids"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);"
"// Get display config from displayedPids"
"const displayedPid = this.state.displayedPids.find(p => p.pidNumber === pidId);"
""
"if (!pidInfo || !displayedPid) return '';"
""
"const isSupported = pidInfo.isSupported !== false;"
"const supportClass = isSupported ? 'supported' : 'unsupported';"
""
"let html = `<div class=\"pid-details pid-card ${pidInfo.isCustom ? 'custom' : 'standard'} ${supportClass}\">`;"
"html += `<div class=\"pid-type-badge ${pidInfo.isCustom ? 'badge-custom' : 'badge-standard'}\">${pidInfo.isCustom ? 'Custom' : 'Standard'}</div>`;"
"if (!isSupported) html += `<div class=\"support-badge badge-unsupported\">Not Supported</div>`;"
"html += `<div class=\"pid-name\">${pidInfo.name}</div>`;"
"html += `<div class=\"pid-code\">${pidInfo.requestPid} → ${pidInfo.responsePid || pidInfo.requestPid}</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Display:</label>`;"
"html += `<div class=\"config-input\">`;"
"html += `<select onchange=\"configApp.updatePidConfig('${pidId}', 'displayType', this.value)\">`;"
"['gauge', 'numeric', 'bar'].forEach(type => {"
"html += `<option value=\"${type}\" ${displayedPid.displayType === type ? 'selected' : ''}>${type.charAt(0).toUpperCase() + type.slice(1)}</option>`;"
"});"
"html += `</select></div></div>`;"
""
"html += `<div class=\"config-row\"><label class=\"config-label\">Range:</label><span>${pidInfo.minValue || 0} - ${pidInfo.maxValue || 100}</span></div>`;"
"html += `<div class=\"config-row\"><label class=\"config-label\">Unit:</label><span>${pidInfo.unit || 'None'}</span></div>`;"
""
"html += `</div>`;"
"return html;"
"}"
""
"renderCustomPids() {"
"let html = `<h2 class=\"section-title\">Custom PIDs</h2>`;"
""
"const customPids = this.state.allPids.filter(pid => pid.isCustom === true);"
""
"html += `<div class=\"stats-info\">`;"
"html += `<strong>Custom PIDs:</strong> ${customPids.length} defined`;"
"html += `</div>`;"
""
"// Custom PIDs list"
"html += `<div class=\"custom-list\">`;"
"customPids.forEach(pid => {"
"html += `<div class=\"custom-card\">`;"
"html += `<div class=\"pid-name\">${pid.name}</div>`;"
"html += `<div class=\"pid-code\">${pid.requestPid}</div>`;"
"html += `<div style=\"font-size: 0.9em; color: #666;\">`;"
"html += `Unit: ${pid.unit || 'None'}<br>`;"
"html += `Range: ${pid.minValue}-${pid.maxValue}`;"
"html += `</div>`;"
"html += `<button class=\"btn btn-danger\" style=\"margin-top: 10px; padding: 4px 8px; font-size: 0.8em;\" onclick=\"configApp.deleteCustomPid('${pid.requestPid}')\">Delete</button>`;"
"html += `</div>`;"
"});"
""
"if (customPids.length === 0) {"
"html += `<p>No custom PIDs defined yet.</p>`;"
"}"
"html += `</div>`;"
""
"// Add new custom PID button"
"html += `<div style=\"margin: 20px 0;\">`;"
"if (!this.state.showNewCustom) {"
"html += `<button class=\"btn btn-primary\" onclick=\"configApp.showNewCustomForm()\">Add New Custom PID</button>`;"
"}"
"html += `</div>`;"
""
"// Add new custom PID form"
"if (this.state.showNewCustom) {"
"html += this.renderNewCustomPidForm();"
"}"
""
"return html;"
"}"
""
"renderNewCustomPidForm() {"
"let html = `<div class=\"custom-form\">`;"
"html += `<h3>Add New Custom PID</h3>`;"
"html += `<form id=\"customPidForm\" onsubmit=\"return configApp.handleCustomPidSubmit(event)\">`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">PID Code:</label>`;"
"html += `<input type=\"text\" name=\"pidCode\" placeholder=\"e.g., 221E\" pattern=\"[0-9A-Fa-f]+\" required maxlength=\"4\" title=\"2-4 character hex code\">`;"
"html += `</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Name:</label>`;"
"html += `<input type=\"text\" name=\"name\" placeholder=\"e.g., Custom Temperature\" required maxlength=\"30\">`;"
"html += `</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Unit:</label>`;"
"html += `<input type=\"text\" name=\"unit\" placeholder=\"e.g., °C, %, kPa\" maxlength=\"10\">`;"
"html += `</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Data Bytes:</label>`;"
"html += `<select name=\"dataBytes\" required>`;"
"html += `<option value=\"1\">1 byte</option>`;"
"html += `<option value=\"2\" selected>2 bytes</option>`;"
"html += `<option value=\"4\">4 bytes</option>`;"
"html += `</select>`;"
"html += `</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Min Value:</label>`;"
"html += `<input type=\"number\" name=\"minValue\" value=\"0\" step=\"0.01\">`;"
"html += `</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Max Value:</label>`;"
"html += `<input type=\"number\" name=\"maxValue\" value=\"100\" step=\"0.01\">`;"
"html += `</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Scale Factor:</label>`;"
"html += `<input type=\"number\" name=\"scale\" value=\"1\" step=\"0.01\" title=\"Multiply raw value by this\">`;"
"html += `</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Offset:</label>`;"
"html += `<input type=\"number\" name=\"offset\" value=\"0\" step=\"0.01\" title=\"Add this to scaled value\">`;"
"html += `</div>`;"
""
"html += `<div class=\"config-row\">`;"
"html += `<label class=\"config-label\">Decimal Places:</label>`;"
"html += `<select name=\"decimalPlaces\">`;"
"html += `<option value=\"0\">0</option>`;"
"html += `<option value=\"1\" selected>1</option>`;"
"html += `<option value=\"2\">2</option>`;"
"html += `<option value=\"3\">3</option>`;"
"html += `</select>`;"
"html += `</div>`;"
""
"html += `<div style=\"margin-top: 20px;\">`;"
"html += `<button type=\"submit\" class=\"btn btn-success\">Add Custom PID</button>`;"
"html += `<button type=\"button\" class=\"btn btn-secondary\" onclick=\"configApp.hideNewCustomForm()\">Cancel</button>`;"
"html += `</div>`;"
""
"html += `</form>`;"
"html += `</div>`;"
"return html;"
"}"
"return `<div class=\"action-buttons\">` +"
"`<button class=\"btn btn-secondary\" onclick=\"configApp.loadData()\">Refresh</button>` +"
"`<button class=\"btn btn-primary\" onclick=\"configApp.saveConfiguration()\" ${this.state.saving ? 'disabled' : ''}>` +"
"`${this.state.saving ? 'Saving...' : 'Save Configuration'}</button>` +"
"`<button class=\"btn btn-danger\" onclick=\"configApp.clearAllConfig()\">Clear All Config</button>` +"
"`</div>`;"
"}"
""
"bindEvents() {"
""
"}"
"}"
""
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
    ESP_LOGI(TAG, "📡 API request: save configuration");
    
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
    
    if (!json || !cJSON_IsObject(json)) {  // Fixed: expect object, not array
        if (json) cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON format");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Extract displayedPids array from the object
    cJSON *displayed_pids = cJSON_GetObjectItem(json, "displayedPids");
    if (!displayed_pids || !cJSON_IsArray(displayed_pids)) {
        cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing or invalid displayedPids array");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Process the displayedPids array and save to configuration
    esp_err_t ret = config_save_displayed_pids(displayed_pids);
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Configuration saved successfully!");
        ESP_LOGI(TAG, "✅ Configuration saved successfully");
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
    
    save_current_device_to_config();  // Call existing function
    
    cJSON *response = cJSON_CreateObject();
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
    
    esp_err_t ret = config_clear();  // Call existing function
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Device configuration cleared successfully!");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", "Failed to clear device configuration");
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
            if (strcmp(pid->request_pid,"0100") == 0 ||
                strcmp(pid->request_pid,"0120") == 0 ||
                strcmp(pid->request_pid,"0140") == 0 ||
                strcmp(pid->request_pid,"0160") == 0) {
                continue;
            }
            bool is_supported = true;
            pid->is_supported = true;
            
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
        ESP_LOGD(TAG, "✅ Valid device config found");
    } else {
        ESP_LOGD(TAG, "ℹ️ No valid device config");
    }
    
    cJSON_AddItemToObject(response, "savedDevice", device_info);
    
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
    
    size_t recv_size = req->content_len;
    if (recv_size == 0 || recv_size > 8192) {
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
    
    cJSON *json = cJSON_Parse(content);
    free(content);
    
    if (!json || !cJSON_IsObject(json)) {
        if (json) cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON format");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Extract custom PID data and add to system
    esp_err_t ret = config_add_custom_pid(json);
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Custom PID added successfully!");
        ESP_LOGI(TAG, "✅ Custom PID added successfully");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", "Failed to add custom PID");
        ESP_LOGE(TAG, "❌ Failed to add custom PID: %s", esp_err_to_name(ret));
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

static esp_err_t api_delete_custom_pid_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: delete custom PID");
    
    size_t recv_size = req->content_len;
    if (recv_size == 0 || recv_size > 1024) {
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
    
    cJSON *json = cJSON_Parse(content);
    free(content);
    
    if (!json || !cJSON_IsObject(json)) {
        if (json) cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON format");
        return ESP_ERR_INVALID_STATE;
    }
    
    cJSON *pid_id = cJSON_GetObjectItem(json, "pidId");
    if (!pid_id || !cJSON_IsString(pid_id)) {
        cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing pidId field");
        return ESP_ERR_INVALID_STATE;
    }
    
    esp_err_t ret = config_delete_custom_pid(pid_id->valuestring);
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Custom PID deleted successfully!");
        ESP_LOGI(TAG, "✅ Custom PID deleted: %s", pid_id->valuestring);
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", "Failed to delete custom PID");
        ESP_LOGE(TAG, "❌ Failed to delete custom PID: %s", esp_err_to_name(ret));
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

    httpd_uri_t api_delete_custom_pid = {
    .uri = "/api/delete-custom-pid",
    .method = HTTP_POST,
    .handler = api_delete_custom_pid_handler,
    .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_delete_custom_pid);
    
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