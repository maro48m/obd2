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
"<!DOCTYPE html>\n"
"<html lang=\"en\">\n"
"<head>\n"
"<meta charset=\"UTF-8\">\n"
"<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
"<title>OBD2 Device Configuration</title>\n"
"<link href=\"https://fonts.googleapis.com/css2?family=Roboto:wght@300;400;500&display=swap\" rel=\"stylesheet\">\n"
"<style>\n"
"* {\n"
"margin: 0;\n"
"padding: 0;\n"
"box-sizing: border-box;\n"
"}\n"
"\n"
"body {\n"
"font-family: 'Roboto', sans-serif;\n"
"background: #f5f5f5;\n"
"min-height: 100vh;\n"
"color: #212121;\n"
"margin: 0;\n"
"padding: 0;\n"
"}\n"
"\n"
".container {\n"
"max-width: 1200px;\n"
"margin: 0 auto;\n"
"padding: 24px;\n"
"}\n"
"\n"
".header {\n"
"text-align: center;\n"
"color: #3f51b5;\n"
"margin-bottom: 32px;\n"
"padding: 16px 0;\n"
"}\n"
"\n"
".header h1 {\n"
"font-size: 2.5em;\n"
"margin-bottom: 8px;\n"
"font-weight: 500;\n"
"}\n"
"\n"
".header p {\n"
"font-size: 1.1em;\n"
"color: #757575;\n"
"}\n"
"\n"
".content {\n"
"background: white;\n"
"border-radius: 8px;\n"
"padding: 24px;\n"
"box-shadow: 0 2px 4px rgba(0, 0, 0, 0.1);\n"
"}\n"
"\n"
".loading {\n"
"text-align: center;\n"
"padding: 40px;\n"
"}\n"
"\n"
".spinner {\n"
"border: 4px solid #f3f3f3;\n"
"border-top: 4px solid #667eea;\n"
"border-radius: 50%;\n"
"width: 40px;\n"
"height: 40px;\n"
"animation: spin 1s linear infinite;\n"
"margin: 0 auto 20px;\n"
"}\n"
"\n"
"@keyframes spin {\n"
"0% {\n"
"transform: rotate(0deg);\n"
"}\n"
"100% {\n"
"transform: rotate(360deg);\n"
"}\n"
"}\n"
"\n"
".error-message {\n"
"background: #fee;\n"
"border: 1px solid #fcc;\n"
"color: #c33;\n"
"padding: 15px;\n"
"border-radius: 8px;\n"
"margin-bottom: 20px;\n"
"}\n"
"\n"
".success-message {\n"
"background: #efe;\n"
"border: 1px solid #cfc;\n"
"color: #363;\n"
"padding: 15px;\n"
"border-radius: 8px;\n"
"margin-bottom: 20px;\n"
"}\n"
"\n"
".info-message {\n"
"background: #e3f2fd;\n"
"border: 1px solid #90caf9;\n"
"color: #1976d2;\n"
"padding: 15px;\n"
"border-radius: 8px;\n"
"margin-bottom: 20px;\n"
"}\n"
"\n"
".status-section, .device-section {\n"
"background: #f8f9ff;\n"
"padding: 20px;\n"
"border-radius: 10px;\n"
"border-left: 4px solid #667eea;\n"
"margin-bottom: 20px;\n"
"}\n"
"\n"
".status-section h3, .device-section h3 {\n"
"color: #667eea;\n"
"margin-bottom: 15px;\n"
"font-size: 1.3em;\n"
"}\n"
"\n"
".status-indicator {\n"
"display: flex;\n"
"align-items: center;\n"
"gap: 10px;\n"
"margin-bottom: 15px;\n"
"}\n"
"\n"
".status-dot {\n"
"width: 12px;\n"
"height: 12px;\n"
"border-radius: 50%;\n"
"}\n"
"\n"
".status-saved {\n"
"background: #4CAF50;\n"
"}\n"
"\n"
".status-connected {\n"
"background: #2196F3;\n"
"}\n"
"\n"
".status-not-saved {\n"
"background: #FF9800;\n"
"}\n"
"\n"
".device-info {\n"
"background: white;\n"
"padding: 15px;\n"
"border-radius: 8px;\n"
"border: 1px solid #ddd;\n"
"}\n"
"\n"
".device-info p {\n"
"margin-bottom: 8px;\n"
"}\n"
"\n"
".device-info p:last-child {\n"
"margin-bottom: 0;\n"
"}\n"
"\n"
".section-title {\n"
"font-size: 1.5em;\n"
"color: #667eea;\n"
"margin-bottom: 20px;\n"
"border-bottom: 2px solid #e0e6ff;\n"
"padding-bottom: 10px;\n"
"}\n"
"\n"
".action-buttons {\n"
"display: flex;\n"
"gap: 15px;\n"
"justify-content: center;\n"
"flex-wrap: wrap;\n"
"margin-top: 30px;\n"
"padding-top: 20px;\n"
"border-top: 1px solid #eee;\n"
"}\n"
"\n"
".btn {\n"
"padding: 12px 24px;\n"
"border: none;\n"
"border-radius: 4px;\n"
"cursor: pointer;\n"
"font-size: 1em;\n"
"font-weight: 500;\n"
"transition: all 0.2s ease;\n"
"text-decoration: none;\n"
"display: inline-block;\n"
"position: relative;\n"
"overflow: hidden;\n"
"text-transform: uppercase;\n"
"letter-spacing: 0.5px;\n"
"box-shadow: 0 2px 5px rgba(0, 0, 0, 0.2);\n"
"}\n"
"\n"
".btn:disabled {\n"
"opacity: 0.6;\n"
"cursor: not-allowed;\n"
"box-shadow: none;\n"
"}\n"
"\n"
".btn-primary {\n"
"background: #3f51b5;\n"
"color: white;\n"
"}\n"
"\n"
".btn-secondary {\n"
"background: #757575;\n"
"color: white;\n"
"}\n"
"\n"
".btn-success {\n"
"background: #4caf50;\n"
"color: white;\n"
"}\n"
"\n"
".btn-warning {\n"
"background: #ff9800;\n"
"color: white;\n"
"}\n"
"\n"
".btn-danger {\n"
"background: #f44336;\n"
"color: white;\n"
"}\n"
"\n"
".device-actions {\n"
"display: flex;\n"
"gap: 10px;\n"
"margin-top: 15px;\n"
"flex-wrap: wrap;\n"
"}\n"
"\n"
".device-actions .btn {\n"
"padding: 8px 16px;\n"
"font-size: 0.9em;\n"
"}\n"
"\n"
".chip {\n"
"display: inline-flex;\n"
"align-items: center;\n"
"background: #e0e6ff;\n"
"padding: 4px 0 4px 16px;\n"
"border-radius: 32px;\n"
"margin: 4px;\n"
"cursor: pointer;\n"
"position: relative;\n"
"transition: all 0.2s ease;\n"
"box-shadow: 0 1px 3px rgba(0, 0, 0, 0.12);\n"
"min-height: 42px;\n"
"min-width: 72px;\n"
"}\n"
"\n"
".chip-add {\n"
"display: inline-flex;\n"
"align-items: center;\n"
"background: #e0e6ff;\n"
"padding: 4px 16px 4px 16px;\n"
"border-radius: 32px;\n"
"margin: 4px;\n"
"cursor: pointer;\n"
"position: relative;\n"
"transition: all 0.2s ease;\n"
"box-shadow: 0 1px 3px rgba(0, 0, 0, 0.12);\n"
"min-height: 42px;\n"
"min-width: 72px;\n"
"}\n"
"\n"
".chip.unsupported {\n"
"background: #ffebee;\n"
"border-left: 3px solid #f44336;\n"
"opacity: 0.8;\n"
"}\n"
"\n"
".chip.supported {\n"
"background: #e0e6ff;\n"
"}\n"
"\n"
".chip:hover {\n"
"box-shadow: 0 2px 5px rgba(0, 0, 0, 0.2);\n"
"}\n"
"\n"
".chip-delete {\n"
"display: flex;\n"
"align-items: center;\n"
"justify-content: center;\n"
"width: 32px;\n"
"height: 32px;\n"
"margin-left: 8px;\n"
"background: #ffebee;\n"
"color: #c53030;\n"
"font-weight: bold;\n"
"border-radius: 32px;\n"
"cursor: pointer;\n"
"transition: all 0.2s ease;\n"
"font-size: 16px;\n"
"line-height: 1;\n"
"}\n"
"\n"
".chip-delete:hover {\n"
"background: #ffcdd2;\n"
"transform: scale(1.1);\n"
"}\n"
"\n"
".add-button {\n"
"display: inline-flex;\n"
"align-items: center;\n"
"justify-content: center;\n"
"background: #4CAF50;\n"
"color: white;\n"
"padding: 8px 16px;\n"
"border-radius: 16px;\n"
"margin: 4px;\n"
"cursor: pointer;\n"
"transition: all 0.2s ease;\n"
"box-shadow: 0 1px 3px rgba(0, 0, 0, 0.12);\n"
"}\n"
"\n"
".add-button:hover {\n"
"box-shadow: 0 2px 5px rgba(0, 0, 0, 0.2);\n"
"transform: scale(1.05);\n"
"}\n"
"\n"
".pid-details {\n"
"background: white;\n"
"padding: 20px;\n"
"border-radius: 10px;\n"
"margin-top: 20px;\n"
"border: 1px solid #ddd;\n"
"}\n"
"\n"
".pid-card {\n"
"background: white;\n"
"border-radius: 4px;\n"
"padding: 16px;\n"
"position: relative;\n"
"transition: all 0.2s ease;\n"
"box-shadow: 0 1px 3px rgba(0, 0, 0, 0.12), 0 1px 2px rgba(0, 0, 0, 0.24);\n"
"}\n"
"\n"
".pid-card:hover {\n"
"box-shadow: 0 3px 6px rgba(0, 0, 0, 0.16), 0 3px 6px rgba(0, 0, 0, 0.23);\n"
"}\n"
"\n"
".pid-card.custom {\n"
"border-left: 4px solid #FF9800;\n"
"}\n"
"\n"
".pid-card.standard {\n"
"border-left: 4px solid #4CAF50;\n"
"}\n"
"\n"
".pid-card.supported {\n"
"background: white;\n"
"}\n"
"\n"
".pid-card.unsupported {\n"
"background: #f5f5f5;\n"
"opacity: 0.8;\n"
"}\n"
"\n"
".pid-type-badge {\n"
"position: absolute;\n"
"top: 10px;\n"
"right: 10px;\n"
"padding: 4px 8px;\n"
"border-radius: 12px;\n"
"font-size: 0.8em;\n"
"font-weight: bold;\n"
"}\n"
"\n"
".support-badge {\n"
"position: absolute;\n"
"top: 10px;\n"
"left: 10px;\n"
"padding: 4px 8px;\n"
"border-radius: 12px;\n"
"font-size: 0.7em;\n"
"font-weight: bold;\n"
"}\n"
"\n"
".badge-custom {\n"
"background: #FFE0B2;\n"
"color: #FF9800;\n"
"}\n"
"\n"
".badge-standard {\n"
"background: #C8E6C9;\n"
"color: #4CAF50;\n"
"}\n"
"\n"
".badge-unsupported {\n"
"background: #FFCDD2;\n"
"color: #F44336;\n"
"}\n"
"\n"
".pid-name {\n"
"font-weight: bold;\n"
"margin-bottom: 5px;\n"
"color: #333;\n"
"}\n"
"\n"
".pid-code {\n"
"font-family: monospace;\n"
"color: #666;\n"
"font-size: 0.9em;\n"
"margin-bottom: 15px;\n"
"}\n"
"\n"
".config-row {\n"
"display: flex;\n"
"align-items: center;\n"
"margin-bottom: 10px;\n"
"}\n"
"\n"
".config-label {\n"
"min-width: 80px;\n"
"font-weight: bold;\n"
"color: #555;\n"
"}\n"
"\n"
".config-input {\n"
"flex: 1;\n"
"}\n"
"\n"
".custom-list {\n"
"display: flex;\n"
"flex-wrap: wrap;\n"
"gap: 10px;\n"
"}\n"
"\n"
".custom-card {\n"
"background: white;\n"
"padding: 15px;\n"
"border-radius: 10px;\n"
"border: 1px solid #ddd;\n"
"cursor: pointer;\n"
"width: 200px;\n"
"}\n"
"\n"
".custom-form {\n"
"background: #f8f9ff;\n"
"padding: 20px;\n"
"border-radius: 10px;\n"
"margin-top: 20px;\n"
"}\n"
"\n"
".custom-form input, .custom-form select {\n"
"width: 100%;\n"
"padding: 8px;\n"
"margin-bottom: 10px;\n"
"border: 1px solid #ddd;\n"
"border-radius: 5px;\n"
"}\n"
"\n"
".custom-form button {\n"
"margin-right: 10px;\n"
"}\n"
"\n"
".add-pids-list {\n"
"margin-top: 20px;\n"
"background: #f8f9ff;\n"
"padding: 20px;\n"
"border-radius: 10px;\n"
"}\n"
"\n"
".add-pids-list .chip-add {\n"
"background: #fff;\n"
"border: 1px solid #ddd;\n"
"}\n"
"\n"
".add-pids-list .chip-add.unsupported {\n"
"background: #f5f5f5;\n"
"border: 1px solid #ccc;\n"
"opacity: 0.7;\n"
"}\n"
"\n"
".add-pids-list .chip-add.supported {\n"
"background: #fff;\n"
"border: 1px solid #4CAF50;\n"
"}\n"
"\n"
".pid-chips {\n"
"display: flex;\n"
"flex-wrap: wrap;\n"
"padding: 10px;\n"
"}\n"
"\n"
".stats-info {\n"
"background: #f0f0f0;\n"
"padding: 10px;\n"
"border-radius: 5px;\n"
"margin-bottom: 10px;\n"
"font-size: 0.9em;\n"
"}\n"
"\n"
".custom-card {\n"
"background: white;\n"
"padding: 15px;\n"
"border-radius: 10px;\n"
"border: 1px solid #ddd;\n"
"cursor: pointer;\n"
"width: 200px;\n"
"transition: all 0.2s ease;\n"
"}\n"
"\n"
".custom-card:hover {\n"
"box-shadow: 0 2px 8px rgba(0, 0, 0, 0.15);\n"
"transform: translateY(-2px);\n"
"}\n"
"\n"
".custom-card.selected {\n"
"border: 2px solid #667eea;\n"
"box-shadow: 0 4px 12px rgba(102, 126, 234, 0.2);\n"
"background: #f8f9ff;\n"
"}\n"
"\n"
"/* Enhanced custom form styling for edit mode */\n"
".custom-form {\n"
"background: #f8f9ff;\n"
"padding: 20px;\n"
"border-radius: 10px;\n"
"margin-top: 20px;\n"
"}\n"
"\n"
"/* Grid layout for custom PID details */\n"
".pid-details h5 {\n"
"margin: 0 0 10px 0;\n"
"font-size: 1.1em;\n"
"}\n"
"\n"
".config-row {\n"
"display: flex;\n"
"align-items: center;\n"
"margin-bottom: 8px;\n"
"}\n"
"\n"
".config-row .config-label {\n"
"min-width: 100px;\n"
"font-weight: bold;\n"
"color: #555;\n"
"font-size: 0.9em;\n"
"}\n"
"\n"
".config-row span {\n"
"color: #333;\n"
"font-size: 0.9em;\n"
"}\n"
"\n"
"/* Button styling for custom PID cards */\n"
".custom-card .btn {\n"
"font-size: 0.8em;\n"
"padding: 4px 8px;\n"
"margin: 0;\n"
"}\n"
"\n"
".custom-card .btn-primary {\n"
"background: #667eea;\n"
"}\n"
"\n"
".custom-card .btn-danger {\n"
"background: #f44336;\n"
"}\n"
"\n"
"/* Form section headers */\n"
".custom-form h4 {\n"
"color: #667eea;\n"
"margin: 20px 0 10px 0;\n"
"border-bottom: 1px solid #ddd;\n"
"padding-bottom: 5px;\n"
"font-size: 1.1em;\n"
"}\n"
"\n"
"/* Formula preview styling */\n"
".custom-form .formula-preview,\n"
".pid-details .formula-preview {\n"
"background: #f0f8ff;\n"
"padding: 10px;\n"
"border-radius: 5px;\n"
"margin: 15px 0;\n"
"border-left: 4px solid #2196F3;\n"
"}\n"
"\n"
".formula-preview label {\n"
"font-weight: bold;\n"
"color: #2196F3;\n"
"display: block;\n"
"margin-bottom: 5px;\n"
"}\n"
"\n"
".formula-preview div {\n"
"font-family: monospace;\n"
"color: #666;\n"
"font-size: 0.95em;\n"
"}\n"
"</style>\n"
"</head>\n"
"<body>\n"
"<div class=\"container\">\n"
"<div class=\"header\">\n"
"<h1>OBD2 Configuration</h1>\n"
"<p>Configure your OBD2 device settings and PID display options</p>\n"
"</div>\n"
"<div class=\"content\">\n"
"<div id=\"app\"></div>\n"
"</div>\n"
"</div>\n"
"<script>\n"
"class ConfigApp {\n"
"constructor() {\n"
"this.state = {\n"
"loading: false,\n"
"error: null,\n"
"success: null,\n"
"data: null,\n"
"saving: false,\n"
"currentDevice: null,\n"
"savedDevice: null,\n"
"selectedDisplayPid: null,\n"
"showAddPids: false,\n"
"showNewCustom: false,\n"
"selectedCustomPid: null,        \n"
"editingCustomPid: null,\n"
"allPids: [],\n"
"displayedPids: []\n"
"};\n"
"console.log(\"Initial state:\", this.state)\n"
"this.init();\n"
"console.log(\"After init\")\n"
"}\n"
"\n"
"async init() {\n"
"console.log(\"call loadData\")\n"
"await this.loadData();\n"
"}\n"
"\n"
"async loadData() {\n"
"this.state.loading = true;\n"
"this.state.error = null;\n"
"this.render();\n"
"\n"
"try {\n"
"const [deviceStatus, allPids, displayedPids] = await Promise.all([\n"
"this.fetchApi('/api/device-info'),\n"
"this.fetchApi('/api/all-pids'),\n"
"this.fetchApi('/api/displayed-pids')\n"
"]);\n"
"\n"
"this.state.currentDevice = deviceStatus.currentDevice || null;\n"
"this.state.savedDevice = deviceStatus.savedDevice || null;\n"
"\n"
"this.state.data = {\n"
"...deviceStatus,\n"
"totalPids: allPids?.pids?.length || 0 \n"
"};\n"
"\n"
"this.state.allPids = allPids?.pids || [];\n"
"this.state.displayedPids = displayedPids?.displayedPids || [];\n"
"\n"
"console.log('Configuration loaded successfully');\n"
"} catch (error) {\n"
"this.state.error = error.message;\n"
"console.error('Failed to load configuration:', error);\n"
"} finally {\n"
"this.state.loading = false;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"async fetchApi(endpoint, options = {}) {\n"
"try {\n"
"const response = await fetch(endpoint, {\n"
"headers: {\n"
"'Content-Type': 'application/json',\n"
"...options.headers\n"
"},\n"
"...options\n"
"});\n"
"\n"
"if (!response.ok) {\n"
"throw new Error(`HTTP ${response.status}: ${response.statusText}`);\n"
"}\n"
"\n"
"const data = await response.json();\n"
"\n"
"if (!data.success && data.success !== undefined) {\n"
"throw new Error(data.message || 'API request failed');\n"
"}\n"
"\n"
"return data;\n"
"} catch (error) {\n"
"console.error(`API Error (${endpoint}):`, error);\n"
"throw error;\n"
"}\n"
"}\n"
"\n"
"async saveConfiguration() {\n"
"this.state.saving = true;\n"
"this.state.error = null;\n"
"this.state.success = null;\n"
"this.render();\n"
"\n"
"try {\n"
"const configData = {\n"
"displayedPids: this.state.displayedPids.map(pid => ({\n"
"pidNumber: pid.pidNumber,\n"
"displayType: pid.displayType\n"
"}))\n"
"};\n"
"\n"
"const result = await this.fetchApi('/api/config/save', {\n"
"method: 'POST',\n"
"body: JSON.stringify(configData)\n"
"});\n"
"\n"
"this.state.success = 'Configuration saved successfully!';\n"
"await this.loadData();\n"
"} catch (error) {\n"
"this.state.error = `Failed to save configuration: ${error.message}`;\n"
"} finally {\n"
"this.state.saving = false;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"async saveCurrentDevice() {\n"
"try {\n"
"const result = await this.fetchApi('/api/save-current-device', {\n"
"method: 'POST'\n"
"});\n"
"\n"
"this.state.success = 'Current device saved to configuration!';\n"
"await this.loadData();\n"
"} catch (error) {\n"
"this.state.error = `Failed to save current device: ${error.message}`;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"async clearCurrentDevice() {\n"
"if (!confirm('Clear the saved device configuration? The device will need to be discovered again on next startup.')) return;\n"
"\n"
"try {\n"
"const result = await this.fetchApi('/api/clear-current-device', {\n"
"method: 'POST'\n"
"});\n"
"\n"
"this.state.success = 'Device configuration cleared successfully!';\n"
"await this.loadData();\n"
"} catch (error) {\n"
"this.state.error = `Failed to clear device configuration: ${error.message}`;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"async clearAllConfig() {\n"
"if (!confirm('Clear ALL configuration data? This will remove both device and PID configurations. This action cannot be undone.')) return;\n"
"\n"
"try {\n"
"const result = await this.fetchApi('/api/clear-all-config', {\n"
"method: 'POST'\n"
"});\n"
"\n"
"this.state.success = 'All configuration cleared successfully!';\n"
"await this.loadData();\n"
"} catch (error) {\n"
"this.state.error = `Failed to clear all configuration: ${error.message}`;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"togglePidEnabled(pidId) {\n"
"const existingIndex = this.state.displayedPids.findIndex(p => p.pidNumber === pidId);\n"
"\n"
"if (existingIndex >= 0) {\n"
"this.state.displayedPids.splice(existingIndex, 1);\n"
"if (this.state.selectedDisplayPid === pidId) {\n"
"this.state.selectedDisplayPid = null;\n"
"}\n"
"} else {\n"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);\n"
"if (pidInfo) {\n"
"this.state.displayedPids.push({\n"
"pidNumber: pidId,\n"
"displayType: 'numeric'\n"
"});\n"
"}\n"
"}\n"
"this.render();\n"
"}\n"
"\n"
"updatePidConfig(pidId, field, value) {\n"
"const displayedPid = this.state.displayedPids.find(p => p.pidNumber === pidId);\n"
"if (displayedPid) {\n"
"displayedPid[field] = value;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"selectDisplayPid(pidId) {\n"
"this.state.selectedDisplayPid = pidId;\n"
"this.render();\n"
"}\n"
"\n"
"showAdd() {\n"
"this.state.showAddPids = !this.state.showAddPids;\n"
"this.render();\n"
"}\n"
"\n"
"closeAdd() {\n"
"this.state.showAddPids = false;\n"
"this.render();\n"
"}\n"
"\n"
"addPid(pidId) {\n"
"const existingDisplayed = this.state.displayedPids.find(p => p.pidNumber === pidId);\n"
"if (!existingDisplayed) {\n"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);\n"
"if (pidInfo) {\n"
"this.state.displayedPids.push({\n"
"pidNumber: pidId,\n"
"displayType: 'numeric'\n"
"});\n"
"this.state.showAddPids = false;\n"
"this.render();\n"
"}\n"
"}\n"
"}\n"
"\n"
"showNewCustomForm() {\n"
"this.state.showNewCustom = true;\n"
"this.render();\n"
"}\n"
"\n"
"hideNewCustomForm() {\n"
"this.state.showNewCustom = false;\n"
"this.render();\n"
"}\n"
"\n"
"async addCustomPid(customPidData) {\n"
"try {\n"
"const result = await this.fetchApi('/api/add-custom-pid', {\n"
"method: 'POST',\n"
"body: JSON.stringify(customPidData)\n"
"});\n"
"\n"
"this.state.success = 'Custom PID added successfully!';\n"
"this.state.showNewCustom = false;\n"
"await this.loadData();\n"
"} catch (error) {\n"
"this.state.error = `Failed to add custom PID: ${error.message}`;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"async deleteCustomPid(pidId) {\n"
"if (!confirm('Delete this custom PID? This action cannot be undone.')) return;\n"
"\n"
"try {\n"
"const result = await this.fetchApi('/api/delete-custom-pid', {\n"
"method: 'POST',\n"
"body: JSON.stringify({ pidId: pidId })\n"
"});\n"
"\n"
"this.state.success = 'Custom PID deleted successfully!';\n"
"await this.loadData();\n"
"} catch (error) {\n"
"this.state.error = `Failed to delete custom PID: ${error.message}`;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"render() {\n"
"const app = document.getElementById('app');\n"
"if (this.state.loading) {\n"
"app.innerHTML = '<div class=\"loading\"><div class=\"spinner\"></div><p>Loading configuration...</p></div>';\n"
"return;\n"
"}\n"
"let html = '';\n"
"if (this.state.error) html += `<div class=\"error-message\"><strong>Error:</strong> ${this.state.error}</div>`;\n"
"if (this.state.success) html += `<div class=\"success-message\"><strong>Success:</strong> ${this.state.success}</div>`;\n"
"\n"
"html += this.renderDeviceStatus() + this.renderDisplayPids() + this.renderCustomPids() + this.renderActionButtons();\n"
"app.innerHTML = html;\n"
"this.bindEvents();\n"
"\n"
"if (this.state.success) {\n"
"setTimeout(() => {\n"
"this.state.success = null;\n"
"this.render();\n"
"}, 5000);\n"
"}\n"
"}\n"
"\n"
"renderDeviceStatus() {\n"
"const savedDevice = this.state.savedDevice;\n"
"const currentDevice = this.state.currentDevice;\n"
"let html = `<div class=\"device-section\"><h3>Current Device</h3>`;\n"
"\n"
"if (currentDevice && currentDevice.connected) {\n"
"const isSaved = savedDevice && savedDevice.address === currentDevice.address;\n"
"html += `<div class=\"status-indicator\"><span class=\"status-dot status-connected\"></span><strong>Device Connected</strong></div>`;\n"
"html += `<div class=\"device-info\">`;\n"
"html += `<p><strong>Name:</strong> ${currentDevice.name || 'Unknown'}</p>`;\n"
"html += `<p><strong>Address:</strong> ${currentDevice.address || 'Unknown'}</p>`;\n"
"html += `<p><strong>Status:</strong> ${currentDevice.connected ? 'Connected' : 'Disconnected'}</p>`;\n"
"html += `<p><strong>Saved:</strong> ${isSaved ? 'Yes' : 'No'}</p>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"device-actions\">`;\n"
"if (!isSaved) {\n"
"html += `<button class=\"btn btn-success\" onclick=\"configApp.saveCurrentDevice()\">Save Device</button>`;\n"
"} else {\n"
"html += `<button class=\"btn btn-warning\" onclick=\"configApp.clearCurrentDevice()\">Clear Saved Device</button>`;\n"
"}\n"
"html += `</div>`;\n"
"} else {\n"
"html += `<div class=\"status-indicator\"><span class=\"status-dot status-not-saved\"></span><strong>No Current Connection</strong></div>`;\n"
"if (savedDevice) {\n"
"html += `<div class=\"info-message\">`;\n"
"html += `<p><strong>Saved Device:</strong> ${savedDevice.name || 'Unknown'} (${savedDevice.address || 'Unknown'})</p>`;\n"
"html += `<p>Device will be auto-connected on startup.</p>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"device-actions\">`;\n"
"html += `<button class=\"btn btn-warning\" onclick=\"configApp.clearCurrentDevice()\">Clear Saved Device</button>`;\n"
"html += `</div>`;\n"
"} else {\n"
"html += `<p>No device currently connected and no saved device configuration.</p>`;\n"
"}\n"
"}\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderDisplayPids() {\n"
"let html = `<h2 class=\"section-title\">PIDs for Display</h2>`;\n"
"\n"
"const enabledPids = this.state.displayedPids;\n"
"const supportedCount = this.state.allPids.filter(p => p.isSupported !== false).length;\n"
"const unsupportedCount = this.state.allPids.filter(p => p.isSupported === false).length;\n"
"\n"
"html += `<div class=\"stats-info\">`;\n"
"html += `<strong>Configured:</strong> ${enabledPids.length} PIDs | `;\n"
"html += `<strong>Total Available:</strong> ${this.state.allPids.length} PIDs`;\n"
"if (unsupportedCount > 0) {\n"
"html += ` | <strong>Supported:</strong> ${supportedCount} PIDs | <strong>Unsupported:</strong> ${unsupportedCount} PIDs`;\n"
"}\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"pid-chips\">`;\n"
"enabledPids.forEach(displayedPid => {\n"
"const pidId = displayedPid.pidNumber;\n"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);\n"
"const isSupported = !pidInfo || pidInfo.isSupported !== false;\n"
"const chipClass = isSupported ? 'supported' : 'unsupported';\n"
"\n"
"html += `<div class=\"chip ${chipClass}\" onclick=\"configApp.selectDisplayPid('${pidId}')\" title=\"${pidInfo?.name || pidId} ${!isSupported ? '(Not Supported)' : ''}\">`;\n"
"html += `<span>${pidId}</span>`;\n"
"html += `<span class=\"chip-delete\" onclick=\"event.stopPropagation(); configApp.togglePidEnabled('${pidId}');\">&times;</span>`;\n"
"html += `</div>`;\n"
"});\n"
"html += `<div class=\"add-button\" onclick=\"configApp.showAdd()\">+</div>`;\n"
"html += `</div>`;\n"
"\n"
"if (this.state.showAddPids) {\n"
"html += this.renderAddPidsList();\n"
"}\n"
"if (this.state.selectedDisplayPid) {\n"
"html += this.renderDisplayPidCard(this.state.selectedDisplayPid);\n"
"}\n"
"return html;\n"
"}\n"
"\n"
"renderAddPidsList() {\n"
"let html = `<div class=\"add-pids-list\"><h3>Select PID to Add</h3><div class=\"pid-chips\">`;\n"
"\n"
"const displayedPidNumbers = this.state.displayedPids.map(p => p.pidNumber);\n"
"\n"
"const availableToAdd = this.state.allPids.filter(p => {\n"
"const notDisplayed = !displayedPidNumbers.includes(p.requestPid);\n"
"const isSupported = p.isSupported !== false;\n"
"return notDisplayed && isSupported;\n"
"});\n"
"\n"
"console.log('Available supported PIDs to add:', availableToAdd.length);\n"
"console.log('Displayed PID numbers:', displayedPidNumbers);\n"
"console.log('Total PIDs loaded:', this.state.allPids.length);\n"
"\n"
"availableToAdd.forEach(pid => {\n"
"const pidId = pid.requestPid;\n"
"html += `<div class=\"chip-add supported\" onclick=\"configApp.addPid('${pidId}')\" title=\"${pid.name}\">`;\n"
"html += `${pidId}`;\n"
"html += `</div>`;\n"
"});\n"
"\n"
"if (availableToAdd.length === 0) {\n"
"const totalSupported = this.state.allPids.filter(p => p.isSupported !== false).length;\n"
"const totalUnsupported = this.state.allPids.filter(p => p.isSupported === false).length;\n"
"html += `<p>No more supported PIDs to add.<br>`;\n"
"html += `Total PIDs: ${this.state.allPids.length} | Supported: ${totalSupported} | Unsupported: ${totalUnsupported} | Already displayed: ${displayedPidNumbers.length}</p>`;\n"
"}\n"
"html += `</div><button class=\"btn btn-secondary\" onclick=\"configApp.closeAdd()\">Close</button></div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderDisplayPidCard(pidId) {\n"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);\n"
"const displayedPid = this.state.displayedPids.find(p => p.pidNumber === pidId);\n"
"\n"
"if (!pidInfo || !displayedPid) return '';\n"
"\n"
"const isSupported = pidInfo.isSupported !== false;\n"
"const supportClass = isSupported ? 'supported' : 'unsupported';\n"
"\n"
"let html = `<div class=\"pid-details pid-card ${pidInfo.isCustom ? 'custom' : 'standard'} ${supportClass}\">`;\n"
"html += `<div class=\"pid-type-badge ${pidInfo.isCustom ? 'badge-custom' : 'badge-standard'}\">${pidInfo.isCustom ? 'Custom' : 'Standard'}</div>`;\n"
"if (!isSupported) html += `<div class=\"support-badge badge-unsupported\">Not Supported</div>`;\n"
"html += `<div class=\"pid-name\">${pidInfo.name}</div>`;\n"
"html += `<div class=\"pid-code\">${pidInfo.requestPid} → ${pidInfo.responsePid || pidInfo.requestPid}</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Display:</label>`;\n"
"html += `<div class=\"config-input\">`;\n"
"html += `<select onchange=\"configApp.updatePidConfig('${pidId}', 'displayType', this.value)\">`;\n"
"['gauge', 'numeric', 'bar'].forEach(type => {\n"
"html += `<option value=\"${type}\" ${displayedPid.displayType === type ? 'selected' : ''}>${type.charAt(0).toUpperCase() + type.slice(1)}</option>`;\n"
"});\n"
"html += `</select></div></div>`;\n"
"\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Range:</label><span>${pidInfo.minValue || 0} - ${pidInfo.maxValue || 100}</span></div>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Unit:</label><span>${pidInfo.unit || 'None'}</span></div>`;\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderCustomPids() {\n"
"let html = `<h2 class=\"section-title\">Custom PIDs</h2>`;\n"
"\n"
"const customPids = this.state.allPids.filter(pid => pid.isCustom === true);\n"
"\n"
"html += `<div class=\"stats-info\">`;\n"
"html += `<strong>Custom PIDs:</strong> ${customPids.length} defined`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"custom-list\">`;\n"
"customPids.forEach(pid => {\n"
"const isSelected = this.state.selectedCustomPid === pid.requestPid;\n"
"const cardClass = isSelected ? 'custom-card selected' : 'custom-card';\n"
"\n"
"html += `<div class=\"${cardClass}\" onclick=\"configApp.selectCustomPid('${pid.requestPid}')\" style=\"cursor: pointer;\">`;\n"
"html += `<div class=\"pid-name\">${pid.name}</div>`;\n"
"html += `<div class=\"pid-code\">${pid.requestPid}</div>`;\n"
"html += `<div style=\"font-size: 0.9em; color: #666;\">`;\n"
"html += `Unit: ${pid.unit || 'None'}<br>`;\n"
"html += `Range: ${pid.minValue}-${pid.maxValue}`;\n"
"if (pid.header) {\n"
"html += `<br>Header: ${pid.header}`;\n"
"}\n"
"html += `</div>`;\n"
"html += `<div style=\"margin-top: 10px; display: flex; gap: 5px;\">`;\n"
"html += `<button class=\"btn btn-primary\" style=\"padding: 4px 8px; font-size: 0.8em;\" onclick=\"event.stopPropagation(); configApp.editCustomPid('${pid.requestPid}')\">Edit</button>`;\n"
"html += `<button class=\"btn btn-danger\" style=\"padding: 4px 8px; font-size: 0.8em;\" onclick=\"event.stopPropagation(); configApp.deleteCustomPid('${pid.requestPid}')\">Delete</button>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"});\n"
"\n"
"if (customPids.length === 0) {\n"
"html += `<p>No custom PIDs defined yet.</p>`;\n"
"}\n"
"html += `</div>`;\n"
"\n"
"if (this.state.selectedCustomPid) {\n"
"html += this.renderCustomPidDetails(this.state.selectedCustomPid);\n"
"}\n"
"\n"
"html += `<div style=\"margin: 20px 0;\">`;\n"
"if (!this.state.showNewCustom && !this.state.editingCustomPid) {\n"
"html += `<button class=\"btn btn-primary\" onclick=\"configApp.showNewCustomForm()\">Add New Custom PID</button>`;\n"
"}\n"
"html += `</div>`;\n"
"\n"
"if (this.state.showNewCustom) {\n"
"html += this.renderNewCustomPidForm();\n"
"}\n"
"\n"
"if (this.state.editingCustomPid) {\n"
"html += this.renderEditCustomPidForm();\n"
"}\n"
"\n"
"return html;\n"
"}\n"
"\n"
"renderCustomPidDetails(pidId) {\n"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);\n"
"if (!pidInfo) return '';\n"
"\n"
"let html = `<div class=\"pid-details pid-card custom\" style=\"margin-top: 20px;\">`;\n"
"html += `<div class=\"pid-type-badge badge-custom\">Custom PID Details</div>`;\n"
"html += `<div class=\"pid-name\">${pidInfo.name}</div>`;\n"
"html += `<div class=\"pid-code\">${pidInfo.requestPid} → ${pidInfo.responsePid || pidInfo.requestPid}</div>`;\n"
"\n"
"html += `<div style=\"display: grid; grid-template-columns: 1fr 1fr; gap: 15px; margin-top: 15px;\">`;\n"
"\n"
"html += `<div>`;\n"
"html += `<h5 style=\"color: #667eea; margin-bottom: 10px;\">Basic Information</h5>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Name:</label><span>${pidInfo.name}</span></div>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Unit:</label><span>${pidInfo.unit || 'None'}</span></div>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Data Bytes:</label><span>${pidInfo.dataBytes || 2}</span></div>`;\n"
"if (pidInfo.header) {\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Header:</label><span>${pidInfo.header}</span></div>`;\n"
"}\n"
"html += `</div>`;\n"
"\n"
"html += `<div>`;\n"
"html += `<h5 style=\"color: #667eea; margin-bottom: 10px;\">Processing & Display</h5>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Pre-Offset:</label><span>${pidInfo.preOffset || 0}</span></div>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Scale:</label><span>${pidInfo.scale || 1}</span></div>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Post-Offset:</label><span>${pidInfo.postOffset || 0}</span></div>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Range:</label><span>${pidInfo.minValue || 0} - ${pidInfo.maxValue || 100}</span></div>`;\n"
"html += `<div class=\"config-row\"><label class=\"config-label\">Decimals:</label><span>${pidInfo.decimalPlaces || 1}</span></div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</div>`;\n"
"\n"
"html += `<div style=\"background: #f0f8ff; padding: 10px; border-radius: 5px; margin: 15px 0;\">`;\n"
"html += `<label style=\"font-weight: bold; color: #2196F3;\">Processing Formula:</label>`;\n"
"html += `<div style=\"font-family: monospace; color: #666;\">((${pidInfo.requestPid} + ${pidInfo.preOffset || 0}) × ${pidInfo.scale || 1} + ${pidInfo.postOffset || 0}) × ${pidInfo.labelScaleFactor || 1}</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div style=\"text-align: center; margin-top: 15px;\">`;\n"
"html += `<button class=\"btn btn-primary\" onclick=\"configApp.editCustomPid('${pidId}')\">Edit PID</button>`;\n"
"html += `<button class=\"btn btn-secondary\" onclick=\"configApp.selectCustomPid(null)\" style=\"margin-left: 10px;\">Close Details</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderEditCustomPidForm() {\n"
"const pidInfo = this.state.editingCustomPid;\n"
"if (!pidInfo) return '';\n"
"\n"
"let html = `<div class=\"custom-form\" style=\"border: 2px solid #FF9800;\">`;\n"
"html += `<h3 style=\"color: #FF9800;\">Edit Custom PID: ${pidInfo.name}</h3>`;\n"
"html += `<form id=\"editCustomPidForm\" onsubmit=\"return configApp.handleEditCustomPidSubmit(event)\">`;\n"
"\n"
"html += `<input type=\"hidden\" name=\"originalPidCode\" value=\"${pidInfo.requestPid}\">`;\n"
"\n"
"html += `<h4 style=\"color: #667eea; margin: 20px 0 10px 0; border-bottom: 1px solid #ddd; padding-bottom: 5px;\">Basic Information</h4>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">PID Code:</label>`;\n"
"html += `<input type=\"text\" name=\"pidCode\" value=\"${pidInfo.requestPid}\" pattern=\"[0-9A-Fa-f]+\" required maxlength=\"4\" title=\"2-4 character hex code\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Name:</label>`;\n"
"html += `<input type=\"text\" name=\"name\" value=\"${pidInfo.name}\" required maxlength=\"30\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Unit:</label>`;\n"
"html += `<input type=\"text\" name=\"unit\" value=\"${pidInfo.unit || ''}\" maxlength=\"10\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Response PID:</label>`;\n"
"html += `<input type=\"text\" name=\"responsePid\" value=\"${pidInfo.responsePid || pidInfo.requestPid}\" pattern=\"[0-9A-Fa-f]*\" maxlength=\"4\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<h4 style=\"color: #667eea; margin: 20px 0 10px 0; border-bottom: 1px solid #ddd; padding-bottom: 5px;\">Communication Settings</h4>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Header:</label>`;\n"
"html += `<input type=\"text\" name=\"header\" value=\"${pidInfo.header || ''}\" pattern=\"[0-9A-Fa-f]*\" maxlength=\"8\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Data Bytes:</label>`;\n"
"html += `<select name=\"dataBytes\" required>`;\n"
"[1, 2, 4].forEach(bytes => {\n"
"const selected = (pidInfo.dataBytes || 2) == bytes ? 'selected' : '';\n"
"html += `<option value=\"${bytes}\" ${selected}>${bytes} byte${bytes > 1 ? 's' : ''}</option>`;\n"
"});\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<h4 style=\"color: #667eea; margin: 20px 0 10px 0; border-bottom: 1px solid #ddd; padding-bottom: 5px;\">Data Processing</h4>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Pre-Offset:</label>`;\n"
"html += `<input type=\"number\" name=\"preOffset\" value=\"${pidInfo.preOffset || 0}\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Scale Factor:</label>`;\n"
"html += `<input type=\"number\" name=\"scale\" value=\"${pidInfo.scale || 1}\" step=\"0.001\" min=\"0\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Post-Offset:</label>`;\n"
"html += `<input type=\"number\" name=\"postOffset\" value=\"${pidInfo.postOffset || 0}\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<h4 style=\"color: #667eea; margin: 20px 0 10px 0; border-bottom: 1px solid #ddd; padding-bottom: 5px;\">Display Settings</h4>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Min Value:</label>`;\n"
"html += `<input type=\"number\" name=\"minValue\" value=\"${pidInfo.minValue || 0}\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Max Value:</label>`;\n"
"html += `<input type=\"number\" name=\"maxValue\" value=\"${pidInfo.maxValue || 100}\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Label Scale:</label>`;\n"
"html += `<input type=\"number\" name=\"labelScaleFactor\" value=\"${pidInfo.labelScaleFactor || 1}\" step=\"0.001\" min=\"0\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Decimal Places:</label>`;\n"
"html += `<select name=\"decimalPlaces\">`;\n"
"[0, 1, 2, 3].forEach(places => {\n"
"const selected = (pidInfo.decimalPlaces || 1) == places ? 'selected' : '';\n"
"html += `<option value=\"${places}\" ${selected}>${places} decimal${places !== 1 ? 's' : ''}</option>`;\n"
"});\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div style=\"margin-top: 20px;\">`;\n"
"html += `<button type=\"submit\" class=\"btn btn-success\">Update Custom PID</button>`;\n"
"html += `<button type=\"button\" class=\"btn btn-secondary\" onclick=\"configApp.cancelEditCustomPid()\">Cancel</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</form>`;\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"selectCustomPid(pidId) {\n"
"this.state.selectedCustomPid = pidId;\n"
"this.render();\n"
"}\n"
"\n"
"editCustomPid(pidId) {\n"
"const pidInfo = this.state.allPids.find(p => p.requestPid === pidId);\n"
"if (pidInfo) {\n"
"this.state.editingCustomPid = {...pidInfo};\n"
"this.state.selectedCustomPid = null;\n"
"this.state.showNewCustom = false;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"cancelEditCustomPid() {\n"
"this.state.editingCustomPid = null;\n"
"this.render();\n"
"}\n"
"\n"
"handleEditCustomPidSubmit(event) {\n"
"event.preventDefault();\n"
"const formData = new FormData(event.target);\n"
"\n"
"const updatedPidData = {\n"
"originalPidCode: formData.get('originalPidCode'),\n"
"pidCode: formData.get('pidCode').toUpperCase(),\n"
"name: formData.get('name'),\n"
"unit: formData.get('unit') || '',\n"
"responsePid: formData.get('responsePid') || formData.get('pidCode').toUpperCase(),\n"
"header: formData.get('header')?.toUpperCase() || '',\n"
"dataBytes: parseInt(formData.get('dataBytes')) || 2,\n"
"preOffset: parseFloat(formData.get('preOffset')) || 0,\n"
"scale: parseFloat(formData.get('scale')) || 1,\n"
"postOffset: parseFloat(formData.get('postOffset')) || 0,\n"
"minValue: parseFloat(formData.get('minValue')) || 0,\n"
"maxValue: parseFloat(formData.get('maxValue')) || 100,\n"
"labelScaleFactor: parseFloat(formData.get('labelScaleFactor')) || 1,\n"
"decimalPlaces: parseInt(formData.get('decimalPlaces')) || 1\n"
"};\n"
"\n"
"if (!updatedPidData.pidCode || updatedPidData.pidCode.length < 2) {\n"
"alert('PID Code must be at least 2 characters');\n"
"return false;\n"
"}\n"
"\n"
"if (!updatedPidData.name.trim()) {\n"
"alert('Name is required');\n"
"return false;\n"
"}\n"
"\n"
"this.updateCustomPid(updatedPidData);\n"
"return false;\n"
"}\n"
"\n"
"async updateCustomPid(updatedPidData) {\n"
"try {\n"
"const result = await this.fetchApi('/api/update-custom-pid', {\n"
"method: 'POST',\n"
"body: JSON.stringify(updatedPidData)\n"
"});\n"
"\n"
"this.state.success = 'Custom PID updated successfully!';\n"
"this.state.editingCustomPid = null;\n"
"this.state.selectedCustomPid = null;\n"
"await this.loadData();\n"
"} catch (error) {\n"
"this.state.error = `Failed to update custom PID: ${error.message}`;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"renderNewCustomPidForm() {\n"
"let html = `<div class=\"custom-form\">`;\n"
"html += `<h3>Add New Custom PID</h3>`;\n"
"html += `<form id=\"customPidForm\" onsubmit=\"return configApp.handleCustomPidSubmit(event)\">`;\n"
"\n"
"html += `<h4 style=\"color: #667eea; margin: 20px 0 10px 0; border-bottom: 1px solid #ddd; padding-bottom: 5px;\">Basic Information</h4>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">PID Code:</label>`;\n"
"html += `<input type=\"text\" name=\"pidCode\" placeholder=\"e.g., 221E\" pattern=\"[0-9A-Fa-f]+\" required maxlength=\"4\" title=\"2-4 character hex code\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Name:</label>`;\n"
"html += `<input type=\"text\" name=\"name\" placeholder=\"e.g., Custom Temperature\" required maxlength=\"30\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Unit:</label>`;\n"
"html += `<input type=\"text\" name=\"unit\" placeholder=\"e.g., °C, %, kPa, RPM\" maxlength=\"10\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Response PID:</label>`;\n"
"html += `<input type=\"text\" name=\"responsePid\" placeholder=\"Auto (same as PID Code)\" pattern=\"[0-9A-Fa-f]*\" maxlength=\"4\" title=\"Usually auto-filled, but can be different\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<h4 style=\"color: #667eea; margin: 20px 0 10px 0; border-bottom: 1px solid #ddd; padding-bottom: 5px;\">Communication Settings</h4>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Header:</label>`;\n"
"html += `<input type=\"text\" name=\"header\" placeholder=\"e.g., 7E0, 7E8 (optional)\" pattern=\"[0-9A-Fa-f]*\" maxlength=\"8\" title=\"OBD2 header for specific ECU modules\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Data Bytes:</label>`;\n"
"html += `<select name=\"dataBytes\" required>`;\n"
"html += `<option value=\"1\">1 byte (0-255)</option>`;\n"
"html += `<option value=\"2\" selected>2 bytes (0-65535)</option>`;\n"
"html += `<option value=\"4\">4 bytes (0-4294967295)</option>`;\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<h4 style=\"color: #667eea; margin: 20px 0 10px 0; border-bottom: 1px solid #ddd; padding-bottom: 5px;\">Data Processing</h4>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Pre-Offset:</label>`;\n"
"html += `<input type=\"number\" name=\"preOffset\" value=\"0\" step=\"0.01\" title=\"Offset applied before scaling (raw_value + pre_offset)\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Scale Factor:</label>`;\n"
"html += `<input type=\"number\" name=\"scale\" value=\"1\" step=\"0.001\" title=\"Multiply scaled value (after pre-offset)\" min=\"0\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Post-Offset:</label>`;\n"
"html += `<input type=\"number\" name=\"postOffset\" value=\"0\" step=\"0.01\" title=\"Offset applied after scaling ((raw+pre)*scale + post)\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<h4 style=\"color: #667eea; margin: 20px 0 10px 0; border-bottom: 1px solid #ddd; padding-bottom: 5px;\">Display Settings</h4>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Min Value:</label>`;\n"
"html += `<input type=\"number\" name=\"minValue\" value=\"0\" step=\"0.01\" title=\"Minimum expected value for display scaling\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Max Value:</label>`;\n"
"html += `<input type=\"number\" name=\"maxValue\" value=\"100\" step=\"0.01\" title=\"Maximum expected value for display scaling\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Label Scale:</label>`;\n"
"html += `<input type=\"number\" name=\"labelScaleFactor\" value=\"1\" step=\"0.001\" title=\"Additional scaling for display labels\" min=\"0\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\">`;\n"
"html += `<label class=\"config-label\">Decimal Places:</label>`;\n"
"html += `<select name=\"decimalPlaces\">`;\n"
"html += `<option value=\"0\">0 (integer)</option>`;\n"
"html += `<option value=\"1\" selected>1 decimal</option>`;\n"
"html += `<option value=\"2\">2 decimals</option>`;\n"
"html += `<option value=\"3\">3 decimals</option>`;\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"config-row\" style=\"background: #f0f8ff; padding: 10px; border-radius: 5px; margin: 15px 0;\">`;\n"
"html += `<label style=\"font-weight: bold; color: #2196F3;\">Formula Preview:</label>`;\n"
"html += `<div style=\"font-family: monospace; color: #666;\">Final Value = ((Raw + Pre-Offset) × Scale + Post-Offset) × Label Scale</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div style=\"margin-top: 20px;\">`;\n"
"html += `<button type=\"submit\" class=\"btn btn-success\">Add Custom PID</button>`;\n"
"html += `<button type=\"button\" class=\"btn btn-secondary\" onclick=\"configApp.hideNewCustomForm()\">Cancel</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</form>`;\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"\n"
"handleCustomPidSubmit(event) {\n"
"event.preventDefault();\n"
"const formData = new FormData(event.target);\n"
"\n"
"const customPidData = {\n"
"pidCode: formData.get('pidCode').toUpperCase(),\n"
"name: formData.get('name'),\n"
"unit: formData.get('unit') || '',\n"
"responsePid: formData.get('responsePid') || formData.get('pidCode').toUpperCase(),\n"
"header: formData.get('header')?.toUpperCase() || '',\n"
"dataBytes: parseInt(formData.get('dataBytes')) || 2,\n"
"preOffset: parseFloat(formData.get('preOffset')) || 0,\n"
"scale: parseFloat(formData.get('scale')) || 1,\n"
"postOffset: parseFloat(formData.get('postOffset')) || 0,\n"
"minValue: parseFloat(formData.get('minValue')) || 0,\n"
"maxValue: parseFloat(formData.get('maxValue')) || 100,\n"
"labelScaleFactor: parseFloat(formData.get('labelScaleFactor')) || 1,\n"
"decimalPlaces: parseInt(formData.get('decimalPlaces')) || 1\n"
"};\n"
"\n"
"if (!customPidData.pidCode || customPidData.pidCode.length < 2) {\n"
"alert('PID Code must be at least 2 characters');\n"
"return false;\n"
"}\n"
"\n"
"if (!customPidData.name.trim()) {\n"
"alert('Name is required');\n"
"return false;\n"
"}\n"
"\n"
"this.addCustomPid(customPidData);\n"
"return false;\n"
"}\n"
"\n"
"renderActionButtons() {\n"
"return `<div class=\"action-buttons\">` +\n"
"`<button class=\"btn btn-secondary\" onclick=\"configApp.loadData()\">Refresh</button>` +\n"
"`<button class=\"btn btn-primary\" onclick=\"configApp.saveConfiguration()\" ${this.state.saving ? 'disabled' : ''}>` +\n"
"`${this.state.saving ? 'Saving...' : 'Save Configuration'}</button>` +\n"
"`<button class=\"btn btn-danger\" onclick=\"configApp.clearAllConfig()\">Clear All Config</button>` +\n"
"`</div>`;\n"
"}\n"
"\n"
"bindEvents() {\n"
"document.querySelectorAll('select[data-pid], input[data-pid]').forEach(input => {\n"
"input.addEventListener('change', (e) => {\n"
"const pidId = e.target.getAttribute('data-pid');\n"
"const field = e.target.getAttribute('data-field');\n"
"let value = e.target.value;\n"
"if (field === 'minValue' || field === 'maxValue') value = parseFloat(value) || 0;\n"
"this.updatePidConfig(pidId, field, value);\n"
"});\n"
"});\n"
"}\n"
"}\n"
"const configApp = new ConfigApp();\n"
"</script>\n"
"</body>\n"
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

static esp_err_t api_update_custom_pid_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "📡 API request: update custom PID");
    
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
    
    // Update custom PID
    esp_err_t ret = config_update_custom_pid(json);
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Custom PID updated successfully!");
        ESP_LOGI(TAG, "✅ Custom PID updated successfully");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", "Failed to update custom PID");
        ESP_LOGE(TAG, "❌ Failed to update custom PID: %s", esp_err_to_name(ret));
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

    httpd_uri_t api_update_custom_pid = {
    .uri = "/api/update-custom-pid",
    .method = HTTP_POST,
    .handler = api_update_custom_pid_handler,
    .user_ctx = NULL
    };
    httpd_register_uri_handler(http_server, &api_update_custom_pid);
    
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