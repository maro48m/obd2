#include "web_server.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "cJSON.h"
#include "config.h"
#include "obd2.h"
#include <string.h>
#include "elm327.h"
#include "ble.h"
#include "logger.h"

static const char *TAG = "WEB_SERVER";

// Logging macros - errors always enabled, others controlled by WEB_SERVER_VERBOSE_LOGS
#if WEB_SERVER_VERBOSE_LOGS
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

// Logger API handlers
static esp_err_t api_logs_download_handler(httpd_req_t *req);
static esp_err_t api_logs_status_handler(httpd_req_t *req);
static esp_err_t api_logs_enable_handler(httpd_req_t *req);
static esp_err_t api_logs_clear_handler(httpd_req_t *req);

// =============================================================================
// REQUEST HELPERS
// =============================================================================

/**
 * @brief Reject state-changing requests that did not target the device directly.
 *
 * The AP serves its UI from 192.168.4.1 using relative paths, so a legitimate
 * request always carries that Host. A cross-site request forged by a page the
 * user has open elsewhere carries the attacker's Host instead. This is the
 * actual CSRF guard - CORS headers never were one, because a simple POST
 * reaches the handler regardless of them.
 *
 * @return ESP_OK when the request may proceed (error already sent otherwise)
 */
static esp_err_t verify_request_origin(httpd_req_t *req) {
    char host[64];

    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof(host)) != ESP_OK) {
        LOG_W(TAG, "⚠️ Rejected request without Host header");
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing Host header");
        return ESP_ERR_INVALID_ARG;
    }

    // Accept "192.168.4.1" and "192.168.4.1:80"
    size_t ip_len = strlen(DEFAULT_AP_IP);
    bool host_ok = (strncmp(host, DEFAULT_AP_IP, ip_len) == 0) &&
                   (host[ip_len] == '\0' || host[ip_len] == ':');

    if (!host_ok) {
        LOG_W(TAG, "⚠️ Rejected request with unexpected Host: %s", host);
        httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Invalid Host header");
        return ESP_ERR_INVALID_ARG;
    }

    return ESP_OK;
}

/**
 * @brief Read a complete request body into a newly allocated buffer.
 *
 * httpd_req_recv() returns at most one TCP segment, so a single call can
 * truncate the body. This loops until content_len bytes have been read.
 * On failure the HTTP error response has already been sent.
 *
 * @param req       Request to read from
 * @param max_len   Largest body accepted
 * @param out_body  Receives a NUL-terminated buffer the caller must free()
 * @return ESP_OK on success
 */
static esp_err_t recv_request_body(httpd_req_t *req, size_t max_len, char **out_body) {
    *out_body = NULL;

    size_t content_len = req->content_len;
    if (content_len == 0 || content_len > max_len) {
        LOG_E(TAG, "❌ Invalid content length: %zu (max: %zu)", content_len, max_len);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid content length");
        return ESP_ERR_INVALID_SIZE;
    }

    char *content = malloc(content_len + 1);
    if (!content) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }

    size_t total_received = 0;
    while (total_received < content_len) {
        int received = httpd_req_recv(req, content + total_received,
                                      content_len - total_received);
        if (received == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;  // recv_wait_timeout already bounds how long this can last
        }
        if (received <= 0) {
            LOG_E(TAG, "❌ Body receive failed after %zu of %zu bytes",
                  total_received, content_len);
            free(content);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Failed to receive data");
            return ESP_ERR_INVALID_STATE;
        }
        total_received += (size_t)received;
    }

    content[total_received] = '\0';
    LOG_I(TAG, "📥 Received request body (%zu bytes)", total_received);

    *out_body = content;
    return ESP_OK;
}

/**
 * @brief Read and parse a JSON object body in one step.
 *
 * On failure the HTTP error response has already been sent.
 *
 * @param out_json Receives a cJSON object the caller must cJSON_Delete()
 */
static esp_err_t recv_json_object_body(httpd_req_t *req, size_t max_len, cJSON **out_json) {
    *out_json = NULL;

    char *content = NULL;
    esp_err_t ret = recv_request_body(req, max_len, &content);
    if (ret != ESP_OK) {
        return ret;
    }

    cJSON *json = cJSON_Parse(content);
    free(content);

    if (!json || !cJSON_IsObject(json)) {
        if (json) cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON format");
        return ESP_ERR_INVALID_STATE;
    }

    *out_json = json;
    return ESP_OK;
}

// =============================================================================
// HTTP REQUEST HANDLERS
// =============================================================================

/**
 * @brief Enhanced configuration page with complete functionality
 */
static esp_err_t config_page_handler(httpd_req_t *req) {
    LOG_I(TAG, "🌐 HTTP request received for enhanced configuration page");
    
    const char* html_content = 
"<!DOCTYPE html>\n"
"<html lang=\"en\">\n"
"<head>\n"
"<meta charset=\"UTF-8\">\n"
"<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0, user-scalable=no, viewport-fit=cover\">\n"
"<title>OBD2 Mobile Config</title>\n"
"<style>\n"
"/* Complete Mobile-First OBD2 Config Interface - No Desktop Compromises! */\n"
"* {\n"
"  margin: 0;\n"
"  padding: 0;\n"
"  box-sizing: border-box;\n"
"  -webkit-tap-highlight-color: transparent;\n"
"}\n"
"\n"
"body {\n"
"  font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;\n"
"  background: #f5f6fa;\n"
"  color: #2c3e50;\n"
"  line-height: 1.4;\n"
"  overflow-x: hidden;\n"
"  user-select: none;\n"
"  -webkit-user-select: none;\n"
"  padding-top: env(safe-area-inset-top);\n"
"  padding-bottom: env(safe-area-inset-bottom);\n"
"}\n"
"\n"
".container {\n"
"  max-width: 100vw;\n"
"  min-height: 100vh;\n"
"  padding: 0;\n"
"  margin: 0;\n"
"  display: flex;\n"
"  flex-direction: column;\n"
"}\n"
"\n"
"/* MOBILE NAVIGATION */\n"
".mobile-nav {\n"
"  display: flex;\n"
"  background: white;\n"
"  border-bottom: 1px solid #e1e8ed;\n"
"  position: sticky;\n"
"  top: env(safe-area-inset-top);\n"
"  z-index: 100;\n"
"  box-shadow: 0 2px 10px rgba(0,0,0,0.1);\n"
"}\n"
"\n"
".nav-tab {\n"
"  flex: 1;\n"
"  display: flex;\n"
"  flex-direction: column;\n"
"  align-items: center;\n"
"  padding: 12px 8px;\n"
"  cursor: pointer;\n"
"  transition: all 0.2s ease;\n"
"  position: relative;\n"
"  min-height: 70px;\n"
"}\n"
"\n"
".nav-tab.active {\n"
"  background: #667eea;\n"
"  color: white;\n"
"}\n"
"\n"
".nav-tab:not(.active):active {\n"
"  background: #f1f3f4;\n"
"  transform: scale(0.98);\n"
"}\n"
"\n"
".nav-icon {\n"
"  font-size: 24px;\n"
"  margin-bottom: 4px;\n"
"}\n"
"\n"
".nav-label {\n"
"  font-size: 12px;\n"
"  font-weight: 600;\n"
"  text-align: center;\n"
"}\n"
"\n"
".nav-badge {\n"
"  position: absolute;\n"
"  top: 8px;\n"
"  right: 8px;\n"
"  background: #ff4757;\n"
"  color: white;\n"
"  font-size: 10px;\n"
"  font-weight: bold;\n"
"  border-radius: 10px;\n"
"  min-width: 18px;\n"
"  height: 18px;\n"
"  display: flex;\n"
"  align-items: center;\n"
"  justify-content: center;\n"
"  padding: 0 4px;\n"
"}\n"
"\n"
"/* SCREEN CONTENT */\n"
".screen-content {\n"
"  flex: 1;\n"
"  padding: 20px 16px 100px; /* Bottom padding for fixed actions */\n"
"  max-width: 100vw;\n"
"  overflow-x: hidden;\n"
"}\n"
"\n"
".screen-header {\n"
"  text-align: center;\n"
"  margin-bottom: 24px;\n"
"  padding-bottom: 16px;\n"
"  border-bottom: 2px solid #e1e8ed;\n"
"}\n"
"\n"
".screen-header h1 {\n"
"  font-size: 28px;\n"
"  font-weight: 700;\n"
"  color: #2c3e50;\n"
"  margin-bottom: 8px;\n"
"}\n"
"\n"
".screen-header p {\n"
"  color: #7f8c8d;\n"
"  font-size: 16px;\n"
"}\n"
"\n"
"/* LOADING */\n"
".mobile-loading {\n"
"  display: flex;\n"
"  flex-direction: column;\n"
"  align-items: center;\n"
"  justify-content: center;\n"
"  height: 100vh;\n"
"  background: #f5f6fa;\n"
"}\n"
"\n"
".loading-spinner {\n"
"  width: 50px;\n"
"  height: 50px;\n"
"  border: 4px solid #e1e8ed;\n"
"  border-top: 4px solid #667eea;\n"
"  border-radius: 50%;\n"
"  animation: spin 1s linear infinite;\n"
"  margin-bottom: 20px;\n"
"}\n"
"\n"
"@keyframes spin {\n"
"  0% { transform: rotate(0deg); }\n"
"  100% { transform: rotate(360deg); }\n"
"}\n"
"\n"
".loading-text {\n"
"  font-size: 18px;\n"
"  color: #7f8c8d;\n"
"  font-weight: 500;\n"
"}\n"
"\n"
"/* ALERTS */\n"
".mobile-alert {\n"
"  display: flex;\n"
"  align-items: center;\n"
"  padding: 16px;\n"
"  margin: 16px;\n"
"  border-radius: 12px;\n"
"  font-weight: 500;\n"
"  position: relative;\n"
"  box-shadow: 0 4px 12px rgba(0,0,0,0.1);\n"
"}\n"
"\n"
".mobile-alert.success {\n"
"  background: #d4edda;\n"
"  color: #155724;\n"
"  border: 1px solid #c3e6cb;\n"
"}\n"
"\n"
".mobile-alert.error {\n"
"  background: #f8d7da;\n"
"  color: #721c24;\n"
"  border: 1px solid #f1b0b7;\n"
"}\n"
"\n"
".alert-icon {\n"
"  font-size: 24px;\n"
"  margin-right: 12px;\n"
"}\n"
"\n"
".alert-text {\n"
"  flex: 1;\n"
"  font-size: 16px;\n"
"}\n"
"\n"
".alert-close {\n"
"  background: none;\n"
"  border: none;\n"
"  font-size: 20px;\n"
"  cursor: pointer;\n"
"  padding: 4px;\n"
"  color: inherit;\n"
"}\n"
"\n"
"/* STATUS CARD (DEVICE SCREEN) */\n"
".status-card {\n"
"  background: white;\n"
"  border-radius: 16px;\n"
"  padding: 20px;\n"
"  margin-bottom: 20px;\n"
"  box-shadow: 0 4px 20px rgba(0,0,0,0.08);\n"
"  border: 1px solid #e1e8ed;\n"
"}\n"
"\n"
".status-header {\n"
"  display: flex;\n"
"  align-items: center;\n"
"  margin-bottom: 16px;\n"
"}\n"
"\n"
".status-icon {\n"
"  width: 50px;\n"
"  height: 50px;\n"
"  border-radius: 50%;\n"
"  display: flex;\n"
"  align-items: center;\n"
"  justify-content: center;\n"
"  font-size: 24px;\n"
"  font-weight: bold;\n"
"  margin-right: 16px;\n"
"}\n"
"\n"
".status-icon.connected {\n"
"  background: #d4edda;\n"
"  color: #155724;\n"
"}\n"
"\n"
".status-icon.disconnected {\n"
"  background: #f8d7da;\n"
"  color: #721c24;\n"
"}\n"
"\n"
".status-text {\n"
"  flex: 1;\n"
"}\n"
"\n"
".status-title {\n"
"  font-size: 20px;\n"
"  font-weight: 700;\n"
"  margin-bottom: 4px;\n"
"}\n"
"\n"
".status-subtitle {\n"
"  color: #7f8c8d;\n"
"  font-size: 16px;\n"
"}\n"
"\n"
".device-details {\n"
"  background: #f8f9fa;\n"
"  border-radius: 8px;\n"
"  padding: 12px 16px;\n"
"  margin-bottom: 20px;\n"
"}\n"
"\n"
".detail-row {\n"
"  display: flex;\n"
"  justify-content: space-between;\n"
"  align-items: center;\n"
"  padding: 8px 0;\n"
"  border-bottom: 1px solid #e1e8ed;\n"
"}\n"
"\n"
".detail-row:last-child {\n"
"  border-bottom: none;\n"
"}\n"
"\n"
".detail-label {\n"
"  font-weight: 600;\n"
"  color: #495057;\n"
"}\n"
"\n"
".detail-value {\n"
"  color: #2c3e50;\n"
"  font-family: monospace;\n"
"}\n"
"\n"
".saved-device-info {\n"
"  background: #f8f9fa;\n"
"  padding: 16px;\n"
"  border-radius: 8px;\n"
"  margin-top: 16px;\n"
"}\n"
"\n"
".help-text {\n"
"  color: #7f8c8d;\n"
"  font-style: italic;\n"
"  text-align: center;\n"
"  padding: 20px;\n"
"  line-height: 1.5;\n"
"}\n"
"\n"
"/* INFO CARD (LOGS SCREEN) */\n"
".info-card {\n"
"  background: white;\n"
"  border-radius: 16px;\n"
"  padding: 20px;\n"
"  margin-bottom: 20px;\n"
"  box-shadow: 0 4px 20px rgba(0,0,0,0.08);\n"
"  border: 1px solid #e1e8ed;\n"
"}\n"
"\n"
".info-card h3 {\n"
"  font-size: 18px;\n"
"  margin-bottom: 12px;\n"
"  color: #2c3e50;\n"
"}\n"
"\n"
".info-card p {\n"
"  color: #7f8c8d;\n"
"  font-size: 14px;\n"
"  line-height: 1.5;\n"
"}\n"
"\n"
".storage-bar {\n"
"  height: 12px;\n"
"  background: #e9ecef;\n"
"  border-radius: 6px;\n"
"  overflow: hidden;\n"
"  margin-bottom: 8px;\n"
"}\n"
"\n"
".storage-fill {\n"
"  height: 100%;\n"
"  background: linear-gradient(90deg, #667eea, #764ba2);\n"
"  border-radius: 6px;\n"
"  transition: width 0.3s ease;\n"
"}\n"
"\n"
".storage-text {\n"
"  font-size: 14px;\n"
"  color: #7f8c8d;\n"
"  text-align: center;\n"
"}\n"
"\n"
".logs-actions {\n"
"  display: flex;\n"
"  flex-direction: column;\n"
"  gap: 12px;\n"
"}\n"
"\n"
".status-info {\n"
"  flex: 1;\n"
"}\n"
"\n"
"/* QUICK STATS */\n"
".quick-stats {\n"
"  display: flex;\n"
"  gap: 12px;\n"
"  margin-bottom: 24px;\n"
"}\n"
"\n"
".stat-card {\n"
"  flex: 1;\n"
"  background: white;\n"
"  border-radius: 12px;\n"
"  padding: 20px;\n"
"  text-align: center;\n"
"  box-shadow: 0 2px 10px rgba(0,0,0,0.05);\n"
"  border: 1px solid #e1e8ed;\n"
"}\n"
"\n"
".stat-number {\n"
"  font-size: 32px;\n"
"  font-weight: 800;\n"
"  color: #667eea;\n"
"  margin-bottom: 4px;\n"
"}\n"
"\n"
".stat-label {\n"
"  color: #7f8c8d;\n"
"  font-size: 14px;\n"
"  font-weight: 600;\n"
"  text-transform: uppercase;\n"
"  letter-spacing: 0.5px;\n"
"}\n"
"\n"
"/* ACTION BUTTONS */\n"
".action-btn {\n"
"  width: 100%;\n"
"  padding: 18px 24px;\n"
"  border: none;\n"
"  border-radius: 12px;\n"
"  font-size: 18px;\n"
"  font-weight: 600;\n"
"  cursor: pointer;\n"
"  transition: all 0.2s ease;\n"
"  display: flex;\n"
"  align-items: center;\n"
"  justify-content: center;\n"
"  margin-bottom: 12px;\n"
"  box-shadow: 0 4px 12px rgba(0,0,0,0.1);\n"
"}\n"
"\n"
".action-btn:active {\n"
"  transform: scale(0.98);\n"
"}\n"
"\n"
".action-btn.primary {\n"
"  background: #667eea;\n"
"  color: white;\n"
"}\n"
"\n"
".action-btn.warning {\n"
"  background: #ffa502;\n"
"  color: white;\n"
"}\n"
"\n"
".action-btn.large {\n"
"  font-size: 20px;\n"
"  padding: 22px 24px;\n"
"}\n"
"\n"
"/* MOBILE PID CARDS */\n"
".configured-pids h3,\n"
".custom-pids-list h3 {\n"
"  font-size: 20px;\n"
"  color: #2c3e50;\n"
"  margin-bottom: 16px;\n"
"  font-weight: 700;\n"
"}\n"
"\n"
".mobile-pid-card,\n"
".mobile-custom-card {\n"
"  background: white;\n"
"  border-radius: 12px;\n"
"  padding: 16px;\n"
"  margin-bottom: 12px;\n"
"  box-shadow: 0 2px 10px rgba(0,0,0,0.05);\n"
"  border: 2px solid transparent;\n"
"  cursor: pointer;\n"
"  transition: all 0.2s ease;\n"
"}\n"
"\n"
".mobile-pid-card:active,\n"
".mobile-custom-card:active {\n"
"  transform: scale(0.98);\n"
"}\n"
"\n"
".mobile-pid-card.selected,\n"
".mobile-custom-card.selected {\n"
"  border-color: #667eea;\n"
"  box-shadow: 0 4px 16px rgba(102, 126, 234, 0.2);\n"
"}\n"
"\n"
".pid-header,\n"
".custom-header {\n"
"  display: flex;\n"
"  justify-content: space-between;\n"
"  align-items: center;\n"
"  margin-bottom: 12px;\n"
"}\n"
"\n"
".pid-title,\n"
".custom-title {\n"
"  font-size: 18px;\n"
"  font-weight: 700;\n"
"  color: #2c3e50;\n"
"  flex: 1;\n"
"}\n"
"\n"
".pid-code,\n"
".custom-code {\n"
"  background: #f1f3f4;\n"
"  color: #495057;\n"
"  padding: 4px 8px;\n"
"  border-radius: 6px;\n"
"  font-family: monospace;\n"
"  font-weight: 600;\n"
"  font-size: 14px;\n"
"}\n"
"\n"
".pid-quick-info,\n"
".custom-info {\n"
"  display: flex;\n"
"  justify-content: space-between;\n"
"  align-items: center;\n"
"  margin-bottom: 12px;\n"
"  padding: 8px 0;\n"
"  border-top: 1px solid #f1f3f4;\n"
"  border-bottom: 1px solid #f1f3f4;\n"
"}\n"
"\n"
".pid-unit,\n"
".pid-range {\n"
"  color: #7f8c8d;\n"
"  font-size: 14px;\n"
"}\n"
"\n"
".info-item {\n"
"  display: flex;\n"
"  justify-content: space-between;\n"
"  margin-bottom: 4px;\n"
"}\n"
"\n"
".info-label {\n"
"  color: #7f8c8d;\n"
"  font-size: 14px;\n"
"}\n"
"\n"
".info-value {\n"
"  color: #2c3e50;\n"
"  font-weight: 600;\n"
"  font-size: 14px;\n"
"}\n"
"\n"
".pid-actions,\n"
".custom-actions {\n"
"  display: flex;\n"
"  align-items: center;\n"
"  gap: 8px;\n"
"}\n"
"\n"
".mobile-display-select {\n"
"  flex: 1;\n"
"  padding: 8px 12px;\n"
"  border: 1px solid #e1e8ed;\n"
"  border-radius: 8px;\n"
"  background: white;\n"
"  font-size: 14px;\n"
"}\n"
"\n"
".remove-btn,\n"
".edit-btn,\n"
".delete-btn {\n"
"  padding: 8px 12px;\n"
"  border: none;\n"
"  border-radius: 8px;\n"
"  font-weight: 600;\n"
"  cursor: pointer;\n"
"  font-size: 14px;\n"
"  transition: all 0.2s ease;\n"
"}\n"
"\n"
".remove-btn {\n"
"  background: #ff4757;\n"
"  color: white;\n"
"}\n"
"\n"
".edit-btn {\n"
"  background: #667eea;\n"
"  color: white;\n"
"  flex: 1;\n"
"}\n"
"\n"
".delete-btn {\n"
"  background: #ff4757;\n"
"  color: white;\n"
"  flex: 1;\n"
"}\n"
"\n"
"/* ADD PIDS INTERFACE */\n"
".mobile-add-pids {\n"
"  background: white;\n"
"  border-radius: 16px;\n"
"  padding: 20px;\n"
"  margin-bottom: 20px;\n"
"  box-shadow: 0 4px 20px rgba(0,0,0,0.08);\n"
"}\n"
"\n"
".add-header {\n"
"  display: flex;\n"
"  justify-content: space-between;\n"
"  align-items: center;\n"
"  margin-bottom: 20px;\n"
"  padding-bottom: 16px;\n"
"  border-bottom: 1px solid #e1e8ed;\n"
"}\n"
"\n"
".add-header h3 {\n"
"  font-size: 20px;\n"
"  color: #2c3e50;\n"
"  font-weight: 700;\n"
"}\n"
"\n"
".close-btn {\n"
"  background: #f1f3f4;\n"
"  border: none;\n"
"  width: 32px;\n"
"  height: 32px;\n"
"  border-radius: 50%;\n"
"  font-size: 18px;\n"
"  cursor: pointer;\n"
"  display: flex;\n"
"  align-items: center;\n"
"  justify-content: center;\n"
"}\n"
"\n"
".available-count {\n"
"  background: #e8f4f8;\n"
"  color: #2196F3;\n"
"  padding: 12px;\n"
"  border-radius: 8px;\n"
"  text-align: center;\n"
"  font-weight: 600;\n"
"  margin-bottom: 20px;\n"
"}\n"
"\n"
".pids-grid {\n"
"  display: grid;\n"
"  grid-template-columns: repeat(auto-fill, minmax(150px, 1fr));\n"
"  gap: 12px;\n"
"}\n"
"\n"
".add-pid-card {\n"
"  background: #f8f9fa;\n"
"  border: 1px solid #e1e8ed;\n"
"  border-radius: 12px;\n"
"  padding: 16px 12px;\n"
"  text-align: center;\n"
"  cursor: pointer;\n"
"  transition: all 0.2s ease;\n"
"}\n"
"\n"
".add-pid-card:active {\n"
"  transform: scale(0.98);\n"
"  background: #667eea;\n"
"  color: white;\n"
"}\n"
"\n"
".add-pid-code {\n"
"  font-family: monospace;\n"
"  font-weight: 700;\n"
"  font-size: 16px;\n"
"  margin-bottom: 4px;\n"
"  color: #2c3e50;\n"
"}\n"
"\n"
".add-pid-name {\n"
"  font-size: 14px;\n"
"  font-weight: 600;\n"
"  margin-bottom: 4px;\n"
"  color: #495057;\n"
"  line-height: 1.2;\n"
"}\n"
"\n"
".add-pid-unit {\n"
"  font-size: 12px;\n"
"  color: #7f8c8d;\n"
"}\n"
"\n"
"/* DETAILS PANEL */\n"
".mobile-details-panel {\n"
"  background: white;\n"
"  border-radius: 16px;\n"
"  margin-top: 20px;\n"
"  box-shadow: 0 4px 20px rgba(0,0,0,0.08);\n"
"  overflow: hidden;\n"
"}\n"
"\n"
".details-header {\n"
"  background: #667eea;\n"
"  color: white;\n"
"  padding: 20px;\n"
"  display: flex;\n"
"  justify-content: space-between;\n"
"  align-items: center;\n"
"}\n"
"\n"
".details-header h3 {\n"
"  font-size: 18px;\n"
"  font-weight: 700;\n"
"}\n"
"\n"
".close-details {\n"
"  background: rgba(255,255,255,0.2);\n"
"  border: none;\n"
"  width: 32px;\n"
"  height: 32px;\n"
"  border-radius: 50%;\n"
"  color: white;\n"
"  font-size: 16px;\n"
"  cursor: pointer;\n"
"  display: flex;\n"
"  align-items: center;\n"
"  justify-content: center;\n"
"}\n"
"\n"
".details-content {\n"
"  padding: 20px;\n"
"}\n"
"\n"
".detail-section {\n"
"  margin-bottom: 24px;\n"
"}\n"
"\n"
".detail-section:last-child {\n"
"  margin-bottom: 0;\n"
"}\n"
"\n"
".detail-section h4 {\n"
"  font-size: 16px;\n"
"  color: #667eea;\n"
"  font-weight: 700;\n"
"  margin-bottom: 12px;\n"
"  padding-bottom: 8px;\n"
"  border-bottom: 2px solid #f1f3f4;\n"
"}\n"
"\n"
".detail-item {\n"
"  display: flex;\n"
"  justify-content: space-between;\n"
"  align-items: center;\n"
"  padding: 12px 0;\n"
"  border-bottom: 1px solid #f8f9fa;\n"
"}\n"
"\n"
".detail-item:last-child {\n"
"  border-bottom: none;\n"
"}\n"
"\n"
".detail-label {\n"
"  font-weight: 600;\n"
"  color: #495057;\n"
"  font-size: 14px;\n"
"}\n"
"\n"
".detail-value {\n"
"  color: #2c3e50;\n"
"  font-weight: 600;\n"
"  font-size: 14px;\n"
"  text-align: right;\n"
"}\n"
"\n"
".detail-select {\n"
"  padding: 8px 12px;\n"
"  border: 1px solid #e1e8ed;\n"
"  border-radius: 6px;\n"
"  background: white;\n"
"  font-size: 14px;\n"
"}\n"
"\n"
".formula-section {\n"
"  background: #f0f8ff;\n"
"  border: 1px solid #e1f5fe;\n"
"  border-radius: 8px;\n"
"  padding: 16px;\n"
"  margin-top: 16px;\n"
"}\n"
"\n"
".formula-section h4 {\n"
"  color: #1976d2;\n"
"  margin-bottom: 8px;\n"
"  border: none;\n"
"  padding: 0;\n"
"}\n"
"\n"
".formula-text {\n"
"  font-family: monospace;\n"
"  color: #424242;\n"
"  font-size: 14px;\n"
"  line-height: 1.4;\n"
"  word-break: break-all;\n"
"}\n"
"\n"
".details-actions {\n"
"  padding: 16px 20px;\n"
"  background: #f8f9fa;\n"
"  border-top: 1px solid #e1e8ed;\n"
"}\n"
"\n"
"/* EMPTY STATES */\n"
".empty-state,\n"
".no-more-pids {\n"
"  text-align: center;\n"
"  padding: 40px 20px;\n"
"  background: white;\n"
"  border-radius: 16px;\n"
"  box-shadow: 0 2px 10px rgba(0,0,0,0.05);\n"
"}\n"
"\n"
".empty-icon {\n"
"  font-size: 48px;\n"
"  margin-bottom: 16px;\n"
"}\n"
"\n"
".empty-state h3,\n"
".no-more-pids h3 {\n"
"  color: #2c3e50;\n"
"  font-size: 20px;\n"
"  margin-bottom: 8px;\n"
"  font-weight: 700;\n"
"}\n"
"\n"
".empty-state p,\n"
".no-more-pids p {\n"
"  color: #7f8c8d;\n"
"  font-size: 16px;\n"
"  line-height: 1.4;\n"
"}\n"
"\n"
"/* MOBILE FORMS */\n"
".mobile-form {\n"
"  background: white;\n"
"  border-radius: 16px;\n"
"  margin-bottom: 20px;\n"
"  box-shadow: 0 4px 20px rgba(0,0,0,0.08);\n"
"  overflow: hidden;\n"
"}\n"
"\n"
".form-header {\n"
"  background: #667eea;\n"
"  color: white;\n"
"  padding: 20px;\n"
"  display: flex;\n"
"  justify-content: space-between;\n"
"  align-items: center;\n"
"}\n"
"\n"
".form-header h3 {\n"
"  font-size: 20px;\n"
"  font-weight: 700;\n"
"  margin: 0;\n"
"}\n"
"\n"
".form-header .close-btn {\n"
"  background: rgba(255,255,255,0.2);\n"
"  color: white;\n"
"}\n"
"\n"
".form-section {\n"
"  padding: 20px;\n"
"  border-bottom: 1px solid #f1f3f4;\n"
"}\n"
"\n"
".form-section:last-child {\n"
"  border-bottom: none;\n"
"}\n"
"\n"
".form-section h4 {\n"
"  font-size: 16px;\n"
"  font-weight: 700;\n"
"  color: #2c3e50;\n"
"  margin-bottom: 16px;\n"
"  padding-bottom: 8px;\n"
"  border-bottom: 2px solid #f8f9fa;\n"
"  display: flex;\n"
"  align-items: center;\n"
"  gap: 8px;\n"
"}\n"
"\n"
".form-group {\n"
"  margin-bottom: 20px;\n"
"}\n"
"\n"
".form-group:last-child {\n"
"  margin-bottom: 0;\n"
"}\n"
"\n"
".form-group label {\n"
"  display: block;\n"
"  font-weight: 600;\n"
"  color: #2c3e50;\n"
"  margin-bottom: 8px;\n"
"  font-size: 16px;\n"
"}\n"
"\n"
".form-group input,\n"
".form-group select {\n"
"  width: 100%;\n"
"  padding: 16px;\n"
"  border: 2px solid #e1e8ed;\n"
"  border-radius: 12px;\n"
"  font-size: 16px;\n"
"  background: #f8f9fa;\n"
"  color: #2c3e50;\n"
"  transition: all 0.2s ease;\n"
"  -webkit-appearance: none;\n"
"  appearance: none;\n"
"}\n"
"\n"
".form-group input:focus,\n"
".form-group select:focus {\n"
"  outline: none;\n"
"  border-color: #667eea;\n"
"  background: white;\n"
"  box-shadow: 0 0 0 3px rgba(102, 126, 234, 0.1);\n"
"}\n"
"\n"
".form-group select {\n"
"  background-image: url(\"data:image/svg+xml,%3csvg xmlns='http://www.w3.org/2000/svg' fill='none' viewBox='0 0 20 20'%3e%3cpath stroke='%236b7280' stroke-linecap='round' stroke-linejoin='round' stroke-width='1.5' d='m6 8 4 4 4-4'/%3e%3c/svg%3e\");\n"
"  background-position: right 12px center;\n"
"  background-repeat: no-repeat;\n"
"  background-size: 16px;\n"
"  padding-right: 40px;\n"
"}\n"
"\n"
".form-group small {\n"
"  display: block;\n"
"  color: #7f8c8d;\n"
"  font-size: 14px;\n"
"  margin-top: 4px;\n"
"  font-weight: 500;\n"
"}\n"
"\n"
".form-row {\n"
"  display: flex;\n"
"  gap: 12px;\n"
"  margin-bottom: 20px;\n"
"}\n"
"\n"
".form-row:last-child {\n"
"  margin-bottom: 0;\n"
"}\n"
"\n"
".form-group.half {\n"
"  flex: 1;\n"
"  margin-bottom: 0;\n"
"}\n"
"\n"
".formula-preview {\n"
"  background: linear-gradient(135deg, #f0f8ff 0%, #e1f5fe 100%);\n"
"  border: 2px solid #e1f5fe;\n"
"  border-radius: 12px;\n"
"  padding: 16px;\n"
"  margin: 20px;\n"
"}\n"
"\n"
".formula-preview h4 {\n"
"  color: #1976d2;\n"
"  font-size: 16px;\n"
"  font-weight: 700;\n"
"  margin-bottom: 8px;\n"
"  border: none;\n"
"  padding: 0;\n"
"  display: flex;\n"
"  align-items: center;\n"
"  gap: 8px;\n"
"}\n"
"\n"
".formula-display {\n"
"  font-family: 'Courier New', monospace;\n"
"  color: #424242;\n"
"  font-size: 15px;\n"
"  font-weight: 600;\n"
"  line-height: 1.4;\n"
"  word-break: break-all;\n"
"  background: white;\n"
"  padding: 12px;\n"
"  border-radius: 8px;\n"
"  border: 1px solid #e1f5fe;\n"
"}\n"
"\n"
".form-actions {\n"
"  padding: 20px;\n"
"  background: #f8f9fa;\n"
"  display: flex;\n"
"  flex-direction: column;\n"
"  gap: 12px;\n"
"}\n"
"\n"
".form-btn {\n"
"  width: 100%;\n"
"  padding: 18px 24px;\n"
"  border: none;\n"
"  border-radius: 12px;\n"
"  font-size: 18px;\n"
"  font-weight: 700;\n"
"  cursor: pointer;\n"
"  transition: all 0.2s ease;\n"
"  display: flex;\n"
"  align-items: center;\n"
"  justify-content: center;\n"
"  text-transform: uppercase;\n"
"  letter-spacing: 0.5px;\n"
"}\n"
"\n"
".form-btn:active {\n"
"  transform: scale(0.98);\n"
"}\n"
"\n"
".form-btn.primary {\n"
"  background: linear-gradient(135deg, #667eea 0%, #764ba2 100%);\n"
"  color: white;\n"
"  box-shadow: 0 4px 15px rgba(102, 126, 234, 0.3);\n"
"}\n"
"\n"
".form-btn.primary:active {\n"
"  box-shadow: 0 2px 10px rgba(102, 126, 234, 0.4);\n"
"}\n"
"\n"
".form-btn.secondary {\n"
"  background: #f1f3f4;\n"
"  color: #495057;\n"
"  border: 2px solid #e1e8ed;\n"
"}\n"
"\n"
".form-btn.secondary:active {\n"
"  background: #e9ecef;\n"
"}\n"
"\n"
"/* BOTTOM ACTIONS (FIXED) */\n"
".bottom-actions {\n"
"  position: fixed;\n"
"  bottom: 0;\n"
"  left: 0;\n"
"  right: 0;\n"
"  background: white;\n"
"  border-top: 1px solid #e1e8ed;\n"
"  padding: 12px 16px;\n"
"  display: flex;\n"
"  gap: 8px;\n"
"  z-index: 99;\n"
"  box-shadow: 0 -2px 10px rgba(0,0,0,0.1);\n"
"  padding-bottom: calc(12px + env(safe-area-inset-bottom));\n"
"}\n"
"\n"
".bottom-btn {\n"
"  flex: 1;\n"
"  background: none;\n"
"  border: 1px solid #e1e8ed;\n"
"  border-radius: 12px;\n"
"  padding: 12px 8px;\n"
"  cursor: pointer;\n"
"  transition: all 0.2s ease;\n"
"  display: flex;\n"
"  flex-direction: column;\n"
"  align-items: center;\n"
"  gap: 4px;\n"
"}\n"
"\n"
".bottom-btn:active {\n"
"  transform: scale(0.98);\n"
"  background: #f1f3f4;\n"
"}\n"
"\n"
".bottom-btn.save {\n"
"  background: #667eea;\n"
"  color: white;\n"
"  border-color: #667eea;\n"
"}\n"
"\n"
".bottom-btn.save:active {\n"
"  background: #5a6fd8;\n"
"}\n"
"\n"
".bottom-btn.danger {\n"
"  color: #ff4757;\n"
"  border-color: #ff4757;\n"
"}\n"
"\n"
".bottom-btn.saving {\n"
"  opacity: 0.7;\n"
"}\n"
"\n"
".btn-icon {\n"
"  font-size: 20px;\n"
"}\n"
"\n"
".btn-label {\n"
"  font-size: 12px;\n"
"  font-weight: 600;\n"
"}\n"
"\n"
"/* RESPONSIVE ADJUSTMENTS */\n"
"@media (max-width: 480px) {\n"
"  .form-row {\n"
"    flex-direction: column;\n"
"    gap: 0;\n"
"  }\n"
"  \n"
"  .form-group.half {\n"
"    margin-bottom: 20px;\n"
"  }\n"
"  \n"
"  .form-group.half:last-child {\n"
"    margin-bottom: 0;\n"
"  }\n"
"  \n"
"  .form-section {\n"
"    padding: 16px;\n"
"  }\n"
"  \n"
"  .formula-preview {\n"
"    margin: 16px;\n"
"    padding: 12px;\n"
"  }\n"
"  \n"
"  .screen-content {\n"
"    padding: 16px 12px 100px;\n"
"  }\n"
"  \n"
"  .quick-stats {\n"
"    flex-direction: column;\n"
"    gap: 8px;\n"
"  }\n"
"}\n"
"</style>\n"
"</head>\n"
"<body>\n"
"<div class=\"container\">\n"
"<div id=\"app\"></div>\n"
"</div>\n"
"<script>\n"
"// Custom PID templates, only from documented sources. Start bytes count from\n"
"// the first data byte after the response code (Torque letter A = 0).\n"
"// Source: github.com/JejuSoul/OBD-PIDs-for-HKMC-EVs, 003_Kona&Niro_EV_BMS.csv\n"
"const KONA_NIRO_SOURCE = 'Hyundai Kona EV / Kia Niro EV 64 kWh, BMS 7E4 (JejuSoul/OBD-PIDs-for-HKMC-EVs). Unverified on other models and BMS software versions - check before saving.';\n"
"const PID_TEMPLATES = [\n"
"{ name: 'Kona/Niro EV SOC BMS', pid: '220101', header: '7E4', unit: '%', start: 4, bytes: 1, signed: false, mask: '', scale: 0.5, min: 0, max: 100, dec: 1, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV Batt Current', pid: '220101', header: '7E4', unit: 'A', start: 10, bytes: 2, signed: true, mask: '', scale: 0.1, min: -230, max: 230, dec: 1, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV Batt Voltage', pid: '220101', header: '7E4', unit: 'V', start: 12, bytes: 2, signed: false, mask: '', scale: 0.1, min: 250, max: 420, dec: 1, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV Batt Max Temp', pid: '220101', header: '7E4', unit: '°C', start: 14, bytes: 1, signed: true, mask: '', scale: 1, min: -40, max: 80, dec: 0, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV Batt Min Temp', pid: '220101', header: '7E4', unit: '°C', start: 15, bytes: 1, signed: true, mask: '', scale: 1, min: -40, max: 80, dec: 0, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV Batt Inlet Temp', pid: '220101', header: '7E4', unit: '°C', start: 22, bytes: 1, signed: true, mask: '', scale: 1, min: -40, max: 80, dec: 0, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV Max Cell Voltage', pid: '220101', header: '7E4', unit: 'V', start: 23, bytes: 1, signed: false, mask: '', scale: 0.02, min: 2.8, max: 4.2, dec: 2, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV Min Cell Voltage', pid: '220101', header: '7E4', unit: 'V', start: 25, bytes: 1, signed: false, mask: '', scale: 0.02, min: 2.8, max: 4.2, dec: 2, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV Aux Battery 12V', pid: '220101', header: '7E4', unit: 'V', start: 29, bytes: 1, signed: false, mask: '', scale: 0.1, min: 10, max: 15, dec: 1, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV HV Charging', pid: '220101', header: '7E4', unit: '', start: 9, bytes: 1, signed: false, mask: '0x80', scale: 1, min: 0, max: 1, dec: 0, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV SOC Display', pid: '220105', header: '7E4', unit: '%', start: 31, bytes: 1, signed: false, mask: '', scale: 0.5, min: 0, max: 100, dec: 1, source: KONA_NIRO_SOURCE },\n"
"{ name: 'Kona/Niro EV SOH', pid: '220105', header: '7E4', unit: '%', start: 25, bytes: 2, signed: false, mask: '', scale: 0.1, min: 0, max: 100, dec: 1, source: KONA_NIRO_SOURCE }\n"
"];\n"
"\n"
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
"editingPid: null,\n"
"showNewCustom: false,\n"
"allPids: [],\n"
"displayedPids: [],\n"
"selectedCustomPid: null,\n"
"editingCustomPid: null,\n"
"customRev: undefined,\n"
"activeTab: 'device',\n"
"logsEnabled: false,\n"
"logsSize: 0,\n"
"logsEntries: 0,\n"
"logsMaxSize: 262144\n"
"};\n"
"this.init();\n"
"}\n"
"\n"
"async init() {\n"
"await this.loadData();\n"
"}\n"
"\n"
"async loadData() {\n"
"this.state.loading = true;\n"
"this.state.error = null;\n"
"this.render();\n"
"\n"
"try {\n"
"const [deviceStatus, allPids, displayedPids, logsStatus] = await Promise.all([\n"
"this.fetchApi('/api/device-info'),\n"
"this.fetchApi('/api/all-pids'),\n"
"this.fetchApi('/api/displayed-pids'),\n"
"this.fetchApi('/api/logs/status').catch(() => ({ enabled: false, file_size: 0, entry_count: 0, max_file_size: 262144 }))\n"
"]);\n"
"\n"
"this.state.currentDevice = deviceStatus.currentDevice || null;\n"
"this.state.savedDevice = deviceStatus.savedDevice || null;\n"
"\n"
"this.state.data = {\n"
"...deviceStatus,\n"
"totalPids: allPids?.pids?.length || 0\n"
"};\n"
"\n"
"this.state.allPids = allPids?.pids || [];\n"
"this.state.displayedPids = displayedPids?.displayedPids || [];\n"
"// Sent back with changes; the server refuses them if the PID list moved on\n"
"this.state.customRev = allPids?.customRev;\n"
"\n"
"this.state.logsEnabled = logsStatus.enabled || false;\n"
"this.state.logsSize = logsStatus.file_size || 0;\n"
"this.state.logsEntries = logsStatus.entry_count || 0;\n"
"this.state.logsMaxSize = logsStatus.max_file_size || 262144;\n"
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
"const apiError = new Error(data.message || 'API request failed');\n"
"apiError.reload = data.reload === true;\n"
"throw apiError;\n"
"}\n"
"\n"
"return data;\n"
"} catch (error) {\n"
"console.error(`API Error (${endpoint}):`, error);\n"
"throw error;\n"
"}\n"
"}\n"
"\n"
"render() {\n"
"const app = document.getElementById('app');\n"
"if (this.state.loading) {\n"
"app.innerHTML = this.renderLoading();\n"
"return;\n"
"}\n"
"\n"
"let html = '';\n"
"if (this.state.error) html += this.renderError();\n"
"if (this.state.success) html += this.renderSuccess();\n"
"\n"
"html += this.renderMobileNav();\n"
"html += this.renderCurrentScreen();\n"
"html += this.renderBottomActions();\n"
"\n"
"app.innerHTML = html;\n"
"this.bindEvents();\n"
"\n"
"if (this.state.success) {\n"
"setTimeout(() => {\n"
"this.state.success = null;\n"
"this.render();\n"
"}, 3000);\n"
"}\n"
"}\n"
"\n"
"renderLoading() {\n"
"return `\n"
"<div class=\"mobile-loading\">\n"
"<div class=\"loading-spinner\"></div>\n"
"<div class=\"loading-text\">Loading OBD2 Configuration...</div>\n"
"</div>\n"
"`;\n"
"}\n"
"\n"
"renderError() {\n"
"return `\n"
"<div class=\"mobile-alert error\">\n"
"<div class=\"alert-icon\">⚠️</div>\n"
"<div class=\"alert-text\">${this.state.error}</div>\n"
"<button class=\"alert-close\" onclick=\"configApp.state.error = null; configApp.render();\">✗</button>\n"
"</div>\n"
"`;\n"
"}\n"
"\n"
"renderSuccess() {\n"
"return `\n"
"<div class=\"mobile-alert success\">\n"
"<div class=\"alert-icon\">✅</div>\n"
"<div class=\"alert-text\">${this.state.success}</div>\n"
"</div>\n"
"`;\n"
"}\n"
"\n"
"renderMobileNav() {\n"
"const tabs = [\n"
"{ id: 'device', icon: '📱', label: 'Device', badge: null },\n"
"{ id: 'display', icon: '📊', label: 'Display', badge: this.state.displayedPids.length || null },\n"
"{ id: 'custom', icon: '⚙️', label: 'Custom', badge: this.state.allPids.filter(p => p.isCustom).length || null },\n"
"{ id: 'logs', icon: '📝', label: 'Logs', badge: this.state.logsEnabled ? '●' : null }\n"
"];\n"
"\n"
"let html = `<div class=\"mobile-nav\">`;\n"
"tabs.forEach(tab => {\n"
"const isActive = this.state.activeTab === tab.id;\n"
"const activeClass = isActive ? 'active' : '';\n"
"html += `<div class=\"nav-tab ${activeClass}\" onclick=\"configApp.switchTab('${tab.id}')\">`;\n"
"html += `<div class=\"nav-icon\">${tab.icon}</div>`;\n"
"html += `<div class=\"nav-label\">${tab.label}</div>`;\n"
"if (tab.badge) {\n"
"html += `<div class=\"nav-badge\">${tab.badge}</div>`;\n"
"}\n"
"html += `</div>`;\n"
"});\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderCurrentScreen() {\n"
"switch(this.state.activeTab) {\n"
"case 'device': return this.renderDeviceScreen();\n"
"case 'display': return this.renderDisplayScreen();\n"
"case 'custom': return this.renderCustomScreen();\n"
"case 'logs': return this.renderLogsScreen();\n"
"default: return this.renderDeviceScreen();\n"
"}\n"
"}\n"
"\n"
"renderDeviceScreen() {\n"
"const savedDevice = this.state.savedDevice;\n"
"const currentDevice = this.state.currentDevice;\n"
"\n"
"let html = `<div class=\"screen-content\">`;\n"
"html += `<div class=\"screen-header\">`;\n"
"html += `<h1>📱 Device Connection</h1>`;\n"
"html += `<p>Manage your OBD2 device connection</p>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"status-card\">`;\n"
"if (currentDevice && currentDevice.connected) {\n"
"const isSaved = savedDevice && savedDevice.address === currentDevice.address;\n"
"html += `<div class=\"status-header\">`;\n"
"html += `<div class=\"status-icon connected\">✓</div>`;\n"
"html += `<div class=\"status-text\">`;\n"
"html += `<div class=\"status-title\">Connected</div>`;\n"
"html += `<div class=\"status-subtitle\">${currentDevice.name}</div>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"device-details\">`;\n"
"html += `<div class=\"detail-row\">`;\n"
"html += `<span class=\"detail-label\">Address:</span>`;\n"
"html += `<span class=\"detail-value\">${currentDevice.address}</span>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"detail-row\">`;\n"
"html += `<span class=\"detail-label\">Saved:</span>`;\n"
"html += `<span class=\"detail-value\">${isSaved ? '✓ Yes' : '✗ No'}</span>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"if (!isSaved) {\n"
"html += `<button class=\"action-btn primary\" onclick=\"configApp.saveCurrentDevice()\">`;\n"
"html += `💾 Save This Device`;\n"
"html += `</button>`;\n"
"} else {\n"
"html += `<button class=\"action-btn warning\" onclick=\"configApp.clearCurrentDevice()\">`;\n"
"html += `🗑️ Clear Saved Device`;\n"
"html += `</button>`;\n"
"}\n"
"} else {\n"
"html += `<div class=\"status-header\">`;\n"
"html += `<div class=\"status-icon disconnected\">✗</div>`;\n"
"html += `<div class=\"status-text\">`;\n"
"html += `<div class=\"status-title\">Not Connected</div>`;\n"
"html += `<div class=\"status-subtitle\">No active device</div>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"if (savedDevice && savedDevice.address) {\n"
"html += `<div class=\"saved-device-info\">`;\n"
"html += `<p><strong>Saved Device:</strong> ${savedDevice.name || 'Unknown'}</p>`;\n"
"html += `<p><small>${savedDevice.address}</small></p>`;\n"
"html += `<button class=\"action-btn warning\" onclick=\"configApp.clearCurrentDevice()\">`;\n"
"html += `🗑️ Clear Saved Device`;\n"
"html += `</button>`;\n"
"html += `</div>`;\n"
"} else {\n"
"html += `<p class=\"help-text\">Connect to your OBD2 device and save it for automatic connection.</p>`;\n"
"}\n"
"}\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderDisplayScreen() {\n"
"let html = `<div class=\"screen-content\">`;\n"
"html += `<div class=\"screen-header\">`;\n"
"html += `<h1>📊 Display PIDs</h1>`;\n"
"html += `<p>Configure which PIDs to display</p>`;\n"
"html += `</div>`;\n"
"\n"
"const enabledCount = this.state.displayedPids.length;\n"
"const totalCount = this.state.allPids.length;\n"
"\n"
"html += `<div class=\"quick-stats\">`;\n"
"html += `<div class=\"stat-card\">`;\n"
"html += `<div class=\"stat-number\">${enabledCount}</div>`;\n"
"html += `<div class=\"stat-label\">Configured</div>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"stat-card\">`;\n"
"html += `<div class=\"stat-number\">${totalCount}</div>`;\n"
"html += `<div class=\"stat-label\">Available</div>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"if (!this.state.showAddPids && enabledCount < totalCount) {\n"
"html += `<button class=\"action-btn primary large\" onclick=\"configApp.showAdd()\">`;\n"
"html += `➕ Add PID`;\n"
"html += `</button>`;\n"
"}\n"
"\n"
"if (this.state.showAddPids) {\n"
"html += this.renderMobileAddPids();\n"
"} else {\n"
"if (enabledCount > 0) {\n"
"html += `<div class=\"configured-pids\">`;\n"
"html += `<h3>Configured PIDs</h3>`;\n"
"this.state.displayedPids.forEach(displayedPid => {\n"
"html += this.renderMobilePidCard(displayedPid.id);\n"
"});\n"
"html += `</div>`;\n"
"} else {\n"
"html += `<div class=\"empty-state\">`;\n"
"html += `<div class=\"empty-icon\">📊</div>`;\n"
"html += `<h3>No PIDs Configured</h3>`;\n"
"html += `<p>Add some PIDs to start monitoring your vehicle data</p>`;\n"
"html += `</div>`;\n"
"}\n"
"}\n"
"\n"
"if (this.state.selectedDisplayPid && !this.state.showAddPids) {\n"
"html += this.renderMobilePidDetails(this.state.selectedDisplayPid);\n"
"}\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderCustomScreen() {\n"
"let html = `<div class=\"screen-content\">`;\n"
"html += `<div class=\"screen-header\">`;\n"
"html += `<h1>⚙️ Custom PIDs</h1>`;\n"
"html += `<p>Create and manage custom PIDs</p>`;\n"
"html += `</div>`;\n"
"\n"
"const customPids = this.state.allPids.filter(pid => pid.isCustom === true);\n"
"\n"
"if (!this.state.showNewCustom && !this.state.editingCustomPid) {\n"
"html += `<button class=\"action-btn primary large\" onclick=\"configApp.showNewCustomForm()\">`;\n"
"html += `➕ Add Custom PID`;\n"
"html += `</button>`;\n"
"}\n"
"\n"
"if (this.state.showNewCustom) {\n"
"html += this.renderMobileCustomForm();\n"
"} else if (this.state.editingCustomPid) {\n"
"html += this.renderMobileEditForm();\n"
"} else {\n"
"if (customPids.length > 0) {\n"
"html += `<div class=\"custom-pids-list\">`;\n"
"html += `<h3>Your Custom PIDs</h3>`;\n"
"customPids.forEach(pid => {\n"
"html += this.renderMobileCustomCard(pid);\n"
"});\n"
"html += `</div>`;\n"
"} else {\n"
"html += `<div class=\"empty-state\">`;\n"
"html += `<div class=\"empty-icon\">⚙️</div>`;\n"
"html += `<h3>No Custom PIDs</h3>`;\n"
"html += `<p>Create custom PIDs for manufacturer-specific parameters</p>`;\n"
"html += `</div>`;\n"
"}\n"
"}\n"
"\n"
"if (this.state.selectedCustomPid && !this.state.showNewCustom && !this.state.editingCustomPid) {\n"
"html += this.renderMobileCustomDetails(this.state.selectedCustomPid);\n"
"}\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderLogsScreen() {\n"
"let html = `<div class=\"screen-content\">`;\n"
"html += `<div class=\"screen-header\">`;\n"
"html += `<h1>📝 Data Logs</h1>`;\n"
"html += `<p>Record and download OBD2 data</p>`;\n"
"html += `</div>`;\n"
"\n"
"// Status card\n"
"html += `<div class=\"status-card\">`;\n"
"html += `<div class=\"status-header\">`;\n"
"html += `<div class=\"status-icon\">${this.state.logsEnabled ? '🔴' : '⚪'}</div>`;\n"
"html += `<div class=\"status-info\">`;\n"
"html += `<div class=\"status-title\">Logging ${this.state.logsEnabled ? 'Active' : 'Inactive'}</div>`;\n"
"html += `<div class=\"status-subtitle\">${this.state.logsEntries} entries recorded</div>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"// Toggle button\n"
"const toggleClass = this.state.logsEnabled ? 'danger' : 'primary';\n"
"const toggleText = this.state.logsEnabled ? '⏹ Stop Logging' : '▶ Start Logging';\n"
"html += `<button class=\"action-btn ${toggleClass} large\" onclick=\"configApp.toggleLogging()\">${toggleText}</button>`;\n"
"html += `</div>`;\n"
"\n"
"// Storage info\n"
"html += `<div class=\"info-card\">`;\n"
"html += `<h3>📊 Storage</h3>`;\n"
"const usedKB = (this.state.logsSize / 1024).toFixed(1);\n"
"const maxKB = (this.state.logsMaxSize / 1024).toFixed(0);\n"
"const usedPercent = this.state.logsMaxSize > 0 ? ((this.state.logsSize / this.state.logsMaxSize) * 100).toFixed(1) : 0;\n"
"html += `<div class=\"storage-bar\">`;\n"
"html += `<div class=\"storage-fill\" style=\"width: ${usedPercent}%\"></div>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"storage-text\">${usedKB} KB / ${maxKB} KB (${usedPercent}%)</div>`;\n"
"html += `</div>`;\n"
"\n"
"// Actions\n"
"html += `<div class=\"info-card\">`;\n"
"html += `<h3>📥 Actions</h3>`;\n"
"html += `<div class=\"logs-actions\">`;\n"
"html += `<button class=\"action-btn primary\" onclick=\"configApp.downloadLogs()\" ${this.state.logsEntries === 0 ? 'disabled' : ''}>`;\n"
"html += `📥 Download CSV`;\n"
"html += `</button>`;\n"
"html += `<button class=\"action-btn secondary\" onclick=\"configApp.refreshLogsStatus()\">`;\n"
"html += `🔄 Refresh`;\n"
"html += `</button>`;\n"
"html += `<button class=\"action-btn danger\" onclick=\"configApp.clearLogs()\" ${this.state.logsEntries === 0 ? 'disabled' : ''}>`;\n"
"html += `🗑 Clear All`;\n"
"html += `</button>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"// Info\n"
"html += `<div class=\"info-card\">`;\n"
"html += `<h3>ℹ️ Info</h3>`;\n"
"html += `<p>Logs contain timestamp, PID name, parsed value, and raw ELM327 response for debugging.</p>`;\n"
"html += `<p style=\"margin-top:8px\">When storage is full, oldest entries are automatically removed.</p>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderMobileAddPids() {\n"
"const displayedIds = this.state.displayedPids.map(p => p.id);\n"
"// Every PID stays selectable: isSupported only becomes true once the vehicle\n"
"// has answered that PID, which cannot happen before it is on the display list\n"
"const availableToAdd = this.state.allPids.filter(p => {\n"
"return !displayedIds.includes(p.id);\n"
"});\n"
"\n"
"let html = `<div class=\"mobile-add-pids\">`;\n"
"html += `<div class=\"add-header\">`;\n"
"html += `<h3>Select PIDs to Add</h3>`;\n"
"html += `<button class=\"close-btn\" onclick=\"configApp.closeAdd()\">✗</button>`;\n"
"html += `</div>`;\n"
"\n"
"if (availableToAdd.length > 0) {\n"
"html += `<div class=\"available-count\">${availableToAdd.length} PIDs available</div>`;\n"
"html += `<div class=\"pids-grid\">`;\n"
"availableToAdd.forEach(pid => {\n"
"html += `<div class=\"add-pid-card\" onclick=\"configApp.addPid(${pid.id})\">`;\n"
"html += `<div class=\"add-pid-code\">${pid.requestPid}${pid.isSupported ? ' ✓' : ''}</div>`;\n"
"html += `<div class=\"add-pid-name\">${pid.name || 'Unknown'}</div>`;\n"
"html += `<div class=\"add-pid-unit\">${pid.unit || ''}</div>`;\n"
"html += `</div>`;\n"
"});\n"
"html += `</div>`;\n"
"} else {\n"
"html += `<div class=\"no-more-pids\">`;\n"
"html += `<div class=\"empty-icon\">📊</div>`;\n"
"html += `<h3>All Available PIDs Added!</h3>`;\n"
"html += `<p>You've added every PID from the table to your display list.</p>`;\n"
"html += `</div>`;\n"
"}\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderMobilePidCard(pidId) {\n"
"const pidInfo = this.state.allPids.find(p => p.id === pidId);\n"
"const displayedPid = this.state.displayedPids.find(p => p.id === pidId);\n"
"if (!pidInfo || !displayedPid) return '';\n"
"\n"
"const isSelected = this.state.selectedDisplayPid === pidId;\n"
"const selectedClass = isSelected ? 'selected' : '';\n"
"\n"
"let html = `<div class=\"mobile-pid-card ${selectedClass}\" onclick=\"configApp.selectDisplayPid(${pidId})\">`;\n"
"html += `<div class=\"pid-header\">`;\n"
"html += `<div class=\"pid-title\">${pidInfo.name}</div>`;\n"
"html += `<div class=\"pid-code\">${pidInfo.requestPid}</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"pid-quick-info\">`;\n"
"html += `<span class=\"pid-unit\">${pidInfo.unit || 'No unit'}</span>`;\n"
"html += `<span class=\"pid-range\">${this.formatNumber(pidInfo.minValue || 0)}-${this.formatNumber(pidInfo.maxValue || 100)}</span>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"pid-actions\">`;\n"
"html += `<select class=\"mobile-display-select\" onchange=\"configApp.updatePidConfig(${pidId}, 'displayType', this.value)\" onclick=\"event.stopPropagation()\">`;\n"
"['numeric', 'gauge', 'bar'].forEach(type => {\n"
"html += `<option value=\"${type}\" ${displayedPid.displayType === type ? 'selected' : ''}>${type}</option>`;\n"
"});\n"
"html += `</select>`;\n"
"html += `<button class=\"remove-btn\" onclick=\"event.stopPropagation(); configApp.togglePidEnabled(${pidId})\" title=\"Remove\">✗</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderMobilePidDetails(pidId) {\n"
"const pidInfo = this.state.allPids.find(p => p.id === pidId);\n"
"const displayedPid = this.state.displayedPids.find(p => p.id === pidId);\n"
"if (!pidInfo || !displayedPid) return '';\n"
"\n"
"let html = `<div class=\"mobile-details-panel\">`;\n"
"html += `<div class=\"details-header\">`;\n"
"html += `<h3>${pidInfo.name}</h3>`;\n"
"html += `<button class=\"close-details\" onclick=\"configApp.selectDisplayPid(null)\">✗</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"details-content\">`;\n"
"html += `<div class=\"detail-section\">`;\n"
"html += `<div class=\"detail-item\">`;\n"
"html += `<span class=\"detail-label\">PID Code:</span>`;\n"
"html += `<span class=\"detail-value\">${pidInfo.requestPid}</span>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"detail-item\">`;\n"
"html += `<span class=\"detail-label\">Unit:</span>`;\n"
"html += `<span class=\"detail-value\">${pidInfo.unit || 'None'}</span>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"detail-item\">`;\n"
"html += `<span class=\"detail-label\">Range:</span>`;\n"
"html += `<span class=\"detail-value\">${this.formatNumber(pidInfo.minValue || 0)} - ${this.formatNumber(pidInfo.maxValue || 100)}</span>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"detail-item\">`;\n"
"html += `<span class=\"detail-label\">Display Type:</span>`;\n"
"html += `<select class=\"detail-select\" onchange=\"configApp.updatePidConfig(${pidId}, 'displayType', this.value)\">`;\n"
"['numeric', 'gauge', 'bar'].forEach(type => {\n"
"html += `<option value=\"${type}\" ${displayedPid.displayType === type ? 'selected' : ''}>${type}</option>`;\n"
"});\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderMobileCustomCard(pid) {\n"
"const isSelected = this.state.selectedCustomPid === pid.id;\n"
"const selectedClass = isSelected ? 'selected' : '';\n"
"\n"
"let html = `<div class=\"mobile-custom-card ${selectedClass}\" onclick=\"configApp.selectCustomPid(${pid.id})\">`;\n"
"html += `<div class=\"custom-header\">`;\n"
"html += `<div class=\"custom-title\">${pid.name}</div>`;\n"
"html += `<div class=\"custom-code\">${pid.requestPid}</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"custom-info\">`;\n"
"html += `<div class=\"info-item\">`;\n"
"html += `<span class=\"info-label\">Unit:</span>`;\n"
"html += `<span class=\"info-value\">${pid.unit || 'None'}</span>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"info-item\">`;\n"
"html += `<span class=\"info-label\">Range:</span>`;\n"
"html += `<span class=\"info-value\">${this.formatNumber(pid.minValue || 0)}-${this.formatNumber(pid.maxValue || 100)}</span>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"info-item\">`;\n"
"html += `<span class=\"info-label\">Data:</span>`;\n"
"html += `<span class=\"info-value\">${this.describeRaw(pid)}</span>`;\n"
"html += `</div>`;\n"
"if (pid.header) {\n"
"html += `<div class=\"info-item\">`;\n"
"html += `<span class=\"info-label\">Header:</span>`;\n"
"html += `<span class=\"info-value\">${pid.header}</span>`;\n"
"html += `</div>`;\n"
"}\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"custom-actions\">`;\n"
"html += `<button class=\"edit-btn\" onclick=\"event.stopPropagation(); configApp.editCustomPid(${pid.id})\">Edit</button>`;\n"
"html += `<button class=\"delete-btn\" onclick=\"event.stopPropagation(); configApp.deleteCustomPid(${pid.id})\">Delete</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderMobileCustomDetails(pidId) {\n"
"const pidInfo = this.state.allPids.find(p => p.id === pidId);\n"
"if (!pidInfo) return '';\n"
"\n"
"let html = `<div class=\"mobile-details-panel\">`;\n"
"html += `<div class=\"details-header\">`;\n"
"html += `<h3>${pidInfo.name} Details</h3>`;\n"
"html += `<button class=\"close-details\" onclick=\"configApp.selectCustomPid(null)\">✗</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"details-content\">`;\n"
"\n"
"html += `<div class=\"detail-section\">`;\n"
"html += `<h4>Basic Information</h4>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Name:</span><span class=\"detail-value\">${pidInfo.name}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">PID Code:</span><span class=\"detail-value\">${pidInfo.requestPid}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Response:</span><span class=\"detail-value\">${pidInfo.responsePid || pidInfo.requestPid}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Unit:</span><span class=\"detail-value\">${pidInfo.unit || 'None'}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Data Bytes:</span><span class=\"detail-value\">${pidInfo.dataBytes || 2}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Start Byte:</span><span class=\"detail-value\">${pidInfo.startByte || 0}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Signed:</span><span class=\"detail-value\">${pidInfo.isSigned ? 'Yes' : 'No'}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Bit Mask:</span><span class=\"detail-value\">${this.formatMask(pidInfo) || 'None'}</span></div>`;\n"
"if (pidInfo.header) {\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Header:</span><span class=\"detail-value\">${pidInfo.header}</span></div>`;\n"
"}\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"detail-section\">`;\n"
"html += `<h4>Data Processing</h4>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Pre-Offset:</span><span class=\"detail-value\">${this.formatNumber(pidInfo.preOffset || 0)}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Scale:</span><span class=\"detail-value\">${this.formatNumber(pidInfo.scale || 1)}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Post-Offset:</span><span class=\"detail-value\">${this.formatNumber(pidInfo.postOffset || 0)}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Label Scale:</span><span class=\"detail-value\">${this.formatNumber(pidInfo.labelScaleFactor || 1)}</span></div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"detail-section\">`;\n"
"html += `<h4>Display Settings</h4>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Range:</span><span class=\"detail-value\">${this.formatNumber(pidInfo.minValue || 0)} - ${this.formatNumber(pidInfo.maxValue || 100)}</span></div>`;\n"
"html += `<div class=\"detail-item\"><span class=\"detail-label\">Decimals:</span><span class=\"detail-value\">${pidInfo.decimalPlaces ?? 1}</span></div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"formula-section\">`;\n"
"html += `<h4>Processing Formula</h4>`;\n"
"const preOffset = this.formatNumber(pidInfo.preOffset || 0);\n"
"const scale = this.formatNumber(pidInfo.scale || 1);\n"
"const postOffset = this.formatNumber(pidInfo.postOffset || 0);\n"
"const labelScale = this.formatNumber(pidInfo.labelScaleFactor || 1);\n"
"html += `<div class=\"formula-text\">((${this.describeRaw(pidInfo)} + ${preOffset}) × ${scale} + ${postOffset}) × ${labelScale}</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"details-actions\">`;\n"
"html += `<button class=\"action-btn primary\" onclick=\"configApp.editCustomPid(${pidId})\">Edit PID</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderMobileCustomForm() {\n"
"let html = `<div class=\"mobile-form\">`;\n"
"html += `<div class=\"form-header\">`;\n"
"html += `<h3>➕ Add Custom PID</h3>`;\n"
"html += `<button class=\"close-btn\" onclick=\"configApp.hideNewCustomForm()\">✗</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<form id=\"customPidForm\" onsubmit=\"return configApp.handleCustomPidSubmit(event)\">`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>📦 Template (optional)</h4>`;\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<select onchange=\"configApp.applyPidTemplate(this.value)\">`;\n"
"html += `<option value=\"\">None - fill in manually</option>`;\n"
"PID_TEMPLATES.forEach((t, i) => { html += `<option value=\"${i}\">${t.name} (${t.pid})</option>`; });\n"
"html += `</select>`;\n"
"html += `<small id=\"pidTemplateSource\">Fills in the form; nothing is saved until you press Create.</small>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>📋 Basic Information</h4>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>PID Code</label>`;\n"
"html += `<input type=\"text\" name=\"pidCode\" placeholder=\"e.g. 221E, 2101, 220101\" pattern=\"[0-9A-Fa-f]+\" required maxlength=\"6\" style=\"text-transform: uppercase;\">`;\n"
"html += `<small>2-6 character hex code; several custom PIDs may share one code</small>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Name</label>`;\n"
"html += `<input type=\"text\" name=\"name\" placeholder=\"e.g. Transmission Temperature\" required maxlength=\"30\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Unit</label>`;\n"
"html += `<input type=\"text\" name=\"unit\" placeholder=\"e.g. °F, °C, RPM\" maxlength=\"10\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>📡 Communication</h4>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Response PID</label>`;\n"
"html += `<input type=\"text\" name=\"responsePid\" placeholder=\"Auto (mode + 0x40)\" pattern=\"[0-9A-Fa-f]*\" maxlength=\"6\" style=\"text-transform: uppercase;\">`;\n"
"html += `<small>Leave empty to derive it (2101 → 6101)</small>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Header (Optional)</label>`;\n"
"html += `<input type=\"text\" name=\"header\" placeholder=\"e.g. 7E0, 7C6\" pattern=\"[0-9A-Fa-f]{3}\" maxlength=\"3\" title=\"11-bit CAN ID: 3 hex chars\" style=\"text-transform: uppercase;\">`;\n"
"html += `<small>ECU request ID, e.g. 7E0 engine, 7E4 BMS, 7C6 cluster. Answers are read from ID + 8</small>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Data Bytes</label>`;\n"
"html += `<select name=\"dataBytes\" required>`;\n"
"html += `<option value=\"1\">1 byte (0-255)</option>`;\n"
"html += `<option value=\"2\" selected>2 bytes (0-65535)</option>`;\n"
"html += `<option value=\"3\">3 bytes (0-16777215)</option>`;\n"
"html += `<option value=\"4\">4 bytes (0-4294967295)</option>`;\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"html += this.renderLayoutFields({});\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>🔧 Data Processing</h4>`;\n"
"\n"
"html += `<div class=\"form-row\">`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Pre-Offset</label>`;\n"
"html += `<input type=\"number\" name=\"preOffset\" value=\"0\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Scale Factor</label>`;\n"
"html += `<input type=\"number\" name=\"scale\" value=\"1\" step=\"0.001\" min=\"0\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-row\">`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Post-Offset</label>`;\n"
"html += `<input type=\"number\" name=\"postOffset\" value=\"0\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Label Scale</label>`;\n"
"html += `<input type=\"number\" name=\"labelScaleFactor\" value=\"1\" step=\"0.001\" min=\"0\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>📊 Display Settings</h4>`;\n"
"\n"
"html += `<div class=\"form-row\">`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Min Value</label>`;\n"
"html += `<input type=\"number\" name=\"minValue\" value=\"0\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Max Value</label>`;\n"
"html += `<input type=\"number\" name=\"maxValue\" value=\"100\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Decimal Places</label>`;\n"
"html += `<select name=\"decimalPlaces\">`;\n"
"html += `<option value=\"0\">0 (integer)</option>`;\n"
"html += `<option value=\"1\" selected>1 decimal</option>`;\n"
"html += `<option value=\"2\">2 decimals</option>`;\n"
"html += `<option value=\"3\">3 decimals</option>`;\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"formula-preview\">`;\n"
"html += `<h4>📐 Processing Formula</h4>`;\n"
"html += `<div class=\"formula-display\">((Raw + Pre-Offset) × Scale + Post-Offset) × Label Scale</div>`;\n"
"html += `<small>Raw = Data Bytes from Start Byte (big-endian), then Bit Mask (bits shifted down), then Signed</small>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-actions\">`;\n"
"html += `<button type=\"submit\" class=\"form-btn primary\">Create Custom PID</button>`;\n"
"html += `<button type=\"button\" class=\"form-btn secondary\" onclick=\"configApp.hideNewCustomForm()\">Cancel</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</form>`;\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderMobileEditForm() {\n"
"const pidInfo = this.state.editingCustomPid;\n"
"if (!pidInfo) return '';\n"
"\n"
"let html = `<div class=\"mobile-form\">`;\n"
"html += `<div class=\"form-header\">`;\n"
"html += `<h3>✏️ Edit Custom PID</h3>`;\n"
"html += `<button class=\"close-btn\" onclick=\"configApp.cancelEditCustomPid()\">✗</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<form id=\"editCustomPidForm\" onsubmit=\"return configApp.handleEditCustomPidSubmit(event)\">`;\n"
"html += `<input type=\"hidden\" name=\"id\" value=\"${pidInfo.id}\">`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>📋 Basic Information</h4>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>PID Code</label>`;\n"
"html += `<input type=\"text\" name=\"pidCode\" value=\"${pidInfo.requestPid}\" pattern=\"[0-9A-Fa-f]+\" required maxlength=\"6\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Name</label>`;\n"
"html += `<input type=\"text\" name=\"name\" value=\"${pidInfo.name}\" required maxlength=\"30\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Unit</label>`;\n"
"html += `<input type=\"text\" name=\"unit\" value=\"${pidInfo.unit || ''}\" maxlength=\"10\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>📡 Communication</h4>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Response PID</label>`;\n"
"const storedResponse = (pidInfo.responsePid || '').toUpperCase();\n"
"const shownResponse = storedResponse === this.deriveResponse(pidInfo.requestPid) ? '' : storedResponse;\n"
"html += `<input type=\"text\" name=\"responsePid\" value=\"${shownResponse}\" placeholder=\"Auto (mode + 0x40)\" pattern=\"[0-9A-Fa-f]*\" maxlength=\"6\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Header (Optional)</label>`;\n"
"html += `<input type=\"text\" name=\"header\" value=\"${pidInfo.header || ''}\" pattern=\"[0-9A-Fa-f]{3}\" maxlength=\"3\" title=\"11-bit CAN ID: 3 hex chars\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Data Bytes</label>`;\n"
"html += `<select name=\"dataBytes\" required>`;\n"
"[1, 2, 3, 4].forEach(bytes => {\n"
"const selected = (pidInfo.dataBytes || 2) == bytes ? 'selected' : '';\n"
"html += `<option value=\"${bytes}\" ${selected}>${bytes} byte${bytes > 1 ? 's' : ''}</option>`;\n"
"});\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"html += this.renderLayoutFields(pidInfo);\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>🔧 Data Processing</h4>`;\n"
"\n"
"html += `<div class=\"form-row\">`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Pre-Offset</label>`;\n"
"html += `<input type=\"number\" name=\"preOffset\" value=\"${pidInfo.preOffset || 0}\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Scale Factor</label>`;\n"
"html += `<input type=\"number\" name=\"scale\" value=\"${pidInfo.scale || 1}\" step=\"0.001\" min=\"0\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-row\">`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Post-Offset</label>`;\n"
"html += `<input type=\"number\" name=\"postOffset\" value=\"${pidInfo.postOffset || 0}\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Label Scale</label>`;\n"
"html += `<input type=\"number\" name=\"labelScaleFactor\" value=\"${pidInfo.labelScaleFactor || 1}\" step=\"0.001\" min=\"0\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-section\">`;\n"
"html += `<h4>📊 Display Settings</h4>`;\n"
"\n"
"html += `<div class=\"form-row\">`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Min Value</label>`;\n"
"html += `<input type=\"number\" name=\"minValue\" value=\"${pidInfo.minValue || 0}\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Max Value</label>`;\n"
"html += `<input type=\"number\" name=\"maxValue\" value=\"${pidInfo.maxValue || 100}\" step=\"0.01\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label>Decimal Places</label>`;\n"
"html += `<select name=\"decimalPlaces\">`;\n"
"[0, 1, 2, 3].forEach(places => {\n"
"const selected = (pidInfo.decimalPlaces ?? 1) == places ? 'selected' : '';\n"
"html += `<option value=\"${places}\" ${selected}>${places} decimal${places !== 1 ? 's' : ''}</option>`;\n"
"});\n"
"html += `</select>`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"formula-preview\">`;\n"
"html += `<h4>📐 Current Formula</h4>`;\n"
"const preOffset = this.formatNumber(pidInfo.preOffset || 0);\n"
"const scale = this.formatNumber(pidInfo.scale || 1);\n"
"const postOffset = this.formatNumber(pidInfo.postOffset || 0);\n"
"const labelScale = this.formatNumber(pidInfo.labelScaleFactor || 1);\n"
"html += `<div class=\"formula-display\">((${this.describeRaw(pidInfo)} + ${preOffset}) × ${scale} + ${postOffset}) × ${labelScale}</div>`;\n"
"html += `</div>`;\n"
"\n"
"html += `<div class=\"form-actions\">`;\n"
"html += `<button type=\"submit\" class=\"form-btn primary\">Update Custom PID</button>`;\n"
"html += `<button type=\"button\" class=\"form-btn secondary\" onclick=\"configApp.cancelEditCustomPid()\">Cancel</button>`;\n"
"html += `</div>`;\n"
"\n"
"html += `</form>`;\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"renderBottomActions() {\n"
"let html = `<div class=\"bottom-actions\">`;\n"
"html += `<button class=\"bottom-btn refresh\" onclick=\"configApp.loadData()\" title=\"Refresh\">`;\n"
"html += `<div class=\"btn-icon\">🔄</div>`;\n"
"html += `<div class=\"btn-label\">Refresh</div>`;\n"
"html += `</button>`;\n"
"\n"
"html += `<button class=\"bottom-btn save ${this.state.saving ? 'saving' : ''}\" onclick=\"configApp.saveConfiguration()\" ${this.state.saving ? 'disabled' : ''} title=\"Save Configuration\">`;\n"
"html += `<div class=\"btn-icon\">${this.state.saving ? '⏳' : '💾'}</div>`;\n"
"html += `<div class=\"btn-label\">${this.state.saving ? 'Saving...' : 'Save'}</div>`;\n"
"html += `</button>`;\n"
"\n"
"html += `<button class=\"bottom-btn danger\" onclick=\"configApp.clearAllConfig()\" title=\"Clear All\">`;\n"
"html += `<div class=\"btn-icon\">🗑️</div>`;\n"
"html += `<div class=\"btn-label\">Clear All</div>`;\n"
"html += `</button>`;\n"
"html += `</div>`;\n"
"\n"
"return html;\n"
"}\n"
"\n"
"switchTab(tabId) {\n"
"this.state.activeTab = tabId;\n"
"this.state.showAddPids = false;\n"
"this.state.selectedDisplayPid = null;\n"
"this.state.selectedCustomPid = null;\n"
"this.state.showNewCustom = false;\n"
"this.state.editingCustomPid = null;\n"
"this.render();\n"
"}\n"
"\n"
"// Fills the add form from PID_TEMPLATES; the user still reviews and submits\n"
"applyPidTemplate(index) {\n"
"const form = document.getElementById('customPidForm');\n"
"const source = document.getElementById('pidTemplateSource');\n"
"const t = PID_TEMPLATES[parseInt(index)];\n"
"if (!form || !t) {\n"
"if (source) source.textContent = 'Fills in the form; nothing is saved until you press Create.';\n"
"return;\n"
"}\n"
"const values = {\n"
"pidCode: t.pid, name: t.name, unit: t.unit, responsePid: '', header: t.header,\n"
"dataBytes: t.bytes, startByte: t.start, bitMask: t.mask,\n"
"preOffset: 0, scale: t.scale, postOffset: 0, labelScaleFactor: 1,\n"
"minValue: t.min, maxValue: t.max, decimalPlaces: t.dec\n"
"};\n"
"for (const [field, value] of Object.entries(values)) {\n"
"if (form.elements[field]) form.elements[field].value = value;\n"
"}\n"
"if (form.elements.isSigned) form.elements.isSigned.checked = t.signed;\n"
"if (source) source.textContent = t.source;\n"
"}\n"
"\n"
"renderLayoutFields(pid) {\n"
"let html = `<div class=\"form-row\">`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Start Byte</label>`;\n"
"html += `<input type=\"number\" name=\"startByte\" value=\"${pid.startByte || 0}\" min=\"0\" max=\"126\" step=\"1\">`;\n"
"html += `</div>`;\n"
"html += `<div class=\"form-group half\">`;\n"
"html += `<label>Bit Mask (hex)</label>`;\n"
"html += `<input type=\"text\" name=\"bitMask\" value=\"${this.formatMask(pid)}\" placeholder=\"None, e.g. 0x80\" pattern=\"(0[xX])?[0-9A-Fa-f]{0,8}\" maxlength=\"10\" style=\"text-transform: uppercase;\">`;\n"
"html += `</div>`;\n"
"html += `</div>`;\n"
"html += `<div class=\"form-group\">`;\n"
"html += `<label><input type=\"checkbox\" name=\"isSigned\" ${pid.isSigned ? 'checked' : ''}> Signed (two's complement)</label>`;\n"
"html += `<small>Start Byte: offset in the response data. Bit Mask: contiguous bits, shifted down. Signed with a mask needs 2+ bits.</small>`;\n"
"html += `</div>`;\n"
"return html;\n"
"}\n"
"\n"
"// Mask is kept as a Number and shown as hex text - never through bitwise\n"
"// operators, which would truncate it to a signed 32-bit value\n"
"formatMask(pid) {\n"
"return pid.bitMask ? '0x' + Number(pid.bitMask).toString(16).toUpperCase() : '';\n"
"}\n"
"\n"
"describeRaw(pid) {\n"
"let raw = `${pid.dataBytes || 2}B@${pid.startByte || 0}`;\n"
"if (pid.bitMask) raw += ` & ${this.formatMask(pid)}`;\n"
"if (pid.isSigned) raw = `signed(${raw})`;\n"
"return raw;\n"
"}\n"
"\n"
"// Same rule as the firmware: response = request with mode byte + 0x40\n"
"deriveResponse(requestPid) {\n"
"const req = (requestPid || '').toUpperCase();\n"
"const mode = parseInt(req.slice(0, 2), 16);\n"
"if (req.length < 2 || Number.isNaN(mode) || mode >= 0x40) return req;\n"
"return (mode + 0x40).toString(16).toUpperCase().padStart(2, '0') + req.slice(2);\n"
"}\n"
"\n"
"parseIntOr(value, fallback) {\n"
"const parsed = parseInt(value);\n"
"return Number.isNaN(parsed) ? fallback : parsed;\n"
"}\n"
"\n"
"readLayout(formData) {\n"
"return {\n"
"startByte: parseInt(formData.get('startByte')) || 0,\n"
"isSigned: formData.get('isSigned') === 'on',\n"
"bitMask: (formData.get('bitMask') || '').trim()\n"
"};\n"
"}\n"
"\n"
"formatNumber(value) {\n"
"if (value === null || value === undefined) return '0';\n"
"const num = parseFloat(value);\n"
"if (isNaN(num)) return '0';\n"
"\n"
"if (Math.abs(num) < 0.001 && num !== 0) {\n"
"return num.toExponential(2);\n"
"}\n"
"\n"
"if (Number.isInteger(num)) {\n"
"return num.toString();\n"
"}\n"
"\n"
"const formatted = num.toFixed(3).replace(/\.?0+$/, '');\n"
"return formatted;\n"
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
"rev: this.state.customRev,\n"
"displayedPids: this.state.displayedPids.map(pid => ({\n"
"id: pid.id,\n"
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
"await this.reportApiError('Failed to save configuration', error);\n"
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
"async loadLogsStatus() {\n"
"try {\n"
"const status = await this.fetchApi('/api/logs/status');\n"
"this.state.logsEnabled = status.enabled;\n"
"this.state.logsSize = status.file_size;\n"
"this.state.logsEntries = status.entry_count;\n"
"this.state.logsMaxSize = status.max_file_size || 262144;\n"
"} catch (error) {\n"
"console.error('Failed to load logs status:', error);\n"
"}\n"
"}\n"
"\n"
"async toggleLogging() {\n"
"try {\n"
"const newState = !this.state.logsEnabled;\n"
"await this.fetchApi('/api/logs/enable', {\n"
"method: 'POST',\n"
"headers: { 'Content-Type': 'application/json' },\n"
"body: JSON.stringify({ enabled: newState })\n"
"});\n"
"this.state.logsEnabled = newState;\n"
"this.state.success = newState ? 'Logging started!' : 'Logging stopped!';\n"
"await this.loadLogsStatus();\n"
"this.render();\n"
"} catch (error) {\n"
"this.state.error = `Failed to toggle logging: ${error.message}`;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"async refreshLogsStatus() {\n"
"await this.loadLogsStatus();\n"
"this.render();\n"
"}\n"
"\n"
"downloadLogs() {\n"
"window.location.href = '/api/logs';\n"
"}\n"
"\n"
"async clearLogs() {\n"
"if (!confirm('Clear all logged data? This cannot be undone.')) return;\n"
"try {\n"
"await this.fetchApi('/api/logs/clear', { method: 'POST' });\n"
"this.state.success = 'Logs cleared successfully!';\n"
"await this.loadLogsStatus();\n"
"this.render();\n"
"} catch (error) {\n"
"this.state.error = `Failed to clear logs: ${error.message}`;\n"
"this.render();\n"
"}\n"
"}\n"
"\n"
"togglePidEnabled(pidId) {\n"
"const existingIndex = this.state.displayedPids.findIndex(p => p.id === pidId);\n"
"\n"
"if (existingIndex >= 0) {\n"
"this.state.displayedPids.splice(existingIndex, 1);\n"
"if (this.state.selectedDisplayPid === pidId) {\n"
"this.state.selectedDisplayPid = null;\n"
"}\n"
"} else {\n"
"const pidInfo = this.state.allPids.find(p => p.id === pidId);\n"
"if (pidInfo) {\n"
"this.state.displayedPids.push({\n"
"id: pidId,\n"
"pidNumber: pidInfo.requestPid,\n"
"displayType: 'numeric'\n"
"});\n"
"}\n"
"}\n"
"this.render();\n"
"}\n"
"\n"
"updatePidConfig(pidId, field, value) {\n"
"const displayedPid = this.state.displayedPids.find(p => p.id === pidId);\n"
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
"const existingDisplayed = this.state.displayedPids.find(p => p.id === pidId);\n"
"if (!existingDisplayed) {\n"
"const pidInfo = this.state.allPids.find(p => p.id === pidId);\n"
"if (pidInfo) {\n"
"this.state.displayedPids.push({\n"
"id: pidId,\n"
"pidNumber: pidInfo.requestPid,\n"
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
"selectCustomPid(pidId) {\n"
"this.state.selectedCustomPid = pidId;\n"
"this.render();\n"
"}\n"
"\n"
"editCustomPid(pidId) {\n"
"const pidInfo = this.state.allPids.find(p => p.id === pidId);\n"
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
"handleCustomPidSubmit(event) {\n"
"event.preventDefault();\n"
"const formData = new FormData(event.target);\n"
"\n"
"const customPidData = {\n"
"pidCode: formData.get('pidCode').toUpperCase(),\n"
"name: formData.get('name'),\n"
"unit: formData.get('unit') || '',\n"
"responsePid: (formData.get('responsePid') || '').toUpperCase(),\n"
"header: formData.get('header')?.toUpperCase() || '',\n"
"dataBytes: parseInt(formData.get('dataBytes')) || 2,\n"
"...this.readLayout(formData),\n"
"preOffset: parseFloat(formData.get('preOffset')) || 0,\n"
"scale: parseFloat(formData.get('scale')) || 1,\n"
"postOffset: parseFloat(formData.get('postOffset')) || 0,\n"
"minValue: parseFloat(formData.get('minValue')) || 0,\n"
"maxValue: parseFloat(formData.get('maxValue')) || 100,\n"
"labelScaleFactor: parseFloat(formData.get('labelScaleFactor')) || 1,\n"
"decimalPlaces: this.parseIntOr(formData.get('decimalPlaces'), 1)\n"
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
"if (customPidData.startByte + customPidData.dataBytes > 127) {\n"
"alert('Start Byte + Data Bytes must not exceed 127');\n"
"return false;\n"
"}\n"
"\n"
"this.addCustomPid(customPidData);\n"
"return false;\n"
"}\n"
"\n"
"handleEditCustomPidSubmit(event) {\n"
"event.preventDefault();\n"
"const formData = new FormData(event.target);\n"
"\n"
"const updatedPidData = {\n"
"id: parseInt(formData.get('id')),\n"
"rev: this.state.customRev,\n"
"pidCode: formData.get('pidCode').toUpperCase(),\n"
"name: formData.get('name'),\n"
"unit: formData.get('unit') || '',\n"
"responsePid: (formData.get('responsePid') || '').toUpperCase(),\n"
"header: formData.get('header')?.toUpperCase() || '',\n"
"dataBytes: parseInt(formData.get('dataBytes')) || 2,\n"
"...this.readLayout(formData),\n"
"preOffset: parseFloat(formData.get('preOffset')) || 0,\n"
"scale: parseFloat(formData.get('scale')) || 1,\n"
"postOffset: parseFloat(formData.get('postOffset')) || 0,\n"
"minValue: parseFloat(formData.get('minValue')) || 0,\n"
"maxValue: parseFloat(formData.get('maxValue')) || 100,\n"
"labelScaleFactor: parseFloat(formData.get('labelScaleFactor')) || 1,\n"
"decimalPlaces: this.parseIntOr(formData.get('decimalPlaces'), 1)\n"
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
"if (updatedPidData.startByte + updatedPidData.dataBytes > 127) {\n"
"alert('Start Byte + Data Bytes must not exceed 127');\n"
"return false;\n"
"}\n"
"\n"
"this.updateCustomPid(updatedPidData);\n"
"return false;\n"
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
"await this.reportApiError('Failed to add custom PID', error);\n"
"}\n"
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
"await this.reportApiError('Failed to update custom PID', error);\n"
"}\n"
"}\n"
"\n"
"async deleteCustomPid(pidId) {\n"
"if (!confirm('Delete this custom PID? This action cannot be undone.')) return;\n"
"\n"
"try {\n"
"const result = await this.fetchApi('/api/delete-custom-pid', {\n"
"method: 'POST',\n"
"body: JSON.stringify({ id: pidId, rev: this.state.customRev })\n"
"});\n"
"\n"
"this.state.success = 'Custom PID deleted successfully!';\n"
"// Ids after the deleted PID shift down - drop anything pointing at the old ones\n"
"this.state.selectedCustomPid = null;\n"
"this.state.selectedDisplayPid = null;\n"
"this.state.editingCustomPid = null;\n"
"await this.loadData();\n"
"} catch (error) {\n"
"await this.reportApiError('Failed to delete custom PID', error);\n"
"}\n"
"}\n"
"\n"
"// A stale page (PID list changed) or a change kept only in RAM must reload\n"
"// before the user acts again, otherwise a retry hits shifted ids or duplicates\n"
"async reportApiError(prefix, error) {\n"
"if (error.reload) {\n"
"this.state.showNewCustom = false;\n"
"this.state.editingCustomPid = null;\n"
"this.state.selectedCustomPid = null;\n"
"this.state.selectedDisplayPid = null;\n"
"await this.loadData();\n"
"}\n"
"this.state.error = `${prefix}: ${error.message}`;\n"
"this.render();\n"
"}\n"
"\n"
"bindEvents() {\n"
"document.querySelectorAll('select[data-pid], input[data-pid]').forEach(input => {\n"
"input.addEventListener('change', (e) => {\n"
"const pidId = Number(e.target.getAttribute('data-pid'));\n"
"const field = e.target.getAttribute('data-field');\n"
"let value = e.target.value;\n"
"if (field === 'minValue' || field === 'maxValue') value = parseFloat(value) || 0;\n"
"this.updatePidConfig(pidId, field, value);\n"
"});\n"
"});\n"
"}\n"
"}\n"
"\n"
"const configApp = new ConfigApp();\n"
"</script>\n"
"</body>\n"
"</html>";
    
    httpd_resp_set_type(req, "text/html");
    // A cached page would keep using outdated PID ids and API fields after a flash
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, html_content, HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief Enhanced save configuration with actual persistence
 */
static esp_err_t api_save_config_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: save configuration");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    cJSON *json = NULL;
    esp_err_t recv_ret = recv_json_object_body(req, 16384, &json);
    if (recv_ret != ESP_OK) {
        return recv_ret;
    }

    // Extract displayedPids array from the object
    cJSON *displayed_pids = cJSON_GetObjectItem(json, "displayedPids");
    if (!displayed_pids || !cJSON_IsArray(displayed_pids)) {
        cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing or invalid displayedPids array");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Process the displayedPids array (and "rev") and save to configuration
    char err_msg[128] = "";
    esp_err_t ret = config_save_displayed_pids(json, err_msg, sizeof(err_msg));
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Configuration saved successfully!");
        LOG_I(TAG, "✅ Configuration saved successfully");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", err_msg[0] ? err_msg : "Failed to save configuration");
        cJSON_AddBoolToObject(response, "reload", ret == ESP_ERR_INVALID_VERSION);
        LOG_E(TAG, "❌ Failed to save configuration: %s", esp_err_to_name(ret));
    }
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    cJSON_Delete(json);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return send_ret;
}

/**
 * @brief Enhanced API to save current device
 */
static esp_err_t api_save_current_device_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: save current device");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    // Capture return value and check for errors
    esp_err_t save_result = save_current_device_to_config();

    cJSON *response = cJSON_CreateObject();

    // Set success/failure based on actual result
    if (save_result == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Current device saved successfully!");
    } else {
        cJSON_AddBoolToObject(response, "success", false);

        // Provide specific error messages based on error code
        const char *error_message;
        switch (save_result) {
            case ESP_ERR_INVALID_STATE:
                error_message = "No active device available to save";
                break;
            case ESP_ERR_NOT_SUPPORTED:
                error_message = "Device is not a validated ELM327 adapter";
                break;
            default:
                error_message = "Failed to save device configuration";
                break;
        }

        cJSON_AddStringToObject(response, "message", error_message);
        cJSON_AddStringToObject(response, "error_code", esp_err_to_name(save_result));

        LOG_E(TAG, "❌ Save device failed: %s (%s)", error_message, esp_err_to_name(save_result));
    }

    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);

    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }

    httpd_resp_set_type(req, "application/json");

    // Set appropriate HTTP status code for errors
    if (save_result != ESP_OK) {
        httpd_resp_set_status(req, "400 Bad Request");
    }

    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));

    free(json_string);
    return ret;
}

/**
 * @brief New API to clear current device configuration
 */
static esp_err_t api_clear_current_device_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: clear current device");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    esp_err_t ret = config_clear_device_only();  // Clear device only, preserve PIDs
    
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
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return send_ret;
}

/**
 * @brief New API to clear all configuration data
 */
static esp_err_t api_clear_all_config_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: clear all configuration");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    cJSON *response = cJSON_CreateObject();

    // Clear everything (device + PIDs)
    esp_err_t ret = config_clear();
    
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "All configuration cleared successfully!");
        LOG_I(TAG, "✅ All configuration cleared");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", "Failed to clear all configuration");
        LOG_E(TAG, "❌ Failed to clear all configuration");
    }
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return send_ret;
}


/**
 * @brief Get the full PID table for the configuration UI
 */
static esp_err_t api_supported_pids_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: supported PIDs");

    // Add request validation
    if (!req) {
        LOG_E(TAG, "❌ Invalid request");
        return ESP_ERR_INVALID_ARG;
    }

    // The UI needs the whole table to let the user pick from it. The JSON tree
    // and its serialization land in PSRAM (CONFIG_SPIRAM_USE_MALLOC), so the
    // full list is affordable here.
    size_t total_pid_count = obd2_get_pid_count();
    size_t listed_count = 0;
    // Read before the list: if a change lands meanwhile, the page holds an older
    // revision and its next request is refused rather than hitting a shifted id
    uint32_t custom_rev = config_get_custom_pids_rev();
    size_t supported_count = 0;

    LOG_I(TAG, "📊 Building PID list (%zu entries)", total_pid_count);

    cJSON *response = cJSON_CreateObject();
    if (!response) {
        LOG_E(TAG, "❌ Failed to create JSON response object");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON creation failed");
        return ESP_ERR_NO_MEM;
    }
    
    cJSON *pids_array = cJSON_CreateArray();
    if (!pids_array) {
        LOG_E(TAG, "❌ Failed to create JSON array");
        cJSON_Delete(response);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON array creation failed");
        return ESP_ERR_NO_MEM;
    }
    {
        pid_info_t *pid = NULL;
        for (size_t i = 0; i < total_pid_count; i++) {
            pid = obd2_get_pid_info(i);
            if (!pid || !pid->request_pid || !pid->response_pid) {
                LOG_D(TAG, "Skipping PID %zu due to missing request/response", i);
                continue;
            }

            // Support-discovery PIDs are an implementation detail, not selectable
            if (strcmp(pid->request_pid, "0100") == 0 ||
                strcmp(pid->request_pid, "0120") == 0 ||
                strcmp(pid->request_pid, "0140") == 0 ||
                strcmp(pid->request_pid, "0160") == 0) {
                continue;
            }

            // Report support status, never assign it - obd2.c owns that flag and
            // sets it from the vehicle's actual responses
            listed_count++;
            if (pid->is_supported) supported_count++;

            cJSON *pid_obj = cJSON_CreateObject();
            if (!pid_obj) {
                LOG_W(TAG, "⚠️ Failed to create PID object for index %zu", i);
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
            if (isCustom) {
                // Layout fields only for custom PIDs - keeps the 165-entry
                // response small while the WiFi AP squeezes the heap
                cJSON_AddNumberToObject(pid_obj, "startByte", pid->start_byte);
                cJSON_AddBoolToObject(pid_obj, "isSigned", pid->is_signed);
                cJSON_AddNumberToObject(pid_obj, "bitMask", (double)pid->bit_mask);
            }
            cJSON_AddItemToArray(pids_array, pid_obj);
        }
        
        LOG_I(TAG, "📋 PID Summary for web interface:");
        LOG_I(TAG, "   Listed PIDs: %zu", listed_count);
        LOG_I(TAG, "   Confirmed supported by vehicle: %zu", supported_count);
        LOG_I(TAG, "   Total in table: %zu", total_pid_count);
    }

    cJSON_AddItemToObject(response, "pids", pids_array);
    cJSON_AddNumberToObject(response, "totalSupported", supported_count);
    cJSON_AddNumberToObject(response, "actualTotalPids", total_pid_count);
    cJSON_AddNumberToObject(response, "listedPids", listed_count);
    cJSON_AddNumberToObject(response, "customRev", custom_rev);

    // Unformatted output roughly halves the payload for a 165-entry table
    char *json_string = cJSON_PrintUnformatted(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        LOG_E(TAG, "❌ JSON serialization failed");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    size_t json_len = strlen(json_string);
    LOG_I(TAG, "📤 Sending JSON response (%zu bytes)", json_len);
    
    // Set response headers
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    
    esp_err_t send_ret = httpd_resp_send(req, json_string, json_len);
    
    free(json_string);
    
    if (send_ret == ESP_OK) {
        LOG_I(TAG, "✅ PIDs sent successfully (%zu listed, %zu total)", listed_count, total_pid_count);
    } else {
        LOG_E(TAG, "❌ Failed to send PIDs response: %s", esp_err_to_name(send_ret));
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
    LOG_I(TAG, "📡 API request: displayed PIDs list");
    
    if (!req) {
        LOG_E(TAG, "❌ Invalid request");
        return ESP_ERR_INVALID_ARG;
    }
    
    cJSON *response = cJSON_CreateObject();
    if (!response) {
        LOG_E(TAG, "❌ Failed to create JSON response");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    cJSON *displayed_pids_array = cJSON_CreateArray();
    if (!displayed_pids_array) {
        LOG_E(TAG, "❌ Failed to create PIDs array");
        cJSON_Delete(response);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    // Snapshot the list so it cannot change while this response is built
    pid_display_config_t display_list[MAX_PID_LIST_SIZE];
    uint8_t display_count = config_get_display_list_snapshot(display_list, MAX_PID_LIST_SIZE);

    uint8_t pids_added = 0;

    if (display_count > 0) {
        LOG_I(TAG, "📊 Processing %d configured display PIDs", display_count);
        
        for (int i = 0; i < display_count; i++) {
            const pid_display_config_t *display_config = &display_list[i];
            
            // Get PID info from the OBD2 module
            pid_info_t *pid_info = obd2_get_pid_info(display_config->pid_table_index);
            if (!pid_info) {
                LOG_W(TAG, "⚠️ Invalid PID index %d in display list", display_config->pid_table_index);
                continue;
            }
            
            // Create minimal PID object
            cJSON *pid_obj = cJSON_CreateObject();
            if (!pid_obj) {
                LOG_W(TAG, "⚠️ Failed to create PID object for index %d", i);
                continue;
            }
            
            // Table index identifies the PID (custom PIDs may share a request
            // code); the request code is kept for display
            cJSON_AddNumberToObject(pid_obj, "id", display_config->pid_table_index);
            cJSON_AddStringToObject(pid_obj, "pidNumber", pid_info->request_pid);
            cJSON_AddStringToObject(pid_obj, "displayType", display_type_to_string(display_config->display_type));
            
            // Optional: Add update interval for completeness
            // cJSON_AddNumberToObject(pid_obj, "updateInterval", display_config->update_interval_ms);
            
            cJSON_AddItemToArray(displayed_pids_array, pid_obj);
            pids_added++;
        }
    } else {
        LOG_I(TAG, "📄 No display PIDs configured yet");
    }
    
    // Build minimal response as requested
    cJSON_AddBoolToObject(response, "success", true);
    cJSON_AddItemToObject(response, "displayedPids", displayed_pids_array);
    cJSON_AddNumberToObject(response, "count", pids_added);    
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        LOG_E(TAG, "❌ JSON serialization failed");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    
    if (ret == ESP_OK) {
        LOG_I(TAG, "✅ Displayed PIDs list sent successfully (%d PIDs)", pids_added);
    } else {
        LOG_E(TAG, "❌ Failed to send displayed PIDs list: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief Get device info with error handling
 */
static esp_err_t api_device_info_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: device info");
    
    if (!req) {
        LOG_E(TAG, "❌ Invalid request");
        return ESP_ERR_INVALID_ARG;
    }
    
    cJSON *response = cJSON_CreateObject();
    if (!response) {
        LOG_E(TAG, "❌ Failed to create JSON response");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    cJSON *current_device = cJSON_CreateObject();
    if (!current_device) {
        LOG_E(TAG, "❌ Failed to create device JSON");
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
        LOG_E(TAG, "❌ Failed to create device info JSON");
        cJSON_Delete(response);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Memory allocation failed");
        return ESP_ERR_NO_MEM;
    }
    
    const device_config_t* device_config = config_get_device();
    
    if (device_config && config_is_device_valid()) {
        cJSON_AddStringToObject(device_info, "name", device_config->device_name);
        cJSON_AddStringToObject(device_info, "address", device_config->device_address);
        cJSON_AddStringToObject(device_info, "serviceUuid", device_config->service_uuid);
        LOG_D(TAG, "✅ Valid device config found");
    } else {
        LOG_D(TAG, "ℹ️ No valid device config");
    }
    
    cJSON_AddItemToObject(response, "savedDevice", device_info);
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    
    if (!json_string) {
        LOG_E(TAG, "❌ JSON serialization failed");
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    esp_err_t ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    
    if (ret == ESP_OK) {
        LOG_I(TAG, "✅ Device info sent successfully");
    } else {
        LOG_E(TAG, "❌ Failed to send device info: %s", esp_err_to_name(ret));
    }
    
    return ret;
}

/**
 * @brief Add custom PID handler (placeholder)
 */
static esp_err_t api_add_custom_pid_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: add custom PID");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    cJSON *json = NULL;
    esp_err_t recv_ret = recv_json_object_body(req, 8192, &json);
    if (recv_ret != ESP_OK) {
        return recv_ret;
    }

    // Extract custom PID data and add to system
    char err_msg[128] = "";
    uint32_t rev_before = config_get_custom_pids_rev();
    esp_err_t ret = config_add_custom_pid(json, err_msg, sizeof(err_msg));
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Custom PID added successfully!");
        LOG_I(TAG, "✅ Custom PID added successfully");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", err_msg[0] ? err_msg : "Failed to add custom PID");
        // Changed in RAM but not saved: the page must reload instead of retrying
        cJSON_AddBoolToObject(response, "reload", config_get_custom_pids_rev() != rev_before);
        LOG_E(TAG, "❌ Failed to add custom PID: %s", esp_err_to_name(ret));
    }
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    cJSON_Delete(json);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return send_ret;
}

static esp_err_t api_delete_custom_pid_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: delete custom PID");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    cJSON *json = NULL;
    esp_err_t recv_ret = recv_json_object_body(req, 1024, &json);
    if (recv_ret != ESP_OK) {
        return recv_ret;
    }

    // The PID is named by "id" (table index); "pidId" (request code) is the
    // legacy form, resolved by config.c
    if (!cJSON_GetObjectItem(json, "id") && !cJSON_IsString(cJSON_GetObjectItem(json, "pidId"))) {
        cJSON_Delete(json);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing id field");
        return ESP_ERR_INVALID_STATE;
    }
    
    char err_msg[128] = "";
    uint32_t rev_before = config_get_custom_pids_rev();
    esp_err_t ret = config_delete_custom_pid(json, err_msg, sizeof(err_msg));
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Custom PID deleted successfully!");
        LOG_I(TAG, "✅ Custom PID deleted");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", err_msg[0] ? err_msg : "Failed to delete custom PID");
        // Stale page, or changed in RAM but not saved: reload instead of retrying
        cJSON_AddBoolToObject(response, "reload", ret == ESP_ERR_INVALID_VERSION ||
                              config_get_custom_pids_rev() != rev_before);
        LOG_E(TAG, "❌ Failed to delete custom PID: %s", esp_err_to_name(ret));
    }
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    cJSON_Delete(json);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));
    
    free(json_string);
    return send_ret;
}

static esp_err_t api_update_custom_pid_handler(httpd_req_t *req) {
    LOG_I(TAG, "📡 API request: update custom PID");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    cJSON *json = NULL;
    esp_err_t recv_ret = recv_json_object_body(req, 8192, &json);
    if (recv_ret != ESP_OK) {
        return recv_ret;
    }

    // Update custom PID
    char err_msg[128] = "";
    uint32_t rev_before = config_get_custom_pids_rev();
    esp_err_t ret = config_update_custom_pid(json, err_msg, sizeof(err_msg));
    
    cJSON *response = cJSON_CreateObject();
    if (ret == ESP_OK) {
        cJSON_AddBoolToObject(response, "success", true);
        cJSON_AddStringToObject(response, "message", "Custom PID updated successfully!");
        LOG_I(TAG, "✅ Custom PID updated successfully");
    } else {
        cJSON_AddBoolToObject(response, "success", false);
        cJSON_AddStringToObject(response, "message", err_msg[0] ? err_msg : "Failed to update custom PID");
        // Stale page, or changed in RAM but not saved: reload instead of retrying
        cJSON_AddBoolToObject(response, "reload", ret == ESP_ERR_INVALID_VERSION ||
                              config_get_custom_pids_rev() != rev_before);
        LOG_E(TAG, "❌ Failed to update custom PID: %s", esp_err_to_name(ret));
    }
    
    char *json_string = cJSON_Print(response);
    cJSON_Delete(response);
    cJSON_Delete(json);
    
    if (!json_string) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_ERR_NO_MEM;
    }
    
    httpd_resp_set_type(req, "application/json");
    esp_err_t send_ret = httpd_resp_send(req, json_string, strlen(json_string));

    free(json_string);
    return send_ret;
}

// =============================================================================
// LOGGER API HANDLERS
// =============================================================================

/**
 * @brief Download logs as CSV file
 * GET /api/logs
 */
static esp_err_t api_logs_download_handler(httpd_req_t *req) {
    LOG_I(TAG, "📥 API: Download logs requested");

    // Set response headers for CSV download
    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"obd2_log.csv\"");

    // Stream file in chunks
    char* buffer = malloc(1024);
    if (!buffer) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
        return ESP_FAIL;
    }

    size_t offset = 0;
    size_t read;
    while ((read = logger_read_chunk(buffer, offset, 1024)) > 0) {
        if (httpd_resp_send_chunk(req, buffer, read) != ESP_OK) {
            free(buffer);
            return ESP_FAIL;
        }
        offset += read;
    }

    free(buffer);

    // End chunked response
    httpd_resp_send_chunk(req, NULL, 0);
    LOG_I(TAG, "📥 Logs download complete, sent %zu bytes", offset);

    return ESP_OK;
}

/**
 * @brief Get logger status
 * GET /api/logs/status
 */
static esp_err_t api_logs_status_handler(httpd_req_t *req) {
    LOG_I(TAG, "📊 API: Logger status requested");

    logger_status_t status;
    logger_get_status(&status);

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON creation failed");
        return ESP_FAIL;
    }

    cJSON_AddBoolToObject(root, "enabled", status.enabled);
    cJSON_AddNumberToObject(root, "file_size", status.file_size);
    cJSON_AddNumberToObject(root, "entry_count", status.entry_count);
    cJSON_AddNumberToObject(root, "buffer_used", status.buffer_used);
    cJSON_AddNumberToObject(root, "max_file_size", LOGGER_MAX_FILE_SIZE);

    char *json_str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);

    if (!json_str) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON print failed");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    esp_err_t ret = httpd_resp_send(req, json_str, strlen(json_str));
    free(json_str);

    return ret;
}

/**
 * @brief Enable or disable logging
 * POST /api/logs/enable
 * Body: {"enabled": true/false}
 */
static esp_err_t api_logs_enable_handler(httpd_req_t *req) {
    LOG_I(TAG, "🔧 API: Logger enable/disable requested");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    cJSON *root = NULL;
    esp_err_t recv_ret = recv_json_object_body(req, 256, &root);
    if (recv_ret != ESP_OK) {
        return recv_ret;
    }

    cJSON *enabled_item = cJSON_GetObjectItem(root, "enabled");
    if (!cJSON_IsBool(enabled_item)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing 'enabled' field");
        return ESP_FAIL;
    }

    bool enabled = cJSON_IsTrue(enabled_item);
    cJSON_Delete(root);

    logger_set_enabled(enabled);
    LOG_I(TAG, "📝 Logging %s", enabled ? "ENABLED" : "DISABLED");

    // Return success response
    const char *response = enabled ?
        "{\"success\":true,\"message\":\"Logging enabled\"}" :
        "{\"success\":true,\"message\":\"Logging disabled\"}";

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, strlen(response));
}

/**
 * @brief Clear all logs
 * POST /api/logs/clear
 */
static esp_err_t api_logs_clear_handler(httpd_req_t *req) {
    LOG_I(TAG, "🗑️ API: Clear logs requested");

    esp_err_t origin_ret = verify_request_origin(req);
    if (origin_ret != ESP_OK) {
        return origin_ret;
    }

    esp_err_t ret = logger_clear();

    const char *response;
    if (ret == ESP_OK) {
        response = "{\"success\":true,\"message\":\"Logs cleared\"}";
        LOG_I(TAG, "✅ Logs cleared successfully");
    } else {
        response = "{\"success\":false,\"message\":\"Failed to clear logs\"}";
        LOG_E(TAG, "❌ Failed to clear logs");
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, response, strlen(response));
}

// =============================================================================
// SERVER MANAGEMENT
// =============================================================================

/**
 * @brief Initialize and start web server with enhanced stability
 */
esp_err_t web_server_start(void) {
    LOG_I(TAG, "🌐 STARTING ENHANCED WEB SERVER");
    
    if (server_running) {
        LOG_W(TAG, "⚠️ Web server already running");
        return ESP_OK;
    }
   
    // Enhanced server configuration for stability
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = HTTP_PORT;
    config.max_uri_handlers = 20;
    config.stack_size = 12288;      // Increased stack size for JSON processing
    config.max_open_sockets = 4;    // Limit concurrent connections
    config.recv_wait_timeout = 10;  // 10 second receive timeout
    config.send_wait_timeout = 10;  // 10 second send timeout
    config.lru_purge_enable = true; // Enable LRU purging of connections
    config.backlog_conn = 2;        // Limit backlog connections
    
    esp_err_t ret = httpd_start(&http_server, &config);
    if (ret != ESP_OK) {
        LOG_E(TAG, "❌ Failed to start web server: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Register every URI handler, failing the whole start-up if any one of
    // them does not register - a server missing an endpoint silently is worse
    // than one that refuses to come up
    static const httpd_uri_t uri_handlers[] = {
        { .uri = "/",                        .method = HTTP_GET,  .handler = config_page_handler },
        { .uri = "/api/device-info",         .method = HTTP_GET,  .handler = api_device_info_handler },
        { .uri = "/api/all-pids",            .method = HTTP_GET,  .handler = api_supported_pids_handler },
        { .uri = "/api/displayed-pids",      .method = HTTP_GET,  .handler = api_displayed_pids_handler },
        { .uri = "/api/config/save",         .method = HTTP_POST, .handler = api_save_config_handler },
        { .uri = "/api/save-current-device", .method = HTTP_POST, .handler = api_save_current_device_handler },
        { .uri = "/api/clear-current-device",.method = HTTP_POST, .handler = api_clear_current_device_handler },
        { .uri = "/api/clear-all-config",    .method = HTTP_POST, .handler = api_clear_all_config_handler },
        { .uri = "/api/add-custom-pid",      .method = HTTP_POST, .handler = api_add_custom_pid_handler },
        { .uri = "/api/delete-custom-pid",   .method = HTTP_POST, .handler = api_delete_custom_pid_handler },
        { .uri = "/api/update-custom-pid",   .method = HTTP_POST, .handler = api_update_custom_pid_handler },
        { .uri = "/api/logs",                .method = HTTP_GET,  .handler = api_logs_download_handler },
        { .uri = "/api/logs/status",         .method = HTTP_GET,  .handler = api_logs_status_handler },
        { .uri = "/api/logs/enable",         .method = HTTP_POST, .handler = api_logs_enable_handler },
        { .uri = "/api/logs/clear",          .method = HTTP_POST, .handler = api_logs_clear_handler },
    };

    const size_t handler_count = sizeof(uri_handlers) / sizeof(uri_handlers[0]);
    _Static_assert(sizeof(uri_handlers) / sizeof(uri_handlers[0]) <= 20,
                   "uri_handlers exceeds config.max_uri_handlers");

    for (size_t i = 0; i < handler_count; i++) {
        ret = httpd_register_uri_handler(http_server, &uri_handlers[i]);
        if (ret != ESP_OK) {
            LOG_E(TAG, "❌ Failed to register handler %s: %s",
                  uri_handlers[i].uri, esp_err_to_name(ret));
            httpd_stop(http_server);
            http_server = NULL;
            return ret;
        }
    }

    server_running = true;
    LOG_I(TAG, "✅ Enhanced web server started successfully");
    LOG_I(TAG, "   📍 URL: http://%s", DEFAULT_AP_IP);
    LOG_I(TAG, "   🔌 Port: %d", HTTP_PORT);
    LOG_I(TAG, "   ⚙️ Max connections: %d", config.max_open_sockets);
    LOG_I(TAG, "   🛡️ Timeouts: recv=%ds, send=%ds", config.recv_wait_timeout, config.send_wait_timeout);
    LOG_I(TAG, "   🎛️ Features: Device management, PID configuration, Config save/clear");
    
    return ESP_OK;
}

/**
 * @brief Stop web server
 */
esp_err_t web_server_stop(void) {
    LOG_I(TAG, "⏹️ STOPPING WEB SERVER");
    
    if (!server_running) {
        LOG_W(TAG, "⚠️ Web server not running");
        return ESP_OK;
    }
    
    esp_err_t ret = httpd_stop(http_server);
    if (ret == ESP_OK) {
        http_server = NULL;
        server_running = false;
        LOG_I(TAG, "✅ Web server stopped");
    } else {
        LOG_E(TAG, "❌ Failed to stop web server: %s", esp_err_to_name(ret));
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
        LOG_E(TAG, "❌ Invalid URL buffer parameters");
        return ESP_ERR_INVALID_ARG;
    }
    
    if (!server_running) {
        LOG_W(TAG, "⚠️ Web server not running - cannot provide URL");
        return ESP_ERR_INVALID_STATE;
    }
    
    int ret = snprintf(url_buffer, buffer_size, "http://%s", DEFAULT_AP_IP);
    if (ret < 0 || (size_t)ret >= buffer_size) {
        LOG_E(TAG, "❌ URL buffer too small (needed: %d, provided: %zu)", ret, buffer_size);
        return ESP_ERR_INVALID_SIZE;
    }
    
    LOG_I(TAG, "📍 Web server URL: %s", url_buffer);
    return ESP_OK;
}