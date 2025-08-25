#include "web_server.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include <string.h>

static const char *TAG = "WEB_SERVER";

// HTTP Server handle
static httpd_handle_t http_server = NULL;
static bool server_running = false;

// Default AP IP address (ESP32 standard)
#define DEFAULT_AP_IP "192.168.4.1"
#define HTTP_PORT 80

// Forward declarations
static esp_err_t config_get_handler(httpd_req_t *req);

// =============================================================================
// HTTP REQUEST HANDLERS
// =============================================================================

/**
 * @brief Main configuration page handler
 */
static esp_err_t config_get_handler(httpd_req_t *req) {
    ESP_LOGI(TAG, "🌐 HTTP request received for configuration page");
    
    // Simple HTML page with "obd2 config!" message
    const char* html_content = 
        "<!DOCTYPE html>"
        "<html>"
        "<head>"
        "<title>OBD2 Config</title>"
        "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">"
        "<style>"
        "body { "
            "font-family: Arial, sans-serif; "
            "text-align: center; "
            "margin: 50px auto; "
            "max-width: 600px; "
            "background-color: #f0f0f0; "
        "}"
        "h1 { "
            "color: #00A8FF; "
            "font-size: 2.5em; "
            "margin-bottom: 30px; "
        "}"
        ".config-message { "
            "font-size: 1.2em; "
            "color: #333; "
            "background: white; "
            "padding: 20px; "
            "border-radius: 10px; "
            "box-shadow: 0 2px 10px rgba(0,0,0,0.1); "
        "}"
        "</style>"
        "</head>"
        "<body>"
        "<h1>OBD2 Config!</h1>"
        "<div class=\"config-message\">"
        "<p>Configuration interface will be extended here.</p>"
        "<p>This page is ready for future OBD2 configuration features.</p>"
        "</div>"
        "</body>"
        "</html>";
    
    // Send response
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

// =============================================================================
// PUBLIC FUNCTIONS
// =============================================================================

esp_err_t web_server_start(void) {
    if (server_running) {
        ESP_LOGW(TAG, "⚠️ Web server already running");
        return ESP_OK;
    }
    
    ESP_LOGI(TAG, "🌐 Starting web server...");
    
    // Configure HTTP server
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = HTTP_PORT;
    config.max_open_sockets = 4;
    config.max_uri_handlers = 8;
    config.max_resp_headers = 8;
    config.lru_purge_enable = true;
    config.stack_size = 8192;  // Increase stack size for stability
    
    // Start the HTTP server
    esp_err_t ret = httpd_start(&http_server, &config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to start HTTP server: %s", esp_err_to_name(ret));
        return ret;
    }
    
    // Register URI handlers
    httpd_uri_t root_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = config_get_handler,
        .user_ctx = NULL
    };
    
    ret = httpd_register_uri_handler(http_server, &root_uri);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "❌ Failed to register URI handler: %s", esp_err_to_name(ret));
        httpd_stop(http_server);
        http_server = NULL;
        return ret;
    }
    
    server_running = true;
    ESP_LOGI(TAG, "✅ Web server started successfully");
    ESP_LOGI(TAG, "   🔗 Access at: http://%s/", DEFAULT_AP_IP);
    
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