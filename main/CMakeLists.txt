# Enhanced CMakeLists.txt with configuration system
# Add these components to your existing CMakeLists.txt

idf_component_register(
    SRCS 
        "main.c"
        "ble.c"
        "config.c"
        "obd2.c"
        "elm327.c"
        "lvgl_ui.c"
                  # NEW: Web configuration system
              # NEW: Configuration UI components
        
    INCLUDE_DIRS 
        "."
        
    REQUIRES 
        esp_lcd
        esp_lcd_touch_cst816s
        esp_timer
        driver
        spi_flash
        lvgl
        bt
        spiffs
        nvs_flash
        esp_wifi              # Required for WiFi AP mode
        esp_http_server       # Required for configuration web server
        esp_http_client
        esp_netif            # Required for network interface
        esp_event            # Required for event handling
        lwip                 # Required for TCP/IP stack
        json                 # Required for cJSON (configuration data)
        
    EMBED_FILES
        # Optional: Embed any static web assets
        # "www/config.html"
        # "www/style.css"
        # "www/script.js"
)

# Component configuration options
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    CONFIG_WEB_ENABLED=1                    # Enable web configuration
    CONFIG_HTTPD_MAX_REQ_HDR_LEN=512       # HTTP header length
    CONFIG_HTTPD_MAX_URI_LEN=512           # HTTP URI length
    LVGL_CONFIG_UI_ENABLED=1               # Enable LVGL configuration UI
)

# Add compile flags for enhanced features
target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-format-truncation    # Suppress format truncation warnings
    -Wno-unused-function      # Suppress unused function warnings for debug code
)