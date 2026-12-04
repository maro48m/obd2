# OBD2 Gauge – dokumentacja techniczna

Firmware wyświetlacza parametrów OBD2 na ESP32-S3 (ESP-IDF + FreeRTOS + NimBLE + LVGL 9).
Urządzenie łączy się przez BLE z adapterem ELM327, cyklicznie odpytuje wybrany PID i pokazuje
wynik na okrągłym ekranie 360×360 (zegar, liczba albo pasek). Konfiguracja odbywa się przez
przeglądarkę – urządzenie na żądanie wystawia własny punkt dostępu WiFi.

## Spis dokumentów

| Dokument | Zawartość |
|----------|-----------|
| [README.md](README.md) | Przegląd, architektura, taski, sekwencja startu |
| [modules.md](modules.md) | Opis każdego modułu źródłowego i jego publicznego API |
| [obd2-communication.md](obd2-communication.md) | Pełna ścieżka komunikacji BLE → ELM327 → OBD2, tabela PID, parsowanie |
| [configuration-and-web.md](configuration-and-web.md) | Konfiguracja SPIFFS, WiFi AP, Web API, logger CSV |

---

## 1. Sprzęt

| Element | Wariant domyślny (ESP32-S3) | Wariant `USE_GC9A01` (ESP32-C3) |
|---------|-----------------------------|----------------------------------|
| Wyświetlacz | ST77916 360×360, QSPI (SCK 9, D0–D3 = 11–14, CS 10, RST 47) | GC9A01 240×240, SPI (SCLK 6, MOSI 7, DC 2, CS 10) |
| Podświetlenie | GPIO 15 | GPIO 3 |
| Dotyk | CST816S, I2C (SDA 7, SCL 8, INT 41, RST 40) | I2C (SDA 4, SCL 5) |
| BLE | NimBLE, tylko rola central | jw. |
| Pamięć danych | partycja SPIFFS 4 MB | jw. |
| Niewykorzystane | I2S audio (BCK 18, WS 16, DO 17, MUTE 48), mikrofon I2S, SD-MMC | – |

Piny są zdefiniowane w `main/main.h`. Wariant GC9A01 włącza się automatycznie dla
`CONFIG_IDF_TARGET_ESP32C3`.

### Tablica partycji (`partitions.csv`)

| Nazwa | Typ | Rozmiar |
|-------|-----|---------|
| `nvs` | data/nvs | 24 KB |
| `phy_init` | data/phy | 4 KB |
| `factory` | app | 8 MB |
| `spiffs` | data/spiffs | 4 MB |

Brak partycji OTA – aktualizacja wyłącznie przez USB.

### Zależności (`main/idf_component.yml`)

- `lvgl/lvgl ^9.3.0`
- `espressif/esp_lcd_st77916 ^1.0.1`
- `espressif/esp_lcd_touch_cst816s ^1.1.0`
- `esp_lcd_gc9a01 ^1.2.0`
- komponenty IDF: `bt` (NimBLE), `esp_wifi`, `esp_http_server`, `spiffs`, `json` (cJSON), `nvs_flash`

---

## 2. Architektura warstwowa

```mermaid
flowchart TB
    subgraph UI["Warstwa prezentacji"]
        LVGL["lvgl_ui.c<br/>ekrany LVGL"]
        WEB["web_server.c<br/>HTTP + strona www"]
    end
    subgraph APP["Warstwa aplikacji (main.c)"]
        OBDTASK["obd2_task<br/>(odpytywanie PID)"]
        DISPTASK["display_task<br/>(kolejka UI + LVGL)"]
        TOUCH["touch_lcd_cb<br/>(gesty)"]
        WIFI["WiFi AP"]
        DEMO["demo mode"]
    end
    subgraph PROTO["Warstwa protokołu"]
        OBD2["obd2.c<br/>tabela PID, parser"]
        ELM["elm327.c<br/>maszyna stanów ELM327"]
    end
    subgraph TRANS["Warstwa transportu"]
        BLE["ble.c<br/>NimBLE central, GATT"]
    end
    subgraph STORE["Warstwa danych"]
        CFG["config.c<br/>device_config.json"]
        LOG["logger.c<br/>obd2_log.csv"]
    end

    OBDTASK --> OBD2 --> ELM --> BLE
    BLE -- notyfikacje --> ELM -- odpowiedź --> OBD2 -- callback --> OBDTASK
    OBDTASK -. ui_command_t .-> DISPTASK --> LVGL
    TOUCH --> DEMO
    TOUCH --> WIFI --> WEB --> CFG
    OBDTASK --> CFG
    BLE --> CFG
    OBD2 -.-> LOG
```

Zasady podziału:

- **`ble.c`** zna tylko GATT/GAP – nie interpretuje treści danych, przekazuje notyfikacje do `elm327.c`.
- **`elm327.c`** odpowiada za wykrycie charakterystyk, terminator linii, inicjalizację adaptera
  i składanie fragmentów odpowiedzi do znaku zachęty `>`.
- **`obd2.c`** zna semantykę OBD2: tabela PID, nagłówki CAN (`ATSH`), parsowanie i przeliczanie wartości.
- **`main.c`** spina całość: taski, ekran, dotyk, WiFi, tryb demo.
- **LVGL jest dotykany wyłącznie z `display_task`** (pod `ui_mutex`). Pozostałe konteksty wysyłają
  komendy przez kolejkę `ui_command_queue`.

---

## 3. Taski i konteksty wykonania

| Kontekst | Rdzeń | Priorytet | Stos | Rola |
|----------|-------|-----------|------|------|
| `app_main` (pętla główna) | – | domyślny | – | Inicjalizacja, potem co 10 s monitoring sterty |
| `display_task` | 1 | 10 | 12 KB (8 KB na C3) | Obsługa `ui_command_queue`, `lv_timer_handler()` co ~20 ms |
| `obd2_task` | 0 | 5 | 8 KB | Wysyłanie żądań PID w pętli, tryb demo |
| NimBLE host (`nimble_host_task`) | 0 | z konfiguracji IDF | 8 KB (`CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE`) | Zdarzenia GAP/GATT, **notyfikacje → parsowanie → callback** |

Istotne opcje `sdkconfig`: `CONFIG_BT_NIMBLE_MAX_CONNECTIONS=1` (jedno połączenie BLE naraz – adaptery
testowane są sekwencyjnie), `CONFIG_SPIRAM=y`, `CONFIG_FREERTOS_HZ=1000`.
| FreeRTOS timer service | – | – | – | `response_timer`, `smart_detection_timer`, timery BLE i loggera |
| esp_timer | – | – | – | `lvgl_tick` (20 ms), `screen_off_timer` (1 s) |
| `httpd` | – | – | – | Handlery Web API (tylko gdy AP aktywny) |

> Ważne: cała ścieżka odbioru danych (`elm327_handle_notification` → `obd2_parse_response` →
> `obd2_response_cb` → `send_ui_command`) wykonuje się **w kontekście hosta NimBLE**. Callbacki nie
> powinny blokować – UI jest aktualizowany asynchronicznie przez kolejkę.

### Synchronizacja

| Obiekt | Typ | Chroni |
|--------|-----|--------|
| `ui_command_queue` | `QueueHandle_t`, 10 × `ui_command_t` | Przekazywanie komend do `display_task` |
| `ui_mutex` | mutex | Wywołania LVGL |
| mutex w `config.c` (`config_lock/unlock`) | mutex | `g_config_manager` – czytany przez `obd2_task`/`display_task`, zapisywany przez `httpd` |
| mutex w `logger.c` | mutex | Bufor zapisu i plik CSV |
| `wifi_mode_active` | `volatile bool` | Wstrzymanie odpytywania OBD2 i blokada komend UI w trybie WiFi |

`obd2_task` i `display_task` czytają listę PID przez `config_get_display_list_snapshot()` –
kopię, a nie wskaźnik do danych, które może w tym czasie nadpisać serwer HTTP.

---

## 4. Sekwencja startu (`app_main`)

1. `nvs_flash_init()` (z wymazaniem przy błędzie wersji)
2. Utworzenie `ui_command_queue` i `ui_mutex`
3. `init_configuration_system()` → `config_init()` (montaż SPIFFS) → `config_load()` → `logger_init()`
4. `init_display()` – magistrala, panel, dotyk, rejestracja w LVGL
5. Timer `lvgl_tick` (20 ms), `init_screen()`, timer wygaszania ekranu (1 s, wygaszenie po 60 s)
6. `elm327_init()` – kolejki i timery (`response_timer` = `RESPONSE_TIMEOUT_MS`, `smart_detection_timer`)
7. `obd2_init(obd2_response_cb)` – rejestracja callbacku, reset śledzonego stanu ELM327
8. `ble_init()` – `nimble_port_init()`, `sync_cb = on_ble_sync`, start hosta
9. Start `display_task` (core 1), potem `obd2_task` (core 0)
10. Pętla główna: co 10 s sprawdzenie sterty, `cleanup_memory()` poniżej `MIN_HEAP_THRESHOLD`

Po synchronizacji stosu NimBLE (`on_ble_sync`) firmware próbuje połączyć się z zapisanym
urządzeniem, a gdy go nie ma, rozpoczyna skanowanie – szczegóły w
[obd2-communication.md](obd2-communication.md).

---

## 5. Obsługa dotyku i ekranów

| Gest | Działanie | Implementacja |
|------|-----------|---------------|
| Swipe w dół / w górę (Δy > 50 px, Δx < 30 px, < 1 s) | Następny / poprzedni PID z listy, natychmiastowe żądanie | `cycle_to_next_pid()` → `config_cycle_active_pid()` |
| Przytrzymanie ≥ 3 s, puszczenie | Włączenie / wyłączenie WiFi AP | `handle_long_press_config_operation()` |
| Przytrzymanie ≥ 5 s, puszczenie | Włączenie / wyłączenie trybu demo (wymaga połączonego ELM327) | `demo_mode_start()` / `demo_mode_stop()` |
| Dowolny dotyk | Wybudzenie podświetlenia, reset licznika 60 s | `touch_lcd_cb()` |

Ekrany (`screen_type_t` w `ui_types.h`):

| Ekran | Kiedy |
|-------|-------|
| `SCREEN_CONNECTION_INFO` | Skanowanie, łączenie, test ELM327 |
| `SCREEN_NO_DEVICE` | Błąd połączenia lub brak skonfigurowanych PID |
| `SCREEN_PID_GAUGE` / `NUMERIC` / `BAR` | Wyświetlanie wartości aktywnego PID (typ z konfiguracji) |
| `SCREEN_WIFI_QR` | QR z danymi logowania do AP |
| `SCREEN_WEB_QR` | QR z adresem `http://192.168.4.1` po podłączeniu klienta |
| `SCREEN_DEMO_MODE` | Przegląd wszystkich PID z licznikiem postępu |

### Tryb demo

Tryb demo przechodzi sekwencyjnie przez **całą** tabelę PID (wbudowane + własne). Dla każdego PID
wysyła 3 żądania (`DEMO_REQUESTS_PER_PID`) w odstępach 1 s, czeka do 5 s na odpowiedź
(`DEMO_RESPONSE_TIMEOUT_MS`) i pokazuje wynik lub `TIMEOUT`. Służy do sprawdzenia, które PID-y
obsługuje dany samochód / emulator. Odpowiedzi są logowane do CSV, jeśli logger jest włączony.

---

## 6. Logowanie diagnostyczne

Każdy moduł ma własny poziom szczegółowości w `types.h`:

```c
#define OBD2_VERBOSE_LOGS 1
#define ELM327_VERBOSE_LOGS 1
#define BLE_VERBOSE_LOGS 2
#define LVGL_VERBOSE_LOGS 0
#define MAIN_VERBOSE_LOGS 1
#define CONFIG_VERBOSE_LOGS 0
#define WEB_SERVER_VERBOSE_LOGS 0
#define LOGGER_VERBOSE_LOGS 0
```

Makra `LOG_I/LOG_W/LOG_D` są wycinane przez preprocesor przy poziomie 0; `LOG_E` działa zawsze.
Bloki `#if XXX_VERBOSE_LOGS == 2` zawierają szczegółowe śledzenie (np. zrzuty buforów BLE).
**Nie umieszczaj logiki w blokach `#if ..._VERBOSE_LOGS`** – zostanie usunięta w buildzie produkcyjnym
(tak powstał naprawiony błąd przepełnienia bufora w `process_universal_buffer`).

---

## 7. Budowanie

```bash
# ESP32-S3 (domyślnie)
idf.py set-target esp32s3
idf.py build
idf.py flash monitor

# ESP32-C3 + GC9A01
idf.py set-target esp32c3
idf.py -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.c3.defaults" build
```

> Uwaga: plik `sdkconfig.c3.defaults` nie występuje obecnie w repozytorium – wariant C3 wymaga
> jego odtworzenia przed budowaniem.

Do testów bez samochodu służy emulator MicroPython (`D:\projekty\mpy_rozne\obd2_emulator.py`),
rozgłaszający się jako `OBDII` z serwisem FFF0/FFF1/FFF2 i obsługujący wszystkie PID-y z tabeli.
