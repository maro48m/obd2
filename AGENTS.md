# OBD2 Gauge – ESP32-S3 + ELM327 BLE

Projekt wyświetlacza OBD2 na ESP32-S3 z okrągłym ekranem ST77916 (360×360), komunikacją BLE z adapterem ELM327 i interfejsem web do konfiguracji.

## Hardware

| Element | Szczegóły |
|---------|-----------|
| MCU | ESP32-S3 (240 MHz, dual-core) |
| Wyświetlacz | ST77916 360×360, SPI (8-bit GPIO bus) |
| Dotyk | CST816S, I2C (GPIO 8=SDA, 7=SCL) |
| BLE | Wbudowany (NimBLE, tylko central) |
| Flash | SPIFFS 4 MB (config + logi) |
| Wariant C3 | GC9A01 240×240 (kompilacja przez `USE_GC9A01`) |

## Struktura plików

```
main/
  main.c          – Rdzeń aplikacji: taski, ekrany, WiFi AP, demo mode
  ble.c           – Stos NimBLE: skanowanie, GATT discovery, połączenie
  elm327.c        – Protokół ELM327: smart detection, state machine
  obd2.c          – Tabela 165 PIDów (tryb 01), parsowanie odpowiedzi
  lvgl_ui.c/.h    – Ekrany LVGL: gauge, numeric, bar, demo, QR
  config.c/.h     – Zapis konfiguracji SPIFFS (JSON)
  web_server.c    – HTTP API + mobilny interfejs www
  logger.c/.h     – Logowanie CSV do SPIFFS
  types.h         – Definicje typów
  ui_types.h      – Typy UI (ekrany, komendy, touch)
  lv_font_*.c     – Polskie fonty Montserrat 12-48px + numeryczne 80/96px
```

## Budowanie

```bash
idf.py set-target esp32s3
idf.py build
idf.py flash monitor
```

ESP32-C3:
```bash
idf.py set-target esp32c3
idf.py -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.c3.defaults" build
```

## Architektura

### Taski FreeRTOS
| Task | Rdzeń | Priorytet | Stack |
|------|-------|-----------|-------|
| `display_task` | Core 1 | 10 | 12 KB |
| `obd2_task` | Core 0 | 5 | 8 KB |
| NimBLE host | Core 0 | 4 | 20 KB |

### Komunikacja między taskami
- **UI queue** – `ui_cmd_queue` (10 wpisów `ui_command_t`): komendy od OBD2/BLE do display_task
- **BLE callbacks** – wywoływane z kontekstu NimBLE, nie blokować

### State machine BLE (`ble_state_t`)
```
SCANNING → CONNECTING → DISCOVERING_SERVICES → TESTING_ELM327 → CONNECTED
```

### State machine ELM327 (`elm327_state_t`)
```
DISCONNECTED → SMART_DETECTING → TESTING → INITIALIZING → READY
```
Smart detection testuje wszystkie kombinacje characteristic (write/notify/read) z terminatorami `\r` i `\r\n`.

## Konfiguracja (SPIFFS `/spiffs/device_config.json`)
- Zapamiętane urządzenie BLE: nazwa, adres MAC, UUID serwisu i charakterystyk, metoda odpowiedzi (notify/read)
- Lista wyświetlanych PIDów: indeks, typ wyświetlania (gauge/numeric/bar), interwał ms
- Maks. 5 PIDów na liście wyświetlania, 20 własnych PIDów

## Sterowanie dotykiem
- **Swipe pionowy** – przełączanie między PIDami na liście
- **Long press 3s** – WiFi AP toggle (zapis/czyszczenie urządzenia)
- **Long press 5s** – Demo mode toggle (wymaga połączenia z ELM327)

## WiFi AP
- Włączany długim przytrzymaniem (3s)
- Losowe SSID/hasło, WPA2
- IP: 192.168.4.1
- Wyświetla QR kod z adresem URL

## Web API

| Endpoint | Opis |
|----------|------|
| `GET /` | Interfejs konfiguracyjny (mobile) |
| `GET /api/config/status` | Stan konfiguracji |
| `GET /api/pids/supported` | Wszystkie PIDy OBD2 (165 szt.) |
| `GET /api/pids/displayed` | Aktualnie wyświetlane PIDy |
| `POST /api/config/save` | Zapisz konfigurację urządzenia |
| `POST /api/pids/save` | Zapisz listę PIDów |
| `POST /api/device/clear` | Rozłącz i zapomnij urządzenie |
| `GET /api/logs/download` | Pobierz CSV z logami |
| `POST /api/logs/enable` | Włącz/wyłącz logowanie |
| `POST /api/logs/clear` | Wyczyść logi |

## Logger
- Plik: `/spiffs/obd2_log.csv`
- Format: `Timestamp,PID,Value,RawResponse`
- Bufor 4 KB, flush co 30 s
- Maks. 256 KB (auto-rotate)
- Raw response przechwytywany w `elm327.c` przed parsowaniem

## Emulator (oddzielny projekt)
- Lokalizacja: `D:\projekty\mpy_rozne\obd2_emulator.py`
  (UWAGA: `main.py` w tym katalogu to inny projekt — czytnik kamery MLX90640, NIE emulator OBD2)
- MicroPython na ESP32 z BLE (`bluetooth` + `aioble`)
- Rozgłasza się pod nazwą `OBDII` (pasuje do filtra `OBD`/`ELM`/`327` w firmware)
- Obsługuje **wszystkie 165 PIDów** z tabeli firmware (Mode 01)
- Symulowane dane: RPM/prędkość sinusoidalnie, temp z rozgrzewką, napięcie
- Serwis BLE: FFF0/FFF1/FFF2/FFF3 (identyczne UUID jak prawdziwy ELM327)
- Uruchomienie: wgraj `obd2_emulator.py` jako `main.py` na płytkę emulatora albo w REPL `import obd2_emulator`

---

## Co pozostało do zrobienia

### Naprawione (bug hunt 2026-07-20)

- [x] **Przepełnienie bufora w `process_universal_buffer`** (`elm327.c`)
  Strażnik przepełnienia był wewnątrz `#if ELM327_VERBOSE_LOGS == 2`, więc w buildzie produkcyjnym (poziom 0) był wycięty przez preprocesor → nieograniczona akumulacja notyfikacji do 1024-bajtowego bufora. Strażnik wyciągnięty poza `#if`, używa `sizeof(buf->buffer)`, dodany clamp pojedynczego fragmentu.
- [x] **Niespójny `UNIVERSAL_BUFFER_SIZE`** (`elm327.c`)
  Stała 64 vs faktyczne pole `buffer[1024]` — powodowała obcinanie odpowiedzi OBD >63 znaków w `process_complete_response`. Ujednolicona do 1024.
- [x] **Dereferencja NULL `active_device`** (`elm327.c`)
  `elm327_handle_notification` i `elm327_read_callback` czytały `active_device->...` bez kontroli NULL; callback po rozłączeniu → crash. Dodane sprawdzenia na wejściu.
- [x] **Zaszyte prywatne dane WiFi + wymuszony STA** (`main.c`)
  AP startował w `WIFI_MODE_APSTA` i łączył się z zaszytą siecią domową. Zmienione na czysty `WIFI_MODE_AP`, poświadczenia usunięte.
- [x] **Przepełnienie `s_buffer` przy nieudanym flush** (`logger.c`)
  Dodana ponowna kontrola miejsca po `logger_flush()` przed `memcpy`.
- [x] **Usunięto debug logging z config.c** (dawniej `config.c:511`)
  Martwy blok debug-dump całego JSON usunięty (makra `LOG_I` były już wyciszone przy `CONFIG_VERBOSE_LOGS=0`).
- [x] **Martwy `memset(&active_device, ...)`** (`elm327.c`)
  Zerował sam wskaźnik zamiast struktury — usunięty.

Pozostałe do rozważenia z bug huntu:
- [ ] **Weryfikacja odpowiedzi „OK" po `ATSH`** (`obd2.c` `send_header_change_command`)
  Zamiast stałego `vTaskDelay(150 ms)` + założenia sukcesu — poczekać na potwierdzenie ELM327, by stan nagłówka nie rozjeżdżał się przy zmianach nagłówka dla PID-ów Mode 21/22.

### Wysoki priorytet

- [ ] **Re-enable RSSI filtering** (`ble.c:2253`)
  Filtrowanie siły sygnału jest wyłączone komentarzem `// TEMPORARILY DISABLE RSSI CHECK FOR DEBUGGING`. Urządzenie łączy się z każdym adapterem bez względu na odległość. Należy przywrócić próg RSSI (np. -80 dBm) po zakończeniu testów z emulatorem.

- [ ] **Tryb demo bez połączenia z ELM327**
  Aktualnie demo mode wymaga aktywnego połączenia BLE. Warto umożliwić tryb demonstracyjny offline (symulowane wartości) do prezentacji urządzenia bez adaptera.

- [ ] **Odczyt DTC (Diagnostic Trouble Codes)**
  Tabela PIDów zawiera wpisy dla `0101` (Monitor Status) i `0102` (Freeze Frame DTC) z `parse_fn`, ale brak jest ekranu wyświetlającego błędy i ich nazwy. Należy dodać:
  - Ekran listy kodów błędów
  - Dekodowanie trybu 03 (request DTC list)
  - Możliwość kasowania kodów (tryb 04)

- [ ] **Konfigurowalny timeout odpowiedzi OBD2**
  `RESPONSE_TIMEOUT_MS = 1000` jest hardkodowany w `types.h`. Różne samochody i protokoły mogą wymagać innych timeoutów. Dodać do web UI jako opcję konfiguracji.

### Średni priorytet

- [ ] **Obsługa wielu urządzeń / lista ulubionych**
  Aktualnie zapamiętywane jest tylko jedno urządzenie. Przydałaby się lista kilku zapamiętanych adapterów (np. auto/domowy).

- [ ] **Własne PIDy przez web UI**
  Endpoint `POST /api/pids/add` istnieje w `web_server.c` ale jest oznaczony jako placeholder. Należy zaimplementować formularz w interfejsie www do dodawania niestandardowych PIDów (Mode 21/22).

- [ ] **Ekran statystyk połączenia**
  Dane debug (`debug_info_t`) są zbierane (czasy odpowiedzi, liczba sukcesów/błędów), ale brak ekranu UI do ich wyświetlenia. Przydatny do diagnostyki jakości połączenia BLE.

- [ ] **Automatyczna rotacja logów**
  Logger ma limit 256 KB i `auto-rotate`, ale mechanizm rotacji powinien być przetestowany i zweryfikowany – czy stary plik jest kasowany czy nadpisywany od początku.

- [ ] **Zapis timestampów w loggerze**
  Aktualnie logger zapisuje czas od uruchomienia (uptime). Bez RTC nie ma realnego czasu. Można dodać synchronizację NTP przez WiFi AP (po połączeniu z siecią) albo zapis tylko uptime z wyraźną adnotacją.

- [ ] **Persistence trybu wyświetlania (gauge/numeric/bar)**
  Typ wyświetlania dla każdego PIDu jest zapisywany w konfiguracji, ale po zmianie swipe'em nie jest automatycznie zapisywany. Dodać auto-save po zmianie lub przycisk „zapisz bieżący układ".

### Niski priorytet / Ulepszenia UX

- [ ] **Feedback wizualny przy zapisie konfiguracji**
  Po wysłaniu POST do web API brak informacji zwrotnej na wyświetlaczu urządzenia (np. „Konfiguracja zapisana").

- [ ] **Animacja przełączania PIDów**
  Swipe pionowy natychmiast przełącza ekran. Prosta animacja slide-in/slide-out poprawiłaby UX.

- [ ] **Wyświetlanie nazwy urządzenia na ekranie połączenia**
  Ekran `SCREEN_CONNECTION_INFO` pokazuje status, ale po połączeniu można wyświetlić nazwę i adres MAC adaptera.

- [ ] **Obsługa protokołów CAN (11-bit vs 29-bit)**
  Firmware wysyła `ATSP0` (auto-detect). Dodać opcję ręcznego wyboru protokołu przez web UI (ATSP4=ISO 15765, ATSP6=CAN 500k itp.).

- [ ] **Tryb ciemny / jasny ekran**
  Aktualnie schemat kolorów jest hardkodowany w `lvgl_ui.c`. Dodać opcję zmiany jasności lub schematu kolorów.

- [ ] **Dźwięk/wibracja przy alarmach**
  Sprzęt ma piny I2S (GPIO 18/16/17) i pin mute (48). Można dodać dźwiękowy sygnał przy przekroczeniu zakresu wartości.

### Kod / Techniczny dług

- [ ] **Wyjaśnić/usunąć komentarze o callback stub** (`ble.c:1779, 1888`)
  Komentarze „MODIFIED on_ble_sync" są mylące – albo usunąć komentarze albo dodać wyjaśnienie co zostało zmienione i dlaczego.

- [ ] **Testy integracyjne z emulatorem**
  Uruchomić firmware Demo Mode i przeiterowac przez wszystkie 165 PIDów z emulatorze, zweryfikować które parsują poprawnie, które zwracają `NO DATA`.

- [ ] **OTA (Over-The-Air update)**
  Partycja factory zajmuje 8 MB. Można dodać drugą partycję OTA i mechanizm aktualizacji przez web UI (upload .bin).
