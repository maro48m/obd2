# OBD2 Gauge – ESP32-S3 + ELM327 BLE

Projekt wyświetlacza OBD2 na ESP32-S3 z okrągłym ekranem ST77916 (360×360), komunikacją BLE z adapterem ELM327 i interfejsem web do konfiguracji.

Szczegółowa dokumentacja kodu: `docs/` – `README.md` (przegląd, taski, start), `obd2-communication.md` (BLE → ELM327 → OBD2, znane ograniczenia), `modules.md` (moduły i funkcje), `configuration-and-web.md` (config JSON, WiFi AP, Web API, logger).

## Hardware

| Element | Szczegóły |
|---------|-----------|
| MCU | ESP32-S3 (240 MHz, dual-core) |
| Wyświetlacz | ST77916 360×360, QSPI (SCK 9, D0–D3 = 11–14, CS 10, RST 47) |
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
> Uwaga: pliku `sdkconfig.c3.defaults` nie ma w repozytorium – build C3 tą komendą nie zadziała, dopóki nie zostanie dodany.

## Architektura

### Taski FreeRTOS
| Task | Rdzeń | Priorytet | Stack |
|------|-------|-----------|-------|
| `display_task` | Core 1 | 10 | 12 KB (C3: 8 KB) |
| `obd2_task` | Core 0 | 5 | 8 KB |
| NimBLE host | – | – | 8 KB (`CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE`) |

### Komunikacja między taskami
- **UI queue** – `ui_command_queue` (10 wpisów `ui_command_t`): komendy od OBD2/BLE do display_task
- **`ui_mutex`** – LVGL wolno wywoływać tylko z `display_task` (pod mutexem)
- **Lista PID** – taski czytają kopię przez `config_get_display_list_snapshot()` (serwer HTTP modyfikuje oryginał)
- **BLE callbacks** – wywoływane z kontekstu NimBLE (tam też działa parsowanie odpowiedzi ELM327), nie blokować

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
- Własny PID: `start_byte`, `data_bytes` 1–4, `is_signed`, `bit_mask` (ciągła); identyfikowany po `id` (indeks tabeli) – kilka własnych PID-ów może czytać ten sam blok (np. `2101`), parser woła callback dla każdego dopasowania, ekran pokazuje tylko aktywny PID
- Nagłówek własnego PID-u: puste (`7DF`) albo 11-bit (3 znaki hex, `000`–`7F7`). Dla nagłówków spoza `7DF`/`7E0`–`7E7` planista po `ATSH` ustawia filtr odbioru `ATCRA<nagłówek+8>` (np. `7C6` → `7CE`), przy powrocie – `ATCRA` (domyślny)
- Tabela wbudowana = tylko tryb 01; PID-y producenta wyłącznie jako własne (szablony EV na stronie www). `builtin_pid_count` w pliku – przy zmianie tabeli `pid_index` listy wyświetlania jest migrowany (wpisy wbudowane dodawać/usuwać tylko na końcu tabeli)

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

Rejestracja handlerów: `web_server_start()`. Każdy `POST` wymaga nagłówka `Host: 192.168.4.1` (ochrona CSRF, inaczej 403). Pola żądań: `docs/configuration-and-web.md`.

| Endpoint | Opis |
|----------|------|
| `GET /` | Interfejs konfiguracyjny (mobile) |
| `GET /api/device-info` | Aktualne i zapisane urządzenie BLE |
| `GET /api/all-pids` | Wszystkie PIDy (wbudowane + własne) |
| `GET /api/displayed-pids` | Aktualnie wyświetlane PIDy |
| `POST /api/config/save` | Zapisz listę wyświetlanych PIDów (maks. 5) |
| `POST /api/save-current-device` | Zapisz połączony ELM327 |
| `POST /api/clear-current-device` | Zapomnij urządzenie (PIDy zostają) |
| `POST /api/clear-all-config` | Wyczyść całą konfigurację |
| `POST /api/add-custom-pid` | Dodaj własny PID |
| `POST /api/update-custom-pid` | Edytuj własny PID |
| `POST /api/delete-custom-pid` | Usuń własny PID |
| `GET /api/logs` | Pobierz CSV z logami |
| `GET /api/logs/status` | Stan loggera |
| `POST /api/logs/enable` | Włącz/wyłącz logowanie |
| `POST /api/logs/clear` | Wyczyść logi |

## Logger
- Plik: `/spiffs/obd2_log.csv`
- Nagłówek: `timestamp_ms,pid_name,parsed_value,raw_response` (czas = uptime w ms)
- Bufor 4 KB, flush co 30 s
- Maks. 256 KB – po przekroczeniu usuwane jest najstarsze 25% wierszy (przepisanie przez `obd2_log.tmp`)
- Stan włączenia tylko w RAM – po restarcie logowanie jest wyłączone
- Raw response przechwytywany w `elm327.c` przed parsowaniem

## Emulator (oddzielny projekt)
- Lokalizacja: `D:\projekty\mpy_rozne\obd2_emulator.py`
  (UWAGA: `main.py` w tym katalogu to inny projekt — czytnik kamery MLX90640, NIE emulator OBD2)
- MicroPython na ESP32 z BLE (`bluetooth` + `aioble`)
- Rozgłasza się pod nazwą `OBDII` (pasuje do filtra `OBD`/`ELM`/`327` w firmware)
- Obsługuje **wszystkie 165 PIDów** z tabeli firmware (Mode 01)
- Bloki producenta `2101` / `220101` (`BLOCK_PIDS`) – odpowiedź wieloramkowa ISO-TP; RPM na bajtach 20–21, prąd baterii int16 ze znakiem (0,1 A/bit) na 30–31, flagi na 40 (bit 0 ładowanie, bit 3 sprężarka A/C), temp. płynu na 45, napięcie na 56–57 (`start_byte` własnego PID-u)
- Bloki BMS Kona/Niro EV `220101` / `220105` tylko po `ATSH7E4` (`EV_BLOCK_PIDS`, odpowiedź `7EC`) – układ zgodny z szablonami EV na stronie www (temp. wlotu ujemna/dodatnia – test znaku)
- Rygorystyczny filtr odbioru: odpowiedź z ID spoza `7E8`–`7EF` tylko po `ATCRA<id>` (inaczej `NO DATA`); ID odpowiedzi = nagłówek + 8. Blok zegarów `22B002` po `ATSH7C6` (`CLUSTER_BLOCK_PIDS`, odpowiedź `7CE`): przebieg 24-bit na `start_byte` 8–10 (układ emulatora, nie auta)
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
- [x] **Weryfikacja odpowiedzi „OK" po `ATSH`** – planista `obd2_request_pid()` czeka na `OK` przed wysłaniem PID-u; jedna komenda ELM327 w toku (`command_in_flight`), nagłówek resetowany po `ATZ`/rozłączeniu, usunięte martwe `command_queue`/`response_queue`. Testy hostowe (2026-12-05, plan: `docs/plans/elm327-command-serialization.md`). Do weryfikacji na sprzęcie.

Znalezione przy pisaniu dokumentacji (2026-12-04, szczegóły: `docs/obd2-communication.md` sekcja 6, do weryfikacji na sprzęcie):
- [x] **Podwójny terminator `\r`** (`obd2_send_pid`, `send_header_change_command`) – usunięty; terminator dokleja tylko `elm327_send_command()` (2026-12-05).
- [x] **Mode 22 nigdy nie dopasowany** (`obd2.c`) – parser wycina 6 znaków dla odpowiedzi `62`, dopasowanie bez rozróżniania wielkości liter, testy hostowe (2026-12-05).
- [x] **Odpowiedzi `0100…0160` z inicjalizacji nie są parsowane** – teraz dekodowane przez `obd2_process_support_response()` bez wywołania callbacku UI, testy hostowe (2026-12-05).
- [x] **Błędna baza bitmapy dla `0180`/`01A0`/`01C0`** – zakres wyliczany z kodu odpowiedzi w `obd2_parse_response()`, testy hostowe (2026-12-05).
- [ ] **Tryb demo bez `ui_mutex`** – `update_demo_screen()` / `show_pid_display_screen()` wołane z `obd2_task` i kontekstu NimBLE (wyścig z LVGL).
- [x] **Własny PID bez `responsePid`** (`config.c`) – kod odpowiedzi wyliczany z żądania (tryb + 0x40) przy dodaniu/edycji; stare wpisy naprawiane przy wczytaniu (2026-12-05).
- [x] **`vTaskDelay` w kontekście NimBLE** – usunięte z wszystkich wywoływanych ścieżek (2026-12-05): timery `init_step_timer` (`elm327.c`) i `ble_retry` (`ble.c`), łańcuch zapisów CCCD w `enable_all_notifications`. Do sprawdzenia na emulatorze – szczegóły w `docs/obd2-communication.md` sekcja 6 pkt 5.
- [x] **Martwy kod w `ble.c`** – usunięte nieużywane `ble_deinit`, `ble_reinit`, `ble_cleanup_subscriptions`, `ble_subscribe_to_final_characteristic` (2026-12-05; sprawdzone: plan `docs/plans/elm327-command-serialization.md` ich nie używa).
- [x] **Odpowiedzi wieloliniowe sklejane** – odpowiedź dzielona na linie, ramki ISO-TP (`03E`, `0:…`) składane w jeden blok, przy kilku ECU liczy się pierwsza linia; nie obsługuje wieloramkowych przy `ATH1` (2026-12-06, plan: `docs/plans/isotp-multiframe.md`, `docs/obd2-communication.md` sekcja 3.4.1).
- [ ] **Brak `sdkconfig.c3.defaults`** w repozytorium.

### Wysoki priorytet

- [ ] **Re-enable RSSI filtering** (`ble.c:2256`)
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

- [x] **Własne PIDy przez web UI**
  Zaimplementowane: endpointy `/api/add-custom-pid`, `/api/update-custom-pid`, `/api/delete-custom-pid` + formularz w stronie www (`web_server.c`).

- [ ] **Ekran statystyk połączenia**
  Dane debug (`debug_info_t`) są zbierane (czasy odpowiedzi, liczba sukcesów/błędów), ale brak ekranu UI do ich wyświetlenia. Przydatny do diagnostyki jakości połączenia BLE.

- [ ] **Automatyczna rotacja logów**
  Mechanizm (`rotate_log_if_needed`): po przekroczeniu 256 KB plik jest przepisywany bez najstarszych 25% wierszy. Do przetestowania na sprzęcie (czas przepisywania, zachowanie przy braku miejsca na `obd2_log.tmp`).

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

- [ ] **Wyjaśnić/usunąć komentarze o callback stub** (`ble.c:1782`)
  Komentarze „MODIFIED on_ble_sync" są mylące – albo usunąć komentarze albo dodać wyjaśnienie co zostało zmienione i dlaczego.

- [ ] **Testy integracyjne z emulatorem**
  Uruchomić firmware Demo Mode i przeiterowac przez wszystkie 165 PIDów z emulatorze, zweryfikować które parsują poprawnie, które zwracają `NO DATA`.

- [ ] **OTA (Over-The-Air update)**
  Partycja factory zajmuje 8 MB. Można dodać drugą partycję OTA i mechanizm aktualizacji przez web UI (upload .bin).
