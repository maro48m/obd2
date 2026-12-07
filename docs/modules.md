# Moduły źródłowe

Wszystkie pliki znajdują się w `main/`. Liczby linii są przybliżone (stan 2026-12).

| Plik | Linie | Warstwa | Odpowiedzialność |
|------|-------|---------|------------------|
| `main.c` / `main.h` | ~1950 | aplikacja | `app_main`, taski, wyświetlacz i dotyk, WiFi AP, tryb demo, kolejka UI |
| `ble.c` / `ble.h` | ~2700 | transport | NimBLE central: skanowanie, łączenie, GATT discovery, subskrypcje |
| `elm327.c` / `elm327.h` | ~1800 | protokół | Maszyna stanów ELM327, smart detection, inicjalizacja, bufory odpowiedzi |
| `obd2.c` / `obd2.h` | ~1970 | protokół | Tabela 165 PID (tryb 01), nagłówki CAN, parser odpowiedzi, przeliczanie wartości |
| `config.c` / `config.h` | ~1590 | dane | Konfiguracja JSON w SPIFFS, lista wyświetlania, własne PID-y |
| `web_server.c` / `web_server.h` | ~3460 | prezentacja | HTTP API + osadzona strona konfiguracyjna |
| `logger.c` / `logger.h` | ~520 | dane | Logowanie odczytów do CSV w SPIFFS |
| `lvgl_ui.c` / `lvgl_ui.h` | ~960 | prezentacja | Ekrany LVGL i ich aktualizacja |
| `types.h` | ~330 | wspólne | Typy domenowe, stałe, limity, poziomy logów |
| `ui_types.h` | ~130 | wspólne | Typy UI: ekrany, komendy kolejki, stan dotyku |
| `lv_font_*.c` | – | zasoby | Montserrat z polskimi znakami 12–48 px, cyfry 80/96 px |
| `lv_conf.h` | – | konfiguracja | Ustawienia LVGL |

Zależności między modułami:

```mermaid
flowchart LR
    main --> ble
    main --> elm327
    main --> obd2
    main --> config
    main --> logger
    main --> lvgl_ui
    main --> web_server
    ble --> elm327
    ble --> config
    ble -. update_connection_status .-> main
    elm327 --> ble
    elm327 --> obd2
    elm327 --> logger
    elm327 -. update_connection_status .-> main
    obd2 --> elm327
    config --> obd2
    config --> elm327
    web_server --> config
    web_server --> obd2
    web_server --> elm327
    web_server --> logger
```

`ble.c` ↔ `elm327.c` oraz `obd2.c` ↔ `elm327.c` są zależnościami dwukierunkowymi (wywołania zwrotne
przez funkcje, nie przez wskaźniki). `update_connection_status()` z `main.c` jest wołane z warstw niższych,
aby zmienić ekran statusu.

---

## `types.h` – typy wspólne

| Typ | Opis |
|-----|------|
| `connection_status_t` | Status dla UI: `SCANNING`, `CONNECTING`, `TESTING`, `CONNECTED`, `ERROR`, `RECONNECTING` |
| `ble_state_t` | Stan warstwy BLE |
| `elm327_state_t` | Stan adaptera ELM327 |
| `char_info_t` | Charakterystyka GATT: uchwyt, właściwości (`can_write/notify/read`), UUID |
| `discovered_device_t` | Kandydat BLE: adres, nazwa, RSSI, wszystkie charakterystyki, działające uchwyty, format terminatora |
| `universal_buffer_t` | Bufor składania odpowiedzi (1024 B) dla jednego uchwytu |
| `elm327_config_t` | Śledzony stan adaptera (echo, LF, spacje, nagłówki, protokół) |
| `pid_info_t` | Deskryptor PID (patrz [obd2-communication.md](obd2-communication.md#32-tabela-pid-pid_table)) |
| `pid_display_config_t` | Pozycja listy wyświetlania: indeks PID, typ widoku, interwał |
| `custom_pid_entry_t` | Własny PID z własnymi buforami napisów |
| `device_config_t` | Zapamiętany adapter: nazwa, MAC, UUID serwisu/charakterystyk, metoda odpowiedzi |
| `config_manager_t` | Cała konfiguracja w RAM |
| `demo_mode_t` | Stan trybu demo |
| `obd2_response_cb_t` | `void (*)(size_t pid_index, const char *pid_name, const char *value)` |

Stałe zależne od celu (`CONFIG_IDF_TARGET_ESP32S3` vs C3): `MAX_CHARACTERISTICS`, `MAX_SERVICES`,
`MAX_RESPONSE_SIZE` (512 / 128), `BLE_SCAN_TIMEOUT_SEC`. Wspólne: `RESPONSE_TIMEOUT_MS = 1000`,
`SMART_DETECTION_TIMEOUT_MS = 3000`, `CONNECTION_TIMEOUT_MS = 5000`, `SCAN_DURATION_MS = 5000`.

---

## `main.c` – rdzeń aplikacji

**Wyświetlacz i dotyk**

- `init_display()` – magistrala SPI/QSPI, panel ST77916 (lub GC9A01), dotyk CST816S przez I2C,
  rejestracja `lv_display_t` z buforami rysowania i `lvgl_flush_cb`.
- `lcd_notify_flush_ready()` – sygnalizacja LVGL zakończenia transferu DMA.
- `touch_lcd_cb()` – callback wejścia LVGL; rozpoznaje swipe pionowy, długie przytrzymanie 3 s / 5 s,
  wybudza podświetlenie.
- `screen_off_timer()` – co 1 s zmniejsza licznik; po 60 s bez dotyku gasi podświetlenie.

**Taski**

- `obd2_task()` – pętla odpytywania (opis w [obd2-communication.md](obd2-communication.md#4-pętla-odpytywania-obd2_task-mainc)).
- `display_task()` – odbiera `ui_command_t` z kolejki i wywołuje funkcje `lvgl_ui.c` pod `ui_mutex`;
  co ~20 ms `lv_timer_handler()`. W trybie WiFi przepuszcza tylko komendy ekranów WiFi.

**Komunikacja z UI**

| Funkcja | Komenda |
|---------|---------|
| `send_ui_connection_update()` | `UI_CMD_UPDATE_CONNECTION_STATUS` |
| `send_ui_pid_update()` | `UI_CMD_UPDATE_PID_VALUE` (z jednostką, zakresem i skalą z `pid_info_t`) |
| `update_connection_status()` | Zmiana statusu; przy `CONNECTED` dodatkowo `UI_CMD_SHOW_PID_SCREEN` z typem widoku aktywnego PID; przy `ERROR` – `UI_CMD_SHOW_NO_DEVICE_SCREEN` |

**Callback OBD2**: `obd2_response_cb()` (kontekst NimBLE) – przekierowanie do trybu demo albo: logger dla
każdej wartości, UI / status / `debug_info` tylko dla aktywnego PID-u (`s_active_pid_table_index`, ustawiany
w `obd2_task` i przy swipe) lub błędów (`SIZE_MAX`). Bufory parsera czyści sam `obd2.c`;
`cleanup_memory()` przy niskiej stercie wołane w `obd2_task` przed wysłaniem żądania.

**Tryb demo**: `demo_mode_start/stop/tick/on_response` – sekwencyjny przegląd wszystkich PID-ów.

**WiFi**: `app_wifi_init`, `start_wifi_ap_with_random_credentials`, `stop_wifi_ap`, `wifi_ap_event_handler`,
`pause/resume_ble_operations_for_wifi`, `show_wlan_qr_screen`, `show_web_qr_screen_with_server`.

**Pamięć**: `monitor_system_health`, `cleanup_memory`, `memory_track_*` – diagnostyka sterty
(`MIN_HEAP_THRESHOLD` = 500 KB na S3 z PSRAM, 10 KB na C3).

---

## `ble.c` – warstwa BLE

| Grupa | Funkcje |
|-------|---------|
| Cykl życia | `ble_init`, `on_ble_sync`, `on_ble_reset`, `nimble_host_task` |
| Skanowanie | `start_ble_scanning`, `restart_scan_sequence`, `is_potential_elm327_device`, `extract_device_name`, `has_elm327_service_uuid` |
| Testowanie kandydatów | `test_next_device`, `start_gatt_discovery`, `process_next_service_discovery`, `gatt_disc_svc_cb`, `gatt_disc_chr_cb`, `service_discovery_timeout_callback` |
| Wybór | `ble_mark_current_device_as_elm327`, `ble_set_elm327_validated`, `select_best_elm327_device`, `ble_cleanup_discovery_phase_after_selection` |
| Zapisane urządzenie | `ble_connect_to_saved_device`, `start_direct_connection`, `on_direct_connection_complete`, `start_targeted_gatt_discovery`, `process_targeted_characteristic_discovery`, `handle_direct_connection_failure` |
| Ponowienia (timer) | `schedule_ble_retry`, `schedule_ble_retry_for`, `cancel_ble_retry`, `ble_retry_timer_callback` (static); akcje: ponowne połączenie, skan, następny kandydat, następny serwis, połączenie z wybranym adapterem |
| Notyfikacje | `ble_enable_notifications`, `ble_enable_notifications_cb` (z callbackiem zakończenia zapisu CCCD) |
| GATT | `ble_write_characteristic`, `ble_read_characteristic`, `ble_enable_notifications`, `ble_disable_notifications`, `ble_cleanup_all_characteristic_subscriptions`, `ble_stop_read_operations` |
| Zdarzenia | `gap_event_handler` |
| Narzędzia | `addr_to_string`, `ble_is_connected`, `ble_is_using_saved_device` |

Stan wewnętrzny: `discovered_devices[10]`, `current_test_device`, `using_saved_device`,
`saved_device_config`, kolejka serwisów `service_queue[]`.

---

## `elm327.c` – adapter ELM327

| Grupa | Funkcje |
|-------|---------|
| Inicjalizacja modułu | `elm327_init` (timery, kolejki) |
| Detekcja | `elm327_test_device`, `start_smart_detection`, `enable_all_notifications` → `enable_next_notification` / `notify_enable_done_cb` (łańcuch zapisów CCCD) → `begin_write_characteristic_tests`, `try_next_write_characteristic(_crlf)`, `validate_elm327_response`, `handle_smart_detection_response` |
| Inicjalizacja adaptera | `elm327_connect_final`, `start_elm327_initialization`, `send_next_init_command`, `handle_initialization_response` |
| Praca | `elm327_send_command`, `elm327_send_obd_command`, `handle_operational_response` |
| Odbiór | `elm327_handle_notification`, `elm327_read_callback`, `process_universal_buffer`, `process_complete_response`, `clean_elm327_response` |
| Bufory | `get_universal_buffer`, `init/cleanup_universal_buffers`, `update_universal_buffer_active_status`, `elm327_cleanup_device_buffers_for_handle` |
| Stan | `elm327_is_connected`, `elm327_is_ready`, `elm327_get_state`, `elm327_is_validated`, `elm327_disconnect` |
| Urządzenie | `elm327_set_active_device`, `elm327_get_active_device`, `elm327_set/get_temp_device`, `create_config_from_device` |

`active_device` wskazuje na strukturę należącą do `ble.c` (`discovered_devices[]`) – `elm327.c` jej
nie zwalnia; `elm327_disconnect()` tylko zeruje wskaźnik.

---

## `obd2.c` – protokół OBD2

| Grupa | Funkcje |
|-------|---------|
| Inicjalizacja | `obd2_init(callback)` |
| Tabela PID | `obd2_get_pid_count`, `obd2_get_builtin_pid_count`, `obd2_migrate_pid_index`, `obd2_get_pid_info`, `obd2_set_custom_pids`, `obd2_find_pid_by_request`, `obd2_is_pid_supported`, `obd2_is_pid_custom`, `obd2_get_supported_pid_count` |
| Wysyłanie (planista) | `obd2_request_pid` (ATSH → OK → [ATCRA → OK] → PID, slot „następne żądanie”) |
| Zakończenie komendy (woła `elm327.c`) | `obd2_on_command_complete`, `obd2_on_command_timeout`, `obd2_on_link_reset` |
| Nagłówki CAN | `obd2_get_current_header`, `obd2_rx_filter_for_header` (walidacja nagłówka 11-bit + filtr `ATCRA`), `obd2_get_current_rx_filter`, `obd2_init_header_state` |
| Parsowanie | `obd2_parse_response`, `parse_based_on_state` i `assemble_response` (static – podział na linie, składanie ramek ISO-TP), `transform_pid_value` (1–4 bajty, maska bitowa, znak; callback dla każdego pasującego wpisu), `parse_*` |
| Śledzenie ELM327 | `obd2_track_elm327_command` |
| Obsługiwane PID-y | `obd2_process_support_response` (bitmapy z inicjalizacji, bez callbacku), `mark_supported_pids` (static) |
| Bufory | `clear_obd2_static_buffers` |

Bufory robocze parsera (`g_working_buffer`, `g_pid_code`, `g_data_part`) są statyczne, by nie obciążać
stosu hosta NimBLE – parser **nie jest reentrantny**.

### Jak dodać nowy wbudowany PID

Tabela wbudowana zawiera tylko PID-y trybu 01. PID-y producenta (tryby 21/22) dodaje się jako własne,
ewentualnie z szablonem na stronie www (`PID_TEMPLATES` w `web_server.c`, tylko z udokumentowanych źródeł).

1. Dopisz wiersz **na końcu** `pid_table[]` (`obd2.c`) – kolejność pól jak w komentarzu nad tabelą.
   `display_list` w konfiguracji przechowuje indeksy. Migracja (`obd2_migrate_pid_index()`) zakłada, że wpisy
   wbudowane dodaje się i usuwa tylko na końcu tabeli. Wstawienie w środek przesunie zapisane indeksy na inne PID-y.
2. Jeśli wartość nie da się wyrazić wzorem `(raw + pre) × scale + post`, napisz `parse_xxx()` i podaj ją jako `parse_fn`.
3. Ustaw `min/max_value` oraz `label_scale_factor` / `needle_scale_factor` dla zegara (`needle_scale × max` musi być liczbą całkowitą o rozsądnym zakresie).
4. Zaktualizuj oczekiwaną liczbę wpisów w `test_builtin_table_is_mode01_only()` (`test/host/test_obd2.c`).
5. Dodaj obsługę PID-u w emulatorze, aby przetestować go w trybie demo.

---

## `lvgl_ui.c` – ekrany

| Funkcja | Opis |
|---------|------|
| `init_screen()` | Utworzenie wszystkich ekranów (obiekty LVGL tworzone raz, potem przełączane) |
| `transition_to_screen(type)` | Załadowanie ekranu i ustawienie `current_screen_type` |
| `show_connection_info_screen`, `show_no_device_screen` | Ekrany statusu |
| `show_pid_display_screen(type)` | Przełączenie na gauge / numeric / bar |
| `lvgl_ui_update_pid(...)` | Rozdziela aktualizację do `update_pid_gauge/numeric/bar` wg `current_pid_display_type` |
| `update_pid_gauge` | Skala `lv_scale` z dynamiczną liczbą podziałek (`calculate_gauge_tick_count`, 3–15), etykiety skalowane `label_scale`, wskazówka (łuk) skalowana `needle_scale` |
| `update_pid_bar` | Pasek 0–500 (płynność), etykiety min/max |
| `update_pid_numeric` | Duża liczba fontem 96 px + jednostka |
| `show_wifi_qr_screen`, `show_web_qr_screen` | Kody QR z przyciskiem wyjścia |
| `show_demo_screen`, `update_demo_screen` | Ekran trybu demo z postępem `n / total` |

Funkcje `lvgl_ui.c` wolno wywoływać tylko z `display_task` (lub pod `ui_mutex`). Wyjątek w kodzie:
`touch_lcd_cb()` i `cycle_to_next_pid()` wywołują je z kontekstu `lv_timer_handler()`, który i tak
działa w `display_task` pod mutexem.

> Odstępstwo od tej zasady: tryb demo wywołuje `update_demo_screen()` / `show_pid_display_screen()`
> bezpośrednio z `obd2_task` (`demo_mode_tick`) i z kontekstu NimBLE (`demo_mode_on_response`), bez
> `ui_mutex` i bez kolejki – potencjalny wyścig z `lv_timer_handler()`.

---

## `config.c`, `web_server.c`, `logger.c`

Opisane szczegółowo w [configuration-and-web.md](configuration-and-web.md).
