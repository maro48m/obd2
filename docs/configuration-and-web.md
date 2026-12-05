# Konfiguracja, WiFi AP, Web API i logger

## 1. Konfiguracja trwała (`config.c`)

### 1.1. Przechowywanie

- Partycja `spiffs` (4 MB), montowana w `/spiffs` przez `config_init()` (`ensure_spiffs_mounted`).
- Plik: `/spiffs/device_config.json` – jedno źródło prawdy dla urządzenia BLE i listy PID.
- W RAM: `g_config_manager` (`config_manager_t`), chroniony mutexem (`config_lock/unlock`).
- Zmiany w pamięci są zapisywane do pliku jawnie (`config_save()`); funkcje typu
  `config_save_displayed_pids()` / `config_add_custom_pid()` robią to same.

### 1.2. Format pliku

```json
{
  "valid": true,
  "device_name": "OBDII",
  "device_address": "AA:BB:CC:DD:EE:FF",
  "service_uuid": "0000fff0-0000-1000-8000-00805f9b34fb",
  "write_char_uuid": "0000fff2-0000-1000-8000-00805f9b34fb",
  "response_char_uuid": "0000fff1-0000-1000-8000-00805f9b34fb",
  "response_method": "notify",
  "last_updated": 123456,
  "pid_config": {
    "display_list": [
      { "pid_index": 12, "display_type": "gauge",   "update_interval": 1000 },
      { "pid_index": 5,  "display_type": "numeric", "update_interval": 1000 }
    ],
    "custom_pids": [
      {
        "name": "Oil Temp", "request_pid": "2180", "response_pid": "6180",
        "unit": "°C", "header": "7E0",
        "data_bytes": 1, "pre_offset": 0, "scale": 1, "post_offset": -40,
        "decimal_places": 0, "min_value": -40, "max_value": 215,
        "label_scale_factor": 1, "needle_scale_factor": 1, "is_supported": true
      }
    ],
    "active_pid_index": 0
  }
}
```

| Pole | Opis |
|------|------|
| `valid` | Czy zapisane urządzenie nadaje się do połączenia bezpośredniego |
| `device_address` | MAC w formacie `XX:XX:XX:XX:XX:XX` (walidowany `is_valid_mac_address`) |
| `*_uuid` | UUID 16- lub 128-bitowe (walidowane `is_valid_uuid`) |
| `response_method` | `notify` albo `read` |
| `display_list[].pid_index` | Indeks w połączonej tabeli PID (wbudowane, potem własne) |
| `display_list[].display_type` | `gauge`, `numeric`, `bar` |
| `display_list[].update_interval` | Odstęp między żądaniami w ms (0 → 3000 ms w `obd2_task`) |
| `active_pid_index` | Pozycja na `display_list` aktualnie wyświetlana (zmieniana swipe'em) |

Limity: `MAX_PID_LIST_SIZE = 5` pozycji wyświetlania, `MAX_CUSTOM_PIDS = 20` własnych PID-ów.

### 1.3. Własne PID-y – wiązanie wskaźników

`pid_info_t` ma pola `const char*` (tabela wbudowana wskazuje literały). Własny PID
(`custom_pid_entry_t`) przechowuje napisy we własnych buforach, a `info.name`, `info.request_pid` itd.
wskazują do nich. Po każdej kopii/przesunięciu wpisu trzeba wywołać `custom_pid_bind()`, a następnie
`custom_pids_publish()` → `obd2_set_custom_pids()`, by `obd2.c` widział aktualne deskryptory.

Reguły przy dodawaniu (`config_add_custom_pid`):

- wymagane `pidCode` i `name`; kod nie może dublować PID-u własnego ani wbudowanego,
- `dataBytes` spoza 1–4 → 2; `decimalPlaces` > 3 → 3; `scale` ≤ 0 → 1; `labelScaleFactor` ≤ 0 → 1,
- `is_supported = true`,
- brak `responsePid` → kod odpowiedzi jest wyliczany z żądania: bajt trybu + 0x40
  (`2180` → `6180`, `22E001` → `62E001`; `derive_response_pid()`). To samo przy edycji
  (`config_update_custom_pid`). Przy wczytywaniu konfiguracji wpisy z pustym `response_pid` albo równym
  kodowi żądania (zapisane przez starsze firmware) są naprawiane w ten sam sposób.

### 1.4. API modułu (wybór)

| Funkcja | Opis |
|---------|------|
| `config_init()`, `config_load()`, `config_save()` | Montaż SPIFFS, odczyt, zapis |
| `config_clear()` / `config_clear_device_only()` | Pełne czyszczenie / tylko urządzenie BLE (PID-y zostają) |
| `config_get_device()`, `config_set_device()`, `config_is_device_valid()` | Urządzenie BLE |
| `save_current_device_to_config()` | Zapis aktywnego, zwalidowanego ELM327 z `elm327.c` |
| `config_get_display_list_snapshot()` | Bezpieczna kopia listy PID dla tasków |
| `config_save_displayed_pids(cJSON*)` | Zapis listy z Web API |
| `config_add/update/delete_custom_pid()` | Zarządzanie własnymi PID-ami |
| `config_get/set_active_pid_index()`, `config_cycle_active_pid(forward)` | Aktywny PID |

---

## 2. WiFi Access Point (`main.c`)

Włączany przytrzymaniem ekranu przez 3 s (`handle_long_press_config_operation`):

1. `pause_ble_operations_for_wifi()` – `wifi_mode_active = true`, anulowanie skanowania BLE.
   Połączenie z ELM327 **jest utrzymywane**, ale `obd2_task` wstrzymuje żądania, a `display_task`
   ignoruje komendy UI inne niż ekrany WiFi.
2. `start_wifi_ap_with_random_credentials()`:
   - SSID `OBD2_` + 8 losowych znaków alfanumerycznych, hasło 12 znaków,
   - `WIFI_MODE_AP`, WPA2-PSK, kanał 1, maks. 4 klientów, IP `192.168.4.1`.
3. Ekran `SCREEN_WIFI_QR` – kod QR w formacie WiFi (`WIFI:T:WPA;S:…;P:…;H:false;`), SSID, hasło, przycisk anulowania.
4. Po podłączeniu klienta (`wifi_ap_event_handler`) startuje serwer HTTP i pojawia się
   `SCREEN_WEB_QR` z adresem `http://192.168.4.1`.
5. Ponowne przytrzymanie 3 s lub przycisk na ekranie → `stop_wifi_ap()` → zatrzymanie serwera i WiFi,
   `resume_ble_operations_after_wifi()` (wznowienie skanowania, jeśli połączenie BLE zostało utracone).

---

## 3. Web API (`web_server.c`)

Serwer `esp_http_server`, maks. 20 handlerów. Strona konfiguracyjna (HTML/CSS/JS osadzone w kodzie)
jest serwowana pod `/` i korzysta z poniższych endpointów ścieżkami względnymi.

### 3.1. Bezpieczeństwo

- **Ochrona CSRF**: każdy `POST` przechodzi przez `verify_request_origin()` – nagłówek `Host` musi być
  `192.168.4.1` (opcjonalnie z portem). Żądanie z obcej strony ma inny `Host` i dostaje `403`.
- Ciała żądań czytane są w pętli do `Content-Length` (`recv_request_body`) z limitem rozmiaru;
  `recv_json_object_body` wymaga obiektu JSON.

### 3.2. Endpointy

| Metoda | Ścieżka | Ciało żądania | Odpowiedź / działanie |
|--------|---------|---------------|-----------------------|
| GET | `/` | – | Strona konfiguracyjna |
| GET | `/api/device-info` | – | `currentDevice {name, address, connected}`, `savedDevice {name, address, serviceUuid, …}` |
| GET | `/api/all-pids` | – | `pids[]` (`id`, `name`, `requestPid`, `responsePid`, `unit`, `header`, `dataBytes`, `scale`, `preOffset`, `postOffset`, `decimalPlaces`, `minValue`, `maxValue`, `labelScaleFactor`, `isSupported`, `isCustom`), `totalSupported`, `listedPids`, `actualTotalPids` |
| GET | `/api/displayed-pids` | – | Aktualna lista wyświetlania |
| POST | `/api/config/save` | `{"displayedPids":[{"pidNumber":12,"displayType":"gauge"}, …]}` | Zapis listy (maks. 5; interwał ustawiany na 1000 ms) |
| POST | `/api/save-current-device` | – | `save_current_device_to_config()` – trwały zapis połączonego ELM327 |
| POST | `/api/clear-current-device` | – | Zapomnienie urządzenia BLE (PID-y zostają) |
| POST | `/api/clear-all-config` | – | Pełne czyszczenie konfiguracji |
| POST | `/api/add-custom-pid` | `{"pidCode","name","unit","responsePid","header","dataBytes","preOffset","scale","postOffset","minValue","maxValue","labelScaleFactor","decimalPlaces"}` | Dodanie własnego PID |
| POST | `/api/update-custom-pid` | jw. + `originalPidCode` | Edycja własnego PID |
| POST | `/api/delete-custom-pid` | `{"pidId":"…"}` | Usunięcie własnego PID |
| GET | `/api/logs` | – | Pobranie `obd2_log.csv` (strumieniowo, kawałkami) |
| GET | `/api/logs/status` | – | `enabled`, `file_size`, `entry_count`, `buffer_used`, `max_file_size` |
| POST | `/api/logs/enable` | `{"enabled":true}` | Włączenie/wyłączenie logowania |
| POST | `/api/logs/clear` | – | Wyczyszczenie pliku logu |

Odpowiedzi `POST` mają postać `{"success": bool, "message": "…"}`.

> Tabela endpointów w `CLAUDE.md` (np. `/api/pids/supported`, `/api/device/clear`) nie odpowiada
> aktualnym ścieżkom – właściwe są te powyżej (z `web_server_start()`).

---

## 4. Logger CSV (`logger.c`)

| Parametr | Wartość |
|----------|---------|
| Plik | `/spiffs/obd2_log.csv` |
| Nagłówek | `timestamp_ms,pid_name,parsed_value,raw_response` |
| Znacznik czasu | czas od uruchomienia (ms, `esp_timer`) – brak RTC |
| Bufor zapisu | 4 KB, opróżniany co 30 s (timer) lub przy zapełnieniu |
| Maks. rozmiar wpisu | 256 B (pola escapowane wg CSV) |
| Maks. rozmiar pliku | 256 KB |

Przepływ:

1. `elm327.c` w stanie `READY` zapamiętuje surową odpowiedź (`logger_set_pending_raw`) przed parsowaniem.
2. `obd2_response_cb()` w `main.c` wywołuje `logger_log_pid(name, value, logger_get_pending_raw())`.
3. Wpis trafia do bufora; jeśli się nie mieści – `logger_flush()` i ponowne sprawdzenie miejsca.

**Rotacja** (`rotate_log_if_needed`): po przekroczeniu 256 KB plik jest przepisywany do
`obd2_log.tmp` z pominięciem najstarszych **25%** wierszy, po czym zastępuje oryginał.
Licznik wpisów jest aktualizowany do liczby skopiowanych wierszy.

Stan logowania (`enabled`) jest ustawiany przez Web API i trzymany tylko w RAM – po restarcie logowanie jest wyłączone. Włączenie tworzy plik z nagłówkiem (jeśli nie istnieje) i startuje timer flush; wyłączenie opróżnia bufor.
