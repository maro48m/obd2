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
        "data_bytes": 1, "start_byte": 0, "is_signed": false, "bit_mask": 0,
        "pre_offset": 0, "scale": 1, "post_offset": -40,
        "decimal_places": 0, "min_value": -40, "max_value": 215,
        "label_scale_factor": 1, "needle_scale_factor": 1, "is_supported": true
      }
    ],
    "active_pid_index": 0,
    "builtin_pid_count": 165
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
| `builtin_pid_count` | Liczba wpisów wbudowanych, do której odnoszą się `pid_index` (brak = 176, tabela sprzed 2026-12-07) |
| `custom_pids[].data_bytes` | Szerokość pola 1–4 bajty (big-endian) |
| `custom_pids[].start_byte` | Przesunięcie pola w danych odpowiedzi (0 = pierwszy bajt po kodzie odpowiedzi) |
| `custom_pids[].is_signed` | Pole w kodzie U2 (szerokość = bity maski albo `data_bytes × 8`) |
| `custom_pids[].bit_mask` | Maska bitowa jako liczba (0 = całe pole); `raw = (raw & mask) >> zera_na_końcu_maski` |

`start_byte`, `is_signed`, `bit_mask` są opcjonalne – plik ze starszego firmware wczytuje się jako
`0` / `false` / `0`. `bit_mask` jest czytany przez `valuedouble` z kontrolą zakresu 0..0xFFFFFFFF
(cJSON nasyca `valueint` do `INT_MAX`, co zepsułoby np. `0x80000000`).

Limity: `MAX_PID_LIST_SIZE = 5` pozycji wyświetlania, `MAX_CUSTOM_PIDS = 20` własnych PID-ów.

**Migracja indeksów** (`migrate_display_list()`, `obd2_migrate_pid_index()`): `pid_index` to surowy
indeks tabeli, a indeksy własnych PID-ów zaczynają się za wbudowanymi. Gdy zapisany `builtin_pid_count`
różni się od bieżącego (np. 176 → 165 po usunięciu niezweryfikowanych PID-ów Kia), przy wczytaniu:

- indeks wbudowanego PID-u poniżej obu liczb – bez zmian (wpisy wbudowane dodaje się i usuwa tylko na
  końcu tabeli),
- indeks usuniętego wbudowanego PID-u – pozycja listy wyświetlania jest usuwana (`LOG_W`),
- indeks własnego PID-u – przesunięty o różnicę liczby wbudowanych,
- `active_pid_index` zostaje na tym samym PID-ie, jeśli ten jest nadal na liście,
- po udanym wczytaniu `config_load()` zapisuje plik z nowym `builtin_pid_count` (przy błędzie zapisu
  migracja powtórzy się przy następnym starcie).

### 1.3. Własne PID-y – wiązanie wskaźników

`pid_info_t` ma pola `const char*` (tabela wbudowana wskazuje literały). Własny PID
(`custom_pid_entry_t`) przechowuje napisy we własnych buforach, a `info.name`, `info.request_pid` itd.
wskazują do nich. Po każdej kopii/przesunięciu wpisu trzeba wywołać `custom_pid_bind()`, a następnie
`custom_pids_publish()` → `obd2_set_custom_pids()`, by `obd2.c` widział aktualne deskryptory.

**Tożsamość własnego PID-u = `id`** – indeks w połączonej tabeli PID (wbudowane, potem własne),
taki jak w `GET /api/all-pids`. Kilka własnych PID-ów może mieć ten sam kod żądania i odpowiedzi
(np. kilka wartości z bloku `2101` przy różnych `start_byte`); edycja, usuwanie i lista wyświetlania
odwołują się do `id`, nie do kodu.

Reguły przy dodawaniu i edycji (`config_add_custom_pid`, `config_update_custom_pid`):

- kody żądania i odpowiedzi oraz nagłówek są zamieniane na wielkie litery (kolizje sprawdzane na
  znormalizowanym kodzie),
- wymagane `pidCode` i `name`; kod żądania ani kod odpowiedzi (podany lub wyliczony) nie może
  należeć do PID-u **wbudowanego** (porównanie bez rozróżniania wielkości liter); kolizje między
  własnymi PID-ami są dozwolone,
- `header` – puste (adres funkcjonalny `7DF`) albo 11-bitowe ID: dokładnie 3 znaki hex, `000`–`7F7`
  (`obd2_rx_filter_for_header()`); inaczej błąd. Odpowiedź jest czytana z ID nagłówek + 8 – dla nagłówków
  spoza `7E0`–`7E7` firmware ustawia filtr odbioru `ATCRA` (`docs/obd2-communication.md` sekcja 3.3).
  Wpis z pliku z nieprawidłowym nagłówkiem (np. 29-bitowym ze starszego firmware'u) jest wczytywany z
  ostrzeżeniem w logu, ale planista nie wysyła dla niego żądań,
- edycja zastępuje **całą** definicję – pominięte pola wracają do wartości domyślnych (formularz
  edycji wypełnia wszystkie pola z `/api/all-pids`),
- wpis jest budowany i walidowany w kopii lokalnej – odrzucone żądanie nie zmienia zapisanego PID-u,
- walidacja układu pola (`custom_pid_validate_layout()`, wspólna dla API i odczytu pliku):
  - `data_bytes` 1–4 (`dataBytes` brak → 2, spoza zakresu → błąd),
  - `start_byte + data_bytes ≤ 127` (dane odpowiedzi to tekst hex w buforze 256 znaków),
  - maska ≠ 0 musi być ciągła (`v = m >> shift; (v & (v + 1)) == 0`) i mieścić się w
    `data_bytes × 8` bitach,
  - `is_signed` z maską wymaga szerokości maski ≥ 2 bity,
- błąd walidacji → `{"success": false, "message": "<powód>"}` (np. „Bit mask 0xA must be one contiguous
  run of bits”),
- przy wczytywaniu pliku nieprawidłowe wartości są zastępowane bezpiecznymi (`data_bytes` → 2,
  `start_byte` → 0, maska → 0, `is_signed` → false) z `LOG_W`; wpis z kodem odpowiedzi wbudowanego
  PID-u zostaje, tylko z `LOG_W`,
- `decimalPlaces` > 3 → 3; `scale` ≤ 0 → 1; `labelScaleFactor` ≤ 0 → 1,
- `is_supported = true`,
- brak `responsePid` → kod odpowiedzi jest wyliczany z żądania: bajt trybu + 0x40
  (`2180` → `6180`, `22E001` → `62E001`; `derive_response_pid()`). To samo przy edycji
  (`config_update_custom_pid`). Przy wczytywaniu konfiguracji wpisy z pustym `response_pid` albo równym
  kodowi żądania (zapisane przez starsze firmware) są naprawiane w ten sam sposób.

**Rewizja listy własnych PID-ów** (`config_get_custom_pids_rev()`): licznik w RAM zwiększany pod
`config_lock()` przy każdym add/update/delete. `id` własnego PID-u przesuwa się po usunięciu
wcześniejszego, więc strona odsyła rewizję, którą wczytała (`rev`); update, delete i zapis listy
wyświetlania z `rev` różnym od bieżącego są odrzucane (`ESP_ERR_INVALID_VERSION`, „PID list changed –
reload the page”). Brak `rev` (starsza strona) – bez sprawdzenia. Stare pola identyfikujące PID kodem
(`pidNumber`, `originalPidCode`, `pidId`) są odrzucane, gdy kod pasuje do kilku PID-ów („ambiguous –
reload the page”).

Błąd zapisu do flash po udanej zmianie w RAM: zmiana zostaje aktywna do restartu, odpowiedź ma
`success: false`, `message` „Saved in memory, but writing flash failed” i `reload: true` – strona
przeładowuje dane zamiast pozwolić na ponowienie (ponowne add utworzyłoby duplikat). Wybrane zamiast
`success: true` z ostrzeżeniem, bo trwałość zmiany nie jest zapewniona.

Usunięcie (`config_delete_custom_pid`): wszystkie pozycje listy wyświetlania wskazujące usunięty PID
są usuwane, a indeksy PID-ów za nim zmniejszane o 1 (tabela się przesuwa); `active_pid_index`
pozostaje na tym samym PID-ie, jeśli ten nadal jest na liście.

### 1.4. API modułu (wybór)

| Funkcja | Opis |
|---------|------|
| `config_init()`, `config_load()`, `config_save()` | Montaż SPIFFS, odczyt, zapis |
| `config_clear()` / `config_clear_device_only()` | Pełne czyszczenie / tylko urządzenie BLE (PID-y zostają) |
| `config_get_device()`, `config_set_device()`, `config_is_device_valid()` | Urządzenie BLE |
| `save_current_device_to_config()` | Zapis aktywnego, zwalidowanego ELM327 z `elm327.c` |
| `config_get_display_list_snapshot()` | Bezpieczna kopia listy PID dla tasków |
| `config_save_displayed_pids(cJSON*)` | Zapis listy z Web API |
| `config_add/update/delete_custom_pid(cJSON*, err, err_size)` | Zarządzanie własnymi PID-ami; `err` dostaje czytelny powód błędu |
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
| GET | `/` | – | Strona konfiguracyjna (`Cache-Control: no-store`) |
| GET | `/api/device-info` | – | `currentDevice {name, address, connected}`, `savedDevice {name, address, serviceUuid, …}` |
| GET | `/api/all-pids` | – | `pids[]` (`id`, `name`, `requestPid`, `responsePid`, `unit`, `header`, `dataBytes`, `scale`, `preOffset`, `postOffset`, `decimalPlaces`, `minValue`, `maxValue`, `labelScaleFactor`, `isSupported`, `isCustom`; tylko dla `isCustom`: `startByte`, `isSigned`, `bitMask` jako liczba), `totalSupported`, `listedPids`, `actualTotalPids`, `customRev` (rewizja listy własnych PID-ów) |
| GET | `/api/displayed-pids` | – | `displayedPids[]` (`id`, `pidNumber` = kod żądania, `displayType`), `count` |
| POST | `/api/config/save` | `{"rev":3,"displayedPids":[{"id":12,"displayType":"gauge"}, …]}` | Zapis listy (maks. 5; interwał ustawiany na 1000 ms). Bez `id` – zgodność wsteczna: `pidNumber` (kod żądania, pierwsze dopasowanie) |
| POST | `/api/save-current-device` | – | `save_current_device_to_config()` – trwały zapis połączonego ELM327 |
| POST | `/api/clear-current-device` | – | Zapomnienie urządzenia BLE (PID-y zostają) |
| POST | `/api/clear-all-config` | – | Pełne czyszczenie konfiguracji |
| POST | `/api/add-custom-pid` | `{"pidCode","name","unit","responsePid","header","dataBytes","startByte","isSigned","bitMask","preOffset","scale","postOffset","minValue","maxValue","labelScaleFactor","decimalPlaces"}` | Dodanie własnego PID |
| POST | `/api/update-custom-pid` | jw. + `id`, `rev` (pełna definicja) | Edycja własnego PID; bez `id` – zgodność wsteczna: `originalPidCode` (pierwsze dopasowanie) |
| POST | `/api/delete-custom-pid` | `{"id":180,"rev":3}` | Usunięcie własnego PID; bez `id` – zgodność wsteczna: `pidId` (kod żądania) |
| GET | `/api/logs` | – | Pobranie `obd2_log.csv` (strumieniowo, kawałkami) |
| GET | `/api/logs/status` | – | `enabled`, `file_size`, `entry_count`, `buffer_used`, `max_file_size` |
| POST | `/api/logs/enable` | `{"enabled":true}` | Włączenie/wyłączenie logowania |
| POST | `/api/logs/clear` | – | Wyczyszczenie pliku logu |

Odpowiedzi `POST` mają postać `{"success": bool, "message": "…"}`; przy błędzie walidacji własnego
PID-u `message` zawiera powód. Odpowiedzi błędów add/update/delete i `config/save` mają też
`reload` – `true`, gdy strona musi przeładować dane (nieaktualna rewizja albo zmiana tylko w RAM).

Pola układu własnego PID-u w API: `dataBytes` 1–4, `startByte` liczba całkowita 0–126, `isSigned`
bool, `bitMask` liczba (0..4294967295) albo string hex (`"0x08"`, `"08"`, `""` = brak maski,
maks. 8 cyfr). Strona trzyma maskę jako `Number` i pokazuje ją jako tekst hex (bez operatorów
bitowych JS, które obcinają do int32). Wzór w UI: `((signed(NB@S & 0xM) + pre) × scale + post) × label`.

**Szablony własnych PID-ów** (`PID_TEMPLATES` w JS strony): lista „Template” w formularzu dodawania
wypełnia pola formularza, ale niczego nie zapisuje. Użytkownik sprawdza wartości i zatwierdza je
przyciskiem Create. Pod listą widać źródło wybranego szablonu. Szablony pochodzą tylko z udokumentowanych
źródeł; obecnie jest to Hyundai Kona EV / Kia Niro EV 64 kWh, BMS `7E4`, plik
`003_Kona&Niro_EV_BMS.csv` z repozytorium JejuSoul/OBD-PIDs-for-HKMC-EVs:

| Szablon | Żądanie | `startByte` | Bajty | Znak / maska | Skala | Jednostka |
|---------|---------|-------------|-------|--------------|-------|-----------|
| SOC BMS | `220101` | 4 | 1 | – | 0,5 | % |
| Batt Current | `220101` | 10 | 2 | signed | 0,1 | A |
| Batt Voltage | `220101` | 12 | 2 | – | 0,1 | V |
| Batt Max / Min Temp | `220101` | 14 / 15 | 1 | signed | 1 | °C |
| Batt Inlet Temp | `220101` | 22 | 1 | signed | 1 | °C |
| Max / Min Cell Voltage | `220101` | 23 / 25 | 1 | – | 0,02 | V |
| Aux Battery 12V | `220101` | 29 | 1 | – | 0,1 | V |
| HV Charging | `220101` | 9 | 1 | maska `0x80` | 1 | 0/1 |
| SOC Display | `220105` | 31 | 1 | – | 0,5 | % |
| SOH | `220105` | 25 | 2 | – | 0,1 | % |

Litery Torque (`A`, `B`, … `Z`, `AA`…) to kolejne bajty po kodzie odpowiedzi, więc `start_byte` =
pozycja litery licząc od `A` = 0. Zawartość bloków może się różnić między wersjami oprogramowania BMS
(np. część pól z `220101` przeniesiona do `220105`).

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
