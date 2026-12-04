# Komunikacja z OBD2: BLE → ELM327 → OBD2

Dokument opisuje pełną ścieżkę danych: od wykrycia adaptera BLE, przez rozpoznanie i inicjalizację
ELM327, po wysłanie żądania PID, złożenie odpowiedzi, sparsowanie jej i wyświetlenie wartości.

```
┌──────────┐  GATT write   ┌──────────┐   CAN/K-Line   ┌─────────┐
│ ESP32-S3 │ ────────────► │  ELM327  │ ─────────────► │   ECU   │
│ (central)│ ◄──────────── │ (BLE)    │ ◄───────────── │         │
└──────────┘  notify/read  └──────────┘                └─────────┘
   "010C\r"        →           01 0C          →
   "410C1AF8\r>"   ←           41 0C 1A F8    ←
```

ELM327 to tłumacz: przyjmuje tekstowe komendy ASCII (`AT...` – konfiguracja adaptera, hex – żądania
OBD2), wysyła je na magistralę pojazdu i odsyła odpowiedź jako tekst hex zakończony znakiem zachęty `>`.

---

## 1. Warstwa BLE (`ble.c`)

### 1.1. Dwa tryby łączenia

```mermaid
flowchart TD
    SYNC["on_ble_sync()"] --> WIFI{"Tryb WiFi aktywny?"}
    WIFI -- tak --> STOP["nic nie rób"]
    WIFI -- nie --> SAVED{"config_is_device_valid()?"}
    SAVED -- tak --> DIRECT["Tryb A: połączenie bezpośrednie<br/>start_direct_connection()"]
    SAVED -- nie --> SCAN["Tryb B: skanowanie<br/>start_ble_scanning()"]
```

**Tryb A – zapisane urządzenie** (`using_saved_device = true`)

1. `ble_connect_to_saved_device()` kopiuje konfigurację, parsuje MAC (`XX:XX:...`, adres publiczny).
2. `ble_gap_connect()` z timeoutem `CONNECTION_TIMEOUT_MS` (5 s).
3. Po `BLE_GAP_EVENT_CONNECT` → `on_direct_connection_complete()` tworzy wpis w `discovered_devices[0]`
   i uruchamia **ukierunkowane odkrywanie GATT** (`start_targeted_gatt_discovery`) – szuka tylko
   serwisu i charakterystyk o UUID zapisanych w konfiguracji.
4. Po znalezieniu uchwytów urządzenie trafia do `elm327_connect_final()` (inicjalizacja, bez smart detection).
5. Rozłączenie → timer `reconnect` (2 s) → ponowna próba. Dla zapisanego urządzenia firmware **nigdy
   nie rezygnuje** z ponawiania.

**Tryb B – skanowanie i wybór** (`using_saved_device = false`)

1. `ble_gap_disc()` – aktywne skanowanie, okno = interwał = 30 ms, czas `SCAN_DURATION_MS` (5 s),
   filtr duplikatów.
2. `BLE_GAP_EVENT_DISC`: nazwa z danych rozgłoszeniowych (`extract_device_name`) jest sprawdzana przez
   `is_potential_elm327_device()` – akceptowane nazwy zawierające `OBD`, `ELM` lub `327`.
   Do listy trafia maks. 10 urządzeń (`MAX_DISCOVERED_DEVICES`).
   *Filtr RSSI jest tymczasowo wyłączony (`rssi_ok = true`).*
3. `BLE_GAP_EVENT_DISC_COMPLETE` → `test_next_device()` – łączy się **kolejno** z każdym kandydatem
   (NimBLE skonfigurowany na 1 połączenie).
4. Dla każdego: pełne odkrywanie GATT (`start_gatt_discovery` → `process_next_service_discovery`,
   timeout 10 s), zebranie **wszystkich** charakterystyk z właściwościami do `all_characteristics[]`,
   następnie `elm327_test_device()` → *smart detection* (rozdział 2).
5. Wynik testu: `ble_mark_current_device_as_elm327()` zapisuje działające uchwyty i rozłącza; porażka
   → `ble_set_elm327_validated(false)`. Rozłączenie przechodzi do następnego kandydata.
6. Po przetestowaniu wszystkich: `select_best_elm327_device()` wybiera ELM327 o najlepszym RSSI,
   buduje z niego `device_config_t` (`create_config_from_device`), czyści połączenia testowe
   i **przełącza się na Tryb A** z tą konfiguracją (świeże połączenie).
7. Brak ELM327 → `restart_scan_sequence()`; brak jakichkolwiek kandydatów → ponowne skanowanie po 5 s.

> Konfiguracja wybranego urządzenia jest trzymana w RAM (`saved_device_config`). Trwały zapis do
> SPIFFS następuje dopiero przez Web API `POST /api/save-current-device` (patrz
> [configuration-and-web.md](configuration-and-web.md)).

### 1.2. Stan BLE (`ble_state_t`)

```
IDLE → SCANNING → CONNECTING → DISCOVERING_SERVICES → TESTING_ELM327 → CONNECTED
          ▲                                                                │
          └──────────────── BLE_GAP_EVENT_DISCONNECT ──────────────────────┘
```

### 1.3. Zdarzenia GAP (`gap_event_handler`)

| Zdarzenie | Obsługa |
|-----------|---------|
| `DISC` | Filtr nazwy, dodanie/aktualizacja RSSI na liście kandydatów (pomijane w Trybie A) |
| `DISC_COMPLETE` | Start testowania kandydatów lub ponowne skanowanie |
| `CONNECT` | Tryb A: ukierunkowane GATT; Tryb B: pełne GATT. Błąd → następny kandydat / ponowienie |
| `DISCONNECT` | Czyszczenie subskrypcji, `elm327_disconnect()`, reset kolejki serwisów; Tryb A → reconnect za 2 s, Tryb B → następny kandydat |
| `NOTIFY_RX` | Przekazanie do `elm327_handle_notification()` |

### 1.4. Operacje GATT

- `ble_write_characteristic()` – zapis komendy jako *Write Without Response* (`ble_gattc_write_no_rsp_flat`)
- `ble_enable_notifications()` / `ble_disable_notifications()` – zapis CCCD
- `ble_read_characteristic()` – odczyt, wynik trafia do `elm327_read_callback()`
- `ble_subscribe_to_final_characteristic()` – po wyborze zostawia subskrypcję tylko na działającej charakterystyce
- `ble_cleanup_all_characteristic_subscriptions()` – wyłącza wszystkie notyfikacje włączone podczas detekcji

Typowy adapter ELM327 BLE (i emulator) udostępnia serwis `FFF0` z charakterystykami `FFF1`
(notify – odpowiedzi) i `FFF2` (write – komendy). Firmware nie zakłada tych UUID – wykrywa je sam.

---

## 2. Warstwa ELM327 (`elm327.c`)

### 2.1. Maszyna stanów (`elm327_state_t`)

```mermaid
stateDiagram-v2
    [*] --> DISCONNECTED
    DISCONNECTED --> SMART_DETECTING: elm327_test_device()\n(nowe urządzenie)
    SMART_DETECTING --> DISCONNECTED: znaleziono parę write/notify\n(rozłączenie, wybór najlepszego)
    SMART_DETECTING --> ERROR: wszystkie kombinacje zawiodły\nlub timeout 3 s
    DISCONNECTED --> INITIALIZING: elm327_connect_final()\n(zapisane / wybrane urządzenie)
    INITIALIZING --> READY: wysłano wszystkie komendy init
    READY --> DISCONNECTED: elm327_disconnect()
    ERROR --> DISCONNECTED: elm327_disconnect()
```

`elm327_is_connected()` zwraca `true` tylko w stanie `READY`, przy aktywnym urządzeniu z niezerowym
uchwytem zapisu i ważnym `conn_handle`. Od tego warunku zależy start odpytywania w `obd2_task`.

### 2.2. Smart detection – wykrywanie charakterystyk

Adaptery ELM327 BLE różnią się układem GATT, więc firmware testuje je empirycznie:

1. `enable_all_notifications()` – włącza notyfikacje na **każdej** charakterystyce z `NOTIFY`
   (100 ms odstępu).
2. Uruchamia `smart_detection_timer` (`SMART_DETECTION_TIMEOUT_MS` = 3 s – siatka bezpieczeństwa).
3. `try_next_write_characteristic()` – dla kolejnej charakterystyki z `WRITE`:
   - aktywuje bufory odbiorcze (notify tej charakterystyki i wszystkich charakterystyk `READ`),
   - wysyła `ATI\r`,
   - uruchamia `response_timer` (`RESPONSE_TIMEOUT_MS` = 1 s).
4. Timeout bez odpowiedzi → ta sama charakterystyka z `ATI\r\n` (`try_next_write_characteristic_crlf`)
   → kolejny timeout → następna charakterystyka z `\r`.
5. Odpowiedź zakończona `>` trafia do `handle_smart_detection_response()`, która sprawdza ją przez
   `validate_elm327_response()`: po usunięciu `\r`, `\n`, `>` i zamianie na wielkie litery musi
   zawierać `ELM327`, ewentualnie `ELM`, `327` lub krótkie `OK`.
6. Sukces → zapamiętanie trójki *write handle / notify lub read handle / format terminatora*
   (`last_command_format`: 0 = `\r`, 1 = `\r\n`) i `ble_mark_current_device_as_elm327()`.

### 2.3. Inicjalizacja adaptera

`start_elm327_initialization()` → `send_next_init_command()` wysyła kolejno, każdą po odebraniu
odpowiedzi (lub po timeout 1 s – błąd nie przerywa sekwencji):

| # | Komenda | Cel |
|---|---------|-----|
| 1 | `ATZ` | Reset adaptera |
| 2 | `ATE0` | Wyłączenie echa komend |
| 3 | `ATL0` | Wyłączenie dodatkowych znaków LF |
| 4 | `ATS0` | Wyłączenie spacji między bajtami hex |
| 5 | `ATH0` | Wyłączenie nagłówków CAN w odpowiedziach |
| 6 | `ATSP0` | Automatyczny wybór protokołu OBD |
| 7–10 | `0100`, `0120`, `0140`, `0160` | Zapytania o obsługiwane PID-y (zakresy 01–80) |

Po ostatniej komendzie stan przechodzi w `READY`, `device_validated = true`.
Między odpowiedzią a kolejną komendą jest opóźnienie 100 ms.

### 2.4. Wysyłanie komend (`elm327_send_command`)

```
elm327_send_command(cmd, len)
  ├─ wymaga stanu READY lub INITIALIZING, aktywnego conn_handle i working_write_handle
  ├─ dokleja terminator wg last_command_format (\r albo \r\n)
  ├─ obd2_track_elm327_command()  ← aktualizacja śledzonego stanu ATE/ATL/ATS/ATH/ATSP
  ├─ ble_write_characteristic(conn, working_write_handle, ...)
  └─ start response_timer (1 s)
```

### 2.5. Odbiór i składanie odpowiedzi – bufory uniwersalne

Odpowiedź ELM327 przychodzi zwykle w kilku notyfikacjach BLE (MTU ~20 B). Firmware utrzymuje do
8 buforów `universal_buffer_t` (po 1024 B), **osobno dla każdego uchwytu** charakterystyki:

```mermaid
sequenceDiagram
    participant NB as NimBLE host
    participant E as elm327.c
    participant O as obd2.c
    participant M as main.c
    NB->>E: NOTIFY_RX (fragment "410C")
    E->>E: process_universal_buffer(): dopisz do bufora uchwytu
    NB->>E: NOTIFY_RX (fragment "1AF8\r\r>")
    E->>E: wykryto '>' → odpowiedź kompletna
    alt bufor nieaktywny (inna charakterystyka)
        E->>E: odrzuć (source enforcement)
    else SMART_DETECTING
        E->>E: handle_smart_detection_response()
    else INITIALIZING
        E->>E: handle_initialization_response() → następna komenda init
    else READY
        E->>E: logger_set_pending_raw(surowa odpowiedź)
        E->>O: obd2_parse_response("410C1AF8")
        O->>M: obd2_response_cb(index, "Engine RPM", "1726")
        M->>M: send_ui_command(UI_CMD_UPDATE_PID_VALUE)
    end
```

Zasady:

- **Koniec odpowiedzi = znak `>`.** Dopóki go nie ma, fragmenty są doklejane.
- **Ochrona przed przepełnieniem**: jeśli fragment nie zmieści się w buforze, bufor jest zerowany;
  pojedynczy fragment jest przycinany do rozmiaru bufora. Kod działa niezależnie od poziomu logów.
- **Source enforcement**: przetwarzane są tylko odpowiedzi z bufora oznaczonego jako aktywny
  (`working_notify_handle` / `working_read_handle`). Poza smart detection notyfikacje z innych
  uchwytów są odrzucane już w `elm327_handle_notification()`.
- `clean_elm327_response()` usuwa z końca `>`, `\r`, `\n`, spacje i tabulatory.
- Callbacki odczytu/notyfikacji sprawdzają `active_device == NULL` (zdarzenie po rozłączeniu).

### 2.6. Timeouty

| Timer | Czas | Skutek |
|-------|------|--------|
| `response_timer` | `RESPONSE_TIMEOUT_MS` = 1000 ms | SMART_DETECTING: kolejny wariant / charakterystyka; INITIALIZING: przejście do następnej komendy; READY: brak akcji (następne żądanie wyśle `obd2_task`) |
| `smart_detection_timer` | `SMART_DETECTION_TIMEOUT_MS` = 3000 ms | Sprzątanie buforów i subskrypcji, stan `ERROR`, `ble_set_elm327_validated(false)` |

---

## 3. Warstwa OBD2 (`obd2.c`)

### 3.1. Struktura żądania i odpowiedzi OBD2

| Tryb (Service) | Żądanie | Odpowiedź | Opis |
|----------------|---------|-----------|------|
| 01 | `01 PP` | `41 PP data…` | Bieżące dane (standard SAE J1979) |
| 21 | `21 PP` | `61 PP data…` | Dane producenta (np. Kia/Hyundai, KWP2000) |
| 22 | `22 PPPP` | `62 PPPP data…` | ReadDataByIdentifier (UDS), 2-bajtowy identyfikator |

Odpowiedź = tryb + 0x40, powtórzony numer PID, potem bajty danych oznaczane w specyfikacji jako A, B, C, D.

### 3.2. Tabela PID (`pid_table[]`)

176 wpisów wbudowanych: **165 PID-ów trybu 01** (pełny zakres 0x00–0xC0, w tym bitmapy „PIDs supported”)
i **11 PID-ów producenta** (tryby 21/22, Kia/Hyundai, z nagłówkiem `7E0`/`7E1`).
Do nich dochodzi do 20 PID-ów użytkownika (`custom_pid_table`), adresowanych indeksami
`[builtin_pid_count, builtin_pid_count + custom_pid_count)`.

Struktura wpisu (`pid_info_t`, `types.h`):

| Pole | Znaczenie | Przykład (RPM) |
|------|-----------|----------------|
| `name` | Nazwa wyświetlana | `"Engine RPM"` |
| `request_pid` | Komenda wysyłana do ELM327 | `"010C"` |
| `response_pid` | Prefiks oczekiwanej odpowiedzi | `"410C"` |
| `unit` | Jednostka | `"rpm"` |
| `header` | Nagłówek CAN (`NULL` = broadcast `7DF`) | `NULL` |
| `data_bytes` | Liczba bajtów wartości: 1, 2 lub 4 | `2` |
| `start_byte` | Przesunięcie w bajtach danych | `0` |
| `pre_offset` | Dodawane przed skalowaniem | `0` |
| `scale` | Mnożnik | `0.25` |
| `post_offset` | Dodawane po skalowaniu | `0` |
| `decimal_places` | Miejsca po przecinku | `0` |
| `parse_fn` | Własny parser (zamiast wzoru) albo `NULL` | `NULL` |
| `is_supported` | Ustawiane po odpowiedzi na `0100/0120/…` | `false` |
| `min_value`, `max_value` | Zakres dla zegara / paska | `0`, `8000` |
| `label_scale_factor` | Skala etykiet podziałki (0.001 → „x1000”) | `0.001` |
| `needle_scale_factor` | Skala pozycji wskazówki (wynik musi być całkowity) | `0.1` |

### 3.3. Wysyłanie żądania (`obd2_send_pid_by_index`)

```
obd2_send_pid_by_index(i)
  ├─ pid_at(i)                       ← wbudowany albo własny PID
  ├─ needs_header_change()?          ← porównanie z current_active_header
  │     └─ send_header_change_command("ATSH7E0")
  │           ├─ elm327_send_command
  │           ├─ vTaskDelay(150 ms)  ← brak weryfikacji "OK"
  │           └─ current_active_header = nowy nagłówek
  └─ obd2_send_pid(request_pid)
        ├─ dla 0100/0120/0140/0160 zapamiętuje bazę zakresu (do dekodowania bitmapy)
        └─ elm327_send_command
```

**Nagłówki CAN.** Standardowe PID-y idą na adres funkcjonalny `7DF` (broadcast do wszystkich ECU).
PID-y producenta wymagają adresu fizycznego konkretnego sterownika (`7E0` – silnik, `7E1` – skrzynia).
Moduł śledzi bieżący nagłówek i wysyła `ATSH` tylko przy zmianie.

### 3.4. Parsowanie odpowiedzi (`obd2_parse_response`)

1. **Wykrycie błędów** – jeśli odpowiedź zawiera `NO DATA`, `ERROR`, `UNABLE TO CONNECT`, `BUS INIT`,
   `CAN ERROR` lub `?` → callback z indeksem `SIZE_MAX`, nazwą `"Error"` i treścią odpowiedzi.
2. **Pominięcie odpowiedzi informacyjnych** – `ELM327…`, krótkie `OK`, puste.
3. **Normalizacja wg śledzonego stanu adaptera** (`parse_based_on_state`). `obd2_track_elm327_command()`
   śledzi wysłane `ATZ/ATE/ATL/ATS/ATH/ATSP`, więc parser wie, czego się spodziewać:
   - zamiana `\r`, `\n`, `>` na spacje,
   - przy włączonym echu – usunięcie echa komendy,
   - usunięcie spacji i zamiana na wielkie litery,
   - usunięcie 5-znakowego nagłówka CAN (`7E8` + długość), jeśli występuje (`7E0–7EF`, `7DF`).
4. **Podział**: pierwsze 4 znaki muszą pasować do `41xx`, `42xx`, `61xx` lub `62xx` → `pid_code`;
   reszta → `data_part`. Inaczej callback `"Parse Error"`.
5. **Dopasowanie** `pid_code` do `response_pid` w tabeli (wbudowane + własne).
6. **Przeliczenie** – `parse_fn` albo uniwersalny wzór (`transform_pid_value`).
7. Callback `response_callback(index, name, value)`; nieznany kod → `"Unknown PID"`.

### 3.5. Uniwersalny wzór przeliczenia

```
raw    = bajty data_part od start_byte, długość data_bytes (big-endian)
wynik  = (raw + pre_offset) × scale + post_offset
tekst  = printf("%.{decimal_places}f", wynik)
```

Przykłady:

| PID | Odpowiedź | raw | Wzór | Wynik |
|-----|-----------|-----|------|-------|
| `010C` Engine RPM | `410C1AF8` | 0x1AF8 = 6904 | 6904 × 0.25 | `1726` rpm |
| `0105` Coolant Temp | `41057B` | 0x7B = 123 | 123 × 1 − 40 | `83` °C |
| `0106` Short Fuel Trim | `410690` | 0x90 = 144 | (144 − 128) × 0.78125 | `12.5` % |
| `010D` Vehicle Speed | `410D3C` | 0x3C = 60 | 60 × 1 | `60` km/h |

Brak wystarczającej liczby bajtów → `"ERR"`.

### 3.6. Parsery specjalne (`parse_fn`)

| Parser | PID | Wynik |
|--------|-----|-------|
| `parse_supported_pids` | `0100`, `0120`, `0140`, `0160`, `0180`, `01A0`, `01C0` | Dekoduje 32-bitową bitmapę (MSB = PID bazowy), ustawia `is_supported`, zwraca „N PIDs” |
| `parse_monitor_status` | `0101`, `0141` | Status MIL / liczba DTC |
| `parse_freeze_frame_dtc` | `0102` | Kod DTC zamrożonej ramki |
| `parse_fuel_system_status` | `0103` | Tryb pętli paliwowej |
| `parse_secondary_air_status` | `0112` | Status powietrza wtórnego |
| `parse_oxygen_sensors_present_2bank` | `0113` | Obecne sondy lambda (2 banki) |
| `parse_oxygen_sensors_present` | `011D` | Obecne sondy lambda (4 banki) |
| `parse_oxygen_sensor_voltage` | `0114–011B` | Napięcie sondy + trym paliwa |
| `parse_oxygen_sensor_lambda` | `0124–012B`, `0134–013B` | Współczynnik λ + napięcie/prąd |
| `parse_obd_standards` | `011C` | Standard OBD pojazdu |
| `parse_max_values_record` | `014F` | Maksymalne wartości (λ, napięcie, prąd, ciśnienie) |
| `parse_fuel_type` | `0151` | Rodzaj paliwa |
| `parse_emission_requirements` | `015F` | Wymagania emisyjne |
| `parse_engine_percent_torque` | `0164` | Punkty momentu obrotowego |
| `parse_auxiliary_io` | `0165` | Pomocnicze wejścia/wyjścia |

`parse_tire_pressures` i `parse_dtc_list` są zdefiniowane, ale nie są przypięte do żadnego wpisu tabeli.

---

## 4. Pętla odpytywania (`obd2_task`, `main.c`)

```mermaid
flowchart TD
    START((pętla)) --> W{"wifi_mode_active?"}
    W -- tak --> S2["czekaj 2 s"] --> START
    W -- nie --> D{"demo mode?"}
    D -- tak --> DT["demo_mode_tick()<br/>czekaj 100 ms"] --> START
    D -- nie --> C{"elm327_is_connected()?"}
    C -- nie --> S3["czekaj 2 s"] --> START
    C -- tak --> L["snapshot listy PID z config"]
    L --> E{"lista pusta?"}
    E -- tak --> S5["czekaj 5 s"] --> START
    E -- nie --> P["aktywny PID = display_list[active_pid_index]"]
    P --> R["obd2_send_pid_by_index()"]
    R --> I["czekaj update_interval_ms<br/>(0 → 3000 ms)"] --> START
```

- Odpytywany jest **tylko aktualnie wyświetlany PID**. Zmiana PID-u następuje gestem swipe
  (`cycle_to_next_pid`), który od razu wysyła żądanie nowego PID-u.
- Po pierwszym wykryciu połączenia task czeka dodatkowe 2 s na zakończenie inicjalizacji adaptera.
- Odpowiedź wraca asynchronicznie przez `obd2_response_cb()`:
  - w trybie demo → `demo_mode_on_response()`,
  - inaczej: przy pierwszej odpowiedzi status `STATUS_CONNECTED` (przełączenie na ekran PID),
    `send_ui_pid_update()` (z metadanymi zakresu i skali z `pid_info_t`), zapis do loggera.

---

## 5. Przykładowa pełna wymiana (po inicjalizacji: ATE0, ATS0, ATL0, ATH0)

```
→ FFF2 write   "010C\r"
← FFF1 notify  "410C1A"
← FFF1 notify  "F8\r\r>"
   bufor: "410C1AF8\r\r>"  → '>' → kompletne
   clean: "410C1AF8"
   pid_code = "410C", data_part = "1AF8"
   dopasowanie: "Engine RPM", data_bytes=2, scale=0.25
   wynik: 6904 × 0.25 = "1726"
   → obd2_response_cb(idx, "Engine RPM", "1726")
   → UI_CMD_UPDATE_PID_VALUE {value="1726", unit="rpm", min=0, max=8000, label_scale=0.001, needle_scale=0.1}
```

PID producenta (np. `2180` Oil Temperature, nagłówek `7E0`):

```
→ "ATSH7E0\r"           (tylko gdy bieżący nagłówek ≠ 7E0)
   … 150 ms …
→ "2180\r"
← "6180xx…\r>"           → pid_code "6180" → wzór (raw × 1 − 40) °C
```

---

## 6. Uwagi i znane ograniczenia (stan kodu na 2026-12-04)

Poniższe obserwacje wynikają z lektury kodu – wymagają weryfikacji na sprzęcie przed poprawkami.

1. **Podwójny terminator linii.** `obd2_send_pid()` dokleja `\r` (`"%s\r"`), a `elm327_send_command()`
   dokleja kolejny terminator – na magistralę trafia `"010C\r\r"` (podobnie `ATSH…\r\r`). Dla ELM327
   samotny `\r` oznacza „powtórz ostatnią komendę”, a znak odebrany w trakcie przetwarzania może ją
   przerwać (`STOPPED`). Komendy init z `send_next_init_command()` są wysyłane poprawnie (jeden terminator).
2. **PID-y trybu 22 nie są dopasowywane.** Parser wycina zawsze 4 znaki jako `pid_code` (np. `62E0`),
   a wpis `CVVT Oil Temp` ma `response_pid = "62E001"` – porównanie `strcmp` nigdy się nie powiedzie.
   Dotyczy też własnych PID-ów z 2-bajtowym identyfikatorem.
3. **Odpowiedzi na `0100/0120/0140/0160` podczas inicjalizacji nie są parsowane.** W stanie
   `INITIALIZING` odpowiedź trafia tylko do `handle_initialization_response()` (przejście do kolejnej
   komendy), więc `is_supported` nie jest ustawiane w trakcie startu – dopiero gdy te PID-y zostaną
   odpytane w stanie `READY` (np. w trybie demo).
4. **Brak weryfikacji `OK` po `ATSH`** – stałe opóźnienie 150 ms i założenie sukcesu (pozycja z listy TODO).
5. **Blokujące opóźnienia w kontekście NimBLE.** `handle_initialization_response()` wywołuje
   `vTaskDelay(100 ms)` w ścieżce notyfikacji (task hosta NimBLE); parsowanie i callback do `main.c`
   również wykonują się w tym kontekście.
6. **Filtr RSSI wyłączony** w `is_potential_elm327_device()` – urządzenie połączy się z dowolnym
   adapterem o pasującej nazwie.
7. **Odpowiedzi wieloramkowe / wiele ECU** nie są rozdzielane. Parser zamienia znaki końca linii (CR/LF)
   na spacje i usuwa spacje, więc kilka linii odpowiedzi skleja się w jeden ciąg – `pid_code` pochodzi z pierwszej linii,
   a `data_part` zawiera dane wszystkich linii. Przy wzorze uniwersalnym liczą się tylko pierwsze bajty,
   ale parsery specjalne mogą dostać nadmiarowe dane.
8. **Bitmapy `0180`, `01A0`, `01C0`.** `obd2_send_pid()` zapamiętuje bazę zakresu tylko dla
   `0100–0160`; dla wyższych zakresów `parse_supported_pids()` użyje bazy z poprzedniego zapytania
   (lub domyślnej `0x01`) i oznaczy niewłaściwe PID-y jako obsługiwane.
9. **Timeout odpowiedzi** (`RESPONSE_TIMEOUT_MS = 1000`) jest stałą kompilacji w `types.h`.
