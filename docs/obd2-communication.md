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
5. Rozłączenie → ponowna próba po 2 s; nieudane połączenie → ponowna próba po 5 s. Oba ponowienia idą
   przez timer `ble_retry` (`schedule_ble_retry()`), a nie przez `vTaskDelay` w callbacku NimBLE.
   Dla zapisanego urządzenia firmware **nigdy nie rezygnuje** z ponawiania.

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
- `ble_enable_notifications()` / `ble_disable_notifications()` – zapis CCCD;
  `ble_enable_notifications_cb()` – to samo z callbackiem zakończenia zapisu
- `ble_read_characteristic()` – odczyt, wynik trafia do `elm327_read_callback()`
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

1. `enable_all_notifications()` – włącza notyfikacje na **każdej** charakterystyce z `NOTIFY`,
   po kolei: każdy zapis CCCD startuje z callbacku zakończenia poprzedniego. Kroki 2–3 ruszają
   dopiero po ostatnim zapisie (`begin_write_characteristic_tests()`).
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

Odpowiedzi na komendy 7–10 `handle_initialization_response()` przekazuje do
`obd2_process_support_response()`. Funkcja odszukuje w odpowiedzi kod `41xx` danego zakresu (pomija
baner `SEARCHING...`), dekoduje 32-bitową bitmapę i ustawia `is_supported`. Nie wywołuje callbacku
odpowiedzi, więc UI i logger nie są dotykane. `NO DATA` / brak odpowiedzi zostawia zakres bez zmian.

Po ostatniej komendzie stan przechodzi w `READY`, `device_validated = true`.
Między odpowiedzią a kolejną komendą jest opóźnienie 100 ms.

### 2.4. Wysyłanie komend (`elm327_send_command`)

```
elm327_send_command(cmd, len)
  ├─ wymaga stanu READY lub INITIALIZING, aktywnego conn_handle i working_write_handle
  ├─ READY + komenda w toku (command_in_flight) → ESP_ERR_NOT_FINISHED
  ├─ dokleja terminator wg last_command_format (\r albo \r\n)
  ├─ obd2_track_elm327_command()  ← aktualizacja śledzonego stanu ATE/ATL/ATS/ATH/ATSP
  ├─ start response_timer (1 s)   ← przed zapisem, żeby szybka odpowiedź go nie wyprzedziła
  └─ ble_write_characteristic(conn, working_write_handle, ...)  (błąd → zwolnienie slotu)
```

W danej chwili w toku jest najwyżej jedna komenda. Flagę `command_in_flight` (pod `portMUX`)
zeruje odpowiedź zakończona `>`, timeout, rozłączenie i start inicjalizacji. W stanie `READY`
odpowiedź trafia do `obd2_on_command_complete()`, a timeout do `obd2_on_command_timeout()`.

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
        E->>O: obd2_on_command_complete("410C1AF8")
        O->>O: obd2_parse_response("410C1AF8")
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
| `response_timer` | `RESPONSE_TIMEOUT_MS` = 1000 ms | SMART_DETECTING: kolejny wariant / charakterystyka; INITIALIZING: przejście do następnej komendy; READY: `obd2_on_command_timeout()` – koniec żądania, start oczekującego |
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

165 wpisów wbudowanych – wyłącznie **PID-y trybu 01** (pełny zakres 0x00–0xC0, w tym bitmapy „PIDs supported”).
PID-y producenta (tryby 21/22) są wyłącznie własne, bo zawartość bloków (`2101`, `220101`…) zależy od modelu
i wersji oprogramowania ECU. 11 niezweryfikowanych wpisów Kia usunięto 2026-12-07 (migracja indeksów:
`docs/configuration-and-web.md`). Strona www podpowiada szablony z udokumentowanych źródeł.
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
| `data_bytes` | Liczba bajtów wartości: 1–4 | `2` |
| `start_byte` | Przesunięcie w bajtach danych | `0` |
| `pre_offset` | Dodawane przed skalowaniem | `0` |
| `scale` | Mnożnik | `0.25` |
| `post_offset` | Dodawane po skalowaniu | `0` |
| `decimal_places` | Miejsca po przecinku | `0` |
| `parse_fn` | Własny parser (zamiast wzoru) albo `NULL` | `NULL` |
| `is_supported` | Ustawiane z bitmap `0100/0120/0140/0160` podczas inicjalizacji | `false` |
| `min_value`, `max_value` | Zakres dla zegara / paska | `0`, `8000` |
| `label_scale_factor` | Skala etykiet podziałki (0.001 → „x1000”) | `0.001` |
| `needle_scale_factor` | Skala pozycji wskazówki (wynik musi być całkowity) | `0.1` |
| `is_signed` | Wartość ze znakiem (uzupełnienie do dwóch w szerokości pola) | `false` |
| `bit_mask` | Maska bitowa (0 = brak); pole = `(raw & mask) >> przesunięcie` | `0` |

### 3.3. Wysyłanie żądania – planista (`obd2_request_pid`)

Żądanie PID to do trzech komend: `ATSH<nagłówek>` (tylko przy zmianie nagłówka), `ATCRA<id>` / `ATCRA`
(tylko przy zmianie filtra odbioru) i sam PID. Następna komenda wychodzi dopiero po odpowiedzi na
poprzednią albo po timeoucie. Funkcja nie blokuje.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> WAIT_HEADER_OK: obd2_request_pid()\nnagłówek ≠ current_active_header\n→ "ATSH7E0"
    IDLE --> WAIT_PID: obd2_request_pid()\nnagłówek bez zmian → "2180"
    IDLE --> WAIT_FILTER_OK: nagłówek bez zmian,\nfiltr ≠ current_rx_filter → "ATCRA7CE"
    WAIT_HEADER_OK --> WAIT_PID: odpowiedź "OK"\n→ current_active_header = 7E0, wyślij PID
    WAIT_HEADER_OK --> WAIT_FILTER_OK: "OK", filtr ≠ current_rx_filter\n→ "ATCRA7CE" albo "ATCRA"
    WAIT_HEADER_OK --> IDLE: inna odpowiedź / timeout\n→ nagłówek nieznany, callback "Error"
    WAIT_FILTER_OK --> WAIT_PID: odpowiedź "OK"\n→ current_rx_filter = 7CE, wyślij PID
    WAIT_FILTER_OK --> IDLE: inna odpowiedź / timeout\n→ filtr nieznany ("?"), callback "Error"
    WAIT_PID --> IDLE: odpowiedź → obd2_parse_response()\nalbo timeout
```

- **Zajęty planista:** `obd2_request_pid()` zapisuje indeks jako „następny” i wraca z `ESP_OK`.
  Nowsze żądanie nadpisuje starsze – wyświetlacz potrzebuje tylko najnowszego PID-u. Po powrocie do
  `IDLE` oczekujące żądanie startuje od razu.
- **Błąd wysyłki** (`elm327_send_command` ≠ `ESP_OK`) → `IDLE`, oczekujące żądanie porzucone
  (pętla `obd2_task` zapyta ponownie).
- **Nieznany nagłówek** (`current_active_header = ""`) po nieudanym `ATSH` wymusza `ATSH` przy
  następnym żądaniu, niezależnie od potrzebnego nagłówka. Tak samo nieznany filtr
  (`current_rx_filter = "?"`) po nieudanym `ATCRA` wymusza `ATCRA` – także powrót do domyślnego.
- **`obd2_on_link_reset()`** – wołane przy rozłączeniu i po zakończeniu inicjalizacji (`ATZ`
  przywraca w adapterze nagłówek i filtr domyślny): planista → `IDLE`, nagłówek → `7DF`, filtr → domyślny.
- **Nieprawidłowy nagłówek** (inny niż 3 znaki hex `000`–`7F7`, np. 29-bitowy) → `ESP_ERR_INVALID_ARG`,
  nic nie jest wysyłane.
- **Odpowiedź w `IDLE`** (spóźniona, po timeoucie) jest parsowana, ale nie zmienia stanu planisty.
- Stan planisty i `current_active_header` są chronione `portMUX` (żądania z `obd2_task` i
  `display_task`, zakończenia z hosta NimBLE i z taska timerów); komendy są wysyłane poza sekcją krytyczną.

**Nagłówki CAN.** Standardowe PID-y idą na adres funkcjonalny `7DF` (broadcast do wszystkich ECU).
PID-y producenta wymagają adresu fizycznego konkretnego sterownika (`7E0` – silnik, `7E1` – skrzynia,
`7E4` – BMS, `7C6` – zegary, `7A0` – BCM). Obsługiwane są tylko nagłówki 11-bitowe.
Zakres bitmapy „PIDs supported” parser bierze z kodu odpowiedzi.

**Filtr odbioru (`obd2_rx_filter_for_header()`).** Sterownik odpowiada na ID = nagłówek + 8 (konwencja
ISO 15765-4 i Kia/Hyundai). ELM327 domyślnie przyjmuje odpowiedzi `7E8`–`7EF`, więc dla `7DF` i
`7E0`–`7E7` filtr zostaje domyślny. Dla innych nagłówków (`7C6` → `7CE`, `7A0` → `7A8`) planista wysyła
`ATCRA<nagłówek+8>` – bez tego część klonów ELM327 zwraca `NO DATA`. Powrót na standardowy nagłówek
przywraca filtr domyślny gołym `ATCRA`. Ramkę Flow Control przy odpowiedziach wieloramkowych adapter
wysyła sam (tryb `ATFCSM0`, ID odpowiedzi − 8) – do sprawdzenia na aucie dla `7C6`/`7A0`.

### 3.4. Parsowanie odpowiedzi (`obd2_parse_response`)

1. **Wykrycie błędów** – jeśli odpowiedź zawiera `NO DATA`, `ERROR`, `UNABLE TO CONNECT`, `BUS INIT`,
   `CAN ERROR` lub `?` → callback z indeksem `SIZE_MAX`, nazwą `"Error"` i treścią odpowiedzi.
2. **Pominięcie odpowiedzi informacyjnych** – `ELM327…`, krótkie `OK`, puste.
3. **Złożenie odpowiedzi z linii** (`assemble_response`, wołane z `parse_based_on_state`). Odpowiedź
   jest dzielona na linie po `\r`/`\n` (niezależnie od `ATL`); w każdej linii: usunięcie `>`, spacji,
   wielkie litery, zdjęcie 5-znakowego nagłówka CAN (ID + długość). Przy `ATH1` dowolne 11-bitowe ID
   (`7E8`, `7CE`, `7A8`…); przy `ATH0` tylko `7E0–7EF`/`7DF` (adaptery ignorujące `ATH0`) – szerszy
   zakres uciąłby początek zwykłej odpowiedzi `410C…`.
   Linie są klasyfikowane:
   - **długość** – dokładnie 3 znaki hex (`03E`) – początek odpowiedzi wieloramkowej,
   - **ramka** – `N:` + hex (`0:6101…`) – kolejna ramka ISO-TP,
   - **pojedyncza** – reszta; liczy się pierwsza linia pasująca do `41/42/61/62…`, pozostałe (echo
     komendy, `SEARCHING...`, odpowiedzi kolejnych ECU) są pomijane.

   Wynik to jeden ciągły ciąg hex (szczegóły formatu wieloramkowego – sekcja 3.4.1). Brak odpowiedzi
   albo uszkodzona odpowiedź wieloramkowa → callback `"Parse Error"`.
4. **Podział**: początek musi pasować do `41xx`, `42xx`, `61xx` lub `62xxxx` → `pid_code`
   (4 znaki; dla trybu 22 – 6 znaków, bo identyfikator DID jest 2-bajtowy); reszta → `data_part`.
   Inaczej callback `"Parse Error"`.
5. **Dopasowanie** `pid_code` do `response_pid` w tabeli (wbudowane + własne), bez rozróżniania wielkości
   liter. Kod i dane są kopiowane do osobnych buforów przed pętlą; dopasowań może być kilka (np. kilka
   własnych PID-ów czytających różne bajty bloku `6101`).
6. **Przeliczenie** – `parse_fn` albo uniwersalny wzór (`transform_pid_value`) – dla każdego dopasowania.
7. Callback `response_callback(index, name, value)` **dla każdego dopasowania**; nieznany kod →
   `"Unknown PID"`. `main.c` aktualizuje ekran tylko dla aktywnego PID-u (`s_active_pid_table_index`)
   lub błędów (`SIZE_MAX`), logger zapisuje wszystkie wartości (surowa odpowiedź tylko w pierwszym wierszu).
   Po pętli parser sam czyści swoje bufory.

#### 3.4.1. Odpowiedzi wieloramkowe (ISO-TP)

Bloki producenta (Kia/Hyundai `2101`, `220101`…) mają kilkadziesiąt bajtów i nie mieszczą się w jednej
ramce CAN (7 bajtów danych). ELM327 przy `ATH0` i domyślnym `ATCAF1` (ustawienia firmware'u) wypisuje je
tak (`ATS0`; przy `ATS1` bajty są rozdzielone spacjami):

```
03E                 ← długość całej odpowiedzi w bajtach (0x3E = 62)
0:610100010203      ← ramka 0: 6 bajtów (kod odpowiedzi + pierwsze dane)
1:0405060708090A    ← ramki 1…F, 0, 1…: po 7 bajtów
…
8:35363704EC3A3B    ← ostatnia ramka, dopełniona bajtami wypełnienia
>
```

Parser skleja dane ramek w kolejności numerów (z kontrolą ciągłości, numer zawija się po `F`) i obcina
wynik do zadeklarowanej długości (usuwa wypełnienie). `start_byte` liczy się od pierwszego bajtu po
kodzie odpowiedzi (`6101` / `620101`) przez cały blok, bez względu na podział na ramki.

Odpowiedź jest odrzucana (log `Multi-frame answer rejected`, callback `"Parse Error"`), gdy: brakuje
ramki lub kolejność jest zła, nie ma ramki `0:`, danych jest mniej niż deklaruje linia długości, ramka
zawiera znaki spoza hex albo całość przekracza 127 bajtów (`OBD2_MAX_MESSAGE_BYTES`). Brak linii
długości jest tolerowany (wtedy bez obcinania wypełnienia).

Nieobsługiwane: odpowiedzi wieloramkowe przy `ATH1` (ELM327 pokazuje wtedy surowe bajty PCI `10 3E`,
`21`… zamiast `0:`, `1:`), odpowiedzi wieloliniowe K-Line/KWP2000.

Emulator (`obd2_emulator.py`, `BLOCK_PIDS`) odpowiada w tym formacie na `2101` i `220101`: RPM na
bajtach 20–21 (1 rpm/bit), temperatura płynu na bajcie 45 (raw − 40), napięcie akumulatora na
bajtach 56–57 (0,01 V/bit); pozostałe bajty mają wartość równą swojemu przesunięciu.

### 3.5. Uniwersalny wzór przeliczenia

```
raw    = bajty data_part od start_byte, długość data_bytes 1–4 (big-endian, bez znaku)
maska  = gdy bit_mask ≠ 0: raw = (raw & bit_mask) >> liczba_zer_na_końcu(bit_mask)
         (maska przycinana do data_bytes × 8 bitów; szerokość pola = bity maski po przesunięciu)
znak   = gdy is_signed: uzupełnienie do dwóch w szerokości pola (bez maski: data_bytes × 8)
wynik  = (raw + pre_offset) × scale + post_offset   (obliczenia w double)
tekst  = printf("%.{decimal_places}f", wynik)       ("-0" → "0")
```

Przykłady bloku `2101` z emulatora: prąd baterii – `start_byte` 30, 2 bajty, `is_signed`, skala 0.1
(`FE25` → −47.5 A); sprężarka A/C – `start_byte` 40, 1 bajt, maska `0x08` (→ 0/1).

Przykłady:

| PID | Odpowiedź | raw | Wzór | Wynik |
|-----|-----------|-----|------|-------|
| `010C` Engine RPM | `410C1AF8` | 0x1AF8 = 6904 | 6904 × 0.25 | `1726` rpm |
| `0105` Coolant Temp | `41057B` | 0x7B = 123 | 123 × 1 − 40 | `83` °C |
| `0106` Short Fuel Trim | `410690` | 0x90 = 144 | (144 − 128) × 0.78125 | `12.5` % |
| `010D` Vehicle Speed | `410D3C` | 0x3C = 60 | 60 × 1 | `60` km/h |

Brak wystarczającej liczby bajtów, znaki spoza hex, `data_bytes` spoza 1–4 albo maska pusta po przycięciu → `"ERR"`.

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

`parse_dtc_list` jest zdefiniowane, ale nie jest przypięte do żadnego wpisu tabeli
(martwe `parse_tire_pressures` usunięte 2026-12-06 – czytało zgadywane przesunięcia).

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
    P --> R["obd2_request_pid()"]
    R --> I["czekaj update_interval_ms<br/>(0 → 3000 ms)"] --> START
```

- Odpytywany jest **tylko aktualnie wyświetlany PID**. Zmiana PID-u następuje gestem swipe
  (`cycle_to_next_pid`), który od razu zleca żądanie nowego PID-u (`obd2_request_pid()`, bez
  blokowania `display_task`). Jeśli w toku jest poprzednie żądanie, nowy PID idzie zaraz po nim.
- Tryb demo również korzysta z `obd2_request_pid()` i zachowuje własny timeout odpowiedzi.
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

Własny PID producenta (np. `2180`, nagłówek `7E0`, 1 bajt, przesunięcie −40):

```
→ "ATSH7E0\r"           (tylko gdy bieżący nagłówek ≠ 7E0)
← "OK\r\r>"              → current_active_header = 7E0
→ "2180\r"
← "6180xx…\r>"           → pid_code "6180" → wzór (raw × 1 − 40) °C
```

Własny PID zegarów (`22B002`, nagłówek `7C6`) – sterownik spoza `7E0`–`7E7`:

```
→ "ATSH7C6\r"           (tylko gdy bieżący nagłówek ≠ 7C6)
← "OK\r\r>"              → current_active_header = 7C6
→ "ATCRA7CE\r"          (tylko gdy bieżący filtr ≠ 7CE)
← "OK\r\r>"              → current_rx_filter = 7CE
→ "22B002\r"
← "00F\r0:62B002…\r…>"   → odpowiedź wieloramkowa z 7CE
```

Następny PID na `7DF`/`7E0`–`7E7`: `ATSH…` → `ATCRA` (filtr domyślny) → PID.

---

## 6. Uwagi i znane ograniczenia (stan kodu na 2026-12-04)

Poniższe obserwacje wynikają z lektury kodu – wymagają weryfikacji na sprzęcie przed poprawkami.

1. ~~**Podwójny terminator linii.**~~ **Naprawione (2026-12-05).** `obd2_send_pid()` i
   `send_header_change_command()` doklejały własny `\r`, a `elm327_send_command()` kolejny – na magistralę
   trafiało `"010C\r\r"`. Teraz terminator dokleja wyłącznie `elm327_send_command()` (wg wykrytego
   formatu `\r` / `\r\n`); wywołujący przekazują gołą komendę (kontrakt opisany w `elm327.h`).
2. ~~**PID-y trybu 22 nie są dopasowywane.**~~ **Naprawione (2026-12-05).** Parser wycinał zawsze
   4 znaki (`62E0`), a wpis `CVVT Oil Temp` ma `response_pid = "62E001"`. Teraz dla odpowiedzi `62`
   kod ma 6 znaków, a porównanie z tabelą nie rozróżnia wielkości liter (własne PID-y wpisane małymi
   literami też pasują). Pokryte testami w `test/host/test_obd2.c`.
3. ~~**Odpowiedzi na `0100/0120/0140/0160` podczas inicjalizacji nie są parsowane.**~~
   **Naprawione (2026-12-05).** `handle_initialization_response()` przekazuje je do
   `obd2_process_support_response()` (opis w sekcji 2 przy sekwencji inicjalizacji). Pokryte testami
   w `test/host/test_obd2.c`.
4. ~~**Brak weryfikacji `OK` po `ATSH`.**~~ **Naprawione (2026-12-05).** Zamiast `vTaskDelay(150 ms)` i
   założenia sukcesu planista czeka na `OK` przed wysłaniem PID-u (sekcja 3.3). Przy okazji:
   - jedna komenda w toku (`command_in_flight` w `elm327.c`) – wcześniej swipe lub krótki interwał
     mogły przerwać bieżącą komendę (`STOPPED`);
   - śledzony nagłówek jest resetowany po `ATZ` i rozłączeniu (`obd2_init_header_state()` nie było
     nigdzie wołane – po ponownym połączeniu PID producenta mógł pójść bez `ATSH`);
   - usunięte nieużywane `command_queue` / `response_queue`.
   Pokryte testami w `test/host/test_obd2.c`. Ograniczenie: odpowiedź spóźniona po timeoucie może
   zostać przypisana do następnej komendy (do rozwiązania razem z timeoutem per komenda).
5. **Blokujące opóźnienia w kontekście NimBLE.** Wywołania `vTaskDelay` w callbackach NimBLE
   (zdarzenia GAP, callbacki GATT, notyfikacje) wstrzymują przetwarzanie wszystkich zdarzeń BLE.
   - **Naprawione (2026-12-05):** przerwa 100 ms między komendami inicjalizacji ELM327
     (`handle_initialization_response()`) – teraz jednorazowy timer `init_step_timer`; jego callback
     sprawdza, czy stan to nadal `INITIALIZING`, a `elm327_disconnect()` go zatrzymuje.
   - **Naprawione (2026-12-05):** `handle_direct_connection_failure()` (5 s + 2 s),
     `BLE_GAP_EVENT_DISC_COMPLETE` bez kandydatów (5 s) i `restart_scan_sequence()` (3 s) – teraz
     wspólny jednorazowy timer `ble_retry` w `ble.c` (`schedule_ble_retry()`). Ten sam timer zastąpił
     osobny timer `reconnect` po rozłączeniu zapisanego urządzenia (2 s), który przy nieudanej próbie
     dublował ponowienia. Ostatnie zlecenie zastępuje oczekujące; `start_ble_scanning()` i
     `ble_connect_to_saved_device()` anulują oczekujące ponowienie.
   - **Naprawione (2026-12-05), pozostałe miejsca:**
     - na timer `ble_retry` (nowe akcje `NEXT_DEVICE`, `NEXT_SERVICE`, `CONNECT_SELECTED`):
       ponowienie startu skanowania (2 s), ponowne połączenie po nieudanej walidacji (1 s), przejście
       do następnego kandydata po rozłączeniu lub błędzie wykrywania usług (100 ms), następny serwis po
       błędzie wykrywania charakterystyk (100 ms), połączenie z wybranym adapterem po zamknięciu
       połączeń testowych (200 ms; wcześniej `vTaskDelay(200 + 50)` w
       `ble_cleanup_discovery_phase_after_selection()`, które i tak nie pozwalało NimBLE obsłużyć rozłączeń);
     - `enable_all_notifications()` (`elm327.c`): zamiast 100 ms między zapisami CCCD – łańcuch, w którym
       każdy zapis startuje z callbacku zakończenia poprzedniego (`ble_enable_notifications_cb()`),
       a testowanie charakterystyk rusza po ostatnim; tylko jedno żądanie ATT jest w toku;
     - `ble_cleanup_all_characteristic_subscriptions()`: usunięte 200 ms – wołana na zerwanym połączeniu
       albo tuż przed jego zamknięciem, więc nie było na co czekać.
   - Nieużywane funkcje z `vTaskDelay` (`ble_deinit()`, `ble_reinit()`, `ble_cleanup_subscriptions()`,
     `ble_subscribe_to_final_characteristic()`) zostały usunięte – w `ble.c`/`elm327.c` nie ma już `vTaskDelay`.
   Parsowanie odpowiedzi i callback do `main.c` nadal wykonują się w kontekście NimBLE.
6. **Filtr RSSI wyłączony** w `is_potential_elm327_device()` – urządzenie połączy się z dowolnym
   adapterem o pasującej nazwie.
7. ~~**Odpowiedzi wieloramkowe / wiele ECU nie są rozdzielane.**~~ **Naprawione (2026-12-06).** Parser
   zamieniał CR/LF na spacje tylko przy `ATL1` (firmware wysyła `ATL0`, więc `\r` zostawały w danych)
   i sklejał wszystkie linie w jeden ciąg; odpowiedź wieloramkowa (`03E`, `0:…`) kończyła się
   „Parse Error”. Teraz odpowiedź jest dzielona na linie i składana (sekcja 3.4.1); przy kilku ECU
   liczy się pierwsza poprawna linia; echo i `SEARCHING...` są pomijane. Pokryte testami w
   `test/host/test_obd2.c`. Pozostaje: przy `ATH0` nie da się wskazać, które ECU odpowiedziało –
   PID-y producenta idą na adres fizyczny (`ATSH7E0`), więc odpowiada jeden sterownik.
8. ~~**Bitmapy `0180`, `01A0`, `01C0`.**~~ **Naprawione (2026-12-05).** Baza zakresu była zapamiętywana
   w `obd2_send_pid()` tylko dla `0100–0160`, więc wyższe zakresy oznaczały PID-y z `01–20`. Teraz
   `obd2_parse_response()` wylicza bazę z dopasowanego kodu odpowiedzi (`41A0` → PID-y A1–C0) przed
   wywołaniem `parse_supported_pids()`. Pokryte testami w `test/host/test_obd2.c`.
9. **Timeout odpowiedzi** (`RESPONSE_TIMEOUT_MS = 1000`) jest stałą kompilacji w `types.h`.
