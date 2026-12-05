# Odpowiedź na przegląd kodu z 2026-09-14

Weryfikacja każdego punktu audytu na bieżącym stanie kodu (branch `main`),
a następnie realizacja wszystkich punktów.

**Status: wszystkie punkty audytu zamknięte.** Build firmware przechodzi
(ESP-IDF 5.5.1, esp32s3), testy hosta 67/67.

## Podsumowanie werdyktów i realizacji

| # | Punkt audytu | Werdykt | Status |
|---|--------------|---------|--------|
| 1 | VLA w logu BLE | potwierdzone, diagnoza niepełna | ✅ zrobione |
| 2 | Nieatomowy zapis konfiguracji | potwierdzone | ✅ zrobione |
| 3 | `MAX_PIDS_FOR_WEB` nie działa | fakt potwierdzony, zalecenie błędne | ✅ zrobione inaczej |
| 4 | Fragmentowane body HTTP | potwierdzone | ✅ zrobione |
| 5 | Custom PIDy nieużywane | potwierdzone w całości | ✅ zaimplementowane |
| 6 | Wyścigi HTTP ↔ obd2_task | strukturalnie prawda, przeszacowane | ✅ zrobione |
| 7 | CORS / CSRF | nagłówek jest, rozumowanie nieścisłe | ✅ zrobione |
| — | Ignorowane wyniki rejestracji handlerów | prawda, ale bez ryzyka | ✅ zrobione |
| — | `-Wno-format-truncation` | prawda | ✅ usunięte, 0 ostrzeżeń |
| — | Brak testów | prawda | ✅ 67 testów hosta |

## Błędy znalezione poza audytem

Wszystkie naprawione przy okazji:

1. **`config_add_custom_pid()` zapisywał przez NULL-owe wskaźniki.**
   `pid_info_t` trzyma stringi jako `const char*` (statyczna tabela inicjalizuje
   je literałami). Kod robił `strncpy(new_pid->name, ...)` po `memset` do zera →
   zapis pod adres NULL. Każde wywołanie `POST /api/add-custom-pid` wywracało
   urządzenie. To samo w `config_update_custom_pid()` i w deserializacji.
2. **Round-trip konfiguracji custom PIDów gubił dane.** Serializacja zapisywała
   klucze `request_pid`/`response_pid`/`scale`/…, deserializacja czytała
   `request`/`response`/`scale_factor`. Po restarcie zostawała sama nazwa.
3. **`CONFIG_MAX_FILE_SIZE` = 2048 B przy 20 custom PIDach.** Zapis by się udał,
   odczyt odrzuciłby plik jako „Invalid file size". Podniesione do 16 KB, zapis
   przeszedł na `cJSON_PrintUnformatted` (~40 % mniej miejsca).
4. **Usunięcie custom PIDu rozjeżdżało indeksy listy wyświetlania.** Wpisy
   wskazujące na PIDy za usuniętym adresowały po zmianie inny PID.
5. **Filtr `isSupported` w web UI.** Po naprawie #3b lista wyboru PIDów byłaby
   pusta do czasu połączenia z autem — UI filtrowało po fladze, którą handler
   wcześniej fałszywie ustawiał na `true`. Teraz wszystkie PIDy są wybieralne,
   a `isSupported` jest tylko znacznikiem „✓ potwierdzony przez pojazd".

---

## Krytyczne

### 1. VLA w `ble_write_characteristic` — POTWIERDZONE

Lokalizacja: `main/ble.c:1170-1176`

Diagnoza trafna, ale niepełna. Cały blok logowania jest **poza**
`#if BLE_VERBOSE_LOGS`, więc VLA i `sprintf` wykonują się także w buildzie
produkcyjnym (`LOGS=0`), gdzie wynik i tak jest wyrzucany.

Gdy `len > 20`, bajty `hex_str[60..len*3-1]` pozostają niezainicjalizowane,
a terminator ląduje na `hex_str[len*3]` — log odczytuje śmieci ze stosu.

Skala: `len` to długość komend ELM327 (kilka–kilkanaście bajtów), więc
wyczerpanie stosu jest mało realne. UB przy odczycie jest realne.

Poprawka: `char hex_str[61]`, `int n = MIN(len, 20)`, terminator na `n*3`,
całość wewnątrz `#if BLE_VERBOSE_LOGS > 0`.

### 2. Nieatomowy zapis konfiguracji — POTWIERDZONE

Lokalizacja: `main/config.c:449-467`

- `written == 0` zamiast `written != strlen(json_string)` — częściowy zapis
  raportowany jako sukces.
- Wynik `fclose()` ignorowany, a to on ujawnia błędy zrzutu buforów SPIFFS.
- `fopen("w")` truncuje plik przed zapisem.

Zalecenie audytu (plik tymczasowy + `rename`) słuszne — SPIFFS wspiera
`rename`. Do zrobienia w pierwszej kolejności.

---

## Poważne

### 3. `MAX_PIDS_FOR_WEB` — FAKT POTWIERDZONY, ZALECENIE BŁĘDNE

Lokalizacja: `main/web_server.c:2648`, `2670-2713`

Stała rzeczywiście nic nie ogranicza, ale to nie jest zapomniany limit —
pełna lista 176 PIDów jest **zamierzona** (CLAUDE.md, `GET /api/pids/supported`),
UI jej potrzebuje. Przerwanie pętli po 10 zepsułoby funkcję.

Ryzyko OOM przeszacowane: `CONFIG_SPIRAM_USE_MALLOC=y` z PSRAM OCT
(`sdkconfig:1335-1356`) — drzewo cJSON i ~100 KB wyjścia idą do PSRAM, nie do
DRAM. Realny problem to czas wysyłki ~100 KB jednym `httpd_resp_send` przy
`send_wait_timeout = 10`.

Poprawka: usunąć martwą stałą, mylący log „showing 10 of 176" i pole `limited`.
Ewentualne odchudzenie: chunked response albo mniej pól w liście.

### 3b. NOWE — mutacja globalnej `pid_table` z kontekstu HTTP

Lokalizacja: `main/web_server.c:2678-2681` (nie wykryte przez audyt)

```c
bool is_supported = true;
pid->is_supported = true;     // zapis do globalnej pid_table z kontekstu HTTP
if (is_supported) supported_count++;
```

Handler HTTP nadpisuje globalną tabelę firmware, kasując wynik realnej detekcji
z `obd2.c:1328`. Samo otwarcie strony konfiguracji oznacza wszystkie 176 PIDów
jako wspierane, a `supported_count` jest zawsze równy liczbie PIDów.

Poważniejsze niż sam martwy limit z punktu 3.

### 4. Fragmentowane body HTTP — POTWIERDZONE

Lokalizacje: `main/web_server.c:2445`, `2962`, `3026`, `3096`, dodatkowo `3233`

`httpd_req_recv()` zwraca do jednego segmentu TCP; przy `content_len` do 16384
pierwszy fragment bywa niekompletny → `cJSON_Parse` na uciętym JSON-ie.

Dziś objawia się rzadko, bo payloady (5 PIDów) mieszczą się w jednym segmencie;
przy większej konfiguracji lub gorszym łączu zacznie być losowe.

Poprawka: jeden wspólny helper `recv_body_full()` dla wszystkich pięciu miejsc.

### 5. Custom PIDy zapisywane, ale nieużywane — POTWIERDZONE W CAŁOŚCI

Lokalizacje: `main/config.c:997-1116`, `main/obd2.c:84-306`

- `pid_table` (`obd2.c:84`) to statyczna tablica o `const` rozmiarze
  (`pid_table_size`, `obd2.c:306`).
- `g_config_manager.custom_pids` nie trafia do niej nigdzie.
- `obd2_is_pid_custom()` (`obd2.c:1519`) to heurystyka po *statycznej* tabeli —
  zwraca `true` dla wpisów z nagłówkiem (Mode 21/22), więc UI pokazuje „custom"
  PIDy niezwiązane z tym, co dodał użytkownik.

Pokrywa się z `CLAUDE.md` („`POST /api/pids/add` placeholder").
Decyzja binarna: dynamiczna rejestracja w obd2 albo wyłączenie interfejsu.

### 6. Wyścigi HTTP ↔ obd2_task — PRZESZACOWANE

Lokalizacje: `main/config.c:947-981`, `main/main.c:1140-1168`

`config_get_display_list()` faktycznie zwraca wskaźnik do modyfikowalnego
globalu bez muteksa. Audyt pominął jednak `main.c:1093-1102`: `obd2_task` na
starcie każdej iteracji sprawdza `wifi_mode_active` i pauzuje 2 s, a serwer HTTP
istnieje **tylko** gdy AP jest aktywne. Zapis konfiguracji przychodzi sekundy po
włączeniu AP, gdy task już śpi.

Zostaje wąskie okno przy samym starcie AP oraz brak bariery na `volatile`.
Realny priorytet: hardening, nie „poważne".

Poprawka (jeśli robimy): mutex w `config.c` + snapshot pod `obd2_task`.

### 7. CORS / CSRF — NAGŁÓWEK POTWIERDZONY, ROZUMOWANIE NIEŚCISŁE

Lokalizacje: `main/web_server.c:2496`, `2739`, `2843`, `2929`

`Access-Control-Allow-Origin: *` jest, również na endpointach modyfikujących.
Ale usunięcie tego nagłówka **nie jest** ochroną przed CSRF: POST z
`Content-Type: text/plain` to simple request — przejdzie i dotrze do handlera
niezależnie od CORS; brak nagłówka blokuje jedynie *odczyt odpowiedzi* przez
atakującego. Prawdziwa ochrona to walidacja `Origin`/`Host` lub token.

Realne ryzyko niskie: po fixie z `WIFI_MODE_AP` klient podłączony do AP nie ma
internetu (poza telefonami trzymającymi LTE równolegle), SSID/hasło są losowe,
AP działa chwilowo.

Poprawka tania: usunąć CORS (UI używa ścieżek względnych) + sprawdzać `Host`
na metodach POST.

---

## Mniejsze problemy

- **Ignorowane wyniki `httpd_register_uri_handler`** (`web_server.c:3344-3449`) —
  formalnie prawda, ale 15 rejestracji przy `max_uri_handlers = 20`
  (`web_server.c:3309`); przy poprawnych URI jedyną ścieżką porażki jest OOM.
  Kosmetyka, nie ryzyko.
- **`-Wno-format-truncation`** (`CMakeLists.txt:63`) — zgoda co do zasady.
  Uwaga praktyczna: zdjęcie odsłoni dziesiątki ostrzeżeń z `snprintf`, z których
  większość to świadome obcięcia. Osobne zadanie.
- **Brak testów** — zgoda, ale na ESP-IDF koszt jest realny. Wykonalne tanio:
  parser OBD2 (`transform_pid_value`, `parse_fn`) da się kompilować i testować
  na hoście, bo nie dotyka sprzętu. Reszta wymaga `unity` na targecie.

---

---

# Co zostało zmienione

## #1 — VLA w logu BLE (`ble.c`)

Bufor o stałym rozmiarze `char hex_str[61]`, długość liczona jako
`MIN(len, 20)`, terminator po faktycznie zapisanych bajtach. Cały blok
przeniesiony do wnętrza `#if BLE_VERBOSE_LOGS > 0` — wcześniej VLA powstawało
także w buildzie produkcyjnym, gdzie wynik i tak był wyrzucany.

## #2 — atomowy zapis konfiguracji (`config.c`)

- Zapis do `/spiffs/device_config.tmp`, potem `unlink` + `rename` na plik
  docelowy (SPIFFS `rename` nie nadpisuje istniejącego celu).
- Sprawdzany pełny wynik `fwrite` (`written == json_length`, nie `!= 0`),
  `fflush` i `fclose`. Przy błędzie plik tymczasowy jest kasowany, a poprzednia
  konfiguracja zostaje nietknięta.
- `config_init()` odtwarza przerwany zapis: jeśli jest `.tmp`, a nie ma pliku
  docelowego, zmienia nazwę; jeśli oba istnieją, kasuje `.tmp`.
- `CONFIG_MAX_FILE_SIZE` 2048 → 16384, serializacja bez formatowania.

## #3 — limit PIDów dla API (`web_server.c`)

Limit **nie** został przywrócony — pełna lista 176 PIDów jest zamierzona
(CLAUDE.md), a drzewo cJSON i wyjście trafiają do PSRAM. Usunięta martwa stała
`MAX_PIDS_FOR_WEB`, mylący log „showing 10 of 176" i pole `limited`
(zastąpione przez `listedPids`). Odpowiedź przeszła na
`cJSON_PrintUnformatted` — około połowa dotychczasowego rozmiaru.

## #3b — mutacja `is_supported` w handlerze HTTP

Handler już nie zapisuje `pid->is_supported = true`. Flagę ustawia wyłącznie
`obd2.c` na podstawie odpowiedzi pojazdu. Web UI nie filtruje już listy po tej
fladze (inaczej byłaby pusta przed połączeniem) — pokazuje wszystkie PIDy,
a potwierdzone oznacza „✓".

## #4 — fragmentowane body HTTP (`web_server.c`)

Nowe `recv_request_body()` czyta w pętli do `content_len`, obsługuje
`HTTPD_SOCK_ERR_TIMEOUT` i zwalnia bufor na każdej ścieżce błędu.
`recv_json_object_body()` dokłada parsowanie. Podpięte we wszystkich pięciu
miejscach, które wcześniej robiły pojedyncze `httpd_req_recv()`.

## #5 — custom PIDy działają end-to-end

- Nowy `custom_pid_entry_t` (`types.h`) z własnymi buforami na stringi;
  `info.name`/`request_pid`/… wskazują na te bufory. To naprawia zapis przez
  NULL-owe wskaźniki.
- `custom_pid_bind()` / `custom_pids_publish()` w `config.c` — przepinają
  wskaźniki po każdym przesunięciu tablicy i wypychają listę do OBD2.
- `obd2_set_custom_pids()` + wewnętrzne `pid_at()` (`obd2.c`) — indeksy poniżej
  `builtin_pid_count` adresują tabelę wbudowaną, powyżej custom PIDy. Wszystkie
  pętle i akcesory przeszły na `pid_at()`.
- `obd2_is_pid_custom()` nie zgaduje już po nagłówku/prefiksie — zwraca
  `index >= builtin_pid_count`. Wbudowane PIDy Mode 21/22 nie są już mylnie
  raportowane jako własne.
- Deserializacja czyta te same klucze, które zapisuje serializacja.
- Usunięcie custom PIDu koryguje indeksy w liście wyświetlania.
- Duplikaty odrzucane także względem tabeli wbudowanej.

## #6 — synchronizacja konfiguracji (`config.c`)

- Mutex `s_config_mutex` z timeoutem 500 ms.
- `config_get_display_list()` **usunięte** — zwracało wskaźnik do żywego
  globalu. Zastąpione przez `config_get_display_list_snapshot()`, które kopiuje
  listę pod mutexem. Wszystkie 5 miejsc wywołań (`main.c`, `web_server.c`)
  przeniesione na snapshot.
- Pod mutexem: przebudowa listy, usuwanie custom PIDu, cykl aktywnego PIDu,
  ładowanie konfiguracji.

## #7 — CSRF (`web_server.c`)

- Wszystkie 11 nagłówków `Access-Control-Allow-Origin: *` usunięte — UI korzysta
  ze ścieżek względnych.
- Nowe `verify_request_origin()` sprawdza nagłówek `Host` (`192.168.4.1`
  z opcjonalnym portem) na **każdym** endpoincie zmieniającym stan. To jest
  właściwa ochrona; sam brak CORS nią nie jest, bo prosty POST i tak dociera
  do handlera.

## Drobne

- **Rejestracja handlerów** — przepisana na tablicę `uri_handlers[]` i pętlę.
  Każdy błąd zatrzymuje serwer i zwraca kod. `_Static_assert` pilnuje, by liczba
  handlerów nie przekroczyła `max_uri_handlers`.
- **`-Wno-format-truncation`** — usunięte z `main/CMakeLists.txt`. Po usunięciu
  build daje **zero** ostrzeżeń tej klasy, czyli flaga tłumiła nieistniejący
  problem.
- **Testy** — `test/host/`: 67 sprawdzeń pokrywających `transform_pid_value`
  (1/2/4 bajty, `start_byte`, offsety, miejsca dziesiętne, odrzucanie za
  krótkich danych i złych szerokości), wyszukiwanie w tabeli PIDów, zakresy
  indeksów oraz rejestrację/zastępowanie/limity custom PIDów. `obd2.c` jest
  kompilowane bezpośrednio ze stubami ESP-IDF/NimBLE — bez sprzętu.

# Jak uruchomić

```bash
# Firmware
idf.py build

# Testy hosta - Windows (MSVC)
test\host\run_tests.bat

# Testy hosta - Linux/macOS lub dowolne środowisko z gcc+make
make -C test/host
```

# Metoda weryfikacji

- `idf.py build` na ESP-IDF 5.5.1, target esp32s3: **przechodzi**, brak błędów.
  Pozostałe ostrzeżenia to nietknięte `unused variable` sprzed tych zmian
  (skutek wyciszonych makr logowania).
- Testy hosta: **67/67**. Poprawność samego harnessu potwierdzona testem
  mutacyjnym (celowo zepsuta asercja → `FAIL` i kod wyjścia 1).
- **Nie weryfikowano na sprzęcie.** Wymaga sprawdzenia na urządzeniu:
  zapis/odczyt konfiguracji z custom PIDami po restarcie, odrzucanie żądań
  z obcym `Host`, odpytywanie custom PIDu przez ELM327.

## Uwaga o środowisku

Projekt był budowany na ESP-IDF 5.4.1, ale środowisko Pythona dla tej wersji
jest niekompletne (`idf5.4_py3.12_env` nie istnieje, jest tylko `py3.11`).
Weryfikacja przeszła na 5.5.1. `sdkconfig` i `dependencies.lock` zostały
przywrócone do stanu sprzed weryfikacji — 5.5.1 je modyfikuje.