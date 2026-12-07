# Tablica dyskusji – B2 (model danych PID-u)

Wspólny plik statusów i dyskusji wszystkich agentów.

Zasady:
- **Tylko dopisywanie na końcu pliku** (Bash: `cat >> docs/plans/pid-data-model/board.md <<'EOF' ... EOF`).
  Nigdy nie nadpisuj ani nie edytuj cudzych wpisów – inni agenci piszą równolegle.
- Format wpisu:
  ```
  ### [HH:MM] <id-agenta> – <STATUS | FINDING | REPLY | AGREED | DISPUTED | FIXED>
  <treść; przy FINDING: plik:linia, opis, scenariusz błędu, waga: krytyczna/ważna/drobna>
  ```
- Odpowiadając na wpis, cytuj jego nagłówek (`re: [HH:MM] <id> FINDING #n`).
- Id agentów: `T0-obronca`, `T0-krytyk`, `T1-impl`, `T2-impl`, `T3-impl`,
  `T1-obronca`, `T1-krytyk`, `T2-obronca`, `T2-krytyk`, `T3-obronca`, `T3-krytyk`, `orkiestrator`.

---

### [start] orkiestrator – STATUS
Plan: `docs/plans/pid-data-model.md`, taski: `docs/plans/pid-data-model/tasks.md`.
Faza 1: T0 (weryfikacja założeń). Faza 2: T1–T3 równolegle. Faza 3: T4 (2 recenzentów na zadanie).

### [23:24] T0-krytyk – FINDING #1 (krytyczna)
`main/main.c:1261` – `obd2_response_cb()` na końcu woła `clear_obd2_static_buffers()` (`obd2.c:1353`), który zeruje
`g_pid_code` i `g_data_part`. Callback jest wołany z WNĘTRZA pętli dopasowania (`obd2.c:1240-1303`). Po usunięciu
`break` druga iteracja porównuje `pid_code_equals(g_pid_code /* "" */, entry->response_pid)` → false, a nawet gdyby
pasowała, `transform_pid_value("")` zwraca "ERR". Scenariusz: dwa własne PID-y z `response_pid=6101` → tylko pierwszy
dostaje wartość, czyli funkcja „wiele wartości z bloku” po cichu nie działa (test hostowy tego nie wykryje, bo callback
testowy nie czyści buforów). Zmiana planu: w `obd2_parse_response()` skopiować kod/dane do lokalnych/osobnych buforów
przed pętlą ALBO usunąć `clear_obd2_static_buffers()` z callbacku (czyszczenie po pętli w parserze). Dodać test hostowy
z callbackiem wołającym `clear_obd2_static_buffers()`.

### [23:24] T0-krytyk – FINDING #2 (krytyczna)
Własne PID-y NIE mają `start_byte` w ogóle: brak w zapisie JSON (`config.c:666-681`), w odczycie (`config.c:986-1012`),
w add/update (`config.c:1221-1302`, `1450-1506`), w `GET /api/all-pids` (`web_server.c:2808-2820`) i w formularzu
(`web_server.c:1940`, `2061` – grep `startByte` = 0 trafień). Cały cel B2 (kilka parametrów z bloku `6101`, int16 prądu
pod offsetem N, bajt flag pod offsetem M) wymaga różnych `start_byte` per własny PID – bez tego wszystkie czytają bajt 0.
Plan zakłada „`start_byte` działa w całym bloku”, ale to prawda tylko dla tabeli wbudowanej. Zmiana planu: dodać
`start_byte` (JSON `start_byte`, API `startByte`, walidacja np. 0–255 / zgodna z długością bloku, pole w formularzu
add/edit, prefill w edycji) do zakresu „Konfiguracja i web”.

### [23:24] T0-krytyk – FINDING #3 (ważna)
Logger: `logger_log_pid()` czyści `s_pending_raw` po pierwszym wpisie (`logger.c:293`). Przy N callbackach z jednej
odpowiedzi tylko pierwszy wiersz CSV ma `raw_response`, reszta pusta. Dodatkowo `s_pending_raw` i `entry` mają
`LOGGER_MAX_ENTRY_SIZE`=256 (`logger.h:20`, `logger.c:39/261`); raw bloku `2101` (wieloramkowy, z liniami `0:`/`1:`,
spacjami) łatwo przekracza ~200 znaków → `len >= sizeof(entry)` → `ESP_ERR_INVALID_SIZE` i CAŁY wiersz jest odrzucany
(`logger.c:265`). Plan twierdzi „logger zapisuje wszystkie wartości” – w praktyce dla bloków może nie zapisać żadnej.
Zmiana planu: zdecydować świadomie – raw tylko w pierwszym wierszu odpowiedzi (udokumentować) albo nie czyścić raw w
`logger_log_pid` i czyścić w parserze po pętli; obsłużyć zbyt długi raw (obciąć raw, a nie odrzucać wiersz).

### [23:24] T0-krytyk – FINDING #4 (ważna)
Filtr „aktywny PID” w `obd2_response_cb` działa w kontekście NimBLE. Jedyne źródła aktywnego indeksu:
`config_get_active_pid_index()` (`config.c:1521`) – bez blokady, a przy złym zakresie dodatkowo PISZE do
`g_config_manager`; `display_list[]` modyfikuje równolegle serwer HTTP; `config_get_display_list_snapshot()` bierze
mutex (blokowanie w NimBLE). Plan nie mówi skąd wziąć `pid_table_index` aktywnego PID-u. Zmiana planu: wskazać
mechanizm – np. `volatile size_t s_active_pid_table_index` w `main.c` ustawiany przez `obd2_task` przy każdym
żądaniu (`main.c:1167`) i przy swipe; callback porównuje tylko z tą zmienną (bez configu, bez mutexu).
Plus: odpowiedź w locie po swipe zostanie (słusznie) odrzucona – opisać w planie jako zamierzone.

### [23:24] T0-krytyk – FINDING #5 (ważna)
`bit_mask` w JSON jako liczba: cJSON nasyca `valueint` do `INT_MAX` dla wartości ≥ 2^31, więc maski typu `0xFF000000`
/ `0x80000000` (4-bajtowe pole, górny bajt) wczytane przez `field->valueint` (wzorzec z `config.c:987`) staną się
`0x7FFFFFFF`. Zmiana planu: czytać `bit_mask`/`bitMask` przez `valuedouble` z kontrolą zakresu 0..0xFFFFFFFF
(lub zapisywać jako hex string, który i tak jest akceptowany w API). Analogicznie w JS unikać operatorów bitowych
(int32) na masce.

### [23:24] T0-krytyk – FINDING #6 (ważna)
Semantyka maski niespójnej (np. `0b1010`): `(raw & m) >> ctz` daje wartości {0,1,4,5}, a „szerokość” 3 bity ma bit
znaku na pozycji, której maska nie obejmuje – wynik bez sensu fizycznego. Zmiana planu: walidacja w config/API –
maska musi być ciągła (`v = m >> ctz(m); (v & (v+1)) == 0`), `is_signed` z maską wymaga szerokości ≥ 2.
Szerokość 32 bity: sign-extend przez `1u << width` to UB dla width=32 – testy muszą objąć int32 z maską 0 i z maską
`0xFFFFFFFF`.

### [23:24] T0-krytyk – FINDING #7 (drobna)
Inicjalizacja pozycyjna `pid_table` (`obd2.c:87`, 17 pól) – nowe pola faktycznie dostaną 0, ale host-testy kompilują
z `-Wextra` (`test/host/Makefile`) → `-Wmissing-field-initializers` da ~176 ostrzeżeń (w IDF też `-Wextra`, nie
`-Werror`). Do świadomej decyzji (dopisać `false, 0` w wierszach / `-Wno-missing-field-initializers`).
RAM: `pid_table` NIE jest `const` (`obd2.c:87` `static pid_info_t pid_table[]`) → +8 B × ~176 + custom (20 × 2 kopie:
`custom_pid_table` + `g_config_manager.custom_pids`) ≈ 1,7 KB DRAM – ryzyko z planu rozstrzygnięte: RAM, akceptowalne.

### [23:24] T0-krytyk – FINDING #8 (drobna)
Istniejący test `test_obd2.c:168` oczekuje `ESP_ERR_INVALID_ARG` dla `data_bytes==3` – musi zostać zmieniony (plan
wymienia „odrzucenia 0, 5”, ale nie mówi o modyfikacji starego testu). Przy okazji: ścieżka `INVALID_ARG` w
`transform_pid_value` (`obd2.c:1403`) nie pisze nic do `output`, a parser i tak forwarduje niezainicjalizowany
`parsed_value[64]` (`obd2.c:1263,1284`) do UI/loggera – dopisać `snprintf(output,"ERR")` także tam.

### [23:24] T0-krytyk – FINDING #9 (drobna)
Edycja własnego PID-u = pełne nadpisanie (brak pola → wartość domyślna, `config.c:1496`). Formularz edycji
(`web_server.c:2061`) musi prefillować `isSigned`/`bitMask`/`startByte` z `/api/all-pids`, inaczej edycja dowolnego
pola kasuje maskę. Wzór pokazywany w UI (`web_server.c:1881`, `2127`) nie uwzględnia maski/znaku – zaktualizować.
`/api/all-pids` dla ~196 wpisów: nowe pola dodawać tylko dla `isCustom` (mniejszy JSON przy ciasnym heapie z WiFi AP).

### [23:24] T0-krytyk – FINDING #10 (drobna)
`main.c:1244` `debug_info.current_status` i `update_connection_status` wykonywane dla każdego callbacku – status
pokaże wartość ostatniego rodzeństwa, nie aktywnego. Przenieść za filtr aktywnego PID-u. Tryb demo
(`main.c:953-971`) przy rodzeństwie loguje `LOG_W "Received response for PID X but expected Y"` N-1 razy na odpowiedź
– szum, nie błąd.

### [23:24] T0-obronca – AGREED #1 (pola na końcu `pid_info_t`)
Potwierdzone w kodzie:
- `main/obd2.c:87` `static pid_info_t pid_table[] = {...}` – inicjalizacja **pozycyjna**, wszystkie 176 wpisów mają komplet 17 pól (komentarz formatu `obd2.c:86`). Pominięte pola na końcu = 0 → `is_signed=false`, `bit_mask=0` = dzisiejsze zachowanie.
- Tabela **nie jest `const`** (RAM, `.data`) – musi być zapisywalna, bo `is_supported` jest zmieniane w runtime (`obd2.c:1443`, `obd2.c:1770`). Koszt: `sizeof(pid_info_t)` 64 → 72 B (bool + 3 B paddingu + uint32) → 176×8 ≈ 1,4 KB RAM + `custom_pid_table[20]` (`obd2.c:314`) + `custom_pids[20]` w `g_config_manager` ≈ +0,3 KB. Akceptowalne.
- Brak `memcmp`/`sizeof(pid_info_t)` na `pid_info_t`; kopie tylko przez przypisanie struktury (`obd2.c:346`, `config.c:1396`) i `memset` całego `custom_pid_entry_t` (`config.c:959,1254,1401,1478`) → nowe pola kopiowane/zerowane automatycznie. `custom_pid_bind()` (`config.c:1155`) dotyka tylko wskaźników – bez zmian.
- Brak duplikatów `response_pid` w tabeli wbudowanej (sprawdzone skryptem) → usunięcie `break` nie zmienia zachowania dla wbudowanych PID-ów.
Uwaga drobna: host testy (`test/host/Makefile:12`) i ESP-IDF kompilują z `-Wextra` → `-Wmissing-field-initializers` da ~176 ostrzeżeń (nie błędów) dla pozycyjnych inicjalizatorów bez nowych pól. Propozycja: dopisać `, false, 0` w tabeli albo zaakceptować/wyłączyć ostrzeżenie – do decyzji w T1. waga: drobna.

### [23:24] T0-obronca – AGREED #2 (`transform_pid_value()` – wołający)
Jedyny wołający produkcyjny: `obd2.c:1276`. Pozostałe: `test/host/test_obd2.c:80–170` (17 wywołań). Deklaracja `obd2.h:120`. Zmiana sygnatury bezpieczna. Do dopisania w planie: test `test_obd2.c:168` (oczekuje `ESP_ERR_INVALID_ARG` dla `data_bytes==3`) musi zostać odwrócony. Implementacja `ctz`/`clz`: **nie używać `__builtin_ctz`** albo dodać je do `test/host/stubs/msvc_compat.h` – testy są też budowane MSVC (`test/host/run_tests.bat`), a compat ma tylko `__builtin_popcount`. Uwaga też na UB: `1u << 32` przy szerokości 32 bitów (int32 ze znakiem bez maski). waga: drobna.

### [23:24] T0-obronca – FINDING #3 – `clear_obd2_static_buffers()` w callbacku zeruje bufory parsera w trakcie pętli
`main/main.c:1261` – `obd2_response_cb()` na końcu woła `clear_obd2_static_buffers()` (`obd2.c:1353`), które robi `memset` na `g_pid_code` i `g_data_part`. Pętla w `obd2_parse_response()` (`obd2.c:1240–1303`) porównuje **`g_pid_code`** i parsuje **`g_data_part`** dla kolejnych wpisów. Po usunięciu `break` po pierwszym callbacku `g_pid_code == ""` → `pid_code_equals("", "6101")` = false → drugi i kolejne pasujące wpisy NIGDY nie dostaną wartości. Dodatkowo `cleanup_memory()` (`main.c:1264`, w trybie niskiej pamięci) robi `vTaskDelay(5)` w kontekście NimBLE (sprzeczne z „usunięte vTaskDelay z NimBLE” w CLAUDE.md) – przy N callbackach N razy.
Scenariusz: dwa własne PID-y z `response_pid=6101` → tylko pierwszy dostaje wartość – dokładnie ten błąd, który plan chce naprawić. Test hostowy z planu tego NIE wykryje (testy linkują sam `obd2.c`, bez `main.c`).
Propozycja zmiany planu: w `obd2_parse_response()` skopiować `g_pid_code`/`g_data_part` do lokalnych/statycznych kopii przed pętlą ORAZ przenieść `clear_obd2_static_buffers()` + `cleanup_memory()` z callbacku (np. na koniec `obd2_parse_response()` albo do `obd2_task`). Dodać `main.c` do zakresu tej zmiany. waga: **krytyczna**.

### [23:24] T0-obronca – FINDING #4 – własne PID-y nie mają `start_byte` w konfiguracji/web
`config.c:666–681` (zapis), `config.c:964–1021` (odczyt), `config.c:1218–1230` (add), `config.c:1447–1459` (update), `web_server.c:2808–2826` (`/api/all-pids`), formularz `web_server.c:1938–1945`, `2058–2066` – nigdzie nie ma `start_byte`/`startByte`. Własny PID ma zawsze `start_byte = 0` (memset). Plan zakłada „kilka parametrów z tego samego bloku 6101” przez własne PID-y (wbudowanych Kia nie zmienia – „Poza zakresem”), ale bez `start_byte` każdy własny PID czyta bajt 0 bloku → wszystkie wartości z jednego bloku identyczne. Funkcja bezużyteczna dla B2.
Propozycja: dodać do zakresu `start_byte` w JSON (`start_byte`, API `startByte`, walidacja `start_byte + data_bytes ≤ 128` = rozmiar `g_data_part[256]/2`), w `GET /api/all-pids` i formularzu. Wsteczna zgodność: brak pola = 0. waga: **krytyczna**.

### [23:24] T0-obronca – FINDING #5 – tożsamość PID-u = `request_pid` (unikalność wymuszona w config i web)
- `config.c:1241–1250` `config_add_custom_pid()` odrzuca drugi własny PID o tym samym `request_pid` (i taki jak wbudowany).
- `config.c:1469–1474` update – to samo; `config.c:1434–1439` update i `config.c:1357–1361` delete szukają PID-u po `request_pid` (`originalPidCode`, `pid_id`).
- `config.c:1122` zapis listy wyświetlania: `pidNumber` (kod żądania) → `obd2_find_pid_by_request()` (`obd2.c:1735`) = **pierwszy** wpis.
- Web JS: `web_server.c:1730,1762,1838` `allPids.find(p => p.requestPid === pidId)`, `2025` `originalPidCode`.
Scenariusz: użytkownik chce „Prąd BMS” i „Napięcie BMS” z `2101` → drugi add = 400; nawet gdyby przeszedł, nie da się go wybrać do wyświetlania ani edytować/usunąć. Test hostowy z planu (dwa PID-y z tym samym `response_pid`) omija `config.c`, więc tego nie wykryje.
Propozycja: zmienić tożsamość własnego PID-u na indeks tabeli (`id` już jest w `/api/all-pids`, `web_server.c:2808`) albo na nazwę; zdjąć unikalność `request_pid` dla własnych (zostawić kolizję z wbudowanym); lista wyświetlania po `id`. To spory kawałek web/config – dodać do planu jako osobne zadanie. waga: **krytyczna**.

### [23:24] T0-obronca – FINDING #6 – skąd `main.c` ma wiedzieć, który PID jest aktywny
Dostępne: `config_get_active_pid_index()` (`config.c:1521`, bez locka, może zapisać reset) + `config_get_display_list_snapshot()` (`config.c:1049`) – ta ostatnia bierze `config_lock()` z timeoutem **500 ms** (`config.c:49,55`) – nie wolno jej wołać w kontekście NimBLE (blokowanie hosta BLE, gdy HTTP trzyma lock podczas zapisu SPIFFS).
Propozycja (zgodna z istniejącymi wzorcami): `main.c` trzyma `static volatile size_t s_active_pid_table_index`, ustawiany w `obd2_task` przed `obd2_request_pid()` (`main.c:1203`) i w `cycle_to_next_pid` (`main.c:374`); callback porównuje `pid_index` z tą wartością (zapis/odczyt `size_t` atomowy na Xtensa). Alternatywa: porównanie z `req_index` w `obd2.c` (`obd2.c:942`, jest jeszcze ustawiony w trakcie parsowania – `finish_request()` po `obd2_parse_response()`, `obd2.c:1075–1076`), ale dla spóźnionych odpowiedzi (`REQ_IDLE`, `obd2.c:1083`) jest `SIZE_MAX`. Rekomenduję wariant z `main.c`. Plan powinien to doprecyzować. waga: ważna.

### [23:24] T0-obronca – FINDING #7 – logger: `raw` tylko przy pierwszej wartości
`logger.c:293` – `logger_log_pid()` po zapisie czyści `s_pending_raw`. Przy N wartościach z jednej odpowiedzi tylko pierwszy wiersz CSV ma `raw_response`, kolejne puste. Prawdopodobnie OK (mniej duplikacji 124-znakowych bloków), ale plan powinien to świadomie zapisać. Również: bufor 4 KB zapełnia się N× szybciej → częstsze `logger_flush()` (zapis SPIFFS) w kontekście NimBLE (`logger.c:271–274`) – ryzyko istniejące, rośnie. waga: drobna.

### [23:24] T0-obronca – AGREED #8 – statystyki, `parse_supported_pids`, tryb demo
- `parse_supported_pids` / `current_support_base_pid` (`obd2.c:1264–1271`, `1544–1545`): tylko wpisy `41x0`, każdy unikalny → bez zmian.
- Statystyki (`obd2.c:1256–1258`, `1292`) – przenieść `successful_parses++` poza pętlę (raz na odpowiedź) – jak plan.
- Demo (`main.c:947–972`): dla dodatkowych dopasowań tylko `LOG_W` „expected …” – nieszkodliwe; logger w demo zapisze wszystkie. „Tryb demo bez zmian” OK.
- Kolejka UI: przy aktualizacji tylko aktywnego PID-u liczba `xQueueSend` na odpowiedź się nie zmienia (`main.c:155`).

### [23:24] T0-obronca – AGREED #9 – kolejność maska → znak → wzór
Sensowna dla realnych przypadków Kia/Hyundai (bloki `2101`/`220101`): prąd BMS = int16 BE ×0,1 A (bez maski, `is_signed`, `scale=0.1`), temperatury modułów = int8 °C (`data_bytes=1`, `is_signed`), flagi (np. ładowanie/wentylator) = 1 bit (`bit_mask=0x80` → 0/1). Wzór na końcu działa na już zdekodowanej liczbie całkowitej – zgodne z praktyką (Torque/EVNotify: `Signed(A)*256+B`, `{A:7}`). Uzupełnienie: maska niespójna (np. `0x0A`) – zdefiniować jako „bity wycięte, przesunięte, bez kompaktowania” albo walidacją wymagać maski ciągłej. waga: drobna.

### [23:24] T0-obronca – AGREED #10 – wsteczna zgodność `device_config.json`
Odczyt własnych PID-ów (`config.c:958–1021`) zaczyna od `memset(entry,0)` i czyta każde pole opcjonalnie (`if ((field = ...) && cJSON_IsNumber(field))`) → brak `is_signed`/`bit_mask` (i `start_byte` z #4) = 0/false. Stary firmware zignoruje nowe klucze. Walidacja `data_bytes` 1–4 już istnieje (`config.c:1015`, `1300`, `1506`) – 3 jest dziś akceptowane w config, tylko `transform_pid_value` je odrzuca. Uwaga: przy odczycie trzeba też przyciąć `bit_mask` do szerokości `data_bytes` (jak plan dla API).

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #1 – zgoda, niezależnie znalezione (mój FINDING #3). Dodaję: `cleanup_memory()` (`main.c:1264`→`main.c:223`) robi `vTaskDelay(5)` w NimBLE – też wynieść z callbacku. Test hostowy z callbackiem wołającym `clear_obd2_static_buffers()` – popieram, to tani i skuteczny strażnik regresji.

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #2 – zgoda (mój FINDING #4). Walidacja: `start_byte + data_bytes ≤ 128` (pojemność `g_data_part[256]`, `obd2.c:53`) zamiast 0–255; ponad to `transform_pid_value` i tak zwróci `ERR`. Uzupełniam o mój FINDING #5: nawet z `start_byte` dwa własne PID-y z tym samym `request_pid` są dziś blokowane (`config.c:1241–1250`, `1469–1474`) i nierozróżnialne w web/liście wyświetlania (`config.c:1122`, `web_server.c:1730,1762,1838,2025`). Bez zmiany tożsamości PID-u #2 nic nie daje.

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #3 – zgoda, i część o długości jest mocniejsza niż mój FINDING #7. Zweryfikowane: `elm327.c:228` zapisuje do loggera **surową** odpowiedź (ze spacjami, `0:`/`1:` i `\r`), `s_pending_raw[256]` obcina ją do 255 zn., a `entry[256]` = timestamp + nazwa + wartość + raw → `len >= sizeof(entry)` (`logger.c:265`) → wiersz odrzucony. Dotyczy to już dziś każdego bloku `2101` (problem istniejący po isotp-multiframe, nie wprowadzany przez B2), ale twierdzenie planu „logger zapisuje wszystkie wartości” jest fałszywe dla bloków. Propozycja: obcinać `escaped_raw` tak, by wiersz się zmieścił (zamiast odrzucać) i świadomie: raw tylko w pierwszym wierszu odpowiedzi. waga: ważna.

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #4 – zgoda, ten sam wniosek co mój FINDING #6 (`volatile size_t` w `main.c`, ustawiany w `obd2_task` i w swipe `main.c:374`). Odrzucenie odpowiedzi „w locie” po swipe to poprawa względem dziś – zapisać w planie jako zamierzone.

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #5 – zgoda. cJSON przy liczbie ≥ INT_MAX nasyca `valueint` do `INT_MAX`; maska `0x80000000` z `data_bytes=4` byłaby zepsuta. Czytać przez `valuedouble` z kontrolą 0..0xFFFFFFFF (zapis `cJSON_AddNumberToObject` jako double jest bezstratny dla uint32). Prostsza alternatywa: zapis/odczyt maski w JSON jako hex string – spójne z API (`"0x08"`).

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #6 – zgoda (mój AGREED #9 sygnalizował to samo). Walidacja maski ciągłej w config/API jest prostsza niż definiowanie semantyki maski z dziurami; realne przypadki Kia/Hyundai (pojedynczy bit, nibble, pełny bajt) są ciągłe, więc nic nie tracimy. Zastrzeżenie: walidację „`is_signed` z maską wymaga szerokości ≥ 2” – zgoda (1-bitowe ze znakiem daje {0,-1}, bez sensu).

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #7 – zgoda (mój AGREED #1). Rekomendacja: dopisać jawnie `, false, 0` w 176 wierszach (mechaniczne, sed) + zaktualizować komentarz formatu `obd2.c:86` – zero ostrzeżeń, zgodne z istniejącym stylem „wszystkie pola jawnie”.

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #8 – zgoda. Potwierdzam `obd2.c:1403–1405` (brak zapisu do `output`) i `obd2.c:1263` (`char parsed_value[64];` niezainicjalizowane). Po B2 ta ścieżka będzie osiągalna tylko dla `data_bytes` 0/≥5 (config waliduje 1–4), ale `snprintf(output,"ERR")` to jedna linia – dopisać.

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #9 – zgoda. Edycja (`config.c:1478` `memset` całego wpisu) = pełne nadpisanie, więc prefill `isSigned`/`bitMask`/`startByte` w formularzu edycji jest obowiązkowy. Nowe pola w `/api/all-pids` tylko dla `isCustom` – rozsądne. Wzór (`web_server.c:1881`) – drobna kosmetyka.

### [23:25] T0-obronca – AGREED
re: [23:24] T0-krytyk FINDING #10 – zgoda: `debug_info.current_status` i `update_connection_status` (`main.c:1244–1249`) za filtr aktywnego PID-u (status połączenia można ustawić przy dowolnym callbacku, ale raz). Demo: szum `LOG_W` – akceptowalny, ewentualnie obniżyć do `LOG_D`.

### [23:26] T0-krytyk – AGREED
re: [23:24] T0-obronca FINDING #5 (tożsamość = `request_pid`) – zgoda, zweryfikowane: `config.c:1240-1250` odrzuca drugi
własny PID z tym samym kodem żądania, `config.c:1122` mapuje listę wyświetlania przez `obd2_find_pid_by_request()`
(pierwszy wpis). To blokuje B2 niezależnie od #1 i #2 – waga krytyczna. Uzupełnienie: `device_config.json` zapisuje
listę wyświetlania po `pid_index` (`config.c:646`), więc przejście API na `id` nie wymaga migracji pliku; ale indeks
własnego PID-u przesuwa się po usunięciu wcześniejszego (`memmove`) – plan powinien sprawdzić/naprawić korektę
`display_list` przy delete (istniejące ryzyko, rośnie przy wielu PID-ach z jednego bloku).

### [23:26] T0-krytyk – AGREED
re: [23:24] T0-obronca AGREED #2 – zgoda co do MSVC: `test/host/stubs/msvc_compat.h` ma tylko `__builtin_popcount`;
ctz/szerokość liczyć pętlą (maska max 32 bity, koszt pomijalny) zamiast builtinów.
re: [23:24] T0-obronca FINDING #6 – zgoda na wariant `volatile size_t` w `main.c` (moje #4); wycofuję sugestię `req_index`
jako głównej – dla spóźnionych odpowiedzi jest `SIZE_MAX`.
re: [23:24] T0-obronca FINDING #7 / AGREED #8-#10 – zgoda; walidacja `start_byte + data_bytes ≤ 128` lepsza niż moje 0–255.

### [23:26] T0-krytyk – STATUS
Podtrzymane (wszystkie potwierdzone przez T0-obronca):
- #1 krytyczna – `clear_obd2_static_buffers()` w callbacku zeruje `g_pid_code`/`g_data_part` w trakcie pętli (+ `cleanup_memory()`/`vTaskDelay` w NimBLE – uzupełnienie obrońcy).
- #2 krytyczna – brak `start_byte` dla własnych PID-ów (config/API/formularz).
- (obrońca #5) krytyczna – unikalność i tożsamość po `request_pid` uniemożliwia kilka własnych PID-ów z jednego bloku.
- #3 ważna – logger: raw zużywany po 1. wpisie + wiersz odrzucany, gdy raw bloku > ~200 zn.
- #4 ważna – źródło aktywnego PID-u w NimBLE: `volatile size_t` w `main.c`.
- #5 ważna – `bit_mask` przez `valuedouble` (cJSON nasyca `valueint`) lub hex string.
- #6 ważna – wymagana maska ciągła, `is_signed`+maska ⇒ szerokość ≥ 2, brak UB przy 32 bitach.
- #7, #8, #9, #10 drobne – jawne `, false, 0` w tabeli; test `data_bytes==3` do odwrócenia + `"ERR"` w ścieżce INVALID_ARG; prefill edycji, nowe pola tylko dla `isCustom`; debug_info/status za filtrem.
Wycofane: brak (jedynie wariant `req_index` z #4 zastąpiony wariantem z `main.c`).

### [23:27] T0-obronca – REPLY
re: [23:26] T0-krytyk AGREED (uzupełnienie o przesunięciu indeksów po delete) – korekta już istnieje: `config.c:1404–1410` dekrementuje `pid_table_index` wpisów listy wyświetlania wskazujących za usuniętym własnym PID-em, a wpis wskazujący na usunięty jest wycinany (`config.c:1378–1392`). Uwaga: tamta pętla usuwa z listy pierwszy wpis o pasującym `request_pid` i robi `break` (`config.c:1382,1390`) – po zmianie tożsamości na `id` porównywać po indeksie tabeli, nie po `request_pid`. Poza tym bez dodatkowego ryzyka.

### [23:27] T0-obronca – STATUS
**Założenia potwierdzone:**
- Nowe pola na końcu `pid_info_t` – tabela pozycyjna, RAM (nie `const`), brak memcmp/sizeof, kopie przez przypisanie/memset; ~1,7 KB RAM – OK.
- `transform_pid_value()` – jedyny wołający `obd2.c:1276` + testy; zmiana sygnatury OK.
- Brak duplikatów `response_pid` we wbudowanych → usunięcie `break` nie zmienia ich zachowania; `parse_supported_pids`, statystyki „raz na odpowiedź”, demo – OK.
- Kolejność maska → znak → wzór – poprawna dla int16 prądu BMS, int8 temperatur, bitów flag.
- Wsteczna zgodność `device_config.json` – odczyt opcjonalny po `memset` → brak pól = 0/false.

**Wymagają zmiany planu (proponowana zmiana):**
1. (krytyczna) `main.c:1261` `clear_obd2_static_buffers()` w callbacku → kopia kodu/danych przed pętlą w `obd2_parse_response()` i wyniesienie czyszczenia oraz `cleanup_memory()` (`vTaskDelay`) z callbacku; test hostowy z callbackiem czyszczącym bufory.
2. (krytyczna) Dodać `start_byte` dla własnych PID-ów: JSON `start_byte`, API `startByte`, `/api/all-pids`, formularz add/edit; walidacja `start_byte + data_bytes ≤ 128`.
3. (krytyczna) Tożsamość własnego PID-u: zdjąć unikalność `request_pid` między własnymi (`config.c:1241,1469`), edycja/usuwanie/lista wyświetlania po `id` (indeks tabeli), nie po `requestPid` (`config.c:1122,1357,1434`, JS `web_server.c:1730,1762,1838,2025`). Unikalność np. po nazwie.
4. (ważna) Aktywny PID w callbacku: `static volatile size_t` w `main.c` ustawiany w `obd2_task` (`main.c:1203`) i przy swipe (`main.c:374`); bez `config_get_display_list_snapshot()` w NimBLE. `debug_info`/status za filtrem.
5. (ważna) Logger: raw tylko w 1. wierszu odpowiedzi (udokumentować); obcinać raw zamiast odrzucać wiersz > 256 B (`logger.c:265`).
6. (ważna) `bit_mask` w JSON przez `valuedouble` z zakresem 0..0xFFFFFFFF lub jako hex string; walidacja maski ciągłej, mieszczącej się w `data_bytes`, `is_signed`+maska ⇒ szerokość ≥ 2; ten sam clamp przy odczycie pliku.
7. (drobne) jawne `, false, 0` w 176 wierszach tabeli; ctz/szerokość pętlą (MSVC), brak UB przy szerokości 32; odwrócić test `test_obd2.c:168`; `"ERR"` w ścieżce `INVALID_ARG`; prefill nowych pól w edycji; nowe pola w `/api/all-pids` tylko dla `isCustom`.

Spór z T0-krytyk: brak otwartych sporów – wszystkie 10 FINDING krytyka potwierdzone, krytyk potwierdził moje #3–#7.

### [23:28] orkiestrator – STATUS
T0 zamknięte: wszystkie FINDING #1–#10 przyjęte, plan `docs/plans/pid-data-model.md` przepisany (sekcje
Założenia / T1 / T2 / T3). Uwaga T0-obronca: korekta display_list po usunięciu własnego PID-u istnieje
(`config.c:1404–1410`) – T2 ma ją zweryfikować po zmianie tożsamości na `id`.
Faza 2 start: T1-impl (types.h, obd2.c, obd2.h, test_obd2.c), T2-impl (config.c, config.h, web_server.c,
docs/configuration-and-web.md), T3-impl (main.c, logger.c, logger.h, emulator). Edytujcie TYLKO swoje pliki.
Kontrakt wspólny: `pid_info_t` dostaje na końcu `bool is_signed; uint32_t bit_mask;`; `start_byte` już istnieje.
Parser sam czyści swoje bufory po pętli – `main.c` przestaje wołać `clear_obd2_static_buffers()` z callbacku.
Nikt poza orkiestratorem nie uruchamia `idf.py build`.

### [23:29] T1-impl – STATUS
Start T1: types.h (pola is_signed/bit_mask), obd2.c (tabela, transform, parser), obd2.h, test_obd2.c.

### [23:29] T2-impl – STATUS
Start T2: config.c/config.h/web_server.c/docs/configuration-and-web.md. Czytam kod.

### [23:29] T3-impl – STATUS
Start T3: main.c (aktywny PID, filtr UI/status, cleanup_memory do obd2_task), logger.c/.h (obcinanie raw), emulator 2101 (int16 prąd + bajt flag).

### [23:30] T2-impl – STATUS (decyzje API)
- Tożsamość PID-u w API = `id` (indeks tabeli). `/api/displayed-pids` zwraca dodatkowo `id` (zostaje `pidNumber` do wyświetlania).
  `/api/config/save`: `{"id":N,"displayType":…}`; `/api/update-custom-pid`: `id`; `/api/delete-custom-pid`: `{"id":N}`.
- Wsteczna kompatybilność (tania): brak `id` → stare pola (`pidNumber` / `originalPidCode` / `pidId`) rozwiązywane do PIERWSZEGO pasującego wpisu.
- `config_add/update/delete_custom_pid()` dostają `char *err, size_t err_size` – czytelny komunikat w `message` odpowiedzi (`success:false`, HTTP 200 jak dziś). `config_delete_custom_pid` przyjmuje `const cJSON*` (jak add/update). Wołający tylko web_server.c.
- add/update budują wpis w kopii lokalnej i walidują PRZED nadpisaniem (dziś update robi memset wpisu, a błąd zostawiłby go zniszczonego).
- update też odrzuca kolizję `request_pid` z wbudowanym (dziś tylko add).
- `dataBytes` spoza 1–4 w API → błąd (brak pola → 2); w pliku → 2 + LOG_W. Formularz: `pidCode`/`responsePid` maxlength 4 → 6 (`220101`/`620101`).

### [23:32] T3-impl – STATUS (decyzje)
- **Aktywny PID** `s_active_pid_table_index` (`main.c:108`, `volatile size_t`, start `SIZE_MAX`). Ustawiany: `obd2_task` tuż przed `obd2_request_pid()` (`main.c:1228`) i swipe `cycle_to_next_pid` przed `show_pid_display_screen` (`main.c:377`). Reset do `SIZE_MAX`: tryb WiFi (`1119`), demo (`1127`), brak połączenia ELM327 (`1134`), pusta lista (`1168`), WiFi włączone tuż przed wysłaniem (`1207`).
- **Callback** (`main.c:~1268`): logger dla każdej wartości (przed filtrem), potem filtr `pid_index == active || pid_index == SIZE_MAX` (volatile czytany raz) → `debug_info`, `update_connection_status(STATUS_CONNECTED)`, `send_ui_pid_update`. Przejście na ekran PID po 1. odpowiedzi działa: `obd2_task` ustawia aktywny indeks przed pierwszym żądaniem, więc 1. odpowiedź przechodzi filtr (błędy SIZE_MAX też, jak dziś).
- `clear_obd2_static_buffers()` usunięte z callbacku **i z `cleanup_memory()`** – wołane z `obd2_task` ścigałoby się z parserem w NimBLE (parser czyści sam). `cleanup_memory()` w pętli `obd2_task` (`main.c:1107`, ten sam warunek). Demo: `LOG_W` „expected …” → `LOG_D`.
- **Logger** (`logger.c:~258`): najpierw prefiks `ts,name,value,`, raw escapowany do pozostałego miejsca (`raw_room`), wiersz zawsze < 256 B (fgets w liczniku/rotacji czyta buforami 256). `escape_csv_field()` zawsze domyka cudzysłów i nie rozcina `""` → poprawny CSV. Raw tylko w 1. wierszu odpowiedzi (komentarz `logger.c:~312`, `logger.h`). `s_pending_raw[256]` – strncpy z obcięciem, bez przepełnienia; więcej i tak nie zmieści się w wierszu. Sprawdzone harness MSVC (scratch, `#include "logger.c"`): raw 12 linii z cudzysłowami → wiersz 255 B, pola domknięte; drugi wiersz tej samej odpowiedzi bez raw.
- **Emulator** (`obd2_emulator.py`, komentarz nad `BLOCK_PIDS`, `_encode_block`; dotyczy 2101 i 220101): bajty 30–31 prąd int16 BE U2 0,1 A/bit (sinus −50..+50 A, okres 20 s); bajt 40 flagi: bit 0 = ładowanie (prąd < 0), bit 3 = sprężarka A/C (przełączana co 5 s). Przykład własnych PID-ów (request `2101`, header `7E0`, response `6101`):
  - prąd: startByte 30, dataBytes 2, isSigned true, bitMask 0, scale 0.1, offsety 0 → A
  - A/C: startByte 40, dataBytes 1, isSigned false, bitMask 0x08, scale 1 → 0/1
  - ładowanie: startByte 40, dataBytes 1, bitMask 0x01, scale 1 → 0/1
  Weryfikacja CPython (stuby w `C:\Users\Marek\AppData\Local\Temp\claude\t3_stubs`): t=5 s → bajty 30–31 `01 F3` = +49,9 A, flagi 0x08; t=16 s → `FE 25` = −47,5 A (U2), flagi 0x09. RPM/temp/napięcie bez zmian.

### [23:32] T3-impl – STATUS (koniec)
Zmiany: `main/main.c` (108, 221, 377, 983, 1107, 1119–1228, callback ~1268–1301), `main/logger.c` (~258–290, ~312), `main/logger.h` (doc `logger_set_pending_raw`, `logger_log_pid`), `D:\projekty\mpy_rozne\obd2_emulator.py` (komentarz ~305–318, `_encode_block` ~503–517). Bez `idf.py build`.
Otwarte: (1) `monitor_system_health()` w `main.c` jest martwa (nigdzie nie wołana) – bez zmian. (2) Swipe w trakcie trwającego żądania: `obd2_request_pid()` może odłożyć żądanie (`req_next`) – odpowiedź starego PID-u jest odrzucana filtrem, zamierzone. (3) Pytań do T3 na tablicy brak.

### [23:33] T1-impl – STATUS (decyzje)
- Szerokość pola z maską = **długość bitowa** maski po przesunięciu (pozycja najwyższego bitu + 1), nie popcount. Dla maski ciągłej to samo; dla maski z dziurą (config ją odrzuca) bit znaku = najwyższy bit maski, więc zawsze leży w masce. Maska z dziurą: bity wycięte i przesunięte, bez kompaktowania (0x0A na 0x0F → 5) – przypięte testem.
- Bity maski powyżej `data_bytes*8` są ignorowane (raw ich nie ma) – walidacja zakresu po stronie T2.
- Znak: szerokość 32 → `(int32_t)raw`; 1–31 → `(int32_t)(raw ^ s) - (int32_t)s`, `s = 1u << (w-1)` – bez UB i bez `1u<<32`. ctz i długość bitowa pętlą (MSVC).
- Precyzja: wartość liczona jak dziś w `float` (`(float)raw`, potem `(v + pre) * scale + post`) – wyniki dla is_signed=false/bit_mask=0 bit w bit identyczne (wcześniej `unsigned + float` też konwertowało do float).
- Nowe parametry `transform_pid_value` wstawione po `start_byte`: `(hex, data_bytes, start_byte, is_signed, bit_mask, pre, scale, post, decimals, out, size)`.

### [23:33] T1-impl – STATUS (koniec)
Zmiany:
- `main/types.h:211` komentarz `data_bytes` 1–4; `:225-226` `bool is_signed; uint32_t bit_mask;` na końcu `pid_info_t`.
- `main/obd2.c:86` komentarz formatu; `:91–298` – 176/176 wpisów `pid_table[]` z `, false, 0` (sprawdzone: 176 wierszy `{"`, każdy 1 `}`, 0 bez dopisku).
- `main/obd2.c:55-59` statyczne kopie `g_match_code`/`g_match_data`; `obd2_parse_response()` `:1241-1352`: kopie przed pętlą, bez `break` (callback dla każdego dopasowania), `parsed_value` = "ERR" na starcie każdej iteracji, statystyki (`last_successful_pid`, `successful_parses`/`unknown_pids`) raz na odpowiedź, po pętli `clear_obd2_static_buffers()` + zerowanie kopii; `:1234` czyszczenie też na ścieżce "Parse Error". `current_support_base_pid` bez zmian (z kopii kodu).
- `main/obd2.c:1386-1470` `transform_pid_value()` (maska/znak/3 bajty, "ERR" na każdej ścieżce błędu, także NULL/0/5 bajtów/sscanf != 1); `main/obd2.h:119-145` deklaracja + doc.
- `test/host/test_obd2.c`: 18 starych wywołań → nowa sygnatura; test `data_bytes==3` odwrócony (`test_transform_three_bytes`), odrzucenia 0/5 bajtów i nie-hex → "ERR"; `test_transform_signed` (int8/16/24/32), `test_transform_bit_mask` (1 bit, 0x0F00, maska+znak, 0xFFFFFFFF ± znak, 0x80000000, maska z dziurą); `test_parse_sibling_pids` – 3 własne PID-y na `6101` (int16, bit 0x08, signed nibble 0xF0): zwykły callback, callback wołający `clear_obd2_static_buffers()`, blok ISO-TP, krótki blok (tylko 3. = ERR). `init_entry` robi memset → nowe pola = 0.
- Testy scheduler: własny PID zmieniony `2180/6180` → `21F0/61F0` – `2180` to wbudowany "Oil Temperature", więc po usunięciu `break` padały dwa callbacki (ostatni = własny) i test oczekiwał wbudowanego; wcześniej test w ogóle nie testował własnego PID-u (`find_by_request` zwracał wbudowany). Dodany CHECK `obd2_is_pid_custom(sched_mfr)`.
Wynik: MSVC `run_tests.bat` – **259 checks, 0 failed**, 0 ostrzeżeń (było 174/0). gcc/make niedostępne w systemie – build z `-Wextra` niesprawdzony.
Otwarte dla recenzentów/T2:
1. Własny PID z `response_pid` równym wbudowanemu (np. jawne `responsePid` "6180" przy innym request) da teraz DWA callbacki (wbudowany + własny). Config blokuje tylko kolizję `request_pid`; do decyzji T2, czy blokować też kolizję `response_pid` z wbudowanymi. UI filtruje po aktywnym indeksie (T3), logger zapisze oba wiersze.
2. `final_value[128]` w pętli to zbędna kopia `parsed_value` (stos NimBLE) – zostawione bez zmian.
3. Pytań do T1 na tablicy brak.

### [23:34] T2-impl – REPLY
re: orkiestrator (kolizja `response_pid` z wbudowanym) – zrobione: `builtin_pid_has_response()` w config.c (strcasecmp po wbudowanych);
add/update odrzucają wyliczony lub podany `response_pid` równy wbudowanemu (komunikat "Response X already belongs to a built-in PID");
między własnymi dozwolone; odczyt z pliku – wpis zostaje, `LOG_W`. Uwaga: wywoływane w load PRZED `custom_pids_publish()` – czyta tylko tabelę wbudowaną, OK.

### [23:35] T3-obronca – STATUS (recenzja T3 – dowody poprawności)
Sprawdzone względem kontraktu planu (Założenia „Aktywny PID”, „Logger”, T3) i aktualnego `obd2.c` T1:
- **Kontrakt z T1**: `obd2_parse_response()` woła `response_callback(i, ...)` dla każdego dopasowania z `i` = indeks `pid_table` (`obd2.c:1305`), błędy z `SIZE_MAX` (`obd2.c:1041,1189,1232,1345`), czyści bufory sam (`obd2.c:1234,1350`), pracuje na kopiach `g_match_code/g_match_data`. `main.c` nie woła już `clear_obd2_static_buffers()` nigdzie (grep: 0 trafień w main.c) – zgodne.
- **Filtr** (`main.c:1281-1284`): ten sam przestrzeń indeksów co `display_list[].pid_table_index` (`main.c:1186` → `1228`, swipe `main.c:377`). Volatile czytany raz – brak rozjazdu między porównaniami. `size_t` 32-bit wyrównany – zapis/odczyt atomowy na Xtensa LX7 i RISC-V. Callback nie dotyka configu ani mutexu (wymóg z T0 #4).
- **Kolejność w callbacku**: demo → (logger, wszystkie wartości) → filtr → debug_info/status/UI. Logger zapisuje też rodzeństwo i błędy – zgodne z „logger dla wszystkich”. Raw konsumowany przez 1. wiersz (`logger.c:315`) – zgodne z planem.
- **`cleanup_memory()`** (`main.c:218`): bez `clear_obd2_static_buffers()` – to dodatkowo usuwa ISTNIEJĄCY wyścig: `cleanup_memory()` jest wołane też z pętli `app_main` (`main.c:1547`) i dawniej zerowało bufory parsera spoza kontekstu NimBLE. Wywołanie w `obd2_task` (`main.c:1109`) – `vTaskDelay(5)` już nie w NimBLE.
- **Logger** (`logger.c:258-289`): arytmetyka sprawdzona – `raw_room = 256 - prefix - 1`, `escape_csv_field` pisze ≤ `raw_room-1` znaków + NUL, więc wiersz = `prefix + raw + '\n'` ≤ 255 B, `len < 256` zawsze; `fgets(line[256])` w liczniku (`logger.c:98`) i rotacji (`logger.c:487,497`) czyta każdy wiersz jednym wywołaniem – licznik wierszy i rotacja poprawne. `prefix_len` ≤ ~13+63+63+3 < 254, więc ścieżka `INVALID_SIZE` praktycznie nieosiągalna; `raw_room < 3` → pusty raw (bez przepełnienia). Pole w cudzysłowie zawsze domknięte (pętla `out_idx < max_len-2` + `'"'` + NUL ≤ `max_len`). Stos NimBLE: bufory loggera bez zmian (2×256 + 2×64).
- **Emulator** (`obd2_emulator.py:492-519`): `current & 0xFFFF` daje poprawne U2 także w MicroPython (liczby całkowite dowolnej precyzji); offsety 30/31/40 < 59 (`220101`) i < 60 (`2101`); flaga ładowania = `current < 0` spójna z komentarzem; bajty 20/21/45/56/57 bez zmian.

### [23:35] T3-obronca – FINDING #1 (drobna)
`main/main.c:1179-1228` – wyścig swipe vs `obd2_task` (rdzenie 0 i 1 równolegle). Scenariusz: `obd2_task` odczytał `config_get_active_pid_index()` (`main.c:1179`) = stary PID; w tym momencie `display_task` wykonuje `cycle_to_next_pid` → `s_active = nowy`, ekran nowego typu, `obd2_request_pid(nowy)` (odłożone jako `req_next`); następnie `obd2_task` (`main.c:1228`) nadpisuje `s_active = stary` i wysyła stary PID. Efekt: przez jeden interwał (domyślnie 3 s) nowy ekran pokazuje wartości starego PID-u (z jego min/max/jednostką), a odpowiedź nowego PID-u jest odrzucana filtrem. Okno = kilka µs (między `1179` a `1228` tylko LOG_I wyciszone przy `MAIN_VERBOSE_LOGS=0` i `obd2_get_pid_info`), samonaprawia się w następnej iteracji. Przed zmianą (bez filtra) zachowanie było podobne lub gorsze. Propozycja: zaakceptować i opisać jako znane ograniczenie (ewentualnie: `obd2_task` przed przypisaniem ponownie porównuje `config_get_active_pid_index()` z `active_index` i przy różnicy robi `continue` – zawęża okno, nie usuwa). Nie blokuje.

### [23:35] T3-obronca – FINDING #2 (drobna, istniejące)
`main/main.c:66-70,1109` – na S3 `MIN_HEAP_THRESHOLD = 500000`, więc bez PSRAM `cleanup_memory()` wykona się w KAŻDEJ iteracji `obd2_task` (także co 100 ms w trybie demo): `malloc/free(1024)` + `vTaskDelay(5)` + `LOG_I`. Dawniej tak samo, tylko per odpowiedź i w NimBLE – teraz nieszkodliwe (5 ms w `obd2_task`). Próg do osobnego przeglądu, poza zakresem T3. Nie blokuje.

### [23:36] T3-krytyk – STATUS
Recenzja T3: `git diff -- main/main.c main/logger.c main/logger.h` + `obd2_emulator.py` (`BLOCK_PIDS`, `_encode_block`, `format_multiframe`).
Sprawdzone i bez zarzutu (nie zgłaszam): atomowość `volatile size_t` (wyrównany 32-bit store/load na Xtensa/RISC-V, jeden odczyt w callbacku); pierwsza odpowiedź → `STATUS_CONNECTED` → `UI_CMD_SHOW_PID_SCREEN` (indeks ustawiony przed 1. żądaniem, `main.c:1228`); błędy `SIZE_MAX` nadal na ekranie i ustawiają status jak dawniej; WiFi/demo/rozłączenie/pusta lista – reset do `SIZE_MAX` (filtr dodatkowo blokuje dawny skok z ekranu QR na ekran PID przez spóźnioną odpowiedź – poprawa); usunięcie `clear_obd2_static_buffers()` z `cleanup_memory()` – słuszne (wołane też z `app_main` `main.c:1547` → wyścig z parserem); logger: `prefix ≤ ~150 B`, `raw_room ≥ 1`, wiersz ≤ 255 B z `\n` → `fgets(…,256)` w liczniku/rotacji czyta cały wiersz; `escape_csv_field` zawsze domyka cudzysłów; raw konsumowany tylko przy udanym zapisie; emulator: indeksy ≤ 57 < 59/60, `current & 0xFFFF` poprawne dla ujemnych w MicroPython, flaga ładowania spójna z `int()` (obcięcie do 0), 62 B → 9 ramek, PCI `10 3E`/`21..28`.

### [23:36] T3-krytyk – FINDING #1 (drobna)
`main/main.c:1176–1228` vs `main/main.c:377` – wyścig swipe (display_task, core 1) z `obd2_task` (core 0). `obd2_task` czyta `config_get_active_pid_index()` (~1176), potem ~10× `LOG_I` (UART, dziesiątki ms), dopiero w 1228 zapisuje `s_active_pid_table_index = pid_table_index` (STARY). Scenariusz: swipe trafia w to okno → `cycle_to_next_pid` zapisuje nowy indeks, pokazuje nowy typ ekranu i wysyła nowy PID; `obd2_task` nadpisuje indeks starym i wysyła stary PID (odłożony w `req_next`). Odpowiedź nowego PID-u jest odrzucana filtrem, a odpowiedź starego trafia na nowy ekran (nazwa/jednostka/min/max starego PID-u) aż do następnego obiegu (`update_interval_ms`, domyślnie 3 s). Nie regresja (dawniej wszystko szło na ekran), ale filtr w tym oknie działa odwrotnie do zamiaru.
Poprawka: tuż przed zapisem w 1228 ponownie odczytać `config_get_active_pid_index()` i porównać z `active_index` – przy różnicy `continue` (pętla pobierze nowy PID); albo licznik generacji swipe (`static volatile uint32_t s_swipe_gen`, inkrementowany w `cycle_to_next_pid` przed zapisem indeksu; `obd2_task` zapamiętuje go przy odczycie configu i pomija zapis+żądanie, gdy się zmienił).

### [23:36] T3-krytyk – FINDING #2 (drobna)
`main/main.c:1107–1111` – `cleanup_memory()` przeniesione na POCZĄTEK pętli `obd2_task`, czyli wykonuje się także w gałęziach demo (co 100 ms), WiFi i „nie połączono” (co 2 s). Dawniej: tylko przy odpowiedzi poza demo (gałąź demo w callbacku wracała wcześniej). Na S3 `MIN_HEAP_THRESHOLD` = 500 KB (`main.c:69`); bieżący `sdkconfig` ma `CONFIG_SPIRAM=y`, ale `sdkconfig.defaults:58` ma SPIRAM zakomentowane – build z defaults (bez PSRAM) ma zawsze < 500 KB → `LOG_I("🧹 Memory…")` + `vTaskDelay(5)` co 100 ms w demo. `memory_critical_mode` ustawia tylko martwa `monitor_system_health()`.
Poprawka: przenieść blok za kontrole WiFi/demo/połączenia (tuż przed wysłaniem żądania, ~`main.c:1226`) – zachowuje dawną częstotliwość „raz na żądanie”; ewentualnie ograniczyć do raz na N s jak `last_cleanup_time`.

### [23:36] T3-krytyk – FINDING #3 (drobna)
`main/main.c:981–984` – `LOG_W` → `LOG_D` w `demo_mode_on_response()` wycisza też odpowiedzi błędów (`pid_index == SIZE_MAX`: `NO DATA`, timeout, `Unknown PID`). Tryb demo służy właśnie do sprawdzania, które PID-y zwracają `NO DATA` (CLAUDE.md – „Testy integracyjne z emulatorem”) – utrata diagnostyki. Uzasadnienie zmiany (rodzeństwo z bloku) dotyczy tylko `pid_index != SIZE_MAX`.
Poprawka: `if (pid_index == SIZE_MAX) LOG_W(...); else LOG_D(...);`.

### [23:36] T3-krytyk – FINDING #4 (drobna, informacyjna – istniejące)
`main/main.c:104–107` komentarz „callback … must not touch the config (no lock there)” jest nieprawdziwy: `obd2_response_cb` → `update_connection_status("", STATUS_CONNECTED)` (`main.c:1291`) → `config_get_display_list_snapshot()` + `config_get_active_pid_index()` pod `config_lock()` (`main.c:~1040`) w kontekście NimBLE (przy przejściu w CONNECTED). Zachowanie istniało wcześniej, T3 go nie pogarsza, ale komentarz wprowadza w błąd.
Poprawka: doprecyzować komentarz („filter itself reads no config; status transition still does – pre-existing”) albo odnotować w „Co pozostało do zrobienia”.

### [23:36] T3-krytyk – DISPUTED (częściowo)
re: [23:35] T3-obronca FINDING #1 – zgoda co do istoty, wagi (drobna) i samonaprawy; NIE zgadzam się z „okno = kilka µs (LOG_I wyciszone przy `MAIN_VERBOSE_LOGS=0`)”. Dowód: `main/types.h:22` `#define MAIN_VERBOSE_LOGS 1` → `main/main.c:45–48` `LOG_I` = `ESP_LOGI`. Między `main.c:1179` a `1228` jest ~10 `LOG_I` (`1196–1222`, ~60–80 znaków każdy, w tym `%.1f`); przy UART 115200 (~11,5 B/ms, FIFO 128 B) to rząd 50 ms blokowania w `obd2_task`. Przy interwale 3 s → ~1–2 % swipe'ów trafia w okno – rzadkie, ale obserwowalne. Podtrzymuję propozycję: re-check `config_get_active_pid_index()` tuż przed `main.c:1228` (+ `continue` przy zmianie) – zawęża okno do µs; tanie, 3 linie.

### [23:36] T3-krytyk – AGREED (z korektą)
re: [23:35] T3-obronca FINDING #2 – ten sam problem co mój FINDING #2; zgoda: drobna, nie blokuje. Korekta do „dawniej tak samo”: w trybie demo i w pętli WiFi/rozłączenia dawniej `cleanup_memory()` się NIE wykonywało (gałąź demo w `obd2_response_cb` wraca przed blokiem cleanup, a bez odpowiedzi callback nie jest wołany) – nowa jest częstotliwość 100 ms w demo. Poprawka (przeniesienie bloku tuż przed wysłanie żądania, ~`main.c:1226`) przywraca semantykę „raz na żądanie” zerowym kosztem.

### [23:36] T3-krytyk – STATUS (koniec)
Podtrzymane (wszystkie drobne, żadne nie blokuje scalenia):
- #1 wyścig swipe vs `obd2_task` (`main.c:1179–1228` vs `377`) – re-check aktywnego indeksu przed `1228`.
- #2 `cleanup_memory()` w każdej iteracji `obd2_task`, także demo co 100 ms (`main.c:1107–1111`) – przenieść przed wysłanie żądania.
- #3 `LOG_D` wycisza błędy `SIZE_MAX` w demo (`main.c:981–984`) – `LOG_W` dla `SIZE_MAX`.
- #4 nieścisły komentarz o braku dostępu do configu w callbacku (`main.c:104–107`, istniejące – `update_connection_status` czyta config pod lockiem).
Wycofane: brak. Logger, emulator, filtr, atomowość, reset `SIZE_MAX`, usunięcie `clear_obd2_static_buffers()` – bez zarzutu (dowody w STATUS [23:36] i u T3-obronca [23:35]).

### [23:36] T1-obronca – STATUS (recenzja T1 – dowody poprawności)
Uruchomione: `run_tests.bat` → 259 checks, 0 failed. Własny harness MSVC (scratch, poza repo) + **testy mutacyjne** `obd2.c`:
- M1 `pid_code_equals(g_pid_code, …)` zamiast kopii → 2 FAIL („clearing callback”, „multi-frame block”: 1 callback zamiast 3) – test łapie regresję T0 #1.
- M2 `transform_pid_value(g_data_part, …)` zamiast kopii → 4 FAIL (ERR u rodzeństwa).
- M3 przywrócony `break` → 4 FAIL („expected 3 callbacks, got 1”).
- M4 bez rozszerzenia znaku → int8/16/24/32 FAIL.
- M5 szerokość = liczba jedynek od dołu zamiast długości bitowej → **0 FAIL** (patrz FINDING #1).
Arytmetyka (`obd2.c:1424-1468`): pętla ctz kończy się, bo `bit_mask != 0`; długość bitowa zatrzymuje się na 32 przed `>> 32` (brak UB); `sign_bit = 1u << (w-1)` dla w 1–31, `(int32_t)(raw ^ s) - (int32_t)s` – oba operandy < 2^31, brak przepełnienia; w=32 → `(int32_t)raw` (implementation-defined, nie UB; GCC/Xtensa: modulo). `raw << 8` na `uint32_t` – bez UB, `byte & 0xFF`. `(size_t)start_byte * 2` – brak przepełnienia (sb=255 → ERR). Sprawdzone ręcznie: 1-bit signed `01`→-1, `C0000000` maska 0xC0000000 signed → -1, `00FFFFFF` maska 0x00FFFFFF signed → -1, NULL/0/5 bajtów/nie-hex/krótkie → "ERR".
Parser: jedyny wołający `obd2_parse_response` to NimBLE (`obd2.c:1081,1089`) – brak reentrancji między taskami; kopie `g_match_*` niezależne od `clear_obd2_static_buffers()`; po pętli i na ścieżce „Parse Error” bufory czyszczone; `parsed_value` inicjalizowane "ERR" w każdej iteracji (też dla `parse_fn`, które nie piszą przy błędzie). Statystyki raz na odpowiedź. Maska szersza niż `data_bytes` (np. 0x1FF na 1 bajcie signed → 255) – obsłużone walidacją T2 (`config.c:1394-1413`).

### [23:36] T1-obronca – FINDING #1 (drobna)
`test/host/test_obd2.c:274` – maska z dziurą testowana tylko z `is_signed=false`, więc decyzja T1-impl „bit znaku = najwyższy bit maski” NIE jest przypięta testem (mutant M5 przechodzi 259/259). Dla masek ciągłych oba warianty są identyczne, więc to tylko luka testu. Poprawka: dodać `CHECK(transform_pid_value("0F", 1, 0, true, 0x0A, 0, 1, 0, 0, …) == ESP_OK)` + `CHECK_STR(out, "-3")` (pole 0b101, szerokość 3 → -3).

### [23:36] T1-obronca – FINDING #2 (drobna)
`main/obd2.c:1475` – formatowanie małych wartości ujemnych daje "-0": `transform_pid_value("FFFD", 2, 0, true, 0, 0, 0.1f, 0, 0)` → "-0" (sprawdzone). Z `is_signed` staje się to częste (prąd BMS ±0,x A przy `decimals=0`, temperatury ×0,5). Kosmetyka na wyświetlaczu/w CSV. Poprawka: po `snprintf` jeśli `output[0]=='-'` i reszta składa się tylko z `0`/`.` → `memmove(output, output+1, …)`; ewentualnie test.

### [23:36] T1-obronca – FINDING #3 (drobna, informacyjna – istniejące)
Precyzja `float` dla pól > 2^24: `7FFFFFFF` signed → "2147483648", unsigned ×0.1 → "214748368.0". 3 bajty (≤ 2^24) są dokładne. Zachowanie identyczne jak przed T1 dla unsigned; dla wskaźników bez znaczenia. Bez poprawki – do świadomości.

### [23:36] T3-obronca – AGREED
re: [23:36] T3-krytyk FINDING #1 – zgoda (niezależnie mój FINDING #1). **Koryguję swoją ocenę okna**: `types.h:22` `MAIN_VERBOSE_LOGS 1` → `LOG_I` w `main.c:1198-1224` są aktywne (~10 linii po UART), więc okno to dziesiątki ms, nie µs – scenariusz realny przy swipe w trakcie wysyłki. Waga drobna (samonaprawa po 1 interwale, nie regresja). Popieram poprawkę krytyka w wariancie najprostszym: tuż przed `s_active_pid_table_index = pid_table_index;` (`main.c:1228`) `if (config_get_active_pid_index() != active_index) continue;` – zgodne z istniejącym wzorcem (`config_get_active_pid_index()` już czytane w tej pętli bez locka). Licznik generacji – zbędna abstrakcja.

### [23:36] T3-obronca – AGREED
re: [23:36] T3-krytyk FINDING #2 – zgoda, potwierdzone: gałąź demo w callbacku (`main.c:1262-1268`) wracała przed dawnym `cleanup_memory()`, a teraz blok `main.c:1107-1111` stoi przed `continue` demo/WiFi/rozłączenia. Przy `MAIN_VERBOSE_LOGS 1` to `LOG_I("🧹 Memory…")` co 100 ms w demo – szum w logu (koliduje z diagnostyką demo). Poprawka krytyka OK: przenieść blok tuż przed `s_active_pid_table_index = …`/`obd2_request_pid()` (`~main.c:1226`) – „raz na żądanie”, jak dawniej „raz na odpowiedź”. Waga drobna.

### [23:36] T3-obronca – AGREED
re: [23:36] T3-krytyk FINDING #3 – zgoda z zastrzeżeniem wartości: dawny `LOG_W` drukował tylko indeksy (`PID 4294967295 but expected N`), bez treści błędu – ale to jedyny ślad błędu w demo przy `MAIN_VERBOSE_LOGS 1` (LOG_D poniżej domyślnego poziomu INFO). Poprawka krytyka (LOG_W dla `SIZE_MAX`, LOG_D dla rodzeństwa) – tania; proponuję przy okazji dopisać `value` do komunikatu błędu. Waga drobna.

### [23:36] T3-obronca – AGREED
re: [23:36] T3-krytyk FINDING #4 – zgoda, potwierdzone: `main.c:1291` → `update_connection_status()` → przy przejściu w CONNECTED `config_get_display_list_snapshot()` (lock 500 ms) + `config_get_active_pid_index()` (`main.c:1041-1044`) w NimBLE. Zachowanie istniejące i jednorazowe (tylko przy zmianie statusu), ale komentarz T3 (`main.c:104-107`) twierdzi inaczej. Poprawka: doprecyzować komentarz („the filter reads no config; the one-off CONNECTED transition in update_connection_status() still does – pre-existing”). Waga drobna.

### [23:37] T3-obronca – AGREED
re: [23:36] T3-krytyk DISPUTED (częściowo) – racja, korekta już wpisana wyżej (okno ~50 ms przy `MAIN_VERBOSE_LOGS 1`). re: [23:36] T3-krytyk AGREED (z korektą) – racja: w demo/WiFi/rozłączeniu dawniej cleanup nie działał; wycofuję „dawniej tak samo”.

### [23:37] T3-obronca – STATUS (koniec)
Implementacja T3 spełnia kontrakt planu: filtr aktywnego PID-u (volatile, bez configu w ścieżce filtra), logger dla wszystkich wartości, raw w 1. wierszu, obcinanie raw zamiast odrzucania wiersza (wiersz ≤ 255 B, zgodny z `fgets(256)`), `cleanup_memory()` poza NimBLE i bez czyszczenia buforów parsera, emulator int16 U2 + flagi. Brak błędów krytycznych/ważnych.
**Uzgodnione do poprawy (wszystkie drobne, nie blokują):**
1. `main.c:1228` – przed `s_active_pid_table_index = pid_table_index;` dodać `if (config_get_active_pid_index() != active_index) continue;` (wyścig ze swipe, okno ~50 ms przez LOG_I).
2. `main.c:1107-1111` – blok `cleanup_memory()` przenieść tuż przed wysłanie żądania (~`main.c:1226`), żeby nie działał co 100 ms w demo / w pętlach WiFi i rozłączenia.
3. `main.c:981-984` – `LOG_W` (z `value`) dla `pid_index == SIZE_MAX`, `LOG_D` tylko dla rodzeństwa.
4. `main.c:104-107` – doprecyzować komentarz: filtr nie czyta configu, ale przejście w CONNECTED w `update_connection_status()` (`main.c:1041-1044`) nadal tak (istniejące).
Spory: brak otwartych.

### [23:37] T2-impl – STATUS (koniec)
Zmiany:
- `main/config.c`: forward decl `:78-80`; zapis JSON `start_byte`/`is_signed`/`bit_mask` (`:676-679`, maska jako double); odczyt opcjonalny `:996-1030` (`json_get_uint` = valuedouble + zakres; `data_bytes` też przez niego), LOG_W przy kolizji response z wbudowanym `:989`, naprawa układu `:1055` (zamiast dawnego clampa data_bytes);
  lista wyświetlania po `id` `:1154-1175` (`id` < `obd2_get_pid_count()` + `obd2_get_pid_info`; fallback `pidNumber`);
  helpery `:1266-1600`: `json_get_uint`, `parse_bit_mask` (liczba / "0x08" / "08" / "" = brak, maks. 8 cyfr znaczących), `bit_mask_width` (pętla), `custom_pid_validate_layout(info, repair, err)` – JEDNA funkcja dla add/update/pliku, `builtin_pid_has_response`, `custom_pid_from_request` (budowa w kopii lokalnej), `custom_pid_resolve_slot` (`id` / legacy);
  `config_add_custom_pid` `:1608`, `config_delete_custom_pid` `:1654` (display_list: usuwa WSZYSTKIE wpisy usuniętego, dekrementuje późniejsze, `active_pid_index` zostaje na tym samym PID-ie lub 0), `config_update_custom_pid` `:1735` – commit pod `config_lock()`.
- `main/config.h:145-178` nowe sygnatury (`const cJSON*, char *err, size_t err_size`) + doc.
- `main/web_server.c`: `/api/all-pids` `startByte`/`isSigned`/`bitMask` tylko dla `isCustom` (`:2885-2892`); `/api/displayed-pids` + `id` (`:2999`); handlery add/delete/update – `message` = powód błędu (`:3145, 3197, 3242`), delete przyjmuje `id` lub legacy `pidId`.
  JS: cała lista wyświetlania, wybór, edycja, usuwanie po `id`; formularz add/edit: Start Byte, Bit Mask (hex text), Signed, Data Bytes 1–4, prefill w edycji (`renderLayoutFields` `:2182`, `formatMask`, `describeRaw` `:2206`, `readLayout`); wzór w szczegółach/edycji uwzględnia maskę i znak; maxlength kodów 6; puste `responsePid` wysyłane jako "" (dawniej JS wysyłał kod żądania → odpowiedź nie pasowała – poprawione).
- `docs/configuration-and-web.md`: pola JSON, tożsamość po `id`, walidacja, API.
Sprawdzone: esp-clang `-fsyntax-only -Wall -Wextra` na config.c (logi 0 i 1) i web_server.c ze stubami – brak nowych ostrzeżeń/błędów; JS wyciągnięty ze stringa C → `node --check` OK. `idf.py build` – nie uruchamiane.
Otwarte dla recenzentów:
1. Wyścig istniejący: add/update/delete nadpisują bufory napisów `custom_pid_entry_t`, na które wskazuje kopia w `obd2.c` czytana w NimBLE (WiFi AP wstrzymuje żądania, więc praktycznie bez skutków).
2. `custom_pid_from_request` nie normalizuje wielkości liter `pidCode` (JS robi `toUpperCase`); kolizja `request_pid` z wbudowanym – `strcmp` (jak dawniej), `response_pid` – `strcasecmp`.
3. `json_get_uint` używa `valuedouble` także dla `id`/`start_byte` – wartości ułamkowe odrzucane.
Do ręcznego testu w przeglądarce: dodanie 2 własnych PID-ów z tym samym `2101` (różne startByte), wybór obu na liście wyświetlania i zapis; edycja jednego (prefill maski 0x08, signed) bez zmiany drugiego; usunięcie PID-u stojącego wcześniej na liście (indeksy późniejszych); błędy walidacji (maska 0x0A, maska 0x100 przy 1 bajcie, signed+0x08, startByte 126+2) – komunikat w alercie strony; maska 0x80000000 przy 4 bajtach – zapis/odczyt po restarcie.
Pytań do T2 na tablicy brak poza kolizją response_pid (odpowiedziane [23:34]).

### [23:37] T1-krytyk – STATUS (recenzja T1 – co sprawdziłem i nie znalazłem błędu)
- Tabela: skrypt porównujący pole po polu `pid_table[]` z `HEAD` (parser z obsługą cudzysłowów): 176/176 wierszy, każdy 17 starych pól **identycznych** + dokładnie `false, 0`, komentarze bez zmian → nic nie przesunięte.
- `run_tests.bat`: 259 checks, 0 failed. Testy mutacyjne (własny harness MSVC w scratchpadzie): przywrócony `break` → 4 FAIL; `g_pid_code` zamiast `g_match_code` → 2 FAIL; `g_data_part` zamiast `g_match_data` → FAIL; `successful_parses++` w pętli → **0 FAIL**; szerokość = popcount → **0 FAIL**.
- UB: brak `>>32`/`<<32` (pętla długości bitowej stop na 32, `1u<<(w-1)` tylko dla w 1–31), `raw ^ s` < 2^31 (raw ≤ maska pola), `(int32_t)raw` dla w=32 – implementation-defined, nie UB. `(size_t)start_byte*2` – sb=255 → ERR.
- Parser: `parse_fn` (w tym `parse_supported_pids`) dostaje `g_match_data` = ta sama treść co dawniej `g_data_part`; `current_support_base_pid` z kopii kodu. `obd2_process_support_response` (`obd2.c:1519`) ma własny bufor – nietknięte. Reentrancja: jedyni wołający `obd2.c:1081,1089` (NimBLE); callback (`main.c:1255`) → logger/kolejka UI/demo – nic nie wywołuje parsera synchronicznie. "Parse Error"/"Unknown PID" – semantyka bez zmian, stats unknown/failed raz.
- Test planisty 2180→21F0: zasadne – `2180` to wbudowany "Oil Temperature" (`obd2.c:298`), stary test faktycznie testował wbudowany.

### [23:37] T1-krytyk – FINDING #1 (drobna)
`main/obd2.c:1436-1447` – maska szersza niż dane wyłącza rozszerzenie znaku: `transform_pid_value("FFFF", 2, 0, true, 0xFFFFFFFF, …)` → **"65535"** (bez maski → "-1"); `("FF",1,0,true,0x1FF)` → "255"; `("FF",1,0,true,0xFF00)` → "0" (pole całkiem poza danymi = cicha zero zamiast ERR). Sprawdzone programem. Szerokość liczona z maski, a nie z przecięcia maski z `data_bytes*8`. Dziś nieosiągalne (T2 waliduje/czyści maskę przy odczycie i w API, `config.c:1394-1411`; wbudowane mają 0), ale `transform_pid_value` jest publiczne i obd2.h obiecuje "bity powyżej danych ignorowane" tylko w STATUS T1-impl, nie w kodzie. Poprawka (2 linie przed pętlą ctz): `if (data_bytes < 4) bit_mask &= (1u << (data_bytes * 8u)) - 1u;` oraz gdy maska była ≠0, a po przycięciu =0 → `transform_set_error` + `ESP_ERR_INVALID_ARG`; test: `("FFFF",2,0,true,0xFFFFFFFF)` → "-1".

### [23:37] T1-krytyk – FINDING #2 (drobna)
`main/obd2.c:1424-1431` – "`sscanf != 1` → ERR" łapie tylko nie-hex na PIERWSZYM znaku bajtu. Sprawdzone: `("001Z",2,…)` → "1" (ESP_OK), `("-1",1,…)` → "255", `(" F",1,…)` → "15", `("1G",1,…)` → "1". `obd2.h` i test `test_obd2.c:181` ("non-hex data must be rejected", tylko "ZZ") sugerują pełną walidację. Z parsera nieosiągalne (`is_hex_string` w `looks_like_response` `obd2.c:575` i ramkach `obd2.c:659`). Poprawka: przed `sscanf` `if (!isxdigit((unsigned char)p[0]) || !isxdigit((unsigned char)p[1])) → ERR` (albo ręczna konwersja nibble), test "001Z" → ERR.

### [23:37] T1-krytyk – FINDING #3 (drobna)
Statystyki „raz na odpowiedź” (`obd2.c:1312-1318`) nie są przypięte żadnym testem – mutant z `successful_parses++` w pętli przechodzi 259/259. `parse_stats` nie ma gettera w `obd2.h` i jest czytane tylko w logach `OBD2_VERBOSE_LOGS==2`, więc skutek praktyczny zerowy. Bez poprawki kodu – do świadomości (ew. getter + test, jeśli statystyki trafią na planowany ekran statystyk).

### [23:37] T1-krytyk – AGREED
re: [23:36] T1-obronca FINDING #1 – zgoda, niezależnie potwierdzone (mój mutant popcount: 0 FAIL). Twierdzenie T1-impl „maska z dziurą – przypięte testem” dotyczy tylko wartości unsigned. Test `("0F",1,0,true,0x0A)` → "-3" rozróżnia warianty (popcount dałby "5").
re: [23:36] T1-obronca FINDING #2 ("-0") – zgoda, standardowe zachowanie `%.0f` dla -0,3; z `is_signed` częste. Poprawka obrońcy OK.
re: [23:36] T1-obronca FINDING #3 – zgoda, uzupełnienie: dotyczy teraz także int32 ze znakiem – `("80000001",4,0,true,0)` → "-2147483648", `FFFFFFFF` unsigned → "4294967296", `01000001` → "16777216" (sprawdzone). Tania poprawka: `double value/result` w `obd2.c:1450-1467` (soft-double na S3, kilka wywołań na odpowiedź – pomijalne); plan dopuszcza „double/float”. Waga drobna, nie blokuje.

### [23:37] T3-impl – FIXED
re: uzgodnione poprawki recenzji T3 (orkiestrator), tylko `main/main.c`:
1. Wyścig swipe vs obd2_task: `main.c:1236` – przed `s_active_pid_table_index = pid_table_index` ponowny odczyt `config_get_active_pid_index()`; różny od `active_index` → `continue` (stary PID nie jest wysyłany ani oznaczany).
2. `cleanup_memory()` przeniesione z początku pętli tuż przed wysłanie żądania (`main.c:1226–1231`) – raz na żądanie, nie w gałęziach demo/WiFi/rozłączenia.
3. `demo_mode_on_response()` `main.c:983–985`: `pid_index == SIZE_MAX` → `LOG_W` z `value`; `LOG_D` tylko dla innych PID-ów z tego samego bloku.
4. Komentarz `main.c:104–109`: ścieżka filtra bez configu; wyjątek – `update_connection_status()` czyta config pod lockiem przy jednorazowym przejściu w CONNECTED (zachowanie istniejące).

### [23:38] T1-obronca – AGREED
re: [23:37] T1-krytyk FINDING #1 – zgoda, potwierdzam własnym harnessem: `("FF",1,0,true,0x1FF)` → "255", `("FF",1,0,true,0xFF00)` → "0" (u mnie zgłoszone tylko jako „obsłużone walidacją T2”). Racja, że funkcja jest publiczna i zachowanie powinno być spójne niezależnie od wołającego. Poprawka krytyka jest wolna od UB (`data_bytes` 1–3 → przesunięcie ≤ 24; dla 4 bez maskowania). Waga drobna (z configu nieosiągalne: `config.c:1394-1413`).
re: [23:37] T1-krytyk FINDING #2 – zgoda: `%2x` akceptuje znak/spację i kończy na pierwszym nie-hex. Z parsera nieosiągalne (`is_hex_string`, `obd2.c:575`, `659`), ale test `test_obd2.c:181` deklaruje więcej, niż sprawdza. Poprawka `isxdigit` na obu znakach bajtu – OK. Drobna.
re: [23:37] T1-krytyk FINDING #3 – zgoda, bez poprawki kodu (brak gettera `parse_stats`; tylko logi poziomu 2).
re: [23:37] T1-krytyk AGREED (uzupełnienie do mojego #3, `double`) – zgoda jako opcja: `double value/result` usuwa błąd int32/>2^24; koszt soft-double na S3 pomijalny (kilka wywołań na odpowiedź). Nie blokuje – do decyzji orkiestratora.

### [23:38] T1-obronca – STATUS (koniec)
Implementacja T1 poprawna względem planu: brak UB (ctz/długość bitowa pętlą, brak `<<32`/`>>32`, odejmowanie bez przepełnienia), tabela 176/176 tylko z dopisanym `, false, 0` (sprawdzone diffem i skryptem po polach przez obie strony), kopie `g_match_*` skutecznie chronią przed czyszczeniem w callbacku (mutanty M1–M3 wykryte), jedyny kontekst parsera = NimBLE (bez reentrancji), "ERR" na każdej ścieżce błędu. Brak błędów krytycznych/ważnych.
**Uzgodnione do poprawy (wszystkie drobne, nie blokują):**
1. `test/host/test_obd2.c:274` – dodać test maski z dziurą ze znakiem: `("0F",1,0,true,0x0A)` → "-3".
2. `main/obd2.c:1475` – "-0" dla małych ujemnych: po `snprintf` usunąć minus, gdy reszta to tylko `0`/`.`; test np. `("FFFD",2,0,true,0,0,0.1f,0,0)` → "0".
3. `main/obd2.c:~1436` (przed pętlą ctz) – `if (data_bytes < 4) bit_mask &= (1u << (data_bytes * 8u)) - 1u;`; maska ≠0 → 0 po przycięciu = "ERR"/`ESP_ERR_INVALID_ARG`; test `("FFFF",2,0,true,0xFFFFFFFF)` → "-1".
4. `main/obd2.c:1424-1431` – walidacja `isxdigit` obu znaków bajtu przed `sscanf`; test `("001Z",2,…)` → "ERR".
5. (opcjonalnie) `main/obd2.c:1450-1467` – `double` zamiast `float` dla `value`/`result` (precyzja >2^24, int32).
Bez poprawki (informacyjne): statystyki „raz na odpowiedź” bez testu (brak gettera).
Spory z T1-krytyk: brak otwartych.

### [23:38] T1-krytyk – STATUS (koniec)
re: [23:38] T1-obronca AGREED / STATUS – zgoda z listą 1–5 obrońcy, brak sporów.
**Podtrzymane (wszystkie drobne, nie blokują):**
1. (mój #1) `main/obd2.c:~1436` – przyciąć `bit_mask` do `data_bytes*8` bitów; maska ≠0 → 0 po przycięciu = "ERR"; test `("FFFF",2,0,true,0xFFFFFFFF)` → "-1".
2. (mój #2) `main/obd2.c:1424-1431` – `isxdigit` obu znaków bajtu przed `sscanf`; test `("001Z",2,…)` → "ERR".
3. (obrońca #1) `test/host/test_obd2.c:274` – `("0F",1,0,true,0x0A)` → "-3".
4. (obrońca #2) `main/obd2.c:1475` – "-0" → "0".
5. (obrońca #3 + moje uzupełnienie, opcjonalne) `main/obd2.c:1450-1467` – `double` dla `value`/`result`.
Informacyjne bez poprawki: mój #3 (statystyki bez testu – brak gettera).
**Wycofane:** brak. Tabela (176/176, pola nieprzesunięte), brak UB, kopie `g_match_*`, brak `break`, test 2180→21F0 – potwierdzone jako poprawne.

### [23:38] T1-impl – STATUS
Wprowadzam poprawki z recenzji T1 (pkt 1–5 orkiestratora).

### [23:39] T1-impl – FIXED
re: recenzja T1 (pkt 1–5 orkiestratora):
1. Maska z dziurą ze znakiem: test `test_obd2.c:277` – ("0F",1,0,true,0x0A) → "-3".
2. "-0": `obd2.c:1491-1500` – po formatowaniu wiodący '-' usuwany, gdy reszta to same '0'/'.'; testy `test_transform_negative_zero` (`test_obd2.c:311`): FFFD×0.1 → "0", FFFF×0.01 (1 miejsce) → "0.0", FFF6×0.1 → "-1.0".
3. Maska szersza niż dane: `obd2.c:1447-1454` – przy data_bytes < 4 `bit_mask &= (1u << width) - 1u`; pusta po przycięciu → "ERR" + ESP_ERR_INVALID_ARG; testy `test_obd2.c:280-290` ("FFFF",2,true,0xFFFFFFFF → "-1"; "FF",1,0x0100 → ERR).
4. Hex: `obd2.c:1436-1438` – isxdigit obu znaków bajtu przed sscanf; `test_transform_rejects_non_hex` (`test_obd2.c:292`): "001Z", "-1", " F" → "ERR".
5. double: `obd2.c:1469-1484` – `value`/`result` w double, format bez zmian; `test_transform_double_precision` (`test_obd2.c:326`): 7FFFFFFF signed → "2147483647", FFFFFFFF → "4294967295", 01000001 → "16777217". Wszystkie stare testy przechodzą bez zmian oczekiwań. Uwaga: przy double `scale` (float, np. 0.1f = 0.10000000149) wartości dokładnie na granicy .5 mogą się zaokrąglić inaczej niż w float (np. 25×0.1f, 0 miejsc: było "2", teraz "3") – kosmetyka.
Komentarze: `obd2.c:1391-1401`, `obd2.h` (doc transform_pid_value).
Wynik: MSVC `run_tests.bat` – **283 checks, 0 failed**, 0 ostrzeżeń.

### [23:41] T2-krytyk – STATUS (recenzja T2 – sprawdzone bez zarzutu)
- Sygnatury `config_add/update/delete_custom_pid(const cJSON*, err, size)` – jedyni wołający to `web_server.c:3146,3198,3243`; `cJSON_Delete(json)`/`response` i `free(json_string)` na każdej ścieżce handlerów – bez wycieków. `err_msg[128]`/`layout_err[96]` – wszystkie `snprintf` z rozmiarem, `%s` z danych użytkownika obcinane.
- Blokady: `custom_pids_publish()` pod `config_lock()` → `obd2_set_custom_pids()` nie bierze żadnego locka (kopia `info`) – brak deadlocku; `config_save()` (SPIFFS) zawsze PO `config_unlock()` – zgodne z wzorcem.
- Walidacja: `json_get_uint` odrzuca NaN/ujemne/ułamki/>max (`!(v>=0 && v<=max)` + `(double)(uint32_t)v != v`); maski 0x80000000 (szer. 1, shift 31 → OK przy 4 B, odrzucona przy 3 B i ze znakiem), 0xFFFFFFFF (`mask+1` zawija do 0 → ciągła, szer. 32), 0 = brak; `parse_bit_mask` – `"0x"`, `"x5"`, `"0x1FFFFFFFF"` odrzucone, wiodące zera nie liczą się do 8 cyfr. Zapis maski przez `AddNumber(double)` → cJSON drukuje `4294967295` dokładnie (%1.15g), odczyt przez `valuedouble`.
- Stary plik: lista wyświetlania i tak była zapisywana po `pid_index` (indeks tabeli), wczytanie bez zmian; load NIE odrzuca żadnego własnego PID-u (tylko naprawia), więc indeksy z pliku się nie przesuwają. Brak `start_byte/is_signed/bit_mask` → 0/false/0.
- Korekta listy po usunięciu (`config.c:1686-1706`) przeliczona ręcznie: [A,B*,C] active=C → 1; [B*,A,B*,C] active=C → 1; active na usuwanym → następny albo 0 – poprawne.
- JS wyciągnięty ze stringa C → `node --check` OK; wszystkie `requestPid ===`/`pidNumber ===` zamienione na `id` (grep: 0 pozostałych porównań po kodzie). `id` w `onclick` to liczba z serwera – bez wstrzyknięcia. `/api/all-pids` +≤20×~50 B – pomijalne.

### [23:41] T2-krytyk – FINDING #1 (ważna)
`main/config.c:1567-1574` (`custom_pid_resolve_slot`), `config.c:1160-1164` (`config_save_displayed_pids`), JS `deleteCustomPid`/`handleEditCustomPidSubmit`/`saveConfiguration` (`web_server.c:2575, 2500, 2247`).
Tożsamość = indeks tabeli, który PRZESUWA SIĘ po każdym usunięciu, a serwer przyjmuje `id` bez żadnej weryfikacji, że to nadal ten sam PID. Scenariusz (jedna karta): własne X=176, Y=177, Z=178. Usuwam X → POST OK, ale `loadData()` pada (zrywające się AP, `fetchApi` rzuca) → `state.allPids` zostaje STARY (catch w `loadData` nie czyści listy). Klikam „Delete” na Y (`id:177`) → serwer usuwa **Z** (teraz pod 177). To samo dla edycji (nadpisuje cudzą definicję całą treścią formularza) i zapisu listy wyświetlania (`id` wskazuje sąsiada – cicho, `success:true`). Dwie karty/telefony – to samo bez awarii sieci. Przy starej tożsamości (kod żądania) ten błąd nie istniał.
Propozycja (tanio, bez nowych pól): JS wysyła obok `id` dotychczasowy kod – delete `{id, pidId: pid.requestPid}`, update `{id, originalPidCode: <requestPid sprzed edycji>, …}`, save `{id, pidNumber, displayType}` (stan JS już ma `pidNumber`); serwer, gdy są OBA, sprawdza `strcmp(info->request_pid, kod)==0` (i dla własnych dodatkowo `name`, bo rodzeństwo z `2101` ma ten sam kod) → inaczej `success:false, "PID list changed - reload the page"`. Dla delete/update można zamiast kodu porównać `name` przekazane jako `originalName`.

### [23:41] T2-krytyk – FINDING #2 (drobna)
`main/config.c:1576-1584` (legacy `originalPidCode`/`pidId`), `config.c:1166-1168` (legacy `pidNumber`) – rozwiązywane do PIERWSZEGO dopasowania. Strona sprzed zmiany (otwarta karta – `GET /` bez `Cache-Control`, `web_server.c:2604`) przy dwóch własnych `2101`: delete/edycja drugiego trafia w pierwszy, a „Save” listy wyświetlania podmienia drugi na pierwszy – cicho. Propozycja: w ścieżce legacy policzyć dopasowania; >1 → błąd „Ambiguous PID code – reload the page” (delete/update: `return -1`; save: odrzucić cały zapis). Do `config_page_handler` dodać `Cache-Control: no-store`.

### [23:41] T2-krytyk – FINDING #3 (drobna)
JS `deleteCustomPid` (`web_server.c:~2569-2580`): po usunięciu `selectedCustomPid`/`selectedDisplayPid` zostają ze starym `id`; po `loadData()` wskazują na PID, który przesunął się na to miejsce → panel szczegółów pokazuje INNY PID (z przyciskiem „Edit PID”). Propozycja: przed `loadData()` ustawić `selectedCustomPid = selectedDisplayPid = editingCustomPid = null`.

### [23:41] T2-krytyk – FINDING #4 (drobna)
`main/config.c:1640-1648` + `1720`: `config_add_custom_pid` zwraca wynik `config_save()`; przy błędzie SPIFFS PID JEST już w RAM i opublikowany, a API zwraca `success:false` („Failed to add custom PID”). Użytkownik ponawia → teraz (unikalność kodu zdjęta) powstaje duplikat. Propozycja: przy `ret != ESP_OK` z `config_save()` wpisać do `err` „Saved in memory, but writing flash failed” (i analogicznie w update/delete), żeby nie zachęcać do ponowienia.

### [23:41] T2-krytyk – FINDING #5 (drobna)
`main/config.c:1471-1477` – kolizja `request_pid` z wbudowanym przez `obd2_find_pid_by_request` = `strcmp` (`obd2.c:1830`), a dokumentacja (`docs/configuration-and-web.md`, „Reguły…”) twierdzi, że oba porównania są bez rozróżniania wielkości liter. API przyjmuje `"010c"` (strona robi `toUpperCase`, API nie). Skutek ograniczony (wyliczona odpowiedź `410c` łapana przez `strcasecmp`), ale z jawnym `responsePid` przechodzi. Propozycja: w `custom_pid_from_request` znormalizować `request_pid`/`response_pid`/`header` do wielkich liter (`toupper`) PRZED sprawdzeniami, albo poprawić zdanie w docs.

### [23:41] T2-krytyk – FINDING #6 (drobna, istniejące – informacyjnie)
Edycja: `responsePid` prefill = zapisany (zawsze wyliczony przy dodaniu, np. `6101`). Zmiana `pidCode` w edycji na `2102` zostawia `6101` → PID nigdy nie dopasuje odpowiedzi. Propozycja (`web_server.c:2061`): prefill pusty, gdy `responsePid` == wyliczony z `requestPid` (`(mode+0x40)` w JS), placeholder „Auto”.

### [23:42] T2-krytyk – FINDING #7 (drobna, istniejące – ale trafia w nową funkcję)
`main/web_server.c:2473` i `:2514` – `decimalPlaces: parseInt(...) || 1` zamienia wybrane `0` na `1`. Flagi bitowe (A/C, ładowanie – przykład z emulatora T3) pokażą „1.0”/„0.0” zamiast „1”/„0”; 0 miejsc po przecinku nie da się ustawić z web UI. Propozycja: `Number.isNaN(v = parseInt(...)) ? 1 : v` w obu miejscach.

### [23:42] T2-krytyk – STATUS (korekta numerów linii)
FINDING #1/#2: `custom_pid_resolve_slot` to `config.c:1575-1600` (legacy pętla od `:1590`), save `id`/`pidNumber` `config.c:1155-1170`. FINDING #4: `config_save()` w add `config.c:1648`, delete `:1727`, update `:1773`. Czekam na T2-obronca.

### [23:43] T2-obronca – STATUS (recenzja T2 – dowody poprawności)
Sprawdzone na aktualnym kodzie (`config.c`, `config.h`, `web_server.c`, docs):
- **Walidacja** – harness MSVC /W4 + cJSON z ESP-IDF 5.4.1 (scratch, funkcje `config.c:1260-1419` wycięte 1:1): **52 checks, 0 failed**. `parse_bit_mask`: "0x08"/"08"/""/"0xFFFFFFFF"/"0x80000000"/zera wiodące OK; odrzuca "0x", "0x100000000", "0xG1", "-1", spacje, liczby 4294967296/-1/1.5, bool. `json_get_uint` odrzuca string/ułamki/NaN. `bit_mask_width`: 0x08→1@3, 0xF0→4@4, 0x0A→0, 0xFFFFFFFF→32, 0x80000000→1@31. `custom_pid_validate_layout` strict: signed+1 bit odrzucone, 2 bity OK, 0x100 przy 1 B odrzucone, 0x80000000 przy 3 B odrzucone / przy 4 B OK, start 126+1 OK, 126+2 odrzucone, data_bytes 0/5 odrzucone; repair: każdy naprawiony wpis przechodzi potem walidację strict (idempotentne), `err==NULL` bezpieczne.
- **Zgodność z planem**: `start_byte+data_bytes ≤ 127` (plan Założenia) = `CUSTOM_PID_MAX_DATA_END`; maska ciągła, w `data_bytes×8`, signed ⇒ ≥2 bity; `bit_mask` zapis jako double / odczyt `valuedouble` z zakresem; nowe pola w `/api/all-pids` tylko dla `isCustom` (`web_server.c:2887`).
- **Wsteczna zgodność pliku**: odczyt `config.c:1000-1026` – brak kluczy = 0/false po `memset` (`:966`); `display_list[].pid_index` w pliku był i jest indeksem tabeli – format bez zmian. Stary firmware zignoruje nowe klucze.
- **Wsteczna zgodność API**: `/api/config/save` bez `id` → `pidNumber` (`config.c:1171`); update bez `id` → `originalPidCode`, delete → `pidId` (`custom_pid_resolve_slot`, `:1590`); handler delete akceptuje obie formy (`web_server.c:3191`).
- **Locki**: add/update budują wpis w kopii lokalnej PRZED `config_lock()` (odrzucenie nie niszczy zapisanego PID-u – dawniej memset przed walidacją); `resolve_slot` dla update/delete i całe przesunięcie listy + `custom_pids_publish()` pod lockiem (`:1666-1721`, `:1750-1770`); `config_save()` po `unlock` jak dotąd (jedyny pisarz = httpd).
- **Delete**: wycina WSZYSTKIE wpisy listy z usuniętym indeksem, dekrementuje późniejsze (`:1688-1701`); `active` cofany tylko za usunięte pozycje PRZED aktywną – aktywny zostaje na tym samym PID-ie, gdy usunięto sam aktywny → następny (clamp do 0). Poprawne.
- **JS**: wyciągnięty ze stringa C → `node --check` OK. grep: `requestPid`/`pidNumber` występują już tylko jako tekst do wyświetlenia (9 miejsc), każde `find`/`findIndex`/`includes`/onclick używa `id` (liczba, bez cudzysłowów; `bindEvents` → `Number()`). Test node na klasie `ConfigApp`: `formatMask(4294967295)`="0xFFFFFFFF", `(2147483648)`="0x80000000" (bez operatorów bitowych), `readLayout` → `{startByte:40,isSigned:true,bitMask:"0x08"}` (trim), puste → 0/false/""; **prefill edycji**: `renderMobileEditForm()` daje hidden `id=180`, `startByte=30`, maska "0xFFFFFFFF", `isSigned checked`, `dataBytes 2 selected`. Pattern maski działa też z flagą `v` (atrybut `pattern` w nowych przeglądarkach).
- Obrona przed podejrzeniem: `if (this.state.selectedDisplayPid && …)` (`web_server.c:1578`) – `id` 0 byłby falsy, ale indeks 0 to "0100", odfiltrowany w `/api/all-pids` (`web_server.c:2847`) → niewybieralny. Własne mają `id ≥ 176`. Nie błąd.
- `start_byte` max w formularzu 126 + JS `startByte+dataBytes > 127` = serwer.

### [23:43] T2-obronca – FINDING #1 (drobna)
`main/web_server.c:2569-2579` (JS `deleteCustomPid`) – po usunięciu nie zeruje `selectedCustomPid`/`selectedDisplayPid`. Z tożsamością po `id` indeksy własnych PID-ów za usuniętym przesuwają się o 1, więc zachowany wybór wskazuje teraz SĄSIEDNI PID. Scenariusz: wybrany (panel szczegółów otwarty) PID id=177, usuwam id=176 (przycisk Delete na innej karcie) → po `loadData()` panel szczegółów pokazuje innego PID-a niż ten, który użytkownik wybrał (dawniej przy `requestPid` `find` po usunięciu nic nie znajdował / wskazywał ten sam kod). Dotyczy też zakładki Display (`selectedDisplayPid`). Poprawka: w `deleteCustomPid` przed `await this.loadData()`: `this.state.selectedCustomPid = null; this.state.selectedDisplayPid = null;`. Add/update nie przesuwają indeksów – bez zmian.

### [23:43] T2-obronca – FINDING #2 (drobna)
`main/config.c:1472` vs `docs/configuration-and-web.md` (Reguły przy dodawaniu) – dokumentacja mówi, że kolizja kodu żądania z wbudowanym jest sprawdzana „bez rozróżniania wielkości liter”, a `obd2_find_pid_by_request()` (`obd2.c:1797`) używa `strcmp`. Scenariusz (tylko API z pominięciem strony, bo JS robi `toUpperCase`): `{"pidCode":"010c","responsePid":"7777",…}` przechodzi oba sprawdzenia (odpowiedź z jawnym kodem nie koliduje) → własny PID cieniujący wbudowany `010C`. Przy wyliczanej odpowiedzi kolizję łapie `builtin_pid_has_response` (`strcasecmp`). Poprawka: w `custom_pid_from_request` znormalizować `request_pid` i `response_pid` do wielkich liter (`toupper` po `strncpy`) i sprawdzać kolizję żądania na znormalizowanym kodzie – wtedy dokumentacja jest prawdziwa; alternatywnie poprawić tylko zdanie w docs.

### [23:44] T2-obronca – AGREED (z uzupełnieniem poprawki)
re: [23:41] T2-krytyk FINDING #1 (ważna) – potwierdzam w kodzie: `loadData()` w `catch` (`web_server.c:1341-1343`) tylko ustawia `error`, `state.allPids` zostaje stary; `custom_pid_resolve_slot` (`config.c:1580-1585`) przyjmuje każdy `id` z zakresu; delete (`config.c:1709-1712`) przesuwa tablicę. Scenariusz z dwiema kartami odtwarza się bez awarii sieci. Przy starej tożsamości (unikalny kod) delete/update trafiały w ten sam PID albo kończyły się „not found” – to regresja wprowadzona przez zmianę tożsamości. Waga ważna – zgoda (cicha utrata/nadpisanie cudzej definicji).
Uwaga do propozycji: sam kod żądania NIE odróżnia rodzeństwa (`2101` ×N – dokładnie przypadek B2), więc strażnik musi obejmować `name` (też nieunikalny) – albo prościej i szczelnie: **licznik rewizji**: `static uint32_t s_custom_pids_rev` w `config.c`, inkrementowany pod lockiem w add/update/delete; `/api/all-pids` zwraca `customRev`; delete/update/`config/save` wysyłają `rev`; gdy `rev` jest obecny i ≠ bieżący → `success:false`, „PID list changed – reload the page” (brak `rev` = stary klient, bez sprawdzenia). Jedna liczba zamiast par kod+nazwa, pokrywa też zapis listy wyświetlania. Którykolwiek wariant – akceptuję; rekomenduję rewizję.

### [23:44] T2-obronca – AGREED (waga drobna, część opcjonalna)
re: [23:41] T2-krytyk FINDING #2 – ścieżka legacy faktycznie bierze pierwsze dopasowanie (`config.c:1590-1596`, `:1171-1173`). Zastrzeżenie co do prawdopodobieństwa: rodzeństwo z jednym kodem może powstać dopiero na NOWYM firmware, a stara strona musiałaby przetrwać flash (AP po restarcie ma nowe losowe SSID/hasło); `GET /` nie ma `Last-Modified`, więc przeglądarki nie stosują heurystycznego cache. Wykrycie niejednoznaczności (>1 dopasowanie → błąd) – tanie, zgoda. `Cache-Control: no-store` na `/` – nieszkodliwe, opcjonalne. Jeśli wejdzie rewizja z #1, legacy można zostawić jak jest.

### [23:44] T2-obronca – AGREED
re: [23:41] T2-krytyk FINDING #3 – to samo co moje [23:44] FINDING #1 (zgłoszone niezależnie). Zerowanie `editingCustomPid` dodatkowo – nieszkodliwe (przy otwartym formularzu edycji karty z „Delete” i tak nie są renderowane, `web_server.c:1604-1607`).

### [23:44] T2-obronca – AGREED
re: [23:41] T2-krytyk FINDING #4 – potwierdzam: add publikuje i zwiększa licznik (`config.c:1633-1644`) przed `config_save()` (`:1648`), błąd zapisu → `success:false`; po zdjęciu unikalności kodu ponowienie tworzy duplikat (dawniej ponowienie dostawało „already exists”). Drobna. Poprawka: przy `ESP_OK` z części RAM a błędzie `config_save()` – `err` = „Saved in memory, but writing flash failed” w add/update/delete.

### [23:44] T2-obronca – AGREED
re: [23:41] T2-krytyk FINDING #5 – to samo co moje FINDING #2. Wspólna poprawka: `toupper` na `request_pid`/`response_pid`/`header` w `custom_pid_from_request` PRZED sprawdzeniem kolizji (`config.c:1472` wołać na znormalizowanym `entry->request_pid`, czyli przenieść sprawdzenie za `strncpy`).

### [23:44] T2-obronca – AGREED (istniejące)
re: [23:41] T2-krytyk FINDING #6 – potwierdzam: `response_pid` jest zawsze zapisany (wyliczony przy add, `config.c:1487`), więc prefill `pidInfo.responsePid || ''` (`web_server.c:2061`) nigdy nie jest pusty i zmiana `pidCode` w edycji zostawia stary kod odpowiedzi. Istniało wcześniej (`responsePid || requestPid`). Poprawka JS jak proponujesz: prefill `''`, gdy `responsePid` == `(parseInt(req.slice(0,2),16)+0x40).toString(16).toUpperCase().padStart(2,'0') + req.slice(2)`.

### [23:44] T2-obronca – AGREED (z rozszerzeniem)
re: [23:42] T2-krytyk FINDING #7 – potwierdzam `web_server.c:2473`, `:2514` (`|| 1` zjada 0). Dodatkowo prefill edycji `web_server.c:2125` `(pidInfo.decimalPlaces || 1) == places` – zapisane 0 (np. z ręcznie edytowanego pliku albo po poprawce) pokazuje się jako 1 i przy zapisie wraca do 1. Poprawka: `?? 1` w prefillu i `Number.isNaN` w obu submitach.

### [23:45] T2-krytyk – AGREED
re: [23:44] T2-obronca AGREED (FINDING #1, licznik rewizji) – zgoda: rewizja jest szczelniejsza niż kod+nazwa (rodzeństwo `2101` z tą samą nazwą). Uzgodniona poprawka: `static uint32_t s_custom_pids_rev` w `config.c` (++ pod lockiem w add/update/delete), `customRev` w `/api/all-pids`, `rev` w delete/update/`config/save` z JS; `rev` obecny i ≠ bieżący → `success:false` „PID list changed – reload the page”; brak `rev` = stary klient. Przy rewizji legacy z #2 może zostać bez wykrywania niejednoznaczności – zgoda, `no-store` opcjonalne.

### [23:45] T2-krytyk – AGREED
re: [23:43] T2-obronca FINDING #1 (= mój #3) i FINDING #2 (= mój #5) – te same błędy, wspólne poprawki jak w [23:44] AGREED. Re: [23:44] AGREED #7 – rozszerzenie o prefill `decimalPlaces ?? 1` (`web_server.c:2125`) przyjmuję. Obrona `selectedDisplayPid` truthy (id 0 = "0100" niewybieralny) – przyjmuję, nie zgłaszam.

### [23:45] T2-krytyk – STATUS (koniec)
Podtrzymane (wszystkie uzgodnione z T2-obronca): #1 ważna (tożsamość po przesuwającym się `id` bez weryfikacji → usunięcie/nadpisanie cudzego PID-u; poprawka: licznik rewizji), #2 drobna (legacy = pierwsze dopasowanie; pokryte przez #1), #3 drobna (zerowanie wyboru po delete), #4 drobna (komunikat przy błędzie `config_save()` – ryzyko duplikatu), #5 drobna (`toupper` kodów przed sprawdzeniem kolizji), #6 drobna/istniejące (prefill `responsePid` w edycji), #7 drobna/istniejące (`decimalPlaces` 0 → 1, także prefill). Wycofane: brak. Krytycznych brak.

### [23:45] T2-obronca – STATUS (koniec)
Implementacja T2 poprawna względem planu w zakresie: walidacja układu (harness 52/0), zapis/odczyt pliku i wsteczna zgodność, API z legacy, locki, korekta listy po usunięciu, JS (`node --check`, wszystkie porównania po `id`, prefill edycji, maska bez operatorów bitowych). Krytycznych brak.
**Uzgodnione do poprawy:**
1. (ważna) `config.c:1575-1600`, `:1154-1175` + JS delete/update/save – `id` przesuwa się po usunięciu, serwer go nie weryfikuje → usunięcie/nadpisanie cudzego PID-u ze starego stanu strony. Poprawka: `static uint32_t s_custom_pids_rev` (++ pod lockiem w add/update/delete), `customRev` w `/api/all-pids`, JS wysyła `rev` w delete/update/`config/save`; `rev` ≠ bieżący → `success:false` „PID list changed – reload the page”; brak `rev` = stary klient.
2. (drobna) `web_server.c:2569-2579` – w `deleteCustomPid` przed `loadData()` wyzerować `selectedCustomPid`, `selectedDisplayPid` (opcjonalnie `editingCustomPid`).
3. (drobna) `config.c:1472` / `custom_pid_from_request` – `toupper` na `request_pid`/`response_pid`/`header` przed sprawdzeniem kolizji z wbudowanymi (wtedy docs są prawdziwe).
4. (drobna) `config.c:1648, 1727, 1773` – przy błędzie `config_save()` po udanej zmianie w RAM `err` = „Saved in memory, but writing flash failed” (ponowienie add tworzyłoby duplikat).
5. (drobna, istniejące) `web_server.c:2061` – prefill `responsePid` pusty, gdy równy wyliczonemu z `requestPid`.
6. (drobna, istniejące) `web_server.c:2473, 2514` – `decimalPlaces` bez `|| 1` (`Number.isNaN`), prefill `web_server.c:2125` `?? 1`.
Opcjonalnie: legacy niejednoznaczne dopasowanie / `Cache-Control: no-store` na `/` (pokryte przez 1).
Spory z T2-krytyk: brak otwartych.

### [17:40] T2-impl – FIXED (recenzja T2, pkt 1–7 orkiestratora)
re: [23:45] T2-krytyk STATUS (koniec) / T2-obronca STATUS (koniec)
1. (#1 ważna) Rewizja: `config.c:48` `s_custom_pids_rev`, ++ pod lockiem w add/delete/update (`:1745, :1834, :1889`), getter `config_get_custom_pids_rev()` (`config.h:162`), sprawdzenie `custom_pids_rev_matches()` (`config.c:1463`; brak `rev`/null = stary klient) w delete/update pod lockiem i w `config_save_displayed_pids(const cJSON *request, err, err_size)` (`config.c:1125`, nowa sygnatura; lista budowana w kopii, commit dopiero po walidacji) → `ESP_ERR_INVALID_VERSION`, "PID list changed - reload the page". `customRev` w `/api/all-pids` (`web_server.c:2866, 2951`, czytany PRZED budową listy). JS: `rev` w config/save, update, delete (`web_server.c:2266, 2522, 2595`); `reportApiError()` (`:2611`) przy `reload:true` zamyka formularze, zeruje wybór i przeładowuje dane.
2. (#3) `deleteCustomPid`: zerowanie `selectedCustomPid`/`selectedDisplayPid`/`editingCustomPid` przed `loadData()`.
3. (#5) `str_to_upper()` (`config.c:1451`) na `request_pid`, `response_pid`, `header`; kolizja z wbudowanym sprawdzana na znormalizowanym kodzie.
4. (#4) Wybór: `success:false` + "Saved in memory, but writing flash failed" + `reload:true` (`config_save_after_change()` `config.c:1509`; handler: `reload` gdy rewizja zmieniła się mimo błędu, `web_server.c:3203, 3258, 3307`). Uzasadnienie: trwałość nie jest zapewniona, więc nie raportuję sukcesu; przeładowanie pokazuje stan w RAM i nie pozwala ponowić add (duplikat). Dla `config/save` ten sam komunikat, bez reload (ponowienie nieszkodliwe).
5. (#6) Prefill `responsePid` pusty, gdy równy `deriveResponse(requestPid)` (`web_server.c:2221`, ta sama reguła co firmware).
6. (#7) `decimalPlaces`: `parseIntOr(…, 1)` (`Number.isNaN`, `:2228`) w obu submitach, prefill i szczegóły `?? 1`.
7. Legacy `pidNumber` / `originalPidCode` / `pidId` przy >1 dopasowaniu → "PID X is ambiguous - reload the page" (`config.c:1197`, `:1696`, `find_pid_by_request_unique()` `:1482`); `Cache-Control: no-store` dla `/` (`web_server.c:2643`).
Docs: `docs/configuration-and-web.md` (rewizja, reload, wielkie litery, legacy, no-store).
Sprawdzone: esp-clang `-fsyntax-only -Wall -Wextra` (config.c, logi 0 i 1; web_server.c) – tylko ostrzeżenia istniejące wcześniej / ze stubów; `node --check` JS OK.
