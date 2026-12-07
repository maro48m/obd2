# Taski: adresy ECU spoza 7E0–7E7 (todo pkt 4)

Plan: `docs/plans/ecu-addresses.md`
Statusy: `todo` / `in progress` / `done` / `blocked`

## T1. Filtr odbioru w planiście (`obd2.c`) – `done`
- Funkcja wyznaczająca filtr dla nagłówka: `7DF`/`7E0`–`7E7` → domyślny (`""`), inny 11-bit → nagłówek + 8
  (3 znaki hex; `7F8`–`7FF` → poza zakresem, błąd).
- Stan `current_rx_filter` obok `current_active_header` (pod `req_mux`): `"default"` po `ATZ`/rozłączeniu
  (`obd2_init_header_state()`), nieznany po błędzie/timeoucie `ATCRA`.
- Nowy stan `REQ_WAIT_FILTER_OK`: po `OK` na `ATSH` (lub bez `ATSH`, gdy nagłówek ten sam, a filtr inny)
  wysłać `ATCRA<id>` albo `ATCRA` (przywrócenie domyślnego), czekać na `OK`, potem PID.
- Błąd/timeout `ATCRA` – jak przy `ATSH`: callback błędu (`SIZE_MAX`), filtr nieznany, PID nie wychodzi.
- `obd2_on_command_timeout()`, `obd2_on_link_reset()` – obsłużyć nowy stan.

## T2. `strip_can_header()` dla dowolnego 11-bit ID – `done`
- Przy `ATH1` zdejmować nagłówek z każdego ID `000`–`7FF` (dziś tylko `7DF`, `7E0`–`7EF`). Uważać, żeby nie
  zdjąć 5 znaków z linii bez nagłówka (linia z ID ma długość parzystą + 5, ramki `0:` itd. – sprawdzić
  istniejące testy `ATH1`).

## T3. Walidacja nagłówka własnego PID-u – `done`
- `config.c` (dodanie/edycja): nagłówek pusty albo dokładnie 3 znaki hex, wartość ≤ `7FF`; inaczej błąd
  walidacji z czytelnym komunikatem. Wczytanie starego pliku z nieprawidłowym nagłówkiem – log + wpis
  zostaje (planista odrzuci żądanie jak dziś).
- `web_server.c`: pole nagłówka `pattern="[0-9A-Fa-f]{3}"`, `maxlength="3"`, placeholder „np. 7E0, 7C6”
  (formularz dodawania i edycji).

## T4. Testy hostowe – `done` (697 sprawdzeń, 0 błędów)
- `7C6`: `ATSH7C6` → `OK` → `ATCRA7CE` → `OK` → PID.
- Powrót na `7E0`: `ATSH7E0` → `ATCRA` → PID; na `7DF` analogicznie.
- `7E4`: bez `ATCRA`. Ten sam nagłówek `7C6` drugi raz: bez `ATSH` i `ATCRA`.
- Błąd i timeout `ATCRA`: PID nie wychodzi, callback błędu, następne żądanie ponawia `ATCRA`.
- Reset łącza: filtr domyślny, brak `ATCRA` dla `7DF`.
- `ATH1`: odpowiedź z `7CE` parsowana poprawnie (T2).
- Wyznaczanie filtra (`7C6`→`7CE`, `7A0`→`7A8`, `7E4`→domyślny, `7DF`→domyślny).

## T5. Emulator – `done`
- `D:\projekty\mpy_rozne\obd2_emulator.py`: obsługa `ATCRA<id>` / `ATCRA` (reset także po `ATZ`/`ATD`).
- ID odpowiedzi = nagłówek + 8 dla każdego 11-bit nagłówka; odpowiedź z ID spoza `7E8`–`7EF` tylko gdy filtr
  = to ID, inaczej `NO DATA` (rygorystyczny klon).
- Blok zegarów `22B002` na `7C6` (przebieg narastający, 3 bajty) – układ opisany w komentarzu.

## T6. Szablon zegarów (warunkowo) – `done` (pominięty – brak źródła układu bajtów)
- Poszukać udokumentowanego źródła `22B002`/`7C6` (przebieg) dla Kia/Hyundai. Jest → szablon w
  `PID_TEMPLATES` ze źródłem. Brak → pominąć (tylko emulator), odnotować w podsumowaniu.

## T7. Dokumentacja – `done`
- `docs/obd2-communication.md`: planista (`ATSH` → `ATCRA` → PID), filtr odbioru, Flow Control do
  weryfikacji.
- `docs/configuration-and-web.md`: format nagłówka (3 znaki hex).
- `CLAUDE.md` (emulator, nagłówki), `todo.md` pkt 4.

## T8. Integracja – `done`
- `run_tests.bat` (0 błędów), `idf.py build` (bez nowych ostrzeżeń), `node --check` dla JS strony.

## T9. Weryfikacja ręczna – `todo` (wymaga użytkownika)
- Emulator: PID na `7C6` działa, przełączanie `7C6` ↔ `7DF` ↔ `7E4` bez utraty odpowiedzi.
- Ceed: odczyt z `7C6`/`7A0` (o ile auto odpowiada) – raw w loggerze; odpowiedzi wieloramkowe (Flow Control).

## Podsumowanie

- **Planista (`obd2.c`)** – nowy stan `REQ_WAIT_FILTER_OK` i śledzony `current_rx_filter` (`""` domyślny,
  `"7CE"` itd., `"?"` nieznany). Sekwencja: `ATSH` (przy zmianie nagłówka) → `ATCRA<id>`/`ATCRA` (przy
  zmianie filtra) → PID, każda komenda po `OK`. Błąd/timeout `ATCRA` → callback `"Error"`, filtr nieznany,
  następne żądanie ponawia tylko `ATCRA`. Reset łącza przywraca nagłówek `7DF` i filtr domyślny.
- **`obd2_rx_filter_for_header()`** (`obd2.h`) – walidacja nagłówka (3 znaki hex, `000`–`7F7`) i filtr:
  `7DF`/`7E0`–`7E7` → domyślny, inne → nagłówek + 8. Nagłówek nieprawidłowy (np. 29-bit) → planista zwraca
  `ESP_ERR_INVALID_ARG`, nic nie wysyła. Odstępstwo od T3: górna granica to `7F7`, nie `7FF` (nagłówek + 8
  musi zostać 11-bitowy).
- **Parser** – przy `ATH1` zdejmowany nagłówek dowolnego 11-bit ID (pierwsze 5 znaków hex); przy `ATH0`
  dalej tylko `7DF`/`7E0`–`7EF`, żeby nie uciąć zwykłej odpowiedzi.
- **Konfiguracja / www** – API odrzuca nieprawidłowy nagłówek czytelnym komunikatem; plik z takim
  nagłówkiem wczytuje się z ostrzeżeniem. Pole nagłówka w formularzach: `pattern="[0-9A-Fa-f]{3}"`,
  `maxlength="3"`, podpowiedź „odpowiedź z ID + 8”.
- **Testy** – wyznaczanie filtra (w tym błędne nagłówki), sekwencje planisty `7C6` / powrót na `7E0` i
  `7DF` / `7E4` bez `ATCRA`, błąd i timeout `ATCRA`, reset łącza, odrzucenie nagłówka 29-bit, parsowanie
  przy `ATH1` z `7CE`. `run_tests.bat`: 697 sprawdzeń, 0 błędów.
- **Emulator** – `ATCRA<id>`/`ATCRA` (reset po `ATZ`/`ATD`), ID odpowiedzi = nagłówek + 8, odpowiedź spoza
  `7E8`–`7EF` tylko przy pasującym filtrze (inaczej `NO DATA`). Blok `22B002` po `ATSH7C6`: 15 bajtów
  (3 ramki), przebieg 24-bit na `start_byte` 8–10 (od 123456 km, +1 km co 36 s). Sprawdzone na CPython
  ze stubami MicroPython.
- **T6** – szablon zegarów pominięty: układ bajtów przebiegu w `22B002` nie jest jasno udokumentowany
  (jedynie arkusz społeczności z odesłaniem do kodu OVMS). Przykład tylko w emulatorze.
- **Dokumentacja** – `docs/obd2-communication.md` (diagram planisty, filtr odbioru, Flow Control do
  weryfikacji, przykład `7C6`), `docs/configuration-and-web.md` (format nagłówka), `docs/modules.md`,
  `CLAUDE.md`, `todo.md` pkt 4.
- **Weryfikacja** – `idf.py build` OK bez nowych ostrzeżeń, JS strony `node --check` OK.
