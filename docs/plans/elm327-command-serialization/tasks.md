# Taski: serializacja komend ELM327

Plan: `docs/plans/elm327-command-serialization.md`
Statusy: `todo` / `in progress` / `done` / `blocked`

## T1. Stub ELM327 w testach hostowych – `done`
- `test/host/test_obd2.c`: stub `elm327_send_command(const char *cmd, uint16_t len)` z poprawną sygnaturą
  (dziś ma jeden argument), rejestrujący wysłane komendy w tablicy + konfigurowalny kod powrotu.
- Helpery testowe: `sent_reset()`, `sent_count()`, `sent_at(i)`.
- Kryterium: istniejące testy przechodzą bez zmian.

## T2. Bramka „busy” w `elm327.c` – `done`
- Flaga `command_in_flight` chroniona `portMUX` (dostęp: NimBLE, timer service, taski).
- `elm327_send_command()` w stanie `READY`: zajęty → `ESP_ERR_NOT_FINISHED`; sukces zapisu → ustaw flagę.
  Nieudany zapis BLE → flaga zostaje wyzerowana.
- Zerowanie flagi: kompletna odpowiedź w `READY`, `response_timeout_callback` w `READY`,
  `elm327_disconnect()`, wejście w `INITIALIZING`.
- Inicjalizacja i smart detection zachowują się jak dotąd (bramka tylko w `READY`).
- Usunięcie `waiting_for_response` (zastąpione flagą) oraz martwych `command_queue` / `response_queue`.
- `elm327.h`: opis kodu `ESP_ERR_NOT_FINISHED` w dokumentacji `elm327_send_command()`.

## T3. Hooki zakończenia komendy – `done`
- `obd2.h`: `void obd2_on_command_complete(const char *response);`
  `void obd2_on_command_timeout(void);` `void obd2_on_link_reset(void);`
- `elm327.c`: `handle_operational_response()` woła `obd2_on_command_complete()` zamiast `obd2_parse_response()`;
  timeout w `READY` woła `obd2_on_command_timeout()`; `elm327_disconnect()` i przejście `INITIALIZING → READY`
  wołają `obd2_on_link_reset()`.

## T4. Planista żądań w `obd2.c` – `done`
- Stan: `REQ_IDLE` / `REQ_WAIT_HEADER_OK` / `REQ_WAIT_PID`, `req_index`, `req_next` (`SIZE_MAX` = brak);
  dostęp pod `portMUX` (wołany z tasków i z kontekstu NimBLE/timera).
- `esp_err_t obd2_request_pid(size_t index)`:
  - nieprawidłowy indeks → `ESP_ERR_INVALID_ARG`,
  - zajęty → `req_next = index`, `ESP_OK`,
  - wolny → start (nagłówek inny: `ATSH` + `REQ_WAIT_HEADER_OK`; inaczej PID + `REQ_WAIT_PID`).
- Zakończenia:
  - `WAIT_HEADER_OK` + odpowiedź zawierająca `OK` → zapis `current_active_header`, wysłanie PID;
  - `WAIT_HEADER_OK` + inna odpowiedź / timeout → nagłówek „nieznany” (pusty string → `ATSH` przy następnym
    żądaniu), callback błędu (`SIZE_MAX`, `"Error"`), przejście dalej;
  - `WAIT_PID` + odpowiedź → `obd2_parse_response()`; timeout → log;
  - potem `req_next` → start, inaczej `REQ_IDLE`.
- Błąd wysyłki przy starcie (`elm327_send_command` ≠ `ESP_OK`) → `REQ_IDLE`, zwrot kodu.
- `obd2_on_link_reset()`: planista → `REQ_IDLE`, `req_next` wyczyszczony, `obd2_init_header_state()`.
- Usunięte: `vTaskDelay(HEADER_RESPONSE_WAIT_MS)`, `header_change_pending`, `last_header_change_time`,
  `obd2_is_header_change_pending()`, `send_header_change_command()`, `needs_header_change()`,
  `obd2_send_pid_by_index()`, `obd2_send_pid()`, `obd2_reset_header_to_default()`, `obd2_set_header_state()`.

## T5. Testy planisty – `done`
- `test/host/test_obd2.c`: 9 testów `test_scheduler_*` (nagłówek domyślny, `ATSH` → `OK` → PID,
  odrzucony i przeterminowany `ATSH`, zajętość z nadpisaniem, timeout PID, reset łącza, błąd wysyłki,
  odrzucenia). Wynik: 143 sprawdzenia, 0 błędów (`run_tests.bat`, MSVC, bez ostrzeżeń).

## T6. Przepięcie wywołań w `main.c` – `done`
- Pętla `obd2_task`, swipe (`cycle_to_next_pid`) i tryb demo → `obd2_request_pid()`.
- Demo zachowuje `g_demo_mode.waiting_for_response` i swój timeout.
- `idf.py build` (ESP-IDF 5.4.1, env Python 3.11) – OK; zmieniony kod nie wnosi nowych ostrzeżeń.

## T7. Weryfikacja na sprzęcie / emulatorze – `blocked` (wymaga użytkownika)
- Emulator (`obd2_emulator.py`): odpytywanie PID-u Mode 01, przełączanie swipe'em w trakcie oczekiwania,
  przełączenie na PID Mode 21/22 (`ATSH7E0`) i z powrotem (`ATSH7DF`), rozłączenie i ponowne połączenie.
- Sprawdzić w logach: brak `STOPPED`, `ATSH` → `OK` przed PID, brak zawieszenia planisty po timeoucie.

## T8. Dokumentacja – `done`
- `docs/obd2-communication.md`: sekcje 2.4, 2.5, 2.6, 3.3 (diagram planisty), 4, 5, 6 pkt 4.
- `docs/modules.md`: tabela funkcji `obd2.c`.
- `CLAUDE.md`: TODO „Weryfikacja odpowiedzi OK po ATSH” → `[x]`.
- `analysis/elm327-obd2-biblioteka-2026-12-05.md`: adnotacja o realizacji.

## Podsumowanie

Zaimplementowano serializację komend ELM327 bez kolejki FIFO:

- **`elm327.c`** – flaga `command_in_flight` (pod `portMUX`): w `READY` druga komenda dostaje
  `ESP_ERR_NOT_FINISHED`. Odpowiedź (`>`) i timeout zwalniają slot i przekazują wynik do `obd2.c`.
  Timer odpowiedzi startuje przed zapisem BLE (szybka odpowiedź nie zostawia już osieroconego timera).
  Usunięte martwe kolejki i `waiting_for_response`.
- **`obd2.c`** – planista `obd2_request_pid()`: `ATSH` → czekanie na `OK` → PID; slot „następne żądanie”
  (najnowsze nadpisuje); nieudany `ATSH` oznacza nagłówek jako nieznany i zgłasza błąd do UI;
  reset nagłówka do `7DF` po `ATZ` i rozłączeniu (wcześniej brak – możliwy PID producenta bez `ATSH`).
  Usunięte `vTaskDelay(150 ms)` i nieużywane funkcje nagłówków.
- **`main.c`** – trzy miejsca wysyłki korzystają z planisty; swipe nie blokuje `display_task`.
- **Testy** – 9 nowych testów planisty, łącznie 143 sprawdzenia bez błędów; firmware się buduje.

Znane ograniczenia (poza zakresem): odpowiedź spóźniona po timeoucie może zostać przypisana do
następnej komendy; parsowanie nadal w kontekście NimBLE; brak timeoutu per komenda.
