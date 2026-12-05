# Plan: serializacja komend ELM327 (jedna komenda w toku)

Kontekst: `analysis/elm327-obd2-biblioteka-2026-12-05.md`, punkty 1, 2 i 4.

## Problem
- Po przejściu w `READY` nic nie blokuje wysyłki: `elm327_send_command()` jest wołane bezpośrednio z
  `obd2_task` (`main.c:1203`), swipe (`main.c:374`, kontekst LVGL/`display_task`) i trybu demo (`main.c:925`).
  Nowa komenda w trakcie poprzedniej → ELM327 przerywa ją (`STOPPED`).
- `waiting_for_response` w `elm327.c` jest ustawiane, ale nic go nie sprawdza.
- `ATSH` wysyłane bez czekania na `OK`: `vTaskDelay(150 ms)` w `send_header_change_command()`, przy
  swipe blokuje to `display_task`.
- `current_active_header` nie jest resetowany przy (re)połączeniu – `obd2_init_header_state()` nie jest
  nigdzie wołane. Po `ATZ` adapter ma nagłówek domyślny, a firmware może myśleć, że ma `7E0`
  → PID producenta wysłany bez `ATSH`.
- `command_queue` / `response_queue` w `elm327.c` – tworzone, nigdy nie używane.

## Założenia
- Bez kolejki FIFO: jedna komenda w toku + jeden slot „następne żądanie” (najnowsze nadpisuje).
- Zmiana nagłówka jest krokiem żądania PID: `ATSH` → czekaj na `OK` → PID → czekaj na `>`.
- Inicjalizacja (`init_commands[]` + `validation_step`) bez zmian.
- Poza zakresem (osobne zadania): parsowanie poza kontekstem NimBLE, timeout per komenda / `SEARCHING...`,
  odpowiedzi wieloliniowe, kolejka FIFO dla wielu PID-ów na ekranie.

## Rozwiązanie

### `elm327.c` – bramka „busy”
- `elm327_send_command()` w stanie `READY` zwraca `ESP_ERR_NOT_FINISHED`, gdy komenda jest w toku
  (odróżnialne od `ESP_ERR_INVALID_STATE` = brak połączenia). Flaga chroniona sekcją krytyczną (`portMUX`) – dostęp z NimBLE,
  timera i tasków.
- Zakończenie komendy w `READY` (odpowiedź z `>` albo `response_timer`) zeruje flagę i woła nowy hook
  z `obd2.c`: `obd2_on_command_complete(const char *response)` / `obd2_on_command_timeout(void)`.
  Dzisiejsze `handle_operational_response()` → `obd2_parse_response()` przechodzi do tego hooka.
- Reset flagi przy `elm327_disconnect()` i wejściu w `INITIALIZING`.
- Usunięcie martwych `command_queue` / `response_queue`.

### `obd2.c` – planista żądań
- Stan: `IDLE` / `WAIT_HEADER_OK` / `WAIT_PID`, bieżący indeks PID, slot `pending_index` (`SIZE_MAX` = brak).
- `obd2_request_pid(index)` (nowe API, zastępuje wywołania `obd2_send_pid_by_index` z `main.c`):
  - `IDLE` → start: jeśli nagłówek inny – wyślij `ATSH`, stan `WAIT_HEADER_OK`; inaczej wyślij PID, `WAIT_PID`.
  - zajęty → `pending_index = index` (nadpisuje poprzedni), powrót bez blokowania.
- Zakończenie:
  - `WAIT_HEADER_OK` + `OK` → `current_active_header` = nowy, wyślij PID.
  - `WAIT_HEADER_OK` + błąd/timeout → nagłówek „nieznany” (wymusi `ATSH` następnym razem), callback błędu, dalej.
  - `WAIT_PID` → `obd2_parse_response()` jak dziś (timeout: tylko log/licznik).
  - Potem: jeśli `pending_index` ustawiony → start tego żądania, inaczej `IDLE`.
- Usunięcie `vTaskDelay(HEADER_RESPONSE_WAIT_MS)` i `header_change_pending`.
- Reset stanu planisty i nagłówka (`obd2_init_header_state()`) przy przejściu ELM327 w `READY` i przy rozłączeniu.

### `main.c`
- Pętla `obd2_task`, swipe i tryb demo wołają `obd2_request_pid()`.
- Swipe przestaje blokować `display_task` (brak `vTaskDelay` w ścieżce).
- Tryb demo: zachowuje własną logikę `waiting_for_response`, ale żądania idą przez planistę.

### Testy hostowe (`test/host`)
- Planista testowany ze stubem `elm327_send_command()` (rejestracja wysłanych komend):
  zajęty → nadpisanie `pending`; `ATSH` → `OK` → PID; błąd `ATSH` → nagłówek nieznany;
  timeout → przejście do `pending`; reset po rozłączeniu.

## Pliki
- `main/elm327.c`, `main/elm327.h` – bramka busy, hooki zakończenia, usunięcie kolejek
- `main/obd2.c`, `main/obd2.h` – planista, `obd2_request_pid()`, przebudowa zmiany nagłówka
- `main/main.c` – 3 miejsca wywołań
- `test/host/test_obd2.c` (+ stub) – nowe testy
- `docs/obd2-communication.md`, `CLAUDE.md` – aktualizacja opisu i listy TODO

## Ryzyka
- Adaptery, które po `ATSH` nie odsyłają `OK` z `>` (klony) – timeout 1 s, potem nagłówek „nieznany”
  i ponowna próba; do sprawdzenia na sprzęcie i emulatorze.
- Kolejność zdarzeń: spóźniona odpowiedź po timeoucie może trafić do następnej komendy – bez zmian
  względem dziś; rozwiązanie w osobnym zadaniu (timeout per komenda).
