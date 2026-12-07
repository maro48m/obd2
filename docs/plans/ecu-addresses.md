# Plan: adresy ECU spoza 7E0–7E7 (todo pkt 4)

## Stan obecny
- Planista żądań (`obd2.c`, `obd2_request_pid()`) wysyła `ATSH<nagłówek>` przy zmianie nagłówka, czeka na `OK`,
  potem PID. Śledzi tylko nagłówek nadawczy (`current_active_header`).
- Filtra odbioru nie ustawia nikt: brak `ATCRA`, inicjalizacja to `ATZ ATE0 ATL0 ATS0 ATH0 ATSP0`.
- Przy `ATH0` parser nie widzi ID odpowiedzi – `strip_can_header()` (tylko `7DF`, `7E0`–`7EF`) ma znaczenie
  wyłącznie przy `ATH1`.
- Emulator odpowiada na każdym nagłówku (ID odpowiedzi = żądanie + 8 tylko dla `7E0`–`7E7`, inaczej `7E8`).

## Problem
- `7E2`/`7E4` (napęd hybrydowy, BMS): odpowiedź `7EA`/`7EC` mieści się w domyślnym zakresie odbioru ELM327
  (`7E8`–`7EF`) – samo `ATSH` wystarcza. Działa już dziś (szablony EV).
- Zegary `7C6`→`7CE`, BCM `7A0`→`7A8`, inne moduły Kia/Hyundai (`7D4`→`7DC`, `770`→`778`): odpowiedź spoza
  `7E8`–`7EF`. Czy adapter ją przepuści bez `ATCRA`, zależy od wersji/klona ELM327 – część zwraca `NO DATA`.
- Ramka Flow Control przy odpowiedziach wieloramkowych: ELM327 w trybie domyślnym (`ATFCSM0`) wysyła ją na
  ID odpowiedzi − 8 (`7CE` → `7C6`), czyli zgodnie z konwencją Kia/Hyundai. Bez zmian, do sprawdzenia na sprzęcie.

## Rozwiązanie
1. **Filtr odbioru w planiście** – przy nagłówku 11-bit spoza `7DF`/`7E0`–`7E7` po `ATSH` wysłać
   `ATCRA<nagłówek+8>` (np. `ATCRA7CE`), czekać na `OK`, potem PID. Przy powrocie na `7DF`/`7E0`–`7E7` wysłać
   `ATCRA` bez argumentu (przywraca domyślny filtr). Śledzić stan filtra tak jak nagłówek (reset po
   `ATZ`/rozłączeniu, nieznany po błędzie → wymuszenie ponownego ustawienia).
2. **Walidacja nagłówka** (`config.c`, strona www) – nagłówek własnego PID-u: puste albo dokładnie 3 znaki
   hex (11-bit). Dziś pole przyjmuje do 8 znaków; nagłówki 29-bit wymagają innego protokołu (`ATSP7`) – poza
   zakresem (pkt 5).
3. **`strip_can_header()`** – przyjmować dowolne 11-bit ID (`000`–`7FF`), żeby `ATH1` nie psuł odpowiedzi z
   `7CE`/`7A8`. Drobna poprawka spójności.
4. **Emulator** – tryb „rygorystyczny klon”: odpowiedź z ID spoza `7E8`–`7EF` tylko po `ATCRA` z tym ID
   (inaczej `NO DATA`). Przykładowy blok zegarów `22B002` na `7C6` (przebieg, 3 bajty) do testu.
5. **Testy hostowe** – sekwencje planisty: `ATSH7C6` → `ATCRA7CE` → PID; powrót na `7E0` → `ATSH7E0` →
   `ATCRA` → PID; błąd/timeout `ATCRA`; brak `ATCRA` dla `7E4`; reset po rozłączeniu.
6. **Dokumentacja** – `docs/obd2-communication.md` (planista, filtr), `docs/configuration-and-web.md`
   (format nagłówka), `CLAUDE.md`, `todo.md` pkt 4.

## Decyzje (2026-12-07)
- **Adres odbioru**: automatycznie nagłówek + 8, bez nowego pola.
- **Kiedy `ATCRA`**: tylko dla nagłówków spoza `7DF`/`7E0`–`7E7`.
- **Szablon zegarów** (`7C6`/`22B002`) na stronie www – tylko z udokumentowanym źródłem; inaczej tylko
  w emulatorze.

## Poza zakresem
- Nagłówki 29-bit, `ATSP6`/K-Line (pkt 5).
- Ręczne `ATFCSH`/`ATFCSD` (Flow Control) – dopiero gdy weryfikacja na aucie pokaże potrzebę.

## Weryfikacja
- `run_tests.bat`, `idf.py build`.
- Emulator: PID na `7C6` działa tylko z `ATCRA`; przejście `7C6` ↔ `7DF` ↔ `7E4` bez utraty odpowiedzi.
- Ceed: odczyt bloku z `7C6`/`7A0` (o ile auto odpowiada) – raw w loggerze.
