# Taski: model danych PID-u (B2)

Plan: `docs/plans/pid-data-model.md`
Tablica dyskusji agentów: `docs/plans/pid-data-model/board.md`
Statusy: `todo` / `in progress` / `done` / `blocked`

Realizacja przez równoległych subagentów (na prośbę użytkownika). Pliki są rozdzielone między zadania
implementacyjne, żeby agenci nie edytowali tych samych plików jednocześnie.

## T0. Weryfikacja założeń planu – `done`
- `T0-obronca` / `T0-krytyk`: 10 zarzutów, wszystkie uznane; plan poprawiony (tożsamość po `id`,
  `start_byte` dla własnych PID-ów, bufory parsera w callbacku, aktywny PID w `main.c`, logger,
  maska w JSON, walidacja maski, tabela `, false, 0`, `"ERR"` w `transform_pid_value`).

## T1. Rdzeń: pola, przeliczenie, wiele wartości z odpowiedzi – `done` (recenzja: 5 drobnych poprawek wprowadzonych, 283 sprawdzenia / 0 błędów)
- Pliki: `main/types.h`, `main/obd2.c`, `main/obd2.h`, `test/host/test_obd2.c`
- Zakres: plan, sekcja „T1 – rdzeń”.

## T2. Konfiguracja i web – `done` (recenzja: 1 ważna + 6 drobnych poprawek wprowadzonych)
- Pliki: `main/config.c`, `main/config.h`, `main/web_server.c`, `docs/configuration-and-web.md`
- Zakres: plan, sekcja „T2 – konfiguracja i web”.

## T3. `main.c`, logger i emulator – `done` (recenzja: 4 drobne poprawki wprowadzone)
- Pliki: `main/main.c`, `main/logger.c`, `main/logger.h`, `D:\projekty\mpy_rozne\obd2_emulator.py`
- Zakres: plan, sekcja „T3”.

## T4. Weryfikacja kodu – `done`
- Po 2 agentów (obrońca / krytyk) na T1, T2, T3; wszystkie zarzuty uzgodnione, brak otwartych sporów,
  krytycznych błędów brak; poprawki wprowadzone przez implementatorów (wpisy `FIXED` na tablicy).

## T5. Integracja – `done`
- `run_tests.bat`: 283 sprawdzenia, 0 błędów. `idf.py build` (ESP-IDF 5.4.1) – OK, brak nowych ostrzeżeń.
- Dokumentacja: `docs/obd2-communication.md`, `docs/modules.md`, `docs/configuration-and-web.md`,
  `CLAUDE.md`, `todo.md` (pkt 2).

## T6. Weryfikacja ręczna – `todo` (wymaga użytkownika)
- Strona www: dwa własne PID-y `2101` z różnym `startByte` na liście wyświetlania; edycja jednego bez
  wpływu na drugi; usunięcie PID-u wcześniej na liście; komunikaty błędów (maska `0x0A`, `0x100` przy
  1 bajcie, signed z `0x08`, `startByte` 126 przy 2 bajtach); maska `0x80000000` po restarcie; druga
  karta przeglądarki → „PID list changed – reload the page”.
- Emulator (nowy `obd2_emulator.py`): request `2101`, header `7E0`: prąd `startByte` 30, 2 B, signed,
  skala 0.1 (±50 A); A/C `startByte` 40, 1 B, maska `0x08`, 0 miejsc po przecinku (0/1).

## Podsumowanie

Własne PID-y obsługują bloki producenta (Kia/Hyundai `2101`, `220101`):

- **Rdzeń (`obd2.c`, `types.h`)** – `pid_info_t` ma `is_signed` i `bit_mask`; `transform_pid_value()`:
  1–4 bajty, maska (ciągła, przycinana do szerokości danych), uzupełnienie do dwóch w szerokości pola,
  obliczenia w `double`, walidacja hex, `"ERR"` w każdej ścieżce błędu, bez „-0”. Parser kopiuje kod
  i dane przed pętlą i woła callback dla każdego pasującego wpisu; sam czyści swoje bufory.
- **Konfiguracja i web (`config.c`, `web_server.c`)** – własny PID ma `start_byte`, `is_signed`,
  `bit_mask` (JSON + API + formularz z prefill); wspólna walidacja układu; tożsamość po `id` (kilka
  własnych PID-ów z tym samym kodem żądania); rewizja listy (`customRev`/`rev`) chroni przed operacją na
  nieaktualnych indeksach; kolizje z wbudowanymi (żądanie i odpowiedź, bez rozróżniania wielkości liter)
  odrzucane; poprawiona korekta listy wyświetlania po usunięciu; przy okazji naprawione: pusty
  `responsePid` z formularza, 0 miejsc po przecinku, nieaktualny kod odpowiedzi przy edycji.
- **`main.c`, logger** – ekran tylko dla aktywnego PID-u (`s_active_pid_table_index`), logger dla
  wszystkich wartości; `cleanup_memory()` poza kontekstem NimBLE; wiersz CSV z długim raw obcinany
  zamiast odrzucany.
- **Emulator** – prąd int16 ze znakiem (bajty 30–31) i flagi bitowe (bajt 40) w bloku `2101`.
- **Proces** – T0 (2 agentów) poprawił plan przed implementacją (10 zarzutów, m.in. brak `start_byte`
  i tożsamość po `request_pid`, które blokowały cel); 3 implementatorów równolegle; 6 recenzentów
  (16 uzgodnionych poprawek, 0 krytycznych). Przebieg: `board.md`.

Zmiany zachowania: odpowiedź „w locie” po swipe nie trafia na ekran; zaokrąglenie wartości dokładnie
na granicy .5 może się różnić od wersji `float` (np. 25 × 0.1 → „3” zamiast „2”).
Poza zakresem: little-endian, etykiety tekstowe bitów, cache bloku, tabela wbudowanych PID-ów Kia (pkt 3).
