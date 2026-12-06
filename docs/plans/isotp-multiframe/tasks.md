# Taski: odpowiedzi wieloramkowe (ISO-TP) i wieloliniowe

Plan: `docs/plans/isotp-multiframe.md`
Statusy: `todo` / `in progress` / `done` / `blocked`

## T1. Testy odtwarzające problem – `done`
- `test/host/test_obd2.c`: helper budujący surową odpowiedź wieloramkową (linia długości + ramki `X:`),
  wariant ze spacjami (`ATS1`) i bez (`ATS0`).
- Nowe testy (na tym etapie oczekiwanie: **nie przechodzą**):
  - `2101` wieloramkowy – custom PID (`2101`/`6101`, nagłówek `7E0`) ze `start_byte` w 3. ramce (~20)
    i drugi ze `start_byte` ~40,
  - `220101` wieloramkowy (kod 6-znakowy `620101`),
  - wypełnienie ostatniej ramki (`AA…`) za zadeklarowaną długością – PID czytający zza długości → `ERR`,
  - brak ramki / zła kolejność / za mało danych → `last_cb_index == SIZE_MAX`,
  - dwa ECU: `410C0FA0\r410C1000\r\r>` → `1000` (pierwsza linia),
  - echo (`ATE1`): `010C\r410C0FA0\r\r>` → `1000`.
- Kryterium: dotychczasowe testy przechodzą, nowe pokazują błędy obecnego parsera.

## T2. Podział na linie i normalizacja – `done`
- `parse_based_on_state()` (`obd2.c`): kroki 1–5 zastąpione przetwarzaniem per linia:
  podział po `\r`/`\n` (niezależnie od `linefeeds_enabled`), usunięcie `>` i spacji, wielkie litery,
  zdjęcie nagłówka CAN (dotychczasowa logika `7E0–7EF`/`7DF`, wydzielona do funkcji per linia).
- Linie przetwarzane w miejscu w nowym statycznym `g_line_buffer[512]` (zastępuje usunięty statyczny
  `no_spaces[512]`), wynik w `g_working_buffer` – bez nowych buforów na stosie.
- Usunięcie kroku echa opartego na `strstr` (zastępuje go klasyfikacja w T3).

## T3. Klasyfikacja i składanie ramek – `done`
- Klasyfikacja linii: *długość* (dokładnie 3 hex), *ramka* (`[0-9A-F]:` + hex), *pojedyncza*.
- Ramki: sklejenie w kolejności z kontrolą sekwencji (0,1…F,0…), obcięcie do zadeklarowanej długości;
  brak linii długości → bez obcinania (tolerancja dla klonów).
- Błędy (luka w sekwencji, mniej danych niż długość, dane > 127 bajtów, ramka bez linii startowej
  `0:`) → pusty kod PID ⇒ istniejąca ścieżka „Parse Error”; log `LOG_W` z przyczyną.
- Tylko linie pojedyncze → pierwsza pasująca do wzorca `41/42/61/62` (pozostałe: echo, `SEARCHING...`,
  odpowiedzi kolejnych ECU – ignorowane, log przy `OBD2_VERBOSE_LOGS == 2`).
- Wynik jako ciągły hex do istniejącego kroku 6 (wydzielenie kodu i danych) – bez zmian w kroku 6.
- Kryterium: wszystkie testy z T1 i dotychczasowe przechodzą (`run_tests.bat`, bez ostrzeżeń MSVC).

## T4. Usunięcie `parse_tire_pressures` – `done`
- Martwa funkcja w `obd2.c` (brak użycia w tabeli i deklaracji w nagłówkach).

## T5. Build firmware – `done`
- `idf.py build` (ESP-IDF 5.4.1, env `idf5.4_py3.11_env`) – OK. Ostrzeżenia w `obd2.c`
  (`state_changed`, 2× `parse_duration`) dotyczą niezmienionego kodu – nowych brak.

## T6. Emulator: odpowiedź wieloramkowa – `done`
- `obd2_emulator.py`: `BLOCK_PIDS` (`2101` → `6101`, `220101` → `620101`, po 62 bajty = 9 ramek),
  `_encode_block()` (RPM na bajtach 20–21, temp. płynu na 45, napięcie na 56–57, reszta = własne
  przesunięcie), `format_multiframe()` – format ELM327 dla `ATH0` (`03E`, `0:…`) i `ATH1` (PCI `10 3E`,
  `21`…), z obsługą `ATS0/ATS1`, `ATL0/ATL1` i echa. Odpowiada niezależnie od nagłówka.
- Sprawdzone w CPython (stuby modułów MicroPython): wygenerowane odpowiedzi `ATS0` i `ATS1` wpięte jako
  test `test_multiframe_emulator_capture` – parser firmware'u odczytuje RPM 800 i napięcie 1260.

## T7. Weryfikacja na emulatorze / aucie – `todo` (wymaga użytkownika)
- Emulator: wgrać nowy `obd2_emulator.py`, w web UI dodać własny PID: żądanie `2101`, nagłówek `7E0`,
  2 bajty, `start_byte` 20, skala 1 → RPM zgodne z sinusoidą emulatora; drugi: `220101`, `start_byte`
  56, skala 0.01 → ~12.6 V. W logach brak „Parse Error” / „Multi-frame answer rejected”.
- Auto (Kia/Hyundai): `2101`/`220101` – zrzut surowej odpowiedzi z loggera (`raw_response`) do
  porównania z testami.

## T8. Dokumentacja – `done`
- `docs/obd2-communication.md`: format odpowiedzi wieloramkowej, wybór pierwszego ECU, limit 127 B,
  znaczenie `start_byte` dla bloków; aktualizacja sekcji 6 (znane ograniczenia).
- `docs/modules.md`: jeśli zmienią się funkcje `obd2.c`.
- `CLAUDE.md`: „Odpowiedzi wieloliniowe sklejane” → `[x]` (z zastrzeżeniem ATH1).
- `todo.md`: pkt 1 – status.
- Zrobione: `docs/obd2-communication.md` (3.4 krok 3, nowa 3.4.1, 3.6, sekcja 6 pkt 7),
  `docs/modules.md`, `CLAUDE.md` (TODO + opis emulatora), `todo.md`.

## Podsumowanie

Parser odpowiedzi obsługuje odpowiedzi wieloliniowe i wieloramkowe (ISO-TP):

- **`obd2.c`** – kroki 1–5 `parse_based_on_state()` zastąpione przez `assemble_response()`: podział na
  linie po `\r`/`\n` (wcześniej przy `ATL0` znaki `\r` zostawały w danych), normalizacja i zdjęcie
  nagłówka CAN per linia, klasyfikacja (długość / ramka `N:` / pojedyncza). Ramki składane z kontrolą
  sekwencji i obcinane do zadeklarowanej długości; uszkodzona odpowiedź → „Parse Error” zamiast wartości
  z przesuniętych bajtów. Przy kilku ECU liczy się pierwsza poprawna linia; echo i `SEARCHING...` są
  pomijane bez zgadywania przez `strstr`. Limit 127 bajtów (`OBD2_MAX_MESSAGE_BYTES`). Bufor
  `g_line_buffer` zastąpił statyczny `no_spaces` – zużycie RAM bez zmian. Usunięte martwe
  `parse_tire_pressures`.
- **Testy** – 7 nowych testów (Mode 21/22, `ATS0/ATS1`, wypełnienie, zawijanie numerów ramek, 5 rodzajów
  odrzuceń, odpowiedzi z emulatora, wiele ECU / echo / `SEARCHING`): 174 sprawdzenia, 0 błędów.
- **Emulator** – bloki `2101`/`220101` w formacie wieloramkowym ELM327.
- Firmware się buduje.

Poza zakresem: wieloramkowe przy `ATH1`, K-Line/KWP2000, rozróżnianie ECU, model danych PID-u
(todo pkt 2). Do zrobienia przez użytkownika: T7.
