# Plan: odpowiedzi wieloramkowe (ISO-TP) i wieloliniowe

Kontekst: `todo.md` – Kia/Hyundai pkt 1; CLAUDE.md – „Odpowiedzi wieloliniowe sklejane”.

## Problem
- `parse_based_on_state()` (`obd2.c:550`) traktuje całą odpowiedź jako jeden ciąg:
  - `\r`/`\n` zamieniane na spację tylko przy `linefeeds_enabled` – firmware wysyła `ATL0`, więc `\r`
    **zostają w środku danych** (dziś działa tylko dlatego, że jednolinijkowa odpowiedź ma `\r` na końcu).
  - Odpowiedź wieloramkowa (ATH0, ATCAF1 – ustawienia firmware'u), np. `2101`:
    ```
    03E\r0:6101FFFFFFFF\r1:FFFFFFFFFFFFFF\r2:...\r\r>
    ```
    → nie zaczyna się od `61..` (pierwsza linia to długość `03E`) → „Parse Error”. Po ręcznym
    sklejeniu prefiksy `0:`, `1:` siedziałyby w danych, a `start_byte` wskazywałby złe miejsce.
  - Kilka ECU odpowiada na `7DF` (`410C1AF8\r410C1B00`) → linie sklejone w jedne „dane”.
- Echo usuwane przez `strstr` po całym buforze (może trafić w dane, nie tylko w echo).
- `parse_tire_pressures` (`obd2.c:1702`) – martwy kod (nieużywany w tabeli), offsety zgadywane.

## Założenia
- Obsługa formatu ELM327 przy ustawieniach firmware'u: `ATH0`, `ATCAF1` (domyślne), spacje wł./wył.
- Maks. długość danych: 127 bajtów (`g_data_part[256]` hex) – wystarcza na znane bloki Kia/Hyundai
  (`2101`…`2105`, `220101`…`220105`: 0x26–0x3E). Dłuższe → błąd, nie ciche obcięcie.
- Wiele ECU (pojedyncze ramki, ATH0): bierzemy **pierwszą** poprawną linię. Bez nagłówków nie da się
  wskazać, która jest z którego ECU – PID-y producenta i tak idą z `ATSH 7E0/7E4`.
- `start_byte` liczony od pierwszego bajtu po kodzie odpowiedzi (`6101` / `620101`) – jak dziś,
  teraz poprawny dla całego bloku.
- Poza zakresem: ramki wieloramkowe z `ATH1` (ELM pokazuje wtedy bajty PCI zamiast `0:`), K-Line/KWP
  (todo pkt 5), rozdział ECU przy `ATH1`, model danych PID-u (todo pkt 2), dekodowanie TPMS (pkt 3).

## Rozwiązanie (`obd2.c`, wewnątrz `parse_based_on_state`)
1. **Podział na linie** po `\r`/`\n` niezależnie od `linefeeds_enabled`; każda linia: usunięcie `>`,
   spacji, wielkie litery, nagłówek CAN zdejmowany jak dziś (per linia). Puste linie pomijane.
2. **Klasyfikacja linii**:
   - *długość* – dokładnie 3 znaki hex (`03E`) → oczekiwana liczba bajtów,
   - *ramka* – `X:` (X = 0–F) + hex → numer sekwencji i dane,
   - *pojedyncza* – reszta; linie, które nie wyglądają na odpowiedź (`41/42/61/62..`), są ignorowane
     (echo, `SEARCHING...`) → osobny krok usuwania echa znika.
3. **Złożenie**:
   - są ramki/długość → sklejenie danych ramek w kolejności (kontrola sekwencji 0,1…F,0…), obcięcie
     do zadeklarowanej długości (wypełnienie ostatniej ramki). Brak ramki / za mało danych / przekroczony
     limit → pusty kod PID ⇒ ścieżka „Parse Error” (zamiast błędnej wartości).
   - tylko pojedyncze → pierwsza linia pasująca do wzorca odpowiedzi.
4. Wynik (ciągły hex) idzie do istniejącego kroku 6 (wydzielenie kodu i danych) bez zmian.
- Bez nowych buforów na stosie (kontekst NimBLE) – statyczne, jak `g_working_buffer`.
- Usunięcie martwego `parse_tire_pressures` (właściwe TPMS w ramach todo pkt 2/3).

## Testy hostowe (`test/host/test_obd2.c`, przez `obd2_parse_response`)
- `2101` wieloramkowy (ATS0 i ATS1) z wartością daleko za pierwszą ramką (custom PID ze `start_byte` ~40).
- `220101` wieloramkowy (kod 6-znakowy).
- Wypełnienie ostatniej ramki (`AAAA…`) obcinane do długości z `03E`.
- Brak ramki / zła kolejność / za mało danych → brak dopasowania (index `SIZE_MAX`).
- Dwa ECU: `410C0FA0\r410C1000` → wartość z pierwszej linii.
- Echo włączone (`ATE1`) – echo jako osobna linia ignorowane.
- Dotychczasowe testy (`\r\r>` na końcu, Mode 01/22, bitmapy wsparcia) bez zmian.

## Emulator (opcjonalnie, osobny projekt)
- `obd2_emulator.py` dziś odpowiada tylko pojedynczą linią. Dodanie wieloramkowej odpowiedzi dla `2101`
  w formacie ELM327 pozwoli sprawdzić całą ścieżkę BLE (fragmentacja notyfikacji + bufor `elm327.c`).

## Pliki
- `main/obd2.c` – przebudowa normalizacji w `parse_based_on_state`, usunięcie `parse_tire_pressures`
- `test/host/test_obd2.c` – nowe testy
- `docs/obd2-communication.md` – opis formatu wieloramkowego i ograniczeń
- `CLAUDE.md`, `todo.md` – aktualizacja statusu
- (opcjonalnie) `D:\projekty\mpy_rozne\obd2_emulator.py`

## Ryzyka
- Klony ELM327 z innym formatowaniem (np. bez linii długości, małe litery w `0:`) – parser akceptuje
  brak linii długości (wtedy bez obcinania), do weryfikacji na sprzęcie.
- Długie odpowiedzi to więcej notyfikacji BLE – bufor `elm327.c` (1024) wystarcza dla ~127 bajtów
  danych nawet ze spacjami; timeout 1 s do sprawdzenia na aucie.
