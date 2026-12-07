* dokończyć stronę bar, gauge i num - wszystkie muszą być spójne kolorystycznie

## Kia / Hyundai – kompatybilność (2026-12-06)

Proponowana kolejność: 1 → 2 → 3 (weryfikacja na aucie), reszta wg potrzeb.

1. ~~**Odpowiedzi wieloramkowe (ISO-TP) – blokujące**~~ **Zrobione (2026-12-06)** poza weryfikacją na
   emulatorze/aucie – `docs/plans/isotp-multiframe/tasks.md` (T7). `parse_tire_pressures` usunięte
   (martwy kod); TPMS do zrobienia w ramach pkt 2/3.
   - `2101` / `220101` zwracają blok kilkudziesięciu bajtów w wielu ramkach (`03E`, `0:…`, `1:…`).
   - Parser (`obd2.c` ~575–660) tylko usuwa CR/LF i skleja tekst – długość `03E` i prefiksy `0:`, `1:`
     zostają w danych, `start_byte` wskazuje złe miejsce poza pierwszą ramką (realnie dostępne tylko
     4 bajty danych).
   - Zależy od tego `parse_tire_pressures` (sam kod oznaczony jako „simplified”).
   - Do zrobienia: podział odpowiedzi na linie i złożenie ramek w jeden ciąg bajtów przed parsowaniem.

2. ~~**Model danych PID-u za ubogi na bloki producenta**~~ **Zrobione (2026-12-07)** – `is_signed`,
   `bit_mask`, `data_bytes` 1–4, kilka wartości z jednej odpowiedzi, `start_byte` i tożsamość po `id`
   dla własnych PID-ów; `docs/plans/pid-data-model/tasks.md`. Do sprawdzenia ręcznie: strona www, emulator.
   (`pid_info_t`, `types.h`)
   - `data_bytes` tylko 1/2/4, brak wartości ze znakiem (np. prąd baterii BMS – int16).
   - Brak masek bitowych (stany typu sprężarka A/C wł./wył.).
   - Jedno żądanie = jedna wartość – kilka parametrów z tego samego bloku to kilka odczytów całego bloku.

3. ~~**Wbudowane PID-y Kia niezweryfikowane**~~ **Zrobione (2026-12-07)**: 11 wpisów usuniętych (tabela =
   165 PID-ów trybu 01) z migracją indeksów listy wyświetlania. Na stronie www są szablony EV Kona/Niro
   (BMS `7E4`, źródło JejuSoul). Szczegóły w `docs/plans/kia-builtin-pids/tasks.md`. Do sprawdzenia ręcznie:
   migracja na Ceedzie, szablony na emulatorze.
   - **Ceed 1.4 benzyna** – nie ma publicznej listy PID-ów silnika. Trzeba je ustalić na aucie:
     1. Dodać własny PID `2101` (nagłówek `7E0`, 1 bajt, `startByte` 0) i włączyć logger.
     2. W `raw_response` w CSV jest cały blok. Porównać bajty przy zmianie warunków (bieg jałowy/gaz,
        zimny/ciepły silnik).
     3. Dla zidentyfikowanych pól dodać własne PID-y z odpowiednim `startByte`.
     4. To samo dla `2102`…`2105`.
     5. Opisane pola można dopisać jako szablon `PID_TEMPLATES`.

4. ~~**Adresy ECU spoza 7E0–7E7**~~ **Zrobione (2026-12-07)**: dla nagłówków spoza `7DF`/`7E0`–`7E7`
   planista po `ATSH` ustawia filtr odbioru `ATCRA<nagłówek+8>` (`7C6` → `7CE`), przy powrocie `ATCRA`.
   Nagłówek własnego PID-u tylko 11-bit (3 znaki hex). Emulator: rygorystyczny filtr + blok zegarów
   `22B002` na `7C6`. Szczegóły w `docs/plans/ecu-addresses/tasks.md`. Do sprawdzenia ręcznie: emulator,
   na aucie `7C6`/`7A0` i odpowiedzi wieloramkowe (Flow Control).
   - BMS (`7E4`) i sterownik hybrydy/napędu elektrycznego (`7E2`) – samo `ATSH` wystarcza (bez `ATCRA`).

5. **Protokół i czasy**
   - Kia/Hyundai od ~2008 (UE): CAN 11-bit 500k – `ATSP6` zamiast `ATSP0` pomija wyszukiwanie
     protokołu (powiązane z zadaniem ręcznego wyboru protokołu w CLAUDE.md).
   - Starsze modele (głównie diesle sprzed ~2008): KWP2000 po K-Line (`ATSP5`) – nagłówek 3-bajtowy
     (np. `ATSH8110F1`), PID-y z nagłówkiem `7E0` tam nie działają.
   - Timeout 1 s zwykle wystarcza dla CAN, ale pierwsze zapytanie po `ATSP0` może go przekroczyć
     (wyszukiwanie protokołu).

6. **Weryfikacja na sprzęcie (T7, `docs/plans/elm327-command-serialization/tasks.md`)**
   - Zachowanie planisty `ATSH` przy przełączaniu `7DF` ↔ `7E0`/`7E4`.
