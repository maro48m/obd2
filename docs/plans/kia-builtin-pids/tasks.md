# Taski: wbudowane PID-y Kia/Hyundai (B3)

Plan: `docs/plans/kia-builtin-pids.md`
Statusy: `todo` / `in progress` / `done` / `blocked`

## T1. Usunięcie 11 wpisów Kia z `pid_table[]` – `done`
- `main/obd2.c:294-311`: usunąć sekcje „COMMON MANUFACTURER-SPECIFIC EXAMPLES” i „KIA CEED 2014”.
- Sprawdzić odwołania do usuniętych kodów (`grep` po `2105`, `22E001` itd.) w kodzie, testach i dokumentacji.
- Tabela: 176 → 165 wpisów.

## T2. Migracja indeksów w konfiguracji – `done`
- `config.c`: zapis `builtin_pid_count` w `pid_config` w `device_config.json`.
- Wczytanie: brak pola = 176 (stara tabela). Przy innej liczbie przemapować `display_list[].pid_index`:
  - indeks ≥ stara liczba (własny PID) → przesunąć o różnicę;
  - indeks wbudowany usuniętego wpisu → pominąć wpis listy (log); indeksy wbudowanych przed usuniętym blokiem
    bez zmian (usuwamy koniec tabeli wbudowanej);
  - poprawić `active_pid_index` i `display_list_count`; po migracji zapisać konfigurację.
- Logika przemapowania jako czysta funkcja (bez SPIFFS), żeby dało się ją przetestować na hoście.

## T3. Testy hostowe – `done` (622 sprawdzenia, 0 błędów)
- Migracja: własny PID przesunięty, wpis na usunięty PID wbudowany pominięty, standardowy PID bez zmian,
  aktywny indeks poprawiony, brak migracji przy tej samej liczbie.
- Istniejące testy z usuniętymi kodami (jeśli są) – zaktualizować. `run_tests.bat`: 0 błędów.

## T4. Szablony EV – dane – `done`
- Z repozytorium JejuSoul (Kona/Niro EV 64 kWh, BMS `7E4`, `220101` / `220105`) wybrać pola z jasnym
  opisem: SOC, prąd baterii (int16 ze znakiem), napięcie baterii, temperatury min./maks. modułów,
  napięcie 12 V. Dla każdego pola zapisać bajt startowy, liczbę bajtów, znak, maskę, skalę i przesunięcie
  w numeracji `start_byte` firmware'u (od pierwszego bajtu danych po kodzie odpowiedzi).
- Zapisać źródło i model przy każdym szablonie. Pola niepewne pominąć.

## T5. Szablony EV – strona www – `done`
- `web_server.c`: statyczna tablica szablonów w JS, lista „Insert template” w formularzu dodawania
  własnego PID-u; wybór wypełnia pola (nie zapisuje). Opis źródła widoczny pod listą.
- Bez nowego endpointu, bez zmian w `config.c`.

## T6. Emulator – `done`
- `D:\projekty\mpy_rozne\obd2_emulator.py`: usunąć odpowiedzi na skasowane PID-y; dodać blok `220101` na
  nagłówku `7E4` zgodny z szablonami z T4 (symulowane SOC, prąd, napięcie).

## T7. Dokumentacja – `done`
- `CLAUDE.md`, `docs/README.md`, `docs/obd2-communication.md`, `docs/modules.md`: liczba PID-ów 165,
  migracja indeksów.
- `docs/configuration-and-web.md`: pole `builtin_pid_count`, szablony.
- `todo.md` pkt 3: zrobione + jak zdefiniować PID-y Ceeda z surowego bloku `2101` z loggera.

## T8. Integracja – `done`
- `run_tests.bat`, `idf.py build` (bez nowych ostrzeżeń).

## T9. Weryfikacja ręczna – `todo` (wymaga użytkownika)
- Ceed: start z istniejącą konfiguracją – lista wyświetlania i własne PID-y zachowane po migracji;
  standardowe PID-y działają.
- Emulator: dodanie PID-u z szablonu EV, wartości na ekranie zgodne z symulacją.

## Podsumowanie

- **Tabela wbudowana (`obd2.c`)** – usunięte 11 niezweryfikowanych PID-ów Kia (`21A0`, `2180`, `22E001`,
  `2105`, `2106`, `2111`–`2114`, `2120`, `2121`). Zostało 165 PID-ów trybu 01. PID-y producenta są
  wyłącznie własne.
- **Migracja (`obd2_migrate_pid_index()`, `config.c: migrate_display_list()`)** – plik konfiguracji ma
  `builtin_pid_count` (brak = 176). Przy różnicy:
  - pozycje listy wyświetlania na usunięte PID-y wbudowane wypadają z listy;
  - indeksy własnych PID-ów przesuwają się o różnicę;
  - `active_pid_index` zostaje na tym samym PID-ie;
  - `config_load()` od razu zapisuje plik.
  Założenie: wpisy wbudowane zmienia się tylko na końcu tabeli (opisane w `docs/modules.md`).
- **Testy** – przemapowanie indeksu (tabela bez zmian, 176 → 165, tabela powiększona). Sprawdzone też,
  że tabela ma 165 wpisów trybu 01 bez nagłówka. Test `CVVT Oil Temp` zastąpiony; dopasowanie trybu 22
  sprawdza dalej test własnych PID-ów. Odstępstwo od T3: kompaktowanie listy i korekta
  `active_pid_index` (`migrate_display_list()`, wzorowane na `config_delete_custom_pid`) nie mają testu
  hostowego, bo `config.c` nie jest kompilowany na hoście. Do sprawdzenia w T9.
- **Szablony EV (`web_server.c`, `PID_TEMPLATES`)** – 12 szablonów Kona/Niro EV 64 kWh, BMS `7E4`:
  - `220101`: SOC BMS, prąd (signed), napięcie, temperatury max/min/wlotu (signed), napięcia ogniw
    max/min, akumulator 12 V, flaga ładowania (maska `0x80`);
  - `220105`: SOC wyświetlany, SOH.
  Źródło: JejuSoul `003_Kona&Niro_EV_BMS.csv`, litera Torque `A` = `start_byte` 0. Lista na górze
  formularza dodawania wypełnia pola i pokazuje źródło; zapis dalej przyciskiem Create.
- **Emulator** – usunięte odpowiedzi na skasowane PID-y (zostało 165). Bloki `220101`/`220105` w układzie
  Kona/Niro tylko po `ATSH7E4` (odpowiedź `7EC`). Nagłówek odpowiedzi liczony jako żądanie + 8 dla
  `7E0`–`7E7`. Temperatura wlotu oscyluje −10…+10 °C, żeby sprawdzić znak.
- **Dokumentacja** – `CLAUDE.md`, `AGENTS.md`, `docs/obd2-communication.md`, `docs/modules.md`,
  `docs/configuration-and-web.md` (migracja, tabela szablonów), `todo.md` pkt 3 (procedura ustalenia
  PID-ów Ceeda z surowego bloku w loggerze).
- **Weryfikacja** – `run_tests.bat`: 622 sprawdzenia, 0 błędów. `idf.py build` OK, bez nowych ostrzeżeń.
  Składnia JS strony sprawdzona `node --check`.
