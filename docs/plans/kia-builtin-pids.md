# Plan: wbudowane PID-y Kia/Hyundai (B3, `todo.md` pkt 3)

## Stan obecny

- `obd2.c:294-311` – 11 wpisów Kia/Hyundai: `21A0`, `2180`, `22E001`, `2105`, `2106`, `2111`–`2114`, `2120`,
  `2121` (opis: Ceed JD 2014 1.4 Gamma, „verify with actual vehicle”).
- Nie znalazłem źródła dla żadnego z nich. Każdy zakłada jedną wartość na odpowiedź i `start_byte` 0,
  a ECU Kia/Hyundai w trybie 21/22 zwracają bloki (`2101`, `220101`…) z wieloma polami.
- Otwarte źródła (repozytorium JejuSoul *OBD-PIDs-for-HKMC-EVs*, arkusze Torque/Kona) opisują prawie
  wyłącznie auta elektryczne i hybrydy (BMS `7E4` → `220101`…`220105`, VCU `7E2`, OBC `7E5`). Dla benzynowego
  Ceeda / silnika Gamma nie ma wiarygodnej, publicznej listy PID-ów 7E0.
- Zawartość bloków zależy od modelu i wersji oprogramowania ECU (np. Kona: pola `220101` przeniesione do
  `220105` po aktualizacji BMS). Dlatego stałe wpisy w tabeli wbudowanej się nie sprawdzą – lepiej pasują do
  własnych PID-ów (B2: `start_byte`, `is_signed`, `bit_mask`).

## Ryzyko: indeksy w konfiguracji

- `display_list[].pid_index` w `device_config.json` to surowy indeks tabeli. `id` własnego PID-u to
  `builtin_count + i`.
- Usunięcie wpisów z tabeli wbudowanej przesuwa indeksy własnych PID-ów i psuje zapisaną listę wyświetlania.
- Rozwiązanie: zapisywać w JSON `builtin_pid_count`. Przy wczytaniu z inną liczbą przemapować indeksy:
  - indeksy własnych PID-ów przesunąć o różnicę;
  - wpisy wskazujące na usunięty PID wbudowany pominąć (z logiem);
  - plik bez pola traktować jako wersję z obecną liczbą wpisów (176).

## Proponowane zmiany

1. **Usunąć 11 niezweryfikowanych wpisów Kia** z `pid_table[]` i dodać migrację indeksów opisaną wyżej.
   Pozostają standardowe PID-y trybu 01.
2. **Szablony własnych PID-ów w stronie www** (zamiast wpisów wbudowanych): lista „Wstaw szablon”
   w formularzu dodawania. Wypełnia formularz, użytkownik sprawdza i zapisuje. Szablon zawiera nazwę,
   żądanie, nagłówek, `startByte`, liczbę bajtów, znak, maskę, skalę, przesunięcie, jednostkę i opis źródła.
   - Szablony tylko z udokumentowanych źródeł (JejuSoul – Kona/Niro/Ioniq EV: SOC, prąd i napięcie baterii,
     temperatury modułów, napięcie 12 V…), z adnotacją modelu i źródła.
   - Statyczna tablica w JS strony – bez nowego endpointu i bez zmian w `config.c`.
3. **Emulator** – usunąć odpowiedzi na skasowane PID-y. Blok `220101` na `7E4` zgodny z jednym szablonem
   (żeby dało się przetestować szablon bez auta).
4. **Dokumentacja** – liczba PID-ów (176 → 165) w `CLAUDE.md` i `docs/`, sekcja o szablonach
   w `docs/configuration-and-web.md`, `todo.md` pkt 3. Benzynowy Ceed: dane trzeba odczytać z auta
   (surowy blok `2101` z loggera, `raw_response`) i zapisać jako własne PID-y.
5. **Testy hostowe** – migracja indeksów, jeśli da się ją wydzielić bez SPIFFS (funkcja czysta na tablicy).

## Poza zakresem

- Odczyt i weryfikacja na aucie (wymaga użytkownika).
- Narzędzie do „skanowania” bloków (podgląd surowego bloku na stronie www) – osobne zadanie, jeśli potrzebne.
- Adresy ECU spoza 7E0–7E7 i `ATCRA` (pkt 4).

## Decyzje (2026-12-07)

1. 11 wpisów usuwamy, z migracją indeksów.
2. Szablony EV robimy (tylko udokumentowane pola).
3. Auto testowe: Ceed JD 2014 1.4 benzyna. Na nim sprawdzamy migrację i standardowe PID-y. Szablony EV
   sprawdzamy tylko na emulatorze, bo Ceed ich nie obsłuży (`7E4` nie istnieje).

## Źródła

- https://github.com/JejuSoul/OBD-PIDs-for-HKMC-EVs
- https://docs.google.com/spreadsheets/d/1-9jZafV9eZeBUnPQo7qQHbX2-_4qZfWfRVpidoF1owA (Kona, BMS 7E4/7EC)
- https://www.insideevsforum.com/community/goto/post?id=93422 (Torque Pro na Konie, zmiana `220101` → `220105`)
