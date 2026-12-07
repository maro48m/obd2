# Plan: model danych PID-u dla bloków producenta (B2)

Kontekst: `todo.md` – Kia / Hyundai pkt 2. Poprzedni krok: `docs/plans/isotp-multiframe.md` (bloki
`2101`/`220101` są składane w całość). Założenia zweryfikowane przez agentów T0 (tablica
`docs/plans/pid-data-model/board.md`, FINDING #1–#10) – plan poprawiony 2026-12-06.

## Problem
- `pid_info_t` (`types.h`) – `data_bytes` tylko 1/2/4, zawsze bez znaku → brak int16 (prąd BMS).
- Brak masek bitowych → stany typu „sprężarka A/C wł./wył.” nie do odczytania.
- Jedno żądanie = jedna wartość: `obd2_parse_response()` kończy na pierwszym wpisie (`break`), a callback
  w `main.c` woła `clear_obd2_static_buffers()` – zeruje `g_pid_code`/`g_data_part` w trakcie pętli.
- **Własne PID-y nie mają `start_byte`** (brak w JSON, API i formularzu) → każdy czyta bajt 0 bloku.
- **Tożsamość własnego PID-u = `request_pid`**: `config.c` odrzuca drugi własny PID z tym samym kodem
  żądania; lista wyświetlania (`pidNumber` → `obd2_find_pid_by_request`), edycja/usuwanie i JS
  szukają po kodzie żądania → dwóch parametrów z `2101` nie da się dodać ani wybrać.
- `send_ui_pid_update()` wyświetla każdą wartość, bez sprawdzenia, czy to aktywny PID.
- Logger: raw czyszczony po pierwszym wierszu; wiersz > 256 B (długi raw bloku) jest odrzucany w całości.

## Założenia
- Nowe pola na końcu `pid_info_t`: `bool is_signed; uint32_t bit_mask;` (0 = brak maski). Tabela
  wbudowana (RAM, pozycyjna) dostaje jawnie `, false, 0` w każdym wierszu (bez ostrzeżeń `-Wextra`).
  Koszt ~1,7 KB RAM – akceptowalny.
- `data_bytes` 1–4 (dochodzi 3), big-endian.
- Przeliczenie:
  1. `raw` = `data_bytes` bajtów od `start_byte` (bez znaku, `uint32_t`),
  2. maska (≠ 0): `raw = (raw & bit_mask) >> shift`, `shift` = liczba zer na końcu maski (pętla – bez
     `__builtin_ctz`, testy budują się w MSVC); szerokość pola = liczba bitów maski po przesunięciu;
     bez maski szerokość = `data_bytes × 8`,
  3. `is_signed`: uzupełnienie do dwóch w szerokości pola (bez UB dla szerokości 32 – rzutowanie
     na `int32_t`, nie `1u << 32`),
  4. `(value + pre_offset) × scale + post_offset` w `double`/`float` jak dziś.
- Walidacja (config/API): maska ciągła (`v = m >> shift; (v & (v + 1)) == 0`), mieści się w
  `data_bytes × 8` bitach; `is_signed` z maską wymaga szerokości ≥ 2; `start_byte + data_bytes ≤ 127`.
  `transform_pid_value()` nie waliduje maski (liczy wg definicji), ale każda ścieżka błędu pisze `"ERR"`.
- Wiele wartości z jednej odpowiedzi: parser kopiuje kod i dane do własnych buforów przed pętlą
  i woła callback dla **każdego** pasującego wpisu; statystyki raz na odpowiedź.
  `clear_obd2_static_buffers()` nie jest już wołane z callbacku (parser czyści bufory sam po pętli),
  `cleanup_memory()` (ma `vTaskDelay`) przenosi się z callbacku do `obd2_task`.
- Aktywny PID: `static volatile size_t s_active_pid_table_index` w `main.c`, ustawiany w `obd2_task`
  przed żądaniem i przy swipe. Callback (kontekst NimBLE – bez configu i mutexu): UI, `debug_info`
  i status połączenia tylko dla aktywnego indeksu albo `SIZE_MAX` (błędy); logger dla wszystkich.
  Odrzucenie odpowiedzi „w locie” po swipe jest zamierzone. Tryb demo bez zmian.
- Tożsamość własnego PID-u = `id` (indeks w tabeli, już zwracany w `/api/all-pids`). Unikalność
  `request_pid` tylko względem wbudowanych (nie między własnymi). Lista wyświetlania zapisywana po `id`;
  po usunięciu własnego PID-u indeksy w liście wyświetlania korygowane (wpis usuniętego – usunięty).
- JSON własnego PID-u: `start_byte`, `is_signed`, `bit_mask` (liczba; odczyt przez `valuedouble`
  z kontrolą 0..0xFFFFFFFF). API: `startByte`, `isSigned`, `bitMask` (liczba albo hex string `"0x08"`).
  Brak pól w starym pliku = `0` / `false`. Nowe pola w `/api/all-pids` tylko dla własnych PID-ów.
- Logger: raw tylko w pierwszym wierszu danej odpowiedzi (świadomie); za długi raw obcinany, wiersz
  zostaje.
- Poza zakresem: little-endian, etykiety tekstowe bitów, cache bloku, zmiana planisty, tabela
  wbudowanych PID-ów Kia (todo pkt 3).

## Rozwiązanie
### T1 – rdzeń (`types.h`, `obd2.c`, `obd2.h`, `test/host/test_obd2.c`)
- Pola w `pid_info_t`, `, false, 0` w tabeli + komentarz formatu; `transform_pid_value()` z
  `is_signed`, `bit_mask`, `data_bytes == 3`, `"ERR"` w każdej ścieżce błędu.
- `obd2_parse_response()`: kopie kodu/danych, callback dla każdego dopasowania, czyszczenie buforów
  po pętli; `parsed_value` inicjalizowane.
- Testy: znak (8/16/24/32 bit), maski (1 bit, wielobitowa z przesunięciem, + znak, 32 bit), 3 bajty,
  odrzucenia, zmiana starego testu `data_bytes == 3`; dwa własne PID-y z tym samym `response_pid` →
  dwa callbacki; callback wołający `clear_obd2_static_buffers()` nie psuje drugiego dopasowania.
### T2 – konfiguracja i web (`config.c`, `config.h`, `web_server.c`, `docs/configuration-and-web.md`)
- Nowe pola w JSON i API, walidacja, tożsamość po `id`, lista wyświetlania po `id`, korekta listy po
  usunięciu, formularz add/edit (pola + prefill), wzór w UI uwzględnia maskę/znak.
### T3 – `main.c`, `logger.c`, emulator
- `s_active_pid_table_index`, filtr UI/status, `cleanup_memory()` do `obd2_task`, logger (obcinanie raw).
- Emulator: w bloku `2101` int16 ze znakiem (prąd, ujemny w części cyklu) i bajt flag bitowych.

## Ryzyka
- Zmiana tożsamości PID-u w web UI (JS) – największy fragment, łatwo o regresję listy wyświetlania;
  bez testów hostowych dla `config.c`/`web_server.c` – weryfikacja przeglądem i ręcznie w przeglądarce.
- Więcej callbacków i zapisów loggera w kontekście NimBLE (flush SPIFFS) – ryzyko istniejące, rośnie.
