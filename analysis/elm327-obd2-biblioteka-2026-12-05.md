# ELM327 / OBD2 – analiza implementacji i ocena gotowych bibliotek (2026-12-05)

## 1. Co mamy

| Warstwa | Plik | Rozmiar | Ocena |
|---------|------|---------|-------|
| Transport BLE + wykrywanie GATT | `ble.c` | ~110 KB | Unikalne dla projektu – żadna biblioteka tego nie robi |
| Protokół ELM327 (smart detection, init, bufory) | `elm327.c` | ~74 KB | Działa, ale brak warstwy „transakcji” (patrz niżej) |
| Tabela PID + parsowanie | `obd2.c` | ~100 KB | Podejście tabelaryczne dobre, testy hostowe istnieją |

Rozmiar wynika w dużej mierze z rozbudowanych logów (emoji, `#if *_VERBOSE_LOGS`), nie ze złożoności logiki.

## 2. Główne słabości (niezależne od wyboru biblioteki)

> Stan 2026-12-05: punkty 1, 2 (częściowo – błąd `ATSH` raportowany, błędy PID nadal jako `SIZE_MAX`)
> i 4 zrealizowane w `docs/plans/elm327-command-serialization.md` – bez kolejki FIFO, jedna komenda
> w toku + slot „następne żądanie”.

1. **Brak serializacji komend.** `waiting_for_response` jest ustawiane w `elm327_send_command()`, ale
   nic go nie sprawdza – `obd2_task` wyśle kolejne żądanie, nawet gdy poprzednie nie wróciło.
   ELM327 przerywa wtedy bieżącą komendę (`STOPPED`), a odpowiedzi mogą się mieszać.
   `command_queue` / `response_queue` (`elm327.c:61-62`) są tworzone w `elm327_init()`, ale nigdzie
   nie używane (brak `xQueueSend`/`xQueueReceive`) – to martwy kod. Wysyłka jest bezpośrednia z trzech
   miejsc: pętla `obd2_task` (`main.c:1203`), swipe (`main.c:374`) i tryb demo (`main.c:925`). Tylko tryb
   demo ma własną bramkę (`g_demo_mode.waiting_for_response`).
2. **Odpowiedź nie jest powiązana z żądaniem.** Dopasowanie tylko po kodzie (`410C`). Działa dla
   poprawnych odpowiedzi, ale błędy (`NO DATA`, `?`, `STOPPED`) trafiają jako `SIZE_MAX` / „Error” –
   nie wiadomo, którego PID-u dotyczą.
3. **Timeout 1 s także dla pierwszego zapytania po `ATSP0`.** Pierwsze `0100` uruchamia wyszukiwanie
   protokołu (`SEARCHING...`), które na K-Line/ISO 9141 trwa kilka sekund. Init przechodzi wtedy do
   następnej komendy, a spóźniona odpowiedź wpada w obsługę kolejnej (do weryfikacji na sprzęcie).
4. **`ATSH` bez czekania na `OK`** (stałe 150 ms) – znane TODO.
5. **Praca w kontekście hosta NimBLE** – parsowanie, callback do UI i `vTaskDelay(100 ms)` w init.
6. **Odpowiedzi wieloliniowe sklejane** – brak obsługi ramek ISO-TP (`0:`, `1:`…) i wielu ECU
   (przy `ATH0` nie da się ich rozróżnić).
7. **Brak przydatnych ustawień init**: `ATAT1`/`ATST` (adaptacyjny timeout = szybsze odpytywanie),
   `ATDPN` (odczyt wykrytego protokołu), opcjonalnie `ATH1` dla rozróżnienia ECU.

## 3. Gotowe biblioteki – przegląd

| Biblioteka | Język / platforma | Co daje | Dlaczego nie pasuje wprost |
|------------|-------------------|---------|-----------------------------|
| **ELMduino** (PowerBroker2, MIT) | C++ / Arduino | Nieblokująca maszyna stanów, obsługa `SEARCHING`, `STOPPED`, `BUS INIT`, ramek wieloliniowych, ~100 PID-ów Mode 01, DTC | Wymaga `Stream` + Arduino core (`millis`, `String`); brak BLE – i tak trzeba napisać adapter BLE→Stream; dołączenie `arduino-esp32` jako komponentu ESP-IDF to duży narzut i konflikty sdkconfig |
| **python-OBD** | Python | Bardzo kompletna tabela i dekodery | Tylko jako wzorzec/źródło danych |
| **Freematics ArduinoOBD** | C++ / Arduino | Obsługa ELM327 + własny sprzęt | Związana z ich płytkami, Arduino |
| ESP-IDF (oficjalnie) | C | Brak komponentu ELM327/OBD2 | – (jest tylko sterownik TWAI do bezpośredniego CAN) |

Nie ma dojrzałej biblioteki w czystym C dla ESP-IDF, która obsługiwałaby ELM327 przez BLE.

## 4. Rekomendacja

**Nie zastępować implementacji biblioteką.** Najdroższa i najbardziej specyficzna część (BLE, smart
detection, różne układy GATT adapterów) nie jest pokryta przez żadną bibliotekę, a migracja na
ELMduino oznaczałaby wprowadzenie Arduino core tylko po to, by zyskać ~parser odpowiedzi.

Zamiast tego – **przebudować warstwę komend w `elm327.c`, czerpiąc wzorce z ELMduino**:

1. **Kolejka transakcji**: jedna komenda w locie; `elm327_request(cmd, timeout_ms, cb, ctx)`;
   zakończenie na `>`, timeout lub błąd → callback z kontekstem żądania (indeks PID).
   Rozwiązuje punkty 1, 2, 4 (ATSH jako zwykła transakcja z oczekiwaniem na `OK`).
2. **Osobny task/kolejka** zamiast pracy w callbacku NimBLE: notyfikacja tylko dokleja bajty
   i sygnalizuje task – rozwiązuje punkt 5.
3. **Timeout per komenda**: `ATZ` ~2 s, pierwsze zapytanie po `ATSP0` ~10 s, normalne PID-y krótko
   (+ `ATAT1`) – punkt 3 i 7.
4. **Podział odpowiedzi na linie** przed parsowaniem: ignorowanie `SEARCHING...`, składanie ramek
   ISO-TP, wybór pierwszego ECU (lub `ATH1` i rozróżnienie po nagłówku) – punkt 6.
5. Tabela PID i `transform_pid_value()` zostają; ewentualnie zweryfikować wzory z python-OBD.

Zakres zmian: głównie `elm327.c` (warstwa wysyłania/odbioru) + `obd2_task`/`obd2_send_pid_by_index`
w `main.c`/`obd2.c`. `ble.c` i tabela PID bez zmian.
