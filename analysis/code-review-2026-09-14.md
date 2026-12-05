# Przegląd kodu — 2026-09-14

## Zakres i werdykt

Przegląd statyczny firmware ESP-IDF dla wyświetlacza OBD2 z BLE, LVGL,
konfiguracją Wi-Fi oraz HTTP. Nie wprowadzono zmian w kodzie.

**Werdykt: wymagane zmiany przed użyciem produkcyjnym.**

## Krytyczne

### 1. Przepełnienie stosu i odczyt niezainicjalizowanej pamięci w logowaniu BLE

- Lokalizacja: `main/ble.c:1170-1176`
- Problem: `char hex_str[len * 3 + 1]` tworzy tablicę VLA o rozmiarze
  zależnym od danych wejściowych. Pętla zapisuje najwyżej 20 elementów, ale
  terminator jest ustawiany pod indeksem zależnym od całego `len`.
- Skutek: duży pakiet może wyczerpać stos zadania, a log może odczytać i
  ujawnić niezainicjalizowaną pamięć.
- Zalecenie: użyć bufora o stałym rozmiarze dla maksymalnie 20 bajtów oraz
  obliczać długość z `MIN(len, 20)`.

### 2. Nieatomowy zapis konfiguracji może uszkodzić dane trwałe

- Lokalizacja: `main/config.c:449-462`
- Problem: otwarcie pliku w trybie `"w"` najpierw usuwa poprzednią treść.
  Kod uznaje częściowy zapis za sukces, jeżeli zapisano więcej niż zero bajtów.
- Skutek: przy braku miejsca w SPIFFS, błędzie I/O lub utracie zasilania
  konfiguracja może zostać bezpowrotnie utracona albo zapisana częściowo.
- Zalecenie: zapisywać do pliku tymczasowego, sprawdzać pełny wynik `fwrite`,
  `fflush` i `fclose`, a następnie atomowo zastępować plik przez `rename`.

## Poważne

### 3. Limit PID-ów dla API nie jest faktycznie stosowany

- Lokalizacja: `main/web_server.c:2648`, `main/web_server.c:2670-2713`
- Problem: `MAX_PIDS_FOR_WEB` ma wartość 10, ale pętla przechodzi przez całą
  tabelę PID-ów i nie ma warunku zatrzymania.
- Skutek: duży obiekt cJSON może wyczerpać heap lub doprowadzić do błędnej,
  zbyt dużej odpowiedzi HTTP.
- Zalecenie: przerwać iterację po dodaniu maksymalnej liczby elementów;
  ewentualnie zastosować stronicowanie.

### 4. Endpointy HTTP nie obsługują fragmentowanych body

- Lokalizacje: `main/web_server.c:2445`, `2962`, `3026`, `3096`
- Problem: pojedyncze `httpd_req_recv()` nie gwarantuje odebrania całego
  `content_len`; pierwszy fragment jest traktowany jako kompletny JSON.
- Skutek: poprawne żądania mogą sporadycznie kończyć się błędem parsowania,
  szczególnie przy wolniejszym połączeniu lub większym payloadzie.
- Zalecenie: wprowadzić wspólną funkcję odczytującą body w pętli aż do
  `content_len`, z limitem rozmiaru i obsługą timeoutów.

### 5. Własne PID-y są zapisywane, ale nie są wykorzystywane przez moduł OBD2

- Lokalizacje: `main/config.c:997-1116`, `main/obd2.c:84-306`
- Problem: definicje custom PID trafiają do `g_config_manager.custom_pids`,
  natomiast `obd2.c` obsługuje wyłącznie statyczną `pid_table`.
- Skutek: funkcja dodawania własnego PID-u wygląda na działającą, ale nie
  wpływa na odpytywanie ani parsowanie danych z pojazdu.
- Zalecenie: dodać jasno zdefiniowany mechanizm rejestracji własnych PID-ów w
  module OBD2 albo usunąć niedziałający interfejs.

### 6. Wyścigi danych pomiędzy serwerem HTTP i zadaniem OBD2

- Lokalizacje: `main/config.c:947-981`, `main/main.c:1140-1168`
- Problem: serwer HTTP modyfikuje globalne listy konfiguracji, gdy zadanie
  OBD2 równolegle odczytuje wskaźniki do tych samych struktur.
- Skutek: na wielordzeniowym ESP32 możliwy jest odczyt częściowo nadpisanej
  konfiguracji, błędny indeks PID lub awaria.
- Zalecenie: chronić konfigurację muteksem i udostępniać snapshoty/kopie
  danych, zamiast wskaźników do modyfikowalnego stanu globalnego.

### 7. API administracyjne dostępne cross-origin bez ochrony CSRF

- Lokalizacje: `main/web_server.c:2496`, `2739`, `2843`, `2929`
- Problem: odpowiedzi ustawiają `Access-Control-Allow-Origin: *`, również
  dla operacji zmieniających konfigurację i czyszczących dane.
- Skutek: strona zewnętrzna otwarta przez użytkownika podłączonego do AP może
  wykonywać żądania administracyjne.
- Zalecenie: usunąć niepotrzebny CORS (interfejs korzysta z API względnego) i
  dodać ochronę sesji/CSRF dla metod modyfikujących stan.

## Mniejsze problemy i usprawnienia

- Wyniki rejestracji większości handlerów HTTP są ignorowane
  (`main/web_server.c:3344-3449`). Serwer może raportować sukces mimo braku
  części endpointów.
- Ostrzeżenia kompilatora o obcinaniu formatów są wyciszone
  (`main/CMakeLists.txt:63-64`). Lepiej naprawić źródła ostrzeżeń niż ukrywać
  je globalnie.
- Brakuje testów automatycznych. Priorytetowo warto pokryć parser OBD2,
  fragmentację body HTTP, limity JSON i scenariusze błędów SPIFFS.

## Dobre praktyki zauważone w projekcie

- Bufor odpowiedzi ELM327 ma ochronę przed przepełnieniem
  (`main/elm327.c:1482-1498`).
- Bufory dynamiczne w obsłudze HTTP są w większości zwalniane również na
  ścieżkach błędów.
- Logger chroni bufor i operacje plikowe muteksem.
- Operacje LVGL są przekazywane przez kolejkę do dedykowanego zadania.

## Weryfikacja

W przeglądzie wykonano analizę statyczną. Pełny build nie został uruchomiony,
ponieważ w dostępnym środowisku nie ma polecenia `idf.py`.
