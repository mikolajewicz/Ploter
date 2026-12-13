PLOTER  /  ESP32     •     Symulacja lokalna

Rozpakuj cały folder Ploter_PC. Możesz go uruchomić obok dotychczasowej
aplikacji. Wymaga Pythona 3.10+ i PyQt6. W Windows zależność zainstalujesz
poleceniem py -m pip install PyQt6

PRÓBA BEZ ESP32
1. Otwórz Symulacja.bat lub wpisz w folderze programu
   py ploter.py --symulacja
   Ten wariant pomija automatyczne łączenie ze sprzętem.
2. Naciśnij START i HOME. Poczekaj na stan „W bazie”.
3. W zakładce Krzywa parametryczna wybierz np. Epicykloidę.
   Zaznacz „Rysuj pisakiem” i kliknij Uruchom albo naciśnij Ctrl+Enter
   w formularzu. Bez zaznaczenia zobaczysz sam ruch znacznika.
4. Szybkość możesz zmieniać również w trakcie rysowania. STOP przerywa ruch.
5. W zakładce G-code możesz wkleić zawartość pliku Przyklad.gcode.
   Wyślij zapisuje program lokalnie, Uruchom zapis odtwarza go,
   a Uruchom wysyła zawartość edytora i rozpoczyna ruch.
6. Do rysowania myszą włącz Sterowanie ręczne i Sterowanie myszą.
   Przytrzymaj lewy przycisk na kartce. Esc wyłącza sterowanie ręczne.

STEROWANIE SPRZĘTOWE
Zwykły start przez py ploter.py używa dotychczasowego automatycznego
połączenia. Wi-Fi i USB obsługuje niezmieniony lacze.py.
Aby przejść do symulacji, zakończ transfer, zatrzymaj ruch i wyłącz
napędy przez DISABLE. Następnie włącz przełącznik Symulacja u góry.
Sam przełącznik nie zatrzymuje fizycznego plotera.
Wyłączenie symulacji zatrzymuje lokalny model i przywraca osobny arkusz.
Kliknij Połącz, aby wrócić do sprzętu. Polecenia nie są odtwarzane.
Po zmianie trybu sterowanie ręczne i zapętlanie są wyłączone.
Edytor G-code oraz pola wzorów są wspólne. Sprawdź je przed fizycznym startem.

Przy aktualizacji istniejącej wersji z kafelkami i przełącznikiem pisaka
podmień ploter.py i okno.py oraz dodaj symulator.py i opcjonalnie
Symulacja.bat. kartka.py i lacze.py są kopiami z otrzymanego projektu.
Firmware pozostaje bez zmian. W trybie sprzętowym aplikacja zachowuje
komendy CURVE_RUN DRAW oraz CURVE_RUN TEST z wersji z przełącznikiem.

ZAKRES SYMULACJI
Punkt zerowy po HOME to środek kartki. Model interpoluje położenie XY,
obsługuje pisak, dojazd, krzywe, próbki tabletu i programy G-code.
W konsoli używaj np. gcode MVS X30 Y20 A100 albo gcode M3.
W edytorze wpisuj komendy bez prefiksu gcode, po jednej w wierszu.
Obsługiwane są G0/G1, G2/G3 z I i J, G4 P w ms, G90/G91, M3/M5,
MVS z T w sekundach albo A w mm/s². Posuw F w mm/min. G21 oznacza mm.
Limity XY dla G-code wynoszą ±138,5 i ±100 mm, dla wzorów ±130 i ±95 mm.
Testuj własne wzory z sin, cos, tan, sqrt, abs, exp, pi, t, T i potęgą ^.

Model nie wykonuje firmware. Nie odwzorowuje kroków silników, fizycznych
czujników, mechaniki, opóźnień sieci, błędów portu ani całej składni ESP32.
Położenie, czas wykonania i błędy są przybliżone. Prędkość ×50 zależy od
wydajności komputera. Symulacja nie potwierdza wykonalności ruchu na sprzęcie.
