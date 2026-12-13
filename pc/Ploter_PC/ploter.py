"""Uruchom: py ploter.py     Zależność: py -m pip install PyQt6"""

import sys
from math import isfinite
from time import monotonic

from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QFont, QKeySequence, QShortcut
from PyQt6.QtWidgets import QApplication

from lacze import Lacze
from okno import Okno


class Ploter(Okno):
    def __init__(self, symuluj=False):
        super().__init__()
        self.sprzet = self.lacze = Lacze(self)
        self.model = None
        self.arkusze = {}
        self.symulacja.toggled.connect(self.zmien_symulacje)
        self.tempo.currentIndexChanged.connect(self.zmien_tempo)
        self.esc = QShortcut(QKeySequence("Esc"), self)
        self.esc.setAutoRepeat(False)
        self.esc.activated.connect(self.wylacz_reczne)
        self.reczne.setToolTip("Esc wyłącza sterowanie ręczne")
        self.ostatni_test = monotonic()
        self.brak_pos = False
        self.poczatek_ruchu = None
        self.diagnostyka = QTimer(self)
        self.diagnostyka.timeout.connect(self.sprawdz_ruch)
        self.diagnostyka.start(100)
        self.adresy = {"Wi-Fi": self.adres.text(), "USB": "COM5"}
        self.bazowanie = "wyłączony"
        self.program = ""
        self.dane = b""
        self.po_zapisie = False
        self.po_transferze = ""
        self.numer = 0
        self.limit_czasu = QTimer(self)
        self.limit_czasu.setSingleShot(True)
        self.limit_czasu.timeout.connect(self.brak_odpowiedzi)
        self.limit_krzywej = QTimer(self)
        self.limit_krzywej.setSingleShot(True)
        self.limit_krzywej.timeout.connect(
            lambda: self.wynik_krzywej("Brak potwierdzenia. Sprawdź połączenie i firmware.")
        )
        self.start_po_wzorach = False
        self.wyslij_krzywa.clicked.connect(lambda: self.wyslij_wzory(False))
        self.start_krzywej.clicked.connect(lambda: self.wyslij_wzory(True))
        for klawisz in ("Ctrl+Return", "Ctrl+Enter"):
            skrot = QShortcut(QKeySequence(klawisz), self.start_krzywej.parentWidget())
            skrot.setContext(Qt.ShortcutContext.WidgetWithChildrenShortcut)
            skrot.setAutoRepeat(False)
            skrot.activated.connect(self.start_krzywej.click)
        self.wzor_x.textChanged.connect(self.stan_krzywej.clear)
        self.wzor_y.textChanged.connect(self.stan_krzywej.clear)
        self.czas_krzywej.valueChanged.connect(self.stan_krzywej.clear)
        self.lacze.linia.connect(self.odbierz)
        self.lacze.polaczono.connect(self.polaczono)
        self.lacze.rozlaczono.connect(self.rozlaczono)
        self.tryb.currentTextChanged.connect(self.zmien_tryb)
        self.polacz.clicked.connect(self.przelacz_polaczenie)
        self.adres.returnPressed.connect(self.przelacz_polaczenie)
        self.start.clicked.connect(lambda: self.polecenie(self.start.text()))
        self.home.clicked.connect(lambda: self.polecenie("HOME"))
        self.stop.clicked.connect(lambda: self.polecenie("stop"))
        self.komenda.returnPressed.connect(self.z_konsoli)
        self.wyslij.clicked.connect(self.z_konsoli)
        self.zapisz.clicked.connect(lambda: self.wyslij_kod(False))
        self.wykonaj.clicked.connect(lambda: self.wyslij_kod(True))
        self.edytor.uruchom.connect(lambda: self.wyslij_kod(True))
        self.z_esp.clicked.connect(lambda: self.polecenie("GCODE_RUN"))
        self.kartka.probka.connect(self.tablet)
        self.mysz.toggled.connect(self.zmien_mysz)
        self.reczne.toggled.connect(self.odswiez)
        self.odswiez()
        if symuluj:
            self.symulacja.setChecked(True)
        else:
            self.przelacz_polaczenie()

    def zmien_tempo(self):
        if self.model is not None:
            self.model.tempo = self.tempo.currentData()

    def zmien_symulacje(self, wlacz):
        if (self.lacze.transfer or
                (wlacz and self.sprzet.polaczone and
                 (self.bazowanie != "wyłączony" or self.program or self.limit_krzywej.isActive()))):
            self.symulacja.blockSignals(True)
            self.symulacja.setChecked(not wlacz)
            self.symulacja.blockSignals(False)
            self.wpis("Zakończ zapis i wyłącz napędy przyciskiem DISABLE przed zmianą trybu.")
            return
        if wlacz and self.model is None:
            from symulator import Symulator
            self.model = Symulator(self)
            self.model.linia.connect(self.odbierz)
            self.model.polaczono.connect(self.polaczono)
            self.model.rozlaczono.connect(self.rozlaczono)
        self.lacze.aktywne = False
        self.lacze.zamknij()
        self.reczne.setChecked(False)
        self.mysz.setChecked(False)
        self.start_po_wzorach = False
        self.arkusze[not wlacz] = self.kartka.slad, self.kartka.rysunek
        self.kartka.wyczysc()
        if wlacz in self.arkusze:
            self.kartka.slad, self.kartka.rysunek = self.arkusze[wlacz]
        self.lacze = self.model if wlacz else self.sprzet
        for pole in (self.tryb, self.adres, self.polacz):
            pole.setVisible(not wlacz)
            pole.setEnabled(not wlacz)
        self.polacz.setText("Połącz")
        self.tempo.setVisible(wlacz)
        self.z_esp.setText("Uruchom zapis" if wlacz else "Uruchom z ESP")
        self.tytul_konsoli.setText("Konsola symulatora" if wlacz else "Konsola ESP32")
        self.komenda.setPlaceholderText("Polecenie symulatora…" if wlacz else "Polecenie ESP32…")
        self.wyslij_krzywa.setText("Zapisz wzory" if wlacz else "Wyślij wzory do ESP32")
        self.start_krzywej.setText("Uruchom   Ctrl+Enter" if wlacz else "Uruchom krzywą   Ctrl+Enter")
        self.zapisz.setToolTip("Zapisz kod w symulatorze" if wlacz else "Zapisz kod w ESP32 bez uruchamiania")
        self.status.setStyleSheet("color: #168d72; font-weight: bold;" if wlacz else "")
        if wlacz:
            self.zmien_tempo()
            self.status.setText("Start C++…")
            self.model.start()
        else:
            self.wpis("Sterowanie sprzętowe • Kliknij Połącz, aby połączyć się z ploterem.")
        self.odswiez()

    def wpis(self, tekst):
        self.log.appendPlainText(tekst)

    def zmien_tryb(self, tryb):
        poprzedni = "USB" if tryb == "Wi-Fi" else "Wi-Fi"
        self.adresy[poprzedni] = self.adres.text()
        self.adres.setText(self.adresy[tryb])

    def przelacz_polaczenie(self):
        if self.lacze is not self.sprzet:
            return
        if self.lacze.aktywne:
            if self.lacze.transfer:
                self.wpis("Poczekaj na zakończenie zapisu.")
                return
            self.kartka.opusc()
            self.lacze.aktywne = False
            self.lacze.zamknij()
        elif self.adres.text().strip():
            self.status.setText("Łączenie…")
            self.lacze.start(self.tryb.currentText(), self.adres.text().strip())
        self.polacz.setText("Rozłącz" if self.lacze.aktywne else "Połącz")
        self.tryb.setEnabled(not self.lacze.aktywne)
        self.adres.setEnabled(not self.lacze.aktywne)

    def polaczono(self):
        self.status.setText("SYMULACJA" if self.lacze is self.model else "Połączono")
        if self.lacze is self.model:
            self.wpis("Symulacja C++ • Naciśnij START, następnie HOME.")
        self.wpis(f"Połączono • {self.lacze.adres}")
        self.stan_krzywej.clear()
        self.odswiez()
        self.wyslij_linie("STATE")

    def rozlaczono(self, powod):
        self.wynik_krzywej("Brak połączenia z ESP32.")
        self.wpis(powod)
        self.status.setText("Ponawianie…" if self.lacze.aktywne else "Rozłączono")
        self.petla.setChecked(False)
        self.po_transferze = ""
        self.koniec_programu()
        self.reset_napedow()

    def wylacz_reczne(self):
        # Samo opuszczenie kartki podnosi pisak, lecz ESP pamięta ostatni cel.
        ruch = self.kartka.aktywna and (self.kartka.cel is not None or
                monotonic() - self.kartka.ostatnia_wysylka < 0.5)
        self.reczne.setChecked(False)
        self.mysz.setChecked(False)
        if ruch:
            self.wyslij_linie("stop")
        self.wpis("Esc • Sterowanie ręczne wyłączone")

    def sprawdz_ruch(self):
        teraz = monotonic()
        przerwa = teraz - self.ostatni_test
        self.ostatni_test = teraz
        if self.kartka.cel is None:
            self.brak_pos = False
            self.poczatek_ruchu = None
            return
        if self.poczatek_ruchu is None:
            self.poczatek_ruchu = teraz
        if przerwa > 0.3:
            self.wpis(f"PC • Przerwa w obsłudze okna {przerwa * 1000:.0f} ms")
        cisza = teraz - max(self.poczatek_ruchu, self.kartka.ostatnia_pozycja or 0)
        if cisza > 0.3 and not self.brak_pos:
            self.wpis("ESP • Brak nowych pozycji POS od ponad 300 ms")
            self.brak_pos = True

    def zmien_mysz(self, wlaczona):
        self.kartka.opusc()
        self.kartka.mysz = wlaczona

    def odswiez(self):
        online = self.lacze.polaczone
        gotowy = self.bazowanie in ("gotowy", "przesunięty")
        wlaczone = self.bazowanie != "wyłączony"
        self.start.setText("DISABLE" if wlaczone else "START")
        self.start.setStyleSheet("" if wlaczone else "background: #16844e; color: white;")
        kolory = {"bazowanie": "#bf3d48", "gotowy": "#16844e", "przesunięty": "#a66b08"}
        kolor = kolory.get(self.bazowanie)
        self.home.setStyleSheet(f"background: {kolor}; color: white;" if kolor else "")
        opisy = {"wyłączony": "Napędy wyłączone", "włączony": "Wykonaj HOME",
                 "bazowanie": "Bazowanie…", "gotowy": "W bazie", "przesunięty": "Gotowy"}
        self.stan.setText(opisy[self.bazowanie] if online else "Brak połączenia")
        status = {"": "", "zapis": "Wysyłanie…", "start": "Start…", "ruch": f"Przebieg {self.numer}"}
        self.przebieg.setText(status[self.program])
        aktywna = online and gotowy and self.reczne.isChecked() and not self.program
        if not aktywna:
            self.kartka.opusc()
        self.kartka.aktywna = aktywna

    def tablet(self, x, y, nacisk, wewnatrz):
        if self.lacze.polaczone and not self.lacze.transfer:
            tekst = f"tablet {x:.2f} {y:.2f} {nacisk:.3f} {int(wewnatrz)}\n"
            self.lacze.wyslij(tekst.encode("ascii"))

    def wyslij_linie(self, tekst):
        if not self.lacze.polaczone:
            self.wpis("Brak połączenia z ESP32.")
            return False
        if not tekst.isascii() or len(tekst) > 111:
            self.wpis("Komenda musi mieć do 111 znaków ASCII.")
            return False
        self.wpis("> " + tekst)
        return self.lacze.wyslij((tekst + "\n").encode("ascii"))

    def wyslij_wzory(self, uruchom=False):
        if self.limit_krzywej.isActive():
            return
        if uruchom and not self.mozna_uruchomic():
            self.stan_krzywej.setText("Sprawdź połączenie, START i HOME lub poczekaj na koniec operacji.")
            return
        self.czas_krzywej.interpretText()
        x = self.wzor_x.text().strip()
        y = self.wzor_y.text().strip()
        if not x or not y:
            self.stan_krzywej.setText("Uzupełnij oba wzory.")
            return
        if not all(wzor.isascii() and wzor.isprintable() and ";" not in wzor
                   for wzor in (x, y)):
            self.stan_krzywej.setText("Użyj znaków ASCII bez średników. Liczbę π wpisz jako pi.")
            return

        # Niezależnie od ustawień Windows ESP oczekuje kropki dziesiętnej.
        czas = f"{self.czas_krzywej.value():.3f}".rstrip("0").rstrip(".")
        tekst = f"CURVE {czas};{x};{y}"
        if len(tekst) > 111:
            self.stan_krzywej.setText(f"Komenda ma {len(tekst)} znaków. Maksimum to 111.")
            return
        if not self.lacze.polaczone:
            self.stan_krzywej.setText("Brak połączenia z ESP32.")
            return
        if self.lacze.transfer or self.program or self.bazowanie == "bazowanie":
            self.stan_krzywej.setText("Zaczekaj na zakończenie bieżącej operacji.")
            return

        if self.wyslij_linie(tekst):
            self.start_po_wzorach = uruchom
            self.limit_krzywej.start(5000)
            self.wynik_krzywej("Oczekiwanie na ESP32…", oczekiwanie=True)
        else:
            self.wynik_krzywej("Nie udało się wysłać wzorów.")

    def wynik_krzywej(self, komunikat, oczekiwanie=False):
        if not oczekiwanie:
            self.start_po_wzorach = False
            self.limit_krzywej.stop()
        for pole in (self.wzor_x, self.wzor_y, self.czas_krzywej, self.wyslij_krzywa,
                     self.start_krzywej, self.rysuj_krzywa):
            pole.setEnabled(not oczekiwanie)
        if self.lacze is self.model:
            komunikat = komunikat.replace("ESP32", "Symulator")
        self.stan_krzywej.setText(komunikat)

    def z_konsoli(self):
        tekst = self.komenda.text().strip()
        if tekst:
            self.komenda.clear()
            self.polecenie(tekst)

    def polecenie(self, tekst):
        komenda = tekst.upper()
        if komenda in ("STOP", "DISABLE", "HOME"):
            self.start_po_wzorach = False
        if (komenda.startswith("CURVE ") or komenda.startswith("CURVE_RUN")) and self.limit_krzywej.isActive():
            self.wpis("Zaczekaj na odpowiedź ESP32 na poprzednie wzory.")
            return
        if komenda in ("STOP", "DISABLE"):
            self.petla.setChecked(False)
            self.reczne.setChecked(False)
            self.po_zapisie = False
            tekst = "stop" if komenda == "STOP" else "DISABLE"
            if self.lacze.transfer:
                # Podczas uploadu ESP interpretuje każdy bajt jako treść pliku.
                if self.po_transferze != "DISABLE":
                    self.po_transferze = tekst
                self.wpis("Anulowano start. Polecenie zostanie wysłane po zapisie.")
                return
            self.koniec_programu()
        elif self.lacze.transfer:
            self.wpis("Trwa wysyłanie G-code.")
            return
        elif komenda.startswith("GCODE_UPLOAD"):
            self.wpis("Do zapisu programu użyj przycisku Wyślij w edytorze.")
            return
        elif komenda == "GCODE_RUN":
            self.uruchom()
            return
        elif komenda == "HOME":
            if self.program or self.bazowanie in ("wyłączony", "bazowanie"):
                self.wpis("HOME wymaga włączonych napędów i zakończenia poprzedniej operacji.")
                return
            self.kartka.opusc()
            self.petla.setChecked(False)
        self.wyslij_linie(tekst)

    def mozna_uruchomic(self):
        if not self.lacze.polaczone:
            self.wpis("Brak połączenia z ESP32.")
        elif self.program or self.bazowanie == "bazowanie":
            self.wpis("Trwa inna operacja.")
        elif self.bazowanie not in ("gotowy", "przesunięty"):
            self.wpis("Przed uruchomieniem wykonaj START i HOME.")
        else:
            return True
        return False

    def wyslij_kod(self, wykonaj):
        tekst = self.edytor.toPlainText().rstrip()
        if not tekst or not tekst.isascii():
            self.wpis("Wpisz G-code złożony ze znaków ASCII.")
            return
        if wykonaj and not self.mozna_uruchomic():
            return
        if not wykonaj and (not self.lacze.polaczone or self.program or self.bazowanie == "bazowanie"):
            self.wpis("Sprawdź połączenie lub zaczekaj na zakończenie operacji.")
            return
        self.kartka.opusc()
        self.dane = (tekst + "\n").encode("ascii")
        self.po_zapisie = wykonaj
        self.program = "zapis"
        self.lacze.transfer = True
        self.odswiez()
        self.limit_czasu.start(5000)
        self.wyslij_linie(f"GCODE_UPLOAD {len(self.dane)}")

    def uruchom(self, powtorka=False):
        if not self.mozna_uruchomic():
            return
        self.numer = self.numer + 1 if powtorka else 1
        self.program = "start"
        self.odswiez()
        self.limit_czasu.start(5000)
        self.wyslij_linie("GCODE_RUN")

    def koniec_programu(self):
        self.limit_czasu.stop()
        self.lacze.transfer = False
        self.program = ""
        self.po_zapisie = False
        self.dane = b""
        self.odswiez()

    def brak_odpowiedzi(self):
        self.petla.setChecked(False)
        if self.lacze.transfer:
            self.lacze.zamknij("Brak potwierdzenia zapisu. Sprawdź ESP przed ponownym wysłaniem.")
        else:
            self.wpis("Brak potwierdzenia startu. Wysyłam STOP.")
            self.polecenie("stop")

    def reset_napedow(self):
        self.bazowanie = "wyłączony"
        self.kartka.koncowka = None
        self.kartka.ostatnia_pozycja = None
        self.kartka.pisak(False)
        self.pozycja.setText("ESP   X —   Y — mm")
        self.pisak.setText("Pisak —")
        self.odswiez()

    def odbierz(self, linia):
        if linia.startswith("POS "):
            self.odbierz_pozycje(linia)
            return
        if linia == "PONG":
            return
        self.wpis(("SIM  " if self.lacze is self.model else "ESP  ") + linia)
        if linia in ("ALL STOPPED", "MOTORS DISABLED", "ERR HOME REQUIRED", "ERR START REQUIRED"):
            self.wynik_krzywej(linia)
        if linia.startswith("CURVE RUN "):
            if self.lacze is self.model and linia == "CURVE RUN STOPPED" and self.stan_krzywej.text().startswith("ERR CURVE"):
                return
            self.wynik_krzywej({
                "CURVE RUN STARTED": "Rozpoczęto wykonywanie krzywej.",
                "CURVE RUN FINISHED": "Zakończono wykonywanie krzywej.",
                "CURVE RUN STOPPED": "Zatrzymano wykonywanie krzywej.",
            }.get(linia, linia))
            return
        if linia == "CURVE OK" or linia.startswith("ERR CURVE "):
            if linia == "CURVE OK" and self.limit_krzywej.isActive() and self.start_po_wzorach:
                self.start_po_wzorach = False
                if self.lacze.transfer or not self.mozna_uruchomic():
                    self.wynik_krzywej("Anulowano start krzywej.")
                elif self.wyslij_linie("CURVE_RUN DRAW" if self.rysuj_krzywa.isChecked() else "CURVE_RUN TEST"):
                    self.limit_krzywej.start(5000)
                    self.wynik_krzywej("Oczekiwanie na start krzywej…", oczekiwanie=True)
                else:
                    self.wynik_krzywej("Nie udało się uruchomić krzywej.")
                return
            if linia.startswith("ERR CURVE ") and not self.limit_krzywej.isActive():
                self.stan_krzywej.setText(linia)
            if self.limit_krzywej.isActive():
                odpowiedzi = {
                    "CURVE OK": "ESP32 przyjęło oba wzory i czas.",
                    "ERR CURVE Invalid X expression": "Sprawdź wzór x(t).",
                    "ERR CURVE Invalid Y expression": "Sprawdź wzór y(t).",
                    "ERR CURVE Invalid duration": "Niepoprawny czas T.",
                    "ERR CURVE BUSY": "ESP32 jest zajęte. Spróbuj po zakończeniu ruchu.",
                }
                self.wynik_krzywej(odpowiedzi.get(linia, linia))
            return
        if linia == "Start programu":
            self.wynik_krzywej("Restart ESP32. Wyślij wzory ponownie.")
        if linia in ("PEN DOWN", "PEN UP"):
            dol = linia == "PEN DOWN"
            self.kartka.pisak(dol)
            self.pisak.setText("Pisak ↓" if dol else "Pisak ↑")
            return
        if linia in ("MOTORS DISABLED", "ERR START REQUIRED", "Start programu"):
            self.petla.setChecked(False)
            self.po_transferze = ""
            self.koniec_programu()
            self.reset_napedow()
        elif linia == "STATE STARTED" or (linia == "MOTORS ENABLED" and self.bazowanie == "wyłączony"):
            self.bazowanie = "włączony"
        elif linia in ("STATE HOMING", "HOME ACCEPTED", "HOME sequence started", "ERR HOME BUSY"):
            self.bazowanie = "bazowanie"
            if self.lacze is self.model:
                self.kartka.koncowka = None
                self.kartka.update()
                self.pozycja.setText("SIM   Bazowanie…")
        elif linia in ("STATE READY", "HOME sequence finished"):
            self.bazowanie = "gotowy"
        elif linia.startswith("HOME ERROR") or linia in (
                "HOME ABORTED", "HOME offset trajectory ERROR", "ERR GCODE HOME", "ERR HOME REQUIRED"):
            self.bazowanie = "włączony"
        if linia.startswith("GCODE ") or linia.startswith("ERR") or linia == "ALL STOPPED":
            self.odpowiedz_programu(linia)
        self.odswiez()

    def zakoncz_zapis(self, sukces):
        uruchom = sukces and self.po_zapisie
        self.koniec_programu()
        if self.po_transferze:
            komenda = self.po_transferze
            self.po_transferze = ""
            self.polecenie(komenda)
        elif uruchom:
            self.uruchom()

    def odpowiedz_programu(self, linia):
        if linia.startswith("GCODE READY") and self.lacze.transfer and self.dane:
            if linia != f"GCODE READY {len(self.dane)}":
                self.lacze.zamknij("ESP potwierdziło inną długość programu.")
                return
            self.limit_czasu.start(15000 + len(self.dane) // 8)
            self.lacze.wyslij(self.dane)
            self.dane = b""
        elif linia == "GCODE STORED" and self.lacze.transfer and not self.dane:
            self.zakoncz_zapis(True)
        elif linia == "GCODE RUN STARTED":
            self.limit_czasu.stop()
            if self.program != "start":
                self.petla.setChecked(False)
                self.numer = 1
            self.program = "ruch"
        elif linia == "GCODE RUN FINISHED":
            powtorz = self.program == "ruch" and self.petla.isChecked()
            self.koniec_programu()
            if powtorz:
                self.uruchom(powtorka=True)
        elif linia in ("GCODE RUN STOPPED", "ALL STOPPED"):
            self.petla.setChecked(False)
            self.koniec_programu()
        elif linia.startswith("ERR"):
            self.petla.setChecked(False)
            if self.lacze.transfer and linia.startswith("ERR GCODE"):
                self.zakoncz_zapis(False)
            elif self.program == "start":
                self.koniec_programu()

    def odbierz_pozycje(self, linia):
        try:
            _, x, y = linia.split()
            x, y = float(x), float(y)
        except ValueError:
            return
        if not all(isfinite(v) and abs(v) < 10000 for v in (x, y)):
            return
        if self.bazowanie == "gotowy" and max(abs(x), abs(y)) > 0.5:
            self.bazowanie = "przesunięty"
            self.odswiez()
        if self.brak_pos:
            czas = monotonic() - max(self.poczatek_ruchu, self.kartka.ostatnia_pozycja or 0)
            self.wpis(f"ESP • Wznowiono POS po {czas * 1000:.0f} ms")
            self.brak_pos = False
        self.kartka.pozycja(x, y)
        zrodlo = "SIM" if self.lacze is self.model else "ESP"
        self.pozycja.setText(f"{zrodlo}   X {x:.3f}   Y {y:.3f} mm")

    def closeEvent(self, event):
        if self.lacze.transfer:
            self.wpis("Zaczekaj na zakończenie zapisu przed zamknięciem.")
            event.ignore()
            return
        self.kartka.opusc()
        self.lacze.aktywne = False
        self.lacze.zamknij()
        event.accept()


if __name__ == "__main__":
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setFont(QFont("Segoe UI", 10))
    okno = Ploter(symuluj="--symulacja" in sys.argv)
    okno.show()
    sys.exit(app.exec())
