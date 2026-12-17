"""Most do osobnego procesu z kodem C++. Żadnego parsera ruchu w Pythonie."""
import os
from pathlib import Path
import sys
from time import monotonic_ns

from PyQt6.QtCore import QObject, QProcess, QProcessEnvironment, QTimer, Qt, pyqtSignal

EXE = getattr(sys, "frozen", False)
FOLDER = Path(sys.executable if EXE else __file__).resolve().parent
LOKALNY = FOLDER / ("ploter_core.exe" if os.name == "nt" else "ploter_core")
ROOT = FOLDER.parent.parent
CORE = LOKALNY if EXE or LOKALNY.is_file() else ROOT / "sim" / LOKALNY.name


class Symulator(QObject):
    linia = pyqtSignal(str)
    polaczono = pyqtSignal()
    rozlaczono = pyqtSignal(str)
    adres = "Firmware C++ • lokalnie"

    def __init__(self, parent):
        super().__init__(parent)
        self.aktywne = self.polaczone = self.transfer = False
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tykniecie)
        self.proces = None
        self.tempo = 1.
        self.dane = bytearray()

    def start(self):
        self.aktywne = True
        self.dane.clear()
        if CORE == LOKALNY:
            if CORE.is_file():
                self.uruchom()
            else:
                self.zamknij(f"Brak pliku {CORE}")
            return
        if not CORE.is_file() and not (ROOT / "sim" / "build.py").is_file():
            self.zamknij(f"Skopiuj {LOKALNY.name} do {FOLDER}")
            return
        zrodla = (f for d in ("sim", "src", "include") for f in (ROOT / d).rglob("*")
                  if f.suffix in (".h", ".hpp", ".cpp"))
        if CORE.is_file() and all(f.stat().st_mtime_ns <= CORE.stat().st_mtime_ns for f in zrodla):
            self.uruchom()
            return
        self.linia.emit("Kompilacja symulatora C++…")
        p = self.proces = QProcess(self)
        p.setProcessChannelMode(QProcess.ProcessChannelMode.MergedChannels)
        p.readyReadStandardOutput.connect(self.komunikaty)
        p.errorOccurred.connect(self.blad)
        p.finished.connect(self.zbudowano)
        env = QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONIOENCODING", "utf-8")
        p.setProcessEnvironment(env)
        p.start(sys.executable, [str(ROOT / "sim" / "build.py")])

    def komunikaty(self):
        p = self.sender()
        if p is self.proces:
            for w in bytes(p.readAllStandardOutput()).decode("utf-8", "replace").splitlines():
                self.linia.emit(w)

    def zbudowano(self, kod, stan):
        if self.sender() is not self.proces:
            return
        self.komunikaty()
        if kod or not CORE.is_file():
            self.zamknij("Nie udało się zbudować rdzenia. Sprawdź konsolę i instrukcję.")
            return
        self.proces.deleteLater()
        self.uruchom()

    def uruchom(self):
        p = self.proces = QProcess(self)
        p.readyReadStandardOutput.connect(self.odczyt)
        p.errorOccurred.connect(self.blad)
        p.finished.connect(self.koniec)
        p.start(str(CORE), [])

    def koniec(self, *args):
        if self.sender() is self.proces:
            self.zamknij("Zakończono proces symulatora.")

    def blad(self, *args):
        if self.sender() is self.proces:
            self.zamknij("Błąd procesu symulatora: " + self.proces.errorString())

    def zamknij(self, powod="Symulacja wyłączona"):
        self.timer.stop()
        self.aktywne = self.polaczone = self.transfer = False
        self.dane.clear()
        p, self.proces = self.proces, None
        if p is not None:
            p.kill()
            p.waitForFinished(1000)
            p.deleteLater()
        self.rozlaczono.emit(powod)

    def wyslij(self, dane):
        if not self.polaczone:
            return False
        self.dane.extend(dane)
        return True

    def odczyt(self):
        p = self.sender()
        while p is self.proces and p.canReadLine():
            linia = bytes(p.readLine()).decode("utf-8", "replace").strip()
            if linia == "@READY":
                self.czeka = False
                self.czas = monotonic_ns()
                self.zalegle = 0.
                self.polaczone = True
                self.timer.start(5)
                self.polaczono.emit()
            elif linia.startswith("@DONE "):
                self.czas_rdzenia = int(linia.split()[1])
                self.czeka = False
                if self.zalegle >= 250000:
                    self.tykniecie()
            elif linia and self.polaczone:
                self.linia.emit(linia)

    def ustaw_tempo(self, tempo):
        self.tempo = tempo
        self.czas = monotonic_ns()
        self.zalegle = 0.

    def tykniecie(self):
        if not self.polaczone:
            return
        teraz = monotonic_ns()
        # Po zacięciu nadrabiaj najwyżej 20 ms czasu rzeczywistego.
        dt_us = (teraz - self.czas) / 1000
        self.zalegle = min(self.zalegle + dt_us * self.tempo, 20000 * self.tempo)
        self.czas = teraz
        if self.czeka or self.zalegle < 1:
            return
        # Jedna niepotwierdzona porcja. Bez odkładania kolejki przyspieszonych klatek.
        dt = min(250000, int(self.zalegle))
        self.zalegle -= dt
        blok = f"{dt} {len(self.dane)}\n".encode("ascii") + self.dane
        self.dane.clear()
        self.czeka = True
        if self.proces.write(blok) != len(blok):
            self.zamknij("Niepełny zapis do symulatora.")
