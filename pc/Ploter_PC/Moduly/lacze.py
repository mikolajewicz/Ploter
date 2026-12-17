"""Połączenie z ploterem. Qt obsługuje odczyt i zapis bez blokowania okna."""

from time import monotonic

from PyQt6.QtCore import QObject, QIODevice, QTimer, pyqtSignal
from PyQt6.QtNetwork import QAbstractSocket, QTcpSocket


class Lacze(QObject):
    linia = pyqtSignal(str)
    polaczono = pyqtSignal()
    rozlaczono = pyqtSignal(str)

    def __init__(self, parent):
        super().__init__(parent)
        self.port = None
        self.usb = None
        self.kolejka = bytearray()
        self.timer_usb = QTimer(self)
        self.timer_usb.timeout.connect(self.obsluz_usb)
        self.aktywne = False
        self.polaczone = False
        self.transfer = False
        self.bufor = bytearray()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.sprawdz)
        self.timer.start(1000)

    def start(self, tryb, adres):
        self.tryb = tryb
        self.adres = adres
        self.aktywne = True
        self.otworz()

    def otworz(self):
        self.ostatni_odbior = monotonic()
        self.bufor.clear()
        if self.tryb == "Wi-Fi":
            port = QTcpSocket(self)
            self.port = port
            port.readyRead.connect(self.odbierz)
            port.connected.connect(self.gotowe)
            port.errorOccurred.connect(self.blad)
            port.disconnected.connect(self.blad)
            port.connectToHost(self.adres, 5000)
        else:
            try:
                from PyQt6.QtSerialPort import QSerialPort
            except (ImportError, OSError):
                self.otworz_usb()
                return
            port = QSerialPort(self)
            self.port = port
            port.setPortName(self.adres)
            port.setBaudRate(115200)
            if not port.open(QIODevice.OpenModeFlag.ReadWrite):
                self.zamknij(port.errorString())
                return
            port.readyRead.connect(self.odbierz)
            port.errorOccurred.connect(self.blad)
            self.gotowe()

    def otworz_usb(self):
        # Alternatywna obsługa portu, kiedy QtSerialPort jest niedostępny.
        try:
            from serial import Serial
        except (ImportError, OSError):
            self.aktywne = False
            self.zamknij("Brak obsługi USB. Użyj Wi-Fi lub zainstaluj pyserial.")
            return
        try:
            self.usb = Serial(self.adres, 115200, timeout=0, write_timeout=0.1)
        except (OSError, ValueError) as blad:
            self.zamknij(str(blad))
            return
        self.timer_usb.start(10)
        self.gotowe()

    def obsluz_usb(self):
        if self.usb is None:
            return
        try:
            if self.kolejka:
                n = self.usb.write(bytes(self.kolejka[:256]))
                del self.kolejka[:n]
            ile = min(self.usb.in_waiting, 4096)
            dane = self.usb.read(ile) if ile else b""
        except OSError as blad:
            self.zamknij(str(blad))
            return
        if dane:
            self.przetworz(dane)

    def gotowe(self):
        if self.tryb == "Wi-Fi":
            self.port.setSocketOption(QAbstractSocket.SocketOption.LowDelayOption, 1)
        self.polaczone = True
        self.ostatni_odbior = monotonic()
        self.polaczono.emit()

    def blad(self, kod=None):
        if self.sender() is self.port and self.port is not None:
            if self.tryb == "Wi-Fi" or kod != self.port.SerialPortError.NoError:
                self.zamknij(self.port.errorString())

    def zamknij(self, powod="Rozłączono"):
        self.timer_usb.stop()
        self.kolejka.clear()
        if self.usb is not None:
            try:
                self.usb.close()
            except OSError:
                pass
            self.usb = None
        port = self.port
        self.port = None
        self.polaczone = False
        self.transfer = False
        self.ostatni_odbior = monotonic()
        if port is not None:
            if port.isOpen():
                port.close()
            port.deleteLater()
        self.rozlaczono.emit(powod)

    def sprawdz(self):
        if not self.aktywne or self.transfer:
            return
        cisza = monotonic() - self.ostatni_odbior
        if self.port is None and self.usb is None:
            if cisza > 2:
                self.otworz()
        elif cisza > (6 if self.tryb == "Wi-Fi" else 20):
            self.zamknij("Brak odpowiedzi ESP32")
        elif self.polaczone and cisza > 1:
            self.wyslij(b"PING\n")

    def wyslij(self, dane):
        if not self.polaczone:
            return False
        if self.usb is not None:
            if self.kolejka or len(dane) > 256:
                self.kolejka.extend(dane)
                return True
            try:
                if self.usb.write(dane) == len(dane):
                    return True
                self.zamknij("Niepełny zapis USB")
            except OSError as blad:
                self.zamknij(str(blad))
            return False
        if self.port.write(dane) != len(dane):
            self.zamknij("Niepełny zapis do ESP32")
            return False
        return self.polaczone

    def odbierz(self):
        if self.sender() is not self.port:
            return
        self.przetworz(bytes(self.port.readAll()))

    def przetworz(self, dane):
        self.ostatni_odbior = monotonic()
        self.bufor.extend(dane)
        while b"\n" in self.bufor and self.polaczone:
            wiersz, _, self.bufor = self.bufor.partition(b"\n")
            tekst = wiersz.decode("utf-8", errors="replace").strip()
            if tekst:
                self.linia.emit(tekst)
