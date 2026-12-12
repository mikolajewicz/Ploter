"""Połączenie z ploterem. Qt obsługuje odczyt i zapis bez blokowania okna."""

from time import monotonic

from PyQt6.QtCore import QObject, QIODevice, QTimer, pyqtSignal
from PyQt6.QtNetwork import QAbstractSocket, QTcpSocket
from PyQt6.QtSerialPort import QSerialPort


class Lacze(QObject):
    linia = pyqtSignal(str)
    polaczono = pyqtSignal()
    rozlaczono = pyqtSignal(str)

    def __init__(self, parent):
        super().__init__(parent)
        self.port = None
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

    def gotowe(self):
        if self.tryb == "Wi-Fi":
            self.port.setSocketOption(QAbstractSocket.SocketOption.LowDelayOption, 1)
        self.polaczone = True
        self.ostatni_odbior = monotonic()
        self.polaczono.emit()

    def blad(self, kod=None):
        if self.sender() is self.port and self.port is not None:
            if kod != QSerialPort.SerialPortError.NoError:
                self.zamknij(self.port.errorString())

    def zamknij(self, powod="Rozłączono"):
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
        if self.port is None:
            if cisza > 2:
                self.otworz()
        elif cisza > (6 if self.tryb == "Wi-Fi" else 20):
            self.zamknij("Brak odpowiedzi ESP32")
        elif self.polaczone and cisza > 1:
            self.wyslij(b"PING\n")

    def wyslij(self, dane):
        if not self.polaczone:
            return False
        if self.port.write(dane) != len(dane):
            self.zamknij("Niepełny zapis do ESP32")
            return False
        return self.polaczone

    def odbierz(self):
        if self.sender() is not self.port:
            return
        self.ostatni_odbior = monotonic()
        self.bufor.extend(bytes(self.port.readAll()))
        while b"\n" in self.bufor and self.polaczone:
            wiersz, _, self.bufor = self.bufor.partition(b"\n")
            tekst = wiersz.decode("utf-8", errors="replace").strip()
            if tekst:
                self.linia.emit(tekst)
