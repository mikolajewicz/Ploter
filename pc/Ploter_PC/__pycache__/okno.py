"""Układ okna i wygląd kontrolek."""

from PyQt6.QtCore import QEvent, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFontDatabase, QPainter
from PyQt6.QtWidgets import (
    QBoxLayout, QCheckBox, QComboBox, QFrame, QHBoxLayout, QLabel, QLineEdit,
    QMainWindow, QPlainTextEdit, QPushButton, QSplitter, QVBoxLayout, QWidget,
)

from kartka import Kartka


class Przelacznik(QCheckBox):
    def paintEvent(self, event):
        super().paintEvent(event)
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("white"))
        x = 12 if self.isChecked() else 3
        p.drawEllipse(x, (self.height() - 10) // 2, 10, 10)


class Edytor(QPlainTextEdit):
    uruchom = pyqtSignal()

    def keyPressEvent(self, event):
        enter = event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter)
        if enter and event.modifiers() & Qt.KeyboardModifier.ControlModifier:
            if not event.isAutoRepeat():
                self.uruchom.emit()
            event.accept()
            return
        super().keyPressEvent(event)  # m.in. Ctrl+Z, Ctrl+Y i wklejanie


def wiersz(*elementy):
    uklad = QHBoxLayout()
    uklad.setSpacing(8)
    for element in elementy:
        if element is None:
            uklad.addStretch()
        else:
            uklad.addWidget(element)
    return uklad


def panel():
    ramka = QFrame()
    ramka.setObjectName("panel")
    uklad = QVBoxLayout(ramka)
    uklad.setContentsMargins(15, 13, 15, 13)
    uklad.setSpacing(10)
    return ramka, uklad


def naglowek(tekst):
    label = QLabel(tekst)
    label.setObjectName("naglowek")
    return label


class Okno(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Ploter  /  ESP32")
        self.resize(1340, 820)
        obszar = QWidget()
        self.setCentralWidget(obszar)
        uklad = QVBoxLayout(obszar)
        uklad.setContentsMargins(12, 6, 12, 6)
        uklad.setSpacing(6)

        self.tryb = QComboBox()
        self.tryb.addItems(["Wi-Fi", "USB"])
        self.adres = QLineEdit("ploter-esp32.local")
        self.adres.setFixedWidth(185)
        self.adres.setToolTip("Nazwa hosta lub IP (TCP 5000) albo port USB (115200)")
        self.polacz = QPushButton("Połącz")
        self.status = QLabel("Rozłączono")
        self.status.setMinimumWidth(118)
        self.ciemny = Przelacznik("Tryb ciemny")
        self.ciemny.setChecked(True)
        self.pokaz_panel = QPushButton("Ukryj panel")
        logo = QLabel("Ploter")
        logo.setObjectName("logo")
        self.pokaz_panel.setFixedWidth(max(self.pokaz_panel.sizeHint().width(), 116))
        uklad.addLayout(wiersz(logo, self.tryb, self.adres, self.polacz,
                                self.status, None, self.ciemny, self.pokaz_panel))

        podzial = QSplitter(Qt.Orientation.Horizontal)
        podzial.setChildrenCollapsible(False)
        uklad.addWidget(podzial, 1)
        lewa, pole = panel()
        pole.setContentsMargins(12, 6, 12, 6)
        pole.setSpacing(4)
        self.lewa = lewa
        podzial.addWidget(lewa)
        self.start = QPushButton("START")
        self.home = QPushButton("HOME")
        self.stop = QPushButton("STOP")
        self.stop.setObjectName("stop")
        self.stan = QLabel("Brak połączenia")
        self.wyczysc = QPushButton("Wyczyść rysunek")
        self.start.setMinimumWidth(88)
        pole.addLayout(wiersz(self.start, self.home, self.stop, self.wyczysc, self.stan, None))
        self.kartka = Kartka()
        pole.addWidget(self.kartka, 1)
        self.kursor = QLabel("Piórko poza polem")
        self.kursor.setMinimumWidth(100)
        self.kursor.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.mysz = Przelacznik("Sterowanie myszą")
        self.mysz.setToolTip("Ruch myszy przesuwa pisak. Przytrzymaj lewy przycisk, aby rysować.")
        self.reczne = Przelacznik("Sterowanie ręczne")
        self.reczne.setChecked(True)
        self.pozycja = QLabel("ESP   X —   Y — mm")
        self.pisak = QLabel("Pisak —")
        self.odczyty = wiersz(self.pozycja, self.pisak)
        sterowanie = wiersz(self.reczne, self.mysz, None, self.kursor)
        self.stopka = QBoxLayout(QBoxLayout.Direction.BottomToTop)
        self.stopka.setSpacing(5)
        self.stopka.addLayout(sterowanie)
        self.stopka.addLayout(self.odczyty)
        pole.addLayout(self.stopka)
        self.stan.setToolTip("A4 297 × 210 mm  ·  Pasy hamowania 5 mm  ·  X ±130 mm, Y ±95 mm")
        self.lewa.installEventFilter(self)

        self.prawa = QSplitter(Qt.Orientation.Vertical)
        self.prawa.setChildrenCollapsible(False)
        podzial.addWidget(self.prawa)
        gora, kod = panel()
        self.prawa.addWidget(gora)
        self.petla = Przelacznik("Zapętl")
        self.petla.setToolTip("Powtarzaj po zakończeniu programu. STOP przerywa pętlę.")
        self.przebieg = QLabel("")
        kod.addLayout(wiersz(naglowek("G-code"), self.przebieg, None, self.petla))
        mono = QFontDatabase.systemFont(QFontDatabase.SystemFont.FixedFont)
        mono.setPointSize(11)
        self.edytor = Edytor()
        self.edytor.setFont(mono)
        self.edytor.setLineWrapMode(QPlainTextEdit.LineWrapMode.NoWrap)
        self.edytor.setPlaceholderText("Wpisz lub wklej G-code…")
        kod.addWidget(self.edytor)
        self.zapisz = QPushButton("Wyślij")
        self.zapisz.setToolTip("Zapisz kod w ESP32 bez uruchamiania")
        self.z_esp = QPushButton("Uruchom z ESP")
        self.wykonaj = QPushButton("Uruchom   Ctrl+Enter")
        self.wykonaj.setObjectName("wykonaj")
        self.wykonaj.setToolTip("Wyślij kod z edytora i uruchom po potwierdzeniu zapisu")
        kod.addLayout(wiersz(self.zapisz, self.z_esp, self.wykonaj))

        dol, terminal = panel()
        self.prawa.addWidget(dol)
        self.wyczysc_log = QPushButton("Wyczyść")
        terminal.addLayout(wiersz(naglowek("Konsola ESP32"), None, self.wyczysc_log))
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(1500)
        mono.setPointSize(10)
        self.log.setFont(mono)
        terminal.addWidget(self.log)
        self.komenda = QLineEdit()
        self.komenda.setFont(mono)
        self.komenda.setPlaceholderText("Polecenie ESP32…")
        self.wyslij = QPushButton("Wyślij ↵")
        terminal.addLayout(wiersz(self.komenda, self.wyslij))
        podzial.setSizes([850, 455])
        self.prawa.setSizes([430, 290])
        self.pokaz_panel.clicked.connect(self.zmien_panel)
        self.wyczysc_log.clicked.connect(self.log.clear)
        self.wyczysc.clicked.connect(self.kartka.wyczysc)
        self.kartka.odczyt.connect(self.kursor.setText)
        self.ciemny.toggled.connect(self.motyw)
        self.motyw(True)

    def zmien_panel(self):
        widoczny = self.prawa.isHidden()
        self.prawa.setVisible(widoczny)
        self.pokaz_panel.setText("Ukryj panel" if widoczny else "Pokaż panel")

    def eventFilter(self, obiekt, event):
        if obiekt is self.lewa and event.type() == QEvent.Type.Resize:
            # Przełączniki zostają na dole po lewej. Przy mniejszej szerokości
            # tylko współrzędne ESP przechodzą do wiersza nad nimi.
            kierunek = QBoxLayout.Direction
            szeroko = event.size().width() >= 970
            self.stopka.setDirection(kierunek.LeftToRight if szeroko else kierunek.BottomToTop)
        return super().eventFilter(obiekt, event)

    def motyw(self, ciemny):
        self.kartka.ciemny = ciemny
        self.kartka.update()
        if ciemny:
            tlo, karta, pole, linia = "#0c121c", "#151f2c", "#0f1723", "#314154"
            tekst, opis, guzik, hover = "#eef3fa", "#9eb0c7", "#243347", "#334962"
        else:
            tlo, karta, pole, linia = "#e9eef4", "#ffffff", "#f6f9fc", "#ccd7e4"
            tekst, opis, guzik, hover = "#142239", "#536780", "#ecf1f7", "#dce6f2"
        self.setStyleSheet(f"""
            QMainWindow {{ background: {tlo}; }}
            QWidget {{ color: {tekst}; }}
            QFrame#panel {{ background: {karta}; border: 1px solid {linia}; border-radius: 12px; }}
            QLabel#logo {{ font-size: 23px; font-weight: bold; padding-right: 16px; }}
            QLabel#naglowek {{ font-size: 17px; font-weight: bold; }}
            QLabel#opis {{ color: {opis}; font-size: 12px; }}
            QPlainTextEdit, QLineEdit, QComboBox {{
                background: {pole}; border: 1px solid {linia}; border-radius: 6px;
                padding: 7px; selection-background-color: #3067a9; selection-color: white;
            }}
            QComboBox QAbstractItemView {{ background: {karta}; color: {tekst}; }}
            QLineEdit:focus, QPlainTextEdit:focus {{ border-color: #438fff; }}
            QPushButton {{ background: {guzik}; padding: 8px 12px; border-radius: 6px; font-weight: 600; }}
            QPushButton:hover {{ background: {hover}; }}
            QPushButton#stop {{ background: #c63748; color: white; }}
            QPushButton#wykonaj {{ background: #2865cc; color: white; }}
            QPushButton:pressed {{ padding-top: 9px; padding-bottom: 7px; }}
            QCheckBox {{ spacing: 6px; }}
            QCheckBox::indicator {{
                width: 23px; height: 14px; border-radius: 8px;
                background-color: {linia}; border: 1px solid {opis};
            }}
            QCheckBox::indicator:checked {{
                background: #188460; border: 1px solid #21bc89;
                image: none;
            }}
            QCheckBox:checked {{ color: {"#62e3bc" if ciemny else "#11684a"}; }}
            QScrollBar:vertical {{ border: none; background: {pole}; width: 9px; }}
            QScrollBar::handle:vertical {{ background: {linia}; border-radius: 4px; min-height: 20px; }}
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {{ height: 0; }}
            QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {{ background: none; }}
            QSplitter::handle {{ background: {tlo}; width: 11px; height: 11px; }}
        """)
