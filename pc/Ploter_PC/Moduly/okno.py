"""Układ okna i wygląd kontrolek."""

from math import cos, sin, pi

from PyQt6.QtCore import QSize, QEvent, Qt, pyqtSignal
from PyQt6.QtGui import QKeySequence, QColor, QFontDatabase, QIcon, QPainter, QPainterPath, QPen, QPixmap
from PyQt6.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QFrame, QGridLayout, QHBoxLayout, QLabel, QLineEdit,
    QMainWindow, QPlainTextEdit, QPushButton, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

from kartka import Kartka, X_MAX, Y_ESP, PAS


# Nazwa, x(t), y(t), czas w sekundach, miniatura dla kąta od 0 do 2*pi.
KRZYWE = (
    ("Okrąg", "40*cos(pi*t/5)", "40*sin(pi*t/5)", 10,
     lambda a: (40*cos(a), 40*sin(a))),
    ("Ósemka", "60*sin(2*pi*t/15)", "30*sin(4*pi*t/15)", 15,
     lambda a: (60*sin(a), 30*sin(2*a))),
    ("Serce", "64*sin(2*pi*t/25)^3",
     "52*cos(2*pi*t/25)-20*cos(4*pi*t/25)-8*cos(6*pi*t/25)-4*cos(8*pi*t/25)", 25,
     lambda a: (64*sin(a)**3, 52*cos(a)-20*cos(2*a)-8*cos(3*a)-4*cos(4*a))),
    ("Spirala", "1.75*t*cos(pi*t/4)", "1.75*t*sin(pi*t/4)", 40,
     lambda a: (70*a/(2*pi)*cos(5*a), 70*a/(2*pi)*sin(5*a))),
    ("Róża", "70*cos(4*pi*t/15)*cos(pi*t/15)", "70*cos(4*pi*t/15)*sin(pi*t/15)", 30,
     lambda a: (70*cos(4*a)*cos(a), 70*cos(4*a)*sin(a))),
    ("Lissajous", "70*sin(pi*t/5)", "50*sin(4*pi*t/15)", 30,
     lambda a: (70*sin(3*a), 50*sin(4*a))),
    ("Cykloida", "10*(2*pi*t/5-sin(2*pi*t/5)-3*pi)", "10*(1-cos(2*pi*t/5))", 15,
     lambda a: (10*(3*a-sin(3*a)-3*pi), 10*(1-cos(3*a)))),
    ("Epicykloida", "50*sin(t)-22.5*sin(10*t/3)",
     "50*cos(t)-22.5*cos(10*t/3)", 18.850,
     lambda a: (50*sin(3*a)-22.5*sin(10*a), -50*cos(3*a)+22.5*cos(10*a))),
)


def ikona_krzywej(punkt):
    trasa = QPainterPath()
    for i in range(361):
        x, y = punkt(2*pi*i/360)
        if i == 0:
            trasa.moveTo(x, -y)
        else:
            trasa.lineTo(x, -y)
    ramka = trasa.boundingRect()
    skala = min(32 / ramka.width(), 26 / ramka.height())
    obraz = QPixmap(72, 60)
    obraz.setDevicePixelRatio(2.0)
    obraz.fill(Qt.GlobalColor.transparent)
    p = QPainter(obraz)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.translate(18, 15)
    p.scale(skala, skala)
    p.translate(-ramka.center().x(), -ramka.center().y())
    p.setPen(QPen(QColor("#3489e8"), 1.35 / skala))
    p.drawPath(trasa)
    p.end()
    return QIcon(obraz)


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
        self.symulacja = Przelacznik("Symulacja")
        self.symulacja.setToolTip("Pracuj lokalnie bez połączenia z ploterem")
        self.tempo = QComboBox()
        for v in (0.5, 1, 2, 5, 10, 50):
            self.tempo.addItem(f"×{v:g}", v)
        self.tempo.setCurrentIndex(1)
        self.tempo.setToolTip("Szybkość symulacji")
        self.tempo.hide()
        self.ciemny = Przelacznik("Tryb ciemny")
        self.ciemny.setChecked(True)
        self.pokaz_panel = QPushButton("Ukryj panel sterowania")
        logo = QLabel("Ploter")
        logo.setObjectName("logo")
        self.pokaz_panel.setFixedWidth(max(self.pokaz_panel.sizeHint().width() + 24, 200))
        uklad.addLayout(wiersz(logo, self.tryb, self.adres, self.polacz,
                                self.status, None, self.symulacja, self.tempo, self.ciemny, self.pokaz_panel))

        podzial = QSplitter(Qt.Orientation.Horizontal)
        podzial.setChildrenCollapsible(False)
        uklad.addWidget(podzial, 1)
        lewa, pole = panel()
        pole.setContentsMargins(12, 6, 12, 6)
        pole.setSpacing(4)
        self.lewa = lewa
        self.pole = pole
        self.panel_napedow = QWidget()
        self.przyciski = QVBoxLayout(self.panel_napedow)
        self.przyciski.setContentsMargins(0, 6, 4, 6)
        self.przyciski.setSpacing(9)
        pole.addWidget(self.panel_napedow)
        podzial.addWidget(lewa)
        self.start = QPushButton("START")
        self.start.setMinimumWidth(108)
        self.home = QPushButton("HOME")
        self.stop = QPushButton("STOP")
        self.stop.setObjectName("stop")
        self.stan = QLabel("Brak połączenia")
        self.wyczysc = QPushButton("Wyczyść rysunek")
        self.napedy = wiersz(self.start, self.home, self.stop, self.wyczysc, self.stan, None)
        self.przyciski.addLayout(self.napedy)
        self.kartka = Kartka()
        pole.addWidget(self.kartka, 1)
        self.kursor = QLabel("Piórko poza polem")
        self.mysz = Przelacznik("Sterowanie myszą")
        self.mysz.setToolTip("Ruch myszy przesuwa pisak. Przytrzymaj lewy przycisk, aby rysować.")
        self.reczne = Przelacznik("Sterowanie ręczne")
        self.reczne.setChecked(True)
        self.pozycja = QLabel("ESP   X —   Y — mm")
        self.pozycja.setMinimumWidth(246)
        self.pisak = QLabel("Pisak —")
        self.wejscie = wiersz(self.reczne, self.mysz, None, self.kursor)
        self.przyciski.addLayout(self.wejscie)
        self.zakres = QLabel(f"A4  ·  X ±{X_MAX}, Y ±{Y_ESP} mm")
        self.zakres.setObjectName("opis")
        self.zakres.setToolTip(f"Pasy hamowania {PAS} mm")
        self.odczyty = wiersz(self.pozycja, self.pisak, None, self.zakres)
        self.przyciski.addLayout(self.odczyty)
        self.kursor.setMinimumWidth(90)

        self.prawa = QSplitter(Qt.Orientation.Vertical)
        self.prawa.setChildrenCollapsible(False)
        podzial.addWidget(self.prawa)
        self.lewa.installEventFilter(self)
        gora, zawartosc = panel()
        self.prawa.addWidget(gora)
        self.zakladki = QTabWidget()
        zawartosc.addWidget(self.zakladki)
        strona_kodu = QWidget()
        kod = QVBoxLayout(strona_kodu)
        kod.setContentsMargins(0, 8, 0, 0)
        self.zakladki.addTab(strona_kodu, "G-code")
        self.petla = Przelacznik("Zapętl")
        self.petla.setToolTip("Powtarzaj po zakończeniu programu. STOP przerywa pętlę.")
        self.przebieg = QLabel("")
        self.otworz_kod = QPushButton("Otwórz G-code")
        self.otworz_kod.setToolTip("Wczytaj plik do edytora (Ctrl+O)")
        self.otworz_kod.setShortcut(QKeySequence("Ctrl+O"))
        kod.addLayout(wiersz(self.otworz_kod, self.przebieg, None, self.petla))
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

        self.zakladki.addTab(self.formularz_krzywej(mono), "Krzywa parametryczna")

        dol, terminal = panel()
        self.prawa.addWidget(dol)
        self.wyczysc_log = QPushButton("Wyczyść")
        self.tytul_konsoli = naglowek("Konsola ESP32")
        terminal.addLayout(wiersz(self.tytul_konsoli, None, self.wyczysc_log))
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

    def formularz_krzywej(self, czcionka):
        strona = QWidget()
        uklad = QVBoxLayout(strona)
        uklad.setContentsMargins(0, 8, 0, 0)
        uklad.setSpacing(8)
        siatka = QGridLayout()
        siatka.setSpacing(6)
        for i, (nazwa, x, y, czas, punkt) in enumerate(KRZYWE):
            kafel = QPushButton(ikona_krzywej(punkt), nazwa)
            kafel.setObjectName("kafel")
            kafel.setIconSize(QSize(36, 30))
            kafel.setToolTip(f"Wstaw wzory i czas {czas} s bez uruchamiania plotera")
            kafel.clicked.connect(
                lambda _, x=x, y=y, czas=czas, nazwa=nazwa: self.wstaw_krzywa(x, y, czas, nazwa))
            siatka.addWidget(kafel, i // 3, i % 3)
            siatka.setColumnStretch(i % 3, 1)
        uklad.addLayout(siatka)
        pola = QFormLayout()
        pola.setSpacing(10)
        self.wzor_x = QLineEdit()
        self.wzor_y = QLineEdit()
        self.wzor_x.setPlaceholderText("80*sin(pi*t/6)")
        self.wzor_y.setPlaceholderText("40*sin(pi*t/3)")
        for os, pole in (("x", self.wzor_x), ("y", self.wzor_y)):
            pole.setFont(czcionka)
            pole.setClearButtonEnabled(True)
            pola.addRow(f"{os}(t) =", pole)

        self.czas_krzywej = QDoubleSpinBox()
        self.czas_krzywej.setDecimals(3)
        self.czas_krzywej.setRange(0.001, 86400)
        self.czas_krzywej.setValue(12)
        self.czas_krzywej.setSuffix(" s")
        pola.addRow("Czas T", self.czas_krzywej)
        uklad.addLayout(pola)

        opis = QLabel("W gotowych wzorach T określa tylko czas rysowania.")
        opis.setWordWrap(True)
        uklad.addWidget(opis)
        self.rysuj_krzywa = Przelacznik("Rysuj pisakiem")
        self.rysuj_krzywa.setChecked(False)
        self.rysuj_krzywa.setToolTip("Włącz, aby po dojeździe opuścić pisak. Wyłącz, aby wykonać próbę.")
        uklad.addWidget(self.rysuj_krzywa)
        uklad.addStretch()
        self.stan_krzywej = QLabel("Wysłanie wzorów nie uruchamia ruchu.")
        self.stan_krzywej.setWordWrap(True)
        self.wyslij_krzywa = QPushButton("Wyślij wzory do ESP32")
        self.start_krzywej = QPushButton("Uruchom krzywą   Ctrl+Enter")
        self.start_krzywej.setObjectName("wykonaj")
        self.start_krzywej.setToolTip("Wyślij aktualne wzory i uruchom po potwierdzeniu przez ESP32")
        uklad.addWidget(self.stan_krzywej)
        uklad.addLayout(wiersz(self.wyslij_krzywa, self.start_krzywej))
        return strona

    def wstaw_krzywa(self, x, y, czas, nazwa):
        if not self.wzor_x.isEnabled():
            return
        self.wzor_x.setText(x)
        self.wzor_y.setText(y)
        self.czas_krzywej.setValue(czas)
        for pole in (self.wzor_x, self.wzor_y):
            pole.setCursorPosition(0)
        if nazwa in ("Spirala", "Cykloida"):
            self.stan_krzywej.setText("Dłuższy czas wydłuża tor i może wyprowadzić go poza obszar roboczy.")
        else:
            self.stan_krzywej.setText("Wczytano wzory. Możesz je edytować przed wysłaniem.")
        self.wzor_x.setFocus()

    def zmien_panel(self):
        widoczny = self.prawa.isHidden()
        kierunek = QVBoxLayout.Direction
        self.pole.setDirection(kierunek.TopToBottom if widoczny else kierunek.LeftToRight)
        for grupa in (self.napedy, self.wejscie, self.odczyty):
            grupa.setDirection(kierunek.LeftToRight if widoczny else kierunek.TopToBottom)
        for opis in (self.kursor, self.pozycja):
            opis.setWordWrap(not widoczny)
        self.panel_napedow.setMaximumWidth(16777215 if widoczny else 164)
        self.panel_napedow.setMinimumWidth(0 if widoczny else 164)
        self.prawa.setVisible(widoczny)
        self.pokaz_panel.setText("Ukryj panel sterowania" if widoczny else "Pokaż panel sterowania")

    def eventFilter(self, obiekt, event):
        if obiekt is self.lewa and event.type() == QEvent.Type.Resize:
            # Wykorzystaj wolne miejsce obok A4 do wyśrodkowania kartki.
            # Na wąskim ekranie priorytet ma rozmiar arkusza.
            wymiary = event.size()
            szerokosc = (wymiary.height() - 60) * 297 / 210 + 76
            zapas = max(0, int(wymiary.width() - 194 - szerokosc))
            margines = min(168, zapas) if self.prawa.isHidden() else 0
            self.lewa.layout().setContentsMargins(12, 6, 12 + margines, 6)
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
            QTabWidget {{ background: {karta}; }}
            QTabWidget::pane {{ border: none; background: {karta}; }}
            QTabWidget QStackedWidget {{ background: {karta}; }}
            QTabBar::tab {{ background: {guzik}; padding: 8px 14px; color: {opis}; }}
            QTabBar::tab:selected {{ color: {tekst}; border-bottom: 2px solid #438fff; }}
            QPlainTextEdit, QLineEdit, QComboBox, QDoubleSpinBox {{
                background: {pole}; border: 1px solid {linia}; border-radius: 6px;
                padding: 7px; selection-background-color: #3067a9; selection-color: white;
            }}
            QComboBox QAbstractItemView {{ background: {karta}; color: {tekst}; }}
            QLineEdit:focus, QPlainTextEdit:focus, QDoubleSpinBox:focus {{ border-color: #438fff; }}
            QPushButton {{ background: {guzik}; padding: 8px 12px; border-radius: 6px; font-weight: 600; }}
            QPushButton:hover {{ background: {hover}; }}
            QPushButton#kafel {{ padding: 4px; border: 1px solid {linia}; }}
            QPushButton#kafel:hover, QPushButton#kafel:focus {{ border-color: #438fff; }}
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
