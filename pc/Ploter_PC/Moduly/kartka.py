"""Podgląd A4. Współrzędne w milimetrach względem środka arkusza."""

from time import monotonic

from PyQt6.QtCore import QEvent, QLineF, QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QColor, QInputDevice, QPainter, QImage, QPen
from PyQt6.QtWidgets import QApplication, QWidget

X_MAX = 130
Y_ESP = 100  # Wpisz 95, jeśli taki limit ma followTarget() na ESP32.
PAS = 5      # Szerokość każdej strefy hamowania w mm.
Y_MAX = Y_ESP + PAS
A4 = QRectF(-148.5, -105, 297, 210)
POLE = QRectF(-X_MAX, -Y_ESP, 2 * X_MAX, 2 * Y_ESP)
POLE_Z_PASAMI = POLE.adjusted(-PAS, -PAS, PAS, PAS)


SIATKA = [QPointF(x, y) for x in range(-X_MAX, X_MAX + 1, 10)
          for y in range(-100, 101, 10)]


class Kartka(QWidget):
    probka = pyqtSignal(float, float, float, bool)
    odczyt = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(360, 270)
        self.setMouseTracking(True)
        self.setAttribute(Qt.WidgetAttribute.WA_TabletTracking)
        QApplication.instance().installEventFilter(self)
        self.ciemny = True
        self.mysz = False
        self.aktywna = False
        self.w_polu = False
        self.nacisk = False
        self.oczekuje = None
        self.cel = None
        self.dojazd_do = 0.0
        self.w_celu = 0
        self.ostatnia_wysylka = 0
        self.ostatnia_pozycja = None
        self.koncowka = None
        self.opuszczony = False
        self.wyczysc()
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.wyslij_probke)
        self.timer.start(10)

    def wyczysc(self):
        # Stały koszt rysowania, również po kilku minutach pracy.
        self.slad = QImage(297 * 6, 210 * 6, QImage.Format.Format_ARGB32_Premultiplied)
        self.slad.fill(Qt.GlobalColor.transparent)
        self.rysunek = self.slad.copy()
        self.ostatni = None
        self.ostatni_esp = None
        self.update()

    def odcinek(self, obraz, poczatek, koniec, kolor, grubosc):
        p = QPainter(obraz)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.translate(obraz.width() / 2, obraz.height() / 2)
        p.scale(6, -6)
        p.setPen(QPen(QColor(kolor), grubosc))
        p.drawLine(poczatek, koniec)
        p.end()

    def pisak(self, dol):
        self.opuszczony = dol
        self.ostatni_esp = self.koncowka if dol else None
        self.update()

    def pozycja(self, x, y):
        self.ostatnia_pozycja = monotonic()
        punkt = QPointF(x, y)
        if self.dojazd_do:
            # Kilka kolejnych POS odróżnia dojazd od przejechania przez cel.
            odleglosc = QLineF(punkt, QPointF(*self.cel[:2])).length()
            self.w_celu = self.w_celu + 1 if odleglosc <= 0.5 else 0
            if self.w_celu >= 5:
                self.opusc()
        if self.opuszczony:
            if self.ostatni_esp is None:
                self.ostatni_esp = punkt
            elif QLineF(self.ostatni_esp, punkt).length() >= 0.3:
                self.odcinek(self.rysunek, self.ostatni_esp, punkt, "#438fff", 0.75)
                self.ostatni_esp = punkt
        if self.koncowka != punkt:
            self.koncowka = punkt
            self.update()

    def srodek(self):
        return QPointF(self.width() / 2, self.height() / 2)

    def skala(self):
        return min((self.width() - 76) / 297, (self.height() - 46) / 210)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        s = self.skala()
        p.translate(self.srodek())
        p.save()
        p.scale(s, -s)
        p.fillRect(A4, QColor("#1c2736" if self.ciemny else "#ffffff"))
        p.setPen(QPen(QColor("#405065" if self.ciemny else "#ced6e2"), 0))
        p.drawRect(A4)
        tlo = QColor("#111c2a" if self.ciemny else "#f7faff")
        p.fillRect(POLE_Z_PASAMI, tlo)
        p.fillRect(POLE_Z_PASAMI, QColor(236, 165, 44, 90))
        p.fillRect(POLE, tlo)
        p.drawPoints(SIATKA)
        p.setPen(QPen(QColor("#465d74" if self.ciemny else "#bacadc"), 0, Qt.PenStyle.DashLine))
        p.drawLine(-X_MAX, 0, X_MAX, 0)
        p.drawLine(0, -Y_MAX, 0, Y_MAX)
        p.setPen(QPen(QColor("#449b9e"), 0))
        p.drawRect(POLE_Z_PASAMI)
        p.setClipRect(A4)
        p.save()
        p.scale(1, -1)  # Obrazy mają początek w lewym górnym rogu.
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform)
        p.drawImage(A4, self.slad)
        p.drawImage(A4, self.rysunek)
        p.restore()
        if self.koncowka is not None:
            p.setBrush(QColor("#438fff" if self.opuszczony else "#20c68b"))
            p.setPen(QPen(QColor("#ffffff"), 1.4 / s))
            p.drawEllipse(self.koncowka, 5 / s, 5 / s)
        p.restore()
        p.setPen(QColor("#96a9be" if self.ciemny else "#52637b"))
        for strona in (-1, 1):
            for x in (-130, -100, -50, 0, 50, 100, 130):
                y = strona * (105 * s + 12)
                p.drawText(QRectF(x * s - 19, y - 10, 38, 20),
                           Qt.AlignmentFlag.AlignCenter, str(x))
            for y in (-100, -50, 0, 50, 100):
                x = strona * (148.5 * s + 19)
                p.drawText(QRectF(x - 19, -y * s - 10, 38, 20),
                           Qt.AlignmentFlag.AlignCenter, str(y))

    def wskaz(self, pozycja, nacisk):
        delta = (pozycja - self.srodek()) / self.skala()
        x, y = delta.x(), -delta.y()
        opis = f"X {x:.1f}   Y {y:.1f} mm    Nacisk {nacisk:.3f}"
        if not POLE_Z_PASAMI.contains(QPointF(x, y)):
            self.dokoncz_ruch()
            self.odczyt.emit(opis + "    Poza polem")
            return
        # W pasie kursor może nadal poruszać się wzdłuż krawędzi.
        x = max(-X_MAX, min(X_MAX, x))
        y = max(-Y_ESP, min(Y_ESP, y))
        punkt = QPointF(x, y)
        self.odczyt.emit(opis)
        if nacisk > 0.01:
            if self.ostatni is not None:
                self.odcinek(self.slad, self.ostatni, punkt, "#8295aa", 0.55)
                self.update()
            self.ostatni = punkt
        else:
            self.ostatni = None
        if self.aktywna:
            # Nie gubimy krótkich kliknięć i puszczenia przycisku między próbkami.
            zmiana = self.w_polu and self.nacisk != (nacisk > 0.01)
            self.nacisk = nacisk > 0.01
            self.dojazd_do = 0.0
            self.cel = (x, y, nacisk, True)
            self.oczekuje = self.cel
            wyslij_teraz = zmiana or not self.w_polu
            self.w_polu = True
            if wyslij_teraz:
                self.wyslij_probke()

    def dokoncz_ruch(self):
        self.ostatni = None
        if not self.w_polu:
            return

        # Użyj ostatniej próbki z pola, nawet jeżeli timer jeszcze jej nie wysłał.
        x, y = self.cel[:2]
        self.w_polu = False
        self.w_celu = 0
        self.dojazd_do = monotonic() + 3.0
        self.cel = (x, y, 0.0, True)
        self.oczekuje = self.cel
        self.wyslij_probke()

    def wyslij_probke(self):
        teraz = monotonic()
        # ESP wygasza cel po 500 ms. Odświeżaj go tylko przy bieżących POS.
        swieze_pos = self.ostatnia_pozycja is not None and teraz - self.ostatnia_pozycja < 0.25
        if self.dojazd_do and self.oczekuje is None:
            if teraz >= self.dojazd_do or not swieze_pos:
                self.opusc()
                return
        if self.cel and swieze_pos and teraz - self.ostatnia_wysylka >= 0.1:
            self.oczekuje = self.cel
        if self.oczekuje is not None:
            probka = self.oczekuje
            self.oczekuje = None
            self.ostatnia_wysylka = teraz
            self.probka.emit(*probka)

    def opusc(self):
        self.dojazd_do = 0.0
        self.cel = None
        self.ostatni = None
        self.oczekuje = None
        if self.w_polu:
            self.w_polu = False
            self.probka.emit(0, 0, 0, False)

    def eventFilter(self, obiekt, event):
        if event.type() in (QEvent.Type.TabletLeaveProximity, QEvent.Type.ApplicationDeactivate):
            self.dokoncz_ruch()
        return False

    def leaveEvent(self, event):
        self.dokoncz_ruch()
        self.odczyt.emit("Kursor poza obszarem")

    def tabletEvent(self, event):
        nacisk = 0 if event.type() == QEvent.Type.TabletRelease else event.pressure()
        self.wskaz(event.position(), nacisk)
        event.accept()

    def ruch_myszy(self, event):
        typ = event.pointingDevice().type()
        if self.mysz and typ in (QInputDevice.DeviceType.Mouse, QInputDevice.DeviceType.TouchPad):
            wcisniety = bool(event.buttons() & Qt.MouseButton.LeftButton)
            self.wskaz(event.position(), float(wcisniety))

    mouseMoveEvent = ruch_myszy
    mousePressEvent = ruch_myszy
    mouseReleaseEvent = ruch_myszy
