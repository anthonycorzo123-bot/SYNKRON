import math
import time

from PyQt6.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt6.QtGui import QColor, QFont, QPainter, QPen
from PyQt6.QtWidgets import QWidget

from simulador import HOJA_LLAVE, X_CARA_TRASERA, X_ENTRA, X_IN_DEF, X_LIBRE

D_DISCO_MM = 80.0
RANURA_MM = (34.0, 10.0)
LLAVE_MM = (30.0, 6.0)
LARGO_LLAVE_MM = 82.0
FONDO = QColor("#14171c")
TEXTO = QColor("#d7dbe2")
VERDE, AMBAR, ROJO, GRIS, AZUL = QColor("#34c77b"), QColor("#f0b429"), QColor("#e5484d"), QColor("#8a8f98"), QColor("#5aa9e6")


def color_error(ef, lim_ok=4.0, lim_mal=8.0):
    if ef is None or math.isnan(ef):
        return GRIS
    a = abs(ef)
    return VERDE if a < lim_ok else AMBAR if a < lim_mal else ROJO


class Vista(QWidget):
    def __init__(self, titulo):
        super().__init__()
        self.titulo = titulo
        self.setMinimumSize(260, 220)
        self.sis = 0
        self.t_recv = time.perf_counter()
        self.reloj = QTimer(self)
        self.reloj.timeout.connect(self.update)
        self.reloj.start(16)

    def marco(self, p):
        p.fillRect(self.rect(), FONDO)
        p.setPen(TEXTO)
        p.setFont(QFont("Segoe UI", 10, QFont.Weight.Bold))
        p.drawText(QPointF(10, 18), self.titulo)
        if self.sis == 2:
            p.setPen(QPen(ROJO, 4))
            p.drawRect(self.rect().adjusted(2, 2, -2, -2))
            p.setFont(QFont("Segoe UI", 14, QFont.Weight.Bold))
            p.setPen(ROJO)
            p.drawText(QRectF(0, 4, self.width() - 10, 24), Qt.AlignmentFlag.AlignRight, "PARO")


class VistaFrente(Vista):
    def __init__(self):
        super().__init__("Vista frontal: llave y disco")
        self.th1 = self.thd = self.w1 = self.wd = 0.0
        self.ef = float("nan")

    def actualizar(self, th1, thd, w1, wd, ef, sis):
        self.th1, self.thd, self.w1, self.wd, self.ef, self.sis = th1, thd, w1, wd, ef, sis
        self.t_recv = time.perf_counter()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.marco(p)
        dt = min(time.perf_counter() - self.t_recv, 0.1)
        a1 = self.th1 + math.degrees(self.w1) * dt
        ad = self.thd + math.degrees(self.wd) * dt
        cx, cy = self.width() / 2, self.height() / 2 + 6
        r = 0.40 * min(self.width(), self.height() - 30)
        esc = 2 * r / D_DISCO_MM
        p.setPen(QPen(QColor("#3a3f47"), 2))
        p.setBrush(QColor("#2a2f37"))
        for ang in (90, 210, 330):
            q = math.radians(ang)
            p.drawEllipse(QPointF(cx + 1.12 * r * math.cos(q), cy - 1.12 * r * math.sin(q)), 0.09 * r, 0.09 * r)
        p.translate(cx, cy)
        p.save()
        p.rotate(-ad)
        p.setPen(QPen(QColor("#9aa3ad"), 2))
        p.setBrush(QColor("#5b6470"))
        p.drawEllipse(QPointF(0, 0), r, r)
        p.setPen(QPen(QColor("#9aa3ad"), 1))
        p.drawLine(QPointF(0.62 * r, 0), QPointF(0.95 * r, 0))
        L, A = RANURA_MM[0] * esc, RANURA_MM[1] * esc
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#0b0d10"))
        p.drawRect(QRectF(-L / 2, -A / 2, L, A))
        p.restore()
        p.save()
        p.rotate(-a1)
        L, A = LLAVE_MM[0] * esc, LLAVE_MM[1] * esc
        c = QColor(color_error(self.ef))
        c.setAlpha(210)
        p.setPen(QPen(c.lighter(130), 2))
        p.setBrush(c)
        p.drawRect(QRectF(-L / 2, -A / 2, L, A))
        p.restore()
        p.setBrush(QColor("#c9ced6"))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawEllipse(QPointF(0, 0), 3, 3)
        p.resetTransform()
        p.setPen(TEXTO)
        p.setFont(QFont("Segoe UI", 9))
        txt = "error: --" if math.isnan(self.ef) else f"error de fase: {self.ef:+.1f}°"
        p.drawText(QRectF(8, self.height() - 22, self.width() - 16, 18), Qt.AlignmentFlag.AlignLeft,
                   f"llave {a1 % 360:5.1f}°   disco {ad % 360:5.1f}°")
        p.setPen(color_error(self.ef))
        p.drawText(QRectF(8, self.height() - 22, self.width() - 16, 18), Qt.AlignmentFlag.AlignRight, txt)
        p.end()


class VistaLado(Vista):
    def __init__(self):
        super().__init__("Vista lateral: cremallera y disco")
        self.x2 = 0.0
        self.est = 0
        self.ef = float("nan")
        self.x_in = X_IN_DEF

    def actualizar(self, x2, est, ef, sis):
        self.x2, self.est, self.ef, self.sis = x2, est, ef, sis
        self.t_recv = time.perf_counter()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.marco(p)
        x0, x1 = -58.0, 62.0
        w, h = self.width(), self.height()
        esc = (w - 30) / (x1 - x0)
        X = lambda mm: 15 + (mm - x0) * esc
        cy = h / 2 + 4
        p.setPen(QPen(QColor("#3a3f47"), 1))
        p.drawLine(QPointF(X(x0), cy + 0.30 * h), QPointF(X(x1), cy + 0.30 * h))
        p.setBrush(QColor("#5b6470"))
        p.setPen(QPen(QColor("#9aa3ad"), 2))
        p.drawRect(QRectF(X(X_ENTRA), cy - 0.32 * h, (X_CARA_TRASERA - X_ENTRA) * esc, 0.64 * h))
        p.setBrush(QColor("#0b0d10"))
        p.setPen(Qt.PenStyle.NoPen)
        p.drawRect(QRectF(X(X_ENTRA), cy - 0.08 * h, (X_CARA_TRASERA - X_ENTRA) * esc, 0.16 * h))
        dentro = X_ENTRA < self.x2 < X_LIBRE
        if not dentro:
            c = AZUL
        else:
            c = VERDE if (not math.isnan(self.ef) and abs(self.ef) < 5.0) else ROJO
        alto = 0.10 * h
        punta = self.x2
        p.setBrush(c)
        p.setPen(QPen(c.lighter(130), 1))
        p.drawRect(QRectF(X(punta - HOJA_LLAVE), cy - alto / 2, HOJA_LLAVE * esc, alto))
        cola = punta - LARGO_LLAVE_MM
        p.setPen(QPen(QColor("#c9ced6"), 4))
        p.drawLine(QPointF(X(punta - HOJA_LLAVE), cy), QPointF(X(cola + 10), cy))
        p.setBrush(QColor("#7d5a3a"))
        p.setPen(QPen(QColor("#a07a52"), 1))
        p.drawRect(QRectF(X(cola), cy - 0.22 * h, 10 * esc, 0.44 * h))
        p.setFont(QFont("Segoe UI", 8))
        for mm, txt, col in ((X_ENTRA, "entra", GRIS), (X_LIBRE, "libre", GRIS)):
            p.setPen(QPen(col, 1, Qt.PenStyle.DashLine))
            p.drawLine(QPointF(X(mm), cy - 0.40 * h), QPointF(X(mm), cy + 0.36 * h))
            p.setPen(col)
            p.drawText(QPointF(X(mm) + 3, cy - 0.34 * h), txt)
        p.setPen(TEXTO)
        p.setFont(QFont("Segoe UI", 9))
        nombres = ("retraída", "avanzando", "atravesada", "regresando", "abortando", "recuperando")
        p.drawText(QRectF(8, h - 22, w - 16, 18), Qt.AlignmentFlag.AlignLeft,
                   f"M2: {self.x2:5.1f} mm   ·   {nombres[self.est] if 0 <= self.est < 6 else ''}")
        if dentro:
            p.setPen(c)
            p.drawText(QRectF(8, h - 22, w - 16, 18), Qt.AlignmentFlag.AlignRight,
                       "llave dentro: OK" if c == VERDE else "llave dentro: ¡error > 5°!")
        p.end()
