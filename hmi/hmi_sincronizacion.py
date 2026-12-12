import csv
import os
import re
import sys
import tempfile
import time
from collections import deque
from datetime import datetime

import numpy as np
import pyqtgraph as pg
import serial
from PyQt6.QtCore import QPointF, Qt, QTimer
from PyQt6.QtGui import QAction, QColor, QKeySequence, QPainter, QPen, QPixmap, QShortcut
from PyQt6.QtWidgets import (QAbstractSpinBox, QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFrame, QGridLayout,
                             QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow, QMenu, QMessageBox, QPlainTextEdit,
                             QPushButton, QSpinBox, QSplitter, QTableWidget, QTableWidgetItem, QTabWidget, QToolButton,
                             QVBoxLayout, QWidget)

from enlace import NOMBRE_SIM, EnlaceSerial, EnlaceSimulador, puertos
from simulador import CARRERA, REL, X_ENTRA, X_IN_DEF, X_LIBRE
from vista import VistaFrente, VistaLado

try:
    from vista3d import Vista3D
except ImportError:
    Vista3D = None

BAUDIOS = 921600
VENTANA_S = 20.0
if getattr(sys, "frozen", False):
    RAIZ = sys._MEIPASS
    DIR_DATOS = os.path.join(os.path.expanduser("~"), "Documents", "HMI_Sincronizacion")
else:
    RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    DIR_DATOS = os.path.join(RAIZ, "datos", "hmi")
DIR_3D = os.path.join(RAIZ, "impresion", "3d")
CAMPOS = "t_ms,sis,modo,est,w1,w3,w_disco,e_fase_deg,x2_mm,u1,u2,u3,paro,th1_deg,thd_deg".split(",")
BASALTO, HUESO, GLACIAR = "#24272b", "#e9e3d7", "#a7d8ea"
SIS = {0: ("DESARMADO", "#b9b3a8", "rgba(255,255,255,0.04)"), 1: ("LISTO", "#7fd6a4", "rgba(127,214,164,0.12)"),
       2: ("PARO", "#ff7a7a", "rgba(255,90,90,0.22)")}
ACENTO = GLACIAR
EST = ("Retraída", "Avanzando", "Atravesada", "Regresando", "Abortando", "Recuperando")
ESTRATEGIAS = (("a", "a) Maestro–esclavo"), ("b", "b) Maestro virtual"), ("c", "c) Sentidos contrarios"), ("d", "d) Encuentro planificado"))
PRUEBAS = (("1", "1 · M1 velocidad"), ("3", "3 · M3 velocidad"), ("4", "4 · M1 cascada"), ("2", "2 · M2 posición (exige cero M2)"),
           ("s", "s · Sincronización 6 s"))
RE_FIN = re.compile(r"Prueba (\d+) terminada: (.*?)\.(?: Error de fase: ([\d.]+) grados rms, ([\d.]+) maximo)?")
ESTILO = """
QMainWindow, QWidget#central { background: qlineargradient(x1:0, y1:0, x2:1, y2:1, stop:0 #2a2d31, stop:0.6 #222528, stop:1 #1b1d20); }
QWidget { color: #e9e3d7; font-family: 'Segoe UI'; font-size: 10pt; }
QLabel, QCheckBox { background: transparent; }
QLabel#seccion { color: #e9e3d7; font-weight: 600; padding: 8px 2px 3px 4px; }
QLabel#nota { color: #a8a296; font-size: 9pt; }
QLabel#titulo_graf { color: #e9e3d7; font-size: 10pt; }
QFrame#panel { background: rgba(255, 255, 255, 0.03); border: 1px solid rgba(233, 227, 215, 0.10); border-radius: 10px; }
QFrame#panel_graf { background: #202326; border: 1px solid rgba(233, 227, 215, 0.10); border-radius: 10px; }
QPushButton, QToolButton {
  background: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 rgba(255,255,255,0.11), stop:0.5 rgba(255,255,255,0.05), stop:1 rgba(255,255,255,0.03));
  border: 1px solid rgba(255,255,255,0.12); border-top-color: rgba(255,255,255,0.28); border-radius: 7px; padding: 7px 10px; color: #e9e3d7; }
QPushButton:hover, QToolButton:hover { background: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 rgba(255,255,255,0.17), stop:1 rgba(255,255,255,0.06)); border-color: rgba(255,255,255,0.20); border-top-color: rgba(255,255,255,0.36); }
QPushButton:pressed { background: rgba(255,255,255,0.04); }
QPushButton:disabled { color: rgba(233,227,215,0.40); background: rgba(255,255,255,0.03); border-color: rgba(255,255,255,0.07); }
QPushButton:checked { background: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 rgba(167,216,234,0.32), stop:1 rgba(167,216,234,0.16)); border-color: rgba(167,216,234,0.55); }
QPushButton#primario { background: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 rgba(196,232,245,0.97), stop:0.5 rgba(167,216,234,0.93), stop:1 rgba(136,196,219,0.90));
  color: #1d2124; border: 1px solid rgba(167,216,234,0.9); border-top-color: rgba(255,255,255,0.75); font-weight: 600; }
QPushButton#primario:hover { background: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 #d6f0f9, stop:1 #a7d8ea); }
QPushButton#primario:disabled { background: rgba(167,216,234,0.32); color: rgba(233,227,215,0.55); border-color: rgba(167,216,234,0.30); }
QPushButton#parada { background: qlineargradient(x1:0, y1:0, x2:0, y2:1, stop:0 rgba(247,242,233,0.98), stop:0.5 rgba(233,227,215,0.95), stop:1 rgba(214,205,189,0.93));
  color: #24272b; border: 1px solid rgba(233,227,215,0.9); border-top-color: rgba(255,255,255,0.85); font-weight: 700; font-size: 11pt; }
QPushButton#parada:hover { background: #f7f2e9; }
QPushButton#parada:disabled { background: rgba(233,227,215,0.30); color: rgba(36,39,43,0.70); border-color: rgba(233,227,215,0.30); }
QPushButton#paro:checked { background: rgba(255,90,90,0.55); border-color: #ff7a7a; }
QToolButton { padding: 4px 7px; font-size: 12pt; }
QToolButton::menu-indicator { image: none; }
QToolButton#expandir { background: transparent; border: none; color: #b9b3a8; font-size: 11pt; padding: 0 4px; }
QToolButton#expandir:hover { color: #a7d8ea; }
QComboBox, QDoubleSpinBox, QSpinBox, QLineEdit { background: rgba(0,0,0,0.22); border: 1px solid rgba(233,227,215,0.14); border-radius: 7px; padding: 5px 7px;
  selection-background-color: rgba(167,216,234,0.35); }
QComboBox:focus, QDoubleSpinBox:focus, QSpinBox:focus, QLineEdit:focus { border-color: rgba(167,216,234,0.70); }
QComboBox:disabled, QDoubleSpinBox:disabled, QSpinBox:disabled { color: rgba(233,227,215,0.45); }
QComboBox::drop-down { border: none; width: 22px; }
QComboBox QAbstractItemView { background: #2a2d31; border: 1px solid rgba(233,227,215,0.14); selection-background-color: rgba(167,216,234,0.30); outline: none; }
QCheckBox::indicator { width: 15px; height: 15px; border: 1px solid rgba(233,227,215,0.45); border-radius: 4px; background: rgba(0,0,0,0.22); }
QCheckBox::indicator:checked { background: #a7d8ea; border-color: #a7d8ea; }
QMenu { background: #2a2d31; border: 1px solid rgba(233,227,215,0.14); padding: 4px; }
QMenu::item { padding: 6px 18px; border-radius: 5px; }
QMenu::item:selected { background: rgba(167,216,234,0.25); }
QPlainTextEdit, QTableWidget { background: rgba(0,0,0,0.22); border: 1px solid rgba(233,227,215,0.10); border-radius: 8px; font-family: Consolas; font-size: 9pt;
  gridline-color: rgba(233,227,215,0.08); color: #ddd7cb; }
QHeaderView::section { background: rgba(255,255,255,0.05); border: none; padding: 5px; color: #b9b3a8; }
QTabWidget::pane { border: 1px solid rgba(233,227,215,0.10); border-radius: 9px; top: -1px; background: rgba(255,255,255,0.02); }
QTabBar::tab { background: transparent; padding: 6px 20px; color: #b9b3a8; border-top-left-radius: 7px; border-top-right-radius: 7px; }
QTabBar::tab:selected { background: rgba(233,227,215,0.14); color: #f3eee5; }
QSplitter::handle { background: transparent; }
QScrollBar:vertical { background: transparent; width: 10px; margin: 2px; }
QScrollBar::handle:vertical { background: rgba(233,227,215,0.22); border-radius: 4px; min-height: 24px; }
QScrollBar::add-line, QScrollBar::sub-line { height: 0; }
"""


class Ventana(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("HMI - Sincronización llave-disco")
        self.resize(1500, 900)
        self.enlace = None
        self.sim = False
        self.captura = None
        self.cab_captura = ""
        self.f_tele = None
        self.w_tele = None
        self.t_ult = 0.0
        self.estrategia_actual = "a"
        self.w_actual = -50.0
        n = int(VENTANA_S / 0.05) + 5
        self.d = {k: deque(maxlen=n) for k in ("t", "w1", "wd", "ef", "x2")}
        os.makedirs(DIR_DATOS, exist_ok=True)
        pg.setConfigOptions(antialias=True, background="#202326", foreground="#b9b3a8")
        central = QWidget()
        central.setObjectName("central")
        lay = QHBoxLayout(central)
        lay.setContentsMargins(10, 8, 10, 10)
        lay.setSpacing(10)
        lay.addWidget(self.panel_control(), 0)
        der = QSplitter(Qt.Orientation.Vertical)
        der.setHandleWidth(8)
        self.der = der
        self.v3d = None
        if Vista3D and os.path.exists(os.path.join(DIR_3D, "ensamble_3d.json")):
            self.v3d = Vista3D(DIR_3D)
            self.v3d.al_cambiar_llave = self.cambiar_llave
            der.addWidget(self.v3d)
        else:
            vistas = QWidget()
            lv = QHBoxLayout(vistas)
            lv.setContentsMargins(0, 0, 0, 0)
            self.vf, self.vl = VistaFrente(), VistaLado()
            lv.addWidget(self.vf, 1)
            lv.addWidget(self.vl, 2)
            der.addWidget(vistas)
        der.addWidget(self.graficas())
        self.abajo_w = self.abajo()
        der.addWidget(self.abajo_w)
        der.setSizes([380, 350, 170])
        lay.addWidget(der, 1)
        self.setCentralWidget(central)
        QShortcut(QKeySequence(Qt.Key.Key_Escape), self, activated=self.parada)
        self.t_graf = QTimer(self, timeout=self.refrescar)
        self.t_graf.start(33)
        self.t_vigia = QTimer(self, timeout=self.vigia)
        self.t_vigia.start(250)
        self.poner_estado(None)
        self.habilitar(False)
        self.ocultar_consola(False)

    def seccion(self, v, titulo, contenido):
        lb = QLabel(f"<span style='color:{ACENTO}'>●</span>&nbsp;&nbsp;{titulo}")
        lb.setObjectName("seccion")
        v.addWidget(lb)
        fr = QFrame()
        fr.setObjectName("panel")
        contenido.setContentsMargins(10, 10, 10, 10)
        contenido.setSpacing(8)
        fr.setLayout(contenido)
        v.addWidget(fr)

    @staticmethod
    def campo(sp):
        sp.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        return sp

    def panel_control(self):
        w = QWidget()
        w.setFixedWidth(300)
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(4)
        l = QGridLayout()
        self.cb_puerto = QComboBox()
        self.cargar_puertos()
        b_cfg = QToolButton()
        b_cfg.setText("⚙\ufe0e")
        b_cfg.setFixedSize(34, 32)
        menu = QMenu(b_cfg)
        menu.addAction(QAction("Actualizar puertos", menu, triggered=self.cargar_puertos))
        b_cfg.setMenu(menu)
        b_cfg.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        self.b_con = self.boton("⛓\ufe0e  Conectar", self.conectar, "primario")
        l.addWidget(self.cb_puerto, 0, 0)
        l.addWidget(b_cfg, 0, 1)
        l.addWidget(self.b_con, 1, 0, 1, 2)
        self.seccion(v, "Conexión", l)
        v.addSpacing(6)
        self.lb_estado = QLabel()
        self.lb_estado.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lb_estado.setMinimumHeight(44)
        v.addWidget(self.lb_estado)
        self.b_paro = QPushButton("Paro virtual (simulador)")
        self.b_paro.setObjectName("paro")
        self.b_paro.setCheckable(True)
        self.b_paro.toggled.connect(self.paro_virtual)
        self.b_paro.setVisible(False)
        v.addWidget(self.b_paro)
        l = QGridLayout()
        self.cb_est = QComboBox()
        for k, t in ESTRATEGIAS:
            self.cb_est.addItem(t, k)
        self.sp_w = self.campo(QDoubleSpinBox())
        self.sp_w.setRange(-63, 63)
        self.sp_w.setDecimals(1)
        self.sp_w.setValue(-50)
        self.sp_w.setSuffix(" rad/s")
        self.lb_disco = QLabel()
        self.lb_disco.setObjectName("nota")
        self.sp_w.valueChanged.connect(lambda x: self.lb_disco.setText(f"disco: {REL * x:+.1f} rad/s"))
        self.sp_w.valueChanged.emit(self.sp_w.value())
        self.ck_ins = QCheckBox("Con inserción (M2)")
        self.sp_p = self.campo(QDoubleSpinBox())
        self.sp_p.setRange(0, CARRERA)
        self.sp_p.setValue(X_IN_DEF)
        self.sp_p.setSuffix(" mm")
        self.sp_dur = self.campo(QSpinBox())
        self.sp_dur.setRange(5, 600)
        self.sp_dur.setValue(60)
        self.sp_dur.setSuffix(" s")
        l.addWidget(QLabel("Estrategia"), 0, 0)
        l.addWidget(self.cb_est, 0, 1)
        l.addWidget(QLabel("Velocidad M3"), 1, 0)
        l.addWidget(self.sp_w, 1, 1)
        l.addWidget(self.lb_disco, 2, 1)
        l.addWidget(QLabel("Duración"), 3, 0)
        l.addWidget(self.sp_dur, 3, 1)
        l.addWidget(self.ck_ins, 4, 0, 1, 2)
        l.addWidget(QLabel("Profundidad"), 5, 0)
        l.addWidget(self.sp_p, 5, 1)
        l.setColumnStretch(1, 1)
        self.seccion(v, "Sincronización", l)
        l = QGridLayout()
        self.b_rearme = self.boton("Rearme (k)", lambda: self.enviar("k"))
        self.b_alinear = self.boton("Alinear", self.alinear)
        self.b_cero = self.boton("Cero M2 (h)", lambda: self.enviar("h"))
        self.b_inicio = self.boton("▶  Inicio", self.inicio, "primario")
        self.b_parada = self.boton("■  PARADA (Esc)", self.parada, "parada")
        self.b_parada.setMinimumHeight(46)
        l.addWidget(self.b_rearme, 0, 0)
        l.addWidget(self.b_alinear, 0, 1)
        l.addWidget(self.b_cero, 1, 0)
        l.addWidget(self.b_inicio, 1, 1)
        l.addWidget(self.b_parada, 2, 0, 1, 2)
        self.seccion(v, "Mando", l)
        l = QGridLayout()
        self.sp_pd = self.campo(QSpinBox())
        self.sp_pd.setRange(10, 255)
        self.sp_pd.setValue(120)
        self.sp_pd.setPrefix("duty ")
        self.sp_pms = self.campo(QSpinBox())
        self.sp_pms.setRange(50, 5000)
        self.sp_pms.setValue(300)
        self.sp_pms.setSuffix(" ms")
        self.b_pert = self.boton("Aplicar perturbación", lambda: self.enviar(f"P{self.sp_pd.value()},{self.sp_pms.value()}"))
        l.addWidget(self.sp_pd, 0, 0)
        l.addWidget(self.sp_pms, 0, 1)
        l.addWidget(self.b_pert, 1, 0, 1, 2)
        self.seccion(v, "Perturbación del disco", l)
        l = QHBoxLayout()
        self.cb_prueba = QComboBox()
        for k, t in PRUEBAS:
            self.cb_prueba.addItem(t, k)
        b = self.boton("Correr", lambda: self.enviar(self.cb_prueba.currentData()), "primario")
        l.addWidget(self.cb_prueba, 1)
        l.addWidget(b)
        self.seccion(v, "Pruebas de lazo", l)
        v.addStretch(1)
        self.b_consola = QPushButton()
        self.b_consola.setCheckable(True)
        self.b_consola.setToolTip("Ocultar o mostrar la consola y los resultados (las gráficas usan el espacio)")
        self.b_consola.toggled.connect(self.ocultar_consola)
        v.addWidget(self.b_consola)
        self.mandos = [self.b_rearme, self.b_alinear, self.b_cero, self.b_inicio, self.b_parada, self.b_pert, b]
        return w

    def boton(self, txt, fn, nombre=None):
        b = QPushButton(txt)
        if nombre:
            b.setObjectName(nombre)
        b.clicked.connect(fn)
        return b

    def panel_grafica(self, titulo):
        fr = QFrame()
        fr.setObjectName("panel_graf")
        v = QVBoxLayout(fr)
        v.setContentsMargins(8, 4, 6, 6)
        v.setSpacing(0)
        cab = QHBoxLayout()
        cab.addStretch(1)
        lb = QLabel(titulo)
        lb.setObjectName("titulo_graf")
        cab.addWidget(lb)
        cab.addStretch(1)
        b = QToolButton()
        b.setObjectName("expandir")
        b.setText("⛶")
        b.setToolTip("Ampliar / restaurar")
        b.clicked.connect(lambda: self.expandir(fr))
        cab.addWidget(b)
        v.addLayout(cab)
        pw = pg.PlotWidget()
        pw.setBackground("#202326")
        v.addWidget(pw, 1)
        p = pw.getPlotItem()
        p.showGrid(x=True, y=True, alpha=0.12)
        for ax in ("left", "bottom"):
            p.getAxis(ax).setPen(pg.mkPen("#4a4d51"))
            p.getAxis(ax).setTextPen(pg.mkPen("#b9b3a8"))
        p.setXRange(-VENTANA_S, 0, padding=0)
        p.setMouseEnabled(x=False, y=True)
        self.paneles.append(fr)
        return fr, p

    def expandir(self, fr):
        solo = any(not x.isVisible() for x in self.paneles)
        for x in self.paneles:
            x.setVisible(True if solo else x is fr)

    def graficas(self):
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(8)
        self.paneles = []
        f1, self.p1 = self.panel_grafica("Velocidad (rad/s)")
        self.p1.addLegend(offset=(10, 2), colCount=2, labelTextColor=HUESO)
        self.c_w1 = self.p1.plot(pen=pg.mkPen(GLACIAR, width=2), name="llave")
        self.c_wd = self.p1.plot(pen=pg.mkPen(HUESO, width=2, style=Qt.PenStyle.DashLine), name="disco")
        f2, self.p2 = self.panel_grafica("Error de fase (°)")
        self.c_ef = self.p2.plot(pen=pg.mkPen(GLACIAR, width=2), connect="finite")
        for y, c in ((4, "#d3ecf4"), (-4, "#d3ecf4"), (8, "#8f897e"), (-8, "#8f897e")):
            self.p2.addItem(pg.InfiniteLine(pos=y, angle=0, pen=pg.mkPen(c, width=1, style=Qt.PenStyle.DashLine)))
        self.p2.setYRange(-30, 30)
        f3, self.p3 = self.panel_grafica("Posición M2 (mm)")
        self.c_x2 = self.p3.plot(pen=pg.mkPen(GLACIAR, width=2))
        for y in (X_ENTRA, X_LIBRE):
            self.p3.addItem(pg.InfiniteLine(pos=y, angle=0, pen=pg.mkPen("#8f897e", width=1, style=Qt.PenStyle.DashLine)))
        self.p3.setYRange(-2, CARRERA + 3)
        self.p2.setXLink(self.p1)
        self.p3.setXLink(self.p1)
        for f in (f1, f2, f3):
            v.addWidget(f, 1)
        return w

    def abajo(self):
        w = QWidget()
        v = QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        fila = QHBoxLayout()
        fila.setSpacing(8)
        fila.addWidget(QLabel("Inserción:"))
        self.lb_est = []
        for n in EST:
            lb = QLabel(n)
            lb.setAlignment(Qt.AlignmentFlag.AlignCenter)
            lb.setMinimumHeight(28)
            self.lb_est.append(lb)
            fila.addWidget(lb, 1)
        v.addLayout(fila)
        tabs = QTabWidget()
        con = QWidget()
        lc = QVBoxLayout(con)
        lc.setContentsMargins(0, 0, 0, 0)
        self.consola = QPlainTextEdit()
        self.consola.setReadOnly(True)
        self.consola.setMaximumBlockCount(3000)
        self.ed_cmd = QLineEdit()
        self.ed_cmd.setPlaceholderText("Comando manual (ej: ?, g1,2,10,0, T1) y Enter")
        self.ed_cmd.returnPressed.connect(self.cmd_manual)
        lc.addWidget(self.consola)
        lc.addWidget(self.ed_cmd)
        tabs.addTab(con, "Consola")
        self.tabla = QTableWidget(0, 7)
        self.tabla.setHorizontalHeaderLabels(["Hora", "Prueba", "Estrategia", "M3 (rad/s)", "Resultado", "rms (°)", "máx (°)"])
        self.tabla.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.tabla.verticalHeader().setVisible(False)
        tabs.addTab(self.tabla, "Resultados")
        v.addWidget(tabs, 1)
        self.tabs = tabs
        self.fila_ins = fila
        self.poner_insercion(-1)
        return w

    def ocultar_consola(self, oculta):
        self.b_consola.setText("▴  Mostrar consola" if oculta else "▾  Ocultar consola")
        if not hasattr(self, "tabs"):
            return
        tam = self.der.sizes()
        if oculta:
            self.alto_consola = tam[2]
            self.tabs.setVisible(False)
            alto = self.lb_est[0].sizeHint().height() + 12
            self.abajo_w.setMaximumHeight(alto)
            self.der.setSizes([tam[0], tam[1] + tam[2] - alto, alto])
        else:
            self.abajo_w.setMaximumHeight(16777215)
            self.tabs.setVisible(True)
            alto = getattr(self, "alto_consola", 170)
            self.der.setSizes([tam[0], max(tam[1] + tam[2] - alto, 150), alto])

    def cargar_puertos(self):
        self.cb_puerto.clear()
        self.cb_puerto.addItems(puertos())

    def log(self, txt):
        self.consola.appendPlainText(txt)

    def conectar(self):
        if self.enlace:
            self.desconectar()
            return
        nombre = self.cb_puerto.currentText()
        try:
            self.enlace = EnlaceSimulador() if nombre == NOMBRE_SIM else EnlaceSerial(nombre, BAUDIOS)
        except serial.SerialException as e:
            QMessageBox.critical(self, "No se pudo abrir el puerto",
                                 f"{nombre}: {e}\n\nSi MATLAB lo tiene abierto, ejecute esp('cerrar') y vuelva a intentar.")
            self.enlace = None
            return
        self.sim = nombre == NOMBRE_SIM
        self.enlace.linea.connect(self.recibir)
        self.enlace.caido.connect(self.enlace_caido)
        self.enlace.start()
        self.b_con.setText("⛓\ufe0e  Desconectar")
        self.cb_puerto.setEnabled(False)
        self.habilitar(True)
        self.b_paro.setVisible(self.sim)
        self.abrir_telemetria(nombre)
        self.log(f"--- conectado a {nombre} ---")
        self.enviar("T1")
        self.enviar("?")

    def desconectar(self):
        if self.enlace:
            self.enlace.detener()
            self.enlace = None
        if self.f_tele:
            self.f_tele.close()
            self.f_tele = None
        self.b_con.setText("⛓\ufe0e  Conectar")
        self.cb_puerto.setEnabled(True)
        self.habilitar(False)
        self.b_paro.setChecked(False)
        self.b_paro.setVisible(False)
        self.poner_estado(None)
        self.log("--- desconectado ---")

    def enlace_caido(self, msg):
        self.log(f"--- se perdió la conexión: {msg} ---")
        self.desconectar()

    def abrir_telemetria(self, nombre):
        etiqueta = "sim" if self.sim else nombre.replace(":", "")
        ruta = os.path.join(DIR_DATOS, f"telemetria_{datetime.now():%Y%m%d_%H%M%S}_{etiqueta}.csv")
        self.f_tele = open(ruta, "w", newline="")
        self.w_tele = csv.writer(self.f_tele)
        self.w_tele.writerow(CAMPOS)

    def enviar(self, cmd):
        if not self.enlace:
            self.log("(sin conexión)")
            return
        self.enlace.enviar(cmd)
        if not cmd.startswith("T"):
            self.log(f"> {cmd}")

    def cmd_manual(self):
        t = self.ed_cmd.text().strip()
        if t:
            self.enviar(t)
        self.ed_cmd.clear()

    def paro_virtual(self, presionado):
        if self.sim and self.enlace:
            self.enlace.fijar_paro(presionado)
            self.b_paro.setText("Paro virtual: PRESIONADO" if presionado else "Paro virtual (simulador)")

    def alinear(self):
        self.enviar("a")
        msg = "Gire la llave a mano hasta que quede paralela a la ranura del disco y pulse Aceptar."
        if self.sim:
            msg += "\n\n(En el simulador la llave se alinea sola.)"
        if QMessageBox.question(self, "Alinear", msg, QMessageBox.StandardButton.Ok | QMessageBox.StandardButton.Cancel) == QMessageBox.StandardButton.Ok:
            self.enviar("a")
        else:
            self.enviar("x")

    def inicio(self):
        self.estrategia_actual = self.cb_est.currentData()
        self.w_actual = self.sp_w.value()
        self.enviar(f"w{self.w_actual:g}")
        self.enviar(f"m{self.estrategia_actual}")
        if self.ck_ins.isChecked():
            self.enviar(f"p{self.sp_p.value():g}")
            self.enviar("e")
        else:
            self.enviar(f"l{self.sp_dur.value()}")

    def cambiar_llave(self, nombre):
        self.sp_p.setValue(X_IN_DEF if nombre == "llave_v10.stl" else CARRERA - 1.0)

    def parada(self):
        self.enviar("x")

    def recibir(self, l):
        if not l:
            return
        if self.captura is not None:
            if l.startswith("FIN_DATOS"):
                self.guardar_captura()
            else:
                self.captura.append(l)
            return
        if l.startswith("T,"):
            self.telemetria(l)
        elif l.startswith("TH,"):
            pass
        elif l.startswith("INICIO_DATOS"):
            self.captura, self.cab_captura = [], l
            self.log(l)
        else:
            self.log(l)
            m = RE_FIN.search(l)
            if m:
                self.resultado(m)

    def telemetria(self, l):
        v = l.split(",")[1:]
        if len(v) < 13:
            return
        try:
            x = [float(a) for a in v]
        except ValueError:
            return
        r = dict(zip(CAMPOS, x))
        if self.w_tele:
            self.w_tele.writerow(v)
        self.t_ult = time.perf_counter()
        t = r["t_ms"] / 1000.0
        if self.d["t"] and t < self.d["t"][-1]:
            for q in self.d.values():
                q.clear()
        self.d["t"].append(t)
        self.d["w1"].append(r["w1"])
        self.d["wd"].append(r["w_disco"])
        self.d["ef"].append(r["e_fase_deg"])
        self.d["x2"].append(r["x2_mm"])
        sis, est = int(r["sis"]), int(r["est"])
        self.poner_estado(sis)
        self.poner_insercion(est if int(r["modo"]) == 5 else -1)
        if self.v3d:
            self.v3d.actualizar(r.get("th1_deg", 0.0), r.get("thd_deg", 0.0), r["w1"], r["w_disco"], r["e_fase_deg"],
                                r["x2_mm"], est, sis)
        else:
            self.vf.actualizar(r.get("th1_deg", 0.0), r.get("thd_deg", 0.0), r["w1"], r["w_disco"], r["e_fase_deg"], sis)
            self.vl.actualizar(r["x2_mm"], est, r["e_fase_deg"], sis)

    def guardar_captura(self):
        cab = self.cab_captura
        m = re.search(r"prueba=(\d+)", cab)
        n = m.group(1) if m else "x"
        extra = f"_{self.estrategia_actual}" if n in ("5", "6", "7") else ""
        ruta = os.path.join(DIR_DATOS, f"{datetime.now():%Y%m%d_%H%M%S}_prueba{n}{extra}{'_sim' if self.sim else ''}.csv")
        with open(ruta, "w", newline="") as f:
            f.write("\n".join(self.captura) + "\n")
        self.log(f"CSV guardado ({len(self.captura) - 1} muestras): {ruta}")
        self.captura = None

    def resultado(self, m):
        n, motivo, rms, mx = m.group(1), m.group(2), m.group(3) or "", m.group(4) or ""
        sinc = n in ("5", "6", "7")
        fila = [f"{datetime.now():%H:%M:%S}", n, self.estrategia_actual if sinc else "-", f"{self.w_actual:g}" if sinc else "-",
                motivo + (" (sim)" if self.sim else ""), rms, mx]
        r = self.tabla.rowCount()
        self.tabla.insertRow(r)
        for c, t in enumerate(fila):
            it = QTableWidgetItem(t)
            it.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            self.tabla.setItem(r, c, it)
        self.tabla.scrollToBottom()
        ruta = os.path.join(DIR_DATOS, "resultados.csv")
        nuevo = not os.path.exists(ruta)
        with open(ruta, "a", newline="") as f:
            w = csv.writer(f)
            if nuevo:
                w.writerow(["fecha", "hora", "prueba", "estrategia", "w3_rad_s", "resultado", "rms_grados", "max_grados"])
            w.writerow([f"{datetime.now():%Y-%m-%d}"] + fila)

    def habilitar(self, si):
        for b in self.mandos:
            b.setEnabled(si)

    def poner_estado(self, sis):
        if sis is None:
            txt, punto, fondo = ("SIN CONEXIÓN", "#b9b3a8", "rgba(255,255,255,0.04)") if not self.enlace else ("SIN DATOS", "#f0c36b", "rgba(240,195,107,0.12)")
        else:
            txt, punto, fondo = SIS.get(sis, ("?", "#b9b3a8", "rgba(255,255,255,0.04)"))
        self.lb_estado.setText(f"<span style='color:{punto}; font-size:14pt'>●</span>&nbsp;&nbsp;{txt}")
        borde = punto if sis in (1, 2) else "rgba(233,227,215,0.14)"
        self.lb_estado.setStyleSheet(f"background: {fondo}; border: 1px solid {borde}; border-radius: 10px; color: {HUESO};"
                                     f" font-weight: 600; font-size: 11pt;")

    def poner_insercion(self, est):
        for i, lb in enumerate(self.lb_est):
            if i == est:
                estilo = f"background: {GLACIAR}; color: {BASALTO}; font-weight: 600; border: 1px solid rgba(255,255,255,0.6);"
            else:
                estilo = "background: rgba(255,255,255,0.05); color: #d7d1c5; border: 1px solid rgba(233,227,215,0.12);"
            lb.setStyleSheet(estilo + " border-radius: 7px;")

    def vigia(self):
        if self.enlace and time.perf_counter() - self.t_ult > 0.6:
            self.poner_estado(None)
        if self.f_tele:
            self.f_tele.flush()

    def refrescar(self):
        if not self.d["t"]:
            return
        t = np.fromiter(self.d["t"], float)
        t = t - t[-1]
        self.c_w1.setData(t, np.fromiter(self.d["w1"], float))
        self.c_wd.setData(t, np.fromiter(self.d["wd"], float))
        self.c_ef.setData(t, np.fromiter(self.d["ef"], float))
        self.c_x2.setData(t, np.fromiter(self.d["x2"], float))

    def closeEvent(self, e):
        self.desconectar()
        e.accept()


def flecha():
    ruta = os.path.join(tempfile.gettempdir(), "hmi_flecha.png")
    pm = QPixmap(12, 12)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setPen(QPen(QColor(HUESO), 1.8))
    p.drawPolyline([QPointF(2, 4.5), QPointF(6, 8.5), QPointF(10, 4.5)])
    p.end()
    pm.save(ruta)
    return ruta.replace("\\", "/")


def estilo():
    return ESTILO + f"QComboBox::down-arrow {{ image: url({flecha()}); width: 12px; height: 12px; }}\n"


def main():
    app = QApplication(sys.argv)
    app.setStyleSheet(estilo())
    v = Ventana()
    v.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
