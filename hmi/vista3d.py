import json
import math
import os
import struct
import time

import numpy as np
import pyqtgraph.opengl as gl
from pyqtgraph import Vector
from pyqtgraph.opengl import shaders
from PyQt6.QtGui import QColor, QMatrix4x4, QVector3D
from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import QButtonGroup, QCheckBox, QComboBox, QFrame, QHBoxLayout, QLabel, QPushButton, QVBoxLayout

from simulador import REL, X_ENTRA, X_LIBRE

LLAVES = (("llave_v10.stl", "Llave de un plano"), ("llave.stl", "Llave de dos hojas"))
FONDO = (36, 39, 43)
ROJO = (0.92, 0.25, 0.25, 1.0)
NOMBRES_EST = ("retraída", "avanzando", "atravesada", "regresando", "abortando", "recuperando")
CENTRO_F = (-35.0, 35.0, -70.0)
VISTAS = {"Iso": (28, -48, 640), "Lado": (6, 180, 620), "Disco": (6, 90, 560), "Llave": (6, -90, 620), "Arriba": (89, -90, 700)}
FOV = 30

shaders.ShaderProgram("taller", [
    shaders.VertexShader("""
        uniform mat4 u_mvp;
        uniform mat3 u_normal;
        attribute vec4 a_position;
        attribute vec3 a_normal;
        attribute vec4 a_color;
        varying vec4 v_color;
        varying vec3 v_normal;
        void main() {
            v_normal = normalize(u_normal * a_normal);
            v_color = a_color;
            gl_Position = u_mvp * a_position;
        }
    """),
    shaders.FragmentShader("""
        #ifdef GL_ES
        precision mediump float;
        #endif
        varying vec4 v_color;
        varying vec3 v_normal;
        void main() {
            vec3 n = normalize(v_normal);
            float p1 = abs(dot(n, normalize(vec3(0.35, 0.55, 1.0))));
            float p2 = max(dot(n, normalize(vec3(-0.7, 0.3, 0.5))), 0.0) * 0.3;
            vec3 rgb = v_color.rgb * (0.36 + 0.6 * p1 + p2) + 0.05;
            gl_FragColor = vec4(min(rgb, vec3(1.0)), v_color.a);
        }
    """)])


def leer_stl(ruta):
    b = open(ruta, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    d = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return d["v"].astype(np.float32)


def a_gl(v):
    return np.stack([v[..., 0], -v[..., 2], v[..., 1]], axis=-1)


def vec(p):
    return QVector3D(float(p[0]), float(-p[2]), float(p[1]))


def rgba(hexa):
    c = QColor(hexa)
    return tuple(0.12 + 0.88 * x for x in (c.redF(), c.greenF(), c.blueF())) + (1.0,)


class Vista3D(QFrame):
    def __init__(self, carpeta):
        super().__init__()
        with open(os.path.join(carpeta, "ensamble_3d.json"), encoding="utf-8") as f:
            cfg = json.load(f)
        self.mov = cfg["movimientos"]
        self.view = gl.GLViewWidget()
        self.view.setBackgroundColor(FONDO)
        self.view.opts["fov"] = FOV
        self.grupos = {}
        self.llave = {}
        self.color_llave = {}
        for a in cfg["archivos"]:
            v = a_gl(leer_stl(os.path.join(carpeta, a["archivo"])))
            it = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=v), color=rgba(a["hex"]), shader="taller", smooth=False, glOptions="opaque")
            self.view.addItem(it)
            self.grupos.setdefault(a["movimiento"], []).append(it)
            if a["archivo"] in dict(LLAVES):
                self.llave[a["archivo"]] = it
                self.color_llave[a["archivo"]] = rgba(a["hex"])
        self.ejes = {g: (vec(m["punto_eje_mm"]), vec(m["direccion"])) for g, m in self.mov.items()
                     if "punto_eje_mm" in m}
        m = self.mov["llave"]
        self.ejes["llave"] = (vec(m["punto_eje_mm_en_x2_0"]), vec(m["direccion"]))
        self.dir_carro = vec(self.mov["carro"]["direccion_hacia_disco"])
        self.th1 = self.thd = self.w1 = self.wd = self.x2 = 0.0
        self.ef = float("nan")
        self.est = 0
        self.sis = 0
        self.t_recv = time.perf_counter()
        self.choque = None
        self.al_cambiar_llave = None
        self.armar_barra()
        self.elegir_llave(0)
        self.vista("Iso")
        self.reloj = QTimer(self, timeout=self.poner_pose)
        self.reloj.start(16)

    def armar_barra(self):
        lay = QVBoxLayout(self)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(8)
        barra = QHBoxLayout()
        barra.setSpacing(6)
        self.grupo_vistas = QButtonGroup(self)
        self.b_vista = {}
        for n in VISTAS:
            b = QPushButton(n)
            b.setFixedWidth(62)
            b.setCheckable(True)
            b.clicked.connect(lambda _, n=n: self.vista(n))
            self.grupo_vistas.addButton(b)
            self.b_vista[n] = b
            barra.addWidget(b)
        self.cb_llave = QComboBox()
        for _, t in LLAVES:
            self.cb_llave.addItem(t)
        self.cb_llave.currentIndexChanged.connect(self.elegir_llave)
        self.ck_inv = QCheckBox("Invertir giro")
        barra.addSpacing(10)
        barra.addWidget(self.cb_llave)
        barra.addWidget(self.ck_inv)
        barra.addStretch(1)
        self.hud = QLabel()
        self.hud.setStyleSheet("color: #d7d1c5;")
        barra.addWidget(self.hud)
        lay.addLayout(barra)
        lay.addWidget(self.view, 1)
        self.poner_marco()

    def elegir_llave(self, i):
        nombre = LLAVES[i][0]
        for n, it in self.llave.items():
            it.setVisible(n == nombre)
        self.llave_activa = nombre
        self.choque = None
        if self.al_cambiar_llave:
            self.al_cambiar_llave(nombre)

    def vista(self, n):
        if n in getattr(self, "b_vista", {}):
            self.b_vista[n].setChecked(True)
        elev, azim, dist = VISTAS[n]
        c = vec(CENTRO_F)
        self.view.setCameraPosition(pos=Vector(c.x(), c.y(), c.z()), distance=dist, elevation=elev, azimuth=azim)

    def poner_marco(self):
        col = "#ff7a7a" if self.sis == 2 else "rgba(233,227,215,0.10)"
        ancho = 3 if self.sis == 2 else 1
        self.setStyleSheet(f"Vista3D {{ background: #202326; border: {ancho}px solid {col}; border-radius: 9px; }}")

    def actualizar(self, th1, thd, w1, wd, ef, x2, est, sis):
        cambio = sis != self.sis
        self.th1, self.thd, self.w1, self.wd, self.ef, self.x2, self.est, self.sis = th1, thd, w1, wd, ef, x2, est, sis
        self.t_recv = time.perf_counter()
        if cambio:
            self.poner_marco()
        e = "--" if math.isnan(ef) else f"{ef:+.1f}°"
        paro = "   ·   PARO" if sis == 2 else ""
        self.hud.setText(f"llave {th1:5.1f}°   disco {thd:5.1f}°   error {e}   M2 {x2:5.1f} mm   "
                         f"{NOMBRES_EST[est] if 0 <= est < 6 else ''}{paro}")

    @staticmethod
    def giro(eje, ang, base=None):
        p, d = eje
        m = QMatrix4x4() if base is None else QMatrix4x4(base)
        m.translate(p)
        m.rotate(ang, d)
        m.translate(-p)
        return m

    def poner_pose(self):
        dt = min(time.perf_counter() - self.t_recv, 0.1)
        s = -1.0 if self.ck_inv.isChecked() else 1.0
        a1 = s * (self.th1 + math.degrees(self.w1) * dt)
        ad = s * (self.thd + math.degrees(self.wd) * dt)
        x2 = self.x2
        tras = QMatrix4x4()
        tras.translate(self.dir_carro * x2)
        T = {"disco": self.giro(self.ejes["disco"], ad),
             "pinon_m3": self.giro(self.ejes["pinon_m3"], ad / REL),
             "carro": tras,
             "llave": self.giro(self.ejes["llave"], a1, tras),
             "engrane_m2": self.giro(self.ejes["engrane_m2"], math.degrees(x2 / 21.7))}
        for g, its in self.grupos.items():
            if g in T:
                for it in its:
                    it.setTransform(T[g])
        choque = X_ENTRA < x2 < X_LIBRE and (math.isnan(self.ef) or abs(self.ef) > 5.0)
        if choque != self.choque:
            self.choque = choque
            self.llave[self.llave_activa].setColor(ROJO if choque else self.color_llave[self.llave_activa])
