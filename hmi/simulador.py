import math
import random

TS = 0.01
DPI = 2 * math.pi
U_MAX = 255.0
CPR = (1.0, 44.0, 44.0 * 56.0, 44.0)
REL = -0.48
SIMETRIA = 2
R_MM = 21.7
CARRERA = 49.34
X_ENTRA = 11.42
GROSOR_DISCO = 18.0
HOJA_LLAVE = 17.0
X_CARA_TRASERA = X_ENTRA + GROSOR_DISCO
X_LIBRE = X_CARA_TRASERA + HOJA_LLAVE
X_IN_DEF = 48.0
EI_RETRAIDA, EI_AVANZA, EI_ATRAVESADA, EI_REGRESA, EI_ABORTA, EI_RECUPERA = range(6)
HOLGURA = math.radians(5)
TOL_IN, TOL_OUT, T_OK, TAU_EF = math.radians(4), math.radians(8), 0.3, 0.15
T_DISCO_INI, T_SINC_INI, T_HOLD, T_ABORTA, T_C_INV = 0.2, 0.8, 1.0, 20.0, 2.0
TAU_DREF, TOL_X2, DW_B, ACC_DISCO, V_INS = 0.03, 0.5, 0.2, 200.0, 60.0
A_INS = 600.0
H, NSUB = 2.5e-4, 40
P_M1V, P_M2P, P_M3V, P_CASC, P_E, P_S, P_L = 1, 2, 3, 4, 5, 6, 7
NOMBRE_PRUEBA = ("", "M1 velocidad", "M2 posicion", "M3 velocidad", "M1 cascada",
                 "sincronizacion con insercion", "sincronizacion 6 s", "sincronizacion larga")
NOMBRE_EST = {"a": "maestro-esclavo", "b": "maestro virtual", "c": "sentidos contrarios y alinear", "d": "encuentro planificado"}
MODO_REPOSO, MODO_LAZO, MODO_PRUEBA, MODO_ALINEAR = 0, 2, 5, 6


def lim(x, a=U_MAX):
    return max(-a, min(a, x))


class Planta:
    def __init__(self, R, K, J, B, Tf, Vs, n=1.0, Jx=0.0, Tfx=0.0, ripple=0.0, L=1.5e-3):
        self.R, self.K, self.B, self.Vs, self.n, self.L, self.ripple = R, K, B, Vs, n, L, ripple
        self.J = J + Jx / n ** 2
        self.Tf = Tf + Tfx / n
        self.a = math.exp(-R * H / L)
        self.i = self.w = self.th = 0.0
        self.suelto = False
        self.carga = 0.0

    def ff(self):
        g = self.K ** 2 / self.R + self.B
        return [self.K * self.Vs / self.R / g / self.n, self.Tf / g / self.n]

    def paso(self, u):
        V = u / U_MAX * self.Vs
        R, K, J, B, a, rip = self.R, self.K, self.J, self.B, self.a, self.ripple
        i, w, th = self.i, self.w, self.th
        for _ in range(NSUB):
            if self.suelto:
                i = 0.0
            else:
                iss = (V - K * w) / R
                i = iss + (i - iss) * a
            tf = self.Tf * (1 + rip * math.sin(0.48 * th)) if rip else self.Tf
            w = (w + H / J * (K * i - tf * math.tanh(w / 2) - self.carga)) / (1 + H * B / J)
            th += H * w
        self.i, self.w, self.th = i, w, th

    @property
    def salida(self):
        return self.th / self.n


class Encoder:
    def __init__(self, k):
        self.k, self.cero = k, 0
        self.c0 = self.c1 = self.c2 = 0
        self.w = self.th = 0.0

    def medir(self, th):
        cpr = CPR[self.k]
        c = math.floor(th / DPI * cpr) - self.cero
        self.c0, self.c1, self.c2 = self.c1, self.c2, c
        self.w = (self.c2 - self.c0) / (2 * TS) * DPI / cpr
        self.th = self.c2 * DPI / cpr + (0.5 * DPI / cpr if self.k != 2 else 0.0)

    def poner_cero(self, th):
        self.cero = math.floor(th / DPI * CPR[self.k])
        self.c0 = self.c1 = self.c2 = 0
        self.w = 0.0
        self.th = 0.5 * DPI / CPR[self.k] if self.k != 2 else 0.0


class PID:
    def __init__(self):
        self.I = self.ep = self.df = 0.0


class EspVirtual:
    def __init__(self, emitir):
        self.emitir = emitir
        m1 = Planta(12.785, 0.00975, 1.342e-6, 9.482e-7, 2.800e-4, 12.0)
        m2 = Planta(5.363, 0.01232, 1.722e-6, 3.739e-7, 4.650e-3, 12.0, n=56.0)
        m3 = Planta(5.063, 0.00748, 1.102e-5, 6.239e-5, 2.713e-3, 12.0, ripple=0.55)
        self.pl = [None, m1, m2, m3]
        self.enc = [None, Encoder(1), Encoder(2), Encoder(3)]
        self.pl[1].th = random.uniform(0, DPI)
        self.pl[3].th = random.uniform(0, DPI)
        for k in (1, 2, 3):
            self.enc[k].poner_cero(self.pl[k].salida)
        self.FF = [[0, 0], [1091.0, 33.0], [0, 0], [242.0, 37.0]]
        self.g = {1: [0.8, 2.0, 0.0], 2: [1700.0, 1000.0, 100.0], 3: [5.888, 10.32, 0.0], 4: [16.0, 20.0, 0.0], 5: [5.0, 3.0, 0.0]}
        self.acc = 150.0
        self.c1v, self.c2p, self.c3v = PID(), PID(), PID()
        self.Ip1 = self.Ip3 = 0.0
        self.u = [0.0] * 4
        self.uobj = [0.0] * 4
        self.paso_rampa = U_MAX * 10 / 50
        self.sis = 0
        self.paro_boton = False
        self.modo = MODO_REPOSO
        self.estrategia = "a"
        self.W3 = -50.0
        self.X_IN = X_IN_DEF
        self.T_LARGA = 60.0
        self.m2_cero = False
        self.tele = False
        self.ciclo = 0
        self.est = 0
        self.ef = float("nan")
        self.choque_avisado = False
        self.pr = None
        self.filas = []
        self.tipo_reg = 0
        self.emitir("=== sincronizacion_pcb v0.10 (SIMULADOR) ===")
        self.emitir("DESARMADO: STBY apagado. Envie k para habilitar.")

    def avisar(self, txt):
        self.emitir(txt)

    def borrar_control(self):
        self.c1v, self.c2p, self.c3v = PID(), PID(), PID()
        self.Ip1 = self.Ip3 = 0.0

    def pid_vel(self, c, g, m, wr, w, cero):
        e = wr - w
        d = (e - c.ep) / TS
        c.df += TS * 100 * (d - c.df)
        c.ep = e
        a, b = self.FF[m]
        uff = 0.0 if a <= 0 or abs(wr) <= 1 else math.copysign((abs(wr) + b) / a * U_MAX, wr)
        In = c.I + g[1] * e * TS
        u = uff + g[0] * e + In + g[2] * c.df
        if abs(u) < U_MAX:
            c.I = In
        if cero and wr == 0:
            u, c.I = 0.0, 0.0
        return lim(u)

    def pid_pos(self, c, g, xr, x):
        e = xr - x
        if abs(e) <= DPI / CPR[2] + 1e-6:
            e = 0.0
        d = (e - c.ep) / TS
        c.df += TS * 100 * (d - c.df)
        c.ep = e
        In = c.I + g[1] * e * TS
        u = g[0] * e + In + g[2] * c.df
        if abs(u) < U_MAX:
            c.I = In
        return lim(u)

    def pid_fase(self, ef, wff):
        g = self.g[4]
        self.Ip1 += g[1] * ef * TS
        return wff + g[0] * ef + self.Ip1

    def pid_fase_disco(self, e, l):
        g = self.g[5]
        Ipn = self.Ip3 + g[1] * e * TS
        c = g[0] * e + Ipn
        if abs(c) < l:
            self.Ip3 = Ipn
        return lim(c, l)

    def soltar(self, k, s=True):
        self.pl[k].suelto = s
        if s:
            self.u[k] = self.uobj[k] = 0.0

    def frenar_todo(self):
        for k in (1, 2, 3):
            self.pl[k].suelto = False
            self.u[k] = self.uobj[k] = 0.0

    def entrar_paro(self, motivo):
        for k in (1, 2, 3):
            self.soltar(k)
        self.borrar_control()
        self.terminar_registro()
        self.modo, self.ef, self.est, self.sis = MODO_REPOSO, float("nan"), 0, 2
        self.avisar(f"PARO: {motivo}. Motores apagados. Suelte el boton y envie k para rearmar.")

    def fijar_paro(self, presionado):
        self.paro_boton = presionado

    def comando(self, linea):
        s = linea.strip()
        if not s:
            return
        c, arg = s[0], s[1:].strip()
        try:
            self._comando(c, arg)
        except (ValueError, IndexError):
            self.avisar("Comando no reconocido. Envie ?")

    def _comando(self, c, arg):
        if c == "?":
            n = {0: "DESARMADO", 1: "LISTO", 2: "PARO"}[self.sis]
            self.avisar(f"Estado: {n} | estrategia {self.estrategia} | M3 {self.W3:.1f} rad/s | insercion {self.X_IN:.2f} mm | "
                        f"aceleracion {self.acc:.0f} rad/s2 | M2 en cero: {'si' if self.m2_cero else 'NO'} | SIMULADOR")
        elif c == "T":
            self.tele = arg != "0"
            self.avisar("TH,t_ms,sis,modo,est,w1,w3,w_disco,e_fase_deg,x2_mm,u1,u2,u3,paro,th1_deg,thd_deg" if self.tele else "Telemetria OFF")
        elif c == "k":
            if self.sis == 1:
                self.avisar("Ya esta LISTO.")
            elif self.paro_boton:
                self.avisar("No se pudo rearmar: el paro sigue presionado (o falla GPIO13 -> STBY). Suelte el boton y envie k.")
            else:
                for k in (1, 2, 3):
                    self.pl[k].suelto = False
                self.sis = 1
                self.avisar("REARMADO: sistema LISTO.")
        elif c == "x":
            self.frenar_todo()
            self.modo, self.ef, self.est = MODO_REPOSO, float("nan"), 0
            self.borrar_control()
            self.terminar_registro()
            self.avisar("PARADA")
        elif c == "h":
            self.enc[2].poner_cero(self.pl[2].salida)
            self.m2_cero = True
            self.avisar("M2 en 0 mm (carro retraido).")
        elif c == "a":
            if self.modo == MODO_ALINEAR:
                thd = REL * self.pl[3].salida
                paso = DPI / SIMETRIA
                self.pl[1].th = thd + round((self.pl[1].th - thd) / paso) * paso
                self.pl[1].w = 0.0
                self.enc[1].poner_cero(self.pl[1].salida)
                self.enc[3].poner_cero(self.pl[3].salida)
                self.frenar_todo()
                self.modo = MODO_REPOSO
                self.avisar("Alineado: M1 y M3 en cero (desfase 0).")
            elif self.modo == MODO_PRUEBA:
                self.avisar("Primero x.")
            else:
                self.frenar_todo()
                self.soltar(1)
                self.soltar(3)
                self.modo = MODO_ALINEAR
                self.avisar("M1 y M3 sueltos. Alinee la llave con la ranura a mano y envie a otra vez. (Simulador: se alinea solo)")
        elif c == "m":
            if arg[:1] not in NOMBRE_EST:
                raise ValueError
            self.estrategia = arg[0]
            self.avisar(f"Estrategia {self.estrategia}: {NOMBRE_EST[self.estrategia]}")
        elif c == "w":
            self.W3 = float(arg)
            self.avisar(f"M3: {self.W3:.1f} rad/s (disco {REL * self.W3:.1f} rad/s)")
        elif c == "p":
            self.X_IN = max(0.0, min(CARRERA, float(arg)))
            self.avisar(f"Insercion: {self.X_IN:.2f} mm")
        elif c == "V":
            global V_INS
            V_INS = float(arg)
            self.avisar(f"Velocidad de insercion: {V_INS:.0f} mm/s")
        elif c == "B":
            global A_INS
            A_INS = float(arg)
            self.avisar(f"Aceleracion de insercion: {A_INS:.0f} mm/s2")
        elif c == "A":
            self.acc = float(arg)
            self.avisar(f"Aceleracion maxima de la llave: {self.acc:.0f} rad/s2")
        elif c == "P":
            du, ms = (float(v) for v in arg.split(","))
            if self.modo != MODO_PRUEBA or self.pr["tipo"] < P_E:
                self.avisar("La perturbacion solo va durante una sincronizacion.")
            else:
                self.pr["pert"] = (-1.0 if self.W3 > 0 else 1.0) * min(du, U_MAX)
                self.pr["tPert"] = ms / 1000.0
                self.avisar(f"Perturbacion: M3 frenado con duty {du:.0f} durante {ms:.0f} ms")
        elif c == "g":
            l, kp, ki, kd = arg.split(",")
            self.g[int(l)] = [float(kp), float(ki), float(kd)]
            self.avisar(f"Lazo {int(l)}: Kp {float(kp):g} Ki {float(ki):g} Kd {float(kd):g}")
        elif c == "f":
            m, a, b = arg.split(",")
            self.FF[int(m)] = [float(a), float(b)]
            self.avisar(f"M{int(m)} feedforward: a {float(a):g}, b {float(b):g}")
        elif c in "1234sel":
            self.iniciar_prueba(c, arg)
        elif c in "GDvu":
            self.avisar("(Simulador: comando aceptado)")
        else:
            self.avisar("Comando no reconocido. Envie ?")

    def iniciar_prueba(self, c, arg):
        if self.sis != 1:
            self.avisar({0: "Sistema DESARMADO: envie k para habilitar.", 2: "Sistema PARO: envie k para habilitar."}[self.sis])
            return
        if self.modo == MODO_PRUEBA:
            self.avisar("Ya hay una prueba en curso (x para parar).")
            return
        tipo = {"e": P_E, "s": P_S, "l": P_L}.get(c) or int(c)
        if tipo in (P_M2P, P_E) and not self.m2_cero:
            self.avisar("Primero h con el carro de M2 retraido.")
            return
        if tipo == P_L:
            self.T_LARGA = max(5.0, min(600.0, float(arg) if arg else 60.0))
        T = {P_CASC: 3.5, P_E: T_ABORTA + 5.0, P_S: 8.0, P_L: self.T_LARGA + 2.0}.get(tipo, 3.3)
        self.pr = dict(tipo=tipo, t=0.0, T=T, tFin=7.0 if tipo == P_S else T - 1.0, conM2=tipo == P_E, est=0, tDentro=0.0,
                       tIns=0.0, efF=float("nan"), offset=0.0, drefF=0.0, ini=False, thv=0.0, wv=0.0,
                       virt=False, faseC=0, w1c=0.0, plan=False, T1=0.0, T2=0.0, a1=0.0, r0=0.0, v0=0.0, tPlan=0.0,
                       pert=0.0, tPert=0.0, satM2=0, tr1=0, tr3=0, sumE2=0.0, maxE=0.0, nE=0, tEng=0.0, x2r=self.enc[2].th if tipo == P_E else 0.0, v2r=0.0)
        self.borrar_control()
        if tipo in (P_M1V, P_CASC):
            self.enc[1].poner_cero(self.pl[1].salida)
        self.frenar_todo()
        self.filas = []
        self.tipo_reg = tipo
        self.choque_avisado = False
        self.modo = MODO_PRUEBA
        if tipo >= P_E:
            self.avisar(f"Prueba {tipo} ({NOMBRE_PRUEBA[tipo]}), estrategia {self.estrategia}, M3 {self.W3:.0f} rad/s, "
                        f"{T:.0f} s{', insercion' if tipo == P_E else ''}. x para parar.")
        else:
            self.avisar(f"Prueba {tipo} ({NOMBRE_PRUEBA[tipo]}), {T:.1f} s.")

    def terminar_registro(self):
        if not self.filas:
            return
        self.emitir(f"INICIO_DATOS prueba={self.tipo_reg} Ts=10ms")
        self.emitir("k,c1,c2,c3,u1,u2,u3,w1_ref,w3_ref,x2_ref_mm,e_fase_rad,i1_A,estado")
        for k, f in enumerate(self.filas):
            self.emitir(f"{k},{f[0]},{f[1]},{f[2]},{f[3]:.1f},{f[4]:.1f},{f[5]:.1f},{f[6]:.1f},{f[7]:.1f},{f[8]:.1f},{f[9]:.3f},0.0000,{f[10]}")
        self.emitir("FIN_DATOS")
        self.filas = []

    @staticmethod
    def offset_cercano(thd, th1):
        paso = DPI / SIMETRIA
        return -round((thd - th1) / paso) * paso

    @staticmethod
    def tiempo_encuentro(r0, v0, A):
        s = r0 + v0 * abs(v0) / (2 * A)
        sg = -1.0 if s > 0 else 1.0 if s < 0 else (-1.0 if v0 > 0 else 1.0)
        vs = sg * math.sqrt(max(v0 * v0 / 2 - sg * A * r0, 0.0))
        T1 = max((vs - v0) / (sg * A), 0.0)
        return T1 + abs(vs) / A, T1, abs(vs) / A, sg * A

    def planificar(self, thd, wd):
        p, th1 = self.pr, self.enc[1].th
        v0 = self.enc[1].w - wd
        base, mejor = self.offset_cercano(thd, th1), 1e9
        for n in (-1, 0, 1):
            off = base + n * DPI / SIMETRIA
            r0 = th1 - (thd + off)
            Tt, T1, T2, a1 = self.tiempo_encuentro(r0, v0, self.acc)
            if Tt < mejor:
                mejor = Tt
                p.update(offset=off, r0=r0, T1=T1, T2=T2, a1=a1)
        p.update(v0=v0, tPlan=0.0, plan=True)

    def ref_plan(self):
        p = self.pr
        tau, a1 = p["tPlan"], p["a1"]
        if tau < p["T1"]:
            return p["r0"] + p["v0"] * tau + 0.5 * a1 * tau * tau, p["v0"] + a1 * tau
        t2 = tau - p["T1"]
        if t2 >= p["T2"]:
            p["plan"] = False
            return 0.0, 0.0
        r1 = p["r0"] + p["v0"] * p["T1"] + 0.5 * a1 * p["T1"] ** 2
        v1 = p["v0"] + a1 * p["T1"]
        return r1 + v1 * t2 - 0.5 * a1 * t2 * t2, v1 - a1 * t2

    def paso_prueba(self):
        p = self.pr
        t = p["t"]
        p["t"] += TS
        if t >= p["T"]:
            return "fin"
        e1, e2, e3 = self.enc[1], self.enc[2], self.enc[3]
        u1 = u2 = u3 = w1r = w3r = x2r = 0.0
        ef = float("nan")
        tipo, est = p["tipo"], self.estrategia
        if tipo == P_M1V:
            w1r = 150.0 if 0.3 <= t < 1.8 else (80.0 if t >= 1.8 else 0.0)
            u1 = self.pid_vel(self.c1v, self.g[1], 1, w1r, e1.w, True)
        elif tipo == P_M3V:
            w3r = 55.0 if 0.3 <= t < 1.8 else (35.0 if t >= 1.8 else 0.0)
            u3 = self.pid_vel(self.c3v, self.g[3], 3, w3r, e3.w, True)
        elif tipo == P_M2P:
            x2r = (6.0 if 0.3 <= t < 1.8 else (2.0 if t >= 1.8 else 0.0)) / R_MM
            u2 = self.pid_pos(self.c2p, self.g[2], x2r, e2.th)
        elif tipo == P_CASC:
            ref = (48 * (t - 0.3) if t >= 0.3 else 0.0) + (math.radians(60) if t >= 2.0 else 0.0)
            ef = ref - e1.th
            w1r = self.pid_fase(ef, 48.0 if t >= 0.3 else 0.0)
            u1 = self.pid_vel(self.c1v, self.g[1], 1, w1r, e1.w, False)
        else:
            girando = T_DISCO_INI <= t < p["tFin"]
            w3r = self.W3 if girando else 0.0
            thd, wd = REL * e3.th, REL * e3.w
            p["drefF"] += TS / TAU_DREF * (wd - p["drefF"])
            thRef, wRef = thd, p["drefF"]
            if est == "b":
                if not p["virt"] and girando:
                    p["thv"], p["virt"] = e3.th, True
                p["wv"] += lim(w3r - p["wv"], ACC_DISCO * TS)
                p["thv"] += p["wv"] * TS
                corr = self.pid_fase_disco(p["thv"] - e3.th, DW_B * abs(self.W3)) if p["virt"] else 0.0
                w3ref = p["wv"] + corr
                u3 = self.pid_vel(self.c3v, self.g[3], 3, w3ref, e3.w, p["wv"] == 0 and w3r == 0)
                w3r = w3ref
                thRef, wRef = REL * p["thv"], REL * p["wv"]
            else:
                u3 = self.pid_vel(self.c3v, self.g[3], 3, w3r, e3.w, True)
            if T_SINC_INI <= t < p["tFin"]:
                if est == "c" and p["faseC"] < 2:
                    if p["faseC"] == 0:
                        p["w1c"] = -p["drefF"]
                        if t >= T_SINC_INI + T_C_INV:
                            p["faseC"] = 1
                    else:
                        p["w1c"] += lim(p["drefF"] - p["w1c"], self.acc * TS)
                        if abs(p["w1c"] - p["drefF"]) < 0.5:
                            p.update(faseC=2, offset=self.offset_cercano(thd, e1.th), ini=True, tEng=t)
                            self.Ip1 = 0.0
                    w1r = p["w1c"]
                else:
                    if not p["ini"]:
                        p["ini"], p["tEng"] = True, t
                        if est == "d":
                            self.planificar(thd, wd)
                        else:
                            p["offset"] = self.offset_cercano(thRef, e1.th)
                    rR = vR = 0.0
                    if est == "d" and p["plan"]:
                        rR, vR = self.ref_plan()
                        p["tPlan"] += TS
                    w1r = self.pid_fase(thRef + p["offset"] + rR - e1.th, wRef + vR)
                u1 = self.pid_vel(self.c1v, self.g[1], 1, w1r, e1.w, False)
                if p["ini"]:
                    ef = thd + p["offset"] - e1.th
            if math.isnan(ef):
                p["efF"] = float("nan")
            elif math.isnan(p["efF"]):
                p["efF"] = ef
            else:
                p["efF"] += TS / TAU_EF * (ef - p["efF"])
            if not math.isnan(ef) and p["ini"] and t > p["tEng"] + 1.0 and not p["plan"]:
                p["sumE2"] += ef * ef
                p["nE"] += 1
                p["maxE"] = max(p["maxE"], abs(ef))
            if p["conM2"]:
                xin = min(self.X_IN, CARRERA) / R_MM
                x2 = e2.th * R_MM
                ok = not math.isnan(p["efF"]) and abs(p["efF"]) < TOL_IN
                fuera = math.isnan(p["efF"]) or abs(p["efF"]) > TOL_OUT
                atras = (EI_AVANZA, EI_ATRAVESADA, EI_RECUPERA)
                s = p["est"]
                obj = xin if s in atras else 0.0
                llego = p["x2r"] == obj and abs(x2 - obj * R_MM) < TOL_X2
                if s == EI_RETRAIDA:
                    p["tDentro"] = p["tDentro"] + TS if ok else 0.0
                    if p["tDentro"] >= T_OK:
                        p["est"] = EI_AVANZA
                    elif t >= T_ABORTA:
                        return "no se alineo en 20 s"
                elif s == EI_AVANZA:
                    if fuera and x2 < X_ENTRA:
                        p["est"] = EI_ABORTA
                    elif llego:
                        p.update(est=EI_ATRAVESADA, tIns=0.0, tDentro=0.0)
                elif s == EI_ATRAVESADA:
                    p["tIns"] += TS
                    p["tDentro"] = p["tDentro"] + TS if ok else 0.0
                    if p["tIns"] >= T_HOLD and p["tDentro"] >= T_OK:
                        p["est"] = EI_REGRESA
                elif s == EI_REGRESA:
                    if fuera and x2 > X_ENTRA:
                        p["est"] = EI_RECUPERA
                    elif llego:
                        return "insercion completa"
                elif s == EI_ABORTA:
                    if llego:
                        p.update(est=EI_RETRAIDA, tDentro=0.0)
                elif s == EI_RECUPERA and llego:
                    p.update(est=EI_ATRAVESADA, tIns=0.0, tDentro=0.0)
                obj = xin if p["est"] in atras else 0.0
                x2ant = p["x2r"]
                amax, vmax, d = A_INS / R_MM, V_INS / R_MM, obj - p["x2r"]
                vdes = math.copysign(min(vmax, math.sqrt(2 * amax * abs(d))), d) if d else 0.0
                p["v2r"] += lim(vdes - p["v2r"], amax * TS)
                xn = p["x2r"] + p["v2r"] * TS
                if (obj - xn) * d <= 0 or (abs(obj - xn) < 1e-4 and abs(p["v2r"]) <= amax * TS):
                    p["x2r"], p["v2r"] = obj, 0.0
                else:
                    p["x2r"] = xn
                x2r = p["x2r"]
                a2, b2 = self.FF[2]
                vr = (x2r - x2ant) / TS
                uff2 = 0.0 if a2 <= 0 or abs(vr) <= 1 else math.copysign((abs(vr) + b2) / a2 * U_MAX, vr)
                u2 = lim(self.pid_pos(self.c2p, self.g[2], x2r, e2.th) + uff2)
            if p["tPert"] > 0:
                u3 = lim(u3 + p["pert"])
                p["tPert"] -= TS
            self.revisar_choque(p)
        x2mm = e2.th * R_MM
        if (tipo == P_M2P or p["conM2"]) and (x2mm < -2.0 or x2mm > CARRERA + 1.0):
            return "FALLA: M2 fuera de carrera"
        if (tipo == P_M2P or p["conM2"]) and abs(u2) >= 200 and e2.c2 == e2.c0:
            p["tr2"] = p.get("tr2", 0) + 1
            if p["tr2"] > 50:
                return "FALLA: M2 empujando sin moverse (tope o traba)"
        else:
            p["tr2"] = 0
        if abs(u3) >= 200 and abs(e3.w) < 5:
            p["tr3"] += 1
            if p["tr3"] > 50:
                return "FALLA: M3 trabado o encoder sin senal"
        else:
            p["tr3"] = 0
        self.uobj[1], self.uobj[2], self.uobj[3] = u1, u2, u3
        self.filas.append((e1.c2, e2.c2, e3.c2, u1, u2, u3, w1r, w3r, x2r * R_MM, 0.0 if math.isnan(ef) else ef, p["est"]))
        self.est, self.ef = p["est"], p["efF"]
        return None

    def revisar_choque(self, p):
        x = self.pl[2].salida * R_MM
        if not (X_ENTRA < x < X_LIBRE and p["ini"]):
            self.choque_avisado = False
            return
        er = (REL * self.pl[3].salida - self.pl[1].salida + math.pi / 2) % math.pi - math.pi / 2
        if abs(er) > HOLGURA and not self.choque_avisado:
            self.choque_avisado = True
            self.avisar(f"SIM: CHOQUE llave-disco con la llave dentro (error real {math.degrees(er):.1f} grados > 5)")

    def paso(self, comandos=()):
        for k in (1, 2, 3):
            self.enc[k].medir(self.pl[k].salida)
        if self.sis == 1 and self.paro_boton:
            self.entrar_paro("boton de paro presionado")
        for c in comandos:
            self.comando(c)
        if self.sis == 1 and self.modo == MODO_PRUEBA:
            r = self.paso_prueba()
            if r:
                p = self.pr
                self.frenar_todo()
                self.modo, self.est, self.ef = MODO_REPOSO, 0, float("nan")
                if p["nE"] > 0:
                    self.avisar(f"Prueba {p['tipo']} terminada: {r}. Error de fase: {math.degrees(math.sqrt(p['sumE2'] / p['nE'])):.1f} "
                                f"grados rms, {math.degrees(p['maxE']):.1f} maximo. Enviando CSV.")
                else:
                    self.avisar(f"Prueba {p['tipo']} terminada: {r}. Enviando CSV.")
                self.terminar_registro()
        for k in (1, 2, 3):
            if self.sis != 1:
                self.pl[k].suelto = True
                self.u[k] = 0.0
            elif not self.pl[k].suelto:
                self.u[k] += lim(self.uobj[k] - self.u[k], self.paso_rampa)
            self.pl[k].paso(self.u[k])
        self.ciclo += 1
        if self.tele and self.ciclo % 5 == 0:
            self.emitir(self.telemetria())

    def telemetria(self):
        e1, e2, e3 = self.enc[1], self.enc[2], self.enc[3]
        a1 = math.degrees(e1.th) % 360
        ad = math.degrees(REL * e3.th) % 360
        efd = "nan" if math.isnan(self.ef) else f"{math.degrees(self.ef):.2f}"
        return (f"T,{self.ciclo * 10},{self.sis},{self.modo},{self.est},{e1.w:.2f},{e3.w:.2f},{REL * e3.w:.2f},{efd},"
                f"{e2.th * R_MM:.2f},{self.u[1]:.1f},{self.u[2]:.1f},{self.u[3]:.1f},{1 if self.sis == 2 else 0},{a1:.1f},{ad:.1f}")
