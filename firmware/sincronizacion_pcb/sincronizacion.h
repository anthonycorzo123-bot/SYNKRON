#pragma once
#include "config.h"
#include "motores.h"
#include "encoder.h"
#include "control.h"
#include "registro.h"
#include "ident.h"

constexpr float T_DISCO_INI = 0.2f, T_SINC_INI = 0.8f, T_HOLD = 1.0f, T_ABORTA = 20.0f, T_C_INVIERTE = 2.0f;
constexpr float TAU_DREF = 0.03f, TOL_X2_MM = 0.5f, DW_B_FRAC = 0.2f, ACC_DISCO = 200.0f;
enum EstIns : uint8_t { EI_RETRAIDA, EI_AVANZA, EI_ATRAVESADA, EI_REGRESA, EI_ABORTA, EI_RECUPERA };
constexpr int P_M1V = 1, P_M2P = 2, P_M3V = 3, P_CASC = 4, P_E = 5, P_S = 6, P_L = 7;

float W3_EXP = -50.0f, X_IN_MM = X_IN_DEF, T_LARGA = 60.0f, V_INS = 60.0f, A_INS = 600.0f;
char estrategia = 'a';

struct Prueba {
  int tipo; float t, T, tFin; bool conM2;
  int est; float tDentro, tIns;
  float efF, offset, drefF; bool ini;
  float thv, wv; bool virtIni;
  int faseC; float w1c;
  float T1, T2, aPlan, r0, v0, tPlan; bool plan;
  float pert, tPert;
  int satM2, traba2, traba1, traba3;
  double sumE2; float maxE; int nE;
  float tEng, x2rf, v2r;
};
Prueba PR;

const char *prIniciar(int tipo, float arg) {
  if ((tipo == P_M2P || tipo == P_E) && !m2Cero) return "Primero h con el carro de M2 retraido.";
  if (tipo == P_L) T_LARGA = constrain(arg > 0 ? arg : 60.0f, 5.0f, 600.0f);
  float T = tipo == P_CASC ? 3.5f : tipo == P_E ? T_ABORTA + 5.0f : tipo == P_S ? 8.0f : tipo == P_L ? T_LARGA + 2.0f : 3.3f;
  if (!regIniciar(tipo, T)) return "Registro ocupado: espere el CSV anterior.";
  memset(&PR, 0, sizeof PR);
  PR.tipo = tipo; PR.T = T; PR.tFin = tipo == P_S ? 7.0f : T - 1.0f; PR.conM2 = (tipo == P_E);
  PR.efF = NAN;
  if (tipo == P_E) PR.x2rf = ENC[2].th;
  borrarControl();
  if (tipo == P_M1V || tipo == P_CASC) ponerCero(1);
  return nullptr;
}

float offsetCercano(float thd, float th1) {
  const float paso = DPI / SIMETRIA_LLAVE;
  return -roundf((thd - th1) / paso) * paso;
}

float tiempoEncuentro(float r0, float v0, float A, float &T1, float &T2, float &a1) {
  float s = r0 + v0 * fabsf(v0) / (2 * A);
  float sg = s > 0 ? -1.0f : s < 0 ? 1.0f : (v0 > 0 ? -1.0f : 1.0f);
  float vs = sg * sqrtf(fmaxf(v0 * v0 / 2 - sg * A * r0, 0));
  T1 = fmaxf((vs - v0) / (sg * A), 0); T2 = fabsf(vs) / A; a1 = sg * A;
  return T1 + T2;
}

void planificar(float thd, float wd) {
  const float paso = DPI / SIMETRIA_LLAVE, th1 = ENC[1].th, v0 = ENC[1].w - wd;
  float base = offsetCercano(thd, th1), mejor = 1e9f;
  for (int n = -1; n <= 1; n++) {
    float off = base + n * paso, r0 = th1 - (thd + off), T1, T2, a1;
    float Tt = tiempoEncuentro(r0, v0, accMax, T1, T2, a1);
    if (Tt < mejor) { mejor = Tt; PR.offset = off; PR.r0 = r0; PR.T1 = T1; PR.T2 = T2; PR.aPlan = a1; }
  }
  PR.v0 = v0; PR.tPlan = 0; PR.plan = true;
}

void refPlan(float tau, float &r, float &v) {
  const float a1 = PR.aPlan;
  if (tau < PR.T1) { v = PR.v0 + a1 * tau; r = PR.r0 + PR.v0 * tau + 0.5f * a1 * tau * tau; return; }
  float t2 = tau - PR.T1;
  if (t2 >= PR.T2) { r = 0; v = 0; PR.plan = false; return; }
  float r1 = PR.r0 + PR.v0 * PR.T1 + 0.5f * a1 * PR.T1 * PR.T1, v1 = PR.v0 + a1 * PR.T1;
  v = v1 - a1 * t2; r = r1 + v1 * t2 - 0.5f * a1 * t2 * t2;
}

float limitar(float x, float objetivo, float paso) { return x + constrain(objetivo - x, -paso, paso); }

void perfilM2(Prueba &p, float obj) {
  const float amax = A_INS / R_MM, vmax = V_INS / R_MM, d = obj - p.x2rf;
  const float vdes = (d > 0 ? 1 : -1) * fminf(vmax, sqrtf(2.0f * amax * fabsf(d)));
  p.v2r = limitar(p.v2r, vdes, amax * TS);
  const float x = p.x2rf + p.v2r * TS;
  if ((obj - x) * d <= 0 || (fabsf(obj - x) < 1e-4f && fabsf(p.v2r) <= amax * TS)) { p.x2rf = obj; p.v2r = 0; }
  else p.x2rf = x;
}

const char *prPaso(uint8_t &estOut, float &efOut) {
  Prueba &p = PR;
  const float t = p.t; p.t += TS;
  if (t >= p.T) return "fin";
  const Encoder &e1 = ENC[1], &e2 = ENC[2], &e3 = ENC[3];
  float u1 = 0, u2 = 0, u3 = 0, w1r = 0, w3r = 0, x2r = 0, ef = NAN;

  if (p.tipo == P_M1V) {
    w1r = (t >= 0.3f && t < 1.8f) ? 150 : (t >= 1.8f ? 80 : 0);
    u1 = pidVel(c1v, g1, 1, w1r, e1.w, true);
  } else if (p.tipo == P_M3V) {
    w3r = (t >= 0.3f && t < 1.8f) ? 55 : (t >= 1.8f ? 35 : 0);
    u3 = pidVel(c3v, g3, 3, w3r, e3.w, true);
  } else if (p.tipo == P_M2P) {
    x2r = ((t >= 0.3f && t < 1.8f) ? 6.0f : (t >= 1.8f ? 2.0f : 0.0f)) / R_MM;
    u2 = pidPos(c2p, g2, x2r, e2.th);
  } else if (p.tipo == P_CASC) {
    const float wd = 48, salto = 60 * PI / 180;
    float ref = (t >= 0.3f ? wd * (t - 0.3f) : 0) + (t >= 2.0f ? salto : 0), dref = t >= 0.3f ? wd : 0;
    ef = ref - e1.th;
    w1r = pidFase(ef, dref);
    u1 = pidVel(c1v, g1, 1, w1r, e1.w, false);
  } else {
    const bool girando = t >= T_DISCO_INI && t < p.tFin;
    w3r = girando ? W3_EXP : 0;
    const float thd = RELACION * e3.th, wd = RELACION * e3.w;
    p.drefF += TS / TAU_DREF * (wd - p.drefF);
    float thRef = thd, wRef = p.drefF;

    if (estrategia == 'b') {
      if (!p.virtIni && girando) { p.thv = e3.th; p.virtIni = true; }
      p.wv = limitar(p.wv, w3r, ACC_DISCO * TS);
      p.thv += p.wv * TS;
      float corr = p.virtIni ? pidFaseDisco(p.thv - e3.th, DW_B_FRAC * fabsf(W3_EXP)) : 0;
      float w3ref = p.wv + corr;
      u3 = pidVel(c3v, g3, 3, w3ref, e3.w, p.wv == 0 && w3r == 0);
      w3r = w3ref;
      thRef = RELACION * p.thv; wRef = RELACION * p.wv;
    } else {
      u3 = pidVel(c3v, g3, 3, w3r, e3.w, true);
    }

    if (t >= T_SINC_INI && t < p.tFin) {
      if (estrategia == 'c' && p.faseC < 2) {
        if (p.faseC == 0) {
          p.w1c = -p.drefF;
          if (t >= T_SINC_INI + T_C_INVIERTE) p.faseC = 1;
        } else {
          p.w1c = limitar(p.w1c, p.drefF, accMax * TS);
          if (fabsf(p.w1c - p.drefF) < 0.5f) { p.faseC = 2; p.offset = offsetCercano(thd, e1.th); p.ini = true; p.tEng = t; Ip1 = 0; }
        }
        w1r = p.w1c;
      } else {
        if (!p.ini) {
          p.ini = true; p.tEng = t;
          if (estrategia == 'd') planificar(thd, wd); else p.offset = offsetCercano(thRef, e1.th);
        }
        float rRef = 0, vRef = 0;
        if (estrategia == 'd' && p.plan) { refPlan(p.tPlan, rRef, vRef); p.tPlan += TS; }
        float efc = thRef + p.offset + rRef - e1.th;
        w1r = pidFase(efc, wRef + vRef);
      }
      u1 = pidVel(c1v, g1, 1, w1r, e1.w, false);
      if (p.ini) ef = thd + p.offset - e1.th;
    }

    if (isnan(ef)) p.efF = NAN; else if (isnan(p.efF)) p.efF = ef; else p.efF += TS / TAU_EF * (ef - p.efF);
    if (!isnan(ef) && p.ini && t > p.tEng + 1.0f && !p.plan) {
      float a = fabsf(ef); p.sumE2 += (double)ef * ef; p.nE++; if (a > p.maxE) p.maxE = a;
    }

    if (p.conM2) {
      const float xin = fminf(X_IN_MM, CARRERA_UTIL) / R_MM, x2 = e2.th * R_MM;
      const bool ok = !isnan(p.efF) && fabsf(p.efF) < TOL_IN;
      const bool fuera = isnan(p.efF) || fabsf(p.efF) > TOL_OUT;
      const float obj = (p.est == EI_AVANZA || p.est == EI_ATRAVESADA || p.est == EI_RECUPERA) ? xin : 0;
      const bool llego = p.x2rf == obj && fabsf(x2 - obj * R_MM) < TOL_X2_MM;
      switch (p.est) {
        case EI_RETRAIDA:
          p.tDentro = ok ? p.tDentro + TS : 0;
          if (p.tDentro >= T_OK) p.est = EI_AVANZA;
          else if (t >= T_ABORTA) return "no se alineo en 20 s";
          break;
        case EI_AVANZA:
          if (fuera && x2 < X_LLAVE_ENTRA) p.est = EI_ABORTA;
          else if (llego) { p.est = EI_ATRAVESADA; p.tIns = 0; p.tDentro = 0; }
          break;
        case EI_ATRAVESADA:
          p.tIns += TS; p.tDentro = ok ? p.tDentro + TS : 0;
          if (p.tIns >= T_HOLD && p.tDentro >= T_OK) p.est = EI_REGRESA;
          break;
        case EI_REGRESA:
          if (fuera && x2 > X_LLAVE_ENTRA) p.est = EI_RECUPERA;
          else if (llego) return "insercion completa";
          break;
        case EI_ABORTA:
          if (llego) { p.est = EI_RETRAIDA; p.tDentro = 0; }
          break;
        case EI_RECUPERA:
          if (llego) { p.est = EI_ATRAVESADA; p.tIns = 0; p.tDentro = 0; }
          break;
      }
      const bool atras = p.est == EI_AVANZA || p.est == EI_ATRAVESADA || p.est == EI_RECUPERA;
      const float x2ant = p.x2rf;
      perfilM2(p, atras ? xin : 0);
      x2r = p.x2rf;
      u2 = constrain(pidPos(c2p, g2, x2r, e2.th) + feedforward(2, (p.x2rf - x2ant) / TS), -U_MAX, U_MAX);
    }

    if (p.tPert > 0) { u3 = constrain(u3 + p.pert, -U_MAX, U_MAX); p.tPert -= TS; }
  }

  const float x2mm = e2.th * R_MM;
  if ((p.tipo == P_M2P || p.conM2) && (x2mm < -2.0f || x2mm > CARRERA_UTIL + 1.0f)) return "FALLA: M2 fuera de carrera";
  if (fabsf(u2) >= 250 && fabsf(x2r * R_MM - x2mm) > 5) { if (++p.satM2 > 40) return "FALLA: M2 saturado sin avanzar (sentido o traba)"; } else p.satM2 = 0;
  if ((p.tipo == P_M2P || p.conM2) && fabsf(u2) >= 200 && e2.c2 == e2.c0) { if (++p.traba2 > 50) return "FALLA: M2 empujando sin moverse (tope o traba)"; } else p.traba2 = 0;
  if (fabsf(u3) >= 200 && fabsf(e3.w) < 5) { if (++p.traba3 > 50) return "FALLA: M3 trabado o encoder sin senal"; } else p.traba3 = 0;
  if (fabsf(u1) >= 250 && fabsf(e1.w) < 5 && t > 0.5f) { if (++p.traba1 > 50) return "FALLA: M1 trabado o encoder sin senal"; } else p.traba1 = 0;

  pedirDuty(1, u1); pedirDuty(2, u2); pedirDuty(3, u3);
  regMuestra(e1.c2, e2.c2, e3.c2, u1, u2, u3, w1r, w3r, x2r * R_MM, ef, p.est);
  estOut = p.est; efOut = p.efF;
  return nullptr;
}
