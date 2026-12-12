#pragma once
#include "config.h"
#include "encoder.h"

struct PID { float I, eprev, df; };

constexpr float NF = 100.0f;

const float G1_DEF[3]  = {0.8f, 2.0f, 0};
const float G1P_DEF[3] = {16.0f, 20.0f, 0};
const float G2_DEF[3]  = {1700.0f, 1000.0f, 100.0f};
const float G3_DEF[3]  = {5.888f, 10.32f, 0};

const float FF_DEF[4][2] = {{0, 0}, {1091.0f, 33.0f}, {0, 0}, {242.0f, 37.0f}};
const float G3F_DEF[3] = {5.0f, 3.0f, 0};
constexpr float ACC_DEF = 150.0f;

float g1[3], g1p[3], g2[3], g3[3], g3f[3], FF[4][2], accMax;

void restaurarDefecto() {
  memcpy(g1, G1_DEF, sizeof g1); memcpy(g1p, G1P_DEF, sizeof g1p);
  memcpy(g2, G2_DEF, sizeof g2); memcpy(g3, G3_DEF, sizeof g3); memcpy(FF, FF_DEF, sizeof FF);
  memcpy(g3f, G3F_DEF, sizeof g3f); accMax = ACC_DEF;
}

struct Sintonia { uint32_t version; float g1[3], g1p[3], g2[3], g3[3], g3f[3], FF[4][2], acc; };
constexpr uint32_t VERSION_SINTONIA = 3;
Sintonia sintoniaActual() {
  Sintonia t; t.version = VERSION_SINTONIA;
  memcpy(t.g1, g1, sizeof g1); memcpy(t.g1p, g1p, sizeof g1p);
  memcpy(t.g2, g2, sizeof g2); memcpy(t.g3, g3, sizeof g3); memcpy(t.FF, FF, sizeof FF);
  memcpy(t.g3f, g3f, sizeof g3f); t.acc = accMax;
  return t;
}
void aplicarSintonia(const Sintonia &t) {
  memcpy(g1, t.g1, sizeof g1); memcpy(g1p, t.g1p, sizeof g1p);
  memcpy(g2, t.g2, sizeof g2); memcpy(g3, t.g3, sizeof g3); memcpy(FF, t.FF, sizeof FF);
  memcpy(g3f, t.g3f, sizeof g3f); accMax = t.acc;
}

PID c1v, c2p, c3v;
float Ip1 = 0, Ip3 = 0;

void borrarPID(PID &c) { c.I = 0; c.eprev = 0; c.df = 0; }
void borrarControl() { borrarPID(c1v); borrarPID(c2p); borrarPID(c3v); Ip1 = 0; Ip3 = 0; }

float *ganancias(int l) { return l == 1 ? g1 : l == 2 ? g2 : l == 3 ? g3 : l == 4 ? g1p : l == 5 ? g3f : nullptr; }

float feedforward(int m, float wr) {
  const float a = FF[m][0], b = FF[m][1];
  if (a <= 0 || fabsf(wr) <= 1) return 0;
  return (wr > 0 ? 1 : -1) * (fabsf(wr) + b) / a * U_MAX;
}

float pidVel(PID &c, const float *g, int m, float wr, float w, bool ceroPara) {
  float e = wr - w;
  float d = (e - c.eprev) / TS; c.df += TS * NF * (d - c.df); c.eprev = e;
  float In = c.I + g[1] * e * TS;
  float u = feedforward(m, wr) + g[0] * e + In + g[2] * c.df;
  if (fabsf(u) < U_MAX) c.I = In;
  if (ceroPara && wr == 0) { u = 0; c.I = 0; }
  return constrain(u, -U_MAX, U_MAX);
}

float pidPos(PID &c, const float *g, float xr, float x) {
  float e = xr - x;
  if (fabsf(e) <= DPI / CPR[2] + 1e-6f) e = 0;
  float d = (e - c.eprev) / TS; c.df += TS * NF * (d - c.df); c.eprev = e;
  float In = c.I + g[1] * e * TS;
  float u = g[0] * e + In + g[2] * c.df;
  if (fabsf(u) < U_MAX) c.I = In;
  return constrain(u, -U_MAX, U_MAX);
}

float pidFase(float ef, float wff) {
  float Ipn = Ip1 + g1p[1] * ef * TS;
  float wr = wff + g1p[0] * ef + Ipn;
  Ip1 = Ipn;
  return wr;
}

float pidFaseDisco(float e, float lim) {
  float Ipn = Ip3 + g3f[1] * e * TS;
  float c = g3f[0] * e + Ipn;
  if (fabsf(c) < lim) Ip3 = Ipn;
  return constrain(c, -lim, lim);
}
