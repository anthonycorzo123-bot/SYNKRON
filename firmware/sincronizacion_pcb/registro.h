#pragma once
#include "config.h"
#include "esp_heap_caps.h"

struct Reg {
  int32_t c1, c2, c3;
  int16_t u1x10, u2x10, u3x10, w1r10, w3r10, x2r10, ef_mrad;
  uint8_t est;
};

constexpr int REG_BLOQUE = 1000;
constexpr int REG_BLOQUES_MAX = 6;
Reg *regBloque[REG_BLOQUES_MAX] = {};
int regCap = 0;

volatile bool regActivo = false;
volatile bool regVolcarPend = false;
int regTipo = 0, regDecim = 1, regMotor = 0;
uint32_t regK = 0;
volatile int regN = 0;

int iniciarRegistro() {
  for (int b = 0; b < REG_BLOQUES_MAX; b++) {
    regBloque[b] = (Reg *)heap_caps_malloc(REG_BLOQUE * sizeof(Reg), MALLOC_CAP_8BIT);
    if (!regBloque[b]) break;
    regCap += REG_BLOQUE;
  }
  return regCap;
}
inline Reg &regEn(int i) { return regBloque[i / REG_BLOQUE][i % REG_BLOQUE]; }
inline bool regOcupado() { return regActivo || regVolcarPend; }

bool regIniciar(int tipo, float T) {
  if (regOcupado() || regCap == 0) return false;
  int N = (int)(T / TS) + 1;
  regDecim = (N + regCap - 1) / regCap; if (regDecim < 1) regDecim = 1;
  regTipo = tipo; regK = 0; regN = 0; regActivo = true;
  return true;
}

static inline int16_t a16(float v) { return (int16_t)constrain(lroundf(v), -32000L, 32000L); }

void regMuestra(int32_t c1, int32_t c2, int32_t c3, float u1, float u2, float u3,
                float w1r, float w3r, float x2r_mm, float ef, uint8_t est) {
  if (!regActivo) return;
  if (regK++ % regDecim != 0 || regN >= regCap) return;
  Reg &r = regEn(regN);
  r.c1 = c1; r.c2 = c2; r.c3 = c3;
  r.u1x10 = a16(u1 * 10); r.u2x10 = a16(u2 * 10); r.u3x10 = a16(u3 * 10);
  r.w1r10 = a16(w1r * 10); r.w3r10 = a16(w3r * 10); r.x2r10 = a16(x2r_mm * 10);
  r.ef_mrad = isnan(ef) ? 0 : a16(ef * 1000); r.est = est;
  regN = regN + 1;
}

void regMuestraId(int32_t c, float w, float u) {
  if (!regActivo) return;
  if (regK++ % regDecim != 0 || regN >= regCap) return;
  Reg &r = regEn(regN);
  r.c1 = c; r.w1r10 = a16(w * 10); r.u1x10 = a16(u * 10);
  regN = regN + 1;
}

void regTerminar() {
  if (!regActivo) return;
  regActivo = false; regVolcarPend = true;
}

void regVolcar() {
  int n = regN;
  if (regTipo >= 8) {
    const float ts = TS * regDecim;
    Serial.printf("INICIO_DATOS prueba=%d motor=%d Ts=%dms\n", regTipo, regMotor, TS_MS * regDecim);
    Serial.println("k,t_s,c,w_rad_s,u");
    for (int k = 0; k < n; k++) {
      Reg &r = regEn(k);
      Serial.printf("%d,%.2f,%ld,%.1f,%.1f\n", k, k * ts, (long)r.c1, r.w1r10 / 10.0, r.u1x10 / 10.0);
    }
    Serial.println("FIN_DATOS");
    regVolcarPend = false;
    return;
  }
  Serial.printf("INICIO_DATOS prueba=%d Ts=%dms\n", regTipo, TS_MS * regDecim);
  Serial.println("k,c1,c2,c3,u1,u2,u3,w1_ref,w3_ref,x2_ref_mm,e_fase_rad,i1_A,estado");
  for (int k = 0; k < n; k++) {
    Reg &r = regEn(k);
    Serial.printf("%d,%ld,%ld,%ld,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.3f,0.0000,%d\n", k,
                  (long)r.c1, (long)r.c2, (long)r.c3, r.u1x10 / 10.0, r.u2x10 / 10.0, r.u3x10 / 10.0,
                  r.w1r10 / 10.0, r.w3r10 / 10.0, r.x2r10 / 10.0, r.ef_mrad / 1000.0, r.est);
  }
  Serial.println("FIN_DATOS");
  regVolcarPend = false;
}
