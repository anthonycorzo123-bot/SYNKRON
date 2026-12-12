#pragma once
#include "config.h"
#include "motores.h"
#include "encoder.h"
#include "registro.h"

constexpr int ID_MAX = 12;
constexpr float ID_DEF[] = {0, 100, 200, 100, 0, -100, -200, -100, 0};
constexpr int ID_NDEF = sizeof(ID_DEF) / sizeof(ID_DEF[0]);
constexpr float ID_T_ESC_DEF = 1.5f, ID_T_RAMPA_DEF = 40.0f, ID_T_MAX = 60.0f;
constexpr float ID_U_TRABA = 150.0f, ID_W_TRABA = 2.0f, M2_MARGEN = 3.0f;
constexpr int ID_CICLOS_TRABA = 50;
constexpr int PRUEBA_ID_ESCALONES = 8, PRUEBA_ID_RAMPA = 9;

struct Ident { int m; bool rampa; float d[ID_MAX]; int n; float tEsc, T, dMax, t; int traba; };
Ident ID;
float idPend[ID_MAX];
int idPendN = 0;
volatile bool m2Cero = false;

const char *idIniciar(int m, bool rampa, float a, float b) {
  if (m == 2 && !m2Cero) return "M2: primero h con el carro retraido.";
  if (m == 2 && rampa) return "M2: la rampa lenta no cabe en la carrera. Use i2 con escalones cortos.";
  float T = rampa ? a : idPendN * a;
  if (T <= 0 || T > ID_T_MAX) return "Duracion fuera de rango (maximo 60 s).";
  if (!regIniciar(rampa ? PRUEBA_ID_RAMPA : PRUEBA_ID_ESCALONES, T)) return "Registro ocupado: espere el CSV anterior.";
  regMotor = m;
  ID.m = m; ID.rampa = rampa; ID.n = idPendN; ID.t = 0; ID.traba = 0;
  memcpy(ID.d, idPend, sizeof ID.d);
  if (rampa) { ID.T = a; ID.dMax = b; } else ID.tEsc = a;
  return nullptr;
}

float idDuty() {
  if (!ID.rampa) { int i = (int)(ID.t / ID.tEsc); return i < ID.n ? ID.d[i] : NAN; }
  if (ID.t > ID.T) return NAN;
  float x = 4.0f * ID.t / ID.T;
  return (x < 1 ? x : x < 3 ? 2 - x : x - 4) * ID.dMax;
}

const char *idPaso() {
  float u = idDuty();
  ID.t += TS;
  if (isnan(u)) return "fin";
  const Encoder &e = ENC[ID.m];
  if (fabsf(u) >= ID_U_TRABA && fabsf(e.w) < ID_W_TRABA) {
    if (++ID.traba > ID_CICLOS_TRABA) return "motor trabado o encoder sin senal";
  } else ID.traba = 0;
  if (ID.m == 2) {
    float x = e.th * R_MM;
    if ((u > 0 && x >= CARRERA_UTIL - M2_MARGEN) || (u < 0 && x <= M2_MARGEN)) return "M2 llego al limite de carrera";
  }
  pedirDuty(ID.m, u);
  return nullptr;
}

void idRegistrar() { regMuestraId(ENC[ID.m].c2, ENC[ID.m].w, MOT[ID.m].u); }
