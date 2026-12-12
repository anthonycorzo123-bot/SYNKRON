#pragma once
#include "config.h"

enum ModoSalida : uint8_t { SAL_NORMAL, SAL_FRENO, SAL_SUELTO };

struct Motor {
  int pwm, in1, in2;
  volatile int sgnOut;
  float uObj;
  float u;
  ModoSalida modo;
  int8_t dirAct;
};

Motor MOT[4] = {
  {0, 0, 0, 1, 0, 0, SAL_SUELTO, 0},
  {M1_PWM, M1_IN1, M1_IN2, 1, 0, 0, SAL_SUELTO, 0},
  {M2_PWM, M2_IN1, M2_IN2, 1, 0, 0, SAL_SUELTO, 0},
  {M3_PWM, M3_IN1, M3_IN2, 1, 0, 0, SAL_SUELTO, 0}};

volatile float pasoRampa = U_MAX * TS_MS / T_RAMPA_MS_DEF;
volatile int tRampaMs = T_RAMPA_MS_DEF;

void fijarRampa(int ms) {
  tRampaMs = ms;
  pasoRampa = (ms <= 0) ? 1e9f : U_MAX * TS_MS / ms;
}

static inline uint32_t aPWM(float u) {
  float a = fabsf(u);
  if (a > U_MAX) a = U_MAX;
  return (uint32_t)lroundf(a * PWM_MAX / U_MAX);
}

void salidaFisica(Motor &m) {
  if (m.modo == SAL_FRENO) {
    ledcWrite(m.pwm, 0); digitalWrite(m.in1, HIGH); digitalWrite(m.in2, HIGH); m.dirAct = 0; return;
  }
  if (m.modo == SAL_SUELTO) {
    ledcWrite(m.pwm, 0); digitalWrite(m.in1, LOW); digitalWrite(m.in2, LOW);
    ledcWrite(m.pwm, PWM_MAX);
    m.dirAct = 0; return;
  }
  float d = m.sgnOut * m.u;
  int8_t dir = d > 0 ? 1 : (d < 0 ? -1 : m.dirAct);
  if (dir == 0) dir = 1;
  if (dir != m.dirAct) {
    ledcWrite(m.pwm, 0);
    digitalWrite(m.in1, dir > 0 ? HIGH : LOW); digitalWrite(m.in2, dir < 0 ? HIGH : LOW);
    m.dirAct = dir;
  }
  ledcWrite(m.pwm, aPWM(d));
}

void actualizarMotor(int k) {
  Motor &m = MOT[k];
  if (m.modo == SAL_NORMAL) {
    float obj = constrain(m.uObj, -U_MAX, U_MAX);
    float du = obj - m.u, p = pasoRampa;
    if (du > p) du = p; else if (du < -p) du = -p;
    m.u += du;
  } else {
    m.u = 0; m.uObj = 0;
  }
  salidaFisica(m);
}

void pedirDuty(int k, float u) { MOT[k].modo = SAL_NORMAL; MOT[k].uObj = u; }
void frenar(int k)  { MOT[k].modo = SAL_FRENO;  MOT[k].uObj = 0; MOT[k].u = 0; }
void soltar(int k)  { MOT[k].modo = SAL_SUELTO; MOT[k].uObj = 0; MOT[k].u = 0; }
void frenarTodo()   { for (int k = 1; k <= 3; k++) frenar(k); }
void soltarTodo()   { for (int k = 1; k <= 3; k++) soltar(k); }

bool iniciarMotores() {
  bool ok = true;
  for (int k = 1; k <= 3; k++) {
    Motor &m = MOT[k];
    pinMode(m.in1, OUTPUT); pinMode(m.in2, OUTPUT);
    digitalWrite(m.in1, LOW); digitalWrite(m.in2, LOW);
    ok &= ledcAttach(m.pwm, PWM_FREQ, PWM_BITS);
    ledcWrite(m.pwm, 0);
    soltar(k); salidaFisica(m);
  }
  return ok;
}
