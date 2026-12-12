#pragma once
#include <Arduino.h>

constexpr int M1_PWM = 27, M1_IN1 = 25, M1_IN2 = 26, M1_EA = 34, M1_EB = 35;
constexpr int M2_PWM = 14, M2_IN1 = 32, M2_IN2 = 33, M2_EA = 36, M2_EB = 39;
constexpr int M3_PWM = 23, M3_IN1 = 16, M3_IN2 = 17, M3_EA = 18, M3_EB = 19;
constexpr int PIN_STBY = 13, PIN_ESTOP_SNS = 4;

constexpr float V_MOTOR = 12.0f;
constexpr int   PWM_FREQ = 20000;
constexpr int   PWM_BITS = 11;
constexpr int   PWM_MAX = (1 << PWM_BITS) - 1;
constexpr float U_MAX = 255.0f;
constexpr int   T_RAMPA_MS_DEF = 50;

constexpr float RELACION = -0.48f;
constexpr int   SIMETRIA_LLAVE = 2;

constexpr float CPR[4] = {1, 44.0f, 44.0f * 56.0f, 44.0f};
constexpr float I_EXTRA_M2 = 1.0f;
constexpr float R_MM = 21.7f / I_EXTRA_M2;
constexpr float CARRERA_UTIL = 49.34f;
constexpr float X_LLAVE_ENTRA = 11.42f;
constexpr float GROSOR_DISCO = 18.0f;
constexpr float HOJA_LLAVE = 17.0f;
constexpr float X_LLAVE_LIBRE = X_LLAVE_ENTRA + GROSOR_DISCO + HOJA_LLAVE;
constexpr float X_IN_DEF = 48.0f;

constexpr int   TS_MS = 10;
constexpr float TS = TS_MS / 1000.0f;
constexpr int   T_TELEM_MS = 50;
constexpr int   T_MONITOR_MS = 250;
constexpr int   T_WATCHDOG_MS = 50;
constexpr float DPI = 2.0f * PI;
constexpr float TOL_IN = 4.0f * PI / 180, TOL_OUT = 8.0f * PI / 180;
constexpr float T_OK = 0.3f;
constexpr float TAU_EF = 0.15f;

constexpr uint32_t BAUDIOS = 921600;
constexpr int PCNT_LIM = 30000;
constexpr int PCNT_FILTRO_NS = 1000;
