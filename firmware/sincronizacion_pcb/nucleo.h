#pragma once
#include <stdarg.h>
#include "config.h"
#include "motores.h"
#include "encoder.h"
#include "paro.h"
#include "control.h"
#include "registro.h"
#include "ident.h"
#include "sincronizacion.h"

enum Modo : uint8_t { MODO_REPOSO, MODO_SENTIDO, MODO_LAZO_ABIERTO, MODO_CONTEO, MODO_IDENT, MODO_PRUEBA, MODO_ALINEAR };
const char *NOMBRE_MODO[7] = {"reposo", "prueba de sentido", "lazo abierto", "conteo a mano", "identificacion", "prueba/sincronizacion", "alineando a mano"};
const char *NOMBRE_PRUEBA[8] = {"", "M1 velocidad", "M2 posicion", "M3 velocidad", "M1 cascada", "sincronizacion con insercion", "sincronizacion 6 s", "sincronizacion larga"};

struct Solicitud { char tipo; int m; float a, b, c; };
struct Msg { char t[140]; };
struct Foto {
  uint8_t sis, modo, est; bool rearmando;
  float ef;
  int32_t c[4]; float w[4], th[4], u[4];
  uint32_t ciclo, atrasos, tmaxUs;
};

QueueHandle_t colaSol, colaMsg;
portMUX_TYPE muxFoto = portMUX_INITIALIZER_UNLOCKED;
Foto foto;
TaskHandle_t hTarea = nullptr;
volatile uint32_t latido = 0;
volatile bool guardarSignosPend = false;
bool hwOK = false;

Modo modo = MODO_REPOSO;
uint8_t estIns = 0;
float efActual = NAN;
uint32_t ciclo = 0, atrasos = 0, tmaxUs = 0;

int mAct = 0, faseModo = 0; float tModo = 0; int32_t cIni = 0;
int conteoM = 0; int32_t conteoBase = 0;
constexpr int DUTY_SENTIDO = 100;

void avisar(const char *fmt, ...) {
  Msg m; va_list ap; va_start(ap, fmt); vsnprintf(m.t, sizeof m.t, fmt, ap); va_end(ap);
  xQueueSend(colaMsg, &m, 0);
}

void entrarParo(const char *motivo) {
  stbyBajo(); soltarTodo(); borrarControl(); regTerminar();
  modo = MODO_REPOSO; efActual = NAN; estIns = 0; rearmando = false; paroISR = false;
  sis = SIS_PARO;
  avisar("PARO: %s. Motores apagados. Suelte el boton y envie k para rearmar.", motivo);
}

void revisarParo() {
  if (fallaWatchdog) { fallaWatchdog = false; entrarParo("watchdog (la tarea de control no respondio)"); return; }
  bool suelto = estopSuelto();
  if (rearmando) {
    ciclosRearme++;
    if (ciclosRearme >= 2 && (!suelto || paroISR)) {
      rearmando = false; paroISR = false; stbyBajo();
      avisar("No se pudo rearmar: el paro sigue presionado (o falla GPIO13 -> STBY). Suelte el boton y envie k.");
    } else if (ciclosRearme >= 5) {
      rearmando = false; paroISR = false; sis = SIS_LISTO;
      avisar("REARMADO: sistema LISTO.");
    }
    return;
  }
  if (sis == SIS_LISTO) { if (paroISR || !suelto) entrarParo("boton de paro presionado"); }
  else { paroISR = false; stbyBajo(); }
}

bool exigirListo() {
  if (sis == SIS_LISTO && !rearmando) return true;
  avisar("Sistema %s: envie k para habilitar.", NOMBRE_SIS[sis]);
  return false;
}

void atender(const Solicitud &s) {
  switch (s.tipo) {
    case 'x':
      frenarTodo(); modo = MODO_REPOSO; borrarControl(); regTerminar(); efActual = NAN; estIns = 0; avisar("PARADA"); break;
    case 'k':
      if (sis == SIS_LISTO) avisar("Ya esta LISTO.");
      else if (!hwOK) avisar("No se puede rearmar: fallo el hardware al iniciar (ver ?).");
      else { soltarTodo(); paroISR = false; ciclosRearme = 0; rearmando = true; stbyAlto(); }
      break;
    case 't':
      if (!exigirListo()) break;
      frenarTodo(); modo = MODO_SENTIDO; mAct = s.m; cIni = cuenta(s.m); tModo = 0; faseModo = 0; break;
    case 'o':
      if (!exigirListo()) break;
      if (modo != MODO_LAZO_ABIERTO) { frenarTodo(); modo = MODO_LAZO_ABIERTO; }
      pedirDuty(s.m, s.a);
      avisar("M%d en lazo abierto, duty %.1f (de 255, rampa %d ms). x para parar.", s.m, s.a, (int)tRampaMs);
      break;
    case 'n':
      if (s.b <= 0) {
        conteoM = s.m; conteoBase = cuenta(s.m);
        if (sis == SIS_LISTO) { frenarTodo(); modo = MODO_CONTEO; }
        avisar("Conteo M%d: motor suelto. Gire el eje de SALIDA a mano N vueltas completas y envie n%d,N", s.m, s.m);
      } else if (conteoM != s.m) {
        avisar("Primero envie n%d para empezar el conteo.", s.m);
      } else {
        int32_t tot = cuenta(s.m) - conteoBase;
        avisar("M%d: %ld cuentas en %.2f vueltas -> %.1f cuentas/vuelta (config.h: %.0f)",
               s.m, (long)tot, s.b, tot / s.b, CPR[s.m]);
        conteoM = 0; if (modo == MODO_CONTEO) modo = MODO_REPOSO;
      }
      break;
    case 'z':
      invertirEncoder(s.m); guardarSignosPend = true;
      avisar("M%d encoder signo %d", s.m, ENC[s.m].sgnEnc); break;
    case 'g': {
      float *g = ganancias(s.m);
      g[0] = s.a; g[1] = s.b; g[2] = s.c;
      if (s.m == 1) borrarPID(c1v); else if (s.m == 2) borrarPID(c2p); else if (s.m == 3) borrarPID(c3v); else if (s.m == 4) Ip1 = 0; else Ip3 = 0;
      avisar("Lazo %d: Kp %g Ki %g Kd %g", s.m, s.a, s.b, s.c); break; }
    case 'f':
      FF[s.m][0] = s.a; FF[s.m][1] = s.b;
      avisar("M%d feedforward: duty = (|w| + %g)/%g * 255%s", s.m, s.b, s.a, s.a <= 0 ? "  (a = 0: sin feedforward)" : ""); break;
    case 'D':
      restaurarDefecto(); borrarControl();
      avisar("Ganancias y feedforward: valores por defecto del codigo (flash borrada)."); break;
    case 'h':
      ponerCero(2); m2Cero = true; avisar("M2 en 0 mm (carro retraido)."); break;
    case 'i': case 'j': {
      if (!exigirListo()) break;
      const char *err = idIniciar(s.m, s.tipo == 'j', s.a, s.b);
      if (err) { avisar("%s", err); break; }
      frenarTodo(); borrarControl(); modo = MODO_IDENT;
      if (ID.rampa) avisar("Identificacion M%d: rampa 0 -> %.0f -> -%.0f -> 0 en %.1f s. x para parar.", s.m, ID.dMax, ID.dMax, ID.T);
      else avisar("Identificacion M%d: %d escalones de %.2f s (%.1f s). x para parar.", s.m, ID.n, ID.tEsc, ID.n * ID.tEsc);
      break; }
    case 'a':
      if (modo == MODO_ALINEAR) {
        ponerCero(1); ponerCero(3); frenar(1); frenar(3); modo = MODO_REPOSO;
        avisar("Alineado: M1 y M3 en cero (desfase 0).");
      } else {
        if (modo == MODO_PRUEBA || modo == MODO_IDENT) { avisar("Primero x."); break; }
        frenarTodo(); soltar(1); soltar(3); modo = MODO_ALINEAR;
        avisar("M1 y M3 sueltos. Alinee la llave con la ranura a mano y envie a otra vez.");
      }
      break;
    case 'm':
      estrategia = (char)s.m;
      avisar("Estrategia %c: %s", estrategia, estrategia == 'a' ? "maestro-esclavo" : estrategia == 'b' ? "maestro virtual" :
             estrategia == 'c' ? "sentidos contrarios y alinear" : "encuentro planificado"); break;
    case 'w': W3_EXP = s.a; avisar("M3: %.1f rad/s (disco %.1f rad/s)", W3_EXP, RELACION * W3_EXP); break;
    case 'p': X_IN_MM = constrain(s.a, 0.0f, CARRERA_UTIL); avisar("Insercion: %.2f mm", X_IN_MM); break;
    case 'V': V_INS = s.a; avisar("Velocidad de insercion: %.0f mm/s", V_INS); break;
    case 'B': A_INS = s.a; avisar("Aceleracion de insercion: %.0f mm/s2", A_INS); break;
    case 'A': accMax = s.a; avisar("Aceleracion maxima de la llave: %.0f rad/s2", accMax); break;
    case 'P':
      if (modo != MODO_PRUEBA || PR.tipo < P_E) { avisar("La perturbacion solo va durante una sincronizacion."); break; }
      PR.pert = (W3_EXP > 0 ? -1.0f : 1.0f) * s.a; PR.tPert = s.b / 1000.0f;
      avisar("Perturbacion: M3 frenado con duty %.0f durante %.0f ms", s.a, s.b); break;
    case '1': case '2': case '3': case '4': case 's': case 'e': case 'l': {
      if (!exigirListo()) break;
      if (modo == MODO_PRUEBA || modo == MODO_IDENT) { avisar("Ya hay una prueba en curso (x para parar)."); break; }
      int tipo = s.tipo == 'e' ? P_E : s.tipo == 's' ? P_S : s.tipo == 'l' ? P_L : s.tipo - '0';
      const char *err = prIniciar(tipo, s.a);
      if (err) { avisar("%s", err); break; }
      frenarTodo(); modo = MODO_PRUEBA;
      if (tipo >= P_E) avisar("Prueba %d (%s), estrategia %c, M3 %.0f rad/s, %.0f s%s. x para parar.", tipo, NOMBRE_PRUEBA[tipo],
                              estrategia, W3_EXP, PR.T, tipo == P_E ? ", insercion" : "");
      else avisar("Prueba %d (%s), %.1f s.", tipo, NOMBRE_PRUEBA[tipo], PR.T);
      break; }
    case 'y':
      frenar(s.m); MOT[s.m].sgnOut = -MOT[s.m].sgnOut; MOT[s.m].dirAct = 0; guardarSignosPend = true;
      avisar("M%d salida signo %d", s.m, MOT[s.m].sgnOut); break;
  }
}

void correrModo() {
  switch (modo) {
    case MODO_SENTIDO: {
      int k = mAct; tModo += TS;
      if (faseModo == 0) {
        pedirDuty(k, DUTY_SENTIDO);
        if (abs(cuenta(k) - cIni) >= 6 || tModo >= 0.3f) { frenar(k); faseModo = 1; tModo = 0; }
      } else if (tModo >= 0.15f) {
        int32_t dc = cuenta(k) - cIni;
        avisar("M%d: duty +%d -> cambio de conteo %ld. %s", k, DUTY_SENTIDO, (long)dc,
               dc > 0 ? "OK (sube)." : (dc < 0 ? "BAJA: envie z para corregir." : "NO SE MOVIO: revise cables, driver, encoder o el paro."));
        if (k == 2) avisar("  M2: con duty + el carro debe AVANZAR hacia el disco. Si retrocede: y2 y luego z2.");
        modo = MODO_REPOSO;
      }
      break; }
    case MODO_IDENT: {
      const char *r = idPaso();
      if (r) {
        frenar(ID.m); regTerminar(); modo = MODO_REPOSO;
        avisar("Identificacion M%d terminada: %s (%.2f s). Enviando CSV.", ID.m, r, ID.t);
      }
      break; }
    case MODO_PRUEBA: {
      uint8_t est = 0; float ef = NAN;
      const char *r = prPaso(est, ef);
      estIns = est; efActual = ef;
      if (r) {
        frenarTodo(); regTerminar(); modo = MODO_REPOSO; estIns = 0; efActual = NAN;
        if (PR.nE > 0) avisar("Prueba %d terminada: %s. Error de fase: %.1f grados rms, %.1f maximo. Enviando CSV.", PR.tipo, r,
                              sqrt(PR.sumE2 / PR.nE) * 180 / PI, PR.maxE * 180 / PI);
        else avisar("Prueba %d terminada: %s. Enviando CSV.", PR.tipo, r);
      }
      break; }
    case MODO_ALINEAR:
      soltar(1); soltar(3);
      break;
    case MODO_CONTEO:
      if (conteoM) soltar(conteoM);
      break;
    default: break;
  }
}

void publicarFoto() {
  Foto f;
  f.sis = sis; f.modo = modo; f.rearmando = rearmando; f.est = estIns; f.ef = efActual;
  for (int k = 0; k <= 3; k++) { f.c[k] = ENC[k].c2; f.w[k] = ENC[k].w; f.th[k] = ENC[k].th; f.u[k] = MOT[k].u; }
  f.ciclo = ciclo; f.atrasos = atrasos; f.tmaxUs = tmaxUs;
  portENTER_CRITICAL(&muxFoto); foto = f; portEXIT_CRITICAL(&muxFoto);
}
Foto leerFoto() { portENTER_CRITICAL(&muxFoto); Foto f = foto; portEXIT_CRITICAL(&muxFoto); return f; }

void tareaControl(void *) {
  TickType_t ult = xTaskGetTickCount();
  int64_t tPrev = esp_timer_get_time();
  for (;;) {
    xTaskDelayUntil(&ult, pdMS_TO_TICKS(TS_MS));
    int64_t t0 = esp_timer_get_time();
    if (t0 - tPrev > (TS_MS + 1) * 1000LL) atrasos++;
    tPrev = t0;
    for (int k = 1; k <= 3; k++) medir(k);
    revisarParo();
    Solicitud s;
    while (xQueueReceive(colaSol, &s, 0) == pdTRUE) atender(s);
    if (sis == SIS_LISTO && !rearmando) correrModo(); else soltarTodo();
    for (int k = 1; k <= 3; k++) actualizarMotor(k);
    if (modo == MODO_IDENT) idRegistrar();
    ciclo++; latido = latido + 1;
    publicarFoto();
    uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
    if (dt > tmaxUs) tmaxUs = dt;
  }
}

bool enviar(const Solicitud &s) { return xQueueSend(colaSol, &s, 0) == pdTRUE; }

void iniciarNucleo() {
  colaSol = xQueueCreate(16, sizeof(Solicitud));
  colaMsg = xQueueCreate(12, sizeof(Msg));
  publicarFoto();

  xTaskCreatePinnedToCore(tareaControl, "control", 6144, nullptr, 20, &hTarea, 0);
}
