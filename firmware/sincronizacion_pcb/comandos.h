#pragma once
#include <Preferences.h>
#include "nucleo.h"

Preferences pref;
bool monitor = false, telemetria = false;
volatile bool guardarSintoniaPend = false;

void cargarSignos() {
  pref.begin("sincpcb", false);
  for (int k = 1; k <= 3; k++) {
    char a[4] = {'e', char('0' + k), 0}, b[4] = {'o', char('0' + k), 0};
    ENC[k].sgnEnc = pref.getInt(a, 1); MOT[k].sgnOut = pref.getInt(b, 1);
  }
}
void guardarSignos() {
  for (int k = 1; k <= 3; k++) {
    char a[4] = {'e', char('0' + k), 0}, b[4] = {'o', char('0' + k), 0};
    pref.putInt(a, ENC[k].sgnEnc); pref.putInt(b, MOT[k].sgnOut);
  }
}

bool cargarSintonia() {
  restaurarDefecto();
  Sintonia t;
  if (pref.getBytesLength("sint") != sizeof t) return false;
  pref.getBytes("sint", &t, sizeof t);
  if (t.version != VERSION_SINTONIA) return false;
  aplicarSintonia(t); return true;
}
void guardarSintonia() {
  Sintonia t = sintoniaActual();
  pref.putBytes("sint", &t, sizeof t);
  Serial.println("Ganancias y feedforward guardados en la flash (se cargan al encender).");
}

void ayuda() {
  Foto f = leerFoto();
  Serial.println("Comandos: ? x k h a t<m> z<m> y<m> o<m>,<duty> n<m>[,vueltas] u<ms> v T1/T0 g<l>,kp,ki,kd f<m>,a,b G D i<m>[,t,d1,...] j<m>[,T,dmax]");
  Serial.printf("Estado: %s%s | modo: %s | hardware: %s\n", NOMBRE_SIS[f.sis], f.rearmando ? " (rearmando)" : "",
                NOMBRE_MODO[f.modo], hwOK ? "ok" : "FALLA (PWM o PCNT)");
  Serial.printf("Signos enc/out: M1 %d/%d  M2 %d/%d  M3 %d/%d\n",
                ENC[1].sgnEnc, MOT[1].sgnOut, ENC[2].sgnEnc, MOT[2].sgnOut, ENC[3].sgnEnc, MOT[3].sgnOut);
  Serial.printf("Cuentas/vuelta: M1 %.0f  M2 %.0f  M3 %.0f | M2 %.1f mm/rad | rampa %d ms\n",
                CPR[1], CPR[2], CPR[3], R_MM, (int)tRampaMs);
  Serial.printf("Lazo %d ms: %lu ciclos, %lu atrasados, maximo %lu us | PWM %d Hz, %d bits\n",
                TS_MS, (unsigned long)f.ciclo, (unsigned long)f.atrasos, (unsigned long)f.tmaxUs, PWM_FREQ, PWM_BITS);
  Serial.printf("Registro: %d muestras (%.0f s a %d ms) | telemetria %s\n", regCap, regCap * TS, TS_MS, telemetria ? "ON" : "OFF");
  Serial.println("Pruebas: 1 2 3 4 s e l<seg> | m<a|b|c|d> w<rad/s> p<mm> V<mm/s> B<mm/s2> A<rad/s2> P<duty>,<ms>");
  Serial.printf("Ganancias: M1 vel [%g %g %g]  M1 fase [%g %g %g]  M2 pos [%g %g %g]  M3 vel [%g %g %g]  M3 fase [%g %g %g]\n",
                g1[0], g1[1], g1[2], g1p[0], g1p[1], g1p[2], g2[0], g2[1], g2[2], g3[0], g3[1], g3[2], g3f[0], g3f[1], g3f[2]);
  Serial.printf("Sincronizacion: estrategia %c | M3 %.1f rad/s (disco %.1f) | insercion %.2f mm a %.0f mm/s y %.0f mm/s2 | aceleracion llave %.0f rad/s2 | M2 en cero: %s\n",
                estrategia, W3_EXP, RELACION * W3_EXP, X_IN_MM, V_INS, A_INS, accMax, m2Cero ? "si" : "NO");
  Serial.printf("Feedforward (a, b): M1 %g, %g  M2 %g, %g  M3 %g, %g\n",
                FF[1][0], FF[1][1], FF[2][0], FF[2][1], FF[3][0], FF[3][1]);
}

void uso(const char *t) { Serial.printf("Uso: %s\n", t); }

void comando(char *s) {
  while (*s == ' ') s++;
  if (!*s) return;
  char c = s[0]; const char *arg = s + 1; int m = atoi(arg);
  Solicitud q = {c, m, 0, 0, 0};
  switch (c) {
    case '?': ayuda(); break;
    case 'v': monitor = !monitor; Serial.println(monitor ? "Monitor ON" : "Monitor OFF"); break;
    case 'u': {
      int ms = atoi(arg);
      if (!*arg || ms < 0 || ms > 2000) { uso("u<ms>  (0 = sin rampa, maximo 2000)"); break; }
      fijarRampa(ms); Serial.printf("Rampa: 0 -> 255 en %d ms\n", ms); break; }
    case 'x': case 'k': case 'h': case 'a': case '1': case '2': case '3': case '4': case 's': case 'e': enviar(q); break;
    case 'l': q.a = *arg ? atof(arg) : 60.0f; enviar(q); break;
    case 'm':
      if (*arg < 'a' || *arg > 'd') { uso("m<a|b|c|d>  a maestro-esclavo, b maestro virtual, c sentidos contrarios, d encuentro planificado"); break; }
      q.m = *arg; enviar(q); break;
    case 'w': case 'p':
      if (!*arg) { uso(c == 'w' ? "w<rad/s>  ej: w-50" : "p<mm>  ej: p48"); break; }
      q.a = atof(arg); enviar(q); break;
    case 'A': case 'V': case 'B':
      q.a = atof(arg);
      if (q.a <= 0) { uso(c == 'A' ? "A<rad/s2>  ej: A150" : c == 'B' ? "B<mm/s2>  ej: B600" : "V<mm/s>  ej: V60"); break; }
      enviar(q); break;
    case 'P': {
      float du = 0, ms = 0;
      if (sscanf(arg, "%f,%f", &du, &ms) == 2 && du > 0 && ms > 0) { q.a = constrain(du, 0.0f, U_MAX); q.b = constrain(ms, 0.0f, 5000.0f); enviar(q); }
      else uso("P<duty>,<ms>  ej: P120,300");
      break; }
    case 'i': {
      if (leerFoto().modo == MODO_IDENT) { Serial.println("Ya hay una identificacion en curso (x para parar)."); break; }
      char buf[96]; strncpy(buf, arg, sizeof buf - 1); buf[sizeof buf - 1] = 0;
      char *tok = strtok(buf, ",");
      int mm = tok ? atoi(tok) : 0;
      if (mm < 1 || mm > 3) { uso("i<m>[,t_escalon,d1,d2,...]  ej: i3  |  i3,1.5,0,100,200,100,0,-100,-200,-100,0"); break; }
      float tEsc = ID_T_ESC_DEF; int n = 0;
      if ((tok = strtok(nullptr, ","))) tEsc = atof(tok);
      while ((tok = strtok(nullptr, ",")) && n < ID_MAX) idPend[n++] = constrain((float)atof(tok), -U_MAX, U_MAX);
      if (n == 0) { memcpy(idPend, ID_DEF, sizeof ID_DEF); n = ID_NDEF; }
      if (tEsc <= 0) { uso("t_escalon > 0"); break; }
      idPendN = n; q.m = mm; q.a = tEsc; enviar(q); break; }
    case 'j': {
      if (leerFoto().modo == MODO_IDENT) { Serial.println("Ya hay una identificacion en curso (x para parar)."); break; }
      int mm = 0; float T = ID_T_RAMPA_DEF, dmax = U_MAX;
      int n = sscanf(arg, "%d,%f,%f", &mm, &T, &dmax);
      if (n < 1 || mm < 1 || mm > 3 || T <= 0 || dmax <= 0) { uso("j<m>[,T_s,duty_max]  ej: j1  |  j3,40,255"); break; }
      q.m = mm; q.a = T; q.b = constrain(dmax, 0.0f, U_MAX); enviar(q); break; }
    case 't': case 'z': case 'y':
      if (m < 1 || m > 3) { uso("t<m>, z<m> o y<m>  con m = 1, 2 o 3"); break; }
      enviar(q); break;
    case 'o': {
      int mm = 0; float du = 0;
      if (sscanf(arg, "%d,%f", &mm, &du) == 2 && mm >= 1 && mm <= 3) {
        q.m = mm; q.a = constrain(du, -U_MAX, U_MAX); enviar(q);
      } else uso("o<m>,<duty>  ej: o1,120  (duty de -255 a 255)");
      break; }
    case 'g': {
      int l = 0; float kp, ki, kd;
      if (sscanf(arg, "%d,%f,%f,%f", &l, &kp, &ki, &kd) == 4 && ganancias(l)) { q.m = l; q.a = kp; q.b = ki; q.c = kd; enviar(q); }
      else uso("g<l>,kp,ki,kd  l = 1 (M1 vel), 4 (M1 fase), 2 (M2 pos), 3 (M3 vel), 5 (M3 fase)");
      break; }
    case 'f': {
      int mm = 0; float a, b;
      if (sscanf(arg, "%d,%f,%f", &mm, &a, &b) == 3 && mm >= 1 && mm <= 3 && a >= 0) { q.m = mm; q.a = a; q.b = b; enviar(q); }
      else uso("f<m>,a,b  (w = a*D - b; a = 0 quita el feedforward)  ej: f1,366,52");
      break; }
    case 'T':
      telemetria = (atoi(arg) != 0);
      if (telemetria) Serial.println("TH,t_ms,sis,modo,est,w1,w3,w_disco,e_fase_deg,x2_mm,u1,u2,u3,paro,th1_deg,thd_deg");
      else Serial.println("Telemetria OFF");
      break;
    case 'G':
      if (leerFoto().modo != MODO_REPOSO) { Serial.println("Primero x: G solo con el sistema en reposo."); break; }
      guardarSintoniaPend = true; break;
    case 'D':
      if (leerFoto().modo != MODO_REPOSO) { Serial.println("Primero x: D solo con el sistema en reposo."); break; }
      pref.remove("sint"); enviar(q); break;
    case 'n': {
      int mm = 0; float vu = 0; int n = sscanf(arg, "%d,%f", &mm, &vu);
      if (n >= 1 && mm >= 1 && mm <= 3 && (n == 1 || vu > 0)) { q.m = mm; q.b = (n == 2) ? vu : -1; enviar(q); }
      else uso("n<m> para empezar, n<m>,<vueltas> para terminar  ej: n1  ...  n1,10");
      break; }
    default: Serial.println("Comando no reconocido. Envie ?");
  }
}

void atenderLoop() {

  static char linea[96]; static int n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (n) { linea[n] = 0; comando(linea); n = 0; } }
    else if (n < (int)sizeof(linea) - 1) linea[n++] = ch;
  }

  Msg msg;
  while (xQueueReceive(colaMsg, &msg, 0) == pdTRUE) Serial.println(msg.t);

  static uint32_t tLatido = millis(), latidoVisto = 0;
  if (guardarSignosPend) { guardarSignosPend = false; guardarSignos(); tLatido = millis(); }
  if (guardarSintoniaPend) { guardarSintoniaPend = false; guardarSintonia(); tLatido = millis(); }

  uint32_t l = latido;
  if (l != latidoVisto) { latidoVisto = l; tLatido = millis(); }
  else if (sis == SIS_LISTO && !fallaWatchdog && millis() - tLatido > (uint32_t)T_WATCHDOG_MS) {
    stbyBajo(); fallaWatchdog = true;
    Serial.println("FALLA: la tarea de control no responde -> STBY apagado");
  }

  if (regVolcarPend) { regVolcar(); return; }

  static uint32_t tt = 0;
  if (telemetria && millis() - tt >= (uint32_t)T_TELEM_MS) {
    tt = millis(); Foto f = leerFoto();
    float a1 = fmodf(f.th[1] * 180.0f / PI, 360.0f), ad = fmodf(RELACION * f.th[3] * 180.0f / PI, 360.0f);
    if (a1 < 0) a1 += 360.0f;
    if (ad < 0) ad += 360.0f;
    Serial.printf("T,%lu,%d,%d,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%d,%.1f,%.1f\n",
      (unsigned long)(f.ciclo * TS_MS), f.sis, f.modo, f.est, f.w[1], f.w[3], RELACION * f.w[3],
      f.ef * 180.0f / PI, f.th[2] * R_MM, f.u[1], f.u[2], f.u[3], f.sis == SIS_PARO ? 1 : 0, a1, ad);
  }

  static uint32_t tm = 0;
  if (monitor && millis() - tm >= (uint32_t)T_MONITOR_MS) {
    tm = millis(); Foto f = leerFoto();
    Serial.printf("M1 %ld c (%.2f rad, %.1f rad/s, u %.0f) | M2 %ld c (%.1f mm, u %.0f) | M3 %ld c (disco %.2f rad, %.1f rad/s, u %.0f) | %s\n",
      (long)f.c[1], f.th[1], f.w[1], f.u[1], (long)f.c[2], f.th[2] * R_MM, f.u[2],
      (long)f.c[3], RELACION * f.th[3], f.w[3], f.u[3], NOMBRE_SIS[f.sis]);
  }
}
