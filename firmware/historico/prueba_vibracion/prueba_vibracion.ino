/*
  sincronizacion_3motores.ino - Proyecto de sincronizacion (Control Industrial I)
  ESP32 DevKit + DRV8833 (M1 llave, 5 V) + L298N (M3 disco canal A, M2 avance canal B, 12 V)
  + INA219 en la linea de M1 + encoders de 44 conteos/vuelta.

  Controladores elegidos en MATLAB (scripts\comparar_lazo.m, datos\eleccion.mat):
    M3 disco  velocidad : P   (AG)  Kp = 9.321                       + feedforward
    M1 llave  velocidad : PI  Kp = 6 Ki = 28.3 + feedforward  (AG daba PID 8.78/41.4/0.034; se bajo
                          la ganancia porque con 44 cuentas/vuelta hacia vibrar la llave +-10 grados)
    M1 llave  fase      : P   Kpp = 8  (cascada, + velocidad del disco como feedforward; AG daba 15.6)
    M2 avance posicion  : PD  (AG)  Kp = 838.4 Kd = 25.87, zona muerta +-1 cuenta
  Periodo de control 10 ms, velocidad = (c[k] - c[k-2]) / 20 ms, derivada filtrada (N = 100),
  anti-windup por integracion condicional, saturacion +-255. Igual que sim_lazo.m.

  Paquete de placas "esp32" de Espressif 3.x, placa "ESP32 Dev Module". Sin librerias externas.

  Comandos (Monitor Serie 115200, "Nueva linea"):
    ?          ayuda y estado
    t<m>       prueba de sentido del motor m (1, 2 o 3): pulso corto, dice si el conteo sube
    z<m>       invierte el signo del encoder del motor m (se guarda)
    y<m>       invierte el sentido de giro del motor m (se guarda)
    r          prueba de sentido llave/disco: M3 hacia atras y M1 adelante 0,5 s a baja velocidad.
               La llave y el disco deben girar IGUAL (vistos de frente). Si no: y1 y luego z1.
    a          alinear: suelta M1 y M3; coloca la llave alineada con la ranura a mano y envia 'a'
               otra vez para poner en cero M1 y M3 (desfase = 0)
    h          M2: la posicion actual es 0 mm. Hacerlo con la punta de la llave a 8 mm del disco.
    v          monitor cada 250 ms ON/OFF
    1          prueba M1 velocidad: 150 y 80 rad/s           (igual que la simulacion)
    2          prueba M2 posicion: 6 mm y 2 mm (sin tocar el disco, requiere h)
    3          prueba M3 velocidad: 55 y 35 rad/s (con el disco no pasa de ~63 rad/s)
    4          prueba M1 cascada: disco virtual a 48 rad/s y salto de 60 grados
    e          experimento completo: M3 gira, M1 se sincroniza, M2 inserta, retira y para
    s          solo sincronizacion (sin M2): M3 gira y M1 sigue al disco 6 s
    l<seg>     sincronizacion larga sin M2 para video (ej: l60 = 60 s, maximo 600). x para parar
    w<rad/s>   velocidad de M3 para 'e' (motor, con signo). Por defecto -70
    p<mm>      avance de M2 para insertar (por defecto 20 mm = 12 mm dentro del disco, maximo 26)
    g<l>,kp,ki,kd   cambia ganancias: l = 1 (M1 vel), 4 (M1 fase), 2 (M2 pos), 3 (M3 vel)
    x          PARADA de todo (tambien durante una prueba)
  Al terminar cada prueba imprime los datos (10 ms) entre INICIO_DATOS y FIN_DATOS (CSV).
*/

#include <Wire.h>
#include <Preferences.h>

struct PID { float I, eprev, df; };   // estado de un controlador (antes de las funciones)

// ======================= Pines =======================
// M1 llave  - DRV8833 canal A
const int M1_IN1 = 25, M1_IN2 = 26, M1_EA = 34, M1_EB = 35;   // PRUEBA VIBRACION: M1 desconectado
// M3 disco  - L298N canal A (ENA con jumper)
const int M3_IN1 = 18, M3_IN2 = 19, M3_EA = 4,  M3_EB = 16;   // PRUEBA VIBRACION: fila 3V3
// M2 avance - L298N canal B (ENB con jumper)
const int M2_IN3 = 32, M2_IN4 = 33, M2_EA = 36, M2_EB = 39;   // PRUEBA VIBRACION: M2 desconectado
// INA219 (linea de M1)
const int PIN_SDA = 21, PIN_SCL = 22;

// ======================= Configuracion =======================
const float CPR = 44.0;            // conteos por vuelta (11 PPR x 4)
const float TS = 0.01;             // periodo de control (s)
const int   PWM_FREQ = 20000, PWM_BITS = 8;
const float RELACION = -0.48;      // angulo del disco = RELACION * angulo de M3
const int   SIMETRIA_LLAVE = 2;    // la llave entra cada 180 grados (ranura rectangular pasante, Fusion)
const float R_MM = 24.0;           // mm de cremallera por rad de M2
const float CARRERA_MAX = 26.0;    // mm desde el cero a 8 mm de luz (choca con la base a ~28 mm)
const float TOL_IN = 4.0 * PI / 180, TOL_OUT = 8.0 * PI / 180, T_OK = 0.3;   // insercion (holgura ~ +-5 grados)
const float I_MAX_M1 = 0.8;        // A, sobrecorriente de M1
const uint8_t INA_ADDR = 0x40; const float R_SHUNT = 0.1;
const float NF = 100.0;            // filtro de la derivada (rad/s)
const float DPI = 2.0 * PI;

// ======================= Ganancias (se pueden cambiar con g) =======================
float g1[3]  = {6.0, 28.3, 0};            // M1 velocidad
float g1p[3] = {8.0, 0, 0};               // M1 fase (externo)
float g2[3]  = {838.4, 0, 25.87};         // M2 posicion
float g3[3]  = {9.321, 40, 0};            // M3 velocidad: PI tras lijar el disco (27 nov)
// Feedforward medido: w = a*D - b  ->  duty = (w + b)/a*255
const float FF1[2] = {366, 52}, FF3[2] = {167, 52};

// ======================= Motores y encoders =======================
struct Motor {
  int inA, inB, eA, eB;
  volatile int32_t cnt; volatile uint8_t st;
  int sgnEnc, sgnOut;
  int32_t c0, c1, c2;     // c[k-2], c[k-1], c[k]
  float w, th; int u;
};
Motor M[4] = {
  {0,0,0,0,0,0,1,1,0,0,0,0,0,0},
  {M1_IN1, M1_IN2, M1_EA, M1_EB, 0,0, 1,1, 0,0,0, 0,0,0},
  {M2_IN3, M2_IN4, M2_EA, M2_EB, 0,0, 1,1, 0,0,0, 0,0,0},
  {M3_IN1, M3_IN2, M3_EA, M3_EB, 0,0, 1,1, 0,0,0, 0,0,0}};
portMUX_TYPE muxEnc = portMUX_INITIALIZER_UNLOCKED;
const int8_t TABLA[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

// Decodificacion x4 (un ISR por motor, todo en IRAM)
#define ENC_PASO(m) do { \
    uint8_t s_ = (digitalRead(m.eA) << 1) | digitalRead(m.eB); \
    portENTER_CRITICAL_ISR(&muxEnc); \
    m.cnt += TABLA[(m.st << 2) | s_]; m.st = s_; \
    portEXIT_CRITICAL_ISR(&muxEnc); } while (0)
void IRAM_ATTR isr1() { ENC_PASO(M[1]); }
void IRAM_ATTR isr2() { ENC_PASO(M[2]); }
void IRAM_ATTR isr3() { ENC_PASO(M[3]); }

int32_t leer(int k) {
  portENTER_CRITICAL(&muxEnc); int32_t c = M[k].cnt; portEXIT_CRITICAL(&muxEnc);
  return M[k].sgnEnc * c;
}
void ponerCero(int k) {
  portENTER_CRITICAL(&muxEnc); M[k].cnt = 0; portEXIT_CRITICAL(&muxEnc);
  M[k].c0 = M[k].c1 = M[k].c2 = 0; M[k].w = 0; M[k].th = 0;
}
// Medicion cada TS: velocidad por diferencia de 2 periodos (20 ms), angulo en rad
void medir(int k) {
  Motor &m = M[k];
  m.c0 = m.c1; m.c1 = m.c2; m.c2 = leer(k);
  m.w = (m.c2 - m.c0) / (2 * TS) * DPI / CPR;
  m.th = m.c2 * DPI / CPR;
  if (k != 2) m.th += 0.5 * DPI / CPR;   // centro de la cuenta: quita ~6 grados de sesgo en la fase
}
// PWM en modo freno (slow decay), igual que en la identificacion:
// adelante: IN_A = 1, IN_B = PWM(255 - duty). duty 0 = frenado.
void aplicar(int k, int u) {
  Motor &m = M[k];
  u = constrain(u, -255, 255); m.u = u;
  int d = m.sgnOut * u;
  if (d >= 0) { ledcWrite(m.inA, 255); ledcWrite(m.inB, 255 - d); }
  else        { ledcWrite(m.inA, 255 + d); ledcWrite(m.inB, 255); }
}
void soltar(int k) { ledcWrite(M[k].inA, 0); ledcWrite(M[k].inB, 0); M[k].u = 0; }

// ======================= Controladores =======================
PID c1v, c3v, c2p; float Ip1 = 0;
void borrarPID(PID &c) { c.I = 0; c.eprev = 0; c.df = 0; }

// Velocidad con feedforward (igual que sim_lazo 'vel')
int pidVel(PID &c, const float *g, const float *ff, float wr, float w, bool ceroPara) {
  float e = wr - w;
  float d = (e - c.eprev) / TS; c.df += TS * NF * (d - c.df); c.eprev = e;
  float uff = 0;
  if (fabsf(wr) > 1) uff = (wr > 0 ? 1 : -1) * (fabsf(wr) + ff[1]) / ff[0] * 255.0;
  float In = c.I + g[1] * e * TS;
  float u = uff + g[0] * e + In + g[2] * c.df;
  if (fabsf(u) < 255) c.I = In;
  if (ceroPara && wr == 0) { u = 0; c.I = 0; }
  return (int)constrain(u, -255.0f, 255.0f);
}
// Posicion de M2 con zona muerta de +-1 cuenta
int pidPos(PID &c, const float *g, float xr, float x) {
  float e = xr - x;
  if (fabsf(e) <= DPI / CPR + 1e-6) e = 0;
  float d = (e - c.eprev) / TS; c.df += TS * NF * (d - c.df); c.eprev = e;
  float In = c.I + g[1] * e * TS;
  float u = g[0] * e + In + g[2] * c.df;
  if (fabsf(u) < 255) c.I = In;
  return (int)constrain(u, -255.0f, 255.0f);
}

// ======================= INA219 =======================
bool inaOK = false;
bool inaEscribir(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(INA_ADDR); Wire.write(reg); Wire.write(val >> 8); Wire.write(val & 0xFF);
  return Wire.endTransmission() == 0;
}
bool inaLeer(uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(INA_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)INA_ADDR, 2) != 2) return false;
  val = ((uint16_t)Wire.read() << 8) | Wire.read(); return true;
}
float corrienteM1() {      // A (NAN si no hay INA219)
  uint16_t rs; if (!inaOK || !inaLeer(0x01, rs)) return NAN;
  return (int16_t)rs * 10e-6 / R_SHUNT;
}

// ======================= Registro (10 ms) =======================
const int NMAX = 900;      // 9 s
struct Reg { int32_t c1, c2, c3; int16_t u1, u2, u3, w1r10, w3r10, x2r10, ef_mrad, i1_01mA; uint8_t est; };
Reg buf[NMAX]; int nreg = 0;

// ======================= Estado general =======================
Preferences pref;
bool monitor = false, m2Homed = false, falla = false;
String msgFalla = "";
float W3_EXP = -50.0, X_IN_MM = 20.0, T_LARGA = 60.0;
int decim = 1;   // en la prueba larga se guarda 1 de cada 'decim' muestras

void pararTodo() { for (int k = 1; k <= 3; k++) aplicar(k, 0); }
void fallar(const char *m) { pararTodo(); falla = true; msgFalla = m; }
bool pedirParada() {
  while (Serial.available()) { char c = Serial.read(); if (c == 'x' || c == 'X') return true; }
  return false;
}
void guardarSignos() {
  for (int k = 1; k <= 3; k++) {
    char a[4] = {'e', char('0' + k), 0}, b[4] = {'o', char('0' + k), 0};
    pref.putInt(a, M[k].sgnEnc); pref.putInt(b, M[k].sgnOut);
  }
}
// Signos comprobados en el montaje (10-nov): M1 salida -1 / encoder +1, M3 encoder -1.
// Se usan si la memoria se borro al cargar el programa.
const int SGN_ENC0[4] = {1, 1, 1, -1}, SGN_OUT0[4] = {1, -1, 1, 1};
void cargarSignos() {
  for (int k = 1; k <= 3; k++) {
    char a[4] = {'e', char('0' + k), 0}, b[4] = {'o', char('0' + k), 0};
    M[k].sgnEnc = pref.getInt(a, SGN_ENC0[k]); M[k].sgnOut = pref.getInt(b, SGN_OUT0[k]);
  }
}

// ======================= Pruebas =======================
// tipo: 1 M1 vel, 2 M2 pos, 3 M3 vel, 4 M1 cascada (disco virtual), 5 experimento completo, 6 solo sincronizacion
const char *NOMBRE_EST[4] = {"retraido", "insertando", "insertado", "retrayendo"};

void volcar(int tipo) {
  Serial.printf("INICIO_DATOS prueba=%d Ts=%dms\n", tipo, 10 * decim);
  Serial.println("k,c1,c2,c3,u1,u2,u3,w1_ref,w3_ref,x2_ref_mm,e_fase_rad,i1_A,estado");
  for (int k = 0; k < nreg; k++) {
    Reg &r = buf[k];
    Serial.printf("%d,%ld,%ld,%ld,%d,%d,%d,%.1f,%.1f,%.1f,%.3f,%.4f,%d\n", k, (long)r.c1, (long)r.c2, (long)r.c3,
                  r.u1, r.u2, r.u3, r.w1r10 / 10.0, r.w3r10 / 10.0, r.x2r10 / 10.0, r.ef_mrad / 1000.0,
                  r.i1_01mA / 10000.0, r.est);
  }
  Serial.println("FIN_DATOS");
}

void correrPrueba(int tipo) {
  if (tipo == 2 || tipo == 5) {
    if (!m2Homed) { Serial.println("Primero 'h' con el carro de M2 retraido."); return; }
  }
  float T = (tipo == 7) ? T_LARGA + 2.0 : (tipo == 4) ? 3.5 : (tipo >= 5 ? 8.0 : 3.3);
  int N = (int)(T / TS);
  decim = (N + NMAX - 1) / NMAX; if (decim < 1) decim = 1;
  float tFin = (tipo == 7) ? T - 1.0 : 7.0;
  if (tipo == 4 || tipo == 1) ponerCero(1);   // la llave empieza en cero
  for (int k = 1; k <= 3; k++) { M[k].c0 = M[k].c1 = M[k].c2 = leer(k); }
  borrarPID(c1v); borrarPID(c2p); borrarPID(c3v); Ip1 = 0;
  falla = false; msgFalla = ""; nreg = 0;
  // estado de la sincronizacion
  int estado = 0; float tDentro = 0, dref_f = 0, offset = 0, ef_f = NAN; bool sincIni = false;
  float th_v = 0;                     // disco virtual (prueba 4)
  int satM2 = 0, trabaM3 = 0, sobreI = 0;
  const float X_IN = min(X_IN_MM, CARRERA_MAX) / R_MM;
  uint32_t t0 = micros();
  for (int k = 0; k < N; k++) {
    while ((uint32_t)(micros() - t0) < (uint32_t)k * 10000UL) { }
    float t = k * TS;
    for (int m = 1; m <= 3; m++) medir(m);
    float i1 = corrienteM1();
    float w1r = 0, w3r = 0, x2r = 0, ef = NAN;
    int u1 = 0, u2 = 0, u3 = 0;

    if (tipo == 1) {
      w1r = (t >= 0.3 && t < 1.8) ? 150 : (t >= 1.8 ? 80 : 0);
      u1 = pidVel(c1v, g1, FF1, w1r, M[1].w, true);
    } else if (tipo == 3) {
      w3r = (t >= 0.3 && t < 1.8) ? 55 : (t >= 1.8 ? 35 : 0);
      u3 = pidVel(c3v, g3, FF3, w3r, M[3].w, true);
    } else if (tipo == 2) {
      x2r = ((t >= 0.3 && t < 1.8) ? 6.0 : (t >= 1.8 ? 2.0 : 0.0)) / R_MM;   // no llega al disco (8 mm de luz)
      u2 = pidPos(c2p, g2, x2r, M[2].th);
    } else if (tipo == 4) {
      const float wd = 48, salto = 60 * PI / 180;
      float ref = (t >= 0.3 ? wd * (t - 0.3) : 0) + (t >= 2.0 ? salto : 0);
      float dref = t >= 0.3 ? wd : 0;
      ef = ref - M[1].th;
      float Ipn = Ip1 + g1p[1] * ef * TS;
      w1r = dref + g1p[0] * ef + Ipn; Ip1 = Ipn;
      u1 = pidVel(c1v, g1, FF1, w1r, M[1].w, false);
    } else {   // 5: experimento completo
      bool sinM2 = (tipo >= 6);
      w3r = (t >= 0.2 && t < tFin) ? W3_EXP : 0;
      u3 = pidVel(c3v, g3, FF3, w3r, M[3].w, true);
      float th_d = RELACION * M[3].th, w_d = RELACION * M[3].w;
      dref_f += TS / 0.03 * (w_d - dref_f);
      if (!sinM2 && t >= 0.8 && t < tFin) {   // PRUEBA VIBRACION: sin M1 en s/l
        if (!sincIni) {   // elige la posicion de la llave mas cercana (simetria)
          float paso = DPI / SIMETRIA_LLAVE;
          offset = -roundf((th_d - M[1].th) / paso) * paso; sincIni = true;
        }
        ef = th_d + offset - M[1].th;
        float Ipn = Ip1 + g1p[1] * ef * TS;
        w1r = dref_f + g1p[0] * ef + Ipn; Ip1 = Ipn;
        u1 = pidVel(c1v, g1, FF1, w1r, M[1].w, false);
      }
      // error de fase filtrado (50 ms): promedia la cuantizacion del encoder de M1 (8,2 grados)
      if (isnan(ef)) ef_f = NAN; else if (isnan(ef_f)) ef_f = ef; else ef_f += TS / 0.05 * (ef - ef_f);
      bool ok = !isnan(ef_f) && fabsf(ef_f) < TOL_IN && !sinM2;
      switch (estado) {
        case 0: tDentro = ok ? tDentro + TS : 0;
                if (tDentro >= T_OK && t < 5.0) estado = 1; break;
        case 1: case 2:
                if (isnan(ef_f) || fabsf(ef_f) > TOL_OUT || t >= 5.0) estado = 3;
                else if (fabsf(M[2].th - X_IN) < DPI / CPR) estado = 2;
                break;
        case 3: if (fabsf(M[2].th) < DPI / CPR) { estado = 0; tDentro = 0; } break;
      }
      x2r = (estado == 1 || estado == 2) ? X_IN : 0;
      if (!sinM2) u2 = pidPos(c2p, g2, x2r, M[2].th);
    }

    // ---- protecciones ----
    float x2mm = M[2].th * R_MM;
    if ((tipo == 2 || tipo == 5) && (x2mm < -4 || x2mm > CARRERA_MAX + 1.5)) fallar("M2 fuera de carrera");
    if (abs(u2) >= 250 && fabsf(x2r - M[2].th) * R_MM > 5) { if (++satM2 > 40) fallar("M2 saturado sin avanzar (sentido o traba)"); } else satM2 = 0;
    if (abs(u3) >= 200 && fabsf(M[3].w) < 5) { if (++trabaM3 > 50) fallar("M3 trabado o encoder sin senal"); } else trabaM3 = 0;
    if (!isnan(i1) && fabsf(i1) > I_MAX_M1) { if (++sobreI > 20) fallar("sobrecorriente M1"); } else sobreI = 0;
    if (abs(u1) >= 250 && fabsf(M[1].w) < 5 && t > 0.5) { static int t1 = 0; if (++t1 > 50) { t1 = 0; fallar("M1 trabado o encoder sin senal"); } }
    if (pedirParada()) fallar("parada por el usuario (x)");
    if (falla) { break; }

    aplicar(1, u1); aplicar(2, u2); aplicar(3, u3);
    if (k % decim != 0 || k / decim >= NMAX) continue;
    Reg &r = buf[k / decim];
    r.c1 = M[1].c2; r.c2 = M[2].c2; r.c3 = M[3].c2; r.u1 = u1; r.u2 = u2; r.u3 = u3;
    r.w1r10 = (int16_t)lroundf(w1r * 10); r.w3r10 = (int16_t)lroundf(w3r * 10);
    r.x2r10 = (int16_t)lroundf(x2r * R_MM * 10); r.ef_mrad = isnan(ef) ? 0 : (int16_t)constrain(lroundf(ef * 1000), -32000L, 32000L);
    r.i1_01mA = isnan(i1) ? 0 : (int16_t)lroundf(i1 * 10000); r.est = estado;
    nreg = k / decim + 1;
  }
  // final: M2 vuelve a 0 si quedo adelante (prueba 5) y todo se detiene
  pararTodo();
  if (falla) Serial.printf("FALLA: %s (t = %.2f s)\n", msgFalla.c_str(), nreg * TS * decim);
  volcar(tipo);
}

// Pulso corto para revisar el sentido: el conteo debe SUBIR
void pruebaSentido(int k) {
  int32_t c0 = leer(k); uint32_t t0 = millis();
  int duty = (k == 1) ? 120 : 110;
  aplicar(k, duty);
  while (millis() - t0 < 300 && abs(leer(k) - c0) < 6) { }
  aplicar(k, 0); delay(150);
  int32_t dc = leer(k) - c0;
  Serial.printf("M%d: duty +%d -> cambio de conteo %ld. %s\n", k, duty, (long)dc,
                dc > 0 ? "OK (sube)." : (dc < 0 ? "BAJA: envie z" : "NO SE MOVIO: revise cables/driver/encoder"));
  if (dc < 0) Serial.printf("  -> envie z%d\n", k);
  if (k == 2) Serial.println("  M2: con duty + el carro debe AVANZAR hacia el disco. Si retrocede: y2 y luego z2.");
}

void ayuda() {
  Serial.println("Comandos: ? t<m> z<m> y<m> o<m>,<d> r a h v 1 2 3 4 e s l<seg> w<rad/s> p<mm> g<l>,kp,ki,kd x");
  Serial.printf("Signos enc/out: M1 %d/%d  M2 %d/%d  M3 %d/%d | M2 en cero: %s | INA219: %s\n",
    M[1].sgnEnc, M[1].sgnOut, M[2].sgnEnc, M[2].sgnOut, M[3].sgnEnc, M[3].sgnOut, m2Homed ? "si" : "NO", inaOK ? "ok" : "no");
  Serial.printf("M1 vel [%g %g %g]  M1 fase [%g %g %g]  M2 pos [%g %g %g]  M3 vel [%g %g %g]\n",
    g1[0], g1[1], g1[2], g1p[0], g1p[1], g1p[2], g2[0], g2[1], g2[2], g3[0], g3[1], g3[2]);
  Serial.printf("Experimento: M3 a %.0f rad/s (disco %.1f rad/s), insercion %.0f mm\n", W3_EXP, RELACION * W3_EXP, X_IN_MM);
}

bool esperandoAlineacion = false;
void comando(String s) {
  s.trim(); if (s.length() == 0) return;
  char c = s.charAt(0); String arg = s.substring(1); int m = arg.toInt();
  switch (c) {
    case '?': ayuda(); break;
    case 'x': pararTodo(); Serial.println("PARADA"); break;
    case 't': if (m >= 1 && m <= 3) pruebaSentido(m); break;
    case 'z': if (m >= 1 && m <= 3) { M[m].sgnEnc = -M[m].sgnEnc; guardarSignos(); Serial.printf("M%d encoder signo %d\n", m, M[m].sgnEnc); } break;
    case 'y': if (m >= 1 && m <= 3) { M[m].sgnOut = -M[m].sgnOut; guardarSignos(); Serial.printf("M%d salida signo %d\n", m, M[m].sgnOut); } break;
    case 'r': {
      Serial.println("M3 hacia atras y M1 adelante 0,5 s: llave y disco deben girar IGUAL.");
      aplicar(3, -150); aplicar(1, 110); delay(500); pararTodo(); break; }
    case 'a':
      if (!esperandoAlineacion) {
        soltar(1); soltar(3); esperandoAlineacion = true;
        Serial.println("M1 y M3 sueltos. Alinee la llave con la ranura a mano y envie 'a' otra vez.");
      } else {
        ponerCero(1); ponerCero(3); aplicar(1, 0); aplicar(3, 0); esperandoAlineacion = false;
        Serial.println("Alineado: M1 y M3 en cero (desfase 0).");
      }
      break;
    case 'h': ponerCero(2); m2Homed = true; Serial.println("M2 en 0 mm."); break;
    case 'v': monitor = !monitor; Serial.println(monitor ? "Monitor ON" : "Monitor OFF"); break;
    case '1': correrPrueba(1); break;
    case '2': correrPrueba(2); break;
    case '3': correrPrueba(3); break;
    case '4': correrPrueba(4); break;
    case 'e': correrPrueba(5); break;
    case 's': correrPrueba(6); break;
    case 'l': T_LARGA = constrain(arg.length() ? arg.toFloat() : 60.0f, 5.0f, 600.0f); Serial.printf("Sincronizacion larga: %.0f s\n", T_LARGA); correrPrueba(7); break;
    case 'o': {   // o<m>,<duty>: lazo abierto fijo (para medir con multimetro). x para parar
      int mm = 0, du = 0;
      if (sscanf(arg.c_str(), "%d,%d", &mm, &du) == 2 && mm >= 1 && mm <= 3) {
        aplicar(mm, du);
        Serial.printf("M%d en lazo abierto, duty %d (IN_A=%d IN_B=%d). Envie x para parar.\n", mm, M[mm].u,
                      M[mm].sgnOut * du >= 0 ? 255 : 255 + M[mm].sgnOut * du, M[mm].sgnOut * du >= 0 ? 255 - M[mm].sgnOut * du : 255);
      } else Serial.println("Uso: o<m>,<duty>  ej: o1,255");
      break; }
    case 'w': W3_EXP = arg.toFloat(); Serial.printf("M3 para 'e': %.0f rad/s\n", W3_EXP); break;
    case 'p': X_IN_MM = constrain(arg.toFloat(), 0.0f, CARRERA_MAX); Serial.printf("Insercion: %.0f mm\n", X_IN_MM); break;
    case 'g': {
      float v[4] = {0, 0, 0, 0}; int n = sscanf(arg.c_str(), "%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3]);
      float *g = (int)v[0] == 1 ? g1 : (int)v[0] == 4 ? g1p : (int)v[0] == 2 ? g2 : (int)v[0] == 3 ? g3 : nullptr;
      if (g && n == 4) { g[0] = v[1]; g[1] = v[2]; g[2] = v[3]; Serial.printf("Lazo %d: Kp %g Ki %g Kd %g\n", (int)v[0], v[1], v[2], v[3]); }
      else Serial.println("Uso: g<l>,kp,ki,kd  (l = 1, 2, 3 o 4)");
      break; }
    default: Serial.println("Comando no reconocido. Envie ?");
  }
}

void setup() {
  Serial.begin(115200); delay(300);
  pref.begin("sinc3m", false); cargarSignos();
  for (int k = 1; k <= 3; k++) {
    ledcAttach(M[k].inA, PWM_FREQ, PWM_BITS); ledcAttach(M[k].inB, PWM_FREQ, PWM_BITS);
    aplicar(k, 0);
    pinMode(M[k].eA, INPUT); pinMode(M[k].eB, INPUT);   // los encoders traen pull-up
    M[k].st = (digitalRead(M[k].eA) << 1) | digitalRead(M[k].eB);
  }
  attachInterrupt(M1_EA, isr1, CHANGE); attachInterrupt(M1_EB, isr1, CHANGE);
  attachInterrupt(M2_EA, isr2, CHANGE); attachInterrupt(M2_EB, isr2, CHANGE);
  attachInterrupt(M3_EA, isr3, CHANGE); attachInterrupt(M3_EB, isr3, CHANGE);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  inaOK = inaEscribir(0x00, 0x8000); delay(2); inaOK = inaOK && inaEscribir(0x00, 0x181F);
  Serial.println("\n=== sincronizacion_3motores lista ===");
  ayuda();
}

void loop() {
  if (Serial.available()) comando(Serial.readStringUntil('\n'));
  static uint32_t tm = 0;
  if (monitor && millis() - tm >= 250) {
    tm = millis();
    for (int k = 1; k <= 3; k++) { M[k].c0 = M[k].c1; M[k].c1 = M[k].c2; M[k].c2 = leer(k); }
    float i1 = corrienteM1();
    Serial.printf("M1 %ld c (%.2f rad) | M2 %ld c (%.1f mm) | M3 %ld c (disco %.2f rad) | I1 %.3f A\n",
      (long)M[1].c2, M[1].c2 * DPI / CPR, (long)M[2].c2, M[2].c2 * DPI / CPR * R_MM,
      (long)M[3].c2, RELACION * M[3].c2 * DPI / CPR, i1);
  }
}
