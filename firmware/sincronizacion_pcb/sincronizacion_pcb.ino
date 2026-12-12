#include "config.h"
#include "motores.h"
#include "encoder.h"
#include "paro.h"
#include "control.h"
#include "registro.h"
#include "ident.h"
#include "sincronizacion.h"
#include "nucleo.h"
#include "comandos.h"

void setup() {
  iniciarParo();
  Serial.begin(BAUDIOS);
  delay(200);
  cargarSignos();
  bool sintGuardada = cargarSintonia();
  bool okM = iniciarMotores();
  bool okE = iniciarEncoders();
  int cap = iniciarRegistro();
  hwOK = okM && okE;
  iniciarNucleo();
  Serial.println("\n=== sincronizacion_pcb v0.10 ===");
  if (!okM) Serial.println("FALLA: no se pudo configurar el PWM.");
  if (!okE) Serial.println("FALLA: no se pudieron configurar los encoders (PCNT).");
  Serial.printf("Registro: %d muestras (%.0f s a 10 ms)%s\n", cap, cap * TS, cap == 0 ? "  FALLA: sin memoria" : "");
  Serial.println(sintGuardada ? "Ganancias y feedforward: los guardados en la flash (D = por defecto)."
                              : "Ganancias y feedforward: valores por defecto del codigo.");
  Serial.println("DESARMADO: STBY apagado. Envie k para habilitar.");
  ayuda();
}

void loop() {
  atenderLoop();
  delay(1);
}
