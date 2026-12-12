#pragma once
#include "config.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"

enum Sistema : uint8_t { SIS_DESARMADO, SIS_LISTO, SIS_PARO };
const char *NOMBRE_SIS[3] = {"DESARMADO", "LISTO", "PARO"};

volatile Sistema sis = SIS_DESARMADO;
volatile bool paroISR = false;
volatile bool fallaWatchdog = false;
bool rearmando = false;
int ciclosRearme = 0;

void IRAM_ATTR isrParo() {
  REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_STBY);
  paroISR = true;
}
inline void stbyBajo() { REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_STBY); }
inline void stbyAlto() { REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_STBY); }
inline bool estopSuelto() { return digitalRead(PIN_ESTOP_SNS) == HIGH; }

void iniciarParo() {
  pinMode(PIN_STBY, OUTPUT); stbyBajo();
  pinMode(PIN_ESTOP_SNS, INPUT_PULLDOWN);
  attachInterrupt(PIN_ESTOP_SNS, isrParo, FALLING);
}
