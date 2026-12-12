#pragma once
#include "config.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"

struct Encoder {
  int pinA, pinB;
  pcnt_unit_handle_t unit;
  volatile int sgnEnc;
  int prevRaw;
  int32_t acum;
  int32_t c0, c1, c2;
  float w, th;
};

Encoder ENC[4] = {
  {0, 0, nullptr, 1, 0, 0, 0, 0, 0, 0, 0},
  {M1_EA, M1_EB, nullptr, 1, 0, 0, 0, 0, 0, 0, 0},
  {M2_EA, M2_EB, nullptr, 1, 0, 0, 0, 0, 0, 0, 0},
  {M3_EA, M3_EB, nullptr, 1, 0, 0, 0, 0, 0, 0, 0}};

bool iniciarEncoder(Encoder &e) {
  pcnt_unit_config_t ucfg = {};
  ucfg.low_limit = -PCNT_LIM; ucfg.high_limit = PCNT_LIM;
  if (pcnt_new_unit(&ucfg, &e.unit) != ESP_OK) return false;
  pcnt_glitch_filter_config_t f = {};
  f.max_glitch_ns = PCNT_FILTRO_NS;
  pcnt_unit_set_glitch_filter(e.unit, &f);

  pcnt_chan_config_t ca = {}; ca.edge_gpio_num = e.pinA; ca.level_gpio_num = e.pinB;
  pcnt_chan_config_t cb = {}; cb.edge_gpio_num = e.pinB; cb.level_gpio_num = e.pinA;
  pcnt_channel_handle_t ha = nullptr, hb = nullptr;
  if (pcnt_new_channel(e.unit, &ca, &ha) != ESP_OK) return false;
  if (pcnt_new_channel(e.unit, &cb, &hb) != ESP_OK) return false;
  for (int p : {e.pinA, e.pinB})
    if (p < 34) gpio_pullup_en((gpio_num_t)p);
  pcnt_channel_set_edge_action(ha, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(ha, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(hb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(hb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  if (pcnt_unit_enable(e.unit) != ESP_OK) return false;
  pcnt_unit_clear_count(e.unit);
  return pcnt_unit_start(e.unit) == ESP_OK;
}

bool iniciarEncoders() {
  bool ok = true;
  for (int k = 1; k <= 3; k++) ok &= iniciarEncoder(ENC[k]);
  return ok;
}

void leerEncoder(Encoder &e) {
  int raw = 0;
  pcnt_unit_get_count(e.unit, &raw);
  int d = raw - e.prevRaw;
  if (d > PCNT_LIM / 2) d -= PCNT_LIM; else if (d < -PCNT_LIM / 2) d += PCNT_LIM;
  e.prevRaw = raw; e.acum += d;
}

int32_t cuenta(int k) { return ENC[k].sgnEnc * ENC[k].acum; }

void medir(int k) {
  Encoder &e = ENC[k];
  leerEncoder(e);
  e.c0 = e.c1; e.c1 = e.c2; e.c2 = cuenta(k);
  e.w = (e.c2 - e.c0) / (2 * TS) * DPI / CPR[k];
  e.th = e.c2 * DPI / CPR[k];
  if (k != 2) e.th += 0.5f * DPI / CPR[k];
}

void ponerCero(int k) {
  Encoder &e = ENC[k];
  e.acum = 0; e.c0 = e.c1 = e.c2 = 0; e.w = 0; e.th = 0;
}

void invertirEncoder(int k) {
  Encoder &e = ENC[k];
  e.sgnEnc = -e.sgnEnc; e.c0 = -e.c0; e.c1 = -e.c1; e.c2 = -e.c2;
}
