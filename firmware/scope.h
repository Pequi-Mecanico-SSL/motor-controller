// Capture buffer: up to 4 probe channels sampled in the control interrupt
// (every n-th cycle) into RAM, read out over CAN afterwards.
#pragma once
#include <Arduino.h>

static const uint16_t SCOPE_WORDS = 8192;
static const uint8_t N_PROBES = 32;

volatile int16_t probe[N_PROBES];
alignas(4) static int16_t scope_buf[SCOPE_WORDS];  // also the calibration's scratch memory
volatile uint16_t scope_n = 0;
volatile uint8_t scope_state = 0;  // 0 idle, 1 capturing, 2 done, 3 waiting for scopeTrigger()
static uint16_t scope_total = 0, scope_decim = 0, scope_div = 0;
static uint8_t scope_nch = 0, scope_ch[4];

static inline void scopeArm(uint8_t nch, uint16_t decim, const uint8_t* ch, bool wait) {
  scope_state = 0;
  if (nch < 1 || nch > 4) return;
  for (uint8_t i = 0; i < nch; i++) scope_ch[i] = ch[i] < N_PROBES ? ch[i] : 0;
  scope_nch = nch;
  scope_decim = decim;
  scope_div = 0;
  scope_total = (SCOPE_WORDS / nch) * nch;
  scope_n = 0;
  scope_state = wait ? 3 : 1;
}

static inline void scopeTrigger() {
  if (scope_state == 3) scope_state = 1;
}

// control interrupt
static inline __attribute__((always_inline)) void scopeSample() {
  if (scope_state != 1) return;
  if (scope_div) { scope_div--; return; }
  scope_div = scope_decim;
  uint16_t n = scope_n;
  for (uint8_t i = 0; i < scope_nch; i++) scope_buf[n++] = probe[scope_ch[i]];
  scope_n = n;
  if (n >= scope_total) scope_state = 2;
}
