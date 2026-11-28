// CAN-controlled FOC wheel motor node. B-G431B-ESC1 + Nanotec DF45L024048-A
// (8 pole pairs) with an AS5047 absolute encoder read over SPI on J3; no hall
// sensors, no serial port. Control plane: classic CAN @ 500k (PROTOCOL.md).
//
//   hw.h      gate timer, ADCs, op-amps (register level)
//   as5047.h  encoder frames
//   foc.h     control interrupt, 25 kHz: observer, velocity PI, current PI, PWM
//   calib.h   encoder calibration sweep and its flash page
//   scope.h   capture buffer for tuning
//
// Board identity (motor id, onboard 120R) comes from the config page written
// by the bootloader (tools/canflash.py set-id), the encoder calibration from the
// page below it (OP_CALIBRATE): one binary fits all boards.
// Runs behind the CAN bootloader (../bootloader); needs -DHAL_OPAMP_MODULE_ENABLED
// (build_opt.h).

#include "hw.h"
#include "fdcan_simple.h"
#include "foc.h"
#include "calib.h"

#define FW_VERSION 12

// ---- protocol (PROTOCOL.md is the reference) ----
static const uint16_t ID_ESTOP      = 0x000;
static const uint16_t ID_SETPOINT   = 0x080;  // 4x int16, 0.01 rad/s
static const uint16_t ID_FEEDFWD    = 0x081;  // 4x int16, mA added to the velocity loop output
static const uint16_t ID_CMD_BASE   = 0x100;  // + motor id
static const uint16_t ID_TLM_BASE   = 0x200;
static const uint16_t ID_DIAG_BASE  = 0x280;
static const uint16_t ID_HELLO_BASE = 0x300;
static const uint16_t ID_PARAM_BASE = 0x380;
static const uint16_t ID_CAL_BASE   = 0x400;
static const uint16_t ID_STAT_BASE  = 0x480;
static const uint16_t ID_SCOPE_BASE = 0x600;
static const uint16_t ID_NODE_BASE  = 0x780;
static const uint16_t ID_BCAST      = 0x7C0;

enum CmdOp : uint8_t {
  OP_STOP = 0x00,       // velocity target 0, stays enabled
  OP_VEL = 0x01,        // f32 rad/s, velocity mode
  OP_ENABLE = 0x02,     // also clears a fault / watchdog trip
  OP_DISABLE = 0x03,
  OP_CURLIM = 0x04,     // f32 A
  OP_TELEM = 0x05,      // u16 ms, 0 = off
  OP_TERM = 0x06,       // u8 0/1, onboard 120R
  OP_PING = 0x07,
  OP_WATCHDOG = 0x08,   // u16 ms without a command or setpoint -> disable; 0 = off
  OP_PARAM = 0x09,      // u8 index [+ f32 = set]; replies the value
  OP_DIAG = 0x0A,       // u16 ms, 0 = off
  OP_BOOT = 0x0B,       // "BOOT"
  OP_CALIBRATE = 0x0C,  // "CAL" = run the encoder calibration, "CLR" = erase it
  OP_TORQUE = 0x0D,     // f32 A, torque mode
  OP_OPENLOOP = 0x0E,   // i16 mV, i16 electrical rad/s: voltage vector, no feedback
  OP_SCOPE = 0x10,      // u8 channels (| 0x80: start on the next target change), u16 skip, u8 probe x channels
  OP_SCOPE_READ = 0x11, // u16 first word, u16 count
};

// shared with the bootloader: magic word at the start of SRAM1, info block at the end
// of the bootloader region
#define BOOT_MAGIC_ADDR (*(volatile uint32_t*)0x20000000)
#define BOOT_MAGIC_STAY 0xB007CA11u
static const uint32_t* const BL_INFO = (const uint32_t*)0x08001FF0;

static uint8_t bootloaderVersion() {
  return BL_INFO[0] == 0x444C4243u ? (uint8_t)BL_INFO[1] : 0;
}

// config page (format in ../bootloader/canboot.c): magic, 1 | id << 8 | flags << 16, reserved, crc32
static const uint32_t* const CFG = (const uint32_t*)0x0801F800;
static const uint8_t ID_UNASSIGNED = 63;
enum NodeOp : uint8_t { NODE_DISCOVER = 0x06, NODE_SETCFG = 0x07 };

uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  while (n--) {
    c ^= *p++;
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & -(c & 1));
  }
  return ~c;
}

uint8_t motor_id = ID_UNASSIGNED;
bool can_term = false;
bool cfg_valid = false;
uint32_t uid_hash = 0;
uint8_t disc_part = 3;                // next DISCOVER frame to send, 3 = idle
uint32_t disc_due = 0;

bool cs_ok = false;                   // amplifier offsets plausible
uint32_t telem_period_ms = 100;
uint32_t diag_period_ms = 0;
uint32_t watchdog_ms = 0;
uint32_t last_rx_ms = 0;
bool watchdog_tripped = false;
uint16_t rd_next = 0, rd_end = 0;     // capture readout
uint32_t rd_last = 0;

static void loadConfig() {
  uint32_t w[4] = {CFG[0], CFG[1], CFG[2], CFG[3]};
  uint8_t id = (w[1] >> 8) & 0xFF;
  cfg_valid = w[0] == 0x47464345u && (w[1] & 0xFF) == 1 && id < ID_UNASSIGNED &&
              crc32((const uint8_t*)w, 12) == w[3];
  if (cfg_valid) {
    motor_id = id;
    can_term = (w[1] >> 16) & 1;
  }
}

static bool calRunning() { return cal.stage != CAL_OFF && cal.stage != CAL_DONE; }

static void motorDisable() {
  if (calRunning()) calStop(CAL_ERR_ABORTED);
  pwmOutputs(false);
  ctl.mode = MODE_IDLE;
  ctl.w_target = 0;
  ctl.iq_target = 0;
  ctl.iq_ff = 0;
}

static void motorEnable() {
  if (calRunning()) return;
  watchdog_tripped = false;
  ctl.fault = FAULT_NONE;
  if (ctl.mode == MODE_OPENLOOP) motorDisable();
  if (ctl.mode != MODE_IDLE) return;
  if (!cs_ok) { ctl.fault = FAULT_CURRENT_SENSE; return; }
  if (!ctl.enc_present) { ctl.fault = FAULT_ENCODER; return; }
  if (!calibrated) { ctl.fault = FAULT_NOT_CALIBRATED; return; }
  ctl.w_target = 0;
  ctl.iq_target = 0;
  ctl.iq_ff = 0;
  ctl.mode = MODE_VELOCITY;
  pwmOutputs(true);
}

static void setVelocity(float w) {
  if (calRunning()) return;
  if (ctl.mode == MODE_TORQUE) { ctl.iq_ff = 0; ctl.mode = MODE_VELOCITY; }
  if (w != ctl.w_target) scopeTrigger();
  ctl.w_target = w;
}

static int16_t clamp16(float v) {
  if (v > 32767.0f) return 32767;
  if (v < -32768.0f) return -32768;
  return (int16_t)v;
}

static uint8_t initFlags() {
  return (cs_ok ? 1 : 0) | (calibrated ? 2 : 0) | (ctl.enc_present ? 4 : 0);
}

void sendHello() {
  uint8_t b[8];
  uint32_t uid0 = HAL_GetUIDw0();
  memcpy(&b[0], &uid0, 4);
  b[4] = FW_VERSION;
  b[5] = initFlags();
  b[6] = motor_id;
  b[7] = bootloaderVersion();
  canSend(ID_HELLO_BASE + motor_id, b, 8);
}

void sendTelemetry() {
  uint8_t b[8];
  int16_t vel = clamp16(ctl.w_f * 100.0f);
  // wheel angle, 1/4096 turn, wraps every 16 turns
  noInterrupts();
  uint16_t pos = (uint16_t)((ctl.turns << 12) | (ctl.th_hat >> 20));
  interrupts();
  int16_t iq = clamp16(ctl.iq_f * 1000.0f);
  memcpy(&b[0], &vel, 2);
  memcpy(&b[2], &pos, 2);
  memcpy(&b[4], &iq, 2);
  b[6] = (ctl.mode != MODE_IDLE ? 1 : 0) | (initFlags() == 7 ? 2 : 0) | (watchdog_tripped ? 4 : 0) |
         (ctl.fault ? 8 : 0) | (ctl.mode == MODE_TORQUE ? 0x10 : 0) | (calRunning() ? 0x20 : 0) |
         (ctl.iq_lim < params[P_IQ_LIMIT] ? 0x40 : 0);
  b[7] = ctl.fault;
  canSend(ID_TLM_BASE + motor_id, b, 8);
}

void sendDiag() {
  uint8_t b[8];
  int16_t iqsp = clamp16(ctl.iq_ref * 1000.0f);
  int16_t id = clamp16(ctl.id_f * 1000.0f);
  int16_t uq = clamp16(ctl.uq_f * 100.0f);
  memcpy(&b[0], &iqsp, 2);
  memcpy(&b[2], &id, 2);
  memcpy(&b[4], &uq, 2);
  b[6] = (uint8_t)constrain(ctl.vbus * 5.0f, 0.0f, 255.0f);
  b[7] = ctl.ntc_raw >> 4;
  canSend(ID_DIAG_BASE + motor_id, b, 8);

  uint16_t np = ctl.n_parity, nj = ctl.n_jump;
  uint32_t isr = ctl.isr_max * 2u / 85u;  // 0.25 us
  ctl.isr_max = 0;
  int16_t ud = clamp16(ctl.ud_f * 100.0f);
  memcpy(&b[0], &np, 2);
  memcpy(&b[2], &nj, 2);
  b[4] = isr > 255 ? 255 : isr;
  // error of the electrical zero in 2 deg, from the back-EMF; -128 until the wheel has run
  b[5] = ctl.zerr_n < ZERR_MIN_N ? 0x80 : (uint8_t)(int8_t)lroundf(atan2f(ctl.zerr_d, ctl.zerr_q) * (90.0f / 3.14159265f));
  memcpy(&b[6], &ud, 2);
  canSend(ID_STAT_BASE + motor_id, b, 8);
}

// stage changes: stage, pass; the end: 0x40, cogging figures, then
// 0x80 | error, direction, zero, lag, harmonics, residual
void sendCalReport() {
  uint8_t b[8] = {};
  if (cal.stage != CAL_DONE) {
    b[0] = cal.stage;
    b[1] = cal.pass;
  } else {
    b[0] = 0x40;
    b[1] = (uint8_t)constrain(cal.cog_rms * 1000.0f, 0.0f, 255.0f);         // mA
    b[2] = (uint8_t)constrain(cal.friction * 1000.0f, 0.0f, 255.0f);        // mA
    b[3] = cal.cog_orders;
    b[4] = (uint8_t)constrain(cal.volt0 * 50.0f, 0.0f, 255.0f);              // 20 mV
    canSend(ID_CAL_BASE + motor_id, b, 8);
    memset(b, 0, 8);
    b[0] = 0x80 | cal.error;
    b[1] = enc_sign < 0 ? 1 : 0;
    uint16_t zero = enc_zero >> 16;
    memcpy(&b[2], &zero, 2);
    b[4] = (int8_t)constrain(cal.lag * 57.29578f, -127.0f, 127.0f);          // deg el
    b[5] = (uint8_t)constrain(cal.h1 * 57.29578f * 50.0f, 0.0f, 255.0f);     // 0.02 deg mech
    b[6] = (uint8_t)constrain(cal.h2 * 57.29578f * 50.0f, 0.0f, 255.0f);
    b[7] = (uint8_t)constrain(cal.residual * 57.29578f * 200.0f, 0.0f, 255.0f);  // 0.005 deg mech
  }
  canSend(ID_CAL_BASE + motor_id, b, 8);
}

void sendScopeStatus() {
  uint8_t b[8] = {0xFF, 0xFF, scope_state, scope_nch};
  uint16_t n = scope_n, t = scope_total;
  memcpy(&b[4], &n, 2);
  memcpy(&b[6], &t, 2);
  canSend(ID_SCOPE_BASE + motor_id, b, 8);
}

static void rebootToBootloader() {
  motorDisable();
  BOOT_MAGIC_ADDR = BOOT_MAGIC_STAY;
  NVIC_SystemReset();
}

void handleCommand(const CanFrame& f) {
  float v;
  switch (f.buf[0]) {
    case OP_STOP: setVelocity(0.0f); break;
    case OP_VEL:
      if (f.len >= 5) { memcpy(&v, &f.buf[1], 4); setVelocity(v); }
      break;
    case OP_TORQUE:
      if (f.len >= 5 && !calRunning() && (ctl.mode == MODE_VELOCITY || ctl.mode == MODE_TORQUE)) {
        memcpy(&v, &f.buf[1], 4);
        if (v != ctl.iq_target) scopeTrigger();
        ctl.iq_target = v;
        ctl.mode = MODE_TORQUE;
      }
      break;
    case OP_ENABLE: motorEnable(); break;
    case OP_DISABLE: motorDisable(); break;
    case OP_CURLIM:
      if (f.len >= 5) { memcpy(&v, &f.buf[1], 4); params[P_IQ_LIMIT] = constrain(v, 0.0f, 10.0f); }
      break;
    case OP_TELEM:
      if (f.len >= 3) { uint16_t p; memcpy(&p, &f.buf[1], 2); telem_period_ms = p; }
      break;
    case OP_TERM:
      if (f.len >= 2) digitalWrite(A_CAN_TERM, f.buf[1] ? HIGH : LOW);
      break;
    case OP_PING: sendHello(); break;
    case OP_WATCHDOG:
      if (f.len >= 3) { uint16_t w; memcpy(&w, &f.buf[1], 2); watchdog_ms = w; }
      break;
    case OP_PARAM: {
      if (f.len < 2 || f.buf[1] >= N_PARAMS) break;
      if (f.len >= 6) {
        memcpy(&v, &f.buf[2], 4);
        if (v == v) {  // not NaN
          if (f.buf[1] == P_IQ_LIMIT) v = constrain(v, 0.0f, 10.0f);
          if (f.buf[1] == P_ANGLE_TRIP) v = constrain(v, 0.0f, 10.0f);
          if (f.buf[1] == P_I_CONT) v = constrain(v, 0.0f, 10.0f);
          if (f.buf[1] == P_HEAT_TAU) v = constrain(v, 0.0f, 600.0f);
          if (f.buf[1] == P_VBUS_MIN) v = constrain(v, 0.0f, 30.0f);
          params[f.buf[1]] = v;
          controlGains();
          scopeTrigger();
        }
      }
      uint8_t b[5];
      b[0] = f.buf[1];
      memcpy(&b[1], &params[f.buf[1]], 4);
      canSend(ID_PARAM_BASE + motor_id, b, 5);
      break;
    }
    case OP_DIAG:
      if (f.len >= 3) { uint16_t p; memcpy(&p, &f.buf[1], 2); diag_period_ms = p; }
      break;
    case OP_CALIBRATE:
      if (f.len >= 4 && memcmp(&f.buf[1], "CAL", 3) == 0) {
        if (!calRunning()) { calStart(); sendCalReport(); }
      } else if (f.len >= 4 && memcmp(&f.buf[1], "CLR", 3) == 0 && ctl.mode == MODE_IDLE) {
        calErase();
        calLoad();
        ctl.synced = false;
      }
      break;
    case OP_OPENLOOP:
      if (f.len >= 5 && !calRunning() && (ctl.mode == MODE_IDLE || ctl.mode == MODE_OPENLOOP) && cs_ok) {
        int16_t mv, w;
        memcpy(&mv, &f.buf[1], 2);
        memcpy(&w, &f.buf[3], 2);
        ctl.ol_volt = constrain(mv * 0.001f, 0.0f, 3.0f);
        ctl.ol_step = (int32_t)(w * CTRL_DT * RAD_TO_ANGLE);
        ctl.fault = FAULT_NONE;
        ctl.mode = MODE_OPENLOOP;
        pwmOutputs(true);
      }
      break;
    case OP_SCOPE:
      if (f.len >= 5 && !calRunning()) {
        uint16_t d;
        memcpy(&d, &f.buf[2], 2);
        scopeArm(f.buf[1] & 0x7F, d, &f.buf[4], f.buf[1] & 0x80);
      }
      break;
    case OP_SCOPE_READ:
      if (f.len >= 5) {
        uint16_t s, n;
        memcpy(&s, &f.buf[1], 2);
        memcpy(&n, &f.buf[3], 2);
        sendScopeStatus();
        rd_next = s;
        rd_end = min((uint32_t)s + n, (uint32_t)scope_n);
      }
      break;
    case OP_BOOT:
      if (f.len >= 5 && memcmp(&f.buf[1], "BOOT", 4) == 0 && bootloaderVersion())
        rebootToBootloader();
      break;
  }
}

// DISCOVER: identity in 3 frames after a UID-derived slot (boards sharing an
// id don't collide); SETCFG for this board: the bootloader does the write
void handleBroadcast(const CanFrame& f) {
  if (f.buf[0] == NODE_DISCOVER && f.len >= 2) {
    uint8_t k[13];
    memcpy(k, (const void*)UID_BASE, 12);
    k[12] = f.buf[1];
    disc_due = millis() + (crc32(k, 13) & 63u) * 4;
    disc_part = 0;
  } else if (f.buf[0] == NODE_SETCFG && f.len >= 7 && f.buf[5] <= ID_UNASSIGNED &&
             bootloaderVersion() >= 2) {
    uint32_t h;
    memcpy(&h, &f.buf[1], 4);
    if (h == uid_hash) rebootToBootloader();
  }
}

void serviceDiscover() {
  if (disc_part >= 3 || (int32_t)(millis() - disc_due) < 0) return;
  uint8_t b[8] = {NODE_DISCOVER, disc_part};
  if (disc_part < 2) {
    memcpy(&b[2], (const uint8_t*)UID_BASE + 6 * disc_part, 6);
  } else {
    b[2] = motor_id;
    b[3] = 0x80 | 1 | (cfg_valid ? 4 : 0) | (can_term ? 8 : 0) |  // bit7: app running
           (calibrated ? 0x10 : 0);
    b[4] = bootloaderVersion();
    b[5] = FW_VERSION;
  }
  if (canSend(ID_NODE_BASE + motor_id, b, 8)) disc_part++;
}

void handleCan() {
  CanFrame f;
  while (canRead(f)) {
    if (f.id == ID_BCAST) {
      if (f.len >= 1) handleBroadcast(f);
      continue;
    }
    if (f.id == ID_ESTOP) {
      motorDisable();
    } else if (f.id == ID_SETPOINT && f.len >= 2u * (motor_id + 1)) {
      int16_t v;
      memcpy(&v, &f.buf[2 * motor_id], 2);
      setVelocity(v * 0.01f);
    } else if (f.id == ID_FEEDFWD && f.len >= 2u * (motor_id + 1)) {
      int16_t v;
      memcpy(&v, &f.buf[2 * motor_id], 2);
      if (ctl.mode == MODE_VELOCITY && !calRunning()) ctl.iq_ff = v * 0.001f;
    } else if (f.id == ID_CMD_BASE + motor_id) {
      if (f.len >= 1) handleCommand(f);
    }
    last_rx_ms = millis();
  }
}

#ifdef BOOT_TRACE
// Start-up trace build (-DBOOT_TRACE=<pause ms>, `make firmware-trace`). On ID_SCOPE_BASE + id:
// `01 stage cause boots` = the stage the previous run had reached and what reset it
// (RCC CSR >> 24), then `02 stage ms` as each stage begins, <pause> after the one before.
// boottrace.py prints them.
__attribute__((section(".noinit"))) volatile uint32_t bt_magic, bt_stage, bt_boots;
static const uint32_t BT_MAGIC = 0x42545243u;
static bool bt_can = false;

static void bootSend(uint8_t op, uint8_t a, uint8_t b1, uint8_t b2) {
  uint8_t b[8] = {op, a, b1, b2, 0, 0, 0, 0};
  canSend(ID_SCOPE_BASE + motor_id, b, 8);
  uint32_t t0 = micros();
  while (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) < 3 && micros() - t0 < 3000) {}
}

static void bootStage(uint8_t s) {
  uint32_t t0 = millis();
  while (millis() - t0 < BOOT_TRACE) watchdogFeed();
  bt_stage = s;
  if (bt_can) bootSend(0x02, s, (uint8_t)millis(), (uint8_t)(millis() >> 8));
}

// J3 pins before the encoder SPI takes them: `03 up down` = levels read with pull-up and with
// pull-down (bit 0 PA15, 1 PB3, 2 PB4), then one stage per pin and output level.
static void bootPins() {
  static GPIO_TypeDef* const port[3] = {GPIOA, GPIOB, GPIOB};
  static const uint16_t pin[3] = {GPIO_PIN_15, GPIO_PIN_3, GPIO_PIN_4};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef g = {};
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  uint8_t level[2] = {0, 0};
  for (int k = 0; k < 2; k++) {
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = k ? GPIO_PULLDOWN : GPIO_PULLUP;
    for (int i = 0; i < 3; i++) { g.Pin = pin[i]; HAL_GPIO_Init(port[i], &g); }
    delay(2);
    for (int i = 0; i < 3; i++) level[k] |= (HAL_GPIO_ReadPin(port[i], pin[i]) == GPIO_PIN_SET) << i;
  }
  bootSend(0x03, level[0], level[1], 0);
  for (int i = 0; i < 3; i++) {
    g.Pin = pin[i];
    for (int high = 0; high < 2; high++) {
      bootStage(0x50 + 2 * i + high);
      HAL_GPIO_WritePin(port[i], pin[i], high ? GPIO_PIN_SET : GPIO_PIN_RESET);
      g.Mode = GPIO_MODE_OUTPUT_PP;
      g.Pull = GPIO_NOPULL;
      HAL_GPIO_Init(port[i], &g);
    }
    bootStage(0x5F);
    g.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(port[i], &g);
  }
}
#define BOOT_STAGE(s) bootStage(s)
#else
#define BOOT_STAGE(s)
#endif

void setup() {
#ifdef BOOT_TRACE
  uint8_t bt_prev = bt_magic == BT_MAGIC ? (uint8_t)bt_stage : 0xFE;
  if (bt_magic != BT_MAGIC) bt_boots = 0;
  bt_magic = BT_MAGIC;
  bt_boots = bt_boots + 1;
  uint8_t bt_cause = RCC->CSR >> 24;
  RCC->CSR |= RCC_CSR_RMVF;
  bt_stage = 1;
#endif
  flashSpeed();
  uid_hash = crc32((const uint8_t*)UID_BASE, 12);
  BOOT_STAGE(2);
  loadConfig();
  calLoad();

  BOOT_STAGE(3);
  // CAN transceiver on (SHDN is active-high), termination per board role
  pinMode(A_CAN_SHDN, OUTPUT);
  digitalWrite(A_CAN_SHDN, LOW);
  pinMode(A_CAN_TERM, OUTPUT);
  digitalWrite(A_CAN_TERM, can_term ? HIGH : LOW);
  const uint16_t rx_ids[] = {ID_ESTOP, ID_SETPOINT, ID_FEEDFWD,
                             (uint16_t)(ID_CMD_BASE + motor_id), ID_BCAST};
  canInit(20, rx_ids, 5);  // prescaler 20 = 500 kbit
#ifdef BOOT_TRACE
  bt_can = true;
  bootSend(0x01, bt_prev, bt_cause, (uint8_t)bt_boots);
#endif

  BOOT_STAGE(4);
  ctl.off_u = ctl.off_v = ctl.off_w = 2530.0f;
  ctl.vbus = 20.0f;
  controlGains();
  cycleCounterInit();
  cordicInit();
#ifdef BOOT_TRACE
  bootPins();
#endif
  BOOT_STAGE(5);
  encSpiInit(4);
  BOOT_STAGE(6);
  bemfDivider(true);
  BOOT_STAGE(7);
  opampInit();
  BOOT_STAGE(8);
  pwmInit();
  BOOT_STAGE(9);
  adcInit();
  BOOT_STAGE(10);
  watchdogInit();

  BOOT_STAGE(11);
  // amplifier offsets settle with the gates off
  uint32_t t0 = millis();
  while (millis() - t0 < 300) watchdogFeed();
  cs_ok = ctl.off_u > 2300 && ctl.off_u < 2800 && ctl.off_v > 2300 && ctl.off_v < 2800 &&
          ctl.off_w > 2300 && ctl.off_w < 2800;

  last_rx_ms = millis();
  sendHello();
  BOOT_STAGE(12);
}

void loop() {
  watchdogFeed();
  handleCan();
  serviceDiscover();
  if (calService()) sendCalReport();

  if (watchdog_ms && ctl.mode != MODE_IDLE && !calRunning() && millis() - last_rx_ms > watchdog_ms) {
    motorDisable();
    watchdog_tripped = true;
  }

  static uint32_t last_tlm = 0;
  if (telem_period_ms && millis() - last_tlm >= telem_period_ms) {
    last_tlm = millis();
    sendTelemetry();
  }

  static uint32_t last_diag = 0;
  if (diag_period_ms && millis() - last_diag >= diag_period_ms) {
    last_diag = millis();
    sendDiag();
  }

  // capture readout, one frame per 700 us (the host is an MCP2515)
  if (rd_next < rd_end && micros() - rd_last >= 700) {
    uint8_t b[8] = {};
    memcpy(&b[0], &rd_next, 2);
    uint16_t n = min((uint16_t)3, (uint16_t)(rd_end - rd_next));
    memcpy(&b[2], &scope_buf[rd_next], 2 * n);
    if (canSend(ID_SCOPE_BASE + motor_id, b, 8)) {
      rd_next += n;
      rd_last = micros();
    }
  }
  __WFI();  // until the next interrupt (the control interrupt, at the latest): a cooler board
}
