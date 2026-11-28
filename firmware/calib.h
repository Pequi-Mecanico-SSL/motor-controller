// Calibration of one motor + encoder assembly, two parts, both run with the
// wheel turning freely:
//
// 1. Encoder: count direction, electrical zero and linearization, found by
//    turning the rotor open loop (voltage vector at a commanded angle) at
//    constant speed in both directions and comparing the encoder with the
//    commanded angle at every position. The rotor follows the field with a
//    lag that flips sign with the direction, so the mean of the two runs is
//    the true alignment; harmonics 1-7 per revolution of the difference are
//    the encoder's own error (off-centre magnet). The sweep's voltage is
//    found at standstill, as the one that gives CAL_CURRENT: what a voltage
//    is worth in current near the dead time differs from board to board.
// 2. Cogging: the current the velocity loop needs to turn slowly, by rotor
//    position, averaged over both directions (friction cancels). Its
//    significant harmonics become a feedforward map.
//
// The result lives in its own flash page, below the bootloader's config
// page and above the application.
#pragma once
#include "foc.h"

static const uint32_t CAL_ADDR = 0x0801F000;
static const uint32_t CAL_MAGIC = 0x324C4143;  // "CAL2"

struct CalRecord {
  uint32_t magic;
  int32_t sign;
  uint32_t zero;
  float lag;                // field-to-rotor lag during the sweep [rad el]
  int16_t lut[LUT_N];
  int16_t cog[COG_N];
  uint32_t reserved;
  uint32_t crc;             // of everything before it
};

uint32_t crc32(const uint8_t* p, size_t n);

static bool calLoad() {
  const CalRecord* r = (const CalRecord*)CAL_ADDR;
  calibrated = r->magic == CAL_MAGIC && (r->sign == 1 || r->sign == -1) &&
               crc32((const uint8_t*)r, offsetof(CalRecord, crc)) == r->crc;
  if (calibrated) {
    enc_sign = r->sign;
    enc_zero = r->zero;
    memcpy(enc_lut, r->lut, sizeof enc_lut);
    memcpy(cog_map, r->cog, sizeof cog_map);
  } else {
    enc_sign = 1;
    enc_zero = 0;
    memset(enc_lut, 0, sizeof enc_lut);
    memset(cog_map, 0, sizeof cog_map);
  }
  ctl.zerr_n = 0;  // the reported angle error belongs to the calibration in use
  ctl.zerr_d = ctl.zerr_q = 0;
  return calibrated;
}

static bool calErasePage() {
  FLASH_EraseInitTypeDef er = {};
  er.TypeErase = FLASH_TYPEERASE_PAGES;
  er.Page = (CAL_ADDR - 0x08000000u) / FLASH_PAGE_SIZE;
  er.NbPages = 1;
  uint32_t bad = 0;
  bool ok = HAL_FLASHEx_Erase(&er, &bad) == HAL_OK;
  watchdogFeed();
  return ok;
}

// gates must be off: the erase stalls the CPU for ~25 ms
static bool calStore(CalRecord& r) {
  r.magic = CAL_MAGIC;
  r.reserved = 0xFFFFFFFFu;
  r.crc = crc32((const uint8_t*)&r, offsetof(CalRecord, crc));
  HAL_FLASH_Unlock();
  bool ok = calErasePage();
  const uint64_t* src = (const uint64_t*)&r;
  for (uint32_t i = 0; ok && i < sizeof(CalRecord) / 8; i++)
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, CAL_ADDR + 8 * i, src[i]) == HAL_OK;
  HAL_FLASH_Lock();
  return ok && memcmp((const void*)CAL_ADDR, &r, sizeof r) == 0;
}

static bool calErase() {
  HAL_FLASH_Unlock();
  bool ok = calErasePage();
  HAL_FLASH_Lock();
  return ok;
}

// ---- the run ----

enum CalStage : uint8_t {
  CAL_OFF, CAL_SPINUP, CAL_SETTLE_FWD, CAL_MEASURE_FWD, CAL_REVERSE, CAL_SETTLE_REV,
  CAL_MEASURE_REV, CAL_SPINDOWN, CAL_COG_SETTLE_FWD, CAL_COG_FWD, CAL_COG_SETTLE_REV,
  CAL_COG_REV, CAL_DONE
};
enum CalError : uint8_t {
  CAL_OK, CAL_ERR_NO_ENCODER, CAL_ERR_NO_MOTION, CAL_ERR_RATIO, CAL_ERR_COVERAGE,
  CAL_ERR_INCONSISTENT, CAL_ERR_FLASH, CAL_ERR_ABORTED, CAL_ERR_FAULT, CAL_ERR_COG_COVERAGE,
  CAL_ERR_CURRENT
};

static const float CAL_SPEED = 200.0f;     // sweep: electrical rad/s (25 rad/s at the wheel)
static const float CAL_ACCEL = 400.0f;     // electrical rad/s^2
static const float CAL_CURRENT = 0.5f;     // sweep current, set at standstill [A]
static const float CAL_VOLT0 = 0.6f;       // standstill voltage the search for it starts from [V]
static const float CAL_VOLT_MAX = 2.5f;
static const float CAL_TRIM = 20.0f;       // search rate [V/s per A of error]
static const uint32_t CAL_ALIGN_MS = 600;  // rotor pulls into the field, voltage settles
static const uint32_t CAL_SETTLE_MS = 400;
static const uint32_t CAL_MEASURE_MS = 1010;  // 4 revolutions
static const float COG_SPEED = 2.0f;       // cogging: wheel rad/s
static const uint32_t COG_SETTLE_MS = 600;
static const uint32_t COG_MEASURE_MS = 3300;  // 1.05 revolutions
static const uint8_t COG_PASSES = 2;       // the second runs on the first one's map
static const uint8_t COG_HARMONICS = 128;

// scratch memory during a run: the capture buffer
struct CalScratch {
  float mean[2][LUT_N];     // sweep: per-position (encoder - commanded) [rad el], fwd / rev
  float cog_sum[COG_N];
  float cog_mean[2][COG_N]; // current per position [A], fwd / rev
  uint16_t cog_n[COG_N];
  float hc[COG_HARMONICS], hs[COG_HARMONICS];
};
static_assert(sizeof(CalScratch) <= sizeof(scope_buf), "calibration scratch must fit the capture buffer");
static CalScratch& scratch = *(CalScratch*)scope_buf;

struct CalRun {
  uint8_t stage, error, pass;
  uint32_t t0;              // stage start [ms]
  uint32_t last_ms;
  float speed;              // commanded, electrical rad/s
  float volt0;              // sweep voltage at standstill [V]
  int32_t travel0;
  CalRecord rec;
  // results, for the report
  float lag, h1, h2, residual, cog_rms, friction;
  uint8_t cog_orders;
};
CalRun cal = {};

static void calSetSpeed(float w_e) {
  cal.speed = w_e;
  ctl.ol_volt = cal.volt0 + params[P_FLUX] * fabsf(w_e);
  ctl.ol_step = (int32_t)(w_e * CTRL_DT * RAD_TO_ANGLE);
}

static void calStop(uint8_t error) {
  pwmOutputs(false);
  ctl.mode = MODE_IDLE;
  cal_acc.on = false;
  cog_acc.on = false;
  ctl.ol_volt = 0;
  ctl.ol_step = 0;
  ctl.w_target = 0;
  cal.error = error;
  cal.stage = CAL_DONE;
}

static void calAccStart(int8_t sign) {
  cal_acc.on = false;
  memset(cal_acc.sum, 0, sizeof cal_acc.sum);
  memset(cal_acc.n, 0, sizeof cal_acc.n);
  cal_acc.sign = sign;
  cal_acc.on = true;
}

// false if some encoder positions were never visited
static bool calAccTake(float* mean) {
  cal_acc.on = false;
  for (uint8_t k = 0; k < LUT_N; k++) {
    if (cal_acc.n[k] < 8) return false;
    mean[k] = cal_acc.sum[k] / cal_acc.n[k];
  }
  return true;
}

static void cogAccStart() {
  cog_acc.on = false;
  memset(scratch.cog_sum, 0, sizeof scratch.cog_sum);
  memset(scratch.cog_n, 0, sizeof scratch.cog_n);
  cog_acc.sum = scratch.cog_sum;
  cog_acc.n = scratch.cog_n;
  cog_acc.on = true;
}

static bool cogAccTake(float* mean) {
  cog_acc.on = false;
  for (uint16_t k = 0; k < COG_N; k++) {
    if (scratch.cog_n[k] < 4) return false;
    mean[k] = scratch.cog_sum[k] / scratch.cog_n[k];
  }
  return true;
}

static void calStart() {
  if (ctl.mode != MODE_IDLE || !ctl.enc_present) {
    cal.error = ctl.enc_present ? CAL_ERR_ABORTED : CAL_ERR_NO_ENCODER;
    cal.stage = CAL_DONE;
    return;
  }
  scope_state = 0;
  ctl.fault = FAULT_NONE;
  cal.error = CAL_OK;
  cal.pass = 0;
  cal.cog_rms = cal.friction = 0;
  cal.cog_orders = 0;
  cal_acc.on = false;
  cal_acc.have_ref = false;
  cal_acc.travel = 0;
  cal.travel0 = 0;
  cal.volt0 = CAL_VOLT0;
  calSetSpeed(0);
  cal.stage = CAL_SPINUP;
  cal.t0 = cal.last_ms = millis();
  ctl.mode = MODE_OPENLOOP;
  pwmOutputs(true);
}

// sweep results -> encoder calibration in flash and in use; false on error
static bool calComputeEncoder() {
  float mf = 0, mr = 0;
  for (uint8_t k = 0; k < LUT_N; k++) { mf += scratch.mean[0][k]; mr += scratch.mean[1][k]; }
  mf /= LUT_N;
  mr /= LUT_N;
  cal.lag = 0.5f * (mr - mf);
  int8_t sign = cal_acc.sign;
  // encoder error per position [rad mech], averaged over the two directions
  float e[LUT_N];
  float res = 0;
  for (uint8_t k = 0; k < LUT_N; k++) {
    float f = scratch.mean[0][k] - mf, r = scratch.mean[1][k] - mr;
    e[k] = sign * 0.5f * (f + r) / POLE_PAIRS;
    float d = 0.5f * (f - r) / POLE_PAIRS;  // what the directions disagree on is not the encoder
    res += d * d;
  }
  cal.residual = sqrtf(res / LUT_N);
  if (cal.residual > 0.01f) { cal.error = CAL_ERR_INCONSISTENT; return false; }  // 0.57 deg mech
  // harmonics 1-7 per rev; 8 and up belong to the motor (cogging, pole pairs)
  float hc[7], hs[7];
  for (uint8_t h = 1; h <= 7; h++) {
    float sc = 0, ss = 0;
    for (uint8_t k = 0; k < LUT_N; k++) {
      float a = h * 6.2831853f * (k + 0.5f) / LUT_N;
      sc += e[k] * cosf(a);
      ss += e[k] * sinf(a);
    }
    hc[h - 1] = sc * 2.0f / LUT_N;
    hs[h - 1] = ss * 2.0f / LUT_N;
  }
  cal.h1 = sqrtf(hc[0] * hc[0] + hs[0] * hs[0]);
  cal.h2 = sqrtf(hc[1] * hc[1] + hs[1] * hs[1]);
  CalRecord& r = cal.rec;
  memset(&r, 0, sizeof r);
  for (uint8_t k = 0; k < LUT_N; k++) {
    float at_edge = 0;
    for (uint8_t h = 1; h <= 7; h++) {
      float a = h * 6.2831853f * k / LUT_N;
      at_edge += hc[h - 1] * cosf(a) + hs[h - 1] * sinf(a);
    }
    r.lut[k] = (int16_t)lroundf(at_edge * (16384.0f * 64.0f / 6.2831853f));
  }
  r.sign = sign;
  r.zero = cal_acc.ref + (uint32_t)(int32_t)(0.5f * (mf + mr) * RAD_TO_ANGLE);
  r.lag = cal.lag;
  if (!calStore(r)) { cal.error = CAL_ERR_FLASH; return false; }
  calLoad();
  ctl.synced = false;
  return true;
}

// both directions' current maps -> cogging map: harmonics well above the noise
static void calComputeCog() {
  float mf = 0, mr = 0;
  for (uint16_t k = 0; k < COG_N; k++) { mf += scratch.cog_mean[0][k]; mr += scratch.cog_mean[1][k]; }
  mf /= COG_N;
  mr /= COG_N;
  cal.friction = 0.5f * (mf - mr);
  float* m = scratch.cog_mean[0];
  for (uint16_t k = 0; k < COG_N; k++)
    m[k] = 0.5f * ((scratch.cog_mean[0][k] - mf) + (scratch.cog_mean[1][k] - mr));
  // bin centres sit half a bin after the map's nodes
  float amp[COG_HARMONICS];
  for (uint8_t h = 1; h < COG_HARMONICS; h++) {
    float step = h * 6.2831853f / COG_N;
    float cs = cosf(step), sn = sinf(step), c = cosf(0.5f * step), s = sinf(0.5f * step), sc = 0, ss = 0;
    for (uint16_t k = 0; k < COG_N; k++) {
      sc += m[k] * c;
      ss += m[k] * s;
      float t = c * cs - s * sn;
      s = s * cs + c * sn;
      c = t;
    }
    scratch.hc[h] = sc * 2.0f / COG_N;
    scratch.hs[h] = ss * 2.0f / COG_N;
    amp[h] = sqrtf(scratch.hc[h] * scratch.hc[h] + scratch.hs[h] * scratch.hs[h]);
    watchdogFeed();
  }
  // noise floor: the median amplitude (few orders carry real cogging)
  float sorted[COG_HARMONICS - 1];
  memcpy(sorted, &amp[1], sizeof sorted);
  for (uint8_t i = 1; i < COG_HARMONICS - 1; i++) {
    float v = sorted[i];
    int8_t j = i - 1;
    while (j >= 0 && sorted[j] > v) { sorted[j + 1] = sorted[j]; j--; }
    sorted[j + 1] = v;
  }
  float floor_amp = max(4.0f * sorted[(COG_HARMONICS - 1) / 2], 0.002f);
  memset(m, 0, COG_N * sizeof(float));
  cal.cog_orders = 0;
  for (uint8_t h = 1; h < COG_HARMONICS; h++) {
    if (amp[h] < floor_amp) continue;
    cal.cog_orders++;
    float step = h * 6.2831853f / COG_N;
    float cs = cosf(step), sn = sinf(step), c = 1, s = 0;
    for (uint16_t k = 0; k < COG_N; k++) {
      m[k] += scratch.hc[h] * c + scratch.hs[h] * s;
      float t = c * cs - s * sn;
      s = s * cs + c * sn;
      c = t;
    }
    watchdogFeed();
  }
  float sq = 0;
  for (uint16_t k = 0; k < COG_N; k++) {
    sq += m[k] * m[k];
    cal.rec.cog[k] = (int16_t)lroundf(constrain(m[k], -2.0f, 2.0f) * 1000.0f);
  }
  cal.cog_rms = sqrtf(sq / COG_N);
}

static void cogStartDirection(float w, uint8_t stage, uint32_t now) {
  ctl.w_target = w;
  ctl.iq_ff = 0;
  ctl.mode = MODE_VELOCITY;
  pwmOutputs(true);
  cal.stage = stage;
  cal.t0 = now;
}

// main loop, every pass while a calibration is running; true on a stage change
static bool calService() {
  if (cal.stage == CAL_OFF || cal.stage == CAL_DONE) return false;
  uint32_t now = millis();
  uint8_t before = cal.stage;
  if (ctl.fault) { calStop(CAL_ERR_FAULT); return true; }
  float dt = (now - cal.last_ms) * 0.001f;
  cal.last_ms = now;
  switch (cal.stage) {
    case CAL_SPINUP:
      if (cal.speed == 0) {
        float i = sqrtf(ctl.id_f * ctl.id_f + ctl.iq_f * ctl.iq_f);
        if (now - cal.t0 < CAL_ALIGN_MS) {
          cal.volt0 = constrain(cal.volt0 + CAL_TRIM * (CAL_CURRENT - i) * dt, 0.0f, CAL_VOLT_MAX);
          calSetSpeed(0);
          break;
        }
        if (fabsf(i - CAL_CURRENT) > 0.2f * CAL_CURRENT) { calStop(CAL_ERR_CURRENT); break; }
        cal.travel0 = cal_acc.travel;
      }
      calSetSpeed(min(cal.speed + CAL_ACCEL * dt, CAL_SPEED));
      if (cal.speed >= CAL_SPEED) { cal.stage = CAL_SETTLE_FWD; cal.t0 = now; }
      break;
    case CAL_SETTLE_FWD:
      if (now - cal.t0 < CAL_SETTLE_MS) break;
      {
        // encoder travel against commanded travel: direction, and that it followed
        float cmd_turns = (0.5f * CAL_SPEED * CAL_SPEED / CAL_ACCEL + CAL_SPEED * CAL_SETTLE_MS * 0.001f) /
                          (6.2831853f * POLE_PAIRS);
        float enc_turns = (cal_acc.travel - cal.travel0) / 16384.0f;
        float ratio = enc_turns / cmd_turns;
        if (fabsf(ratio) < 0.2f) { calStop(CAL_ERR_NO_MOTION); break; }
        if (fabsf(fabsf(ratio) - 1.0f) > 0.1f) { calStop(CAL_ERR_RATIO); break; }
        calAccStart(ratio > 0 ? 1 : -1);
        cal.stage = CAL_MEASURE_FWD;
        cal.t0 = now;
      }
      break;
    case CAL_MEASURE_FWD:
      if (now - cal.t0 < CAL_MEASURE_MS) break;
      if (!calAccTake(scratch.mean[0])) { calStop(CAL_ERR_COVERAGE); break; }
      cal.stage = CAL_REVERSE;
      break;
    case CAL_REVERSE:
      calSetSpeed(max(cal.speed - CAL_ACCEL * dt, -CAL_SPEED));
      if (cal.speed <= -CAL_SPEED) { cal.stage = CAL_SETTLE_REV; cal.t0 = now; }
      break;
    case CAL_SETTLE_REV:
      if (now - cal.t0 < CAL_SETTLE_MS) break;
      calAccStart(cal_acc.sign);
      cal.stage = CAL_MEASURE_REV;
      cal.t0 = now;
      break;
    case CAL_MEASURE_REV:
      if (now - cal.t0 < CAL_MEASURE_MS) break;
      if (!calAccTake(scratch.mean[1])) { calStop(CAL_ERR_COVERAGE); break; }
      cal.stage = CAL_SPINDOWN;
      break;
    case CAL_SPINDOWN:
      calSetSpeed(min(cal.speed + CAL_ACCEL * dt, 0.0f));
      if (cal.speed < 0) break;
      pwmOutputs(false);
      ctl.mode = MODE_IDLE;
      if (!calComputeEncoder()) { calStop(cal.error); break; }
      cogStartDirection(COG_SPEED, CAL_COG_SETTLE_FWD, millis());
      break;
    case CAL_COG_SETTLE_FWD:
    case CAL_COG_SETTLE_REV:
      if (now - cal.t0 < COG_SETTLE_MS) break;
      cogAccStart();
      cal.stage++;
      cal.t0 = now;
      break;
    case CAL_COG_FWD:
      if (now - cal.t0 < COG_MEASURE_MS) break;
      if (!cogAccTake(scratch.cog_mean[0])) { calStop(CAL_ERR_COG_COVERAGE); break; }
      cogStartDirection(-COG_SPEED, CAL_COG_SETTLE_REV, now);
      break;
    case CAL_COG_REV:
      if (now - cal.t0 < COG_MEASURE_MS) break;
      if (!cogAccTake(scratch.cog_mean[1])) { calStop(CAL_ERR_COG_COVERAGE); break; }
      calComputeCog();
      memcpy(cog_map, cal.rec.cog, sizeof cog_map);
      if (++cal.pass < COG_PASSES) {
        cogStartDirection(COG_SPEED, CAL_COG_SETTLE_FWD, millis());
        break;
      }
      calStop(CAL_OK);
      if (!calStore(cal.rec)) cal.error = CAL_ERR_FLASH;
      calLoad();
      break;
  }
  return cal.stage != before;
}
