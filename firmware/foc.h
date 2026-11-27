// Control interrupt: encoder read, velocity observer, velocity PI, dq current
// PI, PWM. Runs once per PWM period on the end of the current
// conversion; everything it needs from the main loop is plain scalars.
//
// Angles are 32-bit binary angles (2^32 = one turn) so they wrap for free.
// Positive rotation = stator field U -> V -> W.
#pragma once
#include "hw.h"
#include "as5047.h"
#include "scope.h"

#define POLE_PAIRS 8u
static const float RAD_TO_ANGLE = 4294967296.0f / 6.2831853f;
static const float ANGLE_TO_RAD = 6.2831853f / 4294967296.0f;
static const float T_SAMPLE_TO_LATCH = 3.3e-6f;  // current sample (PWM peak) to encoder latch
static const float T_COG_LEAD = 250e-6f;         // cogging map is read this far ahead (current loop lag)
static const float W_STILL = 0.5f;               // below this the wheel counts as still [rad/s]
static const float BEMF_K = 0.004f;              // low-pass of the back-EMF estimate: 10 ms
static const float BEMF_MIN = 0.7f;              // back-EMF that is enough to judge the electrical zero [V]: 30 rad/s
static const float ZERR_K = 0.00008f;            // average of the reported angle error: 0.5 s above BEMF_MIN
static const uint16_t ZERR_MIN_N = 2500;         // cycles above BEMF_MIN before the angle error is reported
static const uint16_t HEAT_CYCLES = 250;         // control cycles per step of the heating estimate (10 ms)
static const float VBUS_DIP = 3.0f / 3.4f;        // instant undervoltage limit as a share of vbus_min
static const uint8_t VBUS_BLOCKS = 10;           // half-second blocks in the bus voltage mean of the battery limit
static const float HEAT_MARGIN = 4.0f;           // how sharply the Iq limit falls as the estimate nears the continuous level

enum Mode : uint8_t { MODE_IDLE, MODE_VELOCITY, MODE_TORQUE, MODE_OPENLOOP };
enum Fault : uint8_t {
  FAULT_NONE, FAULT_ENCODER, FAULT_OVERCURRENT, FAULT_UNDERVOLTAGE, FAULT_OVERVOLTAGE,
  FAULT_NOT_CALIBRATED, FAULT_CURRENT_SENSE, FAULT_ANGLE,
};

// tunables, set over CAN (PROTOCOL.md "Parameters")
enum Param : uint8_t {
  P_VEL_KP, P_VEL_KI, P_ACCEL_MAX, P_REF_HZ, P_IQ_LIMIT, P_OBS_HZ, P_CUR_HZ, P_RES, P_IND,
  P_FLUX, P_T_ADV, P_DTC, P_INERTIA_FF, P_ID_REF, P_DTC_ITH, P_COG_GAIN, P_FLAT, P_DRAIN,
  P_ANGLE_TRIP, P_ZERO_OFS, P_I_CONT, P_HEAT_TAU, P_VBUS_MIN, N_PARAMS
};
float params[N_PARAMS] = {
    0.25f,     // velocity P [A per rad/s]
    4.0f,      // velocity I [A per rad]
    2000.0f,   // reference acceleration limit [rad/s^2]
    30.0f,     // reference filter bandwidth [Hz], 0 = setpoints applied as steps
    3.0f,      // Iq limit [A]
    200.0f,    // velocity observer bandwidth [Hz]
    1000.0f,   // current loop bandwidth [Hz]
    0.305f,    // phase resistance [ohm]
    0.00011f,  // phase inductance [H]
    0.00289f,  // flux linkage [Wb], measured (Kt = 1.5 * pole pairs * flux = 0.0347 Nm/A)
    39e-6f,    // angle advance from the encoder latch to the applied voltage [s]
    0.82f,     // dead time compensation [V]
    0.0007f,   // acceleration feedforward [A per rad/s^2]: inertia / Kt of the free wheel
    0.0f,      // d axis current reference [A]
    0.47f,     // current at which the dead time compensation is fully on [A]
    1.0f,      // cogging compensation, 0 = off
    1.0f,      // 1 = flat-bottom PWM (the lowest leg does not switch), 0 = centred
    1.0f,      // time constant of the integrator drain at standstill [s], 0 = off
    0.2f,      // reversed torque for this long is an angle fault [s], 0 = no check
    0.0f,      // added to the electrical zero [deg]: bench test of the angle check
    3.0f,      // continuous current [A]: an Iq limit above it lasts while the windings are cool
    10.0f,     // time constant of the winding heating estimate [s]
    20.4f,     // battery limit [V], 6S at 3.4 V per cell: undervoltage fault when the 5 s mean of the bus is below
};

// calibration in use (calib.h owns the flash copy)
static const uint8_t LUT_N = 128;     // one entry per 128 encoder counts
int16_t enc_lut[LUT_N];               // encoder error [1/64 count]
static const uint16_t COG_N = 512;
int16_t cog_map[COG_N];               // current that cancels the cogging torque, by rotor position [mA]
int8_t enc_sign = 1;                  // encoder count direction relative to the field
uint32_t enc_zero = 0;                // electrical angle of the encoder zero
bool calibrated = false;

struct Control {
  // commands from the main loop
  volatile uint8_t mode;
  volatile float w_target;            // [rad/s]
  volatile float iq_target;           // torque mode [A]
  volatile float iq_ff;               // added to the velocity loop output [A]
  volatile float ol_volt;             // open loop [V]
  volatile int32_t ol_step;           // open loop angle step per cycle
  // derived gains
  float obs_kp, obs_ki_dt, cur_kp, cur_ki_dt, ref_w, vel_ki_dt, drain_k;
  uint32_t zero_ofs, angle_trip;
  // encoder / observer
  uint32_t raw_angle;                 // encoder frame as an angle, no correction
  uint32_t mech;                      // corrected, signed mechanical angle
  uint32_t th_hat;
  float w_hat;
  volatile int32_t turns;
  bool synced;
  uint8_t enc_bad;                    // consecutive rejected frames
  volatile uint32_t n_parity, n_jump;
  volatile uint16_t last_frame;
  volatile bool enc_present;
  // loops
  float w_ref, a_ref, vel_int;
  float id, iq, id_ref, iq_ref, vd, vq, int_d, int_q;
  float off_u, off_v, off_w;
  uint16_t idle_cycles;
  float vbus;
  volatile uint16_t ntc_raw, bemf_raw[3];
  uint32_t ol_angle;
  uint8_t prev_mode;
  // back-EMF in the control frame (low-passed) and what the speed says it should be
  float bemf_d, bemf_q, bemf_ref;
  uint32_t angle_bad;                 // consecutive cycles with reversed torque
  volatile float zerr_d, zerr_q;      // long average of the back-EMF, for the reported angle error
  volatile uint16_t zerr_n;
  volatile uint8_t fault;
  volatile uint16_t isr_max;
  volatile uint32_t n_isr;
  // winding heating: mean square phase current over heat_tau [A^2], and the Iq limit it leaves
  float i2_sum, heat;
  uint16_t i2_n;
  volatile float iq_lim;
  // bus voltage mean over the last VBUS_BLOCKS half seconds, valid once vb_count > 0
  float vb_sum, vb_block[VBUS_BLOCKS], vbus_mean;
  uint8_t vb_n, vb_i, vb_count;
  // filtered copies for telemetry
  volatile float iq_f, id_f, uq_f, ud_f, w_f;
};
Control ctl = {};

// calibration sweep accumulators (open loop mode)
struct CalAcc {
  volatile bool on;
  volatile int8_t sign;
  uint32_t ref;                       // subtracted so the sums stay small
  bool have_ref;
  float sum[LUT_N];
  uint16_t n[LUT_N];
  uint32_t last_raw;
  volatile int32_t travel;            // encoder movement [counts]
};
CalAcc cal_acc = {};

// cogging learning (velocity mode): mean current command per rotor position
struct CogAcc {
  volatile bool on;
  float* sum;
  uint16_t* n;
};
CogAcc cog_acc = {};

static void controlGains() {
  float wo = 6.2831853f * params[P_OBS_HZ];
  ctl.obs_kp = 2.0f * wo * CTRL_DT;
  ctl.obs_ki_dt = wo * wo * CTRL_DT;
  float wc = 6.2831853f * params[P_CUR_HZ];
  ctl.cur_kp = params[P_IND] * wc;
  ctl.cur_ki_dt = params[P_RES] * wc * CTRL_DT;
  ctl.ref_w = 6.2831853f * params[P_REF_HZ];
  ctl.vel_ki_dt = params[P_VEL_KI] * CTRL_DT;
  ctl.drain_k = params[P_DRAIN] > 0 ? CTRL_DT / params[P_DRAIN] : 0.0f;
  ctl.angle_trip = (uint32_t)(params[P_ANGLE_TRIP] * PWM_HZ);
  ctl.zero_ofs = (uint32_t)(int64_t)(params[P_ZERO_OFS] * (4294967296.0f / 360.0f));
}

HOT float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

HOT void controlFault(uint8_t f) {
  pwmOutputs(false);
  ctl.mode = MODE_IDLE;
  if (!ctl.fault) ctl.fault = f;
}

// encoder error at a raw count, as an angle
HOT int32_t lutCorrection(uint32_t raw) {
  uint32_t i = raw >> 7, f = raw & 127;
  int32_t a = enc_lut[i], b = enc_lut[(i + 1) & (LUT_N - 1)];
  return (a * 128 + (b - a) * (int32_t)f) * 32;  // 1/64 count = 2^-20 turn, times 2^12 / 128
}

// runs from RAM: flash wait states would double its execution time
extern "C" __attribute__((section(".RamFunc"), noinline)) void ADC1_2_IRQHandler(void) {
  uint32_t t0 = DWT->CYCCNT;
  ADC1->ISR = ADC_ISR_JEOS;
  uint16_t frame = encFrame();

  int32_t a_u = ADC1->JDR1, a_w = ADC1->JDR2, a_v = ADC2->JDR1;
  uint16_t vbus_raw = ADC1->JDR3;
  ctl.ntc_raw = ADC1->JDR4;
  uint16_t e1 = ADC2->JDR2, e2 = ADC2->JDR3, e3 = ADC2->JDR4;
  ctl.bemf_raw[0] = e1; ctl.bemf_raw[1] = e2; ctl.bemf_raw[2] = e3;
  ctl.vbus += 0.05f * (vbus_raw * VBUS_PER_LSB - ctl.vbus);
  uint8_t mode = ctl.mode;

  // ---- encoder and velocity observer ----
  ctl.last_frame = frame;
  uint32_t raw = frame & 0x3FFF;
  bool ok = encParityOk(frame) && frame != 0xFFFF && frame != 0;
  if (!encParityOk(frame)) ctl.n_parity++;
  uint32_t lin = (raw << 18) - (uint32_t)lutCorrection(raw);
  if (enc_sign < 0) lin = 0u - lin;
  uint32_t pred = ctl.th_hat + (uint32_t)(int32_t)(ctl.w_hat * (CTRL_DT * RAD_TO_ANGLE));
  int32_t err = (int32_t)(lin - pred);
  if (ok && !ctl.synced) {
    ctl.synced = true;
    pred = lin;
    err = 0;
    ctl.w_hat = 0;
  }
  // a step of more than 2.8 deg in one cycle is a corrupted frame, unless it persists
  if (ok && (err > 0x02000000 || err < -0x02000000)) {
    ctl.n_jump++;
    if (ctl.enc_bad >= 8) { pred = lin; err = 0; }
    else ok = false;
  }
  if (ok) {
    ctl.enc_bad = 0;
    ctl.enc_present = true;
    ctl.raw_angle = raw << 18;
  } else {
    lin = pred;
    err = 0;
    if (ctl.enc_bad < 255) ctl.enc_bad++;
    if (ctl.enc_bad == 25) {  // 1 ms without a usable frame
      ctl.enc_present = false;
      ctl.synced = false;
      if (mode != MODE_IDLE) { controlFault(FAULT_ENCODER); mode = MODE_IDLE; }
    }
  }
  float e_rad = err * ANGLE_TO_RAD;
  uint32_t th = pred + (uint32_t)(int32_t)(ctl.obs_kp * (float)err);
  ctl.w_hat += ctl.obs_ki_dt * e_rad;
  if ((int32_t)(th - ctl.th_hat) > 0 && th < ctl.th_hat) ctl.turns = ctl.turns + 1;
  else if ((int32_t)(th - ctl.th_hat) < 0 && th > ctl.th_hat) ctl.turns = ctl.turns - 1;
  ctl.th_hat = th;
  ctl.mech = lin;
  float w = ctl.w_hat;
  float w_e = w * POLE_PAIRS;
  uint32_t el = lin * POLE_PAIRS - enc_zero + ctl.zero_ofs;

  // ---- currents ----
  float i_u = (a_u - ctl.off_u) * AMP_PER_LSB;
  float i_v = (a_v - ctl.off_v) * AMP_PER_LSB;
  float i_w = (a_w - ctl.off_w) * AMP_PER_LSB;
  if (i_u > 15.0f || i_u < -15.0f || i_v > 15.0f || i_v < -15.0f || i_w > 15.0f || i_w < -15.0f) {
    if (mode != MODE_IDLE) { controlFault(FAULT_OVERCURRENT); mode = MODE_IDLE; }
  }
  // a low side that is on too briefly gives no valid sample: rebuild that phase
  const uint32_t ccr_max = (uint32_t)(PWM_ARR * 0.85f);
  if (TIM1->CCR1 > ccr_max) i_u = -i_v - i_w;
  else if (TIM1->CCR2 > ccr_max) i_v = -i_u - i_w;
  else if (TIM1->CCR3 > ccr_max) i_w = -i_u - i_v;
  float i_alpha = (2.0f * i_u - i_v - i_w) * (1.0f / 3.0f);
  float i_beta = (i_v - i_w) * 0.57735027f;

  // The windings heat with the square of the current. Its mean over their thermal time constant
  // may not pass the continuous current's: the Iq limit falls from iq_limit to i_cont as it gets there.
  if (mode != MODE_IDLE) ctl.i2_sum += i_alpha * i_alpha + i_beta * i_beta;
  if (++ctl.i2_n >= HEAT_CYCLES) {
    float tau = params[P_HEAT_TAU];
    float k = tau > HEAT_CYCLES * CTRL_DT ? HEAT_CYCLES * CTRL_DT / tau : 1.0f;
    ctl.heat += k * (ctl.i2_sum * (1.0f / HEAT_CYCLES) - ctl.heat);
    ctl.i2_sum = 0;
    ctl.i2_n = 0;
    float peak = params[P_IQ_LIMIT], cont = params[P_I_CONT], lim = peak;
    if (peak > cont) {
      float c2 = cont * cont, l2 = c2 + HEAT_MARGIN * (c2 - ctl.heat);
      if (l2 < peak * peak) lim = l2 > c2 ? sqrtFast(l2) : cont;
    }
    ctl.iq_lim = lim;

    ctl.vb_sum += ctl.vbus;
    if (++ctl.vb_n >= 50) {
      ctl.vb_block[ctl.vb_i] = ctl.vb_sum * (1.0f / 50.0f);
      ctl.vb_i = (ctl.vb_i + 1) % VBUS_BLOCKS;
      if (ctl.vb_count < VBUS_BLOCKS) ctl.vb_count++;
      float sum = 0;
      for (uint8_t k = 0; k < ctl.vb_count; k++) sum += ctl.vb_block[k];
      ctl.vbus_mean = sum / ctl.vb_count;
      ctl.vb_sum = 0;
      ctl.vb_n = 0;
    }
  }

  // Undervoltage, for the battery's sake: the mean of the last 5 s below vbus_min (3.4 V per cell),
  // so that the dip of an acceleration does not count; or the bus at any instant below 3.0 V per cell.
  float vbus = ctl.vbus;
  if (mode != MODE_IDLE) {
    float vmin = params[P_VBUS_MIN];
    if (vbus < vmin * VBUS_DIP || (ctl.vb_count && ctl.vbus_mean < vmin)) { controlFault(FAULT_UNDERVOLTAGE); mode = MODE_IDLE; }
    else if (vbus > 30.0f) { controlFault(FAULT_OVERVOLTAGE); mode = MODE_IDLE; }
  }

  float vd = 0, vq = 0, s, c;
  uint32_t el_v = 0;
  bool drive = false;

  if (mode == MODE_IDLE) {
    // gates are off: no current flows, track the amplifier offsets
    if (ctl.idle_cycles < 2500) ctl.idle_cycles++;
    else {
      ctl.off_u += 0.002f * (a_u - ctl.off_u);
      ctl.off_v += 0.002f * (a_v - ctl.off_v);
      ctl.off_w += 0.002f * (a_w - ctl.off_w);
    }
    ctl.id = ctl.iq = 0;
    ctl.id_ref = ctl.iq_ref = 0;
    ctl.w_ref = w;
    ctl.a_ref = 0;
  } else if (mode == MODE_OPENLOOP) {
    ctl.idle_cycles = 0;
    ctl.ol_angle += (uint32_t)ctl.ol_step;
    el_v = ctl.ol_angle;
    vd = ctl.ol_volt;
    drive = true;
    sincos32(el_v, s, c);
    ctl.id = i_alpha * c + i_beta * s;
    ctl.iq = i_beta * c - i_alpha * s;
    if (ok) {
      // unwrapped encoder travel and the per-position mean of (encoder - commanded)
      int32_t d = (int32_t)((raw << 18) - cal_acc.last_raw);
      cal_acc.last_raw = raw << 18;
      cal_acc.travel = cal_acc.travel + (d >> 18);
      if (cal_acc.on) {
        uint32_t x = (raw << 18) * POLE_PAIRS;
        if (cal_acc.sign < 0) x = 0u - x;
        x -= el_v;
        if (!cal_acc.have_ref) { cal_acc.ref = x; cal_acc.have_ref = true; }
        uint32_t k = raw >> 7;
        if (cal_acc.n[k] < 65535) {
          cal_acc.sum[k] += (int32_t)(x - cal_acc.ref) * ANGLE_TO_RAD;
          cal_acc.n[k]++;
        }
      }
    }
  } else {
    ctl.idle_cycles = 0;
    if (ctl.prev_mode == MODE_IDLE || ctl.prev_mode == MODE_OPENLOOP) {
      ctl.w_ref = w;
      ctl.a_ref = 0;
      ctl.vel_int = 0;
      ctl.int_d = ctl.int_q = 0;
      ctl.bemf_d = ctl.bemf_q = ctl.bemf_ref = 0;
      ctl.angle_bad = 0;
    }
    // currents in the rotor frame at the instant they were sampled
    sincos32(el - (uint32_t)(int32_t)(w_e * (T_SAMPLE_TO_LATCH * RAD_TO_ANGLE)), s, c);
    float id = i_alpha * c + i_beta * s;
    float iq = i_beta * c - i_alpha * s;
    ctl.id = id;
    ctl.iq = iq;

    float iq_lim = ctl.iq_lim < params[P_IQ_LIMIT] ? ctl.iq_lim : params[P_IQ_LIMIT];
    float iq_ref;
    uint32_t cog_pos = lin + (uint32_t)(int32_t)(w * (T_COG_LEAD * RAD_TO_ANGLE));
    uint32_t ci = cog_pos >> 23;
    int32_t c0 = cog_map[ci], c1 = cog_map[(ci + 1) & (COG_N - 1)];
    float iq_cog = (c0 * 256 + (c1 - c0) * (int32_t)((cog_pos >> 15) & 255)) * (0.001f / 256.0f) *
                   params[P_COG_GAIN];
    if (mode == MODE_VELOCITY) {
      // reference: second order filter with an acceleration limit
      float w_t = ctl.w_target;
      if (ctl.ref_w > 0) {
        ctl.a_ref += (ctl.ref_w * ctl.ref_w * (w_t - ctl.w_ref) - 2.0f * ctl.ref_w * ctl.a_ref) * CTRL_DT;
        ctl.a_ref = clampf(ctl.a_ref, params[P_ACCEL_MAX]);
        ctl.w_ref += ctl.a_ref * CTRL_DT;
      } else {
        ctl.w_ref = w_t;
        ctl.a_ref = 0;
      }
      float ev = ctl.w_ref - w;
      float unsat = params[P_VEL_KP] * ev + ctl.vel_int + params[P_INERTIA_FF] * ctl.a_ref + ctl.iq_ff;
      iq_ref = clampf(unsat, iq_lim);
      if (unsat == iq_ref || ev * unsat < 0) ctl.vel_int = clampf(ctl.vel_int + ctl.vel_ki_dt * ev, iq_lim);
      // stopped and still: let go of the current the integrator holds (wheels of a robot
      // otherwise keep pushing against each other with whatever the last move left)
      if (w_t == 0.0f && fabsf(ctl.w_ref) < 0.01f && fabsf(w) < W_STILL) ctl.vel_int -= ctl.drain_k * ctl.vel_int;
    } else {
      iq_ref = clampf(ctl.iq_target, iq_lim);
      ctl.w_ref = w;
      ctl.a_ref = 0;
      ctl.vel_int = 0;
    }
    iq_ref = clampf(iq_ref + iq_cog, iq_lim);
    if (cog_acc.on && cog_acc.n[ci] < 65535) {
      cog_acc.sum[ci] += iq_ref;
      cog_acc.n[ci]++;
    }
    float id_ref = params[P_ID_REF];
    ctl.iq_ref = iq_ref;
    ctl.id_ref = id_ref;

    // current PI with back-EMF and cross-coupling feedforward
    float ed = id_ref - id, eq = iq_ref - iq;
    float L = params[P_IND];
    float ud = ctl.cur_kp * ed + ctl.int_d - w_e * L * iq;
    float uq = ctl.cur_kp * eq + ctl.int_q + w_e * (L * id + params[P_FLUX]);
    float vmax = vbus * (0.57735027f * 0.92f);
    float mag2 = ud * ud + uq * uq;
    ctl.int_d += ctl.cur_ki_dt * ed;
    ctl.int_q += ctl.cur_ki_dt * eq;
    if (mag2 > vmax * vmax) {
      float k = vmax / sqrtFast(mag2);
      ctl.int_d += ud * k - ud;  // the integrators give back what the limit took
      ctl.int_q += uq * k - uq;
      ud *= k;
      uq *= k;
    }
    vd = ud;
    vq = uq;

    // back-EMF as this frame sees it. With the right electrical zero it lies on q with the
    // sign of the speed; a zero that is off by x turns it by x towards d
    float R = params[P_RES];
    ctl.bemf_d += BEMF_K * (ud - R * id + w_e * L * iq - ctl.bemf_d);
    ctl.bemf_q += BEMF_K * (uq - R * iq - w_e * L * id - ctl.bemf_q);
    ctl.bemf_ref += BEMF_K * (w_e * params[P_FLUX] - ctl.bemf_ref);
    float e_ref = ctl.bemf_ref, e_d = ctl.bemf_d, e_q = ctl.bemf_q;
    if (e_ref < 0) { e_ref = -e_ref; e_d = -e_d; e_q = -e_q; }
    bool reversed = false;
    if (e_ref > BEMF_MIN) {
      ctl.zerr_d += ZERR_K * (e_d - ctl.zerr_d);
      ctl.zerr_q += ZERR_K * (e_q - ctl.zerr_q);
      if (ctl.zerr_n < 65535) ctl.zerr_n = ctl.zerr_n + 1;
      // more than 120 deg off: torque works against its command, the wheel runs away
      reversed = e_q < -0.5f * e_ref;
    }
    if (reversed && ctl.angle_trip) {
      if (++ctl.angle_bad >= ctl.angle_trip) controlFault(FAULT_ANGLE);
    } else {
      ctl.angle_bad = 0;
    }

    el_v = el + (uint32_t)(int32_t)(w_e * (params[P_T_ADV] * RAD_TO_ANGLE));
    drive = true;
    sincos32(el_v, s, c);
  }
  ctl.vd = vd;
  ctl.vq = vq;

  // ---- PWM ----
  if (drive) {
    float v_alpha = vd * c - vq * s, v_beta = vd * s + vq * c;
    float va = v_alpha;
    float vb = -0.5f * v_alpha + 0.8660254f * v_beta;
    float vc = -0.5f * v_alpha - 0.8660254f * v_beta;
    float dtc = params[P_DTC];
    float ca = 0, cb = 0, cc = 0;
    if (dtc > 0 && mode != MODE_OPENLOOP) {
      // dead time takes voltage against the current: give it back, by the reference current
      float ia_r = ctl.id_ref * c - ctl.iq_ref * s, ib_r = ctl.id_ref * s + ctl.iq_ref * c;
      float g = dtc / params[P_DTC_ITH];
      ca = clampf(ia_r * g, dtc);
      cb = clampf((-0.5f * ia_r + 0.8660254f * ib_r) * g, dtc);
      cc = clampf((-0.5f * ia_r - 0.8660254f * ib_r) * g, dtc);
    }
    float k = (float)PWM_ARR / vbus;
    const float dmax = PWM_ARR * 0.97f;
    float da, db, dc, dmin;
    if (params[P_FLAT] != 0 && mode != MODE_OPENLOOP) {
      // flat bottom: the lowest leg stays on its low side. It does not switch, so it heats
      // nothing and loses no dead time; at low voltage the other two barely switch either
      float v0;
      if (va <= vb && va <= vc) { v0 = -va; vb += cb; vc += cc; }
      else if (vb <= vc) { v0 = -vb; va += ca; vc += cc; }
      else { v0 = -vc; va += ca; vb += cb; }
      dmin = 0;
      da = (va + v0) * k; db = (vb + v0) * k; dc = (vc + v0) * k;
    } else {
      // centred (space vector)
      va += ca; vb += cb; vc += cc;
      float hi = va > vb ? (va > vc ? va : vc) : (vb > vc ? vb : vc);
      float lo = va < vb ? (va < vc ? va : vc) : (vb < vc ? vb : vc);
      float v0 = -0.5f * (hi + lo);
      const float mid = PWM_ARR * 0.5f;
      dmin = PWM_ARR * 0.03f;
      da = mid + (va + v0) * k; db = mid + (vb + v0) * k; dc = mid + (vc + v0) * k;
    }
    TIM1->CCR1 = (uint32_t)(da < dmin ? dmin : (da > dmax ? dmax : da));
    TIM1->CCR2 = (uint32_t)(db < dmin ? dmin : (db > dmax ? dmax : db));
    TIM1->CCR3 = (uint32_t)(dc < dmin ? dmin : (dc > dmax ? dmax : dc));
  } else {
    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = PWM_ARR / 2;
  }
  ctl.prev_mode = mode;

  ctl.w_f += 0.01f * (w - ctl.w_f);
  ctl.iq_f += 0.02f * (ctl.iq - ctl.iq_f);
  ctl.id_f += 0.02f * (ctl.id - ctl.id_f);
  ctl.uq_f += 0.02f * (vq - ctl.uq_f);
  ctl.ud_f += 0.02f * (vd - ctl.ud_f);

  probe[0] = frame;
  probe[1] = lin >> 16;
  probe[2] = a_u; probe[3] = a_v; probe[4] = a_w;
  probe[5] = vbus_raw; probe[6] = ctl.ntc_raw;
  probe[7] = e1; probe[8] = e2; probe[9] = e3;
  probe[10] = el_v >> 16;
  probe[12] = (int16_t)(ctl.id * 1000.0f);
  probe[13] = (int16_t)(ctl.iq * 1000.0f);
  probe[14] = (int16_t)(vd * 1000.0f);
  probe[15] = (int16_t)(vq * 1000.0f);
  probe[16] = (int16_t)(w * 100.0f);
  probe[17] = (int16_t)(ctl.w_ref * 100.0f);
  probe[18] = (int16_t)(ctl.iq_ref * 1000.0f);
  probe[19] = (int16_t)(ctl.id_ref * 1000.0f);
  probe[20] = (int16_t)(err >> 14);  // observer error, 1/16 count
  probe[21] = (int16_t)(int32_t)(w * 1000.0f);
  probe[22] = th >> 16;
  probe[23] = TIM1->CCR1;
  probe[24] = (int16_t)(i_alpha * 1000.0f);
  probe[25] = (int16_t)(i_beta * 1000.0f);
  probe[26] = (int16_t)(ctl.bemf_d * 1000.0f);
  probe[27] = (int16_t)(ctl.bemf_q * 1000.0f);
  probe[28] = (int16_t)(ctl.bemf_ref * 1000.0f);
  uint32_t dt = DWT->CYCCNT - t0;
  probe[11] = dt;
  if (dt > ctl.isr_max) ctl.isr_max = dt;
  ctl.n_isr = ctl.n_isr + 1;
  scopeSample();
}
