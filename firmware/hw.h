// B-G431B-ESC1 hardware layer: gate timer, current/voltage ADCs,
// op-amps, CORDIC. Everything the control interrupt touches is plain
// register access.
//
// TIM1 runs centre-aligned at PWM_HZ. High sides conduct around the counter
// valley, low sides (where the shunts are) around the peak: the ADCs are
// triggered at the peak (OC4REF -> TRGO2), the control interrupt runs on the
// end of ADC1's sequence and the duties it writes are taken over at the next
// valley, half a period after the sample.
#pragma once
#include <Arduino.h>

#define PWM_HZ 25000u
#define TIM_CLK 170000000u
#define PWM_ARR (TIM_CLK / (2u * PWM_HZ))
static const float CTRL_DT = 1.0f / PWM_HZ;

// inlined into the control interrupt, which lives in RAM
#define HOT static inline __attribute__((always_inline))

// shunt 3 mOhm, op-amp stage gain 64/7; a current into the motor reads negative
static const float AMP_PER_LSB = -(3.3f / 4096.0f) / (0.003f * 64.0f / 7.0f);
static const float VBUS_PER_LSB = (3.3f / 4096.0f) * (169.0f + 18.0f) / 18.0f;

static inline void pinAF(GPIO_TypeDef* port, uint8_t pin, uint8_t af, uint32_t pull = GPIO_NOPULL) {
  GPIO_InitTypeDef g = {};
  g.Pin = 1u << pin;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = pull;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  g.Alternate = af;
  HAL_GPIO_Init(port, &g);
}

static inline void pinAnalog(GPIO_TypeDef* port, uint8_t pin) {
  GPIO_InitTypeDef g = {};
  g.Pin = 1u << pin;
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(port, &g);
}

HOT void delayCycles(uint32_t n) {
  while (n--) __asm__ volatile("nop");
}

// ---- gate timer ----

// gates stay low (all FETs off) until pwmOutputs(true)
static inline void pwmInit() {
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE;
  TIM1->PSC = 0;
  TIM1->ARR = PWM_ARR;
  TIM1->RCR = 1;  // written before the start: one update per period, at the valley
  // CH1-3: PWM mode 1 (high side on below the compare value), CH4: PWM mode 2
  TIM1->CCMR1 = (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                (6u << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM1->CCMR2 = (6u << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE |
                (7u << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
  TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE |
               TIM_CCER_CC3E | TIM_CCER_CC3NE;
  TIM1->CR2 = 7u << TIM_CR2_MMS2_Pos;  // TRGO2 = OC4REF
  // 2.0 us dead time: the gates discharge slowly, a hot FET still conducts 1.7 us after
  // its turn-off. Outputs driven low while MOE is off
  TIM1->BDTR = 0xCBu | TIM_BDTR_OSSI | TIM_BDTR_OSSR;
  TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = PWM_ARR / 2;
  TIM1->CCR4 = PWM_ARR - 34;  // sampling window centred on the peak
  TIM1->EGR = TIM_EGR_UG;

  pinAF(GPIOA, 8, GPIO_AF6_TIM1);
  pinAF(GPIOA, 9, GPIO_AF6_TIM1);
  pinAF(GPIOA, 10, GPIO_AF6_TIM1);
  pinAF(GPIOC, 13, GPIO_AF4_TIM1);
  pinAF(GPIOA, 12, GPIO_AF6_TIM1);
  pinAF(GPIOB, 15, GPIO_AF4_TIM1);
  TIM1->CR1 |= TIM_CR1_CEN;
}

HOT void pwmOutputs(bool on) {
  if (on) TIM1->BDTR |= TIM_BDTR_MOE;
  else TIM1->BDTR &= ~TIM_BDTR_MOE;
}

static inline bool pwmOutputsOn() { return TIM1->BDTR & TIM_BDTR_MOE; }

// ---- op-amps: PGA on the shunt network ----

static OPAMP_HandleTypeDef hopamp[3];

static inline void opampInit() {
  static OPAMP_TypeDef* const inst[3] = {OPAMP1, OPAMP2, OPAMP3};
  pinAnalog(GPIOA, 1); pinAnalog(GPIOA, 2); pinAnalog(GPIOA, 3);
  pinAnalog(GPIOA, 5); pinAnalog(GPIOA, 6); pinAnalog(GPIOA, 7);
  pinAnalog(GPIOB, 0); pinAnalog(GPIOB, 1); pinAnalog(GPIOB, 2);
  for (int i = 0; i < 3; i++) {
    hopamp[i].Instance = inst[i];
    hopamp[i].Init.PowerMode = OPAMP_POWERMODE_HIGHSPEED;
    hopamp[i].Init.Mode = OPAMP_PGA_MODE;
    hopamp[i].Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
    hopamp[i].Init.InternalOutput = DISABLE;
    hopamp[i].Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
    hopamp[i].Init.PgaConnect = OPAMP_PGA_CONNECT_INVERTINGINPUT_IO0_BIAS;
    hopamp[i].Init.PgaGain = OPAMP_PGA_GAIN_16_OR_MINUS_15;
    hopamp[i].Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
    HAL_OPAMP_Init(&hopamp[i]);
    HAL_OPAMP_Start(&hopamp[i]);
  }
}

// ---- ADCs ----
// ADC1 injected: OP1 (phase U), OP3 (phase W), VBUS, NTC
// ADC2 injected: OP2 (phase V), BEMF U, BEMF V, BEMF W

static inline void adcStart(ADC_TypeDef* adc, uint32_t jsqr) {
  adc->CR = 0;  // leave deep power down
  adc->CR = ADC_CR_ADVREGEN;
  delayMicroseconds(50);
  adc->CR |= ADC_CR_ADCAL;
  while (adc->CR & ADC_CR_ADCAL) {}
  delayMicroseconds(5);
  adc->ISR = ADC_ISR_ADRDY;
  adc->CR |= ADC_CR_ADEN;
  while (!(adc->ISR & ADC_ISR_ADRDY)) {}
  adc->CFGR = ADC_CFGR_JQDIS;  // 12 bit, right aligned, no injected queue
  adc->JSQR = jsqr | (8u << ADC_JSQR_JEXTSEL_Pos) | ADC_JSQR_JEXTEN_0;  // TIM1 TRGO2, rising
  adc->CR |= ADC_CR_JADSTART;
}

static inline void adcInit() {
  __HAL_RCC_ADC12_CLK_ENABLE();
  pinAnalog(GPIOA, 0);   // VBUS
  pinAnalog(GPIOB, 14);  // NTC
  pinAnalog(GPIOA, 4);   // BEMF U
  pinAnalog(GPIOC, 4);   // BEMF V
  pinAnalog(GPIOB, 11);  // BEMF W
  ADC12_COMMON->CCR = ADC_CCR_CKMODE;  // HCLK / 4 = 42.5 MHz, synchronous to the timer

  // currents 12.5 cycles (0.29 us), the dividers 24.5 cycles
  ADC1->SMPR1 = (2u << ADC_SMPR1_SMP3_Pos) | (3u << ADC_SMPR1_SMP1_Pos) | (3u << ADC_SMPR1_SMP5_Pos);
  ADC1->SMPR2 = 2u << ADC_SMPR2_SMP12_Pos;
  ADC2->SMPR1 = (2u << ADC_SMPR1_SMP3_Pos) | (3u << ADC_SMPR1_SMP5_Pos);
  ADC2->SMPR2 = (3u << ADC_SMPR2_SMP17_Pos) | (3u << ADC_SMPR2_SMP14_Pos);

  adcStart(ADC1, 3u | (3u << ADC_JSQR_JSQ1_Pos) | (12u << ADC_JSQR_JSQ2_Pos) |
                     (1u << ADC_JSQR_JSQ3_Pos) | (5u << ADC_JSQR_JSQ4_Pos));
  adcStart(ADC2, 3u | (3u << ADC_JSQR_JSQ1_Pos) | (17u << ADC_JSQR_JSQ2_Pos) |
                     (5u << ADC_JSQR_JSQ3_Pos) | (14u << ADC_JSQR_JSQ4_Pos));
  ADC1->IER = ADC_IER_JEOSIE;
  HAL_NVIC_SetPriority(ADC1_2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
}

// ---- BEMF dividers: PB5 low switches them in ----

static inline void bemfDivider(bool on) {
  GPIO_InitTypeDef g = {};
  g.Pin = GPIO_PIN_5;
  g.Mode = on ? GPIO_MODE_OUTPUT_PP : GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
  HAL_GPIO_Init(GPIOB, &g);
}

// ---- CORDIC: sin/cos of a binary angle (2^32 = one turn) ----

static inline void cordicInit() {
  __HAL_RCC_CORDIC_CLK_ENABLE();
  CORDIC->CSR = (5u << CORDIC_CSR_PRECISION_Pos) | CORDIC_CSR_NRES;  // cosine, 20 iterations
}

HOT void sincos32(uint32_t angle, float& s, float& c) {
  CORDIC->WDATA = angle;
  c = (int32_t)CORDIC->RDATA * (1.0f / 2147483648.0f);
  s = (int32_t)CORDIC->RDATA * (1.0f / 2147483648.0f);
}

HOT float sqrtFast(float x) {
  float r;
  __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
  return r;
}

// ---- cycle counter for interrupt timing ----

// 170 MHz in boost range needs 4 wait states (the core sets 8)
static inline void flashSpeed() {
  MODIFY_REG(FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN);
}

static inline void cycleCounterInit() {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

// ---- independent watchdog: a stuck main loop resets the board (gates go low) ----

static inline void watchdogInit() {
  IWDG->KR = 0xCCCC;
  IWDG->KR = 0x5555;
  IWDG->PR = 0;      // 32 kHz / 4
  IWDG->RLR = 800;   // 100 ms
  while (IWDG->SR) {}
  IWDG->KR = 0xAAAA;
}

static inline void watchdogFeed() { IWDG->KR = 0xAAAA; }
