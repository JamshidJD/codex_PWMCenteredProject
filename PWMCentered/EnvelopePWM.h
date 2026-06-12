#pragma once 

#include <Arduino.h>
#include <HardwareTimer.h>

/*
  Envelope gate for the existing TIM1 PWM.

  This does not change frequency or duty cycle. It only enables/disables both
  PWM outputs together for an ON cycle count and OFF cycle count, while TIM1
  keeps running. Envelope transitions happen only on TIM1 update events, so PWM
  packets are not cut halfway through.
  Since PA8 and PA9 are gated together, their existing non-overlap relationship
  is preserved.
*/
namespace EnvelopePWM {

static uint32_t g_onCycles = 1;
static uint32_t g_offCycles = 100;
static uint32_t g_cyclesRemaining = 0;
static bool g_gateOn = false;
static bool g_enabled = false;
static HardwareTimer g_envelopeTimer(TIM2);

static inline void OnEnvelopeTick();

static inline void ConfigureOutputPins() {
  RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;

  // PA8 = TIM1_CH1, alternate-function push-pull, 50 MHz.
  GPIOA->CRH &= ~(0x0FU << 0);
  GPIOA->CRH |= (0x0BU << 0);

#if USE_PA9_FOR_PULSE2
  // PA9 = TIM1_CH2, alternate-function push-pull, 50 MHz.
  GPIOA->CRH &= ~(0x0FU << 4);
  GPIOA->CRH |= (0x0BU << 4);
#else
  // PB13 = TIM1_CH1N, alternate-function push-pull, 50 MHz.
  GPIOB->CRH &= ~(0x0FU << 20);
  GPIOB->CRH |= (0x0BU << 20);
#endif
}

static inline void ConfigureTimerOutputs() {
  TIM1->CCMR1 &= ~(TIM_CCMR1_OC1M |
                   TIM_CCMR1_OC2M |
                   TIM_CCMR1_OC1PE |
                   TIM_CCMR1_OC2PE);

  TIM1->CCMR1 |= TIM_CCMR1_OC1M_2 |
                 TIM_CCMR1_OC1M_1 |
                 TIM_CCMR1_OC1PE |
                 TIM_CCMR1_OC2M_2 |
                 TIM_CCMR1_OC2M_1 |
                 TIM_CCMR1_OC2PE;

#if USE_PA9_FOR_PULSE2
  TIM1->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC2P);
  TIM1->CCER |= TIM_CCER_CC2P;
#else
  TIM1->CCER &= ~(TIM_CCER_CC1P | TIM_CCER_CC1NP);
#endif
}

static inline void GateOn() {
  ConfigureOutputPins();
  ConfigureTimerOutputs();

#if USE_PA9_FOR_PULSE2
  TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;
#else
  TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE;
#endif
  TIM1->BDTR |= TIM_BDTR_MOE;
  g_gateOn = true;
}

static inline void GateOff() {
#if USE_PA9_FOR_PULSE2
  TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
#else
  TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE);
#endif
  TIM1->BDTR &= ~TIM_BDTR_MOE;

  // Drive both envelope outputs low while the envelope is OFF.
  GPIOA->BRR = (1U << 8);
  GPIOA->CRH &= ~(0x0FU << 0);
  GPIOA->CRH |= (0x03U << 0);

#if USE_PA9_FOR_PULSE2
  GPIOA->BRR = (1U << 9);
  GPIOA->CRH &= ~(0x0FU << 4);
  GPIOA->CRH |= (0x03U << 4);
#else
  GPIOB->BRR = (1U << 13);
  GPIOB->CRH &= ~(0x0FU << 20);
  GPIOB->CRH |= (0x03U << 20);
#endif

  g_gateOn = false;
}

static inline void SetTiming(uint32_t onCycles, uint32_t offCycles) {
  g_onCycles = (onCycles == 0) ? 1 : onCycles;
  g_offCycles = offCycles;
}

static inline void Start(uint32_t onCycles, uint32_t offCycles) {
  SetTiming(onCycles, offCycles);

  if (g_enabled) {
    return;
  }

  g_enabled = true;
  g_cyclesRemaining = g_onCycles - 1;
  GateOn();

  g_envelopeTimer.pause();
  g_envelopeTimer.setOverflow(g_frequencyHz, HERTZ_FORMAT);
  g_envelopeTimer.attachInterrupt(OnEnvelopeTick);
  g_envelopeTimer.refresh();
  g_envelopeTimer.resume();
}

static inline void Restart(uint32_t onCycles, uint32_t offCycles) {
  SetTiming(onCycles, offCycles);
  g_enabled = true;
  g_cyclesRemaining = g_onCycles - 1;
  GateOn();

  g_envelopeTimer.pause();
  g_envelopeTimer.setOverflow(g_frequencyHz, HERTZ_FORMAT);
  g_envelopeTimer.attachInterrupt(OnEnvelopeTick);
  g_envelopeTimer.refresh();
  g_envelopeTimer.resume();
}

static inline void Stop() {
  g_enabled = false;
  g_cyclesRemaining = 0;
  g_envelopeTimer.pause();
  GateOff();
}

static inline void Update() {
  // Envelope timing is handled by TIM2 interrupt after Start()/Restart().
  // Kept as a no-op so older loop code can call it harmlessly.
}

static inline void OnEnvelopeTick() {
  if (!g_enabled) {
    return;
  }

  if (g_cyclesRemaining > 0) {
    g_cyclesRemaining--;
    return;
  }

  if (g_gateOn) {
    GateOff();
    g_cyclesRemaining = (g_offCycles == 0) ? 0 : (g_offCycles - 1);
  } else {
    GateOn();
    g_cyclesRemaining = g_onCycles - 1;
  }
}

}
