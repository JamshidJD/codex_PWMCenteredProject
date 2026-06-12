/*
  STM32F103 / Arduino IDE sketch

  Outputs:
    Pulse 1: PA8  - TIM1_CH1
    Pulse 2: PA9  - TIM1_CH2 by default

  Optional hardware-complementary output:
    PB13 can be used as TIM1_CH1N on many STM32F103 boards, but its pulse is
    the exact complement of PA8. The code below uses PA9 by default because it
    allows Pulse 2 to be centered inside Pulse 1's off-time with the same ON
    percentage requested by SetPreciseDutyCycle().

  Timer mode:
    TIM1 runs in center-aligned PWM mode. The counter counts 0 -> ARR -> 0, so
    the PWM period is 2 * ARR timer ticks.
*/

#include <Arduino.h>
#include "EnvelopePWM.h"
#if !defined(STM32F1xx) && !defined(STM32F103xB) && !defined(STM32F103xE)
#warning "This sketch directly uses STM32F1 TIM1 registers and is intended for STM32F103 boards."
#endif

#define USE_PA9_FOR_PULSE2 1
/*
  TIM1 clock used for frequency calculation.
  Your measured output showed 30 kHz requested -> about 26.7 kHz actual, which
  means the board is most likely running TIM1 at 64 MHz, not 72 MHz.
  Most Arduino STM32F103 cores define F_CPU correctly for the selected board
  clock. If your core does not, uncomment TIMER1_CLOCK_OVERRIDE_HZ and set it
  to the measured/known TIM1 clock.
*/
#define TIMER1_CLOCK_OVERRIDE_HZ 64000000UL
#if defined(TIMER1_CLOCK_OVERRIDE_HZ)
static const uint32_t TIMER_CLOCK_HZ = TIMER1_CLOCK_OVERRIDE_HZ;
#elif defined(F_CPU)
static const uint32_t TIMER_CLOCK_HZ = F_CPU;
#else
static const uint32_t TIMER_CLOCK_HZ = 72000000UL;
#endif

//static volatile uint32_t g_frequencyHz = 30000UL;
static volatile float g_dutyPercent = 0.0f;
static volatile uint16_t g_arr = 1200;


static uint16_t clampCompare(float value) {
  if (value < 1.0f) {
    return 1;
  }

  const float maxCompare = (float)g_arr - 1.0f;
  if (value > maxCompare) {
    return (uint16_t)maxCompare;
  }

  return (uint16_t)(value + 0.5f);
}

static void configurePulsePinsLowGpio() {
  RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;

  // Keep PWM pins as normal GPIO outputs driven low until PWM is started.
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
}

static void configurePulsePinsAf() {
  RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;

  GPIOA->BRR = (1U << 8);
  GPIOA->CRH &= ~(0x0FU << 0);
  GPIOA->CRH |= (0x0BU << 0);

#if USE_PA9_FOR_PULSE2
  GPIOA->BRR = (1U << 9);
  GPIOA->CRH &= ~(0x0FU << 4);
  GPIOA->CRH |= (0x0BU << 4);
#else
  GPIOB->BRR = (1U << 13);
  GPIOB->CRH &= ~(0x0FU << 20);
  GPIOB->CRH |= (0x0BU << 20);
#endif
}

static void configureTimer1Base() {
  RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN | RCC_APB2ENR_TIM1EN;

  TIM1->CR1 = 0;
  TIM1->CR2 = 0;
  TIM1->SMCR = 0;
  TIM1->DIER = 0;
  TIM1->CCER = 0;

  TIM1->PSC = 0;

  // Center-aligned mode 1: counter counts up and down around the center.
  TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE;

  // PWM mode 1 on CH1 and CH2, with preload enabled.
  TIM1->CCMR1 =
    TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;

  TIM1->CCER = 0;

  TIM1->BDTR = 0;
  TIM1->EGR = TIM_EGR_UG;
}
bool isPWMON = false;
void StartPWM() {
  if (isPWMON) {
    return;
  }
  isPWMON = true;
  noInterrupts();

  configurePulsePinsAf();

#if USE_PA9_FOR_PULSE2
  TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E;
#else
  TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE;
#endif

  TIM1->EGR = TIM_EGR_UG;
  TIM1->BDTR |= TIM_BDTR_MOE;
  TIM1->CR1 |= TIM_CR1_CEN;

  interrupts();  
}

void StopPWM() {
  EnvelopePWM::Stop();
  isNoload = false;
  noInterrupts();

#if USE_PA9_FOR_PULSE2
  TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
#else
  TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE);
#endif

  TIM1->BDTR &= ~TIM_BDTR_MOE;
  TIM1->CR1 &= ~TIM_CR1_CEN;

  // Return the PWM pins to normal push-pull GPIO outputs and drive them low.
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

  interrupts();
  isPWMON = false;
}

void SetFrequency(uint32_t frequencyHz) {
  if (frequencyHz < 1UL) {
    frequencyHz = 1UL;
  }

  uint32_t arr = TIMER_CLOCK_HZ / (2UL * frequencyHz);
  if (arr < 2UL) {
    arr = 2UL;
  }
  if (arr > 65535UL) {
    arr = 65535UL;
  }

  noInterrupts();
  //g_frequencyHz = frequencyHz;
  g_arr = (uint16_t)arr;
  TIM1->ARR = g_arr;
  interrupts();

  SetPreciseDutyCycle(g_dutyPercent, false);
}

void SetPreciseDutyCycle(float dutyPercent, bool isEnable) {
  if (dutyPercent < MIN_DUTY_CYCLE) {
    dutyPercent = MIN_DUTY_CYCLE;
  }
  if (dutyPercent > MaxDutyCycleAllowed) {
    dutyPercent = MaxDutyCycleAllowed;
  }

  noInterrupts();
  g_dutyPercent = dutyPercent;

  const float dutyTicks = ((float)g_arr * dutyPercent) / 100.0f;

  /*
    CH1 PWM mode 1 is high for CNT < CCR1 on both the up-count and down-count.
    That naturally creates one center-aligned pulse around CNT = 0.

    CH2 is configured active-low by inverting its output polarity. With
    CCR2 = ARR - dutyTicks, it becomes high only near CNT = ARR, exactly in the
    middle of CH1's off-time.
  */
  TIM1->CCR1 = clampCompare(dutyTicks);

#if USE_PA9_FOR_PULSE2
  TIM1->CCR2 = clampCompare((float)g_arr - dutyTicks);
  TIM1->CCER |= TIM_CCER_CC2P;
#else
  TIM1->CCR1 = clampCompare(dutyTicks);
  TIM1->CCER &= ~TIM_CCER_CC1NP;
#endif

  if (!isPWMON) {
    TIM1->EGR = TIM_EGR_UG;
  }
  interrupts();

  if (isEnable && !isPWMON) {
    StartPWM();
  } else if (!isEnable) {
    StopPWM();	
  }
}
/*
void setup() {
  configurePulsePins();
  configureTimer1Base();

  SetFrequency(30000UL);
  SetPreciseDutyCycle(22.2f);
  StartPWM();
}

void loop() {
  StartPWM();
  SetPreciseDutyCycle(12.2f);
  delay(2000);
  SetPreciseDutyCycle(45.2f);
  delay(2000);
  SetPreciseDutyCycle(75.2f);
  delay(2000);
  StopPWM();
  delay(2000);
  // Timer hardware keeps generating both pulse trains. Nothing is needed here.
}
*/


/*

#define ForceON PC0

void setup() {
  pinMode(ForceON, INPUT_PULLUP);
  configurePulsePins();
  configureTimer1Base();

  SetFrequency(25000UL);
  StopPWM();
  //  SetPreciseDutyCycle(22.2f, true);
  //  StartPWM();
}
#include "EnvelopePWM.h"
void loop() {
  if(HasEnvelope)
  {
    //Keeping the PWM on but making an Envelope for the  
  }
  if (digitalRead(ForceON) == LOW) {
    SetPreciseDutyCycle(1.0f, true);
    EnvelopePWM::Start(10, 500);
    EnvelopePWM::Update();
  } else
  {
    EnvelopePWM::Stop();
    StopPWM();
  }
  //delay(1);
}

*/
