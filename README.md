# PWMCentered

Arduino/STM32F103 project for generating center-aligned PWM pulse trains on TIM1.

## Project Layout

- `PWMCentered/PWMCentered.ino` - main Arduino sketch.
- `PWMCentered/EnvelopePWM.h` - envelope gating helper for PWM output bursts.
- `PWMCentered/PWMTimerSettings.h` - timer/PWM settings helper code.

## Target

This code directly configures STM32F103 TIM1 registers. It is intended for Arduino-compatible STM32F103 boards.

Default outputs:

- PA8: TIM1_CH1
- PA9: TIM1_CH2

PB13 / TIM1_CH1N support is present behind the `USE_PA9_FOR_PULSE2` option.
