#pragma once

/**
 * Native STM32G431 TIM4 Hardware Quadrature Encoder Driver for ST B-G431B-ESC1.
 *
 * Why this replaces SimpleFOCDrivers' STM32HWEncoder on B-G431B-ESC1:
 *   1. In Arduino_Core_STM32's PeripheralPins_B_G431B_ESC1.c, PB_6/PB_7/PB_8 are
 *      commented out in PinMap_TIM[], causing STM32HWEncoder::init() to fail
 *      silently with a NULL timer handle and HardFault on the first read.
 *   2. Configures PB6 (J8.1 A+/H1 = TIM4_CH1) and PB7 (J8.2 B+/H2 = TIM4_CH2)
 *      explicitly on GPIO_AF2_TIM4 with hardware digital glitch filtering
 *      (IC1Filter = IC2Filter = 6) to reject 25 kHz 40A bridge switching noise.
 *   3. Calls HAL_TIM_Encoder_Start(&htim4_, TIM_CHANNEL_ALL) and seeds base
 *      Sensor::init() state cleanly.
 */

#include <Arduino.h>
#include <SimpleFOC.h>

class B_G431_TIM4_Encoder : public Sensor {
 public:
  explicit B_G431_TIM4_Encoder(uint32_t ppr = 1024u, uint32_t ic_filter = 6u)
      : cpr_(ppr * 4u), ic_filter_(ic_filter & 0x0Fu) {}

  void init() override {
    if (cpr_ < 4u || cpr_ > 65536u) {
      initialized_ = false;
      return;
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    // MB1419 Sheet 6: PB6 (A+/H1) and PB7 (B+/H2) already have external 10 kOhm
    // pull-ups (R71/R72) to +3.3V, 1.8 kOhm series resistors (R74/R75), 10 pF
    // filter caps (C67/C68), and BAT30KFILM clamp diodes (D17/D18).
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOB, &gpio);

    // Optional Z index input on PB8 (J8.3 Z+/H3) for diagnostics
    GPIO_InitTypeDef gpio_z = {};
    gpio_z.Pin = GPIO_PIN_8;
    gpio_z.Mode = GPIO_MODE_INPUT;
    gpio_z.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio_z);

    htim4_.Instance = TIM4;
    htim4_.Init.Prescaler = 0u;
    htim4_.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim4_.Init.Period = cpr_ - 1u;
    htim4_.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim4_.Init.RepetitionCounter = 0u;
    htim4_.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    TIM_Encoder_InitTypeDef enc = {};
    enc.EncoderMode = TIM_ENCODERMODE_TI12;
    enc.IC1Polarity = TIM_ICPOLARITY_RISING;
    enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC1Prescaler = TIM_ICPSC_DIV1;
    enc.IC1Filter = ic_filter_;
    enc.IC2Polarity = TIM_ICPOLARITY_RISING;
    enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    enc.IC2Prescaler = TIM_ICPSC_DIV1;
    enc.IC2Filter = ic_filter_;

    if (HAL_TIM_Encoder_Init(&htim4_, &enc) != HAL_OK) {
      initialized_ = false;
      return;
    }

    __HAL_TIM_SET_COUNTER(&htim4_, 0u);

    if (HAL_TIM_Encoder_Start(&htim4_, TIM_CHANNEL_ALL) != HAL_OK) {
      initialized_ = false;
      return;
    }

    initialized_ = true;
    Sensor::init();
  }

  bool isInitialized() const { return initialized_; }
  uint32_t getRawCount() const { return initialized_ ? static_cast<uint32_t>(TIM4->CNT) : 0u; }
  bool readIndexPin() const { return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8) == GPIO_PIN_SET; }

 protected:
  float getSensorAngle() override {
    if (!initialized_) {
      return 0.0f;
    }
    return _2PI * static_cast<float>(TIM4->CNT) / static_cast<float>(cpr_);
  }

 private:
  uint32_t cpr_;
  uint32_t ic_filter_;
  bool initialized_ = false;
  TIM_HandleTypeDef htim4_ = {};
};
