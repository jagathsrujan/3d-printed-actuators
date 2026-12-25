#pragma once

/**
 * Native STM32G431 TIM4 Hardware Quadrature Encoder Driver for ST B-G431B-ESC1.
 *
 * Features:
 *   1. Directly configures PB6 (J8.1 A+/H1 = TIM4_CH1) and PB7 (J8.2 B+/H2 =
 *      TIM4_CH2) on GPIO_AF2_TIM4 with hardware digital glitch filtering
 *      (IC1Filter = IC2Filter = 6) to reject 25 kHz 40A bridge switching noise.
 *      (Fixes STM32HWEncoder's NULL-handle crash caused by commented-out PB6/PB7
 *      entries in PeripheralPins_B_G431B_ESC1.c.)
 *   2. Attaches rising-edge EXTI interrupt on PB8 (J8.3 Z+/H3) to count MT6701
 *      Z-index pulses and latch TIM4->CNT at each index crossing for bench
 *      index-integrity verification and optional index zero-capture.
 */

#include <Arduino.h>
#include <SimpleFOC.h>
#include <cstdint>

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

    // Configure PB8 (J8.3 Z+/H3) rising-edge capture for MT6701 Z-index diagnostics
    pinMode(A_ENCODER_Z, INPUT);
    active_instance_ = this;
    index_pulse_count_ = 0u;
    last_index_cnt_ = 0u;
    index_seen_ = false;
    zero_on_next_index_ = false;
    attachInterrupt(digitalPinToInterrupt(A_ENCODER_Z), &B_G431_TIM4_Encoder::onIndexIsr, RISING);

    initialized_ = true;
    Sensor::init();
  }

  bool isInitialized() const { return initialized_; }
  uint32_t getRawCount() const { return initialized_ ? static_cast<uint32_t>(TIM4->CNT) : 0u; }
  bool readIndexPin() const { return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_8) == GPIO_PIN_SET; }

  uint32_t getIndexCount() const { return index_pulse_count_; }
  bool hasSeenIndex() const { return index_seen_; }
  uint32_t getLastIndexRawCount() const { return last_index_cnt_; }

  void resetIndexStats() {
    noInterrupts();
    index_pulse_count_ = 0u;
    last_index_cnt_ = 0u;
    index_seen_ = false;
    zero_on_next_index_ = false;
    interrupts();
  }

  /**
   * Arm a one-shot hardware zero capture: the next PB8 Z-index rising edge will
   * atomically latch the current TIM4->CNT and reset TIM4->CNT to 0.
   */
  void armOneShotIndexZero() {
    noInterrupts();
    zero_on_next_index_ = true;
    interrupts();
  }

  bool isIndexZeroPending() const { return zero_on_next_index_; }

 protected:
  float getSensorAngle() override {
    if (!initialized_) {
      return 0.0f;
    }
    return _2PI * static_cast<float>(TIM4->CNT) / static_cast<float>(cpr_);
  }

 private:
  static void onIndexIsr() {
    B_G431_TIM4_Encoder* self = active_instance_;
    if (self == nullptr || !self->initialized_) {
      return;
    }
    self->last_index_cnt_ = static_cast<uint32_t>(TIM4->CNT);
    self->index_pulse_count_ = self->index_pulse_count_ + 1u;
    self->index_seen_ = true;
    if (self->zero_on_next_index_) {
      TIM4->CNT = 0u;
      self->zero_on_next_index_ = false;
    }
  }

  static B_G431_TIM4_Encoder* active_instance_;

  uint32_t cpr_;
  uint32_t ic_filter_;
  bool initialized_ = false;
  volatile uint32_t index_pulse_count_ = 0u;
  volatile uint32_t last_index_cnt_ = 0u;
  volatile bool index_seen_ = false;
  volatile bool zero_on_next_index_ = false;
  TIM_HandleTypeDef htim4_ = {};
};

inline B_G431_TIM4_Encoder* B_G431_TIM4_Encoder::active_instance_ = nullptr;
