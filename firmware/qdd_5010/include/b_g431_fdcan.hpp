#pragma once

/**
 * Native STM32G431 FDCAN1 Classic 1 Mbps Driver for ST B-G431B-ESC1 (MB1419).
 *
 * Hardware mapping verified against MB1419 Sheet 2 & Sheet 4 + UM2516 Rev 4:
 *   - PA11: CAN_RX (GPIO_AF9_FDCAN1) -> TCAN330DCNT (U2) RXD
 *   - PB9:  CAN_TX (GPIO_AF9_FDCAN1) -> TCAN330DCNT (U2) TXD
 *   - PC11: A_CAN_SHDN -> TCAN330 SHDN (active-high shutdown; LOW = enabled)
 *   - PC14: A_CAN_TERM -> AS11P2TLRQ (U1) SEL (HIGH = 120 Ohm ON, LOW = Hi-Z)
 *
 * Clocking & 1 Mbps bit timing:
 *   - Explicitly routes FDCAN kernel clock to PCLK1 (170 MHz) because
 *     variant_B_G431B_ESC1.cpp boots on HSI PLL with HSE disabled.
 *   - Prescaler = 10 -> 17 MHz TQ clock -> 1 + 13 + 3 = 17 TQ/bit = 1.000 Mbps
 *   - Sample point = 14 / 17 = 82.35%, SJW = 3 TQ.
 *
 * IMPORTANT: Call init() AFTER SimpleFOC current_sense.init() because
 * b_g431_mcu.cpp invokes HAL_Init() inside _configureADCLowSide().
 */

#include <Arduino.h>
#include <cstdint>

class B_G431_FDCAN {
 public:
  bool init(uint8_t node_id, uint16_t master_id, bool enable_termination) {
    node_id_ = node_id;
    master_id_ = master_id & 0x7FFu;

    // Configure onboard CAN transceiver control pins first (keep in shutdown during init)
    pinMode(A_CAN_SHDN, OUTPUT);
    digitalWrite(A_CAN_SHDN, HIGH);

    pinMode(A_CAN_TERM, OUTPUT);
    digitalWrite(A_CAN_TERM, enable_termination ? HIGH : LOW);

    // Route FDCAN kernel clock to PCLK1 (170 MHz)
    RCC_PeriphCLKInitTypeDef periph_clk = {};
    periph_clk.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    periph_clk.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&periph_clk) != HAL_OK) {
      return false;
    }

    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Configure PA11 (CAN_RX) and PB9 (CAN_TX) on AF9
    GPIO_InitTypeDef gpio = {};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_FDCAN1;

    gpio.Pin = GPIO_PIN_11;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = GPIO_PIN_9;
    HAL_GPIO_Init(GPIOB, &gpio);

    // Classic CAN 1.000 Mbps @ 170 MHz PCLK1 (17 TQ/bit, 82.35% sample point)
    hfdcan_.Instance = FDCAN1;
    hfdcan_.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    hfdcan_.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan_.Init.Mode = FDCAN_MODE_NORMAL;
    hfdcan_.Init.AutoRetransmission = ENABLE;
    hfdcan_.Init.TransmitPause = DISABLE;
    hfdcan_.Init.ProtocolException = DISABLE;
    hfdcan_.Init.NominalPrescaler = 10u;
    hfdcan_.Init.NominalSyncJumpWidth = 3u;
    hfdcan_.Init.NominalTimeSeg1 = 13u;
    hfdcan_.Init.NominalTimeSeg2 = 3u;
    hfdcan_.Init.DataPrescaler = 1u;
    hfdcan_.Init.DataSyncJumpWidth = 1u;
    hfdcan_.Init.DataTimeSeg1 = 1u;
    hfdcan_.Init.DataTimeSeg2 = 1u;
    hfdcan_.Init.StdFiltersNbr = 1u;
    hfdcan_.Init.ExtFiltersNbr = 0u;
    hfdcan_.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;

    if (HAL_FDCAN_Init(&hfdcan_) != HAL_OK) {
      return false;
    }

    // Hardware standard-ID filter: accept only exact 11-bit node_id into RX FIFO0
    FDCAN_FilterTypeDef filter = {};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0u;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = static_cast<uint32_t>(node_id_) & 0x7FFu;
    filter.FilterID2 = 0x7FFu;
    if (HAL_FDCAN_ConfigFilter(&hfdcan_, &filter) != HAL_OK) {
      return false;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan_,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) {
      return false;
    }

    if (HAL_FDCAN_Start(&hfdcan_) != HAL_OK) {
      return false;
    }

    // Bring TCAN330 transceiver out of shutdown (SHDN LOW = normal TX/RX mode)
    digitalWrite(A_CAN_SHDN, LOW);
    initialized_ = true;
    return true;
  }

  bool isInitialized() const { return initialized_; }

  /**
   * Non-blocking poll of RX FIFO0. Returns true when an 8-byte standard data
   * frame matching node_id was copied into out_data[8].
   */
  bool pollRx(uint8_t out_data[8]) {
    if (!initialized_) {
      return false;
    }

    // Auto-recover from bus-off if a wiring glitch occurred
    if ((hfdcan_.Instance->PSR & FDCAN_PSR_BO) != 0u) {
      CLEAR_BIT(hfdcan_.Instance->CCCR, FDCAN_CCCR_INIT);
    }

    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan_, FDCAN_RX_FIFO0) == 0u) {
      return false;
    }

    FDCAN_RxHeaderTypeDef rx_header = {};
    uint8_t buf[8] = {};
    if (HAL_FDCAN_GetRxMessage(&hfdcan_, FDCAN_RX_FIFO0, &rx_header, buf) != HAL_OK) {
      return false;
    }

    if (rx_header.IdType != FDCAN_STANDARD_ID ||
        rx_header.RxFrameType != FDCAN_DATA_FRAME ||
        rx_header.DataLength != FDCAN_DLC_BYTES_8) {
      return false;
    }

    for (int i = 0; i < 8; ++i) {
      out_data[i] = buf[i];
    }
    return true;
  }

  bool sendMitFeedback(const uint8_t payload[6]) {
    if (!initialized_ || HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan_) == 0u) {
      return false;
    }
    FDCAN_TxHeaderTypeDef tx = {};
    tx.Identifier = master_id_;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_6;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker = 0u;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan_, &tx, const_cast<uint8_t*>(payload)) == HAL_OK;
  }

  bool sendDiagnosticFrame(const uint8_t payload[8]) {
    if (!initialized_ || HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan_) == 0u) {
      return false;
    }
    FDCAN_TxHeaderTypeDef tx = {};
    tx.Identifier = (0x100u + static_cast<uint32_t>(node_id_)) & 0x7FFu;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker = 0u;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan_, &tx, const_cast<uint8_t*>(payload)) == HAL_OK;
  }

 private:
  FDCAN_HandleTypeDef hfdcan_ = {};
  uint8_t node_id_ = 1u;
  uint16_t master_id_ = 0u;
  bool initialized_ = false;
};
