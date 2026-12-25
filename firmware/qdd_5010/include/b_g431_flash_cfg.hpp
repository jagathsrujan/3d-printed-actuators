#pragma once

/**
 * Persistent STM32G431CB Internal Flash Calibration Store for ST B-G431B-ESC1.
 *
 * Uses the last 2 KB Flash page of Bank 1 (Page 63: 0x0801F800 - 0x0801FFFF)
 * on the 128 KB STM32G431CB MCU. Programs 64-bit aligned doublewords using
 * HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, ...) with IEEE CRC-32
 * integrity verification via qdd::serialize_calibration / deserialize_calibration.
 *
 * SAFETY: On single-bank STM32G431CB, CPU instruction fetch stalls (~22 ms)
 * during page erase. Always call motor.disable() (Hi-Z bridge) before invoking
 * saveCalibration() or eraseCalibration().
 */

#include <Arduino.h>
#include <cstdint>
#include <cstring>

#include "mit_protocol.hpp"

namespace qdd_flash {

static constexpr uint32_t FLASH_CFG_PAGE_INDEX = 63u;
static constexpr uint32_t FLASH_CFG_ADDRESS = FLASH_BASE + (FLASH_CFG_PAGE_INDEX * FLASH_PAGE_SIZE);

static_assert(FLASH_CFG_ADDRESS == 0x0801F800UL,
              "Page 63 on 128 KB STM32G431CB must start at 0x0801F800");
static_assert((qdd::CALIBRATION_RECORD_SIZE % 8u) == 0u,
              "CalibrationRecord must be 64-bit doubleword aligned for STM32G4 Flash");

inline bool loadCalibration(qdd::CalibrationRecord& out) {
  uint8_t buf[qdd::CALIBRATION_RECORD_SIZE] = {};
  std::memcpy(buf, reinterpret_cast<const void*>(FLASH_CFG_ADDRESS), sizeof(buf));
  return qdd::deserialize_calibration(buf, out);
}

inline bool eraseCalibration() {
  if (HAL_FLASH_Unlock() != HAL_OK) {
    return false;
  }
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

  FLASH_EraseInitTypeDef erase = {};
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = FLASH_BANK_1;
  erase.Page = FLASH_CFG_PAGE_INDEX;
  erase.NbPages = 1u;

  uint32_t page_error = 0u;
  const HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &page_error);
  HAL_FLASH_Lock();
  return (status == HAL_OK) && (page_error == 0xFFFFFFFFu);
}

inline bool saveCalibration(const qdd::CalibrationRecord& rec) {
  uint8_t buf[qdd::CALIBRATION_RECORD_SIZE] = {};
  qdd::serialize_calibration(rec, buf);

  // Reject semantically invalid records before erasing Flash
  qdd::CalibrationRecord sanity = {};
  if (!qdd::deserialize_calibration(buf, sanity)) {
    return false;
  }

  if (HAL_FLASH_Unlock() != HAL_OK) {
    return false;
  }
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

  FLASH_EraseInitTypeDef erase = {};
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = FLASH_BANK_1;
  erase.Page = FLASH_CFG_PAGE_INDEX;
  erase.NbPages = 1u;

  uint32_t page_error = 0u;
  if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK || page_error != 0xFFFFFFFFu) {
    HAL_FLASH_Lock();
    return false;
  }

  bool ok = true;
  for (uint32_t offset = 0u; offset < qdd::CALIBRATION_RECORD_SIZE; offset += 8u) {
    uint64_t dword = 0u;
    std::memcpy(&dword, buf + offset, sizeof(dword));
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, FLASH_CFG_ADDRESS + offset, dword) != HAL_OK) {
      ok = false;
      break;
    }
  }

  HAL_FLASH_Lock();
  if (!ok) {
    return false;
  }

  // Read-back verification against CRC32
  qdd::CalibrationRecord verify = {};
  return loadCalibration(verify) && (verify.crc32 == sanity.crc32);
}

}  // namespace qdd_flash
