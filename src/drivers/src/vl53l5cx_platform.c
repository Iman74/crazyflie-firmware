/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2024 Bitcraze AB
 *
 * vl53l5cx_platform.c: Crazyflie platform layer for the ST VL53L5CX ULD.
 *
 * dev points to VL53L5CX_Configuration.platform (a uint8_t holding the 8-bit
 * wire address). Shift right by 1 to get the 7-bit address for i2cdev.
 * Both sensors are on I2C1_DEV (the deck connector I2C bus).
 */

#include "vl53l5cx_platform.h"
#include "i2cdev.h"
#include "FreeRTOS.h"
#include "task.h"

#define ADDR7(dev)  ((uint8_t)((*dev) >> 1))

uint8_t RdByte(uint8_t *dev, uint16_t reg, uint8_t *p_value)
{
  return i2cdevRead16(I2C1_DEV, ADDR7(dev), reg, 1, p_value) ? 0u : 255u;
}

uint8_t WrByte(uint8_t *dev, uint16_t reg, uint8_t value)
{
  return i2cdevWrite16(I2C1_DEV, ADDR7(dev), reg, 1, &value) ? 0u : 255u;
}

uint8_t RdMulti(uint8_t *dev, uint16_t reg, uint8_t *p_values, uint32_t size)
{
  return i2cdevRead16(I2C1_DEV, ADDR7(dev), reg, (uint16_t)size, p_values) ? 0u : 255u;
}

uint8_t WrMulti(uint8_t *dev, uint16_t reg, uint8_t *p_values, uint32_t size)
{
  return i2cdevWrite16(I2C1_DEV, ADDR7(dev), reg, (uint16_t)size, p_values) ? 0u : 255u;
}

void SwapBuffer(uint8_t *buffer, uint16_t size)
{
  for (uint16_t i = 0; i < size; i += 4u) {
    uint32_t tmp =
        ((uint32_t)buffer[i]     << 24) |
        ((uint32_t)buffer[i + 1] << 16) |
        ((uint32_t)buffer[i + 2] <<  8) |
        ((uint32_t)buffer[i + 3]);
    __builtin_memcpy(&buffer[i], &tmp, 4);
  }
}

uint8_t WaitMs(uint8_t *dev, uint32_t time_ms)
{
  (void)dev;
  vTaskDelay(M2T(time_ms));
  return 0u;
}
