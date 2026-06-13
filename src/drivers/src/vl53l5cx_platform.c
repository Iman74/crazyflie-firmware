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
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 * vl53l5cx_platform.c: Crazyflie platform layer for the ST VL53L5CX ULD.
 *
 * I2C uses 16-bit register addressing (i2cdevRead16/Write16).
 * The ST address field is the 8-bit wire address; Crazyflie i2cdev expects
 * a 7-bit address, so we shift right by 1 on every transfer.
 */

#include "vl53l5cx_platform.h"
#include "i2cdev.h"
#include "FreeRTOS.h"
#include "task.h"

#define ADDR7(p)  ((uint8_t)((p)->address >> 1))

uint8_t RdByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t *p_value)
{
  return i2cdevRead16(p->i2cPort, ADDR7(p), reg, 1, p_value) ? 0 : 255;
}

uint8_t WrByte(VL53L5CX_Platform *p, uint16_t reg, uint8_t value)
{
  return i2cdevWrite16(p->i2cPort, ADDR7(p), reg, 1, &value) ? 0 : 255;
}

uint8_t RdMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *p_values, uint32_t size)
{
  return i2cdevRead16(p->i2cPort, ADDR7(p), reg, (uint16_t)size, p_values) ? 0 : 255;
}

uint8_t WrMulti(VL53L5CX_Platform *p, uint16_t reg, uint8_t *p_values, uint32_t size)
{
  return i2cdevWrite16(p->i2cPort, ADDR7(p), reg, (uint16_t)size, p_values) ? 0 : 255;
}

void SwapBuffer(uint8_t *buffer, uint16_t size)
{
  for (uint16_t i = 0; i < size; i += 4) {
    uint32_t tmp =
        ((uint32_t)buffer[i]   << 24) |
        ((uint32_t)buffer[i+1] << 16) |
        ((uint32_t)buffer[i+2] <<  8) |
        ((uint32_t)buffer[i+3]);
    __builtin_memcpy(&buffer[i], &tmp, 4);
  }
}

uint8_t WaitMs(VL53L5CX_Platform *p, uint32_t time_ms)
{
  (void)p;
  vTaskDelay(M2T(time_ms));
  return 0;
}
