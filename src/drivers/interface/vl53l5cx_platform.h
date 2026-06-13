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
 * vl53l5cx_platform.h: Crazyflie platform layer for the ST VL53L5CX ULD.
 *
 * Replaces the vendor ToFplatform.h. The VL53L5CX_Platform struct is
 * extended to carry the Crazyflie I2C bus pointer so the driver is not
 * hardcoded to I2C1_DEV and can support multiple sensors on different buses.
 */

#pragma once

#include <stdint.h>
#include <string.h>
#include "i2cdev.h"

/* ---- ST ULD output field selection ------------------------------------ */

/* Keep only the fields the obstacle avoidance algorithm actually needs.
 * Disabling unused fields reduces I2C payload per frame. */
#define VL53L5CX_NB_TARGET_PER_ZONE        1U

#define VL53L5CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_AMBIENT_DMAX
#define VL53L5CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L5CX_DISABLE_RANGE_SIGMA_MM
/* distance_mm, nb_target_detected, target_status remain enabled */

/* ---- Platform device descriptor --------------------------------------- */

/* NOTE: VL53L5CX_Platform MUST be the first member of VL53L5CX_Configuration
 * because the ST ULD casts Configuration* to uint8_t* to pass to platform
 * functions. We keep address as the first field for ABI compatibility. */
typedef struct {
  uint16_t  address;   /* 8-bit I2C address (e.g. 0x52). Shifted >>1 in HAL. */
  I2C_Dev  *i2cPort;   /* Crazyflie I2C peripheral (e.g. I2C1_DEV)           */
} VL53L5CX_Platform;

/* ---- Platform function declarations (required by ST ULD) -------------- */

uint8_t RdByte(VL53L5CX_Platform *p_platform, uint16_t reg, uint8_t *p_value);
uint8_t WrByte(VL53L5CX_Platform *p_platform, uint16_t reg, uint8_t value);
uint8_t RdMulti(VL53L5CX_Platform *p_platform, uint16_t reg, uint8_t *p_values, uint32_t size);
uint8_t WrMulti(VL53L5CX_Platform *p_platform, uint16_t reg, uint8_t *p_values, uint32_t size);
void    SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t WaitMs(VL53L5CX_Platform *p_platform, uint32_t time_ms);
