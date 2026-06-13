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
 * vl53l5cx_platform.h: Crazyflie platform layer for the ST VL53L5CX ULD.
 *
 * In this ULD version, VL53L5CX_Configuration.platform is a plain uint8_t
 * holding the 8-bit I2C wire address (e.g. 0x52). Platform functions receive
 * uint8_t *dev pointing to that byte; shift right by 1 for the 7-bit address
 * used by Crazyflie's i2cdev API.
 *
 * Both sensors share I2C1_DEV (the only I2C bus exposed on the deck connector).
 */

#pragma once

#include <stdint.h>
#include <string.h>

/* ---- ST ULD output field selection ------------------------------------ */

#define VL53L5CX_NB_TARGET_PER_ZONE        1U

#define VL53L5CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L5CX_DISABLE_NB_SPADS_ENABLED
#define VL53L5CX_DISABLE_AMBIENT_DMAX
#define VL53L5CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L5CX_DISABLE_RANGE_SIGMA_MM
/* distance_mm, nb_target_detected, target_status remain enabled */

/* ---- Platform function declarations (signatures match ULD call sites) - */

uint8_t RdByte(uint8_t *dev, uint16_t reg, uint8_t *p_value);
uint8_t WrByte(uint8_t *dev, uint16_t reg, uint8_t value);
uint8_t RdMulti(uint8_t *dev, uint16_t reg, uint8_t *p_values, uint32_t size);
uint8_t WrMulti(uint8_t *dev, uint16_t reg, uint8_t *p_values, uint32_t size);
void    SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t WaitMs(uint8_t *dev, uint32_t time_ms);
