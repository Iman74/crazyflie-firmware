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
 * tca6408a.h: TI TCA6408A 8-bit I2C GPIO expander driver
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "i2cdev.h"

#define TCA6408A_DEFAULT_ADDR  0x20u  /* A0=A1=0 */
#define TCA6408A_ALT_ADDR      0x21u  /* A0=1 */

typedef struct {
  I2C_Dev *i2cPort;
  uint8_t  addr;
  uint8_t  outputCache;  /* mirrors OUTPUT register to avoid read-modify-write on every set */
} Tca6408aDriver;

/**
 * Initialize driver state and configure the device.
 * @param inputMask  Bitmask of pins to set as inputs (1=input, 0=output).
 * @return true on success.
 */
bool tca6408aInit(Tca6408aDriver *dev, I2C_Dev *i2cPort, uint8_t addr, uint8_t inputMask);

/** Set a single output pin high or low. Pin 0-7. */
bool tca6408aSetPin(Tca6408aDriver *dev, uint8_t pin, bool state);

/** Read a single input pin. Pin 0-7. */
bool tca6408aGetPin(Tca6408aDriver *dev, uint8_t pin, bool *state);

/** Write all 8 output bits at once. */
bool tca6408aWriteOutput(Tca6408aDriver *dev, uint8_t value);

/** Read all 8 input bits. */
bool tca6408aReadInput(Tca6408aDriver *dev, uint8_t *value);
