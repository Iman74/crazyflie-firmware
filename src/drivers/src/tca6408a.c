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
 * tca6408a.c: TI TCA6408A 8-bit I2C GPIO expander driver
 */

#include "tca6408a.h"
#include "i2cdev.h"

/* Register map — prefixed to avoid collision with nRF24L01reg.h macros */
enum {
  TCA_REG_INPUT    = 0x00,
  TCA_REG_OUTPUT   = 0x01,
  TCA_REG_POLARITY = 0x02,
  TCA_REG_CONFIG   = 0x03,
};

static bool writeReg(Tca6408aDriver *dev, uint8_t reg, uint8_t val)
{
  return i2cdevWriteReg8(dev->i2cPort, dev->addr, reg, 1, &val);
}

static bool readReg(Tca6408aDriver *dev, uint8_t reg, uint8_t *val)
{
  return i2cdevReadReg8(dev->i2cPort, dev->addr, reg, 1, val);
}

bool tca6408aInit(Tca6408aDriver *dev, I2C_Dev *i2cPort, uint8_t addr, uint8_t inputMask)
{
  dev->i2cPort     = i2cPort;
  dev->addr        = addr;
  dev->outputCache = 0x00;

  /* Drive all outputs low */
  if (!writeReg(dev, TCA_REG_OUTPUT, 0x00)) return false;
  /* No polarity inversion */
  if (!writeReg(dev, TCA_REG_POLARITY, 0x00)) return false;
  /* Set pin directions */
  if (!writeReg(dev, TCA_REG_CONFIG, inputMask)) return false;

  return true;
}

bool tca6408aSetPin(Tca6408aDriver *dev, uint8_t pin, bool state)
{
  if (state) {
    dev->outputCache |=  (uint8_t)(1u << pin);
  } else {
    dev->outputCache &= (uint8_t)~(1u << pin);
  }
  return writeReg(dev, TCA_REG_OUTPUT, dev->outputCache);
}

bool tca6408aGetPin(Tca6408aDriver *dev, uint8_t pin, bool *state)
{
  uint8_t val;
  if (!readReg(dev, TCA_REG_INPUT, &val)) return false;
  *state = (val & (1u << pin)) != 0;
  return true;
}

bool tca6408aWriteOutput(Tca6408aDriver *dev, uint8_t value)
{
  dev->outputCache = value;
  return writeReg(dev, TCA_REG_OUTPUT, value);
}

bool tca6408aReadInput(Tca6408aDriver *dev, uint8_t *value)
{
  return readReg(dev, TCA_REG_INPUT, value);
}
