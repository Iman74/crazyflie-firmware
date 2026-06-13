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
 * matrix_tof_deck.c: Deck driver for the Matrix ToF board.
 *
 * Hardware:
 *   - TCA6408A I2C GPIO expander @ 0x20 (sensor power / reset / interrupt)
 *   - VL53L5CX forward  @ I2C address 0x52 (default)
 *   - VL53L5CX backward @ I2C address 0x54 (reassigned during init)
 *   Both sensors share I2C1.
 *
 * Initialisation sequence:
 *   1. TCA6408A init — all LPN pins LOW (sensors in standby)
 *   2. Bring forward LPN HIGH — forward sensor becomes active at 0x52
 *   3. Init forward VL53L5CX, configure 8x8 @ 15 Hz continuous
 *   4. Bring backward LPN HIGH — backward sensor wakes at default 0x52
 *   5. Reassign backward address to 0x54
 *   6. Init backward VL53L5CX, configure 8x8 @ 15 Hz continuous
 *   7. Start both sensors ranging
 *   8. Spawn sensor task
 */

#define DEBUG_MODULE "MTOF"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "config.h"
#include "deck.h"
#include "system.h"
#include "debug.h"
#include "log.h"
#include "param.h"
#include "i2cdev.h"
#include "static_mem.h"

#include "tca6408a.h"
#include "vl53l5cx_api.h"
#include "matrix_tof_deck.h"

/* ---- TCA6408A pin assignments ----------------------------------------- */
#define PIN_LPN_BACKWARD        0u
#define PIN_RST_BACKWARD        1u
#define PIN_LPN_FORWARD         2u
#define PIN_RST_FORWARD         3u
#define PIN_LED_FORWARD         4u
#define PIN_LED_BACKWARD        5u
#define PIN_INT_FORWARD         6u   /* input */
#define PIN_INT_BACKWARD        7u   /* input */

/* Bits 6 and 7 are inputs (interrupt lines from the sensors) */
#define TCA6408A_INPUT_MASK     ((uint8_t)((1u << PIN_INT_FORWARD) | (1u << PIN_INT_BACKWARD)))

/* ---- VL53L5CX I2C addresses ------------------------------------------- */
#define VL53L5CX_ADDR_FORWARD   0x52u   /* default, unchanged */
#define VL53L5CX_ADDR_BACKWARD  0x54u   /* reassigned during init */

/* ---- Sensor task config ------------------------------------------------ */
#define TOF_TASK_NAME           "MTOF"
#define TOF_TASK_STACKSIZE      1024u
#define TOF_TASK_PRI            1u
#define TOF_RATE_HZ             15u
#define TOF_PERIOD_MS           (1000u / TOF_RATE_HZ)

/* ---- Module state ----------------------------------------------------- */
static bool isInit = false;

static Tca6408aDriver   gpioExp;
static VL53L5CX_Configuration sensorCfg[MATRIX_TOF_SENSOR_COUNT];

static MatrixTofFrame   frames[MATRIX_TOF_SENSOR_COUNT];
static StaticSemaphore_t mutexBuf[MATRIX_TOF_SENSOR_COUNT];
static SemaphoreHandle_t mutex[MATRIX_TOF_SENSOR_COUNT];

/* Log variables — a window into the sensors without needing the full app */
static int16_t logMinDist[MATRIX_TOF_SENSOR_COUNT];
static uint8_t logValid[MATRIX_TOF_SENSOR_COUNT];

/* ---- Helpers ---------------------------------------------------------- */
static void updateFrame(MatrixTofSensor s, VL53L5CX_ResultsData *r)
{
  int16_t minDist = INT16_MAX;

  xSemaphoreTake(mutex[s], portMAX_DELAY);

  for (uint8_t i = 0; i < MATRIX_TOF_ZONES; i++) {
    frames[s].distance_mm[i]  = r->distance_mm[i];
    frames[s].nb_target[i]    = r->nb_target_detected[i];
    frames[s].target_status[i] = r->target_status[i];
    if (r->nb_target_detected[i] > 0 && r->distance_mm[i] > 0) {
      if (r->distance_mm[i] < minDist) minDist = r->distance_mm[i];
    }
  }
  frames[s].tick  = xTaskGetTickCount();
  frames[s].valid = true;

  xSemaphoreGive(mutex[s]);

  logMinDist[s] = (minDist == INT16_MAX) ? -1 : minDist;
  logValid[s]   = 1u;
}

static bool initSensor(MatrixTofSensor s, uint16_t addr)
{
  VL53L5CX_Configuration *cfg = &sensorCfg[s];
  cfg->platform.address = addr;
  cfg->platform.i2cPort = I2C1_DEV;

  if (vl53l5cx_init(cfg) != VL53L5CX_STATUS_OK) {
    DEBUG_PRINT("VL53L5CX[%u] init FAIL\n", s);
    return false;
  }
  if (vl53l5cx_set_resolution(cfg, VL53L5CX_RESOLUTION_8X8) != VL53L5CX_STATUS_OK) {
    DEBUG_PRINT("VL53L5CX[%u] resolution FAIL\n", s);
    return false;
  }
  if (vl53l5cx_set_ranging_frequency_hz(cfg, TOF_RATE_HZ) != VL53L5CX_STATUS_OK) {
    DEBUG_PRINT("VL53L5CX[%u] freq FAIL\n", s);
    return false;
  }
  if (vl53l5cx_set_ranging_mode(cfg, VL53L5CX_RANGING_MODE_CONTINUOUS) != VL53L5CX_STATUS_OK) {
    DEBUG_PRINT("VL53L5CX[%u] mode FAIL\n", s);
    return false;
  }
  if (vl53l5cx_set_target_order(cfg, VL53L5CX_TARGET_ORDER_CLOSEST) != VL53L5CX_STATUS_OK) {
    DEBUG_PRINT("VL53L5CX[%u] order FAIL\n", s);
    return false;
  }
  DEBUG_PRINT("VL53L5CX[%u] OK @ 0x%02X\n", s, (unsigned)addr);
  return true;
}

/* ---- Sensor task ------------------------------------------------------- */
static void tofTask(void *arg)
{
  (void)arg;
  VL53L5CX_ResultsData results;
  uint8_t              ready;
  TickType_t           lastWake = xTaskGetTickCount();

  systemWaitStart();

  /* Start ranging on both sensors */
  vl53l5cx_start_ranging(&sensorCfg[MATRIX_TOF_SENSOR_FORWARD]);
  vl53l5cx_start_ranging(&sensorCfg[MATRIX_TOF_SENSOR_BACKWARD]);

  while (1) {
    vTaskDelayUntil(&lastWake, M2T(TOF_PERIOD_MS));

    for (uint8_t s = 0; s < MATRIX_TOF_SENSOR_COUNT; s++) {
      ready = 0;
      if (vl53l5cx_check_data_ready(&sensorCfg[s], &ready) != VL53L5CX_STATUS_OK) continue;
      if (!ready) continue;

      if (vl53l5cx_get_ranging_data(&sensorCfg[s], &results) == VL53L5CX_STATUS_OK) {
        updateFrame((MatrixTofSensor)s, &results);
      }
    }
  }
}

STATIC_MEM_TASK_ALLOC(tofTask, TOF_TASK_STACKSIZE);

/* ---- Deck driver callbacks --------------------------------------------- */
static void matrixTofInit(DeckInfo *info)
{
  (void)info;
  if (isInit) return;

  /* Initialise mutexes */
  for (uint8_t s = 0; s < MATRIX_TOF_SENSOR_COUNT; s++) {
    mutex[s] = xSemaphoreCreateMutexStatic(&mutexBuf[s]);
  }

  /* TCA6408A: all outputs low, bits 6-7 as inputs */
  if (!tca6408aInit(&gpioExp, I2C1_DEV, TCA6408A_DEFAULT_ADDR, TCA6408A_INPUT_MASK)) {
    DEBUG_PRINT("TCA6408A init FAIL\n");
    return;
  }

  /* --- Forward sensor ------------------------------------------------- */
  /* Assert reset, then release LPN to wake forward sensor at default 0x52 */
  tca6408aSetPin(&gpioExp, PIN_RST_FORWARD, false);
  vTaskDelay(M2T(10));
  tca6408aSetPin(&gpioExp, PIN_RST_FORWARD, true);
  tca6408aSetPin(&gpioExp, PIN_LPN_FORWARD, true);
  vTaskDelay(M2T(10));

  if (!initSensor(MATRIX_TOF_SENSOR_FORWARD, VL53L5CX_ADDR_FORWARD)) return;

  /* --- Backward sensor ------------------------------------------------ */
  /* Wake backward sensor at default 0x52, then move it to 0x54 */
  tca6408aSetPin(&gpioExp, PIN_RST_BACKWARD, false);
  vTaskDelay(M2T(10));
  tca6408aSetPin(&gpioExp, PIN_RST_BACKWARD, true);
  tca6408aSetPin(&gpioExp, PIN_LPN_BACKWARD, true);
  vTaskDelay(M2T(10));

  /* Temporarily point backward config at default address to issue the change */
  sensorCfg[MATRIX_TOF_SENSOR_BACKWARD].platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
  sensorCfg[MATRIX_TOF_SENSOR_BACKWARD].platform.i2cPort = I2C1_DEV;
  if (vl53l5cx_set_i2c_address(&sensorCfg[MATRIX_TOF_SENSOR_BACKWARD],
                                VL53L5CX_ADDR_BACKWARD) != VL53L5CX_STATUS_OK) {
    DEBUG_PRINT("VL53L5CX[BWD] addr change FAIL\n");
    return;
  }

  if (!initSensor(MATRIX_TOF_SENSOR_BACKWARD, VL53L5CX_ADDR_BACKWARD)) return;

  /* Status LEDs on */
  tca6408aSetPin(&gpioExp, PIN_LED_FORWARD, true);
  tca6408aSetPin(&gpioExp, PIN_LED_BACKWARD, true);

  STATIC_MEM_TASK_CREATE(tofTask, tofTask, TOF_TASK_NAME, NULL, TOF_TASK_PRI);
  isInit = true;
  DEBUG_PRINT("Matrix ToF deck ready\n");
}

static bool matrixTofTest(void)
{
  return isInit;
}

/* ---- Public API -------------------------------------------------------- */
bool matrixTofGetFrame(MatrixTofSensor sensor, MatrixTofFrame *dst)
{
  if (!isInit || sensor >= MATRIX_TOF_SENSOR_COUNT) return false;

  xSemaphoreTake(mutex[sensor], portMAX_DELAY);
  *dst = frames[sensor];
  xSemaphoreGive(mutex[sensor]);

  return dst->valid;
}

/* ---- Deck registration ------------------------------------------------- */
static const DeckDriver matrixTof_deck = {
  /* No 1-wire EEPROM on this deck — vid=0/pid=0 means always detected.
   * Once the deck EEPROM is programmed, assign a real vid/pid here. */
  .vid  = 0x00,
  .pid  = 0x00,
  .name = "matrixTof",

  .usedGpio   = 0,
  .usedPeriph = DECK_USING_I2C,

  .init = matrixTofInit,
  .test = matrixTofTest,
};

DECK_DRIVER(matrixTof_deck);

/* ---- Logging ----------------------------------------------------------- */
LOG_GROUP_START(matrixTof)
LOG_ADD(LOG_INT16, fwdMin,  &logMinDist[MATRIX_TOF_SENSOR_FORWARD])
LOG_ADD(LOG_INT16, bwdMin,  &logMinDist[MATRIX_TOF_SENSOR_BACKWARD])
LOG_ADD(LOG_UINT8, fwdOk,   &logValid[MATRIX_TOF_SENSOR_FORWARD])
LOG_ADD(LOG_UINT8, bwdOk,   &logValid[MATRIX_TOF_SENSOR_BACKWARD])
LOG_GROUP_STOP(matrixTof)

/* ---- Parameters -------------------------------------------------------- */
PARAM_GROUP_START(deck)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, matrixTof, &isInit)
PARAM_GROUP_STOP(deck)
