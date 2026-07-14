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
 *   2. Pulse forward RST (assert/hold/release) — guarantees a real
 *      power-on-reset regardless of prior session state, then bring LPN
 *      HIGH — forward sensor becomes active at default address 0x52
 *   3. Init forward VL53L5CX, configure 8x8 @ 15 Hz continuous
 *   4. Pulse backward RST, then bring backward LPN HIGH — backward sensor
 *      wakes at default 0x52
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
/* Both sensors are reassigned off the 0x52 default during init. The Flow
 * deck's VL53L1x Z-ranger permanently occupies 0x52 on the same bus, so a
 * VL53L5CX left at 0x52 would collide with it and corrupt ranging. 0x54 and
 * 0x56 (7-bit 0x2A / 0x2B) are free on the deck I2C bus. */
#define VL53L5CX_ADDR_FORWARD   ((uint8_t)0x54u)   /* reassigned during init */
#define VL53L5CX_ADDR_BACKWARD  ((uint8_t)0x56u)   /* reassigned during init */

/* ---- Sensor task config ------------------------------------------------ */
#define TOF_TASK_NAME           "MTOF"
#define TOF_TASK_STACKSIZE      1024u
#define TOF_TASK_PRI            1u
#define TOF_RATE_HZ             15u
#define TOF_PERIOD_MS           (1000u / TOF_RATE_HZ)

/* A sensor that stops producing frames for longer than this is "stale". */
#define TOF_STALE_MS            500u

/* Status-LED heartbeat: toggle the LED every N frames while ranging. At
 * TOF_RATE_HZ=15 a divisor of 3 gives a ~2.5 Hz blink (clearly "active"). */
#define TOF_LED_BLINK_FRAMES    3u

/* ---- Per-sensor lifecycle state (exposed as a log for diagnosis) ------- */
typedef enum {
  TOF_STATE_ABSENT = 0,   /* nothing answered the presence probe at 0x52   */
  TOF_STATE_FAILED = 1,   /* detected but init/configuration failed        */
  TOF_STATE_READY  = 2,   /* initialised and producing frames              */
  TOF_STATE_STALE  = 3,   /* was ready but frames stopped (runtime fault)  */
} TofSensorState;

/* ---- Module state ----------------------------------------------------- */
static bool isInit = false;

/* Per-sensor lifecycle. A failed/absent sensor never blocks boot; the task
 * skips it and matrixTofGetFrame() returns no valid frame for it, which the
 * app's preflight turns into an LED/beep error. */
static uint8_t  sensorState[MATRIX_TOF_SENSOR_COUNT]  = { TOF_STATE_ABSENT, TOF_STATE_ABSENT };
static uint32_t sensorFrames[MATRIX_TOF_SENSOR_COUNT] = { 0u, 0u };
static uint32_t sensorLastTick[MATRIX_TOF_SENSOR_COUNT] = { 0u, 0u };

/* Maps a sensor to its status LED pin on the GPIO expander
 * (DS3 blue = forward, DS2 yellow = backward). */
static const uint8_t sensorLedPin[MATRIX_TOF_SENSOR_COUNT] = {
  PIN_LED_FORWARD, PIN_LED_BACKWARD
};

static Tca6408aDriver   gpioExp;
static VL53L5CX_Configuration sensorCfg[MATRIX_TOF_SENSOR_COUNT];

static MatrixTofFrame   frames[MATRIX_TOF_SENSOR_COUNT];
static StaticSemaphore_t mutexBuf[MATRIX_TOF_SENSOR_COUNT];
static SemaphoreHandle_t mutex[MATRIX_TOF_SENSOR_COUNT];

/* Log variables — a window into the sensors without needing the full app */
static int16_t logMinDist[MATRIX_TOF_SENSOR_COUNT];
static uint8_t logValid[MATRIX_TOF_SENSOR_COUNT];
static uint16_t logAgeMs[MATRIX_TOF_SENSOR_COUNT];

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

  /* Health bookkeeping + a visible LED heartbeat. The deck status LED toggles
   * once per second of live ranging, so a frozen LED means a stalled sensor. */
  sensorLastTick[s] = frames[s].tick;
  sensorState[s]    = TOF_STATE_READY;
  if ((sensorFrames[s] % TOF_LED_BLINK_FRAMES) == 0u) {
    tca6408aSetPin(&gpioExp, sensorLedPin[s],
                   ((sensorFrames[s] / TOF_LED_BLINK_FRAMES) & 1u) != 0u);
  }
  sensorFrames[s]++;
}

/* Wake-and-configure one sensor. The sensor must already be out of standby
 * (its LPN driven high). Following the ST ULD contract and the original ETH
 * firmware: initialise at the default 0x52 FIRST, then move it to its unique
 * address. set_i2c_address relies on the page-select context established by
 * vl53l5cx_init(), so the order matters. */
static bool initSensor(MatrixTofSensor s, uint8_t addr)
{
  VL53L5CX_Configuration *cfg = &sensorCfg[s];
  cfg->platform = (uint8_t)VL53L5CX_DEFAULT_I2C_ADDRESS;   /* wake at 0x52 */

  /* Fast presence probe before the ~84 KB firmware upload. is_alive is just
   * four register ops bounded by the i2cdev timeout, so a missing/flaky
   * sensor fails in milliseconds instead of churning through vl53l5cx_init's
   * multi-second poll timeouts. */
  uint8_t alive = 0;
  if (vl53l5cx_is_alive(cfg, &alive) != VL53L5CX_STATUS_OK || !alive) {
    DEBUG_PRINT("VL53L5CX[%u] not present @ 0x52 (skipping)\n", s);
    sensorState[s] = TOF_STATE_ABSENT;
    return false;
  }

  /* Present but not yet confirmed: any early return below leaves it FAILED. */
  sensorState[s] = TOF_STATE_FAILED;

  if (vl53l5cx_init(cfg) != VL53L5CX_STATUS_OK) {
    DEBUG_PRINT("VL53L5CX[%u] init FAIL\n", s);
    return false;
  }
  if (vl53l5cx_set_i2c_address(cfg, addr) != VL53L5CX_STATUS_OK) {
    DEBUG_PRINT("VL53L5CX[%u] addr change FAIL\n", s);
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
  sensorState[s]    = TOF_STATE_READY;
  sensorLastTick[s] = xTaskGetTickCount();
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

  /* Start ranging only on sensors that initialised successfully. Reset each
   * sensor's freshness clock here so the staleness watchdog measures from the
   * moment ranging actually starts (not from the earlier init). */
  for (uint8_t s = 0; s < MATRIX_TOF_SENSOR_COUNT; s++) {
    if (sensorState[s] == TOF_STATE_READY) {
      vl53l5cx_start_ranging(&sensorCfg[s]);
      sensorLastTick[s] = xTaskGetTickCount();
    }
  }

  while (1) {
    vTaskDelayUntil(&lastWake, M2T(TOF_PERIOD_MS));

    for (uint8_t s = 0; s < MATRIX_TOF_SENSOR_COUNT; s++) {
      if (sensorState[s] == TOF_STATE_ABSENT ||
          sensorState[s] == TOF_STATE_FAILED) continue;

      ready = 0;
      if (vl53l5cx_check_data_ready(&sensorCfg[s], &ready) == VL53L5CX_STATUS_OK && ready) {
        if (vl53l5cx_get_ranging_data(&sensorCfg[s], &results) == VL53L5CX_STATUS_OK) {
          updateFrame((MatrixTofSensor)s, &results);
        }
      }

      /* Runtime staleness watchdog: a sensor that was ready but has stopped
       * delivering frames is flagged STALE and its frame invalidated, so the
       * app sees the dropout and can abort. Its LED freezes (no heartbeat).
       * Sample the tick AFTER the read above so a just-updated sensor shows a
       * near-zero age (sampling before the read would race the new frame). */
      uint32_t age = (uint32_t)(xTaskGetTickCount() - sensorLastTick[s]);
      logAgeMs[s] = (age > 0xFFFFu) ? 0xFFFFu : (uint16_t)age;
      if (sensorState[s] == TOF_STATE_READY && age > M2T(TOF_STALE_MS)) {
        sensorState[s] = TOF_STATE_STALE;
        xSemaphoreTake(mutex[s], portMAX_DELAY);
        frames[s].valid = false;
        xSemaphoreGive(mutex[s]);
        logValid[s] = 0u;
        DEBUG_PRINT("VL53L5CX[%u] STALE (no frame for %ums)\n", s, (unsigned)age);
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

  /* TCA6408A: all outputs low, bits 6-7 as inputs. If this fails we cannot
   * control the sensors at all — but still boot (deck present) so the app can
   * report the fault via LED/beep rather than bricking the whole Crazyflie. */
  if (!tca6408aInit(&gpioExp, I2C1_DEV, TCA6408A_DEFAULT_ADDR, TCA6408A_INPUT_MASK)) {
    DEBUG_PRINT("TCA6408A init FAIL — no sensors will be available\n");
    isInit = true;   /* deck is present; sensors just won't produce frames */
    return;
  }

  /* The Flow deck's VL53L1x boots at 0x52 but relocates itself to 0x6A-0x6F
   * during its own (earlier) init, so 0x52 is free for us here. We bring up
   * one sensor at a time at 0x52, then move it to its unique address, before
   * waking the next.
   *
   * RST is pulsed (asserted high, held, released low) for each sensor before
   * waking it — NOT just left released as before. LPn (standby) alone does
   * not reliably clear a sensor's previously-assigned I2C address: on a quick
   * power-cycle that doesn't fully drain the deck's rail, a sensor already
   * reassigned to 0x54/0x56 from a prior boot can still be listening there
   * instead of the default 0x52, so the presence probe below finds nothing
   * and the sensor is wrongly marked ABSENT (observed as "needs ~10s fully
   * powered off to work again" — a real hardware reset achieves in
   * milliseconds what an accidental full power drain was doing by accident).
   * Once reset, LPn stays high for the rest of the session as before —
   * toggling LPn low after assigning the address would itself revert the
   * sensor back to 0x52. */
#define TOF_RESET_PULSE_MS  2u

  /* --- Forward sensor: reset, wake (LPN high), init at 0x52, move to 0x54 */
  /* initSensor() sets sensorState; light the status LED solid on success
   * (the per-frame heartbeat in updateFrame() takes over once ranging runs). */
  tca6408aSetPin(&gpioExp, PIN_RST_FORWARD, true);
  vTaskDelay(M2T(TOF_RESET_PULSE_MS));
  tca6408aSetPin(&gpioExp, PIN_RST_FORWARD, false);
  tca6408aSetPin(&gpioExp, PIN_LPN_FORWARD, true);
  vTaskDelay(M2T(10));
  if (initSensor(MATRIX_TOF_SENSOR_FORWARD, VL53L5CX_ADDR_FORWARD)) {
    tca6408aSetPin(&gpioExp, PIN_LED_FORWARD, true);
  } else {
    /* Absent/failed: keep it powered down and its LED off — fully skipped. */
    tca6408aSetPin(&gpioExp, PIN_LED_FORWARD, false);
    tca6408aSetPin(&gpioExp, PIN_LPN_FORWARD, false);
  }

  /* --- Backward sensor: reset, wake (LPN high), init at 0x52, move to 0x56 */
  /* Forward is already at 0x54, so backward alone holds 0x52 now. */
  tca6408aSetPin(&gpioExp, PIN_RST_BACKWARD, true);
  vTaskDelay(M2T(TOF_RESET_PULSE_MS));
  tca6408aSetPin(&gpioExp, PIN_RST_BACKWARD, false);
  tca6408aSetPin(&gpioExp, PIN_LPN_BACKWARD, true);
  vTaskDelay(M2T(10));
  if (initSensor(MATRIX_TOF_SENSOR_BACKWARD, VL53L5CX_ADDR_BACKWARD)) {
    tca6408aSetPin(&gpioExp, PIN_LED_BACKWARD, true);
  } else {
    /* Absent/failed: keep it powered down and its LED off — fully skipped. */
    tca6408aSetPin(&gpioExp, PIN_LED_BACKWARD, false);
    tca6408aSetPin(&gpioExp, PIN_LPN_BACKWARD, false);
  }

  STATIC_MEM_TASK_CREATE(tofTask, tofTask, TOF_TASK_NAME, NULL, TOF_TASK_PRI);
  isInit = true;
  DEBUG_PRINT("Matrix ToF deck ready (fwd=%u bwd=%u)\n",
              sensorState[MATRIX_TOF_SENSOR_FORWARD],
              sensorState[MATRIX_TOF_SENSOR_BACKWARD]);
}

/* Deck is considered present as long as the driver ran. Sensor health is
 * reported via frames/logs and handled by the app, so a sensor fault never
 * fails the system self-test (which would brick boot with a red blink). */
static bool matrixTofTest(void)
{
  return true;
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
/* state: 0=absent 1=failed 2=ready 3=stale | age: ms since last frame */
LOG_GROUP_START(matrixTof)
LOG_ADD(LOG_INT16, fwdMin,   &logMinDist[MATRIX_TOF_SENSOR_FORWARD])
LOG_ADD(LOG_INT16, bwdMin,   &logMinDist[MATRIX_TOF_SENSOR_BACKWARD])
LOG_ADD(LOG_UINT8, fwdOk,    &logValid[MATRIX_TOF_SENSOR_FORWARD])
LOG_ADD(LOG_UINT8, bwdOk,    &logValid[MATRIX_TOF_SENSOR_BACKWARD])
LOG_ADD(LOG_UINT8, fwdState, &sensorState[MATRIX_TOF_SENSOR_FORWARD])
LOG_ADD(LOG_UINT8, bwdState, &sensorState[MATRIX_TOF_SENSOR_BACKWARD])
LOG_ADD(LOG_UINT16, fwdAge,  &logAgeMs[MATRIX_TOF_SENSOR_FORWARD])
LOG_ADD(LOG_UINT16, bwdAge,  &logAgeMs[MATRIX_TOF_SENSOR_BACKWARD])
LOG_GROUP_STOP(matrixTof)

/* ---- Parameters -------------------------------------------------------- */
PARAM_GROUP_START(deck)
PARAM_ADD_CORE(PARAM_UINT8 | PARAM_RONLY, matrixTof, &isInit)
PARAM_GROUP_STOP(deck)
