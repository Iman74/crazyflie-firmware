/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Copyright (C) 2024 Bitcraze AB
 *
 * app_main.c: Fully autonomous Matrix ToF obstacle avoidance sequence.
 *
 * Boot sequence (no external trigger required):
 *
 *   1. SENSOR CHECK
 *      Front VL53L5CX: required — abort with red blink + error beep if missing.
 *      Back  VL53L5CX: optional — log warning only.
 *
 *   2. COUNTDOWN  (5 seconds)
 *      Green LED alternates L/R each second while waiting.
 *
 *   3. CLEAR TO FLY signal
 *      Three ascending beeps (C5→E5→G5) + both green LEDs solid 500 ms.
 *
 *   4. FLIGHT  (FLIGHT_DURATION_S seconds, default 5)
 *      15 Hz loop: read front ToF → tofProcessFrame → flyApplyCommand.
 *      Abort conditions:
 *        - >MAX_SENSOR_MISSES consecutive invalid frames from front sensor
 *        - battery low (handled inside flyApplyCommand)
 *
 *   5. SAFE LAND
 *      Normal landing sequence via flyLand().
 *
 *   6. DONE signal
 *      Three quick high beeps + green flash.
 *
 * On any abort: flyAbort() (fast descent) + red blink + low error beep.
 */

#define DEBUG_MODULE "MTOF_APP"

#include <string.h>

#include "app.h"
#include "FreeRTOS.h"
#include "task.h"

#include "debug.h"
#include "system.h"
#include "led.h"
#include "buzzer.h"
#include "pm.h"

#include "matrix_tof_deck.h"
#include "tof_process.h"
#include "fly_control.h"

/* =========================================================================
 * Configuration
 * ========================================================================= */

#define BOOT_DELAY_MS        3000u   /* wait for deck driver to finish init  */
#define PREFLIGHT_WAIT_S     5u      /* countdown before takeoff             */
#define FLIGHT_DURATION_S    5u      /* autonomous flight time               */
#define MAX_SENSOR_MISSES    5u      /* consecutive bad frames before abort  */

/* Beep frequencies (Hz) */
#define FREQ_C5    523u
#define FREQ_E5    659u
#define FREQ_G5    784u
#define FREQ_HIGH  1047u  /* C6 — done signal  */
#define FREQ_ERROR  200u  /* low drone = error  */

/* =========================================================================
 * Signal helpers — buzzer + LEDs
 * ========================================================================= */

static void beep(uint32_t freqHz, uint32_t durationMs)
{
  buzzerOn(freqHz);
  vTaskDelay(M2T(durationMs));
  buzzerOff();
}

static void signalError(void)
{
  /* Red blink loop — stays here; restart needed after an error */
  DEBUG_PRINT("FATAL: entering error loop\n");
  ledClearAll();
  buzzerOn(FREQ_ERROR);
  while (1) {
    ledSet(LED_RED_L, true);
    ledSet(LED_RED_R, true);
    vTaskDelay(M2T(200));
    ledSet(LED_RED_L, false);
    ledSet(LED_RED_R, false);
    vTaskDelay(M2T(200));
  }
}

static void signalAbort(void)
{
  /* Non-blocking abort signal: red blink 3×, low beep */
  ledClearAll();
  for (uint8_t i = 0; i < 3u; i++) {
    ledSet(LED_RED_L, true);
    ledSet(LED_RED_R, true);
    beep(FREQ_ERROR, 300);
    ledSet(LED_RED_L, false);
    ledSet(LED_RED_R, false);
    vTaskDelay(M2T(150));
  }
}

static void signalCountdown(void)
{
  /* 5 seconds: alternate green L/R each second */
  DEBUG_PRINT("Countdown: %u seconds\n", PREFLIGHT_WAIT_S);
  ledClearAll();
  for (uint8_t s = 0; s < PREFLIGHT_WAIT_S; s++) {
    DEBUG_PRINT("  T-%u\n", (unsigned)(PREFLIGHT_WAIT_S - s));
    bool left = (s % 2u == 0u);
    ledSet(LED_GREEN_L, left);
    ledSet(LED_GREEN_R, !left);
    beep(FREQ_C5, 80);          /* short click each second */
    vTaskDelay(M2T(920));       /* remainder of the second */
  }
  ledClearAll();
}

static void signalClearToFly(void)
{
  /* Three ascending beeps: C5 → E5 → G5 */
  DEBUG_PRINT("CLEAR TO FLY\n");
  beep(FREQ_C5, 120);
  vTaskDelay(M2T(60));
  beep(FREQ_E5, 120);
  vTaskDelay(M2T(60));
  beep(FREQ_G5, 200);

  /* Both greens solid for 500 ms */
  ledSet(LED_GREEN_L, true);
  ledSet(LED_GREEN_R, true);
  vTaskDelay(M2T(500));
}

static void signalDone(void)
{
  /* Three quick high beeps + greens flash */
  DEBUG_PRINT("Flight complete\n");
  ledClearAll();
  for (uint8_t i = 0; i < 3u; i++) {
    ledSet(LED_GREEN_L, true);
    ledSet(LED_GREEN_R, true);
    beep(FREQ_HIGH, 100);
    ledSet(LED_GREEN_L, false);
    ledSet(LED_GREEN_R, false);
    vTaskDelay(M2T(100));
  }
}

/* =========================================================================
 * Sensor check helpers
 * ========================================================================= */

/* Wait up to timeoutMs for the front sensor to produce a valid frame.
 * Returns true when ready. */
static bool waitForSensor(MatrixTofSensor sensor, uint32_t timeoutMs)
{
  uint32_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeoutMs);
  MatrixTofFrame frame;
  while (xTaskGetTickCount() < deadline) {
    if (matrixTofGetFrame(sensor, &frame) && frame.valid) return true;
    vTaskDelay(M2T(50));
  }
  return false;
}

/* =========================================================================
 * Main app entry point
 * ========================================================================= */

void appMain(void)
{
  vTaskDelay(M2T(BOOT_DELAY_MS));
  systemWaitStart();

  DEBUG_PRINT("Matrix ToF avoidance starting\n");

  /* ------------------------------------------------------------------ */
  /* STEP 1 — Sensor check                                               */
  /* ------------------------------------------------------------------ */

  DEBUG_PRINT("Checking front sensor (required)...\n");
  if (!waitForSensor(MATRIX_TOF_SENSOR_FORWARD, 3000u)) {
    DEBUG_PRINT("ERROR: front sensor not ready\n");
    signalError();   /* does not return */
  }
  DEBUG_PRINT("Front sensor OK\n");

  DEBUG_PRINT("Checking back sensor (optional)...\n");
  if (waitForSensor(MATRIX_TOF_SENSOR_BACKWARD, 1000u)) {
    DEBUG_PRINT("Back sensor OK\n");
  } else {
    DEBUG_PRINT("Back sensor not ready — continuing without it\n");
    /* Single yellow-ish flash: both red + green briefly */
    ledSet(LED_RED_L, true);
    ledSet(LED_GREEN_L, true);
    vTaskDelay(M2T(300));
    ledClearAll();
  }

  /* ------------------------------------------------------------------ */
  /* STEP 2 — Countdown (5 seconds)                                     */
  /* ------------------------------------------------------------------ */

  signalCountdown();

  /* ------------------------------------------------------------------ */
  /* STEP 3 — Clear to fly signal                                       */
  /* ------------------------------------------------------------------ */

  signalClearToFly();

  /* ------------------------------------------------------------------ */
  /* STEP 4 — Takeoff                                                   */
  /* ------------------------------------------------------------------ */

  flyTakeOff();

  /* Green right on = flying */
  ledClearAll();
  ledSet(LED_GREEN_R, true);

  /* ------------------------------------------------------------------ */
  /* STEP 5 — 5-second autonomous flight loop                           */
  /* ------------------------------------------------------------------ */

  TickType_t    flightStart  = xTaskGetTickCount();
  TickType_t    lastWake     = flightStart;
  uint8_t       misses       = 0u;
  bool          aborted      = false;
  MatrixTofFrame frame;

  while (1) {
    /* Time limit */
    if ((xTaskGetTickCount() - flightStart) >= pdMS_TO_TICKS(FLIGHT_DURATION_S * 1000u)) {
      DEBUG_PRINT("Flight time elapsed — landing\n");
      break;
    }

    /* Battery check (redundant with flyApplyCommand, but explicit here) */
    if (pmIsBatteryLow()) {
      DEBUG_PRINT("Battery low — abort\n");
      aborted = true;
      break;
    }

    vTaskDelayUntil(&lastWake, M2T(1000u / 15u));   /* 15 Hz */

    /* Read front sensor */
    if (!matrixTofGetFrame(MATRIX_TOF_SENSOR_FORWARD, &frame) || !frame.valid) {
      misses++;
      DEBUG_PRINT("Sensor miss %u/%u\n", misses, MAX_SENSOR_MISSES);
      if (misses >= MAX_SENSOR_MISSES) {
        DEBUG_PRINT("Too many sensor misses — abort\n");
        aborted = true;
        break;
      }
      continue;   /* skip this frame, keep flying with last command */
    }
    misses = 0u;

    /* Process + command */
    FlyCommand cmd = tofProcessFrame(&frame);
    FlyState   st  = flyApplyCommand(cmd);

    if (st != FLY_STATE_FLYING) {
      /* flyApplyCommand triggered auto-land (battery, timeout) */
      DEBUG_PRINT("Auto-land triggered inside flyApplyCommand\n");
      goto flight_ended;
    }
  }

  /* ------------------------------------------------------------------ */
  /* STEP 6 — Land (or abort)                                           */
  /* ------------------------------------------------------------------ */

  ledClearAll();
  if (aborted) {
    flyAbort();
    signalAbort();
  } else {
    flyLand();
    signalDone();
  }

flight_ended:
  ledClearAll();
  DEBUG_PRINT("App done — idle\n");

  /* Keep task alive; nothing else to do */
  while (1) vTaskDelay(M2T(10000));
}
