/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Copyright (C) 2024 Bitcraze AB
 *
 * app_main.c: Fully autonomous smooth takeoff → 360° spin → landing demo.
 *
 * Boot sequence (no external trigger required):
 *
 *   1. PREFLIGHT GATE (cflib-equivalent)
 *      Charger unplugged, battery OK, drone flat, front sensor present,
 *      estimator converged, supervisor canFly. Any failure → a repeating
 *      red LED blink-code (N flashes = failed check) and no takeoff.
 *
 *   2. COUNTDOWN  (5 seconds)
 *      Green LED alternates L/R each second while waiting.
 *
 *   3. CLEAR TO FLY signal
 *      Both green LEDs solid 500 ms (beeps too, if a buzzer deck is fitted).
 *
 *   4. SMOOTH TAKEOFF
 *      Constant-velocity ascent to the hover height, holding x/y/yaw.
 *
 *   5. CLIMB TO CEILING or MAX HEIGHT (with TOF detection)
 *      Ascend smoothly until ceiling detected OR reach 1.5m max.
 *
 *   6. SPIN 360° at ceiling/max height
 *      In-place rotation at the climbed altitude.
 *
 *   7. DESCEND TO MID HEIGHT
 *      Move down to 50% of the ceiling/max height.
 *
 *   8. SPIN 360° at mid height
 *      In-place rotation at mid-altitude.
 *
 *   9. DESCEND TO 0.6m
 *      Move down to 0.6m (for final ground detection opportunity).
 *
 *  10. SPIN 360° if ground is detected
 *      Celebratory spin when approaching ground.
 *
 *  11. SLOW SMOOTH LANDING + DONE signal
 *      Constant-velocity descent, then greens flash 3×.
 *
 * The CF2.1 has no buzzer, so all feedback is visual (LEDs).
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
#include "param.h"
#include "log.h"
#include "supervisor.h"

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

/* Estimator convergence (cflib-style): wait until the position variance on
 * each axis stops changing (spread over a sliding window < threshold). */
#define EST_WINDOW           10u     /* samples in the spread window         */
#define EST_THRESHOLD        0.001f  /* max-min spread to call it converged  */
#define EST_TIMEOUT_MS       10000u  /* give up if it never settles          */
#define EST_SAMPLE_MS        100u

/* Beep frequencies (Hz) */
#define FREQ_C5    523u
#define FREQ_E5    659u
#define FREQ_G5    784u
#define FREQ_HIGH  1047u  /* C6 — done signal  */
#define FREQ_ERROR  200u  /* low drone = error  */

/* Preflight gate result. The numeric value doubles as the number of error
 * beeps emitted, so a failure can be diagnosed by ear without a console. */
typedef enum {
  PREFLIGHT_OK            = 0,
  PREFLIGHT_FAIL_CHARGER  = 1,  /* USB / charger still connected            */
  PREFLIGHT_FAIL_BATTERY  = 2,  /* battery low                              */
  PREFLIGHT_FAIL_TUMBLED  = 3,  /* not flat on the ground                   */
  PREFLIGHT_FAIL_SENSOR   = 4,  /* front ToF not producing valid frames     */
  PREFLIGHT_FAIL_ESTIMATOR= 5,  /* Kalman position estimate did not converge*/
  PREFLIGHT_FAIL_CANTFLY  = 6,  /* supervisor refuses flight                */
} PreflightResult;

/* =========================================================================
 * Signal helpers — buzzer + LEDs
 * ========================================================================= */

static void beep(uint32_t freqHz, uint32_t durationMs)
{
  buzzerOn(freqHz);
  vTaskDelay(M2T(durationMs));
  buzzerOff();
}

static void signalError(uint8_t code)
{
  /* The CF2.1 has no buzzer, so feedback is a repeating RED LED blink-code:
   * the red LEDs flash `code` times, then a long gap, forever. Count the
   * flashes to identify the failed preflight check (see PreflightResult).
   * The buzzer calls are harmless and only sound if a buzzer deck is fitted.
   * The drone never takes off; reset after fixing the cause. */
  DEBUG_PRINT("FATAL: error code %u — repeating %u-blink LED code\n", code, code);
  ledClearAll();

  while (1) {
    for (uint8_t i = 0; i < code; i++) {
      ledSet(LED_RED_L, true);
      ledSet(LED_RED_R, true);
      beep(FREQ_ERROR, 180);        /* 180 ms on (audible only with a buzzer) */
      ledSet(LED_RED_L, false);
      ledSet(LED_RED_R, false);
      vTaskDelay(M2T(220));         /* gap between flashes */
    }
    vTaskDelay(M2T(1200));          /* long gap, then repeat the count */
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
 * Preflight safety gate (mirrors what cflib checks before takeoff)
 * ========================================================================= */

/* Reset the Kalman estimator and wait until the position variance settles,
 * exactly like cflib's wait_for_position_estimator: track the spread
 * (max-min) of varP[XYZ] over a sliding window and require it below a
 * threshold. Returns false if it never converges (e.g. no flow deck, so no
 * horizontal reference). */
static bool waitForEstimatorConvergence(void)
{
  paramVarId_t resetId = paramGetVarId("kalman", "resetEstimation");
  if (PARAM_VARID_IS_VALID(resetId)) {
    paramSetInt(resetId, 1);
    vTaskDelay(M2T(100));
    paramSetInt(resetId, 0);
  }

  logVarId_t vxId = logGetVarId("kalman", "varPX");
  logVarId_t vyId = logGetVarId("kalman", "varPY");
  logVarId_t vzId = logGetVarId("kalman", "varPZ");
  if (!logVarIdIsValid(vxId) || !logVarIdIsValid(vyId) || !logVarIdIsValid(vzId)) {
    DEBUG_PRINT("Kalman variance logs unavailable — skipping convergence wait\n");
    return true;
  }

  float wx[EST_WINDOW], wy[EST_WINDOW], wz[EST_WINDOW];
  for (uint8_t i = 0; i < EST_WINDOW; i++) { wx[i] = wy[i] = wz[i] = 1000.f; }
  uint8_t idx = 0;

  uint32_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(EST_TIMEOUT_MS);
  while (xTaskGetTickCount() < deadline) {
    wx[idx] = logGetFloat(vxId);
    wy[idx] = logGetFloat(vyId);
    wz[idx] = logGetFloat(vzId);
    idx = (uint8_t)((idx + 1u) % EST_WINDOW);

    float mnx = wx[0], mxx = wx[0], mny = wy[0], mxy = wy[0], mnz = wz[0], mxz = wz[0];
    for (uint8_t i = 1; i < EST_WINDOW; i++) {
      if (wx[i] < mnx) { mnx = wx[i]; }
      if (wx[i] > mxx) { mxx = wx[i]; }
      if (wy[i] < mny) { mny = wy[i]; }
      if (wy[i] > mxy) { mxy = wy[i]; }
      if (wz[i] < mnz) { mnz = wz[i]; }
      if (wz[i] > mxz) { mxz = wz[i]; }
    }

    if ((mxx - mnx) < EST_THRESHOLD &&
        (mxy - mny) < EST_THRESHOLD &&
        (mxz - mnz) < EST_THRESHOLD) {
      DEBUG_PRINT("Estimator converged\n");
      return true;
    }
    vTaskDelay(M2T(EST_SAMPLE_MS));
  }

  DEBUG_PRINT("Estimator did NOT converge (no flow deck / poor surface?)\n");
  return false;
}

/* Run all preflight checks. Returns PREFLIGHT_OK or the first failing check. */
static PreflightResult preflightCheck(void)
{
  DEBUG_PRINT("Preflight: charger...\n");
  if (pmIsChargerConnected()) {
    DEBUG_PRINT("  FAIL: charger/USB connected — unplug to fly\n");
    return PREFLIGHT_FAIL_CHARGER;
  }

  DEBUG_PRINT("Preflight: battery...\n");
  if (pmIsBatteryLow()) {
    DEBUG_PRINT("  FAIL: battery low (%.2f V)\n", (double)pmGetBatteryVoltage());
    return PREFLIGHT_FAIL_BATTERY;
  }

  DEBUG_PRINT("Preflight: orientation...\n");
  if (supervisorIsTumbled()) {
    DEBUG_PRINT("  FAIL: not flat on the ground (tumbled)\n");
    return PREFLIGHT_FAIL_TUMBLED;
  }

  DEBUG_PRINT("Preflight: front sensor...\n");
  if (!waitForSensor(MATRIX_TOF_SENSOR_FORWARD, 3000u)) {
    paramVarId_t id = paramGetVarId("deck", "matrixTof");
    int deckUp = PARAM_VARID_IS_VALID(id) ? paramGetInt(id) : -1;
    if (deckUp <= 0) {
      DEBUG_PRINT("  FAIL: matrixTof deck not initialised (deck.matrixTof=%d)\n", deckUp);
    } else {
      DEBUG_PRINT("  FAIL: deck up but front sensor produced no valid frame\n");
    }
    return PREFLIGHT_FAIL_SENSOR;
  }

  DEBUG_PRINT("Preflight: estimator...\n");
  if (!waitForEstimatorConvergence()) {
    return PREFLIGHT_FAIL_ESTIMATOR;
  }

  DEBUG_PRINT("Preflight: supervisor canFly...\n");
  if (!supervisorCanFly()) {
    DEBUG_PRINT("  FAIL: supervisor refuses flight\n");
    return PREFLIGHT_FAIL_CANTFLY;
  }

  DEBUG_PRINT("Preflight: ALL CHECKS PASSED\n");
  return PREFLIGHT_OK;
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
  /* STEP 1 — Preflight safety gate                                      */
  /*   Charger, battery, orientation, front sensor, estimator, canFly.   */
  /*   Any failure → N error beeps (N = failure code) + red blink loop.  */
  /* ------------------------------------------------------------------ */

  PreflightResult pf = preflightCheck();
  if (pf != PREFLIGHT_OK) {
    signalError((uint8_t)pf);   /* does not return */
  }

  /* Back sensor is optional — note its presence but never block on it */
  if (waitForSensor(MATRIX_TOF_SENSOR_BACKWARD, 500u)) {
    DEBUG_PRINT("Back sensor present\n");
  } else {
    DEBUG_PRINT("Back sensor absent — flying with front only\n");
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
  /* STEP 4 — Smooth takeoff                                            */
  /* ------------------------------------------------------------------ */

  flyTakeOff();

  /* Green right on = airborne */
  ledClearAll();
  ledSet(LED_GREEN_R, true);

  /* ------------------------------------------------------------------ */
  /* STEP 5 — Climb until ceiling detected OR reach max height         */
  /* ------------------------------------------------------------------ */

  flyClimbToCeiling();

  /* ------------------------------------------------------------------ */
  /* STEP 6 — Spin 360° at ceiling or max height                       */
  /* ------------------------------------------------------------------ */

  flySpin360();

  /* ------------------------------------------------------------------ */
  /* STEP 7 — Descend to mid height (half of current)                  */
  /* ------------------------------------------------------------------ */

  float maxClimbHeight = flyGetCurrentHeight();
  float midHeight = maxClimbHeight * 0.5f;
  DEBUG_PRINT("Descending to mid height: %.2f m\n", (double)midHeight);
  flyGoToHeight(midHeight);

  /* ------------------------------------------------------------------ */
  /* STEP 8 — Spin 360° at mid height                                  */
  /* ------------------------------------------------------------------ */

  flySpin360();

  /* ------------------------------------------------------------------ */
  /* STEP 9 — Descend to 0.6m (or ground detection)                    */
  /* ------------------------------------------------------------------ */

  DEBUG_PRINT("Descending to 0.6m for final spin...\n");
  flyGoToHeight(0.6f);

  /* ------------------------------------------------------------------ */
  /* STEP 10 — Spin 360° if ground detected, then land                 */
  /* ------------------------------------------------------------------ */

  flySpinIfGroundDetected();

  /* ------------------------------------------------------------------ */
  /* STEP 11 — Slow, smooth landing                                    */
  /* ------------------------------------------------------------------ */

  flyLand();
  signalDone();

  ledClearAll();
  DEBUG_PRINT("App done — idle\n");

  /* Keep task alive; nothing else to do */
  while (1) vTaskDelay(M2T(10000));
}
