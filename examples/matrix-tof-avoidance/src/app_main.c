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
#include "pm.h"
#include "param.h"
#include "log.h"
#include "supervisor.h"

#include "signals.h"
#include "matrix_tof_deck.h"
#include "tof_process.h"
#include "fly_control.h"
#include "tof_stream.h"
#include "cmd_link.h"
#include "avoid_flight.h"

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

/* How many times the error LED/beep pattern repeats before going quiet.
 * The drone stays powered on afterward (see errorAndIdle()) so it can be
 * inspected/debugged on the bench without a physical power cycle. */
#define ERROR_REPEAT_COUNT  3u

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
  PREFLIGHT_FAIL_CRASH    = 7,  /* tumble/crash detected mid-flight         */
  PREFLIGHT_FAIL_PROPTEST = 8,  /* propeller test failed                    */
} PreflightResult;

/* Ground-station-visible status, mirrored via the "app" log group below so
 * the dashboard can show ARMED / FAILED(reason) instead of guessing from
 * console text. */
typedef enum {
  APP_STATUS_CHECKING = 0,   /* preflight/health tests still running       */
  APP_STATUS_ARMED     = 1,  /* checks passed, waiting for remote START    */
  APP_STATUS_FAILED    = 2,  /* a check failed — see gFailReason           */
  APP_STATUS_LANDED    = 3,  /* flight complete, landed, idle forever      */
} AppStatus;

static uint8_t gAppStatus = APP_STATUS_CHECKING;
static uint8_t gFailReason = 0;

/* =========================================================================
 * Feedback helpers — thin wrappers over the independent signals module.
 * The LED and sound run in their own tasks; here we only trigger them.
 * ========================================================================= */

/* Block until any currently-playing tune has finished (so the motors are
 * silent before we arm, and so a one-shot tune plays to completion). */
static void waitTuneDone(void)
{
  vTaskDelay(M2T(30));                       /* let the sound task pick it up */
  while (signalsTuneBusy()) {
    vTaskDelay(M2T(20));
  }
}

/* Show the error code (red blinks + audible beeps) for exactly
 * ERROR_REPEAT_COUNT repeats, then go quiet and idle. Never powers off —
 * stays on so it can be inspected/debugged on the bench without needing a
 * physical power cycle. gAppStatus stays APP_STATUS_FAILED afterward, so
 * the ground station's ARM STATUS keeps showing FAILED(reason) even once
 * the LED/beep has gone quiet. Does not return. */
static void errorAndIdle(uint8_t code)
{
  DEBUG_PRINT("FATAL: error code %u — signalling %u times, then idle (staying powered on)\n",
              code, (unsigned)ERROR_REPEAT_COUNT);
  gFailReason = code;
  gAppStatus  = APP_STATUS_FAILED;
  signalsErrorCode(code);
  signalsLed(LED_PAT_ERROR);
  signalsTune(TUNE_ERROR);                   /* repeats on its own task */

  vTaskDelay(M2T(signalsErrorCycleMs() * ERROR_REPEAT_COUNT));

  DEBUG_PRINT("Error signalled %u times — idle, staying powered on\n", (unsigned)ERROR_REPEAT_COUNT);
  signalsTune(TUNE_NONE);
  signalsLed(LED_PAT_OFF);
  while (1) vTaskDelay(M2T(10000));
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
 * On-ground health tests (same ones the cfclient "Health check" triggers,
 * implemented in the firmware health.c module — we just poke its params/logs).
 *
 *  - Propeller test: spins each motor briefly and measures vibration to catch
 *    a missing / broken / loose prop. HARD GATE — a fail aborts the flight.
 *  - Battery-under-load test: spins the motors and checks voltage sag. Logged
 *    as OK or WARN only; it does NOT block flight.
 *
 * Runs after preflight, before the countdown, and waits for the motors to go
 * fully still afterwards so the countdown/takeoff begins from a stable state.
 * Returns true if the propeller test passed (safe to fly).
 * ========================================================================= */
#define PROP_TEST_FINISHED_BIT  0x80u   /* health.c sets bit 7 when prop test done */
#define PROP_TEST_ALL_PASS      0x0Fu   /* bits 0..3 = M1..M4 each passed          */
#define PROP_TEST_TIMEOUT_MS    8000u
/* Vibration band for a healthy, spinning prop, calibrated from this drone's
 * measured per-motor values:
 *   M1=8.89  M2=1.81  M3=15.49  (spinning, healthy)   M4=0.01 (NOT spinning)
 * LOW catches a dead / missing prop (reads ~0), set above M4's 0.01 but well
 * below the slowest healthy motor (M2=1.81). HIGH is kept generous so a
 * healthy-but-buzzy motor (M3=15.49) is not false-failed. Both are live-tunable
 * via health.propTestThreshold (high) and health.propTestThresholdL (low). */
#define PROP_TEST_LOW_THRESH    0.5f
#define PROP_TEST_HIGH_THRESH   50.0f
#define BAT_TEST_WAIT_MS        3000u   /* battery test has no "done" flag — fixed wait */
#define MOTOR_SETTLE_MS         1500u   /* let props stop fully before the countdown    */

static bool runHealthTests(void)
{
  paramVarId_t pThresh = paramGetVarId("health", "propTestThreshold");
  paramVarId_t pThreshL = paramGetVarId("health", "propTestThresholdL");
  paramVarId_t pStart  = paramGetVarId("health", "startPropTest");
  paramVarId_t bStart  = paramGetVarId("health", "startBatTest");
  logVarId_t   mPass   = logGetVarId("health", "motorPass");
  logVarId_t   bPass   = logGetVarId("health", "batteryPass");

  /* If the firmware health module isn't available, don't false-fail — just
   * skip the tests and let the rest of preflight stand. */
  if (!PARAM_VARID_IS_VALID(pStart) || !logVarIdIsValid(mPass)) {
    DEBUG_PRINT("Health: test module unavailable — skipping prop/battery test\n");
    return true;
  }

  /* ---- Propeller test (hard gate) ---- */
  DEBUG_PRINT("Health: propeller test (motors will spin briefly)...\n");
  if (PARAM_VARID_IS_VALID(pThresh)) {
    paramSetFloat(pThresh, PROP_TEST_HIGH_THRESH);   /* enable pass/fail judging */
  }
  if (PARAM_VARID_IS_VALID(pThreshL)) {
    paramSetFloat(pThreshL, PROP_TEST_LOW_THRESH);   /* fail a non-spinning motor */
  }
  if (PARAM_VARID_IS_VALID(pStart)) {
    paramSetInt(pStart, 1);
  }

  uint32_t waited = 0u;
  uint8_t  motorPass = 0u;
  while (waited < PROP_TEST_TIMEOUT_MS) {
    vTaskDelay(M2T(100));
    waited += 100u;
    motorPass = (uint8_t)logGetUint(mPass);
    if (motorPass & PROP_TEST_FINISHED_BIT) break;   /* test finished */
  }

  if (!(motorPass & PROP_TEST_FINISHED_BIT)) {
    DEBUG_PRINT("Health: propeller test did not finish (timeout)\n");
    return false;
  }
  if ((motorPass & PROP_TEST_ALL_PASS) != PROP_TEST_ALL_PASS) {
    DEBUG_PRINT("Health: PROPELLER TEST FAILED (motorPass=0x%02x) — aborting\n",
                motorPass);
    return false;
  }
  DEBUG_PRINT("Health: propeller test PASSED (all 4 motors)\n");

  /* ---- Battery-under-load test (log only, no gate) ---- */
  DEBUG_PRINT("Health: battery-under-load test...\n");
  if (PARAM_VARID_IS_VALID(bStart)) {
    paramSetInt(bStart, 1);
    vTaskDelay(M2T(BAT_TEST_WAIT_MS));
    if ((uint8_t)logGetUint(bPass)) {
      DEBUG_PRINT("Health: battery OK under load\n");
    } else {
      DEBUG_PRINT("Health: WARNING — battery sags under load (still flying)\n");
    }
  }

  /* Let the props come to a complete stop before the countdown begins. */
  vTaskDelay(M2T(MOTOR_SETTLE_MS));
  return true;
}

/* Shared by the START and SCAN dispatch below — both remote commands carry
 * an optional hoverHeight override applied the same way. */
static void applyHoverHeightOverride(float hoverHeight)
{
  if (hoverHeight > 0.05f) {
    paramVarId_t hoverId = paramGetVarId("flyCtrl", "hoverH");
    if (PARAM_VARID_IS_VALID(hoverId)) {
      paramSetFloat(hoverId, hoverHeight);
      DEBUG_PRINT("Remote command: hover height set to %.2f m\n", (double)hoverHeight);
    }
  }
}

/* =========================================================================
 * Main app entry point
 * ========================================================================= */

void appMain(void)
{
  vTaskDelay(M2T(BOOT_DELAY_MS));
  systemWaitStart();

  signalsInit();   /* start the independent LED + sound tasks */
  tofStreamInit(); /* broadcast both ToF frames over CRTP for the ground station */
  cmdLinkInit();   /* listen for remote START/STOP/ESTOP commands */

  DEBUG_PRINT("Matrix ToF avoidance starting\n");

  /* ------------------------------------------------------------------ */
  /* STEP 1 — Preflight safety gate                                      */
  /*   Charger, battery, orientation, front sensor, estimator, canFly.   */
  /*   Any failure → error code (red blinks + beeps, 3x) then idle — the  */
  /*   drone stays powered on so it can be inspected without a power cycle.*/
  /* ------------------------------------------------------------------ */

  PreflightResult pf = preflightCheck();
  if (pf != PREFLIGHT_OK) {
    errorAndIdle((uint8_t)pf);   /* does not return */
  }

  /* Cap how fast the drone is allowed to move vertically. This limits the
   * climb/descent ADJUSTMENT speed only — it does NOT touch the height sensor.
   * When the down sensor sees an object and the height estimate bumps, the
   * controller can now only correct at this rate, so the drone rises and falls
   * gently instead of snapping. Our planned climbs are 0.3 m/s, well under it,
   * so normal flight is unaffected. (Firmware floors zVelMax at 0.5 m/s.) */
  paramVarId_t zVelId = paramGetVarId("posCtlPid", "zVelMax");
  if (PARAM_VARID_IS_VALID(zVelId)) {
    paramSetFloat(zVelId, 0.5f);
    DEBUG_PRINT("Vertical speed capped at 0.5 m/s\n");
  }

  /* Back sensor is optional — note its presence but never block on it */
  if (waitForSensor(MATRIX_TOF_SENSOR_BACKWARD, 500u)) {
    DEBUG_PRINT("Back sensor present\n");
  } else {
    DEBUG_PRINT("Back sensor absent — flying with front only\n");
  }

  /* ------------------------------------------------------------------ */
  /* STEP 1b — On-ground health tests (props gate, battery warn).        */
  /*   Runs BEFORE the countdown and settles the motors first, so the    */
  /*   countdown/takeoff starts from a stable, verified state.           */
  /* ------------------------------------------------------------------ */

  if (!runHealthTests()) {
    errorAndIdle((uint8_t)PREFLIGHT_FAIL_PROPTEST);   /* does not return */
  }

  /* ------------------------------------------------------------------ */
  /* STEP 1c onward — repeats forever: wait for START or SCAN, fly, land, */
  /*   repeat. The drone NEVER launches on its own: preflight/health      */
  /*   checks only prove it is safe to fly, they do not authorise         */
  /*   takeoff. A ground-station operator must send a command before each */
  /*   countdown:                                                        */
  /*     START — forward flight, obstacle avoidance, return to base.      */
  /*     SCAN  — takeoff, one full in-place 360-deg spin, land. No        */
  /*             avoidFlightRun()/tofProcessFrame() involved at all — a   */
  /*             scan flight never calls into the obstacle-avoidance      */
  /*             path, by construction, not just by skipping a step.      */
  /*   After landing, control returns to ARMED instead of going idle —    */
  /*   fly again as many times as you like without a power cycle. The     */
  /*   wait has no timeout: the drone stays ARMED and waits as long as it */
  /*   takes, and never gives up or powers itself off on a successful     */
  /*   landing.                                                          */
  /* ------------------------------------------------------------------ */

  for (;;) {
    DEBUG_PRINT("Armed — waiting for remote START/SCAN command...\n");
    gAppStatus = APP_STATUS_ARMED;
    signalsLed(LED_PAT_WAITING);

    AppStartParams startParams;
    AppScanParams  scanParams;
    bool isScan = false;
    for (;;) {
      if (cmdLinkPollStart(&startParams)) { isScan = false; break; }
      if (cmdLinkPollScan(&scanParams))   { isScan = true;  break; }
      vTaskDelay(M2T(100));
    }

    uint32_t maxFlightMs = 0u;
    if (isScan) {
      DEBUG_PRINT("SCAN received — beginning scan sequence\n");
      applyHoverHeightOverride(scanParams.hoverHeight);
    } else {
      DEBUG_PRINT("START received — beginning flight sequence\n");
      applyHoverHeightOverride(startParams.hoverHeight);
      maxFlightMs = (startParams.flightDurationSec > 0u)
                        ? (uint32_t)startParams.flightDurationSec * 1000u
                        : 0u;   /* 0 = no limit, run the full choreography */
    }

    /* STEP 2 — Countdown (the tune lasts 5 s; LED animates on its task) */
    DEBUG_PRINT("Countdown\n");
    signalsLed(LED_PAT_COUNTDOWN);
    signalsTune(TUNE_COUNTDOWN);
    waitTuneDone();

    /* STEP 3 — Clear to fly (wait for it to finish so motors are quiet) */
    DEBUG_PRINT("CLEAR TO FLY\n");
    signalsTune(TUNE_CLEAR);
    waitTuneDone();

    /* STEP 4 — Smooth takeoff */
    signalsLed(LED_PAT_FLYING);   /* LED heartbeat runs on its own task */
    flyTakeOff();

    if (isScan) {
      /* STEP 5 (SCAN) — one full in-place 360-deg spin, then land.
       * Deliberately does NOT call avoidFlightRun(): a scan flight never
       * reads tof_process.c's decision logic, it only spins in place and
       * lets tof_stream.c broadcast the raw sensor frames for the ground
       * station to reconstruct into a map. */
      flyScanSpin(scanParams.spinRateDegS);
      flyLand();
    } else {
      /* STEP 5 (START) — Drive forward, avoiding obstacles with the
       * forward ToF sensor, for maxFlightMs (or indefinitely if 0 —
       * STOP/ESTOP end it). Then return to the takeoff spot and land.
       * See avoid_flight.c for the three phases this runs internally. */
      avoidFlightRun(maxFlightMs);
    }

    /* A tumble/crash is the one failure allowed to end the re-arm loop —
     * the motion calls already bailed out and the supervisor cut the
     * motors, so flying again without inspecting the drone isn't safe.
     * errorAndIdle() signals the error 3x then idles, still powered on. */
    if (flyCrashed()) {
      errorAndIdle((uint8_t)PREFLIGHT_FAIL_CRASH);      /* does not return */
    }

    signalsLed(LED_PAT_DONE);
    signalsTune(TUNE_DONE);
    waitTuneDone();

    DEBUG_PRINT("Landed — back to armed, ready to fly again\n");
    gAppStatus = APP_STATUS_LANDED;   /* momentary — the loop sets ARMED again immediately */
  }
}

/* =========================================================================
 * Logging — lets the dashboard show ARMED / FAILED(reason) instead of
 * parsing console text.
 * ========================================================================= */

LOG_GROUP_START(app)
LOG_ADD(LOG_UINT8, armed,      &gAppStatus)
LOG_ADD(LOG_UINT8, failReason, &gFailReason)
LOG_GROUP_STOP(app)
