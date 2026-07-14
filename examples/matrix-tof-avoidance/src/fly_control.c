/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Copyright (C) 2024 Bitcraze AB
 *
 * fly_control.c: Takeoff / landing / velocity setpoint generation.
 */

#include "fly_control.h"

#include <string.h>
#include <math.h>

#include "FreeRTOS.h"
#include "task.h"

#include "commander.h"
#include "estimator_kalman.h"
#include "supervisor.h"
#include "log.h"
#include "param.h"
#include "pm.h"
#include "debug.h"

#include "cmd_link.h"

#define DEBUG_MODULE "FLYCTL"

/* =========================================================================
 * Tunable parameters
 * ========================================================================= */

static float cfgHoverHeight  = 0.6f;    /* takeoff target height [m]        */
static float cfgTakeoffSpeed = 0.30f;   /* ascent speed [m/s] (smooth)      */
static float cfgLandSpeed    = 0.15f;   /* descent speed [m/s] (slow/smooth)*/
static float cfgSpinRate     = 7.5f;    /* yaw rate [deg/s] — very slow on purpose:
                                           the Flow deck's optical flow drifts
                                           under fast yaw, making the drone
                                           wander. Lower = steadier/precise.   */
static float cfgSpinAngle    = 90.0f;   /* how far each "spin" turns [deg]    */
static float cfgStartHeight  = 0.10f;   /* first liftoff height [m]         */

/* Forward-avoid flight params (flyApplyCommand). This is a stability demo,
 * not a speed demo — kept deliberately gentle. cfgMaxNegAx stays high: fast
 * braking in front of an obstacle is a safety feature, not a "speed" knob. */
static float cfgMaxVx        = 0.4f;
static float cfgMaxYawRate   = 30.f;
static float cfgMaxVz        = 0.3f;
static float cfgMaxAx        = 0.6f;
static float cfgMaxNegAx     = 10.0f;
static float cfgHeightBand   = 0.05f;
static float cfgHeightCorr   = 0.05f;
static uint16_t cfgFlyTimeSec = 0u;

/* =========================================================================
 * Fixed limits
 * ========================================================================= */

#define MAX_HEIGHT         1.6f
#define MIN_HEIGHT         0.1f
#define LANDING_HEIGHT     0.07f

/* Must match avoid_flight.c's AVOID_RATE_HZ — this is the rate
 * flyApplyCommand() is actually called at, and it's what the
 * acceleration-limit math below (maxAccStep/maxDecStep) assumes. */
#define TOF_PERIOD_S       (1.0f / 2.0f)

#define STEP_MS            20u           /* 50 Hz setpoint stream            */
#define STEP_S             (STEP_MS / 1000.0f)
#define SETTLE_MS          400u
#define PRELAND_DELAY_MS   500u

#define RETURN_SPEED          0.3f       /* slow forward-flight speed home [m/s] */
#define RETURN_TRANSIT_HEIGHT 0.35f      /* low, controlled height for the return leg [m] */
#define RETURN_ARRIVE_TOL     0.15f      /* close enough to home to stop translating [m] */
#define RETURN_MAX_S          30u        /* safety cap on the drive-home phase [s] */
#define ROTATE_TOLERANCE_DEG  3.0f
/* Worst case is a 180 deg turn. At cfgSpinRate's default 7.5 deg/s that's
 * 24s — the previous 20s cap could time out BEFORE actually facing home,
 * leaving flyReturnToBase() flying off in the wrong direction. 35s covers
 * a full 180 deg turn even if cfgSpinRate is tuned slower than default. */
#define ROTATE_MAX_S          35u        /* safety cap on any in-place rotation [s] */

/* =========================================================================
 * State
 * ========================================================================= */

/* uint8_t (not FlyState) so it can be exposed directly to the log system
 * below without a shadow variable — the enum values all fit in a byte. */
static uint8_t   state        = FLY_STATE_IDLE;
static float     currentH     = 0.f;
static float     prevVx       = 0.f;
static uint32_t  flightStartMs = 0u;

/* Pose held fixed during the choreography so there is no lateral drift. */
static float     holdX        = 0.f;
static float     holdY        = 0.f;
static float     holdYaw      = 0.f;

/* The heading at the very first liftoff. holdYaw gets refreshed after every
 * spin, but takeoffYaw never changes — it's what landing restores to at the
 * end, regardless of which way the choreography left the drone facing. */
static float     takeoffYaw   = 0.f;

/* =========================================================================
 * Helpers
 * ========================================================================= */

static uint32_t nowMs(void)
{
  return (uint32_t)(xTaskGetTickCount() / portTICK_RATE_MS);
}

static void sendPositionSetpoint(float x, float y, float z, float yaw)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  sp.mode.x   = modeAbs;
  sp.mode.y   = modeAbs;
  sp.mode.z   = modeAbs;
  sp.mode.yaw = modeAbs;
  sp.position.x   = x;
  sp.position.y   = y;
  sp.position.z   = z;
  sp.attitude.yaw = yaw;
  commanderSetSetpoint(&sp, 3);
}

static void sendVelocitySetpoint(float vx, float vy, float z, float yawRate)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  sp.mode.x   = modeVelocity;
  sp.mode.y   = modeVelocity;
  sp.mode.z   = modeAbs;
  sp.mode.yaw = modeVelocity;
  sp.velocity.x        = vx;
  sp.velocity.y        = vy;
  sp.position.z        = z;
  sp.attitudeRate.yaw  = yawRate;
  sp.velocity_body     = true;
  commanderSetSetpoint(&sp, 3);
}

/* Hold an absolute x/y/z position while commanding a yaw RATE. This rotates
 * the drone in place: position control prevents lateral drift, and the yaw
 * rate gives a continuous, wrap-free spin (absolute-yaw stepping would fight
 * the controller's shortest-path logic near ±180°). */
static void sendSpinSetpoint(float x, float y, float z, float yawRate)
{
  setpoint_t sp;
  memset(&sp, 0, sizeof(sp));
  sp.mode.x   = modeAbs;
  sp.mode.y   = modeAbs;
  sp.mode.z   = modeAbs;
  sp.mode.yaw = modeVelocity;
  sp.position.x       = x;
  sp.position.y       = y;
  sp.position.z       = z;
  sp.attitudeRate.yaw = yawRate;
  commanderSetSetpoint(&sp, 3);
}

/* =========================================================================
 * Crash safety
 *
 * The firmware supervisor already cuts the motors the instant it detects a
 * tumble/crash (it returns false from supervisorAreMotorsAllowedToRun(), so
 * the stabilizer calls motorsStop()). This guard lets the choreography react
 * just as fast: every motion loop calls flyControlGuard() each step; on a crash
 * it relaxes our setpoint priority, marks the flight aborted, and returns true
 * so the loop bails out immediately instead of fighting a downed drone.
 * ========================================================================= */
static volatile bool gCrashed = false;

bool flyCrashed(void)
{
  return gCrashed;
}

/* Checked every step of every motion loop below (takeoff, climb, spin, go-to-
 * height, land): crash/tumble, remote ESTOP, then remote STOP, in that
 * priority order. Whichever one fires takes over the flight (flyAbort() or
 * flyLand()) and returns true so the calling loop bails out immediately —
 * since flyLand()/flyAbort() are ordinary nested calls in the same task,
 * this is safe with no extra synchronisation. */
static bool flyControlGuard(void)
{
  if (gCrashed) return true;

  if (supervisorIsCrashed() || supervisorIsTumbled()) {
    gCrashed = true;
    commanderRelaxPriority();      /* stop forcing setpoints onto a downed drone */
    /* Hard kill: disarm so the motors stop and STAY stopped. Without this the
     * supervisor can re-allow the motors once the drone settles on the ground
     * and they would spin back up — dangerous. Disarming locks them off until
     * the next power cycle. */
    supervisorRequestArming(false);
    state    = FLY_STATE_IDLE;
    currentH = 0.f;
    DEBUG_PRINT("CRASH/TUMBLE detected — disarmed, motors locked off\n");
    return true;
  }

  if (cmdLinkEstopRequested()) {
    cmdLinkClear();
    DEBUG_PRINT("Remote ESTOP — landing immediately from current position\n");
    flyAbort();
    return true;
  }

  if (cmdLinkStopRequested()) {
    cmdLinkClear();
    DEBUG_PRINT("Remote STOP — returning to start and landing\n");
    flyLand();
    return true;
  }

  return false;
}

/* Signed shortest angular difference target-current, wrapped to [-180,180]. */
static float angleDiffDeg(float targetDeg, float currentDeg)
{
  float d = fmodf(targetDeg - currentDeg + 540.f, 360.f) - 180.f;
  return d;
}

/* Rotate in place (position held at x/y/z) until facing targetYawDeg, within
 * ROTATE_TOLERANCE_DEG. Used by flyReturnToBase() to aim at home and then
 * restore the original takeoff heading. Returns false if flyControlGuard()
 * took over (crash/STOP/ESTOP) — caller should stop what it was doing. */
static bool rotateToYaw(float targetYawDeg, float x, float y, float z)
{
  uint32_t maxSteps = (ROTATE_MAX_S * 1000u) / STEP_MS;

  for (uint32_t i = 0; i < maxSteps; i++) {
    if (flyControlGuard()) return false;

    float curYaw = logGetFloat(logGetVarId("stateEstimate", "yaw"));
    float diff   = angleDiffDeg(targetYawDeg, curYaw);
    if (fabsf(diff) <= ROTATE_TOLERANCE_DEG) break;

    float rate = (diff > 0.f) ? cfgSpinRate : -cfgSpinRate;
    sendSpinSetpoint(x, y, z, rate);
    vTaskDelay(M2T(STEP_MS));
  }

  /* Stop the rotation and settle */
  uint32_t settleSteps = (SETTLE_MS / STEP_MS);
  for (uint32_t i = 0; i < settleSteps; i++) {
    if (flyControlGuard()) return false;
    sendSpinSetpoint(x, y, z, 0.f);
    vTaskDelay(M2T(STEP_MS));
  }
  return true;
}

/* =========================================================================
 * Public API
 * ========================================================================= */

void flyTakeOff(void)
{
  vTaskDelay(M2T(PRELAND_DELAY_MS));

  /* Capture the pose to hold throughout: current x/y and heading. The
   * estimator was already reset and converged during preflight, so we do NOT
   * re-init it here (that would zero the position mid-stream). */
  point_t pos;
  memset(&pos, 0, sizeof(pos));
  estimatorKalmanGetEstimatedPos(&pos);
  holdX      = pos.x;
  holdY      = pos.y;
  holdYaw    = logGetFloat(logGetVarId("stateEstimate", "yaw"));
  takeoffYaw = holdYaw;   /* remember the original heading for landing */

  state         = FLY_STATE_FLYING;
  flightStartMs = nowMs();
  prevVx        = 0.f;

  /* Smooth constant-velocity ascent from the initial liftoff height to the
   * hover target. The position controller eases each small step, so the climb
   * looks fluid. */
  float dz = cfgTakeoffSpeed * STEP_S;           /* metres per step */
  for (float z = cfgStartHeight; z < cfgHoverHeight; z += dz) {
    if (flyControlGuard()) return;
    sendPositionSetpoint(holdX, holdY, z, holdYaw);
    vTaskDelay(M2T(STEP_MS));
  }

  /* Settle at hover before the next move */
  uint32_t settleSteps = (SETTLE_MS / STEP_MS);
  for (uint32_t i = 0; i < settleSteps; i++) {
    sendPositionSetpoint(holdX, holdY, cfgHoverHeight, holdYaw);
    vTaskDelay(M2T(STEP_MS));
  }

  currentH = cfgHoverHeight;
  DEBUG_PRINT("Airborne and hovering at %.2f m\n", (double)cfgHoverHeight);
}

/* Shared by flySpin360() (choreography, angle/rate from cfgSpinAngle/
 * cfgSpinRate) and flyScanSpin() (sensor scan, always the full 360 deg
 * regardless of cfgSpinAngle). Behaviour for flySpin360()'s existing
 * callers is unchanged — it now just calls this with the same values it
 * used to compute inline. */
static void spinInPlace(float angleDeg, float rateDegS)
{
  if (state != FLY_STATE_FLYING) return;

  float rate = rateDegS;
  if (rate < 5.0f)   rate = 5.0f;     /* keep it sane / smooth */
  if (rate > 120.0f) rate = 120.0f;

  float angle = angleDeg;
  if (angle < 10.0f)  angle = 10.0f;
  if (angle > 360.0f) angle = 360.0f;

  DEBUG_PRINT("Spinning %.0f deg at %.0f deg/s\n", (double)angle, (double)rate);

  float    durationS = angle / rate;
  uint32_t steps     = (uint32_t)(durationS / STEP_S);

  /* Spin in place at whatever altitude we are currently holding. */
  float z = (currentH > MIN_HEIGHT) ? currentH : cfgHoverHeight;

  for (uint32_t i = 0; i < steps; i++) {
    if (flyControlGuard()) return;
    sendSpinSetpoint(holdX, holdY, z, rate);
    vTaskDelay(M2T(STEP_MS));
  }

  /* Stop the rotation and settle, holding position with zero yaw rate */
  uint32_t settleSteps = (SETTLE_MS / STEP_MS);
  for (uint32_t i = 0; i < settleSteps; i++) {
    sendSpinSetpoint(holdX, holdY, z, 0.0f);
    vTaskDelay(M2T(STEP_MS));
  }

  /* Refresh held heading after the spin so landing keeps it steady */
  holdYaw = logGetFloat(logGetVarId("stateEstimate", "yaw"));
  DEBUG_PRINT("Spin complete\n");
}

void flySpin360(void)
{
  spinInPlace(cfgSpinAngle, cfgSpinRate);
}

void flyScanSpin(float spinRateDegS)
{
  float rate = (spinRateDegS > 0.0f) ? spinRateDegS : cfgSpinRate;
  spinInPlace(360.0f, rate);
}

void flyClimbToCeiling(void)
{
  if (state != FLY_STATE_FLYING) return;

  state = FLY_STATE_CLIMB_TO_CEILING;
  DEBUG_PRINT("Climbing to ceiling at %.2f m/s\n", (double)cfgTakeoffSpeed);

  /* Smooth constant-velocity ascent from current height, monitoring TOF
   * for ceiling detection. Stop and land when ceiling is detected. */
  float dz = cfgTakeoffSpeed * STEP_S;  /* metres per step */
  float z = currentH;

  uint8_t detDiv = 0u;
  while (z < MAX_HEIGHT) {
    if (flyControlGuard()) return;
    sendPositionSetpoint(holdX, holdY, z, holdYaw);
    vTaskDelay(M2T(STEP_MS));

    /* Refresh ceiling/ground detection from the live front sensor, then
     * check it (tofProcessFrame() is otherwise not called in this mode).
     * Run it at ~12 Hz, not every 50 Hz setpoint step — the blob detection is
     * CPU-heavy and must not starve the radio/stabilizer tasks. */
    if ((detDiv++ % 4u) == 0u) {
      tofUpdateDetection();
    }
    if (tofGetCeilingDetected()) {
      DEBUG_PRINT("Ceiling detected at %.2f m\n", (double)z);
      currentH = z;
      break;
    }

    z += dz;
  }

  if (z >= MAX_HEIGHT) {
    DEBUG_PRINT("Reached maximum altitude %.2f m\n", (double)MAX_HEIGHT);
    currentH = MAX_HEIGHT;
  }

  /* Maneuver complete — back to the normal flying state so the subsequent
   * spins and height moves are not skipped by their FLY_STATE_FLYING guard. */
  state = FLY_STATE_FLYING;
}

void flyGoToHeight(float targetHeight)
{
  if (state != FLY_STATE_FLYING) return;

  DEBUG_PRINT("Going to height %.2f m\n", (double)targetHeight);

  /* Smooth ascent or descent to target height */
  float dz = cfgTakeoffSpeed * STEP_S;  /* metres per step */
  float z = currentH;

  if (targetHeight > z) {
    /* Ascending */
    while (z < targetHeight && z < MAX_HEIGHT) {
      if (flyControlGuard()) return;
      sendPositionSetpoint(holdX, holdY, z, holdYaw);
      vTaskDelay(M2T(STEP_MS));
      z += dz;
    }
  } else {
    /* Descending */
    while (z > targetHeight && z > MIN_HEIGHT) {
      if (flyControlGuard()) return;
      sendPositionSetpoint(holdX, holdY, z, holdYaw);
      vTaskDelay(M2T(STEP_MS));
      z -= dz;
    }
  }

  /* Settle at target height */
  uint32_t settleSteps = (SETTLE_MS / STEP_MS);
  for (uint32_t i = 0; i < settleSteps; i++) {
    sendPositionSetpoint(holdX, holdY, targetHeight, holdYaw);
    vTaskDelay(M2T(STEP_MS));
  }

  currentH = targetHeight;
  DEBUG_PRINT("Reached height %.2f m\n", (double)targetHeight);
}

void flyLand(void)
{
  /* Already on the ground (e.g. a STOP/ESTOP already landed it) — nothing
   * to do. Without this guard, currentH==0 would make the descent loop
   * below think it needs to drop from cfgHoverHeight and re-take control
   * of an idle, disarmed drone. */
  if (state == FLY_STATE_IDLE) return;

  state = FLY_STATE_LANDING;
  DEBUG_PRINT("Landing slowly at %.2f m/s\n", (double)cfgLandSpeed);

  /* Slow, smooth constant-velocity descent from the current height down to
   * the cut-off height, holding x/y so it drops straight down. Yaw is left
   * free here — we track whatever heading the drone already has instead of
   * fighting it back to holdYaw (which may be a stale post-spin value).
   * Only position matters on the way down. */
  float startZ = currentH > 0.f ? currentH : cfgHoverHeight;
  float dz     = cfgLandSpeed * STEP_S;          /* metres per step */

  for (float z = startZ; z > LANDING_HEIGHT; z -= dz) {
    if (flyControlGuard()) return;
    float yawNow = logGetFloat(logGetVarId("stateEstimate", "yaw"));
    sendPositionSetpoint(holdX, holdY, z, yawNow);
    vTaskDelay(M2T(STEP_MS));
  }

  /* Final settle: only x/y matters at touchdown, not heading — no need to
   * fight the yaw back to takeoffYaw here. Left commented out rather than
   * deleted in case this is revisited later. */
  uint32_t touchSteps = (PRELAND_DELAY_MS / STEP_MS);
  for (uint32_t i = 0; i < touchSteps; i++) {
    float yawNow = logGetFloat(logGetVarId("stateEstimate", "yaw"));
    sendPositionSetpoint(holdX, holdY, LANDING_HEIGHT, yawNow);
    // sendPositionSetpoint(holdX, holdY, LANDING_HEIGHT, takeoffYaw);
    vTaskDelay(M2T(STEP_MS));
  }

  /* Hand control back to the commander and stop the motors */
  commanderRelaxPriority();
  vTaskDelay(M2T(200));

  currentH = 0.f;
  prevVx   = 0.f;
  state    = FLY_STATE_IDLE;
  DEBUG_PRINT("Landed\n");
}

/*
 * Return-to-base, four deliberate phases (replaces the old single-shot
 * straight-line teleport, which felt fast and uncontrolled):
 *   1. Descend to a low, controlled transit height first.
 *   2. Rotate in place to face home (nose points at holdX/holdY).
 *   3. Fly forward, slowly, until close to home — no sideways/backward
 *      motion, just a normal slow cruise now that it's aimed correctly.
 *   4. Rotate back to the original takeoff heading.
 * No obstacle avoidance on this leg — v1 only has a forward sensor, and by
 * phase 3 it IS facing forward along the return path, but this still trusts
 * position control/open space rather than re-running avoidance.
 */
void flyReturnToBase(void)
{
  if (state != FLY_STATE_FLYING) return;

  point_t pos;
  memset(&pos, 0, sizeof(pos));
  estimatorKalmanGetEstimatedPos(&pos);

  float dist = sqrtf((holdX - pos.x) * (holdX - pos.x) + (holdY - pos.y) * (holdY - pos.y));
  DEBUG_PRINT("Return: %.2f m from base\n", (double)dist);

  /* ---- 1. Descend to a low transit height ---------------------------- */
  float transitH = (RETURN_TRANSIT_HEIGHT < currentH) ? RETURN_TRANSIT_HEIGHT : currentH;
  if (transitH < MIN_HEIGHT) transitH = MIN_HEIGHT;

  DEBUG_PRINT("Return: descending to %.2f m\n", (double)transitH);
  {
    float dz = cfgLandSpeed * STEP_S;
    for (float z = currentH; z > transitH; z -= dz) {
      if (flyControlGuard()) return;
      float yawNow = logGetFloat(logGetVarId("stateEstimate", "yaw"));
      sendPositionSetpoint(pos.x, pos.y, z, yawNow);
      vTaskDelay(M2T(STEP_MS));
    }
    currentH = transitH;
  }

  /* ---- 2. Rotate to face home ------------------------------------------ */
  estimatorKalmanGetEstimatedPos(&pos);
  float bearingDeg = atan2f(holdY - pos.y, holdX - pos.x) * (180.f / (float)M_PI);
  DEBUG_PRINT("Return: rotating to face home (bearing %.0f deg)\n", (double)bearingDeg);
  if (!rotateToYaw(bearingDeg, pos.x, pos.y, currentH)) return;

  /* ---- 3. Fly home slowly, facing forward ------------------------------ */
  DEBUG_PRINT("Return: flying home at %.2f m/s\n", (double)RETURN_SPEED);
  uint32_t maxSteps = (RETURN_MAX_S * 1000u) / STEP_MS;
  for (uint32_t i = 0; i < maxSteps; i++) {
    if (flyControlGuard()) return;

    estimatorKalmanGetEstimatedPos(&pos);
    float remaining = sqrtf((holdX - pos.x) * (holdX - pos.x) + (holdY - pos.y) * (holdY - pos.y));
    if (remaining <= RETURN_ARRIVE_TOL) break;

    sendVelocitySetpoint(RETURN_SPEED, 0.f, currentH, 0.f);  /* body-frame forward, no yaw drift */
    vTaskDelay(M2T(STEP_MS));
  }

  /* Settle precisely over home before rotating back */
  uint32_t settleSteps = (SETTLE_MS / STEP_MS);
  for (uint32_t i = 0; i < settleSteps; i++) {
    if (flyControlGuard()) return;
    float yawNow = logGetFloat(logGetVarId("stateEstimate", "yaw"));
    sendPositionSetpoint(holdX, holdY, currentH, yawNow);
    vTaskDelay(M2T(STEP_MS));
  }

  /* ---- 4. Rotate back to the original takeoff heading ------------------- */
  DEBUG_PRINT("Return: rotating back to takeoff heading\n");
  if (!rotateToYaw(takeoffYaw, holdX, holdY, currentH)) return;

  DEBUG_PRINT("Arrived back at base\n");
}

void flySpinIfGroundDetected(void)
{
  if (state != FLY_STATE_FLYING) return;

  tofUpdateDetection();
  if (tofGetGroundDetected()) {
    DEBUG_PRINT("Ground detected — spinning 360° before landing\n");
    flySpin360();
  } else {
    DEBUG_PRINT("No ground detected — skipping final spin\n");
  }
}

void flyAbort(void)
{
  if (state == FLY_STATE_IDLE) return;

  state = FLY_STATE_LANDING;
  DEBUG_PRINT("ABORT — emergency descent\n");

  point_t pos;
  memset(&pos, 0, sizeof(pos));
  estimatorKalmanGetEstimatedPos(&pos);

  /* Fast descent: 2 cm steps every 20 ms (~1 m/s down) */
  float yaw = logGetFloat(logGetVarId("stateEstimate", "yaw"));
  for (int32_t i = (int32_t)(pos.z * 100.f); i > (int32_t)(LANDING_HEIGHT * 100.f); i--) {
    sendPositionSetpoint(pos.x, pos.y, (float)i * 0.01f, yaw);
    vTaskDelay(M2T(20));
  }

  commanderRelaxPriority();
  vTaskDelay(M2T(200));

  currentH = 0.f;
  prevVx   = 0.f;
  state    = FLY_STATE_IDLE;
  DEBUG_PRINT("Abort landing complete\n");
}

FlyState flyApplyCommand(FlyCommand cmd)
{
  if (state != FLY_STATE_FLYING) return state;
  if (flyControlGuard()) return state;   /* crash / remote STOP / remote ESTOP */

  /* Auto-land conditions */
  bool timeout = (cfgFlyTimeSec > 0u) &&
                 ((nowMs() - flightStartMs) >= (uint32_t)cfgFlyTimeSec * 1000u);
  if (timeout || pmIsBatteryLow()) {
    flyLand();
    return state;
  }
  if (pmIsChargerConnected()) return state;  /* someone plugged it in */

  /* ---- Forward velocity with acceleration limits ---- */
  float vx = cmd.vx * cfgMaxVx;

  float dVx = vx - prevVx;
  float maxAccStep  = cfgMaxAx    * TOF_PERIOD_S;
  float maxDecStep  = cfgMaxNegAx * TOF_PERIOD_S;

  if (dVx >  maxAccStep) vx = prevVx + maxAccStep;
  if (dVx < -maxDecStep) vx = prevVx - maxDecStep;
  prevVx = vx;

  /* ---- Height with auto-correction ---- */
  float vz = cmd.vz * cfgMaxVz;
  currentH += vz * TOF_PERIOD_S;

  /* Drift back to hover height when no vertical command is active */
  if (fabsf(vz) < 0.01f && fabsf(currentH - cfgHoverHeight) > cfgHeightBand) {
    currentH += (currentH < cfgHoverHeight) ? cfgHeightCorr * TOF_PERIOD_S
                                            : -cfgHeightCorr * TOF_PERIOD_S;
  }

  if (currentH < MIN_HEIGHT) currentH = MIN_HEIGHT;
  if (currentH > MAX_HEIGHT) currentH = MAX_HEIGHT;

  /* ---- Yaw rate ---- */
  float yawRate = cmd.turn * cfgMaxYawRate;

  sendVelocitySetpoint(vx, 0.f, currentH, yawRate);
  return state;
}

void flyEmergencyBrake(void)
{
  if (state != FLY_STATE_FLYING) return;
  if (flyControlGuard()) return;   /* crash / remote STOP / remote ESTOP takes priority */

  sendVelocitySetpoint(0.f, 0.f, currentH, 0.f);
  prevVx = 0.f;   /* next flyApplyCommand() ramps up cleanly from a stop */
}

FlyState flyGetState(void)
{
  return (FlyState)state;
}

float flyGetCurrentHeight(void)
{
  return currentH;
}

/* =========================================================================
 * Parameters
 * ========================================================================= */

/* =========================================================================
 * Logging — lets a ground-station dashboard show flight state/height
 * without needing to poll params or guess from position alone.
 * ========================================================================= */

LOG_GROUP_START(flyCtrl)
LOG_ADD(LOG_UINT8, state,  &state)
LOG_ADD(LOG_FLOAT,  height, &currentH)
LOG_GROUP_STOP(flyCtrl)

PARAM_GROUP_START(flyCtrl)
PARAM_ADD(PARAM_FLOAT,  hoverH,    &cfgHoverHeight)
PARAM_ADD(PARAM_FLOAT,  takeoffV,  &cfgTakeoffSpeed)
PARAM_ADD(PARAM_FLOAT,  landV,     &cfgLandSpeed)
PARAM_ADD(PARAM_FLOAT,  spinRate,  &cfgSpinRate)
PARAM_ADD(PARAM_FLOAT,  spinAngle, &cfgSpinAngle)
PARAM_ADD(PARAM_FLOAT,  startH,    &cfgStartHeight)
PARAM_ADD(PARAM_FLOAT,  maxVx,     &cfgMaxVx)
PARAM_ADD(PARAM_FLOAT,  maxYaw,    &cfgMaxYawRate)
PARAM_ADD(PARAM_FLOAT,  maxVz,     &cfgMaxVz)
PARAM_ADD(PARAM_FLOAT,  maxAx,     &cfgMaxAx)
PARAM_ADD(PARAM_FLOAT,  maxNegAx,  &cfgMaxNegAx)
PARAM_ADD(PARAM_UINT16, flyTimeSec, &cfgFlyTimeSec)
PARAM_GROUP_STOP(flyCtrl)
