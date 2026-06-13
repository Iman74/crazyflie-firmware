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
#include "log.h"
#include "param.h"
#include "pm.h"
#include "debug.h"

#define DEBUG_MODULE "FLYCTL"

/* =========================================================================
 * Tunable parameters
 * ========================================================================= */

static float cfgHoverHeight  = 0.6f;   /* takeoff target height [m]        */
static float cfgMaxVx        = 1.0f;   /* max forward speed [m/s]          */
static float cfgMaxYawRate   = 60.f;   /* max yaw rate [deg/s]             */
static float cfgMaxVz        = 0.5f;   /* max vertical speed [m/s]         */
static float cfgMaxAx        = 1.0f;   /* max forward accel [m/s²]         */
static float cfgMaxNegAx     = 10.0f;  /* max forward decel [m/s²]         */
/* Height band around hover target before auto-correction kicks in [m] */
static float cfgHeightBand   = 0.05f;
static float cfgHeightCorr   = 0.05f;  /* height correction step [m/s]     */
static uint16_t cfgFlyTimeSec = 0u;    /* 0 = fly indefinitely             */

/* =========================================================================
 * Fixed limits
 * ========================================================================= */

#define MAX_HEIGHT         1.2f
#define MIN_HEIGHT         0.2f
#define LANDING_HEIGHT     0.07f
#define TOF_PERIOD_S       (1.0f / 15.0f)

#define TAKEOFF_STEP_MS    30u
#define SETTLE_MS          300u
#define PRELAND_DELAY_MS   500u

/* =========================================================================
 * State
 * ========================================================================= */

static FlyState  state        = FLY_STATE_IDLE;
static float     currentH     = 0.f;
static float     prevVx       = 0.f;
static uint32_t  flightStartMs = 0u;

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

/* =========================================================================
 * Public API
 * ========================================================================= */

void flyTakeOff(void)
{
  vTaskDelay(M2T(PRELAND_DELAY_MS));

  estimatorKalmanInit();

  point_t pos;
  memset(&pos, 0, sizeof(pos));
  estimatorKalmanGetEstimatedPos(&pos);

  /* Ramp up from 0.3 m to cfgHoverHeight in 1 cm steps */
  uint32_t steps = (uint32_t)((cfgHoverHeight - 0.3f) * 100.f);
  for (uint32_t i = 0; i < steps; i++) {
    sendPositionSetpoint(pos.x, pos.y, 0.3f + (float)i * 0.01f, 0.f);
    vTaskDelay(M2T(TAKEOFF_STEP_MS));
  }

  currentH       = cfgHoverHeight;
  prevVx         = 0.f;
  flightStartMs  = nowMs();
  state          = FLY_STATE_FLYING;

  vTaskDelay(M2T(SETTLE_MS));
  DEBUG_PRINT("Airborne at %.2f m\n", (double)cfgHoverHeight);
}

void flyLand(void)
{
  state = FLY_STATE_LANDING;

  point_t pos;
  memset(&pos, 0, sizeof(pos));
  estimatorKalmanGetEstimatedPos(&pos);

  float yaw = logGetFloat(logGetVarId("stateEstimate", "yaw"));
  float h   = pos.z;

  /* Ramp down in 1 cm steps */
  for (int32_t i = (int32_t)(h * 100.f); i > (int32_t)(LANDING_HEIGHT * 100.f); i--) {
    sendPositionSetpoint(pos.x, pos.y, (float)i * 0.01f, yaw);
    vTaskDelay(M2T(40));
  }

  /* Hand control back to the commander and stop */
  commanderNotifySetpointsStop(0);
  vTaskDelay(M2T(200));

  currentH = 0.f;
  prevVx   = 0.f;
  state    = FLY_STATE_IDLE;
  DEBUG_PRINT("Landed\n");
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

  commanderNotifySetpointsStop(0);
  vTaskDelay(M2T(200));

  currentH = 0.f;
  prevVx   = 0.f;
  state    = FLY_STATE_IDLE;
  DEBUG_PRINT("Abort landing complete\n");
}

FlyState flyApplyCommand(FlyCommand cmd)
{
  if (state != FLY_STATE_FLYING) return state;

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

FlyState flyGetState(void)
{
  return state;
}

/* =========================================================================
 * Parameters
 * ========================================================================= */

PARAM_GROUP_START(flyCtrl)
PARAM_ADD(PARAM_FLOAT,  hoverH,    &cfgHoverHeight)
PARAM_ADD(PARAM_FLOAT,  maxVx,     &cfgMaxVx)
PARAM_ADD(PARAM_FLOAT,  maxYaw,    &cfgMaxYawRate)
PARAM_ADD(PARAM_FLOAT,  maxVz,     &cfgMaxVz)
PARAM_ADD(PARAM_FLOAT,  maxAx,     &cfgMaxAx)
PARAM_ADD(PARAM_FLOAT,  maxNegAx,  &cfgMaxNegAx)
PARAM_ADD(PARAM_UINT16, flyTimeSec, &cfgFlyTimeSec)
PARAM_GROUP_STOP(flyCtrl)
