/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Copyright (C) 2024 Bitcraze AB
 *
 * fly_control.h: Takeoff / landing / velocity setpoint generation.
 *
 * Converts normalised FlyCommand values into Crazyflie setpoint_t structures
 * and manages a simple flight state machine (idle → flying → landed).
 */

#pragma once

#include <stdbool.h>
#include "tof_process.h"   /* FlyCommand */

typedef enum {
  FLY_STATE_IDLE              = 0,
  FLY_STATE_FLYING            = 1,
  FLY_STATE_LANDING           = 2,
  FLY_STATE_CLIMB_TO_CEILING  = 3,
} FlyState;

/** Initiate takeoff to the configured hover height.  Blocks until stable. */
void flyTakeOff(void);

/**
 * Rotate the drone 360 degrees in place: position-held on x/y/z at the
 * takeoff pose while yawing at a constant rate. Blocks until the rotation
 * completes. No-op unless currently FLY_STATE_FLYING.
 */
void flySpin360(void);

/**
 * Rotate the drone a full 360 degrees in place for a sensor scan —
 * independent of flyCtrl.spinAngle (which flySpin360() uses and the
 * choreography tunes to 90 deg per step; scan always sweeps the full
 * circle regardless of that setting). Position-held on x/y/z, yaws at
 * spinRateDegS (or flyCtrl.spinRate if spinRateDegS <= 0). Blocks until
 * the rotation completes. No-op unless currently FLY_STATE_FLYING.
 */
void flyScanSpin(float spinRateDegS);

/**
 * Climb smoothly until ceiling is detected (TOF). Does NOT land automatically.
 * Use after takeoff; follow with flySpin360() at ceiling height.
 */
void flyClimbToCeiling(void);

/**
 * Move to a specific altitude (ascending or descending).
 * Smooth motion with settling delay. Clamps to valid range [MIN_HEIGHT, MAX_HEIGHT].
 */
void flyGoToHeight(float targetHeight);

/** Initiate a slow, smooth landing sequence.  Blocks until motors stop. */
void flyLand(void);

/**
 * Return to the takeoff spot: descend to a low transit height, rotate to
 * face home, cruise back slowly, then rotate back to the original takeoff
 * heading. No obstacle avoidance on the way back (v1: only the forward
 * sensor exists). Blocks until arrived and settled. No-op unless currently
 * FLY_STATE_FLYING.
 */
void flyReturnToBase(void);

/**
 * Check if ground has been detected. If yes, spin 360° before landing.
 * Called just before landing to celebrate reaching the ground.
 */
void flySpinIfGroundDetected(void);

/**
 * Apply one velocity command.  Must be called from the control loop while
 * in FLY_STATE_FLYING.
 * @return current FlyState (changes to IDLE if auto-land triggered)
 */
FlyState flyApplyCommand(FlyCommand cmd);

/**
 * Immediately zero forward velocity (hard stop, current height/yaw held) —
 * bypasses flyApplyCommand()'s acceleration-limit smoothing entirely, for
 * a fast reflex layered on top of the normal decision rate. Resets the
 * accel-limiter's internal state so the next flyApplyCommand() ramps up
 * cleanly from a stop rather than fighting stale velocity history.
 * No-op unless currently FLY_STATE_FLYING (also respects the same crash/
 * STOP/ESTOP guard as every other motion primitive).
 */
void flyEmergencyBrake(void);

/** Returns the current flight state. */
FlyState flyGetState(void);

/** Returns the current altitude (height) in meters. */
float flyGetCurrentHeight(void);

/**
 * Emergency abort: descend as fast as safely allowed and stop motors.
 * Safe to call from any state — no-op if already IDLE.
 */
void flyAbort(void);

/**
 * True once a tumble/crash was detected mid-flight. The motion calls bail out
 * immediately when this trips (motors are already cut by the supervisor), so
 * the main app should check this after each step and go straight to shutdown.
 */
bool flyCrashed(void);
