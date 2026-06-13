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
  FLY_STATE_IDLE    = 0,
  FLY_STATE_FLYING  = 1,
  FLY_STATE_LANDING = 2,
} FlyState;

/** Initiate takeoff to the configured hover height.  Blocks until stable. */
void flyTakeOff(void);

/** Initiate landing sequence.  Blocks until motors are stopped. */
void flyLand(void);

/**
 * Apply one velocity command.  Must be called from the control loop while
 * in FLY_STATE_FLYING.
 * @return current FlyState (changes to IDLE if auto-land triggered)
 */
FlyState flyApplyCommand(FlyCommand cmd);

/** Returns the current flight state. */
FlyState flyGetState(void);

/**
 * Emergency abort: descend as fast as safely allowed and stop motors.
 * Safe to call from any state — no-op if already IDLE.
 */
void flyAbort(void);
