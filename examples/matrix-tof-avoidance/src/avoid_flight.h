/**
 * avoid_flight.h: v1 autonomous flight — drive forward, avoid obstacles
 * using the forward ToF sensor, for a given duration, then return to the
 * takeoff spot and land.
 *
 * Call after flyTakeOff(). Blocks until landed (either normally, or early
 * via a crash/remote STOP/remote ESTOP — fly_control's own per-step guard
 * handles those and this function simply notices flyGetState() is no
 * longer FLYING and returns without repeating the landing).
 */

#pragma once

#include <stdint.h>

/** durationMs == 0 means drive forward until STOP/ESTOP (no time limit). */
void avoidFlightRun(uint32_t durationMs);
