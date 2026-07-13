/**
 * avoid_flight.c: v1 autonomous flight sequence.
 *
 * Three phases, run back-to-back:
 *   1. FORWARD + AVOID — drive forward at the ToF frame rate (15 Hz), letting
 *      tof_process.c's decide() steer around obstacles, for durationMs (or
 *      indefinitely if 0) or until STOP/ESTOP/crash lands the drone early.
 *   2. RETURN TO BASE — straight-line flight back to the takeoff x/y (no
 *      avoidance — see flyReturnToBase()'s comment for why).
 *   3. LAND — reuses fly_control's normal landing (yaw fixed at the ground).
 *
 * Each phase checks flyGetState() before starting the next: if fly_control's
 * own guard already landed the drone (crash, remote STOP, remote ESTOP),
 * the remaining phases are skipped rather than re-entered.
 */

#define DEBUG_MODULE "AVOID_FLIGHT"

#include "FreeRTOS.h"
#include "task.h"

#include "debug.h"

#include "matrix_tof_deck.h"
#include "tof_process.h"
#include "fly_control.h"
#include "avoid_flight.h"

#define AVOID_RATE_HZ    15u
#define AVOID_PERIOD_MS  (1000u / AVOID_RATE_HZ)

void avoidFlightRun(uint32_t durationMs)
{
  DEBUG_PRINT("Forward + avoid: %s\n",
              durationMs > 0u ? "running for fixed duration" : "running until stopped");

  uint32_t deadline = (durationMs > 0u)
                         ? xTaskGetTickCount() + pdMS_TO_TICKS(durationMs)
                         : 0u;
  TickType_t lastWake = xTaskGetTickCount();

  while (flyGetState() == FLY_STATE_FLYING) {
    if (deadline != 0u && xTaskGetTickCount() >= deadline) {
      DEBUG_PRINT("Forward + avoid: duration elapsed\n");
      break;
    }

    vTaskDelayUntil(&lastWake, M2T(AVOID_PERIOD_MS));

    MatrixTofFrame frame;
    if (!matrixTofGetFrame(MATRIX_TOF_SENSOR_FORWARD, &frame) || !frame.valid) {
      continue;   /* stale/missing frame this tick — hold the previous command */
    }

    FlyCommand cmd = tofProcessFrame(&frame);
    flyApplyCommand(cmd);   /* checks fly_control's own guard internally */
  }

  if (flyGetState() != FLY_STATE_FLYING) {
    return;   /* already landed (crash / remote STOP / remote ESTOP) */
  }

  flyReturnToBase();

  if (flyGetState() != FLY_STATE_FLYING) {
    return;
  }

  flyLand();
}
