/**
 * avoid_flight.c: v1 autonomous flight sequence.
 *
 * Three phases, run back-to-back:
 *   1. FORWARD + AVOID — two-tier obstacle avoidance (see below), for
 *      durationMs (or indefinitely if 0) or until STOP/ESTOP/crash lands
 *      the drone early.
 *   2. RETURN TO BASE — descend low, turn to face home, drive back slowly,
 *      turn back to the takeoff heading (see flyReturnToBase()).
 *   3. LAND — reuses fly_control's normal landing (yaw fixed at the ground).
 *
 * Two-tier avoidance: the full decision (tof_process.c: threshold,
 * blob-detect, decide() — which way to steer) only runs at DECIDE_RATE_HZ,
 * deliberately slow because it's the CPU-heavy part and unnecessary to
 * repeat often for a gentle demo flight. But that means up to
 * 1/DECIDE_RATE_HZ of blind travel between steering updates, which is too
 * slow a reflex if an obstacle appears suddenly. So every sensor frame
 * (FAST_STOP_RATE_HZ, matching the sensor's own 15 Hz) a much cheaper check
 * (tofFastStopCheck() — minimum distance in the direct-ahead zone only, no
 * blob detection) can trigger an immediate flyEmergencyBrake(), overriding
 * whatever the last full decision commanded without waiting for the next
 * one. The fast check shares disStop with the full decision, so a trigger
 * here is exactly the condition the slow decision would also stop for.
 *
 * fly_control.c's TOF_PERIOD_S must be kept equal to 1/DECIDE_RATE_HZ — it's
 * the real call period flyApplyCommand()'s acceleration-limit math assumes.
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

#define FAST_STOP_RATE_HZ    15u   /* matches the sensor's own output rate */
#define FAST_STOP_PERIOD_MS  (1000u / FAST_STOP_RATE_HZ)

#define DECIDE_RATE_HZ        2u   /* keep in sync with fly_control.c's TOF_PERIOD_S */
#define DECIDE_EVERY_N_TICKS  (FAST_STOP_RATE_HZ / DECIDE_RATE_HZ)

void avoidFlightRun(uint32_t durationMs)
{
  DEBUG_PRINT("Forward + avoid: %s (decide @ %uHz, fast-stop @ %uHz)\n",
              durationMs > 0u ? "running for fixed duration" : "running until stopped",
              (unsigned)DECIDE_RATE_HZ, (unsigned)FAST_STOP_RATE_HZ);

  uint32_t deadline = (durationMs > 0u)
                         ? xTaskGetTickCount() + pdMS_TO_TICKS(durationMs)
                         : 0u;
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t   tick     = 0u;

  while (flyGetState() == FLY_STATE_FLYING) {
    if (deadline != 0u && xTaskGetTickCount() >= deadline) {
      DEBUG_PRINT("Forward + avoid: duration elapsed\n");
      break;
    }

    vTaskDelayUntil(&lastWake, M2T(FAST_STOP_PERIOD_MS));

    MatrixTofFrame frame;
    if (!matrixTofGetFrame(MATRIX_TOF_SENSOR_FORWARD, &frame) || !frame.valid) {
      tick++;
      continue;   /* stale/missing frame this tick — hold the previous command */
    }

    if (tofFastStopCheck(&frame)) {
      flyEmergencyBrake();   /* fast reflex — skip the slow decision this tick */
    } else if ((tick % DECIDE_EVERY_N_TICKS) == 0u) {
      FlyCommand cmd = tofProcessFrame(&frame);
      flyApplyCommand(cmd);  /* checks fly_control's own guard internally */
    }

    tick++;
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
