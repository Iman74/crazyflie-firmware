/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Copyright (C) 2024 Bitcraze AB
 *
 * app_main.c: Matrix ToF obstacle avoidance — main app entry point.
 *
 * Control loop (15 Hz):
 *   1. Read latest frame from the forward VL53L5CX via matrixTofGetFrame()
 *   2. Process frame → FlyCommand (tofProcessFrame)
 *   3. Send command to flight controller (flyApplyCommand)
 *
 * Takeoff is gated on the `flyCtrl.flyTimeSec` parameter being set > 0
 * from the Crazyflie Client, so the drone will not lift off automatically.
 */

#define DEBUG_MODULE "MTOF_APP"

#include <string.h>

#include "app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "debug.h"
#include "system.h"

#include "matrix_tof_deck.h"
#include "tof_process.h"
#include "fly_control.h"

/* Exposed as a parameter so the operator can trigger flight from the Client */
static uint16_t flyTimeSec = 0u;

/* ---- Loop rate ---- */
#define LOOP_RATE_HZ   15u
#define LOOP_PERIOD_MS (1000u / LOOP_RATE_HZ)

void appMain(void)
{
  /* Give the deck driver time to initialise sensors after system boot */
  vTaskDelay(M2T(3000));
  systemWaitStart();

  DEBUG_PRINT("Matrix ToF avoidance app started\n");

  /* ---- Wait for operator to arm (set flyTimeSec > 0 via Client) ---- */
  DEBUG_PRINT("Set param flyCtrl.flyTimeSec > 0 to arm\n");
  while (flyTimeSec == 0u) {
    vTaskDelay(M2T(200));
  }

  /* ---- Takeoff ---- */
  flyTakeOff();

  /* ---- Main control loop ---- */
  TickType_t lastWake = xTaskGetTickCount();

  while (1) {
    vTaskDelayUntil(&lastWake, M2T(LOOP_PERIOD_MS));

    /* Operator commanded stop */
    if (flyTimeSec == 0u && flyGetState() == FLY_STATE_FLYING) {
      flyLand();
      break;
    }

    if (flyGetState() != FLY_STATE_FLYING) break;

    /* Read sensor */
    MatrixTofFrame frame;
    if (!matrixTofGetFrame(MATRIX_TOF_SENSOR_FORWARD, &frame)) continue;

    /* Process + fly */
    FlyCommand cmd = tofProcessFrame(&frame);
    flyApplyCommand(cmd);
  }

  DEBUG_PRINT("Flight ended — app idle\n");
}
