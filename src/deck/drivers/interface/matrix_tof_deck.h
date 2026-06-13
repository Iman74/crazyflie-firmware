/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Crazyflie control firmware
 *
 * Copyright (C) 2024 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * matrix_tof_deck.h: Public API for the Matrix ToF deck.
 *
 * App-layer modules use matrixTofGetFrame() to read the latest 8x8
 * distance frame from either sensor without touching I2C directly.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#define MATRIX_TOF_ZONES    64u   /* 8x8 */

typedef enum {
  MATRIX_TOF_SENSOR_FORWARD = 0,
  MATRIX_TOF_SENSOR_BACKWARD = 1,
  MATRIX_TOF_SENSOR_COUNT = 2,
} MatrixTofSensor;

typedef struct {
  int16_t  distance_mm[MATRIX_TOF_ZONES];
  uint8_t  nb_target[MATRIX_TOF_ZONES];
  uint8_t  target_status[MATRIX_TOF_ZONES];
  uint32_t tick;    /* xTaskGetTickCount() when the frame was captured */
  bool     valid;
} MatrixTofFrame;

/**
 * Copy the latest frame from the requested sensor into @p dst.
 * Thread-safe; can be called from any task.
 * Returns false if the deck is not initialised or the sensor has not yet
 * produced a valid frame.
 */
bool matrixTofGetFrame(MatrixTofSensor sensor, MatrixTofFrame *dst);
