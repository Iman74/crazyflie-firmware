/**
 *    ||          ____  _ __
 * +------+      / __ )(_) /_______________ _____  ___
 * | 0xBC |     / __  / / __/ ___/ ___/ __ `/_  / / _ \
 * +------+    / /_/ / / /_/ /__/ /  / /_/ / / /_/  __/
 *  ||  ||    /_____/_/\__/\___/_/   \__,_/ /___/\___/
 *
 * Copyright (C) 2024 Bitcraze AB
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, in version 3.
 *
 * tof_process.h: 8x8 ToF image processing and obstacle avoidance decisions.
 *
 * Pipeline:
 *   MatrixTofFrame → binarise → DFS connected components → feature extract
 *   → zone/distance decision → FlyCommand_t
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "matrix_tof_deck.h"

#define TOF_ROWS   8u
#define TOF_COLS   8u
#define TOF_ZONES  (TOF_ROWS * TOF_COLS)

/* Maximum number of obstacle blobs tracked per frame */
#define MAX_BLOBS  6u

/* ---- Output command --------------------------------------------------- */

typedef struct {
  float vx;    /* forward velocity,  normalised [-1 .. 1] */
  float vz;    /* vertical velocity, normalised [-1 .. 1] */
  float turn;  /* yaw rate,          normalised [-1 .. 1] */
} FlyCommand;

/* ---- Entry point ------------------------------------------------------- */

/**
 * Process one ToF frame and return the commanded motion.
 * Pure function — no side-effects other than updating internal LOG/PARAM vars.
 */
FlyCommand tofProcessFrame(const MatrixTofFrame *frame);

/**
 * Query if ceiling has been detected by the latest ToF frame.
 * Used by climb-to-ceiling task to determine when to initiate landing.
 */
bool tofGetCeilingDetected(void);

/**
 * Query if ground has been detected by the latest ToF frame.
 * Used to trigger spin before landing.
 */
bool tofGetGroundDetected(void);

/**
 * Pull the latest front-sensor frame and run it through tofProcessFrame() so
 * the ceiling/ground detection flags are refreshed. Call this from flight
 * maneuvers that poll tofGetCeilingDetected()/tofGetGroundDetected() (the spin
 * choreography does not otherwise call tofProcessFrame()).
 */
void tofUpdateDetection(void);

/**
 * Cheap emergency-braking check: true if anything in the direct-ahead zone
 * is closer than disStop. No thresholding/blob-detection/DFS — just a
 * minimum-distance scan over a handful of cells, safe to call every sensor
 * frame (15 Hz) even though tofProcessFrame()'s full decision only runs at
 * a couple Hz. Shares the disStop param with the full decision, so a hit
 * here means the slow decision would have called for a hard stop too.
 */
bool tofFastStopCheck(const MatrixTofFrame *frame);
