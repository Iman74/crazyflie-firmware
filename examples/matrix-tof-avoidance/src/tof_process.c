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
 * tof_process.c: 8x8 ToF image processing and obstacle avoidance decisions.
 */

#include "tof_process.h"

#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "log.h"
#include "param.h"

/* =========================================================================
 * Tunable parameters (all exposed via PARAM — no recompile needed)
 * ========================================================================= */

/* Distance thresholds [mm]. Adjust via Crazyflie Client. */
static uint16_t disReact = 1400u;  /* start reacting to obstacle    */
static uint16_t disSlow  =  700u;  /* slow forward, max turn         */
static uint16_t disStop  =  400u;  /* stop forward                   */
static uint16_t disFear  =  150u;  /* reverse                        */

/* Max obstacle distance considered a real obstacle [mm] */
static uint16_t disProcess = 2000u;

/* Ground / ceiling detection thresholds [mm] */
static uint16_t disGround  = 400u;
static uint16_t disCeiling = 600u;

/* Minimum blob size (pixels) to treat as obstacle */
static uint8_t minBlobPx = 2u;

/* =========================================================================
 * Fixed geometry constants
 * ========================================================================= */

/* Row indices: row 0 is top of image, row 7 is bottom */
#define GROUND_ROW_MIN   6u   /* blob rows >= this → near-ground region    */
#define CEILING_ROW_MAX  2u   /* blob rows <= this → near-ceiling region   */

/* Zone rectangles [row_min, row_max] x [col_min, col_max] (inclusive) */
typedef struct { uint8_t r0, r1, c0, c1; } Rect;

static const Rect DRONE_ZONE = { 3, 5, 3, 4 };  /* highest priority */
static const Rect CARE_ZONE  = { 2, 5, 2, 5 };  /* moderate priority */

/* Image centre (float, for direction decisions) */
static const float MID_ROW = 3.5f;
static const float MID_COL = 3.5f;

/* Turn magnitudes */
#define TURN_MAX  1.0f
#define TURN_SLOW 0.7f
#define TURN_FAST 3.0f

/* Velocity magnitudes */
#define VEL_FEAR    -0.2f
#define VEL_FULL     1.0f
#define VEL_UP       0.2f
#define VEL_DOWN    -0.5f

/* Corner-escape history */
#define HISTORY_LEN  5u
#define STUCK_RATIO  0.8f

/* =========================================================================
 * Internal types
 * ========================================================================= */

typedef struct {
  float    centRow;      /* centroid row (float)   */
  float    centCol;      /* centroid col (float)   */
  uint16_t minDist;      /* minimum distance [mm]  */
  uint8_t  topRow;       /* bounding-box extremes  */
  uint8_t  botRow;
  uint8_t  leftCol;
  uint8_t  rightCol;
  uint8_t  px;           /* pixel count            */
} Blob;

/* =========================================================================
 * Log state (written each frame, read by Crazyflie Client)
 * ========================================================================= */

static float logVx;
static float logVz;
static float logTurn;
static int16_t logMinDist;
static uint8_t logBlobCount;

/* =========================================================================
 * DFS connected-component labelling
 * ========================================================================= */

static const int8_t kRowNbr[8] = { -1, -1, -1,  0,  0,  1,  1,  1 };
static const int8_t kColNbr[8] = { -1,  0,  1, -1,  1, -1,  0,  1 };

static void dfs(const bool grid[TOF_ROWS][TOF_COLS],
                bool visited[TOF_ROWS][TOF_COLS],
                uint8_t r, uint8_t c)
{
  visited[r][c] = true;
  for (uint8_t k = 0; k < 8u; k++) {
    int8_t nr = (int8_t)r + kRowNbr[k];
    int8_t nc = (int8_t)c + kColNbr[k];
    if (nr >= 0 && nr < (int8_t)TOF_ROWS &&
        nc >= 0 && nc < (int8_t)TOF_COLS &&
        grid[nr][nc] && !visited[nr][nc]) {
      dfs(grid, visited, (uint8_t)nr, (uint8_t)nc);
    }
  }
}

static uint8_t findBlobs(const bool grid[TOF_ROWS][TOF_COLS],
                         bool blobMask[MAX_BLOBS][TOF_ROWS][TOF_COLS])
{
  bool visited[TOF_ROWS][TOF_COLS];
  memset(visited, 0, sizeof(visited));
  uint8_t count = 0;

  for (uint8_t r = 0; r < TOF_ROWS; r++) {
    for (uint8_t c = 0; c < TOF_COLS; c++) {
      if (grid[r][c] && !visited[r][c]) {
        bool prevVisited[TOF_ROWS][TOF_COLS];
        memcpy(prevVisited, visited, sizeof(visited));

        dfs(grid, visited, r, c);

        if (count < MAX_BLOBS) {
          for (uint8_t i = 0; i < TOF_ROWS; i++)
            for (uint8_t j = 0; j < TOF_COLS; j++)
              blobMask[count][i][j] = prevVisited[i][j] ^ visited[i][j];
        }
        count++;
      }
    }
  }
  return count;
}

/* =========================================================================
 * Feature extraction
 * ========================================================================= */

static Blob extractFeatures(const bool mask[TOF_ROWS][TOF_COLS],
                            const uint16_t dist[TOF_ROWS][TOF_COLS])
{
  Blob b = {
    .centRow = 0.f, .centCol = 0.f,
    .minDist = UINT16_MAX,
    .topRow = TOF_ROWS, .botRow = 0,
    .leftCol = TOF_COLS, .rightCol = 0,
    .px = 0,
  };
  uint16_t rowSum = 0, colSum = 0;

  for (uint8_t r = 0; r < TOF_ROWS; r++) {
    for (uint8_t c = 0; c < TOF_COLS; c++) {
      if (!mask[r][c]) continue;
      b.px++;
      rowSum += r;
      colSum += c;
      if (dist[r][c] < b.minDist) b.minDist = dist[r][c];
      if (r < b.topRow)   b.topRow   = r;
      if (r > b.botRow)   b.botRow   = r;
      if (c < b.leftCol)  b.leftCol  = c;
      if (c > b.rightCol) b.rightCol = c;
    }
  }

  if (b.px > 0) {
    b.centRow = (float)rowSum / b.px;
    b.centCol = (float)colSum / b.px;
  }
  return b;
}

/* =========================================================================
 * Zone membership test
 * ========================================================================= */

static bool inRect(const Blob *b, const Rect *z)
{
  return b->rightCol >= z->c0 && b->botRow  >= z->r0 &&
         b->leftCol  <= z->c1 && b->topRow  <= z->r1;
}

/* =========================================================================
 * Corner-escape history
 * ========================================================================= */

static float escapeTurn(float raw)
{
  static float hist[HISTORY_LEN];
  static uint8_t idx = 0;
  static bool init = false;

  if (!init) {
    memset(hist, 0, sizeof(hist));
    init = true;
  }

  uint8_t left = 0, right = 0;
  for (uint8_t i = 0; i < HISTORY_LEN; i++) {
    if (hist[i] >  TURN_MAX - 1e-4f) left++;
    if (hist[i] < -TURN_MAX + 1e-4f) right++;
  }

  float out = raw;
  if ((raw > TURN_MAX - 1e-4f || raw < -TURN_MAX + 1e-4f) &&
      (left + right) >= (uint8_t)(STUCK_RATIO * HISTORY_LEN)) {
    out = (right > left) ? -TURN_FAST : TURN_FAST;
  }

  hist[idx] = raw;
  idx = (idx + 1u) % HISTORY_LEN;
  return out;
}

/* =========================================================================
 * Decision logic
 * ========================================================================= */

static FlyCommand decide(const Blob *blobs, uint8_t n)
{
  /* Select the closest large-enough blob */
  uint16_t globalMin = UINT16_MAX;
  int8_t   sel = -1;
  for (uint8_t k = 0; k < n; k++) {
    if (blobs[k].px > minBlobPx && blobs[k].minDist < globalMin) {
      globalMin = blobs[k].minDist;
      sel = (int8_t)k;
    }
  }

  if (sel < 0) {
    /* Nothing close — fly forward */
    return (FlyCommand){ .vx = VEL_FULL, .vz = 0.f, .turn = 0.f };
  }

  const Blob *b = &blobs[sel];
  float vx = 0.f, vz = 0.f, turn = 0.f;

  if (b->minDist <= disFear) {
    /* Too close — back off */
    vx   = VEL_FEAR;
    turn = 0.f;

  } else if (b->botRow >= GROUND_ROW_MIN &&
             b->minDist < disGround &&
             b->centRow >= MID_ROW) {
    /* Ground approaching */
    vz = VEL_UP;

  } else if (b->topRow <= CEILING_ROW_MAX &&
             b->minDist < disCeiling &&
             b->centRow < MID_ROW) {
    /* Ceiling approaching */
    vz = VEL_DOWN;

  } else if (b->minDist < disReact) {
    /* Scale forward velocity linearly between disStop and disReact */
    vx = (float)(b->minDist - disStop) / (float)(disReact - disStop);
    if (vx < 0.f) vx = 0.f;

    if (inRect(b, &DRONE_ZONE)) {
      if (b->minDist <= disStop) {
        vx   = 0.f;
        turn = TURN_MAX;
      } else if (b->minDist <= disSlow) {
        vx  *= 0.7f;
        turn = TURN_MAX;
      } else {
        turn = TURN_SLOW;
      }
    } else if (inRect(b, &CARE_ZONE)) {
      if (b->minDist <= disStop) {
        vx   = 0.f;
        turn = TURN_MAX;
      } else {
        turn = TURN_SLOW;
      }
    }
    /* outer region: keep speed, no turn */

    /* Turn direction: negative → turn right (away from left-side obstacle) */
    if (b->centCol < MID_COL) turn = -turn;

  } else {
    vx = VEL_FULL;
  }

  turn = escapeTurn(turn);

  return (FlyCommand){ .vx = vx, .vz = vz, .turn = turn };
}

/* =========================================================================
 * Public entry point
 * ========================================================================= */

FlyCommand tofProcessFrame(const MatrixTofFrame *frame)
{
  /* ---- 1. Build per-zone distance matrix and binary grid -------------- */
  uint16_t dist[TOF_ROWS][TOF_COLS];
  bool     grid[TOF_ROWS][TOF_COLS];

  for (uint8_t r = 0; r < TOF_ROWS; r++) {
    for (uint8_t c = 0; c < TOF_COLS; c++) {
      uint8_t idx = r * TOF_COLS + c;

      /* Valid pixel: status 5 (valid) or 9 (valid + wrap-around), 1 target */
      bool valid = (frame->target_status[idx] == 5u ||
                    frame->target_status[idx] == 9u) &&
                   (frame->nb_target[idx] == 1u);

      if (valid && frame->distance_mm[idx] > 0) {
        dist[r][c] = (uint16_t)frame->distance_mm[idx];
        grid[r][c] = (dist[r][c] <= disProcess);
      } else {
        dist[r][c] = UINT16_MAX;
        grid[r][c] = false;
      }
    }
  }

  /* ---- 2. Connected-component labelling ------------------------------- */
  static bool blobMasks[MAX_BLOBS][TOF_ROWS][TOF_COLS];
  uint8_t n = findBlobs(grid, blobMasks);
  uint8_t nCapped = (n < MAX_BLOBS) ? n : MAX_BLOBS;

  /* ---- 3. Feature extraction ------------------------------------------ */
  Blob blobs[MAX_BLOBS];
  for (uint8_t k = 0; k < nCapped; k++) {
    blobs[k] = extractFeatures(blobMasks[k], dist);
  }

  /* ---- 4. Decision ----------------------------------------------------- */
  FlyCommand cmd = decide(blobs, nCapped);

  /* ---- 5. Update log variables ---------------------------------------- */
  logVx        = cmd.vx;
  logVz        = cmd.vz;
  logTurn      = cmd.turn;
  logBlobCount = nCapped;
  logMinDist   = (nCapped > 0) ? (int16_t)blobs[0].minDist : -1;

  return cmd;
}

/* =========================================================================
 * Crazyflie parameter and log registration
 * ========================================================================= */

PARAM_GROUP_START(tofProc)
PARAM_ADD(PARAM_UINT16, disReact,    &disReact)
PARAM_ADD(PARAM_UINT16, disSlow,     &disSlow)
PARAM_ADD(PARAM_UINT16, disStop,     &disStop)
PARAM_ADD(PARAM_UINT16, disFear,     &disFear)
PARAM_ADD(PARAM_UINT16, disProcess,  &disProcess)
PARAM_ADD(PARAM_UINT16, disGround,   &disGround)
PARAM_ADD(PARAM_UINT16, disCeiling,  &disCeiling)
PARAM_ADD(PARAM_UINT8,  minBlobPx,   &minBlobPx)
PARAM_GROUP_STOP(tofProc)

LOG_GROUP_START(tofProc)
LOG_ADD(LOG_FLOAT,  vx,        &logVx)
LOG_ADD(LOG_FLOAT,  vz,        &logVz)
LOG_ADD(LOG_FLOAT,  turn,      &logTurn)
LOG_ADD(LOG_INT16,  minDist,   &logMinDist)
LOG_ADD(LOG_UINT8,  blobs,     &logBlobCount)
LOG_GROUP_STOP(tofProc)
