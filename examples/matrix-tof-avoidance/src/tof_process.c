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

#define DEBUG_MODULE "TOFDET"
#include "debug.h"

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
static uint16_t disCeiling = 800u;  /* increased from 600mm */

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
static uint8_t logCeilingDetected;  /* for climb-to-ceiling task */
static uint8_t logGroundDetected;   /* for ground detection before landing */

/* Latest vertical-band metrics (set by analyzeVerticalStructure), exposed as
 * logs and printed to the console. Declared here so tofUpdateDetection() — which
 * is defined above the analyzer — can see them. */
static int16_t logCeilTopMm = -1;   /* nearest distance in the top band [mm] */
static int16_t logCeilMidMm = -1;   /* nearest distance in the middle band   */
static int16_t logGndBotMm  = -1;   /* nearest distance in the bottom band   */

/* =========================================================================
 * Ceiling and ground detection for flight tasks
 * ========================================================================= */

bool tofGetCeilingDetected(void)
{
  return logCeilingDetected != 0u;
}

bool tofGetGroundDetected(void)
{
  return logGroundDetected != 0u;
}

void tofUpdateDetection(void)
{
  /* static: this 260-byte frame would otherwise sit on the caller's stack
   * inside the flight loop. Only ever called from the single app task. */
  static MatrixTofFrame f;
  if (!matrixTofGetFrame(MATRIX_TOF_SENSOR_FORWARD, &f) || !f.valid) return;

  (void)tofProcessFrame(&f);   /* side-effect: refreshes detection flags */

  /* Console report: print on any change, plus a periodic heartbeat so you can
   * watch the bands live without flooding the log. */
  static uint8_t  prevCeil = 0xFFu, prevGnd = 0xFFu;
  static uint16_t beat = 0u;
  bool changed = (logCeilingDetected != prevCeil) || (logGroundDetected != prevGnd);
  if (changed || (beat++ % 25u) == 0u) {
    DEBUG_PRINT("detect top=%dmm mid=%dmm bot=%dmm -> ceiling=%u ground=%u\n",
                logCeilTopMm, logCeilMidMm, logGndBotMm,
                logCeilingDetected, logGroundDetected);
    prevCeil = logCeilingDetected;
    prevGnd  = logGroundDetected;
  }
}

/* =========================================================================
 * Fast emergency-braking check — no thresholding grid, no DFS, no feature
 * extraction. Just the minimum valid distance in DRONE_ZONE, so it's cheap
 * enough to run every sensor frame (15 Hz) as a fast reflex layered on top
 * of the slower full decide() (a couple Hz). Shares disStop with the full
 * decision on purpose: this is the same "something's dangerously close"
 * condition, just checked far more often.
 * ========================================================================= */

bool tofFastStopCheck(const MatrixTofFrame *frame)
{
  uint16_t minD = UINT16_MAX;

  for (uint8_t r = DRONE_ZONE.r0; r <= DRONE_ZONE.r1; r++) {
    for (uint8_t c = DRONE_ZONE.c0; c <= DRONE_ZONE.c1; c++) {
      uint8_t idx = (uint8_t)(r * TOF_COLS + c);
      bool valid = (frame->target_status[idx] == 5u || frame->target_status[idx] == 9u) &&
                   (frame->nb_target[idx] == 1u);
      if (valid && frame->distance_mm[idx] > 0 && (uint16_t)frame->distance_mm[idx] < minD) {
        minD = (uint16_t)frame->distance_mm[idx];
      }
    }
  }

  bool stop = minD < disStop;

  static bool prevStop = false;
  if (stop != prevStop) {
    DEBUG_PRINT("fast-stop %s (minDist=%u mm)\n", stop ? "ENGAGED" : "cleared", (unsigned)minD);
    prevStop = stop;
  }

  return stop;
}

/* =========================================================================
 * DFS connected-component labelling
 * ========================================================================= */

static const int8_t kRowNbr[8] = { -1, -1, -1,  0,  0,  1,  1,  1 };
static const int8_t kColNbr[8] = { -1,  0,  1, -1,  1, -1,  0,  1 };

/* Iterative flood-fill with an explicit stack. The original recursive version
 * could recurse up to TOF_ROWS*TOF_COLS (64) levels deep, which — combined with
 * the large frame buffers in the call chain — overflowed the app task stack and
 * corrupted adjacent RAM (seen as a syslink queue-overflow assert in flight).
 * Each cell is marked visited when pushed, so it is enqueued at most once and
 * the explicit stack never exceeds TOF_ROWS*TOF_COLS entries. */
static void dfs(const bool grid[TOF_ROWS][TOF_COLS],
                bool visited[TOF_ROWS][TOF_COLS],
                uint8_t r0, uint8_t c0)
{
  uint8_t stackR[TOF_ROWS * TOF_COLS];
  uint8_t stackC[TOF_ROWS * TOF_COLS];
  uint8_t sp = 0u;

  visited[r0][c0] = true;
  stackR[sp] = r0;
  stackC[sp] = c0;
  sp++;

  while (sp > 0u) {
    sp--;
    uint8_t r = stackR[sp];
    uint8_t c = stackC[sp];
    for (uint8_t k = 0; k < 8u; k++) {
      int8_t nr = (int8_t)r + kRowNbr[k];
      int8_t nc = (int8_t)c + kColNbr[k];
      if (nr >= 0 && nr < (int8_t)TOF_ROWS &&
          nc >= 0 && nc < (int8_t)TOF_COLS &&
          grid[nr][nc] && !visited[nr][nc]) {
        visited[nr][nc] = true;
        stackR[sp] = (uint8_t)nr;
        stackC[sp] = (uint8_t)nc;
        sp++;
      }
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
 * Ceiling / ground detection from the vertical distance profile (ToF only)
 *
 * The sensor faces forward with a ~45° vertical FoV: row 0 looks up ~+22°,
 * row 7 looks down ~-22°, middle rows look straight ahead. A horizontal
 * surface ABOVE the drone is seen only by the upper rows, at a slant range
 * that grows as the rays tilt down — so a ceiling appears as "closest returns
 * in the top band, farther/empty below". A vertical wall ahead is roughly
 * uniform across rows (closest at the middle); a floor mirrors the ceiling.
 * We use that vertical gradient to tell a ceiling from a wall with ToF alone.
 *
 * This is the ONLY ceiling/ground check in the codebase — it used to run
 * alongside a second, cruder check inside the decision logic below (a
 * blob's bounding box merely touching the top/bottom rows), and the two
 * could disagree: a floor blob connected via the flood-fill to a farther
 * wall/doorway could touch the top rows without any real ceiling being
 * present, misfiring a false "ceiling detected" descent while flying low
 * over open ground. This band-gradient check is deliberately harder to
 * fool that way, since it requires the top band to be meaningfully
 * *closer* than the middle band, not just present at all.
 * ========================================================================= */

/* Top band must be at least this much closer than the middle band to count as
 * a ceiling/floor (rejects a flat wall, where the middle is the closest). */
static uint16_t ceilGradient = 200u;   /* [mm] */
static uint8_t  bandMinValid = 2u;     /* min valid zones in a band to trust  */

typedef struct {
  bool ceiling;
  bool ground;
} VerticalStructure;

static inline VerticalStructure analyzeVerticalStructure(const uint16_t dist[TOF_ROWS][TOF_COLS])
{
  uint16_t rowMin[TOF_ROWS];
  uint8_t  rowValid[TOF_ROWS];
  for (uint8_t r = 0; r < TOF_ROWS; r++) {
    rowMin[r]   = UINT16_MAX;
    rowValid[r] = 0u;
    for (uint8_t c = 0; c < TOF_COLS; c++) {
      if (dist[r][c] != UINT16_MAX) {
        rowValid[r]++;
        if (dist[r][c] < rowMin[r]) rowMin[r] = dist[r][c];
      }
    }
  }

  /* Nearest valid distance in the top / middle / bottom bands */
  uint16_t topD = (rowMin[0] < rowMin[1]) ? rowMin[0] : rowMin[1];
  uint16_t midD = (rowMin[3] < rowMin[4]) ? rowMin[3] : rowMin[4];
  uint16_t botD = (rowMin[6] < rowMin[7]) ? rowMin[6] : rowMin[7];
  uint8_t  topV = (uint8_t)(rowValid[0] + rowValid[1]);
  uint8_t  botV = (uint8_t)(rowValid[6] + rowValid[7]);

  VerticalStructure vs;

  /* Ceiling: top band close, and clearly closer than the middle (or the
   * middle sees nothing) → a surface above with open space ahead. */
  vs.ceiling = (topD < disCeiling) && (topV >= bandMinValid) &&
               ((midD == UINT16_MAX) || ((uint32_t)topD + ceilGradient <= midD));

  /* Ground: the mirror image at the bottom band. */
  vs.ground  = (botD < disGround) && (botV >= bandMinValid) &&
               ((midD == UINT16_MAX) || ((uint32_t)botD + ceilGradient <= midD));

  logCeilingDetected = vs.ceiling ? 1u : 0u;
  logGroundDetected  = vs.ground  ? 1u : 0u;
  logCeilTopMm = (topD == UINT16_MAX) ? -1 : (int16_t)topD;
  logCeilMidMm = (midD == UINT16_MAX) ? -1 : (int16_t)midD;
  logGndBotMm  = (botD == UINT16_MAX) ? -1 : (int16_t)botD;

  return vs;
}

/* =========================================================================
 * Decision logic — one classifier, one motion mapper.
 *
 * classifyScene() is the single source of truth for "what does the drone
 * see": it's the only place that decides ceiling vs. ground vs. obstacle
 * vs. clear, using the vertical-structure gradient check above (not a
 * per-blob bounding-box heuristic — see the comment on
 * analyzeVerticalStructure()). planMotion() is a pure mapping from that
 * classification to a FlyCommand and contains no sensor-geometry logic of
 * its own, so the two concerns can't silently disagree with each other the
 * way the old combined decide() and analyzeVerticalStructure() could.
 * ========================================================================= */

typedef enum {
  SCENE_CLEAR,       /* nothing within disProcess — fly forward           */
  SCENE_CEILING,     /* vertical-structure gradient says ceiling above    */
  SCENE_GROUND,      /* vertical-structure gradient says ground below     */
  SCENE_TOO_CLOSE,   /* nearest obstacle blob is inside disFear           */
  SCENE_OBSTACLE,    /* a real forward obstacle blob                      */
} SceneKind;

typedef struct {
  SceneKind    kind;
  const Blob  *obstacle;  /* valid only for SCENE_TOO_CLOSE/SCENE_OBSTACLE */
} SceneClass;

static inline SceneClass classifyScene(const uint16_t dist[TOF_ROWS][TOF_COLS],
                                       const Blob *blobs, uint8_t n)
{
  /* Ceiling/ground take priority over any obstacle blob — they're a
   * vertical-clearance safety concern, not a "something is in the way"
   * concern, and the two can be true at the same time (e.g. low ceiling
   * directly above a blob dead ahead). */
  VerticalStructure vs = analyzeVerticalStructure(dist);
  if (vs.ceiling) return (SceneClass){ .kind = SCENE_CEILING, .obstacle = NULL };
  if (vs.ground)  return (SceneClass){ .kind = SCENE_GROUND,  .obstacle = NULL };

  /* Select the closest large-enough blob */
  uint16_t globalMin = UINT16_MAX;
  int8_t   sel = -1;
  for (uint8_t k = 0; k < n; k++) {
    if (blobs[k].px > minBlobPx && blobs[k].minDist < globalMin) {
      globalMin = blobs[k].minDist;
      sel = (int8_t)k;
    }
  }

  if (sel < 0) return (SceneClass){ .kind = SCENE_CLEAR, .obstacle = NULL };

  const Blob *b = &blobs[sel];
  if (b->minDist <= disFear) return (SceneClass){ .kind = SCENE_TOO_CLOSE, .obstacle = b };
  return (SceneClass){ .kind = SCENE_OBSTACLE, .obstacle = b };
}

/* Forward-obstacle distance/turn response — unchanged math from the
 * pre-refactor decide(), just extracted so planMotion() stays a plain
 * switch with no geometry of its own. */
static inline FlyCommand planObstacleAvoidance(const Blob *b)
{
  float vx = 0.f, turn = 0.f;

  if (b->minDist < disReact) {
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

  return (FlyCommand){ .vx = vx, .vz = 0.f, .turn = turn };
}

static inline FlyCommand planMotion(const SceneClass *scene)
{
  FlyCommand cmd;

  switch (scene->kind) {
    case SCENE_CEILING:
      cmd = (FlyCommand){ .vx = 0.f, .vz = VEL_DOWN, .turn = 0.f };
      break;
    case SCENE_GROUND:
      cmd = (FlyCommand){ .vx = 0.f, .vz = VEL_UP, .turn = 0.f };
      break;
    case SCENE_TOO_CLOSE:
      cmd = (FlyCommand){ .vx = VEL_FEAR, .vz = 0.f, .turn = 0.f };
      break;
    case SCENE_OBSTACLE:
      cmd = planObstacleAvoidance(scene->obstacle);
      break;
    case SCENE_CLEAR:
    default:
      cmd = (FlyCommand){ .vx = VEL_FULL, .vz = 0.f, .turn = 0.f };
      break;
  }

  cmd.turn = escapeTurn(cmd.turn);
  return cmd;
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

  /* ---- 4. Decision: classify what's in view, then map to a command ----- */
  SceneClass scene = classifyScene(dist, blobs, nCapped);
  FlyCommand cmd   = planMotion(&scene);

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
PARAM_ADD(PARAM_UINT16, ceilGrad,    &ceilGradient)
PARAM_ADD(PARAM_UINT8,  bandValid,   &bandMinValid)
PARAM_ADD(PARAM_UINT8,  minBlobPx,   &minBlobPx)
PARAM_GROUP_STOP(tofProc)

LOG_GROUP_START(tofProc)
LOG_ADD(LOG_FLOAT,  vx,          &logVx)
LOG_ADD(LOG_FLOAT,  vz,          &logVz)
LOG_ADD(LOG_FLOAT,  turn,        &logTurn)
LOG_ADD(LOG_INT16,  minDist,     &logMinDist)
LOG_ADD(LOG_UINT8,  blobs,       &logBlobCount)
LOG_ADD(LOG_UINT8,  ceilingDet,  &logCeilingDetected)
LOG_ADD(LOG_UINT8,  groundDet,   &logGroundDetected)
LOG_ADD(LOG_INT16,  ceilTop,     &logCeilTopMm)
LOG_ADD(LOG_INT16,  ceilMid,     &logCeilMidMm)
LOG_ADD(LOG_INT16,  gndBot,      &logGndBotMm)
LOG_GROUP_STOP(tofProc)
