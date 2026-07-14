/* test_tof_process.c: host-side tests for tof_process.c's pure functions.
 *
 * Includes tof_process.c's source directly (not just its header) so the
 * file-local `static` functions — the actual decision logic, not just the
 * public entry point — are reachable from the test. This is the standard,
 * pragmatic pattern for unit-testing static functions in C without
 * widening their visibility for production code just to satisfy a test.
 *
 * Build/run: see test/README.md (plain host gcc, no external framework).
 */
#include "tinytest.h"

#include "../src/tof_process.c"

/* tof_process.c's tofUpdateDetection() calls matrixTofGetFrame() to pull a
 * live sensor frame — that's the deck driver's job (matrix_tof_deck.c,
 * FreeRTOS/I2C-heavy, deliberately out of scope here). Stubbed to "no frame
 * available" since these tests drive tofProcessFrame() directly with
 * synthetic frames instead of going through the live-sensor path. */
bool matrixTofGetFrame(MatrixTofSensor sensor, MatrixTofFrame *dst)
{
  (void)sensor;
  (void)dst;
  return false;
}

/* ---- helpers ------------------------------------------------------------ */

static MatrixTofFrame makeEmptyFrame(void)
{
  MatrixTofFrame f;
  memset(&f, 0, sizeof(f));
  for (uint8_t i = 0; i < MATRIX_TOF_ZONES; i++) {
    f.target_status[i] = 0u;   /* invalid: no target */
    f.nb_target[i]      = 0u;
    f.distance_mm[i]     = -1;
  }
  f.valid = true;
  return f;
}

static void setZoneMm(MatrixTofFrame *f, uint8_t row, uint8_t col, int16_t mm)
{
  uint8_t idx = (uint8_t)(row * TOF_COLS + col);
  f->distance_mm[idx]  = mm;
  f->nb_target[idx]     = 1u;
  f->target_status[idx] = 5u;   /* valid */
}

/* ---- tofFastStopCheck() -------------------------------------------------- */

TT_CASE(fast_stop_clear_room)
{
  MatrixTofFrame f = makeEmptyFrame();
  TT_CHECK(tofFastStopCheck(&f) == false);
}

TT_CASE(fast_stop_obstacle_in_drone_zone)
{
  MatrixTofFrame f = makeEmptyFrame();
  /* DRONE_ZONE = rows 3-5, cols 3-4 */
  setZoneMm(&f, 4, 3, 200);   /* well under disStop (400mm default) */
  TT_CHECK(tofFastStopCheck(&f) == true);
}

TT_CASE(fast_stop_obstacle_outside_drone_zone_ignored)
{
  MatrixTofFrame f = makeEmptyFrame();
  setZoneMm(&f, 0, 0, 50);    /* very close, but corner — outside DRONE_ZONE */
  TT_CHECK(tofFastStopCheck(&f) == false);
}

TT_CASE(fast_stop_obstacle_just_beyond_threshold)
{
  MatrixTofFrame f = makeEmptyFrame();
  setZoneMm(&f, 4, 3, 401);   /* 1mm beyond default disStop=400 */
  TT_CHECK(tofFastStopCheck(&f) == false);
}

/* ---- escapeTurn() corner-escape history ---------------------------------- */

TT_CASE(escape_turn_passes_through_small_values)
{
  TT_CHECK_FLOAT_EQ(escapeTurn(0.0f), 0.0f, 1e-6f);
  TT_CHECK_FLOAT_EQ(escapeTurn(0.3f), 0.3f, 1e-6f);
}

TT_CASE(escape_turn_boosts_after_sustained_max_turn)
{
  /* HISTORY_LEN=5, STUCK_RATIO=0.8 -> 4/5 saturated triggers the boost. */
  float last = 0.0f;
  for (int i = 0; i < 5; i++) {
    last = escapeTurn(TURN_MAX);
  }
  TT_CHECK_FLOAT_EQ(last, TURN_FAST, 1e-6f);
}

/* ---- classifyScene() scenario table --------------------------------------
 *
 * Drives classifyScene() through the same grid/blob pipeline steps
 * tofProcessFrame() itself runs (threshold -> findBlobs -> extractFeatures),
 * given direct control over the per-zone distance grid — much easier to
 * express "a floor here, a wall there" as rectangles than as raw sensor
 * packets. classifyScene() and its inputs (findBlobs/extractFeatures) are
 * pure/stateless, so scenario order doesn't matter here (contrast with
 * escapeTurn(), which is deliberately stateful and tested separately above).
 * -------------------------------------------------------------------------- */

static void makeInvalidGrid(uint16_t dist[TOF_ROWS][TOF_COLS])
{
  for (uint8_t r = 0; r < TOF_ROWS; r++)
    for (uint8_t c = 0; c < TOF_COLS; c++)
      dist[r][c] = UINT16_MAX;
}

static void fillRect(uint16_t dist[TOF_ROWS][TOF_COLS],
                     uint8_t r0, uint8_t r1, uint8_t c0, uint8_t c1, uint16_t mm)
{
  for (uint8_t r = r0; r <= r1; r++)
    for (uint8_t c = c0; c <= c1; c++)
      dist[r][c] = mm;
}

static SceneClass classifyDist(uint16_t dist[TOF_ROWS][TOF_COLS])
{
  bool grid[TOF_ROWS][TOF_COLS];
  for (uint8_t r = 0; r < TOF_ROWS; r++)
    for (uint8_t c = 0; c < TOF_COLS; c++)
      grid[r][c] = (dist[r][c] != UINT16_MAX) && (dist[r][c] <= disProcess);

  static bool blobMasks[MAX_BLOBS][TOF_ROWS][TOF_COLS];
  uint8_t n = findBlobs(grid, blobMasks);
  uint8_t nCapped = (n < MAX_BLOBS) ? n : MAX_BLOBS;

  /* static: classifyScene()'s returned SceneClass.obstacle points into
   * this array, so it must outlive the call — matches the real
   * tofProcessFrame(), which keeps its own `blobs[MAX_BLOBS]` on the stack
   * for the whole call for the same reason. */
  static Blob blobs[MAX_BLOBS];
  for (uint8_t k = 0; k < nCapped; k++) blobs[k] = extractFeatures(blobMasks[k], dist);

  return classifyScene(dist, blobs, nCapped);
}

typedef struct {
  const char *name;
  void (*build)(uint16_t dist[TOF_ROWS][TOF_COLS]);
  SceneKind expected;
} SceneCase;

static void scn_empty_room(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
}

static void scn_wall_ahead_mid_range(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 2, 5, 2, 5, 900u);   /* flat wall, uniform across rows -> no vertical gradient */
}

static void scn_wall_too_close(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 2, 5, 2, 5, 100u);   /* under disFear (150) */
}

static void scn_true_ceiling_close(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 0, 1, 2, 5, 500u);   /* only the top band sees anything -> real ceiling */
}

static void scn_true_ground_close(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 6, 7, 2, 5, 300u);   /* only the bottom band sees anything -> real ground */
}

/* THE BUG REGRESSION CASE. Old decide() picked the globally-closest blob
 * and checked only whether its bounding box touched the top 3 rows. A
 * floor stretching away into a continuous wall/doorway at roughly the same
 * distance (flood-fill-connected into ONE blob spanning row 0 to row 7, no
 * real vertical structure) satisfied that check and misfired a ceiling
 * descent, over what is actually just ordinary ground/a wall ahead. The
 * gradient check requires the top band to be MEANINGFULLY CLOSER than the
 * middle band, which a uniform-distance surface never satisfies. */
static void scn_floor_merged_with_far_wall_no_ceiling_misfire(uint16_t d[TOF_ROWS][TOF_COLS])
{
  fillRect(d, 0, 7, 0, 7, 700u);   /* whole frame ~uniform distance, no vertical gap */
}

static void scn_doorway_two_blobs_picks_closer(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 3, 4, 0, 1, 500u);   /* left post, closer */
  fillRect(d, 3, 4, 6, 7, 600u);   /* right post, farther — gap at cols 2-5 keeps them separate blobs */
}

static void scn_noisy_speckle_below_min_blob_px(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  d[4][4] = 1000u;   /* single isolated pixel: px=1, fails "> minBlobPx" (2) */
}

static void scn_ceiling_gradient_borderline_fires(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 0, 1, 2, 5, 799u);   /* just under disCeiling (800) */
  fillRect(d, 3, 4, 2, 5, 1000u);  /* mid band: 799+200=999 <= 1000 -> gradient satisfied */
}

static void scn_ceiling_at_threshold_does_not_fire(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 0, 1, 2, 5, 800u);   /* == disCeiling; check is strict "<", so this must NOT count */
}

static void scn_ceiling_gradient_insufficient_is_just_a_wall(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 0, 1, 2, 5, 700u);   /* close enough, but... */
  fillRect(d, 3, 4, 2, 5, 750u);   /* ...mid band nearly as close: 700+200=900 > 750, gradient fails */
}

static void scn_ground_gradient_insufficient_is_just_a_wall(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 6, 7, 2, 5, 350u);
  fillRect(d, 3, 4, 2, 5, 400u);   /* 350+200=550 > 400, gradient fails -> not ground, just a wall */
}

static void scn_ground_at_threshold_does_not_fire(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 6, 7, 2, 5, 400u);   /* == disGround; strict "<" required */
}

static void scn_ceiling_takes_priority_over_obstacle_below_it(uint16_t d[TOF_ROWS][TOF_COLS])
{
  makeInvalidGrid(d);
  fillRect(d, 0, 1, 2, 5, 500u);   /* real ceiling: isolated top band, no mid/bottom readings */
}

static const SceneCase kSceneCases[] = {
  { "empty_room",                              scn_empty_room,                              SCENE_CLEAR    },
  { "wall_ahead_mid_range",                    scn_wall_ahead_mid_range,                    SCENE_OBSTACLE },
  { "wall_too_close",                          scn_wall_too_close,                          SCENE_TOO_CLOSE},
  { "true_ceiling_close",                      scn_true_ceiling_close,                      SCENE_CEILING  },
  { "true_ground_close",                       scn_true_ground_close,                       SCENE_GROUND   },
  { "floor_merged_with_far_wall_no_misfire",   scn_floor_merged_with_far_wall_no_ceiling_misfire, SCENE_OBSTACLE },
  { "doorway_two_blobs_picks_closer",          scn_doorway_two_blobs_picks_closer,          SCENE_OBSTACLE },
  { "noisy_speckle_below_min_blob_px",         scn_noisy_speckle_below_min_blob_px,         SCENE_CLEAR    },
  { "ceiling_gradient_borderline_fires",       scn_ceiling_gradient_borderline_fires,       SCENE_CEILING  },
  { "ceiling_at_threshold_does_not_fire",      scn_ceiling_at_threshold_does_not_fire,      SCENE_OBSTACLE },
  { "ceiling_gradient_insufficient_is_wall",   scn_ceiling_gradient_insufficient_is_just_a_wall,  SCENE_OBSTACLE },
  { "ground_gradient_insufficient_is_wall",    scn_ground_gradient_insufficient_is_just_a_wall,   SCENE_OBSTACLE },
  { "ground_at_threshold_does_not_fire",       scn_ground_at_threshold_does_not_fire,       SCENE_OBSTACLE },
  { "ceiling_priority_over_obstacle_below",    scn_ceiling_takes_priority_over_obstacle_below_it, SCENE_CEILING },
};
#define N_SCENE_CASES (sizeof(kSceneCases) / sizeof(kSceneCases[0]))

TT_CASE(scene_classification_table)
{
  for (size_t i = 0; i < N_SCENE_CASES; i++) {
    uint16_t dist[TOF_ROWS][TOF_COLS];
    kSceneCases[i].build(dist);
    SceneClass scene = classifyDist(dist);
    g_tt_current = kSceneCases[i].name;
    TT_CHECK(scene.kind == kSceneCases[i].expected);
  }
}

/* ---- planObstacleAvoidance() — distance scaling and turn direction ------- */

static Blob makeBlob(float centRow, float centCol, uint16_t minDist,
                     uint8_t topRow, uint8_t botRow, uint8_t leftCol, uint8_t rightCol)
{
  return (Blob){
    .centRow = centRow, .centCol = centCol, .minDist = minDist,
    .topRow = topRow, .botRow = botRow, .leftCol = leftCol, .rightCol = rightCol,
    .px = (uint8_t)((botRow - topRow + 1) * (rightCol - leftCol + 1)),
  };
}

TT_CASE(obstacle_beyond_react_full_speed_no_turn)
{
  Blob b = makeBlob(3.5f, 3.5f, 1500u, 3, 4, 3, 4);   /* beyond disReact (1400) */
  FlyCommand cmd = planObstacleAvoidance(&b);
  TT_CHECK_FLOAT_EQ(cmd.vx, VEL_FULL, 1e-6f);
  TT_CHECK_FLOAT_EQ(cmd.turn, 0.0f, 1e-6f);
}

TT_CASE(obstacle_in_drone_zone_at_stop_distance_halts_and_turns_max)
{
  /* DRONE_ZONE = rows 3-5, cols 3-4 */
  Blob b = makeBlob(4.0f, 3.5f, 400u, 3, 5, 3, 4);   /* == disStop */
  FlyCommand cmd = planObstacleAvoidance(&b);
  TT_CHECK_FLOAT_EQ(cmd.vx, 0.0f, 1e-6f);
  TT_CHECK_FLOAT_EQ(fabsf(cmd.turn), TURN_MAX, 1e-6f);
}

TT_CASE(obstacle_left_of_center_turns_right_negative)
{
  /* centCol < MID_COL (3.5) -> turn sign flips negative ("turn right, away
   * from a left-side obstacle") */
  Blob b = makeBlob(4.0f, 1.0f, 400u, 3, 5, 0, 2);
  FlyCommand cmd = planObstacleAvoidance(&b);
  TT_CHECK(cmd.turn < 0.0f);
}

TT_CASE(obstacle_right_of_center_turns_left_positive)
{
  Blob b = makeBlob(4.0f, 6.0f, 400u, 3, 5, 5, 7);
  FlyCommand cmd = planObstacleAvoidance(&b);
  TT_CHECK(cmd.turn > 0.0f);
}

TT_CASE(obstacle_in_care_zone_only_slows_less_aggressively)
{
  /* CARE_ZONE = rows 2-5, cols 2-5, wider than DRONE_ZONE (3-5, 3-4).
   * A blob at col 2 is in CARE_ZONE but not DRONE_ZONE -- slow-band speed
   * scaling should NOT apply the extra 0.7x DRONE_ZONE penalty. */
  Blob b = makeBlob(3.5f, 2.0f, 600u, 3, 4, 2, 2);   /* disStop < 600 <= disSlow(700) */
  FlyCommand cmd = planObstacleAvoidance(&b);
  float expectedVx = (float)(600u - disStop) / (float)(disReact - disStop);
  TT_CHECK_FLOAT_EQ(cmd.vx, expectedVx, 1e-4f);   /* not scaled by the extra 0.7x */
  TT_CHECK_FLOAT_EQ(fabsf(cmd.turn), TURN_SLOW, 1e-6f);
}

TT_CASE(obstacle_outside_care_zone_keeps_speed_no_turn)
{
  Blob b = makeBlob(3.5f, 7.0f, 900u, 3, 4, 7, 7);   /* corner: outside both zones */
  FlyCommand cmd = planObstacleAvoidance(&b);
  TT_CHECK_FLOAT_EQ(cmd.turn, 0.0f, 1e-6f);
  TT_CHECK(cmd.vx > 0.0f);   /* still scaling down toward disReact, but no turn */
}

/* ---- main ---------------------------------------------------------------- */

int main(void)
{
  TT_RUN(fast_stop_clear_room);
  TT_RUN(fast_stop_obstacle_in_drone_zone);
  TT_RUN(fast_stop_obstacle_outside_drone_zone_ignored);
  TT_RUN(fast_stop_obstacle_just_beyond_threshold);
  TT_RUN(escape_turn_passes_through_small_values);
  TT_RUN(escape_turn_boosts_after_sustained_max_turn);

  TT_RUN(scene_classification_table);

  TT_RUN(obstacle_beyond_react_full_speed_no_turn);
  TT_RUN(obstacle_in_drone_zone_at_stop_distance_halts_and_turns_max);
  TT_RUN(obstacle_left_of_center_turns_right_negative);
  TT_RUN(obstacle_right_of_center_turns_left_positive);
  TT_RUN(obstacle_in_care_zone_only_slows_less_aggressively);
  TT_RUN(obstacle_outside_care_zone_keeps_speed_no_turn);

  TT_SUMMARY();
  return TT_EXIT_CODE();
}
