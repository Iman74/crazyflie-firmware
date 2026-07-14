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

/* ---- main ---------------------------------------------------------------- */

int main(void)
{
  TT_RUN(fast_stop_clear_room);
  TT_RUN(fast_stop_obstacle_in_drone_zone);
  TT_RUN(fast_stop_obstacle_outside_drone_zone_ignored);
  TT_RUN(fast_stop_obstacle_just_beyond_threshold);
  TT_RUN(escape_turn_passes_through_small_values);
  TT_RUN(escape_turn_boosts_after_sustained_max_turn);

  TT_SUMMARY();
  return TT_EXIT_CODE();
}
