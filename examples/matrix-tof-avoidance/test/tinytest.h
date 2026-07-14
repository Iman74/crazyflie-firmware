/* tinytest.h: minimal, dependency-free test harness for host-side testing
 * of the matrix-tof-avoidance pure logic functions. No external framework
 * (Ruby/Ceedling/Unity) required — just a C compiler. See test/README.md
 * for how these tests are run and why this exists instead of the
 * repo-wide Ceedling/Rake suite. */
#pragma once

#include <stdio.h>
#include <string.h>
#include <math.h>

static int g_tt_pass = 0;
static int g_tt_fail = 0;
static const char *g_tt_current = NULL;

#define TT_CASE(name) \
  static void name(void); \
  static void __tt_run_##name(void) { \
    g_tt_current = #name; \
    name(); \
  } \
  static void name(void)

#define TT_RUN(name) __tt_run_##name()

#define TT_CHECK(cond) \
  do { \
    if (cond) { g_tt_pass++; } \
    else { \
      g_tt_fail++; \
      printf("  FAIL [%s] %s:%d: %s\n", g_tt_current, __FILE__, __LINE__, #cond); \
    } \
  } while (0)

#define TT_CHECK_FLOAT_EQ(a, b, eps) \
  TT_CHECK(fabsf((float)(a) - (float)(b)) <= (eps))

#define TT_SUMMARY() \
  do { \
    printf("\n%d passed, %d failed (%d total)\n", g_tt_pass, g_tt_fail, g_tt_pass + g_tt_fail); \
  } while (0)

#define TT_EXIT_CODE() (g_tt_fail == 0 ? 0 : 1)
