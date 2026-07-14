/* Test-only stub for the firmware's debug.h — DEBUG_PRINT becomes plain
 * printf, with no dependency on config.h/console.h/autoconf.h. See log.h
 * in this directory for why a stub instead of the real header. */
#pragma once

#include <stdio.h>

#ifdef DEBUG_MODULE
#define DEBUG_FMT(fmt) DEBUG_MODULE ": " fmt
#else
#define DEBUG_FMT(fmt) fmt
#endif

#define DEBUG_PRINT(fmt, ...) printf(DEBUG_FMT(fmt), ##__VA_ARGS__)
