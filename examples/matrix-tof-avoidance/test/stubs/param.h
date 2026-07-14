/* Test-only stub for the firmware's param.h — see log.h in this directory
 * for why a stub instead of the real header. */
#pragma once

typedef enum {
  PARAM_UINT8 = 1,
  PARAM_UINT16,
  PARAM_UINT32,
  PARAM_FLOAT,
  PARAM_RONLY,
  PARAM_PERSISTENT,
} ParamType;

#define PARAM_GROUP_START(NAME)
#define PARAM_ADD(TYPE, NAME, ADDRESS)
#define PARAM_ADD_CORE(TYPE, NAME, ADDRESS)
#define PARAM_GROUP_STOP(NAME)
