/* Test-only stub for the firmware's log.h — provides just enough of the
 * LOG_GROUP_START/LOG_ADD/LOG_GROUP_STOP macro surface for tof_process.c to
 * compile standalone on the host, with zero dependency on the real
 * logging subsystem, autoconf.h, or the STM32 build tree. Deliberately not
 * the real header: those macros place data in a linker section (".log.*")
 * that only makes sense inside the actual firmware link. */
#pragma once

typedef enum {
  LOG_UINT8 = 1,
  LOG_UINT16,
  LOG_INT16,
  LOG_UINT32,
  LOG_INT32,
  LOG_FLOAT,
} LogType;

#define LOG_GROUP_START(NAME)
#define LOG_ADD(TYPE, NAME, ADDRESS)
#define LOG_ADD_CORE(TYPE, NAME, ADDRESS)
#define LOG_GROUP_STOP(NAME)
