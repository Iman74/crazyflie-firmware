/**
 * cmd_link.c: ground-station remote control receiver (START/STOP/ESTOP).
 *
 * The CRTP callback fires on the radio task; it only copies bytes into
 * plain volatile state, no blocking, no locks. Cortex-M4 word/byte writes
 * here are atomic enough for single-writer/single-reader flags read from
 * the flight task at ~50 Hz — a torn read costs at most one extra poll.
 */

#define DEBUG_MODULE "CMD_LINK"

#include <string.h>

#include "crtp.h"
#include "debug.h"

#include "cmd_link.h"

#define CRTP_PORT_APP_CMD   0x0Bu

typedef enum {
  APP_CMD_START = 1,
  APP_CMD_STOP  = 2,
  APP_CMD_ESTOP = 3,
  APP_CMD_SCAN  = 4,
} AppCmdId;

static volatile bool gStartPending = false;
static volatile bool gStopPending  = false;
static volatile bool gEstopPending = false;
static volatile bool gScanPending  = false;
static AppStartParams gStartParams;
static AppScanParams  gScanParams;

static void cmdLinkCallback(CRTPPacket *pk)
{
  if (pk->size < 1) {
    return;
  }

  switch ((AppCmdId)pk->data[0]) {
    case APP_CMD_START: {
      AppStartParams p = { .flightDurationSec = 0, .hoverHeight = 0.f };
      if (pk->size >= 3) {
        p.flightDurationSec = (uint16_t)(pk->data[1] | ((uint16_t)pk->data[2] << 8));
      }
      if (pk->size >= 7) {
        memcpy(&p.hoverHeight, &pk->data[3], sizeof(float));
      }
      gStartParams = p;
      gStartPending = true;
      DEBUG_PRINT("START recv: durationSec=%u hoverH=%d mm\n",
                  (unsigned)p.flightDurationSec, (int)(p.hoverHeight * 1000.f));
      break;
    }
    case APP_CMD_SCAN: {
      AppScanParams p = { .hoverHeight = 0.f, .spinRateDegS = 0.f };
      if (pk->size >= 5) {
        memcpy(&p.hoverHeight, &pk->data[1], sizeof(float));
      }
      if (pk->size >= 9) {
        memcpy(&p.spinRateDegS, &pk->data[5], sizeof(float));
      }
      gScanParams = p;
      gScanPending = true;
      DEBUG_PRINT("SCAN recv: hoverH=%d mm spinRate=%d mdeg/s\n",
                  (int)(p.hoverHeight * 1000.f), (int)(p.spinRateDegS * 1000.f));
      break;
    }
    case APP_CMD_STOP:
      gStopPending = true;
      DEBUG_PRINT("STOP recv\n");
      break;
    case APP_CMD_ESTOP:
      gEstopPending = true;
      DEBUG_PRINT("ESTOP recv\n");
      break;
    default:
      break;
  }
}

void cmdLinkInit(void)
{
  crtpRegisterPortCB(CRTP_PORT_APP_CMD, cmdLinkCallback);
}

bool cmdLinkPollStart(AppStartParams *params)
{
  if (gStartPending) {
    gStartPending = false;
    *params = gStartParams;
    return true;
  }
  memset(params, 0, sizeof(*params));
  return false;
}

bool cmdLinkPollScan(AppScanParams *params)
{
  if (gScanPending) {
    gScanPending = false;
    *params = gScanParams;
    return true;
  }
  memset(params, 0, sizeof(*params));
  return false;
}

bool cmdLinkStopRequested(void)
{
  return gStopPending;
}

bool cmdLinkEstopRequested(void)
{
  return gEstopPending;
}

void cmdLinkClear(void)
{
  gStopPending  = false;
  gEstopPending = false;
}
