/**
 * cmd_link.h: ground-station remote control for the autonomous flight
 * sequence — START (with optional parameters), SCAN (takeoff, in-place
 * 360-degree spin, land — no obstacle avoidance involved), STOP (return to
 * the takeoff spot and land), and ESTOP (land immediately from wherever the
 * drone is).
 *
 * Wire format on CRTP_PORT_APP_CMD, channel 0, one packet per command:
 *
 *   byte 0        : command id (see AppCmdId)
 *   START payload : byte 1-2 = uint16 flightDurationSec, little-endian
 *                              (0 = firmware default / unlimited)
 *                   byte 3-6 = float hoverHeight, little-endian
 *                              (0 = firmware default)
 *   SCAN payload  : byte 1-4 = float hoverHeight, little-endian
 *                              (0 = firmware default)
 *                   byte 5-8 = float spinRateDegS, little-endian
 *                              (0 = firmware default, flyCtrl.spinRate)
 *   STOP / ESTOP  : no payload
 *
 * The CRTP callback runs on the radio task and only stores the command —
 * all reacting happens in the flight task via the poll functions below.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

typedef struct {
  uint16_t flightDurationSec;
  float    hoverHeight;
} AppStartParams;

typedef struct {
  float hoverHeight;   /* 0 = firmware default */
  float spinRateDegS;  /* 0 = firmware default (flyCtrl.spinRate) */
} AppScanParams;

/** Register the CRTP callback. Call once from appMain before flight begins. */
void cmdLinkInit(void);

/**
 * Non-blocking: true (once) if a START command has arrived since the last
 * call. @p params is filled in either way (zeroed if nothing arrived).
 */
bool cmdLinkPollStart(AppStartParams *params);

/**
 * Non-blocking: true (once) if a SCAN command has arrived since the last
 * call. @p params is filled in either way (zeroed if nothing arrived).
 * A SCAN flight is takeoff -> full 360-deg in-place spin -> land, and must
 * never call into avoidFlightRun()/tofProcessFrame() — see app_main.c.
 */
bool cmdLinkPollScan(AppScanParams *params);

/** True once, if a STOP command is pending. Does not clear it — see cmdLinkClear(). */
bool cmdLinkStopRequested(void);

/** True once, if an ESTOP command is pending. Does not clear it — see cmdLinkClear(). */
bool cmdLinkEstopRequested(void);

/** Clear the latched STOP/ESTOP flags. Call after acting on one. */
void cmdLinkClear(void);
