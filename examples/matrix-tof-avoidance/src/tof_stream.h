/**
 * tof_stream.h: broadcasts both Matrix ToF 8x8 frames to the ground station
 * over CRTP so a PC client can render them live without adding custom log
 * blocks for all 128 zone values.
 *
 * Wire format (port CRTP_PORT_MATRIX_TOF, channel 0), one packet per sensor
 * per update, ~15 Hz each:
 *
 *   byte 0      : sensor id (0 = forward, 1 = backward)
 *   byte 1      : sequence number (wraps 0..255, lets the client detect drops)
 *   bytes 2..29 : 14 zones packed as int16 little-endian distance_mm
 *
 * 64 zones need 5 packets per sensor (14+14+14+14+8). Each packet also
 * carries a zoneOffset byte so the client can reassemble out of order.
 * Actual layout: byte 2 = zoneOffset, bytes 3..29 = up to 13 zones (26 bytes).
 */

#pragma once

/** Spawn the broadcaster task. Call once from appMain after signalsInit(). */
void tofStreamInit(void);
