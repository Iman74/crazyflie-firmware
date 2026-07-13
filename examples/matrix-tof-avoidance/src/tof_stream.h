/**
 * tof_stream.h: broadcasts both Matrix ToF 8x8 frames to the ground station
 * over CRTP so a PC client can render them live without adding custom log
 * blocks for all 128 zone values.
 *
 * Wire format (port CRTP_PORT_MATRIX_TOF = 0x0A, channel 0):
 *
 *   byte 0      : sensor id (0 = forward, 1 = backward)
 *   byte 1      : sequence number (wraps 0..255, lets the client detect drops)
 *   byte 2      : zone offset (0..63)
 *   byte 3..    : int16 little-endian distance_mm, up to 13 zones/packet.
 *                 Full mm precision. -1 is a reserved sentinel meaning
 *                 "no valid target in this zone" (target_status was not
 *                 5/9, or nb_target != 1) — the chip's raw distance in that
 *                 case is not trustworthy (it commonly keeps reporting a
 *                 similar low-confidence value frame after frame) and is
 *                 deliberately replaced rather than forwarded as-is.
 *
 * 64 zones need 5 packets/sensor/frame (13+13+13+13+12).
 */

#pragma once

/** Spawn the broadcaster task. Call once from appMain after signalsInit(). */
void tofStreamInit(void);
