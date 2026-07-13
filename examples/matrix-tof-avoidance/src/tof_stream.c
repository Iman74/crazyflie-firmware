/**
 * tof_stream.c: broadcasts both Matrix ToF 8x8 frames over CRTP at ~15 Hz
 * so a ground-station Python client can render them live.
 *
 * Runs as its own task so a slow/disconnected radio link never blocks the
 * sensor task or the flight logic — matrixTofGetFrame() is just a mutexed
 * copy, and crtpSendPacket() drops the oldest queued packet under backpressure
 * rather than blocking.
 */

#define DEBUG_MODULE "TOF_STREAM"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "crtp.h"
#include "static_mem.h"

#include "matrix_tof_deck.h"
#include "tof_stream.h"

#define CRTP_PORT_MATRIX_TOF   0x0Au

#define STREAM_TASK_NAME       "TOFSTREAM"
#define STREAM_TASK_STACKSIZE  400u
#define STREAM_TASK_PRI        1u
#define STREAM_RATE_HZ         15u
#define STREAM_PERIOD_MS       (1000u / STREAM_RATE_HZ)

#define ZONES_PER_PACKET       13u   /* 26 data bytes (int16 mm); fits CRTP_MAX_DATA_SIZE */

/* Full mm precision, unmodified — except -1 replaces the raw reading when
 * the zone has no valid target. Never forward the chip's raw distance_mm
 * for an invalid zone: it commonly keeps reporting a similar low-confidence
 * value frame after frame (nothing about the scene gives its filter new
 * information), which looked like a "frozen" pixel to the ground station
 * before this sentinel existed. -1 lets the GUI render it as an explicit
 * "unknown" instead of misreading stale/noisy data as a real distance. */
static int16_t encodeZoneMm(const MatrixTofFrame *frame, uint8_t idx)
{
  bool valid = (frame->target_status[idx] == 5u || frame->target_status[idx] == 9u) &&
               (frame->nb_target[idx] == 1u) &&
               (frame->distance_mm[idx] > 0);
  return valid ? frame->distance_mm[idx] : (int16_t)-1;
}

static void sendFrame(uint8_t sensorId, const MatrixTofFrame *frame, uint8_t seq)
{
  int16_t encoded[MATRIX_TOF_ZONES];
  for (uint8_t i = 0; i < MATRIX_TOF_ZONES; i++) {
    encoded[i] = encodeZoneMm(frame, i);
  }

  for (uint8_t offset = 0; offset < MATRIX_TOF_ZONES; offset += ZONES_PER_PACKET) {
    uint8_t count = MATRIX_TOF_ZONES - offset;
    if (count > ZONES_PER_PACKET) {
      count = ZONES_PER_PACKET;
    }

    CRTPPacket pk;
    pk.header = CRTP_HEADER(CRTP_PORT_MATRIX_TOF, 0);
    pk.data[0] = sensorId;
    pk.data[1] = seq;
    pk.data[2] = offset;
    memcpy(&pk.data[3], &encoded[offset], (size_t)count * sizeof(int16_t));
    pk.size = (uint8_t)(3u + count * sizeof(int16_t));

    crtpSendPacket(&pk);
  }
}

static void streamTask(void *arg)
{
  (void)arg;
  MatrixTofFrame frame;
  uint8_t seq = 0;
  TickType_t lastWake = xTaskGetTickCount();

  while (1) {
    vTaskDelayUntil(&lastWake, M2T(STREAM_PERIOD_MS));

    if (matrixTofGetFrame(MATRIX_TOF_SENSOR_FORWARD, &frame) && frame.valid) {
      sendFrame((uint8_t)MATRIX_TOF_SENSOR_FORWARD, &frame, seq);
    }
    /* Backward sensor hardware isn't working yet and its GUI panel is
     * disabled — skip streaming it too, cutting radio packet count roughly
     * in half (was contributing ~75 pkt/s of the reported packet loss for
     * data nobody was looking at). Re-enable alongside the GUI panel once
     * the hardware is fixed. */
#if 0
    if (matrixTofGetFrame(MATRIX_TOF_SENSOR_BACKWARD, &frame) && frame.valid) {
      sendFrame((uint8_t)MATRIX_TOF_SENSOR_BACKWARD, &frame, seq);
    }
#endif
    seq++;
  }
}

STATIC_MEM_TASK_ALLOC(streamTask, STREAM_TASK_STACKSIZE);

void tofStreamInit(void)
{
  STATIC_MEM_TASK_CREATE(streamTask, streamTask, STREAM_TASK_NAME, NULL, STREAM_TASK_PRI);
}
