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

#define ZONES_PER_PACKET       13u   /* 26 data bytes; fits CRTP_MAX_DATA_SIZE */

static void sendFrame(uint8_t sensorId, const MatrixTofFrame *frame, uint8_t seq)
{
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
    memcpy(&pk.data[3], &frame->distance_mm[offset], (size_t)count * sizeof(int16_t));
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
