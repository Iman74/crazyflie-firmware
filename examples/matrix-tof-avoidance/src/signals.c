/**
 * signals.c: independent LED + motor-buzzer feedback.
 *
 * Two background tasks render feedback so the flight task never micro-manages
 * blinks or beeps:
 *   - ledTask   renders the current LedPattern continuously,
 *   - soundTask plays the requested Tune on the motors.
 *
 * Tuning lives entirely in this file:
 *   - LED look   -> the cases in ledTask() + LED_TICK_MS,
 *   - sound      -> the note tables (tune*) + motorTone() loudness,
 *   - timing     -> the per-note ms values in the tables.
 */

#define DEBUG_MODULE "SIG"

#include "signals.h"

#include "FreeRTOS.h"
#include "task.h"

#include "system.h"
#include "led.h"
#include "motors.h"
#include "static_mem.h"
#include "debug.h"

/* ---- Tunable timing ---------------------------------------------------- */
#define LED_TICK_MS   100u    /* LED animation step                         */
#define TONE_LOUDNESS 20u     /* duty divisor: smaller = louder (motors spin
                                 more). 20 matches the safe boot self-test.  */

/* ---- Shared state (written by setters, read by the tasks) -------------- */
static volatile uint8_t gLed      = LED_PAT_OFF;
static volatile uint8_t gTune     = TUNE_NONE;
static volatile uint8_t gCode     = 1u;
static volatile bool    gTuneBusy = false;

/* =========================================================================
 * Motor buzzer — the CF2.1 has no speaker, so the motors make the sound.
 * A tiny duty cycle (1/TONE_LOUDNESS) buzzes them without producing lift.
 * Loudness compare is fixed from A4, exactly like the boot self-test, so
 * higher notes come out louder.
 * ========================================================================= */
/* Buzz all four motors together — loudest and cleanest. */
static void motorTone(uint16_t freqHz, bool on)
{
  uint16_t ratio = on ? (uint16_t)((MOTORS_TIM_BEEP_CLK_FREQ / 440u) / TONE_LOUDNESS) : 0u;
  for (int m = MOTOR_M1; m <= MOTOR_M4; m++) {
    motorsBeep(m, on, freqHz, ratio);
  }
}

/* ---- Tunes: {frequency Hz, duration ms}; freq 0 = rest; {0,0} = end ----- */
typedef struct { uint16_t f; uint16_t ms; } Note;

/* Rising short ticks, one per second-ish. */
static const Note tuneCountdown[] = {
  {C5,120},{0,350}, {D5,120},{0,350}, {E5,120},{0,350},
  {F5,120},{0,350}, {G5,160},{0,300}, {0,0}
};
/* Rising fanfare. */
static const Note tuneClear[] = {
  {C5,100},{0,70}, {E5,100},{0,70}, {G5,100},{0,70}, {C6,180},{0,250}, {0,0}
};
/* Shutdown phrase: quick rising-then-held close on the motors. */
static const Note tuneDone[] = {
  {C5,100},{0,60}, {E5,100},{0,60}, {G5,100},{0,60}, {C6,100},{0,60},
  {E6,100},{0,60}, {G6,260},{0,300}, {0,0}
};
/* One error beep; soundTask repeats it gCode times then gaps and loops.
 * ERROR_BEEP_MS must match the total duration of tuneErrorBeep's notes
 * (120+150) — signalsErrorCycleMs() uses it to compute a whole repeat's
 * length without re-deriving it from the Note table. */
static const Note tuneErrorBeep[] = { {A4,120},{0,150}, {0,0} };
#define ERROR_BEEP_MS 270u
#define ERROR_GAP_MS  1200u

/* Hold one note for ms milliseconds.
 *
 * The 1 kHz stabilizer calls motorsStop() every ~1 ms while the drone is on the
 * ground, which zeroes our beep duty. So we cannot "set and wait": we must
 * re-assert the tone every tick to win the timer register back, otherwise the
 * note collapses to a single ~1 ms tick. For a rest (f == 0) we just wait. */
#define REASSERT_MS 1u
static void holdNote(uint16_t f, uint16_t ms)
{
  if (f == 0u) {                 /* rest: let the stabilizer keep motors at 0 */
    vTaskDelay(M2T(ms));
    return;
  }
  uint32_t elapsed = 0u;
  while (elapsed < ms) {
    motorTone(f, true);          /* re-stamp the duty the stabilizer just cleared */
    vTaskDelay(M2T(REASSERT_MS));
    elapsed += REASSERT_MS;
  }
  motorTone(f, false);
}

static void playSeq(const Note *seq)
{
  for (const Note *n = seq; !(n->f == 0u && n->ms == 0u); n++) {
    holdNote(n->f, n->ms);
  }
}

/* =========================================================================
 * Sound task
 * ========================================================================= */
static void soundTask(void *arg)
{
  (void)arg;
  systemWaitStart();

  for (;;) {
    uint8_t t = gTune;
    if (t == TUNE_NONE) {
      vTaskDelay(M2T(20));
      continue;
    }

    switch (t) {
      case TUNE_COUNTDOWN: playSeq(tuneCountdown); break;
      case TUNE_CLEAR:     playSeq(tuneClear);     break;
      case TUNE_DONE:      playSeq(tuneDone);      break;
      case TUNE_ERROR:
        for (uint8_t i = 0; i < gCode; i++) {
          playSeq(tuneErrorBeep);
        }
        vTaskDelay(M2T(ERROR_GAP_MS));
        continue;                 /* error repeats — never auto-clears */
      default:
        break;
    }

    /* One-shot finished. Only clear if the main task hasn't already queued a
     * new tune (don't clobber a freshly-set busy flag). */
    if (gTune == t) {
      gTune     = TUNE_NONE;
      gTuneBusy = false;
    }
  }
}

/* =========================================================================
 * LED task
 * ========================================================================= */
static void allLeds(bool gl, bool gr, bool rl, bool rr)
{
  ledSet(LED_GREEN_L, gl);
  ledSet(LED_GREEN_R, gr);
  ledSet(LED_RED_L,   rl);
  ledSet(LED_RED_R,   rr);
}

static void ledTask(void *arg)
{
  (void)arg;
  systemWaitStart();

  uint32_t tick = 0u;
  for (;;) {
    switch (gLed) {
      case LED_PAT_WAITING: {
        bool on = (tick % 10u) < 5u;               /* slow 1 s on / 1 s off */
        allLeds(on, false, false, false);
        break;
      }
      case LED_PAT_COUNTDOWN: {
        bool phase = ((tick / 5u) & 1u) != 0u;     /* ~0.5 s swap */
        allLeds(phase, !phase, false, false);
        break;
      }
      case LED_PAT_FLYING: {
        bool beat = (tick % 10u) < 2u;             /* brief flash ~1 Hz */
        allLeds(false, beat, false, false);
        break;
      }
      case LED_PAT_DONE:
        allLeds(true, true, false, false);
        break;
      case LED_PAT_ERROR: {
        /* Blink red gCode times (200 ms each), then a 1200 ms gap, repeat —
         * the visible twin of the audible error code. */
        uint32_t cyc = (uint32_t)gCode * 2u + 12u;
        uint32_t p   = tick % cyc;
        bool on = (p < (uint32_t)gCode * 2u) && ((p & 1u) == 0u);
        allLeds(false, false, on, on);
        break;
      }
      case LED_PAT_OFF:
      default:
        allLeds(false, false, false, false);
        break;
    }
    vTaskDelay(M2T(LED_TICK_MS));
    tick++;
  }
}

/* =========================================================================
 * Public API
 * ========================================================================= */
STATIC_MEM_TASK_ALLOC(ledTask,   150);
STATIC_MEM_TASK_ALLOC(soundTask, 150);

void signalsInit(void)
{
  STATIC_MEM_TASK_CREATE(ledTask,   ledTask,   "SIG_LED", NULL, 1);
  STATIC_MEM_TASK_CREATE(soundTask, soundTask, "SIG_SND", NULL, 1);
}

void signalsLed(LedPattern pattern)
{
  gLed = (uint8_t)pattern;
}

void signalsTune(Tune tune)
{
  /* Set busy synchronously so a waitTuneDone() right after this call sees the
   * tune as in-progress before the sound task has even picked it up. */
  gTuneBusy = (tune != TUNE_NONE);
  gTune     = (uint8_t)tune;
}

void signalsErrorCode(uint8_t code)
{
  if (code < 1u) code = 1u;
  if (code > 9u) code = 9u;
  gCode = code;
}

bool signalsTuneBusy(void)
{
  return gTuneBusy;
}

uint32_t signalsErrorCycleMs(void)
{
  return (uint32_t)gCode * ERROR_BEEP_MS + ERROR_GAP_MS;
}
