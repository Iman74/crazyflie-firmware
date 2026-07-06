/**
 * motor_morse.c — the simplest possible Crazyflie app.
 *
 * On power-up it taps out a line of English text in Morse code using the
 * MOTORS as a buzzer, then powers the drone off. That is all.
 *
 *   - No decks, no deck init.
 *   - No estimator, no flight, no setpoints, no preflight checks.
 *   - The propellers never spin up — a tiny PWM duty just makes the motors
 *     buzz (like a piezo), so it is safe to run on a bench.
 *
 * How the sound is made
 * ---------------------
 * motorsBeep(motor, on, freqHz, duty) reprograms a motor's PWM timer to run at
 * freqHz with a tiny duty cycle. The coil/prop vibrating at that frequency is
 * the tone. The stabilizer task calls motorsStop() ~1000x/second while the
 * drone is on the ground, which would kill the tone, so we re-assert the buzz
 * every millisecond to win the timer back — that keeps a note sounding for its
 * whole duration instead of a single tick.
 *
 * Tuning (all at the top): MESSAGE, UNIT_MS (speed), TONE_HZ, TONE_LOUDNESS.
 */

#include <stdint.h>
#include <stdbool.h>

#include "app.h"

#include "FreeRTOS.h"
#include "task.h"

#include "system.h"     /* systemWaitStart, systemRequestShutdown */
#include "motors.h"     /* motorsBeep, MOTOR_M1..M4, note defines  */
#include "led.h"        /* ledSet — mirror the Morse on an LED      */

#define DEBUG_MODULE "MORSE"
#include "debug.h"

/* ---- Tunables ---------------------------------------------------------- */
#define MESSAGE        "HELLO WORLD"  /* text to tap out                     */
#define UNIT_MS        120u           /* length of one Morse "dot" [ms]      */
#define TONE_HZ        C5             /* buzz pitch (note defines in motors.h)*/
#define TONE_LOUDNESS  20u            /* duty divisor: smaller = louder      */
#define REASSERT_MS    1u             /* re-stamp the buzz this often [ms]   */
#define MIRROR_LED     LED_GREEN_L    /* LED that blinks along with the buzz */

/* =========================================================================
 * Motor buzzer
 * ========================================================================= */
static void motorBuzz(bool on)
{
  uint16_t duty = on ? (uint16_t)((MOTORS_TIM_BEEP_CLK_FREQ / 440u) / TONE_LOUDNESS)
                     : 0u;
  for (int m = MOTOR_M1; m <= MOTOR_M4; m++) {
    motorsBeep(m, on, TONE_HZ, duty);
  }
}

/* Buzz for a number of Morse units, re-asserting so the stabilizer's ground
 * motor-stop can't cut the tone short. */
static void buzz(uint32_t units)
{
  uint32_t ms = units * UNIT_MS;
  ledSet(MIRROR_LED, true);
  for (uint32_t e = 0; e < ms; e += REASSERT_MS) {
    motorBuzz(true);
    vTaskDelay(M2T(REASSERT_MS));
  }
  motorBuzz(false);
  ledSet(MIRROR_LED, false);
}

/* Silence for a number of Morse units (motors already stopped). */
static void gap(uint32_t units)
{
  vTaskDelay(M2T(units * UNIT_MS));
}

/* =========================================================================
 * Morse code table
 * ========================================================================= */
static const char *const MORSE_AZ[26] = {
  ".-",   "-...", "-.-.", "-..",  ".",    "..-.", "--.",  "....", "..",   ".---",
  "-.-",  ".-..", "--",   "-.",   "---",  ".--.", "--.-", ".-.",  "...",  "-",
  "..-",  "...-", ".--",  "-..-", "-.--", "--..",
};
static const char *const MORSE_09[10] = {
  "-----", ".----", "..---", "...--", "....-",
  ".....", "-....", "--...", "---..", "----.",
};

static const char *morseFor(char c)
{
  if (c >= 'a' && c <= 'z') c = (char)(c - 32);   /* to upper case */
  if (c >= 'A' && c <= 'Z') return MORSE_AZ[c - 'A'];
  if (c >= '0' && c <= '9') return MORSE_09[c - '0'];
  return 0;                                        /* unsupported char */
}

/* =========================================================================
 * Play a whole message
 *
 * Standard Morse timing (in dot units):
 *   dot = 1 on, dash = 3 on, gap between symbols = 1, between letters = 3,
 *   between words = 7.
 * ========================================================================= */
static void playMorse(const char *text)
{
  for (const char *p = text; *p != '\0'; p++) {
    if (*p == ' ') {
      gap(4);              /* +3 already added after the previous letter = 7 */
      continue;
    }
    const char *code = morseFor(*p);
    if (code == 0) {
      continue;
    }
    for (const char *s = code; *s != '\0'; s++) {
      buzz(*s == '-' ? 3u : 1u);
      if (*(s + 1) != '\0') {
        gap(1);            /* gap between symbols of the same letter */
      }
    }
    gap(3);                /* gap between letters */
  }
}

/* =========================================================================
 * App entry
 * ========================================================================= */
void appMain(void)
{
  systemWaitStart();
  vTaskDelay(M2T(1000));   /* let boot settle before the first buzz */

  DEBUG_PRINT("Playing \"%s\" in Morse on the motors...\n", MESSAGE);
  playMorse(MESSAGE);
  DEBUG_PRINT("Done — powering off.\n");

  vTaskDelay(M2T(300));
  systemRequestShutdown();

  while (1) {
    vTaskDelay(M2T(1000));
  }
}
