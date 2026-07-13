/**
 * signals.h: independent LED + motor-buzzer feedback for the Matrix ToF app.
 *
 * Three layers run independently:
 *   - a background LED task renders the current LED pattern continuously,
 *   - a background sound task plays the requested tune on the motors,
 *   - the main flight task just calls the setters below and carries on.
 *
 * The main task never blinks an LED or beeps a note itself. To tune the look
 * or sound, edit the pattern/tune tables in signals.c — nothing else changes.
 *
 * Safety: the sound task drives the motors (the CF2.1 has no buzzer), so it
 * only ever plays the ground tunes. Never request a tune while flying; gate
 * takeoff on signalsTuneBusy() so the motors are quiet before arming.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

/* Continuous LED patterns (onboard Crazyflie LEDs). */
typedef enum {
  LED_PAT_OFF = 0,
  LED_PAT_WAITING,     /* slow single green blink — armed, waiting for START */
  LED_PAT_COUNTDOWN,   /* green L/R alternating          */
  LED_PAT_FLYING,      /* slow green heartbeat            */
  LED_PAT_DONE,        /* green solid                    */
  LED_PAT_ERROR,       /* red: blinks the error code     */
} LedPattern;

/* One-shot tunes played on the motors (ERROR repeats until changed). */
typedef enum {
  TUNE_NONE = 0,
  TUNE_COUNTDOWN,      /* 5 rising ticks, one per second */
  TUNE_CLEAR,          /* rising 4-note fanfare          */
  TUNE_DONE,           /* three high beeps               */
  TUNE_ERROR,          /* low beep, repeated code times  */
} Tune;

/** Spawn the LED and sound tasks. Call once from appMain. */
void signalsInit(void);

/** Set the continuous LED pattern (non-blocking). */
void signalsLed(LedPattern pattern);

/** Request a tune (non-blocking). TUNE_ERROR repeats until another is set. */
void signalsTune(Tune tune);

/** Set the error code = number of red blinks / error beeps (1..9). */
void signalsErrorCode(uint8_t code);

/**
 * Duration in ms of one full TUNE_ERROR repeat cycle at the current error
 * code (set via signalsErrorCode()) — the beeps plus the trailing gap.
 * Lets a caller wait for an exact number of repeats (TUNE_ERROR itself
 * repeats forever until changed) without duplicating signals.c's timing
 * constants.
 */
uint32_t signalsErrorCycleMs(void);

/** True while a tune is sounding. Gate takeoff on this so motors are quiet. */
bool signalsTuneBusy(void);
