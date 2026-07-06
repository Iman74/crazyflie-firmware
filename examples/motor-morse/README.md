# Motor Morse

The simplest possible Crazyflie app: on power-up it taps out a line of English
text in **Morse code using the motors as a buzzer**, then powers the drone off.

- No decks, no deck init.
- No estimator, no flight, no setpoints, no preflight checks.
- The propellers never spin up — a tiny PWM duty just makes the motors *buzz*
  (like a piezo), so it is safe to run on the bench.

## How it works

`motorsBeep(motor, on, freqHz, duty)` reprograms a motor's PWM timer to run at
`freqHz` with a tiny duty cycle. The coil/prop vibrating at that frequency is
the tone you hear. The stabilizer calls `motorsStop()` ~1000×/second while the
drone is on the ground, so the app **re-asserts the buzz every millisecond** to
keep a note sounding for its whole length instead of a single tick.

Each dot/dash also blinks the green LED, so you can see the Morse as well as
hear it.

Standard Morse timing (in dot units): dot = 1, dash = 3, gap between symbols =
1, between letters = 3, between words = 7.

## Build & flash

```bash
make CRAZYFLIE_BASE=../.. PLATFORM=cf2 -j$(nproc)
python3 -m cfloader flash build/cf2.bin stm32-fw
```

Then just turn the drone on: it buzzes the message and powers itself off.

## Tuning

Everything is at the top of [`src/motor_morse.c`](src/motor_morse.c):

| Constant | Meaning |
|----------|---------|
| `MESSAGE` | the text to tap out (A–Z, 0–9, spaces) |
| `UNIT_MS` | length of one dot in ms — sets the overall speed |
| `TONE_HZ` | buzz pitch (note names like `C5`, `A5` are defined in `motors.h`) |
| `TONE_LOUDNESS` | duty divisor — smaller is louder |

Default message: `HELLO WORLD`.
