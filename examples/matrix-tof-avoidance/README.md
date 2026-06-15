# Matrix ToF — Autonomous Smooth Takeoff / 360° Spin / Landing

Firmware app for the ETH **Matrix ToF deck** (dual VL53L5CX 8×8 multizone ToF
sensors behind a TCA6408A I²C GPIO expander). It runs a fully autonomous,
zero-trigger flight: a cflib-style preflight safety gate, a countdown, then a
**smooth takeoff → in-place 360° rotation → slow smooth landing**.

The app layer lives here; the deck driver lives in the firmware tree
(`src/deck/drivers/src/matrix_tof_deck.c`, `src/drivers/src/{tca6408a,vl53l5cx_*}.c`).

---

## 1. Build & Flash

The app is an **out-of-tree** build (`tools/make/oot.mk`); config lives in
[`oot-config`](oot-config), object list in [`Kbuild`](Kbuild). Build output goes
to `./build`.

> Use an **absolute** `CRAZYFLIE_BASE` so the firmware's internal includes
> resolve. On WSL with the repo on `/mnt/c`, prefer the native FS for speed, and
> always pass `-j$(nproc)`.

### Build
```bash
cd examples/matrix-tof-avoidance
make CRAZYFLIE_BASE=/mnt/c/Users/ostov/Desktop/Projects/CrazyFlie/crazyflie-firmware PLATFORM=cf2 -j$(nproc)
```

### Flash (Crazyradio on the Windows host, building in WSL)
The Crazyradio USB lives on Windows, so flash with the Windows Python venv that
has `cfclient` installed:
```bash
/mnt/c/Users/ostov/cfclient-venv/Scripts/python.exe -m cfloader flash build/cf2.bin stm32-fw
```
Or one-shot build + flash:
```bash
make CRAZYFLIE_BASE=/mnt/c/Users/ostov/Desktop/Projects/CrazyFlie/crazyflie-firmware PLATFORM=cf2 cload
```

### What the build enables (`oot-config`)
| Option | Value | Why |
|--------|-------|-----|
| `CONFIG_DECK_MATRIX_TOF` | `y` | compile the deck driver |
| `CONFIG_DECK_FORCE` | `"matrixTof"` | the board has **no EEPROM**, so force-load by driver name |
| `CONFIG_APP_ENABLE` | `y` | run `appMain()` |
| `CONFIG_APP_STACKSIZE` | `1024` | app task stack (32-bit words) |
| `CONFIG_APP_PRIORITY` | `1` | app task priority |

---

## 2. Flight sequence (what the drone does)

Runs automatically ~3 s after boot. No PC/Python needed in the air.

| Step | Action |
|------|--------|
| 1. **Preflight gate** | Six safety checks (below). Any failure → no takeoff, repeating red blink-code. |
| 2. **Countdown** | 5 s; green LEDs alternate L/R, one per second. |
| 3. **Clear to fly** | Both green LEDs solid 500 ms. |
| 4. **Smooth takeoff** | Constant-velocity climb to hover height (0.6 m), holding x/y/heading. |
| 5. **Climb to ceiling / max** | Keep climbing until the ToF detects a ceiling **or** 1.5 m max height. |
| 6. **360° spin** | In-place rotation at the climbed height (position-held + constant yaw rate). |
| 7. **Descend to mid** | Smooth drop to 50 % of the climbed height. |
| 8. **360° spin** | In-place rotation at mid height. |
| 9. **Descend to 0.6 m** | Smooth drop back to 0.6 m. |
| 10. **Spin if ground** | If the ToF detects the ground/floor, one more 360° spin (else skip). |
| 11. **Slow landing** | Constant-velocity descent straight down, motors stop, greens flash 3×. |

All moves are smooth constant-velocity ramps holding x/y/heading (no lateral
drift); every spin is x/y/z position-hold + a constant yaw rate.

### Preflight gate (cflib-equivalent)
Checked in order; the **first failure stops everything** and shows its blink-code:

| Code (red flashes) | Check | Passes when |
|--------------------|-------|-------------|
| **1** | Charger | USB/charger **unplugged** |
| **2** | Battery | not low |
| **3** | Orientation | drone **flat** on the ground (not tumbled) |
| **4** | Front sensor | front VL53L5CX producing valid frames |
| **5** | Estimator | Kalman position converged (needs Flow deck + textured floor) |
| **6** | Supervisor | `supervisorCanFly()` true |

---

## 3. Scenario table — every outcome

| Scenario | Console | Onboard LEDs | Deck LEDs | Drone |
|----------|---------|--------------|-----------|-------|
| All checks pass | `Preflight: ALL CHECKS PASSED` + `TOFDET: ...` | green countdown → solid → flash | blue DS3 fast-blink | takeoff → climb → spin → mid → spin → 0.6 m → spin? → land |
| Charger/USB connected | `FAIL: charger connected` | **red ×1**, gap, repeat | blue blinking | stays grounded |
| Battery low | `FAIL: battery low` | **red ×2**, repeat | blue blinking | stays grounded |
| Not flat / tumbled | `FAIL: tumbled` | **red ×3**, repeat | blue blinking | stays grounded |
| Front sensor missing | `FAIL: ... no valid frame` | **red ×4**, repeat | off (no sensor) | stays grounded |
| Estimator won't converge | `Estimator did NOT converge` | **red ×5**, repeat | blue blinking | stays grounded |
| Supervisor refuses | `FAIL: supervisor refuses flight` | **red ×6**, repeat | blue blinking | stays grounded |
| Deck driver not loaded | `matrixTof deck not initialised` | **red ×4** | all off | stays grounded |
| Sensor dies mid-flight | `VL53L5CX[x] STALE` | — | that LED freezes | (flight is open-loop; lands normally) |

> Estimator failure (code 5) almost always means the **Flow deck** can't get a
> stable position — glossy/uniform floor, too dark, or Flow deck not mounted.

---

## 4. Sensor behaviour

Two VL53L5CX connectors on the deck (only the **front** is required):

| Firmware name | Connector silk | I²C addr (after reassign) | Required |
|---------------|----------------|---------------------------|----------|
| forward | Sensor_B (P4)* | `0x54` | **yes** |
| backward | Sensor_F (P3)* | `0x56` | no |

\* The firmware forward/backward labels are swapped vs the PCB silkscreen —
inherited from the original ETH code; cosmetic only.

### Init sequence (per sensor, in `matrix_tof_deck.c`)
1. TCA6408A @ `0x20` brought up; all pins low (RST released, sensors in standby).
2. Drive the sensor's **LPN** high to wake it at the default `0x52`.
3. **Presence probe** (`vl53l5cx_is_alive`) — bounded by the I²C timeout, so a
   missing sensor fails in ms instead of churning the 84 KB firmware upload.
4. `vl53l5cx_init()` at `0x52`, **then** `set_i2c_address()` to `0x54`/`0x56`
   (order matters — the address change needs the page context from init).
5. Configure 8×8, 15 Hz, continuous, closest-target.

The Flow deck's VL53L1x also boots at `0x52` but **relocates itself to
0x6A–0x6F** during its earlier init, so there is no steady-state I²C collision.

### Lifecycle state (`matrixTof.fwdState` / `bwdState`)
| Value | State | Meaning |
|-------|-------|---------|
| 0 | ABSENT | nothing answered the probe — LPN driven low, LED off, fully skipped |
| 1 | FAILED | detected but init/config failed |
| 2 | READY | initialised and ranging |
| 3 | STALE | was ready but stopped producing frames for >500 ms (frame invalidated) |

A failed/absent sensor **never blocks boot** — the deck's `test()` always
passes, so the Crazyflie won't brick into a red self-test halt. Sensor health is
reported via logs and handled by the app.

---

## 4b. Ceiling / ground detection algorithm (ToF only)

The sensor faces **forward**, so there is no up/down ranging. Instead we exploit
the ~45° **vertical** field of view of the 8×8 grid: **top rows (0–1) look up
~+22°, middle rows (3–4) look straight ahead, bottom rows (6–7) look down ~−22°**.
Each surface leaves a distinct vertical signature:

| Surface | Where the closest returns are |
|---------|------------------------------|
| Ceiling (above) | **top** band, getting farther/empty downward |
| Wall (ahead) | **middle** band (uniform, symmetric) |
| Floor (below) | **bottom** band, getting farther upward |

Algorithm, each frame (`analyzeVerticalStructure`):
1. Compute the nearest valid distance per band: `top`, `mid`, `bot`
   (a zone is valid if `target_status ∈ {5,9}` and one target).
2. **Ceiling** = `top < disCeiling` **and** the top band has ≥ `bandValid` valid
   zones **and** the top is clearly closer than the middle
   (`top + ceilGrad ≤ mid`, or the middle sees nothing).
3. **Ground** = the same test mirrored on the bottom band (vs `disGround`).

The "top closer than middle" gradient is the key: it separates a ceiling (top
closest) from a wall (middle closest) — something a plain "blob in the top row"
test cannot do.

**Console output** — `tofUpdateDetection()` prints on every change plus a ~2 Hz
heartbeat during the climb:
```
TOFDET: detect top=420mm mid=-1mm bot=-1mm -> ceiling=1 ground=0
```
(`-1` = no valid return in that band.)

**Physical limit:** the top row only looks up ~22°, so a ceiling is reliably
seen only when it is roughly **≤ 300 mm above** (at the 800 mm threshold). In a
room with a high ceiling the top band stays empty/far and the climb runs to the
1.5 m max — that is expected, not a bug.

---

## 5. LED behaviour

### Onboard Crazyflie LEDs (app feedback — all visual; CF2.1 has no buzzer)
| Phase | LEDs |
|-------|------|
| Preflight failure | **Red L+R**: N flashes, long gap, repeat (N = failure code) |
| Countdown (5 s) | **Green L/R** alternate, one per second |
| Clear to fly | both **Green** solid 500 ms |
| Airborne | **Green R** on |
| Done | **Green** flash ×3 |

### Deck LEDs (controlled over the TCA6408A)
| LED | Colour | Pin | Behaviour |
|-----|--------|-----|-----------|
| **DS3** | Blue | P4 | forward sensor: solid on init, then **~2.5 Hz heartbeat** while ranging; freezes if STALE; off if absent |
| **DS2** | Yellow | P5 | backward sensor: same scheme (off when no backward sensor) |
| **DS1** | Red | — | wired to the isolator `IO_u` line, **not** a GPIO — always off, not controllable |

A frozen blue DS3 (no heartbeat) means the front sensor stopped delivering data.

---

## 6. Logs & Parameters (cfclient)

### Logs
| Group.var | Meaning |
|-----------|---------|
| `matrixTof.fwdMin` / `bwdMin` | nearest detected distance [mm], −1 if none |
| `matrixTof.fwdOk` / `bwdOk` | 1 = a valid frame is present |
| `matrixTof.fwdState` / `bwdState` | lifecycle state 0/1/2/3 (see §4) |
| `matrixTof.fwdAge` / `bwdAge` | ms since last frame |
| `tofProc.ceilingDet` / `groundDet` | 1 = ceiling / ground currently detected |
| `tofProc.ceilTop` / `ceilMid` / `gndBot` | nearest distance per band [mm], −1 if none |
| `kalman.varPX/varPY/varPZ` | estimator convergence (read by preflight) |

### Parameters
| Param | Default | Meaning |
|-------|---------|---------|
| `flyCtrl.hoverH` | 0.6 | hover height [m] |
| `flyCtrl.takeoffV` | 0.30 | ascent speed [m/s] |
| `flyCtrl.landV` | 0.15 | descent speed [m/s] |
| `flyCtrl.spinRate` | 45 | 360° yaw rate [deg/s] |
| `flyCtrl.startH` | 0.10 | first liftoff height [m] |
| `tofProc.disCeiling` | 800 | top-band distance to call it a ceiling [mm] |
| `tofProc.disGround` | 400 | bottom-band distance to call it ground [mm] |
| `tofProc.ceilGrad` | 200 | how much closer the top must be than the middle [mm] |
| `tofProc.bandValid` | 2 | min valid zones in a band to trust it |
| `deck.matrixTof` | — | 1 = deck driver initialised (read-only) |

For a gentle first test, lower `flyCtrl.hoverH` to ~0.3 and `flyCtrl.spinRate`
to ~30 via cfclient before arming.

---

## 7. Safety checklist (first real flight)

- Open space, ≥1.5 m clearance on all sides and above
- Battery charged, **charger unplugged**, drone **flat** on a textured floor
- **Flow deck mounted** (needed for position-hold during takeoff/spin/land)
- Hand near the power button (hold = kill motors)
- Props off first if you only want to verify the LED/preflight sequence

---

## 8. Files

| Path | Role |
|------|------|
| `src/app_main.c` | preflight gate, countdown, choreography, LED signalling |
| `src/fly_control.c/.h` | takeoff / spin / land setpoint generation |
| `src/tof_process.c/.h` | ToF frame → avoidance command (legacy; not used by the spin demo) |
| `Kbuild` | out-of-tree object list + include path |
| `oot-config` | deck + app CONFIG fragment |
| `Makefile` | thin wrapper over `tools/make/oot.mk` |
