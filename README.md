# ENES100 OTV simulator

A top-down 2D simulator for an ENES100 Over Terrain Vehicle (Hydrogen mission). It runs an Arduino
Mega sketch **exactly as written** against the arena rules and a model of the OTV. It's a single web
page with no backend.

## How to open it

* **Easiest:** double-click `index.html`. It uses the embedded copies of the sketches.
* **Reads the .ino files live:** in this folder run `python -m http.server 8765` and open
  <http://localhost:8765>.
* If you edit a `.ino` and use the double-click method, run `node tools/embed_sketch.js` to refresh
  the embedded copies.
* No browser:
  * `node tools/headless.js 7 --log` runs seed 7 and prints the log.
  * `node tools/headless.js 1 --trials 200` runs a batch of 200 seeds.
  * `node tools/selftest.js` checks the simulator itself.

## The sketches (pick one in the "Sketch" dropdown)

| file | what it is |
|---|---|
| `sketch/navigation.ino` | the original sketch, unchanged (its bugs are kept on purpose) |
| `sketch/navigation_v2.ino` | **the full mission in the original sketch's style**, tuned to finish in under 5 minutes |
| `sketch/staged.ino` | the full mission as numbered stages, simple helpers (slower route) |
| `sketch/staged_detailed.ino` | an earlier, longer version of `staged.ino` |

### What `navigation_v2.ino` does

1. Drive down to the mission site and stop with the **front** 2 cm from it.
2. Back up, turn around, and line the **back edge** (photoresistors) up with the site.
3. Back in until the back is 2 cm from the LEDs, within 0.5 cm sideways. If it misses, drive out and
   try again, up to 3 tries.
4. Print "Doing the mission!".
5. Go to lane 1 (x = 0.9). Stop at each obstacle row (y = 0.5, 1.0, 1.5) and take one ultrasonic
   reading:
   * under 70 cm = a block in column 1
   * 70–160 cm = a block in column 2
   * farther = that row has the rumble
6. Cross column 1 in a row where column 1 is empty, and column 2 in a row where column 2 is empty,
   so it never crosses the rumble.
7. Drive under the limbo until the whole OTV is past it.

Simulated results over 100 seeds (6.1 cm/s, weak front-right wheel on):

* **Goal:** whole OTV through the limbo on 100 of 100.
* **Time:** 178–293 s, median 214 s.
* **Site:** all 5 LED colors read right and both arm probes on their pads on 97 of 100.

## What the fake Arduino copies from the real one

* **Types:** `int` is 16-bit and truncates (`const int X = .4;` holds 0). `double` is a 32-bit float,
  same as `float`.
* **Blocking calls:** `delay()` blocks while the motors keep running.
* **Vision:** `Enes100.getX/getY/getTheta` return `-1` when the marker isn't visible, and each call
  waits for the WiFi module.
* **Macros:** `abs()` is a macro, so `abs(Enes100.getTheta() - angle)` calls `getTheta()` twice.
* **Pins:** `analogWrite()` sets the pin to OUTPUT.
* **Ultrasonic:** it fires on the trigger's falling edge. `pulseIn` waits for the echo and returns 0
  on timeout.
* **Sim time:** time only moves when the sketch spends it. Physics runs on a fixed 5 ms grid, so the
  same seed gives the same result at any speed.

## Arena (from the ENES100 arena PDF and mission details)

* **Size and zones:** 4 × 2 m. Landing 0–0.8, obstacles 0.8–2.8, open 2.8–3.4, goal 3.4–4.0.
* **Start and site:**
  * The OTV starts at A (0.5, 1.5); the mission site is centered at B (0.5, 0.5).
  * Both are configurable: `arena.start_square` and `arena.site_jitter`.
  * The site is a 20 × 20 cm box with its LED side facing the start.
* **Obstacles:**
  * Columns at x = 1.5 and 2.3, rows at y = 0.5, 1.0 and 1.5, one obstacle per row.
  * Two solid blocks and one rumble. The rumble is never in the start row.
  * The ultrasonic doesn't see the rumble (toggle in Config).
* **Limbo:** at x = 3.4, top half, 18.4 cm clearance, 22 cm side walls.
* **Log:** at x = 3.4, bottom half.

## OTV model

* **Size:** 35 × 25 cm, 17.9 cm tall.
* **Wheels:** mecanum, read from the real pin numbers (EN at 0 = coast, IN1 = IN2 = brake). The
  right-back motor is wired reversed.
* **Speed:** 6.1 cm/s straight at PWM 255 (12 rpm × 97 mm wheel). Turning is 0.314 rad/s at PWM 55.
  Both scale linearly with PWM.
* **Weak front-right wheel:** `front_right_efficiency` 0.7. With standard mecanum rollers it slides
  the OTV to the right when driving forward.
* **Vision:** 10 Hz, 0.1 s lag, about 0.5 cm noise (guesses, in Config).

## Mission lineup test (Mission tab)

* **LEDs:** only one LED is lit. For each color, the test checks that the matching photoresistor
  (back edge, 2 cm apart, A0–A4 = White, Red, Yellow, Green, Blue) reads brightest.
* **Servo arm:** level at 45°, with two probes, one on each fuel cell contact pad. The calculator
  suggests probe positions and lengths for where the OTV actually stopped.

## Files

| file | what it does |
|---|---|
| `js/cparse.js`, `js/interp.js` | read and run the sketch like an Arduino Mega |
| `js/shim.js` | fake Arduino + Enes100 library |
| `js/sim.js` | the world: clock, pins → wheels, vision, ultrasonic, collisions, outcomes |
| `js/otv.js` | mecanum wheel model |
| `js/arena.js` | random arena from a seed, collision and ultrasonic geometry |
| `js/mission.js` | LED and servo arm lineup |
| `js/config.js` | **every number** (also editable in the Config tab) |
| `js/render.js`, `js/ui.js`, `index.html`, `css/style.css` | the page |
| `tools/` | embed script, headless runner, self-tests, stage runner |

## Unknowns worth measuring on the real OTV

* **Spin speed:** at PWM 150 (`navigation_v2.ino` uses it for big turns).
* **Ultrasonic distances:** what it reads next to a column-1 block and a column-2 block.
* **Marker:** where it sits on the OTV (the sim assumes the center).
* **Vision:** lag and WiFi call time.
* **Arm:** servo shaft position and pad orientation.
