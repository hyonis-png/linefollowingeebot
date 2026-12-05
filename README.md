# COE538 Robot Guidance Project (Motorola HCS12 Assembly)

An autonomous line-following and maze-solving **eebot** robot written in **Motorola/Freescale HCS12 (MC9S12C32) assembly language** for the COE538 Microprocessor Systems final project.

The robot traverses an unknown black-tape maze, records every intersection and branch decision in memory, backtracks out of dead ends, and includes a stack-based return mode that inverts the stored path to drive from the destination back to the start without hitting any walls.

---

## Demo Video

Watch the robot navigate the maze on YouTube:

[![Watch the Demo](https://img.shields.io/badge/YouTube-Watch%20Demo-red?style=for-the-badge&logo=youtube)]([https://youtu.be](https://youtu.be/ap7HTTGOHIM)/YOUR_VIDEO_LINK_HERE)

---

## Key Features

* **Analog Line Following & Recovery:** Reads the eebot's 5-sensor optical guider array (Bow `A`, Port `B`, Mid `C`, Starboard `D`, and differential Line sensor `E-F`) via the HCS12 ADC. Uses differential steering on `E-F` for straightaways, side-sensor recovery on tight curves, and an expanding sweep search if the line is completely lost.
* **Dynamic Maze Exploration & Backtracking:** Detects intersections and T-junctions, stores available branches as bitmasks, and uses the front bumper to detect dead-end walls—triggering a reverse, a bow-sensor-assisted 180° U-turn, and backtracking to the last unexplored branch.
* **Stack-Based Return Run (Bonus Implementation):** Stores the solved path in stack-indexed arrays (`DEPTH`). Pressing the rear bumper at the end stops the robot; pressing it again flips 180° and pops/inverts each stored entry direction (`(ENTRY_DIR + 2) & 0x03`) to retrace the maze back to the start with zero wall collisions.
* **Real-Time LCD Diagnostics:** Outputs live hexadecimal sensor readings and the active state machine code on the 2x20 LCD for on-track calibration and debugging.

---

## State Machine

| State | LCD Code | Behavior |
| :--- | :---: | :--- |
| `ST_STOP` | `S:S` | Idle with motors off; waits for front bumper press. |
| `ST_WAIT` | `S:W` | Debounces and waits for front bumper release to start. |
| `ST_SEARCH` | `S:F` | Follows the black tape, maps intersections, and explores the maze. |
| `ST_BACK` | `S:B` | Reverses from a dead end and backtracks to try an untried branch. |
| `ST_DONE` | `S:D` | Stopped at destination (or start); waits for rear bumper press. |
| `ST_RETURN` | `S:R` | Pops and inverts the stored path stack to return from end to start. |

---

## Maze Memory Architecture

Intersections are tracked using four parallel arrays indexed by `DEPTH`, with headings encoded as `0 = North`, `1 = East`, `2 = South`, `3 = West`:

* `ENTRY_DIR` — Direction the robot was facing when entering each intersection (inverted during backtracking and the return run).
* `OPTIONS` — Bitmask of all detected branches at that intersection.
* `TRIED` — Bitmask of branches already explored.
* `SOLUTION` — Currently selected direction for the active path.

---

## Engineering Challenges & Debugging Log

### 1. Hardware Variance & Sensor Calibration
On day one, the robot spun in circles because every eebot unit has slightly different optical sensor tolerances and motor wear. Using the live LCD hex readout, we calibrated the dark/light threshold (`DARK_THRESH`) and differential line-center window (`LINE_LOW` / `LINE_HIGH`) specifically for our assigned unit, and made sure to use the same physical robot throughout testing.

### 2. Backtracking State-Machine Bug (Biggest Challenge)
During testing, after hitting a second dead-end wall and backtracking to an intersection, the robot repeatedly turned right back into the previously visited dead end instead of taking the untried left branch.
* **Root Cause:** In `STATE_BACK` (`SB_NO_BUMP`), the code checked `TRACK_READY` (and ran `ACQUIRE_LINE`) *before* checking `IS_INTERSECTION`. Because `ACQUIRE_LINE` issues steering commands, the robot steered onto a branch before consulting its stored maze memory.
* **Fix:** Reordered `SB_NO_BUMP` to prioritize intersection detection over line acquisition, and added a fallback condition to trigger an intersection whenever both side sensors (`SENSOR_PORT` and `SENSOR_STBD`) detect black tape simultaneously.

### 3. Turn Timing & Sensor-Assisted U-Turns
Fixed timer delays caused the robot to under-rotate (~120° instead of 180°) on U-turns depending on battery level. We switched to a hybrid approach: pivot for a minimum tick count (`UTURN_MIN_TICKS`) to clear the old line, then poll `SENSOR_BOW` until the new line is acquired (with a wrap-safe timeout).

### 4. Demo Day Lessons & Final Result (10/10)
* **False Junctions & Speed Control:** After running 10 consecutive clean tests, a stray marker smudge on the demo track triggered a false intersection on our first graded attempt (6/10). While troubleshooting, we also learned how to implement software PWM (rapidly toggling motor enable bits) to reduce speed without relying on fixed full-throttle bursts.
* **Final Run:** After resolving the false-trigger issue on the track, the robot completed the full maze traversal cleanly for a **10/10** on the final demo. *(The stack-inverted return run is fully implemented in `STATE_RETURN` / `HANDLE_RETURN_INT`, though time constraints prevented a live bonus demo.)*

---

## Hardware & Tools

* **Microcontroller:** Motorola / Freescale MC9S12C32 (HCS12)
* **Platform:** eebot mobile robot (dual DC motors, 5-sensor optical guider, front/rear bumpers, 2x20 LCD)
* **IDE:** Freescale CodeWarrior IDE

---

## Controls

1. Place the robot on the starting line facing **East**.
2. Press and release the **front bumper** to begin maze exploration (`S:F`).
3. At the destination, press the **rear bumper** to stop (`S:D`).
4. Press and release the **rear bumper** again to spin 180° and run the inverted return path back to the start (`S:R`).


   > **Academic Integrity Notice:** This repository is shared strictly for portfolio and educational reference. If you are currently taking **COE538** (or a similar microprocessor systems course), **do not copy or submit this code as your own work**—doing so violates academic integrity policies and may result in plagiarism penalties.
