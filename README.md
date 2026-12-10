# vex-901e

Code for team 901E's V5 robot (the "V4" build): a six-motor drive, a cascade
lift, a piston claw that closes by itself on a piece, and a flapper that flips
the field's toggles. It is a [PROS](https://pros.cs.purdue.edu) project built
on **RW-Template** ("RW" below), a library that provides odometry and the
drive moves (`moveToPoint`, `turnToAngle`, `followPath`, ...).

`TODO.md` is the practice checklist: what to measure and tune on the real
robot. Most numbers in the code are starting guesses until that is done, and
the autons and the MCL have only ever run in the simulator.

## Contents

1. [How it fits together](#how-it-fits-together)
2. [Controls](#controls)
3. [Folder map](#folder-map)
4. [Build, upload, simulate, test](#build-upload-simulate-test)
5. [Settings: where each number lives](#settings-where-each-number-lives)
6. [Every file and function](#every-file-and-function)
7. [The autons](#the-autons)
8. [How the robot knows where it is](#how-the-robot-knows-where-it-is)

## How it fits together

PROS calls four functions in `src/main.cpp`:

| When | Function | What it does |
|---|---|---|
| Power-on | `initialize()` | Sets the motor voltage cap, then starts every subsystem: drive, lift, claw, toggle, MCL, brain screen, controller screen. Each subsystem runs its own background task from then on. |
| Autonomous | `autonomous()` | Turns the driver's automatic claw off and calls `runAuton()`, which runs the auton picked on the brain or controller. |
| Driver control | `opcontrol()` | Loops every 10 ms: sticks to the drive, L1/L2 and Down to the lift, B to the claw, R1/R2 to the toggle flapper. |
| Disabled | `disabled()`, `competition_initialize()` | Empty. |

Background tasks, all started from `initialize()`:

| Task | File | Job |
|---|---|---|
| Lift | `src/sub/lift.cpp` | Drives the lift motors toward the height asked for, with limits at both ends. |
| Claw | `src/sub/claw.cpp` | Watches the claw's distance sensor and closes the claw when a piece is in it. |
| MCL | `src/sub/mcl.cpp` | During an auton, corrects the robot's x and y from the four distance sensors. |
| Brain screen | `src/sub/brain_screen.cpp` | Auton picker, motor temperatures, position, the Distance page. |
| Controller screen | `src/sub/controller_screen.cpp` | Match clock, battery, motor health, the menu. |
| Run log | `src/sub/runlog.cpp` | During an auton, saves the run to the SD card. |

## Controls

**Controller, driving**

| Input | Does |
|---|---|
| Left stick up/down | Drive forward/back |
| Right stick left/right | Turn (`SPLIT_ARCADE` in `config.hpp`) |
| L1 / L2 (held) | Lift up / down |
| Down arrow | Lift back to 0 (the bottom) by itself; L1 or L2 takes over |
| B | Open or close the claw by hand. It normally closes by itself on a piece. |
| R1 | One flip of the toggle flapper |
| R2 (held) | Turn the flapper by hand |

**Controller, menu**

| Input | Does |
|---|---|
| X | Open or close the menu (it closes itself after 5 s) |
| Up | Next menu item |
| A / Left | Change the item (A forward or start/confirm, Left back or cancel) |

Menu items: **Auton** (pick the auton), **Brakes** (hold or coast in driver
control), **Timer** (restart the match clock), **Cal dist** (push the robot
48 in by hand, press A, paste the printed `wheel_distance_in`), **Cal turn**
(spin it 360 degrees by hand, press A, paste the printed `imu_scale`).
Before a match (robot disabled) A and Left change the auton without opening
the menu.

**Brain screen**

| Button | Main page | Distance page |
|---|---|---|
| Left / Right | Previous / next auton | Tape distance down / up 1 in |
| Middle | Go to the Distance page | Back to the main page |

The main page shows the auton, drive motor temperatures by port, battery,
lift height, toggle angle and x / y / heading. The Distance page shows each
distance sensor's reading and works out its scale (see `TODO.md` section 4).

## Folder map

```
src/main.cpp            what runs at power-on, in autonomous and in driver control
src/rw-config.cpp       RW's settings: drive and sensor ports, wheel size, PID gains, sensor positions
src/sub/                one file per subsystem (drive, lift, claw, toggle, MCL, screens, log, calibration)
src/auton/              the autons: auton.hpp (numbers), moves.cpp (building blocks),
                        routes.cpp (the routes), practice.cpp (calibration and test runs)
include/                one header per subsystem, config.hpp (our ports and settings),
                        rw/ and pros/ (library headers, not ours)
firmware/               the PROS and RW-Template libraries the robot links against
sim/                    the simulator: runs an auton on this computer and writes a replay
test/                   the lift's logic tested against a simulated winch
vr-skills/              a separate Python program for VEX VR Skills; nothing to do with the robot code
TODO.md                 the practice checklist
```

## Build, upload, simulate, test

**Robot** (needs the PROS CLI and toolchain):

```
pros make          # build
pros upload        # upload to the brain
pros terminal      # see what the code prints
```

**Simulator** (needs only a C++ compiler). Runs one auton on a simulated robot
and field and writes an HTML replay to `sim/out/`:

```
sh sim/run-sim.sh --list
sh sim/run-sim.sh "Red Left 5" --start -62.61,-6,90 --frame 7.14,7.64,6.14 --goal-seat 3.0,3.2,6.0
```

Always give `--start`, the auton's own starting position. Without it the
simulated walls are not where the code thinks they are.

| Auton | `--start` |
|---|---|
| Red Left 3 / 4 / 5, Red Solo AWP, Skills (`--time 60`) | `-62.61,-6,90` |
| Red Right 2 | `-6,-62.61,0` |
| Blue Left 3 / 4 / 5, Blue Solo AWP | `62.61,6,270` |
| Blue Right 2 | `6,62.61,180` |

Other useful options: `--seed N` (a different random run), `--wall stick`
(a wall that grips a corner instead of letting it slide), `--help`.

**Lift test:** `bash test/run_tests.sh`. One test, `stops_at_the_bottom`, is a
known failure: coming down fast the lift coasts about 3 degrees past its
bottom limit.

## Settings: where each number lives

| What | File |
|---|---|
| Drive motor, IMU and distance sensor ports; wheel size; PID gains; feedforward; where each distance sensor sits on the robot | `src/rw-config.cpp` |
| Lift, claw, ratchet motor ports; lift heights; driving feel; the test voltage cap (`TEST_VOLTAGE_MV`, **set to 0 before a match**) | `include/config.hpp` |
| Lift tuning (gain, limits, slow zones) | `include/lift.hpp` |
| Toggle flapper tuning | `include/toggle.hpp` |
| Distance sensor scales (`SCALE_RIGHT` / `BACK` / `LEFT` / `FRONT`) | `include/mcl.hpp` |
| MCL tuning | top of `src/sub/mcl.cpp` |
| Robot size, field positions, auton speeds | `src/auton/auton.hpp` and the constants in `src/auton/moves.cpp` |

## Every file and function

"Internal" functions are only used inside their own file.

### `src/main.cpp`

| Function | What it does |
|---|---|
| `limitMotorVoltage()` | Internal. Caps every motor at `TEST_VOLTAGE_MV`; at 0 it restores the full 12 V. |
| `initialize()` | Starts everything (see above). |
| `autonomous()` | Runs the picked auton. |
| `opcontrol()` | The driver loop (see Controls). The drive is paused while a calibration is running. |
| `disabled()`, `competition_initialize()` | Empty. |

### Drive: `include/drivetrain.hpp`, `src/sub/drivetrain.cpp`

| Function | What it does |
|---|---|
| `initDrive()` | Calibrates the IMU, starts RW's odometry, puts the drive in coast. |
| `driveControl()` | Arcade drive from the sticks, shaped by the settings in `config.hpp`. Called every loop in driver control. |
| `applyDriverBrakes()` | Sets the drive to the driver's choice of hold or coast (`driverBrakeHold`). |
| `motorTemps(motors)` | Port, temperature and plugged-in state of each motor in a group, for the screens. |
| `deadband(value)` | Internal. Ignores stick values under `STICK_DEADBAND`. |
| `turnScale(throttle)` | Internal. Less turn authority standing still, more at speed. |
| `rampTurn(current, target)` | Internal. Limits how fast the turn output may change, so turns start smoothly. |

### Lift: `include/lift.hpp`, `src/sub/lift.cpp`

Heights are in winch degrees above the bottom. The lift must be all the way
down when the program starts: that position becomes height 0.

| Function | What it does |
|---|---|
| `initLift()` | Zeroes the lift where it is and starts its background task. |
| `liftManual(power)` | Hand control (L1/L2), + is up. Anything but 0 cancels a `liftTo()` move. |
| `liftTo(height)` | Starts a move to a height and returns at once, so the robot can drive while the lift moves. |
| `liftHome()` | Brings the lift back down to 0 by the motor encoders (the Down arrow). Same as `liftTo(0)`. |
| `liftMoving()` | True while a `liftTo()` move is still going. |
| `liftStatus()` | Whether the encoders can be read, whether it is zeroed, and the height. |
| `readSensor(raw)` | Internal. Reads the lift motors' encoders; false if neither answers. |
| `liftRpm()` | Internal. How fast the lift motors are turning. |
| `loop()` | Internal. The task: every 10 ms asks `LiftControl` for a power and sends it. |

The logic itself is in the header, apart from the motors, so the test can run it:

| Piece | What it does |
|---|---|
| `LiftControl::setZero(raw)` | Calls the current position height 0. |
| `LiftControl::height(raw)` | Encoder reading to height. |
| `LiftControl::manual(power)` | Switches to hand control, or back to idle at 0. |
| `LiftControl::goTo(height, raw, now)` | Starts a move. At or under `LIFT_BOTTOM` means "the bottom". |
| `LiftControl::update(raw, rpm, enabled, now)` | Returns the motor power for this moment: proportional to the distance left, never under `LIFT_MIN_POWER`, stopping at the target, at either limit, or after 3 s. |
| `LiftControl::bottomLimit(power, raw)` | Never unwinds the winch past the bottom; slows on the way to it. |
| `LiftTop::limit(power, raw, rpm, now)` | Learns where the top is from the first full-power stall going up, then slows near it and stops just under it. |

### Claw: `include/claw.hpp`, `src/sub/claw.cpp`

| Function | What it does |
|---|---|
| `initClaw()` | Starts the autograb task. The claw starts open. |
| `clawGrab()` / `clawRelease()` / `clawToggle()` | Close, open, switch. |
| `clawClosed()` | True if the claw is closed. |
| `autograbArm(armed)` | While armed, the claw closes the first time the sensor sees something closer than `AUTOGRAB_MM`, then disarms. |
| `autograbAuto(on)` | Driver control: re-arms by itself whenever the claw is open and empty, so each new piece is grabbed with no button. Autons turn it off. |
| `autograbArmNear(x, y, radius, lift_after)` | For grabbing on the move: arms the sensor and also closes once the robot is within `radius` of a field point (the backup if the sensor misses). Can start the lift as soon as the claw shuts. |
| `autograbHow()` / `autograbWhenMs()` | How the last armed grab closed (`'s'` sensor, `'o'` position) and when. |
| `autograbWait(timeout_ms)` | Waits for an armed grab to fire, then disarms. True if the claw is closed. |
| `setClaw(close)` | Internal. Moves the piston. |
| `loop()` | Internal. The task that watches the sensor and the position trigger. |

### Toggle flapper: `include/toggle.hpp`, `src/sub/toggle.cpp`

The ratchet motor turns the flapper. There is no sensor on the toggle: a flip
is one turn of the flapper and nothing checks the toggle's colour. Start the
program with the flaps parked clear. The header explains the ratchet and what
to check on the robot.

| Function | What it does |
|---|---|
| `initToggle()` | Sets up the ratchet motor. |
| `flipToggle()` | One flip, waits until done. False if it jammed or the motor isn't wired. With no motor it just waits `TOGGLE_FLIP_MS`. |
| `flipToggleAsync()` | The same without waiting (R1). |
| `toggleManual(held)` | Turns the flapper while R2 is held. |
| `toggleStatus()` | Motor wired or not, flapper angle, whether a flip is running. |
| `flapperTurned(degrees)` | Internal. How far the flapper has turned, from the motor's encoder. |
| `pastRest(turned)` | Internal. How far past the last rest angle the flapper is. |
| `stopFlapper()` | Internal. Stops the motor and leaves it free to be turned by the lift. |
| `turnFlapper(minTravel)` | Internal. Turns to the next rest angle; gives up after 2 s. |
| `asyncFlip()` | Internal. The task `flipToggleAsync()` starts. |

### MCL (position from the distance sensors): `include/mcl.hpp`, `src/sub/mcl.cpp`

See [How the robot knows where it is](#how-the-robot-knows-where-it-is).

| Function | What it does |
|---|---|
| `initMcl()` | Starts the background task. |
| `mclEnable(on)` | On at the start of an auton (puts every piece back on its map), off at the end (prints a one-line summary). |
| `mclTaken(x, y)` | Tells it the robot has taken the piece at that field point, so it no longer blocks a sensor. |
| `distanceSensor(i)` | Sensor `i` (0 right, 1 back, 2 left, 3 front): its name, where it sits on the robot, which way it faces, its scale. |
| `sensorInches(sensor)` | A sensor's reading in inches, or -1 if it sees nothing or is unplugged. |
| `uniform()`, `gaussian(sigma)` | Internal. Random numbers. |
| `spreadAround(x, y)` | Internal. Places all 150 guesses around a position. |
| `wallDistance(...)` | Internal. How far along a sensor's beam the first wall is. |
| `circleDistance(...)` | Internal. How far along a beam a goal is, or -1 if the beam misses it. |
| `plan(...)` | Internal. Decides whether one reading can be used: is the beam near square to a wall or square on a goal, and is anything in the way. |
| `weigh(...)` | Internal. Makes each guess count for more the better it explains the reading. |
| `resample()` | Internal. Replaces unlikely guesses with copies of likely ones. |
| `movePosition(xAxis, by)` | Internal. Moves the robot's x or y. |
| `step()` | Internal. One update, every 30 ms: move the guesses with the robot, weigh them by new readings, ease the position toward them. |
| `loop()` | Internal. The task: remembers recent positions (readings are about 40 ms old) and calls `step()`. |

### Calibration: `include/tuner.hpp`, `src/sub/tuner.cpp`

The two hand calibrations in the controller menu. The PIDs are tuned by hand
with the `Test: turn` and `Test: drive` autons (see `TODO.md`).

| Function | What it does |
|---|---|
| `startDistCal()` | Lets the drive coast; push the robot 48 in, confirm, and it prints the `wheel_distance_in` to paste. |
| `startTurnCal()` | The same for one full turn by hand; prints `imu_scale`. |
| `confirmCal()` | The A press that ends a calibration. |
| `cancelTune()` | Stops a calibration. Moving a stick does the same. |
| `shouldStop()`, `claim(kind)`, `calibrate(...)` | Internal. Stick-abort check, "only one at a time", and the shared calibration task. |

### Run log: `include/runlog.hpp`, `src/sub/runlog.cpp`

| Function | What it does |
|---|---|
| `runLogStart(autonName)` | Starts `/usd/run_NNN.csv` for this run. Safe with no SD card. |
| `runLogStop()` | Closes it. Also happens by itself when the robot is disabled or after 70 s. |
| `say(format, ...)` | Prints like `printf`, and into the run log when one is open. The auton code prints through this. |
| `sinceStart()`, `closeFile()`, `logDir()`, `nextRunNumber(dir)`, `sampler()` | Internal. Timing, file handling, and the task that writes the position 20 times a second. |

### Brain screen: `include/screens.hpp`, `src/sub/brain_screen.cpp`

| Function | What it does |
|---|---|
| `startBrainScreen()` | Starts the screen's task. |
| `draw()` | Internal. The main page. |
| `drawDistance()` | Internal. The Distance page. |
| `scaleFor(i, rawIn)` | Internal. A sensor's scale once it has sat still, square to a wall, at the tape distance for 2 s. |
| `mean(readings)` | Internal. Average. |
| `printSide(line, label, motors)` | Internal. One line of motor temperatures. |
| `loop()` | Internal. Reads the three screen buttons and redraws every 50 ms. |

### Controller screen: `src/sub/controller_screen.cpp`

| Function | What it does |
|---|---|
| `startControllerScreen()` | Starts the screen's task. |
| `drawSplash`, `drawPreMatch`, `drawAuton`, `drawDriver` | Internal. The screen for each phase: start-up, before the match (auton, battery, motors plugged in), autonomous (timer), driver (clock, battery, hottest motor or a dead port). |
| `drawMenu()`, `drawCalLine(...)` | Internal. The menu and its calibration lines. |
| `handleButtons(phase, now)` | Internal. X / Up / A / Left. |
| `change(item, step, now)`, `calButton(item, step)` | Internal. What A and Left do on each menu item. |
| `checkMotors()` | Internal. Counts plugged-in drive motors and finds the hottest. |
| `currentPhase(sinceBoot)` | Internal. Which screen to show. |
| `setLine`, `send`, `rumble`, `blink`, `bar`, `center`, `scanner` | Internal. Text helpers; `send` sends only lines that changed, since the radio takes one line per 50 ms. |
| `loop()` | Internal. The task. |

### Autons: `src/auton/`

`auton.hpp` holds the robot's measurements, the field positions and what each
file offers the others. Every route is written for **red**; blue runs the same
route turned 180 degrees. Positions are in inches from the field centre (walls
at +-70.25), headings are compass (0 = +y, 90 = +x).

**`moves.cpp`: the building blocks**

| Function | What it does |
|---|---|
| `at(point)`, `turned(heading)` | Turn a red position or heading into the right one for the alliance being run. |
| `msFor(inches)` | A safety time limit for a move of that length. |
| `step(what)` | Prints how long the step that just ended took. |
| `aimAt(point)` | Turns to face a field point. |
| `driveToField(point, volts)` | Drives straight to a field point. |
| `startAtToggle(centre, heading, firstLift, rollOff)` | The start of every route: sets the position, turns the MCL on, grips the preload, flips the toggle, starts the lift, rolls off the wall. |
| `grab(piece, name, nextLift)` | Stop-and-turn pickup of a loose Cup+Pin. |
| `score(goal, liftHeight, name)` | Stop-and-turn score: drives in, lets go, backs off to where it can turn. |
| `settle()` | Stops dead and holds for a moment. |
| `grabWallStack(stack, faceWall, fromSide, name, nextLift, via)` | Takes a stack off a wall: curves in at 45 degrees until a front corner touches, turns square about that corner, grabs, sets the position from the wall and the stack, backs out. |
| `curve(points, reverse, stop, topIps)` | Drives one smooth curve through the points. |
| `take(piece, name, nextLift, via)` | Picks up a loose Cup+Pin without stopping. |
| `scoreOn(goal, liftHeight, name, via)` | Curves into a goal, lets go while pressing onto it, and sets the position from the goal (the "goal seat"). |
| `backAway(straight, then)` | Backs off a goal, then a reverse curve toward the next piece, lowering the lift once clear. |
| `flipToggleAt(centre, heading, via)` | Reverses onto a second toggle, flips it, and sets the position from the wall. |
| `distanceTo`, `bearingTo`, `degreesApart`, `clawStop` | Internal. Geometry helpers. |
| `aimIfNeeded(target, maxOff)` | Internal. Turns on the spot only when the target is far off the nose. |
| `detour`, `roomToTurn`, `aroundObstacles` | Internal. Find and drive through a point beside a goal, stack or loader that is in the way. |
| `liftLeft`, `waitLiftNear`, `topSpeedForLift`, `legLength` | Internal. Time the drive so the lift is ready on arrival. |
| `clawTo(...)` | Internal. Drives so the claw ends on a point; shared by `grab` and `score`. |
| `backOffToTurn(goal)` | Internal. Backs off just far enough to turn without hitting the goal or a wall. |
| `squareMotion()` | Internal. The squaring turn in `grabWallStack`. |
| `clawFromGoal`, `seatReset` | Internal. The goal-seat position reset in `scoreOn`. |

`DriveLimits` (in `auton.hpp`) raises the top speed and acceleration for one
route and puts them back when the route ends.

**`routes.cpp`: the routes**

| Function | What it does |
|---|---|
| `redLeft`, `redLeft4`, `redLeft5`, `redSoloAwp`, `redRight`, `skills`, `none` | The routes (next section). |
| `asBlue<route>()` | Runs a red route as blue. |
| `runAuton()` | Runs the picked auton, with the run log around it, and stops the drive at the end. |
| `registerSimAutons()` | Simulator only. Gives the simulator the list of autons. |

**`practice.cpp`: set-up and test runs, picked like autons**

| Function | What it does |
|---|---|
| `calFeedforward()` | "Cal: feedforward". Measures the drive's feedforward; copy the three numbers into `rw-config.cpp`. |
| `calDriveLog()` | "Cal: drive log". Records 15 s of driving for the simulator's fitter. |
| `testTurn()` | "Test: turn". Eight turns; prints how far off each ended, the overshoot and the settle time. |
| `testDrive()` | "Test: drive". 24 in forward and back, twice, with the same report. |
| `testMove`, `testTurnBy`, `testDriveBy`, `traceTask`, `readHeading`, `readDriven` | Internal. Record and judge one test move. |

## The autons

The number in a name is how many pins it puts on goals. Each has a Blue twin
except Skills.

| Auton | Starts | What it does |
|---|---|---|
| Red Left 3 | Left wall toggle | Toggle; preload and the corner Cup+Pin on the red goal; the Midfield Cup+Pin on the black goal. Stop-and-turn moves. |
| Red Left 4 | Left wall toggle | Toggle; preload, a wall stack and a loose Cup+Pin on the red goal; a wall stack on the black goal. Curved moves. |
| Red Left 5 | Left wall toggle | Toggle; preload, wall stack and corner Cup+Pin on the red goal; Midfield Cup+Pin and wall stack on the black goal. |
| Red Right 2 | Bottom wall toggle | Toggle; preload and the corner Cup+Pin on the red goal. |
| Red Solo AWP | Left wall toggle | Both toggles and three goals for the Autonomous Win Point alone. Needs faster drive limits nobody has confirmed on the robot, and finishes right at 15 s in the simulator. |
| Skills | Left wall toggle | Red Left 3, then the bottom toggle. Only the start is planned. |
| Cal: feedforward, Cal: drive log, Test: turn, Test: drive | Anywhere | Practice runs (above). |

## How the robot knows where it is

1. **Odometry (RW).** The drive motors' encoders and the IMU track x, y and
   heading all the time. There are no tracking wheels, so wheel slip adds error.
2. **Contact resets.** When the robot is pressed on something whose place is
   known, the position is set from it outright: seated on a goal after scoring,
   front on a wall holding a wall stack, back flat on a wall at a toggle.
3. **MCL.** Between those, the right, back and left distance sensors, and the
   claw's sensor looking forward while the claw is open, keep x and y from
   drifting. The heading is always the IMU's.

How the MCL works: 150 guesses of where the robot is move along with the
odometry. Each new sensor reading makes the guesses that explain it count for
more, and the robot's position is eased toward their average by at most 0.3 in
per step, so a move in progress never sees a jump.

- It measures from the four **walls** (only when the beam is within 12 degrees
  of square to one) and the eight outer **goals**.
- **Loaders, wall stacks, loose Cup+Pins, the centre goal and the toggles** are
  in the way: a beam that would cross one is ignored until the robot has taken
  that piece.
- A reading that fits nothing (another robot in the beam) changes nothing.
- If a wall reading says the position is 2 to 6 in out three readings in a
  row (wheels spinning against a wall), the position is moved in one go.

Every auton ends with a line on the terminal such as
`MCL: 116 readings used, moved the position +0.05 in in x and -0.41 in in y in all (0 in one go)`.
Save those from practice runs. To switch the MCL off for a test, comment out
`mclEnable(true)` in `startAtToggle()` in `src/auton/moves.cpp`.
