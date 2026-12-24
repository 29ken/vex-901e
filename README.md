# vex-901e

Code for team 901E's V5 robot (the "V4" build): a six-motor drive, a cascade
lift, a motor-driven ratchet claw, and a flapper that flips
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
4. [Build, upload, simulate](#build-upload-simulate)
5. [Settings: where each number lives](#settings-where-each-number-lives)
6. [Every file and function](#every-file-and-function)
7. [The autons](#the-autons)
8. [How the robot knows where it is](#how-the-robot-knows-where-it-is)

## How it fits together

PROS calls four functions in `src/main.cpp`:

| When | Function | What it does |
|---|---|---|
| Power-on | `initialize()` | Sets the motor voltage cap, then starts every subsystem: drive, lift, claw, toggle, MCL, brain screen, controller screen. The lift, claw, MCL and both screens each run their own background task from then on; the toggle has none. |
| Autonomous | `autonomous()` | Calls `runAuton()`, which runs the auton picked on the brain or controller. |
| Driver control | `opcontrol()` | Loops every 10 ms: sticks to the drive, R1/R2 and Down to the lift, L1 to the claw, L2 to the toggle flaps, B to the toggle defense's piston. |
| Disabled | `disabled()`, `competition_initialize()` | Empty. |

Background tasks, started from `initialize()` (the run log's by `runLogStart()`, when an auton starts):

| Task | File | Job |
|---|---|---|
| Lift | `src/sub/lift.cpp` | Runs the lift motors: by hand, or toward the point asked for. |
| Claw | `src/sub/claw.cpp` | Runs the ratchet claw's motor: intake until it grips, open until it stops, then a light hold. |
| MCL | `src/sub/mcl.cpp` | During an auton, corrects the robot's x and y from the three distance sensors. |
| Brain screen | `src/sub/brain_screen.cpp` | Auton picker, motor temperatures, position, the Distance page. |
| Controller screen | `src/sub/controller_screen.cpp` | Match clock, battery, motor health, the menu. |
| Run log | `src/sub/runlog.cpp` | During an auton, saves the run to the SD card. |

## Controls

**Controller, driving**

| Input | Does |
|---|---|
| Left stick up/down | Drive forward/back |
| Right stick left/right | Turn (`SPLIT_ARCADE` in `config.hpp`) |
| R1 / R2 (held) | Lift up / down |
| Down arrow | Lift back down by itself, stopping at `LIFT_BOTTOM` (3 degrees above 0); R1 or R2 takes over |
| L1 (held) | Claw intake: the claw motor spins clockwise. When it grips a piece it drops to a light grip and the lift comes up a little. |
| L1 (click) | The other way: opens the claw, then holds it open lightly |
| L2 (held) | The toggle flaps spin for as long as it is held |
| B (press) | The toggle defense's piston goes the other way: out, and on the next press back in |

**Controller, menu**

| Input | Does |
|---|---|
| X | Open or close the menu (it closes itself after 5 s) |
| Up | Next menu item |
| A / Left | Change the item (A forward or start/confirm, Left back or cancel) |

Menu items: **Auton** (pick the auton), **Brakes** (hold or coast in driver
control), **Timer** (restart the match clock), **Cal dist** (press A, push
the robot 24 in by hand, press A again, paste the printed `wheel_distance_in`),
**Cal turn** (press A, spin it 360 degrees by hand, press A again, paste the
printed `imu_scale`). Left cancels a calibration.
Before a match (robot disabled) A and Left change the auton without opening
the menu.

**Brain screen**

| Button | Main page | Distance page |
|---|---|---|
| Left / Right | Previous / next auton | Tape distance down / up 1 in |
| Middle | Go to the Distance page | Back to the main page |

The main page shows the auton, drive motor temperatures by port, battery,
lift position, flap angle and x / y / heading. The Distance page shows each
distance sensor's reading and works out its scale (see `TODO.md` section 4).

## Folder map

```
src/main.cpp            what runs at power-on, in autonomous and in driver control
src/rw-config.cpp       RW's settings: drive and sensor ports, wheel size, PID gains, sensor positions
src/sub/                one file per subsystem (drive, lift, claw, toggle, MCL, screens, log, calibration)
src/auton/              the autons: routes.cpp (the routes), moves.cpp (the moves they are built from,
                        with the numbers to tune), moves_simple.cpp (the older moves of Red Left 3
                        and Red Right 2), auton.hpp (robot size and field positions),
                        practice.cpp (calibration and test runs)
include/                one header per subsystem, config.hpp (our ports and settings),
                        rw/ and pros/ (library headers, not ours)
firmware/               the PROS and RW-Template libraries the robot links against
sim/                    the simulator: runs an auton on this computer and writes a replay
sign/                   a separate program for slot 2 that only plays the team's animation (sign/README.md)
vr-skills/              a separate Python program for VEX VR Skills; nothing to do with the robot code
TODO.md                 the practice checklist
```

## Build, upload, simulate

**Robot** (needs the PROS CLI and toolchain):

```
pros make          # build
pros upload        # upload to the brain
pros terminal      # see what the code prints
```

The robot program uploads to slot 1 as "901E". The team sign is a second
program in `sign/`, with no robot code. It uploads to slot 2 as "901E Sign":

```
cd sign
pros make
pros upload
```

**Simulator** (needs only a C++ compiler). Runs one auton on a simulated robot
and field and writes an HTML replay to `sim/out/`:

```
sh sim/run-sim.sh --list
sh sim/run-sim.sh "Red Left 5" --start -62.61,-4.86,90 --frame 7.14,7.64,6.14 --goal-seat 3.0,3.2,6.2
```

Always give `--start`, the auton's own starting position. Without it the
simulated walls are not where the code thinks they are.

| Auton | `--start` |
|---|---|
| Red Left 3 / 4 / 5, Red Solo AWP, Skills (`--time 60`) | `-62.61,-4.86,90` |
| Red Right 2 / 4 / 5, Red Right AWP | `-4.86,-62.61,0` |
| Blue Left 3 / 4 / 5, Blue Solo AWP | `62.61,4.86,270` |
| Blue Right 2 / 4 / 5, Blue Right AWP | `4.86,62.61,180` |

The simulator's auton list has the twelve roller-claw autons (Left and Right
4, 5 and Solo AWP, red and blue) and Skills. For an older route (Left 3,
Right 2) put `OLDER_ROUTES=1` in front:
`OLDER_ROUTES=1 sh sim/run-sim.sh "Red Left 3" --start -62.61,-4.86,90`.

Other useful options: `--seed N` (a different random run), `--wall stick`
(a wall that grips a corner instead of letting it slide), `--help`.

**3D simulator** (its own repository:
[vex-3d-simulator](https://github.com/29ken/vex-3d-simulator)). The same
autons with real physics: the field's goals and all its Cups and Pins as solid
bodies, the omni wheels' slide, the lift's height, and where each piece the claw
lets go lands. That repository keeps its own copy of this code (`include/`,
`src/`, `sim/`), so a change made here has to be copied there before it shows
in a 3D run. Its unmeasured numbers, and what its runs showed, are in its
`sim3d/README.md`. In that repository:

```
sh sim3d/setup.sh                                          # once (downloads MuJoCo)
sh sim3d/run-sim3d.sh "Red Left 4" --start -62.61,-4.86,90
```

## Settings: where each number lives

| What | File |
|---|---|
| Drive motor, IMU and distance sensor ports; wheel size; PID gains; feedforward; where each distance sensor sits on the robot | `src/rw-config.cpp` |
| Lift, claw, ratchet motor ports; the toggle defense piston's three-wire port (`DEFENSE_PISTON_PORT`); lift heights; driving feel; the test voltage cap (`TEST_VOLTAGE_MV`, **set to 0 before a match**) | `include/config.hpp` |
| Slower autons for watching a route (`AUTON_SPEED`, **set to 1 before a match**) | `include/config.hpp` |
| Lift tuning (gain, slowest speed, bottom limit) | `include/lift.hpp` |
| How far a toggle flip turns the flaps | `flipToggle()` in `src/sub/toggle.cpp` |
| Distance sensor scales (`SCALE_RIGHT` / `SCALE_BACK` / `SCALE_LEFT`) | `include/mcl.hpp` |
| MCL tuning | top of `src/sub/mcl.cpp` |
| Robot size, field positions | `src/auton/auton.hpp` |
| Auton speeds, distances and waits | the block at the top of `src/auton/moves.cpp` |
| The points a route drives through | `src/auton/routes.cpp` |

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

Two 200 rpm motors on the winch. Positions are in degrees of the motors'
encoders, up from 0. The lift must be all the way down when the program
starts: that position is 0.

| Function | What it does |
|---|---|
| `liftManual(power)` | Runs the two lift motors, + is up (R1/R2). 0 stops and holds. Anything but 0 takes over from a `liftTo()` move. |
| `liftTo(position)` | Moves the lift to a point and returns at once, so the robot can drive while the lift moves. |
| `liftHome()` | Brings the lift back down (the Down arrow): toward 0, stopping at `LIFT_BOTTOM`. |
| `liftPosition()` | Where the lift is now, from the motor encoders. |
| `initLift()` | Set-up, once at power-on: zeroes the encoders and starts the lift's task. |
| `powerNow(...)`, `loop()` | Internal. The task: every 10 ms works out the power (hand power, or proportional to the distance left to the point) and sends it. Never drives down below `LIFT_BOTTOM`; a move gives up after 3 s. |

### Ratchet claw: `include/claw.hpp`, `src/sub/claw.cpp`

The claw has its own motor (`CLAW_MOTOR`, port 15). Clockwise is the intake;
counter-clockwise opens the claw. There is no piston and no sensor in the claw:
the code reads the motor's current to know when it can't turn any further.

| Function | What it does |
|---|---|
| `clawGrab()` | Intake: spins clockwise at full power until the current is past `CLAW_SPIKE_MA` and the rollers have all but stopped (under `CLAW_SQUEEZE_RPM`) for `CLAW_STALLED_MS` (it has gripped), then holds at `CLAW_GRIP_POWER`. In driver control the lift then comes up by `CLAW_GRIP_LIFT`. |
| `clawRelease()` | Opens: spins counter-clockwise at full power until the motor has stopped turning for `CLAW_STOPPED_MS` (or `CLAW_OPEN_TIMEOUT_MS`), then holds open at `CLAW_OPEN_HOLD_POWER`, low enough not to burn the motor out. |
| `clawRest()` | Stops an intake that hasn't gripped anything (L1 let go). A gripped piece stays gripped. |
| `clawClosed()` | True from `clawGrab()` until `clawRelease()`. |
| `autograbArmNear(x, y, radius, lift_after)` | For autons grabbing on the move: closes once the robot is within `radius` of a field point. Can start the lift once the rollers have gripped, or `CLAW_LIFT_WAIT_MS` after the claw shuts. |
| `autograbArm(armed)` | Disarms (or arms with no position). |
| `autograbHow()` / `autograbWhenMs()` | Whether the last armed grab fired (`'o'`) and when. |
| `autograbWait(timeout_ms)` | Waits for an armed grab to fire, then disarms. True if it fired. |
| `initClaw()` | Set-up, once at power-on: starts the claw's task. |
| `currentSpike()`, `stoppedTurning()`, `setMode()`, `loop()` | Internal. The grip check (current), the fully-open check (speed), and the task that sends the motor its power every 10 ms. |

### Toggle flaps: `include/toggle.hpp`, `src/sub/toggle.cpp`

The toggle's ratchet motor (`RATCHET_MOTOR`, port 10, a 5.5W) turns the flaps.
There is no sensor on the toggle: nothing checks its colour, and where the
flaps are comes from the motor's encoder. Start the program with the flaps
parked clear: that is angle 0. The header explains the ratchet and what to
check on the robot.

| Function | What it does |
|---|---|
| `flapAngle()` | Where the flaps are: degrees turned since the program started (180 = half a turn, 360 = back where they started). |
| `spinFlaps(power)` | Spins the flaps: 127 full speed, 0 stops (L2 held). |
| `ratchetHelpLift(liftPower)` | Called by the lift, not by hand: whenever the lift goes up, the ratchet motor runs forward and helps it; otherwise it coasts. |
| `initToggle()` | Set-up, once at power-on: zeroes the encoder. |

`flipToggle()` is one flip for an auton: it spins the flaps on to their next rest angle and returns.

### MCL (position from the distance sensors): `include/mcl.hpp`, `src/sub/mcl.cpp`

See [How the robot knows where it is](#how-the-robot-knows-where-it-is).

| Function | What it does |
|---|---|
| `initMcl()` | Starts the background task. |
| `mclEnable(on)` | On at the start of an auton (puts every piece back on its map), off at the end (prints a summary). |
| `mclTaken(x, y)` | Tells it the robot has taken the piece at that field point, so it no longer blocks a sensor. |
| `distanceSensor(i)` | Sensor `i` (0 right, 1 back, 2 left): its name, where it sits on the robot, which way it faces, its scale. |
| `sensorInches(sensor)` | A sensor's reading in inches, or -1 if it sees nothing or is unplugged. |
| `uniform()`, `gaussian(sigma)` | Internal. Random numbers. |
| `spreadAround(x, y)` | Internal. Places all 150 guesses around a position. |
| `wallDistance(...)` | Internal. How far along a sensor's beam the first wall is. |
| `plan(...)` | Internal. Decides whether one reading can be used: is the beam within `MAX_INCIDENCE_DEG` of square to a wall, and is the reading off something in the way. |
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
| `startDistCal()` | Lets the drive coast; push the robot 24 in, confirm, and it prints the `wheel_distance_in` to paste. |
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

Every route is written once, for **red starting on the left wall's toggle**.
The other three starts run that same route, so a number changed in a Red Left
route changes all four:

| Start | How the Red Left route is used |
|---|---|
| Red Right (bottom wall's toggle) | Mirrored across the diagonal through red's corner: (x, y) becomes (y, x), and every turn goes the other way. This assumes the robot turns left as well as it turns right. |
| Blue Left | Turned half a turn about the field's centre: (x, y) becomes (-x, -y). Turns go the same way. |
| Blue Right | Both. |

Positions are in inches from the field centre (walls at +-70.25),
headings are compass (0 = +y, 90 = +x).

The driving itself is RW's: `followPath`, `driveTo`, `turnToAngle`,
`turnToPoint`, `moveToPoint`, `curveCircle`, `setPose`. The moves below are short
lists of those calls with the lift and the claw worked in.

**`routes.cpp`: the routes.** Start here. Each route is numbered steps, one move
a line, and every point it drives through is written in the route.

| Function | What it does |
|---|---|
| `redLeft3`, `redLeft4`, `redLeft5`, `redSoloAwp`, `redRight2`, `skills`, `none` | The routes (next section). |
| `redRight4`, `redRight5`, `redRightSoloAwp` | Set `rightSide` and run the Red Left route. |
| `blueLeft4`, `blueLeft5`, `blueSoloAwp` | Set `blue` and run the Red Left route. |
| `blueRight4`, `blueRight5`, `blueRightSoloAwp` | Set both. |
| `blueLeft3`, `blueRight2` | The older routes' blue twins. |
| `runAuton()` | Runs the picked auton, with the run log around it, and stops the drive at the end. |
| `registerSimAutons()` | Simulator only. Gives the simulator the list of autons. |

**`moves.cpp`: the moves of Red Left 4, Red Left 5, Solo AWP and Skills.** Every number
to tune at practice is in one block at the top, with its unit.

| Function | What it does |
|---|---|
| `startAtToggle(robotCentre, heading, firstLift)` | The start of every route: sets the position, turns the MCL on, grips the preload, flips the toggle, starts the lift. |
| `grabLoosePiece(piece, nextLift, through)` | Picks up a loose Cup+Pin without stopping, then starts the lift. |
| `grabWallStack(stack, nextLift, through, backOutDeg)` | Takes a stack off a wall: with the lift down and the rollers pulling, drives a path that ends in a short straight run at the stack, `WALL_GRAB_DEG` (28) degrees off square to the wall, then pushes on lightly while it waits for the rollers to stall on the stack. No grip: it backs out the way it came and stops. Gripped: the lift starts up and it backs out tail first along the wall (a pivot, a short straight, a second pivot) to `backOutDeg` off square: `BACK_OUT_TO_TURN` (125, room to turn and nearly facing the goal) unless told `BACK_OUT_ALONG_WALL` (90, when a toggle comes next). The route has to stop the robot near the run's line, facing roughly down it, first. |
| `backOntoToggleAndFlip(robotCentreAtToggle, heading)` | A second toggle: backs straight, then round one arc that ends square to the wall, onto the wall, and flips. Sets the position from the wall. |
| `scoreOnGoal(goal, liftHeight, through)` | Curves into a goal, presses onto it while the lift sets the piece down, lets go with the drive off, and sets the position from the goal. |
| `backAway(inchesStraight, thenThrough)` | Backs straight off a goal, then a reverse path toward what comes next, lowering the lift once clear. |
| `turnToFace(point)` | Turns on the spot to face a goal or piece: RW's `turnToAngle`, cut off 4 degrees early (`TURN_STOP_EARLY_DEG`) instead of RW slowing down and settling. |
| `stopAndHold()` | Stops dead and holds for a moment. |
| `followPathThrough(points, backwards, stopAtEnd, topSpeed)` | One smooth curve through the points (RW's `followPath`). |
| `onField(point or heading)` | A route's point or heading, where it is on the field for the start that's running (`blue`, `rightSide`). |
| `robotOnRoute()`, `distanceTo`, `degreesApart`, `timeLimitMs`, `logStep` | Small helpers: the robot's position in route coordinates, geometry, a safety time limit, the step timer. |
| `liftDegreesLeft`, `waitForLift`, and `topSpeedSoLiftIsReady` (internal) | Time the drive so the lift is ready on arrival. |
| `pointAhead`, `pointShortOf` | Internal. The point a distance ahead of another along a heading; the point a distance short of a target. |
| `curveToHeading` | Internal. RW's `curveCircle`, cut off before a heading (the arc onto a toggle). |

**`moves_simple.cpp`: the older stop-turn-drive moves** of Red Left 3 and Red Right 2.
Written for the piston claw; not re-measured for the roller claw.

| Function | What it does |
|---|---|
| `rollOffWall()` | Drives off the wall after `startAtToggle`. |
| `simpleGrab(piece, nextLift)` | Turn, drive to a loose Cup+Pin, stop, grab. |
| `simpleScore(goal, liftHeight)` | Turn, drive to a goal, let go, back off to where it can turn. |
| `aimIfNeeded`, `detour`, `roomToTurn`, `aroundObstacles`, `clawTo`, `clawStop`, `bearingTo`, `backOffToTurn` | Internal. |

**`auton.hpp`:** the robot's size, where the goals, wall stacks and loose pieces
are, and the list of moves.

**`practice.cpp`: set-up and test runs, picked like autons**

| Function | What it does |
|---|---|
| `calFeedforward()` | "Cal: feedforward". Measures the drive's feedforward; copy the three numbers into `rw-config.cpp`. |
| `calDriveLog()` | "Cal: drive log". Records 15 s of driving for the simulator's fitter. |
| `testTurn()` | "Test: turn". Eight turns; prints how far off each ended, the overshoot and the settle time. |
| `testDrive()` | "Test: drive". 24 in forward and back, twice, with the same report. |
| `testMove`, `testTurnBy`, `testDriveBy`, `traceTask`, `readHeading`, `readDriven` | Internal. Record and judge one test move. |

## The autons

> The routes were re-tuned in the 3D simulator on 2026-12-22 and 23: Skills is
> now a full 60 s run, the 5-pin routes place five, and Solo AWP earns the
> ordinary win point. The table, the win-point table and "Known limits" below
> were written before that. `src/auton/routes.cpp` is what each route does now.

The number in a name is how many pins it puts on goals. Each has a Blue twin
except Skills. Red Left 4, Red Left 5 and Red Solo AWP also have Right twins
(Red Right 4, Red Right 5, Red Right AWP, and blue's): the same route mirrored,
starting on the bottom wall's toggle. On a Right start the "left black goal"
below is the bottom black goal, and Solo AWP's second toggle is the left wall's
(upper half). In the simulator the Right twins score and finish like the Left
ones (20 of 20 runs each, red and blue).

| Auton | Starts | What it does |
|---|---|---|
| Red Left 3 | Left wall toggle | Toggle; preload and the corner Cup+Pin on the red goal; the Midfield Cup+Pin on the black goal. Stop-and-turn moves. |
| Red Left 4 | Left wall toggle | Toggle; preload, a wall stack and a loose Cup+Pin on the red goal; a wall stack on the black goal. Straight legs; it stops and lines up before each wall stack. Ends 12.35 s in the simulator. |
| Red Left 5 | Left wall toggle | Toggle; preload, wall stack and corner Cup+Pin on the red goal; Midfield Cup+Pin and wall stack on the black goal. It keeps out of the bottom quadrant, where the partner works, except by a few inches at the Midfield Cup+Pin. It stops and lines up before each wall stack. Ends 14.0 s in the simulator. |
| Red Right 2 | Bottom wall toggle | Toggle; preload and the corner Cup+Pin on the red goal. |
| Red Solo AWP | Left wall toggle | The Signature-event win point with no help from the partner: 7 pin halves on 3 goals and both toggles, in the order team 11111Y's robot scores them. Toggle; preload and a wall stack on the red goal; a wall stack on the left black goal; the yellow Cup+Pin by the Midfield on the bottom black goal; the wall stack by that goal, the bottom toggle with the stack still in the claw, then the stack onto the bottom black goal. Yellow and red pieces only: nothing it places scores for blue. The partner has to end off the wall and keep out of the right half of the bottom quadrant. Ends 14.7 to 14.8 s in the simulator, at 57 in/s and 150 in/s^2: speeds read off 11111Y's video, not measured on this robot. |
| Skills | Left wall toggle | Red Left 3, then the bottom toggle. Only the start is planned. |
| Cal: feedforward, Cal: drive log, Test: turn, Test: drive | Anywhere | Practice runs (above). |

### What the pieces are worth (game manual v2.2, read 2026-12-17)

A pin half counts when it can be seen: not down inside a goal, and not inside
the gray half of a cup (<SC3>). So a goal shows one half for every pin on it.
A red half is ours anywhere. A yellow half is ours only where that quadrant's
toggle is red. A blue half scores for blue, whoever put it there, so no route
takes the red-and-blue Cup+Pins on the Midfield's edges. Each black goal starts
with a yellow pin on it.

The win point (<SC8>): 6 halves and 2 goals with 2 or more at an ordinary
event; 7 halves and 3 goals with 2 or more at an event that qualifies for
Worlds (Signature events, region championships). Neither robot may end
touching the wall, and a toggle a robot is touching doesn't count. Manual v2.0
did not say that a half inside a goal is hidden, so read <SC3> again before a
Signature event.

| Auton on its own | Halves for us | Goals with 2+ | Win point |
|---|---|---|---|
| Left 4 | 5 | 2 | no |
| Left 5 | 6 | 2 | ordinary events (partner only has to leave the wall) |
| Solo AWP, partner only stays off the wall | 7 | 3 | Signature events |

### Known limits of the routes

- **Solo AWP has no spare piece** and 0.2 to 0.3 s of spare time. One missed
  piece, or a toggle that doesn't flip, and it is not the win point.
- **Solo AWP assumes the partner hasn't flipped the bottom toggle.** It always
  flips it and can't see its colour, so a toggle that is already ours may be
  turned back.
- **Nothing feels the wall in a wall-stack grab.** It is by position
  alone, too far off square for the distance sensors to help, with 0.2 to 1.5 in
  of room. (The rollers do feel the stack: with no grip the robot backs out the
  way it came.) A missed one costs the rest of the route.
- **The claw's opening has 0.19 in to spare each side of a goal.**
- **The yellow Cup+Pin by the Midfield stands on the Midfield's corner**, so the
  robot's nose is up to 4.7 in inside it for under a second. That is allowed, but
  <SG8> gives no protection there if an opponent is doing the same.
- **No tracking wheels:** the robot can't see itself slide sideways in a fast
  bend. That is only put right on a goal, on a wall, or by the distance sensors.
- **RW's curve follower is new** and, by RW's own notes, not tried on many robots.

## How the robot knows where it is

1. **Odometry (RW).** The drive motors' encoders and the IMU track x, y and
   heading all the time. There are no tracking wheels, so wheel slip adds error.
2. **Contact resets.** When the robot is pressed on something whose place is
   known, the position is set from it outright: seated on a goal after scoring,
   back flat on a wall at a toggle. (Not at a wall stack: the roller claw can't
   go flat on the wall.)
3. **MCL.** Between those, the right, back and left distance sensors keep x
   and y from drifting. The heading is always the IMU's.

> The MCL is now an EKF (`LOCALISER = 1` in `src/sub/mcl.cpp`): it measures
> from the walls at any angle, and from goals, wall stacks and loose pieces
> too. It is described at the top of `include/mcl.hpp`. What follows here, and
> the "Internal" rows of the MCL table above, describe the particle filter it
> replaced, which is still in the file (`LOCALISER = 0`).

How the MCL works: 150 guesses of where the robot is move along with the
odometry. Each new sensor reading makes the guesses that explain it count for
more, and the robot's position is eased toward their average by at most 0.3 in
per step, so a move in progress never sees a jump.

- It measures from the four **walls** only, and only when the beam is within
  `MAX_INCIDENCE_DEG` (60) degrees of square to one.
- **Goals, loaders, wall stacks and the cups beside them, loose Cup+Pins and
  the toggles** may be in the way: a reading that looks like one of them, not
  the wall, is ignored (a piece only until the robot has taken it).
- A reading that fits nothing (another robot in the beam) changes nothing.
- If a wall reading says the position is more than 2 in out three readings in
  a row (wheels spinning against a wall), and that is within 3 times how far out
  the position may be by then (6 to 30 in; 6 for a reading shorter than the
  wall), the position is moved in one go.

Every auton ends with a line on the terminal that starts like
`MCL: 116 readings used, moved the position +0.05 in in x and -0.41 in in y in all (0 in one go); ...`.
Save those from practice runs. To switch the MCL off for a test, comment out
`mclEnable(true)` in `startAtToggle()` in `src/auton/moves.cpp`.
