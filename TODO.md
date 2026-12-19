# 901E practice plan (V4 robot)

The newest code is branch `ken`. The autons have only ever run in the
simulator, so expect the first real runs to be off, and tune from there. Work
down sections 0 to 7 in order. When a step gives you a number, put it in the
named setting and upload again.

## For Ken to decide

- [ ] **Solo AWP when the partner has already flipped the bottom toggle.** The
      code always flips it once and can't see its colour, so it may turn ours
      back. What should it do?
- [ ] **The older routes** (Left 3, Right 2, Skills) are still on the picker but
      were written for the old clamping claw. Re-do them for the rollers, or
      take them off? Don't pick one at a match until then.
- [ ] **Two rules to check in the current manual** (last read in v1.1):
      - May a drive team member hold the loader up while the robot takes a piece?
      - The custom plastic limit (it was 12 pieces). The V4 CAD shows 7
        polycarbonate pieces, plus 6 toggle flaps cut from VEX's large flaps. Do
        the cut flaps count?

## 0. Bring

- [ ] This Mac, a tape measure, and masking tape to mark where the robot stops.
- [ ] A microSD card formatted FAT32 (16 or 32 GB), in the brain before it is
      switched on. Every auton run then saves itself as `run_NNN.csv`. Don't pull
      the card out while a program is running.

## 1. First check (15 min)

**Every time, before starting the program:** lift all the way down, and the
toggle flaps turned by hand to where they are clear of everything. The code
counts both from where they are when it starts.

- [ ] The controller says MOTORS 6/6 OK. Push the robot by hand: X, Y and H on
      the brain screen change the right way.
- [ ] **First drive at low power:** `TEST_VOLTAGE_MV` = 3000 in
      `include/config.hpp` caps every motor at 3 V. Try every button (README,
      "Controls"). **Set it back to 0 afterwards.**
- [ ] **Toggle ratchet, robot off:** raise the lift by hand and the flaps stay
      still (clicking); lower it and they turn. The other way round means the
      pawls are on backwards.
- [ ] **Toggle ratchet, robot on:** hold L2. The flaps turn and the lift does
      not move. If the lift moves, make `RATCHET_MOTOR` negative
      (`include/config.hpp`).
- [ ] **Flap angle:** hold L2 until "Flaps" on the brain screen reads 180. The
      flaps should be exactly half a turn on. If not, `RATCHET_MOTOR_RPM`
      (`include/config.hpp`) or `RATCHET_TURNS_PER_FLAP_TURN`
      (`include/toggle.hpp`) is wrong.
- [ ] **Flip a real toggle:** how many half turns of the flaps turn it red, and
      how many turn it blue? `TOGGLE_FLIPS_RED` and `TOGGLE_FLIPS_BLUE` in
      `src/auton/moves.cpp` (both 1). Time one flip: `FLIP_MS` in
      `src/sub/toggle.cpp` (500).
- [ ] **Lift ends:** the string doesn't start winding the wrong way at the
      bottom. Nothing slows the lift at the top, so don't hold R1 into the stop.
- [ ] **Open the claw with the lift down.** In the CAD the lowest wheels would
      touch the front braces.

## 2. Drive (30 min). Before any auton

`Cal turn` and `Cal dist` were done on 2026-12-11. Redo them (controller menu,
X) only if the wheels or the gearing change. The other runs are in the auton
picker.

- [ ] **`Cal: feedforward`**, 4 ft clear in front and behind. Copy the three
      numbers into `drive_kS`, `drive_kV`, `drive_kA` in `src/rw-config.cpp`. It
      never ends: stop the program once the numbers show. The 4, 5 and AWP
      routes drive their curves with these.
- [ ] **`Cal: drive log`**, 4 ft clear all round, about 15 s. Saves
      `rw_drive_log.csv` to the SD card. On the Mac:
      `sh sim/fit-profile.sh rw_drive_log.csv`. **The most important run here:**
      the routes assume 57 in/s and 150 in/s^2, read off 11111Y's video
      (`TOP_SPEED` in `src/auton/auton.hpp`, `profile_max_accel` in
      `src/rw-config.cpp`). In the simulator, with slower acceleration or less
      grip than that, no run came out clean.
- [ ] **`Test: turn`** (13 s, use Programming Skills mode) and **`Test: drive`**
      (8 s). Each prints how far off a move ended, its overshoot and its settle
      time. Change `turn_kp` / `turn_kd`, then `distance_kp` / `distance_kd`, in
      `src/rw-config.cpp`:
      - Raise P until it overshoots, raise D until that stops, and repeat until D
        can't stop it. Go back to the last good pair. Add a little I only if it
        keeps ending short.
      - Aim for under 1 degree and 0.3 in of overshoot, and the shortest settle time.
      - Turns go both ways in the test: the Right autons are the Left ones
        mirrored, so left turns have to be as good as right ones.

## 3. Lift and claw (20 min)

- [ ] **Lift heights:** raise by hand with R1 and read "Lift" on the brain
      screen. In `include/config.hpp` (all guesses now):
      - `LIFT_GRAB`, `LIFT_CARRY`
      - `LIFT_ALLIANCE_GOAL`: claw over an empty red goal
      - `LIFT_NEUTRAL_GOAL`: claw over a black goal with its starting yellow pin
      - `LIFT_PER_PIECE`: how much higher for each piece already stacked
- [ ] **Lift speed:** time it from the bottom to the third-piece height with a
      piece in the claw. Degrees per second into `LIFT_SPEED_DPS` in
      `src/auton/auton.hpp` (1100). If the lift bounces when it arrives, lower
      `LIFT_KP` in `include/lift.hpp` toward 0.5.
- [ ] **Where a held piece sits:** hold a Cup+Pin in the claw over a goal and
      measure from the robot's centre to the piece's centre. `CLAW_REACH` in
      `src/auton/auton.hpp` (6.25). Every score is off by whatever this is off by.
- [ ] **Catch width:** how far off centre do the rollers still take a piece? The
      routes count on 1.2 in either side.
- [ ] **Claw times:** how long it needs to pull a piece in (`CLAW_PULL_IN_MS`,
      100) and to let go (`CLAW_LET_GO_MS`, 150), in `src/auton/auton.hpp`.
- [ ] **Driving through a loose piece:** does it catch at 45 in/s? If not, lower
      `GRAB_SPEED` in `src/auton/moves.cpp`. 30 costs Solo AWP about 0.1 s.
- [ ] **A wall stack by hand:** robot 22 degrees off square, the tip of the
      brace nearest the wall touching it, the stack between the rollers. Do the
      rollers take it? Does the cup beside it get in the way?
- [ ] **Match loading** (if the rule allows it): with the loader held up, drive
      in and take a piece.

If the claw needs retuning (`include/claw.hpp`): never grips, lower
`CLAW_SPIKE_MA`; grips on nothing, raise it; a piece slips, raise
`CLAW_GRIP_POWER`; it sags shut, raise `CLAW_OPEN_HOLD_POWER`, or lower that if
the motor gets hot.

## 4. Distance sensors (20 min)

Brain screen, middle button = Distance page. "Left" and "right" are seen from
behind the robot, looking toward the claw.

- [ ] **Front sensor's port:** put the real one in `front_sensor(21)` in
      `src/rw-config.cpp`. 21 is only a free port. Autons don't need this sensor;
      the run log records it.
- [ ] **Left and right:** cover the right-hand sensor. If "left" drops instead
      of "right", swap ports 2 and 8 in `src/rw-config.cpp`.
- [ ] **Back sensor's side:** the CAD has it 2.5 in left of the middle. If it is
      on the right, take the minus off `back_sensor_offsetX` in
      `src/rw-config.cpp`.
- [ ] **The brace in front of the back sensor:** take the left toggle-defense
      brace off, park square to a wall about 2 ft away, and compare "back" with a
      tape measure. The toggle's chain is right beside the beam, so this shows
      whether that is seen too. If it reads right, cut the short brace: 6 holes
      of 1x1 angle, bolted 4 holes down the upright and 3 holes along the
      crossbar from the corner screw. Then check "back" again.
- [ ] **Save the short brace in the V4 CAD** (Cmd+S in Fusion), or undo it.
- [ ] **Scales:** set the tape distance with left/right, park one sensor's lens
      that far from a wall, square to it, and wait 2 s. Put its "x" number in
      `SCALE_RIGHT` / `SCALE_BACK` / `SCALE_LEFT` in `include/mcl.hpp`.
- [ ] **Can they see the walls?** The walls are clear plastic at the sensors'
      height. Try each sensor at 6, 12, 24 and 36 in, and at 0, 10 and 20 degrees
      off square. If readings go wrong below 12 degrees, lower
      `MAX_OFF_SQUARE_DEG` in `src/sub/mcl.cpp`.
- [ ] **Where the sensors sit:** with the robot's back flat on a wall, "back"
      should read about 5.7 in; with a side flat on it, that side should read
      about 2.2 in. Off by an inch or more: measure that sensor and correct its
      offset in `src/rw-config.cpp`. (X and Y on this page come from the wheels,
      so they don't test this.)

## 5. The field (15 min)

- [ ] **Start position:** back flat on the wall, with the side of the drivetrain
      in line with the end of the toggle's triangular bar. Nothing on the robot
      catches the toggle's mount, the flaps don't touch the toggle (<SG1>), and
      one flip from there turns it. If you set up by another mark, put the robot
      centre's distance from the toggle's middle in `START_ALONG_WALL` in
      `src/auton/auton.hpp` (6.78).
- [ ] **Pieces:** check these against the real field. They come from the official
      field CAD, in inches from the field's centre (walls at 70.25), in
      `src/auton/auton.hpp`: `YELLOW_BY_CORNER`, `YELLOW_BY_MIDFIELD`, and
      `STACK_FROM_WALL` (1.62, wall face to the stack's centre).
- [ ] **Cups:** wall stacks gray half up, loose Cup+Pins clear half up. The
      points in the README count on it.

## 6. Run the autons

Run each one 3 to 5 times, mark where the robot stops with tape, and read the
terminal. The simulator has no real pieces, rollers or other robots, so these
runs are the first test of every grab.

- [ ] **Red Left 4, slowly first:** set `TOP_SPEED` in `src/auton/auton.hpp` to
      25 (it still fits in 15 s), then raise it in steps until grabs start
      missing, and go back one step. Place the robot square: over all 12 routes in
      the simulator, 1 degree off spoiled 1 run in 6, and 2 degrees 2 in 3.
- [ ] **Red Left 5.** Watch the stop after the Midfield Cup+Pin, at the partner's
      quadrant.
- [ ] **Red Solo AWP**, once Left 4 works. It ends at 14.7 s of the 15, so it
      needs the full speed. Watch the second toggle: do the flaps reach it, and
      does anything catch with the lift up? If the robot ends up to one side,
      move `BOTTOM_TOGGLE_RIGHT_HALF` in `src/auton/auton.hpp`. The partner has to
      end off the wall and stay out of the right half of the bottom quadrant from
      about 9 s.
- [ ] **One Right and one Blue auton.** They are the Red Left routes mirrored and
      turned, so if only the Right one misses, look at the left turns.

What to watch, and what to change:

| You see | Change |
|---|---|
| A loose piece missed the same way every time | That grab's aim point in `routes.cpp` |
| Loose pieces missed at random | Lower the speed number on that path's points |
| Wall stack off-centre the same way, Left 4 or 5 | The line-up point before it in `routes.cpp`, or the angle it turns to there (210 or 330) |
| Wall stack off-centre the same way, Solo AWP | `WALL_CURVING_IN_ENDS_WIDE` |
| Bumps the wall at a wall stack | Raise `WALL_PUSH_STOP_SHORT` |
| The swing ends too near or too far from the stack | `WALL_SWING_RADIUS` |
| Touches the wall as it turns after a wall stack | Lower `BACK_OUT_TO_TURN` (125) toward 100 |
| "Goal seat" lines, but the robot isn't really pressed on the goal | Measure the goal's centre ahead of the robot's when pressed on: `GOAL_FROM_CENTRE_WHEN_SEATED` (6.0) |
| The last `MCL:` line has a handful of readings | The sensors are mostly being ignored: section 4 |
| The last `MCL:` line moved the position several inches | The drive's distance, or a sensor's scale or offset, is off |
| `MCL: ... readings running ... moved` away from the second toggle | The wheels slipped, or a robot was in the beam: tell Claude |

`BACK_OUT_TO_TURN` is in `src/auton/auton.hpp`; the other names in capitals are
at the top of `src/auton/moves.cpp`.

## 7. Bring back

- [ ] Every number you changed (commit the files).
- [ ] `rw_drive_log.csv`, and every `run_NNN.csv` with a note of where that run
      really ended.
- [ ] A video of one wall-stack grab from above, if you can.

## Later

- [ ] **A grip test** to go with the drive log, which can't measure wheel slip
      without tracking wheels. Not written yet.
- [ ] **Use the claw's grip in autons:** end the wall-stack push when the motor
      feels the piece, and skip the goal when the claw is empty. First see
      whether `Claw: gripped` can be trusted on the robot.
- [ ] **The rest of Skills:** only the first 16 s of 60 are planned.
- [ ] **If the older routes stay:** `simpleGrab()` still waits 80 ms for a claw
      sensor that is gone.
- [ ] **Distance sensor map:** add the bare cups and move the loose Cup+Pins to
      the field CAD's positions. No difference in the simulator.
- [ ] **A brain-screen page** that lists what is plugged into each port.
