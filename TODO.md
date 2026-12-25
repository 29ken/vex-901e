# 901E practice plan (V4 robot)

The newest code is `main`. The autons have only ever run in the
simulator, so expect the first real runs to be off, and tune from there. Work
down sections 0 to 7 in order. When a step gives you a number, put it in the
named setting and upload again.

`sim3d/` and the `SIM3D_...` settings named below are in the 3D simulator's own
repository, [vex-3d-simulator](https://github.com/29ken/vex-3d-simulator).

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
- [ ] **To watch an auton slowly:** set `AUTON_SPEED` in `include/config.hpp` to
      0.5 (half speed; it is 1 now, full speed). Slowed, a route takes longer than 15 s, so run it in
      Programming Skills mode (60 s). **Set it back to 1 before a match**, and
      before timing a route or tuning its speeds.
- [ ] **Toggle ratchet, robot off:** raise the lift by hand and the flaps stay
      still (clicking); lower it and they turn. The other way round means the
      pawls are on backwards.
- [ ] **Toggle ratchet, robot on:** hold L2. The flaps turn and the lift does
      not move. If the lift moves, make `RATCHET_MOTOR` negative
      (`include/config.hpp`).
- [ ] **Flap angle:** hold L2 until "Flaps" on the brain screen reads 180. The
      flaps should be exactly half a turn on. If not, `RATCHET_MOTOR_RPM`
      (`include/config.hpp`) or `RATCHET_TURNS_PER_FLAP_TURN`
      (`include/toggle.hpp`) is wrong. (The ratio was 3 until 2026-12-22;
      the V4 CAD's teeth give 2.)
- [ ] **Flip a real toggle:** how many half turns of the flaps turn it red, and
      how many turn it blue? `TOGGLE_FLIPS_RED` and `TOGGLE_FLIPS_BLUE` in
      `src/auton/moves.cpp` (both 2). Time one flip: `FLIP_MS` in
      `src/sub/toggle.cpp` (500). Watch which way the flaps' tips behind the
      robot move. The code and the 3D simulator assume up from below, so the
      other alliance's colour comes up first and ours takes two flips; if one
      sweep already shows our colour, set both to 1. Also see that the toggle
      ends seated on its mounts
      (`sim3d/README.md`, "What the runs showed", point 5).
- [ ] **Toggle defense piston:** put the three-wire port its solenoid's cable is
      in (A to H on the brain) in `DEFENSE_PISTON_PORT` (`include/config.hpp`;
      'A' is only a placeholder). With air in the tank, press B: the frame folds
      out. B again: it folds back in. If it is out as soon as the program
      starts, swap the two tubes on the piston.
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
- [ ] **(Optional) Pull test, for the wheels' grip.** The drive log can't measure
      it. Bring a luggage scale, strong cord and zip ties.
      - **Weigh** the robot with the same luggage scale, battery in and lift down:
        cord under the two inner drive rails, front and back, never by the claw
        or the lift.
      - **Hook on at the back:** tie the cord to the back ends of the two inner
        drive rails (about 1 in off the floor, 7.5 in apart). The CAD has an
        upright screw with a nylon spacer inside each end. Join the cords in an
        even V about 2 ft behind the robot and hook the scale there, clear of the
        ramp plate, the flaps and the chain.
      - **Pull** on clean tiles with Brakes on HOLD (controller menu) and the
        sticks let go. Keep the scale low and level, pull straight back, and
        slowly harder. Film the scale and a wheel: read the force just as the
        robot slides with its wheels not turning. Do it 5 times and take the
        lowest.
      - **If the wheels turn**, the motors gave out (they should hold about 18 lb,
        calculated). Robot off, zip-tie all four wheels to the rails, and pull
        again. Cut the ties before driving.
      - **Grip** in in/s^2 = pull force / weight * 386. 12 lb on a 15 lb robot is
        309.
      - Keep `profile_max_accel` (`src/rw-config.cpp`, 150) at or below about 40%
        of the grip: the routes needed that in the simulator. 150 needs a grip of
        about 350, a pull of about 0.9 times the robot's weight.
      - Lowering it costs time: at 120, Solo AWP ended at 15.1 s in the
        simulator, too late.
      - **Sideways too**, for the 3D simulator: cord round the middle of one
        side rail, about 1 in up, and pull straight out to the side, slowly. The
        omni wheels' rollers turn: read the force once it rolls steadily.
        Sideways grip = that force / weight. The 3D simulator guesses 0.2
        (`SIM3D_SIDE_GRIP`, `sim3d/README.md`).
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
      - `LIFT_GRAB` (`LIFT_CARRY` is in the file too, but nothing uses it: skip it)
      - `LIFT_ALLIANCE_GOAL`: claw over an empty red goal
      - `LIFT_NEUTRAL_GOAL`: claw over a black goal with its starting yellow pin
      - `LIFT_PER_PIN`, `LIFT_PER_CUP_PIN`: how much higher for each pin or
        Cup+Pin already stacked
      - The claw's height off the tiles at two "Lift" readings far apart.
        Inches / degrees is `LIFT_INCHES_PER_DEGREE` (0.0272 now, an estimate:
        every lift height is worked out from it), and `SIM3D_LIFT_IN_PER_DEG`
        in the 3D simulator (`sim3d/README.md`).
- [ ] **Does the lift hold?** With a Cup+Pin in the claw, raise it with R1 to the
      black-goal height and let go. If it sinks at all, the autons will drop
      pieces short. `src/sub/lift.cpp` already calls `lift.brake()` (HOLD)
      whenever the lift's power is 0.
      In the 3D simulator the lift sinks 0.5 to 1.6 in during a route.
- [ ] **Lift speed:** time it from the bottom to the third-piece height with a
      piece in the claw. Degrees per second into `LIFT_SPEED_DPS` in
      `src/auton/auton.hpp` (1100). If the lift bounces when it arrives, lower
      `LIFT_KP` in `include/lift.hpp` toward 0.5.
- [ ] **Where a held piece sits:** hold a Cup+Pin in the claw over a goal and
      measure from the robot's centre to the piece's centre. `CLAW_REACH` in
      `src/auton/auton.hpp` (6.25). Every score is off by whatever this is off by.
- [ ] **The claw running empty:** hold the claw's intake with nothing in it for
      2 s and read the claw motor's current (and speed). Over `CLAW_SPIKE_MA`
      (900, `include/claw.hpp`) while slower than `CLAW_SQUEEZE_RPM` (25) means
      the code says "gripped" on nothing and drops
      the rollers to `CLAW_GRIP_POWER` before the piece arrives. The autons start
      the claw at the start of each approach, so this decides every grab after the
      preload. In the 3D simulator it reads about 680 mA (`sim3d/README.md`, "The
      claw"), but that rests on estimates.
- [ ] **Measure the claw, for its CAD** (5 min, a ruler). In Ken's video the real
      claw isn't the size of "V4 Roller Claw (draft from photos)":
      - [ ] pivot shaft to roller shaft, middle to middle (CAD 3.90 in, the video
            looks like 2.65)
      - [ ] between the flex wheels on one shaft, middle to middle (CAD 3.1 in top
            to middle and 2.3 in middle to lowest; IMG_5754.mov looks like 3.6 and
            1.6)
      - [ ] how soft a flex wheel is: press one on a kitchen scale until it reads
            2 lb and measure how far the rim squashes (the 3D simulator guesses
            0.3 in: `SIM3D_WHEEL_STIFF`)
      - [ ] between the two roller shafts, the claw shut and fully open (the video:
            about 3.0 and 6.2 in)
- [ ] **One auton grab of a loose Cup+Pin**, with `grabLoosePiece` as the routes
      run it (the claw starts at the start of the approach): does the claw still
      pull the piece in when it gets there, or are the arms shut and the rollers
      stopped?
- [ ] **Does one flip turn the toggle one face or two?** With the claw motor's
      strength on the ratchet motor too, the 3D simulator turns it two, to the
      other alliance's colour. If the real one does that, flip with less voltage.
- [ ] **Does a pin slide down in the claw?** Take a standing pin off the tiles,
      mark on the pin where the rollers touch it, raise the lift and drive a
      little. Ken says the real claw holds the preload properly (2026-12-22). In
      the 3D simulator it now slides about 0.15 in and leans about 5 degrees
      (before a fix there, about 1.3 in and up to 19 degrees). If the real one does slide, a
      higher `LIFT_ALLIANCE_GOAL` gives more room.
- [ ] **Letting go of a Cup+Pin:** grip one, lift it, open the claw over a goal.
      Does it let go at once? In the one 3D run where the claw took a Cup+Pin,
      the arms jammed on it at 14 and 11 degrees; the code took the stall as
      "open" and the robot backed away with the piece.
- [ ] **Lift heights over what is already on a goal:** a black goal starts with a
      yellow pin (its top 9.1 in up), and a Cup+Pin on a goal adds about 6.7 in.
      `LIFT_NEUTRAL_GOAL` is 9.82 in. On top of a goal's height, `LIFT_PER_PIN`
      (3.27 in) is added for a pin of ours on it, and `LIFT_PER_CUP_PIN` (6.74 in)
      for each Cup+Pin.
- [ ] **For the 3D simulator, three quick measurements** (`sim3d/README.md`,
      "Estimates"): the claw arm's drag (hold the claw motor still and pull an arm
      round on its shaft with the luggage scale at a known distance: force x
      distance); a cup on a tile, tilt the tile until it slides (friction = tan
      of the angle); a known weight on a flap's tip, how far it drops.
- [ ] **Catch width:** how far off centre do the rollers still take a piece? The
      routes count on 1.2 in either side.
- [ ] **Claw times:** how long it needs to pull a piece in (`CLAW_PULL_IN_MS`,
      100) and to let go (`CLAW_LET_GO_MS`, 110), in `src/auton/auton.hpp`.
- [ ] **Driving through a loose piece:** does it catch at 45 in/s? If not, lower
      `GRAB_SPEED` in `src/auton/moves.cpp`. 30 costs Solo AWP about 0.1 s.
- [ ] **A wall stack by hand:** robot 28 degrees off square (`WALL_GRAB_DEG`), the tip of the
      brace nearest the wall touching it, the stack between the rollers. Do the
      rollers take it? Does the cup beside it get in the way? A bare cup touches
      each wall stack on both sides; in the 3D simulator the closed rollers hit
      them and the stack is never taken with them there.
- [x] **Into a wall stack's swing:** no longer applies. The grab doesn't swing
      onto the stack any more (it drives straight in, `src/auton/moves.cpp`), and
      `WALL_SWING_ENTRY_IPS` is gone.
- [ ] **Turning on a goal:** arriving at an angle, the robot can pivot on the
      goal instead of sitting in its notch; then the log says "Goal seat: still
      turning" and no reset is made. If the log says that while the claw is
      really in the notch, raise `SEATED_STEADY_DEG` (1 degree in 50 ms).
- [ ] **Pressing into a goal:** does the robot ride up on the goal's base (the
      front aligners clear it by nothing in the CAD)? In the 3D simulator it can,
      and then sits on it with its wheels spinning.
- [ ] **Match loading:** with a drive team member holding the loader up, drive in
      and take a piece.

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
- [ ] **Can they see the walls, and at what angle? (the cone)** The MCL now
      uses readings at any angle up to `MAX_INCIDENCE_DEG` (60) off square, and
      takes a sensor to see a cone `BEAM_HALF_DEG` (14, a guess) either side of
      where it points, reporting the nearest thing in it. Against a wall at an
      angle that is the edge of the cone nearest square, not the middle. To
      measure both: park one sensor's lens a known distance D from a wall,
      square to it (tape, square to the wall), then turn the robot on the spot
      by 0, 10, 20, 30, 40, 50 and 60 degrees (IMU) and write down the reading
      at each. Do D = 12 and 24 in. While the cone's edge is still square or
      past it (angle up to BEAM_HALF_DEG) the reading stays about D; past that
      it is D / cos(angle - BEAM_HALF_DEG). Find the BEAM_HALF_DEG that fits
      (the 3D simulator: `SIM3D_BEAM_HALF_DEG`) and put it in
      `src/sub/mcl.cpp`, and `CONE_TAN` = tan of it. The angle where readings
      jump about or go to 9999 is where the beam glances off: set
      `MAX_INCIDENCE_DEG` 5 to 10 degrees under it. The walls are clear
      plastic at the sensors' height, so this may well be lower than 60.
- [ ] **Slip, driving normally:** run an auton with nothing in the way. The
      MCL's line at the end says "the wheels slipped N in (M steps)". On clean
      driving N should be under about 1 in; if it is more, the encoders and the
      IMU disagree in ordinary turns: raise `SLIP_IGNORE_DEG` in
      `src/sub/mcl.cpp` until it is. Then push the robot by hand against a wall
      while it drives: N should grow.
- [ ] **Goal seats:** in a run's log, each score says "Goal seat:" and either
      resets the position or says why not ("still moving", "still turning",
      "RW had the claw"). Check a few against where the robot really was.
- [ ] **Where the sensors sit:** with the robot's back flat on a wall, "back"
      should read about 5.7 in; with a side flat on it, that side should read
      about 2.2 in. Off by an inch or more: measure that sensor and correct its
      offset in `src/rw-config.cpp`. (X and Y on this page come from the wheels,
      so they don't test this.)

## 5. The field (15 min)

- [ ] **Start position (changed 2026-12-22):** back flat on the wall, with the
      side of the drivetrain in line with the inner edge of the mount under the
      toggle's bar. Before, it was the end of the bar, 1.92 in further out: there
      the outer flap has the mount's shelf under it, and in the 3D simulator it
      jammed. Nothing on the robot catches the toggle's mount, the flaps don't
      touch the toggle (<SG1>), and one flip from there turns it. If you set up by
      another mark, put the robot centre's distance from the toggle's middle in
      `START_ALONG_WALL` in `src/auton/auton.hpp` (4.86).
- [ ] **Pieces:** check these against the real field. They come from the official
      field CAD, in inches from the field's centre (walls at 70.25), in
      `src/auton/auton.hpp`: `YELLOW_BY_CORNER`, `YELLOW_BY_MIDFIELD`, and
      `STACK_FROM_WALL` (1.62, wall face to the stack's centre).
- [ ] **Cups:** wall stacks gray half up, loose Cup+Pins clear half up. The
      points in the README count on it.

## 6. Run the autons

Run each one 3 to 5 times, mark where the robot stops with tape, and read the
terminal. The simulator has no real pieces, rollers or other robots, so these
runs are the first test of every grab. (The 3D simulator, `sim3d/`, has the
pieces and the claw's rollers, but its numbers are estimates.)

- [ ] **Red Left 4, slowly first:** set `TOP_SPEED` in `src/auton/auton.hpp` to
      25 (it still fits in 15 s), then raise it in steps until grabs start
      missing, and go back one step. Place the robot square: over all 12 routes in
      the simulator, 1 degree off spoiled 1 run in 6, and 2 degrees 2 in 3.
      At full speed, watch the first bend into the red goal: does the robot slide
      wide of it? Tape where the preload lands. The 3D simulator can't tell yet
      whether omni wheels slide about 7 in wide there or hardly at all (its two
      sideways models, `sim3d/README.md`); this run decides. In the 3D simulator,
      lowering `path_max_lateral_accel` didn't help: a turn made while moving
      slides about 4 in per radian at any speed. A turn on the spot doesn't slide.
- [ ] **Red Left 5.** Watch the stop after the Midfield Cup+Pin, at the partner's
      quadrant.
- [ ] **Red Solo AWP**, once Left 4 works. It ends at 14.7 s of the 15, so it
      needs the full speed. Watch the second toggle: do the flaps reach it, and
      does anything catch with the lift up? If the robot ends up to one side,
      move `BOTTOM_TOGGLE_RIGHT_HALF` in `src/auton/auton.hpp`. Tell the partner
      before the match: don't flip the bottom toggle (the code always flips it
      and can't see its colour), end off the wall, and stay out of the right half
      of the bottom quadrant from about 9 s.
- [ ] **One Right and one Blue auton.** They are the Red Left routes mirrored and
      turned, so if only the Right one misses, look at the left turns.

What to watch, and what to change:

| You see | Change |
|---|---|
| A loose piece missed the same way every time | That grab's aim point in `routes.cpp` |
| Loose pieces missed at random | Lower the speed number on that path's points |
| Wall stack off-centre the same way, Left 4 or 5 | The line-up point before it in `routes.cpp`, or the angle it turns to there (210 or 330) |
| Wall stack off-centre the same way, Solo AWP | The line-up before it in `routes.cpp`: the angle it turns to (210), or the point it drives through |
| Bumps the wall at a wall stack | Raise `WALL_STOP_OFF_WALL` |
| The drive in at a wall stack ends short of it | Lower `WALL_STOP_OFF_WALL` |
| Touches the wall as it turns after a wall stack | Lower `BACK_OUT_TO_TURN` (125) toward 100 |
| "Goal seat" lines, but the robot isn't really pressed on the goal | Measure the goal's centre ahead of the robot's when pressed on: `GOAL_FROM_CENTRE_WHEN_SEATED` (6.2) |
| The last `MCL:` line has a handful of readings | The sensors are mostly being ignored: section 4 |
| The last `MCL:` line moved the position several inches | The drive's distance, or a sensor's scale or offset, is off |
| `MCL: ... readings running ... may be out by` away from the second toggle | The wheels slipped, or a robot was in the beam: tell Claude |

`BACK_OUT_TO_TURN` is in `src/auton/auton.hpp`; the other names in capitals are
at the top of `src/auton/moves.cpp`.

## 7. Bring back

- [ ] Every number you changed (commit the files).
- [ ] `rw_drive_log.csv`, and every `run_NNN.csv` with a note of where that run
      really ended.
- [ ] A video of one wall-stack grab from above, if you can.

## Later

- [ ] **Use the claw's grip in autons:** skip the goal when the claw is empty
      (now the rollers only stop before it, and the robot still drives in). The
      wall-stack push already ends when the motor feels the piece. First see
      whether `Claw: gripped` can be trusted on the robot.
- [x] **The rest of Skills:** done: `skills()` in `routes.cpp` is a full 60 s run.
- [ ] **The older routes** (Left 3, Right 2) stay on the picker for now,
      but were written for the old clamping claw: don't pick one at a match. Their
      `simpleGrab()` still waits 80 ms for a claw sensor that is gone.
- [x] **Distance sensor map:** done: the bare cups are on it, and the loose
      Cup+Pins are at the field CAD's positions (`src/sub/mcl.cpp`). No difference
      in the simulator.
- [ ] **A brain-screen page** that lists what is plugged into each port.
