# 901E practice plan (V4 robot)

Branch `main` on GitHub (`v4-ken` is merged into it). Work down the page in order:
each step needs the ones before it. "Paste into" says which line of code a measured
number replaces. Re-upload after each block of pasted numbers.

Everything below was only ever run in the simulator. Expect the first real
runs to be off, and tune from there.

## What's missing for auton (checked 2026-12-18, claw lines 2026-12-19)

The routes are done in the simulator: in 720 runs (the 12 roller-claw
autons, 20 each on 3 versions of the field) every grab came within 1.33 in
of its piece and every goal sat in the claw's opening at let-go. Everything
between the simulator and the robot is still to do.

### Blocks every auton on the robot

- [x] **The ratchet claw on the robot** (`src/sub/claw.cpp`: its own motor
      on port 15, + pulls a piece in and grips, - opens; no sensor). The
      collaborator ran it with this code and it worked (Ken, 2026-12-19).
      Not yet known: how it does inside an auton (`CLAW_PULL_IN_MS`,
      `CLAW_LET_GO_MS` under "What the routes assume").
- [ ] **Calibration has never been run** (section 2). Until `Cal: drive log`
      comes back, the simulator's drive isn't our robot's.

### For Ken to decide

- [ ] **Solo AWP when the partner has already flipped the bottom toggle.** The
      code flips a set number of times (`TOGGLE_FLIPS_RED`, `TOGGLE_FLIPS_BLUE`)
      without looking at the toggle, so it may turn a red one back. What
      should it do? (Also under "Solo AWP" in "Not done yet".)
- [ ] **The older routes** (Red/Blue Left 3, Red/Blue Right 2, Skills) are
      still on the robot's picker but were written for the old clamping claw
      (`moves_simple.cpp`). Re-do them for the rollers, or take them off the
      picker so nobody picks one at a match? Skills is planned for 16.7 s of
      its 60. Their grab (`simpleGrab`) still waits 80 ms for the claw
      sensor, which is gone: the ratchet claw commit took that wait out, but
      the merge into `main` lost it (the old moves had moved file by then).
- [ ] **Two rules** to re-check in the current manual: holding the loader up,
      and the custom plastic limit (section 0).

### Not known yet, and the simulator can't tell

- [ ] **Catch width.** The routes assume a sure catch within 1.2 in of the
      claw's centre and likely to 2.0. In the simulator a grab is 0.74 in off
      on average and 1.33 at worst, past the sure 1.2. Measure how far off
      centre the rollers still take a piece.
- [ ] **The simulator has no pieces or rollers:** a grab counts when the robot
      gets close enough. Its claw motor's current never jumps either, so the
      claw never "grips" there (every wall stack says "no grip felt"). Only
      the robot can show whether the claw takes a loose piece at 45 in/s, and
      a wall stack at 22 degrees off square.
- [ ] **The goal press.** In the simulator each goal-seat reset moves the
      position about 3.6 in, mostly from the wheels spinning while it presses.
      Watch the "Goal seat: ..." lines on the robot.
- [ ] **The walls are clear plastic where the sensors aim.** In the official
      field CAD the clear panel runs 2.0 to 9.4 in up, and our sensors are
      4.2 to 8.0 in up. The simulator's sensor is one thin beam; the real one
      sees a cone. The 6, 12, 24, 36 in check in section 4 answers this.
- [ ] **No other robots in the simulator.** The MCL can't tell a robot in a
      beam from a wall. If it happens, the `MCL: ... moved` jump lines in
      section 4 show it.

### Worth adding (not in the code yet)

- [ ] **Know whether a grab worked.** The claw motor's current says when it
      has gripped (`clawHasPiece()`). Wall stacks print "gripped" or "no grip
      felt"; loose pieces don't check. Either way the route carries on and
      prints "Scored on". Later: skip the goal trip when the claw is empty.
- [ ] **End the wall-stack push when the claw grips** (the motor's current)
      instead of by position alone (see "Known limits").
- [ ] **MCL map fixes** (official field CAD): add the 16 bare cups beside the
      wall stacks and the 4 bare-cup stacks, move the loose Cup+Pins to where
      the CAD has them (the map has them 1.3 to 2.5 in off), and make the
      centre goal 3.23 in instead of 4.4. They made no measurable difference
      in the simulator, so these come after the rest.
- [ ] **The rest of Skills** (planned for 16.7 s of 60) and the brain-screen
      port page (section 0).
- [ ] **Tracking wheels** (hardware, Ken's call): without them the robot can't
      see itself slide sideways in fast bends (see "Known limits").

## Roller claw: do these first (added 2026-12-17)

Red Left 4, Red Left 5 and Red Solo AWP were re-done for the roller claw from
the CAD ("V4 Roller Claw (draft from photos)") and the official field CAD. The
other routes (Left 3, Right 2, Skills) are still the old clamping claw's: in the
roller-claw simulator they only score the preload.

### What the routes assume (none of it measured on our robot yet)

Solo AWP ends 14.7 to 14.8 s of the 15 in the simulator, so every one of these
matters. Each is a number in the code; measure it and change it.

- [ ] **Drive pace: 57 in/s top speed, 150 in/s^2.** Read off 11111Y's match
      video (their robot cruises at about 55 to 60 in/s), on Ken's word that
      ours can match it or come close. `TOP_SPEED` in `src/auton/auton.hpp`,
      `profile_max_accel` in `src/rw-config.cpp`. The simulator's drive is not
      fitted to our robot: that needs `Cal: feedforward` and `Cal: drive log`
      (section 2). The drive's free speed is 64.9 in/s.
- [ ] **A toggle flip: 0.5 s** (`FLIP_MS` in `src/sub/toggle.cpp`). Worked
      out, not timed: the 200 rpm ratchet motor turns the flaps at a third of
      its speed, half a turn of the flaps is one flip, so 0.45 s, plus
      starting up.
- [ ] **Letting go of a piece: 0.15 s** (`CLAW_LET_GO_MS`). 11111Y's robot
      sits on a goal for 0.15 to 0.2 s.
- [ ] **Pulling a wall stack in: 0.10 s after the push** (`CLAW_PULL_IN_MS`).
      With the push the robot is at the wall about 0.3 s; 11111Y's is still
      there for 0.2 to 0.33 s.
- [ ] **Picking a loose piece up at 45 in/s** (`GRAB_SPEED` in
      `src/auton/moves.cpp`). 11111Y's robot takes one at about 55. Our
      rollers' rims move at about 40 in/s with no load, so this is not known
      to work. At 30 in/s Solo AWP ends about 0.1 s later.
- [ ] **Lift speed: 1100 degrees a second** (`LIFT_SPEED_DPS`), a rough figure.
- [ ] **The second toggle** (Solo AWP): the robot backs onto the bottom wall
      with the last wall stack in the claw and the lift at the third-piece
      height, and flips with its centre 6 in right of the field's centre line.
      In the simulator it reaches the wall about 5 degrees off square and the
      press flattens it within 0.2 s, while the flaps are already turning.
      Not known: whether the flaps reach the toggle from there, whether they
      flip it while the robot is still squaring up, and whether anything
      fouls with the lift up. The lift should hold its height during a flip
      (its own two motors hold it; the ratchet motor only spins the flaps
      that way), but that has never been run.
      With the simulator's wall set to grip instead of slide, the robot ends
      the flip 0.5 to 1.2 in to the left of its spot (6 runs, all 5 pieces
      still scored). If the real robot does the same, move the spot:
      `BOTTOM_TOGGLE_RIGHT_HALF` in `src/auton/auton.hpp`.
- [ ] **How many flips turn a toggle to our colour: 1, for red and for blue**
      (`TOGGLE_FLIPS_RED`, `TOGGLE_FLIPS_BLUE` in `src/auton/moves.cpp`). By the
      official field CAD red's toggles are the mirror image of blue's (the same
      three-sided bar, turned end for end), so the number should be the same
      for both. Whether it is 1 or 2 isn't known: the CAD has no colours, and
      it depends on which way the flaps roll the bar. Check on a red toggle
      and on a blue one.
- [ ] **The Right autons assume the robot turns left as well as it turns
      right.** They are the Left routes mirrored, so every turn and every swing
      at a wall stack goes the other way. Run "Test: turn" both ways; if a
      Left route works and its Right twin doesn't, that is where to look.
      What isn't mirrored on the field (official field CAD): the red loader is
      on the left wall only, by red's corner (a Right route has nothing in its
      place on the bottom wall, so more room, not less); the goals' AprilTag
      numbers; the wall panels' numbers.
- [ ] **The simulator's walls and brakes** are simple models. The backing onto
      the toggle, the wall-stack pushes and every stop depend on them.

- [ ] **The claw's code drives the roller motor now** (`src/sub/claw.cpp`,
      port 15, a 5.5W) and it worked on the robot (Ken, 2026-12-19): see
      "Ratchet claw, first run" below. The routes call `clawGrab()` for
      "rollers pulling in / holding" and `clawRelease()` for "let go". The
      claw has no distance sensor: a wall stack counts as taken when the
      motor's current says it gripped.
- [ ] **Where a held piece sits** ahead of the robot's centre (`CLAW_REACH` in
      `auton.hpp`, 6.25). Worked out from the wheels (roller axes at 7.42,
      piece pulled through to rest behind them), not measured. If the piece
      stays pinched between the wheels instead it is about 7.3: every score
      would then land an inch long. Hold a Cup+Pin in the claw over a goal
      and measure.
- [ ] **How far off centre the rollers still take a piece.** The routes assume
      a sure catch within 1.2 in either side and likely to 2.0.
- [ ] **How fast it can drive through a loose piece** (`GRAB_SPEED`, 45 in/s) and
      how long the rollers need to pull a wall stack in (`CLAW_PULL_IN_MS`, 100).
- [ ] **Wall stacks.** The robot can't square up to the wall any more: the
      wheels stick out 1.28 in past the frame, and the cups either side of the
      stack are in the way of the frame. It runs in at 60 degrees off square,
      swings to 22, and pushes straight in until the brace nearest the wall is
      about to touch (`grabWallStack` in `moves.cpp`). By hand first: put the
      robot 22 degrees off square with that brace's tip on the wall and the
      stack between the rollers. Do the rollers take it? What happens to the
      cup beside it (the brace ends 0.3 in into where it stands)?
      - Left 4 and Left 5 stop at the line-up point and turn to face down the
        run-in first, so they drive it straight. Stack off-centre the same way
        every run there: move that route's line-up point, or the angle it
        turns to (210 or 330), in `routes.cpp`.
      - Solo AWP has no time to stop and curves in. Stack off-centre the same
        way every run there: `WALL_CURVING_IN_ENDS_WIDE` (1.2, tuned to the
        simulator).
      - Stops short of the stack, or presses on the wall and slides: `WALL_PUSH_STOP_SHORT`.
- [ ] **Backing out from a wall stack.** The robot can't turn on the spot
      between the wall and the goal: the gap is 19.94 in and the robot sweeps
      18.50 in (front corners 9.25 in from the turning centre), 1.44 in to
      spare in all. So it reverses round the circle it swung in on, tail first
      along the wall, until it is 125 degrees off square (`BACK_OUT_TO_TURN`
      in `src/auton/auton.hpp`): 9.0 in of travel, ending about 11.4 in from
      the wall and 10.5 in along it from the stack, nearly facing the goal,
      where a turn clears the goal by 3.3 in and the wall by 2.1 on paper.
      100 degrees is the least that leaves room to turn. Watch the first runs
      from above.
      - Touches the wall as it turns: lower `BACK_OUT_TO_TURN` toward 100.
      - The brace nearest the wall pushes the cup beside the stack about 1.5 in
        along the wall on the way out. Does the cup get in the way?
      - The tightest part is the way in: in the simulator the frame passes the
        goal 0.2 in clear at the least in Left 4 and Left 5, 0.7 in Solo AWP.
- [ ] **Does the claw open wide with the lift down?** In the CAD the lowest
      wheels would touch the front braces.

## 0. Before you leave for practice

- [ ] Bring: this Mac with the branch, a tape measure, an SD card in the brain,
      masking tape for marking where the robot stops.
- [ ] Decide how the code gets onto the robot (this Mac, or push the branch).
- [ ] **SD card**: a microSD card formatted FAT32 (16 or 32 GB cards come that
      way), in the brain before it is switched on. Every auton run then saves
      itself to `run_NNN.csv` on the card: where the robot thought it was 20
      times a second, the lift, the claw, the distance sensors, and every
      line the terminal would have shown. Nothing to turn on. Without a card
      the robot drives the same and saves nothing. Don't pull the card out
      while a program is running.
- [ ] Not written yet (tell Claude if you want it before practice):
      - a brain-screen page that lists what is plugged into each port.
- [ ] **Rules to confirm in the current game manual** (v2.2 at
      manuals.vex.com/v5; these two were last read in v1.1):
      - May a drive team member hold the loader up while the robot takes a
        piece? Match loading is designed around that.
      - The custom plastic limit. The CAD has 13 custom polycarbonate pieces;
        the old rule allows 12.
      The scoring and win-point rules were re-read in v2.2 on 2026-12-17: see
      "What the pieces are worth" below.
- [ ] **Fusion**: the front sleds are cut back flush with the drive channel and
      the official loader is placed in front of the robot ("Loader check").
      Neither edit is saved: save the document or undo them.

## 1. Ports and a first check (15 min)

- [x] Plug everything in and fill in the port numbers:
      - `src/rw-config.cpp`: drive motors, IMU (14), the three
        distance sensors.
      - `include/config.hpp`: lift motors, `CLAW_MOTOR` (the ratchet claw, port 15), `RATCHET_MOTOR` (the toggle, port 10).
        The lift's height comes from its motors' encoders (no lift sensor), so
        start the program with the lift down.
      - `include/config.hpp`: `RATCHET_MOTOR` and the ratchet motor's
        cartridge in `RATCHET_MOTOR_RPM`. The lift motors are 200 rpm (green);
        if that changes, change the gearset in `src/sub/lift.cpp`.
- [ ] **First motor test at low power:** `TEST_VOLTAGE_MV` in
      `include/config.hpp` caps every motor (3000 = 3 V of 12). Sticks drive,
      R1/R2 lift (the toggle's ratchet motor helps on the way up), Down arrow lift to 0, L1 held claw intake, L1 click claw
      open, L2 (held) spins the flaps. The brain screen
      shows "TEST" while it is on. **Set it back to 0 afterwards.**
- [x] **Ratchet claw, first run**: the collaborator ran it with this code
      and it worked (Ken, 2026-12-19), with the numbers in `include/claw.hpp`
      as they are. If it needs retuning later:
      - Hold L1: the ratchet should spin clockwise (intake). Click L1: the
        claw should open. If they are swapped, make `CLAW_MOTOR` negative.
      - Intake onto a piece: the terminal prints `Claw: gripped`, the motor
        drops to a light grip and the lift comes up a little. If it never
        grips, lower `CLAW_SPIKE_MA` (900, a guess for a 5.5W motor); if it "grips" on nothing, raise it. If
        the piece slips, raise `CLAW_GRIP_POWER`; change how far the lift
        comes up with `CLAW_GRIP_LIFT`.
      - Open: it should stop pushing within a moment of reaching its stop. If
        the claw sags shut, raise `CLAW_OPEN_HOLD_POWER`; if the motor gets
        hot sitting open, lower it.
- [ ] **Ratchet check, robot off:** raise the lift by hand: the toggle flapper
      should stay still (pawls clicking). Lower it by hand: the flapper should
      turn. If it is the other way round, the pawls are on backwards for the
      code.
- [ ] **Ratchet check, robot on:** hold L2. The flapper should turn
      and the lift should NOT move. If the lift moves, make `RATCHET_MOTOR`
      negative.
- [ ] **Every time, before starting the program:** turn the flapper by hand to
      where the flaps are clear of everything. The code reads the flapper from
      the ratchet motor's encoder, which starts at 0 with the program, so that
      position is where every flip stops.
- [ ] **Encoder check:** hold L2 until "Flaps ... deg" on the brain screen
      reads 180: the flapper should really be half a turn on, and at 360 back
      where it started. If not, `RATCHET_MOTOR_RPM` is the wrong cartridge, or `RATCHET_TURNS_PER_FLAP_TURN` in
      `include/toggle.hpp` isn't 3.
- [ ] Does one flip (half a turn of the flapper) flip a toggle back-on? And
      side-on (the side flaps are single, so it may need a full turn)?
- [ ] Check: the controller says MOTORS 6/6 OK. Push the robot by hand: X, Y
      and H on the brain screen change the right way.

## 2. Drive calibration (30 min). Do all of it before any auton

Controller menu: X opens it, UP steps through it, A starts.

- [ ] **Cal turn**: spin the robot exactly 360 degrees by hand, press A.
      Paste into `rw-config.cpp`: `imu_scale`.
- [ ] **Cal dist**: push the robot exactly 24 in, press A.
      Paste into `rw-config.cpp`: `wheel_distance_in`.
- [ ] **Turn PID**, then **Move PID**, by hand, with the two test autons in the
      auton picker (no pieces needed):
      - **`Test: turn`**: 90 right twice, 90 left twice, 180 right, 180 left,
        45 right, 45 left, with a pause between. About 13 s, close to Timed
        Run's 15 s, so run it in the controller's **Programming Skills** mode
        to be safe.
      - **`Test: drive`**: 24 in forward and back, twice. About 8 s; Timed Run
        is fine.
      - How teams tune (LemLib's and EZ-Template's guides agree): start with I
        and D at 0; raise P until it overshoots and bounces once or twice;
        raise D until the bounce stops; repeat, a little more P then more D,
        until no amount of D stops it, then go back to the last good pair. Use
        I only as a last resort, if it still ends short.
      - After each move the terminal (and the SD card) gets a line like
        `Test turn +90.0 deg: ended -0.65 deg off, overshot 0.00, settled
        within 1.0 deg after 0.47 s`.
      - Change one number in `rw-config.cpp` (`turn_kp`, `turn_kd`, `turn_ki`
        or `distance_kp`, `distance_kd`, `distance_ki`), upload, run again.
        Raise P until it just overshoots, raise D until the overshoot is gone,
        add a little I only if it keeps ending short. Aim for: overshoot under
        about 1 deg / 0.3 in, and the shortest settle time.
      - `Test: drive` reports the distance the robot measures itself, so do
        Cal dist first and check one run against a tape measure.
- [ ] Auton **`Cal: feedforward`** (auton picker), 4 ft clear in front and
      behind. Copy the three numbers from the brain into `drive_kS`,
      `drive_kV`, `drive_kA` in `rw-config.cpp`. It never ends: stop the
      program once the numbers show. If our brain pages cover them, read them
      from the PROS terminal. **The curved autons (Red Left 4/5) will not drive
      properly without this.**
- [ ] Auton **`Cal: drive log`**, 4 ft clear all round, about 15 s. Saves
      `rw_drive_log.csv` to the SD card. On the Mac:
      `sh sim/fit-profile.sh rw_drive_log.csv`. Keep the file: Claude re-runs
      the route search against it so the simulator drives like our robot.

How the pieces fit together (and where the robot's weight comes in):

- **The drive model** (`drive_kS`, `drive_kV`, `drive_kA`, from
  `Cal: feedforward`): how many volts give how much speed and acceleration. It
  is measured on the real robot, so its weight is included. Run it again if
  the weight changes much.
- **The limits** (top speed, acceleration, cornering): how hard the routes may
  push. They come from the drive log: the real top speed, how fast the robot
  really speeds up, and whether the wheels slip. A heavier robot gets lower
  limits. Every auton uses 57 in/s and 150 in/s^2, taken from 11111Y's video
  until our own drive log says what this robot can do.
- **The PIDs** (Turn PID, Move PID): corrections for what is left over. They
  make moves land where they should; they do not make the robot faster. Tune by hand
  (P, then D, then I).

## 3. Lift and claw (20 min)

- [ ] **Lift heights**: raise by hand with R1, read "Lift" on the brain screen.
      Paste into `include/config.hpp`:
      - `LIFT_GRAB`, `LIFT_CARRY`
      - `LIFT_ALLIANCE_GOAL`: claw over an empty red goal
      - `LIFT_NEUTRAL_GOAL`: claw over a black goal **with its starting yellow
        pin on it** (every black goal starts with one)
      - `LIFT_PER_PIECE`: how much higher for each piece already stacked
- [ ] **Lift speed**: time the lift from the bottom to the third-piece height
      and back down, with a piece in the claw. Paste units per second into
      `LIFT_SPEED_DPS` in `src/auton/auton.hpp` (1100 is a guess for 200 rpm motors).
- [ ] **Lift gain** (`LIFT_KP` 2.0 in `include/lift.hpp`), used by `liftTo()`
      and `liftHome()` (the Down arrow). Watch one auton lift move
      with a piece: if it overshoots or bounces, lower it toward 0.5.
- [ ] **Claw**: how long it takes to close on a Cup+Pin and to open
      (`CLAW_PULL_IN_MS`, `CLAW_LET_GO_MS` in `auton.hpp`, 100 and 150).
- [ ] **Claw on a cup**: close the claw on a cup by hand. A cup is about 2.3 in
      across at jaw height, an inch narrower than a pin's collar, and the CAD
      only shows the jaws open.
- [ ] **Match loading** (driver period): with a drive team member holding the
      loader up, drive in and take a piece.
      - The loader's black rail stays on the wall, 4.65 in wide and 1.3 in
        out. The jaws meet it with the claw about 1.8 to 2.2 in from the wall,
        and the piece sits 1.7 to 2.0 in out: it should reach, only just. The
        robot stops about an inch off the wall, not against it.
      - The Loader Aligner centres the robot to about an inch. The jaws need
        closer than that, so finish lining up by eye.
      - The aligner's flat plate has to flip up out of the raised loader's way.

## 4. Distance sensors (20 min)

Brain screen, middle button = Distance page.

- [ ] Each sensor: park its lens a tape-measured distance from a wall (set the
      distance with left/right), robot square to the wall, wait 2 s. Paste its
      "x" number into `include/mcl.hpp`: `SCALE_RIGHT` / `BACK` / `LEFT` /
      `FRONT`
      (the terminal prints the line ready to paste).
- [ ] Offsets: put the robot at a known spot and check the page's x/y. If it
      is off, the sensor offsets in `rw-config.cpp` are wrong.
- [ ] **Where the sensors really are** (the offsets are the V4 CAD's,
      2026-12-19). Stand behind the robot, looking toward the claw:
      - The back sensor should be 2.5 in left of the middle. The team's numbers
        of 2026-12-10 said right. If it is on the right, take the minus off
        `back_sensor_offsetX` in `src/rw-config.cpp`.
      - Cover the right-hand side sensor: "right" on the Distance page should
        drop. If "left" drops, swap ports 2 and 8 in `src/rw-config.cpp`.
      - The toggle-defense frame, folded in: in the CAD one of its braces is
        4.4 in behind the back sensor, across its beam. If "back" stays near 4
        in wherever the robot is, the sensor or the brace has to move.
      - The front sensor: put its port in `front_sensor(21)`. The CAD doesn't
        say which port it is on.
- [ ] **When the sensors are used**: all through every auton, by our own MCL
      (`include/mcl.hpp`, never run on the robot). It reads the right, back
      and left sensors while the robot drives and eases x and y toward what
      they say, a fraction of an inch at a time. It measures from the walls
      only; goals, loaders, wall stacks, loose Cup+Pins and toggles are in the
      way (a piece until it is taken). The start, the goal seat and
      back-on-the-wall still set the position outright.
      - Every auton ends with one line on the terminal:
        `MCL: N readings used, moved the position +x in in x and +y in in y`.
        Save it from a few runs. A handful of readings means the sensors are
        mostly being refused; several inches moved means the odometry or a
        sensor's scale or offset is off.
      - A line `MCL: back sensor, 3 readings running: y moved +4.0 in` is the
        position being put right in one go (wheels slipped against a wall).
        Expected at the toggle back-in; anywhere else, tell Claude.
      - To switch it off for a test: comment out `mclEnable(true)` in
        `startAtToggle()` (`src/auton/moves.cpp`).
      - RW's own MCL stays off: in the simulator it lost a score on Red Left 5.
- [ ] If the field has clear walls: try each sensor at 6, 12, 24, 36 in and at
      0, 10, 20, 30 degrees off square. Note where readings go wrong and set
      `MAX_OFF_SQUARE_DEG` in `src/sub/mcl.cpp` (12 now).

## 5. Field measurements (15 min)

- [ ] **Loose Cup+Pins**: tape-measure where each one sits from the two nearest
      walls. The code has them from a video, good to about 3 in, and the claw
      only takes 1.4 in. Red Left 3 and Red Right 2 use them
      (`VIDEO_YELLOW_BY_CORNER`, `VIDEO_YELLOW_BY_MIDFIELD` in
      `src/auton/routes.cpp`). The 4, 5 and Solo AWP routes use the official
      field CAD's positions (`YELLOW_BY_CORNER` and the rest in
      `src/auton/auton.hpp`): check those against the real field too. Inches
      from the field centre; the walls are at 70.25.
- [ ] **Wall stacks**: wall face to the centre of the stack (`STACK_FROM_WALL`,
      1.62 from the official field CAD) and the stack's centre to the centre
      of the goal in front of it (21.54 in the CAD).
- [ ] **Start position**: back of the robot on the wall at the toggle, on the
      half toward red's corner, with the drivetrain's outer side in line with
      the end of the toggle's triangular bar (robot centre 6.78 in from the
      toggle's middle, `START_ALONG_WALL` in `src/auton/auton.hpp`). The
      flapper must not touch the toggle at the start (<SG1>). Check at the
      field: the robot's back sits flat on the wall there (nothing on the
      robot catches the toggle's mount, which sticks 2.1 in out of the wall
      just past the bar's end), and one flip from there still flips the
      toggle. If you set up by a different mark, measure the robot centre's
      distance from the toggle's middle and put it in `START_ALONG_WALL`.
- [ ] Which way up are the cups? Game manual v2.2 has the wall stacks' cups
      gray half up and the loose Cup+Pins' cups clear half up; the scoring
      counts below assume that. Check on a set-up field.
- [ ] How long does a real toggle flip take (run an auton's start and time it)?
      Paste into `FLIP_MS` in `src/sub/toggle.cpp` (500, worked out from the
      motor's speed; the simulator uses it).

## 6. Run the autons, slowest and simplest first

For each: run it 3-5 times, mark where the robot stops with tape, and read the
terminal (it prints each step's time and what the claw sensor saw).

- [ ] **Red Right 2** (2 pieces, sim 8.4 s) and **Red Left 3** (3 pieces, sim
      12.4 s). Straight moves with turns: the easiest check that calibration is
      good. Does the claw land on the goal (`CLAW_REACH`, 6.25)? Does the piece drop
      and the robot clear the goal backing off (`BACK_OFF`)?
- [ ] **Red Left 4** (4 pieces, sim: ends 12.35 s). Straight legs with stops,
      and two wall stacks: it has time to spare and spends it on accuracy.
      Its weak spot is the second wall stack, 46 in from the last goal the
      robot sat on: each degree the robot is placed off at the start moves it
      0.8 in there (in the simulator 1 degree still scores all 4 and passes
      the black goal 0.2 in clear; 2 degrees touches that goal). Place it
      square. First with `TOP_SPEED` lowered from 57 to about 25 in
      `src/auton/auton.hpp`. Then raise it in steps until grabs stop landing every
      time, and back off one step.
      - Loose piece missed the same way every run: move that grab's aim point
        in `routes.cpp` (the comment beside it says where the piece really stands).
      - Scattered: that path is too fast; lower the speed number on its points.
      - Wall stack off-centre the same way every run: the line-up point before
        it in `routes.cpp`, or the angle the robot turns to there (210 or 330).
      - The swing ends too near or too far from the stack: `WALL_SWING_RADIUS`.
      - Tight when it turns after backing out from a wall stack: `BACK_OUT_TO_TURN`.
- [ ] **Red Left 5** (5 pieces, sim: ends 14.0 s). Same tuning as
      Red Left 4. Both its wall stacks come straight after a goal, so a robot
      placed 2 degrees off at the start still scores all 5 in the simulator.
      After the corner Cup+Pin it backs only 8 in off the red
      goal, turns sharply and drives straight at the Midfield Cup+Pin, so it
      stays out of the bottom quadrant, where the partner works: the frame
      goes at most 5.8 in over the line before the pickup and 7.6 in in the
      turn after it (the older loop went 30.5 in over). Watch at the field:
      - the stop after the pickup, from about 40 in/s with a piece in the claw.
- [ ] **Red Solo AWP** (5 pieces and both toggles, sim: ends 14.7 to 14.8 s).
      Red Left 4's first three deliveries, then the bottom black goal and the
      bottom toggle. Run it once Red Left 4 works. See "Solo AWP" below.
- [ ] Blue versions: the same routes turned 180 degrees. Check one.
- [ ] Right versions (Red Right 4, Red Right 5, Red Right AWP): the same routes
      mirrored, from the bottom wall's toggle. Sim: the same as the Left ones.
      Check one once its Left twin works.

## 7. Bring back

- [ ] Every number you pasted (or just commit the files).
- [ ] `rw_drive_log.csv`.
- [ ] Every `run_NNN.csv` from the SD card, with a note of which run was which
      (the first line of each file names the auton) and where each run ended
      versus where it should have. These replace copying the terminal output.
- [ ] A video of one wall-stack grab from above, if you can.

## Autons in the code (simulator numbers)

| Auton | Pieces placed | Sim result |
|---|---|---|
| Red/Blue Left 3 | preload, corner Cup+Pin → red goal; Midfield Cup+Pin → black goal | 3 placed, ends 12.4 s |
| Red/Blue Left 4, Right 4 | preload, wall stack → red goal; other wall stack → black goal; Midfield Cup+Pin → red goal | 4 placed, ends 12.35 s (20 of 20 runs, red and blue) |
| Red/Blue Left 5, Right 5 | preload, wall stack, corner Cup+Pin → red goal; Midfield Cup+Pin, other wall stack → black goal | 5 placed, ends 14.0 s (20 of 20 runs, red and blue) |
| Red/Blue Right 2 | bottom toggle, preload, corner Cup+Pin → bottom red goal | 2 placed, ends 8.4 s |
| Skills | Red Left 3, then the bottom toggle | 16.7 s of 60; the rest isn't planned |
| Red/Blue Solo AWP, Right AWP | preload, wall stack → red goal; other wall stack → left black goal; Midfield yellow Cup+Pin, bottom wall stack → bottom black goal; bottom toggle | 5 placed and both toggles, ends 14.7 to 14.8 s (20 of 20 runs, red and blue) |
| `Cal: feedforward`, `Cal: drive log` | set-up runs, not match autons | |

### What the pieces are worth (game manual v2.2, read 2026-12-17)

A pin half counts when it can be seen: not down inside a goal, and not inside
the gray half of a cup (<SC3>). So a goal shows one half for every pin on it.
A red half is ours anywhere. A yellow half is ours only where that quadrant's
toggle is red. A blue half scores for blue, whoever put it there. Each black
goal starts with a yellow pin on it.

The win point (<SC8>): 6 halves and 2 goals with 2 or more at an ordinary
event; 7 halves and 3 goals with 2 or more at an event that qualifies for
Worlds (Signature events, region championships). Neither robot may end
touching the wall, and a toggle a robot is touching doesn't count.

| Auton on its own | Halves for us | Goals with 2+ | Win point |
|---|---|---|---|
| Left 4 | 5 | 2 | no |
| Left 5 | 6 | 2 | ordinary events (partner only has to leave the wall) |
| Solo AWP, partner only stays off the wall | 7 | 3 | Signature events |

Solo AWP's 7: red goal 2 (preload, wall stack), left black goal 2 (its
starting pin, wall stack), bottom black goal 3 (its starting pin, Cup+Pin,
wall stack). It flips both toggles itself. 11111Y's robot was given the win
point for the same pieces in the same order (their match of 2026-12-08).

The Cup+Pins on the Midfield's edges have red and blue pins. On a goal the
blue half shows through the cup's clear half and scores 5 for blue, so no
route takes them. The Solo AWP route before 2026-12-17 took two of them: it
came to 5 halves on 2 goals (no win point) and gave blue 10 points.

The older manual (v2.0) did not say a half inside a goal is hidden; v2.2 does.
Check the sentence in <SC3> on the live manual before a Signature event.

## Not done yet

- [ ] **Solo AWP** (ends 14.7 to 14.8 s in the simulator, 20 of 20 runs on red
      and on blue, at 57 in/s). See "What the routes assume" at the top.
      - **Order**: 11111Y's, piece for piece. One difference: their robot
        places the last wall stack and then backs onto the toggle; ours backs
        onto the toggle with the stack in the claw and places it afterwards,
        so it ends on the goal side and off the wall.
      - **No time to spare**: 0.2 to 0.3 s. It ends backed 2 in off the last
        piece with the claw open.
      - **Partner**: has to end off the wall, and keep out of the right half
        of the bottom quadrant (bottom black goal, its wall stack, the right
        half of the bottom toggle) from about 9 s on. Ask Ken: what happens
        if the partner has already flipped the bottom toggle?
      - **Preload**: either way up counts. Yellow half up is worth 10, red
        half up 5.
- [x] **Red Left 5 under 15 s** in the simulator (ends 14.0 s at 57 in/s,
      stopping to line up before each wall stack; 15.2 s at 45 in/s and
      100 in/s^2, so it needs most of the assumed drive pace).
- [x] **Left 4 and Left 5 clear of the goals** (2026-12-17): the frame passed
      the red goal's base 0.3 in clear at 2.4 s and brushed a goal once in
      each route. Now no pass is closer than 0.8 in (Left 4) or 0.95 in
      (Left 5), measured to the corners of the goal's base, in 20 runs each.
- [x] **Red Left 5 out of the partner's quadrant** (2026-12-17): see section 6.
- [ ] **Goal-seat reset** (new, never run on the robot): every score presses
      lightly onto the goal while the claw opens, then sets the robot's
      position from the goal. At practice: watch that the robot really ends
      pressed onto the goal, and measure how far the goal's centre is ahead of
      the robot's centre when seated (`GOAL_FROM_CENTRE_WHEN_SEATED` in `src/auton/moves.cpp`, 6.0 is
      from the CAD). The terminal prints "Goal seat: ..." each time.
- [ ] **Wall stacks** (roller claw): the swing is cut off 3 degrees before its
      grab heading (`WALL_SWING_STOP_EARLY_DEG`) and coasts the rest, then it
      pushes in for up to `WALL_PUSH_MS` (500). See the roller claw section at
      the top.
- [ ] Toggle / ratchet code is written but has never run on the robot.
- [ ] The `MCL: ...` lines from a few auton runs (section 4).
- [ ] The lift has no slow-down or learned stop at the top any more, and
      coming down at speed it coasts a few degrees past `LIFT_BOTTOM`. Check
      the string doesn't start winding the wrong way at the bottom, and don't
      hold R1 into the top stop.

## Known limits

- **The yellow Cup+Pin by the Midfield stands on the Midfield's corner.**
  Picking it up puts the robot's nose up to 4.7 in inside the Midfield for
  under a second (Left 4, Left 5 and Solo AWP). That is allowed, but <SG8>
  gives no protection there if an opponent is doing the same.
- **The solo AWP has no spare piece and 0.2 to 0.3 s of spare time** in the
  simulator, at speeds this robot has not been shown to reach. One missed
  piece, or a toggle that doesn't flip, and it is not the win point.
- **A goal's base reaches 3.22 in from its centre on the diagonals**, 2.81 to
  its flats. The wall-stack numbers for the 4, 5 and Solo AWP routes are
  worked out with 3.22; the older routes' moves use 2.81.
- **The robot can't turn on the spot between a wall stack and its goal.** The
  gap is 19.94 in and the robot's front corners sweep a circle 18.50 in across,
  so there is 1.44 in to spare in all. After a grab it backs out round a 5 in
  circle along the wall until it has room, then turns (see "Backing out from a
  wall stack" above). In the simulator the robot's outline stays 1.1 in or more
  from the goal from the grab until it faces the goal, and 0.6 in or more on
  the way in. Those are measured against a circle through the goal's corners,
  with the robot's real outline from the CAD.
- **The wall-stack grab is by position alone.** Nothing feels the wall or the
  stack, the robot is more than 12 degrees off square there so the distance
  sensors can't fix its position, and the room at the stack is 0.2 to 1.5 in
  (goal behind, wall ahead, a cup either side). A missed wall stack costs the
  rest of that route. A sensor in the claw could end the push instead.
- **The claw's U-opening has 0.19 in to spare each side of a goal.** A score
  that arrives off line puts an arm on the goal.
- **No tracking wheels.** The robot can't see itself slide sideways in fast
  bends. That error builds through each curve and is only corrected when it
  seats on a goal or backs onto a wall.
- **RW's curve follower is new** and, by RW's own notes, not tried on many
  robots.
