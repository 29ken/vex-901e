# 901E practice plan (V4 robot)

Branch `main` on GitHub (`v4-ken` is merged into it). Work down the page in order:
each step needs the ones before it. "Paste into" says which line of code a measured
number replaces. Re-upload after each block of pasted numbers.

Everything below was only ever run in the simulator. Expect the first real
runs to be off, and tune from there.

## Roller claw: do these first (added 2026-12-17)

Red Left 4, Red Left 5 and Red Solo AWP were re-done for the roller claw from
the CAD ("V4 Roller Claw (draft from photos)") and the official field CAD. The
other routes and everything below this section still describe the old clamping
claw.

- [ ] **The claw's code is still the old piston's.** `src/sub/claw.cpp` has to
      drive the roller motor before any of this runs on the robot: tell Claude
      the motor's port, which way pulls in, and whether the claw still has its
      distance sensor. The routes call `clawGrab()` for "rollers pulling in /
      holding" and `clawRelease()` for "let go".
- [ ] **Where a held piece sits** ahead of the robot's centre (`CLAW_REACH` in
      `auton.hpp`, 6.25). Worked out from the wheels (roller axes at 7.42,
      piece pulled through to rest behind them), not measured. If the piece
      stays pinched between the wheels instead it is about 7.3: every score
      would then land an inch long. Hold a Cup+Pin in the claw over a goal
      and measure.
- [ ] **How far off centre the rollers still take a piece.** The routes assume
      a sure catch within 1.2 in either side and likely to 2.0.
- [ ] **How fast it can drive through a loose piece** (`GRAB_SPEED`, 18 in/s) and
      how long the rollers need to pull a wall stack in (`CLAW_PULL_IN_MS`).
- [ ] **Wall stacks.** The robot can't square up to the wall any more: the
      wheels stick out 1.28 in past the frame, and the cups either side of the
      stack are in the way of the frame. It runs in at 60 degrees off square,
      swings to 22, and pushes straight in until the brace nearest the wall is
      about to touch (`grabWallStack` in `moves.cpp`). By hand first: put the
      robot 22 degrees off square with that brace's tip on the wall and the
      stack between the rollers. Do the rollers take it? What happens to the
      cup beside it (the brace ends 0.3 in into where it stands)?
      - Stack off-centre the same way every run: `WALL_AIM_TOWARD_ROBOT_SIDE`
        (1.2, tuned to the simulator).
      - Stops short of the stack, or presses on the wall and slides: `WALL_PUSH_STOP_SHORT`.
- [ ] **Backing out from a wall stack.** The robot can't turn on the spot
      between the wall and the goal: the gap is 19.94 in and the robot sweeps
      18.50 in (front corners 9.25 in from the turning centre), 1.44 in to
      spare in all. So it reverses round the circle it swung in on, tail first
      along the wall, until it is 100 degrees off square (`WALL_BACK_OUT_DEG`):
      6.8 in of travel, ending about 12.2 in from the wall and 8.5 in along it
      from the stack, where a turn clears the goal by 1.4 in and the wall by
      2.9 on paper (1.0 to 1.6 and 2.8 to 3.2 in the simulator). On the way
      round the nose's far corner passes the goal about 1.3 in clear (1.1 in
      the simulator). Watch the first runs from above.
      - Touches the goal as it turns: raise `WALL_BACK_OUT_DEG` (105 gives 1.7 in).
      - The brace nearest the wall pushes the cup beside the stack about 1.5 in
        along the wall on the way out. Does the cup get in the way?
      - The tightest part is the way in: the tail passes the goal 0.6 to 1.7 in
        clear in the simulator.
- [ ] **Does the claw open wide with the lift down?** In the CAD the lowest
      wheels would touch the front braces.

## 0. Before you leave for practice

- [ ] Bring: this Mac with the branch, a tape measure, an SD card in the brain,
      masking tape for marking where the robot stops.
- [ ] Decide how the code gets onto the robot (this Mac, or push the branch).
- [ ] **SD card**: a microSD card formatted FAT32 (16 or 32 GB cards come that
      way), in the brain before it is switched on. Every auton run then saves
      itself to `run_NNN.csv` on the card: where the robot thought it was 20
      times a second, the lift, the claw, the four distance sensors, and every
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
      - `src/rw-config.cpp`: drive motors, IMU (14), the four
        distance sensors.
      - `include/config.hpp`: lift motors, `CLAW_PORT`, `AUTOGRAB_SENSOR`.
        The lift's height comes from its motors' encoders (no lift sensor), so
        start the program with the lift down.
      - `include/config.hpp`: `RATCHET_MOTOR` and the ratchet motor's
        cartridge in `RATCHET_MOTOR_RPM`. The lift motors are 200 rpm (green);
        if that changes, change the gearset in `src/sub/lift.cpp`.
- [ ] **First motor test at low power:** `TEST_VOLTAGE_MV` in
      `include/config.hpp` caps every motor (3000 = 3 V of 12). Sticks drive,
      R1/R2 lift (the ratchet motor helps on the way up), Down arrow lift to 0,
      L1 claw, L2 (held) spins the flaps. The brain screen
      shows "TEST" while it is on. **Set it back to 0 afterwards.**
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
  limits. Every auton uses 45 in/s and 100 in/s^2.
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
      (`CLAW_PULL_IN_MS`, `CLAW_LET_GO_MS` in `auton.hpp`, both 150), and the
      distance at which the sensor sees a piece (`AUTOGRAB_MM` in `config.hpp`).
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
- [ ] **When the sensors are used**: all through every auton, by our own MCL
      (`include/mcl.hpp`, never run on the robot). It reads the right, back
      and left sensors, and the claw's sensor as the front one (claw open
      only), while the robot drives and eases x and y toward what
      they say, a fraction of an inch at a time. It knows the walls and goals
      (to measure from) and the loaders, wall stacks, loose Cup+Pins and
      toggles (in the way until taken). The goal seat, wall contact and
      back-on-the-wall resets still set the position outright.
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
- [ ] **Start position**: back of the robot on the wall at the toggle. The
      flapper must not touch the toggle at the start (<SG1>).
- [ ] Which way up are the cups? Game manual v2.2 has the wall stacks' cups
      gray half up and the loose Cup+Pins' cups clear half up; the scoring
      counts below assume that. Check on a set-up field.
- [ ] How long does a real toggle flip take (run an auton's start and time it)?
      Paste into `FLIP_MS` in `src/sub/toggle.cpp` (600 is a guess; the
      simulator uses it).

## 6. Run the autons, slowest and simplest first

For each: run it 3-5 times, mark where the robot stops with tape, and read the
terminal (it prints each step's time and what the claw sensor saw).

- [ ] **Red Right 2** (2 pieces, sim 8.4 s) and **Red Left 3** (3 pieces, sim
      12.4 s). Straight moves with turns: the easiest check that calibration is
      good. Does the claw land on the goal (`CLAW_REACH`, 6.25)? Does the piece drop
      and the robot clear the goal backing off (`BACK_OFF`)?
- [ ] **Red Left 4** (4 pieces, sim: ends 13.65 to 13.7 s). Curved, with two wall
      stacks. First with `TOP_SPEED` lowered from 45 to about 25 in
      `src/auton/moves.cpp`. Then raise it in steps until grabs stop landing every
      time, and back off one step.
      - Loose piece missed the same way every run: move that grab's aim point
        in `routes.cpp` (the comment beside it says where the piece really stands).
      - Scattered: that path is too fast; lower the speed number on its points.
      - Wall stack off-centre the same way every run: `WALL_AIM_TOWARD_ROBOT_SIDE`.
      - The swing ends too near or too far from the stack: `WALL_SWING_RADIUS`.
      - Tight when it turns after backing out from a wall stack: `WALL_BACK_OUT_DEG`.
- [ ] **Red Left 5** (5 pieces, sim: ends 14.7 to 14.75 s, so 0.25 s to
      spare). Same tuning as Red Left 4.
- [ ] **Red Solo AWP** (sim: ends 13.8 s): Red Left 4's first three
      deliveries, then one more leg. Run it once Red Left 4 works. See "Solo
      AWP" below.
- [ ] Blue versions: the same routes turned 180 degrees. Check one.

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
| Red/Blue Left 4 | preload, wall stack → red goal; other wall stack → black goal; Midfield Cup+Pin → red goal | 4 placed, ends 13.65 to 13.7 s (roller claw; 20 of 20 runs) |
| Red/Blue Left 5 | preload, wall stack, corner Cup+Pin → red goal; Midfield Cup+Pin, other wall stack → black goal | 5 placed, ends 14.7 to 14.75 s (roller claw; 20 of 20 runs) |
| Red/Blue Right 2 | bottom toggle, preload, corner Cup+Pin → bottom red goal | 2 placed, ends 8.4 s |
| Skills | Red Left 3, then the bottom toggle | 16.7 s of 60; the rest isn't planned |
| Red/Blue Solo AWP | preload, wall stack → red goal; other wall stack → left black goal; Midfield yellow Cup+Pin → bottom black goal | 4 placed, ends 13.8 s (roller claw; 20 of 20 runs) |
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
| Solo AWP, partner does nothing | 4 | 2 | no |
| Solo AWP, partner flips the bottom toggle | 6 | 3 | ordinary events |
| Solo AWP, partner flips the bottom toggle and puts its preload on the bottom red goal | 7 | 3 | Signature events |

The Cup+Pins on the Midfield's edges have red and blue pins. On a goal the
blue half shows through the cup's clear half and scores 5 for blue, so no
route takes them. The Solo AWP route before 2026-12-17 took two of them: it
came to 5 halves on 2 goals (no win point) and gave blue 10 points.

The older manual (v2.0) did not say a half inside a goal is hidden; v2.2 does.
Check the sentence in <SC3> on the live manual before a Signature event.

## Not done yet

- [ ] **Solo AWP** (ends 13.8 s in the simulator, 20 of 20 runs, at the
      usual 45 in/s).
      - **Partner**: it has to flip the bottom toggle to our colour, put its
        preload on the bottom red goal, and end off the wall and off the
        toggle. With only the toggle it is 6 halves: the ordinary win point.
        It must keep away from the bottom black goal: this robot arrives
        there from the north-west at about 13 s.
      - **No spare**: 7 halves is exactly what a Signature event asks for. A
        fifth yellow piece does not fit in 15 s (tried at 55 in/s: the fourth
        lands at 12.75 s and a wall stack takes 3 s).
      - **The last leg is 100 in with no position fix.** In the simulator the
        robot reaches the bottom black goal believing it is about 2 in
        further on than it is, starts letting go 1.3 to 2.4 in early, and the
        press onto the goal carries the piece in. On the field, watch whether
        the piece lands; if it drops short, tell Claude.
      - **The Midfield pickup's aim** is 1.6 in to the piece's left, tuned in
        the simulator. Find it again on the field.
      - **Preload**: either way up counts. Yellow half up is worth 10, red
        half up 5.
- [x] **Red Left 5 under 15 s** in the simulator (ends 14.7 to 14.75 s). The
      margin is 0.25 s and depends on the real lift, claw and toggle times.
- [ ] **Goal-seat reset** (new, never run on the robot): every score presses
      lightly onto the goal while the claw opens, then sets the robot's
      position from the goal. At practice: watch that the robot really ends
      pressed onto the goal, and measure how far the goal's centre is ahead of
      the robot's centre when seated (`GOAL_FROM_CENTRE_WHEN_SEATED` in `src/auton/moves.cpp`, 6.0 is
      from the CAD). The terminal prints "Goal seat: ..." each time.
- [ ] **Wall stacks** (roller claw): the swing is cut off 3 degrees before its
      grab heading (`WALL_SWING_CLOSE_ENOUGH_DEG`) and coasts the rest, then it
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
- **The solo AWP depends on the partner.** This robot's four pieces come to 6
  halves; the seventh is the partner's preload, and two of this robot's six
  only count if the partner has flipped the bottom toggle.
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
