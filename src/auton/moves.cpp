// How the robot does each kind of move: the building blocks the routes (routes.cpp) are made of.
// The robot's and field's numbers are in auton.hpp.
#include "auton.hpp"

namespace auton {

// ============================================================================
// Red or blue, small helpers, step timing
// ============================================================================

// ---- Red or blue ------------------------------------------------------------
bool blue = false;  // the blue autons set this and run the red route

Pt at(Pt p) { return blue ? Pt{-p.x, -p.y} : p; }
double turned(double heading) { return blue ? std::fmod(heading + 180, 360) : heading; }

// Safety time limits. Moves end when they arrive; these only stop a stuck one.
int msFor(double inches) { return static_cast<int>(600 + 30 * inches); }

static double distanceTo(Pt fieldPoint) { return std::hypot(fieldPoint.x - x_pos, fieldPoint.y - y_pos); }
// The compass bearing from the robot to a field point.
static double bearingTo(Pt fieldPoint) { return std::atan2(fieldPoint.x - x_pos, fieldPoint.y - y_pos) * 180 / M_PI; }
// How far apart two compass headings are, 0 to 180 degrees.
static double degreesApart(double a, double b) { return std::fabs(std::remainder(a - b, 360.0)); }

// Where the robot centre stops so the claw is on `target` (field coordinates),
// coming at it from where the robot is now, `extra` inches further back.
static Pt clawStop(Pt target, double extra) {
    double d = std::max(distanceTo(target), 0.01);
    double ux = (target.x - x_pos) / d, uy = (target.y - y_pos) / d;
    return {target.x - ux * (REACH + extra), target.y - uy * (REACH + extra)};
}

// Prints how long each step took, to the PROS terminal (and the simulator's).
static std::uint32_t stepStart = 0;
void step(const char* what) {
    std::uint32_t now = pros::millis();
    say("  %5.2f s  +%4u ms  %s\n", now / 1000.0, now - stepStart, what);
    stepStart = now;
}

void aimAt(Pt fieldPoint) { turnToPoint(fieldPoint.x, fieldPoint.y, 1, 800); }

void driveToField(Pt p, double volts) {
    moveToPoint(p.x, p.y, 1, msFor(distanceTo(p)), true, volts);
}

// One flip of a toggle: spins the flaps on to their next rest angle. The rest
// angles are every FLAP_SPACING from where the flaps were when the program
// started (parked clear of everything), so a flip always ends parked again.
// The back flapper has a flap on each end of its arm, so half a turn brings
// the next flap round. TODO: practice. Does half a turn flip a toggle? The side
// flaps are single, so a side-on flip may need a full turn.
constexpr double FLAP_SPACING = 180;
constexpr double FLAP_PARK_TOLERANCE = 15;  // starting within this of a rest angle counts as parked
constexpr double FLAP_STOP_EARLY = 8;       // cuts the power this far before the rest angle; the flaps coast the rest
constexpr int FLIP_TIMEOUT_MS = 2000;       // gives up: jammed, or the motor's encoder isn't counting
constexpr int FLIP_MS = 600;                // a flip in the simulator, and with no encoder. TODO: time a real flip
void flipToggle() {
#ifdef RW_SIM_PROS
    pros::delay(FLIP_MS);  // the simulator has no flaps
#else
    double start = flapAngle();
    spinFlaps(127);
    if (!std::isfinite(start)) {
        pros::delay(FLIP_MS);  // the encoder can't be read: by time
    } else {
        double past = std::fmod(start, FLAP_SPACING);
        if (past < 0) past += FLAP_SPACING;
        double turn = FLAP_SPACING - past;  // to the next rest angle...
        if (turn < FLAP_SPACING - FLAP_PARK_TOLERANCE) turn += FLAP_SPACING;  // ...or the one after, if it wasn't parked
        // Capped for testing (TEST_VOLTAGE_MV), the flaps turn slower: allow for it.
        std::uint32_t timeout = static_cast<std::uint32_t>(FLIP_TIMEOUT_MS * (TEST_VOLTAGE_MV ? 12000.0 / TEST_VOLTAGE_MV : 1.0));
        std::uint32_t began = pros::millis();
        while (flapAngle() - start < turn - FLAP_STOP_EARLY) {
            if (pros::millis() - began > timeout) {
                say("Toggle: the flaps didn't get round in %u ms\n", static_cast<unsigned>(timeout));
                break;
            }
            pros::delay(5);
        }
    }
    spinFlaps(0);
#endif
}

// ============================================================================
// Stop-and-turn moves (Red Left 3, Red Right 2 and Skills use them)
// ============================================================================

// ---- How the robot moves ------------------------------------------------------
// Moves are chained where it's safe: RW's exit=false ends a move without
// stopping, so the next one keeps the speed and the path curves from one into
// the next. A chained move leaves the motors running, so the next thing after
// one must always be another move, never a wait or a sensor reset; every helper
// below keeps to that, and every route ends with a stop (runAuton()).
// Every number here is a starting guess until practice.
// With the robot's back against the wall at a toggle and holding the preload:
// sets the pose (red coordinates), grips the preload, flips the toggle, starts
// the lift up for the first goal, and rolls off the wall into the next move
// (the toggle only counts once no robot touches it). rollOff false: the next
// move is a curve that leaves the wall by itself.
void startAtToggle(Pt centre, double heading, double firstLift, bool rollOff) {
    Pt f = at(centre);
    setPose(f.x, f.y, turned(heading));
    mclEnable(true);  // the distance sensors keep x and y right from here on (mcl.hpp)
    stepStart = pros::millis();
    clawGrab();  // the preload goes in the open claw before the match
    flipToggle();
    step("toggle");
    liftTo(firstLift);  // not during the flip: the ratchet motor drives both the winch and the flapper
    if (!rollOff) return;
    driveTo(OFF_WALL, msFor(OFF_WALL), false);
    step("off the wall");
}

// Turns on the spot only when `t` is more than maxOff degrees off the nose.
// moveToPoint steers on the way, but backs up while facing more than 90 away,
// and stops steering for its last 8 in.
// Set after backing off between a goal and a wall: there a forward curve
// drives a corner into the goal (0.56 in in the simulator), so the next move
// turns on the spot first, however small the turn.
static bool turnOnSpotNext = false;

static void aimIfNeeded(Pt t, double maxOff) {
    if (turnOnSpotNext) {
        maxOff = std::min(maxOff, 3.0);
        turnOnSpotNext = false;
    }
    if (degreesApart(bearingTo(t), getInertialHeading()) > maxOff) aimAt(t);
}

// If the straight line from the robot to `to` (field coordinates) passes too
// close to anything in KEEPOUTS, gives a point beside it to drive through first.
// A point to pass beside something is only good if the robot can turn there:
// its corners reach 9.8 in, so 10.3 in from the walls, and clear of everything else.
static bool roomToTurn(Pt p, const Keepout* besides) {
    if (WALL - std::fabs(p.x) < 10.3 || WALL - std::fabs(p.y) < 10.3) return false;
    for (const Keepout& k : KEEPOUTS) {
        double size = k.clear - HALF_WIDTH - 1.5;  // the thing's own radius
        if (&k != besides && std::hypot(p.x - k.c.x, p.y - k.c.y) < 9.8 + size + 0.5) return false;
    }
    return true;
}

static bool detour(Pt to, Pt& via) {
    double dx = to.x - x_pos, dy = to.y - y_pos, len2 = dx * dx + dy * dy;
    if (len2 < 1) return false;
    double worst = 0;
    for (const Keepout& k : KEEPOUTS) {
        double along = ((k.c.x - x_pos) * dx + (k.c.y - y_pos) * dy) / len2;
        if (along <= 0.05 || along >= 0.95) continue;  // not beside this stretch
        Pt p{x_pos + along * dx, y_pos + along * dy};
        double d = std::hypot(p.x - k.c.x, p.y - k.c.y);
        if (d >= k.clear || k.clear - d <= worst) continue;
        double ux = d > 0.01 ? (p.x - k.c.x) / d : -dy / std::sqrt(len2);
        double uy = d > 0.01 ? (p.y - k.c.y) / d : dx / std::sqrt(len2);
        via = {k.c.x + ux * (k.clear + 1), k.c.y + uy * (k.clear + 1)};
        Pt other{k.c.x - ux * (k.clear + 1), k.c.y - uy * (k.clear + 1)};
        if (!roomToTurn(via, &k) && roomToTurn(other, &k)) via = other;  // e.g. not between a goal and the wall
        worst = k.clear - d;
    }
    return worst > 0;
}

// Rolls through the points beside anything in the way of `to` (chained).
static void aroundObstacles(Pt to) {
    Pt via;
    for (int i = 0; i < 3 && detour(to, via); i++) {
        Pt first;
        if (detour(via, first)) via = first;  // a point on the far side: the way there goes around too
        aimIfNeeded(via, TURN_FIRST);
        moveToPoint(via.x, via.y, 1, msFor(distanceTo(via)), false);
        step("around a goal");
    }
}

// How far the lift still has to go to be within `near` of `target` (0 if its encoders can't be read).
static double liftLeft(double target, double near) {
    double at = liftPosition();
    if (!std::isfinite(at)) return 0;
    return std::max(0.0, std::fabs(target - at) - near);
}

// Waits until the lift is within `near` of `target`, or timeout_ms.
static void waitLiftNear(double target, double near, int timeout_ms) {
    std::uint32_t start = pros::millis();
    while (liftLeft(target, near) > 0 && pros::millis() - start < static_cast<std::uint32_t>(timeout_ms)) {
        pros::delay(10);
    }
}

// Drives so the claw ends on `t` (field coordinates): around anything in the
// way, then at full speed to FINAL_RUN short and on into the last stretch
// without stopping, when the lift will be at `liftTarget` by then. If it won't,
// it stops there instead, waits for the lift and goes on.
static void clawTo(Pt t, bool armAutograb, double liftTarget, double liftNear) {
    aroundObstacles(clawStop(t, FINAL_RUN));
    aimIfNeeded(t, TURN_FIRST);
    double d = distanceTo(t) - REACH - FINAL_RUN;
    // The piece only meets the goal 1.5 in into the last stretch (piece and goal radii).
    bool flowing = liftLeft(liftTarget, liftNear) / LIFT_DPS <= (std::max(d, 0.0) + 1.5) / DRIVE_IPS;
    if (d > 2) {
        Pt lineup = clawStop(t, FINAL_RUN);
        moveToPoint(lineup.x, lineup.y, 1, msFor(d), !flowing);
        step(flowing ? "drive" : "drive, then wait for the lift");
    }
    if (!flowing) {
        waitLiftNear(liftTarget, liftNear, 1500);
        step("lift");
        aimIfNeeded(t, 3);
    }
    if (armAutograb) autograbArm(true);  // closes as soon as the sensor sees it
    // The last stretch goes straight (moveToPoint stops steering 8 in out), so
    // face the target first: coming out of a chained move the robot can be
    // 15-20 degrees off, which put pieces 2.7-3.5 in beside the claw.
    aimIfNeeded(t, FINAL_AIM_DEG);
    Pt stop = clawStop(t, -EARLY_EXIT);
    moveToPoint(stop.x, stop.y, 1, msFor(FINAL_RUN + 2), true, FINAL_VOLTS);
    step("in");
}

// Picks up a free-standing Cup+Pin (red coordinates) and starts the lift up
// to `nextLift`, the height of the goal it goes to next.
void grab(Pt piece, const char* name, double nextLift) {
    clawRelease();
    liftTo(LIFT_GRAB);
    clawTo(at(piece), true, LIFT_GRAB, LIFT_NEAR_GRAB);  // the lift has to be down before the claw gets there
    bool seen = autograbWait(80);
    clawGrab();  // close anyway: a cup's clear half can hide it from the sensor
    pros::delay(CLAW_CLOSE_MS);
    liftTo(nextLift);  // rises on the way to the goal
    say("Grab %s: %s\n", name, seen ? "sensor saw it" : "closed without the sensor seeing it");
}

// Stops dead and holds for a moment. Every RW move starts by letting the
// motors coast, so a robot still rolling from a slow back-out kept going about
// 1 in into the next turn, enough to clip the goal beside a wall stack.
void settle() {
    driveChassis(0, 0);
    stopChassis(pros::MotorBrake::hold);
    pros::delay(SETTLE_MS);
}

// Puts what the claw holds on a goal (red coordinates), then backs off (to a
// stop) and lowers the lift.
// Backs straight away from the goal it just scored on (field coordinates) to
// where it can turn: front corners clear of that goal, back corners clear of
// the walls. In the open that's BACK_OFF. Between a goal and the wall there is
// only ~1 in to spare in all (at 7 V it went 0.9 in too far and its corner hit
// the wall on the next turn), so there it goes to the middle, slowly, and settles.
static void backOffToTurn(Pt goal) {
    double h = getInertialHeading() * M_PI / 180;
    Pt away{-std::sin(h), -std::cos(h)};
    auto room = [&](double b) {
        Pt p{x_pos + away.x * b, y_pos + away.y * b};
        double fromGoal = std::hypot(p.x - goal.x, p.y - goal.y) - FRONT_CORNER - GOAL_RADIUS;
        double fromWall = std::min(WALL - std::fabs(p.x), WALL - std::fabs(p.y)) - BACK_CORNER;
        return std::min(fromGoal, fromWall);
    };
    double best = BACK_OFF, most = -1e9;
    for (double b = 4; b <= 10.001; b += 0.05) {
        if (room(b) > most) { most = room(b); best = b; }
    }
    if (most >= 1.5) {  // open field: the usual back-off is enough
        driveTo(-BACK_OFF, msFor(BACK_OFF), true, BACK_OFF_VOLTS);
        return;
    }
    driveTo(-best, msFor(best) + 300, true, GAP_VOLTS);
    settle();
    turnOnSpotNext = true;
    say("Back off %.2f in: %.2f in to spare when it turns\n", best, most);
}

void score(Pt goal, double liftHeight, const char* name) {
    liftTo(liftHeight);  // usually already on its way up
    clawTo(at(goal), false, liftHeight, LIFT_NEAR_SCORE);
    clawRelease();
    pros::delay(CLAW_OPEN_MS);
    backOffToTurn(at(goal));
    liftTo(LIFT_GRAB);
    step("release + back off");
    say("Scored on %s\n", name);
}

// ============================================================================
// Taking a Cup+Pin stack off a wall
// ============================================================================

// Takes a Cup+Pin stack against a wall (red coordinates) with the roller claw.
// The claw's flex wheels lead the frame by 1.28 in, so the front can no longer
// go flat on the wall the way the piston claw's routine did, and it doesn't
// have to: the wheels only need to meet the stack, and they pull it in.
// What the wall leaves room for (V4 CAD and the official field CAD):
//  - A bare cup stands either side of every wall stack, touching it (3.16 in
//    centre to centre), so the three are 9.5 in wide and the claw opening
//    between the front braces is 6.74. The frame has to stay out of that row.
//  - The goal is 21.54 in behind the stack and the robot is 16.06 in long
//    with the wheels, so it can't come in square: its tail would be on the goal.
// So:
//  1. It drives in at WALL_RUN_DEG off square from the side `fromSide` (+1 or
//     -1 along the wall), which takes its tail past the goal.
//  2. It swings toward the wall on a tight curve (WALL_SWING_RADIUS, the
//     centre on the wall side) to WALL_GRAB_DEG off square, facing the stack
//     from WALL_PUSH further back than where it will have it. Swinging the
//     wheels right onto the stack would bring it in sideways, onto a wheel's flank.
//  3. It pushes straight in, gently, to where the front brace's tip on the
//     come-from side would just touch the wall (less WALL_SHORT). At
//     WALL_GRAB_DEG the stack is then wallGrabAhead() in front of the robot's
//     centre: 7.72 in at 22 degrees, 0.3 in ahead of the roller axes, in the
//     wheels' grip, and they pull it out of the row to the claw point. The
//     wheels reach the stack from 8.85 in, so it may stop up to an inch
//     short; if it runs long the brace's tip meets the wall, gently. It must
//     not press there: on omni wheels a corner pressed on a wall at an angle
//     slides along it.
//  4. It backs out to GAP_TURN from the wall, where it can spin to the goal.
// It's a squeeze, on paper: the tail passes the goal 1.5 in clear, and the
// brace nearest the wall ends 0.3 in into where the flanking cup on that side
// stands (it nudges it). More square takes room from the goal (0.15 in a
// degree), and under 17 degrees the wheels would reach the wall before the
// brace; past 27 degrees the brace reaches the wall before the wheels reach
// the stack. The spin afterwards sweeps a front corner through where that cup
// stands and pushes it along the wall. The cups are bare and light, but see
// at practice what both do.
// Nothing here feels the wall or the stack, so it's only as good as the
// robot's own idea of where it is: an inch.
// faceWall: the heading that faces the wall (270 left wall, 180 bottom wall).
constexpr double STACK_FROM_WALL = 1.62;    // a stack's centre from the wall's face (official field CAD: 68.63 from the middle)
constexpr double WALL_RUN_DEG = 60;         // the run-in's angle off square
constexpr double WALL_GRAB_DEG = 22;        // off square at the stack
constexpr double BRACE_TIP = 5.77;          // a front brace's tip from the centre line (CAD): what touches the wall
constexpr double WALL_PUSH = 1.5;           // the swing ends about this far back from where the brace's tip would touch the wall
constexpr double WALL_SHORT = 0;            // the push stops this far before it would (in the simulator it stops 0.3 in short by itself)
constexpr double WALL_PUSH_VOLTS = 6;
constexpr int WALL_PUSH_MS = 500;
constexpr double WALL_SWING_RADIUS = 5;     // the swing's radius, at the robot's centre. TODO: practice
constexpr double WALL_LINEUP = 10;          // how far back along the run-in line it lines up
constexpr double GAP_TURN = 10.5;           // centre from the wall when spinning to leave: the corners 0.9 in from the goal and 1.3 from the wall
constexpr double WALL_PAST = 1;             // aims this far past the swing's start: the path follower stops about 1 in early
// The robot's centre from the wall with a front brace's tip on it, `tilt` radians off square.
static double centreFromWall(double tilt) { return FRONT * std::cos(tilt) + BRACE_TIP * std::sin(tilt); }
// How far ahead of the robot's centre a wall stack is then.
static double wallGrabAhead() {
    double t = WALL_GRAB_DEG * M_PI / 180;
    return (centreFromWall(t) - STACK_FROM_WALL) / std::cos(t);
}
// Moves where the claw ends along the wall: positive is away from the side the
// robot comes from (the code aims at stack - along * shift), and the second wall
// stack gets the same shift mirrored. -0.75 centres the stack between the
// rollers in the simulator (the swing ends that far wide). Set it if a stack
// ends off-centre the same way every time. TODO: practice
constexpr double WALL_AIM_SHIFT = -0.75;
// The next wall stack only: how close to the line-up point the
// robot may start for that point to be left out of the curve.
double wallLineupSkipNext = 0.75;
// The swing stops as soon as the robot is within this many degrees of its
// target heading, instead of settling on it.
constexpr double WALL_SWING_EXIT_DEG = 3;
static double swingAngle = 0, swingRadius = 0;
static void swingMotion() { curveCircle(swingAngle, swingRadius, 700, true, 8); }

// The approach is one curve through `via`, then down the run-in line.
void grabWallStack(Pt stack, double faceWall, int fromSide, const char* name, double nextLift, std::vector<Via> via) {
    double a = faceWall * M_PI / 180;
    Pt toWall{std::sin(a), std::cos(a)};
    Pt along{fromSide * std::cos(a), -fromSide * std::sin(a)};  // toward the side it comes from
    Pt aim{stack.x - along.x * WALL_AIM_SHIFT, stack.y - along.y * WALL_AIM_SHIFT};
    // Where the swing ends: facing the stack, WALL_PUSH short of the wall.
    double endHeading = faceWall - fromSide * WALL_GRAB_DEG, e = endHeading * M_PI / 180;
    double ahead = wallGrabAhead() + WALL_PUSH;
    Pt end{aim.x - std::sin(e) * ahead, aim.y - std::cos(e) * ahead};
    // The swing's centre is WALL_SWING_RADIUS to the robot's wall side, the same point all the way round.
    auto wallSide = [&](double h) { return Pt{fromSide * std::cos(h), -fromSide * std::sin(h)}; };
    Pt centre{end.x + wallSide(e).x * WALL_SWING_RADIUS, end.y + wallSide(e).y * WALL_SWING_RADIUS};
    double runHeading = faceWall - fromSide * WALL_RUN_DEG, c = runHeading * M_PI / 180;
    Pt start{centre.x - wallSide(c).x * WALL_SWING_RADIUS, centre.y - wallSide(c).y * WALL_SWING_RADIUS};
    Pt lineup{start.x - std::sin(c) * WALL_LINEUP, start.y - std::cos(c) * WALL_LINEUP};
    Pt past{start.x + std::sin(c) * WALL_PAST, start.y + std::cos(c) * WALL_PAST};

    liftTo(LIFT_GRAB);
    clawGrab();  // rollers pulling in from here on: the stack only has to meet them
    Pt l = at(lineup);
    // Starting on (or near) the line-up point, the slow-down there is skipped:
    // the robot is already where that point would put it.
    bool viaLineup = distanceTo(l) > wallLineupSkipNext;
    say("Wall stack: %.2f in from the line-up point (%.2f, %.2f)%s\n", distanceTo(l), lineup.x, lineup.y, viaLineup ? ", going through it" : "");
    if (viaLineup) via.push_back({lineup.x, lineup.y, 0.6});
    wallLineupSkipNext = 0.75;
    via.push_back({past.x, past.y, 0.25});
    curve(via, false, true, 45);
    step("to the wall stack");
    swingAngle = turned(endHeading);
    swingRadius = fromSide * WALL_SWING_RADIUS;
    std::uint32_t began = pros::millis();
    runAsync(swingMotion);
    while (pros::millis() - began < 750) {
        double off = degreesApart(getInertialHeading(), swingAngle);
        if (off <= WALL_SWING_EXIT_DEG && pros::millis() - began > 60) break;
        if (!isMotionRunning() && pros::millis() - began > 60) break;
        pros::delay(5);
    }
    cancelMotion();
    driveChassis(0, 0);
    step("swung to face it");
    // From wherever the swing really ended, to the stack wallGrabAhead() + WALL_SHORT ahead.
    double push = std::clamp(distanceTo(at(aim)) - wallGrabAhead() - WALL_SHORT, 0.0, 2 * WALL_PUSH);
    driveTo(push, WALL_PUSH_MS, true, WALL_PUSH_VOLTS);
    driveChassis(0, 0);
    // The rollers pull the stack out of the row and into the claw. The claw's
    // sensor says when it's really there (the simulator's can't see pieces).
    autograbArm(true);
    autograbWait(CLAW_CLOSE_MS);
    bool seen = autograbHow() == 's';  // not clawClosed(): with rollers that only says they're turning
    step("pushed onto the stack");
    // Only if the claw's sensor saw it: a stack left at the wall still blocks the distance sensors.
    if (seen) { Pt gone = at(stack); mclTaken(gone.x, gone.y); }
    liftTo(nextLift);  // rises while it backs out and turns
    // Straight back along its own line to GAP_TURN from the wall.
    Pt here = at({x_pos, y_pos});  // red coordinates
    double fromWall = WALL - (here.x * toWall.x + here.y * toWall.y);
    double tilt = degreesApart(getInertialHeading(), turned(faceWall)) * M_PI / 180;
    double back = (GAP_TURN - fromWall) / std::max(std::cos(tilt), 0.5);
    if (back > 0.2) driveTo(-back, msFor(back) + 300, true, GAP_VOLTS);  // slow: an inch too far and it can't turn
    settle();  // the next move spins here
    step("wall stack");
    say("Grab %s: %s\n", name, seen ? "sensor saw it" : "no sensor reading");
}

// ============================================================================
// Curved moves: take a piece without stopping, score, back away, the goal reset
// ============================================================================

// ---- Curved moves (RW's followPath) ---------------------------------------------
// A leg is one smooth curve through a few points, driven with RW's pure pursuit
// follower: it slows for bends by itself and each point can cap the speed there.
// The robot doesn't stop to pick a piece up: the rollers are already turning,
// the curve slows to GRAB_IPS through the piece, the wheels pull it in, and the
// next curve carries on from that speed. It stops only where it has to: on a
// goal, to let go of the piece, and at a wall stack.
// RW's path follower needs the drive's feedforward measured on the real robot
// (measureDriveFeedforward(), rw-config.cpp) before these speeds mean anything.
double TOP_IPS = 45;       // top path speed, in/s (RW's default for this drive: 80% of free speed)
// Speed through a piece. The wheels meet it 2.6 in before the claw point and
// have to pull it in faster than the robot arrives: their rims run at about
// 40 in/s with no load (200 rpm, 24:12 sprockets, 2 in wheels). TODO: practice
constexpr double GRAB_IPS = 18;
constexpr double GRAB_SLOW = 5.5;    // already at GRAB_IPS this far before the piece is at the claw point: the wheels meet it 2.6 in before
constexpr double GRAB_LEAD = 0.75;   // the lift may start up once the piece is within this of the claw point (by the robot's own position, if the claw's sensor hasn't said so first)
constexpr double GRAB_ON = 1.0;      // keeps rolling this far past the piece's place
constexpr double SCORE_SLOW = 8;     // the last stretch into a goal starts this far out...
constexpr double SCORE_SLOW_SPEED = 0.45;  // ...at this fraction of TOP_IPS
constexpr double SCORE_PAST = 0.5;   // aims this far past the stop: RW's follower stops up to 1 in short
// Drives a smooth curve from where the robot is through `pts`. reverse: driving
// backwards. stop: stops at the last point (otherwise it arrives rolling and the
// next move must be another drive). Returns the curve's length.
double curve(const std::vector<Via>& pts, bool reverse, bool stop, double topIps) {
    std::vector<Waypoint> w;
    w.emplace_back(x_pos, y_pos, 1.0);
    for (const Via& v : pts) {
        Pt f = at({v.x, v.y});
        if (std::hypot(f.x - w.back().x, f.y - w.back().y) < 0.75) continue;  // on top of the last point
        w.emplace_back(f.x, f.y, v.speed);
    }
    if (w.size() < 2) return 0;
    Path path = pathFromPoints(w);
    followPath(path, 1500 + path.length / 15 * 1000, reverse, stop, topIps);
    return path.length;
}

// A top speed for a leg of `length` inches that gets there as the lift gets to
// `liftTarget`: the robot slows down for the lift instead of stopping to wait.
static double topSpeedForLift(double length, double liftTarget, double near) {
    double need = liftLeft(liftTarget, near) / LIFT_DPS;  // seconds the lift still needs
    if (need <= 0.05) return TOP_IPS;
    return std::clamp(1.2 * length / need, 10.0, TOP_IPS);  // a leg averages about 80% of its top speed
}

static double legLength(Pt fromRed, const std::vector<Via>& pts) {
    double total = 0;
    Pt last = fromRed;
    for (const Via& v : pts) {
        total += std::hypot(v.x - last.x, v.y - last.y);
        last = {v.x, v.y};
    }
    return total;
}

// Picks up a free-standing Cup+Pin (red coordinates) without stopping: a curve
// through `via` that runs straight through the piece at GRAB_IPS with the
// rollers pulling in. The piece is met coming from the last `via` point (or
// from the robot, with none). Starts the lift up to `nextLift` once it has it.
// The wheels take a piece whose centre is between the roller axes (1.17 in
// either side of the centre line) for certain, and sweep in one out to about
// 2 in; the piston claw's limit was 1.42 and it had to close at the right moment.
void take(Pt piece, const char* name, double nextLift, std::vector<Via> via) {
    liftTo(LIFT_GRAB);
    clawGrab();  // rollers pulling in all the way there
    Pt here = at({x_pos, y_pos});  // red coordinates
    Pt from = via.empty() ? here : Pt{via.back().x, via.back().y};
    double d = std::max(std::hypot(piece.x - from.x, piece.y - from.y), 0.01);
    Pt u{(piece.x - from.x) / d, (piece.y - from.y) / d};
    double slow = GRAB_IPS / TOP_IPS;
    via.push_back({piece.x - u.x * (REACH + GRAB_SLOW), piece.y - u.y * (REACH + GRAB_SLOW), slow});
    via.push_back({piece.x - u.x * (REACH - GRAB_ON), piece.y - u.y * (REACH - GRAB_ON), slow});
    Pt f = at(piece);
    autograbArmNear(f.x, f.y, REACH + GRAB_LEAD, nextLift);  // the lift starts up as soon as the piece is in
    // The lift has to be down before the claw gets there.
    curve(via, false, false, topSpeedForLift(legLength(here, via), LIFT_GRAB, LIFT_NEAR_GRAB));
    char how = autograbHow();
    double when = how ? autograbWhenMs() / 1000.0 : pros::millis() / 1000.0;
    autograbArm(false);
    mclTaken(f.x, f.y);
    liftTo(nextLift);  // rises on the way to the goal
    step("took it rolling");
    say("Grab %s: %s at %.2f s\n", name, how == 's' ? "sensor saw it" : how == 'o' ? "in by position" : "no trigger before the end of the curve", when);
}

// Seated on a goal, the robot knows where it is: the claw opening's arms sit
// either side of the goal (0.19 in to spare each side) and the goal aligner's
// notch stops against its base, so the goal's centre is GOAL_SEAT ahead of the
// robot's centre, on its centre line. The goal's place on the field is known,
// so that gives x and y (the IMU gives the heading). Skipped if RW thinks the
// claw is further than SEAT_TRUST from the goal: then it probably isn't seated.
// TODO: practice. Check the robot really ends pressed onto the goal, and measure
// GOAL_SEAT (the notch is 3.24 in radius about the claw point and a goal's base
// is 2.81 in across the flats, 3.22 on the diagonals: 5.82 to 6.23 in).
constexpr double GOAL_SEAT = 6.0;
constexpr double SEAT_TRUST = 3.0;
constexpr double SEAT_PUSH_VOLTS = 3;  // the light press onto the goal while the claw opens
// How far RW has the claw point from a goal (red coordinates) right now.
static double clawFromGoal(Pt goalRed) {
    Pt g = at(goalRed);
    double h = getInertialHeading() * M_PI / 180;
    return std::hypot(x_pos + std::sin(h) * REACH - g.x, y_pos + std::cos(h) * REACH - g.y);
}
// `miss`: clawFromGoal() when the robot arrived, before it pressed on the goal
// (the wheels can creep while it presses, which RW counts as driving).
static void seatReset(Pt goalRed, double miss) {
    Pt g = at(goalRed);
    double heading = getInertialHeading(), h = heading * M_PI / 180;
    if (miss > SEAT_TRUST) {
        say("Goal seat: RW had the claw %.1f in from the goal, no reset\n", miss);
        return;
    }
    double nx = g.x - std::sin(h) * GOAL_SEAT, ny = g.y - std::cos(h) * GOAL_SEAT;
    say("Goal seat: (%.2f, %.2f) -> (%.2f, %.2f)\n", x_pos, y_pos, nx, ny);
    setPose(nx, ny, heading);
}

// Puts what the claw holds on a goal (red coordinates): a curve through `via`
// that slows into the goal and stops with the claw over it, then lets go. The
// goal is met coming from the last `via` point (or from the robot, with none).
void scoreOn(Pt goal, double liftHeight, const char* name, std::vector<Via> via) {
    liftTo(liftHeight);  // usually already on its way up
    Pt here = at({x_pos, y_pos});
    Pt from = via.empty() ? here : Pt{via.back().x, via.back().y};
    double d = std::max(std::hypot(goal.x - from.x, goal.y - from.y), 0.01);
    Pt u{(goal.x - from.x) / d, (goal.y - from.y) / d};
    if (d > REACH + SCORE_SLOW + 2) {
        via.push_back({goal.x - u.x * (REACH + SCORE_SLOW), goal.y - u.y * (REACH + SCORE_SLOW), SCORE_SLOW_SPEED});
    }
    via.push_back({goal.x - u.x * (REACH - SCORE_PAST), goal.y - u.y * (REACH - SCORE_PAST), SCORE_SLOW_SPEED});
    curve(via, false, true, topSpeedForLift(legLength(here, via), liftHeight, LIFT_NEAR_SCORE));
    if (liftLeft(liftHeight, LIFT_NEAR_SCORE) > 0) {
        waitLiftNear(liftHeight, LIFT_NEAR_SCORE, 1500);
        step("lift");
    }
    step("in");
    clawRelease();
    // While the claw opens, press lightly onto the goal: the follower can stop
    // up to an inch short, and the seat reset is only right once the aligner
    // is against the goal's base. Costs no time.
    double arrived = clawFromGoal(goal);
    driveChassis(SEAT_PUSH_VOLTS, SEAT_PUSH_VOLTS);
    pros::delay(CLAW_OPEN_MS);
    driveChassis(0, 0);
    seatReset(goal, arrived);
    step("release");
    say("Scored on %s\n", name);
}

// Backs away from the goal it just scored on: `straight` inches straight back
// (the claw's arms are around the goal), then a reverse curve through `then`,
// which swings the nose toward the next piece. The lift comes down once the
// claw is clear of the goal. Ends rolling: the next move must be a drive.
void backAway(double straight, std::vector<Via> then) {
    double h = getInertialHeading() * M_PI / 180;
    // The lift starts down once the open claw is LIFT_CLEAR back from the piece it left.
    double first = std::min(LIFT_CLEAR, straight);
    Pt c = at({x_pos - std::sin(h) * first, y_pos - std::cos(h) * first});
    Pt r = at({x_pos - std::sin(h) * straight, y_pos - std::cos(h) * straight});  // red coordinates
    curve({{c.x, c.y}}, true, false, TOP_IPS);
    liftTo(LIFT_GRAB);
    curve({{r.x, r.y, then.empty() ? 0.3 : 1.0}}, true, false, TOP_IPS);
    if (!then.empty()) {
        then.back().speed = std::min(then.back().speed, 0.3);  // slow at the end: the next drive goes forwards
        curve(then, true, false, TOP_IPS);
    }
    step("back away");
}

// ============================================================================
// Flipping a second toggle: backing onto it
// ============================================================================

// Flips a second toggle (red coordinates for its place on the wall, as in
// startAtToggle). The robot comes tail first: a reverse curve through `via` to
// a point TOGGLE_LINEUP in front of the toggle, then it keeps rolling backwards
// onto the wall with no stop and no turn, and flips. With its back flat on the
// wall it also knows its distance from that wall. The next move has to drive
// forward off the wall: a toggle only counts once no robot touches it, and for
// the Autonomous Win Point the robot must not end touching the wall.
constexpr double TOGGLE_LINEUP = 7;
constexpr double TOGGLE_PRESS_VOLTS = 4;  // the press onto the wall after reversing in
constexpr int TOGGLE_PRESS_MS = 40;       // pressing before the flapper starts; the press then holds through the flip
void flipToggleAt(Pt centre, double heading, std::vector<Via> via) {
    double h = heading * M_PI / 180;
    via.push_back({centre.x + std::sin(h) * TOGGLE_LINEUP, centre.y + std::cos(h) * TOGGLE_LINEUP, 0.45});
    curve(via, true, false, TOP_IPS);
    step("to the toggle");
    Pt wall = at({centre.x - std::sin(h) * 0.5, centre.y - std::cos(h) * 0.5});
    moveToPoint(wall.x, wall.y, -1, msFor(TOGGLE_LINEUP), true, 9);
    // The move can stop up to an inch short, so press the back onto the wall
    // and keep a light press on through the flip: the flapper has to reach
    // the toggle and its push must not walk the robot off the wall. The
    // wheels may creep while pressing, so the position is set afterwards.
    driveChassis(-TOGGLE_PRESS_VOLTS, -TOGGLE_PRESS_VOLTS);
    pros::delay(TOGGLE_PRESS_MS);
    flipToggle();
    driveChassis(0, 0);
    if (degreesApart(getInertialHeading(), turned(heading)) <= 4) {
        // Back flat on the wall: the centre is BACK from it. Set that coordinate, keep the other.
        Pt b = at({x_pos, y_pos});  // red coordinates
        Pt fixed = std::fabs(std::sin(h)) > 0.7 ? Pt{centre.x, b.y} : Pt{b.x, centre.y};
        Pt f = at(fixed);
        say("Back on the wall: (%.2f, %.2f) -> (%.2f, %.2f)\n", x_pos, y_pos, f.x, f.y);
        setPose(f.x, f.y, getInertialHeading());
    }
    step("toggle");
}

}  // namespace auton
