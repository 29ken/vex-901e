// The older stop-turn-drive moves. Only Red Left 3 and Red Right 2 use them:
// they were written for the piston claw and have not been re-measured for the
// roller claw. Red Left 4, Red Left 5, Solo AWP and Skills use moves.cpp.
//
// The robot turns to face where it is going, drives there with RW's moveToPoint
// (around anything in the way), and stops to grab or let go.
#include "auton.hpp"

namespace auton {

// ---- Numbers ------------------------------------------------------------------
constexpr double TURN_FIRST = 60;    // degrees: turns on the spot first only when further off than this; under it the drive curves while moving
constexpr double FINAL_RUN = 6;      // inches: the last stretch into a goal or piece, straight
constexpr double FINAL_VOLTS = 9;
constexpr double FINAL_AIM_DEG = 3;  // re-aims before the last stretch when further off than this
constexpr double EARLY_EXIT = 1;     // inches: moveToPoint stops about this far short, so it aims this far past
constexpr double DRIVE_IPS = 35;     // rough average speed, to guess whether the lift will be up in time. TODO: practice
// Backs away about this far after scoring: the front corners are 9.25 in from
// the centre, so 6.5 in back (12.75 in from the goal's centre) they clear the
// goal by 0.7 in when turning. Between a goal and a wall see backOffToTurn().
constexpr double BACK_OFF = 6.5;
constexpr double BACK_OFF_VOLTS = 7;
constexpr double GAP_VOLTS = 5;      // backing off between a goal and a wall: slowly
constexpr double FRONT_CORNER = 9.25, BACK_CORNER = 8.52;  // the frame's corners from the robot's centre (V4 CAD; the back is chamfered)
constexpr double GOAL_FLAT_RADIUS = 2.81;  // a goal's base, centre to its flats (these moves were worked out with this)

// What the robot drives around: all nine goals, the eight wall stacks and the
// four loaders, in field coordinates (the same set for red and blue), and how
// far the robot's centre has to pass from each: half the robot's width (6.14),
// the thing's radius, and 1.5 in spare. Goal radius 2.81;
// the centre goal's size isn't in the manual's text, so 4.4 is a guess. Stacks
// are cups (1.58), and a loader's 4 x 5 in footprint is treated as a 3.2 in circle.
struct Keepout {
    Pt c;
    double clear;
};
constexpr double GOAL_CLEAR = ROBOT_HALF_WIDTH + 2.81 + 1.5;
constexpr double STACK_CLEAR = ROBOT_HALF_WIDTH + 1.58 + 1.5;
constexpr double LOADER_CLEAR = ROBOT_HALF_WIDTH + 3.2 + 1.5;
constexpr Keepout KEEPOUTS[] = {
    {{0, 0}, ROBOT_HALF_WIDTH + 4.4 + 1.5},
    {{-47.09, -23.55}, GOAL_CLEAR}, {{-47.09, 23.55}, GOAL_CLEAR},
    {{47.09, -23.55}, GOAL_CLEAR},  {{47.09, 23.55}, GOAL_CLEAR},
    {{-23.55, -47.09}, GOAL_CLEAR}, {{-23.55, 47.09}, GOAL_CLEAR},
    {{23.55, -47.09}, GOAL_CLEAR},  {{23.55, 47.09}, GOAL_CLEAR},
    {{-68.7, -23.6}, STACK_CLEAR},  {{-68.7, 23.6}, STACK_CLEAR},
    {{68.7, -23.6}, STACK_CLEAR},   {{68.7, 23.6}, STACK_CLEAR},
    {{-23.6, -68.7}, STACK_CLEAR},  {{-23.6, 68.7}, STACK_CLEAR},
    {{23.6, -68.7}, STACK_CLEAR},   {{23.6, 68.7}, STACK_CLEAR},
    {{-68.5, -58.7}, LOADER_CLEAR}, {{-68.5, 58.7}, LOADER_CLEAR},
    {{68.5, -58.7}, LOADER_CLEAR},  {{68.5, 58.7}, LOADER_CLEAR},
};

// The compass bearing from the robot to a field point.
static double bearingTo(Pt fieldPoint) { return std::atan2(fieldPoint.x - x_pos, fieldPoint.y - y_pos) * 180 / M_PI; }

// Where the robot centre stops so the claw is on `target` (field coordinates),
// coming at it from where the robot is now, `extra` inches further back.
static Pt clawStop(Pt target, double extra) {
    double d = std::max(distanceTo(target), 0.01);
    double ux = (target.x - x_pos) / d, uy = (target.y - y_pos) / d;
    return {target.x - ux * (CLAW_REACH + extra), target.y - uy * (CLAW_REACH + extra)};
}

// After startAtToggle(): rolls off the wall into the next move (the toggle only
// counts once no robot touches it).
void rollOffWall() {
    driveTo(OFF_WALL, timeLimitMs(OFF_WALL), false, cappedVolts(12));
    logStep("off the wall");
}

// Moves are chained where it's safe: RW's exit=false ends a move without
// stopping, so the next one keeps the speed and the path curves from one into
// the next. A chained move leaves the motors running, so the next thing after
// one must always be another move, never a wait or a sensor reset.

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
    if (degreesApart(bearingTo(t), getInertialHeading()) > maxOff) turnToFaceSettled(t);
}

// If the straight line from the robot to `to` (field coordinates) passes too
// close to anything in KEEPOUTS, gives a point beside it to drive through first.
// A point to pass beside something is only good if the robot can turn there:
// its front corners reach furthest (FRONT_CORNER), so that and 0.5 in from the walls, and clear of everything else.
static bool roomToTurn(Pt p, const Keepout* besides) {
    if (WALL - std::fabs(p.x) < FRONT_CORNER + 0.5 || WALL - std::fabs(p.y) < FRONT_CORNER + 0.5) return false;
    for (const Keepout& k : KEEPOUTS) {
        double size = k.clear - ROBOT_HALF_WIDTH - 1.5;  // the thing's own radius
        if (&k != besides && std::hypot(p.x - k.c.x, p.y - k.c.y) < FRONT_CORNER + size + 0.5) return false;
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
        moveToPoint(via.x, via.y, 1, timeLimitMs(distanceTo(via)), false, cappedVolts(12));
        logStep("around a goal");
    }
}

// Drives so the claw ends on `t` (field coordinates): around anything in the
// way, then at full speed to FINAL_RUN short and on into the last stretch
// without stopping, when the lift will be at `liftTarget` by then. If it won't,
// it stops there instead, waits for the lift and goes on.
static void clawTo(Pt t, bool armAutograb, double liftTarget, double liftNear) {
    aroundObstacles(clawStop(t, FINAL_RUN));
    aimIfNeeded(t, TURN_FIRST);
    double d = distanceTo(t) - CLAW_REACH - FINAL_RUN;
    // The piece only meets the goal 1.5 in into the last stretch (piece and goal radii).
    bool flowing = liftDegreesLeft(liftTarget, liftNear) / LIFT_SPEED_DPS <= (std::max(d, 0.0) + 1.5) / DRIVE_IPS;
    if (d > 2) {
        Pt lineup = clawStop(t, FINAL_RUN);
        moveToPoint(lineup.x, lineup.y, 1, timeLimitMs(d), !flowing, cappedVolts(12));
        logStep(flowing ? "drive" : "drive, then wait for the lift");
    }
    if (!flowing) {
        waitForLift(liftTarget, liftNear, 1500);
        logStep("lift");
        aimIfNeeded(t, 3);
    }
    if (armAutograb) autograbArm(true);  // armed with no position: this closes nothing (simpleGrab() closes the claw)
    // The last stretch goes straight (moveToPoint stops steering 8 in out), so
    // face the target first: coming out of a chained move the robot can be
    // 15-20 degrees off, which put pieces 2.7-3.5 in beside the claw.
    aimIfNeeded(t, FINAL_AIM_DEG);
    Pt stop = clawStop(t, -EARLY_EXIT);
    moveToPoint(stop.x, stop.y, 1, timeLimitMs(FINAL_RUN + 2), true, cappedVolts(FINAL_VOLTS));
    logStep("in");
}

// Picks up a free-standing Cup+Pin (red coordinates) and starts the lift up
// to `nextLift`, the height of the goal it goes to next.
void simpleGrab(Pt piece, double nextLift) {
    clawRelease();
    liftTo(LIFT_GRAB);
    clawTo(onField(piece), true, LIFT_GRAB, LIFT_CLOSE_ENOUGH_TO_GRAB);  // the lift has to be down before the claw gets there
    bool seen = autograbWait(80);
    clawGrab();  // the rollers pull in and grip: the armed grab above closes nothing
    pros::delay(CLAW_PULL_IN_MS);
    liftTo(nextLift);  // rises on the way to the goal
    say("Grab %s: %s\n", piece.name, seen ? "sensor saw it" : "closed without the sensor seeing it");
}

// Backs straight away from the goal it just scored on (field coordinates) to
// where it can turn: front corners clear of that goal, back corners clear of
// the walls. In the open that's BACK_OFF. Between a goal and the wall there is
// only about 2.6 in to spare in all, so there it goes to the middle, slowly, and
// settles. (With a plain rectangle's corners, 9.42 and 9.8 in, it was 1.1 in: at
// 7 V it went 0.9 in too far and its corner hit the wall on the next turn.)
static void backOffToTurn(Pt goal) {
    double h = getInertialHeading() * M_PI / 180;
    Pt away{-std::sin(h), -std::cos(h)};
    auto room = [&](double b) {
        Pt p{x_pos + away.x * b, y_pos + away.y * b};
        double fromGoal = std::hypot(p.x - goal.x, p.y - goal.y) - FRONT_CORNER - GOAL_FLAT_RADIUS;
        double fromWall = std::min(WALL - std::fabs(p.x), WALL - std::fabs(p.y)) - BACK_CORNER;
        return std::min(fromGoal, fromWall);
    };
    double best = BACK_OFF, most = -1e9;
    for (double b = 4; b <= 10.001; b += 0.05) {
        if (room(b) > most) { most = room(b); best = b; }
    }
    if (most >= 1.5) {  // open field: the usual back-off is enough
        driveTo(-BACK_OFF, timeLimitMs(BACK_OFF), true, cappedVolts(BACK_OFF_VOLTS));
        return;
    }
    driveTo(-best, timeLimitMs(best) + slowedLimit(300), true, cappedVolts(GAP_VOLTS));
    stopAndHold();
    turnOnSpotNext = true;
    say("Back off %.2f in: %.2f in to spare when it turns\n", best, most);
}

// Puts what the claw holds on a goal (red coordinates), then backs off (to a
// stop) and lowers the lift.
void simpleScore(Pt goal, double liftHeight) {
    liftTo(liftHeight);  // usually already on its way up
    clawTo(onField(goal), false, liftHeight, LIFT_CLOSE_ENOUGH_TO_SCORE);
    clawRelease();
    pros::delay(CLAW_LET_GO_MS);
    backOffToTurn(onField(goal));
    liftTo(LIFT_GRAB);
    logStep("release + back off");
    say("Scored on %s\n", goal.name);
}

}  // namespace auton
