// Autonomous routes using RW-Template functions.
//
// RW API reference (from include/rw/motor-control.h):
//   setPose(x, y, heading_deg)          — set odometry position
//   moveToPoint(x, y, dir, timeout_ms)  — PID drive to field coordinate
//                                          dir: 1 = forwards, -1 = reverse
//   turnToPoint(x, y, dir, timeout_ms)  — turn to face a coordinate
//   turnToAngle(angle, timeout_ms)      — turn to absolute heading
//   driveTo(distance_in, timeout_ms)    — drive straight by distance
//   boomerang(x, y, dir, heading, dlead, timeout_ms)

#include "autons.hpp"
#include "config.hpp"
#include "drivetrain.hpp"
#include "lift.hpp"
#include "pto.hpp"
#include <cmath>
#include <cstdio>

static void none() {}

static void toggle() {
    moveToPoint(-64, -8, 1, 1000);
    moveToPoint(-63, -8, 1, 1000);
}

static void redRight() {
    setPose(-63, -8, 270);
    moveToPoint(-63, -8, 1, 2000);
}

static void redRight2pin() {
    // starting position
    setPose(-7, -64, 180);

    // toggle
    moveToPoint(-7, -65, 1, 1000);

    // head to red goal + score 1 pin
    moveToPoint(-16, -56, 1, 1000);
    moveToPoint(-24, -56, 1, 1000);

    // get pin + cup
    moveToPoint(-24, -62, 1, 1000);

    // head to red goal + score 2nd pin, +1 pin + cup
    moveToPoint(-24, -59, 1, 1000);
}

static void redLeft4pin() {
    // initial pos
    setPose(-63, -8, 270);

    // toggle
    moveToPoint(-64, -8, 1, 1000);
    moveToPoint(-56, -16, 1, 1000);

    // head to red goal + score 1 pin
    moveToPoint(-56, -24, 1, 1000);

    // grab pin + cup
    moveToPoint(-61, -24, 1, 1000);

    // head to red goal + score 2nd pin + 1 pin + cup
    moveToPoint(-58, -24, 1, 1000);

    // head to other side (black goal left)
    moveToPoint(-57, 24, 1, 1000);

    // collect pin + cup
    moveToPoint(-61, 24, 1, 1000);

    // score black goal + 1 pin + cup
    moveToPoint(-59, 24, 1, 1000);

    // go to other side collect pin + cup
    moveToPoint(-29, -17, 1, 1000);

    // score red goal + 1 pin + cup
    moveToPoint(-38, -20, 1, 1000);
}

static void redLeft5pin() {
    // initial pos
    setPose(-63, -8, 270);

    // Toggle
    moveToPoint(-66, -8, 1, 1000);
    moveToPoint(-63, -8, 1, 1000);

    // head to red goal
    moveToPoint(-54, -17, 1, 1000);
    moveToPoint(-62, -24, 1, 1000);

    // release claw
    moveToPoint(-57, -24, 1, 1000);

    // head to match load side's pin + claw
    moveToPoint(-52, -41, 1, 1000);

    // red goal + unclaw
    moveToPoint(-50, -33, 1, 1000);

    // head to other outside pin + claw
    moveToPoint(-31, -26, 1, 1000);

    // head to black goal + unclaw
    moveToPoint(-46, 16, 1, 1000);

    // head to left pin
    moveToPoint(-63, 22, 1, 1000);

    // head to black goal + unclaw
    moveToPoint(-57, 23, 1, 1000);
}

// ---------------------------------------------------------------------------
// Solo AWP for Signature events: 7 pin halves on 3 goals, off the wall at the
// end. This scores on 4 goals.
//
// The route is 2982Z's (youtube.com/shorts/yGaJ1i_Z9eg), which takes them 14.8 s:
//   1. flip the left toggle to red          4. north wall stack -> red goal
//   2. preload -> left red goal             5. pin at (-24, -24) -> bottom neutral goal
//   3. south wall stack -> left neutral     6. pin at (0, -24) -> centre goal
//
// Not yet run on our robot. In the simulator the driving takes 14.0 s
// (sh sim/run-sim.sh "Solo AWP" --start -63,-8,270), but the simulator has no
// lift, intake or claw, so that leaves 1 s for all of them. The numbers below
// and the two wall-stack pickups have to be tuned on the field.

namespace {

struct Spot {
    double x, y;
};

// Inches from the middle of the field. The red wall is -x, heading 0 is +y.
constexpr Spot RED_GOAL{-47.1, -23.55};
constexpr Spot LEFT_NEUTRAL_GOAL{-47.1, 23.55};
constexpr Spot BOTTOM_NEUTRAL_GOAL{23.55, -47.1};
constexpr Spot CENTRE_GOAL{0, 0};
constexpr Spot SOUTH_WALL_STACK{-68.7, -23.6};
constexpr Spot NORTH_WALL_STACK{-68.7, 23.6};
constexpr Spot LOOSE_PIN{-23.6, -23.6};
constexpr Spot DIAMOND_PIN{0, -23.6};

// Where the robot turns to face a wall stack. Any closer to the stack and its
// corners catch the goal or the wall as it turns.
constexpr Spot SOUTH_STACK_TURN{-58, -14};
constexpr Spot NORTH_STACK_TURN{-58, 14};

// Robot centre to the middle of the claw, inches. TODO: measure.
constexpr double CLAW_REACH = 9;

// A drive at least this long, starting this close to on line, needs no turn first.
constexpr double STEERS_ITSELF_IN = 15;
constexpr double STEERS_ITSELF_DEG = 20;
// Arriving more than this far off the line to a piece or goal gets a second aim.
constexpr double AIM_DEG = 4;

// Lift heights for letting go of a piece. TODO: measure LIFT_PRESETS in
// config.hpp; if these three need different heights from the driver's, put
// numbers here instead.
constexpr double ONTO_EMPTY_GOAL = LIFT_PRESETS[0];
constexpr double ONTO_A_PIN = LIFT_PRESETS[1];       // a goal with a pin on it already
constexpr double ONTO_CENTRE_GOAL = LIFT_PRESETS[2]; // the tall one, with its pin

#ifdef RW_SIM_PROS
// The simulator has no lift or claw sensor to wait for.
constexpr int LIFT_WAIT_MS = 0;
constexpr int GRAB_WAIT_MS = 0;
#else
constexpr int LIFT_WAIT_MS = 800;    // longest wait for the lift before letting go anyway
constexpr int GRAB_WAIT_MS = 500;    // longest wait for the claw sensor before grabbing anyway
#endif
constexpr int CLAW_MS = 100;         // time for the claw to open or close

void setClaw(bool closed) {
    static pros::adi::DigitalOut claw(CLAW_PISTON);
    claw.set_value(closed);
}

void setWrist(bool up) {
    static pros::adi::DigitalOut wrist(WRIST_PISTON);
    wrist.set_value(up);
}

// Prints when each step finished and where RW thinks the robot is, for tuning
// from the terminal.
std::uint32_t runStart = 0;
void done(const char* step) {
    std::printf("Solo AWP %5.2f s  (%5.1f, %5.1f) facing %3.0f  %s\n",
                (pros::millis() - runStart) / 1000.0, x_pos, y_pos, getInertialHeading(), step);
}

// Degrees the robot would have to turn to face the spot.
double offLine(Spot spot) {
    double aim = std::atan2(spot.x - x_pos, spot.y - y_pos) * 180 / M_PI;
    return std::fabs(std::remainder(aim - getInertialHeading(), 360));
}

// Turns to face the spot, then drives until the claw is over it. A long drive
// that starts nearly on line skips the turn and steers itself there.
void reachTo(Spot spot, int timeout) {
    double drive = std::hypot(spot.x - x_pos, spot.y - y_pos) - CLAW_REACH;
    if (drive < STEERS_ITSELF_IN || offLine(spot) > STEERS_ITSELF_DEG) {
        turnToPoint(spot.x, spot.y, 1, 600);
    }
    double dx = spot.x - x_pos, dy = spot.y - y_pos;
    double distance = std::hypot(dx, dy);
    if (distance > CLAW_REACH) {
        double part = (distance - CLAW_REACH) / distance;
        moveToPoint(x_pos + dx * part, y_pos + dy * part, 1, timeout);
    }
    // The last 8 in of a drive don't steer, so aim again if it ended off the line.
    if (offLine(spot) > AIM_DEG) turnToPoint(spot.x, spot.y, 1, 300);
}

// Backs up to a spot without stopping dead there; the next move is a turn.
void backTo(Spot spot, int timeout) {
    moveToPoint(spot.x, spot.y, -1, timeout, false);
}

// What B does for the driver: the PTO shifts to INTAKE, the intake runs, the
// cascade goes to clamp height, and the claw waits open with the wrist down.
void startPickup() {
    setWrist(false);
    setClaw(false);
    intakeMove(127);
}

// Closes the claw when the sensor sees the piece, like autograb.
void finishPickup() {
    static pros::Distance sensor(GRAB_SENSOR);
    std::uint32_t start = pros::millis();
    while (pros::millis() - start < GRAB_WAIT_MS) {
        std::int32_t mm = sensor.get();
        if (mm > 0 && mm < GRAB_DISTANCE_MM) break;
        pros::delay(10);
    }
    setClaw(true);
    setWrist(true);
    pros::delay(CLAW_MS);
    intakeMove(0);
}

// Lets go once the lift has reached the height asked for with liftTo().
void place(double height) {
    std::uint32_t start = pros::millis();
    while (pros::millis() - start < LIFT_WAIT_MS &&
           std::fabs(liftStatus().height - height) > LIFT_TOLERANCE) {
        pros::delay(10);
    }
    setClaw(false);
    pros::delay(CLAW_MS);
}

}  // namespace

static void soloAwp() {
    // Against the left wall, facing the toggle, preload in the claw.
    runStart = pros::millis();
    setPose(-63, -8, 270);
    setClaw(true);
    setWrist(true);

    // 1. Toggle to red, so the yellow halves in this quadrant count for us.
    moveToPoint(-66, -8, 1, 300);
    liftTo(ONTO_EMPTY_GOAL);  // the PTO shifts to LIFT by itself
    backTo({-58, -8}, 700);
    done("toggle");

    // 2. Preload onto the red goal.
    reachTo(RED_GOAL, 1000);
    place(ONTO_EMPTY_GOAL);
    done("preload on the red goal");

    // 3. South wall stack onto the left neutral goal.
    backTo(SOUTH_STACK_TURN, 800);
    startPickup();
    reachTo(SOUTH_WALL_STACK, 800);
    finishPickup();
    done("south wall stack grabbed");
    backTo(SOUTH_STACK_TURN, 800);
    liftTo(ONTO_A_PIN);
    reachTo(LEFT_NEUTRAL_GOAL, 1500);
    place(ONTO_A_PIN);
    done("on the left neutral goal");

    // 4. North wall stack onto the red goal, on top of the preload.
    backTo(NORTH_STACK_TURN, 800);
    startPickup();
    reachTo(NORTH_WALL_STACK, 800);
    finishPickup();
    done("north wall stack grabbed");
    backTo(NORTH_STACK_TURN, 800);
    liftTo(ONTO_A_PIN);
    reachTo(RED_GOAL, 1500);
    place(ONTO_A_PIN);
    done("on the red goal");

    // 5. Loose pin onto the bottom neutral goal. Back up first so the turn and
    // the drive to the pin clear the red goal.
    backTo({-52, -6}, 800);
    startPickup();
    reachTo(LOOSE_PIN, 1200);
    finishPickup();
    done("loose pin grabbed");
    liftTo(ONTO_A_PIN);
    reachTo(BOTTOM_NEUTRAL_GOAL, 1800);
    place(ONTO_A_PIN);
    done("on the bottom neutral goal");

    // 6. Diamond pin onto the centre goal. Ends inside the diamond, off the wall.
    // Back up far enough to turn without a corner catching the goal.
    driveTo(-5, 500, false);
    startPickup();
    reachTo(DIAMOND_PIN, 800);
    finishPickup();
    done("diamond pin grabbed");
    liftTo(ONTO_CENTRE_GOAL);
    reachTo(CENTRE_GOAL, 1000);
    place(ONTO_CENTRE_GOAL);
    done("on the centre goal");
}

static void blueLeft() {}

static void blueRight() {}

static void skills() {
    setPose(-63, -9, 270);

    moveToPoint(-64, -9, 1, 1000);
    moveToPoint(-57, -16, 1, 1000);
    moveToPoint(-58, -24, 1, 1000);
    moveToPoint(-61, -24, 1, 1000);
    moveToPoint(-56, -24, 1, 1000);
    moveToPoint(-56, -60, 1, 1000);
    moveToPoint(-61, -60, 1, 1000);
    moveToPoint(-48, -35, 1, 1000);
    moveToPoint(-61, -60, 1, 1000);
    moveToPoint(-35, -51, 1, 1000);
    moveToPoint(-40, -50, 1, 1000);
    moveToPoint(-35, -49, 1, 1000);
    moveToPoint(-60, -59, 1, 1000);
    moveToPoint(-24, -62, 1, 1000);
    moveToPoint(-24, -59, 1, 1000);
} // X 3 pin matchload

// The brain screen's selector lists these in order; runAuton() runs the one picked.
const Auton autons[] = {
    {"None", none},
    {"Red Left", redLeft5pin},
    {"Red Right", redRight},
    {"Red Right 2pin", redRight2pin},
    {"Red Left 4pin", redLeft4pin},
    {"Solo AWP", soloAwp},
    {"Blue Left", blueLeft},
    {"Blue Right", blueRight},
    {"Skills", skills},
};
const int autonCount = sizeof(autons) / sizeof(autons[0]);
int selectedAuton = 0;

void runAuton() {
    // Hold so the robot stops dead at the end of each move instead of rolling on.
    stopChassis(pros::MotorBrake::hold);
    setPose(0, 0, 0);  // autons can override this
    autons[selectedAuton].run();
}
