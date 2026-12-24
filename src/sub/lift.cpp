#include "lift.hpp"
#include "toggle.hpp"
#include <algorithm>
#include <cmath>
#include <mutex>

// Both motors drive the winch shaft directly, so their own encoders say how
// high the lift is. They have 200 rpm (green) cartridges: the gearset here has
// to match, or the encoder's degrees are wrong.
pros::MotorGroup lift({LIFT_LEFT, LIFT_RIGHT}, pros::MotorGearset::green, pros::MotorUnits::degrees);

// The driver loop and the autons give commands; the lift task below carries them out.
static pros::Mutex mutex;
static int manualPower = 0;
static bool moving = false;  // a liftTo() move is under way
static double target = 0;
static int direction = 1;    // +1 going up to the target, -1 coming down to it
static std::uint32_t moveStart = 0;

double liftPosition() {
    // Both were zeroed together, so either one's reading will do; this keeps
    // working with one of them unplugged.
    for (double degrees : lift.get_position_all()) {
        if (std::isfinite(degrees)) return degrees;  // PROS_ERR_F is infinity
    }
    return NAN;
}

// The power to send right now.
static int powerNow(double position, std::uint32_t now) {
    std::lock_guard<pros::Mutex> hold(mutex);
    if (pros::competition::is_disabled()) {
        // The motors ignore commands: L1/L2 held at the buzzer doesn't carry
        // over, and a move in progress waits.
        manualPower = 0;
        moveStart = now;
        return 0;
    }
    int power = 0;
    if (manualPower) {
        moving = false;
        power = manualPower;
    } else if (moving && !flipToggleDone()) {
        moveStart = now;  // the flaps are still coming round to their rest angle (flipTogglePast()): the lift moves them too, so it waits
    } else if (moving && std::isfinite(position)) {
        double left = target - position;
        if (left * direction <= 0 || now - moveStart > LIFT_MOVE_TIMEOUT_MS) {
            moving = false;  // there, or it gave up
        } else {
            power = static_cast<int>(std::clamp(left * LIFT_KP, -127.0, 127.0));
            if (std::abs(power) < LIFT_MIN_POWER) power = direction * LIFT_MIN_POWER;
        }
    }
    if (power < 0 && std::isfinite(position) && position <= LIFT_BOTTOM) {
        moving = false;  // never unwind the winch past the bottom
        power = 0;
    }
    return power;
}

static void loop() {
    while (true) {
        int power = powerNow(liftPosition(), pros::millis());
        // At rest it holds its height (the motors' brake mode, set in initLift()): move(0) is 0 V, which only
        // brakes, and the lift sinks under the claw and what it holds (0.9 in in a 3D simulator route, enough
        // for the claw to catch the pin on a goal it was meant to pass over)
        if (power == 0) lift.brake();
        else lift.move(power);
        ratchetHelpLift(power);  // going up, the ratchet motor lifts too
        pros::delay(10);
    }
}

void initLift() {
    lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.tare_position_all();  // wherever the lift is now is 0
    pros::Task task(loop, "Lift");
}

void liftManual(int power) {
    std::lock_guard<pros::Mutex> hold(mutex);
    manualPower = power;
}

void liftTo(double position) {
    double from = liftPosition();
    if (!std::isfinite(from)) return;
    std::lock_guard<pros::Mutex> hold(mutex);
    target = std::max(position, 0.0);
    direction = target > from ? 1 : -1;
    moveStart = pros::millis();
    moving = true;
}

void liftHome() { liftTo(0); }
