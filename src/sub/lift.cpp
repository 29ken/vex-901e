#include "lift.hpp"
#include "toggle.hpp"
#include "runlog.hpp"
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
// The top, once the lift has stalled against it (see lift.hpp).
static bool topFound = false;
static double top = 0;
static std::uint32_t stalledSince = 0;  // 0 = not stalling

double liftPosition() {
    // Both were zeroed together, so either one's reading will do; this keeps
    // working with one of them unplugged.
    for (double degrees : lift.get_position_all()) {
        if (std::isfinite(degrees)) return degrees;  // PROS_ERR_F is infinity
    }
    return NAN;
}

// The lift motors' speed. They turn together, so either one's reading will do.
static double liftRpm() {
    for (double rpm : lift.get_actual_velocity_all()) {
        if (std::isfinite(rpm)) return rpm;
    }
    return NAN;
}

// The power to send right now.
static int powerNow(double position, double rpm, std::uint32_t now) {
    std::lock_guard<pros::Mutex> hold(mutex);
    if (pros::competition::is_disabled()) {
        // The motors ignore commands: L1/L2 held at the buzzer doesn't carry
        // over, and a move in progress waits.
        manualPower = 0;
        moveStart = now;
        stalledSince = 0;
        return 0;
    }
    int power = 0;
    if (manualPower) {
        moving = false;
        power = manualPower;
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
    // The top: never push the winch into its stop (lift.hpp).
    if (power > 0 && topFound && position >= top - LIFT_TOP_MARGIN) {
        moving = false;
        power = 0;
    }
    if (power >= LIFT_STALL_POWER && std::fabs(rpm) < LIFT_STALL_RPM) {
        if (!stalledSince) stalledSince = now;
        if (now - stalledSince >= LIFT_STALL_MS) {
            topFound = true;
            top = position;
            moving = false;
            power = 0;
            stalledSince = 0;
            say("Lift: the winch stopped turning at %.0f. That is the top now: no more up past %.0f\n", top, top - LIFT_TOP_MARGIN);
        }
    } else {
        stalledSince = 0;
    }
    return power;
}

static void loop() {
    while (true) {
        int power = powerNow(liftPosition(), liftRpm(), pros::millis());
        lift.move(power);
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
