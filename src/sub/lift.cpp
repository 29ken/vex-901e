#include "lift.hpp"
#include "runlog.hpp"
#include <cmath>
#include <cstdio>
#include <mutex>

// Both motors drive the winch shaft directly (V4 CAD), so their own encoders
// say how high the lift is: a motor degree is a winch degree. Set the gearset
// to the cartridges really in them (red = 100 rpm): the encoders' degrees and
// the top and stall checks depend on it.
pros::MotorGroup lift({LIFT_LEFT, LIFT_RIGHT}, pros::MotorGearset::red, pros::MotorUnits::degrees);

// The driver loop sends commands while the lift task runs the control.
static pros::Mutex mutex;
static LiftControl control;

// The winch's angle from the lift motors' encoders, + is up. Both were zeroed
// together in initLift(), so either one's reading will do; this keeps working
// with one of them unplugged.
static bool readSensor(double& raw) {
    for (double degrees : lift.get_position_all()) {
        if (std::isfinite(degrees)) {  // PROS_ERR_F is infinity
            raw = degrees;
            return true;
        }
    }
    return false;
}

// The lift motors' speed, + is up. They're geared together, so either one's
// reading will do; this keeps working with one of them unplugged.
static double liftRpm() {
    for (double rpm : lift.get_actual_velocity_all()) {
        if (std::isfinite(rpm)) return rpm;
    }
    return PROS_ERR_F;
}

static void loop() {
    bool saidTop = false, saidMissing = false;
    while (true) {
        double raw;
        bool ok = readSensor(raw);
        bool disabled = pros::competition::is_disabled();
        double rpm = liftRpm();
        int power;
        {
            std::lock_guard<pros::Mutex> hold(mutex);
            // L1/L2 held at the buzzer doesn't carry into the next period. liftTo()
            // moves still wait out the disable.
            if (disabled) control.manual(0);
            if (ok) {
                power = control.update(raw, rpm, !disabled, pros::millis());
            } else {
                // No encoder: liftTo() and the bottom limit can't work, but hand control still does.
                if (control.mode != LiftControl::MANUAL) control.mode = LiftControl::IDLE;
                power = control.mode == LiftControl::MANUAL ? control.manualPower : 0;
            }

            if (control.top.found && !saidTop) {
                say("Lift top found at %.0f\n", control.height(control.top.position));
                saidTop = true;
            }
            if (control.stoppedShort > 0) {
                say("Lift stopped %.0f short of its target: either that height is above the "
                            "top, or the lift needs a higher LIFT_MIN_POWER\n",
                            control.stoppedShort);
                control.stoppedShort = 0;
            }
            if (!ok && !saidMissing) {
                say("Lift motors on ports %d and %d not responding\n", std::abs(LIFT_LEFT), std::abs(LIFT_RIGHT));
                saidMissing = true;
            }
        }
        lift.move(power);
        pros::delay(10);
    }
}

void initLift() {
    lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    // Capped for testing, full power can crawl slowly enough to look like the
    // top stall: don't learn a top then. The lift just pushes (gently) into it.
    control.top.learn = TEST_VOLTAGE_MV == 0;
    // Matches start with the lift down, so wherever it is now is the bottom.
    lift.tare_position_all();
    double raw;
    if (readSensor(raw)) {
        control.setZero(raw);
    } else {
        say("Lift motors on ports %d and %d not found at startup; restart with the lift down\n",
                    std::abs(LIFT_LEFT), std::abs(LIFT_RIGHT));
    }
    pros::Task task(loop, "Lift");
}

void liftManual(int power) {
    std::lock_guard<pros::Mutex> hold(mutex);
    control.manual(power);
}

void liftTo(double height) {
    double raw;
    if (!readSensor(raw)) return;
    std::lock_guard<pros::Mutex> hold(mutex);
    control.goTo(height, raw, pros::millis());
}

void liftHome() { liftTo(0); }

bool liftMoving() {
    std::lock_guard<pros::Mutex> hold(mutex);
    return control.mode == LiftControl::TARGET;
}

LiftStatus liftStatus() {
    double raw;
    bool ok = readSensor(raw);
    std::lock_guard<pros::Mutex> hold(mutex);
    return {ok, control.zeroed, control.height(raw)};
}
