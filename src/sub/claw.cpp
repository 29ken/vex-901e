#include "claw.hpp"
#include "toggle.hpp"
#include "main.h"
#include "config.hpp"
#include "drivetrain.hpp"
#include "lift.hpp"
#include "runlog.hpp"
#include <atomic>
#include <cmath>
#include <cstdint>

static pros::Motor motor(RATCHET_MOTOR,
                         RATCHET_MOTOR_RPM == 100   ? pros::MotorGearset::red
                         : RATCHET_MOTOR_RPM == 600 ? pros::MotorGearset::blue
                                                    : pros::MotorGearset::green,
                         pros::MotorUnits::degrees);

// What the claw is doing. The driver loop and the autons ask; the task below does it.
enum class Mode { Rest, Intake, Gripping, Opening, OpenHold };
static std::atomic<Mode> mode{Mode::Rest};
static std::atomic<std::uint32_t> modeSince{0};
static std::atomic<bool> closed{false};
static std::atomic<int> flapPower{0};  // spinFlaps()

// autograbArmNear(): off while nearRadius is 0.
static std::atomic<bool> armed{false};
static std::atomic<double> nearX{0}, nearY{0}, nearRadius{0};
static std::atomic<double> liftAfter{-1};
static std::atomic<char> how{0};
static std::atomic<std::uint32_t> whenMs{0};
static const int CLAW_SHUT_MS = 120;

static void setMode(Mode m) {
    mode = m;
    modeSince = pros::millis();
}

// The motor is pushing against something that won't move: its current is up
// near its limit. Not counted just after it starts, when the current jumps too.
static bool cantTurn() {
    if (pros::millis() - modeSince < static_cast<std::uint32_t>(CLAW_SPIKE_IGNORE_MS)) return false;
    std::int32_t ma = motor.get_current_draw();
    return ma != PROS_ERR && ma > CLAW_SPIKE_MA;
}

static void loop() {
    while (true) {
        // An auton's grab on the move: close when the robot gets to the piece.
        double r = nearRadius;
        if (armed && r > 0 && std::hypot(nearX - x_pos, nearY - y_pos) <= r) {
            clawGrab();
            how = 'o';
            whenMs = pros::millis();
            nearRadius = 0;
            armed = false;
            double up = liftAfter;
            liftAfter = -1;
            if (up >= 0) {
                pros::delay(CLAW_SHUT_MS);  // let it grip before lifting
                liftTo(up);
            }
        }

        int power = 0;
        switch (mode.load()) {
            case Mode::Rest:
                break;
            case Mode::Intake:
                power = 127;
                if (cantTurn()) {
                    setMode(Mode::Gripping);
                    say("Claw: gripped\n");
                    // Driver control only: an auton sets the lift itself right after a grab.
                    double at = liftPosition();
                    if (!pros::competition::is_autonomous() && std::isfinite(at)) liftTo(at + CLAW_GRIP_LIFT);
                }
                break;
            case Mode::Gripping:
                power = CLAW_GRIP_POWER;
                break;
            case Mode::Opening:
                power = -127;
                if (cantTurn() || pros::millis() - modeSince > static_cast<std::uint32_t>(CLAW_OPEN_TIMEOUT_MS)) {
                    setMode(Mode::OpenHold);
                }
                break;
            case Mode::OpenHold:
                power = -CLAW_OPEN_HOLD_POWER;
                break;
        }
        // Spinning the flaps is the same way as the intake, and comes first.
        int flaps = flapPower;
        if (flaps > power) power = flaps;
        motor.move(power);
        pros::delay(10);
    }
}

void initClaw() {
    motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    motor.tare_position();  // where the flaps are now is angle 0 (toggle.hpp)
    pros::Task task(loop, "Claw");
}

void clawGrab() {
    closed = true;
    Mode m = mode;
    if (m != Mode::Intake && m != Mode::Gripping) setMode(Mode::Intake);
}

void clawRelease() {
    armed = false;
    closed = false;
    Mode m = mode;
    if (m != Mode::Opening && m != Mode::OpenHold) setMode(Mode::Opening);
}

void clawRest() {
    if (mode == Mode::Intake) {
        closed = false;
        setMode(Mode::Rest);
    }
}

bool clawClosed() { return closed; }

void autograbArm(bool on) {
    nearRadius = 0;
    liftAfter = -1;
    if (on) how = 0;
    armed = on;
}

void autograbArmNear(double x, double y, double radius_in, double lift_after) {
    liftAfter = lift_after;
    nearX = x;
    nearY = y;
    nearRadius = radius_in;
    how = 0;
    armed = true;
}

char autograbHow() { return how; }
unsigned autograbWhenMs() { return whenMs; }

bool autograbWait(int timeout_ms) {
    std::uint32_t start = pros::millis();
    while (armed && pros::millis() - start < static_cast<std::uint32_t>(timeout_ms)) {
        pros::delay(10);
    }
    armed = false;
    return how != 0;
}

// ---- The toggle flaps (toggle.hpp): the same motor ---------------------------

double flapAngle() {
    double motorDegrees = motor.get_position();
    if (!std::isfinite(motorDegrees)) return NAN;  // PROS_ERR_F is infinity
    return motorDegrees / RATCHET_TURNS_PER_FLAP_TURN;
}

void spinFlaps(int power) { flapPower = power; }
