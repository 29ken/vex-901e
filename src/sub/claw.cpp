#include "claw.hpp"
#include "main.h"
#include "config.hpp"
#include "drivetrain.hpp"
#include "lift.hpp"
#include "runlog.hpp"
#include <atomic>
#include <cmath>
#include <cstdint>

static pros::Motor motor(CLAW_MOTOR,
                         CLAW_MOTOR_RPM == 100   ? pros::MotorGearset::red
                         : CLAW_MOTOR_RPM == 600 ? pros::MotorGearset::blue
                                                 : pros::MotorGearset::green,
                         pros::MotorUnits::degrees);

// What the claw is doing. The driver loop and the autons ask; the task below does it.
enum class Mode { Rest, Intake, Pull, Gripping, Opening, OpenHold };
static std::atomic<Mode> mode{Mode::Rest};
static std::atomic<std::uint32_t> modeSince{0};
static std::atomic<bool> closed{false};
static std::atomic<std::uint32_t> pullUntil{0};  // Pull: full power until then, gripping or not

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

// Intake: the motor's current has jumped, so it is squeezing something. Not
// counted just after it starts, when the current jumps too.
static bool currentSpike() {
    if (pros::millis() - modeSince < static_cast<std::uint32_t>(CLAW_SPIKE_IGNORE_MS)) return false;
    std::int32_t ma = motor.get_current_draw();
    return ma != PROS_ERR && ma > CLAW_SPIKE_MA;
}

// Opening: the motor has really stopped turning, for CLAW_STOPPED_MS in a row.
// A jump in current alone doesn't count, so a stiff spot on the way doesn't
// stop it short.
static bool stoppedTurning() {
    static std::uint32_t stillSince = 0;  // 0 = turning
    std::uint32_t now = pros::millis();
    double rpm = motor.get_actual_velocity();
    bool still = std::isfinite(rpm) && std::fabs(rpm) < CLAW_STOPPED_RPM &&
                 now - modeSince >= static_cast<std::uint32_t>(CLAW_SPIKE_IGNORE_MS);
    if (!still) {
        stillSince = 0;
        return false;
    }
    if (!stillSince) stillSince = now;
    return now - stillSince >= static_cast<std::uint32_t>(CLAW_STOPPED_MS);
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
                if (currentSpike()) {
                    setMode(Mode::Gripping);
                    say("Claw: gripped\n");
                    // Driver control only: an auton sets the lift itself right after a grab.
                    double at = liftPosition();
                    if (!pros::competition::is_autonomous() && std::isfinite(at)) liftTo(at + CLAW_GRIP_LIFT);
                }
                break;
            case Mode::Pull:
                power = 127;
                // Then the light hold if it is squeezing something, else back to an ordinary intake
                if (pros::millis() >= pullUntil) {
                    std::int32_t ma = motor.get_current_draw();
                    setMode(ma != PROS_ERR && ma > CLAW_SPIKE_MA ? Mode::Gripping : Mode::Intake);
                }
                break;
            case Mode::Gripping:
                power = CLAW_GRIP_POWER;
                break;
            case Mode::Opening:
                power = -127;
                if (stoppedTurning() || pros::millis() - modeSince > static_cast<std::uint32_t>(CLAW_OPEN_TIMEOUT_MS)) {
                    setMode(Mode::OpenHold);
                }
                break;
            case Mode::OpenHold:
                power = -CLAW_OPEN_HOLD_POWER;
                break;
        }
        motor.move(power);
        pros::delay(10);
    }
}

void initClaw() {
    motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    pros::Task task(loop, "Claw");
}

void clawGrab() {
    closed = true;
    Mode m = mode;
    if (m != Mode::Intake && m != Mode::Pull && m != Mode::Gripping) setMode(Mode::Intake);
}

void clawPullIn(int ms) {
    closed = true;
    pullUntil = pros::millis() + static_cast<std::uint32_t>(ms);
    setMode(Mode::Pull);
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
bool clawHasPiece() { return mode == Mode::Gripping; }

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
