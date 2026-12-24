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
static std::atomic<bool> dropPendingLift{false};  // autograbArm(): a lift still waiting for the grip is no longer wanted
static std::atomic<char> how{0};
static std::atomic<std::uint32_t> whenMs{0};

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

// Intake: stopped on a piece that is right in: the current is up and the rollers have all but stopped turning.
// Dragging a piece in, the current is up too, but the rollers still turn.
static bool stalledOnPiece() {
    if (!currentSpike()) return false;
    double rpm = motor.get_actual_velocity();
    return std::isfinite(rpm) && std::fabs(rpm) < CLAW_SQUEEZE_RPM;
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
    int stalledFor = 0;             // ms the intake has been stopped on a piece
    double liftWhenGripped = -1;    // an armed grab's lift height, waiting for the grip
    std::uint32_t liftBy = 0;
    while (true) {
        // The auton has taken the grab back (autograbArm()) and sets the lift itself from here on. Left pending,
        // this lift came 0.1 to 0.3 s later and undid the scoring height the auton had asked for meanwhile: the
        // lift stopped 70 degrees under it and the robot stood at the goal for 1.5 s (3D sim, Solo AWP, every run).
        if (dropPendingLift.exchange(false)) liftWhenGripped = -1;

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
            liftWhenGripped = up;
            liftBy = pros::millis() + CLAW_LIFT_WAIT_MS;
        }

        // The lift an armed grab asked for: once the rollers have the piece right in (lifted sooner, it hangs low
        // in the claw), or after CLAW_LIFT_WAIT_MS anyway
        if (liftWhenGripped >= 0 && (mode == Mode::Gripping || pros::millis() >= liftBy)) {
            liftTo(liftWhenGripped);
            liftWhenGripped = -1;
        }

        int power = 0;
        switch (mode.load()) {
            case Mode::Rest:
                break;
            case Mode::Intake:
                power = 127;
                stalledFor = stalledOnPiece() ? stalledFor + 10 : 0;
                if (stalledFor >= CLAW_STALLED_MS) {
                    stalledFor = 0;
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
                if (pros::millis() >= pullUntil) setMode(stalledOnPiece() ? Mode::Gripping : Mode::Intake);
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
    // Already pulling: only the time changes. A fresh start here would make the stall check ignore the current
    // for CLAW_SPIKE_IGNORE_MS again with the motor long since running (0.15 s lost at every wall stack).
    if (mode != Mode::Pull) setMode(Mode::Pull);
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
bool clawSqueezing() {
    Mode m = mode;
    if (m == Mode::Gripping) return true;
    return (m == Mode::Intake || m == Mode::Pull) && stalledOnPiece();
}

void autograbArm(bool on) {
    nearRadius = 0;
    liftAfter = -1;
    dropPendingLift = true;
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
