#include "toggle.hpp"
#include "main.h"
#include "config.hpp"
#include "runlog.hpp"
#include <atomic>
#include <cmath>

static pros::Motor motor(RATCHET_MOTOR,
                         RATCHET_MOTOR_RPM == 100   ? pros::MotorGearset::red
                         : RATCHET_MOTOR_RPM == 600 ? pros::MotorGearset::blue
                                                    : pros::MotorGearset::green,
                         pros::MotorUnits::degrees);

void initToggle() {
    motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);  // the lift drags it when it lowers
    motor.tare_position();  // where the flaps are now is angle 0
}

double flapAngle() {
    double motorDegrees = motor.get_position();
    if (!std::isfinite(motorDegrees)) return NAN;  // PROS_ERR_F is infinity
    return -motorDegrees / RATCHET_TURNS_PER_FLAP_TURN;  // the motor runs in reverse to spin the flaps
}

// The one motor has two jobs. Spinning the flaps (reverse) comes first; when
// they aren't being spun it helps the lift up (forward), and otherwise coasts.
static std::atomic<int> flapPower{0}, liftHelp{0};
static void drive() { motor.move(flapPower ? -flapPower : liftHelp.load()); }

void spinFlaps(int power) {
    flapPower = power;
    drive();
}

void ratchetHelpLift(int liftPower) {
    liftHelp = liftPower > 0 ? liftPower : 0;
    drive();
}

// One flip of a toggle: spins the flaps on to their next rest angle. The rest
// angles are every FLAP_SPACING from where the flaps were when the program
// started (parked clear of everything), so a flip always ends parked again.
// The back flapper has a flap on each end of its arm, so half a turn brings
// the next flap round. TODO: practice. Does half a turn flip a toggle? The side
// flaps are single, so a side-on flip may need a full turn.
constexpr double FLAP_SPACING = 180;        // degrees between rest angles
constexpr double FLAP_PARK_TOLERANCE = 15;  // degrees: starting within this of a rest angle counts as parked
constexpr double FLAP_STOP_EARLY = 8;       // degrees: cuts the power this far before the rest angle; the flaps coast the rest
constexpr int FLIP_TIMEOUT_MS = 2000;       // gives up: jammed, or the motor's encoder isn't counting
constexpr int FLIP_MS = 500;                // a flip in the simulator, and with no encoder. TODO: time a real flip
void flipToggle() {
#ifdef RW_SIM_PROS
    // The 2D simulator has no flaps, so it waits; the 3D one turns them, so the code below runs as on the robot
    if (!rwsim::toggleFlipped()) {
        pros::delay(FLIP_MS);
        spinFlaps(0);
        return;
    }
#endif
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
}
