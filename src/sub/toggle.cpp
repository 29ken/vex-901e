#include "toggle.hpp"
#include "main.h"
#include "config.hpp"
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
