#include "main.h"
#include "rw-config.h"
#include "drivetrain.hpp"
#include "autons.hpp"
#include "config.hpp"
#include "lift.hpp"
#include "tuner.hpp"
#include "screens.hpp"
#include "claw.hpp"
#include "mcl.hpp"
#include "toggle.hpp"

static pros::adi::Pneumatics defensePiston(DEFENSE_PISTON_PORT, false);  // the toggle defense's piston; false: its solenoid is off when the program starts

// Caps every motor at TEST_VOLTAGE_MV (config.hpp). At 0 it sets the full
// 12 V back, in case the motors kept a cap from an earlier test run.
static void limitMotorVoltage() {
#ifndef RW_SIM_PROS  // the simulator has no voltage limits
    const int mv = TEST_VOLTAGE_MV ? TEST_VOLTAGE_MV : 12000;
    left_chassis.set_voltage_limit_all(mv);
    right_chassis.set_voltage_limit_all(mv);
    lift.set_voltage_limit_all(mv);
    if (RATCHET_MOTOR) pros::c::motor_set_voltage_limit(RATCHET_MOTOR, mv);
    if (CLAW_MOTOR) pros::c::motor_set_voltage_limit(CLAW_MOTOR, mv);
#endif
}

void initialize() {
    limitMotorVoltage();
    initDrive();
    initLift();
    initClaw();
    initToggle();
    initMcl();
    startBrainScreen();
    startControllerScreen();
#ifdef RW_SIM_PROS
    registerSimAutons();  // so sh sim/run-sim.sh can pick autons by name
#endif
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    runAuton();
}


void opcontrol() {

    heading_correction = false; //possibly remove
    pros::Controller master(pros::E_CONTROLLER_MASTER);

    // The claw keeps whatever auton left it holding.
    bool l1Was = false;
    std::uint32_t l1Since = 0;

    applyDriverBrakes();

    while (true) {
        // 1. Drivetrain
        if (tuning == TUNE_NONE) {
            driveControl();
        }

        // 2. Cascade: R1 up, R2 down, while held.
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            liftManual(127);
        } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            liftManual(-127);
        } else {
            liftManual(0);
        }
        // Down arrow: the lift goes back down by itself, as far as LIFT_BOTTOM. R1 or R2 takes over again.
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            liftHome();
        }

        // 3. L1: the ratchet claw (include/claw.hpp).
        //  - Held: intake (clockwise). It grips when it has a piece, and the
        //    lift comes up a little. Letting go stops it; a gripped piece stays.
        //  - Clicked (let go within CLAW_CLICK_MS): the other way, opens the claw.
        bool l1 = master.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        if (l1 && !l1Was) {
            l1Since = pros::millis();
            clawGrab();
        } else if (!l1 && l1Was) {
            if (pros::millis() - l1Since < CLAW_CLICK_MS) {
                clawRelease();
            } else {
                clawRest();
            }
        }
        l1Was = l1;

        // 4. Toggle (include/toggle.hpp). L2: the flaps spin for as long as it is held.
        bool spin = master.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
        spinFlaps(spin ? 127 : 0);

        // 5. Toggle defense. B: its piston goes the other way on every press
        //    (out, then back in). The piston is double acting, so the solenoid
        //    pushes it both ways: on sends the air to one side, off to the other.
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            defensePiston.toggle();
        }

        pros::delay(10);  // inside da loop
    }
}
