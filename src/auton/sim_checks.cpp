// Simulator only: this whole file is empty on the robot. sh sim/run-sim.sh
// builds with RW_SIM_PROS and runs autons by name, e.g.
//   sh sim/run-sim.sh "Red Left 3" --start -62.61,-6,90
//   sh sim/run-sim.sh "Check: resets" --start -46,-46,180
// --start is where the simulated robot really is. Give the auton's own
// setPose(), or the simulator treats the auton's coordinates as relative and
// the walls won't be where it thinks. The replay is written to sim/out/.
#ifdef RW_SIM_PROS
#include "autons.hpp"
#include "drivetrain.hpp"
#include "claw.hpp"
#include "resets.hpp"
#include <cstdio>
#include <cstdlib>

static void printPose(const char* when) {
    std::printf("%-28s x %6.2f  y %6.2f  heading %6.1f\n", when, x_pos, y_pos, getInertialHeading());
}

// Run with --start -46,-46,180. The code is told it's 2 in off in X and Y, as
// if odometry had drifted, and the resets should pull it back to -46, -46.
static void checkResets() {
    setPose(-44, -48, 180);
    printPose("start (2 in off on purpose)");

    resetFrom({ResetSensor::Front, ResetSensor::Right});  // facing the -y wall, right side to the -x wall
    printPose("after front + right");

    turnToAngle(270, 1500);  // face the -x wall
    resetFrom({ResetSensor::Front, ResetSensor::Left});
    printPose("after turning, front + left");

    turnToAngle(250, 1500);  // 20 degrees off square: should be refused
    resetFrom(ResetSensor::Front);

    turnToAngle(270, 1500);
    clawGrab();  // with the claw closed the front sensor isn't trusted
    resetFrom(ResetSensor::Front);
    clawRelease();
    printPose("end (should be -46, -46)");
}

void registerSimAutons() {
    // RW's list holds 12 and finds autons by name: with the route lab added
    // (it goes first so it always fits), the last one is left out.
    if (std::getenv("ROUTE_SCRIPT")) addAuton("Lab", labRoute);
    // Leaves out "None" (index 0).
    for (int i = 1; i < autonCount; i++) addAuton(autons[i].name, autons[i].run);
    addAuton("Check: resets", checkResets);
}
#endif
