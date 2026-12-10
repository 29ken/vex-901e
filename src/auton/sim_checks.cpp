// Simulator only: this whole file is empty on the robot. sh sim/run-sim.sh
// builds with RW_SIM_PROS and runs autons by name, e.g.
//   sh sim/run-sim.sh "Red Left 3" --start -62.61,-6,90
// --start is where the simulated robot really is. Give the auton's own
// setPose(), or the simulator treats the auton's coordinates as relative and
// the walls won't be where it thinks. The replay is written to sim/out/.
#ifdef RW_SIM_PROS
#include "autons.hpp"
#include "drivetrain.hpp"
#include <cstdlib>

void registerSimAutons() {
    // RW's list holds 12 and finds autons by name: with the route lab added
    // (it goes first so it always fits), the last one is left out.
    if (std::getenv("ROUTE_SCRIPT")) addAuton("Lab", labRoute);
    // Leaves out "None" (index 0).
    for (int i = 1; i < autonCount; i++) addAuton(autons[i].name, autons[i].run);
}
#endif
