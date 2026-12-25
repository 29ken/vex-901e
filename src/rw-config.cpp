#include "rw-config.h"
#include "config.hpp"

// ============================================================================
// DEVICES
// RW uses the devices below by name (see rw/devices.h), so keep the names and set the ports.
// Declare your own devices in include/rw-config.h too, so other files can use them.
// ============================================================================

pros::Controller controller_1(pros::E_CONTROLLER_MASTER);

// Drive motors: negative port = reversed. Left 11/12/13, right 17/18/19 (the
// right side reversed). If any of them are 5.5W motors, list an 11W one first
// in each group so RW reads the drive encoders from the right gearing.

pros::MotorGroup left_chassis({11, 12, 13}, pros::MotorGearset::blue);
pros::MotorGroup right_chassis({-18,-19,-17}, pros::MotorGearset::blue);

pros::Imu inertial_sensor(14);

// Tracking wheels: the odom pods are off the robot. RW's library
// (firmware/RW-Template.a) won't build without these names, so they stay, but
// using_*_tracker below are false and nothing reads ports 6 and 7.
pros::Rotation horizontal_tracker(7);
pros::Rotation vertical_tracker(6);

// Distance reset sensors (give unused ones any free port)
// The MCL reads the left, right and back ones (src/sub/mcl.cpp). The front one
// looks out through the window in the claw's backstop: only the run log reads it.
pros::Distance front_sensor(21);  // TODO: 21 is only a free port. Put the port it is really plugged into
pros::Distance left_sensor(2);
pros::Distance right_sensor(8);
pros::Distance back_sensor(20);

// ============================================================================
// USER-CONFIGURABLE PARAMETERS (CHANGE BEFORE USING THIS TEMPLATE)
// ============================================================================

// Distance between the middles of the left and right wheels of the drive (in inches)
// (mecanum: plus the distance between the front and back wheels, see the docs: Guide > Drive Types)
// V4 CAD: the omni wheels' centers are at +-4.98 in.
double distance_between_wheels = 9.96;

// motor to wheel gear ratio * wheel diameter (in inches) * pi
double wheel_distance_in = 2.067 * M_PI;

// PID Constants for movement
// distance_* : Linear PID for straight driving
// turn_*     : PID for turning in place
// heading_correction_* : PID for heading correction during linear movement
double distance_kp = 1.1, distance_ki = 0.1, distance_kd = 7;
double turn_kp = 0.3, turn_ki = 0, turn_kd = 2.5;
double heading_correction_kp = 0.6, heading_correction_ki = 0, heading_correction_kd = 4;

// Tracking wheels: none (the odom pods are off the robot), so odometry uses the
// drive motors' encoders and wheel_distance_in, with the IMU for heading.
bool using_horizontal_tracker = false;
bool using_vertical_tracker = false;

// Unused (no tracking wheels), but RW's library needs the names.
double horizontal_tracker_dist_from_center = 0.0;
double vertical_tracker_dist_from_center = 0.0;
double horizontal_tracker_diameter = 2.125;
double vertical_tracker_diameter = 2.125;

// Distance Reset setup
// If you are not using all four distance sensors, just set the unused ones to 0
// Our MCL (src/sub/mcl.cpp) uses the left, right and back offsets below
// Add your sensor offsets here (where the sensor's face is, relative to the robot's center)
// If a sensor is dead-center but 6.5" forward relative to the robot's center:
// double front_sensor_offsetX = 0.0;
// double front_sensor_offsetY = 6.5;
// For the X offset, a negative value indicates that the sensor is located on the left side of the robot, while a positive value indicates that it is on the right side.

// From the V4 CAD ("V4 Distance Sensors", 2026-12-19): from the robot's centre
// (the middle of the four drive wheels, the point RW's odometry tracks) to the
// middle of each sensor's face.
// X: + is right, seen from behind the robot, looking toward the claw. Y: + is
// toward the claw end, - toward the toggle end.
// Heights off the floor: front 3.70", left and right 4.20", back 7.95".
double front_sensor_offsetX = 0.0;
double front_sensor_offsetY = 4.75;

double left_sensor_offsetX = -3.96;
double left_sensor_offsetY = -0.25;

double right_sensor_offsetX = 3.96;
double right_sensor_offsetY = -0.25;

double back_sensor_offsetX = -2.50;  // left of the centre. In the CAD, the robot's left is +x
double back_sensor_offsetY = -1.91;

// ============================================================================
// ADVANCED TUNING (OPTIONAL)
// ============================================================================

bool heading_correction = true; // Use heading correction when the bot is stationary

// Set to true for more accuracy and smoothness, false for more speed
bool dir_change_start = true;   // Less accel/decel due to expecting direction change at start of movement
bool dir_change_end = true;     // Less accel/decel due to expecting direction change at end of movement

double min_output = 10; // Minimum output voltage to motors while chaining movements

// Maximum allowed change in voltage output per 10 msec during movement
double max_slew_accel_fwd = 24;
double max_slew_decel_fwd = 24;
double max_slew_accel_rev = 24;
double max_slew_decel_rev = 24;

// Prevents too much slipping during boomerang movements
// Decrease if there is too much drifting and inconsistency during boomerang
// Increase for more speed during boomerang
double chase_power = 2;

// ============================================================================
// NEWER SETTINGS (OPTIONAL)
// Every setting here works at its default. Change one only when you use the feature it's for.
// ============================================================================

// Multiplies the IMU heading. Many V5 IMUs read a little off over full turns (e.g. 357 for 360).
// Find yours with Cal turn in the controller's menu (it prints the number), 1.0 = no correction
double imu_scale = 1.0005;

// End a motion early once the robot has been stuck (not moving or turning) for this long, in msec.
// Saves time if the robot gets caught on something. 0 = off.
// Leave it off for moves meant to push into something until they time out. 350 or more avoids false exits.
double stall_exit_msec = 0;

// Distance resets: skip readings where the beam hits the wall at a steeper angle than this (degrees).
// The sensor's beam is a cone about 12 degrees wide on each side, so steep readings get less exact
double distance_reset_max_angle = 30;
// Distance resets: skip readings that would move the position more than this (inches, 0 = off).
// 6-10 helps ignore other robots and game elements in front of the wall
double distance_reset_max_jump = 6;
// Distance resets: skip readings that hit the wall this close to a corner (inches, 0 = off).
// For Override, about 18 keeps the corner loaders out of the readings
double distance_reset_corner_margin = 18;

// MCL (startMcl(), which nothing calls yet): particle count (more = smoother but slower, up to 1000),
// longest distance reading it trusts (inches), and how far behind the distance sensor readings are (msec).
// If the position lags while driving toward or away from a wall, adjust the delay.
// (RW's selector screen would show how long each MCL update takes; this project runs neither it nor startMcl().)
int mcl_particles = 200;
double mcl_max_range = 60;
double distance_sensor_delay_msec = 40;

// Leave at 1.0. Our MCL (src/sub/mcl.cpp) multiplies every distance reading by this and by that sensor's own
// scale (SCALE_RIGHT / SCALE_BACK / SCALE_LEFT in include/mcl.hpp, found on the brain's Distance page), so a
// correction here too would be counted twice. RW's own resets and MCL would use it as well; nothing calls them.
double distance_sensor_scale = 1.0;

// Motion profiles and path following (driveProfiled, turnProfiled, followPath, followPathRamsete).
// These use a model of your drive: drive_kS = volts to start moving, drive_kV = volts per in/s,
// drive_kA = volts per in/s^2. Leave kV and kA at 0 to estimate them from drive_motor_rpm and
// wheel_distance_in, or measure all three with measureDriveFeedforward()
double drive_kS = 0.5;
double drive_kV = 0;
double drive_kA = 0;
double drive_motor_rpm = 600;          // the 11W motors' blue cartridge. Not 450: wheel_distance_in already has the 36:48
double profile_max_speed = 0;          // Top speed (in/s, 0 = 80% of the drive's top speed)
double profile_max_accel = 150;        // Speed up / slow down rate (in/s^2): lower if the wheels slip
double profile_turn_speed = 360;       // turnProfiled top speed (degrees/s)
double profile_turn_accel = 1200;      // turnProfiled acceleration (degrees/s^2)
double path_lookahead = 12;            // Pure pursuit lookahead (inches): bigger = smoother, smaller = tighter
// Slows down in curves so the robot doesn't slide (in/s^2). Under what the omni
// wheels hold sideways: past it the robot slides out of a curve, and nothing on
// the robot can see that (no sideways tracking wheel). 55 is under the 3D
// simulator's 0.2 g (77 in/s^2, not measured: TODO.md, section 2); at 120 every
// route slid about 4 in in its first bend. TODO: practice, with the sideways pull test.
double path_max_lateral_accel = 55;

// Driver control feel, used by driverTank(), driverArcade() and driverHolonomic()
double driver_curve = 0;     // 0 = linear, higher = finer control at low stick values (2-6 is typical)
double driver_deadband = 3;  // Stick values below this (percent) count as zero

// X-drives, mecanum drives and H-drives (see the docs: Guide > Drive Types): how far the robot moves
// sideways per revolution of a strafing motor (inches). 0 = the same as wheel_distance_in, right for an X-drive
double strafe_distance_in = 0;
