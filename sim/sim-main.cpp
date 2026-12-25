// RW-Template simulator: runs your autonomous routines on a simulated robot and field and
// writes an HTML replay. Run it with: sh sim/run-sim.sh "Auton Name"   (see the docs)
#ifdef RW_SIM_PROS
// A PROS project (sim/run-sim.sh builds it with the stand-in PROS API in sim/pros/pros-sim.h)
#include "main.h"
#include "rw/api.h"
#else
#include "vex.h"
#include "motor-control.h"
#include "../custom/include/user.h"
#endif
#include "sim-engine.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifndef RW_SIM_PROS
// Normally defined in src/vexcode/main.cpp, which the simulator replaces
vex::competition Competition;
#endif

// Auton selector internals (sim/rw/auton-selector.cpp)
extern const char* auton_names[];
extern int auton_count;
extern int selected_auton;

// The motors from useHolonomicDrive() and useHDrive() (src/vexcode/hardware.cpp, or rw/hardware.cpp on PROS), or nullptr
#ifdef RW_SIM_PROS
pros::Motor* holonomicMotor(int index);
pros::Motor* hDriveMotor();
#else
vex::motor* holonomicMotor(int index);
vex::motor* hDriveMotor();
#endif

namespace {

// How the robot's code starts. PROS runs initialize() and autonomous() in src/main.cpp; on VEXcode,
// src/vexcode/main.cpp calls runPreAutonomous() and runAutonomous() in custom/src/user.cpp
#ifdef RW_SIM_PROS
const char* auton_function = "autonomous";
void startRobot() { initialize(); }
void runAuton() { autonomous(); }
void waitMsec(int msec) { pros::delay(msec); }
#else
const char* auton_function = "runAutonomous";
void startRobot() { runPreAutonomous(); }
void runAuton() { runAutonomous(); }
void waitMsec(int msec) { vex::wait(msec, vex::msec); }
#endif

struct Options {
  std::string auton;
  std::string profile = "sim/robot-profile.txt";
  bool use_profile = true;
  std::string viewer = "sim/viewer.html";
  std::string output;
  rwsim::WorldSetup world;
  double robot_size = 15;
  double frame_front = 0, frame_back = 0, frame_half = 0;
  bool wall_stick = false;
  double u_half = 0, u_back = 0, u_seat = 0;
  bool list = false;
  bool ports = false;
};

void usage() {
  std::printf(
    "Usage: sh sim/run-sim.sh [auton name] [options]\n"
    "  --list                 List the autons added with addAuton()\n"
    "  --start X,Y,HEADING    Where the robot starts (field-centered inches, compass degrees)\n"
    "  --time SECONDS         Stop after this long (default 15, use 60 for skills)\n"
    "  --ideal                No wheel slip, IMU error, or sensor noise\n"
    "  --walls                Empty field (no Override goals, loaders, or stacks)\n"
    "  --size INCHES          Robot size for wall collisions (default 15)\n"
    "  --frame F,B,W          Frame as a rectangle for wall collisions instead: front, back, half width\n"
    "  --wall slide|stick     With --frame: a corner on a wall slides along it (default) or stays put\n"
    "  --goal-seat H,B,S      With --frame: goals are solid to a front U-opening (inner half width H,\n"
    "                         arms from B ahead of the centre to the frame's front); a goal in the U\n"
    "                         slides the robot sideways to centre on it and stops it S from the centre\n"
    "  --seed N               Random seed for slip and noise\n"
    "  --profile FILE         Robot profile from fit-profile (default sim/robot-profile.txt if it exists)\n"
    "  --no-profile           Ignore the robot profile and use the default robot\n"
    "  --out FILE             Where to write the replay\n");
}

bool parseStart(const char* text, rwsim::WorldSetup& world) {
  return std::sscanf(text, "%lf,%lf,%lf", &world.start_x, &world.start_y, &world.start_heading_deg) == 3;
}

Options parse(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];
    auto next = [&](const char* name) -> const char* {
      if (i + 1 >= argc) { std::fprintf(stderr, "%s needs a value\n", name); std::exit(1); }
      return argv[++i];
    };
    if (arg == "--list") opt.list = true;
    else if (arg == "--ports") opt.ports = true;
    else if (arg == "--start") { if (!parseStart(next("--start"), opt.world)) { std::fprintf(stderr, "--start needs X,Y,HEADING\n"); std::exit(1); } }
    else if (arg == "--time") opt.world.time_limit_s = std::atof(next("--time"));
    else if (arg == "--ideal") opt.world.realistic = false;
    else if (arg == "--walls") opt.world.override_field = false;
    else if (arg == "--size") opt.robot_size = std::atof(next("--size"));
    else if (arg == "--wall") opt.wall_stick = !std::strcmp(next("--wall"), "stick");
    else if (arg == "--frame") {
      if (std::sscanf(next("--frame"), "%lf,%lf,%lf", &opt.frame_front, &opt.frame_back, &opt.frame_half) != 3) {
        std::fprintf(stderr, "--frame wants front,back,half width\n");
        std::exit(2);
      }
    }
    else if (arg == "--goal-seat") {
      if (std::sscanf(next("--goal-seat"), "%lf,%lf,%lf", &opt.u_half, &opt.u_back, &opt.u_seat) != 3) {
        std::fprintf(stderr, "--goal-seat wants the U's inner half width, where its arms start, and the seated goal's distance ahead\n");
        std::exit(2);
      }
    }
    else if (arg == "--seed") opt.world.seed = (unsigned)std::atoi(next("--seed"));
    else if (arg == "--out") opt.output = next("--out");
    else if (arg == "--profile") opt.profile = next("--profile");
    else if (arg == "--no-profile") opt.use_profile = false;
    else if (arg == "--viewer") opt.viewer = next("--viewer");
    else if (arg == "--help" || arg == "-h") { usage(); std::exit(0); }
    else if (!arg.empty() && arg[0] == '-') { std::fprintf(stderr, "Unknown option %s\n", arg.c_str()); usage(); std::exit(1); }
    else opt.auton = arg;
  }
  return opt;
}

std::string fileName(const std::string& name) {
  std::string out;
  for (char c : name) out += (std::isalnum((unsigned char)c) ? c : '-');
  return out.empty() ? "auton" : out;
}

}  // namespace

int main(int argc, char** argv) {
  Options opt = parse(argc, argv);
  rwsim::adoptMainThread();

  // The simulated robot comes from src/rw-config.cpp
  rwsim::RobotSetup robot;
  robot.left_ports = left_chassis.simPorts();
  robot.right_ports = right_chassis.simPorts();
  robot.track_width_in = distance_between_wheels;
  robot.inches_per_motor_rev = wheel_distance_in;
  robot.robot_size_in = opt.robot_size;
  robot.frame_front_in = opt.frame_front;
  robot.frame_back_in = opt.frame_back;
  robot.frame_half_width_in = opt.frame_half;
  robot.wall_stick = opt.wall_stick;
  robot.u_half_in = opt.u_half;
  robot.u_back_in = opt.u_back;
  robot.u_seat_in = opt.u_seat;
  if (using_horizontal_tracker) {
    robot.horizontal_tracker_port = horizontal_tracker.index();
    robot.horizontal_offset_in = horizontal_tracker_dist_from_center;
    robot.horizontal_diameter_in = horizontal_tracker_diameter;
  }
  if (using_vertical_tracker) {
    robot.vertical_tracker_port = vertical_tracker.index();
    robot.vertical_offset_in = vertical_tracker_dist_from_center;
    robot.vertical_diameter_in = vertical_tracker_diameter;
  }
  robot.distance_sensors = {
    {front_sensor.index(), front_sensor_offsetX, front_sensor_offsetY, 0},
    {right_sensor.index(), right_sensor_offsetX, right_sensor_offsetY, 90},
    {back_sensor.index(), back_sensor_offsetX, back_sensor_offsetY, 180},
    {left_sensor.index(), left_sensor_offsetX, left_sensor_offsetY, 270},
  };

  // A fitted robot profile, if there is one (otherwise a typical drive for these motors and wheels)
  bool from_profile = opt.use_profile && rwsim::loadDriveModel(opt.profile.c_str(), robot.drive);
  robot.drive_from_profile = from_profile;

  rwsim::BeliefSource belief;
  belief.x = &x_pos;
  belief.y = &y_pos;
  belief.heading = getInertialHeading;
  belief.motion_running = &motion_running;
  belief.mcl_running = &mcl_running;
  belief.mcl_x = &mcl_x;
  belief.mcl_y = &mcl_y;
  rwsim::setup(robot, opt.world, belief);

  // Pre-autonomous: initialize() calibrates the IMU and starts odometry (initDrive()) and fills RW's auton list
  // (registerSimAutons())
  startRobot();

  // A holonomic drive or H-drive, if initialize() set one up
  std::string drive_type = "tank drive";
  double strafe_ratio = (strafe_distance_in > 0 ? strafe_distance_in : wheel_distance_in) / wheel_distance_in;
  if (holonomicMotor(0)) {
    std::vector<int32_t> corners;
    for (int i = 0; i < 4; i++) corners.push_back(holonomicMotor(i)->index());
    rwsim::useHolonomicDrive(corners, strafe_ratio);
    drive_type = "holonomic drive";
  }
  if (hDriveMotor()) {
    rwsim::useStrafeWheel(hDriveMotor()->index(), strafe_ratio);
    drive_type = "H-drive";
  }

#ifdef RW_SIM_PROS
  // --ports: what the code says about the robot, for sim3d/tools/wire.py (in the 3D simulator's repo)
  if (opt.ports) {
    std::printf("PORTS {\"motors\":[");
    bool first = true;
    for (auto& e : rwsim::motorsMade()) {
      std::printf("%s{\"port\":%d,\"reversed\":%s,\"rpm\":%.0f}", first ? "" : ",", (int)e.first + 1, e.second.reversed ? "true" : "false", e.second.rpm);
      first = false;
    }
    auto list = [](const char* name, const std::vector<int32_t>& ports) {
      std::printf("],\"%s\":[", name);
      for (size_t i = 0; i < ports.size(); i++) std::printf("%s%d", i ? "," : "", (int)ports[i] + 1);
    };
    list("left", robot.left_ports);
    list("right", robot.right_ports);
    std::printf("],\"sensors\":[");
    for (size_t i = 0; i < robot.distance_sensors.size(); i++) {
      const rwsim::DistanceMount& s = robot.distance_sensors[i];
      std::printf("%s{\"port\":%d,\"x\":%.3f,\"y\":%.3f,\"angle\":%.0f}", i ? "," : "", (int)s.port + 1, s.x, s.y, s.angle_deg);
    }
    std::printf("],\"track\":%.4f,\"inches_per_turn\":%.5f,\"autons\":[", robot.track_width_in, robot.inches_per_motor_rev);
    for (int i = 0; i < auton_count; i++) {
      std::printf("%s\"", i ? "," : "");
      for (const char* c = auton_names[i]; *c; c++) std::printf(*c == '"' || *c == '\\' ? "\\%c" : "%c", *c);
      std::printf("\"");
    }
    std::printf("]}\n");
    std::fflush(stdout);
    std::_Exit(0);
  }
#endif

  if (opt.list || (auton_count == 0 && !opt.auton.empty())) {
    if (auton_count == 0) std::printf("No autons were added with addAuton(), so %s() decides what runs.\n", auton_function);
    for (int i = 0; i < auton_count; i++) std::printf("  %s\n", auton_names[i]);
    std::fflush(stdout);
    std::_Exit(opt.list ? 0 : 1);
  }

  // Pick the routine like tapping it on the selector
  std::string name = opt.auton;
  if (auton_count > 0) {
    if (!name.empty()) {
      int found = -1;
      for (int i = 0; i < auton_count; i++) if (name == auton_names[i]) found = i;
      if (found < 0) {
        std::fprintf(stderr, "No auton named \"%s\". Added autons:\n", name.c_str());
        for (int i = 0; i < auton_count; i++) std::fprintf(stderr, "  %s\n", auton_names[i]);
        std::_Exit(1);
      }
      selected_auton = found;
    }
    name = auton_names[selected_auton];
  } else if (name.empty()) {
    name = auton_function;
  }

  std::string output = opt.output.empty() ? "sim/out/" + fileName(name) + ".html" : opt.output;
  std::printf("Simulating \"%s\" from x %.1f, y %.1f, heading %.1f (%s, %s field, %.0f s limit)\n", name.c_str(),
              opt.world.start_x, opt.world.start_y, opt.world.start_heading_deg,
              opt.world.realistic ? "realistic" : "ideal", opt.world.override_field ? "Override" : "empty",
              opt.world.time_limit_s);
  std::printf("Robot: %s, %s\n", drive_type.c_str(), from_profile ? ("fitted profile " + opt.profile).c_str() : "default drive (no robot profile)");
  std::fflush(stdout);

  rwsim::startRecording(name, opt.viewer, output);
  rwsim::setCompetition(true, true);
  runAuton();
  // Keep watching a moment so the replay shows the robot settle
  waitMsec(1000);
  rwsim::finishRun("auton finished");
}
