#include "tuner.hpp"
#include "config.hpp"
#include "rw-config.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>

// Moving a stick this far stops a calibration.
static constexpr int ABORT_STICK = 40;

std::atomic<TuneKind> tuning{TUNE_NONE};
std::atomic<float> calReading{0};
CalResult distCal;
CalResult turnCal;

static std::atomic<bool> stopRequested{false};
static std::atomic<bool> calConfirmed{false};

static bool shouldStop() {
    return stopRequested ||
           std::abs(controller_1.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) > ABORT_STICK ||
           std::abs(controller_1.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X)) > ABORT_STICK ||
           std::abs(controller_1.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X)) > ABORT_STICK;
}

static bool claim(TuneKind kind) {
    TuneKind idle = TUNE_NONE;
    if (!tuning.compare_exchange_strong(idle, kind)) return false;
    stopRequested = false;
    return true;
}

void cancelTune() {
    stopRequested = true;
}

// Coasts the drive so it can be pushed by hand, shows the live reading, and
// hands the final reading to finish() once confirmed.
template <typename Measure, typename Finish>
static void calibrate(TuneKind kind, CalResult& result, Measure measure, Finish finish) {
    if (!claim(kind)) return;
    calConfirmed = false;
    result.done = false;

    pros::Task task([&result, measure, finish] {
        pros::MotorBrake brake = left_chassis.get_brake_mode();
        left_chassis.set_brake_mode_all(pros::MotorBrake::coast);
        right_chassis.set_brake_mode_all(pros::MotorBrake::coast);

        calReading = 0;
        while (!calConfirmed && !shouldStop()) {
            calReading = measure();
            pros::delay(20);
        }
        float reading = std::fabs(measure());
        if (calConfirmed && reading > 1) {
            finish(reading);
            result.done = true;
        }

        left_chassis.set_brake_mode_all(brake);
        right_chassis.set_brake_mode_all(brake);
        tuning = TUNE_NONE;
    });
}

void startDistCal() {
    double startX = x_pos;
    double startY = y_pos;

    calibrate(TUNE_CAL_DIST, distCal,
              [startX, startY] {
                  return static_cast<float>(std::hypot(x_pos - startX, y_pos - startY));
              },
              [](float measured) {
                  // No tracking wheels: odom drives off the drive motors, so this tunes wheel_distance_in.
                  distCal.label = "WHEEL";
                  distCal.value = (wheel_distance_in / M_PI) * CAL_INCHES / measured;
                  std::printf("Dist cal: odom read %.2f in for %.0f in\n", measured, CAL_INCHES);
                  std::printf("  paste into rw-config.cpp: wheel_distance_in = %.4f;\n", distCal.value * M_PI);
              });
}

void startTurnCal() {
    double startAngle = getInertialHeading();

    calibrate(TUNE_CAL_TURN, turnCal,
              [startAngle] {
                  return static_cast<float>(getInertialHeading() - startAngle);
              },
              [](float measured) {
                  // RW's heading is the IMU's, already times imu_scale.
                  std::printf("Turn cal: the IMU read %.2f deg for 360\n", measured);
                  turnCal.label = "IMU";
                  turnCal.value = imu_scale * 360 / measured;
                  std::printf("  paste into rw-config.cpp: imu_scale = %.4f;\n", turnCal.value);
              });
}

void confirmCal() {
    calConfirmed = true;
}
