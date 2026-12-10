#pragma once
#include "api.h"
#include "config.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

extern pros::MotorGroup lift;

// Starts the lift's background task and calls wherever the lift is right now
// height 0. Call once from initialize(), with the lift all the way down.
void initLift();

// Hand control from L1/L2, + is up. Anything but 0 cancels a liftTo() move.
void liftManual(int power);

// For autons. liftTo() starts a move to a height (winch degrees above the
// bottom) and returns straight away, so the robot can drive while the lift
// moves; liftMoving() says whether it is still going. If neither lift motor's
// encoder can be read, liftTo() does nothing.
void liftTo(double height);
bool liftMoving();
// Brings the lift back down to 0 (where it was when the program started),
// by the lift motors' encoders. Returns straight away, like liftTo().
void liftHome();

struct LiftStatus {
    bool sensorOk;   // a lift motor's encoder can be read
    bool zeroed;
    double height;   // winch degrees above the bottom
};
LiftStatus liftStatus();

// Tuning, all in winch degrees (the lift motors' encoders: they drive the
// winch shaft directly, so a motor degree is a winch degree).
// Power per degree off target for liftTo() moves: full power until
// 127 / LIFT_KP_AUTON = 64 degrees from the target. Untested on the real lift:
// if it overshoots or bounces with a piece in the claw, lower this toward 0.5.
// TODO: practice
inline constexpr double LIFT_KP_AUTON = 2.0;
// Speed of the last stretch to a target. It has to beat the weight of the lift
// plus whatever it's carrying; if a move stops short, raise this.
inline constexpr int LIFT_MIN_POWER = 25;
inline constexpr std::uint32_t LIFT_MOVE_TIMEOUT_MS = 3000;

// The winch has no stop at the bottom: unwound too far, it winds the string
// the other way and lifts the lift back up. So nothing drives below this.
inline constexpr double LIFT_BOTTOM = 5;

// The top is a real hard stop. Pushing at near-full power but barely turning
// for this long means it's there; part power doesn't count, so a heavy load
// hanging still mid-air isn't mistaken for the top.
inline constexpr int LIFT_TOP_STALL_POWER = 100;
inline constexpr double LIFT_STALL_RPM = 5;
inline constexpr std::uint32_t LIFT_STALL_MS = 250;

// Near either end, slow down instead of slamming into it.
inline constexpr double LIFT_SLOW_ZONE = 60;
inline constexpr double LIFT_TOP_MARGIN = 15;     // stop this far under the learned top
inline constexpr int LIFT_SLOW_POWER = 100;

// Everything below is the lift's logic, kept apart from the motors so
// test/lift_check.cpp can run it against a simulated winch.

// Learns where the top is from the first full-power stall going up, then slows
// near it and stops just under it.
// ponytail: the first stall wins, so a snag on the way up becomes the top until
// the program restarts. Add a re-learn button if that bites.
struct LiftTop {
    bool learn = true;  // off while the motors are capped (TEST_VOLTAGE_MV), see initLift()
    bool found = false;
    double position = 0;
    std::uint32_t stalledSince = 0;

    int limit(int power, double raw, double rpm, std::uint32_t now) {
        if (power <= 0) {
            stalledSince = 0;
            return power;
        }
        if (found) {
            double left = position - raw;
            if (left <= LIFT_TOP_MARGIN) return 0;
            if (left < LIFT_SLOW_ZONE) return std::min(power, LIFT_SLOW_POWER);
            return power;
        }
        if (!learn || power < LIFT_TOP_STALL_POWER || std::fabs(rpm) > LIFT_STALL_RPM) {
            stalledSince = 0;
            return power;
        }
        if (!stalledSince) stalledSince = now;
        if (now - stalledSince >= LIFT_STALL_MS) {
            found = true;
            position = raw;
            return 0;  // stop grinding into the stop
        }
        return power;
    }
};

struct LiftControl {
    enum Mode { IDLE, MANUAL, TARGET };
    Mode mode = IDLE;
    bool zeroed = false;
    double zero = 0;    // raw encoder reading at the bottom
    double target = 0;  // height being driven to
    int approach = 1;   // +1 going up to the target, -1 coming down to it
    int manualPower = 0;
    double stoppedShort = 0;  // how far short the last move ran out of time
    std::uint32_t startTime = 0;
    LiftTop top;

    double height(double raw) const { return raw - zero; }

    void setZero(double raw) {
        zero = raw;
        zeroed = true;
    }

    void manual(int power) {
        manualPower = power;
        if (power) {
            mode = MANUAL;
        } else if (mode == MANUAL) {
            mode = IDLE;
        }
    }

    // Starts a move to a height. At or under LIFT_BOTTOM means the bottom,
    // and does nothing if the lift is already there.
    void goTo(double height_, double raw, std::uint32_t now) {
        if (!zeroed) return;
        if (height_ <= LIFT_BOTTOM) {
            if (height(raw) <= LIFT_BOTTOM) return;
            height_ = 0;
        }
        begin(TARGET, now);
        target = height_;
        approach = target > height(raw) ? 1 : -1;
    }

    // Returns the power to send. While the robot is disabled the motors ignore
    // commands (enabled is false), so a pending move just waits.
    int update(double raw, double rpm, bool enabled, std::uint32_t now) {
        if (!enabled) {
            top.stalledSince = 0;  // standing still on purpose isn't stalling at the top
            begin(mode, now);
            return 0;
        }
        switch (mode) {
            case IDLE:
                return 0;
            case MANUAL:
                return bottomLimit(top.limit(manualPower, raw, rpm, now), raw);
            case TARGET: {
                double error = target - height(raw);
                // Done once it reaches the target. The last stretch is at
                // LIFT_MIN_POWER, so it only coasts a degree or two past.
                if (error * approach <= 0) {
                    mode = IDLE;
                    return 0;
                }
                if (now - startTime > LIFT_MOVE_TIMEOUT_MS) {
                    stoppedShort = std::fabs(error);
                    mode = IDLE;
                    return 0;
                }
                double power = std::clamp(error * LIFT_KP_AUTON, -127.0, 127.0);
                if (std::fabs(power) < LIFT_MIN_POWER) power = std::copysign(LIFT_MIN_POWER, error);
                int out = bottomLimit(top.limit(static_cast<int>(power), raw, rpm, now), raw);
                if (out == 0) mode = IDLE;  // reached the top or the bottom limit first
                return out;
            }
        }
        return 0;
    }

  private:
    void begin(Mode m, std::uint32_t now) {
        mode = m;
        startTime = now;
    }

    // Never unwind the winch past the bottom; slow down on the way to it.
    int bottomLimit(int power, double raw) const {
        if (power >= 0 || !zeroed) return power;
        double h = height(raw);
        if (h <= LIFT_BOTTOM) return 0;
        if (h < LIFT_SLOW_ZONE) return std::max(power, -LIFT_SLOW_POWER);
        return power;
    }
};
