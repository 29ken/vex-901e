#include "toggle.hpp"
#include "runlog.hpp"
#include "main.h"
#include "config.hpp"
#include <atomic>
#include <cmath>
#include <cstdio>

// Made in initToggle(), only if RATCHET_MOTOR is set (see toggle.hpp).
static pros::Motor* motor = nullptr;

static std::atomic<bool> flipping{false};
static pros::Mutex flipMutex;  // one flip at a time
static std::atomic<bool> byHand{false};  // R2 is turning the flapper (toggleManual())

void initToggle() {
#ifndef RW_SIM_PROS
    if (RATCHET_MOTOR) {
        pros::MotorGearset cartridge = RATCHET_MOTOR_RPM == 100 ? pros::MotorGearset::red
                                     : RATCHET_MOTOR_RPM == 600 ? pros::MotorGearset::blue
                                     : pros::MotorGearset::green;
        motor = new pros::Motor(RATCHET_MOTOR, cartridge, pros::MotorUnits::degrees);
        motor->set_brake_mode(pros::E_MOTOR_BRAKE_COAST);  // the lift drags it when it lowers
        motor->tare_position();  // where the flapper is now is its rest angle (toggle.hpp)
    }
#endif
}

// Flapper, degrees turned since the program started, from the ratchet motor's
// encoder. + is the way a flip turns it (the motor runs in reverse to flip);
// the lift lowering turns it the other way. Keeps counting past 360.
static bool flapperTurned(double& degrees) {
    double motorDegrees = motor->get_position();
    if (!std::isfinite(motorDegrees)) return false;  // PROS_ERR_F
    degrees = -motorDegrees / RATCHET_TURNS_PER_FLAP_TURN;
    return true;
}

// How far the flapper is past the last rest angle, 0 to TOGGLE_FLAP_SPACING.
// The rest angles are every TOGGLE_FLAP_SPACING from where it started.
static double pastRest(double turned) {
    double past = std::fmod(turned, TOGGLE_FLAP_SPACING);
    return past < 0 ? past + TOGGLE_FLAP_SPACING : past;
}

static void stopFlapper() {
    motor->set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    motor->move(0);
    pros::delay(80);
    motor->set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
}

// Runs the ratchet motor in reverse (flapper only) to a rest angle at least
// minTravel degrees on. False if the motor isn't wired or the flapper didn't
// get there in time.
static bool turnFlapper(double minTravel) {
    if (!motor) {
        pros::delay(TOGGLE_FLIP_MS);
        return false;
    }
    flipping = true;
    motor->move(-TOGGLE_FLIP_POWER);
    bool ok = false;
    double start;
    if (!flapperTurned(start)) {
        // The encoder can't be read: by time.
        pros::delay(TOGGLE_FLIP_MS);
        ok = true;
    } else {
        double goal = TOGGLE_FLAP_SPACING - pastRest(start);  // degrees to turn in all: to the next rest angle
        while (goal < minTravel - TOGGLE_PARK_TOLERANCE) goal += TOGGLE_FLAP_SPACING;
        // Capped for testing (TEST_VOLTAGE_MV), the flapper turns slower: allow for it.
        const std::uint32_t timeout = static_cast<std::uint32_t>(
            TOGGLE_FLIP_TIMEOUT_MS * (TEST_VOLTAGE_MV ? 12000.0 / TEST_VOLTAGE_MV : 1.0));
        std::uint32_t began = pros::millis();
        while (pros::millis() - began < timeout) {
            double now;
            if (!flapperTurned(now)) break;
            if (now - start >= goal - TOGGLE_STOP_EARLY) {
                ok = true;
                break;
            }
            pros::delay(5);
        }
        if (!ok) say("Toggle: the flapper didn't get round in %u ms (jammed, or the motor's encoder isn't counting)\n", static_cast<unsigned>(timeout));
    }
    stopFlapper();
    flipping = false;
    return ok;
}

bool flipToggle() {
    flipMutex.take();
    bool done = false;
    if (!motor) {
        say("Toggle: ratchet motor not wired yet, waiting %d ms instead\n", TOGGLE_FLIP_MS);
        pros::delay(TOGGLE_FLIP_MS);
    } else {
        done = turnFlapper(TOGGLE_FLAP_SPACING);
    }
    flipMutex.give();
    return done;
}

static void asyncFlip(void*) {
    flipToggle();
}

void toggleManual(bool held) {
    if (!motor || flipping) return;
    if (held) {
        byHand = true;
        motor->move(-TOGGLE_FLIP_POWER);
    } else if (byHand) {
        motor->move(0);  // coasts, like the rest of the time: the lift drags it when it lowers
        byHand = false;
    }
}

void flipToggleAsync() {
    if (flipping || byHand) return;
    pros::Task task(asyncFlip, nullptr, "Toggle flip");
}

void parkToggle() {
    if (!motor) return;
    double turned;
    if (!flapperTurned(turned)) return;
    double off = std::fabs(std::remainder(turned, TOGGLE_FLAP_SPACING));
    if (off <= TOGGLE_PARK_TOLERANCE) return;  // already parked
    flipMutex.take();
    turnFlapper(0);
    flipMutex.give();
}

void ratchetWithLift(int liftPower) {
    if (!motor || flipping || byHand) return;
    // Coasting at 0 lets the lift drag the axle when it lowers.
    motor->move(RATCHET_ASSIST && liftPower > 0 ? liftPower : 0);
}

ToggleStatus toggleStatus() {
    ToggleStatus s{motor != nullptr, 0, flipping.load()};
    double turned;
    if (motor && flapperTurned(turned)) {
        s.angle = std::fmod(turned, 360);
        if (s.angle < 0) s.angle += 360;
    }
    return s;
}
