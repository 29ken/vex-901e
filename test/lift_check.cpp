// Runs the lift logic from lift.hpp against a simulated winch cascade. The
// lift motors' encoders count spool turns. Unwinding past the bottom winds the string back on
// the other way and raises the lift again, just like the real one, so the tests
// can check the code never does that. Run test/run_tests.sh.
#include "lift.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

struct Sim {
    double spool0 = -350;          // spool angle with the string fully unwound
    double travel = 1500;          // the top hard stop, in spool degrees above the bottom
    double spool = -350, w = 0;    // spool angle and speed (deg, deg/s)
    double gravity = 15;           // power it takes to hold the lift up
    bool enabled = true;
    std::uint32_t now = 1;
    double lowestSpool = 1e9;      // lowest spool angle seen, to catch over-unwinding
    LiftControl c;

    double raw() const { return spool; }
    double rpm() const { return w / 6; }
    double liftHeight() const { return std::fabs(spool - spool0); }  // what the lift really does

    void step() {
        int power = c.update(raw(), rpm(), enabled, now);
        if (!enabled) power = 0;
        if (power == 0) {
            w *= 0.5;  // hold brake
        } else {
            // Gravity always pulls the spool back toward fully unwound.
            double pull = spool > spool0 ? gravity : spool < spool0 ? -gravity : 0;
            w += 0.01 * (6 * (power - pull) - w) / 0.08;
        }
        spool += w * 0.01;
        if (liftHeight() >= travel) {  // top hard stop, either winding direction
            spool = spool0 + (spool > spool0 ? travel : -travel);
            w = 0;
        }
        lowestSpool = std::min(lowestSpool, spool);
        now += 10;
    }
    void run(int ms) {
        for (int t = 0; t < ms; t += 10) step();
    }
    double height() const { return c.height(raw()); }
    bool neverUnwoundPastBottom() const { return lowestSpool >= spool0 - 3; }
};

static constexpr double LAND_WITHIN = 10;  // a liftTo() move ends this close to its height

static Sim zeroedAtBottom() {
    Sim s;
    s.c.setZero(s.raw());  // what initLift() does at power-on
    return s;
}

static void lifttop_basics() {
    LiftTop top;
    assert(top.limit(127, 0, 0, 1000) == 127);        // from rest reads 0 rpm for a moment
    assert(top.limit(127, 5, 2, 1100) == 127);
    assert(top.limit(127, 40, 150, 1150) == 127);
    assert(top.limit(-127, 40, 0, 2000) == -127);     // going down never stalls the top
    assert(top.limit(60, 40, 0, 2100) == 60);         // part-power holds aren't a stall either
    assert(top.limit(60, 40, 0, 2600) == 60);
    assert(!top.found);
    assert(top.limit(127, 900, 1, 3000) == 127);
    assert(top.limit(127, 900, 1, 3000 + LIFT_STALL_MS) == 0);
    assert(top.found && top.position == 900);
    assert(top.limit(127, 100, 150, 5000) == 127);
    assert(top.limit(127, 900 - LIFT_SLOW_ZONE + 1, 150, 5010) == LIFT_SLOW_POWER);
    assert(top.limit(127, 900 - LIFT_TOP_MARGIN, 30, 5020) == 0);
    assert(top.limit(-127, 900, 0, 5040) == -127);
}

static void moves_and_the_bottom() {
    Sim s = zeroedAtBottom();

    // A move waits while the robot is disabled.
    s.enabled = false;
    s.c.goTo(300, s.raw(), s.now);
    s.run(1000);
    assert(s.liftHeight() == 0);
    s.enabled = true;
    s.run(3000);
    assert(s.c.mode == LiftControl::IDLE && std::fabs(s.height() - 300) <= LAND_WITHIN);
    std::printf("  to 300 -> %.1f (after waiting out disabled)\n", s.liftHeight());

    // Further up, and it stays there.
    for (double target : {600.0, 900.0}) {
        s.c.goTo(target, s.raw(), s.now);
        s.run(3000);
        assert(s.c.mode == LiftControl::IDLE);
        assert(std::fabs(s.liftHeight() - target) <= LAND_WITHIN);
        s.run(500);
        assert(std::fabs(s.liftHeight() - target) <= LAND_WITHIN);  // and it holds there
        std::printf("  to %.0f -> %.1f\n", target, s.liftHeight());
    }

    // Down to the bottom: the move ends there (how cleanly it stops is
    // stops_at_the_bottom() below).
    s.c.goTo(0, s.raw(), s.now);
    s.run(4000);
    assert(s.c.mode == LiftControl::IDLE && s.liftHeight() <= LIFT_BOTTOM + 3);

    // Asked again at the bottom, it does nothing.
    s.c.goTo(0, s.raw(), s.now);
    assert(s.c.mode == LiftControl::IDLE);

    // Hand control takes over from a move.
    s.c.goTo(300, s.raw(), s.now);
    s.c.manual(127);
    assert(s.c.mode == LiftControl::MANUAL);
    s.c.manual(0);
    assert(s.c.mode == LiftControl::IDLE);
}

// KNOWN FAILURE (the bottom check failed before the presets were removed too,
// see TODO.md): coming down at speed, the lift coasts about 3 degrees past the
// bottom limit, where the real winch would start winding the other way. 3 is
// the most this test allows; liftTo(0) goes 3.3 past in this model.
// LIFT_SLOW_POWER (100 of 127) barely slows it in the last LIFT_SLOW_ZONE.
static void stops_at_the_bottom() {
    Sim hand = zeroedAtBottom();
    hand.c.goTo(900, hand.raw(), hand.now);
    hand.run(3000);
    hand.c.manual(-127);
    hand.run(5000);
    hand.c.manual(0);
    std::printf("  L2 held for 5 s from 900: lowest point %.1f past the bottom\n", hand.spool0 - hand.lowestSpool);

    Sim move = zeroedAtBottom();
    move.c.goTo(900, move.raw(), move.now);
    move.run(3000);
    move.c.goTo(0, move.raw(), move.now);
    move.run(4000);
    std::printf("  liftTo(0) from 900: lowest point %.1f past the bottom\n", move.spool0 - move.lowestSpool);

    assert(hand.neverUnwoundPastBottom() && move.neverUnwoundPastBottom());
}

static void target_above_the_top() {
    // Hits the top while pushing hard: learns it and stops right there.
    Sim s = zeroedAtBottom();
    s.travel = 650;
    s.c.goTo(900, s.raw(), s.now);
    s.run(3000);
    assert(s.c.top.found && s.c.mode == LiftControl::IDLE);
    assert(s.c.update(s.raw(), s.rpm(), true, s.now) == 0);  // not grinding
    std::printf("  target far above the top: learned it at %.0f and stopped\n", s.height());

    // Reaches the top only a little short of the target, pushing gently: gives
    // up after the timeout and says why.
    Sim t = zeroedAtBottom();
    t.travel = 750;
    t.c.goTo(790, t.raw(), t.now);
    t.run(LIFT_MOVE_TIMEOUT_MS + 500);
    assert(t.c.mode == LiftControl::IDLE && t.c.stoppedShort > 0);
    std::printf("  target just above the top: gave up %.0f short\n", t.c.stoppedShort);
}

static void too_heavy_stops_short_and_says_so() {
    Sim s = zeroedAtBottom();
    s.c.goTo(300, s.raw(), s.now);  // first move while light
    s.run(3000);
    s.gravity = LIFT_MIN_POWER + 5;  // now carrying more than the creep power can lift
    s.c.goTo(320, s.raw(), s.now);  // a short move: a long one arrives on momentum
    s.run(LIFT_MOVE_TIMEOUT_MS + 500);
    // It gives up and says so, without inventing a top.
    assert(s.c.mode == LiftControl::IDLE && s.c.stoppedShort > 0);
    assert(!s.c.top.found && s.neverUnwoundPastBottom());
    std::printf("  too heavy: gave up %.0f short, no false top\n", s.c.stoppedShort);
}

static void holding_still_while_disabled_is_not_the_top() {
    // Going up from rest: the first reading is 0 rpm, which starts the stall
    // clock. Then the lift is held still (enabled false, as while the robot is
    // disabled) for longer than LIFT_STALL_MS. Picking up again from 0 rpm must
    // not count as having stalled at the top.
    Sim s = zeroedAtBottom();
    s.c.manual(127);
    s.step();
    s.enabled = false;
    s.run(400);
    s.enabled = true;
    s.run(1000);
    assert(!s.c.top.found && s.liftHeight() > 300);
    std::printf("  held still 400 ms, then up %.0f with no false top\n", s.liftHeight());
}

int main() {
    lifttop_basics();
    holding_still_while_disabled_is_not_the_top();
    moves_and_the_bottom();
    target_above_the_top();
    too_heavy_stops_short_and_says_so();
    stops_at_the_bottom();  // known failure, so it runs last
    std::puts("lift check passes");
}
