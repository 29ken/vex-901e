#pragma once
#include <atomic>

// The two hand calibrations, from the controller menu, so odom measures true
// inches and degrees. Each prints a line to paste into src/rw-config.cpp;
// re-upload after. The PIDs are tuned by hand: see TODO.md.

enum TuneKind { TUNE_NONE, TUNE_CAL_DIST, TUNE_CAL_TURN };

inline constexpr float CAL_INCHES = 48;  // two field tiles

struct CalResult {
    bool done = false;
    const char* label = "";  // short name for the controller
    float value = 0;
};

// Which calibration is running. Driver control pauses while it isn't TUNE_NONE.
extern std::atomic<TuneKind> tuning;
extern std::atomic<float> calReading;  // live inches/degrees while calibrating
extern CalResult distCal;
extern CalResult turnCal;

// Start, then push the robot exactly CAL_INCHES in a straight line (or spin it
// exactly one full turn, either way) by hand, then confirm.
void startDistCal();
void startTurnCal();
void confirmCal();

// Stops whatever is running. Moving either stick does the same.
void cancelTune();
