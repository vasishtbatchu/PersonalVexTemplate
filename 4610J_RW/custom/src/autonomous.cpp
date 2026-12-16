// ============================================================================
// custom/src/autonomous.cpp -- 4610J autonomous routines, written with RW.
//
// Our old routines used our own motion library (drive(), drive_to_point(),
// odom_reset_to(), ...), which is not part of this project. They are kept,
// untouched, in custom/reference/4610J_WPI_autons.txt so you can rewrite them
// slot by slot with RW calls.
//
// Positions are in OUR frame: (0,0) bottom-left corner, (144,144) far right.
// Start every routine with field::setPose() at the real starting spot:
//
//   void auton_1() {
//     field::setPose(85.5, 10.4, 180);         // x, y, heading
//     field::moveToPoint(93.5, 22, 1, 2000);   // dir 1 = forward, -1 = back
//     turnToAngle(-90, 1000);
//     driveTo(-6, 800);                        // inches, time limit (ms)
//     cascade_pid(300);                        // lift moves in the background
//     driveTo(12, 1000);                       // ...while this drives
//     cascade_wait();                          // wait for the lift if needed
//     manip.set(ManipState::OPEN);             // also background; manip.wait()
//   }
//
// Anything with an X/Y goes through field:: (see field.h). driveTo,
// turnToAngle, swing, curveCircle, driveProfiled, turnProfiled, runAsync,
// waitUntilTraveled/Turned, waitForMotion and cancelMotion have no position
// in them and are called directly. Full list: include/motor-control.h and
// the RW docs.
// ============================================================================
#include "vex.h"
#include "motor-control.h"
#include "path-following.h"
#include "../include/autonomous.h"
#include "../include/field.h"
#include "../include/manipulator.h"
#include "../include/speed.h"

// ---------------------------------------------------------------------------
// Path previews (our frame). Add one per routine as you write it: list the
// points you pass to field::moveToPoint / boomerang, starting at setPose.
// ---------------------------------------------------------------------------
static const AutonPathPoint PATH_TUNING[] = {
  {72, 72}, {72, 96}, {72, 72},
};
#define PATH_OF(arr) arr, (int)(sizeof(arr) / sizeof(arr[0]))

// ---------------------------------------------------------------------------
// Selector table -- shown on the brain screen AUTON tab.
// ---------------------------------------------------------------------------
const AutonRoutine AUTON_TABLE[] = {
  {"1",         "1 Pin + Toggle",  auton_1,  nullptr, 0},
  {"2",         "Empty slot 2.",   auton_2,  nullptr, 0},
  {"3",         "Empty slot 3.",   auton_3,  nullptr, 0},
  {"4",         "Empty slot 4.",   auton_4,  nullptr, 0},
  {"5",         "Empty slot 5.",   auton_5,  nullptr, 0},
  {"6",         "Empty slot 6.",   auton_6,  nullptr, 0},
  {"7",         "Empty slot 7.",   auton_7,  nullptr, 0},
  {"8",         "Empty slot 8.",   auton_8,  nullptr, 0},
  {"9",         "Empty slot 9.",   auton_9,  nullptr, 0},
  {"10",        "Empty slot 10.",  auton_10, nullptr, 0},
  {"11",        "Empty slot 11.",  auton_11, nullptr, 0},
  {"12",        "Empty slot 12.",  auton_12, nullptr, 0},
  {"Skills",    "Programming skills run.", skills_auto, nullptr, 0},
  {"Default",   "Fallback if nothing is selected.", default_auton, nullptr, 0},
  {"RW Tuning", "Drive 24 in, turns, drive back. Tune RW PID with this.",
                rw_tuning_test, PATH_OF(PATH_TUNING)},
};
const int AUTON_COUNT = (int)(sizeof(AUTON_TABLE) / sizeof(AUTON_TABLE[0]));

int selectedAuton = 0;

const char* selected_auton_name() {
  if (selectedAuton < 0 || selectedAuton >= AUTON_COUNT) return "";
  return AUTON_TABLE[selectedAuton].name;
}

void run_selected_auton() {
  if (selectedAuton >= 0 && selectedAuton < AUTON_COUNT &&
      AUTON_TABLE[selectedAuton].run != nullptr) {
    AUTON_TABLE[selectedAuton].run();
  }
}

// ---------------------------------------------------------------------------
// Match autons -- write these with RW (see the top of this file).
// ---------------------------------------------------------------------------
void auton_1() {
}

void auton_2() {
}

void auton_3() {
}

void auton_4() {
}

void auton_5() {
}

void auton_6() {
}

void auton_7() {
}

void auton_8() {
}

void auton_9() {
}

void auton_10() {
}

void auton_11() {
}

void auton_12() {
}

// ---------------------------------------------------------------------------
// Skills
// ---------------------------------------------------------------------------
void skills_auto() {
}

// ---------------------------------------------------------------------------
// Default / fallback
// ---------------------------------------------------------------------------
void default_auton() {
}

// ---------------------------------------------------------------------------
// RW PID tuning: start in the middle of a tile facing +Y with 30" clear in
// front. Should end where it started, facing the same way.
// ---------------------------------------------------------------------------
void rw_tuning_test() {
  field::setPose(72, 72, 0);
  driveTo(24, 2000);
  turnToAngle(90, 1500);
  turnToAngle(180, 1500);
  turnToAngle(0, 2000);
  driveTo(-24, 2000);
}
