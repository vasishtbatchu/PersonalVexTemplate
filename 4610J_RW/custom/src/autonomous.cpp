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
//     cascade_pid(300);
//     manip.set(ManipState::OPEN);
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

// ---------------------------------------------------------------------------
// Path previews (our frame). Add one per routine as you write it: list the
// points you pass to field::moveToPoint / boomerang, starting at setPose.
// ---------------------------------------------------------------------------
static const AutonPathPoint PATH_TUNING[] = {
  {72, 72}, {72, 96}, {72, 72},
};
// Slot 2: converted from the path.jerryio "Path" (Override field, left side).
static const AutonPathPoint PATH_2[] = {
  {13.1, 61.7}, {21.7, 52.0}, {4.1, 71.7}, {11.4, 61.7}, {12.4, 57.6},
  {9.2, 52.1}, {18.2, 78.6}, {22.7, 89.7}, {16.9, 84.7}, {10.6, 89.4},
  {18.9, 65.6}, {22.5, 55.3}, {17.6, 68.3}, {19.3, 67.0}, {42.2, 52.5},
  {31.3, 49.7},
};
#define PATH_OF(arr) arr, (int)(sizeof(arr) / sizeof(arr[0]))

// ---------------------------------------------------------------------------
// Selector table -- shown on the brain screen AUTON tab.
// ---------------------------------------------------------------------------
const AutonRoutine AUTON_TABLE[] = {
  {"1",         "1 Pin + Toggle",  auton_1,  nullptr, 0},
  {"2",         "jerryio path: left side, pin stack + red goal 2.",
                auton_2,  PATH_OF(PATH_2)},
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

// ---------------------------------------------------------------------------
// Slot 2 -- converted from the path.jerryio file "Path".
//
// jerryio used the VEX GPS frame (origin at the field center, inches), which
// is RW's frame, so every point here is jerryio + 72 to put it in ours.
// jerryio's point list is in cm and is divided by 2.54 first.
// Headings are unchanged (0 = +Y, clockwise).
//
// The drawn path reverses direction several times, so it is split wherever
// the robot changes between driving forward and backing up:
//   * straight pieces  -> field::turnToPoint + field::moveToPoint
//   * curved pieces    -> followPath along the drawn curve
//                         (waypoints every ~4", from jerryio's samples)
// Forward or reverse comes from the headings you set on each jerryio point.
// Letters A-L are those points, in order.
//
// Time limits are first guesses: about 40-50 ms per inch plus a margin.
// ---------------------------------------------------------------------------
void auton_2() {
  // A: start against the left side, facing 135.
  field::setPose(13.1, 61.7, 135);

  // A -> B: forward.
  field::moveToPoint(21.7, 52.0, 1, 1200);

  // B -> C: back up along the curve.
  followPath(field::pathFromPoints({{21.7, 52.0}, {19.0, 54.9}, {16.3, 57.9},
                                    {13.5, 61.1}, {10.6, 64.2}, {7.9, 67.2},
                                    {4.1, 71.7}}), 2000, true);

  // C -> D: forward curve.
  turnToAngle(121, 900);
  followPath(field::pathFromPoints({{4.1, 71.7}, {7.1, 68.7}, {9.6, 65.3},
                                    {11.4, 61.7}, {12.4, 57.6}, {11.1, 53.6},
                                    {9.2, 52.1}}), 2000);

  // D -> E: back up (E is set to 200).
  field::turnToPoint(18.2, 78.6, -1, 900);
  field::moveToPoint(18.2, 78.6, -1, 1800);

  // E -> F: forward into the pin stack (F is set to 25). E was set to 200 and
  // F to 25 on the same straight line, so the robot spins 180 here.
  field::turnToPoint(22.7, 89.7, 1, 1200);
  field::moveToPoint(22.7, 89.7, 1, 1000);
  // TODO: pick up the pin stack, e.g. manip.set(ManipState::FIELD_PICKUP);

  // F -> G: back up around the curve.
  followPath(field::pathFromPoints({{22.7, 89.7}, {20.4, 86.3}, {16.9, 84.7},
                                    {14.1, 87.8}, {10.6, 89.4}}), 1600, true);

  // G -> H: back up (H is set to 335).
  field::turnToPoint(18.9, 65.6, -1, 1000);
  field::moveToPoint(18.9, 65.6, -1, 1600);

  // H -> I: forward to red goal 2 (I is set to 155). H was set to 335 and
  // I to 155 on the same straight line, so the robot spins 180 here.
  field::turnToPoint(22.5, 55.3, 1, 1200);
  field::moveToPoint(22.5, 55.3, 1, 1000);
  // TODO: score on the goal, e.g. cascade_pid(...); manip.set(ManipState::OPEN);

  // I -> J: back up around the curve.
  followPath(field::pathFromPoints({{22.5, 55.3}, {21.8, 59.2}, {20.6, 63.3},
                                    {17.6, 68.3}}), 1400, true);

  // J -> K: forward.
  turnToAngle(151, 900);
  followPath(field::pathFromPoints({{17.6, 68.3}, {21.1, 65.9}, {24.7, 63.6},
                                    {28.3, 61.3}, {31.6, 59.2}, {35.2, 56.9},
                                    {38.8, 54.6}, {42.2, 52.5}}), 2000);

  // K -> L: back up to the finish (K and L had no heading set, so this
  // backs up because that needs the smaller turn).
  field::turnToPoint(31.3, 49.7, -1, 900);
  field::moveToPoint(31.3, 49.7, -1, 1000);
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
