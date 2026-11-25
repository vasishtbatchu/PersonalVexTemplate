// ============================================================================
// autons.h -- autonomous routine table consumed by the brain-screen selector.
// To add a slot: write the function in autons.cpp, declare it here, then
// append a row to AUTON_TABLE with a name + one-line description.
// ============================================================================
#pragma once

// A waypoint on the selector's path preview. Field inches, same coordinate
// frame the routine actually drives in (X right, Y up, 0..144). These are for
// DISPLAY ONLY -- the robot never follows them; they just sketch the route on
// the brain screen so you can confirm you picked the right auton.
struct AutonPathPoint {
  float x;
  float y;
};

struct AutonRoutine {
  const char* name;         // shown in the selector list
  const char* description;  // shown in the detail pane
  void (*run)();
  const AutonPathPoint* path;  // nullptr if no preview drawn yet
  int pathLen;                 // number of waypoints (needs >= 2 to animate)
};

extern const AutonRoutine AUTON_TABLE[];
extern const int AUTON_COUNT;

// Index into AUTON_TABLE chosen on the brain screen (or the physical button).
extern int selectedAuton;

// Routines
void auton_1();
void auton_2();
void auton_3();
void auton_4();
void auton_5();
void auton_6();
void auton_7();
void auton_8();
void auton_9();
void auton_10();
void auton_11();
void auton_12();
void skills_auto();
void default_auton();
