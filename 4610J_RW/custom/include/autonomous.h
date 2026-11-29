// ============================================================================
// custom/include/autonomous.h -- auton routines + the table the brain-screen
// selector reads. To add a routine: write it in autonomous.cpp, declare it
// here, and add a row to AUTON_TABLE.
// ============================================================================
#pragma once

// A waypoint for the selector's path preview, in OUR field frame (0..144).
// Display only -- the robot never follows these.
struct AutonPathPoint {
  float x;
  float y;
};

struct AutonRoutine {
  const char* name;            // shown in the selector list
  const char* description;     // shown in the detail pane
  void (*run)();
  const AutonPathPoint* path;  // nullptr if no preview yet
  int pathLen;                 // needs >= 2 to animate
};

extern const AutonRoutine AUTON_TABLE[];
extern const int AUTON_COUNT;

// Index into AUTON_TABLE chosen on the brain screen.
extern int selectedAuton;

const char* selected_auton_name();
void run_selected_auton();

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
void rw_tuning_test();
