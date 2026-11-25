// ============================================================================
// autons.cpp -- competition autonomous routines.
//
// All slots are empty and ready to write. Start every routine with a position
// reset, then chain motions. Write a routine for ONE side and pass inversion
// = 1 to mirror X coordinates and headings automatically:
//
//   void auton_1() {
//     odom_reset_to(60, 24, 0, 0);       // x, y, heading, inversion
//     manip.set(ManipState::INTAKING);
//     drive_to_point(48, 48, 0, 10, 6);
//     turn_to_angle(90);
//     cascade_pid(LIFT_CARRY_DEG);
//     manip.set(ManipState::CLAMPED);
//   }
//
// Motion:      drive / turn_to_angle / swing_to_angle, drive_to_point /
//              drive_to_pose / turn_to_point, drive_line / cubic_to_pose,
//              pure_pursuit, drive_until / turn_until, distance_reset(x, y)
// Manipulator: manip.set(ManipState::...), manip_score(CascadeHeight::...),
// See motion.h / manipulator.h / README.
// ============================================================================
#include "vex.h"

// ---------------------------------------------------------------------------
// Path previews.
//
// Each array sketches where the routine drives, in field inches, purely so the
// brain screen can animate it before you commit. Add one per routine as you
// write it -- list the same coordinates you pass to drive_to_point() /
// cubic_to_pose(), starting at the odom_reset_to() pose. If a routine mirrors
// itself with inversion = 1, write the waypoints for the side it actually runs.
//
// PATH_1 below is a worked example so the preview mechanism is visible; delete
// it once slot 1 is real.
// ---------------------------------------------------------------------------
static const AutonPathPoint PATH_1[] = {
  { 60,  24},
  { 60,  48},
  { 84,  72},
  {108,  72},
  {120,  48},
  {120,  24},
};
#define PATH_OF(arr) arr, (int)(sizeof(arr) / sizeof(arr[0]))

// ---------------------------------------------------------------------------
// Selector table -- name + description shown on the brain screen AUTON tab.
// ---------------------------------------------------------------------------
const AutonRoutine AUTON_TABLE[] = {
  {"1",       "1 Pin + Toggle",  auton_1,  nullptr, 0},
  {"2",       "Empty slot 2.",  auton_2,  nullptr, 0},
  {"3",       "Empty slot 3.",  auton_3,  nullptr, 0},
  {"4",       "Empty slot 4.",  auton_4,  nullptr, 0},
  {"5",       "Empty slot 5.",  auton_5,  nullptr, 0},
  {"6",       "Empty slot 6.",  auton_6,  nullptr, 0},
  {"7",       "Empty slot 7.",  auton_7,  nullptr, 0},
  {"8",       "Empty slot 8.",  auton_8,  nullptr, 0},
  {"9",       "Empty slot 9.",  auton_9,  nullptr, 0},
  {"10",      "Empty slot 10.", auton_10, nullptr, 0},
  {"11",      "Empty slot 11.", auton_11, nullptr, 0},
  {"12",      "Empty slot 12.", auton_12, nullptr, 0},
  {"Skills",  "Programming skills run.", skills_auto, nullptr, 0},
  {"Default", "Fallback if nothing is selected.", default_auton, nullptr, 0},
};
const int AUTON_COUNT = (int)(sizeof(AUTON_TABLE) / sizeof(AUTON_TABLE[0]));

// Boots on "Default" (the last row).
int selectedAuton = 0;

// ---------------------------------------------------------------------------
// Match autons
// ---------------------------------------------------------------------------
void auton_1() {
  
  odom_reset_to(85.5,10.4, 180);
  ClawPosPiston.set(true);
  TogglePiston.set(false);
  wait(.1, sec);
  drive_to_point(93.5,22);
  turn_to_angle(-90);
  spinDrive(-40, -40);
  ClawPiston.set(false);
  wait(.1, sec);
  ClawPosPiston.set(CLAW_POS_DOWN);  
  wait(.25, sec);
  ClawPosPiston.set(true);
  stop_drive(hold);
  
  ClawPosPiston.set(CLAW_POS_UP);
  cascade_pid(300);
  ClawPiston.set(false);
  wait(.1, sec);
//add in auto 1

  drive(17, -90);
  drive_to_pose(84,48, -90, .15);
  wait(.1, sec);
  cascade_pid(0);
  drive(2, -90);







}

/*
lift completely down = 0 
lift going above pin in cone = 300
drop down to 0 
set down claw
close claw
lift it back up = 450
go down to 0 degrees
release claw
go back up to 375
*/
void auton_2() {
  odom_reset_to(89.25,24, -90);
  ClawPosPiston.set(CLAW_POS_UP);

  ClawPiston.set(false);
  wait(.1, sec);
//add in auto 1

  drive(17, -90);
  odom_reset_to(72.5,24,-90);
  drive_to_point(92,41.5);
  wait(.1, sec);
  cascade_pid(0);
  wait(.1, sec);
  ClawPosPiston.set(CLAW_POS_DOWN);
  wait(.25, sec);
  ClawPiston.set(true);
  cascade_pid(450);

}

void auton_3() {
  // full match auto #1
  // starting reference point on pathjerry (-72.398, -72.244)

  // position 1 (starting)
  odom_reset_to(85.5,10.4, 180);
  ClawPosPiston.set(true);

  TogglePiston.set(false);
  wait(.2, sec);
  
  // position 2 (scoring)
  drive(-6, 180, 6);
  drive_to_point(82,24, 1, 12, 2.5, 1, 50, 1000);
  turn_to_angle(-90);
  drive(-9.5, -90, 10, 6, 1000);
  wait(.1, sec);
  ClawPosPiston.set(false);
  ClawPiston.set(false);
  cascade_pid(0, 11);
 
 
  ClawPosPiston.set(true);
  wait(.25, sec);                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         
  cascade_pid(345,12,1000);

  wait(.1, sec);

  // position 3 (picking up stack)
  drive(15.5, -90);

  turn_to_angle(-137);
  drive(-22, -137,12,6,1500,1,136,true);
  drive(-24,-137,3,6,500,1,136,true);
  
//  drive_to_point(88, 39);
  //turn_to_angle(-135, 8);
  //drive(-5, -135);
  //drive_to_pose(72, 24, -90, .5);
  //drive_to_pose(91, 40, -135, .5);
  
  wait(.2, sec);
  drive(4, -137,8,6,1000,1,150,true);
  cascade_pid(0,11);
  
  ClawPosPiston.set(CLAW_POS_DOWN);
  wait(.3, sec);
  drive(1);
  ClawPiston.set(true);

  ClawPosPiston.set(true);
  cascade_pid(610,12,1000);
  //cascade_go_to();
  drive(-6.5, 137);
  turn_to_angle(0,12,1000);
  drive(-54, 0, 6, 2, 2000);
  
  // position 4 (scoring)



 
  cascade_pid(450, 11);
  ClawPiston.set(false);

  wait(.1, sec);

  drive(10, 0);
  turn_to_angle(0);
  drive(6.5, 0);
  turn_to_angle(-52);
  drive(-26.25,-52);
  drive(-7, -52, 4, 1);
  drive(5, -52);
  cascade_pid(0);
  wait(.1, sec);
  ClawPosPiston.set(CLAW_POS_DOWN);
  wait(.3, sec);
  drive(1);
  ClawPiston.set(true);
  wait(.1,sec);
  ClawPosPiston.set(CLAW_POS_UP);
  cascade_pid(700,12,1000);
  drive(-7.5, -52);

  wait(.1, sec); 

  turn_to_angle(90);
  wait(.1, sec);
  drive(-27, 90, 10, 6, 1000);
  wait(.2, sec);
  drive(1);
  ClawPiston.set(false);


  
/*

  // position 5 (picking up stack)
  drive(11, 347);
  turn_to_angle(-135, 8);
  drive(-18, -135);
  drive_to_point(112,27);
  wait(.1, sec);
  cascade_go_to(0);
  wait(.1, sec);
  ClawPosPiston.set(CLAW_POS_DOWN);
  wait(.25, sec);
  ClawPiston.set(true);
  cascade_go_to(450);
*/
/*
  // position 6 (scoring)
  drive_to_point(92,41.5);
  turn_to_angle(70);
  drive_to_point(56,28);

  spinDrive(-40, -40);
  ClawPiston.set(false);
  wait(.1, sec);
  ClawPosPiston.set(CLAW_POS_DOWN);  
  wait(.25, sec);
  ClawPosPiston.set(true);
  stop_drive(hold);
  
  ClawPosPiston.set(CLAW_POS_UP);
  cascade_go_to(300);
  ClawPiston.set(false);
  wait(.1, sec);
  */

}

void auton_4() {
  ClawPosPiston.set(CLAW_POS_UP);
  ClawPiston.set(true);
  TogglePiston.set(false);
  wait(.1, sec);
  drive(-18,0,6,6,1500);

  wait(.1, sec);
  turn_to_angle(-90);
  drive(-24, -90, 10, 6, 1500);
  ClawPosPiston.set(false);
  ClawPiston.set(false);
  wait(.1,sec);
  ClawPosPiston.set(true); 
  drive(4.5);
  wait(.1,sec);
  cascade_pid(100,12,1000);   
  drive(24);   
}

void auton_5() {
 odom_reset_to(96, 15, 180);

  drive(-3, 180, 14, 2, 500);
  //drop stack
  wait(.1, sec);
  manip.set(ManipState::FIELD_PICKUP);
  drive(7.5, 180, 14, 6, 500);
  //pick up stack
  wait(.1, sec);
  drive(-3, 180, 14, 6, 500);
  turn_to_angle(-75);
  drive(28, -75, 14, 6);
  wait(.1, sec);
 
  turn_to_angle(-15);
  drive(-12, -15, 14, 6, 500);
  //toggle

  wait(.1, sec);
  drive(8, -15, 14, 6, 500);
  wait(.05, sec);
  drive(-8, -15, 14, 6, 500);
  wait(.1, sec);
  drive(3.5, -15, 14, 6);
  turn_to_angle(42.5);
  drive(28.5, 42.5, 14, 6);
  wait(.1, sec);
  drive(3, 42.5, 12, 6);
  turn_to_angle(180);
  drive(13.5, 180, 14, 6, 1000);
  drive(-9.5, 180, 14, 6, 500);
  turn_to_angle(130);
  drive(17, 130, 1000);
  wait(.1, sec);
  drive(5, 130, 14, 6);
  turn_to_angle(-90);
  drive(13, -90, 1000);  
}

void auton_6() {
  odom_reset_to(108, 12, 45);
  manip.set(ManipState::CLOSED);
  BackToggle.spin(reverse, 10, voltageUnits::volt);
  cascade_pid(50);
  wait(.35, sec);
  BackToggle.stop(hold);
  drive(10, 45, 10, 6, 500);
  cascade_pid(0, 11);
  manip.set(ManipState::OPEN);
  drive(-10, 45, 10, 6);
  turn_to_angle,(130, 12);
  wait(.1, sec);
  drive(11, 130, 12, 6, 1000);
  turn_to_angle(180, 12);
  drive(6.5, 180, 8, 2, 1000);
  manip.set(ManipState::CLOSED);
  cascade_pid(450);
  drive(-3, 130);
  turn_to_angle(-72);
  drive(28, -72, 14, 6);
  cascade_pid(100);
  manip.set(ManipState::OPEN);
  drive(-4, -70, 14, 6);
  turn_to_angle(-132);
  drive(11, -132, 10, 6, 1000);

  manip.set(ManipState::CLOSED);



  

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
