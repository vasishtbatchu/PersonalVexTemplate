// ============================================================================
// ui.h -- brain screen menu (4.x).
//
// Four touch tabs:
//   AUTON  -- two-step selector. Tap a routine to open a preview that animates
//             its path over a drawn field (no SD card needed), pick RED/BLUE
//             for the colour-sort code, then CONFIRM to commit both. BACK
//             discards. The physical AutonButton still cycles as a fallback.
//   DEVICE -- every device: installed status + live value; tap a motor row to
//             spin-test it and verify its encoder moves
//   SYSTEM -- brain + controller battery, controller link, inertial heading /
//             calibration status / recalibrate button, tracking mode buttons,
//             drive motor temperature grid
//   FIELD  -- live top-down pose view: robot, distance beams, EKF uncertainty
//             box, MCL particles
// ============================================================================
#pragma once

void ui_start();  // launches the UI task once; safe to call again
