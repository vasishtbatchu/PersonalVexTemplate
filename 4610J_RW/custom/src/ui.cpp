// ============================================================================
// custom/src/ui.cpp -- 4610J brain screen menu. See ui.h.
// Ported from 4610J_WPI. Screen is 480x240: tab bar on top, content below,
// full redraw at ~20 fps through render().
// All positions shown are in OUR frame (0..144, origin bottom-left).
// ============================================================================
#include "vex.h"
#include "motor-control.h"
#include "../include/ui.h"
#include "../include/field.h"
#include "../include/autonomous.h"
#include "../include/controls.h"

static const double FIELD_IN = 144.0;

// ---------------------------------------------------------------------------
// Shared layout + helpers
// ---------------------------------------------------------------------------
static const int TAB_H = 28;
static const int TAB_W = 80;

enum UiTab { TAB_AUTON = 0, TAB_DEVICE = 1, TAB_SYSTEM = 2, TAB_FIELD = 3 };
static int activeTab = TAB_AUTON;

struct Btn { int x, y, w, h; };
static bool hit(const Btn& b, int tx, int ty) {
  return tx >= b.x && tx <= b.x + b.w && ty >= b.y && ty <= b.y + b.h;
}

static double clamp_ui(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static void draw_button(const Btn& b, const color& fill, const char* label,
                        int labelPad = 8) {
  Brain.Screen.setFillColor(fill);
  Brain.Screen.setPenColor(vex::color::white);
  Brain.Screen.drawRectangle(b.x, b.y, b.w, b.h);
  Brain.Screen.printAt(b.x + labelPad, b.y + b.h / 2 + 5, false, "%s", label);
}

// Small word-wrapper for the description pane.
static void draw_wrapped(int x, int y, int maxChars, int lineH, int maxLines,
                         const char* text) {
  char line[64];
  int lineLen = 0, lines = 0;
  const char* p = text;
  while (*p && lines < maxLines) {
    const char* w = p;
    int wlen = 0;
    while (w[wlen] && w[wlen] != ' ') wlen++;
    if (lineLen > 0 && lineLen + 1 + wlen > maxChars) {
      line[lineLen] = 0;
      Brain.Screen.printAt(x, y + lines * lineH, false, "%s", line);
      lines++;
      lineLen = 0;
    }
    if (wlen > maxChars) wlen = maxChars;
    if (lineLen > 0) line[lineLen++] = ' ';
    for (int i = 0; i < wlen && lineLen < 62; i++) line[lineLen++] = w[i];
    p = w + wlen;
    while (*p == ' ') p++;
  }
  if (lineLen > 0 && lines < maxLines) {
    line[lineLen] = 0;
    Brain.Screen.printAt(x, y + lines * lineH, false, "%s", line);
  }
}

// Vector field backdrop: 6x6 tiles + perimeter (no SD card needed).
static void draw_field_grid(int ox, int oy, int px) {
  double scale = (double)px / FIELD_IN;

  Brain.Screen.setFillColor(vex::color(0x14, 0x14, 0x18));
  Brain.Screen.setPenColor(vex::color(0x14, 0x14, 0x18));
  Brain.Screen.drawRectangle(ox, oy, px, px);

  Brain.Screen.setPenColor(vex::color(0x38, 0x38, 0x40));
  for (int i = 1; i < 6; i++) {
    int p = (int)(i * 24.0 * scale);
    Brain.Screen.drawLine(ox + p, oy, ox + p, oy + px);
    Brain.Screen.drawLine(ox, oy + p, ox + px, oy + p);
  }

  Brain.Screen.setPenColor(vex::color::white);
  Brain.Screen.setFillColor(vex::color::transparent);
  Brain.Screen.drawRectangle(ox, oy, px, px);
}

static double path_total_len(const AutonPathPoint* p, int n) {
  double total = 0;
  for (int i = 1; i < n; i++) total += hypot(p[i].x - p[i-1].x, p[i].y - p[i-1].y);
  return total;
}

static color temp_color(double tempF) {
  if (tempF >= 131) return vex::color::red;     // V5 motors throttle at 55C
  if (tempF >= 113) return vex::color::orange;
  return vex::color::green;
}

static int controller_battery_pct() {
  return (int)vexControllerGet(kControllerMaster, BatteryCapacity);
}

static double heading_pm180() {
  double h = field::heading();
  return h > 180 ? h - 360 : h;
}

// ---------------------------------------------------------------------------
// AUTON tab: pick from the list, preview the animated path, choose the
// alliance, confirm. Nothing is committed until CONFIRM.
// ---------------------------------------------------------------------------
enum AutonView { AV_LIST, AV_PREVIEW };
static AutonView autonView = AV_LIST;

static int      pendingAuton = 0;
static Alliance pendingAlliance = Alliance::RED;
static float    animT = 0.0f;
static int      confirmFlash = 0;

static const int AUTON_ROWS = 7;
static const int AUTON_ROW_H = 28;
static int autonScroll = 0;

static const Btn autonUpBtn   = {242, 32, 30, 60};
static const Btn autonDownBtn = {242, 168, 30, 60};

static const Btn redBtn     = {214, 112, 126, 34};
static const Btn blueBtn    = {346, 112, 126, 34};
static const Btn confirmBtn = {214, 152, 258, 40};
static const Btn backBtn    = {214, 198, 126, 32};
static const Btn replayBtn  = {346, 198, 126, 32};

static void draw_auton_list() {
  Brain.Screen.setFont(mono15);
  for (int i = 0; i < AUTON_ROWS; i++) {
    int idx = autonScroll + i;
    if (idx >= AUTON_COUNT) break;
    int y = 32 + i * AUTON_ROW_H;
    bool sel = (idx == selectedAuton);
    Brain.Screen.setFillColor(sel ? vex::color(0x00, 0x60, 0x00) : vex::color(0x20, 0x20, 0x20));
    Brain.Screen.setPenColor(sel ? vex::color::green : vex::color(0x50, 0x50, 0x50));
    Brain.Screen.drawRectangle(2, y, 238, AUTON_ROW_H - 2);
    Brain.Screen.setPenColor(vex::color::white);
    Brain.Screen.printAt(10, y + 18, false, "%2d  %s", idx + 1, AUTON_TABLE[idx].name);
    if (AUTON_TABLE[idx].path != nullptr) {
      Brain.Screen.setPenColor(vex::color(0x00, 0xA0, 0xC0));
      Brain.Screen.printAt(222, y + 18, false, ">");
    }
  }
  if (AUTON_COUNT > AUTON_ROWS) {
    draw_button(autonUpBtn, vex::color(0x30, 0x30, 0x30), " ^");
    draw_button(autonDownBtn, vex::color(0x30, 0x30, 0x30), " v");
  }

  Brain.Screen.setFont(mono20);
  Brain.Screen.setPenColor(vex::color::yellow);
  Brain.Screen.printAt(288, 56, false, "%s", AUTON_TABLE[selectedAuton].name);
  Brain.Screen.setFont(mono15);
  Brain.Screen.setPenColor(vex::color::white);
  draw_wrapped(288, 80, 22, 16, 4, AUTON_TABLE[selectedAuton].description);

  Brain.Screen.setFillColor(alliance == Alliance::RED ? vex::color(0xB0, 0x10, 0x10)
                                                      : vex::color(0x10, 0x30, 0xB0));
  Brain.Screen.setPenColor(vex::color::white);
  Brain.Screen.drawRectangle(288, 150, 184, 32);
  Brain.Screen.printAt(296, 172, false, "ALLIANCE: %s",
                       alliance == Alliance::RED ? "RED" : "BLUE");

  Brain.Screen.setFont(mono12);
  Brain.Screen.setPenColor(vex::color(0x90, 0x90, 0x90));
  Brain.Screen.printAt(288, 200, false, "tap a row to preview + confirm");
  Brain.Screen.printAt(288, 216, false, "bumper switch cycles too");

  if (confirmFlash > 0) {
    Brain.Screen.setFillColor(vex::color(0x00, 0x70, 0x00));
    Brain.Screen.setPenColor(vex::color::white);
    Brain.Screen.drawRectangle(288, 186, 184, 26);
    Brain.Screen.setFont(mono15);
    Brain.Screen.printAt(296, 204, false, "SELECTION SAVED");
  }
}

static void draw_auton_preview() {
  const int ox = 8, oy = 34, px = 198;
  const double scale = (double)px / FIELD_IN;
  draw_field_grid(ox, oy, px);

  const AutonRoutine& a = AUTON_TABLE[pendingAuton];

  if (a.path != nullptr && a.pathLen >= 2) {
    double total = path_total_len(a.path, a.pathLen);
    double travelled = animT * total;

    // Faint full route underneath
    Brain.Screen.setPenColor(vex::color(0x30, 0x50, 0x30));
    for (int i = 1; i < a.pathLen; i++) {
      Brain.Screen.drawLine(ox + a.path[i-1].x * scale, oy + px - a.path[i-1].y * scale,
                            ox + a.path[i].x   * scale, oy + px - a.path[i].y   * scale);
    }

    // Bright trail up to the animation head
    Brain.Screen.setPenWidth(2);
    Brain.Screen.setPenColor(vex::color::green);
    double acc = 0;
    double headX = a.path[0].x, headY = a.path[0].y;
    for (int i = 1; i < a.pathLen; i++) {
      double segLen = hypot(a.path[i].x - a.path[i-1].x, a.path[i].y - a.path[i-1].y);
      if (segLen < 1e-6) continue;
      double remaining = travelled - acc;
      if (remaining <= 0) break;
      double f = remaining >= segLen ? 1.0 : remaining / segLen;
      double ex = a.path[i-1].x + (a.path[i].x - a.path[i-1].x) * f;
      double ey = a.path[i-1].y + (a.path[i].y - a.path[i-1].y) * f;
      Brain.Screen.drawLine(ox + a.path[i-1].x * scale, oy + px - a.path[i-1].y * scale,
                            ox + ex * scale, oy + px - ey * scale);
      headX = ex; headY = ey;
      acc += segLen;
    }
    Brain.Screen.setPenWidth(1);

    Brain.Screen.setPenColor(vex::color::yellow);
    Brain.Screen.drawCircle(ox + a.path[0].x * scale, oy + px - a.path[0].y * scale, 3);
    Brain.Screen.setFillColor(vex::color::cyan);
    Brain.Screen.setPenColor(vex::color::cyan);
    Brain.Screen.drawCircle(ox + headX * scale, oy + px - headY * scale, 4);
    Brain.Screen.setFillColor(vex::color::transparent);
  } else {
    Brain.Screen.setFont(mono15);
    Brain.Screen.setPenColor(vex::color(0xA0, 0xA0, 0xA0));
    Brain.Screen.printAt(ox + 14, oy + 96, false, "no path preview");
    Brain.Screen.setFont(mono12);
    Brain.Screen.printAt(ox + 14, oy + 114, false, "add one in autonomous.cpp");
  }

  Brain.Screen.setFont(mono20);
  Brain.Screen.setPenColor(vex::color::yellow);
  Brain.Screen.printAt(214, 54, false, "%s", a.name);
  Brain.Screen.setFont(mono12);
  Brain.Screen.setPenColor(vex::color::white);
  draw_wrapped(214, 74, 33, 14, 3, a.description);

  Brain.Screen.setFont(mono15);
  draw_button(redBtn,
              pendingAlliance == Alliance::RED ? vex::color(0xD0, 0x10, 0x10)
                                               : vex::color(0x40, 0x18, 0x18),
              "RED", 48);
  draw_button(blueBtn,
              pendingAlliance == Alliance::BLUE ? vex::color(0x10, 0x30, 0xD0)
                                                : vex::color(0x18, 0x1C, 0x40),
              "BLUE", 43);

  Brain.Screen.setFont(mono20);
  draw_button(confirmBtn, vex::color(0x00, 0x70, 0x00), "CONFIRM", 87);
  Brain.Screen.setFont(mono15);
  draw_button(backBtn, vex::color(0x40, 0x40, 0x40), "BACK", 43);
  draw_button(replayBtn, vex::color(0x30, 0x30, 0x50), "REPLAY", 33);
}

static void draw_auton_tab() {
  if (autonView == AV_LIST) draw_auton_list();
  else                      draw_auton_preview();
}

static void touch_auton_tab(int tx, int ty) {
  if (autonView == AV_LIST) {
    for (int i = 0; i < AUTON_ROWS; i++) {
      int idx = autonScroll + i;
      if (idx >= AUTON_COUNT) break;
      Btn row = {2, 32 + i * AUTON_ROW_H, 238, AUTON_ROW_H - 2};
      if (hit(row, tx, ty)) {
        pendingAuton = idx;
        pendingAlliance = alliance;
        animT = 0.0f;
        autonView = AV_PREVIEW;
        return;
      }
    }
    if (AUTON_COUNT > AUTON_ROWS) {
      if (hit(autonUpBtn, tx, ty) && autonScroll > 0) autonScroll--;
      if (hit(autonDownBtn, tx, ty) && autonScroll < AUTON_COUNT - AUTON_ROWS) autonScroll++;
    }
    return;
  }

  if (hit(redBtn, tx, ty))    pendingAlliance = Alliance::RED;
  if (hit(blueBtn, tx, ty))   pendingAlliance = Alliance::BLUE;
  if (hit(replayBtn, tx, ty)) animT = 0.0f;
  if (hit(backBtn, tx, ty))   autonView = AV_LIST;
  if (hit(confirmBtn, tx, ty)) {
    selectedAuton = pendingAuton;
    alliance = pendingAlliance;
    confirmFlash = 40;
    autonView = AV_LIST;
    controller_1.rumble(".");
  }
}

static void tick_auton_animation() {
  if (confirmFlash > 0) confirmFlash--;
  if (autonView != AV_PREVIEW) return;

  const AutonRoutine& a = AUTON_TABLE[pendingAuton];
  if (a.path == nullptr || a.pathLen < 2) return;

  animT += 0.02f;
  if (animT > 1.6f) animT = 0.0f;
}

// ---------------------------------------------------------------------------
// DEVICE tab
// ---------------------------------------------------------------------------
enum DevType { DEV_MOTOR, DEV_INERTIAL, DEV_ROTATION, DEV_DISTANCE, DEV_CONTROLLER };
struct DevRow { const char* name; DevType type; void* ptr; };

static DevRow DEVICES[] = {
  {"LF drive",     DEV_MOTOR,      &LF},
  {"LC drive",     DEV_MOTOR,      &LC},
  {"LB drive",     DEV_MOTOR,      &LB},
  {"RF drive",     DEV_MOTOR,      &RF},
  {"RC drive",     DEV_MOTOR,      &RC},
  {"RB drive",     DEV_MOTOR,      &RB},
  {"Intake",       DEV_MOTOR,      &Intake},
  {"LCascade",     DEV_MOTOR,      &LCascade},
  {"L2Cascade",    DEV_MOTOR,      &L2Cascade},
  {"RCascade",     DEV_MOTOR,      &RCascade},
  {"RMiniCasc",    DEV_MOTOR,      &RMiniCascade},
  {"BackToggle",   DEV_MOTOR,      &BackToggle},
  {"Inertial",     DEV_INERTIAL,   &inertial_sensor},
  {"VertTrack",    DEV_ROTATION,   &vertical_tracker},
  {"HorizTrack",   DEV_ROTATION,   &horizontal_tracker},
  {"FrontDist",    DEV_DISTANCE,   &front_sensor},
  {"BackDist",     DEV_DISTANCE,   &back_sensor},
  {"RightDist",    DEV_DISTANCE,   &right_sensor},
  {"LeftDist",     DEV_DISTANCE,   &left_sensor},
  {"ClawDist",     DEV_DISTANCE,   &ClawDistance},
  {"Controller",   DEV_CONTROLLER, &controller_1},
};
static const int DEV_COUNT = (int)(sizeof(DEVICES) / sizeof(DEVICES[0]));
static const int DEV_ROWS = 8;
static const int DEV_ROW_H = 25;
static int devScroll = 0;
static int devTestResult[32];  // -2 untested, -1 blocked, 0 fail, 1 pass

static const Btn devUpBtn   = {442, 32, 36, 90};
static const Btn devDownBtn = {442, 140, 36, 90};

static bool dev_installed(const DevRow& d) {
  switch (d.type) {
    case DEV_MOTOR:      return ((motor*)d.ptr)->installed();
    case DEV_INERTIAL:   return ((inertial*)d.ptr)->installed();
    case DEV_ROTATION:   return ((rotation*)d.ptr)->installed();
    case DEV_DISTANCE:   return ((distance*)d.ptr)->installed();
    case DEV_CONTROLLER: return ((controller*)d.ptr)->installed();
  }
  return false;
}

// Spin gently and check the encoder moves. Only works while enabled.
static void test_motor(int devIdx) {
  motor* m = (motor*)DEVICES[devIdx].ptr;
  if (!m->installed()) { devTestResult[devIdx] = 0; return; }
  double start = m->position(deg);
  m->spin(fwd, 3, volt);
  wait(300, msec);
  m->stop(coast);
  wait(150, msec);
  devTestResult[devIdx] = (fabs(m->position(deg) - start) > 5.0) ? 1 : 0;
}

static void draw_device_tab() {
  Brain.Screen.setFont(mono15);
  for (int i = 0; i < DEV_ROWS; i++) {
    int idx = devScroll + i;
    if (idx >= DEV_COUNT) break;
    const DevRow& d = DEVICES[idx];
    int y = 32 + i * DEV_ROW_H;
    bool ok = dev_installed(d);

    Brain.Screen.setFillColor(vex::color(0x20, 0x20, 0x20));
    Brain.Screen.setPenColor(vex::color(0x50, 0x50, 0x50));
    Brain.Screen.drawRectangle(2, y, 436, DEV_ROW_H - 2);

    Brain.Screen.setPenColor(vex::color::white);
    Brain.Screen.printAt(8, y + 16, false, "%s", d.name);
    Brain.Screen.setPenColor(ok ? vex::color::green : vex::color::red);
    Brain.Screen.printAt(120, y + 16, false, ok ? "OK" : "MISSING");

    Brain.Screen.setPenColor(vex::color::white);
    switch (d.type) {
      case DEV_MOTOR: {
        motor* m = (motor*)d.ptr;
        const char* verdict = devTestResult[idx] == 1    ? "PASS"
                              : devTestResult[idx] == 0  ? "NO SPIN"
                              : devTestResult[idx] == -1 ? "BLOCKED"
                                                         : "tap to test";
        if (ok) Brain.Screen.printAt(195, y + 16, false, "%3.0fF  %s",
                                     m->temperature(fahrenheit), verdict);
        break;
      }
      case DEV_INERTIAL: {
        inertial* s = (inertial*)d.ptr;
        if (ok) Brain.Screen.printAt(195, y + 16, false, "%s hdg %.1f",
                                     s->isCalibrating() ? "CAL..." : "ready",
                                     field::heading());
        break;
      }
      case DEV_ROTATION: {
        rotation* s = (rotation*)d.ptr;
        if (ok) Brain.Screen.printAt(195, y + 16, false, "%.1f deg", s->position(deg));
        break;
      }
      case DEV_DISTANCE: {
        distance* s = (distance*)d.ptr;
        if (ok) Brain.Screen.printAt(195, y + 16, false, "%.1f in", s->objectDistance(inches));
        break;
      }
      case DEV_CONTROLLER: {
        if (ok) Brain.Screen.printAt(195, y + 16, false, "bat %d%%", controller_battery_pct());
        break;
      }
    }
  }
  draw_button(devUpBtn, vex::color(0x30, 0x30, 0x30), "^", 14);
  draw_button(devDownBtn, vex::color(0x30, 0x30, 0x30), "v", 14);
}

static void touch_device_tab(int tx, int ty) {
  if (hit(devUpBtn, tx, ty) && devScroll > 0) { devScroll--; return; }
  if (hit(devDownBtn, tx, ty) && devScroll < DEV_COUNT - DEV_ROWS) { devScroll++; return; }
  for (int i = 0; i < DEV_ROWS; i++) {
    int idx = devScroll + i;
    if (idx >= DEV_COUNT) break;
    Btn row = {2, 32 + i * DEV_ROW_H, 436, DEV_ROW_H - 2};
    if (hit(row, tx, ty) && DEVICES[idx].type == DEV_MOTOR) {
      // Refuse while driver control owns the motors -- it would fight the test.
      if (driver_tasks_running()) devTestResult[idx] = -1;
      else test_motor(idx);
      return;
    }
  }
}

// ---------------------------------------------------------------------------
// SYSTEM tab
// ---------------------------------------------------------------------------
static const Btn recalBtn  = {366, 96, 106, 30};
static const Btn mclBtn    = {366, 134, 106, 30};

static void draw_bar(int x, int y, int w, int h, double pctVal, const color& c) {
  Brain.Screen.setPenColor(vex::color::white);
  Brain.Screen.setFillColor(vex::color::black);
  Brain.Screen.drawRectangle(x, y, w, h);
  Brain.Screen.setFillColor(c);
  int fill = (int)(w * clamp_ui(pctVal, 0.0, 100.0) / 100.0);
  if (fill > 0) Brain.Screen.drawRectangle(x, y, fill, h);
}

static void draw_system_tab() {
  Brain.Screen.setFont(mono15);
  Brain.Screen.setPenColor(vex::color::white);

  int brainBat = (int)Brain.Battery.capacity();
  Brain.Screen.printAt(8, 46, false, "Brain battery  %3d%%", brainBat);
  draw_bar(190, 34, 160, 16, brainBat,
           brainBat > 40 ? vex::color::green : brainBat > 20 ? vex::color::orange : vex::color::red);

  bool ctrlOk = controller_1.installed();
  int ctrlBat = ctrlOk ? controller_battery_pct() : 0;
  Brain.Screen.printAt(8, 70, false, "Ctrl battery   %3d%%", ctrlBat);
  draw_bar(190, 58, 160, 16, ctrlBat,
           ctrlBat > 40 ? vex::color::green : ctrlBat > 20 ? vex::color::orange : vex::color::red);

  Brain.Screen.setPenColor(ctrlOk ? vex::color::green : vex::color::red);
  Brain.Screen.printAt(8, 94, false, "Controller: %s", ctrlOk ? "CONNECTED" : "NO LINK");

  Brain.Screen.setPenColor(vex::color::white);
  Brain.Screen.printAt(8, 118, false, "Inertial hdg: %6.1f deg", field::heading());
  if (inertial_sensor.isCalibrating()) {
    Brain.Screen.setPenColor(vex::color::orange);
    Brain.Screen.printAt(220, 118, false, "CALIBRATING...");
  } else {
    Brain.Screen.setPenColor(inertial_sensor.installed() ? vex::color::green : vex::color::red);
    Brain.Screen.printAt(220, 118, false, inertial_sensor.installed() ? "READY" : "MISSING");
  }
  Brain.Screen.setPenColor(vex::color::white);
  draw_button(recalBtn, vex::color(0x40, 0x40, 0x00), "RECALIBRATE");

  // Localization: RW odometry always runs; MCL is optional and, once
  // started, runs until power-off.
  Brain.Screen.setPenColor(vex::color::white);
  if (mcl_running) {
    Brain.Screen.printAt(8, 154, false, "Tracking: ODOM+MCL  spread %.1f  %.1fms",
                         mcl_spread, mcl_cycle_msec);
  } else {
    Brain.Screen.printAt(8, 154, false, "Tracking: ODOM (%s)",
                         using_horizontal_tracker && using_vertical_tracker ? "H+V wheels"
                         : using_horizontal_tracker ? "H wheel + drive"
                         : using_vertical_tracker   ? "V wheel"
                                                    : "drive only");
  }
  draw_button(mclBtn, mcl_running ? vex::color(0x006000) : vex::color(0x303030),
              mcl_running ? "MCL ON" : "START MCL");

  Brain.Screen.setPenColor(vex::color::white);
  Brain.Screen.printAt(8, 186, false, "Drive temps (F):");
  motor* drives[6] = {&LF, &LC, &LB, &RF, &RC, &RB};
  const char* names[6] = {"LF", "LC", "LB", "RF", "RC", "RB"};
  for (int i = 0; i < 6; i++) {
    int x = 8 + i * 78;
    double t = drives[i]->temperature(fahrenheit);
    Brain.Screen.setFillColor(temp_color(t));
    Brain.Screen.setPenColor(vex::color::white);
    Brain.Screen.drawRectangle(x, 194, 72, 36);
    Brain.Screen.printAt(x + 6, 216, false, "%s %3.0f", names[i], t);
  }
}

static void touch_system_tab(int tx, int ty) {
  if (hit(recalBtn, tx, ty) && !inertial_sensor.isCalibrating()) inertial_sensor.calibrate();
  if (hit(mclBtn, tx, ty)) field::startMclOnce();
}

// ---------------------------------------------------------------------------
// FIELD tab -- live pose, our frame
// ---------------------------------------------------------------------------
struct BeamDef { distance* sensor; const double* ox; const double* oy; double angle_deg; };

static void draw_field_tab() {
  const double fieldPx = 200.0;
  const double ox = 10, oy = 34;
  const double scale = fieldPx / FIELD_IN;

  draw_field_grid(ox, oy, (int)fieldPx);

  double rx_ = field::x(), ry_ = field::y();
  double th = field::heading() * M_PI / 180.0;
  double sx = ox + rx_ * scale;
  double sy = oy + fieldPx - ry_ * scale;
  double cs = cos(th), sn = sin(th);

  // MCL estimate + spread
  if (mcl_running) {
    double mx = ox + field::mclX() * scale;
    double my = oy + fieldPx - field::mclY() * scale;
    double r = mcl_spread * scale;
    if (r < 2) r = 2;
    Brain.Screen.setPenColor(vex::color::yellow);
    Brain.Screen.setFillColor(vex::color::transparent);
    Brain.Screen.drawCircle(mx, my, r);
  }

  // Lidar beams, from the RW offsets in robot-config.cpp
  BeamDef beams[4] = {
    {&front_sensor, &front_sensor_offsetX, &front_sensor_offsetY,   0},
    {&right_sensor, &right_sensor_offsetX, &right_sensor_offsetY,  90},
    {&back_sensor,  &back_sensor_offsetX,  &back_sensor_offsetY,  180},
    {&left_sensor,  &left_sensor_offsetX,  &left_sensor_offsetY,  -90},
  };
  Brain.Screen.setPenColor(vex::color::red);
  for (int s = 0; s < 4; s++) {
    if (!beams[s].sensor->installed()) continue;
    double d = beams[s].sensor->objectDistance(inches);
    if (d <= 0 || d > 100) continue;
    double lx = *beams[s].ox, ly = *beams[s].oy;
    double gx = rx_ + lx * cs + ly * sn;
    double gy = ry_ + ly * cs - lx * sn;
    double phi = th + beams[s].angle_deg * M_PI / 180.0;
    double ex = gx + d * sin(phi), ey = gy + d * cos(phi);
    Brain.Screen.drawLine(ox + gx * scale, oy + fieldPx - gy * scale,
                          ox + ex * scale, oy + fieldPx - ey * scale);
  }

  // Robot body + heading tick
  Brain.Screen.setPenColor(vex::color::cyan);
  const double half = 6.5;
  double cornersLocal[4][2] = {{half, half}, {half, -half}, {-half, -half}, {-half, half}};
  double px[4], py[4];
  for (int k = 0; k < 4; k++) {
    double lx = cornersLocal[k][0], ly = cornersLocal[k][1];
    double gx = rx_ + lx * cs + ly * sn;
    double gy = ry_ + ly * cs - lx * sn;
    px[k] = ox + gx * scale;
    py[k] = oy + fieldPx - gy * scale;
  }
  for (int k = 0; k < 4; k++)
    Brain.Screen.drawLine(px[k], py[k], px[(k + 1) % 4], py[(k + 1) % 4]);
  Brain.Screen.drawLine(sx, sy, ox + (rx_ + half * sn) * scale,
                        oy + fieldPx - (ry_ + half * cs) * scale);

  // Info column
  Brain.Screen.setFont(mono15);
  Brain.Screen.setPenColor(vex::color::white);
  Brain.Screen.printAt(230, 50, false, "X %6.1f", rx_);
  Brain.Screen.printAt(230, 68, false, "Y %6.1f", ry_);
  Brain.Screen.printAt(230, 86, false, "H %6.1f deg", heading_pm180());
  Brain.Screen.printAt(230, 110, false, "mode %s", mcl_running ? "ODOM+MCL" : "ODOM");
  if (mcl_running) {
    Brain.Screen.setPenColor(mcl_spread < 1 ? vex::color::green
                             : mcl_spread > 5 ? vex::color::red : vex::color::orange);
    Brain.Screen.printAt(230, 128, false, "MCL %.1f,%.1f s%.1f",
                         field::mclX(), field::mclY(), mcl_spread);
  }
  Brain.Screen.setPenColor(vex::color::white);
  Brain.Screen.printAt(230, 152, false, "%s",
                       alliance == Alliance::RED ? "RED" : "BLUE");
  Brain.Screen.setFont(mono12);
  Brain.Screen.setPenColor(vex::color(0x90, 0x90, 0x90));
  Brain.Screen.printAt(230, 176, false, "(0,0) = bottom-left corner");
}

// ---------------------------------------------------------------------------
// Tab bar + main task
// ---------------------------------------------------------------------------
static void draw_tab_bar() {
  const char* names[4] = {"AUTON", "DEVICE", "SYSTEM", "FIELD"};
  Brain.Screen.setFont(mono15);
  for (int t = 0; t < 4; t++) {
    Brain.Screen.setFillColor(t == activeTab ? vex::color(0x00, 0x50, 0x00)
                                             : vex::color(0x28, 0x28, 0x28));
    Brain.Screen.setPenColor(vex::color::white);
    Brain.Screen.drawRectangle(t * TAB_W, 0, TAB_W, TAB_H);
    Brain.Screen.printAt(t * TAB_W + 12, 19, false, "%s", names[t]);
  }
  Brain.Screen.setFillColor(vex::color::black);
  Brain.Screen.printAt(330, 19, false, "#%d %s  %d%%", selectedAuton + 1,
                       alliance == Alliance::RED ? "R" : "B",
                       (int)Brain.Battery.capacity());
}

static void handle_touch(int tx, int ty) {
  if (ty < TAB_H) {
    int t = tx / TAB_W;
    if (t >= 0 && t <= 3) activeTab = t;
    return;
  }
  switch (activeTab) {
    case TAB_AUTON:  touch_auton_tab(tx, ty); break;
    case TAB_DEVICE: touch_device_tab(tx, ty); break;
    case TAB_SYSTEM: touch_system_tab(tx, ty); break;
    default: break;
  }
}

static int ui_task_fn() {
  for (int i = 0; i < 32; i++) devTestResult[i] = -2;

  bool prevTouch = false;
  bool prevAutonBtn = false;

  while (true) {
    // Bumper cycles the auton (ignored while a preview is open).
    bool ab = AutonButton.pressing();
    if (ab && !prevAutonBtn && !(activeTab == TAB_AUTON && autonView == AV_PREVIEW)) {
      selectedAuton = (selectedAuton + 1) % AUTON_COUNT;
      if (selectedAuton < autonScroll) autonScroll = selectedAuton;
      if (selectedAuton >= autonScroll + AUTON_ROWS)
        autonScroll = selectedAuton - AUTON_ROWS + 1;
      controller_1.rumble(".");
    }
    prevAutonBtn = ab;

    bool touching = Brain.Screen.pressing();
    if (touching && !prevTouch) handle_touch(Brain.Screen.xPosition(), Brain.Screen.yPosition());
    prevTouch = touching;

    tick_auton_animation();

    Brain.Screen.setPenColor(vex::color::black);
    Brain.Screen.setFillColor(vex::color::black);
    Brain.Screen.drawRectangle(0, 0, 480, 240);

    draw_tab_bar();
    switch (activeTab) {
      case TAB_AUTON:  draw_auton_tab(); break;
      case TAB_DEVICE: draw_device_tab(); break;
      case TAB_SYSTEM: draw_system_tab(); break;
      case TAB_FIELD:  draw_field_tab(); break;
    }
    Brain.Screen.render();
    vex::task::sleep(50);
  }
  return 0;
}

static vex::task* uiTask = nullptr;

void ui_start() {
  if (uiTask == nullptr) uiTask = new vex::task(ui_task_fn);
}
