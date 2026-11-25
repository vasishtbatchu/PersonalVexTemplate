#pragma once

// Angle + output-shaping helpers shared across the template.
//
// NOTE: to_rad / to_deg / clamp are deliberately double-ONLY, with no float
// overload. They used to have both, which compiled under g++ but broke on the
// VEX clang toolchain: clang's <math.h> gives fabs() only a double form, so an
// expression like `fabs(someFloat) * someFloat` is double there and float under
// g++ -- making `clamp(float, double, double)` ambiguous between the two
// overloads. One overload per name means float arguments simply promote and a
// call can never be ambiguous. Do not re-add float versions.

float reduce_0_to_360(float angle);

float reduce_negative_180_to_180(float angle);

float reduce_negative_90_to_90(float angle);

double to_rad(double angle_deg);

double to_deg(double angle_rad);

double clamp(double input, double min, double max);

double reduce_0_to_2pi(double angle_rad);

double reduce_negative_pi_to_pi(double angle_rad);

int sgn(double value);

bool is_reversed(double input);

float to_volt(float percent);

int to_port(int port);

float deadband(float input, float width);

bool is_line_settled(float desired_X, float desired_Y, float desired_angle, float current_X, float current_Y);

float left_voltage_scaling(float drive_output, float heading_output);

float right_voltage_scaling(float drive_output, float heading_output);

float clamp_min_voltage(float drive_output, float drive_min_voltage);
