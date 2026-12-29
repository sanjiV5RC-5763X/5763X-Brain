#pragma once
#include "b2b_path.hpp"

namespace matchload::cfg {
// Align the robot by hand before starting. Each side can use its own frame.
// +X right, +Y forward, clockwise angles. The frame is set once per start.
constexpr b2b::Pose left_start{0, 0, 0};
constexpr b2b::Pose right_start{0, 0, 0};
constexpr double track_in = 16.0;
constexpr double wheel_diameter_in = 3.25;
constexpr double wheel_rpm = 450;
constexpr double reverse_in = 12.0;
constexpr int speed_percent[] = {60, 50, 40, 35, 30, 25};  // command limits by existing stacks
constexpr unsigned waypoint_timeout_ms = 6500;
constexpr int stick_deadband = 12;  // out of 127, on every axis

// Absolute degrees at the motor shafts. Both sides must have positive-up signs.
// Power on with the lift at pickup height. Zeroing never happens on B+Down.
constexpr bool closed_output = true;
constexpr double pickup = 0, carry = 32, first_height = 174, increment = 104, lower_by = 16;
constexpr double min_deg = -3, max_deg = 800, mismatch_deg = 3;
constexpr double tolerance_deg = 0.9;
constexpr int lift_rpm = 200;
constexpr unsigned lift_settle_ms = 60, lift_timeout_ms = 1800;
constexpr unsigned grip_ms = 100, raise_delay_ms = 200;
constexpr unsigned before_open_ms = 80, release_ms = 120;

// Tune using readings with the claw open. A clear sample is required after release.
constexpr int stack_mm = 45, clear_mm = 70;
constexpr double loader_zone_in = 8.0;  // radius around the last RETURN waypoint
constexpr unsigned confirm_ms = 40, pickup_timeout_ms = 1600;
constexpr int last_existing = 5;  // selects the third and final placement
static_assert(speed_percent[0] <= 100 && speed_percent[0] > speed_percent[1] &&
              speed_percent[1] > speed_percent[2] && speed_percent[2] > 0);
static_assert(stick_deadband >= 0 && stick_deadband < 127 && stack_mm > 0 && clear_mm > stack_mm);
static_assert(first_height + last_existing * increment <= max_deg &&
              first_height - lower_by >= pickup);
static_assert(lift_rpm > 0 && lift_rpm <= 200 && tolerance_deg > 0 &&
              tolerance_deg < (carry - pickup) / 2);
 // namespace matchload::cfg
}