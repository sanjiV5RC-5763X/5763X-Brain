#pragma once
// Include main.h before this header. Designed for EZ-Template 3.2.2 with PROS.
// b2b_move(...) runs one dynamic leg. b2b::run(...) retains the old video replay.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include "b2b_path.hpp"
#include "main.h"

namespace b2b {
struct Settings {
  double track_in = 16.0;  // Effective wheel center separation. Adjust here.
  double wheel_diameter_in = 3.25;
  double wheel_rpm = 450;         // After gearing
  double pace = 0.50;             // 1.0 = video timing, 0.5 = twice the time
  int cycles = 1;                 // First 1..5 complete cycles in source order
  int voltage_cap = 80;           // Absolute EZ drive_set limit, maximum 127
  double free_speed_scale = 1.0;  // Measured top speed / nominal top speed
  double along_gain = 4.0;        // (in/s) per inch
  double heading_gain = 6.0;      // (rad/s) per radian
  double cross_gain = 0.016;      // rad / in^2, multiplied by signed speed
  bool log = false;               // PROS terminal, 20 Hz
};

enum class Result {
  done,
  bad_settings,
  not_ready,
  disabled,
  sensor_error,
  tracking_error,
  loop_overrun,
  timed_out,
  insufficient_time,
  running
};
constexpr double rad = 0.017453292519943295;
inline double bound(double value, double limit) {
  return value < -limit ? -limit : (value > limit ? limit : value);
}
inline double wrap(double degrees) { return std::remainder(degrees, 360.0); }
inline Sample lookup(double pos, int end) {
  if (pos >= end) return path[end];
  const int j = static_cast<int>(pos);
  const auto& a = path[j];
  const auto& b = path[j + 1];
  const float f = static_cast<float>(pos - j);
  return {a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.deg + (b.deg - a.deg) * f,
          a.ips + (b.ips - a.ips) * f, a.radps + (b.radps - a.radps) * f};
}
inline bool valid_pose(double x, double y, double h) {
  return std::isfinite(x) && std::isfinite(y) && std::isfinite(h) && std::abs(x) < 10000 &&
         std::abs(y) < 10000 && std::abs(h) < 1000000;
}

// Call synchronously from autonomous(). No other task may write to the drive.
inline Result run(ez::Drive& d, const Settings& opt = Settings()) {
  auto stop = [&](Result r) {
    d.drive_set(0, 0);
    return r;
  };
  if (!(opt.track_in >= 5 && opt.track_in <= 24 && opt.pace >= 0.2 && opt.pace <= 1.0 &&
        opt.cycles >= 1 && opt.cycles <= 5 && opt.voltage_cap > 0 && opt.voltage_cap <= 127 &&
        opt.wheel_diameter_in >= 1 && opt.wheel_diameter_in <= 8 && opt.wheel_rpm >= 50 &&
        opt.wheel_rpm <= 1000 && opt.free_speed_scale >= 0.3 && opt.free_speed_scale <= 1.5 &&
        opt.along_gain >= 0 && opt.along_gain <= 20 && opt.heading_gain >= 0 &&
        opt.heading_gain <= 30 && opt.cross_gain >= 0 && opt.cross_gain < 1))
    return stop(Result::bad_settings);
  if (!d.drive_imu_calibrated() || !d.odom_enabled()) return stop(Result::not_ready);
  d.drive_set(0, 0);  // release any EZ PID motion
  const double x0 = d.odom_x_get(), y0 = d.odom_y_get(), h0 = d.drive_imu_get();
  const double map_heading = d.odom_theta_get();
  if (!valid_pose(x0, y0, h0) || !std::isfinite(map_heading)) return stop(Result::sensor_error);
  const double sn = std::sin(map_heading * rad), cs = std::cos(map_heading * rad);
  const double top =
      3.14159265359 * opt.wheel_diameter_in * opt.wheel_rpm / 60 * opt.free_speed_scale;
  const int end = cuts[opt.cycles];
  const std::uint32_t start = pros::millis();
  std::uint32_t last = start, next_log = 0;
  int stable = 0;
  if (opt.log)
    std::printf(
        "ms,ref_frame,x,y,deg,ref_x,ref_y,ref_deg,L_target_ips,R_target_ips,L_cmd,R_cmd,L_velocity_"
        "raw,R_velocity_raw\n");
  for (;;) {
    const std::uint32_t now = pros::millis(), elapsed = now - start;
    if (pros::competition::is_disabled() ||
        (pros::competition::is_connected() && !pros::competition::is_autonomous()))
      return stop(Result::disabled);
    const auto tick_ms = now - last;
    if (tick_ms > 100) return stop(Result::loop_overrun);
    last = now;
    if (elapsed > end * 1000.0 / (30.0 * opt.pace) + 500.0) return stop(Result::timed_out);
    const double pos = elapsed * 0.03 * opt.pace;
    const Sample goal = lookup(pos, end);
    const double dx = d.odom_x_get() - x0, dy = d.odom_y_get() - y0,
                 heading = d.drive_imu_get() - h0;
    if (!valid_pose(dx, dy, heading)) return stop(Result::sensor_error);
    const double x = cs * dx - sn * dy, y = sn * dx + cs * dy;
    const double ex = goal.x - x, ey = goal.y - y, eh = wrap(goal.deg - heading);
    const double distance = std::hypot(ex, ey);
    if (distance > 7.0 || std::abs(eh) > 48.0) return stop(Result::tracking_error);
    if (pos >= end) {
      stable = (distance < 1.5 && std::abs(eh) < 5.0) ? stable + 1 : 0;
      if (stable >= 5) return stop(Result::done);
    }
    const double st = std::sin(heading * rad), ct = std::cos(heading * rad);
    const double forward = ex * st + ey * ct, right = ex * ct - ey * st;
    const double ref_v = opt.pace * goal.ips;
    const double v = ref_v * std::cos(eh * rad) + bound(opt.along_gain * forward, 15.0);
    // Signed speed reverses the steering correction when driving backward.
    const double omega = opt.pace * goal.radps +
                         bound(opt.heading_gain * eh * rad + opt.cross_gain * ref_v * right, 2.8);
    const double l = v + 0.5 * opt.track_in * omega, r = v - 0.5 * opt.track_in * omega;
    // Commands are voltage estimates. Scale both by the same factor to keep the turn ratio.
    const double peak = std::fmax(std::abs(l), std::abs(r));
    const double gain = 127.0 / std::fmax(top, 127.0 * peak / opt.voltage_cap);
    const int lc = static_cast<int>(std::lround(l * gain)),
              rc = static_cast<int>(std::lround(r * gain));
    d.drive_set(lc, rc);
    if (opt.log && elapsed >= next_log) {
      next_log = elapsed + 50;
      std::printf("%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d\n",
                  static_cast<unsigned long>(elapsed), pos, x, y, heading, goal.x, goal.y, goal.deg,
                  l, r, lc, rc, static_cast<int>(d.drive_velocity_left()),
                  static_cast<int>(d.drive_velocity_right()));
    }
    pros::delay(10);
  }
}
}  // namespace b2b

// One absolute-field maneuver. No sensor resets or automatic return.
namespace b2b {
enum class Mode { autonomous, driver };

// Cooperative movement: tick once per driver-loop iteration; never sleeps.
class Motion {
  ez::Drive& d;
  MoveSettings s{};
  Mode mode = Mode::autonomous;
  Result result = Result::done;
  Pose start{}, ref{};
  detail::Plan p{};
  int max_speed = 0;
  double x = 0, y = 0, heading = 0, last_imu = 0, imu_heading = 0;
  double top = 0, radius = 0, previous = 0, advance_scale = 1;
  std::uint32_t started = 0, begin = 0, last = 0, next_log = 0, since = 0;
  static constexpr std::uint32_t settle_ms = 80;
  bool settling = false, recenter = false, finishing = false, has_power = false;

  Result stop(Result code) {
    d.drive_set(0, 0);
    result = code;
    return code;
  }
  bool disabled() const {
    if (pros::competition::is_disabled()) return true;
    if (mode == Mode::driver) return pros::competition::is_autonomous();
    return pros::competition::is_connected() && !pros::competition::is_autonomous();
  }

 public:
  explicit Motion(ez::Drive& drive) : d(drive) {}
  bool powered() const { return has_power; }
  void cancel() { stop(Result::disabled); }
  Result start_move(const Pose& target, int speed, const MoveSettings& options = MoveSettings(),
                    Mode requested_mode = Mode::autonomous) {
    stop(Result::done);
    s = options;
    mode = requested_mode;
    max_speed = speed;
    x = target.x;
    y = target.y;
    heading = target.heading;
    has_power = settling = recenter = finishing = false;
    previous = 0;
    advance_scale = 1;
    next_log = since = 0;
    if (!detail::allowed(s, max_speed) || !valid_pose(x, y, heading))
      return stop(Result::bad_settings);
    if (disabled()) return stop(Result::disabled);
    if (!d.drive_imu_calibrated() || !d.odom_enabled()) return stop(Result::not_ready);
    started = pros::millis();
    start = {d.odom_x_get(), d.odom_y_get(), d.odom_theta_get()};
    last_imu = d.drive_imu_get();
    if (!valid_pose(start.x, start.y, start.heading) || !valid_pose(0, 0, last_imu))
      return stop(Result::sensor_error);
    if (std::hypot(x - start.x, y - start.y) <= s.position_tolerance_in &&
        std::abs(wrap(heading - start.heading)) <= s.heading_tolerance_deg)
      return stop(Result::done);
    p = detail::plan(start, target, max_speed, s);
    top = detail::top_speed(s);
    radius = s.track_in * 0.5;
    begin = last = pros::millis();
    if (s.log)
      std::printf("B2B %s, nominal %.3f s, main turn %.2f deg\n",
                  p.separated ? "separate phases" : "blended", p.duration(), p.first_turn);
    if ((begin - started) + p.duration() * 1000.0 + settle_ms > s.timeout_ms)
      return stop(Result::insufficient_time);
    imu_heading = start.heading;
    ref = start;
    return result = Result::running;
  }
  Result tick() {
    if (result != Result::running) return result;
    const std::uint32_t now = pros::millis(), elapsed = now - begin;
    if (disabled()) return stop(Result::disabled);
    if (now - started >= s.timeout_ms) return stop(Result::timed_out);
    const auto tick_ms = now - last;
    if (tick_ms > 100) return stop(Result::loop_overrun);
    last = now;
    const double px = d.odom_x_get(), py = d.odom_y_get(), imu = d.drive_imu_get();
    if (!valid_pose(px, py, imu)) return stop(Result::sensor_error);
    // Anchor raw IMU increments to the field heading at entry. Unwrap across 0/360.
    const double change = wrap(imu - last_imu);
    if (std::abs(change) > 90) return stop(Result::sensor_error);
    imu_heading += change;
    last_imu = imu;
    const double u = std::fmin(p.span, previous + tick_ms * 0.001 * p.cruise * advance_scale);
    p.advance(ref, start.heading, previous, u);
    previous = u;
    const bool final = u >= p.span;
    if (final) {
      ref.x = x;
      ref.y = y;
    }
    const double ex = ref.x - px, ey = ref.y - py;
    const double dist = std::hypot(ex, ey);
    double err = ref.heading - imu_heading;
    if (dist > 7 || (!finishing && std::abs(err) > 48)) return stop(Result::tracking_error);
    if (final) {
      finishing = true;
      err = wrap(heading - imu_heading);
      if (dist <= s.position_tolerance_in && std::abs(err) <= s.heading_tolerance_deg) {
        if (!settling) {
          since = now;
          settling = true;
        }
        d.drive_set(0, 0);
        if (now - since >= settle_ms) return stop(Result::done);
        return Result::running;
      }
      settling = false;
    }
    const double h = imu_heading * rad;
    const double along = ex * std::sin(h) + ey * std::cos(h);
    const double right = ex * std::cos(h) - ey * std::sin(h);
    const auto feed = p.at(std::fmin(p.span, u + s.lead_s * p.cruise));
    double v = feed.ips * std::cos(err * rad) + bound(s.along_gain * along, 18);
    double w = feed.rate + bound(s.heading_gain * err * rad + s.cross_gain * feed.ips * right, 3.3);
    if (final) {
      // If lateral error remains once the path ends, steer toward the point
      // using the nearer of forward and reverse. Then recover the final heading.
      if (dist > s.position_tolerance_in && elapsed > p.duration() * 1000.0 + 110) recenter = true;
      if (dist <= s.position_tolerance_in * 0.65) recenter = false;
      if (recenter) {
        const double aim = std::remainder(std::atan2(ex, ey) / rad - imu_heading, 180.0);
        v = std::abs(aim) > 42 ? 0 : bound(s.along_gain * along, 10);
        w = bound(s.heading_gain * aim * rad, 2.7);
      } else {
        v = dist <= s.position_tolerance_in ? 0 : bound(s.along_gain * along, 10);
        w = bound(s.heading_gain * err * rad, 2.7);
      }
    }
    // Positive yaw means left side faster. Preserve the ratio when saturated.
    const double left = v + radius * w, right_speed = v - radius * w;
    const double peak = std::fmax(std::abs(left), std::abs(right_speed));
    const double gain = 127.0 / std::fmax(top, 127.0 * peak / max_speed);
    // Slow the path clock while the wheel commands saturate. The hard timeout
    // still runs on the wall clock, including when the robot is stalled.
    advance_scale = std::fmax(0.30, gain * top / 127.0);
    const int l = static_cast<int>(std::lround(left * gain));
    const int r = static_cast<int>(std::lround(right_speed * gain));
    d.drive_set(l, r);
    has_power = has_power || l != 0 || r != 0;
    if (s.log && elapsed >= next_log) {
      next_log = elapsed + 50;
      std::printf("B2B %lu ms pose %.2f %.2f %.1f ref %.2f %.2f %.1f cmd %d %d\n",
                  static_cast<unsigned long>(elapsed), px, py, imu_heading, ref.x, ref.y,
                  ref.heading, l, r);
    }
    return Result::running;
  }
};

inline Result move(ez::Drive& d, double x, double y, double heading, int max_speed,
                   const MoveSettings& s = MoveSettings()) {
  Motion motion(d);
  Result result = motion.start_move({x, y, heading}, max_speed, s);
  while (result == Result::running) {
    result = motion.tick();
    if (result == Result::running) pros::delay(10);
  }
  return result;
}
}  // namespace b2b

#ifndef B2B_NO_GLOBAL
extern ez::Drive chassis;
inline b2b::Result b2b_move(double x, double y, double final_heading, int max_speed,
                            const b2b::MoveSettings& settings = b2b::MoveSettings()) {
  return b2b::move(chassis, x, y, final_heading, max_speed, settings);
}
#endif
