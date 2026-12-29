#include "main.h"
#include "matchload.hpp"
#include "wall_check.hpp"
#include "robot_ports.hpp"
#include "matchload_paths.hpp"
#include "b2b.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace matchload {
namespace {
using Ms = std::uint32_t;
enum class Stage { drive, menu, grip, carry, outbound, lower, release, returning, pickup };
struct Keys {
  bool b = false, down = false, up = false, left = false, right = false;
  bool arrows() const { return up || down || left || right; }
};
bool read_controls(Keys& k, bool& moved) {
  if (master.is_connected() != 1) return false;
  auto button = [](auto id, bool& out) {
    const auto v = master.get_digital(id);
    out = v == 1;
    return v == 0 || v == 1;
  };
  if (!button(DIGITAL_B, k.b) || !button(DIGITAL_DOWN, k.down) || !button(DIGITAL_UP, k.up) ||
      !button(DIGITAL_LEFT, k.left) || !button(DIGITAL_RIGHT, k.right))
    return false;
  moved = false;
  for (auto axis : {ANALOG_LEFT_X, ANALOG_LEFT_Y, ANALOG_RIGHT_X, ANALOG_RIGHT_Y}) {
    const auto v = master.get_analog(axis);
    if (v < -127 || v > 127) return false;
    if (std::abs(v) > cfg::stick_deadband) moved = true;
  }
  return true;
}
bool valid_mm(int mm) { return mm > 0 && mm <= 9999; }
int power(int n) { return (127 * cfg::speed_percent[n] + 50) / 100; }
int limit(const Waypoint& w, int n) { return w.max_speed < power(n) ? w.max_speed : power(n); }
bool drive_ready() {
  const auto imu = pros::c::imu_get_status(robot_ports::imu);
  if (imu == pros::E_IMU_STATUS_ERROR || (imu & pros::E_IMU_STATUS_CALIBRATING) ||
      !chassis.drive_imu_calibrated() || !chassis.odom_enabled())
    return false;
  for (auto port : {robot_ports::leftFront, robot_ports::leftBack, robot_ports::rightFront,
                    robot_ports::rightBack})
    if (pros::c::get_plugged_type(robot_ports::physical(port)) != pros::c::E_DEVICE_MOTOR)
      return false;
  return true;
}
b2b::MoveSettings settings(const Waypoint& w) {
  b2b::MoveSettings s;
  s.track_in = cfg::track_in;
  s.wheel_rpm = cfg::wheel_rpm;
  s.wheel_diameter_in = cfg::wheel_diameter_in;
  s.reverse_in = w.reverse_in;
  s.turn = w.turn;
  s.timeout_ms = cfg::waypoint_timeout_ms;
  return s;
}

struct Macro {
  // This object and all its motor commands run inside opcontrol. No worker task.
  Stage stage = Stage::drive;
  Loader side = Loader::left;
  int selection = 0, existing = 0;
  Keys prev{};
  bool lock_keys = true, drain_arrows = false, saved_curves = true, offline = false;
  bool lift_zeroed = false, keep_claw = false, field = false;
  const char* note = nullptr;
  Ms note_at = 0, last_lcd = 0;
  char last_rows[3][17]{};
  int next_row = 0;
  Pair paths{};
  b2b::Motion motion{chassis};
  int index = 0;
  bool leg_done = false, rolling = false, raised = false, clear_seen = false;
  bool settled = false, confirming = false;
  double target = 0;
  Ms entered = 0, first_power = 0, last_step = 0, lift_started = 0, in_range = 0, seen = 0;
  pros::motor_brake_mode_e_t brake = pros::E_MOTOR_BRAKE_COAST;

  bool active() const { return stage != Stage::drive && stage != Stage::menu; }
  void enter(Stage next, Ms now) {
    if (next == Stage::release) wall_check::check.start(now);
    else wall_check::check.cancel();
    stage = next;
    entered = now;
  }
  void notice(const char* msg, Ms now) {
    note = msg;
    note_at = now;
    std::printf("Matchload: %s\n", msg);
  }
  // Returning to driver clears just the three text rows this feature owns.
  // The supplied stock driver screen has no custom text.
  void screen(Ms now) {
    if (now - last_lcd < 55) return;
    char lines[3][17]{};
    if (stage != Stage::drive) {
      const char* desc = "LOADER / STACKS";
      if (active()) {
        switch (stage) {
          case Stage::grip:
            desc = "Gripping";
            break;
          case Stage::carry:
            desc = "Lift to carry";
            break;
          case Stage::outbound:
            desc = leg_done ? "Lift at goal" : "To goal";
            break;
          case Stage::lower:
            desc = "Lowering";
            break;
          case Stage::release:
            desc = "Releasing";
            break;
          case Stage::returning:
            desc = "To loader";
            break;
          case Stage::pickup:
            desc = "Check stack";
            break;
          default:
            break;
        }
      }
      std::snprintf(lines[0], 17, "%s", desc);
      std::snprintf(lines[1], 17, "%s  Stacks %d", side == Loader::left ? "Left" : "Right",
                    active() ? existing : selection);
      if (stage == Stage::menu) {
        // Show the live sensor reading for setup without changing the driver screen.
        int mm = distance_sensor.get();
        char range[7];
        if (!valid_mm(mm))
          std::strcpy(range, "ERR");
        else if (mm == 9999)
          std::strcpy(range, "--");
        else
          std::snprintf(range, sizeof(range), "%dmm", mm);
        std::snprintf(lines[1], 17, "%s S%d %s", side == Loader::left ? "Left" : "Right", selection,
                      range);
      }
      const char* prompt =
          active() ? "Stick to stop" : (note && now - note_at < 2200 ? note : "B+Down GO  B Out");
      std::snprintf(lines[2], 17, "%s", prompt);
    }
    for (int i = 0; i < 3; ++i) {
      const int row = (next_row + i) % 3;
      if (!std::strcmp(last_rows[row], lines[row])) continue;
      char padded[17];
      std::snprintf(padded, sizeof(padded), "%-16.16s", lines[row]);
      last_lcd = now;
      if (master.set_text(row, 0, padded) == 1) {
        std::strcpy(last_rows[row], lines[row]);
        next_row = (row + 1) % 3;
      }
      break;
    }
  }
  void go_manual() {
    wall_check::check.cancel();
    if (active()) {
      motion.cancel();
      lift.brake();
      chassis.drive_brake_set(brake);
    }
    stage = Stage::drive;
    lock_keys = true;
    drain_arrows = prev.arrows();
    note = nullptr;
  }
  void fault(const char* why) {
    go_manual();
    std::printf("Matchload stopped: %s\n", why);
    if (master.is_connected() == 1) master.rumble("--");
  }
  bool write_claw(bool closed) {
    if (claw.set_value(closed == cfg::closed_output) != 1) {
      fault("Claw output");
      return false;
    }
    keep_claw = closed;
    return true;
  }
  double height() const { return cfg::first_height + existing * cfg::increment; }
  bool positions(double& right, double& left) const {
    right = lift.get_position(0);
    left = lift.get_position(1);
    return std::isfinite(right) && std::isfinite(left) && right >= cfg::min_deg &&
           right <= cfg::max_deg && left >= cfg::min_deg && left <= cfg::max_deg &&
           std::abs(right - left) <= cfg::mismatch_deg;
  }
  bool command_lift(double angle, Ms now) {
    if (!(angle >= cfg::min_deg && angle <= cfg::max_deg) ||
        lift.move_absolute(angle, cfg::lift_rpm) != 1) {
      fault("Lift command");
      return false;
    }
    target = angle;
    lift_started = now;
    settled = false;
    return true;
  }
  bool monitor_lift(Ms now, bool& ready) {
    double r, l;
    if (!positions(r, l)) {
      fault("Lift position");
      return false;
    }
    if (std::abs(r - target) > cfg::tolerance_deg || std::abs(l - target) > cfg::tolerance_deg)
      settled = false;
    else if (!settled) {
      settled = true;
      in_range = now;
    }
    ready = settled && now - in_range >= cfg::lift_settle_ms;
    if (!ready && now - lift_started >= cfg::lift_timeout_ms) {
      fault("Lift timeout");
      return false;
    }
    return true;
  }

  // Preflight both halves before touching a motor or the claw for this cycle.
  const char* prepare() {
    build_paths(side, existing, paths);
    if (!paths.goal.count || !paths.loader.count) return "Fill both paths";
    for (const Path* p : {&paths.goal, &paths.loader}) {
      if (p->overflow) return "Too many moves";
      for (int i = 0; i < p->count; ++i) {
        const auto& w = p->points[i];
        if (!b2b::valid_pose(w.goal.x, w.goal.y, w.goal.heading) || w.max_speed < 1 ||
            w.max_speed > 127 || !b2b::detail::allowed(settings(w), limit(w, existing)))
          return "Bad path";
      }
    }
    if (!lift_zeroed) return "Check lift zero";
    double r, l;
    if (!positions(r, l)) return "Check lift";
    if (!drive_ready() ||
        !b2b::valid_pose(chassis.odom_x_get(), chassis.odom_y_get(), chassis.drive_imu_get()))
      return "Check drive/IMU";
    if (!valid_mm(distance_sensor.get())) return "Check sensor";
    return nullptr;
  }
  void start(Ms now) {
    existing = selection;
    if (auto why = prepare()) {
      notice(why, now);
      return;
    }
    const auto pose = side == Loader::left ? cfg::left_start : cfg::right_start;
    if (!b2b::valid_pose(pose.x, pose.y, pose.heading)) {
      notice("Bad start pose", now);
      return;
    }
    field = pros::competition::is_connected();
    brake = chassis.drive_brake_get();
    last_step = now;
    enter(Stage::grip, now);
    chassis.drive_set(0, 0);
    chassis.drive_brake_set(pros::E_MOTOR_BRAKE_BRAKE);
    lift.brake();
    chassis.odom_xyt_set(pose.x, pose.y, pose.heading);
    if (!write_claw(true)) return;  // first stack already in hand
  }
  const Path& current() const { return stage == Stage::outbound ? paths.goal : paths.loader; }
  bool advance(b2b::Result status) {
    while (status == b2b::Result::done) {
      if (++index >= current().count) {
        leg_done = true;
        if (!rolling) {
          fault("No drive motion");
          return false;
        }
        return true;
      }
      const auto& w = current().points[index];
      status = motion.start_move(w.goal, limit(w, existing), settings(w), b2b::Mode::driver);
    }
    if (status != b2b::Result::running) {
      std::printf("Matchload waypoint %d, B2B result %d\n", index + 1, int(status));
      fault("B2B failed");
      return false;
    }
    return true;
  }
  bool drive_step() {
    if (leg_done) return true;
    auto r = motion.tick();
    if (!rolling && motion.powered()) {
      rolling = true;
      first_power = pros::millis();
    }
    return advance(r);
  }
  void begin_leg(Stage next, Ms now) {
    enter(next, now);
    index = -1;
    leg_done = rolling = raised = clear_seen = false;
    if (advance(b2b::Result::done)) drive_step();
  }
  void stop_for_pickup(Ms now, bool detected) {
    motion.cancel();
    enter(Stage::pickup, now);
    confirming = detected;
    seen = now;
  }
  void pickup_step(Ms now, bool ready) {
  // Finish after the final placement.
  if (existing == cfg::last_existing) {
    if (ready) go_manual();
    return;
  }

  if (now - entered >= cfg::pickup_timeout_ms) {
    fault("No stable stack");
    return;
  }

  const int mm = distance_sensor.get();

  if (!valid_mm(mm)) {
    fault("Distance sensor");
    return;
  }

  if (mm >= cfg::clear_mm) clear_seen = true;

  if (mm > cfg::stack_mm || !clear_seen) {
    if (confirming) fault("Stack lost");
    return;
  }

  if (!confirming) {
    confirming = true;
    seen = now;
  }

  if (!ready || now - seen < cfg::confirm_ms) return;

  ++existing;

  if (auto why = prepare()) {
    fault(why);
    return;
  }

  const int recheck = distance_sensor.get();

  if (!valid_mm(recheck) || recheck > cfg::stack_mm) {
    fault("Stack moved");
    return;
  }

  if (write_claw(true)) enter(Stage::grip, now);
}
  void step(Ms now) {
    if (now - last_step > 100) {
      fault("Loop overrun");
      return;
    }
    last_step = now;
    if (!drive_ready()) {
      fault("Drive/IMU/odom");
      return;
    }
    bool ready = false;
    if (stage != Stage::grip && !monitor_lift(now, ready)) return;
    switch (stage) {
      case Stage::grip:
        if (now - entered >= cfg::grip_ms && command_lift(cfg::carry, now))
          enter(Stage::carry, now);
        break;
      case Stage::carry:
        if (ready) begin_leg(Stage::outbound, now);
        break;
      case Stage::outbound:
        if (!drive_step()) return;
        if (rolling && !raised && pros::millis() - first_power >= cfg::raise_delay_ms) {
          if (!command_lift(height(), now)) return;
          raised = true;
          ready = false;
        }
        if (leg_done && raised && ready && command_lift(height() - cfg::lower_by, now))
          enter(Stage::lower, now);
        break;
      case Stage::lower:
        if (ready && now - in_range >= cfg::lift_settle_ms + cfg::before_open_ms &&
            write_claw(false))
          enter(Stage::release, now);
        break;
      case Stage::release:
        if (now - entered < cfg::release_ms) wall_check::sample(now, side == Loader::left);
        if (now - entered >= cfg::release_ms && command_lift(cfg::pickup, now))
          begin_leg(Stage::returning, now);
        break;
      case Stage::returning: {
        const int mm = distance_sensor.get();
        if (!valid_mm(mm)) {
          fault("Distance sensor");
          return;
        }
        if (mm >= cfg::clear_mm) clear_seen = true;
        const auto& last = paths.loader.points[paths.loader.count - 1].goal;
        const double dist =
            std::hypot(chassis.odom_x_get() - last.x, chassis.odom_y_get() - last.y);
        if (clear_seen && rolling && index == paths.loader.count - 1 &&
            dist <= cfg::loader_zone_in && mm <= cfg::stack_mm) {
          // Stop on the first hit. Confirm it with fresh samples while stationary.
          stop_for_pickup(now, true);
        } else if (drive_step() && leg_done)
          stop_for_pickup(now, false);
        break;
      }
      case Stage::pickup:
        pickup_step(now, ready);
        break;
      default:
        break;
    }
  }

  void controls(Keys k, bool moved, Ms now) {
    const Keys old = prev;
    prev = k;
    if (!k.arrows()) drain_arrows = false;
    if (active()) {
      if (moved)
        go_manual();
      else if (field != bool(pros::competition::is_connected()))
        fault("Field mode changed");
      else
        step(now);
      return;
    }
    // B and Down singles resolve on release. Both orders of the chord win.
    // A chord in normal driver mode never opens the menu or starts a motion.
    if (lock_keys) {
      if (!k.b && !k.down) lock_keys = false;
      return;
    }
    if (k.b && k.down) {
      lock_keys = true;
      if (stage == Stage::menu) {
        if (moved)
          notice("Center sticks", now);
        else
          start(now);
      }
      return;
    }
    if (old.b && !k.b) {
      if (stage == Stage::menu)
        go_manual();
      else {
        stage = Stage::menu;
        note = nullptr;
        lock_keys = k.down;
      }
      return;
    }
    if (stage != Stage::menu || k.b) return;
    if (k.left && !old.left) side = Loader::left;
    if (k.right && !old.right) side = Loader::right;
    if (k.up && !old.up && selection < cfg::last_existing) ++selection;
    if (!k.down && old.down && selection > 0) --selection;
    if (k.arrows() || old.down) note = nullptr;
  }

  bool update() {
    const Ms now = pros::millis();
    Keys k;
    bool moved = false;
    if (pros::competition::is_disabled() || pros::competition::is_autonomous() ||
        !read_controls(k, moved)) {
      if (!offline) {
        go_manual();
        chassis.drive_set(0, 0);
        lift.brake();
        offline = true;
      }
      return false;
    }
    offline = false;
    controls(k, moved, now);
    const bool curves = saved_curves && stage == Stage::drive && !drain_arrows;
    if (chassis.opcontrol_curve_buttons_toggle_get() != curves)
      chassis.opcontrol_curve_buttons_toggle(curves);
    screen(now);
    return !active();
  }
};
Macro& state() {
  static Macro m;
  return m;
}
}  // namespace

void initialize_at_pickup() {
  state().lift_zeroed = lift.set_encoder_units_all(pros::MotorUnits::degrees) == 1 &&
                        lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD) == 1 &&
                        lift.tare_position_all() == 1;
}
void driver_enter() {
  auto& m = state();
  m.go_manual();
  m.prev = {};
  m.drain_arrows = false;
  m.saved_curves = chassis.opcontrol_curve_buttons_toggle_get();
  m.offline = false;
  lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
}
void leave_driver() {
  auto& m = state();
  m.go_manual();
  chassis.opcontrol_curve_buttons_toggle(m.saved_curves);
  // The opcontrol loop may no longer run to clear the LCD on disable.
  if (master.is_connected() == 1 && master.clear() == 1) {
    std::memset(m.last_rows, 0, sizeof(m.last_rows));
  }
}
bool update() { return state().update(); }
bool configuring() { return state().stage == Stage::menu; }
bool arrow_keys_reserved() { return configuring() || state().drain_arrows; }
void manual_claw(bool l1_held) {
  // On stick cancellation keep a carried stack until L1 is pressed and released.
  // Otherwise L1 remains the original hold-to-close button.
  auto& m = state();
  if (l1_held) m.keep_claw = false;
  if (!m.keep_claw) claw.set_value(l1_held == cfg::closed_output);
}
}  // namespace matchload
