#pragma once
#include <cstddef>

namespace routes {
enum class Kind { Lift, Wait, Drive, Turn, Swing, Ramp };
struct Step {
  Kind kind;
  double target;
  int speed = 127;
  double split = 0;     // Signed switch distance on a ramp.
  int other = 0;        // Opposite speed on a swing, final speed on a ramp.
  bool chain = false;
  bool slew = false;
  bool right = false;
};

constexpr Step lift(double position, int rpm = 127) {
  return {Kind::Lift, position, rpm};
}
constexpr Step waitMs(int ms) { return {Kind::Wait, double(ms)}; }
constexpr Step drive(double inches, int power = 127, bool chain = false, bool slew = true) {
  return {Kind::Drive, inches, power, 0, 0, chain, slew};
}
constexpr Step turn(double degrees, int power = 90, bool chain = false, bool slew = false) {
  return {Kind::Turn, degrees, power, 0, 0, chain, slew};
}
constexpr Step leftSwing(double degrees, int power = 127, int opposite = 0, bool chain = false) {
  return {Kind::Swing, degrees, power, 0, opposite, chain};
}
constexpr Step rightSwing(double degrees, int power = 127, int opposite = 0, bool chain = false) {
  return {Kind::Swing, degrees, power, 0, opposite, chain, false, true};
}
constexpr Step ramp(double inches, int power, double changeAt, int finalPower = 127) {
  return {Kind::Ramp, inches, power, changeAt, finalPower, false, true};
}

struct Route {
  const char* name;
  const Step* steps;
  int count;
};
template<std::size_t N>
constexpr Route route(const char* name, const Step (&steps)[N]) {
  return {name, steps, static_cast<int>(N)};
}
constexpr bool valid(Step s) {
  if (!(s.target >= -10000 && s.target <= 60000)) return false;
  if (s.kind == Kind::Wait) return s.target >= 0 && s.target == int(s.target);
  if (s.kind == Kind::Lift) return s.speed >= 1 && s.speed <= 600;
  if (s.speed < 1 || s.speed > 127 || s.target > 10000) return false;
  if (s.kind == Kind::Swing) return s.other >= 0 && s.other < s.speed;
  if (s.kind == Kind::Ramp)
    return s.other >= 1 && s.other <= 127 &&
           ((s.split > 0 && s.split < s.target) || (s.split < 0 && s.split > s.target));
  return s.kind != Kind::Drive || s.target != 0;
}
constexpr bool valid(Route r) {
  if (r.count < 1 || r.count > 256 || r.steps[r.count-1].chain) return false;
  int n = 0;
  while (r.name[n]) if (++n > 8) return false;
  if (!n) return false;
  for (int i = 0; i < r.count; ++i)
    if (!valid(r.steps[i])) return false;
  return true;
}
}  // namespace routes
