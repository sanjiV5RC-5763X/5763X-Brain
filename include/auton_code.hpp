#pragma once
#include "route_types.hpp"

// Edit the six routines here. The Brain draws and executes these same commands.
// Distances are inches. Angles are absolute degrees, positive clockwise.
// A true third argument to drive or turn requests quick chaining.
namespace routes {
inline constexpr Step driveSteps[] = {
  lift(800), waitMs(100),
  leftSwing(90, 127, 25, true),
  drive(12), drive(-12, 80),
  turn(35), drive(33),
  turn(180), drive(23), drive(-18),
  turn(130), drive(38),
  turn(-90), drive(25)
};

inline constexpr Step turnSteps[] = {
  lift(800), waitMs(100),
  drive(10), drive(-10), turn(45), drive(20),
  turn(20, 90, false, true), drive(10)
};

inline constexpr Step scanSteps[] = {
  drive(24), turn(45), turn(-45), turn(0), drive(-24)
};

inline constexpr Step speedSteps[] = {
  ramp(24, 30, 6), turn(45), turn(-45), turn(0), ramp(-24, 30, -6)
};

inline constexpr Step swingSteps[] = {
  leftSwing(90)
};

inline constexpr Step chainSteps[] = {
  drive(24), turn(45, 90, true), turn(-45, 90, true), turn(0), drive(-24)
};

inline constexpr Route all[] = {
  route("Drive", driveSteps), route("Turn", turnSteps),
  route("Scan", scanSteps), route("Speed", speedSteps),
  route("Swing", swingSteps), route("Chain", chainSteps)
};
}  // namespace routes
