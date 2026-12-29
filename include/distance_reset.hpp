#pragma once
#include <cstdint>
#include "pros/distance.hpp"
namespace distance_reset {
enum class Wall { PositiveX, NegativeX, PositiveY, NegativeY };
struct Mount { double right, forward, angle; }; // inches, clockwise degrees
enum class Status { idle, sampling, invalid, moved, timeout, unstable, disagreement, small, shadow, applied };
struct Window {
  Status status=Status::idle;
  double delta=0;
  void start(std::uint32_t now);
  void cancel(){status=Status::idle;}
  // Keep arguments fixed for a window. b may be null for stationary single-beam tests.
  Status tick(std::uint32_t now,pros::Distance& a,Mount ma,pros::Distance* b,Mount mb,
              Wall wall,double plane,bool write);
 private:
  std::uint32_t began=0,last=0;
  int n=0;
  double x=0,y=0,h=0,data[2][5]{};
};
// Compatibility only. Blocks for ~80 ms. Never use in matchload.
bool apply(pros::Distance&,Mount,Wall,double);
}
