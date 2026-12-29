#pragma once
#include "matchload_config.hpp"

namespace matchload {
enum class Loader { left, right };
struct Waypoint {
  b2b::Pose goal{};
  int max_speed = 127;
  double reverse_in = cfg::reverse_in;
  b2b::Turn turn = b2b::Turn::automatic;
};
struct Path {
  static constexpr int capacity = 6;
  Waypoint points[capacity]{};
  int count = 0;
  bool overflow = false;
  // Queue a move. No robot commands run while the paths are being built.
  void b2b_move(double x, double y, double heading, int max_speed = 127,
                double reverse_in = cfg::reverse_in, b2b::Turn turn = b2b::Turn::automatic) {
    if (count == capacity) {
      overflow = true;
      return;
    }
    points[count++] = {{x, y, heading}, max_speed, reverse_in, turn};
  }
};
struct Pair {
  Path goal, loader;
};
void build_paths(Loader side, int existing, Pair& out);
}  // namespace matchload
