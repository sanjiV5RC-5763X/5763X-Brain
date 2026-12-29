#pragma once
#include <cstdint>

namespace robot_ports {
// Signed PROS port numbers. Negative values reverse the motor direction.
// The display uses the same assignments as the motor constructors.
constexpr std::int8_t leftFront = 2, leftBack = 1, rightFront = -12, rightBack = -11;
constexpr std::int8_t right = -15, left = 5;
constexpr std::uint8_t imu = 16;
constexpr std::uint8_t distance = 13;
constexpr std::uint8_t toggle = 1;
constexpr std::uint8_t claw = 20;
constexpr char clawAdi = 'A';
struct MotorLabel {
  int port;
  const char* name;
};
// Optional position labels only. Group membership comes from actual motor objects.
constexpr MotorLabel labels[] = {
    {leftFront, "L front"}, {leftBack, "L back"}, {rightFront, "R front"}, {rightBack, "R back"},
    {right, "R top"}, {left, "R bottom"}, {toggle, "toggle"}
};
constexpr int physical(int port) { return port < 0 ? -port : port; }
constexpr const char* labelFor(int port) {
  for (auto entry : labels) if (physical(entry.port)==port) return entry.name;
  return "Motor";
}
}  // namespace robot_ports
