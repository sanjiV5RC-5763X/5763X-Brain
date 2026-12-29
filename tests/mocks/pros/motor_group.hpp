#pragma once
#include <vector>
#include <cstdint>
namespace pros {
enum class MotorGears { invalid };
enum class MotorUnits { invalid };
struct Motor {
  int port;
  int get_port() const { return port; }
};
struct MotorGroup {
  std::vector<std::int8_t> ports;
  MotorGroup(std::initializer_list<std::int8_t> ids, MotorGears, MotorUnits) : ports(ids) {}
  std::int8_t size() const { return ports.size(); }
  std::int8_t get_port(std::uint8_t idx) const { return ports.at(idx); }
};
}
