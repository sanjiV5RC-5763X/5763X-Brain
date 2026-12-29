#pragma once
#include "pros/motor_group.hpp"
#include <initializer_list>

namespace brain {
// Declare these as global robot subsystems, just like cascade. The display
// reads the actual MotorGroup ports, so it never needs a second port list.
class MotorGroup : public pros::MotorGroup {
 public:
  MotorGroup(const char* title, std::initializer_list<std::int8_t> ports,
             pros::MotorGears gears=pros::MotorGears::invalid,
             pros::MotorUnits units=pros::MotorUnits::invalid)
      : pros::MotorGroup(ports,gears,units), label(title) {
    *tail=this;
    tail=&next;
  }
  MotorGroup(const MotorGroup&)=delete;
  MotorGroup& operator=(const MotorGroup&)=delete;
  ~MotorGroup() {
    auto** link=&first;
    while (*link && *link!=this) link=&(*link)->next;
    if (*link) *link=next;
    if (!next) tail=link;
  }
  static const MotorGroup* head() { return first; }
  const MotorGroup* following() const { return next; }
  const char* const label;
 private:
  MotorGroup* next=nullptr;
  inline static MotorGroup* first=nullptr;
  inline static MotorGroup** tail=&first;
};
}  // namespace brain
