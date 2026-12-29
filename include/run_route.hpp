#pragma once
#include "route_types.hpp"
#include "main.h"
#include "drift.hpp"
namespace routes {
// Use the same command dispatcher for EZ-Template and the test doubles.
template<class Chassis, class Lift, class Delay, class Side, class Inches>
void runRoute(Route route, Chassis& base, Lift& liftMotor, Delay delay,
              Side left, Side right, Inches toLength,int routeIndex=-1) {
  for (int i=0; i<route.count; ++i) {
    const Step& s=route.steps[i];
    switch (s.kind) {
      case Kind::Lift: liftMotor.move_absolute(s.target, s.speed); continue;
      case Kind::Wait: delay(int(s.target)); continue;
      case Kind::Swing:
        base.pid_swing_set(s.right ? right : left, s.target, s.speed, s.other);
        break;
      case Kind::Turn:
        if (s.slew) base.pid_turn_set(s.target, s.speed, true);
        else base.pid_turn_set(s.target, s.speed);
        break;
      case Kind::Drive:
      case Kind::Ramp:
        if (s.kind==Kind::Drive && !s.chain && (i==0 || !route.steps[i-1].chain)
            && drift::selected(routeIndex,i)) {
          if (!drift::drive(base,s.target,s.speed)) return;
          continue;
        }
        base.pid_drive_set(s.target, s.speed, s.slew);
        if (s.kind==Kind::Ramp) {
          base.pid_wait_until(toLength(s.split));
          base.pid_speed_max_set(s.other);
        }
        break;
    }
    if (s.chain) base.pid_wait_quick_chain();
    else base.pid_wait();
  }
}
}  // namespace routes
