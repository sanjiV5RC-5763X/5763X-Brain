#pragma once
#include "auton_code.hpp"
#include <cmath>

namespace routes {
inline constexpr int routeCount = sizeof(all) / sizeof(Route);
static_assert(routeCount == 6, "The Tiles screen has six slots");
static_assert([]{
  for (auto r : all) if (!valid(r)) return false;
  return true;
}(), "Check auton labels, speeds, distances, ramp splits and the last wait of each routine");

struct Pose { double x=0, y=0, h=0; };
constexpr double track=12.0;  // Estimate for swing arcs only, in inches.
constexpr double degToRad=0.017453292519943295;
inline double delta(double d) {
  d=std::fmod(d,360.);
  return d>180 ? d-360 : d< -180 ? d+360 : d;
}
inline bool reverse(Pose p, Step s) {
  if (s.kind==Kind::Swing) return (delta(s.target-p.h)<0) != s.right;
  return (s.kind==Kind::Drive || s.kind==Kind::Ramp) && s.target<0;
}
inline Pose advance(Pose p, Step s, double f) {
  double a=p.h*degToRad;
  if (s.kind==Kind::Drive || s.kind==Kind::Ramp) {
    if (s.kind==Kind::Ramp) {
      double q=s.split/s.target, t=q*s.other/(q*s.other+(1-q)*s.speed);
      f=f<t ? q*f/t : q+(1-q)*(f-t)/(1-t);
    }
    p.x+=s.target*f*std::sin(a);
    p.y+=s.target*f*std::cos(a);
  } else if (s.kind==Kind::Turn || s.kind==Kind::Swing) {
    p.h+=delta(s.target-p.h)*f;
    if (s.kind==Kind::Swing) {
      double radius=(s.right ? -0.5 : 0.5)*track*(s.speed+s.other)/(s.speed-s.other);
      p.x+=radius*(std::cos(a)-std::cos(p.h*degToRad));
      p.y+=radius*(std::sin(p.h*degToRad)-std::sin(a));
    }
  }
  return p;
}
// Only playback uses these estimates. The robot uses EZ-Template PID waits.
inline int duration(Pose p, Step s) {
  if (s.kind==Kind::Wait) return int(s.target);
  if (s.kind==Kind::Lift) return 0; // move_absolute returns while the lift is moving.
  const int settle=s.chain ? 80 : 250;
  if (s.kind==Kind::Turn || s.kind==Kind::Swing) {
    double rate = s.kind==Kind::Turn ? 90.0/s.speed : 127.0/(s.speed-s.other);
    return settle+50+int(8*std::abs(delta(s.target-p.h))*rate);
  }
  double first=s.kind==Kind::Ramp ? std::abs(s.split) : std::abs(s.target);
  double weight=first*127/s.speed;
  if (s.kind==Kind::Ramp) weight+=(std::abs(s.target)-first)*127/s.other;
  return settle+int(32*weight);
}
void execute(int index);
void begin();
void run_selected();
}  // namespace routes
