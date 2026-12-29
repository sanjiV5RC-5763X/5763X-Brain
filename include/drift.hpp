#pragma once
#include "wall_check.hpp"
#include "pros/rtos.hpp"
#include "pros/misc.hpp"
#include <algorithm>
#include <cmath>
namespace drift {
constexpr bool enabled=false; // enable only on verified clear straight segments
constexpr int tile=0; // zero based
inline bool selected(int route,int step){return enabled && route==tile && step==4;}
constexpr double rad=3.141592653589793/180;
template<class Base> bool drive(Base& base,double inches,int power){
  using namespace wall_check;

  auto stop=[&](bool ok){base.drive_set(0,0);return ok;};
  if(!std::isfinite(inches)||power<1||power>127)return stop(false);
  base.drive_set(0,0);
  const double heading=base.drive_imu_get(),x=base.odom_x_get(),y=base.odom_y_get();
  const double angle=base.odom_theta_get()*rad;
  const auto start=pros::millis();
  auto last=start-20u;
  Filter f;
  double bias=0;
  double along=0;
  int settled=0;
  for(;;){
    auto now=pros::millis();
    if(pros::competition::is_disabled()||!pros::competition::is_autonomous()||
       !base.drive_imu_calibrated()||!base.odom_enabled()||now-start>=4500||now-last>90)return stop(false);
    double imu=base.drive_imu_get();
    double h=std::remainder(imu-heading,360.);
    double rem=inches-(base.odom_x_get()-x)*std::sin(angle)-(base.odom_y_get()-y)*std::cos(angle);
    if(!std::isfinite(rem+h)||std::abs(h)>18||std::abs(imu)>1e6)return stop(false);
    if(now-last>=20){
      last=now;
      auto v=read(f,auton,base.odom_x_get(),base.odom_y_get(),base.odom_theta_get());
      double c=std::cos(angle),s=std::sin(angle);
      double cross=(base.odom_x_get()-x+v.x)*c-(base.odom_y_get()-y+v.y)*s;
      bool side=std::abs(c)>.98?v.hasX:std::abs(s)>.98&&v.hasY;
      bias=side?lateral(cross,1):0;
      along=std::clamp(.55*(v.x*s+v.y*c),-.65,.65);
    }
    rem-=along;
    if(std::abs(rem)<.45){
      base.drive_set(0,0);
      if(++settled>=6)return true;
    }else{
      settled=0;
      double limit=std::min({double(power),65.,18.+(now-start)*.22});
      double forward=std::copysign(std::min(limit,std::max(13.,5.*std::abs(rem))),rem);
      double target=bias*(rem>0?1:-1)*std::min(1.,std::abs(rem)/5.);
      double turn=std::clamp(2.*(target-h),-12.,12.);
      auto cmd=[&](double n){return int(std::round(std::clamp(n,-limit,limit)));};
      base.drive_set(cmd(forward+turn),cmd(forward-turn));
    }
    pros::delay(10);
  }
}
}
