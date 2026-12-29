#pragma once
#include "tri_filter.hpp"
#include "EZ-Template/api.hpp"
#include "pros/distance.hpp"
#include <cstdio>
extern ez::Drive chassis;
namespace wall_check {
constexpr int leftPort=9,rightPort=19,frontPort=21;
static_assert(leftPort!=rightPort && rightPort!=frontPort && leftPort!=frontPort &&
 leftPort!=12 && rightPort!=12 && frontPort!=12);
constexpr Map leftLoader{-128.97,11.44,-132.41,8},
              rightLoader{-11.44,128.97,-132.41,8},
              auton{-70.205,70.205,-130.41,10};
constexpr bool write=false; // matchload only
inline Estimate read(Filter& f,Map map,double x,double y,double h){
 static pros::Distance l(leftPort),r(rightPort),a(frontPort);
 auto get=[](pros::Distance& d){int v=d.get(),q=d.get_confidence();return q>=40&&q<=63?v/25.4:0.;};
 double ranges[]={get(l),get(r),get(a)};
 return f.update(map,x,y,h,ranges);
}
struct Check{
 Filter f;unsigned began,last; double x,y,h;bool active=false;
 void cancel(){active=false;}
 void start(unsigned now){
  active=true;began=now;last=now-20;f={};
  x=chassis.odom_x_get();y=chassis.odom_y_get();h=chassis.odom_theta_get();
 }
};
inline Check check;
inline void sample(unsigned now,bool left){
 auto& w=check;if(!w.active)return;
 double x=chassis.odom_x_get(),y=chassis.odom_y_get(),h=chassis.odom_theta_get();
 if(now-w.began>=120||!chassis.odom_enabled()||!chassis.drive_imu_calibrated()||
 !std::isfinite(x+y+h+w.x+w.y+w.h)||std::hypot(x-w.x,y-w.y)>.15||
 std::abs(std::remainder(h-w.h,360.))>.65){w.cancel();return;}
 if(now-w.last<20)return;
 w.last=now;auto v=read(w.f,left?leftLoader:rightLoader,x,y,h);
 if(!v.hasX&&!v.hasY)return;
 w.cancel();
 auto limit=[](double d){return std::abs(d)<.25?0.:std::clamp(.55*d,-.65,.65);};
 double dx=limit(v.x),dy=limit(v.y);
 if(write){if(dx)chassis.odom_x_set(x+dx);if(dy)chassis.odom_y_set(y+dy);}
 std::printf("wall %s dx %.2f dy %.2f\n",write?"live":"preview",dx,dy);
}
}
