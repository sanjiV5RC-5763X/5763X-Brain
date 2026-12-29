#include "distance_reset.hpp"
#include "EZ-Template/api.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>
extern ez::Drive chassis;
namespace distance_reset {
void Window::start(std::uint32_t now){
  began=last=now; n=0; delta=0; status=Status::sampling;
  x=chassis.odom_x_get(); y=chassis.odom_y_get(); h=chassis.odom_theta_get();
}
Status Window::tick(std::uint32_t now,pros::Distance& a,Mount ma,pros::Distance* b,Mount mb,
                    Wall wall,double plane,bool write){
  if(status!=Status::sampling)return status;
  if(now-began>=120)return status=Status::timeout;
  double X=chassis.odom_x_get(),Y=chassis.odom_y_get(),H=chassis.odom_theta_get();
  if(!chassis.odom_enabled() || !chassis.drive_imu_calibrated() ||
     !std::isfinite(x+y+h+X+Y+H+plane) || std::abs(H)>1e6 || std::abs(h)>1e6)
    return status=Status::invalid;
  if(std::hypot(X-x,Y-y)>.15 || std::abs(std::remainder(H-h,360.))>.65)
    return status=Status::moved;
  if(n && now-last<20)return status;
  last=now;
  bool ax=wall==Wall::PositiveX || wall==Wall::NegativeX;
  int sign=(wall==Wall::PositiveX || wall==Wall::PositiveY)?1:-1;
  constexpr double deg=3.141592653589793/180;
  double centers[2]{},lateral[2]{};
  for(int i=0;i<(b?2:1);++i){
    Mount m=i?mb:ma;
    auto& sensor=i?*b:a;
    double c=std::cos(H*deg),s=std::sin(H*deg),angle=(H+m.angle)*deg;
    double dx=m.right*c+m.forward*s,dy=m.forward*c-m.right*s;
    double beam=ax?std::sin(angle):std::cos(angle);
    double expected=(plane-(ax?X+dx:Y+dy))/beam;
    if(!std::isfinite(expected+beam) || sign*beam<std::cos(9*deg) ||
       expected<8 || expected>60)return status=Status::invalid;
    lateral[i]=(ax?dy:dx)+expected*(ax?std::cos(angle):std::sin(angle));
    int mm=sensor.get(),q=sensor.get_confidence();
    if(mm<=200 || mm>1600 || q<40 || q>63)return status=Status::invalid;
    // Short returns can be wall stacks even if both beams agree.
    if(b && expected-mm/25.4>.65)return status=Status::invalid;
    double residual=beam*(expected-mm/25.4);
    if(std::abs(residual)>(b?2.0:1.25))return status=Status::invalid;
    data[i][n]=residual;
    if(n==4){
      auto p=data[i]; std::sort(p,p+5);
      if(p[4]-p[0]>.65)return status=Status::unstable;
      centers[i]=p[2];
    }
  }
  if(++n<5)return status;
  if(b && (&a==b || std::abs(lateral[0]-lateral[1])<6 ||
           std::abs(centers[0]-centers[1])>.55))return status=Status::disagreement;
  double error=b?(centers[0]+centers[1])/2:centers[0];
  if(std::abs(error)<.35)return status=Status::small;
  delta=std::clamp(error*.6,-.75,.75);
  if(!write)return status=Status::shadow;
  if(ax)chassis.odom_x_set(X+delta);else chassis.odom_y_set(Y+delta);
  return status=Status::applied;
}
bool apply(pros::Distance& a,Mount m,Wall w,double plane){
  Window win;win.start(pros::millis());
  while(win.tick(pros::millis(),a,m,nullptr,{},w,plane,true)==Status::sampling)
    pros::delay(10);
  return win.status==Status::applied;
}
}
