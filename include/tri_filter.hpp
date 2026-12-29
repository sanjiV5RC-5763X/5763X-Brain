#pragma once
#include <algorithm>
#include <cmath>
namespace wall_check {
struct Mount { double right,forward,angle; };
struct Map { double xmin,xmax,ymin,ymax; }; // zero disables that wall
constexpr Mount mounts[]={
    {-5.25,-1.25,-90}, // Left
    {5.25,-1.25,90},   // Right
    {4.00,4.25,0}     // Front
};
constexpr double radians=3.141592653589793/180;
struct Estimate {double x=0,y=0;bool hasX=false,hasY=false;};
struct Track{
 double prev=0,mean=0;int n=0;
 bool push(bool ok,double d){
   if(n>=4 && !ok)return false;
   if(n>=4 && ok && std::abs(d-prev)>.42)return false;
   if(!ok){n=0;return false;}
   if(n && std::abs(d-prev)>.36)n=0;
   mean=n?.5*(mean+d):d;prev=d;
   if(n<4)++n;
   return n>=4;
 }
};
struct Filter {
 Track t[3]{};
 Estimate update(Map map,double x,double y,double h,const double* range){
  Estimate out;
  int count[2]={};double val[2]={};
  double c=std::cos(h*radians),s=std::sin(h*radians);
  for(int i=0;i<3;i++){
   auto m=mounts[i];double a=(h+m.angle)*radians;
   int k=std::abs(std::sin(a))>.70710678?0:1;
   double beam=k?std::cos(a):std::sin(a);
   double plane=k?(beam>0?map.ymax:map.ymin):(beam>0?map.xmax:map.xmin);
   double offset=k?m.forward*c-m.right*s:m.right*c+m.forward*s;
   double expected=(plane-(k?y:x)-offset)/beam;
   double d=(expected-range[i])*beam;
   bool ok=plane!=0 && std::abs(beam)>=std::cos(9*radians) && expected>=8 && expected<=60 &&
      range[i]>=8 && range[i]<=60 && expected-range[i]<=1.2 && std::abs(d)<=1.5;
   if(!t[i].push(ok,d))continue;
   if(!count[k]){val[k]=t[i].mean;count[k]=1;}
   else if(std::abs(val[k]-t[i].mean)>.5)count[k]=-1;
   else val[k]=(val[k]+t[i].mean)/2;
  }
  out.hasX=count[0]>0;out.hasY=count[1]>0;
  out.x=out.hasX?val[0]:0;out.y=out.hasY?val[1]:0;return out;
 }
};
inline double lateral(double cross,double direction){
 return std::abs(cross)<.15?0:std::clamp(-cross*4.,-5.,5.)*(direction>0?1:-1);
}
}
