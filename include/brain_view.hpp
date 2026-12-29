#pragma once
#include "routes.hpp"
#include <algorithm>
#include <cstdio>
#include <cstdint>
namespace routes {
struct Box {int x,y,w,h; bool contains(int a,int b)const{return a>=x&&a<x+w&&b>=y&&b<y+h;}};
enum class Page { Tiles, Motors, Odom };
constexpr const char* pageNames[] = {"Tiles", "Motors", "Odom"};
constexpr Box tab(int index) { return {69 + 84 * index, 2, 80, 36}; }
constexpr Box redBtn{6,198,85,38}, blueBtn{96,198,85,38}, selectBtn{346,198,128,38};
constexpr Box tileMap{212,42,262,150};
constexpr Box button(int i) { return {6 + i%2*101, 42 + i/2*52, 96, 46}; }

struct Controls {
  Page page = Page::Tiles;
  int preview = 0;
  bool blue[routeCount] = {false,true,false,true,false,true};
  enum class Action { None, Navigate, Recolor, Select, Replay };
  Action tap(int x, int y, bool locked) {
    // Reading telemetry is always allowed, including during field control.
    for (int i=0; i<3; ++i) {
      if (tab(i).contains(x,y)) {
        page = static_cast<Page>(i);
        return Action::Navigate;
      }
    }
    if (page != Page::Tiles || locked) return Action::None;
    if (redBtn.contains(x,y) || blueBtn.contains(x,y)) {
      blue[preview] = blueBtn.contains(x,y);
      return Action::Recolor;
    }
    if (selectBtn.contains(x,y)) return Action::Select;
    for (int i=0; i<routeCount; ++i) {
      if (button(i).contains(x,y)) {
        preview = i;
        return Action::Replay;
      }
    }
    return Action::None;
  }
};
struct Frame {Pose pose; int index; bool done;};
inline Frame sample(int id,std::uint32_t time){
 auto& r=all[id];Pose p;
 for(int i=0;i<r.count;++i){
   auto s=r.steps[i];auto d=static_cast<std::uint32_t>(duration(p,s));
   if(time<d)return {advance(p,s,double(time)/d),i,false};
   time-=d;p=advance(p,s,1);
 }
 return {p,r.count-1,true};
}
struct Map {
 Box box;double scale,ox,oy;
 explicit Map(int id):box(tileMap){
   double l=0,r=0,b=0,t=0;Pose p;
   for(int i=0;i<all[id].count;++i){
     auto s=all[id].steps[i];
     for(int j=1;j<=12;++j){
       auto q=advance(p,s,j/12.);
       l=std::min(l,q.x);r=std::max(r,q.x);b=std::min(b,q.y);t=std::max(t,q.y);
     }
     p=advance(p,s,1);
   }
   scale=std::min((box.w-30)/std::max(1.,r-l),(box.h-26)/std::max(1.,t-b));
   ox=box.x+box.w*.5-(l+r)*scale*.5;oy=box.y+box.h*.5+(b+t)*scale*.5;
 }
 int x(Pose p)const{return int(std::round(ox+p.x*scale));}
 int y(Pose p)const{return int(std::round(oy-p.y*scale));}
};
inline void caption(char* out,int id,Frame f){
 auto s=all[id].steps[f.index];
 if(f.done)std::snprintf(out,32,"End  %d deg",int(std::round(delta(f.pose.h))));
 else if(s.kind==Kind::Lift)std::snprintf(out,32,"Lift %g",s.target);
 else if(s.kind==Kind::Wait && f.index && all[id].steps[f.index-1].kind==Kind::Lift)
   std::snprintf(out,32,"Lift %g",all[id].steps[f.index-1].target);
 else if(s.kind==Kind::Wait)std::snprintf(out,32,"Wait %g ms",s.target);
 else if(s.kind==Kind::Turn||s.kind==Kind::Swing)std::snprintf(out,32,"%s %g deg",s.kind==Kind::Turn?"Turn":"Swing",s.target);
 else std::snprintf(out,32,"%s %g in",s.target<0?"Back":"Drive",std::abs(s.target));
}
}
