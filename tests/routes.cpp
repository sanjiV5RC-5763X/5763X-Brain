#include "brain_view.hpp"
#include "run_route.hpp"
#include <cassert>
#include <cmath>
#include <vector>
#include <string>
#include <cstdio>
#include <cstring>
using namespace routes;

struct Log {
  std::vector<std::string> commands;
  void event(const char* what, double a=0, int b=0, int c=0) {
    char buffer[96];
    std::snprintf(buffer,sizeof buffer,"%s %g %d %d",what,a,b,c);
    commands.emplace_back(buffer);
  }
  void move_absolute(double a,int rpm) {event("lift",a,rpm);}
  void pid_swing_set(int side,double a,int v,int other) {event(side?"right":"left",a,v,other);}
  void pid_drive_set(double d,int v,bool slew) {event("drive",d,v,slew);}
  void pid_turn_set(double a,int v,bool slew=false) {event("turn",a,v,slew);}
  void pid_wait_until(double d) {event("until",d);}
  void pid_speed_max_set(int v) {event("power",v);}
  void pid_wait_quick_chain() {event("chain");}
  void pid_wait() {event("wait");}
};
Log run(Route r) {
  Log log;
  runRoute(r,log,log,[&](int ms){log.event("delay",ms);},0,1,[](double d){return d;});
  return log;
}

int main(int argc, char** argv) {
  // Optional frame dump lets the browser tests compare every sample against C++.
  if (argc>1 && std::strcmp(argv[1],"dump")==0) {
    for(int id=0;id<routeCount;id++) {
      Map m(id);
      for(unsigned t=0;t<600000;t+=50) {
        auto f=sample(id,t);
        auto p=f.pose;
        char msg[32];caption(msg,id,f);
        std::printf("%d\t%u\t%d\t%d\t%.12g\t%d\t%s\t%.12g\t%.12g\n",
            id,t,m.x(p)-m.box.x,m.y(p)-m.box.y,p.h,f.index,msg,p.x,p.y);
        if(f.done)break;
      }
    }
    return 0;
  }
  if(argc>1 && std::strcmp(argv[1],"edit")==0) {
    auto log=run(all[0]);
    assert(log.commands[0]=="drive 36 110 1" && log.commands[2]=="turn 90 90 0");
    auto p=sample(0,UINT32_MAX).pose;
    assert(std::abs(p.x+7)<1e-7&&std::abs(p.y-36)<1e-7&&p.h==90);
    puts("PASS Edited header changes physical command log and simulated endpoint.");
    return 0;
  }
  for(int id=0;id<routeCount;id++) {
    Log log=run(all[id]);
    assert(!log.commands.empty());
    assert(log.commands.back()=="wait 0 0 0");
    Map m(id);
    for (unsigned t=0;t<60000;t+=10) {
      auto f=sample(id,t);
      assert(m.x(f.pose)>=m.box.x+10&&m.x(f.pose)<=m.box.x+m.box.w-10);
      assert(m.y(f.pose)>=m.box.y+10&&m.y(f.pose)<=m.box.y+m.box.h-10);
      if(f.done)break;
      assert(t<59990);
    }
  }
  auto log=run(all[0]).commands;
  assert(log[0]=="lift 800 127 0" && log[1]=="delay 100 0 0");
  assert(log[2]=="left 90 127 25" && log[3]=="chain 0 0 0");
  assert(log[4]=="drive 12 127 1" && log[6]=="drive -12 80 1");
  assert(sample(0,99).index==1&&sample(0,100).index==2);
  auto end=sample(0,UINT32_MAX).pose;
  assert(std::abs(end.x-31.979)<.01&&std::abs(end.y-6.547)<.01&&end.h==270);
  for(int id:{2,3,5}){
    auto p=sample(id,UINT32_MAX).pose;
    assert(std::abs(p.x)<1e-7&&std::abs(p.y)<1e-7&&std::abs(p.h)<1e-7);
  }
  auto speed=run(all[3]).commands;
  assert(speed[1]=="until 6 0 0" && speed[2]=="power 127 0 0");
  assert(speed[speed.size()-3]=="until -6 0 0");
  assert(duration({},turn(90,40))>duration({},turn(90,90)));
  assert(duration({},drive(24,60))>duration({},drive(24,120)));
  assert(duration({},drive(24,120,true))<duration({},drive(24,120)));
  auto right=advance({},rightSwing(-90),1);
  assert(std::abs(right.x+6)<1e-7&&std::abs(right.y-6)<1e-7);
  assert(!valid(ramp(24,30,-6))&&!valid(leftSwing(90,50,50))&&!valid(drive(12,0)));
  puts("PASS Six route programs, execution order, ramp, swing, chain, geometry, timing and bounds.");
}
