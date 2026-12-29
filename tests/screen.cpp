#include "brain.cpp"
using namespace routes;
void render(){labels.clear();paint(nullptr);}
void touch(Box b){point={(short)(b.x+b.w/2),(short)(b.y+b.h/2)};tap(nullptr);render();}
bool has(const char*str){return std::find(labels.begin(),labels.end(),str)!=labels.end();}
void advanceClock(int ms){tick+=ms;timer(nullptr);render();}
int main(){
 begin();render();assert(has("Auton: none"));run_selected();assert(dispatch==-1);
 T[15]=32.7;T[14]=INFINITY;T[10]=41.6;T[2]=NAN;
 touch(button(2));touch(blueBtn);assert(controls.blue[2]);touch(selectBtn);assert(selected==2);
 touch(button(0));assert(selected==2);touch(tab(1));assert(has("32.7°C")&&has("41.6°C")&&has("--"));
 assert(reads==std::vector<int>({15,14,16,17,10,9,1,2}));
 T[10]=34.7;advanceClock(450);assert(reads.size()==8);advanceClock(50);assert(has("34.7°C")&&reads.size()==16);
 touch(selectBtn);touch(redBtn);assert(selected==2&&controls.blue[2]);
 assert(has("LEFT DRIVE")&&has("RIGHT DRIVE")&&has("CASCADE"));
 using namespace pros::c;
 types[19]=E_DEVICE_IMU;types[11]=E_DEVICE_DISTANCE;
 types[3]=types[4]=types[15]=E_DEVICE_MOTOR;
 advanceClock(500);assert(layout.size==10&&layout.pages()==2&&motorPage==0);
 touch(nextMotors);
 assert(has("P3")&&has("P4")&&has("Solo motor")&&!has("CASCADE")&&!has("P15"));
 assert(layout.ports[8]==3&&layout.ports[9]==4);
 touch(previousMotors);assert(has("P15")&&has("CASCADE")&&!has("P3"));
 {
   brain::MotorGroup intake("INTAKE", {-4,5,-15});
   advanceClock(500);touch(nextMotors);
   assert(has("INTAKE")&&has("P4")&&has("P5")&&has("P3")&&has("Solo motor"));
   assert(layout.size==11&&layout.ports[8]==4&&layout.ports[9]==5&&layout.ports[10]==3);
   assert(std::count(labels.begin(),labels.end(),"P4")==1);
   assert(std::count(labels.begin(),labels.end(),"Solo motor")==1);
 }
 cascade.ports={-10,9,1,-2,4};
 advanceClock(500);
 assert(layout.size==10 && layout.ports[8]==4 && layout.ports[9]==3);
 assert(layout.blocks[2].count==3&&layout.blocks[3].count==2);
 assert(has("CASCADE")&&has("P4")&&has("Solo motor"));
 cascade.ports={-10,9,1,-2};
 types[3]=types[4]=0;advanceClock(500);
 assert(motorPage==0&&layout.size==8&&layout.pages()==1&&has("CASCADE"));
 for (int i=1;i<=21;i++)types[i]=E_DEVICE_MOTOR;
 advanceClock(500);assert(layout.size==21&&layout.pages()==3);
 touch(nextMotors);touch(nextMotors);assert(motorPage==2&&has("P21"));
 touch(nextMotors);assert(motorPage==2);
 for (int i=1;i<=21;i++)types[i]=0;
 advanceClock(500);assert(motorPage==0);
 pose={-25.5,36.75,-90};touch(tab(2));assert(has("-25.50 in")&&has("36.75 in")&&has("-90.0°"));assert(poseReads==1);
 pose.h=130; advanceClock(50);assert(poseReads==1);advanceClock(50);assert(poseReads==2&&has("130.0°"));
 imuState=255;advanceClock(100);assert(has("IMU unavailable")&&has("--"));imuState=1;advanceClock(100);assert(has("IMU calibrating"));imuState=0;
 pose.x=NAN;advanceClock(100);assert(has("Pose unavailable"));pose.x=0;tracking=false;advanceClock(100);assert(has("Tracking off"));tracking=true;
 field=true;
 touch(tab(0));assert(has("Locked"));touch(button(5));touch(selectBtn);assert(selected==2&&controls.preview==0);
 touch(tab(1));assert(controls.page==Page::Motors);touch(tab(2));assert(controls.page==Page::Odom&&has("130.0°"));
 autonomous=true;run_selected();assert(dispatch==2);
 touch(tab(0));touch(redBtn);assert(selected==2);autonomous=false;disabled=true;
 for(int i=0;i<6;i++){
   touch(button(i));assert(playing&&controls.preview==i);
   for(int j=0;playing;j++){assert(j<1200);advanceClock(50);}
   touch(blueBtn);assert(controls.blue[i]);touch(redBtn);assert(!controls.blue[i]);touch(selectBtn);assert(selected==i);
   touch(tab(1));touch(tab(2));touch(tab(0));assert(selected==i);
 }
 assert(dispatch==2);
 puts("PASS Screen, telemetry, auto-groups, unplug, 21 ports, pagination, competition lock and preview isolation.");
}
