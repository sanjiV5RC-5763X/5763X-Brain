#include "brain_view.hpp"
#include "main.h"
#include "motor_layout.hpp"
#include "pros/device.h"
#include "liblvgl/lvgl.h"
#include <atomic>

namespace routes {
namespace {
constexpr int ink = 0xf4f8ff, red = 0xba2947, azure = 0x175ac9, mint = 0x58efc6;
constexpr int base = 0x08121f, panel = 0x101f32, grid = 0x20334b, muted = 0xabc0d9;
constexpr int gold = 0xffbe63, sky = 0x78baff;
constexpr double radians = 0.017453292519943295;

// Only the selected ID crosses from the LVGL task to the competition callback.
std::atomic<int> selected{-1};
Controls controls;
lv_obj_t* screen = nullptr;
uint32_t started = 0, lastReading = 0;
bool playing = false;
Map routeMap(0);
Frame current = sample(0, UINT32_MAX);
brain::MotorLayout layout;
double temperatures[22]{};
int motorPage=0;
constexpr Box previousMotors{6,202,100,36}, nextMotors{374,202,100,36};

// Rebuild from the real group objects. Only connected motors that have no
// registered group are added as solo rows, in ascending Smart Port order.
void scanMotors() {
  layout.clear();
  auto side=[](const auto& motors,const char* label) {
    int start=layout.size;
    for (const auto& motor : motors) layout.add(motor.get_port());
    layout.finish(start,label,true);
  };
  side(chassis.left_motors,"LEFT DRIVE");
  side(chassis.right_motors,"RIGHT DRIVE");
  for (auto* g=brain::MotorGroup::head(); g; g=g->following()) {
    const int start=layout.size;
    const int count=g->size();
    for (int i=0; i<count; ++i) layout.add(g->get_port(i));
    layout.finish(start,g->label);
  }
  for (int p=1; p<=21; ++p) {
    if (!layout.used[p] && pros::c::get_plugged_type(p)==pros::c::E_DEVICE_MOTOR)
      layout.solo(p);
  }
  motorPage=std::min(motorPage,layout.pages()-1);
  for (int i=0; i<layout.size; ++i) {
    int port=layout.ports[i];
    temperatures[port]=pros::c::motor_get_temperature(port);
  }
}
Pose live{};
const char* poseError = "Waiting for odometry";

bool locked() {
  return !pros::competition::is_disabled() &&
         (pros::competition::is_autonomous() || pros::competition::is_connected());
}

// Cache one sample per update. The paint callback never polls hardware.
void readPage() {
  lastReading = lv_tick_get();
  if (controls.page == Page::Motors) {
    scanMotors();
  } else if (controls.page == Page::Odom) {
    const auto status = pros::c::imu_get_status(robot_ports::imu);
    if (!chassis.odom_enabled()) poseError = "Tracking off";
    else if (status == pros::E_IMU_STATUS_ERROR) poseError = "IMU unavailable";
    else if (status == pros::E_IMU_STATUS_CALIBRATING) poseError = "IMU calibrating";
    else if (!chassis.drive_imu_calibrated()) poseError = "Check IMU";
    else {
      const auto p = chassis.odom_pose_get();
      live = {p.x, p.y, p.theta};
      poseError = std::isfinite(live.x) && std::isfinite(live.y) && std::isfinite(live.h)
                    ? nullptr : "Pose unavailable";
    }
  }
}

struct Painter {
  lv_draw_ctx_t* ctx;
  void rect(Box b, int color, int radius = 6) {
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = lv_color_hex(color);
    d.bg_opa = LV_OPA_COVER;
    d.radius = radius;
    lv_area_t a = {(short)b.x, (short)b.y, (short)(b.x+b.w-1), (short)(b.y+b.h-1)};
    lv_draw_rect(ctx, &d, &a);
  }
  void text(Box b, const char* msg, int color = ink, const lv_font_t* font = &lv_font_montserrat_14) {
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.color = lv_color_hex(color);
    d.font = font;
    d.align = LV_TEXT_ALIGN_CENTER;
    d.flag = LV_TEXT_FLAG_EXPAND;
    lv_area_t a = {(short)b.x, (short)(b.y+(b.h-font->line_height)/2),
                   (short)(b.x+b.w-1), (short)(b.y+b.h-1)};
    lv_draw_label(ctx, &d, &a, msg, nullptr);
  }
  void line(int x, int y, int u, int v, int color, int width) {
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = lv_color_hex(color);
    d.width = width;
    d.round_start = d.round_end = 1;
    lv_point_t a = {(short)x,(short)y}, b = {(short)u,(short)v};
    lv_draw_line(ctx, &d, &a, &b);
  }
};

void drawTiles(Painter& g, int active) {
  for (int i = 0; i < routeCount; ++i) {
    Box b = button(i);
    if (i == controls.preview) g.rect({b.x-2,b.y-2,b.w+4,b.h+4},ink,8);
    g.rect(b,controls.blue[i] ? azure : red);
    g.text(b,all[i].name,ink,&lv_font_montserrat_16);
    if (i == active) g.rect({b.x+b.w/2-10,b.y+b.h-6,20,3},mint,1);
  }
  const Map& m = routeMap;
  Box b = m.box;
  g.rect(b,panel);
  for (int x=b.x+14; x<b.x+b.w-3; x+=22) g.line(x,b.y+4,x,b.y+b.h-5,grid,1);
  for (int y=b.y+12; y<b.y+b.h-3; y+=22) g.line(b.x+4,y,b.x+b.w-5,y,grid,1);
  Pose p;
  const auto& route = all[controls.preview];
  int x=m.x(p), y=m.y(p);
  for (int i=0; i<route.count; ++i) {
    auto s=route.steps[i];
    int n=s.kind==Kind::Swing ? 16 : 1;
    const bool backwards=reverse(p,s);
    for (int j=1; j<=n; ++j) {
      auto q=advance(p,s,double(j)/n);
      int u=m.x(q), v=m.y(q);
      if (u!=x || v!=y)
        g.line(x,y,u,v,i<=current.index ? (backwards ? gold : mint) : 0x6684a6,backwards ? 2 : 4);
      x=u; y=v;
    }
    p=advance(p,s,1);
  }
  g.rect({m.x({})-3,m.y({})-3,7,7},ink,3);
  x=m.x(current.pose); y=m.y(current.pose);
  double a=current.pose.h*radians;
  for (int sign : {-1,1})
    g.line(x+9*std::sin(a),y-9*std::cos(a),x-6*std::sin(a)+sign*6*std::cos(a),
           y+6*std::cos(a)+sign*6*std::sin(a),ink,4);
  g.rect(redBtn,red); g.text(redBtn,"Red");
  g.rect(blueBtn,azure); g.text(blueBtn,"Blue");
  char msg[32];
  caption(msg,controls.preview,current);
  g.text({183,198,160,38},msg);
  bool lock=locked();
  g.rect(selectBtn,lock ? grid : mint);
  g.text(selectBtn,lock ? "Locked" : active==controls.preview ? "Selected" : "Select",lock ? muted : base);
}

void drawMotor(Painter& g, int x, int y, int height, int port, int accent, bool solo) {
  const double t=temperatures[port];
  const bool valid=std::isfinite(t) && t>=0 && t<1000;
  const int h=height-4, center=y+(h-3)/2;
  g.rect({x,y,231,h},panel);
  g.rect({x+6,center-10,42,21},grid,4);
  char msg[24];
  std::snprintf(msg,sizeof msg,"P%d",port);
  g.text({x+6,center-10,42,21},msg,muted);
  g.text({x+50,center-11,91,23},solo ? "Solo motor" : robot_ports::labelFor(port));
  if (valid) std::snprintf(msg,sizeof msg,"%.1f°C",t);
  else std::snprintf(msg,sizeof msg,"--");
  g.text({x+141,center-11,86,23},msg,valid ? ink : muted,
         height<35 ? &lv_font_montserrat_16 : &lv_font_montserrat_18);
  g.rect({x+7,y+h-5,217,3},grid,1);
  if (valid) {
    int width=int(std::round(std::min(t,70.)*217./70.));
    if (width>0) g.rect({x+7,y+h-5,width,3},accent,1);
  }
}
void drawMotors(Painter& g) {
  const bool paged=layout.pages()>1;
  const int slot=paged ? 40 : 49;
  for (int i=0; i<layout.blockCount; ++i) {
    const auto& block=layout.blocks[i];
    if (block.column/2!=motorPage) continue;
    int x=6+237*(block.column%2), y=42+block.row*slot;
    int accent=!block.title ? gold : block.drive ? mint : sky;
    int top=!block.title ? 0 : paged ? 18 : block.count<=2 ? 22 : 24;
    if (block.title) g.text({x,y,231,top},block.title,accent);
    const int pitch=(block.slots*slot-top)/block.count;
    for (int j=0; j<block.count; ++j)
      drawMotor(g,x,y+top+pitch*j,pitch,layout.ports[block.first+j],accent,!block.title);
  }
  if (!layout.size) g.text({6,92,468,40},"No motors detected",muted);
  if (paged) {
    g.rect(previousMotors,grid);
    g.text(previousMotors,"Previous",motorPage ? ink : muted);
    g.rect(nextMotors,grid);
    g.text(nextMotors,"Next",motorPage+1<layout.pages() ? ink : muted);
    char number[32];
    std::snprintf(number,sizeof number,"Motors    %d / %d",motorPage+1,layout.pages());
    g.text({108,202,264,36},number,muted);
  }
}

void drawOdom(Painter& g) {
  const char* names[]={"X","Y","Heading"};
  const double values[]={live.x,live.y,live.h};
  for (int i=0; i<3; ++i) {
    int y=44+66*i;
    g.rect({6,y,254,60},panel);
    g.text({9,y,79,60},names[i],i==1 ? sky : mint);
    char msg[32];
    if (poseError) std::snprintf(msg,sizeof msg,"--");
    else std::snprintf(msg,sizeof msg,i==2 ? "%.1f°" : "%.2f in",values[i]);
    g.text({87,y,168,60},msg,ink,&lv_font_montserrat_24);
  }
  g.rect({266,44,208,192},panel);
  constexpr int cx=370, cy=127;
  g.text({340,46,60,20},"0°",muted);
  g.text({269,116,47,22},"-90°",muted);
  g.text({425,116,46,22},"90°",muted);
  g.text({340,188,60,20},"180°",muted);
  for (int i=0; i<36; ++i) {
    const double a=i*10*radians;
    int length=i%9==0 ? 11 : i%3==0 ? 7 : 4;
    g.line(cx+55*std::sin(a),cy-55*std::cos(a),cx+(55-length)*std::sin(a),
           cy-(55-length)*std::cos(a),i%9==0 ? ink : 0x50708e,2);
  }
  if (!poseError) {
    const double a=live.h*radians, dx=std::sin(a), dy=-std::cos(a);
    g.line(cx,cy,cx-31*dx,cy-31*dy,0x51708d,5);
    g.line(cx,cy,cx+38*dx,cy+38*dy,mint,5);
    for (int side : {-1,1})
      g.line(cx+38*dx,cy+38*dy,cx+25*dx+side*9*dy,cy+25*dy-side*9*dx,mint,4);
    g.rect({cx-5,cy-5,11,11},ink,6);
  }
  g.text({268,209,204,24},poseError ? poseError : "Encoders + IMU",poseError ? gold : mint);
}

void paint(lv_event_t* e) {
  Painter g{lv_event_get_draw_ctx(e)};
  g.rect({0,0,480,240},base,0);
  const int active=selected.load();
  g.text({0,2,68,36},"5763X",mint);
  for (int i=0; i<3; ++i) {
    bool here=controls.page==static_cast<Page>(i);
    g.rect(tab(i),here ? mint : grid);
    g.text(tab(i),pageNames[i],here ? base : ink);
  }
  char selection[32];
  std::snprintf(selection,sizeof selection,"Auton: %s",active<0 ? "none" : all[active].name);
  g.text({322,2,157,36},selection,active<0 ? muted : mint);
  switch (controls.page) {
    case Page::Tiles: drawTiles(g,active); break;
    case Page::Motors: drawMotors(g); break;
    case Page::Odom: drawOdom(g); break;
  }
}

void tap(lv_event_t*) {
  auto* input=lv_indev_get_act();
  if (!input) return;
  lv_point_t p;
  lv_indev_get_point(input,&p);
  if (controls.page==Page::Motors && p.y>=40 && layout.pages()>1) {
    if (previousMotors.contains(p.x,p.y) && motorPage>0) --motorPage;
    else if (nextMotors.contains(p.x,p.y) && motorPage+1<layout.pages()) ++motorPage;
    else return;
    lv_obj_invalidate(screen);
    return;
  }
  switch (controls.tap(p.x,p.y,locked())) {
    case Controls::Action::None: return;
    case Controls::Action::Navigate: readPage(); break;
    case Controls::Action::Recolor: break;
    case Controls::Action::Select: selected.store(controls.preview); break;
    case Controls::Action::Replay:
      routeMap=Map(controls.preview);
      started=lv_tick_get();
      current=sample(controls.preview,0);
      playing=true;
      break;
  }
  lv_obj_invalidate(screen);
}

void timer(lv_timer_t*) {
  static bool lastLock=false;
  bool lock=locked();
  bool redraw=controls.page==Page::Tiles && (playing || lock!=lastLock);
  if (playing) {
    current=sample(controls.preview,lv_tick_elaps(started));
    playing=!current.done;
  }
  if (controls.page!=Page::Tiles && lv_tick_elaps(lastReading)>=(controls.page==Page::Motors ? 500u : 100u)) {
    readPage();
    redraw=true;
  }
  if (redraw) lv_obj_invalidate(screen);
  lastLock=lock;
}
}  // namespace

void begin() {
  screen=lv_obj_create(nullptr);
  lv_obj_remove_style_all(screen);
  lv_obj_clear_flag(screen,LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(screen,LV_OBJ_FLAG_CLICKABLE);
  lv_obj_add_event_cb(screen,paint,LV_EVENT_DRAW_MAIN,nullptr);
  lv_obj_add_event_cb(screen,tap,LV_EVENT_CLICKED,nullptr);
  lv_scr_load(screen);
  lv_timer_create(timer,50,nullptr);
}
void run_selected() {
  const int id=selected.load();
  if (id>=0 && id<routeCount) execute(id);
}
}  // namespace routes
