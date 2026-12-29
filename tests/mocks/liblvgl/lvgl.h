#include <cstdint>
using lv_obj_t=int;using lv_draw_ctx_t=int; using lv_event_t=int; using lv_timer_t=int;
struct lv_font_t {int line_height;};
struct lv_area_t{short x,y,u,v;};
struct lv_point_t{short x,y;};
struct lv_draw_label_dsc_t{int color,align,flag;const lv_font_t*font;};
struct lv_draw_line_dsc_t{int width,color,round_start,round_end;};
struct lv_draw_rect_dsc_t{int bg_color,bg_opa,radius;};
lv_point_t point{};
constexpr int LV_OPA_COVER=1,LV_TEXT_ALIGN_CENTER=0,LV_TEXT_FLAG_EXPAND=1,LV_OBJ_FLAG_SCROLLABLE=0,LV_OBJ_FLAG_CLICKABLE=1, LV_EVENT_DRAW_MAIN=0,LV_EVENT_CLICKED=1;
constexpr lv_font_t lv_font_montserrat_14{17},lv_font_montserrat_16{19},lv_font_montserrat_18{22},lv_font_montserrat_24{29};
int lv_color_hex(int x){return x;}
int device;
uint32_t tick=100;
uint32_t lv_tick_get(){return tick;}
uint32_t lv_tick_elaps(uint32_t t){return tick-t;}
int* lv_event_get_draw_ctx(int*){return &device;}
int* lv_obj_create(void*){return &device;}
int* lv_indev_get_act(){return &device;}
void lv_indev_get_point(int*,lv_point_t* p){*p=point;}
void lv_obj_remove_style_all(int*){}
void lv_obj_clear_flag(int*,int){}
void lv_obj_add_flag(int*,int){}
void lv_obj_add_event_cb(int*,void(*)(int*),int,void*){}
void lv_scr_load(int*){}
void lv_timer_create(void(*)(int*),int ms,void*){assert(ms==50);}
void lv_draw_rect_dsc_init(lv_draw_rect_dsc_t*){}
void lv_draw_line_dsc_init(lv_draw_line_dsc_t*){}
void lv_draw_label_dsc_init(lv_draw_label_dsc_t*){}
void lv_obj_invalidate(int*){}
std::vector<std::string> labels;
void check(lv_area_t* b){assert(b->x>=0&&b->x<=b->u&&b->u<480&&b->y>=0&&b->y<=b->v&&b->v<240);}
void lv_draw_label(int*,lv_draw_label_dsc_t*,lv_area_t* b,const char*t,void*){check(b);labels.emplace_back(t);}
void lv_draw_rect(int*,lv_draw_rect_dsc_t*,lv_area_t*b){check(b);}
void lv_draw_line(int*,lv_draw_line_dsc_t*,lv_point_t *p,lv_point_t*q){for(auto r:{p,q}){assert(r->x>=0&&r->x<480&&r->y>=0&&r->y<240);}}
