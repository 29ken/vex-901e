// The team sign: a separate program for the brain that only plays the sign's
// animation. The intro GIF plays once, then the loop GIF repeats. A tap on the
// screen plays it again from the start. There is no robot code in this
// program, so it can't move a motor.
#include <cstdint>

#include "pros/rtos.hpp"  // pros::delay

// ---- The brain's graphics library, declared by hand -------------------------
// The library is LVGL 9.2.0, in ../firmware/liblvgl.a (PROS's liblvgl). Its 495
// header files are not in this project, so the few things the sign uses are
// copied here from them. The compiler cannot check this copy against the
// library. If liblvgl is ever upgraded, compare every line below with the new
// version's headers (liblvgl/lvgl.h), or the sign may build and then show a
// black screen or crash.
extern "C" {
struct lv_obj_t;    // anything on the screen
struct lv_event_t;  // what a callback is told about a tap or a finished GIF
struct lv_color_t { std::uint8_t blue, green, red; };
struct lv_image_header_t {
    std::uint32_t magic : 8, cf : 8, flags : 16;
    std::uint32_t w : 16, h : 16;
    std::uint32_t stride : 16, reserved_2 : 16;
};
struct lv_image_dsc_t {  // tells the library where a picture's data is
    lv_image_header_t header;
    std::uint32_t data_size;
    const std::uint8_t* data;
    const void* reserved;
};
constexpr std::uint32_t LV_IMAGE_HEADER_MAGIC = 0x19;
constexpr std::uint32_t LV_OBJ_FLAG_HIDDEN = 1 << 0;      // lv_obj_flag_t
constexpr std::uint32_t LV_OBJ_FLAG_SCROLLABLE = 1 << 4;
constexpr std::uint32_t LV_EVENT_CLICKED = 10;            // lv_event_code_t
constexpr std::uint32_t LV_EVENT_READY = 38;
constexpr std::uint8_t LV_OPA_COVER = 255;

lv_obj_t* lv_screen_active();
lv_obj_t* lv_obj_create(lv_obj_t* parent);
void lv_obj_remove_style_all(lv_obj_t* obj);
void lv_obj_set_size(lv_obj_t* obj, std::int32_t w, std::int32_t h);
void lv_obj_center(lv_obj_t* obj);
void lv_obj_add_flag(lv_obj_t* obj, std::uint32_t flag);
void lv_obj_remove_flag(lv_obj_t* obj, std::uint32_t flag);
void lv_obj_set_style_bg_color(lv_obj_t* obj, lv_color_t color, std::uint32_t selector);
void lv_obj_set_style_bg_opa(lv_obj_t* obj, std::uint8_t opa, std::uint32_t selector);
void* lv_obj_add_event_cb(lv_obj_t* obj, void (*callback)(lv_event_t*), std::uint32_t event, void* user_data);
lv_color_t lv_color_black();
lv_obj_t* lv_gif_create(lv_obj_t* parent);
void lv_gif_set_src(lv_obj_t* obj, const void* src);  // src: an lv_image_dsc_t
void lv_gif_pause(lv_obj_t* obj);
}

// The two GIFs, 480 x 240 (the part of the brain screen a program can draw on).
// They come from assets/, built into their own library by the Makefile.
extern "C" {
extern const std::uint8_t sign_intro_gif[];  // plays once
extern const std::uint8_t sign_loop_gif[];   // repeats forever
}

// PROS looks for these five by their plain C names.
extern "C" {
void initialize();
void disabled();
void competition_initialize();
void autonomous();
void opcontrol();
}

static lv_obj_t* intro;
static lv_obj_t* loop;
static lv_image_dsc_t introSrc, loopSrc;

static void playFromStart() {
    lv_gif_pause(loop);  // a GIF keeps decoding frames while hidden unless it is paused
    lv_obj_add_flag(loop, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(intro, LV_OBJ_FLAG_HIDDEN);
    lv_gif_set_src(intro, &introSrc);  // loads it again, so it starts from its first frame
}

// The intro's last frame is the loop's first frame, so the swap can't be seen.
static void introDone(lv_event_t*) {
    lv_gif_set_src(loop, &loopSrc);
    lv_obj_remove_flag(loop, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(intro, LV_OBJ_FLAG_HIDDEN);
}

static void tapped(lv_event_t*) { playFromStart(); }

void initialize() {
    introSrc.header.magic = LV_IMAGE_HEADER_MAGIC;
    introSrc.data = sign_intro_gif;
    loopSrc.header.magic = LV_IMAGE_HEADER_MAGIC;
    loopSrc.data = sign_loop_gif;

    // Black, fills the screen, and takes the tap.
    lv_obj_t* cover = lv_obj_create(lv_screen_active());
    lv_obj_remove_style_all(cover);
    lv_obj_set_size(cover, 480, 240);  // the whole part of the screen a program can draw on
    lv_obj_set_style_bg_color(cover, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(cover, LV_OPA_COVER, 0);
    lv_obj_remove_flag(cover, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(cover, tapped, LV_EVENT_CLICKED, nullptr);

    intro = lv_gif_create(cover);
    loop = lv_gif_create(cover);
    lv_obj_center(intro);
    lv_obj_center(loop);
    lv_obj_add_event_cb(intro, introDone, LV_EVENT_READY, nullptr);  // sent when a GIF ends

    playFromStart();
}

// PROS calls these; the sign has nothing to do in any of them.
void disabled() {}
void competition_initialize() {}
void autonomous() {}
void opcontrol() {
    while (true) pros::delay(1000);
}
