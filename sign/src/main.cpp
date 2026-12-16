// The team sign: a separate program for the brain that only plays the sign's
// animation. The intro GIF plays once, then the loop GIF repeats. A tap on the
// screen plays it again from the start. There is no robot code in this
// program, so it can't move a motor.
#include "api.h"
#include "liblvgl/lvgl.h"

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
    lv_obj_set_size(cover, LV_PCT(100), LV_PCT(100));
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
