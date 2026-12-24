# The team sign

A second program for the brain. It only plays the team's animation: the rocket
writes ENDEAVOR and draws the planet's ring (5.75 seconds, once), then the stars
twinkle for as long as the program runs. Tap the screen to play it again from
the start.

It has no robot code, so it can't move a motor. It is safe to leave running on
the pit table. The robot program in the folder above is untouched by it.

| Slot on the brain | Name | What it is |
|---|---|---|
| 1 | 901E | the robot program (the folder above) |
| 2 | 901E Sign | this program |

## Build and upload

From the repo's top folder, in the PROS terminal:

```
cd sign
pros make          # build
pros upload        # upload to slot 2 as "901E Sign"
```

The Build and Upload buttons of the PROS extension always use the robot
program, so the sign has to be uploaded from the terminal. The slot and icon
are set in `project.pros` (`upload_options`), the name in its `project_name`.

The first upload sends about 2.7 MB (the graphics library and the two GIFs).
After that only the parts that changed are sent.

## Changing the animation

`assets/intro.gif` (plays once) and `assets/loop.gif` (repeats) are 480 x 240,
on a black background, with every frame 50 ms, except four of the loop's that
are held longer (1.45 s, 0.8 s, 0.7 s and 0.7 s). The loop looks the same at its
start and at its end, and the intro ends on that same picture.

A GIF saved from another tool can't be dropped straight into `assets/`. The
GIF player on the brain (PROS's liblvgl 9.2.0) has a bug: it rejects the code
that fills in the last pixel of each frame, loses its place in the file, and
plays the animation 3 to 4 times too slowly. The two GIFs here were written by
a script that stopped every frame one pixel short, at the screen's bottom
right corner, which stays black. The script was not kept, so a new animation
needs it written again.

## Files

```
src/main.cpp          the program: shows the intro GIF, then the loop GIF; a tap restarts it.
                      Its first part declares the graphics library's functions by hand
assets/intro.gif      the part of the animation that plays once
assets/loop.gif       the part that repeats
assets/gifs.S         puts the two GIFs into the program
Makefile              builds with the PROS files of the folder above (common.mk, firmware/, include/)
project.pros          tells PROS this is a program of its own: name, slot 2, icon
```

## If PROS's graphics library is upgraded

The sign calls the brain's graphics library (LVGL 9.2.0, `../firmware/liblvgl.a`)
directly. The project doesn't carry that library's 495 header files, so the 14
functions the sign uses are declared by hand at the top of `src/main.cpp`,
copied from the 9.2.0 headers. The compiler can't check that copy against the
library.

Nothing changes unless someone installs a newer liblvgl. If that happens,
compare each line of that block with the new version's headers before
uploading the sign, or it may build and then show a black screen or crash.
The robot program is not affected either way.

## Screen size

A program can draw on 480 x 240 of the brain's 480 x 272 screen. VEX keeps the
top strip for its own status bar. The team's animation was made 272 tall, so
16 black rows were dropped from its top and bottom.
