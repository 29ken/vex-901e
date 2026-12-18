@ The sign's two GIFs as data the program can read (src/main.cpp).
@ The Makefile builds this into bin/sign-gifs.a. Paths are from the sign/ folder.
    .section .rodata.sign_gifs, "a", %progbits

    .global sign_intro_gif
    .type sign_intro_gif, %object
sign_intro_gif:
    .incbin "assets/intro.gif"
    .size sign_intro_gif, . - sign_intro_gif

    .global sign_loop_gif
    .type sign_loop_gif, %object
sign_loop_gif:
    .incbin "assets/loop.gif"
    .size sign_loop_gif, . - sign_loop_gif
