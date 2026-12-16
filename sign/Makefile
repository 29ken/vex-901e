################################################################################
# The team sign: a second program for the brain. It only plays the sign's
# animation and has no robot code in it. README.md in this folder explains.
#
# It builds with the same PROS files as the robot program, one folder up:
# ../common.mk, ../firmware (PROS's libraries) and ../include (api.h, pros/).
################################################################################
CEXTS:=c
ASMEXTS:=s S
CXXEXTS:=cpp c++ cc

ROOT=.
FWDIR:=../firmware
BINDIR=$(ROOT)/bin
SRCDIR=$(ROOT)/src
INCDIR=$(ROOT)/include
EXTRA_INCDIR=../include

WARNFLAGS+=
EXTRA_CFLAGS=
EXTRA_CXXFLAGS=

# Hot/cold linking: PROS's libraries and the GIFs upload once, in the cold package.
USE_PACKAGE:=1
EXCLUDE_COLD_LIBRARIES:=
IS_LIBRARY:=0

.DEFAULT_GOAL=quick

# The two GIFs go in their own library so that they upload in the cold package,
# which is only sent to the brain again when it changes.
SIGN_LIB:=$(BINDIR)/sign-gifs.a
LIBRARIES+=$(SIGN_LIB)
$(SIGN_LIB): assets/gifs.S assets/intro.gif assets/loop.gif
	@mkdir -p $(BINDIR)
	@rm -f $@
	$(AS) -c $(ASMFLAGS) -o $(BINDIR)/sign-gifs.o $<
	$(AR) rcs $@ $(BINDIR)/sign-gifs.o

-include ../common.mk
