# Matrix ToF obstacle avoidance application
#
# Build with:
#   make CRAZYFLIE_BASE=../.. PLATFORM=cf2
#
# The firmware repo (with feature/matrix-tof-deck merged into it) must be
# pointed to by CRAZYFLIE_BASE.  Enable the deck driver in the firmware
# config: CONFIG_DECK_MATRIX_TOF=y

VPATH  += src
PROJ_OBJ += app_main.o
PROJ_OBJ += tof_process.o
PROJ_OBJ += fly_control.o

include $(CRAZYFLIE_BASE)/Makefile
