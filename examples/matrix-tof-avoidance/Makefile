# Matrix ToF obstacle avoidance application (out-of-tree app build)
#
# Build:
#   make CRAZYFLIE_BASE=/abs/path/to/crazyflie-firmware PLATFORM=cf2
# Flash (Crazyflie in bootloader mode):
#   make CRAZYFLIE_BASE=/abs/path/to/crazyflie-firmware PLATFORM=cf2 cload
#
# Deck driver and app-layer CONFIG options live in ./oot-config.
# Build output goes to ./build (separate from the firmware-root build).

CRAZYFLIE_BASE ?= ../..

include $(CRAZYFLIE_BASE)/tools/make/oot.mk
