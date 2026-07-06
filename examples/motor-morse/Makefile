# Out-of-tree build for the Motor Morse example.
#
# The firmware uses the Kbuild build system. This thin Makefile just invokes
# the main firmware Makefile via tools/make/oot.mk, pointing it at our config.

CRAZYFLIE_BASE := ../..

# Use app-config in this directory as the build configuration.
OOT_CONFIG := $(PWD)/app-config

include $(CRAZYFLIE_BASE)/tools/make/oot.mk
