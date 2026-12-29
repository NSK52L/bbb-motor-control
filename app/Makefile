# Cross-compile:
#   make SYSROOT=/path/to/bbb-sysroot GPIOD_DIR=/path/to/libgpiod-arm
# SYSROOT   : copy of the board's /usr/include and /usr/lib
# GPIOD_DIR : libgpiod 2.x built for ARM (contains include/ and lib/)

CROSS_COMPILE ?= arm-linux-gnueabihf-
CC        := $(CROSS_COMPILE)gcc
SYSROOT   ?=
GPIOD_DIR ?= ../../libgpiod-arm

CFLAGS  += -Wall -I$(GPIOD_DIR)/include
LDFLAGS += -L$(GPIOD_DIR)/lib -Wl,-rpath,/home/beagle
LDLIBS  := -lgpiod -lpthread -lrt

ifneq ($(SYSROOT),)
CFLAGS  += --sysroot=$(SYSROOT)
LDFLAGS += -B$(SYSROOT)/usr/lib/arm-linux-gnueabihf -L$(SYSROOT)/usr/lib/arm-linux-gnueabihf
endif

TARGET := build/pid_controller

$(TARGET): pid_controller.c control_c_lib.c control_c_lib.h
	mkdir -p build
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ pid_controller.c control_c_lib.c $(LDLIBS)

.PHONY: clean
clean:
	rm -rf build
