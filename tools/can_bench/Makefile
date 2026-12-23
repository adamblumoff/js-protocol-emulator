# Build canpeer.mpy, can2040 as a MicroPython module for the Pico 2. Nothing is flashed.
#   make MPY_DIR=~/micropython CAN2040_DIR=~/can2040 PICO_SDK_PATH=~/pico-sdk
# Tested with MicroPython 1.29.0, can2040 2988d4f, pico-sdk 2.2.0 and GCC 13.2. Needs
# arm-none-eabi-gcc with newlib, mpy-cross and the Python packages pyelftools and ar.
MPY_DIR       ?= $(HOME)/micropython
CAN2040_DIR   ?= $(HOME)/can2040
PICO_SDK_PATH ?= $(HOME)/pico-sdk
MOD  = canpeer
SRC  = canpeer.c can2040.c
ARCH = armv7emsp
S    = $(PICO_SDK_PATH)/src
include $(MPY_DIR)/py/dynruntime.mk
MPY_CROSS = mpy-cross
# Without -fno-builtin GCC turns the memset loop into a call to itself.
CFLAGS += -O2 -fno-builtin -fno-tree-loop-distribute-patterns -Wno-error -std=gnu11 \
  -DPICO_RP2350=1 -DPICO_RP2350A=1 -DPICO_ON_DEVICE=1 -I$(BUILD)/inc -I$(CAN2040_DIR)/src \
  -I$(S)/rp2350/hardware_regs/include -I$(S)/rp2350/hardware_structs/include \
  -I$(S)/rp2350/pico_platform/include -I$(S)/common/pico_base_headers/include \
  $(addprefix -I$(S)/rp2_common/,$(addsuffix /include,hardware_base hardware_sync \
  pico_platform_compiler pico_platform_sections pico_platform_panic pico_platform_common))

can2040.c: $(CAN2040_DIR)/src/can2040.c
	mkdir -p $(BUILD)/inc/pico
	touch $(BUILD)/inc/pico/config_autogen.h $(BUILD)/inc/pico/version.h
	cp $< $@
