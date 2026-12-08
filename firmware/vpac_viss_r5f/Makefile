# Build tiny bare-metal Cortex-R5F ELF (j7-main-r5f0_0-fw).
# Auto-selects arm-none-eabi-gcc when on PATH (Debian/Ubuntu/Yocto),
# or falls back to Zephyr SDK (e.g. podman localhost/ai64-zephyr-sdk).

ifeq ($(origin CROSS_COMPILE), undefined)
ifneq ($(shell command -v arm-none-eabi-gcc 2>/dev/null),)
CROSS_COMPILE := arm-none-eabi-
else
CROSS_COMPILE := /opt/toolchains/zephyr-sdk-1.0.1/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-
endif
endif
CC            := $(CROSS_COMPILE)gcc
SIZE          := $(CROSS_COMPILE)size
OBJDUMP       := $(CROSS_COMPILE)objdump

CFLAGS  := -mcpu=cortex-r5 -marm -O2 -Wall -Wextra -ffreestanding -nostdlib \
           -fno-builtin -fdata-sections -ffunction-sections -I../../drivers/vpac_viss
LDFLAGS := -T linker.ld -nostdlib -Wl,--gc-sections -Wl,-Map=j7-main-r5f0_0-fw.map

TARGET  := j7-main-r5f0_0-fw
OBJS    := start.o main.o vpac_viss_hw.o

all: $(TARGET)

start.o: start.S
	$(CC) $(CFLAGS) -c $< -o $@

main.o: main.c ../../drivers/vpac_viss/vpac_viss_hw.h ../../drivers/vpac_viss/vpac_r5f_ipc.h
	$(CC) $(CFLAGS) -c $< -o $@

vpac_viss_hw.o: ../../drivers/vpac_viss/vpac_viss_hw.c ../../drivers/vpac_viss/vpac_viss_hw.h
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJS) linker.ld
	$(CC) $(CFLAGS) $(OBJS) $(LDFLAGS) -lgcc -o $@
	$(SIZE) $@

clean:
	rm -f $(OBJS) $(TARGET) j7-main-r5f0_0-fw.map
