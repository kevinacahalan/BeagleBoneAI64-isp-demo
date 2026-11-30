obj-m := ti_vpac_viss.o
ti_vpac_viss-objs := ti_vpac_viss_core.o vpac_viss_hw.o
ccflags-y := -I$(src)/../vpac_viss

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

all:
	ln -sf ti_vpac_viss.c ti_vpac_viss_core.c
	ln -sf ../vpac_viss/vpac_viss_hw.c vpac_viss_hw.c
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f ti_vpac_viss_core.c vpac_viss_hw.c
