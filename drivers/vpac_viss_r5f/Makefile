obj-m := ti_vpac_viss_r5f.o
ti_vpac_viss_r5f-objs := ti_vpac_viss_r5f_core.o vpac_viss_hw.o
ccflags-y := -I$(src)/../vpac_viss

KDIR ?= $(if $(KERNEL_SRC),$(KERNEL_SRC),/lib/modules/$(shell uname -r)/build)
PWD  := $(shell pwd)

all:
	ln -sf ti_vpac_viss_r5f.c ti_vpac_viss_r5f_core.c
	ln -sf ../vpac_viss/vpac_viss_hw.c vpac_viss_hw.c
	$(MAKE) -C $(KDIR) M=$(PWD) modules

modules_install:
	$(MAKE) -C $(KDIR) M=$(PWD) modules_install

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f ti_vpac_viss_r5f_core.c vpac_viss_hw.c
