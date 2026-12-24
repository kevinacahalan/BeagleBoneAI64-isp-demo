# Device-tree overlays for BeagleBone AI-64 (CSI cameras).

CPP = cpp
DTC = dtc

DTSO = \
	k3-j721e-beagleboneai64-csi0-imx219.dtso \
	k3-j721e-beagleboneai64-csi1-vd66gy.dtso \
	k3-j721e-beagleboneai64-csi1-imx477.dtso \
	k3-j721e-beagleboneai64-vxe384.dtso
DTBO = $(DTSO:.dtso=.dtbo)

all: $(DTBO)

%.dtbo: %.dtso
	$(CPP) -nostdinc -undef -D__DTS__ -x assembler-with-cpp -o $@.dts.tmp $<
	$(DTC) -@ -O dtb -o $@ -b 0 $@.dts.tmp
	rm -f $@.dts.tmp

clean:
	rm -f $(DTBO) *.dts.tmp
