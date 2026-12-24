SUMMARY = "BeagleBone AI-64 dual CSI camera device-tree overlays"
DESCRIPTION = "Compiles the CSI0 (Sony IMX219) and CSI1 (4-lane Sony IMX477 and ST VD66GY) device-tree overlays for BeagleBone AI-64."
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

DEPENDS = "dtc-native"

inherit deploy

FILESEXTRAPATHS:prepend := "${@os.path.abspath(os.path.join(os.path.dirname(d.getVar('FILE')), '..', '..', '..', '..', '..', '..'))}/:"

SRC_URI = " \
    file://platform/beagle-linux/overlays/Makefile;subdir=src \
    file://platform/beagle-linux/overlays/k3-j721e-beagleboneai64-csi0-imx219.dtso;subdir=src \
    file://platform/beagle-linux/overlays/k3-j721e-beagleboneai64-csi1-vd66gy.dtso;subdir=src \
    file://platform/beagle-linux/overlays/k3-j721e-beagleboneai64-csi1-imx477.dtso;subdir=src \
    file://platform/beagle-linux/overlays/k3-j721e-beagleboneai64-vxe384.dtso;subdir=src \
"

S = "${UNPACKDIR}/src"

COMPATIBLE_MACHINE = "beaglebone-ai64"

OVERLAYS = " \
    k3-j721e-beagleboneai64-csi0-imx219.dtbo \
    k3-j721e-beagleboneai64-csi1-vd66gy.dtbo \
    k3-j721e-beagleboneai64-csi1-imx477.dtbo \
    k3-j721e-beagleboneai64-vxe384.dtbo \
"

do_configure[noexec] = "1"

do_compile () {
    rm -f ${S}/platform/beagle-linux/overlays/*.dtbo
    oe_runmake -C ${S}/platform/beagle-linux/overlays CPP="${BUILD_CC} -E"
}

do_install () {
    install -d ${D}${nonarch_base_libdir}/firmware
    install -d ${D}/boot/firmware/overlays
    for o in ${OVERLAYS}; do
        install -m 0644 ${S}/platform/beagle-linux/overlays/$o ${D}${nonarch_base_libdir}/firmware/
        install -m 0644 ${S}/platform/beagle-linux/overlays/$o ${D}/boot/firmware/overlays/
    done
}

do_deploy () {
    install -d ${DEPLOYDIR}
    for o in ${OVERLAYS}; do
        install -m 0644 ${S}/platform/beagle-linux/overlays/$o ${DEPLOYDIR}/
    done
}
addtask deploy after do_compile before do_build

FILES:${PN} += " \
    ${nonarch_base_libdir}/firmware/*.dtbo \
    /boot/firmware/overlays/*.dtbo \
"
