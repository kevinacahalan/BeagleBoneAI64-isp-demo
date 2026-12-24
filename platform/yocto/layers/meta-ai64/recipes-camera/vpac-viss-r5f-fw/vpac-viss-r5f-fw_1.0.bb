SUMMARY = "Bare-metal Cortex-R5F VPAC0/VISS0+MSC0 hardware ISP firmware"
DESCRIPTION = "Compiles the minimal bare-metal Cortex-R5F mcu2_0 firmware (j7-main-r5f0_0-fw) driving TI J721E VPAC0/VISS0, H3A, and MSC0 without RTOS or OpenVX."
LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/MIT;md5=0835ade698e0bcf8506ecda2f7b4f302"

DEPENDS = "gcc-arm-none-eabi-native"

FILESEXTRAPATHS:prepend := "${@os.path.abspath(os.path.join(os.path.dirname(d.getVar('FILE')), '..', '..', '..', '..', '..', '..'))}/:"

SRC_URI = " \
    file://firmware/vpac_viss_r5f;subdir=src \
    file://drivers/vpac_viss;subdir=src \
"

S = "${UNPACKDIR}/src"

COMPATIBLE_MACHINE = "beaglebone-ai64"
PACKAGE_ARCH = "${MACHINE_ARCH}"
INHIBIT_PACKAGE_STRIP = "1"
INHIBIT_PACKAGE_DEBUG_SPLIT = "1"
INSANE_SKIP:${PN} += "arch buildpaths already-stripped"

do_configure[noexec] = "1"

do_compile () {
    # Two calls: in one parallel make, clean can delete an object that all already counted as built.
    oe_runmake -C ${S}/firmware/vpac_viss_r5f CROSS_COMPILE="arm-none-eabi-" clean
    oe_runmake -C ${S}/firmware/vpac_viss_r5f CROSS_COMPILE="arm-none-eabi-" all
    test -f ${S}/firmware/vpac_viss_r5f/j7-main-r5f0_0-fw
}

do_install () {
    install -d ${D}${nonarch_base_libdir}/firmware
    install -m 0644 ${S}/firmware/vpac_viss_r5f/j7-main-r5f0_0-fw \
        ${D}${nonarch_base_libdir}/firmware/j7-main-r5f0_0-fw
}

FILES:${PN} = "${nonarch_base_libdir}/firmware/j7-main-r5f0_0-fw"
