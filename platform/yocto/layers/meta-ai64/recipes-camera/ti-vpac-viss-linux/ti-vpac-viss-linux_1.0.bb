SUMMARY = "Pure Linux A72 V4L2 M2M driver for TI J721E VPAC0/VISS0 hardware ISP"
DESCRIPTION = "Out-of-tree kernel module (ti_vpac_viss.ko) driving VPAC0/VISS0, HTS, and DRU1 directly from Linux A72 (requires patched sysfw.itb)."
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

inherit module

FILESEXTRAPATHS:prepend := "${@os.path.abspath(os.path.join(os.path.dirname(d.getVar('FILE')), '..', '..', '..', '..', '..', '..'))}/:"

SRC_URI = " \
    file://drivers/vpac_viss;subdir=src \
    file://drivers/vpac_viss_linux;subdir=src \
"

S = "${UNPACKDIR}/src/drivers/vpac_viss_linux"

COMPATIBLE_MACHINE = "beaglebone-ai64"
