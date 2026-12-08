SUMMARY = "Linux V4L2 M2M frontend driver for bare-metal R5F VPAC0/VISS0+MSC0 ISP"
DESCRIPTION = "Out-of-tree kernel module (ti_vpac_viss_r5f.ko) exposing standard V4L2 M2M video devices backed by bare-metal mcu2_0 R5F VPAC0 firmware."
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

inherit module

FILESEXTRAPATHS:prepend := "${@os.path.abspath(os.path.join(os.path.dirname(d.getVar('FILE')), '..', '..', '..', '..', '..', '..'))}/:"

SRC_URI = " \
    file://drivers/vpac_viss;subdir=src \
    file://drivers/vpac_viss_r5f;subdir=src \
"

S = "${UNPACKDIR}/src/drivers/vpac_viss_r5f"

COMPATIBLE_MACHINE = "beaglebone-ai64"

RDEPENDS:${PN} += "vpac-viss-r5f-fw"
