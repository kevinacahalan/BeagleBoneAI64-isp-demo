SUMMARY = "Linux V4L2 M2M frontend driver for bare-metal R5F VPAC0/VISS0+MSC0 ISP"
DESCRIPTION = "Out-of-tree kernel module (ti_vpac_viss_r5f.ko) exposing standard V4L2 M2M video devices backed by bare-metal mcu2_0 R5F VPAC0 firmware, plus a systemd unit to load it at boot."
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

inherit module systemd

FILESEXTRAPATHS:prepend := "${THISDIR}/files:${@os.path.abspath(os.path.join(os.path.dirname(d.getVar('FILE')), '..', '..', '..', '..', '..', '..'))}/:"

SRC_URI = " \
    file://drivers/vpac_viss;subdir=src \
    file://drivers/vpac_viss_r5f;subdir=src \
    file://vpac-viss-r5f.service \
"

S = "${UNPACKDIR}/src/drivers/vpac_viss_r5f"

COMPATIBLE_MACHINE = "beaglebone-ai64"

SYSTEMD_SERVICE:${PN} = "vpac-viss-r5f.service"
SYSTEMD_AUTO_ENABLE = "enable"

do_install:append () {
    install -d ${D}${systemd_system_unitdir}
    install -m 0644 ${UNPACKDIR}/vpac-viss-r5f.service ${D}${systemd_system_unitdir}/
}

RDEPENDS:${PN} += "vpac-viss-r5f-fw"
FILES:${PN} += "${systemd_system_unitdir}/vpac-viss-r5f.service"
