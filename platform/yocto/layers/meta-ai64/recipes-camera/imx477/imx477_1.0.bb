SUMMARY = "Sony IMX477 2-lane/4-lane MIPI CSI-2 camera sensor kernel driver"
DESCRIPTION = "Out-of-tree V4L2 subdev kernel module (imx477.ko) for Sony IMX477 (e.g. Arducam B0242/B0240 4-lane HQ camera) on TI J721E Linux 7.3."
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/GPL-2.0-only;md5=801f80980d171dd6425610833a22dbe6"

inherit module

FILESEXTRAPATHS:prepend := "${@os.path.abspath(os.path.join(os.path.dirname(d.getVar('FILE')), '..', '..', '..', '..', '..', '..'))}/:"

SRC_URI = " \
    file://drivers/imx477;subdir=src \
"

S = "${UNPACKDIR}/src/drivers/imx477"

COMPATIBLE_MACHINE = "beaglebone-ai64"

KERNEL_MODULE_AUTOLOAD += "imx477"
