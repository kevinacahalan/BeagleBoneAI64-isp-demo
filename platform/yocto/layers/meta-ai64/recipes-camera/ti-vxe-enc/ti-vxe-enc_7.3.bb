SUMMARY = "TI J721E Imagination VXE384MP2 H.264 hardware video encoder driver (Linux 7.3 port)"
DESCRIPTION = "Out-of-tree V4L2 M2M hardware H.264 encoder module (vxe-enc.ko) for TI J721E (BeagleBone AI-64) ported to Linux 7.3 with 2-deep pipeline completion fix, 2048x2048 hardware cap + NULL-deref safety fix, and dynamic /dev/videoN minor registration."
LICENSE = "GPL-2.0-only"
LIC_FILES_CHKSUM = "file://GPL-COPYING;md5=b234ee4d69f5fce4486a80fdaf4a4263"

inherit module

COMPATIBLE_MACHINE = "beaglebone-ai64"

BRANCH = "scarthgap/k6.12"
SRCREV = "9c5544005dfe3fa3acec4cfed7537d5950d16833"

SRC_URI = " \
    git://git.ti.com/git/multimedia/img-vxe-vxd.git;protocol=https;branch=${BRANCH} \
    file://0001-vxe-enc-linux-7.3-pipeline-and-safety-fixes.patch \
"

EXTRA_OEMAKE += 'KERNEL_DIR="${STAGING_KERNEL_DIR}" PREFIX="${D}" CONFIG_VIDEO_IMG_VXE_ENC=m CONFIG_VIDEO_IMG_VXD_DEC=n'

KERNEL_MODULE_AUTOLOAD += "vxe-enc"
