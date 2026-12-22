SUMMARY = "BeagleBone AI-64 VPAC Hardware ISP and Dual CSI Camera image"
DESCRIPTION = "Minimal systemd image for BeagleBone AI-64 with dual CSI camera overlays (IMX219 + VD66GY), bare-metal R5F VPAC0/VISS0+MSC0 firmware, V4L2 M2M ISP drivers, and the live dual-camera web viewer."

require recipes-core/images/core-image-minimal.bb

IMAGE_INSTALL:append = " \
    ai64-camera-overlays \
    imx477 \
    vpac-viss-r5f-fw \
    ti-vpac-viss-r5f \
    ti-vpac-viss-linux \
    ti-vxe-enc \
    ai64-camera-tools \
    ai64-boot \
    ai64-sysconf \
    bb-usb-gadgets \
    kernel-modules \
    v4l-utils \
    systemd \
    systemd-networkd \
"

IMAGE_FEATURES:append = " ssh-server-dropbear"

# Omit TI's J721E EVM CPSW9G firmware so mcu2_0 (/lib/firmware/j7-main-r5f0_0-fw)
# stays dedicated to our bare-metal VPAC0/VISS0+MSC0 ISP firmware.
BAD_RECOMMENDATIONS += "ti-eth-fw-j721e"

IMAGE_LINGUAS = "c"

WKS_FILE = "ai64-beagle.wks"

IMAGE_BOOT_FILES:append = " \
    Image \
    k3-j721e-beagleboneai64.dtb;ti/k3-j721e-beagleboneai64.dtb \
    extlinux.conf;extlinux/extlinux.conf \
    sysconf.txt;sysconf.txt \
    k3-j721e-beagleboneai64-csi0-imx219.dtbo;overlays/k3-j721e-beagleboneai64-csi0-imx219.dtbo \
    k3-j721e-beagleboneai64-csi1-vd66gy.dtbo;overlays/k3-j721e-beagleboneai64-csi1-vd66gy.dtbo \
    k3-j721e-beagleboneai64-csi1-imx477.dtbo;overlays/k3-j721e-beagleboneai64-csi1-imx477.dtbo \
    k3-j721e-beagleboneai64-vxe384.dtbo;overlays/k3-j721e-beagleboneai64-vxe384.dtbo \
"

do_image_wic[depends] += "ai64-camera-overlays:do_deploy ai64-boot:do_deploy"

ai64_fstab() {
    cat >> ${IMAGE_ROOTFS}${sysconfdir}/fstab <<'EOF'
/dev/mmcblk1p1  /boot/firmware  vfat  user,uid=0,gid=0,defaults  0  2
/dev/mmcblk1p3  none            swap  sw  0  0
EOF
    install -d ${IMAGE_ROOTFS}/boot/firmware
}

ROOTFS_POSTPROCESS_COMMAND:append = " ai64_fstab;"

COMPATIBLE_MACHINE = "beaglebone-ai64"
