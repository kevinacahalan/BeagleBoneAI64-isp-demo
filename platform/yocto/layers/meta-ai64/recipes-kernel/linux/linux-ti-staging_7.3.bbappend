# Keep split-mode main-domain R5F cores (mcu2_0) restartable after remoteproc stop,
# and ensure CSI2RX, IMX219, VD56G3 (VD66GY), and V4L2 M2M drivers are enabled.
FILESEXTRAPATHS:prepend := "${THISDIR}/files:"
SRC_URI += " \
    file://0001-remoteproc-k3-r5-keep-split-mode-cores-powered-on-stop.patch \
    file://0002-media-csi2rx-add-raw12-bayer-formats.patch \
    file://0003-media-j721e-csi2rx-flag-aborted-frames.patch \
    file://0004-media-videobuf2-make-dma-sg-selectable.patch \
    file://cameras.cfg \
"
KERNEL_CONFIG_FRAGMENTS:append = " ${UNPACKDIR}/cameras.cfg"
