SUMMARY = "BeagleBone AI-64 dual-camera web viewer and VPAC ISP Python tools"
DESCRIPTION = "Installs tools/dual_cam_web and tools/vpac_isp (V4L2 M2M client, ISP benchmark, sysfw patcher, and live web streamer)."
LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://${COMMON_LICENSE_DIR}/MIT;md5=0835ade698e0bcf8506ecda2f7b4f302"

FILESEXTRAPATHS:prepend := "${@os.path.abspath(os.path.join(os.path.dirname(d.getVar('FILE')), '..', '..', '..', '..', '..', '..'))}/:"

SRC_URI = " \
    file://tools/dual_cam_web;subdir=src \
    file://tools/vpac_isp;subdir=src \
"

S = "${UNPACKDIR}/src"

COMPATIBLE_MACHINE = "beaglebone-ai64"

DEPENDS = "jpeg"

do_configure[noexec] = "1"

do_compile () {
    ${CC} ${CFLAGS} ${LDFLAGS} -O3 -pthread \
        ${S}/tools/vpac_isp/ai64_capture.c -o ${B}/ai64-capture
    ${CC} ${CFLAGS} ${LDFLAGS} -O3 -shared -fPIC \
        ${S}/tools/dual_cam_web/fastjpeg.c -ljpeg -o ${B}/libfastjpeg.so
}

do_install () {
    install -d ${D}/opt/ai64-cameras/tools/dual_cam_web/static
    install -d ${D}/opt/ai64-cameras/tools/vpac_isp
    install -d ${D}${bindir}

    install -m 0755 ${S}/tools/dual_cam_web/run.sh ${D}/opt/ai64-cameras/tools/dual_cam_web/
    install -m 0755 ${S}/tools/dual_cam_web/server.py ${D}/opt/ai64-cameras/tools/dual_cam_web/
    install -m 0644 ${S}/tools/dual_cam_web/isp.py ${D}/opt/ai64-cameras/tools/dual_cam_web/
    install -m 0644 ${S}/tools/dual_cam_web/v4l2_capture.py ${D}/opt/ai64-cameras/tools/dual_cam_web/
    install -m 0644 ${S}/tools/dual_cam_web/static/* ${D}/opt/ai64-cameras/tools/dual_cam_web/static/
    install -m 0755 ${B}/libfastjpeg.so ${D}/opt/ai64-cameras/tools/dual_cam_web/

    install -m 0644 ${S}/tools/vpac_isp/vpac_m2m.py ${D}/opt/ai64-cameras/tools/vpac_isp/
    install -m 0755 ${S}/tools/vpac_isp/benchmark_isp.py ${D}/opt/ai64-cameras/tools/vpac_isp/
    install -m 0755 ${S}/tools/vpac_isp/patch_sysfw_rm.py ${D}/opt/ai64-cameras/tools/vpac_isp/
    install -m 0755 ${B}/ai64-capture ${D}${bindir}/ai64-capture

    ln -s /opt/ai64-cameras/tools/dual_cam_web/run.sh ${D}${bindir}/ai64-dual-cam-web
}

RDEPENDS:${PN} = " \
    bash \
    libjpeg-turbo \
    python3-core \
    python3-modules \
    python3-numpy \
    python3-opencv \
    v4l-utils \
"

FILES:${PN} = " \
    /opt/ai64-cameras \
    ${bindir}/ai64-dual-cam-web \
    ${bindir}/ai64-capture \
"
