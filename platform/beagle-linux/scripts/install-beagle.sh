#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Persistent Option 1 (Bare-Metal R5F mcu2_0 + V4L2 M2M) installer for
# BeagleBoard Debian 13.8 (v7.3-k3) on BeagleBone AI-64.
#
# Installs:
#   - Dual CSI overlays (IMX219 + IMX477 4-lane or VD66GY) + sensor module (via setup-cameras.sh)
#   - /lib/firmware/j7-main-r5f0_0-fw (from firmware/vpac_viss_r5f/ or --fw PATH)
#   - /lib/modules/$(uname -r)/updates/ti_vpac_viss_r5f.ko
#   - /opt/ai64-cameras/tools/{dual_cam_web,vpac_isp} + /usr/local/bin/{ai64-dual-cam-web,ai64-capture}
#   - vpac-viss-r5f.service (enabled) and dual-cam-web.service (enabled with --enable-web)
# Not installed on Debian: H.264 (vxe-enc.ko) and 12-bit RG12 (needs a kernel patch); see README.md.
#
# Usage:
#   sudo ./platform/beagle-linux/scripts/install-beagle.sh [--csi1 imx477|vd66gy] [--fw /path/to/j7-main-r5f0_0-fw] [--enable-web]

set -euo pipefail

ORIG_ARGS=("$@")
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
KVER="$(uname -r)"
CSI1_CAM=""
FW_PATH=""
ENABLE_WEB=0

while [[ $# -gt 0 ]]; do
	case "$1" in
	--csi1)
		CSI1_CAM="${2:?--csi1 requires imx477 or vd66gy}"
		shift 2
		;;
	--fw)
		FW_PATH="${2:?--fw requires a path}"
		shift 2
		;;
	--enable-web)
		ENABLE_WEB=1
		shift
		;;
	-h|--help)
		sed -n '2,18p' "$0"
		exit 0
		;;
	*)
		echo "Unknown option: $1" >&2
		exit 2
		;;
	esac
done

if [[ $(id -u) -ne 0 ]]; then
	exec sudo "$0" "${ORIG_ARGS[@]}"
fi

# 1. Locate or build bare-metal R5F firmware (j7-main-r5f0_0-fw)
if [[ -z "$FW_PATH" ]]; then
	if [[ -f "$ROOT/firmware/vpac_viss_r5f/j7-main-r5f0_0-fw" ]]; then
		FW_PATH="$ROOT/firmware/vpac_viss_r5f/j7-main-r5f0_0-fw"
	elif [[ -f "/tmp/j7-main-r5f0_0-fw" ]]; then
		FW_PATH="/tmp/j7-main-r5f0_0-fw"
	elif command -v arm-none-eabi-gcc >/dev/null 2>&1; then
		echo "[*] Building bare-metal R5F firmware locally with arm-none-eabi-gcc"
		make -C "$ROOT/firmware/vpac_viss_r5f" all
		FW_PATH="$ROOT/firmware/vpac_viss_r5f/j7-main-r5f0_0-fw"
	else
		echo "ERROR: j7-main-r5f0_0-fw not found." >&2
		echo "Build it on your host PC ('make -C firmware/vpac_viss_r5f'), copy it to" >&2
		echo "/tmp/j7-main-r5f0_0-fw (or pass --fw PATH), and re-run this script." >&2
		exit 1
	fi
fi

# 2. Install CSI overlays + out-of-tree CSI1 sensor module + extlinux.conf entries
"$HERE/setup-cameras.sh" ${CSI1_CAM:+--csi1 "$CSI1_CAM"}

# 3. Install bare-metal R5F firmware
install -d /lib/firmware
install -m 0644 "$FW_PATH" /lib/firmware/j7-main-r5f0_0-fw
echo "[+] Installed /lib/firmware/j7-main-r5f0_0-fw"

# 4. Build and install ti_vpac_viss_r5f.ko into /lib/modules/$(uname -r)/updates/
KBUILD="/lib/modules/${KVER}/build"
[[ -d "$KBUILD" ]] || { echo "ERROR: Missing kernel headers at $KBUILD" >&2; exit 1; }
echo "[*] Building ti_vpac_viss_r5f.ko for $KVER"
make -C "$ROOT/drivers/vpac_viss_r5f" clean all
install -d "/lib/modules/${KVER}/updates"
install -m 0644 "$ROOT/drivers/vpac_viss_r5f/ti_vpac_viss_r5f.ko" \
	"/lib/modules/${KVER}/updates/ti_vpac_viss_r5f.ko"
/usr/sbin/depmod -a "$KVER"
echo "[+] Installed /lib/modules/${KVER}/updates/ti_vpac_viss_r5f.ko"

# 5. Install userspace viewer & VPAC tools to /opt/ai64-cameras/tools/
install -d /opt/ai64-cameras/tools/dual_cam_web/static /opt/ai64-cameras/tools/dual_cam_web/state \
	/opt/ai64-cameras/tools/vpac_isp /usr/local/bin
install -m 0755 "$ROOT/tools/dual_cam_web/run.sh" /opt/ai64-cameras/tools/dual_cam_web/
install -m 0755 "$ROOT/tools/dual_cam_web/server.py" /opt/ai64-cameras/tools/dual_cam_web/
install -m 0644 "$ROOT/tools/dual_cam_web/isp.py" /opt/ai64-cameras/tools/dual_cam_web/
install -m 0644 "$ROOT/tools/dual_cam_web/v4l2_capture.py" /opt/ai64-cameras/tools/dual_cam_web/
install -m 0644 "$ROOT/tools/dual_cam_web/static/"* /opt/ai64-cameras/tools/dual_cam_web/static/
install -m 0644 "$ROOT/tools/vpac_isp/vpac_m2m.py" /opt/ai64-cameras/tools/vpac_isp/
install -m 0755 "$ROOT/tools/vpac_isp/benchmark_isp.py" /opt/ai64-cameras/tools/vpac_isp/
install -m 0755 "$ROOT/tools/vpac_isp/patch_sysfw_rm.py" /opt/ai64-cameras/tools/vpac_isp/
gcc -O3 -pthread "$ROOT/tools/vpac_isp/ai64_capture.c" -o /usr/local/bin/ai64-capture
echo "[+] Installed /usr/local/bin/ai64-capture"
if [[ -f /usr/include/jpeglib.h ]]; then
	gcc -O3 -shared -fPIC "$ROOT/tools/dual_cam_web/fastjpeg.c" -ljpeg \
		-o /opt/ai64-cameras/tools/dual_cam_web/libfastjpeg.so
	echo "[+] Installed libfastjpeg.so"
else
	echo "[!] libjpeg-dev not installed; the web preview uses the slower OpenCV JPEG path"
fi
# Ensure non-root users running ai64-dual-cam-web can persist settings & LSC calibration
STATE_OWNER="${SUDO_USER:-root}"
chown "${STATE_OWNER}:video" /opt/ai64-cameras/tools/dual_cam_web/state 2>/dev/null || chown "${STATE_OWNER}" /opt/ai64-cameras/tools/dual_cam_web/state
chmod 0775 /opt/ai64-cameras/tools/dual_cam_web/state
ln -sf /opt/ai64-cameras/tools/dual_cam_web/run.sh /usr/local/bin/ai64-dual-cam-web
echo "[+] Installed /opt/ai64-cameras/tools and /usr/local/bin/ai64-dual-cam-web"

# 6. Install systemd units
install -m 0644 "$ROOT/platform/beagle-linux/systemd/vpac-viss-r5f.service" \
	/etc/systemd/system/vpac-viss-r5f.service
install -m 0644 "$ROOT/platform/beagle-linux/systemd/dual-cam-web.service" \
	/etc/systemd/system/dual-cam-web.service
systemctl daemon-reload
systemctl enable vpac-viss-r5f.service
echo "[+] Enabled vpac-viss-r5f.service (auto-starts VPAC0 VISS0+MSC0 on boot)"

if [[ $ENABLE_WEB -eq 1 ]]; then
	systemctl enable dual-cam-web.service
	echo "[+] Enabled dual-cam-web.service (auto-starts web viewer on port 8080)"
fi

echo ""
echo "Done! Install runtime packages if not already present:"
echo "  sudo apt-get update && sudo apt-get install -y python3-numpy python3-opencv v4l-utils"
echo "Then reboot:"
echo "  sudo reboot"
echo "After reboot, verify VPAC0 hardware ISP and start the web viewer:"
echo "  cat /sys/devices/platform/ti-vpac-viss-r5f/stats"
echo "  ai64-dual-cam-web"
