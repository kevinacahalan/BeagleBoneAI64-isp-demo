#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Install CSI0 (IMX219) and CSI1 (IMX477 4-lane or VD66GY) overlays plus out-of-tree
# sensor kernel module if absent on a BeagleBone AI-64 running Debian 13.8 (v7.3-k3).
# Preserves any existing fdtoverlays entries already configured in extlinux.conf.
#
# Usage:
#   sudo ./platform/beagle-linux/scripts/setup-cameras.sh [--csi1 imx477|vd66gy]

set -euo pipefail

ORIG_ARGS=("$@")
CSI1_CAM=""
EXTLINUX="/boot/firmware/extlinux/extlinux.conf"
while [[ $# -gt 0 ]]; do
	case "$1" in
	--csi1)
		CSI1_CAM="${2:?--csi1 requires imx477 or vd66gy}"
		shift 2
		;;
	-h|--help)
		sed -n '2,9p' "$0"
		exit 0
		;;
	*)
		echo "Unknown option: $1" >&2
		exit 2
		;;
	esac
done

# Keep the CSI1 sensor already enabled on this board unless --csi1 was given
if [[ -z "$CSI1_CAM" ]]; then
	if grep -qs '^[[:space:]]*fdtoverlays.*csi1-vd66gy\.dtbo' "$EXTLINUX"; then
		CSI1_CAM="vd66gy"
	else
		CSI1_CAM="imx477"
	fi
	echo "[*] CSI1 sensor: $CSI1_CAM (override with --csi1)"
fi

case "$CSI1_CAM" in
	imx477|vd66gy) ;;
	*) echo "ERROR: --csi1 must be 'imx477' or 'vd66gy' (got '$CSI1_CAM')" >&2; exit 2 ;;
esac

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
OVERLAY_SRC_DIR="$ROOT/platform/beagle-linux/overlays"
OVERLAY_DST_DIR="/boot/firmware/overlays"
BASE_DTB="/boot/firmware/ti/k3-j721e-beagleboneai64.dtb"
KVER="$(uname -r)"

CAM_OVERLAYS=(
	k3-j721e-beagleboneai64-csi0-imx219.dtbo
	"k3-j721e-beagleboneai64-csi1-${CSI1_CAM}.dtbo"
)

if [[ $(id -u) -ne 0 ]]; then
	exec sudo "$0" "${ORIG_ARGS[@]}"
fi

# 1. Build out-of-tree CSI1 sensor module if not already provided by kernel
if [[ "$CSI1_CAM" == "imx477" ]]; then
	KBUILD="/lib/modules/${KVER}/build"
	[[ -d "$KBUILD" ]] || { echo "ERROR: Missing kernel headers at $KBUILD" >&2; exit 1; }
	echo "[*] Building 4-lane imx477.ko for $KVER"
	make -C "$ROOT/drivers/imx477" KDIR="$KBUILD" clean all
	install -d "/lib/modules/${KVER}/updates"
	install -m 0644 "$ROOT/drivers/imx477/imx477.ko" "/lib/modules/${KVER}/updates/imx477.ko"
	/usr/sbin/depmod -a "$KVER"
	rm -f /etc/modules-load.d/vd56g3.conf
	echo "imx477" > /etc/modules-load.d/imx477.conf
	echo "[+] Installed /lib/modules/${KVER}/updates/imx477.ko"
elif ! /usr/sbin/modinfo vd56g3 >/dev/null 2>&1; then
	KBUILD="/lib/modules/${KVER}/build"
	[[ -d "$KBUILD" ]] || { echo "ERROR: Missing kernel headers at $KBUILD" >&2; exit 1; }
	echo "[*] vd56g3 module not present in $KVER; fetching mainline drivers/media/i2c/vd56g3.c"
	TMPMOD="$(mktemp -d)"
	trap 'rm -rf "$TMPMOD"' EXIT
	KMAJMIN="$(echo "$KVER" | sed -E 's/^([0-9]+\.[0-9]+).*/\1/')"
	curl -fsSL "https://raw.githubusercontent.com/torvalds/linux/v${KMAJMIN}/drivers/media/i2c/vd56g3.c" \
		-o "$TMPMOD/vd56g3.c"
	printf 'obj-m := vd56g3.o\n' > "$TMPMOD/Makefile"
	make -C "$KBUILD" M="$TMPMOD" modules
	install -d "/lib/modules/${KVER}/updates"
	install -m 0644 "$TMPMOD/vd56g3.ko" "/lib/modules/${KVER}/updates/vd56g3.ko"
	/usr/sbin/depmod -a "$KVER"
	rm -f /etc/modules-load.d/imx477.conf
	echo "vd56g3" > /etc/modules-load.d/vd56g3.conf
	echo "[+] Installed /lib/modules/${KVER}/updates/vd56g3.ko"
else
	rm -f /etc/modules-load.d/imx477.conf
	echo "vd56g3" > /etc/modules-load.d/vd56g3.conf
	echo "[+] vd56g3 kernel module already installed."
fi

# 2. Build overlays
echo "[*] Building overlays in $OVERLAY_SRC_DIR"
make -C "$OVERLAY_SRC_DIR" all

# 3. Validate camera overlays together against the live base DTB
if command -v fdtoverlay >/dev/null 2>&1 && [[ -f "$BASE_DTB" ]]; then
	TEST_DTBOS=()
	for ov in "${CAM_OVERLAYS[@]}"; do
		TEST_DTBOS+=("$OVERLAY_SRC_DIR/$ov")
	done
	TRIAL="$(mktemp)"
	if ! fdtoverlay -i "$BASE_DTB" -o "$TRIAL" "${TEST_DTBOS[@]}"; then
		rm -f "$TRIAL"
		echo "ERROR: Combined overlay validation against $BASE_DTB failed." >&2
		exit 1
	fi
	rm -f "$TRIAL"
	echo "[+] Verified combined overlays apply cleanly to $BASE_DTB"
fi

# 4. Install camera overlays and enable in extlinux.conf
install -d "$OVERLAY_DST_DIR"
for ov in "${CAM_OVERLAYS[@]}"; do
	install -m 0644 "$OVERLAY_SRC_DIR/$ov" "$OVERLAY_DST_DIR/$ov"
	echo "[+] Installed $OVERLAY_DST_DIR/$ov"
done

if [[ -f "$EXTLINUX" ]]; then
	[[ -f "${EXTLINUX}.cameras-bak" ]] || cp -f "$EXTLINUX" "${EXTLINUX}.cameras-bak"
	OTHER_CSI1_CAM="vd66gy"
	[[ "$CSI1_CAM" == "vd66gy" ]] && OTHER_CSI1_CAM="imx477"
	DROP_OV="/overlays/k3-j721e-beagleboneai64-csi1-${OTHER_CSI1_CAM}.dtbo"
	WANT_CMA=""
	[[ "$CSI1_CAM" == "imx477" ]] && WANT_CMA="cma=256M"

	tmp_ext="$(mktemp)"
	awk -v drop="$DROP_OV" -v want_cma="$WANT_CMA" '
		BEGIN { def = ""; in_def = 0; seen_lbl = 0 }
		{ sub(/\r$/, "", $0); lines[NR] = $0 }
		/^default[[:space:]]+/ {
			d = $0; sub(/^default[[:space:]]+/, "", d); sub(/[[:space:]]+$/, "", d); def = d
		}
		END {
			for (i = 1; i <= NR; i++) {
				line = lines[i]
				if (line ~ /^label[[:space:]]+/) {
					lbl = line; sub(/^label[[:space:]]+/, "", lbl); sub(/[[:space:]]+$/, "", lbl)
					seen_lbl++
					in_def = (def != "" ? (lbl == def) : (seen_lbl == 1))
				}
				if (in_def && line ~ /^[[:space:]]*fdtoverlays[[:space:]]+/) {
					n = split(line, tok, /[[:space:]]+/)
					out = "    fdtoverlays"
					for (k = 2; k <= n; k++) {
						if (tok[k] != "" && tok[k] != drop) out = out " " tok[k]
					}
					line = out
				}
				if (in_def && want_cma != "" && line ~ /^[[:space:]]*append[[:space:]]+/) {
					if (line ~ /(^|[[:space:]])cma=[^[:space:]]+/) {
						gsub(/cma=[^[:space:]]+/, want_cma, line)
					} else {
						sub(/[[:space:]]+$/, "", line)
						line = line " " want_cma
					}
				}
				print line
			}
		}
	' "$EXTLINUX" > "$tmp_ext"
	cp -f "$tmp_ext" "$EXTLINUX"
	rm -f "$tmp_ext"

	for ov in "${CAM_OVERLAYS[@]}"; do
		WANT="/overlays/$ov"
		tmp_ext="$(mktemp)"
		awk -v want="$WANT" '
			BEGIN { def = ""; in_def = 0; done = 0; seen_lbl = 0 }
			{ sub(/\r$/, "", $0); lines[NR] = $0 }
			/^default[[:space:]]+/ {
				d = $0; sub(/^default[[:space:]]+/, "", d); sub(/[[:space:]]+$/, "", d); def = d
			}
			END {
				for (i = 1; i <= NR; i++) {
					line = lines[i]
					if (line ~ /^label[[:space:]]+/) {
						if (in_def && !done) { print "    fdtoverlays " want; done = 1 }
						lbl = line; sub(/^label[[:space:]]+/, "", lbl); sub(/[[:space:]]+$/, "", lbl)
						seen_lbl++
						in_def = (def != "" ? (lbl == def) : (seen_lbl == 1))
					}
					if (in_def && !done && line ~ /^[[:space:]]*fdtoverlays[[:space:]]+/) {
						sub(/[[:space:]]+$/, "", line)
						if (index(" " line " ", " " want " ") == 0) line = line " " want
						done = 1
					}
					print line
				}
				if (in_def && !done) { print "    fdtoverlays " want; done = 1 }
			}
		' "$EXTLINUX" > "$tmp_ext"
		cp -f "$tmp_ext" "$EXTLINUX"
		rm -f "$tmp_ext"
	done
	sync
	echo "[+] Enabled camera overlays in $EXTLINUX (CSI1=${CSI1_CAM}${WANT_CMA:+, $WANT_CMA})"
fi

echo ""
echo "Done! Reboot the board, then launch the dual-camera web viewer:"
echo "  ./tools/dual_cam_web/run.sh"
