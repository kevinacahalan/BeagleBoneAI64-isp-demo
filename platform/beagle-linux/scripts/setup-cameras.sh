#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Install CSI0 (IMX219) and CSI1 (VD66GY) overlays (plus mainline 6.18 vd56g3.ko
# if absent from the running kernel) on a BeagleBone AI-64 running Debian 6.18.
# Preserves any existing fdtoverlays entries such as k3-j721e-beagleboneai64-c7x-ai.dtbo.

set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
OVERLAY_SRC_DIR="$ROOT/platform/beagle-linux/overlays"
OVERLAY_DST_DIR="/boot/firmware/overlays"
BASE_DTB="/boot/firmware/ti/k3-j721e-beagleboneai64.dtb"
EXTLINUX="/boot/firmware/extlinux/extlinux.conf"
KVER="$(uname -r)"

CAM_OVERLAYS=(
	k3-j721e-beagleboneai64-csi0-imx219.dtbo
	k3-j721e-beagleboneai64-csi1-vd66gy.dtbo
)

if [[ $(id -u) -ne 0 ]]; then
	exec sudo "$0" "$@"
fi

# 1. Build mainline vd56g3.ko (serves st,vd66gy) if not already provided by kernel
if ! /usr/sbin/modinfo vd56g3 >/dev/null 2>&1; then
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
	echo "vd56g3" > /etc/modules-load.d/vd56g3.conf
	echo "[+] Installed /lib/modules/${KVER}/updates/vd56g3.ko"
else
	echo "[+] vd56g3 kernel module already installed."
fi

# 2. Build overlays
echo "[*] Building overlays in $OVERLAY_SRC_DIR"
make -C "$OVERLAY_SRC_DIR" all

# 3. Validate all overlays together against the live base DTB
if command -v fdtoverlay >/dev/null 2>&1 && [[ -f "$BASE_DTB" ]]; then
	TEST_DTBOS=()
	if [[ -f "$OVERLAY_SRC_DIR/k3-j721e-beagleboneai64-c7x-ai.dtbo" ]]; then
		TEST_DTBOS+=("$OVERLAY_SRC_DIR/k3-j721e-beagleboneai64-c7x-ai.dtbo")
	fi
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
	echo "[+] Enabled camera overlays in $EXTLINUX"
fi

echo ""
echo "Done! Reboot the board, then launch the dual-camera web viewer:"
echo "  ./tools/dual_cam_web/run.sh"
