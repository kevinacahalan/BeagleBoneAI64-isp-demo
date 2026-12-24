#!/usr/bin/env python3
"""Python V4L2 M2M client for TI J721E VPAC0/VISS0 hardware ISP drivers.

Works identically with:
  - Option 1: ti-vpac-viss-r5f  (Bare-metal Cortex-R5F mcu2_0 + Linux V4L2 M2M)
  - Option 2: ti-vpac-viss      (Pure Linux A72 VPAC0/VISS0 driver)
"""
from __future__ import annotations

import ctypes
import fcntl
import glob
import mmap
import os
import select
import struct
import time
from typing import Optional, Tuple

# V4L2 constants (Linux aarch64 ABI)
V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_BUF_TYPE_VIDEO_OUTPUT = 2
V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE = 9
V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE = 10
V4L2_MEMORY_MMAP = 1
V4L2_MEMORY_DMABUF = 4
V4L2_MEMORY_FLAG_NON_COHERENT = 1
V4L2_FIELD_NONE = 1
V4L2_BUF_FLAG_ERROR = 0x00000040

V4L2_CAP_VIDEO_M2M_MPLANE = 0x00004000
V4L2_CAP_VIDEO_M2M = 0x00008000
V4L2_CAP_DEVICE_CAPS = 0x80000000

V4L2_CID_MPEG_BASE = 0x00990900
V4L2_CID_MPEG_VIDEO_GOP_SIZE = V4L2_CID_MPEG_BASE + 203
V4L2_CID_MPEG_VIDEO_BITRATE = V4L2_CID_MPEG_BASE + 207
V4L2_CID_MPEG_VIDEO_H264_I_PERIOD = V4L2_CID_MPEG_BASE + 358

V4L2_CID_BASE = 0x00980900
V4L2_CID_BRIGHTNESS = V4L2_CID_BASE + 0
V4L2_CID_CONTRAST = V4L2_CID_BASE + 1
V4L2_CID_SATURATION = V4L2_CID_BASE + 2
V4L2_CID_RED_BALANCE = V4L2_CID_BASE + 14
V4L2_CID_BLUE_BALANCE = V4L2_CID_BASE + 15
V4L2_CID_GAMMA = V4L2_CID_BASE + 16
V4L2_CID_GAIN = V4L2_CID_BASE + 19
V4L2_CID_SHARPNESS = V4L2_CID_BASE + 27

# Custom VPAC0/VISS0 hardware ISP controls (match drivers/vpac_viss/vpac_viss_hw.h)
VPAC_CID_BASE = V4L2_CID_BASE + 0x1000
VPAC_CID_NSF4_STRENGTH = VPAC_CID_BASE + 0   # 0..100 Spatial Denoise (NSF4V)
VPAC_CID_DPC_STRENGTH = VPAC_CID_BASE + 1    # 0..100 Defect Pixel (OTF DPC)
VPAC_CID_LSC_STRENGTH = VPAC_CID_BASE + 2    # 0..100 Lens Shading (RAWFE LSC)
VPAC_CID_GLBCE_STRENGTH = VPAC_CID_BASE + 3  # 0..100 Local WDR Contrast (GLBCE)
VPAC_CID_CCM_ENABLE = VPAC_CID_BASE + 4      # 0..1   Color Correction Matrix
VPAC_CID_LSC_TABLE = VPAC_CID_BASE + 5       # U8[14352] Custom 2D Flat-Field LSC
VPAC_CID_H3A_STATS = VPAC_CID_BASE + 6       # U8[400]  Hardware H3A 8x6 AE/AWB stats

VPAC_LSC_MAGIC = 0x4C534331
VPAC_LSC_MAX_ENTRIES = 3584
VPAC_LSC_TABLE_BYTES = 16 + VPAC_LSC_MAX_ENTRIES * 4  # 14352 bytes

VPAC_H3A_MAGIC = 0x48334131
VPAC_H3A_COLS = 8
VPAC_H3A_ROWS = 6
VPAC_H3A_PAXELS = VPAC_H3A_COLS * VPAC_H3A_ROWS
VPAC_H3A_STATS_BYTES = 16 + VPAC_H3A_PAXELS * 8       # 400 bytes


def _fourcc(s: str) -> int:
    b = s.encode("ascii")
    return b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24)


def _IOC(d: int, t: int, nr: int, size: int) -> int:
    return (d << 30) | (size << 16) | (t << 8) | nr


def _IOR(t: int, nr: int, size: int) -> int:
    return _IOC(2, t, nr, size)


def _IOW(t: int, nr: int, size: int) -> int:
    return _IOC(1, t, nr, size)


def _IOWR(t: int, nr: int, size: int) -> int:
    return _IOC(3, t, nr, size)


class v4l2_capability(ctypes.Structure):
    _fields_ = [
        ("driver", ctypes.c_char * 16),
        ("card", ctypes.c_char * 32),
        ("bus_info", ctypes.c_char * 32),
        ("version", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("device_caps", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 3),
    ]


class v4l2_pix_format(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("sizeimage", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("priv", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("ycbcr_enc", ctypes.c_uint32),
        ("quantization", ctypes.c_uint32),
        ("xfer_func", ctypes.c_uint32),
    ]


class v4l2_plane_pix_format(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("sizeimage", ctypes.c_uint32),
        ("bytesperline", ctypes.c_uint32),
        ("reserved", ctypes.c_uint16 * 6),
    ]


class v4l2_pix_format_mplane(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("pixelformat", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("colorspace", ctypes.c_uint32),
        ("plane_fmt", v4l2_plane_pix_format * 8),
        ("num_planes", ctypes.c_uint8),
        ("flags", ctypes.c_uint8),
        ("ycbcr_enc", ctypes.c_uint8),
        ("quantization", ctypes.c_uint8),
        ("xfer_func", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 7),
    ]


class _fmt_union(ctypes.Union):
    _fields_ = [
        ("pix", v4l2_pix_format),
        ("pix_mp", v4l2_pix_format_mplane),
        ("raw_data", ctypes.c_uint8 * 200),
    ]


class v4l2_format(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("_pad", ctypes.c_uint32),  # 8-byte alignment for union on aarch64
        ("fmt", _fmt_union),
    ]


class v4l2_requestbuffers(ctypes.Structure):
    _fields_ = [
        ("count", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("capabilities", ctypes.c_uint32),
        ("flags", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
    ]


class timeval(ctypes.Structure):
    _fields_ = [("tv_sec", ctypes.c_long), ("tv_usec", ctypes.c_long)]


class v4l2_timecode(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("frames", ctypes.c_uint8),
        ("seconds", ctypes.c_uint8),
        ("minutes", ctypes.c_uint8),
        ("hours", ctypes.c_uint8),
        ("userbits", ctypes.c_uint8 * 4),
    ]


class _plane_m(ctypes.Union):
    _fields_ = [
        ("mem_offset", ctypes.c_uint32),
        ("userptr", ctypes.c_ulong),
        ("fd", ctypes.c_int32),
    ]


class v4l2_plane(ctypes.Structure):
    _fields_ = [
        ("bytesused", ctypes.c_uint32),
        ("length", ctypes.c_uint32),
        ("m", _plane_m),
        ("data_offset", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 11),
    ]


class _buf_m(ctypes.Union):
    _fields_ = [
        ("offset", ctypes.c_uint32),
        ("userptr", ctypes.c_ulong),
        ("planes", ctypes.POINTER(v4l2_plane)),
        ("fd", ctypes.c_int32),
    ]


class v4l2_buffer(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("bytesused", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("field", ctypes.c_uint32),
        ("timestamp", timeval),
        ("timecode", v4l2_timecode),
        ("sequence", ctypes.c_uint32),
        ("memory", ctypes.c_uint32),
        ("m", _buf_m),
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
    ]


class v4l2_exportbuffer(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("index", ctypes.c_uint32),
        ("plane", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("fd", ctypes.c_int32),
        ("reserved", ctypes.c_uint32 * 11),
    ]


class v4l2_control(ctypes.Structure):
    _fields_ = [
        ("id", ctypes.c_uint32),
        ("value", ctypes.c_int32),
    ]


class _ext_ctrl_val(ctypes.Union):
    _fields_ = [
        ("value", ctypes.c_int32),
        ("value64", ctypes.c_int64),
        ("ptr", ctypes.c_void_p),
    ]


class v4l2_ext_control(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("id", ctypes.c_uint32),
        ("size", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("u", _ext_ctrl_val),
    ]


class v4l2_ext_controls(ctypes.Structure):
    _fields_ = [
        ("which", ctypes.c_uint32),
        ("count", ctypes.c_uint32),
        ("error_idx", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
        ("reserved", ctypes.c_uint32),
        ("_pad", ctypes.c_uint32),
        ("controls", ctypes.POINTER(v4l2_ext_control)),
    ]


class v4l2_fmtdesc(ctypes.Structure):
    _fields_ = [
        ("index", ctypes.c_uint32),
        ("type", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("description", ctypes.c_uint8 * 32),
        ("pixelformat", ctypes.c_uint32),
        ("mbus_code", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 3),
    ]


class v4l2_fract(ctypes.Structure):
    _fields_ = [
        ("numerator", ctypes.c_uint32),
        ("denominator", ctypes.c_uint32),
    ]


class v4l2_outputparm(ctypes.Structure):
    _fields_ = [
        ("capability", ctypes.c_uint32),
        ("outputmode", ctypes.c_uint32),
        ("timeperframe", v4l2_fract),
        ("extendedmode", ctypes.c_uint32),
        ("writebuffers", ctypes.c_uint32),
        ("reserved", ctypes.c_uint32 * 4),
    ]


class _parm_union(ctypes.Union):
    _fields_ = [
        ("output", v4l2_outputparm),
        ("raw_data", ctypes.c_uint8 * 200),
    ]


class v4l2_streamparm(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("parm", _parm_union),
    ]


VIDIOC_QUERYCAP = _IOR(ord("V"), 0, ctypes.sizeof(v4l2_capability))
VIDIOC_ENUM_FMT = _IOWR(ord("V"), 2, ctypes.sizeof(v4l2_fmtdesc))
VIDIOC_S_FMT = _IOWR(ord("V"), 5, ctypes.sizeof(v4l2_format))
VIDIOC_REQBUFS = _IOWR(ord("V"), 8, ctypes.sizeof(v4l2_requestbuffers))
VIDIOC_QUERYBUF = _IOWR(ord("V"), 9, ctypes.sizeof(v4l2_buffer))
VIDIOC_QBUF = _IOWR(ord("V"), 15, ctypes.sizeof(v4l2_buffer))
VIDIOC_EXPBUF = _IOWR(ord("V"), 16, ctypes.sizeof(v4l2_exportbuffer))
VIDIOC_DQBUF = _IOWR(ord("V"), 17, ctypes.sizeof(v4l2_buffer))
VIDIOC_STREAMON = _IOW(ord("V"), 18, ctypes.sizeof(ctypes.c_int))
VIDIOC_STREAMOFF = _IOW(ord("V"), 19, ctypes.sizeof(ctypes.c_int))
VIDIOC_S_PARM = _IOWR(ord("V"), 22, ctypes.sizeof(v4l2_streamparm))
VIDIOC_S_CTRL = _IOWR(ord("V"), 28, ctypes.sizeof(v4l2_control))
VIDIOC_G_EXT_CTRLS = _IOWR(ord("V"), 71, ctypes.sizeof(v4l2_ext_controls))
VIDIOC_S_EXT_CTRLS = _IOWR(ord("V"), 72, ctypes.sizeof(v4l2_ext_controls))


def enum_capture_fourccs(dev_path: str) -> set[str]:
    """Return set of 4-char pixel format codes supported on a V4L2 capture node."""
    fmts: set[str] = set()
    try:
        fd = os.open(dev_path, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        return fmts
    try:
        idx = 0
        while idx < 64:
            fdsc = v4l2_fmtdesc()
            fdsc.index = idx
            fdsc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            try:
                fcntl.ioctl(fd, VIDIOC_ENUM_FMT, fdsc)
            except OSError:
                break
            pf = fdsc.pixelformat
            code = bytes([pf & 0xFF, (pf >> 8) & 0xFF, (pf >> 16) & 0xFF, (pf >> 24) & 0xFF]).decode(
                "ascii", errors="ignore"
            )
            if len(code) == 4:
                fmts.add(code)
            idx += 1
    finally:
        os.close(fd)
    return fmts


def find_vpac_m2m_device(driver_prefix: str = "ti-vpac-viss") -> Optional[Tuple[str, str, str]]:
    """Return (dev_path, driver, card) for the first matching VPAC VISS M2M node."""
    for path in sorted(glob.glob("/dev/video*")):
        try:
            fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        except OSError:
            continue
        try:
            cap = v4l2_capability()
            fcntl.ioctl(fd, VIDIOC_QUERYCAP, cap)
            caps = cap.device_caps if (cap.capabilities & V4L2_CAP_DEVICE_CAPS) else cap.capabilities
            drv = cap.driver.decode("ascii", errors="ignore")
            card = cap.card.decode("ascii", errors="ignore")
            if (caps & V4L2_CAP_VIDEO_M2M) and drv.startswith(driver_prefix):
                return (path, drv, card)
        except OSError:
            pass
        finally:
            os.close(fd)
    return None


def find_vpac_msc_device() -> Optional[Tuple[str, str, str]]:
    """Return (dev_path, driver, card) for the TI VPAC0 MSC0 Hardware Scaler node."""
    return find_vpac_m2m_device(driver_prefix="ti-vpac-msc")


def find_vxe_enc_device(driver_prefix: str = "vxe-enc") -> Optional[Tuple[str, str, str]]:
    """Return (dev_path, driver, card) for the TI J721E VXE384 H.264 encoder node."""
    for path in sorted(glob.glob("/dev/video*")):
        try:
            fd = os.open(path, os.O_RDWR | os.O_NONBLOCK)
        except OSError:
            continue
        try:
            cap = v4l2_capability()
            fcntl.ioctl(fd, VIDIOC_QUERYCAP, cap)
            caps = cap.device_caps if (cap.capabilities & V4L2_CAP_DEVICE_CAPS) else cap.capabilities
            drv = cap.driver.decode("ascii", errors="ignore")
            card = cap.card.decode("ascii", errors="ignore")
            if (caps & V4L2_CAP_VIDEO_M2M_MPLANE) and drv.startswith(driver_prefix):
                return (path, drv, card)
        except OSError:
            pass
        finally:
            os.close(fd)
    return None


class VpacVissM2M:
    """Zero-extra-dependency V4L2 M2M wrapper for hardware VPAC0/VISS0 ISP."""

    def __init__(
        self,
        dev_path: Optional[str] = None,
        width: int = 1640,
        height: int = 1232,
        in_fourcc: str = "RG10",
        out_fourcc: str = "YUYV",
        dmabuf_in: bool = False,
        dmabuf_count: int = 4,
        export_cap_dmabuf: bool = False,
        cap_count: int = 1,
    ):
        if dev_path is None:
            found = find_vpac_m2m_device()
            if found is None:
                raise RuntimeError("No TI VPAC VISS V4L2 M2M device found (/dev/video*)")
            dev_path, self.driver, self.card = found
        else:
            self.driver = ""
            self.card = ""
        self.dev_path = dev_path
        self.width = width
        self.height = height
        self.in_fourcc = in_fourcc
        self.out_fourcc = out_fourcc
        self.dmabuf_in = dmabuf_in
        self.cap_count = max(1, int(cap_count))
        self.cap_dmabuf_fds: list[int] = []
        self.cap_dmabuf_fd: int = -1
        self.fd = os.open(dev_path, os.O_RDWR)

        cap = v4l2_capability()
        fcntl.ioctl(self.fd, VIDIOC_QUERYCAP, cap)
        self.driver = cap.driver.decode("ascii", errors="ignore")
        self.card = cap.card.decode("ascii", errors="ignore")

        self.in_size = self._set_fmt(V4L2_BUF_TYPE_VIDEO_OUTPUT, width, height, in_fourcc)
        self.out_size = self._set_fmt(V4L2_BUF_TYPE_VIDEO_CAPTURE, width, height, out_fourcc)

        if dmabuf_in:
            req = v4l2_requestbuffers()
            req.count = dmabuf_count
            req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT
            req.memory = V4L2_MEMORY_DMABUF
            fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
            if req.count < 1:
                raise RuntimeError("REQBUFS DMABUF failed on OUTPUT queue")
            self._out_mm = None
        else:
            self._out_mm = self._alloc_and_map(V4L2_BUF_TYPE_VIDEO_OUTPUT, 1)[0]
        self._cap_mms = self._alloc_and_map(V4L2_BUF_TYPE_VIDEO_CAPTURE, self.cap_count)
        self._cap_mm = self._cap_mms[0]
        self.cap_count = len(self._cap_mms)

        if export_cap_dmabuf:
            for idx in range(self.cap_count):
                eb = v4l2_exportbuffer()
                eb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
                eb.index = idx
                eb.plane = 0
                eb.flags = os.O_CLOEXEC | os.O_RDWR
                fcntl.ioctl(self.fd, VIDIOC_EXPBUF, eb)
                self.cap_dmabuf_fds.append(int(eb.fd))
            self.cap_dmabuf_fd = self.cap_dmabuf_fds[0]

        fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_OUTPUT))
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
        self._streaming = True
        self._ctrl_cache: dict[int, int] = {}

    def _set_fmt(self, buf_type: int, w: int, h: int, fourcc: str) -> int:
        fmt = v4l2_format()
        fmt.type = buf_type
        fmt.fmt.pix.width = w
        fmt.fmt.pix.height = h
        fmt.fmt.pix.pixelformat = _fourcc(fourcc)
        fmt.fmt.pix.field = V4L2_FIELD_NONE
        fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt)
        if buf_type == V4L2_BUF_TYPE_VIDEO_CAPTURE:
            actual = struct.pack("<I", fmt.fmt.pix.pixelformat).decode("ascii", errors="ignore")
            self.out_fourcc = actual
        return fmt.fmt.pix.sizeimage

    def _alloc_and_map(self, buf_type: int, count: int = 1) -> list[mmap.mmap]:
        req = v4l2_requestbuffers()
        req.count = count
        req.type = buf_type
        req.memory = V4L2_MEMORY_MMAP
        if buf_type == V4L2_BUF_TYPE_VIDEO_CAPTURE:
            # Request cacheable (non-coherent) DMA buffer so A72 NEON reads YUV
            # at full L1/L2 cache speed (~15x faster than uncached coherent mmap).
            req.flags = V4L2_MEMORY_FLAG_NON_COHERENT
        try:
            fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
        except OSError:
            req.flags = 0
            fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
        if req.count < 1:
            raise RuntimeError(f"REQBUFS failed for type {buf_type}")

        mms: list[mmap.mmap] = []
        for idx in range(int(req.count)):
            buf = v4l2_buffer()
            buf.type = buf_type
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = idx
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)
            mms.append(
                mmap.mmap(
                    self.fd,
                    buf.length,
                    mmap.MAP_SHARED,
                    mmap.PROT_READ | mmap.PROT_WRITE,
                    offset=buf.m.offset,
                )
            )
        return mms

    def set_ctrl(self, cid: int, val: int, force: bool = False) -> None:
        ival = int(val)
        if not force and self._ctrl_cache.get(cid) == ival:
            return
        c = v4l2_control(id=cid, value=ival)
        fcntl.ioctl(self.fd, VIDIOC_S_CTRL, c)
        self._ctrl_cache[cid] = ival

    def set_ext_bytes(self, cid: int, data: bytes) -> None:
        buf = ctypes.create_string_buffer(data, len(data))
        ec = v4l2_ext_control()
        ec.id = cid
        ec.size = len(data)
        ec.u.ptr = ctypes.cast(buf, ctypes.c_void_p).value
        ecs = v4l2_ext_controls()
        ecs.which = 0
        ecs.count = 1
        ecs.controls = ctypes.pointer(ec)
        fcntl.ioctl(self.fd, VIDIOC_S_EXT_CTRLS, ecs)

    def get_ext_bytes(self, cid: int, size: int) -> bytes:
        buf = ctypes.create_string_buffer(size)
        ec = v4l2_ext_control()
        ec.id = cid
        ec.size = size
        ec.u.ptr = ctypes.cast(buf, ctypes.c_void_p).value
        ecs = v4l2_ext_controls()
        ecs.which = 0
        ecs.count = 1
        ecs.controls = ctypes.pointer(ec)
        fcntl.ioctl(self.fd, VIDIOC_G_EXT_CTRLS, ecs)
        return buf.raw

    def set_lsc_table(self, table_bytes: Optional[bytes]) -> None:
        """Upload a 3088-byte custom 2D flat-field LSC table, or None to revert to radial."""
        if table_bytes is None:
            payload = bytes(VPAC_LSC_TABLE_BYTES)
        else:
            if len(table_bytes) != VPAC_LSC_TABLE_BYTES:
                raise ValueError(f"Expected {VPAC_LSC_TABLE_BYTES} bytes, got {len(table_bytes)}")
            payload = table_bytes
        self.set_ext_bytes(VPAC_CID_LSC_TABLE, payload)

    def get_h3a_stats(self) -> Optional[dict]:
        """Read latest hardware VISS0 H3A 8x6 AE/AWB paxel statistics (0% A72 CPU!)."""
        raw = self.get_ext_bytes(VPAC_CID_H3A_STATS, VPAC_H3A_STATS_BYTES)
        magic, cols, rows, blk_per_win, in_bits, frame_seq = struct.unpack_from("<IHHHHI", raw, 0)
        if magic != VPAC_H3A_MAGIC or cols != VPAC_H3A_COLS or rows != VPAC_H3A_ROWS:
            return None
        vals = struct.unpack_from(f"<{VPAC_H3A_PAXELS * 4}H", raw, 16)
        paxels = [
            (vals[i * 4], vals[i * 4 + 1], vals[i * 4 + 2], vals[i * 4 + 3])
            for i in range(VPAC_H3A_PAXELS)
        ]
        return {
            "cols": cols,
            "rows": rows,
            "blk_per_win": blk_per_win,
            "in_bits": in_bits,
            "frame_seq": frame_seq,
            "paxels": paxels,  # list of (r_avg, g_avg, b_avg, unsat) in 10-bit [0..1023]
        }

    def set_isp_params(
        self,
        r_gain: float = 1.0,
        b_gain: float = 1.0,
        global_gain: float = 1.0,
        black_level: int = 64,
        gamma: float | bool = 2.2,
        contrast: int = 100,
        saturation: int = 100,
        sharpness: int = 25,
        nsf4_strength: int = 30,
        dpc_strength: int = 50,
        lsc_strength: int = 45,
        glbce_strength: int = 0,
        ccm: bool = True,
    ) -> None:
        if isinstance(gamma, bool):
            gamma_centi = 220 if gamma else 100
        else:
            gamma_centi = max(100, min(300, int(round(float(gamma) * 100.0))))
        self.set_ctrl(V4L2_CID_RED_BALANCE, max(100, min(4000, int(round(r_gain * 1000)))))
        self.set_ctrl(V4L2_CID_BLUE_BALANCE, max(100, min(4000, int(round(b_gain * 1000)))))
        self.set_ctrl(V4L2_CID_GAIN, max(100, min(4000, int(round(global_gain * 1000)))))
        self.set_ctrl(V4L2_CID_BRIGHTNESS, max(0, min(1023, int(black_level))))
        self.set_ctrl(V4L2_CID_GAMMA, gamma_centi)
        self.set_ctrl(V4L2_CID_CONTRAST, max(50, min(150, int(contrast))))
        self.set_ctrl(V4L2_CID_SATURATION, max(0, min(200, int(saturation))))
        self.set_ctrl(V4L2_CID_SHARPNESS, max(0, min(100, int(sharpness))))
        self.set_ctrl(VPAC_CID_NSF4_STRENGTH, max(0, min(100, int(nsf4_strength))))
        self.set_ctrl(VPAC_CID_DPC_STRENGTH, max(0, min(100, int(dpc_strength))))
        self.set_ctrl(VPAC_CID_LSC_STRENGTH, max(0, min(100, int(lsc_strength))))
        self.set_ctrl(VPAC_CID_GLBCE_STRENGTH, max(0, min(100, int(glbce_strength))))
        self.set_ctrl(VPAC_CID_CCM_ENABLE, 1 if ccm else 0)

    def process_dmabuf(
        self, dmabuf_fd: int, buf_index: int = 0, timeout_s: float = 1.0, cap_index: int = 0
    ) -> mmap.mmap:
        """Zero-copy input via DMABUF fd; returns mapped capture buffer."""
        obuf = v4l2_buffer()
        obuf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT
        obuf.memory = V4L2_MEMORY_DMABUF
        obuf.index = buf_index
        obuf.m.fd = dmabuf_fd
        obuf.bytesused = self.in_size
        obuf.length = self.in_size

        cbuf = v4l2_buffer()
        cbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        cbuf.memory = V4L2_MEMORY_MMAP
        cbuf.index = cap_index

        fcntl.ioctl(self.fd, VIDIOC_QBUF, cbuf)
        fcntl.ioctl(self.fd, VIDIOC_QBUF, obuf)

        r, _, _ = select.select([self.fd], [], [], timeout_s)
        if not r:
            raise TimeoutError("VPAC VISS M2M DMABUF timeout")

        fcntl.ioctl(self.fd, VIDIOC_DQBUF, cbuf)
        fcntl.ioctl(self.fd, VIDIOC_DQBUF, obuf)
        if (cbuf.flags & V4L2_BUF_FLAG_ERROR) or (obuf.flags & V4L2_BUF_FLAG_ERROR):
            raise RuntimeError(f"VPAC VISS M2M frame error (cb=0x{cbuf.flags:x} ob=0x{obuf.flags:x})")
        return self._cap_mms[cap_index]

    def process_raw(self, raw_bytes: bytes, timeout_s: float = 1.0) -> bytes:
        self._out_mm.seek(0)
        self._out_mm.write(raw_bytes[: self.in_size])

        obuf = v4l2_buffer()
        obuf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT
        obuf.memory = V4L2_MEMORY_MMAP
        obuf.index = 0
        obuf.bytesused = self.in_size

        cbuf = v4l2_buffer()
        cbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        cbuf.memory = V4L2_MEMORY_MMAP
        cbuf.index = 0

        fcntl.ioctl(self.fd, VIDIOC_QBUF, cbuf)
        fcntl.ioctl(self.fd, VIDIOC_QBUF, obuf)

        r, _, _ = select.select([self.fd], [], [], timeout_s)
        if not r:
            raise TimeoutError("VPAC VISS M2M timeout waiting for capture buffer")

        fcntl.ioctl(self.fd, VIDIOC_DQBUF, cbuf)
        fcntl.ioctl(self.fd, VIDIOC_DQBUF, obuf)
        if (cbuf.flags & V4L2_BUF_FLAG_ERROR) or (obuf.flags & V4L2_BUF_FLAG_ERROR):
            raise RuntimeError(f"VPAC VISS M2M frame error (cb=0x{cbuf.flags:x} ob=0x{obuf.flags:x})")

        self._cap_mm.seek(0)
        return self._cap_mm.read(self.out_size)

    def close(self) -> None:
        if getattr(self, "_streaming", False):
            try:
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_OUTPUT))
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
            except OSError:
                pass
            self._streaming = False
        if getattr(self, "_out_mm", None) is not None:
            self._out_mm.close()
            self._out_mm = None
        for mm in getattr(self, "_cap_mms", []):
            mm.close()
        self._cap_mms = []
        self._cap_mm = None
        for fd_i in getattr(self, "cap_dmabuf_fds", []):
            if fd_i >= 0:
                os.close(fd_i)
        self.cap_dmabuf_fds = []
        self.cap_dmabuf_fd = -1
        if getattr(self, "fd", -1) >= 0:
            os.close(self.fd)
            self.fd = -1

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class VpacMscM2M:
    """Zero-copy V4L2 M2M wrapper for TI VPAC0 MSC0 5-tap 32-phase Hardware Scaler.

    Supports NV12 -> NV12 and GREY -> GREY scaling (1/4x .. 1x) with optional
    DMABUF input directly from VpacVissM2M(out_fourcc='NV12', export_cap_dmabuf=True).
    """

    def __init__(
        self,
        dev_path: Optional[str] = None,
        in_width: int = 1640,
        in_height: int = 1232,
        out_width: int = 820,
        out_height: int = 616,
        fourcc: str = "NV12",
        in_fourcc: Optional[str] = None,
        out_fourcc: Optional[str] = None,
        dmabuf_in: bool = True,
        dmabuf_count: int = 2,
        cap_count: int = 1,
        export_cap_dmabuf: bool = False,
    ):
        if dev_path is None:
            found = find_vpac_msc_device()
            if found is None:
                raise RuntimeError("No TI VPAC MSC0 V4L2 M2M device found (/dev/video*)")
            dev_path, self.driver, self.card = found
        else:
            self.driver = ""
            self.card = ""
        self.dev_path = dev_path
        self.in_width = in_width
        self.in_height = in_height
        self.out_width = out_width
        self.out_height = out_height
        self.in_fourcc = in_fourcc or fourcc
        self.out_fourcc = out_fourcc or fourcc
        self.fourcc = self.out_fourcc
        self.dmabuf_in = dmabuf_in
        self.cap_count = max(1, int(cap_count))
        self.cap_dmabuf_fds: list[int] = []
        self.cap_dmabuf_fd: int = -1
        self.fd = os.open(dev_path, os.O_RDWR)

        cap = v4l2_capability()
        fcntl.ioctl(self.fd, VIDIOC_QUERYCAP, cap)
        self.driver = cap.driver.decode("ascii", errors="ignore")
        self.card = cap.card.decode("ascii", errors="ignore")

        self.in_size = self._set_fmt(V4L2_BUF_TYPE_VIDEO_OUTPUT, in_width, in_height, self.in_fourcc)
        self.out_size = self._set_fmt(V4L2_BUF_TYPE_VIDEO_CAPTURE, out_width, out_height, self.out_fourcc)

        if dmabuf_in:
            req = v4l2_requestbuffers()
            req.count = max(1, int(dmabuf_count))
            req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT
            req.memory = V4L2_MEMORY_DMABUF
            fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
            if req.count < 1:
                raise RuntimeError("MSC REQBUFS DMABUF failed on OUTPUT queue")
            self._out_mm = None
        else:
            self._out_mm = self._alloc_and_map(V4L2_BUF_TYPE_VIDEO_OUTPUT, 1)[0]
        self._cap_mms = self._alloc_and_map(V4L2_BUF_TYPE_VIDEO_CAPTURE, self.cap_count)
        self._cap_mm = self._cap_mms[0]
        self.cap_count = len(self._cap_mms)

        if export_cap_dmabuf:
            for idx in range(self.cap_count):
                eb = v4l2_exportbuffer()
                eb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
                eb.index = idx
                eb.plane = 0
                eb.flags = os.O_CLOEXEC | os.O_RDWR
                fcntl.ioctl(self.fd, VIDIOC_EXPBUF, eb)
                self.cap_dmabuf_fds.append(int(eb.fd))
            self.cap_dmabuf_fd = self.cap_dmabuf_fds[0]

        fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_OUTPUT))
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
        self._streaming = True

    def _set_fmt(self, buf_type: int, w: int, h: int, fourcc: str) -> int:
        fmt = v4l2_format()
        fmt.type = buf_type
        fmt.fmt.pix.width = w
        fmt.fmt.pix.height = h
        fmt.fmt.pix.pixelformat = _fourcc(fourcc)
        fmt.fmt.pix.field = V4L2_FIELD_NONE
        fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt)
        if buf_type == V4L2_BUF_TYPE_VIDEO_CAPTURE:
            self.out_width = int(fmt.fmt.pix.width)
            self.out_height = int(fmt.fmt.pix.height)
        return int(fmt.fmt.pix.sizeimage)

    def _alloc_and_map(self, buf_type: int, count: int = 1) -> list[mmap.mmap]:
        req = v4l2_requestbuffers()
        req.count = count
        req.type = buf_type
        req.memory = V4L2_MEMORY_MMAP
        if buf_type == V4L2_BUF_TYPE_VIDEO_CAPTURE:
            req.flags = V4L2_MEMORY_FLAG_NON_COHERENT
        try:
            fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
        except OSError:
            req.flags = 0
            fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
        if req.count < 1:
            raise RuntimeError(f"MSC REQBUFS failed for type {buf_type}")

        mms: list[mmap.mmap] = []
        for idx in range(int(req.count)):
            buf = v4l2_buffer()
            buf.type = buf_type
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = idx
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)
            mms.append(
                mmap.mmap(
                    self.fd,
                    buf.length,
                    mmap.MAP_SHARED,
                    mmap.PROT_READ | mmap.PROT_WRITE,
                    offset=buf.m.offset,
                )
            )
        return mms

    def scale_dmabuf(
        self, dmabuf_fd: int, timeout_s: float = 1.0, in_index: int = 0, cap_index: int = 0
    ) -> mmap.mmap:
        """Zero-copy scale from an exported DMABUF fd; returns mapped capture buffer."""
        obuf = v4l2_buffer()
        obuf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT
        obuf.memory = V4L2_MEMORY_DMABUF
        obuf.index = in_index
        obuf.m.fd = dmabuf_fd
        obuf.bytesused = self.in_size
        obuf.length = self.in_size

        cbuf = v4l2_buffer()
        cbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        cbuf.memory = V4L2_MEMORY_MMAP
        cbuf.index = cap_index

        fcntl.ioctl(self.fd, VIDIOC_QBUF, cbuf)
        fcntl.ioctl(self.fd, VIDIOC_QBUF, obuf)

        r, _, _ = select.select([self.fd], [], [], timeout_s)
        if not r:
            raise TimeoutError("VPAC MSC0 M2M DMABUF timeout")

        fcntl.ioctl(self.fd, VIDIOC_DQBUF, cbuf)
        fcntl.ioctl(self.fd, VIDIOC_DQBUF, obuf)
        if (cbuf.flags & V4L2_BUF_FLAG_ERROR) or (obuf.flags & V4L2_BUF_FLAG_ERROR):
            raise RuntimeError(f"VPAC MSC0 M2M frame error (cb=0x{cbuf.flags:x} ob=0x{obuf.flags:x})")
        return self._cap_mms[cap_index]

    def scale_bytes(self, src_bytes: bytes, timeout_s: float = 1.0) -> bytes:
        self._out_mm.seek(0)
        self._out_mm.write(src_bytes[: self.in_size])

        obuf = v4l2_buffer()
        obuf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT
        obuf.memory = V4L2_MEMORY_MMAP
        obuf.index = 0
        obuf.bytesused = self.in_size

        cbuf = v4l2_buffer()
        cbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        cbuf.memory = V4L2_MEMORY_MMAP
        cbuf.index = 0

        fcntl.ioctl(self.fd, VIDIOC_QBUF, cbuf)
        fcntl.ioctl(self.fd, VIDIOC_QBUF, obuf)

        r, _, _ = select.select([self.fd], [], [], timeout_s)
        if not r:
            raise TimeoutError("VPAC MSC0 M2M timeout")

        fcntl.ioctl(self.fd, VIDIOC_DQBUF, cbuf)
        fcntl.ioctl(self.fd, VIDIOC_DQBUF, obuf)
        if (cbuf.flags & V4L2_BUF_FLAG_ERROR) or (obuf.flags & V4L2_BUF_FLAG_ERROR):
            raise RuntimeError(f"VPAC MSC0 M2M frame error (cb=0x{cbuf.flags:x} ob=0x{obuf.flags:x})")

        self._cap_mm.seek(0)
        return self._cap_mm.read(self.out_size)

    def close(self) -> None:
        if getattr(self, "_streaming", False):
            try:
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_OUTPUT))
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
            except OSError:
                pass
            self._streaming = False
        if getattr(self, "_out_mm", None) is not None:
            self._out_mm.close()
            self._out_mm = None
        for mm in getattr(self, "_cap_mms", []):
            mm.close()
        self._cap_mms = []
        self._cap_mm = None
        for fd_i in getattr(self, "cap_dmabuf_fds", []):
            if fd_i >= 0:
                os.close(fd_i)
        self.cap_dmabuf_fds = []
        self.cap_dmabuf_fd = -1
        if getattr(self, "fd", -1) >= 0:
            os.close(self.fd)
            self.fd = -1

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class VxeH264Enc:
    """Zero-copy V4L2 M2M MPLANE wrapper for TI J721E VXE384 Hardware H.264 Encoder."""

    def __init__(
        self,
        dev_path: Optional[str] = None,
        width: int = 1016,
        height: int = 760,
        fps: int = 30,
        bitrate: int = 12_000_000,
        in_count: int = 2,
        cap_count: int = 4,
    ):
        if dev_path is None:
            found = find_vxe_enc_device()
            if found is None:
                raise RuntimeError("No TI VXE384 H.264 encoder device found (/dev/video*)")
            dev_path, self.driver, self.card = found
        else:
            self.driver = ""
            self.card = ""
        self.dev_path = dev_path
        self.fd = os.open(dev_path, os.O_RDWR)
        self._streaming = False
        self._cap_mms: list[mmap.mmap] = []

        cap = v4l2_capability()
        fcntl.ioctl(self.fd, VIDIOC_QUERYCAP, cap)
        self.driver = cap.driver.decode("ascii", errors="ignore")
        self.card = cap.card.decode("ascii", errors="ignore")

        for cid, val in (
            (V4L2_CID_MPEG_VIDEO_BITRATE, int(bitrate)),
            (V4L2_CID_MPEG_VIDEO_GOP_SIZE, max(1, int(fps))),
            (V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, max(1, int(fps))),
        ):
            try:
                fcntl.ioctl(self.fd, VIDIOC_S_CTRL, v4l2_control(id=cid, value=val))
            except OSError:
                pass

        # Set target framerate via VIDIOC_S_PARM before S_FMT so rate control & SPS VUI match
        try:
            sp = v4l2_streamparm()
            sp.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
            sp.parm.output.timeperframe.numerator = 1
            sp.parm.output.timeperframe.denominator = max(1, int(fps))
            fcntl.ioctl(self.fd, VIDIOC_S_PARM, sp)
        except OSError:
            pass

        # Capture (H.264) format first, then Output (NV12) triggers stream creation
        fmt_c = v4l2_format()
        fmt_c.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
        fmt_c.fmt.pix_mp.width = width
        fmt_c.fmt.pix_mp.height = height
        fmt_c.fmt.pix_mp.pixelformat = _fourcc("H264")
        fmt_c.fmt.pix_mp.num_planes = 1
        fmt_c.fmt.pix_mp.field = V4L2_FIELD_NONE
        fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt_c)
        self.out_size = int(fmt_c.fmt.pix_mp.plane_fmt[0].sizeimage)

        fmt_o = v4l2_format()
        fmt_o.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
        fmt_o.fmt.pix_mp.width = width
        fmt_o.fmt.pix_mp.height = height
        fmt_o.fmt.pix_mp.pixelformat = _fourcc("NV12")
        fmt_o.fmt.pix_mp.num_planes = 1
        fmt_o.fmt.pix_mp.field = V4L2_FIELD_NONE
        fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt_o)
        self.width = int(fmt_o.fmt.pix_mp.width)
        self.height = int(fmt_o.fmt.pix_mp.height)
        self.in_size = int(fmt_o.fmt.pix_mp.plane_fmt[0].sizeimage)

        req_o = v4l2_requestbuffers()
        req_o.count = max(2, int(in_count))
        req_o.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
        req_o.memory = V4L2_MEMORY_DMABUF
        fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req_o)
        self.in_count = int(req_o.count)

        req_c = v4l2_requestbuffers()
        req_c.count = max(2, int(cap_count))
        req_c.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
        req_c.memory = V4L2_MEMORY_MMAP
        fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req_c)
        self.cap_count = int(req_c.count)

        for idx in range(self.cap_count):
            pl = (v4l2_plane * 1)()
            buf = v4l2_buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = idx
            buf.length = 1
            buf.m.planes = pl
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)
            mm = mmap.mmap(
                self.fd,
                pl[0].length,
                mmap.MAP_SHARED,
                mmap.PROT_READ | mmap.PROT_WRITE,
                offset=pl[0].m.mem_offset,
            )
            self._cap_mms.append(mm)
            fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)

        fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE))
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE))
        self._streaming = True

    def encode_dmabuf(self, dmabuf_fd: int, in_index: int = 0, timeout_s: float = 1.0) -> bytes:
        """Zero-copy encode one NV12 DMABUF frame into Annex-B H.264 bytes."""
        opl = (v4l2_plane * 1)()
        opl[0].m.fd = dmabuf_fd
        opl[0].bytesused = self.in_size
        opl[0].length = self.in_size
        obuf = v4l2_buffer()
        obuf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
        obuf.memory = V4L2_MEMORY_DMABUF
        obuf.index = in_index % self.in_count
        obuf.length = 1
        obuf.m.planes = opl
        fcntl.ioctl(self.fd, VIDIOC_QBUF, obuf)

        r, _, _ = select.select([self.fd], [], [], timeout_s)
        if not r:
            raise TimeoutError("VXE384 H.264 encode timeout")

        cpl = (v4l2_plane * 1)()
        cbuf = v4l2_buffer()
        cbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
        cbuf.memory = V4L2_MEMORY_MMAP
        cbuf.length = 1
        cbuf.m.planes = cpl
        fcntl.ioctl(self.fd, VIDIOC_DQBUF, cbuf)
        cap_err = bool(cbuf.flags & V4L2_BUF_FLAG_ERROR)
        nbytes = int(cpl[0].bytesused)
        data = bytes(memoryview(self._cap_mms[cbuf.index])[:nbytes]) if (nbytes > 0 and not cap_err) else b""
        fcntl.ioctl(self.fd, VIDIOC_QBUF, cbuf)

        # Dequeue finished input DMABUF
        dpl = (v4l2_plane * 1)()
        dbuf = v4l2_buffer()
        dbuf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
        dbuf.memory = V4L2_MEMORY_DMABUF
        dbuf.length = 1
        dbuf.m.planes = dpl
        fcntl.ioctl(self.fd, VIDIOC_DQBUF, dbuf)
        if cap_err or (dbuf.flags & V4L2_BUF_FLAG_ERROR):
            raise RuntimeError(f"VXE384 H.264 buffer error (cb=0x{cbuf.flags:x} ob=0x{dbuf.flags:x})")
        return data

    def close(self) -> None:
        if getattr(self, "_streaming", False):
            try:
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE))
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE))
            except OSError:
                pass
            self._streaming = False
        for mm in getattr(self, "_cap_mms", []):
            mm.close()
        self._cap_mms = []
        if getattr(self, "fd", -1) >= 0:
            os.close(self.fd)
            self.fd = -1


def compute_flat_field_lsc(
    raw_bytes: bytes,
    width: int,
    height: int,
    bits: int = 10,
    black_level: int = 64,
    gen: int = 1,
) -> tuple[bytes, dict]:
    """Compute a 64x64 2D per-channel flat-field LSC table from a uniform Bayer frame.

    Returns (table_bytes[14352], summary_dict).
    Each Bayer phase c0=(0,0), c1=(0,1), c2=(1,0), c3=(1,1) is calibrated
    independently in Q8+1 format (gain = 1 + v/256, v in 0..255), removing both
    radial luminance vignetting and radial/asymmetric color shading.
    """
    import numpy as np

    gw = ((width + 63) // 64) + 1
    gh = ((height + 63) // 64) + 1
    if gw * gh > VPAC_LSC_MAX_ENTRIES:
        raise ValueError(f"LSC grid {gw}x{gh} exceeds {VPAC_LSC_MAX_ENTRIES} entries")

    if bits > 8:
        arr = np.frombuffer(raw_bytes, dtype=np.uint16, count=width * height).reshape((height, width))
    else:
        arr = np.frombuffer(raw_bytes, dtype=np.uint8, count=width * height).reshape((height, width))

    planes = [
        np.maximum(arr[0::2, 0::2].astype(np.float32) - black_level, 1.0),
        np.maximum(arr[0::2, 1::2].astype(np.float32) - black_level, 1.0),
        np.maximum(arr[1::2, 0::2].astype(np.float32) - black_level, 1.0),
        np.maximum(arr[1::2, 1::2].astype(np.float32) - black_level, 1.0),
    ]
    ph, pw = planes[0].shape

    grids = np.zeros((4, gh, gw), dtype=np.float32)
    half_win = 16  # 32x32 half-res pixels = 64x64 full-res pixels around each vertex
    for gy in range(gh):
        cy = min(ph - 1, gy * 32)
        y0, y1 = max(0, cy - half_win), min(ph, cy + half_win + 1)
        for gx in range(gw):
            cx = min(pw - 1, gx * 32)
            x0, x1 = max(0, cx - half_win), min(pw, cx + half_win + 1)
            for c in range(4):
                # Use median to reject isolated hot pixels or small specks on the target
                grids[c, gy, gx] = float(np.median(planes[c][y0:y1, x0:x1]))

    # Gentle 3x3 [1,2,1] separable smoothing on the coarse mesh for buttery gradients
    for c in range(4):
        g = grids[c]
        pad_x = np.pad(g, ((0, 0), (1, 1)), mode="edge")
        sm = 0.25 * pad_x[:, :-2] + 0.5 * pad_x[:, 1:-1] + 0.25 * pad_x[:, 2:]
        pad_y = np.pad(sm, ((1, 1), (0, 0)), mode="edge")
        grids[c] = 0.25 * pad_y[:-2, :] + 0.5 * pad_y[1:-1, :] + 0.25 * pad_y[2:, :]

    # Per-channel inverse gain normalized to each channel's 98th percentile peak
    # so both luminance falloff and color cast vanish uniformly across the frame.
    q8 = np.zeros((4, gh, gw), dtype=np.uint8)
    max_gains = []
    for c in range(4):
        peak = float(np.percentile(grids[c], 98))
        floor_v = max(peak * 0.25, 1.0)
        gain = peak / np.maximum(grids[c], floor_v)
        gain = np.clip(gain, 1.0, 1.996)
        # Shift so minimum gain in the grid is >= 1.0 (avoid wasting headroom)
        min_g = float(gain.min())
        if min_g > 1.0:
            gain = np.clip(gain / min_g, 1.0, 1.996)
        q8[c] = np.clip(np.round((gain - 1.0) * 256.0), 0, 255).astype(np.uint8)
        max_gains.append(round(float(gain.max()), 3))

    entries = []
    for gy in range(gh):
        for gx in range(gw):
            w32 = (
                int(q8[0, gy, gx])
                | (int(q8[1, gy, gx]) << 8)
                | (int(q8[2, gy, gx]) << 16)
                | (int(q8[3, gy, gx]) << 24)
            )
            entries.append(w32)
    while len(entries) < VPAC_LSC_MAX_ENTRIES:
        entries.append(0)

    hdr = struct.pack("<IHHII", VPAC_LSC_MAGIC, gw, gh, int(gen), 0)
    body = struct.pack(f"<{VPAC_LSC_MAX_ENTRIES}I", *entries)
    tbl = hdr + body
    assert len(tbl) == VPAC_LSC_TABLE_BYTES
    return tbl, {"gw": gw, "gh": gh, "max_gains": max_gains, "gen": int(gen)}


if __name__ == "__main__":
    import argparse
    import cv2
    import numpy as np

    ap = argparse.ArgumentParser(description="Test & benchmark VPAC VISS V4L2 M2M ISP")
    ap.add_argument("--raw", default="/tmp/imx219_live.raw", help="Input RG10 raw file")
    ap.add_argument("--width", type=int, default=1640)
    ap.add_argument("--height", type=int, default=1232)
    ap.add_argument("--out-png", default="/tmp/vpac_out.png")
    ap.add_argument("--iters", type=int, default=50)
    ap.add_argument("--r-gain", type=float, default=1.0)
    ap.add_argument("--b-gain", type=float, default=1.0)
    ap.add_argument("--black-level", type=int, default=64)
    ap.add_argument("--gamma-val", type=float, default=2.2)
    ap.add_argument("--contrast", type=int, default=100)
    ap.add_argument("--sat", type=int, default=100)
    ap.add_argument("--ee", type=int, default=25)
    ap.add_argument("--nsf4", type=int, default=30)
    ap.add_argument("--dpc", type=int, default=50)
    ap.add_argument("--lsc", type=int, default=45)
    ap.add_argument("--glbce", type=int, default=0)
    ap.add_argument("--auto-wb", action="store_true", help="Compute gray-world AWB gains from raw frame")
    ap.add_argument("--no-ccm", action="store_true")
    ap.add_argument("--no-gamma", action="store_true")
    args = ap.parse_args()

    frame_bytes = args.width * args.height * 2
    with open(args.raw, "rb") as f:
        raw = f.read(frame_bytes)
    assert len(raw) == frame_bytes, f"Expected {frame_bytes} bytes, got {len(raw)}"

    r_gain, b_gain = args.r_gain, args.b_gain
    if args.auto_wb:
        arr = np.frombuffer(raw, dtype=np.uint16).reshape((args.height, args.width))
        r_m = max(float(arr[0::8, 0::8].mean()) - args.black_level, 1.0)
        g_m = max(float(((arr[0::8, 1::8].astype(np.float32) + arr[1::8, 0::8].astype(np.float32)) * 0.5).mean()) - args.black_level, 1.0)
        b_m = max(float(arr[1::8, 1::8].mean()) - args.black_level, 1.0)
        r_gain = float(np.clip(g_m / r_m, 0.55, 2.8))
        b_gain = float(np.clip(g_m / b_m, 0.55, 3.0))
        print(f"Auto-WB from RAW: r_gain={r_gain:.3f}, b_gain={b_gain:.3f}")

    with VpacVissM2M(width=args.width, height=args.height) as m2m:
        print(f"Opened {m2m.dev_path}: driver={m2m.driver} card={m2m.card}")
        m2m.set_isp_params(
            r_gain=r_gain,
            b_gain=b_gain,
            black_level=args.black_level,
            gamma=1.0 if args.no_gamma else args.gamma_val,
            contrast=args.contrast,
            saturation=args.sat,
            sharpness=args.ee,
            nsf4_strength=args.nsf4,
            dpc_strength=args.dpc,
            lsc_strength=args.lsc,
            glbce_strength=args.glbce,
            ccm=not args.no_ccm,
        )
        # Warmup
        yuyv = m2m.process_raw(raw)
        yuyv_arr = np.frombuffer(yuyv, dtype=np.uint8).reshape((args.height, args.width, 2))
        bgr = cv2.cvtColor(yuyv_arr, cv2.COLOR_YUV2BGR_YUYV)
        cv2.imwrite(args.out_png, bgr)
        print(f"Saved {args.out_png} ({bgr.shape[1]}x{bgr.shape[0]}), mean BGR={bgr.mean(axis=(0,1)).round(1)}")

        # Benchmark loop
        t0 = time.perf_counter()
        for _ in range(args.iters):
            yuyv = m2m.process_raw(raw)
        dt = time.perf_counter() - t0
        print(f"Benchmark ({args.iters} frames {args.width}x{args.height}): "
              f"{dt/args.iters*1000:.2f} ms/frame ({args.iters/dt:.1f} FPS)")
