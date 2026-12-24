#!/usr/bin/env python3
"""Minimal zero-dependency Linux V4L2 MMAP capture and media-ctl discovery."""

from __future__ import annotations

import ctypes
import fcntl
import glob
import mmap
import os
import re
import select
import subprocess
import time
from dataclasses import dataclass
from typing import Optional

# V4L2 ioctl direction & encoding helpers (Linux asm-generic/ioctl.h)
_IOC_NRBITS = 8
_IOC_TYPEBITS = 8
_IOC_SIZEBITS = 14
_IOC_NRSHIFT = 0
_IOC_TYPESHIFT = _IOC_NRSHIFT + _IOC_NRBITS
_IOC_SIZESHIFT = _IOC_TYPESHIFT + _IOC_TYPEBITS
_IOC_DIRSHIFT = _IOC_SIZESHIFT + _IOC_SIZEBITS

_IOC_NONE = 0
_IOC_WRITE = 1
_IOC_READ = 2


def _IOC(direction: int, ioc_type: str, nr: int, size: int) -> int:
    return (
        (direction << _IOC_DIRSHIFT)
        | (ord(ioc_type) << _IOC_TYPESHIFT)
        | (nr << _IOC_NRSHIFT)
        | (size << _IOC_SIZESHIFT)
    )


def _IOW(ioc_type: str, nr: int, struct_cls) -> int:
    return _IOC(_IOC_WRITE, ioc_type, nr, ctypes.sizeof(struct_cls))


def _IOWR(ioc_type: str, nr: int, struct_cls) -> int:
    return _IOC(_IOC_READ | _IOC_WRITE, ioc_type, nr, ctypes.sizeof(struct_cls))


def v4l2_fourcc(a: str, b: str, c: str, d: str) -> int:
    return ord(a) | (ord(b) << 8) | (ord(c) << 16) | (ord(d) << 24)


V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_BUF_FLAG_ERROR = 0x0040
V4L2_FIELD_NONE = 1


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


class _v4l2_format_union(ctypes.Union):
    _fields_ = [
        ("pix", v4l2_pix_format),
        ("raw_data", ctypes.c_uint8 * 200),
        ("_align", ctypes.c_void_p),  # match kernel union pointer alignment (offset 8, sizeof 208 on 64-bit)
    ]


class v4l2_format(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_uint32),
        ("fmt", _v4l2_format_union),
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
    _fields_ = [
        ("tv_sec", ctypes.c_long),
        ("tv_usec", ctypes.c_long),
    ]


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


class _v4l2_buffer_m(ctypes.Union):
    _fields_ = [
        ("offset", ctypes.c_uint32),
        ("userptr", ctypes.c_ulong),
        ("planes", ctypes.c_void_p),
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
        ("m", _v4l2_buffer_m),
        ("length", ctypes.c_uint32),
        ("reserved2", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
    ]


class v4l2_control(ctypes.Structure):
    _fields_ = [
        ("id", ctypes.c_uint32),
        ("value", ctypes.c_int32),
    ]


class _v4l2_ext_control_val(ctypes.Union):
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
        ("reserved2", ctypes.c_uint32 * 1),
        ("v", _v4l2_ext_control_val),
    ]


class v4l2_ext_controls(ctypes.Structure):
    _fields_ = [
        ("which", ctypes.c_uint32),
        ("count", ctypes.c_uint32),
        ("error_idx", ctypes.c_uint32),
        ("request_fd", ctypes.c_int32),
        ("reserved", ctypes.c_uint32 * 1),
        ("controls", ctypes.POINTER(v4l2_ext_control)),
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


VIDIOC_G_FMT = _IOWR("V", 4, v4l2_format)
VIDIOC_S_FMT = _IOWR("V", 5, v4l2_format)
VIDIOC_REQBUFS = _IOWR("V", 8, v4l2_requestbuffers)
VIDIOC_QUERYBUF = _IOWR("V", 9, v4l2_buffer)
VIDIOC_QBUF = _IOWR("V", 15, v4l2_buffer)
VIDIOC_EXPBUF = _IOWR("V", 16, v4l2_exportbuffer)
VIDIOC_DQBUF = _IOWR("V", 17, v4l2_buffer)
VIDIOC_STREAMON = _IOW("V", 18, ctypes.c_int)
VIDIOC_STREAMOFF = _IOW("V", 19, ctypes.c_int)
VIDIOC_G_CTRL = _IOWR("V", 27, v4l2_control)
VIDIOC_S_CTRL = _IOWR("V", 28, v4l2_control)
VIDIOC_G_EXT_CTRLS = _IOWR("V", 71, v4l2_ext_controls)
VIDIOC_S_EXT_CTRLS = _IOWR("V", 72, v4l2_ext_controls)

# Standard V4L2 subdev control IDs used by imx219, imx477, and vd56g3/vd66gy
V4L2_CID_EXPOSURE = 0x00980911
V4L2_CID_EXPOSURE_AUTO = 0x009A0901
V4L2_CID_AUTO_EXPOSURE_BIAS = 0x009A0913
V4L2_CID_3A_LOCK = 0x009A091B
V4L2_CID_VBLANK = 0x009E0901
V4L2_CID_HBLANK = 0x009E0902
V4L2_CID_ANALOGUE_GAIN = 0x009E0903
V4L2_CID_TEST_PATTERN = 0x009F0903
V4L2_CID_DIGITAL_GAIN = 0x009F0905


@dataclass
class MediaCameraInfo:
    cam_id: str          # "csi0" or "csi1"
    driver: str          # "imx219", "imx477", or "vd56g3"
    display_name: str
    media_dev: str
    video_dev: str
    sensor_entity: str
    sensor_subdev: str
    bridge_entity: str
    csi2rx_entity: Optional[str] = None


def discover_cameras() -> dict[str, MediaCameraInfo]:
    """Scan /dev/media* and discover TI CSI2RX pipelines (IMX219, IMX477, VD66GY)."""
    found: dict[str, MediaCameraInfo] = {}
    for mdev in sorted(glob.glob("/dev/media*")):
        try:
            out = subprocess.check_output(
                ["media-ctl", "-d", mdev, "-p"],
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=3,
            )
        except (subprocess.SubprocessError, OSError):
            continue
        if "j721e-csi2rx" not in out:
            continue

        # Parse entities and their device nodes
        entities: list[tuple[str, Optional[str]]] = []
        cur_name: Optional[str] = None
        cur_node: Optional[str] = None
        for line in out.splitlines():
            m = re.match(r"^- entity \d+:\s+(.+?)\s+\(", line)
            if m:
                if cur_name is not None:
                    entities.append((cur_name, cur_node))
                cur_name = m.group(1).strip()
                cur_node = None
                continue
            m_node = re.search(r"device node name\s+(\S+)", line)
            if m_node:
                cur_node = m_node.group(1).strip()
        if cur_name is not None:
            entities.append((cur_name, cur_node))

        sensor_entity = sensor_subdev = bridge_entity = csi2rx_entity = video_dev = None
        for name, node in entities:
            if (
                name.startswith("imx219 ")
                or name.startswith("imx477 ")
                or name.startswith("vd56g3 ")
                or name.startswith("vd66gy ")
            ):
                sensor_entity = name
                sensor_subdev = node
            elif name.startswith("cdns_csi2rx"):
                bridge_entity = name
            elif name.endswith(".ticsi2rx") and node and node.startswith("/dev/v4l-subdev"):
                csi2rx_entity = name
            elif (name == "j721e-csi2rx" or name.endswith(".ticsi2rx context 0")) and node and node.startswith("/dev/video"):
                video_dev = node

        if not (sensor_entity and sensor_subdev and bridge_entity and video_dev):
            continue

        port_id: Optional[str] = None
        if "4500000.ticsi2rx" in out:
            port_id = "csi0"
        elif "4510000.ticsi2rx" in out:
            port_id = "csi1"

        if sensor_entity.startswith("imx219"):
            cam_id = port_id or "csi0"
            found[cam_id] = MediaCameraInfo(
                cam_id=cam_id,
                driver="imx219",
                display_name="Sony IMX219 (RPi Cam v2)",
                media_dev=mdev,
                video_dev=video_dev,
                sensor_entity=sensor_entity,
                sensor_subdev=sensor_subdev,
                bridge_entity=bridge_entity,
                csi2rx_entity=csi2rx_entity,
            )
        elif sensor_entity.startswith("imx477"):
            cam_id = port_id or "csi1"
            found[cam_id] = MediaCameraInfo(
                cam_id=cam_id,
                driver="imx477",
                display_name="Sony IMX477 (4-Lane HQ)",
                media_dev=mdev,
                video_dev=video_dev,
                sensor_entity=sensor_entity,
                sensor_subdev=sensor_subdev,
                bridge_entity=bridge_entity,
                csi2rx_entity=csi2rx_entity,
            )
        elif sensor_entity.startswith("vd56g3") or sensor_entity.startswith("vd66gy"):
            cam_id = port_id or "csi1"
            found[cam_id] = MediaCameraInfo(
                cam_id=cam_id,
                driver="vd56g3",
                display_name="ST VD66GY (Global Shutter)",
                media_dev=mdev,
                video_dev=video_dev,
                sensor_entity=sensor_entity,
                sensor_subdev=sensor_subdev,
                bridge_entity=bridge_entity,
                csi2rx_entity=csi2rx_entity,
            )
    return found


def configure_media_pipeline(info: MediaCameraInfo, mbus_fmt: str, width: int, height: int) -> None:
    """Program sensor source pad, Cadence CSI2RX bridge, and TI CSI2RX subdev (if multistream)."""
    targets = [(info.sensor_entity, 0), (info.bridge_entity, 0)]
    if info.csi2rx_entity:
        targets.append((info.csi2rx_entity, 0))
    for ent, pad in targets:
        cmd = [
            "media-ctl",
            "-d",
            info.media_dev,
            "--set-v4l2",
            f'"{ent}":{pad}[fmt:{mbus_fmt}/{width}x{height} field:none]',
        ]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)


class SubdevControls:
    """Direct ioctl wrapper for reading/writing V4L2 subdev controls."""

    def __init__(self, subdev_path: str):
        self.path = subdev_path
        self.fd = os.open(subdev_path, os.O_RDWR)

    def close(self) -> None:
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def get_ctrl(self, cid: int) -> Optional[int]:
        ctrl = v4l2_control(id=cid)
        try:
            fcntl.ioctl(self.fd, VIDIOC_G_CTRL, ctrl)
            return int(ctrl.value)
        except OSError:
            pass
        ec = v4l2_ext_control(id=cid)
        ecs = v4l2_ext_controls(which=0, count=1, controls=ctypes.pointer(ec))
        try:
            fcntl.ioctl(self.fd, VIDIOC_G_EXT_CTRLS, ecs)
            return int(ec.v.value)
        except OSError:
            return None

    def set_ctrl(self, cid: int, value: int) -> bool:
        ctrl = v4l2_control(id=cid, value=int(value))
        try:
            fcntl.ioctl(self.fd, VIDIOC_S_CTRL, ctrl)
            return True
        except OSError:
            pass
        ec = v4l2_ext_control(id=cid)
        ec.v.value = int(value)
        ecs = v4l2_ext_controls(which=0, count=1, controls=ctypes.pointer(ec))
        try:
            fcntl.ioctl(self.fd, VIDIOC_S_EXT_CTRLS, ecs)
            return True
        except OSError:
            return False


class V4L2MmapCapture:
    """Zero-copy V4L2 MMAP capture stream for raw Bayer frames."""

    def __init__(
        self,
        video_dev: str,
        width: int,
        height: int,
        fourcc_str: str,
        num_buffers: int = 4,
        export_dmabuf: bool = False,
    ):
        self.video_dev = video_dev
        self.width = width
        self.height = height
        self.fourcc_str = fourcc_str
        self.num_buffers = num_buffers
        self.export_dmabuf = export_dmabuf
        self.fd: int = -1
        self.buffers: list[mmap.mmap] = []
        self.dmabuf_fds: list[int] = []
        self.bytesperline: int = 0
        self.sizeimage: int = 0
        self._streaming = False
        self.bad_frames = 0

    def open_and_start(self) -> None:
        self.fd = os.open(self.video_dev, os.O_RDWR | os.O_NONBLOCK)
        fmt = v4l2_format()
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        fmt.fmt.pix.width = self.width
        fmt.fmt.pix.height = self.height
        fmt.fmt.pix.pixelformat = v4l2_fourcc(*self.fourcc_str)
        fmt.fmt.pix.field = V4L2_FIELD_NONE
        fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt)

        self.width = int(fmt.fmt.pix.width)
        self.height = int(fmt.fmt.pix.height)
        self.bytesperline = int(fmt.fmt.pix.bytesperline)
        self.sizeimage = int(fmt.fmt.pix.sizeimage)

        req = v4l2_requestbuffers()
        req.count = self.num_buffers
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        req.memory = V4L2_MEMORY_MMAP
        fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
        if req.count < 2:
            raise RuntimeError(f"{self.video_dev}: insufficient V4L2 buffers ({req.count})")

        self.buffers = []
        self.dmabuf_fds = []
        for idx in range(req.count):
            buf = v4l2_buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            buf.memory = V4L2_MEMORY_MMAP
            buf.index = idx
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)
            mm = mmap.mmap(
                self.fd,
                buf.length,
                mmap.MAP_SHARED,
                mmap.PROT_READ | mmap.PROT_WRITE,
                offset=buf.m.offset,
            )
            self.buffers.append(mm)
            if self.export_dmabuf:
                exp = v4l2_exportbuffer()
                exp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
                exp.index = idx
                exp.plane = 0
                exp.flags = os.O_CLOEXEC | os.O_RDWR
                try:
                    fcntl.ioctl(self.fd, VIDIOC_EXPBUF, exp)
                    self.dmabuf_fds.append(int(exp.fd))
                except OSError:
                    self.dmabuf_fds.append(-1)
            else:
                self.dmabuf_fds.append(-1)
            fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)

        buf_type = ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE)
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, buf_type)
        self._streaming = True

    def grab_frame(self, timeout_s: float = 2.0) -> Optional[tuple[int, mmap.mmap, int, int]]:
        """Dequeue a buffer without copying; caller MUST call release_frame(idx)."""
        if not self._streaming:
            return None
        deadline = time.monotonic() + timeout_s
        while True:
            r, _, _ = select.select([self.fd], [], [], max(0.0, deadline - time.monotonic()))
            if not r:
                return None

            buf = v4l2_buffer()
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
            buf.memory = V4L2_MEMORY_MMAP
            try:
                fcntl.ioctl(self.fd, VIDIOC_DQBUF, buf)
            except BlockingIOError:
                return None
            if not buf.flags & V4L2_BUF_FLAG_ERROR:
                break
            # CSI2RX flags the first frame after it ran out of buffers: it may be partial
            self.bad_frames += 1
            self.release_frame(int(buf.index))

        idx = int(buf.index)
        nbytes = int(buf.bytesused) or self.sizeimage
        dfd = self.dmabuf_fds[idx] if idx < len(self.dmabuf_fds) else -1
        return idx, self.buffers[idx], nbytes, dfd

    def release_frame(self, idx: int) -> None:
        if not self._streaming:
            return
        buf = v4l2_buffer()
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        buf.memory = V4L2_MEMORY_MMAP
        buf.index = idx
        fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)

    def read_frame(self, timeout_s: float = 2.0) -> Optional[bytes]:
        grabbed = self.grab_frame(timeout_s=timeout_s)
        if grabbed is None:
            return None
        idx, mm, nbytes, _ = grabbed
        try:
            return bytes(memoryview(mm)[:nbytes])
        finally:
            self.release_frame(idx)

    def close(self) -> None:
        if self._streaming and self.fd >= 0:
            try:
                buf_type = ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE)
                fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, buf_type)
            except OSError:
                pass
            self._streaming = False
        for dfd in self.dmabuf_fds:
            if dfd >= 0:
                try:
                    os.close(dfd)
                except OSError:
                    pass
        self.dmabuf_fds = []
        for mm in self.buffers:
            try:
                mm.close()
            except OSError:
                pass
        self.buffers = []
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1
