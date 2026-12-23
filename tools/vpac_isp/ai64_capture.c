// SPDX-License-Identifier: MIT
/*
 * ai64_capture.c — Zero-copy V4L2 DMABUF hardware ISP + H.264 recorder/benchmark
 * for BeagleBone AI-64 (TI J721E / TDA4VM).
 *
 * Pipelines supported (zero CPU pixel copies):
 *   1) h264: CSI2RX (RG10/RG12) --DMABUF--> VPAC0 VISS0 (NV12)
 *            [--DMABUF--> VPAC0 MSC0 (NV12)] --DMABUF--> VXE384 H.264 (/dev/videoN)
 *            Writes Annex-B .h264 bitstream to disk/tmpfs at full hardware speed.
 *   2) nv12: CSI2RX --DMABUF--> VPAC0 VISS0 (NV12) [--DMABUF--> MSC0 (NV12)]
 *            Full-rate 4K60 / 1080p240 / 720p351 hardware ISP benchmark & NV12 recorder.
 *   3) raw:  CSI2RX direct MMAP zero-copy capture benchmark & raw recorder.
 *
 * Build (native or cross):
 *   aarch64-poky-linux-gcc -O2 -Wall -Wextra -o ai64-capture ai64_capture.c
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <glob.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define MAX_BUFS 6
#define MAX_BAD_RUN 120

static volatile sig_atomic_t g_stop = 0;

static void on_sig(int s)
{
	(void)s;
	g_stop = 1;
}

static double now_s(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static int xioctl(int fd, unsigned long req, void *arg)
{
	int r;
	do {
		r = ioctl(fd, req, arg);
	} while (r == -1 && errno == EINTR);
	return r;
}

static uint32_t parse_fourcc(const char *s)
{
	if (!s || strlen(s) < 4)
		return V4L2_PIX_FMT_SRGGB10;
	return v4l2_fourcc(s[0], s[1], s[2], s[3]);
}

static int find_v4l2_dev(const char *driver_prefix, uint32_t req_cap, char *out, size_t out_sz)
{
	glob_t g;
	size_t i;

	if (glob("/dev/video*", 0, NULL, &g) != 0)
		return -1;
	for (i = 0; i < g.gl_pathc; i++) {
		int fd = open(g.gl_pathv[i], O_RDWR | O_NONBLOCK);
		struct v4l2_capability cap;
		uint32_t caps;

		if (fd < 0)
			continue;
		memset(&cap, 0, sizeof(cap));
		if (xioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
			caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ?
			       cap.device_caps : cap.capabilities;
			if ((caps & req_cap) == req_cap &&
			    strncmp((const char *)cap.driver, driver_prefix, strlen(driver_prefix)) == 0) {
				snprintf(out, out_sz, "%s", g.gl_pathv[i]);
				close(fd);
				globfree(&g);
				return 0;
			}
		}
		close(fd);
	}
	globfree(&g);
	return -1;
}

static int find_csi_cap_dev(char *out, size_t out_sz)
{
	glob_t g;
	size_t i;
	char fallback[64] = "";

	if (glob("/dev/video*", 0, NULL, &g) != 0)
		return -1;
	for (i = 0; i < g.gl_pathc; i++) {
		int fd = open(g.gl_pathv[i], O_RDWR | O_NONBLOCK);
		struct v4l2_capability cap;
		uint32_t caps;

		if (fd < 0)
			continue;
		memset(&cap, 0, sizeof(cap));
		if (xioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
			caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ?
			       cap.device_caps : cap.capabilities;
			if ((caps & V4L2_CAP_VIDEO_CAPTURE) &&
			    strcmp((const char *)cap.driver, "j721e-csi2rx") == 0) {
				/* Prefer CSI1 (4510000.ticsi2rx, 4-lane IMX477) */
				if (strstr((const char *)cap.bus_info, "4510000")) {
					snprintf(out, out_sz, "%s", g.gl_pathv[i]);
					close(fd);
					globfree(&g);
					return 0;
				}
				snprintf(fallback, sizeof(fallback), "%s", g.gl_pathv[i]);
			}
		}
		close(fd);
	}
	globfree(&g);
	if (fallback[0]) {
		snprintf(out, out_sz, "%s", fallback);
		return 0;
	}
	return -1;
}

struct cap_dev {
	int fd;
	uint32_t width, height, fourcc, sizeimage;
	int nbufs;
	void *mm[MAX_BUFS];
	size_t len[MAX_BUFS];
	int dmabuf_fd[MAX_BUFS];
};

static int cap_open(struct cap_dev *c, const char *dev, uint32_t w, uint32_t h,
		    uint32_t fourcc, int nbufs, bool export_dmabuf)
{
	struct v4l2_format fmt;
	struct v4l2_requestbuffers req;
	int i;

	memset(c, 0, sizeof(*c));
	for (i = 0; i < MAX_BUFS; i++)
		c->dmabuf_fd[i] = -1;

	c->fd = open(dev, O_RDWR);
	if (c->fd < 0) {
		perror(dev);
		return -1;
	}

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	fmt.fmt.pix.width = w;
	fmt.fmt.pix.height = h;
	fmt.fmt.pix.pixelformat = fourcc;
	fmt.fmt.pix.field = V4L2_FIELD_NONE;
	if (xioctl(c->fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("cap VIDIOC_S_FMT");
		return -1;
	}
	c->width = fmt.fmt.pix.width;
	c->height = fmt.fmt.pix.height;
	c->fourcc = fmt.fmt.pix.pixelformat;
	c->sizeimage = fmt.fmt.pix.sizeimage;

	memset(&req, 0, sizeof(req));
	req.count = (uint32_t)nbufs;
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	req.memory = V4L2_MEMORY_MMAP;
	if (xioctl(c->fd, VIDIOC_REQBUFS, &req) < 0 || req.count < 2 || req.count > MAX_BUFS) {
		fprintf(stderr, "cap VIDIOC_REQBUFS failed (count=%u, errno=%d)\n", req.count, errno);
		return -1;
	}
	c->nbufs = (int)req.count;

	for (i = 0; i < c->nbufs; i++) {
		struct v4l2_buffer b;
		memset(&b, 0, sizeof(b));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b.memory = V4L2_MEMORY_MMAP;
		b.index = (uint32_t)i;
		if (xioctl(c->fd, VIDIOC_QUERYBUF, &b) < 0) {
			perror("cap VIDIOC_QUERYBUF");
			return -1;
		}
		c->len[i] = b.length;
		c->mm[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED,
				c->fd, b.m.offset);
		if (c->mm[i] == MAP_FAILED) {
			perror("cap mmap");
			return -1;
		}
		if (export_dmabuf) {
			struct v4l2_exportbuffer eb;
			memset(&eb, 0, sizeof(eb));
			eb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
			eb.index = (uint32_t)i;
			eb.flags = O_RDWR | O_CLOEXEC;
			if (xioctl(c->fd, VIDIOC_EXPBUF, &eb) < 0) {
				perror("cap VIDIOC_EXPBUF");
				return -1;
			}
			c->dmabuf_fd[i] = eb.fd;
		}
		if (xioctl(c->fd, VIDIOC_QBUF, &b) < 0) {
			perror("cap VIDIOC_QBUF");
			return -1;
		}
	}

	{
		int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		if (xioctl(c->fd, VIDIOC_STREAMON, &type) < 0) {
			perror("cap VIDIOC_STREAMON");
			return -1;
		}
	}
	return 0;
}

static void cap_close(struct cap_dev *c)
{
	int i, type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	if (c->fd >= 0) {
		xioctl(c->fd, VIDIOC_STREAMOFF, &type);
		for (i = 0; i < c->nbufs; i++) {
			if (c->mm[i] && c->mm[i] != MAP_FAILED)
				munmap(c->mm[i], c->len[i]);
			if (c->dmabuf_fd[i] >= 0)
				close(c->dmabuf_fd[i]);
		}
		close(c->fd);
		c->fd = -1;
	}
}

struct m2m_sp {
	int fd;
	uint32_t cap_w, cap_h;
	uint32_t in_size, out_size, last_bytesused;
	int out_nbufs, cap_nbufs;
	void *cap_mm[MAX_BUFS];
	size_t cap_len[MAX_BUFS];
	int cap_dmabuf[MAX_BUFS];
};

static int m2m_sp_open(struct m2m_sp *m, const char *dev,
		       uint32_t in_w, uint32_t in_h, uint32_t in_fcc,
		       uint32_t out_w, uint32_t out_h, uint32_t out_fcc,
		       int out_nbufs, int cap_nbufs, bool export_cap, bool non_coherent)
{
	struct v4l2_format fmt;
	struct v4l2_requestbuffers req;
	int i, type;

	memset(m, 0, sizeof(*m));
	for (i = 0; i < MAX_BUFS; i++)
		m->cap_dmabuf[i] = -1;

	m->fd = open(dev, O_RDWR);
	if (m->fd < 0) {
		perror(dev);
		return -1;
	}

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	fmt.fmt.pix.width = in_w;
	fmt.fmt.pix.height = in_h;
	fmt.fmt.pix.pixelformat = in_fcc;
	fmt.fmt.pix.field = V4L2_FIELD_NONE;
	if (xioctl(m->fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("m2m S_FMT OUT");
		return -1;
	}
	m->in_size = fmt.fmt.pix.sizeimage;

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	fmt.fmt.pix.width = out_w;
	fmt.fmt.pix.height = out_h;
	fmt.fmt.pix.pixelformat = out_fcc;
	fmt.fmt.pix.field = V4L2_FIELD_NONE;
	if (xioctl(m->fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("m2m S_FMT CAP");
		return -1;
	}
	m->cap_w = fmt.fmt.pix.width;
	m->cap_h = fmt.fmt.pix.height;
	m->out_size = fmt.fmt.pix.sizeimage;

	memset(&req, 0, sizeof(req));
	req.count = (uint32_t)out_nbufs;
	req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	req.memory = V4L2_MEMORY_DMABUF;
	if (xioctl(m->fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0 || req.count > MAX_BUFS) {
		fprintf(stderr, "m2m REQBUFS OUT DMABUF failed (count=%u, errno=%d)\n", req.count, errno);
		return -1;
	}
	m->out_nbufs = (int)req.count;

	memset(&req, 0, sizeof(req));
	req.count = (uint32_t)cap_nbufs;
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	req.memory = V4L2_MEMORY_MMAP;
	if (non_coherent)
		req.flags = V4L2_MEMORY_FLAG_NON_COHERENT;
	if (xioctl(m->fd, VIDIOC_REQBUFS, &req) < 0) {
		req.flags = 0;
		if (xioctl(m->fd, VIDIOC_REQBUFS, &req) < 0) {
			perror("m2m REQBUFS CAP");
			return -1;
		}
	}
	if (req.count == 0 || req.count > MAX_BUFS) {
		fprintf(stderr, "m2m REQBUFS CAP invalid count=%u\n", req.count);
		return -1;
	}
	m->cap_nbufs = (int)req.count;

	for (i = 0; i < m->cap_nbufs; i++) {
		struct v4l2_buffer b;
		memset(&b, 0, sizeof(b));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		b.memory = V4L2_MEMORY_MMAP;
		b.index = (uint32_t)i;
		if (xioctl(m->fd, VIDIOC_QUERYBUF, &b) < 0) {
			perror("m2m QUERYBUF CAP");
			return -1;
		}
		m->cap_len[i] = b.length;
		m->cap_mm[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED,
				    m->fd, b.m.offset);
		if (m->cap_mm[i] == MAP_FAILED) {
			perror("m2m mmap CAP");
			return -1;
		}
		if (export_cap) {
			struct v4l2_exportbuffer eb;
			memset(&eb, 0, sizeof(eb));
			eb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
			eb.index = (uint32_t)i;
			eb.flags = O_RDWR | O_CLOEXEC;
			if (xioctl(m->fd, VIDIOC_EXPBUF, &eb) < 0) {
				perror("m2m EXPBUF CAP");
				return -1;
			}
			m->cap_dmabuf[i] = eb.fd;
		}
	}

	type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	if (xioctl(m->fd, VIDIOC_STREAMON, &type) < 0) {
		perror("m2m STREAMON OUT");
		return -1;
	}
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	if (xioctl(m->fd, VIDIOC_STREAMON, &type) < 0) {
		perror("m2m STREAMON CAP");
		return -1;
	}
	return 0;
}

static int m2m_sp_run(struct m2m_sp *m, int in_idx, int in_dmabuf_fd, int cap_idx)
{
	struct v4l2_buffer ob, cb;
	struct pollfd pfd;
	int pr;

	memset(&cb, 0, sizeof(cb));
	cb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	cb.memory = V4L2_MEMORY_MMAP;
	cb.index = (uint32_t)cap_idx;
	if (xioctl(m->fd, VIDIOC_QBUF, &cb) < 0) {
		perror("m2m QBUF CAP");
		return -1;
	}

	memset(&ob, 0, sizeof(ob));
	ob.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	ob.memory = V4L2_MEMORY_DMABUF;
	ob.index = (uint32_t)in_idx;
	ob.m.fd = in_dmabuf_fd;
	ob.bytesused = m->in_size;
	ob.length = m->in_size;
	if (xioctl(m->fd, VIDIOC_QBUF, &ob) < 0) {
		perror("m2m QBUF OUT");
		return -1;
	}

	pfd.fd = m->fd;
	pfd.events = POLLIN | POLLOUT;
	/* Ctrl-C can interrupt this. The frame is already queued, so finish it. */
	do {
		pr = poll(&pfd, 1, 1000);
	} while (pr < 0 && errno == EINTR);
	if (pr <= 0) {
		fprintf(stderr, "m2m poll timeout\n");
		return -1;
	}

	if (xioctl(m->fd, VIDIOC_DQBUF, &cb) < 0 || xioctl(m->fd, VIDIOC_DQBUF, &ob) < 0) {
		perror("m2m DQBUF");
		return -1;
	}
	if ((cb.flags & V4L2_BUF_FLAG_ERROR) || (ob.flags & V4L2_BUF_FLAG_ERROR)) {
		fprintf(stderr, "m2m buffer error flag set (cb=0x%x ob=0x%x)\n",
			cb.flags, ob.flags);
		return -1;
	}
	m->last_bytesused = cb.bytesused ? cb.bytesused : m->out_size;
	return 0;
}

static void m2m_sp_close(struct m2m_sp *m)
{
	int i, t1 = V4L2_BUF_TYPE_VIDEO_OUTPUT, t2 = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	if (m->fd >= 0) {
		xioctl(m->fd, VIDIOC_STREAMOFF, &t1);
		xioctl(m->fd, VIDIOC_STREAMOFF, &t2);
		for (i = 0; i < m->cap_nbufs; i++) {
			if (m->cap_mm[i] && m->cap_mm[i] != MAP_FAILED)
				munmap(m->cap_mm[i], m->cap_len[i]);
			if (m->cap_dmabuf[i] >= 0)
				close(m->cap_dmabuf[i]);
		}
		close(m->fd);
		m->fd = -1;
	}
}

struct vxe_enc {
	int fd;
	uint32_t width, height, in_size, out_size;
	int in_nbufs, cap_nbufs;
	void *cap_mm[MAX_BUFS];
	size_t cap_len[MAX_BUFS];
};

static int set_ctrl(int fd, uint32_t id, int32_t val)
{
	struct v4l2_control c;
	memset(&c, 0, sizeof(c));
	c.id = id;
	c.value = val;
	return xioctl(fd, VIDIOC_S_CTRL, &c);
}

static int vxe_open(struct vxe_enc *v, const char *dev,
		    uint32_t w, uint32_t h, uint32_t fps, uint32_t bitrate,
		    int in_nbufs, int cap_nbufs)
{
	struct v4l2_format fmt;
	struct v4l2_streamparm sp;
	struct v4l2_requestbuffers req;
	int i, type;

	memset(v, 0, sizeof(*v));
	v->fd = open(dev, O_RDWR | O_NONBLOCK);
	if (v->fd < 0) {
		perror(dev);
		return -1;
	}

	/* Set controls before S_FMT so SPS/VUI rate control uses them */
	set_ctrl(v->fd, V4L2_CID_MPEG_VIDEO_BITRATE, (int32_t)bitrate);
	set_ctrl(v->fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE, (int32_t)fps);
	set_ctrl(v->fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, (int32_t)fps);

	memset(&sp, 0, sizeof(sp));
	sp.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	sp.parm.output.timeperframe.numerator = 1;
	sp.parm.output.timeperframe.denominator = fps;
	xioctl(v->fd, VIDIOC_S_PARM, &sp);

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	fmt.fmt.pix_mp.width = w;
	fmt.fmt.pix_mp.height = h;
	fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
	fmt.fmt.pix_mp.num_planes = 1;
	fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
	if (xioctl(v->fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("vxe S_FMT CAP H264");
		return -1;
	}
	v->out_size = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	fmt.fmt.pix_mp.width = w;
	fmt.fmt.pix_mp.height = h;
	fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
	fmt.fmt.pix_mp.num_planes = 1;
	fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
	if (xioctl(v->fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("vxe S_FMT OUT NV12");
		return -1;
	}
	v->width = fmt.fmt.pix_mp.width;
	v->height = fmt.fmt.pix_mp.height;
	v->in_size = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;

	memset(&req, 0, sizeof(req));
	req.count = (uint32_t)in_nbufs;
	req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	req.memory = V4L2_MEMORY_DMABUF;
	if (xioctl(v->fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0 || req.count > MAX_BUFS) {
		fprintf(stderr, "vxe REQBUFS OUT DMABUF failed (count=%u, errno=%d)\n", req.count, errno);
		return -1;
	}
	v->in_nbufs = (int)req.count;

	memset(&req, 0, sizeof(req));
	req.count = (uint32_t)cap_nbufs;
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	req.memory = V4L2_MEMORY_MMAP;
	if (xioctl(v->fd, VIDIOC_REQBUFS, &req) < 0 || req.count == 0 || req.count > MAX_BUFS) {
		fprintf(stderr, "vxe REQBUFS CAP failed (count=%u, errno=%d)\n", req.count, errno);
		return -1;
	}
	v->cap_nbufs = (int)req.count;

	for (i = 0; i < v->cap_nbufs; i++) {
		struct v4l2_buffer b;
		struct v4l2_plane pl;
		memset(&b, 0, sizeof(b));
		memset(&pl, 0, sizeof(pl));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		b.memory = V4L2_MEMORY_MMAP;
		b.index = (uint32_t)i;
		b.length = 1;
		b.m.planes = &pl;
		if (xioctl(v->fd, VIDIOC_QUERYBUF, &b) < 0) {
			perror("vxe QUERYBUF CAP");
			return -1;
		}
		v->cap_len[i] = pl.length;
		v->cap_mm[i] = mmap(NULL, pl.length, PROT_READ | PROT_WRITE, MAP_SHARED,
				    v->fd, pl.m.mem_offset);
		if (v->cap_mm[i] == MAP_FAILED) {
			perror("vxe mmap CAP");
			return -1;
		}
		if (xioctl(v->fd, VIDIOC_QBUF, &b) < 0) {
			perror("vxe QBUF CAP");
			return -1;
		}
	}

	type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	if (xioctl(v->fd, VIDIOC_STREAMON, &type) < 0) {
		perror("vxe STREAMON OUT");
		return -1;
	}
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	if (xioctl(v->fd, VIDIOC_STREAMON, &type) < 0) {
		perror("vxe STREAMON CAP");
		return -1;
	}
	return 0;
}

static void vxe_close(struct vxe_enc *v)
{
	int i, t1 = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, t2 = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	if (v->fd >= 0) {
		xioctl(v->fd, VIDIOC_STREAMOFF, &t1);
		xioctl(v->fd, VIDIOC_STREAMOFF, &t2);
		for (i = 0; i < v->cap_nbufs; i++) {
			if (v->cap_mm[i] && v->cap_mm[i] != MAP_FAILED)
				munmap(v->cap_mm[i], v->cap_len[i]);
		}
		close(v->fd);
		v->fd = -1;
	}
}

static void usage(const char *prog)
{
	fprintf(stderr,
		"Usage: %s [options]\n"
		"  -m, --mode <raw|nv16|nv12|h264> Pipeline mode (default: h264)\n"
		"  -d, --dev </dev/videoN>         CSI capture device (default: /dev/video1)\n"
		"  -W, --width <px>                Sensor width (default: 4056)\n"
		"  -H, --height <px>               Sensor height (default: 2288)\n"
		"  -f, --fourcc <RG10|RG12>        Sensor raw fourcc (default: RG10)\n"
		"  -s, --scale <WxH>               Optional MSC0 output size (e.g. 3840x2160, 1920x1080)\n"
		"  -n, --frames <count>            Number of frames (default: 120)\n"
		"  -r, --fps <fps>                 Target H.264 stream fps (default: 60)\n"
		"  -b, --bitrate <bps>             H.264 bitrate in bps (default: 20000000)\n"
		"  -o, --output <path>             Output file (omit for zero-I/O benchmark)\n",
		prog);
}

/* Simple bounded ring queue for zero-copy DMABUF slot handoff between pipeline stages */
struct slot_q {
	pthread_mutex_t mu;
	pthread_cond_t  cv_not_empty;
	pthread_cond_t  cv_not_full;
	int buf[MAX_BUFS];
	int head, tail, count, cap;
	bool eof;
};

static void sq_init(struct slot_q *q, int cap)
{
	pthread_mutex_init(&q->mu, NULL);
	pthread_cond_init(&q->cv_not_empty, NULL);
	pthread_cond_init(&q->cv_not_full, NULL);
	q->head = q->tail = q->count = 0;
	q->cap = cap;
	q->eof = false;
}

static void sq_push(struct slot_q *q, int val)
{
	pthread_mutex_lock(&q->mu);
	while (q->count == q->cap && !q->eof)
		pthread_cond_wait(&q->cv_not_full, &q->mu);
	if (!q->eof) {
		q->buf[q->tail] = val;
		q->tail = (q->tail + 1) % q->cap;
		q->count++;
		pthread_cond_signal(&q->cv_not_empty);
	}
	pthread_mutex_unlock(&q->mu);
}

static int sq_pop(struct slot_q *q)
{
	int val = -1;
	pthread_mutex_lock(&q->mu);
	while (q->count == 0 && !q->eof)
		pthread_cond_wait(&q->cv_not_empty, &q->mu);
	if (q->count > 0) {
		val = q->buf[q->head];
		q->head = (q->head + 1) % q->cap;
		q->count--;
		pthread_cond_signal(&q->cv_not_full);
	}
	pthread_mutex_unlock(&q->mu);
	return val;
}

static void sq_close(struct slot_q *q)
{
	pthread_mutex_lock(&q->mu);
	q->eof = true;
	pthread_cond_broadcast(&q->cv_not_empty);
	pthread_cond_broadcast(&q->cv_not_full);
	pthread_mutex_unlock(&q->mu);
}

struct pipe_ctx {
	struct m2m_sp *viss;
	struct m2m_sp *msc;
	struct vxe_enc *vxe;
	bool use_vxe;
	FILE *fout;
	struct slot_q viss_free;
	struct slot_q viss_ready;
	struct slot_q msc_free;
	struct slot_q msc_ready;
	int msc_frames;
	int enc_frames;
	uint64_t total_bytes;
	int err;
};

static void abort_pipeline(struct pipe_ctx *c)
{
	c->err = 1;
	sq_close(&c->viss_free);
	sq_close(&c->viss_ready);
	sq_close(&c->msc_free);
	sq_close(&c->msc_ready);
}

static void *msc_worker(void *arg)
{
	struct pipe_ctx *c = (struct pipe_ctx *)arg;
	for (;;) {
		int vslot = sq_pop(&c->viss_ready);
		if (vslot < 0)
			break;
		int mslot = sq_pop(&c->msc_free);
		if (mslot < 0) {
			sq_push(&c->viss_free, vslot);
			break;
		}
		if (m2m_sp_run(c->msc, vslot, c->viss->cap_dmabuf[vslot], mslot) < 0) {
			sq_push(&c->viss_free, vslot);
			sq_push(&c->msc_free, mslot);
			abort_pipeline(c);
			break;
		}
		sq_push(&c->viss_free, vslot);
		c->msc_frames++;
		if (c->use_vxe) {
			sq_push(&c->msc_ready, mslot);
		} else {
			if (c->fout) {
				size_t want = c->msc->last_bytesused;
				size_t got = fwrite(c->msc->cap_mm[mslot], 1, want, c->fout);
				c->total_bytes += got;
				if (got != want) {
					perror("fwrite nv12");
					sq_push(&c->msc_free, mslot);
					abort_pipeline(c);
					break;
				}
			}
			sq_push(&c->msc_free, mslot);
		}
	}
	if (c->use_vxe)
		sq_close(&c->msc_ready);
	return NULL;
}

static void *vxe_worker(void *arg)
{
	struct pipe_ctx *c = (struct pipe_ctx *)arg;
	int in_flight = 0;
	const int max_in_flight = (c->msc->cap_nbufs > 1) ? (c->msc->cap_nbufs - 1) : 1;

	for (;;) {
		int mslot = sq_pop(&c->msc_ready);
		if (mslot < 0)
			break;

		/* Keep up to max_in_flight frames in flight inside VXE384MP2 */
		while (in_flight >= max_in_flight) {
			struct v4l2_buffer vob, vcb;
			struct v4l2_plane opl, cpl;
			struct pollfd pfd = { .fd = c->vxe->fd, .events = POLLIN | POLLOUT };
			if (poll(&pfd, 1, 2000) <= 0) {
				fprintf(stderr, "vxe poll timeout\n");
				sq_push(&c->msc_free, mslot);
				abort_pipeline(c);
				goto out;
			}
			for (;;) {
				memset(&vcb, 0, sizeof(vcb)); memset(&cpl, 0, sizeof(cpl));
				vcb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
				vcb.memory = V4L2_MEMORY_MMAP;
				vcb.length = 1; vcb.m.planes = &cpl;
				if (xioctl(c->vxe->fd, VIDIOC_DQBUF, &vcb) < 0)
					break;
				if (vcb.flags & V4L2_BUF_FLAG_ERROR) {
					fprintf(stderr, "vxe CAP buffer error\n");
					abort_pipeline(c);
				} else if (cpl.bytesused > 0) {
					c->total_bytes += cpl.bytesused;
					if (c->fout &&
					    fwrite(c->vxe->cap_mm[vcb.index], 1,
						   cpl.bytesused, c->fout) != cpl.bytesused) {
						perror("fwrite h264");
						abort_pipeline(c);
					}
					c->enc_frames++;
				}
				xioctl(c->vxe->fd, VIDIOC_QBUF, &vcb);
			}
			for (;;) {
				memset(&vob, 0, sizeof(vob)); memset(&opl, 0, sizeof(opl));
				vob.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
				vob.memory = V4L2_MEMORY_DMABUF;
				vob.length = 1; vob.m.planes = &opl;
				if (xioctl(c->vxe->fd, VIDIOC_DQBUF, &vob) < 0)
					break;
				if (vob.flags & V4L2_BUF_FLAG_ERROR) {
					fprintf(stderr, "vxe OUT buffer error\n");
					abort_pipeline(c);
				}
				in_flight--;
				sq_push(&c->msc_free, (int)vob.index);
			}
			if (c->err) {
				sq_push(&c->msc_free, mslot);
				goto out;
			}
		}

		struct v4l2_buffer vob;
		struct v4l2_plane opl;
		memset(&vob, 0, sizeof(vob));
		memset(&opl, 0, sizeof(opl));
		vob.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		vob.memory = V4L2_MEMORY_DMABUF;
		vob.index = (uint32_t)mslot;
		vob.length = 1;
		vob.m.planes = &opl;
		opl.m.fd = c->msc->cap_dmabuf[mslot];
		opl.bytesused = c->vxe->in_size;
		opl.length = c->vxe->in_size;
		if (xioctl(c->vxe->fd, VIDIOC_QBUF, &vob) < 0) {
			perror("vxe QBUF OUT");
			sq_push(&c->msc_free, mslot);
			abort_pipeline(c);
			break;
		}
		in_flight++;
	}

out:
	/* Drain remaining in-flight VXE frames */
	while (in_flight > 0 || (!c->err && c->enc_frames < c->msc_frames)) {
		struct v4l2_buffer vob, vcb;
		struct v4l2_plane opl, cpl;
		struct pollfd pfd = { .fd = c->vxe->fd, .events = POLLIN | POLLOUT };
		if (poll(&pfd, 1, 1000) <= 0) {
			if (in_flight > 0)
				c->err = 1;
			break;
		}
		for (;;) {
			memset(&vcb, 0, sizeof(vcb)); memset(&cpl, 0, sizeof(cpl));
			vcb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
			vcb.memory = V4L2_MEMORY_MMAP;
			vcb.length = 1; vcb.m.planes = &cpl;
			if (xioctl(c->vxe->fd, VIDIOC_DQBUF, &vcb) < 0)
				break;
			if (vcb.flags & V4L2_BUF_FLAG_ERROR) {
				c->err = 1;
			} else if (cpl.bytesused > 0) {
				c->total_bytes += cpl.bytesused;
				if (c->fout &&
				    fwrite(c->vxe->cap_mm[vcb.index], 1,
					   cpl.bytesused, c->fout) != cpl.bytesused) {
					perror("fwrite h264");
					c->err = 1;
				}
				c->enc_frames++;
			}
			xioctl(c->vxe->fd, VIDIOC_QBUF, &vcb);
		}
		for (;;) {
			memset(&vob, 0, sizeof(vob)); memset(&opl, 0, sizeof(opl));
			vob.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
			vob.memory = V4L2_MEMORY_DMABUF;
			vob.length = 1; vob.m.planes = &opl;
			if (xioctl(c->vxe->fd, VIDIOC_DQBUF, &vob) < 0)
				break;
			in_flight--;
			sq_push(&c->msc_free, (int)vob.index);
		}
		if (in_flight <= 0 && (c->err || c->enc_frames >= c->msc_frames))
			break;
	}
	return NULL;
}

int main(int argc, char **argv)
{
	const char *mode = "h264";
	const char *cap_path = NULL;
	char auto_cap_path[64] = "";
	const char *out_path = NULL;
	const char *fourcc_s = "RG10";
	uint32_t width = 4056, height = 2288;
	uint32_t scale_w = 0, scale_h = 0;
	int target_frames = 120;
	uint32_t fps = 60, bitrate = 20000000;
	int opt;

	static const struct option long_opts[] = {
		{"mode",    required_argument, 0, 'm'},
		{"dev",     required_argument, 0, 'd'},
		{"width",   required_argument, 0, 'W'},
		{"height",  required_argument, 0, 'H'},
		{"fourcc",  required_argument, 0, 'f'},
		{"scale",   required_argument, 0, 's'},
		{"frames",  required_argument, 0, 'n'},
		{"fps",     required_argument, 0, 'r'},
		{"bitrate", required_argument, 0, 'b'},
		{"output",  required_argument, 0, 'o'},
		{0, 0, 0, 0}
	};

	while ((opt = getopt_long(argc, argv, "m:d:W:H:f:s:n:r:b:o:h", long_opts, NULL)) != -1) {
		switch (opt) {
		case 'm': mode = optarg; break;
		case 'd': cap_path = optarg; break;
		case 'W': width = (uint32_t)atoi(optarg); break;
		case 'H': height = (uint32_t)atoi(optarg); break;
		case 'f': fourcc_s = optarg; break;
		case 's': sscanf(optarg, "%ux%u", &scale_w, &scale_h); break;
		case 'n': target_frames = atoi(optarg); break;
		case 'r': fps = (uint32_t)atoi(optarg); break;
		case 'b': bitrate = (uint32_t)strtoul(optarg, NULL, 10); break;
		case 'o': out_path = optarg; break;
		default: usage(argv[0]); return 1;
		}
	}

	{
		struct sigaction sa;
		memset(&sa, 0, sizeof(sa));
		sa.sa_handler = on_sig;
		sigemptyset(&sa.sa_mask);
		sa.sa_flags = 0; /* no SA_RESTART so SIGINT/SIGTERM interrupts blocking ioctls */
		sigaction(SIGINT, &sa, NULL);
		sigaction(SIGTERM, &sa, NULL);
	}

	if (!cap_path) {
		if (find_csi_cap_dev(auto_cap_path, sizeof(auto_cap_path)) == 0) {
			cap_path = auto_cap_path;
		} else {
			cap_path = "/dev/video1";
		}
	}

	bool use_viss = (strcmp(mode, "nv16") == 0 || strcmp(mode, "nv12") == 0 ||
			 strcmp(mode, "h264") == 0);
	bool use_msc  = (strcmp(mode, "nv12") == 0 || strcmp(mode, "h264") == 0 ||
			 (use_viss && scale_w > 0 && scale_h > 0));
	bool use_vxe  = (strcmp(mode, "h264") == 0);

	char viss_dev[64] = {0}, msc_dev[64] = {0}, vxe_dev[64] = {0};
	if (use_viss && find_v4l2_dev("ti-vpac-viss", V4L2_CAP_VIDEO_M2M, viss_dev, sizeof(viss_dev)) < 0) {
		fprintf(stderr, "ERROR: VPAC0 VISS0 M2M device not found\n");
		return 1;
	}
	if (use_msc && find_v4l2_dev("ti-vpac-msc", V4L2_CAP_VIDEO_M2M, msc_dev, sizeof(msc_dev)) < 0) {
		fprintf(stderr, "ERROR: VPAC0 MSC0 M2M device not found\n");
		return 1;
	}
	if (use_vxe && find_v4l2_dev("vxe-enc", V4L2_CAP_VIDEO_M2M_MPLANE, vxe_dev, sizeof(vxe_dev)) < 0) {
		fprintf(stderr, "ERROR: TI VXE384 H.264 encoder device not found\n");
		return 1;
	}

	struct cap_dev cap;
	struct m2m_sp viss, msc;
	struct vxe_enc vxe;
	memset(&viss, 0, sizeof(viss)); viss.fd = -1;
	memset(&msc, 0, sizeof(msc));   msc.fd = -1;
	memset(&vxe, 0, sizeof(vxe));   vxe.fd = -1;

	if (cap_open(&cap, cap_path, width, height, parse_fourcc(fourcc_s), 4, use_viss) < 0)
		return 1;

	uint32_t msc_w = (scale_w > 0) ? scale_w : cap.width;
	uint32_t msc_h = (scale_h > 0) ? scale_h : cap.height;
	if (use_vxe && (msc_w > 2048 || msc_h > 2048)) {
		fprintf(stderr,
			"ERROR: J721E VXE384MP2 hardware H.264 encoder maximum size is 2048x2048 "
			"(requested %ux%u).\n"
			"       Use -s 1920x1080 or -s 2048x1520 for hardware H.264, "
			"or --mode nv16 / --mode nv12 for 4K YUV capture.\n",
			msc_w, msc_h);
		cap_close(&cap);
		return 1;
	}
	int viss_slots = use_msc ? 2 : 1;
	int msc_slots  = use_vxe ? 4 : 2;

	if (use_viss) {
		/* VISS0 outputs NV16 (4:2:2), MSC0 converts NV16->NV12 & scales concurrently on PIPE1 */
		if (m2m_sp_open(&viss, viss_dev, cap.width, cap.height, cap.fourcc,
				cap.width, cap.height, V4L2_PIX_FMT_NV16,
				cap.nbufs, viss_slots, use_msc, !use_msc) < 0) {
			cap_close(&cap);
			return 1;
		}
		set_ctrl(viss.fd, V4L2_CID_BRIGHTNESS, (cap.fourcc == V4L2_PIX_FMT_SRGGB12) ? 256 : 64);
		set_ctrl(viss.fd, V4L2_CID_GAMMA, 220);
	}
	if (use_msc) {
		if (m2m_sp_open(&msc, msc_dev, cap.width, cap.height, V4L2_PIX_FMT_NV16,
				msc_w, msc_h, V4L2_PIX_FMT_NV12,
				viss.cap_nbufs, msc_slots, use_vxe, !use_vxe) < 0) {
			m2m_sp_close(&viss);
			cap_close(&cap);
			return 1;
		}
		/* Propagate actual driver-negotiated MSC dimensions downstream */
		msc_w = msc.cap_w;
		msc_h = msc.cap_h;
	}
	if (use_vxe) {
		if (vxe_open(&vxe, vxe_dev, msc_w, msc_h, fps, bitrate, msc_slots, 4) < 0) {
			m2m_sp_close(&msc);
			m2m_sp_close(&viss);
			cap_close(&cap);
			return 1;
		}
	}

	FILE *fout = NULL;
	if (out_path) {
		fout = fopen(out_path, "wb");
		if (!fout) {
			perror(out_path);
			vxe_close(&vxe);
			m2m_sp_close(&msc);
			m2m_sp_close(&viss);
			cap_close(&cap);
			return 1;
		}
	}

	printf("Pipeline [%s]: %s (%ux%u %s)", mode, cap_path, cap.width, cap.height, fourcc_s);
	if (use_viss) printf(" -> VISS0(%s NV16)", viss_dev);
	if (use_msc)  printf(" || MSC0(%s %ux%u NV12)", msc_dev, msc_w, msc_h);
	if (use_vxe)  printf(" || VXE384(%s %ux%u H264 %u Mbps)", vxe_dev, vxe.width, vxe.height, bitrate / 1000000U);
	if (out_path) printf(" -> %s", out_path);
	printf("\n");

	struct pipe_ctx pc;
	memset(&pc, 0, sizeof(pc));
	pc.viss = &viss;
	pc.msc = &msc;
	pc.vxe = &vxe;
	pc.use_vxe = use_vxe;
	pc.fout = fout;

	pthread_t th_msc = 0, th_vxe = 0;
	if (use_msc) {
		sq_init(&pc.viss_free, viss_slots);
		sq_init(&pc.viss_ready, viss_slots);
		sq_init(&pc.msc_free, msc_slots);
		sq_init(&pc.msc_ready, msc_slots);
		for (int i = 0; i < viss_slots; i++) sq_push(&pc.viss_free, i);
		for (int i = 0; i < msc_slots; i++)  sq_push(&pc.msc_free, i);

		/*
		 * Only the main thread takes SIGINT/SIGTERM. The workers drain
		 * normally, so Ctrl-C still writes every captured frame.
		 */
		sigset_t block, prev;
		sigemptyset(&block);
		sigaddset(&block, SIGINT);
		sigaddset(&block, SIGTERM);
		pthread_sigmask(SIG_BLOCK, &block, &prev);
		pthread_create(&th_msc, NULL, msc_worker, &pc);
		if (use_vxe)
			pthread_create(&th_vxe, NULL, vxe_worker, &pc);
		pthread_sigmask(SIG_SETMASK, &prev, NULL);
	}

	int frames = 0;
	/* CSI2RX counts completed buffers, so this misses frames the sensor sent
	 * while no buffer was queued. Compare fps with the sensor rate for those. */
	int seq_gaps = 0;
	int bad_frames = 0, bad_run = 0;
	uint32_t last_seq = 0;
	bool has_seq = false;
	uint64_t direct_bytes = 0;
	double t0 = 0.0, t_last = 0.0;

	while (!g_stop && !pc.err && frames < target_frames) {
		struct pollfd pfd = { .fd = cap.fd, .events = POLLIN };
		struct v4l2_buffer cb;
		int pr = poll(&pfd, 1, 2000);
		if (pr < 0) {
			if (errno == EINTR && g_stop)
				break;
			perror("cap poll");
			pc.err = 1;
			break;
		}
		if (pr == 0) {
			fprintf(stderr, "cap poll timeout\n");
			pc.err = 1;
			break;
		}

		memset(&cb, 0, sizeof(cb));
		cb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		cb.memory = V4L2_MEMORY_MMAP;
		if (xioctl(cap.fd, VIDIOC_DQBUF, &cb) < 0) {
			if (!g_stop) {
				perror("cap DQBUF");
				pc.err = 1;
			}
			break;
		}
		if (cb.flags & V4L2_BUF_FLAG_ERROR) {
			/* CSI2RX flags the first frame after it ran out of buffers,
			 * because it may be partial. Skip it and carry on. */
			bad_frames++;
			last_seq = cb.sequence;
			has_seq = true;
			if (++bad_run > MAX_BAD_RUN) {
				fprintf(stderr, "cap: %d damaged frames in a row\n", bad_run);
				pc.err = 1;
				break;
			}
			if (xioctl(cap.fd, VIDIOC_QBUF, &cb) < 0) {
				perror("cap QBUF");
				pc.err = 1;
				break;
			}
			continue;
		}
		bad_run = 0;
		if (frames == 0)
			t0 = now_s();
		t_last = now_s();

		if (has_seq && cb.sequence != last_seq + 1)
			seq_gaps += (int)(cb.sequence - last_seq - 1);
		last_seq = cb.sequence;
		has_seq = true;

		int idx = (int)cb.index;
		if (!use_viss) {
			if (fout) {
				size_t got = fwrite(cap.mm[idx], 1, cb.bytesused, fout);
				direct_bytes += got;
				if (got != cb.bytesused) {
					perror("fwrite raw");
					pc.err = 1;
					xioctl(cap.fd, VIDIOC_QBUF, &cb);
					break;
				}
			}
		} else if (!use_msc) {
			if (m2m_sp_run(&viss, idx, cap.dmabuf_fd[idx], 0) < 0) {
				pc.err = 1;
				xioctl(cap.fd, VIDIOC_QBUF, &cb);
				break;
			}
			if (fout) {
				size_t want = viss.last_bytesused;
				size_t got = fwrite(viss.cap_mm[0], 1, want, fout);
				direct_bytes += got;
				if (got != want) {
					perror("fwrite nv16");
					pc.err = 1;
					xioctl(cap.fd, VIDIOC_QBUF, &cb);
					break;
				}
			}
		} else {
			int vslot = sq_pop(&pc.viss_free);
			if (vslot < 0)
				break;
			if (m2m_sp_run(&viss, idx, cap.dmabuf_fd[idx], vslot) < 0) {
				sq_push(&pc.viss_free, vslot);
				abort_pipeline(&pc);
				xioctl(cap.fd, VIDIOC_QBUF, &cb);
				break;
			}
			sq_push(&pc.viss_ready, vslot);
		}

		if (xioctl(cap.fd, VIDIOC_QBUF, &cb) < 0) {
			if (!g_stop) {
				perror("cap QBUF");
				pc.err = 1;
			}
			break;
		}
		frames++;
	}

	if (use_msc) {
		if (pc.err)
			abort_pipeline(&pc);
		else
			sq_close(&pc.viss_ready);
		pthread_join(th_msc, NULL);
		if (use_vxe)
			pthread_join(th_vxe, NULL);
	}
	t_last = now_s();

	uint64_t total_bytes = use_msc ? pc.total_bytes : direct_bytes;
	double dt = (frames > 1) ? (t_last - t0) : 0.0;
	double measured_fps = (dt > 0.0) ? ((double)(frames - 1) / dt) : 0.0;
	printf("Done: frames=%d msc_frames=%d enc_frames=%d seq_gaps=%d bad_frames=%d dt=%.3fs fps=%.2f bytes=%llu (%.2f Mbps)\n",
	       frames, pc.msc_frames, pc.enc_frames, seq_gaps, bad_frames, dt, measured_fps,
	       (unsigned long long)total_bytes,
	       (dt > 0.0) ? ((double)total_bytes * 8.0 / dt / 1e6) : 0.0);

	if (fout && fclose(fout) != 0) {
		perror("fclose");
		pc.err = 1;
	}
	vxe_close(&vxe);
	m2m_sp_close(&msc);
	m2m_sp_close(&viss);
	cap_close(&cap);
	return pc.err ? 1 : 0;
}
