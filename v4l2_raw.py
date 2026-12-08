# -*- coding: utf-8 -*-
"""
V4L2 장치를 직접 읽는 작은 리더 (표준 라이브러리 + numpy).

OpenCV 4.4 의 V4L2 백엔드는 RealSense 깊이 형식(Z16, 16비트 mm)을 읽지 못하고,
이 차에는 librealsense(pyrealsense2)가 없어서 커널 V4L2 인터페이스로 직접 받습니다.
ioctl 구조체는 ctypes 로 정의하고 크기에서 ioctl 번호를 계산하므로 32/64 비트 모두 맞습니다.
"""
import ctypes
import fcntl
import mmap
import os
import select

import numpy as np

c_u32, c_u8 = ctypes.c_uint32, ctypes.c_uint8


def fourcc(s):
    return ord(s[0]) | (ord(s[1]) << 8) | (ord(s[2]) << 16) | (ord(s[3]) << 24)


class v4l2_pix_format(ctypes.Structure):
    _fields_ = [(n, c_u32) for n in ('width', 'height', 'pixelformat', 'field', 'bytesperline', 'sizeimage',
                                     'colorspace', 'priv', 'flags', 'ycbcr_enc', 'quantization', 'xfer_func')]


class _fmt_union(ctypes.Union):
    _fields_ = [('pix', v4l2_pix_format), ('raw', c_u8 * 200), ('_align', ctypes.c_void_p)]


class v4l2_format(ctypes.Structure):
    _fields_ = [('type', c_u32), ('fmt', _fmt_union)]


class v4l2_fract(ctypes.Structure):
    _fields_ = [('numerator', c_u32), ('denominator', c_u32)]


class v4l2_captureparm(ctypes.Structure):
    _fields_ = [('capability', c_u32), ('capturemode', c_u32), ('timeperframe', v4l2_fract),
                ('extendedmode', c_u32), ('readbuffers', c_u32), ('reserved', c_u32 * 4)]


class _parm_union(ctypes.Union):
    _fields_ = [('capture', v4l2_captureparm), ('raw', c_u8 * 200)]


class v4l2_streamparm(ctypes.Structure):
    _fields_ = [('type', c_u32), ('parm', _parm_union)]


class v4l2_requestbuffers(ctypes.Structure):
    _fields_ = [('count', c_u32), ('type', c_u32), ('memory', c_u32), ('capabilities', c_u32), ('reserved', c_u32)]


class timeval(ctypes.Structure):
    _fields_ = [('tv_sec', ctypes.c_long), ('tv_usec', ctypes.c_long)]


class v4l2_timecode(ctypes.Structure):
    _fields_ = [('type', c_u32), ('flags', c_u32), ('frames', c_u8), ('seconds', c_u8), ('minutes', c_u8),
                ('hours', c_u8), ('userbits', c_u8 * 4)]


class _m_union(ctypes.Union):
    _fields_ = [('offset', c_u32), ('userptr', ctypes.c_ulong), ('planes', ctypes.c_void_p), ('fd', ctypes.c_int32)]


class v4l2_buffer(ctypes.Structure):
    _fields_ = [('index', c_u32), ('type', c_u32), ('bytesused', c_u32), ('flags', c_u32), ('field', c_u32),
                ('timestamp', timeval), ('timecode', v4l2_timecode), ('sequence', c_u32), ('memory', c_u32),
                ('m', _m_union), ('length', c_u32), ('reserved2', c_u32), ('request_fd', ctypes.c_int32)]


def _ioc(d, nr, struct):
    return (d << 30) | (ctypes.sizeof(struct) << 16) | (ord('V') << 8) | nr


VIDIOC_S_FMT = _ioc(3, 5, v4l2_format)
VIDIOC_REQBUFS = _ioc(3, 8, v4l2_requestbuffers)
VIDIOC_QUERYBUF = _ioc(3, 9, v4l2_buffer)
VIDIOC_QBUF = _ioc(3, 15, v4l2_buffer)
VIDIOC_DQBUF = _ioc(3, 17, v4l2_buffer)
VIDIOC_STREAMON = _ioc(1, 18, ctypes.c_int)
VIDIOC_STREAMOFF = _ioc(1, 19, ctypes.c_int)
VIDIOC_S_PARM = _ioc(3, 22, v4l2_streamparm)
BUF_TYPE_CAPTURE, MEMORY_MMAP, FIELD_NONE = 1, 1, 1


class RawCapture(object):
    """한 V4L2 장치에서 지정한 형식으로 프레임을 받음. read() -> numpy 배열 또는 None."""

    def __init__(self, dev, width, height, pixfmt='Z16 ', fps=15, dtype=np.uint16, nbuf=4):
        self.w, self.h, self.dtype = width, height, dtype
        self.fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
        self.bufs = []
        try:
            f = v4l2_format()
            f.type = BUF_TYPE_CAPTURE
            f.fmt.pix.width, f.fmt.pix.height = width, height
            f.fmt.pix.pixelformat = fourcc(pixfmt)
            f.fmt.pix.field = FIELD_NONE
            fcntl.ioctl(self.fd, VIDIOC_S_FMT, f)
            self.w, self.h = f.fmt.pix.width, f.fmt.pix.height
            p = v4l2_streamparm()
            p.type = BUF_TYPE_CAPTURE
            p.parm.capture.timeperframe.numerator, p.parm.capture.timeperframe.denominator = 1, fps
            try:
                fcntl.ioctl(self.fd, VIDIOC_S_PARM, p)
            except OSError:
                pass
            r = v4l2_requestbuffers()
            r.count, r.type, r.memory = nbuf, BUF_TYPE_CAPTURE, MEMORY_MMAP
            fcntl.ioctl(self.fd, VIDIOC_REQBUFS, r)
            for i in range(r.count):
                b = v4l2_buffer()
                b.index, b.type, b.memory = i, BUF_TYPE_CAPTURE, MEMORY_MMAP
                fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, b)
                self.bufs.append(mmap.mmap(self.fd, b.length, mmap.MAP_SHARED, mmap.PROT_READ, offset=b.m.offset))
                fcntl.ioctl(self.fd, VIDIOC_QBUF, b)
            fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(BUF_TYPE_CAPTURE))
        except Exception:
            self.close()
            raise

    def read(self, timeout=1.0):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return None
        b = v4l2_buffer()
        b.type, b.memory = BUF_TYPE_CAPTURE, MEMORY_MMAP
        try:
            fcntl.ioctl(self.fd, VIDIOC_DQBUF, b)
        except OSError:
            return None
        n = self.w * self.h
        arr = np.frombuffer(self.bufs[b.index], dtype=self.dtype, count=n).reshape(self.h, self.w).copy()
        fcntl.ioctl(self.fd, VIDIOC_QBUF, b)
        return arr

    def close(self):
        if self.fd is None:
            return
        try:
            fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(BUF_TYPE_CAPTURE))
        except OSError:
            pass
        for m in self.bufs:
            try:
                m.close()
            except Exception:
                pass
        self.bufs = []
        os.close(self.fd)
        self.fd = None
