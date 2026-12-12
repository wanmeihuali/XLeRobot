"""AVFoundation camera capture that opens devices by *identity*.

Why this module exists
----------------------
OpenCV's AVFoundation backend addresses cameras by an integer index, and that
index order changes between processes and after USB replugs.  A mapping built
from ``AVCaptureDevice.devicesWithMediaType`` therefore cannot be trusted: it
sometimes pointed the dashboard at the MacBook built-in camera.

This module opens ``AVCaptureDevice`` objects directly (by name / unique ID) and
streams BGRA frames through ``AVCaptureVideoDataOutput``, so a built-in device
can never be selected by accident.

The C CoreMedia/CoreVideo helpers are called through ``ctypes`` because the
PyObjC install here ships AVFoundation through ``objc.loadBundle`` but has no
``CoreMedia``/``CoreVideo``/``dispatch`` modules; ``dispatch_queue_create`` is
taken from ``libSystem`` for the same reason.
"""

from __future__ import annotations

import ctypes
import sys
import threading
import time
from typing import Any, Callable

import numpy as np

AVAILABLE = False
_IMPORT_ERROR = ""

_NSObject = object
_Quartz = None
_queue_create = None

if sys.platform == "darwin":  # pragma: no cover - macOS only
    try:
        import objc
        from Foundation import NSObject as _NSObjectBase
        import Quartz as _QuartzBase

        objc.loadBundle(
            "AVFoundation", globals(),
            bundle_path="/System/Library/Frameworks/AVFoundation.framework")

        _libc = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
        _libc.dispatch_queue_create.restype = ctypes.c_void_p
        _libc.dispatch_queue_create.argtypes = [ctypes.c_char_p, ctypes.c_void_p]

        _cm = ctypes.CDLL("/System/Library/Frameworks/CoreMedia.framework/CoreMedia")
        _cv = ctypes.CDLL("/System/Library/Frameworks/CoreVideo.framework/CoreVideo")
        _cm.CMSampleBufferGetImageBuffer.restype = ctypes.c_void_p
        _cm.CMSampleBufferGetImageBuffer.argtypes = [ctypes.c_void_p]
        _cv.CVPixelBufferLockBaseAddress.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        _cv.CVPixelBufferUnlockBaseAddress.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        _cv.CVPixelBufferGetBaseAddress.restype = ctypes.c_void_p
        _cv.CVPixelBufferGetBaseAddress.argtypes = [ctypes.c_void_p]
        for _fn in ("CVPixelBufferGetWidth", "CVPixelBufferGetHeight",
                    "CVPixelBufferGetBytesPerRow"):
            _f = getattr(_cv, _fn)
            _f.restype = ctypes.c_size_t
            _f.argtypes = [ctypes.c_void_p]

        _NSObject = _NSObjectBase
        _Quartz = _QuartzBase
        _queue_create = lambda: objc.objc_object(
            c_void_p=_libc.dispatch_queue_create(b"xlerobot-cam", None))
        AVAILABLE = True
    except Exception as exc:  # noqa: BLE001 - other platforms / partial PyObjC
        _IMPORT_ERROR = str(exc)


def available() -> bool:
    return AVAILABLE


def import_error() -> str:
    return _IMPORT_ERROR


def list_devices() -> list[dict[str, Any]]:
    """All video devices with their stable unique ID.

    ``builtin`` is decided from ``deviceType`` (and the MacBook/FaceTime names),
    so the dashboard can refuse the laptop camera even if its name changes.
    """
    if not AVAILABLE:
        return []
    out: list[dict[str, Any]] = []
    try:
        for dev in AVCaptureDevice.devicesWithMediaType_("vide"):  # noqa: F821
            name = str(dev.localizedName())
            try:
                dtype = str(dev.deviceType())
            except Exception:
                dtype = ""
            try:
                uid = str(dev.uniqueID())
            except Exception:
                uid = name
            builtin = ("BuiltIn" in dtype
                       or any(k in name for k in ("MacBook", "Desk View", "FaceTime")))
            out.append({"uid": uid, "name": name, "builtin": builtin, "device": dev})
    except Exception:
        return []
    return out


def _device_by_uid(uid: str):
    for entry in list_devices():
        if entry["uid"] == uid:
            return entry
    return None


class Capture:
    """A single camera session that hands BGRA frames to ``on_frame``."""

    def __init__(self, uid: str, on_frame: Callable[[np.ndarray], None],
                 width: int = 640, height: int = 480) -> None:
        self.uid = uid
        self.on_frame = on_frame
        self.width = width
        self.height = height
        self.last_frame_at = 0.0
        self.frames = 0
        self.error: str | None = None
        self._session = None
        self._sink = None

    def start(self) -> None:
        entry = _device_by_uid(self.uid)
        if entry is None:
            raise RuntimeError("camera not connected")
        device = entry["device"]
        session = AVCaptureSession.alloc().init()  # noqa: F821
        preset = (globals().get("AVCaptureSessionPreset640x480")
                  or "AVCaptureSessionPreset640x480")
        try:
            session.setSessionPreset_(preset)
        except Exception:
            pass
        source = AVCaptureDeviceInput.deviceInputWithDevice_error_(device, None)  # noqa: F821
        if source is None:
            raise RuntimeError("cannot open camera input")
        if not session.canAddInput_(source):
            raise RuntimeError("camera input rejected")
        session.addInput_(source)
        output = AVCaptureVideoDataOutput.alloc().init()  # noqa: F821
        settings = {
            _Quartz.kCVPixelBufferPixelFormatTypeKey: _Quartz.kCVPixelFormatType_32BGRA
        }
        output.setVideoSettings_(settings)
        output.setAlwaysDiscardsLateVideoFrames_(True)
        sink = _Sink.alloc().initWithCapture_(self)
        output.setSampleBufferDelegate_queue_(sink, _queue_create())
        if not session.canAddOutput_(output):
            raise RuntimeError("camera output rejected")
        session.addOutput_(output)
        session.startRunning()
        self._session = session
        self._sink = sink
        self.error = None

    def stop(self) -> None:
        session, self._session = self._session, None
        self._sink = None
        if session is not None:
            try:
                session.stopRunning()
            except Exception:
                pass

    # called from the AVFoundation queue
    def _deliver(self, buffer) -> None:
        try:
            ptr = objc.pyobjc_id(buffer) if 'objc' in globals() else _objc_id(buffer)
            pixel = _cm.CMSampleBufferGetImageBuffer(ptr)
            if not pixel:
                return
            _cv.CVPixelBufferLockBaseAddress(pixel, 1)
            try:
                w = _cv.CVPixelBufferGetWidth(pixel)
                h = _cv.CVPixelBufferGetHeight(pixel)
                stride = _cv.CVPixelBufferGetBytesPerRow(pixel)
                base = _cv.CVPixelBufferGetBaseAddress(pixel)
                raw = ctypes.string_at(base, stride * h)
            finally:
                _cv.CVPixelBufferUnlockBaseAddress(pixel, 1)
            arr = np.frombuffer(raw, dtype=np.uint8).reshape(h, stride // 4, 4)[:, :w, :3]
            if arr.shape[1] > self.width or arr.shape[0] > self.height:
                import cv2
                arr = cv2.resize(arr, (self.width, self.height),
                                 interpolation=cv2.INTER_AREA)
            self.last_frame_at = time.monotonic()
            self.frames += 1
            self.on_frame(np.ascontiguousarray(arr))
        except Exception as exc:  # noqa: BLE001 - never kill the capture queue
            self.error = str(exc)


def _objc_id(obj) -> int:  # pragma: no cover - only without objc in globals
    return int(obj)


if AVAILABLE:  # pragma: no cover - macOS only
    class _Sink(_NSObject):  # type: ignore[misc, valid-type]
        def initWithCapture_(self, capture):
            self = objc.super(_Sink, self).init()
            if self is None:
                return None
            self._capture = capture
            return self

        def captureOutput_didOutputSampleBuffer_fromConnection_(self, output, buffer, conn):
            capture = self._capture
            if capture is not None:
                capture._deliver(buffer)
