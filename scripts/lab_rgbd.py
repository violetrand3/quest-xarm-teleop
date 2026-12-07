#!/usr/bin/env python3
"""The RealSense's colour AND depth as loopback MJPEG streams, on demand (the lab host's pyrealsense2, numpy, cv2).

Why: for the 3D scene in the headset (YAM_STEREO=depth; docs/yam_teleop.md). The headset page turns every pixel of
the colour picture into a point at its measured distance, so the operator looks INTO the scene and it shifts as the
head moves. One picture carries both: the colour picture on the left half, the distance on the right half as grey.
  grey 0        no distance measured there
  grey 24..255  distance z in metres:  z = NEAR + (grey - 24) / 231 * (FAR - NEAR)   (about 1 cm a step; far is bright;
                nearer than NEAR reads NEAR, further than FAR reads FAR). The gap between 0 and 24 keeps JPEG's
                small errors from turning "none" into a distance: the page takes anything below 12 as none.
NEAR and FAR are repeated in web/headset.html (tests/test_lab_rgbd.py checks they agree).

The colour and the depth sensor are opened together through librealsense, so in this mode the plain colour stream
comes from here too (lab_usb_cams.py's ffmpeg cannot hold the colour camera at the same time):
  GET /stream/rgbd       colour | distance, side by side
  GET /stream/rs_color   the colour picture alone (the overview on the PC's page; recorded with the demos)
  GET /stream/rs_depth   the distance of every pixel of that colour picture, for recording with the demos: 16-bit
                         PNG, millimetres, 0 = nothing measured; as the sensor measured it (no holes filled in)
  GET /stats             JSON counters
  --zed                  the ZED 2i instead, as a second such camera: GET /stream/rgbd2 (run on another port)
  --describe             print the lens data and the camera's tilt (for web/depth_camera.json) and exit
On demand like lab_usb_cams.py: the camera is opened only while a stream is watched and let go GRACE_S after.
Bound to 127.0.0.1 only; no robot or gripper code.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from http.server import ThreadingHTTPServer
from typing import Any

from lab_usb_cams import GRACE_S, RETRY_S, make_handler

NEAR, FAR = 0.35, 2.9  # metres


def encode_depth(z: Any, np: Any) -> Any:
    """Distances in metres (0 = none) -> the grey values described above (uint8)."""
    g = 24.0 + 231.0 * (z - NEAR) / (FAR - NEAR)
    return np.where(z > 0, np.clip(np.rint(g), 24, 255), 0).astype(np.uint8)


def decode_depth(grey: float) -> float:
    return NEAR + (grey - 24.0) / 231.0 * (FAR - NEAR)


def depth_png(z16: Any, scale: float, size: tuple[int, int], cv2: Any, np: Any) -> bytes:
    """The sensor's distances (its own units, `scale` metres each; 0 = none) -> a 16-bit PNG in millimetres of
    `size` (width, height). Each pixel is the nearest measured one: distances are never blended."""
    z = cv2.resize(z16, size, interpolation=cv2.INTER_NEAREST)
    if abs(scale - 0.001) > 1e-9:
        z = np.clip(np.rint(z.astype(np.float64) * scale * 1000.0), 0, 65535)
    return cv2.imencode(".png", z.astype(np.uint16), [cv2.IMWRITE_PNG_COMPRESSION, 1])[1].tobytes()


def depth_info(i: Any, size: tuple[int, int]) -> dict[str, Any]:
    """The colour lens for a picture of `size`: what turns a pixel of rs_depth (and of rs_color) into a point."""
    k = size[0] / i.width
    return {"width": size[0], "height": size[1], "fx": round(i.fx * k, 3), "fy": round(i.fy * k, 3), "cx": round(i.ppx * k, 3),
            "cy": round(i.ppy * k, 3), "distortion": str(i.model).split(".")[-1], "coeffs": [round(float(c), 6) for c in i.coeffs],
            "unit_m": 0.001, "none": 0,
            "note": "rs_depth: 16-bit, millimetres along the lens axis (z), 0 = nothing measured; pixel for pixel the "
                    "rs_color picture (the depth sensor's picture moved into the colour camera's); as measured, no filling. "
                    "A pixel (u, v) with distance z is the point x = (u - cx) * z / fx, y = (v - cy) * z / fy, z; x right, y down, z forward."}  # fmt: skip


class View:
    """One stream: what lab_usb_cams.make_handler serves (the newest picture only)."""

    def __init__(self, source: "Source"):
        self.source = source
        self.cv = source.cv
        self.frame: bytes | None = None
        self.seq = 0
        self.clients = 0
        self.last_drop = 0.0
        self.frames = 0

    starts = property(lambda self: self.source.starts)
    failures = property(lambda self: self.source.failures)
    note = property(lambda self: self.source.note)

    def wanted(self) -> bool:
        return self.clients > 0 or time.monotonic() - self.last_drop < GRACE_S

    def acquire(self) -> None:
        with self.cv:
            self.clients += 1
            self.cv.notify_all()

    def release(self) -> None:
        with self.cv:
            self.clients -= 1
            self.last_drop = time.monotonic()

    def next_frame(self, last_seq: int, timeout: float = 2.0) -> tuple[bytes | None, int]:
        with self.cv:
            if self.seq == last_seq:
                self.cv.wait(timeout=timeout)
            return self.frame, self.seq

    def put(self, jpeg: bytes | None) -> None:
        with self.cv:
            self.frame = jpeg
            if jpeg is not None:
                self.seq += 1
                self.frames += 1
            self.cv.notify_all()


class ZedSource(threading.Thread):
    """The ZED 2i as a second colour-and-distance camera (--zed): its left eye's picture, and the distance of every
    point of it worked out from its two eyes by the ZED SDK (pyzed, on the lab host's graphics card). One view,
    `rgbd2`, in the same form as the RealSense's. Open only while it is watched. The SDK's NEURAL depth needs
    TensorRT, which the lab host does not have (2026-11-25), so the depth mode is ULTRA."""

    def __init__(self, fps: int, out_width: int, quality: int, far: float = FAR - 0.05):  # further than FAR cannot be sent: left out
        super().__init__(daemon=True)
        self.fps, self.out_width, self.quality, self.far = fps, out_width, quality, far
        self.cv = threading.Condition()
        self.starts = self.failures = 0
        self.note = "not opened yet"
        self.views = {"rgbd2": View(self)}
        self.start()

    def wanted(self) -> bool:
        with self.cv:
            return any(v.wanted() for v in self.views.values())

    def run(self) -> None:
        import cv2
        import numpy as np
        import pyzed.sl as sl

        view = self.views["rgbd2"]
        while True:
            with self.cv:
                while not view.clients:
                    self.cv.wait(timeout=1.0)
            self.starts += 1
            zed, got = sl.Camera(), 0
            try:
                ip = sl.InitParameters()
                ip.camera_resolution, ip.camera_fps = sl.RESOLUTION.HD720, self.fps
                ip.depth_mode, ip.coordinate_units, ip.depth_maximum_distance = sl.DEPTH_MODE.ULTRA, sl.UNIT.METER, self.far
                ip.sdk_verbose = 0
                err = zed.open(ip)
                if err != sl.ERROR_CODE.SUCCESS:
                    raise RuntimeError(f"the ZED did not open: {err}")
                img, dep = sl.Mat(), sl.Mat()
                rt = sl.RuntimeParameters()
                # Only distances the SDK is sure of (its default keeps nearly all): the unsure ones showed in the
                # scene as scattered bits floating around the arms (the operator, 2026-11-25).
                rt.confidence_threshold, rt.texture_confidence_threshold = 50, 100
                while self.wanted():
                    if zed.grab(rt) != sl.ERROR_CODE.SUCCESS:
                        time.sleep(0.01)
                        continue
                    zed.retrieve_image(img, sl.VIEW.LEFT)
                    zed.retrieve_measure(dep, sl.MEASURE.DEPTH)
                    color, z = img.get_data()[:, :, :3], dep.get_data()
                    h, w = z.shape
                    half = (self.out_width // 2, self.out_width // 2 * h // w)
                    z = np.where(np.isfinite(z) & (z > 0) & (z < self.far), z, 0).astype(np.float32)  # nan, inf, too far: no distance there
                    mm = np.rint(z * 1000).astype(np.int16)  # small islands of distance apart from their surroundings: taken out
                    cv2.filterSpeckles(mm, 0, 400, 25)
                    z = np.where(mm > 0, z, 0).astype(np.float32)
                    z = cv2.resize(z, half, interpolation=cv2.INTER_NEAREST)
                    grey = cv2.cvtColor(encode_depth(z, np), cv2.COLOR_GRAY2BGR)
                    both = np.hstack([cv2.resize(color, half, interpolation=cv2.INTER_AREA), grey])
                    view.put(cv2.imencode(".jpg", both, [cv2.IMWRITE_JPEG_QUALITY, self.quality])[1].tobytes())
                    got += 1
                    self.note = "running"
                self.note = "idle (nobody watching): the camera is free"
            except Exception as e:  # in use elsewhere (the ZED's own tools, lab_usb_cams' zed view), unplugged
                self.failures += 1
                self.note = ("no picture: " if not got else "the camera stopped: ") + str(e)[:160]
                view.put(None)
                time.sleep(RETRY_S)
            finally:
                try:
                    zed.close()
                except Exception:
                    pass


class Source(threading.Thread):
    """The camera: open while any view is watched."""

    def __init__(self, size: tuple[int, int], depth_size: tuple[int, int], fps: int, out_width: int, color_width: int, quality: int,
                 fill: bool = True, power_line: str = "keep", wb: float = 0.0, exposure_ms: float = 0.0, gain: float = -1.0, stabilize_light: bool = False):  # fmt: skip
        super().__init__(daemon=True)
        self.fill = fill
        self.stabilize_light = stabilize_light
        self.power_line, self.wb = power_line, wb  # the colour sensor's anti-flicker (keep, off, 50, 60, auto) and white balance (K, 0: automatic)
        self.exposure_ms, self.gain = exposure_ms, gain  # the colour sensor's fixed exposure, ms (0: automatic), and its gain (< 0: as it is)
        self.size, self.depth_size, self.fps = size, depth_size, fps
        self.out_width, self.color_width, self.quality = out_width, color_width, quality
        self.cv = threading.Condition()
        self.starts = self.failures = 0
        self.note = "not opened yet"
        self.views = {"rgbd": View(self), "rs_color": View(self), "rs_depth": View(self)}
        self.views["rs_color_unfiltered"] = View(self)
        self.views["rs_ir"] = View(self)
        self.views["rs_color_ir"] = View(self)
        self.views["rs_depth"].info = None  # the lens of the picture rs_depth serves, once the camera has been opened (in /stats)
        self.start()

    def wanted(self) -> bool:
        with self.cv:
            return any(v.wanted() for v in self.views.values())

    def _colour_options(self, dev: Any, rs: Any) -> None:
        """The lab's light and colour, set at every start (the camera forgets them). Under lights on 50 Hz mains a colour
        sensor exposing for 60 Hz shows them as horizontal bands across the picture (the NERO lab's D415, 2026-12-07); a
        fixed white balance keeps a white desk white (the lab's light is cooler than the D415's automatic guess)."""
        try:
            cs = dev.first_color_sensor()
        except RuntimeError:
            return
        # (with it on, the D415's automatic exposure stays at 10 ms or more: over-exposed in a bright, steady light)
        if self.power_line != "keep" and cs.supports(rs.option.power_line_frequency):
            cs.set_option(rs.option.power_line_frequency, {"off": 0, "50": 1, "60": 2, "auto": 3}[self.power_line])
        if self.wb and cs.supports(rs.option.white_balance):
            cs.set_option(rs.option.enable_auto_white_balance, 0)
            cs.set_option(rs.option.white_balance, float(self.wb))
        # A fixed exposure of a whole number of the lights' flicker cycles (10 ms at 50 Hz) shows no bands, whatever the
        # automatic exposure does with the mains setting (the D415's ignored it: bands remained). The colour sensor's
        # exposure is in units of 0.1 ms (its 60 Hz default 166 is 16.6 ms).
        # The camera keeps a fixed exposure across restarts until told otherwise (a test's 20 ms stayed on, washed out,
        # 2026-12-07): without --exposure-ms the automatic exposure is switched on again explicitly.
        if self.exposure_ms and cs.supports(rs.option.exposure):
            cs.set_option(rs.option.enable_auto_exposure, 0)
            cs.set_option(rs.option.exposure, float(round(self.exposure_ms * 10)))
        elif not self.exposure_ms and cs.supports(rs.option.enable_auto_exposure):
            cs.set_option(rs.option.enable_auto_exposure, 1)
        if self.gain >= 0 and cs.supports(rs.option.gain):
            cs.set_option(rs.option.gain, float(self.gain))

    def run(self) -> None:
        import cv2
        import numpy as np
        import pyrealsense2 as rs

        w, h = self.size
        while True:
            with self.cv:
                while not any(v.clients for v in self.views.values()):
                    self.cv.wait(timeout=1.0)
            self.starts += 1
            infrared_settings = None
            pipe, got = rs.pipeline(), 0
            try:
                cfg = rs.config()
                cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, self.fps)
                cfg.enable_stream(rs.stream.depth, self.depth_size[0], self.depth_size[1], rs.format.z16, self.fps)
                cfg.enable_stream(rs.stream.infrared, 1, self.depth_size[0], self.depth_size[1], rs.format.y8, self.fps)
                prof = pipe.start(cfg)
                stereo = prof.get_device().first_depth_sensor()
                scale = stereo.get_depth_scale()
                infrared_settings = None
                infrared_options = (rs.option.enable_auto_exposure, rs.option.exposure, rs.option.gain)
                def restore_infrared():
                    nonlocal infrared_settings
                    if infrared_settings is not None:
                        auto, exposure, gain = infrared_settings
                        stereo.set_option(rs.option.exposure, exposure)
                        stereo.set_option(rs.option.gain, gain)
                        stereo.set_option(rs.option.enable_auto_exposure, auto)
                        infrared_settings = None
                self._colour_options(prof.get_device(), rs)
                light_filter = None
                if self.stabilize_light:
                    from main_light_filter import MainLightFilter
                    light_filter = MainLightFilter()
                small_size = (self.color_width, self.color_width * h // w)
                self.views["rs_depth"].info = depth_info(prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics(), small_size)
                ir_projector = rs.pointcloud()
                ir_plane_map = None
                ir_offset = None
                align = rs.align(rs.stream.color)  # the distance of every COLOUR pixel
                # Where the sensor measured nothing (beside every object: one of its two eyes cannot see there; shiny
                # and black parts) the page would show a hole. Keep the last measurement of a point that flickers,
                # then give what is still empty the distance of the furthest neighbour: the background goes on behind.
                steady, fill = rs.temporal_filter(), rs.hole_filling_filter(1)
                steady.set_option(rs.option.holes_fill, 2)  # a point with no reading keeps its last one only if 2 of the last 3 pictures had one: a moving arm leaves no trail
                half = (self.out_width // 2, self.out_width // 2 * h // w)
                while self.wanted():
                    if self.views["rs_ir"].wanted() or self.views["rs_color_ir"].wanted():
                        if infrared_settings is None:
                            infrared_settings = tuple(stereo.get_option(k) for k in infrared_options)
                            stereo.set_option(rs.option.enable_auto_exposure, 0)
                            stereo.set_option(rs.option.gain, 16)
                            stereo.set_option(rs.option.exposure, 10000)
                    elif infrared_settings is not None:
                        restore_infrared()
                    source_frames = pipe.wait_for_frames(2000)
                    if self.views["rs_ir"].wanted():
                        ir = source_frames.get_infrared_frame(1)
                        if ir:
                            pixels = np.asanyarray(ir.get_data())
                            self.views["rs_ir"].put(cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes())
                    f = align.process(source_frames)
                    c, d = f.get_color_frame(), f.get_depth_frame()
                    if not c or not d:
                        continue
                    raw = d  # as measured: what is recorded
                    if self.fill:
                        d = fill.process(steady.process(d))
                    color = np.asanyarray(c.get_data())
                    if self.views["rs_color_unfiltered"].wanted():
                        self.views["rs_color_unfiltered"].put(cv2.imencode(".jpg", color, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes())
                    if light_filter is not None:
                        color = light_filter.apply(color)
                    if self.views["rs_color_ir"].wanted():
                        ir_frame = source_frames.get_infrared_frame(1)
                        if ir_frame:
                            ir_image = np.asanyarray(ir_frame.get_data())
                            ir_projector.map_to(ir_frame)
                            points = ir_projector.calculate(raw)
                            uv = np.asanyarray(points.get_texture_coordinates()).view(np.float32).reshape(h,w,2)
                            # Texture coordinates are pixel centers in the IR imager.
                            uv = uv[::2, ::2]
                            mh, mw = uv.shape[:2]
                            xx = uv[:,:,0] * ir_image.shape[1] - 0.5
                            yy = uv[:,:,1] * ir_image.shape[0] - 0.5
                            valid = (np.asanyarray(raw.get_data())[::2,::2] > 0) & (xx >= 0) & (yy >= 0) & (xx < ir_image.shape[1]-1) & (yy < ir_image.shape[0]-1)
                            # Give depth holes a stable projection. Switching luminance
                            # sources when a depth pixel drops out makes static edges flash.
                            grid_y, grid_x = np.mgrid[0:mh:8, 0:mw:8]
                            good = valid[::8,::8]
                            if ir_plane_map is None and np.count_nonzero(good) >= 32:
                                src = np.column_stack((grid_x[good], grid_y[good])).astype(np.float32)
                                dst = np.column_stack((xx[::8,::8][good], yy[::8,::8][good]))
                                hom, _ = cv2.findHomography(src, dst, cv2.RANSAC, 1.5)
                                if hom is not None:
                                    gy, gx = np.indices((mh,mw), dtype=np.float32)
                                    ir_plane_map = cv2.perspectiveTransform(np.dstack((gx,gy)), hom)
                                    ir_offset = np.zeros((mh,mw,2), np.float32)
                            if ir_plane_map is not None:
                                measured = np.dstack((xx,yy)) - ir_plane_map
                                accepted = valid & (np.abs(measured).max(axis=2)<50)
                                cv2.accumulateWeighted(measured, ir_offset, 0.5, mask=accepted.astype(np.uint8))
                                maps = ir_plane_map + ir_offset
                                registered = cv2.remap(ir_image, maps, None, cv2.INTER_LINEAR,
                                                       borderMode=cv2.BORDER_REPLICATE)
                                weight = ((maps[:,:,0]>=0)&(maps[:,:,0]<ir_image.shape[1]-1)&
                                          (maps[:,:,1]>=0)&(maps[:,:,1]<ir_image.shape[0]-1)).astype(np.float32)
                            else:
                                registered = cv2.remap(ir_image, xx, yy, cv2.INTER_LINEAR)
                                weight = valid.astype(np.float32)
                            registered = cv2.resize(registered, (w,h), interpolation=cv2.INTER_LINEAR)
                            weight = cv2.resize(weight, (w,h), interpolation=cv2.INTER_LINEAR)
                            ycc = cv2.cvtColor(color, cv2.COLOR_BGR2YCrCb)
                            # Limit IR highlights and retain some visible fine detail.
                            base = ycc[:,:,0].astype(np.float32)
                            infrared_luma = 12.0 + 0.79 * registered
                            ycc[:,:,0] = np.rint(base + 0.90*weight*(infrared_luma-base)).clip(0,255).astype(np.uint8)
                            visible = cv2.cvtColor(ycc, cv2.COLOR_YCrCb2BGR)
                            self.views["rs_color_ir"].put(cv2.imencode(".jpg",visible,[cv2.IMWRITE_JPEG_QUALITY,85])[1].tobytes())
                    got += 1
                    self.note = "running"
                    if self.views["rgbd"].wanted():
                        z = cv2.resize(np.asanyarray(d.get_data()), half, interpolation=cv2.INTER_NEAREST).astype(np.float32) * scale
                        grey = cv2.cvtColor(encode_depth(z, np), cv2.COLOR_GRAY2BGR)
                        both = np.hstack([cv2.resize(color, half, interpolation=cv2.INTER_AREA), grey])
                        self.views["rgbd"].put(cv2.imencode(".jpg", both, [cv2.IMWRITE_JPEG_QUALITY, self.quality])[1].tobytes())
                    if self.views["rs_color"].wanted():
                        small = cv2.resize(color, small_size, interpolation=cv2.INTER_AREA)
                        self.views["rs_color"].put(cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes())
                    if self.views["rs_depth"].wanted():
                        self.views["rs_depth"].put(depth_png(np.asanyarray(raw.get_data()), scale, small_size, cv2, np))
                self.note = "idle (nobody watching): the camera is free"
            except Exception as e:  # in use elsewhere, unplugged, a mode it does not have
                self.failures += 1
                self.note = ("no picture: " if not got else "the camera stopped: ") + str(e)[:160]
                for v in self.views.values():
                    v.put(None)
                time.sleep(RETRY_S)
            finally:
                try:
                    if infrared_settings is not None:
                        restore_infrared()
                finally:
                    try:
                        pipe.stop()
                    except Exception:
                        pass


def describe(size: tuple[int, int], fps: int) -> dict[str, Any]:
    """The colour lens (as fractions of the picture) and the camera's tilt from its accelerometer (at rest)."""
    import pyrealsense2 as rs

    out: dict[str, Any] = {}
    dev = rs.context().query_devices()[0]
    for s in dev.query_sensors():
        for p in s.get_stream_profiles():
            if p.stream_type() == rs.stream.color and p.format() == rs.format.bgr8 and p.fps() == fps:
                i = p.as_video_stream_profile().get_intrinsics()
                if (i.width, i.height) == size:
                    out.update(focal=round(i.fx / i.width, 4), cx=round(i.ppx / i.width, 4), cy=round(i.ppy / i.height, 4))
    pipe, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.accel)
    try:
        pipe.start(cfg)
    except RuntimeError as e:  # a camera without one (the D415): the lens only; its tilt comes from elsewhere
        out["tilt"] = f"not measured: the camera has no accelerometer ({str(e)[:80]})"
        return out
    a, n, t0 = [0.0, 0.0, 0.0], 0, time.monotonic()
    try:
        while n < 100 and time.monotonic() - t0 < 10:
            for fr in pipe.wait_for_frames(2000):
                if fr.is_motion_frame():
                    m = fr.as_motion_frame().get_motion_data()
                    a, n = [a[0] + m.x, a[1] + m.y, a[2] + m.z], n + 1
    finally:
        pipe.stop()
    g = math.sqrt(sum(v * v for v in a)) or 1.0
    # the accelerometer's axes are the picture's: x right, y down, z forward; at rest it reads straight up
    out.update(pitch_deg=round(math.degrees(math.asin(-a[2] / g)), 1), roll_deg=round(math.degrees(math.atan2(-a[0], -a[1])), 1))
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", type=int, default=28098, help="loopback port (host is always 127.0.0.1)")
    ap.add_argument("--size", default="1280x720", help="the colour picture read from the camera")
    ap.add_argument("--depth-size", default="848x480", help="the depth picture read from the camera")
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--out-width", type=int, default=1280, help="width of the colour | distance picture (both halves together)")
    ap.add_argument("--color-width", type=int, default=960, help="width of the colour picture alone")
    ap.add_argument("--quality", type=int, default=90, help="JPEG quality of the colour | distance picture")
    ap.add_argument("--no-fill", action="store_true", help="leave the places with no measured distance empty (holes in the scene)")
    ap.add_argument("--power-line", choices=("keep", "off", "50", "60", "auto"), default="keep",
                    help="the colour sensor's anti-flicker for lights on 50 or 60 Hz mains (keep: as the camera has it)")
    ap.add_argument("--wb", type=float, default=0.0, help="fixed white balance, K (0: automatic)")
    ap.add_argument("--stabilize-light", action="store_true", help="reduce moving light bands in the RealSense color streams")
    ap.add_argument("--exposure-ms", type=float, default=0.0, help="fixed exposure of the colour sensor, ms (0: automatic); 10 or 20 under 50 Hz lights")
    ap.add_argument("--gain", type=float, default=-1.0, help="the colour sensor's gain with a fixed exposure (-1: as it is)")
    ap.add_argument("--zed", action="store_true", help="serve the ZED 2i instead: /stream/rgbd2 (its left eye | distance)")
    ap.add_argument("--describe", action="store_true", help="print the lens data and the tilt as JSON and exit")
    ap.add_argument("--duration", type=float, help="exit after this many seconds")
    args = ap.parse_args(argv)
    size = tuple(int(v) for v in args.size.split("x"))
    dsize = tuple(int(v) for v in args.depth_size.split("x"))
    if args.describe:
        print(json.dumps(describe(size, args.fps)))  # type: ignore[arg-type]
        return 0
    if args.zed:
        src: Any = ZedSource(args.fps, args.out_width, args.quality)
    else:
        src = Source(size, dsize, args.fps, args.out_width, args.color_width, args.quality, not args.no_fill, args.power_line, args.wb, args.exposure_ms, args.gain, args.stabilize_light)  # type: ignore[arg-type]
    srv = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(src.views))  # type: ignore[arg-type]
    srv.daemon_threads = True
    print(f"{'ZED' if args.zed else 'RealSense'} colour and depth (on demand) on 127.0.0.1:{args.port}: {list(src.views)}", flush=True)
    if args.duration:
        threading.Timer(args.duration, srv.shutdown).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
