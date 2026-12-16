"""Intel RealSense (D435i) stereo source for the cuVSLAM publisher.

Feeds the same node logic the OAK-D path uses: the returned stereo group and
frames mimic the small slice of the DepthAI API the node touches
(``group["left"]``, ``frame.getCvFrame()``, ``getTimestampDevice()`` and
``getTimestamp()``), so tracking, health gates and PX4 publishing are shared.

Streams are opened at the sensor level (not through ``rs.pipeline``): the
pipeline's syncer couples the color and infrared streams and throttled
848x480@60 stereo to ~26 Hz on the Jetson when color ran alongside it, while
per-sensor streaming delivered 30/60/90 Hz with ~10 ms capture latency and no
gaps (bench-measured 2026-12-15).

The infrared imagers are factory-rectified (pinhole, zero distortion), so
the rig origin is the LEFT infrared imager (infra1), matching NVIDIA's
PyCuVSLAM RealSense example.
"""

from __future__ import annotations

from datetime import timedelta
import time

import numpy as np

try:
    import pyrealsense2 as rs

    REALSENSE_IMPORT_ERROR = None
except ImportError as exc:
    rs = None  # ty: ignore[invalid-assignment]
    REALSENSE_IMPORT_ERROR = exc


# Color sensor rates the D435i supports; a requested rgb_fps snaps up to the
# nearest of these (DepthAI accepted arbitrary rates like 10).
_COLOR_FPS_OPTIONS = (6, 15, 30, 60)


class RsFrame:
    """A copied image with DepthAI's ``getCvFrame()`` accessor."""

    def __init__(self, image: np.ndarray):
        self._image = image

    def getCvFrame(self) -> np.ndarray:  # noqa: N802 - DepthAI-compatible name
        return self._image


class RsStereoGroup:
    """Left/right pair with DepthAI MessageGroup-style accessors.

    ``getTimestampDevice()`` is the RealSense frame timestamp (global time
    domain: device clock mapped onto the host system clock, drift-free
    between frames) — what cuVSLAM tracks on. ``getTimestamp()`` is the same
    instant in the host ``time.monotonic`` clock, which the node uses to
    measure capture->publish latency for PX4's timestamp_sample.
    """

    def __init__(self, left: RsFrame, right: RsFrame, device_ns: int, host_ns: int):
        self._frames = {"left": left, "right": right}
        self._device_ns = device_ns
        self._host_ns = host_ns

    def __getitem__(self, key: str) -> RsFrame:
        return self._frames[key]

    def getTimestampDevice(self) -> timedelta:  # noqa: N802
        return timedelta(microseconds=self._device_ns / 1000.0)

    def getTimestamp(self) -> timedelta:  # noqa: N802
        return timedelta(microseconds=self._host_ns / 1000.0)


def _host_monotonic_ns(frame_timestamp_ms: float, domain) -> int | None:
    """Map a RealSense frame timestamp onto the host monotonic clock."""
    if domain != rs.timestamp_domain.global_time and domain != (
        rs.timestamp_domain.system_time
    ):
        return None
    # The device->host clock mapping can land a fresh frame a fraction of a
    # ms in the future; clamp so it reads as zero age, not a negative one.
    age_ns = max(0, time.time_ns() - int(frame_timestamp_ms * 1e6))
    return time.monotonic_ns() - age_ns


class RealSenseSource:
    def __init__(
        self,
        serial: str,
        width: int,
        height: int,
        fps: float,
        rgb_fps: float,
        publish_rgb: bool,
        emitter_enabled: bool = False,
        log=print,
    ):
        if rs is None:
            raise RuntimeError(
                f"pyrealsense2 is not installed: {REALSENSE_IMPORT_ERROR}"
            )
        self._log = log
        self._width = width
        self._height = height
        self._fps = int(round(fps))
        self._publish_rgb = publish_rgb

        devices = rs.context().query_devices()
        self.device = None
        for dev in devices:
            if not serial or dev.get_info(rs.camera_info.serial_number) == serial:
                self.device = dev
                break
        if self.device is None:
            found = [d.get_info(rs.camera_info.serial_number) for d in devices]
            raise RuntimeError(
                f"RealSense {serial or '(any)'} not found; connected: {found}"
            )
        self.name = self.device.get_info(rs.camera_info.name)
        self.serial = self.device.get_info(rs.camera_info.serial_number)
        usb = (
            self.device.get_info(rs.camera_info.usb_type_descriptor)
            if self.device.supports(rs.camera_info.usb_type_descriptor)
            else "?"
        )
        if usb.startswith("2"):
            log(
                f"[realsense] WARNING: {self.name} enumerated as USB {usb}; "
                "stereo at this resolution/rate needs USB 3"
            )

        self._stereo_sensor = self.device.first_depth_sensor()
        if self._stereo_sensor.supports(rs.option.emitter_enabled):
            # The IR dot projector paints a static pattern that moves with
            # the camera; cuVSLAM tracks the dots and reads zero motion.
            self._stereo_sensor.set_option(
                rs.option.emitter_enabled, 1.0 if emitter_enabled else 0.0
            )

        self._ir_profiles = [
            self._find_profile(
                self._stereo_sensor,
                rs.stream.infrared,
                index,
                rs.format.y8,
                self._fps,
            )
            for index in (1, 2)
        ]
        left = self._ir_profiles[0].as_video_stream_profile()
        right = self._ir_profiles[1].as_video_stream_profile()
        self.left_intrinsics = left.get_intrinsics()
        self.right_intrinsics = right.get_intrinsics()
        # rig (= infra1) <- infra2; RealSense rotation is column-major.
        extr = right.get_extrinsics_to(left)
        self.rig_from_right_rotation = np.array(extr.rotation).reshape(3, 3).T
        self.rig_from_right_translation = np.array(extr.translation, dtype=np.float64)

        self._color_sensor = None
        self._color_profile = None
        self.color_intrinsics = None
        if publish_rgb:
            self._color_sensor = next(
                (s for s in self.device.query_sensors() if s.is_color_sensor()), None
            )
            if self._color_sensor is None:
                log("[realsense] no color sensor; RGB publishing disabled")
            else:
                color_fps = next(
                    (f for f in _COLOR_FPS_OPTIONS if f >= rgb_fps),
                    _COLOR_FPS_OPTIONS[-1],
                )
                if color_fps != int(round(rgb_fps)):
                    log(
                        f"[realsense] rgb_fps {rgb_fps:g} unsupported; "
                        f"using {color_fps}"
                    )
                self._color_profile = self._find_profile(
                    self._color_sensor,
                    rs.stream.color,
                    0,
                    rs.format.bgr8,
                    color_fps,
                )
                self.color_intrinsics = (
                    self._color_profile.as_video_stream_profile().get_intrinsics()
                )

        self._stereo_queue = None
        self._color_queue = None
        self._last_stereo_frame_number = None
        self._warned_timestamp_domain = False

    def _find_profile(self, sensor, stream, index, fmt, fps):
        for profile in sensor.get_stream_profiles():
            if (
                profile.stream_type() == stream
                and profile.stream_index() == index
                and profile.format() == fmt
                and profile.fps() == fps
            ):
                video = profile.as_video_stream_profile()
                if video.width() == self._width and video.height() == self._height:
                    return profile
        raise RuntimeError(
            f"{self.name} has no {stream} #{index} {fmt} profile at "
            f"{self._width}x{self._height}@{fps}"
        )

    @property
    def has_color(self) -> bool:
        return self._color_profile is not None

    def start(self):
        # Shallow queues on purpose (same reasoning as the OAK sync queue):
        # when track() falls behind, every queued frame is pure added age on
        # the pose EKF2 sees.
        self._stereo_queue = rs.syncer(2)
        self._stereo_sensor.open(self._ir_profiles)
        self._stereo_sensor.start(self._stereo_queue)
        if self._color_profile is not None:
            self._color_queue = rs.frame_queue(2)
            self._color_sensor.open(self._color_profile)
            self._color_sensor.start(self._color_queue)

    def stop(self):
        for sensor in (self._stereo_sensor, self._color_sensor):
            if sensor is None:
                continue
            for action in (sensor.stop, sensor.close):
                try:
                    action()
                except Exception:
                    pass

    def poll_stereo(self) -> RsStereoGroup | None:
        frames = self._stereo_queue.poll_for_frames()
        if not frames:
            return None
        frameset = rs.composite_frame(frames)
        left = frameset.get_infrared_frame(1)
        right = frameset.get_infrared_frame(2)
        if not left or not right:
            return None
        frame_number = left.get_frame_number()
        if frame_number == self._last_stereo_frame_number:
            return None
        self._last_stereo_frame_number = frame_number

        timestamp_ms = left.get_timestamp()
        domain = left.get_frame_timestamp_domain()
        host_ns = _host_monotonic_ns(timestamp_ms, domain)
        if host_ns is None:
            # hardware_clock domain: not host-comparable. Latency then falls
            # back to "unknown" and timestamp_sample to the publish time.
            host_ns = -1
            if not self._warned_timestamp_domain:
                self._warned_timestamp_domain = True
                self._log(
                    f"[realsense] timestamp domain {domain}; capture latency "
                    "cannot be measured"
                )
        return RsStereoGroup(
            RsFrame(np.array(left.get_data(), copy=True)),
            RsFrame(np.array(right.get_data(), copy=True)),
            device_ns=int(timestamp_ms * 1e6),
            host_ns=host_ns,
        )

    def poll_color(self) -> RsFrame | None:
        if self._color_queue is None:
            return None
        frame = self._color_queue.poll_for_frame()
        if not frame:
            return None
        return RsFrame(np.array(frame.get_data(), copy=True))
