"""OAK-D PyCuVSLAM publisher.

This node runs NVIDIA cuVSLAM on the host from synchronized OAK-D stereo
frames:

  /slam/odometry  geometry_msgs/PoseStamped  rig-in-cuvslam-world
  /tf             tf2_msgs/TFMessage         cuvslam_world -> oak_camera
  /imu/data       sensor_msgs/Imu            raw OAK IMU passthrough
  /rgb/image      sensor_msgs/Image          optional CAM_A color frames
  /features/image sensor_msgs/Image          left frame with tracked feature
                                             points drawn on it (Foxglove)

The rig frame follows NVIDIA's OAK-D sample: CAM_A/RGB is the rig origin and
CAM_B/CAM_C stereo images are expressed relative to it. cuVSLAM uses OpenCV
camera coordinates: X right, Y down, Z forward.

All topic names above are parameters; the shipped config
(config/cuvslam_params.yaml) publishes CAM_A on /front/camera/image_raw so
the same stream feeds the YOLO drogue detector.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from datetime import timedelta
import math
import os
import re
import sys
import threading
import time
from typing import Any

import cv2
import numpy as np

from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TransformStamped
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_ros import TransformBroadcaster

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from . import frames
from .realsense_source import RealSenseSource

try:
    import depthai as dai

    DEPTHAI_IMPORT_ERROR = None
except ImportError as exc:
    # Optional: a RealSense-only host does not need the DepthAI stack.
    dai = None  # ty: ignore[invalid-assignment]
    DEPTHAI_IMPORT_ERROR = exc

try:
    import cuvslam as vslam

    CUVSLAM_IMPORT_ERROR = None
except ImportError as exc:
    # Optional dependency: fall back to None on hosts without the wheel.
    vslam = None  # ty: ignore[invalid-assignment]
    CUVSLAM_IMPORT_ERROR = exc

try:
    from px4_msgs.msg import VehicleAttitude, VehicleOdometry

    PX4_AVAILABLE = True
except ImportError:
    VehicleOdometry = None  # ty: ignore[invalid-assignment]
    VehicleAttitude = None  # ty: ignore[invalid-assignment]
    PX4_AVAILABLE = False


PUBLISHER_QUEUE_SIZE = 10

# uXRCE-DDS uses BEST_EFFORT + KEEP_LAST(5) for PX4 uORB topics.
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


@dataclass
class ImuSample:
    timestamp_ns: int
    linear_acceleration: np.ndarray
    angular_velocity: np.ndarray


class CuVslamPublisherNode(Node):
    def __init__(self, publish_px4: bool = False):
        node_name = (
            "oak_d_cuvslam_px4_publisher" if publish_px4 else "oak_d_cuvslam_publisher"
        )
        super().__init__(node_name)

        if vslam is None:
            self.get_logger().error(
                "Could not import cuvslam. Install NVIDIA's PyCuVSLAM wheel on "
                f"the target Jetson/Ubuntu system before running this node: {CUVSLAM_IMPORT_ERROR}"
            )
            raise RuntimeError("cuvslam Python package is not available")

        self._publish_px4_requested = publish_px4
        self._declare_params()
        self._load_params()

        self._create_publishers()

        self.bridge = CvBridge()
        self._rgb_camera_info = None
        self._left_camera_info = None
        self._right_camera_info = None

        # Persistent per-track colors so a feature keeps the same color across
        # frames, mirroring the rerun visualizer.
        self._feature_track_colors: dict[int, tuple[int, int, int]] = {}
        self._feature_color_rng = np.random.default_rng(0)

        self._pending_imu: list[ImuSample] = []
        self._last_cuvslam_timestamp_ns = None
        # Rolling (timestamp_ns, NED position) window for the PX4 velocity
        # fit and the empirical position variance; cleared on tracking loss
        # or a stream gap so neither is computed across a pose jump.
        self._px4_pose_window: deque[tuple[int, np.ndarray]] = deque(
            maxlen=self._velocity_window_frames
        )

        # Tracking-health state reported to PX4. reset_counter tells EKF2 the
        # pose stream is discontinuous (tracking loss or a long frame gap) so
        # it re-references instead of fusing the jump as motion.
        self._tracking_lost = False
        # Random start so a restarted process (vio.service restarting after a
        # camera failure) does not resume the previous process's counter:
        # EKF2 must see a change to treat the new cuVSLAM world origin as a
        # reset rather than fusing the jump as motion.
        self._reset_counter = os.urandom(1)[0]
        self._stable_frames = 0
        self._last_landmarks_3d: int | None = None
        self._last_capture_latency_ms: float | None = None
        self._warned_sample_clock = False
        self._last_world_position = None
        self._last_world_timestamp_ns = None
        self._track_stats_start = time.monotonic()
        self._track_stats = {"n": 0, "sum_ms": 0.0, "max_ms": 0.0, "slow": 0, "gaps": 0}

        # Cumulative publish counters -> measured Hz on ~/diagnostics. These
        # exist because a viewer's apparent rate is not the node's rate:
        # foxglove_bridge throttles under WiFi bandwidth pressure, so Foxglove
        # can show 10 Hz while /slam/odometry genuinely runs at 40. This is
        # counted at the publish() call itself, upstream of any transport.
        self._rate_counts = dict.fromkeys(
            ("tracked", "odom", "px4", "rgb", "features"), 0
        )
        self._rate_last_counts = dict(self._rate_counts)
        self._rate_last_time = time.monotonic()

        # Startup alignment of the cuVSLAM world frame to NED. Without it the
        # vehicle is assumed level when tracking starts, and any startup tilt
        # (uneven ground, mount angle) tilts the whole VIO frame.
        self._attitude_lock = threading.Lock()
        self._px4_tilt_samples: deque[tuple[int, float, float]] = deque(maxlen=500)
        self._world_aligned = False
        self._align_wait_start: float | None = None
        self._alignment_desc = "pending"
        self._attitude_subscription = None
        if self._align_with_px4_attitude:
            if self._publish_px4_requested and VehicleAttitude is not None:
                self._attitude_subscription = self.create_subscription(
                    VehicleAttitude,
                    self._px4_attitude_topic,
                    self._on_px4_attitude,
                    PX4_QOS,
                )
            else:
                self.get_logger().warn(
                    "align_with_px4_attitude needs the PX4 node and px4_msgs; "
                    "assuming the vehicle is level at startup"
                )

        self._stop = threading.Event()
        # Set when the camera pipeline dies. The pipeline runs in a daemon
        # thread, so without this the thread exits and the main thread keeps
        # spinning happily: the node stays "active" under systemd, keeps its
        # publishers registered, and publishes nothing. A camera that failed
        # to enumerate at boot then looks identical to a healthy one, and the
        # first sign of trouble is EKF2 refusing to arm for want of a position
        # estimate. Exiting non-zero instead lets Restart=on-failure retry
        # until the camera is actually there.
        self.pipeline_failed = False
        self._worker = threading.Thread(target=self._pipeline_loop, daemon=True)
        self._worker.start()

        mode = "stereo+IMU" if self._enable_imu_fusion else "stereo"
        backend = "RealSense" if self._camera_type == "realsense" else "OAK-D DepthAI"
        self.get_logger().info(
            f"{node_name} started; opening {backend} pipeline for cuVSLAM ({mode})"
        )

    def _create_publishers(self):
        """Create every ROS publisher; optional ones stay None when disabled."""
        self.odometry_publisher = self.create_publisher(
            PoseStamped, self._odom_topic, PUBLISHER_QUEUE_SIZE
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        # Measured rates, published at 1 Hz on ~/diagnostics so they stay
        # readable in Foxglove even when the bridge is dropping the 40 Hz
        # pose stream (view it with the Diagnostics panel).
        self.diagnostics_publisher = self.create_publisher(
            DiagnosticArray, "~/diagnostics", PUBLISHER_QUEUE_SIZE
        )
        self.create_timer(1.0, self._publish_diagnostics)

        self.imu_publisher = None
        if self._publish_imu:
            self.imu_publisher = self.create_publisher(
                Imu, self._imu_topic, PUBLISHER_QUEUE_SIZE
            )

        self.rgb_publisher = None
        self.rgb_camera_info_publisher = None
        if self._publish_rgb:
            self.rgb_publisher = self.create_publisher(
                Image, self._rgb_topic, PUBLISHER_QUEUE_SIZE
            )
            self.rgb_camera_info_publisher = self.create_publisher(
                CameraInfo, self._rgb_camera_info_topic, PUBLISHER_QUEUE_SIZE
            )

        self.left_image_publisher = None
        self.right_image_publisher = None
        self.left_camera_info_publisher = None
        self.right_camera_info_publisher = None
        if self._publish_stereo_images:
            self.left_image_publisher = self.create_publisher(
                Image, self._left_image_topic, PUBLISHER_QUEUE_SIZE
            )
            self.right_image_publisher = self.create_publisher(
                Image, self._right_image_topic, PUBLISHER_QUEUE_SIZE
            )
            self.left_camera_info_publisher = self.create_publisher(
                CameraInfo, self._left_camera_info_topic, PUBLISHER_QUEUE_SIZE
            )
            self.right_camera_info_publisher = self.create_publisher(
                CameraInfo, self._right_camera_info_topic, PUBLISHER_QUEUE_SIZE
            )

        self.features_image_publisher = None
        self.features_camera_info_publisher = None
        if self._publish_features:
            self.features_image_publisher = self.create_publisher(
                Image, self._features_image_topic, PUBLISHER_QUEUE_SIZE
            )
            self.features_camera_info_publisher = self.create_publisher(
                CameraInfo, self._features_camera_info_topic, PUBLISHER_QUEUE_SIZE
            )

        if self._publish_px4_requested and PX4_AVAILABLE:
            self.px4_publisher = self.create_publisher(
                VehicleOdometry, self._px4_topic, PX4_QOS
            )
            self.get_logger().info(
                f"PX4 VehicleOdometry publisher enabled on {self._px4_topic}"
            )
        elif self._publish_px4_requested:
            self.px4_publisher = None
            self.get_logger().warn(
                "px4_msgs not importable; /fmu/in/vehicle_visual_odometry disabled"
            )
        else:
            self.px4_publisher = None

    # ---------- parameters ----------

    def _declare_params(self):
        # -- camera backend --
        # "oak" drives an OAK-D over DepthAI; "realsense" drives an Intel
        # D400-series (D435i) over pyrealsense2. One at a time: both claim
        # their device exclusively, and cuVSLAM gets a single stereo rig.
        self.declare_parameter("camera_type", "oak")

        # -- device & streams --
        # Which physical camera to open: a DepthAI deviceId (MXID) for "oak",
        # a librealsense serial number for "realsense". Empty means first
        # available — unsafe when a second camera is also plugged in.
        self.declare_parameter("device_id", "")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("camera_fps", 30.0)
        self.declare_parameter("rgb_fps", 30.0)
        self.declare_parameter("sync_threshold_ms", -1.0)
        self.declare_parameter("warmup_frames", 30)

        # -- optional output streams --
        self.declare_parameter("publish_rgb", True)
        self.declare_parameter("publish_stereo_images", False)
        self.declare_parameter("publish_features", True)
        self.declare_parameter("feature_point_radius", 3)
        # Cap the feature-overlay rate: the overlay costs a colorspace
        # convert + draw + 768 KB publish per frame, in the same thread as
        # track(). 10 Hz is plenty for a debug view.
        self.declare_parameter("features_max_fps", 10.0)
        self.declare_parameter("publish_imu", True)
        self.declare_parameter("enable_imu_fusion", False)
        self.declare_parameter("imu_rate_hz", 200)

        # -- cuVSLAM engine --
        self.declare_parameter("rectified_stereo_camera", False)
        self.declare_parameter("use_gpu", True)
        self.declare_parameter("async_sba", False)
        self.declare_parameter("enable_final_landmarks_export", False)
        self.declare_parameter("enable_observations_export", False)
        self.declare_parameter("verbosity", 2)
        # cuVSLAM troubleshooting knobs (see cuVSLAM TROUBLESHOOTING.md).
        # debug_dump_directory makes cuVSLAM write an EDEX scene file + TGA
        # images so a failing run can be replayed offline with NVIDIA's
        # tracker/result_visualizer tools (including shuttle-mode
        # forward/backward consistency checks). Empty disables the dump.
        self.declare_parameter("debug_dump_directory", "")
        self.declare_parameter("use_denoising", False)
        self.declare_parameter("use_motion_model", True)
        # cuVSLAM treats a frame-to-frame timestamp delta above this as a
        # broken stream. The library default (1.0 s) invites it to LK-track
        # across the huge appearance change after a stall; Isaac ROS sets
        # ~one frame period. <= 0 selects 3 frame intervals from camera_fps.
        self.declare_parameter("max_frame_delta_s", -1.0)
        # Multicamera engine trade-off: "moderate", "performance", or
        # "precision". Empty keeps the PyCuVSLAM default (Precision in 16.0;
        # Isaac ROS ships Performance) — drop down if track() times grow.
        self.declare_parameter("multicam_mode", "")
        # NVIDIA's IMU-extrinsics check (cuVSLAM TROUBLESHOOTING.md step 9):
        # disables visual tracking and locks translation so the reported
        # rotation comes from the IMU alone; physically rotate the rig and
        # compare. Requires enable_imu_fusion. Bench-only — never fly.
        self.declare_parameter("debug_imu_mode", False)

        self.declare_parameter("left_border_mask", [0, 0, 0, 0])
        self.declare_parameter("right_border_mask", [0, 0, 0, 0])

        # -- RealSense-only knobs (ignored when camera_type is "oak") --
        # The D435i projector is bolted to the camera body, so its dot pattern
        # is static in the image while the scene moves: feature tracks latch
        # onto the dots and the pose stops responding to motion. Off is the
        # only correct setting for odometry.
        self.declare_parameter("realsense_emitter_enabled", False)
        # No stereo frame for this long (after streaming started) is treated
        # as a dead camera: the pipeline exits and vio.service restarts it.
        self.declare_parameter("stream_timeout_s", 5.0)
        self.declare_parameter("realsense_laser_power", -1.0)
        # Auto exposure is right for odometry, but the default ceiling
        # (~165 ms) smears features on a moving airframe. <= 0 leaves the
        # firmware default alone.
        self.declare_parameter("realsense_auto_exposure_limit_us", 8000.0)
        # The color stream runs at its own resolution: on USB2 the IR pair and
        # the color stream share ~35 MB/s, so RGB usually wants to be smaller
        # and slower than the stereo pair. 0 reuses width/height.
        self.declare_parameter("rgb_width", 0)
        self.declare_parameter("rgb_height", 0)

        # -- frame ids & topic names --
        self.declare_parameter("world_frame_id", "cuvslam_world")
        self.declare_parameter("rig_frame_id", "oak_camera")
        self.declare_parameter("left_frame_id", "oak_left_camera")
        self.declare_parameter("right_frame_id", "oak_right_camera")
        self.declare_parameter("imu_frame_id", "oak_imu")

        self.declare_parameter("odom_topic", "/slam/odometry")
        self.declare_parameter("imu_topic", "/imu/data")
        self.declare_parameter("rgb_topic", "/rgb/image")
        self.declare_parameter("rgb_camera_info_topic", "/rgb/camera_info")
        self.declare_parameter("left_image_topic", "/left/image")
        self.declare_parameter("right_image_topic", "/right/image")
        self.declare_parameter("left_camera_info_topic", "/left/camera_info")
        self.declare_parameter("right_camera_info_topic", "/right/camera_info")
        self.declare_parameter("features_image_topic", "/features/image")
        self.declare_parameter("features_camera_info_topic", "/features/camera_info")
        self.declare_parameter("px4_topic", "/fmu/in/vehicle_visual_odometry")

        # -- PX4 output: mounting, frames, covariance --
        self.declare_parameter("init_yaw_offset_deg", 0.0)
        # Align the VIO frame's gravity axis with the flight controller's
        # attitude at the first tracked frame: roll/pitch come from PX4's EKF2
        # (averaged over px4_attitude_window_s), heading stays
        # init_yaw_offset_deg so vision keeps defining yaw. Tracking waits up to
        # px4_attitude_wait_s for attitude, then falls back to assuming level.
        self.declare_parameter("align_with_px4_attitude", True)
        self.declare_parameter("px4_attitude_topic", "/fmu/out/vehicle_attitude")
        self.declare_parameter("px4_attitude_wait_s", 10.0)
        self.declare_parameter("px4_attitude_window_s", 1.0)
        # How the camera is bolted to the airframe: "forward", "down" (nadir),
        # or "down<degrees>" (angle of depression of the boresight below
        # body-horizontal, e.g. "down30"). Resolved in _preset_r_body_cam.
        self.declare_parameter("camera_mounting", "forward")
        self.declare_parameter("t_body_cam", [0.0, 0.0, 0.0])
        # Optional 3x3 (row-major, 9 values) camera-optical -> body FRD override.
        # Declared with dynamic typing and an empty default so it is always
        # initialized: a bare DOUBLE_ARRAY with a YAML "[]" cannot infer its
        # type and would stay uninitialized, which breaks the get_parameters
        # service used by Foxglove/rqt.
        self.declare_parameter(
            "R_body_cam_override", [], ParameterDescriptor(dynamic_typing=True)
        )
        # position/orientation variances act as floors: when
        # use_cuvslam_covariance is true the per-sample tracker covariance is
        # used wherever it exceeds these values, so degraded tracking is
        # reported to EKF2 instead of a constant (over-)confidence.
        self.declare_parameter("position_variance", [0.01, 0.01, 0.02])
        self.declare_parameter("orientation_variance", [0.01, 0.01, 0.02])
        self.declare_parameter("velocity_variance", [0.1, 0.1, 0.1])
        self.declare_parameter("use_cuvslam_covariance", True)
        # PX4 velocity is the least-squares slope of the last
        # velocity_window_frames NED positions (Isaac ROS pose-cache style)
        # instead of a two-frame difference: at 30 Hz a two-frame diff turns
        # ~5 mm pose noise into ~0.3 m/s velocity noise, which is exactly
        # the signal a position-hold controller damps with. The residual
        # scatter about the same fit is an empirical position variance that,
        # unlike cuVSLAM's covariance, actually grows when tracking degrades;
        # use_empirical_covariance reports it to EKF2 above the floors.
        self.declare_parameter("velocity_window_frames", 10)
        self.declare_parameter("use_empirical_covariance", True)

        # -- PX4 output: tracking-health gates & instrumentation --
        # Instrumentation/health thresholds: warn when a single track() call
        # blocks longer than slow_track_warn_ms, and treat a stereo-frame gap
        # longer than velocity_reset_gap_s as a stream discontinuity (skip
        # velocity differentiation across it and bump reset_counter).
        self.declare_parameter("slow_track_warn_ms", 60.0)
        self.declare_parameter("velocity_reset_gap_s", 0.5)

        # Sanity gate on the tracker output: frame-to-frame motion faster than
        # this is treated as tracking loss (mistracking or inertial-mode
        # dead-reckoning runaway) and withheld from PX4 until the pose
        # stabilizes again, at which point reset_counter is bumped. The
        # tracker's own covariance cannot be relied on for this: it stayed at
        # its nominal value through a 10 m/s divergence. Set above the
        # vehicle's real flight envelope.
        self.declare_parameter("max_vio_speed_mps", 4.0)
        # After a tracking loss, this many consecutive sane frames are
        # required before publishing to PX4 resumes. Prevents thrashing
        # between lost/re-acquired when the tracker alternates garbage and
        # plausible poses frame-to-frame.
        self.declare_parameter("reacquire_stable_frames", 6)
        # Scene-quality gate: a pose constrained by fewer triangulated 3D
        # landmarks than this is withheld from PX4 and treated as tracking
        # loss. Covered/dark lenses still yield hundreds of 2D "tracks" on
        # noise with landmarks3d=0, and runs of them are self-consistent
        # enough to pass both the speed gate and the reacquire hysteresis
        # (2026-07-13 bench cover test: 163 m teleports reached PX4 that
        # way). Healthy scenes on this rig run 24-110 landmarks.
        self.declare_parameter("min_landmarks_3d", 10)
        # Landmark-count variance scaling. The cuVSLAM covariance and the
        # empirical window scatter both react to pose noise that has ALREADY
        # happened; the triangulated-landmark count drops first, while the
        # pose still looks self-consistent. Inflating the reported variance by
        # (100 / quality)^2 -- quality being the same landmark-scaled figure
        # sent in VehicleOdometry.quality -- de-weights vision in EKF2 as the
        # scene thins out, instead of holding nominal confidence right up to
        # the min_landmarks_3d cliff where the pose is withheld entirely.
        # Squared because variance is in m^2: a 2x-worse-constrained pose is
        # 4x the variance. Scale is 1.0 at quality 100 (>=50 landmarks) and
        # clamps at quality_variance_max_scale so a single bad frame cannot
        # push vision to effectively-infinite variance.
        self.declare_parameter("quality_variance_scaling", True)
        self.declare_parameter("quality_variance_max_scale", 25.0)

        # -- IMU fusion (only used when enable_imu_fusion is true) --
        # Defaults are placeholders
        # for development; tune them from the target IMU datasheet/calibration.
        self.declare_parameter("imu_gyro_noise_density", 0.001)
        self.declare_parameter("imu_gyro_random_walk", 0.00001)
        self.declare_parameter("imu_accel_noise_density", 0.02)
        self.declare_parameter("imu_accel_random_walk", 0.0001)
        self.declare_parameter("imu_frequency_hz", 200.0)
        # Where the IMU->rig (CAM_A) extrinsics come from: "calibration" reads
        # them from the device EEPROM (with the parameters below as fallback),
        # "params" always uses rig_from_imu_translation/rotation_xyzw. The
        # identity default is a placeholder, not a usable OAK-D value: the OAK
        # IMU axes are permuted relative to the camera optical frame, so IMU
        # fusion is refused rather than run with the placeholder.
        self.declare_parameter("imu_extrinsics_source", "calibration")
        self.declare_parameter("rig_from_imu_translation", [0.0, 0.0, 0.0])
        self.declare_parameter("rig_from_imu_rotation_xyzw", [0.0, 0.0, 0.0, 1.0])

    def _load_params(self):
        self._camera_type = (
            str(self.get_parameter("camera_type").value).strip().lower()
        )
        if self._camera_type not in ("oak", "realsense"):
            self.get_logger().warn(
                f"Unknown camera_type '{self._camera_type}'; expected 'oak' or "
                "'realsense'. Falling back to 'oak'."
            )
            self._camera_type = "oak"
        self._width = int(self.get_parameter("width").value)
        self._height = int(self.get_parameter("height").value)
        self._camera_fps = float(self.get_parameter("camera_fps").value)
        self._rgb_fps = float(self.get_parameter("rgb_fps").value)
        sync_threshold_ms = float(self.get_parameter("sync_threshold_ms").value)
        if sync_threshold_ms < 0.0:
            sync_threshold_ms = 500.0 / max(self._camera_fps, 1.0)
        self._sync_threshold = timedelta(milliseconds=sync_threshold_ms)
        self._warmup_frames = int(self.get_parameter("warmup_frames").value)

        self._publish_rgb = bool(self.get_parameter("publish_rgb").value)
        self._publish_stereo_images = bool(
            self.get_parameter("publish_stereo_images").value
        )
        self._publish_features = bool(self.get_parameter("publish_features").value)
        self._feature_point_radius = max(
            1, int(self.get_parameter("feature_point_radius").value)
        )
        self._features_min_period_ns = int(
            1e9 / max(float(self.get_parameter("features_max_fps").value), 0.1)
        )
        self._last_features_pub_ns = 0
        self._publish_imu = bool(self.get_parameter("publish_imu").value)
        self._enable_imu_fusion = bool(self.get_parameter("enable_imu_fusion").value)
        self._imu_rate_hz = int(self.get_parameter("imu_rate_hz").value)

        self._rectified_stereo_camera = bool(
            self.get_parameter("rectified_stereo_camera").value
        )
        self._use_gpu = bool(self.get_parameter("use_gpu").value)
        self._async_sba = bool(self.get_parameter("async_sba").value)
        self._enable_final_landmarks_export = bool(
            self.get_parameter("enable_final_landmarks_export").value
        )
        self._enable_observations_export = bool(
            self.get_parameter("enable_observations_export").value
        )
        self._verbosity = int(self.get_parameter("verbosity").value)
        self._debug_dump_directory = str(
            self.get_parameter("debug_dump_directory").value
        ).strip()
        self._use_denoising = bool(self.get_parameter("use_denoising").value)
        self._use_motion_model = bool(self.get_parameter("use_motion_model").value)
        self._max_frame_delta_s = float(
            self.get_parameter("max_frame_delta_s").value
        )
        if self._max_frame_delta_s <= 0.0:
            self._max_frame_delta_s = 3.0 / max(self._camera_fps, 1.0)
        self._multicam_mode = (
            str(self.get_parameter("multicam_mode").value).strip().lower()
        )
        self._debug_imu_mode = bool(self.get_parameter("debug_imu_mode").value)

        self._left_border_mask = self._list_param("left_border_mask", 4, int)
        self._right_border_mask = self._list_param("right_border_mask", 4, int)

        self._rs_emitter_enabled = bool(
            self.get_parameter("realsense_emitter_enabled").value
        )
        self._rs_laser_power = float(self.get_parameter("realsense_laser_power").value)
        self._rs_auto_exposure_limit_us = float(
            self.get_parameter("realsense_auto_exposure_limit_us").value
        )
        self._rgb_width = int(self.get_parameter("rgb_width").value)
        self._rgb_height = int(self.get_parameter("rgb_height").value)

        self._world_frame_id = str(self.get_parameter("world_frame_id").value)
        self._rig_frame_id = str(self.get_parameter("rig_frame_id").value)
        self._left_frame_id = str(self.get_parameter("left_frame_id").value)
        self._right_frame_id = str(self.get_parameter("right_frame_id").value)
        self._imu_frame_id = str(self.get_parameter("imu_frame_id").value)

        self._odom_topic = str(self.get_parameter("odom_topic").value)
        self._imu_topic = str(self.get_parameter("imu_topic").value)
        self._rgb_topic = str(self.get_parameter("rgb_topic").value)
        self._rgb_camera_info_topic = str(
            self.get_parameter("rgb_camera_info_topic").value
        )
        self._left_image_topic = str(self.get_parameter("left_image_topic").value)
        self._right_image_topic = str(self.get_parameter("right_image_topic").value)
        self._left_camera_info_topic = str(
            self.get_parameter("left_camera_info_topic").value
        )
        self._right_camera_info_topic = str(
            self.get_parameter("right_camera_info_topic").value
        )
        self._features_image_topic = str(
            self.get_parameter("features_image_topic").value
        )
        self._features_camera_info_topic = str(
            self.get_parameter("features_camera_info_topic").value
        )
        self._px4_topic = str(self.get_parameter("px4_topic").value)
        self._stream_timeout_s = float(self.get_parameter("stream_timeout_s").value)
        self._align_with_px4_attitude = bool(
            self.get_parameter("align_with_px4_attitude").value
        )
        self._px4_attitude_topic = str(
            self.get_parameter("px4_attitude_topic").value
        )
        self._px4_attitude_wait_s = float(
            self.get_parameter("px4_attitude_wait_s").value
        )
        self._px4_attitude_window_s = float(
            self.get_parameter("px4_attitude_window_s").value
        )

        self._t_body_cam = np.array(
            self._list_param("t_body_cam", 3, float), dtype=np.float64
        )

        # The camera mounting (optical -> body FRD) must be resolved before the
        # world->NED rotation, because cuVSLAM's world frame starts aligned with
        # the camera and the two rotations have to describe the same mounting.
        try:
            override_value = self.get_parameter("R_body_cam_override").value
            override = list(override_value) if override_value else []
        except ParameterUninitializedException:
            override = []
        if len(override) == 9:
            self._R_body_cam = np.array(override, dtype=np.float64).reshape(3, 3)
        else:
            self._R_body_cam = self._preset_r_body_cam()

        yaw_deg = float(self.get_parameter("init_yaw_offset_deg").value)
        self._init_yaw_rad = math.radians(yaw_deg)
        # Level-startup assumption; replaced at the first tracked frame by
        # the PX4 roll/pitch when align_with_px4_attitude is on.
        self._R_ned_world = frames.r_ned_from_cuvslam_world(
            self._init_yaw_rad, self._R_body_cam
        )

        self._pos_var = np.array(
            self._list_param("position_variance", 3, float), dtype=np.float32
        )
        self._ori_var = np.array(
            self._list_param("orientation_variance", 3, float), dtype=np.float32
        )
        self._vel_var = np.array(
            self._list_param("velocity_variance", 3, float), dtype=np.float32
        )
        self._use_cuvslam_covariance = bool(
            self.get_parameter("use_cuvslam_covariance").value
        )
        self._velocity_window_frames = max(
            2, int(self.get_parameter("velocity_window_frames").value)
        )
        self._use_empirical_covariance = bool(
            self.get_parameter("use_empirical_covariance").value
        )
        self._slow_track_warn_ms = float(self.get_parameter("slow_track_warn_ms").value)
        self._velocity_reset_gap_s = float(
            self.get_parameter("velocity_reset_gap_s").value
        )
        self._max_vio_speed_mps = float(self.get_parameter("max_vio_speed_mps").value)
        self._reacquire_stable_frames = int(
            self.get_parameter("reacquire_stable_frames").value
        )
        self._min_landmarks_3d = int(self.get_parameter("min_landmarks_3d").value)
        self._quality_variance_scaling = bool(
            self.get_parameter("quality_variance_scaling").value
        )
        self._quality_variance_max_scale = max(
            1.0, float(self.get_parameter("quality_variance_max_scale").value)
        )
        self._imu_extrinsics_source = (
            str(self.get_parameter("imu_extrinsics_source").value).strip().lower()
        )

    def _list_param(self, name: str, expected_len: int, item_type):
        value = list(self.get_parameter(name).value)
        if len(value) != expected_len:
            self.get_logger().warn(
                f"{name} must have {expected_len} elements; using zeros"
            )
            return [item_type(0.0)] * expected_len
        return [item_type(v) for v in value]

    def _preset_r_body_cam(self) -> np.ndarray:
        """Camera-optical -> body FRD rotation from the `camera_mounting` preset.

        Overridden by `R_body_cam_override` when a 9-element matrix is given.
        """
        mounting = str(self.get_parameter("camera_mounting").value).strip().lower()
        presets = {
            "forward": frames.R_BODY_FROM_CAM_OPTICAL,
            "down": frames.R_BODY_FROM_CAM_OPTICAL_DOWN,
        }
        preset = presets.get(mounting)
        if preset is None and re.fullmatch(r"down(\d+(?:\.\d+)?)", mounting):
            depression_deg = float(mounting[len("down"):])
            if 0.0 <= depression_deg <= 90.0:
                preset = frames.r_body_from_cam_depression(
                    math.radians(depression_deg)
                )
        if preset is None:
            self.get_logger().warn(
                f"Unknown camera_mounting '{mounting}'; expected 'forward', "
                "'down', or 'down<degrees>' (angle of depression, 0-90, e.g. "
                "'down30'). Falling back to 'forward'."
            )
            preset = frames.R_BODY_FROM_CAM_OPTICAL
        else:
            self.get_logger().info(f"Using '{mounting}' camera mounting")
        return preset.copy()

    # ---------- camera + cuVSLAM pipeline ----------

    def _pipeline_loop(self):
        """Run the camera backend selected by `camera_type` on the worker."""
        if self._camera_type == "realsense":
            self._realsense_pipeline_loop()
        else:
            self._oak_pipeline_loop()

    def _warm_up_gpu(self):
        try:
            # Pay the CUDA/cusolver init cost before frames start streaming
            # instead of inside the first track() call, where it shows up as a
            # slow track with frames dropping behind it.
            vslam.warm_up_gpu()
        except Exception as exc:
            # Non-fatal here: if CUDA is truly broken, Tracker() below fails
            # with a clearer error.
            print(f"[cuvslam] warm_up_gpu failed: {exc!r}", flush=True)

    # ---------- RealSense (D400-series) ----------

    def _realsense_pipeline_loop(self):
        source = None
        try:
            self._warm_up_gpu()
            source = RealSenseSource(
                serial=str(self.get_parameter("device_id").value or ""),
                width=self._width,
                height=self._height,
                camera_fps=self._camera_fps,
                rgb_fps=self._rgb_fps,
                rgb_width=self._rgb_width,
                rgb_height=self._rgb_height,
                enable_rgb=self._publish_rgb,
                emitter_enabled=self._rs_emitter_enabled,
                laser_power=self._rs_laser_power,
                auto_exposure_limit_us=self._rs_auto_exposure_limit_us,
                logger=self.get_logger(),
            )
            source.open()

            # The D435i's IMU is a separate HID device that does not enumerate
            # on every kernel. Rather than start a tracker in Inertial mode
            # that will never receive a measurement, degrade to stereo-only.
            if not source.has_imu and (self._publish_imu or self._enable_imu_fusion):
                self._publish_imu = False
                self._enable_imu_fusion = False

            if source.rectified and not self._rectified_stereo_camera:
                self.get_logger().warn(
                    "The RealSense infrared pair is rectified in hardware but "
                    "rectified_stereo_camera is false; set it true to let "
                    "cuVSLAM skip its own rectification"
                )

            print("[cuvslam] creating cuVSLAM tracker", flush=True)
            tracker = self._create_tracker(
                source.vslam_cameras(self._left_border_mask, self._right_border_mask)
            )

            self._camera_info_from_realsense(source)
            self._warmup(source)

            n_stereo = 0
            n_rgb = 0
            last_frame = time.monotonic()
            while not self._stop.is_set():
                message_group = source.tryGet()
                if message_group is not None:
                    last_frame = time.monotonic()
                    self._handle_stereo_group(tracker, message_group)
                    n_stereo += 1
                else:
                    self._check_stream(last_frame)

                rgb_frame = source.poll_rgb()
                if rgb_frame is not None:
                    self._publish_rgb_frame(rgb_frame)
                    n_rgb += 1

                # Only on a pass that received a frame: otherwise the idle
                # 1 ms passes re-print the same count until the next frame.
                total = n_stereo + n_rgb
                got_frame = message_group is not None or rgb_frame is not None
                if got_frame and total > 0 and total % 300 == 0:
                    print(
                        f"[cuvslam] counts: stereo={n_stereo} rgb={n_rgb}",
                        flush=True,
                    )

                time.sleep(0.001)
        except Exception as exc:
            print(f"[cuvslam] pipeline EXCEPTION: {exc!r}", flush=True)
            self.get_logger().error(f"cuVSLAM RealSense pipeline failed: {exc}")
            self.pipeline_failed = True
            # Wake the main thread out of rclpy.spin() so the process can exit
            # non-zero rather than idling as a publisher of nothing.
            rclpy.try_shutdown()
        finally:
            if source is not None:
                source.close()

    def _camera_info_from_realsense(self, source):
        self._left_camera_info = self._realsense_camera_info(
            source, "left", self._left_frame_id
        )
        self._right_camera_info = self._realsense_camera_info(
            source, "right", self._right_frame_id
        )
        self._rgb_camera_info = self._realsense_camera_info(
            source, "color", self._rig_frame_id
        )

    def _realsense_camera_info(self, source, which: str, frame_id: str):
        values = source.camera_info_values(which)
        if values is None:
            return None
        width, height, k, d, model = values
        msg = CameraInfo()
        msg.width = width
        msg.height = height
        msg.header.frame_id = frame_id
        msg.distortion_model = model
        msg.d = d
        msg.k = k
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [k[0], k[1], k[2], 0.0, k[3], k[4], k[5], 0.0, k[6], k[7], k[8], 0.0]
        return msg

    # ---------- OAK-D (DepthAI) ----------

    def _oak_pipeline_loop(self):
        device = None
        try:
            if dai is None:
                raise RuntimeError(
                    "camera_type is 'oak' but depthai is not installed: "
                    f"{DEPTHAI_IMPORT_ERROR}"
                )
            self._warm_up_gpu()
            device_id = str(self.get_parameter("device_id").value or "")
            if device_id:
                print(f"[cuvslam] opening OAK-D device {device_id}", flush=True)
                device = dai.Device(dai.DeviceInfo(device_id))
            else:
                print("[cuvslam] opening first available OAK-D device", flush=True)
                device = dai.Device()
            print(
                f"[cuvslam] opened {device.getDeviceName()} "
                f"(id {device.getDeviceId()})",
                flush=True,
            )
            calibration = device.readCalibration()

            print("[cuvslam] creating cuVSLAM tracker", flush=True)
            tracker = self._create_tracker(
                self._oak_vslam_cameras(calibration),
                imu_calibration=(
                    self._create_vslam_imu(calibration)
                    if self._enable_imu_fusion
                    else None
                ),
            )

            print("[cuvslam] creating DepthAI pipeline", flush=True)
            with dai.Pipeline(device) as pipeline:
                left, right = self._create_stereo_cameras(pipeline)
                sync_q = self._create_stereo_sync_queue(pipeline, left, right)
                rgb_q = self._create_rgb_queue(pipeline)
                imu_q = self._create_imu_queue(pipeline)

                print("[cuvslam] starting DepthAI pipeline", flush=True)
                pipeline.start()
                print("[cuvslam] pipeline running", flush=True)

                self._camera_info_from_calibration(calibration)
                self._warmup(sync_q)

                n_stereo = 0
                n_rgb = 0
                while pipeline.isRunning() and not self._stop.is_set():
                    self._drain_imu_queue(imu_q)

                    message_group = sync_q.tryGet()
                    if message_group is not None:
                        self._handle_stereo_group(tracker, message_group)
                        n_stereo += 1

                    if rgb_q is not None:
                        rgb_frame = rgb_q.tryGet()
                        if rgb_frame is not None:
                            self._publish_rgb_frame(rgb_frame)
                            n_rgb += 1

                    total = n_stereo + n_rgb
                    if total > 0 and total % 300 == 0:
                        print(
                            f"[cuvslam] counts: stereo={n_stereo} rgb={n_rgb}",
                            flush=True,
                        )

                    time.sleep(0.001)
        except Exception as exc:
            print(f"[cuvslam] pipeline EXCEPTION: {exc!r}", flush=True)
            self.get_logger().error(f"cuVSLAM pipeline failed: {exc}")
            self.pipeline_failed = True
            # Wake the main thread out of rclpy.spin() so the process can exit
            # non-zero rather than idling as a publisher of nothing.
            rclpy.try_shutdown()
        finally:
            if device is not None:
                try:
                    device.close()
                except Exception:
                    pass

    def _create_stereo_cameras(self, pipeline):
        print("[cuvslam] creating CAM_B (left mono)", flush=True)
        left = pipeline.create(dai.node.Camera).build(
            dai.CameraBoardSocket.CAM_B, sensorFps=self._camera_fps
        )
        print("[cuvslam] creating CAM_C (right mono)", flush=True)
        right = pipeline.create(dai.node.Camera).build(
            dai.CameraBoardSocket.CAM_C, sensorFps=self._camera_fps
        )
        return left, right

    def _create_stereo_sync_queue(self, pipeline, left, right):
        sync = pipeline.create(dai.node.Sync)
        sync.setSyncThreshold(self._sync_threshold)

        print("[cuvslam] linking left/right mono cameras to Sync", flush=True)
        left.requestOutput(
            (self._width, self._height), type=dai.ImgFrame.Type.GRAY8
        ).link(sync.inputs["left"])
        right.requestOutput(
            (self._width, self._height), type=dai.ImgFrame.Type.GRAY8
        ).link(sync.inputs["right"])

        # Shallow queue on purpose. This is non-blocking, so whenever track()
        # is slower than the camera the queue sits FULL and every extra slot
        # is pure added age on the pose EKF2 finally sees (4 slots at 30 fps =
        # 133 ms of it). Keeping 2 bounds that at one frame period of slack
        # while still absorbing a single late frame.
        return sync.out.createOutputQueue(maxSize=2, blocking=False)

    def _create_rgb_queue(self, pipeline):
        if not self._publish_rgb:
            return None

        print(f"[cuvslam] creating CAM_A (color) at {self._rgb_fps}fps", flush=True)
        color = pipeline.create(dai.node.Camera).build(
            dai.CameraBoardSocket.CAM_A, sensorFps=self._rgb_fps
        )
        return color.requestOutput((self._width, self._height)).createOutputQueue(
            maxSize=4, blocking=False
        )

    def _create_imu_queue(self, pipeline):
        if not (self._publish_imu or self._enable_imu_fusion):
            return None

        print("[cuvslam] creating IMU", flush=True)
        imu = pipeline.create(dai.node.IMU)
        imu.enableIMUSensor(
            [dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW],
            self._imu_rate_hz,
        )
        imu.setBatchReportThreshold(1)
        imu.setMaxBatchReports(10)
        # The queue must ride out the longest track() stall without dropping
        # samples: at 200 Hz a 30-deep queue holds only ~0.15 s, and losing
        # IMU coverage during a stall is exactly what sends cuVSLAM's
        # inertial mode into dead-reckoning divergence. 600 packets ≈ 3 s.
        return imu.out.createOutputQueue(maxSize=600, blocking=False)

    def _oak_vslam_cameras(self, calibration) -> list:
        """The OAK-D stereo rig, with CAM_A (color) as the rig origin."""
        return [
            self._create_vslam_camera(
                calibration,
                dai.CameraBoardSocket.CAM_B,
                dai.CameraBoardSocket.CAM_A,
                self._left_border_mask,
            ),
            self._create_vslam_camera(
                calibration,
                dai.CameraBoardSocket.CAM_C,
                dai.CameraBoardSocket.CAM_A,
                self._right_border_mask,
            ),
        ]

    def _create_tracker(self, cameras: list, imu_calibration=None):
        """Build the cuVSLAM tracker from a backend-supplied camera rig.

        `cameras` and `imu_calibration` are the only camera-specific inputs,
        so every engine setting below is shared by the OAK-D and RealSense
        backends.
        """
        rig = vslam.Rig(cameras)
        if self._enable_imu_fusion:
            if imu_calibration is None:
                self.get_logger().error(
                    "IMU fusion requested but no usable rig_from_imu extrinsics "
                    "(device calibration invalid and rig_from_imu_* parameters "
                    "are the identity placeholder); falling back to stereo-only "
                    "odometry"
                )
                self._enable_imu_fusion = False
            else:
                rig.imus = [imu_calibration]

        odometry_mode = (
            vslam.Tracker.OdometryMode.Inertial
            if self._enable_imu_fusion
            else vslam.Tracker.OdometryMode.Multicamera
        )
        if self._debug_imu_mode and not self._enable_imu_fusion:
            self.get_logger().error(
                "debug_imu_mode requires enable_imu_fusion with valid IMU "
                "extrinsics; ignoring it"
            )
            self._debug_imu_mode = False
        if self._debug_imu_mode:
            self.get_logger().warn(
                "cuVSLAM debug_imu_mode: visual tracking disabled, translation "
                "locked, rotation from the IMU alone — bench verification only, "
                "never fly with this on"
            )
        # Feature-point visualization needs the tracker to export observations.
        export_observations = self._enable_observations_export or self._publish_features
        odom_config = vslam.Tracker.OdometryConfig(
            async_sba=self._async_sba,
            odometry_mode=odometry_mode,
            enable_final_landmarks_export=self._enable_final_landmarks_export,
            enable_observations_export=export_observations,
            rectified_stereo_camera=self._rectified_stereo_camera,
            use_gpu=self._use_gpu,
            use_denoising=self._use_denoising,
            use_motion_model=self._use_motion_model,
            max_frame_delta_s=self._max_frame_delta_s,
            debug_dump_directory=self._debug_dump_directory,
            debug_imu_mode=self._debug_imu_mode,
        )
        multicam_mode = self._resolve_multicam_mode()
        if multicam_mode is not None:
            odom_config.multicam_mode = multicam_mode
        if self._debug_dump_directory:
            self.get_logger().warn(
                "cuVSLAM EDEX debug dump enabled -> "
                f"{self._debug_dump_directory} (writes TGA images continuously; "
                "disable for normal flights)"
            )

        try:
            vslam.set_verbosity(self._verbosity)
        except AttributeError:
            pass
        tracker = vslam.Tracker(rig, odom_config)
        return tracker

    def _resolve_multicam_mode(self):
        """Map the multicam_mode parameter to the cuVSLAM enum, or None."""
        if not self._multicam_mode:
            return None
        modes = {
            "moderate": vslam.Tracker.MulticameraMode.Moderate,
            "performance": vslam.Tracker.MulticameraMode.Performance,
            "precision": vslam.Tracker.MulticameraMode.Precision,
        }
        mode = modes.get(self._multicam_mode)
        if mode is None:
            self.get_logger().warn(
                f"Unknown multicam_mode '{self._multicam_mode}'; expected "
                "'moderate', 'performance', or 'precision'. Using the library "
                "default."
            )
        return mode

    def _create_vslam_camera(self, calibration, camera_socket, rig_socket, border_mask):
        intrinsics = calibration.getCameraIntrinsics(
            camera_socket, self._width, self._height
        )
        distortion = list(calibration.getDistortionCoefficients(camera_socket))[:8]
        if len(distortion) < 8:
            distortion += [0.0] * (8 - len(distortion))
        extrinsics = np.array(
            calibration.getCameraExtrinsics(camera_socket, rig_socket),
            dtype=np.float64,
        )

        camera = vslam.Camera()
        camera.distortion = vslam.Distortion(
            vslam.Distortion.Model.Polynomial, distortion
        )
        camera.focal = np.array([intrinsics[0][0], intrinsics[1][1]], dtype=np.float64)
        camera.principal = np.array(
            [intrinsics[0][2], intrinsics[1][2]], dtype=np.float64
        )
        camera.size = np.array([self._width, self._height], dtype=np.int64)
        camera.rig_from_camera = self._pose_from_depthai_extrinsics(extrinsics)
        camera.border_top = border_mask[0]
        camera.border_bottom = border_mask[1]
        camera.border_left = border_mask[2]
        camera.border_right = border_mask[3]
        return camera

    def _create_vslam_imu(self, calibration):
        rig_from_imu = self._resolve_rig_from_imu(calibration)
        if rig_from_imu is None:
            return None
        rotation, translation_m = rig_from_imu

        imu = vslam.ImuCalibration()
        imu.gyroscope_noise_density = float(
            self.get_parameter("imu_gyro_noise_density").value
        )
        imu.gyroscope_random_walk = float(
            self.get_parameter("imu_gyro_random_walk").value
        )
        imu.accelerometer_noise_density = float(
            self.get_parameter("imu_accel_noise_density").value
        )
        imu.accelerometer_random_walk = float(
            self.get_parameter("imu_accel_random_walk").value
        )
        imu.frequency = float(self.get_parameter("imu_frequency_hz").value)
        imu.rig_from_imu = vslam.Pose(
            rotation=[float(v) for v in frames.rot_to_quat_xyzw(rotation)],
            translation=[float(v) for v in translation_m],
        )
        return imu

    def _resolve_rig_from_imu(self, calibration):
        """IMU -> rig (CAM_A optical) extrinsics as (R, t_meters), or None.

        Prefers the device EEPROM calibration; falls back to the
        rig_from_imu_* parameters. The identity-parameter placeholder is
        treated as "unset" because it is never correct for an OAK-D.
        """
        if self._imu_extrinsics_source == "calibration":
            try:
                extrinsics = np.array(
                    calibration.getImuToCameraExtrinsics(dai.CameraBoardSocket.CAM_A),
                    dtype=np.float64,
                )
                rotation = extrinsics[:3, :3]
                translation_m = extrinsics[:3, 3] * 0.01
                if self._is_valid_rotation(rotation):
                    self.get_logger().info(
                        "rig_from_imu from device calibration: "
                        f"R={rotation.tolist()} t={translation_m.tolist()} m"
                    )
                    return rotation, translation_m
                self.get_logger().warn(
                    "Device calibration has no valid IMU extrinsics "
                    f"(R={rotation.tolist()}); falling back to rig_from_imu_* "
                    "parameters"
                )
            except Exception as exc:
                self.get_logger().warn(
                    f"Could not read IMU extrinsics from device calibration: {exc}; "
                    "falling back to rig_from_imu_* parameters"
                )

        q = self._list_param("rig_from_imu_rotation_xyzw", 4, float)
        t = np.array(self._list_param("rig_from_imu_translation", 3, float))
        if np.allclose(q, [0.0, 0.0, 0.0, 1.0]) and np.allclose(t, 0.0):
            return None
        rotation = frames.quat_to_rot(q[0], q[1], q[2], q[3])
        self.get_logger().info(
            f"rig_from_imu from parameters: q_xyzw={q} t={t.tolist()} m"
        )
        return rotation, t

    @staticmethod
    def _is_valid_rotation(rotation: np.ndarray) -> bool:
        return abs(np.linalg.det(rotation) - 1.0) < 1e-2 and np.allclose(
            rotation @ rotation.T, np.eye(3), atol=1e-2
        )

    def _pose_from_depthai_extrinsics(self, extrinsics: np.ndarray):
        rotation = extrinsics[:3, :3]
        translation_m = extrinsics[:3, 3] * 0.01
        return vslam.Pose(
            rotation=frames.rot_to_quat_xyzw(rotation).tolist(),
            translation=translation_m.tolist(),
        )

    def _camera_info_from_calibration(self, calibration):
        self._left_camera_info = self._make_camera_info(
            calibration, dai.CameraBoardSocket.CAM_B, self._left_frame_id
        )
        self._right_camera_info = self._make_camera_info(
            calibration, dai.CameraBoardSocket.CAM_C, self._right_frame_id
        )
        self._rgb_camera_info = self._make_camera_info(
            calibration, dai.CameraBoardSocket.CAM_A, self._rig_frame_id
        )

    def _make_camera_info(self, calibration, camera_socket, frame_id):
        msg = CameraInfo()
        msg.width = self._width
        msg.height = self._height
        msg.header.frame_id = frame_id
        try:
            intrinsics = calibration.getCameraIntrinsics(
                camera_socket, self._width, self._height
            )
            distortion = list(calibration.getDistortionCoefficients(camera_socket))
            msg.distortion_model = (
                "rational_polynomial" if len(distortion) > 5 else "plumb_bob"
            )
            msg.d = distortion
            msg.k = [
                intrinsics[0][0],
                intrinsics[0][1],
                intrinsics[0][2],
                intrinsics[1][0],
                intrinsics[1][1],
                intrinsics[1][2],
                intrinsics[2][0],
                intrinsics[2][1],
                intrinsics[2][2],
            ]
            msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            msg.p = [
                intrinsics[0][0],
                intrinsics[0][1],
                intrinsics[0][2],
                0.0,
                intrinsics[1][0],
                intrinsics[1][1],
                intrinsics[1][2],
                0.0,
                intrinsics[2][0],
                intrinsics[2][1],
                intrinsics[2][2],
                0.0,
            ]
        except Exception as exc:
            self.get_logger().warn(
                f"Could not read camera calibration for {frame_id}: {exc}"
            )
        return msg

    def _warmup(self, sync_q):
        if self._warmup_frames <= 0:
            return

        print(
            f"[cuvslam] dropping {self._warmup_frames} warmup stereo frames", flush=True
        )
        dropped = 0
        last_frame = time.monotonic()
        while dropped < self._warmup_frames and not self._stop.is_set():
            frame = sync_q.tryGet()
            if frame is not None:
                dropped += 1
                last_frame = time.monotonic()
            else:
                self._check_stream(last_frame)
                time.sleep(0.005)

    def _check_stream(self, last_frame_monotonic: float):
        """Raise if the camera has delivered no stereo frame for too long.

        A camera can stop streaming while its thread stays alive (USB stall,
        firmware hang); without this the node keeps running and publishing
        nothing. Raising ends the pipeline loop, the node exits non-zero, and
        vio.service restarts it, which re-opens the camera.
        """
        stalled = time.monotonic() - last_frame_monotonic
        if self._stream_timeout_s > 0.0 and stalled > self._stream_timeout_s:
            raise RuntimeError(f"no stereo frames from the camera for {stalled:.1f}s")

    def _handle_stereo_group(self, tracker, message_group):
        left_frame = message_group["left"]
        right_frame = message_group["right"]
        timestamp_ns = self._timestamp_to_ns(message_group)

        if (
            self._last_cuvslam_timestamp_ns is not None
            and timestamp_ns <= self._last_cuvslam_timestamp_ns
        ):
            self.get_logger().warn(
                "Dropping non-monotonic stereo frame timestamp from the camera"
            )
            return

        if not self._world_aligned and not self._try_align_world():
            # Still waiting for PX4 attitude: hold off on the first track()
            # so cuVSLAM's world frame is fixed at an attitude we know.
            return

        self._check_frame_gap(timestamp_ns)
        self._register_imu_until(tracker, timestamp_ns)

        track_start = time.perf_counter()
        try:
            pose_estimate, _ = tracker.track(
                timestamp_ns,
                [left_frame.getCvFrame(), right_frame.getCvFrame()],
            )
        except Exception as exc:
            self.get_logger().error(f"cuVSLAM track() failed: {exc}")
            self._on_tracking_lost(f"track() raised: {exc}")
            return
        self._record_track_time((time.perf_counter() - track_start) * 1000.0, tracker)

        self._last_cuvslam_timestamp_ns = timestamp_ns
        self._publish_stereo_debug_images(left_frame, right_frame)
        self._publish_feature_image(tracker, left_frame)

        pose, covariance = self._extract_world_from_rig_pose(pose_estimate)
        if pose is None:
            self._on_tracking_lost("tracker returned an invalid pose")
            return

        # Pose and TF always flow (they are the debugging view); only the PX4
        # stream is gated on tracking health.
        self._publish_pose(
            pose,
            covariance,
            timestamp_ns,
            publish_px4=self._pose_health_gate(tracker, pose, timestamp_ns),
            host_capture_ns=self._host_timestamp_to_ns(message_group),
        )

    # ---------- startup alignment ----------

    def _on_px4_attitude(self, msg):
        w, x, y, z = (float(v) for v in msg.q)
        norm = math.sqrt(w * w + x * x + y * y + z * z)
        if not math.isfinite(norm) or abs(norm - 1.0) > 0.1:
            return
        roll, pitch = frames.roll_pitch_from_r_ned_body(frames.quat_to_rot(x, y, z, w))
        with self._attitude_lock:
            self._px4_tilt_samples.append((time.monotonic_ns(), roll, pitch))

    def _recent_px4_tilt(self) -> tuple[float, float, int] | None:
        """Mean (roll, pitch, n) over the last px4_attitude_window_s, or None."""
        cutoff = time.monotonic_ns() - int(self._px4_attitude_window_s * 1e9)
        with self._attitude_lock:
            recent = [(r, p) for t, r, p in self._px4_tilt_samples if t >= cutoff]
        if len(recent) < 5:
            return None
        rolls, pitches = zip(*recent)
        return float(np.mean(rolls)), float(np.mean(pitches)), len(recent)

    def _try_align_world(self) -> bool:
        """Fix the cuVSLAM world -> NED rotation; False while still waiting."""
        if self._attitude_subscription is None:
            self._alignment_desc = "level (assumed)"
            self._world_aligned = True
            return True

        now = time.monotonic()
        if self._align_wait_start is None:
            self._align_wait_start = now
            self.get_logger().info(
                f"Waiting up to {self._px4_attitude_wait_s:.0f}s for PX4 attitude "
                f"on {self._px4_attitude_topic} to level the VIO frame"
            )

        tilt = self._recent_px4_tilt()
        if tilt is not None:
            roll, pitch, n = tilt
            self._R_ned_world = (
                frames.r_ned_from_body_tilted(roll, pitch, self._init_yaw_rad)
                @ self._R_body_cam
            )
            self._alignment_desc = (
                f"px4 roll={math.degrees(roll):+.2f} pitch={math.degrees(pitch):+.2f} deg"
            )
            self.get_logger().info(
                f"VIO frame aligned to PX4 attitude ({n} samples): "
                f"roll={math.degrees(roll):+.2f} deg pitch={math.degrees(pitch):+.2f} deg"
            )
            if max(abs(roll), abs(pitch)) > math.radians(15.0):
                self.get_logger().warn(
                    "Startup tilt over 15 deg -- is the vehicle on its gear and "
                    "still? The VIO frame is aligned to it either way."
                )
            self._world_aligned = True
            return True

        if now - self._align_wait_start >= self._px4_attitude_wait_s:
            self._alignment_desc = "level (no PX4 attitude)"
            self.get_logger().warn(
                f"No PX4 attitude on {self._px4_attitude_topic} after "
                f"{self._px4_attitude_wait_s:.0f}s; assuming the vehicle is level. "
                "Startup tilt will tilt the whole VIO frame."
            )
            self._world_aligned = True
            return True
        return False

    def _pose_health_gate(self, tracker, pose: Any, timestamp_ns: int) -> bool:
        """Decide whether this pose is trustworthy enough to send to PX4.

        Three gates, each of which marks tracking as lost and blocks PX4:
          1. Scene quality: too few triangulated 3D landmarks means the pose
             is unconstrained (a covered/dark lens still yields hundreds of
             2D "tracks" on noise).
          2. Speed sanity: frame-to-frame motion above the flight envelope is
             mistracking or a dead-reckoning runaway.
          3. Reacquire hysteresis: after a loss, a run of consecutive sane
             frames is required before PX4 publishing resumes — a single
             plausible frame between two garbage ones is not a recovery.
             A gate failure resets the run, so a blackout never counts as
             "stable". Recovery bumps reset_counter so EKF2 re-references.
        """
        landmarks_3d = self._landmark_count(tracker)
        self._last_landmarks_3d = landmarks_3d
        if landmarks_3d is not None and landmarks_3d < self._min_landmarks_3d:
            self._on_tracking_lost(
                f"only {landmarks_3d} 3D landmarks "
                f"(< {self._min_landmarks_3d}); pose is unconstrained"
            )
            return False

        speed = self._world_speed(pose, timestamp_ns)
        if speed is not None and speed > self._max_vio_speed_mps:
            self._on_tracking_lost(
                f"implausible VIO speed {speed:.1f} m/s "
                f"(> {self._max_vio_speed_mps:.1f} m/s)"
            )
            return False

        if self._tracking_lost:
            self._stable_frames += 1
            if self._stable_frames < self._reacquire_stable_frames:
                return False
            self._reset_counter += 1
            self._tracking_lost = False
            self.get_logger().info(
                f"cuVSLAM tracking re-acquired after {self._stable_frames} stable "
                f"frames; reset_counter={self._reset_counter}"
            )
        return True

    def _landmark_count(self, tracker) -> int | None:
        """Current triangulated 3D landmark count, or None if unreadable."""
        try:
            return len(tracker.get_last_landmarks())
        except Exception:
            return None

    def _world_speed(self, pose: Any, timestamp_ns: int) -> float | None:
        """Frame-to-frame speed of the rig in the cuVSLAM world frame.

        Returns None on the first frame or across a stream gap longer than
        velocity_reset_gap_s (a jump across a gap is handled by the gap's own
        reset_counter bump, not the speed gate).
        """
        position = np.array(pose.translation, dtype=np.float64)
        last_position = self._last_world_position
        last_timestamp_ns = self._last_world_timestamp_ns
        self._last_world_position = position
        self._last_world_timestamp_ns = timestamp_ns

        if last_position is None or last_timestamp_ns is None:
            return None
        dt = (timestamp_ns - last_timestamp_ns) * 1e-9
        if dt <= 1e-4 or dt > self._velocity_reset_gap_s:
            return None
        return float(np.linalg.norm(position - last_position) / dt)

    def _extract_world_from_rig_pose(self, pose_estimate):
        world_from_rig = getattr(pose_estimate, "world_from_rig", None)
        if world_from_rig is None:
            return None, None
        pose = getattr(world_from_rig, "pose", world_from_rig)
        return pose, getattr(world_from_rig, "covariance", None)

    def _on_tracking_lost(self, reason: str):
        # Drop the velocity/variance window so the position jump at
        # re-acquisition is not reported to PX4 as a huge velocity.
        self._px4_pose_window.clear()
        self._stable_frames = 0
        if not self._tracking_lost:
            self._tracking_lost = True
            self.get_logger().warn(f"cuVSLAM tracking lost: {reason}")

    def _check_frame_gap(self, timestamp_ns: int):
        """Detect stereo-frame stream stalls (dropped frames, blocked loop)."""
        if self._last_cuvslam_timestamp_ns is None:
            return
        dt = (timestamp_ns - self._last_cuvslam_timestamp_ns) * 1e-9
        expected = 1.0 / max(self._camera_fps, 1.0)
        if dt > 3.0 * expected:
            self._track_stats["gaps"] += 1
            self.get_logger().warn(
                f"stereo frame gap of {dt:.2f}s "
                f"(~{max(0, round(dt / expected) - 1)} frames dropped); "
                "pipeline stalled or sync queue overflowed"
            )
        if dt > self._velocity_reset_gap_s:
            # The pose may jump across the gap: don't fit velocity across it
            # and tell EKF2 the stream is discontinuous.
            self._px4_pose_window.clear()
            self._reset_counter += 1

    def _record_track_time(self, duration_ms: float, tracker=None):
        stats = self._track_stats
        stats["n"] += 1
        self._rate_counts["tracked"] += 1
        stats["sum_ms"] += duration_ms
        stats["max_ms"] = max(stats["max_ms"], duration_ms)
        if duration_ms > self._slow_track_warn_ms:
            stats["slow"] += 1
            self.get_logger().warn(
                f"slow cuVSLAM track(): {duration_ms:.0f}ms "
                f"(> {self._slow_track_warn_ms:.0f}ms); frames are being "
                "dropped while it blocks",
                throttle_duration_sec=5.0,
            )

        now = time.monotonic()
        if now - self._track_stats_start >= 10.0 and stats["n"] > 0:
            self.get_logger().info(
                f"track() stats over {now - self._track_stats_start:.0f}s: "
                f"n={stats['n']} mean={stats['sum_ms'] / stats['n']:.1f}ms "
                f"max={stats['max_ms']:.1f}ms slow={stats['slow']} "
                f"frame_gaps={stats['gaps']}{self._stereo_health(tracker)}"
                + (
                    f" ev_lat={self._last_capture_latency_ms:.0f}ms"
                    if self._last_capture_latency_ms is not None
                    else ""
                )
            )
            self._track_stats_start = now
            self._track_stats = {
                "n": 0,
                "sum_ms": 0.0,
                "max_ms": 0.0,
                "slow": 0,
                "gaps": 0,
            }

    def _publish_diagnostics(self):
        """Publish measured publish rates at 1 Hz.

        Rates are counted at the publish() call, so they are the node's true
        output rate -- independent of what any viewer manages to receive. A
        rate here that matches camera_fps while Foxglove shows less means the
        bridge is dropping messages, not that the node is slow.
        """
        now = time.monotonic()
        elapsed = now - self._rate_last_time
        if elapsed < 1e-3:
            return

        rates = {
            name: (count - self._rate_last_counts[name]) / elapsed
            for name, count in self._rate_counts.items()
        }
        self._rate_last_counts = dict(self._rate_counts)
        self._rate_last_time = now

        status = DiagnosticStatus()
        status.name = "oak_d_visual_odometry: rates"
        status.hardware_id = str(self.get_parameter("device_id").value or "any")

        # camera_fps is the contract: the stereo pipeline should deliver every
        # frame requested. Sustained shortfall means the device-wide frame
        # budget is oversubscribed (see the README "Frame rate" section).
        shortfall = self._camera_fps - rates["tracked"]
        if shortfall > 0.2 * max(self._camera_fps, 1.0):
            status.level = DiagnosticStatus.ERROR
            status.message = (
                f"stereo {rates['tracked']:.1f} Hz vs {self._camera_fps:.0f} "
                "requested; device frame budget oversubscribed"
            )
        elif (
            self._last_capture_latency_ms is not None
            and self._last_capture_latency_ms > 150.0
        ):
            status.level = DiagnosticStatus.WARN
            status.message = (
                f"capture->publish latency {self._last_capture_latency_ms:.0f} ms"
            )
        else:
            status.level = DiagnosticStatus.OK
            status.message = f"tracking at {rates['tracked']:.1f} Hz"

        values = [
            ("tracked_fps", f"{rates['tracked']:.2f}"),
            ("camera_fps_requested", f"{self._camera_fps:.1f}"),
            ("odometry_fps", f"{rates['odom']:.2f}"),
            ("px4_fps", f"{rates['px4']:.2f}"),
            ("rgb_fps", f"{rates['rgb']:.2f}"),
            ("rgb_fps_requested", f"{self._rgb_fps:.1f}"),
            ("features_fps", f"{rates['features']:.2f}"),
            (
                "ev_latency_ms",
                "n/a"
                if self._last_capture_latency_ms is None
                else f"{self._last_capture_latency_ms:.1f}",
            ),
            (
                "landmarks_3d",
                "n/a"
                if self._last_landmarks_3d is None
                else str(self._last_landmarks_3d),
            ),
            ("reset_counter", str(self._reset_counter)),
            ("startup_alignment", self._alignment_desc),
        ]
        status.values = [KeyValue(key=k, value=v) for k, v in values]

        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.diagnostics_publisher.publish(msg)

    def _stereo_health(self, tracker) -> str:
        """2D-track vs triangulated-landmark counts for the stats log.

        Many 2D tracks with few 3D landmarks means left-right stereo matching
        is failing (e.g. the scene is closer than the LK matcher's
        zero-disparity init can converge from) and pose/scale rests on only a
        handful of points, even when the feature overlay looks healthy.
        """
        if tracker is None:
            return ""
        try:
            landmarks = tracker.get_last_landmarks()
            tracks2d = len(tracker.get_last_observations(0))
        except Exception:
            return ""
        zs = sorted(lm.coords[2] for lm in landmarks)
        median_z = zs[len(zs) // 2] if zs else float("nan")
        return (
            f" tracks2d={tracks2d} landmarks3d={len(landmarks)} "
            f"median_z={median_z:.2f}m"
        )

    # ---------- IMU ----------

    def _drain_imu_queue(self, imu_q):
        if imu_q is None:
            return

        while True:
            packet = imu_q.tryGet()
            if packet is None:
                break
            for imu_packet in packet.packets:
                sample = self._imu_sample_from_depthai(imu_packet)
                if sample is None:
                    continue
                if self._publish_imu and self.imu_publisher is not None:
                    self._publish_imu_sample(sample)
                if self._enable_imu_fusion:
                    self._pending_imu.append(sample)

    def _imu_sample_from_depthai(self, imu_packet):
        accel = imu_packet.acceleroMeter
        gyro = imu_packet.gyroscope
        timestamp_ns = self._timestamp_to_ns(accel)
        return ImuSample(
            timestamp_ns=timestamp_ns,
            linear_acceleration=np.array([accel.x, accel.y, accel.z], dtype=np.float64),
            angular_velocity=np.array([gyro.x, gyro.y, gyro.z], dtype=np.float64),
        )

    def _register_imu_until(self, tracker, image_timestamp_ns: int):
        if not self._enable_imu_fusion or not self._pending_imu:
            return

        if self._last_cuvslam_timestamp_ns is None:
            self._pending_imu = [
                sample
                for sample in self._pending_imu
                if sample.timestamp_ns > image_timestamp_ns
            ]
            return

        keep = []
        for sample in self._pending_imu:
            if sample.timestamp_ns <= self._last_cuvslam_timestamp_ns:
                continue
            if sample.timestamp_ns >= image_timestamp_ns:
                keep.append(sample)
                continue
            try:
                measurement = vslam.ImuMeasurement()
                measurement.timestamp_ns = sample.timestamp_ns
                measurement.linear_accelerations = sample.linear_acceleration.tolist()
                measurement.angular_velocities = sample.angular_velocity.tolist()
                tracker.register_imu_measurement(0, measurement)
            except Exception as exc:
                self.get_logger().warn(f"Failed to register cuVSLAM IMU sample: {exc}")
        self._pending_imu = keep

    def _publish_imu_sample(self, sample: ImuSample):
        if self.imu_publisher is None:
            return
        msg = Imu()
        msg.header.stamp = self._now()
        msg.header.frame_id = self._imu_frame_id
        msg.linear_acceleration.x = float(sample.linear_acceleration[0])
        msg.linear_acceleration.y = float(sample.linear_acceleration[1])
        msg.linear_acceleration.z = float(sample.linear_acceleration[2])
        msg.angular_velocity.x = float(sample.angular_velocity[0])
        msg.angular_velocity.y = float(sample.angular_velocity[1])
        msg.angular_velocity.z = float(sample.angular_velocity[2])
        msg.orientation_covariance[0] = -1.0
        self.imu_publisher.publish(msg)

    # ---------- publishers ----------

    def _publish_pose(
        self,
        pose: Any,
        covariance: Any,
        sample_timestamp_ns: int,
        publish_px4: bool = True,
        host_capture_ns: int | None = None,
    ):
        translation = np.array(pose.translation, dtype=np.float64)
        rotation = np.array(pose.rotation, dtype=np.float64)
        now = self.get_clock().now()
        stamp = now.to_msg()

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = self._world_frame_id
        pose_msg.pose.position.x = float(translation[0])
        pose_msg.pose.position.y = float(translation[1])
        pose_msg.pose.position.z = float(translation[2])
        pose_msg.pose.orientation.x = float(rotation[0])
        pose_msg.pose.orientation.y = float(rotation[1])
        pose_msg.pose.orientation.z = float(rotation[2])
        pose_msg.pose.orientation.w = float(rotation[3])
        self.odometry_publisher.publish(pose_msg)
        self._rate_counts["odom"] += 1

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self._world_frame_id
        tf_msg.child_frame_id = self._rig_frame_id
        tf_msg.transform.translation.x = float(translation[0])
        tf_msg.transform.translation.y = float(translation[1])
        tf_msg.transform.translation.z = float(translation[2])
        tf_msg.transform.rotation.x = float(rotation[0])
        tf_msg.transform.rotation.y = float(rotation[1])
        tf_msg.transform.rotation.z = float(rotation[2])
        tf_msg.transform.rotation.w = float(rotation[3])
        self.tf_broadcaster.sendTransform(tf_msg)

        if publish_px4 and self.px4_publisher is not None:
            self._publish_px4(
                translation,
                rotation,
                covariance,
                sample_timestamp_ns,
                now.nanoseconds,
                host_capture_ns,
            )

    def _publish_px4(
        self,
        p_world_rig: np.ndarray,
        q_world_rig_xyzw: np.ndarray,
        covariance: Any,
        sample_timestamp_ns: int,
        ros_timestamp_ns: int,
        host_capture_ns: int | None = None,
    ):
        if self.px4_publisher is None:
            return
        R_world_rig = frames.quat_to_rot(
            q_world_rig_xyzw[0],
            q_world_rig_xyzw[1],
            q_world_rig_xyzw[2],
            q_world_rig_xyzw[3],
        )
        p_ned_body, R_ned_body = frames.transform_pose(
            p_world_rig,
            R_world_rig,
            self._R_body_cam,
            self._t_body_cam,
            self._R_ned_world,
        )

        self._px4_pose_window.append((sample_timestamp_ns, p_ned_body))
        v_ned, pos_var_empirical = self._fit_pose_window()
        if v_ned is not None:
            velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        else:
            v_ned = np.array([float("nan")] * 3)
            velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN

        pos_var, ori_var = self._px4_variances(
            covariance, R_world_rig, pos_var_empirical
        )

        msg = VehicleOdometry()
        msg.timestamp = int(ros_timestamp_ns // 1000)
        msg.timestamp_sample = self._px4_timestamp_sample_us(
            ros_timestamp_ns, host_capture_ns
        )
        msg.pose_frame = VehicleOdometry.POSE_FRAME_NED
        msg.position = p_ned_body.astype(np.float32).tolist()
        msg.q = frames.rot_to_px4_quat(R_ned_body).tolist()
        msg.velocity_frame = velocity_frame
        msg.velocity = v_ned.astype(np.float32).tolist()
        msg.angular_velocity = [float("nan")] * 3
        msg.position_variance = pos_var.tolist()
        msg.orientation_variance = ori_var.tolist()
        msg.velocity_variance = self._vel_var.tolist()
        msg.reset_counter = int(self._reset_counter % 256)
        msg.quality = self._px4_quality()
        self.px4_publisher.publish(msg)
        self._rate_counts["px4"] += 1

    def _px4_timestamp_sample_us(
        self, ros_timestamp_ns: int, host_capture_ns: int | None
    ) -> int:
        """VehicleOdometry.timestamp_sample: the camera capture time, in us.

        It must be the capture time, not the publish time, so EKF2 fuses the
        pose against the vehicle state at exposure (EKF2_EV_DELAY then only
        covers residual, unmodeled lag). Both backends stamp frames in the
        host steady clock (DepthAI natively, RealSense via its global-time
        epoch stamps rebased onto the monotonic clock) while PX4 expects the
        ROS epoch domain (the uXRCE agent timesyncs both timestamp fields),
        so bridge the domains by subtracting the measured capture->publish
        latency from ROS time.
        Falls back to the publish time when the host-clock capture time is
        missing or implies an implausible (>500 ms or negative) latency.
        """
        latency_ns = (
            time.monotonic_ns() - host_capture_ns if host_capture_ns is not None else -1
        )
        if 0 <= latency_ns < 500_000_000:
            self._last_capture_latency_ms = latency_ns * 1e-6
            return int((ros_timestamp_ns - latency_ns) // 1000)
        if not self._warned_sample_clock:
            self._warned_sample_clock = True
            self.get_logger().warning(
                f"Host-clock capture time unavailable or implausible "
                f"(apparent capture->publish latency {latency_ns * 1e-6:.0f} ms); "
                "falling back to timestamp_sample = publish time"
            )
        return int(ros_timestamp_ns // 1000)

    def _px4_quality(self) -> int:
        """VehicleOdometry.quality scaled by the 3D landmark count.

        2x landmarks capped at 100: ~50+ landmarks (a good scene on the
        2026-07-13 bench) saturates, the min_landmarks_3d gate floor (10)
        maps to 20, so EKF2_EV_QMIN can de-weight marginal scenes. 100 is
        the no-information fallback when the landmark API is unavailable.
        """
        if self._last_landmarks_3d is None:
            return 100
        return int(np.clip(2 * self._last_landmarks_3d, 1, 100))

    def _fit_pose_window(self) -> tuple[np.ndarray | None, np.ndarray | None]:
        """Least-squares NED velocity and residual variance over the window.

        Fits position = mean + v * t per axis across the rolling pose window,
        so the velocity reported to EKF2 averages pose noise over the whole
        window instead of amplifying it by the frame rate the way a two-frame
        difference does. The per-axis variance of the residuals about that
        constant-velocity fit is an empirical tracking-jitter measure —
        cuVSLAM's own covariance stays nominal even through runaways. Returns
        (None, None) with fewer than 2 samples; the variance additionally
        needs 4+ samples to mean anything with two fitted parameters.
        """
        window = self._px4_pose_window
        if len(window) < 2:
            return None, None
        t = np.array([sample[0] for sample in window], dtype=np.float64)
        p = np.stack([sample[1] for sample in window])
        ts = (t - t.mean()) * 1e-9
        denom = float(np.dot(ts, ts))
        if denom < 1e-9:
            return None, None
        p_centered = p - p.mean(axis=0)
        v_ned = ts @ p_centered / denom
        if len(window) < 4:
            return v_ned, None
        residuals = p_centered - np.outer(ts, v_ned)
        return v_ned, (residuals**2).mean(axis=0)

    def _px4_variances(
        self,
        covariance: Any,
        R_world_rig: np.ndarray,
        pos_var_empirical: np.ndarray | None,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Per-sample variances for PX4, floored by the configured values.

        cuVSLAM's world_from_rig covariance is a 6x6 in the world frame,
        ordered (rotation about x/y/z as fixed axes, then translation x/y/z).
        The translation block is rotated into NED and the rotation block into
        body FRD to match VehicleOdometry's position/orientation variance
        conventions. The empirical window variance (already NED, see
        _fit_pose_window) raises the position variance further wherever the
        recent pose scatter exceeds both.
        """
        pos_var = self._pos_var.astype(np.float64)
        ori_var = self._ori_var.astype(np.float64)

        if self._use_empirical_covariance and pos_var_empirical is not None:
            pos_var = np.maximum(pos_var, pos_var_empirical)

        cov = None
        if self._use_cuvslam_covariance and covariance is not None:
            cov = np.asarray(covariance, dtype=np.float64)
            if cov.size != 36 or not np.all(np.isfinite(cov)):
                cov = None
            elif np.array_equal(cov.reshape(6, 6), np.eye(6)):
                # cuVSLAM returns an exact identity covariance as a "no
                # estimate" sentinel for a few frames around keyframe/SBA
                # updates (1 m^2 / 1 rad^2 — bench-measured at ~4% of
                # samples). Forwarding it would randomly de-weight vision in
                # EKF2; fall back to the floors + empirical variance instead.
                cov = None
        if cov is not None:
            cov = cov.reshape(6, 6)
            cov_rot_world = cov[:3, :3]
            cov_trans_world = cov[3:, 3:]
            pos_var = np.maximum(
                pos_var,
                np.diag(self._R_ned_world @ cov_trans_world @ self._R_ned_world.T),
            )
            R_body_world = self._R_body_cam @ R_world_rig.T
            ori_var = np.maximum(
                ori_var, np.diag(R_body_world @ cov_rot_world @ R_body_world.T)
            )

        # Inflate by scene quality last, so it compounds with whichever of the
        # floor / empirical / tracker covariance won above rather than being
        # masked by a np.maximum against them.
        scale = self._quality_variance_scale()
        if scale > 1.0:
            pos_var = pos_var * scale
            ori_var = ori_var * scale

        return pos_var.astype(np.float32), ori_var.astype(np.float32)

    def _quality_variance_scale(self) -> float:
        """Variance multiplier from the current landmark-scaled quality.

        (100 / quality)^2, clamped to [1, quality_variance_max_scale]. Returns
        1.0 (no inflation) when scaling is disabled or the landmark count is
        unavailable, matching _px4_quality's no-information fallback of 100.
        """
        if not self._quality_variance_scaling:
            return 1.0
        if self._last_landmarks_3d is None:
            return 1.0
        quality = self._px4_quality()
        if quality >= 100:
            return 1.0
        return float(
            np.clip((100.0 / quality) ** 2, 1.0, self._quality_variance_max_scale)
        )

    def _feature_color(self, track_id: int) -> tuple[int, int, int]:
        """Return a stable BGR color for a feature track id."""
        color = self._feature_track_colors.get(track_id)
        if color is None:
            rgb = self._feature_color_rng.integers(64, 256, size=3)
            # OpenCV/cv_bridge bgr8 expects BGR ordering.
            color = (int(rgb[2]), int(rgb[1]), int(rgb[0]))
            self._feature_track_colors[track_id] = color
        return color

    def _publish_feature_image(self, tracker, left_frame):
        """Draw the left camera's tracked features and publish for Foxglove.

        Mirrors the rerun example's 2D observation overlay: each tracked
        feature is drawn as a circle whose color is stable across frames so a
        single Foxglove Image panel on ``features_image_topic`` shows the
        features being tracked.
        """
        if self.features_image_publisher is None:
            return
        # Skip entirely when nothing subscribes (e.g. foxglove stack down),
        # and rate-limit: the overlay is a debug view, not flight data, and
        # this method shares a thread with track().
        if self.features_image_publisher.get_subscription_count() == 0:
            return
        now_ns = time.monotonic_ns()
        if now_ns - self._last_features_pub_ns < self._features_min_period_ns:
            return
        self._last_features_pub_ns = now_ns

        # Publish the frame (even with zero features or a read error) so the
        # topic keeps streaming and stays discoverable in Foxglove, and so
        # the live downward view is available for debugging tracking dropouts.
        try:
            observations = tracker.get_last_observations(0)
        except Exception as exc:
            observations = []
            self.get_logger().warn(
                f"Could not read cuVSLAM observations: {exc}", throttle_duration_sec=5.0
            )

        overlay = cv2.cvtColor(left_frame.getCvFrame(), cv2.COLOR_GRAY2BGR)
        for obs in observations:
            center = (int(round(obs.u)), int(round(obs.v)))
            cv2.circle(
                overlay,
                center,
                self._feature_point_radius,
                self._feature_color(obs.id),
                thickness=-1,
                lineType=cv2.LINE_AA,
            )

        stamp = self._now()
        msg = self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8")
        msg.header.stamp = stamp
        msg.header.frame_id = self._left_frame_id
        self.features_image_publisher.publish(msg)
        self._rate_counts["features"] += 1

        if (
            self._left_camera_info is not None
            and self.features_camera_info_publisher is not None
        ):
            self._left_camera_info.header = msg.header
            self.features_camera_info_publisher.publish(self._left_camera_info)

    def _publish_stereo_debug_images(self, left_frame, right_frame):
        if self.left_image_publisher is None or self.right_image_publisher is None:
            return

        stamp = self._now()
        left_msg = self.bridge.cv2_to_imgmsg(left_frame.getCvFrame(), encoding="mono8")
        left_msg.header.stamp = stamp
        left_msg.header.frame_id = self._left_frame_id
        self.left_image_publisher.publish(left_msg)

        right_msg = self.bridge.cv2_to_imgmsg(
            right_frame.getCvFrame(), encoding="mono8"
        )
        right_msg.header.stamp = stamp
        right_msg.header.frame_id = self._right_frame_id
        self.right_image_publisher.publish(right_msg)

        if (
            self._left_camera_info is not None
            and self.left_camera_info_publisher is not None
        ):
            self._left_camera_info.header = left_msg.header
            self.left_camera_info_publisher.publish(self._left_camera_info)
        if (
            self._right_camera_info is not None
            and self.right_camera_info_publisher is not None
        ):
            self._right_camera_info.header = right_msg.header
            self.right_camera_info_publisher.publish(self._right_camera_info)

    _logged_rgb_shape = False

    def _publish_rgb_frame(self, frame):
        if self.rgb_publisher is None:
            return
        cv_img = frame.getCvFrame()
        if not CuVslamPublisherNode._logged_rgb_shape:
            print(
                f"[cuvslam] rgb cv_img shape={cv_img.shape} dtype={cv_img.dtype}",
                flush=True,
            )
            CuVslamPublisherNode._logged_rgb_shape = True

        msg = self.bridge.cv2_to_imgmsg(cv_img, encoding="bgr8")
        msg.header.stamp = self._now()
        msg.header.frame_id = self._rig_frame_id
        self.rgb_publisher.publish(msg)
        self._rate_counts["rgb"] += 1

        if (
            self._rgb_camera_info is not None
            and self.rgb_camera_info_publisher is not None
        ):
            self._rgb_camera_info.header = msg.header
            self.rgb_camera_info_publisher.publish(self._rgb_camera_info)

    def _host_timestamp_to_ns(self, packet) -> int | None:
        """Capture time in the host steady clock, or None if unavailable.

        cuVSLAM is fed device-clock timestamps (_timestamp_to_ns) so frames
        and IMU share one drift-free clock; this host-synced variant exists
        only to measure the capture->publish latency for PX4's
        timestamp_sample.
        """
        if not hasattr(packet, "getTimestamp"):
            return None
        timestamp = packet.getTimestamp()
        if hasattr(timestamp, "total_seconds"):
            return int(timestamp.total_seconds() * 1e9)
        return int(float(timestamp) * 1e9)

    def _timestamp_to_ns(self, packet) -> int:
        timestamp = None
        for method in ("getTimestampDevice", "getTimestamp"):
            if hasattr(packet, method):
                timestamp = getattr(packet, method)()
                break
        if timestamp is None:
            return self.get_clock().now().nanoseconds
        if hasattr(timestamp, "total_seconds"):
            return int(timestamp.total_seconds() * 1e9)
        return int(float(timestamp) * 1e9)

    def _now(self):
        return self.get_clock().now().to_msg()

    def destroy_node(self):
        # Ask the camera worker to stop and give it time to tear the pipeline
        # and device down cleanly. It is a daemon thread, so if we returned
        # while it was still mid-call the interpreter would kill it during a
        # native DepthAI/librealsense call and the C++ runtime would abort().
        self._stop.set()
        if self._worker.is_alive():
            self._worker.join(timeout=10.0)
            if self._worker.is_alive():
                self.get_logger().warn(
                    "Camera worker did not stop within 10s; shutting down anyway"
                )
        super().destroy_node()


def main(args=None, publish_px4: bool = False):
    rclpy.init(args=args)
    node = None
    try:
        node = CuVslamPublisherNode(publish_px4=publish_px4)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C: launch's signal handler may have already shut the context
        # down. Fall through to clean up the node and shut down idempotently.
        pass
    finally:
        pipeline_failed = node is not None and node.pipeline_failed
        if node is not None:
            node.destroy_node()
        # try_shutdown() is a no-op if the context is already shut down, so it
        # never raises "rcl_shutdown already called" the way shutdown() does.
        rclpy.try_shutdown()
        if pipeline_failed:
            # Non-zero so systemd's Restart=on-failure fires. Combined with
            # StartLimitIntervalSec=0 in vio.service this retries forever,
            # which is what a drone waiting on a slow-enumerating D435i needs.
            sys.exit(1)


if __name__ == "__main__":
    main()
