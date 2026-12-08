# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Fiducial detector node: image + camera_info -> TF camera_frame -> marker_frame.

Only one possible TF source; the calibration consumes TF and works with any tracker.

Publishes
  * TF  ``camera_frame -> marker_frame`` (stamp = image stamp), only for accepted detections
  * ``~/debug_image``  sensor_msgs/Image (bgr8) with marker outlines, ids and axes
  * ``~/status``       diagnostic_msgs/DiagnosticArray, header stamp = image stamp, key/values:
    detected, markers, points, reprojection_rms_px, ambiguity_ratio, reason, camera_frame, marker_frame,
    min_marker_px, warning (``warning`` non-empty for accepted-but-weak frames, e.g. markers smaller than
    fiducial.MIN_MARKER_EDGE_PX; the level stays OK)

Frames are refused (detected=false, reason in the status, no TF) when camera_info is missing or
unusable (K not finite / fx, fy <= 0, distortion length wrong for the model) or when the image
size differs from camera_info width/height (binning and partial ROI are refused too: K would not
match the image).  A non-finite pose is never published.

All parameters are read-only: they are read once at start-up; restart the node to change them.
``target_file`` accepts a profile (v2 ``detection.target`` / v1 ``target``), a generate_board
``*_target.yaml`` or a bare target definition (see fiducial.load_target_file); it overrides the
``target_*`` parameters.
"""
from __future__ import annotations

import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster

from auto_handeye_calibration import fiducial as fd
from auto_handeye_calibration.handeye_solver import quat_from_R

ENCODINGS = {"bgr8": (np.uint8, 3), "rgb8": (np.uint8, 3), "bgra8": (np.uint8, 4), "rgba8": (np.uint8, 4),
             "mono8": (np.uint8, 1), "8UC1": (np.uint8, 1), "mono16": (np.uint16, 1), "16UC1": (np.uint16, 1)}


def image_to_numpy(msg: Image) -> np.ndarray:
    if msg.encoding not in ENCODINGS:
        raise ValueError(f"unsupported image encoding {msg.encoding}")
    dtype, ch = ENCODINGS[msg.encoding]
    itemsize = np.dtype(dtype).itemsize
    a = np.frombuffer(bytes(msg.data), dtype=dtype)
    if msg.is_bigendian != (np.dtype(dtype).byteorder == ">") and itemsize > 1:
        a = a.byteswap()
    a = a.reshape(msg.height, msg.step // itemsize)[:, : msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch) if ch > 1 else a.reshape(msg.height, msg.width)
    if msg.encoding.startswith("rgb"):
        import cv2

        a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR if ch == 3 else cv2.COLOR_RGBA2BGRA)
    return a


def numpy_to_image(a: np.ndarray, header) -> Image:
    m = Image(header=header, height=a.shape[0], width=a.shape[1], encoding="bgr8", is_bigendian=0)
    m.step = a.shape[1] * 3
    m.data = np.ascontiguousarray(a, dtype=np.uint8).tobytes()
    return m


TARGET_PARAMS = {f: getattr(fd.TargetConfig(), f) for f in fd.TargetConfig.__dataclass_fields__}


class FiducialNode(Node):
    def __init__(self, node_name: str = "fiducial_detector", **kwargs):
        super().__init__(node_name, **kwargs)
        p = {
            "image_topic": "/camera/image_raw",
            "camera_info_topic": "/camera/camera_info",
            "camera_frame": "",  # empty: use the image header frame
            "marker_frame": "calibration_target",
            "target_file": "",  # optional profile / target YAML (fiducial.load_target_file); overrides target_* params
            "publish_debug_image": True,
            # the debug image is for people: throttled and downscaled so it never slows detection
            # (full-size every frame cut the in-process detection rate from 2.4 Hz to 0.6 Hz in the mock test)
            "debug_max_rate": 2.0,
            "debug_max_width": 800,
            "max_rate": 0.0,  # Hz, 0 = every image
        }
        ro = ParameterDescriptor(read_only=True)  # read once at start-up; changing them at runtime would be ignored
        for k, v in p.items():
            self.declare_parameter(k, v, ro)
        for k, v in TARGET_PARAMS.items():
            self.declare_parameter("target_" + k, v, ro)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        tf_file = g("target_file")
        if tf_file:
            self.target = fd.load_target_file(tf_file)
        else:
            self.target = fd.TargetConfig.from_dict({k: g("target_" + k) for k in TARGET_PARAMS})
        self.camera_frame = g("camera_frame")
        self.marker_frame = g("marker_frame")
        self.debug = bool(g("publish_debug_image"))
        self.debug_period = 1.0 / g("debug_max_rate") if g("debug_max_rate") > 0 else 0.0
        self.debug_width = int(g("debug_max_width"))
        self._last_debug = 0.0
        self.min_period = 1.0 / g("max_rate") if g("max_rate") > 0 else 0.0
        self._last = 0.0
        self.K = None
        self.D = None
        self.info_size = None  # (width, height, binning_x, binning_y, roi)
        self.info_problem = ""  # why the last camera_info is unusable
        self.tf = TransformBroadcaster(self)
        self.status_pub = self.create_publisher(DiagnosticArray, "~/status", 10)
        self.debug_pub = self.create_publisher(Image, "~/debug_image", 1)
        self.create_subscription(CameraInfo, g("camera_info_topic"), self._on_info, 10)
        # depth 1: always detect on the newest frame; a deeper queue builds latency (seen: 2-3 s old TF
        # when detection is slower than the frame rate) and the calibration rejects stale TF
        latest_only = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        # Best effort loses a whole image when one fragment is lost: with 12 MB images that can be every image.
        # Switch to reliable as soon as the camera is seen to publish reliably (best effort only otherwise).
        self._image_topic = self.resolve_topic_name(g("image_topic")) if g("image_topic") else ""
        self._image_sub = self.create_subscription(Image, g("image_topic"), self._on_image, latest_only)
        self._image_reliable = False
        self.create_timer(1.0, self._match_image_qos)
        self.get_logger().info(f"target {self.target.type} {self.target.dictionary} size {self.target.physical_size()} m; "
                               f"OpenCV aruco API: {fd.API}")

    def _match_image_qos(self):
        pubs = self.get_publishers_info_by_topic(self._image_topic) if self._image_topic else []
        want = bool(pubs) and all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in pubs)
        if not pubs or want == self._image_reliable:
            return
        self.destroy_subscription(self._image_sub)
        self._image_sub = self.create_subscription(Image, self._image_topic, self._on_image, QoSProfile(
            depth=1, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE if want else ReliabilityPolicy.BEST_EFFORT))
        self._image_reliable = want

    def _on_info(self, msg: CameraInfo):
        try:
            D = fd.camera_info_distortion(msg.distortion_model, msg.d)
            K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            prob = fd.camera_problem(K, D)
        except ValueError as exc:
            prob, K, D = str(exc), None, None
        if prob:
            self.info_problem = "camera_info refused: " + prob
            self.K = self.D = None
            self.get_logger().error(self.info_problem, throttle_duration_sec=5.0)
            return
        r = msg.roi
        self.info_problem = ""
        self.K, self.D = K, D
        self.info_size = (int(msg.width), int(msg.height), int(msg.binning_x), int(msg.binning_y),
                          (int(r.x_offset), int(r.y_offset), int(r.width), int(r.height)))

    def _refuse(self, msg: Image, reason: str):
        """Status (detected=false) for a frame that was not processed; no TF."""
        self.get_logger().warn(reason, throttle_duration_sec=5.0)
        self._publish_status(msg, self.camera_frame or msg.header.frame_id, fd.Detection(False, reason))

    def _publish_status(self, msg: Image, cam: str, det: "fd.Detection"):
        st = DiagnosticStatus(name="fiducial_detector", hardware_id=cam,
                              level=DiagnosticStatus.OK if det.ok else DiagnosticStatus.WARN,
                              message="ok" if det.ok else det.reason)
        kv = {"detected": str(det.ok).lower(), "markers": str(det.n_markers), "points": str(det.n_points),
              "reprojection_rms_px": f"{det.rms_px:.4f}", "ambiguity_ratio": f"{det.ambiguity_ratio:.3f}",
              "reason": det.reason, "camera_frame": cam, "marker_frame": self.marker_frame,
              "min_marker_px": f"{det.min_marker_px:.1f}", "warning": "; ".join(det.warnings)}
        st.values = [KeyValue(key=k, value=v) for k, v in kv.items()]
        arr = DiagnosticArray(status=[st])
        arr.header = msg.header
        self.status_pub.publish(arr)

    def _on_image(self, msg: Image):
        now = time.monotonic()
        if self.min_period and now - self._last < self.min_period:
            return
        self._last = now
        if self.K is None:
            self._refuse(msg, self.info_problem or "no camera_info yet")
            return
        w, h, bx, by, roi = self.info_size
        prob = fd.image_size_problem(int(msg.width), int(msg.height), w, h, bx, by, roi)
        if prob:
            self._refuse(msg, prob)
            return
        try:
            img = image_to_numpy(msg)
        except ValueError as exc:
            self._refuse(msg, str(exc))
            return
        det = fd.detect(img, self.K, self.D, self.target)
        cam = self.camera_frame or msg.header.frame_id
        if det.ok and not np.isfinite(det.T).all():  # detect() already guarantees this; never publish NaN TF
            det.ok, det.reason = False, "pose is not finite"
        if det.ok:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = cam
            t.child_frame_id = self.marker_frame
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in det.T[:3, 3])
            q = quat_from_R(det.T[:3, :3])
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = q
            self.tf.sendTransform(t)
        self._publish_status(msg, cam, det)
        if self.debug and self.debug_pub.get_subscription_count() > 0 and now - self._last_debug >= self.debug_period:
            self._last_debug = now
            axis = 0.5 * max(self.target.physical_size())
            out = fd.draw(img, det, self.K, self.D, axis)
            if self.debug_width > 0 and out.shape[1] > self.debug_width:
                import cv2

                f = self.debug_width / out.shape[1]
                out = cv2.resize(out, (self.debug_width, int(round(out.shape[0] * f))), interpolation=cv2.INTER_AREA)
            self.debug_pub.publish(numpy_to_image(out, msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = FiducialNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
