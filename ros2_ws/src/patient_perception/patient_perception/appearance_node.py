"""Appearance registration and re-identification over ROS 2 (thin adapter around core).

Services  /perception/register_appearance (delivery_interfaces/RegisterAppearance)
          /perception/find_target         (delivery_interfaces/FindTarget)
Subscribes /camera/image, /camera/depth_image, /camera/camera_info
Publishes  /perception/debug_image (boxes + scores, original header kept)
           /perception/reid_markers (MarkerArray, display only: each person of the last find_target in
           target_frame, green = matched target, grey = others, with the score)
           /perception/reid_decision (std_msgs/String JSON, display only: decision, reason, candidates,
           best score and margin of the last find_target; latched)

* Person boxes come from a pretrained YOLO ONNX model on CPU (``model_path``,
  weights are not in Git). Without weights the services answer ``no_detector``
  instead of inventing boxes. Simulator ground-truth poses/IDs are never used.
* The target is chosen only by comparing stored clothing features
  (core.matching). Only a MATCH gets a position: depth window -> optical
  point -> TF to ``target_frame`` at the image stamp. Any failure returns an
  invalid observation (no fake origin).
* Registration stores only a whole standing person: the box's bottom and top
  edges are put at the person's depth and TF'd to ``target_frame`` (floor z=0).
  A box that starts above ``max_feet_height_m`` or spans less than
  ``min_body_height_m`` (e.g. an upper-body box over a desk) is refused as
  ``partial_body:...`` so the mission observes again (any robot/camera height).
"""
import json
import math
import os
from collections import deque
from pathlib import Path

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformException, TransformListener
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped transforms)

from delivery_interfaces.msg import TargetObservation
from delivery_interfaces.srv import FindTarget, RegisterAppearance
from patient_perception.core import (
    Candidate, extract_appearance, load_appearance, load_config, match_candidates, save_appearance,
)
from patient_perception.core.detector import OnnxPersonDetector
from target_navigation.core.depth import (
    DepthSettings, Intrinsics, body_extent, depth_to_meters, estimate_person_point, full_body_reason,
    newest_synced_pair, stamps_close,
)


class AppearanceNode(Node):
    def __init__(self):
        super().__init__("appearance")
        share = get_package_share_directory("patient_perception")
        p = self.declare_parameter
        p("feature_config", os.path.join(share, "config", "appearance_features.yaml"))
        p("model_path", "weights/yolo26n.onnx")
        p("detector_input_size", 640)
        p("detector_conf", 0.4)
        p("reference_dir", "data/reference")
        p("target_frame", "map")
        p("max_image_age_s", 1.0)
        p("max_rgb_depth_dt_s", 0.05)
        p("tf_timeout_s", 0.3)
        p("require_all_parts_at_registration", True)
        p("require_full_body_at_registration", True)
        p("max_feet_height_m", 0.3)       # box bottom above this = legs not in the box
        p("min_body_height_m", 1.2)       # standing patient models are about 1.7 m

        self.feature_cfg, self.match_cfg = load_config(self.get_parameter("feature_config").value)
        self.bridge = CvBridge()
        self.detector = None
        model = Path(self.get_parameter("model_path").value)
        try:
            self.detector = OnnxPersonDetector(model, self.get_parameter("detector_input_size").value,
                                               self.get_parameter("detector_conf").value)
            self.get_logger().info(f"detector loaded: {model}")
        except (FileNotFoundError, cv2.error) as exc:
            self.get_logger().error(f"no person detector ({exc}); services will answer no_detector")

        self.rgb = self.depth = self.info = None
        # The RGB-D sensor stamps both images of a frame alike, but they arrive on separate topics:
        # the newest of each differed in 21 % of samples (docs/08 2026-11-27). Keep a few frames
        # (10 Hz) so a MATCH is located with the depth of its own frame.
        self._rgb_buf, self._depth_buf = deque(maxlen=8), deque(maxlen=8)
        self.create_subscription(Image, "/camera/image", self._on_rgb, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/depth_image", self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera/camera_info", lambda m: setattr(self, "info", m),
                                 qos_profile_sensor_data)
        self.debug_pub = self.create_publisher(Image, "/perception/debug_image", 2)
        self.reid_pub = self.create_publisher(MarkerArray, "/perception/reid_markers", 2)
        p("reid_marker_lifetime_s", 30.0)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.decision_pub = self.create_publisher(String, "/perception/reid_decision", latched)
        self.tf_buffer = Buffer()
        # Own thread: _locate waits up to tf_timeout_s inside a service callback, and with the default
        # (spin_thread=False) no TF arrives while that callback blocks the executor, so a frame 2 ms
        # newer than the last TF always timed out (tf_unavailable: extrapolation, docs/08 2026-11-28).
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.create_service(RegisterAppearance, "/perception/register_appearance", self._register)
        self.create_service(FindTarget, "/perception/find_target", self._find)
        self._ref_cache = {}

    # ---- helpers ----------------------------------------------------------
    def _on_rgb(self, msg):
        self.rgb = msg
        self._rgb_buf.append(msg)

    def _on_depth(self, msg):
        self.depth = msg
        self._depth_buf.append(msg)

    def _synced_rgb(self):
        """Newest fresh RGB frame with its own depth frame, else the newest RGB and no depth."""
        rgbs, depths = list(self._rgb_buf), list(self._depth_buf)
        pair = newest_synced_pair([Time.from_msg(m.header.stamp).nanoseconds for m in rgbs],
                                  [Time.from_msg(m.header.stamp).nanoseconds for m in depths],
                                  self.get_parameter("max_rgb_depth_dt_s").value)
        if pair is not None:
            msg, why = self._fresh_rgb(rgbs[pair[0]])
            if msg is not None:
                return msg, depths[pair[1]], why
        msg, why = self._fresh_rgb()
        return msg, None, why

    def _fresh_rgb(self, msg=None):
        msg = self.rgb if msg is None else msg
        if msg is None:
            return None, "no_image"
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if age > self.get_parameter("max_image_age_s").value:
            return None, f"stale_image:{age:.2f}s"
        return msg, "ok"

    def _detect(self, msg):
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        dets = self.detector.detect(image)
        return image, dets

    def _publish_debug(self, msg, image, dets, labels):
        if self.debug_pub.get_subscription_count() == 0:
            return
        canvas = image.copy()
        for det, label in zip(dets, labels):
            x1, y1, x2, y2 = (int(v) for v in det.bbox)
            cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(canvas, label, (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        out = self.bridge.cv2_to_imgmsg(canvas, encoding="bgr8")
        out.header = msg.header  # keep original stamp/frame
        self.debug_pub.publish(out)

    # ---- services ---------------------------------------------------------
    def _register(self, req, res):
        res.success = False
        if self.detector is None:
            res.reason = "no_detector"
            return res
        msg, depth_msg, why = self._synced_rgb()  # same-frame depth for the full-body check
        if msg is None:
            res.reason = why
            return res
        image, dets = self._detect(msg)
        self._publish_debug(msg, image, dets, [f"person {d.score:.2f}" for d in dets])
        if not dets:
            res.reason = "no_person"
            return res
        if len(dets) > 1:
            res.reason = f"multiple_people:{len(dets)}"  # registration area must show one patient
            return res
        app = extract_appearance(image, dets[0].bbox, self.feature_cfg)
        need_all = self.get_parameter("require_all_parts_at_registration").value
        if not app.valid or (need_all and len(app.valid_parts()) < 2):
            res.reason = "invalid_appearance:" + ",".join(f"{k}={v.reason}" for k, v in app.parts.items())
            return res
        if self.get_parameter("require_full_body_at_registration").value:
            body = self._full_body(msg, dets[0].bbox, depth_msg)
            box = ",".join(str(int(v)) for v in dets[0].bbox)
            if body != "ok":
                self.get_logger().warn(f"register {req.delivery_id}: {body} bbox=[{box}] score={dets[0].score:.2f}")
                res.reason = body
                return res
        folder = Path(self.get_parameter("reference_dir").value) / req.delivery_id
        path = save_appearance(app, folder / "appearance.json")
        cv2.imwrite(str(folder / "reference.png"), image)
        self._ref_cache[str(path)] = app
        res.success, res.reason = True, "ok"
        res.appearance_path, res.feature_version = str(path), app.config_version
        self.get_logger().info(f"registered {req.delivery_id}: parts={app.valid_parts()} -> {path}")
        return res

    def _full_body(self, rgb_msg, bbox, depth_msg=None):
        """``ok`` if the box spans a standing person from the floor, else the reason (see module doc)."""
        depth_msg = self.depth if depth_msg is None else depth_msg
        obs = TargetObservation()
        self._locate(rgb_msg, bbox, obs, depth_msg)
        if not obs.valid:
            return f"body_check_unavailable:{obs.reason}"
        try:
            tf = self.tf_buffer.lookup_transform(self.get_parameter("target_frame").value, depth_msg.header.frame_id,
                                                 Time.from_msg(depth_msg.header.stamp),
                                                 timeout=Duration(seconds=self.get_parameter("tf_timeout_s").value))
        except TransformException as exc:
            return f"body_check_unavailable:tf_unavailable:{exc}"
        t, q = tf.transform.translation, tf.transform.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        rot = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
               [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
               [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        k = Intrinsics.from_k(self.info.width, self.info.height, self.info.k)
        extent = body_extent(bbox, k, (obs.position.x, obs.position.y, obs.position.z), (t.x, t.y, t.z), rot)
        reason = full_body_reason(extent, self.get_parameter("max_feet_height_m").value,
                                  self.get_parameter("min_body_height_m").value)
        if extent.valid:
            self.get_logger().info(f"register body: feet={extent.bottom_z:.2f}m top={extent.top_z:.2f}m -> {reason}")
        return reason

    def _find(self, req, res):
        res.decision, res.observation.valid = "hold", False
        if self.detector is None:
            res.reason = res.observation.reason = "no_detector"
            return res
        msg, depth_msg, why = self._synced_rgb()
        if msg is None:
            res.reason = res.observation.reason = why
            return res
        try:
            ref = self._ref_cache.get(req.appearance_path) or load_appearance(req.appearance_path)
        except (OSError, ValueError, KeyError) as exc:
            res.reason = res.observation.reason = f"reference_unavailable:{exc}"
            return res
        self._ref_cache[req.appearance_path] = ref
        image, dets = self._detect(msg)
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        candidates = [
            Candidate(f"{stamp_ns}-{i}", extract_appearance(image, d.bbox, self.feature_cfg), d.bbox,
                      msg.header.frame_id, stamp_ns, d.score)
            for i, d in enumerate(dets)
        ]
        result = match_candidates(ref, candidates, self.match_cfg)
        scores = {c.observation_id: cmp.score for c, cmp in result.ranked}
        self._publish_debug(msg, image, dets, [
            f"{(scores.get(c.observation_id) or float('nan')):.2f}" for c in candidates])
        res.decision, res.reason = result.decision, result.reason
        obs = res.observation
        obs.match_score = float(result.best_score) if result.best_score is not None else float("nan")
        obs.match_margin = float(result.margin) if result.margin is not None else float("nan")
        self.decision_pub.publish(String(data=json.dumps({
            "delivery_id": req.delivery_id, "decision": result.decision, "reason": result.reason,
            "candidates": len(dets), "best": None if not math.isfinite(obs.match_score) else round(obs.match_score, 3),
            "margin": None if not math.isfinite(obs.match_margin) else round(obs.match_margin, 3)})))
        self.get_logger().info(f"find {req.delivery_id}: {result.decision} {result.reason} "
                               f"best={obs.match_score:.3f} margin={obs.match_margin:.3f} n={len(dets)}")
        if result.decision != "match":
            obs.reason = result.reason
            self._publish_reid_markers(msg, depth_msg, candidates, scores, None, None)
            return res
        obs.observation_id = result.best.observation_id
        self._locate(msg, result.best.bbox, obs, depth_msg)
        self._log_locate(req.delivery_id, msg, result.best.bbox, obs, synced=depth_msg is not None)
        self._publish_reid_markers(msg, depth_msg, candidates, scores, result.best.observation_id, obs)
        return res

    def _publish_reid_markers(self, msg, depth_msg, candidates, scores, match_id, match_obs):
        """Display only: locate every candidate (depth + TF) and mark it; the decision is already made."""
        if self.reid_pub.get_subscription_count() == 0:
            return
        out = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        life = Duration(seconds=self.get_parameter("reid_marker_lifetime_s").value).to_msg()
        for i, cand in enumerate(candidates):
            matched = cand.observation_id == match_id
            if matched and match_obs is not None:
                pos = match_obs
            else:
                pos = TargetObservation()
                self._locate(msg, cand.bbox, pos, depth_msg)
            if not pos.valid:
                continue
            score = scores.get(cand.observation_id)
            r, g, b = (0.1, 0.9, 0.2) if matched else (0.6, 0.6, 0.6)
            for kind in ("sphere", "text"):
                m = Marker()
                m.header.frame_id = pos.header.frame_id
                m.header.stamp = msg.header.stamp
                m.ns, m.id, m.action, m.lifetime = f"reid_{kind}", i, Marker.ADD, life
                m.pose.position.x, m.pose.position.y = pos.position.x, pos.position.y
                m.pose.orientation.w = 1.0
                m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.9
                if kind == "sphere":
                    m.type = Marker.SPHERE
                    m.pose.position.z = 1.0
                    m.scale.x = m.scale.y = m.scale.z = 0.55 if matched else 0.45
                else:
                    m.type = Marker.TEXT_VIEW_FACING
                    m.pose.position.y += 0.6  # beside the sphere in the top-down view
                    m.pose.position.z = 1.6
                    m.scale.z = 0.4
                    m.color.a = 1.0
                    txt = "--" if score is None else f"{score:.2f}"
                    m.text = f"MATCH {txt}" if matched else txt
                out.markers.append(m)
        self.reid_pub.publish(out)

    def _camera_pose(self, frame_id):
        """Latest camera pose (x, y, yaw) in target_frame, or None. For logs only."""
        try:
            tf = self.tf_buffer.lookup_transform(self.get_parameter("target_frame").value, frame_id, Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def _log_locate(self, delivery_id, rgb_msg, bbox, obs, synced=False):
        """Why a MATCH did or did not get a position (depth/TF), with the camera pose at that moment."""
        cam = self._camera_pose(rgb_msg.header.frame_id)
        cam_txt = f"cam=({cam[0]:.2f},{cam[1]:.2f},{cam[2]:.2f}rad)" if cam else "cam=unknown"
        cam_txt += f" pair={'synced' if synced else 'latest'}"
        box = ",".join(str(int(v)) for v in bbox)
        if obs.valid:
            self.get_logger().info(
                f"locate {delivery_id}: ok pos=({obs.position.x:.2f},{obs.position.y:.2f}) "
                f"depth={obs.depth_m:.2f}m samples={obs.depth_samples} bbox=[{box}] {cam_txt}")
        else:
            self.get_logger().warn(
                f"locate {delivery_id}: no_position reason={obs.reason} samples={obs.depth_samples} "
                f"bbox=[{box}] {cam_txt}")

    def _locate(self, rgb_msg, bbox, obs, depth_msg=None):
        depth_msg = self.depth if depth_msg is None else depth_msg
        info = self.info
        if depth_msg is None or info is None:
            obs.reason = "no_depth_or_camera_info"
            return
        if not stamps_close(Time.from_msg(rgb_msg.header.stamp).nanoseconds,
                            Time.from_msg(depth_msg.header.stamp).nanoseconds,
                            self.get_parameter("max_rgb_depth_dt_s").value):
            obs.reason = "rgb_depth_not_synchronized"
            return
        try:
            depth = depth_to_meters(self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough"),
                                    depth_msg.encoding)
        except ValueError as exc:
            obs.reason = f"depth_encoding:{exc}"
            return
        k = Intrinsics.from_k(info.width, info.height, info.k)
        est = estimate_person_point(depth, bbox, k, DepthSettings(), rgb_size=(rgb_msg.width, rgb_msg.height))
        obs.depth_samples = est.samples
        if not est.valid:
            obs.reason = est.reason
            return
        pt = PointStamped()
        pt.header = depth_msg.header  # optical frame at the depth stamp
        pt.point.x, pt.point.y, pt.point.z = est.point_optical
        try:
            out = self.tf_buffer.transform(pt, self.get_parameter("target_frame").value,
                                           timeout=Duration(seconds=self.get_parameter("tf_timeout_s").value))
        except TransformException as exc:
            obs.reason = f"tf_unavailable:{exc}"
            return
        obs.header = out.header
        obs.position = out.point
        obs.depth_m = float(est.depth_m)
        if not all(math.isfinite(v) for v in (out.point.x, out.point.y)):
            obs.reason = "non_finite_position"
            return
        obs.valid, obs.reason = True, "ok"


def main():
    rclpy.init()
    node = AppearanceNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 - RCLError "context is not valid" when launch shuts down first
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
