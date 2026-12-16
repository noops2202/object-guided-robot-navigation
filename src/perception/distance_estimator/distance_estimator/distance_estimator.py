#!/usr/bin/env python3

import rclpy
import rclpy.duration
import rclpy.time
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Float32
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped

from yolo_msgs.msg import DetectionArray

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
import message_filters

import tf2_ros
import tf2_geometry_msgs


def depth_to_meters(patch: np.ndarray, encoding: str) -> np.ndarray:
    if encoding == "16UC1":
        return patch.astype(np.float32) / 1000.0
    elif encoding == "32FC1":
        return patch.astype(np.float32)
    else:
        raise ValueError(f"Unsupported depth encoding: '{encoding}'.")


def estimate_distance(values: np.ndarray, percentile: float = 10.0) -> float | None:
    if values.size == 0:
        return None
    return float(np.percentile(values, percentile))


class DistanceEstimator(Node):

    def __init__(self):
        super().__init__("distance_estimator_node")

        self.declare_parameter("detection_topic", "/detections")
        self.declare_parameter("depth_topic", "/stereo/image_raw")
        self.declare_parameter("camera_info_topic", "/oak/stereo/camera_info")
        self.declare_parameter("output_distance_topic", "/detection/distance")
        self.declare_parameter("output_debug_topic", "/detection/debug_image")
        self.declare_parameter("publish_debug_image", True)

        self.declare_parameter("queue_size", 10)
        self.declare_parameter("sync_slop", 0.05)

        self.declare_parameter("min_depth_m", 0.2)
        self.declare_parameter("max_depth_m", 20.0)
        self.declare_parameter("inner_roi_scale", 0.8)
        self.declare_parameter("min_valid_pixels", 10)
        self.declare_parameter("depth_percentile", 50.0)
        self.declare_parameter("target_classes", [""])
        self.declare_parameter("robot_base_frame", "base_link")

        p = self._params = {}
        for name in [
            "detection_topic",
            "depth_topic",
            "camera_info_topic",
            "output_distance_topic",
            "output_debug_topic",
            "publish_debug_image",
            "queue_size",
            "sync_slop",
            "min_depth_m",
            "max_depth_m",
            "inner_roi_scale",
            "min_valid_pixels",
            "depth_percentile",
            "target_classes",
            "robot_base_frame",
        ]:
            p[name] = self.get_parameter(name).value

        self.target_classes: set[str] = {c for c in p["target_classes"] if c}

        self._fx: float | None = None
        self._fy: float | None = None
        self._cx_intr: float | None = None
        self._cy_intr: float | None = None

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self.dist_pub = self.create_publisher(Float32, p["output_distance_topic"], 10)
        self.debug_pub = None
        if p["publish_debug_image"]:
            self.debug_pub = self.create_publisher(Image, p["output_debug_topic"], 10)

        self._cam_info_sub = self.create_subscription(
            CameraInfo, p["camera_info_topic"], self._camera_info_cb, 1
        )

        qs = int(p["queue_size"])
        det_sub = message_filters.Subscriber(self, DetectionArray, p["detection_topic"])
        depth_sub = message_filters.Subscriber(self, Image, p["depth_topic"])
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [det_sub, depth_sub], queue_size=qs, slop=float(p["sync_slop"])
        )
        self.sync.registerCallback(self._synced_callback)

        self.bridge = CvBridge()

        self.get_logger().info(
            f"DistanceEstimator started.\n"
            f"  detections   : {p['detection_topic']}\n"
            f"  depth        : {p['depth_topic']}\n"
            f"  camera_info  : {p['camera_info_topic']}\n"
            f"  output       : {p['output_distance_topic']}\n"
            f"  base_frame   : {p['robot_base_frame']}\n"
            f"  roi_scale    : {p['inner_roi_scale']}\n"
            f"  percentile   : {p['depth_percentile']}\n"
            f"  depth range  : [{p['min_depth_m']}, {p['max_depth_m']}] m\n"
            f"  classes      : {self.target_classes or 'all'}"
        )

    def _camera_info_cb(self, msg: CameraInfo):
        if self._fx is not None:
            return
        K = msg.k
        self._fx = float(K[0])
        self._fy = float(K[4])
        self._cx_intr = float(K[2])
        self._cy_intr = float(K[5])
        self.get_logger().info(
            f"Camera intrinsics: fx={self._fx:.1f} fy={self._fy:.1f} "
            f"cx={self._cx_intr:.1f} cy={self._cy_intr:.1f}"
        )
        self.destroy_subscription(self._cam_info_sub)

    def _to_ground_distance(
        self, u: float, v: float, d: float, camera_frame: str, stamp
    ) -> float | None:
        if self._fx is None:
            self.get_logger().warn(
                "Camera intrinsics not yet received — falling back to raw depth.",
                throttle_duration_sec=5.0,
            )
            return None

        pt = PointStamped()
        pt.header.frame_id = camera_frame
        pt.header.stamp = stamp
        pt.point.x = (u - self._cx_intr) * d / self._fx
        pt.point.y = (v - self._cy_intr) * d / self._fy
        pt.point.z = d

        base_frame = self._params["robot_base_frame"]
        try:
            pt_base = self._tf_buffer.transform(
                pt, base_frame, timeout=rclpy.duration.Duration(seconds=0.05)
            )
        except Exception as exc:
            self.get_logger().warn(
                f"TF {camera_frame} → {base_frame} failed: {exc}",
                throttle_duration_sec=5.0,
            )
            return None

        return float(np.sqrt(pt_base.point.x**2 + pt_base.point.y**2))

    def _synced_callback(self, det_msg: DetectionArray, depth_msg: Image):

        try:
            raw_depth = self.bridge.imgmsg_to_cv2(
                depth_msg, desired_encoding="passthrough"
            )
        except CvBridgeError as exc:
            self.get_logger().error(
                f"cv_bridge decode failed: {exc}", throttle_duration_sec=2.0
            )
            return

        encoding = depth_msg.encoding
        if encoding not in ("16UC1", "32FC1"):
            self.get_logger().warn(
                f"Unsupported encoding '{encoding}'.", throttle_duration_sec=10.0
            )
            return

        camera_frame = depth_msg.header.frame_id
        img_h, img_w = raw_depth.shape[:2]
        detections = det_msg.detections
        if not detections:
            return

        debug_frame = None
        if self.debug_pub is not None:
            vis = raw_depth.astype(np.float32) / (
                1000.0 if encoding == "16UC1" else 1.0
            )
            vis_norm = cv2.normalize(vis, None, 0, 255, cv2.NORM_MINMAX)
            debug_frame = cv2.cvtColor(vis_norm.astype(np.uint8), cv2.COLOR_GRAY2BGR)

        best_distance: float | None = None

        for det in detections:
            class_name = getattr(det, "class_name", "")
            if self.target_classes and class_name not in self.target_classes:
                continue

            confidence = getattr(det, "score", getattr(det, "confidence", 0.0))

            bbox = det.bbox
            try:
                cx = float(bbox.center.position.x)
                cy = float(bbox.center.position.y)
            except AttributeError:
                cx = float(bbox.center.x)
                cy = float(bbox.center.y)
            try:
                bw = float(bbox.size.x)
                bh = float(bbox.size.y)
            except AttributeError:
                bw = float(bbox.size_x)
                bh = float(bbox.size_y)

            if not (0 <= cx < img_w and 0 <= cy < img_h):
                self.get_logger().warn(
                    f"BBox centre ({cx:.0f},{cy:.0f}) outside image ({img_w}×{img_h}).",
                    throttle_duration_sec=2.0,
                )
                continue

            scale = float(self._params["inner_roi_scale"])
            x1 = int(np.clip(cx - bw * scale / 2, 0, img_w - 1))
            x2 = int(np.clip(cx + bw * scale / 2, 0, img_w - 1))
            y1 = int(np.clip(cy - bh * scale / 2, 0, img_h - 1))
            y2 = int(np.clip(cy + bh * scale / 2, 0, img_h - 1))

            if x2 <= x1 or y2 <= y1:
                self.get_logger().warn(
                    f"Degenerate ROI at ({cx:.0f},{cy:.0f}).", throttle_duration_sec=2.0
                )
                continue

            roi_m = depth_to_meters(raw_depth[y1:y2, x1:x2], encoding)
            min_d = float(self._params["min_depth_m"])
            max_d = float(self._params["max_depth_m"])
            valid = roi_m[
                np.isfinite(roi_m) & (roi_m > 0.0) & (roi_m >= min_d) & (roi_m <= max_d)
            ]

            if valid.size < int(self._params["min_valid_pixels"]):
                self.get_logger().warn(
                    f"[{class_name}] too few valid depth pixels "
                    f"({valid.size} < {self._params['min_valid_pixels']}).",
                    throttle_duration_sec=2.0,
                )
                continue

            d = estimate_distance(
                valid, percentile=float(self._params["depth_percentile"])
            )
            if d is None:
                continue

            ground_dist = self._to_ground_distance(
                cx, cy, d, camera_frame, depth_msg.header.stamp
            )

            if ground_dist is None:
                ground_dist = d

            self.get_logger().debug(
                f"[{class_name}] conf={confidence:.2f} "
                f"raw_d={d:.3f}m  ground={ground_dist:.3f}m  px={valid.size}"
            )

            if best_distance is None or ground_dist < best_distance:
                best_distance = ground_dist

            if debug_frame is not None:
                bx1 = int(np.clip(cx - bw / 2, 0, img_w - 1))
                by1 = int(np.clip(cy - bh / 2, 0, img_h - 1))
                bx2 = int(np.clip(cx + bw / 2, 0, img_w - 1))
                by2 = int(np.clip(cy + bh / 2, 0, img_h - 1))

                overlay = debug_frame.copy()
                cv2.rectangle(overlay, (bx1, by1), (bx2, by2), (0, 200, 0), -1)
                cv2.rectangle(overlay, (x1, y1), (x2, y2), (0, 200, 200), -1)
                cv2.addWeighted(overlay, 0.25, debug_frame, 0.75, 0, debug_frame)

                cv2.rectangle(debug_frame, (bx1, by1), (bx2, by2), (0, 255, 0), 2)
                cv2.rectangle(debug_frame, (x1, y1), (x2, y2), (0, 255, 255), 1)

                label = f"{class_name}  {ground_dist:.2f} m"
                cv2.putText(
                    debug_frame,
                    label,
                    (bx1, max(by1 - 6, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    1,
                    cv2.LINE_AA,
                )

        if best_distance is not None:
            out = Float32()
            out.data = best_distance
            self.dist_pub.publish(out)

        if debug_frame is not None and self.debug_pub is not None:
            self._draw_legend(debug_frame)
            try:
                dbg = self.bridge.cv2_to_imgmsg(debug_frame, encoding="bgr8")
                dbg.header = depth_msg.header
                self.debug_pub.publish(dbg)
            except CvBridgeError as exc:
                self.get_logger().error(
                    f"cv_bridge encode failed: {exc}", throttle_duration_sec=2.0
                )

    @staticmethod
    def _draw_legend(frame: np.ndarray) -> None:
        entries = [
            ((0, 255, 0), "Bounding Box"),
            ((0, 255, 255), "Inner ROI"),
        ]
        x0, y0, pad, lh = 10, 10, 6, 20
        box_w = 160
        box_h = pad * 2 + len(entries) * lh

        overlay = frame.copy()
        cv2.rectangle(overlay, (x0, y0), (x0 + box_w, y0 + box_h), (20, 20, 20), -1)
        cv2.addWeighted(overlay, 0.6, frame, 0.4, 0, frame)

        for i, (color, label) in enumerate(entries):
            ey = y0 + pad + i * lh + lh // 2
            cv2.rectangle(frame, (x0 + pad, ey - 5), (x0 + pad + 14, ey + 5), color, -1)
            cv2.putText(
                frame,
                label,
                (x0 + pad + 18, ey + 4),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                (220, 220, 220),
                1,
                cv2.LINE_AA,
            )


def main(args=None):
    rclpy.init(args=args)
    node = DistanceEstimator()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down.")
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
