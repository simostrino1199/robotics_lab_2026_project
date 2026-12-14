#!/usr/bin/env python3
import math
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import Marker, MarkerArray
from coop_interfaces.msg import DetectedObject
import tf2_ros


def quat_to_rot_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Convert unit quaternion (x, y, z, w) to 3x3 rotation matrix."""
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return np.array([
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)],
        [2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)],
    ], dtype=np.float64)


class MarkerlessVisionNode(Node):
    """
    Markerless RGB-D 3D Object Detector & Quality Classifier.

    Combines HSV color segmentation, contour shape filtering, and depth-based
    height slicing + pinhole back-projection to localize payload cubes in 3D
    (without ArUco/AprilTags) and transform poses via TF2 into world & arm frames.
    """

    def __init__(self):
        super().__init__('markerless_vision_node')

        self.declare_parameter('camera_frame', 'gantry_camera_optical_frame')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('arm_frame', 'arm_base_link')
        self.declare_parameter('cube_half_height', 0.04)

        self.camera_frame = self.get_parameter('camera_frame').value
        self.world_frame = self.get_parameter('world_frame').value
        self.arm_frame = self.get_parameter('arm_frame').value
        self.cube_half_h = float(self.get_parameter('cube_half_height').value)

        self.bridge = CvBridge()
        self.latest_depth = None
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.info_sub = self.create_subscription(
            CameraInfo, '/gantry/rgbd/camera_info', self.info_callback, 10)
        self.depth_sub = self.create_subscription(
            Image, '/gantry/rgbd/depth_image', self.depth_callback, 10)
        self.rgb_sub = self.create_subscription(
            Image, '/gantry/rgbd/image', self.rgb_callback, 10)

        self.incoming_pub = self.create_publisher(DetectedObject, '/vision/incoming_object', 10)
        self.buffer_pub = self.create_publisher(DetectedObject, '/vision/buffer_object', 10)
        self.cradle_pub = self.create_publisher(DetectedObject, '/vision/rover_cradle', 10)
        self.debug_img_pub = self.create_publisher(Image, '/vision/gantry_debug_image', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/vision/markers', 10)

        self.get_logger().info('Markerless RGB-D Vision Node initialized.')

    def info_callback(self, msg: CameraInfo):
        self.fx = msg.k[0]
        self.cx = msg.k[2]
        self.fy = msg.k[4]
        self.cy = msg.k[5]

    def depth_callback(self, msg: Image):
        try:
            depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            depth = np.array(depth, dtype=np.float32)
            if msg.encoding == '16UC1':
                depth = depth / 1000.0
            self.latest_depth = depth
        except Exception as exc:
            self.get_logger().warn(f'Depth conversion failed: {exc}')

    def transform_point(self, pt_cam: np.ndarray, target_frame: str):
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                target_frame, self.camera_frame, rclpy.time.Time())
            t = tf_stamped.transform.translation
            q = tf_stamped.transform.rotation
            R = quat_to_rot_matrix(q.x, q.y, q.z, q.w)
            p_out = R @ pt_cam + np.array([t.x, t.y, t.z], dtype=np.float64)
            return p_out
        except Exception:
            return None

    def extract_color_masks(self, hsv: np.ndarray):
        red1 = cv2.inRange(hsv, np.array([0, 100, 75]), np.array([12, 255, 255]))
        red2 = cv2.inRange(hsv, np.array([168, 100, 75]), np.array([180, 255, 255]))
        red = cv2.bitwise_or(red1, red2)

        green = cv2.inRange(hsv, np.array([40, 85, 70]), np.array([85, 255, 255]))
        blue = cv2.inRange(hsv, np.array([100, 100, 70]), np.array([135, 255, 255]))
        cyan = cv2.inRange(hsv, np.array([82, 90, 90]), np.array([102, 255, 255]))
        return {'red': red, 'green': green, 'blue': blue, 'cyan': cyan}

    def detect_candidates(self, mask: np.ndarray, depth: np.ndarray,
                          min_area=250.0, max_area=4000.0, max_depth=1.35):
        kernel = np.ones((3, 3), np.uint8)
        clean = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        clean = cv2.morphologyEx(clean, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area or area > max_area:
                continue

            x, y, w, h = cv2.boundingRect(cnt)
            if w < 6 or h < 6:
                continue
            aspect = float(w) / float(h)
            if aspect < 0.45 or aspect > 2.2:
                continue

            roi_mask = np.zeros(depth.shape, dtype=np.uint8)
            cv2.drawContours(roi_mask, [cnt], -1, 255, thickness=-1)

            valid = (roi_mask > 0) & np.isfinite(depth) & (depth > 0.2) & (depth < max_depth)
            if np.count_nonzero(valid) < 25:
                continue

            z_vals = depth[valid]
            # Slice top surface of the 3D object (within 3 cm of closest point in contour)
            z_min = float(np.percentile(z_vals, 10))
            top_mask = valid & (depth <= z_min + 0.03)
            if np.count_nonzero(top_mask) < 15:
                top_mask = valid

            vs, us = np.where(top_mask)
            u_c = float(np.mean(us))
            v_c = float(np.mean(vs))
            z_c = float(np.median(depth[top_mask]))

            # Pinhole back-projection into camera optical frame
            X_c = (u_c - self.cx) * z_c / self.fx
            Y_c = (v_c - self.cy) * z_c / self.fy
            Z_c = z_c
            pt_cam = np.array([X_c, Y_c, Z_c], dtype=np.float64)

            pt_world = self.transform_point(pt_cam, self.world_frame)
            pt_arm = self.transform_point(pt_cam, self.arm_frame)
            if pt_world is None or pt_arm is None:
                continue

            candidates.append({
                'bbox': (x, y, w, h),
                'u': int(round(u_c)),
                'v': int(round(v_c)),
                'area': float(area),
                'depth': z_c,
                'pt_world': pt_world,
                'pt_arm': pt_arm,
            })

        return candidates

    def make_msg(self, header, label: str, cand) -> DetectedObject:
        msg = DetectedObject()
        msg.header = header
        msg.header.frame_id = self.world_frame
        msg.color_label = label
        if cand is None:
            msg.detected = False
            return msg

        msg.detected = True
        # Top face detected; report top grasp height and center
        msg.position_world.x = float(cand['pt_world'][0])
        msg.position_world.y = float(cand['pt_world'][1])
        msg.position_world.z = float(cand['pt_world'][2])
        msg.position_arm.x = float(cand['pt_arm'][0])
        msg.position_arm.y = float(cand['pt_arm'][1])
        msg.position_arm.z = float(cand['pt_arm'][2])
        msg.area_px = cand['area']
        msg.confidence = min(1.0, cand['area'] / 1200.0)
        return msg

    def rgb_callback(self, msg: Image):
        if self.latest_depth is None or self.fx is None:
            return

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warn(f'RGB conversion failed: {exc}')
            return

        depth = self.latest_depth
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        masks = self.extract_color_masks(hsv)

        debug_img = bgr.copy()
        markers = MarkerArray()

        # 1. Incoming cube on Rover (x_world < 1.25 m, red or green)
        incoming_cand = None
        incoming_label = 'none'
        for color_name in ('red', 'green'):
            cands = self.detect_candidates(masks[color_name], depth, min_area=250.0, max_area=3500.0)
            rover_cands = [c for c in cands if c['pt_world'][0] < 1.25 and 0.22 < c['pt_world'][2] < 0.50]
            if rover_cands:
                incoming_cand = max(rover_cands, key=lambda c: c['area'])
                incoming_label = color_name
                break

        # 2. Validated buffer cube on Blue Buffer Pad (depth < 1.015 m isolates raised cube above pad)
        blue_raised_mask = masks['blue'].copy()
        valid_depth = np.isfinite(depth) & (depth > 0.2) & (depth < 1.015)
        blue_raised_mask[~valid_depth] = 0
        blue_cands = self.detect_candidates(blue_raised_mask, depth, min_area=250.0, max_area=3500.0)
        buffer_cands = [
            c for c in blue_cands
            if c['pt_world'][0] > 1.25 and c['pt_world'][1] < -0.15 and c['pt_world'][2] > 0.43
        ]
        buffer_cand = max(buffer_cands, key=lambda c: c['area']) if buffer_cands else None

        # 3. Rover cyan cradle (x_world < 1.25 m)
        cradle_cands = self.detect_candidates(masks['cyan'], depth, min_area=400.0, max_area=6500.0)
        rover_cradles = [c for c in cradle_cands if c['pt_world'][0] < 1.25]
        cradle_cand = max(rover_cradles, key=lambda c: c['area']) if rover_cradles else None

        self.incoming_pub.publish(self.make_msg(msg.header, incoming_label, incoming_cand))
        self.buffer_pub.publish(self.make_msg(msg.header, 'blue', buffer_cand))
        self.cradle_pub.publish(self.make_msg(msg.header, 'cyan', cradle_cand))

        # Annotate debug image & RViz markers
        draw_items = [
            (incoming_cand, f'INCOMING:{incoming_label.upper()}',
             (0, 0, 255) if incoming_label == 'red' else (0, 220, 0), 0),
            (buffer_cand, 'BUFFER:BLUE', (255, 140, 0), 1),
            (cradle_cand, 'ROVER_CRADLE', (255, 255, 0), 2),
        ]

        for cand, text, bgr_col, mid in draw_items:
            if cand is None:
                continue
            x, y, w, h = cand['bbox']
            cv2.rectangle(debug_img, (x, y), (x + w, y + h), bgr_col, 2)
            cv2.circle(debug_img, (cand['u'], cand['v']), 4, (255, 255, 255), -1)
            pa = cand['pt_arm']
            cv2.putText(
                debug_img,
                f'{text} ({pa[0]:.2f},{pa[1]:.2f},{pa[2]:.2f})',
                (max(5, x - 20), max(18, y - 6)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, bgr_col, 2)

            m = Marker()
            m.header = msg.header
            m.header.frame_id = self.world_frame
            m.ns = 'markerless_vision'
            m.id = mid
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(cand['pt_world'][0])
            m.pose.position.y = float(cand['pt_world'][1])
            m.pose.position.z = float(cand['pt_world'][2])
            m.pose.orientation.w = 1.0
            m.scale.x = 0.06
            m.scale.y = 0.06
            m.scale.z = 0.06
            m.color.r = float(bgr_col[2]) / 255.0
            m.color.g = float(bgr_col[1]) / 255.0
            m.color.b = float(bgr_col[0]) / 255.0
            m.color.a = 0.9
            markers.markers.append(m)

        self.marker_pub.publish(markers)
        try:
            dbg_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding='bgr8')
            dbg_msg.header = msg.header
            self.debug_img_pub.publish(dbg_msg)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = MarkerlessVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
