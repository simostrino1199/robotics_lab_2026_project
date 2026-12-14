#!/usr/bin/env python3
import csv
import math
import threading
import time
import numpy as np
import cv2

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from coop_interfaces.action import NavigateAndDock


def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class VisionNavNode(Node):
    """
    Vision-Based Navigation & Visual Docking Action Server.

    Uses Image-Based Visual Servoing (IBVS) on markerless colored beacons
    observed by the Rover's onboard RGB-D camera, fused with 2D LiDAR
    reactive obstacle avoidance during corridor traversal.
    """

    def __init__(self):
        super().__init__('vision_nav_node')
        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('max_linear_vel', 0.36)
        self.declare_parameter('max_angular_vel', 0.85)
        self.declare_parameter('k_omega_vis', 1.45)
        self.declare_parameter('telemetry_csv', '/tmp/rover_nav_telemetry.csv')

        self.max_v = float(self.get_parameter('max_linear_vel').value)
        self.max_w = float(self.get_parameter('max_angular_vel').value)
        self.k_w = float(self.get_parameter('k_omega_vis').value)
        self.csv_path = self.get_parameter('telemetry_csv').value

        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest_rgb = None
        self.latest_depth = None
        self.latest_scan = None
        self.fx = 418.0
        self.cx = 320.0
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.active_beacon_color = 'yellow'

        self.cmd_pub = self.create_publisher(Twist, '/rover/cmd_vel', 10)
        self.debug_pub = self.create_publisher(Image, '/vision/rover_debug_image', 10)

        self.create_subscription(CameraInfo, '/rover/rgbd/camera_info', self.info_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Image, '/rover/rgbd/image', self.rgb_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Image, '/rover/rgbd/depth_image', self.depth_cb, 10, callback_group=self.cb_group)
        self.create_subscription(LaserScan, '/rover/scan', self.scan_cb, 10, callback_group=self.cb_group)
        self.create_subscription(Odometry, '/rover/odom', self.odom_cb, 10, callback_group=self.cb_group)

        self._action_server = ActionServer(
            self,
            NavigateAndDock,
            '/rover/navigate_and_dock',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.cb_group,
        )

        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'time_s', 'x_odom', 'y_odom', 'yaw_odom',
            'beacon_visible', 'depth_m', 'lateral_err_px', 'v_cmd', 'w_cmd', 'min_lidar_m'
        ])
        self.t0 = time.monotonic()

        self.get_logger().info('Vision-Based Navigation Action Server ready on /rover/navigate_and_dock.')

    def destroy_node(self):
        try:
            self.csv_file.close()
        except Exception:
            pass
        super().destroy_node()

    def info_cb(self, msg: CameraInfo):
        with self.lock:
            if msg.k[0] > 1.0:
                self.fx = float(msg.k[0])
                self.cx = float(msg.k[2])

    def rgb_cb(self, msg: Image):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self.lock:
                self.latest_rgb = bgr
        except Exception:
            pass

    def depth_cb(self, msg: Image):
        try:
            d = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            d = np.array(d, dtype=np.float32)
            if msg.encoding == '16UC1':
                d = d / 1000.0
            with self.lock:
                self.latest_depth = d
        except Exception:
            pass

    def scan_cb(self, msg: LaserScan):
        with self.lock:
            self.latest_scan = msg

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        with self.lock:
            self.odom_x = float(p.x)
            self.odom_y = float(p.y)
            self.odom_yaw = math.atan2(siny, cosy)

    def detect_beacon(self, bgr: np.ndarray, depth: np.ndarray, color: str):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        if color == 'yellow':
            mask = cv2.inRange(hsv, np.array([20, 110, 100]), np.array([38, 255, 255]))
            box_col = (0, 235, 255)
        else:  # magenta
            mask = cv2.inRange(hsv, np.array([138, 90, 80]), np.array([170, 255, 255]))
            box_col = (255, 0, 220)

        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dbg = bgr.copy()

        if not contours:
            return False, None, None, dbg

        best = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(best)
        if area < 25.0:
            return False, None, None, dbg

        x, y, w, h = cv2.boundingRect(best)
        roi_mask = np.zeros(depth.shape, dtype=np.uint8)
        cv2.drawContours(roi_mask, [best], -1, 255, thickness=-1)
        valid = (roi_mask > 0) & np.isfinite(depth) & (depth > 0.12) & (depth < 7.5)

        if np.count_nonzero(valid) < 10:
            return False, None, None, dbg

        u_c = float(x + w / 2.0)
        v_c = float(y + h / 2.0)
        d_med = float(np.median(depth[valid]))

        cv2.rectangle(dbg, (x, y), (x + w, y + h), box_col, 2)
        cv2.circle(dbg, (int(u_c), int(v_c)), 5, (0, 255, 0), -1)
        cv2.putText(dbg, f'{color.upper()} d={d_med:.2f}m u={u_c:.0f}',
                    (max(5, x), max(20, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, box_col, 2)
        return True, u_c, d_med, dbg

    def get_lidar_sectors(self, scan: LaserScan):
        if scan is None:
            return 5.0, 5.0, 5.0
        ranges = np.array(scan.ranges, dtype=np.float32)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)

        def sector_min(a_min, a_max):
            sel = valid & (angles >= a_min) & (angles <= a_max)
            return float(np.min(ranges[sel])) if np.any(sel) else 5.0

        d_center = sector_min(-0.48, 0.48)
        d_left = sector_min(0.48, 1.80)
        d_right = sector_min(-1.80, -0.48)
        return d_center, d_left, d_right

    def publish_cmd(self, v: float, w: float):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def goal_callback(self, goal_request):
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        goal = goal_handle.request
        self.active_beacon_color = goal.beacon_color
        target_dist = max(0.18, float(goal.target_distance))
        lat_offset = float(np.clip(goal.lateral_offset, -0.08, 0.08))

        self.get_logger().info(
            f"NavigateAndDock goal: zone='{goal.target_zone}', beacon='{goal.beacon_color}', "
            f"target_dist={target_dist:.2f}m, lat_offset={lat_offset:.3f}m")

        # Wait briefly for sensor readiness
        for _ in range(40):
            with self.lock:
                ready = (self.latest_rgb is not None and self.latest_depth is not None)
            if ready:
                break
            time.sleep(0.1)

        # Back up smoothly if starting close to workbench or doing fine lateral realignment
        with self.lock:
            d_c, _, _ = self.get_lidar_sectors(self.latest_scan)
        if goal.target_zone == 'workbench_realign' or (goal.beacon_color == 'magenta' and d_c < 0.65):
            self.get_logger().info('Backing up cleanly from workbench before turning/re-aligning...')
            t_back = time.monotonic()
            while rclpy.ok() and (time.monotonic() - t_back) < 1.6:
                if goal_handle.is_cancel_requested:
                    self.publish_cmd(0.0, 0.0)
                    goal_handle.canceled()
                    return NavigateAndDock.Result(success=False, message='Canceled')
                self.publish_cmd(-0.18, 0.0)
                time.sleep(0.05)
            if goal.beacon_color == 'magenta':
                # Turn north into open corridor to break pillar line-of-sight occlusion
                t_turn = time.monotonic()
                while rclpy.ok() and (time.monotonic() - t_turn) < 2.0:
                    self.publish_cmd(0.0, 0.78)
                    time.sleep(0.05)
                t_fwd = time.monotonic()
                while rclpy.ok() and (time.monotonic() - t_fwd) < 2.0:
                    with self.lock:
                        dc, _, _ = self.get_lidar_sectors(self.latest_scan)
                    if dc < 0.55:
                        break
                    self.publish_cmd(0.24, 0.0)
                    time.sleep(0.05)
            self.publish_cmd(0.0, 0.0)

        feedback = NavigateAndDock.Feedback()
        result = NavigateAndDock.Result()

        settled_ticks = 0
        last_seen_time = -1.0
        search_start_time = None
        has_target_heading = False
        target_heading = 0.0
        last_beacon_dir = 1.0 if goal.beacon_color == 'magenta' else -1.0
        avoid_steer_dir = 1.0
        t_start = time.monotonic()
        timeout_sec = 75.0
        last_dist = 5.0
        last_err_px = 0.0

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.publish_cmd(0.0, 0.0)
                goal_handle.canceled()
                result.success = False
                result.message = 'Canceled'
                return result

            if (time.monotonic() - t_start) > timeout_sec:
                self.publish_cmd(0.0, 0.0)
                result.success = False
                result.message = 'Navigation timeout'
                result.final_distance = float(last_dist)
                result.final_lateral_error = float(last_err_px)
                goal_handle.abort()
                return result

            with self.lock:
                rgb = None if self.latest_rgb is None else self.latest_rgb.copy()
                depth = None if self.latest_depth is None else self.latest_depth.copy()
                scan = self.latest_scan
                fx, cx = self.fx, self.cx
                ox, oy, oyaw = self.odom_x, self.odom_y, self.odom_yaw

            if rgb is None or depth is None:
                time.sleep(0.05)
                continue

            visible, u_c, d_med, dbg = self.detect_beacon(rgb, depth, goal.beacon_color)
            d_center, d_left, d_right = self.get_lidar_sectors(scan)
            min_lidar = min(d_center, d_left, d_right)

            v_cmd = 0.0
            w_cmd = 0.0
            phase = 'SEARCH'

            if visible:
                last_seen_time = time.monotonic()
                search_start_time = None
                last_dist = d_med
                u_target = cx + (lat_offset * fx / max(0.22, d_med))
                err_px = u_c - u_target
                last_err_px = err_px
                e_u = err_px / fx
                last_beacon_dir = -1.0 if e_u > 0.0 else 1.0
                target_heading = wrap_angle(oyaw - ((u_c - cx) / fx))
                has_target_heading = True

                if d_med <= 0.78:
                    # Stage 2: High-precision IBVS Visual Docking
                    phase = 'VISUAL_DOCKING'
                    e_d = d_med - target_dist
                    v_cmd = float(np.clip(0.55 * e_d, -0.14, 0.22))
                    w_cmd = float(np.clip(-1.65 * e_u, -0.65, 0.65))

                    if abs(e_d) < 0.03 and abs(err_px) < 18.0:
                        settled_ticks += 1
                    else:
                        settled_ticks = 0

                    if settled_ticks >= 5:
                        phase = 'REACHED'
                        self.publish_cmd(0.0, 0.0)
                        break
                else:
                    # Stage 1: Vision-Based Corridor Approach + Wall-Normal Alignment + LiDAR Obstacle Shield
                    phase = 'VISION_APPROACH'
                    settled_ticks = 0

                    # Estimate workbench wall tilt from RGB-D depth gradient to approach perpendicularly
                    approach_bias_px = 0.0
                    if goal.beacon_color == 'yellow' and 0.78 < d_med < 1.85:
                        h_img, w_img = depth.shape
                        v_band = slice(max(0, h_img // 2 - 15), min(h_img, h_img // 2 + 15))
                        u_l = int(np.clip(u_c - 65, 10, w_img - 11))
                        u_r = int(np.clip(u_c + 65, 10, w_img - 11))
                        dl_patch = depth[v_band, u_l - 5:u_l + 5]
                        dr_patch = depth[v_band, u_r - 5:u_r + 5]
                        dl_ok = dl_patch[np.isfinite(dl_patch) & (dl_patch > 0.2) & (dl_patch < 3.0)]
                        dr_ok = dr_patch[np.isfinite(dr_patch) & (dr_patch > 0.2) & (dr_patch < 3.0)]
                        if dl_ok.size > 10 and dr_ok.size > 10:
                            tilt = float(np.median(dl_ok) - np.median(dr_ok))
                            approach_bias_px = float(np.clip(220.0 * tilt, -95.0, 95.0))

                    w_vis = -self.k_w * ((u_c - (cx + approach_bias_px)) / fx)

                    w_rep = 0.0
                    v_scale = 1.0
                    obs_thresh = 0.85
                    if d_center < 0.58:
                        avoid_steer_dir = 1.0 if d_left >= d_right else -1.0
                        w_rep = avoid_steer_dir * 1.10
                        v_scale = 0.35 if d_center > 0.38 else 0.0
                        w_vis = 0.0  # Do not turn toward beacon while front obstacle is close
                    else:
                        if d_right < obs_thresh:
                            w_rep += 1.45 * (obs_thresh - d_right) / obs_thresh
                            if d_right < 0.52 and w_vis < 0.0:
                                w_vis = 0.0  # Keep rear wheel clear of right obstacle corner
                        if d_left < obs_thresh:
                            w_rep -= 1.45 * (obs_thresh - d_left) / obs_thresh
                            if d_left < 0.52 and w_vis > 0.0:
                                w_vis = 0.0  # Keep rear wheel clear of left obstacle corner

                    w_cmd = float(np.clip(w_vis + w_rep, -self.max_w, self.max_w))
                    v_raw = float(np.clip(0.42 * (d_med - target_dist), 0.14, self.max_v))
                    v_cmd = v_raw * v_scale * max(0.25, math.cos(min(1.3, abs(e_u))))
            else:
                settled_ticks = 0
                # If we previously locked the beacon visually, bypass obstacles while steering back toward its bearing
                if has_target_heading and (time.monotonic() - last_seen_time) < 6.0:
                    phase = 'OBSTACLE_BYPASS'
                    h_err = wrap_angle(target_heading - oyaw)
                    w_goal = float(np.clip(1.3 * h_err, -0.75, 0.75))
                    w_rep = 0.0
                    if d_center < 0.58:
                        w_rep = 1.15 * (1.0 if d_left >= d_right else -1.0)
                        v_cmd = 0.12 if d_center > 0.38 else 0.0
                        w_goal = 0.0
                    else:
                        if d_right < 0.85:
                            w_rep += 1.45 * (0.85 - d_right) / 0.85
                            if d_right < 0.52 and w_goal < 0.0:
                                w_goal = 0.0
                        if d_left < 0.85:
                            w_rep -= 1.45 * (0.85 - d_left) / 0.85
                            if d_left < 0.52 and w_goal > 0.0:
                                w_goal = 0.0
                        v_cmd = 0.24 * max(0.25, math.cos(min(1.2, abs(h_err))))
                    w_cmd = float(np.clip(w_goal + w_rep, -self.max_w, self.max_w))
                else:
                    phase = 'VISUAL_SEARCH'
                    if search_start_time is None:
                        search_start_time = time.monotonic()
                    if (time.monotonic() - search_start_time) > 10.5 and d_center > 0.65:
                        v_cmd = 0.22
                        w_cmd = 0.15 * last_beacon_dir
                        if (time.monotonic() - search_start_time) > 12.2:
                            search_start_time = time.monotonic()
                    else:
                        v_cmd = 0.0
                        w_cmd = 0.55 * last_beacon_dir

            # Hard emergency collision guard
            if d_center < 0.20 and v_cmd > 0.0 and phase != 'VISUAL_DOCKING':
                v_cmd = 0.0
                w_cmd = 0.70 if d_left >= d_right else -0.70

            self.publish_cmd(v_cmd, w_cmd)

            # Publish annotated debug image & telemetry
            cv2.putText(dbg, f'PHASE:{phase} v={v_cmd:.2f} w={w_cmd:.2f} lidar={min_lidar:.2f}m',
                        (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
            try:
                dbg_msg = self.bridge.cv2_to_imgmsg(dbg, encoding='bgr8')
                self.debug_pub.publish(dbg_msg)
            except Exception:
                pass

            self.csv_writer.writerow([
                round(time.monotonic() - self.t0, 3),
                round(ox, 4), round(oy, 4), round(oyaw, 4),
                int(visible), round(last_dist, 4), round(last_err_px, 2),
                round(v_cmd, 3), round(w_cmd, 3), round(min_lidar, 3)
            ])
            self.csv_file.flush()

            feedback.phase = phase
            feedback.distance_remaining = float(max(0.0, last_dist - target_dist))
            feedback.visual_lateral_error_px = float(last_err_px)
            goal_handle.publish_feedback(feedback)

            time.sleep(0.05)

        self.publish_cmd(0.0, 0.0)
        result.success = True
        result.message = f"Docked cleanly to '{goal.beacon_color}' beacon"
        result.final_distance = float(last_dist)
        result.final_lateral_error = float(last_err_px)
        goal_handle.succeed(result)
        self.get_logger().info(f"Goal succeeded: {result.message} (d={last_dist:.3f}m, err={last_err_px:.1f}px)")
        return result


def main(args=None):
    rclpy.init(args=args)
    node = VisionNavNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.publish_cmd(0.0, 0.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
