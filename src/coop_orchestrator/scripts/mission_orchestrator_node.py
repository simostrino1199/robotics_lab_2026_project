#!/usr/bin/env python3
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty
from geometry_msgs.msg import Point
from coop_interfaces.action import ArmCartesianTask, NavigateAndDock
from coop_interfaces.msg import DetectedObject


class MissionOrchestratorNode(Node):
    """
    Closed-Loop Collaborative Mission Coordinator.

    Synchronizes the Mobile Rover and Effort-Controlled Manipulator via ROS 2 Actions,
    using markerless 3D RGB-D vision for alignment verification, quality classification
    (defect vs ok), dynamic routing, and DetachableJoint handovers.
    """

    def __init__(self):
        super().__init__('mission_orchestrator_node')

        self.declare_parameter('startup_delay_sec', 6.0)
        self.declare_parameter('dock_distance', 0.22)
        self.declare_parameter('shipping_distance', 0.28)
        self.declare_parameter('auto_start', True)

        self.startup_delay = float(self.get_parameter('startup_delay_sec').value)
        self.dock_dist = float(self.get_parameter('dock_distance').value)
        self.ship_dist = float(self.get_parameter('shipping_distance').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)

        self.lock = threading.Lock()
        self.latest_incoming = None
        self.latest_buffer = None
        self.latest_cradle = None

        self.create_subscription(DetectedObject, '/vision/incoming_object', self.incoming_cb, 10)
        self.create_subscription(DetectedObject, '/vision/buffer_object', self.buffer_cb, 10)
        self.create_subscription(DetectedObject, '/vision/rover_cradle', self.cradle_cb, 10)

        self.pub_arm_attach_inc = self.create_publisher(Empty, '/arm/attach_incoming', 10)
        self.pub_arm_detach_inc = self.create_publisher(Empty, '/arm/detach_incoming', 10)
        self.pub_arm_attach_val = self.create_publisher(Empty, '/arm/attach_validated', 10)
        self.pub_arm_detach_val = self.create_publisher(Empty, '/arm/detach_validated', 10)
        self.pub_rover_attach_inc = self.create_publisher(Empty, '/rover/attach_incoming', 10)
        self.pub_rover_detach_inc = self.create_publisher(Empty, '/rover/detach_incoming', 10)
        self.pub_rover_attach_val = self.create_publisher(Empty, '/rover/attach_validated', 10)
        self.pub_rover_detach_val = self.create_publisher(Empty, '/rover/detach_validated', 10)

        self.nav_client = ActionClient(self, NavigateAndDock, '/rover/navigate_and_dock')
        self.arm_client = ActionClient(self, ArmCartesianTask, '/arm/cartesian_task')

        if self.auto_start:
            self.mission_thread = threading.Thread(target=self.run_mission, daemon=True)
            self.mission_thread.start()

    def incoming_cb(self, msg: DetectedObject):
        with self.lock:
            self.latest_incoming = msg

    def buffer_cb(self, msg: DetectedObject):
        with self.lock:
            self.latest_buffer = msg

    def cradle_cb(self, msg: DetectedObject):
        with self.lock:
            self.latest_cradle = msg

    def pulse_topic(self, pub, count=3, dt=0.08):
        msg = Empty()
        for _ in range(count):
            pub.publish(msg)
            time.sleep(dt)

    def send_nav_goal(self, zone: str, color: str, dist: float, lat_offset: float = 0.0):
        self.get_logger().info(
            f"[NAV GOAL] zone={zone}, beacon={color}, dist={dist:.2f}m, lat_offset={lat_offset:.3f}m")
        goal = NavigateAndDock.Goal()
        goal.target_zone = zone
        goal.beacon_color = color
        goal.target_distance = dist
        goal.lateral_offset = lat_offset

        send_future = self.nav_client.send_goal_async(goal)
        while rclpy.ok() and not send_future.done():
            time.sleep(0.05)
        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('NavigateAndDock goal rejected!')
            return False

        res_future = goal_handle.get_result_async()
        while rclpy.ok() and not res_future.done():
            time.sleep(0.1)
        res = res_future.result().result
        self.get_logger().info(f"[NAV RESULT] success={res.success} ({res.message})")
        return res.success

    def send_arm_goal(self, name: str, xyz, pitch: float = math.pi, duration: float = 2.0):
        self.get_logger().info(
            f"[ARM GOAL] {name} -> ({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) in {duration:.1f}s")
        goal = ArmCartesianTask.Goal()
        goal.task_name = name
        goal.target_position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
        goal.target_pitch = float(pitch)
        goal.duration_sec = float(duration)

        send_future = self.arm_client.send_goal_async(goal)
        while rclpy.ok() and not send_future.done():
            time.sleep(0.05)
        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error('ArmCartesianTask goal rejected!')
            return False

        res_future = goal_handle.get_result_async()
        while rclpy.ok() and not res_future.done():
            time.sleep(0.05)
        res = res_future.result().result
        self.get_logger().info(
            f"[ARM RESULT] {name}: success={res.success}, final_err={res.final_position_error:.4f}m, "
            f"rms={res.rms_tracking_error:.4f}m")
        return res.success

    def wait_for_detection(self, getter, timeout=6.0):
        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < timeout:
            with self.lock:
                msg = getter()
            if msg is not None and msg.detected:
                return msg
            time.sleep(0.1)
        return None

    def run_mission(self):
        self.get_logger().info(f"Waiting {self.startup_delay:.1f}s for Gazebo, controllers, and sensors...")
        time.sleep(self.startup_delay)

        self.get_logger().info('Waiting for Action Servers (/rover/navigate_and_dock & /arm/cartesian_task)...')
        self.nav_client.wait_for_server()
        self.arm_client.wait_for_server()

        # Ensure initial DetachableJoint states are clean
        self.pulse_topic(self.pub_arm_detach_inc)
        self.pulse_topic(self.pub_arm_detach_val)
        self.pulse_topic(self.pub_rover_detach_val)
        self.pulse_topic(self.pub_rover_attach_inc)
        time.sleep(0.4)

        # Move arm to safe high retracted HOME pose over workbench
        self.send_arm_goal('HOME', (0.20, 0.0, 0.48), math.pi, 1.8)

        # PHASE 1: Rover navigates via Vision-Based Navigation + Docking to Workbench
        self.get_logger().info('=== PHASE 1: Rover Vision-Based Navigation to Workbench ===')
        if not self.send_nav_goal('workbench', 'yellow', self.dock_dist, 0.0):
            self.get_logger().error('Mission aborted: Rover failed to reach workbench.')
            return

        time.sleep(0.8)

        # PHASE 2: Closed-Loop Markerless Inspection & Alignment Verification
        self.get_logger().info('=== PHASE 2: Markerless 3D Inspection & Closed-Loop Alignment ===')
        inc = self.wait_for_detection(lambda: self.latest_incoming, timeout=6.0)
        if inc is None:
            self.get_logger().warn('Incoming payload not clearly seen; requesting Rover re-alignment...')
            self.send_nav_goal('workbench_realign', 'yellow', self.dock_dist, 0.0)
            time.sleep(0.8)
            inc = self.wait_for_detection(lambda: self.latest_incoming, timeout=5.0)

        if inc is not None and abs(inc.position_arm.y) > 0.25:
            corr = float(max(-0.08, min(0.08, inc.position_arm.y)))
            self.get_logger().info(
                f"Detected large lateral offset y_arm={inc.position_arm.y:.3f}m -> sending closed-loop correction ({corr:.3f}m) to Rover!")
            self.send_nav_goal('workbench_realign', 'yellow', self.dock_dist, corr)
            time.sleep(0.8)
            inc = self.wait_for_detection(lambda: self.latest_incoming, timeout=5.0)

        if inc is None or not inc.detected:
            self.get_logger().error('Mission aborted: Markerless vision could not localize incoming object.')
            return

        px, py, pz = inc.position_arm.x, inc.position_arm.y, inc.position_arm.z
        quality = inc.color_label
        self.get_logger().info(
            f"Markerless Classification: '{quality.upper()}' at arm_frame=({px:.3f}, {py:.3f}, {pz:.3f})")

        # PHASE 3: Arm picks incoming cube in Cartesian Effort Control
        self.get_logger().info('=== PHASE 3: Cartesian Effort Pickup from Rover ===')
        self.send_arm_goal('PRE_GRASP_ROVER', (px, py, pz + 0.14), math.pi, 1.8)
        self.send_arm_goal('GRASP_ROVER', (px, py, pz + 0.015), math.pi, 1.5)

        # Synchronized handoff: Rover releases cradle, Arm locks gripper
        self.pulse_topic(self.pub_rover_detach_inc)
        time.sleep(0.25)
        self.pulse_topic(self.pub_arm_attach_inc)
        time.sleep(0.25)
        self.send_arm_goal('LIFT_ROVER', (px, py, pz + 0.22), math.pi, 1.6)

        if quality == 'red':
            # BRANCH A: Defect detected -> Reject Bin, then fetch Validated Blue Cube from Buffer
            self.get_logger().info('=== PHASE 4A: Defect Detected -> Rejecting & Swapping Validated Payload ===')
            self.send_arm_goal('VIA_REJECT_1', (0.20, -0.32, 0.34), math.pi, 1.6)
            self.send_arm_goal('VIA_REJECT_2', (-0.15, -0.35, 0.34), math.pi, 1.6)
            self.send_arm_goal('PRE_REJECT', (-0.40, -0.28, 0.26), math.pi, 1.6)
            self.send_arm_goal('PLACE_REJECT', (-0.40, -0.28, 0.115), math.pi, 1.5)
            self.pulse_topic(self.pub_arm_detach_inc)
            time.sleep(0.3)
            self.send_arm_goal('POST_REJECT', (-0.40, -0.28, 0.28), math.pi, 1.4)

            # Swing smoothly around to Blue Buffer Pad (y_arm = +0.38)
            self.send_arm_goal('VIA_BUFFER_1', (0.15, -0.30, 0.36), math.pi, 1.6)
            self.send_arm_goal('VIA_BUFFER_2', (0.28, 0.05, 0.36), math.pi, 1.6)
            self.send_arm_goal('VIA_BUFFER_3', (0.18, 0.32, 0.34), math.pi, 1.5)

            buf = self.wait_for_detection(lambda: self.latest_buffer, timeout=5.0)
            if buf is not None:
                bx, by, bz = buf.position_arm.x, buf.position_arm.y, buf.position_arm.z
            else:
                bx, by, bz = 0.0, 0.38, 0.09

            self.send_arm_goal('PRE_GRASP_BUFFER', (bx, by, bz + 0.15), math.pi, 1.5)
            self.send_arm_goal('GRASP_BUFFER', (bx, by, bz + 0.015), math.pi, 1.5)
            self.pulse_topic(self.pub_arm_attach_val)
            time.sleep(0.25)
            self.send_arm_goal('LIFT_BUFFER', (bx, by, bz + 0.20), math.pi, 1.5)

            # Verify Rover cradle visually before placing validated cube onto Rover
            cradle = self.wait_for_detection(lambda: self.latest_cradle, timeout=4.0)
            cx_arm = cradle.position_arm.x if cradle is not None else 0.50
            cy_arm = cradle.position_arm.y if cradle is not None else 0.0
            cz_arm = cradle.position_arm.z if cradle is not None else -0.14

            self.send_arm_goal('VIA_TO_ROVER', (0.34, 0.22, 0.34), math.pi, 1.6)
            self.send_arm_goal('PRE_PLACE_ROVER', (cx_arm, cy_arm, cz_arm + 0.24), math.pi, 1.6)
            self.send_arm_goal('PLACE_ROVER', (cx_arm, cy_arm, cz_arm + 0.095), math.pi, 1.6)
            self.pulse_topic(self.pub_arm_detach_val)
            time.sleep(0.25)
            self.pulse_topic(self.pub_rover_attach_val)
            time.sleep(0.25)
        else:
            # BRANCH B: Validated Green Payload -> Inspection Pad verification & Return to Rover
            self.get_logger().info('=== PHASE 4B: Quality OK -> Processing Pad & Returning to Rover ===')
            self.send_arm_goal('VIA_PASS', (0.24, -0.26, 0.34), math.pi, 1.5)
            self.send_arm_goal('PRE_PASS', (0.0, -0.38, 0.26), math.pi, 1.5)
            self.send_arm_goal('PLACE_PASS', (0.0, -0.38, 0.115), math.pi, 1.5)
            self.pulse_topic(self.pub_arm_detach_inc)
            time.sleep(1.2)
            self.pulse_topic(self.pub_arm_attach_inc)
            time.sleep(0.25)
            self.send_arm_goal('LIFT_PASS', (0.0, -0.38, 0.28), math.pi, 1.5)

            cradle = self.wait_for_detection(lambda: self.latest_cradle, timeout=4.0)
            cx_arm = cradle.position_arm.x if cradle is not None else 0.50
            cy_arm = cradle.position_arm.y if cradle is not None else 0.0
            cz_arm = cradle.position_arm.z if cradle is not None else -0.14

            self.send_arm_goal('VIA_RETURN', (0.28, -0.22, 0.34), math.pi, 1.5)
            self.send_arm_goal('PRE_PLACE_ROVER', (cx_arm, cy_arm, cz_arm + 0.24), math.pi, 1.5)
            self.send_arm_goal('PLACE_ROVER', (cx_arm, cy_arm, cz_arm + 0.095), math.pi, 1.5)
            self.pulse_topic(self.pub_arm_detach_inc)
            time.sleep(0.25)
            self.pulse_topic(self.pub_rover_attach_inc)
            time.sleep(0.25)

        # Retract Arm safely before Rover departs
        self.send_arm_goal('HOME', (0.20, 0.0, 0.48), math.pi, 1.8)

        # PHASE 5: Rover navigates via Vision-Based Navigation to Shipping Bay
        self.get_logger().info('=== PHASE 5: Rover Vision-Based Delivery to Shipping Bay ===')
        if self.send_nav_goal('shipping_bay', 'magenta', self.ship_dist, 0.0):
            self.get_logger().info('=== COLLABORATIVE MISSION COMPLETED SUCCESSFULLY! ===')
        else:
            self.get_logger().error('Rover failed final delivery.')


def main(args=None):
    rclpy.init(args=args)
    node = MissionOrchestratorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
