#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import sys

from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import TransformStamped, PoseStamped
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from apriltag_precision_landing.utils.trajectories import square_trajectory, spiral_trajectory, circle_trajectory
from apriltag_precision_landing.utils.offboard_helpers import yaw_to_quaternion, reached_position
from apriltag_precision_landing.utils.px4_commands import arm_command, offboard_mode_command, land_command


class OffboardExperimentManager(Node):
    def __init__(self):
        super().__init__('offboard_experiment_manager')

        # ----------------------- Parameters ------------------------
        self.declare_parameter('trajectory_type', 'square')
        self.declare_parameter('flight_speed', 0.3)
        self.declare_parameter('target_altitude', 3.0)
        self.declare_parameter('waypoint_threshold', 0.25)

        self.trajectory_type = self.get_parameter('trajectory_type').value
        self.flight_speed = self.get_parameter('flight_speed').value
        self.target_altitude = self.get_parameter('target_altitude').get_parameter_value().double_value
        self.waypoint_threshold = self.get_parameter('waypoint_threshold').get_parameter_value().double_value
        
        self.takeoff_z = -self.target_altitude          # PX4 NED to ENU conversion of altitude

        # ----------------------- State -------------------------
        self.position = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.local_pos_ready = False
        self.home_position = None       

        self.offboard_counter = 0
        self.land_counter = 0
        self.offboard_enabled = False

        self.state = 'TAKEOFF'
        self.waypoint_index = 0

        self.shutdown_requested = False
        self.shutdown_delay = 2.0          # seconds after landing

        # ----------------------- Trajectory -------------------------
        self.trajectory = []

        # ----------------------- QoS Profile ------------------------
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, depth=1)

        # ----------------------- Subscriptions ------------------------
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.local_position_callback, qos)

        # ----------------------- Publications -------------------------
        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)     
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        
        self.marker_pub = self.create_publisher(Marker, '/drone_marker', 10)
        self.drone_pose_enu_pub = self.create_publisher(PoseStamped, '/debug/drone_pose_enu', 10)

        # ----------------------- TF Broadcaster ------------------------
        self.tf_broadcaster = TransformBroadcaster(self)

        # Frame ids
        self.world_frame = 'map'
        self.drone_frame = 'base_link'

        # ----------------------- Timer ------------------------
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info("[OFFBOARD] Offboard Experiment Manager Node has been started:")
        self.get_logger().info(f"    - Trajectory Type: {self.trajectory_type}")
        self.get_logger().info(f"    - Flight Speed: {self.flight_speed} m/s")
        self.get_logger().info(f"    - Target Altitude: {self.target_altitude} m")


    # -------------------------- Utilities --------------------------
    def time_us(self):
        '''
            Get current time in microseconds.
        '''
        return int(self.get_clock().now().nanoseconds / 1000)
    

    # ----------------------- Callbacks ------------------------
    def local_position_callback(self, msg):
        '''
            Callback for drone local position updates in ENU frame.
        '''
        if not msg.xy_valid or not msg.z_valid:
            return

        self.local_pos_ready = True
        self.position = [msg.x, msg.y, msg.z]
        self.yaw = msg.heading

        if self.home_position is None:
            self.home_position = [msg.x, msg.y]

        # -------- TF map -> base_link (ENU) --------
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.world_frame    
        t.child_frame_id = self.drone_frame

        t.transform.translation.x = msg.x
        t.transform.translation.y = -msg.y
        t.transform.translation.z = -msg.z

        qx, qy, qz, qw = yaw_to_quaternion(self.yaw)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)

        # Publish drone pose in ENU frame from NED frame data
        drone_pose_enu = PoseStamped()
        drone_pose_enu.header = t.header

        drone_pose_enu.pose.position.x = t.transform.translation.x
        drone_pose_enu.pose.position.y = t.transform.translation.y
        drone_pose_enu.pose.position.z = t.transform.translation.z

        drone_pose_enu.pose.orientation.x = t.transform.rotation.x
        drone_pose_enu.pose.orientation.y = t.transform.rotation.y
        drone_pose_enu.pose.orientation.z = t.transform.rotation.z
        drone_pose_enu.pose.orientation.w = t.transform.rotation.w

        self.drone_pose_enu_pub.publish(drone_pose_enu)

    # ----------------------- PX4 Control ------------------------
    def publish_offboard_mode(self):
        '''
            Publish Offboard Control Mode message to enable position control.
        '''
        msg = OffboardControlMode()
        msg.timestamp = self.time_us()

        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False

        self.offboard_pub.publish(msg)

    def publish_position_setpoint(self, x, y, z):
        '''
            Publish a position setpoint in ENU frame.
        '''
        sp = TrajectorySetpoint()
        sp.timestamp = self.time_us()
        sp.position = [float(x), float(y), float(z)]
        sp.yaw = float('nan')
        self.setpoint_pub.publish(sp)

    def arm(self):
        '''
            Send command to arm the drone.
        '''
        self.command_pub.publish(arm_command(self.time_us()))
        self.get_logger().info("[OFFBOARD] Arm sent")

    def set_offboard(self):
        '''
            Send command to set offboard mode.
        '''
        self.command_pub.publish(offboard_mode_command(self.time_us()))
        self.get_logger().info("[OFFBOARD] Offboard mode requested")

    def land(self):
        '''
            Send command to land the drone.
        '''
        self.command_pub.publish(land_command(self.time_us()))
        self.get_logger().info("[OFFBOARD] Land command sent")


    # ----------------------- Visualization ------------------------
    def publish_marker(self):
        '''
            Publish a visualization marker representing the drone position in world frame.
        '''
        m = Marker()
        # Arrow attached to drone body for visualization
        m.header.frame_id = self.drone_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'drone'
        m.id = 0
        m.type = Marker.ARROW
        m.action = Marker.ADD

        # Position at origin of base_link
        m.pose.position.x = 0.0
        m.pose.position.y = 0.0
        m.pose.position.z = 0.0

        # Identity rotation (inherits base_link orientation)
        m.pose.orientation.w = 1.0      

        m.scale.x = 0.7
        m.scale.y = 0.15
        m.scale.z = 0.15

        m.color.b = 1.0
        m.color.a = 1.0

        self.marker_pub.publish(m)
    

    # ----------------------- Main Control Loop ------------------------
    def control_loop(self):
        '''
            Main control loop for offboard experiment management.
        '''
        if not self.local_pos_ready or self.home_position is None:
            self.get_logger().info("[OFFBOARD] Waiting for local position...", throttle_duration_sec=2.0)
            return

        self.publish_marker()                   # Publish drone marker
        self.publish_offboard_mode()            # Continue publishing offboard mode

        # PX4 Offboard Initialization
        if self.offboard_counter < 20:
            self.publish_position_setpoint(*self.home_position, self.takeoff_z)
            self.offboard_counter += 1
            return

        if not self.offboard_enabled:
            self.set_offboard()
            self.arm()
            self.offboard_enabled = True
            self.get_logger().info(f"[OFFBOARD] Taking off to {self.target_altitude:.1f} m", throttle_duration_sec=1.0)
            return
        
        if self.shutdown_requested:
            elapsed = (self.get_clock().now() - self.shutdown_time).nanoseconds * 1e-9
            if elapsed >= self.shutdown_delay:
                self.get_logger().info("[OFFBOARD] Experiment finished. Closing node.")
                sys.exit(0)
            return

        # ------------------------ State Machine ------------------------
        if self.state == 'TAKEOFF':
            self.publish_position_setpoint(*self.home_position, self.takeoff_z)

            if abs(abs(self.position[2]) - self.target_altitude) < 0.3:
                # Generate trajectory after takeoff
                if self.trajectory_type == 'square':
                    self.trajectory = square_trajectory(self.home_position[0], self.home_position[1], self.takeoff_z, size=2.0)

                elif self.trajectory_type == 'spiral':
                    self.trajectory = spiral_trajectory(self.home_position[0], self.home_position[1], self.takeoff_z, radius=0.5, flight_speed=self.flight_speed)

                elif self.trajectory_type == 'circle':
                    self.trajectory = circle_trajectory(self.home_position[0], self.home_position[1], self.takeoff_z, radius=1, num_points=700)

                self.state = 'TRAJECTORY'
                self.waypoint_index = 0
                self.get_logger().info(f"[MISSION] Starting {self.trajectory_type} trajectory with {len(self.trajectory)} waypoints.")

        elif self.state == 'TRAJECTORY':
            target = self.trajectory[self.waypoint_index]
            self.publish_position_setpoint(target[0], target[1], target[2])

            if reached_position(self.position[:2], target[:2], self.waypoint_threshold):
                self.get_logger().info(f"[MISSION] Reached waypoint {self.waypoint_index + 1}/{len(self.trajectory)}", throttle_duration_sec=1.0)
                self.waypoint_index += 1

                if self.waypoint_index >= len(self.trajectory):
                    self.state = 'RETURN_HOME'
                    self.get_logger().info("[MISSION] Trajectory complete. Returning home.")

        elif self.state == 'RETURN_HOME':
            home_target = [self.home_position[0], self.home_position[1], self.takeoff_z]
            self.publish_position_setpoint(home_target[0], home_target[1], home_target[2])

            if reached_position(self.position[:2], home_target[:2], self.waypoint_threshold):
                self.state = 'LAND'
                self.get_logger().info("[MISSION] Reached home position. Landing.")

        elif self.state == 'LAND':
            if self.land_counter < 10:
                self.land()
                self.land_counter += 1
            else:
                self.get_logger().info("[OFFBOARD] Land command sent. Experiment complete.")
                self.state = 'DONE'
                self.shutdown_requested = True
                self.shutdown_time = self.get_clock().now()

        elif self.state == 'DONE':
            pass         # Do nothing after mission complete        


# ----------------------------- Main function -----------------------------
def main():
    rclpy.init()
    node = OffboardExperimentManager()
    
    try:
        rclpy.spin(node)

    except SystemExit:
        # Catch the SystemExit exception raised by sys.exit(0)
        # to allow the node to be destroyed cleanly
        rclpy.logging.get_logger("OffboardNode").info("Shutting down node...")
    
    except KeyboardInterrupt:
        pass
    
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
