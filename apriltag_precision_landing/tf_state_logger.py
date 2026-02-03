#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from px4_msgs.msg import VehicleLocalPosition
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool

import csv
from datetime import datetime
import os
import math


class TFStateLogger(Node):
    '''
        Debug + CSV logger node
    '''
    def __init__(self):
        super().__init__('tf_state_logger')

        # ---------------- Parameters ----------------
        self.log_rate_hz = 10.0                  # Log every 0.1 second
        
        # ---------------- State storage ----------------
        self.drone_ned_pose = None              # (x, y, z) NED in 'map' frame
        self.drone_enu_pose = None              # (x, y, z) ENU in 'map' frame
        self.tag_pose = None                    # (x, y, z) in apriltag frame
        self.tag_map_pose = None                # Apriltag pose (x, y, z) in 'map' frame
        self.tag_visible = False                # AprilTag visibility flag

        # ---------------- QoS Profile ----------------
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, depth=1)

        # ---------------- Subscriptions ----------------
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.drone_ned_pose_callback, qos)
        self.create_subscription(PoseStamped, '/debug/drone_pose_enu', self.drone_enu_pose_callback, qos)
        self.create_subscription(PoseStamped, '/landing/relative_pose_drone', self.tag_pose_callback, qos)
        self.create_subscription(PoseStamped, '/landing/tag_pose_map', self.tag_map_pose_callback, qos)
        self.create_subscription(Bool, '/landing/tag_visible_flag', self.tag_visible_callback, qos)

        # --------------------- CSV Logger Setup ---------------------
        self.declare_parameter('log_dir', '~/px4_logs')
        log_dir = self.get_parameter('log_dir').value

        os.makedirs(log_dir, exist_ok=True)

        filename = datetime.now().strftime('tf_state_log_%m_%d_%H_%M.csv')
        self.log_filepath = os.path.join(log_dir, filename)

        self.csv_file = open(self.log_filepath, mode='w', newline='')
        self.csv_writer = csv.writer(self.csv_file)

        # Write CSV header
        self.csv_writer.writerow([
                                    'time',
                                    'drone_ned_x', 'drone_ned_y', 'drone_ned_z',
                                    'drone_enu_x', 'drone_enu_y', 'drone_enu_z',
                                    
                                    'rel_x', 'rel_y', 'rel_z',

                                    'tag_map_x', 'tag_map_y', 'tag_map_z',

                                    'tag_visible'
                                ])

        # ---------------- Timer ----------------
        self.timer = self.create_timer(1.0 / self.log_rate_hz, self.log_state)

        self.get_logger().info('[TF STATE LOGGER] Started (logging at %.1f Hz)' % self.log_rate_hz)
        self.get_logger().info(f'[TF STATE LOGGER] Writing logs to: {self.log_filepath}')


    # --------------------------- Callbacks ---------------------------
    def drone_ned_pose_callback(self, msg: VehicleLocalPosition):
        '''
            Callback to store the vehicle position in NED 'map' frame.
        '''
        if msg.xy_valid and msg.z_valid:
            self.drone_ned_pose = (msg.x, msg.y, msg.z)

    def drone_enu_pose_callback(self, msg: PoseStamped):
        '''
            Callback to store the vehicle position in ENU 'map' frame.
        '''
        self.drone_enu_pose = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def tag_pose_callback(self, msg: PoseStamped):
        '''
            Callback to store the vehicle position in 'apriltag' frame.
        '''
        self.tag_pose = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def tag_map_pose_callback(self, msg: PoseStamped):
        '''
            Callback to store the AprilTag position in 'map' frame.
        '''
        self.tag_map_pose = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def tag_visible_callback(self, msg: Bool):
        '''
            Callback to store the tag visibility flag.
        '''
        self.tag_visible = msg.data


    # --------------------------- Logger ---------------------------
    def log_state(self):
        '''
            Log the drone and tag state to CSV and console.
        '''
        # Current time (seconds)
        t = self.get_clock().now().nanoseconds * 1e-9

        nan3 = (math.nan, math.nan, math.nan)

        # Write to CSV
        row = [
                t,
                *(self.drone_ned_pose if self.drone_ned_pose else nan3),
                *(self.drone_enu_pose if self.drone_enu_pose else nan3),
                *(self.tag_pose if self.tag_pose else nan3),
                *(self.tag_map_pose if self.tag_map_pose else nan3),
                int(self.tag_visible)
            ]
        
        self.csv_writer.writerow(row)
        self.csv_file.flush()

        # ------------------------------ Console Log ------------------------------
        self.get_logger().info('------------------- TF CHECK -------------------')

        # self.get_logger().info(
        #     f'  NED available: {"YES" if self.drone_ned_pose else "NO"} | '
        #     f'ENU available: {"YES" if self.drone_enu_pose else "NO"} | '
        #     f'Tag available: {"YES" if self.tag_pose else "NO"} | '
        #     f'Tag in MAP available: {"YES" if self.tag_map_pose else "NO"} | '
        #     f'Tag visible: {"YES" if self.tag_visible else "NO"}'
        # )

        self.get_logger().info('------------------- TF STATE -------------------')

        # Map NED frame pose
        if self.drone_ned_pose is not None:
            x, y, z = self.drone_ned_pose
            self.get_logger().info(f'[MAP FRAME] Drone Position (NED): x={x:+.2f}, y={y:+.2f}, z={z:+.2f}')
        else:
            self.get_logger().info('[MAP FRAME] Drone Position (NED): NOT AVAILABLE')

        # Map ENU frame pose
        if self.drone_enu_pose is not None:
            x, y, z = self.drone_enu_pose
            self.get_logger().info(f'[MAP FRAME] Drone Position (ENU): x={x:+.2f}, y={y:+.2f}, z={z:+.2f}')
        else:
            self.get_logger().info('[MAP FRAME] Drone Position (ENU): NOT AVAILABLE')

        # AprilTag frame pose
        if self.tag_pose is not None:
            x, y, z = self.tag_pose
            self.get_logger().info(f'[APRILTAG FRAME] base_link w.r.t tag36h11:0: x={x:+.2f}, y={y:+.2f}, z={z:+.2f}')
        else:
            self.get_logger().info('[APRILTAG FRAME] Drone Position: NOT AVAILABLE')

        # Tag pose in MAP frame
        if self.tag_map_pose is not None:
            x, y, z = self.tag_map_pose
            self.get_logger().info(f'[MAP FRAME] AprilTag Position: x={x:+.2f}, y={y:+.2f}, z={z:+.2f}')
        else:
            self.get_logger().info('[MAP FRAME] AprilTag Position: NOT AVAILABLE')

        self.get_logger().info('-----------------------------------------------')

    def destroy_node(self):
        '''
            Cleanup on node destruction.
        '''
        print('[TF STATE LOGGER] Closing CSV file.')
        self.csv_file.close()
        super().destroy_node()

# --------------------------- Main ---------------------------
def main():
    rclpy.init()
    node = TFStateLogger()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        print('[TF STATE LOGGER] Ctrl+C detected')

    finally:
        node.destroy_node()

if __name__ == '__main__':
    main()