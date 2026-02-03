#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener

class TagRVizMarkers(Node):
    def __init__(self):
        super().__init__('tag_rviz_markers')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.marker_pub = self.create_publisher(
            Marker, '/tag_debug_markers', 10)

        self.timer = self.create_timer(0.1, self.update)  # 10 Hz

        self.get_logger().info('AprilTag RViz marker node started')

    def update(self):
        now = rclpy.time.Time()

        # ================= APRILTAG MARKER =================
        try:
            tag_tf = self.tf_buffer.lookup_transform(
                'map', 'tag36h11:0', now)
        except Exception:
            return

        tag_marker = Marker()
        tag_marker.header.frame_id = 'map'
        tag_marker.header.stamp = self.get_clock().now().to_msg()
        tag_marker.ns = 'apriltag'
        tag_marker.id = 0
        tag_marker.type = Marker.CUBE
        tag_marker.action = Marker.ADD

        # Position (Point!)
        tag_marker.pose.position.x = tag_tf.transform.translation.x
        tag_marker.pose.position.y = tag_tf.transform.translation.y
        tag_marker.pose.position.z = tag_tf.transform.translation.z

        # Orientation (Quaternion)
        tag_marker.pose.orientation = tag_tf.transform.rotation

        tag_marker.scale.x = 0.3
        tag_marker.scale.y = 0.3
        tag_marker.scale.z = 0.01

        tag_marker.color.r = 1.0
        tag_marker.color.g = 1.0
        tag_marker.color.b = 0.0
        tag_marker.color.a = 1.0

        tag_marker.lifetime.sec = 0
        tag_marker.lifetime.nanosec = int(0.2 * 1e9)

        # ================= DRONE ESTIMATE MARKER =================
        try:
            est_tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', now)
        except Exception:
            return

        drone_marker = Marker()
        drone_marker.header.frame_id = 'map'
        drone_marker.header.stamp = self.get_clock().now().to_msg()
        drone_marker.ns = 'drone_from_tag'
        drone_marker.id = 1
        drone_marker.type = Marker.SPHERE
        drone_marker.action = Marker.ADD

        drone_marker.pose.position.x = est_tf.transform.translation.x
        drone_marker.pose.position.y = est_tf.transform.translation.y
        drone_marker.pose.position.z = est_tf.transform.translation.z

        drone_marker.pose.orientation = est_tf.transform.rotation

        drone_marker.scale.x = 0.25
        drone_marker.scale.y = 0.25
        drone_marker.scale.z = 0.1

        drone_marker.color.r = 1.0
        drone_marker.color.g = 0.0
        drone_marker.color.b = 0.0
        drone_marker.color.a = 1.0

        drone_marker.lifetime.sec = 0
        drone_marker.lifetime.nanosec = int(0.2 * 1e9)

        # Publish both
        self.marker_pub.publish(tag_marker)
        self.marker_pub.publish(drone_marker)


def main():
    rclpy.init()
    node = TagRVizMarkers()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
