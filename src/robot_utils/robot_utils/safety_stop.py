#!/usr/bin/env python3
from enum import Enum
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from geometry_msgs.msg import TwistStamped
from visualization_msgs.msg import Marker, MarkerArray


class State(Enum):
    FREE = 0
    WARNING = 1
    DANGER = 2


class SafetyStop(Node):
    def __init__(self):
        super().__init__("safety_stop_node")

        self.declare_parameter("danger_distance", 0.2)
        self.declare_parameter("warning_distance", 0.6)
        self.declare_parameter("scan_topic", "scan")
        self.declare_parameter("safety_stop_topic", "safety_stop")

        self.danger_distance = self.get_parameter("danger_distance").get_parameter_value().double_value
        self.warning_distance = self.get_parameter("warning_distance").get_parameter_value().double_value
        self.scan_topic = self.get_parameter("scan_topic").get_parameter_value().string_value
        self.safety_stop_topic = self.get_parameter("safety_stop_topic").get_parameter_value().string_value

        self.laser_sub = self.create_subscription(
            LaserScan, self.scan_topic, self.laser_callback, 10
        )

        self.safety_stop_pub = self.create_publisher(Bool, self.safety_stop_topic, 10)
        self.cmd_vel_pub = self.create_publisher(TwistStamped, "cmd_vel", 10)
        self.zones_pub = self.create_publisher(MarkerArray, "zones", 10)

        self.state = State.FREE
        self.first_msg = True

        self.zones = MarkerArray()

        self.warning_marker = Marker()
        self.warning_marker.id = 0
        self.warning_marker.type = Marker.CYLINDER
        self.warning_marker.action = Marker.ADD
        self.warning_marker.scale.z = 0.01
        self.warning_marker.color.r = 1.0
        self.warning_marker.color.g = 0.984
        self.warning_marker.color.b = 0.0
        self.warning_marker.color.a = 0.4

        self.danger_marker = Marker()
        self.danger_marker.id = 1
        self.danger_marker.type = Marker.CYLINDER
        self.danger_marker.action = Marker.ADD
        self.danger_marker.scale.z = 0.01
        self.danger_marker.color.r = 1.0
        self.danger_marker.color.g = 0.0
        self.danger_marker.color.b = 0.0
        self.danger_marker.color.a = 0.4

        self.zones.markers = [self.warning_marker, self.danger_marker]

    def publish_speed(self, speed):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = ""

        cmd.twist.linear.x = speed
        cmd.twist.linear.y = 0.0
        cmd.twist.linear.z = 0.0

        cmd.twist.angular.x = 0.0
        cmd.twist.angular.y = 0.0
        cmd.twist.angular.z = 0.0

        self.cmd_vel_pub.publish(cmd)

    def laser_callback(self, msg: LaserScan):

        self.state = State.FREE

        for range_value in msg.ranges:

            if not math.isfinite(range_value):
                continue

            if range_value <= self.danger_distance:
                self.state = State.DANGER
                break

            if range_value <= self.warning_distance:
                self.state = State.WARNING

        is_safety_stop = Bool()

        if self.state == State.DANGER:
            is_safety_stop.data = True
            self.publish_speed(0.0)

        elif self.state == State.WARNING:
            is_safety_stop.data = False
            self.publish_speed(0.2)

        else:
            is_safety_stop.data = False
            self.publish_speed(0.5)

        self.safety_stop_pub.publish(is_safety_stop)

        self.warning_marker.header.frame_id = msg.header.frame_id
        self.danger_marker.header.frame_id = msg.header.frame_id

        self.warning_marker.scale.x = self.warning_distance * 2
        self.warning_marker.scale.y = self.warning_distance * 2
        self.danger_marker.scale.x = self.danger_distance * 2
        self.danger_marker.scale.y = self.danger_distance * 2

        self.zones.markers = [self.warning_marker, self.danger_marker]

        self.zones_pub.publish(self.zones)


def main():
    rclpy.init()
    node = SafetyStop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()