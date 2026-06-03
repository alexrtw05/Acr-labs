#!/usr/bin/env python3

import rclpy
from std_msgs.msg import Float64
from visualization_msgs.msg import Marker
from acr_project.combined_pp import Controller

class VizController(Controller):
    def __init__(self):
        super().__init__()

        # Initializations
        self.lookahead_pub = self.create_publisher(Marker, 'lookahead_point', 10)
        self.lateral_error_pub = self.create_publisher(Float64, 'PP_controller/lateral_error', 10)
        self.lookahead_distance_pub = self.create_publisher(Float64, 'PP_controller/lookahead_distance', 10)

    def on_end(self):
        if self.lookahead_point is not None and len(self.lookahead_point) > 1:
            self.set_lookahead_marker(self.lookahead_point, 0)
        lookahead_distance_msg = Float64()
        lookahead_distance_msg.data = self.lookahead_distance
        self.lookahead_distance_pub.publish(lookahead_distance_msg)
        if self.current_latdev is not None:
            current_latdev_msg = Float64()
            current_latdev_msg.data = self.current_latdev
            self.lateral_error_pub.publish(current_latdev_msg)

    def set_lookahead_marker(self, lookahead_point, id):
        lookahead_marker = Marker()
        lookahead_marker.header.frame_id = "map"
        lookahead_marker.header.stamp = self.get_clock().now().to_msg()
        lookahead_marker.type = 2
        lookahead_marker.id = id
        lookahead_marker.scale.x = 0.20
        lookahead_marker.scale.y = 0.20
        lookahead_marker.scale.z = 0.20
        lookahead_marker.color.r = 48/255
        lookahead_marker.color.g = 240/255
        lookahead_marker.color.b = 182/255
        lookahead_marker.color.a = 1.0
        lookahead_marker.pose.position.x = lookahead_point[0]
        lookahead_marker.pose.position.y = lookahead_point[1]
        lookahead_marker.pose.position.z = 0.0
        lookahead_marker.pose.orientation.x = 0.0
        lookahead_marker.pose.orientation.y = 0.0
        lookahead_marker.pose.orientation.z = 0.0
        lookahead_marker.pose.orientation.w = 1.0
        self.lookahead_pub.publish(lookahead_marker)


def main():
    rclpy.init()
    node = VizController()
    rclpy.spin(node)
    rclpy.shutdown()
 