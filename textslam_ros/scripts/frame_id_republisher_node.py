#!/usr/bin/env python3
"""
frame_id_republisher_node.py

Phase 3-D-2-indoor-A-FIX-3: ratslam_em 의 출력 메시지 frame_id="" 를 target_frame
(기본 "odom") 으로 채워 *_fixed topic 으로 republish.
OpenRatSLAM2 src 미수정 정합 (사용자 명시 절대 원칙).
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker


class FrameIdRepublisher(Node):
    def __init__(self):
        super().__init__('frame_id_republisher')

        target_frame = self.declare_parameter('target_frame', 'odom').value
        self.target_frame = target_frame

        self.sub_pose = self.create_subscription(
            PoseStamped, '/ExperienceMap/RobotPose',
            self.pose_callback, 10
        )
        self.pub_pose = self.create_publisher(
            PoseStamped, '/ExperienceMap/RobotPose_fixed', 10
        )

        self.sub_marker = self.create_subscription(
            Marker, '/ExperienceMap/MapMarker',
            self.marker_callback, 100
        )
        self.pub_marker = self.create_publisher(
            Marker, '/ExperienceMap/MapMarker_fixed', 100
        )

        self.pose_count = 0
        self.marker_count = 0

        self.get_logger().info(
            f"frame_id_republisher ready. target_frame={target_frame}"
        )

    def pose_callback(self, msg):
        msg.header.frame_id = self.target_frame
        self.pub_pose.publish(msg)
        self.pose_count += 1

    def marker_callback(self, msg):
        msg.header.frame_id = self.target_frame
        self.pub_marker.publish(msg)
        self.marker_count += 1


def main():
    rclpy.init()
    node = FrameIdRepublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.get_logger().info(
        f"shutting down. pose={node.pose_count}, marker={node.marker_count}"
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
