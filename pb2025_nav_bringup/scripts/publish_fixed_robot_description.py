#!/usr/bin/env python3

import pathlib
from typing import Optional

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


BROKEN_MESH_PREFIXES = [
    "file:////ros_ws/install/robot_description/share/robot_description/urdf/meshes/",
    "file:///ros_ws/install/robot_description/share/robot_description/urdf/meshes/",
    "file:///$(find robot_description)/urdf/meshes/",
]

FIXED_MESH_PREFIX = (
    "file:///home/nuc/passion_controls/install/robot_description/"
    "share/robot_description/urdf/meshes/"
)

FALLBACK_URDF = pathlib.Path(
    "/home/nuc/passion_controls/install/robot_description/share/"
    "robot_description/urdf/robot_description.xacro.urdf"
)


class FixedRobotDescriptionPublisher(Node):
    def __init__(self) -> None:
        super().__init__("fixed_robot_description_publisher")

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.publisher_ = self.create_publisher(String, "/fixed_robot_description", qos)
        self.subscription_ = self.create_subscription(
            String,
            "/ros2_control/robot_description",
            self._robot_description_callback,
            qos,
        )
        self.timer_ = self.create_timer(1.0, self._publish_latest)
        self.latest_robot_description_: Optional[str] = None
        self.started_at = self.get_clock().now()

        fallback_text = self._load_fallback_urdf()
        if fallback_text is not None:
            self.latest_robot_description_ = self._fix_mesh_paths(fallback_text)
            self.get_logger().info("Loaded fallback original URDF from local install path.")
        else:
            self.get_logger().warn("Fallback original URDF not found yet; waiting for topic data.")

    def _load_fallback_urdf(self) -> Optional[str]:
        if not FALLBACK_URDF.exists():
            return None
        return FALLBACK_URDF.read_text()

    def _fix_mesh_paths(self, text: str) -> str:
        fixed = text
        for broken_prefix in BROKEN_MESH_PREFIXES:
            fixed = fixed.replace(broken_prefix, FIXED_MESH_PREFIX)
        return fixed

    def _robot_description_callback(self, msg: String) -> None:
        fixed = self._fix_mesh_paths(msg.data)
        if fixed != self.latest_robot_description_:
            self.latest_robot_description_ = fixed
            self.get_logger().info("Updated original URDF using /ros2_control/robot_description.")

    def _publish_latest(self) -> None:
        if self.latest_robot_description_ is None:
            if self.get_clock().now() - self.started_at > Duration(seconds=5.0):
                self.get_logger().warn("Still waiting for a usable original URDF.")
            return

        msg = String()
        msg.data = self.latest_robot_description_
        self.publisher_.publish(msg)


def main() -> None:
    rclpy.init()
    node = FixedRobotDescriptionPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
