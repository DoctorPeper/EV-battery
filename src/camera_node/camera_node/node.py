# -*- coding: utf-8 -*-
"""Camera node — capture trigger 받으면 mock frame path 발행."""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from system_schemas.schemas import (
    Topics, CameraStateMsg, CaptureCmd, HealthMsg, LogMsg, LogLevel,
    to_json, from_json,
)


class CameraNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_node")

        self.declare_parameter("mock_mode", True)
        self.declare_parameter("mock_image_path", "/tmp/mock_frame.jpg")

        self._mock = bool(self.get_parameter("mock_mode").value)
        self._mock_path = str(self.get_parameter("mock_image_path").value)

        self._frame_id = 0
        self._last_frame_path = ""

        self.create_subscription(String, Topics.CMD_CAPTURE,
                                 self._on_capture_cmd, 10)
        self.pub_state = self.create_publisher(String, Topics.STATE_CAMERA, 10)
        self.pub_health = self.create_publisher(String, Topics.SYSTEM_HEALTH, 10)
        self.pub_log = self.create_publisher(String, Topics.SYSTEM_LOG, 50)

        self.create_timer(1.0, self._publish_state_periodic)
        self.create_timer(1.0, self._health_tick)

        self.get_logger().info(f"camera_node started (mock={self._mock})")

    def _on_capture_cmd(self, msg: String) -> None:
        try:
            cmd = from_json(CaptureCmd, msg.data)
        except Exception as e:
            self.get_logger().warning(f"capture parse: {e}")
            return
        self._frame_id += 1
        if self._mock:
            self._last_frame_path = f"{self._mock_path}.{self._frame_id}"
        else:
            # TODO Phase 2: 실 카메라
            self._last_frame_path = "/tmp/real_frame.jpg"
        self.get_logger().info(
            f"capture seq={cmd.seq} → frame_id={self._frame_id}"
        )
        self._publish_state(ready=True)

    def _publish_state_periodic(self) -> None:
        self._publish_state(ready=True)

    def _publish_state(self, ready: bool) -> None:
        msg = CameraStateMsg(
            ready=ready,
            last_frame_path=self._last_frame_path,
            last_frame_id=self._frame_id,
        )
        s = String()
        s.data = to_json(msg)
        self.pub_state.publish(s)

    def _health_tick(self) -> None:
        h = HealthMsg(node="camera_node", alive=True, errors=0,
                      info={"mock": self._mock, "frame_id": self._frame_id})
        s = String()
        s.data = to_json(h)
        self.pub_health.publish(s)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
