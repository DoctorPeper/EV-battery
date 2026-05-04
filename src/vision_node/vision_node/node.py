# -*- coding: utf-8 -*-
"""Vision node — Phase 2.3: 매 trigger 마다 다른 객체 수 시뮬레이션."""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from system_schemas.schemas import (
    Topics, CameraStateMsg, DetectionsMsg, DetectedObject, InspectResultMsg,
    HealthMsg, LogMsg, LogLevel, to_json, from_json,
)


# Mock: trigger 마다 다른 객체 수
# Phase 2.4: 단계 1 의 trigger 1, 2 + 단계 2 의 verify trigger 들
# 단계 1 (DISASSEMBLE): trigger#1 = 3 obj, trigger#2 = 2 obj
# 단계 2 (VERIFY): trigger#3, #4, #5 = 0 obj (검증 통과)
_MOCK_TRIGGER_SEQUENCE = [
    [(800.0, 200.0), (200.0, 200.0), (500.0, 200.0)],  # trigger 1: 3 objects (단계 1)
    [(300.0, 600.0), (700.0, 600.0)],                   # trigger 2: 2 objects (단계 1)
    [],                                                  # trigger 3: 검증, 0 objects
    [],                                                  # trigger 4: 검증, 0 objects
    [],                                                  # trigger 5: 검증, 0 objects
    [],                                                  # 추가 빈 trigger (안전망)
]


class VisionNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_node")

        self.declare_parameter("mock_mode", True)
        self._mock = bool(self.get_parameter("mock_mode").value)

        # Cycle 시작/종료 추적해서 trigger 카운터 reset
        self._current_cycle_id = ""
        self._trigger_count_in_cycle = 0
        self._last_processed_frame_id = -1

        self.create_subscription(String, Topics.STATE_CAMERA,
                                 self._on_camera_state, 10)
        self.create_subscription(String, Topics.CYCLE_STARTED,
                                 self._on_cycle_started, 10)
        self.create_subscription(String, Topics.CYCLE_ENDED,
                                 self._on_cycle_ended, 10)

        self.pub_det = self.create_publisher(String, Topics.VISION_DETECTIONS, 10)
        self.pub_insp = self.create_publisher(
            String, Topics.VISION_INSPECT_RESULT, 10)
        self.pub_health = self.create_publisher(String, Topics.SYSTEM_HEALTH, 10)
        self.pub_log = self.create_publisher(String, Topics.SYSTEM_LOG, 50)

        self.create_timer(1.0, self._health_tick)

        self.get_logger().info(f"vision_node started (mock={self._mock})")

    def _on_cycle_started(self, msg: String) -> None:
        try:
            import json
            data = json.loads(msg.data)
            self._current_cycle_id = str(data.get("cycle_id", ""))
            self._trigger_count_in_cycle = 0
            self.get_logger().info(
                f"cycle started, trigger counter reset: {self._current_cycle_id}")
        except Exception:
            pass

    def _on_cycle_ended(self, msg: String) -> None:
        self._current_cycle_id = ""
        self._trigger_count_in_cycle = 0

    def _on_camera_state(self, msg: String) -> None:
        try:
            state = from_json(CameraStateMsg, msg.data)
        except Exception as e:
            self.get_logger().warning(f"camera state parse: {e}")
            return

        if state.last_frame_id == 0:
            return
        if state.last_frame_id == self._last_processed_frame_id:
            return
        self._last_processed_frame_id = state.last_frame_id

        if self._mock:
            self._mock_process(state)

    def _mock_process(self, state: CameraStateMsg) -> None:
        # Trigger 순서에 따라 다른 객체 수 발행
        idx = self._trigger_count_in_cycle
        self._trigger_count_in_cycle += 1
        positions = (_MOCK_TRIGGER_SEQUENCE[idx]
                     if idx < len(_MOCK_TRIGGER_SEQUENCE) else [])

        objs = []
        for i, (x, y) in enumerate(positions):
            objs.append(DetectedObject(
                track_id=i + 1, class_id=1, conf=0.9,
                x=x, y=y,
                w=40.0, h=40.0, angle_deg=0.0,
            ))

        det = DetectionsMsg(
            frame_id=state.last_frame_id,
            frame_path=state.last_frame_path,
            img_width=1920, img_height=1200,
            objects=objs,
        )
        s = String()
        s.data = to_json(det)
        self.pub_det.publish(s)
        self.get_logger().info(
            f"mock detections: trigger#{idx+1} frame_id={state.last_frame_id} "
            f"objects={len(objs)}"
        )

        ins = InspectResultMsg(
            pass_bit=1 if not objs else 0,
            raw_count=len(objs),
            remaining_count=len(objs),
            conf_threshold=0.81,
            frame_path=state.last_frame_path,
        )
        si = String()
        si.data = to_json(ins)
        self.pub_insp.publish(si)

    def _health_tick(self) -> None:
        h = HealthMsg(node="vision_node", alive=True, errors=0,
                      info={"mock": self._mock,
                            "current_cycle": self._current_cycle_id,
                            "trigger_count": self._trigger_count_in_cycle})
        s = String()
        s.data = to_json(h)
        self.pub_health.publish(s)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
