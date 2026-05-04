# -*- coding: utf-8 -*-
"""Robot API (Phase 2.0).

추가 기능:
  - GotoInspectPoseCmd 의 start_id 별 다른 mock 시간.
  - WorkAtTargetCmd 의 is_retry 플래그 인식 (mock 에선 단지 로깅).
  - CycleEndCmd 의 nutrunner_ng_count 반영 (mock 에선 로깅).
"""
from __future__ import annotations

import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from system_schemas.schemas import (
    Topics, RobotStateMsg, RobotStateEnum, Pose, HealthMsg, LogMsg, LogLevel,
    MoveToTargetCmd, WorkAtTargetCmd, ReportInspectCmd, CycleEndCmd,
    AbortCmd, GotoHomeCmd, GotoInspectPoseCmd, WorkCompletedNotice,
    to_json, from_json,
)


class RobotApiNode(Node):
    def __init__(self) -> None:
        super().__init__("robot_api")

        self.declare_parameter("hi6_host", "192.168.1.150")
        self.declare_parameter("hi6_port", 8888)
        self.declare_parameter("mock_mode", True)
        self.declare_parameter("poll_period_sec", 0.1)

        self._mock = bool(self.get_parameter("mock_mode").value)
        self._poll_period = float(self.get_parameter("poll_period_sec").value)

        self._current_state = RobotStateEnum.IDLE
        self._ack_seq = 0
        self._last_cmd_seq = 0
        self._mock_target_state: Optional[RobotStateEnum] = None
        self._mock_state_until: float = 0.0

        # Phase 2.2: 진행 중인 work 추적
        self._pending_work_target_id: int = 0
        self._pending_work_is_retry: bool = False

        # ★ Phase 2.3 — Mock pose 시뮬레이션 (실 H/W 면 robot 으로부터 read)
        # base 좌표 단위 mm, deg
        self._mock_pose = Pose(x=0.0, y=0.0, z=500.0,
                               rx=180.0, ry=0.0, rz=0.0)
        # start_id 별 inspect_pose 의 base 좌표 (예시 — 실 H/W 에선 teaching 값)
        self._mock_inspect_pose_by_start_id = {
            1: Pose(x=1000.0, y=500.0, z=600.0, rx=180.0, ry=0.0, rz=0.0),
            2: Pose(x=2000.0, y=500.0, z=600.0, rx=180.0, ry=0.0, rz=0.0),
            3: Pose(x=2000.0, y=1500.0, z=600.0, rx=180.0, ry=0.0, rz=0.0),
            4: Pose(x=1000.0, y=1500.0, z=600.0, rx=180.0, ry=0.0, rz=0.0),
        }
        self._mock_home_pose = Pose(x=0.0, y=0.0, z=800.0,
                                     rx=180.0, ry=0.0, rz=0.0)
        # Work 후 복귀할 inspect_pose 기억 (현재 cycle 의 inspect_pose)
        self._last_inspect_pose: Pose = Pose()

        for topic, h in [
            (Topics.CMD_ROBOT_MOVE,         self._on_move),
            (Topics.CMD_ROBOT_WORK,         self._on_work),
            (Topics.CMD_ROBOT_INSPECT_PASS, self._on_inspect_pass),
            (Topics.CMD_ROBOT_INSPECT_FAIL, self._on_inspect_fail),
            (Topics.CMD_ROBOT_CYCLE_END,    self._on_cycle_end),
            (Topics.CMD_ROBOT_ABORT,        self._on_abort),
            (Topics.CMD_ROBOT_GOTO_HOME,    self._on_goto_home),
            (Topics.CMD_ROBOT_GOTO_INSPECT, self._on_goto_inspect),
        ]:
            self.create_subscription(String, topic, h, 10)

        self.pub_state = self.create_publisher(String, Topics.STATE_ROBOT, 10)
        self.pub_health = self.create_publisher(String, Topics.SYSTEM_HEALTH, 10)
        self.pub_log = self.create_publisher(String, Topics.SYSTEM_LOG, 50)
        # Phase 2.2: work 완료 시 plc_api 에게 알림 (mock 전용)
        self.pub_work_completed = self.create_publisher(
            String, Topics.NOTICE_WORK_COMPLETED, 10)

        self.create_timer(self._poll_period, self._poll_tick)
        self.create_timer(1.0, self._health_tick)

        self._log("INFO", f"robot_api started (mock={self._mock})")

    def _poll_tick(self) -> None:
        if self._mock:
            self._mock_state_machine()
        self._publish_state()

    def _mock_state_machine(self) -> None:
        now = time.time()
        if self._mock_target_state and now >= self._mock_state_until:
            prev_state = self._current_state
            self._current_state = self._mock_target_state
            self._ack_seq = self._last_cmd_seq
            self._mock_target_state = None

            # ★ Mock: state 전이 시 pose 갱신
            if self._current_state == RobotStateEnum.AT_HOME:
                self._mock_pose = Pose(
                    x=self._mock_home_pose.x, y=self._mock_home_pose.y,
                    z=self._mock_home_pose.z, rx=self._mock_home_pose.rx,
                    ry=self._mock_home_pose.ry, rz=self._mock_home_pose.rz,
                )
            # ★ Phase 2.4: work 후 AT_INSPECT_POSE 로 state 만 전환,
            # pose 는 마지막 target 위치 그대로 유지 (eye-in-hand 카메라).
            # Phase 2.3 에서 inspect_pose 로 복귀시키던 로직은 제거됨.
            #
            # 이유: 단계 1 의 trigger 가 발생하는 위치가 robot 의 현재 위치
            # (마지막 target) 이어야 하므로, work 후 pose 가 변하면 안 됨.

            self._log("MOCK",
                      f"state → {self._current_state.value} "
                      f"ack={self._ack_seq}")

            # Phase 2.2: WORKING → AT_INSPECT_POSE 시 work_completed notice 발행
            if (prev_state == RobotStateEnum.WORKING and
                    self._current_state == RobotStateEnum.AT_INSPECT_POSE and
                    self._pending_work_target_id > 0):
                notice = WorkCompletedNotice(
                    target_id=self._pending_work_target_id,
                    work_type="disassemble",
                    is_retry=self._pending_work_is_retry,
                )
                s = String()
                s.data = to_json(notice)
                self.pub_work_completed.publish(s)
                self._log("MOCK",
                          f"work_completed notice: target_id="
                          f"{self._pending_work_target_id} "
                          f"retry={self._pending_work_is_retry}")
                self._pending_work_target_id = 0
                self._pending_work_is_retry = False

    def _publish_state(self) -> None:
        msg = RobotStateMsg(
            state=self._current_state, ack_seq=self._ack_seq, error_code=0,
            pose=self._mock_pose,
            cycle_active=(self._current_state not in (
                RobotStateEnum.IDLE, RobotStateEnum.AT_HOME,
                RobotStateEnum.BOOT)),
            at_home=(self._current_state == RobotStateEnum.AT_HOME),
            moving=(self._current_state == RobotStateEnum.MOVING_TO_TARGET),
            connected=True, last_poll_ms=0.0,
        )
        s = String()
        s.data = to_json(msg)
        self.pub_state.publish(s)

    def _set_mock_transition(self, intermediate: RobotStateEnum,
                             target: RobotStateEnum, sec: float) -> None:
        if self._mock:
            self._current_state = intermediate
            self._mock_target_state = target
            self._mock_state_until = time.time() + sec

    def _on_move(self, msg: String) -> None:
        try:
            cmd = from_json(MoveToTargetCmd, msg.data)
        except Exception as e:
            self._log("WARN", f"move parse: {e}")
            return
        self._log("CMD", f"move seq={cmd.seq} x={cmd.x_mm} y={cmd.y_mm} "
                         f"target_id={cmd.target_id}")
        self._last_cmd_seq = cmd.seq
        # ★ Mock: vision 좌표 (camera frame) 를 robot base 로 그냥 매핑
        # 실 H/W 에선 calibration 행렬을 곱한 변환 결과
        self._mock_pose = Pose(
            x=cmd.x_mm, y=cmd.y_mm, z=300.0,  # work height 가정
            rx=180.0, ry=0.0, rz=cmd.angle_deg,
        )
        self._set_mock_transition(
            RobotStateEnum.MOVING_TO_TARGET, RobotStateEnum.AT_TARGET, 1.0)

    def _on_work(self, msg: String) -> None:
        try:
            cmd = from_json(WorkAtTargetCmd, msg.data)
        except Exception as e:
            self._log("WARN", f"work parse: {e}")
            return
        retry_str = " (retry)" if cmd.is_retry else ""
        self._log("CMD", f"work seq={cmd.seq} type={cmd.work_type} "
                         f"target_id={cmd.target_id}{retry_str}")
        self._last_cmd_seq = cmd.seq
        # Phase 2.2: 작업 추적
        self._pending_work_target_id = cmd.target_id
        self._pending_work_is_retry = cmd.is_retry
        # ★ work 끝나면 inspect_pose 로 복귀 (mock 시뮬)
        # _poll_tick 에서 state 가 AT_INSPECT_POSE 로 바뀔 때 pose 도 갱신
        self._set_mock_transition(
            RobotStateEnum.WORKING, RobotStateEnum.AT_INSPECT_POSE, 1.5)

    def _on_inspect_pass(self, msg: String) -> None:
        try:
            cmd = from_json(ReportInspectCmd, msg.data)
        except Exception as e:
            self._log("WARN", f"inspect_pass parse: {e}")
            return
        self._log("CMD", f"inspect_pass seq={cmd.seq}")
        self._last_cmd_seq = cmd.seq
        if self._mock:
            self._ack_seq = cmd.seq

    def _on_inspect_fail(self, msg: String) -> None:
        try:
            cmd = from_json(ReportInspectCmd, msg.data)
        except Exception as e:
            self._log("WARN", f"inspect_fail parse: {e}")
            return
        self._log("CMD", f"inspect_fail seq={cmd.seq}")
        self._last_cmd_seq = cmd.seq
        if self._mock:
            self._ack_seq = cmd.seq

    def _on_cycle_end(self, msg: String) -> None:
        try:
            cmd = from_json(CycleEndCmd, msg.data)
        except Exception as e:
            self._log("WARN", f"cycle_end parse: {e}")
            return
        self._log("CMD",
                  f"cycle_end seq={cmd.seq} cmd={cmd.cmd.value} "
                  f"reason={cmd.reason} start_id={cmd.start_id} "
                  f"ng_count={cmd.nutrunner_ng_count}")
        self._last_cmd_seq = cmd.seq
        # TODO Phase 2: 실 HI6 에 cycle_done_ok / cycle_done_ng 비트 write
        # HRScript 가 EtherNet/IP 를 통해 PLC 측 RX 비트로 mirror
        self._set_mock_transition(
            RobotStateEnum.RETURNING, RobotStateEnum.AT_HOME, 1.0)

    def _on_abort(self, msg: String) -> None:
        try:
            cmd = from_json(AbortCmd, msg.data)
        except Exception as e:
            self._log("WARN", f"abort parse: {e}")
            return
        self._log("CMD", f"abort seq={cmd.seq} reason={cmd.reason}")
        self._last_cmd_seq = cmd.seq
        if self._mock:
            self._current_state = RobotStateEnum.AT_HOME
            self._ack_seq = cmd.seq

    def _on_goto_home(self, msg: String) -> None:
        try:
            cmd = from_json(GotoHomeCmd, msg.data)
        except Exception as e:
            self._log("WARN", f"goto_home parse: {e}")
            return
        self._log("CMD", f"goto_home seq={cmd.seq}")
        self._last_cmd_seq = cmd.seq
        self._set_mock_transition(
            RobotStateEnum.RETURNING, RobotStateEnum.AT_HOME, 1.0)

    def _on_goto_inspect(self, msg: String) -> None:
        try:
            cmd = from_json(GotoInspectPoseCmd, msg.data)
        except Exception as e:
            self._log("WARN", f"goto_inspect parse: {e}")
            return
        self._log("CMD", f"goto_inspect seq={cmd.seq} start_id={cmd.start_id}")
        self._last_cmd_seq = cmd.seq
        # ★ Mock: start_id 별 inspect_pose 의 base 좌표
        ip = self._mock_inspect_pose_by_start_id.get(
            cmd.start_id, self._mock_inspect_pose_by_start_id[1])
        # 도착할 inspect_pose 기억 (work 후 복귀에 사용)
        self._last_inspect_pose = Pose(x=ip.x, y=ip.y, z=ip.z,
                                        rx=ip.rx, ry=ip.ry, rz=ip.rz)
        self._mock_pose = Pose(x=ip.x, y=ip.y, z=ip.z,
                                rx=ip.rx, ry=ip.ry, rz=ip.rz)
        # Mock: start_id 별로 다른 시간 (실제 motion 거리 차이 시뮬레이션)
        sec_by_start = {1: 1.0, 2: 1.2, 3: 1.5, 4: 1.7}
        sec = sec_by_start.get(cmd.start_id, 1.0)
        self._set_mock_transition(
            RobotStateEnum.MOVING_TO_TARGET,
            RobotStateEnum.AT_INSPECT_POSE, sec)

    def _health_tick(self) -> None:
        h = HealthMsg(node="robot_api", alive=True, errors=0,
                      info={"mock": self._mock,
                            "state": self._current_state.value})
        s = String()
        s.data = to_json(h)
        self.pub_health.publish(s)

    def _log(self, category: str, message: str) -> None:
        self.get_logger().info(f"[{category}] {message}")
        try:
            log = LogMsg(level=LogLevel.INFO, category=category,
                         message=message, source_node="robot_api")
            s = String()
            s.data = to_json(log)
            self.pub_log.publish(s)
        except Exception:
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotApiNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
