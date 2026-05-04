# -*- coding: utf-8 -*-
"""PLC API (Phase 2.2).

추가 기능:
  - work_completed notice 수신 → 즉시 nutrunner event 발행
  - NG 시나리오 (특정 target_id 에서 NG 반환)
  - retry 시 결과 분기 (retry 성공 vs retry 도 실패)
  - 에러 주입 (test/inject_error) 수신
  - 안전 조건 reject 시뮬레이션
"""
from __future__ import annotations

import time
from typing import List

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from system_schemas.schemas import (
    Topics, GripperStateMsg, NutrunnerStateMsg, NutrunnerEventMsg,
    PLCConnectionMsg, PLCStartRequestCmd, PLCStartRequestAcked,
    PLCCycleStartEvent, CycleKind, WorkCompletedNotice,
    TestInjectErrorCmd, TestConfigureMockCmd,
    ErrorMsg, ErrorCode, ErrorSource, ErrorSeverity,
    HealthMsg, LogMsg, LogLevel, to_json, from_json,
)


class PLCApiNode(Node):
    def __init__(self) -> None:
        super().__init__("plc_api")

        self.declare_parameter("plc_host", "192.168.1.100")
        self.declare_parameter("plc_port", 5007)
        self.declare_parameter("mock_mode", True)
        self.declare_parameter("mock_plc_safety_delay_sec", 0.5)
        self.declare_parameter("mock_plc_safety_reject", False)  # 안전조건 reject 시뮬

        self._mock = bool(self.get_parameter("mock_mode").value)
        self._mock_safety_delay = float(
            self.get_parameter("mock_plc_safety_delay_sec").value)
        self._mock_safety_reject = bool(
            self.get_parameter("mock_plc_safety_reject").value)

        self._fastening_count = 0

        # NG scenario (REST 또는 ros param 으로 변경 가능)
        self._ng_target_ids: List[int] = []
        self._ng_judgment: str = "NG_TORQUE_LOW"
        self._ng_after_retry_judgment: str = "OK"

        # Pending PLC start request
        self._pending_start_request = None
        self._pending_start_request_at = 0.0

        # Subscriptions
        self.create_subscription(
            String, Topics.CMD_PLC_START_REQUEST,
            self._on_start_request_cmd, 10)
        # ★ Phase 2.2: work_completed notice 수신
        self.create_subscription(
            String, Topics.NOTICE_WORK_COMPLETED,
            self._on_work_completed, 10)
        self.create_subscription(
            String, Topics.CMD_TEST_CONFIGURE_MOCK,
            self._on_configure_mock, 10)
        self.create_subscription(
            String, Topics.CMD_TEST_INJECT_ERROR,
            self._on_inject_error, 10)

        # Publishers
        self.pub_grip = self.create_publisher(String, Topics.STATE_GRIPPER, 10)
        self.pub_nut = self.create_publisher(String, Topics.STATE_NUTRUNNER, 10)
        self.pub_event = self.create_publisher(
            String, Topics.EVENT_NUTRUNNER, 50)
        self.pub_conn = self.create_publisher(
            String, Topics.PLC_CONNECTION, 10)
        self.pub_health = self.create_publisher(
            String, Topics.SYSTEM_HEALTH, 10)
        self.pub_log = self.create_publisher(String, Topics.SYSTEM_LOG, 50)
        self.pub_error = self.create_publisher(
            String, Topics.EVENT_ERROR, 50)
        self.pub_cycle_start_event = self.create_publisher(
            String, Topics.EVENT_PLC_CYCLE_START, 50)
        self.pub_start_acked = self.create_publisher(
            String, Topics.EVENT_PLC_START_ACKED, 10)

        self.create_timer(0.1, self._mock_plc_safety_tick)
        self.create_timer(0.5, self._gripper_periodic)  # gripper state 주기적 발행
        self.create_timer(0.2, self._connection_tick)
        self.create_timer(1.0, self._health_tick)

        self._log(f"plc_api started (mock={self._mock})")

    # ──────────────────────────────────────────────────────────────
    # Test config
    # ──────────────────────────────────────────────────────────────

    def _on_configure_mock(self, msg: String) -> None:
        try:
            cmd = from_json(TestConfigureMockCmd, msg.data)
        except Exception as e:
            self._log(f"configure_mock parse: {e}")
            return
        self._ng_target_ids = list(cmd.ng_target_ids)
        self._ng_judgment = cmd.ng_judgment
        self._ng_after_retry_judgment = cmd.ng_after_retry_judgment
        self._log(f"mock configured: ng_targets={self._ng_target_ids} "
                  f"judgment={self._ng_judgment} retry_result={self._ng_after_retry_judgment}")

    def _on_inject_error(self, msg: String) -> None:
        """에러 주입 — plc_api 출처 에러를 발행."""
        try:
            cmd = from_json(TestInjectErrorCmd, msg.data)
        except Exception as e:
            self._log(f"inject_error parse: {e}")
            return
        if cmd.source != ErrorSource.PLC:
            return  # 다른 노드의 에러는 그 노드가 처리
        err = ErrorMsg(
            code=cmd.code, source=cmd.source, severity=cmd.severity,
            message=cmd.message,
        )
        s = String()
        s.data = to_json(err)
        self.pub_error.publish(s)
        self._log(f"injected error: {cmd.code.value} severity={cmd.severity.value}")

    # ──────────────────────────────────────────────────────────────
    # Cycle start (Phase 2.0)
    # ──────────────────────────────────────────────────────────────

    def _on_start_request_cmd(self, msg: String) -> None:
        try:
            cmd = from_json(PLCStartRequestCmd, msg.data)
        except Exception as e:
            self._log(f"start_request parse: {e}")
            return

        self._log(f"start_request received: req_id={cmd.request_id} "
                  f"start_id={cmd.start_id} kind={cmd.kind.value}")

        if self._mock:
            ack = PLCStartRequestAcked(
                request_id=cmd.request_id, success=True, error="",
            )
            s = String()
            s.data = to_json(ack)
            self.pub_start_acked.publish(s)

            # Phase 2.2: 안전 조건 reject 시뮬레이션
            if self._mock_safety_reject:
                self._log("mock: PLC SAFETY REJECT (mock_plc_safety_reject=True)")
                err = ErrorMsg(
                    code=ErrorCode.PLC_SAFETY_TRIGGERED,
                    source=ErrorSource.PLC,
                    severity=ErrorSeverity.FATAL,
                    message="mock safety triggered",
                )
                se = String()
                se.data = to_json(err)
                self.pub_error.publish(se)
                # cycle_start event 는 발행하지 않음 → control_plane 이 timeout 으로 감지해야
                # 하지만 깔끔히 끝내기 위해 reject ack 도 발행 가능 (지금은 ack 만 보냄)
                return

            self._pending_start_request = cmd
            self._pending_start_request_at = time.time()
            self._log(f"mock: scheduled PLC cycle_start in "
                      f"{self._mock_safety_delay}s")

    def _mock_plc_safety_tick(self) -> None:
        if not self._mock or self._pending_start_request is None:
            return
        now = time.time()
        if now - self._pending_start_request_at >= self._mock_safety_delay:
            req = self._pending_start_request
            self._pending_start_request = None
            evt = PLCCycleStartEvent(
                start_id=req.start_id,
                kind=req.kind,
                workpiece_type=req.workpiece_type,
                expected_target_count=req.expected_target_count,
                matching_request_id=req.request_id,
            )
            s = String()
            s.data = to_json(evt)
            self.pub_cycle_start_event.publish(s)
            self._log(f"mock PLC: cycle_start emitted "
                      f"start_id={req.start_id} expected={req.expected_target_count} "
                      f"req_id={req.request_id}")

    # ──────────────────────────────────────────────────────────────
    # Phase 2.2 — Work completed → nutrunner event
    # ──────────────────────────────────────────────────────────────

    def _on_work_completed(self, msg: String) -> None:
        """robot_api 가 work 완료 알림 → 즉시 nutrunner event 발행."""
        try:
            notice = from_json(WorkCompletedNotice, msg.data)
        except Exception as e:
            self._log(f"work_completed parse: {e}")
            return

        if not self._mock:
            return  # 실 H/W 면 PLC 가 자동 감지

        # Target 이 NG 리스트에 있는지 + retry 인지에 따라 judgment 결정
        is_ng_target = (notice.target_id in self._ng_target_ids)
        if is_ng_target:
            if notice.is_retry:
                # Retry 상황 — 사전 설정된 retry 결과 사용
                judgment = self._ng_after_retry_judgment
            else:
                # 첫 시도 — NG 발생
                judgment = self._ng_judgment
        else:
            judgment = "OK"

        self._fastening_count += 1
        evt = NutrunnerEventMsg(
            event="fastening_completed",
            torque_nm=12.34 if judgment == "OK" else 8.5,  # NG 면 토크 낮음
            angle_deg=90.0,
            judgment=judgment,
            cycle_count=self._fastening_count,
            target_id=notice.target_id,
        )
        s = String()
        s.data = to_json(evt)
        self.pub_event.publish(s)
        self._log(f"nutrunner event: target_id={notice.target_id} "
                  f"judgment={judgment} retry={notice.is_retry}")

        # Nutrunner state 도 업데이트
        nut = NutrunnerStateMsg(
            is_running=False,
            current_torque=0.0, current_angle=0.0,
            final_torque=evt.torque_nm,
            final_angle=evt.angle_deg,
            judgment=judgment,
            cycle_count=self._fastening_count,
            error_code=0 if judgment == "OK" else 1,
        )
        sn = String()
        sn.data = to_json(nut)
        self.pub_nut.publish(sn)

    # ──────────────────────────────────────────────────────────────
    # Periodic gripper state (단순화 — 항상 closed)
    # ──────────────────────────────────────────────────────────────

    def _gripper_periodic(self) -> None:
        # Gripper 상태는 단순화 — 실 환경에선 robot 의 명령에 따라 변경
        grip = GripperStateMsg(
            is_closed=False, object_detected=False, error_code=0)
        s = String()
        s.data = to_json(grip)
        self.pub_grip.publish(s)

    def _connection_tick(self) -> None:
        c = PLCConnectionMsg(
            connected=True, mode="mock" if self._mock else "live",
            stale=False, last_ok_ts=time.time(), errors=0,
        )
        s = String()
        s.data = to_json(c)
        self.pub_conn.publish(s)

    def _health_tick(self) -> None:
        h = HealthMsg(node="plc_api", alive=True, errors=0,
                      info={"mock": self._mock,
                            "fastening_count": self._fastening_count,
                            "ng_targets": self._ng_target_ids,
                            "ng_judgment": self._ng_judgment,
                            "safety_reject": self._mock_safety_reject})
        s = String()
        s.data = to_json(h)
        self.pub_health.publish(s)

    def _log(self, message: str) -> None:
        self.get_logger().info(message)
        try:
            log = LogMsg(level=LogLevel.INFO, category="PLC",
                         message=message, source_node="plc_api")
            s = String()
            s.data = to_json(log)
            self.pub_log.publish(s)
        except Exception:
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PLCApiNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
