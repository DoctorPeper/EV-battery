# -*- coding: utf-8 -*-
"""Control plane — Cycle FSM 의 단일 진입점 (Phase 2.0).

Phase 2.0 변경사항:
  - cycle 시작 경로: UI → control_plane → plc_api → PLC → cycle_start event
    PC 사전 검증 → PLC 안전 게이트의 2-tier 검증.
  - start_id 도입.
  - Nutrunner NG 1회 재시도 정책.
  - cycle 결과 종합 판단 (PC 단독).
"""
from __future__ import annotations

import json
import time
import uuid
from dataclasses import dataclass, field
from datetime import datetime
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from pytz import timezone
from rclpy.node import Node
from std_msgs.msg import String

from system_schemas.schemas import (
    Topics, RobotStateEnum, CycleKind, CycleStatus, CycleStage, CommandKind,
    UICommandMsg, RobotStateMsg, GripperStateMsg, NutrunnerStateMsg,
    NutrunnerEventMsg,
    CycleSnapshotMsg, CycleStartedMsg, CycleEndedMsg, CycleEndCmd,
    AbortCmd, GotoHomeCmd, GotoInspectPoseCmd, MoveToTargetCmd,
    WorkAtTargetCmd, ReportInspectCmd, CaptureCmd,
    PLCStartRequestCmd, PLCStartRequestAcked, PLCCycleStartEvent,
    PLCCycleAbortEvent, ErrorMsg, ErrorCode, ErrorSource, ErrorSeverity,
    HealthMsg, LogMsg, LogLevel,
    TriggerCapturedMsg, TargetAttemptMsg,
    to_json, from_json,
)


_KST = timezone("Asia/Seoul")


def _ts_kst() -> str:
    return datetime.now(_KST).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


# ──────────────────────────────────────────────────────────────────────

class CycleState(str, Enum):
    IDLE = "idle"
    REQUESTING_PLC_START = "requesting_plc_start"
    WAITING_PLC_CYCLE_START = "waiting_plc_cycle_start"
    WAITING_ROBOT_AT_INSPECT = "waiting_robot_at_inspect"
    PROCESSING_VISION = "processing_vision"
    SENDING_MOVE_CMD = "sending_move_cmd"
    WAITING_MOVE_ACK = "waiting_move_ack"
    SENDING_WORK_CMD = "sending_work_cmd"
    WAITING_WORK_DONE = "waiting_work_done"
    WAITING_NUTRUNNER_RESULT = "waiting_nutrunner_result"
    # ★ Phase 2.4 — 검증 단계 state
    VERIFY_GOTO_NEXT = "verify_goto_next"     # 다음 검증 위치로 이동 명령
    VERIFY_WAITING_ARRIVAL = "verify_waiting_arrival"  # 도착 대기
    VERIFY_PROCESSING = "verify_processing"   # 검증 vision 처리
    REPORTING_INSPECT = "reporting_inspect"
    ENDING_CYCLE = "ending_cycle"
    ERROR = "error"


@dataclass
class TargetItem:
    track_id: int = 0
    class_id: int = 0
    x_mm: float = 0.0
    y_mm: float = 0.0
    angle_deg: float = 0.0
    conf: float = 0.0


@dataclass
class CycleContext:
    cycle_id: str
    kind: CycleKind
    start_id: int = 1
    workpiece_type: str = ""
    expected_target_count: int = 0    # ★ Phase 2.3
    state: CycleState = CycleState.IDLE
    started_at: float = 0.0
    queue: List[TargetItem] = field(default_factory=list)
    queue_total: int = 0
    processed_count: int = 0
    last_cmd_seq: int = 0
    last_cmd_kind: Optional[CommandKind] = None
    last_ack_seen: int = 0
    inspect_pass: Optional[bool] = None
    error_message: str = ""

    # Nutrunner NG 추적
    current_target_retried: bool = False
    current_target_track_id: int = 0
    nutrunner_ok_count: int = 0
    nutrunner_ng_count: int = 0
    errors: List[str] = field(default_factory=list)

    # Cycle 시작 추적
    plc_start_request_id: str = ""
    plc_start_acked: bool = False

    # ★ Phase 2.3 — Multi-pass + log 추적
    trigger_idx: int = 0              # 현재 trigger 번호 (1부터, capture 마다 ++)
    target_seq_total: int = 0         # cycle 내 누적 target_seq (1부터, target 마다 ++)
    last_frame_path: str = ""         # 현재 trigger 의 이미지 경로
    last_frame_id: int = 0
    current_target_started_at: float = 0.0   # target 시작 시각
    # ★ Robot pose 캡처 — work 시작 시점 (AT_TARGET 도착 직후)
    current_target_pose_x: float = 0.0
    current_target_pose_y: float = 0.0
    current_target_pose_z: float = 0.0
    current_target_pose_rx: float = 0.0
    current_target_pose_ry: float = 0.0
    current_target_pose_rz: float = 0.0
    # ★ Robot pose 캡처 — trigger 시점 (inspect_pose)
    current_trigger_pose_x: float = 0.0
    current_trigger_pose_y: float = 0.0
    current_trigger_pose_z: float = 0.0
    current_trigger_pose_rx: float = 0.0
    current_trigger_pose_ry: float = 0.0
    current_trigger_pose_rz: float = 0.0
    # ★ Phase 2.4 — Two-stage cycle (해체 + 검증)
    stage: CycleStage = CycleStage.DISASSEMBLE  # 현재 단계
    # 단계 1 에서 trigger 가 발생한 위치들 (Pose) — 단계 2 의 검증 순회에 사용
    # 인덱스 0: inspect_pose, 1, 2, ... : 각 trigger 가 발생한 위치
    trigger_positions: List[Tuple[float, float, float, float, float, float]] = (
        field(default_factory=list))
    verify_position_idx: int = 0      # 현재 검증 중인 trigger_position 인덱스
    verify_round: int = 0             # 검증 round (객체 발견 시 다시 시작)


# ──────────────────────────────────────────────────────────────────────

class ControlPlane(Node):
    def __init__(self) -> None:
        super().__init__("control_plane")

        # State cache
        self._robot_state: Optional[RobotStateMsg] = None
        self._gripper: Optional[GripperStateMsg] = None
        self._nutrunner: Optional[NutrunnerStateMsg] = None
        self._plc_connected: bool = False

        # Cycle context
        self._cycle: Optional[CycleContext] = None
        self._cmd_seq_counter: int = 0

        # Subscriptions
        self.create_subscription(String, Topics.STATE_ROBOT,
                                 self._on_robot_state, 10)
        self.create_subscription(String, Topics.STATE_GRIPPER,
                                 self._on_gripper_state, 10)
        self.create_subscription(String, Topics.STATE_NUTRUNNER,
                                 self._on_nutrunner_state, 10)
        self.create_subscription(String, Topics.EVENT_NUTRUNNER,
                                 self._on_nutrunner_event, 50)
        self.create_subscription(String, Topics.PLC_CONNECTION,
                                 self._on_plc_connection, 10)
        self.create_subscription(String, Topics.VISION_DETECTIONS,
                                 self._on_detections, 10)
        self.create_subscription(String, Topics.VISION_INSPECT_RESULT,
                                 self._on_inspect_result, 10)
        self.create_subscription(String, Topics.UI_COMMAND,
                                 self._on_ui_command, 10)
        # ★ Phase 2.0: PLC 이벤트 구독
        self.create_subscription(String, Topics.EVENT_PLC_START_ACKED,
                                 self._on_plc_start_acked, 10)
        self.create_subscription(String, Topics.EVENT_PLC_CYCLE_START,
                                 self._on_plc_cycle_start_event, 50)
        self.create_subscription(String, Topics.EVENT_PLC_CYCLE_ABORT,
                                 self._on_plc_cycle_abort_event, 50)

        # Publishers
        self.pub_cmd_move = self.create_publisher(
            String, Topics.CMD_ROBOT_MOVE, 10)
        self.pub_cmd_work = self.create_publisher(
            String, Topics.CMD_ROBOT_WORK, 10)
        self.pub_cmd_inspect_pass = self.create_publisher(
            String, Topics.CMD_ROBOT_INSPECT_PASS, 10)
        self.pub_cmd_inspect_fail = self.create_publisher(
            String, Topics.CMD_ROBOT_INSPECT_FAIL, 10)
        self.pub_cmd_cycle_end = self.create_publisher(
            String, Topics.CMD_ROBOT_CYCLE_END, 10)
        self.pub_cmd_abort = self.create_publisher(
            String, Topics.CMD_ROBOT_ABORT, 10)
        self.pub_cmd_home = self.create_publisher(
            String, Topics.CMD_ROBOT_GOTO_HOME, 10)
        self.pub_cmd_inspect_pose = self.create_publisher(
            String, Topics.CMD_ROBOT_GOTO_INSPECT, 10)
        self.pub_cmd_capture = self.create_publisher(
            String, Topics.CMD_CAPTURE, 10)

        self.pub_cycle_started = self.create_publisher(
            String, Topics.CYCLE_STARTED, 10)
        self.pub_cycle_ended = self.create_publisher(
            String, Topics.CYCLE_ENDED, 10)
        self.pub_cycle_snap = self.create_publisher(
            String, Topics.CYCLE_SNAPSHOT, 10)
        self.pub_log = self.create_publisher(String, Topics.SYSTEM_LOG, 50)
        self.pub_health = self.create_publisher(
            String, Topics.SYSTEM_HEALTH, 10)
        self.pub_error = self.create_publisher(
            String, Topics.EVENT_ERROR, 50)

        # ★ Phase 2.0: PLC 명령 publisher
        self.pub_plc_start_req = self.create_publisher(
            String, Topics.CMD_PLC_START_REQUEST, 10)

        # ★ Phase 2.3: cycle log publishers
        self.pub_log_trigger = self.create_publisher(
            String, Topics.LOG_TRIGGER_CAPTURED, 50)
        self.pub_log_target_attempt = self.create_publisher(
            String, Topics.LOG_TARGET_ATTEMPT, 100)

        # Timers
        self.create_timer(0.1, self._snapshot_tick)
        self.create_timer(1.0, self._publish_health_tick)
        self.create_timer(0.05, self._watchdog_tick)

        self._log("INFO", "control_plane started (schema 2.0)")

    # ──────────────────────────────────────────────────────────────
    # Subscription callbacks
    # ──────────────────────────────────────────────────────────────

    def _on_robot_state(self, msg: String) -> None:
        try:
            self._robot_state = from_json(RobotStateMsg, msg.data)
            self._tick()
        except Exception as e:
            self._log("WARN", f"robot_state parse: {e}")

    def _on_gripper_state(self, msg: String) -> None:
        try:
            self._gripper = from_json(GripperStateMsg, msg.data)
        except Exception as e:
            self._log("WARN", f"gripper parse: {e}")

    def _on_nutrunner_state(self, msg: String) -> None:
        try:
            self._nutrunner = from_json(NutrunnerStateMsg, msg.data)
        except Exception as e:
            self._log("WARN", f"nutrunner parse: {e}")

    def _on_nutrunner_event(self, msg: String) -> None:
        """Nutrunner 작업 완료 이벤트 — Q2 의 NG retry 정책 적용.
        
        FSM 흐름:
          WAITING_NUTRUNNER_RESULT 에서만 처리.
          OK → SENDING_MOVE_CMD (다음 target)
          NG (첫 시도) → 재시도 work 명령 → WAITING_WORK_DONE
          NG (retry 도) → SENDING_MOVE_CMD (NG 누적 후 next)
        """
        try:
            evt = from_json(NutrunnerEventMsg, msg.data)
        except Exception as e:
            self._log("WARN", f"nutrunner event parse: {e}")
            return

        if evt.event != "fastening_completed":
            return
        if self._cycle is None:
            return
        c = self._cycle

        # WAITING_NUTRUNNER_RESULT 또는 WAITING_WORK_DONE 에서 처리
        # (timing 에 따라 robot 도착 직전에 nutrunner event 가 도착할 수도 있음)
        if c.state not in (CycleState.WAITING_NUTRUNNER_RESULT,
                           CycleState.WAITING_WORK_DONE):
            self._log("NUT", f"event ignored: state={c.state.value}")
            return

        self._log("NUT", f"event target_id={evt.target_id} "
                         f"judgment={evt.judgment} retry={c.current_target_retried}")

        if evt.judgment == "OK":
            c.nutrunner_ok_count += 1
            c.processed_count += 1
            c.target_seq_total += 1               # ★ Phase 2.3
            self._publish_target_attempt(evt, judgment="OK",
                                          is_retry=c.current_target_retried)
            c.current_target_retried = False
            c.state = CycleState.SENDING_MOVE_CMD
            self._log("FSM",
                      f"nutrunner OK [{c.processed_count}/{c.queue_total}] "
                      f"target_seq={c.target_seq_total}/{c.expected_target_count} "
                      f"→ SENDING_MOVE_CMD")
            self._tick()
        else:
            # NG — Q2 정책: 1회 재시도, 실패 시 NG 기록 후 다음
            self._publish_error(
                code=ErrorCode.PLC_NUTRUNNER_TORQUE_LOW,
                source=ErrorSource.PLC,
                severity=ErrorSeverity.RECOVERABLE,
                message=f"nutrunner NG judgment={evt.judgment} target={evt.target_id}",
                target_id=evt.target_id,
            )
            if not c.current_target_retried:
                self._log("NUT", "NG → retry work once")
                # NG 첫 시도 attempt log
                self._publish_target_attempt(evt, judgment=evt.judgment,
                                              is_retry=False)
                c.current_target_retried = True
                self._send_work_command(is_retry=True)
                c.state = CycleState.WAITING_WORK_DONE
            else:
                self._log("NUT", "NG after retry → record and move to next")
                self._publish_target_attempt(evt, judgment=evt.judgment,
                                              is_retry=True)
                c.nutrunner_ng_count += 1
                c.current_target_retried = False
                c.processed_count += 1
                c.target_seq_total += 1            # ★ NG 도 target 1개로 카운트
                c.errors.append(ErrorCode.PLC_NUTRUNNER_TORQUE_LOW.value)
                c.state = CycleState.SENDING_MOVE_CMD
                self._tick()

    def _on_plc_connection(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self._plc_connected = bool(data.get("connected", False))
        except Exception:
            pass

    def _on_detections(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            count = len(data.get("objects", []))
            self._log("VISION", f"detections received: {count} objects")
            if (self._cycle and
                    self._cycle.state == CycleState.PROCESSING_VISION):
                self._build_queue_from_detections(data)
                self._tick()
            else:
                self._log("WARN",
                          f"detections ignored: cycle_state="
                          f"{self._cycle.state.value if self._cycle else 'None'}")
        except Exception as e:
            self._log("WARN", f"detections parse: {e}")

    def _on_inspect_result(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            pass_bit = int(data.get("pass_bit", 0))
            if self._cycle and self._cycle.kind == CycleKind.INSPECT:
                self._cycle.inspect_pass = (pass_bit == 1)
                if self._cycle.state == CycleState.PROCESSING_VISION:
                    self._cycle.state = CycleState.REPORTING_INSPECT
                    self._tick()
        except Exception as e:
            self._log("WARN", f"inspect result parse: {e}")

    def _on_ui_command(self, msg: String) -> None:
        try:
            ui = from_json(UICommandMsg, msg.data)
        except Exception as e:
            self._log("WARN", f"ui_command parse: {e}")
            return
        self._log("UI", f"action={ui.action} req_id={ui.request_id}")
        self._handle_ui_action(ui)

    # ★ Phase 2.0: PLC start_request ack 수신
    def _on_plc_start_acked(self, msg: String) -> None:
        try:
            ack = from_json(PLCStartRequestAcked, msg.data)
        except Exception as e:
            self._log("WARN", f"plc_start_acked parse: {e}")
            return

        if (self._cycle is None or
                self._cycle.state != CycleState.REQUESTING_PLC_START):
            return
        if ack.request_id != self._cycle.plc_start_request_id:
            return  # 다른 request 의 ack

        if ack.success:
            self._cycle.plc_start_acked = True
            self._cycle.state = CycleState.WAITING_PLC_CYCLE_START
            self._log("PLC",
                      f"start_request acked → waiting PLC cycle_start "
                      f"req_id={ack.request_id}")
        else:
            self._log("ERROR", f"PLC rejected start_request: {ack.error}")
            self._publish_error(
                code=ErrorCode.PLC_START_REJECTED,
                source=ErrorSource.PLC,
                severity=ErrorSeverity.FATAL,
                message=ack.error or "PLC rejected start request",
            )
            self._finalize_cycle(CycleStatus.FAILED, "plc_rejected")

    # ★ Phase 2.0: PLC cycle_start 신호 수신
    def _on_plc_cycle_start_event(self, msg: String) -> None:
        try:
            evt = from_json(PLCCycleStartEvent, msg.data)
        except Exception as e:
            self._log("WARN", f"plc_cycle_start parse: {e}")
            return

        if (self._cycle is None or
                self._cycle.state != CycleState.WAITING_PLC_CYCLE_START):
            self._log("WARN",
                      f"PLC cycle_start ignored: cycle_state="
                      f"{self._cycle.state.value if self._cycle else 'None'}")
            return

        # request_id 매칭 확인 (best-effort — 빈 문자열도 통과)
        if (evt.matching_request_id and
                evt.matching_request_id != self._cycle.plc_start_request_id):
            self._log("WARN",
                      f"PLC cycle_start req mismatch: "
                      f"got={evt.matching_request_id} "
                      f"expected={self._cycle.plc_start_request_id}")
            return

        self._log("PLC",
                  f"PLC cycle_start received start_id={evt.start_id} "
                  f"kind={evt.kind.value}")

        # 실제 cycle 시작
        self._on_cycle_actually_starting()

    def _on_plc_cycle_abort_event(self, msg: String) -> None:
        try:
            evt = from_json(PLCCycleAbortEvent, msg.data)
        except Exception as e:
            self._log("WARN", f"plc_cycle_abort parse: {e}")
            return
        self._log("PLC", f"PLC cycle_abort received: {evt.reason}")
        self._abort_cycle(f"plc_abort: {evt.reason}")

    # ──────────────────────────────────────────────────────────────
    # UI command handling
    # ──────────────────────────────────────────────────────────────

    def _handle_ui_action(self, ui: UICommandMsg) -> None:
        action = ui.action
        if action == "start":
            kind_str = (ui.payload.get("kind") or "disassemble").lower()
            kind = CycleKind.INSPECT if kind_str == "inspect" else CycleKind.DISASSEMBLE
            start_id = int(ui.payload.get("start_id", 1))
            workpiece = str(ui.payload.get("workpiece_type", ""))
            expected = int(ui.payload.get("expected_target_count", 0))
            self._begin_cycle_request(kind, start_id, workpiece, expected)
        elif action == "stop":
            self._abort_cycle("ui_stop")
        elif action == "reset":
            self._reset()
        elif action == "abort":
            self._abort_cycle("ui_abort")
        elif action == "goto_home":
            self._send_goto_home()
        elif action == "goto_inspect_pose":
            self._send_goto_inspect(start_id=1)
        elif action == "test_target":
            self._log("INFO", f"test_target payload={ui.payload}")

    # ──────────────────────────────────────────────────────────────
    # Cycle lifecycle (Phase 2.0)
    # ──────────────────────────────────────────────────────────────

    def _begin_cycle_request(self, kind: CycleKind, start_id: int,
                             workpiece_type: str,
                             expected_target_count: int) -> None:
        """UI → control_plane 사전 검증 → plc_api 에 PLC write 요청.
        실제 cycle 시작은 PLC cycle_start event 도착 시.
        """
        # 사전 검증
        err = self._validate_start_request(kind, start_id, workpiece_type,
                                           expected_target_count)
        if err is not None:
            self._publish_error(
                code=err, source=ErrorSource.CYCLE,
                severity=ErrorSeverity.WARN,
                message=f"start request rejected: {err.value}",
            )
            return

        cycle_id = (
            f"{datetime.now(_KST).strftime('%Y%m%d_%H%M%S')}"
            f"_{uuid.uuid4().hex[:6]}"
        )
        request_id = uuid.uuid4().hex[:12]
        self._cycle = CycleContext(
            cycle_id=cycle_id,
            kind=kind,
            start_id=start_id,
            workpiece_type=workpiece_type,
            expected_target_count=expected_target_count,
            state=CycleState.REQUESTING_PLC_START,
            started_at=time.time(),
            plc_start_request_id=request_id,
        )

        cmd = PLCStartRequestCmd(
            start_id=start_id, kind=kind,
            workpiece_type=workpiece_type,
            expected_target_count=expected_target_count,
            request_id=request_id,
        )
        s = String()
        s.data = to_json(cmd)
        self.pub_plc_start_req.publish(s)
        self._log("CYCLE",
                  f"start_request → plc_api: cycle_id={cycle_id} "
                  f"start_id={start_id} expected={expected_target_count} "
                  f"req_id={request_id}")

    def _validate_start_request(self, kind: CycleKind, start_id: int,
                                workpiece_type: str,
                                expected_target_count: int) -> Optional[ErrorCode]:
        """PC 사전 검증."""
        if self._cycle is not None:
            return ErrorCode.CYCLE_ALREADY_ACTIVE
        if start_id not in (1, 2, 3, 4):
            return ErrorCode.CYCLE_INVALID_START_ID
        if expected_target_count < 1:
            return ErrorCode.CYCLE_INVALID_START_ID  # 사실상 invalid expected
        if not self._plc_connected:
            return ErrorCode.CYCLE_PLC_NOT_READY
        if self._robot_state and self._robot_state.state == RobotStateEnum.ERROR:
            return ErrorCode.CYCLE_ROBOT_NOT_READY
        return None

    def _on_cycle_actually_starting(self) -> None:
        """PLC cycle_start event 수신 시 호출 — 실제 cycle 진행 시작."""
        if self._cycle is None:
            return
        c = self._cycle

        msg = CycleStartedMsg(
            cycle_id=c.cycle_id, kind=c.kind,
            start_id=c.start_id, workpiece_type=c.workpiece_type,
            expected_target_count=c.expected_target_count,
        )
        s = String()
        s.data = to_json(msg)
        self.pub_cycle_started.publish(s)
        self._log("CYCLE",
                  f"begin cycle_id={c.cycle_id} kind={c.kind.value} "
                  f"start_id={c.start_id} expected={c.expected_target_count} "
                  f"workpiece={c.workpiece_type or 'none'}")

        c.state = CycleState.WAITING_ROBOT_AT_INSPECT
        self._send_goto_inspect(start_id=c.start_id)
        self._tick()

    def _finalize_cycle(self, status: CycleStatus, end_reason: str) -> None:
        if self._cycle is None:
            return
        c = self._cycle
        duration_ms = int((time.time() - c.started_at) * 1000)
        msg = CycleEndedMsg(
            cycle_id=c.cycle_id, kind=c.kind,
            start_id=c.start_id,
            expected_target_count=c.expected_target_count,
            status=status,
            end_reason=end_reason, duration_ms=duration_ms,
            processed_count=c.processed_count,
            nutrunner_ok_count=c.nutrunner_ok_count,
            nutrunner_ng_count=c.nutrunner_ng_count,
            trigger_count=c.trigger_idx,
            inspect_pass=c.inspect_pass,
            errors=c.errors,
        )
        s = String()
        s.data = to_json(msg)
        self.pub_cycle_ended.publish(s)
        self._log("CYCLE",
                  f"end cycle_id={c.cycle_id} status={status.value} "
                  f"reason={end_reason} duration={duration_ms}ms "
                  f"ok={c.nutrunner_ok_count} ng={c.nutrunner_ng_count} "
                  f"triggers={c.trigger_idx}")
        self._cycle = None

    def _abort_cycle(self, reason: str) -> None:
        if self._cycle is None:
            return
        self._send_abort(reason)
        self._finalize_cycle(CycleStatus.ABORTED, reason)

    def _reset(self) -> None:
        if self._cycle is not None:
            self._finalize_cycle(CycleStatus.ABORTED, "reset")
        self._cmd_seq_counter = 0
        self._log("INFO", "control_plane reset")

    # ──────────────────────────────────────────────────────────────
    # FSM tick
    # ──────────────────────────────────────────────────────────────

    def _tick(self) -> None:
        if self._cycle is None:
            return
        c = self._cycle
        rs = self._robot_state
        s = c.state

        # REQUESTING_PLC_START / WAITING_PLC_CYCLE_START 는 event-driven
        if s == CycleState.REQUESTING_PLC_START:
            return
        if s == CycleState.WAITING_PLC_CYCLE_START:
            return

        if s == CycleState.WAITING_ROBOT_AT_INSPECT:
            if rs and rs.state == RobotStateEnum.AT_INSPECT_POSE:
                self._send_capture()
                c.state = CycleState.PROCESSING_VISION
                self._log("FSM",
                          "WAITING_ROBOT_AT_INSPECT → PROCESSING_VISION")

        elif s == CycleState.PROCESSING_VISION:
            pass  # detection 또는 inspect_result 도착 대기

        elif s == CycleState.VERIFY_WAITING_ARRIVAL:
            # ★ Phase 2.4: 검증 위치 도착 대기
            if rs and rs.ack_seq >= c.last_cmd_seq and rs.state in (
                    RobotStateEnum.AT_INSPECT_POSE, RobotStateEnum.AT_TARGET):
                self._send_capture()
                c.state = CycleState.PROCESSING_VISION
                self._log("FSM",
                          "VERIFY_WAITING_ARRIVAL → PROCESSING_VISION")

        elif s == CycleState.SENDING_MOVE_CMD:
            if c.queue:
                self._send_move_to_next_target()
                c.state = CycleState.WAITING_MOVE_ACK
                self._log("FSM", "SENDING_MOVE_CMD → WAITING_MOVE_ACK")
            else:
                # ★ Phase 2.4: queue 비었을 때 단계별 분기
                if c.stage == CycleStage.DISASSEMBLE:
                    if c.target_seq_total >= c.expected_target_count:
                        # 단계 1 완료 → 단계 2 진입
                        self._enter_verify_stage()
                    else:
                        # 다음 trigger (multi-pass)
                        self._log("FSM",
                                  f"queue empty but {c.target_seq_total}/"
                                  f"{c.expected_target_count} → next trigger")
                        self._send_capture()
                        c.state = CycleState.PROCESSING_VISION
                else:
                    # VERIFY: queue 비면 advance (객체 0개)
                    # 그런데 여기 도달 = vision 후 build_queue 가 verify_advance 호출
                    # 했어야 함. fallback:
                    self._verify_advance()

        elif s == CycleState.WAITING_MOVE_ACK:
            if rs and rs.ack_seq >= c.last_cmd_seq:
                self._send_work_command(is_retry=False)
                c.state = CycleState.SENDING_WORK_CMD
                self._log("FSM", "WAITING_MOVE_ACK → SENDING_WORK_CMD")

        elif s == CycleState.SENDING_WORK_CMD:
            c.state = CycleState.WAITING_WORK_DONE
            self._log("FSM", "SENDING_WORK_CMD → WAITING_WORK_DONE")

        elif s == CycleState.WAITING_WORK_DONE:
            # robot 이 작업 끝내고 inspect_pose 복귀 + ack 갱신
            # 그 후 nutrunner event 까지 기다림 (WAITING_NUTRUNNER_RESULT)
            if rs and rs.state == RobotStateEnum.AT_INSPECT_POSE:
                if rs.ack_seq >= c.last_cmd_seq:
                    c.state = CycleState.WAITING_NUTRUNNER_RESULT
                    self._log("FSM",
                              "WAITING_WORK_DONE → WAITING_NUTRUNNER_RESULT")

        elif s == CycleState.WAITING_NUTRUNNER_RESULT:
            # _on_nutrunner_event 에서 OK/NG 처리 후 state 변경
            pass

        elif s == CycleState.REPORTING_INSPECT:
            if c.inspect_pass is True:
                self._send_inspect_report(passed=True)
                self._send_cycle_end()
                c.state = CycleState.ENDING_CYCLE
            else:
                self._send_inspect_report(passed=False)
                if c.queue:
                    c.state = CycleState.SENDING_MOVE_CMD
                else:
                    self._send_cycle_end()
                    c.state = CycleState.ENDING_CYCLE

        elif s == CycleState.ENDING_CYCLE:
            if rs and rs.state in (RobotStateEnum.AT_HOME,
                                   RobotStateEnum.IDLE):
                # Q3: cycle 결과 종합 판단 (PC 단독)
                final_status = self._judge_cycle_result()
                self._finalize_cycle(final_status, "completed")

    def _judge_cycle_result(self) -> CycleStatus:
        """Q3: cycle 성공/실패 판단 — PC control_plane 단독.
        
        정책 (Q3 답변):
          - 모든 target OK → SUCCESS
          - 1개라도 NG → FAILED
          - Inspect cycle: inspect 통과 + 재작업까지 OK 면 SUCCESS
        """
        if self._cycle is None:
            return CycleStatus.FAILED
        c = self._cycle

        # 검사 cycle: inspect_pass 가 핵심
        if c.kind == CycleKind.INSPECT:
            # 검사 자체는 항상 SUCCESS (Pass=1 즉시 종료, Pass=0 면 재작업 후 종료)
            # 재작업 중 nutrunner NG 발생하면 그것도 FAILED
            if c.nutrunner_ng_count > 0:
                return CycleStatus.FAILED
            return CycleStatus.SUCCESS

        # 해체 cycle: 1개라도 nutrunner NG 누적되면 실패
        if c.nutrunner_ng_count > 0:
            return CycleStatus.FAILED
        return CycleStatus.SUCCESS

    # ──────────────────────────────────────────────────────────────
    # Vision → queue
    # ──────────────────────────────────────────────────────────────

    # start_id 별 inspect_pose 좌표 (mock — 실 H/W 통합 시 recipe 에서 가져옴)
    _INSPECT_POSE_BY_START_ID = {
        1: (0.0, 0.0),       # 코너 1 (좌상)
        2: (1000.0, 0.0),    # 코너 2 (우상)
        3: (1000.0, 800.0),  # 코너 3 (우하)
        4: (0.0, 800.0),     # 코너 4 (좌하)
    }

    def _sort_targets_by_nearest_neighbor(
            self, objs, start_x: float, start_y: float):
        """TSP nearest neighbor — robot 의 inspect_pose 부터 가장 가까운 순.
        
        O(N²) greedy. EV 배터리의 3~10개 target 환경에 적합.
        진정한 optimal 은 아니지만 보통 25% 이내.
        """
        if not objs:
            return []
        remaining = list(objs)
        sorted_list = []
        cur_x, cur_y = start_x, start_y
        while remaining:
            nearest = min(
                remaining,
                key=lambda o: (
                    (float(o.get("x", 0.0)) - cur_x) ** 2 +
                    (float(o.get("y", 0.0)) - cur_y) ** 2
                ),
            )
            sorted_list.append(nearest)
            cur_x = float(nearest.get("x", 0.0))
            cur_y = float(nearest.get("y", 0.0))
            remaining.remove(nearest)
        return sorted_list

    def _build_queue_from_detections(self, data: Dict[str, Any]) -> None:
        if self._cycle is None:
            return
        c = self._cycle
        objs = data.get("objects", [])

        # frame 정보 저장
        c.last_frame_path = data.get("frame_path", "")
        c.last_frame_id = int(data.get("frame_id", 0))
        img_w = int(data.get("img_width", 0))
        img_h = int(data.get("img_height", 0))

        # ★ TSP nearest neighbor 정렬
        start_xy = self._INSPECT_POSE_BY_START_ID.get(c.start_id, (0.0, 0.0))
        original_order = [int(o.get("track_id", 0)) for o in objs]
        objs_sorted = self._sort_targets_by_nearest_neighbor(
            objs, start_xy[0], start_xy[1])
        sorted_order = [int(o.get("track_id", 0)) for o in objs_sorted]
        if original_order != sorted_order:
            self._log("VISION",
                      f"TSP reordered: {original_order} → {sorted_order} "
                      f"(start={start_xy})")

        # ★ Phase 2.3: TriggerCapturedMsg 발행 (robot base 좌표 포함)
        try:
            tc_msg = TriggerCapturedMsg(
                cycle_id=c.cycle_id,
                trigger_idx=c.trigger_idx,
                stage=c.stage,                   # ★ Phase 2.4
                captured_at=time.time(),
                frame_path=c.last_frame_path,
                img_width=img_w,
                img_height=img_h,
                detected_count=len(objs),
                tsp_order=sorted_order,
                detections=objs_sorted,
                robot_base_x=c.current_trigger_pose_x,
                robot_base_y=c.current_trigger_pose_y,
                robot_base_z=c.current_trigger_pose_z,
                robot_base_rx=c.current_trigger_pose_rx,
                robot_base_ry=c.current_trigger_pose_ry,
                robot_base_rz=c.current_trigger_pose_rz,
            )
            ts = String()
            ts.data = to_json(tc_msg)
            self.pub_log_trigger.publish(ts)
            self._log("LOG",
                      f"trigger_captured #{c.trigger_idx} "
                      f"stage={c.stage.value} robot_base="
                      f"({c.current_trigger_pose_x:.0f},"
                      f"{c.current_trigger_pose_y:.0f},"
                      f"{c.current_trigger_pose_z:.0f})")
        except Exception as e:
            self._log("WARN", f"trigger_captured publish: {e}")

        c.queue.clear()
        for o in objs_sorted:
            c.queue.append(TargetItem(
                track_id=int(o.get("track_id", 0)),
                class_id=int(o.get("class_id", 0)),
                x_mm=float(o.get("x", 0.0)),
                y_mm=float(o.get("y", 0.0)),
                angle_deg=float(o.get("angle_deg", 0.0)),
                conf=float(o.get("conf", 0.0)),
            ))
        c.queue_total = len(c.queue)
        self._log("VISION",
                  f"queue built: trigger_idx={c.trigger_idx} "
                  f"{len(c.queue)} targets (target_seq_total={c.target_seq_total}/"
                  f"{c.expected_target_count})")

        if c.kind == CycleKind.INSPECT:
            if not c.queue:
                c.inspect_pass = True
            else:
                c.inspect_pass = False
            c.state = CycleState.REPORTING_INSPECT
        else:
            # ★ Phase 2.4 — 두 단계 분기
            if c.stage == CycleStage.DISASSEMBLE:
                # 단계 1: target_seq_total >= expected → 단계 2 로 전환
                # 단, 현재 trigger 의 queue 가 비어있을 때만
                if not c.queue:
                    if c.target_seq_total >= c.expected_target_count:
                        # ★ 단계 2 진입: 검증 시작
                        self._enter_verify_stage()
                    else:
                        # 미달인데 vision 0개 — 일단 검증 단계로 전환
                        # (검증에서 객체 발견되면 추가 처리)
                        self._log("CYCLE",
                                  f"empty trigger before expected "
                                  f"({c.target_seq_total}/{c.expected_target_count})"
                                  f" → entering verify anyway")
                        self._enter_verify_stage()
                else:
                    c.state = CycleState.SENDING_MOVE_CMD
            else:
                # 단계 2 (VERIFY): 객체 0개면 다음 위치, 객체 있으면 추가 해체
                if not c.queue:
                    # ★ 검증 OK — 다음 위치로 (또는 종료)
                    self._verify_advance()
                else:
                    # ★ 객체 발견 — 추가 해체 모드 (queue 의 객체 처리)
                    self._log("CYCLE",
                              f"verify trigger #{c.trigger_idx} "
                              f"found {len(c.queue)} objects → extra disassembly")
                    # 이 위치를 trigger_positions 에 추가 (다음 verify round 대상)
                    c.trigger_positions.append(
                        (c.current_trigger_pose_x, c.current_trigger_pose_y,
                         c.current_trigger_pose_z, c.current_trigger_pose_rx,
                         c.current_trigger_pose_ry, c.current_trigger_pose_rz))
                    c.state = CycleState.SENDING_MOVE_CMD

    # ──────────────────────────────────────────────────────────────
    # Command publishers
    # ──────────────────────────────────────────────────────────────

    def _next_seq(self) -> int:
        self._cmd_seq_counter = (self._cmd_seq_counter + 1) & 0xFFFF
        if self._cmd_seq_counter == 0:
            self._cmd_seq_counter = 1
        return self._cmd_seq_counter

    def _send_capture(self) -> None:
        if self._cycle is not None:
            self._cycle.trigger_idx += 1
            # ★ Trigger 시점 robot pose 캡처
            rp = self._robot_state.pose if self._robot_state else None
            if rp:
                self._cycle.current_trigger_pose_x = rp.x
                self._cycle.current_trigger_pose_y = rp.y
                self._cycle.current_trigger_pose_z = rp.z
                self._cycle.current_trigger_pose_rx = rp.rx
                self._cycle.current_trigger_pose_ry = rp.ry
                self._cycle.current_trigger_pose_rz = rp.rz
                # ★ Phase 2.4: 단계 1 의 trigger 위치들을 기록
                # (단계 2 의 검증 순회에 사용)
                if self._cycle.stage == CycleStage.DISASSEMBLE:
                    self._cycle.trigger_positions.append(
                        (rp.x, rp.y, rp.z, rp.rx, rp.ry, rp.rz))
        seq = self._next_seq()
        cmd = CaptureCmd(seq=seq, reason="inspect_pose_reached")
        s = String()
        s.data = to_json(cmd)
        self.pub_cmd_capture.publish(s)
        ti = self._cycle.trigger_idx if self._cycle else 0
        stage = self._cycle.stage.value if self._cycle else "?"
        if self._cycle and self._robot_state:
            rp = self._robot_state.pose
            self._log("CMD",
                      f"capture seq={seq} stage={stage} trigger_idx={ti} "
                      f"robot_base=({rp.x:.0f},{rp.y:.0f},{rp.z:.0f})")
        else:
            self._log("CMD",
                      f"capture seq={seq} stage={stage} trigger_idx={ti}")

    def _send_move_to_next_target(self) -> None:
        if self._cycle is None or not self._cycle.queue:
            return
        c = self._cycle
        target = c.queue.pop(0)
        c.current_target_track_id = target.track_id  # ★ 현재 작업 target 추적
        seq = self._next_seq()
        cmd = MoveToTargetCmd(
            seq=seq, x_mm=target.x_mm, y_mm=target.y_mm,
            angle_deg=target.angle_deg, target_class=target.class_id,
            target_id=target.track_id,
            queue_remaining=len(c.queue), queue_total=c.queue_total,
        )
        s = String()
        s.data = to_json(cmd)
        self.pub_cmd_move.publish(s)
        c.last_cmd_seq = seq
        c.last_cmd_kind = CommandKind.MOVE_TO_TARGET
        self._log("CMD", f"move seq={seq} target_id={target.track_id}")

    def _send_work_command(self, is_retry: bool = False) -> None:
        if self._cycle is None:
            return
        c = self._cycle
        # ★ Target 시점 robot pose 캡처 (AT_TARGET 도착 후 work 시작 직전)
        rp = self._robot_state.pose if self._robot_state else None
        if rp and not is_retry:
            # Retry 시엔 같은 target 좌표라 첫 시도 pose 유지
            c.current_target_pose_x = rp.x
            c.current_target_pose_y = rp.y
            c.current_target_pose_z = rp.z
            c.current_target_pose_rx = rp.rx
            c.current_target_pose_ry = rp.ry
            c.current_target_pose_rz = rp.rz
            c.current_target_started_at = time.time()
        seq = self._next_seq()
        cmd = WorkAtTargetCmd(
            seq=seq, work_type=c.kind.value,
            target_id=c.current_target_track_id,  # TSP 적용된 실제 track_id
            is_retry=is_retry,
        )
        s = String()
        s.data = to_json(cmd)
        self.pub_cmd_work.publish(s)
        c.last_cmd_seq = seq
        c.last_cmd_kind = CommandKind.WORK_AT_TARGET
        if rp:
            self._log("CMD",
                      f"work seq={seq} target_id={c.current_target_track_id} "
                      f"retry={is_retry} robot_base="
                      f"({rp.x:.0f},{rp.y:.0f},{rp.z:.0f})")
        else:
            self._log("CMD",
                      f"work seq={seq} target_id={c.current_target_track_id} "
                      f"retry={is_retry}")

    def _send_inspect_report(self, passed: bool) -> None:
        if self._cycle is None:
            return
        c = self._cycle
        seq = self._next_seq()
        cmd_kind = (CommandKind.REPORT_INSPECT_PASS
                    if passed else CommandKind.REPORT_INSPECT_FAIL)
        cmd = ReportInspectCmd(
            seq=seq, cmd=cmd_kind, detected_count=len(c.queue),
        )
        s = String()
        s.data = to_json(cmd)
        if passed:
            self.pub_cmd_inspect_pass.publish(s)
        else:
            self.pub_cmd_inspect_fail.publish(s)
        c.last_cmd_seq = seq
        self._log("CMD", f"inspect_report passed={passed} seq={seq}")

    def _send_cycle_end(self) -> None:
        if self._cycle is None:
            return
        c = self._cycle
        seq = self._next_seq()
        # Q3 답변: 1개라도 NG면 cycle 자체 NG
        is_ok = (c.nutrunner_ng_count == 0)
        cmd_kind = (CommandKind.CYCLE_END_OK if is_ok
                    else CommandKind.CYCLE_END_NG)
        reason = "queue_completed" if is_ok else "nutrunner_ng_present"
        cmd = CycleEndCmd(
            seq=seq, cmd=cmd_kind, reason=reason,
            start_id=c.start_id,
            nutrunner_ng_count=c.nutrunner_ng_count,
        )
        s = String()
        s.data = to_json(cmd)
        self.pub_cmd_cycle_end.publish(s)
        c.last_cmd_seq = seq
        self._log("CMD",
                  f"cycle_end {cmd_kind.value} reason={reason} "
                  f"ng_count={c.nutrunner_ng_count} seq={seq}")

    def _send_abort(self, reason: str) -> None:
        seq = self._next_seq()
        cmd = AbortCmd(seq=seq, reason=reason)
        s = String()
        s.data = to_json(cmd)
        self.pub_cmd_abort.publish(s)
        self._log("CMD", f"abort reason={reason} seq={seq}")

    def _send_goto_home(self) -> None:
        seq = self._next_seq()
        cmd = GotoHomeCmd(seq=seq)
        s = String()
        s.data = to_json(cmd)
        self.pub_cmd_home.publish(s)
        self._log("CMD", f"goto_home seq={seq}")

    def _send_goto_inspect(self, start_id: int = 1) -> None:
        seq = self._next_seq()
        cmd = GotoInspectPoseCmd(seq=seq, start_id=start_id)
        s = String()
        s.data = to_json(cmd)
        self.pub_cmd_inspect_pose.publish(s)
        self._log("CMD", f"goto_inspect_pose seq={seq} start_id={start_id}")

    # ──────────────────────────────────────────────────────────────
    # Periodic
    # ──────────────────────────────────────────────────────────────

    def _snapshot_tick(self) -> None:
        if self._cycle is None:
            snap = CycleSnapshotMsg(state_name=CycleState.IDLE.value)
        else:
            c = self._cycle
            snap = CycleSnapshotMsg(
                cycle_id=c.cycle_id, kind=c.kind,
                start_id=c.start_id, workpiece_type=c.workpiece_type,
                expected_target_count=c.expected_target_count,
                trigger_idx=c.trigger_idx,
                target_seq_total=c.target_seq_total,
                status=CycleStatus.RUNNING,
                state_name=c.state.value,
                queue_remaining=len(c.queue),
                queue_total=c.queue_total,
                processed_count=c.processed_count,
                nutrunner_ok_count=c.nutrunner_ok_count,
                nutrunner_ng_count=c.nutrunner_ng_count,
                last_cmd_seq=c.last_cmd_seq,
                last_ack_seen=c.last_ack_seen,
                inspect_pass=c.inspect_pass,
                error_message=c.error_message,
            )
        s = String()
        s.data = to_json(snap)
        self.pub_cycle_snap.publish(s)

    def _publish_health_tick(self) -> None:
        h = HealthMsg(
            node="control_plane", alive=True, errors=0,
            info={"cycle_active": self._cycle is not None,
                  "cycle_state": (self._cycle.state.value
                                  if self._cycle else "idle"),
                  "plc_connected": self._plc_connected},
        )
        s = String()
        s.data = to_json(h)
        self.pub_health.publish(s)

    def _watchdog_tick(self) -> None:
        # TODO: state별 timeout
        pass

    # ──────────────────────────────────────────────────────────────
    # Logging / Errors
    # ──────────────────────────────────────────────────────────────

    def _log(self, category: str, message: str) -> None:
        self.get_logger().info(f"[{category}] {message}")
        try:
            level = LogLevel.WARN if category in ("WARN", "WARNING") else (
                LogLevel.ERROR if category in ("ERROR", "ERR") else LogLevel.INFO
            )
            log = LogMsg(level=level, category=category, message=message,
                         source_node="control_plane")
            s = String()
            s.data = to_json(log)
            self.pub_log.publish(s)
        except Exception:
            pass

    def _publish_error(self, code: ErrorCode, source: ErrorSource,
                       severity: ErrorSeverity, message: str = "",
                       target_id: Optional[int] = None) -> None:
        cycle_id = self._cycle.cycle_id if self._cycle else None
        err = ErrorMsg(
            code=code, source=source, severity=severity,
            message=message, target_id=target_id, cycle_id=cycle_id,
        )
        s = String()
        s.data = to_json(err)
        self.pub_error.publish(s)
        self._log("ERROR", f"{code.value} severity={severity.value} {message}")
        if self._cycle is not None:
            self._cycle.errors.append(code.value)

    def _publish_target_attempt(self, evt: NutrunnerEventMsg,
                                 judgment: str, is_retry: bool) -> None:
        """Phase 2.3: target 작업 1회 시도를 logger 에 기록."""
        if self._cycle is None:
            return
        c = self._cycle
        attempt = TargetAttemptMsg(
            cycle_id=c.cycle_id,
            trigger_idx=c.trigger_idx,
            stage=c.stage,                # ★ Phase 2.4
            target_seq=c.target_seq_total + (0 if judgment == "OK" or is_retry
                                             else 1),
            track_id=evt.target_id,
            x_mm=0.0, y_mm=0.0,
            angle_deg=evt.angle_deg,
            class_id=0, conf=0.0,
            is_retry=is_retry,
            judgment=judgment,
            torque_nm=evt.torque_nm,
            nutrunner_angle_deg=evt.angle_deg,
            error_code="" if judgment == "OK" else
                       ErrorCode.PLC_NUTRUNNER_TORQUE_LOW.value,
            started_at=c.current_target_started_at,
            ended_at=time.time(),
            robot_base_x=c.current_target_pose_x,
            robot_base_y=c.current_target_pose_y,
            robot_base_z=c.current_target_pose_z,
            robot_base_rx=c.current_target_pose_rx,
            robot_base_ry=c.current_target_pose_ry,
            robot_base_rz=c.current_target_pose_rz,
        )
        s = String()
        s.data = to_json(attempt)
        self.pub_log_target_attempt.publish(s)

    # ──────────────────────────────────────────────────────────────
    # Phase 2.4 — Verify stage helpers
    # ──────────────────────────────────────────────────────────────

    def _enter_verify_stage(self) -> None:
        """단계 2 진입 — inspect_pose 부터 모든 trigger 위치 순회.
        
        검증 순서: inspect_pose 를 trigger_positions[0] 으로 두고 그 다음
        실제 단계 1 trigger 위치들. 이미 trigger_positions[0] 에 inspect_pose
        가 있으므로 verify_position_idx 0 부터 시작.
        """
        if self._cycle is None:
            return
        c = self._cycle
        c.stage = CycleStage.VERIFY
        c.verify_position_idx = 0
        c.verify_round += 1
        self._log("CYCLE",
                  f"=== entering VERIFY stage (round {c.verify_round}, "
                  f"{len(c.trigger_positions)} positions to check) ===")
        # 첫 검증 위치로 이동
        self._goto_verify_position()

    def _goto_verify_position(self) -> None:
        """현재 verify_position_idx 가 가리키는 위치로 robot 이동."""
        if self._cycle is None:
            return
        c = self._cycle
        if c.verify_position_idx >= len(c.trigger_positions):
            # 모든 위치 검증 완료
            self._log("CYCLE",
                      f"verify all positions complete (round {c.verify_round}) "
                      f"→ ending cycle SUCCESS")
            self._send_cycle_end()
            c.state = CycleState.ENDING_CYCLE
            return

        pose = c.trigger_positions[c.verify_position_idx]
        seq = self._next_seq()
        # 첫 위치 (idx=0) 는 inspect_pose 좌표라고 가정 → goto_inspect_pose 명령
        # 나머지 위치는 기록된 좌표로 직접 이동 (move_to_target 처럼)
        if c.verify_position_idx == 0:
            cmd = GotoInspectPoseCmd(seq=seq, start_id=c.start_id)
            s = String()
            s.data = to_json(cmd)
            self.pub_cmd_inspect_pose.publish(s)
        else:
            # 검증을 위한 임의 위치 이동 — MoveToTargetCmd 재사용
            cmd = MoveToTargetCmd(
                seq=seq, x_mm=pose[0], y_mm=pose[1],
                angle_deg=pose[5], target_class=0,
                target_id=0,
                queue_remaining=0, queue_total=0,
            )
            s = String()
            s.data = to_json(cmd)
            self.pub_cmd_move.publish(s)
        c.last_cmd_seq = seq
        c.last_cmd_kind = (CommandKind.GOTO_INSPECT_POSE
                           if c.verify_position_idx == 0
                           else CommandKind.MOVE_TO_TARGET)
        c.state = CycleState.VERIFY_WAITING_ARRIVAL
        self._log("CMD",
                  f"verify goto pos[{c.verify_position_idx}]="
                  f"({pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}) seq={seq}")

    def _verify_advance(self) -> None:
        """검증에서 객체 0개 — 다음 위치로 진행 (또는 종료)."""
        if self._cycle is None:
            return
        c = self._cycle
        c.verify_position_idx += 1
        self._log("CYCLE",
                  f"verify pos[{c.verify_position_idx-1}] OK (0 obj) "
                  f"→ next ({c.verify_position_idx}/"
                  f"{len(c.trigger_positions)})")
        self._goto_verify_position()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlPlane()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
