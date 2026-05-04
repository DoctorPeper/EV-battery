# -*- coding: utf-8 -*-
"""모든 ROS topic 메시지의 schema 정의 (Pydantic v2).

Phase 2.0:
  - start_id 도입 (1~4)
  - ErrorCode enum
  - Recipe (workpiece_type)
  - Nutrunner NG retry
  - PLC cycle_start event / start_request command
"""
from __future__ import annotations

import time
from enum import Enum
from typing import List, Optional, Literal, Dict, Any

from pydantic import BaseModel, Field, ConfigDict


_SCHEMA_VERSION = "2.0.0"


def _now() -> float:
    return time.time()


class _Base(BaseModel):
    model_config = ConfigDict(extra="forbid")
    schema_version: str = Field(default=_SCHEMA_VERSION)
    ts_unix: float = Field(default_factory=_now)


# ──────────────────────────────────────────────────────────────────────
# Enums
# ──────────────────────────────────────────────────────────────────────

class RobotStateEnum(str, Enum):
    BOOT = "BOOT"
    IDLE = "IDLE"
    AT_HOME = "AT_HOME"
    AT_INSPECT_POSE = "AT_INSPECT_POSE"
    MOVING_TO_TARGET = "MOVING_TO_TARGET"
    AT_TARGET = "AT_TARGET"
    WORKING = "WORKING"
    RETURNING = "RETURNING"
    WAITING_PLC = "WAITING_PLC"
    REPORTING_PLC = "REPORTING_PLC"
    ERROR = "ERROR"


class CommandKind(str, Enum):
    NOP = "NOP"
    MOVE_TO_TARGET = "MOVE_TO_TARGET"
    WORK_AT_TARGET = "WORK_AT_TARGET"
    REPORT_INSPECT_PASS = "REPORT_INSPECT_PASS"
    REPORT_INSPECT_FAIL = "REPORT_INSPECT_FAIL"
    CYCLE_END_OK = "CYCLE_END_OK"
    CYCLE_END_NG = "CYCLE_END_NG"
    ABORT = "ABORT"
    GOTO_HOME = "GOTO_HOME"
    GOTO_INSPECT_POSE = "GOTO_INSPECT_POSE"


class CycleKind(str, Enum):
    DISASSEMBLE = "disassemble"
    INSPECT = "inspect"


class CycleStatus(str, Enum):
    RUNNING = "running"
    SUCCESS = "success"
    FAILED = "failed"
    ABORTED = "aborted"


class CycleStage(str, Enum):
    """★ Phase 2.4: cycle 내부 단계 — 해체 vs 검증."""
    DISASSEMBLE = "disassemble"   # 단계 1: target 해체
    VERIFY = "verify"             # 단계 2: trigger 위치 순회 검증


class LogLevel(str, Enum):
    DEBUG = "DEBUG"
    INFO = "INFO"
    WARN = "WARN"
    ERROR = "ERROR"


class ErrorSource(str, Enum):
    PLC = "plc"
    ROBOT = "robot"
    VISION = "vision"
    CYCLE = "cycle"
    SYSTEM = "system"


class ErrorSeverity(str, Enum):
    INFO = "info"
    WARN = "warn"
    RECOVERABLE = "recoverable"
    FATAL = "fatal"


class ErrorCode(str, Enum):
    PLC_NUTRUNNER_TORQUE_LOW   = "PLC_NUTRUNNER_TORQUE_LOW"
    PLC_NUTRUNNER_TORQUE_HIGH  = "PLC_NUTRUNNER_TORQUE_HIGH"
    PLC_NUTRUNNER_ANGLE_FAIL   = "PLC_NUTRUNNER_ANGLE_FAIL"
    PLC_NUTRUNNER_TIMEOUT      = "PLC_NUTRUNNER_TIMEOUT"
    PLC_GRIPPER_NO_OBJECT      = "PLC_GRIPPER_NO_OBJECT"
    PLC_GRIPPER_FAULT          = "PLC_GRIPPER_FAULT"
    PLC_SAFETY_TRIGGERED       = "PLC_SAFETY_TRIGGERED"
    PLC_DOOR_OPEN              = "PLC_DOOR_OPEN"
    PLC_E_STOP                 = "PLC_E_STOP"
    PLC_COMMUNICATION_LOST     = "PLC_COMMUNICATION_LOST"
    PLC_START_REJECTED         = "PLC_START_REJECTED"

    ROBOT_COLLISION            = "ROBOT_COLLISION"
    ROBOT_OUT_OF_RANGE         = "ROBOT_OUT_OF_RANGE"
    ROBOT_SERVO_FAULT          = "ROBOT_SERVO_FAULT"
    ROBOT_HOMING_FAILED        = "ROBOT_HOMING_FAILED"
    ROBOT_COMMUNICATION_LOST   = "ROBOT_COMMUNICATION_LOST"

    VISION_NO_DETECTION        = "VISION_NO_DETECTION"
    VISION_LOW_CONFIDENCE      = "VISION_LOW_CONFIDENCE"
    VISION_INFERENCE_FAILED    = "VISION_INFERENCE_FAILED"

    CYCLE_TIMEOUT              = "CYCLE_TIMEOUT"
    CYCLE_COMMAND_ACK_TIMEOUT  = "CYCLE_COMMAND_ACK_TIMEOUT"
    CYCLE_INVALID_START_ID     = "CYCLE_INVALID_START_ID"
    CYCLE_ALREADY_ACTIVE       = "CYCLE_ALREADY_ACTIVE"
    CYCLE_ROBOT_NOT_READY      = "CYCLE_ROBOT_NOT_READY"
    CYCLE_PLC_NOT_READY        = "CYCLE_PLC_NOT_READY"


# ──────────────────────────────────────────────────────────────────────
# Robot
# ──────────────────────────────────────────────────────────────────────

class Pose(_Base):
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    rz: float = 0.0


class RobotStateMsg(_Base):
    state: RobotStateEnum = RobotStateEnum.BOOT
    ack_seq: int = 0
    error_code: int = 0
    pose: Pose = Field(default_factory=Pose)
    cycle_active: bool = False
    at_home: bool = False
    moving: bool = False
    processed_count: int = 0
    last_result: str = ""
    raw_do_words: Optional[List[int]] = None
    connected: bool = True
    last_poll_ms: float = 0.0


class RobotCmdBase(_Base):
    seq: int
    cmd: CommandKind


class MoveToTargetCmd(RobotCmdBase):
    cmd: Literal[CommandKind.MOVE_TO_TARGET] = CommandKind.MOVE_TO_TARGET
    x_mm: float
    y_mm: float
    angle_deg: float = 0.0
    target_class: int = 0
    target_id: int = 0
    queue_remaining: int = 0
    queue_total: int = 0


class WorkAtTargetCmd(RobotCmdBase):
    cmd: Literal[CommandKind.WORK_AT_TARGET] = CommandKind.WORK_AT_TARGET
    work_type: str = ""
    target_id: int = 0
    is_retry: bool = False


class ReportInspectCmd(RobotCmdBase):
    cmd: Literal[CommandKind.REPORT_INSPECT_PASS,
                 CommandKind.REPORT_INSPECT_FAIL]
    detected_count: int = 0


class CycleEndCmd(RobotCmdBase):
    cmd: Literal[CommandKind.CYCLE_END_OK, CommandKind.CYCLE_END_NG]
    reason: str = ""
    start_id: int = 1
    nutrunner_ng_count: int = 0


class AbortCmd(RobotCmdBase):
    cmd: Literal[CommandKind.ABORT] = CommandKind.ABORT
    reason: str = ""


class GotoHomeCmd(RobotCmdBase):
    cmd: Literal[CommandKind.GOTO_HOME] = CommandKind.GOTO_HOME


class GotoInspectPoseCmd(RobotCmdBase):
    cmd: Literal[CommandKind.GOTO_INSPECT_POSE] = CommandKind.GOTO_INSPECT_POSE
    start_id: int = 1


# ──────────────────────────────────────────────────────────────────────
# PLC
# ──────────────────────────────────────────────────────────────────────

class GripperStateMsg(_Base):
    is_closed: bool = False
    object_detected: bool = False
    error_code: int = 0


class NutrunnerStateMsg(_Base):
    is_running: bool = False
    current_torque: float = 0.0
    current_angle: float = 0.0
    final_torque: float = 0.0
    final_angle: float = 0.0
    judgment: str = "NONE"
    cycle_count: int = 0
    error_code: int = 0


class NutrunnerEventMsg(_Base):
    event: Literal["fastening_started", "fastening_completed"]
    torque_nm: float = 0.0
    angle_deg: float = 0.0
    judgment: str = "NONE"
    cycle_count: int = 0
    target_id: int = 0


class PLCConnectionMsg(_Base):
    connected: bool = False
    mode: Literal["live", "mock"] = "mock"
    stale: bool = False
    last_ok_ts: float = 0.0
    errors: int = 0
    host: str = ""
    port: int = 0


# ★ Phase 2.0 — PLC cycle 시작 event/cmd
class PLCCycleStartEvent(_Base):
    """PLC 가 cycle_start 비트 rising 시점에 plc_api 가 publish."""
    start_id: int = 1
    kind: CycleKind = CycleKind.DISASSEMBLE
    workpiece_type: str = ""
    expected_target_count: int = 0       # ★ Phase 2.3
    matching_request_id: str = ""


class PLCCycleAbortEvent(_Base):
    reason: str = ""


class PLCStartRequestCmd(_Base):
    """control_plane → plc_api: PLC 에 start request write 명령."""
    start_id: int = 1
    kind: CycleKind = CycleKind.DISASSEMBLE
    workpiece_type: str = ""
    expected_target_count: int = 0       # ★ Phase 2.3
    request_id: str = ""


class PLCStartRequestAcked(_Base):
    """plc_api → control_plane: PLC write 결과 응답."""
    request_id: str = ""
    success: bool = False
    error: str = ""


# ★ Phase 2.2 — Mock 정교화용 메시지

class WorkCompletedNotice(_Base):
    """robot_api 가 work 완료 시 plc_api 에게 알림 (mock 전용)."""
    target_id: int = 0
    work_type: str = ""
    is_retry: bool = False


class TestInjectErrorCmd(_Base):
    source: ErrorSource
    code: ErrorCode
    severity: ErrorSeverity = ErrorSeverity.WARN
    message: str = ""
    delay_ms: int = 0


class TestConfigureMockCmd(_Base):
    ng_target_ids: List[int] = Field(default_factory=list)
    ng_judgment: str = "NG_TORQUE_LOW"
    ng_after_retry_judgment: str = "OK"


# ★ Phase 2.3 — Cycle log 메시지

class TriggerCapturedMsg(_Base):
    """1번의 vision capture 결과 — control_plane → logger_node."""
    cycle_id: str
    trigger_idx: int                     # cycle 내 trigger 순번 (1부터)
    stage: CycleStage = CycleStage.DISASSEMBLE   # ★ Phase 2.4
    captured_at: float                   # unix timestamp
    frame_path: str = ""
    img_width: int = 0
    img_height: int = 0
    detected_count: int = 0
    tsp_order: List[int] = Field(default_factory=list)   # track_id 순서
    detections: List[Dict[str, Any]] = Field(default_factory=list)
    # ★ Robot base 좌표 (trigger 시점)
    robot_base_x: float = 0.0
    robot_base_y: float = 0.0
    robot_base_z: float = 0.0
    robot_base_rx: float = 0.0
    robot_base_ry: float = 0.0
    robot_base_rz: float = 0.0


class TargetAttemptMsg(_Base):
    """1번의 robot work 시도 — control_plane → logger_node."""
    cycle_id: str
    trigger_idx: int
    stage: CycleStage = CycleStage.DISASSEMBLE   # ★ Phase 2.4
    target_seq: int                      # cycle 내 누적 (1부터)
    track_id: int = 0
    x_mm: float = 0.0
    y_mm: float = 0.0
    angle_deg: float = 0.0
    class_id: int = 0
    conf: float = 0.0
    is_retry: bool = False
    judgment: str = ""                   # OK / NG_TORQUE_LOW / ...
    torque_nm: float = 0.0
    nutrunner_angle_deg: float = 0.0
    error_code: str = ""
    started_at: float = 0.0
    ended_at: float = 0.0
    # ★ Robot base 좌표 (target 작업 시점)
    robot_base_x: float = 0.0
    robot_base_y: float = 0.0
    robot_base_z: float = 0.0
    robot_base_rx: float = 0.0
    robot_base_ry: float = 0.0
    robot_base_rz: float = 0.0


# ──────────────────────────────────────────────────────────────────────
# Camera / Vision
# ──────────────────────────────────────────────────────────────────────

class CameraStateMsg(_Base):
    ready: bool = False
    last_frame_path: str = ""
    last_frame_id: int = 0


class CaptureCmd(_Base):
    seq: int
    reason: str = ""


class DetectedObject(_Base):
    track_id: int = 0
    class_id: int = 0
    conf: float = 0.0
    x: float = 0.0
    y: float = 0.0
    w: float = 0.0
    h: float = 0.0
    angle_deg: float = 0.0


class DetectionsMsg(_Base):
    frame_id: int = 0
    frame_path: str = ""
    img_width: int = 0
    img_height: int = 0
    objects: List[DetectedObject] = Field(default_factory=list)


class InspectResultMsg(_Base):
    pass_bit: int = 0
    raw_count: int = 0
    remaining_count: int = 0
    conf_threshold: float = 0.0
    frame_path: str = ""


# ──────────────────────────────────────────────────────────────────────
# Cycle
# ──────────────────────────────────────────────────────────────────────

class CycleStartedMsg(_Base):
    cycle_id: str
    kind: CycleKind
    start_id: int = 1
    workpiece_type: str = ""
    expected_target_count: int = 0       # ★ Phase 2.3


class CycleEndedMsg(_Base):
    cycle_id: str
    kind: CycleKind
    start_id: int = 1
    expected_target_count: int = 0       # ★ Phase 2.3
    status: CycleStatus
    end_reason: str = ""
    duration_ms: int = 0
    processed_count: int = 0
    nutrunner_ok_count: int = 0
    nutrunner_ng_count: int = 0
    trigger_count: int = 0               # ★ Phase 2.3
    inspect_pass: Optional[bool] = None
    errors: List[str] = Field(default_factory=list)


class CycleSnapshotMsg(_Base):
    cycle_id: Optional[str] = None
    kind: Optional[CycleKind] = None
    start_id: Optional[int] = None
    workpiece_type: str = ""
    expected_target_count: int = 0       # ★ Phase 2.3
    trigger_idx: int = 0                 # ★ Phase 2.3
    target_seq_total: int = 0            # ★ Phase 2.3
    status: Optional[CycleStatus] = None
    state_name: str = "idle"
    queue_remaining: int = 0
    queue_total: int = 0
    processed_count: int = 0
    nutrunner_ok_count: int = 0
    nutrunner_ng_count: int = 0
    last_cmd_seq: int = 0
    last_ack_seen: int = 0
    inspect_pass: Optional[bool] = None
    error_message: str = ""


# ──────────────────────────────────────────────────────────────────────
# Errors / Recipe
# ──────────────────────────────────────────────────────────────────────

class ErrorMsg(_Base):
    code: ErrorCode
    source: ErrorSource
    severity: ErrorSeverity
    message: str = ""
    target_id: Optional[int] = None
    cycle_id: Optional[str] = None
    extra: dict = Field(default_factory=dict)


class RecipeMsg(_Base):
    workpiece_type: str
    description: str = ""
    default_start_id: int = 1
    nutrunner_target_torque: float = 0.0
    nutrunner_tolerance: float = 0.0
    expected_target_count: int = 0
    notes: str = ""


# ──────────────────────────────────────────────────────────────────────
# System / UI
# ──────────────────────────────────────────────────────────────────────

class LogMsg(_Base):
    level: LogLevel = LogLevel.INFO
    category: str = ""
    message: str = ""
    source_node: str = ""


class HealthMsg(_Base):
    node: str
    alive: bool = True
    errors: int = 0
    info: dict = Field(default_factory=dict)


class UICommandMsg(_Base):
    action: Literal[
        "start", "stop", "reset", "abort", "goto_home",
        "goto_inspect_pose", "test_target",
    ]
    payload: dict = Field(default_factory=dict)
    request_id: str = ""
    source: str = "api_server"


# ──────────────────────────────────────────────────────────────────────
# Helpers
# ──────────────────────────────────────────────────────────────────────

def to_json(model: BaseModel) -> str:
    return model.model_dump_json()


def from_json(model_cls, raw: str):
    return model_cls.model_validate_json(raw)


# ──────────────────────────────────────────────────────────────────────
# Topic 이름 상수
# ──────────────────────────────────────────────────────────────────────

class Topics:
    # Robot driver
    STATE_ROBOT             = "/state/robot"
    CMD_ROBOT_MOVE          = "/cmd/robot/move_to_target"
    CMD_ROBOT_WORK          = "/cmd/robot/work_at_target"
    CMD_ROBOT_INSPECT_PASS  = "/cmd/robot/report_inspect_pass"
    CMD_ROBOT_INSPECT_FAIL  = "/cmd/robot/report_inspect_fail"
    CMD_ROBOT_CYCLE_END     = "/cmd/robot/cycle_end"
    CMD_ROBOT_ABORT         = "/cmd/robot/abort"
    CMD_ROBOT_GOTO_HOME     = "/cmd/robot/goto_home"
    CMD_ROBOT_GOTO_INSPECT  = "/cmd/robot/goto_inspect_pose"

    # PLC driver
    STATE_GRIPPER           = "/state/plc/gripper"
    STATE_NUTRUNNER         = "/state/plc/nutrunner"
    EVENT_NUTRUNNER         = "/event/plc/nutrunner"
    PLC_CONNECTION          = "/state/plc/connection"

    EVENT_PLC_CYCLE_START   = "/event/plc/cycle_start"
    EVENT_PLC_CYCLE_ABORT   = "/event/plc/cycle_abort"
    CMD_PLC_START_REQUEST   = "/cmd/plc/start_request"
    EVENT_PLC_START_ACKED   = "/event/plc/start_request_acked"

    # Camera
    STATE_CAMERA            = "/state/camera"
    CMD_CAPTURE             = "/cmd/camera/capture"

    # Vision
    VISION_DETECTIONS       = "/vision/detections"
    VISION_INSPECT_RESULT   = "/vision/inspect_result"

    # Cycle
    CYCLE_STARTED           = "/cycle/started"
    CYCLE_ENDED             = "/cycle/ended"
    CYCLE_SNAPSHOT          = "/cycle/snapshot"

    # System
    SYSTEM_LOG              = "/system/log"
    SYSTEM_HEALTH           = "/system/health"
    EVENT_ERROR             = "/event/error"

    # ★ Phase 2.2: Mock 전용
    NOTICE_WORK_COMPLETED   = "/notice/work_completed"        # robot_api → plc_api
    CMD_TEST_INJECT_ERROR   = "/cmd/test/inject_error"        # api_server → 모든 노드
    CMD_TEST_CONFIGURE_MOCK = "/cmd/test/configure_mock"      # api_server → plc_api

    # ★ Phase 2.3: Cycle log
    LOG_TRIGGER_CAPTURED    = "/log/trigger_captured"         # control_plane → logger_node
    LOG_TARGET_ATTEMPT      = "/log/target_attempt"           # control_plane → logger_node

    # UI
    UI_COMMAND              = "/ui/command"
