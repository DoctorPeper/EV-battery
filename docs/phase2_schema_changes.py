# 기존 schemas.py 에 추가하거나, 이 내용을 schemas.py 에 직접 통합

# ──────────────────────────────────────────────────────────────────────
# Phase 2.0 추가: start_id, ErrorCode, recipe, NG retry 정책
# ──────────────────────────────────────────────────────────────────────

# 추가할 enum / dataclass
class ErrorSource(str, Enum):
    PLC = "plc"
    ROBOT = "robot"
    VISION = "vision"
    CYCLE = "cycle"
    SYSTEM = "system"


class ErrorSeverity(str, Enum):
    """심각도 — cycle 진행에 미치는 영향."""
    INFO = "info"           # 로그만, cycle 계속
    WARN = "warn"           # 기록, cycle 계속
    RECOVERABLE = "recoverable"  # 재시도 가능
    FATAL = "fatal"         # cycle 즉시 중단


class ErrorCode(str, Enum):
    # PLC 출처
    PLC_NUTRUNNER_TORQUE_LOW    = "PLC_NUTRUNNER_TORQUE_LOW"
    PLC_NUTRUNNER_TORQUE_HIGH   = "PLC_NUTRUNNER_TORQUE_HIGH"
    PLC_NUTRUNNER_ANGLE_FAIL    = "PLC_NUTRUNNER_ANGLE_FAIL"
    PLC_NUTRUNNER_TIMEOUT       = "PLC_NUTRUNNER_TIMEOUT"
    PLC_GRIPPER_NO_OBJECT       = "PLC_GRIPPER_NO_OBJECT"
    PLC_GRIPPER_FAULT           = "PLC_GRIPPER_FAULT"
    PLC_SAFETY_TRIGGERED        = "PLC_SAFETY_TRIGGERED"
    PLC_DOOR_OPEN               = "PLC_DOOR_OPEN"
    PLC_E_STOP                  = "PLC_E_STOP"
    PLC_COMMUNICATION_LOST      = "PLC_COMMUNICATION_LOST"

    # Robot 출처
    ROBOT_COLLISION             = "ROBOT_COLLISION"
    ROBOT_OUT_OF_RANGE          = "ROBOT_OUT_OF_RANGE"
    ROBOT_SERVO_FAULT           = "ROBOT_SERVO_FAULT"
    ROBOT_HOMING_FAILED         = "ROBOT_HOMING_FAILED"
    ROBOT_COMMUNICATION_LOST    = "ROBOT_COMMUNICATION_LOST"

    # Vision 출처
    VISION_NO_DETECTION         = "VISION_NO_DETECTION"
    VISION_LOW_CONFIDENCE       = "VISION_LOW_CONFIDENCE"
    VISION_INFERENCE_FAILED     = "VISION_INFERENCE_FAILED"

    # PC/Cycle 출처
    CYCLE_TIMEOUT               = "CYCLE_TIMEOUT"
    CYCLE_COMMAND_ACK_TIMEOUT   = "CYCLE_COMMAND_ACK_TIMEOUT"
    CYCLE_INVALID_START_ID      = "CYCLE_INVALID_START_ID"


class ErrorMsg(_Base):
    code: ErrorCode
    source: ErrorSource
    severity: ErrorSeverity
    message: str = ""
    target_id: Optional[int] = None        # 어느 target 에서 발생
    cycle_id: Optional[str] = None
    extra: dict = Field(default_factory=dict)


# Recipe (공작물 종류별 파라미터)
class RecipeMsg(_Base):
    workpiece_type: str
    description: str = ""
    default_start_id: int = 1
    nutrunner_target_torque: float = 0.0
    nutrunner_tolerance: float = 0.0
    expected_target_count: int = 0
    notes: str = ""


# Start position 정의
class StartPosition(int, Enum):
    """EV 폐배터리의 4개 코너에서 시작 가능."""
    POS_1 = 1
    POS_2 = 2
    POS_3 = 3
    POS_4 = 4


# 수정될 메시지들 ────────────────────────────────────────────────────

class CycleStartedMsg(_Base):
    cycle_id: str
    kind: CycleKind
    start_id: int = 1                              # ★ 추가
    workpiece_type: str = ""                       # ★ 추가


class CycleEndedMsg(_Base):
    cycle_id: str
    kind: CycleKind
    start_id: int = 1                              # ★ 추가
    status: CycleStatus
    end_reason: str = ""
    duration_ms: int = 0
    processed_count: int = 0
    nutrunner_ok_count: int = 0                    # ★ 추가
    nutrunner_ng_count: int = 0                    # ★ 추가
    inspect_pass: Optional[bool] = None
    errors: List[str] = Field(default_factory=list)  # ★ 추가 — ErrorCode list


class CycleSnapshotMsg(_Base):
    cycle_id: Optional[str] = None
    kind: Optional[CycleKind] = None
    start_id: Optional[int] = None                 # ★ 추가
    workpiece_type: str = ""                       # ★ 추가
    status: Optional[CycleStatus] = None
    state_name: str = "idle"
    queue_remaining: int = 0
    queue_total: int = 0
    processed_count: int = 0
    nutrunner_ok_count: int = 0                    # ★ 추가
    nutrunner_ng_count: int = 0                    # ★ 추가
    last_cmd_seq: int = 0
    last_ack_seen: int = 0
    inspect_pass: Optional[bool] = None
    error_message: str = ""


class GotoInspectPoseCmd(RobotCmdBase):
    cmd: Literal[CommandKind.GOTO_INSPECT_POSE] = CommandKind.GOTO_INSPECT_POSE
    start_id: int = 1                              # ★ 추가


class CycleEndCmd(RobotCmdBase):
    cmd: Literal[CommandKind.CYCLE_END_OK, CommandKind.CYCLE_END_NG]
    reason: str = ""
    start_id: int = 1                              # ★ 추가 (PLC mirror 시 어느 cycle 인지)
    nutrunner_ng_count: int = 0                    # ★ 추가


# PLC 측 추가 메시지
class PLCCycleStartEvent(_Base):
    """PLC 가 cycle_start 비트 rising 시점에 plc_api 가 publish."""
    start_id: int = 1
    kind: CycleKind = CycleKind.DISASSEMBLE
    workpiece_type: str = ""


class PLCStartRequest(_Base):
    """UI → plc_api → PLC 로 전달되는 cycle 시작 요청."""
    start_id: int = 1
    kind: CycleKind = CycleKind.DISASSEMBLE
    workpiece_type: str = ""
    request_id: str = ""


# ──────────────────────────────────────────────────────────────────────
# Topics 추가
# ──────────────────────────────────────────────────────────────────────

# class Topics 에 다음 추가:
#   EVENT_PLC_CYCLE_START = "/event/plc/cycle_start"
#   EVENT_PLC_CYCLE_ABORT = "/event/plc/cycle_abort"
#   EVENT_ERROR           = "/event/error"
#   CMD_PLC_START_REQUEST = "/cmd/plc/start_request"
