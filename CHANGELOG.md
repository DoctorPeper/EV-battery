# Changelog

## Phase 2.4 (2026-05-01)

### Added
- 두 단계 cycle: DISASSEMBLE + VERIFY
- `CycleStage` enum (`disassemble` / `verify`)
- 검증 단계 자동 진입: target_seq_total == expected_target_count 도달 시
- 검증 위치 순회 (inspect_pose + 단계 1 의 trigger 발생 위치들)
- 검증 단계의 객체 발견 시 추가 해체 분기
- DB schema: `triggers.stage`, `target_attempts.stage` 컬럼

### Changed
- Multi-pass FSM 의 trigger 발생 위치
  - 첫 trigger: inspect_pose
  - 이후 trigger: 마지막 target 위치 (eye-in-hand 카메라)
- robot_api mock: work 후 inspect_pose 로 pose 복귀하지 않음 (그 자리 유지)
- vision_node mock 시퀀스: 검증 단계용 0 obj 추가

## Phase 2.3 (2026-05-01)

### Added
- SQLite 영구 cycle log (`/data/cycle_logs.db`)
- 4 테이블: `cycles`, `triggers`, `target_attempts`, `errors`
- `logger_node` 신규 노드 (총 7 nodes)
- Multi-pass FSM: 1 cycle 내 여러 trigger
- `expected_target_count` 필수 필드 (cycle 종료 조건)
- Robot base 6축 좌표 (x, y, z, rx, ry, rz) 기록 — trigger / target attempt 별
- REST endpoints: `/api/v1/logs/cycles`, `/api/v1/logs/cycle/{id}`, `/api/v1/logs/stats/summary`
- DB ALTER TABLE 자동 migration (idempotent)

### Fixed
- Pydantic body model 모듈 레벨 정의 (FastAPI 함수 내부 X)
- typing `Dict` import 누락
- logger_node `setup.cfg` entry point
- work_at_target target_id 가 processed_count+1 → current_target_track_id 로 수정
- Robot pose 가 AT_INSPECT_POSE 도착 시 reset 안 되는 버그 (`_last_inspect_pose` 추적)

## Phase 2.2 (2026-04-30)

### Added
- Q2 정책: Nutrunner NG → 1회 retry → 그래도 NG 면 다음 target
- Q3 정책: ng_count > 0 → CYCLE_END_NG, status=failed (통합 판단)
- `WAITING_NUTRUNNER_RESULT` state — race condition 해결
- TSP nearest neighbor 정렬 (49% 거리 단축)

## Phase 2.1 (2026-04-30)

### Added
- start_id 1~4 지원 (각 corner 별 다른 mock 시간)
- start_id 기반 inspect_pose 좌표 (cell 4 corner)

## Phase 2.0 (2026-04-30)

### Added
- PLC 마스터 흐름 (Q4)
- 0.5s 안전 게이트
- `cycle_start` 이벤트는 PLC 가 발행
- `start_request` / `cycle_end_cmd` 흐름

## Phase 1 (2026-04-29)

### Added
- 7 ROS2 nodes (api_server, control_plane, robot_api, plc_api, camera_node, vision_node, logger_node)
- FastAPI REST API (port 8080)
- ROS2 ↔ FastAPI 브리지
- Mock 모드 (실 H/W 없이 동작)
- Docker 컨테이너 배포

## 향후 계획 (Phase 3)

- 실 H/W 통합: HI6Client (HI6 robot driver), pymcprotocol (Mitsubishi PLC), YOLO (vision)
- Camera SDK 통합
- 이미지 디스크 저장 + REST 서빙
- Recipe-based expected_target_count
- FSM state 별 watchdog timeout
