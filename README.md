# Cell Control System

EV 배터리 해체 셀(cell)의 제어 시스템.

> **All Rights Reserved.** 이 저장소의 코드는 저작권자 본인의 소유이며, 별도 허가 없이 사용/수정/배포할 수 없습니다.

## 시스템 구성

- **Robot**: Hyundai HI6
- **PLC**: Mitsubishi (MC Protocol Type3E)
- **Vision**: Camera + AI detection (eye-in-hand)
- **Nutrunner**: PLC 통합 제어
- **PC**: 의사결정 (vision, FSM, log)

## 아키텍처

```
PLC (Master)         PC (Brain)            Robot (Executor)
─ cycle_start        ─ control_plane       ─ HI6
─ safety / e-stop    ─ vision (TSP)        ─ motion
─ nutrunner          ─ FSM                 ─ work
                     ─ SQLite log
```

7개 ROS2 노드 + FastAPI REST + Docker.

## 주요 기능

### 두 단계 cycle (Phase 2.4)
- **단계 1 (해체)**: inspect_pose 에서 trigger → 객체 인식 → TSP 정렬 → 순차 해체
  - 첫 trigger 후 마지막 target 위치에서 다음 trigger (multi-pass)
- **단계 2 (검증)**: expected_target_count 도달 후 자동 진입
  - inspect_pose + 단계 1 의 trigger 발생 위치들 순회
  - 모든 위치에서 0 객체 → cycle SUCCESS

### NG retry (Q2 정책)
- Nutrunner NG 발생 시 1회 retry → 그래도 NG 면 다음 target 진행 → cycle 종료 시 통합 판단

### TSP 정렬
- Vision 결과를 nearest neighbor 로 정렬 (이동 거리 약 49% 단축)

### 영구 로그 (Phase 2.3)
- SQLite (`/data/cycle_logs.db`)
- 4 테이블: cycles, triggers, target_attempts, errors
- Robot base 6축 좌표 (x, y, z, rx, ry, rz) 기록
- Stage (disassemble / verify) 구분

## 빠른 실행

### 1. 빌드 + 시작
```bash
docker compose build
docker compose up -d
docker compose logs -f cellctrl
```

### 2. Cycle 실행 (mock 모드)
```bash
curl -X POST http://localhost:8080/api/v1/cycle/start \
  -H "Content-Type: application/json" \
  -d '{"start_id":1, "expected_target_count":5}'
```

### 3. Log 조회
```bash
curl http://localhost:8080/api/v1/logs/cycles
```

전체 API: http://localhost:8080/docs (OpenAPI)

## 디렉토리 구조

```
.
├── src/
│   ├── api_server/          # FastAPI REST + SSE
│   ├── control_plane/       # FSM, vision 처리, log
│   ├── robot_api/           # HI6 robot 인터페이스 (mock + 실 H/W)
│   ├── plc_api/             # Mitsubishi PLC 인터페이스
│   ├── camera_node/         # Camera capture
│   ├── vision_node/         # Object detection
│   ├── logger_node/         # SQLite cycle log
│   ├── system_schemas/      # Pydantic 메시지 스키마
│   └── system_launch/       # ROS2 launch
├── docker-compose.yml
├── Dockerfile
├── entrypoint.sh
├── .env.example             # 환경변수 예시
└── data/                    # SQLite DB (gitignore)
```

## 환경 설정

`.env.example` 참고. 실 H/W 환경에서는 `.env` 파일을 만들어 IP / 포트 설정.

| 변수 | 기본값 | 설명 |
|---|---|---|
| `MOCK_MODE` | `true` | mock 인터페이스 사용 |
| `ROBOT_IP` | (env) | HI6 robot IP |
| `ROBOT_PORT` | (env) | HI6 robot 포트 |
| `PLC_IP` | (env) | Mitsubishi PLC IP |
| `PLC_PORT` | (env) | MC Protocol Type3E |
| `ROS_DOMAIN_ID` | `0` | ROS2 DDS domain |

## REST API 핵심

### Cycle 제어
- `POST /api/v1/cycle/start` — cycle 시작 (`{start_id, expected_target_count}`)
- `POST /api/v1/cycle/stop` — 정상 종료
- `POST /api/v1/cycle/abort` — 강제 중단
- `POST /api/v1/cycle/reset` — 상태 리셋

### Log 조회
- `GET /api/v1/logs/cycles?limit=&status=&start_id=` — cycle 목록
- `GET /api/v1/logs/cycle/{id}` — cycle 상세 (trigger + attempts)
- `GET /api/v1/logs/stats/summary?hours=24` — 통계

### Real-time
- `GET /api/v1/cycle/snapshot` — 현재 cycle 상태
- `GET /api/v1/stream/events` — SSE 이벤트 스트림
- `GET /api/v1/health` — health check

## 개발 단계

| Phase | 기능 | 상태 |
|---|---|---|
| 1.0 | Skeleton (7 nodes) | ✅ |
| 2.0 | PLC 마스터 흐름 | ✅ |
| 2.1 | start_id 1~4 지원 | ✅ |
| 2.2 | NG retry 정책 | ✅ |
| 2.3 | SQLite cycle log + Multi-pass FSM + Robot base 6축 좌표 | ✅ |
| 2.4 | 두 단계 cycle (해체 + 검증) | ✅ |
| 3 (예정) | 실 H/W 통합 (HI6Client, pymcprotocol, YOLO) | 🚧 |

## 라이선스

**All Rights Reserved.**

이 코드는 학습 / 참고용으로 공개되어 있습니다. 사용, 수정, 재배포는 별도 허가가 필요합니다.

## 문의

GitHub Issue 로 문의해주세요.
