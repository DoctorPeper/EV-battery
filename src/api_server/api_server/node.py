# -*- coding: utf-8 -*-
"""REST API server + ROS2 bridge (Phase 2.0).

REST API 변경:
  POST /api/v1/cycle/start
    Body (Phase 2.0):
      {
        "kind": "disassemble" | "inspect",   # default disassemble
        "start_id": 1 | 2 | 3 | 4,           # required, 1~4
        "workpiece_type": "..."              # optional
      }
"""
from __future__ import annotations

import asyncio
import json
import threading
import time
import uuid
from collections import deque
from typing import Any, Dict, List, Optional

import rclpy
from pydantic import BaseModel, Field
from rclpy.node import Node
from std_msgs.msg import String

import uvicorn
from fastapi import FastAPI, HTTPException, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import StreamingResponse

from system_schemas.schemas import (
    Topics, UICommandMsg, HealthMsg, to_json,
)


# ──────────────────────────────────────────────────────────────────────
# REST request body 모델
# ──────────────────────────────────────────────────────────────────────

class CycleStartRequestBody(BaseModel):
    kind: str = Field(default="disassemble",
                      pattern="^(disassemble|inspect)$")
    start_id: int = Field(default=1, ge=1, le=4)
    workpiece_type: str = Field(default="")
    expected_target_count: int = Field(default=1, ge=1, le=100)


class InjectErrorBody(BaseModel):
    source: str = Field(..., pattern="^(plc|robot|vision|cycle|system)$")
    code: str
    severity: str = Field(default="warn",
                          pattern="^(info|warn|recoverable|fatal)$")
    message: str = ""
    delay_ms: int = 0


class ConfigureMockBody(BaseModel):
    ng_target_ids: List[int] = Field(default_factory=list)
    ng_judgment: str = "NG_TORQUE_LOW"
    ng_after_retry_judgment: str = "OK"


# ──────────────────────────────────────────────────────────────────────
# State cache
# ──────────────────────────────────────────────────────────────────────

class StateCache:
    def __init__(self, history_size: int = 200):
        self._lock = threading.Lock()
        self._latest: Dict[str, Dict[str, Any]] = {}
        self._cycle_history: deque = deque(maxlen=history_size)
        self._health_by_node: Dict[str, Dict[str, Any]] = {}
        self._event_queues: List[asyncio.Queue] = []
        self._event_lock = threading.Lock()
        self._event_loop: Optional[asyncio.AbstractEventLoop] = None

    def set_event_loop(self, loop): self._event_loop = loop

    def update(self, key: str, data: Dict[str, Any]) -> None:
        with self._lock:
            self._latest[key] = data

    def get(self, key: str) -> Optional[Dict[str, Any]]:
        with self._lock:
            return self._latest.get(key)

    def get_all_latest(self) -> Dict[str, Dict[str, Any]]:
        with self._lock:
            return dict(self._latest)

    def update_health(self, node: str, data: Dict[str, Any]) -> None:
        with self._lock:
            self._health_by_node[node] = data

    def get_all_health(self) -> Dict[str, Dict[str, Any]]:
        with self._lock:
            return dict(self._health_by_node)

    def append_cycle(self, cycle: Dict[str, Any]) -> None:
        with self._lock:
            self._cycle_history.append(cycle)

    def get_cycle_history(self, limit: int = 20) -> List[Dict[str, Any]]:
        with self._lock:
            return [dict(x) for x in list(self._cycle_history)[-limit:]]

    def register_event_queue(self) -> asyncio.Queue:
        q: asyncio.Queue = asyncio.Queue(maxsize=200)
        with self._event_lock:
            self._event_queues.append(q)
        return q

    def unregister_event_queue(self, q: asyncio.Queue) -> None:
        with self._event_lock:
            try:
                self._event_queues.remove(q)
            except ValueError:
                pass

    def broadcast_event(self, event_type: str, payload: Dict[str, Any]) -> None:
        if self._event_loop is None:
            return
        evt = {"type": event_type, "payload": payload, "ts": time.time()}
        with self._event_lock:
            queues = list(self._event_queues)
        for q in queues:
            try:
                self._event_loop.call_soon_threadsafe(
                    self._enqueue_or_drop, q, evt)
            except RuntimeError:
                pass

    @staticmethod
    def _enqueue_or_drop(q: asyncio.Queue, evt: Dict[str, Any]) -> None:
        if q.full():
            try:
                q.get_nowait()
            except asyncio.QueueEmpty:
                pass
        try:
            q.put_nowait(evt)
        except asyncio.QueueFull:
            pass


# ──────────────────────────────────────────────────────────────────────
# ROS2 Node
# ──────────────────────────────────────────────────────────────────────

class APIServerNode(Node):
    def __init__(self, cache: StateCache) -> None:
        super().__init__("api_server")
        self.cache = cache

        for topic, key, evt_name in [
            (Topics.STATE_ROBOT,     "robot_state",     "robot_state"),
            (Topics.STATE_GRIPPER,   "gripper_state",   "gripper_state"),
            (Topics.STATE_NUTRUNNER, "nutrunner_state", "nutrunner_state"),
            (Topics.PLC_CONNECTION,  "plc_connection",  "plc_connection"),
            (Topics.STATE_CAMERA,    "camera_state",    "camera_state"),
            (Topics.CYCLE_SNAPSHOT,  "cycle_snapshot",  "cycle_snapshot"),
        ]:
            self.create_subscription(String, topic,
                                     self._make_cache_cb(key, evt_name), 10)

        self.create_subscription(String, Topics.EVENT_NUTRUNNER,
                                 self._cb_nutrunner_event, 50)
        self.create_subscription(String, Topics.CYCLE_STARTED,
                                 self._cb_cycle_started, 50)
        self.create_subscription(String, Topics.CYCLE_ENDED,
                                 self._cb_cycle_ended, 50)
        self.create_subscription(String, Topics.SYSTEM_HEALTH,
                                 self._cb_health, 50)
        self.create_subscription(String, Topics.SYSTEM_LOG,
                                 self._cb_log, 100)
        self.create_subscription(String, Topics.EVENT_ERROR,
                                 self._cb_error, 50)
        self.create_subscription(String, Topics.EVENT_PLC_CYCLE_START,
                                 self._cb_plc_cycle_start, 50)

        self.pub_ui = self.create_publisher(String, Topics.UI_COMMAND, 10)
        self.pub_health = self.create_publisher(String, Topics.SYSTEM_HEALTH, 10)
        # Phase 2.2: test 명령
        self.pub_test_inject_error = self.create_publisher(
            String, Topics.CMD_TEST_INJECT_ERROR, 10)
        self.pub_test_configure_mock = self.create_publisher(
            String, Topics.CMD_TEST_CONFIGURE_MOCK, 10)
        self.create_timer(1.0, self._publish_self_health)
        self.get_logger().info("api_server started (schema 2.0)")

    def publish_ui_command(self, action: str, payload: Optional[Dict] = None,
                           request_id: str = "") -> None:
        msg = UICommandMsg(action=action, payload=payload or {},
                           request_id=request_id, source="api_server")
        s = String()
        s.data = to_json(msg)
        self.pub_ui.publish(s)
        self.get_logger().info(f"UI command: action={action} req_id={request_id}")

    # Phase 2.2: test API publish
    def publish_test_inject_error(self, payload: Dict) -> None:
        s = String()
        s.data = json.dumps(payload)
        self.pub_test_inject_error.publish(s)
        self.get_logger().info(f"test inject_error: {payload}")

    def publish_test_configure_mock(self, payload: Dict) -> None:
        s = String()
        s.data = json.dumps(payload)
        self.pub_test_configure_mock.publish(s)
        self.get_logger().info(f"test configure_mock: {payload}")

    def _make_cache_cb(self, key: str, evt_name: str):
        def cb(msg: String):
            try:
                data = json.loads(msg.data)
                self.cache.update(key, data)
                self.cache.broadcast_event(evt_name, data)
            except Exception as e:
                self.get_logger().warning(f"{key} parse: {e}")
        return cb

    def _cb_robot_state(self, msg): pass
    def _cb_gripper(self, msg): pass
    def _cb_nutrunner(self, msg): pass
    def _cb_plc_conn(self, msg): pass
    def _cb_camera(self, msg): pass
    def _cb_snap(self, msg): pass

    def _cb_nutrunner_event(self, msg):
        try:
            data = json.loads(msg.data)
            self.cache.broadcast_event("nutrunner_event", data)
        except Exception:
            pass

    def _cb_cycle_started(self, msg):
        try:
            data = json.loads(msg.data)
            self.cache.broadcast_event("cycle_started", data)
        except Exception:
            pass

    def _cb_cycle_ended(self, msg):
        try:
            data = json.loads(msg.data)
            self.cache.append_cycle(data)
            self.cache.broadcast_event("cycle_ended", data)
        except Exception as e:
            self.get_logger().warning(f"cycle_ended parse: {e}")

    def _cb_plc_cycle_start(self, msg):
        try:
            data = json.loads(msg.data)
            self.cache.broadcast_event("plc_cycle_start", data)
        except Exception:
            pass

    def _cb_health(self, msg):
        try:
            data = json.loads(msg.data)
            node = str(data.get("node", "unknown"))
            self.cache.update_health(node, data)
        except Exception:
            pass

    def _cb_log(self, msg):
        try:
            data = json.loads(msg.data)
            self.cache.broadcast_event("log", data)
        except Exception:
            pass

    def _cb_error(self, msg):
        try:
            data = json.loads(msg.data)
            self.cache.broadcast_event("error", data)
        except Exception:
            pass

    def _publish_self_health(self):
        h = HealthMsg(node="api_server", alive=True, errors=0,
                      info={"cached_keys": list(self.cache.get_all_latest().keys())})
        s = String()
        s.data = to_json(h)
        self.pub_health.publish(s)


# ──────────────────────────────────────────────────────────────────────
# FastAPI
# ──────────────────────────────────────────────────────────────────────

def create_app(cache: StateCache, ros_node: APIServerNode) -> FastAPI:
    app = FastAPI(
        title="Cell Control API",
        version="2.0.0",
        description=("Industrial cell control REST API. "
                     "Phase 2.0: start_id, ErrorCode, PLC master flow."),
    )
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["*"], allow_credentials=True,
        allow_methods=["*"], allow_headers=["*"],
    )

    @app.get("/api/v1/health")
    def health():
        return {"status": "ok", "ts": time.time()}

    @app.get("/api/v1/system/health")
    def system_health():
        return {"nodes": cache.get_all_health(), "ts": time.time()}

    @app.get("/api/v1/robot/state")
    def robot_state():
        d = cache.get("robot_state")
        if d is None:
            raise HTTPException(404, "robot state not yet available")
        return d

    @app.get("/api/v1/plc/gripper")
    def gripper_state():
        d = cache.get("gripper_state")
        if d is None:
            raise HTTPException(404, "gripper state not yet available")
        return d

    @app.get("/api/v1/plc/nutrunner")
    def nutrunner_state():
        d = cache.get("nutrunner_state")
        if d is None:
            raise HTTPException(404, "nutrunner state not yet available")
        return d

    @app.get("/api/v1/plc/connection")
    def plc_connection():
        d = cache.get("plc_connection")
        if d is None:
            raise HTTPException(404, "plc connection state not yet available")
        return d

    @app.get("/api/v1/camera/state")
    def camera_state():
        d = cache.get("camera_state")
        if d is None:
            raise HTTPException(404, "camera state not yet available")
        return d

    @app.get("/api/v1/cycle/snapshot")
    def cycle_snapshot():
        d = cache.get("cycle_snapshot")
        if d is None:
            return {"state_name": "idle", "ts": time.time()}
        return d

    @app.get("/api/v1/cycle/history")
    def cycle_history(limit: int = 20):
        if limit < 1 or limit > 1000:
            raise HTTPException(400, "limit must be 1..1000")
        return {"items": cache.get_cycle_history(limit), "ts": time.time()}

    def enqueue(action: str, payload: Optional[Dict] = None) -> Dict:
        rid = uuid.uuid4().hex[:12]
        ros_node.publish_ui_command(action, payload, rid)
        return {"accepted": True, "request_id": rid, "action": action}

    @app.post("/api/v1/cycle/start")
    def cycle_start(body: CycleStartRequestBody = CycleStartRequestBody()):
        """Cycle 시작 — Phase 2.0.
        
        흐름:
          1. UI → REST 형식 검증 (Pydantic + 1<=start_id<=4)
          2. control_plane 사전 검증
          3. plc_api → PLC write
          4. PLC 안전 게이트 → cycle_start event
          5. control_plane 이 event 받고 실제 cycle 진행
        """
        return enqueue("start", body.model_dump())

    @app.post("/api/v1/cycle/stop")
    def cycle_stop():
        return enqueue("stop")

    @app.post("/api/v1/cycle/reset")
    def cycle_reset():
        return enqueue("reset")

    @app.post("/api/v1/cycle/abort")
    def cycle_abort(payload: Optional[Dict] = None):
        return enqueue("abort", payload)

    @app.post("/api/v1/robot/goto_home")
    def goto_home():
        return enqueue("goto_home")

    @app.post("/api/v1/robot/goto_inspect")
    def goto_inspect():
        return enqueue("goto_inspect_pose")

    @app.post("/api/v1/robot/test_target")
    def test_target(payload: Dict):
        if not isinstance(payload, dict):
            raise HTTPException(400, "payload must be object")
        return enqueue("test_target", payload)

    # ── Phase 2.2: Test/debug endpoints ─────────────────────────

    @app.post("/api/v1/test/inject_error")
    def test_inject_error(body: InjectErrorBody):
        """임의 에러 주입 — 시스템 반응 검증용.
        예: {"source":"plc", "code":"PLC_E_STOP", "severity":"fatal"}"""
        ros_node.publish_test_inject_error(body.model_dump())
        return {"accepted": True, "ts": time.time()}

    @app.post("/api/v1/test/configure_mock")
    def test_configure_mock(body: ConfigureMockBody):
        """Mock plc_api 의 NG 시나리오 설정.
        예: {"ng_target_ids":[2], "ng_judgment":"NG_TORQUE_LOW", "ng_after_retry_judgment":"OK"}"""
        ros_node.publish_test_configure_mock(body.model_dump())
        return {"accepted": True, "config": body.model_dump(), "ts": time.time()}

    # ── Phase 2.3: Cycle log query endpoints ─────────────────────

    import sqlite3 as _sqlite3
    DB_PATH = "/data/cycle_logs.db"

    def _open_db_ro():
        try:
            conn = _sqlite3.connect(f"file:{DB_PATH}?mode=ro", uri=True)
            conn.row_factory = _sqlite3.Row
            return conn
        except Exception as e:
            raise HTTPException(503, f"db not ready: {e}")

    @app.get("/api/v1/logs/cycles")
    def list_cycles(limit: int = 20, status: Optional[str] = None,
                    start_id: Optional[int] = None):
        if limit < 1 or limit > 1000:
            raise HTTPException(400, "limit must be 1..1000")
        conn = _open_db_ro()
        try:
            cur = conn.cursor()
            sql = "SELECT * FROM cycles WHERE 1=1"
            args = []
            if status:
                sql += " AND status = ?"
                args.append(status)
            if start_id is not None:
                sql += " AND start_id = ?"
                args.append(start_id)
            sql += " ORDER BY started_at DESC LIMIT ?"
            args.append(limit)
            rows = cur.execute(sql, args).fetchall()
            return {"items": [dict(r) for r in rows], "ts": time.time()}
        finally:
            conn.close()

    @app.get("/api/v1/logs/cycle/{cycle_id}")
    def get_cycle_detail(cycle_id: str):
        conn = _open_db_ro()
        try:
            cur = conn.cursor()
            cycle = cur.execute(
                "SELECT * FROM cycles WHERE cycle_id=?", (cycle_id,)
            ).fetchone()
            if cycle is None:
                raise HTTPException(404, f"cycle {cycle_id} not found")
            triggers = [dict(r) for r in cur.execute(
                "SELECT * FROM triggers WHERE cycle_id=? ORDER BY trigger_idx",
                (cycle_id,)).fetchall()]
            attempts = [dict(r) for r in cur.execute(
                "SELECT * FROM target_attempts WHERE cycle_id=? "
                "ORDER BY target_seq, is_retry", (cycle_id,)).fetchall()]
            errors = [dict(r) for r in cur.execute(
                "SELECT * FROM errors WHERE cycle_id=? ORDER BY ts_unix",
                (cycle_id,)).fetchall()]
            return {
                "cycle": dict(cycle),
                "triggers": triggers,
                "attempts": attempts,
                "errors": errors,
                "ts": time.time(),
            }
        finally:
            conn.close()

    @app.get("/api/v1/logs/stats/summary")
    def logs_summary(hours: int = 24):
        if hours < 1 or hours > 24 * 30:
            raise HTTPException(400, "hours must be 1..720")
        since = time.time() - hours * 3600
        conn = _open_db_ro()
        try:
            cur = conn.cursor()
            total = cur.execute(
                "SELECT COUNT(*) FROM cycles WHERE started_at >= ?",
                (since,)).fetchone()[0]
            success = cur.execute(
                "SELECT COUNT(*) FROM cycles WHERE started_at >= ? AND status='success'",
                (since,)).fetchone()[0]
            failed = cur.execute(
                "SELECT COUNT(*) FROM cycles WHERE started_at >= ? AND status='failed'",
                (since,)).fetchone()[0]
            avg_duration = cur.execute(
                "SELECT AVG(duration_ms) FROM cycles WHERE started_at >= ? AND status='success'",
                (since,)).fetchone()[0] or 0
            ng_count = cur.execute(
                "SELECT COUNT(*) FROM target_attempts ta "
                "JOIN cycles c ON c.cycle_id=ta.cycle_id "
                "WHERE c.started_at >= ? AND ta.judgment LIKE 'NG%'",
                (since,)).fetchone()[0]
            ok_count = cur.execute(
                "SELECT COUNT(*) FROM target_attempts ta "
                "JOIN cycles c ON c.cycle_id=ta.cycle_id "
                "WHERE c.started_at >= ? AND ta.judgment='OK'",
                (since,)).fetchone()[0]
            return {
                "since_hours": hours,
                "total_cycles": total,
                "success_cycles": success,
                "failed_cycles": failed,
                "avg_duration_ms": int(avg_duration),
                "total_target_ok": ok_count,
                "total_target_ng": ng_count,
                "ts": time.time(),
            }
        finally:
            conn.close()

    @app.get("/api/v1/stream/events")
    async def stream_events(request: Request):
        if cache._event_loop is None:
            cache.set_event_loop(asyncio.get_running_loop())
        q = cache.register_event_queue()

        async def gen():
            try:
                yield _sse("connected", {"ts": time.time()})
                while True:
                    if await request.is_disconnected():
                        break
                    try:
                        evt = await asyncio.wait_for(q.get(), timeout=15.0)
                        yield _sse(evt["type"], evt["payload"])
                    except asyncio.TimeoutError:
                        yield _sse("heartbeat", {"ts": time.time()})
            finally:
                cache.unregister_event_queue(q)

        return StreamingResponse(gen(), media_type="text/event-stream")

    return app


def _sse(event_type: str, data: Dict[str, Any]) -> str:
    payload = json.dumps(data, ensure_ascii=False)
    return f"event: {event_type}\ndata: {payload}\n\n"


def main(args=None):
    rclpy.init(args=args)
    cache = StateCache()
    ros_node = APIServerNode(cache)
    app = create_app(cache, ros_node)
    config = uvicorn.Config(
        app=app, host="0.0.0.0", port=8080,
        log_level="info", access_log=False,
    )
    server = uvicorn.Server(config)
    api_thread = threading.Thread(target=server.run, daemon=True,
                                  name="api_server_uvicorn")
    api_thread.start()
    ros_node.get_logger().info(
        "REST API listening on http://0.0.0.0:8080 (docs at /docs)"
    )
    try:
        rclpy.spin(ros_node)
    except KeyboardInterrupt:
        ros_node.get_logger().info("KeyboardInterrupt → shutdown")
    finally:
        server.should_exit = True
        api_thread.join(timeout=2.0)
        ros_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
