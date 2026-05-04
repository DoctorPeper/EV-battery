# -*- coding: utf-8 -*-
"""Logger node (Phase 2.3) — cycle 데이터를 SQLite DB 에 영구 저장.

구독:
  - /cycle/started        → cycles 테이블에 row 생성
  - /log/trigger_captured → triggers 테이블
  - /log/target_attempt   → target_attempts 테이블
  - /cycle/ended          → cycles row 업데이트
  - /event/error          → errors 테이블
"""
from __future__ import annotations

import json
import os
import sqlite3
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from system_schemas.schemas import (
    Topics, CycleStartedMsg, CycleEndedMsg,
    TriggerCapturedMsg, TargetAttemptMsg, ErrorMsg,
    HealthMsg, LogMsg, LogLevel, to_json, from_json,
)


_DB_DIR = "/data"
_DB_PATH = "/data/cycle_logs.db"


class LoggerNode(Node):
    def __init__(self) -> None:
        super().__init__("logger_node")

        self.declare_parameter("db_path", _DB_PATH)
        self._db_path = str(self.get_parameter("db_path").value)

        os.makedirs(os.path.dirname(self._db_path), exist_ok=True)
        self._conn = sqlite3.connect(self._db_path, isolation_level=None)
        self._conn.execute("PRAGMA journal_mode=WAL")
        self._init_schema()

        # Subscriptions
        self.create_subscription(String, Topics.CYCLE_STARTED,
                                 self._on_cycle_started, 10)
        self.create_subscription(String, Topics.CYCLE_ENDED,
                                 self._on_cycle_ended, 10)
        self.create_subscription(String, Topics.LOG_TRIGGER_CAPTURED,
                                 self._on_trigger_captured, 50)
        self.create_subscription(String, Topics.LOG_TARGET_ATTEMPT,
                                 self._on_target_attempt, 100)
        self.create_subscription(String, Topics.EVENT_ERROR,
                                 self._on_error, 50)

        self.pub_health = self.create_publisher(String, Topics.SYSTEM_HEALTH, 10)
        self.pub_log = self.create_publisher(String, Topics.SYSTEM_LOG, 50)

        self.create_timer(1.0, self._health_tick)

        self._cycles_inserted = 0
        self._targets_inserted = 0
        self._triggers_inserted = 0

        self._log(f"logger_node started (db={self._db_path})")

    def _init_schema(self) -> None:
        cur = self._conn.cursor()
        cur.execute("""
            CREATE TABLE IF NOT EXISTS cycles (
                cycle_id              TEXT PRIMARY KEY,
                start_id              INTEGER,
                kind                  TEXT,
                workpiece_type        TEXT,
                expected_target_count INTEGER,
                started_at            REAL,
                ended_at              REAL,
                duration_ms           INTEGER,
                status                TEXT,
                end_reason            TEXT,
                processed_count       INTEGER,
                ok_count              INTEGER,
                ng_count              INTEGER,
                trigger_count         INTEGER,
                inspect_pass          INTEGER,
                errors_json           TEXT
            )
        """)
        cur.execute("""
            CREATE TABLE IF NOT EXISTS triggers (
                trigger_id      INTEGER PRIMARY KEY AUTOINCREMENT,
                cycle_id        TEXT,
                trigger_idx     INTEGER,
                stage           TEXT,
                captured_at     REAL,
                frame_path      TEXT,
                img_width       INTEGER,
                img_height      INTEGER,
                detected_count  INTEGER,
                tsp_order_json  TEXT,
                detections_json TEXT,
                robot_base_x    REAL,
                robot_base_y    REAL,
                robot_base_z    REAL,
                robot_base_rx   REAL,
                robot_base_ry   REAL,
                robot_base_rz   REAL,
                FOREIGN KEY (cycle_id) REFERENCES cycles(cycle_id)
            )
        """)
        cur.execute("""
            CREATE TABLE IF NOT EXISTS target_attempts (
                attempt_id          INTEGER PRIMARY KEY AUTOINCREMENT,
                cycle_id            TEXT,
                trigger_idx         INTEGER,
                stage               TEXT,
                target_seq          INTEGER,
                track_id            INTEGER,
                x_mm                REAL,
                y_mm                REAL,
                angle_deg           REAL,
                class_id            INTEGER,
                conf                REAL,
                is_retry            INTEGER,
                judgment            TEXT,
                torque_nm           REAL,
                nutrunner_angle_deg REAL,
                error_code          TEXT,
                started_at          REAL,
                ended_at            REAL,
                robot_base_x        REAL,
                robot_base_y        REAL,
                robot_base_z        REAL,
                robot_base_rx       REAL,
                robot_base_ry       REAL,
                robot_base_rz       REAL,
                FOREIGN KEY (cycle_id) REFERENCES cycles(cycle_id)
            )
        """)
        cur.execute("""
            CREATE TABLE IF NOT EXISTS errors (
                error_id     INTEGER PRIMARY KEY AUTOINCREMENT,
                cycle_id     TEXT,
                code         TEXT,
                source       TEXT,
                severity     TEXT,
                message      TEXT,
                target_id    INTEGER,
                ts_unix      REAL,
                extra_json   TEXT
            )
        """)
        # Useful indexes
        cur.execute("CREATE INDEX IF NOT EXISTS idx_cycles_status ON cycles(status)")
        cur.execute("CREATE INDEX IF NOT EXISTS idx_cycles_started ON cycles(started_at)")
        cur.execute("CREATE INDEX IF NOT EXISTS idx_attempts_cycle ON target_attempts(cycle_id)")
        cur.execute("CREATE INDEX IF NOT EXISTS idx_attempts_judgment ON target_attempts(judgment)")
        cur.execute("CREATE INDEX IF NOT EXISTS idx_triggers_cycle ON triggers(cycle_id)")
        cur.execute("CREATE INDEX IF NOT EXISTS idx_errors_cycle ON errors(cycle_id)")

        # ★ 기존 DB 호환 — 컬럼 없으면 추가 (idempotent)
        for tbl, cols in [
            ("triggers", [
                ("robot_base_x", "REAL"), ("robot_base_y", "REAL"),
                ("robot_base_z", "REAL"), ("robot_base_rx", "REAL"),
                ("robot_base_ry", "REAL"), ("robot_base_rz", "REAL"),
                ("stage", "TEXT"),
            ]),
            ("target_attempts", [
                ("robot_base_x", "REAL"), ("robot_base_y", "REAL"),
                ("robot_base_z", "REAL"), ("robot_base_rx", "REAL"),
                ("robot_base_ry", "REAL"), ("robot_base_rz", "REAL"),
                ("stage", "TEXT"),
            ]),
        ]:
            existing = {r[1] for r in cur.execute(
                f"PRAGMA table_info({tbl})").fetchall()}
            for col_name, col_type in cols:
                if col_name not in existing:
                    try:
                        cur.execute(
                            f"ALTER TABLE {tbl} ADD COLUMN {col_name} {col_type}")
                        self.get_logger().info(
                            f"migrated {tbl}: added {col_name}")
                    except Exception as e:
                        self.get_logger().warning(
                            f"migrate {tbl}.{col_name}: {e}")

        self._conn.commit()
        self.get_logger().info("schema initialized")

    # ──────────────────────────────────────────────────────────────
    # Subscription callbacks
    # ──────────────────────────────────────────────────────────────

    def _on_cycle_started(self, msg: String) -> None:
        try:
            m = from_json(CycleStartedMsg, msg.data)
        except Exception as e:
            self._log(f"cycle_started parse: {e}")
            return
        try:
            cur = self._conn.cursor()
            cur.execute("""
                INSERT OR REPLACE INTO cycles
                (cycle_id, start_id, kind, workpiece_type,
                 expected_target_count, started_at, status,
                 processed_count, ok_count, ng_count, trigger_count)
                VALUES (?, ?, ?, ?, ?, ?, 'running', 0, 0, 0, 0)
            """, (m.cycle_id, m.start_id, m.kind.value, m.workpiece_type,
                  m.expected_target_count, m.ts_unix))
            self._conn.commit()
            self._cycles_inserted += 1
            self._log(f"cycle row created: {m.cycle_id}")
        except Exception as e:
            self._log(f"cycle_started insert: {e}")

    def _on_cycle_ended(self, msg: String) -> None:
        try:
            m = from_json(CycleEndedMsg, msg.data)
        except Exception as e:
            self._log(f"cycle_ended parse: {e}")
            return
        try:
            cur = self._conn.cursor()
            cur.execute("""
                UPDATE cycles SET
                    ended_at = ?, duration_ms = ?, status = ?,
                    end_reason = ?, processed_count = ?,
                    ok_count = ?, ng_count = ?, trigger_count = ?,
                    inspect_pass = ?, errors_json = ?
                WHERE cycle_id = ?
            """, (m.ts_unix, m.duration_ms, m.status.value,
                  m.end_reason, m.processed_count,
                  m.nutrunner_ok_count, m.nutrunner_ng_count,
                  m.trigger_count,
                  None if m.inspect_pass is None else int(m.inspect_pass),
                  json.dumps(m.errors), m.cycle_id))
            self._conn.commit()
            self._log(f"cycle finalized: {m.cycle_id} status={m.status.value}")
        except Exception as e:
            self._log(f"cycle_ended update: {e}")

    def _on_trigger_captured(self, msg: String) -> None:
        try:
            m = from_json(TriggerCapturedMsg, msg.data)
        except Exception as e:
            self._log(f"trigger_captured parse: {e}")
            return
        try:
            cur = self._conn.cursor()
            cur.execute("""
                INSERT INTO triggers
                (cycle_id, trigger_idx, stage, captured_at, frame_path,
                 img_width, img_height, detected_count,
                 tsp_order_json, detections_json,
                 robot_base_x, robot_base_y, robot_base_z,
                 robot_base_rx, robot_base_ry, robot_base_rz)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
            """, (m.cycle_id, m.trigger_idx, m.stage.value,
                  m.captured_at, m.frame_path,
                  m.img_width, m.img_height, m.detected_count,
                  json.dumps(m.tsp_order),
                  json.dumps(m.detections),
                  m.robot_base_x, m.robot_base_y, m.robot_base_z,
                  m.robot_base_rx, m.robot_base_ry, m.robot_base_rz))
            self._conn.commit()
            self._triggers_inserted += 1
        except Exception as e:
            self._log(f"trigger insert: {e}")

    def _on_target_attempt(self, msg: String) -> None:
        try:
            m = from_json(TargetAttemptMsg, msg.data)
        except Exception as e:
            self._log(f"target_attempt parse: {e}")
            return
        try:
            cur = self._conn.cursor()
            cur.execute("""
                INSERT INTO target_attempts
                (cycle_id, trigger_idx, stage, target_seq, track_id,
                 x_mm, y_mm, angle_deg, class_id, conf,
                 is_retry, judgment, torque_nm, nutrunner_angle_deg,
                 error_code, started_at, ended_at,
                 robot_base_x, robot_base_y, robot_base_z,
                 robot_base_rx, robot_base_ry, robot_base_rz)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?,
                        ?, ?, ?, ?, ?, ?)
            """, (m.cycle_id, m.trigger_idx, m.stage.value,
                  m.target_seq, m.track_id,
                  m.x_mm, m.y_mm, m.angle_deg, m.class_id, m.conf,
                  int(m.is_retry), m.judgment,
                  m.torque_nm, m.nutrunner_angle_deg,
                  m.error_code, m.started_at, m.ended_at,
                  m.robot_base_x, m.robot_base_y, m.robot_base_z,
                  m.robot_base_rx, m.robot_base_ry, m.robot_base_rz))
            self._conn.commit()
            self._targets_inserted += 1
        except Exception as e:
            self._log(f"target insert: {e}")

    def _on_error(self, msg: String) -> None:
        try:
            m = from_json(ErrorMsg, msg.data)
        except Exception as e:
            self._log(f"error parse: {e}")
            return
        try:
            cur = self._conn.cursor()
            cur.execute("""
                INSERT INTO errors
                (cycle_id, code, source, severity, message,
                 target_id, ts_unix, extra_json)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?)
            """, (m.cycle_id, m.code.value, m.source.value, m.severity.value,
                  m.message, m.target_id, m.ts_unix,
                  json.dumps(m.extra)))
            self._conn.commit()
        except Exception as e:
            self._log(f"error insert: {e}")

    def _health_tick(self) -> None:
        h = HealthMsg(node="logger_node", alive=True, errors=0,
                      info={"db_path": self._db_path,
                            "cycles_inserted": self._cycles_inserted,
                            "triggers_inserted": self._triggers_inserted,
                            "targets_inserted": self._targets_inserted})
        s = String()
        s.data = to_json(h)
        self.pub_health.publish(s)

    def _log(self, message: str) -> None:
        self.get_logger().info(message)
        try:
            log = LogMsg(level=LogLevel.INFO, category="LOG",
                         message=message, source_node="logger_node")
            s = String()
            s.data = to_json(log)
            self.pub_log.publish(s)
        except Exception:
            pass

    def destroy_node(self):
        try:
            self._conn.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LoggerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
