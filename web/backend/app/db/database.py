"""
===============================================================================
[파일 역할]    SQLite 연결, 스키마 초기화와 사건 이력 저장을 담당합니다.
[소속 파트]    web/backend
[핵심 로직]    FK 활성화, 초기 계정 생성, 데모 사건·JPEG 저장
[입출력 계약]
  - Input: SQLite DDL, 초기 운영자 환경 변수
  - Output: 연결·이력 ID·데모 사건 ID
[의존성/참고]  SQLite 3.37+, app.core.auth, 인터페이스 계약 §1.3
===============================================================================
"""

from contextlib import closing, contextmanager
from datetime import datetime, timezone
import json
import os
import secrets
import sqlite3

from app.core.settings import DATABASE, DEMO, DEMO_EVIDENCE, SCHEMA, valid_operator_password


def now():
    """SQLite 기록에 사용할 UTC 밀리초 타임스탬프를 반환합니다."""
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


@contextmanager
def connect():
    """FK가 활성화된 연결을 열고 정상 완료 시 커밋, 예외 시 롤백합니다."""
    with closing(sqlite3.connect(DATABASE, timeout=1)) as db, db:
        db.row_factory = sqlite3.Row
        db.execute("PRAGMA foreign_keys = ON")
        yield db


def record(db, event_id, kind, payload, *, robot=None, operator=None, occurred_at=None):
    """지정 사건에 발생·수신 시각과 주체가 포함된 이력 행을 추가합니다."""
    timestamp = now()
    return db.execute(
        """INSERT INTO event_history
           (event_id, entry_type, timestamp, received_at, robot_id, operator_id, payload_json)
           VALUES (?, ?, ?, ?, ?, ?, ?)""",
        (event_id, kind, occurred_at or timestamp, timestamp, robot, operator, json.dumps(payload, ensure_ascii=False)),
    ).lastrowid


def seed_demo(db):
    """호출자의 트랜잭션에 모의 사건·경고·JPEG를 추가하고 사건 ID를 반환합니다."""
    event_id = "AMR-DEMO-" + secrets.token_hex(4).upper()
    db.execute(
        """INSERT INTO events
           (event_id, map_version, robot_id, event_type, timestamp, map_x, map_y, map_yaw,
            decision_reason, warning_status, person_count)
           VALUES (?, 'demo-v1', 'R1', 'ACCIDENT', ?, 4.05, 0.89, 0, 'DEMO', 'ACTIVE', 2)""",
        (event_id, now()),
    )
    record(db, event_id, "INCIDENT", {"message": "모의 사고 감지"}, robot="R1")
    record(db, event_id, "WARNING", {"message": "모의 R2 후방 경고", "warning_status": "ACTIVE"}, robot="R2")
    history_id = record(db, event_id, "SNAPSHOT", {"message": "모의 지도 증빙 저장"}, robot="R1")
    snapshot_id = db.execute(
        """INSERT INTO event_snapshots
           (event_id, history_id, robot_id, map_x, map_y, map_yaw, confidence, decision_reason, evidence_ref, jpeg)
           VALUES (?, ?, 'R1', 4.05, 0.89, 0, 1, 'DEMO', ?, ?)""",
        (event_id, history_id, f"/api/evidence/{history_id}", DEMO_EVIDENCE.read_bytes()),
    ).lastrowid
    db.execute(
        "UPDATE event_snapshots SET evidence_ref = ? WHERE snapshot_id = ?",
        (f"/api/snapshots/{snapshot_id}", snapshot_id),
    )
    return event_id


def init_database():
    """스키마를 적용하고 DB가 비어 있을 때 초기 운영자와 모의 사건을 준비합니다."""
    from app.core.auth import password_hash

    DATABASE.parent.mkdir(parents=True, exist_ok=True)
    with connect() as db:
        db.executescript(SCHEMA.read_text())
        password = os.environ.get("AMR_OPERATOR_PASSWORD")
        if not db.execute("SELECT 1 FROM operators LIMIT 1").fetchone():
            if not password or not valid_operator_password(password, allow_demo_pin=DEMO):
                raise RuntimeError("Set AMR_OPERATOR_PASSWORD (12–256 characters or a four-digit local demo PIN).")
            salt = secrets.token_hex(16)
            db.execute(
                "INSERT INTO operators(operator_id, username, password_hash) VALUES (?, ?, ?)",
                ("op_01", os.environ.get("AMR_OPERATOR_USERNAME", "operator"),
                 salt + ":" + password_hash(password, salt)),
            )
        if DEMO and not db.execute("SELECT 1 FROM events LIMIT 1").fetchone():
            seed_demo(db)
