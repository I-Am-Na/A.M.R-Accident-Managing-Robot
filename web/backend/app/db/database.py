"""
===============================================================================
[파일 역할]    SQLite 연결, 스키마 초기화와 사건 이력 저장을 담당합니다.
[소속 파트]    web/backend
[핵심 로직]    FK 활성화, 초기 계정 생성과 조작 이력 저장
[입출력 계약]
  - Input: SQLite DDL, 초기 운영자 환경 변수
  - Output: SQLite 연결과 이력 ID
[의존성/참고]  SQLite 3.37+, app.core.auth, 인터페이스 계약 §1.3
===============================================================================
"""

from contextlib import closing, contextmanager
from datetime import datetime, timezone
import json
import os
import secrets
import sqlite3

from app.core.settings import DATABASE, SCHEMA, valid_operator_password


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


def init_database():
    """스키마를 적용하고 DB가 비어 있을 때 초기 운영자 계정을 준비합니다."""
    from app.core.auth import password_hash

    DATABASE.parent.mkdir(parents=True, exist_ok=True)
    with connect() as db:
        db.executescript(SCHEMA.read_text())
        password = os.environ.get("AMR_OPERATOR_PASSWORD")
        if not db.execute("SELECT 1 FROM operators LIMIT 1").fetchone():
            if not password or not valid_operator_password(password):
                raise RuntimeError("Set AMR_OPERATOR_PASSWORD (12–256 characters).")
            salt = secrets.token_hex(16)
            db.execute(
                "INSERT INTO operators(operator_id, username, password_hash) VALUES (?, ?, ?)",
                ("op_01", os.environ.get("AMR_OPERATOR_USERNAME", "operator"),
                 salt + ":" + password_hash(password, salt)),
            )
