"""
===============================================================================
[파일 역할]    관제 인증·조회·수동 조작 REST를 제공합니다.
[소속 파트]    web/backend
[핵심 로직]    운영자 세션 검사 → 사건 조회 또는 이력 기록
[입출력 계약]
  - Input: 로그인, 사건 ID, 조작 페이로드
  - Output: 사건·스냅샷·공백·조작 응답
[의존성/참고]  FastAPI, Pydantic, 인터페이스 계약 §3.3
===============================================================================
"""

import hmac
import json
import logging
import secrets
import time

from fastapi import APIRouter, Depends, HTTPException, Request, Response
from pydantic import BaseModel, Field

from app.core.auth import digest, operator, password_hash
from app.core.settings import COOKIE, SESSION_SECONDS, valid_operator_password
from app.db.database import connect, now, record

router = APIRouter()
log = logging.getLogger("uvicorn.error")


class Login(BaseModel):
    username: str = Field(min_length=1, max_length=128)
    password: str = Field(min_length=1, max_length=256)


class Action(BaseModel):
    event_id: str = Field(min_length=1, max_length=128)
    operator_id: str = Field(min_length=1, max_length=128)
    note: str = Field(default="", max_length=1000)


@router.post("/api/auth/login")
def login(data: Login, request: Request, response: Response):
    """계정을 확인하고 세션 쿠키를 발급합니다. 실패 시 401을 반환합니다."""
    if not valid_operator_password(data.password):
        raise HTTPException(401, "계정 또는 비밀번호가 맞지 않습니다.")
    with connect() as db:
        row = db.execute("SELECT * FROM operators WHERE username = ?", (data.username,)).fetchone()
        salt, expected = row["password_hash"].split(":") if row else ("0" * 32, "0" * 128)
        if not hmac.compare_digest(password_hash(data.password, salt), expected) or not row:
            raise HTTPException(401, "계정 또는 비밀번호가 맞지 않습니다.")
        token = f"{int(time.time()) + SESSION_SECONDS}.{secrets.token_urlsafe(32)}"
        db.execute(
            "UPDATE operators SET session_token = ?, last_login_at = ? WHERE operator_id = ?",
            (digest(token), now(), row["operator_id"]),
        )
    response.set_cookie(COOKIE, token, max_age=SESSION_SECONDS, httponly=True,
                        samesite="strict", secure=request.url.scheme == "https")
    log.info("operator_login operator_id=%s", row["operator_id"])
    return {"operator_id": row["operator_id"], "username": row["username"], "role": row["role"]}


@router.get("/api/auth/session")
def session(user=Depends(operator)):
    """검증된 운영자 정보를 브라우저에 반환합니다."""
    return user


@router.post("/api/auth/logout")
def logout(request: Request, response: Response):
    """현재 쿠키에 해당하는 세션을 무효화하고 쿠키를 지웁니다."""
    token = request.cookies.get(COOKIE, "")
    with connect() as db:
        row = db.execute(
            "UPDATE operators SET session_token = NULL WHERE session_token = ? RETURNING operator_id",
            (digest(token),),
        ).fetchone()
    if row:
        log.info("operator_logout operator_id=%s", row["operator_id"])
    response.delete_cookie(COOKIE, httponly=True, samesite="strict", secure=request.url.scheme == "https")
    return {"ok": True}


@router.get("/api/events")
def events(user=Depends(operator)):
    """대표 증빙을 포함한 사건 목록을 최신 발생 순서로 반환합니다."""
    with connect() as db:
        rows = db.execute("SELECT * FROM events_with_evidence ORDER BY timestamp DESC, event_id DESC").fetchall()
    return [dict(row) for row in rows]


def lookup_event(db, event_id):
    """사건 ID의 요약을 조회하고 없는 사건에는 404를 반환합니다."""
    event = db.execute("SELECT * FROM events_with_evidence WHERE event_id = ?", (event_id,)).fetchone()
    if not event:
        raise HTTPException(404, "사건이 없습니다.")
    return dict(event)


@router.get("/api/events/{event_id}")
def event_detail(event_id: str, user=Depends(operator)):
    """사건 요약과 시간순 이력, 전체 스냅샷 메타데이터를 반환합니다."""
    with connect() as db:
        event = lookup_event(db, event_id)
        rows = db.execute(
            """SELECT h.*, s.evidence_ref FROM event_history h
               LEFT JOIN event_snapshots s ON s.history_id = h.history_id
               WHERE h.event_id = ? ORDER BY h.timestamp, h.history_id""",
            (event_id,),
        ).fetchall()
        snapshots = db.execute(
            """SELECT snapshot_id, history_id, robot_id, map_x, map_y, map_yaw,
                      confidence, decision_reason, evidence_ref
               FROM event_snapshots WHERE event_id = ? ORDER BY snapshot_id""",
            (event_id,),
        ).fetchall()
    history = [{**dict(row), "payload": json.loads(row["payload_json"])} for row in rows]
    return {**event, "history": history, "snapshots": [dict(row) for row in snapshots]}


@router.get("/api/snapshots/{id}")
def snapshot(id: int, user=Depends(operator)):
    """스냅샷 PK로 JPEG를 조회합니다. 없는 ID는 404로 처리합니다."""
    with connect() as db:
        row = db.execute("SELECT jpeg FROM event_snapshots WHERE snapshot_id = ?", (id,)).fetchone()
    return jpeg_response(row)


@router.get("/api/evidence/{history_id}", include_in_schema=False)
def legacy_snapshot(history_id: int, user=Depends(operator)):
    """옮기기 전에 저장된 evidence_ref의 이력 ID를 해석합니다."""
    with connect() as db:
        row = db.execute("SELECT jpeg FROM event_snapshots WHERE history_id = ?", (history_id,)).fetchone()
    return jpeg_response(row)


def jpeg_response(row):
    """SQLite JPEG 행을 바이너리 응답으로 변환합니다."""
    if not row:
        raise HTTPException(404, "증빙이 없습니다.")
    return Response(row["jpeg"], media_type="image/jpeg")


@router.get("/api/downtime")
def downtime(user=Depends(operator)):
    """감시 공백 기록을 시작 시각의 역순으로 조회합니다."""
    with connect() as db:
        return [dict(row) for row in db.execute("SELECT * FROM downtime_logs ORDER BY start_time DESC, log_id DESC")]


ACTIONS = {
    "evacuation-confirm": ("PENDING", "CONFIRMED", "대피 확인 기록"),
    "handover": ("CONFIRMED", "HANDED_OVER", "기관 인계 기록"),
    "close": ("HANDED_OVER", "HANDED_OVER", "종료 승인 기록 · 로봇 미연결"),
}


def record_action(action: str, data: Action, user):
    """운영자와 승인 순서를 확인한 뒤 현재 상태와 이력을 한 트랜잭션에 기록합니다."""
    with connect() as db:
        db.execute("BEGIN IMMEDIATE")
        event = lookup_event(db, data.event_id)
        held = db.execute(
            """SELECT 1 FROM event_history WHERE event_id = ? AND entry_type = 'OPERATOR_ACTION'
               AND json_extract(payload_json, '$.action') = 'safe-hold'""",
            (data.event_id,),
        ).fetchone()
        if event["resolution"] != "OPEN" or held:
            raise HTTPException(409, "종료 승인 또는 정지 요청이 이미 기록된 사건입니다.")
        if action == "safe-hold":
            message = "정지 요청 기록 · 로봇 미연결 / 정지 미확인"
        else:
            expected, next_status, message = ACTIONS[action]
            if event["evacuation_status"] != expected:
                raise HTTPException(409, "조작 순서가 현재 사건 상태와 맞지 않습니다.")
            db.execute(
                """UPDATE events SET evacuation_status = ?, operator_id = ?, approval_time = ?, resolution = ?
                   WHERE event_id = ?""",
                (next_status, user["operator_id"], now() if action == "close" else None,
                 "CLOSE_APPROVED" if action == "close" else "OPEN", data.event_id),
            )
        record(db, data.event_id, "OPERATOR_ACTION",
               {"action": action, "note": data.note, "message": message}, operator=user["operator_id"])
    return {"message": message}


class StartPatrol(BaseModel):
    """사고가 없는 출동 대기 상태에서도 운영자 요청을 받습니다."""
    operator_id: str = Field(min_length=1, max_length=128)
    event_id: str | None = Field(default=None, min_length=1, max_length=128)
    note: str = Field(default="", max_length=1000)


@router.post("/api/operator/start-patrol")
def start_patrol(data: StartPatrol, user=Depends(operator)):
    """연동 전에는 순찰 명령을 수락하지 않고 운영자에게 연결 상태를 알립니다."""
    if user["operator_id"] != data.operator_id:
        raise HTTPException(403, "조작 권한을 확인하세요.")
    raise HTTPException(409, "R1·R2 로봇 브릿지가 연결되지 않았습니다.")


@router.post("/api/operator/{action}")
def action(action: str, data: Action, user=Depends(operator)):
    """인증된 운영자의 수동 조작을 검증하고 SQLite에 기록합니다."""
    if user["operator_id"] != data.operator_id:
        raise HTTPException(403, "조작 권한을 확인하세요.")
    if action not in ACTIONS and action != "safe-hold":
        raise HTTPException(404, "지원하지 않는 조작입니다.")
    return record_action(action, data, user)
