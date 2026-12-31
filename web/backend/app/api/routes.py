"""
===============================================================================
[파일 역할]    관제 인증·조회·수동 조작 REST를 제공합니다.
[소속 파트]    web/backend
[핵심 로직]    운영자 인증, 사건 조회, 전역 정지 검사와 재시도 가능한 더미 복구
[입출력 계약]
  - Input: 로그인, 사건 ID, 조작 페이로드
  - Output: 사건·스냅샷·공백·조작 응답
[의존성/참고]  FastAPI, Pydantic, 인터페이스 계약 §3.3
===============================================================================
"""

import asyncio
import hmac
import json
import logging
import secrets
import time

from fastapi import APIRouter, Depends, File, Form, HTTPException, Request, Response, UploadFile
from pydantic import BaseModel, Field, ValidationError
from starlette.concurrency import run_in_threadpool
from typing import Literal

from app.core.auth import digest, operator, password_hash
from app.core.settings import COOKIE, DEMO, SESSION_SECONDS, valid_operator_password
from app.db.database import active_holds, connect, movement_blocked, now, record, seed_demo
from app.ws.robot_test import (
    Pose, ROBOT_TEST, ROBOTS, allow_dummy, movement_lock, movement_paused, open_incidents, push, send_robot, telemetry,
)

router = APIRouter()
log = logging.getLogger("uvicorn.error")
recovery_lock = asyncio.Lock()
recovery_sent: set[str] = set()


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
    # 데모 PIN은 같은 컴퓨터에서만 허용합니다.
    local_demo = DEMO and request.client is not None and request.client.host in {"127.0.0.1", "::1"}
    if not valid_operator_password(data.password, allow_demo_pin=local_demo):
        raise HTTPException(401, "계정 또는 비밀번호가 맞지 않습니다.")
    with connect() as db:
        row = db.execute("SELECT * FROM operators WHERE username = ?", (data.username,)).fetchone()
        salt, expected = row["password_hash"].split(":") if row else ("0" * 32, "0" * 128)
        if not hmac.compare_digest(password_hash(data.password, salt), expected) or not row:
            raise HTTPException(401, "계정 또는 비밀번호가 맞지 않습니다.")
        token = f"{int(time.time()) + SESSION_SECONDS}.{secrets.token_urlsafe(32)}"
        # 비밀번호 확인 뒤 재설정이 끝났다면 기존 해시로 세션을 발급하지 않습니다.
        updated = db.execute(
            """UPDATE operators SET session_token = ?, last_login_at = ?
               WHERE operator_id = ? AND password_hash = ?""",
            (digest(token), now(), row["operator_id"], row["password_hash"]),
        )
        if updated.rowcount != 1:
            raise HTTPException(401, "계정 또는 비밀번호가 맞지 않습니다.")
    response.set_cookie(COOKIE, token, max_age=SESSION_SECONDS, httponly=True,
                        samesite="strict", secure=request.url.scheme == "https")
    log.info("operator_login operator_id=%s", row["operator_id"])
    return {"operator_id": row["operator_id"], "username": row["username"], "role": row["role"], "demo": DEMO}


@router.get("/api/auth/session")
def session(user=Depends(operator)):
    """검증된 운영자와 데모 사용 여부를 브라우저에 반환합니다."""
    return {**user, "demo": DEMO}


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
        rows = db.execute("SELECT * FROM events_with_evidence ORDER BY julianday(timestamp) DESC, event_id DESC").fetchall()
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
        held = safe_hold_active(db, event_id)
        rows = db.execute(
            """SELECT h.*, s.evidence_ref FROM event_history h
               LEFT JOIN event_snapshots s ON s.history_id = h.history_id
               WHERE h.event_id = ? ORDER BY julianday(h.timestamp), h.history_id""",
            (event_id,),
        ).fetchall()
        snapshots = db.execute(
            """SELECT snapshot_id, history_id, robot_id, map_x, map_y, map_yaw,
                      confidence, decision_reason, evidence_ref
               FROM event_snapshots WHERE event_id = ? ORDER BY snapshot_id""",
            (event_id,),
        ).fetchall()
    history = [{**dict(row), "payload": json.loads(row["payload_json"])} for row in rows]
    return {**event, "safe_hold_active": held, "history": history, "snapshots": [dict(row) for row in snapshots]}


class SnapshotMetadata(BaseModel):
    """계약서 §3.3의 스냅샷 multipart JSON 필드입니다."""
    event_id: str = Field(min_length=1, max_length=128)
    robot_id: Literal["R1", "R2"]
    event_type: Literal["ACCIDENT", "NEAR_MISS"]
    map_position: Pose
    confidence: float = Field(ge=0, le=1)
    decision_reason: str = Field(min_length=1, max_length=512)


def save_snapshot(data: SnapshotMetadata, jpeg: bytes):
    """이력과 동일 사건의 JPEG를 한 트랜잭션으로 저장하고 조회 경로를 반환합니다."""
    with connect() as db:
        event = lookup_event(db, data.event_id)
        if event["event_type"] != data.event_type:
            raise HTTPException(409, "증빙과 사건 유형이 다릅니다.")
        history_id = record(db, data.event_id, "SNAPSHOT", {"message": "더미 로봇 증빙 저장"}, robot=data.robot_id)
        pose = data.map_position
        snapshot_id = db.execute(
            """INSERT INTO event_snapshots
               (event_id, history_id, robot_id, map_x, map_y, map_yaw, confidence, decision_reason, evidence_ref, jpeg)
               VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
            (data.event_id, history_id, data.robot_id, pose.x, pose.y, pose.yaw, data.confidence,
             data.decision_reason, f"pending:{history_id}", jpeg),
        ).lastrowid
        evidence_ref = f"/api/snapshots/{snapshot_id}"
        db.execute("UPDATE event_snapshots SET evidence_ref = ? WHERE snapshot_id = ?", (evidence_ref, snapshot_id))
    return {**data.model_dump(), "snapshot_id": snapshot_id, "evidence_ref": evidence_ref}


@router.post("/api/events/snapshot", status_code=201)
async def upload_snapshot(request: Request, image: UploadFile = File(), metadata: str = Form()):
    """로컬 더미 업로드를 검증하고 커밋된 증빙만 관제에 알립니다."""
    if not allow_dummy(request):
        raise HTTPException(403, "더미 로봇 업로드 권한이 없습니다.")
    try:
        data = SnapshotMetadata.model_validate_json(metadata)
    except ValidationError as error:
        raise HTTPException(422, "스냅샷 메타데이터가 계약과 맞지 않습니다.") from error
    limit = 2 * 1024 * 1024
    jpeg = await image.read(limit + 1)
    if len(jpeg) > limit:
        raise HTTPException(413, "사진이 2 MiB 제한을 넘습니다.")
    if image.content_type != "image/jpeg" or not (jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9")):
        raise HTTPException(415, "JPEG 파일이 필요합니다.")
    result = await run_in_threadpool(save_snapshot, data, jpeg)
    await push({"type": "alert_snapshot", **result})
    return result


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
        return [dict(row) for row in db.execute("SELECT * FROM downtime_logs ORDER BY julianday(start_time) DESC, log_id DESC")]


@router.post("/api/demo/events", status_code=201)
def new_demo(user=Depends(operator)):
    """데모 모드에서 새 모의 사건을 만들고 사건 ID를 반환합니다."""
    if not DEMO:
        raise HTTPException(404)
    with connect() as db:
        return {"event_id": seed_demo(db)}


ACTIONS = {
    "evacuation-confirm": ("PENDING", "CONFIRMED", "대피 확인 기록"),
    "handover": ("CONFIRMED", "HANDED_OVER", "기관 인계 기록"),
    "close": ("HANDED_OVER", "HANDED_OVER", "종료 승인 기록 · 로봇 미연결"),
}


def safe_hold_active(db, event_id: str) -> bool:
    """마지막 정지·복구 조작을 기록 순서로 읽어 현재 관제 정지 상태를 반환합니다."""
    row = db.execute(
        """SELECT json_extract(payload_json, '$.action') AS action
           FROM event_history WHERE event_id = ? AND entry_type = 'OPERATOR_ACTION'
             AND json_extract(payload_json, '$.action') IN ('safe-hold', 'recover')
           ORDER BY history_id DESC LIMIT 1""",
        (event_id,),
    ).fetchone()
    return row is not None and row["action"] == "safe-hold"


def record_hold_downtime(db, action: str, event_id: str, timestamp: str):
    """관제 수동 정지로 중단된 두 로봇 채널의 공백 시작·종료 시각을 기록합니다."""
    if action == "safe-hold":
        db.executemany(
            """INSERT INTO downtime_logs (robot_id, event_id, reason, start_time)
               VALUES (?, ?, 'SAFE_HOLD', ?)
               ON CONFLICT (robot_id, reason) WHERE end_time IS NULL DO NOTHING""",
            [(robot, event_id, timestamp) for robot in ("R1", "R2")],
        )
    elif action == "recover" and not active_holds(db):
        # 다른 사건의 정지가 유지되거나 관제 이력이 없는 공백은 닫지 않습니다.
        db.execute(
            """UPDATE downtime_logs SET end_time = MAX(start_time, ?)
               WHERE reason = 'SAFE_HOLD' AND end_time IS NULL
                 AND EXISTS (
                     SELECT 1 FROM event_history h WHERE h.event_id = downtime_logs.event_id
                       AND h.timestamp = downtime_logs.start_time AND h.entry_type = 'OPERATOR_ACTION'
                       AND json_extract(h.payload_json, '$.action') = 'safe-hold'
                 )""",
            (timestamp,),
        )


def record_action(action: str, data: Action, user, *, recovery_message: str | None = None):
    """운영자와 승인 순서를 확인한 뒤 현재 상태와 이력을 한 트랜잭션에 기록합니다."""
    with connect() as db:
        db.execute("BEGIN IMMEDIATE")
        event = lookup_event(db, data.event_id)
        held = safe_hold_active(db, data.event_id)
        if event["resolution"] != "OPEN":
            raise HTTPException(409, "종료 승인된 사건입니다.")
        if action == "recover":
            if not held:
                raise HTTPException(409, "현재 관제 정지 상태가 아닙니다.")
            message = recovery_message or "관제 정지 해제 기록 · 로봇 미연결"
        elif held:
            raise HTTPException(409, "관제 정지 해제 후 조작할 수 있습니다.")
        elif action == "safe-hold":
            message = "정지 요청 기록 · 로봇 미연결 / 정지 미확인"
        else:
            if action == "close" and active_holds(db):
                raise HTTPException(409, "다른 사건의 관제 정지 해제 후 복귀할 수 있습니다.")
            expected, next_status, message = ACTIONS[action]
            if event["evacuation_status"] != expected:
                raise HTTPException(409, "조작 순서가 현재 사건 상태와 맞지 않습니다.")
            db.execute(
                """UPDATE events SET evacuation_status = ?, operator_id = ?, approval_time = ?, resolution = ?
                   WHERE event_id = ?""",
                (next_status, user["operator_id"], now() if action == "close" else None,
                 "CLOSE_APPROVED" if action == "close" else "OPEN", data.event_id),
            )
        timestamp = now()
        record(db, data.event_id, "OPERATOR_ACTION",
               {"action": action, "note": data.note, "message": message},
               operator=user["operator_id"], occurred_at=timestamp)
        record_hold_downtime(db, action, data.event_id, timestamp)
    return {"message": message}


class StartPatrol(BaseModel):
    """사고가 없는 출동 대기 상태에서도 운영자 요청을 받습니다."""
    operator_id: str = Field(min_length=1, max_length=128)
    event_id: str | None = Field(default=None, min_length=1, max_length=128)
    note: str = Field(default="", max_length=1000)


@router.post("/api/operator/start-patrol")
async def start_patrol(data: StartPatrol, user=Depends(operator)):
    """더미 R1·R2가 준비된 경우에만 순찰 시작을 전송합니다."""
    if user["operator_id"] != data.operator_id:
        raise HTTPException(403, "조작 권한을 확인하세요.")
    async with movement_lock:
        if await run_in_threadpool(movement_blocked):
            raise HTTPException(409, "모든 사건의 관제 정지 해제 후 순찰을 시작할 수 있습니다.")
        if not ROBOT_TEST or any(robot not in telemetry for robot in ROBOTS):
            raise HTTPException(409, "R1·R2 모두 관제 서버에 연결되어야 순찰을 시작할 수 있습니다.")
        if not all(telemetry[robot].state == "IDLE" and telemetry[robot].localization_ok
                   and telemetry[robot].sensor_ok for robot in ROBOTS):
            raise HTTPException(409, "R1·R2의 출동 대기 상태를 확인하세요.")
        command = {"type": "start_patrol", "target_robot": "ALL",
                   "operator_id": user["operator_id"], "timestamp": now()}
        sent = [robot for robot in ROBOTS if await send_robot(robot, command)]
        if len(sent) != len(ROBOTS):
            raise HTTPException(409, "일부 로봇에 순찰 시작을 전송하지 못했습니다. 수신 상태를 확인하세요.")
        return {"message": "순찰 시작 전송 · 로봇 상태에서 순찰 전환을 확인하세요.", "sent_to": sent}


def recovery_holds(event_id: str):
    """복구 대상이 열린 정지 사건인지 확인하고 현재 정지 사건 집합을 반환합니다."""
    with connect() as db:
        event = lookup_event(db, event_id)
        held = active_holds(db)
    if event_id not in held or event["resolution"] != "OPEN":
        raise HTTPException(409, "현재 관제 정지 상태가 아닙니다.")
    return held


async def recover_dummy(data: Action, user):
    """마지막 정지만 전역 복구하며, 일부 송신·보고 후 실패하면 같은 정지를 재시도합니다."""
    async with recovery_lock:
        async with movement_lock:
            held = await run_in_threadpool(recovery_holds, data.event_id)
            if len(held) > 1:
                return await run_in_threadpool(
                    record_action, "recover", data, user,
                    recovery_message="사건 관제 정지 해제 · 다른 사건 정지 유지",
                )
            attempt = recovery_sent
            if not all(
                robot in telemetry and (telemetry[robot].state == "SAFE_HOLD"
                                       or (robot in attempt and telemetry[robot].state == "PRECHECK"))
                for robot in ROBOTS
            ):
                raise HTTPException(409, "더미 로봇의 정지 상태를 확인하세요.")
            command = {"type": "recover_safe_hold", "next_state": "PRECHECK",
                       "operator_id": user["operator_id"], "timestamp": now()}
            completed = {robot for robot in ROBOTS if robot in attempt and telemetry[robot].state == "PRECHECK"}
            sent = []
            for robot in ROBOTS:
                if robot not in completed and await send_robot(robot, command):
                    attempt.add(robot)
                    sent.append(robot)
            if len(completed) + len(sent) != len(ROBOTS):
                raise HTTPException(409, "두 더미 모두에 복구 명령이 전달되지 않았습니다.")

        # 기다리는 동안 새 긴급 정지를 받을 수 있고, 새 정지는 이전 복구 확인을 무효화합니다.
        try:
            async with asyncio.timeout(1):
                while attempt is recovery_sent:
                    if all(robot in telemetry and telemetry[robot].state == "PRECHECK" for robot in ROBOTS):
                        break
                    await asyncio.sleep(0.01)
        except TimeoutError as error:
            raise HTTPException(409, "더미 복구 결과를 확인하지 못했습니다.") from error

        async with movement_lock:
            if (attempt is not recovery_sent or not all(
                robot in telemetry and telemetry[robot].state == "PRECHECK" for robot in ROBOTS
            )):
                raise HTTPException(409, "정지 상태가 바뀌었습니다. 더미 상태를 확인하고 복구를 다시 요청하세요.")
            result = await run_in_threadpool(
                record_action, "recover", data, user,
                recovery_message="관제 정지 해제 기록 · 더미 R1·R2 PRECHECK 확인",
            )
            attempt.clear()
            movement_paused.clear()
            return {**result, "sent_to": sent}


@router.post("/api/operator/{action}")
async def action(action: str, data: Action, user=Depends(operator)):
    """조작을 저장하고 테스트 모드에서는 더미에게만 계약 명령을 전달합니다."""
    global recovery_sent
    if user["operator_id"] != data.operator_id:
        raise HTTPException(403, "조작 권한을 확인하세요.")
    if ROBOT_TEST and action == "recover":
        return await recover_dummy(data, user)
    if action not in ACTIONS and action not in {"safe-hold", "recover"}:
        raise HTTPException(404, "지원하지 않는 조작입니다.")
    async with movement_lock:
        result = await run_in_threadpool(record_action, action, data, user)
        if ROBOT_TEST and action in {"close", "safe-hold"}:
            if action == "safe-hold":
                recovery_sent = set()
                movement_paused.set()
                command = {"type": "safe_hold", "reason": "OPERATOR_MANUAL_STOP"}
            else:
                open_incidents.discard(data.event_id)
                command = {"type": "return_dock", "event_id": data.event_id, "operator_id": user["operator_id"]}
            command["timestamp"] = now()
            sent = [robot for robot in ROBOTS if await send_robot(robot, command)]
            if sent:
                result = {"message": "조작 기록 · 더미 명령 전송 / 실행 결과 미확인", "sent_to": sent}
        return result
