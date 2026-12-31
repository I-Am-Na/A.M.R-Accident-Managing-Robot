"""
===============================================================================
[파일 역할]    계약서 §3.1·3.2의 더미 로봇 왕복과 관제 푸시를 담당합니다.
[소속 파트]    web/backend / 통합 테스트 모드
[핵심 로직]    더미 보고와 관제 세션을 검증하고, 명령 중계와 상태·연결 종료를 알립니다.
[입출력 계약]
  - Input: /ws/robot/{robot_id}, 테스트 전용 토큰
  - Output: 중앙 명령, /ws/dashboard 푸시, SQLite 사건 이력
[의존성/참고]  FastAPI, Pydantic, SQLite, 인터페이스 계약 §3.1–3.2
===============================================================================
"""

import asyncio
import hmac
import os
import secrets
from datetime import datetime, timezone
from typing import Annotated, Literal

from fastapi import APIRouter, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import AwareDatetime, BaseModel, Field, TypeAdapter, ValidationError
from starlette.concurrency import run_in_threadpool

from app.core.auth import operator
from app.core.settings import DEMO
from app.db.database import connect, movement_blocked, now, record

router = APIRouter()
ROBOT_TEST = DEMO and os.environ.get("AMR_ROBOT_TEST") == "1"
TEST_TOKEN = os.environ.get("AMR_ROBOT_TEST_TOKEN", "")
ROBOTS = ("R1", "R2")
State = Literal["PRECHECK", "PATROL", "IDLE", "ASSESS", "EMERGENCY", "WARN",
                "EVAC", "HANDOVER", "RETURN", "DOCK", "SAFE_HOLD"]


class Pose(BaseModel):
    """공통 map 좌표계의 위치와 방향입니다."""
    x: float = Field(allow_inf_nan=False)
    y: float = Field(allow_inf_nan=False)
    yaw: float = Field(allow_inf_nan=False)


class Report(BaseModel):
    """로봇 보고에 공통으로 포함되는 출처와 발생 시각입니다."""
    robot_id: Literal["R1", "R2"]
    timestamp: AwareDatetime


class Telemetry(Report):
    """계약서의 위치·준비 상태·센서와 heartbeat입니다."""
    type: Literal["telemetry"]
    map_version: str = Field(min_length=1)
    state: State
    map_position: Pose
    localization_ok: bool
    is_docked: bool
    battery_pct: float = Field(ge=0, le=100)
    sensor_ok: bool
    warning_status: str
    latency_ms: float = Field(ge=0, allow_inf_nan=False)


class Incident(Report):
    """모의 사고 신고와 증거 좌표입니다."""
    type: Literal["incident_detected"]
    segment_id: str
    event_type: Literal["ACCIDENT", "NEAR_MISS"]
    map_position: Pose
    confidence: float = Field(ge=0, le=1)
    decision_reason: str


class MissionAck(Report):
    """계약에 정의된 임무별 접수·도착·실패 보고입니다."""
    type: Literal["mission_ack"]
    event_id: str
    mission: Literal["DISPATCH_EMERGENCY", "EVADE", "RETURN_DOCK", "SAFE_HOLD"]
    status: Literal["ACCEPTED", "ARRIVED", "FAILED"]
    detail: str


class EvadeSignal(Report):
    """R2 후방 접근 위험과 판단 근거입니다."""
    type: Literal["evade_signal"]
    event_id: str
    ttc_sec: float = Field(ge=0, allow_inf_nan=False)
    tte_sec: float = Field(ge=0, allow_inf_nan=False)
    approach_speed_mps: float = Field(allow_inf_nan=False)
    confidence: float = Field(ge=0, le=1)


class PersonCount(Report):
    """R1 인원 확인 및 대피 경로의 확인 여부입니다."""
    type: Literal["person_count"]
    event_id: str
    person_count: int | None = Field(ge=0, le=5)
    is_unknown: bool
    evac_path_safe: bool
    evac_guidance_issued: bool
    confidence: float = Field(ge=0, le=1)


MESSAGE = TypeAdapter(Annotated[
    Telemetry | Incident | MissionAck | EvadeSignal | PersonCount,
    Field(discriminator="type"),
])
robots: dict[str, WebSocket] = {}
dashboard: dict[WebSocket, None] = {}
telemetry: dict[str, Telemetry] = {}
open_incidents: set[str] = set()
movement_lock = asyncio.Lock()
movement_paused = asyncio.Event()
dashboard_push_lock = asyncio.Lock()


def allow_dummy(connection):
    """데모 및 로봇 테스트가 켜진 루프백에서만 테스트 토큰을 허용합니다."""
    token = connection.headers.get("x-amr-test-token", "")
    return (ROBOT_TEST and connection.client is not None
            and connection.client.host in {"127.0.0.1", "::1"}
            and len(TEST_TOKEN) >= 16 and hmac.compare_digest(token, TEST_TOKEN))


async def send_robot(robot_id, payload):
    """연결된 더미에 명령을 보내고 연결 단절 시 성공으로 처리하지 않습니다."""
    socket = robots.get(robot_id)
    if socket is not None:
        try:
            await socket.send_json(payload)
            return True
        except (RuntimeError, OSError, WebSocketDisconnect):
            return False
    return False


async def push(payload):
    """세션이 유효한 관제 구독자에게 타입이 붙은 JSON을 보냅니다."""
    async with dashboard_push_lock:
        for socket in tuple(dashboard):
            try:
                # 접속 후 로그인 갱신·로그아웃·만료가 생겨도 다음 푸시는 차단합니다.
                await run_in_threadpool(operator, socket)
                if socket in dashboard:
                    await socket.send_json(payload)
            except HTTPException:
                dashboard.pop(socket, None)
                try:
                    await socket.close(code=1008)
                except (RuntimeError, OSError, WebSocketDisconnect):
                    pass
            except (RuntimeError, OSError, WebSocketDisconnect):
                dashboard.pop(socket, None)


@router.websocket("/ws/dashboard")
async def dashboard_socket(socket: WebSocket):
    """인증된 브라우저의 시험용 관제 구독을 유지합니다."""
    try:
        if not ROBOT_TEST:
            raise HTTPException(404)
        await run_in_threadpool(operator, socket)
    except HTTPException:
        await socket.close(code=1008)
        return
    await socket.accept()
    dashboard[socket] = None
    try:
        async for _ in socket.iter_text():
            pass
    finally:
        dashboard.pop(socket, None)


def store_report(data, event_id, map_version=None):
    """이력·시각과 인원수 요약을 기록하고 사건이 없으면 False를 반환합니다."""
    payload = data.model_dump(mode="json")
    occurred_at = data.timestamp.astimezone(timezone.utc).isoformat(timespec="milliseconds")
    with connect() as db:
        if isinstance(data, Incident):
            pose = data.map_position
            db.execute(
                """INSERT INTO events
                   (event_id, segment_id, map_version, robot_id, event_type, timestamp,
                    map_x, map_y, map_yaw, confidence, decision_reason)
                   VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
                (event_id, data.segment_id, map_version, data.robot_id, data.event_type,
                 occurred_at, pose.x, pose.y, pose.yaw, data.confidence, data.decision_reason),
            )
            kind = "INCIDENT"
        elif not db.execute("SELECT 1 FROM events WHERE event_id = ?", (event_id,)).fetchone():
            return False
        elif isinstance(data, PersonCount):
            db.execute("UPDATE events SET person_count = ? WHERE event_id = ?", (data.person_count, event_id))
            kind = "PERSON_COUNT"
        else:
            kind = "MISSION_ACK" if isinstance(data, MissionAck) else "EVADE_SIGNAL"
        record(db, event_id, kind, payload, robot=data.robot_id, occurred_at=occurred_at)
    return True


async def handle_report(data):
    """더미의 보고를 PC 3 처리 경로에 태우고 회피는 이력 저장 전에 중계합니다."""
    if isinstance(data, Telemetry):
        telemetry[data.robot_id] = data
        await push({**data.model_dump(mode="json"), "type": "robot_state_update"})
        return True
    if isinstance(data, Incident):
        async with movement_lock:
            blocked = await run_in_threadpool(movement_blocked)
            states = [telemetry.get(robot_id) for robot_id in ROBOTS]
            if not all(states) or states[0].map_version != states[1].map_version:
                return False
            event_id = f"EVT-{datetime.now().strftime('%Y%m%d')}-{secrets.token_hex(4).upper()}"
            await run_in_threadpool(store_report, data, event_id, states[0].map_version)
            # 정지 중에도 사고 이력을 남기지만 목표와 이동 명령은 발행하지 않습니다.
            if not blocked:
                open_incidents.add(event_id)
                # 테스트 트랙의 목표점입니다. 실제 경로 계획과 안전 검증은 별도입니다.
                for target, role, offset in (("R1", "FRONT_SUPERVISOR", 0.5), ("R2", "REAR_GUARD", -2.0)):
                    pose = data.map_position.model_dump()
                    pose["x"] += offset
                    await send_robot(target, {"type": "dispatch_emergency", "event_id": event_id,
                                              "target_robot": target, "role": role, "target_pose": pose,
                                              "enable_warning": target == "R2"})
        await push({"type": "fsm_transition", "event_id": event_id,
                    "state": "SAFE_HOLD" if blocked else "EMERGENCY"})
        return True
    if isinstance(data, EvadeSignal):
        if data.robot_id != "R2":
            return False
        if data.event_id not in open_incidents:
            return False
        async with movement_lock:
            # 수동 정지와 겹친 회피는 전송하지 않습니다. 정상 회피는 DB 저장 전에 발행합니다.
            if data.event_id in open_incidents and not movement_paused.is_set():
                await send_robot("R1", {"type": "evade_command", "event_id": data.event_id,
                                        "timestamp": now(), "ttc_sec": data.ttc_sec,
                                        "action": "VERIFY_PERSON_AND_EVADE"})
    if isinstance(data, PersonCount):
        if data.robot_id != "R1" or data.is_unknown != (data.person_count is None):
            return False
        if data.evac_guidance_issued and (data.is_unknown or not data.evac_path_safe):
            return False
        if data.is_unknown and data.evac_path_safe:
            return False
    return await run_in_threadpool(store_report, data, data.event_id)


@router.websocket("/ws/robot/{robot_id}")
async def robot_socket(socket: WebSocket, robot_id: str):
    """경로와 본문 로봇 ID가 일치하는 유효한 시험용 연결만 처리합니다."""
    if not allow_dummy(socket) or robot_id not in ROBOTS or robot_id in robots:
        await socket.close(code=1008)
        return
    robots[robot_id] = socket
    try:
        await socket.accept()
        while True:
            data = MESSAGE.validate_json(await socket.receive_text())
            if data.robot_id != robot_id or not await handle_report(data):
                await socket.close(code=1008)
                return
    except ValidationError:
        await socket.close(code=1008)
    except WebSocketDisconnect:
        pass
    finally:
        robots.pop(robot_id, None)
        telemetry.pop(robot_id, None)
        # 관제에 같은 이벤트 종류로 최신 상태 무효화를 알립니다.
        await push({"type": "robot_state_update", "robot_id": robot_id, "connected": False,
                    "timestamp": now()})
