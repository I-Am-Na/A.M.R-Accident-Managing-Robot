"""
===============================================================================
[파일 역할]    임시 PC 3에 더미 R1·R2를 연결해 계약과 저장을 검증합니다.
[소속 파트]    web/backend/tests
[핵심 로직]    독립 SQLite로 왕복·정지 복구·구독 폐기를 검증합니다.
[입출력 계약]
  - Input: 더미 보고·운영자 요청·JPEG multipart
  - Output: WS 명령·관제 푸시·DB 이력 검증 결과
[의존성/참고]  unittest, Uvicorn, websockets, 인터페이스 계약 §3
===============================================================================
"""

import asyncio
from http.cookiejar import CookieJar
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import time
import unittest
from urllib.error import HTTPError
from urllib.request import HTTPCookieProcessor, Request, build_opener
from unittest.mock import AsyncMock, patch

from fastapi import HTTPException
from pydantic import ValidationError
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosedError, InvalidStatus

from app.api import routes
from app.ws.robot_test import MESSAGE
from dummy_robot import ack, approach, incident, people, snapshot, telemetry

BACKEND = Path(__file__).resolve().parents[1]
CREDENTIALS = {"username": "operator", "password": "local-dummy-test-password"}
TOKEN = "local-dummy-test-token"
HEADERS = {"X-AMR-Test-Token": TOKEN}


class FixtureTest(unittest.TestCase):
    """공유 더미 메시지를 서버 실행 전 계약 모델과 대조합니다."""

    def test_valid_messages(self):
        """다섯 가지 로봇 보고와 UNKNOWN 인원 표현을 검증합니다."""
        inputs = [telemetry("R1", "IDLE"), incident(), ack("R2", "EVT-TEST", "DISPATCH_EMERGENCY"),
                  approach("EVT-TEST"), people("EVT-TEST", None)]
        for fixture in inputs:
            self.assertEqual(MESSAGE.validate_json(json.dumps(fixture)).type, fixture["type"])

    def test_invalid_messages(self):
        """필수값 부재, 잘못된 상태, 인원수 범위 위반을 거절합니다."""
        missing = telemetry("R1", "IDLE")
        del missing["map_position"]
        for fixture in (missing, telemetry("R1", "UNKNOWN_STATE"), people("EVT-TEST", 6)):
            with self.assertRaises(ValidationError):
                MESSAGE.validate_json(json.dumps(fixture))


class DummyRobotTest(unittest.IsolatedAsyncioTestCase):
    """실제 운영 DB와 포트를 건드리지 않는 HTTP·WS 계약 테스트입니다."""

    def setUp(self):
        """자식 서버에 임시 DB와 확보된 루프백 소켓을 전달합니다."""
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        with socket.socket() as listener:
            listener.bind(("127.0.0.1", 0))
            port = listener.getsockname()[1]
            self.http = f"http://127.0.0.1:{port}"
            self.ws = f"ws://127.0.0.1:{port}"
            self.cookies = CookieJar()
            self.client = build_opener(HTTPCookieProcessor(self.cookies))
            env = {**os.environ, "AMR_DB": str(Path(tmp.name) / "test.db"), "AMR_DEMO": "1",
                   "AMR_OPERATOR_USERNAME": CREDENTIALS["username"], "AMR_ROBOT_TEST": "1",
                   "AMR_ROBOT_TEST_TOKEN": TOKEN, "AMR_OPERATOR_PASSWORD": CREDENTIALS["password"]}
            fd = listener.fileno()
            server = subprocess.Popen([sys.executable, "-m", "uvicorn", "app.main:app",
                                       "--fd", str(fd), "--log-level", "warning"],
                                      cwd=BACKEND, env=env, pass_fds=(fd,))
        self.addCleanup(self.stop_server, server)
        for _ in range(60):
            if server.poll() is not None:
                self.fail("PC 3 테스트 서버가 시작 중 종료되었습니다.")
            try:
                self.request("/", raw=True)
                break
            except OSError:
                time.sleep(0.05)
        else:
            self.fail("PC 3 테스트 서버 시작 시간 초과")

    @staticmethod
    def stop_server(server):
        """테스트 종료 시 자식 서버를 종료합니다."""
        if server.poll() is None:
            server.terminate()
            try:
                server.wait(timeout=5)
            except subprocess.TimeoutExpired:
                server.kill()
                server.wait()

    def request(self, route, data=None, *, status=200, headers=None, raw=False):
        """실제 HTTP로 요청하고 응답 상태와 JSON 또는 바이트를 검사합니다."""
        body = json.dumps(data).encode() if isinstance(data, dict) else data
        request = Request(self.http + route, data=body, headers=headers or {"Content-Type": "application/json"})
        try:
            response = self.client.open(request, timeout=5)
        except HTTPError as error:
            response = error
        with response:
            result = response.read()
            self.assertEqual(status, response.status, result)
            return result if raw else json.loads(result)

    async def expect(self, socket, kind):
        """다음 WebSocket 프레임이 예상 타입인지 확인합니다."""
        message = json.loads(await asyncio.wait_for(socket.recv(), timeout=3))
        self.assertEqual(message["type"], kind, message)
        return message

    async def test_full_exchange(self):
        """순찰, 사고 배치, 회피, 인원, 증빙, 복귀 및 정지의 왕복을 검증합니다."""
        operator = self.request("/api/auth/login", CREDENTIALS)["operator_id"]
        initial_event = self.request("/api/events")[0]["event_id"]
        self.request("/api/operator/start-patrol", {"operator_id": operator}, status=409)
        cookie = "; ".join(f"{c.name}={c.value}" for c in self.cookies)
        async with (
            connect(self.ws + "/ws/dashboard", additional_headers={"Cookie": cookie}) as ui,
            connect(self.ws + "/ws/robot/R1", additional_headers=HEADERS) as r1,
            connect(self.ws + "/ws/robot/R2", additional_headers=HEADERS) as r2,
        ):
            for robot, link in (("R1", r1), ("R2", r2)):
                await link.send(json.dumps(telemetry(robot, "IDLE")))
                self.assertEqual((await self.expect(ui, "robot_state_update"))["robot_id"], robot)

            body = {"event_id": initial_event, "operator_id": operator, "note": "dummy test"}
            self.assertEqual(self.request("/api/operator/start-patrol", {**body, "event_id": None})["sent_to"], ["R1", "R2"])
            for robot, link in (("R1", r1), ("R2", r2)):
                self.assertEqual((await self.expect(link, "start_patrol"))["target_robot"], "ALL")
                await link.send(json.dumps(telemetry(robot, "PATROL")))
                await self.expect(ui, "robot_state_update")

            await r1.send(json.dumps(incident()))
            targets = [await self.expect(link, "dispatch_emergency") for link in (r1, r2)]
            event = targets[0]["event_id"]
            self.assertEqual([m["target_robot"] for m in targets], ["R1", "R2"])
            self.assertEqual(targets[1]["event_id"], event)
            self.assertAlmostEqual(targets[1]["target_pose"]["x"], 3.1)
            self.assertEqual((await self.expect(ui, "fsm_transition"))["state"], "EMERGENCY")
            await r1.send(json.dumps(ack("R1", event, "DISPATCH_EMERGENCY")))
            await r2.send(json.dumps(ack("R2", event, "DISPATCH_EMERGENCY")))
            started = time.monotonic()
            await r2.send(json.dumps(approach(event)))
            self.assertEqual((await self.expect(r1, "evade_command"))["event_id"], event)
            elapsed = time.monotonic() - started
            self.assertLessEqual(elapsed, 0.5)
            print(f"Loopback R2 -> PC 3 -> R1: {elapsed * 1000:.1f} ms")

            await r1.send(json.dumps(people(event, None)))
            await r1.send(json.dumps(telemetry("R1", "EVAC")))
            await self.expect(ui, "robot_state_update")
            self.assertIsNone(self.request("/api/events/" + event)["person_count"])
            await r1.send(json.dumps(people(event, 2)))
            await r1.send(json.dumps(telemetry("R1", "WARN")))
            await self.expect(ui, "robot_state_update")
            self.assertEqual(self.request("/api/events/" + event)["person_count"], 2)

            payload, mime, jpeg = snapshot(event)
            self.request("/api/events/snapshot", payload, status=403, headers={"Content-Type": mime})
            photo = self.request("/api/events/snapshot", payload, status=201,
                                 headers={**HEADERS, "Content-Type": mime})
            self.assertEqual((await self.expect(ui, "alert_snapshot"))["evidence_ref"], photo["evidence_ref"])
            self.assertEqual(self.request(photo["evidence_ref"], raw=True), jpeg)

            body["event_id"] = event
            self.request("/api/operator/close", body, status=409)
            for action in ("evacuation-confirm", "handover", "close"):
                self.request("/api/operator/" + action, body)
            for robot, link in (("R1", r1), ("R2", r2)):
                self.assertEqual((await self.expect(link, "return_dock"))["event_id"], event)
                await link.send(json.dumps(ack(robot, event, "RETURN_DOCK")))
                await link.send(json.dumps(telemetry(robot, "DOCK")))
                self.assertTrue((await self.expect(ui, "robot_state_update"))["is_docked"])

            detail = self.request("/api/events/" + event)
            self.assertEqual(detail["resolution"], "CLOSE_APPROVED")
            self.assertEqual(detail["snapshots"][0]["snapshot_id"], photo["snapshot_id"])
            history = detail["history"]
            for kind in ("INCIDENT", "EVADE_SIGNAL", "PERSON_COUNT", "SNAPSHOT", "OPERATOR_ACTION"):
                self.assertIn(kind, {x["entry_type"] for x in history})
            self.assertEqual(sum(x["entry_type"] == "MISSION_ACK" for x in history), 4)

            body["event_id"] = initial_event
            self.request("/api/operator/safe-hold", body)
            for robot, link in (("R1", r1), ("R2", r2)):
                self.assertEqual((await self.expect(link, "safe_hold"))["reason"], "OPERATOR_MANUAL_STOP")
                await link.send(json.dumps(telemetry(robot, "SAFE_HOLD")))
                await self.expect(ui, "robot_state_update")
            self.assertTrue(self.request("/api/events/" + initial_event)["safe_hold_active"])
            gaps = self.request("/api/downtime")
            self.assertEqual({gap["robot_id"] for gap in gaps}, {"R1", "R2"})
            self.assertTrue(all(gap["end_time"] is None for gap in gaps))
            pending_recover = asyncio.create_task(asyncio.to_thread(self.request, "/api/operator/recover", body))
            for link in (r1, r2):
                self.assertEqual((await self.expect(link, "recover_safe_hold"))["next_state"], "PRECHECK")
            await r1.send(json.dumps(telemetry("R1", "PRECHECK")))
            await self.expect(ui, "robot_state_update")
            self.assertFalse(pending_recover.done())
            self.assertTrue(self.request("/api/events/" + initial_event)["safe_hold_active"])
            self.assertTrue(all(gap["end_time"] is None for gap in self.request("/api/downtime")))
            await r2.send(json.dumps(telemetry("R2", "PRECHECK")))
            await self.expect(ui, "robot_state_update")
            result = await pending_recover
            self.assertEqual(result["sent_to"], ["R1", "R2"])
            self.assertIn("PRECHECK 확인", result["message"])
            self.assertFalse(self.request("/api/events/" + initial_event)["safe_hold_active"])
            self.assertTrue(all(gap["end_time"] is not None for gap in self.request("/api/downtime")))

    async def test_overlapping_holds_and_retry(self):
        """다른 사건 정지는 유지하고, 부분 확인된 마지막 복구는 재시도할 수 있습니다."""
        operator = self.request("/api/auth/login", CREDENTIALS)["operator_id"]
        first = self.request("/api/events")[0]["event_id"]
        second = self.request("/api/demo/events", {}, status=201)["event_id"]
        def action(event):
            return {"event_id": event, "operator_id": operator}

        cookie = "; ".join(f"{c.name}={c.value}" for c in self.cookies)
        async with (
            connect(self.ws + "/ws/dashboard", additional_headers={"Cookie": cookie}) as ui,
            connect(self.ws + "/ws/robot/R1", additional_headers=HEADERS) as r1,
            connect(self.ws + "/ws/robot/R2", additional_headers=HEADERS) as r2,
        ):
            robots = (("R1", r1), ("R2", r2))
            for event in (first, second):
                self.request("/api/operator/safe-hold", action(event))
                for _, link in robots:
                    await self.expect(link, "safe_hold")

            # 다른 사건 잠금이 남은 상태에서 전역 복구 명령을 받으면 다음 프레임 검사가 실패합니다.
            other_held = self.request("/api/operator/recover", action(first))
            self.assertNotIn("sent_to", other_held)
            self.assertFalse(self.request("/api/events/" + first)["safe_hold_active"])
            self.assertTrue(self.request("/api/events/" + second)["safe_hold_active"])
            for robot, link in robots:
                await link.send(json.dumps(telemetry(robot, "IDLE")))
                await self.expect(ui, "robot_state_update")
            self.request("/api/operator/start-patrol", {"operator_id": operator}, status=409)
            for operation in ("evacuation-confirm", "handover"):
                self.request("/api/operator/" + operation, action(first))
            self.request("/api/operator/close", action(first), status=409)
            self.assertEqual(self.request("/api/events/" + first)["resolution"], "OPEN")

            await r1.send(json.dumps(incident()))
            self.assertEqual((await self.expect(ui, "fsm_transition"))["state"], "SAFE_HOLD")
            await r1.send(json.dumps(telemetry("R1", "SAFE_HOLD")))
            await self.expect(ui, "robot_state_update")
            self.assertEqual(len(self.request("/api/events")), 3)
            await r2.send(json.dumps(telemetry("R2", "SAFE_HOLD")))
            await self.expect(ui, "robot_state_update")
            pending = asyncio.create_task(asyncio.to_thread(
                self.request, "/api/operator/recover", action(second), status=409,
            ))
            for _, link in robots:
                await self.expect(link, "recover_safe_hold")
            await r1.send(json.dumps(telemetry("R1", "PRECHECK")))
            await self.expect(ui, "robot_state_update")
            await pending
            self.assertTrue(self.request("/api/events/" + second)["safe_hold_active"])
            self.assertTrue(all(gap["end_time"] is None for gap in self.request("/api/downtime")))

            retry = asyncio.create_task(asyncio.to_thread(self.request, "/api/operator/recover", action(second)))
            await self.expect(r2, "recover_safe_hold")
            await r2.send(json.dumps(telemetry("R2", "PRECHECK")))
            await self.expect(ui, "robot_state_update")
            self.assertEqual((await retry)["sent_to"], ["R2"])
            self.assertFalse(self.request("/api/events/" + second)["safe_hold_active"])
            self.assertTrue(all(gap["end_time"] is not None for gap in self.request("/api/downtime")))

    async def test_disconnect_and_revoked_dashboard(self):
        """로봇 단절은 유효한 관제에 전달하고 폐기된 세션의 소켓은 닫습니다."""
        self.request("/api/auth/login", CREDENTIALS)
        cookie = "; ".join(f"{c.name}={c.value}" for c in self.cookies)
        async with connect(self.ws + "/ws/dashboard", additional_headers={"Cookie": cookie}) as ui:
            async with connect(self.ws + "/ws/robot/R1", additional_headers=HEADERS) as r1:
                await r1.send(json.dumps(telemetry("R1", "IDLE")))
                await self.expect(ui, "robot_state_update")
            disconnected = await self.expect(ui, "robot_state_update")
            self.assertEqual(disconnected["robot_id"], "R1")
            self.assertIs(disconnected["connected"], False)

            self.request("/api/auth/logout", {})
            self.request("/api/auth/login", CREDENTIALS)
            new_cookie = "; ".join(f"{c.name}={c.value}" for c in self.cookies)
            async with (
                connect(self.ws + "/ws/dashboard", additional_headers={"Cookie": new_cookie}) as new_ui,
                connect(self.ws + "/ws/robot/R2", additional_headers=HEADERS) as r2,
            ):
                await r2.send(json.dumps(telemetry("R2", "IDLE")))
                with self.assertRaises(ConnectionClosedError):
                    await asyncio.wait_for(ui.recv(), timeout=3)
                self.assertEqual((await self.expect(new_ui, "robot_state_update"))["robot_id"], "R2")

    async def test_reject_invalid_connections(self):
        """인증 없는 구독·로봇 연결과 경로 ID 위조를 거절합니다."""
        for path in ("/ws/dashboard", "/ws/robot/R1"):
            with self.assertRaises(InvalidStatus):
                async with connect(self.ws + path):
                    self.fail("Unauthenticated WebSocket accepted")
        async with connect(self.ws + "/ws/robot/R1", additional_headers=HEADERS) as r1:
            await r1.send(json.dumps(telemetry("R2", "IDLE")))
            with self.assertRaises(ConnectionClosedError):
                await r1.recv()


class RecoverySendTest(unittest.IsolatedAsyncioTestCase):
    """일부 소켓에 전송하지 못한 경로의 재시도 상태를 검증합니다."""

    async def test_partial_send_preserves_progress(self):
        """R1 발행 성공과 R2 전송 실패 후 R2만 재시도합니다."""
        data = routes.Action(event_id="EVT-TEST", operator_id="op_01")
        robots = {robot: SimpleNamespace(state="SAFE_HOLD") for robot in routes.ROBOTS}
        user = {"operator_id": data.operator_id}
        recoveries = []

        async def send(robot, _command):
            if robot == "R1":
                robots[robot].state = "PRECHECK"
                return True
            if sender.await_count == 2:
                return False
            robots[robot].state = "PRECHECK"
            return True

        def record_recovery(*args, **kwargs):
            recoveries.append((args, kwargs))
            return {"message": "복구"}

        sender = AsyncMock(side_effect=send)
        with patch.multiple(routes, telemetry=robots, recovery_sent=set(), send_robot=sender,
                            recovery_holds=lambda _event: {data.event_id}, record_action=record_recovery):
            with self.assertRaises(HTTPException) as failure:
                await routes.recover_dummy(data, user)
            self.assertEqual(failure.exception.status_code, 409)
            self.assertEqual(routes.recovery_sent, {"R1"})
            self.assertFalse(recoveries)
            result = await routes.recover_dummy(data, user)
            self.assertEqual(result["sent_to"], ["R2"])
            self.assertEqual([call.args[0] for call in sender.await_args_list], ["R1", "R2", "R2"])
            self.assertEqual(len(recoveries), 1)
