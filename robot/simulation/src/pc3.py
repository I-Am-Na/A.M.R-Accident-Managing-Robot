"""
===============================================================================
[파일 역할] 중앙 관제의 회피 신호 중계 동작만 재현한다.
[소속 파트] 모의 PC 3 · ROS 미사용
[핵심 로직] R2 수신 → 유효성 검사 → R1 우선 전송 → 계측 저장·연결 종료 표시
[입출력 계약] 127.0.0.1:8000/ws/robot/{robot_id}
             evade_signal을 중계하고 시험기 요청에 따라 R2에 return_dock을 보낸다.
[의존성/참고] websockets 14.2, 계약 V1.1 §3.1
[실행 조건] 한 사건의 두 연결만 열며 실제 DB·관제 서비스에는 접속하지 않는다.
===============================================================================
"""

import json
import sys
import time
from pathlib import Path
from threading import Lock

from websockets.exceptions import ConnectionClosed
from websockets.sync.server import serve
from wire import ACTION, stamp, trace, validate


def main(folder, event):
    """동일 사건의 최초 신호만 중계한다. 연결의 로봇 역할과 사건 번호를 확인한다."""
    clients = {}
    lock = Lock()
    sent = False

    def relay(ws):
        """로컬 역할별 연결을 유지하고 유효한 R2 신호만 R1에 전달한다."""
        nonlocal sent
        path = ws.request.path
        role = path.split("/")[-1]
        with lock:
            if (
                role not in ("R1", "R2")
                or path != "/ws/robot/" + role
                or role in clients
            ):
                ws.close(1008)
                return
            clients[role] = ws
            (folder / (role + ".ready")).touch()
        try:
            while True:
                # 시험기에서 누른 가상 승인 버튼을 읽는다. WS에는 계약 메시지만 전송한다.
                if role == "R2":
                    for key, ref in (("wrong", event + "-OTHER"), ("approve", event)):
                        request = folder / (key + ".request")
                        if request.exists():
                            request.unlink()
                            command = {
                                "type": "return_dock",
                                "event_id": ref,
                                "operator_id": "op_lab",
                                "timestamp": stamp(),
                            }
                            ws.send(json.dumps(command))
                            trace(
                                folder,
                                key,
                                command=command,
                                send_ns=time.monotonic_ns(),
                            )
                try:
                    raw = ws.recv(timeout=0.025)
                except TimeoutError:
                    continue
                received = time.monotonic_ns()
                try:
                    msg = json.loads(raw)
                except ValueError:
                    continue
                if role != "R2" or sent or not validate(msg, event, "evade_signal"):
                    continue
                command = {
                    "type": "evade_command",
                    "event_id": event,
                    "timestamp": stamp(),
                    "ttc_sec": msg["ttc_sec"],
                    "action": ACTION,
                }
                clients["R1"].send(json.dumps(command, allow_nan=False))
                sent = True
                trace(
                    folder,
                    "pc3",
                    receive_ns=received,
                    forward_ns=time.monotonic_ns(),
                    received=msg,
                    forwarded=command,
                )
        except ConnectionClosed:
            return
        finally:
            with lock:
                clients.pop(role, None)
                (folder / (role + ".closed")).touch()

    with serve(relay, "127.0.0.1", 8000, compression=None, max_size=8192) as server:
        (folder / "server.ready").touch()
        server.serve_forever()


if __name__ == "__main__":
    main(Path(sys.argv[1]), sys.argv[2])
