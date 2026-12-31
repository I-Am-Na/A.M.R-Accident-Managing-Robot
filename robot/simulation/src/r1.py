"""
===============================================================================
[파일 역할] R1 수신 전용 모의 클라이언트
[소속 파트] 로컬 PC 1 시험 대역
[핵심 로직] 동일 사건의 회피 명령 수신과 단조 시각 기록
[입출력 계약] /ws/robot/R1 에서 evade_command를 받는다.
             주행·부저 명령은 전혀 발행하지 않는다.
[의존성/참고] websockets 14.2, 계약 V1.1 §3.1
[실행 조건] 로컬 모의 관제에만 접속한다.
===============================================================================
"""

import json
import sys
import time

from websockets.sync.client import connect
from wire import URL, trace, validate


def listen(folder, event):
    """검증한 최초 명령만 기록하며 중복 수신은 시험 실패로 처리한다."""
    with connect(URL + "R1", compression=None) as client:
        seen = False
        for raw in client:
            received = time.monotonic_ns()
            msg = json.loads(raw)
            if not validate(msg, event, "evade_command") or seen:
                raise RuntimeError("R1 수신 명령 오류 또는 중복")
            trace(folder, "r1", receive_ns=received, received=msg)
            seen = True


if __name__ == "__main__":
    listen(sys.argv[1], sys.argv[2])
