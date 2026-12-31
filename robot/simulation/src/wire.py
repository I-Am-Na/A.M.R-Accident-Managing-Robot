"""
===============================================================================
[파일 역할] 모의 시험에서 사용하는 ROS 격리 확인과 WebSocket 메시지 검사
[소속 파트] PC 1·2·3 공통 시험 코드
[핵심 로직] 이벤트 ID와 숫자·시각·동작 필드를 검사한다.
[입출력 계약] evade_signal 및 evade_command JSON 두 종류만 사용한다.
             계측용 시간과 처리 정보는 파일에만 남긴다.
[의존성/참고] 인터페이스 계약서 V1.1 §3.1
[실행 조건] 관제가 이미 발급한 사건 ID 하나를 모든 프로세스에 전달한다.
===============================================================================
"""

import json
import math
import os
from datetime import UTC, datetime
from pathlib import Path

URL = "ws://127.0.0.1:8000/ws/robot/"
ACTION = "VERIFY_PERSON_AND_EVADE"


def require_lab(robot):
    """단독 실행도 실물 DDS에 시험 명령을 만들지 않도록 ROS 초기화 전에 차단한다."""
    if (os.getenv("ROS_DOMAIN_ID") != {"R1": "82", "R2": "83"}[robot]
            or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or os.getenv("ROS_STATIC_PEERS") or os.getenv("ROS_DISCOVERY_SERVER")):
        raise RuntimeError("격리된 Gazebo 환경에서만 실행할 수 있습니다.")


def stamp():
    """UTC 오프셋을 포함한 밀리초 시각을 반환한다."""
    return datetime.now(UTC).isoformat(timespec="milliseconds")


def signal_for(event, row):
    """측정값을 그대로 전송한다. 반올림으로 임계값을 넘기지 않는다."""
    return {
        "type": "evade_signal",
        "robot_id": "R2",
        "event_id": event,
        "timestamp": stamp(),
        "ttc_sec": row["ttc_sec"],
        "tte_sec": row["tte_sec"],
        "approach_speed_mps": row["speed_mps"],
        "confidence": row["confidence"],
    }


def validate(msg, event, kind):
    """다른 사건, 비정상 수치, 잘못된 송신자와 미달 신호는 거부한다."""
    if (
        not isinstance(msg, dict)
        or msg.get("event_id") != event
        or not event
        or msg.get("type") != kind
    ):
        return False
    try:
        if datetime.fromisoformat(msg["timestamp"]).tzinfo is None:
            return False
        keys = ["ttc_sec"]
        if kind == "evade_signal":
            keys += ["tte_sec", "approach_speed_mps", "confidence"]
        if not all(
            type(msg[k]) in (int, float) and math.isfinite(msg[k]) and msg[k] >= 0
            for k in keys
        ):
            return False
        if kind == "evade_command":
            return msg["action"] == ACTION
        return (
            kind == "evade_signal"
            and msg["robot_id"] == "R2"
            and msg["approach_speed_mps"] > 0
            and 0 < msg["confidence"] <= 1
            and (msg["ttc_sec"] <= 3 or msg["tte_sec"] <= 5.5)
        )
    except (KeyError, ValueError, TypeError, OverflowError):
        return False


def trace(folder, name, **details):
    """로컬 단조 시각을 파일에 기록한다. 네트워크 규격에는 계측 필드를 붙이지 않는다."""
    Path(folder, name + ".json").write_text(
        json.dumps(dict(pid=os.getpid(), **details), indent=2, allow_nan=False)
    )
    print(name, details, flush=True)
