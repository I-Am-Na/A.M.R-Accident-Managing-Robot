"""
===============================================================================
[파일 역할]    실제 로봇 없이 재사용할 1단계 계약 페이로드를 만듭니다.
[소속 파트]    web/backend/tests
[핵심 로직]    로봇·사건·시각을 주입해 보고 및 스냅샷 입력을 구성합니다.
[입출력 계약]
  - Input: robot_id, event_id, 상태, ACK 유형
  - Output: 계약서 §3.1·3.3 JSON 객체와 JPEG multipart 본문
[의존성/참고]  Python 표준 라이브러리, 테스트용 JPEG
===============================================================================
"""

from datetime import datetime, timezone
import json
from pathlib import Path

POSE = {"x": 5.1, "y": 1.2, "yaw": 0.0}


def report(kind, robot, **fields):
    """계약의 공통 필드와 호출자가 넘긴 메시지별 필드를 합칩니다."""
    return {"type": kind, "robot_id": robot,
            "timestamp": datetime.now(timezone.utc).isoformat(timespec="milliseconds"), **fields}


def telemetry(robot, state):
    """위치와 센서가 정상인 R1 또는 R2 heartbeat를 반환합니다."""
    return report("telemetry", robot, map_version="test-v1", state=state, map_position=POSE,
                  localization_ok=True, is_docked=state in {"IDLE", "DOCK"}, battery_pct=84.5,
                  sensor_ok=True, warning_status="OFF", latency_ms=42)


def incident():
    """R1의 비정상 정차 사고 보고를 반환합니다."""
    return report("incident_detected", "R1", segment_id="POC-SEG-01", event_type="ACCIDENT",
                  map_position=POSE, confidence=0.93, decision_reason="abnormal_stop_gt_3s_lane_blocked")


def ack(robot, event_id, mission, status="ARRIVED"):
    """더미의 임무별 접수·도착·실패 보고를 반환합니다."""
    return report("mission_ack", robot, event_id=event_id, mission=mission,
                  status=status, detail="dummy_test")


def approach(event_id):
    """R2가 보내는 회피 신호를 반환합니다."""
    return report("evade_signal", "R2", event_id=event_id, ttc_sec=2.4, tte_sec=4.8,
                  approach_speed_mps=1.35, confidence=0.91)


def people(event_id, count):
    """확인된 인원수 또는 계약의 null/UNKNOWN 조합을 반환합니다."""
    return report("person_count", "R1", event_id=event_id, person_count=count,
                  is_unknown=count is None, evac_path_safe=count is not None,
                  evac_guidance_issued=False, confidence=0.92)


def snapshot(event_id):
    """동일 사건의 JSON 메타데이터와 JPEG를 multipart 본문으로 구성합니다."""
    jpeg = (Path(__file__).resolve().parents[1] / "app/db/demo-evidence.jpg").read_bytes()
    metadata = {"event_id": event_id, "robot_id": "R1", "event_type": "ACCIDENT",
                "map_position": POSE, "confidence": 0.93, "decision_reason": "dummy_test"}
    boundary = "AMR-fixture-boundary"
    body = (f"--{boundary}\r\nContent-Disposition: form-data; name=\"metadata\"\r\n\r\n"
            f"{json.dumps(metadata)}\r\n"
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"image\"; filename=\"demo.jpg\"\r\n"
            "Content-Type: image/jpeg\r\n\r\n").encode() + jpeg + f"\r\n--{boundary}--\r\n".encode()
    return body, f"multipart/form-data; boundary={boundary}", jpeg
