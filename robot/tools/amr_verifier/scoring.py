"""
=============================================================================
[파일 역할] 모의 주행과 실물 기록을 공통 기준으로 판정한다.
[소속 파트] robot / tools / amr_verifier
[핵심 로직] 원문 대조 → 단위 변환 → 기준 검사 → 누락 구분
[입출력 계약] 입력은 시나리오와 회차별 측정값이다.
             출력은 각 지표와 PASS, FAIL 또는 미검증이다.
[의존성/참고] 시간은 초, 지연은 ms, 지도 좌표는 m
             인터페이스 계약 V1.1 §2·3.1, SDD §4.3
[실행 조건] 실물은 관측 전용이며 모의 주행은 로컬 도메인 82·83에 한정한다.
=============================================================================
"""

import json
import math
from itertools import pairwise

from runner import CASES

WARN = [[1040, 280], [680, 280]]
EVAC = [[760 + 115 * min(i, 16 - i), 40] for i in range(16)]
ROBOTS = ("R1", "R2")


def pattern(notes):
    """음표의 주파수와 길이가 일치할 때만 일반 또는 긴급 경고를 반환한다."""
    return "WARN" if notes == WARN else "EVAC" if notes == EVAC else "UNKNOWN"


def read(p):
    """비정상 수치가 비교나 JSON 출력에서 사라지지 않게 한다."""

    def reject(value):
        """JSON 표준 밖의 숫자가 들어오면 즉시 실패시킨다."""
        raise ValueError("유효하지 않은 JSON 수치 " + value)

    return json.loads(p.read_text(), parse_constant=reject)


def finite(v):
    """불리언과 무한대, NaN을 제외한 수만 인정한다."""
    return type(v) in (float, int) and math.isfinite(v)


def relay_ok(event, s, received, forwarded, command):
    """두 연결의 실제 메시지와 관제의 송수신 기록을 각각 대조한다."""
    return (
        bool(event)
        and s == received
        and command == forwarded
        and s.get("event_id") == event == command.get("event_id")
        and s.get("type") == "evade_signal"
        and s.get("robot_id") == "R2"
        and command.get("type") == "evade_command"
        and command.get("action") == "VERIFY_PERSON_AND_EVADE"
        and command.get("ttc_sec") == s.get("ttc_sec")
    )


def from_gazebo(path, case):
    """시험기 자체 합격 여부 외에도 사건 번호, 음표, 배치와 전달 시각을 원자료에서 다시 계산한다."""

    def get(k):
        """이 회차에서 지정한 이름의 원자료를 읽는다."""
        return read(path / (k + ".json"))

    r = get("result")
    full = case == "full"
    if (
        r["case"] != ("approach" if full else case)
        or full != (path / "navigation.json").exists()
    ):
        raise ValueError("시나리오 불일치")
    ok, wrong = get("approve"), get("wrong")
    event = ok["command"]["event_id"]
    audio = get("audio")
    raw = r["audio"]
    d = {
        "case": case,
        "source": "Gazebo",
        "event": event,
        "fixture": r["passed"] is True and raw["passed"] is True,
        "approved": raw["approved_s"],
        "observed": raw["quiet_s"],
        "post": sum(e["receive_ns"] >= ok["send_ns"] for e in audio),
        "wrong": wrong["command"]["event_id"] != event
        and any(wrong["send_ns"] < e["receive_ns"] < ok["send_ns"] for e in audio),
        "audio": [[e["sim_s"], pattern(e["notes"])] for e in audio],
        "speed": r.get("estimated_speed_mps"),
        "truth_ttc": r.get("truth_ttc_s"),
        "signal_count": r["signals"],
    }
    if (
        ok["command"]["type"] != "return_dock"
        or not ok["command"]["operator_id"]
        or not event
    ):
        raise ValueError("승인 정보 오류")
    if full:
        n = get("navigation")
        d.update(
            start=n["detected_s"],
            arrival={},
            target={},
            pose={},
            car=n["incident"],
            clearance=min(n["min_car_clearance_m"].values()),
            cancel=True,
        )
        d["fixture"] &= n["passed"] is True
        for robot in ROBOTS:
            ack = n["acks"][robot]
            d["fixture"] &= [m["status"] for _, m in ack] == [
                "ACCEPTED",
                "ARRIVED",
            ] and all(m["event_id"] == event and m["robot_id"] == robot for _, m in ack)
            d["arrival"][robot] = ack[-1][0]
            d["target"][robot] = n["results"][robot]["target"]
            d["pose"][robot] = n["results"][robot]["gazebo_pose"][:2]
            d["cancel"] &= next(iter(n["goals"][robot].values())) == 5
    present = [(path / (k + ".json")).exists() for k in ("r2", "pc3", "r1")]
    if any(present):
        s, p, c = get("r2"), get("pc3"), get("r1")
        d.update(
            signal=s["sent"],
            linked=relay_ok(
                event, s["sent"], p["received"], p["forwarded"], c["received"]
            )
            and s["frame_ns"] <= s["send_ns"] <= p["receive_ns"] <= c["receive_ns"],
            delay=(c["receive_ns"] - s["frame_ns"]) / 1e6,
            relay=(c["receive_ns"] - s["send_ns"]) / 1e6,
            switch=next(
                (
                    (e["receive_ns"] - s["frame_ns"]) / 1e6
                    for e in audio
                    if pattern(e["notes"]) == "EVAC"
                ),
                None,
            ),
        )
    if bool(r["signals"]) != all(present):
        d["fixture"] = False
    return d


def evaluate(d):
    """개별 측정에 PASS, FAIL, 미검증을 적용한다. 누락된 필수 검사는 종합 통과를 차단한다."""
    case = d["case"]
    if case not in CASES:
        raise ValueError(case)
    checks = []
    metrics = {}

    def check(title, value, rule, valid):
        """각 항목의 측정값, 기준과 판정 결과를 추가한다."""
        state = "미검증" if valid is None else "PASS" if valid else "FAIL"
        checks.append(
            [title, str(value) if value is not None else "자료 없음", rule, state]
        )

    def bound(key, title, value, low, high, rule, unit, dec=2):
        """허용 구간 양끝을 포함해 비교하며 누락값은 미검증으로 기록한다."""
        if value is not None and not finite(value):
            raise ValueError(title + " 수치 오류")
        metrics[key] = value
        check(
            title,
            None if value is None else f"{value:.{dec}f} {unit}",
            rule,
            None if value is None else low - 1e-8 <= value <= high + 1e-8,
        )

    def test(title, key, rule):
        """관측한 참·거짓과 자료 누락을 구분한다."""
        value = d.get(key)
        check(title, {True: "확인", False: "불일치", None: None}[value], rule, value)

    if "fixture" in d:
        test("기존 시험기", "fixture", "경로·센서·경고 검증 통과")
    if "capture" in d:
        test("수집 상태", "capture", "사건·로봇·시계 확인")
    if "mission" in d:
        test("비상 배치 응답", "mission", "배치 실패 없음")
    if "wrong" in d:
        test("다른 사건 승인", "wrong", "경고 유지")
    arrival = d.get("arrival", {})
    if case == "full":
        test("순찰 목표 취소", "cancel", "두 로봇 모두 취소")
        deploy = None
        if all(finite(arrival.get(k)) for k in ROBOTS) and finite(d.get("start")):
            if min(arrival.values()) >= d["start"]:
                deploy = max(arrival.values()) - d["start"]
            else:
                check("시각 정합성", "도착이 감지보다 빠름", "PC 시계 동기화", False)
        bound(
            "deploy_s", "두 대 배치", deploy, 0, 20, "사고 감지부터 20초 이내", "초", 3
        )
        car = d.get("car")
        gap = None
        for robot in ROBOTS:
            pos = d.get("pose", {}).get(robot)
            target = d.get("target", {}).get(robot)
            est = d.get("amcl", {}).get(robot)

            def error(x, target=target):
                """동일 map 좌표계에서 목표와 도착점 간 거리를 cm로 환산한다."""
                return math.dist(x[:2], (target["x"], target["y"])) * 100

            if est and target:
                metrics[robot + "_amcl_cm"] = error(est)
            bound(
                robot + "_cm",
                robot + " 목표점 오차",
                error(pos) if pos and target else None,
                0,
                15,
                "시험 설정 15 cm 이하",
                "cm",
            )
            if robot == "R2" and pos and car:
                if car["length"] <= 0:
                    raise ValueError("차량 길이 오류")
                gap = (
                    (car["x"] - pos[0]) * math.cos(car["yaw"])
                    + (car["y"] - pos[1]) * math.sin(car["yaw"])
                    - car["length"] / 2
                )
                metrics["gap_error_cm"] = (gap - 2) * 100
        bound("gap_m", "R2 후방 거리", gap, 1.9, 2.1, "1.90 ~ 2.10 m", "m", 3)
        bound(
            "clearance_m",
            "사고차 최소 이격",
            d.get("clearance"),
            0.3,
            math.inf,
            "0.30 m 이상",
            "m",
            3,
        )
    audio = d.get("audio", [])
    if not all(finite(t) for t, _ in audio):
        raise ValueError("음표 시각 오류")
    normal = [e for e in audio if e[1] == "WARN"]
    urgent = [e for e in audio if e[1] == "EVAC"]
    needs = case in ("full", "fast", "approach")
    metrics.update(warn=len(normal), urgent=len(urgent))
    check(
        "R2 경고 패턴",
        f"일반 {len(normal)} · 긴급 {len(urgent)}",
        "일반 → 긴급 유지" if needs else "일반만 유지",
        (bool(normal) and bool(urgent) == needs and normal + urgent == audio)
        if audio
        else None,
    )
    times = [t for t, _ in audio]
    if times != sorted(times):
        raise ValueError("음표 순서 오류")
    stop = d.get("approved")
    if case == "full":
        first = (
            times[0] - arrival["R2"] if times and finite(arrival.get("R2")) else None
        )
        bound(
            "onset_s",
            "도착 후 첫 경고",
            first,
            -0.1,
            3,
            "≤ 3초 · 토픽 간 0.1초 허용",
            "초",
            3,
        )
    gaps = [b - a for a, b in pairwise(times)]
    if times and finite(stop):
        gaps.append(stop - times[-1])
    bound(
        "interval_s",
        "최장 경고 간격",
        max(gaps) if gaps else None,
        0,
        3,
        "3초 이하",
        "초",
        3,
    )
    bound(
        "post",
        "종료 승인 후 추가 발행",
        d.get("post") if finite(stop) else None,
        0,
        0,
        "0건",
        "건",
        0,
    )
    bound(
        "observed_s",
        "승인 후 관찰",
        d.get("observed") if finite(stop) else None,
        3,
        math.inf,
        "시험 설정 3초 이상",
        "초",
    )
    s = d.get("signal") or {}
    if needs:
        ttc, tte = s.get("ttc_sec"), s.get("tte_sec")
        metrics.update(
            ttc_s=ttc,
            tte_s=tte,
            speed_mps=s.get("approach_speed_mps"),
            relay_ms=d.get("relay"),
            truth_ttc_s=d.get("truth_ttc"),
        )
        if all(
            finite(v)
            for v in [ttc, tte, s.get("approach_speed_mps"), s.get("confidence")]
        ):
            valid = (
                s.get("event_id") == d["event"]
                and s.get("robot_id") == "R2"
                and s.get("type") == "evade_signal"
                and min(ttc, tte) >= 0
                and (ttc <= 3 or tte <= 5.5)
                and s["approach_speed_mps"] > 0
                and 0 < s["confidence"] <= 1
            )
            check(
                "위험 신호",
                f"{ttc:.3f} / {tte:.3f}초",
                "TTC ≤ 3 또는 TTE ≤ 5.5초",
                valid,
            )
        else:
            check("위험 신호", None, "TTC 또는 TTE 기준 충족", False if s else None)
        bound(
            "signal_count",
            "위험 신호 횟수",
            d.get("signal_count"),
            1,
            1,
            "단일 위험 1건",
            "건",
            0,
        )
        test("R2 → 관제 → R1", "linked", "같은 사건·TTC·명령 확인")
        bound(
            "delay_ms",
            "처리 시작 → R1 수신",
            d.get("delay"),
            0,
            500,
            "500 ms 이하",
            "ms",
        )
        bound(
            "switch_ms",
            "위험 → 긴급 명령",
            d.get("switch"),
            0,
            500,
            "시험 설정 500 ms 이하",
            "ms",
        )
    else:
        bound(
            "signal_count",
            "불필요한 위험 신호",
            d.get("signal_count"),
            0,
            0,
            "0건",
            "건",
            0,
        )
    states = [c[-1] for c in checks]
    if any(v is not None and not finite(v) for v in metrics.values()):
        raise ValueError("결과에 비정상 값이 있습니다.")
    return {
        "case": case,
        "source": d["source"],
        "event": d["event"],
        "metrics": metrics,
        "checks": checks,
        "status": "FAIL"
        if "FAIL" in states
        else "미검증"
        if "미검증" in states
        else "PASS",
    }
