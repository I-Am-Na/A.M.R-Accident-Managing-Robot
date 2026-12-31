"""
===============================================================================
[파일 역할] ROS를 사용하지 않는 두 대 시험용 모의 관제와 결과 검증
[소속 파트] robot / 로컬 Gazebo 시험
[핵심 로직] 갓길 간격 유지 → R1 사고 보고 수신 → 배치 명령 → 차량 기준 방향·거리와 교대음 검증
[입출력 계약] 로컬 소켓으로 계약 §3.1 형식의 JSON을 전달한다.
             입력은 두 중계기의 계측 자료와 사용자 승인, 출력은 시험 기록이다.
[의존성/참고] SDD §4.3, 계약 V1.1 §2·3.1, scenarios/full.json
[실행 조건] 실제 PC 3 및 실기와 연결하지 않는다. 승인은 모의 관제에서 보낸다.
===============================================================================
"""

import csv
import itertools
import json
import math
import select
import sys
import time
from datetime import UTC, datetime

from sound_check import NORMAL, URGENT
from world import DOMAINS, SCENE


def run(channels, processes, pids, listen, out):
    """한 사건을 두 중계기에 전달한다. 기동 실패·초과·오배치 시 시험 전체를 실패 처리한다."""
    ready, latest, goals, acks, beeps = (
        {},
        {},
        {r: {} for r in DOMAINS},
        {r: [] for r in DOMAINS},
        [],
    )
    issued = {}
    detected = None
    adjusted = -1
    formation = SCENE["formation"]
    car = SCENE["incident"]
    spacing = []
    passing = []
    entries = {}
    nearest = {"R1": 999.0, "R2": 999.0}
    stopped = None
    phase = "PRECHECK"
    prompted = False
    deadline = time.monotonic() + 90
    event = SCENE["R2"]["dispatch"]["event_id"]
    if SCENE["R1"]["dispatch"]["event_id"] != event:
        raise SystemExit("사건 ID 불일치")
    stdin = listen

    def send(robot, cmd):
        """지정된 로봇의 로컬 중계기로만 한 명령을 전달한다."""
        channels[robot].send(json.dumps(cmd).encode())

    with (out / "events.txt").open("w") as events, (out / "path.csv").open("w") as f:
        path = csv.writer(f)
        path.writerow(
            ["robot", "sim_s", "distance", "speed", "x", "y", "yaw", "truth_s"]
        )

        def log(*items):
            """시험 화면과 파일에 같은 순서로 사건을 기록한다."""
            print(*items, flush=True)
            print(*items, file=events, flush=True)

        while True:
            for p in processes:
                if p.poll() is not None:
                    raise SystemExit(f"프로세스 종료 {p.args[3:6]} {p.returncode}")
            if time.monotonic() > deadline:
                raise SystemExit(f"TIMEOUT {phase} {latest}")
            waiting = list(channels.values()) + ([sys.stdin] if stdin else [])
            inputs = select.select(waiting, [], [], 0.2)[0]
            line = None
            if sys.stdin in inputs:
                raw = sys.stdin.readline()
                stdin = bool(raw)
                if stdin:
                    line = raw.strip()
            for robot, pipe in channels.items():
                if pipe not in inputs:
                    continue
                key, t, value = json.loads(pipe.recv(65536))
                if key == "sample":
                    latest[robot] = [t, *value]
                    path.writerow([robot, t, *value])
                    f.flush()
                    # 정답 위치는 주행 명령이나 사고 감지가 아닌 시험 채점에만 사용한다.
                    _, _, x, y, yaw, _ = value
                    if phase == "PATROL" and abs(y - formation["shoulder_y"]) > 0.15:
                        raise SystemExit(f"{robot} 순찰 중 갓길 중심 이탈")
                    if phase == "PATROL" and robot == "R2" and "R1" in latest:
                        spacing.append(latest["R1"][3] - x)
                    if phase in ("PATROL", "EMERGENCY"):
                        # 차체 중심과 차량 직사각형 사이 거리에서 원형 로봇 반경 0.19 m를 뺀다.
                        clearance = (
                            math.hypot(
                                max(0, abs(x - car["x"]) - car["length"] / 2),
                                max(0, abs(y - car["y"]) - 0.145),
                            )
                            - 0.19
                        )
                        nearest[robot] = min(nearest[robot], clearance)
                        if robot == "R1" and abs(x - car["x"]) <= car["length"] / 2:
                            passing.append(y)
                        if phase == "EMERGENCY" and y >= -0.89 and robot not in entries:
                            entries[robot] = [t, x, y]
                            log("LANE", robot, t, x, y)
                elif key == "incident_detected" and robot == "R1" and phase == "PATROL":
                    detected_s = t
                    detected = value
                    log("DETECTED", robot, t, detected)

                elif key == "ready":
                    ready[robot] = value
                    log(
                        "READY",
                        robot,
                        t,
                        value["init_error"],
                        value["audio_publishers"],
                    )
                    if value["init_error"] > 0.15 or value["audio_publishers"] != (
                        ["r2_warning"] if robot == "R2" else []
                    ):
                        raise SystemExit("정렬 또는 부저 발행자 불일치")
                elif key == "action":
                    uid, status = value
                    goals[robot][uid] = status
                    log("ACTION", robot, t, uid, status)
                elif key == "mission_ack":
                    if value["event_id"] != event or value["robot_id"] != robot:
                        raise SystemExit("배치 응답 대상 불일치")
                    acks[robot].append([t, value])
                    log("ACK", robot, t, value["status"])
                    if value["status"] == "FAILED":
                        raise SystemExit(str(value))
                elif key == "beep":
                    if robot != "R2" or stopped is not None:
                        raise SystemExit("잘못된 경고 발행")
                    stamp, pattern, append = value
                    if append or pattern not in (NORMAL, URGENT):
                        raise SystemExit(f"교대음 순서·길이 오류 {pattern}")
                    beeps.append(stamp)
                    log("BEEP", robot, len(beeps), stamp, pattern)
                elif key == "stopped" and robot == "R2" and value["event_id"] == event:
                    stopped = t
                    deadline = time.monotonic() + 20
                    log("STOP", t, event)
            if (
                phase == "PRECHECK"
                and len(ready) == len(latest) == 2
                and (out / "monitor.ready").exists()
            ):
                for robot in DOMAINS:
                    send(
                        robot,
                        {
                            "type": "start_patrol",
                            "target_robot": "ALL",
                            "operator_id": "op_lab",
                            "timestamp": datetime.now(UTC).isoformat(),
                        },
                    )
                phase = "PATROL"
                deadline = time.monotonic() + 40
                log(
                    "PATROL",
                    "R1 감지 후 Enter로 배치 승인"
                    if listen
                    else "R1 선두 · R2 갓길 순찰 · 라이다 감지 대기",
                )
            elif phase == "PATROL":
                # 직선 갓길에서 두 로봇이 출발 후 이동한 거리 차이로 R2 속도를 보정한다.
                # 이 로컬 제어 신호는 팀 간 WS 입력과 분리한다.
                if latest["R2"][0] - adjusted >= 0.10:
                    adjusted = latest["R2"][0]
                    gap_error = latest["R1"][1] - latest["R2"][1]
                    send(
                        "R2",
                        {
                            "type": "lab_speed_limit",
                            "value": max(0.08, min(0.36, 0.28 + 0.9 * gap_error)),
                        },
                    )
                if not detected or not all(a[2] > 0.1 for a in latest.values()):
                    continue
                if listen and not prompted:
                    log("ENTER R1 사고 감지 · 지금 Enter로 배치 승인")
                    prompted = True
                if listen and line != "":
                    continue
                issued = latest.copy()
                log("EMERGENCY", event, issued)
                for robot in DOMAINS:
                    send(robot, SCENE[robot]["dispatch"])
                phase = "EMERGENCY"
                deadline = time.monotonic() + 75
            elif (
                phase == "EMERGENCY"
                and all(a and a[-1][1]["status"] == "ARRIVED" for a in acks.values())
                and beeps
            ):
                phase = "WARN"
                deadline = time.monotonic() + 45
                (out / "deployed.ready").touch()
                log("WARN 두 대 도착 · R2 경고 중 · 접근 차량 시험 시작")
            if stopped is not None and latest["R2"][0] - stopped >= 3.2:
                break

        results = {}
        car = SCENE["incident"]
        dx, dy = math.cos(car["yaw"]), math.sin(car["yaw"])
        # 시험 판정은 목표 산출 함수에 의존하지 않고 월드의 최종 좌표로 다시 계산한다.
        for robot in DOMAINS:
            target = SCENE[robot]["dispatch"]["target_pose"]
            t, _, _, x, y, yaw, truth_t = latest[robot]
            error = math.hypot(target["x"] - x, target["y"] - y)
            heading = abs(math.remainder(yaw - target["yaw"], math.tau))
            elapsed = acks[robot][-1][0] - issued[robot][0]
            rel_x, rel_y = x - car["x"], y - car["y"]
            along = rel_x * dx + rel_y * dy
            across = rel_y * dx - rel_x * dy
            front = robot == "R1"
            face = math.atan2(-rel_y, -rel_x) if front else car["yaw"] + math.pi
            view_error = abs(math.degrees(math.remainder(yaw - face, math.tau)))
            clearance = (along if front else -along) - car["length"] / 2
            distance_error = abs(clearance - (car["front_gap"] if front else 2.0))
            ok = (
                view_error <= 6.0
                and distance_error <= (0.15 if front else 0.10)
                and abs(across - car["shoulder_offset"]) <= 0.15
                and list(goals[robot].values()) == ([5, 4, 4] if front else [5, 4])
                and nearest[robot] >= 0.30
                and error <= 0.15
                and heading <= 0.2
                and abs(t - truth_t) < 0.25
                and elapsed <= 20
                and [v["status"] for _, v in acks[robot]] == ["ACCEPTED", "ARRIVED"]
            )
            results[robot] = {
                "target": target,
                "gazebo_pose": [x, y, yaw],
                "view_error_deg": view_error,
                "longitudinal_gap_m": clearance,
                "lateral_offset_m": across,
                "seconds": elapsed,
                "error_m": error,
                "yaw_error_rad": heading,
                "passed": ok,
            }
            log(robot, results[robot])
        gap = max([b - a for a, b in itertools.pairwise(beeps)] + [stopped - beeps[-1]])
        # 서로 다른 DDS 토픽의 수신 순서에는 작은 편차가 있다. 기록된 시각과 노드 구성도 대조한다.
        first_delay = beeps[0] - acks["R2"][-1][0]
        route_ok = (
            bool(passing)
            and max(passing) < -0.89 - 0.19
            and len(entries) == 2
            and entries["R1"][1] > car["x"] + car["length"] / 2
            and entries["R2"][1] < car["x"] - car["length"] / 2
            and spacing
            and max(abs(g - formation["spacing"]) for g in spacing) < 0.12
        )
        log("ROUTE", route_ok, entries, nearest, min(spacing), max(spacing))
        passed = (
            route_ok
            and -0.1 <= first_delay <= 3
            and all(v["passed"] for v in results.values())
            and gap <= 3
            and len(set(pids.values())) == len(pids)
        )
        summary = {
            "incident": car,
            "detection": detected,
            "detected_s": detected_s,
            "spacing_m": [min(spacing), max(spacing)],
            "lane_entry_txy": entries,
            "min_car_clearance_m": nearest,
            "shoulder_pass_y_m": [min(passing), max(passing)] if passing else [],
            "route_ok": route_ok,
            "pids": pids,
            "domains": DOMAINS,
            "ready": ready,
            "dispatch": issued,
            "goals": goals,
            "acks": acks,
            "results": results,
            "beeps": beeps,
            "first_delay_s": first_delay,
            "stop_s": stopped,
            "after_s": latest["R2"][0] - stopped,
            "max_gap_s": gap,
            "passed": passed,
        }
        (out / "navigation.json").write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + "\n"
        )
        log("NAV PASS" if passed else "NAV FAIL", out)
        if not passed:
            raise SystemExit(1)
