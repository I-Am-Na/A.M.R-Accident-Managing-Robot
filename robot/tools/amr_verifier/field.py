"""
=============================================================================
[파일 역할] 도메인별 수집 기록을 한 사건으로 결합한다.
[소속 파트] robot / tools / amr_verifier
[핵심 로직] 토픽 구독 → 시간과 메시지 보존 → 식별자 대조
[입출력 계약] 입력은 설정 파일과 로봇별 ROS 메시지 또는 JSONL이다.
             출력은 수집 파일 또는 판정기용 관측값이다.
[의존성/참고] 수집 시 ROS 2 Jazzy, irobot_create_msgs, field.example.json
             인터페이스 계약 V1.1 §2·3.1, SDD §4.3
[실행 조건] 실물은 관측 전용이며 모의 주행은 로컬 도메인 82·83에 한정한다.
=============================================================================
"""

import json
import os
import time

from scoring import ROBOTS, finite, pattern, read, relay_ok


def collect(role, output, config, seconds):
    """현재 터미널의 도메인·발견 설정을 유지하고 수신 시각과 자료를 한 줄씩 보존한다."""
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from irobot_create_msgs.msg import AudioNoteVector
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    if domain != {"R1": 3, "R2": 4}[role] and not (
        domain in (82, 83)
        and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
    ):
        raise ValueError(
            "로봇별 설정된 터미널에서 실행하세요. R1 도메인 3, R2 도메인 4"
        )
    types = {
        "pose": PoseWithCovarianceStamped,
        "odom": Odometry,
        "audio": AudioNoteVector,
        "action": GoalStatusArray,
    }
    settings = read(config)
    topics = settings["topics"][role]
    # 계약 §3.1의 출동·응답·위험·승인은 WS 기록이다. 예전 설정으로 실물 DDS를 구독하지 않는다.
    if domain in (3, 4):
        allowed = {"pose": "/amcl_pose", "odom": "/odom", "action": "/navigate_to_pose/_action/status"}
        if role == "R2":
            allowed["audio"] = "/cmd_audio"
        prefix = "/robot3" if role == "R1" else "/robot11"
        for key, topic in topics.items():
            if key not in allowed or topic not in (allowed[key], prefix + allowed[key]):
                raise ValueError("실물 ROS 관측 설정을 field.example.json과 대조하세요.")
    if not topics or seconds <= 0:
        raise ValueError("시간 또는 토픽 확인")
    rclpy.init(args=[])
    node = rclpy.create_node(
        "amr_validation_" + role.lower(),
        enable_rosout=False,
        start_parameter_services=False,
    )
    output.mkdir(parents=True, exist_ok=True)
    with (output / (role + ".jsonl")).open("x", buffering=1) as fp:

        def log(key, data):
            """콜백 시각과 단조 시각을 받아 비교할 수 있도록 한 줄에 함께 기록한다."""
            fp.write(
                json.dumps(
                    {
                        "t": time.time_ns() / 1e9,
                        "mono": time.monotonic_ns() / 1e9,
                        "key": key,
                        "data": data,
                    },
                    allow_nan=False,
                )
                + "\n"
            )

        def sample(key, m):
            """토픽 종류별 검증 필드를 추출하고 잘못된 JSON은 수집 오류로 표시한다."""
            if key == "pose":
                p = m.pose.pose.position
                log(key, [p.x, p.y, m.header.frame_id])
            elif key == "odom":
                log(key, m.twist.twist.linear.x)
            elif key == "action":
                log(
                    key,
                    {
                        bytes(s.goal_info.goal_id.uuid).hex(): s.status
                        for s in m.status_list
                    },
                )
            elif key == "audio":
                log(
                    key,
                    {
                        "append": m.append,
                        "notes": [
                            [
                                n.frequency,
                                n.max_runtime.sec * 1000 + n.max_runtime.nanosec / 1e6,
                            ]
                            for n in m.notes
                        ],
                    },
                )
            else:
                try:
                    data = json.loads(m.data)
                except ValueError:
                    data = None
                if isinstance(data, dict):
                    log(key, data)
                else:
                    log("invalid", key)

        try:
            log("begin", {"role": role, "domain": domain, "topics": topics})
            for key, topic in topics.items():
                if not topic:
                    continue
                # 센서는 BEST_EFFORT와 호환하고 승인·응답은 신뢰성 있는 수신 이력을 둔다.
                qos = qos_profile_sensor_data if key in ("pose", "odom") else 20
                node.create_subscription(
                    types.get(key, String), topic, lambda m, k=key: sample(k, m), qos
                )
            print(
                f"{role} 도메인 {domain} · {seconds}초간 수신 기록 · Ctrl+C로 종료",
                flush=True,
            )
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            log("end", {})
            node.destroy_node()
            rclpy.try_shutdown()


def field_data(folder, config):
    """로봇별 로그를 ID로 결합한다. PC 간 시간은 동기화 확인 시에만 비교한다."""
    cfg = read(config)
    event = cfg["event_id"]
    if not event or event == "CHANGE-ME":
        raise ValueError("시험 사건 번호를 설정하세요.")
    full = cfg["case"] == "full"
    synced = cfg.get("clocks_synced") is True
    d = {
        "event": event,
        "source": "실기 기록",
        "case": cfg["case"],
        "capture": True,
        "arrival": {},
        "target": {},
        "amcl": {},
        "pose": cfg.get("measured_xy_m", {}),
        "car": cfg.get("car"),
        "clearance": cfg.get("min_clearance_m"),
        "start": cfg.get("incident_utc_s") if synced else None,
    }
    cancels = []
    domains = set()
    for robot in ROBOTS if full else ("R2",):
        path = folder / (robot + ".jsonl")
        if not path.exists():
            d["capture"] = None
            continue
        lines = [json.loads(l) for l in path.read_text().splitlines()]
        if not lines or lines[0]["key"] != "begin" or lines[0]["data"]["role"] != robot:
            raise ValueError("수집기 식별 정보 불일치")
        info = lines[0]["data"]
        domains.add(info["domain"])
        if info["domain"] == {"R1": 82, "R2": 83}[robot]:
            d["source"] = "격리 ROS 수집"
        elif info["domain"] != {"R1": 3, "R2": 4}[robot]:
            raise ValueError("도메인 불일치")
        if lines[-1]["key"] != "end" or any(l["key"] == "invalid" for l in lines):
            d["capture"] = None
        for l in lines:
            if abs((l["t"] - lines[0]["t"]) - (l["mono"] - lines[0]["mono"])) > 0.05:
                raise ValueError("기록 중 시스템 시계 변경")

        def entries(key, match=True, lines=lines):
            """선택한 토픽의 수신 시각과 값을 반환한다. 사건 번호가 없는 센서는 필터를 생략한다."""
            return [
                (l["t"], l["data"])
                for l in lines
                if l["key"] == key and (not match or l["data"].get("event_id") == event)
            ]

        issued = [
            (t, m)
            for t, m in entries("dispatch")
            if m.get("type") == "dispatch_emergency" and m.get("target_robot") == robot
        ]
        if issued:
            stamp, m = issued[0]
            if len(issued) > 1:
                raise ValueError("한 수집에 배치 명령이 여러 건입니다.")
            d["target"][robot] = m["target_pose"]
            actions = entries("action", False)
            # 배치 명령 직전 마지막 상태에서 실행 중이던 목표만 대조한다.
            latest = next((goals for t, goals in reversed(actions) if t <= stamp), {})
            active = {ident for ident, status in latest.items() if status == 2}
            if active:
                cancels.append(
                    any(
                        t >= stamp and any(goals.get(i) == 5 for i in active)
                        for t, goals in actions
                    )
                )
        acks = [
            (t, m)
            for t, m in entries("ack")
            if m.get("robot_id") == robot
            and m.get("mission") == "DISPATCH_EMERGENCY"
            and m.get("type") == "mission_ack"
        ]
        if any(m.get("status") == "FAILED" for _, m in acks):
            d["mission"] = False
        if full and not issued:
            d["capture"] = None
        arrival = next((t for t, m in acks if m["status"] == "ARRIVED"), None)
        if (
            full
            and arrival
            and not any(t <= arrival and m.get("status") == "ACCEPTED" for t, m in acks)
        ):
            d["capture"] = None
        if arrival:
            d["arrival"][robot] = arrival
            poses = [
                (abs(t - arrival), v)
                for t, v in entries("pose", False)
                if v[2] == "map" and abs(t - arrival) <= 0.5
            ]
            if poses:
                d["amcl"][robot] = min(poses)[1][:2]
        if full and not arrival:
            d["capture"] = None
        # 음표에는 사건 번호가 없으므로 이 기록은 한 사건만 포함해야 한다.
        if any(m.get("event_id") != event for _, m in entries("dispatch", False)):
            raise ValueError("여러 사건이 혼재함")
        if len({m.get("event_id") for _, m in entries("ack", False)} - {event}) > 0:
            raise ValueError("다른 사건의 응답이 섞임")
        if robot != "R2":
            continue
        notes = entries("audio", False)
        d["audio"] = [
            [t, pattern(m["notes"]) if not m["append"] else "UNKNOWN"] for t, m in notes
        ]
        sigs = entries("signal")
        d["signal_count"] = (
            len(sigs) if sigs or cfg.get("signal_channel_verified") is True else None
        )
        if sigs:
            sig_t, s = sigs[0]
            d["signal"] = s
            d["switch"] = next(
                ((t - sig_t) * 1000 for t, k in d["audio"] if k == "EVAC"), None
            )
            tr = cfg.get("relay_trace")
            if tr:
                d["linked"] = relay_ok(
                    event, s, tr["pc3_received"], tr["pc3_forwarded"], tr["r1_received"]
                )
                if synced:
                    frame, send, recv = [
                        tr[k] for k in ("frame_utc_s", "sent_utc_s", "r1_utc_s")
                    ]
                    if (
                        not all(map(finite, [frame, send, recv]))
                        or not frame <= send <= recv
                    ):
                        raise ValueError("잘못된 중계 시각")
                    d.update(delay=(recv - frame) * 1000, relay=(recv - send) * 1000)
        approvals = [
            t
            for t, m in entries("approval")
            if m.get("type") == "return_dock"
            and m.get("operator_id")
            and arrival
            and t >= arrival
        ]
        stops = [t for t, m in entries("stop") if m.get("type") == "return_dock"]
        if approvals and stops and stops[0] >= approvals[0] - 0.1:
            stop = approvals[0]
            # 종료 뒤 노드가 사라져도 무발행 성공으로 계산하지 않도록 오도메트리의 연속 수신을 확인한다.
            last = stop
            for t, _ in entries("odom", False):
                if t < stop:
                    continue
                if t - last > 0.5:
                    break
                last = t
            d.update(
                approved=stop,
                post=sum(t >= stop for t, _ in notes),
                observed=last - stop,
            )
        if any(m.get("event_id") != event for _, m in entries("approval", False)):
            d["wrong"] = any(
                t0 < t < d.get("approved", 0)
                for t0, m in entries("approval", False)
                if m.get("event_id") != event
                for t, _ in notes
            )

        if not entries("odom", False):
            d["capture"] = None
    if domains & {82, 83} and domains & {3, 4}:
        raise ValueError("실기·모의 도메인 기록 혼합")
    d["cancel"] = all(cancels) if len(cancels) == 2 else None
    return d
