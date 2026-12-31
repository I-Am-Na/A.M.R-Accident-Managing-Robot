"""
===============================================================================
[파일 역할] 사용자 교육장 Gazebo와 로컬 3개 PC 대역을 기동하고 센서 시험을 검증한다.
[소속 파트] 독립 시뮬레이션
[핵심 로직] 고정 WARN 장면 → 차량 이동 → 카메라 검출 → R2 부저 전환·중계 → 승인 후 무발행 검증
[입출력 계약] /lab/은 로컬 시험용 제어·채점·녹화 토픽이다.
             ROS 2 도메인 83, 127.0.0.1:8000만 사용한다.
[의존성/참고] ROS 2 Jazzy, Gazebo Harmonic, AMR_Gazebo v1.2.0
[실행 조건] 실제 로봇과 관제 서비스에 연결하지 않는다.
===============================================================================
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from wire import require_lab
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import CompressedImage, Image
from sound_check import SoundCheck
from world import LANE, R2_X, ROOT, START_X, assemble


def seconds(msg):
    """시뮬레이터의 헤더 시각을 초로 읽는다."""
    s = msg.header.stamp
    return s.sec + s.nanosec * 1e-9


def run_scene(folder, case, record, check, event, play):
    """시험용 이동을 시작하고 원본 센서와 독립된 기준 위치를 기록한다."""
    require_lab("R2")
    rclpy.init()
    node = rclpy.create_node("risk_fixture")
    compressed = node.create_publisher(
        CompressedImage, "/oakd/rgb/image_raw/compressed", qos
    )
    velocity = node.create_publisher(Twist, "/lab/car_velocity", 1)
    sound = SoundCheck(node, folder, event, play, (R2_X, LANE))
    frames = folder / "frames"
    if record:
        frames.mkdir()
    truth = []
    latest = None

    def video(msg, overview=False):
        """상공 화면은 녹화 전용이다. RGB는 동일한 헤더를 유지해 압축 송출한다."""
        nonlocal latest
        bgr = cv2.cvtColor(
            np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3),
            cv2.COLOR_RGB2BGR,
        )
        ok, encoded = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 96])
        if not ok:
            raise RuntimeError("JPEG 변환 실패")
        if not overview:
            m = CompressedImage(
                header=msg.header, format="jpeg", data=encoded.tobytes()
            )
            compressed.publish(m)
            latest = seconds(msg)
        if record:
            (
                frames / f"{'top' if overview else 'rgb'}_{seconds(msg):09.3f}.jpg"
            ).write_bytes(encoded.tobytes())

    def observe(msg):
        """정답은 시험 종료 및 결과 검증에만 사용한다."""
        truth.append((seconds(msg), msg.pose.pose.position.x))

    node.create_subscription(Image, "/lab/rgb", video, qos)
    if record:
        node.create_subscription(Image, "/lab/overview", lambda m: video(m, True), qos)
    node.create_subscription(Odometry, "/lab/car_truth", observe, qos)
    deadline = time.monotonic() + 55
    ready = started = stop = None
    speed = 0.5 if case != "fast" else 0.91
    goal = START_X + (0.78 if case == "brake" else 2.70)
    cmd = Twist()
    try:
        while time.monotonic() < deadline:
            check()
            rclpy.spin_once(node, timeout_sec=0.1)
            if latest is None or not truth:
                continue
            # 감지기가 첫 프레임을 기록하려면 두 노드가 먼저 모의 도착을 받아야 한다.
            if not sound.step(latest, stop) or not (folder / "frames.ready").exists():
                continue
            if ready is None:
                ready = latest
            if latest - ready < 1 or not velocity.get_subscription_count():
                continue
            if started is None:
                started = latest
                print("START", case, started, flush=True)
            if truth[-1][1] >= goal and stop is None:
                stop = truth[-1][0]
            cmd.linear.x = 0.0 if stop is not None else speed
            velocity.publish(cmd)
            if sound.stopped is not None and latest > sound.stopped + 3.25:
                break
        else:
            raise TimeoutError("영상 준비 또는 차량 이동 시간 초과")
    finally:
        velocity.publish(Twist())
        sound.close()
        node.destroy_node()
        rclpy.try_shutdown()
        np.savetxt(
            folder / "truth.csv", truth, delimiter=",", header="sim_s,vehicle_x_m"
        )
    return started, stop, speed, sound


def evaluate(folder, case, started, stop, speed, sound):
    """측정과 실제 차량 좌표를 대조하고 R1 수신까지의 시간을 검증한다."""
    rows = [
        json.loads(s) for s in (folder / "measurements.jsonl").read_text().splitlines()
    ]
    truth = np.loadtxt(folder / "truth.csv", delimiter=",")

    def gap(t):
        """R2 추정 전방 외곽과 이동 차량 전면 사이의 종방향 거리를 계산한다."""
        return R2_X - 0.18 - 0.30 - float(np.interp(t, truth[:, 0], truth[:, 1]))

    observed = [
        r for r in rows if started + 0.8 <= r["sim_s"] < stop - 0.1 and "gap_m" in r
    ]
    if len(observed) < 4 or truth[:, 1].max() - truth[:, 1].min() < 0.7:
        raise RuntimeError(f"이동 중 관측 부족 {len(observed)}")
    error = np.median([abs(r["gap_m"] - gap(r["sim_s"])) for r in observed])
    avg = (gap(started + 0.4) - gap(stop - 0.1)) / (stop - started - 0.5)
    # 검출 실패를 정상 접근으로 세지 않도록 관측률과 동기화된 입력 주기를 함께 확인한다.
    fraction = len(observed) / sum(
        started + 0.8 <= r["sim_s"] < stop - 0.1 for r in rows
    )
    rate = (len(rows) - 1) / (rows[-1]["sim_s"] - rows[0]["sim_s"])
    ok = (
        error < 0.08
        and abs(avg - speed) < 0.04
        and fraction >= 0.90
        and 10 <= rate <= 15
    )
    result = {
        "case": case,
        "started": started,
        "stop": stop,
        "frames": len(rows),
        "moving_frames": len(observed),
        "sensor_hz": rate,
        "moving_coverage": fraction,
        "truth_speed_mps": avg,
        "median_gap_error_m": float(error),
    }
    events = {
        key: json.loads((folder / f"{key}.json").read_text())
        for key in ["r2", "pc3", "r1"]
        if (folder / f"{key}.json").exists()
    }
    if case in ("brake", "adjacent"):
        ok = ok and not events and not any(r["risk"] for r in rows)
        if case == "adjacent":
            ok = ok and all(r["state"] == "adjacent" for r in observed)
        else:
            ok = (
                ok
                and any(r["state"] == "approaching" for r in observed)
                and rows[-1]["state"] == "stopped"
            )
        result["signals"] = len(events)
    else:
        if len(events) != 3:
            raise RuntimeError(f"위험 신호 누락. 관측된 단계 {list(events)}")
        r2, pc3, r1 = (events[key] for key in ("r2", "pc3", "r1"))
        delay = (r1["receive_ns"] - r2["send_ns"]) / 1e6
        total = (r1["receive_ns"] - r2["frame_ns"]) / 1e6
        msg = r2["sent"]
        t = r2["sim_s"]
        actual = gap(t) / avg
        ok = (
            ok
            and len({m["pid"] for m in events.values()}) == 3
            and msg == pc3["received"]
            and pc3["forwarded"] == r1["received"]
            and msg["event_id"] == r1["received"]["event_id"]
            and msg["ttc_sec"] == r1["received"]["ttc_sec"]
            and 0 <= delay <= total <= 500
            and started < t < stop
            and abs(actual - msg["ttc_sec"]) < 0.22
            and abs(msg["approach_speed_mps"] - avg) < 0.06
        )
        if case == "approach":
            ok = ok and 2.7 <= msg["ttc_sec"] <= 3 and msg["tte_sec"] > 5.5
        if case == "fast":
            ok = ok and msg["tte_sec"] <= 5.5 and msg["ttc_sec"] > 3
        result.update(
            signals=1,
            detected_s=t,
            estimated_speed_mps=msg["approach_speed_mps"],
            ttc_s=msg["ttc_sec"],
            truth_ttc_s=actual,
            tte_s=msg["tte_sec"],
            relay_ms=delay,
            frame_to_r1_ms=total,
        )
    result["audio"] = sound.evaluate(events, rows[-1]["sim_s"])
    result["passed"] = bool(ok and result["audio"]["passed"])
    (folder / "result.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False) + "\n"
    )
    print("PASS" if result["passed"] else "FAIL", folder, result, flush=True)
    if not result["passed"]:
        raise RuntimeError("검증 실패")


def main():
    """기동 실패와 시험 종료 시 이번 실행에서 생성한 프로세스 그룹만 닫는다."""
    a = argparse.ArgumentParser()
    a.add_argument("--headless", action="store_true")
    a.add_argument("--record", action="store_true")
    a.add_argument(
        "--case", choices=["approach", "brake", "adjacent", "fast"], default="approach"
    )
    opts = a.parse_args()
    if (
        os.getenv("ROS_DOMAIN_ID") != "83"
        or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or os.getenv("GZ_IP") != "127.0.0.1"
        or not os.getenv("GZ_PARTITION", "").startswith("amr_risk_")
    ):
        sys.exit("bash start.sh로 시작하세요.")
    cv2.setNumThreads(1)
    navigation = Path(os.environ["AMR_NAVIGATION"])
    folder = Path(os.environ["AMR_RUN_DIR"])
    folder.mkdir(parents=True)
    event = (
        "EVT-"
        + folder.parent.parent.name
        + "-"
        + folder.parent.name.split("_")[0]
        + "-"
        + opts.case.upper()
    )
    procs = []

    def spawn(*args):
        """전용 그룹과 부모 종료 신호로 시험 프로세스 수명을 제한한다."""
        procs.append(
            subprocess.Popen(
                ["setpriv", "--pdeathsig", "TERM", *args], start_new_session=True
            )
        )

    def check():
        """예상하지 못한 자식 종료를 검출한다."""
        for p in procs:
            if p.poll() is not None:
                raise RuntimeError(f"종료 {p.args[3:6]} {p.returncode}")

    def cancel(*_):
        """부모 종료 요청도 자식 정리로 연결한다."""
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, cancel)
    with tempfile.TemporaryDirectory(prefix="rear_risk_") as path:
        temp = Path(path)
        os.environ["ROS_LOG_DIR"] = str(temp / "log")
        assemble(temp, opts.case)
        try:
            for script, flag in [("pc3", "server"), ("r1", "R1"), ("r2", "R2")]:
                spawn(
                    sys.executable,
                    "-u",
                    str(ROOT / "src" / (script + ".py")),
                    str(folder),
                    event,
                )
                deadline = time.monotonic() + 8
                while not (folder / (flag + ".ready")).exists():
                    check()
                    if time.monotonic() > deadline:
                        raise TimeoutError(script)
                    time.sleep(0.03)
            spawn(
                sys.executable,
                "-u",
                str(navigation / "test/lab_warning.py"),
                "--ros-args",
                "-p",
                "use_sim_time:=true",
                "-r",
                "~/arrived:=/lab/arrived",
                "-r",
                "~/stopped:=/lab/stopped",
            )
            spawn(
                str(
                    Path(get_package_prefix("ros_gz_bridge"))
                    / "lib/ros_gz_bridge/parameter_bridge"
                ),
                "--ros-args",
                "-p",
                "config_file:=" + str(temp / "bridge.yaml"),
                "--log-level",
                "warn",
            )
            spawn(
                "gz",
                "sim",
                "-r",
                *(["-s", "--headless-rendering"] if opts.headless else []),
                str(temp / "scene.sdf"),
            )
            result = run_scene(
                folder, opts.case, opts.record, check, event, not opts.headless
            )
            check()
            evaluate(folder, opts.case, *result)
        finally:
            for p in reversed(procs):
                if p.poll() is None:
                    try:
                        os.killpg(
                            p.pid,
                            signal.SIGINT
                            if p in procs[2:4] or "gz" in p.args
                            else signal.SIGTERM,
                        )
                    except ProcessLookupError:
                        pass
            for p in procs:
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
            for f in folder.glob("*.ready"):
                f.unlink()


if __name__ == "__main__":
    main()
