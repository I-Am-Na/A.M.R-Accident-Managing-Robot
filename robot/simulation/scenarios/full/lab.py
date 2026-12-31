"""
===============================================================================
[파일 역할] Gazebo 두 대와 AMCL·Nav2 수명주기를 관리한다.
[소속 파트] robot / 두 대의 TurtleBot4 Gazebo 시험 전용
[핵심 로직] 격리 검사 → 직선 도로 구성 → 갓길 경유점 설정 → 시험 실행 → 종료 정리
[입출력 계약] 입력은 실행 옵션, 공통 지도와 로컬 설정이다.
             출력은 시뮬레이터와 주행 시험 프로세스다.
[의존성/참고] ROS 2 Jazzy, Nav2, Gazebo Harmonic, SDD §3.1.2·4.3
             인터페이스 계약 V1.1 §2·3을 따르며 /lab/ 토픽은 모의 관제 전용이다.
[실행 조건] 로컬 도메인 82·83에서만 실행하고 실기와 통신하지 않는다.
===============================================================================
"""

import argparse
import fcntl
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_prefix
from control import run
from world import DOMAINS, ROOT, SCENE, assemble

# 의존하는 쪽을 뒤에 두면 map_server와 AMCL부터 순서대로 활성화된다.
NODES = [
    ("nav2_map_server", "map_server"),
    ("nav2_amcl", "amcl"),
    ("nav2_controller", "controller_server"),
    ("nav2_planner", "planner_server"),
    ("nav2_behaviors", "behavior_server"),
    ("nav2_velocity_smoother", "velocity_smoother"),
    ("nav2_collision_monitor", "collision_monitor"),
    ("nav2_bt_navigator", "bt_navigator"),
]


def main():
    """격리 조건을 검사하고 지정한 시험을 실행한다. 종료 시 이 시험의 프로세스만 정리한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--demo",
        action="store_true",
        help="두 대 주행 중 자동으로 사고 명령 전송 (기본)",
    )
    mode.add_argument(
        "--listen", action="store_true", help="R1 모의 감지 직후 Enter로 배치 승인"
    )
    parser.add_argument(
        "--headless", action="store_true", help="창과 PC 소리 없이 실행"
    )
    parser.add_argument("--rviz", action="store_true", help="로봇별 RViz 창")
    parser.add_argument(
        "--record", action="store_true", help="상공 영상과 R2 센서 프레임 기록"
    )
    args = parser.parse_args()
    if args.headless and args.rviz:
        parser.error("--headless와 --rviz는 함께 사용할 수 없습니다.")
    if (
        os.getenv("ROS_DOMAIN_ID") != "82"
        or os.getenv("ROS_DISCOVERY_SERVER")
        or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or os.getenv("GZ_IP") != "127.0.0.1"
        or os.getenv("GZ_PARTITION") != f"amr_dual_lab_{os.getuid()}"
    ):
        raise SystemExit("격리 환경이 필요합니다. bash start.sh로 실행하세요.")
    lock = (
        Path(os.getenv("XDG_RUNTIME_DIR") or tempfile.gettempdir())
        / f"amr-nav2-{os.getuid()}.lock"
    )
    guard = lock.open("a")
    try:
        fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise SystemExit("이미 실행 중인 시험을 먼저 종료하세요.")
    processes = []

    sockets = []
    channels = {}
    pids = {}
    domain = 82
    navigation = Path(os.environ["AMR_NAVIGATION"])
    out = Path(os.environ["AMR_RUN_DIR"])
    out.mkdir(parents=True)

    def spawn(cmd, pass_fds=()):
        """실행별 프로세스 그룹으로 분리해 다른 ROS 세션을 보호한다."""
        processes.append(
            subprocess.Popen(
                ["setpriv", "--pdeathsig", "TERM", *cmd],
                start_new_session=True,
                pass_fds=pass_fds,
                env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
            )
        )

    def node(pkg, name, *params, options=()):
        """ROS 데몬을 사용하지 않고 설치된 노드를 직접 기동한다."""
        exe = Path(get_package_prefix(pkg)) / "lib" / pkg / name
        spawn(
            [
                str(exe),
                *options,
                "--ros-args",
                "-p",
                "use_sim_time:=true",
                *params,
                "--log-level",
                "warn",
            ]
        )

    def cancel(*_):
        """터미널 종료도 정상 정리 경로로 보낸다."""
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, cancel)
    with tempfile.TemporaryDirectory(prefix="amr_lab_") as folder:
        tmp = Path(folder)
        os.environ["ROS_LOG_DIR"] = str(tmp / "log")
        assemble(tmp)
        config = yaml.safe_load((ROOT / "config/nav2.yaml").read_text())
        config["map_server"] = {
            "ros__parameters": {"yaml_filename": str(ROOT / "maps/AMR_Map.yaml")}
        }
        # ROS 파서가 별칭 없이 각 costmap을 읽도록 공통 설정을 풀어 쓴다.
        (tmp / "nav.yaml").write_text(yaml.safe_dump(json.loads(json.dumps(config))))
        print("Gazebo Harmonic · TurtleBot4 × 2 · localhost 82 / 83 · AMR_Map")
        try:
            spawn(
                [
                    "gz",
                    "sim",
                    "-r",
                    *(["-s", "--headless-rendering"] if args.headless else []),
                    str(tmp / "lab.sdf"),
                ]
            )
            domain = 83
            event = SCENE["R2"]["dispatch"]["event_id"]
            # 관제는 로컬 WebSocket에만 바인딩한다. R1은 명령 수신까지만 기록한다.
            for script, flag in [("pc3", "server"), ("r1", "R1"), ("r2", "R2")]:
                spawn(
                    [
                        sys.executable,
                        "-u",
                        str(ROOT / "src" / (script + ".py")),
                        str(out),
                        event,
                    ]
                )
                if script in ("pc3", "r1"):
                    sockets.append(processes[-1])
                deadline = time.monotonic() + 10
                while not (out / (flag + ".ready")).exists():
                    if processes[-1].poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError(script + " 시작 실패")
                    time.sleep(0.03)
            node(
                "ros_gz_bridge",
                "parameter_bridge",
                "-p",
                f"config_file:={tmp}/bridge.yaml",
            )
            spawn(
                [
                    sys.executable,
                    "-u",
                    str(Path(__file__).with_name("fixture.py")),
                    str(out),
                    "record" if args.record else "live",
                    "mute" if args.headless else "play",
                ]
            )
            for robot, domain in DOMAINS.items():
                node(
                    "ros_gz_bridge",
                    "parameter_bridge",
                    "-p",
                    f"config_file:={tmp}/{robot}.yaml",
                )
                node(
                    "robot_state_publisher",
                    "robot_state_publisher",
                    "--params-file",
                    str(tmp / "rsp.yaml"),
                )
                for pkg, name in NODES:
                    remap = (
                        ["-r", "cmd_vel:=cmd_vel_nav"]
                        if name
                        in ("controller_server", "behavior_server", "velocity_smoother")
                        else []
                    )
                    node(pkg, name, "--params-file", str(tmp / "nav.yaml"), *remap)
                names = [name for _, name in NODES]
                node(
                    "nav2_lifecycle_manager",
                    "lifecycle_manager",
                    "-p",
                    "autostart:=true",
                    "-p",
                    f"node_names:={names}",
                    "-p",
                    "bond_timeout:=8.0",
                )
                if args.rviz:
                    node(
                        "rviz2", "rviz2", options=["-d", str(ROOT / "config/lab.rviz")]
                    )
                name = robot.lower() + "_patrol_and_deploy"
                car = SCENE["incident"]
                formation = SCENE["formation"]
                # 이 월드는 +X가 도로 진행 방향이다. 차량 앞단을 완전히 지나야 차로에 진입한다.
                via = [
                    car["x"] + car["length"] / 2 + formation["pass_margin"],
                    formation["shoulder_y"],
                    0.0,
                ]
                role = SCENE[robot]["dispatch"]["role"]
                spawn(
                    [
                        sys.executable,
                        "-u",
                        str(navigation / "test/lab_drive.py"),
                        "--ros-args",
                        "-p",
                        "use_sim_time:=true",
                        "-p",
                        f"robot_id:={robot}",
                        "-p",
                        f"role:={role}",
                        *(["-p", f"shoulder_via:={via}"] if robot == "R1" else []),
                        "-r",
                        f"__node:={name}",
                        "-r",
                        "~/patrol_goal:=/lab/patrol_goal",
                        "-r",
                        "~/dispatch:=/lab/dispatch",
                        "-r",
                        "~/mission_ack:=/lab/mission_ack",
                        "-r",
                        "~/arrived:=/lab/arrived",
                    ]
                )
                pids[name] = processes[-1].pid
                if robot == "R2":
                    spawn(
                        [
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
                        ]
                    )
                    pids["r2_warning"] = processes[-1].pid
                # 로컬 관제 모의기는 ROS에 접속하지 않고 로봇별 중계기와 소켓으로만 소통한다.
                parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
                channels[robot] = parent
                spawn(
                    [
                        sys.executable,
                        "-u",
                        str(Path(__file__).with_name("bridge.py")),
                        robot,
                        str(child.fileno()),
                    ],
                    (child.fileno(),),
                )
                child.close()
                pids[robot.lower() + "_lab_bridge"] = processes[-1].pid
            print("노드 PID", pids)
            run(channels, processes, pids, args.listen, out)
            from fixture import evaluate

            evaluate(out)
        except KeyboardInterrupt:
            print("시험 종료")
        finally:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            # /clock 발행자가 사라지기 전에 시뮬레이션 시간을 구독하는 시험 노드부터 종료한다.
            clients = [
                p for p in processes if p.pid in pids.values() and p.poll() is None
            ]
            for p in clients:
                p.send_signal(signal.SIGINT)
            end = time.monotonic() + 1
            while any(p.poll() is None for p in clients) and time.monotonic() < end:
                time.sleep(0.05)
            # 수신 전용 클라이언트와 관제는 별도 ROS 종료 처리가 없다.
            for proc in sockets:
                if proc.poll() is None:
                    proc.terminate()
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                for p in processes:
                    if p.poll() is None:
                        try:
                            os.killpg(p.pid, sig)
                        except ProcessLookupError:
                            pass
                end = time.monotonic() + 2
                while (
                    any(p.poll() is None for p in processes) and time.monotonic() < end
                ):
                    time.sleep(0.08)
                if all(p.poll() is not None for p in processes):
                    break


if __name__ == "__main__":
    main()
