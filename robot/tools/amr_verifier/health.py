"""
=============================================================================
[파일 역할] 로봇 한 대의 기동·통신 및 담당 PC 부하를 제어와 분리해 관측한다.
[소속 파트] robot / tools / amr_verifier
[핵심 로직] 상태 전이 구독과 비동기 조회 → 저빈도 집계 → JSONL 저장
[입출력 계약] GetState와 센서·TF만 읽고 주행·상태 변경 명령은 발행하지 않는다.
             시각은 UTC, 간격은 단조 시계 기준 초, 수신 공백은 ms다.
[의존성/참고] ROS 2 Jazzy, psutil, 선택적 NVML·ping, 계약 §1.1·2, SDD §3.1.2
[격리] 실기는 해당 PC의 3 또는 4, 모의 시험은 로컬 82 또는 83만 사용한다.
=============================================================================
"""

import ctypes as C
import json
import os
import re
import signal
import subprocess
import sys
import time
from datetime import UTC, datetime
from functools import partial
from pathlib import Path

NODES = (
    "map_server",
    "amcl",
    "planner_server",
    "controller_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "bt_navigator",
)


class Rates:
    """원본 메시지 대신 구간별 건수와 최대 수신 공백만 보존한다."""

    def __init__(self, names):
        """첫 수신 전 경과 시간은 미측정으로 둔다."""
        self.last = dict.fromkeys(names)
        self.count = dict.fromkeys(names, 0)
        self.gap = dict.fromkeys(names, 0)

    def receive(self, name, _msg):
        """메시지 수신 사이의 긴 공백이 평균에 가려지지 않게 한다."""
        now = time.monotonic()
        prev = self.last[name]
        if prev is not None:
            self.gap[name] = max(self.gap[name], now - prev)
        self.last[name] = now
        self.count[name] += 1

    def sample(self, now, duration):
        """직전 구간의 수신 Hz·마지막 수신 경과·최장 공백을 반환한다."""
        row = {}
        for name, prev in self.last.items():
            row[name + "_hz"] = round(self.count[name] / duration, 2)
            age = None if prev is None else now - prev
            row[name + "_age_ms"] = None if age is None else round(age * 1000, 1)
            row[name + "_gap_ms"] = (
                None if age is None else round(max(age, self.gap[name]) * 1000, 1)
            )
            self.count[name] = self.gap[name] = 0
        return row


def gpu_reader():
    """매번 외부 명령을 실행하지 않고 NVIDIA 첫 장치 이용률을 읽는다. 미지원은 결측이다."""
    try:
        lib = C.CDLL("libnvidia-ml.so.1")
        handle = C.c_void_p()
        if lib.nvmlInit_v2() or lib.nvmlDeviceGetHandleByIndex_v2(0, C.byref(handle)):
            return
        query = lib.nvmlDeviceGetUtilizationRates
    except (AttributeError, OSError):
        return

    def read_gpu():
        """NVML의 GPU 사용률과 메모리 제어기 사용률 중 전자만 반환한다."""
        values = (C.c_uint * 2)()
        if not query(handle, values):
            return values[0]

    return read_gpu


class Host:
    """로컬 PC와 관측 프로세스 수치를 구분하고 선택적으로 로봇 IP 응답을 확인한다."""

    def __init__(self, peer):
        """사용률 차분 기준을 잡는다. 외부 호스트는 사용자가 지정할 때만 조회한다."""
        import psutil

        self.ps = psutil
        self.proc = psutil.Process()
        self.proc.cpu_percent()
        psutil.cpu_percent()
        self.prev = psutil.net_io_counters()
        self.gpu = gpu_reader()
        self.peer = peer
        self.ping = None
        self.sent = self.lost = 0
        self.rtt = None
        self.ping_error = False

    def network(self):
        """ICMP의 왕복 시간과 무응답률을 기록한다. DDS 패킷 손실로 환산하지 않는다."""
        if self.ping_error:
            return {"ping_error": True}
        if not self.peer:
            return {}
        if self.ping and self.ping.poll() is not None:
            result = self.ping.communicate()[0]
            match = re.search(r"time[=<]([\d.]+)", result)
            if self.ping.returncode in (0, 1):
                self.sent += 1
                self.lost += self.ping.returncode
            else:
                # 명령 자체가 거절된 경우에는 다음 표본부터 재시도하지 않는다.
                self.ping_error = True
                self.ping = None
                return {"ping_error": True}
            self.rtt = float(match[1]) if match else None
            self.ping = None
        if self.ping is None:
            try:
                self.ping = subprocess.Popen(
                    ["ping", "-n", "-c1", "-W1", self.peer],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                    env=dict(os.environ, LC_ALL="C"),
                )
            except OSError:
                self.ping_error = True
                return {"ping_error": True}
        return {
            "rtt_ms": self.rtt,
            "ping_n": self.sent,
            "loss_pct": round(100 * self.lost / self.sent, 2) if self.sent else None,
        }

    def sample(self, duration):
        """전체 인터페이스 누적량에서 초당 전송량과 드롭 증가량을 계산한다."""
        net = self.ps.net_io_counters()
        prev, self.prev = self.prev, net
        return dict(
            cpu_pct=self.ps.cpu_percent(),
            ram_pct=self.ps.virtual_memory().percent,
            gpu_pct=self.gpu() if self.gpu else None,
            observer_cpu=self.proc.cpu_percent(),
            observer_mib=round(self.proc.memory_info().rss / 2**20, 1),
            rx_kib_s=round((net.bytes_recv - prev.bytes_recv) / duration / 1024, 1),
            tx_kib_s=round((net.bytes_sent - prev.bytes_sent) / duration / 1024, 1),
            drops=max(0, net.dropin + net.dropout - prev.dropin - prev.dropout),
            **self.network(),
        )


class Lifecycle:
    """노드별 마지막 전이를 보고, 중간에 관측을 시작했거나 응답이 끊기면 다시 조회한다."""

    def __init__(self, node):
        """GetState만 요청한다. 늦게 응답하는 노드의 요청은 하나로 제한한다."""
        from lifecycle_msgs.msg import TransitionEvent
        from lifecycle_msgs.srv import GetState
        from rclpy.qos import qos_profile_sensor_data

        self.request = GetState.Request
        self.clients = {}
        self.pending = {}
        self.states = dict.fromkeys(NODES, "미발견")
        self.due = dict.fromkeys(NODES, 0)
        for name in NODES:
            self.clients[name] = node.create_client(GetState, "/" + name + "/get_state")
            node.create_subscription(
                TransitionEvent,
                "/" + name + "/transition_event",
                partial(self.changed, name),
                qos_profile_sensor_data,
            )

    def changed(self, name, event):
        """전이 이전에 요청한 응답은 새 상태를 덮어쓰지 못하게 한다."""
        self.states[name] = event.goal_state.label
        if name in self.pending:
            self.pending.pop(name)[0].cancel()
        self.due[name] = 0

    def poll(self, now):
        """서비스 유실과 응답 지연을 구분하고 오래된 active 표시는 지운다."""
        for name, client in self.clients.items():
            if not client.service_is_ready():
                if name in self.pending:
                    self.pending.pop(name)[0].cancel()
                self.states[name] = "미발견"
                self.due[name] = 0
                continue
            if name in self.pending:
                future, start = self.pending[name]
                if future.done():
                    self.states[name] = (
                        "응답 오류"
                        if future.exception()
                        else future.result().current_state.label
                    )
                elif now - start >= 1.5:
                    future.cancel()
                    self.states[name] = "응답 지연"
                else:
                    continue
                del self.pending[name]
            if now >= self.due[name]:
                self.pending[name] = (client.call_async(self.request()), now)
                self.due[name] = now + 3
                if self.states[name] == "미발견":
                    self.states[name] = "조회 중"
        return {"lc_" + k: v for k, v in self.states.items()}


def observe(folder, role, mode, seconds=300, peer=None, pc3=None):
    """한 도메인의 상태를 초당 한 번 저장한다. 제어 콜백과 별도 프로세스에서만 실행한다."""
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from irobot_create_msgs.msg import AudioNoteVector
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data as qos
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import BatteryState, LaserScan
    from tf2_msgs.msg import TFMessage

    sim = mode != "field"
    expected = (82 if sim else 3) + (role == "R2")
    if os.getenv("ROS_DOMAIN_ID") != str(expected):
        raise ValueError(f"{role} ROS_DOMAIN_ID={expected} 확인")
    os.nice(8)
    # ROS 컨텍스트가 먼저 해제되면 대기 중인 GetState 콜백과 충돌할 수 있다.
    closing = False

    def stop(*_):
        """대기 루프를 빠져나간 뒤 executor, 노드, ROS 순서로 정리한다."""
        nonlocal closing
        closing = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Node(
        "amr_health_" + role.lower(),
        enable_rosout=False,
        start_parameter_services=False,
    )
    host = Host(peer)
    nav = mode != "rear"
    topics = {"cmd_audio": AudioNoteVector} if role == "R2" else {}
    if nav:
        topics.update(
            scan=LaserScan,
            odom=Odometry,
            amcl_pose=PoseWithCovarianceStamped,
            initialpose=PoseWithCovarianceStamped,
            cmd_vel=Twist,
        )
        if not sim:
            topics["battery_state"] = BatteryState
        life = Lifecycle(node)
    rates = Rates(topics)
    delay = None

    def receive_odom(msg):
        """실기만 헤더 시각과 수신 시각을 비교한다. 역전·미설정 시각은 측정에서 제외한다."""
        nonlocal delay
        rates.receive("odom", msg)
        stamp = msg.header.stamp
        sent = stamp.sec * 10**9 + stamp.nanosec
        now = time.time_ns()
        delay = round((now - sent) / 1e6, 2) if 0 < sent <= now else None

    # BEST_EFFORT는 발행 측의 재전송을 요구하지 않는다. 메시지 본문은 보관하지 않는다.
    for name, kind in topics.items():
        if not sim and name == "odom":
            node.create_subscription(kind, "/odom", receive_odom, qos)
            continue
        node.create_subscription(
            kind, "/" + name, partial(rates.receive, name), qos, raw=True
        )
    frames = {}

    def tf_seen(msg):
        """위치 추정과 바퀴 TF의 최신 수신 시점을 별도로 추적한다."""
        for t in msg.transforms:
            parent, child = t.header.frame_id.strip("/"), t.child_frame_id.strip("/")
            if (parent, child) == ("map", "odom"):
                frames["map_odom"] = time.monotonic()
            if parent == "odom" and child in ("base_link", "base_footprint"):
                frames["odom_base"] = time.monotonic()

    if nav:
        node.create_subscription(TFMessage, "/tf", tf_seen, qos)
    start = prev = time.monotonic()

    def save_sample():
        """진단 시계는 Gazebo가 정지해도 계속 간다. 실기 PC의 TCP 연결은 WS 수신 보증이 아니다."""
        nonlocal prev, delay
        if sim and (folder / "raw" / "result.json").exists():
            # Gazebo 종료 중 사라지는 노드를 주행 중 장애로 집계하지 않는다.
            return
        now = time.monotonic()
        row = dict(
            t=round(now - start, 3),
            utc=datetime.now(UTC).isoformat(),
            role=role,
            mode=mode,
            **rates.sample(now, now - prev),
            **host.sample(now - prev),
        )
        prev = now
        if not sim:
            row["odom_delay_ms"] = delay
            delay = None
        if nav:
            names = {name for name, _ in node.get_node_names_and_namespaces()}
            row.update(life.poll(now))
            row["manager"] = any(n.startswith("lifecycle_manager") for n in names)
            row["action"] = any(
                s == "/navigate_to_pose/_action/send_goal"
                for s, _ in node.get_service_names_and_types()
            )
            for frame in ("map_odom", "odom_base"):
                row[frame] = frame in frames and now - frames[frame] <= 1
        if sim:
            raw = folder / "raw"
            for rid in ("R1", "R2") if not nav else (role,):
                row["ws_" + rid] = (raw / (rid + ".ready")).exists() and not (
                    raw / (rid + ".closed")
                ).exists()
        elif pc3:
            try:
                row["pc3_tcp"] = any(
                    c.raddr == (pc3, 8000) and c.status == "ESTABLISHED"
                    for c in host.ps.net_connections("tcp4")
                )
            except (OSError, host.ps.AccessDenied):
                row["pc3_tcp"] = None
        out.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")

    node.create_timer(1, save_sample)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        with (folder / f"health_{role}.jsonl").open("x", buffering=1) as out:
            while not closing and rclpy.ok() and time.monotonic() - start < seconds:
                executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if host.ping:
            host.ping.wait(timeout=2)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    observe(Path(os.environ["AMR_RUN_DIR"]).parent, sys.argv[1], sys.argv[2])
