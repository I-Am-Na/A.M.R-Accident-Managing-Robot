"""
===============================================================================
[파일 역할] 로봇 하나의 모의 관제 중계와 시험 계측을 담당한다.
[소속 파트] robot / Gazebo 시험 전용
[핵심 로직] AMCL 구독 확인·초기 정렬 → 간격 제어 및 R1 라이다 감지 → 명령 중계와 결과 관측
[입출력 계약] 관제 JSON은 로컬 소켓을 거쳐 /lab/ 내부 토픽으로 전달한다.
             /ground_truth는 시험 채점에만 사용한다.
[의존성/참고] ROS 2 Jazzy, 계약 §2·3.1, 오디오 계측
[실행 조건] 로봇별 격리 도메인에서만 실행하며 실제 PC 3와 통신하지 않는다.
===============================================================================
"""

import json
import math
import socket
import sys
import time
from datetime import UTC, datetime

import rclpy
from wire import require_lab
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from irobot_create_msgs.msg import AudioNoteVector
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from world import SCENE


def pose_tuple(pose):
    """평면 좌표와 방향을 m, m, rad로 읽는다."""
    q = pose.orientation
    return (
        pose.position.x,
        pose.position.y,
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y)),
    )


def set_pose(stamped, values, now):
    """초기 자세와 목표를 같은 map 기준으로 설정한다."""
    stamped.header.frame_id = "map"
    stamped.header.stamp = now.to_msg()
    pose = (
        stamped.pose.pose
        if isinstance(stamped, PoseWithCovarianceStamped)
        else stamped.pose
    )
    pose.position.x, pose.position.y, yaw = values
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)


def error(a, b):
    """±π 경계를 고려한 거리와 방향의 절대 오차를 구한다."""
    return math.dist(a[:2], b[:2]), abs(math.remainder(a[2] - b[2], math.tau))


def run(robot, pipe):
    """중계기 한 개를 실행한다. 명령을 임의로 만들지 않으며 예외는 감독 프로세스로 전파한다."""
    n = Node(robot.lower() + "_lab_bridge")
    clock = n.get_clock()
    data = {}
    start = SCENE[robot]["start"]

    def send(kind, value):
        """실제 수신한 자료와 해당 노드의 가상 시각을 로컬 시험기로 보낸다."""
        pipe.send(json.dumps([kind, clock.now().nanoseconds / 1e9, value]).encode())

    def audio(msg):
        """ROS 부저의 발행 시각을 기록한다."""
        stamp = msg.header.stamp
        pattern = [
            [n.frequency, n.max_runtime.sec * 1000 + n.max_runtime.nanosec / 1e6]
            for n in msg.notes
        ]
        send("beep", [stamp.sec + stamp.nanosec / 1e9, pattern, msg.append])

    def status(msg):
        """Nav2가 보고한 실제 목표 UUID와 상태가 바뀐 경우에만 기록한다."""
        for item in msg.status_list:
            uid = bytes(item.goal_info.goal_id.uuid).hex()
            if data.get(uid) != item.status:
                data[uid] = item.status
                send("action", [uid, item.status])

    # 센서 표본은 최신값을 우선하고 단발 명령, 응답과 부저는 RELIABLE로 관찰한다.
    for key, cls in [
        ("scan", LaserScan),
        ("ground_truth", Odometry),
        ("amcl_pose", PoseWithCovarianceStamped),
        ("odom", Odometry),
    ]:
        n.create_subscription(
            cls,
            "/" + key,
            lambda m, k=key: data.update({k: m}),
            qos_profile_sensor_data,
        )
    n.create_subscription(
        GoalStatusArray, "/navigate_to_pose/_action/status", status, 10
    )
    n.create_subscription(AudioNoteVector, "/cmd_audio", audio, 10)
    for key in ("mission_ack", "stopped"):
        n.create_subscription(
            String, "/lab/" + key, lambda m, k=key: send(k, json.loads(m.data)), 5
        )
    initial = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    patrol = n.create_publisher(PoseStamped, "/lab/patrol_goal", 1)
    dispatch = n.create_publisher(String, "/lab/dispatch", 5)

    speed = n.create_publisher(SpeedLimit, "/speed_limit", 1)

    def limit(value):
        """순찰 속도 상한만 조정한다. 비상 배치 때는 Nav2의 원래 설정으로 복귀한다."""
        speed.publish(SpeedLimit(percentage=False, speed_limit=float(value)))

    def active(name):
        """수명주기 서비스가 active를 반환할 때까지 기다린다. 전체 제한은 감독자가 관리한다."""
        cli = n.create_client(GetState, "/" + name + "/get_state")
        while not cli.service_is_ready():
            rclpy.spin_once(n, timeout_sec=0.1)
        while True:
            f = cli.call_async(GetState.Request())
            rclpy.spin_until_future_complete(n, f)
            if f.result().current_state.label == "active":
                return
            rclpy.spin_once(n, timeout_sec=0.1)
            time.sleep(0.1)

    active("amcl")
    while not (
        # 관측기나 RViz만 구독한 시점에 일회성 초기 자세를 보내면 AMCL이 놓친다.
        any(
            sub.node_name == "amcl"
            for sub in n.get_subscriptions_info_by_topic("/initialpose")
        )
        and "odom" in data
        and clock.now().nanoseconds
    ):
        rclpy.spin_once(n)
    pose = PoseWithCovarianceStamped()
    set_pose(pose, start, clock.now())
    pose.pose.covariance[0] = pose.pose.covariance[7] = 0.06**2
    pose.pose.covariance[35] = 0.05**2
    initial.publish(pose)
    active("bt_navigator")
    while not (
        "amcl_pose" in data
        and "ground_truth" in data
        and dispatch.get_subscription_count()
        and patrol.get_subscription_count()
        and (
            robot == "R1"
            or (
                n.count_subscribers("/r2_warning/return_dock")
                and n.count_subscribers("/lab/arrived")
                and n.count_publishers("/cmd_audio")
            )
        )
    ):
        rclpy.spin_once(n)
    origin = pose_tuple(data["odom"].pose.pose)
    send(
        "ready",
        {
            "nodes": sorted(n.get_node_names()),
            "init_error": error(
                pose_tuple(data["amcl_pose"].pose.pose),
                pose_tuple(data["ground_truth"].pose.pose),
            )[0],
            "audio_publishers": [
                p.node_name for p in n.get_publishers_info_by_topic("/cmd_audio")
            ],
        },
    )

    patrolling = False
    reported = False
    tf = Buffer()
    _listener = TransformListener(tf, n) if robot == "R1" else None

    def detect():
        """알려진 시험 차량의 위치에서 전방 라이다 반사가 3개 이상이면 모의 사고를 한 번 보고한다."""
        nonlocal reported
        scan = data.get("scan")
        if scan is None or scan is data.get("last_scan"):
            return
        # 센서의 장착 회전과 이동량을 포함한 스캔 당시의 지도 좌표를 사용한다.
        try:
            transform = tf.lookup_transform(
                "map", scan.header.frame_id, Time.from_msg(scan.header.stamp)
            ).transform
        except TransformException:
            return
        data["last_scan"] = scan
        x, y = transform.translation.x, transform.translation.y
        q = transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        car = SCENE["incident"]
        if x >= car["x"] - car["length"] / 2:
            return
        # 실제 비전 분류기가 없는 시험이다. AMCL과 /scan만으로 고정 모형의 차체 주변을 대조한다.
        hits = 0
        for i, r in enumerate(scan.ranges):
            if not scan.range_min <= r <= SCENE["formation"]["detect_range"]:
                continue
            a = yaw + scan.angle_min + i * scan.angle_increment
            if (
                abs(x + r * math.cos(a) - car["x"]) <= car["length"] / 2 + 0.14
                and abs(y + r * math.sin(a) - car["y"]) <= 0.145 + 0.14
            ):
                hits += 1
        if hits >= 3:
            reported = True
            print(f"R1 라이다 · 모형 반사 {hits}개 · AMCL {x:.2f}, {y:.2f}")
            send(
                "incident_detected",
                {
                    "type": "incident_detected",
                    "robot_id": "R1",
                    "timestamp": datetime.now(UTC).isoformat(timespec="milliseconds"),
                    "segment_id": "POC-SEG-01",
                    "event_type": "ACCIDENT",
                    "map_position": {k: car[k] for k in ("x", "y", "yaw")},
                    "confidence": 1.0,
                    "decision_reason": "lab_scan_fixture",
                },
            )

    def tick():
        """가상 시계 20 Hz로 속도와 위치를 계측하고 대기 중인 모의 명령을 전달한다."""
        nonlocal patrolling
        if robot == "R1" and patrolling and not reported:
            detect()
        odom = data["odom"]
        truth = data["ground_truth"]
        t = truth.header.stamp
        send(
            "sample",
            [
                error(pose_tuple(odom.pose.pose), origin)[0],
                odom.twist.twist.linear.x,
                *pose_tuple(truth.pose.pose),
                t.sec + t.nanosec / 1e9,
            ],
        )
        try:
            cmd = json.loads(pipe.recv(65536))
        except BlockingIOError:
            return
        if cmd["type"] == "start_patrol":
            patrolling = True
            limit(0.28)
            msg = PoseStamped()
            set_pose(msg, SCENE[robot]["patrol"], clock.now())
            patrol.publish(msg)
        elif cmd["type"] == "lab_speed_limit" and patrolling:
            limit(cmd["value"])
        elif cmd["type"] == "dispatch_emergency":
            patrolling = False
            limit(0)
            dispatch.publish(String(data=json.dumps(cmd)))

    pipe.setblocking(False)
    n.create_timer(0.05, tick)
    rclpy.spin(n)


if __name__ == "__main__":
    require_lab(sys.argv[1])
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    try:
        run(
            sys.argv[1],
            socket.socket(fileno=int(sys.argv[2])),
        )
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
