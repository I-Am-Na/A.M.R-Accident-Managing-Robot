"""
===============================================================================
[파일 역할] OAK-D 모의 센서로 차량 접근을 추정해 관제로 위험 신호를 보낸다.
[소속 파트] 로컬 PC 2 · R2
[핵심 로직] 동시각 RGB·깊이 영상 처리 → 경로 판단 → 임계점 최초 통과 시 한 번 전송
[입출력 계약] /oakd/rgb/image_raw/compressed, /oakd/stereo/image_raw, /oakd/camera_info
             evade_signal을 R2 경고 노드와 관제에 보내고 return_dock을 전달한다.
[의존성/참고] 계약 V1.1 §2·3.1, OpenCV, message_filters
[실행 조건] 정지한 R2의 WARN 한 건. Gazebo 차량 속도와 정답 위치는 구독하지 않는다.
===============================================================================
"""

import json
import sys
import time
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
from wire import require_lab
from rclpy.qos import qos_profile_sensor_data as qos
from risk import Approach, front_face
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from websockets.sync.client import connect
from wire import URL, signal_for, trace, validate


def watch(folder, event):
    """이미지 헤더 시각으로 속도를 추정하고 증빙은 WebSocket 전송 뒤에 저장한다."""
    node = rclpy.create_node("r2_rear_watch_lab")
    # PC 2 내부 전용 JSON 복사본이다. 팀 간 신규 토픽이나 외부 메시지는 만들지 않는다.
    alerts = node.create_publisher(String, "/r2_warning/evade_signal", 5)
    approval = node.create_publisher(String, "/r2_warning/return_dock", 5)
    cam = None
    sent = False
    arrived = False

    def arm(msg):
        """R2의 Nav2 성공 응답을 수신한 뒤부터 정차 차량에 대한 감시를 시작한다."""
        nonlocal arrived
        ack = json.loads(msg.data)["ack"]
        if (
            ack["status"] == "ARRIVED"
            and ack["robot_id"] == "R2"
            and ack["event_id"] == event
        ):
            arrived = True

    node.create_subscription(String, "/lab/arrived", arm, 1)

    estimator = Approach()
    cv2.setNumThreads(1)

    def calibration(msg):
        """시뮬레이터의 정렬된 카메라 내부 파라미터를 보관한다."""
        nonlocal cam
        cam = msg

    def frame(rgb, depth):
        """촬영 시각이 같은 640×480 두 영상만 받는다. 오래된 표본은 전송하지 않는다."""
        nonlocal sent
        begin = time.monotonic_ns()
        if cam is None or not arrived:
            return
        if (
            (depth.width, depth.height, depth.encoding) != (640, 480, "32FC1")
            or cam.width != 640
            or cam.height != 480
            or cam.k[0] <= 0
        ):
            raise ValueError("가상 카메라의 깊이 단위 또는 내부 파라미터 불일치")
        if rgb.header.frame_id != depth.header.frame_id:
            raise ValueError("정렬되지 않은 RGB와 깊이 프레임")
        t = depth.header.stamp
        ns = t.sec * 10**9 + t.nanosec
        bgr = cv2.imdecode(np.frombuffer(rgb.data, np.uint8), cv2.IMREAD_COLOR)
        d = np.frombuffer(depth.data, ">f4" if depth.is_bigendian else "<f4").reshape(
            480, depth.step // 4
        )[:, :640]
        if bgr is None or bgr.shape[:2] != d.shape:
            raise ValueError("영상 해상도 불일치")
        row = estimator.update(ns / 1e9, front_face(bgr, d, cam.k[0], cam.k[2]))
        if row["risk"] and not sent:
            signal = signal_for(event, row)
            if (
                not validate(signal, event, "evade_signal")
                or time.monotonic_ns() - begin > 500_000_000
            ):
                raise RuntimeError("위험 신호 형식 오류 또는 처리 지연")
            packet = json.dumps(signal, allow_nan=False)
            # 부저는 PC 3 응답을 기다리지 않고 전환한다. 관제 전송도 파일 기록보다 앞서 처리한다.
            alerts.publish(String(data=packet))
            before = time.monotonic_ns()
            ws.send(packet)
            sent = True
            trace(
                folder,
                "r2",
                frame_ns=begin,
                send_ns=before,
                sim_s=row["sim_s"],
                sent=signal,
            )
            np.save(folder / "signal_depth_m.npy", d)
            (folder / "signal_rgb.jpg").write_bytes(bytes(rgb.data))
        print(json.dumps(row, allow_nan=False), file=log, flush=True)
        if not (folder / "frames.ready").exists():
            (folder / "frames.ready").touch()

    def receive():
        """WebSocket에서 도착한 관제 종료 승인을 영상 콜백과 분리해 비차단으로 전달한다."""
        try:
            packet = ws.recv(timeout=0)
        except TimeoutError:
            return
        if json.loads(packet).get("type") == "return_dock":
            approval.publish(String(data=packet))

    node.create_subscription(CameraInfo, "/oakd/camera_info", calibration, qos)
    rgb = message_filters.Subscriber(
        node, CompressedImage, "/oakd/rgb/image_raw/compressed", qos_profile=qos
    )
    dep = message_filters.Subscriber(
        node, Image, "/oakd/stereo/image_raw", qos_profile=qos
    )
    pair = message_filters.TimeSynchronizer([rgb, dep], 5)
    pair.registerCallback(frame)
    with (
        connect(URL + "R2", compression=None) as ws,
        (folder / "measurements.jsonl").open("w") as log,
    ):
        node.create_timer(0.02, receive)
        rclpy.spin(node)


if __name__ == "__main__":
    require_lab("R2")
    rclpy.init()
    try:
        watch(Path(sys.argv[1]), sys.argv[2])
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
