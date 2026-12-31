"""
===============================================================================
[파일 역할]    카메라 영상으로 도로·갓길과 차로 수를 알아내 내부 토픽으로 내보내는 노드.
[소속 파트]    vision
[핵심 로직]    1) 가장 새 영상만 받음 -> 2) 크기와 지연 검사 -> 3) road_perception으로 판단
               -> 4) JSON 발행. 믿을 수 없으면 valid=false와 이유를 보낸다 (Fail-Safe).
               로봇을 움직이는 명령은 내지 않는다.
[입출력 계약]  - Input : /oakd/rgb/image_raw/compressed (640x480, 10~15 Hz)
               - Output: /robot1/vision/road_observation (PC 1 내부용)
                         형식은 계약서에서 "팀 합의" 항목이라 임시로 std_msgs/String(JSON) 사용
[의존성/참고]  road_perception.py, vision/configs/road_observation.yaml, interface-contract-v1.md 2장
===============================================================================
"""

import json

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from vision_r1.road_perception import regions

REASON = {"OK": "ok", "SEG_ONLY": "lane_unknown", "UNKNOWN": "floor_unclear"}
SEEN = 0.02        # 화면의 이만큼은 칠해져야 도로나 갓길이 보인다고 함. 작은 얼룩을 거르기 위함


def message(robot_id, stamp, now, state=None, seg=None, lanes=None, fault=None, regions=None):
    """내보낼 내용을 만듦. 형식이 합의되면 이 함수만 바꾸면 됨.

    stamp, now: 찍은 시각과 지금(초). state, seg, lanes: road_perception.Road의 결과. fault: 판단을 못 한 이유.
    regions: road_perception.regions()의 결과. 계약서의 차로·갓길 ROI에 해당
    -> dict. valid는 도로·갓길을 믿어도 되는지, lane_count는 확실할 때만 숫자이고 아니면 null
    """
    seen = {} if seg is None else {k: bool((seg == v).mean() > SEEN) for k, v in (("road", 1), ("shoulder", 2))}
    return {
        "type": "road_observation", "robot_id": robot_id, "source_stamp": stamp,
        "latency_ms": round((now - stamp) * 1000, 1) if stamp else None,
        "valid": state in ("OK", "SEG_ONLY"), "reason": fault or REASON[state],
        "lane_count": lanes.n if state == "OK" else None,
        "road_visible": seen.get("road", False), "shoulder_visible": seen.get("shoulder", False),
        "image_size": [640, 480], "regions": regions or {},
    }


class RoadObservationNode(Node):
    """영상을 받아 도로 상태를 발행. road를 주면 모델 대신 씀(시험용)"""

    def __init__(self, road=None, **kwargs):
        """파라미터: robot_id, camera_topic, output_topic, weights, stale_seconds. weights가 틀리면 시작하지 않음"""
        super().__init__("road_observation_node", **kwargs)
        p = {k: self.declare_parameter(k, v).value for k, v in (
            ("robot_id", "R1"), ("camera_topic", "/oakd/rgb/image_raw/compressed"),
            ("output_topic", "/robot1/vision/road_observation"), ("weights", ""), ("stale_seconds", 1.0))}
        self.robot_id, self.stale = p["robot_id"], p["stale_seconds"]
        if road is None:
            from vision_r1.road_perception import Road
            road = Road(p["weights"])
            road(np.full((480, 640, 3), 110, np.uint8))     # 첫 추론은 느리므로 미리 실행
            road.t = road.miss = 0
        self.road = road
        self.img, self.done, self.told, self.start = None, 0.0, 0.0, None
        # 카메라가 BEST_EFFORT로 보내므로 맞춤. depth 1: 밀린 영상은 버리고 가장 새 영상만 봐야 지연이 쌓이지 않음
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CompressedImage, p["camera_topic"], self.on_image, newest)
        self.pub = self.create_publisher(String, p["output_topic"], 10)
        self.create_timer(0.01, self.step)

    def now(self):
        """지금 시각(초). 녹화를 재생할 때는 use_sim_time의 시각"""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_image(self, msg):
        """새 영상을 보관만 함. 추론은 step에서 해서 수신이 막히지 않게 함"""
        self.img = msg

    def send(self, **result):
        """message()의 결과를 발행"""
        self.told = self.now()
        self.pub.publish(String(data=json.dumps(message(self.robot_id, now=self.told, **result))))

    def step(self):
        """새 영상이 있으면 판단해 발행. 끊기거나 늦거나 크기가 다르면 valid=false로 알림"""
        m, self.img, now = self.img, None, self.now()
        self.start = self.start or now
        if m is None:
            if now - max(self.done, self.start) > self.stale and now - self.told > self.stale:
                self.send(stamp=self.done, fault="no_image")
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t <= self.done:                                  # 순서가 뒤바뀐 영상
            if self.done - t < 5:
                return
            self.done = 0.0                                 # 녹화를 처음부터 다시 틀면 시각이 되돌아감
        if now - t > self.stale:                            # 오래된 영상으로 판단하면 지금 상황과 다를 수 있음
            if now - self.told > self.stale:
                self.send(stamp=t, fault="image_late")
            return
        self.done = t
        img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None or img.shape[:2] != (480, 640):      # 로봇을 다시 켜면 704x704로 돌아감. 차로 계산 값은 640x480 기준
            size = "깨진 영상" if img is None else f"{img.shape[1]}x{img.shape[0]}"
            self.get_logger().warn(f"카메라 영상: {size}. 640x480으로 맞춰 주세요.", throttle_duration_sec=5)
            self.send(stamp=t, fault="image_size")
            return
        state, seg, lanes = self.road(img, t)
        self.send(stamp=t, state=state, seg=seg, lanes=lanes, regions=regions(state, seg, lanes))


def main():
    """노드 실행. Ctrl+C로 종료"""
    rclpy.init()
    node = RoadObservationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
