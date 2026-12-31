#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    로봇 카메라 영상에서 빨간 갓길 선을 찾아 초록색으로 덧그려 보여준다.
               (눈으로 확인하는 용도. 주행 제어에는 쓰지 않는다)
[소속 파트]    robot
[핵심 로직]    1) 영상 수신 -> 2) 빨간색 추출 -> 3) 가늘고 긴 모양만 선으로 인정
               -> 4) 덧그리기, 왼쪽 선이면 LEFT OK 표시 -> 5) 영상이 끊기면 경고 표시
[입출력 계약]  - Input : /<ns>/oakd/rgb/image_raw/compressed (다른 토픽은 --topic)
               - Output: 화면 창 (토픽 발행 없음). s = 원본 저장, q = 종료
[의존성/참고]  OpenCV, amr_navigation/red_line.py(판정), interface-contract-v1.md 2장
               실행: python3 robot/scripts/view_red_line.py robot11
===============================================================================
"""

import argparse
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

# 주행 노드와 같은 판정을 보여주도록 같은 코드를 쓴다(빌드 없이도 실행되게 경로를 직접 추가).
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/amr_navigation'))
from amr_navigation.red_line import find_red_lines, line_on_left, to_bgr  # noqa: E402

WINDOW = 'red line'
# 이 시간 넘게 새 영상이 없으면 멈춘 화면을 현재 상황으로 착각하지 않게 경고한다.
STALE_SEC = 1.0


def draw_overlay(bgr, lines):
    """원본은 그대로 두고, 찾은 선을 반투명 초록색으로 칠한 새 영상을 반환한다."""
    painted = bgr.copy()
    cv2.drawContours(painted, lines, -1, (0, 255, 0), cv2.FILLED)
    view = cv2.addWeighted(painted, 0.5, bgr, 0.5, 0)
    cv2.drawContours(view, lines, -1, (0, 255, 0), 2)
    text = f'RED LINE: {len(lines)}' if lines else 'NO RED LINE'
    if line_on_left(lines, bgr.shape[1]):
        text += ' (LEFT OK)'
    put_text(view, text, 30, (0, 255, 0) if lines else (0, 200, 255))
    return view


def put_text(image, text, y, color):
    """밝은 바닥에서도 읽히도록 검은 테두리를 두른 글자를 쓴다(OpenCV는 한글 미지원)."""
    for tint, thickness in (((0, 0, 0), 5), (color, 2)):
        cv2.putText(image, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, tint, thickness)


class CameraReader(Node):
    """가장 최근 영상 한 장만 보관한다. 처리가 밀려도 오래된 영상을 보여주지 않기 위함이다."""

    def __init__(self, topic):
        """topic: 이름이 /compressed로 끝나면 JPEG, 아니면 원본(rgb8/bgr8) 영상으로 받는다."""
        super().__init__('red_line_viewer')
        self.frame = None
        self.received_at = None
        kind = CompressedImage if topic.endswith('/compressed') else Image
        # 카메라는 BEST_EFFORT로 온다. RELIABLE로 구독하면 영상을 받지 못한다.
        self.create_subscription(kind, topic, self._on_image, qos_profile_sensor_data)

    def _on_image(self, msg):
        """메시지를 BGR 영상으로 바꾼다. 깨진 프레임이나 모르는 형식은 버린다."""
        frame = to_bgr(msg)
        if frame is None:
            self.get_logger().warning('읽을 수 없는 영상입니다.', throttle_duration_sec=5.0)
            return
        self.frame = frame
        self.received_at = time.monotonic()


def main():
    """창을 띄우고 q를 누르거나 창을 닫을 때까지 갱신한다."""
    parser = argparse.ArgumentParser(description='빨간 갓길 선 보기')
    parser.add_argument('robot', help='로봇 이름. 예) robot11')
    parser.add_argument('--topic', default='oakd/rgb/image_raw/compressed')
    args = parser.parse_args()

    rclpy.init()
    topic = f'/{args.robot}/{args.topic}'
    node = CameraReader(topic)
    print(f'{topic} 기다리는 중. 영상이 없으면 로봇이 도킹 상태(카메라 절전)인지 확인하세요.', flush=True)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, 960, 720)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.frame is None:
                view = np.zeros((480, 640, 3), np.uint8)
                put_text(view, 'WAITING FOR CAMERA', 30, (0, 200, 255))
            else:
                view = draw_overlay(node.frame, find_red_lines(node.frame))
                age = time.monotonic() - node.received_at
                if age > STALE_SEC:
                    put_text(view, f'OLD IMAGE {age:.0f}s', 65, (0, 0, 255))
            cv2.imshow(WINDOW, view)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord('s') and node.frame is not None:
                path = Path.home() / time.strftime('red_line_%Y%m%d_%H%M%S.jpg')
                cv2.imwrite(str(path), node.frame)
                print(f'원본 저장: {path}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
