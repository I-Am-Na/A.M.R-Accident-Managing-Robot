"""
===============================================================================
[파일 역할]    카메라 위치 보정 노드를 실제로 켜서 영상 -> AMCL 보정 요청까지 확인
[소속 파트]    robot
[핵심 로직]    가짜 AMCL·tf·카메라를 만들고 초당 2장으로 영상을 보내, 고친 위치가
               실제 위치와 같은지 검사 (이 PC 안의 별도 도메인에서만 통신)
[입출력 계약]  없음
[의존성/참고]  pytest, line_tracker_node.py, test_line_tracker.py(가상 영상)
===============================================================================
"""

import json
import math
import time

from amr_navigation.line_tracker_node import LineTrackerNode
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav2_msgs.srv import SetInitialPose
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from test_line_tracker import draw, draw_labels, MATRIX, POSITION, ROTATION, to_scores
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


@pytest.fixture
def context(monkeypatch):
    """실제 로봇이나 실행 중인 시뮬레이션과 섞이지 않게 격리한 ROS 환경."""
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=97)
    yield context
    rclpy.shutdown(context=context)


def transform(parent, child, stamp, xyz=(0.0, 0.0, 0.0), q=(0.0, 0.0, 0.0, 1.0)):
    """tf 메시지를 만든다."""
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id, msg.header.stamp = parent, child, stamp
    move, turn = msg.transform.translation, msg.transform.rotation
    move.x, move.y, move.z = xyz
    turn.x, turn.y, turn.z, turn.w = q
    return msg


def test_sparse_images_correct_amcl(tmp_path, context):
    """영상이 초당 2장뿐이어도, 선에서 38cm로 잘못 안 위치를 실제 30cm로 고쳐야 한다."""
    path = tmp_path / 'semantic_map.json'
    path.write_text(json.dumps({'shoulder': {'red_lines': [[[0, 0], [6, 0]]]}}))
    tracker = LineTrackerNode(context=context, parameter_overrides=[
        Parameter('semantic_map', value=str(path)), Parameter('camera_topic', value='cam/image')])
    helper = rclpy.create_node('helper', context=context)
    requests = []
    helper.create_service(
        SetInitialPose, 'set_initial_pose',
        lambda request, response: requests.append(request.pose) or response)
    images = helper.create_publisher(Image, 'cam/image', 1)
    infos = helper.create_publisher(CameraInfo, 'cam/camera_info', 1)
    # 실제 AMCL처럼 늦게 켜진 노드도 마지막 값을 받는 QoS로 보낸다.
    amcl = helper.create_publisher(
        PoseWithCovarianceStamped, 'amcl_pose',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    static, moving = StaticTransformBroadcaster(helper), TransformBroadcaster(helper)
    now = helper.get_clock().now().to_msg()
    static.sendTransform([
        transform('base_link', 'camera', now, (-0.06, 0.0, 0.244), (-0.5, 0.5, -0.5, 0.5)),
        transform('map', 'odom', now, (2.0, -0.38, 0.0))])

    pixels = draw(0.30, 0.0)
    image = Image(height=480, width=640, encoding='bgr8', step=1920, data=pixels.tobytes())
    info = CameraInfo(height=480, width=640, k=MATRIX.ravel().tolist(), d=[0.0] * 5)
    pose = PoseWithCovarianceStamped()
    pose.pose.covariance[0] = pose.pose.covariance[7] = 0.01
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(tracker)
    executor.add_node(helper)
    next_image, deadline = time.monotonic() + 1.0, time.monotonic() + 10.0
    while not requests and time.monotonic() < deadline:
        stamp = helper.get_clock().now().to_msg()
        moving.sendTransform(transform('odom', 'base_link', stamp))
        if time.monotonic() >= next_image:
            next_image += 0.5
            image.header.stamp, image.header.frame_id = stamp, 'camera'
            images.publish(image)
            infos.publish(info)
            amcl.publish(pose)
        executor.spin_once(timeout_sec=0.02)
    executor.shutdown()
    tracker.destroy_node()
    helper.destroy_node()
    assert requests, '보정 요청이 나가지 않았다'
    fixed = requests[0].pose.pose
    assert fixed.position.x == pytest.approx(2.0, abs=0.01)
    assert fixed.position.y == pytest.approx(-0.30, abs=0.015)
    assert 2 * math.atan2(fixed.orientation.z, fixed.orientation.w) == pytest.approx(0, abs=0.02)


@pytest.mark.parametrize('camera, info', [
    ('image', '/robot11/camera_info'),
    ('image/compressed', '/robot11/camera_info'),
    ('/image', '/camera_info'),
    ('oakd/rgb/image_raw/compressed', '/robot11/oakd/rgb/camera_info'),
])
def test_camera_info_topic(tmp_path, context, camera, info):
    """상대 이름에는 네임스페이스가 붙고, 절대 이름은 그대로여야 한다."""
    path = tmp_path / 'semantic_map.json'
    path.write_text(json.dumps({'shoulder': {'red_lines': [[[0, 0], [6, 0]]]}}))
    tracker = LineTrackerNode(context=context, namespace='robot11', parameter_overrides=[
        Parameter('semantic_map', value=str(path)), Parameter('camera_topic', value=camera)])
    topics = [s.topic_name for s in tracker.subscriptions]
    tracker.destroy_node()
    assert info in topics


@pytest.fixture
def tracker(context):
    """모델 자리에 가짜를 넣을 노드."""
    tracker = LineTrackerNode(context=context)
    yield tracker
    tracker.destroy_node()


class FakeSegmenter:
    """부른 횟수를 세고, 정한 확률 배열을 주거나 오류를 낸다."""

    def __init__(self, error=None):
        self.calls, self.error = 0, error

    def segment(self, bgr):
        """GPU 메모리 부족처럼 도중에 실패하는 경우도 흉내 낸다."""
        self.calls += 1
        if self.error:
            raise self.error
        return to_scores(draw_labels(0.3, 0.0))


CAMERA = (MATRIX, np.zeros(5), ROTATION, POSITION)
BLANK = np.full((480, 640, 3), 110, np.uint8)


def test_model_is_used_only_when_color_fails(tracker):
    """빨간 선이 보이면 모델을 부르지 않고, 안 보이면 초당 5번까지만 부른다."""
    tracker._segmenter = FakeSegmenter()
    assert tracker._measure(draw(0.3, 0.0), *CAMERA)[1] is False
    assert tracker._segmenter.calls == 0
    measured, by_model = tracker._measure(BLANK, *CAMERA)
    assert by_model and measured[0] == pytest.approx(0.3, abs=0.01)
    assert tracker._measure(BLANK, *CAMERA) == (None, False)
    assert tracker._segmenter.calls == 1


def test_model_failure_turns_it_off(tracker, tmp_path):
    """모델이 없거나 도중에 실패해도 노드는 죽지 않고 빨간색만으로 계속해야 한다."""
    assert tracker._load_segmenter('') is None
    assert tracker._load_segmenter(str(tmp_path)) is None
    tracker._segmenter = FakeSegmenter(RuntimeError('out of memory'))
    assert tracker._measure(BLANK, *CAMERA) == (None, False)
    assert tracker._segmenter is None
    assert tracker._measure(draw(0.3, 0.0), *CAMERA)[0] is not None
