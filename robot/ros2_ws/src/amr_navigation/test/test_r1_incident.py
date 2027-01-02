"""
===============================================================================
[파일 역할] R1 사고 판정과 지도 좌표, 잘못된 입력 차단 및 ROS 전달을 검증한다.
[소속 파트] robot / amr_navigation / test
[핵심 로직] 합성 직선 차로와 차체 깊이 → 실제 역투영·TF·판단 → 계약 필드 대조
[입출력 계약] Vision 임시 JSON, Image, CameraInfo, TF → 내부 incident_detected
[의존성/참고] SDD S-02, 계약 §3.1, pytest, ROS 2 Jazzy
[실행 조건] 로컬 격리, 로봇·관제 미연결. 실물 정확도나 지연을 보증하지 않는다.
===============================================================================
"""
from copy import deepcopy
from datetime import datetime
import json
from math import pi
import time

from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from amr_navigation.r1_incident import Incident, candidates
from amr_navigation.r1_incident_node import R1IncidentNode, depth_m


def scene(label='vehicle_crash'):
    """바닥을 내려다보는 합성 카메라에서 차체 윗면과 차로 다각형을 만든다."""
    track = dict(track_id=1, confidence=.91, box=[240, 200, 400, 280],
                 position_m=None, **{'class': label})
    common = dict(robot_id='R1', image_size=[640, 480], valid=True, reason='ok')
    tracks = dict(type='metric_tracks', tracks=[track], **common)
    road = dict(type='road_observation', lane_count=2, road_visible=True,
                regions={'lane_1': [[200, 100], [440, 100], [440, 479], [200, 479]]}, **common)
    depth = np.ones((480, 640), np.float32)
    info = CameraInfo(width=640, height=480, k=[500., 0., 320., 0., 500., 240., 0., 0., 1.])
    tf = TransformStamped()
    tf.header.frame_id = 'map'
    tf.child_frame_id = info.header.frame_id = 'rgb_optical'
    tf.transform.rotation.x, tf.transform.rotation.w = 1., 0.
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = 3., 2., 1.1
    return tracks, road, depth, info, tf.transform, 0.


def test_report():
    """사고 3회 후 한 번만 보고하고 사건 ID와 배치 좌표를 만들지 않는다."""
    found = candidates(*scene())
    detector = Incident()
    assert detector.observe(1., 1.1, found) is None
    assert detector.observe(1.1, 1.2, found) is None
    result = detector.observe(1.2, 1.3, found)
    assert result.keys() == {'type', 'robot_id', 'timestamp', 'segment_id', 'event_type',
                             'map_position', 'confidence', 'decision_reason'}
    assert (result['type'], result['robot_id'], result['event_type']) == ('incident_detected','R1','ACCIDENT')
    assert datetime.fromisoformat(result['timestamp']).timestamp() == 1.2
    assert result['map_position'] == pytest.approx(dict(x=3., y=2., yaw=0.), abs=.005)
    assert not detector.observe(1.3, 1.4, found)


@pytest.mark.parametrize('bad', ['정체','미차단','깊이없음','바닥','보정','ROI','방향모호','ID','점수','차로불명'])
def test_reject(bad):
    """차단 또는 사고 근거가 부족하거나 위치가 불명확하면 보고하지 않는다."""
    tracks, road, depth, info, tf, yaw = scene()
    car = tracks['tracks'][0]
    if bad == '정체':
        car['class'] = 'vehicle'
        tracks['tracks'].append(dict(car, track_id=2, box=[40,200,200,280]))
    elif bad == '미차단':
        road['regions']['lane_1'] = [[0,100],[100,100],[100,479],[0,479]]
    elif bad == '깊이없음':
        depth.fill(np.nan)
    elif bad == '바닥':
        depth.fill(1.1)
    elif bad == '보정':
        info.k[0] = 0
    elif bad == 'ROI':
        road['regions']['lane_1'][0][0] = -1
    elif bad == '방향모호':
        car['box'] = [260,180,380,300]
    elif bad == 'ID':
        car['track_id'] = None
    elif bad == '점수':
        car['confidence'] = True
    else:
        road['lane_count'] = None
    assert not candidates(tracks, road, depth, info, tf, yaw)


def test_contact_and_direction():
    """2대 접촉 의심과 단독 방향 이상을 각각 확인한다."""
    tracks, *args = scene('vehicle')
    assert candidates(tracks, *args[:-1], pi/2)[(1,)][2].startswith('abnormal')
    tracks['tracks'].append(dict(tracks['tracks'][0], track_id=2, box=[375,200,535,280]))
    assert candidates(tracks, *args)[(1,2)][2] == 'vehicle_contact_and_lane_blocked'


@pytest.mark.parametrize('issue', ['지연','중복','누락','ID변경','위치급변','역행','미래'])
def test_continuity(issue):
    """같은 ID와 촬영 시각 연속성이 깨지면 세 프레임으로 합산하지 않는다."""
    found = candidates(*scene())
    detector = Incident()
    detector.observe(1., 1., found)
    pose, score, why = found[(1,)]
    stamp, now, middle = {
        '지연': (1.1, 1.61, found), '중복': (1., 1.1, found), '누락': (1.1, 1.1, {}),
        'ID변경': (1.1, 1.1, {(2,): found[(1,)]}),
        '위치급변': (1.1, 1.1, {(1,): ((0.,0.,0.), score, why)}),
        '역행': (.9, 1.1, found), '미래': (1.1, 1., found)}[issue]
    assert not detector.observe(stamp, now, middle)
    assert not detector.observe(1.2, 1.2, found)


def test_ros():
    """실제 노드에서 서로 다른 촬영 시각·R2·누락 TF를 거른 뒤 ROS 응답을 확인한다."""
    rclpy.init()
    node = R1IncidentNode(namespace='robot3', parameter_overrides=[
        Parameter('rgb_frame', value='rgb_optical'), Parameter('forward_yaw_rad', value=0.)])
    try:
        tracks, road, depth, info, transform, _ = scene()
        tf = TransformStamped(transform=transform, child_frame_id='rgb_optical')
        tf.header.frame_id = 'map'
        result = []
        node.create_subscription(String, '~/incident_detected', lambda m: result.append(json.loads(m.data)), 10)
        image = Image(width=640, height=480, step=1280, encoding='16UC1',
                      data=(depth*1000).astype('<u2').tobytes())
        assert depth_m(image)[0,0] == 1.
        t = node.get_clock().now().nanoseconds/1e9 - .31
        for i in range(6):
            stamp = t + i*.06
            info.header.stamp = node.get_clock().now().to_msg()
            info.header.stamp.sec, info.header.stamp.nanosec = divmod(round(stamp*1e9), 10**9)
            image.header = info.header
            node.infos.append(deepcopy(info))
            node.depths.append(deepcopy(image))
            tracks.update(source_stamp=stamp, robot_id='R2' if i == 0 else 'R1')
            road.update(source_stamp=stamp+.01 if i == 1 else stamp)
            if i == 3:
                node.tf.set_transform_static(tf, 'test')
                node.frames.clear()
            for data in (tracks, road):
                node.receive(String(data=json.dumps(data)), data['type'])
            node.process()
            if i < 5:
                assert not node.detector.reported
        until = time.monotonic()+1.
        while not result and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.02)
        assert result[0]['map_position']['x'] == pytest.approx(3., abs=.005)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_ros_topics():
    """합성 센서와 두 Vision 메시지를 실제 로컬 DDS로 발행하고 중복 보고를 검사한다."""
    rclpy.init()
    node = R1IncidentNode(namespace='robot3', parameter_overrides=[
        Parameter('rgb_frame', value='rgb_optical'), Parameter('forward_yaw_rad', value=0.)])
    try:
        tracks, road, depth, info, transform, _ = scene('vehicle_rollover')
        tf = TransformStamped(transform=transform, child_frame_id='rgb_optical')
        tf.header.frame_id = 'map'
        node.tf.set_transform_static(tf, 'test')
        pubs = [node.create_publisher(cls, topic, 10) for cls, topic in (
            (CameraInfo, '/oakd/camera_info'), (Image, '/oakd/stereo/image_raw'),
            (String, '/robot1/vision/metric_tracks'), (String, '/robot1/vision/road_observation'))]
        result = []
        node.create_subscription(String, '~/incident_detected', lambda m: result.append(json.loads(m.data)), 10)
        image = Image(width=640, height=480, step=2560, encoding='32FC1', data=depth.tobytes())
        until = time.monotonic()+2
        while not all(p.get_subscription_count() for p in pubs+[node.output]) and time.monotonic()<until:
            rclpy.spin_once(node, timeout_sec=.01)
        start = time.monotonic()
        for i in range(5):
            now = node.get_clock().now()
            info.header.stamp = now.to_msg()
            image.header = info.header
            pubs[0].publish(info)
            pubs[1].publish(image)
            for pub, data in zip(pubs[2:], (tracks, road)):
                data['source_stamp'] = now.nanoseconds/1e9
                pub.publish(String(data=json.dumps(data)))
            until = time.monotonic()+.075
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.005)
            if i < 2:
                assert not result
        assert time.monotonic()-start < 2
        assert len(result) == 1 and result[0]['event_type'] == 'ACCIDENT'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_yaw_and_off_center():
    """카메라 90도 회전과 중심 밖 관측에서 map 축의 방향과 단위를 대조한다."""
    tracks, road, depth, info, tf, _ = scene()
    tf.rotation.x = tf.rotation.y = .5**.5
    tracks['tracks'][0]['box'] = [260, 220, 420, 300]
    pose, _, _ = candidates(tracks, road, depth, info, tf, pi/2)[(1,)]
    assert pose == pytest.approx((3.04, 2.04, pi/2), abs=.005)


def test_duplicate_detection():
    """같은 차의 이중 검출은 별도 ID가 있어도 접촉으로 보지 않는다."""
    tracks, *args = scene('vehicle')
    tracks['tracks'].append(dict(tracks['tracks'][0], track_id=2, box=[280,200,440,280]))
    assert not candidates(tracks, *args)


@pytest.mark.parametrize('error', ['단위', '잘림', '폭'])
def test_invalid_depth(error):
    """거리 단위가 불명확하거나 손상된 깊이 영상은 사용하지 않는다."""
    msg = Image(width=640, height=480, step=1280, encoding='16UC1', data=bytes(640*480*2))
    if error == '단위':
        msg.encoding = 'mono16'
    elif error == '잘림':
        msg.data = bytes(12)
    else:
        msg.width = 320
    with pytest.raises(ValueError):
        depth_m(msg)
