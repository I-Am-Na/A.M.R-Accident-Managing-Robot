"""
===============================================================================
[파일 역할]    카메라로 잰 왼쪽 갓길 선까지의 거리로 로봇의 위치 추정(AMCL)을 바로잡는다.
               경로와 금지구역은 지도 기준이므로, 위치가 맞으면 선과의 간격도 맞는다.
[소속 파트]    robot
[핵심 로직]    1) 영상에서 왼쪽 선의 거리/방향 측정(빨간색으로 먼저, 못 찾으면
               학습된 모델의 도로/갓길 경계로) -> 2) 지도의 같은 선과 비교
               -> 3) 여러 장이 같은 차이를 보이면 -> 4) 고친 위치를 AMCL에 전달
               선이 안 보이거나, 도는 중이거나, 차이가 너무 크면 아무것도 하지 않는다.
               서 있을 때는 방향이 크게 틀어진 것도 고친다(모서리에서 너무 돈 경우).
[입출력 계약]  - Input : camera_topic, 같은 폴더의 camera_info, amcl_pose, tf
               - Output: AMCL의 set_initial_pose 서비스 호출 (바퀴 명령은 내지 않는다)
                         line_aligned(Bool, 내부용: 위치가 선과 맞거나, 조금 어긋나 방금 고쳤으면 True)
                         ~/save_image(Trigger, 내부용: 원인 확인용 영상 저장)
                         /initialpose 토픽은 계약상 초기 1회용이라 쓰지 않는다
                         seg_model(파라미터): 모델 폴더. 비우면 빨간색만 쓴다
[의존성/참고]  red_line.py, road_seg.py, shoulder_zone.py(load_red_lines), interface-contract-v1.md 2장
===============================================================================
"""

from collections import deque
import math
from pathlib import Path
import time

import cv2
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import SetInitialPose
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from amr_navigation.red_line import measure_left_boundary, measure_left_line, to_bgr
from amr_navigation.road_seg import RoadSegmenter
from amr_navigation.shoulder_zone import load_red_lines

# 이보다 큰 차이(m, rad)는 다른 빨간 물체를 봤거나 위치를 크게 잃은 것이다. 이때 선에
# 맞추면 오히려 위험하므로 고치지 않는다.
MAX_SHIFT = 0.20
MAX_TURN = math.radians(12)
# 서 있을 때 허용하는 방향 차이(rad). 회전 중 통신이 늦으면 로봇이 30도쯤 더 돌기도 한다(실기).
# 갓길 선은 90도씩 꺾이므로 45도보다 작으면 다른 변의 선과 헷갈리지 않는다. 주행 중에는 영상과
# 위치 정보의 시간 차이가 섞이므로 넓히지 않는다.
MAX_TURN_STILL = math.radians(40)
# STEADY_TIME 동안 이보다(m) 적게 움직였으면 서 있는 것으로 본다.
STILL_DISTANCE = 0.01
# 이보다 작은 차이는 측정 오차와 구분되지 않으므로 그대로 둔다.
MIN_SHIFT = 0.02
MIN_TURN = math.radians(1.5)
# 연속 측정값이 이 범위(m, rad) 안에서 일치해야 믿는다. 회전 중의 흔들린 영상도 걸러진다.
FRAMES = 3
AGREE_SHIFT = 0.02
AGREE_TURN = math.radians(1.5)
# 측정이 이 시간(초) 넘게 끊기면 처음부터 다시 모은다. 무선이 나쁘면 영상이 초당 2장까지
# 줄고 1초쯤 끊기는 일이 잦으므로(실기 측정), 그때도 3장을 모을 수 있는 값이다.
MAX_GAP = 1.5
# 보관한 영상을 확인하는 간격(초). 다음 영상이 올 때까지 미루면 영상이 드물 때 늦어진다.
CHECK_PERIOD = 0.05
# 위치 정보(tf)를 기다리며 보관하는 영상 수. 영상이 tf보다 먼저 도착하는 일이 많아, 바로
# 처리하면 절반 이상을 버리게 되고 그사이 오차가 쌓였다가 한꺼번에 크게 고쳐진다.
WAITING_IMAGES = 3
# 촬영 전후로 이 시간(초) 동안 이만큼(rad) 넘게 돌았으면 쓰지 않는다. 회전 중에는 영상과
# 위치 정보의 작은 시간 차이가 몇 도의 오차로 바뀐다(가상 로봇에서 4~8도).
STEADY_TIME = 0.3
STEADY_TURN = math.radians(3)
# 주행 중에는 한 번에 이 비율만 고친다. 흔들리며 갈 때는 잰 방향에 몇 도씩 오차가 있어, 전부
# 고치면 +6도, -6도로 번갈아 튀고(실기) 그때마다 Nav2가 방향을 꺾어 흔들림이 커진다. 1초마다
# 반복하므로 실제로 어긋난 만큼은 몇 초 안에 다 고쳐진다.
DRIVING_GAIN = 0.4
# 서서 잰 차이가 이 안(m, rad)이면, 고친 뒤 다시 재지 않고 바로 출발해도 된다고 알린다. 다시
# 재면 PERIOD와 영상 3장만큼 더 서 있어야 해서 모서리마다 1~3초가 더 든다. 이 정도는 보정이
# 적용되면 사라지고, 유실돼도 가면서 다시 고쳐진다. 더 크면 고쳐진 것을 확인하고 보낸다.
# 모서리에서는 보통 2~6cm 어긋나 있어(Gazebo), 0.05면 절반은 다시 재게 된다.
LEAVE_SHIFT = 0.08
LEAVE_TURN = math.radians(8)
# 보정 간격(초). AMCL이 새 위치를 반영하고 라이다로 확인할 시간을 준다.
PERIOD = 1.0
# 모델을 돌리는 최소 간격(초). 선이 없는 도크 쪽에서는 매번 색으로 못 찾아 모델이 계속 돌게
# 된다. 초당 5장이면 3장을 모으는 데 충분하고, GPU가 없는 PC(한 장 0.15초)도 밀리지 않는다.
SEG_PERIOD = 0.2
# 카메라로 맞춘 방향의 표준편차. 선을 따라가는 방향은 카메라로 알 수 없어 AMCL 값을 쓴다.
SIDE_SIGMA = 0.02
TURN_SIGMA = math.radians(1.0)


def wrap(angle):
    """각도를 -pi ~ pi로 맞춘다."""
    return math.atan2(math.sin(angle), math.cos(angle))


def match_line(pose, measured, red_lines, max_turn=MAX_TURN):
    """
    측정한 선을 지도의 선과 짝지어 (옆으로 옮길 거리, 돌릴 각도, 선의 방향)을 반환한다.

    pose: 현재 추정 위치 (x, y, yaw). measured: measure_left_line()의 결과.
    red_lines: 로봇이 왼쪽에 두고 가는 방향으로 적은 선분 [((x, y), (x, y)), ...].
    max_turn: 허용하는 방향 차이(rad).
    옮길 거리는 선에서 멀어지는 쪽(오른쪽)이 양수다. 맞는 선이 없으면 None.
    """
    distance, angle = measured
    best = None
    for (x1, y1), (x2, y2) in red_lines:
        heading = math.atan2(y2 - y1, x2 - x1)
        cos, sin = math.cos(heading), math.sin(heading)
        dx, dy = pose[0] - x1, pose[1] - y1
        # 카메라가 보는 곳(로봇의 0.5m 앞)이 선분 구간 안이어야 한다.
        if not 0.0 <= dx * cos + dy * sin + 0.5 <= math.hypot(x2 - x1, y2 - y1):
            continue
        turn = wrap(heading - angle - pose[2])
        # 진행 방향 왼쪽에 선이 있으므로, 선의 오른쪽으로 떨어진 거리가 로봇과의 간격이다.
        shift = distance - (dx * sin - dy * cos)
        if abs(shift) <= MAX_SHIFT and abs(turn) <= max_turn:
            if best is None or abs(shift) < abs(best[0]):
                best = (shift, turn, heading)
    return best


def combine(first, second):
    """2차원 위치 (x, y, yaw) 두 개를 이어 붙인다(map->odom, odom->base_link => map->base_link)."""
    cos, sin = math.cos(first[2]), math.sin(first[2])
    return (first[0] + cos * second[0] - sin * second[1],
            first[1] + sin * second[0] + cos * second[1],
            wrap(first[2] + second[2]))


def relative(start, end):
    """같은 좌표계의 두 위치에서, start에서 본 end의 위치를 구한다(combine의 반대)."""
    cos, sin = math.cos(start[2]), math.sin(start[2])
    dx, dy = end[0] - start[0], end[1] - start[1]
    return cos * dx + sin * dy, cos * dy - sin * dx, wrap(end[2] - start[2])


def to_pose_2d(transform):
    """tf 값을 (x, y, yaw)로 바꾼다."""
    return (transform.translation.x, transform.translation.y,
            2 * math.atan2(transform.rotation.z, transform.rotation.w))


def is_aligned(match):
    """match_line()의 결과가 측정 오차 수준이면 True. 메시지에 넣으므로 파이썬 bool이어야 한다."""
    return bool(abs(match[0]) < MIN_SHIFT and abs(match[1]) < MIN_TURN)


def rotation_matrix(q):
    """쿼터니언을 3x3 회전 행렬로 바꾼다."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def can_leave(match, still, correctable):
    """
    모서리에서 출발해도 되면 True. 메시지에 넣으므로 파이썬 bool이어야 한다.

    still: 서 있는지. correctable: 지금 AMCL에 보정을 보낼 수 있는지. 보낼 수 없으면 조금
    어긋난 것도 그대로 남으므로 맞을 때까지 기다리게 한다.
    """
    return is_aligned(match) or bool(
        still and correctable and abs(match[0]) <= LEAVE_SHIFT and abs(match[1]) <= LEAVE_TURN)


class LineTrackerNode(Node):
    """
    왼쪽 갓길 선으로 위치를 바로잡는 노드.

    Fail-Safe: 카메라, camera_info, tf, 지도의 선 중 하나라도 없으면 보정하지 않는다.
    그때는 이 노드가 없을 때처럼 라이다 위치 추정만으로 주행한다.
    """

    def __init__(self, **kwargs):
        """kwargs: rclpy Node에 그대로 넘긴다(단위 시험에서 통신을 격리할 때 쓴다)."""
        super().__init__('line_tracker_node', **kwargs)
        path = self.declare_parameter('semantic_map', '').value
        self._red_lines = load_red_lines(path) if path else []
        self._info = None
        self._amcl_covariance = None
        self._recent = deque(maxlen=FRAMES)
        self._waiting = deque(maxlen=WAITING_IMAGES)
        self._last_correction = -math.inf
        self._size_warned = False
        self._last_image = None
        self._segmenter = None
        self._last_segment = -math.inf
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._amcl = self.create_client(SetInitialPose, 'set_initial_pose')
        self._aligned = self.create_publisher(Bool, 'line_aligned', 1)
        self.create_service(Trigger, '~/save_image', self._on_save_image)
        if not self._red_lines:
            self.get_logger().warning('지도에 red_lines가 없어 카메라 위치 보정을 하지 않습니다.')
            return

        camera = self.declare_parameter('camera_topic', 'oakd/rgb/image_raw/compressed').value
        # 카메라 드라이버는 같은 폴더에 camera_info를 낸다(oakd/rgb/camera_info).
        # 구분자까지 그대로 옮겨, 'image'처럼 폴더가 없는 상대 이름에 '/'가 붙어 절대 이름이
        # 되는 일을 막는다. 절대 이름이 되면 네임스페이스(robot11)가 빠져 받지 못한다.
        folder, slash, _ = camera.removesuffix('/compressed').rpartition('/')
        self._info_topic = f'{folder}{slash}camera_info'
        self.create_subscription(
            CameraInfo, self._info_topic, self._on_info, qos_profile_sensor_data)
        # 밀린 영상으로 옛 위치를 고치지 않도록 가장 최근 한 장만 받는다. 카메라는 BEST_EFFORT다.
        latest = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
        self.create_subscription(
            CompressedImage if camera.endswith('/compressed') else Image, camera,
            self._on_image, latest)
        self.create_timer(CHECK_PERIOD, self._check_waiting)
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._on_pose,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self._segmenter = self._load_segmenter(self.declare_parameter('seg_model', '').value)

    def _load_segmenter(self, folder):
        """보조로 쓸 모델을 읽는다. 읽지 못하면 이유를 알리고 None(빨간색만으로 계속한다)."""
        if not folder:
            return None
        try:
            segmenter = RoadSegmenter(folder)
        except Exception as error:  # 라이브러리, 파일, GPU 중 무엇이 문제든 주행은 계속해야 한다
            self.get_logger().warning(f'갓길 인식 모델을 쓰지 못합니다. 빨간색만 봅니다: {error}')
            return None
        self.get_logger().info(f'갓길 인식 모델 준비 완료 ({segmenter.device})')
        return segmenter

    def _measure(self, frame, *camera):
        """
        왼쪽 선까지의 (거리, 방향)과, 모델로 쟀는지를 반환한다. 못 재면 (None, False).

        빨간색을 먼저 쓰는 이유: 테이프를 직접 보므로 더 정확하고 계산도 가볍다.
        """
        measured = measure_left_line(frame, *camera)
        now = time.monotonic()
        if (measured is not None or self._segmenter is None
                or now - self._last_segment < SEG_PERIOD):
            return measured, False
        self._last_segment = now
        try:
            return measure_left_boundary(self._segmenter.segment(frame), *camera), True
        except RuntimeError as error:  # GPU 메모리 부족 등. 반복되지 않게 모델을 끈다.
            self.get_logger().warning(f'갓길 인식 모델이 실패해 끕니다. 빨간색만 봅니다: {error}')
            self._segmenter = None
            return None, False

    def _on_info(self, msg):
        """카메라의 초점거리와 왜곡값을 기억한다."""
        self._info = msg

    def _on_pose(self, msg):
        """선을 따라가는 방향의 불확실도로 쓸 AMCL 공분산(x, y)을 기억한다."""
        covariance = np.array(msg.pose.covariance).reshape(6, 6)
        self._amcl_covariance = covariance[:2, :2]

    def _on_image(self, msg):
        """영상을 보관한다. 처리는 _check_waiting()이 한다."""
        self._waiting.append(msg)
        self._last_image = msg

    def _on_save_image(self, request, response):
        """선을 확인하지 못한 원인을 나중에 볼 수 있게 마지막 영상을 파일로 남긴다."""
        frame = None if self._last_image is None else to_bgr(self._last_image)
        if frame is None:
            response.message = '카메라 영상이 오지 않았습니다.'
        else:
            path = Path.home() / '.ros' / time.strftime('red_line_missing_%Y%m%d_%H%M%S.jpg')
            response.success = cv2.imwrite(str(path), frame)
            response.message = f'그때의 영상: {path}'
        self.get_logger().warning(response.message)
        return response

    def _check_waiting(self):
        """보관한 영상 중 촬영 순간의 위치를 알 수 있는 가장 최근 것을 처리한다."""
        for index in reversed(range(len(self._waiting))):
            stamp = Time.from_msg(self._waiting[index].header.stamp)
            if self._tf.can_transform('odom', 'base_link', stamp):
                ready = self._waiting[index]
                # 처리할 영상보다 오래된 것은 더 볼 필요가 없다.
                for _ in range(index + 1):
                    self._waiting.popleft()
                self._process(ready)
                return

    def _process(self, msg):
        """영상 한 장으로 위치 차이를 재고, 최근 측정이 서로 일치하면 AMCL을 보정한다."""
        if self._amcl_covariance is None:
            return
        if self._info is None:
            self.get_logger().warning(
                f'{self._info_topic}이 오지 않아 카메라 위치 보정을 쉽니다.',
                throttle_duration_sec=30.0)
            return
        stamp = Time.from_msg(msg.header.stamp)
        seconds = stamp.nanoseconds / 1e9
        if seconds - self._last_correction < PERIOD and seconds >= self._last_correction:
            return
        frame = to_bgr(msg)
        if frame is None or not self._size_matches(frame):
            return
        try:
            camera = self._tf.lookup_transform('base_link', msg.header.frame_id, Time()).transform
            # 영상을 찍은 순간의 위치와 비교해야 주행 중의 지연이 오차로 섞이지 않는다.
            moved = self._pose_2d('odom', 'base_link', stamp)
            before = self._pose_2d('odom', 'base_link', stamp - Duration(seconds=STEADY_TIME))
            now = self._tf.lookup_transform('odom', 'base_link', Time())
            latest = to_pose_2d(now.transform)
            # map->odom은 촬영 시각이 아니라 최신 값을 쓴다. AMCL이 이 값을 미래 시각으로 발행해,
            # 촬영 시각으로 찾으면 보정한 뒤에도 옛 값이 나와 같은 보정을 두 번 하게 된다.
            pose = combine(self._pose_2d('map', 'odom', Time()), moved)
        except TransformException:
            return
        if max(abs(wrap(moved[2] - before[2])), abs(wrap(latest[2] - moved[2]))) > STEADY_TURN:
            self._recent.clear()
            return
        offset = camera.translation
        measured, by_model = self._measure(
            frame, np.array(self._info.k).reshape(3, 3), np.array(self._info.d),
            rotation_matrix(camera.rotation), np.array([offset.x, offset.y, offset.z]))
        if measured is None:
            return
        still = max(math.dist(moved[:2], before[:2]),
                    math.dist(latest[:2], moved[:2])) < STILL_DISTANCE
        match = match_line(
            pose, measured, self._red_lines, MAX_TURN_STILL if still else MAX_TURN)
        if match is None:
            self._recent.clear()
            return
        if self._recent and not 0 <= seconds - self._recent[-1][0] <= MAX_GAP:
            self._recent.clear()
        self._recent.append((seconds, *match))
        if not self._agreed():
            return
        aligned = is_aligned(match)
        correctable = self._amcl.service_is_ready()
        if not aligned and correctable:
            gain = 1.0 if still else DRIVING_GAIN
            self._correct(now.header.stamp, pose, (gain * match[0], gain * match[1], match[2]),
                          relative(moved, latest), '모델' if by_model else '색')
            self._last_correction = seconds
            # 보정 전의 측정값은 옛 위치 기준이므로 다시 쓰지 않는다.
            self._recent.clear()
        # 주행 노드는 모서리에서 돈 뒤 True를 받고 출발한다. 고친 위치로 출발하도록 보정을 먼저 보낸다.
        self._aligned.publish(Bool(data=can_leave(match, still, correctable)))

    def _pose_2d(self, parent, child, stamp):
        """tf에서 (x, y, yaw)를 읽는다. 해당 시각의 값이 없으면 TransformException."""
        return to_pose_2d(self._tf.lookup_transform(parent, child, stamp).transform)

    def _size_matches(self, frame):
        """camera_info와 영상 크기가 다르면 거리를 잘못 재므로 False."""
        if frame.shape[:2] == (self._info.height, self._info.width):
            return True
        if not self._size_warned:
            self._size_warned = True
            self.get_logger().warning('영상과 camera_info의 크기가 달라 카메라 위치 보정을 쉽니다.')
        return False

    def _agreed(self):
        """최근 측정이 모두 같은 선을 가리키고 값도 서로 비슷하면 True."""
        if len(self._recent) < FRAMES:
            return False
        _, shifts, turns, headings = zip(*self._recent)
        return (np.ptp(shifts) <= AGREE_SHIFT and np.ptp(turns) <= AGREE_TURN
                and len(set(headings)) == 1)

    def _correct(self, stamp, pose, match, moved, source):
        """
        고친 위치를 AMCL에 보낸다.

        pose: 촬영 순간의 추정 위치. moved: 그 뒤 stamp까지 움직인 양(로봇 기준).
        source: 선을 무엇으로 찾았는지(기록용).
        AMCL도 이동량을 더하려 하지만 최신 odom이 늦으면 그냥 건너뛴다. 그러면 로봇이 촬영
        위치로 되돌아간 것이 되므로, 알고 있는 만큼은 여기서 미리 더해 보낸다.
        """
        shift, turn, heading = match
        yaw = pose[2] + turn
        along = np.array([math.cos(heading), math.sin(heading)])
        right = np.array([along[1], -along[0]])
        x, y, yaw = combine((*(np.array(pose[:2]) + shift * right), yaw), moved)
        spread = (np.outer(along, along) * float(along @ self._amcl_covariance @ along)
                  + np.outer(right, right) * SIDE_SIGMA ** 2)
        covariance = np.zeros((6, 6))
        covariance[:2, :2] = spread
        covariance[5, 5] = TURN_SIGMA ** 2

        request = SetInitialPose.Request()
        msg = request.pose
        msg.header.frame_id = 'map'
        msg.header.stamp = stamp
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance = covariance.ravel().tolist()
        # 응답은 기다리지 않는다. 한 번 유실돼도 다음 측정에서 다시 보정된다.
        self._amcl.call_async(request)
        self.get_logger().info(
            f'선 기준 보정({source}): 옆으로 {shift * 100:+.1f}cm, 방향 {math.degrees(turn):+.1f}도')


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = LineTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
