"""
===============================================================================
[파일 역할]    갓길 안의 목표만 Nav2로 보내고, 주행 중 갓길을 벗어나면 취소한다.
               순찰 지점을 정해진 바퀴 수만큼 돌고 도킹한다.
               (비상 배치·복귀는 아직 없음. send_shoulder_goal()을 재사용할 것)
[소속 파트]    robot
[핵심 로직]    1) 금지구역 지도 수신 -> 2) 현재 위치/목표가 갓길 안인지 검사
               -> 3) navigate_to_pose 전송(회전 중이면 끝난 뒤) -> 4) 이탈 시 목표 취소
               순찰: 정해진 지점을 순서대로(반시계 방향) 도는 것이 최우선이다.
               -> 5) 모서리에서 다음 방향으로 회전하고, 카메라로 왼쪽 선을 확인하면 전진.
               선이 안 보여도 잠시 기다린 뒤 지점을 향해 계속 간다
               (curve_corners: 멈추지 않고 둥근 길을 따라간다. 모서리 앞에서는
                속도를 낮추고, 정면 벽까지 잰 거리로 도는 자리를 맞춘다.
                도크 앞까지 멈추지 않는다)
               -> 6) 통신이 끊기면 멈춰서 기다렸다가 같은 지점으로 이어서 간다
               -> 7) 다 돌면 도크 앞으로 가서 도킹
               2대 순찰(pair_role 지정): 상대와의 간격 2m에 맞춰 속도를 줄이거나 멈춘다
[입출력 계약]  - Input : /amcl_pose, /keepout_filter_mask, /clicked_point(RViz 시험용), /dock_status,
                         /scan(끊김 확인, 모서리 앞 벽 거리), line_aligned(line_tracker_node),
                         ~/start_patrol, ~/stop_patrol(Trigger, WS 연결 전까지 쓰는 내부용),
                         peer_status(2대 순찰: 상대 상태, 계약서 telemetry 형식의 JSON)
               - Output: /navigate_to_pose (Action), follow_path(Nav2 내부 Action, 곡선 모드),
                         /dock (Action), spin(Nav2 내부 Action),
                         line_tracker_node/save_image(Trigger, 내부용),
                         clear_entirely_*_costmap(Nav2 내부 서비스),
                         speed_limit(Nav2 내부, 곡선 모드와 2대 순찰),
                         2대 순찰: pair_status(자기 상태)
[의존성/참고]  shoulder_zone.py, pair_gap.py, curve_path.py, line_tracker_node.py,
               config/nav2_r2.yaml, interface-contract-v1.md 2장
===============================================================================
"""

from functools import partial
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped
from irobot_create_msgs.action import Dock
from irobot_create_msgs.msg import DockStatus
from nav2_msgs.action import FollowPath, NavigateToPose, Spin
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from amr_navigation.curve_path import round_path, turn_early, wall_ahead
from amr_navigation.pair_gap import GapGate, LoopPath, make_status, read_status
from amr_navigation.shoulder_zone import load_patrol_plan, ShoulderZone

# 같은 자리에서 이만큼 실패하면 길이 막힌 것으로 보고 순찰을 끝낸다. 통신이 끊겨 생긴
# 실패는 세지 않는다.
MAX_PATROL_FAILURES = 3
# 지난번 실패한 곳에서 이만큼(m) 나아갔으면 막힌 것이 아니므로 실패 횟수를 0으로 되돌린다.
PROGRESS_DISTANCE = 0.5
# 모서리에서 도는 중이면 남은 각도가 이만큼(rad) 줄었을 때 나아간 것으로 본다. 벽에 가까이 서면
# spin이 부딪힌다고 보고 조금씩 끊어 돈다. 로봇이 둥글어 제자리 회전은 이어서 해도 안전하다.
PROGRESS_TURN = math.radians(5)
# 라이다나 바퀴 위치가 이보다(초) 오래됐으면 통신이 끊긴 것으로 본다(계약서 >0.5s 기준).
STALE_AGE = 0.5
# 끊겼던 값이 이 시간(초) 동안 계속 정상이어야 다시 출발한다. 끊김은 몰려서 오는 일이 많다.
STABLE_TIME = 1.0
# 이 시간(초) 안에 통신이 돌아오지 않으면 순찰을 끝낸다. 한참 뒤에 갑자기 움직이면 위험하다.
WAIT_TIMEOUT = 15.0
# 순찰 모서리에 이만큼(m) 가까워지면 도착한 것으로 본다. Nav2의 도착 기준
# 8cm는 사고 지점 배치용이다. 모서리에서 그만큼 맞추려 하면, 위치 추정이 조금만 어긋나도
# 목표가 벽에 붙어 앞뒤로 움찔거리다 막힌다.
CORNER_RADIUS = 0.15
# 두 대로 순찰할 때의 모서리·도크 앞 도착 기준(m). 간격을 맞추느라 느리게 들어오면 관성으로 더 나아가지
# 않아, 15cm 앞에서 그대로 돌고 빨간 선 모서리에 몸체가 닿는다. Nav2 도착 기준 8cm보다는 크게 둔다.
PAIR_CORNER_RADIUS = 0.10
# 곡선 모드에서 도크 옆 직선을 도크 반대쪽으로 옮기는 거리(m). 원래 자리는 주차한 로봇과 겹쳐서 멈추고
# 돌아가야 한다. 옮기면 몸체 사이가 16cm쯤 떨어진다. 이 직선은 갓길 폭이 1.3m라 옮길 자리가 있다.
DOCK_SIDE_SHIFT = 0.35
# 도크에서 나올 때는 로봇마다 위치와 방향이 달라 Nav2가 길을 찾고, 첫 모서리에 이만큼(m) 가까워지면
# 곡선 길로 바꾼다. 원호가 시작되기 전에 속도를 되찾을 만큼은 앞이어야 한다.
CURVE_TAKEOVER = 0.75
# 도크 옆 직선은 카메라로 볼 선이 없어 로봇이 아는 위치가 실제보다 10cm쯤 뒤처진다(Gazebo). 그만큼
# 늦게 돌아 벽에 붙으므로, 이 직선 다음의 모서리는 더 일찍(m) 돈다. 정면 벽을 재기 전까지 쓴다.
CURVE_BLIND_EARLY = 0.10
# 정면 벽을 잰 뒤에도 그 모서리에서는 이만큼(m) 더 일찍 돈다. 돌고 나서도 옆 위치가 벽 쪽으로 몇 cm
# 어긋나 있어 벽을 스쳤고, 안쪽 빨간 선까지는 40cm 넘게 남았다(Gazebo).
CURVE_BLIND_MARGIN = 0.05
# 도크가 그 직선에서 이보다(m) 멀면, 먼저 직선으로 똑바로 나온 뒤 모서리로 간다. 바로 가면 비스듬히
# 지나면서 옆에 주차한 로봇에 몸체가 닿을 만큼 붙었다(중심 거리 33cm, Gazebo).
ENTRY_OFFSET = 0.3
# 나오는 동안에는 이만큼(m) 남았을 때 곡선 길로 바꾼다. 그 전에 Nav2가 도크를 등지게 돌려 둔다.
ENTRY_TAKEOVER = 0.45
# 긴 직선에서는 로봇이 아는 앞뒤 위치가 25cm까지 뒤처졌다(Gazebo). 그러면 늦게 돌아 벽에 막히므로,
# 모서리 앞에서 라이다로 정면 벽까지의 거리를 직접 재서 도는 자리를 맞춘다.
# 모서리 지점은 벽에서 갓길 폭(60cm)의 절반만큼 떨어져 있다.
CORNER_WALL = 0.30
# 도크 옆 직선으로 들어가는 마지막 모서리만 벽에서 더 멀다(옮기기 전 45cm + DOCK_SIDE_SHIFT).
DOCK_CORNER_WALL = 0.45 + DOCK_SIDE_SHIFT
# 모서리까지 이 거리(m)일 때만 잰다. 더 가까우면 이미 돌기 시작할 때라 길을 바꾸기 늦다.
WALL_RANGE = (0.35, 1.00)
# 이 각도(rad)보다 틀어져 있으면 도는 중이라 정면 벽이 아니다.
WALL_ANGLE = math.radians(10)
# 이보다(m) 크게 어긋나면 벽이 아니라 앞을 막은 물체로 보고 쓰지 않는다. 물체는 Nav2가 보고 멈춘다.
WALL_MAX_SHIFT = 0.35
# 차이가 이만큼(m) 바뀔 때만 길을 새로 보낸다. 측정 오차(2cm 안팎)마다 보내지 않기 위해서다.
WALL_MIN_CHANGE = 0.03
# 모서리에 이만큼(m) 가까워지면 속도를 이 비율(%)로 낮춘다. 로봇은 속도에 비례해 먼 곳을 보고
# 따라가므로, 늦춰야 작은 반경으로 돈다. 명령이 늦게 닿아 더 나가는 거리도 함께 준다.
CURVE_SLOW_RANGE = 0.75
CURVE_SPEED = 65.0
# 곡선 모드에서 모서리를 지났다고 보는 기준: 모서리와의 거리(m)와 다음 방향까지 남은 각도(rad).
# 거리만 보면 돌기도 전에 지난 것이 되어, 그때 간격 때문에 섰다가 가면 안쪽 빨간 선을 가로지른다.
CURVE_NEAR = 0.6
CURVE_TURNED = math.radians(20)
# 곡선 길은 앞의 모서리 이만큼까지만 보내고, 지날 때마다 이어 보낸다. 한 바퀴를 다 보내면 길의 끝(도크
# 앞)이 출발한 자리와 겹쳐, 주행 서버가 나오자마자 도착한 것으로 본다.
CURVE_AHEAD = 3
# 곡선 모드에서 도크 앞까지 이만큼(m) 남으면 도착으로 본다. Nav2 기준(8cm, 7도)에 맞추게 두면 위치
# 추정이 흔들릴 때마다 좌우로 헤매다 실패하기도 했다. 어긋난 몇 cm는 도킹하면서 맞춘다.
DOCK_FRONT_RANGE = 0.12
# 모서리에서 회전한 뒤 카메라 확인(line_aligned)을 기다리는 시간(초). 보통 1초 안, 영상이
# 초당 2장이면 2초쯤 걸리고, 크게 틀어졌으면 고치고 다시 재느라 두 배쯤 걸린다. 카메라는 보조이므로, 이 시간이 지나면 보정 없이도 출발한다.
LOOK_TIMEOUT = 7.0
# 회전 후 방향이 이보다(rad) 틀어져 있으면 출발하지 않고 다시 돈다. 통신이 늦으면 회전을 제때
# 멈추지 못해 30도쯤 더 돌기도 하는데, 그대로 가면 갓길 선을 밟는다. 더 작게 잡으면 spin이
# 지나쳐서 좌우로 되풀이한다(9도를 맞추려다 반대로 10도, 시뮬레이션). 이보다 작은 차이는
# Nav2가 가면서 맞춘다.
TURN_TOLERANCE = math.radians(15)
# 더 도는 양을 뺀 뒤에도 최소한 이만큼(rad)은 돌린다. 0이면 spin이 움직이지 않고 끝난다.
MIN_SPIN = math.radians(2)
# 한 모서리에서 다시 도는 최대 횟수. 넘으면 그대로 출발한다(Nav2가 가면서 방향을 맞춘다).
MAX_EXTRA_TURNS = 3
# 90도 회전은 3초쯤 걸린다. 바퀴가 헛도는 등으로 이 시간(초)을 넘기면 실패로 본다.
SPIN_TIMEOUT = 10.0
# 회전 취소를 기다리는 여유(초). 회전은 SPIN_TIMEOUT이면 스스로 끝나므로, 그 뒤로 이만큼 더
# 지나도 끝났다는 응답이 없으면 응답을 잃은 것으로 보고 새 목표를 포기한다.
SPIN_END_MARGIN = 2.0
# 남은 경로가 직선거리의 이 배수 + 여유(m)보다 길면 반대로 도는 경로로 본다. 갓길은 고리
# 모양이라, 앞이 막힌 것으로 보이면 Nav2가 반대 방향으로 한 바퀴 가까이 돌아가려 한다.
DETOUR_RATIO = 1.2
DETOUR_MARGIN = 0.5
# 도킹을 시작하는 위치: 주차 위치에서 뒤로 이만큼 떨어진 곳(m). Create3는 도크를 정면으로
# 보면서 가까이(0.5m 안팎) 있어야 도크의 적외선 신호를 찾는다.
DOCK_APPROACH = 0.45
# 2대 순찰에서 간격이 맞기를 멈춰 서서 기다리는 최대 시간(초). 상대가 모서리에서 돌고 선을
# 확인하는 데 길면 20초쯤, 도킹에 40초쯤 걸린다. 넘으면 상대가 멈춘 것으로 보고 끝낸다.
GAP_TIMEOUT = 90.0


class PatrolAndDeployNode(Node):
    """
    갓길 전용 주행 노드.

    Fail-Safe: 금지구역 지도나 현재 위치를 모르면 어떤 목표도 보내지 않는다.
    이탈 시에는 Nav2 목표만 취소한다. /cmd_vel=0 강제 정지는 amr_failsafe의 책임이다.
    """

    def __init__(self):
        super().__init__('patrol_and_deploy_node')
        self._zone = None
        self._robot_xy = None
        self._moving = False
        self._goal_handle = None
        # 늦게 도착한 이전 목표의 응답이 새 목표 상태를 덮지 않도록 번호로 구분한다.
        self._goal_id = 0
        # 보냈지만 아직 끝난 것을 확인하지 못한 회전 수와, 늦어도 끝나 있어야 할 시각.
        self._spins = 0
        self._spin_deadline = 0.0
        # 회전이 끝나면 보낼 이동 (목표 번호, 목표). 없으면 None.
        self._after_spin = None

        path = self.declare_parameter('semantic_map', '').value
        self._patrol_points, self._patrol_laps, self._dock_pose = (
            load_patrol_plan(path, self.get_namespace().strip('/')) if path else ([], 1, None))
        # 0이면 지도 파일의 바퀴 수를 쓴다.
        self._patrol_laps = (
            self.declare_parameter('patrol_laps', 0).value or self._patrol_laps)
        # 순찰에서 남은 이동 목록 [(이름, x, y, 다음 방향 yaw), ...].
        self._route = []
        self._patrolling = False
        # 'go'(이동) -> 'turn'(모서리에서 멈춘 뒤 회전) -> 'look'(카메라 보정 대기) -> 'go'
        # 실패하거나 통신이 끊기면 'wait'(정지)로 갔다가 _resume_phase부터 이어서 한다.
        self._phase = 'go'
        # 왼쪽 선을 따라 똑바로 가는 구간이면 True. 이때는 돌아가는 경로를 거부한다.
        self._straight = False
        self._look_deadline = 0.0
        self._extra_turns = 0
        self._resume_phase = 'go'
        self._wait_started = 0.0
        self._scan_stamp = None
        # 값이 계속 정상이기 시작한 시각(끊긴 동안은 None)과, 마지막으로 끊겨 있던 시각.
        self._fresh_since = None
        self._last_stale = -math.inf
        # 지난번 실패한 위치와, 그때 모서리에서 남아 있던 회전 각도(도는 중이 아니면 0).
        self._failed_xy = None
        self._failed_turn = 0.0
        self._patrol_failures = 0
        self._patrol_started = None
        self._docked = False
        # 가상 도크는 도킹 센서가 없어, 주차 목표에 도착한 것을 도킹으로 본다.
        self._parking = False
        self._parked = False
        # True면 모서리에서 멈추지 않고, 미리 만든 곡선 길을 따라 돈다.
        self._curve = self.declare_parameter('curve_corners', False).value
        if self._curve and len(self._patrol_points) > 2:
            self._move_dock_side()
        # 모서리를 일찍 도는 거리(m). 명령이 늦는 정도에 따라 다르므로 launch에서 정한다.
        self._curve_early = self.declare_parameter('curve_early', 0.0).value
        # 지금 정해 둔 속도 제한(%). 0은 Nav2에서 '제한 없음'이다. 보낸 시각과 함께 기억한다.
        self._curve_limit = (0.0, -math.inf)
        # 다음 모서리를 curve_early보다 더 일찍 도는 거리(m). 정면 벽을 재서 정한다.
        self._curve_shift = 0.0
        self._scan = None
        # 곡선 길을 가는 중인지, 곡선 길이 막혀 다음 모서리까지 평소 방식으로 가야 하는지.
        self._curving = False
        self._curve_blocked = False
        self._setup_pair()
        self._dock = ActionClient(self, Dock, 'dock')
        self.create_subscription(
            DockStatus, 'dock_status', self._on_dock_status, qos_profile_sensor_data)
        self.create_service(Trigger, '~/start_patrol', self._on_start_patrol)
        self.create_service(Trigger, '~/stop_patrol', self._on_stop_patrol)
        # 멈추라는 명령이 늦게 닿아 더 도는 각도(도). 회전을 명령할 때 미리 뺀다. 로봇과
        # behavior_server의 max_rotational_vel에 따라 다르므로 launch에서 정한다.
        self._overshoot = math.radians(self.declare_parameter('spin_overshoot_deg', 0.0).value)
        # 라이다는 BEST_EFFORT로 온다. RELIABLE로 구독하면 받지 못한다.
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, 'line_aligned', self._on_aligned, 1)
        self._save_image = self.create_client(Trigger, 'line_tracker_node/save_image')
        # 영상이나 라이다가 아예 오지 않아도 알아채야 하므로 수신 콜백과 따로 검사한다.
        # 시간 제한이 확실히 지켜지도록, 외부에서 받는 시계(use_sim_time)와 무관한 시계를 쓴다.
        self.create_timer(0.1, self._check_state, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._clear_costmaps = [
            self.create_client(ClearEntireCostmap, f'{name}_costmap/clear_entirely_{name}_costmap')
            for name in ('global', 'local')]

        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._spin = ActionClient(self, Spin, 'spin')
        self._follow = ActionClient(self, FollowPath, 'follow_path')
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        # 두 토픽은 값이 바뀔 때만 발행되므로, 늦게 켜져도 마지막 값을 받는 QoS를 쓴다.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # 금지구역은 Nav2 설정과 같은 절대 이름을 쓴다(시뮬레이션 네임스페이스와 무관).
        self.create_subscription(OccupancyGrid, '/keepout_filter_mask', self._on_mask, latched)
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._on_pose, latched)
        self.create_subscription(PointStamped, 'clicked_point', self._on_click, 10)

    def _move_dock_side(self):
        """도크 옆 직선의 양 끝(마지막 지점과 첫 지점)을 도크에서 먼 쪽 이웃 지점으로 옮긴다."""
        points = self._patrol_points
        moved = []
        for (x, y), (to_x, to_y) in ((points[0], points[1]), (points[-1], points[-2])):
            part = DOCK_SIDE_SHIFT / math.dist((x, y), (to_x, to_y))
            moved.append((x + part * (to_x - x), y + part * (to_y - y)))
        self._patrol_points = [moved[0], *points[1:-1], moved[1]]

    def _setup_pair(self):
        """
        2대 순찰 준비. pair_role이 비어 있으면(기본) 한 대 순찰이라 아무것도 하지 않는다.

        pair_role: 'leader'(앞, R1) 또는 'follower'(뒤, R2).
        """
        self._role = self.declare_parameter('pair_role', '').value
        self._peer = None
        self._peer_time = -math.inf
        # 상대 위치를 모르던 마지막 시각과, 알던 마지막 시각.
        self._peer_lost = -math.inf
        self._peer_known = -math.inf
        # 이번 순찰에서 상대가 출발하는 것을 봤는지. 아직 출발 전인 도킹과 다 돌고 한 도킹을 구분한다.
        self._peer_started = False
        # 지금 낼 수 있는 속도 비율. 0이면 멈춰야 한다.
        self._pair_speed = 1.0
        self._pair_problem = ''
        self._sent_speed = (None, 0.0)
        self._speed_limit = self.create_publisher(SpeedLimit, 'speed_limit', 1)
        if not self._role:
            return
        if len(self._patrol_points) < 2:
            raise ValueError('2대 순찰에는 semantic_map.json의 patrol_points가 필요합니다.')
        self._peer_role = 'follower' if self._role == 'leader' else 'leader'
        self._loop = LoopPath(self._patrol_points)
        self._gate = GapGate(self._role)
        # 밀린 옛 상태를 차례로 읽지 않도록 가장 최근 값만 주고받는다.
        latest = QoSProfile(depth=1, reliability=qos_profile_sensor_data.reliability)
        self._status = self.create_publisher(String, 'pair_status', latest)
        self.create_subscription(String, 'peer_status', self._on_peer, latest)

    def _on_mask(self, msg):
        """Nav2가 쓰는 것과 같은 금지구역 지도로 구간을 만들어 판정 기준을 일치시킨다."""
        cells = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        origin = msg.info.origin.position
        # 0만 갓길이다. 목표는 여기에만 보낸다. -1(모름)은 갓길에 닿은 벽 자리다.
        self._zone = ShoulderZone(cells == 0, msg.info.resolution, (origin.x, origin.y))
        self._zone.wall_edge = cells == -1
        self.get_logger().info('갓길 구간을 받았습니다.')

    def _on_pose(self, msg):
        """현재 위치를 갱신하고, 주행 중 갓길 선을 넘었으면 목표를 취소한다."""
        position = msg.pose.pose.position
        self._robot_xy = (position.x, position.y)
        if self._moving and self._zone.has_left(*self._robot_xy):
            self.get_logger().error('갓길을 벗어나 주행을 취소합니다.')
            self.cancel_goal()

    def _on_click(self, msg):
        """RViz 'Publish Point'로 찍은 점으로 이동한다. 도착 방향은 진행 방향이다."""
        if msg.header.frame_id != 'map':
            self.get_logger().warning('map 좌표계의 점만 사용할 수 있습니다.')
            return
        if self._role:
            # 사람이 찍은 점으로 가면 간격이 지켜지지 않아 상대와 부딪힐 수 있다.
            self.get_logger().warning('2대 순찰 모드에서는 찍은 점으로 이동하지 않습니다.')
            return
        if self._patrolling and not self._route:
            # Nav2와 Create3가 동시에 바퀴를 움직이는 일을 막는다.
            self.get_logger().warning('도킹 중에는 목표를 받지 않습니다.')
            return
        yaw = 0.0
        if self._robot_xy is not None:
            yaw = math.atan2(msg.point.y - self._robot_xy[1], msg.point.x - self._robot_xy[0])
        if self.send_shoulder_goal(msg.point.x, msg.point.y, yaw):
            # 사람이 찍은 목표가 우선이다. 도착한 뒤 순찰로 돌아가지 않는다.
            self._patrolling = False

    def _on_dock_status(self, msg):
        """도킹 여부를 기록한다. 도킹한 채로 출발하는 것을 막는 데 쓴다."""
        self._docked = msg.is_docked

    def _on_stop_patrol(self, request, response):
        """
        순찰을 끝낸다. 정지 도구가 Nav2 목표 취소와 함께 호출한다.

        선을 확인하거나 통신을 기다리는 동안에는 취소할 Nav2 목표가 없다. 이 호출이 없으면
        정지를 놓치고, 정지가 풀린 뒤 저절로 출발할 수 있다.
        """
        # 방금 보낸 회전 명령이 뒤늦게 수락돼 움직이지 않도록 이 노드의 목표도 바로 취소한다.
        self.cancel_goal('정지 명령을 받았습니다.')
        response.success = True
        return response

    def _on_start_patrol(self, request, response):
        """가장 가까운 지점부터 순찰을 시작한다. 시작하지 못하면 이유를 응답한다."""
        response.success = False
        points = self._patrol_points
        if self._patrolling:
            response.message = '이미 순찰 중입니다.'
        elif self._docked:
            response.message = '도킹 상태입니다. 먼저 도크에서 빼 주세요.'
        elif not points:
            response.message = 'semantic_map.json에 patrol_points가 없습니다.'
        elif self._zone is None or self._robot_xy is None:
            response.message = '갓길 구간이나 현재 위치를 아직 모릅니다.'
        elif self._role and (problem := self._pair_start_problem()):
            response.message = problem
        else:
            route = self._plan_route()
            blocked = [name for name, x, y, _ in route if not self._zone.fits_robot(x, y)]
            if blocked:
                # 중간에 막히지 않도록 출발 전에 전체를 검사한다(지도 교체 후 지점 미수정 등).
                response.message = f'갓길 밖이거나 경계에 너무 가까운 지점: {blocked[0]}'
            else:
                self._route = route
                self._curve_blocked = False
                self._phase = 'go'
                self._straight = False
                self._patrol_failures = 0
                self._failed_xy = None
                self._patrol_started = self.get_clock().now()
                self._patrolling = True
                self._parked = False
                if self._role:
                    self._peer_started = False
                    self._gate = GapGate(self._role)
                    self._update_pair(time.monotonic())
                    # 상대 위치를 알기 전에 장애물로 찍힌 상대의 흔적이 길을 막지 않게 한다.
                    self._clear_obstacles()
                self._go_to_next()
                response.success = self._patrolling
                response.message = '순찰 시작' if response.success else '출발하지 못했습니다.'
        if not response.success:
            self.get_logger().warning(f'순찰 시작 거부: {response.message}')
        return response

    def _plan_route(self):
        """
        가장 가까운 지점에서 시작해 정해진 바퀴를 돌고 도크 앞까지 가는 목록을 만든다.

        2대일 때는 도는 방향으로 다음 지점에서 시작한다. 가까운 지점이 뒤쪽이면 한 대만 거꾸로
        가서 서로 마주치기 때문이다. 곡선 모드도 같다. 뒤쪽 지점에 들르면 거기서 멈춰 돌아서야 한다.
        """
        points = self._patrol_points
        count = len(points)
        start = (LoopPath(points).next_point(*self._robot_xy) if self._role or self._curve else
                 min(range(count), key=lambda i: math.dist(points[i], self._robot_xy)))
        route = []
        if self._curve and not self._role and start == 0 and count > 2:
            entry = self._entry_point()
            if entry is not None:
                route.append(('도크 앞 통로', *entry))
        for step in range(count * self._patrol_laps):
            x, y = points[(start + step) % count]
            following = points[(start + step + 1) % count]
            # 다음 지점을 바라보며 도착해, 출발할 때 모서리에서 크게 돌지 않게 한다.
            yaw = math.atan2(following[1] - y, following[0] - x)
            route.append((f'순찰 지점 {step + 1}/{count * self._patrol_laps}', x, y, yaw))
        if self._dock_pose is not None:
            x, y, yaw = self._dock_pose
            route.append(('도크 앞', x - DOCK_APPROACH * math.cos(yaw),
                          y - DOCK_APPROACH * math.sin(yaw), yaw))
        return route

    def _entry_point(self):
        """도크에서 옆 직선으로 똑바로 나온 자리와 그다음 방향 (x, y, yaw). 이미 가까우면 None."""
        (x, y), (to_x, to_y) = self._patrol_points[-1], self._patrol_points[0]
        yaw = math.atan2(to_y - y, to_x - x)
        dx, dy = self._robot_xy[0] - x, self._robot_xy[1] - y
        if abs(dy * math.cos(yaw) - dx * math.sin(yaw)) <= ENTRY_OFFSET:
            return None
        ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
        return x + ahead * math.cos(yaw), y + ahead * math.sin(yaw), yaw

    def _go_to_next(self):
        """남은 목록의 첫 지점으로 출발한다. 보낼 수 없는 상태면 순찰을 끝낸다."""
        if self._role and self._pair_speed == 0.0:
            self._hold()
            return
        name, x, y, yaw = self._route[0]
        self.get_logger().info(f'{name}(으)로 이동')
        points = self._curve_points() if self._straight else []
        self._curve_shift = 0.0
        if points and self._follow.server_is_ready() and not self._reject_reason(x, y, False):
            self._follow_curve(points)
            return
        if not self.send_shoulder_goal(x, y, yaw):
            self._end_patrol('목표를 보낼 수 없습니다.')

    def _end_patrol(self, reason):
        """순찰을 끝낸다. 다시 시작하려면 start_patrol을 새로 호출해야 한다."""
        if self._patrolling:
            self._patrolling = False
            self._route = []
            self._phase = 'go'
            self.get_logger().warning(f'순찰 종료: {reason}')

    def _continue_patrol(self, status):
        """목표 결과에 따라 다음 단계로 가거나, 기다렸다가 다시 시도하거나, 순찰을 끝낸다."""
        if status == GoalStatus.STATUS_CANCELED:
            # 외부(stop_robot.py 등)에서 취소한 것이다. 다음 목표를 보내면 정지를 어기게 된다.
            self._end_patrol('정지 명령으로 취소됐습니다.')
        elif status != GoalStatus.STATUS_SUCCEEDED:
            self._wait_and_retry()
        elif self._phase == 'turn' and len(self._route) > 1:
            self._look()
        elif self._phase == 'turn':
            self._leave_corner()  # 도크 앞(2대 순찰)에는 확인할 갓길 선이 없다
        else:
            self._arrive()

    def _wait_and_retry(self):
        """
        멈춘 채로 라이다와 바퀴 값이 안정될 때까지 기다린 뒤, 하던 단계를 다시 하게 한다.

        바로 다시 보내지 않는 이유: 통신이 끊긴 동안에는 보내자마자 실패해서, 0.1초 만에
        재시도 횟수를 다 써 버린다(실기에서 발생). 기다리는 중의 정지 명령은 stop_patrol로
        들어와 순찰을 끝내므로, 나중에 저절로 출발하지 않는다.
        """
        self._drop_goal()
        self._resume_phase = self._phase
        self._phase = 'wait'
        self._wait_started = time.monotonic()
        if self._data_age() > STALE_AGE:
            self._last_stale = self._wait_started
        # 방향이 틀어졌던 동안 엉뚱한 자리에 찍힌 장애물이 남으면 길이 막힌 것으로 보인다.
        # 지우고 기다리는 1초 이상 동안 라이다가 실제 장애물을 다시 그린다.
        self._clear_obstacles()
        self.get_logger().warning('멈춰서 상태를 확인합니다. 정상이면 이어서 갑니다.')

    def _drop_goal(self):
        """순찰은 유지한 채 진행 중인 Nav2 목표만 취소한다. 취소 결과는 무시된다."""
        # 번호를 올려야 취소 결과를 '외부의 정지 명령'으로 착각해 순찰을 끝내지 않는다.
        self._goal_id += 1
        self._moving = self._curving = False
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None

    def _clear_obstacles(self):
        """두 장애물 지도를 비운다. 실제 장애물은 라이다가 곧바로 다시 그린다."""
        for client in self._clear_costmaps:
            if client.service_is_ready():
                client.call_async(ClearEntireCostmap.Request())

    def _resume(self):
        """기다리기 전에 하던 단계를 다시 한다. 같은 자리에서 계속 실패하면 순찰을 끝낸다."""
        self._phase = self._resume_phase
        # 끊김은 실패 직전에 시작됐을 수도 있어 1초 앞까지 본다.
        if self._last_stale >= self._wait_started - 1.0:
            self.get_logger().info('통신이 돌아와 순찰을 이어서 합니다.')
        else:
            turn = abs(self._remaining_turn() or 0.0) if self._phase == 'turn' else 0.0
            if (self._failed_xy is None
                    or math.dist(self._failed_xy, self._robot_xy) > PROGRESS_DISTANCE
                    or (self._phase == 'turn' and self._failed_turn - turn > PROGRESS_TURN)):
                self._patrol_failures = 0
                self._failed_xy = self._robot_xy
            self._failed_turn = turn
            self._patrol_failures += 1
            if self._patrol_failures >= MAX_PATROL_FAILURES:
                self._end_patrol(f'같은 자리에서 {MAX_PATROL_FAILURES}번 실패했습니다. '
                                 '길이 막혔는지 확인하세요.')
                return
        if self._phase == 'turn':
            self._turn()
        elif self._phase == 'look':
            self._look()
        else:
            self._go_to_next()

    def _on_scan(self, msg):
        """라이다 값과 측정 시각을 기억한다."""
        self._scan = msg
        self._scan_stamp = Time.from_msg(msg.header.stamp)

    def _data_age(self):
        """
        라이다와 바퀴 위치(odom) 중 더 오래된 값의 나이(초). 받은 적이 없으면 무한대.

        받은 시각이 아니라 측정 시각을 본다. 통신이 풀리면 밀린 옛 값이 한꺼번에 들어오는데,
        받은 시각으로 보면 옛 값을 정상으로 착각한다.
        """
        try:
            odom = self._tf.lookup_transform('odom', 'base_link', Time()).header.stamp
        except TransformException:
            return math.inf
        if self._scan_stamp is None:
            return math.inf
        now = self.get_clock().now().nanoseconds
        oldest = min(self._scan_stamp.nanoseconds, Time.from_msg(odom).nanoseconds)
        return (now - oldest) / 1e9

    def _check_state(self):
        """통신 상태를 기록하고, 기다리는 단계(look, wait)의 시간이 됐는지 확인한다."""
        now = time.monotonic()
        if self._after_spin is not None and now >= self._spin_deadline:
            # 회전이 끝났는지 모르는 채로 이동을 보내면 두 명령이 함께 나갈 수 있어 포기한다.
            # 다음 요청은 받을 수 있게 기록을 비운다.
            self._spins = 0
            self.get_logger().error('회전이 끝났는지 확인하지 못해 새 목표를 취소합니다.')
            self.cancel_goal('회전이 끝났는지 확인하지 못했습니다.')
        if self._data_age() > STALE_AGE:
            self._fresh_since = None
            self._last_stale = now
        elif self._fresh_since is None:
            self._fresh_since = now
        if self._curving:
            self._check_curve()
        if self._curve:
            self._limit_curve_speed(now)
        if self._role:
            self._check_pair(now)
        if not self._patrolling or self._phase not in ('look', 'wait'):
            return
        if self._phase == 'look':
            # 통신이 끊긴 채로 출발하지 않는다. 돌아오면 바로 이 조건으로 다시 들어온다.
            if now >= self._look_deadline and self._fresh_since is not None:
                self.get_logger().warning('갓길 선을 확인하지 못했지만 지점을 향해 계속 갑니다.')
                if self._save_image.service_is_ready():
                    self._save_image.call_async(Trigger.Request())
                self._leave_corner()
        elif (self._fresh_since is not None
                and now - max(self._fresh_since, self._wait_started) >= STABLE_TIME):
            self._resume()
        elif now - self._wait_started >= WAIT_TIMEOUT:
            self._end_patrol(f'{WAIT_TIMEOUT:.0f}초 동안 통신이 안정되지 않았습니다.')

    def _on_peer(self, msg):
        """상대의 상태와 받은 시각을 기억한다. 믿을 수 없는 값이면 모르는 것으로 한다."""
        self._peer = read_status(msg.data, self._peer_role)
        self._peer_time = time.monotonic()
        if self._patrolling and self._peer and self._peer['state'] == 'PATROL':
            self._peer_started = True

    def _peer_is_fresh(self, now):
        """
        상대의 최근 위치를 알면 True.

        받은 시각과 보낸 시각을 모두 본다. 받은 시각만 보면 밀렸다가 온 옛 위치를, 보낸 시각만
        보면 시계가 앞선 PC의 끊긴 값을 정상으로 착각한다.
        """
        if self._peer is None or now - self._peer_time > STALE_AGE:
            return False
        return abs(self.get_clock().now().nanoseconds / 1e9 - self._peer['seconds']) <= STALE_AGE

    def _pair_gap(self):
        """순찰 경로를 따라 잰 앞뒤 로봇의 간격(m)."""
        mine, peer = self._map_pose()[:2], self._peer['xy']
        return self._loop.gap(*((mine, peer) if self._role == 'leader' else (peer, mine)))

    def _pair_start_problem(self):
        """2대 순찰을 시작하면 안 되는 이유. 문제가 없으면 빈 문자열."""
        if not self._peer_is_fresh(time.monotonic()) or self._map_pose() is None:
            return '상대 로봇의 위치를 받지 못하고 있습니다.'
        if self._pair_gap() <= 0.0:
            return '두 로봇의 앞뒤가 바뀌어 있습니다. R1을 도는 방향 앞쪽에 두세요.'
        return ''

    def _map_pose(self):
        """지금 자기의 지도 위치 (x, y, yaw). 모르면 None. amcl_pose는 드물게 와서 쓰지 않는다."""
        try:
            pose = self._tf.lookup_transform('map', 'base_link', Time()).transform
        except TransformException:
            return None
        return (pose.translation.x, pose.translation.y,
                2 * math.atan2(pose.rotation.z, pose.rotation.w))

    def _update_pair(self, now):
        """상대와의 간격에 맞는 속도 비율과, 멈춰야 하면 그 이유를 갱신한다."""
        if not self._peer_is_fresh(now) or self._map_pose() is None:
            self._pair_speed, self._pair_problem = 0.0, '상대 로봇의 위치가 오지 않아'
        elif self._role == 'follower' and self._peer_started and self._peer['is_docked']:
            # 앞 로봇이 다 돌고 도크에 들어갔으면 길이 비었다. 이때는 2m 안쪽인 자기 도크까지 간다.
            self._pair_speed = 1.0
        else:
            gap = self._pair_gap()
            self._pair_speed = self._gate.update(gap)
            self._pair_problem = f'간격이 {gap:.2f}m라'

    def _check_pair(self, now):
        """
        자기 상태를 상대에게 알리고, 간격에 맞춰 속도를 바꾸거나 멈췄다가 다시 간다.

        모서리에서 도는 동안(turn, look)은 제자리라 부딪힐 일이 없으므로 그대로 두고, 다음
        지점으로 출발할 때 _go_to_next()가 간격을 확인한다.
        """
        self._send_status()
        if self._peer_is_fresh(now):
            self._peer_known = now
        else:
            self._peer_lost = now
        self._update_pair(now)
        if not self._patrolling or not self._route:
            return
        if self._phase == 'hold':
            # 끊김은 몰려서 오는 일이 많아, 상대 위치가 잠깐 들어온 것만으로는 출발하지 않는다.
            if self._pair_speed > 0.0 and now - self._peer_lost >= STABLE_TIME:
                self._phase = 'go'
                self.get_logger().info('간격이 맞아 다시 출발합니다.')
                self._go_to_next()
            elif (now - self._wait_started >= GAP_TIMEOUT
                    or now - max(self._peer_known, self._wait_started) >= WAIT_TIMEOUT):
                self._end_patrol(f'{self._pair_problem} 기다렸지만 나아지지 않았습니다.')
        elif self._phase == 'go' and self._moving:
            if self._pair_speed == 0.0:
                self._drop_goal()
                self._hold()
            else:
                self._send_speed(now)

    def _hold(self):
        """간격이 맞을 때까지 멈춰 서서 기다린다. 실패 횟수에는 넣지 않는다."""
        self._phase = 'hold'
        self._wait_started = time.monotonic()
        self.get_logger().info(f'{self._pair_problem} 멈춰서 기다립니다.')

    def _send_speed(self, now):
        """Nav2의 최고 속도를 비율(%)로 정한다. 유실에 대비해 바뀌지 않아도 1초마다 보낸다."""
        speed, sent = self._sent_speed
        if speed is not None and abs(speed - self._pair_speed) < 0.02 and now - sent < 1.0:
            return
        self._speed_limit.publish(SpeedLimit(
            percentage=True, speed_limit=100.0 * self._pair_speed))
        self._sent_speed = (self._pair_speed, now)

    def _send_status(self):
        """자기 위치와 상태를 상대에게 보낸다. 위치를 모르면 보내지 않아 상대가 멈추게 한다."""
        pose = self._map_pose()
        if pose is None:
            return
        docking = self._parking or (self._patrolling and not self._route)
        state = 'DOCK' if docking else 'PATROL' if self._patrolling else 'IDLE'
        # 라이다나 바퀴 값이 끊기면 위치가 그 자리에 얼어붙으므로, 믿지 말라고 함께 알린다.
        self._status.publish(String(data=make_status(
            self._role, self.get_clock().now().nanoseconds / 1e9, pose, state,
            self._docked or self._parked, self._data_age() <= STALE_AGE)))

    def _arrive(self):
        """
        현재 지점에 도착했을 때, 선을 확인할 모서리면 회전하고 아니면 바로 넘어간다.

        2대 순찰의 도크 앞에서는 Nav2가 아직 이동 중이면(방향을 덜 맞췄으면) 회전부터 한다.
        """
        _, x, y, yaw = self._route[0]
        if len(self._route) > 1 and self._line_expected(x, y, yaw):
            self._phase = 'turn'
            self._extra_turns = 0
            self.get_logger().info('모서리 도착. 다음 방향으로 회전')
            self._turn()
        elif self._role and len(self._route) == 1 and self._moving:
            # 도크 앞에서도 Nav2로 돌면 위치 추정이 밀려 좌우로 번갈아 돈다(_turn 참고).
            # 뒤 로봇이 그동안 모서리에서 기다리므로 한 번에 돈다.
            self._phase = 'turn'
            self._extra_turns = 0
            self.get_logger().info('도크 앞 도착. 도크 쪽으로 회전')
            self._turn()
        else:
            self._straight = False
            self._advance()

    def _line_expected(self, x, y, yaw):
        """
        (x, y)에서 yaw로 갈 때 지도에서 왼쪽에 갓길 선이 있어야 하면 True.

        1m 앞의 왼쪽 45cm가 금지구역인지로 판단한다. 갓길 폭이 60cm라 가운데에서 선까지는
        약 30cm다. 선을 무시하기로 한 도크 쪽은 이 자리가 열려 있어 확인을 건너뛴다.
        """
        ahead, left = 1.0, 0.45
        return not self._zone.contains(
            x + ahead * math.cos(yaw) - left * math.sin(yaw),
            y + ahead * math.sin(yaw) + left * math.cos(yaw))

    def _turn(self):
        """
        진행 중인 이동을 끝내고, 멈춘 것이 확인되면 제자리에서 다음 방향으로 돈다.

        NavigateToPose로 돌지 않는 이유: 도는 동안 위치 추정이 10cm쯤 밀리는데, 그러면 Nav2가
        밀린 만큼 되돌아가려고 반대로 돌며 헤맨다. spin은 바퀴 회전량만 보고 정한 각도를 돈다.
        """
        # 이전 이동의 결과가 순찰 상태를 바꾸지 않도록 번호를 올린다.
        self._goal_id += 1
        handle, self._goal_handle = self._goal_handle, None
        if handle is None:
            self._start_spin(self._goal_id)
            return
        # 이동이 끝나기 전에 돌리면 두 명령이 동시에 바퀴로 나간다.
        handle.get_result_async().add_done_callback(
            lambda _, goal_id=self._goal_id: self._start_spin(goal_id))
        handle.cancel_goal_async()

    def _start_spin(self, goal_id):
        """현재 방향에서 다음 방향까지의 각도만큼 돈다. 그사이 정지됐으면 아무것도 하지 않는다."""
        if goal_id != self._goal_id or not self._patrolling:
            return
        angle = self._remaining_turn()
        if angle is None:
            self._wait_and_retry()
            return
        if not self._spin.server_is_ready():
            self._moving = False
            self._end_patrol('Nav2의 spin이 준비되지 않았습니다.')
            return
        goal = Spin.Goal()
        goal.target_yaw = math.copysign(
            max(abs(angle) - self._overshoot, min(abs(angle), MIN_SPIN)), angle)
        goal.time_allowance = Duration(seconds=SPIN_TIMEOUT).to_msg()
        self._moving = True
        self._spins += 1
        self._spin_deadline = time.monotonic() + SPIN_TIMEOUT + SPIN_END_MARGIN
        self._spin.send_goal_async(goal).add_done_callback(
            partial(self._on_spin_response, goal_id))

    def _on_spin_response(self, goal_id, future):
        """회전이 언제 끝나는지 따로 지켜본 뒤, 나머지는 이동과 똑같이 처리한다."""
        handle = future.result()
        if handle.accepted:
            # 이미 취소·교체된 회전도 바퀴를 돌리고 있을 수 있어 목표 번호와 무관하게 센다.
            handle.get_result_async().add_done_callback(self._on_spin_end)
        else:
            self._on_spin_end()
        self._on_goal_response(goal_id, future)

    def _on_spin_end(self, _=None):
        """회전이 모두 끝났으면 기다리던 이동을 보낸다. 그사이 취소됐으면 보내지 않는다."""
        self._spins = max(0, self._spins - 1)
        if self._spins == 0 and self._after_spin is not None:
            (goal_id, goal), self._after_spin = self._after_spin, None
            if goal_id == self._goal_id:
                self._send_navigation(goal_id, goal)

    def _remaining_turn(self):
        """
        현재 방향에서 다음 방향까지 남은 각도(rad, 왼쪽이 양수). 현재 방향을 모르면 None.

        -180~180도로 맞춰 항상 가까운 쪽으로 돈다. 반시계 순찰의 모서리에서는 왼쪽 90도다.
        """
        try:
            q = self._tf.lookup_transform('map', 'base_link', Time()).transform.rotation
        except TransformException:
            return None
        angle = self._route[0][3] - 2 * math.atan2(q.z, q.w)
        return math.atan2(math.sin(angle), math.cos(angle))

    def _look(self):
        """회전을 마치고 서서, 카메라가 왼쪽 선으로 위치와 방향을 맞추기를 기다린다."""
        self._phase = 'look'
        self._look_deadline = time.monotonic() + LOOK_TIMEOUT

    def _leave_corner(self):
        """다음 지점으로 출발한다. 방향이 많이 틀어져 있으면 그만큼 다시 돈 뒤 확인한다."""
        angle = self._remaining_turn()
        if angle is None:
            self._wait_and_retry()
        elif abs(angle) > TURN_TOLERANCE and self._extra_turns < MAX_EXTRA_TURNS:
            self._extra_turns += 1
            self.get_logger().info(f'방향이 {math.degrees(angle):+.0f}도 남아 다시 맞춥니다.')
            self._phase = 'turn'
            self._turn()
        else:
            self._straight = True
            self._advance()

    def _advance(self):
        """현재 지점을 끝내고 다음 지점으로 간다. 남은 지점이 없으면 도킹한다."""
        self._phase = 'go'
        self._curve_blocked = False
        self._route.pop(0)
        if self._route:
            self._go_to_next()
            return
        seconds = (self.get_clock().now() - self._patrol_started).nanoseconds / 1e9
        self.get_logger().info(f'순찰 완료 ({seconds:.0f}초)')
        self._start_docking()

    def _on_aligned(self, msg):
        """모서리에서 기다리는 중에 위치가 왼쪽 선과 맞았다는(곧 맞는다는) 알림이 오면 출발한다."""
        if msg.data and self._patrolling and self._phase == 'look':
            self.get_logger().info('왼쪽 갓길 선 확인')
            self._leave_corner()

    def _start_docking(self):
        """
        도크 앞에서 도킹을 시작한다.

        실기는 Create3의 /dock에 맡긴다. 적외선으로 도크를 보며 맞추므로 AMCL보다 정확하다.
        Gazebo에는 /dock이 없어 주차 위치까지 Nav2로 이동한다.
        """
        if self._dock_pose is None:
            self._end_patrol('이 로봇의 도크 위치가 없어 도킹하지 않습니다.')
        elif self._dock.server_is_ready():
            self.get_logger().info('도킹 시작')
            # 정지 후 새 순찰을 시작하면 번호가 바뀌어, 늦게 온 이전 도킹의 응답을 구분할 수 있다.
            self._dock.send_goal_async(Dock.Goal()).add_done_callback(
                partial(self._on_dock_response, self._goal_id))
        elif self.get_parameter('use_sim_time').value:
            self.get_logger().info('가상 도크로 주차')
            self._patrolling = False
            self._parking = self.send_shoulder_goal(*self._dock_pose, parking=True)
        else:
            self._end_patrol('/dock을 찾을 수 없어 도크 앞에서 멈췄습니다.')

    def _on_dock_response(self, goal_id, future):
        """Create3가 도킹을 수락했는지 확인한다."""
        handle = future.result()
        if goal_id != self._goal_id or not self._patrolling:
            # 수락을 기다리는 사이 정지됐거나 새 순찰이 시작됐다면 도킹하지 않는다.
            if handle.accepted:
                handle.cancel_goal_async()
        elif not handle.accepted:
            self._end_patrol('도킹이 거절됐습니다.')
        else:
            handle.get_result_async().add_done_callback(partial(self._on_dock_result, goal_id))

    def _on_dock_result(self, goal_id, future):
        """도킹 결과를 알린다. 실패해도 자동으로 다시 시도하지 않는다(도크 충돌 방지)."""
        if goal_id != self._goal_id:
            # 취소된 이전 도킹의 결과다. 처리하면 새로 시작한 순찰을 끝내 버린다.
            return
        if future.result().result.is_docked:
            self._end_patrol('도킹했습니다.')
        else:
            self._end_patrol('도킹하지 못했습니다. 로봇과 도크를 확인하세요.')

    def _reject_reason(self, x, y, parking):
        """목표를 보내면 안 되는 이유를 반환한다. 문제가 없으면 None."""
        if self._zone is None:
            return '갓길 구간을 아직 받지 못했습니다.'
        if self._robot_xy is None:
            return '현재 위치를 모릅니다(/amcl_pose 없음).'
        if self._zone.has_left(*self._robot_xy):
            return '로봇이 갓길 밖에 있습니다.'
        # 가상 주차 자리는 지도의 도크 자국과 붙어 있어 여유 거리 검사를 통과할 수 없다.
        if self._zone.has_left(x, y) if parking else not self._zone.fits_robot(x, y):
            return '목표가 갓길 밖이거나 선에 너무 가깝습니다.'
        if not self._nav.server_is_ready():
            return 'Nav2가 준비되지 않았습니다.'
        return None

    def send_shoulder_goal(self, x, y, yaw, parking=False):
        """
        갓길 안의 목표 (x, y[m], yaw[rad], map 좌표계)로 이동을 시작한다.

        parking: 가상 도크에 주차할 때만 True. 도크 자국 옆까지 가는 것을 허용한다.
        반환값: 받아들였으면 True, 거부했으면 False. 거부해도 진행 중이던 주행은 유지된다.
        모서리에서 회전 중이면 회전을 취소하고, 끝난 것이 확인된 뒤에 전송한다.
        """
        reason = self._reject_reason(x, y, parking)
        if reason:
            self.get_logger().warning(f'목표 거부 ({x:.2f}, {y:.2f}): {reason}')
            return False

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self._goal_id += 1
        self._moving = True
        self._curving = False
        if self._spins:
            # spin과 이동은 서로 다른 서버라 Nav2가 알아서 바꿔 주지 않는다. 바로 보내면 두
            # 명령이 동시에 바퀴로 나간다. 아직 수락 전인 회전은 _on_goal_response가 취소한다.
            self._after_spin = (self._goal_id, goal)
            if self._goal_handle is not None:
                self._goal_handle.cancel_goal_async()
                self._goal_handle = None
            self.get_logger().info('회전을 멈춘 뒤 새 목표로 이동합니다.')
        else:
            self._send_navigation(self._goal_id, goal)
        return True

    def _send_navigation(self, goal_id, goal):
        """검사를 마친 목표를 Nav2로 보낸다."""
        self._nav.send_goal_async(
            goal, feedback_callback=partial(self._on_feedback, goal_id)
        ).add_done_callback(partial(self._on_goal_response, goal_id))
        position = goal.pose.pose.position
        self.get_logger().info(f'갓길 목표 전송 ({position.x:.2f}, {position.y:.2f})')

    def cancel_goal(self, reason='주행을 취소했습니다.'):
        """진행 중인 목표를 취소한다. 아직 수락 전이면 수락되는 즉시 취소된다."""
        self._end_patrol(reason)
        self._after_spin = None
        self._parking = False
        self._drop_goal()

    def _on_goal_response(self, goal_id, future):
        """Nav2의 수락 여부를 처리한다."""
        handle = future.result()
        if goal_id != self._goal_id:
            # 수락을 기다리는 사이 취소되거나 교체된 목표이므로 실행되지 않게 한다.
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._moving = self._parking = False
            self.get_logger().error('Nav2가 목표를 거절했습니다.')
            if self._patrolling:
                # 통신이 끊겨 현재 위치를 모를 때도 거절하므로 기다렸다가 다시 보낸다.
                self._wait_and_retry()
            return
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(partial(self._on_result, goal_id))

    def _on_feedback(self, goal_id, message):
        """순찰 모서리에 충분히 가까워지면 도착으로 처리한다. 한 대면 도크 앞은 Nav2가 맞춘다."""
        if goal_id != self._goal_id or not self._patrolling or self._phase != 'go':
            return
        position = message.feedback.current_pose.pose.position
        distance = math.dist((position.x, position.y), self._route[0][1:3])
        entering = self._route[0][1:3] not in self._patrol_points
        if (self._straight and message.feedback.distance_remaining
                > DETOUR_RATIO * distance + DETOUR_MARGIN):
            self._refuse_detour()
        elif (self._curve and distance <= (ENTRY_TAKEOVER if entering else CURVE_TAKEOVER)
                and len(self._route) > 1 and self._follow.server_is_ready()
                and (points := self._curve_points())):
            self._straight, self._curve_shift = True, 0.0 if entering else CURVE_BLIND_EARLY
            self._follow_curve(points)
        elif self._role:
            if distance <= PAIR_CORNER_RADIUS:
                self._arrive()
        elif len(self._route) > 1 and distance <= CORNER_RADIUS:
            self._arrive()

    def _curve_points(self):
        """
        곡선 길이 지나갈 지점 [(x, y), ...]. 지금은 곡선으로 갈 수 없으면 빈 목록.

        마지막 모서리 다음은 도크 앞까지 이어, 도크 앞에서만 멈추게 한다. 모서리가 더 남았으면
        CURVE_AHEAD개까지만 준다.
        """
        here = self._map_pose()
        corners = self._route[:-1] if self._dock_pose is not None else self._route
        if not self._curve or self._curve_blocked or here is None or not corners:
            return []
        return [here[:2], *[(x, y) for _, x, y, _ in self._route[:CURVE_AHEAD]]]

    def _follow_curve(self, points, replace=False):
        """
        points를 둥글게 이은 길을 Nav2의 주행 서버에 바로 보낸다.

        Nav2의 길찾기를 거치지 않아 장애물을 돌아가지는 못한다. 막히면 주행 서버가 멈추고 실패를
        알리며, 그때는 다음 모서리까지 평소 방식(길찾기 + 멈춰서 회전)으로 간다.

        replace: 가고 있는 곡선 길을 멈추지 않고 새 길로 바꾼다.
        """
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in round_path(turn_early(points, self._curve_early, self._curve_shift)):
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(pose)
        goal = FollowPath.Goal(path=path, controller_id='FollowCurve')
        self._goal_id += 1
        self._moving = self._curving = True
        if replace:
            # 먼저 취소하면 그사이 멈춘다. 새 길을 보내면 주행 서버가 달리면서 바꾼다. 앞 목표의
            # 기록은 수락 전까지 남겨, 거절되거나 그사이 정지 명령이 와도 취소할 수 있게 한다.
            self._send_curve(self._goal_id, goal)
            return
        handle, self._goal_handle = self._goal_handle, None
        if handle is None:
            self._send_curve(self._goal_id, goal)
            return
        # Nav2의 이동이 끝나기 전에 보내면, 그 이동이 실패로 처리돼 복구 동작이 함께 나간다.
        handle.get_result_async().add_done_callback(
            lambda _, goal_id=self._goal_id: self._send_curve(goal_id, goal))
        handle.cancel_goal_async()

    def _send_curve(self, goal_id, goal):
        """곡선 길을 보낸다. 앞 이동이 끝나기를 기다리는 사이 정지됐으면 보내지 않는다."""
        if goal_id != self._goal_id or not self._patrolling:
            return
        self._follow.send_goal_async(goal).add_done_callback(
            partial(self._on_goal_response, goal_id))
        self.get_logger().info(f'곡선 길 전송 (모서리 {len(self._route) - 1}곳)')

    def _check_curve(self):
        """곡선 길을 가는 중에 모서리를 지났으면 남은 목록에서 뺀다. 멈추지 않는다."""
        here = self._map_pose()
        if here is None or not self._route:
            return
        if len(self._route) == 1:
            if self._dock_pose is not None and self._beside_dock(here):
                self._face_dock()
            return
        name, x, y, yaw = self._route[0]
        turn = math.atan2(math.sin(yaw - here[2]), math.cos(yaw - here[2]))
        if math.dist(here[:2], (x, y)) <= CURVE_NEAR and abs(turn) <= CURVE_TURNED:
            self._route.pop(0)
            self._curve_shift = 0.0
            self.get_logger().info(f'{name} 모서리를 곡선으로 통과')
            if len(self._route) >= CURVE_AHEAD and self._goal_handle is not None:
                self._follow_curve(self._curve_points(), replace=True)
        else:
            self._aim_corner(here, (x, y))

    def _beside_dock(self, here):
        """도크 옆 직선을 따라 도크 앞까지 DOCK_FRONT_RANGE 안으로 왔으면 True. 옆으로 어긋난 것은 안 본다."""
        (x, y), (to_x, to_y) = self._patrol_points[-1], self._patrol_points[0]
        yaw = math.atan2(to_y - y, to_x - x)
        _, x, y, _ = self._route[0]
        left = (x - here[0]) * math.cos(yaw) + (y - here[1]) * math.sin(yaw)
        return left <= DOCK_FRONT_RANGE and math.dist(here[:2], (x, y)) <= CURVE_NEAR

    def _face_dock(self):
        """
        도크 앞에서 이동을 끝내고 도크 쪽으로 한 번에 돈다.

        Nav2로 돌면 위치 추정이 밀려 좌우로 번갈아 돈다(_turn 참고, Gazebo에서 10~25초).
        """
        self._curving = False
        self._phase = 'turn'
        self._extra_turns = 0
        self.get_logger().info('도크 앞 도착. 도크 쪽으로 회전')
        self._turn()

    def _aim_corner(self, here, corner):
        """
        정면 벽까지 잰 거리로 다음 모서리에서 도는 자리를 맞춘다. 벽을 못 재면 그대로 둔다.

        로봇이 아는 위치는 고치지 않는다. 지도의 벽이 실제와 조금 달라, 고쳐도 되돌아가기 때문이다.
        """
        if (corner not in self._patrol_points or self._scan is None
                or self._goal_handle is None):
            return
        index = self._patrol_points.index(corner)
        last = index == len(self._patrol_points) - 1
        before = self._patrol_points[index - 1]
        heading = math.atan2(corner[1] - before[1], corner[0] - before[0])
        off = math.atan2(math.sin(heading - here[2]), math.cos(heading - here[2]))
        if abs(off) > WALL_ANGLE:
            return
        try:
            # 라이다는 로봇 중심보다 4cm 뒤에 있고, 값이 오는 동안에도 로봇은 3cm쯤 나아간다.
            # 그래서 잰 순간의 라이다 위치를 쓴다. 그때의 위치가 아직 없으면 가장 최근 것을 쓴다.
            frame, stamp = self._scan.header.frame_id, Time.from_msg(self._scan.header.stamp)
            if not self._tf.can_transform('map', frame, stamp):
                stamp = Time()
            lidar = self._tf.lookup_transform('map', frame, stamp).transform
        except TransformException:
            return
        lidar_yaw = 2 * math.atan2(lidar.rotation.z, lidar.rotation.w)
        wall = wall_ahead(self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
                          heading - lidar_yaw)
        if wall is None:
            return
        left = wall - (DOCK_CORNER_WALL if last else CORNER_WALL)
        if not WALL_RANGE[0] <= left <= WALL_RANGE[1]:
            return
        known = ((corner[0] - lidar.translation.x) * math.cos(heading)
                 + (corner[1] - lidar.translation.y) * math.sin(heading))
        shift = known - left
        if index == 0:  # 도크 옆 직선(마지막 지점 -> 첫 지점)의 끝
            shift += CURVE_BLIND_MARGIN
        if abs(shift) > WALL_MAX_SHIFT or abs(shift - self._curve_shift) < WALL_MIN_CHANGE:
            return
        points = self._curve_points()
        if points:
            self._curve_shift = shift
            self.get_logger().info(f'정면 벽 {wall:.2f}m. 모서리를 {shift * 100:+.0f}cm 일찍 돈다')
            self._follow_curve(points, replace=True)

    def _limit_curve_speed(self, now):
        """곡선 길에서 모서리 근처면 속도를 낮추고, 아니면 제한을 푼다. 유실에 대비해 1초마다 보낸다."""
        here = self._map_pose()
        slow = (self._curving and len(self._route) > 1 and here is not None
                and math.dist(here[:2], self._route[0][1:3])
                <= CURVE_SLOW_RANGE + max(0.0, self._curve_shift))
        limit, (sent, when) = CURVE_SPEED if slow else 0.0, self._curve_limit
        if limit == sent and now - when < 1.0:
            return
        self._speed_limit.publish(SpeedLimit(percentage=True, speed_limit=limit))
        self._curve_limit = (limit, now)

    def _refuse_detour(self):
        """반대 방향으로 도는 경로를 따라가지 않고 다시 계획시킨다. 반복되면 순찰을 끝낸다."""
        self.get_logger().warning('반대 방향으로 도는 경로라 거부합니다.')
        self._wait_and_retry()

    def _on_result(self, goal_id, future):
        """현재 목표의 최종 결과를 기록한다."""
        if goal_id != self._goal_id:
            return
        self._moving = False
        curving, self._curving = self._curving, False
        self._goal_handle = None
        status = future.result().status
        turning = self._patrolling and self._phase == 'turn'
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('회전 완료' if turning else '갓길 목표에 도착했습니다.')
        else:
            self.get_logger().error(
                '회전하지 못했습니다.' if turning else '갓길 목표에 도착하지 못했습니다.')
        if self._parking:
            self._parking = False
            self._parked = status == GoalStatus.STATUS_SUCCEEDED
        if self._patrolling and curving and status == GoalStatus.STATUS_SUCCEEDED:
            if len(self._route) == 1 and self._dock_pose is not None:
                self._face_dock()
            else:
                self._go_to_next()
        elif self._patrolling:
            self._curve_blocked |= curving
            self._continue_patrol(status)


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = PatrolAndDeployNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
