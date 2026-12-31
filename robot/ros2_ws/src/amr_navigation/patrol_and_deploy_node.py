"""
===============================================================================
[파일 역할] 한 로봇의 순찰 목표를 취소하고 같은 Nav2 서버에 비상 목표를 전송한다.
[소속 파트] robot / amr_navigation, 각 PC의 브리지와 같은 실행기에서 사용
[핵심 로직] 순찰 수락 → 배치 검증 → 취소 확인 → 최종 배치 → R2 경고
[입출력 계약] 정렬 후 순찰 자세와 WS dispatch_emergency를 함수로 받고 mission_ack를 돌려준다.
             ROS는 /map, /navigate_to_pose, /cmd_vel 및 R2의 /cmd_audio만 쓴다.
[의존성/참고] SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §2·3.1
[실행 조건] 한 사건을 처리한다. 상위 브리지가 인증·정렬·안전 감시와 WS 전송을 맡는다.
             PC 2의 위험 판정과 승인된 return_dock은 warning.escalate와 approve로 전달한다.
===============================================================================
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from emergency_dispatch import EmergencyDispatch, validate_dispatch
from r2_warning import R2Warning


class PatrolAndDeploy(Node):
    """순찰 액션을 소유하고 유효한 배치 한 건에만 전환한다. 실패하면 정지를 유지한다."""

    def __init__(self, send_ack):
        """로봇 ID와 역할을 필수로 받는다. 누락 시 임의 역할로 출발하지 않는다."""
        if not callable(send_ack):
            raise TypeError("브리지의 mission_ack 전송 큐 등록 함수가 필요합니다.")
        self.send_ack = send_ack
        super().__init__("patrol_and_deploy")
        self.robot = self.declare_parameter("robot_id", "").value
        self.role = self.declare_parameter("role", "").value
        if (
            self.robot not in ("R1", "R2")
            or not self.role.strip()
            or (self.robot == "R2") != (self.role == "REAR_GUARD")
        ):
            raise ValueError("robot_id와 role을 지정하세요.")
        self._check_environment()
        self.warning = self._rear_warning() if self.robot == "R2" else None
        # 경유점은 로컬 의미 지도에서 받는다. PC 3의 배치 JSON에는 필드를 추가하지 않는다.
        via = self.declare_parameter("shoulder_via", rclpy.Parameter.Type.DOUBLE_ARRAY)
        self.via = tuple(via.value or ()) if via.type_ != rclpy.Parameter.Type.NOT_SET else ()
        if self.via and (
            self.robot != "R1" or len(self.via) != 3 or not all(map(math.isfinite, self.via))
        ):
            raise ValueError("갓길 경유점은 R1의 map 좌표 세 값만 허용합니다.")
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.grid = self.request = self.patrol = self.switch = None
        self.hold = self.done = False
        # 지도는 나중에 접속해도 받아야 한다. 정지 명령은 RELIABLE·깊이 1로 최신 값만 유지한다.
        self.create_subscription(
            OccupancyGrid,
            "/map",
            self.map_received,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.brake = self.create_publisher(Twist, "/cmd_vel", 1)
        # 단일 실행기에서 Nav2 응답을 기다리며 명령 콜백을 가로막지 않는다.
        self.create_timer(0.02, self.poll)

    def _check_environment(self):
        """계약 §1.1의 담당 도메인에서만 실물 출력을 준비한다. 모의 역할은 차단한다."""
        if (self.context.get_domain_id() != {"R1": 3, "R2": 4}[self.robot]
                or self.role.startswith("LAB_") or self.get_parameter("use_sim_time").value):
            raise ValueError("실물 로봇의 도메인, 역할, 시각 설정을 확인하세요.")

    def _rear_warning(self):
        """R2에서만 도착 전에 부저 발행기를 준비한다. 초기화 실패 시 출발하지 않는다."""
        return R2Warning(self)

    def map_received(self, grid):
        """정적 지도 한 장을 보관한다. 수신 전에는 목표를 차단한다."""
        self.grid = grid

    def free(self, x, y):
        """map 좌표가 빈 셀인지 검사한다. 회전 지도와 미지 셀은 거부한다."""
        if self.grid is None or not math.isfinite(x) or not math.isfinite(y):
            return False
        m = self.grid.info
        if m.resolution <= 0 or abs(m.origin.orientation.z) > 1e-6:
            return False
        col = (x - m.origin.position.x) / m.resolution
        row = (y - m.origin.position.y) / m.resolution
        return (
            0 <= col < m.width
            and 0 <= row < m.height
            and self.grid.data[int(row) * m.width + int(col)] == 0
        )

    def start(self, pose):
        """정렬 완료 후 전달된 map 순찰 목표 하나만 요청한다. 중복 요청은 무시한다."""
        if self.request is not None or self.hold:
            return
        p = pose.pose.position
        if (
            pose.header.frame_id != "map"
            or not self.free(p.x, p.y)
            or not self.nav.server_is_ready()
        ):
            self.get_logger().warning("순찰 시작 보류 · 지도와 Nav2 상태 확인")
            return
        self.request = self.nav.send_goal_async(NavigateToPose.Goal(pose=pose))

    def report(self, status, detail):
        """브리지용 응답을 발행한다. 성공 시에만 같은 배치와 응답을 내부에 함께 전달한다."""
        ack = self.switch.ack(status, detail)
        # 도착 직후 같은 실행기에서 후방 경고를 시작한다. 별도의 도착 메시지는 만들지 않는다.
        if status == "ARRIVED" and self.warning is not None:
            self.warning.start(self.switch.command, ack)
        try:
            self.send_ack(ack)
        except Exception as exc:
            # 큐 포화·연결 종료 등 외부 전송 실패 시 후속 목표를 발행하지 않는다.
            self._stop(f"mission_ack 전달 실패 · {exc}")

    def _stop(self, reason):
        """정지를 유지하고 수락된 목표를 취소한다. 브리지 실패 시 응답을 재귀 호출하지 않는다."""
        self.hold = True
        self.brake.publish(Twist())
        self.get_logger().error(f"SAFE_HOLD {reason}")
        active = self.switch.handle if self.switch and self.switch.handle else self.patrol
        if active and active.accepted:
            active.cancel_goal_async()

    def dispatch(self, cmd):
        """브리지가 해석한 dispatch_emergency를 검사한다. 부적합한 명령은 순찰을 취소하지 않는다."""
        if self.hold or self.switch or self.patrol is None:
            return
        try:
            goal = validate_dispatch(cmd, self.robot, self.role)
            # 정적 지도 검사와 별도로 관제에서 사고차 후단 2.00±0.10 m와 이격 0.30 m 이상을 확인한다.
            if not self.free(*goal[:2]) or (self.via and not self.free(*self.via[:2])):
                raise ValueError("지도 밖 또는 점유된 비상 목표")
            self.switch = EmergencyDispatch(
                self.nav,
                self.get_clock(),
                self.patrol,
                self.result,
                cmd,
                goal,
                via=self.via or None,
            )
        except ValueError as exc:
            self.get_logger().warning(str(exc))
            return
        self.report("ACCEPTED", "cancel_patrol_requested")

    def poll(self):
        """액션 완료를 비동기로 확인한다. 실패·시간 초과 시 활성 목표 취소와 정지를 요청한다."""
        if self.hold:
            self.brake.publish(Twist())
            return
        if self.done or self.request is None or not self.request.done():
            return
        try:
            if self.patrol is None:
                self.patrol = self.request.result()
                if not self.patrol.accepted:
                    raise RuntimeError("순찰 목표 거절")
                self.result = self.patrol.get_result_async()
            if self.switch is None:
                if self.result.done():
                    raise RuntimeError("비상 명령 전 순찰 종료")
                return
            if self.switch.poll():
                self.done = True
                # 계약상 배치 위치 선정·후단 거리 검증은 별도다. 여기서는 Nav2 성공만 보고한다.
                self.report("ARRIVED", "nav2_goal_reached")
        except (RuntimeError, TimeoutError, ValueError) as exc:
            self._stop(exc)
            if self.switch:
                self.report("FAILED", str(exc))
