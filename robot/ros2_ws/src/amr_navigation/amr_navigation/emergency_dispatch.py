"""
===============================================================================
[파일 역할] 순찰 목표를 취소하거나 R1 단독 시험의 정지 상태에서 비상 배치를 시작한다.
[소속 파트] robot / amr_navigation, patrol_and_deploy_node에서 사용할 주행 로직
[핵심 로직] 명령 검증 → 기존 목표 취소 확인 → 필요 시 통로 반영 대기 → 선택 경유점 통과 → 최종 배치 판정
[입출력 계약] 입력은 브리지가 해석한 dispatch_emergency와 기존 액션 핸들이다.
             출력은 /navigate_to_pose 요청과 브리지에 돌려줄 mission_ack다.
[의존성/참고] ROS 2 Jazzy, SDD §3.1.2·4.3, 인터페이스 계약 V1.1 §1~3
[실행 조건] 단일 실행기에서 명령을 한 번 수락하고 주기적으로 poll을 호출한다.
             실패 시 호출자가 SAFE_HOLD 정지와 신규 주행 차단을 담당한다.
===============================================================================
"""

import math
from datetime import UTC, datetime

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose


def validate_dispatch(command, robot_id, role):
    """대상과 역할이 일치하면 map 기준 (m, m, rad)를 반환하고 잘못된 명령은 취소 전에 거절한다."""
    if not isinstance(command, dict) or command.get("type") != "dispatch_emergency":
        raise ValueError("비상 배치 명령이 아님")
    if command.get("target_robot") != robot_id or command.get("role") != role:
        raise ValueError("대상 로봇 또는 역할 불일치")
    event = command.get("event_id")
    if (
        not isinstance(event, str)
        or not event.strip()
        or type(command.get("enable_warning")) is not bool
    ):
        raise ValueError("사건 ID 또는 경고 설정 오류")
    pose = command.get("target_pose")
    if not isinstance(pose, dict) or not pose:
        raise ValueError("목표 자세 누락")
    values = tuple(pose.get(key) for key in ("x", "y", "yaw"))
    # JSON의 bool은 Python에서 int의 하위 타입이므로 좌표로 허용하지 않는다.
    try:
        if all(type(v) in (int, float) and math.isfinite(v) for v in values):
            return tuple(map(float, values))
    except OverflowError:
        pass
    raise ValueError("목표 좌표는 유한한 숫자여야 함")


class EmergencyDispatch:
    """검증된 사건 한 건의 취소·배치 결과를 추적한다. 재전송으로 목표를 중복 생성하지 않는다."""

    def __init__(self, nav, clock, patrol, patrol_result, command, target, via=None, *, idle_r1=False):
        """진행 중 순찰을 취소한다. 단독 시험은 호출자가 정지와 Nav2 유휴를 확인해야 한다."""
        if idle_r1:
            # 기존 순찰 핸들이 있거나 R2 명령이면 취소 확인을 건너뛸 수 없다.
            if (patrol is not None or patrol_result is not None or via is not None
                    or command.get("target_robot") != "R1"):
                raise ValueError("R1 정지 상태의 단일 목표만 허용")
        elif patrol is None or patrol_result is None or patrol_result.done():
            raise ValueError("기존 목표가 이미 종료됨")
        self.nav = nav
        self.clock = clock
        self.command = command
        self.target = target
        self.via = via
        self.started = clock.now().nanoseconds
        self.request = self.handle = self.result = None
        self.canceled_s = self.accepted_s = None
        if idle_r1:
            self._send(target)
            return
        self.patrol = patrol
        self.patrol_id = patrol.goal_id
        self.patrol_result = patrol_result
        self.cancel = patrol.cancel_goal_async()

    def elapsed(self):
        """수신 이후 경과 시간(초)을 노드 시계로 계산한다. Gazebo에서는 /clock을 따른다."""
        return (self.clock.now().nanoseconds - self.started) / 1e9

    def poll(self, ready=None):
        """완료 전에는 False, 도착 시 True를 반환한다. 취소·배치 실패나 시간 초과는 예외로 알린다."""
        # SDD §4.3의 두 대 배치 예산을 이 로봇에서는 명령 수신부터 적용한다.
        elapsed = self.elapsed()
        # 단일 시험에서는 수신부터 새 목표 수락까지 2초를 상한으로 둔다.
        # 이를 넘긴 뒤 뒤늦게 취소 응답이 와도 새 목표를 시작하지 않는다.
        if self.accepted_s is None and elapsed > 2.0:
            raise TimeoutError("비상 목표 전환 2초 초과")
        if elapsed > 20.0:
            raise TimeoutError("비상 배치 20초 초과")
        if self.request is None:
            if not self.cancel.done():
                return False
            reply = self.cancel.result()
            if reply.return_code != CancelGoal.Response.ERROR_NONE or not any(
                item.goal_id == self.patrol_id for item in reply.goals_canceling
            ):
                raise RuntimeError("기존 목표 취소 거절 또는 ID 불일치")
            # 취소 접수(CANCELING)는 정지 완료가 아니다. 기존 액션이 CANCELED일 때만 전환한다.
            if not self.patrol_result.done():
                return False
            if self.patrol_result.result().status != GoalStatus.STATUS_CANCELED:
                raise RuntimeError("기존 목표 취소 완료를 확인하지 못함")
            if self.canceled_s is None:
                self.canceled_s = self.elapsed()
            # 취소 접수만으로는 지도도 바꾸지 않는다. 대기 시간도 전환 예산에 포함한다.
            if ready is not None and not ready():
                return False
            if self.elapsed() > 2.0:
                raise TimeoutError("통로 준비 중 비상 전환 기한 초과")
            self._send(self.via or self.target)
        if self.handle is None:
            if not self.request.done():
                return False
            self.handle = self.request.result()
            if not self.handle.accepted:
                raise RuntimeError("Nav2 비상 목표 거절")
            if self.accepted_s is None:
                self.accepted_s = self.elapsed()
            self.result = self.handle.get_result_async()
        if not self.result.done():
            return False
        result = self.result.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(
                f"비상 이동 실패 status={result.status}, code={result.result.error_code}"
            )
        # 갓길 경유 성공은 배치 완료가 아니다. 두 구간 모두 처음 시작한 20초 예산에 포함한다.
        if self.via is not None:
            self.via = None
            self._send(self.target)
            return False
        return True

    def _send(self, target):
        """다음 좌표의 요청을 등록한다. 이전 구간의 핸들과 결과는 재사용하지 않는다."""
        self.handle = self.result = None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.clock.now().to_msg()
        pose = goal.pose.pose
        pose.position.x, pose.position.y, yaw = target
        pose.orientation.z = math.sin(yaw / 2)
        pose.orientation.w = math.cos(yaw / 2)
        self.request = self.nav.send_goal_async(goal)

    def abort(self):
        """시간 초과나 중단 뒤 늦게 수락된 목표도 즉시 취소한다."""
        if self.request is None:
            # 최초 취소가 거절되거나 접수 중 끊겼을 때 원래 주행도 다시 중단 요청한다.
            if not self.patrol_result.done():
                self.patrol.cancel_goal_async()
            return
        if self.handle is None:
            self.request.add_done_callback(self._cancel_late)
        elif self.handle.accepted and (self.result is None or not self.result.done()):
            self.handle.cancel_goal_async()

    @staticmethod
    def _cancel_late(future):
        """수락 대기 중 중단한 목표의 실행을 차단한다."""
        if not future.cancelled() and not future.exception() and future.result().accepted:
            future.result().cancel_goal_async()

    def ack(self, status, detail):
        """계약 §3.1 형식으로 사건 ID를 유지한 임무 응답을 만든다. 전송은 브리지가 담당한다."""
        return dispatch_ack(self.command, status, detail)


def dispatch_ack(command, status, detail):
    """배치 시작 전 거절도 동일한 관제 응답 형식과 UTC 시각을 사용한다."""
    return {
        "type": "mission_ack",
        "event_id": command["event_id"],
        "robot_id": command["target_robot"],
        "mission": "DISPATCH_EMERGENCY",
        "status": status,
        "timestamp": datetime.now(UTC).isoformat(timespec="milliseconds"),
        "detail": detail,
    }
