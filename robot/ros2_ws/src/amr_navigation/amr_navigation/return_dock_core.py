"""
===============================================================================
[파일 역할]    관제 종료 승인(return_dock) 후 충전독 복귀·도킹 판단 로직 (R1·R2 공통)
[소속 파트]    robot
[핵심 로직]    1) 승인·사건 ID 확인 -> 2) Nav2 준비 대기 -> 3) 충전독 앞 주행 -> 도킹
               -> 4) 실패 시 1회 재시도, 승인 후 2분 초과 시 FAILED (자동 철수·자동 순찰 재개 없음)
[입출력 계약]  - Input : dispatch/return_dock/start_patrol/safe_hold/recover, Nav2 연결·거절, 주행·도킹 결과
               - Output: Ack/Navigate/Dock/Cancel 동작 목록
[의존성/참고]  ROS 미의존(단위 테스트용). SDD 3.1.1 FSM, 계약서 3.1, 시나리오 S-06
===============================================================================
"""

from dataclasses import dataclass
from enum import Enum


class Phase(Enum):
    """내부 단계. RETURN/DOCK/SAFE_HOLD는 계약서 FSM 문자열과 같다."""

    READY = 'READY'  # 복귀 명령 대기 (계약 상태가 아니며 외부로 보내지 않음)
    WAIT_NAV = 'WAIT_NAV'  # 승인을 받아 두고 Nav2 준비를 기다림 (역시 계약 상태가 아님)
    RETURN = 'RETURN'
    DOCK = 'DOCK'
    SAFE_HOLD = 'SAFE_HOLD'


NAV_RETRY_SEC = 0.5  # 켜지는 중인 Nav2에 요청이 몰리지 않게 다시 묻는 간격
ACTIVE = (Phase.WAIT_NAV, Phase.RETURN, Phase.DOCK)  # 승인을 받아 처리 중인 단계


@dataclass(frozen=True)
class Ack:
    """PC 3에 보낼 mission_ack(RETURN_DOCK)."""

    event_id: str
    status: str
    detail: str


@dataclass(frozen=True)
class Navigate:
    """충전독 앞 지점으로 주행 시작. token으로 이전 동작의 늦은 결과를 구분한다."""

    token: int


@dataclass(frozen=True)
class Dock:
    """도킹 시작."""

    token: int


@dataclass(frozen=True)
class Cancel:
    """token에 해당하는 주행 또는 도킹 취소."""

    token: int


class ReturnDockCore:
    """이벤트를 받아 상태를 바꾸고, 노드가 실행할 동작 목록을 돌려주는 상태 머신."""

    def __init__(self, dock_pose_set, max_retries=1, return_timeout_sec=120.0, nav_wait_sec=5.0):
        """
        복귀 설정을 받는다.

        :param dock_pose_set: 충전독 앞 좌표 설정 여부. 없으면 움직이지 않고 실패를 보고한다.
        :param max_retries: 승인 1회당 재시도 횟수. 주행과 도킹 실패를 합쳐 센다.
        :param return_timeout_sec: 승인부터 도킹 완료까지의 제한 시간(재시도 포함).
        :param nav_wait_sec: Nav2 준비를 기다리는 최대 시간. 지나면 nav_unavailable로 실패한다.
        """
        self.phase = Phase.READY
        self._dock_pose_set = dock_pose_set
        self._max_retries = max_retries
        self._timeout = return_timeout_sec
        self._nav_wait = nav_wait_sec
        self._event_id = None
        self._localized = False
        self._docked = False
        self._nav_ready = False
        self._token = 0
        self._retries_left = 0
        self._approved_at = 0.0
        self._wait_started = 0.0
        self._next_ask = 0.0

    def on_localized(self):
        """AMCL 위치를 받았음을 기록한다. 위치를 모르면 신규 주행을 하지 않는다(BRD 4.1)."""
        self._localized = True

    def on_dock_status(self, docked):
        """현재 도킹 여부를 기록한다."""
        self._docked = docked

    def on_nav_status(self, ready):
        """Nav2 주행 액션 서버에 연결되어 있는지 기록한다."""
        self._nav_ready = ready

    def on_dispatch(self, event_id):
        """새 비상 배치. 복귀 중이었다면 사고 대응이 우선이므로 취소한다."""
        actions = self._abort('new_emergency')
        self._event_id = event_id
        return actions

    def on_start_patrol(self):
        """순찰 재개. 지난 사건의 return_dock이 순찰 중인 로봇을 되돌리지 못하게 한다."""
        if self.phase is Phase.READY:
            self._event_id = None
        return []

    def on_return_dock(self, event_id, now):
        """관제 종료 승인을 처리한다. 이 함수만이 복귀를 시작할 수 있다(자동 철수 금지)."""
        if self.phase in ACTIVE:
            if event_id == self._event_id:
                return []  # 중복 승인. 진행 중인 복귀를 유지한다.
            return [Ack(event_id, 'FAILED', 'event_mismatch')]
        reason = None
        if self.phase is Phase.SAFE_HOLD:
            reason = 'safe_hold'
        elif event_id is None or event_id != self._event_id:
            reason = 'event_mismatch'
        elif not self._docked and not self._dock_pose_set:
            reason = 'dock_pose_unset'
        elif not self._docked and not self._localized:
            reason = 'localization_unknown'
        if reason:
            # 조용히 무시하면 관제가 로봇이 남아 있는 이유를 알 수 없으므로 사유를 보고한다.
            return [Ack(event_id, 'FAILED', reason)]
        accepted = self._ack('ACCEPTED', 'returning')
        if self._docked:
            return [accepted, self._ack('ARRIVED', 'docked')]
        self._retries_left = self._max_retries
        self._approved_at = now
        return [accepted] + self._start_return(now)

    def on_result(self, token, succeeded, now):
        """주행·도킹 결과를 처리한다. 취소됐거나 이전 동작의 결과는 무시한다."""
        if self.phase not in (Phase.RETURN, Phase.DOCK) or token != self._token:
            return []
        if not succeeded:
            return self._retry(now)
        if self.phase is Phase.RETURN:
            return [self._step(Phase.DOCK)]
        self.phase = Phase.READY
        return [self._ack('ARRIVED', 'docked')]

    def on_nav_rejected(self, token, now):
        """
        Nav2가 주행 목표를 받지 않았을 때의 처리.

        Nav2는 켜지는 도중(활성화 전)에 목표를 거절한다. 길이 막힌 것이 아니므로 재시도
        횟수를 쓰지 않고, 처음 기다리기 시작한 때부터 nav_wait_sec 안에서 다시 요청한다.
        """
        if self.phase is Phase.RETURN and token == self._token:
            self.phase = Phase.WAIT_NAV
            self._next_ask = now + NAV_RETRY_SEC
        return []

    def on_tick(self, now):
        """Nav2가 준비되면 출발시키고, 제한 시간 안에 도킹하지 못하면 관제에 알린다."""
        if self.phase in ACTIVE and now - self._approved_at >= self._timeout:
            # 위치만으로는 '가는 중'과 '못 가는 중'을 구분할 수 없어 시간으로 관제를 부른다.
            return self._abort('return_timeout')
        if self.phase is Phase.WAIT_NAV:
            if now - self._wait_started >= self._nav_wait:
                # 무한정 기다리면 관제가 잊은 뒤에 로봇이 갑자기 출발할 수 있어 승인을 폐기한다.
                self.phase = Phase.READY
                return [self._ack('FAILED', 'nav_unavailable')]
            if self._nav_ready and now >= self._next_ask:
                return [self._step(Phase.RETURN)]
        return []

    def on_safe_hold(self):
        """복귀를 취소한다. /cmd_vel=0.0 정지는 failsafe_monitor_node가 맡는다."""
        actions = self._abort('safe_hold')
        self.phase = Phase.SAFE_HOLD
        return actions

    def on_recover(self):
        """수동 복구. 자동으로 이어서 복귀하지 않고 관제의 새 종료 승인을 기다린다."""
        if self.phase is Phase.SAFE_HOLD:
            self.phase = Phase.READY
        return []

    def _start_return(self, now):
        """충전독 앞으로 출발한다. Nav2가 아직 연결되지 않았으면 승인을 유지한 채 기다린다."""
        self._wait_started = self._next_ask = now
        if self._nav_ready:
            return [self._step(Phase.RETURN)]
        self.phase = Phase.WAIT_NAV
        return []

    def _step(self, phase):
        self.phase = phase
        self._token += 1
        return Navigate(self._token) if phase is Phase.RETURN else Dock(self._token)

    def _retry(self, now):
        """도킹 실패도 충전독 앞 정렬부터 다시 하도록 주행 단계로 되돌린다."""
        if self._retries_left > 0:
            self._retries_left -= 1
            return self._start_return(now)
        detail = 'return_blocked' if self.phase is Phase.RETURN else 'dock_failed'
        self.phase = Phase.READY
        return [self._ack('FAILED', detail)]

    def _abort(self, detail):
        if self.phase not in ACTIVE:
            return []
        # 준비 대기 중에는 진행 중인 주행이 없으므로 취소할 것도 없다.
        cancel = [] if self.phase is Phase.WAIT_NAV else [Cancel(self._token)]
        self.phase = Phase.READY
        return cancel + [self._ack('FAILED', detail)]

    def _ack(self, status, detail):
        return Ack(self._event_id, status, detail)
