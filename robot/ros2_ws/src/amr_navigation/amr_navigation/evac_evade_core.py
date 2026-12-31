"""
===============================================================================
[파일 역할]    R1 안전지대 동행 유도(WARN)와 긴급 사이렌 격상(EVAC) 판단 로직
[소속 파트]    robot
[핵심 로직]    1) 배치 후 인원·경로 확인 시 유도음 + 이동 시작 -> 2) evade 수신 즉시
               사이렌 -> 3) 1.5초 내 재확인 -> 4) 성공 시 이동 유지, 실패 시 정지
[입출력 계약]  - Input : 배치 완료, Vision 확인 결과, evade/return_dock/safe_hold
               - Output: 울릴 소리(sound), Ack/Move 동작 목록 (주행은 하지 않음)
[의존성/참고]  ROS 미의존(단위 테스트용). SDD 3.1.1 FSM, 계약서 1.3·3.1
               ※ WARN에서 바로 이동하는 것은 팀 결정 사항으로 문서 반영이 필요함
===============================================================================
"""

from dataclasses import dataclass
from enum import Enum
from typing import Optional

# 계약서 1.3: 0.5초를 넘게 지연된 정보는 UNKNOWN으로 취급한다.
MAX_ASSESSMENT_DELAY_SEC = 0.5
# 계약서 3.1: evade_command 수신 후 잔여 인원 재확인 제한 시간.
RECHECK_LIMIT_SEC = 1.5
# SR-F10: 확인 가능한 인원 범위. 벗어나면 신뢰할 수 없는 값으로 본다.
MAX_PERSON_COUNT = 5


class Phase(Enum):
    """이 기능의 내부 단계. WARN/EVAC/SAFE_HOLD는 계약서 FSM 문자열과 같다."""

    STANDBY = 'STANDBY'  # 배치 전 또는 종료 후 (계약 상태가 아니며 외부로 보내지 않음)
    WARN = 'WARN'
    EVAC = 'EVAC'
    SAFE_HOLD = 'SAFE_HOLD'


class Sound(Enum):
    """현재 반복해야 하는 부저 패턴."""
    
    NONE = 'none'
    GUIDE = 'guide'
    SIREN = 'siren'


@dataclass(frozen=True)
class Assessment:
    """Vision의 인원·경로 확인 결과. stamp는 판단에 쓴 영상의 촬영 시각(초)이다."""

    event_id: str
    stamp: float
    person_count: Optional[int]
    is_unknown: bool
    evac_path_safe: bool


@dataclass(frozen=True)
class Ack:
    """PC 3에 보낼 mission_ack(EVADE)."""

    event_id: str
    status: str
    detail: str


@dataclass(frozen=True)
class Move:
    """주행 노드에 보낼 안전지대 이동 신호. start가 False면 정지 요청이다."""

    event_id: str
    start: bool


class EvacEvadeCore:
    """이벤트를 받아 상태를 바꾸고, 노드가 실행할 동작 목록을 돌려주는 상태 머신."""

    def __init__(self):
        """배치 전 대기 상태로 시작한다."""
        self._clear(Phase.STANDBY)

    def _clear(self, phase):
        """사건 정보를 비우고 단계를 바꾼다."""
        self.phase = phase
        self.sound = Sound.NONE
        self.event_id = None
        self._evade_at = None        # evade_command 수신 시각
        self._rechecking = False     # 1.5초 재확인 진행 여부
        self._recheck_problem = 'recheck_timeout'
        self._moving = False         # 마지막으로 보낸 신호가 이동 시작인지 여부

    def on_deployed(self, event_id):
        """R1 전방 배치 완료. 대기 중일 때만 WARN으로 들어가 중복 보고로 초기화되지 않게 한다."""
        if self.phase is Phase.STANDBY:
            self._clear(Phase.WARN)
            self.event_id = event_id
        return []

    def on_assessment(self, result, now):
        """Vision 결과를 반영한다. WARN은 유도음과 출발/정지, EVAC은 재확인 성공을 정한다."""
        if self.phase not in (Phase.WARN, Phase.EVAC) or result.event_id != self.event_id:
            return []
        problem = self._problem(result, now)
        if self.phase is Phase.WARN:
            # 확인되지 않은 방향의 대피 안내와 주행은 금지(BRD 4.1)이므로 소리와 이동을 함께 멈춘다.
            self.sound = Sound.NONE if problem else Sound.GUIDE
            if self._moving == (problem is None):
                return []  # 상태가 그대로면 같은 신호를 반복하지 않는다.
            return [self._move(problem is None)]
        expired = self.on_tick(now)
        if expired:
            return expired
        # evade 이전에 촬영한 결과는 '재확인'이 아니므로 쓰지 않는다.
        if not self._rechecking or result.stamp < self._evade_at:
            return []
        if problem:
            # 한 프레임의 실패로 포기하지 않고 제한 시간까지 다음 결과를 기다린다.
            self._recheck_problem = problem
            return []
        self._rechecking = False
        # 이미 이동 중이어도 다시 보내, 주행 노드가 EVADE 도착/실패를 보고할 기준으로 삼게 한다.
        return [self._move(True)]

    @staticmethod
    def _problem(result, now):
        """결과를 믿을 수 없거나 위험하면 사유를, 정상이면 None을 돌려준다."""
        count = result.person_count
        if result.is_unknown or count is None or not 0 <= count <= MAX_PERSON_COUNT:
            return 'person_unknown'
        if now - result.stamp > MAX_ASSESSMENT_DELAY_SEC:
            return 'assessment_delayed'
        if not result.evac_path_safe:
            return 'evac_path_unsafe'
        return None

    def on_evade(self, event_id, now):
        """
        후방 위험 접근 신호를 처리한다.

        사람에게 알리는 것이 먼저이므로 재확인을 기다리지 않고 사이렌부터 격상한다.
        """
        if self.phase is Phase.SAFE_HOLD:
            return [Ack(event_id, 'FAILED', 'safe_hold')]
        if self.phase is Phase.STANDBY or event_id != self.event_id:
            return [Ack(event_id, 'FAILED', 'not_deployed_for_event')]
        if self.phase is Phase.EVAC:
            return []  # 같은 사건의 반복 신호. 진행 중인 이동과 사이렌을 유지한다.
        self.phase = Phase.EVAC
        self.sound = Sound.SIREN
        self._evade_at = now
        self._rechecking = True
        return [self._ack('ACCEPTED', 'siren_on_rechecking')]

    def on_tick(self, now):
        """재확인 1.5초 초과를 검사한다. 주기적으로 호출해야 한다."""
        if self._rechecking and now - self._evade_at >= RECHECK_LIMIT_SEC:
            self._rechecking = False
            return [self._move(False), self._ack('FAILED', self._recheck_problem)]
        return []

    def on_return_dock(self, event_id):
        """
        관제 종료 승인. 소리만 끝낸다.

        복귀 주행은 주행 노드가 맡으며, 여기서 정지 신호를 보내면 그 주행을 멈출 수 있다.
        """
        if self.phase in (Phase.WARN, Phase.EVAC) and event_id == self.event_id:
            self._clear(Phase.STANDBY)
        return []

    def on_safe_hold(self):
        """
        이동 정지를 요청하고 소리를 멈춘다.

        /cmd_vel=0.0 정지와 장애 경고음은 failsafe_monitor_node 책임이라 여기서 내지 않는다.
        """
        actions = [self._move(False)] if self._moving else []
        if self._rechecking:
            actions.append(self._ack('FAILED', 'safe_hold'))
        self._clear(Phase.SAFE_HOLD)
        return actions

    def on_recover(self):
        """SAFE_HOLD 수동 복구. 이전 이동은 재개하지 않고 새 배치 완료를 기다린다."""
        if self.phase is Phase.SAFE_HOLD:
            self._clear(Phase.STANDBY)
        return []

    def _move(self, start):
        self._moving = start
        return Move(self.event_id, start)

    def _ack(self, status, detail):
        return Ack(self.event_id, status, detail)


class SoundScheduler:
    """소리가 바뀌면 즉시, 같은 소리는 정해진 간격마다 재생하도록 시점을 정한다."""

    def __init__(self, intervals):
        """:param intervals: {Sound: 반복 간격(초)}."""
        self._intervals = intervals
        self._last = Sound.NONE
        self._next_at = 0.0

    def due(self, sound, now):
        """지금 sound를 재생해야 하면 True."""
        changed = sound is not self._last
        self._last = sound
        if sound is Sound.NONE or not (changed or now >= self._next_at):
            return False
        self._next_at = now + self._intervals[sound]
        return True
