"""
===============================================================================
[파일 역할]    R1 안전지대 동행 유도(WARN)·긴급 사이렌 격상(EVAC)·도착 후 인원 확인 판단 로직
[소속 파트]    robot
[핵심 로직]    1) 배치 후 인원·경로 확인 시 유도음 + 이동 시작 -> 2) evade 수신 즉시
               사이렌으로 격상하고 대피 이동은 계속 -> 3) 안전지대 도착 후 인원 확인
               -> 4) 처음 확인한 인원과 비교해 EVADE ARRIVED(detail)로 보고
[입출력 계약]  - Input : 배치 완료, Vision 확인 결과, evade/return_dock/safe_hold, 주행 결과(도착·실패)
               - Output: 울릴 소리(sound), Ack/Move 동작 목록 (주행은 하지 않음)
[의존성/참고]  ROS 미의존(단위 테스트용). SDD 3.1.1 FSM, 계약서 1.3·3.1
               ※ 팀 결정(2027-01-02): evade 시 1.5초 재확인·정지 대신 대피 계속, 인원 확인은 도착 후.
                 SRD SR-F10~F12·SDD 104행의 "≤1.5s 재확인, 실패 시 정지"와 달라 문서 개정 필요
[읽는 순서]    on_deployed -> on_assessment(WARN) -> on_evade -> on_move_result
               -> on_assessment(도착 후 확인)/on_tick -> on_return_dock/on_safe_hold
===============================================================================
"""

# -----------------------------------------------------------------------------
# [설계 개요] 이 파일은 "판단"만 한다. ROS 통신·부저·시간 측정은 evac_evade_node가 한다.
#
#   evac_evade_node (ROS 콜백)               EvacEvadeCore (이 파일)
#   ─────────────────────────               ──────────────────────────────
#   /amr/mission_ack(ARRIVED)      ───────▶  on_deployed(event_id)
#   evac_assessment JSON           ───────▶  on_assessment(Assessment, now)
#   ws_command: evade_command      ───────▶  on_evade(event_id)
#   /amr/evac_move_result          ───────▶  on_move_result(event_id, arrived, detail, now)
#   0.05초 타이머                  ───────▶  on_tick(now)
#   ws_command: return_dock        ───────▶  on_return_dock(event_id)
#   ws_command: safe_hold          ───────▶  on_safe_hold()
#   ws_command: recover_safe_hold  ───────▶  on_recover()
#
#   모든 on_* 함수는 "노드가 실행할 동작 목록"(Ack / Move)을 돌려준다.
#   소리는 동작 목록이 아니라 self.sound 상태로 노출하고, 노드가 SoundScheduler로 반복 재생한다.
#
# [상태 전이 요약]
#   STANDBY --on_deployed--> WARN --on_evade--> EVAC
#   (WARN·EVAC 공통) 이동 중 --도착 보고--> 인원 확인 --확인 완료·시간 초과--> EVADE ARRIVED 보고
#   WARN/EVAC --on_return_dock(같은 사건)--> STANDBY
#   (모든 단계) --on_safe_hold--> SAFE_HOLD --on_recover--> STANDBY (새 배치 완료 필요)
#
# [왜 evade 때 멈추지 않고 확인하지도 않나]
#   R1 카메라는 전방만 보므로 뒤따르는 사람을 보려면 180° 회전이 필요하다. 실기 설정(회전 0.8 rad/s,
#   명령 지연 0.5~0.6s)으로 약 6초가 걸리는데, evade는 차량 도착 2.5~5초 전에 온다. 차로 근처에서
#   멈춰 회전하면 따라오던 사람도 멈추므로, 사이렌으로 알리며 안전지대까지 이끄는 것을 우선한다.
#   인원 확인은 시간 압박이 없는 안전지대 도착 후에 한다.
#
# 시간(now, stamp)은 모두 epoch 초(float)다. 노드가 time.time()을 넘기므로
# Vision 메시지의 timestamp와 같은 벽시계 기준이어야 지연 판정이 맞다.
# -----------------------------------------------------------------------------

from dataclasses import dataclass
from enum import Enum
from typing import Optional

# 계약서 1.3: 0.5초를 넘게 지연된 정보는 UNKNOWN으로 취급한다.
# -> 오래된 영상으로 "사람 없음/경로 안전"을 믿고 움직이면 위험하므로 미확인으로 본다.
MAX_ASSESSMENT_DELAY_SEC = 0.5
# SR-F10: 확인 가능한 인원 범위. 벗어나면 신뢰할 수 없는 값으로 본다.
# ※ 6명 이상인 현장에서 유도를 시작하지 못하는 문제가 있어 팀 결정 대기 중 (쟁점 4)
MAX_PERSON_COUNT = 5
# 도착 후 인원 확인을 기다리는 기본 시간(초). 뒤따르는 사람이 안전지대에 닿을 시간을 준다.
# 문서에 기준이 없는 임시값이며 노드 파라미터 arrival_check_sec로 바꿀 수 있다 (팀 합의 필요).
DEFAULT_ARRIVAL_CHECK_SEC = 10.0


class Phase(Enum):
    """
    이 기능의 내부 단계. WARN/EVAC/SAFE_HOLD는 계약서 FSM 문자열과 같다.

    STANDBY는 이 모듈 내부 전용이며 PC 3로 보내지 않는다.
    도착 후 인원 확인은 별도 단계가 아니라 WARN/EVAC 안의 진행 상태(_checking)로 다룬다.
    계약서 FSM에 그런 상태가 없고, 사이렌 여부(WARN/EVAC)는 도착 후에도 유지되어야 하기 때문이다.
    """

    STANDBY = 'STANDBY'  # 배치 전 또는 종료 후 (계약 상태가 아니며 외부로 보내지 않음)
    WARN = 'WARN'        # 배치 완료 ~ evade 수신 전: 유도음 + 안전지대 동행
    EVAC = 'EVAC'        # evade 수신 후: 사이렌 + 대피 이동 계속
    SAFE_HOLD = 'SAFE_HOLD'  # 관제 정지: 소리·이동 중단, recover 전까지 어떤 입력도 무시


class Sound(Enum):
    """현재 반복해야 하는 부저 패턴. 실제 음(주파수·길이)은 evac_evade_node.NOTES에 있다."""

    NONE = 'none'    # 무음 (미확인·위험 시, 종료·정지 후)
    GUIDE = 'guide'  # 유도 알림음: 인원·경로가 확인된 WARN에서만
    SIREN = 'siren'  # 긴급 사이렌: EVAC 진입부터 종료 승인까지 유지


@dataclass(frozen=True)
class Assessment:
    """
    Vision의 인원·경로 확인 결과 (evac_evade_node.parse_assessment가 JSON에서 만든다).

    :ivar event_id: 어느 사건에 대한 판단인지. 현재 사건과 다르면 무시된다.
    :ivar stamp: 판단에 쓴 영상의 촬영 시각(epoch 초). 지연 판정과 '도착 후 촬영' 판정 기준.
    :ivar person_count: 인원 수. 정수가 아니면 None (=미확인).
    :ivar is_unknown: Vision 스스로 판단 불가라고 한 경우 True. 필드 누락 시에도 True.
    :ivar evac_path_safe: 안전지대 이동 경로가 안전하다고 명시된 경우에만 True.
    """

    event_id: str
    stamp: float
    person_count: Optional[int]
    is_unknown: bool
    evac_path_safe: bool


@dataclass(frozen=True)
class Ack:
    """
    PC 3에 보낼 mission_ack(EVADE)의 내용. 노드가 계약서 JSON 형식으로 바꿔 발행한다.

    :ivar status: 'ACCEPTED' | 'ARRIVED' | 'FAILED'
    :ivar detail: 사유 코드.
        ACCEPTED: siren_on_evacuating(이동 중) · siren_on_holding(정지 중) · siren_on_arrived(도착 후)
        ARRIVED : all_present(처음 인원 이상 확인) · person_missing(부족) · person_unknown(확인 불가)
        FAILED  : not_deployed_for_event · safe_hold · 주행 노드가 보낸 실패 사유
    """

    event_id: str
    status: str
    detail: str


@dataclass(frozen=True)
class Move:
    """
    주행 노드에 보낼 안전지대 이동 신호. 노드가 /amr/evac_move(START|STOP)로 발행한다.

    :ivar start: True면 안전지대로 이동 시작, False면 정지(주행 취소) 요청.
    """

    event_id: str
    start: bool


class EvacEvadeCore:
    """
    이벤트를 받아 상태를 바꾸고, 노드가 실행할 동작 목록을 돌려주는 상태 머신.

    - 입력: on_* 메서드 호출 (노드의 ROS 콜백이 호출)
    - 출력: 반환 리스트의 Ack/Move, 그리고 self.sound (노드가 읽어 재생)
    - 예외: 던지지 않는다. 조건에 맞지 않는 입력은 빈 리스트 또는 FAILED Ack로 처리한다.
    - 스레드: 단일 실행기(rclpy.spin)에서만 호출된다고 가정하며 잠금이 없다.
    """

    def __init__(self, arrival_check_sec=DEFAULT_ARRIVAL_CHECK_SEC):
        """
        배치 전 대기 상태로 시작한다.

        :param arrival_check_sec: 안전지대 도착 후 인원 확인을 기다리는 최대 시간(초).
        """
        self._arrival_check_sec = arrival_check_sec
        self._clear(Phase.STANDBY)

    def _clear(self, phase):
        """
        사건 정보를 비우고 단계를 바꾼다.

        새 사건 시작(on_deployed), 종료(on_return_dock), 정지(on_safe_hold), 복구(on_recover)에서
        공통으로 쓴다. 이전 사건의 이동·인원 정보가 새 사건으로 새지 않게 모두 초기화한다.
        """
        self.phase = phase
        self.sound = Sound.NONE
        self.event_id = None
        self._moving = False         # 마지막으로 보낸 신호가 이동 시작인지 여부 (중복 신호 방지용)
        self._baseline = None        # 이동 전·중에 확인된 인원의 최댓값 (도착 후 비교 기준)
        self._arrived_at = None      # 안전지대 도착 보고를 받은 시각
        self._checking = False       # 도착 후 인원 확인 진행 여부
        self._best_count = None      # 도착 후 확인된 인원의 최댓값
        self._finished = False       # 도착 확인 보고 또는 주행 실패로 대피 이동이 끝났는지 여부

    # =========================================================================
    # 1) 시작: 배치 완료
    # =========================================================================
    def on_deployed(self, event_id):
        """
        R1 전방 배치 완료. 대기 중일 때만 WARN으로 들어가 중복 보고로 초기화되지 않게 한다.

        호출 경로: evac_evade_node._on_mission_ack (mission_ack DISPATCH_EMERGENCY/ARRIVED)
        :param event_id: 배치가 완료된 사건 ID. 이후 모든 입력은 이 ID와 비교된다.
        :return: 항상 [] (배치 직후에는 Vision 확인 전이므로 소리·이동을 시작하지 않는다)
        """
        # WARN/EVAC 중에 같은 보고가 다시 와도 사이렌·이동 상태를 지우지 않는다.
        # SAFE_HOLD 중이면 recover 전까지 시작하지 않는다.
        if self.phase is Phase.STANDBY:
            self._clear(Phase.WARN)
            self.event_id = event_id
        return []

    # =========================================================================
    # 2) Vision 결과: 이동 전·중에는 출발/정지, 도착 후에는 인원 확인
    # =========================================================================
    def on_assessment(self, result, now):
        """
        Vision 결과를 반영한다.

        - 도착 후: 인원 확인에만 쓴다 (_check_arrival).
        - WARN 이동 전·중: 확인되면 유도음 + START, 미확인·위험이면 무음 + STOP.
        - EVAC 이동 전·중: 정지 중일 때 확인되면 START만 한다. 이동 중에는 멈추지 않는다.

        호출 경로: evac_evade_node._on_assessment (/robot1/vision/evac_assessment)
        :param result: Assessment
        :param now: 현재 시각(epoch 초). 지연 판정에 쓴다.
        :return: [Move] 또는 [Ack(ARRIVED)] 또는 []
        """
        # 대기·정지 중이거나 다른 사건에 대한 결과는 무시한다.
        if self.phase not in (Phase.WARN, Phase.EVAC) or result.event_id != self.event_id:
            return []
        if self._checking:
            return self._check_arrival(result, now)
        # 도착 확인이 끝났거나 주행이 실패한 뒤에는 이동 신호를 다시 보내지 않는다.
        # (자동 재출발은 관제가 모르는 사이 로봇이 움직이는 것이므로 하지 않는다)
        if self._finished:
            return []
        problem = self._problem(result, now)  # None이면 정상, 아니면 사유 문자열
        if problem is None:
            # 도착 후 비교 기준: 확인된 인원 중 최댓값.
            # 한 프레임에서 사람을 놓쳐 적게 센 값이 기준이 되지 않게 한다.
            # 많이 센 오인식은 도착 후 "부족"으로 보고되는 안전한 쪽 오류다.
            self._baseline = max(self._baseline or 0, result.person_count)

        # --- WARN: 결과가 올 때마다 유도음·이동을 켜거나 끈다 -------------------------
        if self.phase is Phase.WARN:
            # 확인되지 않은 방향의 대피 안내와 주행은 금지(BRD 4.1)이므로 소리와 이동을 함께 멈춘다.
            self.sound = Sound.NONE if problem else Sound.GUIDE
            # _moving과 "지금 움직여야 하는가"가 같으면 이미 그 신호를 보냈다는 뜻이다.
            if self._moving == (problem is None):
                return []  # 상태가 그대로면 같은 신호를 반복하지 않는다.
            return [self._move(problem is None)]

        # --- EVAC: 대피 계속 -------------------------------------------------
        # 이동 중이면 결과와 상관없이 계속 간다. 전방 카메라는 뒤따르는 사람을 못 봐 대개
        # '미확인'이 나오는데, 그때마다 차로 근처에서 멈추면 사람과 로봇 모두 위험해진다.
        # ※ 팀 결정 대기(쟁점 5·9): 경로 위험이 명시되면 멈출지 여부
        # 정지 중이었다면(WARN에서 미확인·위험으로 멈춤) 확인된 결과가 올 때만 출발한다.
        # 확인 없이 출발하는 것은 BRD 4.1의 'UNKNOWN 상태 신규 주행'에 해당하기 때문이다.
        if not self._moving and problem is None:
            return [self._move(True)]
        return []

    @staticmethod
    def _problem(result, now):
        """
        결과를 믿을 수 없거나 위험하면 사유를, 정상이면 None을 돌려준다.

        검사 순서가 곧 보고 우선순위다: 인원 미확인 > 지연 > 경로 위험.
        """
        problem = EvacEvadeCore._count_problem(result, now)
        if problem:
            return problem
        if not result.evac_path_safe:
            return 'evac_path_unsafe'
        return None

    @staticmethod
    def _count_problem(result, now):
        """인원 값을 믿을 수 있는지만 본다. 도착 후 확인은 경로 안전과 무관하므로 이것만 쓴다."""
        count = result.person_count
        # 인원 값이 없거나 범위(0~5명) 밖이면 Vision 결과 자체를 믿을 수 없다.
        if result.is_unknown or count is None or not 0 <= count <= MAX_PERSON_COUNT:
            return 'person_unknown'
        # 촬영 후 0.5초가 지난 정보는 현장과 다를 수 있다(계약서 1.3).
        if now - result.stamp > MAX_ASSESSMENT_DELAY_SEC:
            return 'assessment_delayed'
        return None

    # =========================================================================
    # 3) 후방 위험: evade_command
    # =========================================================================
    def on_evade(self, event_id):
        """
        후방 위험 접근 신호를 처리한다: 사이렌으로 격상하고 대피 이동 상태는 그대로 둔다.

        사람에게 알리는 것이 먼저이므로 어떤 확인도 기다리지 않고 바로 사이렌을 켠다.
        Move를 돌려주지 않으므로 이동 중이면 계속 이동, 정지 중이면 정지 유지다.

        호출 경로: evac_evade_node._on_command (ws_command type=evade_command)
                   원래 출처: R2 evade_signal -> PC 3 중계 -> R1 (계약서 3.1, 선중계 ≤ 0.5s)
        :param event_id: 명령에 담긴 사건 ID
        :return: [Ack(ACCEPTED, 현재 이동 상태)] 또는 [Ack(FAILED)] 또는 [] (중복)
        """
        # 관제 정지 중에는 사이렌도 켜지 않는다. 관제가 사유를 알 수 있게 FAILED를 보고한다.
        if self.phase is Phase.SAFE_HOLD:
            return [Ack(event_id, 'FAILED', 'safe_hold')]
        # 배치 전이거나 다른 사건의 명령은 이 로봇이 대응 중인 현장이 아니다.
        # (self.event_id가 아니라 받은 event_id로 보고해야 관제가 어느 명령의 실패인지 안다.)
        if self.phase is Phase.STANDBY or event_id != self.event_id:
            return [Ack(event_id, 'FAILED', 'not_deployed_for_event')]
        if self.phase is Phase.EVAC:
            return []  # 같은 사건의 반복 신호. 진행 중인 이동과 사이렌을 유지한다.
        self.phase = Phase.EVAC
        self.sound = Sound.SIREN
        # 관제가 로봇이 지금 대피 중인지, 멈춰 있는지, 이미 도착했는지 알 수 있게 detail로 알린다.
        if self._arrived_at is not None:
            detail = 'siren_on_arrived'
        elif self._moving:
            detail = 'siren_on_evacuating'
        else:
            detail = 'siren_on_holding'
        return [self._ack('ACCEPTED', detail)]

    # =========================================================================
    # 4) 주행 결과: 안전지대 도착 또는 실패
    # =========================================================================
    def on_move_result(self, event_id, arrived, detail, now):
        """
        주행 노드의 안전지대 이동 결과를 처리한다.

        도착이면 인원 확인을 시작하고, 실패면 관제에 FAILED를 보고한다.
        주행 노드는 도착 지점에서 뒤따라온 사람 쪽을 보도록 회전을 마친 뒤 도착을 보고해야 한다.

        호출 경로: evac_evade_node._on_move_result (/amr/evac_move_result)
        :param arrived: True면 도착, False면 실패
        :param detail: 실패 사유 (주행 노드가 정함). 도착이면 무시
        :param now: 보고 수신 시각. 이 시각 이후 촬영된 결과만 도착 후 확인에 쓴다.
        :return: [] (도착) 또는 [Ack(FAILED, detail)] (실패)
        """
        # 이동 중이 아닐 때 온 결과는 무시한다. 우리가 STOP을 보내 주행 노드가 취소한 경우
        # 그 취소 결과가 '실패'로 와도 대피가 끝난 것이 아니기 때문이다 (WARN에서 다시 출발 가능).
        if (self.phase not in (Phase.WARN, Phase.EVAC) or event_id != self.event_id
                or not self._moving):
            return []
        self._moving = False  # 주행 노드가 스스로 멈췄으므로 STOP을 따로 보낼 필요가 없다.
        if not arrived:
            self._finished = True
            return [self._ack('FAILED', detail or 'evac_move_failed')]
        self._arrived_at = now
        self._checking = True
        return []

    def _check_arrival(self, result, now):
        """
        도착 후 인원 확인. 처음 확인한 인원 이상이 보이면 바로 ARRIVED(all_present)를 보고한다.

        인원이 적게 보이면 뒤따르는 사람이 아직 오는 중일 수 있어 제한 시간까지 기다린다.
        """
        # 도착 전에 촬영한 영상은 안전지대의 인원이 아니다.
        if result.stamp < self._arrived_at or self._count_problem(result, now):
            return []
        self._best_count = max(self._best_count or 0, result.person_count)
        if self._best_count >= (self._baseline or 0):
            return self._finish_check('all_present')
        return []

    def on_tick(self, now):
        """
        도착 후 인원 확인의 제한 시간을 검사한다. 주기적으로 호출해야 한다.

        호출 경로: evac_evade_node._on_timer (0.05초 주기)
        :return: 시간 초과 시 [Ack(ARRIVED, person_missing | person_unknown)], 아니면 []
        """
        if self._checking and now - self._arrived_at >= self._arrival_check_sec:
            # 한 번이라도 믿을 수 있는 인원을 셌으면 '부족', 못 셌으면 '확인 불가'로 구분한다.
            return self._finish_check(
                'person_unknown' if self._best_count is None else 'person_missing')
        return []

    def _finish_check(self, detail):
        """인원 확인을 끝내고 ARRIVED를 보고한다. 소리는 관제 종료 승인까지 유지한다(계약서 2장)."""
        self._checking = False
        self._finished = True
        return [self._ack('ARRIVED', detail)]

    # =========================================================================
    # 5) 종료·정지·복구 (관제 명령)
    # =========================================================================
    def on_return_dock(self, event_id):
        """
        관제 종료 승인. 소리만 끝낸다.

        복귀 주행은 return_dock_node가 맡으며, 여기서 정지 신호를 보내면 그 주행을 멈출 수 있다.
        그래서 Move를 돌려주지 않는다.

        호출 경로: evac_evade_node._on_command (ws_command type=return_dock)
        :return: 항상 []
        """
        # 다른 사건의 승인으로 현재 현장의 경고가 꺼지면 안 되므로 사건 ID가 같을 때만 끝낸다.
        # ※ return_dock_node가 복귀를 거절해도(위치 모름 등) 소리는 여기서 꺼진다.
        if self.phase in (Phase.WARN, Phase.EVAC) and event_id == self.event_id:
            self._clear(Phase.STANDBY)
        return []

    def on_safe_hold(self):
        """
        이동 정지를 요청하고 소리를 멈춘다.

        /cmd_vel=0.0 정지와 장애 경고음은 failsafe_monitor_node 책임이라 여기서 내지 않는다.

        호출 경로: evac_evade_node._on_command (ws_command type=safe_hold)
        :return: [Move(False)]? + [Ack(FAILED, safe_hold)]? (해당하는 것만)
        """
        # 이동 신호를 보낸 적이 있을 때만 STOP을 보낸다 (주행 노드에 불필요한 취소 방지).
        actions = [self._move(False)] if self._moving else []
        # 위험 차량 대응(EVAC) 중 대피가 끝나기 전에 멈췄으면 관제에 실패로 알린다.
        if self.phase is Phase.EVAC and not self._finished:
            actions.append(self._ack('FAILED', 'safe_hold'))
        # _clear 전에 Move/Ack를 만들어야 event_id가 남아 있다.
        self._clear(Phase.SAFE_HOLD)
        return actions

    def on_recover(self):
        """
        SAFE_HOLD 수동 복구. 이전 이동은 재개하지 않고 새 배치 완료를 기다린다.

        호출 경로: evac_evade_node._on_command (ws_command type=recover_safe_hold)
        :return: 항상 []
        """
        if self.phase is Phase.SAFE_HOLD:
            self._clear(Phase.STANDBY)
        return []

    # =========================================================================
    # 동작 생성 도우미
    # =========================================================================
    def _move(self, start):
        """Move를 만들고 마지막으로 보낸 신호(_moving)를 기록한다. 중복 신호 판정에 쓴다."""
        self._moving = start
        return Move(self.event_id, start)

    def _ack(self, status, detail):
        """현재 사건 ID로 Ack를 만든다."""
        return Ack(self.event_id, status, detail)


class SoundScheduler:
    """
    소리가 바뀌면 즉시, 같은 소리는 정해진 간격마다 재생하도록 시점을 정한다.

    Create 3 부저는 한 번 재생하면 끝나므로 노드가 반복해서 발행해야 한다.
    계약서 2장: /cmd_audio 반복 간격 3.0초 이내 -> 유도음 2.5초, 사이렌 1.2초(패턴 길이).
    """

    def __init__(self, intervals):
        """:param intervals: {Sound: 반복 간격(초)}. NONE은 넣지 않는다."""
        self._intervals = intervals
        self._last = Sound.NONE  # 직전 호출 때의 소리
        self._next_at = 0.0      # 같은 소리를 다시 울릴 시각

    def due(self, sound, now):
        """
        지금 sound를 재생해야 하면 True.

        - 소리가 바뀌었으면(예: GUIDE -> SIREN) 간격과 상관없이 즉시 True
        - 같은 소리면 간격이 지났을 때만 True
        - NONE이면 항상 False (무음은 발행하지 않음; 남은 음은 짧아서 곧 끝난다)
        """
        changed = sound is not self._last
        self._last = sound
        if sound is Sound.NONE or not (changed or now >= self._next_at):
            return False
        self._next_at = now + self._intervals[sound]
        return True
