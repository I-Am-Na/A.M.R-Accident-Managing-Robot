"""
===============================================================================
[파일 역할]    R1 대피 유도·안전지대 이동·도착 후 인원 확인 판단 로직(evac_evade_core)의 단위 테스트
[소속 파트]    robot
[핵심 로직]    ROS 없이 이벤트와 시각을 직접 넣어 소리·보고·이동 신호를 검증
[입출력 계약]  - Input : 가짜 배치/확인/위험/도착/정지 이벤트
               - Output: pytest 결과
[의존성/참고]  SDD 3.1.1 FSM(WARN·EVAC), 시나리오 S-03·S-04·S-07
               팀 결정(2027-01-02): evade 시 대피 계속, 인원 확인은 안전지대 도착 후
===============================================================================
"""

import pytest

from amr_navigation.evac_evade_core import (
    Ack, Assessment, EvacEvadeCore, Move, Phase, Sound, SoundScheduler)

EVT = 'EVT-1'
START, STOP = Move(EVT, True), Move(EVT, False)
CHECK_SEC = 10.0  # 도착 후 인원 확인 제한 시간 (테스트용으로 명시)


def seen(at, count=2, unknown=False, safe=True, event=EVT):
    """at 시각에 촬영된 Vision 확인 결과를 만든다."""
    return Assessment(event, at, count, unknown, safe)


def deployed():
    """R1이 배치를 마친(WARN) 상태의 코어를 만든다."""
    core = EvacEvadeCore(CHECK_SEC)
    core.on_deployed(EVT)
    return core


def moving(count=2):
    """인원(count명)·경로가 확인되어 안전지대로 이동 중인 코어를 만든다."""
    core = deployed()
    assert core.on_assessment(seen(1.0, count=count), 1.1) == [START]
    return core


def arrived(count=2, at=20.0):
    """count명을 확인하고 이동한 뒤 at 시각에 안전지대 도착을 보고받은 코어를 만든다."""
    core = moving(count)
    assert core.on_move_result(EVT, True, None, at) == []
    return core


def acks(actions):
    return [(a.status, a.detail) for a in actions if isinstance(a, Ack)]


# --- WARN: 확인되면 유도음과 함께 바로 출발 ---

def test_stays_silent_and_still_until_confirmed():
    core = deployed()
    assert (core.phase, core.sound) == (Phase.WARN, Sound.NONE)
    assert core.on_tick(5.0) == []


def test_confirmation_starts_guide_tone_and_move_once():
    core = moving()
    assert core.sound is Sound.GUIDE
    assert core.on_assessment(seen(1.2), 1.3) == []


@pytest.mark.parametrize('bad', [
    seen(2.0, unknown=True), seen(2.0, count=None), seen(2.0, count=6), seen(2.0, safe=False)])
def test_unconfirmed_result_stops_and_silences_then_resumes(bad):
    core = moving()
    assert core.on_assessment(bad, 2.1) == [STOP]
    assert core.sound is Sound.NONE
    assert core.on_assessment(seen(3.0), 3.1) == [START]


def test_delayed_or_other_event_result_does_not_start():
    core = deployed()
    assert core.on_assessment(seen(1.0), 1.51) == []
    assert core.on_assessment(seen(2.0, event='EVT-OLD'), 2.1) == []
    assert core.sound is Sound.NONE


# --- EVAC: 사이렌으로 격상하고 대피 계속 ---

def test_evade_raises_siren_and_keeps_moving():
    core = moving()
    actions = core.on_evade(EVT)
    assert actions == [Ack(EVT, 'ACCEPTED', 'siren_on_evacuating')]
    assert (core.phase, core.sound) == (Phase.EVAC, Sound.SIREN)


@pytest.mark.parametrize('bad', [
    seen(10.2, unknown=True), seen(10.2, count=None), seen(10.2, safe=False), seen(9.0)])
def test_evac_never_stops_on_vision_while_moving(bad):
    # 전방 카메라는 뒤따르는 사람을 못 봐 '미확인'이 나와도 차로 근처에서 멈추지 않는다.
    core = moving()
    core.on_evade(EVT)
    assert core.on_assessment(bad, 10.3) == []
    assert core.on_tick(100.0) == []  # 1.5초 재확인 같은 시간 제한이 없다
    assert core.sound is Sound.SIREN


def test_evade_while_stopped_holds_until_confirmed():
    # WARN에서 미확인으로 멈춰 있었다면, 확인 없이 출발하지 않는다 (BRD 4.1 UNKNOWN 신규 주행 금지).
    core = deployed()
    assert acks(core.on_evade(EVT)) == [('ACCEPTED', 'siren_on_holding')]
    assert core.on_assessment(seen(10.0, unknown=True), 10.1) == []
    assert core.on_assessment(seen(10.5, safe=False), 10.6) == []
    assert core.on_assessment(seen(11.0), 11.1) == [START]
    assert core.sound is Sound.SIREN


def test_duplicate_evade_does_not_restart():
    core = moving()
    core.on_evade(EVT)
    assert core.on_evade(EVT) == []


@pytest.mark.parametrize('event', [EVT, 'EVT-OTHER'])
def test_evade_is_rejected_when_not_deployed_or_other_event(event):
    core = EvacEvadeCore(CHECK_SEC) if event == EVT else deployed()
    assert acks(core.on_evade(event)) == [('FAILED', 'not_deployed_for_event')]
    assert core.sound is Sound.NONE


# --- 안전지대 도착 후 인원 확인 ---

def test_all_present_reports_arrived_and_keeps_sound():
    core = arrived(count=3)
    # 도착 전에 찍힌 영상은 안전지대의 인원이 아니므로 쓰지 않는다.
    assert core.on_assessment(seen(19.9, count=3), 20.1) == []
    assert acks(core.on_assessment(seen(20.5, count=3), 20.6)) == [('ARRIVED', 'all_present')]
    # 경고는 관제 종료 승인까지 유지한다.
    assert core.sound is Sound.GUIDE
    assert core.on_tick(100.0) == []


def test_baseline_is_largest_confirmed_count_before_arrival():
    # 한 프레임에서 사람을 놓쳐 적게 센 값이 기준이 되면 안 된다.
    core = moving(count=2)
    core.on_assessment(seen(2.0, count=4), 2.1)
    core.on_assessment(seen(3.0, count=1), 3.1)
    core.on_move_result(EVT, True, None, 20.0)
    assert core.on_assessment(seen(20.5, count=3), 20.6) == []
    assert acks(core.on_assessment(seen(21.0, count=4), 21.1)) == [('ARRIVED', 'all_present')]


def test_fewer_people_waits_then_reports_missing():
    core = arrived(count=3)
    assert core.on_assessment(seen(20.5, count=2), 20.6) == []  # 아직 오는 중일 수 있어 기다린다
    assert core.on_tick(29.9) == []
    assert acks(core.on_tick(30.0)) == [('ARRIVED', 'person_missing')]


def test_no_reliable_count_after_arrival_reports_unknown():
    core = arrived(count=2)
    core.on_assessment(seen(20.5, unknown=True), 20.6)
    core.on_assessment(seen(21.0), 21.6)  # 0.5초 넘게 지연된 결과
    assert acks(core.on_tick(30.0)) == [('ARRIVED', 'person_unknown')]


def test_arrival_check_ignores_path_safety():
    # 도착 후에는 움직이지 않으므로 경로 안전 여부와 상관없이 인원만 본다.
    core = arrived(count=2)
    assert acks(core.on_assessment(seen(20.5, safe=False), 20.6)) == [('ARRIVED', 'all_present')]


def test_no_more_move_signals_after_arrival():
    core = arrived(count=2)
    core.on_assessment(seen(20.5), 20.6)
    assert core.on_assessment(seen(21.0, safe=False), 21.1) == []
    assert core.on_assessment(seen(22.0), 22.1) == []


def test_evade_after_arrival_raises_siren_only():
    core = arrived(count=2)
    assert acks(core.on_evade(EVT)) == [('ACCEPTED', 'siren_on_arrived')]
    assert core.sound is Sound.SIREN
    assert acks(core.on_assessment(seen(20.5), 20.6)) == [('ARRIVED', 'all_present')]


def test_move_failure_reports_failed_and_does_not_restart():
    core = moving()
    core.on_evade(EVT)
    assert acks(core.on_move_result(EVT, False, 'evac_path_blocked', 15.0)) == [
        ('FAILED', 'evac_path_blocked')]
    # 관제가 모르는 사이 다시 움직이지 않는다.
    assert core.on_assessment(seen(16.0), 16.1) == []
    assert core.sound is Sound.SIREN


def test_move_result_ignored_when_not_moving_or_other_event():
    core = moving()
    assert core.on_move_result('EVT-OTHER', True, None, 5.0) == []
    core.on_assessment(seen(2.0, safe=False), 2.1)  # STOP을 보냄
    # 우리가 STOP해서 생긴 취소 결과는 대피 실패가 아니다.
    assert core.on_move_result(EVT, False, 'canceled', 2.5) == []
    assert core.on_assessment(seen(3.0), 3.1) == [START]


# --- 종료 · SAFE_HOLD ---

def test_return_dock_silences_without_disturbing_return_drive():
    core = moving()
    core.on_evade(EVT)
    core.on_return_dock('EVT-OTHER')
    assert core.sound is Sound.SIREN
    # STOP을 보내면 return_dock_node가 시작한 복귀 주행을 멈출 수 있어 보내지 않는다.
    assert core.on_return_dock(EVT) == []
    assert (core.phase, core.sound) == (Phase.STANDBY, Sound.NONE)


def test_safe_hold_stops_and_blocks_until_recover_and_redeploy():
    core = moving()
    core.on_evade(EVT)
    actions = core.on_safe_hold()
    assert actions[0] == STOP
    assert acks(actions) == [('FAILED', 'safe_hold')]
    assert core.sound is Sound.NONE
    core.on_deployed(EVT)
    assert acks(core.on_evade(EVT)) == [('FAILED', 'safe_hold')]
    core.on_recover()
    assert core.phase is Phase.STANDBY
    core.on_deployed(EVT)
    assert core.phase is Phase.WARN


def test_safe_hold_after_arrival_report_sends_nothing():
    core = arrived(count=2)
    core.on_evade(EVT)
    core.on_assessment(seen(20.5), 20.6)
    assert core.on_safe_hold() == []


def test_repeated_deploy_report_does_not_reset_evac():
    core = moving()
    core.on_evade(EVT)
    core.on_deployed(EVT)
    assert core.phase is Phase.EVAC


# --- 소리 반복 간격 ---

def test_sound_changes_immediately_and_repeats_on_interval():
    scheduler = SoundScheduler({Sound.GUIDE: 2.5, Sound.SIREN: 1.0})
    assert scheduler.due(Sound.GUIDE, 0.0)
    assert not scheduler.due(Sound.GUIDE, 2.4)
    assert scheduler.due(Sound.GUIDE, 2.5)
    assert scheduler.due(Sound.SIREN, 2.6)
    assert not scheduler.due(Sound.NONE, 5.0)
    assert scheduler.due(Sound.SIREN, 5.1)
