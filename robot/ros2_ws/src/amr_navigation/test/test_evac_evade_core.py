"""
===============================================================================
[파일 역할]    R1 대피 유도·안전지대 이동 판단 로직(evac_evade_core)의 단위 테스트
[소속 파트]    robot
[핵심 로직]    ROS 없이 이벤트와 시각을 직접 넣어 소리·보고·이동 신호를 검증
[입출력 계약]  - Input : 가짜 배치/확인/위험/정지 이벤트
               - Output: pytest 결과
[의존성/참고]  SDD 3.1.1 FSM(WARN·EVAC), 시나리오 S-03·S-04·S-07
===============================================================================
"""

import pytest

from amr_navigation.evac_evade_core import (
    Ack, Assessment, EvacEvadeCore, Move, Phase, Sound, SoundScheduler)

EVT = 'EVT-1'
START, STOP = Move(EVT, True), Move(EVT, False)


def seen(at, count=2, unknown=False, safe=True, event=EVT):
    """at 시각에 촬영된 Vision 확인 결과를 만든다."""
    return Assessment(event, at, count, unknown, safe)


def deployed():
    """R1이 배치를 마친(WARN) 상태의 코어를 만든다."""
    core = EvacEvadeCore()
    core.on_deployed(EVT)
    return core


def moving():
    """인원·경로가 확인되어 안전지대로 이동 중인 코어를 만든다."""
    core = deployed()
    assert core.on_assessment(seen(1.0), 1.1) == [START]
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


# --- EVAC: 사이렌 격상 후 재확인 ---

def test_evade_raises_siren_and_keeps_moving():
    core = moving()
    actions = core.on_evade(EVT, 10.0)
    assert acks(actions) == [('ACCEPTED', 'siren_on_rechecking')]
    assert STOP not in actions
    assert (core.phase, core.sound) == (Phase.EVAC, Sound.SIREN)


def test_only_result_captured_after_command_counts_as_recheck():
    core = deployed()
    core.on_evade(EVT, 10.0)
    assert core.on_assessment(seen(9.9), 10.1) == []
    assert core.on_assessment(seen(10.2), 10.3) == [START]


def test_unknown_then_confirmed_within_limit_moves():
    core = deployed()
    core.on_evade(EVT, 10.0)
    assert core.on_assessment(seen(10.2, unknown=True), 10.3) == []
    assert core.on_assessment(seen(10.6), 10.7) == [START]
    assert core.on_tick(20.0) == []


@pytest.mark.parametrize('result, detail', [
    (None, 'recheck_timeout'),
    (seen(10.2, unknown=True), 'person_unknown'),
    (seen(10.2, safe=False), 'evac_path_unsafe')])
def test_recheck_failure_stops_and_keeps_siren(result, detail):
    core = moving()
    core.on_evade(EVT, 10.0)
    if result:
        core.on_assessment(result, 10.3)
    assert core.on_tick(11.4) == []
    actions = core.on_tick(11.5)
    assert actions[0] == STOP
    assert acks(actions) == [('FAILED', detail)]
    assert core.sound is Sound.SIREN
    # 실패 보고 뒤에 늦게 온 결과로 다시 움직이면 안 된다.
    assert core.on_assessment(seen(11.6), 11.7) == []


def test_late_result_after_limit_never_starts_motion():
    core = deployed()
    core.on_evade(EVT, 10.0)
    actions = core.on_assessment(seen(11.5), 11.6)
    assert acks(actions) == [('FAILED', 'recheck_timeout')]
    assert START not in actions


def test_duplicate_evade_does_not_restart():
    core = moving()
    core.on_evade(EVT, 10.0)
    assert core.on_evade(EVT, 10.5) == []


@pytest.mark.parametrize('event', [EVT, 'EVT-OTHER'])
def test_evade_is_rejected_when_not_deployed_or_other_event(event):
    core = EvacEvadeCore() if event == EVT else deployed()
    assert acks(core.on_evade(event, 10.0)) == [('FAILED', 'not_deployed_for_event')]
    assert core.sound is Sound.NONE


# --- 종료 · SAFE_HOLD ---

def test_return_dock_silences_without_disturbing_return_drive():
    core = moving()
    core.on_evade(EVT, 10.0)
    core.on_return_dock('EVT-OTHER')
    assert core.sound is Sound.SIREN
    # STOP을 보내면 주행 담당 노드가 시작한 복귀 주행을 멈출 수 있어 보내지 않는다.
    assert core.on_return_dock(EVT) == []
    assert (core.phase, core.sound) == (Phase.STANDBY, Sound.NONE)


def test_safe_hold_stops_and_blocks_until_recover_and_redeploy():
    core = moving()
    core.on_evade(EVT, 10.0)
    actions = core.on_safe_hold()
    assert actions[0] == STOP
    assert acks(actions) == [('FAILED', 'safe_hold')]
    assert core.sound is Sound.NONE
    core.on_deployed(EVT)
    assert acks(core.on_evade(EVT, 12.0)) == [('FAILED', 'safe_hold')]
    core.on_recover()
    assert core.phase is Phase.STANDBY
    core.on_deployed(EVT)
    assert core.phase is Phase.WARN


def test_repeated_deploy_report_does_not_reset_evac():
    core = moving()
    core.on_evade(EVT, 10.0)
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
