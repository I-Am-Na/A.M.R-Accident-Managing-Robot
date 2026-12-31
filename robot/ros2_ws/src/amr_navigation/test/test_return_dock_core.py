"""
===============================================================================
[파일 역할]    종료 승인 후 복귀·도킹 판단 로직(return_dock_core)의 단위 테스트
[소속 파트]    robot
[핵심 로직]    ROS 없이 명령·주행 결과·시각을 넣어 동작 목록을 검증
[입출력 계약]  - Input : 가짜 배치/종료 승인/주행·도킹 결과/정지 이벤트
               - Output: pytest 결과
[의존성/참고]  SDD 3.1.1 FSM(HANDOVER·RETURN/DOCK), 시나리오 S-06·S-07
===============================================================================
"""

from amr_navigation.return_dock_core import (
    Ack, Cancel, Dock, Navigate, Phase, ReturnDockCore)

EVT = 'EVT-1'


def ready():
    """사고 현장에 있고 위치를 아는(복귀 명령을 기다리는) 코어를 만든다."""
    core = ReturnDockCore(dock_pose_set=True)
    core.on_localized()
    core.on_nav_status(True)
    core.on_dispatch(EVT)
    return core


def returning():
    core = ready()
    return core, core.on_return_dock(EVT, 0.0)[1]


def docking():
    core, nav = returning()
    return core, core.on_result(nav.token, True, 5.0)[0]


def acks(actions):
    return [(a.status, a.detail) for a in actions if isinstance(a, Ack)]


def test_never_moves_without_approval():
    core = ready()
    assert core.on_tick(9999.0) == []
    assert core.phase is Phase.READY


def test_approval_returns_then_docks_then_reports():
    core = ready()
    accepted, nav = core.on_return_dock(EVT, 0.0)
    assert acks([accepted]) == [('ACCEPTED', 'returning')]
    assert isinstance(nav, Navigate) and core.phase is Phase.RETURN
    dock = core.on_result(nav.token, True, 5.0)[0]
    assert isinstance(dock, Dock) and core.phase is Phase.DOCK
    assert acks(core.on_result(dock.token, True, 9.0)) == [('ARRIVED', 'docked')]
    assert core.phase is Phase.READY


def test_wrong_event_is_rejected_without_moving():
    actions = ready().on_return_dock('EVT-OTHER', 0.0)
    assert acks(actions) == [('FAILED', 'event_mismatch')]
    assert len(actions) == 1


def test_unknown_dock_pose_or_location_is_rejected_without_moving():
    core = ReturnDockCore(dock_pose_set=False)
    core.on_localized()
    core.on_dispatch(EVT)
    assert acks(core.on_return_dock(EVT, 0.0)) == [('FAILED', 'dock_pose_unset')]
    core = ReturnDockCore(dock_pose_set=True)
    core.on_dispatch(EVT)
    actions = core.on_return_dock(EVT, 0.0)
    assert acks(actions) == [('FAILED', 'localization_unknown')]
    assert len(actions) == 1


def test_duplicate_approval_does_not_restart():
    core, _ = returning()
    assert core.on_return_dock(EVT, 1.0) == []


def test_already_docked_reports_without_moving():
    core = ready()
    core.on_dock_status(True)
    assert acks(core.on_return_dock(EVT, 0.0)) == [
        ('ACCEPTED', 'returning'), ('ARRIVED', 'docked')]


def test_blocked_return_retries_once_then_fails():
    core, first = returning()
    second = core.on_result(first.token, False, 5.0)[0]
    assert isinstance(second, Navigate) and second.token != first.token
    assert acks(core.on_result(second.token, False, 9.0)) == [('FAILED', 'return_blocked')]
    assert core.phase is Phase.READY


def waiting_for_nav():
    """승인을 받았지만 Nav2가 아직 연결되지 않은 코어를 만든다."""
    core = ready()
    core.on_nav_status(False)
    assert acks(core.on_return_dock(EVT, 0.0)) == [('ACCEPTED', 'returning')]
    return core


def test_approval_is_kept_until_nav_connects():
    core = waiting_for_nav()
    assert core.on_tick(4.9) == []
    assert core.on_return_dock(EVT, 4.9) == []  # 중복 승인으로 대기 시간이 늘지 않는다
    core.on_nav_status(True)
    nav = core.on_tick(4.95)[0]
    assert isinstance(nav, Navigate) and core.phase is Phase.RETURN
    # 기다린 것은 재시도로 세지 않는다.
    assert isinstance(core.on_result(nav.token, False, 6.0)[0], Navigate)


def test_nav_not_connected_in_time_is_not_reported_as_blocked():
    core = waiting_for_nav()
    assert acks(core.on_tick(5.0)) == [('FAILED', 'nav_unavailable')]
    core.on_nav_status(True)
    assert core.on_tick(6.0) == []  # 실패 보고 뒤에 늦게 출발하지 않는다


def test_nav_still_starting_rejects_goal_and_is_asked_again():
    core, nav = returning()
    assert core.on_nav_rejected(nav.token, 0.1) == []
    assert core.on_tick(0.5) == []  # 0.5초 간격으로만 다시 요청한다
    again = core.on_tick(0.6)[0]
    assert isinstance(again, Navigate) and again.token != nav.token
    # 거절은 재시도로 세지 않으므로, 주행이 실패하면 아직 한 번 더 시도한다.
    assert isinstance(core.on_result(again.token, False, 9.0)[0], Navigate)


def test_repeated_rejection_does_not_extend_waiting_time():
    core, nav = returning()
    now, actions = 0.0, [nav]
    while isinstance(actions[0], Navigate):
        assert core.on_nav_rejected(actions[0].token, now) == []
        actions = []
        while not actions:
            now += 0.1
            actions = core.on_tick(now)
    assert acks(actions) == [('FAILED', 'nav_unavailable')]
    assert 5.0 <= now < 5.2


def test_rejection_after_safe_hold_is_ignored():
    core, nav = returning()
    core.on_safe_hold()
    assert core.on_nav_rejected(nav.token, 0.1) == []
    assert core.phase is Phase.SAFE_HOLD


def test_nav_lost_while_driving_is_reported_as_unavailable():
    core, nav = returning()
    core.on_nav_status(False)
    assert core.on_result(nav.token, False, 10.0) == []
    assert acks(core.on_tick(15.0)) == [('FAILED', 'nav_unavailable')]


def test_safe_hold_or_new_accident_discards_waiting_approval():
    for stop, detail in ((lambda c: c.on_safe_hold(), 'safe_hold'),
                         (lambda c: c.on_dispatch('EVT-2'), 'new_emergency')):
        core = waiting_for_nav()
        actions = stop(core)
        assert acks(actions) == [('FAILED', detail)] and len(actions) == 1
        core.on_nav_status(True)
        assert core.on_tick(1.0) == []


def test_dock_failure_retries_from_approach_and_shares_retry_limit():
    core, dock = docking()
    nav = core.on_result(dock.token, False, 9.0)[0]
    assert isinstance(nav, Navigate)
    dock = core.on_result(nav.token, True, 12.0)[0]
    assert acks(core.on_result(dock.token, False, 15.0)) == [('FAILED', 'dock_failed')]


def test_not_docked_within_two_minutes_cancels_and_reports_timeout():
    core, nav = returning()
    assert core.on_tick(119.9) == []  # 느리더라도 2분 안에는 취소하거나 다시 출발하지 않는다
    actions = core.on_tick(120.0)
    assert actions[0] == Cancel(nav.token)
    assert acks(actions) == [('FAILED', 'return_timeout')] and len(actions) == 2
    assert core.on_result(nav.token, True, 120.1) == []
    assert core.on_tick(500.0) == []


def test_two_minutes_include_retry_and_docking():
    core, first = returning()
    nav = core.on_result(first.token, False, 80.0)[0]
    dock = core.on_result(nav.token, True, 110.0)[0]
    actions = core.on_tick(120.0)
    assert actions[0] == Cancel(dock.token)
    assert acks(actions) == [('FAILED', 'return_timeout')]


def test_new_approval_after_timeout_gets_full_two_minutes():
    core, _ = returning()
    core.on_tick(120.0)
    assert isinstance(core.on_return_dock(EVT, 200.0)[1], Navigate)
    assert core.on_tick(319.9) == []
    assert acks(core.on_tick(320.0)) == [('FAILED', 'return_timeout')]


def test_operator_can_approve_again_after_failure():
    core, first = returning()
    second = core.on_result(first.token, False, 1.0)[0]
    core.on_result(second.token, False, 2.0)
    actions = core.on_return_dock(EVT, 3.0)
    assert isinstance(actions[1], Navigate)
    # 새 승인이므로 재시도 기회도 다시 주어진다.
    assert isinstance(core.on_result(actions[1].token, False, 4.0)[0], Navigate)


def test_safe_hold_cancels_and_requires_recover_and_new_approval():
    core, nav = returning()
    actions = core.on_safe_hold()
    assert actions[0] == Cancel(nav.token)
    assert acks(actions) == [('FAILED', 'safe_hold')]
    assert core.on_result(nav.token, True, 1.0) == []
    assert acks(core.on_return_dock(EVT, 2.0)) == [('FAILED', 'safe_hold')]
    assert core.on_recover() == []
    assert core.phase is Phase.READY
    assert isinstance(core.on_return_dock(EVT, 3.0)[1], Navigate)


def test_new_accident_preempts_return():
    core, nav = returning()
    actions = core.on_dispatch('EVT-2')
    assert actions[0] == Cancel(nav.token)
    assert acks(actions) == [('FAILED', 'new_emergency')]
    assert core.phase is Phase.READY
    assert isinstance(core.on_return_dock('EVT-2', 9.0)[1], Navigate)


def test_old_approval_cannot_recall_robot_after_patrol_restarts():
    core = ready()
    core.on_start_patrol()
    assert acks(core.on_return_dock(EVT, 0.0)) == [('FAILED', 'event_mismatch')]
