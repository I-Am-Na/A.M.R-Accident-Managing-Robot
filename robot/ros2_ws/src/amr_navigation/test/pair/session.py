"""
===============================================================================
[파일 역할] PC1 시험 터미널과 PC2를 한 사건으로 묶고 각자 ROS 그래프를 관리한다.
[소속 파트] robot / 실물 통합 시험
[핵심 로직] 현장 확인 → 양쪽 상태 교환 → 단계별 승인 → 정지 수신 대조와 독립 정지 유지
[입출력 계약] 역할과 상대 PC 주소, 수동 명령 → 로컬 ROS 명령, 상태·응답 JSONL
             별도 시험 채널에서만 모의 입력을 생성하며 Web과 Vision은 실행하지 않는다.
[의존성/참고] SDD §3.1.2·3.3·4.3, 계약 §1~3, drive.py, guard.py
[안전 동작] 무응답·예외·잘못된 전환은 중단한다. 자동 재접속과 재출발은 없다.
===============================================================================
"""
from datetime import datetime, timedelta, timezone
import getpass
import ipaddress
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
from time import monotonic

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from amr_navigation.evac_evade_node import EvacEvadeNode
from amr_navigation.return_dock_node import ReturnDockNode
from drive import Drive, emit
from link import GAP, HERE, Link, MAPS, ROBOTS, plan, require, stamp, mission, verify_mission

HELP = 'ARM / UNDOCK1 / UNDOCK2 / PATROL1 / PATROL2 / INCIDENT / PERSON / UNKNOWN / RISK / CONFIRM / HANDOVER / RETURN2 / RETURN1 / STOP'


def connect(role, peer, version):
    """PC1의 지정된 사설 인터페이스에서만 PC2를 받고 매번 새 키로 상호 확인한다."""
    address = ipaddress.IPv4Address(peer)
    require(address.is_private and not address.is_loopback and not address.is_multicast
            and not address.is_unspecified, '상대 노트북의 사설 주소 필요')
    num = 3 if role == 'R1' else 4
    slots = os.environ['ROS_DISCOVERY_SERVER'].rstrip(';').split(';')
    local = slots[-1].split(':')[0]
    require(os.environ['ROS_DOMAIN_ID'] == str(num) and not os.getenv('POINT_ISOLATED')
            and os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') not in ('OFF', 'LOCALHOST')
            and not os.getenv('ROS_STATIC_PEERS') and os.getenv('ROS_LOCALHOST_ONLY') != '1'
            and os.environ['ROS_DISCOVERY_SERVER'] == ';'*num + f'{local}:{11808+num};'
            and os.environ['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
            and peer != local and local.startswith('192.168.107.'), '실물 DDS 설정 확인')
    key = bytes.fromhex(getpass.getpass('두 PC 공통 일회용 키(64자리 hex): '))
    require(len(key) == 32, '32바이트 키 필요')
    if role == 'R1':
        with socket.socket() as server:
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((local, 18741))
            server.listen(1)
            print('PC2 연결 대기')
            sock, remote = server.accept()
            require(remote[0] == peer, 'PC2 주소 불일치')
    else:
        sock = socket.create_connection((peer, 18741), 8, source_address=(local, 0))
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return Link(sock, role, key, version)


class StopReceipt:
    """기존 복귀·대피 콜백이 실제로 SAFE_HOLD를 처리한 시점을 기록한다."""

    hold_received = False

    def _on_command(self, msg):
        """중단 뒤 늦은 명령은 무시한다. 처리 완료 전에는 수신 성공으로 기록하지 않는다."""
        if self.hold_received:
            return
        super()._on_command(msg)
        if self._core.phase.value == 'SAFE_HOLD':
            self.hold_received = True


class PairReturn(StopReceipt, ReturnDockNode):
    """기존 도킹 노드에 정지 확인만 추가한다."""


class PairEvac(StopReceipt, EvacEvadeNode):
    """기존 R1 유도 노드에 정지 확인만 추가한다."""


def drain_stop(executor, d, reason):
    """정지기를 먼저 작동시킨 뒤 내부 노드 처리 결과를 제한 시간 안에 대조한다."""
    started = monotonic()
    d.state = 'SAFE_HOLD'
    d.cancel_goal('회차 종료')
    if d.warning and d.warning.timer is not None:
        d.warning.timer.cancel()
    listeners = [n for n in executor.get_nodes() if isinstance(n, StopReceipt)]
    emit(d.command, dict(type='safe_hold', reason=reason, timestamp=stamp()))
    while monotonic() - started < .45 and any(not n.hold_received for n in listeners):
        executor.spin_once(timeout_sec=.005)
    received = sorted(n.get_name() for n in listeners if n.hold_received)
    expected = ['evac_evade_node', 'return_dock_node'] if d.front else ['return_dock_node']
    return dict(received=received, expected=expected, ok=received == expected,
                elapsed_s=monotonic() - started, reason=reason)


def create_nodes(role, cfg, goals, event):
    """한 실행기에 기존 노드들을 등록해 명령과 주행 결과의 동시 쓰기를 막는다."""
    ns = '/' + ROBOTS[role]
    args = ['--ros-args', '-r', '__ns:=' + ns, '-r', '/tf:=tf', '-r', '/tf_static:=tf_static',
            '-r', '/cmd_audio:=' + ns + '/cmd_audio', '-p', 'spin_overshoot_deg:=18.0',
            '-p', 'semantic_map:=' + str(MAPS / 'semantic_map.json')]
    # 다른 시험의 명령을 구독하지 않도록 내부 시험 토픽만 회차별로 분리한다.
    for name in ('/amr/ws_command', '/amr/mission_ack', '/amr/evac_move', '/robot1/vision/evac_assessment'):
        args += ['-r', name + ':=/pair_' + event.replace('-', '_') + name]
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    drive = Drive(role, cfg, goals, event)
    executor.add_node(drive)
    executor.add_node(PairReturn(parameter_overrides=[
        Parameter('robot_id', value=role),
        Parameter('dock_approach_pose', value=list(map(float, cfg[role])))]))
    if role == 'R1':
        executor.add_node(PairEvac())
    return executor, drive


def allowed(cmd, a, b):
    """PC1에서 두 로봇 상태를 함께 검사한다. 수동 승인 단계를 건너뛸 수 없다."""
    if cmd in ('UNDOCK1', 'UNDOCK2', 'PATROL1', 'PATROL2', 'RETURN1', 'RETURN2'):
        here, other = (a, b) if cmd.endswith('1') else (b, a)
        if cmd.startswith('UNDOCK'):
            return (here['undock'] and here['state'] == 'PRECHECK' and other['base']
                    and (cmd == 'UNDOCK1' or other['state'] == 'PATROL')
                    and ((other['docked'] and other['stopped']) or
                         (other['xy'] and math.dist(other['xy'], here['approach']) > 2)))
        if cmd.startswith('PATROL'):
            if cmd == 'PATROL2' and other['state'] != 'PATROL':
                return False
            return (here['ready'] and here['state'] in ('PRECHECK', 'IDLE')
                    and (other['ready'] or other['state'] == 'PATROL'
                         or (cmd == 'PATROL1' and other['undock'])))
        return (here['stopped'] and (here['state'] == 'HANDOVER' or here['failed'])
                and (other['state'] == 'HANDOVER' if cmd == 'RETURN2'
                     else other['state'] == 'DOCK' and other['docked']))
    if cmd == 'INCIDENT':
        return all(p['state'] == 'PATROL' and p['active'] for p in (a, b))
    if a.get('confirmed') or b.get('confirmed'):
        return cmd == 'HANDOVER' and a.get('confirmed') and b.get('confirmed')
    if cmd in ('PERSON', 'UNKNOWN', 'RISK'):
        return a['state'] == b['state'] == 'WARN' and (cmd != 'RISK' or a['known'])
    if cmd == 'CONFIRM':
        return (a['state'] == b['state'] and a['state'] in ('WARN', 'EVAC')
                and a['guided'] and a['known'] and all(p['stopped'] for p in (a, b)))
    return False


def apply(d, cmd, link, payload=None):
    """검증한 시험 명령을 로컬 역할에만 적용한다. R2 위험은 기록보다 먼저 송신한다."""
    if cmd == 'INCIDENT':
        d.deploy(payload)
    elif cmd == 'RISK' and not d.front:
        link.send({'risk': d.risk_signal()})
    elif cmd in ('PERSON', 'UNKNOWN') and d.front:
        d.known = cmd == 'PERSON'
    elif cmd == 'CONFIRM':
        d.confirmed = True
    elif cmd == 'HANDOVER':
        require(d.confirmed and d.stopped(), '인계 순서 오류')
        d.state = 'HANDOVER'
        d.confirmed = False
    elif cmd == 'PATROL' + d.role[-1]:
        d.start(payload)
    elif cmd == 'UNDOCK' + d.role[-1]:
        d.leave()
    elif cmd == 'RETURN' + d.role[-1]:
        d.home(payload)


def protect(a, b):
    """위치가 유효한 동안 상대 위치와 중심 거리를 검사한다. 도킹 구간은 별도 실측한다."""
    if a['docked'] or b['docked']:
        return
    if a['xy'] and b['xy']:
        require(math.dist(a['xy'], b['xy']) >= GAP, '두 로봇 간격 부족')
    elif all(p['state'] != 'PRECHECK' for p in (a, b)):
        raise RuntimeError('상대 위치 소실')


def summary(state):
    """현재 허용되는 동작과 측정값을 한 줄로 표시한다."""
    if not state:
        return '접속 대기'
    flags = ' '.join(k for k, v in state.items() if v is True)
    xy = state['xy']
    pos = f'{xy[0]:.2f},{xy[1]:.2f}' if xy else '위치 미확인'
    return f"{state['state']} {state.get('battery', 0):.0%} ({pos}) {flags}"


def run(d, executor, link, guard, log, terminal):
    """0.1초 상태 교환과 로컬 제어를 번갈아 처리한다. 타임아웃은 재전송하지 않는다."""
    armed = d.confirmed = False
    peer = None
    pulse = display = 0
    print(HELP if d.front else 'PC2는 ARM과 STOP만 입력')
    while True:
        executor.spin_once(timeout_sec=.005)
        link.check()
        require(guard.poll() is None, '독립 정지기 종료')
        state = dict(d.health(), armed=armed, known=d.known, confirmed=d.confirmed)
        if peer:
            protect(state, peer)
        now = monotonic()
        if now >= pulse:
            link.send({'status': state})
            guard.stdin.write(b'M' if d.movement_allowed() else b'.')
            pulse = now + .1
            record(log, 'local', state)
        if now >= display:
            print('현장', summary(state), '| 상대', summary(peer))
            display = now + 2
        ready = select.select([terminal, link.sock], [], [], 0)[0]
        if link.sock in ready:
            link.read()
        while b'\n' in link.buffer:
            data = link.pop()
            if 'status' in data:
                peer = data['status']
                protect(state, peer)
            elif 'risk' in data:
                d.evade(data['risk'])
                record(log, 'evade_command', data['risk']['event_id'])
            elif 'cmd' in data:
                require(not d.front and armed and peer and peer['armed'], 'PC1 승인 누락')
                cmd = data['cmd']
                verify_mission(cmd, data['mission'], d.event, d.goals)
                if cmd in ('PATROL2', 'RETURN2', 'UNDOCK2', 'INCIDENT', 'RISK', 'HANDOVER'):
                    require(allowed(cmd, peer, state), 'PC2 현장 조건 변경')
                apply(d, cmd, link, data['mission'])
            elif 'ack' in data:
                ack = data['ack']
                require(ack['type'] == 'mission_ack' and ack['event_id'] == d.event
                        and ack['robot_id'] == ('R2' if d.front else 'R1')
                        and ack['status'] in ('ACCEPTED', 'ARRIVED', 'FAILED'),
                        '상대 응답의 사건·역할·상태 불일치')
                print('상대', ack['mission'], ack['status'], ack['detail'])
            else:
                raise RuntimeError('미지원 시험 메시지')
            record(log, 'peer', data)
        if terminal in ready:
            cmd = terminal.readline().strip()
            require(cmd not in ('', 'STOP'), '현장 정지 요청')
            if cmd == 'ARM':
                armed = True
                print('현장 확인 등록')
            elif d.front and armed and peer and peer['armed'] and allowed(cmd, state, peer):
                protect(state, peer)
                # 전송 직전의 상태를 함께 갱신해 늦게 도착한 ARM 상태로 거절되는 일을 막는다.
                link.send({'status': state})
                message = dict(cmd=cmd, mission=mission(cmd, 'R2', d.event, d.goals))
                link.send(message)
                apply(d, cmd, link, mission(cmd, 'R1', d.event, d.goals))
                record(log, 'command', message)
                print('명령 전송', cmd, '완료 여부는 상태 확인')
            else:
                print('거절. 양쪽 ARM과 상태 확인', cmd)
        d.tick()
        for ack in d.out:
            link.send({'ack': ack})
            record(log, 'ack', ack)
            print(ack['mission'], ack['status'], ack['detail'])
        d.out.clear()


def record(log, kind, data):
    """두 PC의 송수신을 대조할 수 있도록 각 행을 독립 JSON으로 기록한다."""
    print(json.dumps(dict(timestamp=stamp(), kind=kind, data=data), ensure_ascii=False), file=log)


def synchronize(link, guard):
    """두 정지기가 준비된 뒤에만 생존 감시를 시작한다. 준비 중에는 주행하지 않는다."""
    link.send({'prepared': True})
    link.sock.settimeout(30)
    while b'\n' not in link.buffer:
        link.read()
    require(link.pop() == {'prepared': True}, '상대 정지기 준비 실패')
    link.sock.setblocking(False)
    link.status_at = monotonic()
    guard.stdin.write(b'+')


def rehearsal(link, goals):
    """ROS 초기화 없이 양방향으로 승인 전 명령 형식과 모의 ACK를 검증한다."""
    link.sock.settimeout(.5)
    for button in ('PATROL2', 'INCIDENT', 'RETURN2'):
        if link.role == 'R1':
            link.send(dict(button=button, payload=mission(button, 'R2', link.event, goals)))
        while b'\n' not in link.buffer:
            link.read()
        reply = link.pop()
        if link.role == 'R2':
            require(reply['button'] == button, '시험 순서 오류')
            verify_mission(button, reply['payload'], link.event, goals)
            link.send(dict(checked=button, event_id=link.event))
        else:
            require(reply == dict(checked=button, event_id=link.event), '왕복 응답 불일치')
    print('무주행 대조 완료', link.role, link.event)


def main():
    """두 PC 담당자의 현장 확인을 받는다. 세션 종료 시 독립 정지 유지 후 수동 해제한다."""
    role, peer = sys.argv[1:]
    cfg, goals, version = plan()
    print(role, cfg, goals, version)
    if os.getenv('PAIR_LAUNCH') == 'link-' + role:
        # 실물 세션과 다른 용도 문자열로 인증하므로 link와 run이 섞이면 거부된다.
        probe = connect(role, peer, 'check-' + version)
        try:
            rehearsal(probe, goals)
        finally:
            probe.sock.close()
        return
    require(sys.stdin.isatty() and input('폐쇄 모형·실측·물리 정지·단독 제어 확인 후 로봇 이름: ')
            == ROBOTS[role], '현장 승인 필요')
    require(os.getenv('PAIR_LAUNCH') == role, 'pair.sh run으로 실행하세요')
    target = input('inspect에서 대조한 구동기 구독 노드 절대 이름: ').strip()
    require(target.startswith('/') and len(target) > 1 and target != '/inspect', '구동기 이름 필요')
    link = connect(role, peer, version)
    folder = Path(os.getenv('AMR_RESULTS_DIR', Path.home()/'.local/share/amr/실험결과'))
    path = folder / '실물테스트' / datetime.now(timezone(timedelta(hours=9))).date().isoformat() / (link.event + '_' + role)
    path.mkdir(parents=True)
    print('사건', link.event, '기록', path)
    executor, d = create_nodes(role, cfg, goals, link.event)
    guard = subprocess.Popen([sys.executable, 'guard.py', ROBOTS[role], target], stdin=subprocess.PIPE,
                             env=dict(os.environ, ROS_SUPER_CLIENT='True'),
                             stdout=subprocess.PIPE, start_new_session=True, bufsize=0)
    active = False
    reason = 'LOCAL_FAILURE'
    try:
        require(guard.stdout.readline() == b'READY\n', '독립 정지기 준비 실패')
        synchronize(link, guard)
        active = True
        with (path/'events.jsonl').open('x', buffering=1) as log:
            record(log, 'setup', dict(event=link.event, role=role, version=version, plan=cfg, goals=goals))
            try:
                run(d, executor, link, guard, log, sys.stdin)
            except (Exception, KeyboardInterrupt) as exc:
                guard.stdin.close()
                link.sock.close()
                if str(exc) == '현장 정지 요청' or isinstance(exc, KeyboardInterrupt):
                    reason = 'OPERATOR_MANUAL_STOP'
                elif isinstance(exc, OSError) or '상대' in str(exc) or '통신' in str(exc):
                    reason = 'COMM_LOSS'
                record(log, 'SAFE_HOLD', str(exc))
                print('회차 종료', str(exc), flush=True)
                if str(exc) != '현장 정지 요청':
                    raise
    finally:
        link.sock.close()
        guard.stdin.close()
        print('정지기 PID', guard.pid, '상태', guard.poll())
        if active:
            try:
                receipt = drain_stop(executor, d, reason)
                print('내부 정지 처리', receipt)
                with (path/'events.jsonl').open('a') as log:
                    record(log, 'hold_receipt', receipt)
                if not receipt['ok']:
                    print('정지 수신 미확인. 현장 비상정지와 담당자 확인 필요', file=sys.stderr)
            except Exception as err:
                print('정지 처리 확인 실패', err, file=sys.stderr)
        executor.shutdown()
        rclpy.try_shutdown()
        if guard.poll() is None:
            print('정지 유지 중. 현장 확인 후 nav 종료, 물리 정지 확인 뒤 RELEASE 입력', guard.pid)
            while guard.poll() is None:
                try:
                    if input().strip() == 'RELEASE':
                        break
                except KeyboardInterrupt:
                    print('정지를 유지합니다. 장비 확인 후 RELEASE 입력')
                except EOFError:
                    print('터미널 종료. 정지기 PID 확인 필요', guard.pid)
                    raise
            guard.send_signal(signal.SIGINT)
            guard.wait(timeout=4)


if __name__ == '__main__':
    main()
