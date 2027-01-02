"""
===============================================================================
[파일 역할] 두 노트북 전용 시험 계획 검증 및 명령 전달
[소속 파트] robot / AMR 통합 시험
[핵심 로직] 전용 launch·지도와 역할별 목표 확인 → 회차 인증 → 순서와 시각 검사
[입출력 계약] 로컬 설정, 시험 명령 및 상태 → 상대 PC의 시험용 어댑터
             PC3와 분리된 내부 통신으로 ROS 그래프는 공유하지 않는다.
[의존성/참고] SDD §3.3, 계약 §1·3.1, 표준 TCP와 HMAC
[안전 동작] 불일치·단절·과거 명령은 재접속하지 않고 호출자에서 정지한다.
===============================================================================
"""
import hashlib
import hmac
import json
import math
from datetime import datetime, timezone
from pathlib import Path
import secrets
import socket
import time

import yaml

from amr_navigation.incident_targets import incident_targets
from amr_navigation.shoulder_zone import load_shoulder_zone, ROBOT_RADIUS

HERE = Path(__file__).resolve().parent
MAPS = HERE.parents[4] / 'maps'
ROBOTS = {'R1': 'robot3', 'R2': 'robot11'}
# 차체 사이 30 cm와 양쪽 정렬 오차를 고려한 시험 중 중심 간 정지 한계.
GAP = 2 * ROBOT_RADIUS + .30 + 2 * .15


def require(ok, reason):
    """시험 조건이 맞지 않으면 최적화 모드에서도 실행을 거부한다."""
    if not ok:
        raise RuntimeError(reason)


def plan():
    """공통 지도에서 갓길 목표와 복귀 자세를 확인하고 회차 비교용 해시를 돌려준다."""
    cfg = yaml.safe_load((HERE / 'scenario.yaml').read_text())
    for key in ('incident', 'shelter', 'R1', 'R2'):
        pose = cfg[key]
        require(len(pose) == 3 and all(type(v) in (float, int) and math.isfinite(v)
                                      for v in pose) and abs(pose[2]) <= math.pi, key)
    goals = incident_targets(*cfg['incident'], cfg['length'], cfg['shoulder_offset'],
                             cfg['front_gap'])
    zone = load_shoulder_zone(MAPS / 'semantic_map.json')
    points = {r: [p['x'], p['y']] for r, p in goals.items()}
    for name, xy in {**points, '대피': cfg['shelter'][:2],
                     '도크1': cfg['R1'][:2], '도크2': cfg['R2'][:2]}.items():
        require(zone.fits_robot(*xy), f'{name} 갓길 여유 부족 {xy}')
    for pos in (points['R1'], cfg['shelter'][:2]):
        require(math.dist(pos, points['R2']) > GAP, 'R2 경계 위치와 겹침')
    # field3와 같은 팀 기준 순찰 파일을 사용한다. 두 PC가 모두 바뀐 경우도 거부한다.
    patrol = HERE.parents[1] / 'amr_navigation/patrol_and_deploy_node.py'
    require(hashlib.sha256(patrol.read_bytes()).hexdigest() ==
            '04b29463e751ba9e17d8c00ff55590ef852d5139244b9c28ae74d7d9bc1299b7',
            '순찰 인계 버전 변경. 어댑터 회귀 확인 필요')
    digest = hashlib.sha256()
    for path in [HERE / 'scenario.yaml', *sorted(HERE.glob('*.py')),
                 *(HERE.parents[1] / 'amr_navigation' / (f + '.py') for f in (
                     'emergency_dispatch', 'evac_evade_core', 'evac_evade_node', 'incident_targets',
                     'line_tracker_node', 'patrol_and_deploy_node', 'r2_warning', 'red_line',
                     'return_dock_core', 'return_dock_node', 'scan_match', 'shoulder_zone')),
                 HERE.parents[1] / 'launch/pair_keepout.launch.py',
                 HERE / 'pair.sh', HERE.parent / 'field3/amr_env.bash',
                 HERE.parents[1] / 'config/fastdds_real.xml',
                 HERE.parents[1] / 'setup.py', HERE.parents[1] / 'setup.cfg',
                 HERE.parents[1] / 'package.xml',
                 *(MAPS / f for f in ('semantic_map.json', 'AMR_Map.pgm', 'AMR_Map.yaml',
                                       'shoulder_lines.png', 'shoulder_lines.yaml')),
                 HERE.parents[1] / 'config/nav2_r2.yaml']:
        digest.update(path.name.encode() + b'\0' + path.read_bytes())
    return cfg, goals, digest.hexdigest()


def stamp():
    """계약서 §1.3에 맞춰 UTC 오프셋과 밀리초를 기록한다."""
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def mission(action, role, event, goals, when=None):
    """시험 버튼을 계약 §3.1의 임무로 변환한다. 별도 현장 버튼에는 임무를 만들지 않는다."""
    if action == 'INCIDENT':
        return dict(type='dispatch_emergency', event_id=event, target_robot=role,
                    role='FRONT_GUARD' if role == 'R1' else 'REAR_GUARD',
                    target_pose=goals[role], enable_warning=role == 'R2')
    if action == 'PATROL' + role[-1]:
        return dict(type='start_patrol', target_robot=role, operator_id='field',
                    timestamp=when or stamp())
    if action == 'RETURN' + role[-1]:
        return dict(type='return_dock', event_id=event, operator_id='field',
                    timestamp=when or stamp())
    return None


def verify_mission(action, data, event, goals):
    """상대 PC가 보낸 임무와 사전 대조한 자기 목표가 같은 경우에만 전달한다."""
    when = data.get('timestamp') if isinstance(data, dict) else None
    expected = mission(action, 'R2', event, goals, when)
    require(data == expected, '사건·역할·위치·명령 불일치')
    if when is not None:
        issued = datetime.fromisoformat(when)
        require(issued.tzinfo and abs(time.time() - issued.timestamp()) <= .5, '임무 시각 오류')


class Link:
    """한 TCP 연결에서 양쪽 임의값으로 회차를 분리한다. 인증 오류는 치명적이다."""

    def __init__(self, sock, role, key, version):
        """서로 다른 역할과 동일한 계획을 확인한다. 현장 전용 키는 기록하지 않는다."""
        self.sock, self.role, self.key = sock, role, key
        self.buffer = b''
        self.sent = self.received = 0
        self.last = time.monotonic()
        self.status_at = None
        self.event = version
        nonce = secrets.token_hex(16)
        sock.settimeout(4)
        self.send({'hello': nonce})
        while b'\n' not in self.buffer:
            self.read()
        other = self.pop()['hello']
        self.event = 'PAIR-' + hashlib.sha256(''.join(sorted([nonce, other])).encode()).hexdigest()[:20]
        sock.setblocking(False)

    def send(self, data):
        """사용자 입력이나 상태를 한 프레임으로 전송한다. 송신 정체 시 즉시 중단한다."""
        self.sent += 1
        raw = json.dumps([self.role, self.event, self.sent, time.time(), data],
                         allow_nan=False, separators=(',', ':')).encode()
        tag = hmac.digest(self.key, raw, 'sha256').hex().encode()
        self.sock.sendall(tag + b' ' + raw + b'\n')

    def read(self):
        """TCP 분할 수신을 합치고 EOF·과대 프레임은 거부한다."""
        chunk = self.sock.recv(16384)
        require(chunk and len(self.buffer) < 32768, '상대 연결 종료 또는 수신 초과')
        self.buffer += chunk

    def pop(self):
        """서명·수신 순번·회차·시차 검증을 통과한 내부 메시지만 반환한다."""
        line, self.buffer = self.buffer.split(b'\n', 1)
        tag, raw = line.split(b' ', 1)
        require(hmac.compare_digest(tag, hmac.digest(self.key, raw, 'sha256').hex().encode()),
                '시험 키 불일치')
        role, event, seq, sent, data = json.loads(raw)
        require(role in ROBOTS and role != self.role and event == self.event
                and seq == self.received + 1, '역할·지도·코드·회차·순서 불일치')
        require(abs(time.time() - sent) <= .5, '통신 지연 또는 NTP 확인')
        self.received = seq
        self.last = time.monotonic()
        if 'status' in data:
            self.status_at = self.last
        return data

    def check(self):
        """오래된 수신 상태가 새 프레임으로 덮이기 전에 단절을 판정한다."""
        require(time.monotonic() - (self.status_at or self.last) <= .5, '상대 PC 0.5초 무응답')


if __name__ == '__main__':
    import sys
    values = plan()
    print(values[2] if sys.argv[1:] == ['--version'] else values)
