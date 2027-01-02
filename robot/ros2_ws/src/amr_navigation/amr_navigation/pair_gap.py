"""
===============================================================================
[파일 역할]    두 로봇이 갓길을 앞뒤로 돌 때의 간격을 재고, 간격에 맞는 속도를 정한다.
               상대 로봇의 상태 메시지를 만들고 읽는다. (ROS 통신 없음)
[소속 파트]    robot
[핵심 로직]    1) 위치를 순찰 경로(고리) 위의 거리로 바꿈 -> 2) 앞뒤 차이 = 간격
               -> 3) 앞 로봇은 벌어지면, 뒤 로봇은 가까워지면 느려지고 더 심하면 멈춤
[입출력 계약]  - Input : 두 로봇의 지도 좌표
               - Output: 속도 비율 0~1 (0 = 멈춤)
               - 상태 메시지는 계약서 3.1 telemetry와 같은 이름의 항목만 쓴다
[의존성/참고]  numpy 없이 표준 라이브러리만 사용 / patrol_and_deploy_node.py,
               peer_scan_filter_node.py가 사용, interface-contract-v1.md 1.1, 1.3, 3.1
===============================================================================
"""

from datetime import datetime, timedelta, timezone
import json
import math

# 앞뒤 로봇의 이름은 계약서 1.1의 역할(R1 전방, R2 후방)을 따른다.
ROBOT_IDS = {'leader': 'R1', 'follower': 'R2'}
# 유지할 간격(m). 순찰 경로를 따라 잰, 두 로봇 중심 사이의 거리다.
TARGET_GAP = 2.0
# 역할별 (정상 속도, 최저 속도, 멈춤, 다시 출발)이 되는 간격 오차(m). 양수는 자기 쪽에서 본 나쁜
# 방향이다(앞 로봇 = 벌어짐, 뒤 로봇 = 가까워짐). 멈춤과 다시 출발을 떨어뜨려, 경계에서
# 가다 서다를 되풀이하지 않게 한다. 멈추라고 한 뒤에도 몇 cm 더 가므로 여유 있게 일찍 멈춘다.
# 멈춤을 최저 속도에서 멀리 둔 이유: 상대가 모서리에서 도는 4초쯤 동안 최저 속도로 가면 30cm쯤
# 어긋난다. 0.18에서 멈췄을 때는 상대가 돌 때마다 완전히 섰다(Gazebo 한 바퀴에 30초).
FULL_SPEED, SLOWEST, STOP, RESTART = 0.03, 0.12, 0.35, 0.10
# 최저 속도의 비율. 0.26m/s의 30%면 10초에 0.78m라, '10초에 0.5m를 못 가면 막힘'으로 보는
# Nav2 기준에 걸리지 않는다. 더 늦춰야 하면 목표를 취소하고 멈춘다.
MIN_SPEED = 0.3
KST = timezone(timedelta(hours=9))


class LoopPath:
    """순찰 지점을 순서대로 이은 닫힌 고리. 위치를 고리 위의 거리로 바꾼다."""

    def __init__(self, points):
        """points: 도는 순서대로 [(x, y), ...]. 두 점 이상이어야 한다."""
        self._points = list(points)
        self._sides = []
        self._starts = []
        self.length = 0.0
        for start, end in zip(self._points, [*self._points[1:], self._points[0]]):
            self._sides.append((start, end, math.dist(start, end)))
            self._starts.append(self.length)
            self.length += math.dist(start, end)

    def position(self, x, y):
        """(x, y)에서 가장 가까운 고리 위 지점까지, 첫 지점부터 잰 거리(m)를 반환한다."""
        best = (math.inf, 0.0)
        for (start, end, size), before in zip(self._sides, self._starts):
            dx, dy = (end[0] - start[0]) / size, (end[1] - start[1]) / size
            along = min(max((x - start[0]) * dx + (y - start[1]) * dy, 0.0), size)
            away = math.dist((x, y), (start[0] + along * dx, start[1] + along * dy))
            best = min(best, (away, before + along))
        return best[1] % self.length

    def gap(self, front, rear):
        """
        rear에서 front까지 도는 방향으로 잰 거리(m). front가 뒤에 있으면 음수다.

        front, rear: 지도 좌표 (x, y). 반 바퀴를 넘으면 반대쪽이 더 가까우므로 음수로 본다.
        """
        ahead = self.position(*front) - self.position(*rear)
        return (ahead + self.length / 2) % self.length - self.length / 2

    def next_point(self, x, y):
        """(x, y)에서 도는 방향으로 처음 만나는 지점의 번호."""
        here = self.position(x, y)
        return min(range(len(self._points)),
                   key=lambda index: (self._starts[index] - here) % self.length)


class GapGate:
    """간격을 보고 자기 속도 비율을 정한다. 앞뒤 로봇이 같은 규칙을 반대로 쓴다."""

    def __init__(self, role):
        """role: 'leader'(앞) 또는 'follower'(뒤)."""
        self._sign = {'leader': 1, 'follower': -1}[role]
        self._stopped = False

    def update(self, gap):
        """
        간격(m)에 맞는 속도 비율(0~1)을 반환한다. 0이면 멈춰야 한다.

        음수 간격은 앞뒤가 뒤바뀐 것이다. 이때 움직이면 서로 부딪힐 수 있어 둘 다 멈춘다.
        """
        if gap <= 0.0:
            self._stopped = True
            return 0.0
        error = self._sign * (gap - TARGET_GAP)
        self._stopped = error > (RESTART if self._stopped else STOP)
        if self._stopped:
            return 0.0
        slow = (error - FULL_SPEED) / (SLOWEST - FULL_SPEED)
        return 1.0 - (1.0 - MIN_SPEED) * min(max(slow, 0.0), 1.0)


def make_status(role, seconds, pose, state, is_docked, localization_ok):
    """
    상대에게 보낼 상태를 JSON 문자열로 만든다.

    seconds: 현재 시각(초, 유닉스 시각). pose: 지도 좌표 (x, y, yaw).
    """
    return json.dumps({
        'type': 'telemetry',
        'robot_id': ROBOT_IDS[role],
        'timestamp': datetime.fromtimestamp(seconds, KST).isoformat(timespec='milliseconds'),
        'state': state,
        'map_position': dict(zip(('x', 'y', 'yaw'), pose)),
        'localization_ok': localization_ok,
        'is_docked': is_docked})


def read_status(text, role):
    """
    role인 로봇이 보낸 상태를 읽어 dict(seconds, xy, state, is_docked)로 반환한다.

    형식이 틀리거나, 다른 로봇의 것이거나, 보낸 쪽이 자기 위치를 믿지 못하면 None이다.
    호출자는 None을 '상대 위치를 모름'으로 보고 멈춰야 한다.
    """
    try:
        data = json.loads(text)
        if (data['type'] != 'telemetry' or data['robot_id'] != ROBOT_IDS[role]
                or data['localization_ok'] is not True):
            return None
        time = datetime.fromisoformat(data['timestamp'])
        xy = (float(data['map_position']['x']), float(data['map_position']['y']))
        # 시간대가 없으면 PC마다 다른 시각으로 읽힐 수 있어 받지 않는다(계약서 1.3).
        if time.tzinfo is None or not all(map(math.isfinite, xy)):
            return None
        return {'seconds': time.timestamp(), 'xy': xy, 'state': str(data['state']),
                'is_docked': data['is_docked'] is True}
    except (KeyError, TypeError, ValueError):
        return None
