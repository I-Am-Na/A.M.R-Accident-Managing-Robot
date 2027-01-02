"""
===============================================================================
[파일 역할]    순찰 지점들을 직선과 원호로 이어, 모서리를 멈추지 않고 돌 수 있는 길을 만든다.
[소속 파트]    robot
[핵심 로직]    1) 모서리를 조금 일찍 돌도록 지점을 옮김 -> 2) 꺾이는 지점마다 앞뒤 직선에 닿는
               원호를 끼움 -> 3) 일정 간격의 점으로 나눔
               별도: 라이다 값에서 정면 벽까지의 거리를 구함(wall_ahead)
[입출력 계약]  - Input : 지나갈 지점 [(x, y), ...] (map 좌표계, m), 라이다 거리 목록
               - Output: [(x, y, 진행 방향 yaw), ...] (ROS와 무관한 순수 계산)
[의존성/참고]  patrol_and_deploy_node.py의 곡선 모드(curve_corners)
===============================================================================
"""

import math

import numpy as np

# 모서리 원호의 반지름(m). 로봇은 앞쪽 점을 보고 따라가 이보다 조금 완만하게 돈다. 키우면 나올 때
# 바깥 벽 쪽으로 부풀어 멈추고 안쪽 빨간 선도 더 밟는다. 작게 돌 수 있도록 주행 노드가 모서리
# 앞에서 속도를 낮춘다.
RADIUS = 0.25
# 일찍 돌고 나온 모서리에서 원래 길로 돌아오는 거리(m).
RETURN = 1.2
# 점 사이의 간격(m). Nav2 장애물 지도의 격자(6cm)보다 촘촘하면 충분하다.
STEP = 0.03


def turn_early(points, early, first_extra=0.0, back=RETURN):
    """
    꺾이는 지점을 오던 쪽으로 early만큼 당기고, back만큼 지난 곳에서 원래 길로 돌아오게 한다.

    첫 모서리는 first_extra를 더 당긴다. 음수면 그만큼 늦게 돈다.

    명령이 늦게 닿는 로봇은 그동안 바깥 벽 쪽으로 더 나가므로 그만큼 일찍 돌아야 한다.
    45도보다 적게 꺾이거나 앞뒤 구간이 짧아 당길 수 없는 지점은 그대로 둔다.
    """
    result = list(points[:1])
    shifts = [early + first_extra] + [early] * len(points)
    for before, corner, after, early in zip(points, points[1:], points[2:], shifts):
        size_in, size_out = math.dist(before, corner), math.dist(corner, after)
        if size_in <= 2 * early or size_out <= back:
            result.append(corner)
            continue
        enter = ((corner[0] - before[0]) / size_in, (corner[1] - before[1]) / size_in)
        leave = ((after[0] - corner[0]) / size_out, (after[1] - corner[1]) / size_out)
        if enter[0] * leave[0] + enter[1] * leave[1] > math.cos(math.pi / 4):
            result.append(corner)
            continue
        result.append((corner[0] - early * enter[0], corner[1] - early * enter[1]))
        result.append((corner[0] + back * leave[0], corner[1] + back * leave[1]))
    return result + list(points[1:][-1:])


def wall_ahead(ranges, angle_min, increment, heading):
    """
    heading(라이다 기준 rad) 방향의 벽까지 거리(m). 벽이라고 볼 수 없으면 None.

    로봇 폭 안쪽(좌우 12cm)에 든 점만 쓴다. 한 평면에 있지 않으면(기둥, 사람, 벽 모서리) 모서리
    위치를 재는 기준이 될 수 없으므로 버린다.
    """
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + increment * np.arange(len(ranges)) - heading
    valid = np.isfinite(ranges) & (ranges > 0.0)
    ahead, side = ranges[valid] * np.cos(angles[valid]), ranges[valid] * np.sin(angles[valid])
    ahead = ahead[(ahead > 0.0) & (np.abs(side) < 0.12)]
    if len(ahead) < 5 or np.ptp(np.percentile(ahead, [10, 90])) > 0.06:
        return None
    return float(np.median(ahead))


def round_path(points, radius=RADIUS, step=STEP):
    """
    points를 순서대로 잇되 꺾이는 곳을 둥글게 만든 길을 반환한다.

    앞뒤 직선이 짧으면 그 절반 안에 들어오도록 반지름을 줄인다. 같은 점이 이어지면 하나만 쓴다.
    남은 점이 두 개보다 적으면 길을 만들 수 없어 빈 목록을 반환한다.
    """
    kept = [points[0]] if points else []
    for point in points[1:]:
        if math.dist(point, kept[-1]) > 1e-3:
            kept.append(point)
    if len(kept) < 2:
        return []
    corners = [kept[0]]
    for before, corner, after in zip(kept, kept[1:], kept[2:]):
        size_in, size_out = math.dist(before, corner), math.dist(corner, after)
        enter = ((before[0] - corner[0]) / size_in, (before[1] - corner[1]) / size_in)
        leave = ((after[0] - corner[0]) / size_out, (after[1] - corner[1]) / size_out)
        turn = math.pi - math.acos(max(-1.0, min(1.0, enter[0] * leave[0] + enter[1] * leave[1])))
        if turn < 0.05 or turn > math.pi - 0.05:
            corners.append(corner)  # 거의 곧거나 되돌아가는 곳에는 원호를 끼울 수 없다
            continue
        # 모서리에서 원호가 직선에 닿는 곳까지의 거리.
        cut = min(radius * math.tan(turn / 2), size_in / 2, size_out / 2)
        actual = cut / math.tan(turn / 2)
        count = max(2, math.ceil(actual * turn / step))
        start = (corner[0] + cut * enter[0], corner[1] + cut * enter[1])
        side = math.copysign(1.0, leave[0] * -enter[1] + leave[1] * enter[0]) * -1.0
        heading = math.atan2(-enter[1], -enter[0])
        for index in range(count + 1):
            angle = turn * index / count
            ahead, left = actual * math.sin(angle), side * actual * (1 - math.cos(angle))
            corners.append((start[0] + ahead * math.cos(heading) - left * math.sin(heading),
                            start[1] + ahead * math.sin(heading) + left * math.cos(heading)))
    corners.append(kept[-1])

    path = []
    for start, end in zip(corners, corners[1:]):
        size = math.dist(start, end)
        if size < 1e-6:
            continue
        yaw = math.atan2(end[1] - start[1], end[0] - start[0])
        count = max(1, math.ceil(size / step))
        path += [(start[0] + (end[0] - start[0]) * index / count,
                  start[1] + (end[1] - start[1]) * index / count, yaw) for index in range(count)]
    return [*path, (*corners[-1], path[-1][2])]
