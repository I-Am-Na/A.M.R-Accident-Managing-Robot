"""
===============================================================================
[파일 역할] R1의 동시 촬영 차량·도로 관측에서 사고 후보와 지도 자세를 추정한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 차체 깊이 역투영 → 차로 점유와 접촉·비정상 배치 확인 → 동일 ID 연속 확인
[입출력 계약] 입력은 Vision의 640×480 추적·ROI, 광학축 깊이(m), 촬영 시각 TF다.
             출력은 계약 §3.1 incident_detected 사전 또는 None이다.
[의존성/참고] SDD §3.1.3, S-02, 계약 §2. OpenCV, NumPy, SciPy
[한계] 직선 구간용 추정치다. 보이는 차체의 장축 부호는 차로 진행 방향으로 정한다.
       차체 앞뒤가 식별된 실측값이 아니므로 주행 목표로 직접 쓰지 않는다.
===============================================================================
"""
from datetime import datetime, timezone
from math import atan2, cos, dist, hypot, isfinite, pi, sin

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def number(x):
    """JSON의 bool과 비유한 좌표를 제외한다. 지나치게 큰 정수는 호출부가 거절한다."""
    return type(x) in (int, float) and isfinite(x)


def footprint(box, depth, info, tf, forward):
    """RGB 정렬 깊이와 map←광학 TF로 평면 외접 사각형을 구한다. 불확실하면 None."""
    x1, y1, x2, y2 = box
    k = np.asarray(info.k, float).reshape(3, 3)
    d = np.asarray(info.d, float)
    if (depth.shape != (480, 640) or (info.width, info.height) != (640, 480)
            or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or not np.isfinite(d).all() or (d.any() and info.distortion_model not in
                                           ('plumb_bob', 'rational_polynomial'))):
        return None
    v, u = np.mgrid[y1:y2:2, x1:x2:2]
    z = depth[v, u]
    # 중앙부 깊이를 기준으로 배경을 걸러낸다. 수치는 축소 도로에서 검증할 초깃값이다.
    ok = np.isfinite(z) & (z >= .15) & (z <= 10.)
    center = z[ok & (abs(2*u-x1-x2) < (x2-x1)/3) & (abs(2*v-y1-y2) < (y2-y1)/3)]
    if center.size < 9:
        return None
    ok &= abs(z - np.median(center)) <= .35
    if ok.sum() < max(24, z.size * .35):
        return None
    pixels = np.column_stack((u[ok], v[ok])).astype(float)
    xy = cv2.undistortPoints(pixels[:, None], k, d if d.any() else None)[:, 0]
    xyz = np.column_stack((xy, np.ones(len(xy)))) * z[ok, None]
    q, t = tf.rotation, tf.translation
    quat = [q.x, q.y, q.z, q.w]
    if not abs(hypot(*quat) - 1) < .001 or not all(map(isfinite, (t.x, t.y, t.z))):
        return None
    points = Rotation.from_quat(quat).apply(xyz) + [t.x, t.y, t.z]
    # map 바닥을 차체로 오인하지 않도록 지면과 높은 배경을 제외한다.
    points = points[(points[:, 2] > .015) & (points[:, 2] < .5), :2]
    if len(points) < max(24, z.size * .25) or not np.isfinite(points).all():
        return None
    low, high = np.percentile(points, [2, 98], axis=0)
    inner = points[((points >= low) & (points <= high)).all(axis=1)]
    if len(inner) < 16:
        return None
    (x, y), (w, h), angle = cv2.minAreaRect(inner.astype(np.float32))
    # 표면 한 줄이나 정사각형만 보이면 장축 방향과 중심을 신뢰할 수 없다.
    if not (.035 <= min(w, h) and 1.25*min(w, h) <= max(w, h) <= .75):
        return None
    yaw = (angle + (90 if h > w else 0)) * pi / 180
    if cos(yaw - forward) < 0:
        yaw += pi
    return (x, y, atan2(sin(yaw), cos(yaw))), ((x, y), (w, h), angle)


def candidates(tracks, road, depth, info, tf, forward):
    """같은 영상의 차량별 차로 차단과 사고 징후를 판정한다. 오염된 입력은 거절한다."""
    count = road['lane_count']
    if (type(count) is not int or count not in (2, 3) or road['road_visible'] is not True
            or road['reason'] != 'ok' or not number(forward) or abs(forward) > pi):
        return {}
    lanes = []
    for n in range(1, count+1):
        vertices = road['regions'].get(f'lane_{n}', [])
        if not vertices:
            continue
        poly = np.asarray(vertices)
        if (poly.ndim != 2 or poly.shape[1] != 2 or len(poly) < 3
                or poly.dtype.kind not in 'iu' or not ((poly >= 0) & (poly < [640, 480])).all()):
            return {}
        mask = np.zeros((480, 640), np.uint8)
        cv2.fillPoly(mask, [poly.astype(np.int32)], 1)
        lanes.append(mask)
    vehicles = {}
    seen = set()
    for item in tracks['tracks']:
        label, key = item['class'], item['track_id']
        if label not in ('vehicle', 'vehicle_crash', 'vehicle_rollover') or key is None:
            continue
        score, box = item['confidence'], item['box']
        if (type(key) is not int or key < 0 or key in seen or not number(score)
                or not 0 < score <= 1 or not isinstance(box, list) or not all(map(number, box))):
            return {}
        seen.add(key)
        x1, y1, x2, y2 = map(round, box)
        if not (0 < x1 < x2 < 640 and 0 < y1 < y2 < 480):
            continue
        result = footprint((x1, y1, x2, y2), depth, info, tf, forward)
        if not result:
            continue
        pose, rect = result
        # 2D 상자 겹침만으로 접촉을 단정하지 않는다. 차체 하단의 차로 폭 점유를 근사한다.
        rows = [lane[y2-1] for lane in lanes]
        # 화면 가장자리에서 잘린 차로 폭은 작은 차량도 차단으로 보일 수 있어 제외한다.
        blocked = any(not row[0] and not row[-1] and row.sum() >= 12
                      and row[x1:x2].sum() >= .5*row.sum()
                      and row[(x1+x2)//2] for row in rows)
        abnormal = label in ('vehicle_crash', 'vehicle_rollover') or abs(sin(pose[2]-forward)) >= .5
        vehicles[key] = pose, rect, score, blocked, abnormal
    found = {}
    for key, (pose, rect, score, blocked, abnormal) in vehicles.items():
        if not blocked:
            continue
        if abnormal:
            found[(key,)] = pose, score, 'abnormal_pose_and_lane_blocked'
            continue
        for other, (p, r, conf, _, _) in vehicles.items():
            if other == key or dist(p[:2], pose[:2]) < .05:
                continue
            # 서로 다른 차량의 평면 외접 사각형이 일부 겹칠 때만 접촉을 의심한다.
            kind, overlap = cv2.rotatedRectangleIntersection(rect, r)
            # 큰 중첩은 같은 차량의 중복 검출일 수 있어 접촉 근거로 쓰지 않는다.
            if (kind == cv2.INTERSECT_PARTIAL and overlap is not None
                    and cv2.contourArea(overlap) < .35 * min(w*h for w, h in (rect[1], r[1]))):
                found[(key, other)] = pose, min(score, conf), 'vehicle_contact_and_lane_blocked'
    return found


class Incident:
    """동일 차량의 연속 증거를 모아 실행당 한 번만 관제용 사전을 반환한다."""

    def __init__(self):
        """시간 역행·중복과 사건 재보고를 차단할 상태를 초기화한다."""
        self.last = 0.
        self.pending = {}
        self.reported = False

    def observe(self, stamp, now, found):
        """촬영 시각(초) 순서로 후보를 누적한다. 누락·지연 시 연속성을 끊는다."""
        if self.reported or not number(stamp) or not number(now) or not 0 < stamp <= now:
            self.pending.clear()
            return None
        if stamp <= self.last:
            return None
        # 10~15 Hz 입력 기준 3회 확인은 초기 설정이다. 0.5초 지연 예산을 넘지 않는다.
        if stamp - self.last > .15:
            self.pending.clear()
        self.last = stamp
        if now-stamp > .5:
            self.pending.clear()
            return None
        current = {}
        for key, (pose, score, reason) in sorted(found.items()):
            prev, n, why = self.pending.get(key, (pose, 0, reason))
            if (why != reason or dist(pose[:2], prev[:2]) > .10
                    or cos(pose[2]-prev[2]) < .94):
                n = 0
            current[key] = pose, n+1, reason
            if n+1 >= 3:
                timestamp = datetime.fromtimestamp(stamp, timezone.utc).isoformat(timespec='milliseconds')
                self.reported = True
                return dict(type='incident_detected', robot_id='R1', timestamp=timestamp,
                            segment_id='POC-SEG-01', event_type='ACCIDENT',
                            map_position=dict(zip(('x', 'y', 'yaw'), pose)),
                            confidence=score, decision_reason=reason)
        self.pending = current
        return None
