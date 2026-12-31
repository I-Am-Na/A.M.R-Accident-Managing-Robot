"""
===============================================================================
[파일 역할]    빨간 갓길 선, 흰 점선, 갈색 벽으로 바닥 위의 점이 몇 차로인지 계산한다. (ROS 통신 없음)
[소속 파트]    vision
[핵심 로직]    1) 흰 점선과 빨간 선 검출 -> 2) 나란한 선이 모이는 소실점과 옆 거리 추정
               -> 3) 빨간 선에서 떨어진 거리로 차로 번호 결정
               빨간 선이 안 보이면 점선 두 줄 또는 벽에서부터 센다.
               교차로처럼 한 방향으로 셀 수 없으면 답하지 않는다.
[입출력 계약]  - Input : 640x480 BGR 영상(바닥만 남긴 것), 도로·갓길 분할 그림
               - Output: Lanes(차로 수, 점/상자의 차로 번호). 번호 1이 벽 쪽, 0은 갓길, None은 모름
[의존성/참고]  OpenCV, numpy, road_perception.py
===============================================================================
"""

import cv2
import numpy as np

F = 740.0          # 초점거리(px). F, HORIZON, LANE은 640x480 실제 영상에서 잰 값이라 카메라 설정이나 높이가 바뀌면 다시 재야 함
HORIZON = 235.0    # 눈높이 선의 세로 위치(px)
LANE = {3: 1.25, 2: 1.36}       # 차로 폭 / 카메라 높이. 키는 구간의 차로 수(3차로, 2차로). 2차로 값은 표본이 적어 실기 확인 필요
W, H = 640, 480
WALL = {3: 3.05, 2: 2.05}       # 빨간 선에서 벽 아래쪽 선까지 (차로 수)
TURN = np.radians(np.arange(-89.9, 89.91, 0.2))     # 카메라가 도로 방향에서 돌아간 각도 후보. 벽을 똑바로 보는 자세까지 포함
U = W / 2 + F * np.tan(TURN)                        # 그때의 소실점 가로 위치
MIN = 1.6          # near를 줄 때 필요한 점선 점수
COS = np.cos(TURN)


def find_marks(img, boxes=()):
    """-> 하얀 점선 조각 [(x1,y1,x2,y2)], 빨간 선 위의 점 (x, y) 또는 None. boxes는 차·사람 자리라서 제외."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    h, s, v = [c.astype(int) for c in cv2.split(hsv)]
    skip = np.zeros((H, W), bool)
    skip[:int(HORIZON) + 17] = True
    for b in boxes:
        x1, y1, x2, y2 = [int(q) for q in b]
        skip[max(0, y1 - 4):y2 + 5, max(0, x1 - 6):x2 + 6] = True
    base = cv2.blur(v.astype(np.float32), (61, 15))
    white = ((v - base > 22) & (s < 45) & (v > 130) & ~skip).astype(np.uint8)
    dash = []
    n, lab, st, _ = cv2.connectedComponentsWithStats(white)
    for i in range(1, n):
        if st[i, 4] < 25:
            continue
        x0, y0, w0, h0 = st[i, :4]
        y, x = np.nonzero(lab[y0:y0 + h0, x0:x0 + w0] == i)
        p = np.stack([x + x0, y + y0], 1).astype(np.float32)
        a, b = sorted(cv2.minAreaRect(p)[1])
        if b < 10 or b < 2.2 * max(a, 1):           # 길쭉한 것만. 바닥의 둥근 뚜껑은 여기서 빠짐
            continue
        c = p.mean(0)
        d = np.linalg.eigh(np.cov((p - c).T))[1][:, 1]
        t = (p - c) @ d
        dash.append((*(c + d * t.min()), *(c + d * t.max())))
    y, x = np.nonzero(((h < 8) | (h > 170)) & (s > 60) & (v > 80) & ~skip)
    red = None
    if len(y) > 150:
        rng, best = np.random.default_rng(0), 150
        for _ in range(200):
            i, j = rng.integers(len(y), size=2)
            if abs(y[i] - y[j]) < 8:
                continue
            a = (x[i] - x[j]) / (y[i] - y[j])
            q = abs(x - (a * (y - y[i]) + x[i])) < 5 * np.hypot(1, a)
            if q.sum() > best:
                best, red = q.sum(), (x[q].astype(float), y[q].astype(float))
    return np.array(dash, float).reshape(-1, 4), red


class Lanes:
    """한 장에서 찾은 차로. ok가 False면 믿지 말 것."""

    def __init__(self, ok=False, u=0.0, red=0.0, side=1, seen=(), red_seen=False, n=3):
        self.ok, self.u, self.red, self.side, self.seen, self.red_seen, self.n = ok, u, red, side, seen, red_seen, n     # n: 차로 수

    def offset(self, x, y):
        """바닥 위의 점이 빨간 선에서 도로 쪽으로 몇 차로만큼 떨어졌는지. 갓길 쪽이면 음수."""
        c = 1 / np.hypot(1, (self.u - W / 2) / F)
        return self.side * ((x - self.u) * c / (y - HORIZON) - self.red) / LANE[self.n]

    def number(self, k):
        """빨간 선에서 k차로 떨어진 곳의 차로 번호. 벽 쪽이 1차로"""
        return 0 if k < 0 else max(1, self.n - int(k)) if k < self.n + 0.3 else None

    def lane(self, x, y):
        """1, 2, 3 또는 0(갓길), None(알 수 없음)"""
        if not self.ok or y < HORIZON + 8:
            return None
        return self.number(self.offset(x, y))

    def car_lane(self, box, others=()):
        """탐지 상자의 차가 있는 차로. 상자 아래변은 카메라 쪽 옆면이라 차 폭의 절반(0.3차로)만큼 안쪽으로 봄."""
        x, y = (box[0] + box[2]) / 2, box[3]
        if not self.ok or y < HORIZON + 8 or y > H - 8:        # 화면 아래로 잘린 차는 바닥에 닿은 곳을 모름
            return None
        for o in others:                                       # 더 가까운 물체에 60% 넘게 가려지면 답하지 않음
            if o[3] > y + 2 and o[1] < y - 3 and min(o[2], box[2]) - max(o[0], box[0]) > 0.6 * (box[2] - box[0]):
                return None
        return self.number(self.offset(x, y) + 0.3)

    def line(self, k, y):
        """빨간 선에서 k차로 떨어진 선의 가로 위치"""
        return self.u + (self.red + self.side * k * LANE[self.n]) * np.hypot(1, (self.u - W / 2) / F) * (y - HORIZON)


def near_dash(k, n):
    """점선이 있어야 할 자리(빨간 선에서 1차로, 3차로 구간이면 2차로도)에 가까우면 1, 멀면 0"""
    return np.clip(1 - (np.minimum(abs(k - 1), abs(k - 2)) if n == 3 else abs(k - 1)) / 0.22, 0, 1)


def find_lanes(img, boxes=(), near=None, n=3):
    """near: 빨간 선이 안 보일 때 쓸, 이미 아는 로봇의 옆 위치 (방금 전 결과의 abs(red)). 있으면 점선이 적어도 답할 수 있음."""
    dash, red = find_marks(img, boxes)
    if red is None and len(dash) < 2:
        return Lanes(n=n)
    best = (0.0, None)
    a = (dash[:, 0, None] - U) * COS / (dash[:, 1, None] - HORIZON)
    b = (dash[:, 2, None] - U) * COS / (dash[:, 3, None] - HORIZON)
    size = np.minimum(np.hypot(dash[:, 2] - dash[:, 0], dash[:, 3] - dash[:, 1]) / 30, 1.5)[:, None]
    mid, fit = (a + b) / 2, size * np.clip(1 - abs(a - b) / 0.35, 0, 1)      # 소실점을 향하는 조각만 점수
    if red is not None:
        q = np.linspace(red[1].min(), red[1].max(), 8)
        px = np.array([np.median(red[0][abs(red[1] - k) <= max(3, np.ptp(red[1]) / 14)]) if (abs(red[1] - k) <= max(3, np.ptp(red[1]) / 14)).any() else np.nan for k in q])
        r = (px[:, None] - U) * COS / (q[:, None] - HORIZON)
        cand = [np.nanmedian(r, 0)]
        rfit = 3 * np.clip(1 - np.nanstd(r, 0) / 0.15, 0, 1)
    else:
        grid = np.arange(-3, 3.01, 0.05) if near is None else np.concatenate([q * np.arange(near - 0.15, near + 0.151, 0.03) for q in (1, -1)])
        cand, rfit = [np.full(len(U), c) for c in grid], 0.0
    for c in cand:
        for side in (1, -1):
            if red is None and side * c[0] < 0.15:      # 빨간 선이 안 보이면 카메라가 갓길에 있다고 봄
                continue
            k = side * (mid - c) / LANE[n]
            hits = near_dash(k, n)
            total = (fit * hits).sum(0) + rfit
            i = int(total.argmax())
            if total[i] > best[0]:
                hit = (fit * hits)[:, i] > 0.15
                best = total[i], (U[i], c[i], side, tuple(sorted({int(round(z)) for z in k[hit, i]})), int(hit.sum()))
    score, m = best
    if m is None:
        return Lanes(n=n)
    u, c, side, seen, hit = m
    ok = hit >= 2 and score >= 3 if red is not None else set(seen) >= {1, 2} and score >= 2 if near is None else hit >= 2 and score >= MIN
    return Lanes(ok, u, c, side, seen, red is not None, n)


def wall_edge(img, seg):
    """도로·갓길 그림(0이 배경)과 원본 사진 -> 바닥이 끝나는 곳 중 바로 위가 갈색 벽인 점들 (x들, y들). 차 아래변은 빠짐."""
    g = seg > 0
    top = g.argmax(0)
    x = np.nonzero(g.any(0) & (top > HORIZON + 8) & (top < H - 20))[0]
    hsv, ok = cv2.cvtColor(cv2.blur(img, (5, 5)), cv2.COLOR_BGR2HSV), np.ones(len(x), bool)
    for up in (8, 16, 24):
        h, s, v = hsv[top[x] - up, x].T.astype(int)
        ok &= (h >= 6) & (h <= 24) & (s > 35) & (s < 150) & (v > 70)
    return x[ok], top[x][ok].astype(float)


def find_walls(x, y, n=3):
    """벽 아래쪽 점들 -> 긴 직선들 [(x들, y들)]. 끝 벽이나 반대쪽 벽도 섞이므로 점선과 맞는 것을 골라 써야 함."""
    x, y, rng, out = x[::4], y[::4], np.random.default_rng(0), []
    for _ in range(n):
        if len(x) < 12:
            break
        i, j = rng.integers(len(x), size=(2, 400))
        i, j = i[abs(x[i] - x[j]) >= 30], j[abs(x[i] - x[j]) >= 30]
        if not len(i):
            break
        a = (y[i] - y[j]) / (x[i] - x[j])
        near = abs(y - (a[:, None] * (x - x[i][:, None]) + y[i][:, None])) < 2.5
        q = near[near.sum(1).argmax()]
        if q.sum() < 12:
            break
        out.append((x[q].astype(float), y[q]))
        x, y = x[~q], y[~q]
    return out


def touches_wall(ln, x, y):
    """빨간 선이 없을 때 번호가 한 칸 밀렸는지 검사: 바닥이 빨간 선에서 WALL만큼 떨어진 벽까지 이어져야 함. 벽이 안 보이면 통과."""
    return len(x) < 40 or np.percentile(ln.offset(x, y), 95) > WALL[ln.n] - 0.45      # 벽이 끊긴 곳은 더 멀 수 있음


def from_wall(img, wx, wy, n=3):
    """빨간 선이 안 보일 때: 벽에서부터 점선을 세어 차로를 정함 (벽 - 1차로 - 점선 - 2차로 - 점선 - 3차로)."""
    dash, _ = find_marks(img)
    best = (0.0, None)
    a = (dash[:, 0, None] - U) * COS / (dash[:, 1, None] - HORIZON)
    b = (dash[:, 2, None] - U) * COS / (dash[:, 3, None] - HORIZON)
    size = np.minimum(np.hypot(dash[:, 2] - dash[:, 0], dash[:, 3] - dash[:, 1]) / 30, 1.5)[:, None]
    mid, fit = (a + b) / 2, size * np.clip(1 - abs(a - b) / 0.35, 0, 1)
    for x, y in find_walls(wx, wy):
        i = np.linspace(0, len(x) - 1, 8).astype(int)
        r = (x[i][:, None] - U) * COS / (y[i][:, None] - HORIZON)
        wfit = np.clip(1 - r.std(0) / 0.25, 0, 1) * min(len(x) / 40, 1.5)
        side = np.sign(np.median(r, 0))
        c = np.median(r, 0) - side * WALL[n] * LANE[n]
        k = side * (mid - c) / LANE[n]
        hits = fit * near_dash(k, n)
        total = np.where((wfit > 0.2) & (side * c > 0.15), hits.sum(0) + wfit, 0)      # 카메라는 갓길에 있다고 봄
        j = int(total.argmax())
        if total[j] > best[0]:
            hit = hits[:, j] > 0.15
            best = total[j], (U[j], c[j], int(side[j]), tuple(sorted({int(round(z)) for z in k[hit, j]})), int(hit.sum()))
    score, m = best
    if m is None:
        return Lanes(n=n)
    return Lanes(m[4] >= 2 and score >= 2, *m[:4], n=n)


def crossing(ln, img):
    """교차로처럼 한 방향으로 셀 수 없는 곳인지. 빨간 선이 건너편에 있거나, 빨간 선 없이 다른 방향 점선이 섞여 있음"""
    if ln.red_seen:
        return abs(ln.red) > 4
    d, _ = find_marks(img)
    d = d[np.minimum(d[:, 1], d[:, 3]) > HORIZON + 20]
    a, b = ln.offset(d[:, 0], d[:, 1]), ln.offset(d[:, 2], d[:, 3])
    size = np.hypot(d[:, 2] - d[:, 0], d[:, 3] - d[:, 1])
    other = (size > 18) & (abs(a - b) > 0.35) & (np.maximum(a, b) < ln.n + 0.2) & (np.minimum(a, b) > -0.1)
    return size[other].sum() > 0.1 * size.sum()


def count_lanes(ln, img, wx, wy):
    """빨간 선이 보일 때 이 구간이 몇 차로인지. 3: 두 번째 점선이 있음, 2: 점선이 한 줄이고 벽이 가까움, None: 알 수 없음. ln은 n=3으로 찾은 것"""
    d, _ = find_marks(img)
    a, b = ln.offset(d[:, 0], d[:, 1]), ln.offset(d[:, 2], d[:, 3])
    k = ((a + b) / 2)[abs(a - b) < 0.25]
    one, two = (abs(k - 1) < 0.25).sum(), (abs(k - 2) < 0.25).sum()
    if two >= 2:
        return 3
    w = ln.offset(wx, wy)                           # 3차로 구간인데 차가 점선을 가린 것과 구분하려면 벽이 가까운 것까지 봐야 함
    close, far = ((w > 1.95) & (w < 2.5)).sum(), ((w >= 2.5) & (w < 3.5)).sum()
    return 2 if two == 0 and one >= 3 and close >= 40 and close > 3 * far else None
