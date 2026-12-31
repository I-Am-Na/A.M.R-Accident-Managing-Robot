"""
===============================================================================
[파일 역할] 정차한 R2의 정렬된 RGB와 깊이 영상으로 접근 속도와 TTC를 추정한다.
[소속 파트] 독립 Gazebo 시험 · PC 2 Vision 대역
[핵심 로직] 모형 앞면 분리 → 깊이 중앙값 → 시간에 따른 거리 기울기 → 위험 기준 적용
[입출력 계약] RGB, 깊이(m), 카메라 내부 파라미터, 센서 시각(s)을 받는다.
             거리·접근 속도·TTC·TTE와 판정 사유를 반환한다.
[의존성/참고] OpenCV, NumPy, SDD WARN, 계약 V1.1 §3
[실행 조건] 고정한 R2, 직선 트랙, 전면이 빨간 시험 차량 한 대만 대상으로 한다.
===============================================================================
"""

from collections import deque

import cv2
import numpy as np

# 카메라 원점이 베이스 중심보다 59.6 mm 뒤에 있다. 전방 외곽은 시험 반경 18 cm로 근사한다.
CAMERA_BACK = 0.0596
FRONT = 0.18
# TTE의 경계는 계약에 명시되지 않았다. 이번 모의 시험은 R2 중심보다 2 m 뒤의 사고차 후단을 쓴다.
ZONE_BEHIND_R2 = 2.0


def front_face(bgr, depth, fx, cx):
    """빨간 전면의 크기와 깊이 일관성을 점검한다. 도색선과 잘못된 깊이는 버린다."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 145, 65), (10, 255, 255)) | cv2.inRange(
        hsv, (170, 145, 65), (179, 255, 255)
    )
    # 헤드라이트와 JPEG 색 번짐으로 분리된 전면의 위아래 조각을 잇는다.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 1), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    for j in sorted(range(1, n), key=lambda k: -stats[k, 4]):
        x, y, w, h, count = map(int, stats[j])
        if count < 65 or count < 0.20 * w * h:
            continue
        z = depth[y : y + h, x : x + w][labels[y : y + h, x : x + w] == j]
        z = z[np.isfinite(z) & (z > 0.2) & (z < 7.8)]
        if len(z) < count * 0.65:
            continue
        distance = float(np.median(z))
        quality = float(np.count_nonzero(abs(z - distance) < 0.035) / count)
        if quality < 0.50:
            continue
        # 사선 관측에서는 앞면과 옆면의 색이 같아도 깊이가 다르다. 앞면 픽셀로만 중심을 정한다.
        patch = depth[y : y + h, x : x + w]
        lines, cols = np.where(
            (labels[y : y + h, x : x + w] == j) & (abs(patch - distance) < 0.012)
        )
        if len(cols) < count * 0.35:
            continue
        x += int(cols.min())
        y += int(lines.min())
        w = int(np.ptp(cols)) + 1
        h = int(np.ptp(lines)) + 1
        if not 0.20 < w * distance / fx < 0.35 or not 1.4 < w / h < 3.6:
            continue
        lateral = (x + w / 2 - cx) * distance / fx
        return {
            "box": [x, y, w, h],
            "range_m": distance,
            "gap_m": distance - CAMERA_BACK - FRONT,
            "lateral_m": lateral,
            "confidence": quality,
        }
    return None


class Approach:
    """하나의 차량이 같은 경로로 연속 접근할 때만 충돌 시간을 산출한다."""

    def __init__(self):
        """최근 6개 시간·거리 표본을 보관한다."""
        self.samples = deque(maxlen=6)

    def update(self, t, face):
        """프레임 누락·측정 점프 시 이력을 비운다. 정지·이탈 시 시간은 미정으로 둔다."""
        row = {
            "sim_s": t,
            "speed_mps": None,
            "ttc_sec": None,
            "tte_sec": None,
            "risk": False,
        }
        if face is None or abs(face["lateral_m"]) > FRONT + 0.145:
            self.samples.clear()
            return dict(row, **(face or {}), state="adjacent" if face else "missing")
        row.update(face)
        gap = face["gap_m"]
        if self.samples:
            dt = t - self.samples[-1][0]
            if not 0 < dt <= 0.25 or abs(gap - self.samples[-1][1]) > 0.06 + dt * 2:
                self.samples.clear()
        self.samples.append((t, gap))
        if len(self.samples) < 5 or t - self.samples[0][0] < 0.35:
            return dict(row, state="tracking")
        times, values = np.asarray(self.samples).T
        times = times - times.mean()
        speed = -float(times @ values / (times @ times))
        row["speed_mps"] = speed
        if speed < 0.05 or values[-2] - values[-1] < 0.002:
            return dict(row, state="stopped")
        row["ttc_sec"] = max(0.0, gap) / speed
        row["tte_sec"] = max(0.0, gap + FRONT + ZONE_BEHIND_R2) / speed
        row["risk"] = row["ttc_sec"] <= 3.0 or row["tte_sec"] <= 5.5
        return dict(row, state="risk" if row["risk"] else "approaching")
