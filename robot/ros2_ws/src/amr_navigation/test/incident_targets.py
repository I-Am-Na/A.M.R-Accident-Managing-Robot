"""
===============================================================================
[파일 역할] 사고 차량의 map 자세와 길이에서 두 로봇의 배치 목표와 시선을 계산한다.
[소속 파트] robot / amr_navigation / test, 관제 모의 시험용 목표 산출 함수
[핵심 로직] 차체 축과 갓길 방향 산출 → 앞뒤 배치 → 차량·후속 차량 방향 정렬
[입출력 계약] 차량 중심 x·y(m), yaw(rad), 차체 길이와 갓길 편차(m)를 받는다.
             결과는 dispatch_emergency의 target_pose에 넣을 x, y, yaw다.
[의존성/참고] SDD §4.3, 계약 V1.1 §3.1, Python 표준 라이브러리
[실행 조건] 직선 도로에서 차체 전방과 주행 방향이 같다고 가정한다.
             금지구역과 접근 경로의 안전성은 이 함수에서 판정하지 않는다.
===============================================================================
"""

import math


def incident_targets(x, y, yaw, length, shoulder_offset, front_gap):
    """차량 중심 기준 R1·R2 목표를 반환한다. 왼쪽 편차가 양수이며 잘못된 치수는 거절한다."""
    if (
        not all(
            type(v) in (int, float) and math.isfinite(v)
            for v in (x, y, yaw, length, shoulder_offset, front_gap)
        )
        or length <= 0
        or front_gap <= 0
    ):
        raise ValueError("사고 차량 자세와 거리 설정을 확인하세요.")
    dx, dy = math.cos(yaw), math.sin(yaw)
    # 진행축의 왼쪽 법선은 (-dy, dx)다. 갓길 방향이 바뀌면 편차의 부호만 바뀐다.
    sx, sy = x - shoulder_offset * dy, y + shoulder_offset * dx
    ahead = length / 2 + front_gap
    # SDD의 후단 2.00±0.10 m는 차체 중심에서 후면까지의 반 길이를 더해 적용한다.
    behind = length / 2 + 2.0
    x1, y1 = sx + ahead * dx, sy + ahead * dy
    return {
        "R1": {"x": x1, "y": y1, "yaw": math.atan2(y - y1, x - x1)},
        "R2": {"x": sx - behind * dx, "y": sy - behind * dy, "yaw": math.atan2(-dy, -dx)},
    }
