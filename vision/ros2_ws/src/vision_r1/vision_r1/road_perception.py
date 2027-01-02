"""
===============================================================================
[파일 역할]    SegFormer(도로·갓길)와 lane_lines(차로)를 합쳐 한 장의 판단을 만든다. (ROS 통신 없음)
[소속 파트]    vision
[핵심 로직]    1) SegFormer로 도로·갓길 분할 -> 2) 바닥만 남겨 차로 계산 -> 3) 둘이 맞는지 검사
               OK       도로·갓길과 차로를 모두 믿을 수 있음
               SEG_ONLY 도로·갓길만 믿을 수 있음 (모퉁이, 교차로, 켠 직후)
               UNKNOWN  벽만 보이거나 둘이 서로 다름
[입출력 계약]  - Input : 640x480 BGR 영상, 찍은 시각(초)
               - Output: (상태, 분할 그림, Lanes), regions()는 차로·갓길 영역(화면 좌표 다각형)
[의존성/참고]  torch, transformers(SegFormer-B0), lane_lines.py, 가중치는 vision/models (커밋 금지)
===============================================================================
"""

import cv2
import numpy as np
import torch

from vision_r1 import lane_lines as L

AGREE = 0.95       # 도로·갓길 판단이 이만큼 같아야 믿음
MIN_AREA = 200     # 이보다 작은(px) 영역은 잡음으로 보고 내보내지 않음
FORGET = 3.0       # 빨간 선이 이만큼(초) 안 보이면 모퉁이를 돈 것으로 보고 차로 수를 잊음


def to_input(img):
    """BGR 영상 -> 모델 입력 (3, 480, 640). 평균과 표준편차는 SegFormer 사전학습(ImageNet) 값"""
    x = img[:, :, ::-1].astype(np.float32) / 255
    return ((x - [0.485, 0.456, 0.406]) / [0.229, 0.224, 0.225]).transpose(2, 0, 1).astype(np.float32)


@torch.inference_mode()
def predict(model, x):
    """모델 입력 묶음 -> 픽셀마다 번호(0 배경, 1 도로, 2 갓길)"""
    o = model(pixel_values=x).logits.float()
    return torch.nn.functional.interpolate(o, size=x.shape[-2:], mode="bilinear", align_corners=False).argmax(1).cpu().numpy()


def outline(mask):
    """영역 그림(bool) -> 가장 큰 덩어리의 꼭짓점 [[x, y], ...]. 너무 작으면 None"""
    found, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    big = max(found, key=cv2.contourArea, default=None)
    if big is None or cv2.contourArea(big) < MIN_AREA:
        return None
    return cv2.approxPolyDP(big, 2.0, True).reshape(-1, 2).tolist()


def regions(state, seg, lanes):
    """Road의 결과 -> {이름: 꼭짓점}. 640x480 화면 좌표이고 왼쪽 위가 (0, 0).

    lane_1~3은 계산한 영역이라 차에 가려진 바닥도 포함 (차 아래변으로 차로를 정할 때 쓰기 위함).
    road와 shoulder는 실제로 보이는 바닥. 차로를 모르면 road와 shoulder만, 판단을 못 했으면 비어 있음
    """
    if state not in ("OK", "SEG_ONLY"):
        return {}
    masks = {"road": seg == 1, "shoulder": seg == 2}
    if state == "OK":
        top = int(L.HORIZON) + 9                    # 눈높이보다 위에는 바닥이 없음
        yy, xx = np.mgrid[top:L.H, :L.W]
        k = lanes.offset(xx, yy)
        for i in range(lanes.n):
            m = np.zeros(seg.shape, bool)
            m[top:] = (k >= i) & (k < i + 1)
            masks[f"lane_{lanes.n - i}"] = m
    out = {name: outline(m) for name, m in masks.items()}
    return {name: p for name, p in out.items() if p}


class Road:
    """영상 한 장씩 넣으면 도로·갓길과 차로를 돌려줌. 카메라마다 하나씩 만들 것 (차로 수를 기억하기 때문)"""

    def __init__(self, weights, device=None):
        """weights: 학습한 SegFormer 폴더(config.json, model.safetensors). 없으면 OSError로 시작하지 않음"""
        from transformers import SegformerForSemanticSegmentation
        self.dev = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.model = SegformerForSemanticSegmentation.from_pretrained(weights, local_files_only=True).to(self.dev).eval()
        self.n = 3                                  # 지금 구간의 차로 수. 빨간 선이 보일 때 알아내고 그 뒤로 기억함
        self.sure, self.miss, self.t = False, 0, 0    # 차로 수를 확실히 알아낼 때까지는 번호를 말하지 않음 (켰을 때, 모퉁이를 돌았을 때)
        self.near = None                            # 빨간 선이 마지막으로 보였을 때의 로봇 옆 위치

    def __call__(self, img, t=None):
        """640x480 BGR -> (상태, 바닥 번호 그림, Lanes). 번호: 0 배경, 1 도로, 2 갓길. t: 찍은 시각(초). 없으면 1초에 10장으로 봄"""
        dt = 0.1 if t is None else max(0, t - self.t) if self.t else 0
        self.t, self.miss = t or 0, self.miss + dt
        seg = predict(self.model, torch.from_numpy(to_input(img))[None].to(self.dev))[0]
        if (seg > 0).mean() < 0.03:
            return "UNKNOWN", seg, L.Lanes()
        floor = img.copy()                          # 차와 사람의 흰 부분을 점선으로 착각하지 않게 바닥만 남김
        floor[cv2.dilate((seg == 0).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0] = 110
        ln = L.find_lanes(floor)
        wall = L.wall_edge(img, seg)
        self.sure = self.sure and self.miss < FORGET
        if ln.red_seen:
            self.miss = 0
        if ln.ok and L.crossing(ln, floor):
            return "SEG_ONLY", seg, L.Lanes(n=self.n)
        if ln.ok:                                   # 빨간 선 없이 점선 두 줄이 맞게 보이면 3차로 구간
            n = L.count_lanes(ln, floor, *wall) if ln.red_seen else 3 if L.touches_wall(ln, *wall) else None
            self.n, self.sure = n or self.n, self.sure or bool(n)
        if self.n == 2:
            ln = L.find_lanes(floor, n=2)
        if not ln.red_seen:                         # 빨간 선이 없으면 벽까지의 거리가 맞는 답만 씀
            tries = [lambda: ln, lambda: L.from_wall(floor, *wall, self.n)]
            if self.near is not None:
                tries.append(lambda: L.find_lanes(floor, (), self.near, self.n))
            ln = next((t for t in (f() for f in tries) if t.ok and L.touches_wall(t, *wall) and not L.crossing(t, floor)), L.Lanes(n=self.n))
        if not ln.ok or not self.sure:
            return "SEG_ONLY", seg, ln
        yy, xx = np.mgrid[270:480:6, 0:640:6]
        p, k = seg[yy, xx], ln.offset(xx, yy)
        use = (p > 0) & (abs(k) > 0.12)             # 빨간 선 바로 옆은 비교하지 않음
        same = ((k < 0) == (p == 2))[use].mean() if use.any() else 0
        if same < AGREE:
            return "UNKNOWN", seg, ln
        if ln.red_seen:
            self.near = abs(ln.red)
        return "OK", seg, ln
