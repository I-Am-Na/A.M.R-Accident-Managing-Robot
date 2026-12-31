"""
===============================================================================
[파일 역할]    RT-DETRv2-S로 차와 사람을 찾고 ByteTrack으로 같은 물체에 같은 번호를 붙인다. (ROS 통신 없음)
[소속 파트]    vision
[핵심 로직]    1) 영상 -> 모델 입력 -> 2) 네모와 종류 해석 -> 3) 같은 차를 두 번 잡은 것 제거
               -> 4) 추적 번호 부여
               종류: 0 vehicle, 1 vehicle_crash, 2 vehicle_rollover, 3 person
[입출력 계약]  - Input : BGR 영상 (640x480에서 학습)
               - Output: [(추적 번호 또는 None, 종류 번호, 확신, (x1, y1, x2, y2))] 화면 좌표(px)
[의존성/참고]  torch, transformers(RT-DETRv2), ultralytics(ByteTrack만 사용), 가중치는 vision/models (커밋 금지)
===============================================================================
"""

import cv2
import numpy as np

CLASSES = ("vehicle", "vehicle_crash", "vehicle_rollover", "person")
SIZE = 640         # 학습할 때와 같은 모델 입력 크기(px)
PERSON = 3


def to_input(img):
    """BGR 영상 -> 모델 입력 (3, SIZE, SIZE), 0~1. 학습 때처럼 비율을 맞추지 않고 늘림"""
    x = cv2.resize(img, (SIZE, SIZE), interpolation=cv2.INTER_LINEAR)[:, :, ::-1]
    return x.transpose(2, 0, 1).astype(np.float32) / 255


def decode(logits, boxes, w, h, conf):
    """한 장의 모델 출력 -> [(종류, 확신, (x1, y1, x2, y2))]. 후보 하나에는 가장 높은 종류 하나만 줌"""
    s, c = logits.float().sigmoid().max(-1)
    k = s >= conf
    b = boxes[k].float().cpu().numpy()
    xy = np.c_[b[:, :2] - b[:, 2:] / 2, b[:, :2] + b[:, 2:] / 2] * [w, h, w, h]
    xy = xy.clip(0, [w, h, w, h])
    return [(int(i), float(q), tuple(map(float, z))) for i, q, z in zip(c[k].tolist(), s[k].tolist(), xy)]


def iou(a, b):
    """두 네모가 겹친 정도 0~1"""
    i = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1]))
    return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i + 1e-9)


def dedupe(dets, limit=0.7):
    """같은 차를 vehicle과 vehicle_crash로 두 번 잡은 경우 확신이 높은 쪽만 남김. 사람은 사람끼리만 비교"""
    keep = []
    for d in sorted(dets, key=lambda q: -q[1]):
        if all((d[0] == PERSON) != (e[0] == PERSON) or iou(d[2], e[2]) < limit for e in keep):
            keep.append(d)
    return keep


class VehicleDetector:
    """영상 한 장씩 넣으면 추적 번호가 붙은 네모를 돌려줌. 추적 기록이 섞이지 않게 카메라마다 하나씩 만들 것"""

    def __init__(self, weights, conf=0.40, low_conf=0.10, device=None):
        """weights: 학습한 RT-DETRv2 폴더(config.json, model.safetensors). 없으면 OSError로 시작하지 않음.

        conf: 결과로 내보낼 최소 확신. low_conf: 이미 추적 중인 물체를 놓치지 않으려고 추적에만 쓰는 낮은 기준
        """
        import torch
        from transformers import AutoModelForObjectDetection
        self.conf, self.low_conf = conf, low_conf
        self.dev = device or ("cuda" if torch.cuda.is_available() else "cpu")
        half = self.dev.startswith("cuda")          # CPU는 반정밀도 계산이 느리거나 안 되는 연산이 있음
        self.model = AutoModelForObjectDetection.from_pretrained(
            weights, dtype=torch.float16 if half else torch.float32, local_files_only=True).to(self.dev).eval()
        names = self.model.config.id2label
        if tuple(names[i] for i in sorted(names)) != CLASSES:
            raise ValueError(f"모델의 종류 {list(names.values())}가 {list(CLASSES)}와 다릅니다.")
        self.reset()

    def reset(self):
        """추적 번호를 처음부터 다시 매김"""
        from ultralytics.trackers.byte_tracker import BYTETracker
        from ultralytics.utils import YAML, IterableSimpleNamespace
        from ultralytics.utils.checks import check_yaml
        args = {**YAML.load(check_yaml("bytetrack.yaml")), "track_high_thresh": self.conf,
                "new_track_thresh": self.conf, "track_low_thresh": self.low_conf}
        self.tracker = BYTETracker(IterableSimpleNamespace(**args))

    def detect(self, img, conf=None):
        """-> [(종류, 확신, (x1, y1, x2, y2))]. 추적 없이 한 장만 봄"""
        import torch
        h, w = img.shape[:2]
        with torch.inference_mode():
            x = torch.from_numpy(to_input(img))[None].to(self.model.device, self.model.dtype)
            o = self.model(pixel_values=x)
        return dedupe(decode(o.logits[0], o.pred_boxes[0], w, h, self.conf if conf is None else conf))

    def track(self, img):
        """-> [(추적 번호 또는 None, 종류, 확신, (x1, y1, x2, y2))]. 추적이 막 시작된 물체는 번호가 None"""
        from ultralytics.engine.results import Boxes
        d = self.detect(img, self.low_conf)
        a = np.array([[*b, s, c] for c, s, b in d], np.float32).reshape(-1, 6)
        ids = {int(t[7]): int(t[4]) for t in self.tracker.update(Boxes(a, img.shape[:2]), img)}
        return [(ids.get(i), c, s, b) for i, (c, s, b) in enumerate(d) if s >= self.conf]
