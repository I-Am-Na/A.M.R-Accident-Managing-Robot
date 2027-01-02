"""
===============================================================================
[파일 역할]    학습된 모델(SegFormer-B0)로 영상을 배경/도로/갓길로 나눈다.
               빨간 선이 흐려 색으로 못 찾을 때 line_tracker_node가 보조로 쓴다.
[소속 파트]    robot
[핵심 로직]    1) 모델 폴더 읽기(GPU가 있으면 GPU) -> 2) 영상 크기·색 맞춤
               -> 3) 픽셀마다 종류별 확률 계산
[입출력 계약]  - Input : BGR 영상, 모델 폴더(config.json, model.safetensors)
               - Output: 종류(0 배경, 1 도로, 2 갓길)별 확률 배열 (토픽 발행 없음)
[의존성/참고]  torch, transformers(없으면 이 기능만 꺼진다), red_line.py, line_tracker_node.py
===============================================================================
"""

from pathlib import Path

import cv2
import numpy as np

ROAD, SHOULDER = 1, 2
# 모델에 넣는 영상 크기(px). 출력은 이 크기의 1/4이라 더 줄이면 경계가 거칠어진다.
INPUT_SIZE = 512
# SegFormer를 학습할 때 쓰는 ImageNet 평균과 표준편차(RGB).
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


class RoadSegmenter:
    """도로/갓길 영역 분할 모델. 모델이나 라이브러리에 문제가 있으면 만들 때 예외를 낸다."""

    def __init__(self, folder):
        """folder: 모델 폴더. 인터넷에서 내려받지 않고 이 폴더만 읽는다."""
        if not (Path(folder) / 'config.json').is_file():
            raise FileNotFoundError(f'{folder}에 모델(config.json)이 없습니다.')
        # 모델을 쓰지 않는 PC에서도 노드가 켜지도록 무거운 라이브러리는 여기서 읽는다.
        import torch
        from transformers import SegformerForSemanticSegmentation
        self._torch = torch
        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self._model = SegformerForSemanticSegmentation.from_pretrained(
            str(folder), local_files_only=True).eval().to(self.device)
        names = self._model.config.id2label
        if (names.get(ROAD), names.get(SHOULDER)) != ('road', 'shoulder'):
            raise ValueError(f'모델의 종류 순서가 다릅니다: {names}')
        # 첫 실행은 준비 때문에 0.5초쯤 걸려, 주행 중에 밀리지 않게 미리 한 번 돌린다.
        self.segment(np.zeros((8, 8, 3), np.uint8))

    def segment(self, bgr):
        """BGR 영상의 종류별 확률(3 x 높이 x 너비, 영상과 같은 크기)을 반환한다."""
        torch = self._torch
        rgb = cv2.resize(bgr, (INPUT_SIZE, INPUT_SIZE))[:, :, ::-1].astype(np.float32) / 255.0
        tensor = torch.from_numpy(((rgb - MEAN) / STD).transpose(2, 0, 1)[None].copy())
        with torch.inference_mode():
            logits = self._model(tensor.to(self.device)).logits
            # 종류를 고른 뒤가 아니라 점수를 키워야 경계가 계단처럼 깨지지 않는다.
            logits = torch.nn.functional.interpolate(
                logits, bgr.shape[:2], mode='bilinear', align_corners=False)
            return logits[0].softmax(0).cpu().numpy()
