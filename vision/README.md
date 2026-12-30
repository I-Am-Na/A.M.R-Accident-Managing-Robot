# Vision 파트 (AI 인지 · 추적 · 인원 카운트 · 스트리밍)

> **실행 환경**: PC 1 (`R1` GPU Vision, `ROS_DOMAIN_ID=3`) / PC 2 (`R2` 경량 Vision, `ROS_DOMAIN_ID=4`)  
> **기준 문서**: [인터페이스 계약서 V1.1](../docs/interface-contract-v1.md) · [SDD 가이드](../docs/sdd-and-diagram-guide.md) · [공통 하네스](../AGENTS.md)

---

## 디렉토리 구조

```text
vision/
├── ros2_ws/src/
│   ├── vision_common/    # 카메라 수신, OpenCV Fallback, 스냅샷 REST/MJPEG 송출 유틸
│   ├── vision_r1/        # PC 1: RT-DETRv2-S + ByteTrack, accident_detector, person_counter, road_observation, stage2
│   └── vision_r2/        # PC 2: 경량 추적, rear_approach_tracker(TTC/TTE), rear_risk_node
├── configs/              # 모델 임계치, 차로/갓길 ROI, 카메라 캘리브레이션 YAML
├── models/               # 모델 가중치 저장 (.pt/.onnx/.engine — Git 커밋 금지)
└── tests/                # 녹화 영상/이미지 기반 오프라인 단위 테스트
```

## 고정 입출력 계약 (LOCKED)

- **입력 (ROS 2)**: `/oakd/rgb/image_raw/compressed` (640×480, 10~15fps), *(선택)* `/oakd/stereo/image_raw`, `/oakd/camera_info`
- **입력 (PC 3 WS)**: `evade_command` (R1 인원 확인 및 대피 경로 안전 판정 트리거)
- **내부 토픽**:
  - PC 1: `/robot1/vision/metric_tracks`, `/robot1/vision/road_observation`
  - PC 2: `/robot2/vision/metric_tracks`, `/robot2/vision/risk_event`
- **출력 (PC 3 WS/REST/HTTP)**: `incident_detected`, `evade_signal` (`≤ 0.5s` 최우선), `person_count` (`≤ 1.5s`), `POST /api/events/snapshot`, MJPEG `GET /stream/{robot_id}`

## 파트 개발 유의사항

1. 모든 `.py` 파일 최상단에 `AGENTS.md`의 **파일 상단 요약 주석**을 반드시 작성하세요.
2. 추론 지연 `> 0.5s` 또는 조명 불량 시 OpenCV Fallback 또는 `person_count: null, is_unknown: true, evac_path_safe: false` 안전 반환을 반드시 구현하세요.
3. `EMERGENCY` 진입 시 2단계 평시 추론은 `≤ 2.0s` 내 즉시 중단되어야 합니다.
4. `SUSPECTED_DUI` 이벤트의 `decision_reason`에는 졸음·부주의·고장 가능성을 병기해야 합니다(음주 확정 표기 금지).
5. 모델 가중치(`.pt`, `.onnx`, `.engine`)는 절대 Git에 커밋하지 마세요.
