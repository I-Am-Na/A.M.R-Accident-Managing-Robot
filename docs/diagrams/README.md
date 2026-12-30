# A.M.R 설계 플로우 다이어그램 관리 가이드

실행 주체별 라운딩 스윔레인 스타일로 **L1(시스템 전체 플로우 · PM 관리)**과 **L2(파트별 상세 플로우 · 각 파트 작성)**를 일관되게 생성·관리하는 폴더입니다.

> **파트 간 입출력 기준**: [인터페이스 계약서 (Interface Contract V1.0)](../interface-contract-v1.md)

## 폴더 구조

```text
docs/
├── interface-contract-v1.md             # 파트 간 입출력 인터페이스 계약서 (PM 고정)
├── diagrams/
│   ├── README.md                        # 본 가이드
│   ├── render_flow.py                   # JSON → PNG 자동 렌더러 (Windows/Ubuntu 공용)
│   └── flows/
│       ├── system_overall_flow.json     # [L1 · PM] 시스템 전체 설계 플로우
│       ├── amr_nav2_flow.json           # [L2 · AMR] SLAM · Nav2 · 협업 배치 템플릿
│       ├── vision_pipeline_flow.json    # [L2 · Vision] 사고 · 접근 · 인원 · 2단계 택1 템플릿
│       └── monitoring_flow.json         # [L2 · 모니터링] PC 3 중앙통제 · UI · DB · 모의 119 템플릿
└── images/
    ├── amr_network_architecture.png     # PC 3대 통신 구조도
    ├── amr_system_design_flow.png       # [L1] 전체 설계 플로우 이미지
    ├── amr_part_nav2_flow.png           # [L2] AMR 파트 상세 플로우 이미지
    ├── amr_part_vision_flow.png         # [L2] Vision 파트 상세 플로우 이미지
    └── amr_part_monitoring_flow.png     # [L2] 시스템 모니터링 파트 상세 플로우 이미지
```

## 파트별 상세 플로우 작성 및 렌더링 방법

1. [interface-contract-v1.md](../interface-contract-v1.md)에서 본인 파트의 고정 입출력 토픽·JSON 스키마를 확인합니다.
2. `docs/diagrams/flows/` 아래 본인 파트 템플릿 JSON을 열어 `[작성]` 항목을 실제 구현 로직으로 채웁니다.
   * 고정 경계(토픽명, WebSocket 이벤트명, FSM 상태 문자열)는 임의 변경하지 말고, 변경이 필요하면 PM과 합의 후 계약서를 함께 갱신합니다.
   * `edges[].style`: `"dds_r1"`(파랑) | `"dds_r2"`(주황) | `"ws"`(보라) | `"rest"`(청록) | `"alert"`(빨강) | `"opt"`(점선 주황 · 2단계/검토 중)
3. 아래 명령으로 PNG 이미지를 생성합니다.

```bash
python docs/diagrams/render_flow.py docs/diagrams/flows/amr_nav2_flow.json
python docs/diagrams/render_flow.py docs/diagrams/flows/vision_pipeline_flow.json
python docs/diagrams/render_flow.py docs/diagrams/flows/monitoring_flow.json
```

> **필수 패키지**: `pillow` (`pip install pillow`)
