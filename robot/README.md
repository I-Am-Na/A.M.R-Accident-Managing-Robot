# Robot 파트 (AMR · Nav2 · Fail-Safe · Bridge)

> **실행 환경**: PC 1 (`R1`, `ROS_DOMAIN_ID=3`, `:11811`) / PC 2 (`R2`, `ROS_DOMAIN_ID=4`, `:11812`) · ROS 2 Jazzy + TurtleBot4 Standard × 2  
> **기준 문서**: [인터페이스 계약서 V1.1](../docs/interface-contract-v1.md) · [SDD 가이드](../docs/sdd-and-diagram-guide.md) · [공통 하네스](../AGENTS.md)

---

## 디렉토리 구조

```text
robot/
├── ros2_ws/src/
│   ├── amr_interfaces/   # 커스텀 ROS 2 msg/srv/action (Vision·AMR 합의 메시지)
│   ├── amr_bringup/      # r1_bringup.launch.py, r2_bringup.launch.py, 공통/개별 YAML
│   ├── amr_navigation/   # Nav2 파라미터, BT XML, patrol_and_deploy_node.py
│   ├── amr_bridge/       # amr_bridge_node.py (ROS 2 ↔ PC 3 WebSocket telemetry/명령)
│   └── amr_failsafe/     # failsafe_monitor_node.py (통신/저전압/AMCL 이상 → SAFE_HOLD)
├── maps/                 # 검수 승인된 공통 정적 지도(map.pgm/yaml) + 의미 지도(semantic_map.json)
└── scripts/              # Fast DDS Discovery Server 설정 및 도메인 실행 스크립트
```

## 고정 입출력 계약 (LOCKED)

- **입력 (ROS 2)**: `/scan`, `/odom`, `/battery_state`, `/dock_status`
- **입력 (PC 3 WS)**: `start_patrol`, `dispatch_emergency`, `evade_command`, `return_dock`, `safe_hold`, `recover_safe_hold`
- **출력 (ROS 2)**: `/initialpose`, `/amcl_pose`, `/navigate_to_pose`, `/dock`, `/undock`, `/cmd_vel`, `/cmd_audio`, `/hmi/display/message`, `/hmi/led`
- **출력 (PC 3 WS)**: `telemetry` (`≤ 0.2s` 주기), `mission_ack`

## 파트 개발 유의사항

1. 모든 `.py` 파일 최상단에 `AGENTS.md`의 **파일 상단 요약 주석**을 반드시 작성하세요.
2. `SAFE_HOLD` 진입 시 Nav2 Goal Cancel 후 `/cmd_vel = 0.0` 정지를 `≤ 1.0s` 내에 보장해야 합니다.
3. R2 후방 경계 배치(`2.00±0.10m`) 및 금지구역 최소 이격(`≥ 0.30m`) 조건은 주석으로 근거를 명확히 남기세요.
4. `vision/` 및 `web/` 디렉토리는 직접 수정하지 마세요.
