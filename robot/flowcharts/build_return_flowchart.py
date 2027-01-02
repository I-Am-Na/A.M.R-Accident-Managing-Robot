#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    사고 종료 후 관제 승인 기반 복귀·도킹·순찰 재개 플로우차트(1장) 생성
[소속 파트]    robot
[핵심 로직]    1) DOT로 단계별 묶음·분기 정의 -> 2) Graphviz로 PNG 렌더링
[입출력 계약]  - Input : 없음 (흐름 정의는 본 파일의 DOT)
               - Output: 같은 폴더의 return_to_patrol_flowchart.png
[의존성/참고]  Graphviz(dot), NanumGothic / SDD 3.1.1 FSM(HANDOVER·RETURN/DOCK),
               계약서 3.1(return_dock·start_patrol·mission_ack), 시나리오 S-06
               흐름 기준 코드: amr_navigation/return_dock_core.py, evac_evade_core.py,
               r2_warning.py, web/backend/app/api/routes.py (코드의 거절·예외 분기 포함)
               실행: python3 robot/flowcharts/build_return_flowchart.py
===============================================================================
"""

import subprocess
from pathlib import Path

OUT = Path(__file__).resolve().parent / "return_to_patrol_flowchart.png"

# 색 구분: 보라=관제(PC 3), 흰색/파랑=로봇, 주황 점선=문서에 기준이 없어 합의가 필요한 항목,
#          회색 메모=코드에 구현된 세부 판정 기준
DOT = r"""
digraph G {
  graph [label="사고 종료 후 관제 승인 기반 순찰 복귀 — R1 · R2 공통\n " labelloc=t fontsize=38
         fontname="NanumGothic Bold" bgcolor=white dpi=130 pad=0.5 nodesep=0.8 ranksep=0.5];
  node  [fontname="NanumGothic Bold" fontsize=19 penwidth=1.8 margin="0.28,0.16"
         shape=box style=filled fillcolor=white color="#475569"];
  edge  [fontname="NanumGothic Bold" fontsize=17 color="#475569" fontcolor="#1F2937" penwidth=1.6];

  start [label="현장 대응 중 (WARN / EVAC)" style="rounded,filled" fillcolor="#1F2937" fontcolor=white];

  subgraph cluster_handover {
    label="HANDOVER — 관제 승인 (PC 3)"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    evac  [label="담당자: 대피 확인 → 인계 기록" fillcolor="#EDE9FE" color="#6D28D9"];
    close [label="대피 확인 · 인계 완료 &\n종료 승인?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    keep  [label="경고음 유지 (3초 이내 반복)\n자동 철수 금지"];
    // routes.py record_action: 종료 승인 시점에 resolution을 닫고 승인 시각을 기록한다.
    send  [label="종료 승인 기록 (사건 종료 · 승인 시각)\nreturn_dock 전송\nPC 3 → R1 · R2" fillcolor="#EDE9FE" color="#6D28D9"];
  }
  // routes.py ACTIONS·record_action의 409 거부 조건
  order [label="관제 조작 거부(409) 조건\n· 순서가 맞지 않음 (대피 확인 → 인계 → 종료)\n· 이미 종료 승인된 사건\n· 관제 정지(SAFE_HOLD) 해제 전"
         shape=note fillcolor="#F1F5F9" color="#64748B" fontsize=16];

  subgraph cluster_return {
    label="RETURN — 복귀"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    valid [label="현재 사건 ID와\n일치?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    // 소리는 return_dock_node가 아니라 각 경고 모듈이 사건 ID만 보고 끈다.
    mute  [label="경고음 종료\nR1: evac_evade_node · R2: R2Warning\n(R2는 operator_id가 있고 도착 이후 시각의 승인만)" fillcolor="#E0EDFF" color="#2563EB"];
    can   [label="복귀 가능?\nSAFE_HOLD 아님 &\n(이미 도킹 또는\n충전독 좌표 · 현재 위치 확인)" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    docked0 [label="이미\n도킹 중?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    ack   [label="mission_ack: RETURN_DOCK / ACCEPTED" fillcolor="#E0EDFF" color="#2563EB"];
    nav   [label="Nav2 준비됨?\n최대 5초 대기\n[시간 합의 필요]" shape=diamond style="filled,dashed" fillcolor="#FFEBD6" color="#C2410C" margin="0.02,0.02"];
    drive [label="승인 후 5초 안에 복귀 출발\n충전독 앞으로 /navigate_to_pose" fillcolor="#E0EDFF" color="#2563EB"];
    path  [label="충전독 앞에\n도착?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
  }
  // on_nav_rejected: 켜지는 중인 Nav2의 거절은 막힘이 아니므로 재시도 횟수를 쓰지 않는다.
  navnote [label="Nav2가 켜지는 중이라 목표를 거절하면\n재시도 횟수를 쓰지 않고 0.5초마다 다시 요청\n(처음 대기 시작부터 5초 안에서)"
           shape=note fillcolor="#F1F5F9" color="#64748B" fontsize=16];

  subgraph cluster_dock {
    label="DOCK — 도킹"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    dock   [label="/dock 실행" fillcolor="#E0EDFF" color="#2563EB"];
    docked [label="도킹 확인?\nis_docked" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    done   [label="mission_ack: RETURN_DOCK / ARRIVED (docked)\nPC 3: 이력 기록" fillcolor="#DDF5E5" color="#15803D"];
  }
  ignore [label="복귀하지 않음 · 경고음 유지\nmission_ack: RETURN_DOCK / FAILED (event_mismatch)"];
  reject [label="복귀하지 않음 (경고음은 이미 종료)\nmission_ack: RETURN_DOCK / FAILED\nsafe_hold · dock_pose_unset · localization_unknown"];
  retry  [label="재시도 1회\n남았나?\n[횟수 합의 필요]" shape=diamond style="filled,dashed" fillcolor="#FFEBD6" color="#C2410C" margin="0.02,0.02"];
  fail   [label="정지 · 관제 개입 요청\nmission_ack: RETURN_DOCK / FAILED\nnav_unavailable · return_blocked · dock_failed\n관제가 다시 승인하면 처음부터 재출발" style="rounded,filled" fillcolor="#FDE2E2" color="#B91C1C"];

  subgraph cluster_patrol {
    label="순찰 재개"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    idle  [label="IDLE 대기 · 충전" ];
    // routes.py start_patrol: 두 로봇이 모두 준비돼야 전송한다. 배터리 확인은 코드에 없다.
    go    [label="관제 [순찰 시작] 승인 &\nR1 · R2 모두 연결 · IDLE · 위치 · 센서 정상 &\n관제 정지 없음 & 배터리 충분 [배터리 확인 미구현]" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
  }
  patrol [label="PATROL — /undock 후 순찰 재개\n(start_patrol 수신 시 지난 사건의 return_dock은 무효)" style="rounded,filled" fillcolor="#1F2937" fontcolor=white];
  hold   [label="모든 단계 공통: safe_hold 수신 시 복귀 · 도킹 취소 후 1초 이내 정지\n관제가 복구를 승인해도 이어서 복귀하지 않고 새 종료 승인을 기다림"
          style="rounded,filled,dashed" fillcolor="#FDE2E2" color="#B91C1C"];

  limit  [label="승인 후 2분 안에 도킹하지 못하면 (재시도 포함)\n취소 · 정지 후 관제에 시간 초과 알림\nmission_ack: RETURN_DOCK / FAILED (return_timeout)\n다시 승인하면 2분을 새로 셈"
          style="rounded,filled,dashed" fillcolor="#FDE2E2" color="#B91C1C"];
  // on_return_dock(ACTIVE) / on_dispatch
  during [label="복귀 진행 중 공통\n· 같은 사건의 승인이 다시 오면 무시 (진행 유지)\n· 다른 사건의 승인: FAILED (event_mismatch)\n· 새 dispatch_emergency 수신: 주행 취소 후\n  FAILED (new_emergency) → 새 사고 대응"
          style="rounded,filled,dashed" fillcolor="#FDE2E2" color="#B91C1C"];

  start -> evac -> close [weight=10];
  close -> send [label="  예  " weight=10];
  close -> keep [label="  아니오  "];
  evac -> keep [dir=back];
  keep -> order [style=dotted arrowhead=none color="#64748B"];
  send -> valid [weight=10];
  valid -> mute [label="  예  " weight=10];
  valid -> ignore [label="  아니오  "];
  mute -> can [weight=10];
  can -> docked0 [label="  예  " weight=10];
  can -> reject [label="  아니오  "];
  docked0 -> ack [label="  아니오  " weight=10];
  docked0 -> done [label="  예: ACCEPTED 후 바로 ARRIVED  "];
  ack -> nav [weight=10];
  nav -> drive [label="  예  " weight=10];
  nav -> fail [label="  5초 초과  "];
  nav -> navnote [style=dotted arrowhead=none color="#64748B"];
  drive -> path [weight=10];
  path -> dock [label="  예  " weight=10];
  path -> retry [label="  막힘  "];
  dock -> docked [weight=10];
  docked -> done [label="  예  " weight=10];
  docked -> retry [label="  실패  "];
  nav -> retry [dir=back label="  예: 충전독 앞 주행부터 다시  "];
  retry -> fail [label="  아니오  "];
  done -> idle -> go [weight=10];
  go -> patrol [label="  예  " weight=10];
  idle -> go [dir=back label="  아니오  "];
  patrol -> hold [style=invis];
  patrol -> limit [style=invis];
  patrol -> during [style=invis];
}
"""


def main() -> None:
    """플로우차트를 PNG로 저장한다. dot 실패 시 예외를 그대로 올려 누락을 숨기지 않는다."""
    subprocess.run(["dot", "-Tpng", "-o", str(OUT)], input=DOT, text=True, check=True)
    print(OUT)


if __name__ == "__main__":
    main()
