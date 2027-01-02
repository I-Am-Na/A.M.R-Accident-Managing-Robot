#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    R1 안전지대 동행 유도(WARN) · 긴급 사이렌 격상(EVAC) · 도착 후 인원 확인 플로우차트(1장) 생성
[소속 파트]    robot
[핵심 로직]    1) DOT로 단계별 묶음·분기 정의 -> 2) Graphviz로 PNG 렌더링
[입출력 계약]  - Input : 없음 (흐름 정의는 본 파일의 DOT)
               - Output: 같은 폴더의 r1_evade_flowchart.png
[의존성/참고]  Graphviz(dot), NanumGothic / SDD 3.1.1 FSM(WARN·EVAC), 계약서 2~3장
               흐름 기준 코드: amr_navigation/evac_evade_core.py, evac_evade_node.py
               (코드의 거절·예외 분기를 회색 메모와 분기로 함께 표시)
               팀 결정(2027-01-02): evade 시 대피 계속, 인원 확인은 안전지대 도착 후
               실행: python3 robot/flowcharts/build_r1_evade_flowcharts.py
===============================================================================
"""

import subprocess
from pathlib import Path

OUT = Path(__file__).resolve().parent / "r1_evade_flowchart.png"

# weight가 큰 간선은 정상 흐름이다. 세로로 곧게 배치해 주 경로가 먼저 읽히게 한다.
# 색 구분: 주황 점선=합의 필요, 보라 점선=다른 담당 노드, 회색 메모=코드에 구현된 세부 판정 기준
DOT = r"""
digraph G {
  graph [label="R1 안전지대 동행 대피 유도 — 1단계\n " labelloc=t fontsize=38
         fontname="NanumGothic Bold" bgcolor=white dpi=130 pad=0.5 nodesep=0.8 ranksep=0.5];
  node  [fontname="NanumGothic Bold" fontsize=19 penwidth=1.8 margin="0.28,0.16"
         shape=box style=filled fillcolor=white color="#475569"];
  edge  [fontname="NanumGothic Bold" fontsize=17 color="#475569" fontcolor="#1F2937" penwidth=1.6];

  // on_deployed: STANDBY일 때만 WARN으로 들어가므로 같은 배치 보고가 반복돼도 초기화되지 않는다.
  start [label="R1 사고 현장 전방 배치 완료\nmission_ack: DISPATCH_EMERGENCY / ARRIVED\n(대기 상태일 때만 시작 · 중복 보고 무시)"
         style="rounded,filled" fillcolor="#1F2937" fontcolor=white];

  subgraph cluster_warn {
    label="WARN — 확인되면 바로 출발"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    first [label="인원 · 경로 확인 (Vision)\n[내부 토픽 합의 필요]" style="filled,dashed" fillcolor="#FFEBD6" color="#C2410C"];
    ok1   [label="인원 확인 &\n경로 안전?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    calm  [label="유도 알림음 (2.5초 간격 반복)\n+ 안전지대 이동 START 신호\n확인된 인원 최댓값을 기준 인원으로 기억" fillcolor="#DDF5E5" color="#15803D"];
    mute  [label="유도 알림음 차단\n이동 중이면 STOP 신호"];
    recv  [label="후방 위험 차량?\nevade_command 수신" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
  }
  // _problem(): 아래 중 하나라도 해당하면 '미확인·위험'으로 보고 안내와 주행을 멈춘다(BRD 4.1).
  unknown [label="미확인 · 위험으로 보는 경우\n· is_unknown 이거나 인원 값 없음\n· 인원이 0~5명 범위 밖\n· 촬영 후 0.5초 넘게 지연\n· evac_path_safe = false\n같은 상태가 이어지면 신호를 반복하지 않음"
           shape=note fillcolor="#F1F5F9" color="#64748B" fontsize=16];

  // on_evade: 배치 전·다른 사건·SAFE_HOLD 중에는 사이렌을 켜지 않고 거절 사유를 보고한다.
  evchk  [label="evade 수락 가능?\n(같은 사건 · 배치 후 ·\nSAFE_HOLD 아님)" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
  reject [label="사이렌 켜지 않음\nmission_ack: EVADE / FAILED\n· 배치 전 또는 다른 사건: not_deployed_for_event\n· SAFE_HOLD 중: safe_hold"];

  subgraph cluster_evac {
    label="EVAC — 사이렌 격상 · 대피 계속"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    siren [label="긴급 사이렌 즉시 격상 (1.2초 간격 반복)\nmission_ack: EVADE / ACCEPTED\n(siren_on_evacuating · siren_on_holding · siren_on_arrived)" fillcolor="#FDE2E2" color="#B91C1C"];
    wasmoving [label="신호 받을 때\n로봇 상태?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    keep  [label="안전지대로 이동 계속\nVision 결과로 멈추지 않음\n(전방 카메라는 뒤따르는 사람을 못 봄)" fillcolor="#E0EDFF" color="#2563EB"];
    holdw [label="정지 유지 · 사이렌 유지\n인원 확인 & 경로 안전이 오면 START\n(UNKNOWN 상태 신규 주행 금지, BRD 4.1)"];
    // on_evade가 Move를 돌려주지 않고, _checking/_finished면 on_assessment도 START를 내지 않는다.
    after [label="사이렌만 켬 · 이동 신호 없음\n· 도착 후: 인원 확인 그대로 진행\n· 확인 끝 / 주행 실패 후: 관제 승인 대기"];
  }
  evacq [label="[팀 결정 대기] 대피 중 경로 위험이\n명시되면 멈출지 (쟁점 5 · 9)" style="filled,dashed" fillcolor="#FFEBD6" color="#C2410C" fontsize=16];

  drive [label="주행 노드 (다른 담당 · 미구현)\nSTART: 안전지대로 이동 → 도착하면 사람 쪽으로 회전\nSTOP: 주행 취소 · 정지\n결과: /amr/evac_move_result (ARRIVED | FAILED)" style="filled,dashed" fillcolor="#EDE9FE" color="#6D28D9"];
  mfail [label="mission_ack: EVADE / FAILED\n(주행 노드가 보낸 실패 사유)\n자동 재출발 없음 · 소리 유지" style="rounded,filled" fillcolor="#FDE2E2" color="#B91C1C"];

  subgraph cluster_check {
    label="안전지대 도착 후 인원 확인"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    count [label="도착 이후 촬영된 Vision 결과로 인원 확인\n(경로 안전 여부는 보지 않음)" fillcolor="#E0EDFF" color="#2563EB"];
    enough [label="확인 인원이\n기준 인원 이상?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    timeout [label="확인 시간\n(10초) 초과?\n[시간 합의 필요]" shape=diamond style="filled,dashed" fillcolor="#FFEBD6" color="#C2410C" margin="0.02,0.02"];
    allp  [label="mission_ack: EVADE / ARRIVED\n(all_present)" fillcolor="#DDF5E5" color="#15803D"];
    miss  [label="mission_ack: EVADE / ARRIVED\n· 인원을 셌지만 부족: person_missing\n· 믿을 수 있는 값 없음: person_unknown" style="rounded,filled" fillcolor="#FDE2E2" color="#B91C1C"];
  }

  // on_return_dock: 사건 ID가 같을 때만 소리를 끝낸다. 복귀 주행은 return_dock_node 담당.
  end  [label="관제 종료 승인(return_dock) 수신\n같은 사건 ID면 소리 종료 · 대기 상태로\n(다른 사건 ID면 무시 · 소리 유지)" style="rounded,filled" fillcolor="#1F2937" fontcolor=white];
  // on_safe_hold / on_recover
  hold [label="모든 단계 공통: safe_hold 수신 시 STOP 신호(이동 중일 때) · 소리 중단\nEVAC 중 대피가 끝나기 전이면 mission_ack: EVADE / FAILED (safe_hold)\nrecover_safe_hold 후에도 이전 이동을 재개하지 않고 새 배치 완료를 기다림\n정지와 장애 경고는 failsafe_monitor_node가 담당"
        style="rounded,filled,dashed" fillcolor="#FDE2E2" color="#B91C1C"];

  start -> first -> ok1 [weight=10];
  ok1 -> calm [label="  예  " weight=10];
  ok1 -> mute [label="  아니오 · 미확인  "];
  mute -> unknown [style=dotted arrowhead=none color="#64748B"];
  calm -> recv [weight=10];
  mute -> recv;
  first -> recv [dir=back label="  아니오: 계속 확인  "];
  recv -> evchk [label="  예  " weight=10];
  evchk -> siren [label="  예  " weight=10];
  evchk -> reject [label="  아니오  "];
  siren -> wasmoving [weight=10];
  wasmoving -> keep [label="  이동 중  " weight=10];
  wasmoving -> holdw [label="  도착 전 정지 중  "];
  wasmoving -> after [label="  도착 후 ·\n  대피 종료 후  "];
  after -> count [style=dashed label="  확인 중이면  "];
  after -> end [style=dashed label="  끝났으면  "];
  keep -> evacq [style=dotted arrowhead=none color="#C2410C"];
  keep -> drive [style=dashed color="#6D28D9" weight=10];
  holdw -> drive [style=dashed color="#6D28D9" label="  확인되면 START  "];
  recv -> drive [style=dashed color="#6D28D9" label="  아니오: WARN 이동 계속  "];
  drive -> count [label="  ARRIVED  " weight=10];
  drive -> mfail [label="  FAILED  "];
  count -> enough [weight=10];
  enough -> allp [label="  예  " weight=10];
  enough -> timeout [label="  아니오  "];
  timeout -> count [label="  아니오: 계속 확인  "];
  timeout -> miss [label="  예  "];
  allp -> end [weight=10];
  miss -> end;
  mfail -> end;
  end -> hold [style=invis];
}
"""


def main() -> None:
    """플로우차트를 PNG로 저장한다. dot 실패 시 예외를 그대로 올려 누락을 숨기지 않는다."""
    subprocess.run(["dot", "-Tpng", "-o", str(OUT)], input=DOT, text=True, check=True)
    print(OUT)


if __name__ == "__main__":
    main()
