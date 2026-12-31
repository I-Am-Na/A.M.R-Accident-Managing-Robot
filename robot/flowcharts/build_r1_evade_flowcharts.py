#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    R1 안전지대 동행 유도(WARN) · 긴급 사이렌 격상(EVAC) 플로우차트(1장) 생성
[소속 파트]    robot
[핵심 로직]    1) DOT로 단계별 묶음·분기 정의 -> 2) Graphviz로 PNG 렌더링
[입출력 계약]  - Input : 없음 (흐름 정의는 본 파일의 DOT)
               - Output: 같은 폴더의 r1_evade_flowchart.png
[의존성/참고]  Graphviz(dot), NanumGothic / SDD 3.1.1 FSM(WARN·EVAC), 계약서 2~3장
               실행: python3 robot/flowcharts/build_r1_evade_flowcharts.py
===============================================================================
"""

import subprocess
from pathlib import Path

OUT = Path(__file__).resolve().parent / "r1_evade_flowchart.png"

# weight가 큰 간선은 정상 흐름이다. 세로로 곧게 배치해 주 경로가 먼저 읽히게 한다.
DOT = r"""
digraph G {
  graph [label="R1 안전지대 동행 대피 유도 — 1단계\n " labelloc=t fontsize=38
         fontname="NanumGothic Bold" bgcolor=white dpi=130 pad=0.5 nodesep=0.8 ranksep=0.5];
  node  [fontname="NanumGothic Bold" fontsize=19 penwidth=1.8 margin="0.28,0.16"
         shape=box style=filled fillcolor=white color="#475569"];
  edge  [fontname="NanumGothic Bold" fontsize=17 color="#475569" fontcolor="#1F2937" penwidth=1.6];

  start [label="R1 사고 현장 전방 배치 완료" style="rounded,filled" fillcolor="#1F2937" fontcolor=white];

  subgraph cluster_warn {
    label="WARN — 확인되면 바로 출발"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    first [label="인원 · 경로 확인 (Vision)\n[내부 토픽 합의 필요]" style="filled,dashed" fillcolor="#FFEBD6" color="#C2410C"];
    ok1   [label="인원 확인 &\n경로 안전?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    calm  [label="유도 알림음 (3초 이내 반복)\n+ 안전지대 이동 START 신호" fillcolor="#DDF5E5" color="#15803D"];
    mute  [label="유도 알림음 차단\n이동 중이면 STOP 신호"];
    recv  [label="후방 위험 차량?\nevade_command 수신" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
  }
  subgraph cluster_evac {
    label="EVAC — 긴급 대피"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    siren [label="긴급 사이렌 즉시 격상 · 이동은 유지\nmission_ack: EVADE / ACCEPTED" fillcolor="#FDE2E2" color="#B91C1C"];
    ok2   [label="1.5초 안에 잔여 인원 재확인 &\n경로 안전?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    go    [label="안전지대 이동 START 신호\n사이렌 유지" fillcolor="#E0EDFF" color="#2563EB"];
    fail  [label="STOP 신호 · 사이렌 유지\nmission_ack: EVADE / FAILED" style="rounded,filled" fillcolor="#FDE2E2" color="#B91C1C"];
  }
  drive [label="주행 노드 (다른 담당)\nSTART: 안전지대로 이동 후 도착·실패 보고\nSTOP: 주행 취소 · 정지" style="filled,dashed" fillcolor="#EDE9FE" color="#6D28D9"];
  end  [label="관제 종료 승인(return_dock) 수신\n소리 종료" style="rounded,filled" fillcolor="#1F2937" fontcolor=white];
  hold [label="모든 단계 공통: safe_hold 수신 시 STOP 신호 · 소리 중단\n정지와 장애 경고는 failsafe_monitor_node가 담당"
        style="rounded,filled,dashed" fillcolor="#FDE2E2" color="#B91C1C"];

  start -> first -> ok1 [weight=10];
  ok1 -> calm [label="  예  " weight=10];
  ok1 -> mute [label="  아니오 · 미확인  "];
  calm -> recv [weight=10];
  mute -> recv;
  first -> recv [dir=back label="  아니오: 계속 확인  "];
  recv -> siren [label="  예  " weight=10];
  siren -> ok2 [weight=10];
  ok2 -> go [label="  예  " weight=10];
  ok2 -> fail [label="  아니오 · 시간 초과  "];
  go -> drive [style=dashed color="#6D28D9"]; fail -> drive [style=dashed color="#6D28D9"];
  drive -> end;
  end -> hold [style=invis];
}
"""


def main() -> None:
    """플로우차트를 PNG로 저장한다. dot 실패 시 예외를 그대로 올려 누락을 숨기지 않는다."""
    subprocess.run(["dot", "-Tpng", "-o", str(OUT)], input=DOT, text=True, check=True)
    print(OUT)


if __name__ == "__main__":
    main()
