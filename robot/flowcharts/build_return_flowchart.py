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
               실행: python3 robot/flowcharts/build_return_flowchart.py
===============================================================================
"""

import subprocess
from pathlib import Path

OUT = Path(__file__).resolve().parent / "return_to_patrol_flowchart.png"

# 색 구분: 보라=관제(PC 3), 흰색/파랑=로봇, 주황 점선=문서에 기준이 없어 합의가 필요한 항목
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
    send  [label="return_dock 전송\nPC 3 → R1 · R2" fillcolor="#EDE9FE" color="#6D28D9"];
  }
  subgraph cluster_return {
    label="RETURN — 복귀"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    valid [label="현재 사건 ID와\n일치?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    ack   [label="경고음 종료\nmission_ack: RETURN_DOCK / ACCEPTED" fillcolor="#E0EDFF" color="#2563EB"];
    nav   [label="Nav2 준비됨?\n최대 5초 대기\n[시간 합의 필요]" shape=diamond style="filled,dashed" fillcolor="#FFEBD6" color="#C2410C" margin="0.02,0.02"];
    drive [label="승인 후 5초 안에 복귀 출발\n충전독 앞으로 /navigate_to_pose" fillcolor="#E0EDFF" color="#2563EB"];
    path  [label="충전독 앞에\n도착?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
  }
  subgraph cluster_dock {
    label="DOCK — 도킹"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    dock   [label="/dock 실행" fillcolor="#E0EDFF" color="#2563EB"];
    docked [label="도킹 확인?\nis_docked" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
    done   [label="mission_ack: RETURN_DOCK / ARRIVED\nPC 3: 사건 종료 기록" fillcolor="#DDF5E5" color="#15803D"];
  }
  ignore [label="복귀하지 않음\nmission_ack: RETURN_DOCK / FAILED"];
  retry  [label="재시도 1회\n남았나?\n[횟수 합의 필요]" shape=diamond style="filled,dashed" fillcolor="#FFEBD6" color="#C2410C" margin="0.02,0.02"];
  fail   [label="정지 · 관제 개입 요청\nmission_ack: RETURN_DOCK / FAILED" style="rounded,filled" fillcolor="#FDE2E2" color="#B91C1C"];

  subgraph cluster_patrol {
    label="순찰 재개"; labeljust=r; fontsize=22; fontname="NanumGothic Bold";
    style="rounded,filled"; fillcolor="#F8FAFC"; color="#CBD5E1";
    idle  [label="IDLE 대기 · 충전" ];
    go    [label="배터리 충분 & 위치 정상 &\n관제 [순찰 시작] 승인?" shape=diamond fillcolor="#FFF7D6" color="#B7791F" margin="0.02,0.02"];
  }
  patrol [label="PATROL — /undock 후 순찰 재개" style="rounded,filled" fillcolor="#1F2937" fontcolor=white];
  hold   [label="모든 단계 공통: safe_hold 수신 시 복귀 · 도킹 취소 후 1초 이내 정지\n관제가 복구를 승인하기 전에는 이동하지 않음"
          style="rounded,filled,dashed" fillcolor="#FDE2E2" color="#B91C1C"];

  limit  [label="승인 후 2분 안에 도킹하지 못하면 (재시도 포함)\n취소 · 정지 후 관제에 시간 초과 알림\nmission_ack: RETURN_DOCK / FAILED (return_timeout)"
          style="rounded,filled,dashed" fillcolor="#FDE2E2" color="#B91C1C"];

  start -> evac -> close [weight=10];
  close -> send [label="  예  " weight=10];
  close -> keep [label="  아니오  "];
  evac -> keep [dir=back];
  send -> valid [weight=10];
  valid -> ack [label="  예  " weight=10];
  valid -> ignore [label="  아니오  "];
  ack -> nav [weight=10];
  nav -> drive [label="  예  " weight=10];
  nav -> fail [label="  5초 초과  "];
  drive -> path [weight=10];
  path -> dock [label="  예  " weight=10];
  path -> retry [label="  막힘  "];
  dock -> docked [weight=10];
  docked -> done [label="  예  " weight=10];
  docked -> retry [label="  실패  "];
  nav -> retry [dir=back label="  예: 다시 시도  "];
  retry -> fail [label="  아니오  "];
  done -> idle -> go [weight=10];
  go -> patrol [label="  예  " weight=10];
  idle -> go [dir=back label="  아니오  "];
  patrol -> hold [style=invis];
  patrol -> limit [style=invis];
}
"""


def main() -> None:
    """플로우차트를 PNG로 저장한다. dot 실패 시 예외를 그대로 올려 누락을 숨기지 않는다."""
    subprocess.run(["dot", "-Tpng", "-o", str(OUT)], input=DOT, text=True, check=True)
    print(OUT)


if __name__ == "__main__":
    main()
