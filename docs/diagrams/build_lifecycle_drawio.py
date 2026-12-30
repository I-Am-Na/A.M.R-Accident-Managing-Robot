#!/usr/bin/env python3
"""
A.M.R 직관적 한국어 전체 라이프사이클 아키텍처 draw.io 생성기 (V4)
- PC 1 (R1) / PC 2 (R2) 및 AMR 1 / AMR 2 완전 분리 라운딩 처리
- DB (중앙 데이터베이스) 라운딩 처리 + 간략 한국어 스키마
- Nav2 세부 노드(map_server -> amcl -> bt_navigator/planner_server -> controller_server/behavior_server -> velocity_smoother/collision_monitor) 세로 블록 구성
- 어려운 영어 용어를 직관적인 한국어 표현으로 통일
- mxGraphModel background="#FFFFFF" 적용 (흰색 배경 Export)
- 출력: docs/diagrams/amr_lifecycle_architecture.drawio
"""

from pathlib import Path
import xml.etree.ElementTree as ET


class MonochromeDrawio:
    def __init__(self, width: int = 3740, height: int = 2420):
        self.width = width
        self.height = height
        self.cells: list[ET.Element] = []
        self._ids: set[str] = {"0", "1"}
        self.cells.append(ET.Element("mxCell", id="0"))
        self.cells.append(ET.Element("mxCell", id="1", parent="0"))

    def _reg(self, cid: str):
        if cid in self._ids:
            raise ValueError(f"Duplicate ID: {cid}")
        self._ids.add(cid)

    def v(self, cid: str, val: str, x: int, y: int, w: int, h: int, style: str, parent: str = "1"):
        self._reg(cid)
        c = ET.Element("mxCell", id=cid, value=val, style=style, vertex="1", parent=parent)
        ET.SubElement(c, "mxGeometry", x=str(x), y=str(y), width=str(w), height=str(h), **{"as": "geometry"})
        self.cells.append(c)
        return cid

    def e(
        self,
        cid: str,
        src: str,
        tgt: str,
        val: str = "",
        dashed: bool = False,
        bidir: bool = False,
        parent: str = "1",
        waypoints: list[tuple[int, int]] | None = None,
        extra: str = "",
    ):
        self._reg(cid)
        stroke = "#6B7280" if dashed else "#1F2937"
        dash = "dashed=1;dashPattern=6 4;" if dashed else ""
        bi = "startArrow=classic;" if bidir else ""
        style = (
            f"edgeStyle=orthogonalEdgeStyle;rounded=0;orthogonalLoop=1;jettySize=auto;"
            f"html=1;strokeColor={stroke};strokeWidth=1.5;{dash}{bi}"
            f"fontSize=10.5;fontColor=#111827;labelBackgroundColor=#FFFFFF;{extra}"
        )
        c = ET.Element("mxCell", id=cid, value=val, style=style, edge="1", source=src, target=tgt, parent=parent)
        geo = ET.SubElement(c, "mxGeometry", relative="1", **{"as": "geometry"})
        if waypoints:
            arr = ET.SubElement(geo, "Array", **{"as": "points"})
            for wx, wy in waypoints:
                ET.SubElement(arr, "mxPoint", x=str(wx), y=str(wy))
        self.cells.append(c)
        return cid

    def save(self, out_path: Path):
        mxfile = ET.Element(
            "mxfile",
            host="app.diagrams.net",
            modified="2026-12-30T07:00:00.000Z",
            agent="A.M.R-Lifecycle-Builder-V4",
            version="24.7.17",
            type="device",
        )
        diag = ET.SubElement(mxfile, "diagram", id="amr-lifecycle-kr", name="A.M.R 전체 라이프사이클 (PC1·PC2 분리 · 한글화 · Nav2 상세)")
        model = ET.SubElement(
            diag, "mxGraphModel",
            dx="1900", dy="1100", grid="1", gridSize="10", guides="1", tooltips="1",
            connect="1", arrows="1", fold="1", page="1", pageScale="1",
            pageWidth=str(self.width), pageHeight=str(self.height),
            background="#FFFFFF", math="0", shadow="0",
        )
        root = ET.SubElement(model, "root")
        for c in self.cells:
            root.append(c)

        ET.indent(mxfile, space="  ")
        out_path.parent.mkdir(parents=True, exist_ok=True)
        ET.ElementTree(mxfile).write(out_path, encoding="utf-8", xml_declaration=False)

        parsed = ET.parse(out_path)
        cells = parsed.findall(".//mxCell")
        ids = [c.attrib["id"] for c in cells]
        assert len(ids) == len(set(ids)), "Duplicate cell ID found"
        id_set = set(ids)
        edges = [c for c in cells if c.attrib.get("edge") == "1"]
        for eg in edges:
            assert eg.attrib["source"] in id_set, f"Missing source {eg.attrib['source']}"
            assert eg.attrib["target"] in id_set, f"Missing target {eg.attrib['target']}"
        print(f"Saved & validated: {out_path} ({len(cells)} cells, {len(edges)} edges)")


# Monochrome Rounded & Clean Styles
S_ZONE = "swimlane;whiteSpace=wrap;html=1;startSize=40;fillColor=#374151;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=14;fontColor=#FFFFFF;rounded=1;arcSize=2;"
S_ZONE_PC = "swimlane;whiteSpace=wrap;html=1;startSize=40;fillColor=#1F2937;strokeColor=#111827;strokeWidth=2.2;fontStyle=1;fontSize=14;fontColor=#FFFFFF;rounded=1;arcSize=3;"
S_SUB = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#F3F4F6;strokeColor=#374151;strokeWidth=1.5;fontStyle=1;fontSize=12;fontColor=#111827;rounded=1;arcSize=4;"
S_SUB_DASH = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#FAFAFA;strokeColor=#6B7280;strokeWidth=1.5;dashed=1;fontStyle=1;fontSize=12;fontColor=#374151;rounded=1;arcSize=4;"
S_NAV_BOX = "swimlane;whiteSpace=wrap;html=1;startSize=28;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=1.8;fontStyle=1;fontSize=12;fontColor=#111827;rounded=0;"
S_DB_ZONE = "swimlane;whiteSpace=wrap;html=1;startSize=32;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=13;fontColor=#111827;rounded=1;arcSize=6;"
S_BOX = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#1F2937;strokeWidth=1.4;fontSize=11.5;fontColor=#111827;"
S_BOX_B = "rounded=0;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=1.6;fontStyle=1;fontSize=11.5;fontColor=#111827;"
S_DB_CARD = "rounded=1;arcSize=8;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#111827;strokeWidth=1.5;align=left;verticalAlign=top;spacing=8;fontSize=11;fontColor=#111827;"
S_DB_CARD_DASH = "rounded=1;arcSize=8;whiteSpace=wrap;html=1;fillColor=#FAFAFA;strokeColor=#6B7280;strokeWidth=1.4;dashed=1;align=left;verticalAlign=top;spacing=8;fontSize=11;fontColor=#374151;"
S_BTN = "rounded=1;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#111827;strokeWidth=1.6;fontStyle=1;fontSize=11;fontColor=#111827;"
S_BTN_START = "rounded=1;whiteSpace=wrap;html=1;fillColor=#111827;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=11;fontColor=#FFFFFF;"
S_DIA = "rhombus;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#111827;strokeWidth=1.5;fontStyle=1;fontSize=11;fontColor=#111827;"
S_TERM = "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=12;fontColor=#111827;"
S_UI_FRAME = "swimlane;whiteSpace=wrap;html=1;startSize=32;fillColor=#E5E7EB;strokeColor=#111827;strokeWidth=2;fontStyle=1;fontSize=12.5;fontColor=#111827;rounded=1;arcSize=3;"
S_UI_SEC = "swimlane;whiteSpace=wrap;html=1;startSize=24;fillColor=#F3F4F6;strokeColor=#6B7280;strokeWidth=1.2;fontStyle=1;fontSize=11;fontColor=#111827;rounded=0;"
S_UI_AREA = "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#9CA3AF;strokeWidth=1.2;fontSize=11;fontColor=#111827;"


def build():
    # Layout:
    # Z1 (UI):       x=40..760    (w=720)
    # Corridor 1:    x=760..1020  (260px)
    # Z2 (PC 3+DB):  x=1020..1860 (w=840)
    # Corridor 2:    x=1860..2140 (280px)
    # Z3-A (PC 1):   x=2140..3080 (w=940, y=96..1346, h=1250)  <- Rounded!
    # Z3-B (PC 2):   x=2140..3080 (w=940, y=1380..2360, h=980) <- Rounded!
    # Corridor 3:    x=3080..3340 (260px)
    # Z4-A (AMR 1):  x=3340..3700 (w=360, y=96..1346, h=1250)  <- Rounded!
    # Z4-B (AMR 2):  x=3340..3700 (w=360, y=1380..2360, h=980) <- Rounded!
    d = MonochromeDrawio(width=3740, height=2420)

    d.v("title", "A.M.R 전체 시스템 흐름도 (PC 1 · PC 2 분리 · Nav2 세부 노드 · 간략 한글 DB · 흰배경)", 40, 16, 2600, 34,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=22;fontStyle=1;fontColor=#111827;")
    d.v("legend", "범례:  실선 = 1단계 핵심 흐름   |   점선 = 2단계 확장 / 예외·거절 분기   |   ◇ = 조건 판단 (예/아니오)   |   타원 = 종료(순찰 재개)", 40, 54, 2400, 24,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=12;fontColor=#374151;")

    # ==========================================================================
    # ZONE 1 (x=40, w=720): 관제 웹 화면 (가로형 데스크톱 목업)
    # ==========================================================================
    d.v("z_ui", "1. 관제 웹 화면 (PC 3 브라우저 · 가로형 목업)", 40, 96, 720, 2264, S_ZONE)

    d.v("ui_browser", "○ ○ ○    A.M.R. 관제 웹 화면                                                                       [1단계 · 모의 운용]", 20, 58, 680, 740, S_UI_FRAME, parent="z_ui")

    # 1. 로봇 상태
    d.v("ui_sec_st", "로봇 상태 (실시간 수신)", 16, 46, 648, 72, S_UI_SEC, parent="ui_browser")
    d.v("ui_st_r1", "R1 전방 감독 · 도메인 3<br><small>현재 임무 · 배터리 · 통신 지연 · 경고 상태</small>", 10, 30, 308, 34, S_UI_AREA, parent="ui_sec_st")
    d.v("ui_st_r2", "R2 후방 경계 · 도메인 4<br><small>현재 임무 · 배터리 · 통신 지연 · 경고 상태</small>", 330, 30, 308, 34, S_UI_AREA, parent="ui_sec_st")

    # 2. 공통 지도 | 현장 영상
    d.v("ui_sec_map", "공통 지도 (로봇·사고 위치 · 버전 불일치 시 표시 보류)", 16, 132, 336, 200, S_UI_SEC, parent="ui_browser")
    d.v("ui_track", "", 22, 42, 292, 112, "rounded=1;arcSize=50;whiteSpace=wrap;html=1;fillColor=#F9FAFB;strokeColor=#4B5563;strokeWidth=1.5;", parent="ui_sec_map")
    d.v("ui_mk_r2", "R2", 52, 78, 38, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;fontStyle=1;fontSize=11;", parent="ui_sec_map")
    d.v("ui_mk_acc", "사고", 148, 78, 42, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#111827;strokeColor=#111827;fontStyle=1;fontSize=11;fontColor=#FFFFFF;", parent="ui_sec_map")
    d.v("ui_mk_r1", "R1", 244, 78, 38, 38, "ellipse;whiteSpace=wrap;html=1;fillColor=#E5E7EB;strokeColor=#111827;fontStyle=1;fontSize=11;", parent="ui_sec_map")
    d.v("ui_trk_lbl", "실내 트랙 (승인 지도 기준)", 22, 166, 292, 22, "text;html=1;strokeColor=none;fillColor=none;align=left;fontSize=10.5;fontColor=#4B5563;", parent="ui_sec_map")

    d.v("ui_sec_vid", "현장 영상 (1대 선택)", 368, 132, 296, 200, S_UI_SEC, parent="ui_browser")
    d.v("btn_vid_r1", "R1", 200, 2, 40, 20, S_BTN, parent="ui_sec_vid")
    d.v("btn_vid_r2", "R2", 246, 2, 40, 20, S_BTN, parent="ui_sec_vid")
    d.v("ui_vid_slot", "선택된 로봇 실시간 영상 1대<br><small>전환 시 기존 영상 종료 · 끊김 표시</small>", 14, 38, 268, 146, S_UI_AREA, parent="ui_sec_vid")

    # 3. 사건 조작 패널 (가로 버튼 바)
    d.v("ui_sec_op", "사건 조작 · 현장 인원 및 진행 상태 표시", 16, 346, 648, 152, S_UI_SEC, parent="ui_browser")
    d.v("btn_start", "▶ ① 순찰 시작", 10, 36, 104, 42, S_BTN_START, parent="ui_sec_op")
    d.v("btn_evac", "대피 확인", 122, 36, 94, 42, S_BTN, parent="ui_sec_op")
    d.v("btn_hand", "인계 기록", 224, 36, 94, 42, S_BTN, parent="ui_sec_op")
    d.v("btn_close", "종료 승인", 326, 36, 94, 42, S_BTN, parent="ui_sec_op")
    d.v("btn_hold", "긴급 정지", 428, 36, 112, 42, S_BTN, parent="ui_sec_op")
    d.v("btn_reset", "초기화", 548, 36, 90, 42, S_BOX, parent="ui_sec_op")

    d.v("btn_evid", "증빙 사진", 10, 92, 116, 42, S_BTN, parent="ui_sec_op")
    d.v("ui_op_res", "조작 접수 · 처리 결과 표시<br><small>권한 거절 · 종료 잠금 · 로봇별 복귀 상태(접수/복귀중/완료/실패·미확인)</small>", 138, 92, 500, 42, S_UI_AREA, parent="ui_sec_op")

    # 4. 사건 타임라인
    d.v("ui_sec_tl", "사건 타임라인 (상태 변화 · 사진 수신 시 자동 갱신)", 16, 512, 648, 210, S_UI_SEC, parent="ui_browser")
    d.v("ui_tl_rows",
        "• 사고 감지 (R1)  →  R1 전방 · R2 후방 현장 배치  →  R2 후방 경고 시작<br>"
        "• 증빙 사진 열기 (사고 · 접근 차량 사진 확인)<br>"
        "• 대피 확인 (관제 담당자)  →  인계 기록  →  종료 승인<br>"
        "• 로봇 복귀 · 충전 도킹 완료 및 감시 공백 이력 표시",
        14, 36, 620, 158, "rounded=0;whiteSpace=wrap;html=1;fillColor=#FFFFFF;strokeColor=#9CA3AF;align=left;spacingLeft=12;fontSize=11;fontColor=#111827;", parent="ui_sec_tl")

    # 버튼 → 서버 요청 연결 허브
    d.v("ui_hub", "화면 버튼 클릭 → 서버 요청 &amp; 결과 수신 (직선 연결)", 20, 840, 680, 775, S_SUB, parent="z_ui")
    d.v("p_start", "[▶ ① 순찰 시작] 클릭 → 순찰 출동 요청 (/api/operator/start-patrol)", 24, 48, 632, 46, S_BTN_START, parent="ui_hub")
    d.v("p_evac", "[대피 확인] 클릭 → 대피 확인 저장 요청 (/evacuation-confirm)", 24, 114, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_hand", "[인계 기록] 클릭 → 현장 인계 기록 요청 (/handover)", 24, 180, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_close", "[종료 승인] 클릭 → 사건 종료·복귀 요청 (/close)", 24, 246, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_tl_ok", "← 정상 처리 결과 수신 (타임라인 갱신 · 다음 버튼 활성화 · 로봇별 완료 표시)", 24, 326, 632, 54, S_UI_AREA, parent="ui_hub")
    d.v("p_tl_err", "← 실패 · 거절 · 미확인 수신 (사유 표시 · 종료 잠금 · 정지/복귀 미확인 구분)", 24, 404, 632, 54, S_UI_AREA, parent="ui_hub")
    d.v("p_vid", "[R1 / R2 영상] 선택 → 실시간 영상 요청 (GET /stream/{로봇})", 24, 486, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_evid", "[증빙 사진] 클릭 → 해당 사건 촬영 사진 조회", 24, 552, 632, 46, S_BTN, parent="ui_hub")
    d.v("p_hold", "[긴급 정지] 클릭 → 즉시 안전 정지 요청 (/safe-hold)", 24, 622, 632, 48, S_BTN, parent="ui_hub")
    d.v("p_reset", "[초기화] 클릭 → 브라우저 모의 화면만 재설정", 24, 694, 632, 46, S_BOX, parent="ui_hub")

    d.e("e_ui_b2h", "ui_browser", "ui_hub", "버튼 클릭 / 화면 결과 반영", bidir=True, parent="z_ui")

    # ==========================================================================
    # ZONE 2 (x=1020, w=840): PC 3 중앙 서버 · 판단 · DB (라운딩)
    # ==========================================================================
    d.v("z_pc3", "2. PC 3 중앙 서버 (관제 통제 · 판단 · DB · ROS 2 미연결)", 1020, 96, 840, 2264, S_ZONE)

    # Row 1: 통신 허브 · 순찰 시작 · 사고 확정 · 회피 선중계
    d.v("p3_ws", "중앙 통신 허브 (WebSocket)<br><small>R1·R2 위치·배터리·임무 상태 수신</small>", 24, 56, 236, 58, S_BOX_B, parent="z_pc3")
    d.v("p3_d_st", "점검 통과<br>(대기 중)?", 290, 48, 120, 72, S_DIA, parent="z_pc3")
    d.v("p3_st_tx", "순찰 시작 명령 전송<br><small>start_patrol</small>", 444, 56, 176, 58, S_BOX_B, parent="z_pc3")
    d.v("p3_inc", "사고 확정 · 사건 번호 발급<br><small>R1 전방 / R2 후방(2m) 배치 목표 생성</small>", 24, 158, 360, 62, S_BOX_B, parent="z_pc3")
    d.v("p3_rel", "회피 신호 최우선 중계 (R2 → R1)<br><small>DB 저장 기다리지 않고 R1에 즉시 전달</small>", 24, 256, 360, 62, S_BOX_B, parent="z_pc3")

    # Row 2: 관제 수동 승인 검증 체인
    d.v("g_op", "관제 수동 승인 검증 (버튼 순서·권한 확인 후 DB 기록)", 24, 380, 756, 650, S_SUB, parent="z_pc3")

    d.v("op_d_evac", "사건·권한<br>유효한가?", 50, 42, 130, 66, S_DIA, parent="g_op")
    d.v("op_evac_ok", "대피 확인 저장<br><small>인계 기록 버튼 활성화</small>", 246, 48, 310, 54, S_BOX, parent="g_op")

    d.v("op_d_hand", "대피 확인이<br>저장됐나?", 50, 168, 130, 66, S_DIA, parent="g_op")
    d.v("op_hand_ok", "현장 인계 저장<br><small>R2 후방 경고 유지 · 종료 확인 가능</small>", 246, 174, 310, 54, S_BOX, parent="g_op")

    d.v("op_d_cls", "선행 승인 &amp;<br>복귀 조건 OK?", 46, 294, 138, 70, S_DIA, parent="g_op")
    d.v("op_cls_ok", "종료 승인 저장 (담당자·시각)<br><small>R1·R2 복귀·도킹 명령 전송</small>", 246, 302, 310, 54, S_BOX_B, parent="g_op")

    d.v("op_d_ack", "로봇 복귀 &amp;<br>도킹 완료?", 46, 426, 138, 70, S_DIA, parent="g_op")
    d.v("op_done", "복귀 완료 표시<br><small>사건 최종 마감</small>", 246, 434, 310, 54, S_BOX_B, parent="g_op")

    d.v("op_rej", "거절 · 잠금 · 미확인 사유 반환<br><small>실패/미확인 로봇 구분 표시</small>", 46, 558, 510, 64, S_BOX, parent="g_op")

    # Row 3: 영상 중계 & 증빙 사진 조회
    d.v("g_media", "실시간 영상 중계 &amp; 증빙 사진 조회", 24, 1060, 756, 240, S_SUB, parent="z_pc3")
    d.v("p3_vid", "선택 로봇 영상 중계 (1대만 표시)<br><small>전환 시 이전 영상 닫기</small>", 24, 42, 290, 60, S_BOX, parent="g_media")
    d.v("p3_d_evid", "권한 &amp; 사건<br>일치하나?", 24, 134, 150, 74, S_DIA, parent="g_media")
    d.v("p3_evid_ok", "증빙 사진(JPEG) 반환<br><small>DB 저장 사진 조회 성공</small>", 224, 142, 240, 58, S_BOX, parent="g_media")
    d.v("p3_evid_no", "권한 거절 / 조회 실패 반환", 500, 142, 230, 58, S_BOX, parent="g_media")

    # Row 4: 긴급 정지 예외 처리
    d.v("g_hold", "예외 처리 · 긴급 정지 (수동 정지 / 통신 끊김)", 24, 1330, 756, 265, S_SUB_DASH, parent="z_pc3")
    d.v("p3_d_hb", "수동 정지 또는<br>통신 끊김?", 24, 46, 156, 74, S_DIA, parent="g_hold")
    d.v("p3_hold_tx", "신규 이동 차단 &amp;<br>긴급 정지 명령 전송", 230, 54, 210, 56, S_BOX_B, parent="g_hold")
    d.v("p3_d_hack", "정지 완료<br>응답 왔나?", 496, 46, 130, 74, S_DIA, parent="g_hold")
    d.v("p3_hack_ok", "정지 확인 표시 + 감시 공백 기록", 24, 178, 340, 54, S_BOX, parent="g_hold")
    d.v("p3_hack_no", "정지 미확인 표시 (로봇 자체 자동 정지)", 392, 178, 340, 54, S_BOX, parent="g_hold")

    # Row 5: 2단계 모의 119
    d.v("p3_119", "[2단계 점선] 모의 119 서버 (사고 확정 시 먼저 호출 → 인원 확인 후 추가 전달 / 실제 119 송신 0건)", 24, 1624, 756, 56, S_SUB_DASH, parent="z_pc3")

    # Row 6: 라운딩 처리된 간략 한글 DB (중앙 데이터베이스)
    d.v("g_db", "DB (중앙 데이터베이스 · SQLite)", 24, 1712, 792, 524, S_DB_ZONE, parent="z_pc3")

    d.v("db_ev",
        "<b>① 사건 현황</b> <small>(events)</small><br><hr>"
        "• 사건 번호 · 지도 버전 · 로봇<br>"
        "• 사고 위치(x, y, 방향) · 판단 근거<br>"
        "• 현장 인원수 (불명 시 비움)<br>"
        "• 대피 · 인계 · 종료 승인 상태",
        18, 48, 240, 172, S_DB_CARD, parent="g_db")

    d.v("db_hist",
        "<b>② 사건 타임라인</b> <small>(event_history)</small><br><hr>"
        "• 사건별 시간순 전체 기록 (1:N)<br>"
        "• 상태 변화 · 후방 경고 · 승인 이력<br>"
        "• 로봇 도착/복귀/정지 응답 기록",
        276, 48, 240, 172, S_DB_CARD, parent="g_db")

    d.v("db_snap",
        "<b>③ 증빙 사진</b> <small>(event_snapshots)</small><br><hr>"
        "• 사고·접근 촬영 사진(JPEG 직접 저장)<br>"
        "• 촬영 시점 위치 · 신뢰도 · 근거<br>"
        "• 타임라인과 1:1 연결",
        534, 48, 240, 172, S_DB_CARD, parent="g_db")

    d.v("db_dn",
        "<b>④ 감시 공백 이력</b> <small>(downtime_logs)</small><br><hr>"
        "• 충전 · 통신 끊김 · 긴급 정지 기록<br>"
        "• 시작 ~ 종료 시각 (진행 중 표시)<br>"
        "• 관련 사건 연결 (선택)",
        18, 250, 240, 146, S_DB_CARD, parent="g_db")

    d.v("db_view",
        "<b>⑤ 사건+대표사진 통합 뷰</b><br><hr>"
        "• 목록 화면: 사건 현황 + 최신 사진 1장<br>"
        "• 상세 화면: 타임라인 + 사진 전체 조회",
        276, 250, 498, 108, S_DB_CARD, parent="g_db")

    d.v("db_119",
        "<b>[2단계] 모의 119 신고 기록</b><br>"
        "선호출 · 인원 추가 · 재시도 · 접수번호",
        276, 382, 240, 114, S_DB_CARD_DASH, parent="g_db")

    d.v("db_def",
        "<b>[2단계] 도로 결함 후보</b><br>"
        "포트홀·차선 손상 위치 · 승인 여부<br><small>(승인 전 주행 지도 변경 0회)</small>",
        534, 382, 240, 114, S_DB_CARD_DASH, parent="g_db")

    d.e("edb_1", "db_ev", "db_hist", "1:N", parent="g_db")
    d.e("edb_2", "db_hist", "db_snap", "1:1", parent="g_db")
    d.e("edb_3", "db_dn", "db_ev", "연결", dashed=True, parent="g_db")

    # PC3 내부 연결선 (우측 전용 DB 통로 x=796, 808, 820)
    d.e("ep3_st", "p3_d_st", "p3_st_tx", "예", parent="z_pc3")
    d.e("ep3_1", "p3_ws", "p3_inc", "사고 신호", parent="z_pc3")
    d.e("ep3_2", "p3_inc", "g_db", "사건 저장", parent="z_pc3", waypoints=[(796, 189), (796, 1712)])
    d.e("ep3_3", "p3_rel", "g_db", "이력 기록", dashed=True, parent="z_pc3", waypoints=[(808, 287), (808, 1712)])
    d.e("ep3_4", "op_d_evac", "op_evac_ok", "예", parent="g_op")
    d.e("ep3_5", "op_d_evac", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(10, 75), (10, 570)])
    d.e("ep3_6", "op_d_hand", "op_hand_ok", "예", parent="g_op")
    d.e("ep3_7", "op_d_hand", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(20, 201), (20, 584)])
    d.e("ep3_8", "op_d_cls", "op_cls_ok", "예", parent="g_op")
    d.e("ep3_9", "op_d_cls", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(30, 329), (30, 598)])
    d.e("ep3_10", "op_d_ack", "op_done", "예", parent="g_op")
    d.e("ep3_11", "op_d_ack", "op_rej", "아니오", dashed=True, parent="g_op", waypoints=[(40, 461), (40, 612)])
    d.e("ep3_12", "g_op", "g_db", "승인 저장", parent="z_pc3", waypoints=[(820, 705), (820, 1712)])
    d.e("ep3_16", "p3_d_evid", "p3_evid_ok", "예", parent="g_media")
    d.e("ep3_17", "p3_d_evid", "p3_evid_no", "아니오", dashed=True, parent="g_media", waypoints=[(99, 224), (615, 224)])
    d.e("ep3_18", "p3_d_hb", "p3_hold_tx", "예", parent="g_hold")
    d.e("ep3_19", "p3_hold_tx", "p3_d_hack", "", parent="g_hold")
    d.e("ep3_20", "p3_d_hack", "p3_hack_ok", "예", parent="g_hold")
    d.e("ep3_21", "p3_d_hack", "p3_hack_no", "아니오", dashed=True, parent="g_hold")
    d.e("ep3_22", "p3_hack_ok", "g_db", "공백 기록", dashed=True, parent="z_pc3", waypoints=[(194, 1696), (194, 1712)])

    # ==========================================================================
    # ZONE 3-A (x=2140, y=96, w=940, h=1250): PC 1 (R1 전방 감독 · 라운딩 분리!)
    # ==========================================================================
    d.v("z_pc1", "3-A. PC 1 (R1 전방 감독 전담 · 도메인 3 · GPU 영상 인식 + 자율주행)", 2140, 96, 940, 1250, S_ZONE_PC)

    # Row 1: 출동 전 점검 -> 대기 -> 순찰 시작 -> 순찰 주행
    d.v("r1_pre", "출동 전 점검<br><small>지도·센서 확인</small>", 20, 56, 124, 56, S_BOX_B, parent="z_pc1")
    d.v("r1_d_bat", "배터리<br>충분한가?", 168, 50, 98, 68, S_DIA, parent="z_pc1")
    d.v("r1_d_st", "대기 중<br>순찰 시작?", 290, 50, 110, 68, S_DIA, parent="z_pc1")
    d.v("r1_und", "충전기 출발 &amp;<br>위치 맞추기", 424, 56, 124, 56, S_BOX, parent="z_pc1")
    d.v("r1_d_loc", "위치 정렬<br>정확한가?", 572, 50, 98, 68, S_DIA, parent="z_pc1")
    d.v("r1_pat", "순찰 주행 · 대기 감시<br><small>충전 필요 시 도킹</small>", 700, 56, 216, 56, S_BOX_B, parent="z_pc1")

    d.e("er1_0", "r1_pre", "r1_d_bat", "", parent="z_pc1")
    d.e("er1_1", "r1_d_bat", "r1_d_st", "예", parent="z_pc1")
    d.e("er1_2", "r1_d_st", "r1_und", "예", parent="z_pc1")
    d.e("er1_3", "r1_und", "r1_d_loc", "", parent="z_pc1")
    d.e("er1_4", "r1_d_loc", "r1_pat", "예", parent="z_pc1")

    # Row 2: R1 전방 영상 인식 (Vision)
    d.v("g_v1", "① R1 전방 영상 인식 (객체 탐지·추적 · 의미지도 · 사고 판정)", 20, 144, 900, 210, S_SUB, parent="z_pc1")
    d.v("v1_det", "객체 탐지·추적<br><small>RT-DETR + ByteTrack</small>", 16, 40, 146, 54, S_BOX, parent="g_v1")
    d.v("v1_roi", "승인 의미지도<br><small>차로·갓길 영역 확인</small>", 16, 108, 146, 50, S_BOX, parent="g_v1")
    d.v("v1_jud", "사고 판정<br><small>정차·차단 분석</small>", 196, 42, 126, 52, S_BOX_B, parent="g_v1")
    d.v("v1_d_acc", "사고 확정?<br><small>(정체 제외)</small>", 356, 36, 106, 68, S_DIA, parent="g_v1")
    d.v("v1_d_ok", "정상 근거<br>충분한가?", 356, 110, 106, 54, S_DIA, parent="g_v1")
    d.v("v1_map", "지도 좌표 변환<br><small>증빙 사진 캡처</small>", 496, 42, 134, 52, S_BOX, parent="g_v1")
    d.v("v1_tx", "사고 · 사진 전송<br><small>중앙 서버 보고</small>", 664, 42, 216, 52, S_BOX_B, parent="g_v1")
    d.v("v1_s2", "[2단계 점선] 평시 택1: 포트홀·차선 / 인원 추적 / 이상 주행 의심 (비상 시 즉시 중단 · 종료 후 재개)", 16, 168, 868, 32, S_SUB_DASH, parent="g_v1")

    d.e("ev1_1", "v1_det", "v1_jud", "추적 결과", parent="g_v1")
    d.e("ev1_1b", "v1_roi", "v1_jud", "차로 영역", parent="g_v1")
    d.e("ev1_2", "v1_jud", "v1_d_acc", "", parent="g_v1")
    d.e("ev1_3", "v1_d_acc", "v1_d_ok", "아니오", parent="g_v1")
    d.e("ev1_4", "v1_d_acc", "v1_map", "예(사고)", parent="g_v1")
    d.e("ev1_5", "v1_map", "v1_tx", "사고 좌표", parent="g_v1")

    # Row 3: R1 Nav2 (3번째 사진 스타일의 세로 블록!) + 좌/우 배치·인원대피 흐름
    # Left: Nav2 Vertical Stack (x=20, y=376, w=290, h=420)
    d.v("nav1", "Nav2 (R1 자율주행)", 20, 376, 290, 420, S_NAV_BOX, parent="z_pc1")
    d.v("n1_map", "지도 불러오기<br><small>map_server · map.yaml</small>", 25, 42, 240, 52, S_BOX, parent="nav1")
    d.v("n1_loc", "현재 위치 찾기<br><small>amcl (라이다·바퀴 정합)</small>", 25, 114, 240, 52, S_BOX, parent="nav1")
    d.v("n1_pln", "목표 · 전체 경로 계획<br><small>bt_navigator → planner_server</small>", 25, 186, 240, 52, S_BOX, parent="nav1")
    d.v("n1_ctl", "주행 속도 제어 · 회피<br><small>controller_server · behavior_server</small>", 25, 258, 240, 52, S_BOX, parent="nav1")
    d.v("n1_col", "속도 다듬기 · 충돌 방지<br><small>velocity_smoother → collision_monitor</small>", 25, 330, 240, 56, S_BOX_B, parent="nav1")

    d.e("en1_1", "n1_map", "n1_loc", "", parent="nav1")
    d.e("en1_2", "n1_loc", "n1_pln", "", parent="nav1")
    d.e("en1_3", "n1_pln", "n1_ctl", "", parent="nav1")
    d.e("en1_4", "n1_ctl", "n1_col", "", parent="nav1")

    # Right of Nav2: ② 전방 배치 & 도착 확인 (x=336, y=376, w=584, h=190)
    d.v("g_dep1", "② R1 전방 배치 실행 (사고 전방 안전지점 이동)", 336, 376, 584, 190, S_SUB, parent="z_pc1")
    d.v("d1_go", "전방 배치 목표 수신<br><small>순찰 중단 → Nav2 전달</small>", 16, 44, 158, 56, S_BOX_B, parent="g_dep1")
    d.v("d1_arr", "전방 위치<br>도착했나?", 210, 36, 114, 72, S_DIA, parent="g_dep1")
    d.v("d1_ack", "배치 완료 보고<br><small>전방 감시 시작</small>", 366, 44, 198, 56, S_BOX_B, parent="g_dep1")
    d.v("d1_re", "길 막힘 시 다른 경로 재시도 (시간 초과 시 실패 보고 · 긴급 정지)", 16, 126, 548, 44, S_BOX, parent="g_dep1")

    d.e("ed1_1", "d1_go", "d1_arr", "", parent="g_dep1")
    d.e("ed1_2", "d1_arr", "d1_ack", "예", parent="g_dep1")
    d.e("ed1_3", "d1_arr", "d1_re", "아니오(막힘)", dashed=True, parent="g_dep1")

    # Right of Nav2 (lower): ③ 인원 확인 · 조건부 대피 · 자체 회피 (x=336, y=586, w=584, h=210)
    d.v("g_ev1", "③ R1 인원 확인 · 대피 안내 · 자체 회피", 336, 586, 584, 210, S_SUB, parent="z_pc1")
    d.v("e1_rx", "회피 명령 수신<br><small>현장 인원수 확인</small>", 16, 44, 134, 56, S_BOX, parent="g_ev1")
    d.v("e1_d", "인원·경로<br>안전한가?", 174, 36, 108, 72, S_DIA, parent="g_ev1")
    d.v("e1_go", "대피 음성·화면 안내<br>&amp; 로봇 자체 회피", 308, 44, 134, 56, S_BOX_B, parent="g_ev1")
    d.v("e1_tx", "인원·사진 보고<br><small>중앙 서버</small>", 462, 44, 106, 56, S_BOX_B, parent="g_ev1")
    d.v("e1_blk", "인식 불명 / 경로 위험 시 → 위험 방향 안내 차단 · 안전 정지 후 재확인", 16, 136, 552, 52, S_BOX, parent="g_ev1")

    d.e("ee1_1", "e1_rx", "e1_d", "", parent="g_ev1")
    d.e("ee1_2", "e1_d", "e1_go", "예", parent="g_ev1")
    d.e("ee1_3", "e1_go", "e1_tx", "", parent="g_ev1")
    d.e("ee1_4", "e1_d", "e1_blk", "아니오", dashed=True, parent="g_ev1")

    # Connect Nav2 <-> Deploy
    d.e("e_d1_n1", "d1_go", "n1_pln", "목표 전달", parent="z_pc1")

    # Row 4: R1 복귀·충전 도킹 (END)
    d.v("g_ret1", "④ R1 종료 승인 후 안전 복귀 &amp; 충전 도킹 (종료)", 20, 824, 900, 174, S_SUB, parent="z_pc1")
    d.v("rt1_cmd", "복귀 명령 수신<br><small>종료 승인 확인</small>", 18, 46, 148, 56, S_BOX_B, parent="g_ret1")
    d.v("rt1_nav", "안전 경로 복귀<br>&amp; 충전기 도킹", 206, 46, 152, 56, S_BOX, parent="g_ret1")
    d.v("rt1_d", "도킹 완료?", 398, 38, 110, 72, S_DIA, parent="g_ret1")
    d.v("rt1_ack", "복귀 완료 보고<br><small>중앙 서버</small>", 548, 46, 140, 56, S_BOX, parent="g_ret1")
    d.v("r1_end", "종료<br><small>순찰 재개</small>", 736, 40, 120, 68, S_TERM, parent="g_ret1")

    d.e("ert1_1", "rt1_cmd", "rt1_nav", "", parent="g_ret1")
    d.e("ert1_2", "rt1_nav", "rt1_d", "", parent="g_ret1")
    d.e("ert1_3", "rt1_d", "rt1_ack", "예", parent="g_ret1")
    d.e("ert1_4", "rt1_ack", "r1_end", "", parent="g_ret1")

    # Row 5: R1 로컬 안전 감시 (긴급 정지 · 배터리 보호)
    d.v("g_fs1", "R1 안전 감시 · 긴급 정지 · 배터리 보호 (전 구간 예외)", 20, 1024, 900, 200, S_SUB_DASH, parent="z_pc1")
    d.v("fs1_d", "긴급정지 · 단절<br>위험 저전압?", 18, 40, 146, 72, S_DIA, parent="g_fs1")
    d.v("fs1_can", "진행 중인 주행 취소<br>&amp; 신규 이동 차단", 204, 48, 168, 56, S_BOX_B, parent="g_fs1")
    d.v("fs1_stp", "즉시 바퀴 정지<br>+ 화면·LED 대체 경고", 412, 48, 178, 56, S_BOX_B, parent="g_fs1")
    d.v("fs1_ack", "정지 완료 보고<br><small>담당자 복구 대기</small>", 632, 48, 240, 56, S_BOX, parent="g_fs1")
    d.v("fs1_bat", "평시 순찰 중 배터리 부족 감지 → 순찰 중단 · 충전기 자동 복귀 도킹 + 감시 공백(충전) 기록", 18, 136, 854, 44, S_BOX, parent="g_fs1")

    d.e("efs1_1", "fs1_d", "fs1_can", "예", parent="g_fs1")
    d.e("efs1_2", "fs1_can", "fs1_stp", "", parent="g_fs1")
    d.e("efs1_3", "fs1_stp", "fs1_ack", "", parent="g_fs1")

    # ==========================================================================
    # ZONE 3-B (x=2140, y=1380, w=940, h=980): PC 2 (R2 후방 경계 · 라운딩 분리!)
    # ==========================================================================
    d.v("z_pc2", "3-B. PC 2 (R2 후방 경계 전담 · 도메인 4 · 접근 차량 추적 + 자율주행)", 2140, 1380, 940, 980, S_ZONE_PC)

    # Row 1: 출동 전 점검 -> 대기 -> 순찰 시작 -> 순찰 주행
    d.v("r2_pre", "출동 전 점검<br><small>동일 지도·센서</small>", 20, 56, 124, 56, S_BOX_B, parent="z_pc2")
    d.v("r2_d_bat", "배터리<br>충분한가?", 168, 50, 98, 68, S_DIA, parent="z_pc2")
    d.v("r2_d_st", "대기 중<br>순찰 시작?", 290, 50, 110, 68, S_DIA, parent="z_pc2")
    d.v("r2_und", "충전기 출발 &amp;<br>위치 맞추기", 424, 56, 124, 56, S_BOX, parent="z_pc2")
    d.v("r2_d_loc", "위치 정렬<br>정확한가?", 572, 50, 98, 68, S_DIA, parent="z_pc2")
    d.v("r2_pat", "순찰 주행 · 대기 감시<br><small>충전 필요 시 도킹</small>", 700, 56, 216, 56, S_BOX_B, parent="z_pc2")

    d.e("er2_0", "r2_pre", "r2_d_bat", "", parent="z_pc2")
    d.e("er2_1", "r2_d_bat", "r2_d_st", "예", parent="z_pc2")
    d.e("er2_2", "r2_d_st", "r2_und", "예", parent="z_pc2")
    d.e("er2_3", "r2_und", "r2_d_loc", "", parent="z_pc2")
    d.e("er2_4", "r2_d_loc", "r2_pat", "예", parent="z_pc2")

    # Row 2: Left = Nav2 Vertical Stack (3번째 사진 스타일!), Right = 후방 배치 + 후방 경고/접근 추적
    d.v("nav2", "Nav2 (R2 자율주행)", 20, 144, 290, 420, S_NAV_BOX, parent="z_pc2")
    d.v("n2_map", "지도 불러오기<br><small>map_server · map.yaml</small>", 25, 42, 240, 52, S_BOX, parent="nav2")
    d.v("n2_loc", "현재 위치 찾기<br><small>amcl (라이다·바퀴 정합)</small>", 25, 114, 240, 52, S_BOX, parent="nav2")
    d.v("n2_pln", "목표 · 전체 경로 계획<br><small>bt_navigator → planner_server</small>", 25, 186, 240, 52, S_BOX, parent="nav2")
    d.v("n2_ctl", "주행 속도 제어 · 회피<br><small>controller_server · behavior_server</small>", 25, 258, 240, 52, S_BOX, parent="nav2")
    d.v("n2_col", "속도 다듬기 · 충돌 방지<br><small>velocity_smoother → collision_monitor</small>", 25, 330, 240, 56, S_BOX_B, parent="nav2")

    d.e("en2_1", "n2_map", "n2_loc", "", parent="nav2")
    d.e("en2_2", "n2_loc", "n2_pln", "", parent="nav2")
    d.e("en2_3", "n2_pln", "n2_ctl", "", parent="nav2")
    d.e("en2_4", "n2_ctl", "n2_col", "", parent="nav2")

    # Right top: ① 후방 2m 배치
    d.v("g_dep2", "① R2 후방 경계 배치 (사고차 뒤 안전거리 이동 · 삼각대 대체)", 336, 144, 584, 186, S_SUB, parent="z_pc2")
    d.v("d2_go", "후방 배치 목표 수신<br><small>순찰 중단 → Nav2 전달</small>", 16, 44, 158, 56, S_BOX_B, parent="g_dep2")
    d.v("d2_arr", "후방 위치<br>도착했나?", 210, 36, 114, 72, S_DIA, parent="g_dep2")
    d.v("d2_ack", "배치 완료 보고<br><small>후방 경고 즉시 시작</small>", 366, 44, 198, 56, S_BOX_B, parent="g_dep2")
    d.v("d2_re", "길 막힘 시 다른 경로 재시도 (시간 초과 시 실패 보고 · 긴급 정지)", 16, 124, 548, 44, S_BOX, parent="g_dep2")

    d.e("ed2_1", "d2_go", "d2_arr", "", parent="g_dep2")
    d.e("ed2_2", "d2_arr", "d2_ack", "예", parent="g_dep2")
    d.e("ed2_3", "d2_arr", "d2_re", "아니오(막힘)", dashed=True, parent="g_dep2")
    d.e("e_d2_n2", "d2_go", "n2_pln", "목표 전달", parent="z_pc2")

    # Right bottom: ② 후방 경고 유지 & 접근 차량 감시 (Vision)
    d.v("g_v2", "② R2 후방 경고 유지 &amp; 접근 차량 위험 추적 (RT-DETR · ByteTrack)", 336, 350, 584, 214, S_SUB, parent="z_pc2")
    d.v("v2_wrn", "후방 경고 유지<br><small>음향·화면·LED</small>", 16, 44, 114, 56, S_BOX_B, parent="g_v2")
    d.v("v2_trk", "접근 차량 추적<br><small>거리·충돌시간 계산</small>", 154, 44, 134, 56, S_BOX, parent="g_v2")
    d.v("v2_d", "비정상 접근<br>위험한가?", 312, 36, 112, 72, S_DIA, parent="g_v2")
    d.v("v2_ev", "회피 신호 전송<br><small>최우선 + 사진</small>", 450, 44, 118, 56, S_BOX_B, parent="g_v2")
    d.v("v2_ok", "정상 감속 시 → 후방 경고·감시 유지  |  인식 불명 시 → 경고 유지·안전 정지", 16, 140, 552, 52, S_BOX, parent="g_v2")

    d.e("ev2_1", "v2_wrn", "v2_trk", "", parent="g_v2")
    d.e("ev2_2", "v2_trk", "v2_d", "", parent="g_v2")
    d.e("ev2_3", "v2_d", "v2_ev", "예(위험)", parent="g_v2")
    d.e("ev2_4", "v2_d", "v2_ok", "아니오", parent="g_v2")

    # Row 3: R2 복귀·충전 도킹 (END)
    d.v("g_ret2", "③ R2 종료 승인 후 경고 해제 · 복귀 &amp; 충전 도킹 (종료)", 20, 588, 900, 168, S_SUB, parent="z_pc2")
    d.v("rt2_cmd", "복귀 명령 수신<br><small>후방 경고 끄기</small>", 18, 44, 148, 56, S_BOX_B, parent="g_ret2")
    d.v("rt2_nav", "안전 경로 복귀<br>&amp; 충전기 도킹", 206, 44, 152, 56, S_BOX, parent="g_ret2")
    d.v("rt2_d", "도킹 완료?", 398, 36, 110, 72, S_DIA, parent="g_ret2")
    d.v("rt2_ack", "복귀 완료 보고<br><small>중앙 서버</small>", 548, 44, 140, 56, S_BOX, parent="g_ret2")
    d.v("r2_end", "종료<br><small>순찰 재개</small>", 736, 38, 120, 68, S_TERM, parent="g_ret2")

    d.e("ert2_1", "rt2_cmd", "rt2_nav", "", parent="g_ret2")
    d.e("ert2_2", "rt2_nav", "rt2_d", "", parent="g_ret2")
    d.e("ert2_3", "rt2_d", "rt2_ack", "예", parent="g_ret2")
    d.e("ert2_4", "rt2_ack", "r2_end", "", parent="g_ret2")

    # Row 4: R2 로컬 안전 감시 (긴급 정지 · 배터리 보호)
    d.v("g_fs2", "R2 안전 감시 · 긴급 정지 · 배터리 보호 (전 구간 예외)", 20, 778, 900, 180, S_SUB_DASH, parent="z_pc2")
    d.v("fs2_d", "긴급정지 · 단절<br>위험 저전압?", 18, 38, 146, 68, S_DIA, parent="g_fs2")
    d.v("fs2_can", "진행 중인 주행 취소<br>&amp; 신규 이동 차단", 204, 44, 168, 56, S_BOX_B, parent="g_fs2")
    d.v("fs2_stp", "즉시 바퀴 정지<br>+ 화면·LED 대체 경고", 412, 44, 178, 56, S_BOX_B, parent="g_fs2")
    d.v("fs2_ack", "정지 완료 보고<br><small>담당자 복구 대기</small>", 632, 44, 240, 56, S_BOX, parent="g_fs2")
    d.v("fs2_bat", "평시 순찰 중 배터리 부족 감지 → 순찰 중단 · 충전기 자동 복귀 도킹 + 감시 공백(충전) 기록", 18, 122, 854, 40, S_BOX, parent="g_fs2")

    d.e("efs2_1", "fs2_d", "fs2_can", "예", parent="g_fs2")
    d.e("efs2_2", "fs2_can", "fs2_stp", "", parent="g_fs2")
    d.e("efs2_3", "fs2_stp", "fs2_ack", "", parent="g_fs2")

    # ==========================================================================
    # ZONE 4-A (x=3340, y=96, w=360, h=1250): AMR 1 (R1) 하드웨어 (라운딩 분리!)
    # ==========================================================================
    d.v("z_amr1", "4-A. AMR 1 (R1 · 도메인 3)", 3340, 96, 360, 1250, S_ZONE_PC)
    d.v("hw1_sns", "Create3 센서 (R1)<br><small>바퀴 주행거리 · 배터리 · 충전 상태</small>", 24, 52, 312, 66, S_BOX_B, parent="z_amr1")
    d.v("hw1_cam", "OAK-D 전방 카메라 (R1)<br><small>전방 사고 · 인원 영상 촬영</small>", 24, 180, 312, 66, S_BOX_B, parent="z_amr1")
    d.v("hw1_lid", "RPLIDAR 레이저 스캐너 (R1)<br><small>주변 거리 360도 스캔</small>", 24, 420, 312, 62, S_BOX_B, parent="z_amr1")
    d.v("hw1_drv", "Create3 주행 바퀴 (R1)<br><small>순찰 · 전방 배치 · 자체 회피</small>", 24, 524, 312, 62, S_BOX_B, parent="z_amr1")
    d.v("hw1_aud", "스피커 · 화면 · LED (R1)<br><small>현장 대피 음성·시각 안내</small>", 24, 650, 312, 66, S_BOX_B, parent="z_amr1")
    d.v("hw1_dck", "충전 도킹 장치 (R1)<br><small>충전기 출발 / 자동 복귀 도킹</small>", 24, 868, 312, 66, S_BOX_B, parent="z_amr1")
    d.v("hw1_stp", "긴급 정지 구동부 (R1)<br><small>즉시 정지 (/cmd_vel = 0)</small>", 24, 1072, 312, 66, S_BOX_B, parent="z_amr1")

    # ==========================================================================
    # ZONE 4-B (x=3340, y=1380, w=360, h=980): AMR 2 (R2) 하드웨어 (라운딩 분리!)
    # ==========================================================================
    d.v("z_amr2", "4-B. AMR 2 (R2 · 도메인 4)", 3340, 1380, 360, 980, S_ZONE_PC)
    d.v("hw2_sns", "Create3 센서 (R2)<br><small>바퀴 주행거리 · 배터리 · 충전 상태</small>", 24, 52, 312, 66, S_BOX_B, parent="z_amr2")
    d.v("hw2_lid", "RPLIDAR 레이저 스캐너 (R2)<br><small>주변 거리 360도 스캔</small>", 24, 178, 312, 62, S_BOX_B, parent="z_amr2")
    d.v("hw2_drv", "Create3 주행 바퀴 (R2)<br><small>순찰 · 후방 2m 경계 배치</small>", 24, 272, 312, 62, S_BOX_B, parent="z_amr2")
    d.v("hw2_cam", "OAK-D 후방 카메라 (R2)<br><small>뒤에서 접근하는 차량 촬영</small>", 24, 378, 312, 66, S_BOX_B, parent="z_amr2")
    d.v("hw2_aud", "스피커 · 화면 · LED (R2)<br><small>후방 경고 출력 (삼각대 대체)</small>", 24, 474, 312, 66, S_BOX_B, parent="z_amr2")
    d.v("hw2_dck", "충전 도킹 장치 (R2)<br><small>충전기 출발 / 자동 복귀 도킹</small>", 24, 632, 312, 66, S_BOX_B, parent="z_amr2")
    d.v("hw2_stp", "긴급 정지 구동부 (R2)<br><small>즉시 정지 (/cmd_vel = 0)</small>", 24, 822, 312, 66, S_BOX_B, parent="z_amr2")

    # ==========================================================================
    # CROSS-ZONE EDGES — Unique X-lanes per corridor (ZERO OVERLAP!)
    # ==========================================================================

    # --- Corridor 1 (x = 760 .. 1020, 260px) : UI <-> PC 3 ---
    # Unique x lanes: 786, 814, 842, 870, 898, 926, 954, 982
    d.e("x_p3_ui_push", "p3_ws", "ui_sec_st", "실시간 상태·지도 갱신")
    d.e("x_ui_start", "p_start", "p3_d_st", "순찰 시작 요청", waypoints=[(786, 1007), (786, 180)])
    d.e("x_ui_evac", "p_evac", "op_d_evac", "대피 확인 요청", waypoints=[(814, 1073), (814, 551)])
    d.e("x_ui_hand", "p_hand", "op_d_hand", "인계 기록 요청", waypoints=[(842, 1139), (842, 677)])
    d.e("x_ui_cls", "p_close", "op_d_cls", "종료 승인 요청", waypoints=[(870, 1205), (870, 805)])
    d.e("x_p3_ui_ok", "op_done", "p_tl_ok", "정상 처리 결과", waypoints=[(898, 937), (898, 1289)])
    d.e("x_p3_ui_err", "op_rej", "p_tl_err", "실패·거절·미확인 사유", dashed=True, waypoints=[(926, 1066), (926, 1367)])
    d.e("x_ui_vid", "p_vid", "p3_vid", "선택 영상 요청", waypoints=[(954, 1445), (954, 1228)])
    d.e("x_ui_evid", "p_evid", "p3_d_evid", "증빙 사진 요청", waypoints=[(982, 1511), (982, 1327)])
    d.e("x_ui_hold", "p_hold", "p3_d_hb", "긴급 정지 요청", dashed=True)

    # --- Corridor 2 (x = 1860 .. 2140, 280px) : PC 3 <-> PC 1 / PC 2 ---
    # Unique x lanes: 1882, 1906, 1930, 1954, 1978, 2002, 2026, 2050, 2074, 2098, 2120
    d.e("x_p3_st1", "p3_st_tx", "r1_d_st", "순찰 시작 (R1)", waypoints=[(1882, 181), (1882, 180)])
    d.e("x_p3_st2", "p3_st_tx", "r2_d_st", "순찰 시작 (R2)", waypoints=[(1906, 196), (1906, 1464)])
    d.e("x_v1_inc", "v1_tx", "p3_inc", "사고 감지 + 사진 (R1)", waypoints=[(1930, 308), (1930, 285)])
    d.e("x_p3_dp1", "p3_inc", "d1_go", "전방 배치 명령 (R1)", waypoints=[(1954, 300), (1954, 544)])
    d.e("x_p3_dp2", "p3_inc", "d2_go", "후방 2m 배치 명령 (R2)", waypoints=[(1978, 312), (1978, 1596)])
    d.e("x_v2_ev", "v2_ev", "p3_rel", "⚡ 접근 위험 회피 신호 (R2)", waypoints=[(2002, 1802), (2002, 383)])
    d.e("x_p3_ev", "p3_rel", "e1_rx", "⚡ 최우선 회피 명령 (→R1)", waypoints=[(2026, 396), (2026, 754)])
    d.e("x_e1_cnt", "e1_tx", "g_db", "인원수 + 사진 저장 (R1)", waypoints=[(2050, 774), (2050, 1960)])
    d.e("x_p3_rt1", "op_cls_ok", "rt1_cmd", "복귀·도킹 명령 (R1)", waypoints=[(2074, 805), (2074, 994)])
    d.e("x_p3_rt2", "op_cls_ok", "rt2_cmd", "경고해제·복귀 명령 (R2)", waypoints=[(2098, 818), (2098, 2040)])
    d.e("x_p3_hd1", "p3_hold_tx", "fs1_d", "긴급 정지 명령 (R1)", dashed=True, waypoints=[(2120, 1508), (2120, 1196)])
    d.e("x_p3_hd2", "p3_hold_tx", "fs2_d", "긴급 정지 명령 (R2)", dashed=True, waypoints=[(2120, 1520), (2120, 2230)])

    # --- Corridor 3 (x = 3080 .. 3340, 260px) : PC 1 <-> AMR 1 & PC 2 <-> AMR 2 (1:1 직선!) ---
    # R1 <-> PC 1
    d.e("x_h1_sns", "hw1_sns", "r1_pat", "/odom · /battery · /dock_status")
    d.e("x_h1_cam", "hw1_cam", "v1_tx", "/oakd/rgb/compressed (전방 영상)")
    d.e("x_h1_lid", "hw1_lid", "d1_ack", "/scan (라이다 스캔)")
    d.e("x_h1_drv", "g_dep1", "hw1_drv", "/cmd_vel (자율주행 이동)")
    d.e("x_h1_aud", "e1_tx", "hw1_aud", "/cmd_audio · /hmi (대피 안내)")
    d.e("x_h1_dck", "r1_end", "hw1_dck", "/dock · /undock (충전 도킹)")
    d.e("x_h1_stp", "fs1_ack", "hw1_stp", "/cmd_vel = 0 (즉시 정지)", dashed=True)

    # R2 <-> PC 2
    d.e("x_h2_sns", "hw2_sns", "r2_pat", "/odom · /battery · /dock_status")
    d.e("x_h2_lid", "hw2_lid", "d2_ack", "/scan (라이다 스캔)")
    d.e("x_h2_drv", "g_dep2", "hw2_drv", "/cmd_vel (후방 2m 이동)")
    d.e("x_h2_cam", "hw2_cam", "v2_ev", "/oakd/rgb/compressed (후방 영상)")
    d.e("x_h2_aud", "v2_ev", "hw2_aud", "/cmd_audio · /hmi (후방 경고)")
    d.e("x_h2_dck", "r2_end", "hw2_dck", "/dock · /undock (충전 도킹)")
    d.e("x_h2_stp", "fs2_ack", "hw2_stp", "/cmd_vel = 0 (즉시 정지)", dashed=True)

    repo_root = Path(__file__).resolve().parents[2]
    d.save(repo_root / "docs" / "diagrams" / "amr_lifecycle_architecture.drawio")


if __name__ == "__main__":
    build()
