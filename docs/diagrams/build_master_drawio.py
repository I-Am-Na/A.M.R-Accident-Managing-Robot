#!/usr/bin/env python3
"""
A.M.R 전체 시스템 마스터 아키텍처 draw.io (4개 탭) 생성기
생성 결과: docs/diagrams/amr_master_architecture.drawio

탭 구성:
  1. 01. 전체 시스템 아키텍처 (하드웨어 5분할: AMR1 | PC1 | PC3 | PC2 | AMR2)
  2. 02. UI 버튼 → API → 브릿지 → ROS2 제어 흐름 (End-to-End)
  3. 03. DB 데이터 흐름 & ERD (출처 → 테이블/컬럼 → 조회)
  4. 04. 전체 라이프사이클 FSM & 분기 로직 (PRECHECK ~ SAFE_HOLD)
"""

from pathlib import Path
import xml.etree.ElementTree as ET


class DrawioPage:
    def __init__(self, page_id: str, name: str, width: int = 2800, height: int = 1700):
        self.page_id = page_id
        self.name = name
        self.width = width
        self.height = height
        self.cells: list[ET.Element] = []
        self._ids: set[str] = {"0", "1"}

        c0 = ET.Element("mxCell", id="0")
        c1 = ET.Element("mxCell", id="1", parent="0")
        self.cells.extend([c0, c1])

    def _register(self, cid: str):
        if cid in self._ids:
            raise ValueError(f"Duplicate cell id '{cid}' in page '{self.name}'")
        self._ids.add(cid)

    def add_vertex(
        self,
        cid: str,
        value: str,
        x: int,
        y: int,
        w: int,
        h: int,
        style: str,
        parent: str = "1",
    ):
        self._register(cid)
        cell = ET.Element(
            "mxCell",
            id=cid,
            value=value,
            style=style,
            vertex="1",
            parent=parent,
        )
        ET.SubElement(
            cell,
            "mxGeometry",
            x=str(x),
            y=str(y),
            width=str(w),
            height=str(h),
            **{"as": "geometry"},
        )
        self.cells.append(cell)
        return cid

    def add_edge(
        self,
        cid: str,
        source: str,
        target: str,
        value: str = "",
        style: str = "",
        parent: str = "1",
    ):
        self._register(cid)
        base_style = (
            "edgeStyle=orthogonalEdgeStyle;rounded=1;orthogonalLoop=1;"
            "jettySize=auto;html=1;fontSize=11;fontStyle=1;labelBackgroundColor=#FFFFFF;"
        )
        full_style = base_style + style
        cell = ET.Element(
            "mxCell",
            id=cid,
            value=value,
            style=full_style,
            edge="1",
            source=source,
            target=target,
            parent=parent,
        )
        ET.SubElement(cell, "mxGeometry", relative="1", **{"as": "geometry"})
        self.cells.append(cell)
        return cid

    def to_diagram_element(self) -> ET.Element:
        diag = ET.Element("diagram", id=self.page_id, name=self.name)
        model = ET.SubElement(
            diag,
            "mxGraphModel",
            dx="1800",
            dy="1100",
            grid="1",
            gridSize="10",
            guides="1",
            tooltips="1",
            connect="1",
            arrows="1",
            fold="1",
            page="1",
            pageScale="1",
            pageWidth=str(self.width),
            pageHeight=str(self.height),
            background="#FFFFFF",
            math="0",
            shadow="0",
        )
        root = ET.SubElement(model, "root")
        for c in self.cells:
            root.append(c)
        return diag


# Reusable style presets
def lane_style(fill: str, stroke: str, font_color: str, start: int = 52) -> str:
    return (
        f"swimlane;whiteSpace=wrap;html=1;startSize={start};fillColor={fill};"
        f"strokeColor={stroke};strokeWidth=2;fontStyle=1;fontSize=14;"
        f"fontColor={font_color};rounded=1;arcSize=3;"
    )


def group_style(fill: str, stroke: str, font_color: str = "#0F172A", start: int = 32, dashed: bool = False) -> str:
    dash = "dashed=1;dashPattern=8 4;" if dashed else ""
    return (
        f"swimlane;whiteSpace=wrap;html=1;startSize={start};fillColor={fill};"
        f"strokeColor={stroke};strokeWidth=1.5;{dash}fontStyle=1;fontSize=12;"
        f"fontColor={font_color};rounded=1;arcSize=5;"
    )


def box_style(fill: str, stroke: str, font_color: str = "#0F172A", bold: bool = False, dashed: bool = False, align: str = "center", font_size: int = 11) -> str:
    dash = "dashed=1;dashPattern=6 4;" if dashed else ""
    fs = "fontStyle=1;" if bold else ""
    sp = "spacingLeft=8;spacingRight=6;" if align == "left" else ""
    return (
        f"rounded=1;whiteSpace=wrap;html=1;fillColor={fill};strokeColor={stroke};"
        f"strokeWidth=1.5;{dash}{fs}fontSize={font_size};fontColor={font_color};align={align};{sp}"
    )


def topic_style(stroke: str, fill: str = "#FFFFFF", font_color: str = "#0F172A", dashed: bool = False) -> str:
    dash = "dashed=1;" if dashed else ""
    return (
        f"rounded=0;whiteSpace=wrap;html=1;fillColor={fill};strokeColor={stroke};"
        f"strokeWidth=1.5;{dash}fontSize=11;fontStyle=1;fontColor={font_color};"
    )


def diamond_style(fill: str = "#FEF9C3", stroke: str = "#CA8A04", font_color: str = "#713F12") -> str:
    return (
        f"rhombus;whiteSpace=wrap;html=1;fillColor={fill};strokeColor={stroke};"
        f"strokeWidth=1.8;fontStyle=1;fontSize=11;fontColor={font_color};"
    )


def db_table_style(fill: str, stroke: str, font_color: str, start: int = 30, dashed: bool = False) -> str:
    dash = "dashed=1;dashPattern=6 4;" if dashed else ""
    return (
        f"swimlane;fontStyle=1;childLayout=stackLayout;horizontalStack=0;"
        f"resizeParent=1;resizeParentMax=0;horizontal=1;startSize={start};"
        f"collapsible=0;html=1;fillColor={fill};strokeColor={stroke};"
        f"strokeWidth=2;{dash}fontSize=13;fontColor={font_color};rounded=1;"
    )


def db_row_style(is_pk: bool = False, is_fk: bool = False) -> str:
    bg = "#FEF3C7" if is_pk else ("#E0E7FF" if is_fk else "#FFFFFF")
    bold = "fontStyle=1;" if (is_pk or is_fk) else ""
    return (
        f"text;strokeColor=#E2E8F0;fillColor={bg};align=left;verticalAlign=middle;"
        f"spacingLeft=8;spacingRight=6;overflow=hidden;rotatable=0;points=[[0,0.5],[1,0.5]];"
        f"portConstraint=eastwest;html=1;fontSize=11;{bold}fontColor=#0F172A;"
    )


# ==============================================================================
# TAB 1: 01. 전체 시스템 아키텍처 (레퍼런스 2단 3열 · 노드/스텝/분기/좌표변환 통합)
# ==============================================================================
def build_tab1() -> DrawioPage:
    p = DrawioPage("tab-1-master", "01. 전체 시스템 아키텍처 (2단 3열 · 하드웨어·노드·분기 상세)", width=2640, height=2070)

    # Header
    p.add_vertex(
        "t1_title",
        "A.M.R 전체 시스템 마스터 아키텍처 (상단: 라이프사이클 START→END  |  중단: PC 1·3·2  |  하단: AMR 1·통신 버스·AMR 2)",
        40, 14, 2200, 34,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=22;fontStyle=1;fontColor=#0F172A;",
    )
    p.add_vertex(
        "t1_sub",
        "표기 규칙:  파랑=ROS2 DDS(D3,R1)  |  주황=ROS2 DDS(D4,R2)  |  보라=WebSocket(PC1·2↔PC3)  |  청록=REST/스냅샷  |  빨강=긴급 회피(≤0.5s)·SAFE_HOLD(≤1.0s)  |  점선=2단계/선택  |  ◇=분기(Y/N 루프)",
        40, 48, 2560, 24,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=12;fontStyle=1;fontColor=#475569;",
    )

    # ==========================================================================
    # LIFECYCLE BAR (START -> ① ~ ⑧ -> END)  y=78, h=84
    # ==========================================================================
    p.add_vertex("lc_bar", "", 40, 78, 2560, 82, "rounded=1;whiteSpace=wrap;html=1;fillColor=#F8FAFC;strokeColor=#CBD5E1;strokeWidth=1.5;")
    lc_steps = [
        ("lc_s", "START<br><small>부팅·맵로드</small>", 14, 132, "ellipse;whiteSpace=wrap;html=1;fillColor=#DCFCE7;strokeColor=#16A34A;strokeWidth=2;fontStyle=1;fontSize=11;fontColor=#14532D;"),
        ("lc_1", "① PRECHECK<br><small>도킹·정렬≤0.15m</small>", 180, 185, box_style("#EFF6FF", "#2563EB", "#1E3A8A", bold=True)),
        ("lc_2", "② PATROL / IDLE<br><small>순찰≤35s·2차감시</small>", 400, 195, box_style("#EFF6FF", "#2563EB", "#1E3A8A", bold=True)),
        ("lc_3", "③ ASSESS<br><small>사고 vs 정체(오탐0)</small>", 630, 195, box_style("#FEF3C7", "#D97706", "#78350F", bold=True)),
        ("lc_4", "④ EMERGENCY<br><small>R1전방·R2후방2m≤20s</small>", 860, 210, box_style("#FEE2E2", "#DC2626", "#991B1B", bold=True)),
        ("lc_5", "⑤ WARN (R2)<br><small>후방경고·회피≤0.5s</small>", 1105, 195, box_style("#FFEDD5", "#EA580C", "#7C2D12", bold=True)),
        ("lc_6", "⑥ EVAC (R1)<br><small>인원≤1.5s·조건부대피</small>", 1335, 200, box_style("#EFF6FF", "#2563EB", "#1E3A8A", bold=True)),
        ("lc_7", "⑦ HANDOVER<br><small>관제 수동 대피·종료승인</small>", 1570, 215, box_style("#EDE9FE", "#7C3AED", "#4C1D95", bold=True)),
        ("lc_8", "⑧ RETURN / DOCK<br><small>경고해제·복귀·/dock≥90%</small>", 1820, 220, box_style("#DCFCE7", "#16A34A", "#14532D", bold=True)),
        ("lc_e", "END / 재개<br><small>PATROL 복귀</small>", 2075, 140, "ellipse;whiteSpace=wrap;html=1;fillColor=#DCFCE7;strokeColor=#16A34A;strokeWidth=2.5;fontStyle=1;fontSize=11;fontColor=#14532D;"),
        ("lc_sh", "⚡ 예외: SAFE_HOLD<br><small>전 구간 장애→/cmd_vel=0(≤1s)</small>", 2255, 290, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True, dashed=True)),
    ]
    for cid, lbl, lx, lw, st in lc_steps:
        p.add_vertex(cid, lbl, lx, 14, lw, 54, st, parent="lc_bar")
    lc_chain = ["lc_s", "lc_1", "lc_2", "lc_3", "lc_4", "lc_5", "lc_6", "lc_7", "lc_8", "lc_e"]
    for i in range(len(lc_chain) - 1):
        p.add_edge(f"elc_{i}", lc_chain[i], lc_chain[i + 1], "", "strokeColor=#475569;strokeWidth=1.8;", parent="lc_bar")

    # ==========================================================================
    # TOP ROW (y=178, h=1260): PC 1 (x=40, w=800) | PC 3 (x=920, w=800) | PC 2 (x=1800, w=800)
    # ==========================================================================

    # -------------------- TOP-LEFT: PC 1 (R1 전담) --------------------
    p.add_vertex(
        "l_pc1",
        "PC 1 — R1 전담 (i7 + RTX 4070)  |  ROS_DOMAIN_ID=3 · Fast DDS Discovery Server :11811",
        40, 178, 800, 1260,
        lane_style("#CCFBF1", "#0F766E", "#134E4A", start=44),
    )

    # PC1 Sub 1: Vision Pipeline (Step-by-step + Coordinate Transform + Loops)
    p.add_vertex(
        "g_p1_vis",
        "1. R1 GPU Vision Pipeline (accident_detector.py · person_counter.py · stage2_perception.py)",
        16, 56, 768, 430,
        group_style("#ECFDF5", "#059669", "#065F46", start=28),
        parent="l_pc1",
    )
    p.add_vertex("v1_sub", "Sub RGB/Depth<br><small>/compressed (640×480)</small>", 14, 42, 130, 50, box_style("#FFFFFF", "#059669", "#0F172A", bold=True), parent="g_p1_vis")
    p.add_vertex("v1_det", "Detect Vehicle/Person<br><small>GPU 추론 + 추적</small>", 172, 42, 140, 50, box_style("#FFFFFF", "#059669"), parent="g_p1_vis")
    p.add_vertex("v1_d_ok", "지연≤0.5s &amp;<br>조명 OK?", 340, 34, 108, 66, diamond_style(), parent="g_p1_vis")
    p.add_vertex("v1_fb", "OpenCV Fallback<br>/ UNKNOWN", 482, 42, 122, 50, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True), parent="g_p1_vis")
    p.add_vertex("v1_d_stop", "정차(≤0.05m/s,3s)<br>or 차로 차단?", 14, 128, 136, 68, diamond_style(), parent="g_p1_vis")
    p.add_vertex("v1_d_jam", "정상 정체인가?<br><small>(오탐 0건)</small>", 178, 128, 124, 68, diamond_style(), parent="g_p1_vis")
    p.add_vertex("v1_px", "Get BB Center<br><small>Pixel (u, v)</small>", 334, 136, 114, 52, box_style("#FFFFFF", "#059669"), parent="g_p1_vis")
    p.add_vertex("v1_map", "Depth/TF 변환<br><small>CAM(x,y,z)→MAP(x,y)</small>", 478, 136, 132, 52, box_style("#FFFFFF", "#059669"), parent="g_p1_vis")
    p.add_vertex("v1_tx_acc", "사고 확정 (≤2.0s)<br><small>WS incident_detected<br>POST /events/snapshot</small>", 634, 128, 124, 68, box_style("#DCFCE7", "#15803D", "#14532D", bold=True), parent="g_p1_vis")

    # Person count row
    p.add_vertex("v1_ev_rx", "WS evade_command<br><small>R1 비상 인원확인 개시</small>", 14, 232, 136, 52, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True), parent="g_p1_vis")
    p.add_vertex("v1_cnt", "Count Person<br><small>0~5명 (≤1.5s, ≥90%)</small>", 178, 232, 130, 52, box_style("#FFFFFF", "#059669"), parent="g_p1_vis")
    p.add_vertex("v1_d_path", "evac_path_safe?<br><small>(안전 경로 검증)</small>", 336, 224, 124, 68, diamond_style(), parent="g_p1_vis")
    p.add_vertex("v1_tx_cnt", "WS person_count<br><small>+ REST snapshot<br>+ 대피안내/회피 트리거</small>", 488, 226, 134, 64, box_style("#DCFCE7", "#15803D", "#14532D", bold=True), parent="g_p1_vis")
    p.add_vertex("v1_blk", "안내 차단 · 정지<br><small>is_unknown=true</small>", 644, 232, 114, 52, box_style("#FEF2F2", "#DC2626", "#991B1B"), parent="g_p1_vis")

    # Stage 2 Opt row + MJPEG
    p.add_vertex("v1_st2", "[2단계 점선] 택1 추론<br><small>Opt1 포트홀·차선 / Opt2 인원<br>Opt3 졸음·음주(낙하물 제외)</small>", 14, 326, 210, 74, box_style("#FFFBEB", "#D97706", "#78350F", dashed=True, align="left"), parent="g_p1_vis")
    p.add_vertex("v1_d_emg", "EMERGENCY<br>선점 수신?", 254, 330, 108, 66, diamond_style("#FFEDD5", "#EA580C", "#7C2D12"), parent="g_p1_vis")
    p.add_vertex("v1_st2_stop", "≤2.0s 즉시 중단<br><small>종료 후 ≤5.0s 재개</small>", 392, 336, 126, 54, box_style("#FFF7ED", "#EA580C", "#9A3412", bold=True, dashed=True), parent="g_p1_vis")
    p.add_vertex("v1_mjpeg", "mjpeg_streamer.py<br><small>GET /stream/R1 (10fps)<br>POST /events/snapshot</small>", 544, 332, 214, 62, box_style("#F0F9FF", "#0284C7", "#0C4A6E", bold=True), parent="g_p1_vis")

    # PC1 Vision internal edges
    p.add_edge("ev1_1", "v1_sub", "v1_det", "Img", "strokeColor=#059669;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_2", "v1_det", "v1_d_ok", "", "strokeColor=#059669;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_3", "v1_d_ok", "v1_fb", "No", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_4", "v1_d_ok", "v1_d_stop", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_5", "v1_d_stop", "v1_sub", "No", "strokeColor=#64748B;strokeWidth=1.2;", parent="g_p1_vis")
    p.add_edge("ev1_6", "v1_d_stop", "v1_d_jam", "Yes", "strokeColor=#D97706;fontColor=#B45309;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_7", "v1_d_jam", "v1_sub", "Yes(무시)", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.2;", parent="g_p1_vis")
    p.add_edge("ev1_8", "v1_d_jam", "v1_px", "No(사고)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.6;", parent="g_p1_vis")
    p.add_edge("ev1_9", "v1_px", "v1_map", "(u,v)", "strokeColor=#059669;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_10", "v1_map", "v1_tx_acc", "MAP(x,y)", "strokeColor=#15803D;strokeWidth=1.6;", parent="g_p1_vis")
    p.add_edge("ev1_11", "v1_ev_rx", "v1_cnt", "", "strokeColor=#DC2626;strokeWidth=1.6;", parent="g_p1_vis")
    p.add_edge("ev1_12", "v1_cnt", "v1_d_path", "", "strokeColor=#059669;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_13", "v1_d_path", "v1_tx_cnt", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.6;", parent="g_p1_vis")
    p.add_edge("ev1_14", "v1_d_path", "v1_blk", "No", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_15", "v1_st2", "v1_d_emg", "", "strokeColor=#D97706;dashed=1;strokeWidth=1.4;", parent="g_p1_vis")
    p.add_edge("ev1_16", "v1_d_emg", "v1_st2_stop", "Yes", "strokeColor=#EA580C;fontColor=#EA580C;dashed=1;strokeWidth=1.5;", parent="g_p1_vis")

    # PC1 Sub 2: Controller, Bridge & Fail-Safe
    p.add_vertex(
        "g_p1_ctrl",
        "2. R1 Controller · Bridge · Fail-Safe (r1_bridge_node.py · patrol_deploy_node.py · failsafe_monitor.py)",
        16, 502, 768, 420,
        group_style("#F0FDFA", "#0D9488", "#115E59", start=28),
        parent="l_pc1",
    )
    p.add_vertex("c1_wait", "PRECHECK / Wait<br><small>battery · sensor 점검</small>", 14, 42, 128, 52, box_style("#FFFFFF", "#0D9488", bold=True), parent="g_p1_ctrl")
    p.add_vertex("c1_d_dock", "is_docked?", 170, 38, 96, 60, diamond_style(), parent="g_p1_ctrl")
    p.add_vertex("c1_undock", "Send /undock<br><small>Pub /initialpose</small>", 294, 42, 114, 52, box_style("#FFFFFF", "#0D9488"), parent="g_p1_ctrl")
    p.add_vertex("c1_d_loc", "AMCL ≤0.15m?", 436, 38, 108, 60, diamond_style(), parent="g_p1_ctrl")
    p.add_vertex("c1_pat", "PATROL / IDLE<br><small>waypoint 순찰(≤35s)</small>", 576, 42, 176, 52, box_style("#EFF6FF", "#2563EB", "#1E3A8A", bold=True), parent="g_p1_ctrl")

    p.add_vertex("c1_br", "r1_bridge_node.py<br><small>↑ WS telemetry(0.2s)<br>↑ WS mission_ack<br>↓ dispatch/evade/return/hold</small>", 14, 134, 186, 86, box_style("#EDE9FE", "#7C3AED", "#4C1D95", bold=True, align="left"), parent="g_p1_ctrl")
    p.add_vertex("c1_goal", "목표 좌표 수신<br><small>전방배치 / 자체회피<br>G(x, y, yaw)</small>", 232, 142, 138, 70, box_style("#FFFFFF", "#0D9488"), parent="g_p1_ctrl")
    p.add_vertex("c1_navgo", "Send Goal<br><small>/navigate_to_pose</small>", 400, 148, 120, 58, box_style("#FFFFFF", "#2563EB", "#1E3A8A", bold=True), parent="g_p1_ctrl")
    p.add_vertex("c1_d_arr", "Arrived?<br><small>(≤20.0s)</small>", 546, 142, 92, 70, diamond_style(), parent="g_p1_ctrl")
    p.add_vertex("c1_ack", "mission_ack<br><small>ARRIVED 보고<br>+ /cmd_audio</small>", 660, 142, 96, 70, box_style("#DCFCE7", "#15803D", "#14532D", bold=True), parent="g_p1_ctrl")

    p.add_vertex("c1_ret", "WS return_dock (≤5s)<br><small>안전 복귀 → /dock(≥90%)</small>", 14, 256, 186, 56, box_style("#DCFCE7", "#15803D", "#14532D", bold=True), parent="g_p1_ctrl")
    p.add_vertex("c1_d_fail", "장애 감지?<br><small>WS&gt;0.5s / UNKNOWN<br>저전압 / safe_hold</small>", 236, 246, 152, 76, diamond_style("#FEE2E2", "#DC2626", "#991B1B"), parent="g_p1_ctrl")
    p.add_vertex("c1_safe", "failsafe_monitor.py (SAFE_HOLD ≤1.0s)<br><small>Nav2 Cancel → Pub /cmd_vel = 0.0 (Twist) · LED 대체경고 · recover_safe_hold 대기</small>", 418, 252, 336, 66, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True, align="left"), parent="g_p1_ctrl")

    p.add_vertex("c1_note", "※ R1 전용: 이격거리 ≥0.30m · 미확인 방향 대피 안내 0회 · 수동 승인 없이 현장 종료 0회", 14, 344, 740, 48, box_style("#FFFFFF", "#94A3B8", "#475569"), parent="g_p1_ctrl")

    # PC1 Ctrl internal edges
    p.add_edge("ec1_1", "c1_wait", "c1_d_dock", "", "strokeColor=#0D9488;strokeWidth=1.4;", parent="g_p1_ctrl")
    p.add_edge("ec1_2", "c1_d_dock", "c1_undock", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.4;", parent="g_p1_ctrl")
    p.add_edge("ec1_3", "c1_undock", "c1_d_loc", "", "strokeColor=#0D9488;strokeWidth=1.4;", parent="g_p1_ctrl")
    p.add_edge("ec1_4", "c1_d_loc", "c1_pat", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.4;", parent="g_p1_ctrl")
    p.add_edge("ec1_5", "c1_d_loc", "c1_safe", "No", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.4;", parent="g_p1_ctrl")
    p.add_edge("ec1_6", "c1_br", "c1_goal", "dispatch/evade", "strokeColor=#7C3AED;strokeWidth=1.5;", parent="g_p1_ctrl")
    p.add_edge("ec1_7", "c1_goal", "c1_navgo", "G(x,y,yaw)", "strokeColor=#2563EB;strokeWidth=1.5;", parent="g_p1_ctrl")
    p.add_edge("ec1_8", "c1_navgo", "c1_d_arr", "", "strokeColor=#2563EB;strokeWidth=1.4;", parent="g_p1_ctrl")
    p.add_edge("ec1_9", "c1_d_arr", "c1_navgo", "No(주행중)", "strokeColor=#64748B;strokeWidth=1.2;", parent="g_p1_ctrl")
    p.add_edge("ec1_10", "c1_d_arr", "c1_ack", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.5;", parent="g_p1_ctrl")
    p.add_edge("ec1_11", "c1_br", "c1_ret", "return_dock", "strokeColor=#15803D;strokeWidth=1.4;", parent="g_p1_ctrl")
    p.add_edge("ec1_12", "c1_br", "c1_d_fail", "감시", "strokeColor=#DC2626;strokeWidth=1.4;", parent="g_p1_ctrl")
    p.add_edge("ec1_13", "c1_d_fail", "c1_safe", "Yes", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.8;", parent="g_p1_ctrl")

    # PC1 Sub 3: Localization & Nav2 Stack
    p.add_vertex(
        "g_p1_nav",
        "3. R1 Localization &amp; Navigation Stack (Nav2 · lifecycle_manager 관리)",
        16, 938, 768, 250,
        group_style("#EFF6FF", "#2563EB", "#1E3A8A", start=28),
        parent="l_pc1",
    )
    p.add_vertex("n1_map", "map_server<br><small>map.pgm + map.yaml<br>+ 의미지도(YAML/JSON)</small>", 14, 46, 140, 74, box_style("#FFFFFF", "#2563EB"), parent="g_p1_nav")
    p.add_vertex("n1_amcl", "amcl (무GPS 측위)<br><small>Sub: /scan, /odom<br>Pub: /amcl_pose (≤0.2s)</small>", 178, 46, 148, 74, box_style("#FFFFFF", "#2563EB", bold=True), parent="g_p1_nav")
    p.add_vertex("n1_bt", "bt_navigator<br><small>Action Server:<br>/navigate_to_pose</small>", 352, 46, 128, 74, box_style("#FFFFFF", "#2563EB", bold=True), parent="g_p1_nav")
    p.add_vertex("n1_plan", "planner_server<br><small>Global Costmap<br>(금지구역·이격≥0.3m)</small>", 504, 46, 122, 74, box_style("#FFFFFF", "#2563EB"), parent="g_p1_nav")
    p.add_vertex("n1_ctrl", "controller_server<br><small>Local Costmap<br>Pub: /cmd_vel</small>", 644, 46, 112, 74, box_style("#FFFFFF", "#2563EB", bold=True), parent="g_p1_nav")
    p.add_vertex("n1_beh", "behavior_server (제한 복구: spin/wait — 위험구역 진입 금지)  |  lifecycle_manager (Nav2 노드 일괄 기동)", 14, 152, 742, 46, box_style("#DBEAFE", "#2563EB", "#1E3A8A"), parent="g_p1_nav")

    p.add_edge("en1_1", "n1_map", "n1_amcl", "/map", "strokeColor=#2563EB;strokeWidth=1.5;", parent="g_p1_nav")
    p.add_edge("en1_2", "n1_amcl", "n1_bt", "TF map→odom", "strokeColor=#2563EB;strokeWidth=1.5;", parent="g_p1_nav")
    p.add_edge("en1_3", "n1_bt", "n1_plan", "Plan", "strokeColor=#2563EB;strokeWidth=1.5;", parent="g_p1_nav")
    p.add_edge("en1_4", "n1_plan", "n1_ctrl", "Path", "strokeColor=#2563EB;strokeWidth=1.5;", parent="g_p1_nav")

    p.add_vertex("p1_os", "OS/MW: Ubuntu 24.04 · ROS 2 Jazzy · ROS_DOMAIN_ID=3 · Fast DDS Server (:11811) · NTP(chrony)", 16, 1204, 768, 40, box_style("#0F766E", "#0F766E", "#FFFFFF", bold=True), parent="l_pc1")

    # -------------------- TOP-CENTER: PC 3 (중앙통제 · 관제 · DB · 모의 119) --------------------
    p.add_vertex(
        "l_pc3",
        "PC 3 — 중앙통제 · 관제 UI · DB · 모의 119  |  ROS 2 미연결 · FastAPI/WebSocket (:8000)",
        920, 178, 800, 1260,
        lane_style("#EDE9FE", "#7C3AED", "#4C1D95", start=44),
    )

    # PC3 Sub 1: WS Hub + FSM + Priority Relay
    p.add_vertex(
        "g_p3_orch",
        "1. FastAPI 중앙통제 서버 (ws_robot_hub.py · fsm_orchestrator.py · rest_api.py)",
        16, 56, 768, 360,
        group_style("#F5F3FF", "#7C3AED", "#4C1D95", start=28),
        parent="l_pc3",
    )
    p.add_vertex("p3_ws", "WS Hub (/ws/robot/{id})<br><small>R1·R2 telemetry(0.2s)<br>incident · mission_ack</small>", 14, 42, 166, 68, box_style("#FFFFFF", "#7C3AED", bold=True), parent="g_p3_orch")
    p.add_vertex("p3_d_hb", "Heartbeat<br>&gt;0.5s?", 206, 42, 98, 68, diamond_style("#FEE2E2", "#DC2626", "#991B1B"), parent="g_p3_orch")
    p.add_vertex("p3_fsm", "FSM 오케스트레이터<br><small>event_id 발급 · 상태 전이<br>R1전방/R2후방(2.00m) 좌표</small>", 334, 42, 186, 68, box_style("#FFFFFF", "#7C3AED", bold=True), parent="g_p3_orch")
    p.add_vertex("p3_disp", "WS dispatch_emergency<br><small>G(x,y,yaw) → PC1/PC2<br>배치 제한 ≤20.0s</small>", 550, 42, 202, 68, box_style("#DCFCE7", "#15803D", "#14532D", bold=True), parent="g_p3_orch")

    p.add_vertex("p3_relay", "⚡ 긴급 선(先)중계 (≤0.5s): R2 WS evade_signal 수신 즉시 DB 로깅 대기 없이 PC 1로 WS evade_command 먼저 포워딩", 14, 134, 738, 52, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True), parent="g_p3_orch")

    p.add_vertex("p3_rest", "REST &amp; MJPEG 프록시 (rest_api.py)<br><small>• POST /api/events/snapshot → 로컬 /data/snapshots 저장(evidence_ref) + DB(≤1.0s) + UI Push(≤3.0s)<br>• POST /api/operator/{manual-emergency|evacuation-confirm|handover|close|safe-hold|recover|map-candidate-approve}<br>• GET /api/events · /api/downtime · /api/mock-119/logs · /api/road-defects · GET /stream/{robot_id} (10fps)</small>", 14, 208, 738, 92, box_style("#F0FDFA", "#0F766E", "#134E4A", align="left"), parent="g_p3_orch")

    p.add_vertex("p3_hb_act", "단절 시 → WS safe_hold + INSERT downtime_logs(COMM_LOSS)", 14, 314, 738, 34, box_style("#FEF2F2", "#DC2626", "#991B1B"), parent="g_p3_orch")

    p.add_edge("ep3_1", "p3_ws", "p3_d_hb", "", "strokeColor=#7C3AED;strokeWidth=1.5;", parent="g_p3_orch")
    p.add_edge("ep3_2", "p3_d_hb", "p3_fsm", "No(정상)", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.5;", parent="g_p3_orch")
    p.add_edge("ep3_3", "p3_fsm", "p3_disp", "사고확정", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.6;", parent="g_p3_orch")
    p.add_edge("ep3_4", "p3_ws", "p3_relay", "evade_signal", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=2;", parent="g_p3_orch")
    p.add_edge("ep3_5", "p3_d_hb", "p3_hb_act", "Yes", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.5;", parent="g_p3_orch")

    # PC3 Sub 2: Database (4 Tables)
    p.add_vertex(
        "g_p3_db",
        "2. 사건 · 증빙 DB &amp; 스냅샷 스토리지 (≤1.0s 저장 · 필수 필드 누락 0건 — 상세 ERD는 Tab 3)",
        16, 434, 768, 224,
        group_style("#F5F3FF", "#6D28D9", "#4C1D95", start=28),
        parent="l_pc3",
    )
    p.add_vertex("p3_db_ev", "events (1단계 필수)<br><small>PK event_id, segment_id, map_ver<br>robot_id, event_type, map_pos<br>evidence_ref, person_count/unknown<br>operator_id, approval_time, resolution</small>", 14, 42, 236, 166, box_style("#FFFFFF", "#6D28D9", align="left"), parent="g_p3_db")
    p.add_vertex("p3_db_dn", "downtime_logs (1단계)<br><small>PK log_id, robot_id<br>reason(CHARGING/COMM_LOSS/<br>SENSOR_FAULT/SAFE_HOLD)<br>start_time, end_time</small>", 266, 42, 236, 166, box_style("#FFFFFF", "#6D28D9", align="left"), parent="g_p3_db")
    p.add_vertex("p3_db_s2", "[2단계 점선] 확장 테이블<br><small>• mock_119_logs (FK event_id,<br>  call_stage, retry_count, receipt)<br>• road_defects (FK event_id,<br>  POTHOLE/LANE, review_status)<br>※ 승인 전 지도 자동변경 0회</small>", 518, 42, 236, 166, box_style("#FFFBEB", "#D97706", "#78350F", dashed=True, align="left"), parent="g_p3_db")

    # PC3 Sub 3: Web UI & Manual Approval Flow
    p.add_vertex(
        "g_p3_ui",
        "3. 관제 웹 UI (ws://PC3:8000/ws/dashboard Push ≤3.0s · Human-in-the-Loop — 상세 매핑 Tab 2)",
        16, 676, 768, 300,
        group_style("#FFFBEB", "#D97706", "#92400E", start=28),
        parent="l_pc3",
    )
    p.add_vertex("p3_ui_v", "실시간 관제 화면<br><small>• 공통 SLAM 지도 (R1/R2 위치·마커)<br>• 1대 선택 영상 [R1 / R2] (10fps MJPEG)<br>• 스냅샷 알림 카드(≤3.0s) · KPI(≥95%)</small>", 14, 42, 360, 92, box_style("#FFFFFF", "#D97706", align="left"), parent="g_p3_ui")
    p.add_vertex("p3_ui_b", "수동 통제 버튼 → POST /api/operator/{action}<br><small>[수동비상] [대피확인] [기관인계] [종료승인]<br>[긴급 SAFE_HOLD] [수동복구] [2단계: 지도승인]</small>", 392, 42, 360, 92, box_style("#FEF3C7", "#B45309", "#78350F", bold=True), parent="g_p3_ui")
    p.add_vertex("p3_d_cl", "수동 대피확인<br>&amp; 종료 승인?", 14, 166, 148, 76, diamond_style(), parent="g_p3_ui")
    p.add_vertex("p3_cl_y", "Yes → WS return_dock (≤5.0s)<br><small>events.approval_time 기록 · 자동복귀/Dock</small>", 204, 168, 256, 68, box_style("#DCFCE7", "#15803D", "#14532D", bold=True), parent="g_p3_ui")
    p.add_vertex("p3_cl_n", "No → R2 후방 경고 유지<br><small>자동 대피 완료 · 자동 철수 0회</small>", 492, 168, 260, 68, box_style("#FFF7ED", "#EA580C", "#9A3412", bold=True), parent="g_p3_ui")

    p.add_edge("eui_1", "p3_ui_b", "p3_d_cl", "", "strokeColor=#D97706;strokeWidth=1.5;", parent="g_p3_ui")
    p.add_edge("eui_2", "p3_d_cl", "p3_cl_y", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.6;", parent="g_p3_ui")
    p.add_edge("eui_3", "p3_d_cl", "p3_cl_n", "No", "strokeColor=#EA580C;fontColor=#C2410C;strokeWidth=1.5;", parent="g_p3_ui")

    # PC3 Sub 4: Mock 119 Server (Stage 2 Dashed)
    p.add_vertex(
        "g_p3_119",
        "4. [2단계 점선] 로컬 모의 119 API 서버 (실제 119 외부 송신 0건)",
        16, 994, 768, 194,
        group_style("#FFF7ED", "#EA580C", "#9A3412", start=28, dashed=True),
        parent="l_pc3",
    )
    p.add_vertex("p3_119_pre", "POST /mock-119/dispatch<br><small>사고 확정 선호출 (중복 0건)</small>", 14, 46, 186, 62, box_style("#FFFFFF", "#EA580C", "#7C2D12", dashed=True), parent="g_p3_119")
    p.add_vertex("p3_119_d", "응답 OK?", 234, 44, 98, 66, diamond_style("#FFEDD5", "#EA580C", "#7C2D12"), parent="g_p3_119")
    p.add_vertex("p3_119_pat", "PATCH /mock-119/dispatch/{id}<br><small>R1 인원 확인 후 추가 전달</small>", 370, 46, 200, 62, box_style("#FFFFFF", "#EA580C", "#7C2D12", dashed=True), parent="g_p3_119")
    p.add_vertex("p3_119_log", "INSERT mock_119_logs<br><small>receipt · payload 저장</small>", 596, 46, 156, 62, box_style("#FEF3C7", "#D97706", "#78350F", dashed=True), parent="g_p3_119")
    p.add_vertex("p3_119_err", "실패 시 자동 재시도 (retry_count++) &amp; 관제 UI 담당자 장애 알림", 14, 130, 738, 44, box_style("#FEF2F2", "#DC2626", "#991B1B", dashed=True), parent="g_p3_119")

    p.add_edge("e119_1", "p3_119_pre", "p3_119_d", "", "strokeColor=#EA580C;dashed=1;strokeWidth=1.4;", parent="g_p3_119")
    p.add_edge("e119_2", "p3_119_d", "p3_119_pat", "Yes", "strokeColor=#16A34A;fontColor=#15803D;dashed=1;strokeWidth=1.4;", parent="g_p3_119")
    p.add_edge("e119_3", "p3_119_pat", "p3_119_log", "", "strokeColor=#D97706;dashed=1;strokeWidth=1.4;", parent="g_p3_119")
    p.add_edge("e119_4", "p3_119_d", "p3_119_err", "No", "strokeColor=#DC2626;fontColor=#DC2626;dashed=1;strokeWidth=1.4;", parent="g_p3_119")

    p.add_vertex("p3_os", "OS/MW: FastAPI · Uvicorn(:8000) · WebSocket · SQLite/PostgreSQL · ROS 2 미연결 · NTP(chrony)", 16, 1204, 768, 40, box_style("#6D28D9", "#6D28D9", "#FFFFFF", bold=True), parent="l_pc3")

    # PC3 Vertical flow inside lane
    p.add_edge("ep3_v1", "g_p3_orch", "g_p3_db", "저장≤1.0s", "strokeColor=#6D28D9;strokeWidth=1.8;startArrow=classic;", parent="l_pc3")
    p.add_edge("ep3_v2", "g_p3_db", "g_p3_ui", "GET / Push", "strokeColor=#D97706;strokeWidth=1.8;startArrow=classic;", parent="l_pc3")

    # -------------------- TOP-RIGHT: PC 2 (R2 전담) --------------------
    p.add_vertex(
        "l_pc2",
        "PC 2 — R2 전담 (서브 PC)  |  ROS_DOMAIN_ID=4 · Fast DDS Discovery Server :11812",
        1800, 178, 800, 1260,
        lane_style("#FEF3C7", "#B45309", "#78350F", start=44),
    )

    # PC2 Sub 1: Lightweight Rear Approach Vision
    p.add_vertex(
        "g_p2_vis",
        "1. R2 경량 Vision Pipeline (rear_approach_tracker.py · snapshot_uploader.py · mjpeg_streamer.py)",
        16, 56, 768, 430,
        group_style("#FFF7ED", "#EA580C", "#9A3412", start=28),
        parent="l_pc2",
    )
    p.add_vertex("v2_sub", "Sub RGB/Depth<br><small>/compressed (640×480)</small>", 14, 46, 134, 54, box_style("#FFFFFF", "#EA580C", bold=True), parent="g_p2_vis")
    p.add_vertex("v2_det", "Detect &amp; Track<br>Approach Car (RC)<br><small>정밀≥85% · 재현≥90%</small>", 178, 42, 146, 62, box_style("#FFFFFF", "#EA580C"), parent="g_p2_vis")
    p.add_vertex("v2_d_car", "접근 차량<br>검출?", 354, 38, 96, 70, diamond_style(), parent="g_p2_vis")
    p.add_vertex("v2_calc", "Get BB(u,v) + Depth<br><small>상대속도 v_rel · TTC · TTE</small>", 482, 42, 152, 62, box_style("#FFFFFF", "#EA580C", bold=True), parent="g_p2_vis")

    p.add_vertex("v2_d_ttc", "비정상 접근?<br><small>TTC≤3.0s or<br>TTE≤5.5s</small>", 492, 148, 134, 82, diamond_style("#FEE2E2", "#DC2626", "#991B1B"), parent="g_p2_vis")
    p.add_vertex("v2_evade", "⚡ 긴급 회피 신호 발행 (≤0.5s)<br><small>• WS evade_signal (ttc, tte, speed) → PC 3<br>• REST POST /api/events/snapshot (NEAR_MISS)</small>", 14, 154, 420, 72, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True, align="left"), parent="g_p2_vis")

    p.add_vertex("v2_norm", "정상 감속 · 정지 판정 (No 분기)<br><small>R2 후방 경고만 유지 · R1으로 불필요한 회피/대피 신호 차단 (S-03)</small>", 14, 260, 420, 62, box_style("#DCFCE7", "#15803D", "#14532D", align="left"), parent="g_p2_vis")
    p.add_vertex("v2_d_fb", "조명/지연<br>이상?", 492, 258, 102, 66, diamond_style(), parent="g_p2_vis")
    p.add_vertex("v2_fb", "OpenCV Fallback<br><small>관제 경고 보고</small>", 626, 264, 126, 54, box_style("#FFFFFF", "#EA580C"), parent="g_p2_vis")

    p.add_vertex("v2_mjpeg", "mjpeg_streamer.py + snapshot_uploader.py<br><small>• HTTP GET /stream/R2 (관제 UI에서 [R2] 토글 시에만 10fps 송출 → Wi-Fi 대역폭 보호)  |  POST /api/events/snapshot</small>", 14, 350, 738, 56, box_style("#F0F9FF", "#0284C7", "#0C4A6E", bold=True, align="left"), parent="g_p2_vis")

    p.add_edge("ev2_1", "v2_sub", "v2_det", "Img", "strokeColor=#EA580C;strokeWidth=1.4;", parent="g_p2_vis")
    p.add_edge("ev2_2", "v2_det", "v2_d_car", "", "strokeColor=#EA580C;strokeWidth=1.4;", parent="g_p2_vis")
    p.add_edge("ev2_3", "v2_d_car", "v2_sub", "No", "strokeColor=#64748B;strokeWidth=1.2;", parent="g_p2_vis")
    p.add_edge("ev2_4", "v2_d_car", "v2_calc", "Yes", "strokeColor=#EA580C;strokeWidth=1.5;", parent="g_p2_vis")
    p.add_edge("ev2_5", "v2_calc", "v2_d_ttc", "TTC/TTE", "strokeColor=#DC2626;strokeWidth=1.5;", parent="g_p2_vis")
    p.add_edge("ev2_6", "v2_d_ttc", "v2_evade", "Yes (위험)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=2;", parent="g_p2_vis")
    p.add_edge("ev2_7", "v2_d_ttc", "v2_norm", "No (정상)", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.5;", parent="g_p2_vis")
    p.add_edge("ev2_8", "v2_d_fb", "v2_fb", "Yes", "strokeColor=#EA580C;strokeWidth=1.4;", parent="g_p2_vis")

    # PC2 Sub 2: Controller, Bridge & Rear Guard Warning
    p.add_vertex(
        "g_p2_ctrl",
        "2. R2 Controller · Rear Guard · Fail-Safe (r2_bridge_node.py · r2_guard_deploy.py · failsafe_monitor.py)",
        16, 502, 768, 420,
        group_style("#FFFBEB", "#D97706", "#92400E", start=28),
        parent="l_pc2",
    )
    p.add_vertex("c2_pre", "PRECHECK<br><small>is_docked? → /undock<br>/initialpose ≤0.15m</small>", 14, 42, 138, 56, box_style("#FFFFFF", "#D97706", bold=True), parent="g_p2_ctrl")
    p.add_vertex("c2_pat", "PATROL / IDLE<br><small>순찰(≤35s) · IDLE 2차 감시</small>", 184, 42, 158, 56, box_style("#FFF7ED", "#EA580C", "#7C2D12", bold=True), parent="g_p2_ctrl")
    p.add_vertex("c2_br", "r2_bridge_node.py<br><small>↑ WS telemetry(0.2s) · mission_ack<br>↓ dispatch / return / safe_hold</small>", 376, 38, 212, 68, box_style("#EDE9FE", "#7C3AED", "#4C1D95", bold=True, align="left"), parent="g_p2_ctrl")
    p.add_vertex("c2_goal", "후방 배치 목표<br><small>사고차 후단 2.00±0.10m<br>G(x, y, yaw)</small>", 614, 38, 140, 68, box_style("#FFFFFF", "#EA580C", bold=True), parent="g_p2_ctrl")

    p.add_vertex("c2_navgo", "Send Goal<br><small>/navigate_to_pose<br>(≤20.0s, 이격≥0.3m)</small>", 14, 144, 140, 64, box_style("#FFFFFF", "#EA580C", bold=True), parent="g_p2_ctrl")
    p.add_vertex("c2_d_arr", "Arrived?", 184, 144, 88, 64, diamond_style(), parent="g_p2_ctrl")
    p.add_vertex("c2_ack", "mission_ack<br><small>ARRIVED 보고<br>WARN 진입</small>", 302, 144, 114, 64, box_style("#DCFCE7", "#15803D", "#14532D", bold=True), parent="g_p2_ctrl")
    p.add_vertex("c2_d_cl", "return_dock<br>수신 전?", 446, 142, 108, 68, diamond_style(), parent="g_p2_ctrl")
    p.add_vertex("c2_warn", "후방 경고 유지<br><small>Pub /cmd_audio(≤3s)<br>+ 시각 경고(삼각대 대체)</small>", 586, 142, 168, 68, box_style("#FFF7ED", "#EA580C", "#9A3412", bold=True), parent="g_p2_ctrl")

    p.add_vertex("c2_ret", "경고 해제 → 복귀<br><small>/navigate_to_pose → /dock</small>", 14, 250, 176, 60, box_style("#DCFCE7", "#15803D", "#14532D", bold=True), parent="g_p2_ctrl")
    p.add_vertex("c2_d_fail", "장애 감지?<br><small>WS&gt;0.5s / UNKNOWN<br>저전압 / safe_hold</small>", 224, 242, 152, 76, diamond_style("#FEE2E2", "#DC2626", "#991B1B"), parent="g_p2_ctrl")
    p.add_vertex("c2_safe", "failsafe_monitor.py (SAFE_HOLD ≤1.0s)<br><small>Nav2 Cancel → Pub /cmd_vel = 0.0 (Twist) · LED/공기계 대체경고 · recover_safe_hold 대기</small>", 408, 248, 346, 66, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True, align="left"), parent="g_p2_ctrl")
    p.add_vertex("c2_note", "※ R2 핵심 가치: 사고 당사자의 안전삼각대·불꽃신호기 직접 설치를 대체하여 2차 추돌 노출 차단", 14, 344, 740, 48, box_style("#FFFFFF", "#94A3B8", "#475569"), parent="g_p2_ctrl")

    p.add_edge("ec2_1", "c2_pre", "c2_pat", "OK", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.4;", parent="g_p2_ctrl")
    p.add_edge("ec2_2", "c2_br", "c2_goal", "dispatch", "strokeColor=#7C3AED;strokeWidth=1.5;", parent="g_p2_ctrl")
    p.add_edge("ec2_3", "c2_goal", "c2_navgo", "G(x,y,yaw)", "strokeColor=#EA580C;strokeWidth=1.5;", parent="g_p2_ctrl")
    p.add_edge("ec2_4", "c2_navgo", "c2_d_arr", "", "strokeColor=#EA580C;strokeWidth=1.4;", parent="g_p2_ctrl")
    p.add_edge("ec2_5", "c2_d_arr", "c2_navgo", "No", "strokeColor=#64748B;strokeWidth=1.2;", parent="g_p2_ctrl")
    p.add_edge("ec2_6", "c2_d_arr", "c2_ack", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.5;", parent="g_p2_ctrl")
    p.add_edge("ec2_7", "c2_ack", "c2_d_cl", "", "strokeColor=#EA580C;strokeWidth=1.4;", parent="g_p2_ctrl")
    p.add_edge("ec2_8", "c2_d_cl", "c2_warn", "Yes(유지)", "strokeColor=#EA580C;fontColor=#C2410C;strokeWidth=1.6;", parent="g_p2_ctrl")
    p.add_edge("ec2_9", "c2_d_cl", "c2_ret", "No(종료승인)", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.5;", parent="g_p2_ctrl")
    p.add_edge("ec2_10", "c2_d_fail", "c2_safe", "Yes", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.8;", parent="g_p2_ctrl")

    # PC2 Sub 3: Localization & Nav2 Stack
    p.add_vertex(
        "g_p2_nav",
        "3. R2 Localization &amp; Navigation Stack (Nav2 · lifecycle_manager 관리)",
        16, 938, 768, 250,
        group_style("#FFF7ED", "#EA580C", "#9A3412", start=28),
        parent="l_pc2",
    )
    p.add_vertex("n2_map", "map_server<br><small>PC1 동일 map_ver<br>+ 의미지도</small>", 14, 46, 140, 74, box_style("#FFFFFF", "#EA580C"), parent="g_p2_nav")
    p.add_vertex("n2_amcl", "amcl (무GPS 측위)<br><small>Sub: /scan, /odom<br>Pub: /amcl_pose (≤0.2s)</small>", 178, 46, 148, 74, box_style("#FFFFFF", "#EA580C", bold=True), parent="g_p2_nav")
    p.add_vertex("n2_bt", "bt_navigator<br><small>Action Server:<br>/navigate_to_pose</small>", 352, 46, 128, 74, box_style("#FFFFFF", "#EA580C", bold=True), parent="g_p2_nav")
    p.add_vertex("n2_plan", "planner_server<br><small>Global Costmap<br>(금지구역·이격≥0.3m)</small>", 504, 46, 122, 74, box_style("#FFFFFF", "#EA580C"), parent="g_p2_nav")
    p.add_vertex("n2_ctrl", "controller_server<br><small>Local Costmap<br>Pub: /cmd_vel</small>", 644, 46, 112, 74, box_style("#FFFFFF", "#EA580C", bold=True), parent="g_p2_nav")
    p.add_vertex("n2_beh", "behavior_server (제한 복구: spin/wait — 위험구역 진입 금지)  |  lifecycle_manager (Nav2 노드 일괄 기동)", 14, 152, 742, 46, box_style("#FFEDD5", "#EA580C", "#7C2D12"), parent="g_p2_nav")

    p.add_edge("en2_1", "n2_map", "n2_amcl", "/map", "strokeColor=#EA580C;strokeWidth=1.5;", parent="g_p2_nav")
    p.add_edge("en2_2", "n2_amcl", "n2_bt", "TF map→odom", "strokeColor=#EA580C;strokeWidth=1.5;", parent="g_p2_nav")
    p.add_edge("en2_3", "n2_bt", "n2_plan", "Plan", "strokeColor=#EA580C;strokeWidth=1.5;", parent="g_p2_nav")
    p.add_edge("en2_4", "n2_plan", "n2_ctrl", "Path", "strokeColor=#EA580C;strokeWidth=1.5;", parent="g_p2_nav")

    p.add_vertex("p2_os", "OS/MW: Ubuntu 24.04 · ROS 2 Jazzy · ROS_DOMAIN_ID=4 · Fast DDS Server (:11812) · NTP(chrony)", 16, 1204, 768, 40, box_style("#B45309", "#B45309", "#FFFFFF", bold=True), parent="l_pc2")

    # ==========================================================================
    # BOTTOM ROW (y=1530, h=410): AMR 1 (x=40, w=800) | COMM BUS (x=920, w=800) | AMR 2 (x=1800, w=800)
    # ==========================================================================

    # -------------------- BOTTOM-LEFT: AMR 1 (R1) --------------------
    p.add_vertex(
        "l_amr1",
        "AMR 1 (R1 · TurtleBot4 Standard)  |  ROS_DOMAIN_ID=3 · Fast DDS Client → PC1:11811 (내부 Server Off)",
        40, 1530, 800, 410,
        lane_style("#DBEAFE", "#2563EB", "#1E3A8A", start=44),
    )
    p.add_vertex("r1_g_sns", "Sensors (RPi4 + RPLIDAR + Create3)", 16, 58, 248, 286, group_style("#EFF6FF", "#2563EB", "#1E40AF", start=26), parent="l_amr1")
    p.add_vertex("r1_s1", "/scan (LaserScan, 10~20Hz)", 12, 38, 224, 46, topic_style("#2563EB"), parent="r1_g_sns")
    p.add_vertex("r1_s2", "/odom (Odometry, 20Hz)", 12, 96, 224, 46, topic_style("#2563EB"), parent="r1_g_sns")
    p.add_vertex("r1_s3", "/battery_state (BatteryState)", 12, 154, 224, 46, topic_style("#2563EB"), parent="r1_g_sns")
    p.add_vertex("r1_s4", "/dock_status (DockStatus)", 12, 212, 224, 46, topic_style("#2563EB"), parent="r1_g_sns")

    p.add_vertex("r1_g_cam", "OAK-D Camera", 280, 58, 240, 286, group_style("#EFF6FF", "#2563EB", "#1E40AF", start=26), parent="l_amr1")
    p.add_vertex("r1_c1", "/oakd/rgb/image_raw/compressed<br><small>CompressedImage 640×480 10~15fps</small>", 12, 46, 216, 86, topic_style("#2563EB"), parent="r1_g_cam")
    p.add_vertex("r1_c2", "/oakd/stereo/image_raw (선택)<br><small>/oakd/camera_info (Depth 보정)</small>", 12, 154, 216, 86, topic_style("#94A3B8", "#FFFFFF", "#475569", dashed=True), parent="r1_g_cam")

    p.add_vertex("r1_g_act", "Actuators &amp; Audio (Create3)", 536, 58, 248, 286, group_style("#EFF6FF", "#2563EB", "#1E40AF", start=26), parent="l_amr1")
    p.add_vertex("r1_a1", "/cmd_vel (Twist · SAFE_HOLD=0.0)", 12, 38, 224, 46, topic_style("#DC2626", "#FEF2F2", "#991B1B"), parent="r1_g_act")
    p.add_vertex("r1_a2", "/navigate_to_pose (Nav2 Action)", 12, 96, 224, 46, topic_style("#2563EB"), parent="r1_g_act")
    p.add_vertex("r1_a3", "/dock · /undock (Create3 Action)", 12, 154, 224, 46, topic_style("#2563EB"), parent="r1_g_act")
    p.add_vertex("r1_a4", "/cmd_audio · LED/OLED (대피안내)", 12, 212, 224, 46, topic_style("#2563EB"), parent="r1_g_act")

    p.add_vertex("r1_os", "HW/OS: Raspberry Pi 4B + iRobot Create3 · Ubuntu 24.04 · ROS 2 Jazzy · 기준 선속도 0.31 m/s", 16, 358, 768, 38, box_style("#1E40AF", "#1E40AF", "#FFFFFF", bold=True), parent="l_amr1")

    # -------------------- BOTTOM-CENTER: COMM BUS / INTERFACE CONTRACT --------------------
    p.add_vertex(
        "l_comm",
        "통신 프로토콜 · 인터페이스 명세 버스 (Interface Contract V1.1 · 전 파트 LOCKED)",
        920, 1530, 800, 410,
        lane_style("#F1F5F9", "#475569", "#0F172A", start=44),
    )
    p.add_vertex(
        "cm_dds",
        "ROS 2 Fast DDS (도메인 1:1 완전 격리 · Wi-Fi)<br>"
        "<small>• DOMAIN 3 (PC 1 :11811 ↔ R1) / DOMAIN 4 (PC 2 :11812 ↔ R2)<br>"
        "• Topics(BEST_EFFORT): /scan, /odom, /battery_state, /dock_status, /oakd/rgb/image_raw/compressed<br>"
        "• PC 내부: /initialpose, /amcl_pose (≤0.2s)  |  Actions: /navigate_to_pose, /dock, /undock  |  Cmd: /cmd_vel, /cmd_audio</small>",
        16, 56, 768, 102,
        box_style("#FFFFFF", "#2563EB", "#0F172A", align="left"),
        parent="l_comm",
    )
    p.add_vertex(
        "cm_ws",
        "WebSocket 양방향 통신 (PC 1 · PC 2 ↔ PC 3 :8000/ws/robot/{robot_id})<br>"
        "<small>• PC1·2 → PC3: telemetry(0.2s Heartbeat), incident_detected, mission_ack, evade_signal(≤0.5s), person_count(≤1.5s)<br>"
        "• PC3 → PC1·2: dispatch_emergency(G), evade_command(선중계≤0.5s), return_dock(≤5.0s), safe_hold(≤1.0s), recover_safe_hold<br>"
        "• PC3 → UI: ws://PC3:8000/ws/dashboard (robot_state_update, alert_snapshot ≤3.0s, fsm_transition)</small>",
        16, 172, 768, 104,
        box_style("#FFFFFF", "#7C3AED", "#0F172A", align="left"),
        parent="l_comm",
    )
    p.add_vertex(
        "cm_rest",
        "REST API · MJPEG · 모의 119 (PC 3 FastAPI :8000)<br>"
        "<small>• POST /api/events/snapshot (JPEG+JSON → DB ≤1.0s)  |  GET /stream/{robot_id} (1대 선택 10fps MJPEG)<br>"
        "• POST /api/operator/{manual-emergency|evacuation-confirm|handover|close|safe-hold|recover|map-candidate-approve}<br>"
        "• GET /api/events · /api/downtime · [2단계] POST/PATCH /mock-119/dispatch · GET /api/mock-119/logs · /api/road-defects</small>",
        16, 290, 768, 104,
        box_style("#FFFFFF", "#0F766E", "#0F172A", align="left"),
        parent="l_comm",
    )

    # -------------------- BOTTOM-RIGHT: AMR 2 (R2) --------------------
    p.add_vertex(
        "l_amr2",
        "AMR 2 (R2 · TurtleBot4 Standard)  |  ROS_DOMAIN_ID=4 · Fast DDS Client → PC2:11812 (내부 Server Off)",
        1800, 1530, 800, 410,
        lane_style("#FFEDD5", "#EA580C", "#7C2D12", start=44),
    )
    p.add_vertex("r2_g_sns", "Sensors (RPi4 + RPLIDAR + Create3)", 16, 58, 248, 286, group_style("#FFF7ED", "#EA580C", "#9A3412", start=26), parent="l_amr2")
    p.add_vertex("r2_s1", "/scan (LaserScan, 10~20Hz)", 12, 38, 224, 46, topic_style("#EA580C"), parent="r2_g_sns")
    p.add_vertex("r2_s2", "/odom (Odometry, 20Hz)", 12, 96, 224, 46, topic_style("#EA580C"), parent="r2_g_sns")
    p.add_vertex("r2_s3", "/battery_state (BatteryState)", 12, 154, 224, 46, topic_style("#EA580C"), parent="r2_g_sns")
    p.add_vertex("r2_s4", "/dock_status (DockStatus)", 12, 212, 224, 46, topic_style("#EA580C"), parent="r2_g_sns")

    p.add_vertex("r2_g_cam", "OAK-D Camera (후방 접근 감시)", 280, 58, 240, 286, group_style("#FFF7ED", "#EA580C", "#9A3412", start=26), parent="l_amr2")
    p.add_vertex("r2_c1", "/oakd/rgb/image_raw/compressed<br><small>CompressedImage 640×480 10~15fps</small>", 12, 46, 216, 86, topic_style("#EA580C"), parent="r2_g_cam")
    p.add_vertex("r2_c2", "/oakd/stereo/image_raw (선택)<br><small>/oakd/camera_info (Depth 보정)</small>", 12, 154, 216, 86, topic_style("#94A3B8", "#FFFFFF", "#475569", dashed=True), parent="r2_g_cam")

    p.add_vertex("r2_g_act", "Actuators &amp; Rear Warning (Create3)", 536, 58, 248, 286, group_style("#FFF7ED", "#EA580C", "#9A3412", start=26), parent="l_amr2")
    p.add_vertex("r2_a1", "/cmd_vel (Twist · SAFE_HOLD=0.0)", 12, 38, 224, 46, topic_style("#DC2626", "#FEF2F2", "#991B1B"), parent="r2_g_act")
    p.add_vertex("r2_a2", "/navigate_to_pose (후방 2.00m)", 12, 96, 224, 46, topic_style("#EA580C"), parent="r2_g_act")
    p.add_vertex("r2_a3", "/dock · /undock (Create3 Action)", 12, 154, 224, 46, topic_style("#EA580C"), parent="r2_g_act")
    p.add_vertex("r2_a4", "/cmd_audio · LED · [점선] 공기계", 12, 212, 224, 46, topic_style("#EA580C"), parent="r2_g_act")

    p.add_vertex("r2_os", "HW/OS: Raspberry Pi 4B + iRobot Create3 · Ubuntu 24.04 · ROS 2 Jazzy · 기준 선속도 0.31 m/s", 16, 358, 768, 38, box_style("#9A3412", "#9A3412", "#FFFFFF", bold=True), parent="l_amr2")

    # ==========================================================================
    # CROSS-HOST EDGES (Explicit protocols & message types)
    # ==========================================================================
    # PC1 <-> PC3 (Horizontal, generous 80px gap)
    p.add_edge("x_p1_p3_vis", "v1_tx_acc", "p3_rest", "WS incident/person<br>POST /events/snapshot", "strokeColor=#0F766E;fontColor=#115E59;strokeWidth=2.2;")
    p.add_edge("x_p3_p1_ev", "p3_relay", "v1_ev_rx", "⚡ WS evade_command<br>(선중계 ≤0.5s)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=2.6;")
    p.add_edge("x_p1_p3_ws", "c1_br", "p3_ws", "WS /ws/robot/R1<br>telemetry(0.2s)↔명령", "strokeColor=#7C3AED;fontColor=#5B21B6;strokeWidth=2.2;startArrow=classic;")

    # PC2 <-> PC3 (Horizontal, generous 80px gap)
    p.add_edge("x_p2_p3_ev", "v2_evade", "p3_relay", "⚡ WS evade_signal<br>(≤0.5s) + snapshot", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=2.6;")
    p.add_edge("x_p2_p3_ws", "c2_br", "p3_ws", "WS /ws/robot/R2<br>telemetry(0.2s)↔명령", "strokeColor=#7C3AED;fontColor=#5B21B6;strokeWidth=2.2;startArrow=classic;")

    # AMR1 <-> PC1 (Vertical, 93px gap)
    p.add_edge("x_r1_up", "l_amr1", "l_pc1", "ROS 2 DDS (DOMAIN 3 · :11811)<br>↑ /scan(LaserScan) · /odom(Odometry) · /battery_state · /dock_status · /compressed(CompressedImage)<br>↓ /navigate_to_pose(Action) · /dock,/undock(Action) · /cmd_vel(Twist) · /cmd_audio(AudioNoteVector)", "strokeColor=#2563EB;fontColor=#1E3A8A;strokeWidth=2.6;startArrow=classic;")

    # AMR2 <-> PC2 (Vertical, 93px gap)
    p.add_edge("x_r2_up", "l_amr2", "l_pc2", "ROS 2 DDS (DOMAIN 4 · :11812)<br>↑ /scan(LaserScan) · /odom(Odometry) · /battery_state · /dock_status · /compressed(CompressedImage)<br>↓ /navigate_to_pose(Action) · /dock,/undock(Action) · /cmd_vel(Twist) · /cmd_audio(AudioNoteVector)", "strokeColor=#EA580C;fontColor=#9A3412;strokeWidth=2.6;startArrow=classic;")

    # Global Footer
    p.add_vertex(
        "t1_footer",
        "Zero-Tolerance 안전 원칙 &amp; SAFE_HOLD (≤1.0s):  "
        "실내 충돌·금지구역 침입 0건  |  정상 정체 오탐 0건  |  수동 승인 없는 대피 완료·현장 종료 0회  |  "
        "지연 &gt;0.5s·UNKNOWN 상태 신규 주행 및 위험 방향 대피 안내 0회  |  실제 119 송신 0건  |  음주 확정·단속 0건  |  승인 전 주행 지도 자동 변경 0회",
        40, 1962, 2560, 68,
        "rounded=1;whiteSpace=wrap;html=1;fillColor=#FEF2F2;strokeColor=#DC2626;strokeWidth=2;dashed=1;fontSize=13.5;fontStyle=1;fontColor=#991B1B;",
    )
    return p


# ==============================================================================
# TAB 2: 02. UI 버튼 → API → 브릿지 → ROS2 제어 흐름 (End-to-End)
# ==============================================================================
def build_tab2() -> DrawioPage:
    p = DrawioPage("tab-2-ui-control", "02. UI 버튼 → API → 브릿지 → ROS2 제어 흐름", width=2600, height=1380)

    p.add_vertex(
        "t2_title",
        "관제 웹 UI 버튼 클릭 → REST API → PC 3 서버/DB → WebSocket → 브릿지 노드 → ROS 2 토픽/액션 End-to-End 추적도",
        40, 20, 1800, 38,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=22;fontStyle=1;fontColor=#0F172A;",
    )
    p.add_vertex(
        "t2_sub",
        "관제 담당자가 웹 UI에서 버튼을 눌렀을 때 어떤 API가 호출되고, DB 어디에 기록되며, 어떤 ROS 2 토픽/액션으로 로봇이 제어되는지 1:1 매핑",
        40, 58, 1800, 24,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=13;fontColor=#475569;",
    )

    # 5 Column Swimlanes (Left to Right pipeline)
    cols = [
        ("c_ui", "1. 관제 웹 UI (브라우저)<br><small>담당자 버튼 클릭 / 토글</small>", 40, 370, "#FEF3C7", "#D97706", "#78350F"),
        ("c_api", "2. PC 3 REST / WS API<br><small>FastAPI 엔드포인트</small>", 470, 400, "#EDE9FE", "#7C3AED", "#4C1D95"),
        ("c_pc3", "3. PC 3 서버 FSM &amp; DB<br><small>상태 전이 · 테이블 기록</small>", 930, 460, "#F5F3FF", "#6D28D9", "#4C1D95"),
        ("c_br", "4. PC 1·PC 2 브릿지 노드<br><small>r1_bridge / r2_bridge.py</small>", 1450, 480, "#CCFBF1", "#0F766E", "#134E4A"),
        ("c_ros", "5. ROS 2 토픽/액션 → AMR<br><small>DOMAIN 3 (R1) / DOMAIN 4 (R2)</small>", 1990, 540, "#DBEAFE", "#2563EB", "#1E3A8A"),
    ]
    for cid, label, x, w, fill, stroke, fc in cols:
        p.add_vertex(cid, label, x, 100, w, 1210, lane_style(fill, stroke, fc))

    rows = [
        (
            "r1",
            "[버튼 1] 수동 비상 트리거<br><small>(자동 감지 지연 Fallback)</small>",
            "POST /api/operator/manual-emergency<br><small>{segment_id, accident_pose, operator_id}</small>",
            "• event_id 발급 · FSM → EMERGENCY<br>• events INSERT (decision_reason=MANUAL)<br>• R1 전방 / R2 후방(2.00m) 좌표 산출<br>• [2단계] POST /mock-119/dispatch",
            "WS dispatch_emergency 수신<br>• 진행 중 순찰 Goal Cancel<br>• PC 1 2단계 평시 추론 즉시 중단(≤2.0s)<br>• 목표 좌표 유효성·금지구역 체크",
            "• /navigate_to_pose (Action) 발행 (≤20.0s)<br>• R1: 사고 전방 안전지점 배치<br>• R2: 사고차 후단 2.00±0.10m + /cmd_audio 경고<br>• 완료 시 WS mission_ack(ARRIVED)",
            "#DC2626", False,
        ),
        (
            "r2",
            "[버튼 2] 수동 대피 확인<br><small>(Human-in-the-Loop 필수)</small>",
            "POST /api/operator/evacuation-confirm<br><small>{event_id, operator_id, note}</small>",
            "• events UPDATE:<br>  evacuation_status='CONFIRMED'<br>  operator_id, approval_time 기록<br>• ws/dashboard → UI 배지 갱신",
            "(로봇 즉시 이동 없음)<br>• R1/R2 현재 안전 위치 유지<br>• R2 후방 경고(≤3.0s) 계속 유지<br>  (종료 승인 전 자동 철수 0회)",
            "• R2 /cmd_audio &amp; 시각 경고 유지<br>• R1 전방 감시 상태 유지",
            "#0F766E", False,
        ),
        (
            "r3",
            "[버튼 3] 유관기관 인계 기록<br><small>(순찰차/119 도착 기록)</small>",
            "POST /api/operator/handover<br><small>{event_id, operator_id, agency_note}</small>",
            "• FSM → HANDOVER 상태 기록<br>• events UPDATE: handover 시각·메모<br>• ws/dashboard → 종료 승인 버튼 활성화",
            "(로봇 즉시 이동 없음)<br>• 현장 통제권 인계 대기<br>• R2 후방 경고 계속 유지",
            "• R2 /cmd_audio 경고 유지<br>• (인계 차량 출현만으로 자동 철수 금지)",
            "#0F766E", False,
        ),
        (
            "r4",
            "[버튼 4] 수동 종료 승인<br><small>(복귀 · 자동 Dock 개시)</small>",
            "POST /api/operator/close<br><small>{event_id, operator_id, resolution}</small>",
            "• 사전 검증: 대피확인/인계 완료?<br>• FSM → RETURN / DOCK<br>• events UPDATE: approval_time, resolution<br>• WS return_dock (≤5.0s) 브로드캐스트",
            "WS return_dock 수신 (≤5.0s)<br>• R2 후방 경고 출력 중단<br>• 안전 복귀 경로 생성 → Nav2 요청<br>• 복귀 완료 후 /dock 실행",
            "• R2 /cmd_audio 경고 해제<br>• /navigate_to_pose (복귀 경로)<br>• /dock (Action, 완료율 ≥90%)<br>• 완료 후 PATROL/IDLE &amp; 2단계 ≤5s 재개",
            "#2563EB", False,
        ),
        (
            "r5",
            "[버튼 5] 긴급 SAFE_HOLD<br><small>(수동 비상 정지)</small>",
            "POST /api/operator/safe-hold<br><small>{robot_id|'ALL', operator_id, reason}</small>",
            "• FSM → SAFE_HOLD 즉시 전이<br>• downtime_logs INSERT (reason=SAFE_HOLD)<br>• WS safe_hold 최우선 송신<br>• ws/dashboard → 적색 경보 배너",
            "WS safe_hold 수신 (≤1.0s)<br>• failsafe_monitor_node 즉시 개입<br>• 실행 중 모든 Nav2 Action Cancel<br>• 신규 자율주행 명령 차단",
            "• /cmd_vel = Twist(0.0, 0.0) 즉시 발행 (≤1.0s)<br>• LED/OLED 시각 대체 경고 출력<br>• WS mission_ack(SAFE_HOLD) 회신",
            "#DC2626", False,
        ),
        (
            "r6",
            "[버튼 6] SAFE_HOLD 수동 복구<br><small>(점검 후 운영 재개)</small>",
            "POST /api/operator/recover<br><small>{robot_id, next_state, operator_id}</small>",
            "• downtime_logs UPDATE (end_time)<br>• FSM → PRECHECK 또는 HANDOVER<br>• WS recover_safe_hold 송신",
            "WS recover_safe_hold 수신<br>• failsafe 잠금 해제<br>• 센서·배터리·AMCL 공분산 재점검",
            "• /initialpose 재정렬(필요 시) → /amcl_pose 검증<br>• 정상 시 PRECHECK 통과 → PATROL 복귀",
            "#7C3AED", False,
        ),
        (
            "r7",
            "[토글] 영상 선택 [R1 / R2]<br>+ [2단계] 지도 변경 승인",
            "GET /stream/{robot_id} (10fps)<br>POST /api/operator/map-candidate-approve",
            "• 선택 1대만 MJPEG 프록시 활성 (Wi-Fi 보호)<br>• [2단계] road_defects UPDATE:<br>  review_status='APPROVED', operator_id<br>  (승인 전 주행 지도 자동 변경 0회)",
            "• 선택 로봇의 mjpeg_streamer.py만 송출<br>• [2단계] 승인 시 신규 map_version 수동 반영",
            "• /oakd/rgb/image_raw/compressed → 10fps MJPEG<br>• (주행 중 map_server 자동 덮어쓰기 금지)",
            "#D97706", True,
        ),
    ]

    for idx, (rid, b_ui, b_api, b_pc3, b_br, b_ros, col, is_dash) in enumerate(rows):
        y = 74 + idx * 160
        h = 136
        p.add_vertex(f"{rid}_ui", b_ui, 20, y, 330, h, box_style("#FFFFFF", col, "#0F172A", bold=True, dashed=is_dash), parent="c_ui")
        p.add_vertex(f"{rid}_api", b_api, 20, y, 360, h, box_style("#FFFFFF", col, "#0F172A", bold=True, dashed=is_dash), parent="c_api")
        p.add_vertex(f"{rid}_pc3", b_pc3, 20, y, 420, h, box_style("#FFFFFF", col, "#0F172A", align="left", dashed=is_dash), parent="c_pc3")
        p.add_vertex(f"{rid}_br", b_br, 20, y, 440, h, box_style("#FFFFFF", col, "#0F172A", align="left", dashed=is_dash), parent="c_br")
        p.add_vertex(f"{rid}_ros", b_ros, 20, y, 500, h, box_style("#FFFFFF", col, "#0F172A", align="left", dashed=is_dash), parent="c_ros")

        ds = "dashed=1;" if is_dash else ""
        p.add_edge(f"e_{rid}_1", f"{rid}_ui", f"{rid}_api", "클릭", f"strokeColor={col};strokeWidth=1.8;{ds}")
        p.add_edge(f"e_{rid}_2", f"{rid}_api", f"{rid}_pc3", "처리·DB", f"strokeColor={col};strokeWidth=1.8;{ds}")
        p.add_edge(f"e_{rid}_3", f"{rid}_pc3", f"{rid}_br", "WS 명령", f"strokeColor={col};strokeWidth=1.8;{ds}")
        p.add_edge(f"e_{rid}_4", f"{rid}_br", f"{rid}_ros", "ROS 2", f"strokeColor={col};strokeWidth=1.8;{ds}")

    return p


# ==============================================================================
# TAB 3: 03. DB 데이터 흐름 & ERD (출처 → 테이블/컬럼 → 조회)
# ==============================================================================
def build_tab3() -> DrawioPage:
    p = DrawioPage("tab-3-db-erd", "03. DB 데이터 흐름 & ERD (출처 → 테이블 → 조회)", width=2820, height=1560)

    p.add_vertex(
        "t3_title",
        "PC 3 사건·증빙 데이터베이스 ERD (SQLite STRICT · WAL · FK 활성) 및 출처 → 저장 → 조회 흐름도",
        40, 20, 1900, 38,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=22;fontStyle=1;fontColor=#0F172A;",
    )
    p.add_vertex(
        "t3_sub",
        "1단계 4테이블 + 1 VIEW (events · event_history · event_snapshots[JPEG BLOB] · downtime_logs · events_with_evidence) + 2단계 점선(mock_119_logs · road_defects)",
        40, 58, 2100, 24,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=13;fontColor=#475569;",
    )

    # Left Column: Data Producers
    p.add_vertex("g_src", "데이터 발생 출처 (Producers)", 40, 106, 460, 1380, lane_style("#CCFBF1", "#0F766E", "#134E4A"))
    p.add_vertex("src_vis1", "PC 1 Vision (R1)<br>• WS incident_detected (ACCIDENT, pos, conf, reason)<br>• WS person_count (0~5 / NULL=UNKNOWN, evac_path_safe)<br>• REST POST /api/events/snapshot (JPEG+JSON)<br>• [2단계] 포트홀·차선 / 음주·졸음 의심 스냅샷", 20, 74, 420, 150, box_style("#FFFFFF", "#059669", "#0F172A", align="left"), parent="g_src")
    p.add_vertex("src_vis2", "PC 2 Vision (R2)<br>• WS evade_signal (TTC, TTE, approach_speed)<br>• REST POST /api/events/snapshot (NEAR_MISS 증빙)", 20, 254, 420, 110, box_style("#FFFFFF", "#EA580C", "#0F172A", align="left"), parent="g_src")
    p.add_vertex("src_amr", "PC 1·PC 2 AMR 브릿지<br>• WS telemetry (0.2s: map_pos, battery, state, latency)<br>• WS mission_ack (ARRIVED / FAILED / SAFE_HOLD)<br>• Heartbeat 타임아웃(&gt;0.5s) / 저전압 / 충전 상태", 20, 394, 420, 130, box_style("#FFFFFF", "#2563EB", "#0F172A", align="left"), parent="g_src")
    p.add_vertex("src_op", "관제 웹 UI (담당자 수동 통제)<br>• POST /api/operator/start-patrol · /evacuation-confirm<br>• POST /api/operator/handover · /close<br>• POST /api/operator/safe-hold · /recover<br>• [2단계] POST /api/operator/map-candidate-approve", 20, 554, 420, 150, box_style("#FEF3C7", "#D97706", "#78350F", align="left"), parent="g_src")
    p.add_vertex("src_119", "[2단계 점선] 모의 119 API 응답<br>• POST /mock-119/dispatch 응답 (receipt, status)<br>• PATCH /mock-119/dispatch/{id} 응답<br>• 실패 시 retry_count 증가 기록", 20, 734, 420, 120, box_style("#FFF7ED", "#EA580C", "#9A3412", dashed=True, align="left"), parent="g_src")
    p.add_vertex("src_fs", "스냅샷 JPEG BLOB 인입 처리<br>• multipart/form-data JPEG 바이너리 검증(빈 값 금지)<br>• event_snapshots.jpeg (BLOB) + evidence_ref(UNIQUE) 저장", 20, 884, 420, 110, box_style("#F0F9FF", "#0284C7", "#0C4A6E", bold=True, align="left"), parent="g_src")

    # Middle: Database ERD (SQLite 1단계 4 Tables + 1 VIEW + Indexes + 2단계 2 Tables)
    p.add_vertex("g_erd", "PC 3 SQLite DB 스키마 (STRICT · WAL · 외래키 활성화 · ERD)", 580, 106, 1580, 1380, lane_style("#EDE9FE", "#7C3AED", "#4C1D95"))

    def add_table(tid: str, title: str, x: int, y: int, w: int, rows_data: list[tuple[str, bool, bool]], fill: str, stroke: str, fc: str, dashed: bool = False):
        h = 30 + len(rows_data) * 24
        p.add_vertex(tid, title, x, y, w, h, db_table_style(fill, stroke, fc, start=30, dashed=dashed), parent="g_erd")
        for i, (txt, is_pk, is_fk) in enumerate(rows_data):
            p.add_vertex(f"{tid}_r{i}", txt, 0, 30 + i * 24, w, 24, db_row_style(is_pk, is_fk), parent=tid)

    # Table 1: events (Top-left)
    add_table(
        "tbl_events",
        "events  [1단계 · 사건별 최신 상태와 조작 결과]",
        24, 62, 480,
        [
            ("PK  event_id : TEXT  (사건 고유 ID)", True, False),
            ("    segment_id : TEXT NN  ('POC-SEG-01')", False, False),
            ("    map_version : TEXT NN  (승인 지도 버전)", False, False),
            ("    robot_id : TEXT NULL  ('R1' | 'R2')", False, False),
            ("    event_type : TEXT NN  (ACCIDENT / NEAR_MISS)", False, False),
            ("    timestamp : TEXT NN  (ISO-8601 NTP)", False, False),
            ("    map_x / map_y / map_yaw : REAL NULL  (전부존재/NULL)", False, False),
            ("    confidence : REAL NULL  (0.0 ~ 1.0)", False, False),
            ("    decision_reason : TEXT NN  (판단 근거)", False, False),
            ("    risk_state : TEXT NN  ('UNKNOWN')", False, False),
            ("    warning_status : TEXT NN  ('UNKNOWN')", False, False),
            ("    person_count : INTEGER NULL  (NULL=UNKNOWN)", False, False),
            ("    evacuation_status : TEXT NN  ('PENDING')", False, False),
            ("    operator_id : TEXT NULL  (approval_time 시 필수)", False, False),
            ("    approval_time : TEXT NULL", False, False),
            ("    resolution : TEXT NN  ('OPEN')", False, False),
        ],
        "#DDD6FE", "#6D28D9", "#4C1D95",
    )

    # Table 2: event_history (Top-center)
    add_table(
        "tbl_hist",
        "event_history  [1단계 · 사건 타임라인·상태·승인·ACK]",
        544, 62, 480,
        [
            ("PK  history_id : INTEGER  (타임라인 순번)", True, False),
            ("FK  event_id : TEXT NN → events.event_id  (1:0..N)", False, True),
            ("    entry_type : TEXT NN  (상태/경고/승인/ACK)", False, False),
            ("    timestamp : TEXT NN  (발생 시각)", False, False),
            ("    received_at : TEXT NN  (PC3 수신 시각)", False, False),
            ("    robot_id : TEXT NULL", False, False),
            ("    operator_id : TEXT NULL  (OPERATOR_ACTION 필수)", False, False),
            ("    payload_json : TEXT NN  ('{}' JSON 객체)", False, False),
            ("    UNIQUE (event_id, history_id)", False, False),
        ],
        "#DDD6FE", "#6D28D9", "#4C1D95",
    )

    # Table 3: event_snapshots (Top-right)
    add_table(
        "tbl_snap",
        "event_snapshots  [1단계 · 증빙 JPEG·촬영 메타]",
        1064, 62, 490,
        [
            ("PK  snapshot_id : INTEGER", True, False),
            ("FK  event_id : TEXT NN  (복합 FK 1:0..1)", False, True),
            ("FK  history_id : INTEGER NN → event_history", False, True),
            ("    robot_id : TEXT NN", False, False),
            ("    map_x / map_y / map_yaw : REAL NN", False, False),
            ("    confidence : REAL NN  ·  decision_reason : TEXT NN", False, False),
            ("    evidence_ref : TEXT NN UNIQUE  (빈 값 금지)", False, False),
            ("    jpeg : BLOB NN  (JPEG 바이너리 DB 직접 저장)", False, False),
        ],
        "#DDD6FE", "#6D28D9", "#4C1D95",
    )

    # Table 4: downtime_logs (Mid-left)
    add_table(
        "tbl_down",
        "downtime_logs  [1단계 · 로봇·원인별 감시 공백]",
        24, 520, 480,
        [
            ("PK  log_id : INTEGER", True, False),
            ("    robot_id : TEXT NN  ('R1' | 'R2')", False, False),
            ("FK  event_id : TEXT NULL → events.event_id (선택)", False, True),
            ("    reason : TEXT NN  (CHARGING/COMM/SENSOR/SAFE_HOLD)", False, False),
            ("    start_time : TEXT NN  (공백 시작 시각)", False, False),
            ("    end_time : TEXT NULL  (NULL=진행중, ≥start_time)", False, False),
            ("    UNIQUE(robot_id, reason) WHERE end_time IS NULL", False, False),
        ],
        "#DDD6FE", "#6D28D9", "#4C1D95",
    )

    # VIEW: events_with_evidence (Mid-center)
    add_table(
        "tbl_view",
        "events_with_evidence  [VIEW · 대표 증빙 조인]",
        544, 340, 480,
        [
            ("    events 전체 필드 + evidence_ref", False, False),
            ("    같은 event_id의 snapshot_id 최댓값 선택", False, False),
            ("    스냅샷 없으면 evidence_ref = NULL", False, False),
            ("    사건 상세 화면에서는 event_snapshots 전체 목록 조회", False, False),
        ],
        "#E0E7FF", "#4338CA", "#312E81",
    )

    # Indexes (Mid-right)
    add_table(
        "tbl_idx",
        "SQLite 조회 인덱스  (성능·무결성)",
        1064, 340, 490,
        [
            ("    events_recent : (timestamp DESC, event_id)", False, False),
            ("    history_timeline : (event_id, timestamp, history_id)", False, False),
            ("    snapshots_event : (event_id, snapshot_id)", False, False),
            ("    downtime_recent : (start_time DESC, log_id)", False, False),
            ("    downtime_open_reason : UNIQUE(robot_id, reason) open", False, False),
        ],
        "#F1F5F9", "#475569", "#0F172A",
    )

    # Table 5: mock_119_logs (Bottom-center, Stage 2)
    add_table(
        "tbl_119",
        "[2단계 점선] mock_119_logs  (모의 119 연동 · 실송신 0건)",
        544, 560, 480,
        [
            ("PK  call_id : INTEGER AUTOINCREMENT", True, False),
            ("FK  event_id : TEXT → events.event_id  (중복 0건 키)", False, True),
            ("    call_stage : TEXT  (PRE_CALL | UPDATE_PERSON)", False, False),
            ("    report_status : TEXT  (SENT / RETRYING / FAILED)", False, False),
            ("    report_payload : TEXT (JSON)", False, False),
            ("    call_timestamp : TEXT  ·  retry_count : INTEGER", False, False),
            ("    mock_receipt : TEXT  (모의 119 접수번호)", False, False),
        ],
        "#FEF3C7", "#D97706", "#78350F", dashed=True,
    )

    # Table 6: road_defects (Bottom-right, Stage 2)
    add_table(
        "tbl_def",
        "[2단계 점선] road_defects  (결함 · 지도 변경 후보)",
        1064, 560, 490,
        [
            ("PK  defect_id : INTEGER AUTOINCREMENT", True, False),
            ("FK  event_id : TEXT → events.event_id", False, True),
            ("    defect_type : TEXT  (POTHOLE | LANE_DAMAGE)", False, False),
            ("    map_position : TEXT (JSON {x, y}, 오차 ≤0.30m)", False, False),
            ("    evidence_ref : TEXT  (결함 스냅샷 참조)", False, False),
            ("    review_status : TEXT  (PENDING / APPROVED / REJECTED)", False, False),
            ("    operator_id : TEXT NULL  (승인 전 지도 변경 0회)", False, False),
        ],
        "#FEF3C7", "#D97706", "#78350F", dashed=True,
    )

    # FK Relation arrows inside ERD
    p.add_edge("fk_hist", "tbl_hist_r1", "tbl_events_r0", "1:0..N (FK)", "edgeStyle=entityRelationEdgeStyle;startArrow=ERmany;endArrow=ERmandOne;strokeColor=#6D28D9;strokeWidth=1.8;", parent="g_erd")
    p.add_edge("fk_snap", "tbl_snap_r2", "tbl_hist_r0", "1:0..1 (복합FK)", "edgeStyle=entityRelationEdgeStyle;startArrow=ERzeroToOne;endArrow=ERmandOne;strokeColor=#6D28D9;strokeWidth=1.8;", parent="g_erd")
    p.add_edge("fk_down", "tbl_down_r2", "tbl_events_r0", "선택 FK", "edgeStyle=entityRelationEdgeStyle;startArrow=ERmany;endArrow=ERzeroToOne;strokeColor=#6D28D9;dashed=1;strokeWidth=1.5;", parent="g_erd")
    p.add_edge("fk_119", "tbl_119_r1", "tbl_events_r0", "1:N (2단계)", "edgeStyle=entityRelationEdgeStyle;startArrow=ERmany;endArrow=ERmandOne;strokeColor=#D97706;dashed=1;strokeWidth=1.6;", parent="g_erd")
    p.add_edge("fk_def", "tbl_def_r1", "tbl_events_r0", "1:N (2단계)", "edgeStyle=entityRelationEdgeStyle;startArrow=ERmany;endArrow=ERmandOne;strokeColor=#D97706;dashed=1;strokeWidth=1.6;", parent="g_erd")

    # Right Column: Consumers
    p.add_vertex("g_dst", "데이터 조회 · 소비 (Consumers)", 2240, 106, 520, 1380, lane_style("#FFFBEB", "#D97706", "#78350F"))
    p.add_vertex("dst_push", "실시간 관제 UI 알림 (≤3.0s)<br>• ws://PC3:8000/ws/dashboard<br>• alert_snapshot: 스냅샷 이미지 + 위치·근거 카드<br>• robot_state_update: 지도 마커·상태바 갱신", 20, 74, 480, 140, box_style("#FFFFFF", "#D97706", "#0F172A", bold=True, align="left"), parent="g_dst")
    p.add_vertex("dst_ev", "사건 이력 &amp; 감사 로그 탭<br>• GET /api/events (events_with_evidence VIEW)<br>• GET /api/events/{event_id} (event_history + event_snapshots)<br>• 수동 승인자(operator_id) · 승인 시각 검증", 20, 260, 480, 140, box_style("#FFFFFF", "#6D28D9", "#0F172A", align="left"), parent="g_dst")
    p.add_vertex("dst_kpi", "감시 공백 · 운영 KPI 대시보드<br>• GET /api/downtime (downtime_logs)<br>• 충전·통신단절·SAFE_HOLD 공백 시간 집계<br>• 실내 시연 가용성 ≥95% 정량 산출", 20, 446, 480, 130, box_style("#FFFFFF", "#6D28D9", "#0F172A", align="left"), parent="g_dst")
    p.add_vertex("dst_119", "[2단계 점선] 모의 119 호출 이력 탭<br>• GET /api/mock-119/logs<br>• 선호출 / 인원 추가 전달 상태, 재시도 횟수, 접수번호 확인", 20, 622, 480, 116, box_style("#FFF7ED", "#EA580C", "#9A3412", dashed=True, align="left"), parent="g_dst")
    p.add_vertex("dst_map", "[2단계 점선] 동적 결함 지도 승인 패널<br>• GET /api/road-defects (PENDING 목록)<br>• 담당자 스냅샷 육안 검수 후 APPROVED/REJECTED 결정", 20, 780, 480, 116, box_style("#FFF7ED", "#EA580C", "#9A3412", dashed=True, align="left"), parent="g_dst")

    # Producer -> DB Edges
    p.add_edge("pe_1", "src_vis1", "tbl_events", "INSERT/UPDATE (≤1.0s)", "strokeColor=#059669;strokeWidth=2;")
    p.add_edge("pe_2", "src_vis2", "tbl_hist", "NEAR_MISS · 타임라인", "strokeColor=#EA580C;strokeWidth=1.8;")
    p.add_edge("pe_3", "src_amr", "tbl_down", "충전·단절·SAFE_HOLD", "strokeColor=#2563EB;strokeWidth=2;")
    p.add_edge("pe_4", "src_op", "tbl_events", "수동 승인 컬럼 갱신", "strokeColor=#D97706;strokeWidth=2;")
    p.add_edge("pe_5", "src_op", "tbl_def", "[2단계] review_status", "strokeColor=#D97706;dashed=1;strokeWidth=1.8;")
    p.add_edge("pe_6", "src_119", "tbl_119", "[2단계] 응답·재시도", "strokeColor=#EA580C;dashed=1;strokeWidth=1.8;")
    p.add_edge("pe_7", "src_fs", "tbl_snap", "jpeg BLOB + evidence_ref", "strokeColor=#0284C7;strokeWidth=1.8;")

    # DB -> Consumer Edges
    p.add_edge("de_1", "tbl_snap", "dst_push", "Push (≤3.0s)", "strokeColor=#D97706;strokeWidth=2;")
    p.add_edge("de_2", "tbl_view", "dst_ev", "GET /api/events", "strokeColor=#6D28D9;strokeWidth=2;")
    p.add_edge("de_3", "tbl_down", "dst_kpi", "GET /api/downtime", "strokeColor=#6D28D9;strokeWidth=2;")
    p.add_edge("de_4", "tbl_119", "dst_119", "GET /api/mock-119/logs", "strokeColor=#EA580C;dashed=1;strokeWidth=1.8;")
    p.add_edge("de_5", "tbl_def", "dst_map", "GET /api/road-defects", "strokeColor=#EA580C;dashed=1;strokeWidth=1.8;")

    return p


# ==============================================================================
# TAB 4: 04. 전체 라이프사이클 FSM & 분기 로직
# ==============================================================================
def build_tab4() -> DrawioPage:
    p = DrawioPage("tab-4-fsm", "04. 전체 라이프사이클 FSM & 분기 로직", width=2500, height=1300)

    p.add_vertex(
        "t4_title",
        "A.M.R 전체 라이프사이클 FSM 상태 전이 &amp; 모든 조건 분기(◇) 로직 (1단계 MVP 실선 · 2단계 확장 점선)",
        40, 20, 1800, 38,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=22;fontStyle=1;fontColor=#0F172A;",
    )
    p.add_vertex(
        "t4_sub",
        "공통 상태 문자열: PRECHECK | PATROL | IDLE | ASSESS | EMERGENCY | WARN | EVAC | HANDOVER | RETURN | DOCK | SAFE_HOLD",
        40, 58, 1600, 24,
        "text;html=1;strokeColor=none;fillColor=none;align=left;verticalAlign=middle;fontSize=13;fontStyle=1;fontColor=#475569;",
    )

    # Row 1: Normal -> Accident -> Deploy
    p.add_vertex("f_start", "부팅 · 공통 map 로드<br><small>map.pgm + map.yaml + 의미지도</small>", 40, 130, 190, 68, box_style("#DCFCE7", "#16A34A", "#14532D", bold=True))
    p.add_vertex("f_pre", "01. PRECHECK<br><small>is_docked → /undock<br>/initialpose 정렬 (≤0.15m)</small>", 280, 126, 210, 76, box_style("#EFF6FF", "#2563EB", "#1E3A8A", bold=True))
    p.add_vertex("f_d_pre", "센서·배터리·<br>정렬 OK?", 540, 120, 145, 88, diamond_style())
    p.add_vertex("f_patrol", "02. PATROL / IDLE<br><small>5~10m 반복 순찰(편도≤35s)<br>IDLE 2차 사고 상시 감시</small>", 745, 126, 225, 76, box_style("#EFF6FF", "#2563EB", "#1E3A8A", bold=True))
    p.add_vertex("f_d_obs", "정차(≤0.05m/s,3s)<br>또는 차로 차단?", 1030, 120, 175, 88, diamond_style())
    p.add_vertex("f_assess", "03. ASSESS<br><small>1차 사고 vs 정상 정체 판별<br>(CLI 수동 비상 Fallback 가능)</small>", 1265, 126, 220, 76, box_style("#FEF3C7", "#D97706", "#78350F", bold=True))
    p.add_vertex("f_d_jam", "정상 정체인가?<br><small>(오탐 0건)</small>", 1545, 120, 155, 88, diamond_style())
    p.add_vertex("f_emg", "04. EMERGENCY (≤2.0s)<br><small>event_id 발급 · 2단계 추론 중단<br>R1 전방 / R2 후방 2.00m 배치(≤20s)</small>", 1770, 120, 260, 88, box_style("#FEE2E2", "#DC2626", "#991B1B", bold=True))
    p.add_vertex("f_d_arr", "R1·R2 배치 완료?<br><small>(mission_ack ≤20s)</small>", 2095, 120, 165, 88, diamond_style())

    # Stage 2 Parallel Branch under PATROL & EMERGENCY
    p.add_vertex("f_st2_pat", "[2단계 점선] 평시 택1 탐지 병행<br><small>Opt1 포트홀·차선 / Opt2 인원 / Opt3 졸음·음주<br>스냅샷 → UI(≤3.0s) · DB(지도 자동변경 0회)</small>", 720, 270, 275, 84, box_style("#FFFBEB", "#D97706", "#78350F", dashed=True))
    p.add_vertex("f_st2_119", "[2단계 점선] 모의 119 자동 호출<br><small>POST /mock-119/dispatch (선호출·중복 0)<br>실패 시 재시도·알림 (실제 119 송신 0건)</small>", 1765, 270, 270, 84, box_style("#FFF7ED", "#EA580C", "#9A3412", dashed=True))

    # Row 2: WARN -> EVAC -> HANDOVER -> RETURN/DOCK (Right to Left snake for clean layout)
    p.add_vertex("f_warn", "05. WARN (R2 후방 경계)<br><small>후방 디스플레이 + 음향 경고(≤3s)<br>접근 차량 추적 (정밀≥85·재현≥90)</small>", 2045, 450, 265, 86, box_style("#FFEDD5", "#EA580C", "#7C2D12", bold=True))
    p.add_vertex("f_d_ttc", "비정상 접근?<br><small>TTC≤3.0s / TTE≤5.5s</small>", 1810, 446, 170, 94, diamond_style("#FEE2E2", "#DC2626", "#991B1B"))
    p.add_vertex("f_relay", "⚡ R2→PC3→R1 선중계<br><small>WS evade_signal → evade_command<br>로깅보다 우선 포워딩 (≤0.5s)</small>", 1500, 450, 245, 86, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True))
    p.add_vertex("f_evac", "06. EVAC (R1 인원·대피)<br><small>인원 확인(0~5명, ≤1.5s, ≥90%)<br>대피 경로 안전성 검증</small>", 1210, 450, 230, 86, box_style("#EFF6FF", "#2563EB", "#1E3A8A", bold=True))
    p.add_vertex("f_d_evac", "지연≤0.5s &amp;<br>evac_path_safe?", 960, 446, 175, 94, diamond_style())

    p.add_vertex("f_evac_ok", "대피 안내 &amp; R1 자체 회피<br><small>안전지대 안내 + 자체 회피 이동<br>[2단계] PATCH /mock-119 인원 추가</small>", 650, 450, 245, 86, box_style("#DCFCE7", "#16A34A", "#14532D", bold=True))
    p.add_vertex("f_evac_blk", "위험 방향 안내 차단<br><small>UNKNOWN 보고 · 관제 검토 요청<br>R1 안전 정지 (미확인 이동 0회)</small>", 925, 600, 245, 76, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True))

    # Row 3: HANDOVER -> RETURN / DOCK
    p.add_vertex("f_hand", "07. HANDOVER (관제 인계)<br><small>현장 통제권 인계 대기<br>종료 승인 전 R2 경고 유지 (≤3s)</small>", 340, 450, 245, 86, box_style("#EDE9FE", "#7C3AED", "#4C1D95", bold=True))
    p.add_vertex("f_d_close", "관제 수동 대피확인<br>&amp; 종료 승인?", 375, 600, 175, 94, diamond_style())
    p.add_vertex("f_ret", "08. RETURN / DOCK (≤5.0s)<br><small>WS return_dock → R2 경고 해제<br>안전 복귀 · /dock (완료율 ≥90%)<br>감사 로그 마감 · 2단계 ≤5s 재개</small>", 325, 760, 275, 98, box_style("#DCFCE7", "#16A34A", "#14532D", bold=True))
    p.add_vertex("f_d_dock", "/dock 성공?", 700, 766, 145, 86, diamond_style())

    # Global SAFE_HOLD Box (Bottom)
    p.add_vertex("f_safe", "09. SAFE_HOLD (전 구간 공통 예외 · ≤1.0s 즉시 안전 정지)<br>• 트리거: Heartbeat &gt;0.5s 단절 | AMCL/센서 UNKNOWN | 저전압 | 경로 막힘 | 관제 수동 정지 (POST /api/operator/safe-hold)<br>• 동작: Nav2 Cancel → /cmd_vel = 0.0 (≤1.0s) · LED/OLED 대체 경고 · downtime_logs 기록 · 신규 자율주행 0회", 930, 755, 1380, 108, box_style("#FEF2F2", "#DC2626", "#991B1B", bold=True, align="left"))
    p.add_vertex("f_d_rec", "관제 수동 복구?<br><small>WS recover_safe_hold</small>", 1520, 930, 195, 88, diamond_style("#EDE9FE", "#7C3AED", "#4C1D95"))

    # Edges
    p.add_edge("fe_1", "f_start", "f_pre", "", "strokeColor=#2563EB;strokeWidth=2;")
    p.add_edge("fe_2", "f_pre", "f_d_pre", "", "strokeColor=#2563EB;strokeWidth=2;")
    p.add_edge("fe_3", "f_d_pre", "f_patrol", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=2;")
    p.add_edge("fe_4", "f_d_pre", "f_safe", "No (출동금지)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.8;dashed=1;")
    p.add_edge("fe_5", "f_patrol", "f_d_obs", "", "strokeColor=#2563EB;strokeWidth=2;")
    p.add_edge("fe_6", "f_d_obs", "f_assess", "Yes", "strokeColor=#D97706;fontColor=#B45309;strokeWidth=2;")
    p.add_edge("fe_7", "f_d_obs", "f_patrol", "No (감시 지속)", "strokeColor=#64748B;strokeWidth=1.5;")
    p.add_edge("fe_8", "f_assess", "f_d_jam", "", "strokeColor=#D97706;strokeWidth=2;")
    p.add_edge("fe_9", "f_d_jam", "f_patrol", "Yes (오탐 차단)", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.8;")
    p.add_edge("fe_10", "f_d_jam", "f_emg", "No (사고 확정)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=2.4;")
    p.add_edge("fe_11", "f_emg", "f_d_arr", "", "strokeColor=#DC2626;strokeWidth=2;")
    p.add_edge("fe_12", "f_d_arr", "f_warn", "Yes", "strokeColor=#EA580C;fontColor=#C2410C;strokeWidth=2.2;")
    p.add_edge("fe_13", "f_d_arr", "f_safe", "No (막힘/초과)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.8;dashed=1;")

    # Stage 2 links
    p.add_edge("fe_s2_1", "f_patrol", "f_st2_pat", "평시 병행", "strokeColor=#D97706;dashed=1;strokeWidth=1.8;startArrow=classic;")
    p.add_edge("fe_s2_2", "f_emg", "f_st2_119", "사고 확정 선호출", "strokeColor=#EA580C;dashed=1;strokeWidth=1.8;")

    # Row 2 links
    p.add_edge("fe_14", "f_warn", "f_d_ttc", "", "strokeColor=#EA580C;strokeWidth=2;")
    p.add_edge("fe_15", "f_d_ttc", "f_warn", "No (정상 감속·경고 유지)", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=1.5;")
    p.add_edge("fe_16", "f_d_ttc", "f_relay", "Yes (≤0.5s)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=2.6;")
    p.add_edge("fe_17", "f_relay", "f_evac", "", "strokeColor=#DC2626;strokeWidth=2.2;")
    p.add_edge("fe_18", "f_evac", "f_d_evac", "", "strokeColor=#2563EB;strokeWidth=2;")
    p.add_edge("fe_19", "f_d_evac", "f_evac_ok", "Yes", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=2;")
    p.add_edge("fe_20", "f_d_evac", "f_evac_blk", "No (UNKNOWN)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=2;")
    p.add_edge("fe_21", "f_evac_ok", "f_hand", "", "strokeColor=#7C3AED;strokeWidth=2;")
    p.add_edge("fe_22", "f_evac_blk", "f_hand", "관제 개입", "strokeColor=#7C3AED;strokeWidth=1.8;")

    # Row 3 links
    p.add_edge("fe_23", "f_hand", "f_d_close", "", "strokeColor=#7C3AED;strokeWidth=2;")
    p.add_edge("fe_24", "f_d_close", "f_hand", "No (경고 유지)", "strokeColor=#EA580C;fontColor=#C2410C;strokeWidth=1.5;")
    p.add_edge("fe_25", "f_d_close", "f_ret", "Yes (종료 승인)", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=2.2;")
    p.add_edge("fe_26", "f_ret", "f_d_dock", "", "strokeColor=#16A34A;strokeWidth=2;")
    p.add_edge("fe_27", "f_d_dock", "f_patrol", "Yes (운영 복귀)", "strokeColor=#16A34A;fontColor=#15803D;strokeWidth=2;")
    p.add_edge("fe_28", "f_d_dock", "f_safe", "No (도킹 실패)", "strokeColor=#DC2626;fontColor=#DC2626;strokeWidth=1.8;")

    # Recovery
    p.add_edge("fe_29", "f_safe", "f_d_rec", "", "strokeColor=#7C3AED;strokeWidth=2;")
    p.add_edge("fe_30", "f_d_rec", "f_pre", "Yes (PRECHECK/HANDOVER)", "strokeColor=#7C3AED;fontColor=#5B21B6;strokeWidth=2;")

    return p


def main():
    mxfile = ET.Element(
        "mxfile",
        host="app.diagrams.net",
        modified="2026-12-30T03:30:00.000Z",
        agent="A.M.R-Master-Builder",
        version="24.7.17",
        type="device",
    )

    pages = [build_tab1(), build_tab2(), build_tab3(), build_tab4()]
    for page in pages:
        mxfile.append(page.to_diagram_element())

    ET.indent(mxfile, space="  ")
    repo_root = Path(__file__).resolve().parents[2]
    out_path = repo_root / "docs" / "diagrams" / "amr_master_architecture.drawio"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tree = ET.ElementTree(mxfile)
    tree.write(out_path, encoding="utf-8", xml_declaration=False)

    # Strict validation: XML parse, unique IDs per page, all edge source/target exist
    parsed = ET.parse(out_path)
    total_cells = 0
    total_edges = 0
    for diag in parsed.findall("diagram"):
        cells = diag.findall(".//mxCell")
        ids = [c.attrib["id"] for c in cells]
        assert len(ids) == len(set(ids)), f"Duplicate IDs in {diag.attrib['name']}"
        id_set = set(ids)
        edges = [c for c in cells if c.attrib.get("edge") == "1"]
        for e in edges:
            src, tgt = e.attrib.get("source"), e.attrib.get("target")
            assert src in id_set, f"Missing source {src} in {diag.attrib['name']}"
            assert tgt in id_set, f"Missing target {tgt} in {diag.attrib['name']}"
        total_cells += len(cells)
        total_edges += len(edges)
        print(f"  [OK] {diag.attrib['name']}: {len(cells)} cells ({len(edges)} edges)")
    print(f"Saved & validated: {out_path} (4 tabs, {total_cells} cells, {total_edges} edges)")


if __name__ == "__main__":
    main()
